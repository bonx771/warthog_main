#!/usr/bin/env python3
"""Records a drive of final_3D.launch for later analysis.

Every start makes one folder, <output_dir>/run_<date>_<time>, with
  data_*.bag     sensors, localization, planner, commands, wheels (lz4, a new file
                 every `split_minutes`; the last one is data_*.bag.active after a
                 power cut: `rosbag reindex` repairs it)
  params_*.yaml  all parameters, at the start and at the start of each route
  code.txt, code.patch, code_new_files.tar.gz   the state of the sources
  system.csv     CPU load, temperature, memory, free disk space, CPU per node
  moving_obstacles.csv    only with the moving obstacle tracker: each obstacle at
                 each scan, with the state of the robot and what it was told to do
  moving_encounters.csv   one line per person met: from where, smallest gap, speeds

It only subscribes, runs at low priority and is not `required`: when it fails the
robot drives on. The full LiDAR cloud is large, `lidar_hz` scans per second are
kept (0: none, 10 or more: all). /campus_3d/moving_obstacle_points holds what the
moving obstacle tracker looked at in every scan, to run it again.
"""
import csv
import ctypes
import math
import os
import shutil
import signal
import subprocess
import threading
import time

import psutil
import rosgraph
import rospkg
import rospy
import yaml
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

LIDAR_COPY = "/campus_3d/recorder/lidar_points"
NAV = "/outdoor_waypoint_nav/"
TOPICS = [
    "/tf", "/tf_static", "/rosout", "/diagnostics",
    # sensors
    "/imu/data_new", "/gps/fix", "/gps/heading", "/gps/heading_degrees",
    # localization
    NAV + "odometry/filtered", NAV + "odometry/filtered_map", NAV + "odometry/filtered_odom",
    NAV + "odometry/gps", NAV + "odometry/gps_stationary", NAV + "odometry/gps_filter",
    NAV + "heading_offset", NAV + "gps/fix_selected", NAV + "gps/fix_arrival_3D", "/odometry/encoder",
    "/campus_3d/state_estimation", "/campus_3d/state_at_scan",
    # route
    "/move_base/goal", "/move_base/cancel", "/move_base/current_goal", "/move_base/status", "/move_base/result",
    "/move_base/NavfnROS/plan", NAV + "waypoint_following_status", NAV + "waypoint_reached_index",
    NAV + "home_navigation_status", NAV + "collected_waypoints", NAV + "replan_requested", NAV + "keyboard_joy",
    NAV + "navigation_ready_obstacle", NAV + "experiment_logger/run_directory", "/campus_3d/route_aim",
    NAV + "final/gnss_state", NAV + "final/gnss_initialized", NAV + "final/gnss_outage_active",
    NAV + "final/manual_gnss_outage", NAV + "final/no_path_timeout_active", NAV + "final/home_stop_active",
    # local planner: what it sees, decides and why it stops
    "/campus_3d/terrain_map", "/campus_3d/way_point", "/campus_3d/path", "/campus_3d/local_planner/status",
    "/campus_3d/moving_obstacles", "/campus_3d/moving_obstacle_points", "/move_base/SystemLocalPlanner/status", "/command_guard_3d/status", "/campus_3d/emergency_stop",
    "/campus_3d/operator_stop",
    # commands, from the planner to the wheels
    "/campus_3d/local_planner/cmd_vel", "/cmd_vel_raw_obstacle", "/cmd_vel_pre_align_obstacle", "/cmd_vel",
    "/rc_teleop/cmd_vel", "/joy_teleop/cmd_vel", "/warthog_velocity_controller/cmd_vel",
    "/warthog_velocity_controller/cmd_vel_out", "/warthog_velocity_controller/odom", "/joint_states", "/mcu/status",
] + ["/%s_drive/%s" % (side, name) for side in ("left", "right") for name in (
    "velocity", "status/speed", "status/battery_current", "status/battery_voltage", "status/motor_temperature",
    "status/fault")]
# Without these a drive can hardly be analysed: warn while there is time to stop.
ESSENTIAL = ["/imu/data_new", NAV + "odometry/filtered", NAV + "odometry/filtered_map", "/campus_3d/terrain_map",
             "/campus_3d/path", "/campus_3d/local_planner/cmd_vel", "/warthog_velocity_controller/odom"]
NODES = ("rslidar_sdk_node", "campusSensorInterface", "campusTerrainAnalysis", "systemLocalPlanner",
         "systemPathFollower", "movingObstacleTracker", "move_base", "command_guard_3d", "ekf_localization_node", "rviz", "gps_waypoint", "record")


def child_setup():
    os.nice(10)
    ctypes.CDLL("libc.so.6").prctl(1, signal.SIGINT)  # ends with this node, whatever happens to it


class MovingObstacleLog:
    """Tables of the moving obstacles the robot met. Positions are relative to the
    body centre: ahead and left in m, gap from the body to the outline. Closer than
    1.2 m to the LiDAR nothing is seen: a last_gap that was still closing means that
    the smallest gap was smaller than written here."""
    ROW = ("time encounter id ahead left v_ahead v_left radius gap robot_x robot_y robot_yaw robot_v robot_w "
           "cmd_v cmd_w speed_limit path_ahead path_left path_poses moving_limit meets_in planner").split()
    LINE = ("encounter start duration kind first_gap min_gap v_at_min_gap last_gap last_closing_speed speed "
            "v_before v_min limit_min slowed_s path_left_min path_left_max stopped_s").split()

    def __init__(self, folder):
        self.folder, self.lock = folder, threading.Lock()
        self.files, self.met, self.count = [], [], 0
        self.state = self.command = self.path = None
        self.status = {}
        size = rospy.get_param("/campus_3d/localPlanner/vehicleLength", 1.52), rospy.get_param("/campus_3d/localPlanner/vehicleWidth", 1.38)
        self.half = [float(v)/2 for v in size]
        self.lidar_z = float(rospy.get_param("/campus_3d/localPlanner/sensorOffsetZ", 0.93))
        self.subscribers = [rospy.Subscriber("/campus_3d/moving_obstacles", PointCloud2, self.obstacles_cb, queue_size=5)]

    def begin(self):   # at the first message: the tracker is running
        self.rows = self.table("moving_obstacles.csv", self.ROW)
        self.lines = self.table("moving_encounters.csv", self.LINE)
        self.subscribers += [
            rospy.Subscriber("/campus_3d/state_estimation", Odometry, lambda m: setattr(self, "state", m), queue_size=1),
            rospy.Subscriber("/campus_3d/local_planner/cmd_vel", TwistStamped, lambda m: setattr(self, "command", m.twist), queue_size=1),
            rospy.Subscriber("/campus_3d/path", Path, self.path_cb, queue_size=1),
            rospy.Subscriber("/campus_3d/local_planner/status", String, self.status_cb, queue_size=1)]

    def path_cb(self, m):
        end = m.poses[-1].pose.position if m.poses else None
        self.path = (m.poses[0].pose.orientation.w, end.x, end.y, len(m.poses)) if end else (0, 0, 0, 0)

    def status_cb(self, m):
        self.status = dict(word.split("=", 1) for word in m.data.split() if "=" in word)

    def table(self, name, header):
        self.files.append(open(os.path.join(self.folder, name), "w", newline=""))
        writer = csv.writer(self.files[-1])
        writer.writerow(header)
        return writer

    def obstacles_cb(self, m):
        now, state = m.header.stamp.to_sec(), self.state
        obstacles = list(point_cloud2.read_points(m, ("x", "y", "vx", "vy", "radius", "id")))
        with self.lock:
            if not self.files:
                self.begin()
            self.finish(now)
            if state is None or self.path is None:
                return
            for o in obstacles:
                self.add(now, state, *o)

    def add(self, now, state, x, y, vx, vy, radius, number):
        p, q, twist = state.pose.pose.position, state.pose.pose.orientation, state.twist.twist
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        c, s = math.cos(yaw), math.sin(yaw)
        # The state is the LiDAR pose; on a slope the body centre is not below it.
        dx = x - p.x + self.lidar_z*2*(q.x*q.z + q.w*q.y)
        dy = y - p.y + self.lidar_z*2*(q.y*q.z - q.w*q.x)
        ahead, left, v_ahead, v_left = dx*c + dy*s, dy*c - dx*s, vx*c + vy*s, vy*c - vx*s
        gap = math.hypot(max(0, abs(ahead) - self.half[0]), max(0, abs(left) - self.half[1])) - radius
        limit, path_ahead, path_left, poses = self.path
        v = twist.linear.x
        e = next((e for e in self.met if e["id"] == number), None) or next(
            (e for e in self.met if e["seen"] < now and math.hypot(e["x"] + e["vx"]*(now - e["seen"]) - x,
                                                                   e["y"] + e["vy"]*(now - e["seen"]) - y) < 1.0), None)
        if e is None:
            self.count += 1
            e = dict(n=self.count, start=now, seen=now, first=gap, gap=gap, v=v, before=abs(v), low=abs(v), limit=limit,
                     slowed=0.0, stopped=0.0, left0=path_left, left1=path_left, sum=[0.0, 0.0], count=0, last=gap, closing=0.0)
            self.met.append(e)
        step = min(0.3, now - e["seen"])
        if gap <= e["gap"]:
            e["gap"], e["v"] = gap, v
        if step > 0:
            e["closing"] += 0.3*((e["last"] - gap)/step - e["closing"])
        moving_limit = float(self.status.get("moving_limit", -1))
        e["slowed"] += step*(float(self.status.get("meets_in", -1)) >= 0)
        e["stopped"] += step*(abs(v) < 0.05)
        sign = -1 if path_ahead < 0 else 1   # against the way the robot drives
        e["sum"][0] += sign*v_ahead
        e["sum"][1] += v_left
        e.update(id=number, seen=now, x=x, y=y, vx=vx, vy=vy, last=gap, count=e["count"] + 1, low=min(e["low"], abs(v)),
                 limit=min(e["limit"], limit), left0=min(e["left0"], path_left), left1=max(e["left1"], path_left))
        command = self.command
        numbers = [ahead, left, v_ahead, v_left, radius, gap, p.x, p.y, yaw, v, twist.angular.z,
                   command.linear.x if command else 0, command.angular.z if command else 0, limit, path_ahead, path_left]
        self.rows.writerow(["%.3f" % now, e["n"], int(number)] + ["%.2f" % n for n in numbers] +
                           [poses, "%.2f" % moving_limit, self.status.get("meets_in", ""), self.status.get("state", "")])

    def finish(self, now):   # with the lock
        for e in [e for e in self.met if now - e["seen"] > 1.5]:
            self.met.remove(e)
            if e["count"] < 5:   # a few scans only: most likely nobody
                continue
            forward, side = e["sum"]
            angle = math.degrees(math.atan2(abs(side), forward))
            kind = "head_on" if angle > 135 else "crossing" if angle > 45 else "same_way"
            self.lines.writerow([e["n"], "%.2f" % e["start"], "%.1f" % (e["seen"] - e["start"]), kind] + ["%.2f" % n for n in (
                e["first"], e["gap"], e["v"], e["last"], e["closing"], math.hypot(forward, side)/e["count"],
                e["before"], e["low"], e["limit"], e["slowed"], e["left0"], e["left1"], e["stopped"])])
            if e["gap"] < 2.0:
                rospy.loginfo("Moving obstacle met: %s, first seen at %.1f m, smallest gap %.2f m at %.2f m/s, slowed for %.1f s",
                              kind, e["first"], e["gap"], abs(e["v"]), e["slowed"])

    def save(self, last=False):
        with self.lock:
            if last and self.files:
                self.finish(float("inf"))
            for f in self.files:
                f.flush()


class Recorder:
    def __init__(self):
        package = rospkg.RosPack().get_path("outdoor_waypoint_nav")
        root = os.path.expanduser(rospy.get_param("~output_dir", "") or os.path.join(package, "results", "3D"))
        self.folder = os.path.join(root, time.strftime("run_%Y%m%d_%H%M%S"))
        os.makedirs(self.folder)
        self.sources = os.path.dirname(package)
        self.lidar_hz = float(rospy.get_param("~lidar_hz", 2.0))
        self.lidar_topic = rospy.get_param("~cloud_topic", "/rslidar_points")
        self.topics = TOPICS + list(rospy.get_param("~extra_topics", "").split())
        self.children, self.bag, self.restarts = [], None, 0
        self.last_goal = -1e9
        self.warned = False
        self.start = time.monotonic()
        self.log = open(os.path.join(self.folder, "recorder.log"), "w")
        if self.lidar_hz >= 10:
            self.topics.append(self.lidar_topic)
        elif self.lidar_hz > 0:
            self.topics.append(LIDAR_COPY)
            self.children.append(self.run(["/opt/ros/noetic/lib/topic_tools/throttle", "messages", self.lidar_topic,
                                           str(self.lidar_hz), LIDAR_COPY, "__name:=run_recorder_3d_lidar"]))
        self.record()
        rospy.on_shutdown(self.stop)
        self.system = open(os.path.join(self.folder, "system.csv"), "w", newline="")
        self.table = csv.writer(self.system)
        self.table.writerow(["time", "cpu_pct", "load_1min", "memory_pct", "max_temp_c", "disk_free_gb"] +
                            ["cpu_" + n for n in NODES])
        self.processes = {}
        for job in (self.save_code, self.save_params):
            threading.Thread(target=self.guarded, args=(job,), daemon=True).start()
        self.moving = None
        self.guarded(self.start_moving_log)
        self.goal = rospy.Subscriber("/move_base/current_goal", PoseStamped, self.goal_cb, queue_size=5)
        rospy.loginfo("RECORDING to %s", self.folder)

    def start_moving_log(self):
        self.moving = MovingObstacleLog(self.folder)

    def save_moving_log(self):
        if self.moving:
            self.moving.save()

    def finish_moving_log(self):   # with whoever is still in sight
        if self.moving:
            self.moving.save(last=True)

    def run(self, command):
        return subprocess.Popen(command, stdout=self.log, stderr=self.log, start_new_session=True, preexec_fn=child_setup)

    def record(self):
        minutes = max(1, int(rospy.get_param("~split_minutes", 5)))
        self.bag = self.run(["/opt/ros/noetic/lib/rosbag/record", "--lz4", "--split", "--duration=%dm" % minutes,
                             "--repeat-latched", "--buffsize=512", "--min-space=%dG" % int(rospy.get_param("~min_free_gb", 10)),
                             "-o", os.path.join(self.folder, "data"), "__name:=run_recorder_3d_bag"] + self.topics)

    def guarded(self, job):
        try:
            job()
        except Exception as error:   # never worth more than a warning
            rospy.logwarn("Recorder: %s failed: %s", job.__name__, error)

    def save_params(self):   # not rospy.get_param("/"): that returns only what it has cached
        values = rosgraph.Master(rospy.get_name()).getParam("/")
        with open(os.path.join(self.folder, time.strftime("params_%H%M%S.yaml")), "w") as f:
            yaml.safe_dump(values, f, default_flow_style=False)

    def save_code(self):
        def git(*command):
            return subprocess.run(["git", "-C", self.sources] + list(command), stdout=subprocess.PIPE,
                                  stderr=subprocess.DEVNULL, timeout=60, preexec_fn=child_setup).stdout
        only = ["--", ".", ":(exclude)outdoor_waypoint_nav/results"]
        with open(os.path.join(self.folder, "code.txt"), "wb") as f:
            f.write(git("log", "-1", "--format=%H %ad %s") + git("status", "--short", *only))
        with open(os.path.join(self.folder, "code.patch"), "wb") as f:
            f.write(git("diff", "HEAD", *only))
        new = [n for n in git("ls-files", "-z", "--others", "--exclude-standard", *only).decode().split("\0")
               if n and os.path.getsize(os.path.join(self.sources, n)) < 1e6]
        if new:
            subprocess.run(["tar", "-C", self.sources, "-czf", os.path.join(self.folder, "code_new_files.tar.gz"), "--"] + new,
                           stdout=self.log, stderr=self.log, timeout=60, preexec_fn=child_setup)

    def goal_cb(self, _):   # the parameters of a route are set when it starts
        now = time.monotonic()
        if now - self.last_goal > 60:
            threading.Thread(target=self.guarded, args=(self.save_params,), daemon=True).start()
        self.last_goal = now

    def save_system(self):
        use = dict.fromkeys(NODES, 0.0)
        for process in psutil.process_iter(["pid", "cmdline"]):
            try:
                words = process.info["cmdline"] or []
                name = next((n for n in NODES if any(os.path.basename(w).split(".py")[0] == n for w in words[:2])), None)
                if name:
                    known = self.processes.setdefault(process.info["pid"], process)
                    use[name] += known.cpu_percent()   # since the last row
            except psutil.Error:
                self.processes.pop(process.info["pid"], None)
        try:
            heat = max(t.current for group in psutil.sensors_temperatures().values() for t in group)
        except Exception:
            heat = float("nan")
        self.table.writerow(["%.2f" % time.time(), psutil.cpu_percent(), os.getloadavg()[0], psutil.virtual_memory().percent,
                             "%.1f" % heat, "%.1f" % (shutil.disk_usage(self.folder).free / 1e9)] +
                            ["%.0f" % use[n] for n in NODES])
        self.system.flush()

    def check(self):
        if self.bag.poll() is not None and self.restarts < 5 and not rospy.is_shutdown():
            self.restarts += 1
            rospy.logerr("rosbag stopped (code %s), starting it again; see %s/recorder.log", self.bag.returncode, self.folder)
            self.record()
        if not self.warned and time.monotonic() - self.start > 30:
            self.warned = True
            published = {name for name, _ in rospy.get_published_topics()}
            missing = [t for t in ESSENTIAL if t not in published]
            size = sum(os.path.getsize(os.path.join(self.folder, f)) for f in os.listdir(self.folder) if f.startswith("data"))
            if missing:
                rospy.logwarn("Recorder: nobody publishes %s", ", ".join(missing))
            rospy.loginfo("Recorder: %.1f MB in the first 30 s", size / 1e6)

    def stop(self):
        self.guarded(self.finish_moving_log)
        for process in [self.bag] + self.children:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
        try:
            self.bag.wait(10)   # writes the index; roslaunch waits 15 s
        except subprocess.TimeoutExpired:
            pass
        size = sum(os.path.getsize(os.path.join(self.folder, f)) for f in os.listdir(self.folder))
        print("Recorder: %.0f MB saved in %s" % (size / 1e6, self.folder), flush=True)

    def spin(self):
        while not rospy.is_shutdown():
            for job in (self.check, self.save_system, self.save_moving_log):
                self.guarded(job)
            rospy.rostime.wallsleep(2.0)


if __name__ == "__main__":
    os.nice(5)
    rospy.init_node("run_recorder_3d")
    Recorder().spin()
