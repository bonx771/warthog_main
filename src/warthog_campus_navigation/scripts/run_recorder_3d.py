#!/usr/bin/env python3
"""Records a drive of final_3D.launch for later analysis.

Every start makes one folder, <output_dir>/run_<date>_<time>, with
  data_*.bag     sensors, localization, planner, commands, wheels (lz4, a new file
                 every `split_minutes`; the last one is data_*.bag.active after a
                 power cut: `rosbag reindex` repairs it)
  params_*.yaml  all parameters, at the start and at the start of each route
  code.txt, code.patch, code_new_files.tar.gz   the state of the sources
  system.csv     CPU load, temperature, memory, free disk space, CPU per node

It only subscribes, runs at low priority and is not `required`: when it fails the
robot drives on. The full LiDAR cloud is large, `lidar_hz` scans per second are
kept (0: none, 10 or more: all).
"""
import csv
import ctypes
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
from geometry_msgs.msg import PoseStamped

LIDAR_COPY = "/campus_3d/recorder/lidar_points"
NAV = "/outdoor_waypoint_nav/"
TOPICS = [
    "/tf", "/tf_static", "/rosout", "/diagnostics",
    # sensors
    "/imu/data_new", "/gps/fix", "/gps/heading", "/gps/heading_degrees",
    # localization
    NAV + "odometry/filtered", NAV + "odometry/filtered_map", NAV + "odometry/filtered_odom",
    NAV + "odometry/gps", NAV + "odometry/gps_stationary", NAV + "odometry/gps_filter",
    NAV + "gps/fix_selected", NAV + "gps/fix_arrival_3D", "/odometry/encoder",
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
    "/move_base/SystemLocalPlanner/status", "/command_guard_3d/status", "/campus_3d/emergency_stop",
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
         "systemPathFollower", "move_base", "command_guard_3d", "ekf_localization_node", "rviz", "gps_waypoint", "record")


def child_setup():
    os.nice(10)
    ctypes.CDLL("libc.so.6").prctl(1, signal.SIGINT)  # ends with this node, whatever happens to it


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
        self.goal = rospy.Subscriber("/move_base/current_goal", PoseStamped, self.goal_cb, queue_size=5)
        rospy.loginfo("RECORDING to %s", self.folder)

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
            for job in (self.check, self.save_system):
                self.guarded(job)
            rospy.rostime.wallsleep(2.0)


if __name__ == "__main__":
    os.nice(5)
    rospy.init_node("run_recorder_3d")
    Recorder().spin()
