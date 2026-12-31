#!/usr/bin/env python3
"""Starts final_3D.launch in a simulated terminal, as the operator does, and drives a route.

Only the sensors and the wheels are simulated. The EKFs, navsat, the guards, the
scenario and the keyboard node are the real ones. It has its own localhost master,
never publishes to /cmd_vel and writes only to the folder of this run.

  python3 launch_simulation.py drive                 # one launch
  python3 launch_simulation.py drive --mode two      # two terminals, for comparison
  python3 launch_simulation.py drive --mode together # both launches at once, no waiting

Prints one line of results; exit code 0 means that every check passed.
"""
import argparse
import codecs
import fcntl
import json
import math
import os
import pty
import re
import signal
import socket
import subprocess
import sys
import tempfile
import termios
import threading
import time
from pathlib import Path

import numpy as np

from route_simulation import OCCLUSION, Lidar, Warthog, box, clearance

LAT, LON, HEADING = 20.9769241, 105.5181519, 0.5   # start; heading against east
YAML_OFFSET = 1.79955 - 0.249                      # navsat_params.yaml: the IMU does not measure from east
IMU_OFFSET = math.radians(120.0)                   # not the one of the file, as after switching the IMU on
ANTENNA = 0.30, 0.32                               # of the GNSS against the middle of the robot; the map takes 0
OFFSET_FILE = "warthog_heading_offset.json"        # in ROS_HOME, of heading_align.py
ROUTE = [(0, 0), (12, 0), (24, 3), (30, 14)]       # forward and left of the start
BOXES = [box(7, 0.2, 0.5, 0.5), box(27.5, 8, 0.6, 0.6)]
CASES = {
    "drive": "the whole route, then home, then Ctrl+C",
    "ctrl_c": "Ctrl+C in the middle of the route",
    "ctrl_c_waiting": "Ctrl+C while the launch waits for the localization",
    "ctrl_c_starting": "Ctrl+C while the scenario starts",
    "early_keys": "r and h typed while the launch still waits",
    "odd_keys": "arrow keys, Home, Ctrl+Z, Ctrl+S and Ctrl+backslash while driving",
    "late_rtk": "ordinary GPS first, RTK 6 s after the localization is stable",
    "first_start": "first start after switching on: RTK, driven by hand until the heading is known",
    "first_ordinary": "the same with ordinary GPS only",
    "ordinary_gps": "RTK never comes, the heading is remembered",
    "gps_worse": "RTK, then ordinary GPS with an error that wanders, jumps, and a loss of 10 s",
    "zero_changed": "the zero of the IMU is not the remembered one any more; then a second start",
    "fixed_offset": "auto_heading:=false with the right yaw_offset in the file",
    "no_gps": "GPS comes a minute late",
    "late_imu": "the IMU starts 25 s late",
    "second_terminal": "the operator starts the scenario in a second terminal as well",
    "scenario_first": "a scenario already runs when the localization becomes stable",
    "crash": "a required scenario node is killed while driving",
    "starter_killed": "the node that runs the scenario is killed while driving",
    "hang_up": "the terminal is closed while driving",
    "no_terminal": "started without a terminal, route started through the joystick topic",
    "wrong_argument": "a misspelt argument on the command line",
}


class Terminal:
    """An interactive shell in a pseudo terminal."""
    def __init__(self, log):
        self.master, slave = pty.openpty()
        self.text, self.log, self.start = "", open(log, "w"), time.monotonic()
        environment = dict(os.environ, PS1="PROMPT> ", TERM="xterm")
        # No start-up files: ~/.bashrc points to the master of the real robot.
        self.shell = subprocess.Popen(["bash", "--norc", "--noprofile", "-i"], stdin=slave, stdout=slave, stderr=slave,
                                      env=environment, start_new_session=True,
                                      preexec_fn=lambda: fcntl.ioctl(0, termios.TIOCSCTTY, 0))
        os.close(slave)
        threading.Thread(target=self.read, daemon=True).start()

    def read(self):
        decoder = codecs.getincrementaldecoder("utf-8")("replace")   # a read may end inside a character
        while True:
            try:
                data = decoder.decode(os.read(self.master, 65536))
            except OSError:
                return
            self.text += data
            self.log.write(data)
            self.log.flush()

    def type(self, text):
        os.write(self.master, text.encode())

    def wait(self, pattern, timeout, begin=0):
        limit = time.monotonic() + timeout
        while time.monotonic() < limit:
            if re.search(pattern, self.text[begin:]):
                return True
            time.sleep(0.05)
        return False

    def close(self):
        os.close(self.master)


class World:
    """Truth in metres east and north of the start, and the sensors that see it."""
    def __init__(self, options, route, boxes):
        self.options, self.route, self.boxes = options, route, boxes
        self.lock, self.stop = threading.RLock(), threading.Event()
        self.start = time.monotonic()
        self.robot = Warthog(0.0, 0.0, HEADING)
        self.command, self.received = (0.0, 0.0), 0.0
        self.events, self.log, self.at_waypoint = {}, [], {}
        self.done = self.home = None
        self.reached = 0
        self.rtk = options.case not in ("late_rtk", "ordinary_gps", "first_ordinary")
        self.imu_offset = YAML_OFFSET if options.case == "fixed_offset" else IMU_OFFSET
        self.jump, self.track = np.zeros(2), []
        self.by_hand = None   # speed of the remote control
        self.gps = options.case != "no_gps"
        self.imu = options.case != "late_imu"
        self.random = np.random.RandomState(options.seed)
        self.bias = self.random.normal(0, 1.0, 2)

    def now(self):
        return time.monotonic() - self.start

    def antenna(self):
        """Position of the GNSS antenna: this is what the map calls the robot, and what way point files hold."""
        c, s = math.cos(self.robot.yaw), math.sin(self.robot.yaw)
        return (self.robot.x + c * ANTENNA[0] - s * ANTENNA[1], self.robot.y + s * ANTENNA[0] + c * ANTENNA[1])

    def distance(self, point):
        x, y = self.antenna()
        return round(math.hypot(x - point[0], y - point[1]), 2)

    def event(self, name):
        self.events.setdefault(name, round(self.now(), 1))

    def connect(self):
        import rospkg
        import rospy
        import tf2_ros
        import utm
        import yaml
        from geometry_msgs.msg import TransformStamped, Twist
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import Imu, Joy, NavSatFix, PointCloud2, PointField
        from std_msgs.msg import Bool, Header, Int32
        rospy.init_node("launch_simulation", disable_signals=True)
        table = Path(rospkg.RosPack().get_path("warthog_campus_navigation")) / "config" / "self_occlusion.yaml"
        lidar = Lidar(yaml.safe_load(table.read_text())["self_occlusion"] if table.exists() else OCCLUSION, False)
        east, north, zone, letter = utm.from_latlon(LAT, LON)
        self.to_latlon = lambda x, y: utm.to_latlon(east + x, north + y, zone, letter)
        pubs = {name: rospy.Publisher(topic, kind, queue_size=5) for name, topic, kind in (
            ("imu", "/imu/data_new", Imu), ("fix", "/gps/fix", NavSatFix), ("cloud", "/rslidar_points", PointCloud2),
            ("odom", "/warthog_velocity_controller/odom", Odometry), ("joy", "/outdoor_waypoint_nav/keyboard_joy", Joy))}
        self.joy = lambda button: [pubs["joy"].publish(Joy(buttons=[int(on and i == button) for i in range(8)])) or time.sleep(0.05)
                                   for on in (False, False, True, True, True, False)]
        static = tf2_ros.StaticTransformBroadcaster()
        t = TransformStamped(header=Header(stamp=rospy.Time.now(), frame_id="base_link"), child_frame_id="imu_link")
        t.transform.translation.x, t.transform.translation.z, t.transform.rotation.w = 0.5, 0.2, 1.0
        static.sendTransform(t)
        self.static = static

        def on_command(m):
            with self.lock:
                self.command, self.received = (m.linear.x, m.angular.z), time.monotonic()
                if abs(m.linear.x) + abs(m.angular.z) > 0.02:
                    self.event("first command")
                    self.last_motion = self.now()

        def on_reached(m):
            self.reached = m.data
            if 0 < m.data <= len(self.route) and self.done is None:
                self.at_waypoint.setdefault(m.data, self.distance(self.route[m.data - 1]))

        def on_flag(name):
            return lambda m: self.event(name) if m.data else None

        def on_map(m):
            q = m.pose.pose.orientation
            self.map_pose = (m.pose.pose.position.x, m.pose.pose.position.y, 2 * math.atan2(q.z, q.w))
            self.track.append((self.now(),) + self.map_pose[:2] + self.antenna())

        def on_done(m):
            self.done = m.data
        rospy.Subscriber("/campus_3d/test_cmd", Twist, on_command, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber("/outdoor_waypoint_nav/waypoint_reached_index", Int32, on_reached, queue_size=5)
        rospy.Subscriber("/outdoor_waypoint_nav/waypoint_following_status", Bool, on_done, queue_size=5)
        rospy.Subscriber("/outdoor_waypoint_nav/home_navigation_status", Bool, lambda m: setattr(self, "home", m.data), queue_size=5)
        rospy.Subscriber("/outdoor_waypoint_nav/navigation_ready_obstacle", Bool, on_flag("navigation ready"), queue_size=5)
        rospy.Subscriber("/outdoor_waypoint_nav/final/gnss_initialized", Bool, on_flag("GNSS initialized"), queue_size=5)
        rospy.Subscriber("/outdoor_waypoint_nav/odometry/gps", rospy.AnyMsg, lambda m: self.event("map origin"), queue_size=5)
        rospy.Subscriber("/outdoor_waypoint_nav/odometry/filtered_map", Odometry, on_map, queue_size=5)

        def quaternion(message, yaw):
            message.z, message.w = math.sin(yaw / 2), math.cos(yaw / 2)

        def move():
            last, tick = time.monotonic(), 0
            while not self.stop.is_set():
                time.sleep(0.01)
                now = time.monotonic()
                with self.lock:
                    v, w = self.command if now - self.received < 0.5 else (0.0, 0.0)
                    if self.by_hand is not None:
                        v, w = self.by_hand, 0.0
                    self.robot.step(v, w, min(0.05, now - last))
                    pose = (self.robot.x, self.robot.y, self.robot.yaw, self.robot.v, self.robot.w)
                last = now
                tick += 1
                if tick % 2:
                    continue
                stamp = rospy.Time.now()
                odom = Odometry(header=Header(stamp=stamp, frame_id="odom"), child_frame_id="base_link")
                odom.pose.pose.orientation.w = 1.0
                odom.twist.twist.linear.x, odom.twist.twist.angular.z = pose[3:]
                odom.twist.covariance = [0.001 if i % 7 == 0 else 0.0 for i in range(36)]
                pubs["odom"].publish(odom)
                if self.imu:
                    # The heading still turns to its true value during the first seconds.
                    wrong = math.radians(30) * max(0.0, 1 - self.now() / self.options.settle)
                    imu = Imu(header=Header(stamp=stamp, frame_id="imu_link"))
                    quaternion(imu.orientation, pose[2] + self.imu_offset + wrong)
                    imu.angular_velocity.z, imu.linear_acceleration.z = pose[4], 9.81
                    imu.orientation_covariance = imu.angular_velocity_covariance = imu.linear_acceleration_covariance = \
                        [0.1, 0, 0, 0, 0.1, 0, 0, 0, 0.1]
                    pubs["imu"].publish(imu)
                if tick % 40 == 0 and self.gps:
                    sigma = 0.05 if self.rtk else 1.5
                    if self.options.case == "gps_worse":   # wanders by about 1.5 m within a minute
                        self.bias = 0.995 * self.bias + self.random.normal(0, 0.12, 2)
                    error = self.random.normal(0, 0.01, 2) if self.rtk else self.bias + self.jump + self.random.normal(0, 0.05, 2)
                    fix = NavSatFix(header=Header(stamp=stamp, frame_id="gps_link"))
                    fix.status.status = 2 if self.rtk else 0
                    fix.latitude, fix.longitude = self.to_latlon(*(self.antenna() + error))
                    fix.position_covariance = [sigma ** 2, 0, 0, 0, sigma ** 2, 0, 0, 0, 4 * sigma ** 2]
                    fix.position_covariance_type = 2
                    pubs["fix"].publish(fix)
                if tick % 10 == 0:
                    self.log.append((self.now(),) + pose + (v, w, clearance(*pose[:3], self.boxes)))

        def scan():
            fields = [PointField(n, 4 * i, PointField.FLOAT32, 1) for i, n in enumerate(("x", "y", "z", "intensity"))]
            start = time.monotonic()
            while not self.stop.is_set():
                stamp = rospy.Time.now()
                with self.lock:
                    pose = (self.robot.x, self.robot.y, self.robot.yaw)
                points = lidar.scan(pose, self.boxes)
                start = max(start + 0.1, time.monotonic() - 0.1)
                time.sleep(max(0.0, start - time.monotonic()))
                cloud = PointCloud2(header=Header(stamp=stamp, frame_id="rslidar"), height=1, width=len(points), fields=fields,
                                    point_step=16, row_step=16 * len(points), is_dense=True)
                cloud.data = np.hstack([points, np.zeros((len(points), 1))]).astype(np.float32).tobytes()
                pubs["cloud"].publish(cloud)
        self.threads = [threading.Thread(target=f, daemon=True) for f in (move, scan)]
        for thread in self.threads:
            thread.start()

    def map_error(self):
        """(heading error of the map in degrees, position error of the map EKF in m: now, largest)."""
        import rospy
        from geographic_msgs.msg import GeoPoint
        from robot_localization.srv import FromLL
        rospy.wait_for_service("/outdoor_waypoint_nav/fromLL", 5.0)
        convert = rospy.ServiceProxy("/outdoor_waypoint_nav/fromLL", FromLL)

        def in_map(x, y):
            latitude, longitude = self.to_latlon(x, y)
            p = convert(GeoPoint(latitude=latitude, longitude=longitude)).map_point
            return p.x, p.y
        a, b = in_map(0, 0), in_map(100, 0)
        turned = math.atan2(b[1] - a[1], b[0] - a[0]) - self.imu_offset
        # Error of the map EKF since the map exists: the same turn and shift for the true positions.
        track = np.array([t for t in self.track if t[0] > self.events["map origin"] + 3.0])
        angle = turned + self.imu_offset
        c, s = math.cos(angle), math.sin(angle)
        true = track[:, 3:] @ np.array([[c, s], [-s, c]]) + a
        errors = np.hypot(*(track[:, 1:3] - true).T)
        return (round(math.degrees(math.atan2(math.sin(turned), math.cos(turned))), 1), round(float(errors[-1]), 2),
                round(float(errors.max()), 2))


def ros_processes(uri, ignore):
    """Processes of this simulation: {pid: command line}."""
    found = {}
    for folder in Path("/proc").glob("[0-9]*"):
        try:
            if ("ROS_MASTER_URI=" + uri).encode() in (folder / "environ").read_bytes().split(b"\0"):
                command = (folder / "cmdline").read_bytes().replace(b"\0", b" ").decode("utf-8", "replace")
                if int(folder.name) not in ignore and command and "rosmaster" not in command and "roscore" not in command \
                        and "/rosout" not in command and not command.startswith("bash --norc"):
                    found[int(folder.name)] = command
        except (OSError, ValueError):
            pass
    return found


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter,
                                     epilog="cases:\n" + "\n".join("  %-16s %s" % item for item in CASES.items()))
    parser.add_argument("case", choices=sorted(CASES))
    parser.add_argument("--mode", choices=("single", "two", "together"), default="single")
    parser.add_argument("--settle", type=float, default=10.0, help="s until the IMU heading is right")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--launch", nargs="*", default=[], help="more arguments for final_3D.launch")
    parser.add_argument("--folder", help="folder for logs and results")
    options = parser.parse_args()
    case, single = options.case, options.mode == "single"
    folder = Path(options.folder or tempfile.mkdtemp(prefix="warthog_3d_launch_")).resolve()
    folder.mkdir(parents=True, exist_ok=True)
    sock = socket.socket()
    sock.bind(("127.0.0.1", 0))
    port = sock.getsockname()[1]
    sock.close()
    uri = "http://127.0.0.1:%d" % port
    os.environ.update(ROS_MASTER_URI=uri, ROS_IP="127.0.0.1", ROS_HOSTNAME="127.0.0.1",
                      ROS_HOME=str(folder / "ros"), ROS_LOG_DIR=str(folder / "logs"))
    master = subprocess.Popen(["roscore", "-p", str(port)], stdout=open(folder / "master.log", "w"), stderr=subprocess.STDOUT,
                              start_new_session=True)
    ignore = {os.getpid(), master.pid}
    checks, result, terminals = {}, dict(case=case, mode=options.mode), []

    def check(name, passed):
        checks[name] = bool(passed)

    try:
        time.sleep(2.0)
        import rospkg
        package = rospkg.RosPack().get_path("outdoor_waypoint_nav")
        c, s = math.cos(HEADING), math.sin(HEADING)
        route = [(c * x - s * y, s * x + c * y) for x, y in ROUTE]
        boxes = []
        for x0, y0, x1, y1, height in BOXES:
            x, y = (x0 + x1) / 2, (y0 + y1) / 2
            boxes.append(box(c * x - s * y, s * x + c * y, x1 - x0, y1 - y0, height))
        world = World(options, route, boxes)
        world.connect()
        (folder / "route.txt").write_text("\n".join("%.10f %.10f" % world.to_latlon(*p) for p in route) + "\n")

        offset_file = folder / "ros" / OFFSET_FILE
        offset_file.parent.mkdir(exist_ok=True)

        def remembered():
            return json.loads(offset_file.read_text())["offset_deg"]
        if not case.startswith("first_"):   # an earlier start since the computer was switched on
            offset_file.write_text(json.dumps(dict(
                offset_deg=math.degrees(-world.imu_offset) + (33.5 if case == "zero_changed" else 0.0), source="mô phỏng", time="hôm nay",
                boot_id=Path("/proc/sys/kernel/random/boot_id").read_text().strip())))

        def inside(name):   # the launch files take folders relative to the package
            return "/" + os.path.relpath(str(folder / name), package)
        first = ["roslaunch", "outdoor_waypoint_nav", "final_3D.launch", "run_lidar:=false", "run_imu:=false", "run_gps:=false",
                 "launch_rviz:=false", "record_data:=false", "command_output_topic:=/campus_3d/test_cmd"] + options.launch
        scenario = ["waypoint_file:=" + inside("route.txt"), "evaluation_output_dir:=" + inside("reports"),
                    "trajectory_output_dir:=" + inside("runs")]
        second = ["roslaunch", "outdoor_waypoint_nav", "scenario_final_3D.launch"] + scenario
        if case == "wrong_argument":
            first.append("max_sped:=0.5")
        if case == "fixed_offset":
            first.append("auto_heading:=false")
        one = two = None

        def open_terminal(name):
            terminals.append(Terminal(folder / (name + ".log")))
            return terminals[-1]
        world.start = time.monotonic()
        keyboard = open_terminal("terminal1")
        launch1 = None
        if case == "no_terminal":
            launch1 = subprocess.Popen(first + scenario, stdin=subprocess.DEVNULL, stdout=open(folder / "launch.log", "w"),
                                       stderr=subprocess.STDOUT, start_new_session=True)
        else:
            keyboard.type(" ".join(first + (scenario if single else ["run_scenario:=false"])) + "\n")
        one = keyboard
        if options.mode == "together":
            two = keyboard = open_terminal("terminal2")
            two.type(" ".join(second) + "\n")

        def wait(condition, timeout):
            limit = time.monotonic() + timeout
            while time.monotonic() < limit:
                if condition():
                    return True
                time.sleep(0.05)
            return False

        def finish():
            """Ends a launch that is still running, for the cases that end otherwise."""
            for terminal in terminals:
                if terminal.shell.poll() is None:
                    terminal.type("\x03")
        prompt = r"PROMPT> $"

        def stops(name, action, terminal, seconds=25.0):
            """The action has to stop the robot and all processes, and to leave a usable terminal."""
            begin, x, y, t = len(terminal.text), world.robot.x, world.robot.y, world.now()
            result["speed at " + name] = round(world.robot.v, 2)
            action()
            seen = {}   # process: time after which it was gone

            def ended():
                running = ros_processes(uri, ignore)
                for line in running.values():
                    name = re.search(r"__name:=(\S+)", line)
                    seen[name.group(1) if name else line[:60]] = round(world.now() - t, 1)
                return not running
            gone = wait(ended, seconds)
            result["s to end"] = round(world.now() - t, 1)
            result["slowest"] = sorted(seen.items(), key=lambda item: -item[1])[:5]
            left = ros_processes(uri, ignore)
            check("no process left", gone)
            if left:
                result["left"] = sorted(left.values())
            result["last command after s"] = round(max(0.0, getattr(world, "last_motion", t) - t), 2)
            time.sleep(1.0)
            result["rolled m"] = round(math.hypot(world.robot.x - x, world.robot.y - y), 2)
            # A scenario that fails first ends its own nodes, which takes some seconds.
            check("robot stands", abs(world.robot.v) < 0.02 and result["rolled m"] < (4.0 if name in ("crash", "zero_changed") else 1.5))
            if name not in ("hang_up", "no_terminal"):
                terminal.type("\n")   # the last messages may follow the prompt
                check("prompt is back", terminal.wait(prompt, 3.0, begin))
                begin = len(terminal.text)
                terminal.type("stty -a\n")
                time.sleep(0.5)
                state = terminal.text[begin:]
                check("terminal is normal", re.search(r"(?<!-)icanon", state) and re.search(r"\Wecho\W", state) and " -echo " not in state
                      and re.search(r"(?<!-)isig", state) and "susp = ^Z" in state and "quit = ^\\" in state)

        if case == "ctrl_c_waiting":
            time.sleep(9.0)
            check("scenario not started", "Bước 2/2" not in one.text)
            stops("ctrl_c", lambda: one.type("\x03"), one)
            return report(world, checks, result, folder)
        if case == "early_keys":
            for _ in range(8):
                time.sleep(1.0)
                one.type("rh")
        if case == "late_imu":
            time.sleep(25.0)
            check("scenario waits for the IMU", one.wait("Vẫn đang chờ", 30) and "Bước 2/2" not in one.text)
            world.imu = True

        if case == "scenario_first":
            time.sleep(8.0)
            two = keyboard = open_terminal("terminal2")
            two.type(" ".join(second) + "\n")
        check("navigation ready", wait(lambda: "navigation ready" in world.events, 60 + options.settle))
        if case == "late_rtk":
            time.sleep(6.0)
            check("scenario waits for RTK", "Bước 2/2" not in one.text and "map origin" not in world.events)
            world.rtk = True
        if case.startswith("first_"):   # backwards, away from the boxes; way point 1 is at the start
            check("the operator is told", one.wait("Chưa biết gốc IMU", 15) and one.wait("chưa có hướng thật", 15))
            check("scenario waits for the heading", "Bước 2/2" not in one.text and "map origin" not in world.events)
            world.by_hand = -1.0
            check("heading found while driving", one.wait(r"\[căn hướng\] Xong \(vệt GPS", 60))
            result["driven by hand m"] = round(math.hypot(world.robot.x, world.robot.y), 1)
            time.sleep(1.0)
            check("scenario waits for standing", "Bước 2/2" not in one.text)
            world.by_hand = 0.0
            time.sleep(1.0)
            world.by_hand = None
        elif case != "fixed_offset":
            check("remembered heading used", "Xong (số đã nhớ" in one.text)
        if case == "no_gps":
            time.sleep(45.0)
            check("scenario waits for GPS", "Chưa nhận được GPS sau" in one.text and "map origin" not in world.events
                  and "SẴN SÀNG" not in one.text)
            world.gps = True
        if options.mode == "two":   # as on 2026-12-30: 6.8 s after NAVIGATION READY
            time.sleep(6.8)
            two = keyboard = open_terminal("terminal2")
            two.type(" ".join(second) + "\n")
        elif case == "scenario_first":
            check("no second scenario", one.wait("đã chạy ở terminal khác", 25) and "Bước 2/2" not in one.text)
        elif single and case != "no_terminal":
            check("scenario started", one.wait("Bước 2/2", 40))
            world.event("scenario started")
        if case == "ctrl_c_starting":
            time.sleep(1.0 + 0.5 * options.seed)
            check("not ready yet", "SẴN SÀNG" not in one.text)
            stops("ctrl_c", lambda: one.type("\x03"), one)
            return report(world, checks, result, folder)
        if case == "wrong_argument":
            check("misspelt argument reported", "'max_sped'" in one.text)
        if single and case not in ("no_terminal", "scenario_first"):
            check("ready message", one.wait("SẴN SÀNG", 60))
            world.event("ready message")
        else:
            check("GNSS initialized", wait(lambda: "GNSS initialized" in world.events, 60))
        if case == "second_terminal":
            two = keyboard = open_terminal("terminal2")
            two.type(" ".join(second) + "\n")
            # Two scenarios push each other out. Everything has to stop, with the reason.
            check("reason is told", one.wait("ở terminal khác: không cần nữa", 40))
            check("first launch ends", wait(lambda: not any("final_3D.launch run_lidar" in p for p in ros_processes(uri, ignore).values()), 25))
            stops("ctrl_c", lambda: two.type("\x03"), two)
            return report(world, checks, result, folder)
        time.sleep(2.0)
        check("does not move by itself", "first command" not in world.events)
        wait(lambda: "map origin" in world.events, 10)
        if case == "no_terminal":
            check("GNSS initialized", wait(lambda: "GNSS initialized" in world.events, 60))
            time.sleep(6.0)
            world.joy(5)
        else:
            keyboard.type("r")
        check("starts to drive", wait(lambda: "first command" in world.events, 20))
        if case == "zero_changed":
            check("alarm", one.wait("GPS lệch", 40))
            result["driven until the alarm m"] = round(math.hypot(world.robot.x, world.robot.y), 1)
            stops(case, lambda: None, one)
            check("reason is told", "Bản đồ GPS bị xoay sai" in one.text)
            result["remembered off deg"] = round(remembered() + math.degrees(world.imu_offset), 1)
            check("right heading remembered", abs(result["remembered off deg"]) < 8.0)
            begin = len(one.text)
            world.events.clear()
            world.track.clear()
            one.type(" ".join(first + scenario) + "\n")
            check("second start ready", one.wait("SẴN SÀNG", 90, begin))
            wait(lambda: "map origin" in world.events, 10)
            time.sleep(3.0)
            keyboard.type("r")
            check("drives again", wait(lambda: "first command" in world.events, 20))
        result["map turned deg"], result["map EKF off m"], _ = world.map_error()
        check("map heading", abs(result["map turned deg"]) < {"first_ordinary": 8.0, "zero_changed": 8.0, "first_start": 3.0}.get(case, 2.0))
        if case.startswith("first_"):
            result["remembered off deg"] = round(remembered() + math.degrees(world.imu_offset), 1)
            check("heading remembered", abs(result["remembered off deg"]) < 8.0)

        driving = lambda: world.reached >= 1 and world.robot.v > 0.5
        if case == "gps_worse":
            wait(lambda: driving() and math.hypot(world.robot.x, world.robot.y) > 6, 40)
            world.rtk = False
            time.sleep(4.0)
            world.jump = np.array([7.0, -5.0])
            time.sleep(1.0)
            world.jump = np.zeros(2)
            world.gps = False
            time.sleep(10.0)
            world.gps = True
        if case not in ("drive", "ordinary_gps", "first_start", "first_ordinary", "gps_worse", "late_rtk", "fixed_offset", "odd_keys"):
            # The others drive the whole route.
            check("drives", wait(lambda: driving() and math.hypot(world.robot.x, world.robot.y) > 9, 40))
            if two is not None:   # the robot drives on until the first launch ends, too
                begin = len(two.text)
                two.type("\x03")
                check("second terminal ends", two.wait(prompt, 25, begin))
                check("first launch stays", any("final_3D.launch" in p for p in ros_processes(uri, ignore).values()))
            if case == "crash" or case == "starter_killed":
                name = "final_gnss_gate_teb.py" if case == "crash" else "start_scenario_3d.py"
                pids = [p for p, line in ros_processes(uri, ignore).items() if name in line]
                check("one process to kill", len(pids) == 1)
                stops(case, lambda: os.kill(pids[0], signal.SIGKILL), one)
            elif case == "hang_up":
                stops("hang_up", one.close, one)
            elif case == "no_terminal":
                stops("no_terminal", lambda: launch1.send_signal(signal.SIGINT), one)
            else:
                stops("ctrl_c", lambda: one.type("\x03"), one)
            return report(world, checks, result, folder)
        if case == "odd_keys":
            wait(driving, 40)
            for keys in ("\x1b[B", "\x1b[H", "\x1b[A\x1b[A", "\x1a", "\x13", "\x1c", "?"):
                keyboard.type(keys)
                time.sleep(1.0)
            check("odd keys change nothing", world.robot.v > 0.3 and "Sent Joy button for key: b" not in one.text
                  and "Sent Joy button for key: h" not in one.text)
            check("menu shown again", "xem lại các phím" in one.text)
        check("route completed", wait(lambda: world.done, 120))
        world.event("route completed")
        time.sleep(0.5)
        result["WP errors m"] = world.at_waypoint
        result["end error m"] = world.distance(route[-1])
        check("stops at the last way point", result["end error m"] < (1.8 if world.rtk else 5.0))
        result["map EKF off at end m"], result["largest m"] = world.map_error()[1:]
        check("map EKF", result["largest m"] < (0.6 if world.rtk else 4.0))
        check("no false alarm", "GPS lệch" not in one.text and "GPS thường lệch" not in one.text)
        if case in ("drive", "first_start"):
            result["remembered off at end deg"] = round(remembered() + math.degrees(world.imu_offset), 1)
            check("finer heading remembered", "vệt RTK dài" in offset_file.read_text() and abs(result["remembered off at end deg"]) < 2.0)
        if case == "drive":
            time.sleep(4.0)
            keyboard.type("h")
            check("home completed", wait(lambda: world.home, 120))
            world.event("home completed")
            result["home error m"] = world.distance((0, 0))
            check("stops at home", result["home error m"] < 1.8)
        time.sleep(4.0)
        if two is not None:
            begin = len(two.text)
            two.type("\x03")
            check("second terminal ends", two.wait(prompt, 25, begin))
            check("first launch stays", any("final_3D.launch" in p for p in ros_processes(uri, ignore).values()))
        stops("ctrl_c", lambda: one.type("\x03"), one)
        return report(world, checks, result, folder)
    finally:
        try:
            finish()
        except (NameError, OSError):
            pass
        limit = time.monotonic() + 25
        while ros_processes(uri, ignore) and time.monotonic() < limit:
            time.sleep(0.5)
        for pid in ros_processes(uri, ignore):   # only processes of this private master
            os.kill(pid, signal.SIGKILL)
        for terminal in terminals:
            terminal.shell.kill()
        master.send_signal(signal.SIGINT)
        master.wait(15)


def report(world, checks, result, folder):
    world.stop.set()
    data = np.array(world.log)
    gap = data[:, 8].min()
    checks["no contact"] = bool(gap > 0)
    result["gap m"] = round(float(gap), 2)
    result["driven m"] = round(float((np.abs(data[:, 4]) * np.diff(data[:, 0], prepend=data[0, 0])).sum()), 1)
    result["events"] = world.events
    result["reports"] = sorted(str(p.relative_to(folder)) for name in ("reports", "runs") for p in (folder / name).rglob("*") if p.is_file())
    if "first command" in world.events:
        checks["results written"] = any(p.endswith(".csv") for p in result["reports"]) and any(p.endswith(".png") for p in result["reports"])
    np.savez(folder / "motion.npz", motion=data)
    failed = [name for name, passed in checks.items() if not passed]
    result = dict(ok=not failed, failed=failed, **result, passed=len(checks) - len(failed), folder=str(folder))
    (folder / "result.json").write_text(json.dumps(result, indent=1))
    print(json.dumps(result), flush=True)
    return 0 if not failed else 1


if __name__ == "__main__":
    sys.exit(main())
