#!/usr/bin/env python3
"""Starts scenario_final_3D.launch when final_3D.launch is ready for it.

This is the second terminal of the old two-launch start. The scenario owns the
GNSS gate, and with the first fix that passes the gate navsat computes the map
origin from the heading of the EKF and of the IMU. While these still differ the
whole map comes out turned: by 118 degrees in the simulation of a late IMU.

Order: navigation ready -> heading offset of the IMU known (heading_align.py) ->
precise RTK, or rtk_wait seconds without it -> scenario.

The scenario runs in a child roslaunch. Both end together: Ctrl+C stops all, and
when the scenario fails this required node ends, which stops the robot as well.
"""
import signal
# Until everything is set up, Ctrl+C simply ends the process: there is nothing to
# clean up yet, and Python can lose a KeyboardInterrupt that comes during an import.
signal.signal(signal.SIGINT, signal.SIG_DFL)

import ctypes
import math
import os
import shlex
import socket
import subprocess
import sys
import termios
import time
import xmlrpc.client

import rosgraph
import roslaunch
import rospy
from roslaunch import arg_dump, config, node_args, rlutil
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import Bool

GATE_NODE = "/final_gnss_gate_3D"
KEYBOARD_NODE = "/outdoor_waypoint_nav/keyboard_waypoint_control"
PRECISE_SIGMA = 0.20      # m, as recovery_max_horizontal_stddev_m of the scenario
PRECISE_FIXES = 3         # in a row
REPORT_PERIOD = 10.0      # s between two messages while waiting
NODE_START_TIME = 1.0     # s from the registration of a node until it listens
STANDING_TIME = 1.0       # s; while turning, the EKF heading is up to 7 degrees behind the IMU
# roslaunch gives this node 15 s to end, so the scenario has to be faster.
CHILD_SIGINT_TIMEOUT, CHILD_SIGTERM_TIMEOUT = 11.0, 2.0
PR_SET_PDEATHSIG = 1
LIBC = ctypes.CDLL(None)


def precise_rtk(fix):
    """The same test as in final_gnss_gate.py."""
    if fix.status.status < NavSatStatus.STATUS_GBAS_FIX or not math.isfinite(fix.latitude + fix.longitude):
        return False
    if fix.position_covariance_type == NavSatFix.COVARIANCE_TYPE_UNKNOWN:
        return False
    variance = max(fix.position_covariance[0], fix.position_covariance[4])
    return math.isfinite(variance) and 0.0 <= variance <= PRECISE_SIGMA ** 2


def split_arguments(argv, scenario_file):
    """(arguments for the scenario, names that nobody knows) of a roslaunch command line.

    roslaunch ignores a name that its launch file does not declare without a word,
    so scenario arguments given to final_3D.launch would be lost silently.
    """
    given = [word for word in argv if ":=" in word and not word.startswith("_")]
    if not given:
        return [], []
    scenario = arg_dump.get_args([scenario_file])
    _, words = roslaunch._get_optparse().parse_args(argv)
    parent = arg_dump.get_args(rlutil.resolve_launch_arguments(words))
    names = [word.split(":=", 1)[0] for word in given]
    return ([word for word, name in zip(given, names) if name in scenario and name not in parent],
            [name for name in names if name not in scenario and name not in parent])


def parent_command_line():
    """Arguments of the roslaunch that started this node."""
    with open("/proc/%d/cmdline" % os.getppid(), "rb") as handle:
        words = handle.read().decode("utf-8", "replace").rstrip("\0").split("\0")
    for i, word in enumerate(words[:3]):
        if os.path.basename(word) == "roslaunch":
            return words[i + 1:]
    return []


def node_address(name):
    try:
        return rosgraph.Master(rospy.get_name()).lookupNode(name)
    except (rosgraph.MasterException, OSError):
        return None


def scenario_running():
    """True when a scenario started somewhere else answers."""
    address = node_address(GATE_NODE)
    try:
        return address is not None and xmlrpc.client.ServerProxy(address).getPid(rospy.get_name())[0] == 1
    except (OSError, xmlrpc.client.Error):
        return False


class ScenarioStarter:
    def __init__(self, has_terminal):
        # The signal handler of rospy calls the master and locks up when the signal
        # interrupts another call to it, so here a signal only sets a flag.
        rospy.init_node("start_scenario_3d", disable_signals=True)
        self.stopping = False
        for number in (signal.SIGINT, signal.SIGTERM):
            signal.signal(number, lambda *_: setattr(self, "stopping", True))
        self.has_terminal = has_terminal
        self.scenario_file = rospy.get_param("~scenario_file")
        self.use_guard = rospy.get_param("~wait_for_navigation_ready", True)
        self.rtk_wait = max(0.0, float(rospy.get_param("~rtk_wait", 15.0)))
        self.wait_for_heading = rospy.get_param("~wait_for_heading", False)
        self.heading, self.last_motion = False, time.monotonic()
        self.heading_wrong = False
        self.child = None
        self.nodes = {}   # node of the scenario: address of an earlier node of that name
        self.ready = self.initialized = self.move_base = self.map_pose = self.terrain = False
        self.gps_seen, self.precise_fixes = False, 0
        rospy.Subscriber("/outdoor_waypoint_nav/navigation_ready_obstacle", Bool,
                         lambda m: setattr(self, "ready", m.data), queue_size=1)
        rospy.Subscriber("/outdoor_waypoint_nav/final/gnss_initialized", Bool,
                         lambda m: setattr(self, "initialized", m.data), queue_size=1)
        rospy.Subscriber("/gps/fix", NavSatFix, self.on_fix, queue_size=5)
        rospy.Subscriber("/warthog_velocity_controller/odom", Odometry, self.on_wheels, queue_size=5)
        self.watch("/outdoor_waypoint_nav/heading_offset", "heading")
        self.watch("/outdoor_waypoint_nav/heading_wrong", "heading_wrong")
        self.watch("/move_base/status", "move_base")
        self.watch("/outdoor_waypoint_nav/odometry/filtered_map", "map_pose")
        self.watch("/campus_3d/terrain_map", "terrain")

    def watch(self, topic, name):
        """Sets the attribute with the first message, then stops listening."""
        def callback(_message):
            setattr(self, name, True)
            subscriber.unregister()
        subscriber = rospy.Subscriber(topic, rospy.AnyMsg, callback, queue_size=1)

    def on_fix(self, fix):
        self.gps_seen = True
        self.precise_fixes = self.precise_fixes + 1 if precise_rtk(fix) else 0

    def on_wheels(self, odometry):
        if max(abs(odometry.twist.twist.linear.x), abs(odometry.twist.twist.angular.z)) > 0.02:
            self.last_motion = time.monotonic()

    def running(self):
        return not self.stopping and not rospy.is_shutdown()

    def wait_until(self, condition, message, limit=float("inf")):
        """False when the time is over or everything is stopping."""
        start = time.monotonic()
        report = start + REPORT_PERIOD
        while self.running():
            now = time.monotonic()
            if condition():
                return True
            if now - start >= limit:
                return False
            if now >= report:
                rospy.logwarn("[1 launch] Vẫn đang chờ %.0f s: %s", now - start, message())
                report = now + REPORT_PERIOD
            time.sleep(0.1)
        return False

    def localized(self):
        return self.ready if self.use_guard else self.move_base and self.map_pose

    def localization_message(self):
        if not self.use_guard:
            return "chưa có " + ("vị trí map" if self.move_base else "move_base")
        return "định vị chưa ổn định, để xe đứng yên. Lý do ở dòng 'Navigation locked' phía trên."

    def heading_known(self):
        return self.heading and time.monotonic() - self.last_motion > STANDING_TIME

    def heading_message(self):
        return "đã có hướng thật, dừng xe để chạy tiếp." if self.heading else \
            "chưa có hướng thật của xe. Lý do ở dòng '[căn hướng]' phía trên."

    def scenario_arguments(self):
        try:
            arguments, unknown = split_arguments(parent_command_line(), self.scenario_file)
        except Exception as error:   # any problem of a launch file or a private roslaunch function
            rospy.logerr("[1 launch] Không đọc được tham số dòng lệnh (%s). Scenario chạy với mặc định.", error)
            return []
        for name in unknown:
            rospy.logerr("[1 launch] KHÔNG launch nào có tham số '%s': nó bị bỏ qua, xem lại chính tả.", name)
        return arguments

    def start_scenario(self, arguments):
        def end_with_this_node():
            LIBC.prctl(PR_SET_PDEATHSIG, signal.SIGTERM)
        command = ["roslaunch", "--no-summary", "--sigint-timeout=%g" % CHILD_SIGINT_TIMEOUT,
                   "--sigterm-timeout=%g" % CHILD_SIGTERM_TIMEOUT, self.scenario_file] + arguments
        rospy.loginfo("[1 launch] Bước 2/2: chạy %s %s", os.path.basename(self.scenario_file),
                      " ".join(shlex.quote(argument) for argument in arguments))
        try:
            nodes = node_args.get_node_list(config.load_config_default([(self.scenario_file, arguments)], None, verbose=False,
                                                                       assign_machines=False))
        except roslaunch.RLException:
            nodes = []   # the child reports the error
        self.nodes = {name: node_address(name) for name in nodes if self.has_terminal or name != KEYBOARD_NODE}
        # Its own session: only this node tells it to stop, once.
        self.child = subprocess.Popen(command, start_new_session=True, preexec_fn=end_with_this_node)

    def missing_nodes(self):
        return [name for name, earlier in self.nodes.items() if node_address(name) in (None, earlier)]

    def child_running(self):
        return self.child.poll() is None

    def run(self):
        arguments = self.scenario_arguments()   # wrong names are reported at once
        rospy.loginfo("[1 launch] Bước 1/2: chờ định vị ổn định, xe đứng yên. Scenario tự chạy sau đó.")
        if not self.wait_until(self.localized, self.localization_message):
            return 0
        if self.wait_for_heading and not self.wait_until(self.heading_known, self.heading_message):
            return 0
        if not self.wait_until(lambda: self.precise_fixes >= PRECISE_FIXES, lambda: "chưa có RTK chính xác.", self.rtk_wait):
            if not self.running():
                return 0
            rospy.logwarn("[1 launch] %s sau %.0f s, vẫn chạy tiếp.",
                          "GPS chưa đạt RTK chính xác" if self.gps_seen else "Chưa nhận được GPS", self.rtk_wait)
        if scenario_running():
            rospy.logwarn("[1 launch] scenario_final_3D.launch đã chạy ở terminal khác, không chạy thêm.")
            return self.idle()
        self.start_scenario(arguments)
        # A key pressed before the nodes listen would be lost.
        if self.wait_until(lambda: not self.child_running() or not (self.missing_parts() or self.missing_nodes()),
                           self.missing_message) and self.child_running():
            time.sleep(NODE_START_TIME)
            rospy.loginfo("\033[1;32m[1 launch] SẴN SÀNG. r = chạy route, h = về WP1, ? = xem các phím, "
                          "Ctrl+C = dừng xe và tắt tất cả.\033[0m")
        while self.running() and self.child_running() and not self.heading_wrong:
            time.sleep(0.1)
        if not self.running():
            return 0
        if self.heading_wrong:
            rospy.logfatal("[1 launch] Bản đồ GPS bị xoay sai so với IMU nên xe sẽ đi sai hướng: tắt tất cả. Góc mới đã được nhớ, "
                           "chạy lại lệnh cũ là đúng.")
            return 1
        rospy.logfatal("[1 launch] scenario_final_3D.launch đã dừng (mã %s). Tắt tất cả để xe không chạy tiếp. "
                       "Nếu bạn vừa chạy nó ở terminal khác: không cần nữa, final_3D.launch đã tự chạy nó.",
                       self.child.returncode)
        return 1

    def missing_parts(self):
        return [name for name, present in (("GPS (chưa có gốc bản đồ)", self.initialized),
                                           ("định vị ổn định", self.localized()),
                                           ("bản đồ LiDAR", self.terrain)) if not present]

    def missing_message(self):
        return "chưa có " + ", ".join(self.missing_parts() + self.missing_nodes()) + ". Chưa bấm r được."

    def idle(self):
        while self.running():
            time.sleep(0.1)
        return 0

    def stop_scenario(self):
        if self.child is None or not self.child_running():
            return
        # For roslaunch the same as SIGINT, which gets lost while it still imports.
        self.child.send_signal(signal.SIGTERM)
        try:
            self.child.wait(CHILD_SIGINT_TIMEOUT + CHILD_SIGTERM_TIMEOUT + 1.0)
        except subprocess.TimeoutExpired:
            pass   # it is already killing its last nodes and ends on its own


def main():
    socket.setdefaulttimeout(3.0)   # for scenario_running()
    sys.stdout.reconfigure(line_buffering=True)   # also shows the messages at once through "| tee"
    try:
        terminal = termios.tcgetattr(0)
    except termios.error:
        terminal = None
    starter = ScenarioStarter(terminal is not None)
    try:
        return starter.run()
    finally:
        starter.stop_scenario()
        if terminal is not None:   # in case the keyboard node was killed
            termios.tcsetattr(0, termios.TCSANOW, terminal)
        rospy.signal_shutdown("finished")


if __name__ == "__main__":
    sys.exit(main())
