#!/usr/bin/env python3
"""Sole autonomous Twist output for the new 3D flow; uses measurement timestamps."""
import math
import threading
import time

import rospy
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, Imu
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, SetBoolResponse


class CommandGuard:
    def __init__(self):
        self.lock = threading.RLock()
        self.enabled = bool(rospy.get_param("~enabled_on_start", True))
        self.require_ready = bool(rospy.get_param("~require_navigation_ready", True))
        self.ready = not self.require_ready
        self.estop = False
        self.home_stop = False
        self.home_goal_seen = False
        self.home_release = False
        self.home_started = rospy.Time(0)
        self.operator_until = 0.0
        self.command = None
        self.received = 0.0
        self.measurements = {}
        self.sensor_timeout = float(rospy.get_param("~sensor_timeout", 0.5))
        self.command_timeout = float(rospy.get_param("~command_timeout", 0.3))
        self.max_linear = float(rospy.get_param("~max_speed", 0.5))
        self.max_angular = float(rospy.get_param("~max_yaw_rate", 0.5))
        self.allow_reverse = bool(rospy.get_param("~two_way_drive", True))
        # Same ramp as cmdVelSafetyBridge of system_campus_outdoor.launch: it is
        # applied while tracking only, every stop reason still stops at once.
        self.max_accel = float(rospy.get_param("~max_accel", 0.5))
        self.max_yaw_accel = float(rospy.get_param("~max_yaw_accel", 1.5))
        # Slowing down may be faster: pathFollower decides when it has to be.
        self.max_decel = max(self.max_accel, float(rospy.get_param("~max_decel", self.max_accel)))
        self.ramp = (0.0, 0.0)
        self.last_update = time.monotonic()
        if min(self.sensor_timeout, self.command_timeout, self.max_linear, self.max_angular,
               self.max_accel, self.max_yaw_accel) <= 0:
            raise ValueError("Command guard timeouts and limits must be positive")
        self.output = rospy.Publisher(rospy.get_param("~output_topic", "/cmd_vel"), Twist, queue_size=1)
        self.status = rospy.Publisher("~status", String, queue_size=1, latch=True)
        self.last_reason = None
        self.subscribers = [
            rospy.Subscriber("/cmd_vel_raw_obstacle", Twist, self.command_cb, queue_size=1),
            rospy.Subscriber("/campus_3d/operator_stop", Twist, self.operator_cb, queue_size=1),
            rospy.Subscriber("/outdoor_waypoint_nav/navigation_ready_obstacle", Bool, self.ready_cb, queue_size=1),
            rospy.Subscriber("/campus_3d/emergency_stop", Bool, self.estop_cb, queue_size=1),
            rospy.Subscriber("/outdoor_waypoint_nav/final/home_stop_active", Bool, self.home_cb, queue_size=1),
            rospy.Subscriber("/move_base/current_goal", PoseStamped, self.goal_cb, queue_size=1),
        ]
        for key, topic, kind in [
            ("cloud", rospy.get_param("~cloud_topic", "/rslidar_points"), PointCloud2),
            ("terrain", "/campus_3d/terrain_map", PointCloud2),
            ("state", "/campus_3d/state_estimation", Odometry),
            ("odom", rospy.get_param("~odom_topic", "/outdoor_waypoint_nav/odometry/filtered"), Odometry),
            ("imu", rospy.get_param("~imu_topic", "/imu/data_new"), Imu),
        ]:
            self.subscribers.append(rospy.Subscriber(topic, kind, self.measurement_cb, callback_args=key, queue_size=1))
        self.enable_service = rospy.Service("~set_enabled", SetBool, self.enable_cb)
        self.timer = rospy.Timer(rospy.Duration(1.0 / 30.0), self.update)
        rospy.on_shutdown(lambda: self.output.publish(Twist()))

    def measurement_cb(self, msg, key):
        with self.lock:
            self.measurements[key] = (msg.header.stamp, time.monotonic())

    def command_cb(self, msg):
        with self.lock:
            if not math.isfinite(msg.linear.x) or not math.isfinite(msg.angular.z):
                self.command = None
                return
            self.command = msg
            self.received = time.monotonic()

    def operator_cb(self, _msg):
        with self.lock:
            self.operator_until = time.monotonic() + 0.30
            self.command = None
            self.output.publish(Twist())

    def ready_cb(self, msg):
        with self.lock:
            self.ready = bool(msg.data) or not self.require_ready
            if not self.ready:
                self.command = None
                self.output.publish(Twist())

    def estop_cb(self, msg):
        with self.lock:
            self.estop = bool(msg.data)
            self.command = None
            self.output.publish(Twist())

    def home_cb(self, msg):
        with self.lock:
            if msg.data:
                self.home_stop = True
                self.home_goal_seen = False
                self.home_release = False
                self.home_started = rospy.Time.now()
                self.command = None
                self.output.publish(Twist())
            elif self.home_stop:
                self.home_release = True
                if self.home_goal_seen:
                    self.home_stop = False

    def goal_cb(self, msg):
        with self.lock:
            if self.home_stop and msg.header.stamp >= self.home_started:
                self.home_goal_seen = True
                if self.home_release:
                    self.home_stop = False

    def enable_cb(self, request):
        with self.lock:
            self.enabled = request.data
            self.command = None
            self.output.publish(Twist())
        return SetBoolResponse(success=True, message="3D command output " + ("enabled" if request.data else "disabled"))

    def stop_reason(self, now, mono):
        if not self.enabled:
            return "disabled"
        if self.estop:
            return "emergency_stop"
        if not self.ready:
            return "localization_not_ready"
        if self.home_stop:
            return "waiting_for_home_goal"
        if mono < self.operator_until:
            return "operator_stop"
        for key in ("cloud", "terrain", "state", "odom", "imu"):
            stamp, receipt = self.measurements.get(key, (rospy.Time(0), 0.0))
            age = (now - stamp).to_sec()
            if stamp.is_zero() or age < -0.05 or age > self.sensor_timeout or mono - receipt > self.sensor_timeout:
                return "stale_" + key
        if self.command is None or mono - self.received > self.command_timeout:
            return "stale_command"
        return "tracking"

    @staticmethod
    def approach(current, target, step):
        return current + max(-step, min(step, target - current))

    def update(self, _event):
        with self.lock:
            reason = self.stop_reason(rospy.Time.now(), time.monotonic())
            output = Twist()
            now = time.monotonic()
            dt = min(max(now - self.last_update, 0.0), 0.1)
            self.last_update = now
            # An explicit zero (goal reached or cancelled) is not repeated by
            # move_base: finish its ramp instead of cutting the speed.
            finishing = (reason == "stale_command" and self.command is not None and
                         self.command.linear.x == 0 and self.command.angular.z == 0)
            if reason == "tracking" or finishing:
                minimum = -self.max_linear if self.allow_reverse else 0.0
                linear = max(minimum, min(self.max_linear, self.command.linear.x))
                angular = max(-self.max_angular, min(self.max_angular, self.command.angular.z))
                slowing = not finishing and linear * self.ramp[0] >= 0 and abs(linear) < abs(self.ramp[0])
                output.linear.x = self.approach(self.ramp[0], linear,
                                                (self.max_decel if slowing else self.max_accel) * dt)
                output.angular.z = self.approach(self.ramp[1], angular, self.max_yaw_accel * dt)
            self.ramp = (output.linear.x, output.angular.z)
            self.output.publish(output)
            if reason != self.last_reason:
                self.last_reason = reason
                self.status.publish(String(data=reason))
                rospy.loginfo("3D command guard: %s", reason)


if __name__ == "__main__":
    rospy.init_node("command_guard_3d")
    CommandGuard()
    rospy.spin()
