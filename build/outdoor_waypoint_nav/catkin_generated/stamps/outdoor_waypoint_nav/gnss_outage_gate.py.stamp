#!/usr/bin/env python3
"""Temporarily suppress GNSS fixes for the Scenario 3 dead-reckoning test.

The node normally relays ``input_topic`` to ``output_topic``. After the waypoint
controller confirms that the configured start waypoint has been reached, it
stops publishing NavSatFix messages. It measures the outage length from the
GPS-independent first EKF odometry stream, then resumes relaying raw fixes.

Suppressing messages, rather than publishing a fake valid fix, makes
navsat_transform and the map EKF behave as they would during an actual GNSS
receiver outage.  Recovery waits for consecutive precise RTK samples, while
an odometry watchdog restores GNSS if the independent distance source fails.
"""

import math
import time

import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Bool, Float64, Int32


class GnssOutageGate:
    WAITING = "waiting"
    OUTAGE = "outage"
    WAITING_FOR_RECOVERY = "waiting_for_recovery"
    RECOVERED = "recovered"

    def __init__(self):
        self.input_topic = rospy.get_param("~input_topic", "/gps/fix")
        self.output_topic = rospy.get_param("~output_topic", "/gps/fix_off")
        self.distance_odom_topic = rospy.get_param(
            "~distance_odom_topic",
            "/outdoor_waypoint_nav/odometry/filtered_odom",
        )
        self.reached_waypoint_topic = rospy.get_param(
            "~reached_waypoint_topic",
            "/outdoor_waypoint_nav/waypoint_reached_index",
        )
        self.active_topic = rospy.get_param(
            "~active_topic", "/outdoor_waypoint_nav/gnss_outage/active"
        )
        self.distance_topic = rospy.get_param(
            "~distance_topic", "/outdoor_waypoint_nav/gnss_outage/distance_m"
        )
        self.start_after_waypoint_index = int(
            rospy.get_param("~start_after_waypoint_index", 2)
        )
        self.outage_distance_m = float(rospy.get_param("~outage_distance_m", 20.0))
        self.max_odom_step_m = float(rospy.get_param("~max_odom_step_m", 1.0))
        self.odom_stale_timeout_sec = float(
            rospy.get_param("~odom_stale_timeout_sec", 1.0)
        )
        self.recovery_min_consecutive_rtk_fixes = int(
            rospy.get_param("~recovery_min_consecutive_rtk_fixes", 3)
        )
        self.recovery_max_horizontal_stddev_m = float(
            rospy.get_param("~recovery_max_horizontal_stddev_m", 0.20)
        )
        self.recovery_fix_wait_timeout_sec = float(
            rospy.get_param("~recovery_fix_wait_timeout_sec", 3.0)
        )
        self.allow_degraded_recovery = bool(
            rospy.get_param("~allow_degraded_recovery", True)
        )

        if self.start_after_waypoint_index < 0:
            raise rospy.ROSException("~start_after_waypoint_index must be >= 0")
        if not math.isfinite(self.outage_distance_m) or self.outage_distance_m <= 0.0:
            raise rospy.ROSException("~outage_distance_m must be finite and > 0")
        if not math.isfinite(self.max_odom_step_m) or self.max_odom_step_m <= 0.0:
            raise rospy.ROSException("~max_odom_step_m must be finite and > 0")
        if (
            not math.isfinite(self.odom_stale_timeout_sec)
            or self.odom_stale_timeout_sec <= 0.0
        ):
            raise rospy.ROSException("~odom_stale_timeout_sec must be finite and > 0")
        if self.recovery_min_consecutive_rtk_fixes <= 0:
            raise rospy.ROSException(
                "~recovery_min_consecutive_rtk_fixes must be > 0"
            )
        if (
            not math.isfinite(self.recovery_max_horizontal_stddev_m)
            or self.recovery_max_horizontal_stddev_m <= 0.0
        ):
            raise rospy.ROSException(
                "~recovery_max_horizontal_stddev_m must be finite and > 0"
            )
        if (
            not math.isfinite(self.recovery_fix_wait_timeout_sec)
            or self.recovery_fix_wait_timeout_sec < 0.0
        ):
            raise rospy.ROSException(
                "~recovery_fix_wait_timeout_sec must be finite and >= 0"
            )

        self.state = self.WAITING
        self.start_requested = False
        self.latest_odom_position = None
        self.latest_odom_receipt_monotonic = None
        self.last_outage_odom_position = None
        self.outage_distance_travelled_m = 0.0
        self.reached_waypoint_index = None
        self.recovery_wait_started_monotonic = None
        self.consecutive_precise_recovery_fixes = 0

        self.publisher = rospy.Publisher(self.output_topic, NavSatFix, queue_size=20)
        self.active_publisher = rospy.Publisher(
            self.active_topic, Bool, queue_size=1, latch=True
        )
        self.distance_publisher = rospy.Publisher(
            self.distance_topic, Float64, queue_size=10, latch=True
        )
        self.fix_subscriber = rospy.Subscriber(
            self.input_topic,
            NavSatFix,
            self._fix_callback,
            queue_size=20,
            tcp_nodelay=True,
        )
        self.odom_subscriber = rospy.Subscriber(
            self.distance_odom_topic,
            Odometry,
            self._odom_callback,
            queue_size=50,
            tcp_nodelay=True,
        )
        self.waypoint_subscriber = rospy.Subscriber(
            self.reached_waypoint_topic,
            Int32,
            self._reached_waypoint_callback,
            queue_size=10,
            tcp_nodelay=True,
        )
        self.watchdog_timer = rospy.Timer(
            rospy.Duration(0.2), self._watchdog_callback
        )

        self.active_publisher.publish(Bool(data=False))
        self.distance_publisher.publish(Float64(data=0.0))
        rospy.loginfo(
            "GNSS outage gate: %s -> %s; suppress after reached WP%d for %.1f m "
            "measured from %s; recovery requires %d RTK fixes (stddev <= %.2fm)",
            self.input_topic,
            self.output_topic,
            self.start_after_waypoint_index,
            self.outage_distance_m,
            self.distance_odom_topic,
            self.recovery_min_consecutive_rtk_fixes,
            self.recovery_max_horizontal_stddev_m,
        )

    @staticmethod
    def _position_from_odom(msg):
        point = msg.pose.pose.position
        position = (float(point.x), float(point.y))
        if not all(math.isfinite(value) for value in position):
            return None
        return position

    def _start_outage(self):
        if self.state != self.WAITING or self.latest_odom_position is None:
            return
        if self.latest_odom_receipt_monotonic is None:
            return

        odom_age = time.monotonic() - self.latest_odom_receipt_monotonic
        if odom_age > self.odom_stale_timeout_sec:
            rospy.logwarn_throttle(
                2.0,
                "Reached WP%d, but %s is stale (%.2fs). Waiting for fresh "
                "GPS-independent odometry before starting the outage.",
                self.reached_waypoint_index,
                self.distance_odom_topic,
                odom_age,
            )
            return

        self.state = self.OUTAGE
        self.last_outage_odom_position = self.latest_odom_position
        self.outage_distance_travelled_m = 0.0
        self.recovery_wait_started_monotonic = None
        self.consecutive_precise_recovery_fixes = 0
        self.active_publisher.publish(Bool(data=True))
        self.distance_publisher.publish(Float64(data=0.0))
        rospy.logwarn(
            "GNSS OFF started after reached WP%d. Suppressing fixes for %.1f m.",
            self.reached_waypoint_index,
            self.outage_distance_m,
        )

    def _begin_recovery_wait(self):
        if self.state != self.OUTAGE:
            return

        self.state = self.WAITING_FOR_RECOVERY
        self.recovery_wait_started_monotonic = time.monotonic()
        self.consecutive_precise_recovery_fixes = 0
        self.distance_publisher.publish(Float64(data=self.outage_distance_travelled_m))
        rospy.logwarn(
            "GNSS outage distance reached at %.2f m. Waiting for %d consecutive "
            "RTK fixes with horizontal stddev <= %.2f m before reconnecting.",
            self.outage_distance_travelled_m,
            self.recovery_min_consecutive_rtk_fixes,
            self.recovery_max_horizontal_stddev_m,
        )

    def _finish_outage(self, reason):
        if self.state not in (self.OUTAGE, self.WAITING_FOR_RECOVERY):
            return

        self.state = self.RECOVERED
        self.active_publisher.publish(Bool(data=False))
        self.distance_publisher.publish(Float64(data=self.outage_distance_travelled_m))
        rospy.logwarn(
            "GNSS ON restored after %.2f m of dead reckoning: %s.",
            self.outage_distance_travelled_m,
            reason,
        )

    @staticmethod
    def _fix_has_valid_position(msg):
        return (
            msg.status.status >= 0
            and math.isfinite(msg.latitude)
            and math.isfinite(msg.longitude)
            and -90.0 <= msg.latitude <= 90.0
            and -180.0 <= msg.longitude <= 180.0
        )

    def _fix_is_precise_rtk(self, msg):
        if not self._fix_has_valid_position(msg) or msg.status.status < 2:
            return False
        if msg.position_covariance_type == NavSatFix.COVARIANCE_TYPE_UNKNOWN:
            return False

        variance_x = float(msg.position_covariance[0])
        variance_y = float(msg.position_covariance[4])
        if (
            not math.isfinite(variance_x)
            or not math.isfinite(variance_y)
            or variance_x < 0.0
            or variance_y < 0.0
        ):
            return False
        horizontal_stddev = math.sqrt(max(variance_x, variance_y))
        return horizontal_stddev <= self.recovery_max_horizontal_stddev_m

    def _watchdog_callback(self, _event):
        if self.state not in (self.OUTAGE, self.WAITING_FOR_RECOVERY):
            return
        if self.latest_odom_receipt_monotonic is None:
            return

        odom_age = time.monotonic() - self.latest_odom_receipt_monotonic
        if odom_age <= self.odom_stale_timeout_sec:
            return

        rospy.logerr(
            "GNSS outage aborted because %s is stale for %.2fs. Restoring the "
            "raw GNSS stream as a localization safety fallback.",
            self.distance_odom_topic,
            odom_age,
        )
        self._finish_outage("odometry watchdog fallback")

    def _reached_waypoint_callback(self, msg):
        waypoint_index = int(msg.data)
        if waypoint_index < 0:
            rospy.logwarn_throttle(5.0, "Ignoring invalid waypoint index %d", waypoint_index)
            return

        self.reached_waypoint_index = waypoint_index
        if (
            self.state == self.WAITING
            and waypoint_index >= self.start_after_waypoint_index
        ):
            self.start_requested = True
            if self.latest_odom_position is not None:
                self._start_outage()
            else:
                rospy.logwarn(
                    "Reached WP%d; waiting for %s before starting GNSS outage.",
                    waypoint_index,
                    self.distance_odom_topic,
                )

    def _odom_callback(self, msg):
        current = self._position_from_odom(msg)
        if current is None:
            return

        self.latest_odom_position = current
        self.latest_odom_receipt_monotonic = time.monotonic()
        if self.state == self.WAITING and self.start_requested:
            self._start_outage()
            return

        if self.state != self.OUTAGE:
            return

        if self.last_outage_odom_position is None:
            self.last_outage_odom_position = current
            return

        step = math.hypot(
            current[0] - self.last_outage_odom_position[0],
            current[1] - self.last_outage_odom_position[1],
        )
        self.last_outage_odom_position = current
        if step > self.max_odom_step_m:
            rospy.logwarn_throttle(
                5.0,
                "Ignoring %.2f m odometry jump while measuring GNSS outage distance",
                step,
            )
            return

        self.outage_distance_travelled_m += step
        self.distance_publisher.publish(Float64(data=self.outage_distance_travelled_m))
        if self.outage_distance_travelled_m >= self.outage_distance_m:
            self._begin_recovery_wait()

    def _fix_callback(self, msg):
        if self.state == self.OUTAGE:
            rospy.loginfo_throttle(
                5.0,
                "GNSS OFF: suppressing %s at %.2f / %.2f m",
                self.input_topic,
                self.outage_distance_travelled_m,
                self.outage_distance_m,
            )
            return

        if self.state == self.WAITING_FOR_RECOVERY:
            if self._fix_is_precise_rtk(msg):
                self.consecutive_precise_recovery_fixes += 1
            else:
                self.consecutive_precise_recovery_fixes = 0

            if (
                self.consecutive_precise_recovery_fixes
                >= self.recovery_min_consecutive_rtk_fixes
            ):
                self._finish_outage(
                    "{} consecutive precise RTK fixes accepted".format(
                        self.consecutive_precise_recovery_fixes
                    )
                )
                self.publisher.publish(msg)
                return

            recovery_wait = (
                time.monotonic() - self.recovery_wait_started_monotonic
                if self.recovery_wait_started_monotonic is not None
                else 0.0
            )
            degraded_timeout_reached = (
                self.allow_degraded_recovery
                and self.recovery_fix_wait_timeout_sec > 0.0
                and recovery_wait >= self.recovery_fix_wait_timeout_sec
                and self._fix_has_valid_position(msg)
            )
            if degraded_timeout_reached:
                self._finish_outage(
                    "precise RTK unavailable for {:.1f}s; valid degraded GNSS "
                    "accepted as safety fallback".format(recovery_wait)
                )
                self.publisher.publish(msg)
                return

            rospy.loginfo_throttle(
                2.0,
                "GNSS recovery waiting: precise RTK %d/%d, elapsed %.1fs.",
                self.consecutive_precise_recovery_fixes,
                self.recovery_min_consecutive_rtk_fixes,
                recovery_wait,
            )
            return

        self.publisher.publish(msg)


if __name__ == "__main__":
    rospy.init_node("gnss_outage_gate")
    GnssOutageGate()
    rospy.spin()
