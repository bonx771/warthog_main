#!/usr/bin/env python3
"""Gate real GNSS for the final outdoor dead-reckoning flow.

The output is the only GNSS stream consumed by navsat_transform.  It relays
real fixes during normal operation, becomes silent after a manual ``miss``
command or a physical receiver loss, and reconnects only after consecutive
precise RTK samples.  No synthetic position is ever published on this output.
"""

import math
import threading
import time

import rospy
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import Bool, String


class FinalGnssGate:
    WAITING_INITIAL_RTK = "WAITING_INITIAL_RTK"
    RTK_ACTIVE = "RTK_ACTIVE"
    GNSS_DEGRADED = "GNSS_DEGRADED"
    MANUAL_OUTAGE = "MANUAL_OUTAGE"
    GPS_LOST = "GPS_LOST"
    WAITING_RTK_RECOVERY = "WAITING_RTK_RECOVERY"

    def __init__(self):
        self.input_topic = rospy.get_param("~input_topic", "/gps/fix")
        self.output_topic = rospy.get_param(
            "~output_topic", "/outdoor_waypoint_nav/gps/fix_selected"
        )
        self.manual_outage_topic = rospy.get_param(
            "~manual_outage_topic",
            "/outdoor_waypoint_nav/final/manual_gnss_outage",
        )
        self.outage_active_topic = rospy.get_param(
            "~outage_active_topic",
            "/outdoor_waypoint_nav/final/gnss_outage_active",
        )
        self.state_topic = rospy.get_param(
            "~state_topic", "/outdoor_waypoint_nav/final/gnss_state"
        )
        self.initialized_topic = rospy.get_param(
            "~initialized_topic",
            "/outdoor_waypoint_nav/final/gnss_initialized",
        )
        self.raw_fix_timeout_sec = float(
            rospy.get_param("~raw_fix_timeout_sec", 1.5)
        )
        self.recovery_min_consecutive_rtk_fixes = int(
            rospy.get_param("~recovery_min_consecutive_rtk_fixes", 3)
        )
        self.recovery_max_horizontal_stddev_m = float(
            rospy.get_param("~recovery_max_horizontal_stddev_m", 0.20)
        )

        if not math.isfinite(self.raw_fix_timeout_sec) or self.raw_fix_timeout_sec <= 0.0:
            raise rospy.ROSException("~raw_fix_timeout_sec must be finite and > 0")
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

        self.lock = threading.RLock()
        self.manual_outage = False
        self.ever_initialized = False
        self.stream_active = False
        self.recovery_pending = True
        self.consecutive_precise_fixes = 0
        self.last_valid_fix_monotonic = None
        self.current_state = None
        self.last_published_outage = None
        self.last_published_initialized = None

        self.fix_publisher = rospy.Publisher(
            self.output_topic, NavSatFix, queue_size=20
        )
        self.state_publisher = rospy.Publisher(
            self.state_topic, String, queue_size=1, latch=True
        )
        self.outage_publisher = rospy.Publisher(
            self.outage_active_topic, Bool, queue_size=1, latch=True
        )
        self.initialized_publisher = rospy.Publisher(
            self.initialized_topic, Bool, queue_size=1, latch=True
        )

        self.fix_subscriber = rospy.Subscriber(
            self.input_topic,
            NavSatFix,
            self._fix_callback,
            queue_size=20,
            tcp_nodelay=True,
        )
        self.command_subscriber = rospy.Subscriber(
            self.manual_outage_topic,
            Bool,
            self._manual_outage_callback,
            queue_size=5,
            tcp_nodelay=True,
        )
        self.watchdog = rospy.Timer(rospy.Duration(0.1), self._watchdog_callback)

        self._publish_status(self.WAITING_INITIAL_RTK, outage=True, force=True)
        rospy.loginfo(
            "Final GNSS gate: %s -> %s; physical-loss timeout %.2fs; "
            "recovery requires %d RTK fixes with sigma <= %.3fm.",
            self.input_topic,
            self.output_topic,
            self.raw_fix_timeout_sec,
            self.recovery_min_consecutive_rtk_fixes,
            self.recovery_max_horizontal_stddev_m,
        )
        rospy.logwarn(
            "Final GNSS commands: type 'miss' to suppress localization GNSS; "
            "type 'fix' to request RTK reconnection."
        )

    @staticmethod
    def _valid_position(msg):
        return (
            msg.status.status >= NavSatStatus.STATUS_FIX
            and math.isfinite(msg.latitude)
            and math.isfinite(msg.longitude)
            and -90.0 <= msg.latitude <= 90.0
            and -180.0 <= msg.longitude <= 180.0
        )

    def _precise_rtk(self, msg):
        if not self._valid_position(msg):
            return False
        if msg.status.status < NavSatStatus.STATUS_GBAS_FIX:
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
        return (
            math.sqrt(max(variance_x, variance_y))
            <= self.recovery_max_horizontal_stddev_m
        )

    def _publish_status(self, state, outage, force=False):
        initialized = self.ever_initialized
        if force or state != self.current_state:
            previous = self.current_state or "STARTUP"
            self.current_state = state
            self.state_publisher.publish(String(data=state))
            if previous != state:
                rospy.logwarn("Final GNSS state: %s -> %s", previous, state)

        if force or outage != self.last_published_outage:
            self.last_published_outage = outage
            self.outage_publisher.publish(Bool(data=outage))

        if force or initialized != self.last_published_initialized:
            self.last_published_initialized = initialized
            self.initialized_publisher.publish(Bool(data=initialized))

    def _enter_recovery(self, state):
        self.stream_active = False
        self.recovery_pending = True
        self.consecutive_precise_fixes = 0
        self._publish_status(state, outage=True)

    def _manual_outage_callback(self, msg):
        requested = bool(msg.data)
        with self.lock:
            if requested:
                if self.manual_outage:
                    return
                self.manual_outage = True
                self._enter_recovery(self.MANUAL_OUTAGE)
                rospy.logerr(
                    "MANUAL GNSS MISS: localization GNSS is now suppressed. "
                    "Wheel odometry and IMU dead reckoning remain active."
                )
                return

            if not self.manual_outage:
                rospy.loginfo(
                    "RTK recovery requested while manual outage is already clear."
                )
                return
            self.manual_outage = False
            self._enter_recovery(self.WAITING_RTK_RECOVERY)
            rospy.logwarn(
                "Manual GNSS miss cleared. Waiting for %d consecutive precise "
                "RTK fixes before reconnecting EKF input.",
                self.recovery_min_consecutive_rtk_fixes,
            )

    def _fix_callback(self, msg):
        now = time.monotonic()
        with self.lock:
            valid = self._valid_position(msg)
            if valid:
                self.last_valid_fix_monotonic = now

            if self.manual_outage:
                self._publish_status(self.MANUAL_OUTAGE, outage=True)
                return

            if not valid:
                self._enter_recovery(self.GPS_LOST)
                rospy.logwarn_throttle(
                    2.0,
                    "Final GNSS gate rejected NO_FIX/invalid position from %s.",
                    self.input_topic,
                )
                return

            if self.recovery_pending or not self.stream_active:
                if self._precise_rtk(msg):
                    self.consecutive_precise_fixes += 1
                else:
                    self.consecutive_precise_fixes = 0

                if (
                    self.consecutive_precise_fixes
                    < self.recovery_min_consecutive_rtk_fixes
                ):
                    state = (
                        self.WAITING_RTK_RECOVERY
                        if self.ever_initialized
                        else self.WAITING_INITIAL_RTK
                    )
                    self._publish_status(state, outage=True)
                    rospy.logwarn_throttle(
                        1.0,
                        "Waiting for precise RTK: %d/%d consecutive fixes.",
                        self.consecutive_precise_fixes,
                        self.recovery_min_consecutive_rtk_fixes,
                    )
                    return

                self.stream_active = True
                self.recovery_pending = False
                self.ever_initialized = True
                self.consecutive_precise_fixes = 0
                self._publish_status(self.RTK_ACTIVE, outage=False)
                rospy.logwarn(
                    "Precise RTK accepted. Real GNSS has been reconnected to "
                    "navsat_transform and the map EKF."
                )
                self.fix_publisher.publish(msg)
                return

            state = self.RTK_ACTIVE if self._precise_rtk(msg) else self.GNSS_DEGRADED
            self._publish_status(state, outage=False)
            self.fix_publisher.publish(msg)

    def _watchdog_callback(self, _event):
        with self.lock:
            if self.manual_outage:
                self._publish_status(self.MANUAL_OUTAGE, outage=True)
                return

            if self.last_valid_fix_monotonic is None:
                self._publish_status(self.WAITING_INITIAL_RTK, outage=True)
                return

            age = time.monotonic() - self.last_valid_fix_monotonic
            if age <= self.raw_fix_timeout_sec:
                return

            if self.current_state != self.GPS_LOST:
                self._enter_recovery(self.GPS_LOST)
                rospy.logerr(
                    "PHYSICAL GNSS LOSS: no valid fix for %.2fs. Selected GNSS "
                    "is silent; localization is continuing by odometry + IMU.",
                    age,
                )


if __name__ == "__main__":
    rospy.init_node("final_gnss_gate")
    FinalGnssGate()
    rospy.spin()
