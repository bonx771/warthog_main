#!/usr/bin/env python3
"""Continuous GNSS selector for the real/simulated final TEB flow.

Precise RTK and ordinary valid GPS are both forwarded to localization.  A
single implausible sample is discarded without stopping navigation; when the
receiver is actually lost, the selected stream becomes silent so the EKF
continues smoothly on wheel odometry and IMU.  Reconnection accepts either GPS
quality after a short stable window, so RTK is not a prerequisite for motion.
"""

import copy
import math
import os
import sys
import time

import rospkg
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix


SCRIPT_DIRECTORY = os.path.join(
    rospkg.RosPack().get_path("outdoor_waypoint_nav"), "scripts"
)
if SCRIPT_DIRECTORY not in sys.path:
    sys.path.insert(0, SCRIPT_DIRECTORY)

from final_gnss_gate import FinalGnssGate  # noqa: E402


class FinalGnssGateTeb(FinalGnssGate):
    EARTH_RADIUS_M = 6371008.8

    def __init__(self):
        self.precise_max_speed_mps = float(
            rospy.get_param("~precise_max_speed_mps", 3.0)
        )
        self.precise_jump_allowance_m = float(
            rospy.get_param("~precise_jump_allowance_m", 0.50)
        )
        self.degraded_max_speed_mps = float(
            rospy.get_param("~degraded_max_speed_mps", 5.0)
        )
        self.degraded_jump_allowance_m = float(
            rospy.get_param("~degraded_jump_allowance_m", 2.0)
        )
        self.max_interfix_gap_sec = float(
            rospy.get_param("~max_interfix_gap_sec", 2.0)
        )
        self.degraded_min_horizontal_sigma_m = float(
            rospy.get_param("~degraded_min_horizontal_sigma_m", 1.50)
        )
        self.distance_odom_topic = rospy.get_param(
            "~distance_odom_topic",
            "/outdoor_waypoint_nav/odometry/filtered_odom",
        )
        self.odom_timeout_sec = float(rospy.get_param("~odom_timeout_sec", 0.50))
        self.precise_recovery_position_margin_m = float(
            rospy.get_param("~precise_recovery_position_margin_m", 1.0)
        )
        self.degraded_recovery_position_margin_m = float(
            rospy.get_param("~degraded_recovery_position_margin_m", 5.0)
        )
        for name, value in (
            ("precise_max_speed_mps", self.precise_max_speed_mps),
            ("precise_jump_allowance_m", self.precise_jump_allowance_m),
            ("degraded_max_speed_mps", self.degraded_max_speed_mps),
            ("degraded_jump_allowance_m", self.degraded_jump_allowance_m),
            ("max_interfix_gap_sec", self.max_interfix_gap_sec),
            (
                "degraded_min_horizontal_sigma_m",
                self.degraded_min_horizontal_sigma_m,
            ),
            ("odom_timeout_sec", self.odom_timeout_sec),
            (
                "precise_recovery_position_margin_m",
                self.precise_recovery_position_margin_m,
            ),
            (
                "degraded_recovery_position_margin_m",
                self.degraded_recovery_position_margin_m,
            ),
        ):
            if not math.isfinite(value) or value <= 0.0:
                raise rospy.ROSException("~{} must be finite and > 0".format(name))

        # Optional second output for the map EKF. The error of ordinary GPS wanders
        # slowly, so its many fixes are worth much less than their sigma says.
        self.fused_topic = rospy.get_param("~fused_topic", "")
        self.fused_sigma_factor = float(rospy.get_param("~fused_sigma_factor", 1.0))
        if not math.isfinite(self.fused_sigma_factor) or self.fused_sigma_factor < 1.0:
            raise rospy.ROSException("~fused_sigma_factor must be finite and >= 1")
        self.fused_publisher = (
            rospy.Publisher(self.fused_topic, NavSatFix, queue_size=20)
            if self.fused_topic
            else None
        )

        self.position_baseline = None
        self.latest_distance_odom_position = None
        self.latest_distance_odom_receipt = None
        super().__init__()
        self.distance_odom_subscriber = rospy.Subscriber(
            self.distance_odom_topic,
            Odometry,
            self._distance_odom_callback,
            queue_size=20,
            tcp_nodelay=True,
        )
        rospy.logwarn(
            "TEB continuous GNSS gate enabled: precise RTK and ordinary GPS "
            "are accepted; loss continues on odometry+IMU without a motion stop."
        )

    @classmethod
    def _surface_distance_m(cls, first, second):
        lat1 = math.radians(float(first.latitude))
        lat2 = math.radians(float(second.latitude))
        dlat = lat2 - lat1
        dlon = math.radians(float(second.longitude) - float(first.longitude))
        hav = (
            math.sin(dlat * 0.5) ** 2
            + math.cos(lat1) * math.cos(lat2) * math.sin(dlon * 0.5) ** 2
        )
        hav = min(1.0, max(0.0, hav))
        return 2.0 * cls.EARTH_RADIUS_M * math.asin(math.sqrt(hav))

    @staticmethod
    def _odom_position(msg):
        position = msg.pose.pose.position
        x = float(position.x)
        y = float(position.y)
        if not math.isfinite(x) or not math.isfinite(y):
            return None
        return x, y

    def _distance_odom_callback(self, msg):
        position = self._odom_position(msg)
        if position is None:
            return
        with self.lock:
            self.latest_distance_odom_position = position
            self.latest_distance_odom_receipt = time.monotonic()

    def _fresh_odom_position(self, now):
        position = self.latest_distance_odom_position
        receipt = self.latest_distance_odom_receipt
        if position is None or receipt is None:
            return None
        if now - receipt > self.odom_timeout_sec:
            return None
        return position

    def _recovery_margin_m(self, precise):
        return (
            self.precise_recovery_position_margin_m
            if precise
            else self.degraded_recovery_position_margin_m
        )

    def _position_is_plausible(self, msg, now, precise):
        odom_position = self._fresh_odom_position(now)
        baseline = self.position_baseline
        if baseline is None:
            self.position_baseline = (
                now,
                copy.deepcopy(msg),
                odom_position,
                precise,
            )
            return True, 0.0, 0.0, 0.0

        dt = now - baseline[0]
        if dt <= 0.0:
            return False, 0.0, dt, 0.0

        distance = self._surface_distance_m(baseline[1], msg)
        speed_limit = (
            self.precise_max_speed_mps if precise else self.degraded_max_speed_mps
        )
        allowance = (
            self.precise_jump_allowance_m
            if precise
            else self.degraded_jump_allowance_m
        )
        if dt <= self.max_interfix_gap_sec:
            allowed = allowance + speed_limit * dt
        else:
            # After a long GNSS gap, wall-clock time alone is unsafe: a stable
            # but displaced multipath/spoof cluster would eventually become
            # "plausible". Compare geographic displacement with the continuous
            # wheel/IMU odometry displacement instead. This still permits a
            # legitimate reconnect after the robot travelled during the outage.
            baseline_odom = baseline[2]
            if odom_position is None:
                return False, distance, dt, 0.0
            if baseline_odom is None:
                # The last accepted fix came without fresh odometry, so nothing
                # can be compared. Start again as after the launch, otherwise
                # GNSS would stay rejected for the rest of the run.
                rospy.logwarn(
                    "TEB GNSS gate: no odometry with the last fix, starting "
                    "again from the present fix."
                )
                self.position_baseline = (
                    now,
                    copy.deepcopy(msg),
                    odom_position,
                    precise,
                )
                return True, distance, dt, distance
            odom_displacement = math.hypot(
                odom_position[0] - baseline_odom[0],
                odom_position[1] - baseline_odom[1],
            )
            recovery_margin = max(
                self._recovery_margin_m(bool(baseline[3])),
                self._recovery_margin_m(precise),
            )
            allowed = odom_displacement + allowance + recovery_margin
        if distance > allowed:
            return False, distance, dt, allowed

        self.position_baseline = (
            now,
            copy.deepcopy(msg),
            odom_position,
            precise,
        )
        return True, distance, dt, allowed

    def _localization_fix(self, msg, precise):
        if precise:
            return msg

        # Ordinary GPS is useful over long runs, but should not be allowed to
        # dominate wheel/IMU and jerk the map pose. Preserve worse reported
        # covariance and impose a realistic minimum when the receiver reports
        # zero/unknown covariance.
        adapted = copy.deepcopy(msg)
        minimum_variance = self.degraded_min_horizontal_sigma_m ** 2
        covariance = list(adapted.position_covariance)
        covariance[0] = max(
            minimum_variance,
            covariance[0] if math.isfinite(covariance[0]) and covariance[0] >= 0.0 else 0.0,
        )
        covariance[4] = max(
            minimum_variance,
            covariance[4] if math.isfinite(covariance[4]) and covariance[4] >= 0.0 else 0.0,
        )
        covariance[8] = max(
            minimum_variance,
            covariance[8] if math.isfinite(covariance[8]) and covariance[8] >= 0.0 else 0.0,
        )
        adapted.position_covariance = covariance
        adapted.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        return adapted

    def _fused_fix(self, selected, precise):
        if precise:
            return selected
        fused = copy.deepcopy(selected)
        fused.position_covariance = [
            value * self.fused_sigma_factor ** 2 for value in fused.position_covariance
        ]
        return fused

    def _fix_callback(self, msg):
        now = time.monotonic()
        with self.lock:
            valid = self._valid_position(msg)
            # The receiver is still physically producing data during a manual
            # test outage. Keep the watchdog timestamp current so clearing
            # `miss` cannot briefly misreport a 30-second physical loss. Outside
            # a manual outage the timestamp is updated only after plausibility
            # checking below, otherwise a continuous stream of coordinate
            # spikes could keep the watchdog alive while every fix is rejected.
            if valid and self.manual_outage:
                self.last_valid_fix_monotonic = now

            if self.manual_outage:
                self._publish_status(self.MANUAL_OUTAGE, outage=True)
                return

            if not valid:
                self._enter_recovery(self.GPS_LOST)
                rospy.logwarn_throttle(
                    2.0,
                    "TEB GNSS input is NO_FIX/invalid; navigation continues on "
                    "wheel odometry and IMU.",
                )
                return

            precise = self._precise_rtk(msg)
            plausible, distance, dt, allowed = self._position_is_plausible(
                msg, now, precise
            )
            if not plausible:
                # Do not turn one spike into a navigation mode transition. The
                # watchdog will declare a real outage only if plausible samples
                # remain absent for raw_fix_timeout_sec.
                rospy.logerr_throttle(
                    1.0,
                    "TEB GNSS outlier discarded without stopping: %.2fm in "
                    "%.3fs (allowed %.2fm).",
                    distance,
                    dt,
                    allowed,
                )
                return

            self.last_valid_fix_monotonic = now

            quality_state = self.RTK_ACTIVE if precise else self.GNSS_DEGRADED

            if self.recovery_pending or not self.stream_active:
                self.consecutive_precise_fixes += 1
                if (
                    self.consecutive_precise_fixes
                    < self.recovery_min_consecutive_rtk_fixes
                ):
                    waiting_state = (
                        self.WAITING_RTK_RECOVERY
                        if self.ever_initialized
                        else self.WAITING_INITIAL_RTK
                    )
                    self._publish_status(waiting_state, outage=True)
                    rospy.logwarn_throttle(
                        1.0,
                        "Waiting for stable GNSS (RTK or normal): %d/%d fixes.",
                        self.consecutive_precise_fixes,
                        self.recovery_min_consecutive_rtk_fixes,
                    )
                    return

                self.stream_active = True
                self.recovery_pending = False
                self.ever_initialized = True
                self.consecutive_precise_fixes = 0
                rospy.logwarn(
                    "Stable %s reconnected while navigation remained continuous.",
                    "RTK" if precise else "ordinary GPS",
                )

            self._publish_status(quality_state, outage=False)
            selected = self._localization_fix(msg, precise)
            self.fix_publisher.publish(selected)
            if self.fused_publisher is not None:
                self.fused_publisher.publish(self._fused_fix(selected, precise))


if __name__ == "__main__":
    rospy.init_node("final_gnss_gate_teb")
    FinalGnssGateTeb()
    rospy.spin()
