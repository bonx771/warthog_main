#!/usr/bin/env python3
"""Continuous, quality-aware waypoint-arrival source for the TEB final flow.

Real precise RTK passes through unchanged and therefore keeps the configured
0.70 m final radius. Ordinary GPS and GNSS-loss operation use the map-EKF pose
(wheel odometry + IMU, with GPS corrections when available). Those arrival-only
fixes are presented as precise to gps_waypoint so its unsafe degraded-SUCCEEDED
fallback cannot bypass distance checking. When the EKF pose is within 1.00 m of
the active real goal, the arrival fix is snapped to that goal; this implements
an effective 1.00 m degraded/lost final radius without changing legacy C++.
Nothing published here is connected back into localization.
"""

import copy
import math
import os
import sys
import threading
import time

import rospkg
import rospy
from geometry_msgs.msg import PoseStamped
from robot_localization.srv import ToLLRequest
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import Bool, Int32


SCRIPT_DIRECTORY = os.path.join(
    rospkg.RosPack().get_path("outdoor_waypoint_nav"), "scripts"
)
if SCRIPT_DIRECTORY not in sys.path:
    sys.path.insert(0, SCRIPT_DIRECTORY)

from final_arrival_fix import FinalArrivalFix  # noqa: E402


class FinalArrivalFixTeb(FinalArrivalFix):
    def __init__(self):
        self.precise_rtk_max_sigma_m = float(
            rospy.get_param("~precise_rtk_max_sigma_m", 0.20)
        )
        self.degraded_final_arrival_radius_m = float(
            rospy.get_param("~degraded_final_arrival_radius_m", 1.00)
        )
        self.arrival_proxy_sigma_m = float(
            rospy.get_param("~arrival_proxy_sigma_m", 0.10)
        )
        for name, value in (
            ("precise_rtk_max_sigma_m", self.precise_rtk_max_sigma_m),
            (
                "degraded_final_arrival_radius_m",
                self.degraded_final_arrival_radius_m,
            ),
            ("arrival_proxy_sigma_m", self.arrival_proxy_sigma_m),
        ):
            if not math.isfinite(value) or value <= 0.0:
                raise rospy.ROSException("~{} must be finite and > 0".format(name))

        self.current_goal_topic = rospy.get_param(
            "~current_goal_topic", "/move_base/current_goal"
        )
        self.reached_waypoint_topic = rospy.get_param(
            "~reached_waypoint_topic",
            "/outdoor_waypoint_nav/waypoint_reached_index",
        )
        self.finish_topic = rospy.get_param(
            "~finish_topic", "/outdoor_waypoint_nav/waypoint_following_status"
        )
        self.home_finish_topic = rospy.get_param(
            "~home_finish_topic", "/outdoor_waypoint_nav/home_navigation_status"
        )
        self.current_goal = None
        self.current_goal_key = None
        self.snap_reported_for_goal = False
        # Keep the map-EKF arrival stream at publish_rate_hz while ordinary GPS
        # is selected. Real receivers may publish at only 1 Hz, exactly on the
        # gps_waypoint stale-fix boundary; the 10 Hz proxy avoids a needless
        # retry/zero command without pretending that localization is RTK.
        self.degraded_arrival_active = True
        self.to_ll_call_lock = threading.Lock()
        super().__init__()
        self.goal_subscriber = rospy.Subscriber(
            self.current_goal_topic,
            PoseStamped,
            self._goal_callback,
            queue_size=5,
            tcp_nodelay=True,
        )
        self.reached_waypoint_subscriber = rospy.Subscriber(
            self.reached_waypoint_topic,
            Int32,
            self._route_progress_callback,
            queue_size=10,
            tcp_nodelay=True,
        )
        self.finish_subscriber = rospy.Subscriber(
            self.finish_topic,
            Bool,
            self._route_finish_callback,
            queue_size=5,
            tcp_nodelay=True,
        )
        self.home_finish_subscriber = rospy.Subscriber(
            self.home_finish_topic,
            Bool,
            self._route_finish_callback,
            queue_size=5,
            tcp_nodelay=True,
        )
        rospy.logwarn(
            "TEB arrival policy: real precise RTK uses the launch radius; "
            "ordinary/lost GPS uses continuous EKF pose with an effective "
            "final radius of %.2fm.",
            self.degraded_final_arrival_radius_m,
        )

    @staticmethod
    def _finite_pose_position(msg):
        position = msg.pose.position
        return all(
            math.isfinite(float(value))
            for value in (position.x, position.y, position.z)
        )

    def _goal_callback(self, msg):
        if not self._finite_pose_position(msg):
            return
        position = msg.pose.position
        goal_key = (
            msg.header.frame_id,
            msg.header.stamp.to_nsec(),
            float(position.x),
            float(position.y),
        )
        with self.lock:
            if goal_key != self.current_goal_key:
                self.current_goal_key = goal_key
                self.snap_reported_for_goal = False
            self.current_goal = copy.deepcopy(msg)

    def _clear_goal_context(self):
        with self.lock:
            self.current_goal = None
            self.current_goal_key = None
            self.snap_reported_for_goal = False

    def _route_progress_callback(self, _msg):
        # gps_waypoint publishes this immediately after each arrival and about
        # 0.25 s before the next current_goal. Clearing here prevents a snapped
        # fix for the old goal from leaking into the next waypoint.
        self._clear_goal_context()

    def _route_finish_callback(self, msg):
        if msg.data:
            self._clear_goal_context()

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
            <= self.precise_rtk_max_sigma_m
        )

    def _map_pose_and_goal(self):
        with self.lock:
            odom = copy.deepcopy(self.latest_map_odom)
            receipt = self.latest_map_odom_receipt
            goal = copy.deepcopy(self.current_goal)
            goal_key = self.current_goal_key
        if odom is None or receipt is None:
            return None, None, None
        if time.monotonic() - receipt > self.odom_timeout_sec:
            return None, None, None
        if goal is not None:
            odom_frame = odom.header.frame_id.strip("/")
            goal_frame = goal.header.frame_id.strip("/")
            if not odom_frame or odom_frame != goal_frame:
                goal = None
                goal_key = None
        return odom, goal, goal_key

    def _to_ll_fix(self, odom, goal=None):
        request = ToLLRequest()
        source = goal.pose.position if goal is not None else odom.pose.pose.position
        request.map_point.x = float(source.x)
        request.map_point.y = float(source.y)
        request.map_point.z = 0.0
        with self.to_ll_call_lock:
            response = self.to_ll(request)

        latitude = float(response.ll_point.latitude)
        longitude = float(response.ll_point.longitude)
        altitude = float(response.ll_point.altitude)
        if (
            not math.isfinite(latitude)
            or not math.isfinite(longitude)
            or not -90.0 <= latitude <= 90.0
            or not -180.0 <= longitude <= 180.0
        ):
            raise ValueError("toLL returned invalid latitude/longitude")

        variance = self.arrival_proxy_sigma_m ** 2
        fix = NavSatFix()
        fix.header.stamp = rospy.Time.now()
        fix.header.frame_id = "gps_link"
        # Arrival-only pseudo precision prevents gps_waypoint's unconditional
        # degraded-SUCCEEDED branch. This topic never feeds navsat/EKF.
        fix.status.status = NavSatStatus.STATUS_GBAS_FIX
        fix.status.service = NavSatStatus.SERVICE_GPS
        fix.latitude = latitude
        fix.longitude = longitude
        fix.altitude = altitude if math.isfinite(altitude) else 0.0
        fix.position_covariance = [
            variance, 0.0, 0.0,
            0.0, variance, 0.0,
            0.0, 0.0, max(variance, 4.0),
        ]
        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        return fix

    def _degraded_arrival_fix(self):
        odom, goal, goal_key = self._map_pose_and_goal()
        if odom is None:
            return None, False, None, None

        snap_to_goal = False
        distance = None
        if goal is not None:
            dx = float(odom.pose.pose.position.x) - float(goal.pose.position.x)
            dy = float(odom.pose.pose.position.y) - float(goal.pose.position.y)
            distance = math.hypot(dx, dy)
            snap_to_goal = distance <= self.degraded_final_arrival_radius_m

        return (
            self._to_ll_fix(odom, goal if snap_to_goal else None),
            snap_to_goal,
            distance,
            goal_key,
        )

    def _publish_degraded_arrival(self, mode):
        try:
            fix, snapped, distance, goal_key = self._degraded_arrival_fix()
        except (rospy.ServiceException, ValueError, AttributeError) as exc:
            self._reset_to_ll_proxy()
            rospy.logwarn_throttle(
                2.0,
                "TEB degraded arrival is waiting for toLL/datum: %s",
                exc,
            )
            return
        if fix is None:
            rospy.logwarn_throttle(
                2.0,
                "TEB degraded arrival is waiting for fresh map EKF odometry.",
            )
            return

        with self.lock:
            # A toLL call can overlap a quality transition. Never let a proxy
            # computed for the old mode overwrite a newly restored real RTK
            # fix on the arrival topic.
            if mode == "MAP_EKF_GNSS_LOST" and not self.outage_active:
                return
            if mode == "MAP_EKF_GPS_NORMAL" and (
                self.outage_active or not self.degraded_arrival_active
            ):
                return
            # Reached/finish callbacks clear the goal context. A concurrent
            # toLL request that snapped to the old goal must not publish after
            # that clear or after the next goal has replaced it.
            if snapped and goal_key != self.current_goal_key:
                return
            self._set_mode(mode)
            self.publisher.publish(fix)
        report_snap = False
        if snapped:
            with self.lock:
                if not self.snap_reported_for_goal:
                    self.snap_reported_for_goal = True
                    report_snap = True
        if report_snap:
            rospy.logwarn(
                "Degraded/lost-GPS arrival reached %.3fm <= %.3fm; publishing "
                "arrival-only goal confirmation.",
                distance,
                self.degraded_final_arrival_radius_m,
            )

    def _raw_fix_callback(self, msg):
        with self.lock:
            if self.outage_active or not self._valid_position(msg):
                return
        if self._precise_rtk(msg):
            with self.lock:
                if self.outage_active:
                    return
                self.degraded_arrival_active = False
                self._set_mode("RAW_PRECISE_RTK")
                self.publisher.publish(msg)
            return

        # Normal GPS helps localization via the separate selected stream. For
        # deterministic arrival thresholds, use the fused map pose here.
        with self.lock:
            self.degraded_arrival_active = True
        self._publish_degraded_arrival("MAP_EKF_GPS_NORMAL")

    def _timer_callback(self, _event):
        with self.lock:
            outage = self.outage_active
            degraded = self.degraded_arrival_active
        if not outage and not degraded:
            return
        self._publish_degraded_arrival(
            "MAP_EKF_GNSS_LOST" if outage else "MAP_EKF_GPS_NORMAL"
        )


if __name__ == "__main__":
    rospy.init_node("final_arrival_fix_teb")
    FinalArrivalFixTeb()
    rospy.spin()
