#!/usr/bin/env python3
"""Provide a waypoint-arrival fix without contaminating localization.

Normal mode republishes the real receiver fix so Scenario-1 RTK arrival logic is
unchanged. During a final-flow GNSS outage it converts the current map-EKF pose
back to latitude/longitude through navsat_transform's ``toLL`` service.  That
dead-reckoning fix is published only to gps_waypoint's arrival input and never
to navsat_transform or an EKF.
"""

import math
import threading
import time

import rospy
from nav_msgs.msg import Odometry
from robot_localization.srv import ToLL, ToLLRequest
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import Bool, String


class FinalArrivalFix:
    def __init__(self):
        self.raw_fix_topic = rospy.get_param("~raw_fix_topic", "/gps/fix")
        self.output_topic = rospy.get_param(
            "~output_topic", "/outdoor_waypoint_nav/gps/fix_arrival_final"
        )
        self.outage_active_topic = rospy.get_param(
            "~outage_active_topic",
            "/outdoor_waypoint_nav/final/gnss_outage_active",
        )
        self.map_odom_topic = rospy.get_param(
            "~map_odom_topic",
            "/outdoor_waypoint_nav/odometry/filtered_map",
        )
        self.distance_odom_topic = rospy.get_param(
            "~distance_odom_topic",
            "/outdoor_waypoint_nav/odometry/filtered_odom",
        )
        self.to_ll_service = rospy.get_param(
            "~to_ll_service", "/outdoor_waypoint_nav/toLL"
        )
        self.publish_rate_hz = float(rospy.get_param("~publish_rate_hz", 10.0))
        self.odom_timeout_sec = float(rospy.get_param("~odom_timeout_sec", 0.5))
        self.initial_sigma_m = float(rospy.get_param("~initial_sigma_m", 0.50))
        self.sigma_per_meter = float(rospy.get_param("~sigma_per_meter", 0.05))
        self.maximum_sigma_m = float(rospy.get_param("~maximum_sigma_m", 50.0))

        for name, value in (
            ("publish_rate_hz", self.publish_rate_hz),
            ("odom_timeout_sec", self.odom_timeout_sec),
            ("initial_sigma_m", self.initial_sigma_m),
            ("sigma_per_meter", self.sigma_per_meter),
            ("maximum_sigma_m", self.maximum_sigma_m),
        ):
            if not math.isfinite(value) or value <= 0.0:
                raise rospy.ROSException("~{} must be finite and > 0".format(name))

        self.lock = threading.RLock()
        self.outage_active = True
        self.latest_map_odom = None
        self.latest_map_odom_receipt = None
        self.latest_distance_position = None
        self.last_distance_position = None
        self.outage_distance_m = 0.0
        self.current_mode = None

        self.publisher = rospy.Publisher(
            self.output_topic, NavSatFix, queue_size=20
        )
        self.mode_publisher = rospy.Publisher(
            "/outdoor_waypoint_nav/final/arrival_mode",
            String,
            queue_size=1,
            latch=True,
        )
        self.to_ll = self._new_to_ll_proxy()

        self.raw_subscriber = rospy.Subscriber(
            self.raw_fix_topic,
            NavSatFix,
            self._raw_fix_callback,
            queue_size=20,
            tcp_nodelay=True,
        )
        self.outage_subscriber = rospy.Subscriber(
            self.outage_active_topic,
            Bool,
            self._outage_callback,
            queue_size=5,
            tcp_nodelay=True,
        )
        self.map_odom_subscriber = rospy.Subscriber(
            self.map_odom_topic,
            Odometry,
            self._map_odom_callback,
            queue_size=20,
            tcp_nodelay=True,
        )
        self.distance_odom_subscriber = rospy.Subscriber(
            self.distance_odom_topic,
            Odometry,
            self._distance_odom_callback,
            queue_size=50,
            tcp_nodelay=True,
        )
        self.timer = rospy.Timer(
            rospy.Duration(1.0 / self.publish_rate_hz), self._timer_callback
        )

        self._set_mode("WAITING_FOR_RTK_DATUM")
        rospy.loginfo(
            "Final arrival fix: raw RTK=%s, dead-reckoning pose=%s, output=%s. "
            "Synthetic fixes are arrival-only and never feed localization.",
            self.raw_fix_topic,
            self.map_odom_topic,
            self.output_topic,
        )

    def _new_to_ll_proxy(self):
        return rospy.ServiceProxy(self.to_ll_service, ToLL, persistent=True)

    def _reset_to_ll_proxy(self):
        try:
            self.to_ll.close()
        except (AttributeError, rospy.ServiceException):
            pass
        # A closed persistent proxy cannot reconnect itself. Recreate it so an
        # expected pre-datum failure does not break the later outage timer.
        self.to_ll = self._new_to_ll_proxy()

    @staticmethod
    def _valid_position(msg):
        return (
            msg.status.status >= NavSatStatus.STATUS_FIX
            and math.isfinite(msg.latitude)
            and math.isfinite(msg.longitude)
            and -90.0 <= msg.latitude <= 90.0
            and -180.0 <= msg.longitude <= 180.0
        )

    @staticmethod
    def _odom_position(msg):
        position = msg.pose.pose.position
        values = (float(position.x), float(position.y))
        return values if all(math.isfinite(value) for value in values) else None

    def _set_mode(self, mode):
        if mode == self.current_mode:
            return
        previous = self.current_mode or "STARTUP"
        self.current_mode = mode
        self.mode_publisher.publish(String(data=mode))
        rospy.logwarn("Final arrival mode: %s -> %s", previous, mode)

    def _outage_callback(self, msg):
        active = bool(msg.data)
        with self.lock:
            if active == self.outage_active:
                return
            self.outage_active = active
            self.outage_distance_m = 0.0
            self.last_distance_position = self.latest_distance_position
            self._set_mode("DEAD_RECKONING" if active else "RAW_RTK")

    def _raw_fix_callback(self, msg):
        with self.lock:
            if self.outage_active or not self._valid_position(msg):
                return
            self._set_mode("RAW_RTK")
            self.publisher.publish(msg)

    def _map_odom_callback(self, msg):
        if self._odom_position(msg) is None:
            return
        with self.lock:
            self.latest_map_odom = msg
            self.latest_map_odom_receipt = time.monotonic()

    def _distance_odom_callback(self, msg):
        position = self._odom_position(msg)
        if position is None:
            return
        with self.lock:
            self.latest_distance_position = position
            if not self.outage_active:
                self.last_distance_position = position
                return
            if self.last_distance_position is None:
                self.last_distance_position = position
                return
            step = math.hypot(
                position[0] - self.last_distance_position[0],
                position[1] - self.last_distance_position[1],
            )
            self.last_distance_position = position
            # A one-cycle odometry discontinuity is not travelled distance.
            if step <= 1.0:
                self.outage_distance_m += step

    def _build_dead_reckoning_fix(self, odom):
        request = ToLLRequest()
        request.map_point.x = float(odom.pose.pose.position.x)
        request.map_point.y = float(odom.pose.pose.position.y)
        request.map_point.z = 0.0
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

        sigma = min(
            self.maximum_sigma_m,
            self.initial_sigma_m
            + self.sigma_per_meter * max(0.0, self.outage_distance_m),
        )
        variance = sigma * sigma

        fix = NavSatFix()
        fix.header.stamp = rospy.Time.now()
        fix.header.frame_id = "gps_link"
        # STATUS_FIX deliberately marks this as degraded rather than precise
        # RTK. gps_waypoint may use it for arrival; the EKF never receives it.
        fix.status.status = NavSatStatus.STATUS_FIX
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
        return fix, sigma

    def _timer_callback(self, _event):
        with self.lock:
            if not self.outage_active:
                return
            odom = self.latest_map_odom
            receipt = self.latest_map_odom_receipt

        if odom is None or receipt is None:
            rospy.logwarn_throttle(
                2.0,
                "Dead-reckoning arrival is waiting for %s.",
                self.map_odom_topic,
            )
            return
        age = time.monotonic() - receipt
        if age > self.odom_timeout_sec:
            rospy.logerr_throttle(
                1.0,
                "Dead-reckoning arrival stopped: map odometry is stale for %.2fs.",
                age,
            )
            return

        try:
            fix, sigma = self._build_dead_reckoning_fix(odom)
        except (rospy.ServiceException, ValueError, AttributeError) as exc:
            self._reset_to_ll_proxy()
            rospy.logwarn_throttle(
                2.0,
                "Dead-reckoning arrival cannot use %s yet: %s. An initial real "
                "RTK datum is required before a GNSS outage.",
                self.to_ll_service,
                exc,
            )
            return

        with self.lock:
            if not self.outage_active:
                return
            self._set_mode("DEAD_RECKONING")
            self.publisher.publish(fix)
            distance = self.outage_distance_m
        rospy.logwarn_throttle(
            2.0,
            "Arrival uses dead reckoning: travelled=%.2fm estimated_sigma=%.2fm.",
            distance,
            sigma,
        )


if __name__ == "__main__":
    rospy.init_node("final_arrival_fix")
    FinalArrivalFix()
    rospy.spin()
