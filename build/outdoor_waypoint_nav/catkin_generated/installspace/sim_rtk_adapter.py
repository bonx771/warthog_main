#!/usr/bin/env python3
"""Prepare Gazebo GPS for final-flow tests without touching the real stack.

The Gazebo plugin publishes a valid NavSatFix with STATUS_FIX and unknown/zero
covariance.  The real final GNSS gate intentionally accepts only GBAS/RTK-FIXED
quality, so a simulation-only adapter is required.  Some installed Warthog
overlays also use a different geographic origin.  Their local GPS displacement
is therefore rebased around points_sim.txt using WGS84 radii while preserving
one output for every actual Gazebo GPS sample.
"""

import copy
import math
import xml.etree.ElementTree as ET

import rospy
from hector_gazebo_plugins.srv import (
    SetReferenceGeoPose,
    SetReferenceGeoPoseRequest,
)
from sensor_msgs.msg import NavSatFix, NavSatStatus


WGS84_EQUATORIAL_RADIUS_M = 6378137.0
WGS84_FLATTENING = 1.0 / 298.257223563
WGS84_ECCENTRICITY_SQUARED = (
    2.0 * WGS84_FLATTENING - WGS84_FLATTENING ** 2
)


class SimRtkAdapter:
    def __init__(self):
        self.input_topic = rospy.get_param("~input_topic", "/navsat/fix")
        self.output_topic = rospy.get_param(
            "~output_topic", "/outdoor_waypoint_nav/gps/fix_rtk_sim"
        )
        self.robot_description_param = rospy.get_param(
            "~robot_description_param", "/robot_description"
        )
        self.horizontal_sigma_m = float(
            rospy.get_param("~horizontal_sigma_m", 0.05)
        )
        self.vertical_sigma_m = float(
            rospy.get_param("~vertical_sigma_m", 0.10)
        )
        self.rebase_enabled = bool(
            rospy.get_param("~rebase_enabled", True)
        )
        self.set_reference_enabled = bool(
            rospy.get_param("~set_reference_enabled", False)
        )
        self.set_reference_service = rospy.get_param(
            "~set_reference_service",
            self.input_topic.rstrip("/") + "/set_reference_geopose",
        )
        self.reference_latitude = float(
            rospy.get_param("~reference_latitude", 49.9)
        )
        self.reference_longitude = float(
            rospy.get_param("~reference_longitude", 8.9)
        )
        self.reference_altitude = float(
            rospy.get_param("~reference_altitude", 0.0)
        )
        self.reference_heading_deg = float(
            rospy.get_param("~reference_heading_deg", 0.0)
        )
        self.reference_service_timeout_sec = float(
            rospy.get_param("~reference_service_timeout_sec", 30.0)
        )

        for name, value in (
            ("horizontal_sigma_m", self.horizontal_sigma_m),
            ("vertical_sigma_m", self.vertical_sigma_m),
            ("reference_latitude", self.reference_latitude),
            ("reference_longitude", self.reference_longitude),
            ("reference_altitude", self.reference_altitude),
            ("reference_heading_deg", self.reference_heading_deg),
            (
                "reference_service_timeout_sec",
                self.reference_service_timeout_sec,
            ),
        ):
            if not math.isfinite(value):
                raise rospy.ROSException("~{} must be finite".format(name))
        if self.horizontal_sigma_m <= 0.0 or self.vertical_sigma_m <= 0.0:
            raise rospy.ROSException("RTK sigmas must be > 0")
        if self.reference_service_timeout_sec <= 0.0:
            raise rospy.ROSException("~reference_service_timeout_sec must be > 0")
        if not -90.0 <= self.reference_latitude <= 90.0:
            raise rospy.ROSException("~reference_latitude must be in [-90, 90]")
        if not -180.0 <= self.reference_longitude <= 180.0:
            raise rospy.ROSException("~reference_longitude must be in [-180, 180]")
        if self.rebase_enabled and self.set_reference_enabled:
            raise rospy.ROSException(
                "~rebase_enabled and ~set_reference_enabled are mutually "
                "exclusive; rebasing avoids Hector's stale earth-radius bug"
            )

        self.raw_origin = None
        self.raw_radius_north_m = None
        self.raw_radius_east_m = None
        (
            self.target_radius_north_m,
            self.target_radius_east_m,
        ) = self._earth_radii(self.reference_latitude)
        if self.rebase_enabled:
            configured_origin = self._configured_gps_origin()
            if configured_origin is not None:
                self._set_raw_origin(*configured_origin)

        if self.set_reference_enabled:
            self._set_gazebo_reference()

        self.publisher = rospy.Publisher(
            self.output_topic, NavSatFix, queue_size=20
        )
        self.subscriber = rospy.Subscriber(
            self.input_topic,
            NavSatFix,
            self._fix_callback,
            queue_size=20,
            tcp_nodelay=True,
        )
        rospy.logwarn(
            "SIMULATION ONLY RTK adapter: %s -> %s (rebase=%s, horizontal "
            "sigma %.3f m).",
            self.input_topic,
            self.output_topic,
            "on" if self.rebase_enabled else "off",
            self.horizontal_sigma_m,
        )

    @staticmethod
    def _earth_radii(latitude_deg):
        latitude_rad = math.radians(latitude_deg)
        sin_latitude = math.sin(latitude_rad)
        inverse = 1.0 / (
            1.0
            - WGS84_ECCENTRICITY_SQUARED
            * sin_latitude
            * sin_latitude
        )
        prime_vertical = WGS84_EQUATORIAL_RADIUS_M * math.sqrt(inverse)
        radius_north = (
            prime_vertical
            * (1.0 - WGS84_ECCENTRICITY_SQUARED)
            * inverse
        )
        radius_east = prime_vertical * math.cos(latitude_rad)
        return radius_north, radius_east

    def _configured_gps_origin(self):
        """Read the plugin's immutable world origin, also after a restart."""
        description = rospy.get_param(self.robot_description_param, "")
        if not description:
            rospy.logwarn(
                "Cannot read %s; the first valid Gazebo GPS sample will be "
                "used as the simulation origin.",
                self.robot_description_param,
            )
            return None
        try:
            root = ET.fromstring(description)
            candidates = []
            for plugin in root.iter("plugin"):
                filename = plugin.get("filename", "")
                if "gazebo_ros_gps" not in filename:
                    continue
                topic = (plugin.findtext("topicName") or "").strip()
                latitude = float(plugin.findtext("referenceLatitude"))
                longitude = float(plugin.findtext("referenceLongitude"))
                altitude_text = plugin.findtext("referenceAltitude")
                altitude = float(altitude_text) if altitude_text else 0.0
                candidates.append((topic, latitude, longitude, altitude))
            if not candidates:
                raise ValueError("no Hector GPS plugin found")
            normalized_input = "/" + self.input_topic.strip("/")
            selected = next(
                (
                    item
                    for item in candidates
                    if "/" + item[0].strip("/") == normalized_input
                ),
                candidates[0],
            )
            return selected[1], selected[2], selected[3]
        except (ET.ParseError, TypeError, ValueError) as exc:
            rospy.logwarn(
                "Cannot parse Gazebo GPS origin from %s: %s. The first valid "
                "sample will be used instead.",
                self.robot_description_param,
                exc,
            )
            return None

    def _set_raw_origin(self, latitude, longitude, altitude):
        self.raw_origin = (
            float(latitude),
            float(longitude),
            float(altitude),
        )
        (
            self.raw_radius_north_m,
            self.raw_radius_east_m,
        ) = self._earth_radii(self.raw_origin[0])
        rospy.logwarn(
            "Gazebo GPS rebased from lat=%.8f lon=%.8f to "
            "lat=%.8f lon=%.8f.",
            self.raw_origin[0],
            self.raw_origin[1],
            self.reference_latitude,
            self.reference_longitude,
        )

    def _set_gazebo_reference(self):
        """Align the plugin datum with points_sim before forwarding GPS."""
        rospy.logwarn(
            "Waiting for Gazebo GPS reference service %s...",
            self.set_reference_service,
        )
        rospy.wait_for_service(
            self.set_reference_service,
            timeout=self.reference_service_timeout_sec,
        )
        request = SetReferenceGeoPoseRequest()
        request.geo_pose.position.latitude = self.reference_latitude
        request.geo_pose.position.longitude = self.reference_longitude
        request.geo_pose.position.altitude = self.reference_altitude
        # SetReferenceGeoPose accepts an ENU GeoPose yaw. Hector internally
        # converts it with reference_heading = pi/2 - yaw, so yaw=0 is
        # equivalent to the Warthog URDF's referenceHeading=90 degrees.
        half_heading = math.radians(self.reference_heading_deg) * 0.5
        request.geo_pose.orientation.x = 0.0
        request.geo_pose.orientation.y = 0.0
        request.geo_pose.orientation.z = math.sin(half_heading)
        request.geo_pose.orientation.w = math.cos(half_heading)

        set_reference = rospy.ServiceProxy(
            self.set_reference_service, SetReferenceGeoPose
        )
        set_reference(request)
        rospy.logwarn(
            "Gazebo GPS datum set to lat=%.8f lon=%.8f GeoPose yaw=%.2f deg "
            "before RTK forwarding.",
            self.reference_latitude,
            self.reference_longitude,
            self.reference_heading_deg,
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

    def _fix_callback(self, msg):
        adapted = copy.deepcopy(msg)
        if self._valid_position(msg):
            if self.rebase_enabled:
                self._rebase_position(adapted, msg)
            horizontal_variance = self.horizontal_sigma_m ** 2
            vertical_variance = self.vertical_sigma_m ** 2
            adapted.status.status = NavSatStatus.STATUS_GBAS_FIX
            adapted.status.service = (
                adapted.status.service | NavSatStatus.SERVICE_GPS
            )
            adapted.position_covariance = [
                horizontal_variance,
                0.0,
                0.0,
                0.0,
                horizontal_variance,
                0.0,
                0.0,
                0.0,
                vertical_variance,
            ]
            adapted.position_covariance_type = (
                NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
            )
        # NO_FIX and invalid samples remain invalid. This preserves the final
        # gate's physical-loss watchdog instead of hiding a stopped GPS source.
        self.publisher.publish(adapted)

    def _rebase_position(self, adapted, raw):
        if self.raw_origin is None:
            raw_altitude = (
                float(raw.altitude) if math.isfinite(raw.altitude) else 0.0
            )
            self._set_raw_origin(
                float(raw.latitude), float(raw.longitude), raw_altitude
            )

        latitude_delta_rad = math.radians(
            float(raw.latitude) - self.raw_origin[0]
        )
        longitude_delta_deg = (
            (float(raw.longitude) - self.raw_origin[1] + 180.0) % 360.0
        ) - 180.0
        longitude_delta_rad = math.radians(longitude_delta_deg)
        north_m = latitude_delta_rad * self.raw_radius_north_m
        east_m = longitude_delta_rad * self.raw_radius_east_m

        adapted.latitude = self.reference_latitude + math.degrees(
            north_m / self.target_radius_north_m
        )
        adapted.longitude = self.reference_longitude + math.degrees(
            east_m / self.target_radius_east_m
        )
        if math.isfinite(raw.altitude):
            adapted.altitude = self.reference_altitude + (
                float(raw.altitude) - self.raw_origin[2]
            )
        else:
            adapted.altitude = self.reference_altitude


if __name__ == "__main__":
    rospy.init_node("sim_rtk_adapter")
    SimRtkAdapter()
    rospy.spin()
