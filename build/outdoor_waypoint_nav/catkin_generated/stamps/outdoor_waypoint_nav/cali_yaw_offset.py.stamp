#!/usr/bin/env python3
"""Calibrate robot_localization's navsat yaw_offset from a straight GNSS run.

The yaw source is an IMU topic.  GNSS heading is intentionally not used.  A
NavSatFix topic is used only to estimate the true ENU direction of travel.
Precise RTK uses the original short-run limits. Valid GPS/SBAS/RTK FLOAT
positions can use a longer run with separate noise limits. Quality changes
restart the measurement rather than mixing incompatible position solutions.
Only the yaw_offset scalar in the configured YAML file is replaced atomically.
"""

import json
import math
import os
import re
import stat
import statistics
import tempfile
import threading
from collections import deque

import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
from std_msgs.msg import Float64, String


EARTH_RADIUS_M = 6378137.0
IMU_TOPIC = "/imu/data_new"
PROFILE_FIELDS = (
    "max_baseline_radius", "start_distance", "min_distance", "max_distance",
    "stop_duration", "stop_radius", "min_samples", "outlier_threshold",
    "max_line_rms", "max_line_error", "max_course_difference",
)


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_yaw(quaternion):
    values = (quaternion.x, quaternion.y, quaternion.z, quaternion.w)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("IMU quaternion contains a non-finite value")
    norm = math.sqrt(sum(value * value for value in values))
    if norm < 1e-9:
        raise ValueError("IMU quaternion has zero norm")
    x, y, z, w = (value / norm for value in values)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def circular_mean(values):
    values = list(values)
    if not values:
        raise ValueError("cannot average an empty angle sequence")
    return math.atan2(
        statistics.fmean(math.sin(value) for value in values),
        statistics.fmean(math.cos(value) for value in values),
    )


def circular_rms(values, center):
    values = list(values)
    if not values:
        return 0.0
    return math.sqrt(
        statistics.fmean(normalize_angle(value - center) ** 2 for value in values)
    )


def fit_line_once(samples):
    """Orthogonal 2-D line fit. Samples contain x/y in fields 0 and 1."""
    if len(samples) < 2:
        raise ValueError("at least two samples are required for a line fit")

    mean_x = statistics.fmean(sample[0] for sample in samples)
    mean_y = statistics.fmean(sample[1] for sample in samples)
    covariance_xx = statistics.fmean((sample[0] - mean_x) ** 2 for sample in samples)
    covariance_yy = statistics.fmean((sample[1] - mean_y) ** 2 for sample in samples)
    covariance_xy = statistics.fmean(
        (sample[0] - mean_x) * (sample[1] - mean_y) for sample in samples
    )

    course = 0.5 * math.atan2(
        2.0 * covariance_xy,
        covariance_xx - covariance_yy,
    )
    delta_x = samples[-1][0] - samples[0][0]
    delta_y = samples[-1][1] - samples[0][1]
    if math.cos(course) * delta_x + math.sin(course) * delta_y < 0.0:
        course = normalize_angle(course + math.pi)

    normal_x = -math.sin(course)
    normal_y = math.cos(course)
    residuals = [
        abs((sample[0] - mean_x) * normal_x + (sample[1] - mean_y) * normal_y)
        for sample in samples
    ]
    return course, residuals


def robust_line_fit(samples, absolute_outlier_m):
    inliers = list(samples)
    for _ in range(4):
        course, residuals = fit_line_once(inliers)
        median = statistics.median(residuals)
        mad = statistics.median(abs(value - median) for value in residuals)
        robust_limit = median + 3.5 * max(1.4826 * mad, 0.02)
        limit = max(float(absolute_outlier_m), robust_limit)
        filtered = [
            sample for sample, residual in zip(inliers, residuals) if residual <= limit
        ]
        if len(filtered) < 2 or len(filtered) == len(inliers):
            break
        inliers = filtered

    course, residuals = fit_line_once(inliers)
    return {
        "course": course,
        "inliers": inliers,
        "rms_m": math.sqrt(statistics.fmean(value * value for value in residuals)),
        "max_m": max(residuals),
    }


def read_yaml_scalar(path, key):
    with open(path, "r", encoding="utf-8") as stream:
        text = stream.read()
    pattern = re.compile(
        r"^(\s*" + re.escape(key) + r"\s*:\s*)([^#\r\n]+?)(\s*(?:#.*)?)$",
        re.MULTILINE,
    )
    matches = list(pattern.finditer(text))
    if len(matches) != 1:
        raise ValueError(
            "%s must contain exactly one '%s:' entry; found %d"
            % (path, key, len(matches))
        )
    return float(matches[0].group(2).strip())


def replace_yaml_scalar_atomic(path, key, value_text):
    """Replace one YAML scalar while preserving every other byte-level line."""
    with open(path, "r", encoding="utf-8") as stream:
        original = stream.read()

    pattern = re.compile(
        r"^(\s*" + re.escape(key) + r"\s*:\s*)([^#\r\n]+?)(\s*(?:#.*)?)$",
        re.MULTILINE,
    )
    matches = list(pattern.finditer(original))
    if len(matches) != 1:
        raise ValueError(
            "%s must contain exactly one '%s:' entry; found %d"
            % (path, key, len(matches))
        )

    old_value = matches[0].group(2).strip()
    updated = pattern.sub(
        lambda match: match.group(1) + value_text + match.group(3),
        original,
        count=1,
    )
    if updated == original:
        return old_value, False

    directory = os.path.dirname(os.path.abspath(path))
    source_mode = stat.S_IMODE(os.stat(path).st_mode)
    descriptor, temporary_path = tempfile.mkstemp(
        prefix=".yaw_offset.", suffix=".tmp", dir=directory
    )
    try:
        os.fchmod(descriptor, source_mode)
        with os.fdopen(descriptor, "w", encoding="utf-8") as stream:
            descriptor = -1
            stream.write(updated)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary_path, path)
    except Exception:
        if descriptor >= 0:
            os.close(descriptor)
        try:
            os.unlink(temporary_path)
        except OSError:
            pass
        raise

    return old_value, True


class YawOffsetCalibrator:
    def __init__(self):
        self.lock = threading.RLock()
        self.done = False
        self.start_time = rospy.Time.now()

        self.gps_topic = rospy.get_param("~gps_topic", "/gps/fix")
        # This calibration must use exactly the same dedicated INS heading as
        # navsat_transform and the EKFs. Keep it constant so a stale ROS
        # parameter cannot silently switch the calibration to another IMU.
        self.imu_topic = IMU_TOPIC
        self.config_file = os.path.abspath(
            os.path.expanduser(rospy.get_param("~config_file"))
        )

        self.max_gps_variance = float(rospy.get_param("~max_gps_variance_m2", 0.04))
        self.sync_slop = float(rospy.get_param("~sync_slop_sec", 0.25))
        self.baseline_samples_required = int(rospy.get_param("~baseline_samples", 8))
        self.max_baseline_radius = float(rospy.get_param("~max_baseline_radius_m", 0.20))
        self.start_distance = float(rospy.get_param("~start_distance_m", 0.40))
        self.min_distance = float(rospy.get_param("~min_distance_m", 10.0))
        self.max_distance = float(rospy.get_param("~max_distance_m", 15.0))
        self.stop_duration = float(rospy.get_param("~stop_duration_sec", 2.0))
        self.stop_radius = float(rospy.get_param("~stop_radius_m", 0.18))
        self.min_samples = int(rospy.get_param("~min_samples", 20))
        self.outlier_threshold = float(rospy.get_param("~outlier_threshold_m", 0.50))
        self.max_line_rms = float(rospy.get_param("~max_line_rms_m", 0.25))
        self.max_line_error = float(rospy.get_param("~max_line_error_m", 0.60))
        self.max_course_difference = math.radians(
            float(rospy.get_param("~max_course_difference_deg", 2.0))
        )
        self.max_imu_yaw_rms = math.radians(
            float(rospy.get_param("~max_imu_yaw_rms_deg", 5.0))
        )
        self.min_imu_messages = int(rospy.get_param("~min_imu_messages", 30))
        self.min_unique_imu_values = int(rospy.get_param("~min_unique_imu_values", 5))
        self.output_decimals = int(rospy.get_param("~output_decimals", 3))
        self.max_wait = float(rospy.get_param("~max_wait_sec", 300.0))
        self.dry_run = bool(rospy.get_param("~dry_run", False))
        self.allow_non_rtk = bool(rospy.get_param("~allow_non_rtk", True))
        self.normal_max_gps_variance = float(
            rospy.get_param("~normal_max_gps_variance_m2", 25.0)
        )
        self.quality_switch_samples = int(rospy.get_param("~quality_switch_samples", 3))
        self.gps_timeout = float(rospy.get_param("~gps_timeout_sec", 1.5))
        self.max_gps_gap = float(rospy.get_param("~max_gps_gap_sec", 2.0))
        self.max_course_noise = math.radians(
            float(rospy.get_param("~normal_max_course_noise_deg", 10.0))
        )
        self.odom_topic = str(rospy.get_param("~odom_topic", "/warthog_velocity_controller/odom"))
        self.odom_timeout = float(rospy.get_param("~odom_timeout_sec", 0.5))
        self.stationary_speed = float(rospy.get_param("~stationary_speed_mps", 0.05))
        self.stationary_yaw_rate = float(rospy.get_param("~stationary_yaw_rate_radps", 0.10))
        self.profiles = {"RTK_PRECISE": {name: getattr(self, name) for name in PROFILE_FIELDS}}
        self.profiles["GNSS_NORMAL"] = {
            "max_baseline_radius": float(rospy.get_param("~normal_max_baseline_radius_m", 3.0)),
            "start_distance": float(rospy.get_param("~normal_start_distance_m", 3.0)),
            "min_distance": float(rospy.get_param("~normal_min_distance_m", 30.0)),
            "max_distance": float(rospy.get_param("~normal_max_distance_m", 50.0)),
            "stop_duration": float(rospy.get_param("~normal_stop_duration_sec", 5.0)),
            "stop_radius": float(rospy.get_param("~normal_stop_radius_m", 2.5)),
            "min_samples": int(rospy.get_param("~normal_min_samples", 30)),
            "outlier_threshold": float(rospy.get_param("~normal_outlier_threshold_m", 3.0)),
            "max_line_rms": float(rospy.get_param("~normal_max_line_rms_m", 2.5)),
            "max_line_error": float(rospy.get_param("~normal_max_line_error_m", 6.0)),
            "max_course_difference": math.radians(
                float(rospy.get_param("~normal_max_course_difference_deg", 8.0))
            ),
        }

        if not os.path.isfile(self.config_file):
            raise ValueError("config file does not exist: %s" % self.config_file)
        if not self.dry_run and not os.access(self.config_file, os.W_OK):
            raise ValueError("config file is not writable: %s" % self.config_file)
        if self.baseline_samples_required < 3:
            raise ValueError("baseline_samples must be at least 3")
        if not 0.0 < self.min_distance < self.max_distance:
            raise ValueError("require 0 < min_distance_m < max_distance_m")
        if self.output_decimals < 0 or self.output_decimals > 9:
            raise ValueError("output_decimals must be in the range 0..9")
        for mode, limits in self.profiles.items():
            if not all(math.isfinite(value) and value > 0 for value in limits.values()):
                raise ValueError("%s calibration limits must be finite and positive" % mode)
            if limits["min_distance"] >= limits["max_distance"]:
                raise ValueError("%s requires min_distance_m < max_distance_m" % mode)
            if limits["min_samples"] < 4:
                raise ValueError("%s requires at least four GPS samples" % mode)
        if (not all(math.isfinite(value) and value > 0 for value in (
                self.max_gps_variance, self.normal_max_gps_variance, self.gps_timeout,
                self.max_gps_gap, self.sync_slop, self.odom_timeout,
                self.stationary_speed, self.stationary_yaw_rate)) or
                self.quality_switch_samples < 1 or not 0 < self.max_course_noise < math.pi / 2):
            raise ValueError("invalid GNSS quality, timestamp or motion limits")

        self.magnetic_declination = self._resolve_magnetic_declination()
        self.origin = None
        self.latest_imu = None
        self.latest_odom = None
        self.odom_stationary_since = None
        self.profile = None
        self.quality_candidate = None
        self.quality_candidate_count = 0
        self.last_gps_stamp = None
        self.last_seen_gps_stamp = None
        self.stationary_endpoint = None
        self.accepted_statuses = set()
        self.normal_max_distance_warned = False
        self.baseline = deque(maxlen=self.baseline_samples_required)
        self.baseline_xy = None
        self.armed = False
        self.moving = False
        self.start_xy = None
        self.samples = []
        self.recent = deque()
        self.next_progress = 1.0
        self.imu_message_count = 0
        self.imu_orientation_fingerprints = set()

        self.result_publisher = rospy.Publisher(
            "~result", Float64, queue_size=1, latch=True
        )
        self.status_publisher = rospy.Publisher(
            "~status", String, queue_size=1, latch=True
        )
        rospy.Subscriber(self.imu_topic, Imu, self._imu_callback, queue_size=200)
        rospy.Subscriber(self.gps_topic, NavSatFix, self._gps_callback, queue_size=50)
        if self.odom_topic:
            rospy.Subscriber(self.odom_topic, Odometry, self._odom_callback, queue_size=20)
        rospy.Timer(rospy.Duration(1.0), self._timer_callback)

        self._publish_status("WAITING_FOR_STATIONARY_BASELINE")
        rospy.logwarn(
            "[yaw_cal] Keep stationary until ARMED, then drive FORWARD and straight. "
            "RTK: %.1f--%.1f m; GPS/SBAS/FLOAT fallback: %s. Follow the selected profile's ARMED log.",
            self.profiles["RTK_PRECISE"]["min_distance"],
            self.profiles["RTK_PRECISE"]["max_distance"],
            ("%.1f--%.1f m" % (self.profiles["GNSS_NORMAL"]["min_distance"],
                                   self.profiles["GNSS_NORMAL"]["max_distance"]))
            if self.allow_non_rtk else "disabled",
        )
        rospy.loginfo(
            "[yaw_cal] heading_source=%s gps_position=%s gps_heading=UNUSED config=%s declination=%.7f rad",
            self.imu_topic,
            self.gps_topic,
            self.config_file,
            self.magnetic_declination,
        )

    def _resolve_magnetic_declination(self):
        private_value = rospy.get_param("~magnetic_declination_radians", None)
        if private_value is not None:
            return float(private_value)
        live_name = "/outdoor_waypoint_nav/navsat_transform/magnetic_declination_radians"
        if rospy.has_param(live_name):
            return float(rospy.get_param(live_name))
        return read_yaml_scalar(self.config_file, "magnetic_declination_radians")

    @staticmethod
    def _stamp(header):
        return header.stamp if header.stamp != rospy.Time(0) else rospy.Time.now()

    @staticmethod
    def _imu_orientation_fingerprint(msg):
        values = (
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w,
        )
        return tuple(round(float(value), 10) for value in values)

    def _imu_callback(self, msg):
        if msg.orientation_covariance[0] < 0:
            rospy.logwarn_throttle(5.0, "[yaw_cal] IMU reports unavailable orientation")
            return
        try:
            yaw = quaternion_yaw(msg.orientation)
        except ValueError as exc:
            rospy.logwarn_throttle(5.0, "[yaw_cal] Invalid IMU orientation: %s", exc)
            return

        stamp = self._stamp(msg.header)
        with self.lock:
            self.latest_imu = (stamp, yaw)
            if self.moving and not self.done:
                self.imu_message_count += 1
                if len(self.imu_orientation_fingerprints) < 10000:
                    self.imu_orientation_fingerprints.add(
                        self._imu_orientation_fingerprint(msg)
                    )

    def _odom_callback(self, msg):
        """Wheel twist is used only for start/stop detection, never for heading."""
        stamp = self._stamp(msg.header)
        age = (rospy.Time.now() - stamp).to_sec()
        velocity = msg.twist.twist
        values = (velocity.linear.x, velocity.linear.y, velocity.angular.z)
        if not all(math.isfinite(value) for value in values) or not -0.05 <= age <= self.odom_timeout:
            return
        moving = (math.hypot(velocity.linear.x, velocity.linear.y) > self.stationary_speed or
                  abs(velocity.angular.z) > self.stationary_yaw_rate)
        with self.lock:
            if self.latest_odom is not None and stamp <= self.latest_odom[0]:
                return
            gap = self.latest_odom is None or (stamp - self.latest_odom[0]).to_sec() > self.odom_timeout
            if moving:
                self.odom_stationary_since = None
            elif gap or self.odom_stationary_since is None:
                self.odom_stationary_since = stamp
            self.latest_odom = (stamp, moving)

    def _wheel_motion(self, gps_time):
        if self.latest_odom is None or abs(gps_time - self.latest_odom[0].to_sec()) > self.odom_timeout:
            return None
        duration = 0.0 if self.odom_stationary_since is None else max(
            0.0, gps_time - self.odom_stationary_since.to_sec()
        )
        return self.latest_odom[1], duration

    def _reset_measurement(self, reason):
        self.origin = None
        self.baseline.clear()
        self.baseline_xy = None
        self.armed = False
        self.moving = False
        self.start_xy = None
        self.samples.clear()
        self.recent.clear()
        self.stationary_endpoint = None
        self.imu_message_count = 0
        self.imu_orientation_fingerprints.clear()
        self.accepted_statuses.clear()
        self.last_gps_stamp = None
        self.next_progress = 1.0
        self.normal_max_distance_warned = False
        self._publish_status("WAITING_FOR_STATIONARY_BASELINE")
        rospy.logwarn("[yaw_cal] %s. Keep the robot stationary and wait for a new ARMED message.", reason)

    def _select_profile(self, mode):
        if mode == self.profile:
            self.quality_candidate = None
            self.quality_candidate_count = 0
            return True
        if self.profile is not None:
            if mode != self.quality_candidate:
                self.quality_candidate = mode
                self.quality_candidate_count = 0
            self.quality_candidate_count += 1
            if self.quality_candidate_count < self.quality_switch_samples:
                return False
        previous = self.profile or "UNSELECTED"
        self.profile = mode
        self.quality_candidate = None
        self.quality_candidate_count = 0
        for name, value in self.profiles[mode].items():
            setattr(self, name, value)
        self._reset_measurement("GNSS profile %s -> %s" % (previous, mode))
        rospy.loginfo(
            "[yaw_cal] profile=%s run=%.1f--%.1f m stop=%.1f s; heading remains %s",
            mode, self.min_distance, self.max_distance, self.stop_duration, self.imu_topic,
        )
        return True

    def _quality_mode(self, msg, variance):
        if msg.status.status == NavSatStatus.STATUS_GBAS_FIX and variance <= self.max_gps_variance:
            return "RTK_PRECISE"
        if self.allow_non_rtk and variance <= self.normal_max_gps_variance:
            return "GNSS_NORMAL"
        return None

    def _position_radius_limit(self, configured, samples):
        if self.profile != "GNSS_NORMAL":
            return configured
        sigma = math.sqrt(max(item[4] for item in samples))
        return max(configured, 2.5 * sigma)

    def _local_xy(self, latitude, longitude):
        latitude_rad = math.radians(latitude)
        longitude_rad = math.radians(longitude)
        if self.origin is None:
            self.origin = (latitude_rad, longitude_rad)
        origin_latitude, origin_longitude = self.origin
        east = (
            EARTH_RADIUS_M
            * math.cos(0.5 * (latitude_rad + origin_latitude))
            * (longitude_rad - origin_longitude)
        )
        north = EARTH_RADIUS_M * (latitude_rad - origin_latitude)
        return east, north

    def _gps_variance(self, msg):
        if msg.position_covariance_type == NavSatFix.COVARIANCE_TYPE_UNKNOWN:
            return float("inf")
        covariance = msg.position_covariance
        if len(covariance) < 5:
            return float("inf")
        values = (float(covariance[0]), float(covariance[4]))
        if not all(math.isfinite(value) and value >= 0.0 for value in values):
            return float("inf")
        return max(values)

    def _gps_callback(self, msg):
        if self.done:
            return
        if msg.status.status not in (NavSatStatus.STATUS_FIX, NavSatStatus.STATUS_SBAS_FIX,
                                     NavSatStatus.STATUS_GBAS_FIX):
            rospy.logwarn_throttle(5.0, "[yaw_cal] Waiting for a valid GNSS fix")
            with self.lock:
                self.quality_candidate = None
                self.quality_candidate_count = 0
            return
        if (not math.isfinite(msg.latitude) or not math.isfinite(msg.longitude) or
                not -90 <= msg.latitude <= 90 or not -180 <= msg.longitude <= 180):
            return
        gps_variance = self._gps_variance(msg)
        mode = self._quality_mode(msg, gps_variance)
        if mode is None:
            rospy.logwarn_throttle(
                5.0,
                "[yaw_cal] GNSS quality rejected: status=%d variance=%.4f m^2 "
                "(precise RTK limit %.4f; normal fallback %s; covariance must be known)",
                msg.status.status, gps_variance, self.max_gps_variance,
                "<= %.4f m^2" % self.normal_max_gps_variance if self.allow_non_rtk else "disabled",
            )
            with self.lock:
                self.quality_candidate = None
                self.quality_candidate_count = 0
            return

        gps_stamp = self._stamp(msg.header)
        gps_age = (rospy.Time.now() - gps_stamp).to_sec()
        if not -0.05 <= gps_age <= self.gps_timeout:
            rospy.logwarn_throttle(5.0, "[yaw_cal] Stale/future GPS timestamp: age %.3f s", gps_age)
            return
        with self.lock:
            imu_item = self.latest_imu
        if imu_item is None:
            rospy.logwarn_throttle(5.0, "[yaw_cal] Waiting for IMU on %s", self.imu_topic)
            return
        imu_stamp, imu_yaw = imu_item
        age = abs((gps_stamp - imu_stamp).to_sec())
        if age > self.sync_slop:
            rospy.logwarn_throttle(
                5.0,
                "[yaw_cal] GPS/IMU timestamps differ by %.3f s (limit %.3f s)",
                age,
                self.sync_slop,
            )
            return

        with self.lock:
            if self.done:
                return
            if self.last_seen_gps_stamp is not None and gps_stamp <= self.last_seen_gps_stamp:
                return
            self.last_seen_gps_stamp = gps_stamp
            if not self._select_profile(mode):
                return
            if self.last_gps_stamp is not None and (gps_stamp - self.last_gps_stamp).to_sec() > self.max_gps_gap:
                self._reset_measurement("GNSS data gap exceeded %.1f s" % self.max_gps_gap)
            self.last_gps_stamp = gps_stamp
            self.accepted_statuses.add(int(msg.status.status))
            x, y = self._local_xy(msg.latitude, msg.longitude)
            sample = (x, y, gps_stamp.to_sec(), imu_yaw, gps_variance)
            wheel = self._wheel_motion(sample[2])
            if not self.armed:
                if wheel is not None and wheel[0]:
                    self.baseline.clear()
                    rospy.logwarn_throttle(2.0, "[yaw_cal] Wheel odometry reports motion; stop before ARMED")
                    return
                self.baseline.append(sample)
                if len(self.baseline) < self.baseline_samples_required:
                    return
                mean_x = statistics.fmean(item[0] for item in self.baseline)
                mean_y = statistics.fmean(item[1] for item in self.baseline)
                radius = max(
                    math.hypot(item[0] - mean_x, item[1] - mean_y)
                    for item in self.baseline
                )
                limit = self._position_radius_limit(self.max_baseline_radius, self.baseline)
                if radius > limit:
                    rospy.logwarn_throttle(
                        2.0,
                        "[yaw_cal] Robot/GPS is not stationary: baseline radius %.3f m > %.3f m (%s)",
                        radius, limit, self.profile,
                    )
                    return
                self.baseline_xy = (mean_x, mean_y)
                if self.profile == "GNSS_NORMAL":
                    # A longer geometric baseline is needed when position sigma
                    # is metres rather than centimetres. This is a conservative
                    # noise proxy, not a statistical accuracy guarantee.
                    variance = max(item[4] for item in self.baseline)
                    noise_distance = 1.1 * math.sqrt(2 * variance) / math.tan(self.max_course_noise)
                    self.min_distance = max(self.min_distance, noise_distance)
                    self.max_distance = max(self.max_distance, self.min_distance + 5.0)
                self.armed = True
                self._publish_status("ARMED")
                rospy.logwarn(
                    "[yaw_cal] ARMED (%s). Drive FORWARD and STRAIGHT %.1f--%.1f m, "
                    "then stop for %.1f s. Start/stop source: %s.",
                    self.profile, self.min_distance, self.max_distance, self.stop_duration,
                    "wheel odometry + GPS" if wheel is not None else "GPS positions",
                )
                return

            if not self.moving:
                if wheel is not None and not wheel[0]:
                    return
                distance_from_start = math.hypot(
                    x - self.baseline_xy[0], y - self.baseline_xy[1]
                )
                start_distance = self.start_distance
                if self.profile == "GNSS_NORMAL" and wheel is None:
                    start_distance = max(start_distance, 3.0 * math.sqrt(gps_variance))
                if distance_from_start < start_distance:
                    return
                baseline_yaw = circular_mean(item[3] for item in self.baseline)
                baseline_variance = statistics.fmean(item[4] for item in self.baseline)
                self.start_xy = self.baseline_xy
                self.samples = [
                    (
                        self.start_xy[0],
                        self.start_xy[1],
                        self.baseline[-1][2],
                        baseline_yaw,
                        baseline_variance,
                    )
                ]
                self.recent.clear()
                self.imu_message_count = 0
                self.imu_orientation_fingerprints.clear()
                self.moving = True
                self._publish_status("MEASURING")
                rospy.logwarn("[yaw_cal] Motion detected; calibration measurement started")

            self.samples.append(sample)
            self.recent.append(sample)
            # Retain the sample immediately before the stop-duration boundary
            # plus every newer sample. This gives a full time window without
            # unnecessarily making a requested 2 s stop take about 3 s.
            while (
                len(self.recent) >= 2
                and sample[2] - self.recent[1][2] >= self.stop_duration
            ):
                self.recent.popleft()

            distance = math.hypot(x - self.start_xy[0], y - self.start_xy[1])
            if distance >= self.next_progress:
                rospy.loginfo(
                    "[yaw_cal] progress %.2f m / %.1f--%.1f m (%d GPS samples)",
                    distance,
                    self.min_distance,
                    self.max_distance,
                    len(self.samples),
                )
                self.next_progress += 1.0

            if distance >= self.max_distance and self.profile == "RTK_PRECISE":
                rospy.logwarn(
                    "[yaw_cal] Reached %.2f m. STOP NOW; calculating from the first %.1f m.",
                    distance,
                    self.max_distance,
                )
                samples = list(self.samples)
            elif distance >= self.min_distance and self._is_stationary(sample[2]):
                if self.profile == "GNSS_NORMAL":
                    self.stationary_endpoint = (
                        statistics.fmean(item[0] for item in self.recent),
                        statistics.fmean(item[1] for item in self.recent),
                    )
                    distance = math.hypot(self.stationary_endpoint[0] - self.start_xy[0],
                                          self.stationary_endpoint[1] - self.start_xy[1])
                    if distance < self.min_distance:
                        rospy.logwarn_throttle(3.0,
                            "[yaw_cal] Averaged GPS displacement %.1f m < %.1f m; drive farther and stop again.",
                            distance, self.min_distance)
                        return
                rospy.logwarn(
                    "[yaw_cal] Stop detected at %.2f m; validating calibration.", distance
                )
                samples = list(self.samples)
            else:
                if distance >= self.max_distance and not self.normal_max_distance_warned:
                    self.normal_max_distance_warned = True
                    rospy.logwarn("[yaw_cal] Reached %.1f m (%s). STOP NOW; waiting for a stationary endpoint.",
                                  distance, self.profile)
                return

            self.done = True

        self._calculate_and_write(samples)

    def _is_stationary(self, current_time):
        if len(self.recent) < 4:
            return False
        if current_time - self.recent[0][2] < self.stop_duration:
            return False
        wheel = self._wheel_motion(current_time)
        if wheel is not None:
            return not wheel[0] and wheel[1] >= self.stop_duration
        mean_x = statistics.fmean(item[0] for item in self.recent)
        mean_y = statistics.fmean(item[1] for item in self.recent)
        radius = max(
            math.hypot(item[0] - mean_x, item[1] - mean_y) for item in self.recent
        )
        limit = self._position_radius_limit(self.stop_radius, self.recent)
        if radius > limit:
            return False
        if self.profile == "GNSS_NORMAL":
            # Prevent the relaxed noise radius from declaring a slow straight
            # drive stopped merely because it spans only a few metres.
            recent = list(self.recent)
            half = len(recent) // 2
            first, last = recent[:half], recent[-half:]
            dx = statistics.fmean(s[0] for s in last) - statistics.fmean(s[0] for s in first)
            dy = statistics.fmean(s[1] for s in last) - statistics.fmean(s[1] for s in first)
            dt = statistics.fmean(s[2] for s in last) - statistics.fmean(s[2] for s in first)
            return dt > 0 and math.hypot(dx, dy) / dt <= self.stationary_speed
        return True

    def _calculate_and_write(self, samples):
        try:
            result = self._calculate(samples)
            rounded_text = ("%%.%df" % self.output_decimals) % result["yaw_offset_rad"]
            result["written_yaw_offset"] = float(rounded_text)
            result["config_file"] = self.config_file

            if self.dry_run:
                changed = False
                old_value = read_yaml_scalar(self.config_file, "yaw_offset")
                rospy.logwarn(
                    "[yaw_cal] DRY RUN: would replace yaw_offset %s -> %s",
                    old_value,
                    rounded_text,
                )
            else:
                old_value, changed = replace_yaml_scalar_atomic(
                    self.config_file, "yaw_offset", rounded_text
                )
                rospy.logwarn(
                    "[yaw_cal] SUCCESS: yaw_offset %s -> %s in %s",
                    old_value,
                    rounded_text,
                    self.config_file,
                )
            result["previous_yaw_offset"] = float(old_value)
            result["file_changed"] = bool(changed)

            payload = json.dumps(result, sort_keys=True)
            self.result_publisher.publish(Float64(data=float(rounded_text)))
            self._publish_status("SUCCESS " + payload)
            rospy.loginfo("[yaw_cal] Result: %s", payload)
            rospy.logwarn(
                "[yaw_cal] Restart the two navigation launch files before testing; "
                "the running navsat_transform will not reload this file."
            )
            rospy.signal_shutdown("yaw offset calibration complete")
        except Exception as exc:
            self._fail(str(exc))

    def _calculate(self, samples):
        if len(samples) < self.min_samples:
            raise ValueError(
                "only %d GPS samples were collected; need at least %d"
                % (len(samples), self.min_samples)
            )
        endpoint = self.stationary_endpoint if self.profile == "GNSS_NORMAL" else None
        if endpoint is None:
            endpoint = samples[-1][:2]
        delta_x, delta_y = endpoint[0] - samples[0][0], endpoint[1] - samples[0][1]
        distance = math.hypot(delta_x, delta_y)
        if distance < self.min_distance:
            raise ValueError(
                "straight-line displacement %.2f m is below %.2f m"
                % (distance, self.min_distance)
            )

        fit = robust_line_fit(samples, self.outlier_threshold)
        inliers = fit["inliers"]
        if len(inliers) < self.min_samples:
            raise ValueError(
                "only %d inliers remain after GPS outlier rejection" % len(inliers)
            )
        if fit["rms_m"] > self.max_line_rms:
            raise ValueError(
                "path is not straight enough: RMS %.3f m > %.3f m"
                % (fit["rms_m"], self.max_line_rms)
            )
        if fit["max_m"] > self.max_line_error:
            raise ValueError(
                "path has a %.3f m lateral error > %.3f m"
                % (fit["max_m"], self.max_line_error)
            )

        endpoint_course = math.atan2(delta_y, delta_x)
        course_difference = abs(normalize_angle(fit["course"] - endpoint_course))
        if course_difference > self.max_course_difference:
            raise ValueError(
                "line-fit and endpoint courses differ by %.2f deg > %.2f deg"
                % (
                    math.degrees(course_difference),
                    math.degrees(self.max_course_difference),
                )
            )

        # Do not equate a noisy GPS result rounded to 0.001 rad with that
        # accuracy. Do not divide sigma by sqrt(N): consecutive GNSS errors
        # may be strongly correlated, especially while stationary.
        start_variance = max((item[4] for item in self.baseline), default=samples[0][4])
        end_variance = max((item[4] for item in self.recent), default=samples[-1][4])
        course_noise = math.atan2(math.sqrt(start_variance + end_variance), distance)
        if self.profile == "GNSS_NORMAL" and course_noise > self.max_course_noise:
            required = math.sqrt(start_variance + end_variance) / math.tan(self.max_course_noise)
            raise ValueError(
                "GNSS course noise proxy %.1f deg exceeds %.1f deg; use a baseline longer than %.1f m or better GNSS"
                % (math.degrees(course_noise), math.degrees(self.max_course_noise), required)
            )

        mean_imu_yaw = circular_mean(sample[3] for sample in inliers)
        imu_yaw_rms = circular_rms((sample[3] for sample in inliers), mean_imu_yaw)
        if imu_yaw_rms > self.max_imu_yaw_rms:
            raise ValueError(
                "IMU yaw varied by RMS %.2f deg; drive straighter (limit %.2f deg)"
                % (
                    math.degrees(imu_yaw_rms),
                    math.degrees(self.max_imu_yaw_rms),
                )
            )

        if self.imu_message_count < self.min_imu_messages:
            raise ValueError(
                "only %d IMU messages arrived during motion; need at least %d"
                % (self.imu_message_count, self.min_imu_messages)
            )
        unique_imu_values = len(self.imu_orientation_fingerprints)
        if unique_imu_values < self.min_unique_imu_values:
            raise ValueError(
                "IMU orientation appears frozen: %d messages but only %d distinct "
                "quaternions. "
                "Do not calibrate yaw_offset from this topic."
                % (self.imu_message_count, unique_imu_values)
            )

        # The fitted course is true local ENU. navsat_transform adds magnetic
        # declination + yaw_offset + UTM convergence to the IMU yaw. The same
        # convergence rotates true ENU course into UTM grid course, so it
        # cancels here and must not be subtracted a second time.
        total_imu_correction = normalize_angle(fit["course"] - mean_imu_yaw)
        yaw_offset = normalize_angle(
            total_imu_correction - self.magnetic_declination
        )

        return {
            "gps_topic": self.gps_topic,
            "imu_topic": self.imu_topic,
            "gps_heading_used": False,
            "gnss_profile": self.profile,
            "gnss_statuses": sorted(self.accepted_statuses),
            "gps_max_variance_m2": max(sample[4] for sample in samples),
            "course_noise_proxy_deg": math.degrees(course_noise),
            "odom_motion_topic": self.odom_topic,
            "sample_count": len(samples),
            "inlier_count": len(inliers),
            "distance_m": distance,
            "course_fit_deg_enu": math.degrees(fit["course"]),
            "course_endpoint_deg_enu": math.degrees(endpoint_course),
            "course_difference_deg": math.degrees(course_difference),
            "mean_imu_yaw_deg": math.degrees(mean_imu_yaw),
            "imu_yaw_rms_deg": math.degrees(imu_yaw_rms),
            "imu_messages": self.imu_message_count,
            "unique_imu_values": unique_imu_values,
            "line_rms_m": fit["rms_m"],
            "line_max_error_m": fit["max_m"],
            "magnetic_declination_rad": self.magnetic_declination,
            "total_imu_correction_rad": total_imu_correction,
            "yaw_offset_rad": yaw_offset,
            "yaw_offset_deg": math.degrees(yaw_offset),
        }

    def _timer_callback(self, _event):
        if self.done or self.max_wait <= 0.0:
            return
        if (rospy.Time.now() - self.start_time).to_sec() > self.max_wait:
            with self.lock:
                if self.done:
                    return
                self.done = True
            self._fail("timed out after %.0f seconds; YAML was not changed" % self.max_wait)

    def _publish_status(self, text):
        self.status_publisher.publish(String(data=text))

    def _fail(self, reason):
        self._publish_status("FAILED " + reason)
        rospy.logerr("[yaw_cal] FAILED: %s", reason)
        rospy.logerr("[yaw_cal] navsat_params.yaml was NOT changed")
        rospy.signal_shutdown("yaw offset calibration failed")


def main():
    rospy.init_node("cali_yaw_offset")
    try:
        YawOffsetCalibrator()
    except Exception as exc:
        rospy.logfatal("[yaw_cal] Cannot start: %s", exc)
        return
    rospy.spin()


if __name__ == "__main__":
    main()
