#!/usr/bin/env python3
"""3D route collector: prefer precise RTK, accept ordinary valid GPS.

Reuse the existing buttons, file format, TF conversion and marker lifecycle.
The legacy RTK-only collector and its launch files remain unchanged.
"""
import math
import os
import statistics
import sys
import threading

import rospkg
import rospy
import tf
import utm
from sensor_msgs.msg import NavSatFix, NavSatStatus

sys.path.insert(0, os.path.join(rospkg.RosPack().get_path("outdoor_waypoint_nav"), "scripts"))
from filtered_collect_gps_waypoints import FilteredWaypointCollector, horizontal_stddev


def fix_quality(msg, precise_sigma=0.20, normal_sigma=5.0, allow_normal=True):
    """Return (profile, rejection reason); never upgrade the receiver status."""
    if msg.status.status not in (NavSatStatus.STATUS_FIX, NavSatStatus.STATUS_SBAS_FIX,
                                 NavSatStatus.STATUS_GBAS_FIX):
        return "", "GPS has no valid fix"
    if (not math.isfinite(msg.latitude) or not math.isfinite(msg.longitude)
            or not -90.0 <= msg.latitude <= 90.0 or not -180.0 <= msg.longitude <= 180.0):
        return "", "latitude/longitude is invalid"
    if msg.position_covariance_type == NavSatFix.COVARIANCE_TYPE_UNKNOWN:
        return "", "GPS horizontal covariance is unknown"
    if any(not math.isfinite(msg.position_covariance[i]) or msg.position_covariance[i] < 0.0
           for i in (0, 4)):
        return "", "GPS horizontal covariance is invalid"
    sigma = horizontal_stddev(msg)
    if msg.status.status == NavSatStatus.STATUS_GBAS_FIX and sigma <= precise_sigma:
        return "RTK_PRECISE", ""
    if not allow_normal:
        return "", "ordinary GPS is disabled; waiting for precise RTK"
    if sigma > normal_sigma:
        return "", "GPS horizontal sigma %.2f m exceeds %.2f m" % (sigma, normal_sigma)
    return "GPS_NORMAL", ""


def projection_limit(profile, sigma, precise_limit=0.10, normal_limit=3.0):
    return precise_limit if profile == "RTK_PRECISE" else max(normal_limit, 2.0 * sigma)


class GpsWaypointCollector3D(FilteredWaypointCollector):
    def __init__(self):
        # These global parameters can be read before the base initializes the
        # node. Initialize all callback state before its subscribers are made.
        prefix = "/outdoor_waypoint_nav/"
        self.allow_normal = bool(rospy.get_param(prefix + "waypoint_allow_non_rtk", True))
        self.normal_sigma = float(rospy.get_param(prefix + "waypoint_normal_max_horizontal_stddev", 5.0))
        self.normal_projection_limit = float(rospy.get_param(prefix + "waypoint_normal_projection_distance_m", 3.0))
        for value in (self.normal_sigma, self.normal_projection_limit):
            if not math.isfinite(value) or value <= 0:
                raise ValueError("3D GPS collection limits must be finite and positive")
        self.collection_lock = threading.RLock()
        self.current_profile = ""
        self.sample_profile = ""
        self.last_fix_stamp = None
        super().__init__()

    def print_startup_logs(self):
        rospy.loginfo("3D waypoint collector: %s -> %s", self.gps_topic, self.coordinates_path)
        rospy.loginfo("RTK preferred: GBAS, sigma <= %.2f m; normal GPS enabled=%s, sigma <= %.2f m.",
                      self.rtk_max_horizontal_stddev, self.allow_normal, self.normal_sigma)
        rospy.logwarn("Ordinary GPS waypoints accept meter-level error. Stop for %.1f s per point; need %d fresh samples.",
                      self.sample_duration, self.min_samples)
        rospy.loginfo("Projection limits: RTK %.2f m; normal GPS max(%.1f m, 2*sigma). Localization readiness is still required=%s.",
                      self.projection_warn_distance_m, self.normal_projection_limit, self.require_navigation_ready)
        rospy.loginfo("Press %s to save a point; %s to finish collection.", self.collect_button_sym, self.end_button_sym)

    def _stamp_rejection(self, msg, now):
        if msg.header.stamp == rospy.Time(0):
            return ""  # Some receivers omit stamps; receipt freshness still applies.
        age = (now - msg.header.stamp).to_sec()
        if age < -0.5:
            return "GPS timestamp is in the future"
        if self.rtk_fix_timeout > 0 and age > self.rtk_fix_timeout:
            return "GPS timestamp is stale (%.2f s)" % age
        return ""

    def _reset_window(self, profile, now):
        self.samples = []
        self.sample_profile = profile
        self.sample_start = now
        self.sample_end = now + rospy.Duration(self.sample_duration)

    def gps_callback(self, msg):
        with self.collection_lock:
            now = rospy.Time.now()
            profile, reason = fix_quality(msg, self.rtk_max_horizontal_stddev,
                                          self.normal_sigma, self.allow_normal)
            reason = reason or self._stamp_rejection(msg, now)
            if reason:
                self.have_latest_fix = False
                self.latest_fix_rejection_reason = reason
                rospy.logwarn_throttle(3.0, "3D waypoint GPS rejected: %s", reason)
                return
            if (msg.header.stamp != rospy.Time(0) and self.last_fix_stamp is not None
                    and msg.header.stamp <= self.last_fix_stamp):
                return  # Replayed messages must not refresh the timer/sample count.
            had_gap = (self.have_latest_fix and self.rtk_fix_timeout > 0
                       and (now - self.latest_fix_received_at).to_sec() > self.rtk_fix_timeout)
            if msg.header.stamp != rospy.Time(0):
                self.last_fix_stamp = msg.header.stamp
            self.latest_fix = msg
            self.have_latest_fix = True
            self.latest_fix_received_at = now
            self.latest_fix_rejection_reason = ""
            if self.sampling_active:
                if profile != self.sample_profile or had_gap:
                    self._reset_window(profile, now)
                    rospy.logwarn("GPS quality changed or sampling gap occurred; restarting %.1f s window in %s. Keep stopped.",
                                  self.sample_duration, profile)
                self.samples.append(msg)
            if profile != self.current_profile:
                rospy.logwarn("3D waypoint source: %s (status=%d, sigma=%.2f m).",
                              profile, msg.status.status, horizontal_stddev(msg))
            self.current_profile = profile

    def latest_gps_fix_is_fresh(self):
        if not self.have_latest_fix:
            return False, self.latest_fix_rejection_reason or "no usable GPS fix received"
        now = rospy.Time.now()
        age = (now - self.latest_fix_received_at).to_sec()
        if self.rtk_fix_timeout > 0 and age > self.rtk_fix_timeout:
            return False, "last GPS fix is stale (%.2f s)" % age
        reason = self._stamp_rejection(self.latest_fix, now)
        return not bool(reason), reason

    def navigation_ready_callback(self, msg):
        with self.collection_lock:
            super().navigation_ready_callback(msg)

    def start_sampling(self):
        with self.collection_lock:
            if self.closed or self.sampling_active:
                rospy.logwarn("Collection is closed or a waypoint is already being sampled.")
                return
            if self.require_navigation_ready and not self.navigation_ready:
                rospy.logerr("Cannot sample waypoint: wait for localization NAVIGATION READY.")
                return
            usable, reason = self.latest_gps_fix_is_fresh()
            if not usable:
                rospy.logerr("Cannot sample waypoint: no fresh valid GPS on %s (%s).", self.gps_topic, reason)
                return
            self._reset_window(self.current_profile, rospy.Time.now())
            self.sampling_localization_invalidated = False
            self.sampling_active = True
            rospy.logwarn("Sampling %s waypoint for %.1f s. Keep robot STOPPED until saved.",
                          self.sample_profile, self.sample_duration)

    def timer_callback(self, _event):
        with self.collection_lock:
            if not self.sampling_active:
                return
            usable, reason = self.latest_gps_fix_is_fresh()
            if not usable:
                self.sampling_active = False
                self.samples = []
                rospy.logerr("Waypoint canceled: %s. Wait for valid GPS, then collect again.", reason)
                return
            super().timer_callback(_event)

    def validate_projected_waypoint(self, easting, northing, waypoint_index):
        point = self.transform_utm_point(easting, northing, self.marker_frame)
        if point is None:
            return None
        try:
            self.tf_listener.waitForTransform(self.marker_frame, self.robot_frame,
                                             rospy.Time(0), rospy.Duration(1.0))
            position, _ = self.tf_listener.lookupTransform(self.marker_frame, self.robot_frame, rospy.Time(0))
        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException) as exc:
            rospy.logerr("Waypoint %d rejected: robot TF unavailable: %s", waypoint_index, exc)
            return None
        sigma = max(horizontal_stddev(sample) for sample in self.samples)
        limit = projection_limit(self.sample_profile, sigma, self.projection_warn_distance_m,
                                 self.normal_projection_limit)
        error = math.hypot(point.point.x - position[0], point.point.y - position[1])
        if not math.isfinite(error) or error > limit:
            rospy.logerr("Waypoint %d rejected: %s GPS/map error %.2f m > %.2f m.",
                         waypoint_index, self.sample_profile, error, limit)
            return None
        rospy.loginfo("Waypoint %d %s GPS/map error %.2f m <= %.2f m.",
                      waypoint_index, self.sample_profile, error, limit)
        return point

    def save_filtered_waypoint(self):
        with self.collection_lock:
            self.sampling_active = False
            if self.closed or self.sampling_localization_invalidated or (
                    self.require_navigation_ready and not self.navigation_ready):
                rospy.logerr("Waypoint not saved: localization lost readiness or collection closed. Collect again when ready.")
                return
            usable, reason = self.latest_gps_fix_is_fresh()
            if not usable or len(self.samples) < self.min_samples:
                rospy.logerr("Waypoint not saved: %s; %d/%d samples. Collect again with stable GPS.",
                             reason or "not enough GPS samples", len(self.samples), self.min_samples)
                return
            lat = statistics.median(sample.latitude for sample in self.samples)
            lon = statistics.median(sample.longitude for sample in self.samples)
            try:
                east, north, zone, letter = utm.from_latlon(lat, lon)
                distances = []
                for sample in self.samples:
                    x, y, sample_zone, sample_letter = utm.from_latlon(sample.latitude, sample.longitude)
                    if (sample_zone, sample_letter) != (zone, letter):
                        raise ValueError("samples cross a UTM zone boundary")
                    distances.append(math.hypot(x - east, y - north))
            except (ValueError, utm.OutOfRangeError) as exc:
                rospy.logerr("Waypoint not saved: GPS/UTM conversion failed: %s", exc)
                return
            if self.last_utm is not None and math.hypot(east - self.last_utm[0], north - self.last_utm[1]) < self.min_waypoint_distance_m:
                rospy.logwarn("Waypoint not saved: need at least %.1f m from previous waypoint.", self.min_waypoint_distance_m)
                return
            point = self.validate_projected_waypoint(east, north, self.waypoint_count + 1)
            if point is None:
                rospy.logwarn("Waypoint not saved. Wait for stable localization and collect again.")
                return
            try:
                self.coord_file.write("{:.8f} {:.8f}\n".format(lat, lon))
                self.coord_file.flush()
            except IOError as exc:
                rospy.logerr("Waypoint not saved: cannot write route: %s", exc)
                return
            self.waypoint_count += 1
            self.last_utm = (east, north)
            self.publish_waypoint_marker(point, self.waypoint_count)
            rms = math.sqrt(sum(d*d for d in distances) / len(distances))
            rospy.loginfo("Collected %s waypoint %d: lat=%.8f lon=%.8f samples=%d rms=%.2f m sigma=%.2f m.",
                          self.sample_profile, self.waypoint_count, lat, lon, len(self.samples), rms,
                          max(horizontal_stddev(sample) for sample in self.samples))
            rospy.logwarn("Waypoint saved. You may move now.")

    def finish_collection(self):
        with self.collection_lock:
            super().finish_collection()

    def close_file(self):
        with self.collection_lock:
            super().close_file()


if __name__ == "__main__":
    try:
        GpsWaypointCollector3D()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
