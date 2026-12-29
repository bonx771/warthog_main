#!/usr/bin/env python3
"""GPS collection regressions without a ROS master or a real route file."""
import importlib.util
import io
import math
from pathlib import Path
import threading
import unittest
from unittest.mock import Mock, patch

from geometry_msgs.msg import PointStamped, PoseStamped
from nav_msgs.msg import Odometry
import rospy
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Bool
import utm

SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "collect_gps_waypoints_3d.py"
SPEC = importlib.util.spec_from_file_location("collector_3d", str(SCRIPT))
collector = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(collector)
from final_arrival_fix_teb import FinalArrivalFixTeb


def fix(status=0, variance=4.0, stamp=100.0):
    msg = NavSatFix()
    msg.header.stamp = rospy.Time.from_sec(stamp)
    msg.status.status = status
    msg.latitude, msg.longitude = 21.0, 105.8
    msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
    msg.position_covariance[0] = msg.position_covariance[4] = variance
    return msg


class CollectorTests(unittest.TestCase):
    def setUp(self):
        self.now = 100.0
        self.patches = [patch.object(rospy.Time, "now", side_effect=lambda: rospy.Time.from_sec(self.now))]
        self.patches += [patch.object(rospy, method) for method in
                         ("loginfo", "logwarn", "logerr", "logwarn_throttle", "loginfo_throttle")]
        for item in self.patches:
            item.start()
            self.addCleanup(item.stop)
        self.c = collector.GpsWaypointCollector3D.__new__(collector.GpsWaypointCollector3D)
        self.c.__dict__.update(
            collection_lock=threading.RLock(), allow_normal=True, normal_sigma=5.0,
            normal_projection_limit=3.0, rtk_max_horizontal_stddev=0.2, rtk_fix_timeout=1.5,
            current_profile="", sample_profile="", last_fix_stamp=None, have_latest_fix=False,
            latest_fix_rejection_reason="no fix", latest_fix=None,
            latest_fix_received_at=rospy.Time(0), sampling_active=False,
            require_navigation_ready=True, navigation_ready=True,
            sampling_localization_invalidated=False, sample_duration=5.0, min_samples=5,
            samples=[], closed=False, waypoint_count=0, last_utm=None,
            min_waypoint_distance_m=1.0, projection_warn_distance_m=0.1,
            gps_topic="/test/gps", marker_frame="map", robot_frame="base_link",
            coord_file=io.StringIO(), publish_waypoint_marker=Mock())
        east, north, _, _ = utm.from_latlon(21.0, 105.8)
        self.east, self.north = east, north
        point = PointStamped()
        point.header.frame_id = "map"
        point.point.x = 2.0  # Normal GPS can disagree with the fused pose by 2m.
        self.c.transform_utm_point = Mock(return_value=point)
        self.c.tf_listener = Mock()
        self.c.tf_listener.lookupTransform.return_value = ([0, 0, 0], [0, 0, 0, 1])

    def sample_window(self, status=0, variance=4.0):
        self.c.gps_callback(fix(status, variance, self.now))
        self.c.start_sampling()
        for _ in range(5):
            self.now += 1.0
            self.c.gps_callback(fix(status, variance, self.now))
        self.c.timer_callback(None)

    def test_normal_sbas_and_float_are_accepted(self):
        for status in (0, 1, 2):
            self.assertEqual(collector.fix_quality(fix(status, 4.0)), ("GPS_NORMAL", ""))

    def test_precise_rtk_is_preferred(self):
        self.assertEqual(collector.fix_quality(fix(2, 0.01)), ("RTK_PRECISE", ""))
        self.assertEqual(collector.fix_quality(fix(0, 0.01)), ("GPS_NORMAL", ""))

    def test_optional_rtk_only_policy(self):
        self.assertTrue(collector.fix_quality(fix(), allow_normal=False)[1])
        self.assertEqual(collector.fix_quality(fix(2, 0.01), allow_normal=False)[0], "RTK_PRECISE")

    def test_no_fix_invalid_position_and_invalid_covariance_rejected(self):
        invalid = [fix(-1), fix(0, 25.1), fix(0, -1), fix(0, math.nan)]
        unknown = fix()
        unknown.position_covariance_type = 0
        invalid.append(unknown)
        bad_latitude = fix()
        bad_latitude.latitude = 91.0
        invalid.append(bad_latitude)
        for msg in invalid:
            with self.subTest(msg=msg):
                self.assertTrue(collector.fix_quality(msg)[1])

    def test_variance_four_normal_gps_saves_existing_route_format(self):
        self.sample_window()
        self.assertEqual(self.c.waypoint_count, 1)
        self.assertEqual(self.c.coord_file.getvalue(), "21.00000000 105.80000000\n")
        self.c.publish_waypoint_marker.assert_called_once()

    def test_precise_rtk_keeps_strict_projection_check(self):
        self.sample_window(2, 0.01)
        self.assertEqual(self.c.waypoint_count, 0)  # 2m error still fails RTK limit.
        self.assertEqual(collector.projection_limit("RTK_PRECISE", 0.1), 0.1)
        self.assertEqual(collector.projection_limit("GPS_NORMAL", 2.0), 4.0)

    def test_normal_projection_outlier_is_rejected(self):
        self.c.transform_utm_point.return_value.point.x = 5.0
        self.sample_window()
        self.assertEqual(self.c.coord_file.getvalue(), "")

    def test_quality_changes_restart_window_without_mixing(self):
        self.c.gps_callback(fix())
        self.c.start_sampling()
        self.now += 1.0
        self.c.gps_callback(fix(stamp=self.now))
        self.now += 1.0
        self.c.gps_callback(fix(2, 0.01, self.now))
        self.assertEqual(self.c.sample_profile, "RTK_PRECISE")
        self.assertEqual(len(self.c.samples), 1)
        self.assertEqual(self.c.sample_end.to_sec(), self.now + 5.0)
        self.now += 0.5
        self.c.gps_callback(fix(0, 4.0, self.now))
        self.assertEqual(self.c.sample_profile, "GPS_NORMAL")
        self.assertEqual(len(self.c.samples), 1)

    def test_stale_and_future_timestamps_rejected(self):
        for stamp in (98.0, 101.0):
            self.c.gps_callback(fix(stamp=stamp))
            self.c.start_sampling()
            self.assertFalse(self.c.sampling_active)

    def test_duplicate_fix_neither_adds_samples_nor_refreshes_freshness(self):
        self.c.gps_callback(fix())
        self.c.start_sampling()
        self.now += 1.0
        self.c.gps_callback(fix())
        self.assertEqual(self.c.samples, [])
        self.now += 0.6
        self.c.timer_callback(None)
        self.assertFalse(self.c.sampling_active)
        self.assertEqual(self.c.coord_file.getvalue(), "")

    def test_unstamped_receiver_uses_receipt_freshness(self):
        self.c.gps_callback(fix(stamp=0))
        self.assertTrue(self.c.latest_gps_fix_is_fresh()[0])
        self.now += 1.6
        self.assertFalse(self.c.latest_gps_fix_is_fresh()[0])

    def test_navigation_not_ready_prevents_collection(self):
        self.c.gps_callback(fix())
        self.c.navigation_ready = False
        self.c.start_sampling()
        self.assertFalse(self.c.sampling_active)

    def test_readiness_loss_during_window_prevents_save_even_after_recovery(self):
        self.c.gps_callback(fix())
        self.c.start_sampling()
        self.c.navigation_ready_callback(Bool(data=False))
        self.c.navigation_ready_callback(Bool(data=True))
        for _ in range(5):
            self.now += 1.0
            self.c.gps_callback(fix(stamp=self.now))
        self.c.timer_callback(None)
        self.assertEqual(self.c.coord_file.getvalue(), "")

    def test_tf_unavailable_prevents_save(self):
        self.c.transform_utm_point.return_value = None
        self.sample_window()
        self.assertEqual(self.c.coord_file.getvalue(), "")

    def test_three_meter_arrival_still_checks_distance(self):
        arrival = FinalArrivalFixTeb.__new__(FinalArrivalFixTeb)
        arrival.degraded_final_arrival_radius_m = 3.0
        odom, goal = Odometry(), PoseStamped()
        goal.pose.position.x = 10.0
        arrival._map_pose_and_goal = Mock(return_value=(odom, goal, "goal"))
        arrival._to_ll_fix = Mock(return_value="arrival fix")
        odom.pose.pose.position.x = 6.9
        self.assertFalse(arrival._degraded_arrival_fix()[1])
        arrival._to_ll_fix.assert_called_with(odom, None)
        odom.pose.pose.position.x = 7.0
        self.assertTrue(arrival._degraded_arrival_fix()[1])
        arrival._to_ll_fix.assert_called_with(odom, goal)

    def test_real_precise_rtk_arrival_passes_through_unchanged(self):
        arrival = FinalArrivalFixTeb.__new__(FinalArrivalFixTeb)
        arrival.lock = threading.RLock()
        arrival.outage_active = False
        arrival.precise_rtk_max_sigma_m = 0.2
        arrival.publisher = Mock()
        arrival._set_mode = Mock()
        arrival._publish_degraded_arrival = Mock()
        msg = fix(2, 0.01)
        arrival._raw_fix_callback(msg)
        arrival.publisher.publish.assert_called_once_with(msg)
        arrival._publish_degraded_arrival.assert_not_called()


if __name__ == "__main__":
    unittest.main()
