#!/usr/bin/env python3
"""Deterministic calibration callbacks and file-write checks, without a ROS master.

Run: source /opt/ros/noetic/setup.bash
     python3 -B src/outdoor_waypoint_nav/test/test_cali_yaw_offset.py
All writable configuration files used by these tests are temporary files.
"""
from contextlib import ExitStack
import importlib.util
import json
import math
from pathlib import Path
import random
import tempfile
import unittest
from unittest.mock import patch

import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus


SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "cali_yaw_offset.py"
SPEC = importlib.util.spec_from_file_location("yaw_calibration_under_test", SCRIPT)
calibration = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(calibration)


class Publisher:
    def __init__(self, *_args, **_kwargs):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


class YawCalibrationTest(unittest.TestCase):
    def setUp(self):
        self.stack = ExitStack()
        self.addCleanup(self.stack.close)
        self.directory = self.stack.enter_context(tempfile.TemporaryDirectory(prefix="yaw_cal_test_"))
        self.config = Path(self.directory) / "navsat.yaml"
        self.original = (
            "# Keep these comments and the other settings\n"
            "navsat_transform:\n"
            "  magnetic_declination_radians: 0.1\n"
            "  yaw_offset: 1.234 # original value\n"
            "  frequency: 50\n"
        )
        self.config.write_text(self.original)
        self.params = {"~config_file": str(self.config), "~dry_run": True}
        self.clock = 100.0
        self.stack.enter_context(patch.object(rospy.Time, "now", side_effect=lambda: rospy.Time.from_sec(self.clock)))
        self.stack.enter_context(patch.object(rospy, "get_param", side_effect=lambda key, default=None: self.params.get(key, default)))
        self.stack.enter_context(patch.object(rospy, "has_param", return_value=False))
        self.stack.enter_context(patch.object(rospy, "Publisher", Publisher))
        for name in ("Subscriber", "Timer", "loginfo", "logwarn", "logwarn_throttle", "logerr"):
            self.stack.enter_context(patch.object(rospy, name))
        self.shutdown = self.stack.enter_context(patch.object(rospy, "signal_shutdown"))
        self.cal = calibration.YawOffsetCalibrator()

    def feed(self, x=0.0, y=0.0, status=NavSatStatus.STATUS_FIX, variance=4.0,
             speed=0.0, wheel=True, yaw=None):
        self.clock += 0.2
        stamp = rospy.Time.from_sec(self.clock)
        imu = Imu()
        imu.header.stamp = stamp
        if yaw is None:
            yaw = 0.3 + 0.001 * math.sin(self.clock * 7)
        imu.orientation.z, imu.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.cal._imu_callback(imu)
        if wheel:
            odom = Odometry()
            odom.header.stamp = stamp
            odom.twist.twist.linear.x = speed
            self.cal._odom_callback(odom)
        fix = NavSatFix()
        fix.header.stamp = stamp
        fix.status.status = status
        fix.latitude = 21.0 + math.degrees(y / calibration.EARTH_RADIUS_M)
        fix.longitude = 105.0 + math.degrees(x / (calibration.EARTH_RADIUS_M * math.cos(math.radians(21.0))))
        fix.position_covariance = [variance, 0, 0, 0, variance, 0, 0, 0, variance]
        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self.cal._gps_callback(fix)
        return fix

    def arm(self, status=NavSatStatus.STATUS_FIX, variance=4.0, wheel=True):
        for _ in range(8):
            self.feed(status=status, variance=variance, wheel=wheel)
        self.assertTrue(self.cal.armed)

    def result(self):
        successes = [m.data for m in self.cal.status_publisher.messages if m.data.startswith("SUCCESS ")]
        self.assertEqual(1, len(successes), [m.data for m in self.cal.status_publisher.messages])
        return json.loads(successes[0][len("SUCCESS "):])

    def test_normal_variance_four_calibrates_after_long_run_and_stop(self):
        self.arm()
        self.assertEqual("GNSS_NORMAL", self.cal.profile)
        self.assertEqual(30.0, self.cal.min_distance)
        rng = random.Random(2026)
        for i in range(1, 81):
            self.feed(i * 0.5 + rng.gauss(0, 0.5), rng.gauss(0, 0.7), speed=0.5)
        self.assertFalse(self.cal.done)
        for _ in range(35):
            self.feed(40 + rng.gauss(0, 0.5), rng.gauss(0, 0.7), speed=0)
        result = self.result()
        self.assertEqual("GNSS_NORMAL", result["gnss_profile"])
        self.assertEqual([0], result["gnss_statuses"])
        self.assertAlmostEqual(-0.4, result["yaw_offset_rad"], delta=0.04)
        self.assertLess(result["course_noise_proxy_deg"], 10)
        self.assertFalse(result["gps_heading_used"])
        self.assertEqual(self.original, self.config.read_text())

    def test_precise_rtk_preserves_short_run(self):
        status = NavSatStatus.STATUS_GBAS_FIX
        self.arm(status=status, variance=0.0025)
        self.assertEqual("RTK_PRECISE", self.cal.profile)
        self.assertEqual(10, self.cal.min_distance)
        for i in range(1, 61):
            self.feed(i * 0.2, status=status, variance=0.0025, speed=0.5)
        for _ in range(15):
            self.feed(12, status=status, variance=0.0025)
        result = self.result()
        self.assertEqual("RTK_PRECISE", result["gnss_profile"])
        self.assertAlmostEqual(-0.4, result["yaw_offset_rad"], delta=0.005)

    def test_sbas_and_float_are_accepted_without_precise_rtk(self):
        for status, variance in [(NavSatStatus.STATUS_SBAS_FIX, 4.0),
                                 (NavSatStatus.STATUS_GBAS_FIX, 0.25),
                                 (NavSatStatus.STATUS_GBAS_FIX, 4.0)]:
            with self.subTest(status=status, variance=variance):
                self.cal = calibration.YawOffsetCalibrator()
                self.arm(status=status, variance=variance)
                self.assertEqual("GNSS_NORMAL", self.cal.profile)

    def test_rtk_promotion_restarts_mixed_run_only_after_three_fixes(self):
        self.arm()
        for i in range(1, 21):
            self.feed(i * 0.5, speed=0.5)
        self.assertTrue(self.cal.moving)
        previous_count = len(self.cal.samples)
        for _ in range(2):
            self.feed(10, status=2, variance=0.0025, speed=0.5)
            self.assertEqual("GNSS_NORMAL", self.cal.profile)
            self.assertEqual(previous_count, len(self.cal.samples))
        self.feed(10, status=2, variance=0.0025, speed=0.5)
        self.assertEqual("RTK_PRECISE", self.cal.profile)
        self.assertFalse(self.cal.armed)
        self.assertFalse(self.cal.moving)
        self.assertEqual([], self.cal.samples)
        self.assertEqual([], self.cal.result_publisher.messages)
        for _ in range(8):
            self.feed(10, status=2, variance=0.0025)
        self.assertTrue(self.cal.armed)
        self.assertEqual(10, self.cal.min_distance)

    def test_rtk_loss_falls_back_and_rearms_with_normal_limits(self):
        self.arm(status=2, variance=0.0025)
        for _ in range(3):
            self.feed(variance=4)
        self.assertEqual("GNSS_NORMAL", self.cal.profile)
        self.assertFalse(self.cal.armed)
        for _ in range(7):
            self.feed()
        self.assertTrue(self.cal.armed)
        self.assertEqual(30, self.cal.min_distance)

    def test_invalid_unknown_and_over_limit_fixes_cannot_arm(self):
        invalid = self.feed(status=-1)
        self.assertIsNone(self.cal.profile)
        invalid.status.status = 0
        for variance in (float("nan"), -1, 100):
            invalid.position_covariance[0] = variance
            self.cal._gps_callback(invalid)
            self.assertIsNone(self.cal.profile)
        invalid.position_covariance[0] = 4
        invalid.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
        self.cal._gps_callback(invalid)
        self.assertIsNone(self.cal.profile)
        self.assertFalse(self.cal.armed)

    def test_optional_rtk_only_mode_still_filters_normal(self):
        self.params["~allow_non_rtk"] = False
        self.cal = calibration.YawOffsetCalibrator()
        for _ in range(10):
            self.feed()
        self.assertIsNone(self.cal.profile)
        self.arm(status=2, variance=0.0025)
        self.assertEqual("RTK_PRECISE", self.cal.profile)

    def test_wheel_stop_blocks_false_gps_motion_and_moving_wheels_block_stop(self):
        self.arm()
        for x in (3, -3, 4, -4, 3):
            self.feed(x, speed=0)
        self.assertFalse(self.cal.moving)
        for i in range(1, 131):
            self.feed(i * 0.5, speed=0.5)
        self.assertTrue(self.cal.moving)
        self.assertFalse(self.cal.done)  # Past 50 m still waits for actual stop.

    def test_without_odometry_flat_slow_drive_is_not_a_stop(self):
        self.arm(wheel=False)
        for i in range(1, 101):
            self.feed(i * 0.4, wheel=False)
        self.assertFalse(self.cal.done)
        for _ in range(35):
            self.feed(40, wheel=False)
        self.assertEqual("GNSS_NORMAL", self.result()["gnss_profile"])

    def test_duplicate_and_stale_gps_do_not_advance_quality_or_baseline(self):
        self.arm()
        first_rtk = self.feed(0, status=2, variance=0.0025)
        for _ in range(5):
            self.cal._gps_callback(first_rtk)
        self.assertEqual("GNSS_NORMAL", self.cal.profile)
        self.assertEqual(1, self.cal.quality_candidate_count)
        self.clock += 2
        self.cal._gps_callback(first_rtk)
        self.assertEqual("GNSS_NORMAL", self.cal.profile)

    def test_gps_gap_restarts_measurement(self):
        self.arm()
        for i in range(1, 21):
            self.feed(i * 0.5, speed=0.5)
        self.clock += 3
        self.feed(12, speed=0.5)
        self.assertFalse(self.cal.armed)
        self.assertFalse(self.cal.moving)
        self.assertFalse(self.cal.samples)

    def test_frozen_imu_cannot_write_even_with_accepted_normal_gps(self):
        self.arm()
        for i in range(1, 81):
            self.feed(i * 0.5, speed=0.5, yaw=0.3)
        for _ in range(35):
            self.feed(40, yaw=0.3)
        self.assertEqual([], self.cal.result_publisher.messages)
        failure = [m.data for m in self.cal.status_publisher.messages if m.data.startswith("FAILED ")]
        self.assertEqual(1, len(failure))
        self.assertIn("frozen", failure[0])
        self.assertEqual(self.original, self.config.read_text())

    def test_valid_normal_run_changes_only_yaw_scalar_when_enabled(self):
        self.params["~dry_run"] = False
        self.cal = calibration.YawOffsetCalibrator()
        self.arm()
        for i in range(1, 81):
            self.feed(i * 0.5, speed=0.5)
        for _ in range(35):
            self.feed(40)
        self.result()
        self.assertEqual(self.original.replace("1.234", "-0.400"), self.config.read_text())

    def test_high_covariance_requires_longer_baseline(self):
        self.arm(variance=25)
        self.assertGreater(self.cal.min_distance, 40)
        self.assertLess(self.cal.min_distance, self.cal.max_distance)


if __name__ == "__main__":
    unittest.main(verbosity=2)
