#!/usr/bin/env python3
"""TEB simulation result logger with zero-padded sequential run folders.

The shared experiment logger owns sampling, CSV columns and finish handling.
This subclass adds ``teb_01``, ``teb_02``, ... directory naming and translates
the reversed waypoint indices used by HOME back to the original route before
computing CTE.  Existing scenario loggers remain unchanged.
"""

import os
import re
import sys

import rospy
from std_msgs.msg import Bool


# Prefer the source module over a catkin-generated executable wrapper with the
# same filename.  The wrapper is executable but is not importable as a module.
SCRIPT_DIRECTORY = os.path.dirname(os.path.realpath(__file__))
if SCRIPT_DIRECTORY in sys.path:
    sys.path.remove(SCRIPT_DIRECTORY)
sys.path.insert(0, SCRIPT_DIRECTORY)

from experiment_trajectory_csv_logger import ExperimentTrajectoryCsvLogger


class TebExperimentTrajectoryCsvLogger(ExperimentTrajectoryCsvLogger):
    """Keep the common format, add ``teb_NN`` naming and HOME-aware CTE."""

    def __init__(self):
        self._home_return_active = False
        self._home_anchor_original = 0
        self._home_reverse_start_index = 0
        self._home_target_original = 0
        self.sequential_index_width = max(
            1,
            min(8, int(rospy.get_param("~sequential_index_width", 2))),
        )
        super().__init__()
        self.home_return_topic = str(
            rospy.get_param(
                "~home_return_topic",
                "/outdoor_waypoint_nav/final/home_stop_active",
            )
        ).strip()
        self.home_return_subscriber = rospy.Subscriber(
            self.home_return_topic,
            Bool,
            self._home_return_cb,
            queue_size=5,
        )

    def _begin_run(self, stamp):
        self._home_return_active = False
        self._home_anchor_original = 0
        self._home_reverse_start_index = 0
        self._home_target_original = 0
        return super()._begin_run(stamp)

    def _home_return_cb(self, msg):
        """Latch HOME mode before the reverse child publishes its index cursor."""
        if not msg.data:
            return
        with self._lock:
            if not self._run_active or self._finalized or not self._waypoints:
                return
            waypoint_count = len(self._waypoints)
            anchor = max(1, min(self._last_reached_index, waypoint_count))
            self._home_return_active = True
            self._home_anchor_original = anchor
            self._home_reverse_start_index = waypoint_count - anchor + 1
            self._home_target_original = anchor
            rospy.loginfo(
                "[experiment_csv] HOME return detected at original WP%d; "
                "reverse indices will be mapped back to the original route.",
                anchor,
            )

    def _reached_waypoint_cb(self, msg):
        """Convert reversed HOME progress back to original waypoint numbers."""
        with self._lock:
            if not self._home_return_active:
                return super()._reached_waypoint_cb(msg)
            if not self._run_active or self._finalized:
                return

            reverse_index = int(msg.data)
            waypoint_count = len(self._waypoints)
            if reverse_index < 0 or waypoint_count <= 0:
                return

            # gps_waypoint first publishes start_waypoint_index - 1 as a route
            # cursor.  It is not a newly reached original waypoint.  For
            # example, HOME from original WP3 in an 11-point route starts with
            # reverse cursor 8 and targets reverse WP9 == original WP3.
            cursor_before_start = self._home_reverse_start_index - 1
            if reverse_index <= cursor_before_start:
                self._last_reached_index = self._home_anchor_original
                self._home_target_original = self._home_anchor_original
                return

            if reverse_index > waypoint_count:
                return
            original_reached = waypoint_count - reverse_index + 1
            self._last_reached_index = original_reached
            self._home_target_original = max(0, original_reached - 1)

    def _target_waypoint_index(self):
        if self._home_return_active:
            return self._home_target_original
        return super()._target_waypoint_index()

    def _current_route_segment(self):
        if not self._home_return_active:
            return super()._current_route_segment()

        target_index = self._home_target_original
        start_index = target_index + 1
        if target_index < 1 or start_index > len(self._waypoints):
            return None

        start = self._waypoints[start_index - 1]
        end = self._waypoints[target_index - 1]
        use_utm = all(
            value is not None
            for value in (
                start["utm_east"],
                start["utm_north"],
                end["utm_east"],
                end["utm_north"],
            )
        )
        return {
            "start_wp": start_index,
            "end_wp": target_index,
            "start": (
                (start["utm_east"], start["utm_north"])
                if use_utm
                else (start["east"], start["north"])
            ),
            "end": (
                (end["utm_east"], end["utm_north"])
                if use_utm
                else (end["east"], end["north"])
            ),
            "metric_frame": "utm" if use_utm else "local_enu",
        }

    def _create_run_files(self):
        if self.run_naming_mode != "sequential":
            return super()._create_run_files()

        safe_scenario = re.sub(
            r"[^A-Za-z0-9_.-]+", "_", self.scenario_name
        ).strip("_")
        safe_scenario = safe_scenario or "teb"

        os.makedirs(self.output_root, exist_ok=True)
        pattern = re.compile(r"^{}_(\d+)$".format(re.escape(safe_scenario)))
        existing_indices = []
        for entry in os.listdir(self.output_root):
            match = pattern.match(entry)
            if match and os.path.isdir(os.path.join(self.output_root, entry)):
                existing_indices.append(int(match.group(1)))

        next_index = max(existing_indices, default=0) + 1
        while True:
            self._run_id = "{}_{:0{}d}".format(
                safe_scenario,
                next_index,
                self.sequential_index_width,
            )
            self._run_dir = os.path.join(self.output_root, self._run_id)
            try:
                os.makedirs(self._run_dir, exist_ok=False)
                break
            except FileExistsError:
                next_index += 1

        self._open_csv(
            "reference",
            "reference_gnss.csv",
            [
                "stamp_sec",
                "elapsed_sec",
                "latitude_deg",
                "longitude_deg",
                "altitude_m",
                "local_east_m",
                "local_north_m",
                "utm_easting_m",
                "utm_northing_m",
                "map_x_m",
                "map_y_m",
                "navsat_status",
                "valid_fix",
                "covariance_xx_m2",
                "covariance_yy_m2",
                "last_reached_wp",
                "active_target_wp",
                "segment_start_wp",
                "segment_end_wp",
                "segment_label",
                "rmse_used",
                "cross_track_error_m",
                "signed_cross_track_error_m",
                "along_track_m",
                "projection_unclamped",
                "metric_frame",
                "noise_active",
                "noise_east_m",
                "noise_north_m",
                "outage_active",
                "outage_distance_m",
            ],
        )
        self._open_csv(
            "controller",
            "controller_trajectory.csv",
            [
                "stamp_sec",
                "elapsed_sec",
                "map_x_m",
                "map_y_m",
                "yaw_rad",
                "linear_x_mps",
                "angular_z_rps",
                "last_reached_wp",
                "active_target_wp",
                "target_local_east_m",
                "target_local_north_m",
                "target_map_x_m",
                "target_map_y_m",
                "latest_cmd_linear_x_mps",
                "latest_cmd_angular_z_radps",
                "noise_active",
                "outage_active",
            ],
        )
        self._write_waypoints_csv()


if __name__ == "__main__":
    rospy.init_node("experiment_trajectory_csv_logger")
    TebExperimentTrajectoryCsvLogger()
    rospy.spin()
