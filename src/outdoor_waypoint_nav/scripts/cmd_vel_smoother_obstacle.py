#!/usr/bin/env python3
"""Acceleration limiter used only by outdoor_waypoint_obstacle.launch.

Normal velocity changes, including short zero commands from move_base, are
ramped.  A stale input or a false localization-ready signal still stops
immediately.  This prevents one-cycle planner zeros from repeatedly resetting
the heavy UGV to zero speed.
"""

import math
import threading
import time

import rospy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool


def step_towards(current, target, accel_limit, decel_limit, dt):
    """Move current toward a non-zero target with bounded acceleration."""
    if dt <= 0.0 or current == target:
        return current

    same_direction = current == 0.0 or current * target > 0.0
    speeding_up = same_direction and abs(target) > abs(current)
    limit = accel_limit if speeding_up else decel_limit
    max_step = max(0.0, limit) * dt
    delta = target - current
    if abs(delta) <= max_step:
        return target
    return current + max_step * (1.0 if delta > 0.0 else -1.0)


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(quaternion):
    return math.atan2(
        2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
        1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z),
    )


class ObstacleCmdVelSmoother:
    def __init__(self):
        self.input_topic = rospy.get_param(
            "~input_topic", "/cmd_vel_raw_obstacle"
        )
        self.pre_align_input_topic = rospy.get_param(
            "~pre_align_input_topic", "/cmd_vel_pre_align_obstacle"
        )
        self.output_topic = rospy.get_param("~output_topic", "/cmd_vel")
        self.frequency = float(rospy.get_param("~frequency", 30.0))
        self.linear_accel = float(rospy.get_param("~linear_accel", 0.35))
        self.linear_decel = float(rospy.get_param("~linear_decel", 0.65))
        self.angular_accel = float(rospy.get_param("~angular_accel", 0.55))
        self.angular_decel = float(rospy.get_param("~angular_decel", 0.90))
        self.max_linear = float(rospy.get_param("~max_linear", 0.70))
        self.configured_max_linear = self.max_linear
        self.last_speed_limit_refresh = float("-inf")
        self.speed_limit_refresh_interval = 1.0
        self.max_angular = float(rospy.get_param("~max_angular", 0.35))
        self.angular_startup_floor = float(
            rospy.get_param("~angular_startup_floor", 0.0)
        )
        self.enforce_in_place_angular_floor = bool(
            rospy.get_param("~enforce_in_place_angular_floor", False)
        )
        # TEB intentionally has no minimum forward velocity. On the real
        # skid-steer base a small, valid TEB command may remain below the
        # drivetrain's static-friction deadband. This optional assist raises
        # only a confirmed stalled forward start to the breakaway command; it
        # is not a permanent minimum-speed clamp.
        self.linear_startup_assist_enabled = bool(
            rospy.get_param("~linear_startup_assist_enabled", False)
        )
        self.linear_startup_floor = float(
            rospy.get_param("~linear_startup_floor", 0.0)
        )
        self.linear_startup_min_command = float(
            rospy.get_param("~linear_startup_min_command", 0.02)
        )
        self.linear_stuck_velocity_threshold = float(
            rospy.get_param("~linear_stuck_velocity_threshold", 0.03)
        )
        self.linear_stuck_timeout = float(
            rospy.get_param("~linear_stuck_timeout", 0.50)
        )
        self.linear_startup_release_velocity = float(
            rospy.get_param("~linear_startup_release_velocity", 0.08)
        )
        self.linear_startup_release_hold = float(
            rospy.get_param("~linear_startup_release_hold", 0.30)
        )
        self.linear_startup_odom_timeout = float(
            rospy.get_param("~linear_startup_odom_timeout", 0.50)
        )
        self.linear_startup_min_scan_clearance = float(
            rospy.get_param("~linear_startup_min_scan_clearance", 1.20)
        )
        self.in_place_linear_threshold = float(
            rospy.get_param("~in_place_linear_threshold", 0.02)
        )
        self.command_timeout = float(rospy.get_param("~command_timeout", 1.20))
        self.pre_align_command_timeout = float(
            rospy.get_param("~pre_align_command_timeout", 0.20)
        )
        self.deadband = float(rospy.get_param("~deadband", 0.005))
        self.smooth_zero_commands = bool(
            rospy.get_param("~smooth_zero_commands", True)
        )
        self.navigation_ready_topic = rospy.get_param(
            "~navigation_ready_topic",
            "/outdoor_waypoint_nav/navigation_ready_obstacle",
        )
        self.external_stop_topic = str(
            rospy.get_param("~external_stop_topic", "")
        ).strip()
        self.external_stop_goal_topic = str(
            rospy.get_param(
                "~external_stop_goal_topic", "/move_base/current_goal"
            )
        ).strip()
        self.require_navigation_ready = bool(
            rospy.get_param("~require_navigation_ready", True)
        )
        self.heading_control_enabled = bool(
            rospy.get_param("~heading_control_enabled", True)
        )
        self.odom_topic = rospy.get_param(
            "~odom_topic", "/outdoor_waypoint_nav/odometry/filtered"
        )
        self.global_plan_topic = rospy.get_param(
            "~global_plan_topic", "/move_base/TrajectoryPlannerROS/global_plan"
        )
        self.heading_lookahead = float(
            rospy.get_param("~heading_lookahead", 1.0)
        )
        self.heading_data_timeout = float(
            rospy.get_param("~heading_data_timeout", 0.75)
        )
        self.drive_enter_slow_angle = math.radians(
            float(rospy.get_param("~drive_enter_slow_angle_deg", 35.0))
        )
        self.slow_exit_drive_angle = math.radians(
            float(rospy.get_param("~slow_exit_drive_angle_deg", 25.0))
        )
        self.align_enter_angle = math.radians(
            float(rospy.get_param("~align_enter_angle_deg", 45.0))
        )
        self.align_exit_angle = math.radians(
            float(rospy.get_param("~align_exit_angle_deg", 35.0))
        )
        self.max_lateral_accel = float(
            rospy.get_param("~max_lateral_accel", 0.30)
        )
        self.transition_linear_threshold = float(
            rospy.get_param("~transition_linear_threshold", 0.05)
        )
        self.transition_angular_threshold = float(
            rospy.get_param("~transition_angular_threshold", 0.05)
        )
        self.align_min_angular = float(
            rospy.get_param("~align_min_angular", 0.25)
        )
        self.align_rotation_margin = math.radians(
            float(rospy.get_param("~align_rotation_margin_deg", 20.0))
        )
        self.align_yaw_progress_timeout = float(
            rospy.get_param("~align_yaw_progress_timeout", 1.5)
        )
        self.align_retry_pause = float(
            rospy.get_param("~align_retry_pause", 1.0)
        )
        self.scan_topic = rospy.get_param("~scan_topic", "/front/scan")
        self.align_min_scan_clearance = float(
            rospy.get_param("~align_min_scan_clearance", 1.15)
        )
        self.scan_timeout = float(rospy.get_param("~scan_timeout", 0.50))

        if self.frequency <= 0.0:
            raise ValueError("frequency must be positive")
        for name, value in (
            ("linear_accel", self.linear_accel),
            ("linear_decel", self.linear_decel),
            ("angular_accel", self.angular_accel),
            ("angular_decel", self.angular_decel),
            ("max_linear", self.max_linear),
            ("max_angular", self.max_angular),
            ("max_lateral_accel", self.max_lateral_accel),
            ("command_timeout", self.command_timeout),
            ("pre_align_command_timeout", self.pre_align_command_timeout),
            ("align_yaw_progress_timeout", self.align_yaw_progress_timeout),
            ("align_retry_pause", self.align_retry_pause),
            ("linear_stuck_timeout", self.linear_stuck_timeout),
            ("linear_startup_release_hold", self.linear_startup_release_hold),
            ("linear_startup_odom_timeout", self.linear_startup_odom_timeout),
        ):
            if value <= 0.0:
                raise ValueError("{} must be positive".format(name))
        self.angular_startup_floor = min(
            self.max_angular, max(0.0, self.angular_startup_floor)
        )
        self.configured_linear_startup_floor = max(
            0.0, self.linear_startup_floor
        )
        self.linear_startup_floor = min(
            self.max_linear, self.configured_linear_startup_floor
        )
        self.linear_startup_min_command = max(
            0.0, self.linear_startup_min_command
        )
        self.linear_stuck_velocity_threshold = max(
            0.0, self.linear_stuck_velocity_threshold
        )
        self.linear_startup_release_velocity = max(
            self.linear_stuck_velocity_threshold,
            self.linear_startup_release_velocity,
        )
        self.linear_startup_min_scan_clearance = max(
            0.0, self.linear_startup_min_scan_clearance
        )
        if (
            self.linear_startup_assist_enabled
            and self.linear_startup_floor <= self.linear_startup_min_command
        ):
            raise ValueError(
                "linear_startup_floor must be greater than "
                "linear_startup_min_command when startup assist is enabled"
            )
        self.align_min_angular = min(
            self.max_angular, max(0.0, self.align_min_angular)
        )
        self.in_place_linear_threshold = max(
            0.0, self.in_place_linear_threshold
        )
        self.heading_lookahead = max(0.10, self.heading_lookahead)
        self.heading_data_timeout = max(0.10, self.heading_data_timeout)
        if not (
            0.0 <= self.slow_exit_drive_angle <= self.drive_enter_slow_angle
            < self.align_enter_angle
        ):
            raise ValueError(
                "heading thresholds must satisfy 0 <= slow_exit <= "
                "drive_enter_slow < align_enter"
            )
        if not 0.0 <= self.align_exit_angle < self.align_enter_angle:
            raise ValueError("align_exit must be smaller than align_enter")

        self.lock = threading.Lock()
        self.motion_state = "DRIVE"
        self.in_place_turn_blocked = False
        self.alignment_rotation_limited = False
        self.alignment_rotation = 0.0
        self.alignment_rotation_limit = 0.0
        self.alignment_direction = 1.0
        self.alignment_last_yaw_progress_time = None
        self.alignment_retry_after = 0.0
        self.raw_linear = 0.0
        self.raw_angular = 0.0
        self.pre_align_angular = 0.0
        self.pre_align_last_command_time = None
        self.latest_odom = None
        self.latest_linear_velocity = None
        self.latest_plan = None
        self.latest_scan_clearance = None
        self.linear_startup_candidate_since = None
        self.linear_startup_active = False
        self.linear_startup_motion_since = None
        self.target_linear = 0.0
        self.target_angular = 0.0
        self.output_linear = 0.0
        self.output_angular = 0.0
        self.last_command_time = None
        self.last_update_time = time.monotonic()
        self.navigation_ready = not self.require_navigation_ready
        self.external_stop_active = False
        self.external_stop_goal_seen = False
        self.external_stop_release_requested = False

        self.publisher = rospy.Publisher(self.output_topic, Twist, queue_size=1)
        self.ready_subscriber = rospy.Subscriber(
            self.navigation_ready_topic,
            Bool,
            self.navigation_ready_callback,
            queue_size=1,
        )
        self.external_stop_subscriber = None
        self.external_stop_goal_subscriber = None
        if self.external_stop_topic:
            self.external_stop_subscriber = rospy.Subscriber(
                self.external_stop_topic,
                Bool,
                self.external_stop_callback,
                queue_size=1,
            )
            self.external_stop_goal_subscriber = rospy.Subscriber(
                self.external_stop_goal_topic,
                PoseStamped,
                self.external_stop_goal_callback,
                queue_size=10,
            )
        self.subscriber = rospy.Subscriber(
            self.input_topic, Twist, self.command_callback, queue_size=1
        )
        self.pre_align_subscriber = rospy.Subscriber(
            self.pre_align_input_topic,
            Twist,
            self.pre_align_command_callback,
            queue_size=1,
        )
        self.odom_subscriber = rospy.Subscriber(
            self.odom_topic, Odometry, self.odom_callback, queue_size=1
        )
        self.plan_subscriber = rospy.Subscriber(
            self.global_plan_topic, Path, self.plan_callback, queue_size=1
        )
        self.scan_subscriber = rospy.Subscriber(
            self.scan_topic, LaserScan, self.scan_callback, queue_size=1
        )
        self.timer = rospy.Timer(
            rospy.Duration(1.0 / self.frequency), self.update
        )
        rospy.on_shutdown(self.stop_now)

        rospy.loginfo(
            "[cmd_vel_smoother_obstacle] planner=%s, pre-align=%s -> %s "
            "at %.1f Hz | "
            "linear accel/decel=%.2f/%.2f m/s^2 | "
            "angular accel/decel=%.2f/%.2f rad/s^2 | "
            "turn startup floor=%.2f rad/s | continuous turn floor=%s | "
            "linear startup assist=%s (floor=%.2f m/s, wait=%.2fs) | "
            "planner-zero=%s | heading states=%s (slow>%.1fdeg, "
            "drive<%.1fdeg, align>%.1fdeg, exit<%.1fdeg) | "
            "lateral acceleration<=%.2fm/s^2",
            self.input_topic,
            self.pre_align_input_topic,
            self.output_topic,
            self.frequency,
            self.linear_accel,
            self.linear_decel,
            self.angular_accel,
            self.angular_decel,
            self.angular_startup_floor,
            "enabled" if self.enforce_in_place_angular_floor else "disabled",
            "enabled" if self.linear_startup_assist_enabled else "disabled",
            self.linear_startup_floor,
            self.linear_stuck_timeout,
            "ramped" if self.smooth_zero_commands else "immediate",
            "enabled" if self.heading_control_enabled else "disabled",
            math.degrees(self.drive_enter_slow_angle),
            math.degrees(self.slow_exit_drive_angle),
            math.degrees(self.align_enter_angle),
            math.degrees(self.align_exit_angle),
            self.max_lateral_accel,
        )
        if self.require_navigation_ready:
            rospy.logwarn(
                "[cmd_vel_smoother_obstacle] Velocity LOCKED until %s is true.",
                self.navigation_ready_topic,
            )
        if self.external_stop_topic:
            rospy.loginfo(
                "[cmd_vel_smoother_obstacle] External immediate-stop gate: %s; "
                "release requires a new goal on %s.",
                self.external_stop_topic,
                self.external_stop_goal_topic,
            )

    @staticmethod
    def clamp(value, limit):
        return max(-limit, min(limit, value))

    @staticmethod
    def normalized_frame(frame_id):
        return frame_id.lstrip("/")

    def refresh_linear_speed_limit(self, now):
        """Mirror TEB's sole forward-speed limit into the output safety cap."""
        if (
            now - self.last_speed_limit_refresh
            < self.speed_limit_refresh_interval
        ):
            return
        self.last_speed_limit_refresh = now

        limit = self.configured_max_linear
        planner = str(
            rospy.get_param("/move_base/base_local_planner", "")
        )
        if planner == "teb_local_planner/TebLocalPlannerROS":
            candidate = float(
                rospy.get_param(
                    "/move_base/TebLocalPlannerROS/max_vel_x", limit
                )
            )
            if math.isfinite(candidate) and candidate > 0.0:
                limit = candidate
            else:
                rospy.logerr_throttle(
                    2.0,
                    "[cmd_vel_smoother_obstacle] Invalid TEB max_vel_x; "
                    "keeping the configured %.3f m/s safety cap.",
                    limit,
                )

        with self.lock:
            if abs(limit - self.max_linear) > 1e-9:
                self.max_linear = limit
                self.linear_startup_floor = min(
                    limit, self.configured_linear_startup_floor
                )
                self.raw_linear = self.clamp(self.raw_linear, limit)
                self.target_linear = self.clamp(self.target_linear, limit)
                self.output_linear = self.clamp(self.output_linear, limit)
                rospy.loginfo(
                    "[cmd_vel_smoother_obstacle] Forward speed cap synced "
                    "to %.3f m/s from %s.",
                    limit,
                    (
                        "/move_base/TebLocalPlannerROS/max_vel_x"
                        if planner
                        == "teb_local_planner/TebLocalPlannerROS"
                        else "~max_linear"
                    ),
                )

    def odom_callback(self, msg):
        with self.lock:
            yaw = yaw_from_quaternion(msg.pose.pose.orientation)
            received_at = time.monotonic()
            if (
                self.latest_odom is not None
                and self.motion_state in ("ALIGN", "ALIGN_BRAKE")
                and received_at - self.latest_odom[4]
                <= self.heading_data_timeout
            ):
                yaw_delta = abs(normalize_angle(yaw - self.latest_odom[2]))
                self.alignment_rotation += yaw_delta
                if yaw_delta >= math.radians(0.2):
                    self.alignment_last_yaw_progress_time = received_at
            self.latest_odom = (
                float(msg.pose.pose.position.x),
                float(msg.pose.pose.position.y),
                yaw,
                self.normalized_frame(msg.header.frame_id),
                received_at,
            )
            self.latest_linear_velocity = (
                float(msg.twist.twist.linear.x),
                received_at,
            )

    def plan_callback(self, msg):
        if not msg.poses:
            return
        points = [
            (float(pose.pose.position.x), float(pose.pose.position.y))
            for pose in msg.poses
        ]
        with self.lock:
            self.latest_plan = (
                points,
                self.normalized_frame(msg.header.frame_id),
                time.monotonic(),
            )

    def scan_callback(self, msg):
        usable_ranges = [
            float(value)
            for value in msg.ranges
            if math.isfinite(value)
            and value >= msg.range_min
            and value <= msg.range_max
        ]
        clearance = min(usable_ranges) if usable_ranges else float("inf")
        with self.lock:
            self.latest_scan_clearance = (clearance, time.monotonic())

    def scan_clearance_available_locked(self, now, minimum_clearance):
        if minimum_clearance <= 0.0:
            return True
        if self.latest_scan_clearance is None:
            return False
        clearance, received_at = self.latest_scan_clearance
        return (
            now - received_at <= self.scan_timeout
            and clearance >= minimum_clearance
        )

    def align_clearance_available_locked(self, now):
        return self.scan_clearance_available_locked(
            now, self.align_min_scan_clearance
        )

    def reset_linear_startup_assist_locked(self):
        self.linear_startup_candidate_since = None
        self.linear_startup_active = False
        self.linear_startup_motion_since = None

    def linear_startup_target_locked(self, now, requested_linear):
        """Apply a temporary forward breakaway command after confirmed stall.

        The floor is limited to DRIVE, a fresh stationary odom sample and a
        clear forward LaserScan. It is released after odometry confirms
        sustained motion, preserving normal TEB slowing near goals/obstacles.
        """
        eligible = (
            self.linear_startup_assist_enabled
            and self.motion_state == "DRIVE"
            and requested_linear > self.linear_startup_min_command
            and requested_linear < self.linear_startup_floor
            and self.latest_linear_velocity is not None
            and self.scan_clearance_available_locked(
                now, self.linear_startup_min_scan_clearance
            )
        )
        if not eligible:
            self.reset_linear_startup_assist_locked()
            return requested_linear

        measured_velocity, odom_time = self.latest_linear_velocity
        if now - odom_time > self.linear_startup_odom_timeout:
            self.reset_linear_startup_assist_locked()
            return requested_linear

        if measured_velocity >= self.linear_startup_release_velocity:
            self.linear_startup_candidate_since = None
            if not self.linear_startup_active:
                return requested_linear
            if self.linear_startup_motion_since is None:
                self.linear_startup_motion_since = now
            elif (
                now - self.linear_startup_motion_since
                >= self.linear_startup_release_hold
            ):
                self.reset_linear_startup_assist_locked()
                rospy.loginfo(
                    "[cmd_vel_smoother_obstacle] Linear startup assist "
                    "released after odometry confirmed forward motion."
                )
                return requested_linear
            return self.linear_startup_floor

        self.linear_startup_motion_since = None
        if measured_velocity > self.linear_stuck_velocity_threshold:
            self.linear_startup_candidate_since = None
            return (
                self.linear_startup_floor
                if self.linear_startup_active
                else requested_linear
            )

        if self.linear_startup_active:
            return self.linear_startup_floor
        if self.linear_startup_candidate_since is None:
            self.linear_startup_candidate_since = now
        elif now - self.linear_startup_candidate_since >= self.linear_stuck_timeout:
            self.linear_startup_active = True
            self.linear_startup_motion_since = None
            rospy.logwarn(
                "[cmd_vel_smoother_obstacle] Odom reports a stalled forward "
                "start; temporarily raising %.3f m/s to the %.3f m/s "
                "breakaway floor.",
                requested_linear,
                self.linear_startup_floor,
            )
            return self.linear_startup_floor
        return requested_linear

    def heading_error_locked(self, now):
        if not self.heading_control_enabled:
            return None
        if self.latest_odom is None or self.latest_plan is None:
            return None

        robot_x, robot_y, robot_yaw, odom_frame, odom_time = self.latest_odom
        points, plan_frame, plan_time = self.latest_plan
        if (
            now - odom_time > self.heading_data_timeout
            or now - plan_time > self.heading_data_timeout
            or odom_frame != plan_frame
        ):
            return None

        nearest_index = min(
            range(len(points)),
            key=lambda index: (
                (points[index][0] - robot_x) ** 2
                + (points[index][1] - robot_y) ** 2
            ),
        )
        target_index = nearest_index
        accumulated = 0.0
        for index in range(nearest_index + 1, len(points)):
            accumulated += math.hypot(
                points[index][0] - points[index - 1][0],
                points[index][1] - points[index - 1][1],
            )
            target_index = index
            if accumulated >= self.heading_lookahead:
                break

        target_x, target_y = points[target_index]
        dx = target_x - robot_x
        dy = target_y - robot_y
        if math.hypot(dx, dy) < 0.05:
            return None
        return normalize_angle(math.atan2(dy, dx) - robot_yaw)

    def set_motion_state_locked(self, new_state, heading_error=None):
        if new_state == self.motion_state:
            return
        old_state = self.motion_state
        self.motion_state = new_state
        if (
            new_state in ("ALIGN", "ALIGN_BRAKE")
            and old_state not in ("ALIGN", "ALIGN_BRAKE")
        ):
            self.alignment_rotation = 0.0
            self.alignment_last_yaw_progress_time = time.monotonic()
            self.alignment_direction = (
                1.0 if heading_error is None or heading_error >= 0.0 else -1.0
            )
            self.alignment_retry_after = 0.0
            self.alignment_rotation_limit = max(
                math.radians(15.0),
                max(0.0, abs(heading_error or 0.0) - self.align_exit_angle)
                + self.align_rotation_margin,
            )
        if heading_error is None:
            rospy.loginfo(
                "[cmd_vel_smoother_obstacle] motion state %s -> %s",
                old_state,
                new_state,
            )
        else:
            rospy.loginfo(
                "[cmd_vel_smoother_obstacle] motion state %s -> %s "
                "(heading error %.1f deg)",
                old_state,
                new_state,
                math.degrees(heading_error),
            )

    def alignment_stop_angle_locked(self):
        braking_angle = (
            self.output_angular * self.output_angular
            / (2.0 * self.angular_decel)
        )
        return self.align_exit_angle + braking_angle + math.radians(2.0)

    def apply_motion_state_targets_locked(self, heading_error):
        if self.motion_state in ("DRIVE", "SLOW_CURVE"):
            linear = self.raw_linear
            angular = self.raw_angular
            if abs(linear) <= self.in_place_linear_threshold:
                self.target_linear = 0.0
                self.target_angular = 0.0
                return
            curvature = abs(angular / linear)
            if heading_error is not None:
                path_curvature = abs(
                    2.0 * math.sin(heading_error) / self.heading_lookahead
                )
                curvature = max(curvature, path_curvature)
            if curvature > 1e-6:
                speed_limit = math.sqrt(
                    self.max_lateral_accel / curvature
                )
                scale = min(1.0, speed_limit / abs(linear))
                linear *= scale
                angular *= scale
            self.target_linear = linear
            self.target_angular = angular
        elif self.motion_state == "ALIGN":
            self.target_linear = 0.0
            if heading_error is None:
                self.target_angular = 0.0
                return
            remaining_angle = max(
                0.0, abs(heading_error) - self.align_exit_angle
            )
            requested_speed = min(
                self.max_angular,
                max(abs(self.raw_angular), self.align_min_angular),
            )
            proportional_speed = 1.5 * remaining_angle
            braking_speed = math.sqrt(
                2.0 * self.angular_decel * remaining_angle
            )
            magnitude = min(
                requested_speed,
                max(
                    self.align_min_angular,
                    min(proportional_speed, braking_speed),
                ),
            )
            self.target_angular = self.alignment_direction * magnitude
        else:  # ALIGN_BRAKE or ALIGN_RELEASE
            self.target_linear = 0.0
            self.target_angular = 0.0

    def select_motion_state_locked(self, now, explicit_in_place_turn):
        heading_error = self.heading_error_locked(now)
        abs_error = abs(heading_error) if heading_error is not None else None

        if abs(self.raw_linear) > self.in_place_linear_threshold:
            self.in_place_turn_blocked = False
            self.alignment_rotation_limited = False

        if self.motion_state == "ALIGN_RELEASE":
            if explicit_in_place_turn:
                if (
                    not self.alignment_rotation_limited
                    and heading_error is not None
                    and abs_error >= self.align_enter_angle
                    and self.align_clearance_available_locked(now)
                ):
                    self.in_place_turn_blocked = False
                else:
                    self.in_place_turn_blocked = True
            self.apply_motion_state_targets_locked(heading_error)
            return heading_error

        if explicit_in_place_turn:
            if heading_error is None:
                self.in_place_turn_blocked = True
                if self.motion_state in ("ALIGN", "ALIGN_BRAKE"):
                    self.set_motion_state_locked("ALIGN_RELEASE")
                rospy.logwarn_throttle(
                    1.0,
                    "[cmd_vel_smoother_obstacle] In-place turn blocked: "
                    "path/odometry heading is unavailable or stale.",
                )
                self.apply_motion_state_targets_locked(heading_error)
                return heading_error

            if self.alignment_rotation_limited:
                if now >= self.alignment_retry_after:
                    self.alignment_rotation_limited = False
                    self.alignment_rotation = 0.0
                    self.in_place_turn_blocked = (
                        abs_error < self.align_enter_angle
                    )
                    rospy.loginfo(
                        "[cmd_vel_smoother_obstacle] Alignment pause ended; "
                        "re-evaluating current heading and clearance."
                    )
                else:
                    self.in_place_turn_blocked = True
                    if self.motion_state in ("ALIGN", "ALIGN_BRAKE"):
                        self.set_motion_state_locked(
                            "ALIGN_RELEASE", heading_error
                        )
                    self.apply_motion_state_targets_locked(heading_error)
                    return heading_error

            if self.in_place_turn_blocked:
                if (
                    abs_error >= self.align_enter_angle
                    and self.align_clearance_available_locked(now)
                ):
                    self.in_place_turn_blocked = False
                else:
                    self.apply_motion_state_targets_locked(heading_error)
                    return heading_error

            is_aligning = self.motion_state in ("ALIGN", "ALIGN_BRAKE")
            if is_aligning and not self.align_clearance_available_locked(now):
                self.in_place_turn_blocked = True
                self.set_motion_state_locked("ALIGN_RELEASE", heading_error)
                rospy.logwarn_throttle(
                    1.0,
                    "[cmd_vel_smoother_obstacle] ALIGN released because "
                    "rotation clearance is unavailable.",
                )
            elif is_aligning and abs_error <= self.alignment_stop_angle_locked():
                self.in_place_turn_blocked = True
                self.set_motion_state_locked("ALIGN_RELEASE", heading_error)
            elif is_aligning or abs_error >= self.align_enter_angle:
                if self.align_clearance_available_locked(now):
                    self.in_place_turn_blocked = False
                    new_state = (
                        "ALIGN_BRAKE"
                        if abs(self.output_linear)
                        > self.transition_linear_threshold
                        else "ALIGN"
                    )
                    self.set_motion_state_locked(new_state, heading_error)
                else:
                    self.in_place_turn_blocked = True
                    rospy.logwarn_throttle(
                        1.0,
                        "[cmd_vel_smoother_obstacle] In-place turn blocked: "
                        "rotation clearance is unavailable.",
                    )
            else:
                self.in_place_turn_blocked = True
                rospy.logwarn_throttle(
                    2.0,
                    "[cmd_vel_smoother_obstacle] In-place turn blocked "
                    "because heading error is below the alignment threshold.",
                )
            self.apply_motion_state_targets_locked(heading_error)
            return heading_error

        if heading_error is None:
            if self.motion_state in ("ALIGN", "ALIGN_BRAKE"):
                self.in_place_turn_blocked = True
                self.set_motion_state_locked("ALIGN_RELEASE")
            else:
                self.set_motion_state_locked("DRIVE")
            self.apply_motion_state_targets_locked(heading_error)
            return heading_error

        if self.motion_state in ("ALIGN", "ALIGN_BRAKE"):
            if not self.align_clearance_available_locked(now):
                self.set_motion_state_locked("ALIGN_RELEASE", heading_error)
                rospy.logwarn_throttle(
                    1.0,
                    "[cmd_vel_smoother_obstacle] ALIGN released because "
                    "the in-place rotation clearance is unavailable.",
                )
            elif abs_error <= self.alignment_stop_angle_locked():
                self.in_place_turn_blocked = (
                    abs(self.raw_linear) <= self.in_place_linear_threshold
                )
                self.set_motion_state_locked("ALIGN_RELEASE", heading_error)
        elif abs_error >= self.align_enter_angle:
            if self.align_clearance_available_locked(now):
                self.in_place_turn_blocked = False
                new_state = (
                    "ALIGN_BRAKE"
                    if abs(self.output_linear)
                    > self.transition_linear_threshold
                    else "ALIGN"
                )
                self.set_motion_state_locked(new_state, heading_error)
            else:
                self.set_motion_state_locked("SLOW_CURVE", heading_error)
                rospy.logwarn_throttle(
                    1.0,
                    "[cmd_vel_smoother_obstacle] ALIGN skipped because "
                    "the in-place rotation clearance is unavailable; "
                    "using SLOW_CURVE.",
                )
        elif self.motion_state == "SLOW_CURVE":
            if abs_error <= self.slow_exit_drive_angle:
                self.set_motion_state_locked("DRIVE", heading_error)
        elif abs_error >= self.drive_enter_slow_angle:
            self.set_motion_state_locked("SLOW_CURVE", heading_error)
        else:
            self.set_motion_state_locked("DRIVE", heading_error)

        self.apply_motion_state_targets_locked(heading_error)
        return heading_error

    def navigation_ready_callback(self, msg):
        ready = bool(msg.data) or not self.require_navigation_ready
        with self.lock:
            changed = ready != self.navigation_ready
            self.navigation_ready = ready
            if not ready:
                self.motion_state = "DRIVE"
                self.in_place_turn_blocked = False
                self.alignment_rotation_limited = False
                self.alignment_rotation = 0.0
                self.alignment_rotation_limit = 0.0
                self.alignment_last_yaw_progress_time = None
                self.alignment_retry_after = 0.0
                self.raw_linear = 0.0
                self.raw_angular = 0.0
                self.pre_align_angular = 0.0
                self.pre_align_last_command_time = None
                self.target_linear = 0.0
                self.target_angular = 0.0
                self.output_linear = 0.0
                self.output_angular = 0.0
                self.last_command_time = None
                self.reset_linear_startup_assist_locked()

        if not ready:
            # The callback path provides an immediate stop; the timer continues
            # sending zero while localization remains unavailable.
            self.publisher.publish(Twist())
            if changed:
                rospy.logerr(
                    "[cmd_vel_smoother_obstacle] Velocity LOCKED by localization guard."
                )
        elif changed:
            rospy.loginfo(
                "[cmd_vel_smoother_obstacle] Localization ready; velocity ENABLED."
            )

    def external_stop_callback(self, msg):
        """Force zero until both release is requested and a new goal exists."""
        requested_active = bool(msg.data)
        release_now = False
        waiting_for_goal = False
        with self.lock:
            was_active = self.external_stop_active
            if requested_active:
                self.external_stop_active = True
                self.external_stop_goal_seen = False
                self.external_stop_release_requested = False
                self.motion_state = "DRIVE"
                self.in_place_turn_blocked = False
                self.alignment_rotation_limited = False
                self.alignment_rotation = 0.0
                self.alignment_rotation_limit = 0.0
                self.alignment_last_yaw_progress_time = None
                self.alignment_retry_after = 0.0
                self.raw_linear = 0.0
                self.raw_angular = 0.0
                self.pre_align_angular = 0.0
                self.pre_align_last_command_time = None
                self.target_linear = 0.0
                self.target_angular = 0.0
                self.output_linear = 0.0
                self.output_angular = 0.0
                self.last_command_time = None
                self.latest_plan = None
                self.reset_linear_startup_assist_locked()
            elif self.external_stop_active:
                self.external_stop_release_requested = True
                if self.external_stop_goal_seen:
                    self.external_stop_active = False
                    self.external_stop_release_requested = False
                    release_now = True
                else:
                    waiting_for_goal = True

        if requested_active:
            # Do not ramp this stop: publish zero from the callback immediately;
            # update() keeps publishing zero until the HOME goal is confirmed.
            self.publisher.publish(Twist())
            if not was_active:
                rospy.logwarn(
                    "[cmd_vel_smoother_obstacle] External stop ACTIVE; output forced to zero."
                )
        elif release_now:
            rospy.loginfo(
                "[cmd_vel_smoother_obstacle] HOME goal confirmed; external "
                "stop released, waiting for a fresh planner command."
            )
        elif waiting_for_goal:
            rospy.logwarn(
                "[cmd_vel_smoother_obstacle] Stop release requested before "
                "the HOME goal arrived; output remains zero."
            )

    def external_stop_goal_callback(self, _msg):
        """Record the first move_base goal received after HOME locked motion."""
        release_now = False
        with self.lock:
            if not self.external_stop_active:
                return
            self.external_stop_goal_seen = True
            if self.external_stop_release_requested:
                self.external_stop_active = False
                self.external_stop_release_requested = False
                release_now = True

        if release_now:
            rospy.loginfo(
                "[cmd_vel_smoother_obstacle] New HOME goal arrived; external "
                "stop released, waiting for a fresh planner command."
            )

    def command_callback(self, msg):
        now = time.monotonic()
        linear = self.clamp(float(msg.linear.x), self.max_linear)
        angular = self.clamp(float(msg.angular.z), self.max_angular)
        in_place_turn = (
            abs(linear) <= self.in_place_linear_threshold
            and abs(angular) > self.deadband
        )
        if (
            self.enforce_in_place_angular_floor
            and in_place_turn
            and abs(angular) < self.angular_startup_floor
        ):
            angular = (
                self.angular_startup_floor if angular > 0.0
                else -self.angular_startup_floor
            )
        is_zero = abs(linear) <= self.deadband and abs(angular) <= self.deadband

        with self.lock:
            if not self.navigation_ready or self.external_stop_active:
                self.last_command_time = None
                return
            self.last_command_time = now
            self.raw_linear = linear
            self.raw_angular = angular
            if is_zero:
                self.target_linear = 0.0
                self.target_angular = 0.0
                if self.motion_state in ("ALIGN", "ALIGN_BRAKE"):
                    self.set_motion_state_locked("ALIGN_RELEASE")
                if not self.smooth_zero_commands:
                    self.output_linear = 0.0
                    self.output_angular = 0.0
            else:
                self.select_motion_state_locked(now, in_place_turn)

        if is_zero and not self.smooth_zero_commands:
            self.publisher.publish(Twist())

    def pre_align_command_callback(self, msg):
        """Accept source-identified coarse turns without requiring a plan.

        gps_waypoint performs pre-alignment before sending the next move_base
        goal, so no fresh global plan can exist yet. This dedicated input keeps
        that command distinguishable from planner turns while the common
        localization lock, LiDAR clearance check and acceleration limiter stay
        in force.
        """
        now = time.monotonic()
        linear = float(msg.linear.x)
        angular = self.clamp(float(msg.angular.z), self.max_angular)
        is_zero = abs(linear) <= self.deadband and abs(angular) <= self.deadband

        if abs(linear) > self.in_place_linear_threshold:
            rospy.logwarn_throttle(
                1.0,
                "[cmd_vel_smoother_obstacle] Ignoring linear velocity on the "
                "pre-align input; this channel only permits in-place turns.",
            )
            angular = 0.0
            is_zero = True

        with self.lock:
            if not self.navigation_ready or self.external_stop_active:
                self.pre_align_last_command_time = None
                self.pre_align_angular = 0.0
                return
            self.pre_align_last_command_time = now
            self.pre_align_angular = 0.0 if is_zero else angular

        if is_zero and not self.smooth_zero_commands:
            self.publisher.publish(Twist())

    def update(self, _event):
        now = time.monotonic()
        self.refresh_linear_speed_limit(now)
        with self.lock:
            dt = min(max(now - self.last_update_time, 0.0), 0.20)
            self.last_update_time = now

            if self.external_stop_active:
                # This branch intentionally bypasses both acceleration ramps
                # and every planner/pre-align input while HOME is preparing.
                self.raw_linear = 0.0
                self.raw_angular = 0.0
                self.pre_align_angular = 0.0
                self.pre_align_last_command_time = None
                self.target_linear = 0.0
                self.target_angular = 0.0
                self.output_linear = 0.0
                self.output_angular = 0.0
                self.last_command_time = None
                self.reset_linear_startup_assist_locked()
                self.publisher.publish(Twist())
                return

            pre_align_fresh = (
                self.navigation_ready
                and self.pre_align_last_command_time is not None
                and now - self.pre_align_last_command_time
                < self.pre_align_command_timeout
            )
            planner_stale = (
                self.last_command_time is None
                or now - self.last_command_time >= self.command_timeout
            )
            stale = not self.navigation_ready or (
                not pre_align_fresh and planner_stale
            )
            if stale:
                self.motion_state = "DRIVE"
                self.in_place_turn_blocked = False
                self.alignment_rotation_limited = False
                self.alignment_rotation = 0.0
                self.alignment_rotation_limit = 0.0
                self.alignment_last_yaw_progress_time = None
                self.alignment_retry_after = 0.0
                self.raw_linear = 0.0
                self.raw_angular = 0.0
                self.pre_align_angular = 0.0
                self.pre_align_last_command_time = None
                self.target_linear = 0.0
                self.target_angular = 0.0
                self.output_linear = 0.0
                self.output_angular = 0.0
                self.reset_linear_startup_assist_locked()
            else:
                if pre_align_fresh:
                    # Pre-align owns the output briefly and exclusively. It is
                    # intentionally independent of global-plan freshness
                    # because the corresponding move_base goal is sent only
                    # after the coarse turn completes.
                    self.motion_state = "DRIVE"
                    self.in_place_turn_blocked = False
                    self.alignment_rotation_limited = False
                    self.alignment_rotation = 0.0
                    self.alignment_rotation_limit = 0.0
                    self.alignment_last_yaw_progress_time = None
                    self.alignment_retry_after = 0.0
                    self.target_linear = 0.0
                    if abs(self.pre_align_angular) <= self.deadband:
                        self.target_angular = 0.0
                    elif self.align_clearance_available_locked(now):
                        self.target_angular = self.pre_align_angular
                    else:
                        self.target_angular = 0.0
                        rospy.logwarn_throttle(
                            1.0,
                            "[cmd_vel_smoother_obstacle] Pre-align turn "
                            "blocked: rotation clearance is unavailable.",
                        )
                else:
                    if self.pre_align_last_command_time is not None:
                        self.pre_align_last_command_time = None
                        self.pre_align_angular = 0.0
                    heading_error = self.heading_error_locked(now)
                    if self.motion_state in ("ALIGN", "ALIGN_BRAKE"):
                        abs_error = (
                            abs(heading_error)
                            if heading_error is not None
                            else None
                        )
                        if heading_error is None:
                            self.in_place_turn_blocked = True
                            self.set_motion_state_locked("ALIGN_RELEASE")
                            rospy.logwarn_throttle(
                                1.0,
                                "[cmd_vel_smoother_obstacle] ALIGN released: "
                                "path/odometry heading is unavailable or stale.",
                            )
                            self.apply_motion_state_targets_locked(None)
                        elif (
                            self.alignment_rotation_limit > 0.0
                            and self.alignment_rotation
                            >= self.alignment_rotation_limit
                        ):
                            self.in_place_turn_blocked = True
                            self.alignment_rotation_limited = True
                            self.alignment_retry_after = (
                                now + self.align_retry_pause
                            )
                            self.set_motion_state_locked(
                                "ALIGN_RELEASE", heading_error
                            )
                            rospy.logwarn_throttle(
                                1.0,
                                "[cmd_vel_smoother_obstacle] ALIGN paused after "
                                "the rotation budget was exceeded; navigation "
                                "will be re-evaluated after a brief pause.",
                            )
                            self.apply_motion_state_targets_locked(heading_error)
                        elif (
                            abs(self.output_angular)
                            > self.transition_angular_threshold
                            and self.alignment_last_yaw_progress_time is not None
                            and now - self.alignment_last_yaw_progress_time
                            >= self.align_yaw_progress_timeout
                        ):
                            self.in_place_turn_blocked = True
                            self.alignment_rotation_limited = True
                            self.alignment_retry_after = (
                                now + self.align_retry_pause
                            )
                            self.set_motion_state_locked(
                                "ALIGN_RELEASE", heading_error
                            )
                            rospy.logwarn_throttle(
                                1.0,
                                "[cmd_vel_smoother_obstacle] ALIGN paused: "
                                "odometry shows no yaw progress; navigation "
                                "will be re-evaluated after a brief pause.",
                            )
                            self.apply_motion_state_targets_locked(heading_error)
                        elif not self.align_clearance_available_locked(now):
                            self.in_place_turn_blocked = True
                            self.set_motion_state_locked(
                                "ALIGN_RELEASE", heading_error
                            )
                            rospy.logwarn_throttle(
                                1.0,
                                "[cmd_vel_smoother_obstacle] ALIGN released: "
                                "rotation clearance is unavailable.",
                            )
                            self.apply_motion_state_targets_locked(heading_error)
                        elif abs_error <= self.alignment_stop_angle_locked():
                            self.in_place_turn_blocked = (
                                abs(self.raw_linear)
                                <= self.in_place_linear_threshold
                            )
                            self.set_motion_state_locked(
                                "ALIGN_RELEASE", heading_error
                            )
                            self.apply_motion_state_targets_locked(heading_error)
                    if (
                        self.motion_state == "ALIGN_BRAKE"
                        and abs(self.output_linear)
                        <= self.transition_linear_threshold
                    ):
                        self.set_motion_state_locked("ALIGN", heading_error)
                        self.alignment_last_yaw_progress_time = now
                        self.apply_motion_state_targets_locked(heading_error)
                    elif (
                        self.motion_state == "ALIGN_RELEASE"
                        and abs(self.output_linear)
                        <= self.transition_linear_threshold
                        and abs(self.output_angular)
                        <= self.transition_angular_threshold
                    ):
                        self.output_linear = 0.0
                        self.output_angular = 0.0
                        if (
                            heading_error is not None
                            and abs(heading_error) >= self.drive_enter_slow_angle
                        ):
                            self.set_motion_state_locked(
                                "SLOW_CURVE", heading_error
                            )
                        else:
                            self.set_motion_state_locked("DRIVE", heading_error)
                        self.apply_motion_state_targets_locked(heading_error)

                assisted_linear_target = self.linear_startup_target_locked(
                    now, self.target_linear
                )
                self.output_linear = step_towards(
                    self.output_linear,
                    assisted_linear_target,
                    self.linear_accel,
                    self.linear_decel,
                    dt,
                )
                self.output_linear = self.clamp(
                    self.output_linear, self.max_linear
                )
                starting_in_place_turn = (
                    self.angular_startup_floor > 0.0
                    and abs(self.output_angular) <= self.deadband
                    and abs(self.target_linear) <= self.in_place_linear_threshold
                    and abs(self.target_angular)
                    >= self.angular_startup_floor
                )
                if starting_in_place_turn:
                    self.output_angular = (
                        self.angular_startup_floor
                        if self.target_angular > 0.0
                        else -self.angular_startup_floor
                    )
                else:
                    self.output_angular = step_towards(
                        self.output_angular,
                        self.target_angular,
                        self.angular_accel,
                        self.angular_decel,
                        dt,
                    )

            output = Twist()
            output.linear.x = self.output_linear
            output.angular.z = self.output_angular

        self.publisher.publish(output)

    def stop_now(self):
        stop = Twist()
        for _ in range(3):
            self.publisher.publish(stop)


if __name__ == "__main__":
    rospy.init_node("cmd_vel_smoother_obstacle")
    ObstacleCmdVelSmoother()
    rospy.spin()
