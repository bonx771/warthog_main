#!/usr/bin/env python3
"""Recovery/replanning policy used only by ``scenario_final.launch``.

Translation corrections after RTK recovery must not close the velocity gate.
Instead, this node clears stale costmap cells and asks ``gps_waypoint`` to
resend its current goal.  It also enforces one wall-clock rule for an
unreachable goal: keep move_base alive and replanning while no fresh global
path exists, cancel the goal only after a continuous configurable timeout.
"""

import math
import threading
import time

import rospy
from actionlib_msgs.msg import GoalID, GoalStatus, GoalStatusArray
from geometry_msgs.msg import Twist
from move_base_msgs.msg import MoveBaseActionGoal
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Bool, String
from std_srvs.srv import Empty


class FinalNavigationManager:
    OUTAGE_STATES = {
        "MANUAL_OUTAGE",
        "GPS_LOST",
        "WAITING_RTK_RECOVERY",
    }
    ACTIVE_STATUSES = {
        GoalStatus.PENDING,
        GoalStatus.ACTIVE,
        GoalStatus.PREEMPTING,
        GoalStatus.RECALLING,
    }
    TERMINAL_STATUSES = {
        GoalStatus.PREEMPTED,
        GoalStatus.SUCCEEDED,
        GoalStatus.REJECTED,
        GoalStatus.RECALLED,
        GoalStatus.LOST,
    }

    def __init__(self):
        self.gnss_state_topic = rospy.get_param(
            "~gnss_state_topic", "/outdoor_waypoint_nav/final/gnss_state"
        )
        self.map_odom_topic = rospy.get_param(
            "~map_odom_topic",
            "/outdoor_waypoint_nav/odometry/filtered_map",
        )
        self.global_plan_topic = rospy.get_param(
            "~global_plan_topic", "/move_base/NavfnROS/plan"
        )
        self.goal_topic = rospy.get_param("~goal_topic", "/move_base/goal")
        self.status_topic = rospy.get_param("~status_topic", "/move_base/status")
        self.cancel_topic = rospy.get_param("~cancel_topic", "/move_base/cancel")
        self.clear_costmaps_service = rospy.get_param(
            "~clear_costmaps_service", "/move_base/clear_costmaps"
        )
        self.replan_topic = rospy.get_param(
            "~replan_topic", "/outdoor_waypoint_nav/replan_requested"
        )
        self.normal_cmd_topic = rospy.get_param(
            "~normal_cmd_topic", "/cmd_vel_raw_obstacle"
        )
        self.pre_align_cmd_topic = rospy.get_param(
            "~pre_align_cmd_topic", "/cmd_vel_pre_align_obstacle"
        )
        self.timeout_active_topic = rospy.get_param(
            "~timeout_active_topic",
            "/outdoor_waypoint_nav/final/no_path_timeout_active",
        )

        self.no_path_timeout = float(rospy.get_param("~no_path_timeout_sec", 60.0))
        self.plan_stale_timeout = float(
            rospy.get_param("~plan_stale_timeout_sec", 2.5)
        )
        self.move_base_status_timeout = float(
            rospy.get_param("~move_base_status_timeout_sec", 0.0)
        )
        self.retry_gap_timeout = float(
            rospy.get_param("~retry_gap_timeout_sec", 10.0)
        )
        self.stop_hold_duration = float(
            rospy.get_param("~stop_hold_duration_sec", 2.0)
        )
        self.clear_service_timeout = float(
            rospy.get_param("~clear_service_timeout_sec", 3.0)
        )
        self.monitor_frequency = float(
            rospy.get_param("~monitor_frequency_hz", 10.0)
        )
        self.translation_jump_distance = float(
            rospy.get_param("~translation_jump_distance_m", 0.50)
        )
        self.translation_jump_linear_rate = float(
            rospy.get_param("~translation_jump_linear_rate_mps", 2.50)
        )
        self.recovery_settle = float(
            rospy.get_param("~recovery_settle_sec", 0.50)
        )
        for name, value in (
            ("no_path_timeout_sec", self.no_path_timeout),
            ("plan_stale_timeout_sec", self.plan_stale_timeout),
            ("retry_gap_timeout_sec", self.retry_gap_timeout),
            ("stop_hold_duration_sec", self.stop_hold_duration),
            ("clear_service_timeout_sec", self.clear_service_timeout),
            ("monitor_frequency_hz", self.monitor_frequency),
            ("translation_jump_distance_m", self.translation_jump_distance),
            (
                "translation_jump_linear_rate_mps",
                self.translation_jump_linear_rate,
            ),
            ("recovery_settle_sec", self.recovery_settle),
        ):
            if not math.isfinite(value) or value <= 0.0:
                raise rospy.ROSException("~{} must be finite and > 0".format(name))
        if (
            not math.isfinite(self.move_base_status_timeout)
            or self.move_base_status_timeout < 0.0
        ):
            raise rospy.ROSException(
                "~move_base_status_timeout_sec must be finite and >= 0"
            )

        self.lock = threading.RLock()
        self.current_goal_id = None
        self.current_goal_status = None
        self.goal_active = False
        self.route_attempt_active = False
        self.last_goal_time = None
        self.retry_gap_until = None
        self.last_valid_plan_time = None
        self.no_path_since = None
        self.timeout_latched = False
        self.timeout_time = None
        self.last_cancel_time = None
        self.last_status_message_time = None
        self.move_base_unavailable = False

        self.rtk_seen = False
        self.recovery_pending = False
        self.recovery_worker_active = False
        self.previous_map_position = None

        self.cancel_pub = rospy.Publisher(
            self.cancel_topic, GoalID, queue_size=5
        )
        self.replan_pub = rospy.Publisher(
            self.replan_topic, Bool, queue_size=5
        )
        self.normal_stop_pub = rospy.Publisher(
            self.normal_cmd_topic, Twist, queue_size=5
        )
        self.pre_align_stop_pub = rospy.Publisher(
            self.pre_align_cmd_topic, Twist, queue_size=5
        )
        self.timeout_pub = rospy.Publisher(
            self.timeout_active_topic, Bool, queue_size=1, latch=True
        )
        self.clear_costmaps = rospy.ServiceProxy(self.clear_costmaps_service, Empty)

        self.goal_sub = rospy.Subscriber(
            self.goal_topic,
            MoveBaseActionGoal,
            self._goal_callback,
            queue_size=10,
            tcp_nodelay=True,
        )
        self.status_sub = rospy.Subscriber(
            self.status_topic,
            GoalStatusArray,
            self._status_callback,
            queue_size=10,
            tcp_nodelay=True,
        )
        self.plan_sub = rospy.Subscriber(
            self.global_plan_topic,
            Path,
            self._plan_callback,
            queue_size=5,
            tcp_nodelay=True,
        )
        self.gnss_sub = rospy.Subscriber(
            self.gnss_state_topic,
            String,
            self._gnss_state_callback,
            queue_size=5,
            tcp_nodelay=True,
        )
        self.map_odom_sub = rospy.Subscriber(
            self.map_odom_topic,
            Odometry,
            self._map_odom_callback,
            queue_size=20,
            tcp_nodelay=True,
        )
        self.timeout_pub.publish(Bool(data=False))
        self.timer = rospy.Timer(
            rospy.Duration(1.0 / self.monitor_frequency), self._timer_callback
        )

        rospy.loginfo(
            "Final navigation manager: plan=%s, continuous no-path timeout=%.1fs. "
            "Translation corrections >= %.2fm at >= %.2fm/s replan without "
            "locking velocity.",
            self.global_plan_topic,
            self.no_path_timeout,
            self.translation_jump_distance,
            self.translation_jump_linear_rate,
        )

    def _goal_callback(self, msg):
        now = time.monotonic()
        cancel_immediately = False
        with self.lock:
            if self.timeout_latched:
                if now - self.timeout_time <= self.stop_hold_duration:
                    cancel_immediately = True
                else:
                    self._reset_timeout_locked()
                    rospy.logwarn(
                        "A new move_base goal arrived after the timeout stop; "
                        "starting a fresh 60-second path window."
                    )

            if not cancel_immediately:
                continuing_without_path = (
                    self.route_attempt_active
                    and self.no_path_since is not None
                    and (
                        self.retry_gap_until is None
                        or now <= self.retry_gap_until
                        or self.goal_active
                    )
                )
                self.current_goal_id = msg.goal_id.id
                self.current_goal_status = GoalStatus.PENDING
                self.goal_active = True
                self.route_attempt_active = True
                self.last_goal_time = now
                self.retry_gap_until = None
                # A plan published for an older goal must not validate this one.
                self.last_valid_plan_time = None
                if not continuing_without_path:
                    self.no_path_since = now

        if cancel_immediately:
            self._publish_cancel_and_stop()

    def _status_callback(self, msg):
        now = time.monotonic()
        request_replan = False
        with self.lock:
            self.last_status_message_time = now
            if self.move_base_unavailable:
                self.move_base_unavailable = False
                self.last_valid_plan_time = None
                self.no_path_since = now if self.route_attempt_active else None
                request_replan = self.route_attempt_active
                rospy.logwarn(
                    "move_base status stream recovered; requesting the active "
                    "waypoint again instead of continuing the old no-path timer."
                )
            if self.timeout_latched or self.current_goal_id is None:
                current_goal_unavailable = True
            else:
                current_goal_unavailable = False
            if current_goal_unavailable:
                current = None
            else:
                current = None
                for status in msg.status_list:
                    if status.goal_id.id == self.current_goal_id:
                        current = status.status
                        break
            if current is None:
                pass
            elif current in self.ACTIVE_STATUSES:
                self.current_goal_status = current
                self.goal_active = True
                self.route_attempt_active = True
            elif current == GoalStatus.ABORTED:
                # gps_waypoint keeps the process alive, holds zero velocity,
                # optionally searches a proxy, then sends another goal.
                self.goal_active = False
                self.route_attempt_active = True
                if self.current_goal_status != GoalStatus.ABORTED:
                    self.retry_gap_until = now + self.retry_gap_timeout
                self.current_goal_status = current
            elif current in self.TERMINAL_STATUSES:
                self.current_goal_status = current
                self.goal_active = False
                self.route_attempt_active = False
                self.retry_gap_until = None
                self.last_valid_plan_time = None
                self.no_path_since = None

        if request_replan:
            self.replan_pub.publish(Bool(data=True))

    def _plan_callback(self, msg):
        now = time.monotonic()
        with self.lock:
            if self.timeout_latched or not self.route_attempt_active:
                return
            if msg.poses:
                self.last_valid_plan_time = now
                self.no_path_since = None
            else:
                self.last_valid_plan_time = None
                if self.no_path_since is None:
                    self.no_path_since = now

    def _gnss_state_callback(self, msg):
        state = msg.data.strip().upper()
        start_worker = False
        with self.lock:
            if state in self.OUTAGE_STATES and self.rtk_seen:
                self.recovery_pending = True
                return
            if state != "RTK_ACTIVE":
                return
            if not self.rtk_seen:
                # Initial datum acquisition is handled by the normal startup
                # guard; it is not a recovery jump.
                self.rtk_seen = True
                return
            if self.recovery_pending and not self.recovery_worker_active:
                self.recovery_pending = False
                self.recovery_worker_active = True
                start_worker = True

        if start_worker:
            self._start_recovery_worker("RTK recovery")

    def _map_odom_callback(self, msg):
        now = time.monotonic()
        position = (
            float(msg.pose.pose.position.x),
            float(msg.pose.pose.position.y),
        )
        start_worker = False
        distance = 0.0
        rate = 0.0
        with self.lock:
            previous = self.previous_map_position
            self.previous_map_position = (now, position[0], position[1])
            if previous is None:
                return
            dt = now - previous[0]
            if dt <= 0.0 or dt > 1.0:
                return
            distance = math.hypot(position[0] - previous[1], position[1] - previous[2])
            rate = distance / dt
            if (
                distance >= self.translation_jump_distance
                and rate >= self.translation_jump_linear_rate
                and not self.recovery_worker_active
            ):
                self.recovery_worker_active = True
                start_worker = True

        if start_worker:
            self._start_recovery_worker(
                "map-position jump {:.2f}m at {:.2f}m/s".format(distance, rate)
            )

    def _start_recovery_worker(self, reason):
        worker = threading.Thread(target=self._recover_navigation, args=(reason,))
        worker.daemon = True
        worker.start()

    def _recover_navigation(self, reason):
        cleared = False
        try:
            rospy.logwarn(
                "%s: keeping navigation enabled; waiting %.2fs for the EKF "
                "correction, then clearing costmaps and requesting the current "
                "goal again.",
                reason,
                self.recovery_settle,
            )
            time.sleep(self.recovery_settle)
            rospy.wait_for_service(
                self.clear_costmaps_service, timeout=self.clear_service_timeout
            )
            self.clear_costmaps()
            cleared = True
        except (rospy.ROSException, rospy.ServiceException) as exc:
            rospy.logerr(
                "Could not clear costmaps after %s (%s). Replan is "
                "still requested; velocity gate remains open.",
                reason,
                exc,
            )

        with self.lock:
            # The map correction and cleared costmaps are a genuinely new
            # planning condition, so a current no-path window starts over.
            if self.route_attempt_active and not self.timeout_latched:
                self.last_valid_plan_time = None
                self.no_path_since = time.monotonic()
            self.recovery_worker_active = False

        self.replan_pub.publish(Bool(data=True))
        rospy.logwarn(
            "%s replan published%s; robot remains under move_base "
            "and LiDAR obstacle avoidance.",
            reason,
            " after costmap clear" if cleared else "",
        )

    def _reset_timeout_locked(self):
        self.timeout_latched = False
        self.timeout_time = None
        self.last_cancel_time = None
        self.current_goal_id = None
        self.current_goal_status = None
        self.goal_active = False
        self.route_attempt_active = False
        self.retry_gap_until = None
        self.last_valid_plan_time = None
        self.no_path_since = None
        self.timeout_pub.publish(Bool(data=False))

    def _trigger_timeout_locked(self, now):
        self.timeout_latched = True
        self.timeout_time = now
        self.last_cancel_time = None
        self.goal_active = False
        self.route_attempt_active = False
        self.retry_gap_until = None
        self.timeout_pub.publish(Bool(data=True))
        rospy.logerr(
            "NO PATH for %.1f continuous seconds. Cancelling move_base and "
            "stopping the robot. final_navigation_manager remains alive.",
            self.no_path_timeout,
        )

    def _publish_cancel_and_stop(self):
        self.cancel_pub.publish(GoalID())
        self._publish_stop_only()

    def _publish_stop_only(self):
        zero = Twist()
        self.normal_stop_pub.publish(zero)
        self.pre_align_stop_pub.publish(zero)

    def _timer_callback(self, _event):
        now = time.monotonic()
        publish_stop = False
        stop_without_cancel = False
        with self.lock:
            if self.timeout_latched:
                if now - self.timeout_time <= self.stop_hold_duration:
                    publish_stop = True
                    if (
                        self.last_cancel_time is None
                        or now - self.last_cancel_time >= 0.5
                    ):
                        self.last_cancel_time = now
                return_after_stop = True
            else:
                return_after_stop = False

            if not return_after_stop:
                attempt_alive = self.goal_active or (
                    self.route_attempt_active
                    and self.retry_gap_until is not None
                    and now <= self.retry_gap_until
                )
                if not attempt_alive:
                    if (
                        self.route_attempt_active
                        and self.retry_gap_until is not None
                        and now > self.retry_gap_until
                    ):
                        self.route_attempt_active = False
                        self.last_valid_plan_time = None
                        self.no_path_since = None
                    return

                status_reference = self.last_status_message_time
                if status_reference is None:
                    status_reference = self.last_goal_time
                status_missing = (
                    self.move_base_status_timeout > 0.0
                    and status_reference is not None
                    and now - status_reference > self.move_base_status_timeout
                )
                if status_missing:
                    if not self.move_base_unavailable:
                        self.move_base_unavailable = True
                        rospy.logerr(
                            "move_base status stream disappeared for %.1f s; "
                            "holding zero velocity while roslaunch respawns it. "
                            "The 60-second no-path timer is paused.",
                            now - status_reference,
                        )
                    self.last_valid_plan_time = None
                    self.no_path_since = None
                    publish_stop = True
                    stop_without_cancel = True
                    return_after_stop = True

                plan_fresh = not return_after_stop and (
                    self.last_valid_plan_time is not None
                    and now - self.last_valid_plan_time <= self.plan_stale_timeout
                )
                if plan_fresh:
                    self.no_path_since = None
                    return
                if return_after_stop:
                    pass
                elif self.no_path_since is None:
                    self.no_path_since = now
                elapsed = (
                    0.0 if self.no_path_since is None
                    else now - self.no_path_since
                )
                if not return_after_stop and elapsed >= self.no_path_timeout:
                    self._trigger_timeout_locked(now)
                    publish_stop = True
                elif not return_after_stop:
                    rospy.logwarn_throttle(
                        5.0,
                        "No fresh global path for %.1fs/%.1fs; keeping "
                        "move_base alive to replan.",
                        elapsed,
                        self.no_path_timeout,
                    )

        if stop_without_cancel:
            self._publish_stop_only()
        elif publish_stop:
            self._publish_cancel_and_stop()


def main():
    rospy.init_node("final_navigation_manager")
    FinalNavigationManager()
    rospy.spin()


if __name__ == "__main__":
    main()
