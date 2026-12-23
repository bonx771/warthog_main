#!/usr/bin/env python3
"""Obstacle waypoint controller with a one-time real-RTK datum interlock."""

import os
import sys
import threading
import time

# catkin_install_python creates executable wrappers in devel/lib. When one
# installed script imports another by filename, that wrapper directory can
# shadow the real source module and expose none of its functions. Prefer this
# script's source directory so the shared controllers are imported normally.
SCRIPT_DIRECTORY = os.path.dirname(os.path.realpath(__file__))
if SCRIPT_DIRECTORY not in sys.path:
    sys.path.insert(0, SCRIPT_DIRECTORY)

import joy_launch_control as controller
import joy_launch_control_obstacle as obstacle_controller
import rospkg
import rospy
from actionlib_msgs.msg import GoalID
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool, Int32


gnss_initialized = False
gnss_initialized_subscriber = None
waypoint_progress_subscriber = None
resume_waypoint_index = 1
resume_waypoint_param = "/outdoor_waypoint_nav/final/resume_waypoint_index"
forward_route_completed = False
home_stop_publisher = None
home_cancel_publisher = None
home_goal_subscriber = None
home_goal_waiting = False
home_stop_started_at = None
home_stop_lock = threading.Lock()


def gnss_initialized_callback(msg):
    global gnss_initialized
    # The gate deliberately keeps this true across an outage. Thus a route may
    # be started while GPS is missing, but never before the map/LL datum existed.
    gnss_initialized = gnss_initialized or bool(msg.data)


def set_resume_waypoint_index(index, reason=""):
    """Persist the next unfinished forward waypoint for later r/RB presses."""
    global resume_waypoint_index
    resume_waypoint_index = max(1, int(index))
    rospy.set_param(resume_waypoint_param, resume_waypoint_index)
    if reason:
        rospy.loginfo(
            "Final route resume target is WP%d (%s).",
            resume_waypoint_index,
            reason,
        )


def waypoint_progress_callback(msg):
    # Reverse navigation publishes indices in its own reversed order. It must
    # never overwrite progress for the normal forward route.
    if (
        controller.active_waypoint_direction != "forward"
        or forward_route_completed
    ):
        return
    reached_index = int(msg.data)
    if reached_index <= 0:
        return
    candidate = reached_index + 1
    if candidate > resume_waypoint_index:
        set_resume_waypoint_index(
            candidate, "WP{} completed".format(reached_index)
        )


def install_final_datum_gate():
    original_launch_subscribers = controller.launch_subscribers
    original_start_launch_process = controller.start_launch_process
    original_waypoint_status_callback = controller.waypoint_following_status_CB

    def launch_subscribers_with_datum():
        global gnss_initialized_subscriber
        global waypoint_progress_subscriber
        global resume_waypoint_index
        original_launch_subscribers()
        resume_waypoint_index = max(
            1, int(rospy.get_param(resume_waypoint_param, 1))
        )
        gnss_initialized_subscriber = rospy.Subscriber(
            "/outdoor_waypoint_nav/final/gnss_initialized",
            Bool,
            gnss_initialized_callback,
            queue_size=1,
        )
        waypoint_progress_subscriber = rospy.Subscriber(
            "/outdoor_waypoint_nav/waypoint_reached_index",
            Int32,
            waypoint_progress_callback,
            queue_size=10,
        )
        rospy.loginfo(
            "Final route resume is armed at WP%d. Each completed waypoint "
            "advances this target; r/RB resumes from it.",
            resume_waypoint_index,
        )

    def waypoint_status_with_resume(msg):
        global forward_route_completed
        active_direction = controller.active_waypoint_direction
        original_waypoint_status_callback(msg)
        if bool(msg.data) and active_direction == "forward":
            forward_route_completed = True
            # Preserve the old behavior after a genuinely complete run: another
            # r starts a new forward experiment, while b can still run reverse.
            set_resume_waypoint_index(1, "forward route completed")

    def start_launch_process_with_datum(launch_file, label, launch_args=None):
        global forward_route_completed
        if label in (
            "send_goals.launch",
            "send_goals_reverse.launch",
            "send_goals_home.launch",
        ) and not gnss_initialized:
            rospy.logerr(
                "Final navigation has no real-RTK datum yet. Wait for "
                "RTK_ACTIVE at least once before sending geographic waypoints."
            )
            controller.publish_zero_velocity()
            return False

        # The obstacle wrapper below us performs the same check. Checking it
        # here prevents route-recording state from changing when a launch will
        # be rejected before it starts.
        if label in (
            "send_goals.launch",
            "send_goals_reverse.launch",
            "send_goals_home.launch",
        ) and not obstacle_controller.navigation_ready:
            return original_start_launch_process(
                launch_file, label, launch_args
            )

        if label == "collect_goals.launch":
            # Collection truncates/replaces the route, so progress from the old
            # route is no longer meaningful.
            set_resume_waypoint_index(1, "new waypoint collection started")
            forward_route_completed = False

        effective_args = list(launch_args or [])
        if label in (
            "send_goals.launch",
            "send_goals_reverse.launch",
            "send_goals_home.launch",
        ):
            # gps_waypoint is started later in a child roslaunch, so forward
            # user-facing route settings explicitly or that child would
            # restore its own defaults. Both real and simulated final flows
            # own arrival radii; only the real flow owns the 60 m subgoal cap.
            route_tuning_parameters = (
                (
                    "/outdoor_waypoint_nav/final/waypoint_arrival_radius",
                    "waypoint_arrival_radius",
                ),
                (
                    "/outdoor_waypoint_nav/final/final_waypoint_arrival_radius",
                    "final_waypoint_arrival_radius",
                ),
            )
            if not controller.sim_enabled:
                route_tuning_parameters = (
                    (
                        "/outdoor_waypoint_nav/final/virtual_subgoal_max_distance",
                        "virtual_subgoal_max_distance",
                    ),
                ) + route_tuning_parameters
            for parameter_name, launch_argument_name in route_tuning_parameters:
                if not rospy.has_param(parameter_name):
                    continue
                effective_args = [
                    argument
                    for argument in effective_args
                    if not argument.startswith(launch_argument_name + ":=")
                ]
                effective_args.append(
                    "{}:={}".format(
                        launch_argument_name,
                        rospy.get_param(parameter_name),
                    )
                )

            waypoint_count = (
                controller.count_waypoint_tokens(
                    controller.get_coordinates_file_path()
                )
                // 2
            )
            if waypoint_count <= 0:
                rospy.logerr("Cannot select a resume waypoint: route is empty.")
                return False

            if label == "send_goals_home.launch":
                # HOME already selected the reverse index corresponding to the
                # last waypoint actually reached. Do not replace it with the
                # forward-resume index.
                start_index = None
            elif label == "send_goals_reverse.launch":
                start_index = 1
            else:
                forward_route_completed = False
                start_index = min(resume_waypoint_index, waypoint_count)

            if start_index is not None:
                effective_args = [
                    argument
                    for argument in effective_args
                    if not argument.startswith("start_waypoint_index:=")
                ]
                effective_args.append(
                    "start_waypoint_index:={}".format(start_index)
                )
                rospy.logwarn(
                    "%s will start at WP%d/%d%s.",
                    label,
                    start_index,
                    waypoint_count,
                    " (resume; completed waypoints are skipped)"
                    if label == "send_goals.launch" and start_index > 1
                    else "",
                )

        return original_start_launch_process(
            launch_file, label, effective_args
        )

    controller.launch_subscribers = launch_subscribers_with_datum
    controller.start_launch_process = start_launch_process_with_datum
    controller.waypoint_following_status_CB = waypoint_status_with_resume


def install_home_goal_stop_gate():
    """Hold zero until move_base confirms that the new HOME goal exists."""
    original_launch_subscribers = controller.launch_subscribers
    original_start_home_return = controller.start_home_return
    original_start_launch_process = controller.start_launch_process

    def home_goal_callback(_msg):
        global home_goal_waiting
        with home_stop_lock:
            if not home_goal_waiting:
                return
            home_goal_waiting = False
            started_at = home_stop_started_at

        if home_stop_publisher is not None and not rospy.is_shutdown():
            home_stop_publisher.publish(Bool(data=False))
            elapsed = (
                time.monotonic() - started_at
                if started_at is not None
                else 0.0
            )
            rospy.logwarn(
                "New HOME goal reached /move_base/current_goal after %.3f s; "
                "zero-velocity gate released for in-place alignment.",
                elapsed,
            )

    def launch_subscribers_with_home_stop():
        global home_stop_publisher
        global home_cancel_publisher
        global home_goal_subscriber
        original_launch_subscribers()
        stop_topic = str(
            rospy.get_param(
                "/outdoor_waypoint_nav/final/home_stop_topic",
                "/outdoor_waypoint_nav/final/home_stop_active",
            )
        ).strip()
        home_stop_publisher = rospy.Publisher(
            stop_topic, Bool, queue_size=1, latch=True
        )
        home_cancel_publisher = rospy.Publisher(
            "/move_base/cancel", GoalID, queue_size=1
        )
        home_goal_subscriber = rospy.Subscriber(
            "/move_base/current_goal",
            PoseStamped,
            home_goal_callback,
            queue_size=10,
        )
        home_stop_publisher.publish(Bool(data=False))

    def start_launch_process_with_home_gate(
        launch_file, label, launch_args=None
    ):
        global home_goal_waiting

        if label == "send_goals_home.launch":
            # start_home_return() has already stopped the old gps_waypoint
            # process at this point. Cancel the action goal it left in
            # move_base, then arm the gate before the HOME child can publish
            # its first goal.
            if home_cancel_publisher is not None:
                home_cancel_publisher.publish(GoalID())
            controller.publish_zero_velocity(repeat=3, interval=0.01)
            with home_stop_lock:
                home_goal_waiting = True
            rospy.logwarn(
                "Old move_base goal cancelled; velocity remains locked until "
                "the new HOME goal reaches /move_base/current_goal."
            )

        return original_start_launch_process(launch_file, label, launch_args)

    def start_home_return_with_goal_gate():
        global home_goal_waiting
        global home_stop_started_at

        with home_stop_lock:
            home_goal_waiting = False
            home_stop_started_at = time.monotonic()

        # Raise the latched smoother gate first, then reinforce it immediately
        # on all legacy/direct command topics while the subscriber callback is
        # being delivered.
        if home_stop_publisher is not None:
            home_stop_publisher.publish(Bool(data=True))
        controller.publish_zero_velocity(repeat=3, interval=0.01)
        rospy.logwarn(
            "HOME selected: velocity forced to zero while the active route is "
            "cancelled and the new HOME goal is prepared."
        )

        result = original_start_home_return()
        if result:
            rospy.loginfo(
                "HOME launcher started in %.3f s; zero remains active until "
                "move_base confirms the HOME goal.",
                time.monotonic() - home_stop_started_at,
            )
        else:
            rospy.logerr(
                "HOME route could not be started; zero-velocity gate remains "
                "locked for safety."
            )
        return result

    controller.launch_subscribers = launch_subscribers_with_home_stop
    controller.start_launch_process = start_launch_process_with_home_gate
    controller.start_home_return = start_home_return_with_goal_gate


def main():
    controller.getParameter()
    # Final experiments use the physical stop. The shared controller checks
    # its completed-route reverse branch before this active-route abort flag.
    controller.abort_button_enabled = False
    controller.getPaths()
    require_navigation_ready = bool(
        rospy.get_param(
            "/outdoor_waypoint_nav/final_require_navigation_ready", True
        )
    )
    if require_navigation_ready:
        obstacle_controller.install_obstacle_navigation_gate()
    else:
        # Gazebo's localization stack has no real-sensor startup guard.  Keep
        # the final wrapper's common readiness check satisfied while retaining
        # the one-time RTK-datum interlock below.
        obstacle_controller.navigation_ready = True
    install_final_datum_gate()
    install_home_goal_stop_gate()

    package_path = rospkg.RosPack().get_path("outdoor_waypoint_nav")
    if controller.sim_enabled:
        controller.location_collect = os.path.join(
            package_path, "launch/include/collect_goals_final_sim.launch"
        )
    else:
        controller.location_collect = os.path.join(
            package_path, "launch/include/collect_goals_obstacle.launch"
        )
    send_launch_override = str(
        rospy.get_param("/outdoor_waypoint_nav/send_goals_launch_file", "")
    ).strip()
    if not send_launch_override:
        controller.location_send = os.path.join(
            package_path, "launch/include/send_goals_obstacle_final.launch"
        )
    controller.print_instructions()
    try:
        controller.main()
    except rospy.ROSInterruptException:
        # Normal roslaunch shutdown while the shared controller sleeps.
        pass


if __name__ == "__main__":
    main()
