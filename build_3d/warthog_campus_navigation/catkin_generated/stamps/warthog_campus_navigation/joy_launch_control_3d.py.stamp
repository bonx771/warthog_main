#!/usr/bin/env python3
"""Reuse the final route controller while selecting only NEW 3D route files."""
import os
import sys
import rospkg
import rospy

rospack = rospkg.RosPack()
legacy = os.path.join(rospack.get_path("outdoor_waypoint_nav"), "scripts")
sys.path.insert(0, legacy)
import joy_launch_control as controller
import joy_launch_control_final as final_controller

package = rospack.get_path("warthog_campus_navigation")
original_paths = controller.getPaths
original_start = controller.start_launch_process


def paths_3d():
    original_paths()
    controller.location_collect = os.path.join(package, "launch", "collect_goals_3D.launch")
    controller.location_send = os.path.join(package, "launch", "send_goals_3D.launch")


def start_3d(launch_file, label, launch_args=None):
    if label == "heading_calibration.launch":
        rospy.logwarn("3D flow uses the existing heading calibration. Recalibration is disabled here to preserve legacy files.")
        return False
    arguments = list(launch_args or [])
    if label == "collect_goals.launch":
        launch_file = os.path.join(package, "launch", "collect_goals_3D.launch")
        route = rospy.get_param("/outdoor_waypoint_nav/coordinates_file", "/waypoint_files/points_3D.txt")
        arguments.append("coordinates_file:=" + route)
        for argument in ("allow_non_rtk", "normal_max_horizontal_stddev_m",
                         "normal_projection_distance_m", "gps_fix_timeout_sec", "sample_duration_sec"):
            parameter = "/outdoor_waypoint_nav/final/collection_" + argument
            if rospy.has_param(parameter):
                value = rospy.get_param(parameter)
                arguments = [item for item in arguments if not item.startswith(argument + ":=")]
                arguments.append("%s:=%s" % (argument, str(value).lower() if isinstance(value, bool) else value))
    return original_start(launch_file, label, arguments)


def install_collection_override():
    # final_controller.main selects the old collection launch after getPaths.
    # Keep the override at the actual child-launch boundary as well.
    controller.getPaths = paths_3d
    controller.start_launch_process = start_3d


if __name__ == "__main__":
    install_collection_override()
    final_controller.main()
