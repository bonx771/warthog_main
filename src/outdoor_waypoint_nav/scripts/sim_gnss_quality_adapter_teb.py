#!/usr/bin/env python3
"""Gazebo GPS rebase adapter with selectable RTK or ordinary-GPS quality."""

import copy
import math
import os
import sys

import rospkg
import rospy
from sensor_msgs.msg import NavSatFix, NavSatStatus


SCRIPT_DIRECTORY = os.path.join(
    rospkg.RosPack().get_path("outdoor_waypoint_nav"), "scripts"
)
if SCRIPT_DIRECTORY not in sys.path:
    sys.path.insert(0, SCRIPT_DIRECTORY)

from sim_rtk_adapter import SimRtkAdapter  # noqa: E402


class SimGnssQualityAdapterTeb(SimRtkAdapter):
    def __init__(self):
        self.quality_mode = str(
            rospy.get_param("~quality_mode", "rtk")
        ).strip().lower()
        if self.quality_mode not in ("rtk", "gps"):
            raise rospy.ROSException("~quality_mode must be 'rtk' or 'gps'")
        super().__init__()
        rospy.logwarn(
            "TEB simulation GNSS quality mode: %s", self.quality_mode.upper()
        )

    def _fix_callback(self, msg):
        adapted = copy.deepcopy(msg)
        if self._valid_position(msg):
            if self.rebase_enabled:
                self._rebase_position(adapted, msg)
            horizontal_variance = self.horizontal_sigma_m ** 2
            vertical_variance = self.vertical_sigma_m ** 2
            adapted.status.status = (
                NavSatStatus.STATUS_GBAS_FIX
                if self.quality_mode == "rtk"
                else NavSatStatus.STATUS_FIX
            )
            adapted.status.service = (
                adapted.status.service | NavSatStatus.SERVICE_GPS
            )
            adapted.position_covariance = [
                horizontal_variance, 0.0, 0.0,
                0.0, horizontal_variance, 0.0,
                0.0, 0.0, vertical_variance,
            ]
            adapted.position_covariance_type = (
                NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
            )
        self.publisher.publish(adapted)


if __name__ == "__main__":
    rospy.init_node("sim_gnss_quality_adapter_teb")
    SimGnssQualityAdapterTeb()
    rospy.spin()
