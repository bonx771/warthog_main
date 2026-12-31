#!/usr/bin/env python3
"""Passes the wheel odometry on with the forward speed multiplied by ~scale, for the odom EKF."""
import rospy
from nav_msgs.msg import Odometry


def main():
    rospy.init_node("wheel_scale")
    scale = float(rospy.get_param("~scale", 1.0))
    publisher = rospy.Publisher("odometry/wheel", Odometry, queue_size=10, tcp_nodelay=True)

    def callback(message):
        message.twist.twist.linear.x *= scale
        publisher.publish(message)
    rospy.Subscriber("/warthog_velocity_controller/odom", Odometry, callback, queue_size=10, tcp_nodelay=True)
    rospy.spin()


if __name__ == "__main__":
    main()
