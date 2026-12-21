#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""ebs_test.py — EBS test: accelerate straight, wait for RES trigger."""
import rospy
from geometry_msgs.msg import Twist

if __name__ == "__main__":
    rospy.init_node("ebs_test")
    speed = rospy.get_param("~speed", 1.0)  # m/s, default 1.0 = 3.6 km/h
    rate = rospy.get_param("~rate", 20.0)    # Hz
    pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
    r = rospy.Rate(rate)
    tw = Twist()
    tw.linear.x = speed
    rospy.loginfo("[ebs] accelerating at %.1f m/s, waiting for RES", speed)
    while not rospy.is_shutdown():
        pub.publish(tw)
        r.sleep()
