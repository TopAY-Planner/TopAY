#!/usr/bin/env python3
"""Publish /clock at a fraction of real time: slow_clock.py SCALE (2 = half speed).

The planner's time budgets (arm sampling 0.2 s, second optimisation stage 1.0 s, topological
sampling 0.01 s) are read from the ROS clock. A clock at 1/SCALE speed gives the budgets that a
SCALE times faster computer would have, and planning times are reported in that clock.
"""
import sys
import time

import rospy
from rosgraph_msgs.msg import Clock


def main():
    scale = float(sys.argv[1])
    rospy.init_node("slow_clock", disable_rostime=True)
    publisher = rospy.Publisher("/clock", Clock, queue_size=1)
    begin = time.time()
    origin = time.perf_counter()
    while not rospy.is_shutdown():
        now = begin + (time.perf_counter() - origin) / scale
        publisher.publish(Clock(clock=rospy.Time.from_sec(now)))
        time.sleep(0.001)


if __name__ == "__main__":
    main()
