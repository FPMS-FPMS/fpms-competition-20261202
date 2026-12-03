#!/usr/bin/env python3
"""fpms-sleep helper: exit 0 at the first /scan_lidar with >= 300 usable beams that arrives after argv[1] (epoch s).
Run under `timeout N`; exit 124 = no fresh scan in time."""
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

T0 = float(sys.argv[1]) if len(sys.argv) > 1 else time.time()
rclpy.init()
node = rclpy.create_node("fpms_sleep_wait_scan")
done = []


def cb(m):
    if time.time() >= T0 and sum(1 for r in m.ranges if r > 0.05) >= 300:
        done.append(1)


node.create_subscription(LaserScan, "/scan_lidar", cb, qos_profile_sensor_data)
while not done:
    rclpy.spin_once(node, timeout_sec=0.1)
sys.exit(0)
