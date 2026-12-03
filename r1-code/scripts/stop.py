#!/usr/bin/env python3
"""HARD STOP: flood zero /cmd_vel so the X1 driver's set_car_motion goes to 0.

    ~/stop        stop the rover now

This is the reliable stop for the Rosmaster X1 driver stack: the driver has a
0.6 s /cmd_vel watchdog, and pure-pursuit zeroes on exit, but this is the
operator's own instant kill - it publishes zero velocity for 2 s at 50 Hz, and
also kills any running pursuit so it cannot re-command. It does NOT kill the
driver or the stack (so the rover stays localised and ready)."""
import os
import subprocess
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


def main():
    # stop pure-pursuit first so it cannot fight the zero command
    # 'm3[-_]pursuit': the drive runs as ~/m3-pursuit (HYPHEN); 'm3_pursuit' never
    # matched it (2026-10-25 code review). SIGINT first so it zeroes /cmd_vel itself.
    subprocess.run(['pkill', '-INT', '-f', 'python3 .*m3[-_]pursuit'], capture_output=True)
    rclpy.init()
    n = Node('fpms_stop')
    pub = n.create_publisher(Twist, '/cmd_vel', 10)
    z = Twist()
    t0 = time.time()
    while time.time() - t0 < 2.0:
        pub.publish(z)
        time.sleep(0.02)
    print('STOP: zero /cmd_vel sent for 2 s')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
