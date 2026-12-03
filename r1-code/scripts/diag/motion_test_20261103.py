#!/usr/bin/env python3
"""Rover 1 NEW CHASSIS motion test (2026-11-03, operator: "we must run full tests... forward,
backwards, turn tests"). Short open-loop moves on HOME, each followed by a still pause.

Records, for analysis on the LAPTOP (never compute on the board):
  - /scan_fixed during the last 1.2 s of every still pause (truth: LiDAR scan match before/after)
  - /rover/encoders, /imu/data_raw (gyro z), /odom, all with times, and the commands sent

SAFETY: the board LATCHES the last motor command, so zero Twists are sent at the end of every move,
in `finally`, and on SIGINT/SIGTERM; the caller runs fpms-estop afterwards as well.
"""
import signal
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Int32MultiArray

STEPS = [  # name, vx m/s, wz rad/s (+ = LEFT), seconds
    ("fwd",     0.18,  0.0, 1.2),
    ("back",   -0.18,  0.0, 1.2),
    ("left04",  0.0,   0.4, 2.0),
    ("right04", 0.0,  -0.4, 2.0),
    ("left07",  0.0,   0.7, 2.0),
    ("right07", 0.0,  -0.7, 2.0),
    ("left10",  0.0,   1.0, 1.5),
    ("right10", 0.0,  -1.0, 1.5),
]
PAUSE_S = 2.2
STILL_REC_S = 1.2
RATE = 20.0


class T(Node):
    def __init__(self):
        super().__init__("fpms_motion_test")
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.scans, self.enc, self.imu, self.odom = [], [], [], []
        self.rec_scans = False
        self.create_subscription(LaserScan, "/scan_fixed", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Int32MultiArray, "/rover/encoders", lambda m: self.enc.append([time.time()] + list(m.data)[:4]), 50)
        self.create_subscription(Imu, "/imu/data_raw", lambda m: self.imu.append([time.time(), m.angular_velocity.z]), qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", lambda m: self.odom.append([time.time(), m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.angular.z]), qos_profile_sensor_data)
        self.seg = -1                                  # index of the still pause being recorded

    def on_scan(self, m):
        if self.rec_scans:
            r = np.full(505, np.inf, np.float32)
            r[:min(505, len(m.ranges))] = np.asarray(m.ranges, np.float32)[:505]
            self.scans.append((self.seg, time.time(), r))

    def send(self, vx, wz):
        t = Twist(); t.linear.x = float(vx); t.angular.z = float(wz)
        self.pub.publish(t)

    def spin_for(self, s, vx=None, wz=None):
        end = time.time() + s
        while time.time() < end:
            if vx is not None:
                self.send(vx, wz)
            rclpy.spin_once(self, timeout_sec=1.0 / RATE)

    def still(self, seg):
        for _ in range(5):
            self.send(0.0, 0.0)
        self.spin_for(PAUSE_S - STILL_REC_S, 0.0, 0.0)
        self.seg, self.rec_scans = seg, True
        self.spin_for(STILL_REC_S, 0.0, 0.0)
        self.rec_scans = False


def main():
    rclpy.init()
    n = T()
    stop = {"now": False}

    def on_sig(*_):
        stop["now"] = True
    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)
    log = []
    try:
        t0 = time.time()
        while n.pub.get_subscription_count() == 0 and time.time() - t0 < 5:
            rclpy.spin_once(n, timeout_sec=0.1)
        print("cmd_vel subscribers: %d" % n.pub.get_subscription_count(), flush=True)
        n.still(0)
        for i, (name, vx, wz, dur) in enumerate(STEPS):
            if stop["now"]:
                print("STOPPED by signal before %s" % name, flush=True)
                break
            ts = time.time()
            print("step %d %-8s vx %+.2f wz %+.2f for %.1f s" % (i + 1, name, vx, wz, dur), flush=True)
            n.spin_for(dur, vx, wz)
            te = time.time()
            n.still(i + 1)
            log.append((name, vx, wz, dur, ts, te))
    finally:
        for _ in range(10):
            n.send(0.0, 0.0)
            time.sleep(0.02)
        print("zeroed /cmd_vel", flush=True)
        segs = np.array([s[0] for s in n.scans]); st = np.array([s[1] for s in n.scans])
        R = np.array([s[2] for s in n.scans]) if n.scans else np.zeros((0, 505), np.float32)
        np.savez("/tmp/motion_test.npz", steps=np.array([(a, b, c, d, e, f) for a, b, c, d, e, f in log], dtype=object),
                 scan_seg=segs, scan_t=st, scan_r=R, enc=np.array(n.enc), imu=np.array(n.imu), odom=np.array(n.odom))
        print("saved /tmp/motion_test.npz: %d still scans, %d enc, %d imu, %d odom" % (len(R), len(n.enc), len(n.imu), len(n.odom)), flush=True)
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
