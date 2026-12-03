#!/usr/bin/env python3
"""Which way does +x on /cmd_vel REALLY move Rover 1? (2026-11-11: voice "forward" drove away from the camera.)
Measures the LiDAR distance AHEAD (camera side, body 0 deg +-10) and BEHIND (180 +-10) plus /odom x, pushes
+x 0.15 m/s for 0.4 s (~5 cm), measures again. Refuses with < 400 mm ahead. /cmd_vel zeroed on every exit.
    verify_direction.py --go"""
import json, math, statistics, sys, time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

LASER_YAW = 6.0848


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def main():
    rclpy.init()
    n = rclpy.create_node("fpms_verify_direction")
    st = {"scans": [], "odom": None, "stop": False}
    n.create_subscription(LaserScan, "/scan_fixed", lambda m: st["scans"].append(m), qos_profile_sensor_data)
    n.create_subscription(Odometry, "/odom", lambda m: st.__setitem__("odom", m.pose.pose.position.x), 10)
    n.create_subscription(Bool, "/fpms/stop", lambda m: st.__setitem__("stop", st["stop"] or m.data), 10)
    pub = n.create_publisher(Twist, "/cmd_vel", 10)

    def zero():
        for _ in range(8):
            pub.publish(Twist())
            rclpy.spin_once(n, timeout_sec=0.03)

    def measure(k=10):
        st["scans"] = []
        t = time.time()
        while len(st["scans"]) < k and time.time() - t < 4:
            rclpy.spin_once(n, timeout_sec=0.05)
        ahead, behind = [], []
        for m in st["scans"]:
            for i, r in enumerate(m.ranges):
                if not (0.05 < r < 10.0) or not math.isfinite(r):
                    continue
                a = wrap(math.degrees(m.angle_min + i * m.angle_increment) + LASER_YAW)
                if abs(a) <= 10:
                    ahead.append(r * 1000)
                elif abs(wrap(a - 180)) <= 10:
                    behind.append(r * 1000)
        return (statistics.median(ahead) if ahead else None, statistics.median(behind) if behind else None, st["odom"])

    out = {"ok": False}
    try:
        d0, r0, o0 = measure()
        if d0 is None or d0 < 400:
            out = {"ok": False, "why": "ahead (camera side) is %s - not moving" % d0}
            return 1
        if "--go" not in sys.argv:
            out = {"ok": True, "dry": True, "ahead_mm": d0, "behind_mm": r0}
            return 0
        t0 = time.time()
        while time.time() - t0 < 0.8 and not st["stop"]:
            tw = Twist()
            tw.linear.x = 0.18
            pub.publish(tw)
            rclpy.spin_once(n, timeout_sec=0.05)
        zero()
        time.sleep(1.0)
        d1, r1, o1 = measure()
        da = None if (d0 is None or d1 is None) else d1 - d0
        db = None if (r0 is None or r1 is None) else r1 - r0
        do = None if (o0 is None or o1 is None) else (o1 - o0) * 1000
        toward = da is not None and da < -15
        away = da is not None and da > 15
        out = {"ok": True, "ahead_change_mm": da, "behind_change_mm": db, "odom_change_mm": do,
               "moved": "TOWARD the camera side (correct)" if toward else "AWAY from the camera side (WRONG)" if away else "too little to tell",
               "odom_agrees": None if do is None or not (toward or away) else ((do > 0) == toward)}
        return 0
    finally:
        zero()
        print(json.dumps(out), flush=True)
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
