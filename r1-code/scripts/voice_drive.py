#!/usr/bin/env python3
"""Rover 1 VOICE DRIVE (2026-11-11, operator: "every time I say 'Rover, go forward' it goes forward for 5 s, but if it
hears ROVER STOP, it stops immediately").

    voice_drive.py forward [SECONDS] [--go]      # without --go: checks only, nothing moves

Straight ahead at SPEED for SECONDS (default 5, max 8), holding the start heading (Rover 1 yaws right by itself:
w = K * heading error, +w = LEFT). It stops AT ONCE when:
  - /fpms/stop (std_msgs/Bool) arrives - the voice STOP and the dashboard's fast stop publish it
  - the LiDAR sees anything within FRONT_STOP_MM ahead (+-FRONT_DEG of the nose)
  - the time is up
/cmd_vel is zeroed on EVERY exit (the motor board latches the last command). Prints one JSON line.
"""
import json, math, sys, time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

SPEED = 0.15                 # m/s (cruise in the missions is 0.18)
LASER_YAW = 6.0848           # deg, the D500's mount offset (body = raw scan angle + this)
FRONT_DEG = 25.0
FRONT_STOP_MM = 350.0        # scanner to obstacle: nose is 110 mm ahead of the scanner -> ~240 mm air
K_HDG = 1.5                  # rad/s per rad of heading error
W_MAX = 0.4
RATE = 20.0


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def main():
    a = [x for x in sys.argv[1:] if not x.startswith("--")]
    go = "--go" in sys.argv
    if not a or a[0] != "forward":
        print(json.dumps({"ok": False, "why": "usage: voice_drive.py forward [SECONDS] [--go]"}))
        return 2
    secs = max(0.5, min(8.0, float(a[1]) if len(a) > 1 else 5.0))
    rclpy.init()
    n = rclpy.create_node("fpms_voice_drive")
    st = {"stop": False, "front": None, "h": None, "xy": None, "scan_t": 0.0}

    def on_stop(m):
        if m.data:
            st["stop"] = True

    def on_scan(m):
        best = None
        for i, r in enumerate(m.ranges):
            if not (0.05 < r < 10.0) or not math.isfinite(r):
                continue
            ang = wrap(math.degrees(m.angle_min + i * m.angle_increment) + LASER_YAW)
            if abs(ang) <= FRONT_DEG and (best is None or r < best):
                best = r
        st["front"] = 1e9 if best is None else best * 1000.0      # nothing ahead within 10 m = clear
        st["scan_t"] = time.time()

    def on_pose(m):
        q = m.pose.orientation
        st["h"] = math.degrees(2.0 * math.atan2(q.z, q.w))
        st["xy"] = (m.pose.position.x, m.pose.position.y)

    pub = n.create_publisher(Twist, "/cmd_vel", 10)
    n.create_subscription(Bool, "/fpms/stop", on_stop, 10)
    n.create_subscription(LaserScan, "/scan_fixed", on_scan, qos_profile_sensor_data)
    n.create_subscription(PoseStamped, "/fpms/arena_pose", on_pose, 10)

    def zero():
        for _ in range(8):
            pub.publish(Twist())
            rclpy.spin_once(n, timeout_sec=0.03)

    out = {"ok": False}
    try:
        t = time.time()
        while time.time() - t < 2.0 and (st["front"] is None or st["h"] is None):
            rclpy.spin_once(n, timeout_sec=0.05)
        if st["scan_t"] == 0.0:
            out = {"ok": False, "why": "no LiDAR scan - not driving blind"}
            return 1
        if st["front"] < FRONT_STOP_MM + 100.0:
            out = {"ok": False, "why": "something is %.0f mm in front of me" % st["front"]}
            return 1
        if not go:
            out = {"ok": True, "detail": "dry run: clear ahead (%s), heading %s, would drive %.1f s at %.2f m/s" % (
                "%.0f mm" % st["front"] if st["front"] < 1e8 else "nothing within 10 m",
                "%.1f deg" % st["h"] if st["h"] is not None else "unknown", secs, SPEED)}
            return 0
        h0, xy0 = st["h"], st["xy"]
        why, t0 = "drove %.1f s" % secs, time.time()
        while True:
            rclpy.spin_once(n, timeout_sec=1.0 / RATE)
            el = time.time() - t0
            if st["stop"]:
                why = "STOP after %.1f s" % el
                break
            if time.time() - st["scan_t"] > 0.6:
                why = "LiDAR went quiet after %.1f s" % el
                break
            if st["front"] is not None and st["front"] < FRONT_STOP_MM:
                why = "something %.0f mm ahead after %.1f s" % (st["front"], el)
                break
            if el >= secs:
                break
            w = 0.0
            if h0 is not None and st["h"] is not None:
                w = max(-W_MAX, min(W_MAX, K_HDG * math.radians(wrap(h0 - st["h"]))))
            tw = Twist()
            tw.linear.x = SPEED
            tw.angular.z = w
            pub.publish(tw)
        zero()
        moved = (math.hypot(st["xy"][0] - xy0[0], st["xy"][1] - xy0[1]) if st["xy"] and xy0 else None)
        out = {"ok": True, "detail": why + ("" if moved is None else ", %.0f mm" % moved), "stopped": st["stop"]}
        return 0
    finally:
        zero()
        print(json.dumps(out), flush=True)
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
