"""Simple, uncalibrated test (operator): water level, then fwd 300 mm, back 300 mm, right 45, left 45 on /cmd_vel
(the board's normal speed control). Distance from /odom, angle from the fused heading (/odom yaw). Still scans
before/after every step for LiDAR truth (laptop). Zeroes on every exit."""
import json, math, time, statistics, numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Int32MultiArray, String
class N(Node):
    def __init__(s):
        super().__init__("fpms_simple4"); s.pub = s.create_publisher(Twist, "/cmd_vel", 10)
        s.xy = s.yaw = s.e = s.sc = None; s.water = []
        s.create_subscription(Odometry, "/odom", s.on_odom, qos_profile_sensor_data)
        s.create_subscription(Int32MultiArray, "/rover/encoders_raw", lambda m: setattr(s, "e", list(m.data)), 20)
        s.create_subscription(LaserScan, "/scan_fixed", lambda m: setattr(s, "sc", m), qos_profile_sensor_data)
        s.create_subscription(String, "/fpms/water/raw", lambda m: s.water.append(json.loads(m.data)["raw"]), 10)
    def on_odom(s, m):
        q = m.pose.pose.orientation
        s.xy = (m.pose.pose.position.x, m.pose.pose.position.y); s.yaw = math.degrees(2 * math.atan2(q.z, q.w))
def spin(n, sec):
    t = time.time()
    while time.time() - t < sec: rclpy.spin_once(n, timeout_sec=0.05)
def snap(n):
    rs, last, t = [], None, time.time()
    while time.time() - t < 1.2:
        rclpy.spin_once(n, timeout_sec=0.05)
        if n.sc is not None and n.sc is not last: last = n.sc; rs.append(np.asarray(n.sc.ranges, np.float32)[:500])
    return np.array(rs)
def stop(n):
    for _ in range(8): n.pub.publish(Twist()); time.sleep(0.03)
wrap = lambda a: (a + 180.0) % 360.0 - 180.0
rclpy.init(); n = N(); snaps = {}; out = []
try:
    t_w = time.time()
    while (n.xy is None or n.e is None or n.sc is None or len(n.water) < 3) and time.time() - t_w < 15: rclpy.spin_once(n, timeout_sec=0.1)
    if n.xy is None or n.e is None: raise SystemExit("no odom/encoder data - not driving")
    cal = json.load(open("/home/ubuntu/.fpms_water_cal.json"))
    w = statistics.median(n.water)
    print("WATER raw %d (readings %d-%d) | empty %d, refill below %d, after the last refill %d, full ever %d"
          % (w, min(n.water), max(n.water), cal["empty_raw"], cal["refill_below_raw"], cal.get("refilled_raw", 0), cal["full_raw_seen"]), flush=True)
    steps = [("forward 300", 0.12, 0.0, 300.0, None, 6.5), ("backward 300", -0.12, 0.0, 300.0, None, 6.5),
             ("right 45", 0.0, -0.8, None, 45.0, 10.0), ("left 45", 0.0, 0.8, None, 45.0, 10.0)]
    for i, (name, vx, wz, dist, ang, cap) in enumerate(steps):
        snaps["s%d_before" % i] = snap(n)
        x0, y0, e0, t0 = n.xy, n.yaw, list(n.e), time.time(); d = a = 0.0
        while time.time() - t0 < cap:
            d = 1000 * math.hypot(n.xy[0] - x0[0], n.xy[1] - x0[1]); a = abs(wrap(n.yaw - y0))
            if (dist is not None and d >= dist) or (ang is not None and a >= ang): break
            tw = Twist(); tw.linear.x = vx; tw.angular.z = wz; n.pub.publish(tw); rclpy.spin_once(n, timeout_sec=0.05)
        stop(n); secs = time.time() - t0
        spin(n, 1.5); snaps["s%d_after" % i] = snap(n)
        de = [b - c for c, b in zip(e0, n.e)]
        out.append((name, secs))
        print("%-13s odometry %4.0f mm, fused heading %+6.1f deg in %4.1f s%s | motors M3 %+5d  M4 %+5d  M1 %+5d  M2 %+5d"
              % (name, 1000 * math.hypot(n.xy[0] - x0[0], n.xy[1] - x0[1]), wrap(n.yaw - y0), secs,
                 "  (TIME CAP)" if secs >= cap - 0.05 else "", *de), flush=True)
finally:
    stop(n)
    np.savez("/tmp/simple4b.npz", names=np.array([o[0] for o in out]), **snaps)
    print("zeroed", flush=True)
