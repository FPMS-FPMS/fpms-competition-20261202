#!/usr/bin/env python3
"""Reverse the rover back toward the home end, straight, with abort checks."""
import json, math, os, sys, threading, time
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist, PoseStamped
TF = json.load(open(os.path.expanduser('~/.fpms_arena_tf.json')))
W, H = TF['arena_mm']
LY = math.radians(TF.get('laser_yaw_deg', 0.0))
BACK_MM, LIN = 1020.0, 0.09
q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
               history=HistoryPolicy.KEEP_LAST)
class R(Node):
    def __init__(self):
        super().__init__('backoff')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.s = None; self.p = None
        self.create_subscription(LaserScan, '/scan_fixed', lambda m: setattr(self, 's', m), q)
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 lambda m: setattr(self, 'p', m), 10)
    def xy(self):
        a = self.p.pose.position
        return (a.x, a.y)
    def behind(self):
        sc = self.s
        best = 1e9
        for i, r in enumerate(sc.ranges):
            if not (sc.range_min < r < sc.range_max):
                continue
            b = LY + sc.angle_min + i*sc.angle_increment
            b = (b + math.pi) % (2*math.pi) - math.pi
            # IGNORE OUR OWN BODY. The scanner sees the rover's own structure
            # behind it at a few cm; without this cut the check reads 27 mm and
            # refuses to reverse at all.
            if abs(abs(b) - math.pi) <= math.radians(25) and r*1000.0 > 200.0:
                best = min(best, r*1000.0)
        return None if best > 1e8 else best
    def halt(self):
        for _ in range(12):
            self.pub.publish(Twist()); time.sleep(0.04)
rclpy.init(); n = R(); ev = threading.Event()
threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                 for _ in iter(lambda: not ev.is_set(), False)],
                 daemon=True).start()
t = time.time()+18
while time.time() < t and (n.p is None or n.s is None):
    time.sleep(0.1)
s = n.xy()
print('    from (%.0f, %.0f), %.0f mm behind' % (s[0], s[1], n.behind() or -1))
t0 = time.time()
try:
    while True:
        now = n.xy()
        if math.dist(now, s) >= BACK_MM:
            break
        if time.time() - t0 > 40:
            print('    time cap'); break
        b = n.behind()
        if b is not None and b < 350:
            print('    something %.0f mm behind - stopping' % b); break
        if not (-80 <= now[0] <= W+80 and -80 <= now[1] <= H+80):
            print('    reached the mat edge'); break
        m = Twist(); m.linear.x = -LIN
        n.pub.publish(m); time.sleep(0.05)
finally:
    n.halt()
e = n.xy()
print('    now at (%.0f, %.0f), moved %.0f mm' % (e[0], e[1], math.dist(e, s)))
ev.set()
