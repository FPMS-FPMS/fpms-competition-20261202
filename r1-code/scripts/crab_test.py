#!/usr/bin/env python3
"""HOW FAR OFF ITS NOSE DOES THIS ROVER TRAVEL?

The mission aims the nose at the target. If the body actually travels at an
angle to the nose - and this chassis crabs - then every drive starts that far
off course and spends its small steering authority clawing back. Measured
2026-10-14 on one run: nose 68.4 deg, course 47 deg, 21 deg of crab to the
right, and it never recovered.

Drives straight with angular.z EXACTLY zero and reports the COURSE (the
direction it actually travelled, from the pose) against the HEADING. Runs the
leg both ways, because anything that flips with direction is a trim effect and
anything that does not is geometry.

    python3 crab_test.py [mm]        default 400
"""
import math, sys, threading, time
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped, Twist
from sensor_msgs.msg import LaserScan

MM = float(sys.argv[1]) if len(sys.argv) > 1 else 400.0
V = 0.22
QBE = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                 history=HistoryPolicy.KEEP_LAST)
ROVER_R, FRONT_MM = 145.0, 150.0


def wrap(d):
    return (d + 540.0) % 360.0 - 180.0


class C(Node):
    def __init__(self):
        super().__init__('crab_test')
        self.ap = None
        self.scan = None
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 lambda m: setattr(self, 'ap', m), QBE)
        self.create_subscription(LaserScan, '/scan_fixed',
                                 lambda m: setattr(self, 'scan', m), QBE)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def pose(self):
        if self.ap is None:
            return None
        p, o = self.ap.pose.position, self.ap.pose.orientation
        return (p.x, p.y, math.degrees(math.atan2(
            2.0*(o.w*o.z + o.x*o.y), 1.0 - 2.0*(o.y*o.y + o.z*o.z))))

    def clear(self, sign):
        sc = self.scan
        if sc is None:
            return None
        lo = max(sc.range_min, 0.17)
        best = 1e9
        for k, r in enumerate(sc.ranges):
            if not (math.isfinite(r) and lo < r < sc.range_max):
                continue
            a = sc.angle_min + k*sc.angle_increment + math.radians(6.085)
            mm = r*1000.0
            f, lat = sign*mm*math.cos(a), mm*math.sin(a)
            if f > FRONT_MM and abs(lat) < ROVER_R + 40.0:
                best = min(best, f)
        return None if best > 1e8 else best

    def stop(self):
        z = Twist()
        for _ in range(16):
            self.pub.publish(z)
            time.sleep(0.02)

    def run(self, sign):
        p0 = self.pose()
        tw = Twist()
        tw.linear.x = sign*V
        tw.angular.z = 0.0
        t0 = time.time()
        while time.time()-t0 < MM/(V*1000.0) + 5.0:
            q = self.pose()
            if q is None:
                break
            if math.hypot(q[0]-p0[0], q[1]-p0[1]) >= MM:
                break
            c = self.clear(sign)
            if c is not None and c < 240.0:
                print('    stopped early: %.0f mm %s'
                      % (c, 'behind' if sign < 0 else 'ahead'))
                break
            self.pub.publish(tw)
            time.sleep(0.05)
        self.stop()
        time.sleep(0.8)
        q = self.pose() or p0
        d = math.hypot(q[0]-p0[0], q[1]-p0[1])
        if d < 50:
            print('    moved only %.0f mm - no reading' % d)
            return None
        course = math.degrees(math.atan2(q[1]-p0[1], q[0]-p0[0]))
        if sign < 0:
            course = wrap(course + 180.0)   # tail-first: compare like for like
        nose = (p0[2] + q[2])/2.0
        crab = wrap(course - nose)
        print('    %s %.0f mm: nose %.1f -> %.1f, course %.1f, CRAB %+.1f deg, '
              'yaw change %+.1f'
              % ('forward' if sign > 0 else 'reverse', d, p0[2], q[2],
                 course, crab, wrap(q[2]-p0[2])))
        return crab


rclpy.init()
n = C()
ev = threading.Event()
threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                 for _ in iter(lambda: not ev.is_set(), False)],
                 daemon=True).start()
t = time.time()+15
while time.time() < t and (n.pose() is None or n.scan is None):
    time.sleep(0.1)
if n.pose() is None:
    print('  no pose'); raise SystemExit(1)
q = n.pose()
print('  CRAB TEST at (%.0f, %.0f) hdg %.1f, %s mm each way'
      % (q[0], q[1], q[2], MM))
print('    clear ahead %s / behind %s'
      % (('%.0f' % n.clear(1.0)) if n.clear(1.0) else 'clear',
         ('%.0f' % n.clear(-1.0)) if n.clear(-1.0) else 'clear'))
f = n.run(1.0)
time.sleep(0.6)
b = n.run(-1.0)
print('')
if f is not None and b is not None:
    print('  forward crab %+.1f, reverse crab %+.1f' % (f, b))
    print('  GEOMETRY (same both ways): %+.1f deg  <- add this to every aim'
          % ((f + b)/2.0))
    print('  TRIM     (flips with direction): %+.1f deg' % ((f - b)/2.0))
elif f is not None:
    print('  forward crab %+.1f deg  <- add this to every aim' % f)
n.stop()
ev.set()
time.sleep(0.2)
import os
# FLUSH BEFORE os._exit. os._exit skips Python's buffer flush entirely, and
# stdout is block-buffered the moment it is piped rather than a terminal - so
# the whole measurement was printed into a buffer and then thrown away. The
# run looked like it produced nothing at all.
sys.stdout.flush()
sys.stderr.flush()
os._exit(0)
