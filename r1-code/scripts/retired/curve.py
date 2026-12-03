#!/usr/bin/env python3
"""Deep sustained curve from the start, guarded. Measures what the rover ACTUALLY does.

OPERATOR: "You need to do a deep right curve from the beginning."

WHY THIS CAN WORK WHEN THE PLANNER SAYS IT CANNOT. Nav2 plans with
minimum_turning_radius 1.70 m, the measured ARC radius, and on that model the
rover reaches only x=478 by the time it is level with the obstacle - short of
the 586 mm it needs. But this chassis does not arc, it CRABS: a measured
600 mm of travel produced 229 mm of sideways displacement with 0.6 degrees of
rotation. As lateral capability that is equivalent to a 790 mm radius, and on
THAT the rover reaches x=735, clearing by 149 mm. The crab is deliberately not
in the planner (it is not a real arc - the body barely rotates, so it cannot be
used to reach a pose with a different heading), which is exactly why the
planner never offers this manoeuvre.

So this commands the curve directly and MEASURES the track, rather than
assuming either model. It is a measurement first: --go is required to move, and
without it nothing is published.

GUARDS, because this bypasses the planner:
  - mat bounds on the footprint, checked every cycle before publishing
  - the live local costmap: stops if the footprint comes within the inscribed
    band of a lethal cell
  - a hard distance cap, a hard time cap
  - zero Twist on every exit path including atexit, because only a zero Twist
    stops this chassis - an action cancel has been observed NOT to
  - refuses to start if the footprint is not already clear
"""
import atexit
import json
import math
import os
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan

sys.path.insert(0, '/home/ubuntu/ros2_ws/src/fpms_rover1')
from fpms_rover1.zones import ZONES

TF = json.load(open(os.path.expanduser('~/.fpms_arena_tf.json')))
DX, DY = TF['dx_mm'], TF['dy_mm']
TH = math.radians(TF['theta_deg'])
CI, SI = math.cos(-TH), math.sin(-TH)
W_ARENA, H_ARENA = TF['arena_mm']

ROVER_R = 145.0
# ROVER_R + 25, not + 60. The real constraint is the FOOTPRINT staying on
# the mat; the extra 60 mm was arbitrary and it refused a legal start - at
# x=192 the footprint edge is still 47 mm inside the carpet, yet the check
# reported -13 mm and would not move. Home itself only clears by 18 mm at
# +60, so that margin was about to block the normal start pose too.
MAT_KEEP = ROVER_R + 25.0
V = 0.227                  # turn authority PEAKS here; slower cannot steer
W = 0.145                  # chassis maximum at any speed
HZ = 20.0

QBE = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                 history=HistoryPolicy.KEEP_LAST)
QTL = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                 history=HistoryPolicy.KEEP_LAST,
                 durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Drive(Node):
    def __init__(self):
        super().__init__('deep_curve')
        self.pose = None
        self.grid = None
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 lambda m: setattr(self, 'pose', m), QBE)
        self.create_subscription(OccupancyGrid, '/local_costmap/costmap',
                                 lambda m: setattr(self, 'grid', m), QTL)
        self.scan = None
        self.create_subscription(LaserScan, '/scan_fixed',
                                 lambda m: setattr(self, 'scan', m), QBE)

    def xyh(self):
        if self.pose is None:
            return None
        p = self.pose.pose.position
        o = self.pose.pose.orientation
        return (p.x, p.y, math.degrees(math.atan2(
            2.0*(o.w*o.z + o.x*o.y), 1.0 - 2.0*(o.y*o.y + o.z*o.z))))

    def stop(self):
        z = Twist()
        for _ in range(15):
            self.pub.publish(z)
            time.sleep(0.02)

    def lethal_mm(self, ax, ay):
        """Distance to the nearest lethal cell, mm. 1e9 if none in range."""
        g = self.grid
        if g is None:
            return 1e9
        i = g.info
        best = 1e9
        for b in range(i.height):
            row = b*i.width
            for a in range(i.width):
                if g.data[row+a] >= 100:
                    mx = (i.origin.position.x + (a+0.5)*i.resolution)*1000.0
                    my = (i.origin.position.y + (b+0.5)*i.resolution)*1000.0
                    ox = CI*(mx-DX) - SI*(my-DY)
                    oy = SI*(mx-DX) + CI*(my-DY)
                    d = math.hypot(ax-ox, ay-oy)
                    if d < best:
                        best = d
        return best

    def scan_min_ahead(self, half_deg=70.0):
        """Nearest return within +-half_deg of straight ahead, mm. Independent
        of Nav2: the costmap needs an ACTIVE controller_server and the planner
        has been seen to hang in activation, which must not block a chassis
        measurement."""
        sc = self.scan
        if sc is None:
            return None
        best = 1e9
        for k, r in enumerate(sc.ranges):
            if not math.isfinite(r) or r <= 0.0:
                continue
            a = math.degrees(sc.angle_min + k*sc.angle_increment)
            a = (a + 540.0) % 360.0 - 180.0
            if abs(a) <= half_deg:
                best = min(best, r*1000.0)
        return None if best > 1e8 else best

    def zone_margin(self, ax, ay):
        """Clearance to the KNOWN zone boxes. curve.py drove into M2 because it
        checked only the live costmap, and M2's box was not marked there."""
        worst, what = 1e9, 'clear'
        for k, v in ZONES.items():
            d = math.hypot(ax-v[0], ay-v[1]) - (v[2] + ROVER_R + 45.0)
            if d < worst:
                worst, what = d, 'zone %s' % k
        return worst, what

    def on_mat(self, ax, ay):
        return (MAT_KEEP <= ax <= W_ARENA-MAT_KEEP
                and MAT_KEEP <= ay <= H_ARENA-MAT_KEEP)


def main():
    go = '--go' in sys.argv
    sign = -1.0 if 'left' not in sys.argv else +1.0      # right by default
    dist_cap = 1400.0
    global V, W
    for k, a in enumerate(sys.argv):
        if a == '--mm' and k+1 < len(sys.argv):
            dist_cap = float(sys.argv[k+1])
        if a == '--v' and k+1 < len(sys.argv):
            V = float(sys.argv[k+1])
        if a == '--w' and k+1 < len(sys.argv):
            W = float(sys.argv[k+1])

    rclpy.init()
    n = Drive()
    ev = threading.Event()
    threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                     for _ in iter(lambda: not ev.is_set(), False)],
                     daemon=True).start()
    atexit.register(lambda: (n.stop(), ev.set()))

    t = time.time()+20
    while time.time() < t and (n.xyh() is None or n.scan is None):
        time.sleep(0.1)
    p0 = n.xyh()
    if p0 is None:
        print('  no pose - is the rover stack up?')
        return 1
    if n.grid is None:
        print('  (no local costmap - guarding on /scan_fixed + the known zones)')
    sx, sy, sh = p0
    clear0 = n.lethal_mm(sx, sy)
    print('  DEEP %s CURVE from (%.0f, %.0f) heading %.1f'
          % ('RIGHT' if sign < 0 else 'LEFT', sx, sy, sh))
    print('  v %.3f m/s, w %+.3f rad/s -> arc radius %.0f mm; cap %.0f mm'
          % (V, sign*W, V/W*1000.0, dist_cap))
    print('  nearest lethal cell is %.0f mm away; need > %.0f'
          % (clear0, ROVER_R+25))
    if clear0 < ROVER_R+25:
        print('  REFUSING: the footprint is not clear where it stands')
        ev.set()
        return 1
    if not go:
        print('  (measurement only - add --go to drive)')
        ev.set()
        return 0

    tw = Twist()
    tw.linear.x = V
    tw.angular.z = sign*W
    trav = 0.0
    px, py = sx, sy
    t0 = time.time()
    why = 'distance cap'
    while True:
        q = n.xyh()
        if q is None:
            why = 'lost the pose'
            break
        trav += math.hypot(q[0]-px, q[1]-py)
        px, py = q[0], q[1]
        if trav >= dist_cap:
            why = 'distance cap'
            break
        if time.time()-t0 > 40:
            why = 'time cap'
            break
        if not n.on_mat(q[0], q[1]):
            why = 'MAT BOUNDS'
            break
        sm = n.scan_min_ahead()
        if sm is not None and sm < ROVER_R + 90:
            why = 'LiDAR sees something %.0f mm ahead' % sm
            break
        d = n.lethal_mm(q[0], q[1])
        if d < ROVER_R+25:
            why = 'obstacle %.0f mm away' % d
            break
        zm, zw = n.zone_margin(q[0], q[1])
        if zm < 0:
            why = 'zone keepout: %s (%+.0f mm)' % (zw, zm)
            break
        n.pub.publish(tw)
        if int(trav/100) != int((trav-1)/100):
            print('    (%6.0f,%6.0f) hdg %6.1f  travelled %4.0f mm  nearest lethal %4.0f mm'
                  % (q[0], q[1], q[2], trav, d))
        time.sleep(1.0/HZ)
    n.stop()
    time.sleep(0.5)
    q = n.xyh() or (0, 0, 0)
    dx = q[0]-sx
    dy = q[1]-sy
    print('  STOPPED (%s) at (%.0f, %.0f) hdg %.1f' % (why, q[0], q[1], q[2]))
    print('  moved %+.0f mm in x, %+.0f mm in y, heading changed %+.1f deg, path %.0f mm'
          % (dx, dy, (q[2]-sh+540) % 360 - 180, trav))
    dh = math.radians((q[2]-sh+540) % 360 - 180)
    print('  lateral per 600 mm of travel: %.0f mm' % (math.hypot(dx, dy) and
          abs(dx*math.cos(math.radians(sh)+math.pi/2) + dy*math.sin(math.radians(sh)+math.pi/2))
          / max(trav, 1.0) * 600.0))
    if abs(dh) > 1e-3:
        print('  ROTATION radius  %.0f mm   (path %.0f mm / heading change %.2f rad)'
              % (trav/abs(dh), trav, dh))
    else:
        print('  ROTATION radius  infinite - it did not rotate measurably')
    ev.set()
    return 0


if __name__ == '__main__':
    sys.exit(main())
