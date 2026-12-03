#!/usr/bin/env python3
"""Turn in place, measured, with the ZONE keepouts in the guard.

OPERATOR: "it can turn in place first, and then go."

WORTH RE-MEASURING even though the notes say this chassis cannot do it. That
finding (torque stall, 4-wheel scrub, ~1 mm/s of wheel speed at full duty) was
taken BEFORE the cmd_vel angular sign was corrected and before the chassis got
roughly 3.5x faster, and it was taken off the real arena mat. If a turn in
place works now the whole obstacle problem becomes easy: aim past the obstacle
standing still, then drive straight.

WHY THE GUARD CHANGED. curve.py guarded only against LETHAL CELLS IN THE LIVE
COSTMAP, and drove into M2's box: the box was not marked there - occluded, or
simply not yet seen - and the rover scrubbed round against it. The zone
positions are KNOWN, sitting in zones.py, and a guard that trusts only
perception ignores what the rover already knows. Every driving script here must
check BOTH: the measured costmap AND the known zone coordinates.

A turn in place sweeps the footprint through a circle of radius ROVER_R about
the current position, so the clearance test is a single distance check against
each zone and each lethal cell - no swept path to integrate.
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

sys.path.insert(0, '/home/ubuntu/ros2_ws/src/fpms_rover1')
from fpms_rover1.zones import ZONES

TF = json.load(open(os.path.expanduser('~/.fpms_arena_tf.json')))
DX, DY = TF['dx_mm'], TF['dy_mm']
TH = math.radians(TF['theta_deg'])
CI, SI = math.cos(-TH), math.sin(-TH)
W_ARENA, H_ARENA = TF['arena_mm']

ROVER_R = 145.0
AIR = 40.0
# ROVER_R + 25, not + 60. The real constraint is the FOOTPRINT staying on
# the mat; the extra 60 mm was arbitrary and it refused a legal start - at
# x=192 the footprint edge is still 47 mm inside the carpet, yet the check
# reported -13 mm and would not move. Home itself only clears by 18 mm at
# +60, so that margin was about to block the normal start pose too.
MAT_KEEP = ROVER_R + 25.0
W = 0.145
HZ = 20.0

QBE = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                 history=HistoryPolicy.KEEP_LAST)
QTL = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                 history=HistoryPolicy.KEEP_LAST,
                 durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Spin(Node):
    def __init__(self):
        super().__init__('spin_in_place')
        self.pose = None
        self.grid = None
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 lambda m: setattr(self, 'pose', m), QBE)
        self.create_subscription(OccupancyGrid, '/local_costmap/costmap',
                                 lambda m: setattr(self, 'grid', m), QTL)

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

    def clearances(self, ax, ay):
        """(worst_margin_mm, what). Checks the KNOWN zones and the costmap."""
        worst, what = 1e9, 'clear'
        for k, v in ZONES.items():
            need = v[2] + ROVER_R + AIR
            d = math.hypot(ax-v[0], ay-v[1])
            if d - need < worst:
                worst, what = d - need, '%s (%.0f mm away, needs %.0f)' % (k, d, need)
        g = self.grid
        if g is not None:
            i = g.info
            for b in range(i.height):
                row = b*i.width
                for a in range(i.width):
                    if g.data[row+a] >= 100:
                        mx = (i.origin.position.x + (a+0.5)*i.resolution)*1000.0
                        my = (i.origin.position.y + (b+0.5)*i.resolution)*1000.0
                        ox = CI*(mx-DX) - SI*(my-DY)
                        oy = SI*(mx-DX) + CI*(my-DY)
                        if not (0 <= ox <= W_ARENA and 0 <= oy <= H_ARENA):
                            continue
                        d = math.hypot(ax-ox, ay-oy) - (ROVER_R + AIR)
                        if d < worst:
                            worst, what = d, 'obstacle cell at (%.0f, %.0f)' % (ox, oy)
        for edge, d in (('left', ax-MAT_KEEP), ('right', W_ARENA-MAT_KEEP-ax),
                        ('bottom', ay-MAT_KEEP), ('top', H_ARENA-MAT_KEEP-ay)):
            if d < worst:
                worst, what = d, 'the %s mat edge' % edge
        return worst, what


def main():
    go = '--go' in sys.argv
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    want = float(args[0]) if args else 45.0

    rclpy.init()
    n = Spin()
    ev = threading.Event()
    threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                     for _ in iter(lambda: not ev.is_set(), False)],
                     daemon=True).start()
    atexit.register(lambda: (n.stop(), ev.set()))

    t = time.time()+20
    while time.time() < t and (n.xyh() is None or n.grid is None):
        time.sleep(0.1)
    p0 = n.xyh()
    if p0 is None:
        print('  no pose - run ~/nav-up')
        return 1
    sx, sy, sh = p0
    margin, what = n.clearances(sx, sy)
    print('  TURN IN PLACE %+.0f deg, from (%.0f, %.0f) heading %.1f'
          % (want, sx, sy, sh))
    print('  w %+.3f rad/s -> %.1f deg/s if it rotates at all; %.1f s expected'
          % (math.copysign(W, want), math.degrees(W), abs(math.radians(want)/W)))
    print('  tightest clearance: %+.0f mm, limited by %s' % (margin, what))
    if margin < 0:
        print('  REFUSING: the footprint would not clear that while turning')
        ev.set()
        return 1
    if not go:
        print('  (measurement only - add --go to turn)')
        ev.set()
        return 0

    # --w OVERRIDES the 0.145 cap. That cap is the limit for PATH FOLLOWING,
    # where the inner wheel must not drop below the pwm floor while driving. A
    # turn in place has a different job: break static friction with four wheels
    # scrubbing. At 0.145 the measured result was 0.8 deg in 16.4 s, 1% of the
    # command - the wheels never left stall. A much larger command may or may
    # not get past it, and that is worth measuring rather than assuming.
    wz = W
    for _k, _a in enumerate(sys.argv):
        if _a == '--w' and _k+1 < len(sys.argv):
            wz = float(sys.argv[_k+1])
    tw = Twist()
    tw.angular.z = math.copysign(wz, want)
    t0 = time.time()
    limit = min(abs(math.radians(want)/max(wz, 0.02)) * 2.5 + 2.0, 14.0)
    why = 'reached the angle'
    last = 0.0
    while True:
        q = n.xyh()
        if q is None:
            why = 'lost the pose'
            break
        turned = (q[2]-sh+540) % 360 - 180
        if abs(turned) >= abs(want):
            why = 'reached the angle'
            break
        if time.time()-t0 > limit:
            why = 'TIMED OUT - it is not rotating'
            break
        drift = math.hypot(q[0]-sx, q[1]-sy)
        if drift > 120:
            why = 'drifted %.0f mm - this is not a turn in place' % drift
            break
        m, w2 = n.clearances(q[0], q[1])
        if m < 0:
            why = 'clearance lost: %s' % w2
            break
        n.pub.publish(tw)
        if time.time()-last > 1.0:
            last = time.time()
            print('    %4.1f s  heading %6.1f  turned %+6.1f deg  drift %3.0f mm'
                  % (time.time()-t0, q[2], turned, drift))
        time.sleep(1.0/HZ)
    n.stop()
    time.sleep(0.5)
    q = n.xyh() or (0, 0, 0)
    turned = (q[2]-sh+540) % 360 - 180
    drift = math.hypot(q[0]-sx, q[1]-sy)
    print('  STOPPED (%s)' % why)
    print('  asked %+.0f deg, got %+.1f deg in %.1f s; drifted %.0f mm'
          % (want, turned, time.time()-t0, drift))
    rate = turned/max(time.time()-t0, 0.01)
    print('  achieved %.1f deg/s against %.1f commanded -> %.0f%% of the command'
          % (rate, math.degrees(W), abs(rate)/math.degrees(W)*100.0))
    ev.set()
    return 0


if __name__ == '__main__':
    sys.exit(main())
