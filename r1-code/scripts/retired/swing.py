#!/usr/bin/env python3
"""Deep curve past the obstacle, then converge on the target. One motion.

This drives the ONLY manoeuvre measured to work on this chassis. The deep right
curve cleared the operator's obstacle by 246 mm in one fluid motion, no
reversals and no halts, and its lateral rate matched the crab model to 4 mm
(233 measured vs 229 predicted).

WHY IT IS NOT A NAV2 MISSION. Nav2 plans with minimum_turning_radius 1.70 m,
the measured ARC radius. On that model the rover reaches x=478 when level with
the obstacle and needs 586, so the planner reverses or finds nothing - every
inflation and penalty value was tried and the clearance plateaued at 180-196 mm
against the ~245 mm RPP demands. But this chassis does not arc, it CRABS, and
as lateral capability the crab is equivalent to a 790 mm radius, reaching
x=735. The crab is deliberately kept out of the planner because the body barely
rotates, so it cannot reach a pose with a chosen heading - but for getting PAST
something, translation is precisely what is needed. The manoeuvre that works is
therefore not expressible in the planner's kinematic model, and driving it
means commanding it.

Turn-in-place is not an option: re-measured at w 0.145 / 0.4 / 0.9 / 1.6 rad/s,
it produced 0.2-0.8 degrees and zero drift every time - 1% of command, torque
stall against four-wheel scrub.

STRUCTURE, two phases and no stopping between them:
  PHASE 1  hold the proven curve, away from the blocking obstacle, until the
           obstacle is BEHIND the rover's lateral axis and clear.
  PHASE 2  steer the COURSE - the direction it is actually travelling, not
           where the nose points, because those differ by up to 26 degrees -
           onto the target, proportionally, and stop at the standoff.

GUARDS. The hit on M2 happened because curve.py trusted only the live costmap,
and M2's box was not marked in it. Every cycle here checks, before publishing:
  - the KNOWN zone coordinates from zones.py (all but the target)
  - lethal cells in the live costmap
  - the mat bounds on the footprint
  - a travel cap and a time cap
and a zero Twist goes out on every exit path including atexit, because only a
zero Twist stops this chassis - an action cancel has been observed not to.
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
HOME = TF['home_arena']

ROVER_R = 145.0
AIR = 45.0
# ROVER_R + 25, not + 60. The real constraint is the FOOTPRINT staying on
# the mat; the extra 60 mm was arbitrary and it refused a legal start - at
# x=192 the footprint edge is still 47 mm inside the carpet, yet the check
# reported -13 mm and would not move. Home itself only clears by 18 mm at
# +60, so that margin was about to block the normal start pose too.
MAT_KEEP = ROVER_R + 25.0
# --v and --w override these. 0.145 is NOT the chassis limit, it is what the
# duty headroom allows at DEFAULT_PWM 20: the differential is bounded by
#   diff <= min(MAX_PWM - base, base - FLOOR)
# and with base 20 against a floor of 15 that is only 5, so the inner wheel
# hits the pwm floor almost immediately. Raise the base and the differential
# available grows with it - at base 40 it is 25 - which is why this chassis
# steers HARDER when driven faster, not softer. The first swing from home
# curved at 0.19 lateral per forward and fell 54 mm short of clearing; this is
# the lever that was never pulled.
V = 0.227
WMAX = 0.145
KP = 0.9                  # course error (rad) -> w
HZ = 20.0
CRAB_LAT_PER_MM = 233.0/600.0     # measured
QBE = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                 history=HistoryPolicy.KEEP_LAST)
QTL = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                 history=HistoryPolicy.KEEP_LAST,
                 durability=DurabilityPolicy.TRANSIENT_LOCAL)


def wrap(a):
    return (a + math.pi) % (2*math.pi) - math.pi


class Swing(Node):
    def __init__(self):
        super().__init__('swing')
        self.pose = None
        self.grid = None
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 lambda m: setattr(self, 'pose', m), QBE)
        self.create_subscription(OccupancyGrid, '/local_costmap/costmap',
                                 lambda m: setattr(self, 'grid', m), QTL)

    def xy(self):
        if self.pose is None:
            return None
        p = self.pose.pose.position
        return (p.x, p.y)

    def hdg(self):
        if self.pose is None:
            return 0.0
        o = self.pose.pose.orientation
        return math.atan2(2.0*(o.w*o.z + o.x*o.y), 1.0 - 2.0*(o.y*o.y + o.z*o.z))

    def stop(self):
        z = Twist()
        for _ in range(15):
            self.pub.publish(z)
            time.sleep(0.02)

    def lethal(self):
        g = self.grid
        out = []
        if g is None:
            return out
        i = g.info
        for b in range(i.height):
            row = b*i.width
            for a in range(i.width):
                if g.data[row+a] >= 100:
                    mx = (i.origin.position.x + (a+0.5)*i.resolution)*1000.0
                    my = (i.origin.position.y + (b+0.5)*i.resolution)*1000.0
                    ox = CI*(mx-DX) - SI*(my-DY)
                    oy = SI*(mx-DX) + CI*(my-DY)
                    if 0 <= ox <= W_ARENA and 0 <= oy <= H_ARENA:
                        out.append((ox, oy))
        return out

    def margin(self, ax, ay, skip):
        """Worst clearance, mm, against known zones + costmap + mat edges."""
        worst, what = 1e9, 'clear'
        for k, v in ZONES.items():
            if k == skip:
                continue
            d = math.hypot(ax-v[0], ay-v[1]) - (v[2] + ROVER_R + AIR)
            if d < worst:
                worst, what = d, 'zone %s' % k
        for ox, oy in self.lethal():
            d = math.hypot(ax-ox, ay-oy) - (ROVER_R + AIR)
            if d < worst:
                worst, what = d, 'obstacle (%.0f,%.0f)' % (ox, oy)
        for nm, d in (('left', ax-MAT_KEEP), ('right', W_ARENA-MAT_KEEP-ax),
                      ('bottom', ay-MAT_KEEP), ('top', H_ARENA-MAT_KEEP-ay)):
            if d < worst:
                worst, what = d, '%s mat edge' % nm
        return worst, what


def main():
    go = '--go' in sys.argv
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    name = (args[0].upper() if args else 'M1')
    global V, WMAX
    for _k, _a in enumerate(sys.argv):
        if _a == '--v' and _k+1 < len(sys.argv):
            V = float(sys.argv[_k+1])
        if _a == '--w' and _k+1 < len(sys.argv):
            WMAX = float(sys.argv[_k+1])
    if name == 'HOME':
        tgt, zhalf = (float(HOME[0]), float(HOME[1])), 0.0
    elif name in ZONES:
        v = ZONES[name]
        tgt, zhalf = (float(v[0]), float(v[1])), float(v[2])
    else:
        print('  usage: swing.py <M1|M2|M3|HOME> [--go]')
        return 2
    standoff = 100.0 + ROVER_R + zhalf

    rclpy.init()
    n = Swing()
    ev = threading.Event()
    threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                     for _ in iter(lambda: not ev.is_set(), False)],
                     daemon=True).start()
    atexit.register(lambda: (n.stop(), ev.set()))
    t = time.time()+20
    while time.time() < t and (n.xy() is None or n.grid is None):
        time.sleep(0.1)
    if n.xy() is None or n.grid is None:
        print('  no pose or costmap - run ~/nav-up')
        return 1
    sx, sy = n.xy()
    gd = math.hypot(tgt[0]-sx, tgt[1]-sy)
    gx = tgt[0] + (sx-tgt[0])/gd*standoff
    gy = tgt[1] + (sy-tgt[1])/gd*standoff
    m0, w0 = n.margin(sx, sy, name)
    print('  SWING to %s (%.0f, %.0f), standoff %.0f -> goal (%.0f, %.0f)'
          % (name, tgt[0], tgt[1], standoff, gx, gy))
    print('  from (%.0f, %.0f); clearance now %+.0f mm (%s)' % (sx, sy, m0, w0))

    # Which obstacles sit in the corridor, and which way do we go round?
    ux, uy = (gx-sx)/max(gd, 1), (gy-sy)/max(gd, 1)
    block = None
    for ox, oy in n.lethal():
        # SKIP THE TARGET'S OWN CELLS. The target box is lethal in the costmap
        # too, and without this the rover treated M1 as an obstacle and curved
        # AWAY from where it was going - left, into the mat edge, 683 mm short.
        # The clearance check already exempts the target zone; blocker
        # detection has to exempt it as well.
        if math.hypot(ox-tgt[0], oy-tgt[1]) < zhalf + 220:
            continue
        along = (ox-sx)*ux + (oy-sy)*uy
        perp = (ox-sx)*(-uy) + (oy-sy)*ux
        # along must be genuinely AHEAD. At -100 a cell BEHIND the rover
        # counted as a blocker and it planned a curve around something it
        # had already passed.
        if 80 < along < gd and abs(perp) < ROVER_R + AIR + 60:
            if block is None or along < block[0]:
                block = (along, perp, ox, oy)
    if block:
        along, perp, ox, oy = block
        side = -1.0 if perp >= 0 else +1.0      # go the side it is NOT on
        print('  BLOCKER (%.0f, %.0f): %.0f mm ahead, %+.0f mm off the line'
              % (ox, oy, along, perp))
        lat = ROVER_R + AIR + 60 - abs(perp) + 120
        print('  curving %s; need %.0f mm of lateral shift, the crab gives %.0f mm/600 mm'
              % ('RIGHT' if side < 0 else 'LEFT', lat, CRAB_LAT_PER_MM*600))
        print('  so about %.0f mm of travel before it is clear' % (lat/CRAB_LAT_PER_MM))
    else:
        side = 0.0
        print('  nothing in the corridor - straight pursuit')
    if m0 < 0:
        print('  REFUSING: no clearance where it stands')
        ev.set()
        return 1
    if not go:
        print('  (dry run - add --go to drive)')
        ev.set()
        return 0

    tw = Twist()
    tw.linear.x = V
    px, py = sx, sy
    hist = [(sx, sy)]
    trav = 0.0
    t0 = time.time()
    phase = 1 if block else 2
    why = 'arrived'
    last = 0.0
    while True:
        q = n.xy()
        if q is None:
            why = 'lost the pose'
            break
        trav += math.hypot(q[0]-px, q[1]-py)
        px, py = q
        hist.append(q)
        if len(hist) > 30:        # 1.5 s at 20 Hz, about 450 mm
            hist.pop(0)
        err_goal = math.hypot(gx-q[0], gy-q[1])
        if err_goal < 70:
            why = 'arrived'
            break
        if trav > 3200:
            why = 'travel cap'
            break
        if time.time()-t0 > 60:
            why = 'time cap'
            break
        mg, wh = n.margin(q[0], q[1], name)
        if mg < 0:
            why = 'clearance lost: %s' % wh
            break
        # COURSE, not nose: the direction it is actually moving.
        course = None
        if len(hist) >= 4:
            dx = hist[-1][0]-hist[0][0]
            dy = hist[-1][1]-hist[0][1]
            if math.hypot(dx, dy) > 120:
                course = math.atan2(dy, dx)
        if phase == 1:
            # Hold the proven curve until the blocker is behind the lateral axis.
            bx, by = block[2], block[3]
            ahead = (bx-q[0])*math.cos(course if course is not None else n.hdg()) \
                + (by-q[1])*math.sin(course if course is not None else n.hdg())
            # require BOTH: behind along the course, AND far enough away.
            # Projection alone fired early when the course was wrong.
            if (ahead < -60 and course is not None
                    and math.hypot(bx-q[0], by-q[1]) > ROVER_R+AIR+120):
                phase = 2
                print('    past the blocker at (%.0f, %.0f) - converging on %s'
                      % (q[0], q[1], name))
            tw.angular.z = side*WMAX
        else:
            aim = math.atan2(gy-q[1], gx-q[0])
            e = wrap(aim - (course if course is not None else n.hdg()))
            tw.angular.z = max(-WMAX, min(WMAX, KP*e))
        n.pub.publish(tw)
        if time.time()-last > 1.0:
            last = time.time()
            print('    p%d (%6.0f,%6.0f) %5.0f mm to go  w %+.3f  clearance %+4.0f mm (%s)'
                  % (phase, q[0], q[1], err_goal, tw.angular.z, mg, wh))
        time.sleep(1.0/HZ)
    n.stop()
    time.sleep(0.5)
    q = n.xy() or (0, 0)
    print('  STOPPED (%s) at (%.0f, %.0f)' % (why, q[0], q[1]))
    print('  %.0f mm from the goal, %.0f mm from %s centre, path %.0f mm'
          % (math.hypot(gx-q[0], gy-q[1]), math.hypot(tgt[0]-q[0], tgt[1]-q[1]),
             name, trav))
    ev.set()
    return 0


if __name__ == '__main__':
    sys.exit(main())
