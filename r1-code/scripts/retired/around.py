#!/usr/bin/env python3
"""Turn FIRST, then drive past the obstacle. Works from anywhere, obstacle anywhere.

OPERATOR: "The robot should be able to operate from anywhere, and the obstacle
can be anywhere. There is so much space, so many options. Make it turn first,
then curve around it."

WHY THIS WORKS WHEN A SINGLE PLANNED PATH DOES NOT. Asking one Reeds-Shepp
path to pass an obstacle demands that the heading change WHILE passing it: on
this mat that is roughly a 0.64 m radius, and the chassis minimum is 1.70 m,
so the planner either reverses or finds nothing. But if the rover turns before
it sets off, the drive past the obstacle is a nearly STRAIGHT line, which needs
no curvature at all. The turning cost is paid once, standing in open mat where
there is room for it, instead of being demanded in the 0.5 m beside the box.

So each leg is planned by Nav2 and driven by RPP as usual, and each leg is
nearly straight - which is what makes it come out as 0 reversals and one fluid
motion.

HOW THE BYPASS IS CHOSEN, from the live costmap, no hard-coded geometry:
  1. Find the lethal clusters on the mat (the real obstacles), ignoring any
     cluster sitting on the target itself - that is the box being approached.
  2. Keep the clusters whose perpendicular distance to the direct line is less
     than the clearance the rover needs, and which lie between here and there.
  3. For the nearest such blocker, offset perpendicular to the line by
     (cluster half-width + rover radius + clearance) on BOTH sides, and keep
     the side whose waypoint is on the mat, on free cells, and has more room.
  4. Waypoint goes level with the obstacle, so leg 1 aims straight past it.
Nothing about M1/M2/M3 or the mat is assumed: an obstacle anywhere, from
anywhere, is handled by the same arithmetic.

THE TURN ITSELF is simply leg 1's goal heading. Nav2 plans it, and standing in
open mat it has the room to do it - a reversal HERE is a deliberate turn, not
a shuffle beside the box, and the operator asked for exactly that ordering.

GUARDS, all kept: every waypoint is checked on-mat with the footprint, against
free costmap cells, the legs refuse if the planner returns a path that leaves
the mat, and the wheels are zeroed on exit through atexit.
"""
import atexit
import json
import math
import os
import subprocess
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
W_ARENA, H_ARENA = TF['arena_mm']
HOME = TF['home_arena']

ROVER_R = 145.0        # measured: 290 mm wide
CLEAR = 110.0          # air we want beyond both radii
MAT_KEEP = ROVER_R + 60.0
PAST = 420.0           # how far beyond the obstacle leg 1 aims

QBE = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                 history=HistoryPolicy.KEEP_LAST)
QTL = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                 history=HistoryPolicy.KEEP_LAST,
                 durability=DurabilityPolicy.TRANSIENT_LOCAL)


def to_map(ax, ay):
    c, s = math.cos(TH), math.sin(TH)
    return (c*ax - s*ay + DX, s*ax + c*ay + DY)


def to_arena(mx, my):
    c, s = math.cos(-TH), math.sin(-TH)
    ux, uy = mx - DX, my - DY
    return (c*ux - s*uy, s*ux + c*uy)


class Eyes(Node):
    def __init__(self):
        super().__init__('around_eyes')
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
        for _ in range(14):
            self.pub.publish(z)
            time.sleep(0.02)

    def cost_at(self, ax, ay):
        """Published grid: 100 == lethal 254, -1 unknown. None if off-grid."""
        g = self.grid
        if g is None:
            return None
        mx, my = to_map(ax, ay)
        i = g.info
        a = int((mx/1000.0 - i.origin.position.x)/i.resolution)
        b = int((my/1000.0 - i.origin.position.y)/i.resolution)
        if not (0 <= a < i.width and 0 <= b < i.height):
            return None
        return g.data[b*i.width + a]

    def footprint_free(self, ax, ay):
        for k in range(24):
            t = k*15*math.pi/180.0
            v = self.cost_at(ax + ROVER_R*math.cos(t), ay + ROVER_R*math.sin(t))
            if v is None or v < 0 or v >= 99:
                return False
        c = self.cost_at(ax, ay)
        return c is not None and 0 <= c < 99

    def obstacles(self, skip_xy=None, skip_r=170.0):
        """Lethal on-mat cells, clustered. Anything on the target is skipped."""
        g = self.grid
        if g is None:
            return []
        i = g.info
        pts = []
        for b in range(i.height):
            row = b*i.width
            for a in range(i.width):
                if g.data[row+a] >= 99:
                    mx = (i.origin.position.x + (a+0.5)*i.resolution)*1000.0
                    my = (i.origin.position.y + (b+0.5)*i.resolution)*1000.0
                    ax, ay = to_arena(mx, my)
                    if not (0 <= ax <= W_ARENA and 0 <= ay <= H_ARENA):
                        continue
                    if skip_xy and math.hypot(ax-skip_xy[0], ay-skip_xy[1]) < skip_r:
                        continue
                    pts.append((ax, ay))
        # single-link clustering at 120 mm
        cl = []
        for p in pts:
            for c in cl:
                if any(math.hypot(p[0]-q[0], p[1]-q[1]) < 120.0 for q in c):
                    c.append(p)
                    break
            else:
                cl.append([p])
        out = []
        for c in cl:
            if len(c) < 2:
                continue
            xs = [q[0] for q in c]
            ys = [q[1] for q in c]
            cx, cy = sum(xs)/len(xs), sum(ys)/len(ys)
            half = max(max(xs)-min(xs), max(ys)-min(ys))/2.0 + 25.0
            out.append((cx, cy, half, len(c)))
        return out


def leg(target, goal_hdg_deg, label):
    """One Nav2 leg via goto.py - stock navigate_to_pose + RPP, with its guards."""
    cmd = ['python3', os.path.expanduser('~/goto.py'),
           '%.0f' % target[0], '%.0f' % target[1], '--heading', '%.1f' % goal_hdg_deg]
    print('    [%s] -> (%.0f, %.0f) facing %.0f deg' % (label, target[0], target[1], goal_hdg_deg))
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=420)
    for ln in r.stdout.splitlines():
        if any(k in ln for k in ('FINISHED', 'reversal', 'MAT BOUNDS', 'REJECT',
                                 'not accepted', 'no path', 'failed', 'halt')):
            print('      ' + ln.strip())
    return r.returncode == 0


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    go = '--go' in sys.argv
    if not args:
        print('  usage: around.py <M1|M2|M3|HOME|x y> [--go]')
        return 2
    name = args[0].upper()
    if name == 'HOME':
        tgt, zhalf = (float(HOME[0]), float(HOME[1])), 0.0
    elif name in ZONES:
        v = ZONES[name]
        tgt, zhalf = (float(v[0]), float(v[1])), float(v[2])
    elif len(args) >= 2:
        tgt, zhalf, name = (float(args[0]), float(args[1])), 0.0, 'point'
    else:
        print('  unknown target %r' % name)
        return 2

    rclpy.init()
    n = Eyes()
    ev = threading.Event()
    threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                     for _ in iter(lambda: not ev.is_set(), False)],
                     daemon=True).start()
    atexit.register(lambda: (n.stop(), ev.set()))

    t = time.time() + 20
    while time.time() < t and (n.xyh() is None or n.grid is None):
        time.sleep(0.1)
    p0 = n.xyh()
    if p0 is None or n.grid is None:
        print('  no pose or no costmap - is the stack up? (bash ~/nav-up)')
        return 1
    sx, sy, sh = p0

    # Goal: stand off the target by its half-width plus our radius plus air.
    standoff = CLEAR + ROVER_R + zhalf
    d0 = math.hypot(tgt[0]-sx, tgt[1]-sy)
    if standoff > 0 and d0 > standoff:
        gx = tgt[0] + (sx-tgt[0])/d0*standoff
        gy = tgt[1] + (sy-tgt[1])/d0*standoff
    else:
        gx, gy = tgt
    print('  TARGET %s (%.0f, %.0f), standing off %.0f mm -> goal (%.0f, %.0f)'
          % (name, tgt[0], tgt[1], standoff, gx, gy))
    print('  rover at (%.0f, %.0f) heading %.1f deg' % (sx, sy, sh))

    # Blockers: lethal clusters near the direct line, target itself excluded.
    vx, vy = gx-sx, gy-sy
    ln = math.hypot(vx, vy) or 1.0
    ux, uy = vx/ln, vy/ln
    blockers = []
    for cx, cy, half, cnt in n.obstacles(skip_xy=tgt, skip_r=zhalf+170.0):
        along = (cx-sx)*ux + (cy-sy)*uy
        perp = (cx-sx)*(-uy) + (cy-sy)*ux
        need = half + ROVER_R + CLEAR
        if -150 < along < ln+150 and abs(perp) < need:
            blockers.append((along, perp, cx, cy, half, need, cnt))
    blockers.sort()

    if not blockers:
        print('  nothing blocks the direct line - one leg')
        legs = [((gx, gy), math.degrees(math.atan2(uy, ux)))]
    else:
        along, perp, cx, cy, half, need, cnt = blockers[0]
        print('  BLOCKER at (%.0f, %.0f), %.0f mm half-width, %d cells'
              % (cx, cy, half, cnt))
        print('    %.0f mm along the line, %.0f mm off it; needs %.0f mm'
              % (along, perp, need))
        # Try both sides; keep the one that is on the mat, free, and roomier.
        best = None
        for sgn in (+1.0, -1.0):
            off = need + 40.0
            wx = cx + (-uy)*sgn*off
            wy = cy + (ux)*sgn*off
            ok_mat = (MAT_KEEP <= wx <= W_ARENA-MAT_KEEP
                      and MAT_KEEP <= wy <= H_ARENA-MAT_KEEP)
            ok_free = n.footprint_free(wx, wy) if ok_mat else False
            # room = distance from the waypoint to the nearest mat edge
            room = min(wx, W_ARENA-wx, wy, H_ARENA-wy) if ok_mat else -1
            side = 'left' if sgn > 0 else 'right'
            print('    %-5s waypoint (%.0f, %.0f)  on-mat %-3s free %-3s room %.0f mm'
                  % (side, wx, wy, 'yes' if ok_mat else 'NO',
                     'yes' if ok_free else 'NO', room))
            if ok_mat and ok_free and (best is None or room > best[0]):
                best = (room, wx, wy, side)
        if best is None:
            print('  NEITHER side has a clear waypoint - not driving')
            ev.set()
            return 1
        _, wx, wy, side = best
        print('  going %s of it' % side)
        # Leg 1 aims past the obstacle, so the drive beside it is straight.
        wx2 = wx + ux*PAST
        wy2 = wy + uy*PAST
        if not (MAT_KEEP <= wx2 <= W_ARENA-MAT_KEEP
                and MAT_KEEP <= wy2 <= H_ARENA-MAT_KEEP and n.footprint_free(wx2, wy2)):
            wx2, wy2 = wx, wy            # no room to run past; stop level with it
        hdg1 = math.degrees(math.atan2(wy2-sy, wx2-sx))
        hdg2 = math.degrees(math.atan2(gy-wy2, gx-wx2))
        print('  LEG 1  turn onto %.0f deg, drive to (%.0f, %.0f)  [past the obstacle]'
              % (hdg1, wx2, wy2))
        print('  LEG 2  turn onto %.0f deg, drive to (%.0f, %.0f)  [into the target]'
              % (hdg2, gx, gy))
        legs = [((wx2, wy2), hdg1), ((gx, gy), hdg2)]

    if not go:
        print('  (dry run - add --go to drive)')
        ev.set()
        return 0

    print('  --- driving ---')
    for k, (tp, hd) in enumerate(legs, 1):
        if not leg(tp, hd, 'leg %d' % k):
            print('  leg %d failed - stopping here, not attempting the rest' % k)
            n.stop()
            ev.set()
            return 1
    q = n.xyh() or (0, 0, 0)
    print('  DONE at (%.0f, %.0f) hdg %.1f  -  %.0f mm from the goal'
          % (q[0], q[1], q[2], math.hypot(gx-q[0], gy-q[1])))
    ev.set()
    return 0


if __name__ == '__main__':
    sys.exit(main())
