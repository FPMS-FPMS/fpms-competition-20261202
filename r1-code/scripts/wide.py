#!/usr/bin/env python3
"""A WIDE sweep to a zone, via an explicit waypoint out on the open mat.

OPERATOR, repeatedly: "it needs a wider curve", "NOT AT ALL WIDE ENOUGH".

They are right and no amount of controller tuning was ever going to fix it.
Smac optimises PATH LENGTH, so the shortest route past an obstacle hugs it -
by design. Clearance only ever entered as inflation, and raising inflation far
enough to force a wide detour also made the corridor too narrow to plan
through. The path shape has to be ASKED for, not tuned for.

So this hands Nav2 a route instead of a destination: one waypoint far out on
the open right-hand side of the mat, then the target. Nav2's own
navigate_through_poses action follows a sequence of poses, planning and
controlling each leg with the same Smac + pure pursuit already configured -
nothing hand-written, and the legs are gentle enough that the chassis turning
radius stops being the binding constraint.

THE WAYPOINT is placed from the live geometry, not hard-coded: it sits beside
the blocking obstacle, offset toward whichever side has more free mat, far
enough out that the rover passes with real clearance rather than inflation's
idea of it. The zones are excluded from the search so the target box and the
other markers are never treated as the obstacle to avoid, and the waypoint is
rejected unless the footprint fits there with margin.
"""
import json
import math
import os
import sys
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateThroughPoses
from nav_msgs.msg import OccupancyGrid

sys.path.insert(0, '/home/ubuntu/ros2_ws/src/fpms_rover1')
from fpms_rover1.zones import ZONES

TF = json.load(open(os.path.expanduser('~/.fpms_arena_tf.json')))
DX, DY = TF['dx_mm'], TF['dy_mm']
TH = math.radians(TF['theta_deg'])
W_ARENA, H_ARENA = TF['arena_mm']

ROVER_R = 145.0
AIR = 60.0
MAT_KEEP = ROVER_R + 30.0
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


class Wide(Node):
    def __init__(self):
        super().__init__('wide_sweep')
        self.ap = None
        self.grid = None
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 lambda m: setattr(self, 'ap', m), QBE)
        self.create_subscription(OccupancyGrid, '/local_costmap/costmap',
                                 lambda m: setattr(self, 'grid', m), QTL)
        self.ac = ActionClient(self, NavigateThroughPoses, 'navigate_through_poses')

    def arena(self):
        if self.ap is None:
            return None
        p = self.ap.pose.position
        o = self.ap.pose.orientation
        return (p.x, p.y, math.atan2(2*(o.w*o.z + o.x*o.y),
                                     1 - 2*(o.y*o.y + o.z*o.z)))

    def obstacles(self, skip):
        """Lethal on-mat clusters, with every KNOWN zone excluded."""
        g = self.grid
        if g is None:
            return []
        i = g.info
        pts = []
        for b in range(i.height):
            row = b*i.width
            for a in range(i.width):
                if g.data[row+a] >= 100:   # LETHAL only; 99 is the
                    # inscribed halo, which inflated the obstacle to a
                    # 658 mm blob and swallowed the whole mat
                    mx = (i.origin.position.x + (a+0.5)*i.resolution)*1000.0
                    my = (i.origin.position.y + (b+0.5)*i.resolution)*1000.0
                    ax, ay = to_arena(mx, my)
                    if not (70 <= ax <= W_ARENA-70 and 70 <= ay <= H_ARENA-70):
                        continue
                    if any(math.hypot(ax-v[0], ay-v[1]) < v[2] + 200
                           for v in ZONES.values()):
                        continue
                    pts.append((ax, ay))
        # 70 mm linkage, not 130: at 130 the operator's obstacle, the mat-edge
        # returns and the room beyond all single-linked into ONE cluster of
        # 658 mm half-width, and nothing on the mat then reads as free.
        cl = []
        for p in pts:
            for c in cl:
                if any(math.hypot(p[0]-q[0], p[1]-q[1]) < 70 for q in c):
                    c.append(p)
                    break
            else:
                cl.append([p])
        out = []
        for c in cl:
            if len(c) < 3:
                continue
            xs = [q[0] for q in c]
            ys = [q[1] for q in c]
            half = max(max(xs)-min(xs), max(ys)-min(ys))/2.0 + 25.0
            # anything this big is a wall or the room, not an object on the mat
            if half > 320.0:
                continue
            out.append((sum(xs)/len(xs), sum(ys)/len(ys), half, len(c)))
        return out

    def free(self, ax, ay, skip):
        if not (MAT_KEEP <= ax <= W_ARENA-MAT_KEEP
                and MAT_KEEP <= ay <= H_ARENA-MAT_KEEP):
            return False
        for k, v in ZONES.items():
            if math.hypot(ax-v[0], ay-v[1]) < v[2] + ROVER_R + AIR:
                return False
        for ox, oy, half, _ in self.obstacles(skip):
            if math.hypot(ax-ox, ay-oy) < half + ROVER_R + AIR:
                return False
        return True


def main():
    go = '--go' in sys.argv
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    name = (args[0].upper() if args else 'M1')
    if name not in ZONES:
        print('  usage: wide.py <M1|M2|M3> [--go] [--out <mm>]')
        return 2
    v = ZONES[name]
    tgt = (float(v[0]), float(v[1]))
    standoff = 100.0 + ROVER_R + float(v[2])
    extra = 0.0
    for k, a in enumerate(sys.argv):
        if a == '--out' and k+1 < len(sys.argv):
            extra = float(sys.argv[k+1])

    rclpy.init()
    n = Wide()
    ev = threading.Event()
    threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                     for _ in iter(lambda: not ev.is_set(), False)],
                     daemon=True).start()
    t = time.time()+20
    while time.time() < t and (n.arena() is None or n.grid is None):
        time.sleep(0.1)
    a0 = n.arena()
    if a0 is None or n.grid is None:
        print('  no pose or costmap - bash ~/nav-up')
        return 1
    sx, sy, _ = a0
    d0 = math.hypot(tgt[0]-sx, tgt[1]-sy)
    ux, uy = (tgt[0]-sx)/d0, (tgt[1]-sy)/d0
    gx, gy = tgt[0] - ux*standoff, tgt[1] - uy*standoff
    print('  WIDE SWEEP to %s' % name)
    print('    rover (%.0f, %.0f)  goal (%.0f, %.0f)' % (sx, sy, gx, gy))

    obs = n.obstacles(name)
    block = None
    for ox, oy, half, cnt in obs:
        along = (ox-sx)*ux + (oy-sy)*uy
        perp = (ox-sx)*(-uy) + (oy-sy)*ux
        if 60 < along < d0 and abs(perp) < half + ROVER_R + AIR + 80:
            if block is None or along < block[0]:
                block = (along, perp, ox, oy, half)
    waypoints = []
    if block is None:
        print('    nothing blocking - going direct')
    else:
        along, perp, ox, oy, half = block
        print('    blocker (%.0f, %.0f) half %.0f, %.0f mm ahead, %+.0f off the line'
              % (ox, oy, half, along, perp))
        best = None
        for sgn in (+1.0, -1.0):
            for push in (600.0, 520.0, 440.0, 360.0, 280.0, 200.0,
                         120.0, 60.0, 0.0):
                # start from the LARGEST push and keep the first that fits,
                # so the sweep is as wide as the mat permits
                off = half + ROVER_R + AIR + 120.0 + extra + push
                wx = ox + (-uy)*sgn*off
                wy = oy + (ux)*sgn*off
                if not n.free(wx, wy, name):
                    continue
                # heading change demanded by each leg, against what a
                # forward-only arc can give over that leg's length at the
                # planner's minimum radius (1.3 m): turn <= length / R.
                b1 = math.atan2(wy-sy, wx-sx)
                b2 = math.atan2(gy-wy, gx-wx)
                l1 = math.hypot(wx-sx, wy-sy)
                l2 = math.hypot(gx-wx, gy-wy)
                t1 = abs((b1 - a0[2] + math.pi) % (2*math.pi) - math.pi)
                t2 = abs((b2 - b1 + math.pi) % (2*math.pi) - math.pi)
                if t1 > l1/1000.0 or t2 > l2/1000.0:
                    continue
                room = min(wx, W_ARENA-wx)
                if best is None or off > best[0]:
                    best = (off, wx, wy, 'left' if sgn > 0 else 'right', room)
        if best is None:
            print('    no clear waypoint either side - cannot sweep')
            ev.set()
            return 1
        off, wx, wy, side, room = best
        print('    waypoint (%.0f, %.0f) - %s of it, %.0f mm clear of the obstacle'
              % (wx, wy, side, off))
        waypoints.append((wx, wy))
    waypoints.append((gx, gy))

    if not go:
        print('    route: ' + ' -> '.join('(%.0f, %.0f)' % w for w in waypoints))
        print('    (dry run - add --go to drive)')
        ev.set()
        return 0

    if not n.ac.wait_for_server(timeout_sec=20.0):
        print('    no navigate_through_poses server - bash ~/nav-up')
        ev.set()
        return 1
    goal = NavigateThroughPoses.Goal()
    for i, (wx, wy) in enumerate(waypoints):
        prev = (sx, sy) if i == 0 else waypoints[i-1]
        yaw = math.atan2(wy-prev[1], wx-prev[0])      # the TRAVEL direction in
        if i == len(waypoints)-1:                     # at the target, face it
            yaw = math.atan2(uy, ux)
        mx, my = to_map(wx, wy)
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.pose.position.x = mx/1000.0
        ps.pose.position.y = my/1000.0
        gyaw = yaw + TH
        ps.pose.orientation.z = math.sin(gyaw/2.0)
        ps.pose.orientation.w = math.cos(gyaw/2.0)
        goal.poses.append(ps)
    print('    route: ' + ' -> '.join('(%.0f, %.0f)' % w for w in waypoints))
    fut = n.ac.send_goal_async(goal)
    t = time.time()+40
    while not fut.done() and time.time() < t:
        time.sleep(0.05)
    if not fut.done() or not fut.result().accepted:
        print('    goal not accepted')
        ev.set()
        return 1
    rf = fut.result().get_result_async()
    t0, last = time.time(), 0.0
    while not rf.done():
        if time.time()-t0 > 150:
            print('    timeout')
            break
        q = n.arena()
        if q and time.time()-last > 2.0:
            last = time.time()
            print('      (%6.0f,%6.0f) %5.0f mm from the goal'
                  % (q[0], q[1], math.hypot(gx-q[0], gy-q[1])))
        time.sleep(0.1)
    q = n.arena() or (0, 0, 0)
    st = None
    try:
        st = rf.result().status
    except Exception:
        pass
    print('    FINISHED at (%.0f, %.0f), %.0f mm from the goal  [%s]'
          % (q[0], q[1], math.hypot(gx-q[0], gy-q[1]),
             {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}.get(st, st)))
    ev.set()
    return 0


if __name__ == '__main__':
    sys.exit(main())
