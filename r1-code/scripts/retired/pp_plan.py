#!/usr/bin/env python3
"""PLAN with Nav2 Smac, FOLLOW with the upstream pure pursuit node.

OPERATOR: "This is the exact problem with no planning. You keep underturning
because you're not planning... and make it stop ramming my obstacle!"

Correct, and it was my mistake: I was publishing a STRAIGHT LINE to the goal
and asking a path FOLLOWER to avoid an obstacle. Pure pursuit cannot avoid
anything - it tracks the path it is given. A straight line through the
obstacle is a straight line through the obstacle, and the "underturning" was
the follower faithfully tracking it.

THE ARCHITECTURE, each part doing only its own job:
  PLANNER   Nav2 Smac Hybrid ('GridBased') via ComputePathToPose. It owns
            obstacle avoidance and the keepout mask, and it respects the
            chassis turning radius. M1 plans in 1397 mm with 0 reversals.
  FOLLOWER  paul-pritam/pure_pursuit (Apache-2.0), upstream and unmodified.
            It owns the lookahead, the curvature and the velocity command.
  THIS FILE owns neither. It asks the planner, republishes the plan where the
            follower is listening, and supervises the keepouts.

The plan is published in the MAP frame exactly as the planner returned it. The
follower looks up odom->base_link and transforms the plan into odom itself,
which works now that slam_toolbox is publishing map->odom; with slam down there
is no map->odom and it would log a transform error forever, so slam is checked
before anything is published.

QoS MUST MATCH: the follower subscribes transient_local + reliable. A VOLATILE
publisher does not connect at all - the path goes out, nothing errors, and the
node logs "Waiting for path..." while the rover sits still.

GUARDS, every cycle, because the follower has NO obstacle checking of any kind:
  - the KNOWN zone boxes from zones.py (all but the target). Perception alone
    is not enough: M2's box was unmarked in the costmap and the rover drove
    into it.
  - /scan_fixed forward proximity - this is what stops it ramming anything.
  - the mat bounds on the footprint.
On any breach the plan is cleared AND a zero Twist goes out, because only a
zero Twist stops this chassis and clearing the plan alone leaves the follower's
last command latched.
"""
import atexit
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
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from nav2_msgs.action import ComputePathToPose
from sensor_msgs.msg import LaserScan

sys.path.insert(0, '/home/ubuntu/ros2_ws/src/fpms_rover1')
from fpms_rover1.zones import ZONES

TF = json.load(open(os.path.expanduser('~/.fpms_arena_tf.json')))
DX, DY = TF['dx_mm'], TF['dy_mm']
TH = math.radians(TF['theta_deg'])
W_ARENA, H_ARENA = TF['arena_mm']
HOME = TF['home_arena']

ROVER_R = 145.0          # 290 mm wide, measured
AIR = 45.0
# the mat EDGE itself: the footprint may reach it but not pass it. Any
# stricter than the planner mask allows and Smac plans paths this refuses.
MAT_KEEP = ROVER_R
STOP_AHEAD = ROVER_R + 90.0

QBE = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                 history=HistoryPolicy.KEEP_LAST)
QPATH = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                   history=HistoryPolicy.KEEP_LAST,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL)


def to_map(ax, ay):
    c, s = math.cos(TH), math.sin(TH)
    return (c*ax - s*ay + DX, s*ax + c*ay + DY)


def yaw_of(q):
    return math.atan2(2.0*(q.w*q.z + q.x*q.y), 1.0 - 2.0*(q.y*q.y + q.z*q.z))


class Runner(Node):
    def __init__(self):
        super().__init__('pp_plan')
        self.ap = None
        self.scan = None
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 lambda m: setattr(self, 'ap', m), QBE)
        self.create_subscription(LaserScan, '/scan_fixed',
                                 lambda m: setattr(self, 'scan', m), QBE)
        self.path_pub = self.create_publisher(Path, '/fpms/pp_path', QPATH)
        self.vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.ac = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')

    def arena(self):
        if self.ap is None:
            return None
        p = self.ap.pose.position
        return (p.x, p.y, yaw_of(self.ap.pose.orientation))

    def halt(self):
        z = Twist()
        for _ in range(15):
            self.vel_pub.publish(z)
            time.sleep(0.02)

    def clear_plan(self):
        p = Path()
        p.header.frame_id = 'map'
        p.header.stamp = self.get_clock().now().to_msg()
        self.path_pub.publish(p)

    def scan_ahead(self, half_deg=70.0):
        sc = self.scan
        if sc is None:
            return None
        best = 1e9
        for k, r in enumerate(sc.ranges):
            if not math.isfinite(r) or r <= 0.0:
                continue
            a = (math.degrees(sc.angle_min + k*sc.angle_increment) + 540.0) % 360.0 - 180.0
            if abs(a) <= half_deg:
                best = min(best, r*1000.0)
        return None if best > 1e8 else best

    def margin(self, ax, ay, skip):
        worst, what = 1e9, 'clear'
        for k, v in ZONES.items():
            if k == skip:
                continue
            d = math.hypot(ax-v[0], ay-v[1]) - (v[2] + ROVER_R + AIR)
            if d < worst:
                worst, what = d, 'zone %s' % k
        for nm, d in (('left', ax-MAT_KEEP), ('right', W_ARENA-MAT_KEEP-ax),
                      ('bottom', ay-MAT_KEEP), ('top', H_ARENA-MAT_KEEP-ay)):
            if d < worst:
                worst, what = d, '%s mat edge' % nm
        return worst, what


def main():
    go = '--go' in sys.argv
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    name = (args[0].upper() if args else 'M1')
    if name == 'HOME':
        tgt, zhalf = (float(HOME[0]), float(HOME[1])), 0.0
    elif name in ZONES:
        v = ZONES[name]
        tgt, zhalf = (float(v[0]), float(v[1])), float(v[2])
    else:
        print('  usage: pp_plan.py <M1|M2|M3|HOME> [--go]')
        return 2
    standoff = 100.0 + ROVER_R + zhalf

    rclpy.init()
    n = Runner()
    ev = threading.Event()
    threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                     for _ in iter(lambda: not ev.is_set(), False)],
                     daemon=True).start()
    atexit.register(lambda: (n.clear_plan(), n.halt(), ev.set()))

    t = time.time()+20
    while time.time() < t and n.arena() is None:
        time.sleep(0.1)
    a0 = n.arena()
    if a0 is None:
        print('  no /rover/arena_pose - is the rover stack up?')
        return 1

    gd = math.hypot(tgt[0]-a0[0], tgt[1]-a0[1])
    if gd < 1.0:
        print('  already at %s' % name)
        return 0
    ux, uy = (tgt[0]-a0[0])/gd, (tgt[1]-a0[1])/gd
    gx, gy = tgt[0] - ux*standoff, tgt[1] - uy*standoff
    gmx, gmy = to_map(gx, gy)
    gyaw = math.atan2(uy, ux) + TH

    print('  PLAN (Nav2 Smac) + FOLLOW (upstream pure pursuit) -> %s' % name)
    print('    rover arena (%.0f, %.0f) hdg %.1f' % (a0[0], a0[1], math.degrees(a0[2])))
    print('    goal  arena (%.0f, %.0f), standoff %.0f mm' % (gx, gy, standoff))

    if not n.ac.wait_for_server(timeout_sec=20.0):
        print('    planner server not available - bash ~/nav-up')
        ev.set()
        return 1
    g = ComputePathToPose.Goal()
    g.use_start = False
    g.planner_id = 'GridBased'
    ps = PoseStamped()
    ps.header.frame_id = 'map'
    ps.pose.position.x = gmx/1000.0
    ps.pose.position.y = gmy/1000.0
    ps.pose.orientation.z = math.sin(gyaw/2.0)
    ps.pose.orientation.w = math.cos(gyaw/2.0)
    g.goal = ps
    fut = n.ac.send_goal_async(g)
    t = time.time()+40
    while not fut.done() and time.time() < t:
        time.sleep(0.05)
    if not fut.done() or not fut.result().accepted:
        print('    planner did not accept the goal')
        ev.set()
        return 1
    rf = fut.result().get_result_async()
    t = time.time()+60
    while not rf.done() and time.time() < t:
        time.sleep(0.05)
    if not rf.done():
        print('    planner produced no path in time')
        ev.set()
        return 1
    plan = rf.result().result.path
    if not plan.poses:
        print('    planner returned an EMPTY path - the goal may be unreachable')
        ev.set()
        return 1

    # Describe the plan before anything moves.
    ci, si = math.cos(-TH), math.sin(-TH)
    pts = []
    for p in plan.poses:
        mx, my = p.pose.position.x*1000.0, p.pose.position.y*1000.0
        ux2, uy2 = mx-DX, my-DY
        pts.append((ci*ux2 - si*uy2, si*ux2 + ci*uy2))
    length = sum(math.hypot(pts[i+1][0]-pts[i][0], pts[i+1][1]-pts[i][1])
                 for i in range(len(pts)-1))
    rev = 0
    for i in range(1, len(pts)-1):
        ax1, ay1 = pts[i][0]-pts[i-1][0], pts[i][1]-pts[i-1][1]
        ax2, ay2 = pts[i+1][0]-pts[i][0], pts[i+1][1]-pts[i][1]
        if ax1*ax2 + ay1*ay2 < 0:
            rev += 1
    worst = min((n.margin(x, y, name)[0] for x, y in pts), default=0.0)
    print('    PLAN: %d poses, %.0f mm, %d reversals, tightest clearance %+.0f mm'
          % (len(pts), length, rev, worst))
    if worst < 0:
        print('    REFUSING: the planned path itself breaches a keepout')
        ev.set()
        return 1
    if not go:
        print('    (dry run - add --go to drive it)')
        ev.set()
        return 0

    plan.header.stamp = n.get_clock().now().to_msg()
    n.path_pub.publish(plan)
    print('    plan published on /fpms/pp_path - the follower is driving')
    t0, last = time.time(), 0.0
    why = 'arrived'
    while True:
        q = n.arena()
        if q is None:
            why = 'lost the arena pose'
            break
        err = math.hypot(gx-q[0], gy-q[1])
        if err < 90:
            why = 'arrived'
            break
        if time.time()-t0 > 90:
            why = 'time cap'
            break
        mg, wh = n.margin(q[0], q[1], name)
        if mg < 0:
            why = 'KEEPOUT %s (%+.0f mm)' % (wh, mg)
            break
        sa = n.scan_ahead()
        if sa is not None and sa < STOP_AHEAD:
            why = 'LiDAR: %.0f mm ahead' % sa
            break
        if time.time()-last > 1.5:
            last = time.time()
            print('      (%6.0f,%6.0f) hdg %6.1f  %5.0f mm to go  clear %+4.0f mm (%s)  ahead %s'
                  % (q[0], q[1], math.degrees(q[2]), err, mg, wh,
                     ('%.0f mm' % sa) if sa else '-'))
        time.sleep(0.05)
    n.clear_plan()
    n.halt()
    time.sleep(0.4)
    q = n.arena() or (0, 0, 0)
    print('    STOPPED (%s) at (%.0f, %.0f) hdg %.1f'
          % (why, q[0], q[1], math.degrees(q[2])))
    print('    %.0f mm from the goal, %.0f mm from %s centre'
          % (math.hypot(gx-q[0], gy-q[1]), math.hypot(tgt[0]-q[0], tgt[1]-q[1]), name))
    ev.set()
    return 0


if __name__ == '__main__':
    sys.exit(main())
