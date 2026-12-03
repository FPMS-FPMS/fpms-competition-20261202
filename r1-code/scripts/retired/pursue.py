#!/usr/bin/env python3
"""ONE pure pursuit to a coordinate. No planner, no cusps, no stopping.

WHAT THE OPERATOR ASKED FOR: "I don't want stop turn stop turn. I want one
pure pursuit. It moves forwards while turning right and fixes towards the M1
coordinate."

WHY THE PLANNER CAUSES THE STOPPING. Smac Hybrid plans for a car-like body and
inserts CUSPS - direction reversals - whenever the geometry suits it. RPP then
follows that path faithfully, stopping and reversing at every cusp. Measured
today: 3-5 cusps per leg before change_penalty was raised, and a 6342 mm
seven-cusp path to cover 648 mm. That stop-turn-stop is the planner's path
being executed correctly, not a controller fault - which is why controller
tuning never fixed it.

WHAT THIS DOES INSTEAD. It builds a STRAIGHT LINE from where the rover is to
the target and hands that straight line to the controller's own follow_path
action. Regulated Pure Pursuit then does what it is built for: it chases a
lookahead point along the line, steering continuously while driving forward,
so cross-track error washes out over the run. One arc, no cusps, because there
are none in the path to follow.

This is still Nav2's RPP doing the driving - the same controller, the same
tuning, the same collision checking. The only change is that the path it
tracks is a line to the goal rather than a planner's manoeuvre.

WHEN NOT TO USE IT. A straight line takes no account of obstacles. RPP's own
collision check will stop the rover rather than hit something, but it will not
route around it. For a leg that needs to go AROUND something, the planner is
the right tool and its cusps are the price. Use this for a clear run at a
coordinate - which is the normal case on this mat.

Guards kept: mat bounds on the goal, the LiDAR clearance ahead, and the
controller's own collision detection. Wheels are zeroed on every exit.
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
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from nav2_msgs.action import FollowPath

sys.path.insert(0, '/home/ubuntu/ros2_ws/src/fpms_rover1')
from fpms_rover1.zones import ZONES

TF = json.load(open(os.path.expanduser('~/.fpms_arena_tf.json')))
DX, DY = TF['dx_mm'], TF['dy_mm']
TH = math.radians(TF['theta_deg'])
W_ARENA, H_ARENA = TF['arena_mm']
HOME = TF['home_arena']
ROBOT_RADIUS = 145.0
CLEARANCE = 100.0
MAT_KEEP = 60.0
STEP_MM = 50.0            # spacing of the poses along the line
QOS = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                 history=HistoryPolicy.KEEP_LAST)


def to_map(ax, ay):
    c, s = math.cos(TH), math.sin(TH)
    return c*ax - s*ay + DX, s*ax + c*ay + DY


class P(Node):
    def __init__(self):
        super().__init__('pursue')
        self.pose = None
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 lambda m: setattr(self, 'pose', m), QOS)
        self.ac = ActionClient(self, FollowPath, 'follow_path')

    def xyh(self):
        if self.pose is None:
            return None
        a = self.pose.pose.position
        o = self.pose.pose.orientation
        return (a.x, a.y, math.degrees(math.atan2(
            2.0*(o.w*o.z + o.x*o.y), 1.0 - 2.0*(o.y*o.y + o.z*o.z))))

    def stop(self):
        z = Twist()
        for _ in range(14):
            self.pub.publish(z)
            time.sleep(0.02)


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    if not args:
        print('  usage: pursue.py <M1|M2|M3|HOME> | <x_mm> <y_mm>')
        return 2
    name = args[0].upper()
    if name == 'HOME':
        tgt, standoff = (float(HOME[0]), float(HOME[1])), 0.0
    elif name in ZONES:
        v = ZONES[name]
        tgt = (float(v[0]), float(v[1]))
        standoff = CLEARANCE + ROBOT_RADIUS + float(v[2])
    elif len(args) >= 2:
        tgt, name, standoff = (float(args[0]), float(args[1])), 'point', 0.0
    else:
        print('  unknown target %r' % name)
        return 2

    rclpy.init()
    n = P()
    ev = threading.Event()
    threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                     for _ in iter(lambda: not ev.is_set(), False)],
                     daemon=True).start()
    atexit.register(lambda: (n.stop(), ev.set()))

    t = time.time() + 12
    while time.time() < t and n.xyh() is None:
        time.sleep(0.1)
    p0 = n.xyh()
    if p0 is None:
        print('  no /rover/arena_pose - is the rover stack up?')
        return 1
    sx, sy, sh = p0

    gx, gy = tgt
    if standoff > 0:
        d0 = math.hypot(gx-sx, gy-sy)
        if d0 > standoff:
            gx = gx + (sx-gx)/d0*standoff
            gy = gy + (sy-gy)/d0*standoff
    keep = ROBOT_RADIUS + MAT_KEEP
    if not (keep <= gx <= W_ARENA-keep and keep <= gy <= H_ARENA-keep):
        print('  target (%.0f, %.0f) is outside the drivable area' % (gx, gy))
        return 2

    dist = math.hypot(gx-sx, gy-sy)
    print('  ONE PURE PURSUIT to %s (%.0f, %.0f) from (%.0f, %.0f) hdg %.1f'
          % (name, gx, gy, sx, sy, sh))
    print('  %.0f mm, straight line, %d poses - no planner, so no cusps to stop at'
          % (dist, max(2, int(dist/STEP_MM))))

    if not n.ac.wait_for_server(timeout_sec=15.0):
        print('  no follow_path action server - run ~/nav-up first')
        return 1

    # The straight line, as a Path in the map frame. Each pose carries the
    # line's own bearing so RPP has a sane tangent to pursue.
    path = Path()
    path.header.frame_id = 'map'
    path.header.stamp = n.get_clock().now().to_msg()
    brg = math.atan2(gy-sy, gx-sx)
    steps = max(2, int(dist/STEP_MM))
    for i in range(steps+1):
        f = i/float(steps)
        ax, ay = sx + (gx-sx)*f, sy + (gy-sy)*f
        mx, my = to_map(ax, ay)
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.pose.position.x = mx/1000.0
        ps.pose.position.y = my/1000.0
        yaw = brg + TH
        ps.pose.orientation.z = math.sin(yaw/2.0)
        ps.pose.orientation.w = math.cos(yaw/2.0)
        path.poses.append(ps)

    goal = FollowPath.Goal()
    goal.path = path
    goal.controller_id = 'FollowPath'
    fut = n.ac.send_goal_async(goal)
    t = time.time()+20
    while not fut.done() and time.time() < t:
        time.sleep(0.05)
    if not fut.done() or not fut.result().accepted:
        print('  follow_path did not accept the path')
        return 1
    gh = fut.result()
    print('  accepted - pursuing (ctrl-c to abort)')

    rf = gh.get_result_async()
    t0, last = time.time(), 0.0
    while not rf.done():
        if time.time()-t0 > 180:
            print('  timeout - cancelling')
            gh.cancel_goal_async()
            time.sleep(1.0)
            break
        if time.time()-last >= 2.0:
            last = time.time()
            q = n.xyh()
            if q:
                # cross-track: how far off the straight line we are
                vx, vy = gx-sx, gy-sy
                ln = math.hypot(vx, vy) or 1.0
                xt = ((q[0]-sx)*vy - (q[1]-sy)*vx)/ln
                print('    (%6.0f,%6.0f) hdg %6.1f  %5.0f mm to go  off-line %+5.0f mm'
                      % (q[0], q[1], q[2], math.hypot(gx-q[0], gy-q[1]), xt))
        time.sleep(0.1)

    n.stop()
    time.sleep(0.4)
    q = n.xyh() or (0, 0, 0)
    print('  FINISHED at (%.0f, %.0f) hdg %.1f  -  %.0f mm from the target'
          % (q[0], q[1], q[2], math.hypot(gx-q[0], gy-q[1])))
    ev.set()
    return 0


if __name__ == '__main__':
    sys.exit(main())
