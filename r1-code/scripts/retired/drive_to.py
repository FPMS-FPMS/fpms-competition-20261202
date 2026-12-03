#!/usr/bin/env python3
"""Pure pursuit to a point, continuously, in one fluid motion. No stopping.

WHY NOT THE PLANNER. Nav2's Smac planner assumes a car that changes heading
only by arcing, and this chassis needs a 1.67 m radius at its working speed.
On a 1.30 x 1.95 m mat that gave absurd plans - from 420 mm away from home it
produced a 4562 mm path with ELEVEN cusps, and RPP dithered at every one. It
also declared plainly reachable points unreachable, because the arc needed
does not fit on the mat.

WHY PREDICTIVE. Measured on this chassis: steering right makes the body
rotate right but TRANSLATE LEFT first - 600 mm forward came with 229 mm
sideways and only 0.6 deg of rotation. The lateral response is inverted in
the short term and correct only later, so a purely reactive controller is
fooled by the slide and fights itself. The path-tracking literature is
consistent on the remedy: predict where the vehicle WILL be over a short
horizon and steer on that. One comparative study measured 81% less lateral
deviation moving from a 0.6 s to a 1.4 s horizon. Tesla publishes nothing
about its own lateral control, so this follows the published MPC/pure-pursuit
work rather than anything Tesla-specific.

HOW IT STEERS
  - A pure-pursuit CARROT sits LOOKAHEAD_MM ahead along the line from the
    rover's projection onto the goal line, so the steer command is smooth and
    bounded rather than snapping at a distant goal.
  - The error is evaluated at the PREDICTED pose HORIZON_S ahead, including
    the measured crab, so the initial sideways slide does not invert the
    feedback.
  - Direction (forward/reverse) carries HYSTERESIS. Brockett's theorem says a
    nonholonomic vehicle cannot be stabilised to a point by smooth static
    feedback, so the non-smooth element has to exist somewhere; here it is
    this discrete choice, and the hysteresis stops the sign flipping tick to
    tick, which is what made the rover shudder under RPP.
  - We need POSITION only - every zone has yaw_goal_tolerance 3.14 - which is
    what makes continuous feedback viable at all.

NO STOPPING. The mat edge is handled by STEERING, not halting: a repulsive
term grows as the footprint nears the boundary and curves the rover away. It
only halts for a genuine hard limit, a real obstacle, arrival, or a timeout.

WHAT THE HARDWARE ALLOWS, measured:
  base_pwm = (v / 0.30) * 35, both wheels must clear an 18 pwm floor, and the
  inner wheel sets the turn limit: at 0.22 m/s, |w| <= 0.103 rad/s. Asking for
  more makes drive_node inflate the duty and the rover lurches, so steering
  authority is deliberately small and correction happens over distance.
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
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped, Twist
from sensor_msgs.msg import LaserScan

TF_F = os.path.expanduser('~/.fpms_arena_tf.json')
ZONES_F = os.path.expanduser('~/.fpms_zones.json')

SPEED = 0.22
SLOW_SPEED = 0.175          # still above the 0.155 floor
SLOW_MM = 300.0
W_MAX = 0.100               # what the inner wheel can clear at SPEED
K_STEER = 1.10              # rad/s per rad of predicted bearing error
LOOKAHEAD_MM = 420.0        # pure-pursuit carrot
HORIZON_S = 1.2             # predict this far ahead (longer = less deviation)
CRAB = 0.38                 # measured: sideways slide per unit of turn command
TOL_MM = 45.0
FLIP_DEG = 115.0
TIME_CAP_S = 120.0
STALL_S = 10.0
STALL_MM = 25.0
ROBOT_RADIUS = 120.0
EDGE_SOFT = 150.0           # start steering away this far inside the limit
EDGE_HARD = 25.0            # below this, stop - a real limit, not a nudge
K_EDGE = 0.085              # rad/s per unit of normalised edge incursion
BODY_MM = 170.0
CLEAR_MM = 250.0

TF = json.load(open(TF_F))
DX, DY = TF['dx_mm'], TF['dy_mm']
TH = math.radians(TF['theta_deg'])
W_ARENA, H_ARENA = TF['arena_mm']
LASER_YAW = math.radians(TF.get('laser_yaw_deg', 0.0))
QOS = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                 history=HistoryPolicy.KEEP_LAST)


def norm180(a):
    return (a + 540.0) % 360.0 - 180.0


class Driver(Node):
    def __init__(self):
        super().__init__('drive_to')
        self.pose = None
        self.scan = None
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(PoseStamped, '/rover/arena_pose', self._p, QOS)
        self.create_subscription(LaserScan, '/scan_fixed', self._s, QOS)

    def _p(self, m):
        self.pose = m

    def _s(self, m):
        self.scan = m

    def xyh(self):
        if self.pose is None:
            return None
        a = self.pose.pose.position
        o = self.pose.pose.orientation
        h = math.atan2(2.0*(o.w*o.z + o.x*o.y), 1.0 - 2.0*(o.y*o.y + o.z*o.z))
        return a.x, a.y, math.degrees(h)

    def clearance(self, forward=True):
        s = self.scan
        if s is None:
            return None
        best = None
        centre = 0.0 if forward else 180.0
        for i, r in enumerate(s.ranges):
            if not math.isfinite(r) or not (s.range_min < r < s.range_max):
                continue
            adeg = math.degrees(s.angle_min + i*s.angle_increment + LASER_YAW)
            if abs(norm180(adeg - centre)) > 26.0:
                continue
            mm = r*1000.0
            if mm <= BODY_MM:
                continue
            if best is None or mm < best:
                best = mm
        return best

    def stop(self):
        z = Twist()
        for _ in range(14):
            self.pub.publish(z)
            time.sleep(0.02)


def edge_steer(x, y, hdg_deg):
    """Steering that curves away from the mat edge. Continuous, not a halt.

    Returns (w_extra, worst_margin_mm). The margin is how far the FOOTPRINT
    still is from the boundary; a script of mine that checked the centre
    instead drove the rover off the carpet.
    """
    mx = min(x, W_ARENA - x)
    my = min(y, H_ARENA - y)
    margin = min(mx, my) - ROBOT_RADIUS
    if margin >= EDGE_SOFT:
        return 0.0, margin
    # Push back toward the mat centre: steer toward the inward bearing.
    inward = math.degrees(math.atan2(H_ARENA/2.0 - y, W_ARENA/2.0 - x))
    err = math.radians(norm180(inward - hdg_deg))
    strength = (EDGE_SOFT - margin) / EDGE_SOFT          # 0..1
    return K_EDGE * strength * (1.0 if err >= 0 else -1.0) * min(1.0, abs(err)) * 4.0, margin


def resolve(argv):
    zones = json.load(open(ZONES_F))
    bare = [a for a in argv if not a.startswith('--')]
    if not bare:
        return None, None
    nm = bare[0].upper()
    if nm == 'HOME':
        return 'HOME', (TF['home_arena'][0], TF['home_arena'][1])
    if nm in zones:
        v = zones[nm]
        return nm, (float(v[0]), float(v[1]))
    if len(bare) >= 2:
        return 'point', (float(bare[0]), float(bare[1]))
    return None, None


def main():
    name, tgt = resolve(sys.argv[1:])
    if tgt is None:
        print('  usage: drive_to.py <M1|M2|M3|HOME> | <x> <y> [--tol mm]')
        return 2
    tol = TOL_MM
    if '--tol' in sys.argv:
        tol = float(sys.argv[sys.argv.index('--tol')+1])

    rclpy.init()
    n = Driver()
    ev = threading.Event()
    threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                     for _ in iter(lambda: not ev.is_set(), False)],
                     daemon=True).start()
    atexit.register(lambda: (n.stop(), ev.set()))

    t = time.time() + 12
    while time.time() < t and n.xyh() is None:
        time.sleep(0.1)
    if n.xyh() is None:
        print('  no /rover/arena_pose - is the rover stack up?')
        return 1

    gx, gy = tgt
    sx, sy, sh = n.xyh()
    print('  pure pursuit to %s (%.0f, %.0f) from (%.0f, %.0f) hdg %.1f  -  %.0f mm'
          % (name, gx, gy, sx, sy, sh, math.hypot(gx-sx, gy-sy)))
    print('  %.2f m/s, |w|<=%.3f, lookahead %.0f mm, horizon %.1f s, crab %.2f'
          % (SPEED, W_MAX, LOOKAHEAD_MM, HORIZON_S, CRAB))

    direction = 0
    t0 = time.time()
    best = math.hypot(gx-sx, gy-sy)
    tbest = time.time()
    lastp = 0.0
    reason = 'arrived'
    w_prev = 0.0

    while True:
        p = n.xyh()
        if p is None:
            reason = 'lost the pose'
            break
        x, y, hdg = p
        d = math.hypot(gx-x, gy-y)
        if d <= tol:
            reason = 'arrived'
            break
        if time.time()-t0 > TIME_CAP_S:
            reason = 'time cap'
            break
        if d < best - STALL_MM:
            best, tbest = d, time.time()
        elif time.time()-tbest > STALL_S:
            reason = 'no progress'
            break

        rel_now = norm180(math.degrees(math.atan2(gy-y, gx-x)) - hdg)
        if direction == 0:
            direction = 1 if abs(rel_now) <= 90.0 else -1
        elif direction > 0 and abs(rel_now) > FLIP_DEG:
            direction = -1
        elif direction < 0 and abs(rel_now) < 180.0 - FLIP_DEG:
            direction = 1

        v = SPEED if d > SLOW_MM else SLOW_SPEED

        # PREDICT where we will be, including the measured crab. Steering
        # right slides this chassis LEFT before the nose comes round, so
        # feeding back on the present pose inverts the correction.
        step = v * 1000.0 * HORIZON_S * direction
        hp = hdg + math.degrees(w_prev * HORIZON_S) * direction
        px = x + step*math.cos(math.radians(hp)) \
            - CRAB*step*math.sin(math.radians(hp))*(1.0 if w_prev >= 0 else -1.0)
        py = y + step*math.sin(math.radians(hp)) \
            + CRAB*step*math.cos(math.radians(hp))*(1.0 if w_prev >= 0 else -1.0)

        # Pure-pursuit carrot: a point LOOKAHEAD along the line to the goal
        # from the predicted position, so the command stays smooth.
        vx, vy = gx-px, gy-py
        vn = math.hypot(vx, vy) or 1.0
        la = min(LOOKAHEAD_MM, vn)
        cxp, cyp = px + vx/vn*la, py + vy/vn*la

        rel_pred = norm180(math.degrees(math.atan2(cyp-y, cxp-x)) - hdg)
        err = rel_pred if direction > 0 else norm180(rel_pred-180.0)
        w = K_STEER * math.radians(err)

        w_edge, margin = edge_steer(x, y, hdg)
        w += w_edge
        w = max(-W_MAX, min(W_MAX, w))
        w_prev = w

        # Halt only if we are inside the hard limit AND still closing on the
        # edge. Blocking all motion stranded the rover at 16 mm from the edge
        # when the command was taking it back onto the mat.
        step_now = v * 1000.0 * 0.3 * direction
        hn = hdg + math.degrees(w * 0.3) * direction
        nxp = x + step_now*math.cos(math.radians(hn))
        nyp = y + step_now*math.sin(math.radians(hn))
        _, margin_next = edge_steer(nxp, nyp, hn)
        if margin <= EDGE_HARD and margin_next <= margin:
            reason = ('hard mat limit, footprint %.0f mm from the edge and '
                      'closing (next %.0f mm)' % (margin, margin_next))
            break
        cl = n.clearance(forward=(direction > 0))
        if cl is not None and cl < CLEAR_MM and d > tol*2:
            reason = 'obstacle %.0f mm %s' % (cl, 'ahead' if direction > 0 else 'behind')
            break

        tw = Twist()
        tw.linear.x = v*direction
        tw.angular.z = w*direction
        n.pub.publish(tw)

        if time.time()-lastp >= 1.0:
            lastp = time.time()
            print('    (%6.0f,%6.0f) hdg %6.1f  %5.0f to go  rel %+6.1f  '
                  'pred %+6.1f  %s  w %+.3f  edge %+.3f margin %4.0f'
                  % (x, y, hdg, d, rel_now, rel_pred,
                     'fwd' if direction > 0 else 'rev', w, w_edge, margin))
        time.sleep(0.05)

    n.stop()
    time.sleep(0.5)
    p = n.xyh() or (0, 0, 0)
    print('  STOPPED (%s) at (%.0f, %.0f) hdg %.1f  -  %.0f mm from the goal'
          % (reason, p[0], p[1], p[2], math.hypot(gx-p[0], gy-p[1])))
    ev.set()
    return 0 if reason == 'arrived' else 1


if __name__ == '__main__':
    sys.exit(main())
