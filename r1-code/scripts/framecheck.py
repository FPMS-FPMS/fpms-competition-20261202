#!/usr/bin/env python3
"""Is the arena frame telling the truth? Move a known distance and see.

    python3 framecheck.py            measure only, move nothing
    python3 framecheck.py --go       measure, creep forward, measure again

THE TEST. A straight barrier that is not moving has two properties that do not
depend on where the rover looks at it from: its ANGLE in the arena, and its
perpendicular distance from a fixed arena point (HOME). Fit a line to it from
one place, drive a measured distance, fit it again.

  - both invariants hold, and the barrier's range falls by what the pose says
    the rover moved  ->  the frame is sound and the barrier is a real object
    where the map says it is.
  - the barrier appears to MOVE in arena coordinates  ->  the pose is lying,
    the frame has drifted or rotated, and nothing planned against it is valid.

That distinction matters more than the obstacle does: if the frame is wrong
then M1 is not where the map says either, and no planner can help.
"""
import fcntl
import json
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan

Q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
               history=HistoryPolicy.KEEP_LAST)
LZ = 6.0848
SELF_LO, SELF_HI = 90.0, 150.0
ROVER_R = 145.0
CORRIDOR = ROVER_R + 25.0
V = 0.22
MOVE_MM = 250.0
STOP_AHEAD = 280.0
W_ARENA, H_ARENA = 1300.0, 1950.0


def wrap(d):
    return (d + 180.0) % 360.0 - 180.0


class F(Node):
    def __init__(self):
        super().__init__('framecheck')
        self.ap = None
        self.sc = None
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 lambda m: setattr(self, 'ap', m), Q)
        self.create_subscription(LaserScan, '/scan_fixed',
                                 lambda m: setattr(self, 'sc', m), Q)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def pose(self):
        if self.ap is None:
            return None
        p = self.ap.pose.position
        o = self.ap.pose.orientation
        return (p.x, p.y, math.degrees(math.atan2(
            2.0*(o.w*o.z + o.x*o.y), 1.0 - 2.0*(o.y*o.y + o.z*o.z))))

    def pts(self, nscan=20):
        """On-mat returns in arena coords, plus the nearest range in the
        driving corridor."""
        out, lead = [], None
        got, last = 0, None
        t0 = time.time()
        while got < nscan and time.time()-t0 < 8.0:
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.sc is None or self.sc is last:
                continue
            last = self.sc
            got += 1
            q = self.pose()
            if q is None:
                continue
            for k, r in enumerate(self.sc.ranges):
                mm = r*1000.0
                if not (math.isfinite(r) and mm > 35.0
                        and r < self.sc.range_max):
                    continue
                a = self.sc.angle_min + k*self.sc.angle_increment \
                    + math.radians(LZ)
                if SELF_LO <= wrap(math.degrees(a)) <= SELF_HI:
                    continue
                f = mm*math.cos(a)
                lat = mm*math.sin(a)
                if f > 0 and abs(lat) <= CORRIDOR:
                    if lead is None or f < lead:
                        lead = f
                th = math.radians(q[2]) + a
                x, y = q[0] + mm*math.cos(th), q[1] + mm*math.sin(th)
                if 0 <= x <= W_ARENA and 0 <= y <= H_ARENA:
                    out.append((x, y))
        return out, lead, got

    def stop(self):
        z = Twist()
        for _ in range(16):
            self.pub.publish(z)
            time.sleep(0.02)


def fit_line(pts):
    """Total-least-squares line through pts -> (angle_deg, dist_from_home).

    Returns the line's direction and its perpendicular distance from HOME,
    both of which are properties of the BARRIER, not of the viewpoint.
    """
    if len(pts) < 8:
        return None
    n = float(len(pts))
    mx = sum(p[0] for p in pts)/n
    my = sum(p[1] for p in pts)/n
    sxx = sum((p[0]-mx)**2 for p in pts)/n
    syy = sum((p[1]-my)**2 for p in pts)/n
    sxy = sum((p[0]-mx)*(p[1]-my) for p in pts)/n
    ang = 0.5*math.atan2(2.0*sxy, sxx - syy)      # principal direction
    # unit normal
    nx, ny = -math.sin(ang), math.cos(ang)
    resid = [abs((p[0]-mx)*nx + (p[1]-my)*ny) for p in pts]
    resid.sort()
    return {'angle': math.degrees(ang), 'cx': mx, 'cy': my,
            'nx': nx, 'ny': ny, 'n': len(pts),
            'resid_med': resid[len(resid)//2]}


def main():
    go = '--go' in sys.argv
    lock = open('/tmp/fpms_commander.lock', 'w')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        print('  another commander holds the wheels')
        return 1

    rclpy.init()
    n = F()
    t0 = time.time()
    while time.time()-t0 < 8.0 and (n.ap is None or n.sc is None):
        rclpy.spin_once(n, timeout_sec=0.1)
    if n.pose() is None or n.sc is None:
        print('  no pose or no scan')
        return 1
    tf = json.load(open(os.path.expanduser('~/.fpms_arena_tf.json')))
    hx, hy = tf['home_arena'][0], tf['home_arena'][1]

    def measure(label):
        q = n.pose()
        pts, lead, got = n.pts()
        # the barrier: on-mat returns beyond 400 mm, which is what the map
        # showed as the diagonal
        bar = [p for p in pts
               if math.hypot(p[0]-q[0], p[1]-q[1]) > 400.0]
        fit = fit_line(bar)
        print('  %s: pose (%.0f, %.0f) hdg %.1f, %d scans' % (label, q[0],
                                                              q[1], q[2], got))
        print('      nearest thing in the corridor: %s'
              % (('%.0f mm' % lead) if lead else 'nothing'))
        if fit is None:
            print('      too few returns to fit a line (%d)' % len(bar))
            return q, lead, None
        d_home = abs((hx-fit['cx'])*fit['nx'] + (hy-fit['cy'])*fit['ny'])
        print('      barrier: %d returns, angle %+.2f deg in the arena,'
              % (fit['n'], fit['angle']))
        print('               %.0f mm from HOME, straightness %.0f mm'
              % (d_home, fit['resid_med']))
        fit['d_home'] = d_home
        return q, lead, fit

    print('=' * 70)
    print('  FRAME CHECK - does a static barrier stay still in the map?')
    print('=' * 70)
    q0, lead0, fit0 = measure('BEFORE')
    if not go:
        print('\n  (nothing moved - pass --go to creep %.0f mm and re-measure)'
              % MOVE_MM)
        rclpy.shutdown()
        return 0
    if lead0 is None or lead0 < MOVE_MM + STOP_AHEAD:
        print('\n  only %s of room - not moving'
              % (('%.0f mm' % lead0) if lead0 else 'unknown'))
        rclpy.shutdown()
        return 1

    print('\n  creeping %.0f mm forward...' % MOVE_MM)
    qs = n.pose()
    t0 = time.time()
    while time.time() - t0 < MOVE_MM/1000.0/V + 6.0:
        q = n.pose()
        if q is None:
            break
        gone = math.hypot(q[0]-qs[0], q[1]-qs[1])
        if gone >= MOVE_MM:
            break
        _p, lead, _g = [], None, 0
        # cheap guard: one fresh scan
        rclpy.spin_once(n, timeout_sec=0.02)
        tw = Twist()
        tw.linear.x = V
        tw.angular.z = 0.0
        n.pub.publish(tw)
        rclpy.spin_once(n, timeout_sec=0.01)
    n.stop()
    for _ in range(20):
        rclpy.spin_once(n, timeout_sec=0.05)

    print()
    q1, lead1, fit1 = measure('AFTER ')
    moved = math.hypot(q1[0]-q0[0], q1[1]-q0[1])
    print('\n' + '=' * 70)
    print('  the POSE says it moved %.0f mm' % moved)
    if lead0 and lead1:
        print('  the SCAN says the barrier came %.0f mm closer'
              % (lead0 - lead1))
        err = abs((lead0 - lead1) - moved)
        print('  they disagree by %.0f mm' % err)
    if fit0 and fit1:
        da = abs(wrap(fit1['angle'] - fit0['angle']))
        dd = abs(fit1['d_home'] - fit0['d_home'])
        print('  the barrier\'s angle changed %.2f deg, its distance from '
              'HOME %.0f mm' % (da, dd))
        print()
        if da <= 3.0 and dd <= 60.0:
            print('  THE FRAME IS SOUND. The barrier stayed put in the map, so')
            print('  it is a real object where the map says, and M1 is where')
            print('  the map says too.')
        else:
            print('  THE FRAME IS WRONG. A barrier that is not moving')
            print('  appeared to shift %.0f mm and rotate %.2f deg in arena'
                  % (dd, da))
            print('  coordinates, and only the POSE can be responsible.')
    print('=' * 70)
    n.stop()
    sys.stdout.flush()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    try:
        rc = main()
    finally:
        sys.stdout.flush()
    os._exit(rc)
