#!/usr/bin/env python3
"""Measure the turning radius this chassis can actually achieve. Both ways.

    python3 arc_test.py                 show the plan and the room available
    python3 arc_test.py --go            measure
    python3 arc_test.py --go 300        use a 300 mm arc instead of 350

WHY THIS IS NEEDED: config/nav2_planner.yaml says minimum_turning_radius 1.7,
the chassis limit computed from v/w says 0.79, and the notes elsewhere record
both "crab = 790 mm radius, not the 1700 the planner uses" and "Nav2 Smac live
with the MEASURED r=3.83 m". Four numbers for the one parameter that decides
whether a planned path is drivable. Hybrid-A* only returns paths that respect
it, so if it is too large the planner discards paths the rover could drive, and
if it is too small it hands over paths the rover cannot.

AND IT MIGHT NOT BE A RADIUS AT ALL. It is on record that this rover "does NOT
arc, it CRABS" - 600 mm forward with 229 mm sideways and only 0.6 deg of
rotation - and that the 900 mm radius derived from that was an artifact. A
chassis that translates sideways without rotating has no turning radius in the
sense Hybrid-A* means, so this measures BOTH and says which it is doing.

THE DISCRIMINATOR: on a true circular arc the chord from start to finish lies
at start_heading + dtheta/2 - the chord bisects the heading change. A crab puts
the travel somewhere else entirely while the heading barely moves. So the test
is to compare the measured direction of travel against that prediction.
"""
import fcntl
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
ROVER_R = 145.0
AIR = 40.0
LASER_YAW = 6.0848
# the rover's own structure, excluded by ANGLE not by range (measured: every
# close return sits between +100 and +140 deg)
SELF_LO, SELF_HI = 90.0, 150.0
RAW_FLOOR_MM = 35.0
CORRIDOR = ROVER_R + 25.0

V = 0.22                 # the speed the mission drives at
W = 0.28                 # W_DRIVE_MAX: the hardest the mission ever steers
ARC_MM = 350.0
NEED_AHEAD_MM = 520.0    # refuse to start without this much room
W_ARENA, H_ARENA = 1300.0, 1950.0
POSE_MAX_GAP = 0.6


def wrap(d):
    return (d + 180.0) % 360.0 - 180.0


class Arc(Node):
    def __init__(self):
        super().__init__('arc_test')
        self.ap = None
        self.ap_t = None
        self.sc = None
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 self._pose, Q)
        self.create_subscription(LaserScan, '/scan_fixed',
                                 lambda m: setattr(self, 'sc', m), Q)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def _pose(self, m):
        self.ap = m
        self.ap_t = time.time()

    def spin(self, t=0.02):
        rclpy.spin_once(self, timeout_sec=t)

    def pose(self):
        if self.ap is None:
            return None
        p = self.ap.pose.position
        o = self.ap.pose.orientation
        return (p.x, p.y, math.degrees(math.atan2(
            2.0*(o.w*o.z + o.x*o.y), 1.0 - 2.0*(o.y*o.y + o.z*o.z))))

    def stale(self):
        if self.ap_t is None:
            return 'no pose yet'
        g = time.time() - self.ap_t
        return ('no pose for %.1f s' % g) if g > POSE_MAX_GAP else None

    def ahead(self, sign=1.0):
        sc = self.sc
        if sc is None:
            return None
        best = None
        lz = math.radians(LASER_YAW)
        for k, r in enumerate(sc.ranges):
            mm = r*1000.0
            if not (math.isfinite(r) and mm > RAW_FLOOR_MM and r < sc.range_max):
                continue
            a = sc.angle_min + k*sc.angle_increment + lz
            deg = wrap(math.degrees(a))
            if SELF_LO <= deg <= SELF_HI:
                continue
            f = sign*mm*math.cos(a)
            lat = sign*mm*math.sin(a)
            if f <= 0.0 or abs(lat) > CORRIDOR:
                continue
            if best is None or f < best:
                best = f
        return best

    def on_mat(self, x, y):
        return (ROVER_R + AIR <= x <= W_ARENA - ROVER_R - AIR and
                ROVER_R + AIR <= y <= H_ARENA - ROVER_R - AIR)

    def stop(self):
        z = Twist()
        for _ in range(18):
            self.pub.publish(z)
            time.sleep(0.02)

    def settle(self, n=18):
        for _ in range(n):
            self.spin(0.05)

    def back_off(self, need):
        """Reverse, straight, until there is `need` mm of room ahead again.

        The first arc consumes its own room - 365 mm of it - so the second
        cannot start from where the first finished. Reversing STRAIGHT
        (angular.z exactly zero) is the one motion that neither stalls an
        inner wheel nor changes the heading the next measurement starts from.
        The REAR corridor is checked, because nothing else is watching it.
        """
        q0 = self.pose()
        if q0 is None:
            return False, 'no pose'
        got = self.ahead(1.0)
        if got is not None and got >= need:
            return True, 'already %0.f mm of room' % got
        print('      backing off: %s ahead, need %.0f'
              % (('%.0f mm' % got) if got else 'clear', need))
        t0 = time.time()
        while time.time() - t0 < 25.0:
            st = self.stale()
            q = self.pose()
            if st or q is None:
                self.stop()
                return False, 'position feed dead (%s)' % (st or 'no pose')
            fwd = self.ahead(1.0)
            if fwd is not None and fwd >= need + 60.0:
                break
            if fwd is None:
                break
            rear = self.ahead(-1.0)
            if rear is not None and rear < 300.0:
                self.stop()
                return False, 'only %.0f mm behind - nowhere to back to' % rear
            if not self.on_mat(q[0], q[1]):
                self.stop()
                return False, 'at the mat limit (%.0f, %.0f)' % (q[0], q[1])
            tw = Twist()
            tw.linear.x = -V
            tw.angular.z = 0.0
            self.pub.publish(tw)
            self.spin()
        self.stop()
        self.settle()
        q = self.pose() or q0
        got = self.ahead(1.0)
        print('      backed off %.0f mm; now %s ahead'
              % (math.hypot(q[0]-q0[0], q[1]-q0[1]),
                 ('%.0f mm' % got) if got else 'clear'))
        return True, 'ok'

    def run_arc(self, w_cmd, arc_mm, label):
        """Drive one arc of arc_mm of PATH LENGTH at (V, w_cmd). -> dict."""
        q0 = self.pose()
        if q0 is None:
            return {'ok': False, 'why': 'no pose'}
        room = self.ahead(1.0)
        if room is not None and room < NEED_AHEAD_MM:
            return {'ok': False,
                    'why': 'only %.0f mm of room ahead, need %.0f'
                           % (room, NEED_AHEAD_MM)}
        print('    %s: v %.2f  w %+.2f  for %.0f mm of path'
              % (label, V, w_cmd, arc_mm))
        tw = Twist()
        tw.linear.x = V
        tw.angular.z = w_cmd
        t0 = time.time()
        path = 0.0
        prev = (q0[0], q0[1])
        cut = None
        while time.time() - t0 < arc_mm/1000.0/V + 6.0:
            st = self.stale()
            q = self.pose()
            if st or q is None:
                cut = 'position feed dead (%s)' % (st or 'no pose')
                break
            # PATH length, not displacement: an arc's chord is shorter than
            # the distance actually driven, and the radius depends on the path.
            step = math.hypot(q[0]-prev[0], q[1]-prev[1])
            if step < 200.0:          # a jump is not travel
                path += step
            prev = (q[0], q[1])
            if path >= arc_mm:
                break
            if not self.on_mat(q[0], q[1]):
                cut = 'reached the mat limit at (%.0f, %.0f)' % (q[0], q[1])
                break
            a = self.ahead(1.0)
            if a is not None and a < 300.0:
                cut = 'something %.0f mm ahead' % a
                break
            self.pub.publish(tw)
            self.spin()
        self.stop()
        self.settle()
        q1 = self.pose() or q0
        if cut:
            print('      cut short: %s' % cut)
        dth = wrap(q1[2] - q0[2])
        dx, dy = q1[0]-q0[0], q1[1]-q0[1]
        chord = math.hypot(dx, dy)
        # displacement in the START body frame
        c, s_ = math.cos(math.radians(q0[2])), math.sin(math.radians(q0[2]))
        fwd = dx*c + dy*s_
        lat = -dx*s_ + dy*c
        travel_dir = wrap(math.degrees(math.atan2(dy, dx)) - q0[2]) \
            if chord > 1.0 else 0.0
        arc_pred = dth/2.0          # a true arc's chord bisects the turn
        r_chord = (chord/(2.0*math.sin(math.radians(abs(dth))/2.0))
                   if abs(dth) > 0.5 else None)
        r_path = (path/math.radians(abs(dth))) if abs(dth) > 0.5 else None
        return {'ok': True, 'cut': cut, 'w': w_cmd,
                'start': q0, 'end': q1, 'path_mm': path, 'chord_mm': chord,
                'dtheta': dth, 'fwd_mm': fwd, 'lat_mm': lat,
                'travel_dir': travel_dir, 'arc_pred': arc_pred,
                'r_chord_mm': r_chord, 'r_path_mm': r_path}


def report(r):
    if not r.get('ok'):
        print('    FAILED: %s' % r.get('why'))
        return
    print('      drove %.0f mm of path, chord %.0f mm'
          % (r['path_mm'], r['chord_mm']))
    print('      heading changed %+.2f deg' % r['dtheta'])
    print('      in the start body frame: %+.0f mm forward, %+.0f mm sideways'
          % (r['fwd_mm'], r['lat_mm']))
    print('      travelled along %+.2f deg; a true arc predicts %+.2f deg'
          % (r['travel_dir'], r['arc_pred']))
    if r['r_path_mm'] is not None:
        print('      implied radius: %.0f mm from the path, %.0f mm from the '
              'chord' % (r['r_path_mm'], r['r_chord_mm']))
    else:
        print('      heading barely moved - no radius can be derived')
    mism = abs(wrap(r['travel_dir'] - r['arc_pred']))
    if abs(r['dtheta']) < 3.0 and abs(r['lat_mm']) > 40.0:
        print('      VERDICT: CRABBING - it slid sideways without turning')
    elif mism <= 6.0:
        print('      VERDICT: a real ARC (travel matches the chord '
              'prediction to %.1f deg)' % mism)
    else:
        print('      VERDICT: MIXED - it turned %.1f deg but travelled %.1f '
              'deg off the arc prediction' % (r['dtheta'], mism))


def main():
    go = '--go' in sys.argv
    arc_mm = ARC_MM
    for a in sys.argv[1:]:
        try:
            v = float(a)
            if 150.0 <= v <= 700.0:
                arc_mm = v
        except ValueError:
            pass

    lock = open('/tmp/fpms_commander.lock', 'w')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        print('  another commander holds the wheels - not measuring')
        return 1

    rclpy.init()
    n = Arc()
    t0 = time.time()
    while time.time()-t0 < 8.0 and (n.ap is None or n.sc is None):
        n.spin(0.1)
    q = n.pose()
    if q is None or n.sc is None:
        print('  no pose or no scan - is slam up?')
        return 1

    room = n.ahead(1.0)
    print('=' * 64)
    print('  TURNING RADIUS, MEASURED BOTH WAYS')
    print('=' * 64)
    print('  rover (%.0f, %.0f) hdg %.1f' % q)
    print('  room ahead in the corridor: %s'
          % (('%.0f mm' % room) if room else 'clear as far as it can see'))
    print('  plan: arc RIGHT %.0f mm, measure, then arc LEFT %.0f mm, measure'
          % (arc_mm, arc_mm))
    print('  (right first - the obstacle sits to the left of the nose)')
    if not go:
        print('  (nothing moved - pass --go)')
        rclpy.shutdown()
        return 0

    only = None
    if '--left-only' in sys.argv:
        only = 'left'
    elif '--right-only' in sys.argv:
        only = 'right'

    if only == 'left':
        r1 = {'ok': False, 'why': 'skipped (--left-only)'}
    else:
        print('\n--- 1/2  arc RIGHT (w %+.2f) ---' % -W)
        r1 = n.run_arc(-W, arc_mm, 'right')
        report(r1)
    if only == 'right':
        print('\n' + '=' * 64)
        print('  RADIUS right %s'
              % (('%.0f mm' % r1['r_path_mm']) if r1.get('r_path_mm') else '-'))
        print('=' * 64)
        n.stop()
        sys.stdout.flush()
        rclpy.shutdown()
        return 0

    print('\n--- 2/2  arc LEFT (w %+.2f) ---' % W)
    ok, why = n.back_off(NEED_AHEAD_MM)
    if not ok:
        print('    cannot make room to measure the left arc: %s' % why)
        r2 = {'ok': False, 'why': why}
    else:
        r2 = n.run_arc(W, arc_mm, 'left')
    report(r2)

    print('\n' + '=' * 64)
    rs = [x['r_path_mm'] for x in (r1, r2)
          if x.get('ok') and x.get('r_path_mm')]
    if rs:
        print('  RADIUS right %s   left %s'
              % (('%.0f mm' % r1['r_path_mm']) if r1.get('r_path_mm') else '-',
                 ('%.0f mm' % r2['r_path_mm']) if r2.get('r_path_mm') else '-'))
        worst = max(rs)
        print('  The planner needs the WORST case it must be able to drive,')
        print('  so minimum_turning_radius = %.2f m' % (worst/1000.0))
        print('  (config currently says 1.7)')
    else:
        print('  NEITHER direction produced a usable heading change, so this')
        print('  chassis has no turning radius to give Hybrid-A*. A planner')
        print('  built on Reeds-Shepp primitives cannot describe it.')
    print('=' * 64)
    n.stop()
    sys.stdout.flush()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    try:
        rc = main()
    finally:
        sys.stdout.flush()
        sys.stderr.flush()
    os._exit(rc)
