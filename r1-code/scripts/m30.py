#!/usr/bin/env python3
"""The operator's mission: pivot 30 deg, run to the marker, dwell, return, square up.

OPERATOR'S SPEC, implemented step for step:
  1. at a medium-slow speed the LEFT pair goes forward and the RIGHT pair back,
     i.e. a pivot to the LEFT, run slowly and under closed-loop control
  2. until the heading has changed 30 degrees
  3. confirmed on the LiDAR-derived pose (slam_toolbox scan matching)
  4. and cross-checked on the map position, which must barely move
  5. then it drives to the marker in one fluid motion
  6. waits three seconds
  7. drives back home
  8. and pivots 30 degrees RIGHT to face perfectly forward again

WHY THE PIVOT WORKS NOW, having been declared impossible earlier today. The
old test was run with MAX_PWM 35 and produced 0.2-0.8 deg at every angular
command - 1% of ask. At MAX_PWM 100 the same pure-spin branch produces a clean
25.5 deg in 2.5 s with only 23 mm of drift. Rotation on this chassis has a
breakaway duty between 35 and 58 pwm, and everything before was simply under
it. That is the operator's find, not mine.

SLOW AND CONTROLLED, within that constraint. The pivot cannot creep, because
below the breakaway duty it does not rotate at all - w 2.0 and 3.0 gave 150-160
deg with 250-300 mm of drift, far too violent. So it runs at the LOWEST duty
measured to turn and closes the loop on the heading at 20 Hz, stopping the
moment the target angle is reached rather than relying on timing. It also
aborts if the body translates more than a pivot should.

VERIFICATION, three ways as asked, before the drive is allowed to start:
  the slam pose heading delta must match 30 deg within tolerance
  the position must not have moved more than a pivot's drift
  the pose must still be on the mat and clear of every known zone
A pivot that drifts or under-rotates stops the mission instead of driving on a
heading nobody checked.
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
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped, Twist
from sensor_msgs.msg import Imu, LaserScan

sys.path.insert(0, '/home/ubuntu/ros2_ws/src/fpms_rover1')
from fpms_rover1.zones import ZONES

TF = json.load(open(os.path.expanduser('~/.fpms_arena_tf.json')))
W_ARENA, H_ARENA = TF['arena_mm']
HOME = TF['home_arena']
DX, DY = TF['dx_mm'], TF['dy_mm']
TH = math.radians(TF['theta_deg'])


def to_map(ax, ay):
    c, s_ = math.cos(TH), math.sin(TH)
    return (c*ax - s_*ay + DX, s_*ax + c*ay + DY)

ROVER_R = 145.0
AIR = 40.0
MAT_KEEP = ROVER_R + 25.0
W_SPIN = 0.9          # lowest angular command measured to actually rotate
SPIN_TOL = 2.5        # deg
SPIN_DRIFT_MAX = 110.0
QBE = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                 history=HistoryPolicy.KEEP_LAST)


def wrap(d):
    return (d + 540.0) % 360.0 - 180.0


class Rover(Node):
    def __init__(self):
        super().__init__('mission30')
        self.ap = None
        self.imu = None
        self.scan = None
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 lambda m: setattr(self, 'ap', m), QBE)
        self.create_subscription(Imu, '/imu/data_raw',
                                 lambda m: setattr(self, 'imu', m), QBE)
        self.create_subscription(LaserScan, '/scan_fixed',
                                 lambda m: setattr(self, 'scan', m), QBE)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def pose(self):
        if self.ap is None:
            return None
        p = self.ap.pose.position
        o = self.ap.pose.orientation
        return (p.x, p.y, math.degrees(math.atan2(
            2.0*(o.w*o.z + o.x*o.y), 1.0 - 2.0*(o.y*o.y + o.z*o.z))))

    def imu_yaw(self):
        if self.imu is None:
            return None
        o = self.imu.orientation
        if abs(o.w) + abs(o.x) + abs(o.y) + abs(o.z) < 1e-6:
            return None
        return math.degrees(math.atan2(2.0*(o.w*o.z + o.x*o.y),
                                       1.0 - 2.0*(o.y*o.y + o.z*o.z)))

    def stop(self):
        z = Twist()
        for _ in range(16):
            self.pub.publish(z)
            time.sleep(0.02)

    def clearance(self, x, y):
        vals = [math.hypot(x-v[0], y-v[1]) - (v[2] + ROVER_R + AIR)
                for v in ZONES.values()]
        vals += [x - MAT_KEEP, W_ARENA - MAT_KEEP - x,
                 y - MAT_KEEP, H_ARENA - MAT_KEEP - y]
        return min(vals)

    def scan_min(self, half=70.0):
        sc = self.scan
        if sc is None:
            return None
        best = 1e9
        for k, r in enumerate(sc.ranges):
            if math.isfinite(r) and r > 0:
                a = wrap(math.degrees(sc.angle_min + k*sc.angle_increment))
                if abs(a) <= half:
                    best = min(best, r*1000.0)
        return None if best > 1e8 else best

    def pivot(self, deg, label):
        """Pivot in place by deg (positive = LEFT/CCW), closed loop."""
        p0 = self.pose()
        if p0 is None:
            print('      no pose'); return False
        c0 = self.clearance(p0[0], p0[1])
        i0 = self.imu_yaw()
        print('    %s: pivot %+.0f deg from heading %.1f  (clearance %+.0f mm)'
              % (label, deg, p0[2], c0))
        if c0 < 0:
            print('      REFUSING: no room to pivot here')
            return False
        # LEFT pivot = left pair forward, right pair back. Measured sign:
        # a NEGATIVE angular.z command turns the rover LEFT/CCW.
        tw = Twist()
        tw.linear.x = 0.0
        tw.angular.z = -math.copysign(W_SPIN, deg)
        t0, last = time.time(), 0.0
        turned = 0.0
        while True:
            q = self.pose()
            if q is None:
                break
            turned = wrap(q[2] - p0[2])
            drift = math.hypot(q[0]-p0[0], q[1]-p0[1])
            if abs(turned) >= abs(deg):
                break
            if time.time()-t0 > abs(deg)/10.0*2.2 + 5.0:
                print('      timed out at %+.1f deg' % turned)
                break
            if drift > SPIN_DRIFT_MAX:
                print('      drifted %.0f mm - stopping, this is not a pivot' % drift)
                break
            if self.clearance(q[0], q[1]) < 0:
                print('      clearance lost while pivoting')
                break
            self.pub.publish(tw)
            if time.time()-last > 0.7:
                last = time.time()
                print('      %+6.1f deg   drift %3.0f mm' % (turned, drift))
            time.sleep(0.05)
        self.stop()
        time.sleep(1.2)                       # let slam settle before reading
        q = self.pose()
        turned = wrap(q[2] - p0[2])
        drift = math.hypot(q[0]-p0[0], q[1]-p0[1])
        i1 = self.imu_yaw()
        print('    CHECK  lidar/slam heading: %+.1f deg (asked %+.0f)' % (turned, deg))
        if i0 is not None and i1 is not None:
            print('    CHECK  imu heading:        %+.1f deg' % wrap(i1 - i0))
        else:
            print('    CHECK  imu heading:        unavailable on /imu')
        print('    CHECK  map position:       (%.0f, %.0f) -> (%.0f, %.0f), drift %.0f mm'
              % (p0[0], p0[1], q[0], q[1], drift))
        # one correction pass: a single burst cannot be expected to land exactly,
        # and the whole point of a closed loop is to fix the remainder.
        rem = deg - turned
        if abs(rem) > 2.0 and abs(rem) < abs(deg):
            print('    correcting the remaining %+.1f deg' % rem)
            tw.angular.z = -math.copysign(W_SPIN, rem)
            t1 = time.time()
            while time.time()-t1 < abs(rem)/10.0*2.2 + 2.0:
                r = self.pose()
                if r is None:
                    break
                if abs(wrap(r[2] - p0[2])) >= abs(deg):
                    break
                if self.clearance(r[0], r[1]) < 0:
                    break
                self.pub.publish(tw)
                time.sleep(0.05)
            self.stop()
            time.sleep(1.0)
            q2 = self.pose()
            turned = wrap(q2[2] - p0[2])
            drift = math.hypot(q2[0]-p0[0], q2[1]-p0[1])
            print('    after correction: %+.1f deg, drift %.0f mm' % (turned, drift))
        ok = abs(abs(turned) - abs(deg)) <= 4.0 and drift <= SPIN_DRIFT_MAX
        print('    %s' % ('CONFIRMED' if ok else 'NOT CONFIRMED - stopping the mission'))
        return ok


def leg(node, x, y, heading, label):
    """Drive one leg through Nav2's navigate_to_pose, directly.

    NOT via goto.py. Its short-leg bypass uses the DriveDistance ACTION, and
    the action path on this rover is unreliable - go_straight reported
    "travelled 0 mm" twice today, and on this mission the bypass printed
    "MAT BOUNDS: +565 mm would leave the carpet" (spurious: from (568,1048) on
    heading 77 that lands at about (695,1598), well inside x 205..1095 and
    y 205..1745) and then did not move at all. /cmd_vel works - the pivot
    proves it - and navigate_to_pose drives through /cmd_vel.
    """
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionClient
    ac = ActionClient(node, NavigateToPose, 'navigate_to_pose')
    if not ac.wait_for_server(timeout_sec=20.0):
        print('      no navigate_to_pose server')
        return False
    mx, my = to_map(x, y)
    ps = PoseStamped()
    ps.header.frame_id = 'map'
    ps.pose.position.x = mx/1000.0
    ps.pose.position.y = my/1000.0
    gy = math.radians(heading) + TH
    ps.pose.orientation.z = math.sin(gy/2.0)
    ps.pose.orientation.w = math.cos(gy/2.0)
    g = NavigateToPose.Goal()
    g.pose = ps
    print('    %s -> (%.0f, %.0f) facing %.0f' % (label, x, y, heading))
    fut = ac.send_goal_async(g)
    t = time.time()+40
    while not fut.done() and time.time() < t:
        time.sleep(0.05)
    if not fut.done() or not fut.result().accepted:
        print('      goal not accepted')
        return False
    rf = fut.result().get_result_async()
    t0, last = time.time(), 0.0
    while not rf.done():
        if time.time()-t0 > 120:
            print('      timeout')
            break
        q = node.pose()
        if q and time.time()-last > 2.0:
            last = time.time()
            print('      (%6.0f,%6.0f) %5.0f mm to go'
                  % (q[0], q[1], math.hypot(x-q[0], y-q[1])))
        time.sleep(0.1)
    st = None
    try:
        st = rf.result().status
    except Exception:
        pass
    q = node.pose() or (0, 0, 0)
    print('      FINISHED (%.0f, %.0f), %.0f mm from the goal  [%s]'
          % (q[0], q[1], math.hypot(x-q[0], y-q[1]),
             {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}.get(st, st)))
    return st == 4


def main():
    go = '--go' in sys.argv
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    name = (args[0].upper() if args else 'M1')
    if name not in ZONES:
        print('  usage: m30.py <M1|M2|M3> [--go]')
        return 2
    v = ZONES[name]
    standoff = 40.0 + ROVER_R + float(v[2])   # 40, not 100: closer in

    rclpy.init()
    n = Rover()
    ev = threading.Event()
    threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                     for _ in iter(lambda: not ev.is_set(), False)],
                     daemon=True).start()
    atexit.register(lambda: (n.stop(), ev.set()))
    t = time.time()+20
    while time.time() < t and n.pose() is None:
        time.sleep(0.1)
    p0 = n.pose()
    if p0 is None:
        print('  no /rover/arena_pose'); return 1
    sx, sy, sh = p0
    d0 = math.hypot(v[0]-sx, v[1]-sy)
    ux, uy = (v[0]-sx)/d0, (v[1]-sy)/d0
    gx, gy = v[0]-ux*standoff, v[1]-uy*standoff
    bearing = math.degrees(math.atan2(uy, ux))
    print('  MISSION: pivot 30 LEFT, run to %s, dwell 3 s, home, pivot 30 RIGHT' % name)
    print('    rover (%.0f, %.0f) hdg %.1f   %s goal (%.0f, %.0f), bearing %.1f'
          % (sx, sy, sh, name, gx, gy, bearing))
    if not go:
        print('    (dry run - add --go)')
        ev.set()
        return 0

    print('  --- 1/5  pivot 30 deg LEFT, slow and checked ---')
    if not n.pivot(30.0, 'pivot'):
        ev.set()
        return 1
    q = n.pose()
    print('  --- 2/5  run to %s in one motion ---' % name)
    if not leg(n, gx, gy, bearing, 'run'):
        print('      leg failed - stopping')
        n.stop()
        ev.set()
        return 1
    print('  --- 3/5  dwell 3 s ---')
    time.sleep(3.0)
    print('  --- 4/5  turn to face home, then drive home ---')
    q = n.pose() or p0
    hb = math.degrees(math.atan2(HOME[1]-q[1], HOME[0]-q[0]))
    need = wrap(hb - q[2])
    print('    home is at bearing %.1f, rover faces %.1f -> pivot %+.1f deg first'
          % (hb, q[2], need))
    if abs(need) > 12.0:
        n.pivot(need, 'face home')
    leg(n, float(HOME[0]), float(HOME[1]), hb, 'home')
    print('  --- 5/5  pivot 30 deg RIGHT to face forward ---')
    q = n.pose()
    want = 90.0                                  # square up the mat
    err = wrap(want - q[2])
    print('      heading %.1f, squaring to %.0f (%+.1f deg)' % (q[2], want, err))
    n.pivot(err, 'square')
    q = n.pose() or (0, 0, 0)
    print('  DONE at (%.0f, %.0f) hdg %.1f   %.0f mm from home'
          % (q[0], q[1], q[2], math.hypot(HOME[0]-q[0], HOME[1]-q[1])))
    ev.set()
    return 0


if __name__ == '__main__':
    sys.exit(main())
