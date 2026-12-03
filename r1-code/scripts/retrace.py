#!/usr/bin/env python3
"""Reverse the EXACT distance the outbound drove, then face forward.

    python3 retrace.py                 read the journey, print the plan
    python3 retrace.py --go            drive it
    python3 retrace.py --go 228 218    retrace to this point instead

WHY REVERSING RETRACES AND TURNING ROUND DOES NOT. The outbound finished with
the nose still pointing at the marker, so the way home is directly behind. To
go back along the SAME line the rover only has to drive backwards: the track it
took forwards is the track it takes back. Pivoting 180 first would need 22
bursts of a turn this chassis makes badly, and would then drive a different
line.

THE DISTANCE IS MATCHED, NOT THE DESTINATION. The operator asked for the exact
amount it went out, so the stop condition is the distance travelled, and the
residual to the start point is reported separately rather than chased - chasing
it is what used to turn an arrival into a six-leg shuffle.

REAL-TIME ON TWO CHANNELS, both live every cycle:

  POSE      the planned line is held by nulling cross-track error off it,
            plus a course term from the position history. No sign flip for
            reversing: for a differential drive the travel direction is
            th+180 and its rate of change is +w, exactly as going forwards,
            and the flip that used to be here ran the rover 521 mm off the
            line and had to be stopped by the mat guard.
  SCAN      the RAW scan, which reads to 41 mm where /scan_fixed floors at
            170. The REAR corridor is what gets watched while reversing, and
            anything beside the path pushes the rover away from it while there
            is still room. The rover's own structure is excluded by ANGLE
            (measured: all of it between +100 and +140 deg), not by a range
            floor, so the corridor stays readable right down to the sensor.

~/estop stops it. The board latches motor commands, so killing this does not.
"""
import fcntl
import json
import math
import os
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, LaserScan

Q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
               history=HistoryPolicy.KEEP_LAST)

ROVER_R = 145.0
AIR = 25.0
LASER_YAW = 6.0848
SELF_LO, SELF_HI = 90.0, 150.0
RAW_FLOOR_MM = 35.0
CORRIDOR = ROVER_R + 25.0

V_REV = 0.22
W_PIVOT = 0.9
W_MAX = 0.20
GYRO_SCALE = 1.25
PIVOT_TOL = 2.5
PIVOT_OK = 10.0
MIN_PIVOT = 9.0
BURST_CLOSE = 0.72
BURST_MAX_DEG = 8.0

STOP_BEHIND = 300.0     # stop if the rear corridor closes to this
KP_XTRACK = 0.0022
KP_COURSE = 0.70
HOLD_MM = 25.0
# live lean-away from whatever is beside the path. Banded to the body plus air,
# because at 360 mm the rover swerved for things it would pass with 100 mm to
# spare and those pushes beat the pull back to the line.
PUSH_LOOK = 900.0
PUSH_WIDE = ROVER_R + 60.0
KP_PUSH = 0.22

FACE_HDG = 90.0
POSE_MAX_GAP = 0.6
FROZEN_S, FROZEN_MM = 2.5, 12.0
W_ARENA, H_ARENA = 1300.0, 1950.0
JOURNEY = '/tmp/fpms_journey.json'


def wrap(d):
    return (d + 180.0) % 360.0 - 180.0


class Rover(Node):
    def __init__(self):
        super().__init__('retrace')
        self.ap = None
        self.ap_t = None
        self.sc = None
        self.gyro = 0.0
        self.gz_t = None
        self._seen = None
        self._cache = {}
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 self._pose, Q)
        self.create_subscription(LaserScan, '/scan_fixed', self._scan, Q)
        self.create_subscription(Imu, '/imu/data_raw', self._imu, Q)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def _pose(self, m):
        self.ap = m
        self.ap_t = time.time()

    def _scan(self, m):
        self.sc = m

    def _imu(self, m):
        now = time.time()
        if self.gz_t is not None:
            dt = now - self.gz_t
            if 0.0 < dt < 0.25:
                self.gyro += math.degrees(m.angular_velocity.z)*dt
        self.gz_t = now

    # A THREAD THAT DOES NOTHING BUT SPIN. spin_once services ONE callback, and
    # the imu at ~24 Hz against the pose's 20 starved the pose so badly that a
    # drive loop took ONE pose message in 2.3 s and declared the feed dead
    # while it was measured healthy at 20 Hz.
    def start_spinning(self):
        self._stop = threading.Event()

        def run():
            while not self._stop.is_set():
                try:
                    rclpy.spin_once(self, timeout_sec=0.05)
                except Exception:
                    break
        threading.Thread(target=run, daemon=True).start()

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

    def scan_path(self, sign):
        """-> (blocked_mm or None, push). push is rad/s, + is left of travel.

        Lateral is measured relative to TRAVEL, so the sign holds whichever way
        the rover is going.
        """
        sc = self.sc
        if sc is None:
            return None, 0.0
        st = (sc.header.stamp.sec, sc.header.stamp.nanosec, sign)
        if self._seen == st:
            return self._cache[st]
        lz = math.radians(LASER_YAW)
        blocked, worst, dom = None, 0.0, 0.0
        for k, r in enumerate(sc.ranges):
            mm = r*1000.0
            if not (math.isfinite(r) and mm > RAW_FLOOR_MM
                    and r < sc.range_max):
                continue
            a = sc.angle_min + k*sc.angle_increment + lz
            if SELF_LO <= wrap(math.degrees(a)) <= SELF_HI:
                continue
            f = sign*mm*math.cos(a)
            lat = sign*mm*math.sin(a)
            if f <= 0.0:
                continue
            if f < STOP_BEHIND and abs(lat) <= CORRIDOR:
                blocked = f if blocked is None else min(blocked, f)
            if f > PUSH_LOOK or abs(lat) > PUSH_WIDE:
                continue
            v = ((PUSH_LOOK - f)/PUSH_LOOK)*(1.0 - abs(lat)/PUSH_WIDE)
            if v > worst:
                worst, dom = v, lat
        push = 0.0 if worst <= 0.0 else \
            (-1.0 if dom > 0.0 else 1.0)*worst*KP_PUSH
        self._seen = st
        self._cache = {st: (blocked, push)}
        return blocked, push

    def on_mat(self, x, y):
        return (ROVER_R + AIR <= x <= W_ARENA - ROVER_R - AIR and
                ROVER_R + AIR <= y <= H_ARENA - ROVER_R - AIR)

    def stop(self):
        z = Twist()
        for _ in range(16):
            self.pub.publish(z)
            time.sleep(0.02)

    def settle(self, n=16):
        for _ in range(n):
            time.sleep(0.05)

    def pivot(self, want_hdg, why):
        """Turn to an absolute heading, never past it, calibrating as it goes."""
        q0 = self.pose()
        if q0 is None:
            return False, 'no pose'
        want_turn = wrap(want_hdg - q0[2])
        if abs(want_turn) < MIN_PIVOT:
            print('    %s: %+.1f deg is under the %.0f this chassis can place'
                  % (why, want_turn, MIN_PIVOT))
            return True, 'skipped'
        print('    %s: pivot %+.1f deg (%s), %.1f -> %.1f'
              % (why, want_turn, 'LEFT' if want_turn > 0 else 'RIGHT',
                 q0[2], want_hdg))
        scale, cal, wrong = GYRO_SCALE, 'nominal', 0
        imu0 = self.gyro
        for burst in range(16):
            imu_hdg = wrap(q0[2] + (self.gyro - imu0)*scale)
            err = wrap(want_hdg - imu_hdg)
            if abs(err) <= PIVOT_TOL:
                break
            g_at = self.gyro
            aim = min(abs(err)*BURST_CLOSE, BURST_MAX_DEG)
            tw = Twist()
            tw.angular.z = math.copysign(W_PIVOT, err)
            tw.linear.x = 0.0
            t0 = time.time()
            cap = min(2.2, max(0.35, abs(err)/22.0))
            while time.time() - t0 < cap:
                dg = (self.gyro - g_at)*scale
                if (err - math.copysign(abs(dg), err))*err <= 0.0:
                    break
                if abs(dg) >= aim:
                    break
                self.pub.publish(tw)
                time.sleep(0.02)
            self.stop()
            self.settle()
            q = self.pose() or q0
            raw = self.gyro - imu0
            true_turn = wrap(q[2] - q0[2])
            if abs(true_turn) > 2.5 and (true_turn > 0) != (want_turn > 0):
                wrong += 1
                print('      burst %d went %+.1f, the WRONG WAY'
                      % (burst+1, true_turn))
                if wrong >= 2:
                    self.stop()
                    return False, 'turning against the command - jammed'
            else:
                wrong = 0
            if abs(raw) > 4.0:
                ns = true_turn/raw
                if 0.25 < abs(ns) < 4.0 and raw*true_turn > 0:
                    scale, cal = ns, 'measured %.3f' % ns
        q = self.pose() or q0
        off = wrap(want_hdg - q[2])
        print('      landed %.1f (%.1f off), gyro scale %s' % (q[2], abs(off),
                                                               cal))
        return abs(off) <= PIVOT_OK, '%.1f off' % abs(off)

    def reverse(self, sx, sy, want_mm):
        """Reverse want_mm along the line back toward (sx,sy), holding it."""
        q0 = self.pose()
        ux = (sx - q0[0])
        uy = (sy - q0[1])
        L = math.hypot(ux, uy)
        if L < 1.0:
            return True, 'already there'
        ux, uy = ux/L, uy/L
        nx, ny = -uy, ux
        want_course = math.degrees(math.atan2(uy, ux))
        print('    reversing %.0f mm along %.1f deg (the line back to '
              '(%.0f,%.0f), which is %.0f mm away)'
              % (want_mm, want_course, sx, sy, L))
        hist = []
        frz_q, frz_t = None, time.time()
        last_say = 0.0
        t0 = time.time()
        while time.time() - t0 < want_mm/1000.0/V_REV + 12.0:
            st = self.stale()
            q = self.pose()
            if q is None:
                self.stop()
                return False, 'lost the pose'
            if st is None and time.time() - frz_t > FROZEN_S:
                if frz_q is not None and math.hypot(
                        q[0]-frz_q[0], q[1]-frz_q[1]) < FROZEN_MM:
                    st = 'pose frozen at (%.0f,%.0f)' % (q[0], q[1])
                frz_q, frz_t = (q[0], q[1]), time.time()
            elif frz_q is None:
                frz_q, frz_t = (q[0], q[1]), time.time()
            if st is not None:
                self.stop()
                return False, 'POSITION FEED DEAD: %s' % st
            gone = math.hypot(q[0]-q0[0], q[1]-q0[1])
            if gone >= want_mm:
                self.stop()
                return True, 'drove the full %.0f mm' % want_mm
            if not self.on_mat(q[0], q[1]):
                self.stop()
                return False, 'off the mat at (%.0f,%.0f)' % (q[0], q[1])
            blocked, push = self.scan_path(-1.0)
            if blocked is not None:
                self.stop()
                return False, 'BLOCKED %.0f mm behind' % blocked
            xtrack = (q[0]-q0[0])*nx + (q[1]-q0[1])*ny
            hist.append((q[0], q[1]))
            if len(hist) > 12:
                hist.pop(0)
            course = None
            if len(hist) >= 6:
                dx = hist[-1][0]-hist[0][0]
                dy = hist[-1][1]-hist[0][1]
                if math.hypot(dx, dy) > 25.0:
                    course = math.degrees(math.atan2(dy, dx))
            w = push
            if course is not None:
                w += KP_COURSE*math.radians(wrap(want_course - course))
            if abs(xtrack) > HOLD_MM:
                w += -KP_XTRACK*xtrack
            tw = Twist()
            tw.linear.x = -V_REV
            tw.angular.z = max(-W_MAX, min(W_MAX, w))   # no flip - see header
            self.pub.publish(tw)
            now = time.time()
            if now - last_say > 1.5:
                last_say = now
                print('      (%5.0f,%5.0f) %4.0f of %4.0f mm, off line %+4.0f,'
                      ' w %+.2f%s'
                      % (q[0], q[1], gone, want_mm, xtrack, tw.angular.z,
                         ('  leaning %s' % ('left' if push > 0 else 'right'))
                         if push else ''), flush=True)
            time.sleep(0.02)
        self.stop()
        return False, 'ran out of time'


def main():
    go = '--go' in sys.argv
    # --aim: PIVOT ONTO THE REVERSE LINE BEFORE BACKING UP. Off by default,
    # because M1 does not need it and should not pay for it.
    #
    # M1's outbound ends with the nose still pointing at the marker, so the way
    # home is directly behind and reversing retraces the same track. M3 is
    # different: its goal is chosen on an arc and the run ends with a facing
    # pivot, so the nose finishes ~38 deg off the line home. Reversing from
    # there would travel 38 deg off course, and the cross-track controller
    # saturates at W_MAX long before it can take that out - measured, a 2.4 deg
    # mismatch already cost 58 mm over 1375 mm.
    #
    # So for M3 the tail is aimed down the line first. The pivot only happens
    # when it is worth more than MIN_PIVOT, since below that the chassis coasts
    # further than the request.
    aim_first = '--aim' in sys.argv
    nums = []
    for a in sys.argv[1:]:
        try:
            nums.append(float(a))
        except ValueError:
            pass

    lock = open('/tmp/fpms_commander.lock', 'w')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        print('  another commander holds the wheels')
        return 1

    rclpy.init()
    n = Rover()
    n.start_spinning()
    t0 = time.time()
    while time.time()-t0 < 8.0 and (n.ap is None or n.sc is None):
        time.sleep(0.05)
    q = n.pose()
    if q is None or n.sc is None:
        print('  no pose or no scan - is slam up?')
        return 1

    src = None
    if len(nums) >= 2:
        sx, sy = nums[0], nums[1]
        src = 'given on the command line'
        want = math.hypot(sx-q[0], sy-q[1])
    else:
        try:
            j = json.load(open(JOURNEY))
            sx, sy = j['start'][0], j['start'][1]
            want = float(j.get('driven_mm') or math.hypot(sx-q[0], sy-q[1]))
            src = 'from the journey %s wrote' % j.get('by', 'the outbound')
        except Exception as e:
            print('  no journey file (%s) and no coordinate given.' % e)
            print('  pass the outbound start, e.g.  retrace.py --go 228 218')
            return 1

    print('=' * 68)
    print('  RETRACE   -   reverse the exact outbound distance, then face %.0f'
          % FACE_HDG)
    print('=' * 68)
    print('  rover at      (%.0f, %.0f) heading %.1f' % q)
    print('  outbound from (%.0f, %.0f)   [%s]' % (sx, sy, src))
    print('  it drove %.0f mm out, so it reverses %.0f mm' % (want, want))
    print('  straight-line distance back from here: %.0f mm'
          % math.hypot(sx-q[0], sy-q[1]))
    back = wrap(math.degrees(math.atan2(sy-q[1], sx-q[0])))
    print('  the line back lies at %.1f deg; reversing on this heading '
          'travels at %.1f' % (back, wrap(q[2] + 180.0)))
    print('  so it needs %+.1f deg of correction, held live off the line'
          % wrap(back - wrap(q[2] + 180.0)))
    if not go:
        print('\n  (nothing moved - pass --go)')
        return 0

    if aim_first:
        aim = wrap(back + 180.0)
        need = wrap(aim - q[2])
        print('\n--- aim the tail down the line home ---')
        print('    the line back is %.1f, so the tail wants the nose at %.1f'
              % (back, aim))
        if abs(need) < MIN_PIVOT:
            print('    only %+.1f deg off - leaving it to the line hold'
                  % need)
        else:
            ok, why = n.pivot(aim, 'aim down the line')
            if not ok:
                print('    could not aim: %s - reversing anyway, the line '
                      'hold will have to work harder' % why)
            q = n.pose() or q

    print('\n--- 1/2  reverse %.0f mm ---' % want)
    ok, why = n.reverse(sx, sy, want)
    print('  %s' % why)
    q = n.pose() or q
    print('  now (%.0f, %.0f) hdg %.1f  -  %.0f mm from the outbound start'
          % (q[0], q[1], q[2], math.hypot(sx-q[0], sy-q[1])))

    print('\n--- 2/2  face forward (%.0f deg) ---' % FACE_HDG)
    n.pivot(FACE_HDG, 'face forward')
    q = n.pose() or q
    print('\n' + '=' * 68)
    print('  DONE. (%.0f, %.0f) heading %.1f' % q)
    print('  %.0f mm from the outbound start, %.1f deg off %.0f'
          % (math.hypot(sx-q[0], sy-q[1]), abs(wrap(FACE_HDG-q[2])), FACE_HDG))
    print('=' * 68)
    n.stop()
    sys.stdout.flush()
    return 0


if __name__ == '__main__':
    try:
        rc = main()
    finally:
        sys.stdout.flush()
        sys.stderr.flush()
    os._exit(rc)
