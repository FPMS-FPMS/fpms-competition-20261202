#!/usr/bin/env python3
"""DRIVE HOME PROPERLY: lidar-corrected, burst-closed, and it does not give up.

    ~/home-drive            measure and print the plan, move nothing
    ~/home-drive --go       drive it
    ~/home-drive --go --tol 25    tighter than the default 40 mm

WHY THE OTHER WAYS FAILED, measured 2026-10-17:

  go_home stops itself: "close enough: 222 mm from HOME after 2 tries, not
  shuffling further". That guard exists because its short legs overshoot and
  crab - leg 3 asked for 181 mm, delivered 211 mm, and landed FURTHER out -
  so shuffling genuinely made things worse. But 222 mm is not home.

  And every attempt drove on a frame that was drifting. The pose reported
  "40 mm from HOME" while the rover was outside the arena, so the driving was
  converging accurately onto the wrong point. Fixing the drive without fixing
  the frame cannot work.

SO THIS DOES BOTH, ALTERNATELY:

  1  CORRECT THE FRAME from the one thing that does not move - the object on
     the mat, whose arena coordinates were measured from an operator-confirmed
     HOME. Proven: a 146 mm error came down to 28 mm this way, and the
     landmark then landed 16-28 mm from its reference.
  2  DRIVE A LITTLE, in bursts. This chassis has no slow speed: duty 50 for
     0.6 s moved 24 mm and for 2.0 s moved 1196 mm, so a burst is the only
     way to place it. 80-220 ms gives 50-170 mm steps, measured.
  3  MEASURE AT A STANDSTILL and go round again. Never steer on a pose read
     while moving: it lags, then jumps.

It stops with a ZERO TWIST, never ~/estop - estop kills drive_node and all of
Nav2 by design, which would leave nothing able to finish the job.
"""
import json
import math
import os
import subprocess
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan

HERE = os.path.dirname(os.path.realpath(__file__))
Q = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
LM_F = os.path.expanduser('~/.fpms_landmarks.json')
HOME = (223.0, 316.0, 90.0)
TOL_MM = 40.0
ROUNDS = 8
V = 0.40                     # duty ~47
BURST_MIN, BURST_MAX = 0.07, 0.22
SETTLE_S = 0.8
NEED_AHEAD_MM = 330.0
MAT_W, MAT_H, HALF = 1300.0, 1950.0, 145.0
LASER_YAW = 6.0848
SELF_LO, SELF_HI = 90.0, 150.0
CELL = 50.0
LM_MIN_CELLS = 3
LM_MAX_OFF = 420.0           # past this it is a different object, not a shift
AIM_TOL_DEG = 6.0
PASSED_MM = 12.0             # any burst that loses this much ground overshot
FIX_GAIN = 0.5               # how much of a one-landmark fix to believe
FIX_MAX_MM = 120.0           # and the most it may move the frame at once
# How far off the bearing to HOME this will drive when it CANNOT turn - see
# the note at the refusal below. Short bursts at this error add cross-track
# slowly and every round re-measures, so it converges anyway.
# 45, not 35. Measured 2026-10-17: the rover sat at (188,266) with 188 mm of
# carpet to the nearest edge, so ~/spin refused to turn - correctly, a body
# corner sweeps 200 - and the aim to HOME was 39 deg off, four degrees over
# this cap. Everything then refused at once and it was trapped: too close to
# turn, too skewed to drive, too near the boundary for the planner to find a
# start. The turn guard is right and stays; this cap is the one that was too
# tight. HOME lay up and to the RIGHT, so driving at 39 deg of error moves
# away from BOTH edges, which is the escape.
DRIVE_WITHOUT_AIM_DEG = 45.0


def yaw_of(o):
    return math.degrees(math.atan2(2.0 * (o.w * o.z + o.x * o.y),
                                   1.0 - 2.0 * (o.y * o.y + o.z * o.z)))


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


class Driver(Node):
    def __init__(self):
        super().__init__('home_drive')
        self.ap = self.sc = self.od = None
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 self._ap, Q)
        self.create_subscription(LaserScan, '/scan_fixed', self._sc, Q)
        self.create_subscription(Odometry, '/odom', self._od, Q)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self._stop = threading.Event()
        threading.Thread(target=self._spin, daemon=True).start()

    def _spin(self):
        while not self._stop.is_set():
            try:
                rclpy.spin_once(self, timeout_sec=0.05)
            except Exception:
                break

    def _ap(self, m):
        p = m.pose.position
        self.ap = (p.x, p.y, yaw_of(m.pose.orientation))

    def _sc(self, m):
        self.sc = m

    def _od(self, m):
        p = m.pose.pose.position
        self.od = (p.x * 1000.0, p.y * 1000.0)

    def wait(self, t=10.0):
        t0 = time.time()
        while time.time() - t0 < t:
            if self.ap is not None and self.sc is not None:
                return True
            time.sleep(0.05)
        return False

    def ahead(self, half_deg=28.0):
        """Least range in the forward sector, mm. Self-returns excluded BY
        ANGLE: every close one sits between +90 and +150 deg."""
        sc = self.sc
        if sc is None:
            return None
        best = None
        for k, r in enumerate(sc.ranges):
            mm = r * 1000.0
            if not (math.isfinite(r) and mm > 35.0 and r < sc.range_max):
                continue
            a = math.degrees(sc.angle_min + k * sc.angle_increment) + LASER_YAW
            deg = wrap(a)
            if SELF_LO <= deg <= SELF_HI:
                continue
            if abs(deg) <= half_deg and (best is None or mm < best):
                best = mm
        return best

    def cells(self, seconds=2.5, frac=0.18):
        """Solid cells on the mat, in arena mm. One scan is mostly noise."""
        import collections
        acc = collections.Counter()
        nsc = 0
        t0 = time.time()
        while time.time() - t0 < seconds:
            sc, p = self.sc, self.ap
            if sc is not None and p is not None:
                nsc += 1
                for k, r in enumerate(sc.ranges):
                    mm = r * 1000.0
                    if not (math.isfinite(r) and mm > 35.0
                            and r < sc.range_max):
                        continue
                    a = (sc.angle_min + k * sc.angle_increment
                         + math.radians(LASER_YAW))
                    if SELF_LO <= wrap(math.degrees(a)) <= SELF_HI:
                        continue
                    th = math.radians(p[2]) + a
                    x = p[0] + mm * math.cos(th)
                    y = p[1] + mm * math.sin(th)
                    if 0.0 <= x <= MAT_W and 0.0 <= y <= MAT_H:
                        acc[(int(x // CELL) * CELL,
                             int(y // CELL) * CELL)] += 1
            time.sleep(0.05)
        if nsc < 8:
            return [], nsc
        thr = max(2, int(frac * nsc))
        return ([(cx + CELL / 2.0, cy + CELL / 2.0)
                 for (cx, cy), c in acc.items() if c >= thr], nsc)

    def stop(self):
        z = Twist()
        for _ in range(10):
            self.pub.publish(z)
            time.sleep(0.03)

    def burst(self, secs, sign=1.0):
        tw = Twist()
        tw.linear.x = V * sign
        t0 = time.time()
        while time.time() - t0 < secs:
            self.pub.publish(tw)
            time.sleep(0.04)
        self.stop()
        time.sleep(SETTLE_S)


def landmarks():
    try:
        return json.load(open(LM_F))['landmarks']
    except Exception:
        return {}


def frame_fix(n, go):
    """Correct the arena frame from the fixed object(s). Returns the offset
    applied, or None. ONE match can be a different object displaced, so a
    single landmark is accepted only when its shift is small enough to be a
    drift rather than a mix-up."""
    refs = landmarks()
    if not refs:
        print('    no landmark file - skipping the frame check')
        return None
    cells, nsc = n.cells()
    if not cells:
        print('    only %d scans, no solid cells - skipping the frame check'
              % nsc)
        return None
    # single-link clustering
    groups = []
    left = list(cells)
    while left:
        g = [left.pop()]
        grew = True
        while grew:
            grew = False
            for c in list(left):
                if any(math.hypot(c[0] - h[0], c[1] - h[1]) <= 180.0
                       for h in g):
                    g.append(c)
                    left.remove(c)
                    grew = True
        if len(g) >= LM_MIN_CELLS:
            groups.append((sum(h[0] for h in g) / len(g),
                           sum(h[1] for h in g) / len(g), len(g)))
    if not groups:
        print('    nothing solid enough to match (%d cells, %d scans)'
              % (len(cells), nsc))
        return None
    pairs = []
    for nm, v in refs.items():
        rx, ry = v[0], v[1]
        best = min(groups, key=lambda c: math.hypot(c[0] - rx, c[1] - ry))
        off = math.hypot(best[0] - rx, best[1] - ry)
        if off <= LM_MAX_OFF:
            pairs.append((nm, rx, ry, best[0], best[1], off))
    if not pairs:
        print('    every match is over %.0f mm - not trusting it'
              % LM_MAX_OFF)
        return None
    dx = sum(p[3] - p[1] for p in pairs) / len(pairs)
    dy = sum(p[4] - p[2] for p in pairs) / len(pairs)
    # DAMP IT, because one landmark is a noisy witness. Measured across two
    # rounds of the same drive it reported 37 mm and then 84 mm of error from
    # the same object, and applying the second in full moved the frame - and
    # therefore the target - by 83 mm mid-run. A gain below one removes real
    # drift over successive rounds while refusing to chase the noise, and the
    # cap stops a single bad match from relocating the arena.
    if len(pairs) < 2:
        mag = math.hypot(dx, dy)
        if mag > FIX_MAX_MM:
            # REFUSE, do not scale. A single landmark reporting this much is
            # almost certainly a DIFFERENT OBJECT, not the same one displaced:
            # measured 2026-10-17, after squaring up at HOME the rover saw a
            # cluster at (482,996) against a reference at (225,1025) and the
            # scaled version of that match moved the frame 60 mm for nothing.
            # Scaling an untrustworthy measurement is still trusting it.
            print('    one landmark is %.0f mm out - that is a different '
                  'object, not drift. Leaving the frame alone.' % mag)
            return None
        dx, dy = dx * FIX_GAIN, dy * FIX_GAIN
    for nm, rx, ry, sx, sy, off in pairs:
        print('    %s ref (%4.0f,%4.0f) seen (%4.0f,%4.0f) off %3.0f mm'
              % (nm, rx, ry, sx, sy, off))
    if math.hypot(dx, dy) < 15.0:
        print('    frame is within 15 mm - leaving it alone')
        return (0.0, 0.0)
    print('    frame off by (%+.0f, %+.0f) -> rover is really (%+.0f, %+.0f)'
          % (dx, dy, -dx, -dy))
    if not go:
        return (-dx, -dy)
    r = subprocess.run(['python3', os.path.join(HERE, 'pose_nudge.py'),
                        '--dx', '%.1f' % -dx, '--dy', '%.1f' % -dy, '--go'],
                       capture_output=True, text=True, timeout=120)
    for ln in (r.stdout or '').splitlines():
        if 'pose now reads' in ln:
            print('    %s' % ln.strip())
    return (-dx, -dy)


def turn_to(hdg):
    """Turn with ~/spin and SAY WHETHER IT WORKED.

    This used to return nothing, and the caller drove on the assumption that
    the turn had happened. Measured 2026-10-17: asked for a 166 deg turn at
    y = 1787, where a 200 mm corner sweep reaches past the mat edge, ~/spin
    printed no result at all - refused or failed - and the next burst drove
    63 mm FURTHER from home because nothing had checked.
    """
    r = subprocess.run(['python3', os.path.join(HERE, 'spin_turn.py'),
                        '--to', '%.2f' % hdg, '--go'],
                       capture_output=True, text=True, timeout=300)
    saw = False
    for ln in (r.stdout or '').splitlines():
        t = ln.strip()
        if any(k in t for k in ('LiDAR confirms', 'error', 'body moved',
                                'inside the coast')):
            print('      %s' % t)
            saw = True
    if not saw:
        tail = [x.strip() for x in (r.stdout or '').splitlines() if x.strip()]
        print('      the turn produced no result: %s'
              % (tail[-1] if tail else 'no output at all'))
    return saw


def main():
    go = '--go' in sys.argv
    tol = TOL_MM
    for i, a in enumerate(sys.argv):
        if a == '--tol' and i + 1 < len(sys.argv):
            tol = float(sys.argv[i + 1])
    rclpy.init()
    n = Driver()
    try:
        if not n.wait():
            print('  no pose or scan feed'); return 1
        print('=' * 68)
        print('  DRIVE HOME   lidar-corrected, burst-closed, tol %.0f mm' % tol)
        print('=' * 68)
        mmps = None
        for rnd in range(1, ROUNDS + 1):
            print('\n  round %d' % rnd)
            frame_fix(n, go)
            p = n.ap
            d = math.hypot(HOME[0] - p[0], HOME[1] - p[1])
            brg = math.degrees(math.atan2(HOME[1] - p[1], HOME[0] - p[0]))
            print('    at (%.0f, %.0f) hdg %.1f - %.0f mm from HOME, bearing '
                  '%.1f' % (p[0], p[1], p[2], d, brg))
            if d <= tol:
                print('    within %.0f mm' % tol)
                break
            if not go:
                print('    (nothing moved - pass --go)')
                return 0
            # FORWARD OR REVERSE, whichever needs the SMALLER turn.
            #
            # Driving forward is preferable - the scanner looks that way, so
            # the corridor check only means something going forwards - but not
            # at any price. HOME is usually behind after a marker run, and
            # insisting on forward asked for a 166 deg turn at y = 1787 where
            # the corner sweep reaches off the mat. ~/spin refused it, and
            # go_home's own long legs are reverse for exactly this reason.
            e_fwd = wrap(brg - p[2])
            e_rev = wrap(brg + 180.0 - p[2])
            if abs(e_fwd) <= abs(e_rev):
                sign, aim, err = 1.0, brg, e_fwd
            else:
                sign, aim, err = -1.0, wrap(brg + 180.0), e_rev
            print('    %s, turn %+.1f deg to %.1f'
                  % ('forward' if sign > 0 else 'REVERSE', err, aim))
            if abs(err) > AIM_TOL_DEG:
                turned = turn_to(aim)
                if turned:
                    p = n.ap
                    if abs(wrap(aim - p[2])) > AIM_TOL_DEG * 2.0:
                        print('    still %.1f deg off the aim after turning - '
                              'stopping rather than driving sideways'
                              % wrap(aim - p[2]))
                        break
                    brg = math.degrees(math.atan2(HOME[1] - p[1],
                                                  HOME[0] - p[0]))
                    err = wrap((brg if sign > 0 else brg + 180.0) - p[2])
                elif abs(err) <= DRIVE_WITHOUT_AIM_DEG:
                    # IT CANNOT TURN HERE, AND IT DOES NOT NEED TO.
                    #
                    # ~/spin refuses near an edge, correctly: "only 113 mm of
                    # carpet to the nearest edge and a body corner sweeps
                    # 200". That refusal is what stops a wheel going off the
                    # mat. But a rover boxed against an edge is not stuck - it
                    # can still drive the axis it is already pointing along,
                    # and here that axis was 13 deg off the bearing to HOME
                    # and pointed AWAY from the edge. So take the refusal,
                    # keep the heading, and drive anyway while the error is
                    # small enough that short bursts cannot do harm. The next
                    # round re-aims once there is room to turn.
                    print('    cannot turn here, but the current axis is only '
                          '%.1f deg off - driving it and re-aiming later'
                          % err)
                else:
                    print('    cannot turn, and the current axis is %.1f deg '
                          'off - more than the %.0f deg this will drive '
                          'unaimed. Stopping.'
                          % (err, DRIVE_WITHOUT_AIM_DEG))
                    break
            if sign > 0:
                ah = n.ahead()
                if ah is not None and ah < NEED_AHEAD_MM:
                    print('    only %.0f mm ahead, need %.0f - stopping here'
                          % (ah, NEED_AHEAD_MM))
                    break
            else:
                # NO CORRIDOR CHECK BACKWARDS, and that is stated rather than
                # hidden: the only guards on a reverse leg are the mat bounds
                # and the burst length, which is why the bursts stay short.
                print('    (reversing - no scan behind; mat bounds and short '
                      'bursts are the only guards)')
            moved = 0.0
            for b in range(1, 10):
                p = n.ap
                left = math.hypot(HOME[0] - p[0], HOME[1] - p[1])
                if left <= tol:
                    break
                want = min(left, 260.0)
                secs = (max(BURST_MIN, min(BURST_MAX, want / mmps))
                        if mmps else 0.10)
                a0 = n.ap
                n.burst(secs, sign)
                a1 = n.ap
                step = math.hypot(a1[0] - a0[0], a1[1] - a0[1])
                if step > 3.0:
                    rate = step / secs
                    mmps = rate if mmps is None else 0.5 * (mmps + rate)
                moved += step
                nl = math.hypot(HOME[0] - a1[0], HOME[1] - a1[1])
                print('      burst %.2f s -> %5.1f mm   now (%4.0f,%4.0f) '
                      '%4.0f mm to HOME' % (secs, step, a1[0], a1[1], nl))
                if not (HALF < a1[0] < MAT_W - HALF
                        and HALF < a1[1] < MAT_H - HALF):
                    print('      at the edge of the drivable area - stopping')
                    n.stop()
                    return 1
                if nl > left + PASSED_MM:
                    # IT HAS GONE PAST. This tolerated +60 mm, which let it
                    # run 60 -> 96 -> 148 mm straight through HOME and into
                    # the left edge, because each single step looked
                    # acceptable. A burst that increases the distance at all
                    # means the target is now behind, and the answer is to
                    # re-aim, never to push on.
                    print('      PAST HOME - %.0f mm now against %.0f before. '
                          're-aiming' % (nl, left))
                    break
                if step <= 3.0:
                    print('      nothing moved (breakaway) - longer burst')
                    mmps = None
        n.stop()
        p = n.ap
        d = math.hypot(HOME[0] - p[0], HOME[1] - p[1])
        if go and d <= tol * 3.0 and abs(wrap(p[2] - HOME[2])) > 3.0:
            print('\n  squaring on %.0f' % HOME[2])
            turn_to(HOME[2])
        print('\n  final frame check')
        frame_fix(n, go)
        p = n.ap
        d = math.hypot(HOME[0] - p[0], HOME[1] - p[1])
        print('\n' + '=' * 68)
        print('  (%.0f, %.0f) hdg %.1f  -  %.0f mm from HOME, %.1f deg off'
              % (p[0], p[1], p[2], d, wrap(p[2] - HOME[2])))
        print('=' * 68)
        return 0 if d <= tol * 2.0 else 1
    finally:
        try:
            n.stop()
            n._stop.set()
            n.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    sys.exit(main())
