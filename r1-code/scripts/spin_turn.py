#!/usr/bin/env python3
"""STATIONARY TURN: all four wheels, closed on the IMU, confirmed by the LiDAR.

    ~/spin -90            what it would do, moves nothing
    ~/spin -90 --go       turn 90 degrees RIGHT
    ~/spin 45 --go        turn 45 degrees LEFT
    ~/spin --to 0 --go    turn to an absolute arena heading

WHY THIS EXISTS, AND WHAT IT REPLACES. The old turn stopped short of its
target, stopped the wheels, waited for slam to settle, re-read, and tried
again - up to three times. Timing whole calls like that gave 0.78-1.45 deg/s
and the conclusion that this chassis cannot turn on the spot, which was wrong:
it was measuring the wrapper, not the rover.

MEASURED ON THE CHASSIS, 2026-10-17, one continuous 1.5 s command each way:

    RIGHT  m1 +405  m2 +659  m3 -1072  m4  -37   +13.04 deg,   3 mm drift
    LEFT   m1 -550  m2 -399  m3   +36  m4 +483   -10.78 deg, 140 mm drift

So: 8.7 deg/s right and 7.2 deg/s left, with a clean 3 mm of translation to
the right. Roughly six times what the old wrapper achieved. A 90 degree turn
is about eleven seconds of CONTINUOUS command - so this commands continuously
and never lets go until the angle is there.

THE WHEELS DO NOT SHARE THE WORK, and that is expected rather than broken. On
each spin one right-side wheel turns 10-30x the counts of its partner, and
WHICH one swaps with direction: m3 did 1072 turning right while m4 did 37, and
m4 did 483 turning left while m3 did 36. The big number is a wheel
free-spinning without grip; the small one is gripping and being scrubbed
round. Both motors work. Nothing here tries to equalise them - it is a skid
turn and scrub is how it happens.

LEFT AND RIGHT ARE CALIBRATED SEPARATELY because they measurably differ: 8.7
against 7.2 deg/s, and 3 mm against 140 mm of drift. One set of numbers for
both directions would be wrong for each.

THE IMU DRIVES, THE LIDAR JUDGES. The gyro is read at 24 Hz and integrated to
close the loop while moving, because slam lags and then jumps mid-rotation -
it once reported +1.7 deg through a +30 deg turn. Once stopped and settled,
slam's scan-matched pose is the truth the result is measured against, and it
is what the saved calibration is fitted to.
"""
import json
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped, Twist
from sensor_msgs.msg import Imu, LaserScan

import turn_sense

Q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
CAL_F = os.path.expanduser('~/.fpms_spin_cal.json')

W_SPIN = 0.35         # see below; overridable with --w
# HOW w BECOMES DUTY, and why this is 0.35 and not 0.9.
#
# drive_node maps the angular command with its OWN scale as of 2026-10-17:
#
#     duty = (w / cmd_vel_ang_full_scale) * MAX_PWM * 0.5  =  w * 200
#
# so anything at or above w=0.5 saturates at duty 100. Before that fix the
# divisor was the LINEAR constant (0.854), so w=0.9 arrived as duty 53 and
# M3 never broke away at all - 52 encoder counts against the 3953 it does
# now. Raising the duty to 100 fixed the stall but spins at ~30 deg/s, which
# is too fast to stop accurately and too fast for slam to track (it has to
# scan-match 3 deg per scan in a 1.3x1.95 m arena).
#
#     w 0.30 -> duty 60     w 0.40 -> duty 80
#     w 0.35 -> duty 70     w 0.50 -> duty 100  (~30 deg/s, too fast)
#
# 0.35 keeps duty 70: well clear of the breakaway floor - M2 needs ~1.5 s to
# break away at 60 and never moves at 26 - without the speed.
LOOP = 0.02           # 50 Hz command, well above the 24 Hz gyro
# PULSED, because this chassis cannot turn smoothly AND slowly.
#
# Measured 2026-10-17, continuous command:
#
#     duty 70-100  smooth, but 43-49 deg/s - too fast to stop accurately
#     duty 50      STICK-SLIP: builds torque, breaks loose, stalls, repeats
#
# The duty-50 run is the warning. It really turned 154.8 deg while the gyro
# integrated only 23.9 - the slips are violent enough to outrun the sensor -
# so the loop never saw the rotation and kept commanding until it had
# overshot by 64.8 deg. Slow duty does not give a slow turn, it gives a loop
# flying blind.
#
# So hold the duty ABOVE the floor and shorten the TIME instead: bursts at
# duty 70 with a pause between, gyro read while it coasts to a stop. The
# burst TAPERS as the target approaches - long steps while there is distance
# to cover, short ones for the last few degrees - so the effective rate is
# ~12-18 deg/s with the resolution of a 4 deg step, and every burst is above
# breakaway where the gyro can still follow it.
BURST_MAX = 0.20      # longest burst, seconds
BURST_MIN = 0.06      # shortest, for the final degrees
PAUSE_S = 0.90        # between bursts; long enough for SLAM to settle
# GYRO SCALE, MEASURED 2026-10-17 against slam over 5 identical bursts:
#
#     burst   slam      gyro
#       1   -11.02    -22.00
#       2   -10.83    -22.73
#       3   -11.42    -24.21
#       4   -10.90    -24.10
#       5   -11.12    -24.12
#     total -55.29   -117.15   = x2.119
#
# The raw gyro over-reads by 2.12, steady to a few percent - a full-scale
# mismatch in the driver (a +-250 dps part read as +-500 is exactly 2x), not
# noise. Every gyro-closed turn before this over-counted its rotation by more
# than double, which is why they all stopped short of target.
GYRO_SCALE = 0.472    # 1 / 2.119
# The scan matcher in turn_sense reads 0.86 of slam and threw one burst at
# 0.39 out of five. It stays as an independent CROSS-CHECK - it can catch
# slam jumping, which slam cannot do for itself - but it is not the primary.
SCAN_VS_SLAM = 0.86
TOL_DEG = 2.0         # slam-confirmed tolerance
MIN_USEFUL = 3.0      # below this the coast alone overshoots; leave it
# DRIFT NULLING. A 90 deg turn walks the body 123-221 mm - more bursts, more
# start-stop ratcheting - and a turn that ends 22 cm from where it began is
# not a stationary turn. Measured on the 0.79 deg run:
#
#     start (223,316) -> end (435,253), offset (+212, -63)
#     final heading 0.80 deg, so 212 mm lies ALONG it and 63 mm across
#
# The along component is drivable: this chassis holds a straight line in
# REVERSE (trailing wheels self-centre; leading wheels amplify an error), so
# backing out that component should leave only the cross term. The cross
# component is NOT drivable without another turn, which would drift again -
# so it is reported, not chased.
PARK_V = 0.14         # slow; this is a trim move, not a drive
PARK_TOL_MM = 25.0
PARK_MAX_MM = 420.0   # refuse anything larger: that is not drift
SETTLE_S = 1.2        # slam needs a standstill before it can be believed
CORNER_MM = 200.0     # a body corner's sweep radius - it must stay on carpet
MAT_W, MAT_H = 1300.0, 1950.0

DEFAULT_CAL = {           # measured 2026-10-17, see the module docstring
    'left':  {'rate': 7.2, 'coast': 2.0, 'scale': 1.0},
    'right': {'rate': 8.7, 'coast': 2.0, 'scale': 1.0},
}


def wrap(d):
    return (d + 180.0) % 360.0 - 180.0


def load_cal():
    try:
        c = json.load(open(CAL_F))
        for k in ('left', 'right'):
            if k not in c:
                c[k] = dict(DEFAULT_CAL[k])
        return c
    except Exception:
        return {k: dict(v) for k, v in DEFAULT_CAL.items()}


def save_cal(c):
    try:
        json.dump(c, open(CAL_F, 'w'), indent=1)
    except Exception:
        pass


class Spinner(Node):
    def __init__(self):
        super().__init__('spin_turn')
        self.pose = None
        self.pose_t = 0.0
        self.gyro = 0.0          # integrated degrees
        self.gz_t = None
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 self._pose, Q)
        self.create_subscription(Imu, '/imu/data_raw', self._imu, Q)
        self._prof_latest = None
        self._prof_still = None
        self._scan_seq = 0
        self.scan_rot = 0.0      # degrees, from the room itself
        self.scan_q = 0.0
        self.scan_bad = 0
        self.scan_warn = ''
        self.create_subscription(LaserScan, '/scan_fixed', self._scan, Q)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def _pose(self, m):
        q = m.pose.orientation
        self.pose = (m.pose.position.x, m.pose.position.y,
                     math.degrees(math.atan2(2.0 * (q.w * q.z),
                                             1.0 - 2.0 * q.z * q.z)))
        self.pose_t = time.time()

    def _scan(self, m):
        """Keep the latest profile. Matching happens only at a STANDSTILL.

        Matching every scan as it arrives was tried first and under-read
        badly: scan -19.7 deg against gyro -44.7 on the same turn. Two
        reasons, both inherent to doing it while moving:

          - the LiDAR takes 100 ms per revolution, so at ~45 deg/s the body
            turns 4.5 deg WHILE the scan is being captured. The profile is
            smeared by the very motion being measured.
          - a match below quality has to be discarded, and the rotation that
            happened during that interval is then lost for good, so the
            accumulator reads low and never recovers.

        The pulsed turn stops between bursts, so the honest measurement is
        settled-profile against settled-profile: no smear, nothing skipped,
        and the gyro covers the motion in between.
        """
        self._prof_latest = turn_sense.profile(m)
        self._scan_seq += 1

    def still_sample(self, timeout=0.6):
        """At a standstill: match the last settled profile to a fresh one.

        Returns the increment in degrees, or None if no usable match. Waits
        for a scan that STARTED after this call, so the profile cannot be one
        captured during the burst that just ended.
        """
        want = self._scan_seq + 2          # +2: discard any in-flight scan
        t0 = time.time()
        while self._scan_seq < want and time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.02)
        pr = self._prof_latest
        if pr is None:
            return None
        if self._prof_still is None:
            self._prof_still = pr
            return 0.0
        sh, q, _n = turn_sense.best_shift(self._prof_still, pr)
        if sh is None or q < 0.15:
            self.scan_bad += 1
            return None
        self._prof_still = pr
        self.scan_rot += sh
        self.scan_q = q
        return sh

    def _imu(self, m):
        now = time.time()
        if self.gz_t is not None:
            dt = now - self.gz_t
            if 0.0 < dt < 0.25:          # bound it; a gap would be fiction
                self.gyro += math.degrees(m.angular_velocity.z) * dt
        self.gz_t = now

    def spin_once_for(self, t):
        t0 = time.time()
        while time.time() - t0 < t:
            rclpy.spin_once(self, timeout_sec=0.01)

    def wait_pose(self, t=6.0):
        t0 = time.time()
        while time.time() - t0 < t:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.pose is not None and self.gz_t is not None:
                return self.pose
        return None

    def halt(self):
        z = Twist()
        for _ in range(20):
            self.pub.publish(z)
            rclpy.spin_once(self, timeout_sec=0.01)

    def settle(self, t=SETTLE_S):
        """slam must be read at a STANDSTILL; it lags and jumps while moving."""
        self.spin_once_for(t)

    def null_drift(self, start, tol=PARK_TOL_MM):
        """Drive out the along-heading part of the drift. Returns a report.

        Closed on slam, like everything else that works on this rover. Only
        the component along the CURRENT heading is touched; the cross term
        would need another turn to remove and that would drift again.
        """
        p0 = self.pose
        if p0 is None:
            return {'ok': False, 'why': 'no pose'}
        h = math.radians(p0[2])
        dx = p0[0] - start[0]
        dy = p0[1] - start[1]
        along = dx * math.cos(h) + dy * math.sin(h)
        cross = -dx * math.sin(h) + dy * math.cos(h)
        if abs(along) < tol:
            return {'ok': True, 'skipped': True, 'along': along,
                    'cross': cross, 'moved': 0.0}
        if abs(along) > PARK_MAX_MM:
            return {'ok': False, 'why':
                    '%.0f mm along-heading is not drift, it is a different '
                    'place' % along, 'along': along, 'cross': cross}
        # EDGE CHECK before moving: the carpet edge is invisible to the
        # LiDAR (it sees the floor beyond), so only the frame knows it.
        tgt = (start[0] + (-cross) * -math.sin(h),
               start[1] + (-cross) * math.cos(h))
        if min(tgt[0], MAT_W - tgt[0], tgt[1], MAT_H - tgt[1]) < CORNER_MM:
            return {'ok': False, 'why':
                    'nulling %.0f mm would put the body within %.0f mm of the '
                    'carpet edge' % (along, CORNER_MM), 'along': along,
                    'cross': cross}
        sign = -1.0 if along > 0 else 1.0     # drive opposite the offset
        tw = Twist()
        tw.linear.x = PARK_V * sign
        t0 = time.time()
        cap = 3.0 + abs(along) / 40.0
        while time.time() - t0 < cap:
            rclpy.spin_once(self, timeout_sec=0.0)
            p = self.pose
            a = ((p[0] - start[0]) * math.cos(h)
                 + (p[1] - start[1]) * math.sin(h))
            if abs(a) <= tol or (a * along) < 0:   # nulled, or overshot
                break
            if min(p[0], MAT_W - p[0], p[1], MAT_H - p[1]) < CORNER_MM * 0.6:
                break
            self.pub.publish(tw)
            time.sleep(LOOP)
        self.halt()
        self.settle(0.9)
        p1 = self.pose
        dx = p1[0] - start[0]
        dy = p1[1] - start[1]
        return {'ok': True,
                'along': dx * math.cos(h) + dy * math.sin(h),
                'cross': -dx * math.sin(h) + dy * math.cos(h),
                'was_along': along, 'was_cross': cross,
                'moved': math.hypot(p1[0] - p0[0], p1[1] - p0[1]),
                'resid': math.hypot(dx, dy)}

    def turn(self, rel_deg, go=True):
        """Turn rel_deg (positive = LEFT). Returns a dict of what happened."""
        q0 = self.pose
        y0 = q0[2]
        want = wrap(rel_deg)
        key = 'left' if want > 0 else 'right'
        cal = load_cal()
        c = cal[key]

        room = min(q0[0], MAT_W - q0[0], q0[1], MAT_H - q0[1])
        if room < CORNER_MM:
            return {'ok': False, 'why':
                    'only %.0f mm of carpet to the nearest edge and a body '
                    'corner sweeps %.0f - turning here risks putting a wheel '
                    'off the mat, which is how this rover has turned the '
                    'WRONG WAY before' % (room, CORNER_MM)}
        if abs(want) < MIN_USEFUL:
            return {'ok': True, 'skipped': True, 'why':
                    '%.1f deg is inside the coast; not worth a turn'
                    % abs(want)}

        est = abs(want) / max(c['rate'], 0.5)
        print('  turning %+.1f deg (%s)   expect ~%.1f s at %.1f deg/s'
              % (want, key.upper(), est, c['rate']))
        print('  stopping %.1f deg short for coast, gyro scale %.3f'
              % (c['coast'], c['scale']))
        print('  w=%.2f -> duty %d of 100, pulsed %.0f-%.0f ms '
              'on / %.0f ms off'
              % (W_SPIN, int(W_SPIN * 200), BURST_MIN * 1000,
                 BURST_MAX * 1000, PAUSE_S * 1000))
        if not go:
            return {'ok': True, 'dry': True}

        stop_at = max(0.0, abs(want) - c['coast'])
        g0 = self.gyro
        self._prof_still = None
        self.still_sample()              # seed the cross-check reference
        s0 = self.scan_rot
        slam0 = self.pose[2]
        tw = Twist()
        tw.linear.x = 0.0
        tw.angular.z = math.copysign(W_SPIN, want)
        t0 = time.time()
        cap = 14.0 + 5.0 * est
        why = ''
        bursts = 0
        # WHO MEASURES WHAT, and why.
        #
        # SLAM DECIDES, read at a standstill after each burst. Measured over
        # five identical bursts it returned -11.02, -10.83, -11.42, -10.90,
        # -11.12 - it is the most repeatable thing on this rover, and the
        # 0.85 s pause exists so it can settle before being believed. It must
        # NEVER be read mid-rotation: it lags and then jumps, once reporting
        # +1.7 deg through a +30 deg turn.
        #
        # THE GYRO CARRIES, inside a burst, where nothing else is live. It is
        # scaled by GYRO_SCALE because raw it over-reads 2.12x.
        #
        # THE SCAN CROSS-CHECKS. It is the only source that can contradict
        # slam, and a turn that cannot catch its own reference going wrong is
        # how this rover drove 1.33 m un-owned once before.
        slam_turned = 0.0
        imu_at_still = 0.0
        while True:
            rclpy.spin_once(self, timeout_sec=0.0)
            imu_turned = (self.gyro - g0) * GYRO_SCALE * c['scale']
            use = slam_turned + (imu_turned - imu_at_still)
            left_deg = stop_at - abs(use)
            if left_deg <= 0.0:
                break
            el = time.time() - t0
            if el > cap:
                why = 'out of time after %.1f s with %.1f of %.1f deg' % (
                    el, abs(use), abs(want))
                break
            if bursts >= 2 and abs(use) > 6.0 and (use > 0) != (want > 0):
                self.halt()
                return {'ok': False, 'why':
                        'the body turned %+.1f against a %+.1f request - '
                        'jammed, not mis-signed' % (use, want)}
            p = self.pose
            if p is not None and min(p[0], MAT_W - p[0],
                                     p[1], MAT_H - p[1]) < CORNER_MM * 0.6:
                self.halt()
                return {'ok': False, 'why':
                        'drifted to %.0f mm from the carpet edge mid-turn'
                        % min(p[0], MAT_W - p[0], p[1], MAT_H - p[1])}
            # TAPER the burst to what is left, so the steps shrink as it
            # closes and no single blind push can commit the remainder.
            want_s = (left_deg * 0.6) / max(c['rate'], 1.0)
            burst = max(BURST_MIN, min(BURST_MAX, want_s))
            tb = time.time()
            while time.time() - tb < burst:
                self.pub.publish(tw)
                rclpy.spin_once(self, timeout_sec=0.0)
                time.sleep(LOOP)
            z = Twist()
            tp = time.time()
            while time.time() - tp < PAUSE_S:
                self.pub.publish(z)
                rclpy.spin_once(self, timeout_sec=0.0)
                time.sleep(LOOP)
            # STANDSTILL. Slam is now worth reading; so is the cross-check.
            slam_turned = wrap(self.pose[2] - slam0)
            imu_at_still = (self.gyro - g0) * GYRO_SCALE * c['scale']
            self.still_sample()
            scan_turned = (self.scan_rot - s0) / SCAN_VS_SLAM
            bursts += 1
            # DIVERGENCE: the cross-check exists to catch slam, so only act
            # on it once there is enough angle for the comparison to mean
            # something, and only when the scan match itself is sound.
            # The cross-check REPORTS, it does not veto. Measured against
            # slam it came in at 0.86x on one run and 1.6x on another, while
            # slam repeated to within 0.6 deg across five identical bursts.
            # Letting the least repeatable source stop the turn is backwards;
            # it is logged so a real divergence is visible afterwards.
            if bursts >= 3 and abs(slam_turned) > 12.0 and self.scan_q >= 0.3:
                gap = abs(scan_turned - slam_turned)
                if gap > 0.5 * abs(slam_turned):
                    self.scan_warn = (
                        'scan %+.1f vs slam %+.1f after %d bursts (%.1f deg '
                        'apart)' % (scan_turned, slam_turned, bursts, gap))
        drive_s = time.time() - t0
        self.halt()
        imu_at_stop = imu_turned
        self.settle()

        q1 = self.pose or q0
        slam_turned = wrap(q1[2] - y0)
        raw = (self.gyro - g0) * GYRO_SCALE
        coast = abs(slam_turned) - abs(imu_at_stop)
        drift = math.hypot(q1[0] - q0[0], q1[1] - q0[1])

        # LEARN, per direction, gently - one odd turn should not rewrite it
        if abs(raw) > 5.0 and raw * slam_turned > 0:
            ns = abs(slam_turned / raw)
            if 0.5 < ns < 2.0:
                c['scale'] = round(0.7 * c['scale'] + 0.3 * ns, 4)
        if -5.0 < coast < 15.0:
            c['coast'] = round(max(0.0, 0.7 * c['coast'] + 0.3 * coast), 2)
        if drive_s > 0.5:
            r = abs(slam_turned) / drive_s
            if 1.0 < r < 40.0:
                c['rate'] = round(0.7 * c['rate'] + 0.3 * r, 2)
        cal[key] = c
        save_cal(cal)

        return {'ok': True, 'want': want, 'imu': imu_at_stop,
                'scan': (self.scan_rot - s0) / SCAN_VS_SLAM,
                'scan_q': self.scan_q, 'scan_warn': self.scan_warn,
                'bursts': bursts, 'slam_live': slam_turned,
                'scan_bad': self.scan_bad,
                'slam': slam_turned, 'coast': coast, 'drift': drift,
                'seconds': drive_s, 'rate': abs(slam_turned) / max(drive_s, .01),
                'err': wrap(want - slam_turned), 'why': why,
                'from': q0, 'to': q1, 'cal': c}


def main():
    global W_SPIN
    go = '--go' in sys.argv
    rel = None
    absolute = None
    skip = set()
    for i, a in enumerate(sys.argv[1:], 1):
        if a == '--to' and i + 1 < len(sys.argv):
            absolute = float(sys.argv[i + 1])
            skip.add(i + 1)
        elif a == '--w' and i + 1 < len(sys.argv):
            W_SPIN = float(sys.argv[i + 1])
            skip.add(i + 1)
        elif i not in skip and a not in ('--go', '--to', '--w'):
            try:
                rel = float(a)
            except ValueError:
                pass

    rclpy.init()
    n = Spinner()
    try:
        if n.wait_pose() is None:
            print('  no pose or no IMU - is slam up?')
            return 1
        q0 = n.pose
        if absolute is not None:
            rel = wrap(absolute - q0[2])
        if rel is None:
            print('  usage: ~/spin <degrees>  or  ~/spin --to <heading>'
                  '   [--go]')
            return 2
        print('=' * 62)
        print('  STATIONARY TURN   all four wheels, IMU-closed, LiDAR-checked')
        print('=' * 62)
        print('  at (%.0f, %.0f) heading %.2f' % q0)

        r = n.turn(rel, go=go)
        if not r.get('ok'):
            print('\n  REFUSED: %s' % r['why'])
            return 1
        if r.get('skipped') or r.get('dry'):
            print('\n  %s' % r.get('why', '(nothing moved - pass --go)'))
            return 0

        # one correction, if the LiDAR says it is worth it
        if abs(r['err']) > TOL_DEG and abs(r['err']) >= MIN_USEFUL:
            print('\n  LiDAR says %.1f deg off - one correction' % r['err'])
            r2 = n.turn(r['err'], go=True)
            if r2.get('ok') and not r2.get('skipped'):
                r['slam'] = wrap(n.pose[2] - r['from'][2])
                r['err'] = wrap(r['want'] - r['slam'])
                r['drift'] = math.hypot(n.pose[0] - r['from'][0],
                                        n.pose[1] - r['from'][1])

        # NULL THE DRIFT: heading is right, now put the body back.
        park = None
        if '--no-park' not in sys.argv:
            park = n.null_drift((r['from'][0], r['from'][1]))

        q1 = n.pose
        print('\n  RESULT')
        print('    asked           %+.2f deg' % r['want'])
        print('    IMU measured    %+.2f deg  (gyro, while moving)'
              % r['imu'])
        if r.get('scan') is not None:
            print('    SCAN measured   %+.2f deg  (cross-check, quality %.2f)'
                  % (r['scan'], r.get('scan_q', 0.0)))
        if r.get('bursts'):
            print('    bursts          %d' % r['bursts'])
        if r.get('scan_warn'):
            print('    CROSS-CHECK DISAGREED: %s' % r['scan_warn'])
        print('    LiDAR confirms  %+.2f deg  (slam, at a standstill)'
              % r['slam'])
        print('    error           %+.2f deg' % r['err'])
        print('    coast after stop %.2f deg' % r['coast'])
        print('    took            %.1f s   (%.1f deg/s)'
              % (r['seconds'], r['rate']))
        print('    body moved      %.0f mm   (%.0f,%.0f) -> (%.0f,%.0f)'
              % (r['drift'], r['from'][0], r['from'][1], q1[0], q1[1]))
        print('    heading         %.2f -> %.2f' % (r['from'][2], q1[2]))
        print('    calibration now rate %.2f deg/s, coast %.2f deg, '
              'scale %.3f' % (r['cal']['rate'], r['cal']['coast'],
                              r['cal']['scale']))
        if park is not None:
            if not park.get('ok'):
                print('    DRIFT NOT NULLED: %s' % park['why'])
            elif park.get('skipped'):
                print('    drift nulling   not needed (%.0f mm along)'
                      % park['along'])
            else:
                print('    DRIFT NULLED    drove %.0f mm' % park['moved'])
                print('      along heading %+.0f -> %+.0f mm'
                      % (park['was_along'], park['along']))
                print('      across        %+.0f -> %+.0f mm'
                      % (park['was_cross'], park['cross']))
                print('      now %.0f mm from the start point'
                      % park['resid'])
        if r['drift'] > 60.0 and (park is None or not park.get('ok')):
            print('    NOTE: %.0f mm of translation - this direction scrubs;'
                  ' plan for it' % r['drift'])
        return 0
    finally:
        try:
            n.halt()
            n.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    sys.exit(main())
