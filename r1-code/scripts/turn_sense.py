#!/usr/bin/env python3
"""Two independent senses of rotation: the SCAN and the GYRO.

    python3 turn_sense.py --static     prove it reads ~0 while parked
    python3 turn_sense.py --watch 8    live comparison for 8 s, no driving

WHY THIS EXISTS. On 2026-10-17 a turn commanded at duty 50 really rotated
154.8 deg while the integrated gyro reported 23.9. The slips outran the
sensor, the loop never saw the motion, and it overshot by 64.8 deg. A single
rotation source cannot notice that it has gone blind - two can.

HOW THE SCAN GIVES AN ANGLE. In a pivot the rover's position barely changes
(measured: 5-22 mm over 90 deg), so the room's range-versus-bearing profile
simply SHIFTS along the bearing axis by the angle turned. Find the shift that
best aligns two scans and you have measured the rotation, with no odometry, no
gyro and no scan-matcher library.

    profile(scan)      ranges binned into 1 deg buckets, 360 of them
    best_shift(a, b)   the shift minimising mean |a - b| over shared bins
                       then a parabolic fit across the winning bin for
                       sub-degree resolution

WHY BINS AND NOT INDICES. The D500 sends 500-505 points per revolution and
the count VARIES, so point i is not the same bearing from one scan to the
next. Binning by bearing is what makes successive scans comparable at all.

WHAT IS EXCLUDED, and why each one matters:
  - the rover's own cable and frame return at |bearing| 95..150 deg. They move
    WITH the rover, so they are the one part of the profile that does not
    shift when it turns - leaving them in biases every match toward zero.
  - ranges under 170 mm (the scan_fixer floor) and over 6 m carry no usable
    structure in a 1.3 x 1.95 m arena.
  - a bin is only compared when BOTH scans have it, so a newly occluded
    region cannot drag the match.

LIMITS, stated rather than discovered later:
  - it measures rotation, and reads translation as apparent rotation. Over a
    pivot that is small; over a drive it is meaningless.
  - +-45 deg of search at 10 Hz covers up to 450 deg/s, far past this
    chassis's ~49 deg/s.
  - a featureless direction (an empty corner of the mat) gives a flat
    correlation. `quality` reports that, and a flat match must be discarded
    rather than believed.
"""
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, LaserScan

Q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)

# The bearing shift runs opposite to the body rotation; negated so that,
# like the gyro and the arena frame, POSITIVE means LEFT. Measured, not
# assumed - see best_shift().
SCAN_SIGN = -1.0

NBIN = 360
SELF_LO, SELF_HI = 95.0, 150.0      # own cable/frame, both mirrors
R_MIN_MM, R_MAX_MM = 170.0, 6000.0
SEARCH_DEG = 45
MIN_SHARED = 60                     # bins needed before a match is trusted
GYRO_FS_DPS = 240.0                 # treat anything near this as clipped


def profile(scan):
    """Ranges into NBIN bearing bins, nearest return per bin, mm or None."""
    out = [None] * NBIN
    inc = scan.angle_increment
    a0 = scan.angle_min
    for i, r in enumerate(scan.ranges):
        mm = r * 1000.0
        if not (R_MIN_MM <= mm <= R_MAX_MM):
            continue
        a = math.degrees(a0 + i * inc)
        a = (a + 180.0) % 360.0 - 180.0
        if SELF_LO <= abs(a) <= SELF_HI:
            continue
        b = int((a + 180.0) * NBIN / 360.0) % NBIN
        if out[b] is None or mm < out[b]:
            out[b] = mm
    return out


def _cost(a, b, shift):
    tot = 0.0
    n = 0
    for i in range(NBIN):
        va = a[i]
        if va is None:
            continue
        vb = b[(i + shift) % NBIN]
        if vb is None:
            continue
        tot += abs(va - vb)
        n += 1
    if n < MIN_SHARED:
        return None, n
    return tot / n, n


def best_shift(a, b):
    """Rotation from a to b in degrees, plus a quality and the shared count.

    SIGN, MEASURED 2026-10-17 against the gyro over two bursts:

        duty 70, 2.0 s   raw shift +85.03   gyro -69.49
        duty 50, 3.0 s   raw shift +11.68   gyro -12.54

    Same motion, opposite sign, so the raw bearing shift is NEGATED here to
    match the gyro and the arena convention (+ is LEFT). The magnitudes are
    what validate the method: on the slower burst the two agree to 7%.

    The faster burst is the interesting one - scan 85 against gyro 69, so the
    GYRO under-reads by ~18% at 42 deg/s while the scan holds up. That is the
    direction of error that matters, because a gyro reading low makes a
    closed loop over-turn.
    """
    best = None
    costs = {}
    for s in range(-SEARCH_DEG, SEARCH_DEG + 1):
        c, n = _cost(a, b, s)
        if c is None:
            continue
        costs[s] = c
        if best is None or c < costs[best]:
            best = s
    if best is None:
        return None, 0.0, 0
    _, n = _cost(a, b, best)
    # parabolic refinement across the winning bin
    c0 = costs[best]
    cm = costs.get(best - 1)
    cp = costs.get(best + 1)
    frac = 0.0
    if cm is not None and cp is not None:
        den = (cm - 2.0 * c0 + cp)
        if abs(den) > 1e-9:
            frac = 0.5 * (cm - cp) / den
            frac = max(-1.0, min(1.0, frac))
    # QUALITY: how much better the winner is than the typical shift. 0 means
    # a flat correlation - no structure to match - and must be discarded.
    vals = sorted(costs.values())
    med = vals[len(vals) // 2]
    quality = 0.0 if med <= 1e-9 else max(0.0, (med - c0) / med)
    return SCAN_SIGN * (best + frac), quality, n


class TurnSense(Node):
    """Live rotation from the scan, and from the gyro, side by side."""

    def __init__(self):
        super().__init__('turn_sense')
        self.prof = None
        self.scan_rot = 0.0        # accumulated, degrees
        self.scan_q = 0.0
        self.scan_n = 0
        self.scan_at = 0.0
        self.scan_bad = 0
        self.gyro_rot = 0.0        # accumulated, degrees
        self.gyro_at = None
        self.gyro_peak = 0.0
        self.gyro_clipped = 0
        self.create_subscription(LaserScan, '/scan_fixed', self._scan, Q)
        self.create_subscription(Imu, '/imu/data_raw', self._imu, Q)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def _scan(self, m):
        p = profile(m)
        if self.prof is not None:
            sh, q, n = best_shift(self.prof, p)
            if sh is None or q < 0.08:
                self.scan_bad += 1
            else:
                self.scan_rot += sh
                self.scan_q = q
                self.scan_n = n
        self.prof = p
        self.scan_at = time.time()

    def _imu(self, m):
        now = time.time()
        dps = math.degrees(m.angular_velocity.z)
        if abs(dps) > self.gyro_peak:
            self.gyro_peak = abs(dps)
        if abs(dps) > GYRO_FS_DPS * 0.95:
            self.gyro_clipped += 1
        if self.gyro_at is not None:
            dt = now - self.gyro_at
            if 0.0 < dt < 0.25:
                self.gyro_rot += dps * dt
        self.gyro_at = now

    def zero(self):
        self.scan_rot = 0.0
        self.gyro_rot = 0.0
        self.gyro_peak = 0.0
        self.gyro_clipped = 0
        self.scan_bad = 0

    def ready(self, t=10.0):
        t0 = time.time()
        while time.time() - t0 < t:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.prof is not None and self.gyro_at is not None:
                return True
        return False


def main():
    rclpy.init()
    n = TurnSense()
    try:
        if not n.ready():
            print('  no scan or no IMU - is the stack up?')
            return 1
        if '--static' in sys.argv:
            # PARKED. Both sources must read ~0. If the scan matcher drifts
            # here it will lie during a turn too, and a bias of 1 deg/scan is
            # 10 deg/s of pure fiction at 10 Hz.
            print('  STATIC TEST - nothing should be moving')
            for _ in range(20):
                rclpy.spin_once(n, timeout_sec=0.05)
            n.zero()
            t0 = time.time()
            while time.time() - t0 < 6.0:
                rclpy.spin_once(n, timeout_sec=0.02)
            el = time.time() - t0
            print('    scan rotation  %+7.2f deg   (%.2f deg/s drift)'
                  % (n.scan_rot, n.scan_rot / el))
            print('    gyro rotation  %+7.2f deg   (%.2f deg/s drift)'
                  % (n.gyro_rot, n.gyro_rot / el))
            print('    scan quality   %.2f over %d shared bins' % (n.scan_q, n.scan_n))
            print('    unusable scans %d' % n.scan_bad)
            ok = abs(n.scan_rot / el) < 1.0 and abs(n.gyro_rot / el) < 1.0
            print('    %s' % ('BOTH QUIET - usable' if ok else
                              'ONE OF THEM DRIFTS - do not trust it yet'))
            return 0 if ok else 1

        if '--burst' in sys.argv:
            # DRIVE a turn and read both sources through it. This is the test
            # that matters: the static run only proves neither source invents
            # motion, not that either can follow it.
            w = 0.35
            secs = 2.0
            for i, a in enumerate(sys.argv):
                if a == '--burst' and i + 2 < len(sys.argv):
                    w = float(sys.argv[i + 1])
                    secs = float(sys.argv[i + 2])
            print('  BURST w=%.2f (duty %d) for %.1f s' % (w, int(w * 200), secs))
            print('  %6s %10s %10s %9s %7s %8s' %
                  ('t', 'scan deg', 'gyro deg', 'diff', 'qual', 'pk dps'))
            for _ in range(20):
                rclpy.spin_once(n, timeout_sec=0.05)
            n.zero()
            tw = Twist()
            tw.linear.x = 0.0
            tw.angular.z = -w          # right
            t0 = time.time()
            nextp = 0.25
            while time.time() - t0 < secs:
                n.pub.publish(tw)
                rclpy.spin_once(n, timeout_sec=0.0)
                el = time.time() - t0
                if el >= nextp:
                    print('  %6.2f %10.2f %10.2f %9.2f %7.2f %8.0f'
                          % (el, n.scan_rot, n.gyro_rot,
                             n.scan_rot - n.gyro_rot, n.scan_q,
                             n.gyro_peak), flush=True)
                    nextp += 0.25
                time.sleep(0.02)
            z = Twist()
            for _ in range(30):
                n.pub.publish(z)
                rclpy.spin_once(n, timeout_sec=0.01)
            t0 = time.time()
            while time.time() - t0 < 1.5:
                rclpy.spin_once(n, timeout_sec=0.03)
            print()
            print('  SCAN says %+.2f deg     GYRO says %+.2f deg'
                  % (n.scan_rot, n.gyro_rot))
            print('  disagreement %+.2f deg  (%.0f%% of the scan figure)'
                  % (n.scan_rot - n.gyro_rot,
                     100.0 * abs(n.scan_rot - n.gyro_rot)
                     / max(abs(n.scan_rot), 1e-6)))
            print('  gyro peak %.1f deg/s, clipped %d samples'
                  % (n.gyro_peak, n.gyro_clipped))
            print('  unusable scans %d, last quality %.2f'
                  % (n.scan_bad, n.scan_q))
            if abs(n.scan_rot - n.gyro_rot) > 0.25 * max(abs(n.scan_rot), 1.0):
                print('  THE GYRO LOST IT - the scan is the one to believe')
            else:
                print('  both agree - either can close the loop here')
            return 0

        secs = 8.0
        for i, a in enumerate(sys.argv):
            if a == '--watch' and i + 1 < len(sys.argv):
                secs = float(sys.argv[i + 1])
        print('  WATCHING %.0f s. Turn it by hand or drive it; both sources'
              ' are read live.' % secs)
        print('  %6s %10s %10s %9s %7s' %
              ('t', 'scan deg', 'gyro deg', 'diff', 'qual'))
        n.zero()
        t0 = time.time()
        nextp = 0.5
        while time.time() - t0 < secs:
            rclpy.spin_once(n, timeout_sec=0.02)
            el = time.time() - t0
            if el >= nextp:
                print('  %6.2f %10.2f %10.2f %9.2f %7.2f'
                      % (el, n.scan_rot, n.gyro_rot,
                         n.scan_rot - n.gyro_rot, n.scan_q), flush=True)
                nextp += 0.5
        print()
        print('  final scan %+.2f  gyro %+.2f  diff %+.2f'
              % (n.scan_rot, n.gyro_rot, n.scan_rot - n.gyro_rot))
        print('  gyro peak %.1f deg/s, clipped samples %d'
              % (n.gyro_peak, n.gyro_clipped))
        print('  unusable scans %d' % n.scan_bad)
        return 0
    finally:
        try:
            n.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    sys.exit(main())
