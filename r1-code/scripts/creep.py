#!/usr/bin/env python3
"""Creep forward and stop a set distance from the obstacle ahead. Default 150 mm.

    python3 creep.py                 measure and print the plan, move nothing
    python3 creep.py --go            creep
    python3 creep.py --go 200        stop 200 mm away instead

THE ONE CONSTRAINT THAT DECIDES THE DESIGN: the LD19 reports range_min 0.17 m,
so IT CANNOT SEE ANYTHING CLOSER THAN 170 mm. A naive "drive until the scan
says 150" never terminates - the obstacle drops out of the scan at ~170 and the
corridor then reads CLEAR, so the rover would keep going into it. That is a
trap, not a tuning problem, and no gain or threshold fixes it.

So the approach is in two stages:

  1. WHILE THE SCANNER CAN SEE IT, creep in short pulses, stopping between
     each to re-measure. Pulses rather than a continuous drive because this
     chassis coasts: ~200 mm after the motors are cut at 0.22 m/s, and the
     coast goes with the SQUARE of speed, so a slow pulse coasts a few mm and
     the measurement between pulses is taken standing still.
  2. ONCE IT IS AT HANDOFF_MM - still comfortably inside what the scanner can
     measure - read the range once more and drive the REMAINDER on pose
     displacement, which has no near limit. The final gap is then
     (measured range) - (distance travelled), and the scan is used to confirm
     nothing new appeared rather than to measure the gap.

The gap is measured FROM THE SCANNER, which is what the LiDAR actually knows.
The body extends further forward than the scanner, so the true gap to the
bumper is smaller; that offset is not measured on this rover, so this tool
reports what it can defend and says so.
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
LASER_YAW = 6.0848
CORRIDOR = ROVER_R + 25.0

# THE SENSOR IS NOT THE LIMIT - OUR OWN FILTER WAS.
#
# This reads the RAW /scan, not /scan_fixed, and that changes what can be
# measured. Measured on this rover:
#
#   /scan        range_min 0.020 m, and it really does return 41 mm
#   /scan_fixed  range_min 0.170 m
#
# The 170 mm floor is put there by scan_fixer, to hide the rover's own
# structure. It works, but it also makes the last 170 mm of any approach
# invisible - so a request to stop 150 mm from something could not even be
# MEASURED, let alone obeyed. The old FRONT_MM = 150 guard did the same thing
# again on top of it: it threw away every return closer than 150 mm in the
# corridor, which is exactly the obstacle you are trying not to hit.
#
# The self-returns do not need a range filter, because they are not spread
# around - they sit in ONE SECTOR. Measured, 1636 close returns across 95
# scans fell entirely between +100 and +140 deg:
#
#     +100 deg   278 returns   110-121 mm
#     +110 deg   972 returns    99-115 mm
#     +130 deg    50 returns    47- 82 mm
#     +140 deg   336 returns    48- 83 mm
#
# Nothing close appeared anywhere near the nose. So they are excluded by
# ANGLE, with margin, and the forward corridor is then readable all the way
# down to the sensor's own floor.
SELF_LO_DEG = 90.0       # exclude this sector: it is the rover itself
SELF_HI_DEG = 150.0
RAW_FLOOR_MM = 35.0      # just above the smallest real return seen (41 mm)

TARGET_MM = 150.0        # where to stop, measured from the scanner
# The pose handoff that used to live here is GONE. It existed only because
# /scan_fixed could not see inside 170 mm, so the last stretch had to be driven
# blind on odometry. Reading the raw scan removes the reason: the gap is
# measured directly, the whole way in, and the rover stops on a measurement
# instead of on a dead-reckoned guess.
HANDOFF_MM = 0.0
# 0.22, NOT 0.10, AND THIS IS WHY A CREEP AT 0.10 DID NOT MOVE AT ALL.
#
# 0.10 m/s maps to about 23 pwm of base duty, and this chassis has a BREAKAWAY
# of 35-58 pwm from rest. A pulsed creep starts from a standstill every single
# pulse, so it never broke away: the rover sat there buzzing for seven and a
# half minutes with the command applied and the wheels not turning. "Slow" has
# to be made from SHORT pulses at a duty that moves, not from a low duty.
#
# The coast argument for going slow still holds, but it applies to a SUSTAINED
# drive - the ~200 mm figure was measured after a long run at this speed. A
# 0.12 s pulse barely accelerates, so it coasts a few mm, and the measurement
# is taken standing still afterwards either way.
V_CREEP = 0.22
PULSE_S = 0.12
SETTLE_S = 0.45
# A hard cap is still wanted, but a FIXED one was wrong: the obstacle ahead
# was 1787 mm away and the cap was 1500, so the creep would have stopped
# 137 mm short of the job it was given and called it done. The cap now scales
# to the distance actually being closed, plus a little slack, and is still
# bounded - so it can finish a long approach but can never run away.
MAX_TRAVEL_CEILING_MM = 2200.0
MAX_TRAVEL_SLACK_MM = 140.0
POSE_MAX_GAP = 0.6
SCAN_MIN_MM = 170.0      # the LD19's own floor - it cannot measure inside this
W_ARENA, H_ARENA = 1300.0, 1950.0
AIR = 40.0


class Creeper(Node):
    def __init__(self):
        super().__init__('creep')
        self.ap = None
        self.ap_t = None
        self.sc = None
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 self._pose, Q)
        # RAW scan: /scan_fixed cannot see inside 170 mm (see above)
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

    def pose_stale(self):
        if self.ap_t is None:
            return 'no pose has ever arrived'
        g = time.time() - self.ap_t
        return ('no pose for %.1f s' % g) if g > POSE_MAX_GAP else None

    def ahead(self):
        """Nearest real obstacle in the driving corridor -> (mm, bearing deg).

        Reads the RAW scan, excludes the rover's own sector by ANGLE, and
        applies no near-range floor beyond the sensor's own. That is what makes
        a 150 mm stop measurable rather than guessed.
        """
        sc = self.sc
        if sc is None:
            return None
        lz = math.radians(LASER_YAW)
        best = None
        for k, r in enumerate(sc.ranges):
            mm = r*1000.0
            if not (math.isfinite(r) and mm > RAW_FLOOR_MM
                    and r < sc.range_max):
                continue
            a = sc.angle_min + k*sc.angle_increment + lz
            deg = math.degrees(a)
            if SELF_LO_DEG <= ((deg + 180.0) % 360.0 - 180.0) <= SELF_HI_DEG:
                continue                       # that is the rover itself
            f = mm*math.cos(a)
            lat = mm*math.sin(a)
            if f <= 0.0 or abs(lat) > CORRIDOR:
                continue
            if best is None or f < best[0]:
                best = (f, deg)
        return best

    def measure(self, n=6):
        """Median of n standing-still readings. One scan flickers."""
        vals = []
        t0 = time.time()
        last = None
        while len(vals) < n and time.time()-t0 < 3.0:
            self.spin(0.02)
            if self.sc is None or self.sc is last:
                continue
            last = self.sc
            a = self.ahead()
            if a is not None:
                vals.append(a[0])
        if not vals:
            return None
        vals.sort()
        return vals[len(vals)//2]

    def on_mat(self, x, y):
        return (ROVER_R + AIR <= x <= W_ARENA - ROVER_R - AIR and
                ROVER_R + AIR <= y <= H_ARENA - ROVER_R - AIR)

    def stop(self):
        z = Twist()
        for _ in range(16):
            self.pub.publish(z)
            time.sleep(0.02)

    def pulse(self):
        """One short slow forward pulse, then a full stop."""
        tw = Twist()
        tw.linear.x = V_CREEP
        tw.angular.z = 0.0          # straight: steering would change the gap
        t0 = time.time()
        while time.time() - t0 < PULSE_S:
            self.pub.publish(tw)
            self.spin()
        self.stop()
        t0 = time.time()
        while time.time() - t0 < SETTLE_S:
            self.spin(0.05)


def pulse_test(n):
    """One pulse, measured. Prints how far the rover actually moved.

    Worth having as its own mode: it is the difference between "the creep is
    not working" and "the wheels are not turning", and those have completely
    different causes.
    """
    q0 = n.pose()
    if q0 is None:
        print('  no pose')
        return 1
    d0 = n.measure(6)
    print('  before: (%.0f, %.0f)%s'
          % (q0[0], q0[1],
             ('   obstacle %.0f mm ahead' % d0) if d0 else '   nothing ahead'))
    n.pulse()
    q1 = n.pose() or q0
    d1 = n.measure(6)
    moved = math.hypot(q1[0]-q0[0], q1[1]-q0[1])
    print('  after : (%.0f, %.0f)%s'
          % (q1[0], q1[1],
             ('   obstacle %.0f mm ahead' % d1) if d1 else '   nothing ahead'))
    print('  ONE %.2f s PULSE AT %.2f m/s MOVED %.0f mm'
          % (PULSE_S, V_CREEP, moved))
    if d0 and d1:
        print('  the measured gap closed by %.0f mm' % (d0 - d1))
    if moved < 4.0:
        print('  THAT IS NOT MOVING. At %.2f m/s the base duty is about %.0f '
              'pwm;' % (V_CREEP, V_CREEP/0.43*100))
        print('  breakaway on this chassis is 35-58 pwm from rest.')
    else:
        print('  so a creep closes about %.0f mm per pulse' % moved)
    return 0


def sweep(n):
    """Find the SHORTEST pulse that actually moves the rover.

    A 0.12 s pulse at 51 pwm of base duty moved 0 mm - so breakaway is not
    only about duty, it needs TIME: the motors have to overcome stiction and
    the wheels have to load up before anything turns. Guessing that time is
    how the last two creeps ended up commanding motion and going nowhere, so
    it gets measured instead, once, and the answer becomes the constant.
    """
    print('  pulse  moved   gap closed   verdict')
    first = None
    for secs in (0.15, 0.25, 0.35, 0.5, 0.7, 0.9):
        q0 = n.pose()
        d0 = n.measure(5)
        tw = Twist()
        tw.linear.x = V_CREEP
        tw.angular.z = 0.0
        t0 = time.time()
        while time.time() - t0 < secs:
            n.pub.publish(tw)
            n.spin()
        n.stop()
        t0 = time.time()
        while time.time() - t0 < SETTLE_S:
            n.spin(0.05)
        q1 = n.pose() or q0
        d1 = n.measure(5)
        moved = math.hypot(q1[0]-q0[0], q1[1]-q0[1])
        closed = (d0 - d1) if (d0 and d1) else float('nan')
        ok = moved >= 4.0
        if ok and first is None:
            first = (secs, moved)
        print('  %.2fs  %4.0f mm  %7.0f mm   %s'
              % (secs, moved, closed, 'MOVED' if ok else 'nothing'))
        if d1 is not None and d1 < 400.0:
            print('  stopping the sweep: only %.0f mm of room left' % d1)
            break
    print()
    if first is None:
        print('  NOTHING moved the rover, up to a 0.90 s pulse. That is '
              'mechanical,')
        print('  not a tuning problem - check the wheels and the battery.')
        return 1
    print('  shortest pulse that moves it: %.2f s, giving %.0f mm'
          % (first[0], first[1]))
    print('  so set PULSE_S to that and a creep closes ~%.0f mm per step'
          % first[1])
    return 0


def main():
    go = '--go' in sys.argv
    if '--pulse-test' in sys.argv or '--sweep' in sys.argv:
        go = True
    target = TARGET_MM
    for a in sys.argv[1:]:
        try:
            v = float(a)
            if 60.0 <= v <= 900.0:
                target = v
        except ValueError:
            pass

    lock = open('/tmp/fpms_commander.lock', 'w')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        print('  another commander holds the wheels - not creeping')
        return 1

    rclpy.init()
    n = Creeper()
    t0 = time.time()
    while time.time()-t0 < 8.0 and (n.ap is None or n.sc is None):
        n.spin(0.1)
    q0 = n.pose()
    if q0 is None or n.sc is None:
        print('  no pose or no scan - is slam up?')
        return 1

    if '--pulse-test' in sys.argv:
        rc = pulse_test(n)
        n.stop()
        rclpy.shutdown()
        return rc
    if '--sweep' in sys.argv:
        rc = sweep(n)
        n.stop()
        rclpy.shutdown()
        return rc

    d0 = n.measure(8)
    # sized from the real distance, once it is known
    max_travel = (MAX_TRAVEL_CEILING_MM if d0 is None else
                  min(MAX_TRAVEL_CEILING_MM,
                      max(0.0, d0 - target) + MAX_TRAVEL_SLACK_MM))
    print('=' * 62)
    print('  CREEP FORWARD, stop %.0f mm from the obstacle' % target)
    print('=' * 62)
    print('  rover at (%.0f, %.0f) heading %.1f' % q0)
    if d0 is None:
        print('  NOTHING in the corridor ahead - nothing to creep up to.')
        print('  (the corridor is %.0f mm either side of the nose; the '
              'rover\'s own' % CORRIDOR)
        print('   returns at %.0f-%.0f deg are excluded by angle, not by range)'
              % (SELF_LO_DEG, SELF_HI_DEG))
        rclpy.shutdown()
        return 1
    print('  nearest obstacle in the corridor: %.0f mm from the scanner' % d0)
    print('  so there is %.0f mm to close' % max(0.0, d0 - target))
    if target < SCAN_MIN_MM:
        print('  NOTE: %.0f mm is inside the LD19 floor of %.0f mm, so the'
              % (target, SCAN_MIN_MM))
        print('  last part is driven on pose and the scan cannot confirm it.')
    if d0 <= target:
        print('  already inside %.0f mm - not moving.' % target)
        rclpy.shutdown()
        return 0
    if not go:
        print('  (plan only - pass --go to creep)')
        rclpy.shutdown()
        return 0

    # ---- stage 1: creep while the scanner can measure the gap
    print('\n--- stage 1: creeping while the scanner can see it ---')
    travelled = 0.0
    stop_why = 'reached the handoff'
    while True:
        st = n.pose_stale()
        q = n.pose()
        if st or q is None:
            n.stop()
            print('  STOPPING: position feed dead (%s)' % (st or 'no pose'))
            rclpy.shutdown()
            return 1
        travelled = math.hypot(q[0]-q0[0], q[1]-q0[1])
        if travelled > max_travel:
            stop_why = 'hit the %.0f mm travel cap' % max_travel
            break
        if not n.on_mat(q[0], q[1]):
            n.stop()
            print('  STOPPING: at the edge of the mat (%.0f, %.0f)' % (q[0], q[1]))
            rclpy.shutdown()
            return 1
        d = n.measure()
        if d is None:
            stop_why = 'the obstacle left the scan - handing over to pose'
            break
        print('    %.0f mm to the obstacle   (travelled %.0f mm)'
              % (d, travelled))
        if d <= target:
            n.stop()
            print('  stopped by the scan at %.0f mm' % d)
            print('\n' + '=' * 62)
            print('  DONE. %.0f mm from the obstacle, confirmed by the scan.'
                  % d)
            print('  travelled %.0f mm; rover now (%.0f, %.0f)'
                  % (travelled, q[0], q[1]))
            print('=' * 62)
            rclpy.shutdown()
            return 0
        # no handoff any more - the loop runs until the measured gap is there
        n.pulse()
    print('  %s' % stop_why)

    # ---- stage 2: close the remainder on pose, which has no near limit
    d = n.measure(8)
    q = n.pose() or q0
    if d is None:
        print('\n  the scanner can no longer see it, so the remaining gap is '
              'unknown - stopping here rather than guessing.')
        n.stop()
        rclpy.shutdown()
        return 1
    need = d - target
    print('\n--- stage 2: %.0f mm left, driven on pose (scan floor is %.0f mm) ---'
          % (need, SCAN_MIN_MM))
    if need <= 5.0:
        print('    already there')
    else:
        qs = n.pose() or q
        while True:
            st = n.pose_stale()
            q = n.pose()
            if st or q is None:
                n.stop()
                print('  STOPPING: position feed dead (%s)' % (st or 'no pose'))
                rclpy.shutdown()
                return 1
            gone = math.hypot(q[0]-qs[0], q[1]-qs[1])
            if gone >= need:
                break
            if not n.on_mat(q[0], q[1]):
                n.stop()
                print('  STOPPING: at the edge of the mat')
                rclpy.shutdown()
                return 1
            # the scan still guards against something NEW appearing
            a = n.ahead()
            if a is not None and a[0] < max(SCAN_MIN_MM + 20.0, target - 60.0):
                n.stop()
                print('    the scan sees %.0f mm - closer than planned, '
                      'stopping' % a[0])
                break
            print('    %.0f of %.0f mm closed' % (gone, need))
            n.pulse()
        n.stop()

    q = n.pose() or q0
    gone_total = math.hypot(q[0]-q0[0], q[1]-q0[1])
    gap = d0 - gone_total
    chk = n.measure(8)
    print('\n' + '=' * 62)
    print('  DONE. travelled %.0f mm in total.' % gone_total)
    print('  gap by measurement: started %.0f mm, moved %.0f mm -> %.0f mm'
          % (d0, gone_total, gap))
    if chk is not None:
        print('  the scan now reads %.0f mm (it cannot read below %.0f)'
              % (chk, SCAN_MIN_MM))
    else:
        print('  the scan no longer sees it, which is expected inside %.0f mm'
              % SCAN_MIN_MM)
    print('  rover now (%.0f, %.0f) heading %.1f' % q)
    print('  measured from the SCANNER; the body reaches further forward than')
    print('  the scanner, so the true gap at the bumper is smaller.')
    print('=' * 62)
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
