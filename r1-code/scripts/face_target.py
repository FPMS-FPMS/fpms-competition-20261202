#!/usr/bin/env python3
"""STEP 1 ONLY: turn to face a marker. Nothing drives, ever.

Two stages, in this order, because they answer different questions:

  1. TURN TO THE MAP COORDINATE. The marker's surveyed position is exact and
     never wrong by much, so it is what gets the nose into the right region.
  2. LET THE LIDAR CENTRE IT. The scan then says where the cluster ACTUALLY
     is, and the nose is trimmed onto the middle of it.

Doing it in that order matters. Steering at a tracked cluster from the start is
what walked the old code onto the wrong object - at 1.5 m a 146 mm box is about
eight beams wide, so a long-range lock is worth little. Once the nose is
already pointing at the right region, the cluster the scan finds there is the
right one, and its centroid is worth a degree or two of trim.

This publishes ONLY angular.z. It never publishes linear.x, so it cannot drive.
A pivot does drag the body a few centimetres - that is this chassis, not a bug -
and the drift is measured and reported rather than hidden.

    python3 face_target.py            measure and print, move nothing
    python3 face_target.py --go       do the turns
    python3 face_target.py --go M2    a different marker

~/estop stops it. The board latches motor commands, so killing this does not.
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
from sensor_msgs.msg import Imu, LaserScan

Q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
               history=HistoryPolicy.KEEP_LAST)

LASER_YAW = 6.0848       # the scanner is mounted this far off the forward axis
W_PIVOT = 0.9            # the slowest duty that reliably rotates this chassis
PIVOT_TOL = 2.5
PIVOT_OK_DEG = 10.0
MIN_PIVOT_DEG = 9.0      # smaller than this and the coast exceeds the request
BURST_CLOSE = 0.72
BURST_MAX_DEG = 8.0
GYRO_SCALE = 1.25

# SEEING A SMALL BOX A LONG WAY OFF. One scan is not enough to find it, and
# that was the real failure, not the steering: at 1679 mm a 146 mm box subtends
# about 5 deg, the LD19 puts ~500 beams round the full circle, so roughly SEVEN
# beams can land on it - and measured, only ONE came back. Demanding a cluster
# of four points therefore reported "no cluster within 420 mm of where M1
# should be" while the raw beam at -17.1 deg was returning 1840 mm, which is
# the box. The marker was there the whole time.
#
# Two changes give the scanner the view it needs:
#
# 1. ACCUMULATE SCANS. The rover is standing still, so every scan is taken
#    from the same place and they stack exactly. SCAN_STACK scans at 10 Hz is
#    a couple of seconds and multiplies the returns on the target by the same
#    factor, and taking the MEDIAN range per beam direction throws out the
#    flicker that makes a single scan unreliable at range.
#
# 2. DETECT BY RANGE, NOT BY CLUSTERING. Clustering needs a blob; a distant
#    box is a handful of dots. But its DISTANCE is known from the map, so a
#    return is part of the marker if it comes back at about the right range in
#    about the right direction. That works with two points, and it cannot
#    wander onto a wall, because a wall is at the wrong distance.
SCAN_STACK = 20          # scans to stack, at ~10 Hz
BEAM_BIN_DEG = 0.75      # bin width for the median profile, ~1 beam
# 250, not 80. A MARKER CAN HAVE BEEN MOVED since it was surveyed, and one
# has been: M1 measures its face at 1829 mm when the stored coordinate puts it
# at 1606, while M2 measures 1407 against a stored 1405 - so the frame is
# sound and the BOX has shifted about 190 mm. At 80 mm of slop the detector
# accepted only 3 of the 6 bearings that were plainly returning off it, which
# biased the centre. This is the tolerance for "the box is near where the map
# says", not for "the map is exact", and it is still far tighter than the
# 1300 mm of empty room behind the marker.
RANGE_SLOP_MM = 250.0    # how far off the expected range still counts
BEAR_SLOP_DEG = 7.0      # how far off the expected bearing still counts
MIN_HITS = 2             # two consistent returns is a detection
# The lidar may trim the heading by at most this much. Beyond it, the thing the
# scan found is not the thing the map describes, and the map wins.
TRIM_MAX_DEG = 25.0


def wrap(d):
    return (d + 180.0) % 360.0 - 180.0


class Facer(Node):
    def __init__(self):
        super().__init__('face_target')
        self.ap = None
        self.sc = None
        self.gyro = 0.0
        self.gz_t = None
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 lambda m: setattr(self, 'ap', m), Q)
        self.create_subscription(LaserScan, '/scan_fixed',
                                 lambda m: setattr(self, 'sc', m), Q)
        self.create_subscription(Imu, '/imu/data_raw', self._imu, Q)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def _imu(self, m):
        now = time.time()
        if self.gz_t is not None:
            dt = now - self.gz_t
            if 0.0 < dt < 0.25:          # bound it: a gap would be fiction
                self.gyro += math.degrees(m.angular_velocity.z)*dt
        self.gz_t = now

    def spin(self, t=0.02):
        rclpy.spin_once(self, timeout_sec=t)

    def pose(self):
        if self.ap is None:
            return None
        p = self.ap.pose.position
        o = self.ap.pose.orientation
        return (p.x, p.y, math.degrees(math.atan2(
            2.0*(o.w*o.z + o.x*o.y), 1.0 - 2.0*(o.y*o.y + o.z*o.z))))

    def settle(self, n=16):
        """Let slam settle. Its pose LAGS and then JUMPS while moving, so it is
        never read during a burst - only after a full stop."""
        for _ in range(n):
            self.spin(0.05)

    def stop(self):
        z = Twist()
        for _ in range(16):
            self.pub.publish(z)
            time.sleep(0.02)

    def stack_scans(self, n=SCAN_STACK):
        """Collect n scans and return {bearing_bin: median_range_mm}.

        Only valid while the rover is STATIONARY - which is the whole point of
        this tool. The bearing is the BODY bearing with the 6.085 deg scanner
        mount yaw applied, matching the frame the zone file was surveyed in.
        """
        buckets = {}
        got = 0
        t0 = time.time()
        last = None
        while got < n and time.time() - t0 < n*0.25 + 4.0:
            self.spin(0.02)
            sc = self.sc
            if sc is None or sc is last:
                continue
            last = sc
            got += 1
            lo = max(sc.range_min, 0.17)
            for k, r in enumerate(sc.ranges):
                if not (math.isfinite(r) and lo < r < sc.range_max):
                    continue
                rel = math.degrees(sc.angle_min + k*sc.angle_increment) \
                    + LASER_YAW
                b = round(wrap(rel)/BEAM_BIN_DEG)
                buckets.setdefault(b, []).append(r*1000.0)
        prof = {}
        for b, v in buckets.items():
            v.sort()
            prof[b] = (v[len(v)//2], len(v))      # median, how many agreed
        return prof, got

    def see_target(self, zx, zy, half, prof=None):
        """Find the marker by RANGE CONSISTENCY. Turns-only, read-only.

        -> dict with the bearing to aim at, or None. The bearing returned is
        the MIDPOINT of the angular extent of the consistent returns, not their
        mean: the midpoint is where the middle of the box is, while the mean is
        pulled around by how the dots happen to be spread across its face.
        """
        q = self.pose()
        if q is None:
            return None
        if prof is None:
            prof, _ = self.stack_scans()
        d = math.hypot(zx-q[0], zy-q[1])
        want_b = wrap(math.degrees(math.atan2(zy-q[1], zx-q[0])) - q[2])
        # the face is at d-half, the sides reach d+half
        rlo, rhi = d - half - RANGE_SLOP_MM, d + half + RANGE_SLOP_MM
        ang_half = math.degrees(math.atan2(half, max(d, 1.0))) + BEAR_SLOP_DEG
        hits = []
        for b, (rng, cnt) in prof.items():
            bear = b*BEAM_BIN_DEG
            if abs(wrap(bear - want_b)) > ang_half:
                continue
            if rlo <= rng <= rhi:
                hits.append((bear, rng, cnt))
        if len(hits) < MIN_HITS:
            return None
        bs = [h[0] for h in hits]
        rs = [h[1] for h in hits]
        mid = (min(bs) + max(bs))/2.0
        rng = sum(rs)/len(rs)
        th = math.radians(q[2] + mid)
        # the returns are off the FACE, so the centre is about half deeper
        cx = q[0] + (rng + half*0.5)*math.cos(th)
        cy = q[1] + (rng + half*0.5)*math.sin(th)
        return {'bearing': mid, 'range': rng, 'x': cx, 'y': cy,
                'hits': len(hits), 'spread': max(bs)-min(bs),
                'expected_bearing': want_b, 'expected_range': d,
                'off_map': math.hypot(cx-zx, cy-zy)}

    def profile_around(self, zx, zy, span=24.0):
        """Print what the scanner sees either side of the marker's direction.

        This is the "what is actually out there" view: for each bearing, the
        median range, and whether it is at the marker's distance, in front of
        it, or past it.
        """
        q = self.pose()
        prof, got = self.stack_scans()
        d = math.hypot(zx-q[0], zy-q[1])
        want_b = wrap(math.degrees(math.atan2(zy-q[1], zx-q[0])) - q[2])
        print('    stacked %d scans; expected %.0f mm at %+.1f deg'
              % (got, d, want_b))
        print('    %-9s %-10s %-6s %s' % ('bearing', 'median', 'scans',
                                          'what it is'))
        bs = sorted(prof.keys())
        for b in bs:
            bear = b*BEAM_BIN_DEG
            if abs(wrap(bear - want_b)) > span:
                continue
            rng, cnt = prof[b]
            if abs(rng - d) <= 150.0:
                what = 'AT THE MARKER'
            elif rng < d - 150.0:
                what = 'in front, %.0f mm short' % (d - rng)
            else:
                what = 'past it, %.0f mm beyond' % (rng - d)
            print('    %+6.1f    %7.0f mm  %4d   %s' % (bear, rng, cnt, what))
        return prof

    def arena_points(self):
        """Every scan return as an arena-frame point, plus its body bearing.

        The 6.085 deg mount yaw IS applied to the bearing, and the zone file was
        surveyed through the same transform, so the pair stays self-consistent.
        """
        sc = self.sc
        q = self.pose()
        if sc is None or q is None:
            return []
        lo = max(sc.range_min, 0.17)
        out = []
        for k, r in enumerate(sc.ranges):
            if not (math.isfinite(r) and lo < r < sc.range_max):
                continue
            rel = math.degrees(sc.angle_min + k*sc.angle_increment) + LASER_YAW
            mm = r*1000.0
            th = math.radians(q[2] + rel)
            out.append((q[0] + mm*math.cos(th), q[1] + mm*math.sin(th),
                        wrap(rel), mm))
        return out

    def pivot_imu(self, want_hdg, why):
        """Turn until the IMU says the nose is on the heading, and never past it.

        THE IMU IS THE CONTROL SIGNAL HERE, by request. The catch is that this
        gyro's SCALE is tens of percent out - that is what made a pivot asked
        for 72.5 deg deliver 107.7 - so "turn until the gyro says 30" lands
        somewhere that is not 30.

        The fix is that every burst hands over a free calibration: the gyro
        integral across it, and the SETTLED slam heading afterwards, which is
        the only absolute heading on this rover and repeats to ~0.15 deg at a
        standstill. Their ratio IS the scale. So the first burst is driven on
        the nominal scale, the ratio is measured, and every burst after that
        uses the rover's own measured scale instead of a constant.

        slam is never the thing being chased - it is read only between bursts,
        at a full stop, because it LAGS AND THEN JUMPS while the body is
        turning. The IMU decides when to stop.
        """
        q0 = self.pose()
        if q0 is None:
            return False, 'no pose'
        h0 = q0[2]                       # the one absolute reference to start
        want_turn = wrap(want_hdg - h0)
        if abs(want_turn) < MIN_PIVOT_DEG:
            print('    %s: only %+.1f deg wanted, under the %.0f deg this '
                  'chassis can place - leaving it'
                  % (why, want_turn, MIN_PIVOT_DEG))
            return True, 'no pivot needed'
        print('    %s: turn %+.1f deg (%s), %.1f -> %.1f, closing on the IMU'
              % (why, want_turn, 'LEFT' if want_turn > 0 else 'RIGHT',
                 h0, want_hdg))
        scale = GYRO_SCALE
        imu0 = self.gyro
        cal = 'nominal'
        for burst in range(16):
            imu_hdg = wrap(h0 + (self.gyro - imu0)*scale)
            err = wrap(want_hdg - imu_hdg)
            if abs(err) <= PIVOT_TOL:
                break
            g_at_start = self.gyro
            aim = min(abs(err)*BURST_CLOSE, BURST_MAX_DEG)
            tw = Twist()
            tw.angular.z = math.copysign(W_PIVOT, err)
            tw.linear.x = 0.0            # THIS TOOL NEVER DRIVES
            t0 = time.time()
            cap = min(2.2, max(0.35, abs(err)/22.0))
            while time.time() - t0 < cap:
                dg = (self.gyro - g_at_start)*scale
                rem = err - math.copysign(abs(dg), err)
                if rem*err <= 0.0:       # would reach or pass the target
                    break
                if abs(dg) >= aim:
                    break
                self.pub.publish(tw)
                self.spin()
            self.stop()
            self.settle()
            # CALIBRATE: settled slam says what the body really did
            q = self.pose() or q0
            true_turn = wrap(q[2] - h0)
            raw = self.gyro - imu0
            if abs(raw) > 4.0:
                ns = true_turn/raw
                if 0.25 < abs(ns) < 4.0 and (ns > 0) == (raw*true_turn > 0):
                    scale = ns
                    cal = 'measured %.3f' % scale
            imu_hdg = wrap(h0 + raw*scale)
            print('      burst %-2d IMU says %7.1f (%+.1f to go)   slam %7.1f'
                  '   scale %s'
                  % (burst + 1, imu_hdg, wrap(want_hdg - imu_hdg), q[2], cal))
        q = self.pose() or q0
        raw = self.gyro - imu0
        imu_hdg = wrap(h0 + raw*scale)
        print('    IMU finished on %.1f (%.1f off), slam says %.1f (%.1f off)'
              % (imu_hdg, abs(wrap(want_hdg - imu_hdg)),
                 q[2], abs(wrap(want_hdg - q[2]))))
        print('    gyro raw %+.1f deg over the whole turn, scale %s -> %+.1f'
              % (raw, cal, raw*scale))
        print('    body moved %.0f mm while turning'
              % math.hypot(q[0]-q0[0], q[1]-q0[1]))
        off = wrap(want_hdg - q[2])
        return abs(off) <= PIVOT_OK_DEG, '%.1f deg off' % abs(off)

    def pivot(self, want_hdg, why):
        """Turn to an absolute arena heading, and never past it.

        Burst with the gyro, stop, let slam settle, read the heading, repeat.
        The gyro is excellent across one short burst but its SCALE is tens of
        percent out, so it sizes the burst and never lands the turn. Two guards
        stop an overshoot: each burst aims at BURST_CLOSE of what is left, and
        the burst is cut the moment the REMAINING error would cross zero.
        """
        q0 = self.pose()
        if q0 is None:
            return False, 'no pose'
        want_turn = wrap(want_hdg - q0[2])
        if abs(want_turn) < MIN_PIVOT_DEG:
            print('    %s: only %+.1f deg wanted, under the %.0f deg this '
                  'chassis can place - leaving it'
                  % (why, want_turn, MIN_PIVOT_DEG))
            return True, 'no pivot needed'
        print('    %s: turn %+.1f deg (%s), %.1f -> %.1f'
              % (why, want_turn, 'LEFT' if want_turn > 0 else 'RIGHT',
                 q0[2], want_hdg))
        for burst in range(16):
            q = self.pose() or q0
            err = wrap(want_hdg - q[2])
            if abs(err) <= PIVOT_TOL:
                break
            g0 = self.gyro
            aim = min(abs(err)*BURST_CLOSE, BURST_MAX_DEG)
            tw = Twist()
            tw.angular.z = math.copysign(W_PIVOT, err)
            tw.linear.x = 0.0            # THIS TOOL NEVER DRIVES
            t0 = time.time()
            cap = min(2.2, max(0.35, abs(err)/22.0))
            while time.time() - t0 < cap:
                dg = (self.gyro - g0)*GYRO_SCALE
                rem = err - math.copysign(abs(dg), err)
                if rem*err <= 0.0:       # would reach or pass the target
                    break
                if abs(dg) >= aim:
                    break
                self.pub.publish(tw)
                self.spin()
            self.stop()
            self.settle()
            q = self.pose() or q0
            print('      burst %d: at %.1f, %+.1f to go'
                  % (burst + 1, q[2], wrap(want_hdg - q[2])))
        q = self.pose() or q0
        off = wrap(want_hdg - q[2])
        print('    heading %.1f, %.1f off  (body moved %.0f mm during the turn)'
              % (q[2], abs(off), math.hypot(q[0]-q0[0], q[1]-q0[1])))
        return abs(off) <= PIVOT_OK_DEG, '%.1f deg off' % abs(off)


def main():
    go = '--go' in sys.argv
    force_left = '--left' in sys.argv
    # --imu closes the turn on the IMU, calibrating its scale against settled
    # slam between bursts. --slam is the older path, which lands the turn on
    # settled slam directly.
    use_imu = '--slam' not in sys.argv
    zone = 'M1'
    for a in sys.argv[1:]:
        if a in ('M1', 'M2', 'M3'):
            zone = a

    lock = open('/tmp/fpms_commander.lock', 'w')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        print('  another commander holds the wheels - not turning')
        return 1

    zones = json.load(open(os.path.expanduser('~/.fpms_zones.json')))
    if zone not in zones:
        print('  no such zone %s' % zone)
        return 2
    zx, zy = float(zones[zone][0]), float(zones[zone][1])
    half = float(zones[zone][2])

    rclpy.init()
    n = Facer()
    t0 = time.time()
    while time.time()-t0 < 8.0 and (n.ap is None or n.sc is None):
        n.spin(0.1)
    q = n.pose()
    if q is None or n.sc is None:
        print('  no pose or no scan - is slam up?')
        return 1

    print('==============================================================')
    print('  FACE %s   -   TURNS ONLY, nothing drives' % zone)
    print('==============================================================')
    print('  rover at (%.0f, %.0f) heading %.1f' % q)
    brg = math.degrees(math.atan2(zy-q[1], zx-q[0]))
    rel = wrap(brg - q[2])
    print('  %s is at (%.0f, %.0f), %.0f mm away' % (zone, zx, zy,
                                                     math.hypot(zx-q[0],
                                                                zy-q[1])))
    print('  map says: point the nose at %.1f, which is %+.1f from here'
          % (brg, rel))
    print('  +angular.z turns LEFT on this rover (settled by raw scan + raw '
          'gyro), so that is a %s turn'
          % ('LEFT' if rel > 0 else 'RIGHT'))
    if force_left and rel < 0:
        print('  --left given: going the long way round to the LEFT instead '
              '(%+.1f deg of rotation)' % (360.0 + rel))

    print('\n  --- what the scanner sees toward %s ---' % zone)
    prof = n.profile_around(zx, zy)
    seen = n.see_target(zx, zy, half, prof)
    if seen is None:
        print('\n  lidar CANNOT confirm %s (needs %d returns at %.0f +-%.0f mm)'
              % (zone, MIN_HITS, math.hypot(zx-q[0], zy-q[1]),
                 half + RANGE_SLOP_MM))
    else:
        print('\n  lidar CONFIRMS %s: %d returns, %.0f mm away, bearing %+.1f '
              '(map said %+.1f)'
              % (zone, seen['hits'], seen['range'], seen['bearing'],
                 seen['expected_bearing']))
        print('  it puts %s at (%.0f, %.0f), %.0f mm from the surveyed spot'
              % (zone, seen['x'], seen['y'], seen['off_map']))
    if not go:
        print('  (nothing moved - pass --go to turn)')
        return 0

    print('\n--- 1/2  turn to the MAP coordinate ---')
    turn = n.pivot_imu if use_imu else n.pivot
    ok, why = turn(brg, 'map')
    if not ok:
        print('  turn failed: %s' % why)
        n.stop()
        return 1

    print('\n--- 2/2  let the lidar centre the nose on the cluster ---')
    q = n.pose() or q
    n.settle(10)
    seen = n.see_target(zx, zy, half)
    if seen is None:
        print('    lidar cannot confirm it from here - keeping the map heading')
        n.stop()
        q = n.pose() or q
        print('\n  FACING %.1f (map said %.1f)' % (q[2], brg))
        return 1
    print('    confirmed: %d returns, %.0f mm away, bearing %+.1f off the nose,'
          ' angular spread %.1f deg'
          % (seen['hits'], seen['range'], seen['bearing'], seen['spread']))
    print('    %.0f mm from the surveyed coordinate' % seen['off_map'])
    if abs(seen['bearing']) > TRIM_MAX_DEG:
        print('    %+.1f off the nose is past the %.0f deg trim limit - that is'
              ' not the marker, keeping the map heading'
              % (seen['bearing'], TRIM_MAX_DEG))
    else:
        turn(wrap(q[2] + seen['bearing']), 'lidar trim')

    n.stop()
    n.settle(10)
    q = n.pose() or q
    fin = n.see_target(zx, zy, half)
    print('\n==============================================================')
    print('  FACING %.1f   (map bearing to %s was %.1f)' % (q[2], zone, brg))
    if fin is not None:
        print('  %s now sits %+.1f deg off the nose, %.0f mm away, on %d returns'
              % (zone, fin['bearing'], fin['range'], fin['hits']))
        print('  %s' % ('CENTRED on it' if abs(fin['bearing']) <= 3.0
                        else 'not centred - %.1f deg out' % abs(fin['bearing'])))
    else:
        print('  lidar cannot confirm %s from this heading' % zone)
    print('  rover at (%.0f, %.0f)   nothing was driven' % (q[0], q[1]))
    print('==============================================================')
    sys.stdout.flush()
    return 0


if __name__ == '__main__':
    try:
        rc = main()
    finally:
        sys.stdout.flush()
        sys.stderr.flush()
    os._exit(rc)
