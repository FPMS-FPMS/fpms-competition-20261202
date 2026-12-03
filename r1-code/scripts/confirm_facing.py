#!/usr/bin/env python3
"""Is the scanner pointing at the MIDDLE of the M1 zone? Read-only.

Publishes nothing. There is no publisher in this file at all, so it cannot
move the rover.

Two different questions get answered, because they have different answers:

  1. THE SURVEYED ZONE. Where ~/.fpms_zones.json says M1's centre is. This is
     what the planner aims at and what Cortex draws.
  2. WHAT THE SCANNER ACTUALLY SEES. The angular EXTENT of the returns coming
     off the box - its left edge, its right edge, and the midpoint between
     them. If the nose is centred on the object, those returns are symmetric
     about 0 deg, and the asymmetry is the error in degrees and in mm.

The second is the real test of "facing the middle": it needs no coordinate to
be right, only the object to be seen from both sides of the nose.
"""
import json
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan

Q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
               history=HistoryPolicy.KEEP_LAST)
LASER_YAW = 6.0848
SCAN_STACK = 30          # more than the facing tool: this is a measurement
BEAM_BIN_DEG = 0.75
RANGE_SLOP_MM = 250.0
BEAR_SLOP_DEG = 9.0
CENTRED_DEG = 1.5        # inside this, call it centred


def wrap(d):
    return (d + 180.0) % 360.0 - 180.0


class Look(Node):
    def __init__(self):
        super().__init__('confirm_facing')
        self.ap = None
        self.sc = None
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 lambda m: setattr(self, 'ap', m), Q)
        self.create_subscription(LaserScan, '/scan_fixed',
                                 lambda m: setattr(self, 'sc', m), Q)

    def pose(self):
        p = self.ap.pose.position
        o = self.ap.pose.orientation
        return (p.x, p.y, math.degrees(math.atan2(
            2.0*(o.w*o.z + o.x*o.y), 1.0 - 2.0*(o.y*o.y + o.z*o.z))))


def main():
    zone = 'M1'
    for a in sys.argv[1:]:
        if a in ('M1', 'M2', 'M3'):
            zone = a
    z = json.load(open(os.path.expanduser('~/.fpms_zones.json')))
    zx, zy, half = float(z[zone][0]), float(z[zone][1]), float(z[zone][2])

    rclpy.init()
    n = Look()
    t0 = time.time()
    while time.time()-t0 < 8.0 and (n.ap is None or n.sc is None):
        rclpy.spin_once(n, timeout_sec=0.1)
    if n.ap is None or n.sc is None:
        print('  no pose or no scan')
        return 1

    q = n.pose()
    # stack scans: the rover is standing still, so they align exactly
    buckets = {}
    got, last = 0, None
    t0 = time.time()
    while got < SCAN_STACK and time.time()-t0 < 12.0:
        rclpy.spin_once(n, timeout_sec=0.02)
        sc = n.sc
        if sc is None or sc is last:
            continue
        last = sc
        got += 1
        lo = max(sc.range_min, 0.17)
        for k, r in enumerate(sc.ranges):
            if not (math.isfinite(r) and lo < r < sc.range_max):
                continue
            rel = math.degrees(sc.angle_min + k*sc.angle_increment) + LASER_YAW
            buckets.setdefault(round(wrap(rel)/BEAM_BIN_DEG), []).append(r*1000.0)
    prof = {}
    for b, v in buckets.items():
        v.sort()
        prof[b] = v[len(v)//2]

    d = math.hypot(zx-q[0], zy-q[1])
    want_b = wrap(math.degrees(math.atan2(zy-q[1], zx-q[0])) - q[2])

    print('=' * 62)
    print('  IS THE SCANNER FACING THE MIDDLE OF %s?' % zone)
    print('=' * 62)
    print('  rover      (%.0f, %.0f) heading %.1f' % q)
    print('  stacked    %d scans' % got)
    print()
    print('  1) THE SURVEYED ZONE')
    print('     %s centre   (%.0f, %.0f), half-width %.0f mm' % (zone, zx, zy,
                                                                 half))
    print('     distance     %.0f mm' % d)
    print('     bearing      %+.2f deg off the nose' % want_b)
    print('     %s' % ('CENTRED on the surveyed centre (within %.1f deg)'
                       % CENTRED_DEG if abs(want_b) <= CENTRED_DEG
                       else 'OFF by %.2f deg = %.0f mm sideways at that range'
                       % (abs(want_b), abs(math.radians(want_b))*d)))

    # the returns that belong to the box
    rlo, rhi = d - half - RANGE_SLOP_MM, d + half + RANGE_SLOP_MM
    ang = math.degrees(math.atan2(half, max(d, 1.0))) + BEAR_SLOP_DEG
    hits = sorted((b*BEAM_BIN_DEG, prof[b]) for b in prof
                  if abs(wrap(b*BEAM_BIN_DEG - want_b)) <= ang
                  and rlo <= prof[b] <= rhi)
    print()
    print('  2) WHAT THE SCANNER SEES')
    if len(hits) < 2:
        print('     only %d consistent return(s) - cannot judge centring'
              % len(hits))
        rclpy.shutdown()
        return 1
    print('     %d returns at %.0f - %.0f mm:' % (len(hits), hits[0][1],
                                                  hits[-1][1]))
    for b, r in hits:
        side = 'LEFT ' if b > 0 else ('RIGHT' if b < 0 else 'dead ')
        print('       %+6.2f deg  %7.0f mm   %s of the nose' % (b, r, side))
    lo_b, hi_b = hits[0][0], hits[-1][0]
    mid = (lo_b + hi_b)/2.0
    span = hi_b - lo_b
    rng = sum(h[1] for h in hits)/len(hits)
    print()
    print('     right edge   %+.2f deg' % lo_b)
    print('     left edge    %+.2f deg' % hi_b)
    print('     MIDPOINT     %+.2f deg   <- where the middle of the object is'
          % mid)
    print('     angular span %.2f deg, which at %.0f mm is %.0f mm of object'
          % (span, rng, abs(math.radians(span))*rng))
    print('     (the box is %.0f mm wide, so %s)'
          % (half*2,
             'that is the whole face' if abs(math.radians(span))*rng >= half*1.4
             else 'only part of it is in view'))
    off_mm = abs(math.radians(mid))*rng
    print()
    print('=' * 62)
    if abs(mid) <= CENTRED_DEG:
        print('  CENTRED. The middle of the object sits %+.2f deg off the nose'
              % mid)
        print('  = %.0f mm sideways at %.0f mm. Inside the %.1f deg tolerance.'
              % (off_mm, rng, CENTRED_DEG))
    else:
        print('  NOT CENTRED. The middle of the object is %+.2f deg off the '
              'nose' % mid)
        print('  = %.0f mm sideways at %.0f mm. Turn %s by %.2f deg.'
              % (off_mm, rng, 'LEFT' if mid > 0 else 'RIGHT', abs(mid)))
    print('  Surveyed centre says %+.2f, the object itself says %+.2f - they '
          'differ by %.2f deg' % (want_b, mid, abs(wrap(mid - want_b))))
    print('=' * 62)
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    rc = main()
    sys.stdout.flush()
    os._exit(rc)
