#!/usr/bin/env python3
"""scan_quality.py - is the LiDAR steady, or does it come and go?

    ~/scan-quality          20 scans
    ~/scan-quality 60       60 scans

Ported from Rover 2's fpms_rover2/scripts/scan_quality.py 2026-10-19, whose
entire docstring is the reason this exists:

    "Run 191's pre-flight saw 339 usable returns, then 172 a minute later with
     the scene reading wide open. One of those is wrong. This samples N whole
     scans and REPORTS THE SPREAD rather than trusting any single one."

Rover 1 needed this for the same reason: its obstacle survey read 16, then 17,
18, 21, 22 and 43 solid cells across one evening, and each count produced a
different verdict about whether M3 was reachable. A planner fed one lucky scan
is a planner that flips.

WHAT IT CHECKS, and why each one has bitten this rover
  bins per scan      constant?   the raw /scan is 500-505 points because one
                                 revolution does not land on an integer bin
                                 count; scan_fixer normalises it. If this is
                                 not constant, scan_fixer is not in the path.
  exact 0.0          must be 0   "Nav2 reads a literal 0.0 as an obstacle IN
                                 CONTACT WITH THE SENSOR - a rover ringed by
                                 360 phantom obstacles at range zero, WHICH
                                 READS AS A LIDAR FAULT RATHER THAN A UNITS
                                 BUG" (Rover 2, fpms_lidar_ros.py)
  usable spread      < ~10%      the number that decides whether a plan is
                                 reproducible
  nearest return     sanity      self-returns below the 170 mm floor should
                                 already be inf; a finite reading under it
                                 means the floor is not being applied
  rate               ~10 Hz      the scanner spins at ~9.8 Hz, so anything
                                 near 10 is right and 5 is half the scans lost
"""
import math
import statistics as S
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan

TOPIC = '/scan_fixed'
FLOOR_MM = 170.0


def main():
    want = int(sys.argv[1]) if len(sys.argv) > 1 else 20
    got = []
    q = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)

    class N(Node):
        def __init__(s):
            super().__init__('scan_quality')
            s.create_subscription(LaserScan, TOPIC, lambda m: got.append((time.time(), m)), q)

    rclpy.init()
    n = N()
    ev = threading.Event()
    threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                     for _ in iter(lambda: not ev.is_set(), False)],
                     daemon=True).start()
    t0 = time.time()
    while len(got) < want and time.time() - t0 < want * 0.4 + 15:
        time.sleep(0.05)
    ev.set()

    if len(got) < 3:
        print('  only %d scans on %s in %.0f s - the feed is dead or slow'
              % (len(got), TOPIC, time.time() - t0))
        return 1

    lens, us, zz, nn, ii, near = [], [], [], [], [], []
    for _ts, m in got:
        r = list(m.ranges)
        lens.append(len(r))
        fin = [x for x in r if math.isfinite(x) and 0.0 < x < m.range_max]
        us.append(len(fin))
        zz.append(sum(1 for x in r if x == 0.0))
        nn.append(sum(1 for x in r if math.isnan(x)))
        ii.append(sum(1 for x in r if math.isinf(x)))
        if fin:
            near.append(min(fin) * 1000.0)
    span = got[-1][0] - got[0][0]
    hz = (len(got) - 1) / span if span > 0 else 0.0
    mean_us = S.mean(us)
    spread = max(us) - min(us)
    pct = 100.0 * spread / mean_us if mean_us else 0.0

    print('  %d scans over %.1f s  =  %.2f Hz' % (len(got), span, hz))
    print('  bins per scan     %-22s %s'
          % (sorted(set(lens)), 'CONSTANT' if len(set(lens)) == 1 else 'VARYING - scan_fixer not in the path?'))
    print('  usable returns    min %d  max %d  mean %.0f' % (min(us), max(us), mean_us))
    print('  SPREAD            %d  (%.1f%% of mean)        %s'
          % (spread, pct, 'steady' if pct < 10.0 else 'UNSTEADY - this is what flips a plan'))
    print('  exact 0.0         %-22d %s'
          % (sum(zz), 'good' if sum(zz) == 0 else 'BAD - Nav2 reads these as obstacles at the sensor'))
    print('  NaN               %d' % sum(nn))
    print('  inf (no return)   min %d  max %d' % (min(ii), max(ii)))
    if near:
        print('  nearest return    %.0f mm  (floor is %.0f)        %s'
              % (min(near), FLOOR_MM,
                 'good' if min(near) >= FLOOR_MM - 1 else 'BELOW THE FLOOR - self-returns are leaking through'))
    bad = (len(set(lens)) != 1) or sum(zz) or pct >= 10.0 or hz < 5.0
    print('  VERDICT: %s' % ('NOT TRUSTWORTHY - fix the above before planning' if bad
                             else 'TRUSTWORTHY - steady, clean, %0.1f Hz' % hz))
    n.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
