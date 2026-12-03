#!/usr/bin/env python3
"""Does the LiDAR agree with where the pose says the rover is? Read-only.

No publisher of any kind in this file, so it cannot move the rover.

HOW IT KNOWS. The markers are surveyed, fixed places. From any pose you can
predict the RANGE and BEARING to each of them. The scan then either finds
something at that range and bearing or it does not. Three markers in known
places are three independent checks on one pose, and they cannot all agree by
accident.

Each is stacked over many scans and matched by RANGE CONSISTENCY, not by
clustering: at 1.7 m a 146 mm box is about seven of the D500's 0.72 deg beams
and often only one or two come back, so a cluster test reports "nothing there"
on a marker in plain sight. A range test works on two returns.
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
SELF_LO, SELF_HI = 90.0, 150.0
STACK = 25
BIN = 0.75
RANGE_SLOP = 250.0
BEAR_SLOP = 8.0
MIN_HITS = 2
W_ARENA, H_ARENA = 1300.0, 1950.0
ROVER_R, AIR = 145.0, 40.0


def wrap(d):
    return (d + 180.0) % 360.0 - 180.0


class W(Node):
    def __init__(self):
        super().__init__('where_am_i')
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
    rclpy.init()
    n = W()
    t0 = time.time()
    while time.time()-t0 < 8.0 and (n.ap is None or n.sc is None):
        rclpy.spin_once(n, timeout_sec=0.1)
    if n.ap is None or n.sc is None:
        print('  no pose or no scan')
        return 1
    q = n.pose()

    # stack the scans; the rover must be standing still for this
    buckets = {}
    got, last = 0, None
    t0 = time.time()
    while got < STACK and time.time()-t0 < 10.0:
        rclpy.spin_once(n, timeout_sec=0.02)
        if n.sc is None or n.sc is last:
            continue
        last = n.sc
        got += 1
        for k, r in enumerate(n.sc.ranges):
            mm = r*1000.0
            if not (math.isfinite(r) and mm > 35.0 and r < n.sc.range_max):
                continue
            a = math.degrees(n.sc.angle_min + k*n.sc.angle_increment) \
                + LASER_YAW
            if SELF_LO <= wrap(a) <= SELF_HI:
                continue
            buckets.setdefault(round(wrap(a)/BIN), []).append(mm)
    prof = {}
    for b, v in buckets.items():
        v.sort()
        prof[b] = v[len(v)//2]

    tf = json.load(open(os.path.expanduser('~/.fpms_arena_tf.json')))
    hx, hy = tf['home_arena'][0], tf['home_arena'][1]
    z = json.load(open(os.path.expanduser('~/.fpms_zones.json')))

    print('=' * 68)
    print('  WHERE AM I?   -   the pose, checked against the markers')
    print('=' * 68)
    print('  the pose says   (%.0f, %.0f) heading %.1f' % q)
    print('  HOME is at      (%.0f, %.0f)  ->  %.0f mm away, bearing %+.1f'
          % (hx, hy, math.hypot(hx-q[0], hy-q[1]),
             wrap(math.degrees(math.atan2(hy-q[1], hx-q[0])) - q[2])))
    inside = (ROVER_R+AIR <= q[0] <= W_ARENA-ROVER_R-AIR
              and ROVER_R+AIR <= q[1] <= H_ARENA-ROVER_R-AIR)
    print('  inside the drivable area: %s' % ('yes' if inside else 'NO'))
    print('  stacked %d scans\n' % got)

    print('  %-5s %-14s %-9s %-9s %-8s %s'
          % ('zone', 'surveyed at', 'predicted', 'measured', 'error', 'verdict'))
    agree, seen = [], 0
    for k in ('M1', 'M2', 'M3'):
        v = z.get(k)
        if not (isinstance(v, list) and len(v) >= 3):
            continue
        zx, zy, half = float(v[0]), float(v[1]), float(v[2])
        d = math.hypot(zx-q[0], zy-q[1])
        b = wrap(math.degrees(math.atan2(zy-q[1], zx-q[0])) - q[2])
        rlo, rhi = d - half - RANGE_SLOP, d + half + RANGE_SLOP
        ang = math.degrees(math.atan2(half, max(d, 1.0))) + BEAR_SLOP
        hits = [(bb*BIN, prof[bb]) for bb in prof
                if abs(wrap(bb*BIN - b)) <= ang and rlo <= prof[bb] <= rhi]
        if len(hits) < MIN_HITS:
            print('  %-5s (%4.0f,%4.0f)   %5.0f mm   %-9s %-8s %s'
                  % (k, zx, zy, d, 'nothing', '-', 'not visible from here'))
            continue
        seen += 1
        rng = sum(h[1] for h in hits)/len(hits)
        mid = (min(h[0] for h in hits) + max(h[0] for h in hits))/2.0
        err = rng - d
        agree.append(abs(err))
        print('  %-5s (%4.0f,%4.0f)   %5.0f mm   %5.0f mm   %+6.0f  '
              '%d returns at %+.1f deg (predicted %+.1f)'
              % (k, zx, zy, d, rng, err, len(hits), mid, b))

    print()
    print('=' * 68)
    if not agree:
        print('  NO MARKER VISIBLE, so the lidar cannot confirm this pose.')
        print('  That is not the same as the pose being wrong - from here the')
        print('  markers may simply be occluded or edge-on.')
    else:
        worst = max(agree)
        print('  %d of 3 markers confirm the pose; worst range error %.0f mm'
              % (seen, worst))
        if worst <= 120.0:
            print('  THE POSE IS GOOD - the lidar and the map agree.')
        elif worst <= 260.0:
            print('  CLOSE - within the error of a box that may have been')
            print('  nudged. Trust the pose, but re-survey if it persists.')
        else:
            print('  THEY DISAGREE by more than a moved box explains. Either')
            print('  the frame has drifted or that marker is not where the')
            print('  zone file says. Re-anchor on HOME and check again.')
    print('=' * 68)
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    rc = main()
    sys.stdout.flush()
    os._exit(rc)
