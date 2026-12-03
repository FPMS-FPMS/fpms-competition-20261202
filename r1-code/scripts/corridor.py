#!/usr/bin/env python3
"""Is there a CONTINUOUS lane up the mat, and if not, what must move?

Read-only; no publisher in this file.

CORRECTING AN EARLIER MISTAKE. The first version of this reported the WIDTH of
each free band and compared it against the rover's body, concluding a 280 mm
band could not pass a 290 mm rover. That was wrong twice over: the band is the
range of valid CENTRE positions, so any single free centre is enough to pass,
and a band is therefore passable even when it is narrower than the body.

The real question is whether consecutive bands share a centre position. A lane
only exists if you can be at some x in one band and still be at a legal x in
the next - otherwise the route would have to step sideways, which this chassis
cannot do at all. Measured, the two blocked bands wanted x 865-1125 and then
x 185-525: both passable alone, no x in common, so no lane.
"""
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
LZ = 6.0848
SELF_LO, SELF_HI = 90.0, 150.0
ROVER_R = 145.0
AIR = 25.0               # a little margin on the body, not a whole body width
XLO, XHI = ROVER_R + 40.0, 1300.0 - ROVER_R - 40.0
STEP = 10.0
BAND = 100.0


def wrap(d):
    return (d + 180.0) % 360.0 - 180.0


class C(Node):
    def __init__(self):
        super().__init__('corridor')
        self.ap = None
        self.sc = None
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 lambda m: setattr(self, 'ap', m), Q)
        self.create_subscription(LaserScan, '/scan_fixed',
                                 lambda m: setattr(self, 'sc', m), Q)


def runs_of(band_pts, need):
    """Ranges of x where a rover CENTRE clears everything in this band."""
    out, run_start = [], None
    x = XLO
    while x <= XHI:
        clear = all(abs(x-bx) > need for bx in band_pts)
        if clear and run_start is None:
            run_start = x
        elif not clear and run_start is not None:
            out.append((run_start, x-STEP))
            run_start = None
        x += STEP
    if run_start is not None:
        out.append((run_start, XHI))
    return out


def main():
    rclpy.init()
    n = C()
    t0 = time.time()
    while time.time()-t0 < 8.0 and (n.ap is None or n.sc is None):
        rclpy.spin_once(n, timeout_sec=0.1)
    if n.ap is None or n.sc is None:
        print('  no pose or no scan')
        return 1
    p, o = n.ap.pose.position, n.ap.pose.orientation
    hdg = math.degrees(math.atan2(2*(o.w*o.z+o.x*o.y),
                                  1-2*(o.y*o.y+o.z*o.z)))
    rx, ry = p.x, p.y

    pts = []
    got, last = 0, None
    t0 = time.time()
    while got < 25 and time.time()-t0 < 10.0:
        rclpy.spin_once(n, timeout_sec=0.02)
        if n.sc is None or n.sc is last:
            continue
        last = n.sc
        got += 1
        for k, r in enumerate(n.sc.ranges):
            mm = r*1000.0
            if not (math.isfinite(r) and mm > 35.0 and r < n.sc.range_max):
                continue
            a = n.sc.angle_min + k*n.sc.angle_increment + math.radians(LZ)
            if SELF_LO <= wrap(math.degrees(a)) <= SELF_HI:
                continue
            th = math.radians(hdg) + a
            x, y = rx + mm*math.cos(th), ry + mm*math.sin(th)
            if 0 <= x <= 1300 and 0 <= y <= 1950:
                pts.append((x, y))

    need = ROVER_R + AIR
    print('=' * 70)
    print('  IS THERE A LANE UP THE MAT?')
    print('=' * 70)
    print('  rover (%.0f, %.0f) hdg %.1f, %d on-mat returns over %d scans'
          % (rx, ry, hdg, len(pts), got))
    print('  a rover CENTRE clears if nothing is within %.0f mm of it'
          % need)
    print('  (%.0f mm body half-width + %.0f mm air)\n' % (ROVER_R, AIR))

    y0 = max(200.0, ry + 150.0)
    bands = []
    print('  %-14s %s' % ('y band', 'legal centre positions'))
    while y0 < 1800.0:
        band = [x for (x, y) in pts if y0 <= y < y0 + BAND]
        rs = runs_of(band, need)
        bands.append((y0, rs, len(band)))
        if not band:
            txt = 'nothing seen - open'
        elif not rs:
            txt = 'NONE - fully blocked'
        else:
            txt = ', '.join('%.0f-%.0f' % (a, b) for a, b in rs)
        print('  y %4.0f-%-4.0f   %s' % (y0, y0+BAND, txt))
        y0 += BAND

    # a lane needs a centre x that stays legal through every band
    feasible = [(XLO, XHI)]
    for (yy, rs, cnt) in bands:
        if not rs:
            feasible = []
            break
        nxt = []
        for (a1, b1) in feasible:
            for (a2, b2) in rs:
                lo, hi = max(a1, a2), min(b1, b2)
                if hi >= lo:
                    nxt.append((lo, hi))
        feasible = nxt
        if not feasible:
            break
    print()
    print('=' * 70)
    if feasible:
        print('  A STRAIGHT LANE EXISTS: centre x %s'
              % ', '.join('%.0f-%.0f' % (a, b) for a, b in feasible))
        print('  the rover can drive straight up the mat at that x.')
    else:
        print('  NO SINGLE x IS LEGAL THROUGH EVERY BAND, so there is no')
        print('  straight lane. Where consecutive bands disagree:')
        prev = None
        for (yy, rs, cnt) in bands:
            if not rs:
                print('    y %4.0f-%-4.0f is fully blocked - nothing can pass'
                      % (yy, yy+BAND))
                prev = rs
                continue
            if prev:
                shared = []
                for (a1, b1) in prev:
                    for (a2, b2) in rs:
                        lo, hi = max(a1, a2), min(b1, b2)
                        if hi >= lo:
                            shared.append((lo, hi))
                if not shared:
                    print('    y %4.0f-%-4.0f wants x %s' % (
                        yy-BAND, yy,
                        ', '.join('%.0f-%.0f' % r for r in prev)))
                    print('    y %4.0f-%-4.0f wants x %s  <- NO OVERLAP'
                          % (yy, yy+BAND,
                             ', '.join('%.0f-%.0f' % r for r in rs)))
            prev = rs
        print()
        print('  TO OPEN A LANE, move ONE of the two blockers so the ranges')
        print('  overlap. Either is enough; there is no need to clear both.')
    print('=' * 70)
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    rc = main()
    sys.stdout.flush()
    os._exit(rc)
