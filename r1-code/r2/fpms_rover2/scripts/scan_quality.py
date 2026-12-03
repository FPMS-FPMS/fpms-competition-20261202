#!/usr/bin/env python3
"""Is the LiDAR steady, or does it come and go?

Run 191's pre-flight saw 339 usable returns, then 172 a minute later with
the scene reading wide open. One of those is wrong. This samples N whole
scans and reports the spread rather than trusting any single one.
"""
import math, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import rclpy
from fpms_rover2 import geometry as G, ros_node as R, safety as S
from fpms_rover2.estimator import _clean

N = int(sys.argv[1]) if len(sys.argv) > 1 else 15
rclpy.init()
n = R.RoverNode(); c = R.Chassis(n)
c.fresh_scan(timeout=10.0)

rows = []
for i in range(N):
    s = c.fresh_scan(timeout=3.0)
    if s is None:
        print("%2d  NO SCAN" % i); continue
    usable = sum(1 for r in s.ranges
                 if r is not None and math.isfinite(r) and r > 0.05)
    gap = S.nearest_body_gap_mm(s.ranges, s.angle_min, s.angle_increment,
                                s.range_max)
    fwd = S.corridor_clear_mm(s.ranges, s.angle_min, s.angle_increment,
                              s.range_max, 0.0, S.FLOOR_HALF_MM, 1500.0)
    rows.append((usable, gap, fwd))
    print("%2d  usable %4d   nearest body gap %7s   dead ahead %7s"
          % (i, usable,
             "%.0f mm" % gap if gap is not None else "-",
             "%.0f mm" % fwd if fwd is not None else "clear"))

if rows:
    u = [r[0] for r in rows]
    print()
    print("usable returns: min %d  max %d  mean %.0f  spread %d"
          % (min(u), max(u), sum(u)/len(u), max(u)-min(u)))
    seen = [r[2] for r in rows if r[2] is not None]
    print("dead ahead seen in %d of %d scans%s"
          % (len(seen), len(rows),
             ", nearest %.0f mm" % min(seen) if seen else ""))
n.destroy_node(); rclpy.shutdown()
