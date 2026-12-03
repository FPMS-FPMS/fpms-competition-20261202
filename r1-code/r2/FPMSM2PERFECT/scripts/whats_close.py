#!/usr/bin/env python3
"""Where is the nearest thing to the BODY, and in which direction?

Answers the pre-flight line "nearest object is NNNmm from the BODY" - which
is the number that decides whether a reverse is possible at all.
"""
import os, sys, time
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import rclpy
from fpms_rover2 import geometry as G, ros_node as R
from fpms_rover2.estimator import _clean

rclpy.init()
n = R.RoverNode(); c = R.Chassis(n)
s = c.fresh_scan(timeout=10.0)
if s is None:
    print("no scan"); sys.exit(1)

rows = []
for i, r in enumerate(_clean(s.ranges, s.range_max)):
    if r is None:
        continue
    import math
    deg = math.degrees(s.angle_min + i * s.angle_increment)
    rows.append((G.body_clearance_mm(deg, r * 1000.0), deg, r * 1000.0))
rows.sort()

def sector(d):
    if -45 <= d <= 45:   return "FRONT"
    if 45 < d <= 135:    return "LEFT"
    if -135 <= d < -45:  return "RIGHT"
    return "BEHIND"

print("the 12 closest returns, by BODY clearance")
print("  gap     bearing    range   sector")
for gap, deg, mm in rows[:12]:
    print("  %6.0f  %+8.1f  %7.0f   %s" % (gap, deg, mm, sector(deg)))

print()
for name, lo, hi in (("FRONT", -45, 45), ("LEFT", 45, 135),
                     ("RIGHT", -135, -45), ("BEHIND", 135, 180)):
    sel = [g for g, d, _ in rows if (lo <= d <= hi) or
           (name == "BEHIND" and d <= -135)]
    print("  %-7s nearest body gap %s" % (name, "%.0f mm" % min(sel) if sel else "clear"))
n.destroy_node(); rclpy.shutdown()
