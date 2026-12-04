#!/usr/bin/env python3
"""Offline: Mission._tree_at_target (REAL mission.py) on synthetic LD19 scans of the 16:06 scene: rover at (690, 1051)
h +26.8 (FINAL check 1), M2's coordinate from geometry, the tree trunk/pot (~80 mm wide) ~50 mm from the coordinate, and
a person's legs (2 x ~90 mm) whose centre is ~255 mm from it. usage: test_treelock.py PKGDIR"""
import math, os, sys, types, importlib.util
pkg = sys.argv[1]
sys.path.insert(0, os.path.dirname(pkg))
from fpms_rover2 import geometry as G
spec = importlib.util.spec_from_file_location("fpms_rover2.mission_t", os.path.join(pkg, "mission.py"),
                                              submodule_search_locations=None)
M = importlib.util.module_from_spec(spec); M.__package__ = "fpms_rover2"; spec.loader.exec_module(M)
M2 = G.ZONES["M2"]
print("M2 coordinate:", M2)
P0 = (690.0, 1051.0, 26.8)
def scan_of(objs, pose):
    n = 450; inc = 2 * math.pi / n
    ranges = [0.0] * n
    for (cx, cy, rad) in objs:
        for i in range(n):
            b = math.radians(pose[2]) + (-math.pi + i * inc)
            dx, dy = math.cos(b), math.sin(b)
            ox, oy = cx - pose[0], cy - pose[1]
            t = ox * dx + oy * dy
            dd = (ox - t * dx) ** 2 + (oy - t * dy) ** 2
            if t > 0 and dd <= rad * rad:
                r = (t - math.sqrt(rad * rad - dd)) / 1000.0
                if ranges[i] == 0.0 or r < ranges[i]:
                    ranges[i] = r
    return types.SimpleNamespace(ranges=ranges, angle_min=-math.pi, angle_increment=inc)
class C:
    def __init__(s, sc): s.sc = sc
    def fresh_scan(s, t): return s.sc
    def scan(s): return s.sc
def lock(objs, tol=None):
    m = object.__new__(M.Mission)
    m.log = lambda x: print("    log:", x)
    m.perc = types.SimpleNamespace(live_pose=lambda: P0)
    m.c = C(scan_of(objs, P0))
    return m._tree_at_target(M2, "M2", tol=tol) if tol is not None else m._tree_at_target(M2, "M2")
bt = G.bearing_deg(P0[:2], M2)
tree = G.project(M2, bt + 100.0, 50.0)            # trunk 50 mm off the coordinate
tree = (tree[0], tree[1], 40.0)
pc = G.project(M2, bt - 75.0, 255.0)             # person ~255 mm off, to the right
legs = [(G.project(pc, bt + 90, 60)[0], G.project(pc, bt + 90, 60)[1], 45.0),
        (G.project(pc, bt - 90, 60)[0], G.project(pc, bt - 90, 60)[1], 45.0)]
for name, objs in (("tree + person", [tree] + legs), ("person only (tree's cluster lost/merged)", legs), ("tree only", [tree])):
    for tol in (None, M.FINAL_TREE_TOL_MM):
        r = lock(objs, tol)
        print("%-42s gate %-5s -> %s" % (name, "300" if tol is None else "%.0f" % tol,
              "none" if r is None else "%+.1f deg, %.0f mm, centre %.0f mm from M2" % r))
