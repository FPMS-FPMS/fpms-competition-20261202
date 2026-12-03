#!/usr/bin/env python3
"""The PLANNING GOAL must clear the vase; HAZARD SCORING must not.

run-156: the landmark fix worked - pre-flight now reports 1 obstacle, the
real one, and the vases are recognised as zones. A* still aborted with
status 6, and the goal was no longer being backed off.

My goal_clear_of_obstacles (2d4af0c) checks OBSTACLES, and the vase has
just been removed from OBSTACLES by design. But Nav2's costmap is built
from the RAW SCAN: it does not know or care about our zone classification.
The vase is still physically at 882,1097, still 55mm from the 842,1058
standoff, still inflated by 0.16m - so NavFn still refuses the goal.

These are two different questions and they need two different lists:

  HAZARD SCORING - what the route must keep away from. The target vase must
  NOT be in it, or the rover plans detours around its own destination. That
  is OBSTACLES, and 7700f5a fixed it.

  THE PLANNING GOAL - must satisfy Nav2's costmap, which sees every physical
  return regardless of what we call it. That needs EVERY on-floor cluster,
  zones included.

find_obstacles now records every on-floor cluster in FLOOR_CLUSTERS before
the zone filter runs, and goal_clear_of_obstacles reads that instead. The
returned obstacle list is unchanged, so hazard scoring keeps ignoring the
target vase exactly as it should.
"""
import ast
import shutil
import sys

PATH = "route_mission.py"

REPLACEMENTS = [
    (
        "OBSTACLES = []            # [(xy, radius_mm)], every obstacle seen at pre-flight",

        "OBSTACLES = []            # [(xy, radius_mm)], every obstacle seen at pre-flight\n"
        "FLOOR_CLUSTERS = []       # EVERY on-floor cluster including the zone vases.\n"
        "                          # Nav2's costmap is built from the raw scan and\n"
        "                          # does not know our zone classification, so a\n"
        "                          # PLANNING GOAL has to clear the vase even though\n"
        "                          # HAZARD SCORING must not avoid the target.",
    ),
    (
        "    out = []\n"
        "    if scan is None or pose is None:\n"
        "        return out",

        "    global FLOOR_CLUSTERS\n"
        "    out = []\n"
        "    allc = []\n"
        "    if scan is None or pose is None:\n"
        "        return out",
    ),
    (
        "        if any(math.hypot(px - m[0], py - m[1]) <= LANDMARK_EXCLUDE_MM\n"
        "               for m in (M1, M2)):\n"
        "            continue            # a FIXED zone, and zones are scored separately\n"
        "        rad = min(max(w_ / 2.0, OBSTACLE_MIN_RADIUS_MM),\n"
        "                  OBSTACLE_MAX_RADIUS_MM)\n"
        "        out.append(((px, py), rad))\n"
        "    out = merge_obstacles(out)",

        "        rad = min(max(w_ / 2.0, OBSTACLE_MIN_RADIUS_MM),\n"
        "                  OBSTACLE_MAX_RADIUS_MM)\n"
        "        # EVERY on-floor cluster, zone or not - what Nav2's costmap\n"
        "        # actually contains. The PLANNING GOAL is checked against this.\n"
        "        allc.append(((px, py), rad))\n"
        "        if any(math.hypot(px - m[0], py - m[1]) <= LANDMARK_EXCLUDE_MM\n"
        "               for m in (M1, M2)):\n"
        "            continue            # a FIXED zone, and zones are scored separately\n"
        "        out.append(((px, py), rad))\n"
        "    FLOOR_CLUSTERS = merge_obstacles(allc)\n"
        "    out = merge_obstacles(out)",
    ),
    (
        "    for xy, r in OBSTACLES:\n"
        "        need = r + COSTMAP_INFLATION_MM + GOAL_CLEAR_EXTRA_MM",

        "    for xy, r in (FLOOR_CLUSTERS or OBSTACLES):\n"
        "        need = r + COSTMAP_INFLATION_MM + GOAL_CLEAR_EXTRA_MM",
    ),
]


def main():
    src = open(PATH).read()
    for old, new in REPLACEMENTS:
        n = src.count(old)
        if n != 1:
            print("REFUSING: anchor occurs %d times, expected 1:\n%s"
                  % (n, old[:200]))
            return 1
        src = src.replace(old, new)
    try:
        ast.parse(src)
    except SyntaxError as e:
        print("REFUSING: does not parse: %s" % e)
        return 1
    shutil.copy(PATH, PATH + ".bak.floor-20260904")
    open(PATH, "w").write(src)
    print("patched: planning goal clears every physical cluster, hazards ignore the target")
    return 0


if __name__ == "__main__":
    sys.exit(main())
