#!/usr/bin/env python3
"""Stop classifying the target vase as an obstacle to be avoided.

OPERATOR 2026-09-04, run-154: "the first movement forward STILL overshot by
450mm."

THE ROVER HAS BEEN ROUTING AROUND M2 ITSELF. find_obstacles discards a
cluster only if it is within LANDMARK_EXCLUDE_MM (250mm) of a FIXED zone.
The vase the LiDAR actually sees sits at arena (882, 1097); M2 is hardcoded
at (842, 1357). That is 263mm apart - THIRTEEN MILLIMETRES outside the
exclusion - so the vase is classified as an obstacle and handed to
path_hazards, which then scores the rover's own destination as something to
keep away from.

path_hazards deliberately excludes the TARGET zone, precisely so an approach
is not scored as impossible. That exclusion never fired, because the thing
in the way was not recognised as the zone.

The consequences chain the whole way through today:
  - leg 1 keeps growing (940mm in run-154) because the elbow has to swing
    wide enough that leg 2 misses the vase - the vase it is driving to
  - run-154 re-solved to worst clearance -39mm: body INTO the obstacle,
    because reaching M2's standoff while avoiding M2 is not satisfiable
  - A* aborted with status 6 on runs 147 and 150: the planning goal is the
    standoff, and the standoff sits inside the inflation of the "obstacle"
  - "the first movement forward overshot" - it is not overshoot, it is a
    detour around the destination

The M1 vase is the same story at (377, 1110), 250mm from hardcoded M1 -
right on the boundary, so it flips between obstacle and zone scan to scan.

250 -> 320. Both vases are then recognised as their zones. The real
obstacle is at (962, 508), 858mm from M2 and 951mm from M1, so nothing that
should be avoided is swallowed by the wider radius.

NOT a fix for the underlying disagreement: both vases measure ~255mm NEARER
than their hardcoded positions, along +Y, by the same amount. A uniform
offset like that is one fact, not two coincidences - either the zones are
hardcoded 255mm too far or the arena is set up 255mm short. That is the
operator's constant and his arena, so this only stops the misclassification
and leaves M2 and M1 exactly where he fixed them.
"""
import ast
import shutil
import sys

PATH = "route_mission.py"

OLD = ("LANDMARK_EXCLUDE_MM = 250.0  # a cluster this close to a FIXED zone is that\n"
       "                             # zone, not an obstacle")

NEW = ("LANDMARK_EXCLUDE_MM = 320.0  # a cluster this close to a FIXED zone is that\n"
       "                             # zone, not an obstacle.\n"
       "                             # WAS 250, raised 2026-09-04. The M2 vase\n"
       "                             # measures 263mm from hardcoded M2 and the M1\n"
       "                             # vase 250mm from M1 - both on or outside the\n"
       "                             # old radius, so the rover classified its own\n"
       "                             # target as an obstacle and planned routes\n"
       "                             # AROUND it. That is why leg 1 kept growing\n"
       "                             # (940mm in run-154), why that route re-solved\n"
       "                             # to -39mm of clearance, and why A* aborted on\n"
       "                             # runs 147 and 150 with the goal inside the\n"
       "                             # vase's inflation. The real obstacle is 858mm\n"
       "                             # from M2 and 951mm from M1, so nothing that\n"
       "                             # must be avoided is swallowed by 320.")


def main():
    src = open(PATH).read()
    if src.count(OLD) != 1:
        print("REFUSING: anchor occurs %d times, expected 1" % src.count(OLD))
        return 1
    src = src.replace(OLD, NEW)
    try:
        ast.parse(src)
    except SyntaxError as e:
        print("REFUSING: does not parse: %s" % e)
        return 1
    shutil.copy(PATH, PATH + ".bak.landmark-20260904")
    open(PATH, "w").write(src)
    print("patched: the target vase is no longer scored as an obstacle")
    return 0


if __name__ == "__main__":
    sys.exit(main())
