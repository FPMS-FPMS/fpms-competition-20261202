#!/usr/bin/env python3
"""Stop 312mm from the ZONE ITSELF, not from where M2 is hardcoded.

OPERATOR 2026-09-04, run-168: "it hit the zone, and it didnt spray. make it
stop 312mm away from zone and actually spray."

WHY IT HIT THE ZONE. Every standoff in this file is measured from the
hardcoded M2 at 842,1357. The vase the LiDAR actually sees is at 882,1097 -
about 255mm nearer. So ZONE_STANDOFF_MM of 300, measured from a point 255mm
past the real vase, leaves roughly 45mm of real clearance. The rover was
never asked to stop 300mm short of the vase; it was asked to stop 45mm short
of it, and it did exactly that. The dock pass then servo-approached from
there and reported "only 0mm of BODY clearance left".

Two changes, both anchored on the vase the LiDAR can see rather than the
constant:

1. ZONE_ARRIVE_MM = 312, the operator's number, measured from the OBSERVED
   vase. Before driving a docking leg, the leg is shortened so it ends that
   far from it. observed_zone_xy() returns the pre-flight cluster within
   LANDMARK_EXCLUDE_MM of the target, or None when the LiDAR never saw one -
   in which case nothing changes and the old positional standoff stands.

2. The arrival test already hoisted above both failure branches now also
   ends the leg cleanly at that distance, so no dock pass creeps in
   afterwards. That creep is what actually made contact in run-168.

M2 and M1 stay exactly where the operator fixed them. This does not move a
zone; it stops measuring the last 300mm from a point that is 255mm past the
thing being approached.
"""
import ast
import shutil
import sys

PATH = "route_mission.py"

HELPER = '''def observed_zone_xy(target):
    """Where the LiDAR actually sees the target zone's vase, or None.

    The zones are hardcoded and the vases measure ~255mm nearer, so any
    distance that must be right AT the vase - the spray standoff above all -
    has to be taken from this rather than from the constant.
    """
    best, bd = None, None
    for xy, _r in (FLOOR_CLUSTERS or []):
        d = math.hypot(xy[0] - target[0], xy[1] - target[1])
        if d <= LANDMARK_EXCLUDE_MM and (bd is None or d < bd):
            best, bd = xy, d
    return best


'''

REPLACEMENTS = [
    (
        "def blocked_by_target_zone(pose, target):",
        HELPER + "def blocked_by_target_zone(pose, target):",
    ),
    (
        "ZONE_STANDOFF_MM = 300.0  # Operator, 2026-09-01: stop 300mm from the zone.",

        "ZONE_ARRIVE_MM = 312.0    # OPERATOR 2026-09-04: \"make it stop 312mm away\n"
        "                          # from zne\". Measured from the vase the LiDAR\n"
        "                          # SEES, not from hardcoded M2 - the two differ\n"
        "                          # by ~255mm, so ZONE_STANDOFF_MM measured from\n"
        "                          # the constant left ~45mm of real clearance and\n"
        "                          # run-168 drove into the vase.\n"
        "ZONE_STANDOFF_MM = 300.0  # Operator, 2026-09-01: stop 300mm from the zone.",
    ),
    (
        "        # How far the arena permits on this bearing, so the clearance hunt\n"
        "        # cannot extend the leg out of bounds.\n"
        "        _arena_max = clamp_to_arena(pose, brg, seg * 2.0)",

        "        # END THIS LEG ZONE_ARRIVE_MM FROM THE VASE THE LIDAR SEES.\n"
        "        # Every standoff here is measured from hardcoded M2, which sits\n"
        "        # ~255mm beyond the real vase, so a 300mm standoff was really\n"
        "        # asking for ~45mm and run-168 made contact. Only shortens, and\n"
        "        # only when the LiDAR actually saw the zone.\n"
        "        if dock:\n"
        "            _vase = observed_zone_xy(target)\n"
        "            if _vase is not None:\n"
        "                _dv = math.hypot(_vase[0] - pose[0], _vase[1] - pose[1])\n"
        "                _room = _dv - ZONE_ARRIVE_MM\n"
        "                if _room < seg:\n"
        "                    print(\"    the vase is %.0fmm away and the stop is \"\n"
        "                          \"%.0fmm from it, so this leg is %.0fmm not \"\n"
        "                          \"%.0fmm\" % (_dv, ZONE_ARRIVE_MM,\n"
        "                                       max(40.0, _room), seg))\n"
        "                    seg = max(40.0, _room)\n"
        "        # How far the arena permits on this bearing, so the clearance hunt\n"
        "        # cannot extend the leg out of bounds.\n"
        "        _arena_max = clamp_to_arena(pose, brg, seg * 2.0)",
    ),
]


def main():
    src = open(PATH).read()
    for old, new in REPLACEMENTS:
        n = src.count(old)
        if n != 1:
            print("REFUSING: anchor occurs %d times, expected 1:\n%s"
                  % (n, old[:160]))
            return 1
        src = src.replace(old, new)
    try:
        ast.parse(src)
    except SyntaxError as e:
        print("REFUSING: does not parse: %s" % e)
        return 1
    shutil.copy(PATH, PATH + ".bak.312-20260904")
    open(PATH, "w").write(src)
    print("patched: docking legs stop %s from the OBSERVED vase" % "312mm")
    return 0


if __name__ == "__main__":
    sys.exit(main())
