#!/usr/bin/env python3
"""Stopping on the target vase is ARRIVAL, not a failed leg. So: spray.

OPERATOR 2026-09-04, run-160: "PERFECT MISSION ... Only 1 thing. just didnt
spray. now make it do the EXACT same thing, but spray."

run-160 drove the route correctly and then threw it away on the last line:

  Move 2: drive 700mm
    STOPPED after 436mm of 700mm asked (SAFETY FLOOR: object 196mm ahead)
  leg failed: SAFETY FLOOR: object 196mm ahead (min 200)
  OUTBOUND FAILED

The object 196mm ahead was M2. The vase is a physical thing, so drive()'s
corridor floor stops for it exactly as it would for an obstacle - and
stopping short of the zone you were driving to is the STANDOFF, reached by
the one witness that can actually see the vase. go_to called it a failed
leg, returned False, and "ARRIVED / SPRAY" at the end of main was never
reached.

This is the same confusion as 7700f5a and 0dad745, at the third and last
layer. Hazard scoring must not avoid the target; the planning goal must
still clear it because Nav2's costmap sees it; and now drive()'s safety
floor must still stop for it - but the LEG must not be called a failure
when it does.

Arrival is judged against the vase the LiDAR actually sees, not hardcoded
M2: the rover finished 272mm from the observed vase at 882,1097 but 477mm
from hardcoded M2 at 842,1357, which is outside the 450mm dock window. The
~255mm offset between the two would otherwise reject a correct arrival.
Guarded on all three of: the cluster is within LANDMARK_EXCLUDE_MM of the
target zone, the rover is inside the dock window of it, and it is within 45
degrees of the nose - so a safety-floor stop on anything that is NOT the
target still fails the leg exactly as before.

NOTHING ABOUT THE MOTION CHANGES. The rover sprays where run-160 stopped;
it does not creep closer first. "EXACT same thing, but spray."
"""
import ast
import shutil
import sys

PATH = "route_mission.py"

HELPER = '''def blocked_by_target_zone(pose, target):
    """Did the safety floor stop us on the TARGET ZONE itself?

    Returns (arrived, mm_to_vase, deg_off_nose). Judged against the vase the
    LiDAR actually sees (FLOOR_CLUSTERS), because the observed vase and the
    hardcoded zone differ by ~255mm here and the hardcoded one is outside
    the dock window from a correct stopping point.
    """
    if pose is None:
        return False, None, None
    for xy, _r in (FLOOR_CLUSTERS or []):
        if math.hypot(xy[0] - target[0],
                      xy[1] - target[1]) > LANDMARK_EXCLUDE_MM:
            continue                      # not the target zone's vase
        d = math.hypot(xy[0] - pose[0], xy[1] - pose[1])
        off = abs(R.ang_diff_deg(
            R.bearing_deg((pose[0], pose[1]), xy), pose[2]))
        if d <= ZONE_STANDOFF_MM + MIN_LEG_MM and off <= 45.0:
            return True, d, off
    return False, None, None


'''

REPLACEMENTS = [
    (
        "def path_hazards(target):",
        HELPER + "def path_hazards(target):",
    ),
    (
        "        if not ok and \"obstacle\" in reason:\n"
        "            print(\"  the leg stopped early on an obstacle; re-planning\")\n"
        "        elif not ok:\n"
        "            print(\"  leg failed: %s\" % reason)\n"
        "            return False",

        "        if not ok and \"obstacle\" in reason:\n"
        "            print(\"  the leg stopped early on an obstacle; re-planning\")\n"
        "        elif not ok:\n"
        "            # STOPPING ON THE TARGET ZONE IS ARRIVAL. The vase is a\n"
        "            # physical object, so the corridor floor stops for it just\n"
        "            # as it would for an obstacle - run-160 ended 196mm off M2\n"
        "            # and called a correct approach a failed leg, so the spray\n"
        "            # never ran. Judged against the vase the LiDAR sees, not\n"
        "            # hardcoded M2, which is ~255mm further on.\n"
        "            if dock and \"SAFETY FLOOR\" in reason:\n"
        "                _here = n.here() or pose\n"
        "                _arr, _d, _off = blocked_by_target_zone(_here, target)\n"
        "                if _arr:\n"
        "                    print(\"  the safety floor stopped this leg on %s \"\n"
        "                          \"ITSELF - %.0fmm from the vase, %.0f deg off \"\n"
        "                          \"the nose. That is the standoff, not a failed \"\n"
        "                          \"leg.\" % (label, _d, _off))\n"
        "                    return True\n"
        "            print(\"  leg failed: %s\" % reason)\n"
        "            return False",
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
    shutil.copy(PATH, PATH + ".bak.spray-20260904")
    open(PATH, "w").write(src)
    print("patched: a safety-floor stop on the target zone is arrival -> spray")
    return 0


if __name__ == "__main__":
    sys.exit(main())
