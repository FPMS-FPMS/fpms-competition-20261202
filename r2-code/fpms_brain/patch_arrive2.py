#!/usr/bin/env python3
"""Arrival is arrival whatever stopped the leg.

run-168, and this one is my own change being too narrow. The route is now
solid end to end:

  Turn 1  +28.0 asked, +27.1 delivered
  Move 1  450mm asked, 439mm delivered
  holding the validated dogleg leg
  Turn 2  -39.7 asked, -37.6 delivered
  Move 2  535mm of 565mm asked, STOPPED (obstacle at 274mm)

274mm from the vase is the standoff - ZONE_STANDOFF_MM is 300. But the stop
came from the FRONT_STOP check, whose reason reads "obstacle at 274mm", and
blocked_by_target_zone was only consulted when the reason contained "SAFETY
FLOOR". So the leg took the "stopped on an obstacle; re-planning" branch,
the dock pass then tried to servo-face a vase already at zero body
clearance, aborted, and the mission ended without spraying - having arrived.

The arrival test does not care which check stopped the wheels. It asks one
question: is the thing in front the TARGET ZONE, close enough and square
enough that this is the standoff? Hoisted above both branches so it answers
that for any stop, and left with the same three guards - the cluster is
within LANDMARK_EXCLUDE_MM of the target, the rover is inside the dock
window, and it is within 45 degrees of the nose - so a stop on anything that
is NOT the target still re-plans or fails exactly as before.
"""
import ast
import shutil
import sys

PATH = "route_mission.py"

OLD = ('        if not ok and "obstacle" in reason:\n'
       '            print("  the leg stopped early on an obstacle; re-planning")\n'
       '        elif not ok:\n'
       '            # STOPPING ON THE TARGET ZONE IS ARRIVAL. The vase is a\n'
       '            # physical object, so the corridor floor stops for it just\n'
       '            # as it would for an obstacle - run-160 ended 196mm off M2\n'
       '            # and called a correct approach a failed leg, so the spray\n'
       '            # never ran. Judged against the vase the LiDAR sees, not\n'
       '            # hardcoded M2, which is ~255mm further on.\n'
       '            if dock and "SAFETY FLOOR" in reason:\n'
       '                _here = n.here() or pose\n'
       '                _arr, _d, _off = blocked_by_target_zone(_here, target)\n'
       '                if _arr:\n'
       '                    print("  the safety floor stopped this leg on %s "\n'
       '                          "ITSELF - %.0fmm from the vase, %.0f deg off "\n'
       '                          "the nose. That is the standoff, not a failed "\n'
       '                          "leg." % (label, _d, _off))\n'
       '                    return True\n'
       '            print("  leg failed: %s" % reason)\n'
       '            return False')

NEW = ('        # STOPPING ON THE TARGET ZONE IS ARRIVAL, whatever stopped it.\n'
       '        # The vase is a physical object, so every forward guard stops\n'
       '        # for it just as it would for an obstacle: run-160 ended on the\n'
       '        # SAFETY FLOOR at 196mm, run-168 on FRONT_STOP at 274mm, and\n'
       '        # both were the standoff. Checking only one of those reasons\n'
       '        # sent run-168 into a re-plan and a servo face-up against a\n'
       '        # vase already at zero clearance, and it finished without\n'
       '        # spraying having arrived. Judged against the vase the LiDAR\n'
       '        # sees, not hardcoded M2, which is ~255mm further on.\n'
       '        if not ok and dock:\n'
       '            _here = n.here() or pose\n'
       '            _arr, _d, _off = blocked_by_target_zone(_here, target)\n'
       '            if _arr:\n'
       '                print("  this leg stopped on %s ITSELF - %.0fmm from "\n'
       '                      "the vase, %.0f deg off the nose (%s). That is "\n'
       '                      "the standoff, not a failed leg."\n'
       '                      % (label, _d, _off, reason))\n'
       '                return True\n'
       '        if not ok and "obstacle" in reason:\n'
       '            print("  the leg stopped early on an obstacle; re-planning")\n'
       '        elif not ok:\n'
       '            print("  leg failed: %s" % reason)\n'
       '            return False')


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
    shutil.copy(PATH, PATH + ".bak.arrive2-20260904")
    open(PATH, "w").write(src)
    print("patched: arrival on the target zone counts whatever stopped the leg")
    return 0


if __name__ == "__main__":
    sys.exit(main())
