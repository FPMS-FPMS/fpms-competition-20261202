#!/usr/bin/env python3
"""A leg that SUCCEEDS at the standoff has arrived too.

With the 312mm clamp in place, Move 2 now ends normally - ok=True,
"arrived" - at ZONE_ARRIVE_MM from the vase, instead of being stopped by a
guard. Every arrival test so far only ran on a FAILED leg, so a successful
one would fall through to the next iteration, which is the dock pass; the
distance to HARDCODED M2 from there is about 312 + 255 = 567mm, outside the
450mm dock window, so it would take neither the approach branch nor a new
detour and would end on "the 2 driving legs are used up".

That is the mission stopping in exactly the right place, reporting failure
and not spraying. The success path needs the same conclusion the failure
path already reaches.

Tighter than the failure test on purpose: this one insists the rover is
genuinely at the standoff (ZONE_ARRIVE_MM + ZONE_ARRIVE_TOL_MM), because a
leg that merely finished somewhere within the 450mm dock window has not
necessarily arrived - it may just have been a short leg.
"""
import ast
import shutil
import sys

PATH = "route_mission.py"

REPLACEMENTS = [
    (
        "ZONE_ARRIVE_MM = 312.0    # OPERATOR 2026-09-04:",

        "ZONE_ARRIVE_TOL_MM = 80.0 # how far past ZONE_ARRIVE_MM a COMPLETED leg\n"
        "                          # may finish and still count as arrival. The\n"
        "                          # failure path is looser (the dock window),\n"
        "                          # because a guard stopping the wheels at the\n"
        "                          # vase is itself the evidence; a leg that\n"
        "                          # simply ended is not.\n"
        "ZONE_ARRIVE_MM = 312.0    # OPERATOR 2026-09-04:",
    ),
    (
        "        # STOPPING ON THE TARGET ZONE IS ARRIVAL, whatever stopped it.",

        "        # A LEG THAT FINISHED AT THE STANDOFF HAS ARRIVED. With the\n"
        "        # 312mm clamp above, Move 2 now ends normally rather than on a\n"
        "        # guard, and every arrival test below only runs on a FAILED\n"
        "        # leg - so a correct approach would fall through to the dock\n"
        "        # pass, sit 567mm from hardcoded M2 (312 + the 255mm offset),\n"
        "        # miss the 450mm window, and end on \"driving legs are used\n"
        "        # up\" having stopped in exactly the right place.\n"
        "        if ok and dock:\n"
        "            _vase = observed_zone_xy(target)\n"
        "            if _vase is not None:\n"
        "                _fin = n.here() or pose\n"
        "                _dv = math.hypot(_vase[0] - _fin[0],\n"
        "                                 _vase[1] - _fin[1])\n"
        "                if _dv <= ZONE_ARRIVE_MM + ZONE_ARRIVE_TOL_MM:\n"
        "                    print(\"  ARRIVED at %s: %.0fmm from the vase \"\n"
        "                          \"(asked to stop at %.0f)\"\n"
        "                          % (label, _dv, ZONE_ARRIVE_MM))\n"
        "                    return True\n"
        "        # STOPPING ON THE TARGET ZONE IS ARRIVAL, whatever stopped it.",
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
    shutil.copy(PATH, PATH + ".bak.arriveok-20260904")
    open(PATH, "w").write(src)
    print("patched: a completed leg at the standoff counts as arrival")
    return 0


if __name__ == "__main__":
    sys.exit(main())
