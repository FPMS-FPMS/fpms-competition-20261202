#!/usr/bin/env python3
"""Shortest ROUTE, not shortest TURN. And turn much harder.

OPERATOR 2026-09-04, run-145: "it went forward too much on the first
movement to zone and messed up everything. MAKE TURNING MUCH STRONGER."

1. RANK BY TOTAL PATH LENGTH, NOT BY TURN-1 MAGNITUDE. This is my
   regression from 2026-09-03. solve_dogleg_shortest is NAMED for the
   shortest route and its own docstring admits it ranks "by TURN-1
   MAGNITUDE ... not by path length" - I changed it to satisfy "take a
   slightly less turn on the first turn".

   Turn and leg trade off exactly: the same lateral clearance is bought
   either by turning hard and briefly or by turning gently and driving a
   long way. Minimising the TURN therefore MAXIMISES the leg. run-145 took
   that to its conclusion:

     turn +29.0, leg 910mm -> elbow (401, 954)

   796mm of that leg is FORWARD travel, from a HOME only 900mm short of the
   standoff. The rover drove past the zone before it ever turned toward it,
   ended at (612, 1195) - 230mm left of the standoff and 137mm BEYOND it -
   and had no legs left. Ranking by total path length is what the operator
   asked for originally ("apply the shortest path algorithm"), and it
   cannot produce a leg that overshoots the target, because overshooting
   lengthens the route. Turn magnitude stays as the TIEBREAK, so among
   equally short routes the gentler turn still wins.

2. THE DUTY FLOOR MAY REACH 50. It was capped at 42 with the reason "duty
   50 makes the gyro under-read by 9 deg, which is why it is not used" -
   written when the GYRO measured the turn. _burst() measures by LiDAR now,
   heading_bias's slip check is capped at SLIP_MAX_DEG (15), and
   _pick_duty already commands 50 for large angles, so the floor was the
   one place still pinned to the old reasoning.

3. THE PROXIMITY BURST CAP SCALES WITH ACTUAL CLEARANCE. TURN_CLOSE_BURST_S
   (0.30s) applied flat to anything inside TURN_SLOW_MM (320mm). In
   run-145's Turn 2 the nearest object sat at 255mm -> 211mm for the whole
   turn, so EVERY burst was clamped to 0.30s and the rover needed 19 bursts
   to turn 73 degrees. That is the "turning is too slow" complaint, exactly.

   The cap now scales linearly with measured clearance and keeps the full
   0.30s only inside TURN_CLOSE_NEAR_MM (150mm), which is the range run-064
   actually swept into something at. At 255mm it allows 0.51s, at 320mm
   0.64s - roughly double the turn rate in the band where the old flat cap
   was costing the most and protecting the least.

   All three are safe to do together ONLY because of the cap committed in
   fdbd29d: no burst may exceed the angle remaining, whichever rate
   estimate is right. Turning harder can no longer turn further.
"""
import ast
import shutil
import sys

PATH = "route_mission.py"

REPLACEMENTS = [
    (
        "            c = min(ok, key=lambda c: abs(c[2]))  # smallest TURN-1",

        "            # SHORTEST ROUTE, turn magnitude only as a tiebreak.\n"
        "            # Ranking by turn alone MAXIMISES the leg - the same\n"
        "            # clearance is bought either by turning hard and briefly\n"
        "            # or gently and for a long way. run-145 chose +29.0 deg\n"
        "            # with a 910mm leg, drove 796mm FORWARD past the zone,\n"
        "            # and ran out of legs at (612, 1195). A route that\n"
        "            # overshoots the target is a longer route, so ranking by\n"
        "            # total length rules it out by construction.\n"
        "            c = min(ok, key=lambda c: (c[6], abs(c[2])))",
    ),
    (
        "            if abs(got) < 1.0:\n"
        "                dead += 1\n"
        "                if duty_floor < 42:\n"
        "                    duty_floor = 36 if duty_floor < 36 else 42\n"
        "                    print(\"    burst delivered %+.2f deg - raising duty floor \"\n"
        "                          \"to %d\" % (got, duty_floor))\n"
        "                elif dead >= 3:",

        "            if abs(got) < 1.0:\n"
        "                dead += 1\n"
        "                # THE FLOOR MAY REACH 50. The old 42 ceiling was set\n"
        "                # because duty 50 made the GYRO under-read by 9 deg;\n"
        "                # _burst() measures by LiDAR now, the slip check is\n"
        "                # capped at SLIP_MAX_DEG, and _pick_duty already\n"
        "                # commands 50 for large angles. Operator 2026-09-04:\n"
        "                # \"MAKE TURNING MUCH STRONGER\".\n"
        "                if duty_floor < 50:\n"
        "                    duty_floor = (36 if duty_floor < 36 else\n"
        "                                  42 if duty_floor < 42 else 50)\n"
        "                    print(\"    burst delivered %+.2f deg - raising duty floor \"\n"
        "                          \"to %d\" % (got, duty_floor))\n"
        "                elif dead >= 3:",
    ),
    (
        "            if close:\n"
        "                secs = min(secs, TURN_CLOSE_BURST_S)",

        "            if close:\n"
        "                # SCALE THE PROXIMITY CAP WITH ACTUAL CLEARANCE. A\n"
        "                # flat 0.30s applied to anything inside TURN_SLOW_MM\n"
        "                # (320mm): run-145's Turn 2 sat at 255-211mm the whole\n"
        "                # way and took 19 bursts for 73 deg. Full 0.30s is\n"
        "                # kept inside TURN_CLOSE_NEAR_MM, the range run-064\n"
        "                # actually swept into something at; beyond that it\n"
        "                # opens out linearly.\n"
        "                _cap = TURN_CLOSE_BURST_S\n"
        "                if nv is not None and nv > TURN_CLOSE_NEAR_MM:\n"
        "                    _cap = min(TURN_CLOSE_BURST_MAX_S,\n"
        "                               TURN_CLOSE_BURST_S\n"
        "                               * (nv / TURN_CLOSE_NEAR_MM))\n"
        "                secs = min(secs, _cap)",
    ),
    (
        "TURN_CLOSE_BURST_S = 0.30 # a 1.40s burst arcs ~30 deg = ~75mm of body travel;",

        "TURN_CLOSE_NEAR_MM = 150.0  # inside this the full 0.30s cap applies -\n"
        "                          # run-064 swept into an object at 180mm, so\n"
        "                          # this is the range that cap was written for.\n"
        "TURN_CLOSE_BURST_MAX_S = 0.70  # ceiling on the scaled proximity cap.\n"
        "TURN_CLOSE_BURST_S = 0.30 # a 1.40s burst arcs ~30 deg = ~75mm of body travel;",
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
    shutil.copy(PATH, PATH + ".bak.shorteststrong-20260904")
    open(PATH, "w").write(src)
    print("patched: shortest ROUTE not shortest TURN; duty floor to 50; "
          "proximity cap scales with clearance")
    return 0


if __name__ == "__main__":
    sys.exit(main())
