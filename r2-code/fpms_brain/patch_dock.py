#!/usr/bin/env python3
"""Let the rover DOCK after its last driving leg. And keep the 29 deg turn.

OPERATOR 2026-09-04, run-145: "the First turn was great."

1. THE DOCK COULD NEVER RUN. This is my MAX_LEGS = 2 regression from
   2026-09-03. The approach-and-dock block lives at the TOP of a leg
   iteration, inside the "line to the target is clear" branch. With
   MAX_LEGS = 2, leg 2 spends the last iteration DRIVING, the for loop
   ends, and control falls straight through to "gave up after 2 legs".

   run-145 did everything right and then threw it away: leg 2 arrived at
   its standoff, leaving the rover at arena (612, 1195) - 282mm from M2,
   comfortably inside ZONE_STANDOFF_MM + MIN_LEG_MM (450mm), which is the
   exact condition the dock block tests for. It had reached the zone and
   quit without spraying because it had run out of loop, not out of road.

   The loop now runs one extra iteration that may ONLY approach and dock:
   if it reaches the not-clear branch with the driving legs used up it
   stops rather than starting a third detour. "Two legs" stays two legs -
   the dock was never one of them, and the operator has always described
   it separately ("turn, drive, turn, dock").

2. THE RANKING STAYS ON TURN MAGNITUDE - reverting my own change from
   earlier today. I had switched solve_dogleg_shortest to rank by total
   path length to kill run-145's 910mm first leg. Checked against the
   geometry, that leg is not waste: with the obstacle at (997, 537) and
   r=80mm, a +29 deg opening clears it by 124mm, but the ELBOW has to get
   far enough left that LEG 2 also clears - at a 256mm leg 1, leg 2 passes
   the obstacle with 62mm of body clearance, under the 85mm floor. 910mm
   is close to what +29 deg actually requires. Turn and leg trade off
   directly, so the short first turn the operator liked is what buys the
   long leg; ranking by length would have taken the turn back up.

   Total path length becomes the TIEBREAK, so among routes sharing the
   smallest turn the shortest one now wins - which is the part of the
   length argument that costs nothing.
"""
import ast
import shutil
import sys

PATH = "route_mission.py"

REPLACEMENTS = [
    # ---- 1. revert the ranking, keep length as a tiebreak ----------------
    (
        "            # SHORTEST ROUTE, turn magnitude only as a tiebreak.\n"
        "            # Ranking by turn alone MAXIMISES the leg - the same\n"
        "            # clearance is bought either by turning hard and briefly\n"
        "            # or gently and for a long way. run-145 chose +29.0 deg\n"
        "            # with a 910mm leg, drove 796mm FORWARD past the zone,\n"
        "            # and ran out of legs at (612, 1195). A route that\n"
        "            # overshoots the target is a longer route, so ranking by\n"
        "            # total length rules it out by construction.\n"
        "            c = min(ok, key=lambda c: (c[6], abs(c[2])))",

        "            # SMALLEST TURN-1, then shortest route as the tiebreak.\n"
        "            # Operator 2026-09-04: \"the First turn was great\" - the\n"
        "            # +29 deg opening stays. Length cannot be the primary key:\n"
        "            # turn and leg trade off directly, and at +29 deg the\n"
        "            # elbow genuinely has to travel ~910mm before LEG 2 clears\n"
        "            # the obstacle (at a 256mm leg 1 it passes with 62mm of\n"
        "            # body clearance, under the 85mm floor). Ranking by length\n"
        "            # would buy a shorter leg by taking the turn back up.\n"
        "            c = min(ok, key=lambda c: (abs(c[2]), c[6]))",
    ),
    # ---- 2. one extra iteration, dock-only -------------------------------
    (
        "    for leg in range(1, MAX_LEGS + 1):",

        "    # MAX_LEGS + 1: the last pass may ONLY approach and dock, never\n"
        "    # start a new detour. The dock block sits at the TOP of an\n"
        "    # iteration, so with MAX_LEGS driving legs there was no iteration\n"
        "    # left to run it - run-145 arrived 282mm from M2, well inside the\n"
        "    # 450mm dock window, and quit without spraying. See the guard in\n"
        "    # the not-clear branch below, which is what keeps this at two\n"
        "    # DRIVING legs.\n"
        "    for leg in range(1, MAX_LEGS + 2):",
    ),
    (
        '        print("  not clear: %s" % "; ".join(why))\n'
        "        n.clear_costmaps()",

        "        # THE DRIVING LEGS ARE SPENT. Reaching here on the extra pass\n"
        "        # means the line to the target is still not clear and a new\n"
        "        # detour would be a third driving leg, which the operator\n"
        "        # ruled out. Stop instead of planning one.\n"
        "        if leg > MAX_LEGS:\n"
        '            print("  the %d driving legs are used up and the line to "\n'
        '                  "%s is still not clear - not starting another detour"\n'
        "                  % (MAX_LEGS, label))\n"
        "            break\n"
        '        print("  not clear: %s" % "; ".join(why))\n'
        "        n.clear_costmaps()",
    ),
    # ---- keep the "gave up" message honest -------------------------------
    (
        '    print("  gave up after %d legs" % MAX_LEGS)',

        '    print("  gave up after %d driving legs" % MAX_LEGS)',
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
    shutil.copy(PATH, PATH + ".bak.dock-20260904")
    open(PATH, "w").write(src)
    print("patched: the dock can finally run; +29 deg opening turn preserved")
    return 0


if __name__ == "__main__":
    sys.exit(main())
