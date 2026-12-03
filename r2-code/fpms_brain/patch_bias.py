#!/usr/bin/env python3
"""Operator bias: +4 degrees on turn 1 and +4 degrees on turn 2.

OPERATOR 2026-09-04, after run-168: "just increase the first turn by 4
degrees, and increase the second turn by 4 degrees."

Applied in the direction the turn is already going, so it always makes the
turn BIGGER, never flips or shrinks it: turn 1 of +28.0 becomes +32.0, turn
2 of -39.7 becomes -43.7. copysign off the turn itself does that for either
hand, so a route that solves to the right gets the same treatment as one
that solves to the left.

Deliberately NOT folded into TURN_DELIVER_RATIO or TURN_TRIM. Both of those
are calibration - what the chassis does with what it is asked - and both
have already caused trouble here by silently scaling every turn (the 13%
inflation removed in fdbd29d, the 7% trim removed in 387311a). This is an
operator preference about the ROUTE, it is additive rather than
multiplicative, it prints itself whenever it fires, and it is two constants
that can be set to 0.0 to remove it entirely.

The clearance the solver validated is computed for the UNBIASED turn, so the
bias is kept small on purpose. At the 410mm leg 1 of run-168 four degrees
moves the elbow about 29mm; the route was validated at 120mm of body
clearance, so that is inside the margin. Anything much larger would need the
solver to be told about it rather than bolted on afterwards.
"""
import ast
import shutil
import sys

PATH = "route_mission.py"

REPLACEMENTS = [
    (
        "TURN_DELIVER_RATIO = 1.00",

        "TURN1_BIAS_DEG = 4.0      # OPERATOR 2026-09-04: \"increase the first turn\n"
        "                          # by 4 degrees\". Additive, applied in the\n"
        "                          # direction the turn already goes, so it only\n"
        "                          # ever makes the turn bigger. Set 0.0 to drop.\n"
        "TURN2_BIAS_DEG = 4.0      # \"...and increase the second turn by 4\n"
        "                          # degrees\". Same rule, on the leg-2 bearing.\n"
        "TURN_DELIVER_RATIO = 1.00",
    ),
    (
        "                _ask = _st / TURN_DELIVER_RATIO\n"
        "                print(\"    asking for %+.1f deg to land on %+.1f - \"\n"
        "                      \"this turn delivers about %.0f%% of what it is \"\n"
        "                      \"asked\" % (_ask, _st, TURN_DELIVER_RATIO * 100.0))",

        "                _ask = _st / TURN_DELIVER_RATIO\n"
        "                if TURN1_BIAS_DEG:\n"
        "                    # OPERATOR BIAS, in the direction of the turn so it\n"
        "                    # always widens rather than flipping or shrinking.\n"
        "                    _b1 = math.copysign(TURN1_BIAS_DEG,\n"
        "                                        _ask if _ask else 1.0)\n"
        "                    print(\"    operator bias %+.1f deg on the first \"\n"
        "                          \"turn: %+.1f -> %+.1f\"\n"
        "                          % (_b1, _ask, _ask + _b1))\n"
        "                    _ask += _b1\n"
        "                print(\"    asking for %+.1f deg to land on %+.1f - \"\n"
        "                      \"this turn delivers about %.0f%% of what it is \"\n"
        "                      \"asked\" % (_ask, _st, TURN_DELIVER_RATIO * 100.0))",
    ),
    (
        "            brg = R.bearing_deg((pose[0], pose[1]), nxt)\n"
        "            print(\"  LEG 2 = the dogleg's validated second leg to the \"",

        "            brg = R.bearing_deg((pose[0], pose[1]), nxt)\n"
        "            if TURN2_BIAS_DEG:\n"
        "                # OPERATOR BIAS on the second turn, same rule as the\n"
        "                # first: widen, never flip. The leg still drives to the\n"
        "                # validated standoff distance, aimed 4 deg further round.\n"
        "                _t2 = R.ang_diff_deg(brg, pose[2])\n"
        "                _b2 = math.copysign(TURN2_BIAS_DEG, _t2 if _t2 else 1.0)\n"
        "                print(\"  operator bias %+.1f deg on the second turn: \"\n"
        "                      \"%+.1f -> %+.1f\" % (_b2, _t2, _t2 + _b2))\n"
        "                brg = R.ang_diff_deg(brg + _b2, 0.0)\n"
        "            print(\"  LEG 2 = the dogleg's validated second leg to the \"",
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
    shutil.copy(PATH, PATH + ".bak.bias-20260904")
    open(PATH, "w").write(src)
    print("patched: +4 deg on turn 1 and +4 deg on turn 2")
    return 0


if __name__ == "__main__":
    sys.exit(main())
