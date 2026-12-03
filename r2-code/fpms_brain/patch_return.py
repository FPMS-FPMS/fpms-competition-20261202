#!/usr/bin/env python3
"""The outbound turn bias is not a return bias, and a retrace may not
reverse further than it drove.

OPERATOR 2026-09-04, run-177: "it was great, it just overturned by a couple
degrees the first turn home."

1. THE +4 BIAS WAS BEING APPLIED GOING HOME. TURN1_BIAS_DEG and
   TURN2_BIAS_DEG were asked for to widen the turns INTO the zone, but they
   live in go_to's dogleg branch, and go_to is what drives the return as
   well. run-177's return:

     operator bias +4.0 deg on the first turn: +5.0 -> +9.0

   A 5 degree turn commanded as 9. That is the couple of degrees, and it is
   4 exactly. Both biases are now conditioned on `dock`, which is True for a
   zone and False for HOME, so the outbound keeps what the operator asked
   for and the return turns honestly.

2. A RETRACE LEG MAY NOT EXCEED WHAT IT DROVE. POST_SPRAY_MIN_MM raises the
   first retrace leg to 700mm whatever the outbound leg was. That was safe
   when Move 2 ran ~540mm. With the standoff at 462mm, run-177's Move 2 was
   268mm - so the retrace reversed 700mm along a path the rover had covered
   for 268mm, 432mm of it into ground it has never seen, backwards, with
   only a rear floor for a guard. It stopped at 21% on something 181mm
   behind, the second leg then moved 0mm at 123mm behind, and the rover
   finished wedged: 60mm ahead, 123mm behind, unable to turn or reverse,
   471mm from HOME.

   The floor may now only raise a leg as far as RETRACE_EXTRA already allows
   for that leg. Reversing 30% past what was driven is the operator's own
   margin from 2026-09-01; reversing 161% past it is a guess about ground
   the rover has no information on.
"""
import ast
import shutil
import sys

PATH = "route_mission.py"

REPLACEMENTS = [
    (
        "                if TURN1_BIAS_DEG:",
        "                if TURN1_BIAS_DEG and dock:",
    ),
    (
        "            if TURN2_BIAS_DEG:",
        "            if TURN2_BIAS_DEG and dock:",
    ),
    (
        "        dist *= RETRACE_EXTRA\n"
        "        if i == 1 and dist < POST_SPRAY_MIN_MM:\n"
        '            print("     first leg raised %.0f -> %.0fmm (90cm after the spray)"\n'
        "                  % (dist, POST_SPRAY_MIN_MM))\n"
        "            dist = POST_SPRAY_MIN_MM",

        "        _drove = dist\n"
        "        dist *= RETRACE_EXTRA\n"
        "        if i == 1 and dist < POST_SPRAY_MIN_MM:\n"
        "            # NEVER FURTHER THAN IT DROVE. The floor used to raise this\n"
        "            # leg to 700mm whatever the outbound was - safe when Move 2\n"
        "            # ran ~540mm, wrong at the 462mm standoff where run-177's\n"
        "            # Move 2 was 268mm. That reversed 432mm into ground the rover\n"
        "            # has never seen, backwards, with only a rear floor to guard\n"
        "            # it, and left it wedged 60mm ahead and 123mm behind, 471mm\n"
        "            # from HOME. RETRACE_EXTRA's 30% past what was driven is the\n"
        "            # operator's margin; 161% past it is a guess.\n"
        "            _want = min(POST_SPRAY_MIN_MM, _drove * RETRACE_EXTRA)\n"
        "            if _want > dist:\n"
        '                print("     first leg raised %.0f -> %.0fmm (90cm after "\n'
        '                      "the spray)" % (dist, _want))\n'
        "                dist = _want\n"
        "            if POST_SPRAY_MIN_MM > _drove * RETRACE_EXTRA:\n"
        '                print("     (capped at %.0fmm: the outbound leg was only "\n'
        '                      "%.0fmm and reversing past it is unseen ground)"\n'
        "                      % (_drove * RETRACE_EXTRA, _drove))",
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
    shutil.copy(PATH, PATH + ".bak.return-20260904")
    open(PATH, "w").write(src)
    print("patched: bias is outbound-only; retrace cannot exceed what it drove")
    return 0


if __name__ == "__main__":
    sys.exit(main())
