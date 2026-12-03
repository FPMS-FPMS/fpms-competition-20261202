#!/usr/bin/env python3
"""Reverse in arena millimetres, and stop underturning on the way home.

OPERATOR 2026-09-04, run-185 (home to 19mm): "on the way home it underturned
a lot, and it overshot by 150mm on the first movement backwards."

1. back_out() NEVER GOT THE ODOMETRY SCALE. 777bb57 taught drive() to
   convert an arena-millimetre request into wheel millimetres through the
   measured ratio, which is why the forward legs now land within a few mm of
   what they ask. back_out() is a separate method and was left counting raw
   wheel ticks, so the whole return is still commanded in the wrong unit
   while the outbound is not - exactly the asymmetry the operator asked to
   remove on 2026-09-01 ("odometry should match going to zone, and coming
   back home"). Same conversion, same learned scale.

2. THE TURN LOOP UNDERTURNS BY CONSTRUCTION. TURN_APPROACH is 0.6 and the
   docstring says so plainly - "the sequence converges from below, so it
   CANNOT overshoot by construction" - and the loop stops as soon as it is
   within TURN_TOL_DEG. Converging from below and stopping inside a 2.5 deg
   band means every turn lands up to 2.5 deg SHORT, systematically, in one
   direction. run-185's turns: +48.0 of +50.0, -50.3 of -52.7, +33.3 of
   +34.0 - short every time.

   Outbound turns hide it behind the operator's +4 deg bias. The return has
   no bias, so it shows there and only there, which is exactly where he sees
   it. turn_to already accepts a `tol` argument and nothing was passing one;
   the retrace square-up now asks for TURN_TOL_HOME_DEG.

   Tightening the tolerance rather than adding a return bias on purpose:
   a bias would be a second fudge factor pointing the other way, and this
   file has already been bitten twice by exactly that (the 13% ask inflation
   in fdbd29d, the 7% trim in 387311a). The loop is closed on LiDAR and has
   the budget to converge closer - it was simply being told not to bother.
"""
import ast
import shutil
import sys

PATH = "route_mission.py"

REPLACEMENTS = [
    (
        "TURN_TOL_DEG = 2.5",

        "TURN_TOL_DEG = 2.5\n"
        "TURN_TOL_HOME_DEG = 1.0   # tighter tolerance for the turns on the way\n"
        "                          # HOME. TURN_APPROACH converges from below, so\n"
        "                          # stopping inside the band underturns by up to\n"
        "                          # the band - systematically, one direction.\n"
        "                          # The outbound hides that behind the operator's\n"
        "                          # +4 deg bias; the return has no bias and shows\n"
        "                          # it. Tightening rather than adding a second\n"
        "                          # fudge factor pointing the other way.",
    ),
    (
        "        cut = max(40.0, mm - self._back_lead)\n"
        "        print(\"  back out %.0fmm (cut at %.0f, watching the rear)\" % (mm, cut))",

        "        # SAME UNIT AS THE FORWARD LEGS. 777bb57 taught drive() to convert\n"
        "        # an arena-mm request into wheel mm through the measured scale;\n"
        "        # back_out() is a separate method and was left counting raw ticks,\n"
        "        # so the return was still commanded in the wrong unit while the\n"
        "        # outbound was not. Operator, 2026-09-01: \"odometry should match\n"
        "        # going to zone, and coming back home.\"\n"
        "        if self._odo_scale > 0.0 and abs(self._odo_scale - 1.0) > 0.01:\n"
        "            _want = mm\n"
        "            mm = mm / self._odo_scale\n"
        "            print(\"    odometry scale %.3f: asking the wheels for %.0fmm \"\n"
        "                  \"to reverse %.0fmm\" % (self._odo_scale, mm, _want))\n"
        "        cut = max(40.0, mm - self._back_lead)\n"
        "        print(\"  back out %.0fmm (cut at %.0f, watching the rear)\" % (mm, cut))",
    ),
    (
        "            okt, _ = n.turn_to(bearing, \"square up to retrace leg %d\" % i)",

        "            okt, _ = n.turn_to(bearing,\n"
        "                               \"square up to retrace leg %d\" % i,\n"
        "                               tol=TURN_TOL_HOME_DEG)",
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
    shutil.copy(PATH, PATH + ".bak.home2-20260904")
    open(PATH, "w").write(src)
    print("patched: reverse uses the odometry scale; the turn home converges tighter")
    return 0


if __name__ == "__main__":
    sys.exit(main())
