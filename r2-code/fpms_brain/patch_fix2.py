#!/usr/bin/env python3
"""Don't scale a reverse by a forward measurement. And stop every turn short.

OPERATOR 2026-09-04, run-186: "the first movement backwards overshot by
300mm, and the 2nd turn undershot by 5 degrees."

1. THE REVERSE SCALE WAS MINE AND IT WAS UNSOUND. d053e5e fed self._odo_scale
   into back_out(). That scale is learned ONLY from drive()'s x-check, which
   compares wheel travel against LiDAR travel on a FORWARD leg. There is no
   equivalent check on a reverse, so the correction was measured on one
   motion and applied to a different one, unvalidated.

   run-186's retrace leg 1: asked to reverse 700mm, commanded 727mm of
   wheel, delivered 627mm of wheel. The operator measured it long by ~300mm,
   which puts the real travel near 1000mm and the true reverse ratio near
   1.6 - nowhere near the 0.963 learned going forward, and outside
   ODO_SCALE_MIN/MAX entirely.

   The ratio is not even stable forward: run-186 measured 0.925 on Move 1 and
   1.236 on the return leg, a 30% swing inside one run. That is fine as a
   slow correction on a motion that MEASURES itself every leg and self-
   corrects; it is not fine open-loop on a motion that never does.

   back_out() goes back to raw wheel counts. drive() keeps the scale, where
   it is measured, and where it demonstrably worked - run-185 came home to
   19mm on it.

2. EVERY TURN STOPS UP TO TURN_TOL_DEG SHORT. TURN_APPROACH converges from
   below by design ("CANNOT overshoot by construction"), and the loop exits
   as soon as it is inside the band - so the band IS the systematic error,
   in one direction, on every turn. run-186 Turn 2: asked -48.5, delivered
   -46.6, 1.8 short. Turn 1: asked +33.0, delivered +30.5, 2.5 short.

   2.5 -> 1.5. The retrace square-up already proved this works: given
   TURN_TOL_HOME_DEG of 1.0 in d053e5e it delivered +47.2 on +46.7, half a
   degree OVER instead of two under. Not taken all the way to 1.0 for the
   outbound, because those turns happen alongside an obstacle where bursts
   are already shortened by proximity and the budget is tighter.
"""
import ast
import shutil
import sys

PATH = "route_mission.py"

REPLACEMENTS = [
    (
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
        "        cut = max(40.0, mm - self._back_lead)",

        "        # NO ODOMETRY SCALE HERE. It was applied in d053e5e and taken out\n"
        "        # again: self._odo_scale is learned ONLY from drive()'s x-check,\n"
        "        # which compares wheels against LiDAR on a FORWARD leg. A reverse\n"
        "        # has no such check, so that was a correction measured on one\n"
        "        # motion and applied open-loop to another. run-186 asked for\n"
        "        # 700mm back, commanded 727mm of wheel, and the operator measured\n"
        "        # it ~300mm long - a real reverse ratio near 1.6 against the 0.963\n"
        "        # learned going forward. The forward ratio is not stable either\n"
        "        # (0.925 and 1.236 in the same run), which a self-measuring leg\n"
        "        # absorbs and a blind one does not.\n"
        "        cut = max(40.0, mm - self._back_lead)",
    ),
    (
        "TURN_TOL_DEG = 2.5\n"
        "TURN_TOL_HOME_DEG = 1.0   # tighter tolerance for the turns on the way",

        "TURN_TOL_DEG = 1.5        # WAS 2.5. TURN_APPROACH converges from BELOW by\n"
        "                          # design, and the loop exits as soon as it is\n"
        "                          # inside this band - so the band is the\n"
        "                          # systematic error, one direction, every turn.\n"
        "                          # run-186: Turn 2 asked -48.5 got -46.6, Turn 1\n"
        "                          # asked +33.0 got +30.5. The retrace square-up\n"
        "                          # proved the cure at 1.0 - +47.2 on +46.7, half\n"
        "                          # a degree OVER. Not taken to 1.0 here because\n"
        "                          # the outbound turns happen beside an obstacle,\n"
        "                          # where proximity already shortens the bursts.\n"
        "TURN_TOL_HOME_DEG = 1.0   # tighter tolerance for the turns on the way",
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
    shutil.copy(PATH, PATH + ".bak.fix2-20260904")
    open(PATH, "w").write(src)
    print("patched: reverse is unscaled again; turns converge to 1.5 deg")
    return 0


if __name__ == "__main__":
    sys.exit(main())
