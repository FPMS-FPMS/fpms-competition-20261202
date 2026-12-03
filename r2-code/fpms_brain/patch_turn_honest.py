#!/usr/bin/env python3
"""Make the first turn smaller and make NO burst able to overshoot.

OPERATOR 2026-09-04: "that first turn needs to be much less."

1. TURN_DELIVER_RATIO 0.885 -> 1.00. Every solver-chosen turn is commanded
   as `_ask = _t / TURN_DELIVER_RATIO` (lines ~3013, ~3047, ~3060), i.e.
   inflated 13% before it is ever sent. That inflation was CALIBRATED while
   TURN_TRIM was 0.93, which shrank the target again inside turn_to() - the
   two cancelled to a net 1.13 * 0.93 = 1.05, near enough to honest. On
   2026-09-03 TURN_TRIM was set to 1.00 (correctly - _burst() measures by
   LiDAR now, so the trim was double-counting a gyro error that no longer
   exists) and NOTHING was left to cancel the 13%. Since then every first
   turn has been commanded 13% larger than the geometry asked for: a 60 deg
   solved turn is sent as 67.8.

   The ratio is now 1.00 because turn_to() is a closed loop measured by
   LiDAR and converging to TURN_TOL_DEG - asking for exactly the angle the
   solver validated is the whole point. Same class of bug as the trim, one
   layer up. NOT a cap on the turn: solve_dogleg_shortest already ranks by
   `min(abs(turn-1))`, so the angle it returns is ALREADY the smallest one
   that reaches the 120mm clearance the operator accepted. Clipping below
   that would spend clearance he already negotiated down, so this removes
   the inflation and leaves the geometry alone.

2. A BURST CAN NO LONGER EXCEED WHAT IS LEFT TO TURN. This is the real
   overshoot, and it is much bigger than the 13%.

     secs = max(TURN_MIN_BURST_S, min(TURN_MAX_BURST_S, aim / rate))

   `rate` is the LEARNED self._rate, and RATE_LEARN_MIN_FRAC was widened to
   0.15 on 2026-09-03 for the weak battery - so self._rate[50] may legally
   sit as low as 0.15 * 77.8 = 11.7 deg/s. Sizing a burst off 11.7 when the
   floor is actually delivering 77.8 gives secs = 1.4s (the clamp) and a
   burst of 109 deg on a turn that had 60 deg to go. TURN_APPROACH = 0.6 is
   documented as "cannot overshoot by construction", but that only holds if
   `rate` is right; it is an open-loop assumption sitting inside a closed
   loop. BURST_PLAUSIBLE_MULT does not catch it either - it bounds against
   77.8 * 1.4 * 2.5 = 272 deg, so a 109 deg burst sails through.

   The burst duration is now also capped by the FASTEST rate either witness
   believes - the learned one or the static calibration - so however wrong
   the learned rate is, the burst still cannot deliver more than `rem`.
   TURN_MIN_BURST_S still wins over the cap, because a burst too short to
   break stiction turns nothing at all and would stall the loop; when the
   cap is under that floor the duty ladder is what has to give, and
   _pick_duty already drops to 42/36/30 as `aim` shrinks.

   This is the same idea as Nav2's RotationShimController limiting angular
   acceleration into a heading rather than trusting a velocity estimate:
   bound the commanded motion by what remains, not by a model of the floor.
"""
import ast
import shutil
import sys

PATH = "route_mission.py"

REPLACEMENTS = [
    (
        "TURN_DELIVER_RATIO = 0.885",

        "TURN_DELIVER_RATIO = 1.00\n"
        "# WAS 0.885, corrected 2026-09-04. This inflates every solver-chosen\n"
        "# turn (_ask = _t / TURN_DELIVER_RATIO) and was calibrated while\n"
        "# TURN_TRIM = 0.93 shrank the target again inside turn_to(); the two\n"
        "# cancelled. TURN_TRIM went to 1.00 on 2026-09-03 and left this\n"
        "# uncancelled, so every first turn since has been commanded 13% wide -\n"
        "# a 60 deg solved turn sent as 67.8. turn_to() is a closed loop\n"
        "# measured by LiDAR to TURN_TOL_DEG, so the honest command is exactly\n"
        "# the angle the solver validated.",
    ),
    (
        "            secs = max(TURN_MIN_BURST_S, min(TURN_MAX_BURST_S, aim / rate))\n"
        "            if close:",

        "            secs = max(TURN_MIN_BURST_S, min(TURN_MAX_BURST_S, aim / rate))\n"
        "            # A BURST MAY NEVER DELIVER MORE THAN IS LEFT TO TURN.\n"
        "            # secs is sized off the LEARNED self._rate, and\n"
        "            # RATE_LEARN_MIN_FRAC (0.15, widened for the weak battery)\n"
        "            # lets that rate sit as low as 11.7 deg/s at duty 50 while\n"
        "            # the floor actually delivers 77.8. Sizing off 11.7 pins\n"
        "            # secs at the 1.4s clamp and turns ~109 deg where 60 were\n"
        "            # wanted. TURN_APPROACH = 0.6 is only 'cannot overshoot by\n"
        "            # construction' if `rate` is right - an open-loop\n"
        "            # assumption inside a closed loop - and\n"
        "            # BURST_PLAUSIBLE_MULT bounds at 272 deg, so it does not\n"
        "            # catch this. Cap by whichever witness claims the FASTEST\n"
        "            # rate, so a wrong learned rate can no longer overshoot.\n"
        "            # TURN_MIN_BURST_S still wins: a burst too short to break\n"
        "            # stiction turns nothing and would stall the loop.\n"
        "            _fastest = max(rate, TURN_RATE_DPS.get(duty, rate))\n"
        "            if _fastest > 0.0:\n"
        "                secs = max(TURN_MIN_BURST_S,\n"
        "                           min(secs, abs(rem) / _fastest))\n"
        "            if close:",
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
    shutil.copy(PATH, PATH + ".bak.turnhonest-20260904")
    open(PATH, "w").write(src)
    print("patched: turn ask no longer inflated 13%; no burst can exceed rem")
    return 0


if __name__ == "__main__":
    sys.exit(main())
