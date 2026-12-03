#!/usr/bin/env python3
"""Ask the wheels for the distance that actually gets travelled.

OPERATOR 2026-09-04, run-184: "it overshot on the first movement forward by
200mm."

The drive obeyed. The odometry lied:

  SHORTEST TWO-LEG ROUTE: turn +30.0 deg, leg 460mm
  re-solved off the delivered heading: 500mm
  Move 1: moved 496mm of 500mm asked
  x-check: wheels 496mm, LiDAR 561mm, disagreement +65mm (+13%)

496mm of wheel travel was 561mm on the ground. Against the solver's 460mm
plan that is ~100mm long, and the elbow landed 122mm from where it was
aimed. Every leg is commanded in wheel-tick millimetres and every plan is
written in arena millimetres, and on this chassis those are 13% apart.

drive() already MEASURES this every leg - the x-check compares wheel travel
against LiDAR travel - and here() already trusts the LiDAR for POSITION. The
one thing it never did was feed the ratio back into how far it asks the
wheels to go. So the position was corrected after the fact while the leg
itself kept being commanded in the wrong unit.

self._odo_scale is real millimetres per wheel millimetre, learned from the
same x-check, and drive() converts the caller's request through it. A 460mm
plan now asks the wheels for 460/1.13 = 407mm and travels 460mm.

Bounded and smoothed like every other learned quantity here, for the same
reason: ODO_SCALE_MIN/MAX reject a ratio no real chassis produces (a bad
obstacle match, not drift), and the EMA stops one leg swinging it. It starts
at 1.0, so a run where the x-check never resolves behaves exactly as before.

max_mm is converted with it, so the arena guard and the hunt ceiling stay in
the same unit as the loop that tests them. `lead` is already learned in
wheel millimetres from previous legs, so it is left alone.
"""
import ast
import shutil
import sys

PATH = "route_mission.py"

REPLACEMENTS = [
    (
        "        self._drive_lead = DRIVE_LEAD_MM\n"
        "        self._back_lead = BACK_LEAD_START_MM",

        "        self._drive_lead = DRIVE_LEAD_MM\n"
        "        self._back_lead = BACK_LEAD_START_MM\n"
        "        self._odo_scale = 1.0   # real mm per WHEEL mm, learned from\n"
        "                                # drive()'s x-check. run-184 measured\n"
        "                                # 496mm of wheel travel against 561mm by\n"
        "                                # LiDAR: legs are commanded in wheel mm\n"
        "                                # and plans are written in arena mm, and\n"
        "                                # on this chassis they are 13% apart.\n"
        "                                # 1.0 until measured, so a run whose\n"
        "                                # x-check never resolves is unchanged.",
    ),
    (
        "        print(\"  %s: drive %.0fmm\" % (label or \"move\", distance_mm))\n"
        "        self._tick0 = None",

        "        # ASK THE WHEELS FOR THE DISTANCE THAT ACTUALLY GETS TRAVELLED.\n"
        "        # The caller's request is in ARENA mm; everything below counts\n"
        "        # WHEEL mm. Converting here is what makes a 460mm plan travel\n"
        "        # 460mm instead of 561mm. max_mm goes through too, so the arena\n"
        "        # guard and the hunt ceiling stay in the same unit as the loop\n"
        "        # that tests them; `lead` is already learned in wheel mm.\n"
        "        if self._odo_scale > 0.0 and abs(self._odo_scale - 1.0) > 0.01:\n"
        "            _want = distance_mm\n"
        "            distance_mm = distance_mm / self._odo_scale\n"
        "            if max_mm is not None:\n"
        "                max_mm = max_mm / self._odo_scale\n"
        "            print(\"    odometry scale %.3f (real mm per wheel mm): \"\n"
        "                  \"asking the wheels for %.0fmm to travel %.0fmm\"\n"
        "                  % (self._odo_scale, distance_mm, _want))\n"
        "        print(\"  %s: drive %.0fmm\" % (label or \"move\", distance_mm))\n"
        "        self._tick0 = None",
    ),
    (
        "                            self.pos_bias = (_nx, _ny)\n"
        "                            print(\"    position bias now (%+.0f, %+.0f)mm \"\n"
        "                                  \"- LiDAR is the authority\"\n"
        "                                  % (_nx, _ny))",

        "                            self.pos_bias = (_nx, _ny)\n"
        "                            print(\"    position bias now (%+.0f, %+.0f)mm \"\n"
        "                                  \"- LiDAR is the authority\"\n"
        "                                  % (_nx, _ny))\n"
        "                        # AND LEARN THE SCALE, so the NEXT leg is asked\n"
        "                        # for the right number rather than corrected\n"
        "                        # after the fact. Bounded and smoothed for the\n"
        "                        # same reason as every other learned value here:\n"
        "                        # a ratio outside ODO_SCALE_MIN/MAX is a bad\n"
        "                        # obstacle match, not drift.\n"
        "                        if dm > 120.0:\n"
        "                            _ratio = dl / dm\n"
        "                            if ODO_SCALE_MIN <= _ratio <= ODO_SCALE_MAX:\n"
        "                                _new = (self._odo_scale * (1.0 - ODO_SCALE_GAIN)\n"
        "                                        + _ratio * ODO_SCALE_GAIN)\n"
        "                                print(\"    odometry scale %.3f -> %.3f \"\n"
        "                                      \"(this leg measured %.3f)\"\n"
        "                                      % (self._odo_scale, _new, _ratio))\n"
        "                                self._odo_scale = _new\n"
        "                            else:\n"
        "                                print(\"    IGNORING an odometry ratio of \"\n"
        "                                      \"%.3f (band %.2f-%.2f) - not real \"\n"
        "                                      \"drift\"\n"
        "                                      % (_ratio, ODO_SCALE_MIN,\n"
        "                                         ODO_SCALE_MAX))",
    ),
    (
        "POS_SLIP_MAX_MM",
        "POS_SLIP_MAX_MM",
    ),
]


def main():
    src = open(PATH).read()
    anchor = "MIN_LEG_MM = 150.0        # never turn for a leg shorter than this"
    if src.count(anchor) != 1:
        print("REFUSING: constants anchor not unique")
        return 1
    src = src.replace(anchor, anchor + "\n"
        "ODO_SCALE_MIN = 0.75      # real mm per WHEEL mm must stay in this band.\n"
        "ODO_SCALE_MAX = 1.35      # run-184 measured 1.13. Outside it, the\n"
        "                          # x-check matched a different object.\n"
        "ODO_SCALE_GAIN = 0.5      # EMA weight, so one leg cannot swing it.")
    for old, new in REPLACEMENTS[:3]:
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
    shutil.copy(PATH, PATH + ".bak.odoscale-20260904")
    open(PATH, "w").write(src)
    print("patched: legs are commanded in arena mm, converted through the "
          "measured odometry scale")
    return 0


if __name__ == "__main__":
    sys.exit(main())
