#!/usr/bin/env python3
"""Measure the reverse with the LiDAR instead of guessing it. And converge
turns to 1.5 degrees.

OPERATOR 2026-09-04: "revert to previous version, and apply fix properly."

Applied on M2-FULL-20260904, the run-185 build that came home to 19mm.

1. THE REVERSE NOW MEASURES ITSELF. Two attempts have failed here and both
   failed the same way - by GUESSING the reverse distance:

     - raw wheel ticks (M2-FULL): run-185 asked 700mm, logged 576mm of
       wheel, and the operator measured it ~150mm LONG.
     - the forward scale borrowed (d053e5e): run-186 asked 700mm, commanded
       727mm of wheel, and the operator measured it ~300mm long. Worse,
       because self._odo_scale is learned from drive()'s x-check on a
       FORWARD leg and reverse is a different motion.

   drive() does not guess: it takes an obstacle bearing and range before the
   leg, takes them again after, and asks lidar_travel_mm how far the body
   really moved. back_out() had all the same machinery available - the
   scanner is 360 degrees and it is already reading the rear every cycle -
   and simply never did it.

   It does now, and it learns a REVERSE-SPECIFIC scale from its own
   measurement, never from the forward one. self._back_scale starts at 1.0,
   so the first reverse of a run behaves exactly as M2-FULL did, and every
   later reverse - the second retrace leg, the pre-plan back-off, the
   end-of-mission back-off - is commanded in real millimetres. The measured
   ratio is printed either way, so the true reverse number is on the record
   rather than inferred.

   Bounded by the same ODO_SCALE_MIN/MAX band and smoothed by the same gain
   as the forward scale, for the same reason: a ratio outside it means the
   x-check matched a different object.

2. TURNS STOP UP TO TURN_TOL_DEG SHORT, ALWAYS. TURN_APPROACH converges from
   below by design - "the sequence converges from below, so it CANNOT
   overshoot by construction" - and the loop exits the moment it is inside
   the band. Converging from below and stopping inside a 2.5 degree band
   means every turn lands up to 2.5 degrees short, systematically, one
   direction. run-186: Turn 2 asked -48.5 got -46.6; Turn 1 asked +33.0 got
   +30.5. Short every time, which is what the operator keeps seeing.

   2.5 -> 1.5. Measured proof this works: given a 1.0 tolerance in d053e5e
   the retrace square-up delivered +47.2 on +46.7 - half a degree OVER
   instead of two under. Not taken to 1.0 here because the outbound turns
   happen beside an obstacle where proximity already shortens the bursts.
"""
import ast
import shutil
import sys

PATH = "route_mission.py"

REPLACEMENTS = [
    (
        "TURN_TOL_DEG = 2.5",

        "TURN_TOL_DEG = 1.5        # WAS 2.5. TURN_APPROACH converges from BELOW by\n"
        "                          # design and the loop exits as soon as it is\n"
        "                          # inside this band, so the band IS the\n"
        "                          # systematic error - one direction, every turn.\n"
        "                          # run-186: Turn 2 asked -48.5 got -46.6, Turn 1\n"
        "                          # asked +33.0 got +30.5. At a 1.0 tolerance the\n"
        "                          # retrace square-up delivered +47.2 on +46.7,\n"
        "                          # half a degree OVER. Not taken to 1.0 here:\n"
        "                          # the outbound turns happen beside an obstacle,\n"
        "                          # where proximity already shortens the bursts.",
    ),
    (
        "        self._back_lead = BACK_LEAD_START_MM",

        "        self._back_lead = BACK_LEAD_START_MM\n"
        "        self._back_scale = 1.0  # real mm per WHEEL mm REVERSING, learned\n"
        "                                # from back_out()'s own LiDAR x-check and\n"
        "                                # never from the forward one - borrowing\n"
        "                                # self._odo_scale for a reverse is what\n"
        "                                # made run-186 overshoot by ~300mm. 1.0\n"
        "                                # until measured, so the first reverse of\n"
        "                                # a run is unchanged.",
    ),
    (
        "        cut = max(40.0, mm - self._back_lead)\n"
        "        print(\"  back out %.0fmm (cut at %.0f, watching the rear)\" % (mm, cut))\n"
        "        self._tick0 = None",

        "        # REAL MILLIMETRES, from the reverse's OWN measurement. Not the\n"
        "        # forward scale - that is a different motion, and borrowing it\n"
        "        # made run-186 reverse ~300mm long.\n"
        "        if self._back_scale > 0.0 and abs(self._back_scale - 1.0) > 0.01:\n"
        "            _want = mm\n"
        "            mm = mm / self._back_scale\n"
        "            print(\"    reverse scale %.3f (measured reversing): asking \"\n"
        "                  \"the wheels for %.0fmm to travel %.0fmm\"\n"
        "                  % (self._back_scale, mm, _want))\n"
        "        cut = max(40.0, mm - self._back_lead)\n"
        "        print(\"  back out %.0fmm (cut at %.0f, watching the rear)\" % (mm, cut))\n"
        "        _bob0 = None\n"
        "        if self.scan is not None:\n"
        "            _bob0 = R.obstacle_bearing_mm(\n"
        "                self.scan.ranges, self.scan.angle_min,\n"
        "                self.scan.angle_increment, self.scan.range_max)\n"
        "        self._tick0 = None",
    ),
    (
        "        print(\"    backed out %.0fmm of %.0fmm asked (carried %.0f; lead now \"\n"
        "              \"%.0f) (%s)\" % (dm, mm, dm - cut, self._back_lead, reason))",

        "        print(\"    backed out %.0fmm of %.0fmm asked (carried %.0f; lead now \"\n"
        "              \"%.0f) (%s)\" % (dm, mm, dm - cut, self._back_lead, reason))\n"
        "        # MEASURE THE REVERSE, exactly as drive() measures a forward leg.\n"
        "        # The scanner is 360 degrees and this loop already reads the rear\n"
        "        # every cycle; the one thing it never did was ask how far the body\n"
        "        # actually went. Two attempts failed by guessing instead.\n"
        "        if _bob0 is not None and dm > 60.0:\n"
        "            _s2 = self.fresh_scan(timeout=2.0) or self.scan\n"
        "            _bob1 = None\n"
        "            if _s2 is not None:\n"
        "                _bob1 = R.obstacle_bearing_mm(\n"
        "                    _s2.ranges, _s2.angle_min, _s2.angle_increment,\n"
        "                    _s2.range_max)\n"
        "            if _bob1 is None:\n"
        "                print(\"    reverse x-check: nothing trackable after the \"\n"
        "                      \"leg\")\n"
        "            else:\n"
        "                _bdl, _bwhy = lidar_travel_mm(_bob0[0], _bob0[1],\n"
        "                                              _bob1[0], _bob1[1], dm)\n"
        "                if _bdl is None:\n"
        "                    print(\"    reverse x-check: %s\" % _bwhy)\n"
        "                else:\n"
        "                    _bratio = _bdl / max(1.0, dm)\n"
        "                    print(\"    reverse x-check: wheels %.0fmm, LiDAR \"\n"
        "                          \"%.0fmm (ratio %.3f)\" % (dm, _bdl, _bratio))\n"
        "                    if ODO_SCALE_MIN <= _bratio <= ODO_SCALE_MAX:\n"
        "                        _bnew = (self._back_scale * (1.0 - ODO_SCALE_GAIN)\n"
        "                                 + _bratio * ODO_SCALE_GAIN)\n"
        "                        print(\"    reverse scale %.3f -> %.3f\"\n"
        "                              % (self._back_scale, _bnew))\n"
        "                        self._back_scale = _bnew\n"
        "                    else:\n"
        "                        print(\"    IGNORING a reverse ratio of %.3f \"\n"
        "                              \"(band %.2f-%.2f) - a different object, \"\n"
        "                              \"not drift\"\n"
        "                              % (_bratio, ODO_SCALE_MIN, ODO_SCALE_MAX))",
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
    shutil.copy(PATH, PATH + ".bak.proper-20260904")
    open(PATH, "w").write(src)
    print("patched: the reverse measures itself; turns converge to 1.5 deg")
    return 0


if __name__ == "__main__":
    sys.exit(main())
