#!/usr/bin/env python3
"""Leave the zone with room to turn, and make room before planning home.

OPERATOR 2026-09-04, run-172: "Fix it." The outbound and the spray are right;
everything after them aborts on clearance:

  Move 2: drive 452mm
    moved 498mm of 452mm asked (cut at 275, carried 223; lead now 200)
  ARRIVED at M2: 169mm from the vase (asked to stop at 312)
  ...
  ABORT: only 59mm of BODY clearance left (floor 60) - stopping before contact
  servo ABORT: only 59mm of BODY clearance left (floor 60)
  finished at arena (718, 783), 637mm from HOME

169mm from a vase of ~110mm radius is 59mm of body clearance, and
TURN_BODY_MIN_MM is 60. The rover was parked one millimetre inside the floor
that forbids rotating, so every turn afterwards - the retrace square-up, the
planner's first turn, the servo, all three square-up attempts - correctly
refused. It was not stuck on a bug; it had been left somewhere it is not
allowed to turn.

1. STOP FURTHER OUT SO THERE IS ROOM. max_mm bounds the drive LOOP, but the
   overshoot is COAST after the duty stops - the arena guard says exactly
   this - so a leg asked for 452mm delivered 498mm and the standoff clamp
   landed 143mm inside its own target. ZONE_ARRIVE_SLACK_MM absorbs that:
   the clamp now aims for ZONE_ARRIVE_MM + slack, so a typical 40-50mm
   carry still finishes at or beyond the 312mm the operator asked for
   instead of well inside it. Landing at ~310mm leaves ~200mm of body
   clearance, comfortably above the 60mm turn floor.

   The arrival test is unchanged and still accepts anything inside
   ZONE_ARRIVE_MM + ZONE_ARRIVE_TOL_MM, so this cannot stop the spray from
   firing - run-171 sprayed from 247mm and run-172 from 169mm.

2. MAKE ROOM BEFORE PLANNING HOME. When the retrace fails outright the rover
   has not backed away from the zone at all - run-172's retrace leg 2 moved
   0mm - so the recovery plan starts from a pose that cannot turn, and the
   very first thing go_to does is turn. A bounded reverse first is the one
   move that is always safe there: it is away from the zone just sprayed, it
   is the direction the mission wants anyway, and back_out watches the rear
   with its own safety floor.
"""
import ast
import shutil
import sys

PATH = "route_mission.py"

REPLACEMENTS = [
    (
        "ZONE_ARRIVE_TOL_MM = 80.0 # how far past ZONE_ARRIVE_MM a COMPLETED leg",

        "ZONE_ARRIVE_SLACK_MM = 60.0  # aim the standoff clamp this much further\n"
        "                          # out than ZONE_ARRIVE_MM. max_mm bounds the\n"
        "                          # drive LOOP but not the COAST after the duty\n"
        "                          # stops: run-172 asked 452mm, delivered 498mm,\n"
        "                          # and finished 169mm from the vase instead of\n"
        "                          # 312 - 59mm of body clearance against a 60mm\n"
        "                          # turn floor, so nothing could rotate after.\n"
        "ZONE_ARRIVE_TOL_MM = 80.0 # how far past ZONE_ARRIVE_MM a COMPLETED leg",
    ),
    (
        "                _room = _dv - ZONE_ARRIVE_MM\n"
        "                if _room < seg:\n"
        "                    print(\"    the vase is %.0fmm away and the stop is \"\n"
        "                          \"%.0fmm from it, so this leg is %.0fmm not \"\n"
        "                          \"%.0fmm\" % (_dv, ZONE_ARRIVE_MM,\n"
        "                                       max(40.0, _room), seg))\n"
        "                    seg = max(40.0, _room)",

        "                # AIM PAST THE STANDOFF BY THE SLACK. The drive coasts\n"
        "                # after the cut, so aiming exactly at ZONE_ARRIVE_MM\n"
        "                # lands well inside it - 169mm on a 312mm target in\n"
        "                # run-172, which is under the turn floor.\n"
        "                _room = _dv - ZONE_ARRIVE_MM - ZONE_ARRIVE_SLACK_MM\n"
        "                if _room < seg:\n"
        "                    print(\"    the vase is %.0fmm away and the stop is \"\n"
        "                          \"%.0fmm from it (+%.0fmm for coast), so this \"\n"
        "                          \"leg is %.0fmm not %.0fmm\"\n"
        "                          % (_dv, ZONE_ARRIVE_MM, ZONE_ARRIVE_SLACK_MM,\n"
        "                             max(40.0, _room), seg))\n"
        "                    seg = max(40.0, _room)",
    ),
    (
        "                else:\n"
        '                    print("  retrace incomplete - planning the rest of "\n'
        '                          "the way")\n'
        '                go_to(n, HOME, "HOME", a.planner, dock=False)',

        "                else:\n"
        '                    print("  retrace incomplete - planning the rest of "\n'
        '                          "the way")\n'
        "                # MAKE ROOM TO TURN FIRST. A retrace that failed outright\n"
        "                # has not backed away from the zone at all - run-172's\n"
        "                # second leg moved 0mm - so the plan below would start\n"
        "                # from a pose too close to rotate, and its first act is a\n"
        "                # turn. Reversing is the one always-safe move here: away\n"
        "                # from the zone just sprayed, the direction the mission\n"
        "                # wants anyway, and back_out watches the rear itself.\n"
        '                print("  backing off first so there is room to turn")\n'
        "                n.back_out(250.0)\n"
        '                go_to(n, HOME, "HOME", a.planner, dock=False)',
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
    shutil.copy(PATH, PATH + ".bak.room-20260904")
    open(PATH, "w").write(src)
    print("patched: stops with room to turn, and makes room before planning home")
    return 0


if __name__ == "__main__":
    sys.exit(main())
