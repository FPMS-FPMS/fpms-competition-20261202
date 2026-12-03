#!/usr/bin/env python3
"""The hard floor must see it TWICE. One phantom scan is not an obstacle.

OPERATOR 2026-09-04, run-167: turn 1, move 1, turn 2 and move 2 all correct,
then the leg died and the recovery wandered to M1.

  run-167 Move 2: STOPPED after 248mm of 523mm (SAFETY FLOOR: object 3mm
                  ahead (min 200))
  run-162 Move 2: STOPPED after 145mm of 580mm (SAFETY FLOOR: object 17mm
                  ahead (min 200))

3mm and 17mm ahead of the NOSE - so LiDAR ranges of 203mm and 217mm, both
essentially ON the nose, both mid-leg, in two runs that were otherwise
clean. A 25-scan sweep of the forward +-40 deg sector immediately after
run-167 found NOTHING inside 450mm. Whatever produces these is present only
while the rover is moving and gone when it stops - consistent with the water
container, which was filled between run-160 (the clean run, empty tank) and
run-162 (the first run after filling, and the first of these stops).

The floor decided on ONE scan: a single sample of one sector, and any single
return that clears OBSTACLE_MIN_MM ends the leg, the mission, and sends the
rover into a recovery that in run-167 took it to M1.

It now needs FLOOR_CONFIRM_SCANS consecutive scans agreeing before it trips,
and any clear reading resets the count. This is NOT a weakening of the
guard, and the run-064 sweep it was written for is untouched: a real
obstacle is still there on the next scan, tens of milliseconds later. The
floor trips at 200mm AHEAD OF THE NOSE, so one extra scan period at leg
speed costs roughly 20mm of the 200mm margin. The ignored hit is printed, so
a phantom is visible in the log rather than silently swallowed.

If these stops ARE the water container, the real fix is mechanical - the
container needs to sit outside the beam plane. This makes the mission
survive it either way, and makes the evidence legible.
"""
import ast
import shutil
import sys

PATH = "route_mission.py"

REPLACEMENTS = [
    (
        "        reason, ok = \"arrived\", True",

        "        reason, ok = \"arrived\", True\n"
        "        _floor_hits = 0   # consecutive scans agreeing something is\n"
        "                          # inside the floor - see FLOOR_CONFIRM_SCANS",
    ),
    (
        "                if near is not None and near <= OBSTACLE_MIN_MM:\n"
        "                    reason, ok = (\"SAFETY FLOOR: object %.0fmm ahead \"\n"
        "                                  \"(min %.0f)\" % (near, OBSTACLE_MIN_MM)), False\n"
        "                    break",

        "                if near is not None and near <= OBSTACLE_MIN_MM:\n"
        "                    # TWICE, NOT ONCE. A single scan is one sample of\n"
        "                    # one sector; runs 162 and 167 both died mid-leg on\n"
        "                    # a lone return at the nose (217mm and 203mm) that\n"
        "                    # a 25-scan sweep straight afterwards could not\n"
        "                    # find. A real obstacle is still there on the next\n"
        "                    # scan; this costs ~20mm of a 200mm margin.\n"
        "                    _floor_hits += 1\n"
        "                    if _floor_hits >= FLOOR_CONFIRM_SCANS:\n"
        "                        reason, ok = (\"SAFETY FLOOR: object %.0fmm ahead \"\n"
        "                                      \"(min %.0f, seen %d scans running)\"\n"
        "                                      % (near, OBSTACLE_MIN_MM,\n"
        "                                         _floor_hits)), False\n"
        "                        break\n"
        "                    print(\"    floor saw something at %.0fmm ahead - \"\n"
        "                          \"waiting for a second scan to confirm before \"\n"
        "                          \"ending the leg\" % near)\n"
        "                else:\n"
        "                    _floor_hits = 0",
    ),
    (
        "OBSTACLE_MIN_MM",
        "OBSTACLE_MIN_MM",
    ),
]


def main():
    src = open(PATH).read()
    # constant
    anchor = "FLOOR_HALF_MM = 190.0     # width of the floor check box (body + margin)"
    if src.count(anchor) != 1:
        print("REFUSING: constant anchor not unique")
        return 1
    src = src.replace(anchor, anchor + "\nFLOOR_CONFIRM_SCANS = 2   # consecutive scans that must agree before the\n"
                                      "                          # hard floor ends a leg. Runs 162 and 167 both\n"
                                      "                          # died mid-leg on a lone return at the nose that\n"
                                      "                          # was not there before or after. A real obstacle\n"
                                      "                          # survives one more scan; a phantom does not.")
    for old, new in REPLACEMENTS[:2]:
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
    shutil.copy(PATH, PATH + ".bak.floorconfirm-20260904")
    open(PATH, "w").write(src)
    print("patched: the hard floor needs two consecutive scans to end a leg")
    return 0


if __name__ == "__main__":
    sys.exit(main())
