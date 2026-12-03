#!/usr/bin/env python3
"""The hard floor must not be defeatable by a dropout. 2 of the last 3.

OPERATOR 2026-09-04: "it slammed into the obstacle. CHECK LIDAR."

The LiDAR is healthy - 9.5 Hz, 360 beams, full 360 coverage, no dead
sector - but its FORWARD arc drops a third of its returns:

  -30..  +0 : 90.2% valid
   +0.. +30 : 67.1% valid   <- straight ahead
  +30.. +60 : 78.6% valid
  every other sector : ~100%

FLOOR_CONFIRM_SCANS, which I added in 1b34045, requires two CONSECUTIVE
scans and resets the count on any clear reading:

    _floor_hits += 1
    ...
    else:
        _floor_hits = 0

Against 33% dropout that is defeatable by construction. A real obstacle
reads see / miss / see / miss, never twice running, and the floor never
fires - the guard is silently disabled exactly where it matters most, in
front of the rover. I introduced that, and it is a collision risk, not a
tuning question.

Two of the LAST THREE scans instead. It still rejects the single phantom
return that runs 162 and 167 died on - one hit in three is not two - but a
real obstacle seen in two of three scans stops the rover even when every
other return is dropped. The cost is at most one extra scan period, ~105ms,
against a floor that trips 200mm ahead of the nose.

The window is a deque of the last FLOOR_WINDOW_SCANS distinct scans, so a
clear reading no longer erases the memory of a hit - it just ages out.
"""
import ast
import shutil
import sys

PATH = "route_mission.py"

REPLACEMENTS = [
    (
        "FLOOR_CONFIRM_SCANS = 2   # consecutive scans that must agree before the",

        "FLOOR_WINDOW_SCANS = 3    # ...out of this many most recent DISTINCT\n"
        "                          # scans. Consecutive-only was defeatable: the\n"
        "                          # forward arc drops ~33% of its returns\n"
        "                          # (measured 2026-09-04, 67.1% valid in\n"
        "                          # +0..+30), so a real obstacle reads\n"
        "                          # see/miss/see/miss, never twice running, and\n"
        "                          # the floor never fired. A clear reading now\n"
        "                          # ages a hit out instead of erasing it.\n"
        "FLOOR_CONFIRM_SCANS = 2   # scans that must agree before the",
    ),
    (
        "        _floor_hits = 0   # DISTINCT scans agreeing something is inside\n"
        "                          # the floor - see FLOOR_CONFIRM_SCANS\n"
        "        _floor_stamp = None  # header stamp of the last counted scan.",

        "        _floor_seen = []  # hit/clear for the last FLOOR_WINDOW_SCANS\n"
        "                          # DISTINCT scans - see FLOOR_CONFIRM_SCANS\n"
        "        _floor_stamp = None  # header stamp of the last counted scan.",
    ),
    (
        "                    _st = (s.header.stamp.sec, s.header.stamp.nanosec)\n"
        "                    if _st != _floor_stamp:\n"
        "                        _floor_stamp = _st\n"
        "                        _floor_hits += 1\n"
        "                        if _floor_hits < FLOOR_CONFIRM_SCANS:\n"
        "                            print(\"    floor saw something at %.0fmm \"\n"
        "                                  \"ahead - waiting for another scan to \"\n"
        "                                  \"confirm before ending the leg\"\n"
        "                                  % near)\n"
        "                    if _floor_hits >= FLOOR_CONFIRM_SCANS:\n"
        "                        reason, ok = (\"SAFETY FLOOR: object %.0fmm ahead \"\n"
        "                                      \"(min %.0f, seen %d scans running)\"\n"
        "                                      % (near, OBSTACLE_MIN_MM,\n"
        "                                         _floor_hits)), False\n"
        "                        break\n"
        "                else:\n"
        "                    _floor_hits = 0\n"
        "                    _floor_stamp = None",

        "                    _st = (s.header.stamp.sec, s.header.stamp.nanosec)\n"
        "                    if _st != _floor_stamp:\n"
        "                        _floor_stamp = _st\n"
        "                        _floor_seen.append(True)\n"
        "                        del _floor_seen[:-FLOOR_WINDOW_SCANS]\n"
        "                        if sum(_floor_seen) < FLOOR_CONFIRM_SCANS:\n"
        "                            print(\"    floor saw something at %.0fmm \"\n"
        "                                  \"ahead - %d of the last %d scans; \"\n"
        "                                  \"needs %d to end the leg\"\n"
        "                                  % (near, sum(_floor_seen),\n"
        "                                     len(_floor_seen),\n"
        "                                     FLOOR_CONFIRM_SCANS))\n"
        "                    if sum(_floor_seen) >= FLOOR_CONFIRM_SCANS:\n"
        "                        reason, ok = (\"SAFETY FLOOR: object %.0fmm ahead \"\n"
        "                                      \"(min %.0f, %d of the last %d \"\n"
        "                                      \"scans)\"\n"
        "                                      % (near, OBSTACLE_MIN_MM,\n"
        "                                         sum(_floor_seen),\n"
        "                                         len(_floor_seen))), False\n"
        "                        break\n"
        "                else:\n"
        "                    # A CLEAR READING AGES A HIT OUT, it does not erase\n"
        "                    # it. Resetting on any clear scan is what let a 33%\n"
        "                    # dropout defeat the guard entirely.\n"
        "                    _st = (s.header.stamp.sec, s.header.stamp.nanosec)\n"
        "                    if _st != _floor_stamp:\n"
        "                        _floor_stamp = _st\n"
        "                        _floor_seen.append(False)\n"
        "                        del _floor_seen[:-FLOOR_WINDOW_SCANS]",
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
    shutil.copy(PATH, PATH + ".bak.window-20260904")
    open(PATH, "w").write(src)
    print("patched: the floor trips on 2 of the last 3 scans, not 2 in a row")
    return 0


if __name__ == "__main__":
    sys.exit(main())
