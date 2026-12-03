#!/usr/bin/env python3
"""Count DISTINCT scans, not loop iterations.

The confirmation counter I just added was wrong and would have shipped a
guard that does nothing. The drive loop has no spin_once of its own, but
self.duty() calls rclpy.spin_once(timeout_sec=0.01) on every iteration, so
the loop turns at tens of Hz against a ~10Hz LiDAR. `s = self.scan` returns
the SAME LaserScan message on consecutive iterations, so a single phantom
return would have incremented the counter to FLOOR_CONFIRM_SCANS off one
physical scan and tripped exactly as before.

The counter now advances only when the scan's header stamp changes, so two
hits mean two genuinely different scans - which is the whole point. A clear
reading resets both the count and the remembered stamp.
"""
import ast
import shutil
import sys

PATH = "route_mission.py"

REPLACEMENTS = [
    (
        "        _floor_hits = 0   # consecutive scans agreeing something is\n"
        "                          # inside the floor - see FLOOR_CONFIRM_SCANS",

        "        _floor_hits = 0   # DISTINCT scans agreeing something is inside\n"
        "                          # the floor - see FLOOR_CONFIRM_SCANS\n"
        "        _floor_stamp = None  # header stamp of the last counted scan.\n"
        "                          # self.duty() spins the executor every\n"
        "                          # iteration, so this loop turns much faster\n"
        "                          # than the ~10Hz LiDAR and would otherwise\n"
        "                          # count one physical scan twice.",
    ),
    (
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
    shutil.copy(PATH, PATH + ".bak.stamp-20260904")
    open(PATH, "w").write(src)
    print("patched: the floor counter now advances only on a NEW scan")
    return 0


if __name__ == "__main__":
    sys.exit(main())
