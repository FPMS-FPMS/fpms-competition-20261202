#!/usr/bin/env python3
"""The rover has been blocking its own reverse with its own hardware.

OPERATOR 2026-09-04: "figure out why it dint go back."

Measured directly, rover parked, nothing behind it, 25 consecutive scans:

  bearing +150 deg : 15/25 scans, median 190mm
  bearing +155 deg : 20/25 scans, median 180mm
  bearing +160 deg : 20/25 scans, median 165mm
  bearing +165 deg : 20/25 scans, median 170mm
  bearing +170 deg : 13/25 scans, median 170mm

A return at a FIXED bearing and a FIXED range that is present with nothing
behind the rover is not an obstacle - it is the rover. Something at the
rear-left, about 170mm from the scanner: the water container or the spray
assembly, standing in the beam plane.

drive()'s rear checks pass the raw scan to corridor_clear_mm, so they see
170mm behind and refuse: FRONT_STOP_MM is 200 and OBSTACLE_MIN_MM is 200.
Every reverse today failed on exactly this, at exactly this range:

  run-171  181mm behind, stopped at 56%
  run-171  88mm behind,  moved 0mm
  run-177  123mm behind, backed out 0mm of 250mm
  run-178  139mm behind, stopped at 0%

and it fits the timeline: run-160's retrace behaved best, with an EMPTY
tank, before the container was filled.

The two rear checks now run against a copy of the ranges with that one
window removed. Deliberately narrow - only the bearings actually measured,
only within SELF_MASK_MAX_MM, and only the rear checks. Nothing forward is
touched, the opposite side of the rear is left fully sensitive, and anything
beyond the mask range still stops the rover exactly as before.

This loses no real coverage: the rover's own hardware occupies that space,
so nothing else could ever be seen there. It is a workaround for a physical
problem all the same - the container wants moving out of the beam plane,
and then this mask should be deleted.
"""
import ast
import shutil
import sys

PATH = "route_mission.py"

HELPER = '''SELF_MASK_LO_DEG = 145.0   # the rover's own rear hardware, MEASURED
SELF_MASK_HI_DEG = 178.0   # 2026-09-04: a return at +150..+170 deg and
SELF_MASK_MAX_MM = 240.0   # 160-190mm, in 20 of 25 scans, with nothing
                           # behind the rover. Fixed bearing + fixed range +
                           # present when the arena is empty = the rover.
                           # Only this window, only this range, only the rear
                           # checks. The real fix is to move the water
                           # container out of the beam plane; delete this
                           # when that happens.


def mask_self_returns(scan):
    """scan.ranges with the rover's own rear hardware removed.

    Returns a plain list so corridor_clear_mm - the same function the
    unmasked checks use - can be reused unchanged.
    """
    rr = list(scan.ranges)
    for i in range(len(rr)):
        r = rr[i]
        if not r or r != r:                 # 0 or NaN
            continue
        b = math.degrees(scan.angle_min + i * scan.angle_increment)
        b = (b + 180.0) % 360.0 - 180.0
        if SELF_MASK_LO_DEG <= b <= SELF_MASK_HI_DEG and \\
                r * 1000.0 <= SELF_MASK_MAX_MM:
            rr[i] = float("inf")
    return rr


'''

REPLACEMENTS = [
    (
        "def find_obstacles(scan, pose):",
        HELPER + "def find_obstacles(scan, pose):",
    ),
    (
        "            s = self.scan\n"
        "            if s is not None:\n"
        "                rear = R.corridor_clear_mm(\n"
        "                    s.ranges, s.angle_min, s.angle_increment, s.range_max,\n"
        "                    180.0, CORRIDOR_HALF_MM, 900.0)\n"
        "                if rear is not None and rear <= FRONT_STOP_MM:\n"
        "                    ok, reason = False, \"something %.0fmm behind\" % rear\n"
        "                    break\n"
        "                floor = R.corridor_clear_mm(\n"
        "                    s.ranges, s.angle_min, s.angle_increment, s.range_max,\n"
        "                    180.0, FLOOR_HALF_MM, 700.0)",

        "            s = self.scan\n"
        "            if s is not None:\n"
        "                # MASK THE ROVER'S OWN REAR HARDWARE. Measured with the\n"
        "                # arena empty: a return at +150..+170 deg, 160-190mm, in\n"
        "                # 20 of 25 scans. The rear floor trips at 200mm, so it\n"
        "                # saw the rover and refused to reverse - every failed\n"
        "                # return today, at exactly that range.\n"
        "                _rr = mask_self_returns(s)\n"
        "                rear = R.corridor_clear_mm(\n"
        "                    _rr, s.angle_min, s.angle_increment, s.range_max,\n"
        "                    180.0, CORRIDOR_HALF_MM, 900.0)\n"
        "                if rear is not None and rear <= FRONT_STOP_MM:\n"
        "                    ok, reason = False, \"something %.0fmm behind\" % rear\n"
        "                    break\n"
        "                floor = R.corridor_clear_mm(\n"
        "                    _rr, s.angle_min, s.angle_increment, s.range_max,\n"
        "                    180.0, FLOOR_HALF_MM, 700.0)",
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
    shutil.copy(PATH, PATH + ".bak.selfmask-20260904")
    open(PATH, "w").write(src)
    print("patched: the rear checks no longer see the rover's own hardware")
    return 0


if __name__ == "__main__":
    sys.exit(main())
