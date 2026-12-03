#!/usr/bin/env python3
"""Fall back to the hardcoded zone. It is right, and I had that wrong.

run-170 dock pass, from 205mm away:

  candidate: +7.5 deg, 200mm, 87mm wide, 26 returns
             -> arena (850, 1351), 9mm from M2

NINE MILLIMETRES from hardcoded M2, off 26 returns. The ~255mm disagreement
I measured earlier came from 940mm away, off 6-7 returns clipping the top of
the vase, and it is a RANGE ARTIFACT, not an offset: the closer the rover
gets, the better the LiDAR resolves the vase, and up close it lands on the
operator's constant. M2 and M1 were right all along.

observed_zone_xy was built on that wrong conclusion, and in run-170 it made
things worse in a second way: the vase is NOT detected at pre-flight at all
(the sweep found only the obstacle at 1006,598 - the zones sit below the
beam plane at that distance, which this file has always said). So
FLOOR_CLUSTERS held no vase, observed_zone_xy returned None, and BOTH the
312mm clamp and the arrival test silently did nothing. The rover drove to
205mm of M2, the dock pass servo-faced it and reported "only 0mm of BODY
clearance left" - contact - and the mission ended without spraying.

It now falls back to the target's hardcoded position when the LiDAR has not
resolved the vase, which is the common case at pre-flight. The observed
cluster still wins when there is one, so a genuinely moved vase is still
followed.

What that buys, on run-170's own numbers: leg 2 began at about 651,718,
which is 667mm from M2. The clamp shortens the leg to 667 - 312 = 355mm
instead of 443mm, and with the ~22mm the drive carried the rover finishes
about 291mm from M2 - the standoff asked for, rather than 205mm and
touching. The arrival test then fires and the spray runs.
"""
import ast
import shutil
import sys

PATH = "route_mission.py"

OLD = ('''    best, bd = None, None
    for xy, _r in (FLOOR_CLUSTERS or []):
        d = math.hypot(xy[0] - target[0], xy[1] - target[1])
        if d <= LANDMARK_EXCLUDE_MM and (bd is None or d < bd):
            best, bd = xy, d
    return best''')

NEW = ('''    best, bd = None, None
    for xy, _r in (FLOOR_CLUSTERS or []):
        d = math.hypot(xy[0] - target[0], xy[1] - target[1])
        if d <= LANDMARK_EXCLUDE_MM and (bd is None or d < bd):
            best, bd = xy, d
    if best is not None:
        return best
    # FALL BACK TO THE HARDCODED ZONE. It is right: run-170 locked the vase
    # from 205mm and resolved it 9mm from M2 off 26 returns. The ~255mm
    # disagreement measured earlier was from 940mm off 6-7 returns clipping
    # the top of the vase - a range artifact, not an offset.
    #
    # This matters most where it used to return None: the vase is NOT seen at
    # pre-flight (the zones sit below the beam plane at that distance), so
    # FLOOR_CLUSTERS holds no vase and returning None disabled both the
    # standoff clamp and the arrival test. run-170 drove to 205mm of M2, the
    # dock pass servo-faced it to "0mm of BODY clearance" - contact - and the
    # mission ended without spraying, having arrived.
    return (target[0], target[1])''')


def main():
    src = open(PATH).read()
    if src.count(OLD) != 1:
        print("REFUSING: anchor occurs %d times, expected 1" % src.count(OLD))
        return 1
    src = src.replace(OLD, NEW)
    try:
        ast.parse(src)
    except SyntaxError as e:
        print("REFUSING: does not parse: %s" % e)
        return 1
    shutil.copy(PATH, PATH + ".bak.fallback-20260904")
    open(PATH, "w").write(src)
    print("patched: zone position falls back to the hardcoded target")
    return 0


if __name__ == "__main__":
    sys.exit(main())
