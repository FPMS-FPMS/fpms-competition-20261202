#!/usr/bin/env python3
"""A leg clamped to the zone standoff must not then be extended by the hunt.

OPERATOR 2026-09-04, run-175: "that 2nd movement going to zone overshot.
just fix that, and we are DONE."

  the vase is 902mm away and the stop is 312mm from it (+60mm for coast),
  so this leg is 530mm not 602mm
  Move 2: drive 530mm
    STOPPED after 640mm of 530mm asked (cut at 389, hunted+carried 251)

The clamp did its job and asked for 530mm. The drive then delivered 640mm,
and the log says why: hunted+carried. Whenever stop_when_clear_of is set,
drive()'s hard_max is distance * 2.0 so the clearance hunt may extend the
leg looking for a spot where the obstacle has gone abeam - which is right on
a detour leg, and wrong on the last leg into the zone, where the distance is
the entire point. The rover finished 172mm from M2 instead of 312mm.

no_hunt already exists for exactly this and is set when leg 2 drives the
dogleg's validated second leg. It was not set here because that path did not
run this time, so the clamp was computed and then quietly overridden by a
hunt that is allowed to double the leg.

Any leg whose length has been set BY the standoff clamp now turns the hunt
off. The clamp only fires on a docking leg with the zone ahead, so this
changes nothing about detour legs, which still hunt exactly as before.

drive() is accurate when it is not hunting - the file already records
run-092 putting 590mm on a 599mm request - so with the clamp aiming at
ZONE_ARRIVE_MM + ZONE_ARRIVE_SLACK_MM the rover should finish at or just
past the 312mm asked for.
"""
import ast
import shutil
import sys

PATH = "route_mission.py"

OLD = ('''                    print("    the vase is %.0fmm away and the stop is "
                          "%.0fmm from it (+%.0fmm for coast), so this "
                          "leg is %.0fmm not %.0fmm"
                          % (_dv, ZONE_ARRIVE_MM, ZONE_ARRIVE_SLACK_MM,
                             max(40.0, _room), seg))
                    seg = max(40.0, _room)''')

NEW = ('''                    print("    the vase is %.0fmm away and the stop is "
                          "%.0fmm from it (+%.0fmm for coast), so this "
                          "leg is %.0fmm not %.0fmm"
                          % (_dv, ZONE_ARRIVE_MM, ZONE_ARRIVE_SLACK_MM,
                             max(40.0, _room), seg))
                    seg = max(40.0, _room)
                    # AND NO HUNT ON IT. With stop_when_clear_of set,
                    # drive()'s hard_max is distance * 2.0 and the clearance
                    # hunt may extend the leg - run-175 asked 530mm and
                    # delivered 640mm, "hunted+carried 251", finishing 172mm
                    # from M2 instead of 312mm. Hunting for a spot where the
                    # obstacle goes abeam is right on a detour leg and wrong
                    # on the last leg into the zone, where the distance IS
                    # the point. Only ever set on a docking leg the clamp
                    # actually shortened, so detour legs are untouched.
                    if not no_hunt:
                        print("    and no clearance hunt on it - this leg's "
                              "length is the standoff, not a suggestion")
                    no_hunt = True''')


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
    shutil.copy(PATH, PATH + ".bak.nohunt-20260904")
    open(PATH, "w").write(src)
    print("patched: a standoff-clamped leg cannot be extended by the hunt")
    return 0


if __name__ == "__main__":
    sys.exit(main())
