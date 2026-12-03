#!/usr/bin/env python3
"""Pin leg 2 to the validated dogleg. The node lock may not steal it.

OPERATOR 2026-09-04, after run-164: "go" - pin leg 2 to the dogleg path.

Same code as run-160, different branch taken, and that is the whole story:

  run-160 leg 2:  NO LOCK: nothing node-shaped near the prediction
                  -> LEG 2 = the dogleg's validated second leg   -> WORKED
  run-164 leg 2:  M2 is lockable on the LiDAR right now (-41.5 deg)
                  -> taking the closed-loop lock
                  -> servo LOST M2 for 13 cycles
                  -> lock did not hold through the face-up       -> FAILED

The lock-and-creep block sits AHEAD of the dogleg override and ends in
`continue`, so when servo_face lost the vase it consumed a driving leg
having moved nowhere. Leg 3 then refused its candidate (125mm from where M2
should be, tolerance 100) and the mission was out of legs.

Whether the mission works therefore depended on whether the LiDAR happened
to get a lock from the elbow - which flips run to run on 6-7 returns off a
vase at the edge of the beam plane. That is not a decision worth leaving to
chance when the alternative, the dogleg's own second leg, has already been
validated end to end at the asked-for clearance.

The lock branch now stands down while a validated dogleg leg is still
pending. It is NOT removed: on the dock pass (leg > MAX_LEGS), and whenever
the solver produced no dogleg, it runs exactly as before. That keeps the
lock-and-creep the operator asked for on 2026-09-03 ("the second turn didnt
use lidar or camera to detect the Vase... then slowly crawl forward") for
the docking approach, where it belongs, and stops it pre-empting a leg that
was already solved.
"""
import ast
import shutil
import sys

PATH = "route_mission.py"

OLD = ("        if dock and not clear:\n"
       "            _locked = n.find_node_cluster(target, label, verbose=True)")

NEW = ("        # A PENDING VALIDATED DOGLEG LEG WINS. This block used to run\n"
       "        # first and end in `continue`, so a lock that failed its\n"
       "        # face-up burned a driving leg without moving - run-164, where\n"
       "        # the servo lost M2 for 13 cycles and the mission then ran out\n"
       "        # of legs. run-160 succeeded on identical code purely because\n"
       "        # the LiDAR got NO lock from the elbow and the dogleg leg ran.\n"
       "        # Still available for the dock pass and whenever the solver\n"
       "        # produced no dogleg, which is where lock-and-creep belongs.\n"
       "        _dogleg_pending = (_dogleg_standoff is not None\n"
       "                           and leg <= MAX_LEGS)\n"
       "        if _dogleg_pending and dock and not clear:\n"
       "            print(\"  holding the validated dogleg leg - not handing \"\n"
       "                  \"this leg to a node lock that may not hold\")\n"
       "        if dock and not clear and not _dogleg_pending:\n"
       "            _locked = n.find_node_cluster(target, label, verbose=True)")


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
    shutil.copy(PATH, PATH + ".bak.pin-20260904")
    open(PATH, "w").write(src)
    print("patched: leg 2 pinned to the validated dogleg leg")
    return 0


if __name__ == "__main__":
    sys.exit(main())
