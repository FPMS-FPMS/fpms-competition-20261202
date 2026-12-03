#!/usr/bin/env python3
"""Lock-and-creep may not run on a DRIVING leg. Dock pass only.

Correlation across every run today, and it is 4 for 4 both ways:

  run-164  leg 1 LOCK      failed
  run-176  leg 1 NO LOCK   SPRAYED
  run-177  leg 1 NO LOCK   SPRAYED
  run-178  leg 1 NO LOCK   SPRAYED
  run-179  leg 1 NO LOCK   SPRAYED
  run-182  leg 1 LOCK      failed
  run-183  leg 1 LOCK      failed

Every run that scraped a LiDAR lock on M2 from the start box failed. Every
run that did not, sprayed. This is not something introduced today - it is in
the build the operator called perfect and in every build before it. It fires
only when the LiDAR happens to lock from HOME, which is a coin flip on 3-6
returns off a vase at the edge of the beam plane at 1.1m, and that coin flip
is the whole session's inconsistency.

run-183, from HOME, off THREE returns:

  candidate: +1.0 deg, 1110mm, 39mm wide, 3 returns
  M2 is lockable - taking the closed-loop lock instead of another planner turn
  creeping in slowly... approach TIMEOUT on M2
  leg 2: approach LOST M2 for 13 cycles - stopping where it is
  leg 3: NO LOCK ... the 2 driving legs are used up

The creep cannot hold the vase at that range, and because the block ends in
`continue` each attempt spends a DRIVING leg: 276mm on leg 1, then 25mm on
leg 2. Both gone, having crawled straight up the middle and never reached
the dogleg the planner had already solved.

The existing guard only covered leg 2+, because it keys on
_dogleg_standoff, which does not exist yet on leg 1 - exactly the case that
keeps failing. The gate is now the plain thing it should always have been:
the lock runs on the DOCK PASS only, when the driving legs are done and
there is nothing left to spend. The dogleg route is the proven path and a
3-return lock does not get to preempt it.

Nothing else changes. Lock-and-creep still owns the docking approach, which
is what the operator asked for on 2026-09-03.
"""
import ast
import shutil
import sys

PATH = "route_mission.py"

OLD = ('''        _dogleg_pending = (_dogleg_standoff is not None
                           and leg <= MAX_LEGS)
        if _dogleg_pending and dock and not clear:
            print("  holding the validated dogleg leg - not handing "
                  "this leg to a node lock that may not hold")
        if dock and not clear and not _dogleg_pending:''')

NEW = ('''        # DOCK PASS ONLY. Keying this on _dogleg_standoff only ever
        # covered leg 2+, because the standoff does not exist yet on leg 1 -
        # and leg 1 is exactly where it keeps failing. Measured over every
        # run today: 4 runs took a lock from the start box and all 4 failed;
        # 4 runs got no lock and all 4 sprayed. A lock off 3 returns at
        # 1.1m does not get to preempt a dogleg the planner has solved and
        # validated. The block ends in `continue`, so every failed attempt
        # spends a DRIVING leg - run-183 spent both on 276mm and 25mm.
        _driving_leg = leg <= MAX_LEGS
        if _driving_leg and dock and not clear:
            print("  driving leg %d of %d - not handing it to a node lock "
                  "that may not hold; lock-and-creep runs on the dock pass"
                  % (leg, MAX_LEGS))
        if dock and not clear and not _driving_leg:''')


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
    shutil.copy(PATH, PATH + ".bak.gate-20260904")
    open(PATH, "w").write(src)
    print("patched: lock-and-creep is dock-pass only")
    return 0


if __name__ == "__main__":
    sys.exit(main())
