# GOLDEN — the M2 build that works. Do not edit anything in here.

These are byte-for-byte copies of `route_mission.py` and `fpms_route.py` as
they stood at git tag **ROUTE-WORKS-20260826**, the build the operator
confirmed with "it actually worked" — out via a 45 degree detour, sprayed at
the zone, reversed home, finished square.

    route_mission.py   md5 aa16d2c141779c5248cbd886e3e0833d
    fpms_route.py      md5 7bd6588f62df5375101defc9986ca776

## Restore it, three ways, any of which is enough

    cp ~/fpms_brain/GOLDEN/*.py ~/fpms_brain/          # simplest
    git checkout ROUTE-WORKS-20260826 -- fpms_brain/route_mission.py fpms_brain/fpms_route.py
    git show ROUTE-WORKS-20260826:fpms_brain/route_mission.py > route_mission.py

## Then check you actually got it

    md5sum route_mission.py fpms_route.py     # must match the two above
    python3 test_route.py && python3 test_costmap.py && python3 test_widen.py

## Why a plain copy as well as a git tag

A tag is only as safe as the repository. A checkout to the wrong path, a reset,
or a stray `git clean` all lose it, and every one of those has been one keystroke
away today. This directory survives all of them, and `cp` needs nobody to
remember the tag name or that the repo root is `~` and not `~/fpms_brain`.

## What is in this build

Nav2's Theta* plans the route; execution is discrete turn/drive legs measured
by LiDAR scan matching. First turn widened to a real 45 degree detour. The
return REVERSES back along the recorded outbound legs rather than turning
round, and it finishes squared onto arena +Y so the next re-anchor is honest.

## What is NOT in it, and was tried afterwards

Each of these was measured, committed, and then rolled back because the run
regressed. They are in the git history if they are ever wanted again:

  - active braking (plugging the motors)      055b431
  - a 170mm stand-off at the node             22e70ee
  - detour leg sized by lateral clearance     9814ccb
  - back off when a leg stops touching        9814ccb
  - Nav2 DriveOnHeading for straight legs     4bec748

The DriveOnHeading work is worth a second look one day: in run-007 it drove
335mm by pose against 330mm asked and landed 24mm from HOME, the best straight
line accuracy of the day. It was not what failed that run — the reverse leg was
blocked and the fallback planner then needed a 150 degree turn.
