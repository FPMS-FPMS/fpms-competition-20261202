# GOLDEN — the M2 build that works. Do not edit anything in here.

Byte-for-byte copies of the build that produced **run-011**, the best M2 of the
session, confirmed by the operator with "Perfect, nice!".

    route_mission.py   md5 2e88dff680fada78a32292fdf43967fb
    fpms_route.py      md5 7bd6588f62df5375101defc9986ca776
    git tag            ROUTE-BEST-20260826-run011

## What run-011 actually did

Obstacle genuinely in the corridor (bearing -11 deg, 490mm, straight ahead
blocked at 470mm), so this was the full two-turn detour, not a straight shot.

    Turn 1   +42.7 deg   (widened detour; leg sized 628 -> 354mm)
    Turn 2   -65.8 deg   asked -66.6, error 0.8 deg
    Zone     72mm from M2, sprayed, tank 94% -> 85%
    Return   reversed both legs; HOME 18mm away, top-up not needed
    Home     24mm from HOME, facing +90.4 deg

Every turn in that run landed inside 2.3 degrees, most inside 1.

## Restore it, three ways, any of which is enough

    cp ~/fpms_brain/GOLDEN/*.py ~/fpms_brain/          # simplest
    git checkout ROUTE-BEST-20260826-run011 -- fpms_brain/route_mission.py fpms_brain/fpms_route.py
    git show ROUTE-BEST-20260826-run011:fpms_brain/route_mission.py > route_mission.py

**The repo root is `~`, not `~/fpms_brain`** — that is why the git paths start
with `fpms_brain/`. Then check you got it:

    md5sum route_mission.py fpms_route.py     # must match the two above
    python3 test_route.py && python3 test_costmap.py && python3 test_widen.py

## The build before this one

`prev-ROUTE-WORKS-20260826/` holds the earlier confirmed build (`route_mission.py`
md5 `aa16d2c1`, tag `ROUTE-WORKS-20260826`) — the first one to complete a round
trip. Kept because it was explicitly protected once already; run-011's build is
strictly better on every measured number.

## Why plain copies as well as git tags

A tag is only as safe as the repository. A checkout to the wrong path, a reset,
or a stray `git clean` all lose it, and every one of those has been one keystroke
away. These files survive all of them, and `cp` needs nobody to remember a tag
name.

## What is in this build

Nav2's Theta* plans; execution is discrete turn/drive legs with every turn
measured by LiDAR scan matching between stationary scans. The first turn is
widened to a real detour and the leg is then sized by the lateral clearance it
actually needs (`lateral / sin(turn)`), which is what keeps turn 2 small. The
return REVERSES back along the recorded outbound legs rather than turning round,
tops up the last stretch if it stops short, and finishes squared onto arena +Y
so the next re-anchor is honest.
