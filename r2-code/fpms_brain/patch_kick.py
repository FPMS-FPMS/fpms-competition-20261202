#!/usr/bin/env python3
"""A stalled wheel needs a LONGER pulse, not merely an un-shortened one.

run-173 Turn 1 stalled and never recovered:

  burst 5: duty 36 for 0.40s ->  +0.02 deg
  last burst did not move the wheels - not shortening this one...
  burst 6: duty 36 for 0.41s ->  -0.05 deg
  last burst did not move the wheels - not shortening this one...
  burst 7: duty 42 for 0.40s ->  +0.11 deg
  last burst did not move the wheels - not shortening this one...
  burst 8: duty 50 for 0.14s ->  +0.02 deg

My previous fix only stopped the anti-overshoot cap from SHORTENING the
recovery burst. It did nothing about the base sizing, secs = aim / rate,
which at duty 50 with 16 deg left gives 9.7/77.8 = 0.125s - clamped up to
TURN_MIN_BURST_S and no further. So the very burst that raising the duty
floor to 50 was meant to deliver arrived as a 0.14s flick: the highest duty
the code has, for the shortest time it allows, at the exact moment the
wheels had stopped moving. The duty ladder was climbing while the pulse was
collapsing.

A stalled burst is now given TURN_STICTION_BURST_S regardless of what aim
implies, because aim is a statement about how far there is to go and
stiction is a statement about the floor and the battery - they are unrelated
quantities and only one of them is being solved for. Overshoot is not a risk
here by construction: the wheels are not turning at all.

Bounded by TURN_MAX_BURST_S like every other burst, and it only applies
while `dead` is non-zero, which any burst that moves the rover resets.
"""
import ast
import shutil
import sys

PATH = "route_mission.py"

REPLACEMENTS = [
    (
        "TURN_MAX_BURST_S = 1.4",

        "TURN_STICTION_BURST_S = 0.55  # a burst that follows a DEAD one is sized\n"
        "                          # by this, not by aim/rate. run-173 climbed the\n"
        "                          # duty ladder to 50 while aim/rate collapsed the\n"
        "                          # pulse to 0.14s - the strongest duty for the\n"
        "                          # shortest time allowed, exactly when the wheels\n"
        "                          # had stopped. Overshoot is not a risk when\n"
        "                          # nothing is turning.\n"
        "TURN_MAX_BURST_S = 1.4",
    ),
    (
        "            elif dead:\n"
        "                print(\"    last burst did not move the wheels - not \"\n"
        "                      \"shortening this one, a short pulse cannot break \"\n"
        "                      \"stiction\")",

        "            elif dead:\n"
        "                # LENGTHEN it, do not merely leave it alone. aim/rate had\n"
        "                # already collapsed run-173's recovery burst to 0.14s at\n"
        "                # duty 50 before the cap was ever consulted.\n"
        "                _kick = min(TURN_MAX_BURST_S, TURN_STICTION_BURST_S)\n"
        "                if secs < _kick:\n"
        "                    print(\"    last burst did not move the wheels - \"\n"
        "                          \"%.2fs -> %.2fs to break stiction\"\n"
        "                          % (secs, _kick))\n"
        "                    secs = _kick\n"
        "                else:\n"
        "                    print(\"    last burst did not move the wheels - \"\n"
        "                          \"keeping the full %.2fs\" % secs)",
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
    shutil.copy(PATH, PATH + ".bak.kick-20260904")
    open(PATH, "w").write(src)
    print("patched: a burst after a dead one gets a real stiction-breaking length")
    return 0


if __name__ == "__main__":
    sys.exit(main())
