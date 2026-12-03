#!/usr/bin/env python3
"""The anti-overshoot cap must not starve a burst that has to break stiction.

run-169 Turn 1 delivered +13.1 deg of +25.0 and gave up:

  burst 6: duty 42 for 0.42s ->  +3.28 deg
  burst 7: duty 42 for 0.33s ->  -0.00 deg
  burst 8: duty 50 for 0.14s ->  -0.05 deg
  burst 9: duty 50 for 0.14s ->  -0.05 deg
  the wheels are not breaking free at duty 42 after 3 dead bursts

The pack is at 11.0V, down from 12.3V at the start of the session, and that
is the first cause - it is the level run-141 failed at completely. But
bursts 8 and 9 being 0.14s is mine. The cap added in fdbd29d sizes a burst
so it cannot deliver more than remains, using the FASTEST rate either
witness claims: with 11.8 deg to go and the static 77.8 deg/s, that is
11.8/77.8 = 0.15s. On a healthy pack that is right. On a stalled one it is
the opposite of what is needed - a 0.14s pulse cannot break stiction, so the
cap kept prescribing pulses too short to move the wheels at exactly the
moment they had stopped moving, and the turn ran out of tries.

The cap now stands down while `dead` is non-zero, i.e. immediately after a
burst that did not move the rover, and comes back as soon as one does
(`dead` is reset on any good burst). Anti-overshoot is preserved wherever
the rover is actually turning - which is the only place it was ever needed,
since a stalled rover cannot overshoot anything.
"""
import ast
import shutil
import sys

PATH = "route_mission.py"

OLD = ("            _fastest = max(rate, TURN_RATE_DPS.get(duty, rate))\n"
       "            if _fastest > 0.0:\n"
       "                secs = max(TURN_MIN_BURST_S,\n"
       "                           min(secs, abs(rem) / _fastest))")

NEW = ("            _fastest = max(rate, TURN_RATE_DPS.get(duty, rate))\n"
       "            # NOT WHILE THE WHEELS ARE STALLED. This cap exists so a\n"
       "            # wrong learned rate cannot overshoot, and a stalled rover\n"
       "            # cannot overshoot anything. run-169: with 11.8 deg left it\n"
       "            # prescribed 11.8/77.8 = 0.15s at duty 50, and a pulse that\n"
       "            # short cannot break stiction on an 11.0V pack - so it kept\n"
       "            # ordering bursts too short to move the wheels exactly when\n"
       "            # they had stopped moving. `dead` resets on any good burst.\n"
       "            if _fastest > 0.0 and not dead:\n"
       "                secs = max(TURN_MIN_BURST_S,\n"
       "                           min(secs, abs(rem) / _fastest))\n"
       "            elif dead:\n"
       "                print(\"    last burst did not move the wheels - not \"\n"
       "                      \"shortening this one, a short pulse cannot break \"\n"
       "                      \"stiction\")")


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
    shutil.copy(PATH, PATH + ".bak.stiction-20260904")
    open(PATH, "w").write(src)
    print("patched: the overshoot cap stands down while the wheels are stalled")
    return 0


if __name__ == "__main__":
    sys.exit(main())
