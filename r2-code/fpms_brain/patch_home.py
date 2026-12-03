#!/usr/bin/env python3
"""A retrace that "finished" 524mm from HOME has not got home. Plan the rest.

OPERATOR 2026-09-04, after the first complete M2: "NOW, LETS WORK ON GOING
HOME."

run-171 sprayed, then:

  first leg raised 517 -> 700mm (90cm after the spray)
     (538mm outbound x1.30)
  -- retrace 1/2: reverse 700mm along bearing +70.0
     backed out 392mm of 700mm (SAFETY FLOOR: 181mm behind)
     (522mm outbound x1.30)
  -- retrace 2/2: reverse 678mm along bearing +114.8
     backed out 0mm of 610mm (SAFETY FLOOR: 88mm behind)
  finished at arena (674, 654), 524mm from HOME

Two things compound. RETRACE_EXTRA (1.30) and POST_SPRAY_MIN_MM (700) inflate
every leg, so the retrace does not actually retrace - leg 1 was asked for
700mm against 538mm of outbound. And the retrace reverses BLIND: there is a
rear safety floor and nothing else, no costmap, no planner, no clearance
solver. The moment a leg stops short - 392mm of 700mm here - every later leg
starts from somewhere the outbound never was, and reverses from there on the
outbound's bearings. Leg 2 then found something 88mm behind and moved 0mm.

Both constants are the operator's, asked for on 2026-09-01 when the return
was UNDERSHOOTING, and the route they were tuned against no longer exists.
They are left alone here.

What is fixed is the fallback. go_to - the planner that drove the outbound
correctly, with the dogleg solver, the arena guard and validated clearance -
was only reached when retrace returned False. run-171's retrace returned
True having left the rover 524mm from HOME and 24mm from contact, so the one
piece of code that could have recovered never ran.

The rover now checks WHERE IT ACTUALLY IS after the retrace, not whether the
retrace thought it succeeded, and plans the rest of the way home whenever
that is more than HOME_ARRIVE_TOL_MM out. Driving forward under the planner
is also strictly safer than reversing: the obstacle avoidance, the corridor
check and the camera all look FORWARD.
"""
import ast
import shutil
import sys

PATH = "route_mission.py"

REPLACEMENTS = [
    (
        "RETRACE_OK_FRACTION = 0.80",

        "HOME_ARRIVE_TOL_MM = 150.0  # how close the retrace must actually leave\n"
        "                          # the rover to HOME before the mission accepts\n"
        "                          # it. run-171's retrace reported success from\n"
        "                          # 524mm out, so the planner fallback - the only\n"
        "                          # thing that could recover - never ran.\n"
        "RETRACE_OK_FRACTION = 0.80",
    ),
    (
        "            retraced = retrace(n, legs)\n"
        "            if not retraced:\n"
        "                # only if the retrace could not finish: fall back to planning\n"
        '                print("")\n'
        '                print("  retrace incomplete - planning the rest of the way")\n'
        '                go_to(n, HOME, "HOME", a.planner, dock=False)',

        "            retraced = retrace(n, legs)\n"
        "            # WHERE IS IT, not whether the retrace liked itself. run-171\n"
        "            # returned success having left the rover 524mm from HOME and\n"
        "            # 24mm from contact, so this fallback never ran. The retrace\n"
        "            # reverses blind - a rear floor and nothing else - and once a\n"
        "            # leg stops short every later leg starts from somewhere the\n"
        "            # outbound never was. go_to plans FORWARD, which is where the\n"
        "            # costmap, the clearance solver and the camera all look.\n"
        "            _hp = n.here()\n"
        "            _hd = None\n"
        "            if _hp is not None:\n"
        "                _hd = math.hypot(HOME[0] - _hp[0], HOME[1] - _hp[1])\n"
        "            if not retraced or (_hd is not None\n"
        "                                and _hd > HOME_ARRIVE_TOL_MM):\n"
        '                print("")\n'
        "                if _hd is not None:\n"
        '                    print("  the retrace %s and the rover is %.0fmm from "\n'
        '                          "HOME (want under %.0f) - planning the rest of "\n'
        '                          "the way forward"\n'
        '                          % ("finished" if retraced else "did not finish",\n'
        "                             _hd, HOME_ARRIVE_TOL_MM))\n"
        "                else:\n"
        '                    print("  retrace incomplete - planning the rest of "\n'
        '                          "the way")\n'
        '                go_to(n, HOME, "HOME", a.planner, dock=False)',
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
    shutil.copy(PATH, PATH + ".bak.home-20260904")
    open(PATH, "w").write(src)
    print("patched: the mission plans home whenever the retrace leaves it short")
    return 0


if __name__ == "__main__":
    sys.exit(main())
