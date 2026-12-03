#!/usr/bin/env python3
"""Drive the A* route from the existing dashboard. One flag, one branch.

WHAT THIS DOES
--------------
phase6 ALREADY plans an A* route on every mission and already draws it on the
dashboard - plan_route() is called at ~3171 and ~3189 and its output goes into
S["route_path"], which is what the map overlay and the "PLAN M2 (no drive)"
button show. It is simply never fed to the driver.

It also already contains the replanning navigator: _autonav (~2444) does
sense -> plan -> take ONE step -> repeat, re-aiming after every turn, with an
adaptive stride (400mm when the line is clear, 150mm while avoiding). The
header comment above it records why that shape matters: planning once and then
dead-reckoning meant anything seen after planning was ignored, and every turn
error compounded into all later segments.

_autonav is unreachable at runtime because of two flags:
    SIMPLE_ROUTE  = True   (module level, ~5020) -> _simple_out / _simple_home
    DIAMOND_ROUTE = True   (LOCAL to _p5_navdrive, ~2524) -> _diamond
So setting SIMPLE_ROUTE=False alone would land on the diamond, not on A*.

Rather than flip two flags in two scopes, this adds ONE module-level flag that
short-circuits the dispatch, so the change is in a single place and setting it
back to False restores the current behaviour exactly.

WHY HOME GOES THROUGH A* TOO
----------------------------
With SIMPLE_ROUTE=False the "home" branch calls _return_home(), a geometric
two-leg reverse solved from odometry - the same replay-the-way-back shape that
put the rover 460mm out on the last run. Routing home through _autonav plans
the way back from what the rover can SEE at the time, instead of replaying
what it thinks it did on the way out.

After the route completes, control falls through to _face_and_drive(), the
existing final approach and dock. That is unchanged.

NO DASHBOARD CHANGE IS NEEDED. "PLAN M2 (no drive)" already draws this exact
route; "RUN M2" will now drive it.
"""
import difflib
import hashlib
import io
import os
import py_compile
import sys

BASE_MD5 = "96aa5b7199075420680f121fd7fb2520"
HOME = os.path.expanduser("~")
BASE = os.path.join(HOME, "INTERNATIONALS_ROVER2.py")
OUT = os.path.join(HOME, "fpms_phase6_astar.py")

# --- edit 1: the dispatch inside _p5_navdrive -----------------------------
OLD_DISPATCH = """    if target == "home":
        if SIMPLE_ROUTE:
            return _simple_home()
        return _return_home()
"""

NEW_DISPATCH = """    if ASTAR_ROUTE:
        # A* REPLANNING ROUTE. plan_route() rebuilds its obstacle set from the
        # live scan and is robot-relative (start is always (0,0)), so every
        # replan self-corrects heading drift AND picks up whatever is new.
        # This is the route the dashboard has been drawing all along - it just
        # was never driven.
        #
        # home goes through here too, deliberately. The alternative,
        # _return_home(), solves the way back geometrically from odometry, and
        # odometry is exactly what cannot be trusted: the last run finished
        # claiming a position 460mm from where the LiDAR measured it. Planning
        # the way home from what the rover can see removes that dependency.
        if not _autonav(target):
            _stp()
            return False
        event("P5 A* route done -> final approach", "k")
        return _face_and_drive(target)

    if target == "home":
        if SIMPLE_ROUTE:
            return _simple_home()
        return _return_home()
"""

# --- edit 2: the flag, next to SIMPLE_ROUTE so both are in one place -------
OLD_FLAG = "SIMPLE_ROUTE      = True    # False -> the old diamond"
NEW_FLAG = """SIMPLE_ROUTE      = True    # False -> the old diamond
# A* takes precedence over both SIMPLE_ROUTE and the (function-local)
# DIAMOND_ROUTE. Set False to restore the previous behaviour exactly.
ASTAR_ROUTE       = True    # drive the A* route the dashboard already draws"""


def main():
    src = io.open(BASE, encoding="utf-8").read()
    md5 = hashlib.md5(src.encode("utf-8")).hexdigest()
    if md5 != BASE_MD5:
        print("FAIL: base md5 is %s, expected %s - refusing" % (md5, BASE_MD5))
        return 1
    print("base verified: %s" % md5)

    for name, txt in (("dispatch", OLD_DISPATCH), ("flag", OLD_FLAG)):
        if src.count(txt) != 1:
            print("FAIL: %s anchor appears %d times, expected 1"
                  % (name, src.count(txt)))
            return 1

    out = src.replace(OLD_DISPATCH, NEW_DISPATCH, 1).replace(OLD_FLAG, NEW_FLAG, 1)
    io.open(OUT, "w", encoding="utf-8").write(out)

    try:
        py_compile.compile(OUT, doraise=True, cfile="/tmp/astarcheck.pyc")
        print("syntax check: OK")
    except py_compile.PyCompileError as e:
        print("FAIL: syntax error:\n%s" % e)
        return 1

    # Reconstruct the base by undoing exactly the two edits. Byte-for-byte.
    back = out.replace(NEW_DISPATCH, OLD_DISPATCH, 1).replace(NEW_FLAG, OLD_FLAG, 1)
    if back != src:
        print("FAIL: something outside the two edits changed")
        return 1
    print("every byte outside the two edits is identical: OK")

    # The spray fix must survive.
    if "VIA WATERD" not in out:
        print("FAIL: the spray fix is missing from the output")
        return 1
    print("spray fix present: OK")

    # ASTAR_ROUTE must be bound before app.run(), or the mission NameErrors.
    guard = "if __name__ == '__main__':"
    head = out.split(guard, 1)[0]
    if "ASTAR_ROUTE" not in head:
        print("FAIL: ASTAR_ROUTE is not defined before app.run()")
        return 1
    print("ASTAR_ROUTE bound before app.run(): OK")

    d = list(difflib.unified_diff(src.splitlines(), out.splitlines(),
                                  lineterm="", n=0))
    add = sum(1 for l in d if l.startswith("+") and not l.startswith("+++"))
    rem = sum(1 for l in d if l.startswith("-") and not l.startswith("---"))
    print("diff vs base: +%d/-%d lines" % (add, rem))
    print("wrote %s" % OUT)
    return 0


if __name__ == "__main__":
    sys.exit(main())
