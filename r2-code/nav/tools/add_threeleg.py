#!/usr/bin/env python3
"""Add a 3-leg tier between the exact 2-leg search and the A* fallback.

Without it the planner jumps from 2 legs straight to whatever A* + shortcut
happens to produce - measured at 6 legs on the hardest keepout placements.
Six turns on a chassis that arcs while it turns is a lot of accumulated
displacement for a route that two extra joints could express.

The 2-leg search is exact because it can afford to visit every free cell. Three
legs is O(n^2) in candidates, so this subsamples the grid and orders pairs
best-first with early exit - not provably optimal, but it only ever runs when
the exact search has already failed, and anything it finds beats the A*
fallback on leg count.
"""
import io

P = "tools/fpms_core.py"

HELPER = '''
def plan_three_legs(cm, start, goal, stride=3, max_probe=20000):
    """Best-effort 3-leg route, used only when no 1- or 2-leg route exists.

    Subsampled and best-first with early exit: not provably optimal like the
    2-leg search, but it runs only after that has failed and it beats letting
    A* return a six-turn path.
    """
    pts = []
    for gy in range(0, cm.NY, stride):
        for gx in range(0, cm.NX, stride):
            if not cm.occ[cm._idx(gx, gy)]:
                pts.append(cm.world(gx, gy))
    if not pts:
        return None, "no free space to route through"
    # only joints reachable from the ends are worth pairing
    from_s = [p for p in pts if cm.seg_free(start, p)]
    to_g = [p for p in pts if cm.seg_free(p, goal)]
    if not from_s or not to_g:
        return None, "no three-leg route exists"
    pairs = []
    for a in from_s:
        da = math.hypot(a[0] - start[0], a[1] - start[1])
        for b in to_g:
            d = da + math.hypot(b[0] - a[0], b[1] - a[1]) + \\
                math.hypot(goal[0] - b[0], goal[1] - b[1])
            pairs.append((d, a, b))
    pairs.sort()
    for k, (d, a, b) in enumerate(pairs):
        if k >= max_probe:
            break
        if cm.seg_free(a, b):
            return [start, a, b, goal], "3 legs, %.0fmm" % d
    return None, "no three-leg route exists"

'''

OLD = '''    _legs, _lnote = plan_min_legs(cm, _sw, _gw)
    if _legs is not None:'''

NEW = '''    _legs, _lnote = plan_min_legs(cm, _sw, _gw)
    if _legs is None:
        _legs, _lnote = plan_three_legs(cm, _sw, _gw)
    if _legs is not None:'''


def main():
    s = io.open(P, encoding="utf-8").read()
    if "plan_three_legs" in s:
        print("already present")
        return 0
    if s.count(OLD) != 1 or s.count("\ndef plan(pose") != 1:
        print("FAIL: anchors (%d, %d)" % (s.count(OLD), s.count("\ndef plan(pose")))
        return 1
    s = s.replace("\ndef plan(pose", HELPER + "\ndef plan(pose", 1)
    s = s.replace(OLD, NEW, 1)
    io.open(P, "w", encoding="utf-8").write(s)
    import ast
    ast.parse(s)
    print("plan_three_legs added, syntax OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
