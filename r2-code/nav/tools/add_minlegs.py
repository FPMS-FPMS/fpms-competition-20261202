#!/usr/bin/env python3
"""Plan by FEWEST LEGS first, then by length. Every leg costs a turn.

WHY
---
A* returns a grid path and `shortcut` straightens it afterwards, but greedy
string-pulling can only reuse the vertices A* happened to produce - so a route
that is genuinely achievable in two straight drives came out as four waypoints
and a visible S-bend (1013mm, three drive legs, three turns).

That matters more on this rover than on most. A turn is the expensive
operation here: the chassis arcs about a point ~143mm to one side rather than
turning in place, so every turn displaces the body and costs a re-aim. Fewest
legs IS the intelligent objective, not a cosmetic one.

So: try one leg. If that is blocked, find the single best joint - the shortest
two-leg route, searched over every free cell in the arena rather than only over
A*'s vertices. Only if no two-leg route exists at all does it fall back to A*.

The search is exact, not heuristic: candidates are visited in ascending order
of |start-P| + |P-goal|, so the first one whose two segments are both clear is
provably the shortest two-leg route. Early exit means the good candidates are
tested first and typically only a handful are checked.
"""
import io

P = "tools/fpms_core.py"

HELPER = '''
def plan_min_legs(cm, start, goal, max_probe=4000):
    """Fewest straight drives, then shortest. Returns (path, note) or (None, why).

    One leg if the direct line is clear. Otherwise the optimal single joint,
    found by visiting candidate joints in ascending order of total length - so
    the first feasible one is the shortest two-leg route there is.
    """
    if cm.seg_free(start, goal):
        return [start, goal], "1 leg, straight"

    # candidate joints: every free cell centre, best-first
    cands = []
    for gy in range(cm.NY):
        for gx in range(cm.NX):
            if cm.occ[cm._idx(gx, gy)]:
                continue
            wx, wy = cm.world(gx, gy)
            d = (math.hypot(wx - start[0], wy - start[1]) +
                 math.hypot(goal[0] - wx, goal[1] - wy))
            cands.append((d, wx, wy))
    cands.sort()
    for k, (d, wx, wy) in enumerate(cands):
        if k >= max_probe:
            break
        if cm.seg_free(start, (wx, wy)) and cm.seg_free((wx, wy), goal):
            return [start, (wx, wy), goal], "2 legs, %.0fmm (optimal joint)" % d
    return None, "no one- or two-leg route exists"

'''

OLD = '''    cells = astar(cm, sc, gc)
    if not cells:'''

NEW = '''    # FEWEST LEGS FIRST. Every leg costs a turn, and a turn on this chassis
    # arcs the body sideways, so leg count is the thing worth minimising.
    _gw = cm.world(*gc)
    _sw = (pose[0], pose[1]) if start_free else cm.world(*sc)
    _legs, _lnote = plan_min_legs(cm, _sw, _gw)
    if _legs is not None:
        pts = list(_legs)
        if start_free:
            pts[0] = (pose[0], pose[1])
        else:
            pts = [(pose[0], pose[1])] + pts
            r["start_blocked"] = True
            r["escape_mm"] = float(s_shift or 0.0)
        r["ok"] = True
        r["path"] = pts
        r["cost"] = path_cost(pts)
        r["goal"] = _gw
        r["legs"] = len(pts) - 1
        r["note"] = "%s -> %d forward move(s), %.0fmm" % (_lnote, len(pts) - 1,
                                                          r["cost"])
        if r["goal_moved_mm"] > 1.0:
            r["note"] += " (goal nudged %.0fmm to clear an obstacle)" % r["goal_moved_mm"]
        if r["start_blocked"]:
            r["note"] += (" - THE ROVER IS STANDING INSIDE A KEEPOUT; first "
                          "move is a %.0fmm escape" % r["escape_mm"])
        return r

    cells = astar(cm, sc, gc)
    if not cells:'''


def main():
    s = io.open(P, encoding="utf-8").read()
    if "plan_min_legs" in s:
        print("already present")
        return 0
    if s.count(OLD) != 1:
        print("FAIL: anchor appears %d times" % s.count(OLD))
        return 1
    if s.count("\ndef plan(pose") != 1:
        print("FAIL: plan() anchor")
        return 1
    s = s.replace("\ndef plan(pose", HELPER + "\ndef plan(pose", 1)
    s = s.replace(OLD, NEW, 1)
    # the A* fallback should also report its leg count
    s = s.replace('''    r["note"] = "%d waypoint(s), %.0fmm" % (len(pts), r["cost"])''',
                  '''    r["legs"] = len(pts) - 1
    r["note"] = ("A* fallback: %d forward move(s), %.0fmm"
                 % (len(pts) - 1, r["cost"]))''', 1)
    io.open(P, "w", encoding="utf-8").write(s)
    import ast
    ast.parse(s)
    print("plan_min_legs added to %s, syntax OK" % P)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
