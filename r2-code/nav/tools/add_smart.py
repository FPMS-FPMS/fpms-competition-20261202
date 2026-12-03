#!/usr/bin/env python3
"""Fix the crash, then make the route choice an explicit trade-off.

1) CRASH: core_navigate used `_m.hypot`. `_m` is `math` aliased INSIDE
   _p5_navdrive; core_navigate is module level, where that name does not
   exist. Every mission died with "name '_m' is not defined" the moment it
   tried to navigate. phase6 imports `math` at module level, so use that.

2) INTELLIGENCE: "fewest legs" was a hard rule, so a two-leg route was taken
   even when a three-leg route was far shorter. That is not smart, it is just
   a different prejudice. Score every candidate route the same way:

       score = length + TURN_COST_MM * legs

   A turn genuinely costs on this chassis - the body arcs about a point ~143mm
   to one side rather than turning in place, so each one displaces the rover
   and buys a re-aim. TURN_COST_MM prices that. At 180mm the planner will
   accept up to 180mm of extra driving to avoid a turn, and will take an extra
   turn when it saves more than that. The trade-off is now stated in one
   number instead of hidden in the order the tiers are tried.

3) Keepout inflation was the operator's radius PLUS the full obstacle
   clearance (robot radius + 40mm uncertainty margin). But an operator-drawn
   keepout is not a measurement - its radius already IS the margin. Stacking a
   measurement margin on top of it swings the route wider than it needs to be.
   Keepouts now inflate by the robot radius plus 25mm; LiDAR returns, which
   really are uncertain, keep the full 155mm.
"""
import io

CORE = "tools/fpms_core.py"
BLOCK = "tools/core_block.py"


def fix_block():
    s = io.open(BLOCK, encoding="utf-8").read()
    n = s.count("_m.")
    if n == 0:
        print("core_block: already fixed")
        return
    s = s.replace("_m.hypot", "math.hypot").replace("_m.degrees", "math.degrees")
    s = s.replace("_m.radians", "math.radians")
    left = s.count("_m.")
    if left:
        raise SystemExit("core_block: %d _m. references remain" % left)
    io.open(BLOCK, "w", encoding="utf-8").write(s)
    print("core_block: fixed %d undefined _m references -> math" % n)


def fix_core():
    s = io.open(CORE, encoding="utf-8").read()
    if "TURN_COST_MM" in s:
        print("fpms_core: already has the cost model")
        return

    # -- keepouts inflate by robot radius + 25, not the full measurement margin
    old_k = """        for (kx, ky, kr) in self.keepouts:
            self._disc(kx, ky, float(kr) + OBST_CLEAR_MM + extra_clear_mm)"""
    new_k = """        for (kx, ky, kr) in self.keepouts:
            # An operator-drawn keepout is not a measurement - its radius
            # already IS the margin. Stacking the LiDAR uncertainty margin on
            # top of it only swings the route wider than it needs to be.
            self._disc(kx, ky, float(kr) + KEEPOUT_CLEAR_MM + extra_clear_mm)"""
    assert s.count(old_k) == 1, "keepout inflation anchor"
    s = s.replace(old_k, new_k, 1)

    old_c = "GOAL_TOL_MM = 60.0"
    new_c = """KEEPOUT_CLEAR_MM = ROBOT_RADIUS + 25.0  # operator-drawn: radius is the margin
TURN_COST_MM = 180.0    # what one turn is worth in extra driving. This chassis
                        # arcs ~143mm while turning instead of rotating in
                        # place, so a turn costs real displacement and a
                        # re-aim. Raise it to prefer straighter routes, lower
                        # it to prefer shorter ones.
GOAL_TOL_MM = 60.0"""
    assert s.count(old_c) == 1, "constant anchor"
    s = s.replace(old_c, new_c, 1)

    # -- score every candidate instead of taking the first tier that works
    old_p = """    # FEWEST LEGS FIRST. Every leg costs a turn, and a turn on this chassis
    # arcs the body sideways, so leg count is the thing worth minimising.
    _gw = cm.world(*gc)
    _sw = (pose[0], pose[1]) if start_free else cm.world(*sc)
    _legs, _lnote = plan_min_legs(cm, _sw, _gw)
    if _legs is None:
        _legs, _lnote = plan_three_legs(cm, _sw, _gw)
    if _legs is not None:"""
    new_p = """    # SCORE EVERY CANDIDATE. Not "fewest legs wins" - that is just a different
    # prejudice. score = length + TURN_COST_MM * legs, so an extra turn has to
    # pay for itself in saved distance.
    _gw = cm.world(*gc)
    _sw = (pose[0], pose[1]) if start_free else cm.world(*sc)
    _cands = []
    _a, _an = plan_min_legs(cm, _sw, _gw)
    if _a is not None:
        _cands.append((_a, _an))
    _b, _bn = plan_three_legs(cm, _sw, _gw)
    if _b is not None and (_a is None or len(_b) > len(_a)):
        _cands.append((_b, _bn))
    _best = None
    for (_pp, _nn) in _cands:
        _lg = len(_pp) - 1
        _sc2 = path_cost(_pp) + TURN_COST_MM * _lg
        if _best is None or _sc2 < _best[0]:
            _best = (_sc2, _pp, _nn, _lg)
    if _best is not None:
        _legs, _lnote = _best[1], "%s [score %.0f = %.0fmm + %d turn(s)]" % (
            _best[2], _best[0], path_cost(_best[1]), _best[3])
    else:
        _legs, _lnote = None, ""
    if _legs is not None:"""
    assert s.count(old_p) == 1, "planner tier anchor"
    s = s.replace(old_p, new_p, 1)

    io.open(CORE, "w", encoding="utf-8").write(s)
    import ast
    ast.parse(s)
    print("fpms_core: cost model + keepout inflation, syntax OK")


if __name__ == "__main__":
    fix_block()
    fix_core()
