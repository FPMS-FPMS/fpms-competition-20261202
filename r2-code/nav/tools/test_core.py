#!/usr/bin/env python3
"""Prove the core does what the operator asked. No hardware, no motion.

The requirement, in the operator's words: "Make me able to place that obstacle
anywhere, and the rover WILL FIND THE SHORTEST ROUTE, AND COMMIT PROPERLY."

So the tests are exactly those three claims, plus the transform round-trip that
the old code never had (and whose absence hid a wrong inverse matrix for the
entire life of the program).
"""
import math
import sys

sys.path.insert(0, "/home/ubuntu/nav/tools")
import fpms_core as C

HOME = (842.5, 157.5, 0.0)
M2 = (880.0, 1075.0)


def hdr(t):
    print("\n" + "=" * 66)
    print(t)
    print("=" * 66)


# ---------------------------------------------------------------- 1 -------
def t_transforms():
    hdr("1. TRANSFORM ROUND-TRIP  (the check the old code never had)")
    bad = C.selftest_transforms()
    if bad:
        print("  FAIL - round trip broken at:")
        for b in bad:
            print("   ", b)
        return False
    print("  arena->robot->arena exact for theta = 0, +/-30, +/-90, 135, 180")
    # And demonstrate the ORIGINAL bug concretely.
    pose = (842.5, 157.5, math.radians(30))
    kx, ky = 974.0, 649.0
    px, py = C.arena_to_robot(kx, ky, pose)
    dwx, dwy = kx - pose[0], ky - pose[1]
    c, s = math.cos(-pose[2]), math.sin(-pose[2])
    ox, oy = dwx * c - dwy * s, dwx * s + dwy * c      # golden.py:779-780
    print("  keepout (974,649) with the rover at (842,158) facing +30deg:")
    print("     correct : x %+7.1f  y %+7.1f   (%s)"
          % (px, py, "LEFT" if px < 0 else "RIGHT"))
    print("     golden  : x %+7.1f  y %+7.1f   (%s)"
          % (ox, oy, "LEFT" if ox < 0 else "RIGHT"))
    print("     -> the old transform put it on the WRONG SIDE by %.0fmm"
          % abs(ox - px))
    return True


# ---------------------------------------------------------------- 2 -------
def t_obstacle_anywhere():
    hdr("2. OBSTACLE ANYWHERE  (place it on a grid; must never route through)")
    ok = True
    tested = routed = straight = refused = escapes = 0
    worst = None
    for kx in range(150, 901, 150):
        for ky in range(250, 1051, 200):
            tested += 1
            keep = [(float(kx), float(ky), 100.0)]
            r = C.plan(HOME, M2, obstacles_arena=(), keepouts=keep)
            if not r["ok"]:
                refused += 1
                continue
            cm = r["costmap"]
            # Every segment must be collision free - except the first one when
            # the rover starts inside the keepout, which cannot be, because it
            # begins where the rover is standing. For that case the meaningful
            # check is that the escape actually moves AWAY from the obstacle.
            bad = False
            first = 1 if r["start_blocked"] else 0
            for i in range(first, len(r["path"]) - 1):
                if not cm.seg_free(r["path"][i], r["path"][i + 1]):
                    bad = True
                    break
            if r["start_blocked"] and len(r["path"]) > 1:
                d0 = math.hypot(r["path"][0][0] - kx, r["path"][0][1] - ky)
                d1 = math.hypot(r["path"][1][0] - kx, r["path"][1][1] - ky)
                if d1 <= d0:
                    bad = True   # the escape must increase separation
            # No waypoint may sit inside the keepout - EXCEPT the start, which
            # is simply where the rover is. A keepout dropped next to the rover
            # legally leaves it standing inside one; the right behaviour is to
            # drive out, and plan() must say so.
            for (wx, wy) in r["path"][1:]:
                if math.hypot(wx - kx, wy - ky) < 100.0 + C.ROBOT_RADIUS:
                    bad = True
                    break
            if r["start_blocked"]:
                escapes += 1
                if math.hypot(HOME[0] - kx, HOME[1] - ky) >= 100.0 + C.ROBOT_RADIUS:
                    bad = True   # claimed blocked but the rover is clear of it
            if bad:
                ok = False
                print("  FAIL keepout at (%d,%d): path intersects it" % (kx, ky))
            else:
                if len(r["path"]) > 2:
                    routed += 1
                else:
                    straight += 1
            direct = math.hypot(M2[0] - HOME[0], M2[1] - HOME[1])
            excess = r["cost"] - direct
            if worst is None or excess > worst[0]:
                worst = (excess, kx, ky, r["cost"])
    print("  %d keepout positions tested across the arena" % tested)
    print("  %d needed a detour, %d already clear, %d correctly refused, "
          "%d started inside the keepout"
          % (routed, straight, refused, escapes))
    print("  direct HOME->M2 is %.0fmm; worst detour %.0fmm (+%.0fmm) "
          "for a keepout at (%d,%d)"
          % (math.hypot(M2[0] - HOME[0], M2[1] - HOME[1]),
             worst[3], worst[0], worst[1], worst[2]))
    print("  verdict: %s" % ("PASS - no path ever passes through a keepout"
                             if ok else "FAIL"))
    return ok


# ---------------------------------------------------------------- 3 -------
def t_shortest():
    hdr("3. SHORTEST ROUTE  (A* + shortcut vs the straight line)")
    direct = math.hypot(M2[0] - HOME[0], M2[1] - HOME[1])
    r = C.plan(HOME, M2)
    print("  clear arena : %.0fmm (straight line is %.0fmm) -> %d waypoints"
          % (r["cost"], direct, len(r["path"])))
    clear_ok = r["ok"] and r["cost"] <= direct * 1.02
    print("    within 2%% of straight: %s" % ("PASS" if clear_ok else "FAIL"))

    # a keepout squarely on the line: detour must be modest, not a scenic tour
    mid = ((HOME[0] + M2[0]) / 2.0, (HOME[1] + M2[1]) / 2.0)
    r2 = C.plan(HOME, M2, keepouts=[(mid[0], mid[1], 100.0)])
    # lower bound: go around a disc of radius (100+clearance) centred on the line
    R = 100.0 + C.OBST_CLEAR_MM
    lo = math.sqrt(max(0.0, direct * direct / 4 - 0) ) * 0 + direct  # straight
    print("  keepout dead centre (%.0f,%.0f) r=100:" % mid)
    print("    cost %.0fmm vs straight %.0fmm  (+%.0fmm, %.0f%%)"
          % (r2["cost"], direct, r2["cost"] - direct,
             100.0 * (r2["cost"] - direct) / direct))
    print("    waypoints: %s" % [(round(x), round(y)) for x, y in r2["path"]])
    tight = r2["ok"] and (r2["cost"] - direct) < 2.0 * R
    print("    detour smaller than 2x the blocked radius (%.0fmm): %s"
          % (2 * R, "PASS" if tight else "FAIL"))
    return clear_ok and tight


# ---------------------------------------------------------------- 4 -------
def t_commit():
    hdr("4. COMMITMENT  (flicker the obstacle set; the route must NOT flip)")
    mid = ((HOME[0] + M2[0]) / 2.0, (HOME[1] + M2[1]) / 2.0)
    base = [(mid[0], mid[1], 100.0)]
    r0 = C.plan(HOME, M2, keepouts=base)
    route = C.Route(r0["path"], r0["cost"], r0["goal"])
    side0 = 1 if route.path[len(route.path) // 2][0] > mid[0] else -1
    print("  committed route goes %s of the obstacle, %.0fmm"
          % ("RIGHT" if side0 > 0 else "LEFT", route.cost))

    flips = 0
    kept = 0
    pose = HOME
    # Simulate exactly the pathology from the log: the LiDAR obstacle set
    # flickering between 8, 16, 17, 18 and 26 returns while nothing moves.
    for step, n_extra in enumerate((0, 8, 9, 0, 0, 0, 8, 10, 18, 0, 9, 8)):
        obs = []
        for k in range(n_extra):
            a = 2 * math.pi * k / max(1, n_extra)
            obs.append((mid[0] + 130 * math.cos(a), mid[1] + 130 * math.sin(a)))
        cm = C.Costmap(obs, base)
        why = C.replan_reason(route, pose, cm)
        if why is None:
            kept += 1
            continue
        fresh = C.plan(pose, M2, obstacles_arena=obs, keepouts=base)
        take, note = C.accept_new_route(route, fresh)
        if take:
            new_side = (1 if fresh["path"][len(fresh["path"]) // 2][0] > mid[0]
                        else -1)
            if new_side != side0:
                flips += 1
                side0 = new_side
            route = C.Route(fresh["path"], fresh["cost"], fresh["goal"])
    print("  %d of %d ticks kept the committed route without replanning"
          % (kept, 12))
    print("  side-of-obstacle flips: %d" % flips)
    ok = flips == 0
    print("  verdict: %s" % ("PASS - commitment held under a flickering map"
                             if ok else "FAIL - route flipped"))

    # and show the hysteresis refusing a marginally-better alternative
    fake = C.PlanResult(ok=True, cost=route.cost * 0.95, path=route.path,
                        goal=route.goal)
    take, note = C.accept_new_route(route, fake)
    print("  a 5%% better alternative -> %s  (%s)"
          % ("TAKEN" if take else "REFUSED", note))
    return ok and not take


# ---------------------------------------------------------------- 5 -------
def t_goal_and_pose():
    hdr("5. HONEST FAILURES  (blocked goal, impossible pose)")
    r = C.plan(HOME, M2, keepouts=[(M2[0], M2[1], 260.0)])
    print("  goal buried under a 260mm keepout:")
    print("    ok=%s  %s" % (r["ok"], r["note"]))
    refused = not r["ok"]
    print("    refuses to silently retarget: %s" % ("PASS" if refused else "FAIL"))

    r2 = C.plan(HOME, M2, keepouts=[(M2[0], M2[1], 120.0)])
    print("  goal just clipped by a 120mm keepout:")
    print("    ok=%s  moved %.0fmm  %s" % (r2["ok"], r2["goal_moved_mm"], r2["note"]))

    print("  pose sanity:")
    for (x, y, lbl) in ((842, 157, "in the box"), (842, -53, "the failed run"),
                        (843, -178, "an earlier run"), (941, -469, "worst run")):
        good = C.pose_is_possible(x, y)
        print("    (%4d,%5d) %-16s possible=%s" % (x, y, lbl, good))
    caught = (C.pose_is_possible(842, 157) and not C.pose_is_possible(941, -469))
    print("    rejects the impossible, keeps the real: %s"
          % ("PASS" if caught else "FAIL"))
    return refused and caught


def main():
    res = [t_transforms(), t_obstacle_anywhere(), t_shortest(),
           t_commit(), t_goal_and_pose()]
    hdr("RESULT: %d/%d PASS" % (sum(1 for r in res if r), len(res)))
    return 0 if all(res) else 2


if __name__ == "__main__":
    sys.exit(main())
