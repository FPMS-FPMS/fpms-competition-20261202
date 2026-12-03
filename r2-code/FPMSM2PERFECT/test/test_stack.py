"""Hardware-free tests. Every one of these encodes a failure that happened.

Run: python3 -m pytest test/ -q   (or python3 test/test_stack.py)
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from fpms_rover2 import geometry as G
from fpms_rover2 import planner as P
from fpms_rover2 import safety as S
from fpms_rover2 import estimator as E


FAILS = []


def check(name, cond, detail=""):
    if cond:
        print("  ok   %s" % name)
    else:
        print("  FAIL %s  %s" % (name, detail))
        FAILS.append(name)


# --- geometry --------------------------------------------------------------
def test_geometry():
    print("geometry")
    check("body is 320 x 260", (G.BODY_LENGTH_MM, G.BODY_WIDTH_MM) == (320.0, 260.0))
    check("half-width follows the measurement", G.BODY_HALF_MM == 130.0)
    check("circumscribed radius is 239mm",
          abs(G.CIRCUMSCRIBED_MM - 239.0) < 1.0,
          "%.1f" % G.CIRCUMSCRIBED_MM)
    # THE NAV2 BUG: a 115mm circle under-modelled the body by 124mm.
    check("nav2 footprint has 4 corners", len(G.footprint_m()) == 4)
    check("footprint keeps the forward offset",
          G.footprint_m()[0][0] == 0.2 and G.footprint_m()[2][0] == -0.12)
    check("extent dead ahead is the nose", G.body_extent_mm(0.0) == 200.0)
    check("extent abeam is the flank", G.body_extent_mm(90.0) == 130.0)
    check("extent astern is the tail", G.body_extent_mm(180.0) == 120.0)
    # a 250mm return dead ahead is only 50mm of body clearance
    check("clearance is measured from the body",
          G.body_clearance_mm(0.0, 250.0) == 50.0)
    check("M2 is where the operator fixed it",
          G.ZONES["M2"] == (842.5, 1357.5), str(G.ZONES["M2"]))
    check("zones sit OUTSIDE the driveable arena",
          G.ZONES["M2"][1] > G.ARENA_H_MM and G.plausible_object(G.ZONES["M2"]))
    check("angle wrap", G.norm_deg(190.0) == -170.0 and G.norm_deg(-190.0) == 170.0)
    check("clamp keeps the centre legal",
          G.inside_arena(G.project(G.HOME_XY, 90.0,
                                   G.clamp_to_arena(G.HOME_XY, 90.0, 5000.0))))


# --- planner ---------------------------------------------------------------
def test_planner_obstacle_anywhere():
    print("planner: the obstacle can be anywhere")
    home, m2 = G.HOME_XY, G.ZONES["M2"]
    # Solvable placements, spread around the arena. Each was checked to have
    # a genuine two-leg answer; see test_planner_reports_the_impossible for
    # the ones that do not, which matter just as much.
    placements = {
        "dead ahead":          (842.5, 667.5),
        "right, near the wall": (900.0, 500.0),
        "mid-left":            (500.0, 800.0),
        "far left":            (350.0, 900.0),
        "upper right":         (900.0, 1000.0),
        "low left":            (450.0, 400.0),
    }
    for name, o in placements.items():
        obs = [P.Obstacle(o, 120.0, 30)]
        r = P.solve(home, 90.0, m2, obs, 462.0, step_mm=20.0)
        if r is None:
            best = P.best_achievable_gap_mm(home, m2, obs, 462.0, step_mm=20.0)
            check("route found: %s" % name, False,
                  "none; best achievable gap %.0fmm" % best)
            continue
        gap = min(P.worst_gap_mm(r.start, r.elbow, obs),
                  P.worst_gap_mm(r.elbow, r.stop, obs))
        check("route found and clears: %s" % name,
              gap >= P.MIN_GAP_MM - 0.5,
              "gap %.0f, turns %+.1f / %+.1f" % (gap, r.turn1_deg, r.turn2_deg))


def test_planner_ranks_by_length():
    print("planner: shortest TOTAL path, not smallest first turn")
    home, m2 = G.HOME_XY, G.ZONES["M2"]
    obs = [P.Obstacle((842.5, 667.5), 120.0, 30)]
    r = P.solve(home, 90.0, m2, obs, 462.0, step_mm=10.0)
    check("a route exists", r is not None)
    if r is None:
        return
    # The failure this guards: ranking by smallest first turn once chose a
    # 910mm opening leg. "it went forward too much on the first movement".
    check("leg 1 is not a trek across the arena", r.leg1_mm < 800.0,
          "%.0fmm" % r.leg1_mm)
    check("only two turns", r.turn1_deg is not None and r.turn2_deg is not None)
    # brute-force: nothing shorter clears the same gap
    shorter = []
    x = G.EDGE_KEEP_MM
    while x <= G.ARENA_W_MM - G.EDGE_KEEP_MM:
        y = G.EDGE_KEEP_MM
        while y <= G.ARENA_H_MM - G.EDGE_KEEP_MM:
            e = (x, y)
            l1 = G.dist_mm(home, e)
            d2 = G.dist_mm(e, m2)
            if l1 >= P.MIN_LEG_MM and d2 > 462.0 + P.MIN_LEG_MM:
                b2 = G.bearing_deg(e, m2)
                stop = G.project(m2, b2 + 180.0, 462.0)
                g = min(P.worst_gap_mm(home, e, obs), P.worst_gap_mm(e, stop, obs))
                # the brute force has to obey the SAME elbow rule as the
                # solver, or it "finds" shorter routes the rover cannot turn
                # at - which is the whole point of the rule
                turn2 = G.diff_deg(b2, G.bearing_deg(home, e))
                sweep = S.arc_translation_mm(turn2)
                if P.worst_gap_mm(e, e, obs) < P.MIN_GAP_MM + sweep:
                    y += 10.0
                    continue
                if g >= r.gap_mm and l1 + G.dist_mm(e, stop) < r.total_mm - 1.0:
                    shorter.append((l1 + G.dist_mm(e, stop), e, g))
            y += 10.0
        x += 10.0
    check("nothing at the same clearance is shorter", not shorter,
          "%d shorter candidates, e.g. %s" % (len(shorter), shorter[:1]))


def test_elbow_has_room_for_its_own_turn():
    print("planner: RUN 203 - the elbow is where the rover TURNS")
    home, m2 = G.HOME_XY, G.ZONES["M2"]
    obs = [P.Obstacle((951.0, 649.0), 86.0, 20)]   # run 203's obstacle
    r = P.solve(home, 90.0, m2, obs, 462.0, step_mm=10.0)
    check("a route still exists", r is not None)
    if r is None:
        return
    elbow_gap = P.worst_gap_mm(r.elbow, r.elbow, obs)
    sweep = S.arc_translation_mm(r.turn2_deg)
    check("the elbow has room for the sweep AND the floor",
          elbow_gap - sweep >= P.MIN_GAP_MM - 1.0,
          "gap %.0f - sweep %.0f = %.0f" % (elbow_gap, sweep,
                                            elbow_gap - sweep))
    # run 203's own elbow would now be rejected
    bad = (570.0, 620.0)
    bad_gap = P.worst_gap_mm(bad, bad, obs)
    bad_sweep = S.arc_translation_mm(50.8)
    check("run 203's elbow would now be refused",
          bad_gap - bad_sweep < P.MIN_GAP_MM,
          "gap %.0f - sweep %.0f = %.0f" % (bad_gap, bad_sweep,
                                            bad_gap - bad_sweep))
    check("the sweep is real, not a safety factor",
          abs(S.arc_translation_mm(50.8) - 123.0) < 3.0,
          "%.0fmm" % S.arc_translation_mm(50.8))


def test_planner_excludes_the_target():
    print("planner: the target is not an obstacle")
    home, m2 = G.HOME_XY, G.ZONES["M2"]
    # the vase measures 263mm across; 250 was too small and let it through
    vase = P.Obstacle((m2[0] + 60.0, m2[1] - 60.0), 130.0, 20)
    check("a cluster near M2 is dropped", P.drop_zones([vase]) == [])
    r = P.solve(home, 90.0, m2, [vase], 462.0, step_mm=20.0)
    check("route is a straight line when only the target is 'in the way'",
          r is not None and abs(r.turn2_deg) < 1.0,
          "turn2 %+.1f" % (r.turn2_deg if r else float("nan")))


def test_planner_reports_the_impossible():
    print("planner: some placements have NO answer, and it must say which")
    home, m2 = G.HOME_XY, G.ZONES["M2"]

    # 1. Already inside the clearance envelope before moving. 292mm from the
    #    rover centre is 42mm from the body. No route can help.
    blocking = [P.Obstacle((842.5, 450.0), 120.0, 30)]
    check("no route when the obstacle is 42mm from the body at the start",
          P.solve(home, 90.0, m2, blocking, 462.0, step_mm=20.0) is None)
    check("and the reason is measurable, not a shrug",
          abs(P.worst_gap_mm(home, home, blocking) - 42.0) < 1.0,
          "%.0fmm" % P.worst_gap_mm(home, home, blocking))

    # 2. Sitting where every 462mm stop point has to be. Geometry, not a bug.
    boxed = [P.Obstacle((600.0, 700.0), 120.0, 30)]
    best = P.best_achievable_gap_mm(home, m2, boxed, 462.0, step_mm=10.0)
    check("no route when the obstacle owns the whole approach",
          P.solve(home, 90.0, m2, boxed, 462.0, step_mm=20.0) is None)
    check("and the best achievable is reported so the operator can decide",
          0.0 < best < P.MIN_GAP_MM, "%.0fmm" % best)


def test_zone_exclusion_is_reported_not_silent():
    print("planner: a real obstacle hidden by the target must be ANNOUNCED")
    m2 = G.ZONES["M2"]
    # 261mm from M2 - inside ZONE_EXCLUDE_MM, so indistinguishable from the
    # vase. It IS dropped; the point is that it cannot be dropped quietly.
    near = P.Obstacle((800.0, 1100.0), 120.0, 30)
    dropped = []
    kept = P.drop_zones([near], dropped=dropped)
    check("it is dropped", kept == [])
    check("and reported, with the zone and the distance",
          len(dropped) == 1 and dropped[0][1] == "M2"
          and abs(dropped[0][2] - 261.0) < 2.0, str(dropped))
    said = []
    P.solve(G.HOME_XY, 90.0, m2, [near], 462.0, step_mm=40.0,
            report=said.append)
    check("solve() says it out loud", any("NOT as an obstacle" in s
                                          for s in said), str(said))
    check("the floor guard is what covers this case",
          S.FLOOR_MIN_MM == 200.0 and S.FLOOR_CONFIRM_HITS == 2)


def test_planner_says_when_it_is_impossible():
    print("planner: says WHY, not just no")
    home, m2 = G.HOME_XY, G.ZONES["M2"]
    obs = [P.Obstacle((842.5, 667.5), 120.0, 30)]
    best = P.best_achievable_gap_mm(home, m2, obs, 462.0, step_mm=5.0)
    # The operator's sketch asks for 200mm. It is not available from HOME.
    check("200mm clearance is genuinely unavailable here", best < 200.0,
          "best %.0fmm" % best)
    check("but it is close, so the number is credible", 180.0 < best < 200.0,
          "best %.0fmm" % best)


# --- safety ----------------------------------------------------------------
def test_floor_guard_survives_the_dropout():
    print("safety: the floor guard must survive a 33%% dropout")
    # THE RAM. The forward arc keeps ~67% of its returns, so a real obstacle
    # reads see / miss / see. A consecutive counter resets on the miss.
    seq = [True, False, True, False, True]

    def consecutive(s, need=2):
        h = 0
        for v in s:
            h = h + 1 if v else 0
            if h >= need:
                return True
        return False

    g = S.FloorGuard()
    tripped = False
    for i, v in enumerate(seq):
        tripped = g.update(("s", i), 150.0 if v else 900.0) or tripped
    check("2-of-3 window stops on see/miss/see", tripped)
    check("the old consecutive rule did NOT", not consecutive(seq))

    # ...and still rejects the lone phantom of runs 162 and 167
    g2 = S.FloorGuard()
    phantom = [False, False, True, False, False]
    t2 = False
    for i, v in enumerate(phantom):
        t2 = g2.update(("p", i), 150.0 if v else 900.0) or t2
    check("one lone return still does not stop a leg", not t2)


def test_floor_guard_dedupes_on_stamp():
    print("safety: the window counts SCANS, not loop iterations")
    g = S.FloorGuard()
    for _ in range(50):
        g.update(("same", 1), 150.0)      # one scan, seen fifty times
    check("fifty reads of one scan is one hit", g.seen == 1, "seen %d" % g.seen)
    check("and does not trip", not g.tripped)


def test_turn_never_refuses_the_way_home():
    print("safety: a blanket abort makes the return impossible")
    # The rover docks a fixed standoff from the target, so its nearest return
    # when it must turn for home is ALWAYS small. Refusing outright killed
    # three retraces.
    may, shorten, _ = S.turn_is_safe(170.0)
    check("can still turn at a 170mm gap", may and shorten)
    may2, _, _ = S.turn_is_safe(40.0)
    check("but not at 40mm", not may2)


def test_turn_guard_reasons_about_the_arc():
    print("safety: pulse a turn only when the ARC needs it")
    # chord = 2 * 143 * sin(t/2)
    check("30 deg arcs ~74mm", abs(S.arc_translation_mm(30.0) - 74.0) < 1.0,
          "%.0f" % S.arc_translation_mm(30.0))
    check("100 deg arcs ~219mm", abs(S.arc_translation_mm(100.0) - 219.0) < 2.0,
          "%.0f" % S.arc_translation_mm(100.0))

    # RUN 191: obstacle moved back to a 280mm body gap, TURN 1 is +26.2 deg.
    # The arc is 65mm, so 215mm is left - no reason to pulse this.
    may, shorten, why = S.turn_is_safe(280.0, 26.2)
    check("280mm gap, 26 deg swing -> ONE strong swing", may and not shorten,
          why)
    # RUN 190: 195mm gap. Too close to reason about, whatever the angle.
    may2, shorten2, why2 = S.turn_is_safe(195.0, 26.2)
    check("195mm gap -> short bursts regardless of angle",
          may2 and shorten2, why2)
    # A big swing at the same 280mm eats the margin and must still pulse.
    may3, shorten3, why3 = S.turn_is_safe(280.0, 100.0)
    check("280mm gap, 100 deg swing -> short bursts", may3 and shorten3, why3)
    # And the hard floor still aborts, angle or no angle.
    may4, _, _ = S.turn_is_safe(40.0, 5.0)
    check("40mm still aborts", not may4)
    # No angle given falls back to the old flat range test.
    _, shorten5, _ = S.turn_is_safe(280.0)
    check("no angle given -> conservative fallback", shorten5)


def test_turn_away_is_allowed_below_the_floor():
    print("safety: RUN 193 - a rover that cannot turn is stranded")
    # 57mm of clearance to an object 257mm away on the front-right quarter,
    # exactly where run 193 stopped. Body reaches 200mm forward, 130 abeam.
    b, r = -30.0, 257.0
    gap = G.body_clearance_mm(b, r)
    check("that really is under the floor", gap < S.TURN_BODY_MIN_MM,
          "%.0fmm" % gap)
    # Turning the object further round the body (towards the flank, where
    # the body is shorter) opens clearance up.
    # Turning it AWAY from the nose - towards the flank, where this body is
    # 130mm rather than 200mm - opens the room up.
    may_away, short_away, why_away = S.turn_is_safe(gap, +55.0,
                                                    nearest=(b, r, gap))
    check("turning away is allowed, in short bursts",
          may_away and short_away, why_away)
    # Towards the nose it closes, and is refused.
    may_in, _, why_in = S.turn_is_safe(gap, -55.0, nearest=(b, r, gap))
    check("turning in is still refused", not may_in, why_in)
    # With no bearing available it must stay conservative.
    may_blind, _, _ = S.turn_is_safe(gap, +55.0)
    check("no bearing -> refuse, as before", not may_blind)
    # The escape is judged on a SMALL step. The whole 55 deg swing arcs
    # 132mm and would not fit - judging on that refuses every real escape.
    check("a 55 deg swing genuinely does not fit",
          S.gap_after_turn_mm(b, r, 55.0) < 0)
    check("a 10 deg step does", S.gap_after_turn_mm(b, r, 10.0) > gap,
          "%.0f vs %.0f" % (S.gap_after_turn_mm(b, r, 10.0), gap))
    # And it uses the real footprint, not a circle: the body reaches 200mm
    # forward and 130mm abeam, so WHERE the object ends up matters.
    check("the footprint is not a circle",
          G.body_extent_mm(0.0) != G.body_extent_mm(90.0))


def test_turn_budget_covers_a_shortened_turn():
    print("motion: RUN 198 - the budget was sized for bursts that never happen")
    from fpms_rover2 import motion as M
    speed, cap = 0.28, M.TURN_CLOSE_BURST_S
    per = M.TURN_RATE_DPS[50] * speed * cap
    need = 55.0 / per
    check("a capped burst delivers ~6.5 deg at this pack's speed",
          6.0 < per < 7.0, "%.1f deg" % per)
    check("so a 55 deg turn needs more than the plain budget",
          need > M.TURN_MAX_BURSTS - 2, "%.0f bursts" % need)
    check("and the close budget covers it",
          M.TURN_MAX_BURSTS_CLOSE > need + 4,
          "%d vs %.0f" % (M.TURN_MAX_BURSTS_CLOSE, need))
    # TURN 2 runs at the planned clearance, so the cap is not an edge case
    from fpms_rover2 import planner as P
    _, shorten, _ = S.turn_is_safe(P.WANT_GAP_MM - 10.0, -55.0)
    check("the guard shortens at the route's own planned clearance", shorten)


def test_reverse_has_its_own_stop_distance():
    print("safety: RUN 200 - forward and reverse do not coast the same")
    check("the rear stop is smaller than the front",
          S.REAR_STOP_MM < S.FRONT_STOP_MM,
          "%.0f vs %.0f" % (S.REAR_STOP_MM, S.FRONT_STOP_MM))
    # both are "150mm of required clearance plus the measured coast"
    check("the front allows for the 142mm forward coast",
          abs(S.FRONT_STOP_MM - (150.0 + 142.0)) < 10.0)
    check("the rear allows for the 75mm reverse coast",
          abs(S.REAR_STOP_MM - (150.0 + 75.0)) < 10.0)
    # run 200 stopped 45mm into the return on an object at 297mm
    check("an object at 297mm no longer stops a reverse",
          297.0 > S.REAR_STOP_MM)
    check("...but one at 200mm still does", 200.0 <= S.REAR_STOP_MM)


def test_corridor_ignores_things_beside_the_body():
    print("safety: RUN 203 - something abeam is not something ahead")
    n = 360
    inc = 2.0 * math.pi / n
    rng = [10.0] * n
    # the exact return that killed run 203's MOVE 2: 214mm at -77.5 deg,
    # which is 46mm along and 209mm across - level with the flank.
    idx = int(round(math.radians(360 - 77.5) / inc))
    rng[idx] = 0.214
    d = S.corridor_clear_mm(rng, 0.0, inc, 12.0, 0.0, S.FLOOR_HALF_MM, 700.0)
    check("an object abeam does not read as an object ahead", d is None,
          "reported %s" % d)
    # ...while a real one past the nose still does
    rng2 = [10.0] * n
    rng2[0] = (G.LIDAR_TO_FRONT_MM + 47.0) / 1000.0
    d2 = S.corridor_clear_mm(rng2, 0.0, inc, 12.0, 0.0, S.FLOOR_HALF_MM, 700.0)
    check("an object 47mm past the nose still does",
          d2 is not None and abs(d2 - 247.0) < 2.0, str(d2))
    # and the rear corridor uses the rear reach, which is shorter
    check("the body reaches less to the rear than the front",
          G.body_extent_mm(180.0) < G.body_extent_mm(0.0))


def test_corridor_is_a_box():
    print("safety: the corridor is a box, not a cone")
    n = 360
    inc = 2.0 * math.pi / n
    rng = [10.0] * n
    # something 500mm ahead, 100mm off to the side: inside a 165mm corridor
    idx = int(round(math.atan2(0.100, 0.500) / inc))
    rng[idx] = math.hypot(0.5, 0.1)
    d = S.corridor_clear_mm(rng, 0.0, inc, 12.0, 0.0, S.CORRIDOR_HALF_MM, 1200.0)
    check("sees an object 100mm off the nose axis", d is not None and 480 < d < 520,
          str(d))


# --- estimator -------------------------------------------------------------
def _room(n, inc, shift_bins=0, dropout=0.0, seed=1):
    """A synthetic room silhouette, optionally rotated and thinned."""
    import random
    rnd = random.Random(seed)
    base = []
    for i in range(n):
        a = i * inc
        base.append(1.5 + 0.9 * math.sin(3.0 * a) + 0.4 * math.cos(7.0 * a))
    out = []
    for i in range(n):
        v = base[(i - shift_bins) % n]
        out.append(None if rnd.random() < dropout else v)
    return out


def test_arc_displacement_model():
    print("geometry: a turn moves the body, and the model is off until measured")
    check("unmodelled by default", G.ARC_ICR_DEG is None)
    check("...so it displaces nothing", G.arc_displacement(90.0, 45.0) == (0.0, 0.0))
    # with a centre to the LEFT, the chord length must be 2R sin(t/2)
    for turn in (27.8, 42.8, 90.0):
        dx, dy = G.arc_displacement(90.0, turn, icr_deg=90.0)
        chord = math.hypot(dx, dy)
        want = 2 * G.PIVOT_RADIUS_MM * abs(math.sin(math.radians(turn) / 2))
        check("a %.1f deg turn moves the body %.0fmm" % (turn, want),
              abs(chord - want) < 0.5, "%.1f" % chord)
    # left and right centres send it opposite ways
    l = G.arc_displacement(90.0, 40.0, icr_deg=90.0)
    r = G.arc_displacement(90.0, 40.0, icr_deg=-90.0)
    check("left and right ICR are mirror images",
          abs(l[0] + r[0]) < 0.5 and abs(l[1] + r[1]) < 0.5,
          "%s vs %s" % (l, r))
    # and it matches run 226's numbers
    d = math.hypot(*G.arc_displacement(90.0, 42.8, icr_deg=90.0))
    check("run 226's 42.8 deg turn should have moved it ~104mm",
          abs(d - 104.0) < 3.0, "%.0fmm" % d)
    # the pose only moves when the model is on
    p = E.PoseEstimator(xy=(500.0, 500.0), heading_deg=90.0)
    p.apply_turn(40.0)
    check("pose position unchanged while unmodelled", p.xy == (500.0, 500.0))
    check("but the heading did change", abs(p.heading - 130.0) < 0.01)


def test_rotation_match():
    print("estimator: LiDAR rotation is the heading source")
    n, inc = 360, math.radians(1.0)
    a = _room(n, inc, 0)
    b = _room(n, inc, 12)             # +12 bins = -12 deg of scanner rotation
    got = E.rotation_between(a, b, inc, max_deg=30.0, range_max=12.0)
    check("resolves a 12 deg rotation", got is not None and abs(got + 12.0) < 0.6,
          str(got))
    c = _room(n, inc, 12, dropout=0.15, seed=4)
    got2 = E.rotation_between(a, c, inc, max_deg=30.0, range_max=12.0)
    check("still resolves it with 15%% of returns dropped",
          got2 is not None and abs(got2 + 12.0) < 1.0, str(got2))


def test_gyro_gates_the_match():
    print("estimator: the gyro is a gate, never the answer")
    h = E.HeadingEstimator()
    n, inc = 360, math.radians(1.0)
    a = _room(n, inc, 0)
    b = _room(n, inc, 12)
    # gyro under-reads ~4x, as measured: -12 deg real reads as about -3
    deg, why = h.measure(a, b, inc, 12.0, gyro_integral_deg=-3.0)
    check("a plausible match is accepted", deg is not None, why)
    check("and the gyro's scale is learned from it",
          h.gyro_scale > E.GYRO_SCALE_INIT, "%.2f" % h.gyro_scale)
    # a gyro that says the rover barely moved while the match claims a huge
    # rotation is the alias case
    h2 = E.HeadingEstimator()
    h2.gyro_scale = 1.0
    h2.calibrated = True
    deg2, why2 = h2.measure(a, b, inc, 12.0, gyro_integral_deg=25.0)
    check("an implausible match is rejected, not returned", deg2 is None, why2)


def test_gyro_sign_is_learned_not_assumed():
    print("estimator: RUN 190 - the gyro is sign-inverted on this board")
    n, inc = 360, math.radians(1.0)
    a = _room(n, inc, 0)
    b = _room(n, inc, -10)            # scanner rotated +10 deg
    h = E.HeadingEstimator()
    # The real numbers from run 190: match +10.0, raw gyro reads the other
    # way. An unsigned scale rejects this twice and aborts the turn.
    deg, why = h.measure(a, b, inc, 12.0, gyro_integral_deg=-10.4)
    check("the first burst is ACCEPTED despite the opposite sign",
          deg is not None and deg > 0, why)
    check("and the sign is learned, not assumed", h.gyro_scale < 0,
          "%.2f" % h.gyro_scale)
    check("magnitude is learned too", 0.8 < abs(h.gyro_scale) < 1.3,
          "%.2f" % h.gyro_scale)
    check("it is now calibrated, so the gate turns strict", h.calibrated)
    # once calibrated, the prior has the right sign and the gate works again
    prior = h.gyro_prior_deg(-10.4)
    check("the prior now agrees with the match", prior > 0, "%.1f" % prior)
    # and an aliased match is still caught
    deg2, why2 = h.measure(a, _room(n, inc, -25), inc, 12.0,
                           gyro_integral_deg=-1.0)
    check("an alias is still rejected after calibration", deg2 is None, why2)


def test_odometry_scales_are_separate():
    print("estimator: forward and reverse scales must not be shared")
    p = E.PoseEstimator()
    p.fwd.learn(900.0, 1017.0)             # forward measured 1.13
    check("forward learned", abs(p.fwd.scale - 1.065) < 0.02, "%.3f" % p.fwd.scale)
    check("reverse UNCHANGED", p.rev.scale == 1.0, "%.3f" % p.rev.scale)
    # the ~300mm overshoot: applying 1.13 open-loop to a 900mm reverse
    naive = 900.0 * 1.13
    check("sharing it would have overshot by ~120mm per 900",
          naive - 900.0 > 100.0)
    check("an implausible scale is refused", not p.fwd.learn(900.0, 3000.0))


def test_learned_store_is_bounded():
    print("learned: a stored file may make it cautious, never reckless")
    from fpms_rover2 import learned as L
    import json, os, tempfile
    orig = L.PATH
    try:
        L.PATH = os.path.join(tempfile.mkdtemp(), "learned.json")
        check("missing file gives the defaults", L.load()["fwd_lead"] == 50.0)
        # RUN 193: a 150mm lead against a 53mm coast cut the leg 97mm short.
        L.save({"fwd_lead": 53.0, "speed": 0.30})
        got = L.load()
        check("a measured coast is remembered", got["fwd_lead"] == 53.0)
        check("so is the turn speed factor", got["speed"] == 0.30)
        check("forward and reverse scales stay separate",
              "fwd_scale" in got and "rev_scale" in got)
        # anything outside the band is refused, not clamped into use
        with open(L.PATH, "w") as f:
            json.dump({"speed": 99.0, "fwd_scale": 0.01,
                       "rev_lead": "banana"}, f)
        bad = L.load()
        check("an absurd speed falls back to the default", bad["speed"] == 1.0,
              str(bad["speed"]))
        check("an absurd scale falls back to 1.0", bad["fwd_scale"] == 1.0)
        check("a non-numeric value falls back", bad["rev_lead"] == 50.0)
        with open(L.PATH, "w") as f:
            f.write("{ not json at all")
        check("a corrupt file gives the defaults", L.load()["speed"] == 1.0)

        # RUN 197: two owners, each writing the whole file from its own
        # stale copy, so the last writer clobbered the other's learning.
        L.save({"fwd_lead": 63.0, "rev_lead": 57.0, "speed": 0.30})
        L.save({"speed": 0.23})              # StrongTurn saves ONLY speed
        after = L.load()
        check("a later save does not clobber another owner's key",
              after["rev_lead"] == 57.0, "rev_lead %.0f" % after["rev_lead"])
        check("and its own key is updated", after["speed"] == 0.23)
    finally:
        L.PATH = orig


def test_zone_sighting_uses_the_known_radius():
    print("estimator: RUN 202 - a fix that is always 94mm is a bias")
    m2 = G.ZONES["M2"]
    check("the zone radius is known, not measured", G.ZONE_RADIUS_MM == 131.0)
    # run 202: vase ranged at 357mm, dead reckoning said 458mm to the centre
    surface, dr = 357.0, 458.0
    old_centre = surface + 30.0          # half a measured 60mm visible arc
    new_centre = surface + G.ZONE_RADIUS_MM
    check("the known radius is closer to dead reckoning than the arc was",
          abs(new_centre - dr) < abs(old_centre - dr),
          "%.0f vs %.0f" % (abs(new_centre - dr), abs(old_centre - dr)))
    check("the known radius disagrees by about 30mm",
          abs(new_centre - dr) < 40.0, "%.0fmm" % abs(new_centre - dr))
    check("and it corrects the OTHER way, which is the point",
          (old_centre - dr) * (new_centre - dr) < 0)
    # a pose fix of that size is what put the return on the wrong line
    p = E.PoseEstimator()
    b = G.diff_deg(G.bearing_deg(p.xy, m2), p.heading)
    ok, _ = p.landmark_fix(m2, b, G.dist_mm(p.xy, m2))
    check("an honest sighting still moves the pose barely at all",
          ok and G.dist_mm(p.xy, G.HOME_XY) < 1.0,
          "%.0fmm" % G.dist_mm(p.xy, G.HOME_XY))


def test_two_landmark_fix():
    print("estimator: two ranges pin the position, one cannot")
    m1 = G.ZONES["M1"]
    obst = (948.0, 627.0)
    truth = (430.0, 700.0)
    true_heading = G.bearing_deg(truth, m1)
    ra, rb = G.dist_mm(truth, m1), G.dist_mm(truth, obst)

    # dead reckoning 74mm off to one side - the error that becomes 7 deg
    off = G.project(truth, G.norm_deg(true_heading + 90.0), 74.0)
    p = E.PoseEstimator(xy=off, heading_deg=G.bearing_deg(off, m1))
    check("the prior is 74mm out", abs(G.dist_mm(off, truth) - 74.0) < 1.0)
    check("...which is ~7 deg of heading error at that range",
          6.0 < abs(G.diff_deg(G.bearing_deg(off, m1), true_heading)) < 8.5,
          "%.1f deg" % abs(G.diff_deg(G.bearing_deg(off, m1), true_heading)))

    ok, why = p.fix_from_two(m1, ra, obst, rb, 0.0)
    check("the two-range fix is accepted", ok, why)
    check("and it lands on the truth", G.dist_mm(p.xy, truth) < 2.0,
          "%.0fmm out" % G.dist_mm(p.xy, truth))
    check("so the heading is right too",
          abs(G.diff_deg(p.heading, true_heading)) < 0.5,
          "%.2f deg out" % abs(G.diff_deg(p.heading, true_heading)))

    p2 = E.PoseEstimator(xy=off)
    ok2, why2 = p2.fix_from_two(m1, 50.0, obst, 50.0, 0.0)
    check("circles that cannot meet are refused", not ok2, why2)
    p3 = E.PoseEstimator(xy=off)
    ok3, why3 = p3.fix_from_two(m1, ra + 600.0, obst, rb + 600.0, 0.0)
    check("a solution far from the prior is refused", not ok3, why3)
    check("and the pose is untouched when refused", p3.xy == off)


def test_landmark_fix_is_gated():
    print("estimator: an ungated fix is how a run ends up 800mm out")
    p = E.PoseEstimator()
    m2 = G.ZONES["M2"]
    # honest sighting from where we think we are
    b = G.diff_deg(G.bearing_deg(p.xy, m2), p.heading)
    rng = G.dist_mm(p.xy, m2)
    ok, why = p.landmark_fix(m2, b, rng)
    check("an honest sighting is accepted", ok, why)
    # the real failure text: "different object (implies -158 deg, saw -31)"
    ok2, why2 = p.landmark_fix(m2, b - 60.0, rng)
    check("a bearing that far off is a different object", not ok2, why2)
    ok3, why3 = p.landmark_fix(m2, b, rng + 1500.0)
    check("a fix implying a huge jump is discarded", not ok3, why3)
    ok4, why4 = p.landmark_fix(m2, b, rng, camera_bearing_deg=b + 45.0)
    check("the camera can veto a LiDAR lock", not ok4, why4)


def test_back_until_abeam():
    print("mission: reverse until the obstacle is in line with the rover")
    from fpms_rover2 import mission as M
    dock, heading, obst = (624.0, 1028.0), 62.0, (955.0, 639.0)

    def rel(mm):
        xy = G.project(dock, heading + 180.0, mm)
        return G.norm_deg(G.bearing_deg(xy, obst) - heading)

    check("at the dock the obstacle is BEHIND abeam", abs(rel(0.0)) > 90.0,
          "%+.1f deg" % rel(0.0))
    # walk back and find where it crosses
    cross = next((mm for mm in range(0, 500, 5) if abs(rel(mm)) <= 90.0), None)
    check("reversing brings it to abeam", cross is not None,
          "at %smm" % cross)
    check("and it happens at a sane distance", 100 < cross < 300,
          "%dmm" % cross)
    check("the bearing is within tolerance there",
          abs(abs(rel(cross)) - 90.0) <= M.ABEAM_TOL_DEG,
          "%+.1f deg" % rel(cross))
    # it is a BEARING test, so it lands in the same place from a wrong start
    off = (dock[0] + 60.0, dock[1] - 60.0)

    def rel_off(mm):
        xy = G.project(off, heading + 180.0, mm)
        return G.norm_deg(G.bearing_deg(xy, obst) - heading)

    cross2 = next((mm for mm in range(0, 500, 5) if abs(rel_off(mm)) <= 90.0),
                  None)
    end1 = G.project(dock, heading + 180.0, cross)
    end2 = G.project(off, heading + 180.0, cross2)
    # both end on the same line through the obstacle, perpendicular to heading
    d1 = abs(G.norm_deg(G.bearing_deg(end1, obst) - heading))
    d2 = abs(G.norm_deg(G.bearing_deg(end2, obst) - heading))
    check("an 85mm start error still ends abeam",
          abs(d1 - d2) < M.ABEAM_TOL_DEG, "%.1f vs %.1f deg" % (d1, d2))
    check("...which a fixed distance would not have done",
          abs(cross - cross2) > 20.0, "%d vs %d mm" % (cross, cross2))


def test_return_aims_at_waypoints_not_vectors():
    print("mission: RUN 199 - a mirrored vector is not the outbound path")
    from fpms_rover2 import mission as M
    # Outbound leg 1 ran HOME -> elbow. The dock's landmark fix then moves
    # the pose. A vector mirror ignores that; a waypoint does not.
    home, elbow = G.HOME_XY, (560.0, 570.0)
    bearing = G.bearing_deg(home, elbow)
    dist = G.dist_mm(home, elbow)
    shifted = (elbow[0] + 60.0, elbow[1] - 60.0)   # an 85mm pose correction

    # what the OLD code did: square onto `bearing`, reverse `dist`
    vector_end = G.project(shifted, bearing + 180.0, dist)
    # what it does now: aim at the recorded waypoint
    face = G.norm_deg(G.bearing_deg(shifted, home) + 180.0)
    wp_end = G.project(shifted, face + 180.0, G.dist_mm(shifted, home))

    check("a mirrored vector misses HOME by the pose correction",
          G.dist_mm(vector_end, home) > 80.0,
          "%.0fmm" % G.dist_mm(vector_end, home))
    check("aiming at the waypoint lands on HOME",
          G.dist_mm(wp_end, home) < 1.0,
          "%.0fmm" % G.dist_mm(wp_end, home))
    check("and it is still driven in REVERSE - facing away from the target",
          abs(G.diff_deg(face, G.bearing_deg(shifted, home))) > 179.0)

    src = open(os.path.join(os.path.dirname(os.path.dirname(
        os.path.abspath(__file__))), "fpms_rover2", "mission.py")).read()
    check("legs record where they started", "start_xy" in src)
    check("the return uses the waypoint", "waypoint" in src)


# ---------------------------------------------------------------------------
# the live planner, exercised with a world that moves under it
# ---------------------------------------------------------------------------
class _Stub:
    """Enough of a Perception/Chassis for the watchdog and the replan loop."""

    def __init__(self, world):
        self.world = world            # list of P.Obstacle, mutable
        self.calls = 0

    # -- Perception
    def obstacles_from(self, scan, pose_xyh=None):
        self.calls += 1
        return [P.Obstacle(o.xy, o.radius_mm, o.n_returns) for o in self.world]

    def obstacles(self, chassis=None, scans=5, min_seen=3, log=None):
        return self.obstacles_from(None)

    def clusters(self, scan=None):
        return []

    # -- Chassis
    def scan(self):
        return None

    def pump(self, s):
        pass

    def stop(self):
        pass


def _mission(world):
    from fpms_rover2 import mission as M
    stub = _Stub(world)
    pose = E.PoseEstimator()
    m = M.Mission.__new__(M.Mission)      # no ROS, no hardware
    m.c = stub
    m.pose = pose
    m.perc = stub
    m.act = stub
    m.log = lambda *a: None
    m._obstacles = list(world)
    return m, stub


def test_live_watchdog_sees_the_world_move():
    print("live: the watchdog fires when the road ahead closes")
    from fpms_rover2 import mission as M
    start = (842.5, 158.0)
    bearing = 123.0
    end = G.project(start, bearing, 600.0)

    # a world with the obstacle well off the leg
    away = P.Obstacle((980.0, 620.0), 94.0, 24)
    m, stub = _mission([away])
    m.pose.heading = bearing
    watch = m._path_watchdog(start, bearing, end)
    fired = [watch(mm) for mm in range(0, 600, 60)]
    check("a clear road never fires it", not any(fired))
    check("and it did re-cluster along the way", stub.calls >= 5,
          "%d checks" % stub.calls)

    # now drop the obstacle ONTO the leg, a third of the way in
    m2, stub2 = _mission([away])
    m2.pose.heading = bearing
    watch2 = m2._path_watchdog(start, bearing, end)
    fired2 = None
    for mm in range(0, 600, 60):
        if mm == 240:
            onto = G.project(start, bearing, 420.0)
            stub2.world[:] = [P.Obstacle(onto, 94.0, 24)]
        if watch2(mm):
            fired2 = mm
            break
    check("moving it onto the path fires the watchdog", fired2 is not None,
          "fired at %smm" % fired2)
    check("...on the first check after it moved", fired2 == 240,
          "fired at %smm" % fired2)
    check("and it says why", "clears only" in (watch2.state["why"] or ""),
          watch2.state["why"])


def test_live_watchdog_measures_from_where_the_rover_is():
    print("live: the watchdog must not use the stale leg-start pose")
    import inspect
    from fpms_rover2 import mission as M
    src = inspect.getsource(M.Mission._path_watchdog)
    check("it passes an explicit pose to obstacles_from",
          "pose_xyh=" in src)
    # and the projection it passes actually advances
    start, bearing = (842.5, 158.0), 123.0
    seen = []

    class P2(_Stub):
        def obstacles_from(self, scan, pose_xyh=None):
            seen.append(pose_xyh)
            return []

    m, _ = _mission([])
    m.perc = P2([])
    m.pose.heading = bearing
    w = m._path_watchdog(start, bearing, G.project(start, bearing, 600.0))
    for mm in (60, 180, 360):
        w(mm)
    check("three checks, three different positions", len(set(seen)) == 3,
          str(seen))
    d = G.dist_mm(seen[0][:2], seen[-1][:2])
    check("and they track the distance driven", abs(d - 300.0) < 1.0,
          "%.0fmm apart" % d)


def test_live_replan_is_bounded():
    print("live: re-planning is bounded and each one starts from here")
    from fpms_rover2 import mission as M
    check("there is a cap", M.REPLAN_MAX >= 1 and M.REPLAN_MAX <= 5,
          str(M.REPLAN_MAX))
    check("it checks often enough to matter",
          20.0 <= M.REPLAN_EVERY_MM <= 150.0, "%.0fmm" % M.REPLAN_EVERY_MM)
    # a 600mm leg gets several checks, not one
    check("a 600mm leg is checked several times",
          600.0 / M.REPLAN_EVERY_MM >= 4,
          "%.0f checks" % (600.0 / M.REPLAN_EVERY_MM))
    src = open(os.path.join(os.path.dirname(os.path.dirname(
        os.path.abspath(__file__))), "fpms_rover2", "mission.py")).read()
    check("a re-plan solves from the CURRENT pose, not from HOME",
          "P.solve(self.pose.xy, self.pose.heading, target" in src)
    check("and the proven fixed-route path is still there as a fallback",
          "_outbound_fixed" in src and "LIVE_REPLAN" in src)


def test_live_replan_loop_recovers():
    print("live: a re-plan actually happens and the mission carries on")
    from fpms_rover2 import mission as M
    world = [P.Obstacle((980.0, 620.0), 94.0, 24)]
    m, stub = _mission(world)
    route = P.solve(G.HOME_XY, 90.0, G.ZONES["M2"], world, M.ARRIVE_MM,
                    step_mm=20.0)
    check("a route exists to start from", route is not None)
    if route is None:
        return

    calls = {"n": 0}

    def fake_drive(rt, r):
        calls["n"] += 1
        if calls["n"] == 1:
            # first attempt: the world moved, ask for a re-plan
            m.pose.xy = G.project(G.HOME_XY, rt.legs[0][0], 200.0)
            world[:] = [P.Obstacle((700.0, 700.0), 94.0, 24)]
            return False, True
        return True, False              # second attempt gets there

    m._drive_route = fake_drive
    r = M.MissionResult()
    ok = m._outbound(route, r)
    check("the mission finished", ok, r.failed_at or "")
    check("it drove twice - once, re-planned, once more", calls["n"] == 2,
          "%d attempts" % calls["n"])
    check("and recorded the re-plan", r.replans == 1, str(r.replans))
    check("the new route started from where the rover actually was",
          r.route is not None and G.dist_mm(r.route.start, G.HOME_XY) > 150.0,
          "started (%.0f, %.0f)" % r.route.start if r.route else "no route")

    # and it gives up rather than looping forever
    m2, _ = _mission(list(world))
    m2._drive_route = lambda rt, rr: (False, True)     # never succeeds
    r2 = M.MissionResult()
    ok2 = m2._outbound(route, r2)
    check("an unwinnable world stops after the cap", not ok2)
    check("and says so", "re-plan" in (r2.failed_at or "").lower()
          or "blocked" in (r2.failed_at or "").lower(), r2.failed_at)


def test_recover_room_backs_off():
    print("live: RUN 224 - no route from HERE is not no route at all")
    from fpms_rover2 import mission as M
    # run 224's exact geometry
    rover, obst = (531.0, 430.0), P.Obstacle((711.0, 644.0), 80.0, 30)
    here = P.worst_gap_mm(rover, rover, [obst])
    check("standing still it had 70mm, under the 85 floor",
          abs(here - 70.0) < 2.0 and here < P.MIN_GAP_MM, "%.0fmm" % here)
    back = G.project(rover, G.norm_deg(G.bearing_deg(obst.xy, rover)), 200.0)
    after = P.worst_gap_mm(back, back, [obst])
    check("200mm back restores clearance", after > P.MIN_GAP_MM * 2,
          "%.0fmm" % after)
    check("...and it is a big improvement, not a nudge", after - here > 150.0,
          "%.0f -> %.0f" % (here, after))

    m, _ = _mission([obst])
    m.pose.xy = rover
    m.pose.heading = G.bearing_deg(rover, obst.xy)     # facing it
    moved = {"mm": 0.0}

    class D:
        rev_lead = 60.0
        def go(self, mm, reverse=False, label="", stop_when=None):
            moved["mm"] = mm
            m.pose.xy = G.project(m.pose.xy,
                                  G.norm_deg(m.pose.heading + 180.0), mm)
            return True, mm, "completed"
    m.drive = D()
    r = M.MissionResult()
    did = m._recover_room(r, [obst], G.ZONES["M2"])
    check("it backs off rather than giving up", did, r.failed_at or "")
    check("and it moved a useful distance", moved["mm"] > 100.0,
          "%.0fmm" % moved["mm"])
    check("clearance is restored", P.worst_gap_mm(m.pose.xy, m.pose.xy,
                                                  [obst]) > P.MIN_GAP_MM)
    check("it counted the recovery", r.recoveries == 1)

    # if the obstacle is BEHIND, reversing is the wrong answer
    m2, _ = _mission([obst])
    m2.pose.xy = rover
    m2.pose.heading = G.norm_deg(G.bearing_deg(rover, obst.xy) + 180.0)
    m2.drive = D()
    r2 = M.MissionResult()
    did2 = m2._recover_room(r2, [obst], G.ZONES["M2"])
    check("an obstacle BEHIND is not backed into", not did2, r2.failed_at)
    check("and it says so", "BEHIND" in (r2.failed_at or ""), r2.failed_at)

    # A genuinely too-narrow arena: two obstacles the rover is nowhere near,
    # but with no gap between them wide enough to pass. Backing off cannot
    # help, so it must say THAT rather than reverse pointlessly.
    wall = [P.Obstacle((842.5, 700.0), 120.0, 30),
            P.Obstacle((400.0, 700.0), 120.0, 30)]
    m3, _ = _mission(wall)
    m3.pose.xy = G.HOME_XY
    check("the rover is NOT touching anything there",
          P.worst_gap_mm(G.HOME_XY, G.HOME_XY, wall) > P.MIN_GAP_MM,
          "%.0fmm" % P.worst_gap_mm(G.HOME_XY, G.HOME_XY, wall))
    check("but no route exists through the gap",
          P.solve(G.HOME_XY, 90.0, G.ZONES["M2"], wall, M.ARRIVE_MM,
                  step_mm=20.0) is None)
    m3.drive = D()
    r3 = M.MissionResult()
    did3 = m3._recover_room(r3, wall, G.ZONES["M2"])
    check("a too-narrow arena is named as such", not did3
          and "too narrow" in (r3.failed_at or ""), r3.failed_at)


def test_refix_uses_zones_not_the_obstacle():
    print("live: re-fix on the ZONES, because the obstacle is what moves")
    from fpms_rover2 import mission as M
    import inspect
    src = inspect.getsource(M.Mission._refix_from_zones)
    check("it iterates the fixed zones", "G.ZONES.items()" in src)
    check("and never the obstacle map", "_obstacles" not in src)
    check("it needs two of them", "len(seen) < 2" in src)
    check("and is quiet, not fatal, when it cannot", "return False" in src)

    # a turn displaces the body by an unpredictable amount; the re-fix must
    # recover it from two sightings
    m1, m2 = G.ZONES["M1"], G.ZONES["M2"]
    truth = (520.0, 640.0)
    p = E.PoseEstimator(xy=(520.0 + 148.0, 640.0), heading_deg=100.0)
    check("the pose is 148mm out - the worst turn measured",
          abs(G.dist_mm(p.xy, truth) - 148.0) < 1.0)
    b1 = G.diff_deg(G.bearing_deg(truth, m1), 100.0)
    ok, why = p.fix_from_two(m1, G.dist_mm(truth, m1),
                             m2, G.dist_mm(truth, m2), b1)
    check("two zone ranges recover it", ok, why)
    check("to within a millimetre", G.dist_mm(p.xy, truth) < 2.0,
          "%.0fmm out" % G.dist_mm(p.xy, truth))

    # the zones are far apart, so the mirror solution is never ambiguous
    check("M1 and M2 are well separated", G.dist_mm(m1, m2) > 400.0,
          "%.0fmm apart" % G.dist_mm(m1, m2))

    # and the model stays OFF, because the arc is not one arc
    check("the arc is deliberately not modelled", G.ARC_ICR_DEG is None)


def test_return_is_the_outbound_negated():
    print("mission: + becomes -, with nothing added")
    from fpms_rover2 import mission as M
    check("no retrace multiplier exists anywhere",
          not any("RETRACE_EXTRA" in n for n in dir(M)))
    src = open(os.path.join(os.path.dirname(os.path.dirname(
        os.path.abspath(__file__))), "fpms_rover2", "mission.py")).read()
    check("no 1.30 inflation in the return", "1.30" not in src.split("RETURN")[-1])
    check("no post-spray floor", "POST_SPRAY_MIN" not in src)


if __name__ == "__main__":
    for fn in [test_geometry, test_planner_obstacle_anywhere,
               test_planner_ranks_by_length, test_planner_excludes_the_target,
               test_planner_reports_the_impossible,
               test_zone_exclusion_is_reported_not_silent,
               test_planner_says_when_it_is_impossible,
               test_floor_guard_survives_the_dropout,
               test_floor_guard_dedupes_on_stamp,
               test_turn_never_refuses_the_way_home,
               test_turn_guard_reasons_about_the_arc,
               test_turn_away_is_allowed_below_the_floor,
               test_turn_budget_covers_a_shortened_turn,
               test_reverse_has_its_own_stop_distance,
               test_corridor_ignores_things_beside_the_body,
               test_corridor_is_a_box,
               test_arc_displacement_model,
               test_rotation_match, test_gyro_gates_the_match,
               test_gyro_sign_is_learned_not_assumed,
               test_odometry_scales_are_separate,
               test_learned_store_is_bounded,
               test_zone_sighting_uses_the_known_radius,
               test_two_landmark_fix,
               test_landmark_fix_is_gated,
               test_back_until_abeam,
               test_return_aims_at_waypoints_not_vectors,
               test_live_watchdog_sees_the_world_move,
               test_live_watchdog_measures_from_where_the_rover_is,
               test_live_replan_is_bounded,
               test_live_replan_loop_recovers,
               test_recover_room_backs_off,
               test_refix_uses_zones_not_the_obstacle,
               test_return_is_the_outbound_negated]:
        fn()
    print()
    if FAILS:
        print("%d FAILED: %s" % (len(FAILS), ", ".join(FAILS)))
        sys.exit(1)
    print("all passed")
