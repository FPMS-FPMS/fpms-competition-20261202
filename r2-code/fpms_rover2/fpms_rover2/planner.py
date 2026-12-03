"""Shortest two-turn route to a fixed coordinate, around an obstacle anywhere.

THE SHAPE IS FIXED, THE NUMBERS ARE NOT
---------------------------------------
The operator's requirement is two strong turns and two straight moves. So the
planner does not search over paths of arbitrary shape - it searches for the
one free parameter a two-leg path has: where the ELBOW goes. Everything else
falls out of it.

    HOME --(leg 1)--> ELBOW --(leg 2)--> stop, `arrive_mm` short of the target

RANK BY TOTAL LENGTH, NOT BY FIRST-TURN SIZE
--------------------------------------------
An earlier build ranked candidates by smallest opening turn. It chose a 910mm
first leg to save a few degrees, drove most of the way across the arena, and
the operator's report was "it went forward too much on the first movement to
the zone and messed up everything". Shortest TOTAL path, subject to clearance,
is the rule. A bigger turn is cheap; the turn is one burst either way.

CLEARANCE IS MEASURED FROM THE BODY
-----------------------------------
Not from the scanner. A leg is legal when the BODY-to-obstacle gap along it is
at least `want_gap_mm`. That is `point_to_segment` minus the obstacle radius
minus the body half-width - and the body half-width comes from geometry.py, so
when the rover is re-measured this follows automatically.

THE TARGET IS NOT AN OBSTACLE
-----------------------------
The M2 vase is a solid object to the scanner, so it clusters like any hazard.
Planning around your own target produces the route the rover drove on
2026-09-03, which went nowhere near M2. Any cluster within `exclude_mm` of a
known zone is that zone. The vase measures 263mm across, so 250 was too small
and let it through - 320 is the number that works.
"""
import math

from . import geometry as G


# --- tuning ----------------------------------------------------------------
WANT_GAP_MM = 120.0        # body-to-obstacle clearance the solver aims for.
                           # OPERATOR asked for 200 on the route sketch. With
                           # an obstacle 510mm dead ahead of HOME and the body
                           # correctly 130mm half-width, the BEST any two-leg
                           # route achieves is 196mm - and only with the elbow
                           # hard against the keep-out wall and turn 2 at
                           # -101 deg. 200 is not a tuning problem, it is
                           # geometrically unavailable from that start. 120 is
                           # achievable and keeps both turns gentle.
MIN_GAP_MM = 85.0          # hard floor. Below this the route is rejected
                           # outright rather than driven "carefully".
ZONE_EXCLUDE_MM = 320.0    # a cluster this close to a known zone IS that zone
OBSTACLE_R_MIN_MM = 80.0   # never trust a hazard smaller than this
OBSTACLE_R_MAX_MM = 400.0  # nor treat one cluster as bigger than this
MERGE_MM = 260.0           # two detections closer than this are ONE object
MIN_LEG_MM = 80.0          # a "leg" shorter than this is not a leg
ELBOW_STEP_MM = 10.0       # search resolution for the elbow
PIVOT_RADIUS_MM = G.PIVOT_RADIUS_MM
ELBOW_ARC_MARGIN = 1.0     # how much of the turn's sweep the elbow must have
                           # room for, on top of the normal clearance.
                           #
                           # THE ELBOW IS WHERE THE ROVER TURNS, AND TURNING
                           # MOVES IT. The route guaranteed clearance along
                           # the two LEGS and said nothing about the corner
                           # between them - but this chassis does not pivot,
                           # it arcs about a 143mm radius, so a 51 degree
                           # turn sweeps the body 123mm sideways while
                           # standing still.
                           #
                           # Run 203 is the arithmetic: the elbow had 161mm
                           # of computed clearance, TURN 2 was -50.8 degrees
                           # and swept 123mm, leaving 38mm - and the obstacle
                           # measured 71-81mm from the body afterwards. The
                           # "80mm of accumulated drift" was never drift. It
                           # was a turn nobody had budgeted for.


class Obstacle:
    __slots__ = ("xy", "radius_mm", "n_returns")

    def __init__(self, xy, radius_mm, n_returns=0):
        self.xy = xy
        self.radius_mm = max(OBSTACLE_R_MIN_MM,
                             min(OBSTACLE_R_MAX_MM, radius_mm))
        self.n_returns = n_returns

    def __repr__(self):
        return "Obstacle((%.0f, %.0f), r=%.0f, n=%d)" % (
            self.xy[0], self.xy[1], self.radius_mm, self.n_returns)


class Route:
    """A solved two-turn route. All angles arena degrees, all lengths mm."""

    __slots__ = ("start", "start_heading", "elbow", "stop", "target",
                 "turn1_deg", "leg1_mm", "turn2_deg", "leg2_mm", "gap_mm")

    def __init__(self, start, start_heading, elbow, stop, target,
                 turn1_deg, leg1_mm, turn2_deg, leg2_mm, gap_mm):
        self.start = start
        self.start_heading = start_heading
        self.elbow = elbow
        self.stop = stop
        self.target = target
        self.turn1_deg = turn1_deg
        self.leg1_mm = leg1_mm
        self.turn2_deg = turn2_deg
        self.leg2_mm = leg2_mm
        self.gap_mm = gap_mm

    @property
    def total_mm(self):
        return self.leg1_mm + self.leg2_mm

    @property
    def legs(self):
        """[(bearing, mm), ...] in the order driven. The return retraces this
        list backwards with the SIGN FLIPPED - same bearings, same distances,
        driven in reverse. No fudge factor is applied on the way back."""
        b1 = G.norm_deg(self.start_heading + self.turn1_deg)
        b2 = G.norm_deg(b1 + self.turn2_deg)
        return [(b1, self.leg1_mm), (b2, self.leg2_mm)]

    def describe(self):
        b1 = G.norm_deg(self.start_heading + self.turn1_deg)
        b2 = G.norm_deg(b1 + self.turn2_deg)
        return "\n".join([
            "  TURN 1   %+6.1f deg   heading %+6.1f -> %+6.1f" % (
                self.turn1_deg, self.start_heading, b1),
            "  MOVE 1   %6.0f mm     to elbow (%.0f, %.0f)" % (
                self.leg1_mm, self.elbow[0], self.elbow[1]),
            "  TURN 2   %+6.1f deg   heading %+6.1f -> %+6.1f" % (
                self.turn2_deg, b1, b2),
            "  MOVE 2   %6.0f mm     to stop (%.0f, %.0f)" % (
                self.leg2_mm, self.stop[0], self.stop[1]),
            "  ------   %6.0f mm total, worst body clearance %.0f mm" % (
                self.total_mm, self.gap_mm),
        ])


def merge_clusters(clusters):
    """Fold detections closer than MERGE_MM into single objects."""
    out = []
    for c in sorted(clusters, key=lambda o: -o.n_returns):
        for m in out:
            if G.dist_mm(c.xy, m.xy) < MERGE_MM:
                # keep the better-supported centre, widen to cover both
                span = G.dist_mm(c.xy, m.xy)
                m.radius_mm = min(OBSTACLE_R_MAX_MM,
                                  max(m.radius_mm, c.radius_mm + span * 0.5))
                m.n_returns += c.n_returns
                break
        else:
            out.append(Obstacle(c.xy, c.radius_mm, c.n_returns))
    return out


def drop_zones(clusters, zones=None, dropped=None):
    """Remove clusters that are actually a known zone.

    The target is a physical object. Hazard scoring must not see it, or the
    planner routes around the thing it was sent to.

    KNOWN LIMITATION, AND IT IS A REAL ONE. ZONE_EXCLUDE_MM has to be 320
    because the vase measures 263mm across and 250 let it through. The cost is
    that a GENUINE obstacle parked within 320mm of the target is indis-
    tinguishable from the target and is dropped here. Nothing in the planner
    can fix that - the two objects are the same size at the same place. What
    covers it is the drive-time floor guard, which does not care what an
    object is called, only that it is 200mm from the nose.

    So: pass `dropped` (a list) and SAY what was dropped. A cluster removed
    silently is exactly the kind of invisible decision that costs a run.
    """
    z = G.ZONES if zones is None else zones
    keep = []
    for c in clusters:
        for name, xy in z.items():
            if G.dist_mm(c.xy, xy) <= ZONE_EXCLUDE_MM:
                if dropped is not None:
                    dropped.append((c, name, G.dist_mm(c.xy, xy)))
                break
        else:
            keep.append(c)
    return keep


def worst_gap_mm(a, b, obstacles):
    """Smallest BODY-to-obstacle clearance along segment a-b. inf if clear."""
    worst = float("inf")
    for o in obstacles:
        d = G.point_to_segment_mm(o.xy, a, b)
        worst = min(worst, d - o.radius_mm - G.BODY_HALF_MM)
    return worst


def direct_gap_mm(start, target, obstacles, arrive_mm):
    """Clearance on the straight line, so we can say whether a detour is
    needed at all. A rover that can go straight should go straight."""
    b = G.bearing_deg(start, target)
    stop = G.project(target, b + 180.0, arrive_mm)
    return worst_gap_mm(start, stop, obstacles)


def solve(start, start_heading, target, obstacles, arrive_mm,
          want_gap_mm=WANT_GAP_MM, min_gap_mm=MIN_GAP_MM,
          step_mm=ELBOW_STEP_MM, report=None):
    """Shortest two-turn route, or None.

    The obstacle may be ANYWHERE - nothing here assumes it sits on the direct
    line, or in front, or to one side. The elbow search covers the whole
    legal floor, so a detour to the right is found exactly as readily as one
    to the left, and if the straight line is already clear the solver returns
    a degenerate route with a zero second turn.

    Returns the shortest candidate clearing `want_gap_mm`; if none does,
    the shortest clearing `min_gap_mm`; if none does, None.
    """
    dropped = []
    obstacles = merge_clusters(drop_zones(obstacles, dropped=dropped))
    if dropped and report is not None:
        for c, name, d in dropped:
            report("  cluster at (%.0f, %.0f) is %.0fmm from %s - "
                   "treated as the zone, NOT as an obstacle. If it is "
                   "really something else, only the drive-time floor "
                   "guard will see it." % (c.xy[0], c.xy[1], d, name))

    # If the direct line is clear there is nothing to solve. One turn, one
    # move. This is not a special case bolted on - it is what the search
    # returns anyway, but saying it explicitly keeps the route honest and
    # avoids a 10mm-elbow artefact from the grid.
    direct = direct_gap_mm(start, target, obstacles, arrive_mm)
    if direct >= want_gap_mm:
        b = G.bearing_deg(start, target)
        stop = G.project(target, b + 180.0, arrive_mm)
        d = G.dist_mm(start, stop)
        if d >= MIN_LEG_MM and G.inside_arena(stop):
            return Route(start, start_heading, stop, stop, target,
                         G.diff_deg(b, start_heading), d, 0.0, 0.0, direct)

    best_want = None
    best_min = None
    lo = G.EDGE_KEEP_MM
    n_x = int((G.ARENA_W_MM - 2 * lo) / step_mm) + 1
    n_y = int((G.ARENA_H_MM - 2 * lo) / step_mm) + 1

    for ix in range(n_x):
        ex = lo + ix * step_mm
        for iy in range(n_y):
            ey = lo + iy * step_mm
            elbow = (ex, ey)

            leg1 = G.dist_mm(start, elbow)
            if leg1 < MIN_LEG_MM:
                continue
            to_target = G.dist_mm(elbow, target)
            if to_target <= arrive_mm + MIN_LEG_MM:
                continue

            b2 = G.bearing_deg(elbow, target)
            stop = G.project(target, b2 + 180.0, arrive_mm)
            leg2 = G.dist_mm(elbow, stop)

            total = leg1 + leg2
            # cheap reject before the expensive clearance test
            if best_want is not None and total >= best_want.total_mm:
                continue

            gap = min(worst_gap_mm(start, elbow, obstacles),
                      worst_gap_mm(elbow, stop, obstacles))
            if gap < min_gap_mm:
                continue

            b1 = G.bearing_deg(start, elbow)
            # ROOM TO TURN, not just room to pass. The rover stands at the
            # elbow and sweeps arc_mm sideways getting onto the second
            # bearing, so the elbow needs that much clearance on top.
            turn2 = G.diff_deg(b2, b1)
            arc_mm = 2.0 * PIVOT_RADIUS_MM * abs(
                math.sin(math.radians(turn2) / 2.0))
            elbow_gap = worst_gap_mm(elbow, elbow, obstacles)
            if elbow_gap < min_gap_mm + ELBOW_ARC_MARGIN * arc_mm:
                continue

            r = Route(start, start_heading, elbow, stop, target,
                      G.diff_deg(b1, start_heading), leg1,
                      turn2, leg2, gap)

            if gap >= want_gap_mm:
                if best_want is None or total < best_want.total_mm:
                    best_want = r
            if best_min is None or total < best_min.total_mm:
                best_min = r

    return best_want or best_min


def best_achievable_gap_mm(start, target, obstacles, arrive_mm,
                           step_mm=ELBOW_STEP_MM):
    """The most clearance ANY two-leg route can get. Diagnostic.

    Worth printing whenever solve() falls back to min_gap: it answers "is this
    tight because the solver is bad, or because the arena is too narrow for
    what was asked?" - a question that cost a whole session once.
    """
    obstacles = merge_clusters(drop_zones(obstacles))
    best = -float("inf")
    lo = G.EDGE_KEEP_MM
    x = lo
    while x <= G.ARENA_W_MM - lo:
        y = lo
        while y <= G.ARENA_H_MM - lo:
            elbow = (x, y)
            if (G.dist_mm(start, elbow) >= MIN_LEG_MM
                    and G.dist_mm(elbow, target) > arrive_mm + MIN_LEG_MM):
                b2 = G.bearing_deg(elbow, target)
                stop = G.project(target, b2 + 180.0, arrive_mm)
                g = min(worst_gap_mm(start, elbow, obstacles),
                        worst_gap_mm(elbow, stop, obstacles))
                best = max(best, g)
            y += step_mm
        x += step_mm
    return best
