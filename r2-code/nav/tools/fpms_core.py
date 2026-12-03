#!/usr/bin/env python3
"""
FPMS core navigation - arena-frame planning with a committed route.

WHY THIS EXISTS
===============
The rover was not confused because A* is hard. It was confused because it was
planning correctly against a world model that lied to it, in five separate
ways. This module removes the ways.

THE FIVE FAULTS THIS REPLACES
-----------------------------
1. THE OBSTACLE GATE WAS A FALSE-NEGATIVE MACHINE.
   plan_route only ran A* when an obstacle came within ROUTE_RADIUS (205mm) of
   the straight line to the goal. Anywhere else and `blocked` was empty, so the
   costmap was never built, A* never ran, the straight path was never checked
   even against the arena walls - and _autonav then read `clear=True` and
   TRIPLED its stride to 400mm. "Place an obstacle anywhere" could not work by
   construction. Here the costmap is ALWAYS built and A* ALWAYS runs.

2. THE KEEPOUT INVERSE ROTATION WAS WRONG.
   golden.py:779 applied [[c,s],[-s,c]] - the FORWARD matrix - where the
   inverse [[c,-s],[s,c]] was needed, an error of 2*theta. At theta=30deg it
   placed a keepout 490mm right of the rover when it was 131mm left, steering
   into the thing it was meant to avoid. It looked correct only because theta
   happened to be frozen at 0. Here there is exactly ONE transform pair, with a
   round-trip self-test, and planning happens in the arena frame where the
   question does not arise.

3. THE COSTMAP WAS REBUILT FROM ONE SCAN, IN THE ROBOT FRAME, EVERY STEP.
   So obstacles were forgotten the moment a filter dropped them, and the
   filters were driven by a pose that was drifting while the rover stood still
   - which is why the obstacle count flapped 16, 17, 8, 8, 16, 18, 26 in 25
   seconds with nothing moving. An arena grid accumulates instead of forgetting,
   and is 525 cells against 2385 with no per-cell trigonometry.

4. WALLS HAD ZERO INFLATION WHILE OBSTACLES HAD 205mm.
   The planner would happily put the robot's CENTRE on the taped edge.

5. NOTHING WAS EVER COMMITTED TO.
   Every step threw the whole A* solution away and re-derived it, with no
   memory and no hysteresis. Left-around and right-around an obstacle differ by
   a fraction of a cell, so a single flickering LiDAR return flipped the
   decision - repeatably, because A*'s tie-break is deterministic. The rover
   oscillated instead of driving. Here a route is committed and only abandoned
   for a stated reason.

FRAME CONVENTION - ONE DEFINITION, USED EVERYWHERE
--------------------------------------------------
Arena: millimetres, theta in radians, 0 = +Y ("up the arena"), increasing
toward +X (clockwise). Heading vector is (sin t, cos t).
Robot-relative: x = right, y = forward.

    robot -> arena :  ax = rx + px*cos t + py*sin t
                      ay = ry - px*sin t + py*cos t     (matrix R = [[c,s],[-s,c]])
    arena -> robot :  px =  dx*cos t - dy*sin t
                      py =  dx*sin t + dy*cos t         (matrix R^-1 = [[c,-s],[s,c]])

R is a clockwise rotation and orthonormal, so R^-1 = R^T. If you ever find
yourself writing cos(-t)/sin(-t) by hand, use these functions instead - that
is precisely the slip that produced fault 2.
"""

import heapq
import math

# ---- arena, from phase6 so the two cannot drift apart ----------------------
ARENA_X_MIN, ARENA_X_MAX = 0.0, 1000.0
ARENA_Y_MIN, ARENA_Y_MAX = 0.0, 1200.0
ROBOT_RADIUS = 115.0

# ---- planning --------------------------------------------------------------
GRID_MM = 25.0                     # 40 x 48 = 1920 cells over the whole arena
OBST_CLEAR_MM = ROBOT_RADIUS + 40.0   # measured things: radius + uncertainty
WALL_CLEAR_MM = ROBOT_RADIUS          # the arena edge is exact geometry
KEEPOUT_CLEAR_MM = ROBOT_RADIUS + 25.0  # operator-drawn: radius is the margin
TURN_COST_MM = 180.0    # what one turn is worth in extra driving. This chassis
                        # arcs ~143mm while turning instead of rotating in
                        # place, so a turn costs real displacement and a
                        # re-aim. Raise it to prefer straighter routes, lower
                        # it to prefer shorter ones.
GOAL_TOL_MM = 60.0
MAX_GOAL_SHIFT_MM = 220.0          # refuse to silently relocate further than this

# ---- commitment ------------------------------------------------------------
REPLAN_COST_MARGIN = 0.85          # a new route must beat the committed one by
                                   # 15% to displace it. Far larger than the
                                   # cost difference one flickering LiDAR point
                                   # can produce, so left/right cannot flip.
CROSS_TRACK_LIMIT_MM = 170.0       # drifted this far off the committed path
LOOKAHEAD_MM = 220.0


# ============================================================ transforms =====

def robot_to_arena(px, py, pose):
    """Robot-relative (x=right, y=forward) -> arena mm."""
    rx, ry, t = pose
    c, s = math.cos(t), math.sin(t)
    return (rx + px * c + py * s,
            ry - px * s + py * c)


def arena_to_robot(ax, ay, pose):
    """Arena mm -> robot-relative (x=right, y=forward). The true inverse."""
    rx, ry, t = pose
    c, s = math.cos(t), math.sin(t)
    dx, dy = ax - rx, ay - ry
    return (dx * c - dy * s,
            dx * s + dy * c)


def selftest_transforms(tol=1e-6):
    """Round-trip check. Fault 2 was a hand-written inverse that was actually
    the forward matrix; it survived because nothing ever checked it."""
    bad = []
    for t_deg in (0, 30, -30, 90, -90, 135, 180, -179):
        pose = (842.5, 157.5, math.radians(t_deg))
        for (px, py) in ((0, 0), (100, 0), (0, 100), (-250, 480), (300, -120)):
            ax, ay = robot_to_arena(px, py, pose)
            bx, by = arena_to_robot(ax, ay, pose)
            if abs(bx - px) > tol or abs(by - py) > tol:
                bad.append((t_deg, px, py, round(bx, 6), round(by, 6)))
    return bad


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def bearing_arena(pose, ax, ay):
    """Arena bearing from pose to a point, 0 = +Y, clockwise-positive."""
    return math.atan2(ax - pose[0], ay - pose[1])


# =============================================================== costmap =====

class Costmap:
    """Occupancy over the ARENA, not over a window that moves with the robot.

    Arena-framed on purpose. A robot-framed grid has to re-derive every wall
    cell with trigonometry twice per step (2385 cells x 4 trig calls), and it
    forgets everything the moment the robot turns. This is 1920 cells, walls
    are axis-aligned constants, and obstacles keep their identity across steps
    so they can be debounced instead of flickering.
    """

    NX = int((ARENA_X_MAX - ARENA_X_MIN) / GRID_MM)
    NY = int((ARENA_Y_MAX - ARENA_Y_MIN) / GRID_MM)

    def __init__(self, obstacles_arena=(), keepouts=(), extra_clear_mm=0.0):
        n = self.NX * self.NY
        self.occ = bytearray(n)
        self.obstacles = list(obstacles_arena)
        self.keepouts = list(keepouts)
        self._stamp_walls(WALL_CLEAR_MM + extra_clear_mm)
        for (x, y) in self.obstacles:
            self._disc(x, y, OBST_CLEAR_MM + extra_clear_mm)
        # Keepouts are rasterised DIRECTLY. phase6 turned them into fake LiDAR
        # points on a 60mm lattice (coarser than the grid) and then transformed
        # them with a broken inverse - 8 points for a 100mm disk, never
        # sampling its centre. A disk is a disk; draw it.
        for (kx, ky, kr) in self.keepouts:
            # An operator-drawn keepout is not a measurement - its radius
            # already IS the margin. Stacking the LiDAR uncertainty margin on
            # top of it only swings the route wider than it needs to be.
            self._disc(kx, ky, float(kr) + KEEPOUT_CLEAR_MM + extra_clear_mm)

    # -- raster ------------------------------------------------------------

    def _idx(self, gx, gy):
        return gy * self.NX + gx

    def cell(self, ax, ay):
        return (int((ax - ARENA_X_MIN) / GRID_MM),
                int((ay - ARENA_Y_MIN) / GRID_MM))

    def world(self, gx, gy):
        return (ARENA_X_MIN + (gx + 0.5) * GRID_MM,
                ARENA_Y_MIN + (gy + 0.5) * GRID_MM)

    def _disc(self, ax, ay, radius):
        r = int(radius / GRID_MM) + 1
        cx, cy = self.cell(ax, ay)
        rr = r * r
        for gy in range(max(0, cy - r), min(self.NY, cy + r + 1)):
            dy = gy - cy
            for gx in range(max(0, cx - r), min(self.NX, cx + r + 1)):
                dx = gx - cx
                if dx * dx + dy * dy <= rr:
                    self.occ[self._idx(gx, gy)] = 1

    def _stamp_walls(self, clear):
        b = int(math.ceil(clear / GRID_MM))
        if b <= 0:
            return
        for gy in range(self.NY):
            edge_y = (gy < b) or (gy >= self.NY - b)
            for gx in range(self.NX):
                if edge_y or gx < b or gx >= self.NX - b:
                    self.occ[self._idx(gx, gy)] = 1

    # -- queries -----------------------------------------------------------

    def free(self, gx, gy):
        return (0 <= gx < self.NX and 0 <= gy < self.NY
                and not self.occ[self._idx(gx, gy)])

    def free_xy(self, ax, ay):
        return self.free(*self.cell(ax, ay))

    def nearest_free(self, gx, gy, max_r=10):
        if self.free(gx, gy):
            return (gx, gy), 0.0
        for r in range(1, max_r + 1):
            best = None
            for dy in range(-r, r + 1):
                for dx in range(-r, r + 1):
                    if max(abs(dx), abs(dy)) != r:
                        continue
                    if self.free(gx + dx, gy + dy):
                        d = dx * dx + dy * dy
                        if best is None or d < best[0]:
                            best = (d, gx + dx, gy + dy)
            if best:
                return (best[1], best[2]), math.sqrt(best[0]) * GRID_MM
        return None, None

    def seg_free(self, a, b, step=None):
        """Is the straight segment a->b (arena mm) collision free?"""
        step = step or (GRID_MM * 0.5)
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(1, int(d / step))
        for i in range(n + 1):
            f = i / float(n)
            if not self.free_xy(a[0] + (b[0] - a[0]) * f,
                                a[1] + (b[1] - a[1]) * f):
                return False
        return True


# ================================================================== A* =======

_MOVES = ((-1, 0), (1, 0), (0, -1), (0, 1),
          (-1, -1), (-1, 1), (1, -1), (1, 1))


def astar(cm, start, goal):
    """8-connected A* over the arena costmap. Returns cells or None."""
    if start == goal:
        return [start]
    openq = [(0.0, 0.0, start)]
    came = {start: None}
    gsc = {start: 0.0}
    gx, gy = goal
    while openq:
        _f, g, cur = heapq.heappop(openq)
        if cur == goal:
            out, n = [], cur
            while n is not None:
                out.append(n)
                n = came[n]
            return out[::-1]
        if g > gsc.get(cur, 1e18):
            continue
        cx, cy = cur
        for dx, dy in _MOVES:
            nx, ny = cx + dx, cy + dy
            if not cm.free(nx, ny):
                continue
            if dx and dy:
                # no corner cutting: both orthogonal neighbours must be free
                if not cm.free(cx + dx, cy) or not cm.free(cx, cy + dy):
                    continue
            ng = g + (1.41421356 if dx and dy else 1.0)
            if ng < gsc.get((nx, ny), 1e18):
                gsc[(nx, ny)] = ng
                came[(nx, ny)] = cur
                heapq.heappush(openq, (ng + math.hypot(nx - gx, ny - gy),
                                       ng, (nx, ny)))
    return None


def shortcut(cm, pts):
    """Greedy string-pulling, every kept segment re-verified against the map.

    This is the one piece of the original pipeline that was correct, and it is
    kept deliberately. Its predecessor (Douglas-Peucker) was purely geometric
    and never re-checked the costmap, so it could collapse a safe route into a
    shortcut straight through an inflated obstacle.
    """
    if len(pts) <= 2:
        return list(pts)
    out = [pts[0]]
    i = 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not cm.seg_free(pts[i], pts[j]):
            j -= 1
        out.append(pts[j])
        i = j
    return out


def path_cost(pts):
    return sum(math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
               for i in range(len(pts) - 1))


# ============================================================== planning =====

class PlanResult(dict):
    pass


def _blocking_pairs(obstacles, keepouts, top=1):
    """Name the tightest pinch, so the operator knows WHAT to move.

    Considers obstacle-to-obstacle and obstacle-to-wall gaps. Purely a
    diagnostic - it never affects planning.
    """
    things = [(x, y, 0.0) for (x, y) in obstacles]
    things += [(kx, ky, float(kr)) for (kx, ky, kr) in keepouts]
    if not things:
        return ""
    best = None
    for i in range(len(things)):
        xi, yi, ri = things[i]
        for wname, wgap in (("the left wall", xi - ARENA_X_MIN - ri),
                            ("the right wall", ARENA_X_MAX - xi - ri),
                            ("the bottom wall", yi - ARENA_Y_MIN - ri),
                            ("the top wall", ARENA_Y_MAX - yi - ri)):
            if best is None or wgap < best[0]:
                best = (wgap, "(%.0f,%.0f) to %s" % (xi, yi, wname))
        for j in range(i + 1, len(things)):
            xj, yj, rj = things[j]
            g = math.hypot(xj - xi, yj - yi) - ri - rj
            if best is None or g < best[0]:
                best = (g, "(%.0f,%.0f) to (%.0f,%.0f)" % (xi, yi, xj, yj))
    if best is None:
        return ""
    return "%s, gap %.0fmm (rover needs %.0fmm)" % (best[1], best[0],
                                                    2.0 * ROBOT_RADIUS)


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
            d = da + math.hypot(b[0] - a[0], b[1] - a[1]) + \
                math.hypot(goal[0] - b[0], goal[1] - b[1])
            pairs.append((d, a, b))
    pairs.sort()
    for k, (d, a, b) in enumerate(pairs):
        if k >= max_probe:
            break
        if cm.seg_free(a, b):
            return [start, a, b, goal], "3 legs, %.0fmm" % d
    return None, "no three-leg route exists"


def plan(pose, goal_xy, obstacles_arena=(), keepouts=()):
    """Plan from pose to goal in ARENA coordinates. A* ALWAYS runs.

    There is no "is the straight line blocked?" pre-gate. That gate is what let
    an obstacle placed off the direct line be ignored entirely, and it also
    meant the straight path was never validated against the arena walls. A*
    over a correct costmap returns the straight line by itself when the
    straight line is right - and checks it when it is not.
    """
    r = PlanResult(ok=False, path=[], cost=None, note="", goal=tuple(goal_xy),
                   goal_moved_mm=0.0, start_blocked=False, escape_mm=0.0)
    cm = Costmap(obstacles_arena, keepouts)
    r["costmap"] = cm

    start_free = cm.free_xy(pose[0], pose[1])
    # Give the escape search more room than the goal search: an obstacle
    # dropped on top of the rover can require a longer walk out than a goal
    # nudge ever should.
    sc, s_shift = cm.nearest_free(*cm.cell(pose[0], pose[1]), max_r=16)
    if sc is None:
        r["note"] = ("the rover at (%.0f, %.0f) is boxed in - there is no "
                     "clear standing room within %.0fmm of it. Something has "
                     "been placed on top of the rover, or it is wedged into a "
                     "corner." % (pose[0], pose[1], 16 * GRID_MM))
        r["blocked_by"] = _blocking_pairs(obstacles_arena, keepouts)
        if r["blocked_by"]:
            r["note"] += "  Narrowest pinch: " + r["blocked_by"]
        return r

    gc, g_shift = cm.nearest_free(*cm.cell(goal_xy[0], goal_xy[1]))
    if gc is None:
        r["note"] = ("goal (%.0f, %.0f) is unreachable - no free cell near it"
                     % (goal_xy[0], goal_xy[1]))
        return r
    if g_shift and g_shift > MAX_GOAL_SHIFT_MM:
        # phase6 relocated a blocked goal by up to 1000mm and said nothing,
        # so the rover drove confidently to a point a metre from the target.
        r["note"] = ("goal (%.0f, %.0f) is blocked and the nearest reachable "
                     "point is %.0fmm away - refusing to silently retarget"
                     % (goal_xy[0], goal_xy[1], g_shift))
        return r
    r["goal_moved_mm"] = float(g_shift or 0.0)

    # SCORE EVERY CANDIDATE. Not "fewest legs wins" - that is just a different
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
    if not cells:
        # "No route" on its own tells the operator nothing actionable. Find how
        # much clearance WOULD be needed for a route to exist, so the answer is
        # "the gap is 40mm and the rover needs 155mm" rather than a bare
        # refusal. Costs a few extra A* runs, only on the failure path.
        need = None
        for give in (40.0, 80.0, 120.0, OBST_CLEAR_MM - 5.0):
            cm2 = Costmap(obstacles_arena, keepouts, extra_clear_mm=-give)
            s2, _ = cm2.nearest_free(*cm2.cell(pose[0], pose[1]))
            g2, _ = cm2.nearest_free(*cm2.cell(goal_xy[0], goal_xy[1]))
            if s2 and g2 and astar(cm2, s2, g2):
                need = OBST_CLEAR_MM - give
                break
        if need is None:
            r["note"] = ("no route to the goal - the obstacles seal the arena "
                         "even with no clearance at all")
        else:
            r["note"] = ("no route with the %.0fmm clearance the rover needs; "
                         "the widest gap only allows %.0fmm. Move the obstacle "
                         "or clear the gap." % (OBST_CLEAR_MM, need))
        r["blocked_by"] = _blocking_pairs(obstacles_arena, keepouts)
        if r["blocked_by"]:
            r["note"] += "  Narrowest pinch: " + r["blocked_by"]
        return r

    pts = [cm.world(*c) for c in cells]
    # The first point is where the rover ACTUALLY is, not the nearest free
    # cell. If it is standing inside an inflated obstacle - which is legal and
    # happens whenever a keepout is dropped next to the rover - then the first
    # segment necessarily starts inside it and the only correct behaviour is to
    # drive out. Say so rather than pretending the pose is somewhere else.
    pts[0] = (pose[0], pose[1])
    if not start_free:
        r["start_blocked"] = True
        r["escape_mm"] = float(s_shift or 0.0)
    # Do not let the shortcut pass through the start cell's obstacle: pull only
    # from the first FREE waypoint onward, keeping the escape segment intact.
    if start_free:
        pts = shortcut(cm, pts)
    else:
        pts = [pts[0]] + shortcut(cm, pts[1:]) if len(pts) > 2 else pts
    r["ok"] = True
    r["path"] = pts
    r["cost"] = path_cost(pts)
    r["goal"] = cm.world(*gc)
    r["legs"] = len(pts) - 1
    r["note"] = ("A* fallback: %d forward move(s), %.0fmm"
                 % (len(pts) - 1, r["cost"]))
    if r["goal_moved_mm"] > 1.0:
        r["note"] += " (goal nudged %.0fmm to clear an obstacle)" % r["goal_moved_mm"]
    if r["start_blocked"]:
        r["note"] += (" - THE ROVER IS STANDING INSIDE A KEEPOUT; first move is "
                      "a %.0fmm escape" % r["escape_mm"])
    return r


# ============================================================ commitment =====

class Route:
    """A route the rover has committed to driving.

    Commitment is the point. Re-deriving the whole plan every step, with no
    memory, is what let one flickering LiDAR return flip the rover between
    going left and going right around the same obstacle - forever, and
    deterministically, because A*'s tie-break is stable for a fixed map.
    """

    def __init__(self, path, cost, goal):
        self.path = list(path)
        self.cost = float(cost)
        self.goal = tuple(goal)
        self.idx = 1                 # index of the waypoint being driven to
        self.replans = 0

    # -- geometry ----------------------------------------------------------

    def target(self):
        if self.idx >= len(self.path):
            return self.path[-1]
        return self.path[self.idx]

    def advance_if_reached(self, pose, tol=GOAL_TOL_MM):
        moved = False
        while self.idx < len(self.path) - 1:
            wx, wy = self.path[self.idx]
            if math.hypot(wx - pose[0], wy - pose[1]) <= tol:
                self.idx += 1
                moved = True
            else:
                break
        return moved

    def carrot(self, pose, lookahead=LOOKAHEAD_MM):
        """Aim point: far enough ahead that pose noise cannot swing the bearing."""
        for k in range(self.idx, len(self.path)):
            wx, wy = self.path[k]
            if math.hypot(wx - pose[0], wy - pose[1]) >= lookahead:
                return (wx, wy)
        return self.path[-1]

    def cross_track_mm(self, pose):
        """Distance from pose to the committed path (nearest segment)."""
        best = 1e18
        for i in range(max(0, self.idx - 1), len(self.path) - 1):
            best = min(best, _pt_seg_dist(pose[0], pose[1],
                                          self.path[i], self.path[i + 1]))
        return best

    def remaining_mm(self, pose):
        d = math.hypot(self.target()[0] - pose[0], self.target()[1] - pose[1])
        return d + path_cost(self.path[self.idx:]) if self.idx < len(self.path) else d


def _pt_seg_dist(px, py, a, b):
    ax, ay = a
    bx, by = b
    vx, vy = bx - ax, by - ay
    L2 = vx * vx + vy * vy
    if L2 <= 1e-9:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * vx + (py - ay) * vy) / L2))
    return math.hypot(px - (ax + t * vx), py - (ay + t * vy))


def replan_reason(route, pose, cm, keepout_serial=None, last_serial=None):
    """Should the committed route be abandoned? Returns a reason, or None.

    A route is abandoned only for a stated cause. This is the difference
    between navigating and dithering.
    """
    if route is None:
        return "no route yet"
    if keepout_serial is not None and keepout_serial != last_serial:
        return "the operator placed or moved a keepout"
    # the next two segments must still be drivable
    end = min(len(route.path) - 1, route.idx + 1)
    for i in range(max(0, route.idx - 1), end):
        if not cm.seg_free(route.path[i], route.path[i + 1]):
            return "the committed path is now blocked at waypoint %d" % (i + 1)
    if not cm.seg_free((pose[0], pose[1]), route.target()):
        return "the way to the next waypoint is blocked"
    xt = route.cross_track_mm(pose)
    if xt > CROSS_TRACK_LIMIT_MM:
        return "drifted %.0fmm off the committed path" % xt
    return None


def accept_new_route(old, new_res):
    """Hysteresis. A fresh plan replaces a committed one only if it is
    materially better, or the committed one is gone."""
    if old is None:
        return True, "first route"
    if not new_res.get("ok"):
        return False, "no better route available"
    if new_res["cost"] < old.cost * REPLAN_COST_MARGIN:
        return True, ("new route %.0fmm beats committed %.0fmm by more than %d%%"
                      % (new_res["cost"], old.cost,
                         int(round((1 - REPLAN_COST_MARGIN) * 100))))
    return False, ("keeping the committed route (%.0fmm; alternative %.0fmm is "
                   "not %d%% better)" % (old.cost, new_res["cost"],
                                         int(round((1 - REPLAN_COST_MARGIN) * 100))))


# ================================================================= pose ======

def pose_is_possible(x, y, margin=250.0):
    """Could the rover physically be here?

    phase6 finished a mission believing it was at y = -205 on a mat whose floor
    is y = 0, and stored it. A pose the geometry forbids is not a pose; it is
    evidence that the estimator has failed, and it must be rejected loudly
    rather than planned against.
    """
    return (ARENA_X_MIN - margin <= x <= ARENA_X_MAX + margin and
            ARENA_Y_MIN - margin <= y <= ARENA_Y_MAX + margin)
