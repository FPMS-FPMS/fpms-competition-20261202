#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""FPMS grid planner -- occupancy grid + A* + string-pulling.  NO HARDWARE.

WHY THIS EXISTS
===============
`fpms_phase6_run.py` plans with `dia_plan`/`dia_solve`: a HARDCODED 2-joint
"diamond" (turn ~45, drive L1, turn ~90 the other way, drive L2, then LiDAR
dock).  Only `L1`, `L2` and which side it bulges are solved.  That is a
2-parameter family of shapes.  When the judges put a box where no diamond fits,
`dia_solve` returns None and phase6 REFUSES TO DRIVE -- the rover strands.
This happened again with the 4-blob cluster tested below.

This module replaces the fixed shape with a search.  If a route exists on the
grid, it is found; if none exists, that is reported as a fact, quickly, instead
of as a refusal that might just be the shape's fault.

WHAT WAS BORROWED, AND FROM WHERE
=================================
* A* structure -- AtsushiSakai/PythonRobotics, PathPlanning/AStar/a_star.py
  (https://github.com/AtsushiSakai/PythonRobotics/blob/master/PathPlanning/AStar/a_star.py)
  Borrowed verbatim in spirit: the `Node(x, y, cost, parent_index)` record, the
  open/closed dicts keyed by a flat grid index, "selects the node with minimum
  f(n) = cost + heuristic from the open set", the 8-move motion model with
  "4 cardinal directions with cost 1, and 4 diagonal movements with cost sqrt2",
  the Euclidean heuristic `d = w * math.hypot(n1.x-n2.x, n1.y-n2.y)`, and
  `calc_obstacle_map()` which precomputes "a 2D boolean grid marking cells
  within robot radius of obstacles, enabling efficient collision checks during
  planning".  CHANGED HERE: a binary heap instead of `min(open_set, key=...)`
  (that line is O(n) per pop and is the reason the reference implementation is
  slow), numpy-vectorised disc stamping instead of the O(cells x obstacles)
  double loop, and no-corner-cutting on diagonals.

* Inflation -- ROS `costmap_2d` / Nav2 inflation layer.  The idea taken is the
  standard costmap one: for a CIRCULAR robot you do not plan with a footprint,
  you grow every obstacle by the robot's inscribed/circumscribed radius and then
  plan a POINT through the grown map.  costmap_2d marks cells within the
  inscribed radius of an obstacle as lethal for exactly this reason.  Nav2 adds
  `inflation_radius` = that radius plus a configurable safety pad; `SAFETY_MM`
  here is that pad.  The cost gradient (`cost_scaling_factor`) is deliberately
  NOT copied -- a binary map is enough at this arena size and is far cheaper.

* String pulling -- the post-smoothing baseline that Daniel, Nash, Koenig &
  Felner compare against in "Theta*: Any-Angle Path Planning on Grids" (JAIR 39,
  arXiv:1401.3843).  They note grid paths "can be longer than true shortest
  paths in the terrain since their headings are artificially constrained", and
  that Theta* beats "A* with post-smoothed paths".  We take the post-smoothing
  anyway and NOT Theta*, on purpose: this robot drives STRAIGHT LEGS SEPARATED
  BY IN-PLACE TURNS, so what matters is FEW legs, not the last few millimetres
  of path length.  Theta* would cost more per replan and buy ~nothing here.
  The line-of-sight test is an Amanatides-Woo voxel walk, which visits EVERY
  cell the segment touches (a naive Bresenham does not, and can slip a path
  through a diagonal gap).

* The obstacle model (blob radius 50 mm), the robot radius (115 mm) and the
  no-physical-walls fact come from `fpms_phase6_run.py` (`DIA_LIDAR_OBS_R`,
  `DIA_ROBOT_R`) and from the operator.

THE ONE NON-OBVIOUS DESIGN DECISION
===================================
A cell is blocked if its CENTRE is within `R + half_cell_diagonal` of the
obstacle, not within `R`.  Every point of a cell lies within half a diagonal of
that cell's centre, so this makes the guarantee EXACT: if a segment only ever
touches free cells, then every point on it is more than `R` from every obstacle.
Without that term the grid is optimistic by up to 17.7 mm at a 25 mm cell, and
"the planner said clear" would not survive being measured.  It costs 17.7 mm of
reachability.  It is worth it.

ARENA MARGIN DEFAULTS TO ZERO, AND THAT IS DELIBERATE
=====================================================
The arena has NO PHYSICAL WALLS -- it is tape on the floor of a bigger room.
Crossing the line is a RULES failure, not a collision, so the boundary gets the
robot radius (the chassis must stay on the mat) and no extra safety pad, while
obstacles -- which are real boxes -- get radius + `SAFETY_MM`.  Padding the
boundary as hard as a box would put HOME itself out of bounds; see the tests.

Pure Python + numpy.  No ROS, no serial, no HTTP, no threads, no globals.
"""

import heapq
import math
import time

import numpy as np

__all__ = [
    "ARENA", "HOME", "M1", "M2", "ROBOT_R_MM", "SAFETY_MM", "CELL_MM",
    "BLOB_R_MM", "OccupancyGrid", "plan_route", "PlanResult",
    "polyline_obstacle_clearance", "polyline_arena_clearance",
]

# ------------------------------------------------------------------ geometry
ARENA = (0.0, 0.0, 1000.0, 1200.0)     # (x0, y0, x1, y1) mm, origin bottom-left
HOME = (842.5, 157.5)
M1 = (90.0, 1110.0)
M2 = (880.0, 1075.0)

ROBOT_R_MM = 115.0     # circumscribed radius, from DIA_ROBOT_R in phase6
SAFETY_MM = 25.0       # extra pad on OBSTACLES only (Nav2 inflation_radius pad)
ARENA_MARGIN_MM = 0.0  # extra pad on the ARENA LINE.  See the header.
CELL_MM = 25.0         # 40 x 48 cells over a 1000 x 1200 arena
BLOB_R_MM = 50.0       # DIA_LIDAR_OBS_R: radius assumed for one LiDAR cluster

_SQRT2 = math.sqrt(2.0)


class PlanResult(object):
    """What `plan_route` hands back.  `ok` is the only thing you must check."""

    __slots__ = ("ok", "reason", "waypoints", "diag")

    def __init__(self, ok, reason, waypoints, diag):
        self.ok = ok
        self.reason = reason
        self.waypoints = waypoints        # [(x, y), ...] arena mm, >= 2 if ok
        self.diag = diag                  # dict, always populated

    def __repr__(self):
        return "PlanResult(ok=%s, reason=%r, n=%d, %.1fms)" % (
            self.ok, self.reason, len(self.waypoints),
            self.diag.get("total_ms", -1.0))


# =========================================================== occupancy grid
class OccupancyGrid(object):
    """Binary occupancy over the arena rectangle.  True == BLOCKED.

    Built from `[(x, y, radius), ...]` blobs.  Follows costmap_2d: every
    obstacle is grown by the robot radius so that planning can treat the robot
    as a point.  Cell (ix, iy) has its centre at
    `(x0 + (ix+0.5)*cell, y0 + (iy+0.5)*cell)`.
    """

    __slots__ = ("x0", "y0", "x1", "y1", "cell", "nx", "ny", "robot_r",
                 "safety", "arena_margin", "half_diag", "blocked", "_flat",
                 "_free_xy", "_free_idx")

    def __init__(self, obstacles=(), arena=ARENA, cell_mm=CELL_MM,
                 robot_r_mm=ROBOT_R_MM, safety_mm=SAFETY_MM,
                 arena_margin_mm=ARENA_MARGIN_MM, conservative=True):
        self.x0, self.y0, self.x1, self.y1 = [float(v) for v in arena]
        self.cell = float(cell_mm)
        self.robot_r = float(robot_r_mm)
        self.safety = float(safety_mm)
        self.arena_margin = float(arena_margin_mm)
        # Every point of a cell is within half a diagonal of the cell centre.
        # Adding that to the inflation radius makes "free cell" imply "clear".
        self.half_diag = (self.cell * _SQRT2 / 2.0) if conservative else 0.0

        self.nx = int(math.ceil((self.x1 - self.x0) / self.cell))
        self.ny = int(math.ceil((self.y1 - self.y0) / self.cell))

        cxs = self.x0 + (np.arange(self.nx) + 0.5) * self.cell
        cys = self.y0 + (np.arange(self.ny) + 0.5) * self.cell

        blocked = np.zeros((self.nx, self.ny), dtype=bool)

        # --- arena boundary, inflated INWARD -----------------------------
        pad = self.robot_r + self.arena_margin + self.half_diag
        bad_x = (cxs < self.x0 + pad) | (cxs > self.x1 - pad)
        bad_y = (cys < self.y0 + pad) | (cys > self.y1 - pad)
        blocked |= bad_x[:, None]
        blocked |= bad_y[None, :]

        # --- obstacle discs, inflated ------------------------------------
        # Vectorised over the obstacle's bounding box only.  Stamping the whole
        # 40x48 grid per blob would also be fine at this size; the box keeps it
        # honest if the grid is ever made finer.
        for ob in obstacles:
            ox, oy, orad = float(ob[0]), float(ob[1]), float(ob[2])
            R = orad + self.robot_r + self.safety + self.half_diag
            ilo = max(0, int(math.floor((ox - R - self.x0) / self.cell)))
            ihi = min(self.nx - 1, int(math.ceil((ox + R - self.x0) / self.cell)))
            jlo = max(0, int(math.floor((oy - R - self.y0) / self.cell)))
            jhi = min(self.ny - 1, int(math.ceil((oy + R - self.y0) / self.cell)))
            if ilo > ihi or jlo > jhi:
                continue
            dx = cxs[ilo:ihi + 1] - ox
            dy = cys[jlo:jhi + 1] - oy
            d2 = dx[:, None] ** 2 + dy[None, :] ** 2
            blocked[ilo:ihi + 1, jlo:jhi + 1] |= (d2 <= R * R)

        self.blocked = blocked
        # Flat bytes for the search loop.  Indexing a numpy bool array one
        # element at a time in Python costs ~10x what indexing bytes costs, and
        # the A* inner loop does nothing else.  idx = ix + iy*nx.
        self._flat = blocked.T.tobytes()
        self._free_xy = None
        self._free_idx = None

    # ---------------------------------------------------------- conversions
    def cell_of(self, x, y):
        """Cell containing point (x, y).  May be outside the grid."""
        return (int(math.floor((x - self.x0) / self.cell)),
                int(math.floor((y - self.y0) / self.cell)))

    def centre_of(self, ix, iy):
        return (self.x0 + (ix + 0.5) * self.cell,
                self.y0 + (iy + 0.5) * self.cell)

    def in_grid(self, ix, iy):
        return 0 <= ix < self.nx and 0 <= iy < self.ny

    def is_free(self, ix, iy):
        if not (0 <= ix < self.nx and 0 <= iy < self.ny):
            return False
        return self._flat[ix + iy * self.nx] == 0

    def point_free(self, x, y):
        ix, iy = self.cell_of(x, y)
        return self.is_free(ix, iy)

    def free_count(self):
        return int(self.blocked.size - self.blocked.sum())

    # --------------------------------------------------------- nearest free
    def nearest_free(self, x, y):
        """Nearest FREE cell centre to (x, y).  None if the grid is full.

        PythonRobotics has no equivalent -- it just fails.  Golden phase6 does
        (`nearest_free`, a ring search).  This is the same idea done as one
        vectorised argmin, which at 1920 cells is faster than any ring walk and
        is not fooled by a free pocket that a ring search would reach late.
        """
        if self._free_xy is None:
            free = ~self.blocked
            ii, jj = np.nonzero(free)
            if ii.size == 0:
                self._free_xy = np.zeros((0, 2))
                self._free_idx = np.zeros((0, 2), dtype=int)
            else:
                self._free_idx = np.stack([ii, jj], axis=1)
                self._free_xy = np.stack([
                    self.x0 + (ii + 0.5) * self.cell,
                    self.y0 + (jj + 0.5) * self.cell], axis=1)
        if self._free_xy.shape[0] == 0:
            return None
        d2 = ((self._free_xy[:, 0] - x) ** 2 +
              (self._free_xy[:, 1] - y) ** 2)
        k = int(np.argmin(d2))
        return (int(self._free_idx[k, 0]), int(self._free_idx[k, 1]),
                float(math.sqrt(d2[k])))

    # -------------------------------------------------------- reachability
    def reachable(self, start_cell, goal_cell):
        """Exact yes/no on connectivity, by numpy flood fill.  Cheap.

        WHY THIS IS EXACT AND NOT A 4-CONNECTED APPROXIMATION: the A* below
        forbids corner cutting, so a diagonal step (x,y)->(x+1,y+1) is legal
        only when (x+1,y) and (x,y+1) are BOTH free -- in which case the same
        two cells give a 4-connected detour of identical reachability.  So
        8-connectivity-without-corner-cutting has exactly the connectivity of
        4-connectivity, and a 4-neighbour flood fill answers the question with
        no error in either direction.

        This runs BEFORE A*, and it is the whole reason a walled-off goal
        fails in about a millisecond instead of after exhausting the open set.
        Whole-grid boolean shifts in numpy cost microseconds; expanding ~1100
        cells one at a time in Python costs tens of milliseconds.
        """
        free = ~self.blocked
        if not free[start_cell[0], start_cell[1]]:
            return False
        reach = np.zeros_like(free)
        reach[start_cell[0], start_cell[1]] = True
        gi, gj = goal_cell
        guard = self.nx * self.ny + 4
        while guard > 0:
            guard -= 1
            nxt = reach.copy()
            nxt[1:, :] |= reach[:-1, :]
            nxt[:-1, :] |= reach[1:, :]
            nxt[:, 1:] |= reach[:, :-1]
            nxt[:, :-1] |= reach[:, 1:]
            nxt &= free
            if nxt[gi, gj]:
                return True
            if np.array_equal(nxt, reach):
                return False
            reach = nxt
        return False

    # ------------------------------------------------------- line of sight
    def segment_free(self, ax, ay, bx, by):
        """True if EVERY cell the segment touches is free.

        Amanatides & Woo, "A Fast Voxel Traversal Algorithm for Ray Tracing"
        (Eurographics 1987).  Used instead of Bresenham because Bresenham skips
        cells at diagonal crossings, and a path that threads a one-cell diagonal
        gap between two boxes is exactly the path that hits a box.
        """
        c = self.cell
        ux0 = (ax - self.x0) / c
        uy0 = (ay - self.y0) / c
        ux1 = (bx - self.x0) / c
        uy1 = (by - self.y0) / c
        ix = int(math.floor(ux0)); iy = int(math.floor(uy0))
        ex = int(math.floor(ux1)); ey = int(math.floor(uy1))
        nx = self.nx; flat = self._flat
        if not (0 <= ix < nx and 0 <= iy < self.ny):
            return False
        if flat[ix + iy * nx]:
            return False
        if not (0 <= ex < nx and 0 <= ey < self.ny):
            return False

        dx = ux1 - ux0
        dy = uy1 - uy0
        inf = float("inf")
        if dx > 0:
            stepx = 1; tmx = (ix + 1 - ux0) / dx; tdx = 1.0 / dx
        elif dx < 0:
            stepx = -1; tmx = (ix - ux0) / dx; tdx = -1.0 / dx
        else:
            stepx = 0; tmx = inf; tdx = inf
        if dy > 0:
            stepy = 1; tmy = (iy + 1 - uy0) / dy; tdy = 1.0 / dy
        elif dy < 0:
            stepy = -1; tmy = (iy - uy0) / dy; tdy = -1.0 / dy
        else:
            stepy = 0; tmy = inf; tdy = inf

        guard = 4 * (self.nx + self.ny) + 8
        while not (ix == ex and iy == ey):
            guard -= 1
            if guard < 0:
                return False
            if tmx < tmy:
                tmx += tdx; ix += stepx
            else:
                tmy += tdy; iy += stepy
            if not (0 <= ix < nx and 0 <= iy < self.ny):
                return False
            if flat[ix + iy * nx]:
                return False
        return True


# ============================================================== A* on cells
def astar_cells(grid, start_cell, goal_cell, heuristic_weight=1.0):
    """8-connected A*.  Returns (cells, expanded) or (None, expanded).

    Structure follows PythonRobotics `AStarPlanner.planning`: open/closed keyed
    by flat index, pop min f = g + h, expand the 8-move motion model with costs
    1 and sqrt2, rebuild via parent index.  Differences: a heap instead of a
    linear `min()` scan, and diagonals may not cut corners -- both orthogonal
    neighbours must be free, so the cell path obeys the same rule the
    line-of-sight test does.
    """
    nx, ny = grid.nx, grid.ny
    flat = grid._flat
    sx, sy = start_cell
    gx, gy = goal_cell
    if not grid.is_free(sx, sy) or not grid.is_free(gx, gy):
        return None, 0
    start = sx + sy * nx
    goal = gx + gy * nx
    if start == goal:
        return [(sx, sy)], 0

    n = nx * ny
    g = [float("inf")] * n
    parent = [-1] * n
    closed = bytearray(n)
    g[start] = 0.0
    h0 = heuristic_weight * math.hypot(gx - sx, gy - sy)
    openh = [(h0, start)]
    expanded = 0
    w = heuristic_weight

    while openh:
        f, cur = heapq.heappop(openh)
        if closed[cur]:
            continue
        closed[cur] = 1
        expanded += 1
        if cur == goal:
            break
        cy, cx = divmod(cur, nx)
        gcur = g[cur]

        # straights first, then diagonals whose two orthogonals are free
        xm = cx > 0 and not flat[cur - 1]
        xp = cx < nx - 1 and not flat[cur + 1]
        ym = cy > 0 and not flat[cur - nx]
        yp = cy < ny - 1 and not flat[cur + nx]

        for nb, cost, okay in (
                (cur - 1, 1.0, xm),
                (cur + 1, 1.0, xp),
                (cur - nx, 1.0, ym),
                (cur + nx, 1.0, yp),
                (cur - nx - 1, _SQRT2, xm and ym and cx > 0 and cy > 0),
                (cur - nx + 1, _SQRT2, xp and ym),
                (cur + nx - 1, _SQRT2, xm and yp),
                (cur + nx + 1, _SQRT2, xp and yp)):
            if not okay or closed[nb] or flat[nb]:
                continue
            ng = gcur + cost
            if ng < g[nb]:
                g[nb] = ng
                parent[nb] = cur
                by, bx = divmod(nb, nx)
                heapq.heappush(
                    openh, (ng + w * math.hypot(gx - bx, gy - by), nb))

    if not closed[goal]:
        return None, expanded

    out = []
    cur = goal
    while cur != -1:
        cy, cx = divmod(cur, nx)
        out.append((cx, cy))
        cur = parent[cur]
    out.reverse()
    return out, expanded


# ======================================================== path simplification
def string_pull(grid, pts):
    """Greedy furthest-visible reduction.  [(x,y),...] -> fewer [(x,y),...].

    The classic funnel/"string pulling" post-smoothing that the Theta* paper
    (arXiv:1401.3843) uses as its A*-with-post-smoothing baseline: from the
    current anchor, take the FURTHEST later point still in line of sight, make
    that a waypoint, repeat.  Scanning j downward from the end (rather than
    upward until the first failure) is what makes it "furthest" rather than
    "first blocked", which matters when visibility is not monotone.
    """
    n = len(pts)
    if n <= 2:
        return list(pts)
    out = [pts[0]]
    i = 0
    while i < n - 1:
        j = n - 1
        while j > i + 1:
            ax, ay = pts[i]
            bx, by = pts[j]
            if grid.segment_free(ax, ay, bx, by):
                break
            j -= 1
        out.append(pts[j])
        i = j
    # drop any point that is collinear with its neighbours (string pulling can
    # leave one behind when two consecutive legs share a heading)
    cleaned = [out[0]]
    for k in range(1, len(out) - 1):
        ax, ay = cleaned[-1]
        bx, by = out[k]
        cx, cy = out[k + 1]
        cross = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
        base = math.hypot(cx - ax, cy - ay)
        if base < 1e-9 or abs(cross) / base > 0.5:   # >0.5 mm off the chord
            cleaned.append(out[k])
    cleaned.append(out[-1])
    return cleaned


# ================================================================ clearance
def _seg_point_dist(ax, ay, bx, by, px, py):
    """Same maths as phase6's `dia_seg_clear`, kept identical on purpose."""
    vx = bx - ax; vy = by - ay
    wx = px - ax; wy = py - ay
    d2 = vx * vx + vy * vy
    t = 0.0 if d2 <= 0 else max(0.0, min(1.0, (wx * vx + wy * vy) / d2))
    return math.hypot(px - (ax + t * vx), py - (ay + t * vy))


def polyline_obstacle_clearance(pts, obstacles, skip_first_leg=False):
    """Min distance from the ROBOT CENTRE path to any obstacle SURFACE, mm.

    inf when there are no obstacles.  This is the honest continuous measure --
    it does not consult the grid -- so the tests can check the grid did not lie.
    """
    if not obstacles or len(pts) < 2:
        return float("inf")
    worst = float("inf")
    start = 1 if skip_first_leg else 0
    for k in range(start, len(pts) - 1):
        ax, ay = pts[k]
        bx, by = pts[k + 1]
        for ob in obstacles:
            d = _seg_point_dist(ax, ay, bx, by, float(ob[0]), float(ob[1]))
            d -= float(ob[2])
            if d < worst:
                worst = d
    return worst


def polyline_arena_clearance(pts, arena=ARENA):
    """Min distance from any waypoint to the arena line, mm.  Negative == out.

    Distance to a half-plane is linear along a segment, so the minimum over a
    polyline is always attained at a waypoint -- no sampling needed.
    """
    x0, y0, x1, y1 = arena
    worst = float("inf")
    for (x, y) in pts:
        worst = min(worst, x - x0, x1 - x, y - y0, y1 - y)
    return worst


# ===================================================================== plan
def plan_route(start, goal, obstacles=(), arena=ARENA, cell_mm=CELL_MM,
               robot_r_mm=ROBOT_R_MM, safety_mm=SAFETY_MM,
               arena_margin_mm=ARENA_MARGIN_MM, conservative=True,
               heuristic_weight=1.0, grid=None):
    """Plan `start` -> `goal` around `obstacles`.  Returns a `PlanResult`.

    `obstacles` is `[(x, y, radius_mm), ...]` -- one entry per clustered LiDAR
    blob, radius `BLOB_R_MM` in phase6's model.

    Commands nothing.  Opens nothing.  Safe to call every control cycle and
    safe to call from a dashboard preview.
    """
    t0 = time.perf_counter()
    sx, sy = float(start[0]), float(start[1])
    gx, gy = float(goal[0]), float(goal[1])

    if grid is None:
        grid = OccupancyGrid(obstacles, arena=arena, cell_mm=cell_mm,
                             robot_r_mm=robot_r_mm, safety_mm=safety_mm,
                             arena_margin_mm=arena_margin_mm,
                             conservative=conservative)
    t_build = time.perf_counter()

    diag = {
        "grid": (grid.nx, grid.ny),
        "cell_mm": grid.cell,
        "free_cells": grid.free_count(),
        "total_cells": grid.nx * grid.ny,
        "inflation_mm": grid.robot_r + grid.safety + grid.half_diag,
        "cells_expanded": 0,
        "build_ms": (t_build - t0) * 1e3,
        "reach_ms": 0.0,
        "search_ms": 0.0,
        "simplify_ms": 0.0,
        "total_ms": 0.0,
        "goal_snapped": False,
        "goal_snap_mm": 0.0,
        "start_escaped": False,
        "start_escape_mm": 0.0,
        "clearance_mm": None,        # centre-path to obstacle surface
        "margin_achieved_mm": None,  # the above minus the robot radius
        "arena_clearance_mm": None,
        "path_len_mm": 0.0,
        "n_waypoints": 0,
    }

    def bail(reason):
        diag["total_ms"] = (time.perf_counter() - t0) * 1e3
        return PlanResult(False, reason, [], diag)

    # --- start -----------------------------------------------------------
    escape_pt = None
    scell = grid.cell_of(sx, sy)
    if not grid.is_free(*scell):
        nf = grid.nearest_free(sx, sy)
        if nf is None:
            return bail("no free cell anywhere: arena fully blocked")
        scell = (nf[0], nf[1])
        escape_pt = grid.centre_of(*scell)
        diag["start_escaped"] = True
        diag["start_escape_mm"] = nf[2]

    # --- goal ------------------------------------------------------------
    gcell = grid.cell_of(gx, gy)
    goal_pt = (gx, gy)
    if not grid.is_free(*gcell):
        nf = grid.nearest_free(gx, gy)
        if nf is None:
            return bail("no free cell anywhere: arena fully blocked")
        gcell = (nf[0], nf[1])
        goal_pt = grid.centre_of(*gcell)
        diag["goal_snapped"] = True
        diag["goal_snap_mm"] = nf[2]

    # --- straight shot? (golden phase6's plan_route does this first too) --
    t1 = time.perf_counter()
    if escape_pt is None and grid.segment_free(sx, sy, goal_pt[0], goal_pt[1]):
        pts = [(sx, sy), goal_pt]
        diag["search_ms"] = (time.perf_counter() - t1) * 1e3
        _finish(diag, pts, obstacles, arena, robot_r_mm, t0, False)
        return PlanResult(True, "straight", pts, diag)

    # Connectivity first: answering "no route" by flood fill is ~20x cheaper
    # than answering it by letting A* exhaust the free space.
    if not grid.reachable(scell, gcell):
        diag["reach_ms"] = (time.perf_counter() - t1) * 1e3
        return bail("unreachable: goal is not connected to the start "
                    "(flood fill, %d free cells)" % grid.free_count())
    diag["reach_ms"] = (time.perf_counter() - t1) * 1e3

    t1b = time.perf_counter()
    cells, expanded = astar_cells(grid, scell, gcell,
                                  heuristic_weight=heuristic_weight)
    diag["cells_expanded"] = expanded
    diag["search_ms"] = (time.perf_counter() - t1b) * 1e3
    if cells is None:
        return bail("unreachable: no route on the grid (%d cells expanded)"
                    % expanded)

    # --- cell path -> points --------------------------------------------
    t2 = time.perf_counter()
    pts = [grid.centre_of(ix, iy) for (ix, iy) in cells]
    # the true start replaces the first cell centre when it is legal to do so
    if escape_pt is None:
        pts[0] = (sx, sy)
    pts[-1] = goal_pt
    pts = string_pull(grid, pts)
    if escape_pt is not None:
        # the escape leg leaves a blocked cell and is NOT clearance-verified;
        # it is the shortest way out of a place the robot should not be in.
        pts = [(sx, sy)] + pts
    diag["simplify_ms"] = (time.perf_counter() - t2) * 1e3

    _finish(diag, pts, obstacles, arena, robot_r_mm, t0,
            escape_pt is not None)
    reason = "astar"
    if diag["start_escaped"]:
        reason += "+escape"
    if diag["goal_snapped"]:
        reason += "+goalsnap"
    return PlanResult(True, reason, pts, diag)


def _finish(diag, pts, obstacles, arena, robot_r_mm, t0, escaped):
    clr = polyline_obstacle_clearance(pts, obstacles, skip_first_leg=escaped)
    diag["clearance_mm"] = clr
    diag["margin_achieved_mm"] = (clr - robot_r_mm) if clr != float("inf") \
        else float("inf")
    diag["arena_clearance_mm"] = polyline_arena_clearance(pts, arena)
    diag["n_waypoints"] = len(pts)
    diag["path_len_mm"] = sum(
        math.hypot(pts[k + 1][0] - pts[k][0], pts[k + 1][1] - pts[k][1])
        for k in range(len(pts) - 1))
    diag["total_ms"] = (time.perf_counter() - t0) * 1e3


# ==========================================================================
#                                  TESTS
# ==========================================================================
if __name__ == "__main__":
    import random
    import sys

    ROWS = []
    FAILED = [0]

    def check(name, ok, note="", ms=None):
        ROWS.append((name, bool(ok), note, ms))
        if not ok:
            FAILED[0] += 1

    def bench(fn, n=20):
        """Median and worst of n repeats, ms."""
        ts = []
        out = None
        for _ in range(n):
            a = time.perf_counter()
            out = fn()
            ts.append((time.perf_counter() - a) * 1e3)
        ts.sort()
        return out, ts[len(ts) // 2], ts[-1]

    NEED = ROBOT_R_MM + SAFETY_MM     # 140 mm: what a leg must clear a blob by
    EPS = 1e-6

    print("=" * 78)
    print("FPMS grid planner -- self test")
    print("arena %s  cell %.0fmm  robot_r %.0f  safety %.0f  arena_margin %.0f"
          % (ARENA, CELL_MM, ROBOT_R_MM, SAFETY_MM, ARENA_MARGIN_MM))
    g0 = OccupancyGrid([])
    print("grid %dx%d = %d cells, %d free with no obstacles"
          % (g0.nx, g0.ny, g0.nx * g0.ny, g0.free_count()))
    print("inflation radius on a %.0fmm blob = %.1fmm (%.0f robot + %.0f "
          "safety + %.1f half-diagonal)"
          % (BLOB_R_MM, BLOB_R_MM + ROBOT_R_MM + SAFETY_MM + g0.half_diag,
             ROBOT_R_MM, SAFETY_MM, g0.half_diag))
    print("=" * 78)

    # ---------------------------------------------------------------- T0
    print("\n[T0] do the named targets even fit inside the arena?")
    print("     (a 115mm circumscribed circle must sit inside the tape)")
    for nm, p in (("HOME", HOME), ("M1", M1), ("M2", M2)):
        slack = min(p[0] - ARENA[0], ARENA[2] - p[0],
                    p[1] - ARENA[1], ARENA[3] - p[1]) - ROBOT_R_MM
        nf = g0.nearest_free(p[0], p[1])
        snap = 0.0 if g0.point_free(p[0], p[1]) else nf[2]
        verdict = ("fits, %.1fmm to spare" % slack) if slack >= 0 else \
                  ("OVERHANGS THE TAPE BY %.1fmm" % -slack)
        print("     %-4s (%7.1f,%7.1f)  %-28s  grid snap %.1fmm"
              % (nm, p[0], p[1], verdict, snap))
    check("T0 HOME fits inside the arena with the chassis on the mat",
          min(HOME[0], 1000 - HOME[0], HOME[1], 1200 - HOME[1]) >= ROBOT_R_MM,
          "HOME overhangs")

    # ---------------------------------------------------------------- T1
    print("\n[T1] no obstacles: HOME -> M2 must be one straight leg")
    r, med, worst = bench(lambda: plan_route(HOME, M2, []))
    print("     %r  waypoints=%s" % (r, [(round(a), round(b))
                                         for a, b in r.waypoints]))
    print("     goal_snapped=%s by %.1fmm  arena_clr=%.1fmm"
          % (r.diag["goal_snapped"], r.diag["goal_snap_mm"],
             r.diag["arena_clearance_mm"]))
    print("     timing median %.2fms worst %.2fms" % (med, worst))
    check("T1 no obstacles -> 2 waypoints",
          r.ok and len(r.waypoints) == 2,
          "n=%d %s" % (len(r.waypoints), r.reason), med)

    # ---------------------------------------------------------------- T2
    print("\n[T2] one blob dead on the HOME->M2 line")
    mid = ((HOME[0] + M2[0]) / 2.0, (HOME[1] + M2[1]) / 2.0)
    obs2 = [(mid[0], mid[1], BLOB_R_MM)]
    r, med, worst = bench(lambda: plan_route(HOME, M2, obs2))
    clr = polyline_obstacle_clearance(r.waypoints, obs2)
    print("     blob at (%.0f,%.0f) r%.0f" % (mid[0], mid[1], BLOB_R_MM))
    print("     %r  waypoints=%s" % (r, [(round(a), round(b))
                                         for a, b in r.waypoints]))
    print("     clearance to blob surface %.1fmm  (need >= %.0f)  "
          "expanded=%d  timing median %.2fms worst %.2fms"
          % (clr, NEED, r.diag["cells_expanded"], med, worst))
    check("T2 route found around blob", r.ok, r.reason, med)
    check("T2 every leg clears blob by >= robot_r+margin",
          r.ok and clr >= NEED - EPS, "clr=%.1f need=%.0f" % (clr, NEED))

    # ---------------------------------------------------------------- T3
    print("\n[T3] TODAY'S FAILING CASE -- the layout dia_solve refused")
    obs3 = [(842.0, 824.0, 50.0), (866.0, 842.0, 50.0),
            (807.0, 838.0, 50.0), (794.0, 849.0, 50.0)]
    r, med, worst = bench(lambda: plan_route(HOME, M2, obs3))
    clr3 = polyline_obstacle_clearance(r.waypoints, obs3)
    print("     blobs: %s" % (obs3,))
    print("     HOME %s -> M2 %s" % (HOME, M2))
    print("     %r" % (r,))
    print("     ROUTE: %s"
          % " -> ".join("(%.0f,%.0f)" % (a, b) for a, b in r.waypoints))
    print("     legs=%d  length=%.0fmm  clearance=%.1fmm (margin over the "
          "115mm chassis = %.1fmm)"
          % (len(r.waypoints) - 1, r.diag["path_len_mm"], clr3, clr3 - ROBOT_R_MM))
    print("     arena_clr=%.1fmm  goal_snapped=%s by %.1fmm  expanded=%d"
          % (r.diag["arena_clearance_mm"], r.diag["goal_snapped"],
             r.diag["goal_snap_mm"], r.diag["cells_expanded"]))
    print("     headings/lengths:")
    for k in range(len(r.waypoints) - 1):
        ax, ay = r.waypoints[k]; bx, by = r.waypoints[k + 1]
        hdg = math.degrees(math.atan2(bx - ax, by - ay))   # 0=+Y, +ve CW
        print("       leg%d  %6.1fmm  heading %+7.1f deg" %
              (k + 1, math.hypot(bx - ax, by - ay), hdg))
    print("     timing median %.2fms worst %.2fms" % (med, worst))
    check("T3 today's layout: a route EXISTS and was found", r.ok, r.reason, med)
    check("T3 today's route clears all 4 blobs by >= %.0fmm" % NEED,
          r.ok and clr3 >= NEED - EPS, "clr=%.1f" % clr3)
    check("T3 today's route stays on the mat (chassis inside arena)",
          r.ok and r.diag["arena_clearance_mm"] >= ROBOT_R_MM - EPS,
          "arena_clr=%.1f" % r.diag["arena_clearance_mm"])

    # ---------------------------------------------------------------- T4
    print("\n[T4] blob hard against the RIGHT wall, and against the LEFT wall")
    print("     Start and goal sit in the same column, one blob is jammed")
    print("     against the wall beside that column.  There is no room on the")
    print("     wall side, so the ONLY legal detour is inward -- which is what")
    print("     makes this a real test of the wall, not of the goal snap.")
    for tag, blob, s4, g4, want in (
            ("RIGHT", (950.0, 600.0, BLOB_R_MM), (850.0, 200.0),
             (850.0, 1000.0), "left"),
            ("LEFT", (50.0, 600.0, BLOB_R_MM), (150.0, 200.0),
             (150.0, 1000.0), "right")):
        obs4 = [blob]
        d_line = _seg_point_dist(s4[0], s4[1], g4[0], g4[1], blob[0], blob[1])
        r, med, worst = bench(lambda o=obs4, s=s4, g=g4: plan_route(s, g, o))
        clr = polyline_obstacle_clearance(r.waypoints, obs4)
        # did it bulge to the correct side?
        xs = [p[0] for p in r.waypoints]
        bulge = (min(xs) < s4[0] - 20.0) if want == "left" \
            else (max(xs) > s4[0] + 20.0)
        print("     %-5s blob (%.0f,%.0f), %.0fmm off the %.0f->%.0f column "
              "(inflation %.0fmm: it blocks)"
              % (tag, blob[0], blob[1], d_line, s4[1], g4[1],
                 BLOB_R_MM + ROBOT_R_MM + SAFETY_MM))
        print("           %r clr=%.1fmm arena_clr=%.1fmm snap=%.1fmm "
              "median %.2fms" % (r, clr, r.diag["arena_clearance_mm"],
                                 r.diag["goal_snap_mm"], med))
        print("           %s   (bulges %s)"
              % (" -> ".join("(%.0f,%.0f)" % (a, b) for a, b in r.waypoints),
                 want if bulge else "NOT " + want))
        check("T4 %s-wall blob genuinely obstructs the direct line" % tag,
              d_line < BLOB_R_MM + ROBOT_R_MM + SAFETY_MM,
              "%.0fmm off line" % d_line)
        check("T4 %s-wall blob: route found and it detours" % tag,
              r.ok and len(r.waypoints) > 2,
              "%s n=%d" % (r.reason, len(r.waypoints)), med)
        check("T4 %s-wall blob: detour goes %s (away from the wall)"
              % (tag, want), r.ok and bulge, "did not bulge %s" % want)
        check("T4 %s-wall blob: clearance >= %.0f" % (tag, NEED),
              r.ok and clr >= NEED - EPS, "clr=%.1f" % clr)
        check("T4 %s-wall blob: chassis stayed on the mat" % tag,
              r.ok and r.diag["arena_clearance_mm"] >= ROBOT_R_MM - EPS,
              "arena_clr=%.1f" % r.diag["arena_clearance_mm"])

    # ...and the two real mission legs with a wall blob near the target, where
    # the goal snap -- not a detour -- is the honest answer.  Asserted as
    # "legal", not as "detoured": demanding a detour here would be demanding
    # the wrong behaviour.
    print("     mission legs with a wall blob sitting on the target:")
    for tag, blob, goal in (("HOME->M2 / right", (950.0, 620.0, BLOB_R_MM), M2),
                            ("HOME->M1 / left", (50.0, 1000.0, BLOB_R_MM), M1)):
        obs4 = [blob]
        r, med, worst = bench(lambda o=obs4, g=goal: plan_route(HOME, g, o))
        clr = polyline_obstacle_clearance(r.waypoints, obs4)
        print("       %-17s %r clr=%.1fmm goal moved %.1fmm  median %.2fms"
              % (tag, r, clr, r.diag["goal_snap_mm"], med))
        print("       %19s%s" % ("", " -> ".join("(%.0f,%.0f)" % (a, b)
                                                 for a, b in r.waypoints)))
        check("T4 %s: legal route, clearance >= %.0f" % (tag, NEED),
              r.ok and clr >= NEED - EPS, "%s clr=%.1f" % (r.reason, clr), med)

    # also the nastier one: a blob hugging the wall right beside the goal
    obs4b = [(920.0, 900.0, 50.0), (920.0, 1000.0, 50.0), (900.0, 1100.0, 50.0)]
    r, med, worst = bench(lambda: plan_route(HOME, M2, obs4b))
    clr = polyline_obstacle_clearance(r.waypoints, obs4b)
    print("     right-wall COLUMN beside M2: %r clr=%.1f snap=%.1fmm "
          "median %.2fms" % (r, clr, r.diag["goal_snap_mm"], med))
    check("T4b right-wall column beside M2 handled cleanly",
          (not r.ok) or clr >= NEED - EPS,
          r.reason + (" clr=%.1f" % clr), med)

    # ---------------------------------------------------------------- T5
    print("\n[T5] goal walled off: must FAIL fast, not hang")
    ring = []
    for a in range(0, 360, 12):
        ring.append((M2[0] + 260.0 * math.cos(math.radians(a)),
                     M2[1] + 260.0 * math.sin(math.radians(a)), 50.0))
    r, med, worst = bench(lambda: plan_route(HOME, M2, ring))
    print("     %d-blob ring r=260mm around M2" % len(ring))
    print("     %r reason=%r  expanded=%d  median %.2fms worst %.2fms"
          % (r, r.reason, r.diag["cells_expanded"], med, worst))
    check("T5 walled-off goal fails cleanly", not r.ok, r.reason, med)
    check("T5 ...and fast (< 50ms)", worst < 50.0, "worst=%.2fms" % worst)

    # a fully blocked arena, the degenerate case
    wall = [(x, y, 90.0) for x in range(0, 1100, 100)
            for y in range(0, 1300, 100)]
    r2, med2, worst2 = bench(lambda: plan_route(HOME, M2, wall), n=5)
    print("     fully blocked arena: %r reason=%r median %.2fms"
          % (r2, r2.reason, med2))
    check("T5b fully blocked arena fails cleanly", not r2.ok, r2.reason, med2)

    # ---------------------------------------------------------------- T6
    print("\n[T6] fuzz: 200 random layouts")
    random.seed(20260819)
    n_ok = n_unreach = n_snap = n_escape = 0
    n_clip = 0
    worst_clr = float("inf")
    times = []
    clip_examples = []
    for trial in range(200):
        k = random.randint(1, 8)
        obs = []
        for _ in range(k):
            obs.append((random.uniform(0.0, 1000.0),
                        random.uniform(0.0, 1200.0), BLOB_R_MM))
        goal = M2 if trial % 2 else M1
        t = time.perf_counter()
        r = plan_route(HOME, goal, obs)
        times.append((time.perf_counter() - t) * 1e3)
        if r.diag["start_escaped"]:
            n_escape += 1
        if not r.ok:
            n_unreach += 1
            continue
        n_ok += 1
        if r.diag["goal_snapped"]:
            n_snap += 1
        clr = polyline_obstacle_clearance(
            r.waypoints, obs, skip_first_leg=r.diag["start_escaped"])
        if clr < worst_clr:
            worst_clr = clr
        if clr < NEED - 1e-6:
            n_clip += 1
            if len(clip_examples) < 3:
                clip_examples.append((obs, r.waypoints, clr))
    times.sort()
    print("     routed %d, unreachable %d, goal-snapped %d, start-escaped %d"
          % (n_ok, n_unreach, n_snap, n_escape))
    print("     worst clearance over all 200 = %.1fmm (need >= %.0f)"
          % (worst_clr, NEED))
    print("     timing: median %.2fms  p95 %.2fms  worst %.2fms"
          % (times[len(times) // 2], times[int(len(times) * 0.95)], times[-1]))
    for ex in clip_examples:
        print("     CLIP: clr=%.1f obs=%s pts=%s" % (ex[2], ex[0], ex[1]))
    check("T6 fuzz: never returned a path that clips an obstacle",
          n_clip == 0, "%d clipping of %d routed" % (n_clip, n_ok),
          times[len(times) // 2])
    check("T6 fuzz: worst-case replan < 50ms", times[-1] < 50.0,
          "worst=%.2fms" % times[-1])

    # ---------------------------------------------------------------- T7
    print("\n[T7] start buried inside a blob: must escape, then route")
    obs7 = [(HOME[0], HOME[1] + 20.0, 60.0)]
    r, med, worst = bench(lambda: plan_route(HOME, M2, obs7))
    print("     %r escaped=%s by %.1fmm  %s"
          % (r, r.diag["start_escaped"], r.diag["start_escape_mm"],
             " -> ".join("(%.0f,%.0f)" % (a, b) for a, b in r.waypoints)))
    clr = polyline_obstacle_clearance(r.waypoints, obs7, skip_first_leg=True)
    print("     clearance after the escape leg %.1fmm  median %.2fms"
          % (clr, med))
    check("T7 start inside obstacle: escapes and routes",
          r.ok and r.diag["start_escaped"], r.reason, med)
    check("T7 ...and every leg AFTER the escape is clear",
          r.ok and clr >= NEED - EPS, "clr=%.1f" % clr)

    # ---------------------------------------------------------------- T8
    print("\n[T8] timing breakdown on today's layout (%s repeats)" % 200)
    ts_b, ts_s, ts_t = [], [], []
    for _ in range(200):
        rr = plan_route(HOME, M2, obs3)
        ts_b.append(rr.diag["build_ms"])
        ts_s.append(rr.diag["search_ms"])
        ts_t.append(rr.diag["total_ms"])
    for nm, arr in (("grid build", ts_b), ("A* search", ts_s),
                    ("TOTAL", ts_t)):
        arr.sort()
        print("     %-11s median %6.2fms  p95 %6.2fms  worst %6.2fms"
              % (nm, arr[len(arr) // 2], arr[int(len(arr) * .95)], arr[-1]))
    check("T8 full rebuild+replan well under 50ms (p95)",
          sorted(ts_t)[int(200 * .95)] < 50.0,
          "p95=%.2fms" % sorted(ts_t)[int(200 * .95)])

    # ---------------------------------------------------------------- T9
    print("\n[T9] cell size sweep on today's layout")
    for cm in (10.0, 15.0, 25.0, 40.0, 60.0):
        rr, mm, ww = bench(lambda cm=cm: plan_route(HOME, M2, obs3,
                                                    cell_mm=cm), n=10)
        cl = polyline_obstacle_clearance(rr.waypoints, obs3)
        print("     cell %4.0fmm  grid %2dx%2d  %-7s legs=%d  len=%.0fmm  "
              "clr=%.0fmm  median %6.2fms"
              % (cm, rr.diag["grid"][0], rr.diag["grid"][1],
                 "OK" if rr.ok else "FAIL", max(0, len(rr.waypoints) - 1),
                 rr.diag["path_len_mm"], cl, mm))

    # ------------------------------------------------------------- summary
    print("\n" + "=" * 78)
    print("%-4s %-58s %-10s" % ("", "CASE", "MEDIAN"))
    print("-" * 78)
    for (name, ok, note, ms) in ROWS:
        print("%-4s %-58s %-10s %s"
              % ("PASS" if ok else "FAIL", name,
                 ("%.2fms" % ms) if ms is not None else "",
                 ("" if ok else "<-- " + note)))
    print("-" * 78)
    print("%d/%d passed, %d failed" % (len(ROWS) - FAILED[0], len(ROWS),
                                       FAILED[0]))
    print("=" * 78)
    sys.exit(1 if FAILED[0] else 0)
