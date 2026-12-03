#!/usr/bin/env python3
"""simple_planner - QUICK SHORTEST PATH around obstacles, for Rover 1 (2026-11-22).

Operator 2026-11-22 23:5x: "quickly install a simple route planner. Something that doesn't use all these complicated
maths, but a QUICK 3 second SHORTEST PATH obstacle planner. On ROS. Build it yourself".

  1. a 20 mm grid around the start and the target; every obstacle point (LiDAR survey + hidden depth + the other
     markers, as the mission already builds them) marks its cell
  2. each cell's distance to the nearest obstacle (one distance transform)
  3. A* (8-connected) through cells at least CLEAR mm from everything, to ANY cell within goal_r of the target -
     the SHORTEST way there, nothing else (no approaches, no curves, no simulation inside the planner)
  4. pull the path tight: keep a corner only where a straight line would pass closer than CLEAR -> a few straight legs
Near the start (START_RELAX_MM) a cell only needs the clearance the rover already has, so it can leave a tight spot.
Tries CLEAR 220 mm first (room for the pursuit to round the corners), then 190.

The mission node (m3_pursuit, a ROS 2 node) calls plan() and publishes the result as nav_msgs/Path on
/fpms/simple_path. Standalone check on a saved survey:  python3 simple_planner.py <survey.json>"""
import heapq
import json
import math
import sys
import time

import cv2
import numpy as np

CELL = 20.0                 # mm per grid cell
CLEARS = (220.0, 190.0)     # mm from any obstacle point to the scanner: tried in order (190 = the hug clearance)
MARGIN = 700.0              # mm of grid around the start and the target
START_RELAX_MM = 250.0      # within this of the start, a cell needs only the start's own clearance
TIME_MAX_S = 3.0


def _grid(start, goal, obs):
    xs, ys = [start[0], goal[0]], [start[1], goal[1]]
    x0, y0 = min(xs) - MARGIN, min(ys) - MARGIN
    w = int((max(xs) + MARGIN - x0) / CELL) + 1
    h = int((max(ys) + MARGIN - y0) / CELL) + 1
    free = np.ones((h, w), np.uint8)
    if len(obs):
        P = np.asarray(obs, dtype=float).reshape(-1, 2)
        i = ((P[:, 0] - x0) / CELL).astype(int)
        j = ((P[:, 1] - y0) / CELL).astype(int)
        ok = (i >= 0) & (j >= 0) & (i < w) & (j < h)
        free[j[ok], i[ok]] = 0
    dist = cv2.distanceTransform(free, cv2.DIST_L2, 5).astype(np.float32) * CELL   # mm to the nearest obstacle cell
    return x0, y0, w, h, dist


def _plan_at(start, goal, goal_r, clear, x0, y0, w, h, dist, t_end, relax_goal=False, bounds=None):
    def cell(p):
        return (int(round((p[1] - y0) / CELL)), int(round((p[0] - x0) / CELL)))   # (row, col)

    def xy(c):
        return (x0 + c[1] * CELL, y0 + c[0] * CELL)

    s = cell(start)
    if not (0 <= s[0] < h and 0 <= s[1] < w):
        return None, 'the start is off the grid'
    d0 = float(dist[s])
    # the clearance each cell needs: CLEAR, or near the start only what the rover already has (it may stand close)
    jj, ii = np.mgrid[0:h, 0:w]
    near_s = np.hypot((ii - s[1]) * CELL, (jj - s[0]) * CELL) <= START_RELAX_MM
    need = np.full((h, w), clear, np.float32)
    need[near_s] = min(clear, 0.9 * d0)
    if relax_goal:                 # HOME: the rover lives there, beside the booth wall - it needs only what HOME has
        gcl = cell(goal)
        if 0 <= gcl[0] < h and 0 <= gcl[1] < w:
            near_g = np.hypot((ii - gcl[1]) * CELL, (jj - gcl[0]) * CELL) <= START_RELAX_MM
            need[near_g] = np.minimum(need[near_g], min(clear, 0.9 * float(dist[gcl])))
    ok = dist >= need
    if bounds is not None:                 # keep the route INSIDE the arena rectangle (the boundary the LiDAR can't see)
        bx0, by0, bx1, by1 = bounds
        cx, cy = x0 + ii * CELL, y0 + jj * CELL
        ok = ok & (cx >= bx0) & (cx <= bx1) & (cy >= by0) & (cy <= by1)
    gx, gy = goal
    in_goal = np.hypot(x0 + ii * CELL - gx, y0 + jj * CELL - gy) <= goal_r
    if not (in_goal & ok).any():
        return None, 'no cell within %.0f mm of the target keeps %.0f mm clear' % (goal_r, clear)
    if not ok[s]:
        ok[s] = True
    hsc = lambda c: max(0.0, math.hypot(x0 + c[1] * CELL - gx, y0 + c[0] * CELL - gy) - goal_r)
    nb = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
          (-1, -1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (1, 1, 1.4142)]
    g = {s: 0.0}
    came = {}
    pq = [(hsc(s), 0.0, s)]
    end = None
    k = 0
    while pq:
        k += 1
        if k % 2000 == 0 and time.time() > t_end:
            return None, 'out of time (%d cells searched)' % k
        f, gc, c = heapq.heappop(pq)
        if gc > g.get(c, 1e18) + 1e-9:
            continue
        if in_goal[c]:
            end = c
            break
        for dr, dc, cost in nb:
            q = (c[0] + dr, c[1] + dc)
            if not (0 <= q[0] < h and 0 <= q[1] < w) or not ok[q]:
                continue
            ng = gc + cost * CELL
            if ng < g.get(q, 1e18) - 1e-9:
                g[q] = ng
                came[q] = c
                heapq.heappush(pq, (ng + hsc(q), ng, q))
    if end is None:
        return None, 'no way through at %.0f mm clearance' % clear
    cells = [end]
    while cells[-1] in came:
        cells.append(came[cells[-1]])
    cells.reverse()

    def line_ok(a, b):
        n = max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / (CELL / 2.0)) + 1)
        for t in np.linspace(0.0, 1.0, n):
            r = int(round(a[0] + (b[0] - a[0]) * t))
            cc = int(round(a[1] + (b[1] - a[1]) * t))
            if not ok[r, cc]:
                return False
        return True

    # pull tight: from each kept corner, jump to the FURTHEST cell still in straight sight
    keep = [cells[0]]
    i = 0
    while i < len(cells) - 1:
        j = len(cells) - 1
        while j > i + 1 and not line_ok(cells[i], cells[j]):
            j -= 1
        keep.append(cells[j])
        i = j
    pts = [(float(start[0]), float(start[1]))] + [xy(c) for c in keep[1:]]
    length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts[:-1], pts[1:]))
    tight = min(float(dist[c]) for c in cells[1:]) if len(cells) > 1 else d0
    return pts, 'SHORTEST PATH at %.0f mm clearance: %d straight leg(s), %.0f mm, nearest obstacle %.0f mm' % (
        clear, len(pts) - 1, length, tight)


def plan(start, goal, obs, goal_r=240.0, clears=CLEARS, relax_goal=False, bounds=None):
    """start (x, y), goal (x, y) = the target point, obs = [(x, y), ...] in mm. -> (waypoints or None, why, seconds)

    bounds = (xmin, ymin, xmax, ymax) arena rectangle in mm: cells whose centre falls outside it are NOT walkable, so
    the route never leaves the arena (the LiDAR can't see the boundary line, so without this A* treats the open floor
    beyond the edge as free space - 2026-11-27: M3 routed a leg to x=-190, 235 mm left of the mat, and drove out)."""
    t0 = time.time()
    x0, y0, w, h, dist = _grid(start, goal, obs)
    why = 'not tried'
    for clear in clears:
        pts, why = _plan_at(start, goal, goal_r, clear, x0, y0, w, h, dist, t0 + TIME_MAX_S, relax_goal, bounds)
        if pts is not None:
            return pts, why, time.time() - t0
        if time.time() - t0 > TIME_MAX_S:
            break
    return None, why, time.time() - t0


def to_ros_path(node, pts, frame='arena'):
    """nav_msgs/Path of the waypoints (mm -> m), stamped now."""
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path
    p = Path()
    p.header.frame_id = frame
    p.header.stamp = node.get_clock().now().to_msg()
    for i, (x, y) in enumerate(pts):
        nx, ny = pts[min(i + 1, len(pts) - 1)]
        px, py = pts[max(i - 1, 0)] if i == len(pts) - 1 else (x, y)
        yaw = math.atan2(ny - py, nx - px) if (nx, ny) != (px, py) else 0.0
        ps = PoseStamped()
        ps.header = p.header
        ps.pose.position.x, ps.pose.position.y = x / 1000.0, y / 1000.0
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        p.poses.append(ps)
    return p


if __name__ == '__main__':
    d = json.load(open(sys.argv[1]))
    st = d.get('start') or d.get('raw_pose')
    pts, why, dt = plan((st[0], st[1]), tuple(d['zxy']), d['obs_legs'] if 'obs_legs' in d else d['raw'])
    print('%s in %.2f s' % (why, dt))
    for p in pts or []:
        print('  (%5.0f, %5.0f)' % p)
