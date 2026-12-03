#!/usr/bin/env python3
"""
FPMS live navigation - localise, replan, step. Hardware-free library.

WHAT THIS REPLACES
------------------
phase6's live route mode (SIMPLE_ROUTE, golden.py:5020) plans ONE intermediate
waypoint before it moves (sr_pick_mid, golden.py:5110) and then executes
turn-drive-turn-drive open loop. Nothing is replanned mid-drive, position is
never measured, and the return trip replays the outbound legs backwards from
_sr_meta. Any error on the way out is reproduced on the way home instead of
being corrected.

This module never plans a route in advance. Every step it:
    1. measures where the rover actually is, from the LiDAR (fpms_localise)
    2. rebuilds the costmap from the live scan, placed by that measured pose
    3. replans the whole path to the goal
    4. commits to ONE short pulse of motion
    5. stops, settles, and measures again
The path is therefore a consequence of what the rover can see right now, not a
script decided before it set off. It is slow by construction - roughly 40mm/s -
because every step is verified.

WHY PULSES AND NOT CONTINUOUS DRIVE
-----------------------------------
This chassis has no usable slow speed. golden.py:5046-5051 records the measured
cliff: duty 24 gives ~205mm/s, duty 22 gives ~21mm/s - a 10x drop for two
counts, because the motor deadzone sits at ~22. There is no closed-loop rate
control on the drive axis. So "slow" cannot come from lowering the duty; it has
to come from driving above the deadzone for a short time and then stopping.
A pulse is also what makes measurement honest: the scan is only trustworthy
when the chassis is stationary, which is why phase6 needs TURN_V5_SETTLE_S.

FRAME CONVENTIONS
-----------------
Arena mm, theta radians, 0 = +Y, clockwise-positive (golden.py:1594-1596).
Heading vector (sin t, cos t). Robot-relative x = right, y = forward.
See fpms_localise for the scan-side contract.
"""

import heapq
import math
import time

import numpy as np

import fpms_localise as FL

# ---- arena, taken from phase6 so the two agree ----------------------------
ARENA_X_MIN, ARENA_X_MAX = 0.0, 1000.0      # golden.py:157-158
ARENA_Y_MIN, ARENA_Y_MAX = 0.0, 1200.0      # golden.py:159-160
ROBOT_R = 115.0                             # golden.py:139 ROBOT_RADIUS
LIDAR_TO_FRONT = 160.0                      # golden.py:140

# ---- planner --------------------------------------------------------------
GRID_MM = 25.0            # costmap cell; 40x48 over the arena
INFLATE_MM = ROBOT_R + 35.0     # measured obstacles: radius + uncertainty
WALL_CLEAR_MM = ROBOT_R         # the arena edge is exact geometry, not a
                                # measurement, so it needs no extra margin
GOAL_TOL_MM = 45.0
LOOKAHEAD_MM = 240.0      # a near carrot makes the commanded bearing
                          # swing on pose noise, so the rover turns when
                          # it should just drive

# ---- stepping -------------------------------------------------------------
HEADING_TOL_DEG = 12.0     # inside this, drive rather than turn. Wide on
                           # purpose: the path is replanned every step, so
                           # a small heading error is absorbed by the next
                           # step instead of ground out by extra turns.
MAX_TURN_DEG = 180.0       # never command more than half a turn, ever
MAX_TURN_PULSE_DEG = 15.0  # one pulse. The chassis arcs while it turns
                           # (~143mm radius), so a big pulse drags further
                           # sideways than a drive step moves forward.
DRIVE_IF_WITHIN_DEG = 35.0 # drive when the goal is roughly ahead. Driving
                           # closes distance for any error under 90deg and
                           # the path is replanned every step; insisting on
                           # alignment first is what made it orbit.
FORCE_DRIVE_AFTER_TURNS = 3
REVERSE_IF_BEHIND_DEG = 115.0  # goal this far behind -> reverse, do not spin
REAR_STOP_MM = 230.0
MIN_TURN_MS = 70.0         # below this a turn pulse does nothing (deadzone)
MAX_TURN_MS = 1500.0       # cap on ONE turn pulse. Measured on this rover the
                           # turn rate is ~0.018 deg/ms at duty 38, so a 700ms
                           # cap meant 12.6deg per pulse and a 180deg turn cost
                           # 14 of them. Every pulse is still verified against
                           # the map afterwards, so a longer one is not a
                           # bigger commitment - just fewer stops.
SETTLE_S = 0.45            # chassis stop -> a clean LiDAR revolution
MAX_STEP_MM = 90.0         # never commit to more than this between fixes
MIN_CONF_INLIER = 0.55     # below this the pose is not believed
MIN_CONF_MARGIN = 0.06
FRONT_STOP_MM = 210.0      # measured range at which a forward pulse is refused
FRONT_CONE_DEG = 22

# ---- map maintenance ------------------------------------------------------
MAP_MERGE_CELL = 25.0      # dedup resolution when growing the map
MAP_MAX_POINTS = 24000


# ============================================================== live map =====

class LiveMap:
    """The static point map the localiser matches against.

    Seeded from one vantage point and then grown as the rover sees new
    surfaces. Growth is gated on pose confidence: a map that absorbs points
    placed by a bad pose corrupts itself permanently, which is the classic way
    a SLAM front end fails silently.
    """

    def __init__(self, cloud):
        self.cloud = np.asarray(cloud, dtype=np.float64)
        self._keys = set()
        self._index_existing()
        self.field = None
        self.rebuild()

    def _index_existing(self):
        for x, y in self.cloud:
            self._keys.add((int(x // MAP_MERGE_CELL), int(y // MAP_MERGE_CELL)))

    def rebuild(self):
        self.field = FL.LikelihoodField(self.cloud)
        return self.field

    def merge(self, arena_pts):
        """Add points not already represented. Returns how many were new."""
        if len(self.cloud) >= MAP_MAX_POINTS:
            return 0
        fresh = []
        for x, y in arena_pts:
            k = (int(x // MAP_MERGE_CELL), int(y // MAP_MERGE_CELL))
            if k not in self._keys:
                self._keys.add(k)
                fresh.append((x, y))
        if not fresh:
            return 0
        self.cloud = np.vstack([self.cloud, np.asarray(fresh)])
        return len(fresh)


# ================================================================ planner ====

class Costmap:
    """Occupancy over the arena, rebuilt from the live scan every step.

    Two sources, deliberately kept separate:
      - the arena boundary, which is geometry. The arena is taped on the floor
        inside a larger room, so the LiDAR cannot see its edges at all; they
        exist only as coordinates and must be imposed.
      - live scan returns that fall INSIDE the arena, which are real objects.
        These are placed using the LOCALISED pose. phase6 places them using
        odometry (scan_points, golden.py:544), so as odom drifts the obstacles
        smear - the map of the world degrades with exactly the error you most
        need it to survive.
    """

    def __init__(self, pose, scan_local, keepouts=(), inflate=INFLATE_MM):
        self.nx = int((ARENA_X_MAX - ARENA_X_MIN) / GRID_MM)
        self.ny = int((ARENA_Y_MAX - ARENA_Y_MIN) / GRID_MM)
        self.occ = np.zeros((self.ny, self.nx), dtype=bool)
        self.inflate = inflate

        pts = FL.local_to_arena(scan_local, pose) if len(scan_local) else np.zeros((0, 2))
        self.obstacle_pts = []
        for x, y in pts:
            if (ARENA_X_MIN <= x <= ARENA_X_MAX) and (ARENA_Y_MIN <= y <= ARENA_Y_MAX):
                self.obstacle_pts.append((x, y))
        for (kx, ky, kr) in keepouts:
            self._stamp(kx, ky, kr + inflate)
        for (x, y) in self.obstacle_pts:
            self._stamp(x, y, inflate)
        # Walls get a SMALLER margin than obstacles, deliberately. An obstacle
        # position is inferred from a scan and carries error; the arena edge is
        # a coordinate and carries none. Giving the wall the obstacle margin
        # makes the operator's own M2 unreachable - it sits 5mm inside the
        # legal limit by their explicit choice (see TARGET_COORDS).
        self._stamp_walls(WALL_CLEAR_MM)

    def _stamp(self, wx, wy, radius):
        r = int(radius / GRID_MM) + 1
        cx = int((wx - ARENA_X_MIN) / GRID_MM)
        cy = int((wy - ARENA_Y_MIN) / GRID_MM)
        x0, x1 = max(0, cx - r), min(self.nx - 1, cx + r)
        y0, y1 = max(0, cy - r), min(self.ny - 1, cy + r)
        for gy in range(y0, y1 + 1):
            for gx in range(x0, x1 + 1):
                if (gx - cx) ** 2 + (gy - cy) ** 2 <= r * r:
                    self.occ[gy, gx] = True

    def _stamp_walls(self, inflate):
        b = int(inflate / GRID_MM)
        if b <= 0:
            return
        self.occ[:b, :] = True
        self.occ[-b:, :] = True
        self.occ[:, :b] = True
        self.occ[:, -b:] = True

    def force_free(self, wx, wy):
        """Mark the cell containing a point as traversable.

        The grid is a routing aid, not the definition of legality. A goal can
        be a perfectly legal pose while the centre of its 25mm cell is not -
        M2 is exactly that case - and losing it to cell rounding would silently
        move the mission target.
        """
        gx, gy = self.cell(wx, wy)
        if 0 <= gx < self.nx and 0 <= gy < self.ny:
            self.occ[gy, gx] = False
            return True
        return False

    def cell(self, wx, wy):
        return (int((wx - ARENA_X_MIN) / GRID_MM),
                int((wy - ARENA_Y_MIN) / GRID_MM))

    def world(self, gx, gy):
        return (ARENA_X_MIN + (gx + 0.5) * GRID_MM,
                ARENA_Y_MIN + (gy + 0.5) * GRID_MM)

    def free(self, gx, gy):
        return (0 <= gx < self.nx and 0 <= gy < self.ny
                and not self.occ[gy, gx])

    def nearest_free(self, gx, gy, max_r=14):
        """Closest free cell. The rover's own cell can read occupied - its own
        footprint sits on returns from nearby objects - and refusing to plan
        from an occupied start is how a planner strands a rover that is
        perfectly able to drive away."""
        if self.free(gx, gy):
            return (gx, gy)
        for r in range(1, max_r):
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
                return (best[1], best[2])
        return None


def astar(cm, start, goal):
    """8-connected A* over the costmap. Small grid (40x48), runs in ms."""
    if start == goal:
        return [start]
    sx, sy = start
    gx, gy = goal
    openq = [(0.0, 0.0, start, None)]
    came, gscore = {}, {start: 0.0}
    nbrs = [(-1, 0), (1, 0), (0, -1), (0, 1),
            (-1, -1), (-1, 1), (1, -1), (1, 1)]
    while openq:
        _f, g, cur, parent = heapq.heappop(openq)
        if cur in came:
            continue
        came[cur] = parent
        if cur == goal:
            path, n = [], cur
            while n is not None:
                path.append(n)
                n = came[n]
            return path[::-1]
        cx, cy = cur
        for dx, dy in nbrs:
            nx_, ny_ = cx + dx, cy + dy
            if not cm.free(nx_, ny_):
                continue
            step = 1.41421 if dx and dy else 1.0
            ng = g + step
            if ng < gscore.get((nx_, ny_), 1e18):
                gscore[(nx_, ny_)] = ng
                h = math.hypot(nx_ - gx, ny_ - gy)
                heapq.heappush(openq, (ng + h, ng, (nx_, ny_), cur))
    return None


def plan_path(pose, goal_xy, scan_local, keepouts=()):
    """Replan from scratch. Returns (world_path, costmap, note)."""
    cm = Costmap(pose, scan_local, keepouts)
    legal, _why = point_is_legal(goal_xy, cm, keepouts)
    if legal:
        cm.force_free(goal_xy[0], goal_xy[1])
    s = cm.nearest_free(*cm.cell(pose[0], pose[1]))
    if s is None:
        return None, cm, "rover is boxed in - no free cell within 350mm"
    g = cm.nearest_free(*cm.cell(goal_xy[0], goal_xy[1]))
    if g is None:
        return None, cm, "goal is inside an obstacle and has no free cell near it"
    cells = astar(cm, s, g)
    if not cells:
        return None, cm, "no route to the goal through the live obstacles"
    return [cm.world(cx, cy) for (cx, cy) in cells], cm, "ok"


def point_is_legal(pt, cm, keepouts=()):
    """Is this exact coordinate a pose the rover could stand at?

    Tested against real distances, not grid cells: walls by WALL_CLEAR_MM,
    measured obstacles and keepouts by INFLATE_MM.
    """
    x, y = pt
    if not (ARENA_X_MIN + WALL_CLEAR_MM <= x <= ARENA_X_MAX - WALL_CLEAR_MM):
        return False, "%.0fmm from the side wall, needs %.0f" % (
            min(x - ARENA_X_MIN, ARENA_X_MAX - x), WALL_CLEAR_MM)
    if not (ARENA_Y_MIN + WALL_CLEAR_MM <= y <= ARENA_Y_MAX - WALL_CLEAR_MM):
        return False, "%.0fmm from the end wall, needs %.0f" % (
            min(y - ARENA_Y_MIN, ARENA_Y_MAX - y), WALL_CLEAR_MM)
    for (ox, oy) in cm.obstacle_pts:
        d = math.hypot(ox - x, oy - y)
        if d < INFLATE_MM:
            return False, "%.0fmm from an obstacle return, needs %.0f" % (d, INFLATE_MM)
    for (kx, ky, kr) in keepouts:
        d = math.hypot(kx - x, ky - y)
        if d < kr + INFLATE_MM:
            return False, "inside a keepout"
    return True, "clear"


def resolve_goal(pose, goal_xy, scan_local, keepouts=()):
    """Turn a requested goal into one the rover can actually stand on.

    A goal inside an inflated obstacle is unreachable by construction. phase6
    would drive at it anyway; the simulation showed the cost of resolving it
    silently every step instead - the rover chased a point it could never
    occupy for 66 steps, turning 52 times, because the arrival test used the
    REQUESTED goal while the planner steered to a substitute. Resolve once,
    say so, and judge arrival against the same point we steer to.
    """
    cm = Costmap(pose, scan_local, keepouts)
    legal, why = point_is_legal(goal_xy, cm, keepouts)
    if legal:
        return tuple(goal_xy), "goal is clear"
    gx, gy = cm.cell(goal_xy[0], goal_xy[1])
    if cm.free(gx, gy):
        return tuple(goal_xy), "goal is clear"
    alt = cm.nearest_free(gx, gy)
    if alt is None:
        return None, ("goal (%.0f, %.0f) is not reachable (%s) and there is no "
                      "free space within 350mm of it"
                      % (goal_xy[0], goal_xy[1], why))
    wx, wy = cm.world(*alt)
    d = math.hypot(wx - goal_xy[0], wy - goal_xy[1])
    return (wx, wy), ("goal (%.0f, %.0f) is blocked (%s) - closest reachable "
                      "point is (%.0f, %.0f), %.0fmm away"
                      % (goal_xy[0], goal_xy[1], why, wx, wy, d))


def carrot(path, pose, lookahead=LOOKAHEAD_MM):
    """Pick the point on the path to aim at.

    Walk forward until far enough away to give a stable bearing; a waypoint
    that is 20mm away produces a heading command dominated by pose noise.
    """
    if not path:
        return None
    px, py = pose[0], pose[1]
    for (wx, wy) in path:
        if math.hypot(wx - px, wy - py) >= lookahead:
            return (wx, wy)
    return path[-1]


# ============================================================== geometry =====

def bearing_to(pose, wx, wy):
    """Arena bearing from pose to a point, in the 0=+Y clockwise convention."""
    return math.atan2(wx - pose[0], wy - pose[1])


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def gap_mm(ranges_mm, centre_deg=0, cone_deg=FRONT_CONE_DEG):
    """Nearest return in a cone, straight off the raw buffer.

    Deliberately raw: phase6 learned the hard way (golden.py:2121) that the
    arena-filtered point list can delete the very thing you are about to hit.
    """
    best = 9999.0
    for d in range(centre_deg - cone_deg, centre_deg + cone_deg + 1):
        v = ranges_mm[d % 360]
        if v and v > FL.MIN_RANGE_MM:
            best = min(best, float(v))
    return best


def front_gap_mm(ranges_mm, cone_deg=FRONT_CONE_DEG):
    return gap_mm(ranges_mm, 0, cone_deg)


def rear_gap_mm(ranges_mm, cone_deg=FRONT_CONE_DEG):
    """The LiDAR sees all 360 degrees, so reversing is only blind if nobody
    looks (golden.py:2140)."""
    return gap_mm(ranges_mm, 180, cone_deg)


# =========================================================== step controller ==

class StepResult(dict):
    pass


class Navigator:
    """Localise -> replan -> one pulse -> stop. Repeat.

    The caller supplies three hardware callbacks so this class stays testable
    and hardware-free:
        get_scan()            -> 360-element millimetre array
        pulse_forward(ms)     -> drive forward for ms, then stop
        pulse_turn(deg_sign, ms) -> turn in place, then stop
    """

    def __init__(self, live_map, get_scan, pulse_forward, pulse_turn,
                 log=None, lidar_offset=(0.0, 0.0), on_pose=None,
                 pulse_back=None):
        self.map = live_map
        # Called with every confident fix. Without it the outside world only
        # learns where the rover is once the run ends, which is exactly when
        # the information stops being useful.
        self.on_pose = on_pose
        self.get_scan = get_scan
        self.pulse_forward = pulse_forward
        self.pulse_turn = pulse_turn
        # Reversing is what stops the rover turning around. A 180deg turn
        # costs ~7 verified pulses and drags the chassis sideways on every
        # one; backing up costs nothing extra and the rear is just as
        # visible to a 360deg sensor.
        self.pulse_back = pulse_back
        self.log = log or (lambda m, t="i": None)
        self.loc = FL.Localiser(live_map.field, lidar_offset)
        self.pose = None
        # Motion model, learned live by measuring what a pulse actually did.
        # Seeded from phase6's measured duty-24 speed (~205mm/s, golden.py:5047)
        # and its duty-50 turn rate (~65deg/s, golden.py:5264).
        self.mm_per_ms = 0.205
        self.deg_per_ms = 0.065
        self.grow_map = True
        self.stats = {"steps": 0, "turns": 0, "drives": 0, "map_added": 0}
        # Anti-oscillation. A turn pulse has a floor (the chassis deadzone
        # means a very short pulse does nothing at all), so a heading error
        # smaller than one pulse can be chased forever, alternating sign.
        self._last_turn_sign = 0
        self._turn_run = 0
        self._turns_since_drive = 0

    # -- pose ---------------------------------------------------------------

    def fix(self, prior=None, win_mm=300.0, win_deg=25.0):
        """Take a pose fix. Returns the localiser result dict."""
        rng = self.get_scan()
        p = prior if prior is not None else (self.pose or (0.0, 0.0, 0.0))
        r = self.loc.localise(rng, p, win_mm=win_mm, win_deg=win_deg)
        r["ranges"] = rng
        if r.get("ok"):
            r["confident"] = (r["inlier"] >= MIN_CONF_INLIER
                              and r["margin"] >= MIN_CONF_MARGIN)
            if r["confident"]:
                self.pose = r["pose"]
                if self.on_pose:
                    try:
                        self.on_pose(r["pose"], {
                            "score": round(r["score"], 3),
                            "inlier": round(r["inlier"], 3),
                            "margin": round(r["margin"], 3),
                            "points": r["n_points"]})
                    except Exception:
                        pass
        else:
            r["confident"] = False
        return r

    def observe_and_grow(self, fixr):
        """Fold newly-seen surfaces into the map, but only from a good fix."""
        if not (self.grow_map and fixr.get("confident")):
            return 0
        if fixr["inlier"] < 0.75:
            return 0
        local = FL.ranges_to_local(fixr["ranges"])
        added = self.map.merge(FL.local_to_arena(local, fixr["pose"]))
        if added:
            self.stats["map_added"] += added
            self.loc.field = self.map.rebuild()
        return added

    # -- one step -----------------------------------------------------------

    def step(self, goal_xy, keepouts=()):
        """One localise-replan-pulse cycle. Returns a StepResult."""
        out = StepResult(moved=False, done=False, abort=None, note="")
        fx = self.fix()
        if not fx.get("ok"):
            out["abort"] = "scan unusable: %s" % fx.get("reason")
            return out
        if not fx["confident"]:
            out["abort"] = ("pose not trustworthy (inlier %.2f, margin %.2f) - "
                            "refusing to move blind"
                            % (fx["inlier"], fx["margin"]))
            out["fix"] = fx
            return out
        pose = fx["pose"]
        out["pose"] = pose
        out["fix"] = fx
        self.stats["steps"] += 1

        dist = math.hypot(goal_xy[0] - pose[0], goal_xy[1] - pose[1])
        out["dist_mm"] = dist
        if dist <= GOAL_TOL_MM:
            out["done"] = True
            out["note"] = "at goal (%.0fmm)" % dist
            return out

        local = FL.ranges_to_local(fx["ranges"])
        path, cm, note = plan_path(pose, goal_xy, local, keepouts)
        out["note"] = note
        out["path"] = path
        if path is None:
            out["abort"] = note
            return out

        aim = carrot(path, pose)
        out["aim"] = aim
        err = wrap(bearing_to(pose, aim[0], aim[1]) - pose[2])
        err_deg = math.degrees(err)
        out["heading_err_deg"] = err_deg

        # ---- if the goal is behind us, back towards it instead of spinning
        rev_err = math.degrees(wrap(err - math.pi))
        if (self.pulse_back is not None
                and abs(err_deg) > REVERSE_IF_BEHIND_DEG
                and abs(rev_err) < abs(err_deg)):
            rgap = rear_gap_mm(fx["ranges"])
            out["rear_gap_mm"] = rgap
            if abs(rev_err) <= HEADING_TOL_DEG and rgap > REAR_STOP_MM:
                room = min(dist, MAX_STEP_MM, max(0.0, rgap - REAR_STOP_MM))
                if room >= 12.0:
                    ms = int(min(500.0, max(70.0,
                                            room / max(self.mm_per_ms, 1e-3))))
                    self._last_turn_sign = 0
                    self._turn_run = 0
                    self._turns_since_drive = 0
                    self.pulse_back(ms)
                    time.sleep(SETTLE_S)
                    self.stats["drives"] += 1
                    out["moved"] = True
                    out["action"] = "reverse %.0fmm (%dms)" % (room, ms)
                    self._learn_drive(fx, ms)
                    return out
            # Not lined up to reverse yet. Turn onto the REVERSED bearing,
            # which is the short way round - turning onto the forward bearing
            # would be the long way and is the spinning we are removing.
            err_deg = rev_err

        # ---- turn only if the goal is not even roughly ahead
        forced = self._turns_since_drive >= FORCE_DRIVE_AFTER_TURNS
        if abs(err_deg) > DRIVE_IF_WITHIN_DEG and not forced:
            want = max(-MAX_TURN_DEG, min(MAX_TURN_DEG, err_deg))
            want = max(-MAX_TURN_PULSE_DEG, min(MAX_TURN_PULSE_DEG, want))
            sign = 1 if want > 0 else -1
            ms = int(min(MAX_TURN_MS, max(MIN_TURN_MS,
                                          abs(want) / max(self.deg_per_ms, 1e-3))))
            # Would the shortest pulse this chassis can actually execute
            # overshoot straight past the tolerance and back out the far side?
            # Then turning makes the heading worse, not better - drive instead.
            least = MIN_TURN_MS * self.deg_per_ms
            if least > abs(err_deg) + HEADING_TOL_DEG:
                out["note"] = ("heading off %+.1fdeg but the smallest turn "
                               "pulse is %.1fdeg - driving instead"
                               % (err_deg, least))
            elif sign == -self._last_turn_sign and self._turn_run >= 2:
                out["abort"] = ("turn is oscillating around %+.1fdeg - the "
                                "heading cannot be resolved more finely than "
                                "one %.1fdeg pulse" % (err_deg, least))
                return out
            else:
                self._turn_run = self._turn_run + 1 if sign == self._last_turn_sign else 1
                self._last_turn_sign = sign
                self.pulse_turn(sign, ms)
                time.sleep(SETTLE_S)
                self.stats["turns"] += 1
                self._turns_since_drive += 1
                out["moved"] = True
                out["action"] = "turn %+.1fdeg (%dms)" % (want, ms)
                self._learn_turn(fx, want, ms)
                return out

        # ---- drive, but only if the way is measurably clear
        gap = front_gap_mm(fx["ranges"])
        out["front_gap_mm"] = gap
        if gap <= FRONT_STOP_MM:
            out["abort"] = ("obstacle %.0fmm ahead (chassis %.0fmm) - "
                            "not driving into it" % (gap, gap - LIDAR_TO_FRONT))
            return out
        room = min(dist, MAX_STEP_MM, max(0.0, gap - FRONT_STOP_MM))
        if room < 12.0:
            out["abort"] = "no room to advance (%.0fmm)" % room
            return out
        ms = int(min(500.0, max(70.0, room / max(self.mm_per_ms, 1e-3))))
        self._last_turn_sign = 0
        self._turn_run = 0
        self._turns_since_drive = 0
        self.pulse_forward(ms)
        time.sleep(SETTLE_S)
        self.stats["drives"] += 1
        out["moved"] = True
        out["action"] = "forward %.0fmm (%dms)" % (room, ms)
        self._learn_drive(fx, ms)
        return out

    # -- motion model learning ----------------------------------------------

    def _learn_drive(self, before, ms):
        after = self.fix(prior=before["pose"], win_mm=200.0, win_deg=12.0)
        if not after.get("confident"):
            return
        d = math.hypot(after["pose"][0] - before["pose"][0],
                       after["pose"][1] - before["pose"][1])
        if ms > 60 and d > 5.0:
            obs = d / ms
            self.mm_per_ms += 0.35 * (obs - self.mm_per_ms)
            self.mm_per_ms = max(0.02, min(0.60, self.mm_per_ms))
        self.observe_and_grow(after)

    def _learn_turn(self, before, want_deg, ms):
        after = self.fix(prior=before["pose"], win_mm=200.0, win_deg=45.0)
        if not after.get("confident"):
            return
        dth = abs(math.degrees(wrap(after["pose"][2] - before["pose"][2])))
        if ms > 60 and dth > 1.5:
            obs = dth / ms
            self.deg_per_ms += 0.35 * (obs - self.deg_per_ms)
            self.deg_per_ms = max(0.005, min(0.40, self.deg_per_ms))
        self.observe_and_grow(after)

    def face(self, target_deg, tol_deg=4.0, max_pulses=25, should_stop=None):
        """Square the chassis to an absolute arena heading, measured not guessed.

        goto() only ever targets a position, so it leaves the rover pointing
        wherever the last approach happened to leave it. Anything aimed - the
        spray, a dock - needs the heading set explicitly. Each pulse is checked
        against the map, so this converges rather than trusting a turn rate.
        """
        tgt = math.radians(target_deg)
        for i in range(max_pulses):
            if should_stop and should_stop():
                return False, "stopped"
            fx = self.fix(win_mm=200.0, win_deg=60.0)
            if not fx.get("ok"):
                return False, "scan unusable: %s" % fx.get("reason")
            if not fx.get("confident"):
                return False, ("pose not trustworthy (inlier %.2f)"
                               % fx.get("inlier", 0.0))
            err = math.degrees(wrap(tgt - fx["pose"][2]))
            if abs(err) <= tol_deg:
                return True, ("facing %.1fdeg (off %+.1f, %d pulses)"
                              % (target_deg, err, i))
            want = max(-MAX_TURN_PULSE_DEG, min(MAX_TURN_PULSE_DEG, err))
            ms = int(min(MAX_TURN_MS, max(MIN_TURN_MS,
                                          abs(want) / max(self.deg_per_ms, 1e-3))))
            least = MIN_TURN_MS * self.deg_per_ms
            if least > abs(err) + tol_deg:
                return True, ("facing %.1fdeg (off %+.1f - finer than one "
                              "%.1fdeg pulse)" % (target_deg, err, least))
            self.pulse_turn(1 if want > 0 else -1, ms)
            time.sleep(SETTLE_S)
            self.stats["turns"] += 1
        return False, "could not square up within %d pulses" % max_pulses

    def settle_at(self, goal_xy, face_deg, pos_tol=GOAL_TOL_MM, deg_tol=5.0,
                  max_rounds=10, keepouts=(), should_stop=None):
        """Reach a point AND a heading, alternating between the two.

        face() on its own is not enough, and the rover proved it: squaring up
        135deg dragged the chassis 105mm sideways and left it against the wall
        with the match quality down from 1.00 to 0.70. Turning fixes the
        heading and spoils the position; driving fixes the position and spoils
        the heading. Alternating them, each verified against the map,
        converges - either one alone does not.
        """
        for i in range(max_rounds):
            if should_stop and should_stop():
                return False, "stopped"
            fx = self.fix(win_mm=250.0, win_deg=60.0)
            if not fx.get("confident"):
                return False, "pose not trustworthy"
            pose = fx["pose"]
            derr = math.hypot(goal_xy[0] - pose[0], goal_xy[1] - pose[1])
            herr = math.degrees(wrap(math.radians(face_deg) - pose[2]))
            if derr <= pos_tol and abs(herr) <= deg_tol:
                return True, ("settled at (%.0f, %.0f) facing %.0f "
                              "(off %.0fmm, %+.1fdeg, %d rounds)"
                              % (pose[0], pose[1], face_deg, derr, herr, i))
            if derr > pos_tol:
                ok, note = self.goto(goal_xy, keepouts=keepouts, max_steps=25,
                                     should_stop=should_stop)
                if not ok:
                    return False, "could not re-reach the point: %s" % note
            else:
                fok, fnote = self.face(face_deg, tol_deg=deg_tol, max_pulses=5,
                                       should_stop=should_stop)
                if not fok and "stopped" in fnote:
                    return False, fnote
        return False, "could not settle on both position and heading"

    # -- full run -----------------------------------------------------------

    def goto(self, goal_xy, keepouts=(), max_steps=140, should_stop=None,
             face_deg=None):
        """Drive to a goal, one verified step at a time."""
        fx = self.fix()
        if not fx.get("ok"):
            return False, "scan unusable: %s" % fx.get("reason")
        if not fx.get("confident"):
            return False, ("cannot establish pose (inlier %.2f, margin %.2f)"
                           % (fx["inlier"], fx["margin"]))
        local = FL.ranges_to_local(fx["ranges"])
        goal, why = resolve_goal(fx["pose"], goal_xy, local, keepouts)
        if goal is None:
            self.log("NAV2 %s" % why, "e")
            return False, why
        if why != "goal is clear":
            self.log("NAV2 %s" % why, "w")
        self.log("NAV2 goto (%.0f, %.0f) from (%.0f, %.0f) - live replanning, "
                 "%.0fmm steps" % (goal[0], goal[1], fx["pose"][0],
                                   fx["pose"][1], MAX_STEP_MM), "k")

        stalled = 0
        best = None            # closest approach so far
        since_gain = 0         # steps since we last got meaningfully closer
        for i in range(max_steps):
            if should_stop and should_stop():
                self.log("NAV2 stop requested", "w")
                return False, "stopped"
            r = self.step(goal, keepouts)
            if r.get("abort"):
                self.log("NAV2 abort: %s" % r["abort"], "e")
                return False, r["abort"]
            if r.get("done"):
                self.log("NAV2 arrived: %s" % r["note"], "k")
                if face_deg is not None:
                    fok, fnote = self.settle_at(goal, face_deg,
                                                keepouts=keepouts,
                                                should_stop=should_stop)
                    self.log("NAV2 settle: %s" % fnote, "k" if fok else "w")
                    return True, "%s; %s" % (r["note"], fnote)
                return True, r["note"]

            d = r.get("dist_mm")
            if d is not None:
                if best is None or d < best - 15.0:
                    best, since_gain = d, 0
                else:
                    since_gain += 1
                # Distance to the goal is the only measure of progress that
                # matters. Steps alone are not: the rover can turn, drive and
                # replan indefinitely while getting no nearer.
                if since_gain >= 12:
                    msg = ("no closer to the goal in 12 steps (best %.0fmm, "
                           "now %.0fmm) - giving up rather than circling"
                           % (best, d))
                    self.log("NAV2 abort: %s" % msg, "e")
                    return False, msg

            if r.get("moved"):
                stalled = 0
                p = r["pose"]
                self.log("NAV2 %02d  at (%.0f,%.0f) hdg %+.1f  %.0fmm to go  %s"
                         % (i, p[0], p[1], math.degrees(p[2]) % 360.0,
                            d if d is not None else -1, r.get("action", "")), "i")
            else:
                stalled += 1
                if stalled >= 3:
                    return False, "no progress for 3 steps: %s" % r.get("note", "")
        return False, "step budget exhausted (%d steps)" % max_steps
