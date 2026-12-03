#!/usr/bin/env python3
"""Route geometry and LiDAR rotation measurement. No ROS, no hardware.

Everything here is a pure function of numbers so it can be tested on a laptop
before it is ever allowed to move a rover. The ROS node that drives the robot
lives in route_mission.py and imports this.

WHAT THIS EXISTS TO DO
----------------------
The operator's sketch is a two-segment detour:

    Turn 1  onto a heading that clears the obstacle
    Move 1  straight, until CLEAR of the obstacle
    Turn 2  to look EXACTLY at the zone
    Move 2  straight in, docking

Nav2's A* supplies WHERE to go. It returns a dense grid path - hundreds of
poses one cell apart - which is the wrong shape to execute on this chassis.
simplify_path() reduces it to the handful of corners the operator drew.

Then turn_error_deg() measures how far the rover ACTUALLY turned, from the
LiDAR, because on this rover no yaw source has ever been trustworthy:
the fused board yaw under-read by 1.60x, the gyro RATE under-read by ~4x, and
odometry theta was once frozen at 0.0 across 139 degrees of real turning. The
scan is the only witness that has never lied about rotation.
"""
import math

# ---------------------------------------------------------------------------
# angles
# ---------------------------------------------------------------------------


def ang_norm(a):
    """Wrap radians to (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def ang_diff_deg(a_deg, b_deg):
    """Signed a-b in degrees, wrapped to (-180, 180]."""
    return ((a_deg - b_deg + 180.0) % 360.0) - 180.0


def bearing_deg(frm, to):
    """Compass-free bearing of `to` seen from `frm`, degrees CCW from +x."""
    return math.degrees(math.atan2(to[1] - frm[1], to[0] - frm[0]))


# ---------------------------------------------------------------------------
# path simplification
# ---------------------------------------------------------------------------


def _perp_dist(p, a, b):
    """Distance from p to the segment ab."""
    ax, ay = a
    bx, by = b
    px, py = p
    dx, dy = bx - ax, by - ay
    den = dx * dx + dy * dy
    if den <= 1e-12:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / den))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def rdp(points, eps):
    """Ramer-Douglas-Peucker. Keeps the corners, drops the filler.

    Written out rather than pulled from a library because Nav2 ships no path
    corner-extractor: its smoothers (SimpleSmoother, SavitzkyGolay,
    Constrained) make a dense path SMOOTHER, which is the opposite of what a
    turn-then-drive executor wants. Twenty lines is cheaper than a dependency.
    """
    if len(points) < 3:
        return list(points)
    worst, idx = 0.0, 0
    for i in range(1, len(points) - 1):
        d = _perp_dist(points[i], points[0], points[-1])
        if d > worst:
            worst, idx = d, i
    if worst <= eps:
        return [points[0], points[-1]]
    left = rdp(points[:idx + 1], eps)
    right = rdp(points[idx:], eps)
    return left[:-1] + right


def simplify_path(path, eps_m=0.06, min_seg_m=0.18):
    """Dense A* path -> the few corners worth turning for.

    eps_m     how far the simplified path may deviate from A*'s. 60mm is
              under the 80mm inscribed radius, so a corner-cut cannot put the
              body anywhere A* did not already clear.
    min_seg_m segments shorter than this are not worth a turn. This chassis
              ARCS through a ~143mm pivot radius, so every turn is also a
              translation of that order - a 100mm segment costs more error in
              turning to it than it buys in accuracy. Merging them is what
              keeps the route to the two moves the operator asked for.
    """
    pts = [(float(x), float(y)) for x, y in path]
    if len(pts) < 2:
        return pts
    out = rdp(pts, eps_m)

    # drop corners that are too close together to be worth a separate turn
    merged = [out[0]]
    for p in out[1:-1]:
        if math.hypot(p[0] - merged[-1][0], p[1] - merged[-1][1]) >= min_seg_m:
            merged.append(p)
    merged.append(out[-1])
    if (len(merged) > 2
            and math.hypot(merged[-1][0] - merged[-2][0],
                           merged[-1][1] - merged[-2][1]) < min_seg_m):
        merged.pop(-2)          # the last corner, not the goal
    return merged


def turns_in(waypoints, start_heading_deg):
    """Describe a waypoint list as the turn/move pairs that execute it.

    Returns [(turn_deg, move_m, target_xy), ...] where turn_deg is RELATIVE to
    the heading the rover will already be on. Purely descriptive - the mission
    re-measures its pose between segments rather than trusting this - but it
    is what lets the plan be printed and sanity-checked before anything moves.
    """
    segs = []
    h = start_heading_deg
    for i in range(1, len(waypoints)):
        a, b = waypoints[i - 1], waypoints[i]
        brg = bearing_deg(a, b)
        segs.append((ang_diff_deg(brg, h),
                     math.hypot(b[0] - a[0], b[1] - a[1]), b))
        h = brg
    return segs


# ---------------------------------------------------------------------------
# LiDAR: rotation measurement
# ---------------------------------------------------------------------------


# MEASURED 2026-08-26 with the rover stationary: a stable return arc on the
# RIGHT side, bearings -80 to -53 degrees, ranges 140-180mm, identical across
# five consecutive scans with 0mm spread. In cartesian that is an object 30 to
# 110mm ahead and 138 to 177mm to the side - i.e. part of the rover, not part
# of the arena.
#
# It matters because SELF_FILTER_MM is 170: the 170-180mm portion leaks past
# the filter, projects to ~98mm "ahead" in the corridor test, and blocks every
# drive. It also reaches Nav2's obstacle layer, which marks an obstacle glued
# to the rover - which is why A* returned nine corners and a 163mm opening leg
# instead of two clean segments.
#
# Masked by SECTOR rather than by raising the global range filter, so genuine
# obstacles dead ahead at 180-220mm are still seen.
SELF_MASK = ((-85.0, -48.0, 210.0),)


def _self_masked(angle_deg, mm, mask=SELF_MASK):
    for lo, hi, lim in mask:
        if lo <= angle_deg <= hi and mm <= lim:
            return True
    return False


def _clean(ranges, range_max, self_filter_m=0.17):
    """Ranges -> list of float or None, with junk marked unknown.

    A zero bin and a saturated bin are both ABSENCE OF INFORMATION. Treating
    either as a real range is what turns a dock into a collision abort, and in
    a correlation it drags the match toward whichever shift lines up the most
    zeros. self_filter_m drops the rover's own chassis (measured 130-150mm).
    """
    sat = range_max * 0.995 if range_max else 1e9
    out = []
    for r in ranges:
        if r is None or not math.isfinite(r) or r <= 0.0 or r >= sat:
            out.append(None)
        elif r <= self_filter_m:
            out.append(None)
        else:
            out.append(float(r))
    return out


def rotation_between(prev, curr, angle_increment, max_deg=45.0,
                     range_max=12.0, min_overlap=40, centre_deg=0.0):
    """How far the scanner rotated between two scans, degrees CCW. Or None.

    centre_deg centres the search window on a PRIOR rather than on zero. This
    is what makes a large turn measurable: a stationary-to-stationary match
    across 90 degrees can alias onto a wrong shift in a room with any
    repeating structure, but searching +-max_deg around a rough estimate
    accumulated during the turn cannot. Aliasing is not hypothetical here -
    matching one big turn in a single step over-read the scale by 2x when
    that was tried on this rover.

    A rotation-only scan matcher, which is the one job scan matching is
    genuinely good at here. (Full scan-matching LOCALISATION was tried on this
    arena and invented ~800mm of error - the boundary is floor tape the
    scanner looks over, so there is nothing static to fix a POSITION against.
    Rotation is different: it needs only that the room keeps the same
    silhouette, which it does.)

    Both scans share an angle_increment, so rotating by k bins is a cyclic
    shift. If the scanner turned CCW by D, a feature previously at angle t is
    now at t-D, so curr[i] should match prev[i + D/inc]. Score every shift by
    mean absolute range difference over the bins where BOTH scans know a
    range, then fit a parabola through the best three for sub-bin precision.

    Call this INCREMENTALLY during a turn and accumulate. Matching one latched
    pre-turn scan against a post-turn scan aliases on a big turn and over-read
    the scale by 2x when that was tried.
    """
    n = min(len(prev), len(curr))
    if n < 8 or not angle_increment:
        return None
    a = _clean(prev[:n], range_max)
    b = _clean(curr[:n], range_max)
    kmax = int(abs(math.radians(max_deg) / angle_increment))
    kmax = max(1, min(kmax, n // 2))
    kc = int(round(math.radians(centre_deg) / angle_increment))

    best_k, best_cost, costs = None, None, {}
    for k in range(kc - kmax, kc + kmax + 1):
        tot, cnt = 0.0, 0
        for i in range(n):
            x = a[(i + k) % n]
            y = b[i]
            if x is None or y is None:
                continue
            tot += abs(x - y)
            cnt += 1
        if cnt < min_overlap:
            continue
        c = tot / cnt
        costs[k] = c
        if best_cost is None or c < best_cost:
            best_cost, best_k = c, k
    if best_k is None:
        return None

    # sub-bin: parabola through (k-1, k, k+1)
    shift = float(best_k)
    cm, c0, cp = costs.get(best_k - 1), costs[best_k], costs.get(best_k + 1)
    if cm is not None and cp is not None:
        den = cm - 2.0 * c0 + cp
        if abs(den) > 1e-12:
            adj = 0.5 * (cm - cp) / den
            if -1.0 < adj < 1.0:
                shift += adj
    return math.degrees(shift * angle_increment)


def turn_error_deg(prev, curr, angle_increment, asked_deg, **kw):
    """Measured minus asked. Positive means it OVERTURNED."""
    got = rotation_between(prev, curr, angle_increment, **kw)
    if got is None:
        return None, None
    return got, ang_diff_deg(got, asked_deg)


# ---------------------------------------------------------------------------
# LiDAR: is the way ahead clear?
# ---------------------------------------------------------------------------


def cone_min_mm(ranges, angle_min, angle_increment, range_max,
                centre_deg=0.0, half_deg=25.0, self_filter_m=0.17):
    """Nearest real return in a cone about `centre_deg`, in mm, or None.

    None is UNKNOWN, never "clear". Callers must treat it as such.
    """
    a = _clean(ranges, range_max, self_filter_m)
    best = None
    for i, r in enumerate(a):
        if r is None:
            continue
        ang = math.degrees(angle_min + i * angle_increment)
        if abs(ang_diff_deg(ang, centre_deg)) > half_deg:
            continue
        mm = r * 1000.0
        if _self_masked(ang, mm):
            continue
        if best is None or mm < best:
            best = mm
    return best


def corridor_clear_mm(ranges, angle_min, angle_increment, range_max,
                      heading_deg, half_width_mm, reach_mm,
                      self_filter_m=0.17):
    """Nearest return inside a RECTANGULAR corridor ahead, mm, or None.

    A cone is the wrong shape for "can I drive down there": it flares, so at
    900mm a +-25 degree cone is 760mm wide and every wall in the room is
    inside it. A corridor of the body's own width answers the question the
    rover actually has - is anything in the box I am about to sweep through.
    """
    a = _clean(ranges, range_max, self_filter_m)
    h = math.radians(heading_deg)
    ch, sh = math.cos(h), math.sin(h)
    best = None
    for i, r in enumerate(a):
        if r is None:
            continue
        ang = angle_min + i * angle_increment
        if _self_masked(math.degrees(ang), r * 1000.0):
            continue
        x, y = r * math.cos(ang) * 1000.0, r * math.sin(ang) * 1000.0
        # into the corridor frame: along = forward, across = lateral
        along = x * ch + y * sh
        across = -x * sh + y * ch
        if along <= 0.0 or along > reach_mm:
            continue
        if abs(across) > half_width_mm:
            continue
        if best is None or along < best:
            best = along
    return best


# The widest a single obstacle's radius may be estimated as. Beyond this the
# cluster is not one round object and the estimate is not trustworthy.
RADIUS_MAX_MM = 90.0


def obstacle_bearing_mm(ranges, angle_min, angle_increment, range_max,
                        max_range_mm=1400.0, self_filter_m=0.17):
    """The nearest cluster ahead: (bearing_deg, range_mm, n_returns) or None.

    The arena has no walls the scanner can see, so inside `max_range_mm` there
    is normally exactly one thing: the obstacle. This is what lets the route
    be checked against reality instead of only against the costmap.
    """
    a = _clean(ranges, range_max, self_filter_m)
    pts = []
    for i, r in enumerate(a):
        if r is None:
            continue
        mm = r * 1000.0
        if mm > max_range_mm:
            continue
        ang = math.degrees(angle_min + i * angle_increment)
        if _self_masked(ang, mm):
            continue
        pts.append((ang, mm))
    if not pts:
        return None
    # cluster by angle around the nearest return
    pts.sort(key=lambda p: p[1])
    seed = pts[0]
    grp = [p for p in pts if abs(ang_diff_deg(p[0], seed[0])) <= 25.0]
    n = len(grp)
    bs = sorted(p[0] for p in grp)
    rs = sorted(p[1] for p in grp)
    bearing = bs[n // 2]
    face = rs[n // 2]

    # CORRECT THE NEAR-FACE BIAS. These ranges are distances to the visible
    # SURFACE; the centre of a round obstacle is one radius further along the
    # line of sight. That bias would cancel if every observation were taken
    # from the same place, but the landmark is latched from the start box and
    # re-observed from the detour corner some 60 degrees away, so the offset
    # points in a different direction each time and what survives is a LATERAL
    # error of order the radius.
    #
    # The cluster's own angular extent gives the radius:
    #     radius ~= range * sin(half the angular width)
    # For the ~67mm obstacle that is ~34mm, which at a 700mm aiming range is
    # 2.8 degrees of bearing error - the residual that was being reported.
    #
    # Clamped, because a cluster that spreads wide from two merged objects or a
    # grazing hit would otherwise report a huge radius and throw the landmark
    # further off than the bias it is meant to remove.
    half_w = math.radians(max(0.0, (bs[-1] - bs[0]) * 0.5))
    radius = min(RADIUS_MAX_MM, face * math.sin(half_w))
    return bearing, face + radius, n


# ---------------------------------------------------------------------------
# costmap: string-pulling the plan down to the fewest corners
# ---------------------------------------------------------------------------
#
# WHY THIS EXISTS. Theta* already returns an any-angle path, but in a 1000mm
# arena the inflation gradient covers most of the free space, so its route
# still arrived as four segments - 518mm, 175mm, 79mm, 212mm. A 79mm segment
# is not worth a turn on a chassis that translates ~143mm every time it
# pivots: turning to it costs more error than driving it buys.
#
# The wrong fix is to loosen the RDP tolerance until the corners disappear,
# because RDP only measures deviation from the ORIGINAL path - it has no idea
# what is in the arena, and a corner cut on geometry alone can pass straight
# through the obstacle A* went round.
#
# The right fix is the standard one: greedy line-of-sight shortcutting, also
# called string pulling or path pruning. Walk from the current waypoint and
# find the FURTHEST later waypoint reachable by a straight line that is clear
# IN THE COSTMAP; jump to it; repeat. The result has the fewest corners that
# the actual obstacle field permits, every shortcut is checked rather than
# assumed, and if the arena really does need three legs it returns three.


class Grid(object):
    """A nav_msgs/OccupancyGrid, addressed in metres.

    The costmap topic is published RESCALED to 0-100, not raw 0-255:
        100 = lethal, 99 = inscribed, 0 = free, -1 = unknown.
    Thresholding at 253 as if it were the raw cost is a mistake that has been
    made on this rover before and made a working keepout look absent.
    """

    LETHAL = 100
    INSCRIBED = 99

    def __init__(self, width, height, resolution, origin_x, origin_y, data):
        self.w = int(width)
        self.h = int(height)
        self.res = float(resolution)
        self.ox = float(origin_x)
        self.oy = float(origin_y)
        self.data = data

    def cost(self, x, y):
        """Cost at a point in metres, or None if outside the grid."""
        i = int((x - self.ox) / self.res)
        j = int((y - self.oy) / self.res)
        if i < 0 or j < 0 or i >= self.w or j >= self.h:
            return None
        return self.data[j * self.w + i]

    def blocked(self, x, y, max_cost=INSCRIBED):
        """Is this point unusable for the ROBOT'S CENTRE?

        Testing the centre line against the INSCRIBED cost is a genuine
        body-clearance test, not an approximation: a cell is marked inscribed
        exactly when an obstacle lies within the robot's inscribed radius of
        it, so a centre outside every inscribed cell cannot be in collision.
        That is the same reasoning Nav2's own footprint check uses.

        Off the grid counts as blocked. Unknown (-1) does NOT: this costmap
        runs track_unknown_space:false, so -1 should not occur, and if it does
        the arena is known-empty and the keepout mask is the real boundary.
        """
        c = self.cost(x, y)
        if c is None:
            return True
        return c >= max_cost

    def line_clear(self, a, b, half_width_m=0.0, max_cost=None, lanes=5):
        """Is the swath a->b, half_width_m wide, clear of obstacles?

        THE BODY IS WIDER THAN THE INSCRIBED RADIUS, which is why this sweeps
        parallel lanes instead of testing the centre. This footprint is
        [[0.16,0.115],[0.16,-0.115],[-0.08,-0.115],[-0.08,0.115]], so its
        INSCRIBED radius is 0.08 - set by the short rear overhang - while the
        body is 0.115 half-width at the sides. A centre-line test against
        inscribed cost therefore under-measures the body by 35mm a side.

        That is not a theoretical margin. Tested on hardware: a centre-only
        check passed a shortcut that ran 128mm from a lethal cell, i.e. 13mm
        of real clearance, straight past an obstacle the LiDAR was reporting
        at the time.

        With the true body width swept, the right threshold is LETHAL, not
        INSCRIBED: an inscribed cell only says an obstacle lies within 80mm of
        it, whereas the question here is whether the body OVERLAPS one. Using
        INSCRIBED on top of a full-width swath double-counts the same margin
        and, in a 1000mm arena, rejects every route there is.
        """
        if max_cost is None:
            max_cost = self.LETHAL if half_width_m > 0 else self.INSCRIBED
        dx, dy = b[0] - a[0], b[1] - a[1]
        d = math.hypot(dx, dy)
        if d <= 1e-9:
            return not self.blocked(a[0], a[1], max_cost)
        ux, uy = dx / d, dy / d
        px, py = -uy, ux                      # unit perpendicular
        if half_width_m <= 0.0:
            offs = [0.0]
        else:
            offs = [(-1.0 + 2.0 * i / (lanes - 1.0)) * half_width_m
                    for i in range(lanes)]
        n = max(2, int(d / (self.res * 0.5)) + 1)
        for off in offs:
            ax, ay = a[0] + px * off, a[1] + py * off
            for k in range(n + 1):
                t = k / float(n)
                if self.blocked(ax + dx * t, ay + dy * t, max_cost):
                    return False
        return True


def shortcut_path(points, grid, half_width_m=0.15, max_cost=None):
    """Greedy line-of-sight shortcutting. Fewest corners the arena allows.

    Always keeps the first and last point. If the grid is None, or the very
    first segment cannot be verified, the input is returned unchanged - this
    must never invent a shortcut it could not check.
    """
    pts = [(float(x), float(y)) for x, y in points]
    if grid is None or len(pts) < 3:
        return pts
    out = [pts[0]]
    i = 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not grid.line_clear(pts[i], pts[j],
                                               half_width_m, max_cost):
            j -= 1
        out.append(pts[j])
        i = j
    return out


def widen_turn(pose, corner, min_turn_deg, clear_fn,
               obstacle_bearing_deg=None, max_extra_deg=66.0, step_deg=3.0):
    """Push a detour corner round until the first turn is a REAL detour.

    OPERATOR REQUIREMENT, 2026-08-26: "that first turn has to turn more than
    30 degrees". The planner does not know that. Left to itself the
    string-puller returns the tautest legal line, which past an obstacle at
    600mm was a 9.1 degree lean holding about 200mm of clearance for 700mm of
    travel. Legal, and far too close for comfort on a rover whose heading is
    only good to a couple of degrees.

    It is also what the hardware wants. Turn rate against duty is 6.3x
    non-linear here and the smallest burst that reliably breaks stiction
    delivers about 3 degrees, so a 9 degree turn is three bursts of mostly
    coast. A 35 degree turn is a thing this chassis can actually do.

    The corner is swung further around the SAME side the planner chose - it
    picked that side to get past the obstacle - keeping the leg length, and
    every candidate is checked with clear_fn before it is offered. Returns
    (corner, bearing, extra_deg) or (None, None, None) if nothing in the fan
    is clear, which the caller must treat as a refusal to drive rather than as
    permission to fall back to the narrow one.
    """
    base = bearing_deg(pose, corner)
    turn = ang_diff_deg(base, pose[2])
    if abs(turn) >= min_turn_deg:
        return corner, base, 0.0

    if abs(turn) > 1.0:
        side = 1.0 if turn > 0 else -1.0
    elif obstacle_bearing_deg is not None:
        # dead ahead: go the way the obstacle is not
        side = -1.0 if ang_diff_deg(obstacle_bearing_deg, pose[2]) > 0 else 1.0
    else:
        side = 1.0
    dist = math.hypot(corner[0] - pose[0], corner[1] - pose[1])

    extra = 0.0
    while extra <= max_extra_deg:
        b = pose[2] + side * (min_turn_deg + extra)
        c = (pose[0] + dist * math.cos(math.radians(b)),
             pose[1] + dist * math.sin(math.radians(b)))
        if clear_fn(c):
            return c, b, extra
        extra += step_deg
    return None, None, None


def fix_from_landmark(landmark_xy, heading_deg, bearing_deg_rel, range_mm):
    """Where the rover must BE, given a landmark it can see. Arena mm.

    Everything else in this mission is dead reckoning, and the aiming turn is
    where that bites: it points at the target's coordinate computed from a pose
    that drifted during the long detour leg. A pose 100mm off to one side at
    660mm range is a 9 degree bearing error - indistinguishable from a turn
    that overshoots, and impossible to fix by trimming the turn.

    The obstacle is fixed and the LiDAR can see it. With the heading good to
    about a degree, one range-bearing observation pins the position outright:
    the rover is the landmark, minus the measured offset. Round-trips to
    0.00mm on synthetic data.
    """
    a = math.radians(heading_deg + bearing_deg_rel)
    return (landmark_xy[0] - range_mm * math.cos(a),
            landmark_xy[1] - range_mm * math.sin(a))


def cluster_near(ranges, angle_min, angle_increment, range_max,
                 expect_bearing_deg, expect_range_mm,
                 bearing_tol_deg=45.0, range_tol_mm=350.0,
                 self_filter_m=0.17):
    """The cluster nearest a PREDICTED bearing/range: (bearing, range, n).

    obstacle_bearing_mm() returns whatever is closest, which is only the
    landmark for as long as the landmark happens to be the closest thing. Once
    the rover moves - or the obstacle is removed from the arena - it silently
    starts reporting a different object, and the pose solver then computes
    where the rover would have to be for THAT object to be the landmark. A
    calibration run measured 8977mm of travel inside a 1.2m arena that way.

    So: predict where the landmark should appear, and accept only a cluster
    near the prediction. Returns None when nothing matches, which is the
    honest answer - every caller treats it as "no fix" and says so.
    """
    a = _clean(ranges, range_max, self_filter_m)
    lo = expect_range_mm - range_tol_mm
    hi = expect_range_mm + range_tol_mm
    pts = []
    for i, rng in enumerate(a):
        if rng is None:
            continue
        mm = rng * 1000.0
        if mm < max(60.0, lo) or mm > hi:
            continue
        ang = math.degrees(angle_min + i * angle_increment)
        if _self_masked(ang, mm):
            continue
        if abs(ang_diff_deg(ang, expect_bearing_deg)) > bearing_tol_deg:
            continue
        pts.append((ang, mm))
    if len(pts) < 3:
        return None
    # seed on the return closest to the PREDICTED bearing, not the nearest
    # range - the point is to follow the same object, not to find a new one.
    pts.sort(key=lambda p: abs(ang_diff_deg(p[0], expect_bearing_deg)))
    seed = pts[0]
    grp = [p for p in pts if abs(ang_diff_deg(p[0], seed[0])) <= 25.0]
    n = len(grp)
    bs = sorted(p[0] for p in grp)
    rs = sorted(p[1] for p in grp)
    bearing = bs[n // 2]
    face = rs[n // 2]
    # same near-face correction as obstacle_bearing_mm: ranges are to the
    # visible surface, the centre is one radius further along the sight line.
    half_w = math.radians(max(0.0, (bs[-1] - bs[0]) * 0.5))
    radius = min(RADIUS_MAX_MM, face * math.sin(half_w))
    return bearing, face + radius, n
