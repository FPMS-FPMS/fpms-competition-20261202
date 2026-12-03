"""Body, arena and frame geometry. THE single source of truth.

Every dimension of the rover and the arena is defined exactly once, here.
Nothing anywhere else in the stack may write a body dimension as a literal.

WHY THIS FILE EXISTS AS A FILE
------------------------------
In the previous build the body half-width was written as a literal in four
places under three different names (BODY_HALF_MM, LIDAR_TO_SIDE_MM,
CORRIDOR_HALF_MM, FLOOR_HALF_MM). When the operator re-measured the rover on
2026-09-04 two of them were updated and two were not, so the code believed the
rover was 115mm wide on one line and 130mm wide on the next. Nav2 meanwhile
still modelled it as a 115mm circle centred on the scanner, when the true
circumscribed radius is 239mm - it was under-modelling the rover by 124mm and
could plan gaps the body cannot fit through.

A measurement gets one home. Everything else is derived from it.
"""
import math

# ---------------------------------------------------------------------------
# THE ROVER
# ---------------------------------------------------------------------------
# OPERATOR-MEASURED 2026-09-04, scanner centre to each body tip, millimetres.
# The scanner is NOT at the centre of the body. It is 40mm forward of it.
LIDAR_TO_FRONT_MM = 200.0
LIDAR_TO_BACK_MM = 120.0
LIDAR_TO_LEFT_MM = 130.0
LIDAR_TO_RIGHT_MM = 130.0

BODY_LENGTH_MM = LIDAR_TO_FRONT_MM + LIDAR_TO_BACK_MM        # 320
BODY_WIDTH_MM = LIDAR_TO_LEFT_MM + LIDAR_TO_RIGHT_MM         # 260
BODY_HALF_MM = BODY_WIDTH_MM / 2.0                           # 130

# The circle that contains the whole body when it rotates about the scanner.
# This is the number Nav2 needs if it insists on a circle; the footprint
# polygon below is exact and is what we actually give it.
CIRCUMSCRIBED_MM = math.hypot(LIDAR_TO_FRONT_MM, LIDAR_TO_LEFT_MM)   # 239

# The chassis does not pivot about a point. Skid steer on four wheels ARCS:
# measured, a turn translates the body about this radius. Every turn is
# therefore also a translation, which is why the controller must be discrete
# (turn, stop, drive, stop) and never a continuous re-steer.
PIVOT_RADIUS_MM = 143.0


def footprint_m():
    """The body as a polygon in base_footprint (= the scanner), metres.

    x forward, y left, counter-clockwise. Hand this to nav2_costmap_2d as
    `footprint`, NOT `robot_radius` - a circle centred on the scanner either
    under-models the nose or sterilises 239mm of empty floor behind the rover.
    """
    f, b = LIDAR_TO_FRONT_MM / 1000.0, -LIDAR_TO_BACK_MM / 1000.0
    l, r = LIDAR_TO_LEFT_MM / 1000.0, -LIDAR_TO_RIGHT_MM / 1000.0
    return [(f, l), (f, r), (b, r), (b, l)]


def body_extent_mm(bearing_deg):
    """How far the body reaches from the scanner along `bearing_deg`, mm.

    Exact for a rectangle: the distance from the centre of the rectangle to
    its edge along a ray. A LiDAR return at range R on this bearing is
    therefore R - body_extent_mm(bearing) away from the BODY.
    """
    a = math.radians(bearing_deg)
    c, s = math.cos(a), math.sin(a)
    ts = []
    if abs(c) > 1e-9:
        ts.append((LIDAR_TO_FRONT_MM if c > 0 else LIDAR_TO_BACK_MM) / abs(c))
    if abs(s) > 1e-9:
        ts.append((LIDAR_TO_LEFT_MM if s > 0 else LIDAR_TO_RIGHT_MM) / abs(s))
    return min(ts) if ts else BODY_HALF_MM


def body_clearance_mm(bearing_deg, range_mm):
    """Gap between the BODY and a return at (bearing, range). May be < 0."""
    return range_mm - body_extent_mm(bearing_deg)


# ---------------------------------------------------------------------------
# THE ARENA
# ---------------------------------------------------------------------------
# Millimetres. Heading 90 deg is +Y, counter-clockwise positive.
# 2026-11-27: arena was a 1000x1200 box from origin (0,0) that left the M2/M1 zones
# off the floor; matched to the real 1300x1950 booth carpet (same fix the m2-flawless
# stack already had). inside_arena/clamp_to_arena now offset by X0/Y0.
ARENA_X0_MM = -255.5
ARENA_Y0_MM = -188.5
ARENA_W_MM = 1300.0
ARENA_H_MM = 1950.0

# WHERE THE ROVER MAY DRIVE (above) and WHERE AN OBJECT MAY PLAUSIBLY BE are
# deliberately different bounds. The zones sit at y = 1357.5, OUTSIDE the
# driveable arena: widening ARENA_H to include them would let the clamp drive
# the rover into them, and rejecting a detection outside ARENA_H throws away
# the real target. Two bounds, two jobs.
OBJ_X_MIN_MM, OBJ_X_MAX_MM = -100.0, 1100.0
OBJ_Y_MIN_MM, OBJ_Y_MAX_MM = -100.0, 1880.0   # 2026-11-20 booth: M1 at y 1726, back wall y >= 1940 (was 1700)

HOME_XY = (842.5, 157.5)
HOME_HEADING_DEG = 90.0        # straight up the arena. A rover that finishes
                               # home but crooked is not ready for the next
                               # run, and re-anchoring on a crooked pose bakes
                               # that error into the whole arena frame.

# FIXED BY THE OPERATOR 2026-09-03, and verified: from 205mm away the scanner
# resolved M2 to within 9mm off 26 returns. An apparent ~255mm offset measured
# from 940mm is a RANGE ARTIFACT - a few returns clipping the vase top - not a
# real offset. DO NOT "re-measure" these into something else. Every failure of
# the 2026-09-02 session traced to a zone constant that had drifted.
#
#   "M2 is exactly 1000mm in front of the TIP of the rover."
#   tip = LIDAR_TO_FRONT_MM ahead of the scanner, so 1200mm of LiDAR range.
ZONES = {
    # 2026-11-20 WRO TEST BOOTH (operator: "update all zones to the new coordinates"): MEASURED from HOME by the LiDAR
    # (20 scans, pose (842.9,149.3) hdg 90.7; ~/Booth-20261120/MEASUREMENTS.md on the laptop). M2 = tree trunk centre
    # (near face 1150 mm dead ahead + 22), M1 = white pot centre (near face 1610 mm at +18.5 deg + 60).
    "M2": (911.0, 1292.0),     # 20:42 frame (same as ~/m2-flawless); was (798,1310)
    "M1": (432.0, 1815.0),     # 20:4x booth, measured in the 20:42 frame (LiDAR+camera, 1660 mm at +14 deg); was (294,1726)
}

# The zone markers are vases, 263mm across - the number that forced the
# hazard-exclusion radius to 320mm when 250 let one through.
#
# THE COORDINATES ABOVE ARE CENTRES, AND A CENTRE IS NOT WHAT THE SCANNER
# SEES. It ranges the near surface, so the radius has to be added back before
# a sighting can be compared against a zone. Adding half the MEASURED cluster
# width is the obvious way to do that and it is wrong: what the scanner sees
# is a visible ARC of a cylinder, much narrower than the object and narrower
# still with distance. The correction was therefore always too small and
# always in the same direction - every landmark fix on 2026-09-04 moved the
# pose by 83, 86, 94, 99, 100 or 101mm, mean 94, always the same way.
# A real correction varies in sign and size.
ZONE_RADIUS_MM = 131.0

# The rover CENTRE may not go closer than this to an arena edge, so that no
# part of the BODY leaves the floor. It is the body half-width plus the arc a
# turn sweeps, which is why it is larger than BODY_HALF_MM alone.
EDGE_KEEP_MM = BODY_HALF_MM + 20.0        # 150


def inside_arena(xy, margin_mm=None):
    """Is this rover CENTRE position legal?"""
    m = EDGE_KEEP_MM if margin_mm is None else margin_mm
    x, y = xy
    return (ARENA_X0_MM + m <= x <= ARENA_X0_MM + ARENA_W_MM - m) and (ARENA_Y0_MM + m <= y <= ARENA_Y0_MM + ARENA_H_MM - m)


def plausible_object(xy):
    """Could a detected object really be here? Wider than the arena."""
    x, y = xy
    return (OBJ_X_MIN_MM <= x <= OBJ_X_MAX_MM
            and OBJ_Y_MIN_MM <= y <= OBJ_Y_MAX_MM)


# ---------------------------------------------------------------------------
# ANGLES. Every angle in this stack is degrees, arena frame, CCW positive.
# ---------------------------------------------------------------------------
def norm_deg(a):
    """Wrap to (-180, 180]."""
    a = math.fmod(a + 180.0, 360.0)
    if a <= 0.0:
        a += 360.0
    return a - 180.0


def diff_deg(target, current):
    """Signed turn from `current` to `target`, the short way."""
    return norm_deg(target - current)


def bearing_deg(a, b):
    """Arena bearing from point a to point b."""
    return math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))


def dist_mm(a, b):
    return math.hypot(b[0] - a[0], b[1] - a[1])


def project(xy, heading_deg, mm):
    a = math.radians(heading_deg)
    return (xy[0] + mm * math.cos(a), xy[1] + mm * math.sin(a))


def point_to_segment_mm(p, a, b):
    """Shortest distance from point p to segment a-b."""
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    den = dx * dx + dy * dy
    if den < 1e-9:
        return dist_mm(p, a)
    t = ((p[0] - ax) * dx + (p[1] - ay) * dy) / den
    t = max(0.0, min(1.0, t))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))


def clamp_to_arena(start, heading_deg, mm, margin_mm=None):
    """Longest travel <= mm along heading that keeps the centre legal."""
    m = EDGE_KEEP_MM if margin_mm is None else margin_mm
    lo, hi = 0.0, float(mm)
    if inside_arena(project(start, heading_deg, hi), m):
        return hi
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        if inside_arena(project(start, heading_deg, mid), m):
            lo = mid
        else:
            hi = mid
    return lo
