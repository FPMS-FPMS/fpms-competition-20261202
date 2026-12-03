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
# ===== ROVER 1 BODY ========================================================
# PORTED 2026-10-19. PROVENANCE OF EACH NUMBER, because mixing them up is the
# exact failure this constant block exists to prevent:
#
#   FLANKS 145 each - ROVER 1, operator tape-measured 2026-10-12. Rover 1 is
#       290 mm wide, half 145. An earlier config said 120 (25 mm too narrow)
#       and that is why it clipped the M3 box: "a rover modelled narrower than
#       it is plans and drives into places it does not fit".
#       NOTE this DIFFERS from Rover 2's 130 flanks - the two chassis are 290
#       and 260 mm wide, so they are not interchangeable bodies.
#
#   FORE/AFT 200/120 - operator-measured, but on ROVER 2 (2026-09-04), scanner
#       centre to nose and tail. Rover 1's nose/tail pair is NOT separately in
#       the record anywhere: not in its repo, not in its memories, not in a
#       chassis CAD branch (there is none on this repo). Carried over because
#       they are the only measured fore/aft numbers that exist and the chassis
#       are the same family, and because the scanner sitting 40 mm BEHIND body
#       centre is a structural fact of this mount, not a per-rover tuning.
#       [[VERIFY]] If Rover 1's nose or tail differs, change it HERE and
#       nowhere else - every guard derives from these four.
#
# Why this is a safety constant and not a cosmetic one, in Rover 2's words:
# "every range the scanner reports is measured from the SCANNER. Believing
# 70mm of nose when the truth is 200 means the code thinks it has 130mm more
# room than it has, and drives 130mm closer to everything than it intends."
LIDAR_TO_FRONT_MM = 200.0      # [[VERIFY]] from Rover 2's measured chassis
LIDAR_TO_BACK_MM = 120.0       # [[VERIFY]] from Rover 2's measured chassis
LIDAR_TO_LEFT_MM = 145.0       # ROVER 1 MEASURED 2026-10-12 (290 mm wide)
LIDAR_TO_RIGHT_MM = 145.0      # ROVER 1 MEASURED 2026-10-12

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

# WHICH SIDE THE ROVER ARCS ABOUT. Unset until measured.
#
# A turn on this chassis is not a pivot: the body swings about a centre
# roughly PIVOT_RADIUS_MM off to one side, so a 43 degree turn slides the
# body about 104mm. apply_turn() has only ever changed the HEADING, so the
# position never learned about it - and every obstacle mapped after a turn
# came out about 100mm wrong.
#
# It went unnoticed while the map was built once, from the box, before any
# turn had happened. The live planner re-surveys immediately AFTER turning,
# which is precisely when the error is largest, so it saw the obstacle jump
# into its path and re-planned against its own arc. Measured over run 226:
# turns of 42.8 and 27.8 degrees moved the mapped obstacle 133mm and 48mm,
# against arcs of 104mm and 69mm, while the one survey with no turn before
# it moved 21mm - the noise floor.
#
# ARC_ICR_DEG is the bearing of the instantaneous centre of rotation,
# relative to the rover's heading: +90 means the centre is off to the LEFT,
# -90 to the RIGHT. Which it is, and whether the radius is really 143mm, is
# what scripts/measure_arc.py determines.
#
# None means "do not model it" - the behaviour every run so far has had.
# Leave it None until it has been measured; a wrong sign here is worse than
# no model at all, because it would move the pose the wrong way with
# confidence.
ARC_ICR_DEG = None


def arc_displacement(heading_deg, turn_deg, radius_mm=None, icr_deg=None):
    """How far the BODY actually moves during a turn, as (dx, dy) in mm.

    Rotating by `turn` about a centre that sits `radius` away on bearing
    `heading + icr` carries the body along a chord of 2*radius*sin(turn/2).
    Returns (0, 0) when the arc is not modelled, so callers need no
    special case.
    """
    icr = ARC_ICR_DEG if icr_deg is None else icr_deg
    if icr is None:
        return (0.0, 0.0)
    r = PIVOT_RADIUS_MM if radius_mm is None else radius_mm
    a0 = math.radians(heading_deg + icr)
    a1 = math.radians(heading_deg + icr + turn_deg)
    # centre = pos + r*u(a0); after rotating, pos' = centre - r*u(a1)
    return (r * (math.cos(a0) - math.cos(a1)),
            r * (math.sin(a0) - math.sin(a1)))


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
# Rover 1's carpet, from scripts/safety.py: MAT_W, MAT_H = 1300.0, 1950.0
ARENA_W_MM = 1300.0
ARENA_H_MM = 1950.0

# WHERE THE ROVER MAY DRIVE (above) and WHERE AN OBJECT MAY PLAUSIBLY BE are
# deliberately different bounds. The zones sit at y = 1357.5, OUTSIDE the
# driveable arena: widening ARENA_H to include them would let the clamp drive
# the rover into them, and rejecting a detection outside ARENA_H throws away
# the real target. Two bounds, two jobs.
# Same "two bounds, two jobs" split as Rover 2, scaled to Rover 1's carpet.
# It matters here for the same reason: Rover 1's M1 (y=1971) and M3 (y=2009)
# both sit OUTSIDE the 1950 mm drivable height, so an object bound that stopped
# at the mat edge would discard the real targets.
OBJ_X_MIN_MM, OBJ_X_MAX_MM = -100.0, 1400.0
OBJ_Y_MIN_MM, OBJ_Y_MAX_MM = -100.0, 2150.0

# Rover 1 is the BOTTOM-LEFT rover; swapping this with Rover 2's home once put
# the arena frame 875 mm out and faked a heading error.
HOME_XY = (223.0, 316.0)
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
# ROVER 1's zones are SURVEYED, not derived from HOME. scripts/survey_zones.py
# measured them on 2026-10-12 using EXACTLY the panel's definition of an object
# position (centroid of the cluster's visible points, LINK_MM 150, MIN_PTS 3),
# so the zone markers and the live circles coincide. Source of truth is
# ~/.fpms_zones.json - these are a mirror of it, and RE-SURVEY if obstacles()
# is ever retuned.
ZONES = {
    "M1": (665.0, 1971.0),
    "M2": (1124.0, 1579.0),
    "M3": (119.0, 2009.0),
}

# AND ROVER 1 CARRIES A RADIUS PER ZONE, which Rover 2 does not. Rover 2 used a
# single ZONE_RADIUS_MM = 131 for two identical vases, and its own comment
# records that adding half a MEASURED cluster width biased every landmark fix
# by 83-101 mm, mean 94, ALWAYS THE SAME WAY, because the scanner sees a narrow
# visible arc of a cylinder rather than the whole object. Rover 1 sidesteps that
# entirely: its radii come from the same centroid definition the detector uses,
# so sighting and zone are already in the same units. Keep per-zone radii.
ZONE_RADIUS_BY_NAME = {
    "M1": 73.0,
    "M2": 114.0,
    "M3": 85.0,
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
# Fallback for any caller that has not been moved to ZONE_RADIUS_BY_NAME yet.
# The mean of Rover 1's three surveyed radii, so it is never wildly wrong.
ZONE_RADIUS_MM = 90.7

# The rover CENTRE may not go closer than this to an arena edge, so that no
# part of the BODY leaves the floor. It is the body half-width plus the arc a
# turn sweeps, which is why it is larger than BODY_HALF_MM alone.
EDGE_KEEP_MM = BODY_HALF_MM + 20.0        # 150


def inside_arena(xy, margin_mm=None):
    """Is this rover CENTRE position legal?"""
    m = EDGE_KEEP_MM if margin_mm is None else margin_mm
    x, y = xy
    return (m <= x <= ARENA_W_MM - m) and (m <= y <= ARENA_H_MM - m)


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
