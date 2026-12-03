#!/usr/bin/env python3
"""Find the lake waypoint marker with the LiDAR, and work out where to stop.

THE GEOMETRY, from the operator: a physical marker is placed near the lake, and
the lake sits 170mm on the APPROACH side of it. So the rover drives at the
marker and stops 170mm SHORT of it, which puts the tube over the water. The
marker is what the laser can see; the lake itself is not.

WHY A CLUSTER FINDER AND NOT "the nearest return". route_mission already learned
this the hard way with the obstacle: `obstacle_bearing_mm` returns the nearest
cluster with no memory of what it locked onto, and a run once latched a landmark
at (1544,325) - outside the arena - because the thing it had been tracking was
removed. Nearest-anything is not identification. So this asks for a marker at a
PREDICTED bearing and range, and accepts only a cluster that is both near that
prediction and the right SHAPE.

WHAT A MARKER LOOKS LIKE, measured on this arena 2026-08-28:

    the marker       +81..+86 deg,   730..760mm,  6 returns
    a room wall     +104..+180 deg,  940..1300mm, 77 returns
    the obstacle     -11..-4 deg,    570..620mm,  8 returns

The separation is not subtle. A marker is a handful of returns spanning a few
degrees at nearly constant range, with a big range discontinuity at each edge
because there is empty space either side of it. A wall is many returns over a
wide arc whose range changes smoothly and never steps. Testing for the STEP at
the edges is what makes this robust: it is the difference between an object and
a piece of something bigger.

Read-only. Nothing here commands a motor or a pump.
"""
import math

# A cluster breaks when consecutive returns jump further apart than this. At a
# marker's edge the beam falls through to the background metres away, so the
# step is enormous; 150mm is comfortably below any real edge and above the
# noise on a smooth surface.
CLUSTER_STEP_MM = 150.0

# A marker is a small object. Below the minimum it is noise or a table leg
# glimpsed edge-on; above it, it is furniture or a wall and must not be driven
# at. Measured marker was ~78mm wide.
MARKER_MIN_MM = 25.0
MARKER_MAX_MM = 260.0

# It must also be ISOLATED - empty space either side. This is what separates a
# marker from a bump on a wall.
EDGE_STEP_MM = 250.0

MIN_RETURNS = 3
MAX_RETURNS = 40

# How far short of the marker to stop: the lake is 170mm on the approach side.
LAKE_STANDOFF_MM = 170.0


def _rays(ranges, angle_min, angle_inc, range_max):
    """[(bearing_deg, range_mm)] for valid returns, sorted by bearing."""
    out = []
    for i, r in enumerate(ranges):
        if r is None:
            continue
        try:
            r = float(r)
        except (TypeError, ValueError):
            continue
        if not math.isfinite(r) or r <= 0.01 or r > range_max:
            continue
        a = math.degrees(angle_min + i * angle_inc)
        a = (a + 180.0) % 360.0 - 180.0
        out.append((a, r * 1000.0))
    out.sort()
    return out


def clusters(ranges, angle_min, angle_inc, range_max):
    """Split the sweep into contiguous runs of similar range.

    Contiguity is in BEARING as well as range: a gap in the returns (a dropped
    ray) must not silently join two objects that happen to be at the same
    distance on opposite sides of it.
    """
    pts = _rays(ranges, angle_min, angle_inc, range_max)
    if not pts:
        return []
    step_deg = math.degrees(abs(angle_inc)) * 2.5 + 0.1
    out, run = [], [pts[0]]
    for a, r in pts[1:]:
        pa, pr = run[-1]
        if (a - pa) <= step_deg and abs(r - pr) <= CLUSTER_STEP_MM:
            run.append((a, r))
        else:
            out.append(run)
            run = [(a, r)]
    out.append(run)
    return out


def describe(run):
    """(bearing_deg, range_mm, width_mm, n) for one cluster, at its centre."""
    angs = [a for a, _ in run]
    rs = [r for _, r in run]
    rng = sorted(rs)[len(rs) // 2]
    span = max(angs) - min(angs)
    # Chord across the object at that range. The +1 ray of angular width is
    # because a single return still subtends one increment of real angle.
    width = 2.0 * rng * math.sin(math.radians(max(span, 0.5)) / 2.0)
    return (sum(angs) / len(angs), rng, width, len(run))


def find_marker(ranges, angle_min, angle_inc, range_max,
                expect_bearing_deg=None, expect_range_mm=None,
                gate_deg=25.0, gate_mm=400.0):
    """The lake marker, or None. (bearing_deg, range_mm, width_mm, n).

    Give it a prediction and it will only accept a cluster near that. Without
    one it accepts the single best marker-shaped object in view - which is fine
    for a first look with the operator watching, and NOT fine for a moving
    rover, which is why the mission always passes a prediction.
    """
    cl = clusters(ranges, angle_min, angle_inc, range_max)
    if not cl:
        return None
    cands = []
    for i, run in enumerate(cl):
        brg, rng, width, n = describe(run)
        if n < MIN_RETURNS or n > MAX_RETURNS:
            continue
        if not (MARKER_MIN_MM <= width <= MARKER_MAX_MM):
            continue
        # ISOLATED? The neighbouring clusters must be much further away, or
        # this is part of something bigger rather than an object in its own
        # right. A cluster at either end of the sweep has one open side, which
        # is allowed - the sweep has to end somewhere.
        before = describe(cl[i - 1])[1] if i > 0 else None
        after = describe(cl[i + 1])[1] if i + 1 < len(cl) else None
        gaps = [g - rng for g in (before, after) if g is not None]
        if not gaps or max(gaps) < EDGE_STEP_MM:
            continue
        if expect_bearing_deg is not None:
            d = abs((brg - expect_bearing_deg + 180.0) % 360.0 - 180.0)
            if d > gate_deg:
                continue
        if expect_range_mm is not None and abs(rng - expect_range_mm) > gate_mm:
            continue
        # Rank by how well it matches the prediction; nearest if none given.
        if expect_bearing_deg is None:
            score = rng
        else:
            score = abs((brg - expect_bearing_deg + 180.0) % 360.0 - 180.0)
        cands.append((score, brg, rng, width, n))
    if not cands:
        return None
    cands.sort()
    _, brg, rng, width, n = cands[0]
    return brg, rng, width, n


def approach(marker_range_mm, standoff_mm=LAKE_STANDOFF_MM):
    """How far to drive to stop `standoff_mm` short of the marker.

    Negative means the rover is ALREADY closer than the standoff and should
    back off rather than creep forward - reporting that as 'zero to go' would
    let a docking loop sit still and call itself arrived.
    """
    return marker_range_mm - standoff_mm
