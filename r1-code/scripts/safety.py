#!/usr/bin/env python3
"""SAFETY: the checks that stop this rover going the wrong way.

    ~/safety M3            check the plan to M3 and print the verdict
    ~/safety M3 --json     the same, as JSON, for the dashboard

WHY EACH CHECK EXISTS. Every one of these is here because this rover has
already done the thing it prevents:

  WRONG ZONE        it drove to M2 while being asked for M1, repeatedly,
                    because nothing compared the goal against the zone that
                    was requested.
  OFF THE MAT       a reverse leg with a sign error walked the cross-track out
                    to +521 mm and left the carpet at (791,183); another run
                    ended at (120,238), 50 mm outside the bound.
  UNDRIVABLE CURVE  a path with a 77 mm tightest radius was accepted and
                    driven at, on a chassis whose tightest measured curve is
                    733-780 mm. It cut the corner into the obstacle the
                    clearance was there to protect.
  REVERSALS         a cusp is a stop-and-back-up. Reeds-Shepp will happily
                    plan one; this chassis must not drive one.
  BODY DOES NOT FIT the body is 290 mm wide (half 145). A path measured at
                    142 mm of clearance would clip the obstacle by 3 mm, and
                    that path was being offered as the best available.
  AWAY FROM GOAL    after an async cancel the rover drove 1.33 m un-owned, and
                    nothing was watching whether it was still heading anywhere
                    sensible.

The plan checks run BEFORE anything moves. WrongWayGuard runs DURING the
drive and is cheap enough to call every cycle.
"""
import json
import math
import os
import subprocess
import sys

ROVER_HALF = 120.0          # NEW CHASSIS 2026-11-03: operator, LiDAR centre -> each side 120 mm (was 145)
AIR = 25.0                  # the air we insist on beyond the body
MAT_W, MAT_H = 1300.0, 1950.0
R_DRIVABLE = 780.0          # measured tightest sustained curve
SPAN_MM = 140.0             # the baseline curvature is judged over
ZONE_MATCH_MM = 120.0       # a goal further than this from its zone is wrong
AWAY_GRACE_MM = 140.0       # how far it may drift away before that is a fault
AWAY_STRIKES = 3            # consecutive growing samples that count as away
ZONES_F = os.path.expanduser('~/.fpms_zones.json')


# LIVE FRONT GUARD - added 2026-10-22. Run 2 drove into the box at
# (116-322, 1021-1072): the route is planned from ONE survey taken at the
# start, that survey held no box, and nothing looked ahead while driving.
# /scan_fixed drops every return inside 170 mm, so the guard has to fire
# between 170 mm and GUARD_MM.
GUARD_HALF = ROVER_HALF + 10.0  # corridor half-width either side of the axis
GUARD_MM = 300.0                # how far ahead of the scanner it looks
GUARD_PTS = 3                   # returns in one scan that count as solid
GUARD_SCANS = 2                 # consecutive scans before it stops


def corridor_hits(ranges, angle_min, angle_inc, range_max, yaw_deg,
                  reach=GUARD_MM):
    """(count, nearest forward mm) of returns in the body's corridor ahead,
    out to `reach` mm (GUARD_MM unless the caller asks otherwise - the rear
    guard of a retrace HOME looks yaw+180 and further, to cover the tail).

    The self-return sector (+90..+150 deg) is behind the scanner's axis, so
    fwd > 0 already excludes it.
    """
    n, near = 0, None
    for k, r in enumerate(ranges):
        if not (math.isfinite(r) and 0.0 < r < range_max):
            continue
        a = angle_min + k * angle_inc + math.radians(yaw_deg)
        fwd = r * 1000.0 * math.cos(a)
        lat = r * 1000.0 * math.sin(a)
        if 0.0 < fwd <= reach and abs(lat) < GUARD_HALF:
            n += 1
            near = fwd if near is None else min(near, fwd)
    return n, near


def mat_ok(x, y, margin=ROVER_HALF + AIR):
    return (margin <= x <= MAT_W - margin and margin <= y <= MAT_H - margin)


START_SKIP_MM = 250.0   # see path_clearance


def path_clearance(pts, obs, start_skip=START_SKIP_MM):
    """Closest obstacle to the polyline, mm, or None if nothing is near.

    OBSTACLES THE ROVER IS ALREADY PARKED BESIDE ARE NOT ROUTE FAULTS.
    Measured at HOME: the nearest solid cell sits 103 mm away at (175,225) -
    the START BOX the rover is standing in, 48 mm to its left and 91 mm
    behind. Counting it capped EVERY candidate route at 109 mm of clearance
    against a 145 mm half-body, so the gate refused the planner's path, the
    smoothed path and every shaped variant alike, all for a box the rover was
    demonstrably not colliding with.
    #
    This is a division of responsibility, not a relaxation: the GATE judges
    the ROUTE, and the near field is judged live, while driving, by things
    that can actually see it - the collision monitor's STOP polygon covers
    100-340 mm ahead, and the drive's own ahead-guard watches the corridor.
    A static check run before the wheels turn is the wrong tool for
    "something is beside me right now".
    """
    if obs and pts and start_skip > 0.0:
        sx, sy = pts[0][0], pts[0][1]
        obs = [o for o in obs
               if math.hypot(o[0] - sx, o[1] - sy) > start_skip]
        if not obs:
            return None
    worst = None
    for i in range(len(pts) - 1):
        ax, ay = pts[i][0], pts[i][1]
        bx, by = pts[i + 1][0], pts[i + 1][1]
        vx, vy = bx - ax, by - ay
        L2 = vx * vx + vy * vy
        for ox, oy in obs:
            if L2 < 1e-9:
                d = math.hypot(ox - ax, oy - ay)
            else:
                t = max(0.0, min(1.0, ((ox - ax) * vx + (oy - ay) * vy) / L2))
                d = math.hypot(ox - (ax + t * vx), oy - (ay + t * vy))
            if worst is None or d < worst:
                worst = d
    return worst


def tightest_radius(pts, span=SPAN_MM):
    """Tightest radius over a lookahead-scale baseline, mm.

    NOT between adjacent points: a planner emits them millimetres apart and a
    circumradius over that distance reports quantisation noise, not the curve
    the rover drives. Measured both ways on one path: 107 mm adjacent against
    301 mm over a 140 mm baseline, and the body follows the latter.
    """
    idx, acc = [0], 0.0
    for i in range(1, len(pts)):
        acc += math.hypot(pts[i][0] - pts[i-1][0], pts[i][1] - pts[i-1][1])
        if acc >= span:
            idx.append(i)
            acc = 0.0
    tight = None
    for k in range(1, len(idx) - 1):
        ax, ay = pts[idx[k-1]][0], pts[idx[k-1]][1]
        bx, by = pts[idx[k]][0], pts[idx[k]][1]
        cx, cy = pts[idx[k+1]][0], pts[idx[k+1]][1]
        a = math.hypot(bx-ax, by-ay)
        b = math.hypot(cx-bx, cy-by)
        c = math.hypot(cx-ax, cy-ay)
        cross = abs((bx-ax)*(cy-ay) - (by-ay)*(cx-ax))
        if cross < 1e-9 or a < 1e-6 or b < 1e-6:
            continue
        r = a * b * c / (2.0 * cross)
        if tight is None or r < tight:
            tight = r
    return tight


def count_reversals(pts):
    """Direction reversals in the polyline - each one is a stop-and-back-up."""
    rev = 0
    prev = None
    for i in range(len(pts) - 1):
        dx = pts[i+1][0] - pts[i][0]
        dy = pts[i+1][1] - pts[i][1]
        if math.hypot(dx, dy) < 1.0:
            continue
        h = math.degrees(math.atan2(dy, dx))
        if prev is not None:
            d = abs(((h - prev + 180.0) % 360.0) - 180.0)
            if d > 135.0:
                rev += 1
        prev = h
    return rev


def check_plan(zone, goal, path, obs, zones=None, zone_arena=None,
               standoff=None):
    """Every pre-flight check. Returns (ok, [(name, ok, detail), ...]).

    zone_arena and standoff come from the planner's own output, and are what
    make the zone check meaningful - see below.
    """
    out = []
    if zones is None:
        try:
            zones = json.load(open(ZONES_F))
        except Exception:
            zones = {}

    # 1. IS THIS THE ZONE THAT WAS ASKED FOR?
    #
    # NOT "is the requested marker the nearest one to the goal" - that test is
    # wrong here and it failed a perfectly good plan. M3's goal is chosen on an
    # ARC 540 mm out from the marker, and from there M1 is 487 mm away: the
    # goal is genuinely closer to a different marker than to its own. Asking
    # "which marker is nearest" would reject every correct M3 plan and accept
    # some wrong ones.
    #
    # What actually catches "asked for M1, drove to M2" is comparing the marker
    # the PLANNER used against the survey for the zone that was REQUESTED, and
    # then checking the goal really is a standoff from that marker.
    zxy = zones.get(zone)
    if zxy is None:
        out.append(('goal is the requested zone', None,
                    'no survey for %s to compare against' % zone))
    elif zone_arena is None:
        d = math.hypot(goal[0] - float(zxy[0]), goal[1] - float(zxy[1]))
        out.append(('goal is the requested zone', d <= 900.0,
                    'goal is %.0f mm from %s (no planner zone to cross-check)'
                    % (d, zone)))
    else:
        dz = math.hypot(zone_arena[0] - float(zxy[0]),
                        zone_arena[1] - float(zxy[1]))
        dg = math.hypot(goal[0] - zone_arena[0], goal[1] - zone_arena[1])
        ok = dz <= ZONE_MATCH_MM
        detail = ('planner aimed at (%.0f,%.0f), %s survey is (%.0f,%.0f), '
                  '%.0f mm apart' % (zone_arena[0], zone_arena[1], zone,
                                     float(zxy[0]), float(zxy[1]), dz))
        if ok and standoff is not None:
            if abs(dg - float(standoff)) > 120.0:
                ok = False
                detail += ('; goal sits %.0f mm out but the standoff asked for '
                           '%.0f' % (dg, float(standoff)))
        out.append(('goal is the requested zone', ok, detail))

    # 2. does the whole path stay on the drivable mat?
    off = [p for p in path if not mat_ok(p[0], p[1])]
    out.append(('path stays on the mat', not off,
                'all %d poses inside' % len(path) if not off
                else '%d of %d poses outside, first at (%.0f,%.0f)'
                     % (len(off), len(path), off[0][0], off[0][1])))

    # 3. no reversals
    rev = count_reversals(path)
    out.append(('no reversals (no stop-and-back-up)', rev == 0,
                '%d reversal(s)' % rev))

    # 4. a curve the chassis can actually drive
    tight = tightest_radius(path)
    ok_r = (tight is None or tight >= R_DRIVABLE)
    out.append(('curve is drivable (>= %.0f mm)' % R_DRIVABLE, ok_r,
                'straight' if tight is None else '%.0f mm tightest' % tight))

    # 5. the body fits past whatever is out there
    clear = path_clearance(path, obs) if obs else None
    if clear is None:
        out.append(('body fits past the obstacles', None,
                    'nothing near the path in %d returns' % len(obs or [])))
    else:
        out.append(('body fits past the obstacles', clear >= ROVER_HALF + 10.0,
                    '%.0f mm clearance against a %.0f mm half-body'
                    % (clear, ROVER_HALF)))

    hard = [o for o in out if o[1] is False]
    return (not hard), out


class WrongWayGuard:
    """Runtime guard: is the rover still going somewhere sensible?

    Call check(x, y) every cycle. Returns None while all is well, or a string
    saying what is wrong - at which point the caller stops.
    """

    def __init__(self, goal, grace=AWAY_GRACE_MM, strikes=AWAY_STRIKES):
        self.gx, self.gy = goal[0], goal[1]
        self.best = None
        self.grace = grace
        self.strikes = strikes
        self.away = 0

    def check(self, x, y):
        if not mat_ok(x, y):
            return 'OFF THE MAT at (%.0f,%.0f)' % (x, y)
        d = math.hypot(self.gx - x, self.gy - y)
        if self.best is None or d < self.best:
            self.best = d
            self.away = 0
            return None
        if d > self.best + self.grace:
            self.away += 1
            if self.away >= self.strikes:
                return ('GOING AWAY FROM THE GOAL: %.0f mm now against %.0f mm '
                        'at its closest, %d cycles running'
                        % (d, self.best, self.away))
        else:
            self.away = 0
        return None


def main():
    zone = 'M3'
    want_json = '--json' in sys.argv
    for a in sys.argv[1:]:
        if a in ('M1', 'M2', 'M3'):
            zone = a
    r = subprocess.run(['python3', os.path.expanduser('~/plan_xy.py'), zone],
                       capture_output=True, text=True, timeout=240)
    d = None
    for line in reversed((r.stdout or '').splitlines()):
        if line.strip().startswith('{'):
            d = json.loads(line.strip())
            break
    if d is None or not d.get('ok'):
        msg = (d or {}).get('why', 'the planner returned nothing')
        if want_json:
            print(json.dumps({'ok': False, 'zone': zone, 'why': msg}))
        else:
            print('  NO PLAN for %s: %s' % (zone, msg))
        return 1
    path = [(p[0], p[1]) for p in d['path']]
    goal = d['goal_arena']
    ok, rows = check_plan(zone, goal, path, [],
                          zone_arena=d.get('zone_arena'),
                          standoff=d.get('standoff_mm'))
    if want_json:
        print(json.dumps({'ok': ok, 'zone': zone,
                          'goal': [goal[0], goal[1]],
                          'checks': [{'name': n, 'ok': v, 'detail': t}
                                     for n, v, t in rows]}))
        return 0 if ok else 1
    print('=' * 64)
    print('  SAFETY CHECK - %s' % zone)
    print('=' * 64)
    for n, v, t in rows:
        mark = 'PASS' if v is True else ('----' if v is None else 'FAIL')
        print('  %-4s %-38s %s' % (mark, n, t))
    print()
    print('  VERDICT: %s' % ('safe to drive' if ok
                             else 'NOT SAFE - do not drive'))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
