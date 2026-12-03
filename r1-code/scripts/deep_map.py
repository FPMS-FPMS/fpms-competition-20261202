#!/usr/bin/env python3
"""DEEP LIDAR MAPPING. Accumulate, characterise, and write it down. Read-only.

    python3 deep_map.py 600 M3          map for 600 s, focused on M3
    python3 deep_map.py 600 M3 --tag A  label this vantage point "A"

There is no publisher in this file, so it cannot move the rover.

WHY A LONG SESSION SEES MORE THAN A SHORT ONE. A single scan puts only one or
two beams on a 170 mm box at 1.8 m - measured, and it is why a cluster test
reported "nothing there" on a marker in plain sight. Stacking scans does not
just average noise away, it MULTIPLIES the returns on a small distant target,
because the scanner's beams land in slightly different places each revolution.
Thirty scans found M3 on 17 returns where one scan found 2.

WHAT IT RECORDS, all in arena millimetres:
  - every return, binned to a 25 mm occupancy grid with a hit count, so a
    persistent object separates from a one-off reflection by COUNT
  - the marker's own returns, matched by RANGE CONSISTENCY against its surveyed
    distance, re-measured every REPORT_S so drift over time is visible rather
    than averaged out of existence
  - the free/unknown distinction: a cell the beams passed THROUGH is known
    empty, a cell no beam reached is unknown. Conflating them is what made a
    sensor shadow look like a wall across the mat earlier in this project.
  - the pose it was all measured from, so sessions from different vantage
    points can be combined instead of overwriting each other.

Output: a JSON file per session under ~/lidar-maps/, plus a printed summary.
"""
import json
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan

Q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
               history=HistoryPolicy.KEEP_LAST)
LASER_YAW = 6.0848
SELF_LO, SELF_HI = 90.0, 150.0      # the rover's own structure, by ANGLE
RAW_FLOOR_MM = 35.0
CELL = 25.0
REPORT_S = 30.0
# THE WINDOW IS ASYMMETRIC, BECAUSE A MARKER IS NOT TRANSPARENT.
#
# A symmetric window was wrong twice over in one session, and both times it
# produced a confident wrong answer rather than a failure:
#
#   from the box, it accepted returns 107 mm SHORT and 8 deg off bearing - a
#   300 x 150 mm object at (465,1880) - and tracked it for 5934 scans with the
#   bearing stable to 0.01 deg and a plausible 143 mm "face".
#   from (703,728) it accepted a return 224 mm BEYOND M3 and computed the
#   marker at (-17,2177), which is off the arena altogether. That is the room
#   wall behind the far corner.
#
# The returns that belong to a marker come off its NEAR FACE, at d - half. A
# little short of that is the face seen obliquely, or the marker sitting
# slightly nearer than surveyed. Well BEYOND d + half is, by definition,
# something behind the marker - the marker would have blocked it. So the two
# directions get different tolerances.
NEAR_SLOP = 140.0      # how much nearer than the near face still counts
FAR_SLOP = 40.0        # how much PAST the centre still counts - very little
# And the bearing window scales with range instead of being a constant: 8 deg
# at 1.7 m is a 240 mm wide acceptance cone, which is how a neighbour 8 deg
# off-axis got in. This is the angle a HALF-BOX of slack subtends at the
# marker's own distance, so the cone stays the same size in millimetres.
BEAR_SLOP_MM = 120.0
BEAR_SLOP_MIN = 2.0
BEAR_SLOP_MAX = 7.0
BIN = 0.75
W_ARENA, H_ARENA = 1300.0, 1950.0
OUT_DIR = os.path.expanduser('~/lidar-maps')


def wrap(d):
    return (d + 180.0) % 360.0 - 180.0


class Mapper(Node):
    def __init__(self):
        super().__init__('deep_map')
        self.ap = None
        self.sc = None
        self.n_scan = 0
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 lambda m: setattr(self, 'ap', m), Q)
        self.create_subscription(LaserScan, '/scan_fixed', self._scan, Q)

    def _scan(self, m):
        self.sc = m
        self.n_scan += 1

    def pose(self):
        if self.ap is None:
            return None
        p = self.ap.pose.position
        o = self.ap.pose.orientation
        return (p.x, p.y, math.degrees(math.atan2(
            2.0*(o.w*o.z + o.x*o.y), 1.0 - 2.0*(o.y*o.y + o.z*o.z))))


def main():
    secs = 600.0
    zone = 'M3'
    tag = 'A'
    args = sys.argv[1:]
    for i, a in enumerate(args):
        if a in ('M1', 'M2', 'M3'):
            zone = a
        elif a == '--tag' and i + 1 < len(args):
            tag = args[i + 1]
        else:
            try:
                v = float(a)
                if 20.0 <= v <= 3600.0:
                    secs = v
            except ValueError:
                pass

    z = json.load(open(os.path.expanduser('~/.fpms_zones.json')))
    zones = {k: [float(x) for x in v[:3]]
             for k, v in z.items() if isinstance(v, list) and len(v) >= 3}
    zx, zy, zhalf = zones[zone]

    rclpy.init()
    n = Mapper()
    t0 = time.time()
    while time.time()-t0 < 10.0 and (n.ap is None or n.sc is None):
        rclpy.spin_once(n, timeout_sec=0.1)
    q0 = n.pose()
    if q0 is None or n.sc is None:
        print('  no pose or no scan')
        return 1

    print('=' * 72)
    print('  DEEP LIDAR MAP  -  %.0f s, focused on %s, vantage "%s"'
          % (secs, zone, tag))
    print('=' * 72)
    print('  vantage pose (%.1f, %.1f) hdg %.2f' % q0)
    print('  %s surveyed at (%.0f, %.0f), half-width %.0f' % (zone, zx, zy,
                                                              zhalf))
    _d0 = math.hypot(zx-q0[0], zy-q0[1])
    _sl = max(BEAR_SLOP_MIN, min(BEAR_SLOP_MAX,
                                 math.degrees(math.atan2(BEAR_SLOP_MM,
                                                         max(_d0, 1.0)))))
    print('  grid %.0f mm; a return counts as %s only if it lies %.0f-%.0f mm '
          'away' % (CELL, zone, _d0 - zhalf - NEAR_SLOP, _d0 + FAR_SLOP))
    print('  and within %.1f deg of its bearing (%.0f mm of arc at %.0f mm)'
          % (math.degrees(math.atan2(zhalf, max(_d0, 1.0))) + _sl,
             BEAR_SLOP_MM, _d0))
    print()

    hit = {}        # (cx,cy) -> count of returns
    seen = {}       # (cx,cy) -> count of beams that passed through
    beam = {}       # bearing bin -> list of ranges (for the median profile)
    track = []      # per-report marker measurements
    pose_hist = []
    nscan0 = n.n_scan
    t_start = time.time()
    t_next = t_start + REPORT_S
    last = None

    while time.time() - t_start < secs:
        rclpy.spin_once(n, timeout_sec=0.02)
        sc = n.sc
        if sc is None or sc is last:
            continue
        last = sc
        q = n.pose()
        if q is None:
            continue
        pose_hist.append((q[0], q[1], q[2]))
        lz = math.radians(LASER_YAW)
        for k, r in enumerate(sc.ranges):
            mm = r*1000.0
            if not (math.isfinite(r) and mm > RAW_FLOOR_MM
                    and r < sc.range_max):
                continue
            a = sc.angle_min + k*sc.angle_increment + lz
            deg = wrap(math.degrees(a))
            if SELF_LO <= deg <= SELF_HI:
                continue
            beam.setdefault(round(deg/BIN), []).append(mm)
            th = math.radians(q[2]) + a
            ex, ey = math.cos(th), math.sin(th)
            # free space along the ray, then the hit at the end
            steps = int(mm/CELL)
            for i in range(1, max(1, steps)):
                d = i*CELL
                cx, cy = int((q[0]+d*ex)/CELL), int((q[1]+d*ey)/CELL)
                if 0 <= cx*CELL <= W_ARENA and 0 <= cy*CELL <= H_ARENA:
                    seen[(cx, cy)] = seen.get((cx, cy), 0) + 1
            hx, hy = q[0]+mm*ex, q[1]+mm*ey
            if 0 <= hx <= W_ARENA and 0 <= hy <= H_ARENA:
                c = (int(hx/CELL), int(hy/CELL))
                hit[c] = hit.get(c, 0) + 1

        if time.time() >= t_next:
            t_next += REPORT_S
            # measure the marker from the profile accumulated SO FAR
            prof = {}
            for b, v in beam.items():
                v2 = sorted(v)
                prof[b] = (v2[len(v2)//2], len(v2))
            d = math.hypot(zx-q[0], zy-q[1])
            want = wrap(math.degrees(math.atan2(zy-q[1], zx-q[0])) - q[2])
            slop = max(BEAR_SLOP_MIN,
                       min(BEAR_SLOP_MAX,
                           math.degrees(math.atan2(BEAR_SLOP_MM,
                                                   max(d, 1.0)))))
            ang = math.degrees(math.atan2(zhalf, max(d, 1.0))) + slop
            lo = d - zhalf - NEAR_SLOP
            hi = d + FAR_SLOP
            hits = [(b*BIN, prof[b][0], prof[b][1]) for b in prof
                    if abs(wrap(b*BIN - want)) <= ang
                    and lo <= prof[b][0] <= hi]
            el = time.time() - t_start
            if len(hits) >= 2:
                bs = [h[0] for h in hits]
                rs = [h[1] for h in hits]
                mid = (min(bs)+max(bs))/2.0
                rng = sum(rs)/len(rs)
                th = math.radians(q[2] + mid)
                cx = q[0] + (rng + zhalf*0.5)*math.cos(th)
                cy = q[1] + (rng + zhalf*0.5)*math.sin(th)
                off = math.hypot(cx-zx, cy-zy)
                span = max(bs)-min(bs)
                track.append({'t': round(el, 1), 'hits': len(hits),
                              'range_mm': round(rng), 'bearing': round(mid, 2),
                              'x': round(cx), 'y': round(cy),
                              'off_survey_mm': round(off),
                              'span_deg': round(span, 2),
                              'width_mm': round(abs(math.radians(span))*rng)})
                print('  %5.0fs  %3d scans  %s: %2d returns, %4.0f mm, '
                      'bearing %+6.2f, at (%4.0f,%4.0f), %3.0f mm off survey, '
                      'face %3.0f mm'
                      % (el, n.n_scan-nscan0, zone, len(hits), rng, mid,
                         cx, cy, off, abs(math.radians(span))*rng), flush=True)
            else:
                track.append({'t': round(el, 1), 'hits': len(hits)})
                print('  %5.0fs  %3d scans  %s: only %d consistent returns'
                      % (el, n.n_scan-nscan0, zone, len(hits)), flush=True)

    # ------------------------------------------------------------- summary
    nscans = n.n_scan - nscan0
    print()
    print('  %d scans accumulated over %.0f s' % (nscans, time.time()-t_start))
    xs = [p[0] for p in pose_hist]
    ys = [p[1] for p in pose_hist]
    hs = [p[2] for p in pose_hist]
    print('  the vantage pose moved %.1f mm and %.2f deg across the session'
          % (math.hypot(max(xs)-min(xs), max(ys)-min(ys)), max(hs)-min(hs)))

    solid = {c: v for c, v in hit.items() if v >= max(3, nscans//10)}
    print('  grid: %d cells with returns, %d of them SOLID (seen in >=10%% of '
          'scans)' % (len(hit), len(solid)))
    print('        %d cells proven EMPTY by beams passing through' % len(seen))

    good = [t for t in track if t.get('hits', 0) >= 2]
    if good:
        offs = [t['off_survey_mm'] for t in good]
        rngs = [t['range_mm'] for t in good]
        wids = [t['width_mm'] for t in good]
        xs2 = [t['x'] for t in good]
        ys2 = [t['y'] for t in good]
        print()
        print('  %s ACROSS %d REPORTS:' % (zone, len(good)))
        print('    off the survey : min %d  median %d  max %d mm'
              % (min(offs), sorted(offs)[len(offs)//2], max(offs)))
        print('    range          : min %d  median %d  max %d mm'
              % (min(rngs), sorted(rngs)[len(rngs)//2], max(rngs)))
        print('    face width seen: min %d  median %d  max %d mm  '
              '(the box is %.0f)'
              % (min(wids), sorted(wids)[len(wids)//2], max(wids), zhalf*2))
        print('    position spread: %.0f mm in x, %.0f mm in y'
              % (max(xs2)-min(xs2), max(ys2)-min(ys2)))
        print('    best estimate  : (%.0f, %.0f) against a survey of (%.0f, %.0f)'
              % (sum(xs2)/len(xs2), sum(ys2)/len(ys2), zx, zy))

    os.makedirs(OUT_DIR, exist_ok=True)
    stamp = time.strftime('%Y%m%d-%H%M%S')
    fn = os.path.join(OUT_DIR, 'map-%s-%s-%s.json' % (zone, tag, stamp))
    json.dump({'zone': zone, 'tag': tag, 'seconds': round(secs),
               'scans': nscans,
               'vantage': [round(q0[0], 1), round(q0[1], 1), round(q0[2], 2)],
               'survey': [zx, zy, zhalf],
               'track': track,
               'grid_cell_mm': CELL,
               'hits': {'%d,%d' % c: v for c, v in hit.items()},
               'free': {'%d,%d' % c: v for c, v in seen.items()},
               'beam_profile': {str(b): [round(sorted(v)[len(v)//2]), len(v)]
                                for b, v in beam.items()}},
              open(fn, 'w'))
    print()
    print('  written: %s' % fn)
    print('=' * 72)
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    rc = main()
    sys.stdout.flush()
    os._exit(rc)
