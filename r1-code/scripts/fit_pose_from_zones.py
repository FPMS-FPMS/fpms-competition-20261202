#!/usr/bin/env python3
"""Localise the rover against the FIXED landmarks. Loosen the match, report honestly.

The map does not move; the rover does. So the rover's pose should be measured
against the three fixed boxes rather than assumed from where it was placed -
which is what kept rotating the frame and sending "go to M3" to M1's box.

My first version of this match was too strict and found nothing: it took only
the three widest objects and demanded every triangle side within 130 mm. In
practice a box arrives fragmented at range (M3 measured 62 mm and 105 mm in
two pieces, 165 mm apart), its apparent width swings between 105 and 267 mm
with range and angle, and one box is sometimes occluded. So:

  - consider ALL on-mat candidates, not the three widest
  - merge fragments whose centres are within FRAG_MM before matching
  - try every triple and every labelling, keep the best rigid fit
  - report the residual and REFUSE to write above MAX_RESID, so a bad frame
    is loud rather than silent

The triangle is distinctive - sides 544, 560 and 1050 mm - which is what makes
the labelling unambiguous once three boxes are actually seen.
"""
import itertools
import json
import math
import os
import statistics
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, '/home/ubuntu/ros2_ws/src/fpms_rover1')
from fpms_rover1.zones import ZONES

KNOWN = {k: (v[0], v[1]) for k, v in ZONES.items()}
# Each landmark's expected full width, which is what breaks the M3/M1 symmetry:
# the triangle's two shorter sides differ by only 56 mm, so geometry alone
# allowed a mirrored fit half a metre out.
KNOWN_W = {k: 2.0*v[2] for k, v in ZONES.items()}
W_TOL = 110.0
# Drop anything whose width matches NO box before searching. A 486 mm wall
# at 840 mm and 60-90 mm slivers were being offered as candidates, and with
# enough wrong candidates some triple always fits the triangle - the fit
# then placed the rover 273 mm off the mat, confidently and repeatably.
PRE_W_TOL = 130.0             # how far a width may be off before the pairing is rejected
FRAG_MM = 250.0
TRI_TOL = 170.0
MAX_RESID = 150.0
# A frame is only trustworthy if the batches AGREE. Writing the median of
# fits 3 m apart is how a silently wrong frame gets installed.
MIN_FITS = 3
SPREAD_MM = 80.0
SPREAD_DEG = 6.0
W_REPORT = 110.0
BATCHES = 5
QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                 history=HistoryPolicy.KEEP_LAST)


class S(Node):
    def __init__(self):
        super().__init__('fit2')
        self.fr = []
        self.create_subscription(LaserScan, '/scan_fixed',
                                 lambda m: self.fr.append(m), QOS)
        self.buf = Buffer()
        self.lis = TransformListener(self.buf, self)

    def map_pose(self, tries=90):
        """The rover's pose in the MAP frame, which the fit solves against."""
        for _ in range(tries):
            try:
                t = self.buf.lookup_transform('map', 'base_link',
                                              rclpy.time.Time())
                tr, r = t.transform.translation, t.transform.rotation
                return (tr.x*1000.0, tr.y*1000.0,
                        math.degrees(math.atan2(
                            2.0*(r.w*r.z + r.x*r.y),
                            1.0 - 2.0*(r.y*r.y + r.z*r.z))))
            except Exception:
                time.sleep(0.05)
        return None


# HOW FAR A LANDMARK CAN POSSIBLY BE. This was 3400 mm, and that is what stopped
# the rover being able to locate itself: the filter that was meant to keep only
# ON-MAT objects needs the arena frame, which is exactly what is broken when
# this tool is needed. So the room got in. Measured 2026-10-14 while lost, the
# candidate list was furniture at 2.7-3.8 m, twelve to fourteen of them, and
# with that many wrong candidates some triple always fits the triangle - three
# batches produced poses of (-2067, 2188) and (-163, 3346) and it rightly gave
# up.
#
# The mat is 1300 x 1950, so its longest diagonal is 2343 mm: NOTHING on it can
# be further than that from a rover standing on it. A range cap needs no frame,
# which breaks the circle - it is the one filter that still works when the pose
# is unknown. 2400 mm keeps all three boxes (the furthest, M3, sits 1612 mm
# away from the far corner) and drops the room.
MAT_REACH_MM = 2400.0
# The carpet, and how far off it a fit may still be believed. 400 mm is
# generous - it allows a rover sitting on the edge, or a frame that is wrong by
# a wheel's width - while still throwing out a mirrored solution, which lands
# metres away rather than centimetres.
ARENA_W, ARENA_H = 1300.0, 1950.0
OFF_MAT = 400.0


def body_objects(node):
    node.fr.clear()
    t = time.time() + 12
    while time.time() < t and len(node.fr) < 12:
        time.sleep(0.1)
    if len(node.fr) < 6:
        return []
    fr = node.fr[-12:]
    base = fr[0]
    k = min(len(f.ranges) for f in fr)
    pol = []
    for i in range(k):
        vs = [f.ranges[i] for f in fr
              if math.isfinite(f.ranges[i])
              and base.range_min < f.ranges[i] < base.range_max]
        if len(vs) >= 4:
            rr = statistics.median(vs)*1000.0
            if 150.0 < rr < MAT_REACH_MM:
                pol.append((base.angle_min + i*base.angle_increment, rr))
    if not pol:
        return []
    pol.sort()
    groups, cur = [], [pol[0]]
    for ang, rr in pol[1:]:
        if abs(ang-cur[-1][0]) < math.radians(4.0) and abs(rr-cur[-1][1]) < 120.0:
            cur.append((ang, rr))
        else:
            groups.append(cur)
            cur = [(ang, rr)]
    groups.append(cur)
    objs = []
    for g in groups:
        if len(g) < 3:
            continue
        near = min(rr for _, rr in g)
        mid = (g[0][0] + g[-1][0]) / 2.0
        wid = (g[-1][0] - g[0][0]) * near
        if not (40.0 <= wid <= 600.0):
            continue
        rc = near + wid/2.0
        # Must plausibly BE one of the boxes, by width: a 486 mm wall and
        # 60-90 mm slivers were otherwise offered as candidates, and the
        # fit then placed the rover 273 mm off the mat.
        if min(abs(wid - w) for w in KNOWN_W.values()) > PRE_W_TOL:
            continue
        objs.append([rc*math.cos(mid), rc*math.sin(mid), wid])
    # Merge fragments of one box: nearest pair only, one pass, never chained.
    objs.sort(key=lambda t: (t[0], t[1]))
    out, used = [], [False]*len(objs)
    for i in range(len(objs)):
        if used[i]:
            continue
        j_best, d_best = -1, 1e9
        for j in range(i+1, len(objs)):
            if used[j]:
                continue
            dd = math.dist(objs[i][:2], objs[j][:2])
            if dd < d_best:
                j_best, d_best = j, dd
        used[i] = True
        if j_best >= 0 and d_best <= FRAG_MM:
            used[j_best] = True
            a, b = objs[i], objs[j_best]
            out.append([(a[0]+b[0])/2.0, (a[1]+b[1])/2.0,
                        d_best + (a[2]+b[2])/2.0])
        else:
            out.append(objs[i])
    return out


def kabsch2d(src, dst):
    n = len(src)
    cs = (sum(p[0] for p in src)/n, sum(p[1] for p in src)/n)
    cd = (sum(p[0] for p in dst)/n, sum(p[1] for p in dst)/n)
    sxy = sum((p[0]-cs[0])*(q[1]-cd[1]) - (p[1]-cs[1])*(q[0]-cd[0])
              for p, q in zip(src, dst))
    sxx = sum((p[0]-cs[0])*(q[0]-cd[0]) + (p[1]-cs[1])*(q[1]-cd[1])
              for p, q in zip(src, dst))
    th = math.atan2(sxy, sxx)
    c, s = math.cos(th), math.sin(th)
    tx = cd[0] - (c*cs[0] - s*cs[1])
    ty = cd[1] - (s*cs[0] + c*cs[1])
    worst = max(math.dist((c*p[0] - s*p[1] + tx, s*p[0] + c*p[1] + ty), q)
                for p, q in zip(src, dst))
    return th, tx, ty, worst


def main():
    rclpy.init()
    n = S()
    ev = threading.Event()
    threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                     for _ in iter(lambda: not ev.is_set(), False)],
                     daemon=True).start()
    node_map_pose = n.map_pose()
    want = sorted([math.dist(KNOWN['M3'], KNOWN['M1']),
                   math.dist(KNOWN['M1'], KNOWN['M2']),
                   math.dist(KNOWN['M3'], KNOWN['M2'])])
    print('  landmark triangle: %s mm' % ['%.0f' % v for v in want])
    fits = []
    for b in range(BATCHES):
        objs = body_objects(n)
        if len(objs) < 3:
            print('    batch %d: only %d candidates' % (b+1, len(objs)))
            continue
        best = None
        for tri in itertools.combinations(objs, 3):
            got = sorted([math.dist(tri[0][:2], tri[1][:2]),
                          math.dist(tri[1][:2], tri[2][:2]),
                          math.dist(tri[0][:2], tri[2][:2])])
            if max(abs(a-c) for a, c in zip(got, want)) > TRI_TOL:
                continue
            for perm in itertools.permutations(('M3', 'M1', 'M2')):
                # WIDTH FIRST. Reject a pairing that puts a detection against a
                # landmark of clearly the wrong size, however well the triangle
                # fits - that is what let M3 and M1 swap into a mirrored frame.
                wcost = max(abs(t[2] - KNOWN_W[nm])
                            for t, nm in zip(tri, perm))
                if wcost > W_TOL + 120.0:
                    continue
                th, tx, ty, worst = kabsch2d([t[:2] for t in tri],
                                             [KNOWN[p] for p in perm])
                # THE ROVER IS ON THE CARPET. Reject any labelling that says
                # otherwise, however well it fits the triangle.
                #
                # The landmark triangle is nearly DEGENERATE: 548 + 604 = 1152
                # against a 1094 side, so the three boxes sit almost in a
                # straight line, and a flat triangle is ambiguous under
                # REFLECTION. On 2026-10-14 that produced a fit all five
                # batches agreed on - 19 mm of position spread, 0.7 deg of
                # heading spread, 52 mm residual - placing the rover at
                # (-159, 3343). Confident, repeatable, and impossible.
                # Geometry alone cannot break that tie, because the mirrored
                # solution fits the distances just as well. Knowing the rover
                # is on the mat can, and costs nothing.
                if not (-OFF_MAT <= tx <= ARENA_W + OFF_MAT
                        and -OFF_MAT <= ty <= ARENA_H + OFF_MAT):
                    continue
                # Score on geometry, with width as a tiebreaker so the two
                # signals must agree.
                score = worst + 0.25 * max(0.0, wcost - W_TOL)
                if best is None or score < best[4]:
                    best = (th, tx, ty, perm, score, worst, wcost)
        if best is None:
            print('    batch %d: %d candidates, no triple matched the triangle'
                  % (b+1, len(objs)))
            continue
        th, tx, ty, perm, score, worst, wcost = best
        print('    batch %d: pose (%6.0f,%6.0f) hdg %+7.2f  %s  '
              'residual %5.0f mm, width off %4.0f mm%s'
              % (b+1, tx, ty, math.degrees(th), '/'.join(perm), worst, wcost,
                 '' if worst <= MAX_RESID else '   rejected'))
        if worst <= MAX_RESID:
            fits.append((tx, ty, math.degrees(th), worst, wcost))
    ev.set()
    if len(fits) < MIN_FITS:
        print('  only %d usable fits (need %d) - NOT touching the frame'
              % (len(fits), MIN_FITS))
        return 1
    mx = statistics.median([f[0] for f in fits])
    my = statistics.median([f[1] for f in fits])
    mh = statistics.median([f[2] for f in fits])
    # DO THE BATCHES AGREE? Averaging disagreement installs a wrong frame.
    spread = max(math.dist((f[0], f[1]), (mx, my)) for f in fits)
    hspread = max(abs((f[2] - mh + 540) % 360 - 180) for f in fits)
    wmed = statistics.median([f[4] for f in fits])
    print('  agreement: position spread %.0f mm (limit %.0f), heading spread '
          '%.1f deg (limit %.1f), median width error %.0f mm (limit %.0f)'
          % (spread, SPREAD_MM, hspread, SPREAD_DEG, wmed, W_REPORT))
    if spread > SPREAD_MM or hspread > SPREAD_DEG or wmed > W_REPORT:
        print('  THE BATCHES DISAGREE - NOT touching the frame. Move the rover')
        print('  to where all three boxes are clearly visible (usually home)')
        print('  and fit again; averaging fits that disagree installs a wrong')
        print('  frame, which is the worst failure mode on this rover.')
        return 1
    print('  MEASURED rover pose from the landmarks: (%.0f, %.0f) hdg %.2f'
          % (mx, my, mh))
    if '--write' not in sys.argv:
        print('  dry run. --write to re-anchor the frame to this.')
        return 0
    # Solve the FRAME, not home_arena. odom_node computes
    #   ax = cos(-th)*(mx-dx) - sin(-th)*(my-dy)
    #   ayaw = mh - th
    # so with the rover's map pose and the arena pose just measured:
    #   th = mh_map - ah_measured ;  [dx,dy] = [mx,my] - R(th).[ax,ay]
    mp = node_map_pose
    if mp is None:
        print('  no map->base_link transform - cannot solve the frame')
        return 1
    mxp, myp, mhp = mp
    th = math.radians(mhp - mh)
    c, s_ = math.cos(th), math.sin(th)
    dx = mxp - (c*mx - s_*my)
    dy = myp - (s_*mx + c*my)
    tf_f = os.path.expanduser('~/.fpms_arena_tf.json')
    TF = json.load(open(tf_f))
    print('  frame: dx %.0f -> %.0f, dy %.0f -> %.0f, theta %.2f -> %.2f'
          % (TF['dx_mm'], dx, TF['dy_mm'], dy,
             TF['theta_deg'], math.degrees(th)))
    TF['dx_mm'] = dx
    TF['dy_mm'] = dy
    TF['theta_deg'] = math.degrees(th)
    TF['heading_is_measured'] = True
    TF['source'] = 'frame_fitted_to_fixed_landmarks'
    TF['home_arena'] = [223.0, 316.0]      # the home SQUARE, fixed
    TF['home_heading_deg'] = 90.0
    TF['map_pose'] = [round(mxp, 1), round(myp, 1), round(mhp, 2)]
    json.dump(TF, open(tf_f, 'w'), indent=1, sort_keys=True)
    print('  written. Rebuild the mask: python3 ~/make_keepout.py --no-carry')
    return 0


if __name__ == '__main__':
    sys.exit(main())
