#!/usr/bin/env python3
"""Anchor the arena frame on the HEADING MEASURED FROM THE BOXES.

THE WEAKNESS THIS REMOVES. home-reset anchors the arena frame by ASSUMING the
rover sits at home facing exactly 90 deg - keepout_status has reported
"heading_measured": false all along. A few degrees of placement error rotates
the whole frame, and at 1.7 m range that is enough to throw zones off the mat.
Measured today: the rover was placed at roughly 184 deg instead of 90, the
frame came out ~94 deg rotated, and M1 and M3 landed outside the carpet
entirely while 22 of 26 detected objects fell off it.

WHAT IT DOES INSTEAD. The three zone boxes are fixed, known furniture:
    M3 (193, 1979)   M1 (737, 1914)   M2 (1176, 1499)
whose mutual distances are 544, 560 and 1050 mm - a distinctive, asymmetric
triangle. This finds the three widest objects in the rover's own body frame,
confirms they form that triangle (so we know we are looking at the boxes and
not at clutter), and then solves for the one unknown: the rover's heading,
given that it is standing on HOME.

Position is taken as home because the operator places it there; heading is
measured, never assumed. The fit reports its own residual so a bad placement
is visible rather than silent.
"""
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

# The long-known box positions, confirmed repeatedly across sessions.
KNOWN = {'M3': (193.0, 1979.0), 'M1': (737.0, 1914.0), 'M2': (1176.0, 1499.0)}
TRI_TOL = 110.0          # how far each triangle side may differ, mm
MIN_W, MAX_W = 95.0, 520.0
BATCHES = 5
QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                 history=HistoryPolicy.KEEP_LAST)


class S(Node):
    def __init__(self):
        super().__init__('anchor_zones')
        self.fr = []
        self.create_subscription(LaserScan, '/scan_fixed',
                                 lambda m: self.fr.append(m), QOS)


def body_objects(node):
    """Widest objects in the rover body frame: (bx, by, width)."""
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
            if 150.0 < rr < 3400.0:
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
        if not (MIN_W <= wid <= MAX_W):
            continue
        rc = near + wid/2.0
        objs.append((rc*math.cos(mid), rc*math.sin(mid), wid))
    objs.sort(key=lambda t: -t[2])
    return objs


def match_triangle(objs):
    """Pick the triple whose side lengths match the known box triangle."""
    want = sorted([math.dist(KNOWN['M3'], KNOWN['M1']),
                   math.dist(KNOWN['M1'], KNOWN['M2']),
                   math.dist(KNOWN['M3'], KNOWN['M2'])])
    best, best_err = None, 1e9
    cand = objs[:6]
    for i in range(len(cand)):
        for j in range(i+1, len(cand)):
            for k in range(j+1, len(cand)):
                tri = [cand[i], cand[j], cand[k]]
                got = sorted([math.dist(tri[0][:2], tri[1][:2]),
                              math.dist(tri[1][:2], tri[2][:2]),
                              math.dist(tri[0][:2], tri[2][:2])])
                err = max(abs(a-b) for a, b in zip(got, want))
                if err < best_err:
                    best, best_err = tri, err
    return best, best_err, want


def solve_heading(tri, home):
    """The heading that best maps the body-frame triple onto KNOWN.

    Position is home; heading is the single unknown. Tries every assignment
    of the three detections to the three boxes and keeps the best.
    """
    import itertools
    hx, hy = home
    best = None
    for perm in itertools.permutations(('M3', 'M1', 'M2')):
        # For each pairing, the heading implied is (arena bearing) - (body bearing).
        hs = []
        for obj, nm in zip(tri, perm):
            ax, ay = KNOWN[nm]
            arena_b = math.atan2(ay-hy, ax-hx)
            body_b = math.atan2(obj[1], obj[0])
            hs.append((arena_b - body_b + math.pi) % (2*math.pi) - math.pi)
        # Circular mean, then the residual of each box position under it.
        sx = sum(math.sin(a) for a in hs)/3.0
        cx = sum(math.cos(a) for a in hs)/3.0
        h = math.atan2(sx, cx)
        res = []
        for obj, nm in zip(tri, perm):
            px = hx + obj[0]*math.cos(h) - obj[1]*math.sin(h)
            py = hy + obj[0]*math.sin(h) + obj[1]*math.cos(h)
            res.append(math.dist((px, py), KNOWN[nm]))
        worst = max(res)
        if best is None or worst < best[2]:
            best = (h, perm, worst, res)
    return best


def main():
    tf_f = os.path.expanduser('~/.fpms_arena_tf.json')
    TF = json.load(open(tf_f))
    home = (TF['home_arena'][0], TF['home_arena'][1])

    rclpy.init()
    n = S()
    ev = threading.Event()
    threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                     for _ in iter(lambda: not ev.is_set(), False)],
                     daemon=True).start()
    headings, reports = [], []
    for _ in range(BATCHES):
        objs = body_objects(n)
        if len(objs) < 3:
            continue
        tri, err, want = match_triangle(objs)
        if tri is None or err > TRI_TOL:
            reports.append('triangle mismatch, worst side off by %.0f mm' % (err if tri else -1))
            continue
        h, perm, worst, res = solve_heading(tri, home)
        if worst > 160.0:
            reports.append('fit residual %.0f mm - rejected' % worst)
            continue
        headings.append(math.degrees(h))
        reports.append('heading %+.1f deg, %s, residual %.0f mm'
                       % (math.degrees(h), '/'.join(perm), worst))
    ev.set()

    for r in reports:
        print('    %s' % r)
    if len(headings) < 3:
        print('  only %d of %d batches gave a usable fit - NOT changing the frame'
              % (len(headings), BATCHES))
        print('  (the boxes must all be visible; check the rover is on HOME)')
        return 1
    hdg = statistics.median(headings)
    spread = max(headings) - min(headings)
    print('  MEASURED heading %.2f deg  (spread %.2f deg over %d fits)'
          % (hdg, spread, len(headings)))
    if spread > 6.0:
        print('  spread too wide - NOT changing the frame')
        return 1
    print('  home_heading_deg %.1f -> %.2f   (assumed -> measured)'
          % (TF.get('home_heading_deg', 90.0), hdg))
    if '--write' not in sys.argv:
        print('  dry run. Re-run with --write to apply, then rebuild the mask.')
        return 0
    TF['home_heading_deg'] = round(hdg, 2)
    TF['heading_is_measured'] = True
    json.dump(TF, open(tf_f, 'w'), indent=1, sort_keys=True)
    print('  written. Now run make_keepout.py to rebuild the frame and mask.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
