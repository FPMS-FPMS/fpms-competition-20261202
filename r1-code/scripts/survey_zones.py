#!/usr/bin/env python3
"""Survey the three zone boxes: polar segmentation, widest three, left to right.

WHY NOT identify_zones.py. It assumes the only things on the mat are the
three boxes, takes whatever three clusters it finds and labels them by order.
There are SIX things on this mat - the boxes, Rover 2 and two bits of clutter
- and its Cartesian clustering never resolves M3 from the home pose. Three
separate runs today all produced the SAME wrong answer: M1's position
labelled "M3", M2's labelled "M1" and clutter labelled "M2". Nothing
complained, and the rover would have driven to the wrong box every time.

WHY NOT MY OWN FIRST ATTEMPT EITHER. I clustered in Cartesian space with a
220 mm link and single linkage daisy-chained the whole mat into one object:
every point was within 220 mm of something in the growing group. A tighter
link plus centroid merging chained just as badly, because each merge moves
the centroid toward the next cluster.

WHAT WORKS, and is already proven in diag/onmat.py: segment in POLAR space.
Walk the beams in angle order and cut the group whenever the angle gap
exceeds 4 deg or the range jumps more than 120 mm. A scan line cannot chain
across the mat, because a distant object is separated by a large range jump.

Then: rejoin the fragments of one box (M3 arrives as two pieces at 1.6 m,
measured 62 mm and 105 mm, 165 mm apart), take the THREE WIDEST - boxes
measure 145-250 mm, clutter 45-85 mm - and label them by POSITION, left to
right: M3, M1, M2. That is the physical layout rather than a property of any
earlier measurement. Each box's half-width is recorded so the standoff is per
zone instead of one worst case.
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
from tf2_ros import Buffer, TransformListener

TF = json.load(open(os.path.expanduser('~/.fpms_arena_tf.json')))
DX, DY = TF['dx_mm'], TF['dy_mm']
TH = math.radians(TF['theta_deg'])
W_ARENA, H_ARENA = TF['arena_mm']
CI, SI = math.cos(-TH), math.sin(-TH)

ROVER2 = (1098.0, 346.0)
R2_NEAR = 430.0
BATCHES = 6
GAP_DEG = 4.0            # polar cut: angle gap between consecutive beams
GAP_MM = 120.0           # polar cut: range jump between consecutive beams
FRAG_MM = 240.0          # rejoin two fragments of ONE box
MIN_W, MAX_W = 95.0, 520.0
SPREAD_MM = 90.0
QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                 history=HistoryPolicy.KEEP_LAST)


def to_arena(mx, my):
    ux, uy = mx - DX, my - DY
    return CI*ux - SI*uy, SI*ux + CI*uy


class S(Node):
    def __init__(self):
        super().__init__('survey_zones')
        self.frames = []
        self.create_subscription(LaserScan, '/scan_fixed',
                                 lambda m: self.frames.append(m), QOS)
        self.buf = Buffer()
        self.lis = TransformListener(self.buf, self)

    def pose(self, n=90):
        for _ in range(n):
            try:
                t = self.buf.lookup_transform('map', 'base_laser',
                                              rclpy.time.Time())
                tr, r = t.transform.translation, t.transform.rotation
                return (tr.x*1000.0, tr.y*1000.0,
                        math.atan2(2.0*(r.w*r.z + r.x*r.y),
                                   1.0 - 2.0*(r.y*r.y + r.z*r.z)))
            except Exception:
                time.sleep(0.05)
        return None


def batch(node):
    node.frames.clear()
    t = time.time() + 12
    while time.time() < t and len(node.frames) < 12:
        time.sleep(0.1)
    p = node.pose()
    if p is None or len(node.frames) < 6:
        return None
    frames = node.frames[-12:]
    base = frames[0]
    k = min(len(f.ranges) for f in frames)
    pol = []
    for i in range(k):
        vs = [f.ranges[i] for f in frames
              if math.isfinite(f.ranges[i])
              and base.range_min < f.ranges[i] < base.range_max]
        if len(vs) >= 4:
            rr = statistics.median(vs)*1000.0
            if 150.0 < rr < 3400.0:
                pol.append((base.angle_min + i*base.angle_increment, rr))
    if not pol:
        return None
    pol.sort()

    # POLAR segmentation, as in diag/onmat.py. A scan line cannot chain
    # across the mat: a distant surface is cut off by the range jump.
    groups, cur = [], [pol[0]]
    for ang, rr in pol[1:]:
        if (abs(ang - cur[-1][0]) < math.radians(GAP_DEG)
                and abs(rr - cur[-1][1]) < GAP_MM):
            cur.append((ang, rr))
        else:
            groups.append(cur)
            cur = [(ang, rr)]
    groups.append(cur)

    px, py, ph = p
    c, s = math.cos(ph), math.sin(ph)
    objs = []
    for g in groups:
        if len(g) < 3:
            continue
        near = min(rr for _, rr in g)
        mid = (g[0][0] + g[-1][0]) / 2.0
        wid = (g[-1][0] - g[0][0]) * near
        if wid <= 10.0:
            continue
        # Position the CENTRE of the box, not its near face: step back along
        # the bearing by half the measured width.
        rc = near + wid/2.0
        bx, by = rc*math.cos(mid), rc*math.sin(mid)
        ax, ay = to_arena(px + bx*c - by*s, py + bx*s + by*c)
        if not (-70.0 <= ax <= W_ARENA + 70.0 and -70.0 <= ay <= H_ARENA + 70.0):
            continue
        if math.hypot(ax-ROVER2[0], ay-ROVER2[1]) < R2_NEAR:
            continue
        objs.append([ax, ay, wid])

    # Rejoin fragments of ONE box: one pass, nearest pair only, never chained.
    objs.sort(key=lambda t: (t[0], t[1]))
    out = []
    used = [False]*len(objs)
    for i in range(len(objs)):
        if used[i]:
            continue
        best_j, best_d = -1, 1e9
        for j in range(i+1, len(objs)):
            if used[j]:
                continue
            dd = math.dist(objs[i][:2], objs[j][:2])
            if dd < best_d:
                best_j, best_d = j, dd
        if best_j >= 0 and best_d <= FRAG_MM:
            a, b = objs[i], objs[best_j]
            used[i] = used[best_j] = True
            wsum = best_d + (a[2] + b[2])/2.0
            if wsum <= MAX_W:
                out.append([(a[0]+b[0])/2.0, (a[1]+b[1])/2.0, wsum])
                continue
            out.append(a)
            out.append(b)
            continue
        used[i] = True
        out.append(objs[i])
    return [o for o in out if MIN_W <= o[2] <= MAX_W]


def main():
    rclpy.init()
    n = S()
    ev = threading.Event()
    threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                     for _ in iter(lambda: not ev.is_set(), False)],
                     daemon=True).start()
    runs, seen = [], []
    for _ in range(BATCHES):
        o = batch(n)
        if o is None:
            continue
        seen.append(len(o))
        o.sort(key=lambda t: -t[2])
        if len(o) >= 3:
            runs.append(sorted(o[:3], key=lambda t: t[0]))
    ev.set()
    print('  candidate boxes per batch: %s' % seen)
    if len(runs) < 3:
        print('  only %d of %d batches resolved three - not writing'
              % (len(runs), BATCHES))
        if seen and max(seen) > 0:
            o = batch(n) or []
            for q in sorted(o, key=lambda t: -t[2]):
                print('    saw (%5.0f,%5.0f) %4.0f mm wide' % (q[0], q[1], q[2]))
        return 1
    out = {}
    print('  %-4s %-16s %-11s %s' % ('zone', 'position', 'half-width', 'spread'))
    for idx, nm in enumerate(('M3', 'M1', 'M2')):
        xs = [g[idx][0] for g in runs]
        ys = [g[idx][1] for g in runs]
        ws = [g[idx][2] for g in runs]
        mx, my = statistics.median(xs), statistics.median(ys)
        sp = statistics.median([math.dist((x, y), (mx, my))
                                for x, y in zip(xs, ys)])
        half = max(35.0, min(200.0, statistics.median(ws)/2.0))
        print('  %-4s (%5.0f,%5.0f)   %6.0f mm    %5.0f mm%s'
              % (nm, mx, my, half, sp, '  TOO WIDE' if sp > SPREAD_MM else ''))
        if sp <= SPREAD_MM:
            out[nm] = [round(mx), round(my), round(half)]
    if len(out) != 3:
        print('  spreads too wide - not writing')
        return 1
    # CHECK ONLY. The coordinates are fixed landmarks (see
    # fpms_rover1/zones.py); this reports a mismatch so a moved box or a
    # bad frame is visible, and never rewrites them.
    print('  CHECK ONLY - the zones are fixed landmarks and will not be '
          'rewritten. Compare the numbers above with zones.py.')
    return 0
    f = os.path.expanduser('~/.fpms_zones.json')
    old = json.load(open(f))
    keep = {k: v for k, v in old.items() if k.startswith('_')}
    keep.update(out)
    json.dump(keep, open(f, 'w'), indent=1, sort_keys=True)
    for k in ('M3', 'M1', 'M2'):
        print('  %-3s %-20s was %s' % (k, out[k], old.get(k)))
    print('  standoffs: ' + ', '.join('%s %.0f mm' % (k, 100+120+out[k][2])
                                      for k in ('M3', 'M1', 'M2')))
    return 0


if __name__ == '__main__':
    sys.exit(main())
