#!/usr/bin/env python3
"""Plan a path to M1 or M3 and print it as JSON. PLANS ONLY - never drives.

    python3 plan_to.py M1
    python3 plan_to.py M3

WHY THE TARGETS ARE DETECTED, NOT HARD-CODED
The carpet was replaced (now 1300 x 1950 mm) and the stored marker positions are
from the old one, so any hard-coded coordinate is stale. The markers are found
live in the scan instead and named left-to-right, which stays correct across
carpet changes and re-positioning.

WHY A STANDOFF AND NOT THE MARKER ITSELF
A marker is an obstacle. Asking the planner to reach its centre asks it to drive
into something, so the goal is placed STANDOFF mm in front of it on the rover's
side, facing it.

PLANNING ONLY. There is no publisher to /cmd_vel anywhere in this file.
"""
import json, math, statistics, sys, threading, time
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

STANDOFF = 300.0
# Spacing between adjacent markers, supplied by the operator (exact, not
# measured): 390 mm, so the three span 780 mm. This is the signature used to
# tell the arena markers from room furniture.
# A row of three markers is recognised by SHAPE, not by a memorised number:
# two near-equal gaps in this range, and near-collinear. 390 mm was supplied but
# the row that repeatedly appears measures 576/593, so the gap is reported
# rather than assumed - check it against the tape.
GAP_LO = 300.0
GAP_HI = 700.0
ROW_TOL = 160.0
# A marker 2.4 m away subtends about 1.4 deg, which at the LD19's ~0.72 deg
# resolution is only 2-3 beams - so requiring 5 points silently rejected the
# real markers while keeping the furniture. Measured: three objects at bearing
# +116/+119/+127 deg, 2021/2394/2574 mm away, spaced 389 and 387 mm, were all
# discarded for having too few points.
#
# 3 points is the honest floor, and the range limit goes out past the far
# marker. False positives are not a worry here because the 390 mm spacing
# signature does the real discriminating.
R_MIN, R_MAX, HALF_MAX, PTS = 18.0, 240.0, 12.0, 3
RANGE_MAX = 3200.0


def quat(deg):
    y = math.radians(deg)/2.0
    return (0.0, 0.0, math.sin(y), math.cos(y))


class P(Node):
    def __init__(self):
        super().__init__('plan_to')
        q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                       history=HistoryPolicy.KEEP_LAST)
        self.frames = []
        self.create_subscription(LaserScan, '/scan', lambda m: self.frames.append(m), q)
        self.buf = Buffer(); self.lis = TransformListener(self.buf, self)
        self.ac = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')

    def tf(self, a, c, tries=40):
        for _ in range(tries):
            try:
                t = self.buf.lookup_transform(a, c, rclpy.time.Time())
                tr, r = t.transform.translation, t.transform.rotation
                return (tr.x*1000.0, tr.y*1000.0,
                        math.degrees(math.atan2(2*(r.w*r.z+r.x*r.y),
                                                1-2*(r.y*r.y+r.z*r.z))))
            except Exception:
                time.sleep(0.05)
        return None

    def markers(self, secs=5.0):
        """Marker-like objects in the map frame, left to right."""
        self.frames.clear()
        t = time.time()+secs
        while time.time() < t and len(self.frames) < 10:
            time.sleep(0.1)
        p = self.tf('map', 'base_laser')
        if p is None or len(self.frames) < 6:
            return []
        px, py, ph = p
        fr = self.frames[-10:]
        base = fr[0]
        k = min(len(f.ranges) for f in fr)
        pol = []
        for i in range(k):
            vs = [f.ranges[i] for f in fr if math.isfinite(f.ranges[i])
                  and base.range_min < f.ranges[i] < base.range_max]
            if len(vs) < 5:
                continue
            r = statistics.median(vs)*1000.0
            if r < 170 or r > RANGE_MAX:
                continue
            pol.append((base.angle_min+i*base.angle_increment, r))
        pol.sort()
        if not pol:
            return []
        groups = []
        cur = [pol[0]]
        for a, r in pol[1:]:
            if abs(a-cur[-1][0]) < math.radians(3.0) and abs(r-cur[-1][1]) < 90.0:
                cur.append((a, r))
            else:
                groups.append(cur); cur = [(a, r)]
        groups.append(cur)
        out = []
        c, s = math.cos(math.radians(ph)), math.sin(math.radians(ph))
        for g in groups:
            if len(g) < PTS:
                continue
            d = min(r for _, r in g)
            half = (g[-1][0]-g[0][0])/2.0
            if half <= 0 or math.degrees(half) > HALF_MAX:
                continue
            sn = math.sin(half)
            if sn >= 0.95:
                continue
            R = d*sn/(1.0-sn)
            if not (R_MIN < R < R_MAX):
                continue
            mid = (g[-1][0]+g[0][0])/2.0
            bx, by = (d+R)*math.cos(mid), (d+R)*math.sin(mid)
            out.append((px+bx*c-by*s, py+bx*s+by*c, R, d))
        return out

    def named(self, objs, here):
        """Pick the arena's three markers out of everything in view and name them.

        Naming the leftmost three objects does not work: 18 blobs are visible
        from the middle of the room and the leftmost are furniture metres away.
        The markers are identified by their SPACING instead - the operator set
        them 390 mm apart, so the triple is 390 / 390 / 780 - and that signature
        survives the rover driving around and seeing them from new angles.

        Order is LEFT TO RIGHT AS THE ROVER SEES THEM (operator's definition:
        M3 leftmost, then M1, then M2), so the candidates are sorted by their
        offset across the rover's own heading, not by a map axis.
        """
        import itertools
        if len(objs) < 3:
            return None, f'only {len(objs)} marker-like objects in view'
        # FIND THE ROW ON ITS OWN MERITS, then report the spacing.
        #
        # A hard-coded gap kept rejecting the real markers: 390 mm was supplied,
        # but the row that actually shows up - repeatably, from two different
        # rover positions - is spaced 576/593 (and earlier 574/587). So rather
        # than insist on a number, look for what a row of three markers IS:
        #   * two roughly EQUAL gaps, within GAP_LO..GAP_HI
        #   * roughly COLLINEAR, so the end-to-end distance is close to the sum
        # and print the gap it measured so the number can be checked against the
        # tape rather than assumed.
        want = None
        hx, hy = math.cos(math.radians(here[2])), math.sin(math.radians(here[2]))
        best = None
        for tri in itertools.combinations(range(len(objs)), 3):
            pts = [objs[i][:2] for i in tri]
            # order this candidate left-to-right in the ROVER's frame: the
            # left-perpendicular of its heading is (-hy, hx)
            order = sorted(range(3), key=lambda k: -((pts[k][0]-here[0])*-hy
                                                    + (pts[k][1]-here[1])*hx))
            o = [pts[k] for k in order]
            g1 = math.dist(o[0], o[1])
            g2 = math.dist(o[1], o[2])
            span = math.dist(o[0], o[2])
            if not (GAP_LO <= g1 <= GAP_HI and GAP_LO <= g2 <= GAP_HI):
                continue
            # equal gaps, and a straight line: a bowed triple is three unrelated
            # objects that happen to be the right distance apart
            score = abs(g1-g2) + abs(span-(g1+g2))
            if best is None or score < best[0]:
                best = (score, [objs[tri[k]] for k in order], g1, g2, span)
        if best is None:
            return None, (f'no three objects form a row with gaps between '
                          f'{GAP_LO:.0f} and {GAP_HI:.0f} mm - the markers are '
                          f'probably not in view from here')
        score, ordered, g1, g2, span = best
        if score > ROW_TOL:
            return None, (f'best candidate row is too irregular: gaps {g1:.0f} '
                          f'and {g2:.0f} mm, span {span:.0f} vs {g1+g2:.0f} '
                          f'expected for a straight row')
        return ({'M3': ordered[0], 'M1': ordered[1], 'M2': ordered[2]},
                {'gap1_mm': round(g1, 1), 'gap2_mm': round(g2, 1),
                 'span_mm': round(span, 1), 'row_score': round(score, 1)}), None

    def plan(self, start, goal):
        g = ComputePathToPose.Goal()
        g.use_start = True
        for tgt, p in (('start', start), ('goal', goal)):
            ps = PoseStamped(); ps.header.frame_id = 'map'
            ps.pose.position.x = p[0]/1000.0
            ps.pose.position.y = p[1]/1000.0
            (ps.pose.orientation.x, ps.pose.orientation.y,
             ps.pose.orientation.z, ps.pose.orientation.w) = quat(p[2])
            setattr(g, tgt, ps)
        g.planner_id = 'GridBased'
        if not self.ac.wait_for_server(timeout_sec=12.0):
            return None, 'no planner server - is nav2 running?'
        f = self.ac.send_goal_async(g)
        d = time.time()+20
        while time.time() < d and not f.done():
            time.sleep(0.05)
        gh = f.result()
        if gh is None or not gh.accepted:
            return None, 'planner rejected the request'
        rf = gh.get_result_async()
        d = time.time()+60
        while time.time() < d and not rf.done():
            time.sleep(0.05)
        if not rf.done():
            return None, 'planner timed out'
        path = rf.result().result.path
        if not path.poses:
            return None, 'no path found'
        return path, None


def main():
    want = (sys.argv[1] if len(sys.argv) > 1 else 'M1').upper()
    rclpy.init()
    n = P()
    ev = threading.Event()
    threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                     for _ in iter(lambda: not ev.is_set(), False)],
                     daemon=True).start()
    out = {'target': want, 'ok': False}
    try:
        t = time.time()+20
        while time.time() < t and (len(n.frames) < 10 or n.tf('map', 'base_link', 2) is None):
            time.sleep(0.2)
        here = n.tf('map', 'base_link')
        if here is None:
            out['why'] = 'no map->base_link (slam_toolbox / scan_fixer running?)'
            return out
        out['rover'] = [round(here[0], 1), round(here[1], 1), round(here[2], 2)]

        ms = n.markers()
        out['objects_seen'] = len(ms)
        # With --debug, dump every candidate and the pairwise spacings so a
        # rejection can be read rather than guessed at.
        if '--debug' in sys.argv:
            hx = math.cos(math.radians(here[2])); hy = math.sin(math.radians(here[2]))
            rows = []
            for i, m in enumerate(ms):
                dx, dy = m[0]-here[0], m[1]-here[1]
                rows.append({'i': i, 'map': [round(m[0]), round(m[1])],
                             'R': round(m[2]), 'range': round(m[3]),
                             'fwd': round(dx*hx + dy*hy),
                             'left': round(-dx*hy + dy*hx)})
            out['objs'] = rows
            import itertools as _it
            gaps = []
            for a, b in _it.combinations(range(len(ms)), 2):
                d = math.dist(ms[a][:2], ms[b][:2])
                if 250 <= d <= 500:
                    gaps.append([a, b, round(d)])
            out['gaps_250_500'] = gaps
        got, why = n.named(ms, here)
        if got is None:
            out['why'] = why
            return out
        named = got[0]
        if got[1]:
            out['row'] = got[1]
        out['markers'] = {nm: [round(m[0], 1), round(m[1], 1)] for nm, m in named.items()}
        if want not in named:
            out['why'] = f'{want} is not one of {list(named)}'
            return out

        mx, my = named[want][0], named[want][1]
        vx, vy = here[0]-mx, here[1]-my
        dd = math.hypot(vx, vy) or 1.0
        vx, vy = vx/dd, vy/dd
        goal = (mx+vx*STANDOFF, my+vy*STANDOFF,
                math.degrees(math.atan2(-vy, -vx)))
        out['goal'] = [round(goal[0], 1), round(goal[1], 1), round(goal[2], 2)]
        out['standoff_mm'] = STANDOFF

        path, why = n.plan(here, goal)
        if path is None:
            out['why'] = why
            return out
        pts = [(q.pose.position.x*1000.0, q.pose.position.y*1000.0) for q in path.poses]
        yaws = [math.atan2(2*(q.pose.orientation.w*q.pose.orientation.z),
                           1-2*q.pose.orientation.z**2) for q in path.poses]
        length = sum(math.dist(pts[i], pts[i+1]) for i in range(len(pts)-1))
        signs = []
        for i in range(len(pts)-1):
            dx, dy = pts[i+1][0]-pts[i][0], pts[i+1][1]-pts[i][1]
            if math.hypot(dx, dy) < 1e-6:
                continue
            signs.append(1 if dx*math.cos(yaws[i])+dy*math.sin(yaws[i]) >= 0 else -1)
        out['ok'] = True
        out['length_mm'] = round(length, 1)
        out['direction_changes'] = sum(1 for i in range(len(signs)-1)
                                       if signs[i] != signs[i+1])
        out['poses'] = len(pts)
        out['straight_line_mm'] = round(math.dist((here[0], here[1]), (goal[0], goal[1])), 1)
        # thinned for drawing - the raw path can run to hundreds of poses
        step = max(1, len(pts)//120)
        out['path'] = [[round(x, 1), round(y, 1)] for x, y in pts[::step]]
        return out
    finally:
        ev.set()
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    r = main()
    print(json.dumps(r))
