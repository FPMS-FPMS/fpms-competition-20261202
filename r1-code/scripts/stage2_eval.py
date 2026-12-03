"""Stage 2 offline evaluation: random box placements through the M3 planner.

The planner sees only the box faces visible from HOME (as the real survey does);
each route is then judged against the box's FULL outline with the body rectangle.
"""
import sys, types, math, random, time, json
class _Meta(type):
    def __getattr__(cls, n): return _Dummy
class _Dummy(metaclass=_Meta):
    def __init__(self, *a, **k): pass
    def __call__(self, *a, **k): return _Dummy()
    def __getattr__(self, n): return _Dummy()
for nm in ('rclpy', 'rclpy.node', 'rclpy.qos', 'geometry_msgs', 'geometry_msgs.msg', 'sensor_msgs',
           'sensor_msgs.msg', 'std_msgs', 'std_msgs.msg', 'nav_msgs', 'nav_msgs.msg'):
    m = types.ModuleType(nm); m.__getattr__ = lambda n: _Dummy; sys.modules[nm] = m
sys.path.insert(0, sys.argv[1])
import m3_pursuit as M
M.MAT_SLACK.update(M.ZONE_MAT_SLACK['M3']); M.MAT_SLACK['zone'] = (118.0, 1993.0)
if hasattr(M, 'ZONE_TUNE'): M.TUNE.update(M.ZONE_TUNE['M3'])
ZONES = {'M1': [664, 1956, 73], 'M2': [1123, 1564, 114], 'M3': [118, 1993, 85]}
M1PTS = [(664 + sx * 73, 1956 + sy * 73) for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1))]
HOME = (223.0, 316.0, 90.0); ZXY = (118.0, 1993.0)
L, W = 220.0, 60.0                       # the operator's box footprint

def corners(cx, cy, ang):
    a = math.radians(ang); u = (math.cos(a), math.sin(a)); v = (-math.sin(a), math.cos(a))
    return [(cx + sx * L / 2 * u[0] + sy * W / 2 * v[0], cy + sx * L / 2 * u[1] + sy * W / 2 * v[1])
            for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1))]

def outline(cs, step=10.0, visible_from=None):
    pts = []
    cx = sum(c[0] for c in cs) / 4; cy = sum(c[1] for c in cs) / 4
    for i in range(4):
        a, b = cs[i], cs[(i + 1) % 4]
        mx, my = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
        if visible_from is not None:
            nx, ny = mx - cx, my - cy                    # outward normal (convex)
            if nx * (visible_from[0] - mx) + ny * (visible_from[1] - my) <= 0:
                continue
        n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / step))
        pts += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n + 1)]
    return pts

M2BOX = [(1123 + sx * 114, 1564 + sy * 114) for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1))]  # M2 marker, seen by the LiDAR
def body_air(traj, pts):
    c = M._traj_clear(traj, pts)
    return None if c is None else c - M.sf.ROVER_HALF

def plan(obs_seen):
    pk, why = M.pinned_goal('M3', ZXY, HOME, obs_seen)
    src = 'pinned'
    if pk is None:
        src = 'sweep'; pk = M.pick_reachable_goal(ZXY, HOME, obs_seen)
        if pk is None:
            return None, why
    so, g, yaw, path, w = pk
    return (src, g, path), w

def evaluate(cx, cy, ang):
    cs = corners(cx, cy, ang)
    seen = outline(cs, visible_from=HOME) + outline(M2BOX, 25.0, visible_from=HOME)
    seen_legs = seen
    if hasattr(M, 'add_hidden_depth'):
        scan = M.add_hidden_depth(seen, HOME[:2])
        try:
            seen = scan + M.marker_points(ZONES, 'M3', shrink=M.MARKER_SHRINK)
        except TypeError:
            seen = scan + M.marker_points(ZONES, 'M3')
        seen_legs = scan + M.marker_points(ZONES, 'M3')
    full = outline(cs) + outline(M1PTS) + outline(M2BOX)
    t0 = time.time()
    pk, why = M.pinned_goal('M3', ZXY, HOME, seen)
    src = 'pinned'
    if pk is None:
        src = 'sweep'; pk = M.pick_reachable_goal(ZXY, HOME, seen)
    if hasattr(M, 'plan_legs') and (pk is None or pk[0] > M.NEAR_OK):
        legs, lwhy = M.plan_legs('M3', ZXY, HOME, seen_legs)
        if legs is not None:
            dt = time.time() - t0
            fo = M._obs_np(full); worst = None; arr_all = True; end = None
            for i in range(len(legs) - 1):
                a, b = legs[i], legs[i + 1]
                h = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
                arr, traj, clear, tight = M.simulate([a, b], (a[0], a[1], h), b, seen_legs)
                arr_all = arr_all and arr
                af = body_air(traj, full)
                worst = af if worst is None or (af is not None and af < worst) else worst
                if 0 < i:
                    h_in = math.degrees(math.atan2(a[1] - legs[i-1][1], a[0] - legs[i-1][0]))
                    try:
                        pa = M.pivot_air(a, h_in, fo, h)
                    except TypeError:
                        pa = M.pivot_air(a, h_in, fo)
                    worst = min(worst, pa + 0.0) if worst is not None else pa
                end = traj[-1]
            return {'ok': arr_all and worst is not None and worst >= 30.0, 'src': 'legs%d' % (len(legs) - 1),
                    'goal': legs[-1], 'arrived': arr_all, 'air_seen': None, 'air_full': worst, 'tight': None,
                    'to_m3': math.hypot(end[0] - ZXY[0], end[1] - ZXY[1]), 'dt': dt}
        why = 'legs: %s' % lwhy
    dt = time.time() - t0
    if pk is None:
        return {'ok': False, 'why': 'NO ROUTE: %s' % why, 'dt': dt}
    so, g, yaw, path, w = pk
    arr, traj, clear, tight = M.simulate(path, HOME, g, seen)
    air_full = body_air(traj, full)
    end = traj[-1]
    return {'ok': arr and air_full is not None and air_full >= 50.0, 'src': src, 'goal': g,
            'arrived': arr, 'air_seen': None if clear is None else clear - 145, 'air_full': air_full,
            'tight': tight, 'to_m3': math.hypot(end[0] - ZXY[0], end[1] - ZXY[1]), 'dt': dt}

def placements(n, seed=7):
    rnd = random.Random(seed); out = []
    while len(out) < n:
        cx, cy = rnd.uniform(150, 1150), rnd.uniform(500, 1750)
        ang = rnd.choice((0, 30, 45, 60, 90, 120, 135, 150))
        cs = corners(cx, cy, ang)
        if any(math.hypot(c[0] - HOME[0], c[1] - HOME[1]) < 330 for c in cs): continue   # on the rover
        if any(math.hypot(c[0] - ZXY[0], c[1] - ZXY[1]) < 250 for c in cs): continue     # on M3
        if any(not (0 <= c[0] <= 1300 and 0 <= c[1] <= 1950) for c in cs): continue
        if any(abs(c[0] - 1123) < 180 and abs(c[1] - 1564) < 180 for c in cs): continue  # on M2
        if any(math.hypot(c[0] - 664, c[1] - 1956) < 160 for c in cs): continue        # on M1
        out.append((round(cx), round(cy), ang))
    return out

if __name__ == '__main__':
    n = int(sys.argv[2]) if len(sys.argv) > 2 else 40
    tests = [(225, 1002, 0)] + placements(n)       # first = today's real box (x 115-335, y 972-1032)
    # the operator's stage-2 box: faces seen near x 300, y 1400-1500 (21:34 / 21:38 runs)
    tests += [(410, 1450, 0), (330, 1490, 90), (370, 1480, 60), (360, 1470, 45), (390, 1500, 30)]
    tests += [(360, 1500, 105), (350, 1490, 120), (340, 1500, 135), (330, 1480, 150)]   # long axis leaning LEFT
    rows = []
    for i, (cx, cy, ang) in enumerate(tests):
        r = evaluate(cx, cy, ang); r.update({'box': (cx, cy, ang)}); rows.append(r)
        if r.get('why'):
            print('  %2d box (%4d,%4d) %3d deg: FAIL  %s  (%.0f s)' % (i, cx, cy, ang, r['why'][:70], r['dt']), flush=True)
        else:
            print('  %2d box (%4d,%4d) %3d deg: %s  %-6s air(seen) %4.0f  air(FULL box) %5.0f  tight %4.0f  stop %3.0f mm from M3  (%.0f s)' % (
                i, cx, cy, ang, 'OK  ' if r['ok'] else 'FAIL', r['src'], r['air_seen'] if r.get('air_seen') is not None else -1,
                r['air_full'] if r['air_full'] is not None else -1, r['tight'] or 0, r['to_m3'], r['dt']), flush=True)
    ok = sum(1 for r in rows if r['ok'])
    print('RESULT: %d / %d placements reach M3 with >= 50 mm real air' % (ok, len(rows)))
    json.dump(rows, open(sys.argv[3] if len(sys.argv) > 3 else 'stage2_rows.json', 'w'))
