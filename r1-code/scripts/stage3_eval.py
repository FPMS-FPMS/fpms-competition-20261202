"""Stage 3 offline evaluation (run on the LAPTOP): HOME from the M3 stop.

The rover starts at the M3 stop pose, backs off BACKOFF_MM if a marker is
near, surveys only the box faces visible from there, and plans HOME exactly as
main() does. Every motion is judged against the FULL box + M1 + M2 + M3 with
the body rectangle: the back-off strip, each drive, every in-place turn's
swept body (incl. the first one by M3 and the square-up at HOME).
run on the LAPTOP, never on the rover. usage: python3 stage3_eval.py <dir with m3_pursuit.py + safety.py> [N]
"""
import sys, math, json, time
sys.argv = [sys.argv[0]] + sys.argv[1:]
_src = open(sys.argv[0].replace('stage3_eval.py', 'stage2_eval.py')).read().split("if __name__ == '__main__':")[0]
exec(_src)
ZONES = {'M1': [664, 1956, 73], 'M2': [1123, 1564, 114], 'M3': [118, 1993, 85]}
M3PTS = [(118 + sx * 85, 1993 + sy * 85) for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1))]
HOMEP = M.HOME_XY

def evaluate_home(cx, cy, ang, start):
    cs = corners(cx, cy, ang)
    full = outline(cs) + outline(M1PTS) + outline(M2BOX) + outline(M3PTS)
    fo = M._obs_np(full)
    s1 = start
    back_air = None
    near = min(math.hypot(v[0] - start[0], v[1] - start[1]) for v in ZONES.values())
    # survey from where the rover stopped (as main() does before choosing the back-off)
    seen0 = outline(cs, visible_from=start) + outline(M2BOX, 25.0, visible_from=start)
    scan0 = M.add_hidden_depth(seen0, start[:2])
    obs0 = scan0 + M.marker_points(ZONES, 'HOME', shrink=M.MARKER_SHRINK)
    obs0_legs = scan0 + M.marker_points(ZONES, 'HOME')
    if near < M.BACKOFF_NEAR:
        moves, s1b, bwhy = M.choose_departure(start, 'HOME', HOMEP, obs0, obs0_legs)
        if moves is None:
            return {'ok': False, 'why': 'NO DEPARTURE: ' + bwhy, 'dt': 0.0}
        # judge every departure move against the FULL obstacles
        cur = start; back_air = None
        for k, v in moves:
            if k == 'back':
                a_ = M.backoff_air(cur, v, fo); back_air = a_ if back_air is None else min(back_air, a_)
                hh = math.radians(cur[2]); cur = (cur[0] - v * math.cos(hh), cur[1] - v * math.sin(hh), cur[2])
            else:
                a_ = M.pivot_air(cur[:2], cur[2], fo, v); back_air = a_ if back_air is None else min(back_air, a_)
                cur = (cur[0], cur[1], v)
        s1 = s1b
    # then survey again from the backed-off pose, as main() does with --go
    seen = outline(cs, visible_from=s1) + outline(M2BOX, 25.0, visible_from=s1)
    scan = M.add_hidden_depth(seen, s1[:2])
    obs = scan + M.marker_points(ZONES, 'HOME', shrink=M.MARKER_SHRINK)
    obs_legs = scan + M.marker_points(ZONES, 'HOME')
    t0 = time.time()
    pk, why = M.pinned_goal('HOME', HOMEP, s1, obs)
    if pk is not None:
        ri = M.run_in_target(pk[3], s1)
        if M.pivot_air(s1[:2], s1[2], M._obs_np(obs_legs), ri) < M.turn_air_needed(s1[2], ri):
            pk = None; why = 'smooth run-in turn not clear'
    worst = back_air
    def upd(a):
        nonlocal worst
        worst = a if worst is None or (a is not None and a < worst) else worst
    if pk is not None:
        so, g, yaw, path, w = pk
        arr, traj, clear, tight = M.simulate(path, s1, g, obs)
        upd(body_air(traj, full))
        ri = M.run_in_target(path, s1)
        upd(M.pivot_air(s1[:2], s1[2], fo, ri))
        a, b = traj[-6], traj[-1]
        hin = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
        upd(M.pivot_air(b, hin, fo, M.HOME_FACE))
        return {'ok': arr and worst is not None and worst >= 30.0, 'src': 'smooth', 'arr': arr, 'air': worst,
                'end_err': math.hypot(b[0] - HOMEP[0], b[1] - HOMEP[1]), 'dt': time.time() - t0, 'backed': math.hypot(s1[0]-start[0], s1[1]-start[1])}
    legs, lwhy = M.plan_legs('HOME', HOMEP, s1, obs_legs)
    if legs is None:
        return {'ok': False, 'why': 'NO ROUTE: %s / %s' % (why, lwhy), 'dt': time.time() - t0}
    arr_all = True; hprev = s1[2]
    for i in range(len(legs) - 1):
        a, b = legs[i], legs[i + 1]
        hh = M._hdg(a, b)
        upd(M.pivot_air(a, hprev, fo, hh))
        arr, traj, clear, tight = M.simulate([a, b], (a[0], a[1], hh), b, obs_legs)
        arr_all = arr_all and arr
        upd(body_air(traj, full)); hprev = hh
        end = traj[-1]
    upd(M.pivot_air(legs[-1], hprev, fo, M.HOME_FACE))
    return {'ok': arr_all and worst is not None and worst >= 30.0, 'src': 'legs%d' % (len(legs) - 1), 'arr': arr_all,
            'air': worst, 'end_err': math.hypot(end[0] - HOMEP[0], end[1] - HOMEP[1]), 'dt': time.time() - t0, 'backed': math.hypot(s1[0]-start[0], s1[1]-start[1])}

def m3_end(cx, cy, ang):
    """Where the M3 run (as main() plans it from HOME) would stop for this
    layout: the sim end of the smooth route, or of the last straight leg."""
    cs = corners(cx, cy, ang)
    HOME0 = (223.0, 316.0, 90.0)
    seen = outline(cs, visible_from=HOME0) + outline(M2BOX, 25.0, visible_from=HOME0)
    scan = M.add_hidden_depth(seen, HOME0[:2])
    obs = scan + M.marker_points(ZONES, 'M3', shrink=M.MARKER_SHRINK)
    obs_legs = scan + M.marker_points(ZONES, 'M3')
    pk, why = M.pinned_goal('M3', ZXY, HOME0, obs)
    if pk is None:
        pk = M.pick_reachable_goal(ZXY, HOME0, obs)
    if pk is not None and pk[0] <= M.NEAR_OK:
        arr, traj, clear, tight = M.simulate(pk[3], HOME0, pk[1], obs)
        if not arr: return None
        a, b = traj[-6], traj[-1]
        return (b[0], b[1], math.degrees(math.atan2(b[1] - a[1], b[0] - a[0])))
    legs, lwhy = M.plan_legs('M3', ZXY, HOME0, obs_legs)
    if legs is None:
        if pk is None: return None
        arr, traj, clear, tight = M.simulate(pk[3], HOME0, pk[1], obs)
        a, b = traj[-6], traj[-1]
        return (b[0], b[1], math.degrees(math.atan2(b[1] - a[1], b[0] - a[0])))
    a, b = legs[-2], legs[-1]
    arr, traj, clear, tight = M.simulate([a, b], (a[0], a[1], M._hdg(a, b)), b, obs_legs)
    e = traj[-1]
    return (e[0], e[1], M._hdg(a, b))


if __name__ == '__main__':
    n = int(sys.argv[2]) if len(sys.argv) > 2 else 60
    ROUND_TRIP = '--round-trip' in sys.argv
    starts = [(209.0, 1904.0, 147.0), (233.0, 1880.0, 133.0), (244.0, 1857.0, 122.0)]   # real M3 stops
    tests = [(156, 1002, 0)] + placements(n)       # first = the regular box as it is now (x 61-251)
    rows = []
    for i, (cx, cy, ang) in enumerate(tests):
        st = m3_end(cx, cy, ang) if ROUND_TRIP else starts[i % len(starts)]
        if st is None:
            print('  %3d box (%4d,%4d) %3d: M3 itself has no route - skipped' % (i, cx, cy, ang), flush=True); continue
        st = (round(st[0], 1), round(st[1], 1), round(st[2], 1))
        r = evaluate_home(cx, cy, ang, st); r.update({'box': (cx, cy, ang), 'start': st}); rows.append(r)
        if r.get('why'):
            print('  %3d box (%4d,%4d) %3d from %s: FAIL %s' % (i, cx, cy, ang, st[:2], r['why'][:80]), flush=True)
        else:
            print('  %3d box (%4d,%4d) %3d from %s: %s %-6s air %4.0f  ends %3.0f mm from HOME%s (%.1f s)' % (
                i, cx, cy, ang, st[:2], 'OK  ' if r['ok'] else 'FAIL', r['src'], r['air'], r['end_err'],
                (', backed off %.0f' % r['backed']) if r['backed'] else '', r['dt']), flush=True)
    ok = [r for r in rows if r['ok']]
    print('RESULT: %d / %d HOME trips planned with >= 30 mm real air everywhere' % (len(ok), len(rows)))
    if ok:
        print('  modes %s | min air %.0f | worst end error %.0f mm | max plan %.1f s' % (
            {m: sum(1 for r in ok if r['src'] == m) for m in sorted(set(r['src'] for r in ok))},
            min(r['air'] for r in ok), max(r['end_err'] for r in ok), max(r['dt'] for r in rows)))
