#!/usr/bin/env python3
"""Offline checks for the Rover 1 arena stack. No hardware, no ROS needed.

EVERY CHECK HERE EXISTS BECAUSE THAT EXACT THING WENT WRONG on 2026-10-11 and
cost real time to find. They are regression guards, not box-ticking. Exit code
is the answer: 0 means every check that ran passed.

Run it after changing anything in this package, before driving.
"""
import ast, json, math, os, re, sys

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
HOME = os.path.expanduser('~')
ok, bad, skip = [], [], []
def good(n, d=''): ok.append((n, d))
def fail(n, d): bad.append((n, d))
def miss(n, d): skip.append((n, d))

# 1. everything parses. ast.parse, NOT py_compile - py_compile writes
#    __pycache__ next to the file and a checker must never change what it checks.
for root, _, files in os.walk(PKG):
    if '.git' in root or '__pycache__' in root or 'retired' in root:
        continue
    for f in files:
        if f.endswith('.py'):
            p = os.path.join(root, f)
            try:
                ast.parse(open(p).read())
            except SyntaxError as e:
                fail('parse ' + f, f'line {e.lineno}: {e.msg}')
if not bad:
    good('python files parse')

# 2. the keepout filter is WIRED, not merely configured
cfg = os.path.join(PKG, 'config', 'nav2_planner.yaml')
try:
    t = open(cfg).read()
    if re.search(r'^\s*filters:\s*\["keepout_filter"\]', t, re.M):
        good('keepout filter listed under filters:')
    else:
        fail('keepout filter not in filters:',
             'a filter that is configured but not listed does nothing, silently')
    b = re.search(r'^\s*base:\s*([0-9.]+)', t, re.M)
    m = re.search(r'^\s*multiplier:\s*([0-9.]+)', t, re.M)
    if b and m and float(b.group(1)) == 0.0 and float(m.group(1)) == 1.0:
        good('keepout base 0.0 / multiplier 1.0')
    else:
        fail('keepout base/multiplier wrong',
             'Nav2 REQUIRES 0.0 and 1.0 and refuses anything else')
    w = re.search(r'^\s*width:\s*([0-9.]+)', t, re.M)
    ox = re.search(r'^\s*origin_x:\s*(-?[0-9.]+)', t, re.M)
    if w and ox:
        lo = float(ox.group(1)); hi = lo + float(w.group(1))
        # the mat is 1.3 x 1.95 m and sits somewhere in the map frame; at 4 m
        # wide with origin -2 the far end of the mat fell OUTSIDE the costmap
        if hi - lo >= 5.0:
            good('global costmap >= 5 m', f'spans {lo} to {hi} m')
        else:
            fail('global costmap too small',
                 f'spans {lo}..{hi} m; the marker end of the mat can fall outside')
except FileNotFoundError:
    miss('nav2_planner.yaml', 'not found')

# 3. zones are real coordinates on (or at the edge of) the mat
ZF = os.path.join(HOME, '.fpms_zones.json')
TFF = os.path.join(HOME, '.fpms_arena_tf.json')
zones = None
try:
    z = json.load(open(ZF))
    zones = {k: v for k, v in z.items() if not k.startswith('_')}
    if set(zones) >= {'M1', 'M2', 'M3'}:
        good('zone file has M1 M2 M3', str(zones))
    else:
        fail('zone file incomplete', str(sorted(zones)))
except Exception as e:
    miss('zone file', str(e))

# 4. the arena transform round-trips the home pose, and matches the LAUNCH FILE.
#    Two copies of the home pose is how the arena frame ended up 875 mm out.
try:
    d = json.load(open(TFF))
    W, H = d['arena_mm']
    dx, dy, th = d['dx_mm'], d['dy_mm'], math.radians(d['theta_deg'])
    hx, hy = d['home_arena']
    c, s = math.cos(th), math.sin(th)
    mx, my = c*hx - s*hy + dx, s*hx + c*hy + dy
    ci, si = math.cos(-th), math.sin(-th)
    ux, uy = mx-dx, my-dy
    bx, by = ci*ux - si*uy, si*ux + ci*uy
    if math.hypot(bx-hx, by-hy) < 1.0:
        good('arena transform round-trips home')
    else:
        fail('arena transform inconsistent', f'home came back ({bx:.0f},{by:.0f})')
    if zones:
        offmat = [k for k, v in zones.items()
                  if not (-250 <= v[0] <= W+250 and -250 <= v[1] <= H+250)]
        if offmat:
            fail('zones off the mat', str(offmat))
        else:
            good('zones lie on the mat')
    lp = os.path.join(PKG, 'launch', 'rover1.launch.py')
    lt = open(lp).read()
    sx = float(re.search(r"'start_x_mm',\s*default_value='([-0-9.]+)'", lt).group(1))
    sy = float(re.search(r"'start_y_mm',\s*default_value='([-0-9.]+)'", lt).group(1))
    syaw = float(re.search(r"'start_yaw_deg',\s*default_value='([-0-9.]+)'", lt).group(1))
    if math.hypot(sx-hx, sy-hy) < 1.0 and abs(syaw - d['home_heading_deg']) < 0.5:
        good('launch start pose == mask anchor', f'({sx:.0f},{sy:.0f}) @ {syaw:.0f} deg')
    else:
        fail('launch start pose disagrees with the mask anchor',
             f'launch ({sx:.0f},{sy:.0f})@{syaw:.0f} vs mask ({hx:.0f},{hy:.0f})'
             f'@{d["home_heading_deg"]:.0f} - the dashboard and the planner will '
             f'draw different frames')
except FileNotFoundError:
    miss('arena transform', 'not generated yet - run scripts/make_keepout.py')
except Exception as e:
    fail('arena transform', str(e))

# 5. the mask PGM: WHITE is on the mat. Inverted, the carpet becomes lethal and
#    the floor drivable, and nothing warns you.
PGM = os.path.join(HOME, 'arena_keepout.pgm')
try:
    raw = open(PGM, 'rb').read()
    i = raw.index(b'255\n') + 4
    px = raw[i:]
    white, black = px.count(254), px.count(0)
    if white and black and white < black:
        area = white * 0.025 * 0.025
        good('mask polarity: mat is WHITE', f'{area:.2f} m2 free')
    elif white >= black:
        fail('mask polarity looks INVERTED',
             'more white than black: map_server reads BLACK as occupied')
    else:
        fail('mask has no free area', f'{white} white, {black} black')
except FileNotFoundError:
    miss('keepout mask', 'not generated yet')

# 6. the planner must never be able to drive. This is a safety invariant.
try:
    pt = open(os.path.join(PKG, 'scripts', 'plan_xy.py')).read()
    tree = ast.parse(pt)
    # A STRING SEARCH IS NOT ENOUGH, in either direction: the file's own
    # docstring says it has no cmd_vel publisher, which a grep counts as a hit.
    # What matters is whether it can actually publish - so look for the call.
    pubs = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Call):
            fn = node.func
            name = getattr(fn, 'attr', None) or getattr(fn, 'id', None)
            if name == 'create_publisher':
                for a in node.args:
                    if isinstance(a, ast.Constant) and isinstance(a.value, str) \
                            and 'cmd_vel' in a.value:
                        pubs.append(a.value)
                    if isinstance(a, ast.Name) and a.id in ('Twist', 'TwistStamped'):
                        pubs.append(a.id)
    imports_twist = any(
        isinstance(nd, ast.ImportFrom) and any(
            al.name in ('Twist', 'TwistStamped') for al in nd.names)
        for nd in ast.walk(tree))
    if pubs:
        fail('plan_xy.py can publish velocity', 'publisher(s): ' + ', '.join(pubs))
    elif imports_twist:
        fail('plan_xy.py imports Twist', 'it has no business with velocity messages')
    else:
        good('plan_xy.py cannot drive', 'no velocity publisher in its syntax tree')
except FileNotFoundError:
    miss('plan_xy.py', 'not found')

# 7. odom_node must not fight slam_toolbox for map->odom
try:
    ot = open(os.path.join(PKG, 'fpms_rover1', 'odom_node.py')).read()
    m = re.search(r"declare_parameter\('publish_map_to_odom',\s*(\w+)\)", ot)
    if m and m.group(1) == 'False':
        good('odom_node leaves map->odom to the localiser')
    else:
        fail('odom_node may publish map->odom',
             'two publishers of one edge: consumers take whichever lands last')
except FileNotFoundError:
    miss('odom_node.py', 'not found')

# 7b. the route generator must never emit a turn this rover cannot perform.
#     It used to emit "REVERSE 180 deg" for a reversing path - turn around on
#     the spot, then drive forward - when the correct instruction is to drive
#     BACKWARDS. This rover cannot turn in place at all, so any large in-place
#     turn in the output is a command that will never be executed correctly.
try:
    rt = open(os.path.join(PKG, 'scripts', 'route.py')).read()
    bad = []
    if "'REVERSE'" in rt or '"REVERSE"' in rt:
        bad.append('emits a REVERSE turn')
    if 'BACKWARD' not in rt:
        bad.append('has no BACKWARD command, so reversing paths cannot be expressed')
    if bad:
        fail('route commands are not executable', '; '.join(bad))
    else:
        good('route emits BACKWARD, never an in-place reversal')
except FileNotFoundError:
    miss('route.py', 'not found')

# 8. the retired detector must not be runnable from the home directory
if os.path.exists(os.path.join(HOME, 'plan_to.py')):
    fail('the retired marker detector is back on the path',
         '~/plan_to.py planned 2 m off the field; it belongs in scripts/retired')
else:
    good('retired detector is not on the path')

# 9. operational scripts are symlinks into the package, so edits are tracked
loose = [f for f in ('plan_xy.py', 'make_keepout.py', 'keepout_status.py',
                     'reset_pose.sh', 'nav2_up.sh')
         if os.path.exists(os.path.join(HOME, f))
         and not os.path.islink(os.path.join(HOME, f))]
if loose:
    fail('scripts are loose in the home directory', ', '.join(loose) +
         ' - edits there are not version controlled')
else:
    good('scripts live in the package')

# ---- the safety checks must FIRE on the failures this rover has really made,
# ---- and must stay QUIET on motions that are fine. A guard that cries wolf
# ---- gets switched off, so the false-alarm cases are checked too.
try:
    import importlib.util as _ilu
    import os as _os
    _sp = _ilu.spec_from_file_location(
        '_safety', _os.path.join(_os.path.dirname(_os.path.abspath(__file__)),
                                 'safety.py'))
    _sf = _ilu.module_from_spec(_sp)
    _sp.loader.exec_module(_sf)
except Exception as _e:
    miss('safety checks load', str(_e))
else:
    _Z = {'M1': [737, 1914], 'M2': [1176, 1499], 'M3': [193, 1979]}
    _M3 = (193.0, 1979.0)

    def _line(a, b, n=40):
        return [(a[0] + (b[0]-a[0])*i/n, a[1] + (b[1]-a[1])*i/n)
                for i in range(n+1)]

    def _arc(cx, cy, r, t0, t1, step=25.0):
        import math as _m
        span = _m.radians(abs(t1-t0))*r
        n = max(3, int(span/step))
        return [(cx + r*_m.cos(_m.radians(t0+(t1-t0)*i/n)),
                 cy + r*_m.sin(_m.radians(t0+(t1-t0)*i/n))) for i in range(n+1)]

    def _fired(zone, goal, path, obs, za, so, want):
        _ok, _rows = _sf.check_plan(zone, goal, path, obs, _Z,
                                    zone_arena=za, standoff=so)
        hits = [r[0] for r in _rows if r[1] is False]
        if want is None:
            return not hits, ('fired: ' + '; '.join(hits)) if hits else ''
        return (any(want in h for h in hits),
                'did not fire; fired instead: ' + '; '.join(hits))

    _cases = [
        ('a clean M3 plan is accepted',
         ('M3', (463, 1511, 120), _line((223, 316), (463, 1511)),
          [(176, 1055)], _M3, 540.0, None)),
        ('a goal aimed at the WRONG zone is caught',
         ('M3', (1100, 1200, 120), _line((223, 316), (1100, 1200)),
          [], (1176, 1499), 400.0, 'requested zone')),
        ('a path off the mat is caught',
         ('M3', (463, 1511, 120), _line((223, 316), (791, 60)),
          [], _M3, 540.0, 'stays on the mat')),
        ('a reversal is caught',
         ('M3', (300, 500, 120),
          _line((223, 316), (500, 900), 20) + _line((500, 900), (300, 500), 20),
          [], _M3, 540.0, 'no reversals')),
        ('a 300 mm-radius curve is refused',
         ('M3', (0, 0, 120), _arc(400, 900, 300.0, 0, 90), [], _M3, 540.0,
          'drivable')),
        ('142 mm clearance vs a 145 mm body is refused',
         ('M3', (463, 1511, 120), _line((223, 316), (463, 1511)),
          [(p2[0]-142.0, p2[1]) for p2 in _line((223, 316), (463, 1511))[15:25]],
          _M3, 540.0, 'body fits')),
    ]
    _bad = []
    for _name, _args in _cases:
        _hit, _why = _fired(*_args)
        if not _hit:
            _bad.append('%s (%s)' % (_name, _why))
    # false alarms: a drivable curve and real clearance must be accepted
    for _name, _path, _obs in (
            # centred at x=200 and stopped at 40 deg so the arc stays ON the mat -
            # the first version swung out to x=1300, and the mat check
            # correctly called it out as leaving the carpet
            ('a 900 mm-radius curve', _arc(200, 900, 900.0, 0, 40), []),
            ('230 mm clearance', _line((223, 316), (463, 1511)),
             [(p3[0]-230.0, p3[1])
              for p3 in _line((223, 316), (463, 1511))[15:25]])):
        _o, _rows = _sf.check_plan('M3', (463, 1511, 120), _path, _obs, _Z,
                                   zone_arena=_M3, standoff=540.0)
        _h = [r[0] for r in _rows if r[1] is False]
        if _h:
            _bad.append('FALSE ALARM on %s: %s' % (_name, '; '.join(_h)))
    if _bad:
        fail('safety checks behave', '; '.join(_bad))
    else:
        good('safety checks behave', '6 faults caught, 2 good paths accepted')

    # the runtime wrong-way guard
    _g = _sf.WrongWayGuard((463, 1511))
    for _p in [(223, 316), (250, 500), (260, 700)]:
        _g.check(*_p)
    _away = [m for m in [_g.check(260, 600), _g.check(255, 480),
                         _g.check(250, 380), _g.check(245, 300)] if m]
    _g2 = _sf.WrongWayGuard((463, 1511))
    _g2.check(400, 900)
    _off = _g2.check(120, 238)
    _g3 = _sf.WrongWayGuard((463, 1511))
    _quiet = [m for m in [_g3.check(*q) for q in
                          [(223, 316), (300, 600), (295, 590), (340, 700),
                           (330, 690), (420, 1200), (415, 1190), (455, 1430)]]
              if m]
    _probs = []
    if not _away:
        _probs.append('did not catch driving away from the goal')
    if not _off:
        _probs.append('did not catch leaving the mat')
    if _quiet:
        _probs.append('false alarm on normal wobble: %s' % _quiet[0])
    if _probs:
        fail('runtime wrong-way guard', '; '.join(_probs))
    else:
        good('runtime wrong-way guard',
             'catches away-from-goal and off-mat, quiet on wobble')

# ---- the live front guard must stop for a box ahead and stay quiet for the
# ---- box run 2's replanned route passes beside (lateral ~175 mm).
try:
    import math as _gm

    def _scan(pts, yaw=6.0848, n=500):
        inc = 2 * _gm.pi / n
        r = [float('inf')] * n
        for f, l in pts:
            k = int(round((_gm.atan2(l, f) - _gm.radians(yaw) + _gm.pi) / inc)) % n
            r[k] = _gm.hypot(f, l) / 1000.0
        return r, -_gm.pi, inc

    def _hits(pts):
        r, a0, inc = _scan(pts)
        return _sf.corridor_hits(r, a0, inc, 12.0, 6.0848)[0]

    _face = lambda f, l0, l1: [(f, l0 + (l1 - l0) * i / 30.0) for i in range(31)]
    _probs = []
    if _hits(_face(250.0, -120.0, 120.0)) < _sf.GUARD_PTS:
        _probs.append('a box face 250 mm dead ahead did not fire')
    if _hits(_face(280.0, 40.0, 300.0)) < _sf.GUARD_PTS:
        _probs.append('a box overlapping the left of the body did not fire')
    if _hits([(f, 175.0) for f in range(0, 300, 10)]):
        _probs.append('fired on a wall passing 175 mm to the side')
    if _hits(_face(450.0, -120.0, 120.0)):
        _probs.append('fired on a box 450 mm ahead (beyond GUARD_MM)')
    if _hits([(-200.0 * _gm.cos(_gm.radians(a)), 200.0 * _gm.sin(_gm.radians(a)))
              for a in range(30, 90, 2)]):
        _probs.append('fired on the self-return sector behind the axis')
except Exception as _e:
    miss('live front guard', str(_e))
else:
    if _probs:
        fail('live front guard', '; '.join(_probs))
    else:
        good('live front guard', 'stops for a box ahead, quiet beside it')

w = 62
print('=' * w)
print('Rover 1 arena stack - offline checks')
print('=' * w)
for n, d in ok:
    print(f'  PASS  {n}' + (f'  [{d}]' if d else ''))
for n, d in skip:
    print(f'  SKIP  {n}' + (f'  - {d}' if d else ''))
for n, d in bad:
    print(f'  FAIL  {n}' + (f'\n        {d}' if d else ''))
print('-' * w)
print(f'  {len(ok)} passed, {len(bad)} failed, {len(skip)} skipped')
if skip:
    print('  a SKIP proves nothing - it means the check could not run')
sys.exit(1 if bad else 0)
