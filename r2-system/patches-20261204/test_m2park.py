#!/usr/bin/env python3
"""Offline test of m2_run.park_on_home (its REAL source, exec'd) on a kinematic Rover 2: every turn pivots about a point
15-75 mm AHEAD of the scanner (12-03 TURN CLOSED spread), turn error +-2.5 deg, a straight move = max(asked, 35 mm coast)
x(0.94..1.06) + 0..12 mm. usage: test_m2park.py M2_RUN_PY [N] [seed]"""
import ast, math, random, sys, textwrap, types
sys.path.insert(0, "/home/ubuntu/fpms-staged/r2-nostall/pkg")
from fpms_rover2 import geometry as G
src = open(sys.argv[1]).read(); tree = ast.parse(src)
fn = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "park_on_home"][0]
consts = {}
for n in tree.body:
    if isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Name) and (n.targets[0].id.startswith("PARK_") or n.targets[0].id == "HOME_HEADING_DEG"):
        consts[n.targets[0].id] = eval(compile(ast.Expression(n.value), "c", "eval"))
R = None
class Rover:
    def __init__(s, x, y, h): s.x, s.y, s.h, s.logs, s.n = x, y, h, [], 0
    def rot(s, by):
        d = random.uniform(15, 75)
        cx, cy = s.x + d * math.cos(math.radians(s.h)), s.y + d * math.sin(math.radians(s.h))
        nh = s.h + by + random.uniform(-2.5, 2.5)
        s.x, s.y, s.h = cx - d * math.cos(math.radians(nh)), cy - d * math.sin(math.radians(nh)), nh
        s.n += 1
class Turn:
    def by(self, deg, label="", allow_arc=True, force=False):
        R.rot(deg); return True, None, "ok"
class Drive:
    def __init__(self, chassis, pose, log=None): pass
    def go(self, mm, reverse=False, label="", floor_half_mm=None, **k):
        real = max(mm, 35.0) * random.uniform(0.94, 1.06) + random.uniform(0, 12)
        sg = -1 if reverse else 1
        R.x += sg * real * math.cos(math.radians(R.h)); R.y += sg * real * math.sin(math.radians(R.h)); R.n += 1
        return True, real, "completed"
class Watch:
    def settled(self, chassis, wait_s=1.0):
        return (R.x + random.gauss(0, 2), R.y + random.gauss(0, 2), R.h + random.gauss(0, 0.3))
mot = types.ModuleType("fpms_rover2.motion"); mot.StraightDrive = Drive; sys.modules["fpms_rover2.motion"] = mot
ns = dict(math=math, G=G, log=lambda s: R.logs.append(s), **consts)
exec(textwrap.dedent(ast.get_source_segment(src, fn)), ns)
park = ns["park_on_home"]
random.seed(int(sys.argv[3]) if len(sys.argv) > 3 else 1)
N = int(sys.argv[2]) if len(sys.argv) > 2 else 400
H = G.HOME_XY
today = [(866, 200, 88.8), (896, 177, 88.1), (781, 157, 91.0)]
cases = today + [(H[0] + random.uniform(-110, 110), H[1] + random.uniform(-60, 90), random.uniform(86, 94)) for _ in range(N)]
before, after, moves = [], [], []
for k, (x, y, h) in enumerate(cases):
    R = Rover(x, y, h)
    before.append(math.hypot(x - H[0], y - H[1]))
    park(None, Watch(), Turn(), None, (x, y, h))
    after.append(math.hypot(R.x - H[0], R.y - H[1])); moves.append(R.n)
    if k < 3:
        print("12-04 end %d: (%d, %d) h %.1f, %.0f mm -> %.0f mm, h %.1f, %d moves" % (k + 1, x, y, h, before[-1], after[-1], R.h, R.n))
        for l in R.logs: print("     ", l)
def q(v, p): v = sorted(v); return v[min(len(v) - 1, int(p * len(v)))]
print("HOME %s, %d cases" % (H, len(cases)))
print("before: median %.0f, 90%% %.0f, max %.0f mm, > 60 in %d%%" % (q(before, .5), q(before, .9), max(before), 100 * sum(b > 60 for b in before) / len(before)))
print("after : median %.0f, 90%% %.0f, max %.0f mm, > 60 in %d%%, > 40 in %d%%; moves median %d max %d" % (q(after, .5), q(after, .9), max(after), 100 * sum(a > 60 for a in after) / len(after), 100 * sum(a > 40 for a in after) / len(after), q(moves, .5), max(moves)))
