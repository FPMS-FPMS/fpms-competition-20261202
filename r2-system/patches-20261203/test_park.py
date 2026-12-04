#!/usr/bin/env python3
"""Offline test of m1_simple.park_fix (the method's REAL source, exec'd) on a kinematic Rover 2: turns pivot about a point
d mm AHEAD of the scanner (d random 15-75 per turn = the 12-03 TURN CLOSED spread), turn error +-2.5 deg, straight moves
+-6 % with a 40 mm minimum + coast. usage: test_park.py M1_SIMPLE_PY [N]"""
import ast, math, random, sys, textwrap
sys.path.insert(0, "/home/ubuntu/fpms-staged/r2-nostall/pkg")
from fpms_rover2 import geometry as G
src = open(sys.argv[1]).read()
tree = ast.parse(src)
fn = [n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "park_fix"][0]
code = textwrap.dedent(ast.get_source_segment(src, fn))
consts = {}
for n in tree.body:
    if isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Name) and n.targets[0].id.startswith("PARK_"):
        consts[n.targets[0].id] = eval(compile(ast.Expression(n.value), "c", "eval"))
ns = dict(math=math, G=G, **consts)
exec(code, ns)
park_fix = ns["park_fix"]
H = G.HOME_HEADING_DEG

class Rover:
    def __init__(self, x, y, h):
        self.x, self.y, self.h = x, y, h
        self.dr, self.logs, self.turns, self.moves = False, [], 0, 0
        self.drive = self
    def live(self, settle=0.4):
        return (self.x + random.gauss(0, 2), self.y + random.gauss(0, 2), self.h + random.gauss(0, 0.3))
    def log(self, s): self.logs.append(s)
    def rot(self, target):
        d = random.uniform(15, 75)
        cx, cy = self.x + d * math.cos(math.radians(self.h)), self.y + d * math.sin(math.radians(self.h))
        nh = target + random.uniform(-2.5, 2.5)
        self.x, self.y, self.h = cx - d * math.cos(math.radians(nh)), cy - d * math.sin(math.radians(nh)), nh
        self.turns += 1
    def face(self, b, label):
        self.rot(b); return True
    def go(self, mm, reverse=False, label="", no_wait=False):
        real = max(mm, 40.0) * random.uniform(0.94, 1.06) + random.uniform(0, 12)
        s = -1 if reverse else 1
        self.x += s * real * math.cos(math.radians(self.h)); self.y += s * real * math.sin(math.radians(self.h))
        self.moves += 1
        return True, real, "completed"
def off(r): return math.hypot(r.x - G.HOME_XY[0], r.y - G.HOME_XY[1])

random.seed(int(sys.argv[3]) if len(sys.argv) > 3 else 1)
N = int(sys.argv[2]) if len(sys.argv) > 2 else 400
before, after, turns = [], [], []
cases = [(841, 143, 173.9)] + [(G.HOME_XY[0] + random.uniform(-40, 40), G.HOME_XY[1] + random.uniform(-40, 40),
                                random.choice([random.uniform(150, 200), random.uniform(-20, 30), random.uniform(240, 290)]))
                               for _ in range(N)]
for k, (x, y, h) in enumerate(cases):
    r = Rover(x, y, h)
    r.face(H, "PARK on HOME")                     # the park turn itself
    before.append(off(r))
    park_fix(r, r.live(0.6)) if len(sys.argv) < 5 else park_fix(r, r.live(0.6), G.HOME_XY, "the start")
    after.append(off(r)); turns.append(r.turns - 1 + r.moves)
    if k == 0:
        print("12-03 case: arrived (841, 143) h 173.9 -> after the park turn %.0f mm off -> after PARK FIX %.0f mm, h %.1f"
              % (before[0], after[0], r.h))
        for l in r.logs: print("   ", l)
def q(v, p): v = sorted(v); return v[min(len(v) - 1, int(p * len(v)))]
print("HOME = %s, %d cases" % (G.HOME_XY, len(cases)))
print("after the park turn alone: median %.0f, 90%% %.0f, max %.0f mm, >60 mm in %d%%" % (q(before, .5), q(before, .9), max(before), 100 * sum(b > 60 for b in before) / len(before)))
print("after PARK FIX          : median %.0f, 90%% %.0f, max %.0f mm, >60 mm in %d%%, extra turns+moves median %d max %d" % (q(after, .5), q(after, .9), max(after), 100 * sum(a > 60 for a in after) / len(after), q(turns, .5), max(turns)))
