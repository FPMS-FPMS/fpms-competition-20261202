"""M1 ending on absolute HOME: redrive decision + live-heading square. Fakes, nothing moves."""
import importlib.util, math, sys, types
spec = importlib.util.spec_from_file_location("m1", "m1_run.py"); M = importlib.util.module_from_spec(spec); spec.loader.exec_module(M)
import scurve
from fpms_rover2 import geometry as G
ok_all = True
def check(n, c, d=""):
    global ok_all; ok_all &= bool(c); print(("PASS " if c else "FAIL ") + n, d)
HX, HY = G.HOME_XY; CX, CY = M.R2_TO_CARPET
def run(x, y, h, turn_ok=True, follow_ok=True):
    st = {"x": x, "y": y, "h": h}; ev = []
    M.live_pose = lambda *a, **k: ((st["x"] + CX, st["y"] + CY, st["h"]), "fake")
    def by(d, why):
        ev.append(("turn", round(d, 1))); st["h"] = G.norm_deg(st["h"] + d) if turn_ok else st["h"]
        return turn_ok, None, "refused"
    def follow(ch, node, path, log, reverse=False, safety=None, frame=None):
        p = list(reversed(path)) if reverse else path
        ev.append(("follow", reverse, frame, round(math.hypot(p[-1][0] - HX, p[-1][1] - HY), 1), round(math.hypot(p[0][0] - st["x"], p[0][1] - st["y"]), 1)))
        if follow_ok:
            st["x"], st["y"] = HX + 5, HY + 5
        return follow_ok, "end of path" if follow_ok else "BLOCKED", 80.0, frame
    scurve.follow = follow
    out = []
    r = M.finish_on_home(None, None, types.SimpleNamespace(by=by), out.append, lambda: None, lambda: None)
    return r, ev, st
r, ev, st = run(HX + 20, HY + 10, 90.5)
check("20 mm off, square: no driving, no turning", r and ev == [], ev)
r, ev, st = run(HX + 30, HY - 10, 95.4)
check("32 mm off, +5.4 deg: squares up only, to true forward", r and [e[0] for e in ev] == ["turn"] and abs(G.diff_deg(90, st["h"])) < 1.5, ev)
r, ev, st = run(HX, HY + 84, 90.0)
fw = [e for e in ev if e[0] == "follow"]
check("84 mm in front of HOME, facing forward: reverses straight onto it", r and fw and fw[0][1] is True and fw[0][3] == 0.0 and fw[0][4] < 1 and abs(G.diff_deg(90, st["h"])) < 1.5, ev)
r, ev, st = run(HX, HY - 84, 90.0)
fw = [e for e in ev if e[0] == "follow"]
check("84 mm behind HOME, facing forward: drives forward onto it", r and fw and fw[0][1] is False and fw[0][3] == 0.0, ev)
r, ev, st = run(HX - 84, HY, 90.0)
check("84 mm beside HOME: no big pivots, it only squares up", r and not [e for e in ev if e[0] == "follow"] and abs(G.diff_deg(90, st["h"])) < 1.5, ev)
r, ev, st = run(HX, HY + 84, 90.0, follow_ok=False)
check("blocked on the way onto HOME: reports not home", not r, ev)
r, ev, st = run(HX + 5, HY, 100.0, turn_ok=False)
check("turn refused: reports not home", not r, ev)
M.live_pose = lambda *a, **k: (None, "no fix")
check("no live pose: reports it cannot confirm", M.finish_on_home(None, None, None, lambda *a: None, None, None) is False)
# the way back bends onto real HOME
path = [(10.0 * i, 0.0) for i in range(131)]
th = math.radians(114.0); f = (HX + 84.0, HY - 20.0, th)
b = M.path_to_home(path, f)
def to_arena(p):
    return (f[0] + p[0] * math.cos(th) - p[1] * math.sin(th), f[1] + p[0] * math.sin(th) + p[1] * math.cos(th))
e0 = to_arena(b[0])
check("run started 86 mm off: the path now ends exactly on HOME", math.hypot(e0[0] - HX, e0[1] - HY) < 0.01, e0)
check("the far end (M1 side) is exactly as driven", b[-1] == path[-1] and b[60] == path[60])
steps = [math.hypot(b[i + 1][0] - b[i][0], b[i + 1][1] - b[i][1]) for i in range(130)]
dirs = [math.atan2(b[i + 1][1] - b[i][1], b[i + 1][0] - b[i][0]) for i in range(130)]
kink = max(abs(math.degrees(dirs[i + 1] - dirs[i])) for i in range(129))
check("smooth: no kink, no gaps", max(steps) < 12 and kink < 3.0, "max step %.1f, kink %.2f deg" % (max(steps), kink))
check("started on HOME: path unchanged", all(math.hypot(p[0] - q[0], p[1] - q[1]) < 1e-6 for p, q in zip(M.path_to_home(path, (HX, HY, th)), path)))
check("started 400 mm off: too far, keeps the run's own start", M.path_to_home(path, (HX + 400, HY, th)) == path)
print("ALL PASS" if ok_all else "SOME FAILED"); sys.exit(0 if ok_all else 1)
