# offline: drive face_forward_right with a fake turn (real-ish: each turn lands 0-3 deg off, wraps like StrongTurn.by)
import importlib.util, sys, types, random, math
sys.path.insert(0, ".")
src = open("m2_run.py").read()
a = src.index("HOME_NEAR_MM = 100.0"); b = src.index("def _live_heading(")
def norm(x):
    x = math.fmod(x + 180.0, 360.0)
    return x + 360.0 - 180.0 if x <= 0 else x - 180.0
G = types.SimpleNamespace(diff_deg=lambda t, c: norm(t - c), norm_deg=norm)
logs = []
ns = {"G": G, "HOME_HEADING_DEG": 90.0, "log": logs.append}
exec(src[a:b], ns)
class FakeTurn:
    def __init__(s, h): s.h = h; s.moves = []
    def by(s, deg, label, tol=1.5, force=False, allow_arc=True):
        rem = norm(deg)                          # StrongTurn.by wraps: this is what it would really do
        err = random.uniform(-2.5, 2.5) if abs(rem) > 20 else random.uniform(-0.8, 0.8)
        s.h = norm(s.h + rem + err); s.moves.append(round(rem + err, 1)); return True, s.h, "ok"
random.seed(4)
for start in (123.5, -127.5, 85.0, 70.0, 91.0, 180.0, 60.0):
    logs.clear(); t = FakeTurn(start)
    end = ns["face_forward_right"](t, lambda: t.h, "AT HOME")
    print("start %+7.1f -> end %+6.1f | turns %s | all right except trims <=10: %s" % (
        start, end, t.moves, all(m < 0 or m <= 10.5 for m in t.moves)))
