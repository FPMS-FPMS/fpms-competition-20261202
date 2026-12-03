"""M1 re-plan, no ROS: an obstacle the HOME scan only half saw. plan_aim must turn further once the
remembered blocker points are added, and the room->scanner transform must put them back where they were."""
import math, os, sys
sys.path.insert(0, os.path.expanduser("~/fpms_rover2/scripts")); sys.path.insert(0, os.path.expanduser("~/fpms_rover2"))
import scurve
ok_all = True
def check(n, c, d=""):
    global ok_all; ok_all &= bool(c); print(("PASS " if c else "FAIL ") + n, d)
D, b = 1660.0, 15.0                      # M1 ~15 deg left, 1.66 m, as at 20:52
seen = [(600 + 4 * i, -160 + 2 * i) for i in range(30)]        # the box face HOME saw (right of the line)
sc, why = scurve.plan_aim(seen, b, D, 250.0)
check("plan from HOME only", sc is not None, why if sc is None else "face %+.1f clear %.0f" % (sc["face"], sc["clear"] or -1))
# the part HOME could not see: sticks out towards the line near 450 mm along it
th = math.radians(sc["face"])
hidden = [(400 * math.cos(th) + 60 * math.cos(th - math.pi / 2) + 3 * k, 400 * math.sin(th) + 60 * math.sin(th - math.pi / 2)) for k in range(8)]
sc2, why2 = scurve.plan_aim(seen + hidden, b, D, 250.0)
check("re-plan with the blocker: turns further left (or refuses)", sc2 is None or sc2["face"] > sc["face"],
      why2 if sc2 is None else "face %+.1f (was %+.1f) clear %.0f" % (sc2["face"], sc["face"], sc2["clear"] or -1))
if sc2 is not None:
    check("re-plan clears every point by CLEAR_MM", (sc2["clear"] or 9e9) >= scurve.CLEAR_MM - 1)
# room <-> scanner frame round trip (the transforms used in m1_run)
px, py, ph = 842.0, 157.0, 91.0
pt_local = (500.0, -120.0)
h = math.radians(ph)
wx, wy = px + pt_local[0] * math.cos(h) - pt_local[1] * math.sin(h), py + pt_local[0] * math.sin(h) + pt_local[1] * math.cos(h)
c_, s_ = math.cos(math.radians(-ph)), math.sin(math.radians(-ph))
back = ((wx - px) * c_ - (wy - py) * s_, (wx - px) * s_ + (wy - py) * c_)
check("room -> scanner frame puts the point back", math.hypot(back[0] - pt_local[0], back[1] - pt_local[1]) < 0.01, str(back))
print("ALL PASS" if ok_all else "SOME FAILED"); sys.exit(0 if ok_all else 1)
