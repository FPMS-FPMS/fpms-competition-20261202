"""scurve.follow pause-and-resume (2026-10-29): a close object that goes away within
HOLD_S -> the drive carries on to the end; one that stays -> it stops as before.
Simulated rover (no ROS, nothing moves): duty -> mm/s, pose fed straight to follow."""
import math, sys, time, types
sys.modules.setdefault("rclpy", types.ModuleType("rclpy"))
import scurve

class Sim:
    def __init__(s):
        s.x = s.y = s.yaw = 0.0; s.l = s.r = 0; s.t = time.time(); s.n = None
    def duty(s, l, r): s.l, s.r = l, r
    def stop(s): s.l = s.r = 0
    def pump(s, dt):
        time.sleep(dt); now = time.time(); d = now - s.t; s.t = now
        v = (s.l + s.r) / 2.0 * 9.0                     # mm/s per duty unit (duty 22 ~ 200 mm/s)
        s.yaw += (s.r - s.l) * 0.004 * d
        s.x += v * math.cos(s.yaw) * d; s.y += v * math.sin(s.yaw) * d
        P.v = (s.x, s.y, s.yaw, now)

class P:
    v = None
    def __init__(self, node): self.sub = None
scurve._Pose = scurve._Odom = P
node = types.SimpleNamespace(destroy_subscription=lambda sub: None)
path = [(10.0 * i, 0.0) for i in range(41)]           # 400 mm straight
ok_all = True
def check(name, cond, detail=""):
    global ok_all; ok_all &= bool(cond); print(("PASS " if cond else "FAIL ") + name, detail)

def run(block):
    sim = Sim(); sim.pump(0.01); lines = []
    t_start = time.time()
    def safety():
        e = time.time() - t_start
        return "body 36 mm from something at -42 deg" if block(e, sim) else None
    ok, why, done, frame = scurve.follow(sim, node, path, lines.append, safety=safety)
    return ok, why, done, sim, lines

ok, why, done, sim, lines = run(lambda e, s: False)
check("no obstacle: drives the whole path", ok and sim.x > 340, "%.0f mm, %s" % (sim.x, why))
ok, why, done, sim, lines = run(lambda e, s: 0.6 < e < 1.6)
check("1 s blip mid-drive: pauses, then carries on to the end", ok and sim.x > 340 and any("carrying on" in l for l in lines),
      "%.0f mm, %s" % (sim.x, why))
ok, why, done, sim, lines = run(lambda e, s: e > 0.6)
check("thing that stays: stops after the hold, never moves on", (not ok) and "36 mm" in why and sim.x < 250 and any("still there" in l for l in lines),
      "%.0f mm, %s" % (sim.x, why))
check("...and the wheels were stopped while it waited", sim.l == 0 and sim.r == 0)
n = [0]
def flicker(e, s):
    return int(e * 2) % 2 == 1 and e > 0.4     # on/off every 0.5 s: never clear for 1 s straight
ok, why, done, sim, lines = run(flicker)
check("flickering thing (never clear 1 s): does not creep on", (not ok) and sim.x < 250, "%.0f mm, %s" % (sim.x, why))

ok, why, done, sim, lines = run(lambda e, s: 0.6 < e < 1.6 and "SIDE")
# a SIDE object (-90 deg) must NOT pause-and-resume: beside the body it can vanish into the blind band
import scurve as _sc
def run_msg(block, msg):
    sim = Sim(); sim.pump(0.01); lines = []
    t_start = time.time()
    def safety():
        e = time.time() - t_start
        return msg if block(e, sim) else None
    ok, why, done, frame = scurve.follow(sim, node, path, lines.append, safety=safety)
    return ok, why, done, sim, lines
ok, why, done, sim, lines = run_msg(lambda e, s: 0.6 < e < 1.6, "body 50 mm from something at -90 deg")
check("person beside it (-90 deg) going forward: pauses and carries on", ok and any("PAUSED" in l for l in lines), "%.0f mm, %s" % (sim.x, why))
ok, why, done, sim, lines = run_msg(lambda e, s: 0.6 < e < 1.6, "body 50 mm from something at -130 deg")
check("something at the rear corner going forward: stops at once, no resume", (not ok) and not any("PAUSED" in l for l in lines), "%.0f mm, %s" % (sim.x, why))
ok, why, done, sim, lines = run_msg(lambda e, s: 0.6 < e < 1.6, "LiDAR silent (no scan for 1.5 s)")
check("LiDAR silent 1 s: pauses, resumes on fresh scans", ok and sim.x > 340, "%.0f mm, %s" % (sim.x, why))
ok, why, done, sim, lines = run_msg(lambda e, s: e > 0.6, "LiDAR silent (no scan for 1.5 s)")
check("LiDAR stays silent: stops", (not ok) and sim.x < 250, "%.0f mm, %s" % (sim.x, why))
print("ALL PASS" if ok_all else "SOME FAILED"); sys.exit(0 if ok_all else 1)
