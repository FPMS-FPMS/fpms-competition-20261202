#!/usr/bin/env python3
"""Offline test of patch_m2ten (operator 12-03 "for m2, increase no run limit from 5 to 10 minutes"). Real ZoneDispatch.tick + act_sensor_reset, fake clock, no Cortex,
no rover.  usage: test_m2timer.py panel_mission.X.py [panel_lidar.X.js panel_community.X.js]"""
import os, shutil, subprocess, sys, tempfile, threading, types, time as _time, json

FS = sys.argv[1]
ok = True


def check(name, cond, extra=""):
    global ok
    ok &= bool(cond)
    print(("PASS " if cond else "FAIL ") + name, extra if not cond else "")


CLK = {"t": 3_000_000.0}
FAKE_T = types.SimpleNamespace(time=lambda: CLK["t"], sleep=lambda s: CLK.__setitem__("t", CLK["t"] + s),
                               strftime=_time.strftime, monotonic=lambda: CLK["t"], localtime=_time.localtime)
real_start = threading.Thread.start
threading.Thread.start = lambda self: None
ms = {"__name__": "ms_m2ten", "__file__": FS}
exec(compile(open(FS).read(), FS, "exec"), ms)
threading.Thread.start = real_start
tmp = tempfile.mkdtemp()
ms["ZD_STATE"] = os.path.join(tmp, "state.json"); ms["ZD_HOLD_F"] = os.path.join(tmp, "hold")
ms["ZD_SENSOR_LAST_F"] = os.path.join(tmp, "sensor_last.json")
ms["time"] = FAKE_T
ms["_r2_up"] = lambda: True
ms["_r1_cannot"] = lambda pm_=None: (False, "")
STARTS = []


class FakeRun:
    started, rc, stop_t, mode, run, ended = 0.0, None, 0.0, None, False, 0.0
    def running(self): return self.run
    def snapshot(self): return {"mode": self.mode}
    def start(self, mode, by="operator", t_trigger=None):
        STARTS.append((round(CLK["t"]), mode, by)); self.started = CLK["t"]; self.mode = mode; self.rc = 0
        return {"ok": True}
    def armed_this_run(self): return True
    def _add(self, *a): pass


R = ms["RUN"] = FakeRun()
ms["AUTO"].sprays = 0
NODES = {"nodes": []}
sys.modules["cortex_panel_zones"] = types.SimpleNamespace(state=lambda: NODES)
sys.modules.pop("cortex_panel_sdn", None)
z = ms["ZoneDispatch"]()
z.events_t = []
z._ev = lambda t: z.events_t.append(t)
z._r2_boot_watch = lambda: None
z.r2_since = CLK["t"] - 10_000
z.sensor_start = {}
ms["ZD"] = z
reset = ms["act_sensor_reset"]


def zd_for(seconds, dt=1.0):
    for _ in range(int(seconds / dt)):
        CLK["t"] += dt
        z.tick()


def run_ends():
    R.run, R.ended = False, CLK["t"]


z.set_enabled(True)
zd_for(40)
Z2 = {"node": "ZONE2", "zone": 2, "alert": True, "online": True, "age": 1.0}
NODES["nodes"] = [Z2]
zd_for(3)
check("zone 2 alert -> M2 starts", [m for _, m, _ in STARTS] == ["go"], STARTS)
t0 = STARTS[0][0]
check("... the event says the next sensor start is in 10 min", any("in 10 min at the earliest" in e for e in z.events_t), z.events_t[-2:])
check("M2 cooldown right after the start is ~10 min (600 s)", 590 <= z._cooling("go") <= 600, z._cooling("go"))
R.run = True; zd_for(60); run_ends()
zd_for(300 - 60 - 3 + 15)            # 5 min + ~15 s after the start
check("still in alert 5 min after the start -> NO repeat (was: repeat at 5 min)", len(STARTS) == 1, STARTS)
Z2.update(alert=False); zd_for(5); Z2.update(alert=True); zd_for(5)
check("a NEW zone 2 alert at ~5.5 min -> ignored, cooldown says every 10 min", len(STARTS) == 1
      and any("every 10 min" in e for e in z.events_t[-3:]), (STARTS, z.events_t[-3:]))
zd_for(600 - (CLK["t"] - t0) - 20)   # 20 s before the 10 min
check("still nothing 20 s before 10 min", len(STARTS) == 1, STARTS)
zd_for(40)
check("still in alert at 10 min -> M2 REPEATS", len(STARTS) == 2 and 600 <= STARTS[1][0] - t0 <= 625, (STARTS, t0))
check("... repeat event says every 10 min", any("again (every 10 min" in e for e in z.events_t), z.events_t[-3:])
R.run = True; zd_for(40); run_ends()
r = reset({"mission": "M2"})
check("RESET M2 TIMER clears the 10-min timer", r.get("was_s", 0) > 300, r)
zd_for(20)
check("... and M2 starts at once", len(STARTS) == 3, STARTS)
R.run = True; zd_for(30); run_ends()
# M1 (zone 1 hand-over) keeps 5 min
z.sensor_start["m1"] = CLK["t"]
check("M1 sensor cooldown stays 5 min (300 s)", 295 <= z._cooling("m1") <= 300, z._cooling("m1"))
st = z.status if isinstance(getattr(z, "status", None), str) else ""
txt = z._cool_txt()
check("status cooldown text names M2 10 min and M1 5 min", "M2 every 10 min, M1 every 5 min" in txt, txt)
z.set_enabled(False); zd_for(700)
check("sensors OFF -> nothing", len(STARTS) == 3, STARTS)
print("ALL PASS" if ok else "SOME FAILED")
sys.exit(0 if ok else 1)
