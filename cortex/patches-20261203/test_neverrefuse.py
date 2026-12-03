#!/usr/bin/env python3
"""Offline test of patch_neverrefuse (operator 12-03 "it should never refuse"). Real ZoneDispatch.tick + act_sensor_reset, fake clock, no Cortex,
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
ms = {"__name__": "ms_nr", "__file__": FS}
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
ms["AUTO"].sprays = 3                                  # tank count used up (the 16:00 case)
Z2 = {"node": "ZONE2", "zone": 2, "alert": True, "online": True, "age": 1.0}
NODES["nodes"] = [Z2]
zd_for(3)
check("zone 2 alert at 3 of 3 -> M2 starts (never refuse)", [m for _, m, _ in STARTS] == ["go"], STARTS)
R.run = True; zd_for(60); run_ends(); ms["AUTO"].sprays = 4
zd_for(120)
check("still in alert 3 min after the start -> no repeat yet (5-min rule kept)", len(STARTS) == 1, STARTS)
zd_for(130)
check("still in alert at 4 of 3, 5 min after the last start -> M2 REPEATS (was: NOT repeated, tank used up)",
      len(STARTS) == 2, (STARTS, z.events_t[-3:]))
check("... no 'NOT repeated' / 'used up' refusal logged", not any("NOT repeated" in e or "repeat dropped" in e for e in z.events_t),
      [e for e in z.events_t if "used up" in e])
R.run = True; zd_for(40); run_ends(); ms["AUTO"].sprays = 5
zd_for(300)
check("and again 5 min later at 5 of 3 (no limit)", len(STARTS) == 3, STARTS)
r = reset({"mission": "M2"})
check("RESET M2 TIMER at 5 of 3 says it starts (no 'used up')", "IN ALERT" in r.get("detail", "") and "used up" not in r.get("detail", ""), r)
zd_for(20)
check("... and M2 starts", len(STARTS) == 4, STARTS)
R.run = True; zd_for(30); run_ends()
z.set_enabled(False); zd_for(400)
check("sensors OFF -> nothing (the operator's switch still rules)", len(STARTS) == 4, STARTS)
z.set_enabled(True)
Z2.update(online=False, age=65.0); zd_for(400)
check("offline node -> nothing (offline = no alert kept)", len(STARTS) == 4, STARTS)
print("ALL PASS" if ok else "SOME FAILED")
sys.exit(0 if ok else 1)
