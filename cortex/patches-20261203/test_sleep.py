#!/usr/bin/env python3
"""Offline test of patch_sleep (Cortex side of Rover 2 DOZE / DEEP SLEEP / WAKE): fake _ssh, no rover.
usage: test_sleep.py panel_mission.X.py"""
import sys, threading, types
FS = sys.argv[1]; ok = True
def check(name, cond, extra=""):
    global ok; ok &= bool(cond); print(("PASS " if cond else "FAIL ") + name, extra if not cond else "")
started = []
real = threading.Thread.start
threading.Thread.start = lambda self: started.append(self.name)
ms = {"__name__": "ms_sleep", "__file__": FS}
exec(compile(open(FS).read(), FS, "exec"), ms)
threading.Thread.start = real
check("the sleep poll thread is started at load", "r2-sleep-poll" in started, started)
ROVER = {"state": None, "calls": []}
def fake_ssh(cmd, secs=20, mux=False):
    ROVER["calls"].append(cmd)
    if cmd.startswith("sudo -n /usr/local/bin/fpms-sleep "):
        mode = cmd.split()[-1]
        if mode in ("doze", "deep"): ROVER["state"] = "%s 1796340000" % mode
        else: ROVER["state"] = None
        return 0, "%s: done\n" % mode, ""
    if cmd.startswith("cat /run/fpms-sleep/state"):
        return 0, (ROVER["state"] or "awake") + "\n", ""
    return 1, "", "unexpected"
ms["_ssh"] = fake_ssh; ms["_r2_up"] = lambda: True
class R:  # fake RUN
    run = False
    def running(self): return self.run
REAL_RUN = ms["RUN"]
ms["RUN"] = R()
act = ms["actions"]()["sleep"]
r = act({"mode": "doze"})
check("DOZE -> fpms-sleep doze on the rover, state doze", r["ok"] and ms["_R2S"]["state"] == "doze" and ms["_R2S"]["since"] == 1796340000.0, (r, ms["_R2S"]))
check("... the poll reads /run/fpms-sleep/state over the mux link", any(c.startswith("cat /run/fpms-sleep/state") for c in ROVER["calls"]))
r = act({"mode": "deep"}); check("DEEP SLEEP -> state deep", r["ok"] and ms["_R2S"]["state"] == "deep", r)
r = act({"mode": "wake"}); check("WAKE -> state awake", r["ok"] and ms["_R2S"]["state"] == "awake", r)
ms["RUN"].run = True
n = len(ROVER["calls"]); r = act({"mode": "doze"})
check("DOZE refused while a mission runs (nothing sent)", not r["ok"] and len(ROVER["calls"]) == n, r)
r = act({"mode": "wake"}); check("WAKE allowed during a run", r["ok"], r)
r = act({"mode": "nap"}); check("unknown mode refused", not r["ok"], r)
ms["_r2_up"] = lambda: False; ms["_R2S"]["at"] = 0
check("Rover 2 down -> sleep state unknown (None)", ms["_r2_sleep_poll"]() is None and ms["_R2S"]["state"] is None)
ms["RUN"] = REAL_RUN
st = ms["state"]()
check("state() carries sleep {state, since, detail}", set(st.get("sleep", {})) == {"state", "since", "detail"}, st.get("sleep"))
print("ALL PASS" if ok else "SOME FAILED"); sys.exit(0 if ok else 1)
