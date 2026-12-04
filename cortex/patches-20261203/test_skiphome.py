#!/usr/bin/env python3
"""Offline test of the 2026-12-03 "skip the stop at HOME" patch to panel_map (operator: after M1, when near HOME go
straight into the water refill). Real _mission / _drive / _refill_run / _water_auto code, everything external mocked.
No Cortex, no rovers. usage: test_skiphome.py panel_map.py"""
import sys, threading, types

F = sys.argv[1]
threading.Thread.start = lambda self: None
ns = {"__name__": "pm_skip", "__file__": F}
exec(compile(open(F).read(), F, "exec"), ns)
ok = True


def check(name, cond, extra=""):
    global ok
    ok &= bool(cond)
    print(("PASS " if cond else "FAIL ") + name, extra)


class Stop(Exception):
    pass


CLK = {"t": 1_000_000.0}
real_time = ns["time"]
ns["time"] = types.SimpleNamespace(time=lambda: CLK["t"], sleep=lambda s: None, strftime=real_time.strftime)
LOG, DRIVES, LEGS = [], [], []
ns["_dlog"] = lambda m: LOG.append(m)
for k in ("_wc_load", "_wc_save", "_spk_send", "_mission_announce", "_record_trial_later", "_at_marker",
          "_resolve_now", "_save_leg", "_zone_mark"):
    ns[k] = lambda *a, **k: None
ns["_zserves_load"] = lambda: {}
ns["_r1_water"] = lambda: None
ns["_refill_ready"] = lambda: (False, "test: the readiness run must not be needed")
sys.modules["cortex_panel_zones"] = types.SimpleNamespace(state=lambda: {"nodes": []})


def fake_act_drive(p):
    DRIVES.append(dict(p))
    t = p.get("target")
    return {"ok": True, "target": t, "final": "MARKER M1 REACHED 300 mm" if t != "HOME" else "HOME: final pose ..."}


REAL_ACT_DRIVE = ns["act_drive"]
ns["act_drive"] = fake_act_drive
W, D, A = ns["_WC"], ns["_DISPATCH"], ns["_AUTO"]


def reset(due=True, auto=True, queue=()):
    DRIVES[:], LOG[:] = [], []
    W.update(sprays=1 if due else 0, due_now=bool(due), fails=0, last_try=0.0, last_check=0.0, ready_tries=0,
             hold=False, manual_pending=False, loaded=True, near_home_t=0.0, home_ok_t=0.0)
    D.update(state="idle", busy=False, queue=list(queue))
    A["on"] = auto


def home_call():
    h = [d for d in DRIVES if d.get("target") == "HOME"]
    return h[0] if h else None


# ---- 1. which HOME leg gets --then-refill ----
reset()
ns["_mission"]("M1", "BUTTON")
h = home_call()
check("M1, refill due, AUTO on, queue empty: HOME leg gets then_refill", h and h.get("then_refill") is True, h)
check("... near_home_t set when that HOME leg is ok", W.get("near_home_t") == CLK["t"], W.get("near_home_t"))
check("... the log says it goes straight into the refill", any("straight into the water refill" in l for l in LOG))
reset()
ns["_mission"]("M3", "BUTTON")
h = home_call()
check("M3 (not M1): no then_refill", h and not h.get("then_refill"), h)
check("... near_home_t stays 0", not W.get("near_home_t"), W.get("near_home_t"))
reset(due=False)
ns["_mission"]("M1", "BUTTON")
h = home_call()
check("M1, refill NOT due: no then_refill", h and not h.get("then_refill"), h)
ns["SKIP_HOME_STOP"] = False
reset()
ns["_mission"]("M1", "BUTTON")
h = home_call()
check("SKIP_HOME_STOP False: no then_refill (the old way)", h and not h.get("then_refill"), h)
ns["SKIP_HOME_STOP"] = True
reset(queue=["M3"])
ns["QUEUE_VIA_HOME"] = True                       # the queue waits until HOME -> the queued run goes before the refill
ns["_mission"]("M1", "BUTTON")
h = home_call()
check("M1 with a queued mission (goes before the refill): no then_refill", h and not h.get("then_refill"), h)

# ---- 2. the HOME command ----
CMDS = []
ns["_run_leg"] = lambda cmd, timeout: (CMDS.append(cmd), types.SimpleNamespace(
    returncode=0, stdout="  HOME: final pose (187, 229) hdg 63.0 = +1 mm x, -16 mm y, -27.0 deg from HOME (186, 245, 90)\n",
    stderr=""))[1]
ns["_drive"]({"target": "HOME", "then_refill": True})
check("_drive HOME then_refill: command has --then-refill", CMDS and CMDS[-1].endswith("HOME --go --then-refill"), CMDS[-1:])
ns["_drive"]({"target": "HOME"})
check("_drive HOME plain: command unchanged", CMDS[-1].endswith("HOME --go"), CMDS[-1:])

# ---- 3. the refill command ----
CMDS[:] = []
ns["_run_leg"] = lambda cmd, timeout: (CMDS.append(cmd), types.SimpleNamespace(
    returncode=0, stdout='{"ok": true, "detail": "test refill"}\n', stderr=""))[1]


def refill(manual=False):
    try:
        ns["_refill_run"](manual=manual, announced=True)
    except Exception as e:                            # noqa: BLE001 - only the command matters here
        LOG.append("refill_run raised %r" % e)
    return CMDS[-1] if CMDS else ""


reset(); W["near_home_t"] = CLK["t"] - 2
c = refill()
check("refill 2 s after a then_refill HOME: --near-home", "water_refill_r1.py --go --near-home 2>&1" in c, c[-120:])
check("... near_home_t cleared (one refill per HOME leg)", W.get("near_home_t") == 0.0, W.get("near_home_t"))
c = refill()
check("the next refill: no --near-home", "--near-home" not in c and "water_refill_r1.py --go 2>&1" in c, c[-90:])
reset(); W["near_home_t"] = CLK["t"] - 61
c = refill()
check("stale (61 s): no --near-home", "--near-home" not in c, c[-90:])
reset(); W["near_home_t"] = CLK["t"] - 2
c = refill(manual=True)
check("a MANUAL refill never gets --near-home", "--near-home" not in c and "FPMS_REFILL_MANUAL=1" in c, c[:60])
check("REFILL_CMD itself unchanged", ns["REFILL_CMD"].endswith("water_refill_r1.py --go 2>&1 | tee ~/refill_last_run.log"))


# ---- 4. the AUTO-refill grace ----
class Ticks:
    def __init__(self, n): self.n = n
    def wait(self, *a):
        self.n -= 1
        if self.n < 0:
            raise Stop()
        return True
    def clear(self): pass
    def set(self): pass


def water_ticks(n, on_sleep):
    ns["_WATER_KICK"] = Ticks(n)
    def sl(s):
        CLK["t"] += s
        on_sleep()
    ns["time"].sleep = sl
    try:
        ns["_water_auto"]()
    except Stop:
        pass
    ns["time"].sleep = lambda s: None


def tank_full():
    W.update(sprays=0, due_now=False)


reset(); W.update(home_ok_t=CLK["t"], near_home_t=CLK["t"])
water_ticks(1, tank_full)
h = home_call()
check("TANK FULL in the grace after a then_refill HOME: a plain HOME leg squares it up", h and not h.get("then_refill"), DRIVES)
check("... logged", any("squaring up on HOME now" in l for l in LOG), [l for l in LOG if "AUTO-REFILL" in l][-2:])
check("... dispatcher freed", not D["busy"], D)
reset(); W.update(home_ok_t=CLK["t"], near_home_t=0.0)
water_ticks(1, tank_full)
check("TANK FULL in the grace after a NORMAL HOME: nothing drives", DRIVES == [], DRIVES)
reset(); W.update(home_ok_t=CLK["t"], near_home_t=CLK["t"])
water_ticks(1, lambda: W.update(hold=True))
check("voice STOP in the grace: nothing drives (even after a then_refill HOME)", DRIVES == [], DRIVES)
reset(); W.update(home_ok_t=CLK["t"], near_home_t=CLK["t"])
water_ticks(1, lambda: A.update(on=False))
check("AUTO off in the grace: nothing drives", DRIVES == [], DRIVES)
reset(); W.update(home_ok_t=CLK["t"], near_home_t=CLK["t"])
water_ticks(1, lambda: None)
check("no cancel: the refill starts (status), no extra HOME leg", W["status"] == "AUTO-REFILL running" and DRIVES == [],
      (W["status"], DRIVES))
check("... near_home_t still set for _refill_run to use", W.get("near_home_t") == CLK["t"] or W.get("near_home_t") > 0,
      W.get("near_home_t"))
print("ALL PASS" if ok else "SOME FAILED")
sys.exit(0 if ok else 1)
