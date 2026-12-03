#!/usr/bin/env python3
"""2026-12-03 operator item 1 "Establish software sleep mode" - "Build both" (DOZE + DEEP), "Only by a SLEEP button".
Cortex side: act_sleep {"mode": "doze"|"deep"|"wake"} -> `sudo -n /usr/local/bin/fpms-sleep MODE` on Rover 2; a daemon
thread polls /run/fpms-sleep/state every 10 s (state()["sleep"]); Rover 2 page buttons DOZE / DEEP SLEEP / WAKE.
A mission start (button or sensor) wakes Rover 2 by itself on the rover (run-m1 / run-m2step / run-refill).
usage: patch_sleep.py MISSION_IN MISSION_OUT LIDAR_JS_IN LIDAR_JS_OUT   (base: panel_mission 5692ddb5, js 81058b43)"""
import sys

si, so, ji, jo = sys.argv[1:5]
s = open(si).read()
j = open(ji).read()


def rep(old, new, which="s"):
    global s, j
    t = s if which == "s" else j
    c = t.count(old)
    if c != 1:
        sys.exit("ANCHOR count %d != 1 (%s): %r" % (c, which, old[:110]))
    t = t.replace(old, new)
    if which == "s":
        s = t
    else:
        j = t


rep('''def _r1_cannot(pm=None):
''', '''_R2S = {"at": 0.0, "state": None, "since": None, "detail": ""}
R2_SLEEP_POLL_S = 10.0


def _r2_sleep_poll(force=False):
    """2026-12-03 operator SLEEP buttons: Rover 2's sleep state = /run/fpms-sleep/state (absent = awake; a reboot is
    always awake). Polled by its own daemon thread every R2_SLEEP_POLL_S, never from state()."""
    now = time.time()
    if not force and now - _R2S["at"] < R2_SLEEP_POLL_S:
        return _R2S["state"]
    _R2S["at"] = now
    if not _r2_up():
        _R2S.update(state=None, since=None)
        return None
    rc, out, _ = _ssh("cat /run/fpms-sleep/state 2>/dev/null || echo awake", secs=5, mux=True)
    parts = ((out or "").strip().splitlines() or [""])[-1].split() if rc == 0 else []
    if parts:
        try:
            since = float(parts[1]) if len(parts) > 1 else None
        except ValueError:
            since = None
        _R2S.update(state=parts[0], since=since)
    return _R2S["state"]


def _r2_sleep_loop():
    while True:
        try:
            _r2_sleep_poll()
        except Exception:                     # noqa: BLE001
            pass
        time.sleep(R2_SLEEP_POLL_S)


threading.Thread(target=_r2_sleep_loop, daemon=True, name="r2-sleep-poll").start()


def _r1_cannot(pm=None):
''')
rep('''        "sensor_dispatch": ZD.snapshot(),
''', '''        "sensor_dispatch": ZD.snapshot(),
        "sleep": {"state": _R2S["state"], "since": _R2S["since"], "detail": _R2S["detail"]},   # 2026-12-03 SLEEP
''')
rep('''def actions() -> dict:
''', '''def act_sleep(params):
    """2026-12-03 operator ("Establish software sleep mode" - "Build both", "Only by a SLEEP button"): Rover 2 DOZE /
    DEEP SLEEP / WAKE -> fpms-sleep on the rover. DOZE stops what no mission uses + CPU power-saving (a start costs
    nothing extra); DEEP also cuts USB power to the LiDAR + camera (a start waits ~4 s for fresh scans). A mission start
    - button or sensor - wakes it by itself (run-m1 / run-m2step / run-refill call `fpms-sleep wake-mission`)."""
    mode = str(params.get("mode", "")).strip().lower()
    if mode not in ("doze", "deep", "wake"):
        return {"ok": False, "error": "mode must be doze, deep or wake"}
    if mode != "wake" and RUN.running():
        return {"ok": False, "error": "a mission is running - sleep after it ends"}
    rc, out, err = _ssh("sudo -n /usr/local/bin/fpms-sleep %s" % mode, secs=45)
    lines = (out or "").strip().splitlines()
    detail = lines[-1] if lines else (err or "").strip()[-200:]
    _R2S["detail"] = detail
    _r2_sleep_poll(force=True)
    if rc != 0:
        return {"ok": False, "error": "%s failed (rc %d): %s" % (mode.upper(), rc, detail or "Rover 2 not answering")}
    return {"ok": True, "detail": detail, "sleep": _R2S["state"]}


def actions() -> dict:
''')
rep('''        "sensor_reset": act_sensor_reset,      # 2026-12-02 operator: RESET M2 TIMER
''', '''        "sensor_reset": act_sensor_reset,      # 2026-12-02 operator: RESET M2 TIMER
        "sleep": act_sleep,                    # 2026-12-03 operator: DOZE / DEEP SLEEP / WAKE
''')

# --- Rover 2 page
rep('''  const bCam = h('button', { text: 'REFRESH CAMERA' });
''', '''  // 2026-12-03 operator: sleep mode, "Build both", "Only by a SLEEP button". A mission start wakes it by itself.
  const bDoze = h('button', { text: 'DOZE', title: 'Rover 2 dozes: stops navigation/mapping/recorders/viewers and slows the CPU. LiDAR, wheels, pose and the ready M1/M2 stay on - a zone alert or a mission button still drives at once.' });
  const bDeep = h('button', { text: 'DEEP SLEEP', title: 'DOZE + LiDAR and camera power OFF (the LiDAR stops spinning). A zone alert or a mission button wakes it: ~4 s before it drives.' });
  const bWake = h('button', { text: 'WAKE', title: 'Everything back on now.' });
  const bCam = h('button', { text: 'REFRESH CAMERA' });
''', "j")
rep("bAuto, bTimer, bPre, bCam]", "bAuto, bTimer, bDoze, bDeep, bWake, bPre, bCam]", "j")
rep('''  bCam.onclick = () => {
''', '''  const sleepCall = async (mode, text) => { say_(text); const r = await call('mission', 'sleep', { mode }); if (r) say_(r.detail || mode); };
  bDoze.onclick = () => sleepCall('doze', 'Rover 2 dozing...');
  bDeep.onclick = () => {
    if (!window.confirm('DEEP SLEEP Rover 2?\\n\\nLiDAR and camera power go OFF (the LiDAR stops spinning).\\nA zone alert or a mission button still wakes it - about 4 s before it drives.')) return;
    sleepCall('deep', 'Rover 2 going to deep sleep...');
  };
  bWake.onclick = () => sleepCall('wake', 'waking Rover 2...');
  bCam.onclick = () => {
''', "j")
rep('''    const ms = M.mission || {};
    running = !!ms.running;
''', '''    const sl = M.sleep;
    if (sl) {
      const st = sl.state || '?';
      bDoze.className = st === 'doze' ? 'on' : ''; bDeep.className = st === 'deep' ? 'on' : '';
      const mins = sl.since ? Math.max(0, Math.floor((Date.now() / 1000 - sl.since) / 60)) : null;
      bWake.textContent = (st === 'awake' || st === '?') ? 'WAKE' : 'WAKE (' + (st === 'waking' ? 'waking after the run' : st + (mins !== null ? ' ' + mins + ' min' : '')) + ')';
    }
    const ms = M.mission || {};
    running = !!ms.running;
''', "j")
open(so, "w").write(s)
open(jo, "w").write(j)
print("patched ->", so, jo)
