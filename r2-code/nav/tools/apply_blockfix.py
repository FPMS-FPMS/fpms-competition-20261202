#!/usr/bin/env python3
"""Add reverse drive, the water hooks and one focused mission to the NAV2 block.

Spray and refill go through waterd's HTTP API rather than by merging the
separate water build. waterd already owns the ESP32 serial port and is the
only thing allowed to touch it, so HTTP is the supported interface - and it
sidesteps the golden build's broken ESP_PORT (a stray "-port0" that makes
every direct spray raise FileNotFoundError and silently do nothing).
"""
import io
import sys

P = sys.argv[1] if len(sys.argv) > 1 else "tools/nav2_block.py"
s = io.open(P, encoding="utf-8").read()
n = 0


def rep(a, b):
    global s, n
    if a not in s:
        raise SystemExit("PATTERN NOT FOUND:\n%s" % a[:200])
    s = s.replace(a, b, 1)
    n += 1


rep("import sys as _sys", "import sys as _sys\nimport urllib.request as _urlreq")

# ---- reverse pulse + water helpers ----------------------------------------
rep('''def _nav2_publish_pose(pose, conf=None):''',
    '''def _nav2_pulse_back(ms):
    """Reverse for ms milliseconds, then stop.

    Backing up is how the rover avoids turning around. The LiDAR sees all 360
    degrees, so the rear is exactly as well observed as the front - reversing
    was only ever blind because nobody looked (see _rear_gap, ~line 2140).
    """
    bot = _nav2_bot()
    ms = int(max(0, min(900, ms)))
    d = -int(NAV2_DRIVE_DUTY)
    try:
        bot.set_motor(d, d, d, d)
        _t0 = time.time()
        while (time.time() - _t0) * 1000.0 < ms:
            if stop_requested or NAV2["abort"]:
                break
            time.sleep(0.01)
    finally:
        _nav2_stop_motors(bot)


WATERD = "http://127.0.0.1:8087"


def _waterd(path, method="GET", timeout=20):
    req = _urlreq.Request(WATERD + path, method=method)
    with _urlreq.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read().decode())


def _nav2_water_level():
    try:
        st = _waterd("/status")
        return st.get("lvl"), st.get("full"), st.get("fault")
    except Exception as e:
        return None, None, "waterd unreachable: %s" % e


def _nav2_spray(ms):
    """Spray through waterd. Verified working: a 6s spray moved the level
    1691 -> 1563 with no fault."""
    lvl0, full, fault = _nav2_water_level()
    if fault:
        return False, "water fault before spraying: %s" % fault
    try:
        _waterd("/spray?ms=%d" % int(ms), method="POST")
    except Exception as e:
        return False, "spray command failed: %s" % e
    time.sleep(ms / 1000.0 + 3.0)
    lvl1, _f, fault2 = _nav2_water_level()
    drop = (lvl0 - lvl1) if (lvl0 is not None and lvl1 is not None) else None
    if fault2:
        return False, "water fault after spraying: %s" % fault2
    return True, ("sprayed %dms, level %s -> %s (%s counts)"
                  % (ms, lvl0, lvl1, drop))


def _nav2_tube(angle, why=""):
    """Move the refill tube servo on S1. Only ever at a full stop - nothing
    locks the Rosmaster link, and set_pwm_servo cannot report failure, so the
    command is sent three times and only the operator's eyes can confirm it."""
    bot = _nav2_bot()
    _nav2_stop_motors(bot)
    time.sleep(0.2)
    for _ in range(3):
        try:
            bot.set_pwm_servo(1, int(angle))
        except Exception:
            pass
        time.sleep(0.15)
    time.sleep(0.8)
    _nav2_log("tube -> %d %s" % (angle, why), "k")


def _nav2_publish_pose(pose, conf=None):''')

rep('''                         _nav2_pulse_turn, log=_nav2_log,
                         on_pose=_nav2_publish_pose)''',
    '''                         _nav2_pulse_turn, log=_nav2_log,
                         on_pose=_nav2_publish_pose,
                         pulse_back=_nav2_pulse_back)''')

# ---- the mission ----------------------------------------------------------
rep('''@app.route("/api/nav2/stop", methods=["POST"])''',
    '''NAV2_LAKE = {"x": 442.5, "y": 157.5}     # 400mm to the rover's LEFT of HOME
NAV2_TUBE_HANG = 0
NAV2_TUBE_DEPLOY = 90


@app.route("/api/nav2/mission", methods=["POST"])
def api_nav2_mission():
    """One focused mission: out to the zone, spray, home. MOVES THE ROVER.

    Optionally refill at the lake afterwards. Deliberately linear - there is
    no queue, no state machine and no retrace. Each leg is an ordinary goto,
    so each leg replans around whatever is actually in the way at the time,
    including the tree. Nothing is replayed from a recording.
    """
    d = request.get_json(force=True, silent=True) or {}
    err = _nav2_require(d.get("confirm"))
    if err:
        return jsonify(ok=False, error=err), 403
    tgt = d.get("target", "m2")
    if tgt not in TARGET_COORDS:
        return jsonify(ok=False, error="unknown target %r" % tgt), 400
    gx, gy = TARGET_COORDS[tgt]["x"], TARGET_COORDS[tgt]["y"]
    spray_ms = int(max(0, min(15000, d.get("spray_ms", 4000))))
    do_refill = bool(d.get("refill", False))
    face_zone = float(d.get("face_deg", 0.0))
    step_mm = float(max(20.0, min(120.0, d.get("step_mm", 60.0))))
    keepouts = [(o["x"], o["y"], o.get("r", 150.0)) for o in S.get("obstacles", [])]
    hx, hy = TARGET_COORDS["home"]["x"], TARGET_COORDS["home"]["y"]

    def _run():
        NAV2["busy"] = True
        NAV2["abort"] = False
        old_step = _NAV.MAX_STEP_MM
        _NAV.MAX_STEP_MM = step_mm
        legs = []
        nav = NAV2["nav"]
        stopper = lambda: stop_requested or NAV2["abort"]

        def leg(name, fn):
            ok, note = fn()
            legs.append({"leg": name, "ok": bool(ok), "note": note})
            _nav2_log("%s: %s" % (name, note), "k" if ok else "e")
            with _NAV2_LOCK:
                NAV2["last"] = {"mission": tgt, "legs": list(legs),
                                "running": True}
            return ok

        try:
            if not leg("out to %s" % tgt,
                       lambda: nav.goto((gx, gy), keepouts=keepouts,
                                        max_steps=90, face_deg=face_zone,
                                        should_stop=stopper)):
                return
            if spray_ms > 0:
                if not leg("spray", lambda: _nav2_spray(spray_ms)):
                    return
            if not leg("home",
                       lambda: nav.goto((hx, hy), keepouts=keepouts,
                                        max_steps=90, should_stop=stopper)):
                return
            if do_refill:
                if not leg("to lake",
                           lambda: nav.goto((NAV2_LAKE["x"], NAV2_LAKE["y"]),
                                            keepouts=keepouts, max_steps=90,
                                            face_deg=0.0, should_stop=stopper)):
                    return

                def _refill():
                    _nav2_tube(NAV2_TUBE_DEPLOY, "at the lake")
                    try:
                        _waterd("/refill", method="POST", timeout=90)
                    except Exception as e:
                        _nav2_tube(NAV2_TUBE_HANG, "refill failed")
                        return False, "refill command failed: %s" % e
                    lvl, full, fault = _nav2_water_level()
                    _nav2_tube(NAV2_TUBE_HANG, "stowed")
                    if fault:
                        return False, "water fault during refill: %s" % fault
                    return True, "refilled to %s/%s" % (lvl, full)

                if not leg("refill", _refill):
                    return
                leg("home", lambda: nav.goto((hx, hy), keepouts=keepouts,
                                             max_steps=90, should_stop=stopper))
        except Exception as e:
            legs.append({"leg": "crash", "ok": False, "note": str(e)})
            _nav2_log("mission crashed: %s" % e, "e")
        finally:
            _NAV.MAX_STEP_MM = old_step
            NAV2["busy"] = False
            allok = bool(legs) and all(l["ok"] for l in legs)
            with _NAV2_LOCK:
                NAV2["last"] = {"mission": tgt, "legs": legs, "running": False,
                                "ok": allok}
            _nav2_log("mission %s: %s"
                      % (tgt, "COMPLETE" if allok else "did not complete"),
                      "k" if allok else "w")
            try:
                _nav2_stop_motors(_nav2_bot())
            except Exception:
                pass

    threading.Thread(target=_run, daemon=True).start()
    return jsonify(ok=True, started=True, target=tgt, goal=[gx, gy],
                   spray_ms=spray_ms, refill=do_refill, step_mm=step_mm,
                   note="poll /api/nav2/status")


@app.route("/api/nav2/water")
def api_nav2_water():
    """Water subsystem state, proxied. NO MOTION."""
    lvl, full, fault = _nav2_water_level()
    pct = round(100.0 * lvl / full) if (lvl and full) else None
    return jsonify(ok=fault is None, lvl=lvl, full=full, pct=pct, fault=fault)


@app.route("/api/nav2/stop", methods=["POST"])''')

io.open(P, "w", encoding="utf-8").write(s)
print("applied %d edits to %s" % (n, P))
