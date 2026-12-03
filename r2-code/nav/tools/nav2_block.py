
# ============================================================================
# NAV2 - live LiDAR localisation and replanning navigation
#
# Added on top of INTERNATIONALS_ROVER2 (md5 8dc5b4c3). Nothing above this
# line is modified: the golden route, turn controller and mission worker are
# all still present and still reachable. NAV2 is a parallel path.
#
# WHAT IT CHANGES, AND WHY
# ------------------------
# phase6 has no position feedback. _p5_odom["x"]/["y"] are integrated from
# get_motion_data() (line ~1094) and are never assigned from any LiDAR
# quantity anywhere in this file; heading is corrected only by
# lidar_rotation(), a rotation-only scan-to-scan matcher that vetoes itself
# whenever the chassis also translated - which a skid-steer turn always does.
# Each veto falls back to the gyro, which is recorded here as wrong in both
# scale and sign. The return trip then replays the outbound legs backwards
# from _sr_meta, so outbound error is reproduced rather than removed.
#
# NAV2 measures the FULL pose (x, y, theta) against a map of the room, replans
# from scratch every step, and commits to one short pulse of motion at a time.
#
# SAFETY
# ------
# Every endpoint that can move the rover requires confirm="area-clear" in the
# POST body. That is the operator rule ("do not drive until the area is
# confirmed clear, every time") expressed where it cannot be forgotten. The
# read-only endpoints - map, pose, status - never touch the motors.
# ============================================================================

import sys as _sys
import urllib.request as _urlreq

_NAV2_TOOLS = "/home/ubuntu/nav/tools"
if _NAV2_TOOLS not in _sys.path:
    _sys.path.insert(0, _NAV2_TOOLS)

NAV2_OK = False
NAV2_ERR = ""
try:
    import numpy as _np2
    import fpms_localise as _FL
    import fpms_nav2 as _NAV
    NAV2_OK = True
except Exception as _e:                     # pragma: no cover
    NAV2_ERR = "%s: %s" % (type(_e).__name__, _e)

# Duty levels. Forward reuses the proven _DRV value; anything below ~24 falls
# off the measured deadzone cliff (line ~5047) and crawls or stalls. The turn
# duty sits above HYB_DUTY_FLOOR (33), which is documented as the lowest value
# that keeps all four wheels turning - below it the weakest corner stalls and
# the turn scrubs.
NAV2_DRIVE_DUTY = 26
NAV2_TURN_DUTY = 38

NAV2 = {
    "map": None,          # _NAV.LiveMap
    "nav": None,          # _NAV.Navigator
    "anchor": None,       # pose the map was built at
    "pose": None,
    "busy": False,
    "abort": False,
    "last": {},
    "trail": [],
    "log": [],
}
_NAV2_LOCK = threading.Lock()


def _nav2_log(msg, typ="i"):
    event("NAV2 " + msg if not msg.startswith("NAV2") else msg, typ)
    with _NAV2_LOCK:
        NAV2["log"].append({"t": time.strftime("%H:%M:%S"), "msg": msg})
        NAV2["log"] = NAV2["log"][-40:]


def _nav2_scan():
    """Live 360-bin range vector in millimetres, as a numpy array.

    _scan_vec() already returns exactly the contract fpms_localise wants -
    index = scanner degree, 0 = straight ahead, clockwise, 0 = no return -
    so there is no conversion here beyond the array type.
    """
    return _np2.asarray(_scan_vec(), dtype=float)


def _nav2_settled_scan(n=9, dt=0.11):
    """Median of several frames. Only meaningful with the chassis stopped."""
    frames = []
    for _ in range(n):
        frames.append(_scan_vec())
        time.sleep(dt)
    return _FL.median_of_mm_arrays(frames)


def _nav2_bot():
    b = open_bot()
    if b is None:
        raise RuntimeError("cannot open the Rosmaster board")
    return b


def _nav2_stop_motors(bot):
    try:
        bot.set_motor(0, 0, 0, 0)
    except Exception:
        pass


def _nav2_pulse_forward(ms):
    """Drive forward for ms milliseconds, then stop. Bounded by construction.

    There is no hardware motor stop on this build (stop_bot() returns before
    the code that would zero the motors, ~line 1291), so a pulse must never
    depend on anything else to end it: the duration is the guarantee.
    """
    bot = _nav2_bot()
    ms = int(max(0, min(900, ms)))
    try:
        bot.set_motor(NAV2_DRIVE_DUTY, NAV2_DRIVE_DUTY,
                      NAV2_DRIVE_DUTY, NAV2_DRIVE_DUTY)
        _t0 = time.time()
        while (time.time() - _t0) * 1000.0 < ms:
            if stop_requested or NAV2["abort"]:
                break
            time.sleep(0.01)
    finally:
        _nav2_stop_motors(bot)


def _nav2_pulse_turn(sign, ms):
    """Turn in place. sign +1 increases theta (clockwise, toward +X).

    The motor pattern is copied verbatim from yaw_spin_hybrid (~line 5230) so
    NAV2 turns the same way the proven controller does, including TURN_SIGN.
    All four wheels drive; letting a side reach zero scrubs the turn.
    """
    bot = _nav2_bot()
    ms = int(max(0, min(1600, ms)))   # must not clip _NAV.MAX_TURN_MS (1500)
    d = (1 if sign > 0 else -1) * TURN_SIGN
    pw = int(NAV2_TURN_DUTY)
    try:
        if d > 0:
            bot.set_motor(-pw, -pw, pw, pw)
        else:
            bot.set_motor(pw, pw, -pw, -pw)
        _t0 = time.time()
        while (time.time() - _t0) * 1000.0 < ms:
            if stop_requested or NAV2["abort"]:
                break
            time.sleep(0.01)
    finally:
        _nav2_stop_motors(bot)


def _nav2_pulse_back(ms):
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


def _nav2_publish_pose(pose, conf=None):
    """Write the measured pose into _p5_odom so the existing dashboard shows
    where the rover actually is, rather than where dead reckoning guessed."""
    with _odom_lock:
        _p5_odom["x"] = float(pose[0])
        _p5_odom["y"] = float(pose[1])
        _p5_odom["theta"] = float(pose[2])
    with _NAV2_LOCK:
        NAV2["pose"] = (float(pose[0]), float(pose[1]), float(pose[2]))
        NAV2["trail"].append([round(pose[0], 1), round(pose[1], 1)])
        NAV2["trail"] = NAV2["trail"][-400:]
        if conf:
            NAV2["last"] = conf


def _nav2_build_map(anchor):
    """Seed the map from where the rover is standing now.

    Everything downstream is expressed relative to this anchor, so it is the
    one number an operator has to get right: it asserts "the rover is HERE,
    facing THIS way". phase6 makes the same assertion implicitly on every
    restart (it resets odom to HOME) but never checks it and never says so.
    """
    med = _nav2_settled_scan(n=12)
    local = _FL.ranges_to_local(med)
    if len(local) < 60:
        raise RuntimeError("only %d usable returns - the LiDAR is not seeing "
                           "enough of the room to localise against" % len(local))
    # Carry the learned motion model across the rebuild. Rebuilding the map
    # used to hand back a Navigator seeded with the generic constants, which
    # silently threw away the calibration - the rover then commanded turns
    # using a rate 3.6x wrong.
    _prev = NAV2.get("nav")
    _mm = getattr(_prev, "mm_per_ms", None)
    _dg = getattr(_prev, "deg_per_ms", None)
    cloud = _FL.local_to_arena(local, anchor)
    lm = _NAV.LiveMap(cloud)
    nav = _NAV.Navigator(lm, _nav2_scan, _nav2_pulse_forward,
                         _nav2_pulse_turn, log=_nav2_log,
                         on_pose=_nav2_publish_pose,
                         pulse_back=_nav2_pulse_back)
    if _mm:
        nav.mm_per_ms = _mm
    if _dg:
        nav.deg_per_ms = _dg
    nav.pose = tuple(anchor)
    with _NAV2_LOCK:
        NAV2["map"] = lm
        NAV2["nav"] = nav
        NAV2["anchor"] = tuple(anchor)
        NAV2["trail"] = [[round(anchor[0], 1), round(anchor[1], 1)]]
    _nav2_publish_pose(anchor)
    _nav2_log("map built at (%.0f, %.0f, %+.0fdeg) from %d returns"
              % (anchor[0], anchor[1], math.degrees(anchor[2]), len(local)), "k")
    return lm, nav, len(local)


def _nav2_require(confirm):
    """Motion gate. Returns an error string, or None if it is safe to proceed."""
    if not NAV2_OK:
        return "NAV2 modules unavailable: %s" % NAV2_ERR
    if confirm != "area-clear":
        return ("refused: this endpoint moves the rover and needs "
                "confirm=\"area-clear\" in the request body")
    if not robot_enabled:
        return "refused: robot is disabled"
    if mission_active:
        return "refused: a phase6 mission is running"
    if NAV2["busy"]:
        return "refused: NAV2 is already moving"
    if NAV2["nav"] is None:
        return "refused: no map - POST /api/nav2/map first"
    return None


# ---------------------------------------------------------------- endpoints --

@app.route("/api/nav2/status")
def api_nav2_status():
    with _NAV2_LOCK:
        lm = NAV2["map"]
        return jsonify(
            available=NAV2_OK, error=NAV2_ERR,
            mapped=lm is not None,
            map_points=(len(lm.cloud) if lm is not None else 0),
            anchor=NAV2["anchor"], pose=NAV2["pose"], busy=NAV2["busy"],
            last=NAV2["last"], trail=NAV2["trail"][-120:], log=NAV2["log"][-20:],
            drive_duty=NAV2_DRIVE_DUTY, turn_duty=NAV2_TURN_DUTY,
            mm_per_ms=(NAV2["nav"].mm_per_ms if NAV2["nav"] else None),
            deg_per_ms=(NAV2["nav"].deg_per_ms if NAV2["nav"] else None),
            stats=(NAV2["nav"].stats if NAV2["nav"] else None))


@app.route("/api/nav2/map", methods=["POST"])
def api_nav2_map():
    """Build the reference map. NO MOTION - the rover must be standing still."""
    if not NAV2_OK:
        return jsonify(ok=False, error=NAV2_ERR), 500
    if mission_active or NAV2["busy"]:
        return jsonify(ok=False, error="busy"), 409
    d = request.get_json(force=True, silent=True) or {}
    hx = TARGET_COORDS["home"]["x"]
    hy = TARGET_COORDS["home"]["y"]
    anchor = (float(d.get("x", hx)), float(d.get("y", hy)),
              math.radians(float(d.get("theta_deg", 0.0))))
    try:
        lm, nav, n = _nav2_build_map(anchor)
    except Exception as e:
        _nav2_log("map build failed: %s" % e, "e")
        return jsonify(ok=False, error=str(e)), 500
    return jsonify(ok=True, anchor=anchor, returns=n, map_points=len(lm.cloud),
                   note="map anchored at the given pose; verify the rover is "
                        "physically there before driving")


@app.route("/api/nav2/pose")
def api_nav2_pose():
    """Measure the pose right now. NO MOTION."""
    if NAV2["nav"] is None:
        return jsonify(ok=False, error="no map - POST /api/nav2/map first"), 409
    nav = NAV2["nav"]
    prior = NAV2["pose"] or NAV2["anchor"]
    wide = request.args.get("wide") == "1"
    r = nav.fix(prior=prior,
                win_mm=(700.0 if wide else 300.0),
                win_deg=(90.0 if wide else 25.0))
    if not r.get("ok"):
        return jsonify(ok=False, error=r.get("reason")), 200
    conf = {"score": round(r["score"], 3), "inlier": round(r["inlier"], 3),
            "margin": round(r["margin"], 3), "points": r["n_points"]}
    if r["confident"]:
        _nav2_publish_pose(r["pose"], conf)
    return jsonify(ok=True, confident=bool(r["confident"]),
                   x=round(r["pose"][0], 1), y=round(r["pose"][1], 1),
                   theta_deg=round(r["theta_deg"], 2), **conf)


@app.route("/api/nav2/calib", methods=["POST"])
def api_nav2_calib():
    """Measure what one pulse actually does. MOVES THE ROVER (a little).

    Two unknowns are resolved here and they cannot be resolved any other way:
      - millimetres and degrees per millisecond of pulse, which set the step
        sizes for everything afterwards;
      - the LiDAR's mounting yaw. The scan contract says bin 0 is straight
        ahead, but nothing has ever checked that against the direction the
        chassis actually travels. If the sensor is mounted rotated, every
        heading command inherits that error. Driving forward and measuring
        which way the rover moved is the only honest way to find it.
    """
    d = request.get_json(force=True, silent=True) or {}
    err = _nav2_require(d.get("confirm"))
    if err:
        return jsonify(ok=False, error=err), 403
    fwd_ms = int(max(60, min(500, d.get("forward_ms", 200))))
    turn_ms = int(max(0, min(800, d.get("turn_ms", 250))))
    nav = NAV2["nav"]
    out = {}
    NAV2["busy"] = True
    NAV2["abort"] = False
    try:
        a = nav.fix(prior=NAV2["pose"] or NAV2["anchor"])
        if not a.get("confident"):
            return jsonify(ok=False, error="pose not confident before moving "
                           "(inlier %.2f)" % a.get("inlier", 0)), 409
        _nav2_log("calib: forward pulse %dms at duty %d"
                  % (fwd_ms, NAV2_DRIVE_DUTY), "k")
        _nav2_pulse_forward(fwd_ms)
        time.sleep(_NAV.SETTLE_S)
        b = nav.fix(prior=a["pose"], win_mm=300.0, win_deg=20.0)
        if not b.get("confident"):
            return jsonify(ok=False, error="lost the pose after the pulse"), 500
        dx = b["pose"][0] - a["pose"][0]
        dy = b["pose"][1] - a["pose"][1]
        dist = math.hypot(dx, dy)
        travel_brg = math.atan2(dx, dy)            # 0 = +Y, clockwise
        mount_yaw = math.degrees(_NAV.wrap(travel_brg - a["pose"][2]))
        out["forward"] = {
            "ms": fwd_ms, "moved_mm": round(dist, 1),
            "mm_per_ms": round(dist / fwd_ms, 4),
            "heading_deg": round(math.degrees(a["pose"][2]) % 360.0, 2),
            "travel_deg": round(math.degrees(travel_brg) % 360.0, 2),
            "lidar_mount_yaw_deg": round(mount_yaw, 2),
            "note": ("mount yaw is the angle between where the scan says the "
                     "rover was pointing and where it actually went; near 0 "
                     "means bin 0 really is straight ahead"),
        }
        if dist > 5.0 and fwd_ms > 60:
            nav.mm_per_ms = max(0.02, min(0.60, dist / fwd_ms))
        _nav2_publish_pose(b["pose"])

        if turn_ms > 0:
            _nav2_log("calib: turn pulse %dms at duty %d"
                      % (turn_ms, NAV2_TURN_DUTY), "k")
            c0 = b
            _nav2_pulse_turn(1, turn_ms)
            time.sleep(_NAV.SETTLE_S)
            c = nav.fix(prior=c0["pose"], win_mm=300.0, win_deg=60.0)
            if c.get("confident"):
                dth = math.degrees(_NAV.wrap(c["pose"][2] - c0["pose"][2]))
                slip = math.hypot(c["pose"][0] - c0["pose"][0],
                                  c["pose"][1] - c0["pose"][1])
                out["turn"] = {
                    "ms": turn_ms, "turned_deg": round(dth, 2),
                    "deg_per_ms": round(abs(dth) / turn_ms, 4),
                    "sign_ok": bool(dth > 0),
                    "centre_shift_mm": round(slip, 1),
                    "note": ("sign_ok false means a +1 pulse turned theta "
                             "negative and every turn would be backwards; "
                             "centre_shift is how far the sensor moved during "
                             "a turn that should be in place - it is the "
                             "LiDAR's offset from the turning centre"),
                }
                if abs(dth) > 1.5:
                    nav.deg_per_ms = max(0.005, min(0.40,
                                                    abs(dth) / turn_ms))
                _nav2_publish_pose(c["pose"])
            else:
                out["turn"] = {"error": "lost the pose after the turn pulse"}
        out["mm_per_ms"] = round(nav.mm_per_ms, 4)
        out["deg_per_ms"] = round(nav.deg_per_ms, 4)
        return jsonify(ok=True, **out)
    except Exception as e:
        _nav2_log("calib failed: %s" % e, "e")
        return jsonify(ok=False, error=str(e)), 500
    finally:
        NAV2["busy"] = False
        try:
            _nav2_stop_motors(_nav2_bot())
        except Exception:
            pass


@app.route("/api/nav2/goto", methods=["POST"])
def api_nav2_goto():
    """Navigate to an arena coordinate, live. MOVES THE ROVER."""
    d = request.get_json(force=True, silent=True) or {}
    err = _nav2_require(d.get("confirm"))
    if err:
        return jsonify(ok=False, error=err), 403
    tgt = d.get("target")
    if tgt in TARGET_COORDS:
        gx, gy = TARGET_COORDS[tgt]["x"], TARGET_COORDS[tgt]["y"]
    elif "x" in d and "y" in d:
        gx, gy = float(d["x"]), float(d["y"])
    else:
        return jsonify(ok=False, error="need target= or x=,y="), 400
    max_steps = int(max(1, min(200, d.get("max_steps", 120))))
    face_deg = d.get("face_deg")
    face_deg = None if face_deg is None else float(face_deg)
    step_mm = float(max(20.0, min(120.0, d.get("step_mm", 60.0))))
    keepouts = [(o["x"], o["y"], o.get("r", 150.0)) for o in S.get("obstacles", [])]

    def _run():
        NAV2["busy"] = True
        NAV2["abort"] = False
        old_step = _NAV.MAX_STEP_MM
        _NAV.MAX_STEP_MM = step_mm
        try:
            nav = NAV2["nav"]
            ok, note = nav.goto((gx, gy), keepouts=keepouts,
                                max_steps=max_steps, face_deg=face_deg,
                                should_stop=lambda: stop_requested or NAV2["abort"])
            if nav.pose:
                _nav2_publish_pose(nav.pose)
            with _NAV2_LOCK:
                NAV2["last"] = {"ok": ok, "note": note,
                                "goal": [gx, gy], "stats": dict(nav.stats)}
            _nav2_log("goto finished: %s (%s)"
                      % ("arrived" if ok else "did not arrive", note),
                      "k" if ok else "w")
        except Exception as e:
            _nav2_log("goto crashed: %s" % e, "e")
            with _NAV2_LOCK:
                NAV2["last"] = {"ok": False, "note": "crashed: %s" % e}
        finally:
            _NAV.MAX_STEP_MM = old_step
            NAV2["busy"] = False
            try:
                _nav2_stop_motors(_nav2_bot())
            except Exception:
                pass

    threading.Thread(target=_run, daemon=True).start()
    return jsonify(ok=True, started=True, goal=[gx, gy], face_deg=face_deg,
                   step_mm=step_mm, max_steps=max_steps,
                   note="poll /api/nav2/status")


@app.route("/api/nav2/face", methods=["POST"])
def api_nav2_face():
    """Square the chassis to an absolute arena heading. MOVES THE ROVER.

    0 is +Y, up the arena. Needed because goto() targets a position and leaves
    the heading wherever the last approach put it - the M2 round trip finished
    correctly placed but pointing 135deg. Anything aimed needs this.
    """
    d = request.get_json(force=True, silent=True) or {}
    err = _nav2_require(d.get("confirm"))
    if err:
        return jsonify(ok=False, error=err), 403
    tgt = float(d.get("deg", 0.0))
    tol = float(max(1.5, min(15.0, d.get("tol_deg", 4.0))))

    def _run():
        NAV2["busy"] = True
        NAV2["abort"] = False
        try:
            nav = NAV2["nav"]
            ok, note = nav.face(tgt, tol_deg=tol,
                                should_stop=lambda: stop_requested or NAV2["abort"])
            with _NAV2_LOCK:
                NAV2["last"] = {"ok": ok, "note": note, "face_deg": tgt}
            _nav2_log("face %.0fdeg: %s" % (tgt, note), "k" if ok else "w")
        except Exception as e:
            _nav2_log("face crashed: %s" % e, "e")
            with _NAV2_LOCK:
                NAV2["last"] = {"ok": False, "note": "crashed: %s" % e}
        finally:
            NAV2["busy"] = False
            try:
                _nav2_stop_motors(_nav2_bot())
            except Exception:
                pass

    threading.Thread(target=_run, daemon=True).start()
    return jsonify(ok=True, started=True, deg=tgt, tol_deg=tol,
                   note="poll /api/nav2/status")


NAV2_LAKE = {"x": 442.5, "y": 157.5}     # 400mm to the rover's LEFT of HOME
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


@app.route("/api/nav2/stop", methods=["POST"])
def api_nav2_stop():
    global stop_requested
    NAV2["abort"] = True
    stop_requested = True
    try:
        _nav2_stop_motors(_nav2_bot())
    except Exception:
        pass
    _nav2_log("STOP requested", "w")
    return jsonify(ok=True)


@app.route("/api/nav2/plan")
def api_nav2_plan():
    """Show the path NAV2 would take from where it is now. NO MOTION."""
    if NAV2["nav"] is None:
        return jsonify(ok=False, error="no map"), 409
    nav = NAV2["nav"]
    tgt = request.args.get("target")
    if tgt in TARGET_COORDS:
        gx, gy = TARGET_COORDS[tgt]["x"], TARGET_COORDS[tgt]["y"]
    else:
        gx = float(request.args.get("x", TARGET_COORDS["m2"]["x"]))
        gy = float(request.args.get("y", TARGET_COORDS["m2"]["y"]))
    r = nav.fix(prior=NAV2["pose"] or NAV2["anchor"])
    if not r.get("ok"):
        return jsonify(ok=False, error=r.get("reason")), 200
    local = _FL.ranges_to_local(r["ranges"])
    keepouts = [(o["x"], o["y"], o.get("r", 150.0)) for o in S.get("obstacles", [])]
    goal, why = _NAV.resolve_goal(r["pose"], (gx, gy), local, keepouts)
    if goal is None:
        return jsonify(ok=False, error=why, pose=r["pose"]), 200
    path, cm, note = _NAV.plan_path(r["pose"], goal, local, keepouts)
    return jsonify(ok=path is not None, note=note, goal_note=why,
                   confident=bool(r["confident"]),
                   pose=[round(v, 1) for v in r["pose"]],
                   theta_deg=round(r["theta_deg"], 2),
                   inlier=round(r["inlier"], 3), margin=round(r["margin"], 3),
                   goal=[round(goal[0], 1), round(goal[1], 1)],
                   obstacles=[[round(x), round(y)] for x, y in cm.obstacle_pts],
                   path=[[round(x), round(y)] for x, y in (path or [])])
