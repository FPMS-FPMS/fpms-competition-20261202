
# ============================================================================
# CORE NAV - the fundamental rules, enforced.
#
# Added on top of INTERNATIONALS_ROVER2. Nothing above this line is modified
# except the two odometry edits the patcher makes (see patch_core.py); the
# dashboard, the mission worker, the turn controller and every existing route
# are untouched and still reachable.
#
# THE RULES
# ---------
# R1. POSITION CHANGES ONLY FROM A MEASURED DISTANCE.
#     Never from a velocity the board derived with the wrong kinematic model.
#     The board is addressed as CARTYPE_X3 (mecanum) on a skid-steer chassis,
#     so it reports an in-place spin as translation - about 3mm of phantom y
#     per degree turned - and over-reads straight legs by ~31%. _fwd already
#     returns a MEASURED encoder distance; that is what moves the pose now.
#
# R2. HEADING CHANGES ONLY FROM A MEASURED ANGLE, AND IT IS ALWAYS WRITTEN BACK.
#     The LiDAR turn measurement was accurate to 1-2deg in every logged turn.
#     _autonav took it and threw it away, so theta stayed 0.00 for an entire
#     mission while the rover physically rotated ~139deg. A measurement taken
#     and discarded is worse than none: the log looks healthy while the model
#     diverges. Every turn here goes through _turn_checked.
#
# R3. A POSE THE GEOMETRY FORBIDS IS REJECTED, NOT STORED.
#     A mission ended believing it was at y = -205 on a mat whose floor is
#     y = 0, and planned against it.
#
# R4. THE COSTMAP IS ALWAYS BUILT AND A* ALWAYS RUNS.
#     The old code only planned if an obstacle came within 205mm of the
#     straight line, so an obstacle anywhere else was invisible - and the
#     straight path was never checked even against the walls.
#
# R5. A CHOSEN ROUTE IS COMMITTED TO.
#     Re-deriving the plan every step with no memory let one flickering LiDAR
#     return flip left-around/right-around forever.
#
# R6. WHEN SOMETHING IS REFUSED, SAY WHY.
#     No silent goal relocation, no silent success.
# ============================================================================

import sys as _sysc

_CORE_TOOLS = "/home/ubuntu/nav/tools"
if _CORE_TOOLS not in _sysc.path:
    _sysc.path.insert(0, _CORE_TOOLS)

CORE_OK = False
CORE_ERR = ""
try:
    import fpms_core as _CORE
    _bad = _CORE.selftest_transforms()
    if _bad:
        raise RuntimeError("transform round-trip failed: %r" % _bad[:3])
    CORE_OK = True
except Exception as _ec:                      # pragma: no cover
    CORE_ERR = "%s: %s" % (type(_ec).__name__, _ec)

# Set False to fall back to the previous behaviour exactly.
CORE_NAV = True

CORE = {"route": None, "keepout_serial": None, "last_plan": {}, "log": []}


def _core_log(msg, typ="i"):
    event("P5 " + msg if not msg.startswith("P5") else msg, typ)


def _core_keepout_serial():
    """Changes whenever the operator adds, moves or clears a keepout."""
    with lock:
        obs = list(S.get("obstacles", []))
    return tuple(sorted((round(float(o["x"]), 1), round(float(o["y"]), 1),
                         round(float(o.get("r", 150.0)), 1)) for o in obs))


def _core_keepouts():
    with lock:
        obs = list(S.get("obstacles", []))
    return [(float(o["x"]), float(o["y"]), float(o.get("r", 150.0)))
            for o in obs]


def _core_obstacles_arena():
    """LiDAR returns as ARENA points.

    scan_points() already produces wx/wy using _p5_odom's theta - which is now
    genuinely maintained (R2), so these land where the objects actually are
    instead of being smeared around the rover by a frozen heading.
    """
    out = []
    for p in scan_points(True):
        wx = p.get("wx")
        wy = p.get("wy")
        if wx is None or wy is None:
            continue
        out.append((float(wx), float(wy)))
    return out


def _core_pose():
    with _odom_lock:
        return (_p5_odom["x"], _p5_odom["y"], _p5_odom["theta"])


def _core_publish_route(path, pose):
    """Draw the committed route on the existing dashboard.

    The console expects ROBOT-RELATIVE points (it re-rotates them itself), so
    the arena path is converted through the one true inverse transform.
    """
    js = []
    for (ax, ay) in path:
        px, py = _CORE.arena_to_robot(ax, ay, pose)
        js.append({"x": round(px, 1), "y": round(py, 1)})
    with lock:
        S["route_path"] = js
        S["route_msg"] = "COMMITTED: %d waypoint(s)" % len(js)



# ---------------------------------------------------------------- localise --
#
# The pose is MEASURED against a map of the room, not accumulated from deltas.
# See the module docstring of nav/tools/add_localise.py for the evidence.

CORE_LOC = {"field": None, "loc": None, "anchor": None, "fixes": 0,
            "rejects": 0, "last": {}}
CORE_LOC_MIN_INLIER = 0.55     # below this the fix is not believed
CORE_LOC_SETTLE_S = 0.35       # one clean LiDAR revolution after a move
CORE_LOC_JUMP_MM = 400.0       # a fix further than this from the prior is
                               # treated as a mismatch, not a teleport
CORE_LOC_JUMP_DEG = 75.0



CORE_LOC_GROW = True           # fold newly-seen surfaces into the map
CORE_LOC_GROW_INLIER = 0.75    # only from a GOOD fix, not merely an accepted
                               # one - a map that absorbs points from a
                               # mediocre fix corrupts itself permanently
CORE_LOC_GROW_CELL = 30.0      # dedup resolution, mm
CORE_LOC_REBUILD_AT = 40       # rebuild the field after this many new points
CORE_LOC_MAX_POINTS = 20000


def _core_map_grow(ranges_mm, pose, inlier):
    """Add surfaces this fix has just revealed. Returns points added."""
    if not (CORE_LOC_GROW and _core_loc_ready()):
        return 0
    if inlier < CORE_LOC_GROW_INLIER:
        return 0
    try:
        import fpms_localise as _FL
        import numpy as _np
    except Exception:
        return 0
    cloud = CORE_LOC.get("cloud")
    keys = CORE_LOC.get("keys")
    if cloud is None or keys is None:
        return 0
    if len(cloud) >= CORE_LOC_MAX_POINTS:
        return 0
    local = _FL.ranges_to_local(_np.asarray(ranges_mm, dtype=float))
    if len(local) < 20:
        return 0
    pts = _FL.local_to_arena(local, pose)
    fresh = []
    for (x, y) in pts:
        k = (int(x // CORE_LOC_GROW_CELL), int(y // CORE_LOC_GROW_CELL))
        if k not in keys:
            keys.add(k)
            fresh.append((float(x), float(y)))
    if not fresh:
        return 0
    CORE_LOC["cloud"] = _np.vstack([cloud, _np.asarray(fresh)])
    CORE_LOC["pending"] = CORE_LOC.get("pending", 0) + len(fresh)
    if CORE_LOC["pending"] >= CORE_LOC_REBUILD_AT:
        try:
            field = _FL.LikelihoodField(CORE_LOC["cloud"])
            CORE_LOC["field"] = field
            CORE_LOC["loc"].field = field
            CORE_LOC["pending"] = 0
        except Exception:
            pass
    return len(fresh)


def _core_loc_ready():
    return CORE_LOC.get("loc") is not None


def _core_build_map(anchor):
    """Seed the reference map from where the rover is standing NOW."""
    if not CORE_OK:
        return False, "core unavailable"
    try:
        import fpms_localise as _FL
    except Exception as e:
        return False, "localiser unavailable: %s" % e
    frames = []
    for _ in range(10):
        frames.append(_scan_vec())
        time.sleep(0.11)
    med = _FL.median_of_mm_arrays(frames)
    local = _FL.ranges_to_local(med)
    if len(local) < 60:
        return False, ("only %d usable returns - not enough of the room is "
                       "visible to localise against" % len(local))
    cloud = _FL.local_to_arena(local, anchor)
    try:
        field = _FL.LikelihoodField(cloud)
    except Exception as e:
        return False, "map build failed: %s" % e
    CORE_LOC["field"] = field
    CORE_LOC["loc"] = _FL.Localiser(field)
    CORE_LOC["anchor"] = tuple(anchor)
    CORE_LOC["fixes"] = 0
    CORE_LOC["rejects"] = 0
    CORE_LOC["cloud"] = cloud
    CORE_LOC["keys"] = set((int(x // CORE_LOC_GROW_CELL),
                            int(y // CORE_LOC_GROW_CELL)) for x, y in cloud)
    CORE_LOC["pending"] = 0
    CORE_LOC["grown"] = 0
    return True, ("map anchored at (%.0f, %.0f, %+.0fdeg) from %d returns"
                  % (anchor[0], anchor[1], math.degrees(anchor[2]), len(local)))


def _core_fix_pose(settle=True):
    """Measure the pose and write it into _p5_odom. Returns (ok, note).

    A fix is rejected rather than believed when the match is poor or when it
    disagrees with the prior by more than the rover could plausibly have moved
    since the last one. Rejecting is safe: the pose simply stays as the drive
    and turn primitives left it, which is what it used to be all the time.
    """
    if not _core_loc_ready():
        return False, "no map"
    if settle:
        time.sleep(CORE_LOC_SETTLE_S)
    try:
        import numpy as _np
        rng = _np.asarray(_scan_vec(), dtype=float)
    except Exception as e:
        return False, "scan unavailable: %s" % e
    prior = _core_pose()
    try:
        r = CORE_LOC["loc"].localise(rng, prior, win_mm=320.0, win_deg=45.0)
    except Exception as e:
        return False, "localiser error: %s" % e
    if not r.get("ok"):
        CORE_LOC["rejects"] += 1
        return False, r.get("reason", "unusable scan")
    if r["inlier"] < CORE_LOC_MIN_INLIER:
        CORE_LOC["rejects"] += 1
        return False, "match too weak (inlier %.2f)" % r["inlier"]
    px, py, pt = r["pose"]
    jump = math.hypot(px - prior[0], py - prior[1])
    dth = abs(math.degrees(_CORE.wrap(pt - prior[2])))
    if jump > CORE_LOC_JUMP_MM or dth > CORE_LOC_JUMP_DEG:
        CORE_LOC["rejects"] += 1
        return False, ("fix disagrees with the prior by %.0fmm/%.0fdeg - "
                       "treating it as a mismatch, not a teleport" % (jump, dth))
    if not _CORE.pose_is_possible(px, py):
        CORE_LOC["rejects"] += 1
        return False, "fix (%.0f,%.0f) is outside the arena" % (px, py)
    with _odom_lock:
        _p5_odom["x"] = float(px)
        _p5_odom["y"] = float(py)
        _p5_odom["theta"] = float(pt)
    CORE_LOC["fixes"] += 1
    _added = _core_map_grow(rng, (px, py, pt), r["inlier"])
    if _added:
        CORE_LOC["grown"] = CORE_LOC.get("grown", 0) + _added
    CORE_LOC["last"] = {"x": round(px, 1), "y": round(py, 1),
                        "deg": round(math.degrees(pt) % 360.0, 1),
                        "inlier": round(r["inlier"], 3),
                        "moved": round(jump, 1), "turned": round(dth, 1)}
    return True, ("pose (%.0f, %.0f) hdg %+.0f  [inlier %.2f, corrected "
                  "%.0fmm/%.0fdeg, map %d pts +%d]"
                  % (px, py, math.degrees(pt) % 360.0, r["inlier"], jump, dth,
                     len(CORE_LOC.get("cloud", [])), _added))


# ---------------------------------------------------------------- navigator --

CORE_ARRIVE_MM = 120.0        # hand over to the existing final approach here
CORE_TURN_TOL_DEG = 6.0
CORE_STEP_MM = 260.0          # one committed step; the loop re-checks after each
CORE_STEP_NEAR_MM = 140.0     # when the next waypoint is close or space is tight
CORE_TIMEOUT_S = 150.0
CORE_REVERSE_DEG = 120.0   # beyond this, back up rather than turn around
CORE_MAX_STEPS = 60


def core_navigate(tgt, drive, turn, stopped, reverse=None):
    """Drive to `tgt` on a committed A* route. Hardware via callbacks.

        drive(mm)  -> (measured_mm, reason)
        turn(tag, deg) -> measured degrees, or None to abort
        stopped()  -> True if the operator pressed STOP
    """
    if not CORE_OK:
        _core_log("CORE unavailable: %s" % CORE_ERR, "e")
        return False
    tc = TARGET_COORDS.get(tgt)
    if not tc:
        _core_log("CORE: unknown target %r" % tgt, "e")
        return False
    goal = (float(tc["x"]), float(tc["y"]))
    CORE["route"] = None
    CORE["keepout_serial"] = None
    t0 = time.time()

    # Anchor the map once per mission. This asserts "the rover is HERE" - the
    # one thing that must be true for anything downstream to mean anything.
    if not _core_loc_ready():
        _hx = TARGET_COORDS["home"]["x"]
        _hy = TARGET_COORDS["home"]["y"]
        _p0 = _core_pose()
        if math.hypot(_p0[0] - _hx, _p0[1] - _hy) > 300.0:
            _core_log("CORE: refusing to anchor the map - odom says (%.0f, "
                      "%.0f) which is not the start box. Put the rover in the "
                      "box and RESET ODOM." % (_p0[0], _p0[1]), "e")
            return False
        _mok, _mnote = _core_build_map(_p0)
        _core_log("CORE map: %s" % _mnote, "k" if _mok else "e")
        if not _mok:
            _core_log("CORE: continuing on dead reckoning - the pose will "
                      "drift and turns will not be corrected", "w")

    for step in range(CORE_MAX_STEPS):
        if stopped():
            _core_log("CORE: stop requested", "w")
            return False
        if time.time() - t0 > CORE_TIMEOUT_S:
            _core_log("CORE: timeout after %d steps" % step, "e")
            return False

        # ---- MEASURE the pose. This is what makes a wrong turn survivable:
        # the error is corrected here instead of accumulating into theta.
        if _core_loc_ready() and step > 0:
            _fok, _fnote = _core_fix_pose()
            if _fok:
                _core_log("CORE fix: %s" % _fnote, "i")
            else:
                _core_log("CORE fix rejected: %s" % _fnote, "w")

        # ---- R3: a pose the geometry forbids is not a pose
        pose = _core_pose()
        if not _CORE.pose_is_possible(pose[0], pose[1]):
            _core_log("CORE: pose (%.0f, %.0f) is outside anything the arena "
                      "allows - the estimator has failed, refusing to plan "
                      "against it" % (pose[0], pose[1]), "e")
            return False

        dist = math.hypot(goal[0] - pose[0], goal[1] - pose[1])
        if dist <= CORE_ARRIVE_MM:
            _core_log("CORE: at %s, %.0fmm out - handing to final approach"
                      % (tgt.upper(), dist), "k")
            return True

        # ---- R4: always build the map, always plan
        obs = _core_obstacles_arena()
        keeps = _core_keepouts()
        serial = _core_keepout_serial()
        cm = _CORE.Costmap(obs, keeps)

        route = CORE["route"]
        why = _CORE.replan_reason(route, pose, cm, serial, CORE["keepout_serial"])
        if why is not None:
            res = _CORE.plan(pose, goal, obs, keeps)
            CORE["last_plan"] = {"ok": res["ok"], "note": res["note"],
                                 "cost": res.get("cost")}
            if not res["ok"]:
                # R6: say why, do not quietly do something else
                _core_log("CORE: %s (%s)" % (res["note"], why), "e")
                return False
            take, note = _CORE.accept_new_route(route, res)
            if take or route is None:
                route = _CORE.Route(res["path"], res["cost"], res["goal"])
                CORE["route"] = route
                CORE["keepout_serial"] = serial
                _core_log("CORE plan[%d]: %s | %s (%s)"
                          % (step, res["note"], note, why), "k")
                if res.get("start_blocked"):
                    _core_log("CORE: standing inside a keepout - first move is "
                              "an escape", "w")
            else:
                CORE["keepout_serial"] = serial
                _core_log("CORE plan[%d]: %s" % (step, note), "i")
        route = CORE["route"]
        if route is None:
            _core_log("CORE: no route", "e")
            return False

        route.advance_if_reached(pose)
        _core_publish_route(route.path, pose)

        # ---- aim at the carrot, in the ARENA frame
        aim = route.carrot(pose)
        brg = math.degrees(_CORE.wrap(_CORE.bearing_arena(pose, aim[0], aim[1])
                                    - pose[2]))
        leg = math.hypot(aim[0] - pose[0], aim[1] - pose[1])

        # Never turn around. A >120deg turn is where this chassis is worst:
        # it arcs ~143mm while turning, the scan-to-scan matcher's pure-rotation
        # assumption breaks hardest, and the gyro takes over. The 12:38 return
        # opened with "asked -164", could not verify it, and later timed out at
        # 139/161deg. The LiDAR sees all 360 degrees - the rear is as visible as
        # the front - so drive backwards instead.
        if abs(brg) > CORE_REVERSE_DEG and reverse is not None:
            _rb = brg - 180.0 if brg > 0 else brg + 180.0
            if abs(_rb) <= CORE_TURN_TOL_DEG:
                _rstep = min(leg, CORE_STEP_NEAR_MM,
                             max(0.0, dist - CORE_ARRIVE_MM * 0.5))
                if _rstep >= 20.0:
                    mm, reason = reverse(_rstep)
                    _core_log("CORE step[%d] REVERSE %.0f/%.0fmm (%s) - not "
                              "turning %.0fdeg around" % (step, mm, _rstep,
                                                          reason, brg), "i")
                    if reason in ("STOP", "NO_ENC"):
                        return False
                    if reason in ("BLOCKED", "FRONTSTOP"):
                        CORE["route"] = None
                    continue
            brg = _rb          # aim onto the REVERSED bearing: the short way

        if abs(brg) > CORE_TURN_TOL_DEG:
            # R2: _turn_checked measures with the LiDAR AND writes theta back.
            act = turn("core%d" % step, brg)
            if act is None:
                _core_log("CORE: turn refused - stopping rather than driving "
                          "on a heading known to be wrong", "e")
                return False
            continue      # re-measure before committing to a drive

        # ---- drive one bounded step along the committed route
        tight = (not cm.seg_free((pose[0], pose[1]), aim)) or route.idx < len(route.path) - 1
        stride = CORE_STEP_NEAR_MM if tight else CORE_STEP_MM
        stepmm = min(leg, stride, max(0.0, dist - CORE_ARRIVE_MM * 0.5))
        if stepmm < 20.0:
            route.advance_if_reached(pose, tol=_CORE.GOAL_TOL_MM * 1.5)
            if route.idx >= len(route.path) - 1 and dist > CORE_ARRIVE_MM:
                _core_log("CORE: at the last waypoint but still %.0fmm from "
                          "%s - replanning" % (dist, tgt.upper()), "w")
                CORE["route"] = None
            continue

        mm, reason = drive(stepmm)
        _core_log("CORE step[%d] hdg %+.0f | leg %.0fmm | drove %.0f/%.0fmm (%s) "
                  "| %.0fmm to %s"
                  % (step, brg, leg, mm, stepmm, reason, dist, tgt.upper()), "i")
        if reason in ("STOP", "NO_ENC"):
            return False
        if reason in ("BLOCKED", "FRONTSTOP"):
            # something is there that the map did not have - force a replan
            CORE["route"] = None

    _core_log("CORE: step budget exhausted", "e")
    return False

@app.route("/api/core/loc", methods=["GET", "POST"])
def api_core_loc():
    """Localisation diagnostics. NO MOTION either way.

    POST anchors the map at the current odom pose (put the rover in the start
    box first). GET takes a fix and reports it WITHOUT writing it, so the
    operator can see whether the rover can see straight before it drives.
    """
    if not CORE_OK:
        return jsonify(ok=False, error=CORE_ERR), 500
    if request.method == "POST":
        ok, note = _core_build_map(_core_pose())
        return jsonify(ok=ok, note=note, anchor=CORE_LOC.get("anchor"))
    if not _core_loc_ready():
        return jsonify(ok=False, error="no map - POST this endpoint first"), 409
    try:
        import numpy as _np
        import fpms_localise as _FL
        rng = _np.asarray(_scan_vec(), dtype=float)
        prior = _core_pose()
        r = CORE_LOC["loc"].localise(rng, prior, win_mm=320.0, win_deg=45.0)
    except Exception as e:
        return jsonify(ok=False, error=str(e)), 500
    if not r.get("ok"):
        return jsonify(ok=False, error=r.get("reason")), 200
    return jsonify(ok=True, x=round(r["pose"][0], 1), y=round(r["pose"][1], 1),
                   theta_deg=round(r["theta_deg"], 2),
                   inlier=round(r["inlier"], 3), margin=round(r["margin"], 3),
                   points=r["n_points"], prior=[round(v, 1) for v in prior],
                   fixes=CORE_LOC["fixes"], rejects=CORE_LOC["rejects"],
                   last=CORE_LOC.get("last"),
                   note="GET does not write the pose; the mission loop does")
