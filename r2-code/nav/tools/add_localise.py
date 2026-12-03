#!/usr/bin/env python3
"""Make the pose MEASURED, not accumulated. Adds scan-to-map localisation to
the CORE block as the pose source.

WHY, FROM THE 12:19 RUN
-----------------------
Everything fixed yesterday worked. The pose advanced from measured distance,
the planner committed, the leg counts were right. All of it was fed one rotten
number:

    asked +47, gyro +46, LiDAR  +6     <- 40 degrees out
    asked +41, gyro +40, LiDAR -18     <- SIGN FLIP
    asked +90, gyro +89, LiDAR +63
    asked -90, gyro -85, LiDAR -125

lidar_rotation() is a rotation-only scan-to-SCAN matcher: it searches for the
single angular shift that best aligns the current 360-bin vector against a
latched reference. It has no translation term. This chassis arcs ~143mm while
it turns, and close to an obstacle a small translation changes ranges
enormously - so the model is violated precisely when the rover is near the
thing it is avoiding.

_turn_checked writes that number into theta. Errors accumulate. By the end of
the run theta had reached +158, the rover asked itself for a -158 square-up,
and span until it timed out twice. It believed it was docked at (862,1052),
29mm from the zone centre, and sprayed there.

THE FIX
-------
Stop deriving the pose from deltas. Measure it.

fpms_localise matches the live scan against a MAP of the room, so translation
is a free parameter and x, y and theta all come out absolute. Measured on this
rover: 1.1mm/0.7mm/0.00deg repeatability, recovery from a prior displaced
280mm/20deg, 6mm error against a 25-minute-old map after an object had been
physically removed from the scene, 55ms per fix.

With an absolute pose a 40-degree turn error stops mattering: it is corrected
at the next fix instead of poisoning every downstream transform. The turn
controller, the planner, the dock and the dashboard are all unchanged - only
where _p5_odom gets its numbers changes.

The map is anchored at mission start, which asserts "the rover is HERE". That
assertion is checked against the start box and refused if it is obviously
false, because planning from a false start is the failure this whole exercise
has been chasing.
"""
import io

P = "tools/core_block.py"

HELPER = '''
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
    CORE_LOC["last"] = {"x": round(px, 1), "y": round(py, 1),
                        "deg": round(math.degrees(pt) % 360.0, 1),
                        "inlier": round(r["inlier"], 3),
                        "moved": round(jump, 1), "turned": round(dth, 1)}
    return True, ("pose (%.0f, %.0f) hdg %+.0f  [inlier %.2f, corrected "
                  "%.0fmm/%.0fdeg]" % (px, py, math.degrees(pt) % 360.0,
                                       r["inlier"], jump, dth))

'''

OLD_HEAD = '''    goal = (float(tc["x"]), float(tc["y"]))
    CORE["route"] = None
    CORE["keepout_serial"] = None
    t0 = time.time()
'''

NEW_HEAD = '''    goal = (float(tc["x"]), float(tc["y"]))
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
'''

OLD_POSE = '''        # ---- R3: a pose the geometry forbids is not a pose
        pose = _core_pose()'''

NEW_POSE = '''        # ---- MEASURE the pose. This is what makes a wrong turn survivable:
        # the error is corrected here instead of accumulating into theta.
        if _core_loc_ready() and step > 0:
            _fok, _fnote = _core_fix_pose()
            if _fok:
                _core_log("CORE fix: %s" % _fnote, "i")
            else:
                _core_log("CORE fix rejected: %s" % _fnote, "w")

        # ---- R3: a pose the geometry forbids is not a pose
        pose = _core_pose()'''


def main():
    s = io.open(P, encoding="utf-8").read()
    if "_core_fix_pose" in s:
        print("localisation already present")
        return 0
    for name, a in (("navigator", "# ---------------------------------------------------------------- navigator --"),
                    ("head", OLD_HEAD), ("pose", OLD_POSE)):
        if s.count(a) != 1:
            print("FAIL: %s anchor appears %d times" % (name, s.count(a)))
            return 1
    s = s.replace("# ---------------------------------------------------------------- navigator --",
                  HELPER + "\n# ---------------------------------------------------------------- navigator --", 1)
    s = s.replace(OLD_HEAD, NEW_HEAD, 1)
    s = s.replace(OLD_POSE, NEW_POSE, 1)
    io.open(P, "w", encoding="utf-8").write(s)
    import ast
    ast.parse(s)
    print("core_block: scan-to-map localisation added as the pose source, syntax OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
