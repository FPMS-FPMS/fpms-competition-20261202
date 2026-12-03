#!/usr/bin/env python3
"""Build fpms_rover2_fixed.py = INTERNATIONALS_ROVER2 + the fundamental rules.

Five edits and one inserted block. Every edit is anchored on exact text, and
the result is verified by reconstructing the base from it byte-for-byte.

  A  odom_loop stops integrating the board's velocity into x/y        (R1)
  B  _fwd advances the pose by the distance it actually MEASURED      (R1)
  C  _autonav writes its LiDAR-measured turn into theta               (R2)
  D  the mission dispatches to core_navigate                          (R4,R5)
  E  the CORE block is inserted before app.run()

WHY A AND B GO TOGETHER
-----------------------
A alone would freeze the pose. B alone would double-count. The board is
addressed as CARTYPE_X3 (mecanum) on a skid-steer chassis, so its vx reports
an in-place spin as translation (~3mm phantom y per degree - measured -111mm,
-44mm, -40mm on three logged turns) and over-reads a straight leg by ~31%
(logged: drove 138mm, odom moved 181mm). _fwd already returns a measured
encoder distance. Use the measurement; drop the derived number.
"""
import difflib
import hashlib
import io
import os
import py_compile
import sys

BASE_MD5 = "96aa5b7199075420680f121fd7fb2520"
HOME = os.path.expanduser("~")
BASE = os.path.join(HOME, "INTERNATIONALS_ROVER2.py")
BLOCK = os.path.join(HOME, "nav", "tools", "core_block.py")
OUT = os.path.join(HOME, "fpms_rover2_fixed.py")
GUARD = "if __name__ == '__main__':"

EDITS = []

# ---- A: stop integrating board velocity into x/y ---------------------------
EDITS.append((
    """                _p5_odom["x"] += vx_mm * math.sin(_p5_odom["theta"]) * dt
                _p5_odom["y"] += vx_mm * math.cos(_p5_odom["theta"]) * dt""",
    """                # RULE 1: POSITION CHANGES ONLY FROM A MEASURED DISTANCE.
                # vx comes from the board's forward kinematics, and the board
                # is addressed as CARTYPE_X3 (mecanum) while this chassis is a
                # skid-steer - so an in-place spin is reported as translation.
                # Measured from the logs: a turn injects ~3mm of phantom y per
                # degree (-111mm, -44mm, -40mm on three consecutive turns with
                # no drive commanded), and a straight leg over-reads by ~31%
                # (drove 138mm, odom moved 181mm). Nothing guarded it: there is
                # a careful glitch rejecter on the yaw channel, which is
                # switched off, and none at all on the velocity channel, which
                # is switched on. _fwd now advances the pose by the distance it
                # actually measured instead. Set ODOM_INTEGRATE_XY True to
                # restore the old behaviour.
                if ODOM_INTEGRATE_XY:
                    _p5_odom["x"] += vx_mm * math.sin(_p5_odom["theta"]) * dt
                    _p5_odom["y"] += vx_mm * math.cos(_p5_odom["theta"]) * dt"""))

EDITS.append((
    "ODOM_INTEGRATE_THETA = False",
    """ODOM_INTEGRATE_THETA = False
# Position is advanced by _fwd from a MEASURED encoder distance, not by
# integrating the board's velocity. See RULE 1 in odom_loop.
ODOM_INTEGRATE_XY = False"""))

# ---- B: _fwd advances the pose from the measured distance ------------------
EDITS.append((
    """        _cap = max(12.0, abs(mm) / 45.0 + 5.0)
        while time.time()-t0<_cap:
            if stop_requested: _stp(); return 0.0,"STOP"
            e=_enc()
            dm=(sum(abs(e[i]-e0[i]) for i in range(4))/4.0*_TKMM) if e else 0.0""",
    """        _cap = max(12.0, abs(mm) / 45.0 + 5.0)
        _odm=[0.0]     # distance already folded into the pose
        while time.time()-t0<_cap:
            if stop_requested: _stp(); return 0.0,"STOP"
            e=_enc()
            dm=(sum(abs(e[i]-e0[i]) for i in range(4))/4.0*_TKMM) if e else 0.0
            # RULE 1: advance the pose by what was MEASURED, along the heading
            # the LiDAR last established. Incremental so the dashboard tracks
            # the rover live, and so a leg that stops early still leaves the
            # pose correct - unlike returning a requested distance, which is
            # how a timed-out leg used to report full success.
            if dm > _odm[0]:
                _dd = dm - _odm[0]; _odm[0] = dm
                _sg = -1.0 if rev else 1.0
                with _odom_lock:
                    _p5_odom["x"] += _sg*_dd*_m.sin(_p5_odom["theta"])
                    _p5_odom["y"] += _sg*_dd*_m.cos(_p5_odom["theta"])"""))

# ---- C: _autonav must write its measured turn into theta -------------------
EDITS.append((
    """            _act=0.0
            if abs(bearing) > AUTONAV_TURN_TOL_DEG:
                _act=_spin(bearing)""",
    """            _act=0.0
            if abs(bearing) > AUTONAV_TURN_TOL_DEG:
                _act=_spin(bearing)
                # RULE 2: a measured angle is always written back. This single
                # line is the difference between the missions that worked and
                # the one that did not. _spin returns an accurate LiDAR-measured
                # rotation and _autonav - alone among fourteen turn call sites -
                # discarded it, so theta stayed 0.00 while the rover physically
                # rotated ~139deg. Every frame transform then degraded to the
                # identity: marker bearings stopped responding to turns, so it
                # re-aimed forever; obstacles were placed as if it faced +Y; and
                # the keepout was projected unrotated, defending empty space.
                if _act:
                    with _odom_lock:
                        _p5_odom["theta"] += _m.radians(_act)"""))

# ---- D: dispatch to the committed-route navigator --------------------------
# ---- F: dashboard preview and driven route are the same planner -------
EDITS.append((
    'def plan_route(target):\n    pts = scan_points(True)\n',
    'def plan_route(target):\n    """Plan through the CORE planner, so the route the dashboard DRAWS is the\n    route the rover DRIVES.\n\n    These used to be different code paths: the console preview came from this\n    A* pipeline while missions drove sr_pick_mid, so the operator was shown a\n    route that would never be taken. One planner now, one answer. The old body\n    is kept below and is still used if CORE is unavailable.\n    """\n    if CORE_OK and CORE_NAV:\n        _tc = TARGET_COORDS.get(target)\n        if not _tc:\n            return {"ok": False, "msg": "unknown target", "path": [], "blocked": []}\n        _pose = _core_pose()\n        if not _CORE.pose_is_possible(_pose[0], _pose[1]):\n            _m2 = "pose (%.0f,%.0f) is impossible - not planning" % (_pose[0], _pose[1])\n            return {"ok": False, "msg": _m2, "path": [], "blocked": []}\n        _obs = _core_obstacles_arena()\n        _kps = _core_keepouts()\n        _res = _CORE.plan(_pose, (float(_tc["x"]), float(_tc["y"])), _obs, _kps)\n        _js = []\n        for (_ax, _ay) in _res.get("path", []):\n            _px, _py = _CORE.arena_to_robot(_ax, _ay, _pose)\n            _js.append({"x": round(_px, 1), "y": round(_py, 1)})\n        # "blocked" is telemetry only now. It no longer gates whether A* runs,\n        # which is what let an obstacle off the direct line be ignored entirely.\n        _cm = _res.get("costmap")\n        _bl = []\n        if _cm is not None:\n            for (_ox, _oy) in _cm.obstacles[:40]:\n                _bl.append({"x": round(_ox, 1), "y": round(_oy, 1)})\n        if _res.get("ok"):\n            _msg = "CORE: " + _res.get("note", "")\n        else:\n            _msg = "CORE REFUSED: " + _res.get("note", "")\n        with lock:\n            S["route_path"] = _js\n            S["blocked_points"] = []\n            S["route_msg"] = _msg\n        event("PLAN %s: %s (%d scan pts, %d keepouts)"\n              % (target, _res.get("note", ""), len(_obs), len(_kps)),\n              "k" if _res.get("ok") else "e")\n        return {"ok": bool(_res.get("ok")), "msg": _msg,\n                "path": _js, "blocked": _bl}\n\n    pts = scan_points(True)\n'))

EDITS.append((
    """    if target == "home":
        if SIMPLE_ROUTE:
            return _simple_home()
        return _return_home()
""",
    """    if CORE_NAV and CORE_OK:
        # RULES 4 and 5: the costmap is always built, A* always runs, and the
        # route chosen is committed to. home routes through here as well - the
        # alternative solves the way back geometrically from odometry, which is
        # exactly the number that cannot be trusted.
        if not core_navigate(target,
                             lambda _mm: _fwd(_mm, target, arrive=False,
                                              duty=SR_DRIVE_DUTY),
                             _turn_checked,
                             lambda: stop_requested,
                             reverse=lambda _mm: _fwd(_mm, target, rev=True,
                                                      arrive=False,
                                                      duty=SR_DRIVE_DUTY)):
            _stp()
            return False
        event("P5 CORE route done -> final approach", "k")
        return _face_and_drive(target)

    if target == "home":
        if SIMPLE_ROUTE:
            return _simple_home()
        return _return_home()
"""))


def main():
    src = io.open(BASE, encoding="utf-8").read()
    md5 = hashlib.md5(src.encode("utf-8")).hexdigest()
    if md5 != BASE_MD5:
        print("FAIL: base md5 %s != %s - refusing" % (md5, BASE_MD5))
        return 1
    print("base verified: %s (%d lines)" % (md5, src.count("\n") + 1))


    # ---- G: the last dead-ESP spray path (dashboard ERROR box noise) ----------
    _pm_i = src.index("def fpms_pump_off():")
    _pm_j = src.index("\n\n\n", _pm_i)
    EDITS.append((src[_pm_i:_pm_j], 'def fpms_pump_off():\n    """Stop the pumps via waterd, which owns them.\n\n    This used to open ESP_PORT directly. That constant carries a stray\n    "-port0" the real symlink does not have, so it raised FileNotFoundError\n    and printed "[SPRAY] Cannot open ESP" into the dashboard ERROR box on\n    every mission - which reads like a failed mission and is not one.\n    waterd\'s spray self-terminates after its ms, so this is belt and braces.\n    """\n    import json as _js\n    import urllib.request as _ur\n    try:\n        req = _ur.Request("http://127.0.0.1:8087/stop", method="POST")\n        with _ur.urlopen(req, timeout=10) as r:\n            _js.loads(r.read().decode())\n        return True\n    except Exception:\n        return False'))

    out = src
    for i, (old, new) in enumerate(EDITS):
        if out.count(old) != 1:
            print("FAIL: edit %d anchor appears %d times" % (i, out.count(old)))
            return 1
        out = out.replace(old, new, 1)
    print("applied %d anchored edits" % len(EDITS))

    block = io.open(BLOCK, encoding="utf-8").read()
    if out.count(GUARD) != 1:
        print("FAIL: %d __main__ guards" % out.count(GUARD))
        return 1
    head, tail = out.split(GUARD, 1)
    out = head + block + "\n\n" + GUARD + tail
    io.open(OUT, "w", encoding="utf-8").write(out)

    try:
        py_compile.compile(OUT, doraise=True, cfile="/tmp/corecheck.pyc")
        print("syntax check: OK")
    except py_compile.PyCompileError as e:
        print("FAIL: %s" % e)
        return 1

    # reconstruct the base: undo the block, then each edit, in reverse
    back = out.replace(block + "\n\n" + GUARD, GUARD, 1)
    for (old, new) in reversed(EDITS):
        back = back.replace(new, old, 1)
    if back != src:
        print("FAIL: something outside the intended edits changed")
        return 1
    print("every byte outside the edits is identical to the base: OK")

    after = out.split(GUARD, 1)[1]
    stray = [l for l in after.splitlines()
             if l.startswith("def ") or l.startswith("class ")]
    if stray:
        print("FAIL: definitions stranded after app.run(): %s" % stray)
        return 1
    print("nothing stranded after app.run(): OK")

    for need, why in (("VIA WATERD", "the spray fix"),
                      ("ODOM_INTEGRATE_XY", "the odometry rule"),
                      ("core_navigate", "the committed-route navigator"),
                      ("RULE 2", "the theta write-back")):
        if need not in out:
            print("FAIL: %s is missing from the output" % why)
            return 1
    print("spray fix, odom rule, navigator and theta write-back all present: OK")

    d = list(difflib.unified_diff(src.splitlines(), out.splitlines(),
                                  lineterm="", n=0))
    add = sum(1 for l in d if l.startswith("+") and not l.startswith("+++"))
    rem = sum(1 for l in d if l.startswith("-") and not l.startswith("---"))
    print("diff vs base: +%d/-%d lines" % (add, rem))
    print("wrote %s" % OUT)
    return 0


if __name__ == "__main__":
    sys.exit(main())
