#!/usr/bin/env python3
"""Append edit F to patch_core.py: make the dashboard preview and the driven
route come from the same planner.

Previously the console preview came from plan_route/A* while missions drove
sr_pick_mid, so the operator was shown a route that would never be taken.
"""
import io

P = "tools/patch_core.py"

OLD = 'def plan_route(target):\n    pts = scan_points(True)\n'

NEW = '''def plan_route(target):
    """Plan through the CORE planner, so the route the dashboard DRAWS is the
    route the rover DRIVES.

    These used to be different code paths: the console preview came from this
    A* pipeline while missions drove sr_pick_mid, so the operator was shown a
    route that would never be taken. One planner now, one answer. The old body
    is kept below and is still used if CORE is unavailable.
    """
    if CORE_OK and CORE_NAV:
        _tc = TARGET_COORDS.get(target)
        if not _tc:
            return {"ok": False, "msg": "unknown target", "path": [], "blocked": []}
        _pose = _core_pose()
        if not _CORE.pose_is_possible(_pose[0], _pose[1]):
            _m2 = "pose (%.0f,%.0f) is impossible - not planning" % (_pose[0], _pose[1])
            return {"ok": False, "msg": _m2, "path": [], "blocked": []}
        _obs = _core_obstacles_arena()
        _kps = _core_keepouts()
        _res = _CORE.plan(_pose, (float(_tc["x"]), float(_tc["y"])), _obs, _kps)
        _js = []
        for (_ax, _ay) in _res.get("path", []):
            _px, _py = _CORE.arena_to_robot(_ax, _ay, _pose)
            _js.append({"x": round(_px, 1), "y": round(_py, 1)})
        # "blocked" is telemetry only now. It no longer gates whether A* runs,
        # which is what let an obstacle off the direct line be ignored entirely.
        _cm = _res.get("costmap")
        _bl = []
        if _cm is not None:
            for (_ox, _oy) in _cm.obstacles[:40]:
                _bl.append({"x": round(_ox, 1), "y": round(_oy, 1)})
        if _res.get("ok"):
            _msg = "CORE: " + _res.get("note", "")
        else:
            _msg = "CORE REFUSED: " + _res.get("note", "")
        with lock:
            S["route_path"] = _js
            S["blocked_points"] = []
            S["route_msg"] = _msg
        event("PLAN %s: %s (%d scan pts, %d keepouts)"
              % (target, _res.get("note", ""), len(_obs), len(_kps)),
              "k" if _res.get("ok") else "e")
        return {"ok": bool(_res.get("ok")), "msg": _msg,
                "path": _js, "blocked": _bl}

    pts = scan_points(True)
'''

ANCHOR = 'EDITS.append((\n    """    if target == "home":'

BLOCK = ('# ---- F: dashboard preview and driven route are the same planner -------\n'
         'EDITS.append((\n'
         '    ' + repr(OLD) + ',\n'
         '    ' + repr(NEW) + '))\n\n')


def main():
    s = io.open(P, encoding="utf-8").read()
    if "edit F" in s or "same planner" in s:
        print("edit F already present")
        return 0
    if s.count(ANCHOR) != 1:
        print("FAIL: anchor appears %d times" % s.count(ANCHOR))
        return 1
    s = s.replace(ANCHOR, BLOCK + ANCHOR, 1)
    io.open(P, "w", encoding="utf-8").write(s)
    import ast
    ast.parse(s)
    print("edit F appended to %s, syntax OK" % P)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
