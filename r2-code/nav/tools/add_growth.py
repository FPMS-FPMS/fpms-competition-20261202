#!/usr/bin/env python3
"""Grow the map while driving, and back up instead of turning around.

EVIDENCE (12:38 run)
--------------------
OUTBOUND WORKED for the first time: "DOCKED M2 at (865,1076) hdg +4, 15mm from
zone centre", with the localiser correcting 20-50mm every step.

THE RETURN FAILED, and every line says why:

    CORE fix rejected: match too weak (inlier 0.37)
    CORE fix rejected: match too weak (inlier 0.41)
    ... every single fix on the way home, rejected ...

The map is anchored at HOME and contains only what is visible FROM HOME. At M2,
900mm away, the rover is looking at a different world - surfaces that were
occluded, walls at new angles, the far end of the room it could not see before.
The match collapses, every fix is thrown away, and the return runs on the same
dead reckoning that has failed every time. Watch the inlier decay on the way
out: 0.96, 0.92, 0.87, 0.59, 0.72, 0.63, 0.56, then rejected. It was already
dying before it turned round.

When it eventually staggered back into view of the original map it reported
"corrected 329mm/21deg" - that is how lost it was.

FIX 1: GROW THE MAP.
Every confident fix folds newly-seen surfaces into the map, so by the time the
rover reaches M2 the map covers the whole route and the return matches. Growth
is gated on a HIGH inlier (0.75), not the acceptance threshold: a map that
absorbs points placed by a mediocre fix corrupts itself permanently, which is
the classic way a SLAM front end fails silently. The field is rebuilt only when
enough new points have accumulated, because rebuilding is the expensive part.

FIX 2: REVERSE INSTEAD OF TURNING AROUND.
The return began with "asked -164" - and that turn could not be verified
("LiDAR could not verify (weak match ratio 0.75) - trusting gyro"), then later
"turn: timeout at 139/161 deg". Big turns are where this chassis is worst: it
arcs ~143mm while turning, the scan-to-scan matcher's pure-rotation assumption
breaks hardest, and the gyro takes over. So do not turn around. The LiDAR sees
all 360 degrees; the rear is exactly as visible as the front. Drive backwards.
"""
import io

P = "tools/core_block.py"

GROWTH = '''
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

'''

OLD_BUILD = '''    CORE_LOC["field"] = field
    CORE_LOC["loc"] = _FL.Localiser(field)
    CORE_LOC["anchor"] = tuple(anchor)
    CORE_LOC["fixes"] = 0
    CORE_LOC["rejects"] = 0'''
NEW_BUILD = '''    CORE_LOC["field"] = field
    CORE_LOC["loc"] = _FL.Localiser(field)
    CORE_LOC["anchor"] = tuple(anchor)
    CORE_LOC["fixes"] = 0
    CORE_LOC["rejects"] = 0
    CORE_LOC["cloud"] = cloud
    CORE_LOC["keys"] = set((int(x // CORE_LOC_GROW_CELL),
                            int(y // CORE_LOC_GROW_CELL)) for x, y in cloud)
    CORE_LOC["pending"] = 0
    CORE_LOC["grown"] = 0'''

OLD_FIXEND = '''    CORE_LOC["fixes"] += 1
    CORE_LOC["last"] = {"x": round(px, 1), "y": round(py, 1),'''
NEW_FIXEND = '''    CORE_LOC["fixes"] += 1
    _added = _core_map_grow(rng, (px, py, pt), r["inlier"])
    if _added:
        CORE_LOC["grown"] = CORE_LOC.get("grown", 0) + _added
    CORE_LOC["last"] = {"x": round(px, 1), "y": round(py, 1),'''

OLD_NOTE = '''    return True, ("pose (%.0f, %.0f) hdg %+.0f  [inlier %.2f, corrected "
                  "%.0fmm/%.0fdeg]" % (px, py, math.degrees(pt) % 360.0,
                                       r["inlier"], jump, dth))'''
NEW_NOTE = '''    return True, ("pose (%.0f, %.0f) hdg %+.0f  [inlier %.2f, corrected "
                  "%.0fmm/%.0fdeg, map %d pts +%d]"
                  % (px, py, math.degrees(pt) % 360.0, r["inlier"], jump, dth,
                     len(CORE_LOC.get("cloud", [])), _added))'''

OLD_TURN = '''        if abs(brg) > CORE_TURN_TOL_DEG:
            # R2: _turn_checked measures with the LiDAR AND writes theta back.
            act = turn("core%d" % step, brg)'''
NEW_TURN = '''        # Never turn around. A >120deg turn is where this chassis is worst:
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
            act = turn("core%d" % step, brg)'''


def main():
    s = io.open(P, encoding="utf-8").read()
    if "_core_map_grow" in s:
        print("already present")
        return 0
    anchors = [("growth", "def _core_loc_ready():"), ("build", OLD_BUILD),
               ("fixend", OLD_FIXEND), ("note", OLD_NOTE), ("turn", OLD_TURN)]
    for name, a in anchors:
        if s.count(a) != 1:
            print("FAIL: %s anchor appears %d times" % (name, s.count(a)))
            return 1
    s = s.replace("def _core_loc_ready():", GROWTH + "\ndef _core_loc_ready():", 1)
    s = s.replace(OLD_BUILD, NEW_BUILD, 1)
    s = s.replace(OLD_FIXEND, NEW_FIXEND, 1)
    s = s.replace(OLD_NOTE, NEW_NOTE, 1)
    s = s.replace(OLD_TURN, NEW_TURN, 1)
    # reverse callback + constant
    s = s.replace("CORE_TIMEOUT_S = 150.0",
                  "CORE_TIMEOUT_S = 150.0\nCORE_REVERSE_DEG = 120.0"
                  "   # beyond this, back up rather than turn around", 1)
    s = s.replace("def core_navigate(tgt, drive, turn, stopped):",
                  "def core_navigate(tgt, drive, turn, stopped, reverse=None):", 1)
    # _added must exist even when growth is off
    s = s.replace("    CORE_LOC[\"fixes\"] += 1\n    _added = _core_map_grow(",
                  "    CORE_LOC[\"fixes\"] += 1\n    _added = _core_map_grow(", 1)
    io.open(P, "w", encoding="utf-8").write(s)
    import ast
    ast.parse(s)
    print("core_block: map growth + reverse-instead-of-turnaround, syntax OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
