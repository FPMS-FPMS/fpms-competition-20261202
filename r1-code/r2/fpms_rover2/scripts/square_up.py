#!/usr/bin/env python3
"""Square the rover up against FIXED LANDMARKS, not against its own turn count.

    python3 scripts/square_up.py --record   rover is square in the box: save
                                            where the landmarks are
    python3 scripts/square_up.py            measure only - how far off is it?
    python3 scripts/square_up.py --run      turn until square (within 1 deg)

WHY THIS EXISTS
---------------
Every heading the stack reports is a sum of measured turns. On 2026-09-27 M1
finished at +141.9 and `run_mission.py --square-up` said SQUARED UP at +89.8
- but mid-turn one scan-match reading jumped 8 deg the wrong way, and the
landmarks showed the rover was really at ~95. A -5 correction then
oscillated (-5.1, -4.2, +2.1, -4.1) and only a landmark check proved it had
landed. An integrated heading cannot see its own error. The landmarks can.

HOW
---
--record saves the landmarks visible from a square rover (x, y in the rover
frame, width). Later, the landmarks visible NOW are matched to that record
and a 2-D best-fit rotation between the two point sets is solved. Translation
is fitted too and thrown away: position does not change which way the rover
faces, so the answer holds wherever in the box it stands.

MATCHING is by the distances BETWEEN landmarks, which do not change when the
rover turns or moves, so it works from any heading - including 50 deg off
after a refused square-up. Every pairing of two recorded landmarks with two
current ones proposes a rotation; the proposal the most OTHER landmarks agree
with wins. So one object moved since the record (the tree was nudged ~250 mm
the day this was written) is outvoted, not averaged in.

It REFUSES rather than guesses: fewer than 2 landmarks agreeing, or a fit
residual over MAX_RESIDUAL_MM, and it will not turn.

A new script. Imports the proven modules, edits none of them.
"""
import argparse
import json
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

REF_PATH = os.path.expanduser("~/.fpms_square_ref.json")
TOL_DEG = 1.0              # done when the landmarks say this close
ITER_MAX = 5
SCANS = 5                  # a landmark must show in >= SEEN_MIN of these
SEEN_MIN = 3
LM_MIN_W, LM_MAX_W = 60.0, 320.0      # posts, pots, the obstacle - not walls
LM_MAX_RANGE = 2000.0
LM_MIN_RETURNS = 5
PAIR_TOL_MM = 60.0         # inter-landmark distance must agree this well
WIDTH_TOL_MM = 70.0
INLIER_MM = 80.0           # a landmark agrees with a proposal within this
MAX_RESIDUAL_MM = 60.0     # rms fit error above this = do not trust it
MIN_PAIR_SEP_MM = 250.0    # two landmarks this close give a poor angle
ROOM_STEP_MM = 50.0        # --make-room creeps forward this far per step
ROOM_FRONT_NEED = 380.0    # ...only while the scanner sees this much clear
                           # ahead (FRONT_STOP 300 + the step + margin)
MAX_SHIFT_MM = 900.0       # the rover is never further than this from where
                           # the reference was recorded. With only TWO
                           # landmarks the pair can match SWAPPED (obstacle<->
                           # tree) and fit just as well rotated 180 deg - the
                           # real data on 2026-09-27 answered -174.7 instead
                           # of +5.1 that way. Widths cannot split them (the
                           # tree read 211..256 wide that day). The swapped
                           # fit puts the rover ~1.4 m away on the far side of
                           # the landmarks, which is impossible in the box.


# ---------------------------------------------------------------- pure maths
def rot(p, th):
    c, s = math.cos(th), math.sin(th)
    return (c * p[0] - s * p[1], s * p[0] + c * p[1])


def fit_rotation(ref, cur):
    """Best rotation th (rad) and translation with cur ~= R(th) ref + t.

    Closed-form 2-D Procrustes on centred points. Returns (th, t, rms_mm).
    """
    n = len(ref)
    rcx = sum(p[0] for p in ref) / n
    rcy = sum(p[1] for p in ref) / n
    ccx = sum(p[0] for p in cur) / n
    ccy = sum(p[1] for p in cur) / n
    sxx = sxy = 0.0
    for (a, b) in zip(ref, cur):
        ax, ay = a[0] - rcx, a[1] - rcy
        bx, by = b[0] - ccx, b[1] - ccy
        sxx += ax * bx + ay * by
        sxy += ax * by - ay * bx
    th = math.atan2(sxy, sxx)
    rc = rot((rcx, rcy), th)
    t = (ccx - rc[0], ccy - rc[1])
    err = 0.0
    for (a, b) in zip(ref, cur):
        q = rot(a, th)
        err += (q[0] + t[0] - b[0]) ** 2 + (q[1] + t[1] - b[1]) ** 2
    return th, t, math.sqrt(err / n)


def sigma_deg(ref_pts, rms):
    """Rough 1-sigma of the fitted angle: residual over landmark spread.

    With two landmarks ~600 mm apart and ~10 mm of noise the angle is only
    good to ~1.5-2 deg; five spread around the rover get it under 0.5. So a
    thin reference is reported as thin rather than trusted to 1 deg.
    """
    n = len(ref_pts)
    cx = sum(p[0] for p in ref_pts) / n
    cy = sum(p[1] for p in ref_pts) / n
    spread = math.sqrt(sum((p[0] - cx) ** 2 + (p[1] - cy) ** 2
                           for p in ref_pts))
    # a 2-point fit has one spare degree of freedom, so rms understates it
    floor = 10.0 if n <= 2 else 0.0
    return math.degrees(max(rms, floor) / max(spread, 1.0)) * (1.4 if n <= 2 else 1.0)


def match(ref, cur):
    """Match recorded landmarks to current ones.

    ref, cur: lists of dicts {x, y, w}. Returns (pairs, th, t, rms) where
    pairs = [(ref_i, cur_j)], or None if nothing trustworthy.
    """
    best = None
    R = [(l["x"], l["y"]) for l in ref]
    C = [(l["x"], l["y"]) for l in cur]
    d = lambda p, q: math.hypot(p[0] - q[0], p[1] - q[1])
    for i in range(len(ref)):
        for j in range(len(ref)):
            if i == j or d(R[i], R[j]) < MIN_PAIR_SEP_MM:
                continue
            for a in range(len(cur)):
                if abs(ref[i]["w"] - cur[a]["w"]) > WIDTH_TOL_MM:
                    continue
                for b in range(len(cur)):
                    if a == b or abs(ref[j]["w"] - cur[b]["w"]) > WIDTH_TOL_MM:
                        continue
                    if abs(d(R[i], R[j]) - d(C[a], C[b])) > PAIR_TOL_MM:
                        continue
                    th, t, _ = fit_rotation([R[i], R[j]], [C[a], C[b]])
                    # who else agrees with this proposal?
                    pairs, used = [], set()
                    for k in range(len(ref)):
                        q = rot(R[k], th)
                        q = (q[0] + t[0], q[1] + t[1])
                        near, nd = None, INLIER_MM
                        for m in range(len(cur)):
                            if m in used:
                                continue
                            if abs(ref[k]["w"] - cur[m]["w"]) > WIDTH_TOL_MM:
                                continue
                            dd = d(q, C[m])
                            if dd < nd:
                                near, nd = m, dd
                        if near is not None:
                            pairs.append((k, near))
                            used.add(near)
                    if len(pairs) < 2:
                        continue
                    th2, t2, rms = fit_rotation([R[k] for k, _ in pairs],
                                                [C[m] for _, m in pairs])
                    shift = math.hypot(t2[0], t2[1])  # = how far the rover moved
                    if shift > MAX_SHIFT_MM:
                        continue
                    # most agreement first; then the SMALLER move, then the
                    # tighter fit - so a tie between a real and a mirrored
                    # answer goes to the one where the rover stayed put
                    key = (len(pairs), -round(shift / 50.0), -rms)
                    if best is None or key > best[0]:
                        best = (key, pairs, th2, t2, rms)
    if best is None:
        return None
    return best[1], best[2], best[3], best[4]


# ------------------------------------------------------------------ sensing
def landmarks(perc, chassis):
    """Stable landmark clusters, median of SCANS scans, rover frame (mm)."""
    from fpms_rover2 import geometry as G
    tracks = []                        # [[(x, y, w), ...], ...]
    for _ in range(SCANS):
        s = chassis.fresh_scan(timeout=4.0)
        if s is None:
            continue
        for (b, r, w, n) in perc.clusters(s):
            if n < LM_MIN_RETURNS or r > LM_MAX_RANGE:
                continue
            if not (LM_MIN_W <= w <= LM_MAX_W):
                continue
            # the cluster range is the visible SURFACE; move to the centre so
            # the same object gives the same point from any viewing angle
            rc = r + w / 2.0
            x = rc * math.cos(math.radians(G.norm_deg(b)))
            y = rc * math.sin(math.radians(G.norm_deg(b)))
            for tr in tracks:
                mx = sum(p[0] for p in tr) / len(tr)
                my = sum(p[1] for p in tr) / len(tr)
                if math.hypot(x - mx, y - my) < 90.0:
                    tr.append((x, y, w))
                    break
            else:
                tracks.append([(x, y, w)])
    out = []
    for tr in tracks:
        if len(tr) < SEEN_MIN:
            continue
        xs = sorted(p[0] for p in tr)
        ys = sorted(p[1] for p in tr)
        ws = sorted(p[2] for p in tr)
        mid = len(tr) // 2
        out.append({"x": xs[mid], "y": ys[mid], "w": ws[mid], "seen": len(tr)})
    return out


def describe(l):
    return "%+6.1f deg %5.0f mm  %3.0f wide" % (
        math.degrees(math.atan2(l["y"], l["x"])), math.hypot(l["x"], l["y"]),
        l["w"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--record", action="store_true",
                    help="the rover IS square now: save the landmarks")
    ap.add_argument("--run", action="store_true", help="turn until square")
    ap.add_argument("--ref", default=REF_PATH)
    ap.add_argument("--make-room", type=float, default=0.0, metavar="MM",
                    help="if a turn is refused for body clearance, creep "
                         "FORWARD up to this far in %.0f mm steps (only while "
                         "the front is clear) and try again. M1 ends at HOME "
                         "with its rear-right corner ~20 mm off the box and "
                         "needs a 62 deg swing - on 2026-09-27 that refused "
                         "twice in a row with 969 mm free in front."
                         % ROOM_STEP_MM)
    a = ap.parse_args()

    t0 = time.time()

    def log(*args):
        msg = " ".join(str(x) for x in args)
        stamp = "%s %6.1fs " % (time.strftime("%H:%M:%S"), time.time() - t0)
        for line in msg.split("\n"):
            print(stamp + line, flush=True)

    import rclpy
    from fpms_rover2 import ros_node as R
    from fpms_rover2.estimator import PoseEstimator
    from fpms_rover2.motion import StrongTurn, StraightDrive
    from fpms_rover2 import safety as S

    rclpy.init()
    node = R.RoverNode()
    chassis = R.Chassis(node, log=log)
    pose = PoseEstimator()
    perc = R.Perception(node, pose, log=log)
    act = R.Actuators(node, log=log)
    chassis.pump(1.0)
    armed = False
    try:
        if node.estop.blocking() and a.run:
            log("ESTOP LATCHED - restart fpms-cored first. Not turning.")
            return 1

        lms = landmarks(perc, chassis)
        log("landmarks visible now (%d):" % len(lms))
        for l in lms:
            log("   " + describe(l) + "  (%d/%d scans)" % (l["seen"], SCANS))

        if a.record:
            if len(lms) < 2:
                log("REFUSING to record: need at least 2 landmarks, saw %d"
                    % len(lms))
                return 1
            with open(a.ref + ".tmp", "w") as f:
                json.dump({"recorded": time.strftime("%Y-%m-%d %H:%M:%S"),
                           "landmarks": lms}, f, indent=1)
            os.replace(a.ref + ".tmp", a.ref)
            log("RECORDED %d landmarks as SQUARE -> %s" % (len(lms), a.ref))
            log("Re-record whenever the rover is re-placed square in the box")
            log("or the arena objects are moved for good.")
            return 0

        try:
            ref = json.load(open(a.ref))
        except Exception as e:
            log("no reference at %s (%s) - place the rover square in the box"
                % (a.ref, e))
            log("and run with --record first.")
            return 1
        log("reference: %d landmarks, recorded %s"
            % (len(ref["landmarks"]), ref.get("recorded")))

        turn = None
        drive = None
        room_used = 0.0
        for it in range(1, ITER_MAX + int(a.make_room // ROOM_STEP_MM) + 1):
            if it > 1:
                lms = landmarks(perc, chassis)
                log("   (%.0f mm of room made so far)" % room_used
                    if room_used else "")
            m = match(ref["landmarks"], lms)
            if m is None:
                log("CANNOT MATCH the landmarks to the reference - not turning.")
                log("Something moved, or the rover is somewhere it cannot see")
                log("them. Square it by hand and --record again.")
                return 1
            pairs, th, t, rms = m
            off = math.degrees(th)
            sig = sigma_deg([(ref["landmarks"][k]["x"], ref["landmarks"][k]["y"])
                             for k, _ in pairs], rms)
            log("check %d: %d landmarks agree, fit %.0f mm rms -> rover is "
                "%+.1f +-%.1f deg from square (%s), %.0f mm fwd / %.0f mm left "
                "of the recorded spot" % (it, len(pairs), rms, -off, sig,
                                          "LEFT" if off < 0 else "RIGHT",
                                          -t[0], -t[1]))
            if sig > TOL_DEG:
                log("   NOTE: only %d landmarks agree, so this is good to about"
                    " +-%.1f deg, not +-%.1f. --record again with more of the"
                    " arena in view." % (len(pairs), sig, TOL_DEG))
            if rms > MAX_RESIDUAL_MM:
                log("   fit too loose (%.0f > %.0f mm) - not trusting it"
                    % (rms, MAX_RESIDUAL_MM))
                return 1
            if abs(off) <= TOL_DEG:
                log("SQUARE: %+.1f deg by the landmarks" % -off)
                return 0
            if not a.run:
                log("(measure only - --run to turn %+.1f deg)" % off)
                return 0
            if not armed:
                if not act.arm(True):
                    log("could not arm")
                    return 1
                armed = True
                turn = StrongTurn(chassis, pose, log=log)
            ok, _, why = turn.by(off, "square on the landmarks")
            if not ok:
                cramped = "body clearance" in why
                if not (cramped and room_used + ROOM_STEP_MM <= a.make_room):
                    log("   TURN STOPPED: %s" % why)
                    if cramped and a.make_room <= 0:
                        log("   (--make-room 150 would creep forward to get "
                            "room first)")
                    return 1
                s = chassis.fresh_scan(timeout=4.0)
                ahead = None if s is None else S.corridor_clear_mm(
                    s.ranges, s.angle_min, s.angle_increment, s.range_max,
                    0.0, S.CORRIDOR_HALF_MM, 3000.0)
                if ahead is not None and ahead < ROOM_FRONT_NEED:
                    log("   TURN STOPPED (%s) and only %.0f mm clear ahead - "
                        "boxed in, not creeping" % (why, ahead))
                    return 1
                log("   no room to turn (%s) - making room: forward %.0f mm "
                    "(%.0f used of %.0f, front clear %s)"
                    % (why, ROOM_STEP_MM, room_used, a.make_room,
                       "%.0f mm" % ahead if ahead else "3000+ mm"))
                if drive is None:
                    drive = StraightDrive(chassis, pose, log=log)
                okd, moved, dwhy = drive.go(ROOM_STEP_MM, label="make room")
                room_used += moved
                if not okd:
                    log("   could not make room: %s" % dwhy)
                    return 1
                continue
        log("NOT SQUARE after the correction budget - check it by eye")
        return 1
    finally:
        try:
            chassis.stop()
            if armed:
                act.arm(False)
        except Exception:
            pass
        try:
            node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    sys.exit(main())
