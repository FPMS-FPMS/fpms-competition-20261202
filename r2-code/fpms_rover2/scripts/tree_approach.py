#!/usr/bin/env python3
"""Turn LEFT onto the tree, drive up to 200 mm off it, spray, come back.

    python3 scripts/tree_approach.py          check only, moves NOTHING
    python3 scripts/tree_approach.py --run    do it
      --stop-mm 200   BODY-to-surface gap to stop at
      --no-return     spray and stay there

OPERATOR SPEC 2026-09-27: "turn left until it sees the tree, and go forward
and stop 200MM away, spray, and return. simple". A NEW SCRIPT: it imports the
proven modules and edits none of them.

UNITS - THE MISTAKE THIS FILE WAS REWRITTEN TO FIX
--------------------------------------------------
S.corridor_clear_mm returns SCANNER-to-object distance along the corridor,
not body clearance. The scanner is G.LIDAR_TO_FRONT_MM (200) behind the nose,
so body gap = scanner reading - 200. The first draft treated the reading as
body gap and would have stopped with the nose ON the tree. Everything below
converts explicitly: *_scan for scanner distances, *_body for body gaps.

The forward guard S.FRONT_STOP_MM (300) is a SCANNER distance, i.e. it fires
at 100 mm of body gap. A 200 mm body stop (scanner 400) is outside it, so the
approach is one ordinary guarded leg - no stepping around the guard.

THE LANE
--------
Aiming dead at the tree's centre put the obstacle 165 mm off the centreline
(35 mm of real side clearance), exactly on the 165 mm guard corridor edge, so
the forward guard would call it "in the path" and stop beside it. Rather than
narrow the guard, the leg is aimed a few degrees off the tree's centre, away
from whatever is in the lane, just far enough to give LANE_MARGIN_MM beyond
the corridor. The offset is only accepted while the tree still fills the
nose at the end (its centre within TREE_AIM_SLACK of the leg line), and a
small turn centres it before spraying. If no offset works, it refuses.

THE CAMERA
----------
Logged as a cross-check only. It called the target 'toothbrush' and
'fire-like' today, ~12 deg off the LiDAR, and it faces up at the room. If it
steered, a mis-detection would become a drive command.
"""
import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import rclpy

from fpms_rover2 import geometry as G
from fpms_rover2 import safety as S
from fpms_rover2.estimator import PoseEstimator
from fpms_rover2.motion import StrongTurn, StraightDrive, TURN_TOL_DEG
from fpms_rover2 import ros_node as R
from fpms_rover2.mission import SPRAY_MS, SPRAY_SETTLE_S, SPRAY_HOLD_EXTRA_S

FRONT = G.LIDAR_TO_FRONT_MM            # 200: scanner -> nose
STOP_BODY_MM = 200.0                   # operator: stop 200 mm off the tree
LANE_MARGIN_MM = 15.0                  # beyond the guard corridor. Was 25: the
                                       # turn onto the tree moves the body ~10 mm
                                       # (trap 9) and 25 then refused a lane with
                                       # 54 mm of real body clearance. The stack's
                                       # own 165 mm guard stays on while driving.
MAX_OFFSET_DEG = 12.0
TREE_AIM_SLACK = 0.85                  # leg line must pass within 85% of the
                                       # tree's half-width of its centre
NOSE_TOL_DEG = 2.0
EXTRA_AIM_DEG = 2.0                    # OPERATOR 2026-09-27: "turn a couple
                                       # degrees more". Added on top of the
                                       # planned offset, AWAY from whatever set
                                       # it, for more room past the obstacle -
                                       # and more room on the reverse, where
                                       # the floor lane is 205 mm, not 165.
CENTRE_TOL_DEG = 2.5                   # final centring before the spray
LEFT_OF_DEG = 5.0                      # at the start the tree is LEFT of this
TRACK_GATE_DEG = 20.0
SWEEP_STEP_DEG = 20.0
TURN_STEPS_MAX = 14
MAX_TURN_DEG = 180.0
TREE_MIN_W, TREE_MAX_W = 40.0, 320.0
TREE_MIN_RETURNS = 5
SEARCH_MAX_MM = 2200.0


def scan_pts(chassis, n=3):
    """(x, y) in the rover frame, mm, x forward, y LEFT, from n fresh scans."""
    out = []
    for _ in range(n):
        s = chassis.fresh_scan(timeout=4.0)
        if s is None:
            continue
        for i, d in enumerate(s.ranges):
            if d and 0.17 < d < s.range_max and d * 1000 < 3000:
                a = s.angle_min + i * s.angle_increment
                out.append((d * 1000 * math.cos(a), d * 1000 * math.sin(a)))
    return out


def find_tree(perc, chassis, left_of=None, near_bearing=None):
    """(bearing, range_scan, width, n) or None.

    left_of: only LEFT of this - what is dead ahead at the start is NOT it
    (on 2026-09-27 that was the obstacle at -7 deg / 500 mm; the tree was at
    +18.5 deg / 1100 mm). near_bearing: TRACKING - once acquired, follow it
    and never re-choose, so a swing cannot hop onto the obstacle.
    """
    s = chassis.fresh_scan(timeout=4.0)
    if s is None:
        return None
    best = None
    for (b, r, w, n) in perc.clusters(s):
        b = G.norm_deg(b)
        if r > SEARCH_MAX_MM or n < TREE_MIN_RETURNS:
            continue
        if not (TREE_MIN_W <= w <= TREE_MAX_W):
            continue
        if left_of is not None and b <= left_of:
            continue
        if near_bearing is not None:
            key = abs(G.diff_deg(b, near_bearing))
            if key > TRACK_GATE_DEG:
                continue
        else:
            key = r
        if best is None or key < best[0]:
            best = (key, (b, r, w, n))
    return None if best is None else best[1]


def plan_lane(pts, tree, stop_body, extra=EXTRA_AIM_DEG):
    """Smallest aim offset (deg, +left) that gives a clean lane, or None.

    Returns (offset_deg, drive_scan_mm, worst_lateral_mm, tree_miss_mm).
    tree = (bearing, range_scan, width, n) in the CURRENT rover frame.
    """
    tb, tr, tw, _ = tree
    half = tw / 2.0
    tcx = (tr + half) * math.cos(math.radians(tb))       # tree centre
    tcy = (tr + half) * math.sin(math.radians(tb))
    need = S.CORRIDOR_HALF_MM + LANE_MARGIN_MM
    tries = [0.0]
    k = 0.5
    while k <= MAX_OFFSET_DEG:
        tries += [k, -k]
        k += 0.5
    def evaluate(off):
        """(faces_tree, drive, worst_lateral, tree_lateral) along tb+off."""
        th = math.radians(tb + off)
        ux, uy = math.cos(th), math.sin(th)
        t_along = tcx * ux + tcy * uy
        t_lat = -tcx * uy + tcy * ux
        faces = abs(t_lat) <= TREE_AIM_SLACK * half
        # scanner travel: until the body is stop_body off the tree SURFACE
        surf_along = t_along - math.sqrt(max(half * half - t_lat * t_lat, 0.0))
        drive = max(0.0, surf_along - FRONT - stop_body)
        worst = None
        for (x, y) in pts:
            if (x - tcx) ** 2 + (y - tcy) ** 2 < (half + 70.0) ** 2:
                continue                 # the tree itself
            along = x * ux + y * uy
            lat = -x * uy + y * ux
            if FRONT < along <= drive + FRONT + 40.0:   # what the NOSE sweeps
                if worst is None or abs(lat) < abs(worst):
                    worst = lat
        return faces, drive, worst, t_lat

    for off in tries:
        faces, drive, worst, t_lat = evaluate(off)
        if not faces:
            continue                     # would not end facing the tree
        if worst is not None and abs(worst) < need:
            continue
        # EXTRA_AIM_DEG, away from whatever is nearest (left if nothing is)
        if extra:
            away = 1.0 if (worst is None or worst < 0) else -1.0
            off2 = off + away * extra
            f2, d2, w2, l2 = evaluate(off2)
            if f2 and (w2 is None or abs(w2) >= need):
                return (off2, d2, w2, l2)
        return (off, drive, worst, t_lat)
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", action="store_true")
    ap.add_argument("--stop-mm", type=float, default=STOP_BODY_MM)
    ap.add_argument("--no-return", dest="come_back", action="store_false")
    ap.add_argument("--force", action="store_true")
    a = ap.parse_args()
    t0 = time.time()

    def log(*args):
        msg = " ".join(str(x) for x in args)
        stamp = "%s %6.1fs " % (time.strftime("%H:%M:%S"), time.time() - t0)
        for line in msg.split("\n"):
            print(stamp + line, flush=True)

    rclpy.init()
    node = R.RoverNode()
    chassis = R.Chassis(node, log=log)
    pose = PoseEstimator()
    perc = R.Perception(node, pose, log=log)
    act = R.Actuators(node, log=log)
    chassis.pump(1.0)

    driven = 0.0
    try:
        log("PRE-FLIGHT")
        ok, notes = R.preflight(node, chassis, perc, log=log)
        if notes:
            log("  notes: %s" % "; ".join(notes))
        if not ok:
            log("PRE-FLIGHT FAILED - not driving.")
            return 1
        if notes and a.run and not a.force:
            log("Pre-flight passed with notes. --force to drive anyway.")
            return 1

        seen = find_tree(perc, chassis, left_of=LEFT_OF_DEG)
        log("")
        if seen is None:
            log("TARGET: nothing plausible to the left yet - will sweep left")
        else:
            log("TARGET: %+.1f deg, %.0f mm, %.0f mm wide (%d returns)" % seen)
            # preview the lane as if already turned onto it
            lane = plan_lane(scan_pts(chassis), seen, a.stop_mm)
            if lane is None:
                log("  lane: NONE within +-%.0f deg of the tree - it would "
                    "refuse to drive" % MAX_OFFSET_DEG)
            else:
                off, drv, worst, miss = lane
                log("  lane: aim %+.1f deg off the tree centre, drive %.0f mm,"
                    " nearest thing %s, leg passes %.0f mm from the tree "
                    "centre" % (off, drv,
                                "none" if worst is None else
                                "%.0f mm off the line (guard lane %.0f)"
                                % (abs(worst), S.CORRIDOR_HALF_MM), abs(miss)))
        log("  stop: %.0f mm body-to-tree = scanner %.0f mm; forward guard "
            "fires at scanner %.0f" % (a.stop_mm, a.stop_mm + FRONT,
                                       S.FRONT_STOP_MM))
        if not a.run:
            log("")
            log("(check only - nothing moved. --run to do it.)")
            return 0

        if not act.arm(True):
            log("could not arm")
            return 1
        turn = StrongTurn(chassis, pose, log=log)
        drive = StraightDrive(chassis, pose, log=log)
        h0 = pose.heading
        log("")
        log("start heading %+.1f - the return squares up to this" % h0)

        # ---- 1. TURN LEFT onto the tree ----------------------------------
        log("")
        log("1. TURN LEFT until the tree is on the nose")
        track, tree = None, None
        for _ in range(TURN_STEPS_MAX):
            if G.diff_deg(pose.heading, h0) > MAX_TURN_DEG:
                break
            seen = (find_tree(perc, chassis, left_of=LEFT_OF_DEG)
                    if track is None else
                    find_tree(perc, chassis, near_bearing=track))
            if seen is None:
                if track is not None:
                    log("   LOST the tree while tracking - stopping")
                    return 1
                step = SWEEP_STEP_DEG
                log("   nothing to the left - sweeping %+.0f deg" % step)
            else:
                b = seen[0]
                cam = perc.camera_bearing()
                log("   tree %+.1f deg, %.0f mm, %.0f wide | camera %s "
                    "(cross-check only)" % (seen[0], seen[1], seen[2],
                    "%+.1f" % cam if cam is not None else "nothing"))
                if abs(b) <= NOSE_TOL_DEG:
                    tree = seen
                    break
                step, track = b, 0.0
            okt, _, why = turn.by(step, "turn left", tol=TURN_TOL_DEG)
            if not okt:
                log("   TURN ABORTED: %s" % why)
                return 1
        if tree is None:
            log("   gave up: tree not on the nose")
            return 1
        log("   ON THE NOSE after %+.1f deg of turn"
            % G.diff_deg(pose.heading, h0))

        # ---- 2. LANE + FORWARD -------------------------------------------
        log("")
        log("2. PLAN THE LANE and drive to %.0f mm of body gap" % a.stop_mm)
        lane = plan_lane(scan_pts(chassis), tree, a.stop_mm)
        if lane is None:
            log("   NO CLEAN LANE within +-%.0f deg - not driving"
                % MAX_OFFSET_DEG)
            return 1
        off, drv, worst, miss = lane
        log("   aim %+.1f deg off centre, drive %.0f mm, nearest %s"
            % (off, drv, "none" if worst is None else
               "%.0f mm off the line" % abs(worst)))
        if abs(off) >= 0.5:
            okt, _, why = turn.by(off, "offset for the lane",
                                  tol=TURN_TOL_DEG)
            if not okt:
                log("   OFFSET TURN ABORTED: %s" % why)
                return 1
        h_leg = pose.heading
        if drv > 30.0:
            ok1, moved, why = drive.go(drv, label="approach the tree")
            driven += moved
            log("   moved %.0f mm (%s)" % (moved, why))
            if not ok1 and "obstacle at" not in why:
                log("   ABORTED: %s" % why)
                return 1

        # ---- 3. CENTRE and check the gap ---------------------------------
        log("")
        log("3. CENTRE on the tree")
        t2 = find_tree(perc, chassis, near_bearing=-off)
        if t2 is None:
            log("   cannot see the tree from here - spraying straight ahead")
        else:
            log("   tree %+.1f deg, %.0f mm scanner = %.0f mm body gap"
                % (t2[0], t2[1], t2[1] - FRONT))
            if abs(t2[0]) > CENTRE_TOL_DEG:
                turn.by(t2[0], "centre", tol=TURN_TOL_DEG)
        ranges = chassis.fresh_scan(timeout=4.0)
        gap = None
        if ranges is not None:
            gap = S.corridor_clear_mm(ranges.ranges, ranges.angle_min,
                                      ranges.angle_increment,
                                      ranges.range_max, 0.0,
                                      S.CORRIDOR_HALF_MM, 3000.0)
        log("   STOPPED: body gap %s (asked %.0f), drove %.0f mm"
            % ("%.0f mm" % (gap - FRONT) if gap else "unknown", a.stop_mm,
               driven))

        # ---- 4. SPRAY ----------------------------------------------------
        log("")
        log("4. SPRAY")
        chassis.stop()
        time.sleep(SPRAY_SETTLE_S)
        sprayed = act.spray(SPRAY_MS)
        hold = SPRAY_MS / 1000.0 + SPRAY_HOLD_EXTRA_S
        log("   SPRAY %d ms, holding %.1fs (waterd answers 'sent', not "
            "'done')" % (SPRAY_MS, hold))
        time.sleep(hold)
        log("   sprayed: %s" % sprayed)
        if not a.come_back:
            log("STAYING HERE as asked.")
            return 0

        # ---- 5. RETURN ---------------------------------------------------
        log("")
        log("5. RETURN: back onto the leg heading, reverse %.0f mm, square "
            "up to %+.1f" % (driven, h0))
        turn.to_bearing(h_leg, "back onto the leg", tol=TURN_TOL_DEG)
        if driven > 30.0:
            ok3, back, why = drive.go(driven, reverse=True, label="reverse")
            log("   reversed %.0f of %.0f mm (%s)" % (back, driven, why))
        for attempt in range(1, 4):
            o = G.diff_deg(h0, pose.heading)
            if abs(o) <= 2.0:
                log("   squared up: %+.1f deg off - good" % o)
                break
            turn.to_bearing(h0, "square up (%d)" % attempt,
                            tol=TURN_TOL_DEG)
        return 0
    finally:
        try:
            chassis.stop()
            act.arm(False)
        except Exception:
            pass
        log("")
        log("finished at %s" % pose.describe())
        try:
            node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    sys.exit(main())
