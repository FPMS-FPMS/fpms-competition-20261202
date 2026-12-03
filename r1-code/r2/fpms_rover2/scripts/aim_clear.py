#!/usr/bin/env python3
"""Aim left of M1 so a forward drive clears the obstacle. TURNS ONLY.

    python3 scripts/aim_clear.py [--run] [--need 190]

Facing M1 dead on, the obstacle sits ~160 mm off the forward line - inside
the 165 mm drive-guard lane, so a drive would stop at (or clip) it. This
finds the SMALLEST left offset putting every non-M1 return between the nose
and M1 at least --need mm off the line, turns by it once, and re-measures
(a turn shifts the body - trap 9).
"""
import argparse, math, os, sys, time, urllib.request
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import rclpy
from fpms_rover2 import geometry as G
from fpms_rover2 import ros_node as R
from fpms_rover2.estimator import PoseEstimator
from fpms_rover2.motion import StrongTurn
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import face_m1


def points(chassis, n=5):
    out = []
    for _ in range(n):
        s = chassis.fresh_scan(timeout=4.0)
        if s is None:
            continue
        for i, d in enumerate(s.ranges):
            if d and 0.17 < d < s.range_max and d * 1000 < 2500:
                a = s.angle_min + i * s.angle_increment
                out.append((d * 1000 * math.cos(a), d * 1000 * math.sin(a)))
    return out


def lateral(pts, m1, off_deg):
    """Nearest |lateral| of anything between the nose and M1 on a line aimed
    off_deg from M1's bearing; and how far M1's centre sits off that line."""
    th = math.radians(m1[0] + off_deg)
    ux, uy = math.cos(th), math.sin(th)
    mc = m1[1] + m1[2] / 2.0
    mx, my = mc * math.cos(math.radians(m1[0])), mc * math.sin(math.radians(m1[0]))
    worst = None
    for (x, y) in pts:
        if (x - mx) ** 2 + (y - my) ** 2 < (m1[2] / 2.0 + 90.0) ** 2:
            continue                                  # M1 itself
        al = x * ux + y * uy
        la = -x * uy + y * ux
        if G.LIDAR_TO_FRONT_MM < al < mc - 100.0:     # what the nose passes
            if worst is None or abs(la) < abs(worst):
                worst = la
    return worst, -mx * uy + my * ux


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", action="store_true")
    ap.add_argument("--need", type=float, default=190.0)
    a = ap.parse_args()
    t0 = time.time()
    def log(*x):
        print("%s %6.1fs %s" % (time.strftime("%H:%M:%S"), time.time() - t0,
                                " ".join(str(v) for v in x)), flush=True)
    rclpy.init()
    node = R.RoverNode(); chassis = R.Chassis(node, log=log)
    pose = PoseEstimator(); perc = R.Perception(node, pose, log=log)
    act = R.Actuators(node, log=log)
    chassis.pump(1.0)
    armed = False
    try:
        if node.estop.blocking():
            log("ESTOP LATCHED - not turning"); return 1
        # already facing it, or still in the box with M1 off to the left
        m1 = (face_m1.m1_lidar(perc, chassis, near=0.0)
              or face_m1.m1_lidar(perc, chassis, left_of=face_m1.LEFT_OF))
        if m1 is None:
            log("M1 not found in front or on the front-left"); return 1
        pts = points(chassis)
        w0, _ = lateral(pts, m1, 0.0)
        log("M1 %+.1f deg %.0f mm | aimed straight at it, nearest obstacle is %s off the line (body gap %s)"
            % (m1[0], m1[1], "%.0f mm" % abs(w0) if w0 else "nothing",
               "%.0f" % (abs(w0) - G.BODY_HALF_MM) if w0 else "-"))
        pick = None
        for k in range(0, 31):
            off = 0.5 * k
            w, miss = lateral(pts, m1, off)
            if w is None or abs(w) >= a.need:
                pick = (off, w, miss); break
        if pick is None:
            log("no left offset up to 15 deg clears %.0f mm - not turning" % a.need); return 1
        off, w, miss = pick
        turn_by = (m1[0] + off)
        log("PLAN: aim %+.1f deg left of M1 -> obstacle %s off the line (body gap %s); "
            "M1 centre %.0f mm off the line; turn %+.1f deg"
            % (off, "%.0f mm" % abs(w) if w else "clear", "%.0f mm" % (abs(w) - G.BODY_HALF_MM) if w else "-",
               abs(miss), turn_by))
        if not a.run:
            log("(check only - --run to turn)"); return 0
        if abs(turn_by) < 0.8:
            log("already there"); return 0
        if not act.arm(True):
            return 1
        armed = True
        ok, _, why = StrongTurn(chassis, pose, log=lambda *x: None).by(turn_by, "aim clear")
        act.arm(False); armed = False
        if not ok:
            log("TURN STOPPED: %s" % why); return 1
        chassis.pump(1.0)
        m1b = face_m1.m1_lidar(perc, chassis, near=-off)
        pts = points(chassis)
        if m1b is None:
            log("AFTER: lost M1 on the LiDAR"); return 1
        w2, miss2 = lateral(pts, m1b, -m1b[0])       # the line straight ahead
        log("AFTER: M1 at %+.1f deg %.0f mm | straight ahead, obstacle %s off the line (body gap %s), "
            "M1 centre %.0f mm off the line"
            % (m1b[0], m1b[1], "%.0f mm" % abs(w2) if w2 else "clear",
               "%.0f mm" % (abs(w2) - G.BODY_HALF_MM) if w2 else "-", abs(miss2)))
        try:
            open("/tmp/aim_clear.jpg", "wb").write(urllib.request.urlopen(
                "http://127.0.0.1:8095/api/camera/frame.jpg", timeout=5).read())
        except Exception:
            pass
        return 0
    finally:
        try:
            chassis.stop()
        except Exception:
            pass
        try:
            if armed:
                act.arm(False)
        except Exception:
            pass
        node.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
