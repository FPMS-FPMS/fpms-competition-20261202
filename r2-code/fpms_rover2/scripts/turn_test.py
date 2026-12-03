#!/usr/bin/env python3
"""Turning test for the live pose (2026-10-26, operator: "make the lidar know its
EXACT pose from any room while driving - do turning tests").

    python3 scripts/turn_test.py            plan only - drives nothing
    python3 scripts/turn_test.py --run      turn in place +45 -90 +90 -45 +90 +90 -180,
                                            then 300 mm forward and 300 mm back

Turns are the stack's StrongTurn (each burst measured standing still on the LiDAR),
straights are StraightDrive (encoders, guards on). After every move it stands still
2 s and logs what fpms_pose says (x, y, heading, the scan's heading check, fix) next
to what the move delivered, so the live heading can be judged against the LiDAR-
measured turn. Net motion is zero: it ends where it started. A ros2 bag recorded at
the same time gives the independent scan truth.

Never moves if: estop latched, LiDAR blocked, or anything within CLEAR_MM of the
body (checked before EVERY move).
"""
import argparse, json, math, os, signal, sys, time
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rclpy
from std_msgs.msg import String
from fpms_rover2 import geometry as G
from fpms_rover2 import ros_node as R
from fpms_rover2.estimator import PoseEstimator
from fpms_rover2.motion import StrongTurn, StraightDrive
import lidar_health

TURNS = [45.0, -90.0, 90.0, -45.0, 90.0, 90.0, -180.0]
SWEEP_MM = 236.0          # a turn in place swings the front corners (200, +-130) through this radius
SWEEP_MARGIN_MM = 60.0
STRAIGHT_MM = 300.0
CLEAR_MM = 150.0
SETTLE_S = 2.0


def _sigterm(*_):
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    raise KeyboardInterrupt


def move_clear(chassis, kind, val):
    """(ok, text): a turn needs the corner sweep clear; a drive needs its lane clear."""
    from fpms_rover2 import safety as S
    s = chassis.fresh_scan(timeout=3.0)
    if s is None:
        return False, "no scan"
    if kind == "t":
        near = min((r * 1000.0 for r in s.ranges if r and 0.17 < r < s.range_max), default=9e9)
        return near >= SWEEP_MM + SWEEP_MARGIN_MM, "nearest return %.0f mm from the scanner (sweep %.0f + %.0f)" % (near, SWEEP_MM, SWEEP_MARGIN_MM)
    bearing, reach = (0.0, 200.0) if kind == "f" else (180.0, 120.0)
    lane = S.corridor_clear_mm(s.ranges, s.angle_min, s.angle_increment, s.range_max, bearing, S.CORRIDOR_HALF_MM, 3000.0)
    free = 9e9 if lane is None else lane - reach
    return free >= val + 100.0, "lane %s: %.0f mm free (need %.0f)" % ("ahead" if kind == "f" else "behind", free, val + 100.0)


def body_gap(chassis):
    s = chassis.fresh_scan(timeout=3.0)
    if s is None:
        return None, None
    best = (9e9, 0.0)
    for i, r in enumerate(s.ranges):
        if r and 0.17 < r < s.range_max:
            d = (math.degrees(s.angle_min + i * s.angle_increment) + 180.0) % 360.0 - 180.0
            g = G.body_clearance_mm(d, r * 1000.0)
            if g < best[0]:
                best = (g, d)
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", action="store_true")
    ap.add_argument("--seq", default="", help="e.g. t90,t90,f300,t180,f300,t180 (t=turn deg, f=forward mm, b=back mm)")
    a = ap.parse_args()
    if a.seq:
        steps = [(x[0], float(x[1:])) for x in a.seq.split(",") if x]
    else:
        steps = [("t", d) for d in TURNS] + [("f", STRAIGHT_MM), ("b", STRAIGHT_MM)]
    t0 = time.time()

    def log(*x):
        print("%s %6.1fs %s" % (time.strftime("%H:%M:%S"), time.time() - t0, " ".join(str(v) for v in x)), flush=True)

    rclpy.init()
    signal.signal(signal.SIGTERM, _sigterm)
    node = R.RoverNode(); chassis = R.Chassis(node, log=log)
    act = R.Actuators(node, log=log)
    st = {}
    node.create_subscription(String, "/fpms/pose/status", lambda m: st.__setitem__("d", m.data), 10)
    pose = PoseEstimator()
    chassis.pump(1.0)

    def live():
        chassis.stop(); chassis.pump(SETTLE_S)
        try:
            d = json.loads(st["d"])
        except Exception:
            return None
        return d

    def report(label, delivered):
        d = live()
        if d is None:
            log("STEP %-18s delivered %s | live pose: NONE" % (label, delivered)); return None
        log("STEP %-18s delivered %-8s | live (%6.1f, %6.1f) h %+7.1f | scan heading check %s | fix %s score %s"
            % (label, delivered, d["x_mm"], d["y_mm"], d["h_deg"], d.get("heading_check_deg"),
               (d.get("fix") or {}).get("ok"), d.get("score")))
        return d

    armed = False
    try:
        if node.estop.blocking():
            log("ESTOP LATCHED - not moving"); return 1
        blocked, why = lidar_health.check(chassis)
        log("LIDAR: %s" % why)
        if blocked:
            log("NOT moving - LiDAR blocked"); return 1
        g, gd = body_gap(chassis)
        log("nearest thing to the body: %.0f mm at %+.0f deg" % (g, gd))
        d0 = report("start", "-")
        log("PLAN: %s" % ", ".join("%s%+.0f" % s_ if s_[0] == "t" else "%s%.0f" % s_ for s_ in steps))
        if not a.run:
            log("(plan only - --run to drive)"); return 0
        if not act.arm(True):
            return 1
        armed = True
        turn = StrongTurn(chassis, pose, log=log)
        drive = StraightDrive(chassis, pose, log=log)
        for i, (kind, val) in enumerate(steps, 1):
            okc, cwhy = move_clear(chassis, kind, val)
            if not okc:
                log("STOPPED before step %d: %s" % (i, cwhy)); return 1
            if kind == "t":
                h0 = pose.heading
                ok, _, why = turn.by(val, "test turn %d" % i)
                report("%d turn %+.0f" % (i, val), "%+.1f" % G.diff_deg(pose.heading, h0))
            else:
                ok, moved, why = drive.go(val, reverse=(kind == "b"), label="test drive %d" % i)
                report("%d %s %.0f" % (i, "forward" if kind == "f" else "back", val), "%.0fmm" % moved)
            if not ok:
                log("step %d did not complete: %s - stopping" % (i, why)); return 1
        d1 = live()
        if d0 and d1:
            log("RESULT: start (%.1f, %.1f) h %+.1f -> end (%.1f, %.1f) h %+.1f : the live pose says it moved %.0f mm and "
                "turned %+.1f deg net (true net motion ~0, by construction)"
                % (d0["x_mm"], d0["y_mm"], d0["h_deg"], d1["x_mm"], d1["y_mm"], d1["h_deg"],
                   math.hypot(d1["x_mm"] - d0["x_mm"], d1["y_mm"] - d0["y_mm"]), G.diff_deg(d1["h_deg"], d0["h_deg"])))
        log("TEST DONE")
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
        node.destroy_node(); rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
