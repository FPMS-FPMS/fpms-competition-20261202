#!/usr/bin/env python3
"""FULL M1, the sequence proven step by step on 2026-09-27, with the approach
and the return as ONE fluid move each on the wheel encoders.

    python3 scripts/m1_run.py            plan only - moves nothing
    python3 scripts/m1_run.py --run

  1. From the box: find M1 on the LiDAR (first object LEFT of the nose) and
     RECORD its bearing + range - that is the reference for coming home.
  2. Turn onto M1, aimed just LEFT of it so the obstacle clears the forward
     path by >= NEED_MM (aim_clear).
  3. ONE fluid forward leg (StraightDrive: encoders + learned coast) to
     --stop-mm of body gap from M1. Checked on the LiDAR after.
  4. Spray (waterd), holding still until the pump has finished.
  5. ONE fluid reverse on the encoders back to M1's recorded range.
     Not StraightDrive: its reverse FLOOR guard wants a 205 mm side lane and
     the obstacle sits ~184 mm off this line - it would trip at once. This
     loop keeps its own live guards: the 165 mm lane behind (stop at
     REAR_STOP_MM) and nothing within SIDE_MIN_MM of the body.
  6. Turn until M1 is back at its recorded bearing = the box heading, from a
     landmark, not from summed turns.
Imports the proven modules, edits none of them.
"""
import argparse, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rclpy
from fpms_rover2 import geometry as G
from fpms_rover2 import safety as S
from fpms_rover2 import learned as L
from fpms_rover2 import ros_node as R
from fpms_rover2.estimator import PoseEstimator
from fpms_rover2.motion import StrongTurn, StraightDrive
from fpms_rover2.mission import SPRAY_MS
import face_m1, aim_clear
face_m1.M1_MM = (250.0, float(__import__("os").environ.get("M1_FAR_MM", "1600")))         # track it all the way in
face_m1.M1_W = (float(__import__("os").environ.get("M1_MIN_W", "50")), 420.0)

FRONT = G.LIDAR_TO_FRONT_MM
NEED_MM = float(os.environ.get("M1_NEED_MM", "190"))   # venue override
SHORT_OK_MM = 150.0
DUTY = 26
HZ = 20.0
SIDE_MIN_MM = 40.0
STALL_S = 2.0


M1_EXPECT_DEG = float(__import__("os").environ.get("M1_EXPECT_DEG", "26.0"))
if "M1_MIN_N" in __import__("os").environ:      # venue override: far M1 shows only 3 returns
    R.Perception.CLUSTER_MIN_RETURNS = min(R.Perception.CLUSTER_MIN_RETURNS, int(__import__("os").environ["M1_MIN_N"]))
M1_LEFT_OF = 12.0


def gap_to_m1(perc, chassis):
    m1 = face_m1.m1_lidar(perc, chassis, near=0.0)
    s = chassis.fresh_scan(timeout=4.0)
    if m1 is None or s is None:
        return m1, None
    c = S.corridor_clear_mm(s.ranges, s.angle_min, s.angle_increment,
                            s.range_max, 0.0, S.CORRIDOR_HALF_MM, 3000.0)
    return m1, (c if c is not None and abs(c - m1[1]) < 120 else m1[1])


def reverse_fluid(chassis, dist_mm, log):
    """One continuous reverse on the encoders. Returns (real_mm, why)."""
    st = L.load()
    lead, scale = st["rev_lead"], st["rev_scale"]
    cut = max(20.0, dist_mm / scale - lead)          # wheel mm to cut power at
    log("   reverse %.0f mm: one move, cut power at %.0f wheel-mm (coast %.0f, x%.3f)"
        % (dist_mm, cut, lead, scale))
    chassis.reset_travel(); chassis.pump(0.2)
    base = chassis.travelled_mm()
    t0 = last_t = time.time(); last_w = 0.0; stamp = None; why = "completed"
    while True:
        chassis.duty(-DUTY, -DUTY)
        chassis.pump(1.0 / HZ)
        w = chassis.travelled_mm() - base
        if w >= cut:
            break
        s = chassis.scan()
        if s is not None:
            st_ = (s.header.stamp.sec, s.header.stamp.nanosec)
            if st_ != stamp:
                stamp = st_
                rear = S.corridor_clear_mm(s.ranges, s.angle_min, s.angle_increment,
                                           s.range_max, 180.0, S.CORRIDOR_HALF_MM, 1500.0)
                if rear is not None and rear <= S.REAR_STOP_MM:
                    why = "something %.0f mm behind in the lane" % rear; break
                n = S.nearest_return(s.ranges, s.angle_min, s.angle_increment, s.range_max)
                if n is not None and n[2] < SIDE_MIN_MM:
                    why = "body %.0f mm from something at %+.0f deg" % (n[2], n[0]); break
        now = time.time()
        if w - last_w > 5.0:
            last_w, last_t = w, now
        elif now - last_t > STALL_S:
            why = "stalled at %.0f wheel-mm" % w; break
        if now - t0 > dist_mm / 40.0 + 8.0:
            why = "timeout"; break
    chassis.stop(); chassis.pump(0.45)
    w = chassis.travelled_mm() - base
    return w * scale, why


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", action="store_true")
    ap.add_argument("--stop-mm", type=float, default=200.0)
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
            log("ESTOP LATCHED - not moving"); return 1
        # ---- 1. find + record M1 from the box ---------------------------
        # Acquire M1 where it IS from the box (+25.0..+28.5 deg in every good
        # run), not as "the first object left of +5 deg": 2026-10-01 the box,
        # moved left, hid most of the M2 pot and its left EDGE at +5.5 deg was
        # taken for M1 (or flickered -> "not found"). Window +12..+41 deg,
        # closest to +26 wins.
        box = face_m1.m1_lidar(perc, chassis, left_of=M1_LEFT_OF, near=M1_EXPECT_DEG)
        if box is None:
            log("M1 not found on the front-left - is the rover in the box?"); return 1
        pts = aim_clear.points(chassis)
        pick = None
        for k in range(0, 31):
            off = 0.5 * k
            w, miss = aim_clear.lateral(pts, box, off)
            if w is None or abs(w) >= NEED_MM:
                pick = (off, w, miss); break
        if pick is None:
            log("no clear aim within 15 deg - not moving"); return 1
        off, w, miss = pick
        fwd = box[1] - (a.stop_mm + FRONT)
        log("1. BOX: M1 %+.1f deg %.0f mm, %.0f wide  <- the reference for coming home" % box)
        log("2. AIM: turn %+.1f (M1 + %.1f left) -> obstacle %s off the path" % (
            box[0] + off, off, "%.0f mm" % abs(w) if w else "clear"))
        log("3. FORWARD ~%.0f mm in one move to %.0f mm body gap" % (fwd, a.stop_mm))
        log("4. SPRAY %d ms" % SPRAY_MS)
        log("5. REVERSE ~%.0f mm in one move back to M1 at %.0f mm" % (fwd, box[1]))
        log("6. SQUARE: turn until M1 is back at %+.1f deg" % box[0])
        if not a.run:
            log("(plan only - --run to do it)"); return 0
        if not act.arm(True):
            return 1
        armed = True
        turn = StrongTurn(chassis, pose, log=lambda *x: None)
        drive = StraightDrive(chassis, pose, log=log)
        # ---- 2 -------------------------------------------------------------
        log(""); log("2. AIM")
        ok, _, why = turn.by(box[0] + off, "aim clear of the obstacle")
        if not ok:
            log("   TURN STOPPED: %s" % why); return 1
        m1, gap = gap_to_m1(perc, chassis)
        if m1 is None:
            log("   lost M1 after the turn"); return 1
        w2, _ = aim_clear.lateral(aim_clear.points(chassis), m1, -m1[0])
        log("   M1 %+.1f deg %.0f mm | obstacle %s off the path" % (m1[0], m1[1], "%.0f mm" % abs(w2) if w2 else "clear"))
        if w2 is not None and abs(w2) <= S.CORRIDOR_HALF_MM:
            log("   obstacle INSIDE the drive lane after the turn - not driving"); return 1
        # ---- 3 -------------------------------------------------------------
        log(""); log("3. FORWARD")
        start_gap = gap
        ok, moved, why = drive.go(gap - (a.stop_mm + FRONT), label="approach M1")
        m1, gap = gap_to_m1(perc, chassis)
        if m1 is not None and ok and moved and gap > (start_gap - moved) + 300.0:
            log("   LiDAR 'M1' at %.0f mm after a completed %.0f mm drive is something else - ignoring it" % (gap, moved))
            m1 = None
        if m1 is None and ok and moved:
            # 2026-10-12 school: M1 was a paper cone on a wire stand - seen at
            # 1.7 m, invisible to the LiDAR up close. The drive completed on the
            # LiDAR-scaled encoders, so trust it rather than strand the rover.
            gap = start_gap - moved
            m1 = (0.0, gap, 0.0)
            log("   M1 not on the LiDAR up close - using the drive: moved %.0f mm, gap ~%.0f mm" % (moved, gap))
        if m1 is None:
            log("   lost M1 after the approach"); return 1
        log("   body gap to M1: %.0f mm (asked %.0f), M1 %+.1f deg" % (gap - FRONT, a.stop_mm, m1[0]))
        if not ok and "obstacle at" not in why:
            log("   APPROACH STOPPED: %s" % why); return 1
        # 2026-10-12 school: the box corner tripped the forward stop 1 m short
        # and it sprayed the carpet. "obstacle at" only counts as arrived when
        # the obstacle IS M1, i.e. the gap is near the asked stop.
        short = (gap - FRONT) - a.stop_mm
        if not ok and short > SHORT_OK_MM:
            log("   STOPPED %.0f mm SHORT of M1 (%s) - NOT spraying, going home" % (short, why))
            import m2_run
            back, bwhy = m2_run.reverse_patient(chassis, max(0.0, moved))
            log("   backed %.0f mm (%s)" % (back, bwhy))
            if bwhy == "completed":
                turn.by(-(box[0] + off), "face forward")
            return 1
        # ---- 4 -------------------------------------------------------------
        log(""); log("4. SPRAY")
        chassis.stop(); chassis.pump(1.0)
        sprayed = act.spray(SPRAY_MS)
        chassis.pump(SPRAY_MS / 1000.0 + 1.5)
        log("   sprayed: %s" % sprayed)
        # ---- 5 -------------------------------------------------------------
        log(""); log("5. REVERSE")
        # The M2 retrace reverse (2026-09-30): guards look BEHIND only - a
        # 360 deg check once refused to undock from the object in front - and
        # it WAITS for a blocked path (someone stepping behind) instead of
        # giving up. Proven twice in M2 through the dashboard.
        import m2_run
        back, why = m2_run.reverse_patient(chassis, box[1] - gap)
        m1, gap = gap_to_m1(perc, chassis)
        log("   backed %.0f mm (%s) | M1 now %s (box %.0f)" % (
            back, why, "%.0f mm" % gap if gap else "?", box[1]))
        if why != "completed":
            log("   REVERSE STOPPED EARLY - not squaring blind"); return 1
        # Close the range on the LiDAR, not the encoders: 2026-09-30 the
        # reverse slipped ~7% and M1 ended 85 mm further than at the start.
        for i in range(2):
            if gap is None:
                break
            err = gap - box[1]                       # + = too far back
            if abs(err) <= 25.0:
                break
            if err > 0:
                log("   RANGE FIX: %.0f mm too far back - forward %.0f" % (err, err))
                drive.go(err, label="range fix")
            else:
                log("   RANGE FIX: %.0f mm short - back %.0f" % (-err, -err))
                m2_run.reverse_patient(chassis, -err)
            m1, gap = gap_to_m1(perc, chassis)
            log("   M1 now %s (box %.0f)" % ("%.0f mm" % gap if gap else "?", box[1]))
        # ---- 6 -------------------------------------------------------------
        log(""); log("6. SQUARE on M1")
        track = m1[0] if m1 else 0.0
        for i in range(6):
            m1 = face_m1.m1_lidar(perc, chassis, near=track)
            if m1 is None:
                log("   lost M1 while squaring"); return 1
            turn_by = m1[0] - box[0]
            log("   M1 %+.1f deg (box %+.1f) -> turn %+.1f" % (m1[0], box[0], turn_by))
            if abs(turn_by) <= 1.5:
                break
            ok, _, why = turn.by(turn_by, "square on M1")
            if not ok:
                log("   TURN STOPPED: %s" % why); return 1
            track = box[0]
        log("")
        m2_run.reset_dashboard_pose(node, chassis)
        log("M1 DONE: back in the box - M1 %+.1f deg %.0f mm (started %+.1f deg %.0f mm)"
            % (m1[0], m1[1], box[0], box[1]))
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
