#!/usr/bin/env python3
"""Back straight off M1 to where the approach started, then turn back onto
the box heading - both closed on the LiDAR, using M1 as the reference.

    python3 scripts/reverse_to_box.py --m1-mm 1072 --m1-box-deg 23.5 [--run]

Reversing keeps M1 straight ahead, so its LiDAR range IS the distance backed
off: stop when it reads --m1-mm again (its range from the box). Then turn
until M1 sits at --m1-box-deg, its bearing from the box, which restores the
box heading from a landmark instead of from summed turns.

Why not StraightDrive: its REVERSE floor guard wants a 205 mm lane, and the
obstacle sits ~184 mm off this line - the same thing that stopped the tree
run's reverse. This creeps in pulses with its own live guards: nothing within
SIDE_MIN_MM of the body, and nothing in the 165 mm lane behind closer than
REAR_STOP (the stack's own reverse stop distance).
"""
import argparse, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rclpy
from fpms_rover2 import geometry as G
from fpms_rover2 import safety as S
from fpms_rover2 import ros_node as R
from fpms_rover2.estimator import PoseEstimator
from fpms_rover2.motion import StrongTurn
import face_m1
face_m1.M1_MM = (250.0, 1600.0)
face_m1.M1_W = (50.0, 420.0)

DUTY = 26
PULSE0, PULSE_MIN, PULSE_MAX = 0.25, 0.06, 0.45
SETTLE_S = 0.6
DONE_MM = 8.0
SIDE_MIN_MM = 40.0
PULSES_MAX = 60


def look(perc, chassis, near):
    m1 = face_m1.m1_lidar(perc, chassis, near=near)
    s = chassis.fresh_scan(timeout=4.0)
    if s is None:
        return m1, None, None
    rear = S.corridor_clear_mm(s.ranges, s.angle_min, s.angle_increment,
                               s.range_max, 180.0, S.CORRIDOR_HALF_MM, 3000.0)
    n = S.nearest_return(s.ranges, s.angle_min, s.angle_increment, s.range_max)
    return m1, rear, (None if n is None else n)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--m1-mm", type=float, required=True)
    ap.add_argument("--m1-box-deg", type=float, required=True)
    ap.add_argument("--run", action="store_true")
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
        m1, rear, near = look(perc, chassis, 0.0)
        if m1 is None:
            log("M1 not straight ahead - not reversing blind"); return 1
        log("M1 %+.1f deg %.0f mm -> back %.0f mm to reach %.0f | lane behind clear to %s (stop at %.0f) | nearest body gap %s"
            % (m1[0], m1[1], a.m1_mm - m1[1], a.m1_mm, "%.0f" % rear if rear else "3000+",
               S.REAR_STOP_MM, "%.0f @ %+.0f deg" % (near[2], near[0]) if near else "?"))
        if not a.run:
            log("(check only - --run to move)"); return 0
        if not act.arm(True):
            return 1
        armed = True
        # ---- reverse -----------------------------------------------------
        pulse, last = PULSE0, m1[1]
        for k in range(1, PULSES_MAX + 1):
            if a.m1_mm - last <= DONE_MM:
                break
            chassis.duty(-DUTY, -DUTY); chassis.pump(pulse); chassis.stop()
            chassis.pump(SETTLE_S)
            m1, rear, near = look(perc, chassis, 0.0)
            if m1 is None:
                log("LOST M1 - stopping"); return 1
            step = m1[1] - last
            log("pulse %2d %.2fs -> backed %+5.1f mm | M1 %+.1f deg %4.0f mm (target %.0f) | behind %s | nearest body gap %s"
                % (k, pulse, step, m1[0], m1[1], a.m1_mm, "%.0f" % rear if rear else "clear",
                   "%.0f @ %+.0f" % (near[2], near[0]) if near else "?"))
            if rear is not None and rear <= S.REAR_STOP_MM:
                log("STOP: something %.0f mm behind in the lane" % rear); return 1
            if near is not None and near[2] < SIDE_MIN_MM:
                log("STOP: body within %.0f mm of something (%.0f @ %+.0f)" % (SIDE_MIN_MM, near[2], near[0])); return 1
            last = m1[1]
            left = a.m1_mm - last
            pulse = (max(PULSE_MIN, min(PULSE_MAX, 0.55 * left / (step / pulse)))
                     if step > 1.0 else min(PULSE_MAX, pulse * 1.3))
        log("BACKED OFF: M1 at %.0f mm (target %.0f)" % (last, a.m1_mm))
        # ---- turn back onto the box heading -----------------------------
        turn = StrongTurn(chassis, pose, log=lambda *x: None)
        track = m1[0]
        for i in range(8):
            m1, _, _ = look(perc, chassis, track)
            if m1 is None:
                log("LOST M1 while squaring - stopping"); return 1
            # Turning the rover by +X (left) makes every bearing DROP by X.
            # So to move M1 from m1[0] to the box bearing, turn by m1[0]-box:
            # M1 at +3 wanting +23.5 -> turn -20.5, i.e. RIGHT.
            turn_by = m1[0] - a.m1_box_deg
            log("square: M1 at %+.1f deg, box has it at %+.1f -> turn %+.1f (%s)"
                % (m1[0], a.m1_box_deg, turn_by, "RIGHT" if turn_by < 0 else "LEFT"))
            if abs(turn_by) <= 1.5:
                break
            ok, _, why = turn.by(turn_by, "back to box heading")
            if not ok:
                log("TURN STOPPED: %s" % why); return 1
            track = a.m1_box_deg
        log("")
        log("DONE: M1 %+.1f deg %.0f mm (box: %+.1f deg, %.0f mm)" % (m1[0], m1[1], a.m1_box_deg, a.m1_mm))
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
