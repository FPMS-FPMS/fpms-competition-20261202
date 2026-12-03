#!/usr/bin/env python3
"""Creep FORWARD a set distance in short, slow pulses. Nothing else.

    python3 scripts/creep.py --mm 250 --run

Why a separate primitive: StraightDrive cuts a leg no earlier than 40 mm and
then coasts ~41 mm (learned fwd_lead), so its smallest real move is ~80 mm -
useless for "stop 13 mm from the bowl". Here each pulse is a fraction of a
second at drive duty, the rover is allowed to stop dead, and the wheel ticks
are read before the next pulse is sized. Pulse length adapts to the measured
mm-per-second so it slows down as the remaining distance shrinks.

The LiDAR CANNOT see the bowl (below the scan plane), so distance to it comes
from the operator's ruler, not a sensor. The LiDAR still guards the corridor
against anything ELSE: it refuses if something is closer than the creep.
"""
import argparse, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import rclpy
from fpms_rover2 import geometry as G
from fpms_rover2 import safety as S
from fpms_rover2 import learned as L
from fpms_rover2 import ros_node as R
from fpms_rover2.estimator import PoseEstimator

DUTY = 26                 # the stack's DRIVE_DUTY - known to move this chassis
DUTY_MAX = 34             # if it will not break stiction, step up to here
PULSE_S0 = 0.15
PULSE_MIN, PULSE_MAX = 0.06, 0.40
SETTLE_S = 0.45           # let it stop and the ticks land before measuring
DONE_MM = 4.0
PULSES_MAX = 80


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mm", type=float, required=True)
    ap.add_argument("--run", action="store_true")
    a = ap.parse_args()
    t0 = time.time()
    def log(*x):
        print("%s %6.1fs %s" % (time.strftime("%H:%M:%S"), time.time() - t0,
                                " ".join(str(v) for v in x)), flush=True)
    rclpy.init()
    node = R.RoverNode(); chassis = R.Chassis(node, log=log)
    act = R.Actuators(node, log=log)
    scale = L.load()["fwd_scale"]
    chassis.pump(1.0)
    armed = False
    try:
        if node.estop.blocking():
            log("ESTOP LATCHED - not moving"); return 1
        s = chassis.fresh_scan(timeout=5.0)
        ahead = None if s is None else S.corridor_clear_mm(
            s.ranges, s.angle_min, s.angle_increment, s.range_max, 0.0,
            S.CORRIDOR_HALF_MM, 3000.0)
        need = G.LIDAR_TO_FRONT_MM + a.mm + 60.0
        log("creep %.0f mm | LiDAR corridor clear to %s scanner (needs %.0f) | "
            "odometry scale x%.3f" % (a.mm, "%.0f" % ahead if ahead else "3000+",
                                     need, scale))
        if ahead is not None and ahead < need:
            log("REFUSING: something the LiDAR CAN see is in the way"); return 1
        if not a.run:
            log("(check only - --run to move)"); return 0
        if not act.arm(True):
            return 1
        armed = True
        chassis.reset_travel(); chassis.pump(0.3)
        base = chassis.travelled_mm()
        moved, pulse, duty, dead = 0.0, PULSE_S0, DUTY, 0
        for k in range(1, PULSES_MAX + 1):
            left = a.mm - moved
            if left <= DONE_MM:
                break
            before = moved
            chassis.duty(duty, duty)
            chassis.pump(pulse)
            chassis.stop()
            chassis.pump(SETTLE_S)
            moved = (chassis.travelled_mm() - base) * scale
            step = moved - before
            log("pulse %2d  duty %d  %.2fs -> +%4.1f mm   total %5.1f / %.0f"
                % (k, duty, pulse, step, moved, a.mm))
            if step < 0.5:
                dead += 1
                if dead >= 2 and duty < DUTY_MAX:
                    duty += 4; dead = 0
                    log("   not moving - duty up to %d" % duty)
                elif dead >= 4:
                    log("STALLED - stopping"); return 1
                continue
            dead = 0
            rate = step / pulse                        # mm per second of pulse
            left = a.mm - moved
            # aim for ~60% of what is left, so the last pulses are tiny
            pulse = max(PULSE_MIN, min(PULSE_MAX, 0.6 * left / max(rate, 1.0)))
        log("")
        log("STOPPED: crept %.1f mm of %.0f (wheel ticks x%.3f)" % (moved, a.mm, scale))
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
