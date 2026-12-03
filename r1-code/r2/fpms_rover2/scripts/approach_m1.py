#!/usr/bin/env python3
"""Creep forward toward M1 and stop --stop-mm of BODY gap from it, closing
the loop on the LiDAR range to M1 after every pulse. Straight ahead only.

    python3 scripts/approach_m1.py --stop-mm 200 [--run]

Unlike the bowl (below the scan plane, wheel ticks only), M1 is visible to
the LiDAR, so the stop is on the MEASURED gap, not on odometry. The gap is
the nearest return in the body-width corridor straight ahead, accepted only
if it is M1 (bearing and range agree with the tracked M1 cluster).
Body gap = scanner reading - LIDAR_TO_FRONT_MM (200).
"""
import argparse, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rclpy
from fpms_rover2 import geometry as G
from fpms_rover2 import safety as S
from fpms_rover2 import ros_node as R
from fpms_rover2.estimator import PoseEstimator
import face_m1

# face_m1's filter was built to SPOT M1 from the box: 700-1500 mm. On the way
# in M1 drops below 700 and the first run stopped with "LOST M1" at a scanner
# range of 688 mm, 288 mm short. Track it all the way down to past the stop
# point, and allow it to read wider up close.
face_m1.M1_MM = (250.0, 1500.0)
face_m1.M1_W = (50.0, 420.0)

FRONT = G.LIDAR_TO_FRONT_MM
DUTY = 26
PULSE0, PULSE_MIN, PULSE_MAX = 0.25, 0.06, 0.45
SETTLE_S = 0.6
DONE_MM = 8.0
SIDE_MIN_MM = 40.0          # body clearance floor to ANYTHING while passing
PULSES_MAX = 60


def measure(perc, chassis):
    """(gap_scan_mm, m1, nearest_body_gap) or (None, m1, near)."""
    m1 = face_m1.m1_lidar(perc, chassis, near=0.0)
    s = chassis.fresh_scan(timeout=4.0)
    if s is None:
        return None, m1, None
    ahead = S.corridor_clear_mm(s.ranges, s.angle_min, s.angle_increment,
                                s.range_max, 0.0, S.CORRIDOR_HALF_MM, 3000.0)
    near = S.nearest_return(s.ranges, s.angle_min, s.angle_increment, s.range_max)
    body = None if near is None else near[2]    # (bearing, range, BODY gap)
    return ahead, m1, body


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stop-mm", type=float, default=200.0)
    ap.add_argument("--run", action="store_true")
    a = ap.parse_args()
    target = a.stop_mm + FRONT                   # scanner reading to stop at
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
        ahead, m1, body = measure(perc, chassis)
        if m1 is None:
            log("M1 not dead ahead - aim first (aim_clear.py)"); return 1
        log("M1 %+.1f deg %.0f mm | corridor ahead %s | nearest body gap %s | "
            "target: body gap %.0f = scanner %.0f -> ~%.0f mm to go"
            % (m1[0], m1[1], "%.0f" % ahead if ahead else "clear",
               "%.0f" % body if body is not None else "?", a.stop_mm, target,
               (ahead or m1[1]) - target))
        if ahead is not None and ahead < m1[1] - 120:
            log("REFUSING: something other than M1 is in the path at %.0f" % ahead); return 1
        if not a.run:
            log("(check only - --run to move)"); return 0
        if not act.arm(True):
            return 1
        armed = True
        pulse, last_gap = PULSE0, (ahead or m1[1])
        for k in range(1, PULSES_MAX + 1):
            left = last_gap - target
            if left <= DONE_MM:
                break
            chassis.duty(DUTY, DUTY); chassis.pump(pulse); chassis.stop()
            chassis.pump(SETTLE_S)
            ahead, m1, body = measure(perc, chassis)
            if m1 is None:
                log("LOST M1 - stopping"); return 1
            gap = ahead if (ahead is not None and abs(ahead - m1[1]) < 120) else m1[1]
            if ahead is not None and ahead < m1[1] - 120:
                log("STOP: something other than M1 at %.0f in the path" % ahead); return 1
            if body is not None and body < SIDE_MIN_MM:
                log("STOP: body within %.0f mm of something (%.0f)" % (SIDE_MIN_MM, body)); return 1
            step = last_gap - gap
            log("pulse %2d %.2fs -> closed %+5.1f mm | gap to M1: body %4.0f mm (scanner %4.0f) | M1 %+.1f deg | nearest body gap %s"
                % (k, pulse, step, gap - FRONT, gap, m1[0], "%.0f" % body if body is not None else "?"))
            last_gap = gap
            left = gap - target
            if step > 1.0:
                rate = step / pulse
                pulse = max(PULSE_MIN, min(PULSE_MAX, 0.55 * left / rate))
            else:
                pulse = min(PULSE_MAX, pulse * 1.3)
        log("")
        log("STOPPED: body gap to M1 %.0f mm (asked %.0f)" % (last_gap - FRONT, a.stop_mm))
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
