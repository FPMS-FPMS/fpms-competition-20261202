#!/usr/bin/env python3
"""Entry point.

    python3 run_mission.py                     pre-flight only, drives nothing
    python3 run_mission.py --plan              pre-flight + solve the route
    python3 run_mission.py --run               actually drive it
    python3 run_mission.py --run --target M1

--run refuses unless pre-flight passes. The bridge boots DISARMED and this
disarms in a finally block, so a crash or Ctrl-C still leaves the wheels gated.
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import time

import rclpy

from fpms_rover2 import geometry as G
from fpms_rover2.estimator import PoseEstimator
from fpms_rover2.mission import Mission
from fpms_rover2 import ros_node as R


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", action="store_true")
    ap.add_argument("--plan", action="store_true")
    ap.add_argument("--target", default="M2", choices=sorted(G.ZONES))
    ap.add_argument("--start-heading", type=float, default=None,
                    metavar="DEG",
                    help="the rover's ACTUAL arena heading right now, if it "
                         "is not the box heading of 90. Position is still "
                         "assumed to be HOME.")
    ap.add_argument("--square-up", action="store_true",
                    help="turn to the box heading and exit, driving nothing "
                         "else. Use after an aborted run so the rover can be "
                         "slid back into the box instead of hand-aligned - "
                         "translation against the box edges is accurate, "
                         "rotation by hand is not.")
    ap.add_argument("--no-return", dest="come_home", action="store_false",
                    help="drive out, dock and spray, then stop there. The "
                         "rover stays at the target.")
    ap.add_argument("--back-to-obstacle", action="store_true",
                    help="after spraying, reverse straight back until the "
                         "obstacle is abeam - at 90 degrees to the rover - "
                         "and stop there.")
    ap.add_argument("--force", action="store_true",
                    help="drive even if pre-flight raised a note. It will "
                         "still refuse on a hard failure.")
    a = ap.parse_args()

    # EVERY LINE TIMESTAMPED, wall clock and seconds since the run began.
    # Operator, run 211: "the turn was delayed for some reason, timestamp all
    # movements from now on." It was - a 12 second camera poll sat between
    # two turns and nothing in the log said so, because none of it carried a
    # time. A log without timestamps cannot answer "what was it doing".
    t0 = time.time()

    def log(*args):
        msg = " ".join(str(a) for a in args)
        stamp = "%s %6.1fs " % (time.strftime("%H:%M:%S"), time.time() - t0)
        for line in msg.split("\n"):
            print(stamp + line, flush=True)

    rclpy.init()
    node = R.RoverNode()
    chassis = R.Chassis(node, log=log)
    pose = PoseEstimator(heading_deg=a.start_heading)
    perc = R.Perception(node, pose, log=log)
    act = R.Actuators(node, log=log)

    try:
        log("PRE-FLIGHT")
        ok, notes = R.preflight(node, chassis, perc, log=log)
        if notes:
            log("  notes: %s" % "; ".join(notes))
        if not ok:
            log("PRE-FLIGHT FAILED - not driving.")
            return 1
        # 2026-10-26 operator ("stop all these dumb rules"): a stale CAMERA never blocks
        # M2 - its camera check only logs (CONFIRM_REQUIRED is off). Other notes still do.
        notes = [n for n in notes if not n.startswith("camera")]
        if notes and a.run and not a.force:
            print("\nPre-flight passed with notes. Re-run with --force to "
                  "drive anyway.")
            return 1
        if a.square_up:
            from fpms_rover2.motion import StrongTurn
            print()
            if not act.arm(True):
                return 1
            try:
                ok2, got, why = StrongTurn(chassis, pose).to_bearing(
                    G.HOME_HEADING_DEG, "square up")
            finally:
                act.arm(False)
            print("\n%s at heading %+.1f (%s)"
                  % ("SQUARED UP" if ok2 else "COULD NOT SQUARE UP", got, why))
            print("Now slide the rover back into the box without rotating it.")
            return 0 if ok2 else 1

        if not (a.run or a.plan):
            print("\nPre-flight only. --plan to solve a route, --run to drive.")
            return 0

        print()
        m = Mission(chassis, pose, perc, act, log=log)
        res = m.run(target_name=a.target, dry_run=not a.run,
                    come_home=a.come_home,
                    back_to_obstacle=a.back_to_obstacle)
        log("")
        log(res.summary())
        log(pose.describe())
        return 0 if (res.ok or not a.run) else 1
    finally:
        try:
            chassis.stop()
            act.arm(False)
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
