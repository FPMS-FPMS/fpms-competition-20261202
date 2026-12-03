#!/usr/bin/env python3
"""Turn so the rear points at HOME, starting from facing M1 - and measure it.

    python3 scripts/turn_rear_home.py            measure and plan, no motion
    python3 scripts/turn_rear_home.py --run      do the turn

The rover must be placed FACING M1. Everything else is derived.

WHY THIS EXISTS AS A SEPARATE SCRIPT
------------------------------------
The final swing has overshot by about 7 degrees on three consecutive runs,
and each full mission costs a battery and a re-placement to test one turn.
This isolates that turn, and - more usefully - MEASURES it against ground
truth instead of against the thing being tested.

M1 does not move. So the change in M1's LiDAR bearing across the turn IS the
turn the rover actually made. Comparing that against what the scan match
claimed gives the scale error directly, with no modelling:

    truth  = bearing_before - bearing_after
    claim  = what the turn loop measured
    scale  = claim / truth

If the scan match under-reads, the turn loop keeps going until its own
under-read total reaches the target, so the rover really turns target/scale
and OVERSHOOTS by exactly the amount that has been showing up.
"""
import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import rclpy

from fpms_rover2 import geometry as G
from fpms_rover2 import ros_node as R
from fpms_rover2.estimator import PoseEstimator
from fpms_rover2.motion import StrongTurn


def look_for(perc, zone_xy, chassis, tries=6):
    """(bearing, range) of a zone, from a settled pose. Median of what it sees."""
    hits = []
    for _ in range(tries):
        chassis.fresh_scan(timeout=2.0)
        got = perc.find(zone_xy, gate_deg=45.0, gate_mm=900.0)
        got = None if got is None else (got[0], got[1])
        if got is not None:
            hits.append(got)
    if not hits:
        return None
    hits.sort(key=lambda h: h[0])
    return hits[len(hits) // 2]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", action="store_true")
    a = ap.parse_args()

    t0 = time.time()

    def log(*args):
        print("%s %6.1fs %s" % (time.strftime("%H:%M:%S"), time.time() - t0,
                                " ".join(str(x) for x in args)), flush=True)

    rclpy.init()
    node = R.RoverNode()
    chassis = R.Chassis(node, log=log)
    m1 = G.ZONES["M1"]

    # Start from the last known spot and refine it along the M1 ray. The
    # rover is FACING M1, so its heading is the bearing to M1 - which depends
    # on the position, which depends on the heading. Iterate; it converges,
    # and it pins the RANGE exactly while keeping the bearing from the prior.
    pose = PoseEstimator(xy=(431.0, 624.0))
    perc = R.Perception(node, pose, log=log)
    try:
        chassis.fresh_scan(timeout=10.0)
        pose.heading = G.bearing_deg(pose.xy, m1)

        seen = look_for(perc, m1, chassis)
        if seen is None:
            log("CANNOT SEE M1 from here - place the rover facing it")
            return 1
        b0, r0 = seen
        log("M1 seen at %+.1f deg, %.0fmm" % (b0, r0))

        # THE OPERATOR PLACED IT FACING M1, SO THE HEADING IS THE BEARING TO
        # M1. That is used rather than the LiDAR's own bearing, deliberately.
        # The scanner reports M1 at some degrees off the nose from a placement
        # the operator made facing it, and base_link->laser_frame carries NO
        # rotation - so either the placement or the mounting is out by that
        # much, and nothing in the software knows which.
        #
        # It does not matter here. Range is unaffected by a mounting offset,
        # and so is scan-match ROTATION, which is differential. Taking the
        # heading from the placement and the distance from the LiDAR uses
        # only the parts that are trustworthy either way.
        #
        # (The earlier version solved for position by iterating heading and
        # position against each other. That re-applied the bearing offset
        # every pass and walked the answer around M1 - eleven degrees a time,
        # off the floor to (-229, 1052) in six passes. One equation, two
        # unknowns: the range is fixed by the measurement and the DIRECTION
        # has to come from the prior. There is nothing to iterate.)
        if abs(b0) > 25.0:
            log("that is %.1f deg off the nose - too far to call this "
                "'facing M1'. Place it facing M1 and try again." % abs(b0))
            return 1
        from_m1 = G.bearing_deg(m1, pose.xy)          # direction, from prior
        pose.xy = G.project(m1, from_m1, r0 + G.ZONE_RADIUS_MM)
        pose.heading = G.bearing_deg(pose.xy, m1)     # facing it, as placed
        log("range %.0fmm + %.0fmm zone radius puts the rover at (%.0f, %.0f)"
            % (r0, G.ZONE_RADIUS_MM, pose.xy[0], pose.xy[1]))
        log("facing M1 from there is heading %+.1f" % pose.heading)
        if abs(b0) > 4.0:
            log("NOTE: the LiDAR puts M1 at %+.1f deg, not 0. Either the "
                "placement or the scanner mounting is out by that much - "
                "the TF says the scanner is square to the body." % b0)

        want = G.norm_deg(G.bearing_deg(pose.xy, G.HOME_XY) + 180.0)
        turn = G.diff_deg(want, pose.heading)
        left = turn % 360.0
        log("HOME is at %+.1f from here; the rear points there when facing "
            "%+.1f" % (G.bearing_deg(pose.xy, G.HOME_XY), want))
        log("so the turn is %+.1f deg (%.1f deg to the LEFT)" % (turn, left))
        if not a.run:
            log("--run to make it")
            return 0

        t = StrongTurn(chassis, pose, log=log)
        h_before = pose.heading
        R.Actuators(node, log=log).arm(True)
        try:
            ok, got, why = t.by(left if left <= 200.0 else turn,
                                label="rear to HOME")
        finally:
            R.Actuators(node, log=log).arm(False)
            chassis.stop()
        log("turn loop says: %s" % why)

        # GROUND TRUTH. M1 has not moved, so the change in its bearing is the
        # turn the rover actually made.
        after = look_for(perc, m1, chassis)
        if after is None:
            log("cannot see M1 any more - no ground truth available")
            log("(expected after a big turn; M1 may be outside the beam)")
            return 0
        b1, r1 = after
        # M1 is fixed, so the change in its bearing IS the turn, negated:
        # turn the rover left and a fixed object slides right in its frame.
        truth = G.norm_deg(b0 - b1)
        claim = G.diff_deg(pose.heading, h_before)   # what the loop measured
        log("")
        log("M1 was at %+.1f deg, is now at %+.1f deg, %.0fmm" % (b0, b1, r1))
        log("  the rover REALLY turned  %+.1f deg" % truth)
        log("  the turn loop claimed    %+.1f deg" % claim)
        if abs(truth) > 5.0:
            log("  scan match reads x%.3f of truth" % (claim / truth))
            log("  -> a turn asked for X really delivers %.2f X"
                % (truth / claim if claim else float("nan")))
        # where the rear actually ended up
        true_heading = G.norm_deg(G.bearing_deg(pose.xy, m1) - b1)
        rear = G.norm_deg(true_heading + 180.0)
        tohome = G.bearing_deg(pose.xy, G.HOME_XY)
        log("")
        log("the rear now points %+.1f; HOME is at %+.1f - OFF BY %+.1f deg"
            % (rear, tohome, G.norm_deg(rear - tohome)))
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
