#!/usr/bin/env python3
"""Measure how far a turn actually MOVES this rover, and which way.

    python3 scripts/measure_arc.py            look only, turn nothing
    python3 scripts/measure_arc.py --run      turn and measure

Put the rover in the box with the obstacle in its usual place first.

THE METHOD
----------
The obstacle does not move. So map it, turn a known angle, and map it again
from a pose that has ONLY had its heading updated. Any apparent movement of
the obstacle is the rover's own unmodelled translation, with the sign
flipped:

    apparent obstacle shift  =  -(true rover displacement)

That is the whole measurement. No modelling, no assumptions about where the
centre of rotation is - it falls out of the answer.

It turns both ways and at two magnitudes, because a single turn cannot
separate a real arc from a one-off slip, and because the centre being on the
left rather than the right predicts opposite displacements for opposite
turns. If the four measurements do not agree, the model is wrong and the
script says so rather than fitting a number to noise.
"""
import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import rclpy

from fpms_rover2 import geometry as G
from fpms_rover2 import planner as P
from fpms_rover2 import ros_node as R
from fpms_rover2.estimator import PoseEstimator
from fpms_rover2.motion import StrongTurn

TURNS = [30.0, -30.0, -45.0, 45.0]      # net zero, so it ends where it began


def map_obstacle(perc, chassis, log, scans=5):
    """Best-supported floor obstacle, in arena coordinates. None if unsure."""
    obs = perc.obstacles(chassis=chassis, scans=scans, min_seen=3)
    obs = P.merge_clusters(P.drop_zones(obs))
    if not obs:
        log("    no obstacle in view")
        return None
    o = max(obs, key=lambda x: x.n_returns)
    log("    obstacle at (%.0f, %.0f), r=%.0f, %d returns"
        % (o.xy[0], o.xy[1], o.radius_mm, o.n_returns))
    return o.xy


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
    pose = PoseEstimator()                      # HOME, heading 90
    perc = R.Perception(node, pose, log=log)
    act = R.Actuators(node, log=log)
    try:
        chassis.fresh_scan(timeout=10.0)
        log("baseline, from the box:")
        base = map_obstacle(perc, chassis, log)
        if base is None:
            log("nothing to measure against - put the obstacle back")
            return 1
        if not a.run:
            log("--run to turn and measure")
            return 0

        turner = StrongTurn(chassis, pose, log=lambda *x: None)
        samples = []
        act.arm(True)
        try:
            for want in TURNS:
                log("")
                log("turning %+.1f deg" % want)
                before_h = pose.heading
                ok, _, why = turner.by(want, label="measure")
                got = G.diff_deg(pose.heading, before_h)
                log("  delivered %+.1f deg (%s)" % (got, why))
                if not ok or abs(got) < 5.0:
                    log("  too small to measure from - skipping")
                    continue
                seen = map_obstacle(perc, chassis, log, scans=5)
                if seen is None:
                    continue
                # the obstacle cannot move; what looks like its motion is
                # ours, backwards
                dx, dy = base[0] - seen[0], base[1] - seen[1]
                samples.append((got, dx, dy, seen, before_h))
                log("  the obstacle APPEARS to have moved %.0fmm"
                    % math.hypot(seen[0] - base[0], seen[1] - base[1]))
                log("  -> the rover really moved (%+.0f, %+.0f)" % (dx, dy))
                base = seen                     # each step is relative
        finally:
            act.arm(False)
            chassis.stop()

        log("")
        log("=" * 62)
        if len(samples) < 2:
            log("not enough usable samples - measurement inconclusive")
            return 1

        # For each sample solve the ICR bearing that explains it, then see
        # whether they agree. A real arc gives the same answer every time.
        icrs, radii = [], []
        for got, dx, dy, _, h in samples:
            chord = math.hypot(dx, dy)
            if chord < 5.0:
                log("a %+.1f deg turn moved it %.0fmm - below the noise floor"
                    % (got, chord))
                continue
            # The displacement is 2r*sin(t/2) in the direction
            # (h + icr + t/2 - 90); a negative turn flips the vector, because
            # sin(t/2) goes negative. Inverting for icr:
            dirn = math.degrees(math.atan2(dy, dx))
            icr = G.norm_deg(dirn - h - got / 2.0 + 90.0
                             - (180.0 if got < 0 else 0.0))
            r = chord / (2.0 * abs(math.sin(math.radians(got) / 2.0)))
            icrs.append(icr)
            radii.append(r)
            log("a %+6.1f deg turn moved the body %5.1fmm  ->  ICR at %+7.1f "
                "deg, radius %5.0fmm" % (got, chord, icr, r))

        if not icrs:
            log("every turn moved the body less than the noise floor.")
            log("that would mean this chassis DOES pivot - leave ARC_ICR_DEG "
                "as None.")
            return 0

        # circular mean, so +179 and -179 do not average to zero
        mx = sum(math.cos(math.radians(v)) for v in icrs) / len(icrs)
        my = sum(math.sin(math.radians(v)) for v in icrs) / len(icrs)
        mean_icr = math.degrees(math.atan2(my, mx))
        spread = max(abs(G.norm_deg(v - mean_icr)) for v in icrs)
        mean_r = sum(radii) / len(radii)
        log("")
        log("ICR bearing   %+.1f deg   (spread %.1f deg over %d samples)"
            % (mean_icr, spread, len(icrs)))
        log("radius        %.0f mm     (currently assumed %.0f)"
            % (mean_r, G.PIVOT_RADIUS_MM))
        log("")
        if spread > 45.0:
            log("THE SAMPLES DISAGREE by %.0f degrees. That is not one arc -"
                % spread)
            log("it is slip, or a turn-dependent effect. Do NOT set")
            log("ARC_ICR_DEG from this; the model would be confidently wrong.")
            return 1
        log("consistent. To use it, set in fpms_rover2/geometry.py:")
        log("    ARC_ICR_DEG = %.0f" % mean_icr)
        log("    PIVOT_RADIUS_MM = %.0f" % mean_r)
        log("")
        log("then re-run this script: with the model on, the obstacle should")
        log("stop appearing to move. That is the check that it worked.")
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
