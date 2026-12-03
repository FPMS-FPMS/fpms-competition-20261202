#!/usr/bin/env python3
"""Turn in place until the camera has a named object in the middle. TURNS ONLY.

    python3 scripts/center_on.py --run --labels bowl,cup [--dir right]

The target is chosen by LABEL, never "whatever is centred": the first
turn-until-centred attempt (turn_to_object.py) stopped on a 'bed' outside the
arena. The camera's own refill tube is in every frame and is detected as
'toothbrush' / 'baseball bat' - label filtering is what ignores it.

A sighting counts only if it shows in >= MIN_FRAMES frames of a window taken
AFTER the turn has settled (the camera publishes ~2 fps and lags), and is at
least MIN_WIDTH of the frame wide. The bearing is the median over the window.
Centring iterates, so a wrong field-of-view scale (HFOV is still the assumed
60 deg) only makes steps over/undershoot - it still converges on the middle.
"""
import argparse, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import rclpy
from fpms_rover2 import geometry as G
from fpms_rover2 import ros_node as R
from fpms_rover2.estimator import PoseEstimator
from fpms_rover2.motion import StrongTurn

SETTLE_S = 1.6
WINDOW_S = 2.0
MIN_FRAMES = 2
MIN_WIDTH = 0.15
SEARCH_STEP = 20.0
MAX_STEPS = 30


def sight(node, chassis, labels):
    chassis.stop(); chassis.pump(SETTLE_S)
    last, frames, hits, t = None, 0, [], time.time()
    while time.time() - t < WINDOW_S:
        chassis.pump(0.1)
        cam = node.cam
        if cam is None or cam is last:
            continue
        last = cam; frames += 1
        best = None
        for d in cam.get("detections") or []:
            if (d.get("label") or "") in labels and float(d.get("width_frac") or 0) >= MIN_WIDTH:
                b = float(d.get("bearing_deg", 0.0))
                if best is None or abs(b) < abs(best[0]):
                    best = (b, d.get("label"), float(d.get("conf") or 0))
        if best:
            hits.append(best)
    if len(hits) < MIN_FRAMES:
        return None, frames, len(hits)
    bs = sorted(h[0] for h in hits)
    return (bs[len(bs) // 2], hits[-1][1], max(h[2] for h in hits)), frames, len(hits)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", action="store_true")
    ap.add_argument("--labels", default="bowl,cup")
    ap.add_argument("--dir", choices=["left", "right"], default="right")
    ap.add_argument("--tol", type=float, default=5.0)
    ap.add_argument("--max", type=float, default=400.0)
    a = ap.parse_args()
    labels = set(x.strip() for x in a.labels.split(",") if x.strip())
    t0 = time.time()
    def log(*x):
        print("%s %6.1fs %s" % (time.strftime("%H:%M:%S"), time.time() - t0,
                                " ".join(str(v) for v in x)), flush=True)
    rclpy.init()
    node = R.RoverNode(); chassis = R.Chassis(node, log=log)
    pose = PoseEstimator(); act = R.Actuators(node, log=log)
    chassis.pump(1.0)
    armed = False
    try:
        if node.estop.blocking():
            log("ESTOP LATCHED - not turning"); return 1
        s, fr, n = sight(node, chassis, labels)
        log("looking for %s | now: %s (%d/%d frames)" % (
            sorted(labels), "%+.1f deg '%s' conf %.2f" % s if s else "not in view", n, fr))
        if not a.run:
            log("(check only - --run to turn)"); return 0
        if not act.arm(True):
            return 1
        armed = True
        turn = StrongTurn(chassis, pose, log=lambda *x: None)
        swept = 0.0
        step = SEARCH_STEP if a.dir == "left" else -SEARCH_STEP
        for _ in range(MAX_STEPS):
            if s is None:
                if swept >= a.max:
                    log("NOT FOUND within %.0f deg" % a.max); return 1
                ok, _, why = turn.by(step, "search")
                if not ok:
                    log("TURN STOPPED: %s" % why); return 1
                swept += abs(step)
                s, fr, n = sight(node, chassis, labels)
                log("searched %5.0f deg %-5s | %s" % (swept, a.dir, "%+.1f deg '%s' conf %.2f (%d/%d frames)"
                                                     % (s + (n, fr)) if s else "not in view (%d/%d)" % (n, fr)))
                continue
            if abs(s[0]) <= a.tol:
                log("")
                log("CENTRED: '%s' at %+.1f deg (tolerance %.0f). Stopped - turned only."
                    % (s[1], s[0], a.tol))
                return 0
            log("   turning %+.1f deg onto it" % s[0])
            ok, _, why = turn.by(s[0], "centre")
            if not ok:
                log("TURN STOPPED: %s" % why); return 1
            prev = s
            s, fr, n = sight(node, chassis, labels)
            log("   now: %s" % ("%+.1f deg '%s' conf %.2f (%d/%d frames)" % (s + (n, fr)) if s else
                                "LOST it (%d/%d frames) - it was at %+.1f" % (n, fr, prev[0])))
            if s is None:
                # lost after a centring turn: look back the way it came, once
                ok, _, why = turn.by(-prev[0] / 2.0, "look back")
                s, fr, n = sight(node, chassis, labels)
                if s is None:
                    log("still lost - stopping here rather than guessing"); return 1
        log("gave up after %d steps" % MAX_STEPS); return 1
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
