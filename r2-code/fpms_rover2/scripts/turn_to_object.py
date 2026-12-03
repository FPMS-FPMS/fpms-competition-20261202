#!/usr/bin/env python3
"""Turn LEFT until the LiDAR has an object dead ahead AND the camera has an
object in the middle of the frame. That is all it does - no driving.

    python3 scripts/turn_to_object.py --run
      --lidar-tol 3    LiDAR "dead ahead" (deg)
      --cam-tol 5      camera "in the middle" (deg)
      --max 360        give up after this much left turn

OPERATOR 2026-09-27: "turn left until lidar sees M2, and Camera sees object
in middle. thats it". Step by step - nothing else is bolted on.

It centres the LiDAR on each object it meets turning left, then asks the
camera. Objects already checked end up to the RIGHT and are never re-locked.
Every stop logs what BOTH sensors saw, so if they never agree the log says
by how much - on 2026-09-27 the camera read 12-15 deg right of the LiDAR in
every run, which looks like a mounting offset.
"""
import argparse, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import rclpy
from fpms_rover2 import geometry as G
from fpms_rover2 import ros_node as R
from fpms_rover2.estimator import PoseEstimator
from fpms_rover2.motion import StrongTurn

OBJ_MIN_W, OBJ_MAX_W, OBJ_MAX_MM = 60.0, 320.0, 2200.0
AHEAD_WINDOW = (-3.0, 14.0)     # consider objects from just right to this far left

# --target m1: OPERATOR "increase lidar view so it can see M1 ... ONLY TURN".
# The first run DID see M1 (+0.5 deg, 1109 mm, 213 wide) - the CAMERA refused
# it at -21.7 deg. So in this mode the LiDAR decides and the camera is only
# reported. Window is +-60 deg; the target is picked by size and distance:
M1_VIEW_DEG = 60.0
M1_MIN_W, M1_MAX_W = 150.0, 300.0      # the tree read 211..256 wide all day
M1_MIN_MM, M1_MAX_MM = 800.0, 1400.0   # inside the arena. Excludes the
                                       # obstacle (~500 mm) and the 'bed' the
                                       # first run stopped on (1552 mm, 135 wide)
M1_SWEEP_DEG = 30.0
STEP_DEG = 10.0                  # sweep step when nothing is ahead
PASS_DEG = 9.0                   # after checking one, turn this far past it


def lidar_ahead(perc, chassis):
    """(bearing, range, width) of the object nearest the nose inside the
    AHEAD_WINDOW, median over 3 scans, or None."""
    hits = []
    for _ in range(3):
        s = chassis.fresh_scan(timeout=4.0)
        if s is None:
            continue
        for (b, r, w, n) in perc.clusters(s):
            b = G.norm_deg(b)
            if n >= 5 and r <= OBJ_MAX_MM and OBJ_MIN_W <= w <= OBJ_MAX_W \
                    and AHEAD_WINDOW[0] <= b <= AHEAD_WINDOW[1]:
                hits.append((b, r, w))
    if not hits:
        return None
    # the object nearest the nose; median it over the scans that saw it
    b0 = min(hits, key=lambda h: abs(h[0]))[0]
    same = sorted([h for h in hits if abs(h[0] - b0) < 5.0])
    return same[len(same) // 2]


def lidar_m1(perc, chassis):
    """The M1-sized object nearest the nose within +-M1_VIEW_DEG: (bearing,
    range, width), median over 3 scans, or None."""
    hits = []
    for _ in range(3):
        s = chassis.fresh_scan(timeout=4.0)
        if s is None:
            continue
        for (b, r, w, n) in perc.clusters(s):
            b = G.norm_deg(b)
            if n >= 5 and M1_MIN_MM <= r <= M1_MAX_MM \
                    and M1_MIN_W <= w <= M1_MAX_W and abs(b) <= M1_VIEW_DEG:
                hits.append((b, r, w))
    if len(hits) < 2:                  # must show in at least 2 of 3 scans
        return None
    b0 = min(hits, key=lambda h: abs(h[0]))[0]
    same = sorted([h for h in hits if abs(h[0] - b0) < 5.0])
    if len(same) < 2:
        return None
    return same[len(same) // 2]


def camera_middle(node, chassis, window_s=1.2):
    """The camera detection nearest the middle over a short window:
    (bearing, label, conf, frames_seen, frames_total) or None."""
    t0 = time.time(); frames = 0; best = None; seen = 0
    last = None
    while time.time() - t0 < window_s:
        chassis.pump(0.1)
        cam = node.cam
        if cam is None or cam is last:
            continue
        last = cam; frames += 1
        dets = cam.get("detections") or []
        if dets:
            seen += 1
        for d in dets:
            b = float(d.get("bearing_deg", 0.0))
            lab = d.get("label") or d.get("name") or d.get("class") or "?"
            conf = float(d.get("conf") or d.get("confidence") or d.get("score") or 0.0)
            if best is None or abs(b) < abs(best[0]):
                best = (b, lab, conf)
    if best is None:
        return None
    return best + (seen, frames)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", action="store_true")
    ap.add_argument("--lidar-tol", type=float, default=3.0)
    ap.add_argument("--cam-tol", type=float, default=5.0)
    ap.add_argument("--max", type=float, default=360.0)
    ap.add_argument("--target", choices=["any", "m1"], default="any",
                    help="m1: find the M1 tree with a +-60 deg LiDAR view, turn "
                         "the SHORT way onto it, camera reported only")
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
            log("ESTOP LATCHED - restart fpms-cored. Not turning.")
            return 1
        log("stop when: LiDAR object within +-%.0f deg AND camera object within "
            "+-%.0f deg" % (a.lidar_tol, a.cam_tol))
        if not a.run:
            L = lidar_ahead(perc, chassis); C = camera_middle(node, chassis)
            log("LiDAR ahead: %s" % ("%+.1f deg %.0f mm %.0f wide" % L if L else "nothing"))
            log("camera:      %s" % ("%+.1f deg '%s' conf %.2f (%d/%d frames)" % C if C else "nothing"))
            log("(check only - --run to turn)")
            return 0
        if not act.arm(True):
            return 1
        armed = True
        turn = StrongTurn(chassis, pose, log=lambda *x: None)   # quiet bursts
        h0 = pose.heading
        checked = 0

        if a.target == "m1":
            swept = 0.0
            for _ in range(30):
                L = lidar_m1(perc, chassis)
                if L is None:
                    if swept >= a.max:
                        log("M1 not found within %.0f deg of sweep" % a.max)
                        return 1
                    log("M1 not in the +-%.0f deg view -> sweep left %.0f"
                        % (M1_VIEW_DEG, M1_SWEEP_DEG))
                    ok, _, why = turn.by(M1_SWEEP_DEG, "sweep for M1")
                    if not ok:
                        log("TURN STOPPED: %s" % why); return 1
                    swept += M1_SWEEP_DEG
                    continue
                C = camera_middle(node, chassis)
                log("M1: LiDAR %+5.1f deg %4.0f mm %3.0f wide | %s" % (L + (
                    "camera %+5.1f deg '%s' (%d/%d frames), gap %+.1f"
                    % (C[0], C[1], C[3], C[4], C[0] - L[0]) if C else
                    "camera: nothing",)))
                if abs(L[0]) <= a.lidar_tol:
                    log("")
                    log("STOP: facing M1 (LiDAR %+.1f deg, %.0f mm). Only turned."
                        % (L[0], L[1]))
                    return 0
                log("   turning %+.1f deg straight onto it" % L[0])
                ok, _, why = turn.by(L[0], "onto M1")
                if not ok:
                    log("TURN STOPPED: %s" % why); return 1
            log("gave up after 30 steps"); return 1
        while G.diff_deg(pose.heading, h0) % 360.0 <= a.max or checked == 0:
            turned = G.diff_deg(pose.heading, h0) % 360.0
            if turned > a.max:
                break
            L = lidar_ahead(perc, chassis)
            if L is None:
                log("turned %5.1f | LiDAR: nothing ahead -> step %+.0f" % (turned, STEP_DEG))
                ok, _, why = turn.by(STEP_DEG, "sweep left")
                if not ok:
                    log("TURN STOPPED: %s" % why); return 1
                continue
            if abs(L[0]) > a.lidar_tol:
                ok, _, why = turn.by(L[0], "centre the LiDAR")
                if not ok:
                    log("TURN STOPPED: %s" % why); return 1
                L = lidar_ahead(perc, chassis) or L
            C = camera_middle(node, chassis)
            checked += 1
            turned = G.diff_deg(pose.heading, h0) % 360.0
            ltxt = "LiDAR %+5.1f deg %4.0f mm %3.0f wide" % L
            ctxt = ("camera %+5.1f deg '%s' conf %.2f (%d/%d frames)" % C
                    if C else "camera: nothing")
            both = abs(L[0]) <= a.lidar_tol and C is not None and abs(C[0]) <= a.cam_tol
            log("turned %5.1f | object %d | %s | %s%s" % (
                turned, checked, ltxt, ctxt,
                "" if C is None else " | camera-LiDAR gap %+.1f" % (C[0] - L[0])))
            if both:
                log("")
                log("STOP: LiDAR has it dead ahead AND the camera has it in the middle")
                log("      after %.1f deg of left turn" % turned)
                return 0
            ok, _, why = turn.by(PASS_DEG, "move past it")
            if not ok:
                log("TURN STOPPED: %s" % why); return 1
        log("")
        log("NO HEADING where both agree within %.0f deg of left turn. %d objects"
            % (a.max, checked))
        log("checked - see the camera-LiDAR gap on each line above.")
        return 1
    finally:
        try:
            chassis.stop()
            if armed:
                act.arm(False)
        except Exception:
            pass
        node.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
