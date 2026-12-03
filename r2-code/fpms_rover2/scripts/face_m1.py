#!/usr/bin/env python3
"""Turn LEFT until M1 is in the middle - found and tracked by the LiDAR,
then confirmed by the camera. TURNS ONLY.

    python3 scripts/face_m1.py --run

M1 = the green plant in the white paper-towel pot. From the box it is the
object LEFT of the nose at ~+22 deg, ~1 m (LiDAR 2026-09-27: +22.5 / 1012 mm).
The obstacle (cardboard box) is dead ahead at ~0.4 m and is excluded by side
and range. Once acquired M1 is TRACKED, never re-chosen.

Why the LiDAR leads: the stock detector does not know M1 - it said 'vase' in
2 of 10 frames at the wrong bearing. The camera is the confirmation: a
'potted plant' or 'vase' within CAM_TOL of the middle, in >= 2 frames.
"""
import argparse, os, sys, time, urllib.request
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import rclpy
from fpms_rover2 import geometry as G
from fpms_rover2 import ros_node as R
from fpms_rover2.estimator import PoseEstimator
from fpms_rover2.motion import StrongTurn

LEFT_OF = 5.0            # first acquisition: must be LEFT of this ...
LEFT_MAX = 60.0          # ... and no further round than this. The first draft
                         # picked the NEAREST thing anywhere on the left and
                         # chose an object at +132 deg (829 mm) over M1 at
                         # +22. Turning left, M1 is the FIRST object met.
M1_MM = (700.0, 1500.0)
M1_W = (float(__import__("os").environ.get("M1_MIN_W", "50")), 320.0)
TRACK_GATE = 15.0
import os as _os
M1_MIN_N = int(_os.environ.get("M1_MIN_N", "4"))   # venue override; 4 = proven
LEFT_MAX = float(_os.environ.get("M1_LEFT_MAX", LEFT_MAX))   # venue override: M1 moved round to +116 deg 2026-10-25
LIDAR_TOL = 2.0
CAM_TOL = 8.0
CAM_LABELS = {"potted plant", "vase"}
SWEEP = 20.0


def m1_lidar(perc, chassis, left_of=None, near=None):
    hits = []
    for _ in range(3):
        s = chassis.fresh_scan(timeout=4.0)
        if s is None:
            continue
        for (b, r, w, n) in perc.clusters(s):
            b = G.norm_deg(b)
            if _os.environ.get("M1_DEBUG") and -10 < b < 60: print("   cluster %+.1f deg %.0f mm w %.0f n %d" % (b, r, w, n))
            if n < M1_MIN_N or not (M1_MM[0] <= r <= M1_MM[1]) or not (M1_W[0] <= w <= M1_W[1]):
                continue
            if left_of is not None and not (left_of < b <= LEFT_MAX):
                continue
            if near is not None and abs(b - near) > TRACK_GATE:
                continue
            hits.append((b, r, w))
    if _os.environ.get("M1_DEBUG"): print("   hits", hits, "M1_MM", M1_MM, "left_of", left_of, "near", near)
    if len(hits) < 2:
        return None
    # tracking: closest to where it should be; acquiring: the FIRST one met
    # turning left, i.e. the smallest bearing in the window
    key = (lambda h: abs(h[0] - near)) if near is not None else (lambda h: h[0])
    b0 = min(hits, key=key)[0]
    same = sorted(h for h in hits if abs(h[0] - b0) < 5.0)
    return same[len(same) // 2] if len(same) >= 2 else None


def camera(node, chassis, window=2.5):
    chassis.stop(); chassis.pump(1.5)
    last, frames, hits, labels, t = None, 0, [], {}, time.time()
    while time.time() - t < window:
        chassis.pump(0.1)
        cam = node.cam
        if cam is None or cam is last:
            continue
        last = cam; frames += 1
        for d in cam.get("detections") or []:
            lab = d.get("label") or "?"
            b = float(d.get("bearing_deg", 0.0))
            labels.setdefault(lab, []).append(b)
            if lab in CAM_LABELS and abs(b) <= CAM_TOL:
                hits.append((b, lab, float(d.get("conf") or 0)))
    return hits, frames, labels


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", action="store_true")
    ap.add_argument("--max", type=float, default=360.0)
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
            log("ESTOP LATCHED - not turning"); return 1
        m = m1_lidar(perc, chassis, left_of=LEFT_OF)
        log("M1 on the LiDAR now: %s" % ("%+.1f deg, %.0f mm, %.0f wide" % m if m else "not in view on the left"))
        if not a.run:
            log("(check only - --run to turn)"); return 0
        if not act.arm(True):
            return 1
        armed = True
        turn = StrongTurn(chassis, pose, log=lambda *x: None)
        swept, track = 0.0, None
        for _ in range(25):
            m = m1_lidar(perc, chassis, left_of=None if track is not None else LEFT_OF, near=track)
            if m is None:
                if track is not None:
                    log("LOST M1 while tracking - stopping"); return 1
                if swept >= a.max:
                    log("M1 not found within %.0f deg" % a.max); return 1
                log("M1 not on the left yet - sweep left %.0f" % SWEEP)
                ok, _, why = turn.by(SWEEP, "search")
                if not ok:
                    log("TURN STOPPED: %s" % why); return 1
                swept += SWEEP
                continue
            log("M1 on the LiDAR: %+.1f deg, %.0f mm, %.0f wide" % m)
            if abs(m[0]) <= LIDAR_TOL:
                break
            ok, _, why = turn.by(m[0], "onto M1")
            if not ok:
                log("TURN STOPPED: %s" % why); return 1
            track = 0.0
        else:
            log("gave up"); return 1
        act.arm(False); armed = False
        hits, frames, labels = camera(node, chassis)
        log("")
        log("LiDAR: M1 dead ahead at %+.1f deg, %.0f mm" % (m[0], m[1]))
        if hits:
            bs = sorted(h[0] for h in hits)
            log("CAMERA CONFIRMS: '%s' in the middle at %+.1f deg (%d hits in %d frames)"
                % (hits[-1][1], bs[len(bs) // 2], len(hits), frames))
        else:
            log("camera did NOT name it in the middle (%d frames). It saw: %s" % (
                frames, ", ".join("%s %+.0f (x%d)" % (k, sum(v) / len(v), len(v))
                                  for k, v in labels.items()) or "nothing"))
        try:
            jpg = urllib.request.urlopen("http://127.0.0.1:8095/api/camera/frame.jpg", timeout=5).read()
            open("/tmp/face_m1.jpg", "wb").write(jpg)
            log("frame saved /tmp/face_m1.jpg")
        except Exception as e:
            log("frame failed: %s" % e)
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
