#!/usr/bin/env python3
"""Turn in place, stopping every STEP deg, and save what the camera and the
LiDAR see at each stop. TURNS ONLY - never drives.

    python3 scripts/camera_sweep.py --run [--step 30] [--total 360]

Output: ~/camera_dataset/sweep_<time>/NN_<turned>.jpg + NN_<turned>.json
(detections, LiDAR clusters, heading). The frames are the first training
set for M1 / M2 / the water bowl AS THEY ARE, and the JSON pairs camera and
LiDAR bearings for calibrating the camera's field of view and yaw.
"""
import argparse, json, os, sys, time, urllib.request
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import rclpy
from fpms_rover2 import geometry as G
from fpms_rover2 import ros_node as R
from fpms_rover2.estimator import PoseEstimator
from fpms_rover2.motion import StrongTurn

FRAME_URL = "http://127.0.0.1:8095/api/camera/frame.jpg"
SETTLE_S = 1.5


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", action="store_true")
    ap.add_argument("--step", type=float, default=30.0)
    ap.add_argument("--total", type=float, default=360.0)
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
    out = os.path.expanduser("~/camera_dataset/sweep_" + time.strftime("%Y%m%d_%H%M%S"))
    armed = False
    try:
        if node.estop.blocking():
            log("ESTOP LATCHED - not turning"); return 1
        if not a.run:
            log("check only - would save to %s, %d stops of %.0f deg"
                % (out, int(a.total // a.step), a.step)); return 0
        os.makedirs(out, exist_ok=True)
        if not act.arm(True):
            return 1
        armed = True
        turn = StrongTurn(chassis, pose, log=lambda *x: None)
        h0 = pose.heading
        stops = int(round(a.total / a.step))
        for k in range(stops):
            if k:
                ok, _, why = turn.by(a.step, "sweep")
                if not ok:
                    log("TURN STOPPED at stop %d: %s" % (k, why)); break
            chassis.stop()
            chassis.pump(SETTLE_S)                  # let the frame catch up
            turned = G.norm_deg(pose.heading - h0) % 360.0
            # detections over ~1.2 s
            dets, frames, last, t = [], 0, None, time.time()
            while time.time() - t < 1.2:
                chassis.pump(0.1)
                if node.cam is not None and node.cam is not last:
                    last = node.cam; frames += 1
                    dets.extend(node.cam.get("detections") or [])
            s = chassis.fresh_scan(timeout=4.0)
            cl = [] if s is None else [
                {"bearing": round(G.norm_deg(b), 1), "range_mm": round(r),
                 "width_mm": round(w), "returns": n}
                for (b, r, w, n) in perc.clusters(s) if r < 3000]
            name = "%02d_%03d" % (k, int(round(turned)))
            try:
                with urllib.request.urlopen(FRAME_URL, timeout=5) as r:
                    jpg = r.read()
                open(os.path.join(out, name + ".jpg"), "wb").write(jpg)
            except Exception as e:
                jpg = b""; log("   frame failed: %s" % e)
            json.dump({"stop": k, "turned_deg": round(turned, 1),
                       "camera_frames": frames, "detections": dets,
                       "lidar_clusters": cl,
                       "ceiling_deg": (node.cam or {}).get("ceiling_deg")},
                      open(os.path.join(out, name + ".json"), "w"), indent=1)
            labs = {}
            for d in dets:
                labs.setdefault(d.get("label", "?"), []).append(float(d.get("bearing_deg", 0)))
            log("stop %2d  turned %5.1f | frame %5d B | camera: %s | LiDAR <1.5 m: %s" % (
                k, turned, len(jpg),
                ", ".join("%s %+.0f" % (l, sum(v) / len(v)) for l, v in labs.items()) or "nothing",
                ", ".join("%+.0f/%d" % (c["bearing"], c["range_mm"]) for c in cl
                          if c["range_mm"] < 1500 and 60 <= c["width_mm"] <= 400) or "nothing"))
        log("saved to %s" % out)
        print("OUTDIR " + out)
        return 0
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
