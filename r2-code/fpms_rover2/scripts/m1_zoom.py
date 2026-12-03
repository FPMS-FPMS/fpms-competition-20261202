#!/usr/bin/env python3
"""Zoomed camera check for a far target (2026-10-25).

    python3 scripts/m1_zoom.py <lidar_bearing_deg> <range_mm>

At 1.7 m M1 is ~25 px wide, too small for YOLO on the full 640x480 frame.
This crops the frame around where the target MUST be (camera model from
fpms_fusion.py: axis 5.5 deg right of LiDAR zero, f = 452 px, horizon row
106, lens 300 mm up), enlarges the crop ~3x and runs the same NPU model on
it. Prints one JSON line: {"ok", "hits": [{label, conf, bearing}], ...}.
Saves the annotated crop to /tmp/m1_zoom.jpg so a person can check it.
"""
import json, math, sys, time, urllib.request
import numpy as np, cv2

W, H, F_PX, CAM_YAW, CY, CAM_H = 640, 480, 452.0, -5.5, 106.0, 300.0
PLANT_H = 450.0
FRAME_URL = "http://127.0.0.1:8095/api/camera/frame.jpg"
YOLO_DIR = "/home/ubuntu/yolo"
CONF = float(sys.argv[3]) if len(sys.argv) > 3 else 0.20


# 2026-10-25: the camera now agrees with the LiDAR to ~1 deg on the linear
# 60 deg model fpms_camera_awareness.py publishes (obstacle: camera +2.6,
# LiDAR +1.5). The fusion constants (axis 5.5 deg right, f 452) are from
# 2026-10-01 and no longer match - the crop was ~60 px off.
HFOV = 60.0


def x_of(bearing):            # LiDAR bearing (+ left) -> image column
    return W / 2 - bearing / HFOV * W


def bearing_of(x):
    return -(x / W - 0.5) * HFOV


def main():
    bearing, rng = float(sys.argv[1]), float(sys.argv[2])
    out = {"ok": False, "bearing_expected": bearing, "hits": []}
    try:
        frame = cv2.imdecode(np.frombuffer(urllib.request.urlopen(FRAME_URL, timeout=5).read(),
                                           np.uint8), cv2.IMREAD_COLOR)
    except Exception as e:
        out["error"] = "no camera frame: %s" % e; print(json.dumps(out)); return 1
    xc = x_of(bearing)
    y_floor = CY + F_PX * CAM_H / max(rng, 300.0)
    y_top = CY - F_PX * (PLANT_H - CAM_H) / max(rng, 300.0)
    half_w = max(70, (y_floor - y_top) * 0.75)
    x0, x1 = int(max(0, xc - half_w)), int(min(W, xc + half_w))
    y0, y1 = int(max(0, y_top - 30)), int(min(H, y_floor + 30))
    crop = frame[y0:y1, x0:x1].copy()
    if crop.size == 0:
        out["error"] = "target is outside the camera view (x %.0f)" % xc; print(json.dumps(out)); return 1
    scale = 640.0 / max(crop.shape[1], crop.shape[0])
    big = cv2.resize(crop, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
    sys.path.insert(0, YOLO_DIR)
    import fpms_yolo_npu as ynpu, fpms_yolo_v2 as yv2
    from rknnlite.api import RKNNLite
    rk = RKNNLite()
    if rk.load_rknn(ynpu.MODEL) != 0 or rk.init_runtime() != 0:
        out["error"] = "NPU init failed"; print(json.dumps(out)); return 1
    try:
        names = json.load(open(YOLO_DIR + "/custom_labels.json"))
    except Exception:
        names = {}
    try:
        from importlib import import_module
        coco = getattr(import_module("fpms_yolo_npu"), "COCO_NAMES", None) or getattr(yv2, "COCO_NAMES", None)
    except Exception:
        coco = None
    ih, iw = big.shape[:2]
    img, meta = yv2.letterbox(big)
    outputs = rk.inference(inputs=[np.expand_dims(img, 0)])
    boxes, scores, classes = yv2.decode(outputs, meta, ih, iw, conf_th=CONF)
    rk.release()
    for b, s, c in zip(boxes, scores, classes):
        cid = int(c)
        lab = names.get(str(cid)) or (coco[cid] if coco and 0 <= cid < len(coco) else
              {58: "potted plant", 75: "vase", 41: "cup"}.get(cid, "class_%d" % cid))
        bx = x0 + (b[0] + b[2]) / 2.0 / scale
        hb = round(bearing_of(bx), 1)
        out["hits"].append({"label": lab, "conf": round(float(s), 2), "bearing": hb})
        bb = [int(v) for v in b]
        cv2.rectangle(big, (bb[0], bb[1]), (bb[2], bb[3]), (0, 220, 0), 2)
        cv2.putText(big, "%s %.2f %+.1f" % (lab, s, hb), (bb[0], max(12, bb[1] - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 220, 0), 1)
    cv2.imwrite("/tmp/m1_zoom.jpg", big)
    out.update(ok=True, crop=[x0, y0, x1, y1], zoom=round(scale, 2))
    print(json.dumps(out)); return 0


if __name__ == "__main__":
    sys.exit(main())
