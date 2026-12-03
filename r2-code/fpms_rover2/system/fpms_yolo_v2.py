#!/usr/bin/env python3
"""FPMS YOLOv8 (RKNN) - correct pre/post-processing. 2026-10-01.

Replaces two bugs in the decode the rover agent used (fpms_yolo_npu.py, left
untouched for anything else that imports it):

  1. STRETCH. The 640x480 frame was resized to 640x640 (aspect distorted) and
     boxes were mapped back with ONE factor, 640/max(h, w) = 1.0 - so every
     box y and height came back 33% too large. Now: letterbox (keep aspect,
     pad), then undo exactly that pad + scale.
  2. SCORE x SCORE-SUM. The yolov8 RKNN export gives, per stride, box / class
     scores / score_sum. score_sum is a cheap "anything here?" pre-filter
     (rknn_model_zoo uses it only to skip cells), NOT an objectness. Multiplying
     the class score by it pushed real objects under the threshold. Now the
     class score is the confidence, as in the reference post-process.

    letterbox(frame) -> (img_rgb_640, (scale, padx, pady))
    decode(outputs, meta, ih, iw) -> boxes(xyxy, frame px), scores, classes
"""
import cv2
import numpy as np

MODEL = "/home/ubuntu/yolo/yolov8n.rknn"
SIZE = 640
CONF = 0.30
NMS = 0.45
MAX_DETS = 10


def letterbox(frame, size=SIZE):
    h, w = frame.shape[:2]
    s = min(size / w, size / h)
    nw, nh = int(round(w * s)), int(round(h * s))
    px, py = (size - nw) // 2, (size - nh) // 2
    img = cv2.resize(frame, (nw, nh), interpolation=cv2.INTER_LINEAR)
    out = np.full((size, size, 3), 114, np.uint8)
    out[py:py + nh, px:px + nw] = img
    return cv2.cvtColor(out, cv2.COLOR_BGR2RGB), (s, px, py)


def _dfl(x):
    n, c, h, w = x.shape
    x = x.reshape(n, 4, c // 4, h, w)
    e = np.exp(x - x.max(axis=2, keepdims=True))
    p = e / e.sum(axis=2, keepdims=True)
    a = np.arange(c // 4, dtype=np.float32).reshape(1, 1, -1, 1, 1)
    return (p * a).sum(axis=2)


def decode(outputs, meta, ih, iw, conf_th=CONF, nms_th=NMS, max_dets=MAX_DETS):
    s, px, py = meta
    B, S, C = [], [], []
    for i, stride in enumerate((8, 16, 32)):
        bf, cf, sumf = outputs[i * 3], outputs[i * 3 + 1], outputs[i * 3 + 2]
        _, nc, h, w = cf.shape
        keep_cells = sumf.reshape(-1) >= conf_th          # the pre-filter, as intended
        if not keep_cells.any():
            continue
        bd = _dfl(bf)
        yv, xv = np.meshgrid(np.arange(h), np.arange(w), indexing="ij")
        gx, gy = (xv + 0.5).reshape(-1), (yv + 0.5).reshape(-1)
        l, t, r, b = (bd[0, k].reshape(-1) for k in range(4))
        boxes = np.stack([gx - l, gy - t, gx + r, gy + b], 1) * stride
        sc = cf[0].reshape(nc, -1).T
        cid, conf = sc.argmax(1), sc.max(1)
        k = keep_cells & (conf >= conf_th)
        if k.any():
            B.append(boxes[k]); S.append(conf[k]); C.append(cid[k])
    if not B:
        return np.zeros((0, 4)), np.zeros(0), np.zeros(0, int)
    boxes, scores, classes = np.concatenate(B), np.concatenate(S), np.concatenate(C)
    boxes[:, [0, 2]] = (boxes[:, [0, 2]] - px) / s          # undo the letterbox
    boxes[:, [1, 3]] = (boxes[:, [1, 3]] - py) / s
    boxes[:, [0, 2]] = boxes[:, [0, 2]].clip(0, iw - 1)
    boxes[:, [1, 3]] = boxes[:, [1, 3]].clip(0, ih - 1)
    keep = []
    for c in np.unique(classes):
        m = np.where(classes == c)[0]
        xywh = [[float(x1), float(y1), float(x2 - x1), float(y2 - y1)] for x1, y1, x2, y2 in boxes[m]]
        idx = cv2.dnn.NMSBoxes(xywh, scores[m].tolist(), conf_th, nms_th)
        if len(idx):
            keep.extend(m[np.array(idx).flatten()].tolist())
    keep = sorted(keep, key=lambda i: -scores[i])[:max_dets]
    return boxes[keep], scores[keep], classes[keep]
