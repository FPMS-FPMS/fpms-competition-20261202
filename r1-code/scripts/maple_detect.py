#!/usr/bin/env python3
"""maple_detect - find the RED MAPLE (M3) by COLOUR + 3D SHAPE with the Orbbec Gemini 2 (2026-11-12).

Operator: "By its red color and SHAPE! There can be other red objects during that competition too! You have a stereo
depth camera - use it!" The official orbbec_camera driver (OrbbecSDK_ROS2 2.9.3) aligns depth to colour in hardware
(depth_registration + align_mode HW), so every colour pixel has its own depth: the colour picks maple-red pixels, the
depth turns them into 3D points on the rover's body frame (camera mount from ~/.fpms_camera_mount.json), and each
red clump is judged by its SHAPE:

  colour     orange-red maple leaves: hue -8..16 (OpenCV units, red wraps at 180), saturated (S >= 130)
             - the wood floor / stairs / wall are hue 16-18 and duller (S 100-135); flags are true red + white
  height     a canopy standing on the carpet: points 30..700 mm above it (the wood floor is AT carpet height)
  size       width and height of the clump in mm (not pixels - the range is known)
  volume     leaves are a 3-D clump: front-to-back thickness and a non-flat point cloud (PCA). A flag, a red card,
             a red box face are FLAT.
  learned    SET M3 LOOK saves the real maple's numbers (~/.fpms_looks/M3/maple.json); later detections must match
             them (size +-45 %, colour, bottom height), so a different red object of another size does not count.

Pure numpy + OpenCV on a 2x-downsampled frame (light: the depth preview node runs it 3x a second).
"""
import json
import math
import os

import cv2
import numpy as np

SIG_F = os.path.expanduser("~/.fpms_looks/M3/maple.json")
DEFAULT_COLOUR = {"h_lo": -8.0, "h_hi": 16.0, "s_min": 130.0, "v_min": 55.0}
MIN_H_MM, MAX_H_MM = 30.0, 700.0        # above the carpet
MAX_RANGE_MM = 2600.0                   # the arena; the stairs / far wall are 3 m+
MIN_PX = 600                            # full-resolution red pixels in a clump
FACE_DEPTH_MM = 350.0                   # a clump = its nearest face + this much behind it
# shape without a learned signature (measured 2026-11-12 on the maple at 1.77 m)
DEFAULT_SHAPE = {"w": (120.0, 520.0), "tall": (100.0, 520.0), "thick_min": 25.0, "flat_max": 0.92, "fill_max": 0.92}


def load_sig(path=SIG_F):
    try:
        return json.load(open(path))
    except Exception:
        return None


def _mount(mm):
    if "h" in mm:
        return mm
    return {"h": float(mm.get("height_mm", 241.0)), "p": math.radians(float(mm.get("pitch_down_deg", 2.9))),
            "yaw": math.radians(float(mm.get("yaw_left_deg", 0.0))), "fwd": float(mm.get("lens_fwd_mm", 0.0)),
            "left": float(mm.get("lens_left_mm", 0.0))}


def red_mask(bgr, colour=None):
    c = dict(DEFAULT_COLOUR, **(colour or {}))
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    h = hsv[..., 0].astype(np.int16)
    hh = np.where(h > 90, h - 180, h)
    return (hh >= c["h_lo"]) & (hh <= c["h_hi"]) & (hsv[..., 1] >= c["s_min"]) & (hsv[..., 2] >= c["v_min"]), hh, hsv


def clumps(bgr, depth_mm, K, mount, colour=None, step=2):
    """Every red clump with its 3-D numbers, biggest first. depth_mm is ALIGNED to bgr (HW D2C), 0 = no depth."""
    mt = _mount(mount)
    b = bgr[::step, ::step]
    d = depth_mm[::step, ::step].astype(np.float32)
    col, hh, hsv = red_mask(b, colour)
    fx, cx, fy, cy = K[0], K[2], K[4], K[5]
    Hh, Ww = d.shape
    v, u = np.mgrid[0:Hh, 0:Ww]
    u, v = u * float(step), v * float(step)
    X, Y = (u - cx) * d / fx, (v - cy) * d / fy
    hgt = mt["h"] - d * math.sin(mt["p"]) - Y * math.cos(mt["p"])
    fh = d * math.cos(mt["p"]) - Y * math.sin(mt["p"])
    L = -X
    bx = mt["fwd"] + fh * math.cos(mt["yaw"]) - L * math.sin(mt["yaw"])
    by = mt["left"] + fh * math.sin(mt["yaw"]) + L * math.cos(mt["yaw"])
    ok = (d > 150) & (d < MAX_RANGE_MM) & (hgt > MIN_H_MM) & (hgt < MAX_H_MM)
    # leaves have gaps between them: close the COLOUR mask first, then demand depth on the pixels used
    # 2026-11-21: NOT the carpet. In the evening light the green carpet passes the leaf-green test; grouped by colour alone it
    # joined the moss rocks and the orange tree into ONE clump, whose nearest-face cut (FACE_DEPTH_MM) then dropped the tree at
    # 1.6 m (dry run from HOME: 'tree: none (1 green clumps)'). Pixels with real depth at carpet height never join a clump.
    floor = (d > 0) & (hgt <= MIN_H_MM)
    cm = cv2.morphologyEx((col & ~floor).astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    cm = cv2.morphologyEx(cm, cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))
    n, lab, st, _ = cv2.connectedComponentsWithStats(cm, 8)
    out = []
    for i in range(1, n):
        if st[i, cv2.CC_STAT_AREA] * step * step < MIN_PX:
            continue
        k = (lab == i) & col & ok
        if k.sum() * step * step < MIN_PX // 2:
            continue
        near = float(np.percentile(d[k], 5))
        # 2026-11-21: the DENSEST depth slab, when it clearly outweighs the nearest one. From HOME the obstacle maple's
        # yellow-green leaf edges (728 mm) touched the orange tree's leaves (1612 mm) in one clump; 'nearest face + 350'
        # then kept 216 of 3244 px and the tree vanished. A lone tree / maple keeps the old nearest-face cut exactly.
        dk = np.sort(d[k])
        n_near = int(np.searchsorted(dk, near + FACE_DEPTH_MM, side='right'))
        cnt = np.searchsorted(dk, dk + FACE_DEPTH_MM, side='right') - np.arange(dk.size)
        j = int(np.argmax(cnt))
        if cnt[j] > 1.5 * n_near:
            k &= (d >= dk[j]) & (d <= dk[j] + FACE_DEPTH_MM)
        else:
            k &= d <= near + FACE_DEPTH_MM
        npx = int(k.sum())
        if npx * step * step < MIN_PX // 2:
            continue
        P = np.stack([bx[k], by[k], hgt[k]], 1)
        lo, hi = np.percentile(P[:, 1], [4, 96])
        bot, top = np.percentile(P[:, 2], [4, 96])
        f10, f90 = np.percentile(P[:, 0], [10, 90])
        fwd, mid = float(np.median(P[:, 0])), float((lo + hi) / 2.0)
        ev = np.sort(np.linalg.eigvalsh(np.cov((P - P.mean(0)).T)))           # ascending
        x, y, w, h = st[i, 0], st[i, 1], st[i, 2], st[i, 3]
        edge = x <= 1 or y <= 1 or x + w >= Ww - 1 or y + h >= Hh - 1
        out.append({
            "b": round(math.degrees(math.atan2(mid, fwd)), 2), "r": round(math.hypot(fwd, mid)),
            "fwd": round(fwd), "left": round(mid), "w": round(float(hi - lo)), "tall": round(float(top - bot)),
            "bot": round(float(bot)), "top": round(float(top)), "thick": round(float(f90 - f10)),
            # flatness: the thinnest direction's spread vs the middle one (1 = a perfect sheet, ~0.3-0.7 = a clump)
            "flat": round(float(1.0 - math.sqrt(max(ev[0], 0.0) / max(ev[1], 1e-6))), 3),
            "fill": round(float(npx / max(1.0, w * h)), 3), "hue": round(float(np.median(hh[k])), 1),
            "sat": round(float(np.median(hsv[..., 1][k]))), "px": npx * step * step, "edge": bool(edge),
            "box": [int(x * step), int(y * step), int(w * step), int(h * step)]})
    out.sort(key=lambda o: -o["px"])
    return out


def judge(c, sig=None):
    """(is_maple, score 0..1, why). With a learned signature: size/colour must match it; without: the default shape."""
    why = []
    if sig:
        s = sig["shape"]
        for key, tol in (("w", 0.45), ("tall", 0.45)):
            ratio = c[key] / max(1.0, s[key])
            if c["edge"] and ratio < 1.0:
                continue                                  # cut by the image edge: may be partial
            if not (1 - tol) <= ratio <= (1 + tol):
                why.append("%s %d vs learned %d" % (key, c[key], s[key]))
        if abs(c["bot"] - s["bot"]) > 110 and not c["edge"]:
            why.append("bottom %d mm vs learned %d" % (c["bot"], s["bot"]))
        if abs(c["hue"] - s["hue"]) > 10:              # 2026-11-21: was 6 - morning light read hue 2 vs learned 9
            why.append("hue %.0f vs learned %.0f" % (c["hue"], s["hue"]))
        thick_min = max(15.0, 0.35 * s["thick"])
    else:
        lo, hi = DEFAULT_SHAPE["w"]
        if not lo <= c["w"] <= hi and not (c["edge"] and c["w"] > lo):
            why.append("width %d mm" % c["w"])
        lo, hi = DEFAULT_SHAPE["tall"]
        if not lo <= c["tall"] <= hi and not (c["edge"] and c["tall"] > lo):
            why.append("height %d mm" % c["tall"])
        thick_min = DEFAULT_SHAPE["thick_min"]
    if c["thick"] < thick_min:
        why.append("FLAT front-to-back (%d mm < %d)" % (c["thick"], thick_min))
    if c["flat"] > DEFAULT_SHAPE["flat_max"]:
        why.append("a flat sheet (flatness %.2f)" % c["flat"])
    if c["fill"] > DEFAULT_SHAPE["fill_max"]:
        why.append("solid block of colour (fill %.2f) - leaves have gaps" % c["fill"])
    score = max(0.0, 1.0 - 0.34 * len(why))
    return (not why), round(score, 2), ("; ".join(why) or "colour + shape match")


def find(bgr, depth_mm, K, mount, sig=None, step=2):
    """-> (best maple or None, all clumps with verdicts)."""
    sig = sig if sig is not None else load_sig()
    cs = clumps(bgr, depth_mm, K, mount, (sig or {}).get("colour"), step)
    best = None
    for c in cs:
        c["maple"], c["score"], c["why"] = judge(c, sig)
        if c["maple"] and (best is None or c["px"] > best["px"]):
            best = c
    return best, cs


def learn(bgr, depth_mm, K, mount, step=2):
    """The signature from a capture facing the maple: the biggest red clump that passes the DEFAULT shape, nearest
    the image centre. Colour bounds are re-fit on its own pixels. -> (sig, why)."""
    cs = clumps(bgr, depth_mm, K, mount, None, step)
    good = [c for c in cs if judge(c, None)[0]]
    if not good:
        return None, "no red clump with a maple shape in view (%d red clumps: %s)" % (
            len(cs), "; ".join("%d px %s" % (c["px"], judge(c, None)[2]) for c in cs[:4]))
    c = max(good, key=lambda c: c["px"] - 40.0 * abs(c["b"]))
    x, y, w, h = c["box"]
    col, hh, hsv = red_mask(bgr[y:y + h, x:x + w])
    dd = depth_mm[y:y + h, x:x + w]
    k = col & (dd > 0)
    colour = dict(DEFAULT_COLOUR)
    if k.sum() > 200:
        colour = {"h_lo": float(max(-12, np.percentile(hh[k], 3) - 2)), "h_hi": float(min(20, np.percentile(hh[k], 97) + 2)),
                  "s_min": float(max(110, np.percentile(hsv[..., 1][k], 8))), "v_min": float(max(45, np.percentile(hsv[..., 2][k], 3)))}
    sig = {"shape": {k2: c[k2] for k2 in ("w", "tall", "bot", "top", "thick", "flat", "fill", "hue", "r")},
           "colour": colour, "box": c["box"], "learned_at_range_mm": c["r"]}
    return sig, "learned: %d mm wide, %d tall (%d-%d above the carpet), %d thick, flatness %.2f, hue %.0f, at %d mm" % (
        c["w"], c["tall"], c["bot"], c["top"], c["thick"], c["flat"], c["hue"], c["r"])


if __name__ == "__main__":
    import sys
    z = np.load(sys.argv[1])
    bgr = z["color"] if str(z["color_encoding"]) != "rgb8" else cv2.cvtColor(z["color"], cv2.COLOR_RGB2BGR)
    D = z["depth"].astype(np.float32)
    D[D == 0] = np.nan
    import warnings
    warnings.filterwarnings("ignore")
    dm = np.nan_to_num(np.nanmedian(D, 0) if D.ndim == 3 else D, nan=0).astype(np.uint16)
    mount = json.load(open(sys.argv[2]))
    sig = json.load(open(sys.argv[3])) if len(sys.argv) > 3 else None
    best, cs = find(bgr, dm, z["color_K"], mount, sig if sig is not None else {})
    for c in cs:
        print("%-5s b %+6.1f r %5d | w %4d tall %4d (%3d-%3d up) thick %4d flat %.2f fill %.2f hue %5.1f sat %3d px %6d%s | %s"
              % ("MAPLE" if c["maple"] else "  no", c["b"], c["r"], c["w"], c["tall"], c["bot"], c["top"], c["thick"],
                 c["flat"], c["fill"], c["hue"], c["sat"], c["px"], " EDGE" if c["edge"] else "", c["why"]))
    print("BEST:", None if best is None else {k: best[k] for k in ("b", "r", "w", "tall", "box")})
