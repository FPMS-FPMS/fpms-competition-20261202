#!/usr/bin/env python3
"""tree_detect - find the ORANGE TREE (M1) by COLOUR + 3-D SHAPE with the Orbbec Gemini 2 (2026-11-15).

Operator: "It didn't spray on the tree! the tree is a green orange tree, it sprayed on the rock!" M1's camera facing
took the BIGGEST object within 650 mm (a rock). The tree = a GREEN leafy clump standing above the carpet (maple_detect's
3-D clump code with a green colour) that holds ORANGE FRUIT at the same depth. Measured 2026-11-15 on the real scene:
  tree leaves  hue 45 (p10-p90 14-115), S 93          orange fruit  hue 20 (15-42), S 228 (103-255)
  carpet       hue 69, S 77 - at carpet height (dropped by the 3-D height filter)
  other green tree hue 44, moss rock hue 48 - green but NO orange fruit;  red maple: orange-red leaves at its OWN depth
"""
import math

import cv2
import numpy as np

import maple_detect as md

GREEN = {"h_lo": 28.0, "h_hi": 75.0, "s_min": 55.0, "v_min": 30.0}
FRUIT = {"h_lo": 8.0, "h_hi": 28.0, "s_min": 165.0, "v_min": 55.0}
FRUIT_DEPTH_MM = 200.0        # a fruit belongs to the clump if its depth is within this of the leaves'
MIN_BOT_MM = 60.0             # the leaves start above the carpet (a potted tree: ~240 mm; the carpet / a rock: 0-40)
MIN_TOP_MM = 150.0            # a tree, not a mossy rock: the leaves reach this far above the carpet
MIN_TALL_MM = 90.0
W_MM = (80.0, 700.0)
MIN_FRUIT_MM = 12.0          # 2026-11-15: the M1 tree's oranges are ~15-20 mm (measured at full res); 25 rejected the real tree
FRUIT_MIN_FILL = 0.30         # 2026-11-15: blob area / its box. A round orange is ~0.78; one HALF behind a leaf read 0.39 and the
                              # old 0.45 dropped the REAL M1 fruit (tree rejected). Wood grain / leaf tips stay < ~0.2.
MIN_FRUIT_FRAC = 0.01         # fruit pixels / leaf pixels (the real tree at 1.6 m: see __main__)


def fruit_mask(bgr):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    h = hsv[..., 0].astype(np.int16)
    return (h >= FRUIT["h_lo"]) & (h <= FRUIT["h_hi"]) & (hsv[..., 1] >= FRUIT["s_min"]) & (hsv[..., 2] >= FRUIT["v_min"])


def find(bgr, depth_mm, K, mount, step=2):
    """-> (best tree or None, every green clump with its verdict). Same 3-D frame as maple_detect (b = deg LEFT).
    The fruit must sit INSIDE the clump's own leaves (dilated mask), at the leaves' depth (+-FRUIT_DEPTH_MM), in
    compact blobs - wood grain on stairs behind a tree is diffuse and at another depth (2026-11-15 first try)."""
    cs = md.clumps(bgr, depth_mm, K, mount, GREEN, step)
    b = bgr[::step, ::step]
    d = depth_mm[::step, ::step].astype(np.float32)
    green, _, _ = md.red_mask(b, GREEN)
    fm = fruit_mask(b).astype(np.uint8)
    # compact fruit blobs only (an orange is a round blob; wood grain / leaf tips are thin and scattered)
    nf, lf, sf, _ = cv2.connectedComponentsWithStats(fm, 8)
    keep = np.zeros(nf, bool)
    for i in range(1, nf):
        a_ = sf[i, cv2.CC_STAT_AREA]
        if a_ >= 4 and a_ / float(max(1, sf[i, cv2.CC_STAT_WIDTH] * sf[i, cv2.CC_STAT_HEIGHT])) >= FRUIT_MIN_FILL:
            keep[i] = True
    fruit_ok = keep[lf]
    best = None
    for c in cs:
        x, y, w, h = [v // step for v in c["box"]]
        sub_g = green[y:y + h, x:x + w] & (d[y:y + h, x:x + w] > 0)
        dd = d[y:y + h, x:x + w]
        if sub_g.sum() < 10:
            c["fruit_px"], c["fruit_frac"] = 0, 0.0
        else:
            leaf_d = float(np.median(dd[sub_g]))
            near_leaf = cv2.dilate(sub_g.astype(np.uint8), np.ones((7, 7), np.uint8)).astype(bool)
            # a fruit = a compact orange blob at the leaves' depth that TOUCHES the leaves. Keep the WHOLE blob, not just
            # its rim: at close docking range a big orange's centre is > 7 px from any leaf, so the old pixel-wise
            # `& near_leaf` ate the fruit's middle and left a fragmented ring (2026-11-27: a clear ~20 mm fruit read 10 mm,
            # the tree was rejected and M1 never centred). Now a blob counts whole if any of it overlaps the leaves.
            cand = fruit_ok[y:y + h, x:x + w] & (dd > 0) & (np.abs(dd - leaf_d) <= FRUIT_DEPTH_MM)
            nb, lb, sb, _ = cv2.connectedComponentsWithStats(cand.astype(np.uint8), 8)
            fr = np.zeros_like(cand)
            big = 0.0
            for i in range(1, nb):
                blob = lb == i
                if not (blob & near_leaf).any():       # the fruit must sit among the leaves, not float elsewhere
                    continue
                fr |= blob
                area_full = int(sb[i, cv2.CC_STAT_AREA]) * step * step
                dz = float(np.median(dd[blob]))
                big = max(big, math.sqrt(4.0 * area_full / math.pi) * dz / float(K[0]))
            c["fruit_px"] = int(fr.sum()) * step * step
            c["fruit_frac"] = round(c["fruit_px"] / max(1.0, c["px"]), 4)
            c["fruit_mm"] = round(big)
        why = []
        if c["bot"] < MIN_BOT_MM:
            why.append("starts at the carpet (bottom %d mm) - carpet / a rock" % c["bot"])
        if c["top"] < MIN_TOP_MM:
            why.append("low (top %d mm)" % c["top"])
        if c["tall"] < MIN_TALL_MM and not c["edge"]:
            why.append("only %d mm tall" % c["tall"])
        if not W_MM[0] <= c["w"] <= W_MM[1] and not (c["edge"] and c["w"] > W_MM[0]):
            why.append("width %d mm" % c["w"])
        if c.get("fruit_mm", 0) < MIN_FRUIT_MM:
            why.append("no orange fruit in its leaves (biggest orange blob %d mm)" % c.get("fruit_mm", 0))
        if c["flat"] > md.DEFAULT_SHAPE["flat_max"]:
            why.append("a flat sheet")
        c.setdefault("fruit_mm", 0)
        c["tree"], c["why"] = (not why), ("; ".join(why) or "green leaves + orange fruit + tree shape")
        if c["tree"] and (best is None or c["px"] > best["px"]):
            best = c
    return best, cs


if __name__ == "__main__":
    import json, sys, warnings
    z = np.load(sys.argv[1])
    bgr = z["color"] if str(z["color_encoding"]) != "rgb8" else cv2.cvtColor(z["color"], cv2.COLOR_RGB2BGR)
    D = z["depth"].astype(np.float32)
    D[D == 0] = np.nan
    warnings.filterwarnings("ignore")
    dm = np.nan_to_num(np.nanmedian(D, 0) if D.ndim == 3 else D, nan=0).astype(np.uint16)
    best, cs = find(bgr, dm, z["color_K"], json.load(open(sys.argv[2])))
    for c in cs:
        print("%-5s b %+6.1f r %5d | w %4d tall %4d (%3d-%3d up) thick %4d flat %.2f px %6d fruit %5d px, biggest %3d mm%s | %s"
              % ("TREE" if c["tree"] else "  no", c["b"], c["r"], c["w"], c["tall"], c["bot"], c["top"], c["thick"],
                 c["flat"], c["px"], c["fruit_px"], c["fruit_mm"], " EDGE" if c["edge"] else "", c["why"]))
    print("BEST:", None if best is None else {k: best[k] for k in ("b", "r", "w", "tall", "box", "fruit_px")})
    if len(sys.argv) > 3:
        out = bgr.copy()
        for c in cs:
            x, y, w, h = c["box"]
            cv2.rectangle(out, (x, y), (x + w, y + h), (0, 0, 255) if c["tree"] else (200, 200, 200), 2)
            cv2.putText(out, "TREE" if c["tree"] else "no", (x, max(12, y - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255) if c["tree"] else (200, 200, 200), 1)
        cv2.imwrite(sys.argv[3], out)
