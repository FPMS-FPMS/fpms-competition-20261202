"""look_dock - find a SAVED marker look in a live camera capture (operator 2026-11-04).

SET M1/M3 LOOK (set_look.py) saved what each marker looks like. During DOCKING ONLY - never on the route,
because the M3 box looks like the obstacle box - m3_pursuit stops ~1 s near the marker, captures, and asks
this module where the learned marker really is:

    look = load_look('M1')                          # None when there is no look for the zone
    r = recognise(look, bgr, depth_mm, depth_K, color_K)
    r['ok'] -> r['fwd_mm'], r['left_mm']            # the marker in the rover BODY frame (scanner origin)

Recognition = ORB features of the look's marker region matched into the live colour view (ratio test,
RANSAC similarity), the matched centre carried into the depth image by angle, and the nearest face of what
stands there (same rule as set_look: nearest + DEPTH_BAND_MM) gives range and bearing. Strict on purpose:
too few inliers, a scale that disagrees with the depth, or no depth where the match lands = NOT FOUND,
and the run then docks on the stored coordinate exactly as before.

Camera mount (~/.fpms_camera_mount.json): lens position and yaw vs the LiDAR body frame, MEASURED
2026-11-04 after the operator raised the camera - ICP of a camera height-slice onto the scan (3 slices:
9.5-9.9 deg LEFT, lens +2..+4 mm ahead, +20..+26 mm left, median miss 4.6-7.1 mm) and the box's bearing in
both sensors (9.3 deg LEFT). Light: one ORB pass + one match, ~0.2 s.
"""
import json
import math
import os

import cv2
import numpy as np

LOOKS_DIR = os.path.expanduser("~/.fpms_looks")
MOUNT_F = os.path.expanduser("~/.fpms_camera_mount.json")
MOUNT_DEFAULT = {"lens_fwd_mm": 3.0, "lens_left_mm": 24.0, "yaw_left_deg": 9.6}
RATIO = 0.8
RANSAC_PX = 8.0
MIN_INLIERS = 30               # 2026-11-04: 25 of 35 moved M1 238 mm and it rammed M1 - stricter
MIN_INLIER_FRAC = 0.40
SCALE_RANGE = (0.5, 2.2)
SCALE_DEPTH_TOL = 0.40           # look range / live range must agree with the image scale within this
RANGE_MM = (150.0, 1500.0)
DEPTH_BAND_MM = 250.0


def mount():
    m = dict(MOUNT_DEFAULT)
    try:
        f = json.load(open(MOUNT_F))
        for k in MOUNT_DEFAULT:
            if k in f:
                m[k] = float(f[k])
    except Exception:
        pass
    return m


def load_look(zone, root=LOOKS_DIR):
    d = os.path.join(root, zone)
    try:
        L = json.load(open(os.path.join(d, "look.json")))
        o = np.load(os.path.join(d, "orb.npz"))
    except Exception:
        return None
    m = L.get("marker")
    pts, desc = o["pts"], o["desc"]
    if m and len(pts):
        x, y, w, h = m["color_bbox"]
        px, py = 0.15 * w, 0.15 * h
        k = (pts[:, 0] >= x - px) & (pts[:, 0] <= x + w + px) & (pts[:, 1] >= y - py) & (pts[:, 1] <= y + h + py)
        pts, desc = pts[k], desc[k]
    if len(pts) < MIN_INLIERS:
        return None
    return {"zone": zone, "json": L, "marker": m, "pts": pts.astype(np.float32), "desc": desc}


def _face(dz, X, region):
    """Nearest face (+DEPTH_BAND_MM) of what stands in `region` of the depth image: (bearing_right, range, px)."""
    z = dz[region]
    ok = (z >= RANGE_MM[0]) & (z <= RANGE_MM[1])
    if ok.sum() < 150:
        return None
    zz, xx = z[ok], X[region][ok]
    near = float(np.percentile(zz, 5))
    k = zz <= near + DEPTH_BAND_MM
    if k.sum() < 150:
        return None
    mx, mz = float(np.median(xx[k])), float(np.median(zz[k]))
    return math.degrees(math.atan2(mx, mz)), math.hypot(mx, mz), int(k.sum())


def recognise(look, bgr, depth_mm, depth_K, color_K, mnt=None):
    """Where the look's marker is in this capture. dict(ok, why, ...); never raises on bad input."""
    try:
        mnt = mnt or mount()
        m = look["marker"]
        grey = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        orb = cv2.ORB_create(nfeatures=1500)
        kps, desc = orb.detectAndCompute(grey, None)
        if desc is None or len(kps) < MIN_INLIERS:
            return {"ok": False, "why": "too little texture in view (%d features)" % (len(kps or []))}
        bf = cv2.BFMatcher(cv2.NORM_HAMMING)
        good = []
        for pair in bf.knnMatch(look["desc"], desc, k=2):
            if len(pair) == 2 and pair[0].distance < RATIO * pair[1].distance:
                good.append(pair[0])
        if len(good) < MIN_INLIERS:
            return {"ok": False, "why": "only %d feature matches with the %s look" % (len(good), look["zone"]),
                    "matches": len(good)}
        src = np.float32([look["pts"][g.queryIdx] for g in good])
        dst = np.float32([kps[g.trainIdx].pt for g in good])
        A, inl = cv2.estimateAffinePartial2D(src, dst, method=cv2.RANSAC, ransacReprojThreshold=RANSAC_PX)
        n_in = int(inl.sum()) if inl is not None else 0
        if A is None or n_in < MIN_INLIERS or n_in < MIN_INLIER_FRAC * len(good):
            return {"ok": False, "why": "%d matches but only %d agree on one placement" % (len(good), n_in),
                    "matches": len(good), "inliers": n_in}
        s = math.hypot(A[0, 0], A[1, 0])
        if not (SCALE_RANGE[0] <= s <= SCALE_RANGE[1]):
            return {"ok": False, "why": "matched at an impossible size (x%.2f)" % s, "inliers": n_in}
        # the look's marker centre (its colour box) carried into this view
        if m:
            x, y, w, h = m["color_bbox"]
            cx_l, cy_l = x + w / 2.0, y + h / 2.0
        else:
            cx_l, cy_l = 320.0, 240.0
        u, v = (A @ np.array([cx_l, cy_l, 1.0])).tolist()
        # colour pixel -> depth pixel by angle (the two lenses are ~cm apart)
        fxd, cxd, fyd, cyd = depth_K[0], depth_K[2], depth_K[4], depth_K[5]
        ud = cxd + fxd * (u - color_K[2]) / color_K[0]
        vd = cyd + fyd * (v - color_K[5]) / color_K[4]
        H, W = depth_mm.shape
        if m:
            dw, dh = m["depth_bbox"][2] * s, m["depth_bbox"][3] * s
        else:
            dw, dh = 120.0, 120.0
        x0, x1 = int(max(0, ud - dw / 2)), int(min(W, ud + dw / 2))
        y0, y1 = int(max(0, vd - dh / 2)), int(min(H, vd + dh / 2))
        if x1 - x0 < 8 or y1 - y0 < 8:
            return {"ok": False, "why": "the match lands outside the depth view", "inliers": n_in}
        dz = np.nan_to_num(depth_mm.astype(np.float32), nan=0.0)
        vv, uu = np.mgrid[0:H, 0:W]
        X = (uu - cxd) * dz / fxd
        region = np.zeros((H, W), bool)
        region[y0:y1, x0:x1] = True
        f = _face(dz, X, region)
        if f is None:
            return {"ok": False, "why": "no depth where the look matched (too close, or a hole)", "inliers": n_in,
                    "scale": round(s, 3)}
        bearing, rng, npx = f
        # the image scale must agree with the depth: s ~ look range / live range
        if m and m.get("range_mm"):
            ratio = (m["range_mm"] / rng) / s
            if abs(ratio - 1.0) > SCALE_DEPTH_TOL:
                return {"ok": False, "why": "the match's size (x%.2f) disagrees with its depth (%.0f mm vs %.0f in the look)"
                        % (s, rng, m["range_mm"]), "inliers": n_in, "scale": round(s, 3), "range_mm": round(rng)}
        a = math.radians(mnt["yaw_left_deg"] - bearing)
        fwd = mnt["lens_fwd_mm"] + rng * math.cos(a)
        left = mnt["lens_left_mm"] + rng * math.sin(a)
        return {"ok": True, "why": "%d of %d matches agree, x%.2f, %.0f mm at %.1f deg %s of the camera"
                % (n_in, len(good), s, rng, abs(bearing), "right" if bearing >= 0 else "left"),
                "inliers": n_in, "matches": len(good), "scale": round(s, 3), "range_mm": round(rng),
                "bearing_deg": round(bearing, 2), "depth_px": npx, "fwd_mm": round(fwd, 1), "left_mm": round(left, 1),
                "color_uv": [round(u, 1), round(v, 1)]}
    except Exception as e:
        return {"ok": False, "why": "recognition failed: %s" % e}


def body_to_arena(pose, fwd, left):
    h = math.radians(pose[2])
    return (pose[0] + fwd * math.cos(h) - left * math.sin(h), pose[1] + fwd * math.sin(h) + left * math.cos(h))


def find_solid_near(depth_mm, depth_K, pose, expect_xy, radius_mm, mnt=None, min_px=800):
    """M3 BY DEPTH (operator 2026-11-04: "M3 SEVERELY UNDERCURVED, MISSED M3 - USE THE STEREO DEPTH CAMERA"; the ORB
    look matched M3 with only 8 features). The biggest solid thing standing on the carpet (40-450 mm tall) whose near
    face lies within radius_mm of expect_xy in the arena. The obstacle box is ~900 mm from M3, outside the radius.
    Returns dict(ok, why, fwd_mm, left_mm, arena) with the face centre in the rover body frame."""
    try:
        mnt = mnt or mount()
        try:
            mf = json.load(open(MOUNT_F))
            h0, pitch = float(mf.get("height_mm", 241.0)), math.radians(float(mf.get("pitch_down_deg", 2.9)))
        except Exception:
            h0, pitch = 241.0, math.radians(2.9)
        fx, cx, fy, cy = depth_K[0], depth_K[2], depth_K[4], depth_K[5]
        d = np.nan_to_num(depth_mm.astype(np.float32), nan=0.0)
        H, W = d.shape
        v, u = np.mgrid[0:H, 0:W]
        X, Y = (u - cx) * d / fx, (v - cy) * d / fy
        hgt = h0 - d * math.sin(pitch) - Y * math.cos(pitch)
        obj = ((d >= RANGE_MM[0]) & (d <= 2500) & (hgt > 40) & (hgt < 450)).astype(np.uint8)
        obj = cv2.morphologyEx(obj, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        n, lab, st, _ = cv2.connectedComponentsWithStats(obj, 8)
        fh, L, yw = d * math.cos(pitch) - Y * math.sin(pitch), -X, math.radians(mnt["yaw_left_deg"])
        bx = mnt["lens_fwd_mm"] + fh * math.cos(yw) - L * math.sin(yw)
        by = mnt["lens_left_mm"] + fh * math.sin(yw) + L * math.cos(yw)
        best, seen = None, []
        for i in range(1, n):
            if st[i, cv2.CC_STAT_AREA] < min_px:
                continue
            m = lab == i
            near = float(np.percentile(d[m], 5))
            k = m & (d <= near + DEPTH_BAND_MM)
            if k.sum() < min_px // 2:
                continue
            fwd, left = float(np.median(bx[k])), float(np.median(by[k]))
            ax, ay = body_to_arena(pose, fwd, left)
            dist = math.hypot(ax - expect_xy[0], ay - expect_xy[1])
            seen.append((int(k.sum()), int(ax), int(ay), int(dist)))
            if dist <= radius_mm and (best is None or k.sum() > best[0]):
                best = (int(k.sum()), fwd, left, ax, ay, dist)
        if best is None:
            return {"ok": False, "why": "no solid object within %.0f mm of the stored coordinate (blobs px/x/y/dist: %s)"
                    % (radius_mm, seen[:4])}
        npx, fwd, left, ax, ay, dist = best
        return {"ok": True, "why": "solid object (%d px) face at (%.0f, %.0f), %.0f mm from the stored coordinate"
                % (npx, ax, ay, dist), "fwd_mm": round(fwd, 1), "left_mm": round(left, 1), "arena": (ax, ay), "others": seen}
    except Exception as e:
        return {"ok": False, "why": "depth find failed: %s" % e}
