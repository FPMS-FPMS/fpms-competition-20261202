#!/usr/bin/env python3
"""set_look ZONE - teach Rover 1 what a marker LOOKS LIKE (operator 2026-11-04).

The operator CARRIES the rover by hand to the spot it should stop at for M1 or M3, nose to the
marker, and presses SET M1 LOOK / SET M3 LOOK in Cortex. This captures the Orbbec view from there
and saves it as that zone's LOOK. NOTHING MOVES.

    python3 set_look.py M1|M3 [--dry]        --dry: analyse and report, save to /tmp only

Saved in ~/.fpms_looks/<ZONE>/ (the previous look is kept as ~/.fpms_looks/<ZONE>.prev-<stamp>/):
    look.json      what was found + camera mount + quality + capture pose (NOT trusted: carried by hand)
    color.png      the colour view (BGR)            depth_mm.png  median of 10 depth frames, uint16 mm, 0 = none
    template.png   colour crop of the marker        orb.npz       ORB keypoints + descriptors of the view
    scan.npy       20 LiDAR scans from the spot (/scan_fixed) - the docked spot's arena pose, offline

The marker = the largest solid thing standing above the carpet near the middle of the depth view,
150-1500 mm away. Above the carpet uses the camera mount (~/.fpms_camera_mount.json, measured
2026-11-04: 241 mm up, 2.9 deg down) or this capture's own carpet fit when enough carpet is in view.
Close up the M1 cup can be BELOW the view (the camera sees the carpet only from ~330 mm ahead of the
lens) - then the look is what IS in view there, and the report says so.

USE: DOCKING ONLY (operator: the M3 box looks like the obstacle box - never search for it on the route).
Light on purpose (never compute on the board): one capture, one median, one ORB pass, ~1 s.
The last line printed is JSON for Cortex: ok, final, warn, thumb (data:image/jpeg;base64).
"""
import base64
import json
import math
import os
import shutil
import subprocess
import sys
import time

import cv2
import numpy as np

LOOKS_DIR = os.path.expanduser("~/.fpms_looks")
MOUNT_F = os.path.expanduser("~/.fpms_camera_mount.json")
MOUNT_DEFAULT = {"height_mm": 241.0, "pitch_down_deg": 2.9, "roll_deg": 0.1}
RANGE_MM = (150.0, 1500.0)       # Gemini 2 minimum ~150 mm; further than 1.5 m is not "the marker in front"
ABOVE_MM = 25.0                  # higher than this above the carpet = standing on it
MIN_BLOB_PX = 400
DEPTH_BAND_MM = 250.0         # the marker = its nearest face + this; drops what stands BEHIND it (M3's pillar, 2026-11-04)
SCANS_N = 20
CAMERA_RESTART_WAIT_S = 25.0


def out(d):
    print(json.dumps(d), flush=True)


def fail(why):
    out({"ok": False, "why": why})
    sys.exit(1)


# ---------------------------------------------------------------- capture (ROS)
def capture(path):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Float32, String

    rclpy.init()
    n = Node("fpms_set_look")
    st, cs, done, scans, volt = [], [], [], [], []
    n.create_subscription(String, "/fpms/pose_r1/status", lambda m: st.append(json.loads(m.data)), 10)
    n.create_subscription(String, "/camera/preview/stats", lambda m: cs.append(json.loads(m.data)), 10)
    n.create_subscription(String, "/camera/preview/capture_done", lambda m: done.append(m.data), 2)
    n.create_subscription(LaserScan, "/scan_fixed",
                          lambda m: scans.append(np.asarray(m.ranges, np.float32)[:505]), qos_profile_sensor_data)
    n.create_subscription(Float32, "/voltage", lambda m: volt.append(m.data), qos_profile_sensor_data)
    pub = n.create_publisher(String, "/camera/preview/capture", 2)

    def spin(s, until=None):
        t = time.time()
        while time.time() - t < s:
            rclpy.spin_once(n, timeout_sec=0.05)
            if until is not None and until():
                return True
        return False

    def depth_hz():
        return (cs[-1].get("depth_hz") or 0.0) if cs else 0.0

    spin(3.0, lambda: len(cs) >= 2 and pub.get_subscription_count() > 0)
    restarted = False
    if depth_hz() < 1.0:
        # (was: restart fpms-camera-rover1 - "the Gemini 2 stops streaming every ~10 min; a clean restart fixes it".
        # 2026-11-16 19:43 stopping the Orbbec driver CRASHED THE KERNEL - never restart it from code; wait, then fail
        # and say: reboot Rover 1 with the power switch.)
        spin(8.0, lambda: depth_hz() >= 1.0 and pub.get_subscription_count() > 0)
    if depth_hz() < 1.0:
        n.destroy_node(); rclpy.shutdown()
        fail("the depth camera is not streaming (depth %.1f Hz%s) - check the camera cable"
             % (depth_hz(), " - reboot Rover 1 with the power switch (never restart the camera service: it crashed the kernel)"))
    if pub.get_subscription_count() == 0:
        n.destroy_node(); rclpy.shutdown()
        fail("the camera preview node is not running (nothing listens on /camera/preview/capture)")
    try:
        os.remove(path)
    except OSError:
        pass
    scans.clear()
    pub.publish(String(data=path))
    spin(12.0, lambda: bool(done) and len(scans) >= SCANS_N)
    pose = dict(st[-1]) if st else {}
    v = float(np.median(volt)) if volt else None
    S = np.array([np.pad(s, (0, 505 - len(s)), constant_values=np.inf) for s in scans], np.float32) \
        if scans else np.zeros((0, 505), np.float32)
    stats = dict(cs[-1]) if cs else {}
    n.destroy_node()
    rclpy.shutdown()
    if not done or done[-1].startswith("ERROR"):
        fail("the camera capture did not come back (%s)" % (done[-1] if done else "no reply in 12 s"))
    return pose, S, v, stats, restarted


# ---------------------------------------------------------------- analysis
def load_mount():
    try:
        m = json.load(open(MOUNT_F))
        return {k: float(m[k]) for k in MOUNT_DEFAULT}, "stored mount (%s)" % m.get("measured", "?")
    except Exception:
        return dict(MOUNT_DEFAULT), "built-in mount (2026-11-04)"


def up_vector(pitch_down_deg, roll_deg=0.0):
    """World UP in the camera frame (X right, Y down, Z forward), optical axis tilted DOWN by pitch."""
    p, r = math.radians(pitch_down_deg), math.radians(roll_deg)
    u = np.array([math.sin(r) * math.cos(p), -math.cos(r) * math.cos(p), -math.sin(p)])
    return u / np.linalg.norm(u)


def carpet_fit(P, rows, H):
    """This capture's own carpet plane, when enough carpet is in view: (height_mm, up) or None."""
    cand = P[rows > H * 0.55]
    if len(cand) < 1500:
        return None
    rng = np.random.default_rng(0)
    if len(cand) > 6000:
        cand = cand[rng.choice(len(cand), 6000, replace=False)]
    best_n, best = 0, None
    for _ in range(200):
        s = cand[rng.choice(len(cand), 3, replace=False)]
        nrm = np.cross(s[1] - s[0], s[2] - s[0])
        L = np.linalg.norm(nrm)
        if L < 1e-6:
            continue
        nrm = nrm / L
        inl = np.abs(cand @ nrm - nrm @ s[0]) < 12.0
        if inl.sum() > best_n:
            best_n, best = int(inl.sum()), inl
    if best is None or best_n < 0.5 * len(cand):
        return None
    pts = cand[best]
    c = pts.mean(0)
    nrm = np.linalg.svd(pts - c)[2][2]
    if nrm[1] > 0:
        nrm = -nrm
    h = float(-(nrm @ c))
    if h < 100 or h > 600 or nrm[1] > -0.8:        # not a floor under a ~240 mm camera
        return None
    return h, nrm, best_n / len(cand)


def analyse(z):
    D = z["depth"].astype(np.float32)
    D[D == 0] = np.nan
    import warnings
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        d = np.nanmedian(D, 0)
    return analyse_depth(d, z["depth_K"], z["color_K"])


def analyse_depth(d, Kd, Kc):
    fx, cx, fy, cy = Kd[0], Kd[2], Kd[4], Kd[5]
    H, W = d.shape
    v, u = np.mgrid[0:H, 0:W]
    valid = np.isfinite(d) & (d >= RANGE_MM[0]) & (d <= RANGE_MM[1])
    dz = np.where(valid, d, 0.0)
    X, Y = (u - cx) * dz / fx, (v - cy) * dz / fy
    mount, mount_src = load_mount()
    h, up = mount["height_mm"], up_vector(mount["pitch_down_deg"], mount["roll_deg"])
    P = np.c_[X[valid], Y[valid], dz[valid]]
    fit = carpet_fit(P, v[valid], H) if len(P) else None
    floor_src = mount_src
    if fit is not None:
        fh, fn, frac = fit
        tilt = math.degrees(math.asin(max(-1.0, min(1.0, -fn[2]))))
        if abs(fh - h) < 40 and abs(tilt - mount["pitch_down_deg"]) < 4:
            h, up = fh, fn
            floor_src = "this capture's carpet (%.0f%% fit, %.0f mm up, %.1f deg down)" % (100 * frac, fh, tilt)
        else:
            floor_src += "; carpet fit DISAGREED (%.0f mm up, %.1f deg down) - not used" % (fh, tilt)
    height = h + X * up[0] + Y * up[1] + dz * up[2]
    obj = (valid & (height > ABOVE_MM)).astype(np.uint8)
    obj = cv2.morphologyEx(obj, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    n, lab, stt, cen = cv2.connectedComponentsWithStats(obj, 8)
    best, best_s = None, 0.0
    for i in range(1, n):
        area = stt[i, cv2.CC_STAT_AREA]
        if area < MIN_BLOB_PX:
            continue
        m = lab == i
        rng_mm = float(np.median(dz[m]))
        s = area * math.exp(-((cen[i][0] - cx) / (0.3 * W)) ** 2) * (1000.0 / max(rng_mm, 150.0))
        if s > best_s:
            best, best_s = i, s
    marker = None
    if best is not None:
        m = lab == best
        # only its nearest face + DEPTH_BAND_MM: a pillar standing behind the M3 box touched it in the image
        # and the blob ran up to 771 mm (2026-11-04); the largest connected part of what is left is the marker
        near = float(np.percentile(dz[m], 5))
        keep = (m & (dz <= near + DEPTH_BAND_MM)).astype(np.uint8)
        n2, lab2, st2, _ = cv2.connectedComponentsWithStats(keep, 8)
        if n2 > 1:
            m = lab2 == 1 + int(np.argmax(st2[1:, cv2.CC_STAT_AREA]))
        xs, zs, hs = X[m], dz[m], height[m]
        bearing = math.degrees(math.atan2(float(np.median(xs)), float(np.median(zs))))
        rng_mm = float(np.hypot(np.median(xs), np.median(zs)))
        rows, cols = np.nonzero(m)
        x0, y0 = int(cols.min()), int(rows.min())
        bw, bh = int(cols.max() - x0 + 1), int(rows.max() - y0 + 1)
        # depth bbox -> colour pixels by angle (depth and colour lenses ~cm apart: fine past ~300 mm)
        zc = float(np.median(zs))
        corners = []
        for uu, vv in ((x0, y0), (x0 + bw, y0 + bh)):
            Xc, Yc = (uu - cx) * zc / fx, (vv - cy) * zc / fy
            corners.append((Kc[2] + Kc[0] * Xc / zc, Kc[5] + Kc[4] * Yc / zc))
        marker = {
            "bearing_deg": round(bearing, 2),            # + = right of the depth camera's axis
            "range_mm": round(rng_mm),
            "nearest_mm": round(float(np.percentile(np.hypot(xs, zs), 5))),
            "width_mm": round(float(np.percentile(xs, 95) - np.percentile(xs, 5))),
            "top_mm": round(float(np.percentile(hs, 95))),
            "bottom_mm": round(float(np.percentile(hs, 5))),
            "depth_px": int(m.sum()),
            "depth_bbox": [int(x0), int(y0), int(bw), int(bh)],
            "color_bbox": [int(corners[0][0]), int(corners[0][1]),
                           int(corners[1][0] - corners[0][0]), int(corners[1][1] - corners[0][1])],
            "touches_bottom": bool(y0 + bh >= H - 3),
        }
    return d, marker, {"height_mm": round(h), "up": [round(float(x), 4) for x in up], "source": floor_src}


def colour_bgr(z):
    c = z["color"]
    enc = str(z["color_encoding"]) if "color_encoding" in z else "rgb8"
    return cv2.cvtColor(c, cv2.COLOR_RGB2BGR) if enc == "rgb8" else c.copy()


def thumb(bgr, d, marker):
    a = bgr.copy()
    if marker:
        x, y, w, h = marker["color_bbox"]
        cv2.rectangle(a, (max(0, x), max(0, y)), (min(a.shape[1] - 1, x + w), min(a.shape[0] - 1, y + h)), (0, 255, 0), 3)
    a = cv2.resize(a, (320, 240))
    dd = np.nan_to_num(d, nan=0.0)
    vis = cv2.applyColorMap((255 - np.clip((dd - 150) / (4000 - 150), 0, 1) * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
    vis[dd == 0] = 0
    if marker:
        x, y, w, h = marker["depth_bbox"]
        cv2.rectangle(vis, (x, y), (x + w, y + h), (255, 255, 255), 2)
    vis = cv2.resize(vis, (320, 200))
    both = np.zeros((240, 640, 3), np.uint8)
    both[:, :320] = a
    both[20:220, 320:] = vis
    ok, jpg = cv2.imencode(".jpg", both, [cv2.IMWRITE_JPEG_QUALITY, 60])
    return "data:image/jpeg;base64," + base64.b64encode(jpg.tobytes()).decode() if ok else None


def template_of(bgr, marker):
    if marker:
        x, y, w, h = marker["color_bbox"]
        px, py = int(0.1 * w), int(0.1 * h)
        x0, y0 = max(0, x - px), max(0, y - py)
        x1, y1 = min(bgr.shape[1], x + w + px), min(bgr.shape[0], y + h + py)
        if (x1 - x0) > 8 and (y1 - y0) > 8:
            return bgr[y0:y1, x0:x1]
    H, W = bgr.shape[:2]
    return bgr[H // 4:3 * H // 4, W // 4:3 * W // 4]


def marker_warnings(marker):
    if marker is None:
        return ["no solid object 150-1500 mm ahead in depth - the marker is too close or below the view; "
                "the look is the middle of the colour view"]
    w = []
    if abs(marker["bearing_deg"]) > 20:
        w.append("the object found is %.0f deg %s of centre - is the rover facing the marker?"
                 % (abs(marker["bearing_deg"]), "right" if marker["bearing_deg"] > 0 else "left"))
    if marker["touches_bottom"]:
        w.append("it runs off the bottom of the view (part of it is below the camera)")
    return w


def describe(marker):
    if not marker:
        return "no object in depth range - colour view saved"
    return ("marker %.0f mm ahead, %.1f deg %s, %d mm wide, %d-%d mm above the carpet"
            % (marker["range_mm"], abs(marker["bearing_deg"]), "right" if marker["bearing_deg"] >= 0 else "left",
               marker["width_mm"], marker["bottom_mm"], marker["top_mm"]))


def reanalyse(zone):
    """Re-run the analysis on a SAVED look (its median depth + colour), no new capture. The capture stays;
    look.json and template.png are rewritten, the old look.json kept as look.json.before-reanalyse-<stamp>."""
    dest = os.path.join(LOOKS_DIR, zone)
    L = json.load(open(os.path.join(dest, "look.json")))
    d = cv2.imread(os.path.join(dest, "depth_mm.png"), cv2.IMREAD_UNCHANGED).astype(np.float32)
    d[d == 0] = np.nan
    d, marker, floor = analyse_depth(d, np.array(L["camera"]["depth_K"]), np.array(L["camera"]["color_K"]))
    bgr = cv2.imread(os.path.join(dest, "color.png"))
    o = np.load(os.path.join(dest, "orb.npz"))
    pts = o["pts"]
    if marker:
        x, y, w, h = marker["color_bbox"]
        L["quality"]["orb_marker"] = int(((pts[:, 0] >= x) & (pts[:, 0] <= x + w) & (pts[:, 1] >= y) & (pts[:, 1] <= y + h)).sum())
    q = L["quality"]
    warns = marker_warnings(marker) + [w for w in L.get("warnings", []) if w.startswith(("the view", "little"))]
    shutil.copy2(os.path.join(dest, "look.json"),
                 os.path.join(dest, "look.json.before-reanalyse-" + time.strftime("%Y%m%d-%H%M%S")))
    L.update({"marker": marker, "floor": floor, "warnings": warns, "reanalysed": time.strftime("%Y-%m-%d %H:%M:%S")})
    cv2.imwrite(os.path.join(dest, "template.png"), template_of(bgr, marker))
    json.dump(L, open(os.path.join(dest, "look.json"), "w"), indent=1)
    final = "%s LOOK RE-ANALYSED (same capture): %s | %d features on it%s" % (
        zone, describe(marker), q.get("orb_marker", 0), (" | WARNING: " + "; ".join(warns)) if warns else "")
    print("  " + final)
    out({"ok": True, "zone": zone, "final": final, "warn": bool(warns), "warnings": warns, "marker": marker,
         "path": dest, "thumb": thumb(bgr, d, marker)})


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    dry = "--dry" in sys.argv
    zone = (args[0] if args else "").upper()
    if zone not in ("M1", "M3"):
        fail("usage: set_look.py M1|M3 [--dry | --reanalyse]")
    if "--reanalyse" in sys.argv:
        return reanalyse(zone)
    cap = "/tmp/fpms_look_%s.npz" % zone
    pose, S, volt, stats, restarted = capture(cap)
    z = np.load(cap)
    d, marker, floor = analyse(z)
    bgr = colour_bgr(z)
    grey = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    orb = cv2.ORB_create(nfeatures=600)
    kps, desc = orb.detectAndCompute(grey, None)
    tpl = template_of(bgr, marker)
    in_tpl = sum(1 for k in (kps or []) if marker and
                 marker["color_bbox"][0] <= k.pt[0] <= marker["color_bbox"][0] + marker["color_bbox"][2] and
                 marker["color_bbox"][1] <= k.pt[1] <= marker["color_bbox"][1] + marker["color_bbox"][3])
    quality = {
        "brightness": round(float(grey.mean()), 1),
        "sharpness": round(float(cv2.Laplacian(grey, cv2.CV_64F).var()), 1),
        "orb_view": len(kps or []),
        "orb_marker": in_tpl,
        "depth_valid_pct": round(100.0 * float(np.isfinite(d).mean()), 1),
        "depth_hz": stats.get("depth_hz"),
        "camera_restarted": restarted,
    }
    warns = marker_warnings(marker)
    if quality["brightness"] < 40:
        warns.append("the view is dark")
    if quality["sharpness"] < 30:
        warns.append("the view is blurred - keep the rover still")
    if quality["orb_view"] < 80:
        warns.append("little texture in view (%d features)" % quality["orb_view"])
    maple_sig = None
    if zone == "M3":
        try:
            import maple_detect as _md
            dd = np.nan_to_num(d, nan=0.0).clip(0, 65535).astype(np.uint16)
            if dd.shape[:2] != bgr.shape[:2]:
                raise ValueError("depth %s not aligned to colour %s" % (dd.shape, bgr.shape))
            maple_sig, maple_why = _md.learn(bgr, dd, [float(x) for x in z["color_K"]],
                                             json.load(open(os.path.expanduser("~/.fpms_camera_mount.json"))))
        except Exception as e:                        # noqa: BLE001
            maple_why = "maple learn failed: %s" % e
        print("  MAPLE (colour + 3-D shape): " + maple_why)
        if maple_sig is None:
            warns.append("the RED MAPLE was not found in view - M3 keeps the default maple shape")
    look = {
        "zone": zone, "saved": time.strftime("%Y-%m-%d %H:%M:%S"), "use": "DOCKING ONLY",
        "placed": "carried by hand by the operator to where the rover should stop, nose to the marker",
        "marker": marker, "floor": floor, "quality": quality, "warnings": warns,
        "camera": {"depth_K": [float(x) for x in z["depth_K"]], "color_K": [float(x) for x in z["color_K"]],
                   "depth_wh": [int(x) for x in z["depth_wh"]], "color_wh": [int(x) for x in z["color_wh"]]},
        "pose_at_capture": {"x_mm": pose.get("x_mm"), "y_mm": pose.get("y_mm"), "h_deg": pose.get("h_deg"),
                            "score": pose.get("score"), "trusted": False,
                            "why": "carried by hand: odometry did not move, so this LiDAR pose is not where the "
                                   "rover stood - the docked spot's arena pose comes from scan.npy, offline"},
        "battery_v": round(volt, 2) if volt else None,
        "scans": int(len(S)),
    }
    dest = os.path.join("/tmp/fpms_look_dry", zone) if dry else os.path.join(LOOKS_DIR, zone)
    tmp = dest + ".writing"
    shutil.rmtree(tmp, ignore_errors=True)
    os.makedirs(tmp)
    cv2.imwrite(os.path.join(tmp, "color.png"), bgr)
    cv2.imwrite(os.path.join(tmp, "depth_mm.png"), np.nan_to_num(d, nan=0.0).clip(0, 65535).astype(np.uint16))
    cv2.imwrite(os.path.join(tmp, "template.png"), tpl)
    np.save(os.path.join(tmp, "scan.npy"), S)
    np.savez(os.path.join(tmp, "orb.npz"),
             pts=np.array([k.pt for k in (kps or [])], np.float32).reshape(-1, 2),
             size=np.array([k.size for k in (kps or [])], np.float32),
             angle=np.array([k.angle for k in (kps or [])], np.float32),
             desc=desc if desc is not None else np.zeros((0, 32), np.uint8))
    json.dump(look, open(os.path.join(tmp, "look.json"), "w"), indent=1)
    if maple_sig:
        json.dump(maple_sig, open(os.path.join(tmp, "maple.json"), "w"), indent=1)
    prev = None
    if os.path.isdir(dest):
        prev = dest + ".prev-" + time.strftime("%Y%m%d-%H%M%S")
        os.rename(dest, prev)
    os.rename(tmp, dest)
    what = describe(marker)
    final = "%s LOOK %s: %s | %d features, depth %.0f%% valid%s%s" % (
        zone, "TESTED (dry, /tmp)" if dry else "SAVED on the rover", what, quality["orb_view"],
        quality["depth_valid_pct"], " | camera restarted first" if restarted else "",
        (" | WARNING: " + "; ".join(warns)) if warns else "")
    print("  " + final)
    print("  files: %s%s" % (dest, (" (previous kept: %s)" % prev) if prev else ""))
    out({"ok": True, "zone": zone, "dry": dry, "final": final, "warn": bool(warns), "warnings": warns,
         "marker": marker, "quality": quality, "path": dest, "prev": prev, "thumb": thumb(bgr, d, marker)})


if __name__ == "__main__":
    main()
