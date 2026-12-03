"""M1 aim from what the rover SEES at M1 (2026-11-15).

Operator, after M1 sprayed a bit left of the plant: "the rover was a BIT on the left side. Should've
used the camera." The live pose put M1 at -0.7 deg, but the pose itself was off. The YOLO detector
cannot name this plant (it said toothbrush, sports ball), so this module looks for it two other ways:

  LiDAR  - a cluster of returns near where M1 should be (bearing and range from the coordinates).
           The old M1 pot was BELOW the scan plane (2026-10-26), so this may find nothing; then it is skipped.
  CAMERA - a TALL green column in the upper half of the picture. The carpet is green too but grey-green
           (saturation ~35, measured) and is ignored; moss balls are saturated green (74-91) but small (~30 px
           tall). At ~400 mm the plant fills a big part of the upper half, so a column counts only if at least
           CAM_MIN_FRAC of its upper-half pixels are saturated green. (The 2026-10-01 "horizon row 106" no
           longer holds: the far carpet now reaches row ~35 - the camera points down.)

decide(): the LiDAR aims; the camera is logged only (15:56: its 'plant' was the moss balls).
Neither may pull the aim further than MAX_SHIFT_DEG from the coordinate bearing.
Every frame looked at is saved under ~/m1_frames/ to tune this from real M1 pictures.
"""
import base64, json, math, os, time

# Camera model, measured 2026-10-01 (fpms_fusion.py): axis 5.5 deg RIGHT of LiDAR zero,
# focal ~452 px on 640x480, horizon row ~106.
W, H = 640, 480
F_PX = 452.0
CAM_YAW_DEG = -5.5
UPPER_ROWS = 240           # the upper half of the 480-row picture

LIDAR_WIN_DEG = 12.0        # a cluster this far from the coordinate bearing is not M1
LIDAR_NEAR_MM = 260.0       # the front of the plant is nearer than its centre: range window around the coordinate range
LIDAR_FAR_MM = 120.0
LIDAR_GAP_MM = 60.0
LIDAR_MIN_PTS = 3
CAM_WIN_DEG = 15.0
CAM_MIN_COLS = 20           # a green band narrower than this (px) is not the plant at ~400 mm
CAM_MIN_FRAC = 0.25         # ...and each counted column must be at least this green over the upper half
AGREE_DEG = 8.0
MAX_SHIFT_DEG = 15.0
FRAME_DIR = os.path.expanduser("~/m1_frames")


def lidar_pick(points, exp_b, exp_r):
    """points: [(bearing deg, range mm)] in scan order. The cluster nearest exp_b inside the window
    -> (bearing, range, n) or None."""
    cl, cur = [], []
    for p in points:
        if cur:
            a = cur[-1]
            xa, ya = a[1] * math.cos(math.radians(a[0])), a[1] * math.sin(math.radians(a[0]))
            xb, yb = p[1] * math.cos(math.radians(p[0])), p[1] * math.sin(math.radians(p[0]))
            if math.hypot(xa - xb, ya - yb) >= LIDAR_GAP_MM:
                cl.append(cur); cur = []
        cur.append(p)
    if cur:
        cl.append(cur)
    best = None
    for c in cl:
        if len(c) < LIDAR_MIN_PTS:
            continue
        b = (min(q[0] for q in c) + max(q[0] for q in c)) / 2.0      # the middle of its width
        r = min(q[1] for q in c)
        if abs(b - exp_b) > LIDAR_WIN_DEG or not (exp_r - LIDAR_NEAR_MM <= r <= exp_r + LIDAR_FAR_MM):
            continue
        if best is None or abs(b - exp_b) < abs(best[0] - exp_b):
            best = (b, r, len(c))
    return best


def scan_points(scan):
    out = []
    for i, r in enumerate(scan.ranges):
        if r and 0.17 < r < 3.0:
            out.append((math.degrees(scan.angle_min + i * scan.angle_increment), r * 1000.0))
    return out


def col_to_bearing(col):
    return CAM_YAW_DEG - math.degrees(math.atan((col - W / 2.0) / F_PX))


def bearing_to_col(b):
    return W / 2.0 + F_PX * math.tan(math.radians(CAM_YAW_DEG - b))


def camera_green(img_bgr, exp_b):
    """A tall green column near exp_b -> (bearing, width px) or None. img_bgr: an OpenCV image."""
    import cv2
    import numpy as np
    top = img_bgr[:UPPER_ROWS, :, :]
    hsv = cv2.cvtColor(top, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (32, 60, 35), (90, 255, 255))
    frac = mask.mean(axis=0) / 255.0                       # per column
    lo = int(max(0, bearing_to_col(exp_b + CAM_WIN_DEG)))
    hi = int(min(W - 1, bearing_to_col(exp_b - CAM_WIN_DEG)))
    if hi - lo < CAM_MIN_COLS:
        return None
    on = frac[lo:hi + 1] >= CAM_MIN_FRAC
    runs, s = [], None
    for i, v in enumerate(list(on) + [False]):
        if v and s is None:
            s = i
        elif not v and s is not None:
            runs.append((s + lo, i - 1 + lo)); s = None
    runs = [r for r in runs if r[1] - r[0] + 1 >= CAM_MIN_COLS]
    if not runs:
        return None
    a, b = max(runs, key=lambda r: float(frac[r[0]:r[1] + 1].sum()))
    w = frac[a:b + 1]
    col = float((np.arange(a, b + 1) * w).sum() / w.sum())
    return col_to_bearing(col), b - a + 1


def grab_frame(timeout_s=3.0):
    """One JPEG from the camera agent's MQTT feed -> (bgr image, raw jpeg bytes) or (None, why)."""
    try:
        import cv2
        import numpy as np
        import paho.mqtt.client as mqtt
    except Exception as e:                                  # noqa: BLE001
        return None, "no cv2/paho: %s" % e
    cfg = {}
    try:
        for l in open("/etc/fpms/config.env"):
            if "=" in l and not l.lstrip().startswith("#"):
                k, v = l.strip().split("=", 1); cfg[k] = v
    except OSError:
        pass
    got = {}

    def on_msg(c, u, m):
        try:
            d = json.loads(m.payload)
            if isinstance(d.get("frame"), str) and "jpg" not in got:
                got["jpg"] = base64.b64decode(d["frame"])
        except Exception:                                   # noqa: BLE001
            pass
    try:
        c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
        if cfg.get("FPMS_MQTT_USER"):
            c.username_pw_set(cfg["FPMS_MQTT_USER"], cfg.get("FPMS_MQTT_PASS"))
        c.on_message = on_msg
        c.connect(cfg.get("FPMS_MQTT_HOST", "127.0.0.1"), int(cfg.get("FPMS_MQTT_PORT", "1883")), 5)
        c.subscribe("fpms/%s/telemetry/camera" % cfg.get("FPMS_THING_NAME", "rover2"))
        c.loop_start()
        t0 = time.time()
        while "jpg" not in got and time.time() - t0 < timeout_s:
            time.sleep(0.05)
        c.loop_stop(); c.disconnect()
    except Exception as e:                                  # noqa: BLE001
        return None, "camera feed: %s" % e
    if "jpg" not in got:
        return None, "no camera frame in %.0f s" % timeout_s
    img = cv2.imdecode(np.frombuffer(got["jpg"], np.uint8), cv2.IMREAD_COLOR)
    if img is None or img.shape[1] != W:
        return None, "frame did not decode as %dx%d" % (W, H)
    return (img, got["jpg"]), None


def decide(coord_b, lidar, cam):
    """(bearing, source text). coord_b may be None (no live pose): then 0 = straight ahead."""
    base = coord_b if coord_b is not None else 0.0
    L = lidar[0] if lidar is not None and abs(lidar[0] - base) <= MAX_SHIFT_DEG else None
    C = cam[0] if cam is not None and abs(cam[0] - base) <= MAX_SHIFT_DEG else None
    if L is not None and C is not None:
        if abs(L - C) <= AGREE_DEG:
            return L, "the plant the LiDAR sees, the camera agrees (camera %+.1f)" % C
        return L, "the plant the LiDAR sees (the camera's green is at %+.1f - LiDAR decides)" % C
    if L is not None:
        return L, "the plant the LiDAR sees (camera: no tall green column)"
    # 2026-11-15 15:56 first real M1 frame: the "tall green column" was the MOSS BALLS at +12.8 deg (big this
    # close), the plant pot is white with dark leaves. The camera never aims on its own - log only.
    return coord_b, None


def sense(scan, coord_b, coord_r, log=print, save=True):
    """At M1: (bearing to turn to, source) or (None, None) = keep the coordinate fallback."""
    if coord_b is None:
        return None, None
    lid = None
    if scan is not None:
        lid = lidar_pick(scan_points(scan), coord_b, coord_r if coord_r else 400.0)
    log("   M1 by LiDAR: %s" % ("cluster at %+.1f deg, %.0f mm (%d pts)" % lid if lid else
                                "nothing near %+.1f deg / %.0f mm" % (coord_b, coord_r or 400.0)))
    cam = None
    fr, why = grab_frame()
    if fr is None:
        log("   M1 by camera: %s" % why)
    else:
        img, raw = fr
        cam = camera_green(img, coord_b)
        log("   M1 by camera: %s" % ("tall green column at %+.1f deg, %d px wide" % cam if cam else
                                     "no tall green column near %+.1f deg" % coord_b))
        if save:
            try:
                os.makedirs(FRAME_DIR, exist_ok=True)
                fn = os.path.join(FRAME_DIR, time.strftime("%Y%m%d-%H%M%S") + "-m1.jpg")
                open(fn, "wb").write(raw)
                log("   (frame saved: %s)" % fn)
            except OSError:
                pass
    b, src = decide(coord_b, lid, cam)
    return (b, src) if src else (None, None)
