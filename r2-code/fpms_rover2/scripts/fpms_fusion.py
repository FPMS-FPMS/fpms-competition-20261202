#!/usr/bin/env python3
"""LiDAR + camera fusion: REAL detections of the arena objects. 2026-10-01.

The stock YOLOv8 (COCO-80) does not know the arena: the cardboard box comes
out as "refrigerator / cell phone / tv" at < 0.20, the fern plants barely as
"potted plant" when whole in frame. The LiDAR, on the other hand, sees every
one of them to a few mm, and the arena map says WHICH one each is. So:

  1. cluster the scan inside the camera's field of view;
  2. put each cluster on the arena map with the dashboard pose
     (/fpms/pose/status) and name it: M1 / M2 by their fixed zones, anything
     else inside the arena = the obstacle box; room furniture is ignored;
  3. project it into the 640x480 picture with the measured camera model;
  4. confirm with YOLO where YOLO can (a "potted plant"/"vase" box over a
     plant = camera-confirmed); keep YOLO "person" (a real hazard); DROP
     YOLO's guesses below 0.45 that match nothing (the junk).

Publishes /fpms/camera/fused (std_msgs/String JSON) at ~4 Hz. Read-only: no
motion, no services touched. The LiDAR owner (fpms-rover-agent) is not
involved - this subscribes to /scan_lidar like everything else.

CAMERA MODEL, measured 2026-10-01 from the box (LiDAR -5.5 deg / 547 mm ->
image x 321, 198 px wide, real width 245 mm) and M1 (+28.5 deg -> image left
edge): the camera axis points 5.5 deg RIGHT of the LiDAR zero, focal ~452 px
(~70 deg HFOV), lens ~300 mm above the floor, horizon row ~106.
"""
import json, math, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

W, H = 640, 480
F_PX = 452.0              # focal length, px (~70 deg HFOV)
CAM_YAW_DEG = -5.5        # camera axis, in LiDAR bearings (+ = left)
CY = 106.0                # horizon row
CAM_H_MM = 300.0          # lens above the floor
HALF_FOV = math.degrees(math.atan((W / 2) / F_PX)) + 3.0

M1 = (432.0, 1815.0)   # 2026-11-20 20:4x frame, measured
M2 = (911.0, 1292.0)   # 2026-11-20 20:42 frame
BOWL = (330.0, 157.5)     # approximate - the LiDAR cannot see it
ZONE_R = 260.0
ARENA = (-40.0, -40.0, 1040.0, 1240.0)
OBJ = {   # name: (kind, height mm, min drawn width mm)
    "M1 plant":     ("plant",    450.0, 200.0),
    "M2 plant":     ("plant",    450.0, 200.0),
    "obstacle box": ("obstacle", 400.0, 245.0),
    "water bowl":   ("water",     70.0, 190.0),
}
YOLO_KEEP = {"person"}
YOLO_PLANT = {"potted plant", "vase"}
YOLO_JUNK_BELOW = 0.45
CAM_MATCH_DEG = 6.0      # camera vs LiDAR bearing of the same plant (booth 2026-11-20: M2 -0.4/+1.0, M1 15.8/19.0)


def project(bearing_deg, range_mm, width_mm, height_mm):
    """LiDAR bearing/range -> [x1, y1, x2, y2] in the 640x480 frame."""
    a = math.radians(bearing_deg - CAM_YAW_DEG)
    if abs(a) > math.radians(80) or range_mm < 100:
        return None
    z = range_mm * math.cos(a)                 # depth along the camera axis
    xc = W / 2 - F_PX * math.tan(a)
    half = F_PX * (width_mm / 2) / z
    ybot = CY + F_PX * CAM_H_MM / z
    ytop = CY - F_PX * (height_mm - CAM_H_MM) / z
    x1, x2 = xc - half, xc + half
    if x2 < 0 or x1 > W:
        return None
    return [int(max(0, x1)), int(max(0, ytop)), int(min(W - 1, x2)), int(min(H - 1, ybot))]


def iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0])); iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / u if u > 0 else 0.0


def overlap_x(a, b):
    """Fraction of a's width shared with b (plants: leaves vs pot boxes differ)."""
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0]))
    return ix / max(1, a[2] - a[0])


class Fusion(Node):
    def __init__(self):
        super().__init__("fpms_fusion")
        self.scan = None; self.pose = None; self.yolo = []; self.yolo_t = 0.0
        self.create_subscription(LaserScan, "/scan_lidar", self._scan, qos_profile_sensor_data)
        self.create_subscription(String, "/fpms/pose/status", self._pose, 5)
        self.create_subscription(String, "/fpms/camera/detections", self._yolo, 5)
        self.pub = self.create_publisher(String, "/fpms/camera/fused", 5)
        self.create_timer(0.25, self._tick)

    def _scan(self, m): self.scan = m
    def _pose(self, m):
        try: self.pose = json.loads(m.data)
        except Exception: pass
    def _yolo(self, m):
        try:
            d = json.loads(m.data); self.yolo = d.get("detections") or []; self.yolo_t = time.time()
        except Exception: pass

    def clusters(self):
        s = self.scan
        if s is None: return []
        pts = []
        for i, r in enumerate(s.ranges):
            if not r or r < 0.15 or r >= min(s.range_max, 3.0): continue
            b = math.degrees(s.angle_min + i * s.angle_increment)
            b = (b + 180.0) % 360.0 - 180.0
            if abs(b - CAM_YAW_DEG) > HALF_FOV: continue
            pts.append((b, r * 1000.0))
        pts.sort()
        out, cur = [], []
        def xy(p): return (p[1] * math.cos(math.radians(p[0])), p[1] * math.sin(math.radians(p[0])))
        for p in pts:
            if cur:
                (x0, y0), (x1, y1) = xy(cur[-1]), xy(p)
                if math.hypot(x1 - x0, y1 - y0) > 80.0:
                    out.append(cur); cur = []
            cur.append(p)
        if cur: out.append(cur)
        res = []
        for c in out:
            if len(c) < 3: continue
            (xa, ya), (xb, yb) = xy(c[0]), xy(c[-1])
            res.append({"bearing": c[len(c) // 2][0], "range": min(p[1] for p in c),
                        "width": math.hypot(xb - xa, yb - ya), "n": len(c),
                        "b0": c[0][0], "b1": c[-1][0]})
        return res

    def _tick(self):
        objs = []
        p = self.pose
        have_pose = bool(p and "x_mm" in p)
        if have_pose:
            px, py, ph = p["x_mm"], p["y_mm"], p["h_deg"]
            named = {}
            for c in self.clusters():
                h = math.radians(ph + c["bearing"])
                ax, ay = px + c["range"] * math.cos(h), py + c["range"] * math.sin(h)
                if math.hypot(ax - M1[0], ay - M1[1]) < ZONE_R: name = "M1 plant"
                elif math.hypot(ax - M2[0], ay - M2[1]) < ZONE_R: name = "M2 plant"
                elif ARENA[0] <= ax <= ARENA[2] and ARENA[1] <= ay <= ARENA[3] and 40 <= c["width"] <= 400:
                    name = "obstacle box"
                else:
                    continue
                k = named.get(name)
                if k is None or c["n"] > k["n"]:
                    named[name] = dict(c, ax=ax, ay=ay)
            for name, c in named.items():
                kind, hmm, wmin = OBJ[name]
                box = project(c["bearing"], c["range"], max(c["width"], wmin), hmm)
                if box:
                    objs.append({"label": name, "kind": kind, "source": "lidar",
                                 "range_mm": round(c["range"]), "bearing_deg": round(c["bearing"], 1),
                                 "arena": [round(c["ax"]), round(c["ay"])], "box": box})
            # the bowl: from the map (the LiDAR cannot see something that low)
            dx, dy = BOWL[0] - px, BOWL[1] - py
            rb = math.hypot(dx, dy); bb = (math.degrees(math.atan2(dy, dx)) - ph + 180) % 360 - 180
            if abs(bb - CAM_YAW_DEG) < HALF_FOV and rb > 150:
                box = project(bb, rb, 190.0, 70.0)
                if box:
                    objs.append({"label": "water bowl", "kind": "water", "source": "map",
                                 "range_mm": round(rb), "bearing_deg": round(bb, 1), "box": box})
        # YOLO: confirm plants, keep people, drop the junk
        yolo = self.yolo if time.time() - self.yolo_t < 2.0 else []
        for d in yolo:
            lab = d.get("label") or ""; conf = float(d.get("conf") or 0); yb = d.get("box")
            cb = d.get("bearing_deg")
            if not yb and cb is not None:
                # 2026-11-20: /fpms/camera/detections now sends bearing_deg + width_frac, NO box - every
                # camera detection was skipped, so nothing was ever camera-confirmed. Rebuild a box from them.
                xc = W / 2 - F_PX * math.tan(math.radians(float(cb) - CAM_YAW_DEG))
                half = max(4.0, float(d.get("width_frac") or 0.05) * W / 2)
                yb = [int(max(0, xc - half)), 120, int(min(W - 1, xc + half)), 400]
            if not yb: continue
            kind = d.get("kind")
            if lab in YOLO_PLANT:
                if cb is not None:      # match plants by DIRECTION: camera bearing vs the LiDAR cluster's
                    hit = [o for o in objs if o["kind"] == "plant" and "bearing_deg" in o
                           and abs(o["bearing_deg"] - float(cb)) <= CAM_MATCH_DEG]
                    key = lambda o: -abs(o["bearing_deg"] - float(cb))
                else:
                    hit = [o for o in objs if o["kind"] == "plant" and overlap_x(o["box"], yb) > 0.3]
                    key = lambda o: overlap_x(o["box"], yb)
                if hit:
                    best = max(hit, key=key)
                    if best.get("source") != "lidar+camera" or conf > best.get("yolo", {}).get("conf", 0):
                        best["source"] = "lidar+camera"
                        best["yolo"] = {"label": lab, "conf": round(conf, 2)}
                        if cb is not None:
                            best["yolo"]["bearing_deg"] = round(float(cb), 1)
                    continue
            if kind == "person" or lab in YOLO_KEEP:
                if conf >= 0.30:
                    objs.append({"label": "person", "kind": "person", "source": "camera",
                                 "conf": round(conf, 2), "box": [int(v) for v in yb]})
                continue
            if conf >= YOLO_JUNK_BELOW:
                objs.append({"label": lab, "kind": "object", "source": "camera",
                             "conf": round(conf, 2), "box": [int(v) for v in yb]})
        msg = {"t": time.time(), "w": W, "h": H, "pose": have_pose, "objects": objs}
        self.pub.publish(String(data=json.dumps(msg)))


def main():
    rclpy.init(); n = Fusion()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        try:
            n.destroy_node(); rclpy.try_shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
