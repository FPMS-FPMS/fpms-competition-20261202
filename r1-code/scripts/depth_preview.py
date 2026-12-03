#!/usr/bin/env python3
"""depth_preview - what Rover 1's Orbbec Gemini 2 sees, as one small JPEG for Cortex.

The camera driver publishes raw 640x480 colour and 640x400 16-bit depth at 15 Hz:
~13 MB/s, far too much for the rover's Wi-Fi and for a browser to colourise. This
node keeps only the latest frame of each and, PREVIEW_HZ times a second, publishes:

  /camera/preview/compressed  sensor_msgs/CompressedImage  JPEG, colour | depth, 480x360 each
  /camera/preview/stats       std_msgs/String  JSON: valid %, top/bottom valid %, median,
                                               nearest, and the real colour/depth rates

Depth colouring is FIXED, not auto-ranged: RANGE_MIN_MM (red) .. RANGE_MAX_MM (blue),
so the same colour always means the same distance. Pixels with no depth (0) are BLACK -
never painted as "far" - because a hole in the depth must look like a hole.

Light on purpose (Rover 1's board must never carry heavy compute): the callbacks
only store a reference; the conversion runs 3 times a second on 640-pixel frames.
"""
import json
import math
import os
import time

import cv2
import sys as _sys
_sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
try:
    import maple_detect                       # 2026-11-12: the RED MAPLE (M3) by colour + 3-D shape
except Exception:                             # noqa: BLE001
    maple_detect = None
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import String

PREVIEW_HZ = 3.0
# LIVE OBJECTS (2026-11-04, operator: "camera should be active during the curve"): every tick the solid things standing on
# the carpet ahead, in the ROVER BODY frame (scanner origin, x forward, y left) - published in /camera/preview/stats as
# "obj": [{b: bearing_left_deg of the face MIDDLE, r: range_mm, w: width_mm, px, h: top_mm}] - m3_pursuit homes on them.
MOUNT_F = os.path.expanduser("~/.fpms_camera_mount.json")
OBJ_MIN_H, OBJ_MAX_H = 40.0, 450.0      # standing on the carpet
OBJ_MAX_RANGE = 2000.0
OBJ_MIN_PX = 1000                       # full-resolution pixels (the M3 box at docking range is ~20000)
PANE_W, PANE_H = 480, 360
RANGE_MIN_MM, RANGE_MAX_MM = 150, 4000      # Gemini 2 minimum range is ~0.15 m
JPEG_QUALITY = 70
CAPTURE_N = 10                               # depth frames saved per capture request


class DepthPreview(Node):
    def __init__(self):
        super().__init__("depth_preview")
        self.color = None
        self.depth = None
        self.n = {"color": 0, "depth": 0}
        self.t_rate = time.time()
        self.rate = {"color": 0.0, "depth": 0.0}
        self.create_subscription(Image, "/camera/color/image_raw", self._on_color, qos_profile_sensor_data)
        self.create_subscription(Image, "/camera/depth/image_raw", self._on_depth, qos_profile_sensor_data)
        self.pub_img = self.create_publisher(CompressedImage, "/camera/preview/compressed", 2)
        self.pub_stats = self.create_publisher(String, "/camera/preview/stats", 2)
        # CAPTURE on request (2026-11-03): a second subscriber gets no full-size frames over the UDP-only DDS,
        # so calibration data is saved HERE, from the frames this node already receives.
        # /camera/preview/capture String = output path -> next CAPTURE_N depth frames + 1 colour + both
        # camera_info -> .npz; /camera/preview/capture_done String = the path, or "ERROR ...".
        self.info = {}
        for k in ("depth", "color"):
            self.create_subscription(CameraInfo, "/camera/%s/camera_info" % k,
                                     (lambda k: lambda m: self.info.__setitem__(k, m))(k), qos_profile_sensor_data)
        self.cap_path, self.cap_depth = None, []
        self.create_subscription(String, "/camera/preview/capture", self._on_capture, 2)
        self.pub_cap = self.create_publisher(String, "/camera/preview/capture_done", 2)
        try:
            mm = json.load(open(MOUNT_F))
        except Exception:
            mm = {}
        self.mount = {"h": float(mm.get("height_mm", 241.0)), "p": math.radians(float(mm.get("pitch_down_deg", 2.9))),
                      "yaw": math.radians(float(mm.get("yaw_left_deg", 9.6))), "fwd": float(mm.get("lens_fwd_mm", 3.0)),
                      "left": float(mm.get("lens_left_mm", 24.0))}
        self._sig, self._sig_t, self._sig_mt = {}, 0.0, "unset"
        self.create_timer(1.0 / PREVIEW_HZ, self._tick)
        self.get_logger().info("depth preview up: %.0f Hz, %dx%d panes, depth %d-%d mm"
                               % (PREVIEW_HZ, PANE_W, PANE_H, RANGE_MIN_MM, RANGE_MAX_MM))

    def _on_color(self, m):
        self.color = m
        self.n["color"] += 1

    def _on_depth(self, m):
        self.depth = m
        self.n["depth"] += 1
        if self.cap_path is not None:
            self.cap_depth.append(np.frombuffer(bytes(m.data), np.uint16).reshape(m.height, m.width).copy())
            if len(self.cap_depth) >= CAPTURE_N:
                self._finish_capture()

    def _on_capture(self, m):
        self.cap_path, self.cap_depth = (m.data or "/tmp/cam_capture.npz"), []
        self.get_logger().info("capture armed -> %s" % self.cap_path)

    def _finish_capture(self):
        path, self.cap_path = self.cap_path, None
        try:
            out = {"depth": np.array(self.cap_depth)}
            c = self.color
            if c is not None and c.encoding in ("rgb8", "bgr8"):
                out["color"] = np.frombuffer(bytes(c.data), np.uint8).reshape(c.height, c.width, 3)
                out["color_encoding"] = np.array(c.encoding)
            for k, i in self.info.items():
                out[k + "_K"] = np.array(i.k, float)
                out[k + "_D"] = np.array(i.d, float)
                out[k + "_wh"] = np.array([i.width, i.height])
                out[k + "_frame"] = np.array(i.header.frame_id)
            np.savez(path, **out)
            self.pub_cap.publish(String(data=path))
            self.get_logger().info("capture saved: %s (%d depth frames, info %s)" % (path, len(self.cap_depth), sorted(self.info)))
        except Exception as e:
            self.pub_cap.publish(String(data="ERROR %s" % e))

    def _maple(self):
        """The red maple (M3) in view: colour picks the pixels, the ALIGNED depth gives each one its 3-D point, the
        clump's shape decides (maple_detect). Learned numbers from SET M3 LOOK when they exist. None = no frames."""
        if maple_detect is None:
            return None
        c, m, info = self.color, self.depth, self.info.get("depth")
        if c is None or m is None or info is None or c.encoding not in ("rgb8", "bgr8") or m.encoding not in ("16UC1", "mono16"):
            return None
        if (c.height, c.width) != (m.height, m.width):
            return {"why": "depth not aligned to colour (needs depth_registration + HW align)"}
        rgb = np.frombuffer(bytes(c.data), np.uint8).reshape(c.height, c.width, 3)
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR) if c.encoding == "rgb8" else rgb
        d = np.frombuffer(bytes(m.data), np.uint16).reshape(m.height, m.width)
        now = time.time()
        if now - self._sig_t > 5.0:
            self._sig_t = now
            try:
                mt = os.path.getmtime(maple_detect.SIG_F)
            except OSError:
                mt = None
            if mt != self._sig_mt:
                self._sig_mt, self._sig = mt, (maple_detect.load_sig() or {})
        best, cs = maple_detect.find(bgr, d, info.k, self.mount, self._sig)
        out = {"n_red": len(cs), "learned": bool(self._sig),
               # EVERY maple in view (2026-11-13: the operator made the OBSTACLE a red maple too - identical to M3's;
               # the best-only report could hide the real one behind the bigger obstacle; homing picks the one at M3)
               "all": [{k: c[k] for k in ("b", "r", "w", "tall", "score")} for c in cs if c.get("maple")][:4]}
        if best:
            out.update({k: best[k] for k in ("b", "r", "w", "tall", "bot", "thick", "flat", "score", "box")})
        else:
            out["why"] = cs[0]["why"] if cs else "no maple-red clump in view"
        return out

    def _objects(self):
        """Solid things standing on the carpet ahead, body frame, biggest first (light: 2x downsampled)."""
        m, info = self.depth, self.info.get("depth")
        if m is None or info is None or m.encoding not in ("16UC1", "mono16") or len(m.data) != m.height * m.width * 2:
            return []
        K = info.k
        fx, cx, fy, cy = K[0], K[2], K[4], K[5]
        d = np.frombuffer(bytes(m.data), np.uint16).reshape(m.height, m.width)[::2, ::2].astype(np.float32)
        H, W = d.shape
        v, u = np.mgrid[0:H, 0:W]
        u, v = u * 2.0, v * 2.0
        X, Y = (u - cx) * d / fx, (v - cy) * d / fy
        mt = self.mount
        hgt = mt["h"] - d * math.sin(mt["p"]) - Y * math.cos(mt["p"])
        obj = ((d > RANGE_MIN_MM) & (d < OBJ_MAX_RANGE) & (hgt > OBJ_MIN_H) & (hgt < OBJ_MAX_H)).astype(np.uint8)
        obj = cv2.morphologyEx(obj, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        n, lab, st, _ = cv2.connectedComponentsWithStats(obj, 8)
        fh = d * math.cos(mt["p"]) - Y * math.sin(mt["p"])
        L = -X
        bx = mt["fwd"] + fh * math.cos(mt["yaw"]) - L * math.sin(mt["yaw"])
        by = mt["left"] + fh * math.sin(mt["yaw"]) + L * math.cos(mt["yaw"])
        out = []
        for i in range(1, n):
            if st[i, cv2.CC_STAT_AREA] * 4 < OBJ_MIN_PX:
                continue
            k = lab == i
            near = float(np.percentile(d[k], 5))
            k &= d <= near + 250.0
            if k.sum() * 4 < OBJ_MIN_PX // 2:
                continue
            lo, hi = float(np.percentile(by[k], 3)), float(np.percentile(by[k], 97))
            fwd, mid = float(np.median(bx[k])), (lo + hi) / 2.0
            out.append({"b": round(math.degrees(math.atan2(mid, fwd)), 2), "r": round(math.hypot(fwd, mid)),
                        "w": round(hi - lo), "px": int(k.sum() * 4), "h": round(float(np.percentile(hgt[k], 95)))})
        out.sort(key=lambda o: -o["px"])
        return out[:4]

    @staticmethod
    def _letterbox(img, w, h):
        ih, iw = img.shape[:2]
        s = min(w / iw, h / ih)
        nw, nh = max(1, int(iw * s)), max(1, int(ih * s))
        out = np.zeros((h, w, 3), np.uint8)
        x, y = (w - nw) // 2, (h - nh) // 2
        out[y:y + nh, x:x + nw] = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_NEAREST)
        return out

    def _color_pane(self):
        m = self.color
        if m is None:
            return self._blank("no colour frames")
        a = np.frombuffer(bytes(m.data), np.uint8)
        if m.encoding in ("rgb8", "bgr8") and a.size == m.height * m.width * 3:
            img = a.reshape(m.height, m.width, 3)
            if m.encoding == "rgb8":
                img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            return self._letterbox(img, PANE_W, PANE_H)
        return self._blank("colour encoding %s" % m.encoding)

    def _depth_pane(self):
        m = self.depth
        if m is None:
            return self._blank("no depth frames"), None
        if m.encoding not in ("16UC1", "mono16") or len(m.data) != m.height * m.width * 2:
            return self._blank("depth encoding %s" % m.encoding), None
        d = np.frombuffer(bytes(m.data), np.uint16).reshape(m.height, m.width)
        valid = d > 0
        scaled = (np.clip(d.astype(np.float32), RANGE_MIN_MM, RANGE_MAX_MM) - RANGE_MIN_MM) \
            / (RANGE_MAX_MM - RANGE_MIN_MM)
        # TURBO runs blue(0)->red(1); near must be red, so invert.
        vis = cv2.applyColorMap(((1.0 - scaled) * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
        vis[~valid] = 0
        half = m.height // 2
        v = d[valid]
        st = {
            "w": int(m.width), "h": int(m.height),
            "valid_pct": round(100.0 * valid.mean(), 1),
            "valid_top_pct": round(100.0 * valid[:half].mean(), 1),
            "valid_bottom_pct": round(100.0 * valid[half:].mean(), 1),
            "median_mm": int(np.median(v)) if v.size else None,
            "nearest_mm": int(np.percentile(v, 1)) if v.size else None,
        }
        return self._letterbox(vis, PANE_W, PANE_H), st

    @staticmethod
    def _blank(text):
        img = np.zeros((PANE_H, PANE_W, 3), np.uint8)
        cv2.putText(img, text, (16, PANE_H // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (160, 160, 160), 1, cv2.LINE_AA)
        return img

    def _tick(self):
        now = time.time()
        if now - self.t_rate >= 2.0:
            for k in self.n:
                self.rate[k] = round(self.n[k] / (now - self.t_rate), 1)
                self.n[k] = 0
            self.t_rate = now
        try:
            left = self._color_pane()
            right, st = self._depth_pane()
        except Exception as e:                       # never die on one bad frame
            self.get_logger().warn("preview frame skipped: %s" % e)
            return
        for img, label in ((left, "colour"), (right, "depth  red %.2f m .. blue %.1f m, black = no depth"
                                                      % (RANGE_MIN_MM / 1000.0, RANGE_MAX_MM / 1000.0))):
            cv2.rectangle(img, (0, 0), (PANE_W, 22), (0, 0, 0), -1)
            cv2.putText(img, label, (8, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (230, 230, 230), 1, cv2.LINE_AA)
        both = np.hstack([left, right])
        ok, jpg = cv2.imencode(".jpg", both, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
        if not ok:
            return
        msg = CompressedImage()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "camera_link"
        msg.format = "jpeg"
        msg.data = jpg.tobytes()
        self.pub_img.publish(msg)
        stats = dict(st or {})
        try:
            stats["obj"] = self._objects()
        except Exception as e:
            stats["obj_error"] = str(e)[:80]
        try:
            stats["maple"] = self._maple()
        except Exception as e:                        # noqa: BLE001
            stats["maple_error"] = str(e)[:80]
        stats.update({"color_hz": self.rate["color"], "depth_hz": self.rate["depth"],
                      "range_mm": [RANGE_MIN_MM, RANGE_MAX_MM], "jpeg_kb": round(len(msg.data) / 1024.0, 1),
                      "t": round(now, 2)})
        self.pub_stats.publish(String(data=json.dumps(stats)))


def main():
    rclpy.init()
    n = DepthPreview()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
