#!/usr/bin/env python3
"""Camera awareness: YOLO detections -> ROS, with a BEARING for each one.

WHY THIS AND NOT VISUAL ODOMETRY
================================
Camera odometry was the ask, and it is the wrong tool on this rover. Three
reasons, all measured rather than assumed:

  /dev/video0 IS OWNED by fpms-rover-agent (PID 983 holds it), and that service
  must never be stopped - it also owns the LiDAR serial port, so stopping it
  kills /scan_lidar outright. Raw frames at rate are therefore not available;
  what IS available is a 2 FPS JPEG stream over MQTT.

  2 FPS is not a visual-odometry input. The rover drives at roughly 250mm/s, so
  consecutive frames are 100-150mm apart with a large baseline and motion blur.
  Feature tracking across that is unreliable in exactly the situation where the
  answer matters.

  MONOCULAR VO CANNOT MEASURE SCALE. It recovers motion up to an unknown scale
  factor, and scale in millimetres is precisely the thing the mission needs. It
  would have to be anchored to something else to be useful at all - and the
  LiDAR landmark fix already provides that, round-tripping at 0.4mm.

So the camera is not going to improve on the position estimate. What it can do,
and what nothing currently uses, is tell the rover WHAT is around it. YOLOv8 is
already running on the RK3588 NPU and publishing person / wildlife / vegetation
/ fire detections on fpms/<thing>/telemetry/camera - and no part of the mission
has ever subscribed to any of it. The rover has been driving semantically blind
next to a working detector.

WHAT THIS ADDS
==============
Detections reach ROS, each with a BEARING relative to the nose, computed from
the box centre and the horizontal field of view. Bearing is what makes them
spatially useful: it is the difference between "a person is in frame" and "a
person is in the corridor I am about to drive down". The LiDAR already reports
that something is there; the camera says what it is.

Published:
  /fpms/camera/detections  (String, JSON)  every detection with bearing
  /fpms/camera/hazard      (Bool)          a person or fire, ahead, recently

ADVISORY BY DEFAULT, AND DELIBERATELY SO. Nothing here stops the rover. A new
detector's false-positive rate is unknown until it has been watched for a
while, and wiring an untested one into a motion interlock is how a rover
becomes unable to run at all - the operator stands beside the arena, so
`person` may well be in frame continuously. The mission logs this and can opt
in with --stop-on-person once the rate is known.

THE FRAME IS UP TO 500ms OLD at 2 FPS, which is ~125mm of travel. Fine for
"should this run start", far too slow for a control loop. Treated accordingly.
"""
import base64            # noqa: F401  (documents the payload shape)
import json
import math
import os
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String

import cv2
import numpy as np
import paho.mqtt.client as mqtt

CFG = "/etc/fpms/config.env"

# Horizontal field of view, degrees. ASSUMPTION - it is not recorded anywhere
# and the camera is a generic USB module; 60 is typical. Bearings scale
# linearly with it, so if detections consistently sit at the wrong angle this
# is the number to fix. Override with FPMS_CAMERA_HFOV_DEG.
DEFAULT_HFOV_DEG = 60.0

# A detection counts as "ahead" if its bearing is inside this half-angle. Wider
# than the drive corridor because the camera is the early warning, not the
# stopping authority.
AHEAD_HALF_DEG = 35.0

# Detections older than this are not evidence of anything.
STALE_S = 3.0

# THE CEILING. Fraction of the frame, from the top, that is ceiling. The
# camera points up and out; in a sample frame the planks fill the top ~60%.
CEILING_FRAC = 0.55
CEILING_MIN_LINES = 6        # fewer than this and the angle is noise
CEILING_CANNY = (60, 160)
# Frames to median together. Parked, single frames spread 23.9 deg with a
# stdev of 6.1 while 7 of 16 sat inside 96.1-96.4 - a stable angle with
# occasional bad fits. A median throws those away; a mean would average them
# in. Five frames is under a second here.
CEILING_MEDIAN_N = 5

HAZARD_KINDS = ("person", "fire")

# A guess must not be able to stop a rover. Live sampling of an EMPTY arena
# produced "refrigerator" at 0.26-0.33, so anything at that level is noise.
HAZARD_CONF_MIN = 0.45


def _cfg():
    """Read /etc/fpms/config.env WITHOUT printing it - it holds credentials."""
    out = {}
    try:
        with open(CFG) as f:
            for line in f:
                line = line.strip()
                if not line or line.startswith("#") or "=" not in line:
                    continue
                k, v = line.split("=", 1)
                out[k.strip()] = v.strip().strip('"').strip("'")
    except Exception:
        pass
    return out


def ceiling_angle(jpg_bytes):
    """(angle_deg mod 180, n_lines) of the dominant ceiling lines, or None.

    The planks are parallel and fixed in the room, so the angle they make in
    the image tracks the rover's heading one for one, with no dependence on
    where the rover is standing. Modulo 180 because a line has no direction.
    """
    buf = np.frombuffer(jpg_bytes, dtype=np.uint8)
    img = cv2.imdecode(buf, cv2.IMREAD_GRAYSCALE)
    if img is None:
        return None
    h = img.shape[0]
    top = img[: max(8, int(h * CEILING_FRAC)), :]
    top = cv2.GaussianBlur(top, (5, 5), 0)
    edges = cv2.Canny(top, CEILING_CANNY[0], CEILING_CANNY[1])
    lines = cv2.HoughLinesP(edges, 1, np.pi / 360.0, threshold=60,
                            minLineLength=max(40, top.shape[1] // 8),
                            maxLineGap=12)
    if lines is None or len(lines) < CEILING_MIN_LINES:
        return None
    # Average the line directions as DOUBLED angles. Averaging angles that
    # live modulo 180 has to go through 2*theta, or lines at 1 and 179 degrees
    # - the same direction - would average to 90, the perpendicular one.
    sx = sy = 0.0
    n = 0
    for l in lines[:200]:
        x1, y1, x2, y2 = l[0]
        th = math.atan2(float(y2 - y1), float(x2 - x1))
        sx += math.cos(2.0 * th)
        sy += math.sin(2.0 * th)
        n += 1
    if n < CEILING_MIN_LINES:
        return None
    ang = math.degrees(math.atan2(sy, sx)) / 2.0
    return ang % 180.0, n


class Awareness(Node):
    def __init__(self):
        super().__init__("fpms_camera_awareness")
        cfg = _cfg()
        self.thing = cfg.get("FPMS_THING", "rover2")
        self.hfov = float(os.environ.get("FPMS_CAMERA_HFOV_DEG",
                                         cfg.get("FPMS_CAMERA_HFOV_DEG",
                                                 DEFAULT_HFOV_DEG)))
        self.lock = threading.Lock()
        self.dets = []
        self.stamp = 0.0
        self.frames = 0

        self.pub_det = self.create_publisher(String, "/fpms/camera/detections",
                                             10)
        self.pub_haz = self.create_publisher(Bool, "/fpms/camera/hazard", 10)
        self.pub_ceil = self.create_publisher(Float32,
                                              "/fpms/camera/ceiling_deg", 10)
        self.ceiling = None
        self.ceiling_n = 0
        self.ceiling_hist = []
        self.create_timer(0.5, self._tick)

        self.cli = mqtt.Client()
        u, p = cfg.get("FPMS_MQTT_USER"), cfg.get("FPMS_MQTT_PASS")
        if u:
            self.cli.username_pw_set(u, p or "")
        self.cli.on_connect = self._on_connect
        self.cli.on_message = self._on_message
        host = cfg.get("FPMS_MQTT_HOST", "127.0.0.1")
        port = int(cfg.get("FPMS_MQTT_PORT", "1883"))
        self.cli.connect_async(host, port, keepalive=30)
        self.cli.loop_start()
        self.get_logger().info(
            "camera awareness up: fpms/%s/telemetry/camera -> "
            "/fpms/camera/{detections,hazard}, HFOV %.0f deg"
            % (self.thing, self.hfov))

    def _on_connect(self, cli, _u, _f, rc):
        cli.subscribe("fpms/%s/telemetry/camera" % self.thing, qos=0)
        self.get_logger().info("mqtt connected (rc=%s), subscribed" % rc)

    def _on_message(self, _cli, _u, msg):
        try:
            d = json.loads(msg.payload.decode("utf-8", "replace"))
        except Exception:
            return
        # The payload also carries a base64 JPEG. Drop it - holding frames
        # here would cost megabytes for nothing; the dashboard already renders
        # them and this node only cares about what was found in them.
        # The ceiling, before the frame is thrown away. This is the part
        # that survives when YOLO finds nothing - which, on this scene, is
        # most of the time.
        try:
            fr = d.get("frame")
            if fr:
                c = ceiling_angle(base64.b64decode(fr))
                if c is not None:
                    # Median over recent frames, through DOUBLED angles so
                    # the modulo-180 wrap cannot average two nearly-identical
                    # directions into the perpendicular one.
                    self.ceiling_hist.append(c[0])
                    del self.ceiling_hist[:-CEILING_MEDIAN_N]
                    ds = sorted((2.0 * v) % 360.0 for v in self.ceiling_hist)
                    med2 = ds[len(ds) // 2]
                    self.ceiling = (med2 / 2.0) % 180.0
                    self.ceiling_n = c[1]
                else:
                    self.ceiling_n = 0
        except Exception:
            self.ceiling_n = 0

        w = float(d.get("width") or 0) or 640.0
        out = []
        for det in (d.get("detections") or []):
            box = det.get("box") or [0, 0, 0, 0]
            cx = 0.5 * (float(box[0]) + float(box[2]))
            # box centre -> bearing off the nose. Positive is LEFT, matching
            # the LiDAR and arena convention (CCW positive), which is the
            # opposite of image x.
            bearing = -(cx / w - 0.5) * self.hfov
            out.append({
                "label": det.get("label"),
                "kind": det.get("kind"),
                "conf": round(float(det.get("conf") or 0.0), 3),
                "bearing_deg": round(bearing, 1),
                "width_frac": round(abs(float(box[2]) - float(box[0])) / w, 3),
            })
        with self.lock:
            self.dets = out
            self.stamp = time.time()
            self.frames += 1

    def _tick(self):
        with self.lock:
            fresh = (time.time() - self.stamp) < STALE_S
            dets = list(self.dets) if fresh else []
            age = time.time() - self.stamp if self.stamp else -1.0

        hazard = any(d["kind"] in HAZARD_KINDS
                     and d["conf"] >= HAZARD_CONF_MIN
                     and abs(d["bearing_deg"]) <= AHEAD_HALF_DEG
                     for d in dets)
        self.pub_haz.publish(Bool(data=bool(hazard)))
        if self.ceiling is not None and self.ceiling_n >= CEILING_MIN_LINES:
            self.pub_ceil.publish(Float32(data=float(self.ceiling)))
        m = String()
        m.data = json.dumps({
            "fresh": fresh,
            "age_s": round(age, 2),
            "frames": self.frames,
            "hazard_ahead": hazard,
            "ceiling_deg": (round(self.ceiling, 1)
                            if self.ceiling is not None else None),
            "ceiling_lines": self.ceiling_n,
            "detections": dets,
        })
        self.pub_det.publish(m)


def main():
    rclpy.init()
    n = Awareness()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            n.cli.loop_stop()
        except Exception:
            pass
        n.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
