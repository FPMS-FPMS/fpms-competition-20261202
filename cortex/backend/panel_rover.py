#!/usr/bin/env python3
"""panel_rover - ROVER panel backend for the FPMS app.

The live picture of Rover 2, merged in from the standalone ground-station
dashboard so there is ONE application on this machine instead of two.

WHAT THIS BACKEND DOES, AND WHAT IT DELIBERATELY DOES NOT
---------------------------------------------------------
It answers only the questions a browser cannot answer for itself:

  * is the rover reachable at all (ICMP)
  * camera metadata and water telemetry (plain HTTP on the rover)

It does NOT fetch the LiDAR, the battery voltage or /estop. Those arrive in
the browser over rosbridge (ws://<rover>:9090), which is a WebSocket the page
can open directly - proxying them through here would add a hop, add latency,
and put a ~150 ms ros2 CLI call on a panel thread for data that is already
streaming. See panel_rover.js.

It does not open the camera device either. /dev/video0 is held exclusively by
fpms-rover-agent on the rover; stopping that service to take the camera would
also kill the LiDAR, because the same process owns the scanner tty.

EVERYTHING THAT TOUCHES THE ROVER HAS A DEADLINE. "Rover unreachable" is a
normal operating state here, not an error, and a panel that hangs on it would
stall its own worker thread for as long as the network stays dark.
"""

import json
import subprocess
import threading
import time
import urllib.error
import urllib.request

ROVER_HOST = "192.168.50.105"
ROVER_USER = "ubuntu"

CAMERA_BASE = "http://%s:8095" % ROVER_HOST
WATER_BASE = "http://%s:8087" % ROVER_HOST
LEVEL_BASE = "http://%s:8088" % ROVER_HOST     # fpms_water_level: the learned level
LIVE_BASE = "http://%s:8099" % ROVER_HOST
ROSBRIDGE_WS = "ws://%s:9090" % ROVER_HOST

# The chassis, in the SCANNER's frame, millimetres. x forward, y left.
# 320 mm long x 260 mm wide with the scanner 200 mm behind the front tip.
# Published to the frontend so the LiDAR plot draws the real footprint rather
# than a dot or a circle - the rover's own offline test asserts these numbers
# ("ok   body is 320 x 260").
BODY_MM = {"front": 200, "back": -120, "half_width": 130,
           "length": 320, "width": 260}

# Pack voltage thresholds, measured on this rover: below about 11.4 V the
# turns stop delivering - the rover drives straight, then fails to complete a
# turn, which reads as a mystery navigation bug rather than a flat battery.
BATT = {"healthy": 12.2, "marginal": 11.6, "floor": 11.4}

_CACHE_TTL = 2.0


class _Cache:
    """One rover poll shared by every caller, with a deadline on each leg."""

    def __init__(self):
        self.lock = threading.Lock()
        self.at = 0.0
        self.data = {}

    def get(self):
        with self.lock:
            if (time.time() - self.at) < _CACHE_TTL and self.data:
                return dict(self.data)
        d = self._poll()
        with self.lock:
            self.data, self.at = d, time.time()
        return dict(d)

    def _poll(self):
        up, rtt = _ping()
        out = {"up": up, "rtt_ms": rtt, "host": ROVER_HOST, "checked": time.time()}
        if not up:
            out["camera"] = None
            out["water"] = None
            out["note"] = ("rover unreachable - this is a normal state. There is no "
                           "remote power-on; use the physical switch.")
            return out
        out["camera"] = _json_get(CAMERA_BASE + "/api/camera")
        out["water"] = _json_get(WATER_BASE + "/status")
        out["level"] = _json_get(LEVEL_BASE + "/")
        return out


def _ping():
    try:
        p = subprocess.run(["ping", "-c", "1", "-W", "2", ROVER_HOST],
                           capture_output=True, text=True, timeout=4)
        if p.returncode != 0:
            return False, None
        for tok in p.stdout.split():
            if tok.startswith("time="):
                try:
                    return True, float(tok[5:])
                except ValueError:
                    return True, None
        return True, None
    except Exception:                      # noqa: BLE001 - unreachable is normal
        return False, None


def _json_get(url, secs=4):
    try:
        with urllib.request.urlopen(url, timeout=secs) as r:
            return json.loads(r.read().decode("utf-8", "replace"))
    except Exception:                      # noqa: BLE001
        return None


CACHE = _Cache()


def _water_view(w, lv=None):
    """Render water honestly.

    HISTORY: the ESP32 behind waterd was silent for a long time - last_rx 0.0
    and lvl/pct/dry/full all null - and the correct display then was "level
    unknown", never "empty". It reports now (verified: lvl drifts, last_rx
    advances every second), so the real percentage is shown. The unknown path
    is kept because a sensor that went quiet once can do it again, and a null
    rendered as 0 % would send someone to refill a full tank.
    """
    if not w:
        return {"known": False, "note": "waterd not answering"}
    have = w.get("pct") is not None and w.get("lvl") is not None
    if not have:
        return {"known": False, "state": w.get("state"),
                "note": "level unknown - pump commands work, telemetry does not"}
    # 2026-10-26: the % shown is the auto-calibrating LEVEL node's (the same
    # number auto-refill and the R2 page use), not the board's raw strip % - the
    # strip reads off by 5-15 % around a spray, and the panel said 35 % while the
    # tank held 50 ml. The strip's own % stays in the note.
    level = None
    if lv and lv.get("calibrated") and lv.get("pct") is not None:
        level = int(round(lv["pct"]))
    return {
        "known": True, "pct": level if level is not None else w.get("pct"),
        "from_level": level is not None, "strip_pct": w.get("pct"),
        "raw": w.get("lvl"),
        "dry": w.get("dry"), "full": w.get("full"), "low": w.get("low"),
        "target": w.get("targ"), "state": w.get("state"),
        "fault": w.get("fault"), "connected": w.get("connected"),
    }


def _camera_view(c):
    if not c:
        return {"present": False}
    meta = c.get("meta") or {}
    dets = meta.get("detections") or []
    best = None
    if dets:
        best = max(dets, key=lambda d: d.get("conf") or 0)
    return {
        "present": True,
        "connected": c.get("connected"),
        "have_frame": c.get("have_frame"),
        "age_s": c.get("age_s"),
        "stale": c.get("stale"),
        "frames": c.get("frames"),
        "bytes": c.get("bytes"),
        "width": meta.get("width"), "height": meta.get("height"),
        "npu": meta.get("npu"),
        "detections": dets,
        "best": best,
        "err": c.get("err") or None,
    }


def state() -> dict:
    d = CACHE.get()
    return {
        "host": ROVER_HOST,
        "user": ROVER_USER,
        "up": d.get("up"),
        "rtt_ms": d.get("rtt_ms"),
        "note": d.get("note"),
        "rosbridge": ROSBRIDGE_WS,
        "camera_url": CAMERA_BASE + "/api/camera/frame.jpg",
        "live_url": LIVE_BASE + "/state",
        "body_mm": BODY_MM,
        "batt_thresholds": BATT,
        "camera": _camera_view(d.get("camera")),
        "water": _water_view(d.get("water"), d.get("level")),
        # Said here rather than in the UI so it cannot drift out of sync with
        # the code: the browser owns these feeds.
        "browser_feeds": ["/scan_lidar", "/estop", "/fpms/mission/batt_v",
                          "/fpms/camera/detections"],
    }


def act_live(params):
    """Fetch the View Planner's picture (rover :8099 /state).

    Proxied through the panel rather than fetched by the browser only because
    it is JSON the page would otherwise have to CORS its way into; the camera
    and the LiDAR both go direct.
    """
    d = _json_get(LIVE_BASE + "/state", secs=5)
    if d is None:
        return {"ok": False, "error": "view planner not answering on :8099"}
    return {"ok": True, "live": d}


def actions() -> dict:
    # Read-only. Everything that can change the rover's state - missions,
    # service restarts, shutdown - lives in panel_mission, so there is exactly
    # one place in this app that can act on the robot.
    return {"live": act_live}
