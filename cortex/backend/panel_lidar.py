"""panel_lidar - Rover 2 MAP: fixed world, the rover moves on it.

The Google-Maps contract: the arena, HOME, M1, M2, the obstacle and the
recorded landmarks are drawn at FIXED arena coordinates and never move; the
rover's footprint moves across them at its live pose, and the live scan is
drawn in the same frame so the walls line up.

Pose comes from the rover's own node (fpms_rover2/scripts/fpms_pose.py):
wheel odometry corrected against fixed landmarks, on /rover/arena_pose. The
browser reads it - and the scan - straight from rosbridge; this backend only
supplies the fixed geometry and runs the two actions that need a shell on the
rover. Mission buttons go through the Mission panel (start/stop), so there is
ONE place a mission can be started and one lock.

Previous Rover 1 version kept as panel_lidar.py.rover1-20260928.
"""
import json
import os
import subprocess
import threading
import time

ROVER = "ubuntu@192.168.50.105"
SSH_OPTS = ["-o", "BatchMode=yes", "-o", "ConnectTimeout=5",
            "-o", "StrictHostKeyChecking=accept-new"]
ROS_ENV = ("source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=20 && "
           "export FASTRTPS_DEFAULT_PROFILES_FILE=/etc/fpms/fastdds_udp_only.xml && ")

# Fixed geometry - the proven stack's constants (fpms_rover2/geometry.py).
FIXED = {
    # 2026-10-25 (operator: "the map on R2 doesn't fit M1 or M3"): the arena and
    # zones now come from the CARPET GRID (~/.fpms_zones.json, 1300 x 1950 mm,
    # +x right, +y forward), shifted into Rover 2's map frame. Carpet HOME
    # (1098, 346) = R2 HOME (842.5, 157.5), so R2 = carpet + (-255.5, -188.5).
    "arena": {"x0": -255.5, "y0": -188.5, "x1": 1044.5, "y1": 1761.5},
    "home": {"x": 842.5, "y": 157.5, "h": 90.0},
    # ZONES MIRROR geometry.py, THE MISSION STACK'S SOURCE OF TRUTH.
    # They are mission TARGETS - where the rover is told to go - not a survey
    # of where markers happen to sit today. The panel must match the stack or
    # the map lies about what the robot does, which is exactly the bug M1 had:
    # the 412.5 -> 542.5 correction reached geometry.py and
    # INTERNATIONALS_ROVER2.py but not here, so this map drew M1 130 mm from
    # where the rover actually drove.
    #
    # Even 300 mm pitch: M3 242.5, M1 542.5, M2 842.5.
    #
    # MEASURED BY ROVER 1'S SCANNER 2026-10-09, and NOT applied here because
    # changing a target changes where the robot drives - that is a team call:
    #   M1  marker measured at x 564   (design 542.5,  +21 mm - fine)
    #   M2  marker measured at x 932   (design 842.5,  +90 mm - REAL GAP)
    #   marker row measured at y ~1158, but the design y is 1357.5, which is
    #   157.5 mm OUTSIDE this 1200 mm arena. The y is derived in geometry.py
    #   as HOME_y + 1000 + LIDAR_TO_FRONT = 157.5 + 1000 + 200, and
    #   LIDAR_TO_FRONT is itself contested (160 in INTERNATIONALS_ROVER2.py,
    #   200 in geometry.py). [[TEAM: which of those four numbers is wrong]]
    #   M3  never detected - the left obstacle occludes it from Rover 1's home.
    # ZONE Y CORRECTED 1357.5 -> 1157.5 on 2026-10-09, from measurement.
    #
    # geometry.py derives it as HOME_y + 1000 + LIDAR_TO_FRONT
    #                        = 157.5  + 1000 + 200           = 1357.5
    # which is 157.5 mm OUTSIDE this 1200 mm arena - the zone circles were
    # drawn entirely off the top of the field.
    #
    # The LIDAR_TO_FRONT term does not belong: the 1000 mm is measured FROM
    # HOME, not from the body tip. Drop it and you get 157.5 + 1000 = 1157.5.
    # Rover 1's scanner measured the real marker row at y 1157.6 (M1 1168.3,
    # M2 1146.9), which agrees to 0.1 mm. LIDAR_TO_FRONT = 200 is itself
    # correct and confirmed by the operator - it is simply the wrong term here.
    #
    # STILL WRONG AT THE SOURCE: geometry.py and INTERNATIONALS_ROVER2.py both
    # still add it, so the MISSION STACK aims 200 mm PAST every marker.
    # Fixing that changes where Rover 2 drives, so it is left for the team.
    # [[TEAM: apply the same correction in geometry.py]]
    # carpet M3 (118, 1993), M1 (664, 1956), M2 (1123, 1564)
    # 2026-11-20 WRO test booth: MEASURED by Rover 2 in the room learned at HOME 20:42 (the mission stack's
    # geometry.py has the same M1/M2). M3 from Rover 1's survey (194,1827 in R1's frame), carried over.
    "zones": {"M3": {"x": -109.0, "y": 1806.0},
              "M1": {"x": 432.0, "y": 1815.0},
              "M2": {"x": 911.0, "y": 1292.0}},
    # What the scanner actually saw, so the map can show both.
    "measured": {"M1": None, "M2": None, "M3": None,
                 "at": "zones above are the WRO test booth survey (2026-11-20)"},
    "zone_r": 131.0,
    # From the refill routine (turn L 90, forward 270, tube in the water): the
    # bowl sits roughly here. APPROXIMATE - the LiDAR cannot see it.
    "water": {"x": 405.0, "y": 142.5, "approx": True},   # carpet (660.5, 331): midway between the homes
    "body": {"front": 200.0, "back": 120.0, "half": 130.0},
}

_lock = threading.Lock()
_ready = {"t": 0.0, "running": False, "result": None}


def _ssh(cmd, secs=60):
    argv = ["timeout", str(secs), "ssh"] + SSH_OPTS + [ROVER, cmd]
    try:
        p = subprocess.run(argv, capture_output=True, text=True, timeout=secs + 5)
        return p.returncode, p.stdout.strip(), p.stderr.strip()
    except Exception as e:
        return -1, "", str(e)


def _run_ready():
    rc, out, err = _ssh(ROS_ENV + "cd ~/fpms_rover2 && python3 scripts/ready.py", 90)
    res = None
    for line in reversed(out.splitlines()):
        try:
            res = json.loads(line); break
        except Exception:
            continue
    if res is None:
        res = {"ready": False, "did": [], "warn": ["ready.py gave no answer: %s" % (err or out)[-200:]]}
    with _lock:
        _ready.update({"t": time.time(), "running": False, "result": res})


HANDSHAKE = os.path.expanduser("~/.local/state/fpms/handshake.json")


def _handshake():
    """The laptop side of the native-DDS handshake with the rover
    (fpms-rover-handshake.service, started when FPMS_Net comes up)."""
    try:
        d = json.load(open(HANDSHAKE))
        # 15 s, not 5: the handshake container can stall a few seconds under load and the
        # tag flashed "off" with the link fine (operator 2026-10-27: "random errors")
        d["stale"] = time.time() - float(d.get("updated") or 0) > 15.0
        d["state_age_s"] = round(time.time() - float(d.get("since") or time.time()), 1)
        return d
    except Exception:
        return {"state": "OFF", "stale": True}


WATERD = "http://192.168.50.105:8087/status"
LEVEL_URL = "http://192.168.50.105:8088"
_water = {"t": 0.0, "d": None}


def _water_status():
    """Rover 2's waterd (/status): tank level, raw, calibration, pump state.
    Cached 2 s; one short HTTP GET, so a missing rover costs at most 1.5 s."""
    now = time.time()
    if now - _water["t"] < 2.0:
        return _water["d"]
    import urllib.request
    try:
        with urllib.request.urlopen(WATERD, timeout=1.5) as r:
            d = json.load(r)
        keep = ("connected", "state", "raw", "lvl", "pct", "low", "targ", "dry", "full",
                "spray", "refill", "fault", "sens", "auto")
        _water["d"] = {k: d.get(k) for k in keep}
        _water["d"]["age"] = round(now - float(d.get("last_rx") or now), 1)
    except Exception as e:
        _water["d"] = {"error": "waterd unreachable: %s" % e}
    # the auto-calibrating LEVEL (fpms_water_level ROS node on the rover, :8088):
    # ml in the 100 ml tank, its +- uncertainty, whether the strip has settled,
    # the pump volumes it learned - this is the number to show and act on.
    try:
        with urllib.request.urlopen(LEVEL_URL + "/status", timeout=1.5) as r:
            _water["d"]["level"] = json.load(r)
    except Exception as e:
        _water["d"]["level"] = {"error": "level node unreachable: %s" % e}
    _water["t"] = now
    return _water["d"]


def state() -> dict:
    with _lock:
        rd = dict(_ready)
    return {
        "water": _water_status(),
        "handshake": _handshake(),
        "rosbridge": "ws://192.168.50.105:9090",
        "fixed": FIXED,
        "ready": rd,
        "auto": {"available": False,
                 "why": "Auto mode listens to the zone ESP32s over ESP-NOW. The "
                        "receiver ESP32 is not connected - its old USB port now "
                        "holds the water ESP32. Plug the receiver in (or add "
                        "ESP-NOW to the water board) and this switch goes live."},
    }


def act_ready(params):
    with _lock:
        if _ready["running"]:
            return {"ok": False, "error": "already checking - one moment"}
        _ready["running"] = True
    threading.Thread(target=_run_ready, daemon=True).start()
    return {"ok": True, "detail": "checking estop, water fault, services, pose node"}


def act_auto(params):
    return {"ok": False, "error": state()["auto"]["why"]}


def act_water_set(params):
    """Operator: 'the tank holds N ml now' -> anchor for the level node."""
    import urllib.request
    try:
        ml = float((params or {}).get("ml"))
    except (TypeError, ValueError):
        return {"ok": False, "error": "give the level in ml (0-100)"}
    if not 0.0 <= ml <= 100.0:
        return {"ok": False, "error": "the tank holds 0-100 ml"}
    try:
        req = urllib.request.Request(LEVEL_URL + "/set?ml=%.1f" % ml, data=b"", method="POST")
        with urllib.request.urlopen(req, timeout=4) as r:
            d = json.load(r)
    except Exception as e:
        return {"ok": False, "error": "level node unreachable: %s" % e}
    _water["t"] = 0.0                       # refresh the card at once
    return {"ok": bool(d.get("ok")), "detail": d.get("result"), "error": d.get("err")}


def actions() -> dict:
    return {"ready": act_ready, "auto": act_auto, "water_set": act_water_set}
