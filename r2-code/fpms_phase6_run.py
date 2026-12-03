#!/usr/bin/env python3
"""
FPMS B6 REAL WORKING
One webserver: D500 LiDAR + ESP-NOW receiver + marker tracking + route planner + run-to-M1-and-home mission.

Map coverage: 200 cm wide x 250 cm deep.
X: -1000..+1000 mm
Y: -500..+2000 mm

Tested assumptions from FPMS build:
- D500 LiDAR on CP2102 at 230400 baud
- ESP32 receiver on by-path platform-xhci-hcd.11.auto... at 115200 baud
- Yahboom ROS board on by-path platform-fc840000... using Rosmaster_Lib
- set_motor negative values drive forward on this chassis
- LiDAR is 200 mm behind robot front tip
- stop raw distance 250 mm = about 5 cm from front tip
"""

import glob
import heapq
import math
import os
import serial
import struct
import threading
import time
from flask import Flask, jsonify, request, render_template_string

# ============================================================
# ESP32 SPRAY GATEWAY (from B7)
# Orange Pi sends serial command to ESP32 receiver/gateway.
# ESP32 controls MOSFET/pump and auto-stops.
# ============================================================
ESP32_SPRAY_ENABLED = True
ESP32_SPRAY_MS = 3000
_esp32_spray_serial = None
_esp_loop_serial = None  # Set by esp_loop

def fpms_get_spray_serial():
    global _esp_loop_serial
    if _esp_loop_serial is not None:
        try:
            if _esp_loop_serial.is_open:
                return _esp_loop_serial
        except:
            pass
    # Fallback: open ESP serial directly
    try:
        ser = serial.Serial(ESP_PORT, ESP_BAUD, timeout=0.25)
        _esp_loop_serial = ser
        event("[SPRAY] Opened ESP serial directly", "k")
        return ser
    except Exception as e:
        event(f"[SPRAY] Cannot open ESP: {e}", "e")
        return None

def fpms_spray(ms=None):
    """Spray via waterd. This was opening the same wrong ESP_PORT as
    spray_step, so the dashboard TEST SPRAY button silently did nothing -
    worse than an error, because it looks like the pump was tested."""
    if ms is None:
        ms = ESP32_SPRAY_MS
    if not ESP32_SPRAY_ENABLED:
        return False
    import json as _js
    import urllib.request as _ur
    try:
        req = _ur.Request("http://127.0.0.1:8087/spray?ms=%d" % int(ms),
                          method="POST")
        with _ur.urlopen(req, timeout=20) as r:
            _js.loads(r.read().decode())
        event("[SPRAY] Sent SPRAY:%d via waterd" % int(ms), "w")
        return True
    except Exception as e:
        event("[SPRAY] waterd send failed: %s" % e, "e")
        return False


# === WS2812B LED RING (Yahboom) ===
_led_state = None
def set_led(state):
    """white=idle, red=alert, blue=mission"""
    global _led_state
    if state == _led_state:
        return
    _led_state = state
    try:
        bot = _odom_bot
        if bot is None:
            return
        if state == "idle":
            bot.set_colorful_lamps(0xFF, 255, 255, 255)  # white
        elif state == "alert":
            bot.set_colorful_lamps(0xFF, 255, 0, 0)  # red
        elif state == "mission":
            bot.set_colorful_lamps(0xFF, 0, 80, 255)  # blue
    except Exception as e:
        pass

def fpms_pump_off():
    ser = fpms_get_spray_serial()
    if ser is None:
        return False
    try:
        ser.write(b"PUMP_OFF\n")
        ser.flush()
        event("[SPRAY] Sent PUMP_OFF", "k")
        return True
    except:
        return False


# =====================
# Stable ports
# =====================
D500_PORT = "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"
ESP_PORT = "/dev/serial/by-path/platform-xhci-hcd.11.auto-usb-0:1:1.0-port0"
YAHBOOM_PORT = "/dev/serial/by-path/platform-fc880000.usb-usb-0:1.3:1.0-port0"

D500_BAUD = 230400
ESP_BAUD = 115200
WEB_PORT = 8085

# =====================
# World/map geometry
# =====================
# Robot-RELATIVE sensing/planning window (not arena-absolute). Widened for
# the 1000x1200 arena: M1 and M2 are 820mm apart laterally, which the old
# +-800 half-width could not span, so a waypoint could fall off-grid and be
# silently discarded. Rear reach was only 400mm, tight for any reversed
# approach across a 1200mm-deep arena.
WORLD_X_MIN = -1300
WORLD_X_MAX = 1300
WORLD_Y_MIN = -700
WORLD_Y_MAX = 1500
WORLD_W = WORLD_X_MAX - WORLD_X_MIN
WORLD_H = WORLD_Y_MAX - WORLD_Y_MIN

ROBOT_W = 230
ROBOT_RADIUS = ROBOT_W / 2
LIDAR_TO_FRONT = 160
TARGET_STOP_RAW = 300
FRONT_STOP_RAW = 300
MAX_LIDAR_MM = 2600

# --- Arena-frame occupancy (claude 2026-08-15) -------------------------------
# scan_points() used to test ROBOT-RELATIVE coords against WORLD_* bounds, i.e.
# a fixed box that only lined up with the arena at one single pose. It threw
# away ~93% of real returns (250 raw -> 17 kept) so no obstacle was ever seen.
# We now transform every return into the arena frame with the live odom pose and
# keep what falls inside the arena. One representation, one frame, no special cases.
# OPERATOR-MEASURED 2026-08-14, mirrored from fpms_missions.py ARENA_W_MM /
# ARENA_H_MM. phase6 previously used 650x1050, which matched nothing but
# itself: its left wall sat 350mm nearer than reality, so the planner kept
# jamming the apex against a boundary that is not there.
ARENA_X_MIN = 0.0
ARENA_X_MAX = 1000.0
ARENA_Y_MIN = 0.0
ARENA_Y_MAX = 1200.0
ARENA_PAD_MM = 60.0      # accept slightly outside the taped edge (odom drift)
SELF_FILTER_MM = 165.0   # ignore returns inside our own footprint (radius ~140)
WALL_BAND_MM = 45.0      # returns this close to the arena edge are the boundary

# =====================
# Anti-lag tuning
# =====================
UPDATE_S = 0.40
UI_POINT_LIMIT = 95
FRONT_DEG = 25

# =====================
# Marker lock tuning
# =====================
MARKER_SNAP_MM = 190
MARKER_RELOCK_MM = 600
MARKER_ANGLE_RELOCK_DEG = 30
MARKER_DIST_RELOCK_MM = 800
MARKER_LOST_LIMIT = 30
CLUSTER_ANGLE_DEG = 8
CLUSTER_DIST_MM = 190
CLUSTER_RADIUS_MM = 220

# =====================
# Planner tuning
# =====================
GRID_RES = 50    # was 100: only ~6 cells across a 650mm arena
NEAREST_FREE_MM = 1000   # how far to look for a free cell near a blocked start/goal
ROUTE_CLEARANCE = 90     # tight for 60cm wide arena — too tight for 230mm chassis
ROUTE_RADIUS = ROBOT_RADIUS + ROUTE_CLEARANCE
TARGET_EXCLUDE_RADIUS = 260
START_CLEAR_RADIUS = 150

# =====================
# Motor tuning
# =====================
FORWARD_POWER = 24
BACKWARD_POWER = -24
TURN_POWER = 50
ZONE_HOLD_S = 1.0

# --- Autonomous replanning navigation (claude 2026-08-15) --------------------
# Sense -> plan -> ONE short step -> repeat, instead of planning once and
# dead-reckoning a fixed segment list. Stride adapts to how cluttered it is.
AUTONAV_STEP_CLEAR_MM = 400.0   # stride when nothing blocks the direct line
AUTONAV_STEP_NEAR_MM  = 150.0   # short careful steps while avoiding something
AUTONAV_TURN_TOL_DEG = 5.0
AUTONAV_TURN_TRIES   = 3     # re-aims allowed before driving anyway     # don't spin for small bearing errors; turns cost accuracy
AUTONAV_NOROUTE_TRIES = 5       # rescans before declaring the target unreachable
AUTONAV_TIMEOUT_S     = 90.0    # whole-leg watchdog
AUTONAV_BACKOFF_MM    = 80.0    # reverse this much when the front guard trips

# --- Turn on ABSOLUTE fused yaw, not integrated gyro rate (claude 2026-08-15) -
# _spin() used to integrate get_gyroscope_data()[2] and compare it to
# radians(target). That rate signal under-reads ~4x, so the loop kept turning
# until the number agreed: a 37deg request produced ~140deg of real rotation and
# logged "err -0". The corrective passes made it worse, not better.
# get_imu_attitude_data()[2] is the board's fused yaw in DEGREES, absolute, and
# measured 0.000 drift over 2s parked. It needs no scale factor.
YAW_TURN_TOL        = 4.0    # deg; stop when this close to target
YAW_TURN_PASSES     = 4      # re-measure and correct (safe now: reference is absolute)
YAW_TURN_TIMEOUT_S  = 10.0   # per pass
YAW_COAST_MARGIN    = 8.0    # cut power this far out at _TRN (it coasts)
YAW_COAST_MARGIN_FINE = 3.0  # ...and this far out at _TRN_FINE
YAW_STALL_CHECK_S   = 1.5    # if yaw hasn't moved 1deg by now, it is frozen - abort
TURN_YAW_SIGN       = None   # +1/-1, auto-detected on the first real turn

# --- Fused yaw is NOT absolute truth. Measured Aug 15 2026 -------------------
# /api/calib_turn drove open-loop bursts and compared every sensor against
# LiDAR scan-matching (which shares no hardware with the IMU):
#     pattern A  raw yaw +18.3  ->  LiDAR -62 deg   (scale 3.388)
#     pattern B  raw yaw -16.4  ->  LiDAR +56 deg   (scale 3.407)
#     power 40   raw yaw -19.9  ->  LiDAR +72 deg   (scale 3.622)
# So the board's "fused yaw" under-reads by ~3.45x AND runs opposite in sign to
# physical rotation. It reads 0.000 drift when parked, which proves it is not
# drifting - NOT that its scale is right. That mistake cost a mission: the turn
# loop closed on raw yaw, so it turned the wrong way and ~3x too far.
#
# _best_shift() returns s where r1[a] ~= r0[a+s]; a feature moving from bin a+s
# to bin a means the body rotated +s in the SAME convention as deg_xy() and the
# route bearing atan2(x,y) - so LiDAR degrees compare directly to commanded ones.
#     physical_deg = -(raw_yaw_delta) * YAW_SCALE
# The IMU is not in the pose pipeline. It has been measured wrong in every
# way on this rover - wrong scale, wrong sign, and readings like -209.5 deg
# for a -40 deg turn. It is already banned from closing turns; integrating
# it into odom's heading corrupted every straight leg, and x/y are computed
# along that heading, so the POSITION drifted far more than the turns did
# (odom said (582,1066) on a run that really ended near (889,1109)).
# Heading now changes only when _turn_checked sets it from a LiDAR
# measurement; a straight leg holds it, which is what straight means.
ODOM_INTEGRATE_THETA = False
YAW_SCALE     = 1.73   # re-measured Aug 15 by a 4-turn closing sequence
#   L90 -> -43, R90 -> +46, L45 -> -20, R45 -> +21 (LiDAR), net +4 deg.
#   Every turn landed at ~48% of the request, so the earlier 3.45 was ~2x
#   too big: those calib bursts rotated 56-72 deg, near the arena's 180 deg
#   symmetry, where the scan matcher can alias. Small turns cannot.   # measured; recheck with /api/calib_turn if the IMU is reflashed
#   Trimmed 1.70 -> 1.60 after a 4x+90 closing test measured against one
#   latched scan reference (/api/scan_ref): cumulative 84/174/260/346, so a
#   full revolution fell 14 deg short and 90s implied 1.63 while 45s implied
#   1.55. Measure a SEQUENCE against one reference, not one big turn: ending
#   near the start leaves almost no translation to bias the match, which is
#   why that reading's residual is 170mm against ~280mm for a single 90.
#   Re-trimmed 1.60 -> 1.73 once the v3 equal-rate turn controller was in.
#   Across 5 turns the LiDAR:IMU ratio was a steady 1.05-1.10 (mean 1.083),
#   i.e. it physically overshot even while the IMU thought it stopped short.
#   Only worth trimming with a repeatable controller underneath - the older
#   coast-and-guess turn had too much spread to see an 8% bias at all.
YAW_MEAS_SIGN = -1     # raw yaw runs opposite to physical rotation    # reverse this much when the front guard trips
FINE_FORWARD_POWER = 18
FINE_BACKWARD_POWER = -18
TURN_SIGN = -1     # PHASE5: flipped — new chassis turns opposite
FACE_TOL_DEG = 8
DRIVE_ANGLE_TOL_DEG = 17
MISSION_TIMEOUT_S = 55

# B4 safety/odometry tuning
SLOW_APPROACH_RAW = 390
CRITICAL_FRONT_RAW = 285
REPLAN_EVERY_S = 0.75
BACKWARD_HOME_ANGLE_DEG = 105
AUTO_COOLDOWN_S = 18

# Pump disabled until MOSFET/pump output is separately verified.
SPRAY_ENABLED = True
SPRAY_SECONDS = 5

# Pump/MOSFET on Yahboom PWM Servo 1 signal pin.
# If pump is reversed, swap ON/OFF angles.
SPRAY_SERVO_ID = 1
SPRAY_ON_ANGLE = 180
SPRAY_OFF_ANGLE = 0

# Always-face target mode.
# When ROBOT ON and no mission is running:
# - if ALERT2 and M2 locked, face M2
# - otherwise face M1 when M1 is locked
FACE_HOLD_ENABLED = False  # PHASE5: off during testing
FACE_HOLD_TOL_DEG = 6
FACE_HOLD_INTERVAL_S = 0.12
FACE_HOLD_MIN_DIST = TARGET_STOP_RAW + 80


CRC8 = [
0x00,0x4d,0x9a,0xd7,0x79,0x34,0xe3,0xae,0xf2,0xbf,0x68,0x25,0x8b,0xc6,0x11,0x5c,
0xa9,0xe4,0x33,0x7e,0xd0,0x9d,0x4a,0x07,0x5b,0x16,0xc1,0x8c,0x22,0x6f,0xb8,0xf5,
0x1f,0x52,0x85,0xc8,0x66,0x2b,0xfc,0xb1,0xed,0xa0,0x77,0x3a,0x94,0xd9,0x0e,0x43,
0xb6,0xfb,0x2c,0x61,0xcf,0x82,0x55,0x18,0x44,0x09,0xde,0x93,0x3d,0x70,0xa7,0xea,
0x3e,0x73,0xa4,0xe9,0x47,0x0a,0xdd,0x90,0xcc,0x81,0x56,0x1b,0xb5,0xf8,0x2f,0x62,
0x97,0xda,0x0d,0x40,0xee,0xa3,0x74,0x39,0x65,0x28,0xff,0xb2,0x1c,0x51,0x86,0xcb,
0x21,0x6c,0xbb,0xf6,0x58,0x15,0xc2,0x8f,0xd3,0x9e,0x49,0x04,0xaa,0xe7,0x30,0x7d,
0x88,0xc5,0x12,0x5f,0xf1,0xbc,0x6b,0x26,0x7a,0x37,0xe0,0xad,0x03,0x4e,0x99,0xd4,
0x7c,0x31,0xe6,0xab,0x05,0x48,0x9f,0xd2,0x8e,0xc3,0x14,0x59,0xf7,0xba,0x6d,0x20,
0xd5,0x98,0x4f,0x02,0xac,0xe1,0x36,0x7b,0x27,0x6a,0xbd,0xf0,0x5e,0x13,0xc4,0x89,
0x63,0x2e,0xf9,0xb4,0x1a,0x57,0x80,0xcd,0x91,0xdc,0x0b,0x46,0xe8,0xa5,0x72,0x3f,
0xca,0x87,0x50,0x1d,0xb3,0xfe,0x29,0x64,0x38,0x75,0xa2,0xef,0x41,0x0c,0xdb,0x96,
0x42,0x0f,0xd8,0x95,0x3b,0x76,0xa1,0xec,0xb0,0xfd,0x2a,0x67,0xc9,0x84,0x53,0x1e,
0xeb,0xa6,0x71,0x3c,0x92,0xdf,0x08,0x45,0x19,0x54,0x83,0xce,0x60,0x2d,0xfa,0xb7,
0x5d,0x10,0xc7,0x8a,0x24,0x69,0xbe,0xf3,0xaf,0xe2,0x35,0x78,0xd6,0x9b,0x4c,0x01,
0xf4,0xb9,0x6e,0x23,0x8d,0xc0,0x17,0x5a,0x06,0x4b,0x9c,0xd1,0x7f,0x32,0xe5,0xa8
]


def crc8(data):
    c = 0
    for b in data:
        c = CRC8[(c ^ b) & 0xFF]
    return c


lock = threading.Lock()
work_scan = [None] * 360
disp_scan = [None] * 360
last_sa = -1.0
frame_count = 0
last_hz_t = time.time()
raw_bytes = 0
last_bps_t = time.time()

S = {
    "status": "BOOT",
    "raw_bps": 0,
    "headers": 0,
    "ok": 0,
    "bad": 0,
    "scan_hz": 0,
    "points": 0,
    "front_raw": 0,
    "front_gap": 0,
    "ui_scan": [],
    "markers": {"m1": None, "m2": None, "home": None},
    "obstacles": [],   # PHASE5 KEEPOUT ZONES: list of {x, y, r_mm} user-placed obstacle disks (Nav2 KeepoutFilter pattern)

    "route_path": [],
    "blocked_points": [],
    "route_msg": "No route yet.",
    "events": []
}

ESP = {
    "n1_online": False,
    "n2_online": False,
    "alert1": False,
    "alert2": False,
    "last_line": "",
    "last_alert": "",
    "last_update": 0,
    "age_s": 999
}

MISSION = {
    "state": "IDLE",
    "target": "NONE",
    "message": "Ready.",
    "last_error": "",
    "moved_mm": 0,
    "started_at": 0,
    "finished_at": 0
}

robot_enabled = True
auto_enabled = False  # SAFETY (claude): was True; auto_loop could start a mission unattended
mission_active = False
stop_requested = False
auto_cooldown_until = 0


LOG_FILE = "/home/ubuntu/fpms_mission.log"
LOG_MAX_BYTES = 2 * 1024 * 1024      # rotate; this Pi has filled its disk before


def _log_write(line):
    """Append to the persistent log, rotating once it gets large."""
    try:
        if os.path.exists(LOG_FILE) and os.path.getsize(LOG_FILE) > LOG_MAX_BYTES:
            try:
                os.replace(LOG_FILE, LOG_FILE + ".1")
            except Exception:
                pass
        with open(LOG_FILE, "a") as _lf:
            _lf.write(line)
    except Exception:
        pass


def log_mark(tag, extra=""):
    """A banner carrying pose and battery - the first thing you want to know
    when a run stops is where it was and how much power it had."""
    try:
        with _odom_lock:
            x, y, th = _p5_odom["x"], _p5_odom["y"], _p5_odom["theta"]
        hd = ((math.degrees(th) + 180.0) % 360.0) - 180.0
        bv = S.get("battery_v") or 0.0
    except Exception:
        x = y = hd = bv = 0.0
    _log_write("\n===== %s | %s | pose (%.0f,%.0f) hdg %+.0f | batt %.1fV | %s\n"
               % (tag, time.strftime("%Y-%m-%d %H:%M:%S"), x, y, hd, bv, extra))


def event(msg, typ="i"):
    _log_write("[%s][%s] %s\n"
               % (time.strftime("%Y-%m-%d %H:%M:%S"), typ, msg))
    print(f"[{typ}] {msg}", flush=True)
    with lock:
        S["events"].append({"t": time.strftime("%H:%M:%S"), "msg": msg, "typ": typ})
        S["events"] = S["events"][-12:]
        MISSION["message"] = msg


def deg_xy(deg, dist):
    a = math.radians(deg)
    return math.sin(a) * dist, math.cos(a) * dist


def xy_deg_dist(x, y):
    return (math.degrees(math.atan2(x, y)) + 360.0) % 360.0, math.hypot(x, y)


def signed_angle(a):
    return (float(a) + 180.0) % 360.0 - 180.0


def angle_gap(a, b):
    return abs((float(a) - float(b) + 180.0) % 360.0 - 180.0)


def in_world(x, y):
    return WORLD_X_MIN <= x <= WORLD_X_MAX and WORLD_Y_MIN <= y <= WORLD_Y_MAX


# =====================
# D500 LiDAR
# =====================
def parse_d500(pkt):
    global last_sa, frame_count, last_hz_t
    sa_raw = struct.unpack_from("<H", pkt, 4)[0]
    ea_raw = struct.unpack_from("<H", pkt, 42)[0]
    diff = ea_raw - sa_raw if sa_raw <= ea_raw else 36000 + ea_raw - sa_raw
    step = diff / 11.0
    sa = sa_raw / 100.0

    with lock:
        if last_sa > 270 and sa < 90:
            disp_scan[:] = work_scan[:]
            for i in range(360):
                work_scan[i] = None
            frame_count += 1
            now = time.time()
            if now - last_hz_t >= 1:
                S["scan_hz"] = round(frame_count / (now - last_hz_t), 1)
                frame_count = 0
                last_hz_t = now

        last_sa = sa

        for i in range(12):
            off = 6 + i * 3
            d = struct.unpack_from("<H", pkt, off)[0]
            inten = pkt[off + 2]
            if 0 < d <= MAX_LIDAR_MM:
                deg = int(((sa_raw + step * i) % 36000) / 100.0) % 360
                work_scan[deg] = [int(d), int(inten)]


def lidar_loop():
    global raw_bytes, last_bps_t
    while True:
        try:
            ser = serial.Serial(D500_PORT, D500_BAUD, timeout=0.25)
            event("D500 opened", "k")
            with lock:
                S["status"] = "D500 OPEN"
            while True:
                b = ser.read(1)
                if b:
                    raw_bytes += 1
                now = time.time()
                if now - last_bps_t >= 1:
                    with lock:
                        S["raw_bps"] = raw_bytes
                    raw_bytes = 0
                    last_bps_t = now
                if not b or b[0] != 0x54:
                    continue
                b2 = ser.read(1)
                if b2:
                    raw_bytes += 1
                if not b2 or b2[0] != 0x2C:
                    continue
                rest = ser.read(45)
                raw_bytes += len(rest)
                if len(rest) != 45:
                    continue
                pkt = bytes([0x54, 0x2C]) + rest
                with lock:
                    S["headers"] += 1
                if crc8(pkt[:46]) != pkt[46]:
                    with lock:
                        S["bad"] += 1
                        S["status"] = "BAD CRC"
                    continue
                parse_d500(pkt)
                with lock:
                    S["ok"] += 1
                    S["status"] = "D500 LIVE"
        except Exception as e:
            event("LiDAR error: " + str(e), "e")
            with lock:
                S["status"] = "LIDAR ERROR"
            time.sleep(2)


def scan_points(all_points=True):
    """Return LiDAR returns that lie INSIDE the arena.

    Coordinates returned are still ROBOT-RELATIVE (x lateral, y forward) so every
    existing caller is unchanged, but SELECTION now happens in the arena frame:
    each return is transformed by the live odom pose and tested against the arena
    rectangle. Each point also carries wx/wy (arena frame) so downstream code does
    not have to redo the transform.
    """
    with lock:
        sc = list(disp_scan)
    with _odom_lock:
        rx0, ry0, rt0 = _p5_odom["x"], _p5_odom["y"], _p5_odom["theta"]
    ct = math.cos(rt0)
    st = math.sin(rt0)
    pts = []
    for deg, v in enumerate(sc):
        if not v:
            continue
        d, inten = v
        if d <= SELF_FILTER_MM:
            continue
        x, y = deg_xy(deg, d)
        # same transform auto-obstacle detection already used
        wx = rx0 + x * ct + y * st
        wy = ry0 - x * st + y * ct
        if not (ARENA_X_MIN - ARENA_PAD_MM <= wx <= ARENA_X_MAX + ARENA_PAD_MM):
            continue
        if not (ARENA_Y_MIN - ARENA_PAD_MM <= wy <= ARENA_Y_MAX + ARENA_PAD_MM):
            continue
        pts.append({"deg": deg, "d": d, "i": inten,
                    "x": round(x, 1), "y": round(y, 1),
                    "wx": round(wx, 1), "wy": round(wy, 1)})
    if all_points or len(pts) <= UI_POINT_LIMIT:
        return pts
    pts.sort(key=lambda p: p["deg"])
    step = len(pts) / UI_POINT_LIMIT
    out, idx = [], 0.0
    while int(idx) < len(pts) and len(out) < UI_POINT_LIMIT:
        out.append(pts[int(idx)])
        idx += step
    return out


def nearest_point(x, y, pts, max_mm):
    best, bd = None, max_mm
    for p in pts:
        e = math.hypot(p["x"] - x, p["y"] - y)
        if e < bd:
            best, bd = p, e
    return best


def find_relock_point(marker, pts):
    if not marker:
        return None
    best = nearest_point(marker["x"], marker["y"], pts, MARKER_RELOCK_MM)
    if best:
        return best
    best_score = 1e9
    best_p = None
    for p in pts:
        da = angle_gap(p["deg"], marker["angle"])
        dd = abs(p["d"] - marker["dist"])
        if da <= MARKER_ANGLE_RELOCK_DEG and dd <= MARKER_DIST_RELOCK_MM:
            score = da * 18 + dd
            if score < best_score:
                best_score = score
                best_p = p
    return best_p


def make_cluster(seed, pts):
    members = []
    for p in pts:
        if angle_gap(p["deg"], seed["deg"]) <= CLUSTER_ANGLE_DEG and abs(p["d"] - seed["d"]) <= CLUSTER_DIST_MM:
            if math.hypot(p["x"] - seed["x"], p["y"] - seed["y"]) <= CLUSTER_RADIUS_MM:
                members.append(p)
    if not members:
        members = [seed]
    cx = sum(p["x"] for p in members) / len(members)
    cy = sum(p["y"] for p in members) / len(members)
    a, d = xy_deg_dist(cx, cy)
    return {
        "locked": True,
        "lost_count": 0,
        "x": round(cx, 1),
        "y": round(cy, 1),
        "angle": round(a, 1),
        "dist": round(d, 1),
        "front_gap": round(d - LIDAR_TO_FRONT, 1),
        "points": len(members),
        "last_seen": time.time()
    }


# =====================
# ESP-NOW receiver over serial
# =====================
def esp_line(line):
    now = time.time()
    with lock:
        ESP["last_line"] = line
        ESP["last_update"] = now
        if line.startswith("ALERT1"):
            ESP["alert1"] = True; ESP["n1_online"] = True; ESP["last_alert"] = "ALERT1"
        elif line.startswith("CLEAR1"):
            ESP["alert1"] = False; ESP["n1_online"] = True; ESP["last_alert"] = "CLEAR1"
        elif line.startswith("ALERT2"):
            ESP["alert2"] = True; ESP["n2_online"] = True; ESP["last_alert"] = "ALERT2"
        elif line.startswith("CLEAR2"):
            ESP["alert2"] = False; ESP["n2_online"] = True; ESP["last_alert"] = "CLEAR2"
        elif line.startswith("STATUS:"):
            for part in line.split(":"):
                if part == "N1=ONLINE": ESP["n1_online"] = True
                elif part == "N1=OFFLINE": ESP["n1_online"] = False
                elif part == "N2=ONLINE": ESP["n2_online"] = True
                elif part == "N2=OFFLINE": ESP["n2_online"] = False
                elif part == "A1=1": ESP["alert1"] = True
                elif part == "A1=0": ESP["alert1"] = False
                elif part == "A2=1": ESP["alert2"] = True
                elif part == "A2=0": ESP["alert2"] = False
    # LED: red if alert and not in mission, white if all clear and idle
    try:
        if not mission_active:
            if ESP["alert1"] or ESP["alert2"]:
                set_led("alert")
            else:
                set_led("idle")
    except:
        pass


def esp_loop():
    global _esp_loop_serial
    import os
    if not os.path.exists(ESP_PORT):
        event("ESP not attached — skipping", "w")
        with lock:
            ESP["last_line"] = "DISABLED"
            ESP["n1_online"] = False
            ESP["n2_online"] = False
        return
    while True:
        try:
            ser = serial.Serial(ESP_PORT, ESP_BAUD, timeout=1)
            _esp_loop_serial = ser
            time.sleep(2)
            event("ESP receiver opened", "k")
            while True:
                line = ser.readline().decode("utf-8", "ignore").strip()
                if line:
                    esp_line(line)
        except Exception as e:
            with lock:
                ESP["last_line"] = "ESP_ERROR: " + str(e)
                ESP["last_update"] = time.time()
                ESP["n1_online"] = False
                ESP["n2_online"] = False
            time.sleep(5)


# =====================
# Planner/costmap
# =====================
def xy_cell(x, y):
    c = int(round((x - WORLD_X_MIN) / GRID_RES))
    r = int(round((y - WORLD_Y_MIN) / GRID_RES))
    return c, r


def cell_xy(c, r):
    return c * GRID_RES + WORLD_X_MIN, r * GRID_RES + WORLD_Y_MIN


def grid_size():
    return int(WORLD_W / GRID_RES) + 1, int(WORLD_H / GRID_RES) + 1


def point_segment_dist(px, py, ax, ay, bx, by):
    vx, vy = bx - ax, by - ay
    wx, wy = px - ax, py - ay
    denom = vx * vx + vy * vy
    if denom < 1e-9:
        return math.hypot(px - ax, py - ay)
    t = max(0, min(1, (wx * vx + wy * vy) / denom))
    cx, cy = ax + t * vx, ay + t * vy
    return math.hypot(px - cx, py - cy)


def planning_obstacles(pts, target_marker=None):
    """PHASE5: Nav2-style self-filter using a CIRCLE around robot center
    + KEEPOUT ZONES (user-placed obstacle markers, injected as virtual LiDAR
    points). Real Nav2 calls these the KeepoutFilter — manually marked no-go
    disks added on top of LiDAR-detected obstacles. Solves the 'lidar sees
    obstacle but planner routes through it anyway' problem by FORCING those
    cells into the costmap."""
    obs = []
    P5_ROBOT_FOOTPRINT_MM = 140   # circle radius around robot center (new chassis is ~280mm wide)
    P5_TARGET_EXCLUDE_MM  = 220   # tighter than B6's 260; we want to see obstacles closer to target
    fp_sq = P5_ROBOT_FOOTPRINT_MM * P5_ROBOT_FOOTPRINT_MM
    # Transform robot-relative points to world frame for arena clipping
    import math as _pom
    with _odom_lock:
        _prx, _pry, _prt = _p5_odom["x"], _p5_odom["y"], _p5_odom["theta"]
    for p in pts:
        x, y = p["x"], p["y"]
        # Single-circle self-filter (Nav2 pattern)
        if x*x + y*y < fp_sq:
            continue
        # Clip: ignore points outside arena (they are room clutter)
        wx = _prx + x * _pom.cos(_prt) + y * _pom.sin(_prt)
        wy = _pry - x * _pom.sin(_prt) + y * _pom.cos(_prt)
        if (wx < ARENA_X_MIN - 20 or wx > ARENA_X_MAX + 20 or
                wy < ARENA_Y_MIN - 20 or wy > ARENA_Y_MAX + 20):
            continue
        # Don't let obstacle inflation block the target itself
        if target_marker:
            dx = x - target_marker["x"]
            dy = y - target_marker["y"]
            if dx*dx + dy*dy < P5_TARGET_EXCLUDE_MM * P5_TARGET_EXCLUDE_MM:
                continue
        obs.append(p)
    # === Inject user-placed keepout zones as virtual obstacle points (Nav2 KeepoutFilter) ===
    # Each keepout is a disk of radius r. We sample its boundary as virtual
    # LiDAR returns so the A* planner sees them as solid obstacles.
    with lock:
        keepouts = list(S.get("obstacles", []))
    import math as _m
    # Transform keepout world coords to robot-relative
    with _odom_lock:
        _krx, _kry, _krt = _p5_odom["x"], _p5_odom["y"], _p5_odom["theta"]
    for ko in keepouts:
        # World coordinates of keepout center
        kwx = ko.get("x", ko.get("wx", 0))
        kwy = ko.get("y", ko.get("wy", 0))
        kr = ko.get("r", 150)
        event(f"KEEPOUT world=({kwx:.0f},{kwy:.0f}) r={kr} robot=({_krx:.0f},{_kry:.0f}) theta={_krt:.2f}", "i")
        # Fill disk in world frame, transform each point to robot-relative
        step = 60
        for ddx in range(-int(kr), int(kr) + 1, step):
            for ddy in range(-int(kr), int(kr) + 1, step):
                if ddx*ddx + ddy*ddy <= kr*kr:
                    wx, wy = kwx + ddx, kwy + ddy
                    # World to robot-relative
                    dwx = wx - _krx
                    dwy = wy - _kry
                    rx = dwx * _m.cos(-_krt) - dwy * _m.sin(-_krt)
                    ry = dwx * _m.sin(-_krt) + dwy * _m.cos(-_krt)
                    obs.append({"x": rx, "y": ry, "d": _m.hypot(rx, ry),
                                "deg": 0, "i": 0, "keepout": True})
    return obs


def build_costmap(obs):
    cols, rows = grid_size()
    occ = [[False] * cols for _ in range(rows)]
    rad = int(math.ceil(ROUTE_RADIUS / GRID_RES))
    for p in obs:
        c0, r0 = xy_cell(p["x"], p["y"])
        for dr in range(-rad, rad + 1):
            rr = r0 + dr
            if rr < 0 or rr >= rows:
                continue
            for dc in range(-rad, rad + 1):
                cc = c0 + dc
                if cc < 0 or cc >= cols:
                    continue
                if math.hypot(dc * GRID_RES, dr * GRID_RES) <= ROUTE_RADIUS:
                    occ[rr][cc] = True
    # Block cells outside arena (robot-relative arena bounds)
    import math as _bcm
    with _odom_lock:
        _bx, _by, _bt = _p5_odom["x"], _p5_odom["y"], _p5_odom["theta"]
    for r in range(rows):
        for c in range(cols):
            # Cell to robot-relative mm
            rx = c * GRID_RES + WORLD_X_MIN
            ry = r * GRID_RES + WORLD_Y_MIN
            # Robot-relative to world
            wx = _bx + rx * _bcm.cos(_bt) + ry * _bcm.sin(_bt)
            wy = _by - rx * _bcm.sin(_bt) + ry * _bcm.cos(_bt)
            # Block if outside arena
            if (wx < ARENA_X_MIN or wx > ARENA_X_MAX or
                    wy < ARENA_Y_MIN or wy > ARENA_Y_MAX):
                occ[r][c] = True
    sc, sr = xy_cell(0, 0)
    clear = int(math.ceil(START_CLEAR_RADIUS / GRID_RES))
    for dr in range(-clear, clear + 1):
        for dc in range(-clear, clear + 1):
            rr, cc = sr + dr, sc + dc
            if 0 <= rr < rows and 0 <= cc < cols and math.hypot(dc * GRID_RES, dr * GRID_RES) <= START_CLEAR_RADIUS:
                occ[rr][cc] = False
    return occ


def nearest_free(occ, cell, max_rad=8):
    cols, rows = grid_size()
    c0, r0 = cell
    if 0 <= c0 < cols and 0 <= r0 < rows and not occ[r0][c0]:
        return cell
    for rad in range(1, max_rad + 1):
        for dr in range(-rad, rad + 1):
            for dc in range(-rad, rad + 1):
                if abs(dc) != rad and abs(dr) != rad:
                    continue
                c, r = c0 + dc, r0 + dr
                if 0 <= c < cols and 0 <= r < rows and not occ[r][c]:
                    return c, r
    return None


def astar(occ, start_xy, goal_xy):
    cols, rows = grid_size()
    # radius in CELLS, so express it in mm and convert - otherwise changing
    # GRID_RES silently changes how far we will look for a reachable goal
    _nf = int(math.ceil(NEAREST_FREE_MM / GRID_RES))
    start = nearest_free(occ, xy_cell(*start_xy), _nf)
    goal = nearest_free(occ, xy_cell(*goal_xy), _nf)
    if not start or not goal:
        return None
    def h(a, b): return math.hypot(a[0] - b[0], a[1] - b[1])
    q = [(h(start, goal), 0, start)]
    came = {}
    gscore = {start: 0}
    closed = set()
    moves = [(-1,0),(1,0),(0,-1),(0,1),(-1,-1),(-1,1),(1,-1),(1,1)]
    while q:
        _, g, cur = heapq.heappop(q)
        if cur in closed:
            continue
        closed.add(cur)
        if cur == goal:
            path = [cur]
            while cur in came:
                cur = came[cur]
                path.append(cur)
            path.reverse()
            return [cell_xy(c, r) for c, r in path]
        for dc, dr in moves:
            nb = (cur[0] + dc, cur[1] + dr)
            c, r = nb
            if c < 0 or c >= cols or r < 0 or r >= rows or occ[r][c]:
                continue
            # No diagonal corner-cutting: a diagonal step between two blocked
            # cells is geometrically impossible for a body with width.
            if dc and dr:
                if occ[cur[1]][cur[0] + dc] or occ[cur[1] + dr][cur[0]]:
                    continue
            ng = g + (math.sqrt(2) if dc and dr else 1)
            if ng < gscore.get(nb, 1e18):
                gscore[nb] = ng
                came[nb] = cur
                heapq.heappush(q, (ng + h(nb, goal), ng, nb))
    return None


def route_goal(marker):
    d = math.hypot(marker["x"], marker["y"])
    if d <= TARGET_STOP_RAW + 20:
        return 0, 0
    scale = (d - TARGET_STOP_RAW) / d
    return marker["x"] * scale, marker["y"] * scale


def simplify_path(pts, epsilon=150):
    """Douglas-Peucker: remove redundant waypoints. 15 pts → 3-4 key turns."""
    import math as _spm
    if len(pts) <= 2: return pts
    def _gx(p): return p["x"] if isinstance(p,dict) else p[0]
    def _gy(p): return p["y"] if isinstance(p,dict) else p[1]
    s,e = pts[0],pts[-1]
    dx,dy = _gx(e)-_gx(s),_gy(e)-_gy(s)
    ll = _spm.hypot(dx,dy)
    mx_d,mx_i = 0,0
    for i in range(1,len(pts)-1):
        if ll<1:
            d=_spm.hypot(_gx(pts[i])-_gx(s),_gy(pts[i])-_gy(s))
        else:
            d=abs(dx*(_gy(s)-_gy(pts[i]))-(_gx(s)-_gx(pts[i]))*dy)/ll
        if d>mx_d: mx_d=d; mx_i=i
    if mx_d>epsilon:
        left=simplify_path(pts[:mx_i+1],epsilon)
        right=simplify_path(pts[mx_i:],epsilon)
        return left[:-1]+right
    else:
        return [s,e]

def seg_free(occ, a, b):
    """True if the straight segment a->b stays out of every occupied cell."""
    cols, rows = grid_size()
    ax, ay = a
    bx, by = b
    dist = math.hypot(bx - ax, by - ay)
    n = max(2, int(dist / (GRID_RES * 0.5)) + 1)
    for i in range(n + 1):
        t = i / float(n)
        c, r = xy_cell(ax + (bx - ax) * t, ay + (by - ay) * t)
        if c < 0 or c >= cols or r < 0 or r >= rows:
            return False
        if occ[r][c]:
            return False
    return True


def shortcut_path(raw, occ):
    """Greedy string-pulling: from each waypoint, jump as far along the raw A*
    path as possible while the straight segment stays collision-free.

    Replaces simplify_path()'s Douglas-Peucker, which is purely geometric and
    NEVER re-checked the costmap - so it could collapse a safe A* path into a
    shortcut straight through an inflated obstacle. A* returned a safe path and
    the rover then drove an unsafe simplification of it. This is guaranteed
    collision-free by construction and usually yields fewer waypoints too.
    """
    if len(raw) <= 2:
        return list(raw)
    out = [raw[0]]
    i = 0
    while i < len(raw) - 1:
        j = len(raw) - 1
        while j > i + 1 and not seg_free(occ, raw[i], raw[j]):
            j -= 1
        out.append(raw[j])
        i = j
    return out


def plan_route(target):
    pts = scan_points(True)
    m = marker_copy(target)
    if not m or not m.get("locked"):
        return {"ok": False, "msg": f"{target.upper()} not locked", "path": [], "blocked": []}
    goal = route_goal(m)
    obs = planning_obstacles(pts, m)
    blocked = []
    for p in obs:
        if point_segment_dist(p["x"], p["y"], 0, 0, goal[0], goal[1]) <= ROUTE_RADIUS:
            blocked.append({"x": p["x"], "y": p["y"]})
            if len(blocked) >= 40:
                break
    event(f"PLAN {target}: goal=({goal[0]:.0f},{goal[1]:.0f}) obs={len(obs)} blocked={len(blocked)} keepouts={len(list(S.get('obstacles',[])))}", "i")
    if not blocked:
        path = [(0, 0), goal]
        msg = "STRAIGHT CLEAR"
        event(f"PLAN {target}: STRAIGHT — no blocked points found", "w")
    else:
        occ = build_costmap(obs)
        raw = astar(occ, (0, 0), goal)
        if not raw:
            return {"ok": False, "msg": "BLOCKED: no safe A* route", "path": [], "blocked": blocked}
        path = shortcut_path(raw, occ)
        if path[-1] != raw[-1]:
            path.append(raw[-1])
        msg = "REROUTE PLANNED"
    js_path = [{"x": round(x,1), "y": round(y,1)} for x,y in path]
    with lock:
        S["route_path"] = js_path
        S["blocked_points"] = blocked
        S["route_msg"] = f"{msg}: {len(js_path)} waypoint(s), corridor {int(ROUTE_RADIUS*2)}mm"
    return {"ok": True, "msg": S["route_msg"], "path": js_path, "blocked": blocked}


# =====================
# Metrics/tracking loop
# =====================
_active_markers = set()  # during mission, only track these markers


# =====================
# BIRD-EYE: Continuous odometry (replicates ROS2 base_node_x1)
# Runs from startup. Integrates get_motion_data() into world-frame position.
# Same math as Yahboom base_node_x1.cpp: heading += angular*dt, x += vx*cos(h)*dt, y += vx*sin(h)*dt
# =====================
_odom_bot = None
_odom_lock = threading.Lock()

def _odom_get_bot():
    global _odom_bot
    if _odom_bot is None:
        try:
            from Rosmaster_Lib import Rosmaster
            _odom_bot = Rosmaster(com=YAHBOOM_PORT)
            _odom_bot.create_receive_threading()
            event("ODOM: Rosmaster opened for continuous tracking", "k")
            time.sleep(0.3)
            try:
                _odom_bot.set_colorful_lamps(0xFF, 255, 255, 255)  # idle white on boot
                _led_state = "idle"
            except: pass
        except Exception as e:
            event(f"ODOM: cannot open Rosmaster: {e}", "e")
            _odom_bot = None
    return _odom_bot

def odom_loop():
    """Continuous odometry integration - runs forever from startup.
    Replicates ROS2 base_node_x1.cpp odometry math."""
    import math
    HZ = 20
    last_t = time.time()
    _yaw_prev = None          # previous fused-yaw sample, for delta integration
    _yaw_bad = 0              # consecutive failed yaw reads
    # Wait for Rosmaster to be available
    time.sleep(3.0)
    while True:
        try:
            bot = _odom_get_bot()
            if bot is None:
                time.sleep(1.0)
                continue
            # Use gyro for heading (works even when robot is moved by hand)
            # Use get_motion_data for forward velocity (encoder-based)
            try:
                gz = bot.get_gyroscope_data()
                gyro_z = float(gz[2]) if gz else 0.0
            except:
                gyro_z = 0.0
            # Heading comes from the board's ABSOLUTE fused yaw, not the gyro
            # rate: that rate under-reads ~4x, so theta advanced ~8deg for a real
            # 31deg turn. theta feeds scan_points()'s arena transform, the x/y
            # dead-reckoning and marker bearings, so a wrong theta silently puts
            # every obstacle in the wrong place the moment the rover turns.
            # Verified against LiDAR scan-matching: 30deg asked -> 31deg real.
            _yaw_now = None
            try:
                _att = bot.get_imu_attitude_data()
                if _att and len(_att) >= 3:
                    _yaw_now = float(_att[2])
            except:
                _yaw_now = None
            try:
                vx, vy, ang = bot.get_motion_data()
                vx_mm = float(vx) * 1000.0
            except:
                vx_mm = 0.0
            now = time.time()
            dt = now - last_t
            last_t = now
            if dt <= 0 or dt > 0.5:
                time.sleep(1.0 / HZ)
                continue
            # Integrate the DELTA (not the absolute yaw) so RESET ODOM still works.
            _dth = None
            if _yaw_now is not None:
                _yaw_bad = 0
                if _yaw_prev is None:
                    _yaw_prev = _yaw_now
                _d = _yaw_now - _yaw_prev
                while _d > 180.0: _d -= 360.0
                while _d < -180.0: _d += 360.0
                _yaw_prev = _yaw_now
                # a >45deg jump in one 50ms tick is a glitch, not a turn
                if abs(_d) <= 45.0:
                    _dth = math.radians(_d * YAW_SCALE * YAW_MEAS_SIGN)
            else:
                _yaw_bad += 1
                if _yaw_bad == 20:
                    event("ODOM: fused yaw unavailable - falling back to gyro rate", "w")
            with _odom_lock:
                if ODOM_INTEGRATE_THETA:
                    _p5_odom["theta"] += (_dth if _dth is not None else gyro_z * dt)
                _p5_odom["x"] += vx_mm * math.sin(_p5_odom["theta"]) * dt
                _p5_odom["y"] += vx_mm * math.cos(_p5_odom["theta"]) * dt
            try:
                _bv = bot.get_battery_voltage()
                with lock: S["battery_v"] = round(float(_bv), 1) if _bv else 0.0
            except: pass
        except Exception as e:
            pass  # silently retry - don't spam logs
        time.sleep(1.0 / HZ)

def metrics_loop():
    while True:
        pts_full = scan_points(True)
        pts_ui = scan_points(False)
        front = [p["d"] for p in pts_full if p["deg"] <= FRONT_DEG or p["deg"] >= 360 - FRONT_DEG]
        raw = min(front) if front else 0
        updates = {}
        with lock:
            markers_copy = dict(S["markers"])
        for name, m in markers_copy.items():
            if not m:
                continue
            # During missions, only track active target + home to prevent M2 jumping
            if _active_markers and name not in _active_markers:
                continue
            near = find_relock_point(m, pts_full)
            if near:
                updates[name] = make_cluster(near, pts_full)
            else:
                lost = dict(m)
                lost["lost_count"] = int(lost.get("lost_count", 0)) + 1
                if lost["lost_count"] > MARKER_LOST_LIMIT:
                    lost["locked"] = False
                updates[name] = lost
        # Auto-detect obstacles: LiDAR clusters not near M1/M2/HOME
        import math as _aom
        auto_obs = []
        with _odom_lock:
            _arx, _ary, _art = _p5_odom["x"], _p5_odom["y"], _p5_odom["theta"]
        for p in pts_full:
            # Transform to world frame
            rx, ry = p["x"], p["y"]
            wx = _arx + rx * _aom.cos(_art) + ry * _aom.sin(_art)
            wy = _ary - rx * _aom.sin(_art) + ry * _aom.cos(_art)
            # Skip if outside arena
            if (wx < ARENA_X_MIN or wx > ARENA_X_MAX or
                    wy < ARENA_Y_MIN or wy > ARENA_Y_MAX):
                continue
            # Skip if near any waypoint (M1, M2, HOME)
            near_wp = False
            for tc in TARGET_COORDS.values():
                if _aom.hypot(wx - tc["x"], wy - tc["y"]) < 150:
                    near_wp = True; break
            if near_wp:
                continue
            # Skip if near arena walls (within 30mm of edge). The old
            # literals were 570/1170 against a 650x1050 arena - neither
            # edge nor 30mm from one.
            if (wx < ARENA_X_MIN + 30 or wx > ARENA_X_MAX - 30 or
                    wy < ARENA_Y_MIN + 30 or wy > ARENA_Y_MAX - 30):
                continue
            auto_obs.append({"x": round(wx), "y": round(wy)})
        with lock:
            S["auto_obstacles"] = auto_obs[:30]
            S["points"] = len(pts_full)
            S["ui_scan"] = [[p["x"], p["y"], p["i"]] for p in pts_ui]
            S["front_raw"] = int(raw)
            S["front_gap"] = int(raw - LIDAR_TO_FRONT) if raw else 0
            for k, v in updates.items():
                S["markers"][k] = v
            ESP["age_s"] = round(time.time() - float(ESP.get("last_update", 0)), 1)
            if ESP["age_s"] > 8:
                ESP["n1_online"] = False
                ESP["n2_online"] = False
        time.sleep(UPDATE_S)


# =====================
# Motors/mission
# =====================
def marker_copy(name):
    # BIRD-EYE: Compute virtual marker from odom position to fixed target coordinates
    # This replaces LiDAR-detected markers with coordinate-based navigation
    import math as _mc
    if name in TARGET_COORDS:
        tc = TARGET_COORDS[name]
        with _odom_lock:
            rx, ry, rt = _p5_odom["x"], _p5_odom["y"], _p5_odom["theta"]
        # Vector from robot to target in world frame
        dx = tc["x"] - rx
        dy = tc["y"] - ry
        dist = _mc.hypot(dx, dy)
        # World angle to target
        world_angle = _mc.atan2(dx, dy)  # 0=north(+Y), positive=clockwise
        # Robot-relative angle (subtract robot heading)
        rel_angle = _mc.degrees(world_angle - rt) % 360.0
        # Robot-relative x,y (same convention as deg_xy: x=right, y=forward)
        rel_rad = _mc.radians(rel_angle)
        rel_x = dist * _mc.sin(rel_rad)
        rel_y = dist * _mc.cos(rel_rad)
        # Front gap = dist minus robot radius
        front_gap = max(0, dist - 200)
        return {
            "x": rel_x, "y": rel_y,
            "dist": dist, "angle": rel_angle, "front_gap": front_gap,
            "locked": True, "lost_count": 0, "points": 1
        }
    with lock:
        m = S["markers"].get(name)
        return dict(m) if m else None


TURN_PW_COARSE = 30
TURN_PW_FINE   = 26
TURN_HZ        = 20


def yaw_read(bot):
    """Board fused yaw in degrees, absolute. None if unavailable."""
    for _ in range(3):
        try:
            a = bot.get_imu_attitude_data()
            if a and len(a) >= 3:
                return float(a[2])
        except Exception:
            pass
        time.sleep(0.02)
    return None


def yaw_wrap(d):
    while d > 180.0: d -= 360.0
    while d < -180.0: d += 360.0
    return d



# Lives here, immediately above its only reader. It was deleted by a range
# cut that ran to the next def, and _apply_duty_bias is called by open_bot(),
# so every motor operation in the program raised NameError.
RIGHT_DUTY_BIAS = 0.0


def _apply_duty_bias(bot):
    """Add RIGHT_DUTY_BIAS to the right pair's magnitude on every set_motor.

    The right side is weaker, so a commanded in-place spin actually arcs.
    Measured encoder ratio left:right was 2.09 at power 30 but only 1.28 at
    power 40. A *gain* error would hold constant across power, so this is a
    DEADZONE offset: fitting effective ~ (pw - d) to both points gives
    dL ~ 22.7, dR ~ 26.5. Hence an ADDITIVE bias of ~4, not a multiplier --
    and it stays correct at every power, which a multiplier would not.

    Wrapped on the singleton bot rather than at the ~30 set_motor call sites:
    this file is append-only monkeypatched, so the winning definition of any
    given drive helper is easy to miss. This catches turns AND straight drive.
    M1,M2 = left; M3,M4 = right.
    """
    if bot is None or getattr(bot, "_fpms_biased", False):
        return bot
    orig = bot.set_motor

    def biased(m1, m2, m3, m4):
        b = RIGHT_DUTY_BIAS          # read live so /api/set_rbias can tune it
        if b:
            if m3:
                m3 = int(round(max(-100.0, min(100.0, m3 + math.copysign(b, m3)))))
            if m4:
                m4 = int(round(max(-100.0, min(100.0, m4 + math.copysign(b, m4)))))
        return orig(m1, m2, m3, m4)

    try:
        bot.set_motor = biased
        bot._fpms_biased = True
    except Exception as e:
        print("duty bias NOT applied: %s" % e)
    return bot


def open_bot():
    """Reuse the odom thread's persistent Rosmaster instance."""
    bot = _odom_get_bot()
    if bot:
        _apply_duty_bias(bot)
        try:
            bot.set_auto_report_state(True, False)
        except:
            pass
        time.sleep(0.3)
    return bot


def stop_bot(bot=None):
    try:
        if bot: bot.set_motor(0,0,0,0)
    except: pass
    # Do NOT close shared odom bot instance
    return
    try:
        if bot:
            bot.set_motor(0, 0, 0, 0)
        else:
            from Rosmaster_Lib import Rosmaster
            b = Rosmaster(com=YAHBOOM_PORT)
            b.set_motor(0, 0, 0, 0)
    except Exception:
        pass


def drive_forward(bot, fine=False):
    p = FINE_FORWARD_POWER if fine else FORWARD_POWER
    bot.set_motor(p, p, p, p)


def drive_backward(bot, fine=False):
    p = FINE_BACKWARD_POWER if fine else BACKWARD_POWER
    bot.set_motor(p, p, p, p)


def spin(bot, direction):
    direction = (1 if direction > 0 else -1) * TURN_SIGN
    if direction > 0:
        bot.set_motor(TURN_POWER, TURN_POWER, -TURN_POWER, -TURN_POWER)
    else:
        bot.set_motor(-TURN_POWER, -TURN_POWER, TURN_POWER, TURN_POWER)


def face_marker(bot, target, timeout=11):
    global stop_requested
    event(f"Facing {target.upper()}", "i")
    t0 = time.time()
    last_abs = 999
    reverse = 1
    while time.time() - t0 < timeout:
        if stop_requested:
            stop_bot(bot); return False
        m = marker_copy(target)
        if not m or not m.get("locked"):
            event(f"{target.upper()} lost while facing", "e"); stop_bot(bot); return False
        a = signed_angle(m["angle"])
        with lock:
            MISSION["message"] = f"Facing {target.upper()}: angle={a:.1f}°"
        if abs(a) <= FACE_TOL_DEG:
            stop_bot(bot); return True
        if abs(a) > last_abs + 9:
            reverse *= -1
        last_abs = abs(a)
        spin(bot, (1 if a > 0 else -1) * reverse)
        time.sleep(0.07)
    stop_bot(bot); event(f"Face timeout {target.upper()}", "e"); return False


def mini_obstacle_check(target):
    """
    B4 hard safety:
    If front raw is too close, stop even if the marker distance still looks okay.
    This prevents bumping the obstacle due to delay/momentum/cluster offset.
    """
    m = marker_copy(target)
    with lock:
        front = S["front_raw"]
    if not m:
        return False

    # If target is basically reached, this is okay.
    if float(m["dist"]) <= TARGET_STOP_RAW + 20:
        return False

    # Otherwise a close front hit is dangerous.
    if front and front <= CRITICAL_FRONT_RAW:
        return True

    return False


def desired_drive_mode(target, marker_angle):
    """
    Return 'forward' or 'backward'.
    For HOME, if it is behind us, use the 360 LiDAR and drive backward.
    This avoids a full 180 turn.
    """
    a = abs(signed_angle(marker_angle))
    if target == "home" and a >= BACKWARD_HOME_ANGLE_DEG:
        return "backward"
    return "forward"


def heading_error_for_mode(marker_angle, mode):
    """
    Forward wants marker at 0 degrees.
    Backward wants marker at 180/-180 degrees.
    """
    if mode == "backward":
        return signed_angle(marker_angle - 180.0)
    return signed_angle(marker_angle)


def face_marker_for_mode(bot, target, mode="forward", timeout=8):
    global stop_requested

    event(f"Facing {target.upper()} for {mode} drive", "i")
    t0 = time.time()
    last_abs = 999
    reverse = 1

    while time.time() - t0 < timeout:
        if stop_requested:
            stop_bot(bot)
            return False

        m = marker_copy(target)
        if not m or not m.get("locked"):
            event(f"{target.upper()} lost while facing", "e")
            stop_bot(bot)
            return False

        err = heading_error_for_mode(float(m["angle"]), mode)

        with lock:
            MISSION["message"] = f"Facing {target.upper()} {mode}: err={err:.1f}°"

        if abs(err) <= FACE_TOL_DEG:
            stop_bot(bot)
            return True

        # If the error is getting worse, reverse the spin direction.
        if abs(err) > last_abs + 8:
            reverse *= -1
        last_abs = abs(err)

        spin(bot, (1 if err > 0 else -1) * reverse)
        time.sleep(0.06)

    stop_bot(bot)
    event(f"Face timeout {target.upper()}", "e")
    return False


def drive_to_marker(bot, target, timeout=MISSION_TIMEOUT_S):
    """
    B4 LiDAR odometry drive:
    - Uses live marker distance as odometry: moved = start_dist - current_dist for forward.
    - For HOME behind robot, drives backward while keeping HOME at ~180 degrees.
    - Slows near target.
    - Stops on marker distance OR front emergency raw.
    - Replans visually while moving.
    """
    global stop_requested

    m0 = marker_copy(target)
    if not m0:
        return False

    start_dist = float(m0["dist"])
    mode = desired_drive_mode(target, float(m0["angle"]))

    if not face_marker_for_mode(bot, target, mode=mode, timeout=8):
        return False

    event(f"Driving {mode} to {target.upper()} until {TARGET_STOP_RAW}mm raw", "i")

    t0 = time.time()
    last_replan = 0

    while time.time() - t0 < timeout:
        if stop_requested:
            stop_bot(bot)
            return False

        m = marker_copy(target)
        if not m or not m.get("locked"):
            stop_bot(bot)
            event(f"{target.upper()} lost while driving", "e")
            return False

        dist = float(m["dist"])
        angle = float(m["angle"])
        err = heading_error_for_mode(angle, mode)

        # LiDAR odometry estimate.
        if mode == "forward":
            moved = max(0, start_dist - dist)
        else:
            moved = max(0, dist - start_dist)

        with lock:
            MISSION["moved_mm"] = round(moved, 1)
            MISSION["message"] = (
                f"{mode} to {target.upper()}: "
                f"dist={dist:.0f}mm moved={moved:.0f}mm err={err:.1f}°"
            )

        # Replan visual route while moving.
        if time.time() - last_replan >= REPLAN_EVERY_S:
            try:
                plan_route(target)
            except Exception:
                pass
            last_replan = time.time()

        # Stop rule: marker reached.
        if dist <= TARGET_STOP_RAW:
            stop_bot(bot)
            event(f"Reached {target.upper()} at marker dist={dist:.0f}mm", "k")
            return True

        # Stop rule: physical front too close.
        with lock:
            front = S["front_raw"]

        if mode == "forward" and front and front <= CRITICAL_FRONT_RAW:
            stop_bot(bot)
            event(f"Emergency front stop at raw={front}mm", "w")
            return True

        # If angle error grows, stop and re-face.
        if abs(err) > DRIVE_ANGLE_TOL_DEG:
            stop_bot(bot)
            if not face_marker_for_mode(bot, target, mode=mode, timeout=5):
                return False

        fine = dist <= SLOW_APPROACH_RAW

        if mode == "backward":
            drive_backward(bot, fine=fine)
        else:
            drive_forward(bot, fine=fine)

        time.sleep(0.055)

    stop_bot(bot)
    event(f"Drive timeout {target.upper()}", "e")
    return False



def pump_off(bot):
    return fpms_pump_off()


def pump_on(bot):
    return True
def spray_step(bot, ms=3000):
    """Spray via waterd, which owns the pump.

    This used to open ESP_PORT directly. That constant carries a stray
    "-port0" the real symlink does not have, so every spray raised
    FileNotFoundError, was caught, and the mission continued having sprayed
    nothing. Correcting the string is NOT the fix: that port is the ESP32-S3
    and fpms-waterd holds it open, so phase6 opening it too would put two
    processes on one serial link.

    waterd's HTTP API is the supported way in, and it is verified: a 6s spray
    moved the tank level 1691 -> 1563, ~21 counts/s, no fault.
    """
    if not SPRAY_ENABLED:
        event("Spray disabled", "w")
        return True
    import json as _js
    import urllib.request as _ur

    def _wd(path, method="GET", timeout=20):
        req = _ur.Request("http://127.0.0.1:8087" + path, method=method)
        with _ur.urlopen(req, timeout=timeout) as r:
            return _js.loads(r.read().decode())

    lvl0 = None
    try:
        st = _wd("/status")
        lvl0 = st.get("lvl")
        if st.get("fault"):
            event("SPRAY: water fault before spraying: %s" % st["fault"], "e")
            return False
    except Exception as e:
        event("SPRAY FAILED: waterd unreachable (%s)" % e, "e")
        return False
    try:
        _wd("/spray?ms=%d" % int(ms), method="POST")
        event("SENT SPRAY:%d VIA WATERD" % int(ms), "w")
    except Exception as e:
        event("SPRAY FAILED: %s" % e, "e")
        return False
    time.sleep(ms / 1000.0 + 3.0)
    try:
        st = _wd("/status")
        lvl1 = st.get("lvl")
        drop = (lvl0 - lvl1) if (lvl0 is not None and lvl1 is not None) else None
        if st.get("fault"):
            event("SPRAY: water fault after spraying: %s" % st["fault"], "e")
            return False
        event("SPRAY DONE: level %s -> %s (%s counts)" % (lvl0, lvl1, drop), "k")
    except Exception:
        event("SPRAY sent, but the level could not be read back", "w")
    return True



# World-frame dead-reckoning odometry (mm, radians)
# Updated by _p5_navdrive during missions.  x=right, y=forward, theta=heading(rad).
# Used ONLY for world-frame keepout zone tracking — not for navigation.



# Fixed target coordinates in mm (Tesla: known map, known destinations)
# DERIVED, never typed in - these are exactly fpms_missions.py's zone
# centres and ROVER_START, so the two stacks cannot drift apart:
#   ARENA 1000 x 1200, ZONE_FRAC 0.10 -> ZONE_MM 100,
#   MARGIN_FRAC 0.04 -> MARGIN_MM 40, ROVER_LEN_MM 235 -> START_BOX 235
#   zone-a (M1) bottom-left corner (40, 1060)  -> centre ( 90, 1110)
#   zone-b (M2) bottom-left corner (860, 1060) -> centre (910, 1110)
#   ROVER_START = (1000-40-117.5, 40+117.5)    -> (842.5, 157.5)
# The console draws this as "HOME 843,158".
TARGET_COORDS = {
    "m1":   {"x":  90.0, "y": 1110.0},
    "m2":   {"x": 880.0, "y": 1075.0},   # zone centre (910,1110) is NOT a legal
                                          # pose: 910+115 > 1000mm wall. Inside zone.
    "home": {"x": 842.5, "y": 157.5},
}
# Robot starts in the bottom-RIGHT start box, nose up the arena.
# theta 0 here means +Y ("up the arena"), which is the console's hdg 90.
_p5_odom = {"x": 842.5, "y": 157.5, "theta": 0.0}
# The joystick left odom thousands of mm outside the arena (y = -14792 on a
# 1200mm mat). Any plan computed from a pose like that is nonsense, and the
# planner would either refuse everything or route through walls. Clamp on
# load so a wild stored pose cannot poison the next run.
def _p5_odom_sane():
    with _odom_lock:
        x, y = _p5_odom["x"], _p5_odom["y"]
        if not (-500.0 <= x <= ARENA_X_MAX + 500.0) or \
           not (-500.0 <= y <= ARENA_Y_MAX + 500.0):
            _p5_odom.update({"x": TARGET_COORDS["home"]["x"],
                             "y": TARGET_COORDS["home"]["y"], "theta": 0.0})
            return False
    return True
def _p5_odom_reset():
    _p5_odom.update({"x": 842.5, "y": 157.5, "theta": 0.0})
def _p5_odom_update(turn_deg, drive_mm):
    import math
    _p5_odom["theta"] += math.radians(turn_deg)
    _p5_odom["x"] += drive_mm * math.sin(_p5_odom["theta"])
    _p5_odom["y"] += drive_mm * math.cos(_p5_odom["theta"])


_p5_retrace = []  # outbound (turn_deg, mm_driven) for return trip
# Heading (rad) the outbound legs finished at, BEFORE the dock squared the
# rover up. The retrace is only valid from that pose. A dict so it can be
# written from inside nested functions without a global declaration.
_p5_retrace_meta = {}


# ============================================================================
# TEACH AND REPEAT
# Drive by hand, record what the rover actually did, replay it, export it.
#
# Each button press is ONE bounded burst. The encoders are read either side of
# it, so every burst yields a left and a right wheel distance, and standard
# differential-drive odometry turns that into a pose change:
#     dtheta = (left_mm - right_mm) / TEACH_WHEELBASE_MM
#     ddist  = (left_mm + right_mm) / 2
#
# The SIGN of each wheel comes from the COMMAND, never the encoder - this rover
# has documented inverted encoder polarity and a sign error there would mirror
# the entire path silently. Heading comes from the wheel differential, not from
# odom (whose theta only advances on a LiDAR-measured turn, so it does not move
# while driving by hand) and not from the IMU (whose scale is wrong).
# ============================================================================
TEACH_DIR            = "/home/ubuntu/fpms_teach"
TEACH_WHEELBASE_MM   = 170.0     # the value the mission log has always quoted
TEACH_TKMM           = math.pi * 70.0 / 1320.0
TEACH_MAX_MS         = 900       # no single burst may run longer than this
TEACH_MAX_DUTY       = 70
TEACH_SETTLE_S       = 0.25      # let the wheels stop before reading encoders

# left pair sign, right pair sign. Matches _pulse(): a right/clockwise turn
# drives the LEFT pair forward and the RIGHT pair back.
TEACH_DIRS = {"fwd": (1, 1), "back": (-1, -1),
              "right": (1, -1), "left": (-1, 1)}

_teach = {"rec": False, "name": "", "steps": [], "t0": 0.0}


def _teach_enc(b):
    """Encoder read with retries - one dropped read must not spoil a burst."""
    for _ in range(3):
        try:
            e = b.get_motor_encoder()
            if e:
                return list(e)
        except Exception:
            pass
        time.sleep(0.02)
    return None


def teach_burst(direction, duty, ms):
    """One short bounded burst. Returns (step_or_None, message)."""
    sgn = TEACH_DIRS.get(direction)
    if sgn is None:
        return None, "bad direction"
    if mission_active:
        return None, "mission active - press STOP first"
    if not robot_enabled:
        return None, "ROBOT is OFF"
    b = open_bot()
    if b is None:
        return None, "cannot open motor board"
    sl, sr = sgn
    p = int(max(0, min(TEACH_MAX_DUTY, duty)))
    secs = max(0.05, min(TEACH_MAX_MS / 1000.0, ms / 1000.0))
    e0 = _teach_enc(b)
    try:
        b.set_motor(p * sl, p * sl, p * sr, p * sr)
        time.sleep(secs)
    finally:
        try:
            b.set_motor(0, 0, 0, 0)
        except Exception:
            pass
    time.sleep(TEACH_SETTLE_S)
    e1 = _teach_enc(b)
    if not e0 or not e1:
        return None, "encoder read failed"
    # magnitude from the encoders, direction from the command
    dl = (abs(e1[0] - e0[0]) + abs(e1[1] - e0[1])) / 2.0 * TEACH_TKMM * sl
    dr = (abs(e1[2] - e0[2]) + abs(e1[3] - e0[3])) / 2.0 * TEACH_TKMM * sr
    step = {"dir": direction, "duty": p, "ms": int(secs * 1000),
            "left_mm": round(dl, 2), "right_mm": round(dr, 2),
            "t": round(time.time() - (_teach["t0"] or time.time()), 2)}
    if _teach["rec"]:
        _teach["steps"].append(step)
    return step, "ok"


def teach_path(steps, start=None):
    """Integrate bursts into a pose path. Returns [{x,y,theta_deg}, ...]."""
    if start is None:
        start = (TARGET_COORDS["home"]["x"], TARGET_COORDS["home"]["y"], 0.0)
    x, y, th = float(start[0]), float(start[1]), math.radians(float(start[2]))
    out = [{"x": round(x, 1), "y": round(y, 1), "theta": round(math.degrees(th), 1)}]
    for s in steps:
        L = float(s.get("left_mm", 0.0))
        R = float(s.get("right_mm", 0.0))
        dth = (L - R) / TEACH_WHEELBASE_MM        # +ve = clockwise, matches theta
        dd = (L + R) / 2.0
        mid = th + dth / 2.0
        x += dd * math.sin(mid)
        y += dd * math.cos(mid)
        th += dth
        out.append({"x": round(x, 1), "y": round(y, 1),
                    "theta": round(math.degrees(th), 1)})
    return out


def teach_waypoints(path, min_mm=60.0):
    """Thin the path down to waypoints worth driving to."""
    wps = []
    last = None
    for p in path:
        if last is None or math.hypot(p["x"] - last["x"], p["y"] - last["y"]) >= min_mm:
            wps.append({"x": p["x"], "y": p["y"]})
            last = p
    if path and (not wps or wps[-1] != {"x": path[-1]["x"], "y": path[-1]["y"]}):
        wps.append({"x": path[-1]["x"], "y": path[-1]["y"]})
    return wps


def teach_file(name):
    safe = "".join(c for c in str(name) if c.isalnum() or c in "-_")[:48] or "run"
    return os.path.join(TEACH_DIR, safe + ".json")


def teach_save(name):
    import json as _json
    try:
        os.makedirs(TEACH_DIR, exist_ok=True)
    except Exception:
        pass
    with _odom_lock:
        sx, sy, sth = _p5_odom["x"], _p5_odom["y"], _p5_odom["theta"]
    steps = list(_teach["steps"])
    # the recording started at the pose the rover had when REC was pressed
    start = _teach.get("start") or (sx, sy, math.degrees(sth))
    path = teach_path(steps, start)
    doc = {"name": name, "created": time.time(), "steps": steps,
           "start": {"x": start[0], "y": start[1], "theta": start[2]},
           "path": path, "waypoints": teach_waypoints(path),
           "wheelbase_mm": TEACH_WHEELBASE_MM, "mm_per_tick": TEACH_TKMM,
           "arena": {"w": ARENA_X_MAX, "h": ARENA_Y_MAX}}
    fn = teach_file(name)
    with open(fn, "w") as f:
        _json.dump(doc, f, indent=1)
    return fn, doc


def teach_load(name):
    import json as _json
    with open(teach_file(name)) as f:
        return _json.load(f)


def teach_list():
    out = []
    try:
        for fn in sorted(os.listdir(TEACH_DIR)):
            if not fn.endswith(".json"):
                continue
            try:
                d = teach_load(fn[:-5])
                out.append({"name": fn[:-5], "steps": len(d.get("steps") or []),
                            "waypoints": len(d.get("waypoints") or []),
                            "created": d.get("created", 0)})
            except Exception:
                pass
    except Exception:
        pass
    return out

# /api/queue appends to this. Its only declaration used to live BELOW
# app.run(), so the name never existed at runtime and the dashboard's
# QUEUE buttons raised NameError -> HTTP 500.
_mission_queue = []


# ============================================================================
# DIAMOND PLANNER - module level on purpose, so the dashboard can PREVIEW a
# route without driving. Shape is fixed by the operator's rule; size and side
# are solved from live LiDAR every time.
#
#   turn 45, forward L1, turn 90 the other way, forward L2, then LiDAR docks.
#
# Frame: arena X 0..650 (+X right), Y 0..1050 (+Y forward). Heading 0 = +Y,
# positive = CLOCKWISE, matching marker_copy()'s atan2(dx,dy).
#   side = -1 -> turn -45 (LEFT) then +90 (RIGHT)  [bulge left]
#   side = +1 -> turn +45 (RIGHT) then -90 (LEFT)  [bulge right]
# ============================================================================
DIA_ROBOT_R     = 115.0   # ROBOT_RADIUS
DIA_ODOM_BASE   = 20.0    # fixed part of the dead-reckoning allowance
DIA_ODOM_FRAC   = 0.028   # ...plus this share of the distance driven. A
                          # turn landing 4 deg out - which happens - costs
                          # 54mm of lateral drift over a 770mm leg, so a
                          # flat allowance is only honest for short legs.
                          # A route was accepted at +13mm clearance and had
                          # to be stopped mid-leg by the LiDAR guard.
DIA_ODOM_ERR    = 35.0    # dead-reckoning allowance over one leg. Turn v5
                          # closes on the LiDAR to +-3 deg and rewrites odom's
                          # heading afterwards; over a 700mm leg that is ~37mm
                          # of lateral error, and part of it cancels between
                          # the two legs. 45 was sized for the old uncorrected
                          # heading, which could finish a turn 70 deg out.
DIA_LIDAR_OBS_R = 50.0    # radius assumed for one clustered LiDAR blob. With
                          # DIA_CELL at 60 the furthest a real return can sit
                          # from its cell's representative point is ~42mm, so
                          # 50 covers the cell. 70-on-80 double-counted, and
                          # adjacent cells already overlap heavily.
DIA_TARGET_EXCL = 220.0   # returns this close to the target ARE the target
DIA_START_CLEAR = 220.0   # ...and returns this close to the ROVER are what
                          # it is already standing beside. Clearance is
                          # measured from the start of each leg, so without
                          # this a wall 173mm behind the start box makes
                          # EVERY route infeasible. build_costmap has had
                          # the same rule (START_CLEAR_RADIUS) all along.
DIA_DOCK_MIN    = 90.0    # hand over to the dock no closer than this
DIA_DOCK_MAX    = 200.0   # and no further than this - a 319mm "dock" is not one
DIA_DOCK_LAT    = 120.0   # nor is one 255mm off to the side
DIA_CLEAR_MIN   = 25.0    # HARD floor. The solver satisfices at
                          # DIA_CLEAR_GOOD but had no minimum, so when the
                          # best available was +15mm it drove that - and the
                          # LiDAR guard found something 185mm into the leg.
                          # Turn errors of a few degrees accumulate; 15mm was
                          # never real margin. Refusing hands over to the
                          # back-off-and-replan path instead.
DIA_CLEAR_GOOD  = 40.0    # clearance beyond the hard minimum that counts as
                          # ENOUGH. Maximising clearance instead of satisficing
                          # drove the apex into the arena wall at (69,531).
DIA_PAD         = 60.0
DIA_APEX_GOOD   = 150.0   # the apex is where the rover PIVOTS, so it wants
                          # more room than a point it merely passes through.
                          # This is a PREFERENCE, not a wall: the solver used
                          # to park the apex 2mm inside the boundary (the
                          # route visibly left the grid) because nothing in
                          # the objective rewarded staying clear of the edge.
                          # Making it a hard limit instead would refuse routes
                          # that are tight but perfectly drivable.
DIA_CELL        = 60.0    # LiDAR clustering cell
DIA_STEP        = 10.0    # leg-length search step


def dia_seg_clear(ax, ay, bx, by, px, py):
    vx = bx - ax; vy = by - ay
    wx = px - ax; wy = py - ay
    d2 = vx * vx + vy * vy
    t = 0.0 if d2 <= 0 else max(0.0, min(1.0, (wx * vx + wy * vy) / d2))
    return math.hypot(px - (ax + t * vx), py - (ay + t * vy))


def dia_inside(x, y):
    return (ARENA_X_MIN + DIA_PAD <= x <= ARENA_X_MAX - DIA_PAD and
            ARENA_Y_MIN + DIA_PAD <= y <= ARENA_Y_MAX - DIA_PAD)


def dia_obstacles(target):
    """Live world-frame obstacles: operator keepouts + clustered LiDAR blobs."""
    obs = []
    try:
        for kz in list(S.get("obstacles") or []):
            obs.append((float(kz.get("x", 0)), float(kz.get("y", 0)),
                        float(kz.get("r", 100.0))))
    except Exception:
        pass
    tc = TARGET_COORDS.get(target)
    try:
        with _odom_lock:
            _rx, _ry = _p5_odom["x"], _p5_odom["y"]
    except Exception:
        _rx = _ry = None
    try:
        cells = {}
        for p in scan_points():
            wx = p.get("wx"); wy = p.get("wy")
            if wx is None or wy is None:
                continue
            if _rx is not None and math.hypot(wx - _rx, wy - _ry) < DIA_START_CLEAR:
                continue
            if tc and math.hypot(wx - tc["x"], wy - tc["y"]) < DIA_TARGET_EXCL:
                continue
            cells.setdefault((int(wx // DIA_CELL), int(wy // DIA_CELL)), (wx, wy))
        for (wx, wy) in list(cells.values())[:120]:
            obs.append((wx, wy, DIA_LIDAR_OBS_R))
    except Exception as _e:
        event("DIAMOND: scan unavailable (%s)" % _e, "w")
    return obs


def dia_solve(sx, sy, gx, gy, obs):
    """Satisfice on clearance, then optimise SHAPE (centred, close, short).

    The legs run at +-45 from the GOAL BEARING, not from +Y. Hardcoding
    (+-1,1)/sqrt2 only worked while the goal happened to be due north of the
    start; with the real arena M2 is 67.5mm right of HOME and M1 is 38 deg
    off, so that assumption would plan the wrong shape entirely.
    """
    dtot = math.hypot(gx - sx, gy - sy)
    if dtot < 1.0:
        return None
    b0 = math.degrees(math.atan2(gx - sx, gy - sy))   # 0 = +Y, +ve clockwise
    ux, uy = (gx - sx) / dtot, (gy - sy) / dtot
    best = None
    for side in (-1, 1):
        _r1 = math.radians(b0 + 45.0 * side)
        _r2 = math.radians(b0 - 45.0 * side)
        d1x, d1y = math.sin(_r1), math.cos(_r1)
        d2x, d2y = math.sin(_r2), math.cos(_r2)
        L1 = 120.0
        while L1 <= 1400.0:
            apx = sx + d1x * L1; apy = sy + d1y * L1
            # The apex is a PIVOT: the whole chassis must stay on the mat, so
            # it needs a full robot radius of margin, not the 60mm point pad.
            # At 60 the apex sat at x=105 with a 115mm radius - the rover
            # would have swung ~10mm outside the taped area.
            if (dia_inside(apx, apy) and
                    ARENA_X_MIN + DIA_ROBOT_R <= apx <= ARENA_X_MAX - DIA_ROBOT_R and
                    ARENA_Y_MIN + DIA_ROBOT_R <= apy <= ARENA_Y_MAX - DIA_ROBOT_R):
                L2 = 120.0
                while L2 <= 1400.0:
                    hx = apx + d2x * L2; hy = apy + d2y * L2
                    if dia_inside(hx, hy):
                        gap = math.hypot(gx - hx, gy - hy)
                        # perpendicular offset of the handover from the
                        # start->goal line; |gx-hx| only meant that while
                        # the route ran due north
                        lat = abs(ux * (hy - sy) - uy * (hx - sx))
                        if DIA_DOCK_MIN <= gap <= DIA_DOCK_MAX and lat <= DIA_DOCK_LAT:
                            worst = 1e9
                            _allow = DIA_ODOM_BASE + DIA_ODOM_FRAC * (L1 + L2)
                            for (ox, oy, orad) in obs:
                                need = DIA_ROBOT_R + orad + _allow
                                c = min(dia_seg_clear(sx, sy, apx, apy, ox, oy),
                                        dia_seg_clear(apx, apy, hx, hy, ox, oy)) - need
                                if c < worst:
                                    worst = c
                                if worst < 0:
                                    break
                            if worst >= DIA_CLEAR_MIN:
                                # clearance first, then keep the pivot away
                                # from the walls, then a centred handover
                                amrg = min(apx - ARENA_X_MIN, ARENA_X_MAX - apx,
                                           apy - ARENA_Y_MIN, ARENA_Y_MAX - apy)
                                sc = (round(min(worst, DIA_CLEAR_GOOD) / 10.0),
                                      round(min(amrg, DIA_APEX_GOOD) / 20.0),
                                      -round(lat / 10.0),
                                      -round(gap / 10.0),
                                      -round((L1 + L2) / 50.0))
                                if best is None or sc > best[0]:
                                    best = (sc, worst, side, L1, L2,
                                            apx, apy, hx, hy, gap, lat)
                    L2 += DIA_STEP
            L1 += DIA_STEP
    return best


def dia_plan(target):
    """Plan the route. PURE - reads sensors, commands nothing. Safe to preview."""
    tc = TARGET_COORDS.get(target)
    if not tc:
        return {"ok": False, "msg": "%s has no coordinates" % target.upper()}
    with _odom_lock:
        sx, sy, sth = _p5_odom["x"], _p5_odom["y"], _p5_odom["theta"]
    gx, gy = tc["x"], tc["y"]
    aim = math.degrees(math.atan2(gx - sx, gy - sy)) - math.degrees(sth)
    aim = ((aim + 180.0) % 360.0) - 180.0
    obs = dia_obstacles(target)
    dtot0 = math.hypot(gx - sx, gy - sy)
    ct0 = math.cos(sth); st0 = math.sin(sth)
    if dtot0 <= DIA_DOCK_MAX:
        # Already inside dock range - a diamond here is a pointless loop.
        _dx0 = gx - sx; _dy0 = gy - sy
        return {"ok": True, "mode": "dock_only", "target": target, "aim": 0.0,
                "reach": dtot0, "start": [sx, sy], "goal": [gx, gy],
                "n_obs": len(obs),
                "path": [{"x": 0.0, "y": 0.0},
                         {"x": _dx0 * ct0 - _dy0 * st0,
                          "y": _dx0 * st0 + _dy0 * ct0}],
                "msg": "AT %s: %.0fmm away, dock only - no route needed"
                       % (target.upper(), dtot0)}
    sol = dia_solve(sx, sy, gx, gy, obs)
    ct = math.cos(sth); st = math.sin(sth)

    def w2r(wx, wy):
        """world -> robot-relative; drawRoute() re-projects with robotToWorld()"""
        dx = wx - sx; dy = wy - sy
        return {"x": dx * ct - dy * st, "y": dx * st + dy * ct}

    if sol:
        _sc, clr, side, L1, L2, apx, apy, hx, hy, gap, lat = sol
        _cs = ("no obstacles in the way" if clr > 1e6
               else "clearance +%.0fmm" % clr)
        return {"ok": True, "mode": "diamond", "target": target,
                "aim": aim, "side": side, "turn1": 45.0 * side, "turn2": -90.0 * side,
                "L1": L1, "L2": L2, "clearance": clr, "gap": gap, "lateral": lat,
                "start": [sx, sy], "apex": [apx, apy], "handover": [hx, hy],
                "goal": [gx, gy], "n_obs": len(obs),
                "path": [w2r(sx, sy), w2r(apx, apy), w2r(hx, hy), w2r(gx, gy)],
                "msg": ("DIAMOND %s: %+.0f/%.0fmm then %+.0f/%.0fmm, dock %.0fmm, %s"
                        % (target.upper(), 45.0 * side, L1,
                           -90.0 * side, L2, gap, _cs))}
    # no 2-joint route: is the direct line simply clear?
    dtot = math.hypot(gx - sx, gy - sy)
    reach = dtot - DIA_DOCK_MIN * 2.0
    ok = reach > 100.0 and dtot > 1.0
    if ok:
        ex = sx + (gx - sx) * (reach / dtot)
        ey = sy + (gy - sy) * (reach / dtot)
        for (ox, oy, orad) in obs:
            if dia_seg_clear(sx, sy, ex, ey, ox, oy) < (DIA_ROBOT_R + orad + DIA_ODOM_ERR):
                ok = False
                break
        if ok:
            return {"ok": True, "mode": "straight", "target": target, "aim": aim,
                    "reach": reach, "start": [sx, sy], "goal": [gx, gy],
                    "n_obs": len(obs),
                    "path": [w2r(sx, sy), w2r(ex, ey), w2r(gx, gy)],
                    "msg": "STRAIGHT %s: %.0fmm, no obstacle in the corridor"
                           % (target.upper(), reach)}
    # A bare "blocked" is useless to the operator. Say WHICH obstacles are in
    # the way and where, so they can see whether the planner is right before
    # blaming it - most of these are real LiDAR returns, not phantoms.
    _mid = ((sx + gx) / 2.0, (sy + gy) / 2.0)
    _near = sorted(obs, key=lambda o: math.hypot(o[0] - _mid[0], o[1] - _mid[1]))[:4]
    _where = ", ".join("(%.0f,%.0f)r%.0f" % (o[0], o[1], o[2]) for o in _near)
    return {"ok": False, "mode": "blocked", "target": target, "n_obs": len(obs),
            "blockers": [[round(o[0]), round(o[1]), round(o[2])] for o in _near],
            "path": [w2r(sx, sy), w2r(gx, gy)],
            "msg": "NO SAFE ROUTE to %s: %d obstacles, nearest %s. Need %.0fmm "
                   "clearance (robot %.0f + obstacle + %.0f for drift over\n"
                   "the legs)."
                   % (target.upper(), len(obs), _where,
                      DIA_ROBOT_R + DIA_LIDAR_OBS_R + DIA_ODOM_BASE + 0.045 * 1100,
                      DIA_ROBOT_R, DIA_ODOM_BASE + 0.045 * 1100)}


# --------------------------------------------------------- return localiser --
# Wired into the RETURN LEG ONLY. On the way out this only LOOKS - it grows the
# map and never writes the pose - so the outbound's driving is bit-identical to
# the build whose outbound the operator confirmed.
#
# See patch_return_loc.py for the run this came from.

RL_ON               = True
RL_MIN_INLIER       = 0.55   # below this the fix is not believed
RL_GROW_INLIER      = 0.75   # only a GOOD fix may add points. A map that
                             # absorbs points placed by a mediocre fix corrupts
                             # itself permanently - the classic silent way a
                             # SLAM front end dies.
RL_GROW_CELL        = 30.0   # dedup resolution, mm
RL_REBUILD_AT       = 40     # rebuild the field after this many new points
RL_MAX_POINTS       = 20000
RL_JUMP_MM          = 400.0  # a fix further than this from the prior is a
RL_JUMP_DEG         = 75.0   # mismatch, not a teleport
RL_SETTLE_S         = 0.35   # one clean LiDAR revolution after moving
RL_MIN_RETURNS      = 60
RL_HOME_TRIES       = 4      # bounded closed-loop approach to the dock
RL_HOME_TOL_MM      = 90.0
RL_HOME_MAX_STEP_MM = 400.0
RL_REVERSE_DEG      = 90.0   # beyond this, BACK toward home rather than turn
                             # around. 90 rather than 120 because at 90 the
                             # rule becomes simply "take whichever direction
                             # needs the SMALLER turn" - at 120 a bearing of
                             # 110 still cost four turn commands forward when
                             # reversing would have cost two. This chassis
                             # arcs ~143mm through a turn instead of pivoting,
                             # so every turn shoves the body sideways and buys
                             # another re-aim. The LiDAR sees all 360 degrees;
                             # the rear is as visible as the front.
RL_MAX_TURNS        = 4      # a turn must earn its keep. Without this the
                             # approach orbits: 13 turns, 0 drives, seen on
                             # this rover before.

_RL = {"field": None, "loc": None, "cloud": None, "keys": None,
       "pending": 0, "fixes": 0, "rejects": 0, "grown": 0}


def _rl_ready():
    return _RL.get("loc") is not None


def _rl_in_arena(x, y, pad=None):
    """A pose the arena forbids is not a pose."""
    p = ARENA_PAD_MM if pad is None else pad
    return (ARENA_X_MIN - p <= x <= ARENA_X_MAX + p and
            ARENA_Y_MIN - p <= y <= ARENA_Y_MAX + p)


def _rl_scan_mm():
    """One 360-bin scan in mm, or None."""
    try:
        import numpy as _np
        return _np.asarray(_scan_vec(), dtype=float)
    except Exception:
        return None


def _rl_build_map(pose):
    """Anchor the map where the pose is KNOWN good - in the start box."""
    if not RL_ON:
        return False, "disabled"
    try:
        import fpms_maploc as _FL
    except Exception as e:
        return False, "localiser unavailable: %s" % e
    frames = []
    for _ in range(10):
        v = _rl_scan_mm()
        if v is not None:
            frames.append(v)
        time.sleep(0.11)
    if len(frames) < 4:
        return False, "no usable scans"
    try:
        med = _FL.median_of_mm_arrays(frames)
        local = _FL.ranges_to_local(med)
    except Exception as e:
        return False, "scan reduce failed: %s" % e
    if len(local) < RL_MIN_RETURNS:
        return False, ("only %d usable returns - not enough of the room is "
                       "visible to localise against" % len(local))
    try:
        cloud = _FL.local_to_arena(local, pose)
        field = _FL.LikelihoodField(cloud)
    except Exception as e:
        return False, "map build failed: %s" % e
    _RL["field"] = field
    _RL["loc"] = _FL.Localiser(field)
    _RL["cloud"] = cloud
    _RL["keys"] = set((int(x // RL_GROW_CELL), int(y // RL_GROW_CELL))
                      for x, y in cloud)
    _RL["pending"] = 0
    _RL["fixes"] = 0
    _RL["rejects"] = 0
    _RL["grown"] = 0
    return True, ("anchored at (%.0f,%.0f,%+.0fdeg) from %d returns"
                  % (pose[0], pose[1], math.degrees(pose[2]), len(local)))


def _rl_observe(pose):
    """Fold newly-seen surfaces into the map. LOOKS ONLY - never writes pose."""
    if not (RL_ON and _rl_ready()):
        return 0
    try:
        import fpms_maploc as _FL
        import numpy as _np
    except Exception:
        return 0
    cloud = _RL.get("cloud")
    keys = _RL.get("keys")
    if cloud is None or keys is None or len(cloud) >= RL_MAX_POINTS:
        return 0
    v = _rl_scan_mm()
    if v is None:
        return 0
    try:
        local = _FL.ranges_to_local(v)
        if len(local) < 20:
            return 0
        pts = _FL.local_to_arena(local, pose)
    except Exception:
        return 0
    fresh = []
    for (x, y) in pts:
        k = (int(x // RL_GROW_CELL), int(y // RL_GROW_CELL))
        if k not in keys:
            keys.add(k)
            fresh.append((float(x), float(y)))
    if not fresh:
        return 0
    try:
        _RL["cloud"] = _np.vstack([cloud, _np.asarray(fresh)])
    except Exception:
        return 0
    _RL["pending"] = _RL.get("pending", 0) + len(fresh)
    _RL["grown"] = _RL.get("grown", 0) + len(fresh)
    if _RL["pending"] >= RL_REBUILD_AT:
        try:
            field = _FL.LikelihoodField(_RL["cloud"])
            _RL["field"] = field
            _RL["loc"].field = field
            _RL["pending"] = 0
        except Exception:
            pass
    return len(fresh)


def _rl_observe_here(tag=""):
    """Grow the map from wherever the rover currently believes it is."""
    if not (RL_ON and _rl_ready()):
        return 0
    with _odom_lock:
        p = (_p5_odom["x"], _p5_odom["y"], _p5_odom["theta"])
    n = _rl_observe(p)
    if n:
        event("P5 RL map: +%d pts (%d total) %s"
              % (n, len(_RL["cloud"]), tag), "i")
    return n


def _rl_fix_raw():
    """Measure the pose against the map. Returns (ok, note).

    Rejecting is safe: the pose simply stays where the drive and turn
    primitives left it, which is what it used to be all of the time.
    """
    if not (RL_ON and _rl_ready()):
        return False, "no map"
    time.sleep(RL_SETTLE_S)
    v = _rl_scan_mm()
    if v is None:
        return False, "scan unavailable"
    with _odom_lock:
        prior = (_p5_odom["x"], _p5_odom["y"], _p5_odom["theta"])
    try:
        r = _RL["loc"].localise(v, prior, win_mm=320.0, win_deg=45.0)
    except Exception as e:
        return False, "localiser error: %s" % e
    if not r or not r.get("ok"):
        _RL["rejects"] += 1
        return False, (r or {}).get("reason", "unusable scan")
    if r["inlier"] < RL_MIN_INLIER:
        _RL["rejects"] += 1
        return False, "match too weak (inlier %.2f)" % r["inlier"]
    px, py, pt = r["pose"]
    jump = math.hypot(px - prior[0], py - prior[1])
    dth = abs(_wrap180(math.degrees(pt - prior[2])))
    if jump > RL_JUMP_MM or dth > RL_JUMP_DEG:
        _RL["rejects"] += 1
        return False, ("fix disagrees with the prior by %.0fmm/%.0fdeg - "
                       "treating it as a mismatch, not a teleport"
                       % (jump, dth))
    if not _rl_in_arena(px, py):
        _RL["rejects"] += 1
        return False, "fix (%.0f,%.0f) is outside the arena" % (px, py)
    with _odom_lock:
        _p5_odom["x"] = float(px)
        _p5_odom["y"] = float(py)
        _p5_odom["theta"] = float(pt)
    _RL["fixes"] += 1
    if r["inlier"] >= RL_GROW_INLIER:
        _rl_observe((px, py, pt))
    return True, ("pose (%.0f,%.0f) hdg %+.0f [inlier %.2f, corrected "
                  "%.0fmm/%.0fdeg, map %d pts]"
                  % (px, py, math.degrees(pt) % 360.0, r["inlier"], jump, dth,
                     len(_RL["cloud"])))


def _rl_fix(tag=""):
    """Measure and write the pose, logging either way. RETURN LEG ONLY."""
    ok, note = _rl_fix_raw()
    if ok:
        event("P5 RL fix %s: %s" % (tag, note), "i")
    else:
        event("P5 RL fix %s rejected: %s" % (tag, note), "w")
    return ok, note



# ------------------------------------------------------------- smart nav --
# See patch_smart.py for why this exists and what it replaces.

SMART_ON            = True
SMART_ARRIVE_MM     = 80.0
SMART_STEP_MM       = 320.0    # one bounded leg, then replan from scratch
SMART_STEP_NEAR_MM  = 150.0    # shorter legs once close, for a clean arrival
SMART_NEAR_MM       = 420.0
SMART_MAX_STEPS     = 28
SMART_TIMEOUT_S     = 240.0
SMART_TURN_TOL_DEG  = 7.0
SMART_REVERSE_DEG   = 90.0     # take whichever direction needs LESS turning
SMART_MAX_TURNS     = 4        # a turn must earn its keep; a drive resets it
SMART_NOPROGRESS_LEGS = 4      # give up after this many legs that move
                               # nothing, instead of replanning 28 times
                               # against an obstacle that is not moving

# ---- the supervisor. See patch_agent.py for the policy and why not an LLM.
AGENT_ON            = True
AGENT_MAX_RECOVERY  = 5        # total recoveries per mission, then be honest
AGENT_LOST_LEGS     = 2        # consecutive rejected fixes before relocalising
AGENT_BACKOFF_MM    = 130.0    # far enough to change what the LiDAR sees
AGENT_TURN_DEG      = 28.0
AGENT_RELOC_FRAMES  = 8
AGENT_RELOC_WIN_MM  = 560.0    # a patient, much wider search than a normal fix
AGENT_RELOC_WIN_DEG = 90.0

_AGENT = {"recoveries": 0, "relocalises": 0, "last": ""}


def _agent_relocalise():
    """A wide, patient fix. Used when the ordinary one keeps being rejected.

    More frames, median-filtered to kill flicker, and a much larger search
    window - the ordinary fix deliberately refuses a big jump because at
    normal cadence a big jump means a mismatch. When we are already lost that
    reasoning inverts: the big jump is the answer.
    """
    if not _rl_ready():
        return False, "no map"
    try:
        import fpms_maploc as _FL
        import numpy as _np
    except Exception as e:
        return False, "localiser unavailable: %s" % e
    frames = []
    for _ in range(AGENT_RELOC_FRAMES):
        v = _rl_scan_mm()
        if v is not None:
            frames.append(v)
        time.sleep(0.12)
    if len(frames) < 3:
        return False, "no usable scans"
    try:
        med = _FL.median_of_mm_arrays(frames)
    except Exception as e:
        return False, "scan reduce failed: %s" % e
    with _odom_lock:
        prior = (_p5_odom["x"], _p5_odom["y"], _p5_odom["theta"])
    try:
        r = _RL["loc"].localise(med, prior, win_mm=AGENT_RELOC_WIN_MM,
                                win_deg=AGENT_RELOC_WIN_DEG)
    except Exception as e:
        return False, "localiser error: %s" % e
    if not r or not r.get("ok"):
        return False, (r or {}).get("reason", "unusable scan")
    if r["inlier"] < RL_MIN_INLIER:
        return False, "still too weak (inlier %.2f)" % r["inlier"]
    px, py, pt = r["pose"]
    if not _rl_in_arena(px, py):
        return False, "fix (%.0f,%.0f) is outside the arena" % (px, py)
    moved = math.hypot(px - prior[0], py - prior[1])
    with _odom_lock:
        _p5_odom["x"] = float(px)
        _p5_odom["y"] = float(py)
        _p5_odom["theta"] = float(pt)
    _AGENT["relocalises"] = _AGENT.get("relocalises", 0) + 1
    return True, ("found itself at (%.0f,%.0f) hdg %+.0f [inlier %.2f, "
                  "%.0fmm from where it thought]"
                  % (px, py, math.degrees(pt) % 360.0, r["inlier"], moved))

try:
    import fpms_core as _SC
    SMART_OK = True
except Exception as _sc_e:
    _SC = None
    SMART_OK = False

_SMART = {"plans": 0, "legs": 0}


def _smart_pose():
    with _odom_lock:
        return (_p5_odom["x"], _p5_odom["y"], _p5_odom["theta"])


def _smart_obstacles(pose):
    """Live LiDAR returns as ARENA coordinates.

    scan_points() filters against the arena but returns ROBOT-RELATIVE
    coordinates. Handing those straight to the planner is the frame bug that
    once threw away 93% of the LiDAR, so the conversion is explicit.
    """
    if not SMART_OK:
        return []
    try:
        pts = scan_points(True)
    except Exception:
        return []
    out = []
    for p in pts:
        try:
            out.append(_SC.robot_to_arena(float(p["x"]), float(p["y"]), pose))
        except Exception:
            pass
    return out


def _smart_keepouts():
    """Operator-drawn no-go circles, already in arena mm."""
    try:
        with lock:
            obs = list(S.get("obstacles") or [])
    except Exception:
        return []
    out = []
    for o in obs:
        try:
            out.append((float(o["x"]), float(o["y"]), float(o.get("r", 120.0))))
        except Exception:
            pass
    return out



def _p5_navdrive(bot, target, timeout=55.0):
    import math as _m
    global RIGHT_DUTY_BIAS
    # Proof-of-path: this exact string appearing in the journal is the only
    # acceptable evidence that THIS function (and this build) actually ran.
    event("P5 NAVDRIVE build=DIAMOND-v1", "k")
    if not _p5_odom_sane():
        event("P5: odom was outside the arena - reset to the start box. "
              "Put the rover in the start box before trusting this run.", "w")
    if RIGHT_DUTY_BIAS:
        # a calibration session can leave this non-zero; it silently adds duty
        # to the right pair only, which breaks 'all four at the same speed'
        event("P5: clearing stale RIGHT_DUTY_BIAS %.1f" % RIGHT_DUTY_BIAS, "w")
        RIGHT_DUTY_BIAS = 0.0
    _TKMM=_m.pi*70.0/1320.0; _DRV=26; _TRN=30; _COAST=0.93; _HZ=20
    # Operator: 'its too fast'. Back to 26 (the long-standing value) with the
    # heading trim capped at 3, so the weaker side stays at >=23 - above the
    # ~22 deadzone, so all four wheels still drive, just slower.
    _DRV_MIN=23; _CMAX=3
    FWD_COAST_MM=18.0
    _TRN_FINE=26; _TURN_CUT=0.85; _TURN_CUT_FINE=0.90; _TURN_TOL=5.0; _TURN_PASSES=3
    _FSTOP=120; _KPH=10
    # B6_TARGET_STOP_RAW is 400mm: _fwd() returned "ARRIVED" 400mm short and
    # _face_and_drive() then returned True without driving at all, so the
    # rover declared success ~300mm away and ~255mm off to the side. And
    # B6_HOME_STOP_RAW is 5mm, which no dead-reckoned approach can ever hit,
    # hence "Could not reach home". Local override; the globals are left
    # alone so nothing else changes behaviour.
    # Must stay BELOW DIA_DOCK_MIN (90) or leg2 aborts early as "ARRIVED".
    # _fwd reports ARRIVED the moment the target is within this, so it is
    # also how far short the final approach stops. At 60 the dock quit 60mm
    # out ('nudged 3/63mm (ARRIVED)'). Must stay below DIA_DOCK_MIN (90) or
    # leg2 gets cut short before reaching the planned handover.
    P5_STOP_MM = 25.0
    _stop_at = P5_STOP_MM
    def _enc():
        # Retry like yaw_read() does. One dropped read used to return None,
        # which _fwd turns into "NO_ENC" and both callers treat as an
        # unconditional mission abort - from a single sample, on a serial
        # link the hardware notes call fragile, at 8-12 call sites per trip.
        for _try in range(3):
            try:
                _e = bot.get_motor_encoder()
                if _e:
                    return _e
            except Exception:
                pass
            time.sleep(0.02)
        return None
    def _gz():
        try:
            g=bot.get_gyroscope_data(); return float(g[2]) if g else 0.0
        except: return 0.0
    def _fr():
        with lock: f=S.get("front_raw",0)
        return int(f) if f else 9999
    def _stp():
        try: bot.set_motor(0,0,0,0)
        except: pass
    def _spin(deg):
        return yaw_spin(bot, deg)

    def _front_gap():
        """Nearest RAW return ahead, in mm, or 9999 if nothing is there.

        Deliberately reads _scan_vec() rather than S["front_raw"]: the latter
        is arena-filtered, so the object we are about to touch can be filtered
        out of it. Mirrors _rear_gap for the front cone.
        """
        try:
            v = _scan_vec()
        except Exception:
            return 9999.0
        best = None
        for k in range(-SR_FRONT_CONE, SR_FRONT_CONE + 1):
            d = v[k % 360]
            if d and d > SR_SELF_MM and (best is None or d < best):
                best = d
        return float(best) if best else 9999.0

    def _rear_gap():
        """Nearest LiDAR return BEHIND us, inside the chassis corridor.

        The front guard is skipped when reversing and there is no rear
        sensor - but the LiDAR sees all 360 degrees, so backing up was blind
        only because nobody looked. 9999 when nothing is there.
        """
        try:
            with lock:
                _sc = list(disp_scan)
        except Exception:
            return 9999.0
        _half = DIA_ROBOT_R + 25.0
        _best = 9999.0
        for _deg in range(120, 241):
            _v = _sc[_deg] if _deg < len(_sc) else None
            if not _v or not _v[0]:
                continue
            _d = float(_v[0])
            if _d <= REAR_MIN_TRUST_MM:
                continue          # our own chassis, not an obstacle
            _x, _y = deg_xy(_deg, _d)
            if _y < 0 and abs(_x) <= _half and -_y < _best:
                _best = -_y
        return _best

    def _fwd(mm,tgt,rev=False,arrive=True,duty=None,stop_front=None):
        e0=_enc()
        if not e0: return 0.0,"NO_ENC"
        if rev:
            # Shorten the move to stay clear rather than refusing it: a nudge
            # that can only safely go 40mm should go 40mm - not nothing, and
            # not into the wall.
            _rg = _rear_gap()
            if _rg < 9000.0:
                _safe = max(0.0, _rg - REV_CLEAR_MM)
                if _safe < mm:
                    event("P5 BWD: only %.0fmm clear behind - shortening "
                          "%.0fmm to %.0fmm" % (_rg, mm, _safe), "w")
                    mm = _safe
            if mm < 5.0:
                _stp(); return 0.0,"BLOCKED"
        _dv = _DRV if duty is None else int(duty)
        pwr=-_dv if rev else _dv
        hd=0.0; lt=time.time(); t0=lt; _fblock=0; _rblock=0
        # Scale the cap with the distance asked for. A flat 12s silently
        # truncated long legs and reported them as complete.
        _cap = max(12.0, abs(mm) / 45.0 + 5.0)
        while time.time()-t0<_cap:
            if stop_requested: _stp(); return 0.0,"STOP"
            e=_enc()
            dm=(sum(abs(e[i]-e0[i]) for i in range(4))/4.0*_TKMM) if e else 0.0
            # The ARRIVED test compares an ODOM-derived distance while the
            # rover is moving, and odom lags the wheels - so it stops late.
            # A dock nudge already knows exactly how far to go, so it passes
            # arrive=False and stops on encoder distance alone.
            if arrive:
                mk=marker_copy(tgt)
                if mk and mk.get("locked") and float(mk["dist"])<=_stop_at:
                    _stp(); return dm,"ARRIVED"
            # STOP ON A MEASURED RANGE. This is the only check that does not
            # depend on odometry, which under-reads and is why the rover hit
            # the node while believing it was 229mm short.
            if stop_front is not None and not rev:
                _fg = _front_gap()
                if _fg <= stop_front:
                    _stp()
                    event("P5 FWD: LiDAR says %.0fmm ahead (chassis %.0fmm) - "
                          "full stop" % (_fg, max(0.0, _fg - LIDAR_TO_FRONT)), "k")
                    return dm,"FRONTSTOP"
            # WATCH BEHIND WHILE REVERSING. The rear gap used to be measured
            # ONCE before this loop: the move was shortened at the start and
            # then driven completely blind. That is how the rover reversed
            # into a box. Forward has checked every tick all along (_fr below);
            # reverse now does the same, with the same 2-frame debounce so a
            # single stray return cannot abort a good leg.
            if rev:
                if _rear_gap() < REV_STOP_MM:
                    _rblock += 1
                    if _rblock >= 2:
                        _stp()
                        event("P5 BWD: something within %.0fmm behind - stopping"
                              % REV_STOP_MM, "w")
                        return dm,"BLOCKED"
                else:
                    _rblock = 0
            # front_raw is a single unfiltered frame refreshed at 0.4s while
            # this loop polls at 50ms, so one stray return under _FSTOP used
            # to abort a leg outright. Require two in a row.
            if not rev and _fr() < _FSTOP:
                _fblock += 1
                if _fblock >= 2:
                    _stp(); return dm,"BLOCKED"
            else:
                _fblock = 0
            # Stop a little early: the chassis coasts after the motors cut,
            # and the legs were landing 18-23mm long (688 of 670, 603 of
            # 580). That overshoot is what turns the residual error at the
            # zone into a mostly-SIDEWAYS one, which is what made the old
            # dock spin.
            if dm >= mm - FWD_COAST_MM: _stp(); return dm,"DONE"
            # NO gyro steering trim. _gz() is the same sensor that reported
            # -209.5 deg for a -40 deg turn, and it was the ONLY steering
            # input here - so it did not hold the heading, it bent it, and
            # worse in reverse where the correction sign is flipped too.
            # The chassis measured balanced (1.015 on the straight-line
            # test), so equal duty runs straight unaided. All four motors at
            # the same speed, forward and back.
            bot.set_motor(pwr,pwr,pwr,pwr)
            with lock: MISSION["message"]=f"P5 {'BWD' if rev else 'FWD'} {tgt.upper()} {dm:.0f}/{mm:.0f}mm"
            time.sleep(1.0/_HZ)
        # Return the MEASURED distance. Returning the REQUESTED one made a
        # timed-out leg report full success: step5 logged "428/428mm" after
        # really driving ~344mm, and step8 then reversed the fictional 428.
        _stp(); return dm,"TIMEOUT"
    def _turn_checked(tag, want):
        """Turn, then re-anchor odom's heading from the LiDAR.

        yaw_spin_v5 already closes the loop on the LiDAR, so IT is the single
        measurement authority. Taking a SECOND independent measurement here and
        treating any disagreement as failure aborted a perfectly good mission:
        the two readings of one +90 turn came back +89.7 and +74. One
        measurement, trusted, written into odom.
        """
        with _odom_lock:
            th0 = _p5_odom["theta"]
        act = _spin(want) if abs(want) >= 1.0 else 0.0
        if act is None:
            act = 0.0
        with _odom_lock:
            _p5_odom["theta"] = th0 + math.radians(act)
        off = want - act
        event("P5 %s turn: asked %+.0f, got %+.0f by LiDAR (off %+.0f)"
              % (tag, want, act, off), "w" if abs(off) > 12.0 else "k")
        if abs(off) > TURN_ABORT_DEG:
            event("P5 %s: turn fell %.0f deg short - STOPPING rather than driving "
                  "on a heading that is known to be wrong" % (tag, off), "e")
            return None
        return act

    def _face_and_drive(tgt):
        """At the zone: square up, close the sideways error, then close the rest.

        Squaring to a FIXED heading is the only stable way to finish - chasing a
        bearing to a point you are standing on walks the rover in a circle. But
        squaring fixes heading, not offset, and the rover cannot strafe, so the
        residual was almost entirely sideways (46mm at the zone, 98mm at HOME).
        A short dogleg closes it: turn 90, drive the offset, turn back, ending
        square again. Each of those turns is LiDAR-closed to about 2 degrees.
        """
        def _square():
            with _odom_lock:
                _t = _p5_odom["theta"]
            s = ((-math.degrees(_t) + 180.0) % 360.0) - 180.0
            if abs(s) > DOCK_SQUARE_TOL:
                event("P5 dock: squaring up %+.0f deg to face straight up the arena"
                      % s, "k")
                return _turn_checked("square", s) is not None
            return True

        _stp()
        time.sleep(DOCK_SETTLE_S)
        if not _square():
            _stp(); return False
        time.sleep(DOCK_SETTLE_S)
        tc = TARGET_COORDS.get(tgt)
        if tc:
            # --- sideways first, so the last movement is a straight approach ---
            with _odom_lock:
                _x = _p5_odom["x"]
            _dx = tc["x"] - _x
            # ARENA BOUND. The sideways move had no limit of any kind, so it
            # drove the chassis to x=947 - right edge at 1062, i.e. 62mm THROUGH
            # the 1000mm wall, into the zone node. Clamp the move so the body
            # can never end outside the mat, whatever the target says.
            _xmin = DIA_ROBOT_R
            _xmax = ARENA_X_MAX - DIA_ROBOT_R
            _want = _x + _dx
            _safe = min(max(_want, _xmin), _xmax)
            if abs(_safe - _want) > 1.0:
                event("P5 dock: sideways clamped %+.0f -> %+.0fmm to keep the "
                      "chassis inside the arena" % (_dx, _safe - _x), "w")
            _dx = _safe - _x
            if DOCK_LAT_MIN < abs(_dx) <= DOCK_LAT_MAX:
                _side = 90.0 if _dx > 0 else -90.0
                event("P5 dock: %+.0fmm sideways - closing it with a %+.0f dogleg"
                      % (_dx, _side), "k")
                if _turn_checked("lat-out", _side) is None:
                    _stp(); return False
                _md, _rs = _fwd(abs(_dx), tgt, arrive=False)
                time.sleep(DOCK_SETTLE_S)
                event("P5 dock: sideways drove %.0f/%.0fmm (%s)"
                      % (_md, abs(_dx), _rs), "i")
                if _turn_checked("lat-back", -_side) is None:
                    _stp(); return False
                if not _square():
                    _stp(); return False
            elif abs(_dx) > DOCK_LAT_MAX:
                event("P5 dock: %+.0fmm sideways is too far to correct safely"
                      % _dx, "w")
            # --- then straight in ---
            time.sleep(DOCK_SETTLE_S)
            with _odom_lock:
                _x, _y = _p5_odom["x"], _p5_odom["y"]
            _dy = tc["y"] - _y
            if _dy > DOCK_NUDGE_MIN_MM:
                _step = min(_dy, DOCK_NUDGE_MAX_MM)
                _md, _rs = _fwd(_step, tgt, arrive=False)
                event("P5 dock: nudged %.0f/%.0fmm straight ahead (%s)"
                      % (_md, _step, _rs), "i")
            elif _dy < -DOCK_NUDGE_MIN_MM:
                # Refusing to reverse made sense while the heading was
                # unreliable. The rover is squared to a known heading by now,
                # so backing straight down its own axis is well defined - and
                # refusing left it 93mm past HOME.
                _step = min(-_dy, DOCK_NUDGE_MAX_MM)
                _md, _rs = _fwd(_step, tgt, rev=True, arrive=False)
                event("P5 dock: zone was %.0fmm behind - reversed %.0f/%.0fmm (%s)"
                      % (-_dy, _md, _step, _rs), "i")
        _stp()
        time.sleep(DOCK_SETTLE_S)
        _mk = marker_copy(tgt)
        with _odom_lock:
            _fx, _fy, _ft = _p5_odom["x"], _p5_odom["y"], _p5_odom["theta"]
        _hdg = ((math.degrees(_ft) + 180.0) % 360.0) - 180.0
        event("P5 DOCKED %s at (%.0f,%.0f) hdg %+.0f, %.0fmm from zone centre"
              % (tgt.upper(), _fx, _fy, _hdg,
                 float(_mk["dist"]) if _mk else -1), "k")
        return True
    mk0=marker_copy(target)
    if not mk0 or not mk0.get("locked"):
        event(f"P5: {target.upper()} not locked","e"); return False
    event(f"P5->{target.upper()} enc+gyro WB=170mm dist={mk0['dist']:.0f}mm","k")
    # Anchor the return localiser's map HERE. This is the one pose we know is
    # true: the operator has just put the rover in the box and reset odom.
    # On the way out we only LOOK - the pose is written only on the way back.
    if RL_ON and target != "home" and not _rl_ready():
        with _odom_lock:
            _rlp = (_p5_odom["x"], _p5_odom["y"], _p5_odom["theta"])
        _rlok, _rlnote = _rl_build_map(_rlp)
        event("P5 RL map: %s" % _rlnote, "k" if _rlok else "w")
        if not _rlok:
            event("P5 RL: no map - the return will run open-loop, exactly as "
                  "it did before", "w")
    # ── HOME RETRACE: drive backward along stored outbound path ──
    if RETRACE_HOME and target=="home" and len(_p5_retrace)>0:
        ret = list(reversed(_p5_retrace))
        _p5_retrace.clear()
        event(f"P5 HOME RETRACE: {len(ret)} segments backward","k")
        # The dock squared the rover up after the legs finished, and that
        # turn is not part of the route. Replaying the legs from the squared
        # heading drives them ~50 deg off course - which is how a run with
        # every turn inside 2 deg still ended 784mm from HOME. Put the
        # heading back first. This is a turn, not a leg: still two joints.
        _rt = _p5_retrace_meta.pop("theta", None)
        if _rt is not None:
            with _odom_lock:
                _cur_th = _p5_odom["theta"]
            _un = _m.degrees(_rt - _cur_th)
            _un = ((_un + 180.0) % 360.0) - 180.0
            if abs(_un) > 3.0:
                event("P5 retrace: undoing the dock's square-up (%+.0f deg) "
                      "to get back on the outbound heading" % _un, "k")
                if _turn_checked("unsquare", _un) is None:
                    _stp(); return False
        for i,(td,dd) in enumerate(ret):
            event(f"  ret[{i}]: bwd {dd:.0f}mm then undo turn {-td:+.0f}°","i")
        for i,(td,dd) in enumerate(ret):
            if stop_requested: _stp(); return False
            mk=marker_copy("home")
            if mk and mk.get("locked") and float(mk["dist"])<=_stop_at:
                _stp(); event(f"P5 ARRIVED HOME during retrace","k")
                return True
            event(f"P5 ret[{i}/{len(ret)}]: bwd {dd:.0f}mm","i")
            mm_done,reason=_fwd(dd,"home",rev=True)
            #_p5_odom_update(0, -mm_done)  # handled by odom_loop
            event(f"P5 ret[{i}] bwd {mm_done:.0f}mm reason={reason}","i")
            if reason=="STOP": return False
            # Undo the turn to restore heading. Measured by LiDAR and written
            # back into odom, and if it falls short we STOP: driving the next
            # leg on a heading known to be wrong is what put the rover
            # outside the arena (a 22deg shortfall, then 705mm on it).
            if abs(td)>2:
                _actual_ret = _turn_checked("ret%d" % i, -td)
                if _actual_ret is None or abs(_actual_ret - (-td)) > 12.0:
                    _stp()
                    event("P5 retrace: undo-turn got %s of %+.0f - STOPPING "
                          "rather than driving on a wrong heading"
                          % (("%+.0f" % _actual_ret) if _actual_ret is not None
                             else "nothing", -td), "e")
                    return False
                time.sleep(0.4)
            if reason=="ARRIVED":
                _stp(); event(f"P5 ARRIVED HOME after undo turn","k"); return True
            mk=marker_copy("home")
            if mk and mk.get("locked") and float(mk["dist"])<=_stop_at:
                _stp(); event(f"P5 ARRIVED HOME","k"); return True
        _stp()
        # FINAL HOME CORRECTION. The old block here drove toward HOME up to
        # three times without ever fixing its heading, so with a 22deg error it
        # just moved sideways and the gap went 473 -> 384 -> 428, ending outside
        # the arena. That is the same bearing-chasing mistake the dock had, so
        # use the dock's fixed logic: square up, then one straight nudge.
        _face_and_drive("home")
        _stp()
        event("P5 retrace done - HOME (squared)", "k")
        return True

    # ===== AUTONOMOUS REPLANNING NAVIGATION (claude 2026-08-15) ==============
    # Was: plan ONE A* route, flatten it into a fixed list of (turn, distance)
    # segments, drive them blind. Two failure modes:
    #   1. anything seen AFTER planning was ignored - the rover drove the stale plan
    #   2. every turn error compounded into all later segments, because the whole
    #      path was dead-reckoned from the pose held at plan time
    # Now: sense -> plan -> take ONE step -> repeat. plan_route() is
    # robot-relative (start is always (0,0)) and rebuilds its obstacle set from
    # the live scan, so each replan self-corrects heading drift AND picks up
    # whatever is new. Stride adapts: long strides when the direct line is clear
    # (a clear run behaves as it always has), short careful steps while avoiding.
    def _autonav(tgt):
        t_start=time.time(); steps=0; noroute=0; turn_tries=0
        while True:
            if stop_requested: _stp(); return False
            if time.time()-t_start > AUTONAV_TIMEOUT_S:
                _stp(); event(f"P5 AUTONAV timeout after {steps} steps","e"); return False
            mk=marker_copy(tgt)
            if mk and mk.get("locked") and float(mk["dist"])<=_stop_at:
                _stp(); event(f"P5 AUTONAV reached {tgt.upper()} in {steps} steps","k"); return True
            r=plan_route(tgt)
            with lock:
                path=list(S.get("route_path",[]))
                nblocked=len(S.get("blocked_points",[]))
            if (not r.get("ok")) or len(path)<2:
                noroute+=1; _stp()
                if noroute>=AUTONAV_NOROUTE_TRIES:
                    event(f"P5 NO SAFE ROUTE to {tgt.upper()} after {noroute} rescans - holding","e")
                    return False
                event(f"P5 no route ({r.get('msg','?')}) - rescan {noroute}/{AUTONAV_NOROUTE_TRIES}","w")
                time.sleep(0.6); continue
            noroute=0
            wp=path[1]
            bearing=_m.degrees(_m.atan2(wp["x"], wp["y"]))   # robot frame: +y forward
            leg=_m.hypot(wp["x"], wp["y"])
            clear=(nblocked==0)
            stride=AUTONAV_STEP_CLEAR_MM if clear else AUTONAV_STEP_NEAR_MM
            step=min(leg, stride)
            # don't chop the last approach into crumbs
            if mk and mk.get("locked") and (float(mk["dist"])-_stop_at) <= stride:
                step=leg
            if step<25:
                _stp(); event(f"P5 AUTONAV at waypoint, handing to final approach","k"); return True
            steps+=1
            _tag="CLEAR" if clear else f"AVOID({nblocked})"
            event(f"P5 step[{steps}] {_tag} bearing {bearing:+.0f}deg leg {leg:.0f}mm -> drive {step:.0f}mm","i")
            _act=0.0
            if abs(bearing) > AUTONAV_TURN_TOL_DEG:
                _act=_spin(bearing)
                time.sleep(0.3)
                # TURN FOLLOWER. The turn primitive closes on the IMU, but what
                # actually matters is the bearing to the next waypoint, and that
                # is only true in the frame we are in AFTER turning. So replan
                # and re-measure before committing to a drive leg: a few degrees
                # of turn error, driven for a full stride, is exactly how a
                # small heading slip became a whole leg of lateral drift.
                turn_tries += 1
                r2=plan_route(tgt)
                with lock: path2=list(S.get("route_path",[]))
                if r2.get("ok") and len(path2)>=2:
                    b2=_m.degrees(_m.atan2(path2[1]["x"], path2[1]["y"]))
                    if abs(b2) > AUTONAV_TURN_TOL_DEG:
                        if turn_tries < AUTONAV_TURN_TRIES:
                            event(f"P5 step[{steps}] still {b2:+.0f}deg off after turn - re-aiming ({turn_tries}/{AUTONAV_TURN_TRIES})","w")
                            if tgt!="home" and abs(_act)>0.5: _p5_retrace.append((_act,0.0))
                            continue
                        # do not spin forever over a few degrees: drive the
                        # short stride so the next replan gets a fresh look
                        event(f"P5 step[{steps}] {b2:+.0f}deg off after {turn_tries} re-aims - taking a short step","w")
                        step=min(step, AUTONAV_STEP_NEAR_MM)
                turn_tries=0
            else:
                turn_tries=0
            mm_done,reason=_fwd(step,tgt)
            if tgt!="home": _p5_retrace.append((_act, mm_done))
            event(f"P5 step[{steps}] drove {mm_done:.0f}mm reason={reason}","i")
            if reason=="ARRIVED": _stp(); return True
            if reason=="STOP": return False
            if reason=="NO_ENC":
                _stp(); event("P5 AUTONAV: encoders unavailable","e"); return False
            if reason=="BLOCKED":
                # front guard tripped mid-step: back off so the replan has room
                event(f"P5 front guard - backing off {AUTONAV_BACKOFF_MM:.0f}mm and replanning","w")
                _b,_ = _fwd(AUTONAV_BACKOFF_MM,tgt,rev=True)
                if tgt!="home": _p5_retrace.append((0.0, -_b))
                time.sleep(0.3); continue
            time.sleep(0.2)

    # ===== DIAMOND ROUTE - 2 joints out, 2 joints back (operator spec) =======
    # Planning lives at module level (dia_plan) so the dashboard can preview the
    # exact same route without driving. This function only EXECUTES a plan.
    DIAMOND_ROUTE = True

    def _dia_verify(tag, leg_mm):
        """LiDAR check AFTER the turn, before committing to the leg."""
        time.sleep(0.35)
        try:
            pts = scan_points()
        except Exception:
            return True
        tc = TARGET_COORDS.get(target)
        half = DIA_ROBOT_R + 35.0
        worst = None
        for p in pts:
            x = p.get("x"); y = p.get("y")     # robot-relative: +y forward, +x right
            if x is None or y is None or y <= 0 or y > leg_mm:
                continue
            if abs(x) > half:
                continue
            if tc:
                wx = p.get("wx"); wy = p.get("wy")
                if wx is not None and math.hypot(wx - tc["x"], wy - tc["y"]) < DIA_TARGET_EXCL:
                    continue
            if worst is None or y < worst:
                worst = y
        if worst is not None:
            event("P5 %s: LiDAR sees something %.0fmm ahead inside the %.0fmm leg"
                  " - STOPPING" % (tag, worst, leg_mm), "e")
            return False
        event("P5 %s: LiDAR verified clear for %.0fmm" % (tag, leg_mm), "k")
        return True


    def _gridnav(tgt):
        """Drive a grid-A* route when the fixed diamond shape cannot fit.

        The diamond is 2 legs / 1 joint with only L1, L2 and side free - a
        3-parameter family.  Today's obstacle needed 4 legs / 3 joints, so the
        diamond REFUSED and the rover stranded at the zone.  That was never a
        geometry problem: grid A* finds the same layout in 4ms with 163mm of
        clearance.  A* has no shape at all, so it refuses only when the free
        space is genuinely disconnected - which is what "judges can put the
        obstacle anywhere" actually requires.
        """
        try:
            import fpms_planner_grid as _gp
        except Exception as _e:
            event("P5 gridnav: planner unavailable (%s)" % _e, "e")
            return False
        tc = TARGET_COORDS.get(tgt)
        if not tc:
            return False
        with _odom_lock:
            _sx, _sy, _sth = _p5_odom["x"], _p5_odom["y"], _p5_odom["theta"]
        obs = []
        try:
            obs = [(float(o[0]), float(o[1]), float(o[2]))
                   for o in dia_obstacles(tgt)]
        except Exception:
            pass
        try:
            r = _gp.plan_route((_sx, _sy), (tc["x"], tc["y"]), obstacles=obs)
        except Exception as _e:
            event("P5 gridnav: plan failed (%s)" % _e, "e")
            return False
        if not r.ok or len(r.waypoints) < 2:
            event("P5 gridnav: %s" % r.reason, "e")
            with lock:
                MISSION["last_error"] = "gridnav: %s" % r.reason
            return False
        event("P5 GRIDNAV %s: %d waypoint(s), clearance %.0fmm, %.1fms (%s)"
              % (tgt.upper(), len(r.waypoints),
                 r.diag.get("clearance_mm", -1), r.diag.get("total_ms", -1),
                 r.reason), "k")
        try:
            with lock:
                S["route_path"] = [{"x": float(p[0]) - _sx,
                                    "y": float(p[1]) - _sy}
                                   for p in r.waypoints]
                S["route_msg"] = "GRIDNAV %s" % r.reason
        except Exception:
            pass
        # drive waypoint to waypoint, re-reading pose each time so a turn that
        # lands a degree out is corrected by the NEXT bearing, not compounded
        for _i, (_wx, _wy) in enumerate(r.waypoints[1:], 1):
            if stop_requested:
                _stp(); return False
            with _odom_lock:
                _cx, _cy, _cth = _p5_odom["x"], _p5_odom["y"], _p5_odom["theta"]
            _dx, _dy = _wx - _cx, _wy - _cy
            _dist = _m.hypot(_dx, _dy)
            if _dist < 20.0:
                continue
            _brg = _m.degrees(_m.atan2(_dx, _dy))       # 0=+Y, +ve clockwise
            _turn = _wrap180(_brg - _m.degrees(_cth))
            _act = 0.0
            if abs(_turn) >= 2.0:
                _parts = ([_turn] if abs(_turn) <= TURN_SPLIT_DEG
                          else [_turn / 2.0, _turn / 2.0])
                for _p in _parts:
                    _r2 = _turn_checked("grid%d" % _i, _p)
                    if _r2 is None:
                        _stp(); return False
                    _act += _r2
            event("P5 gridnav leg %d/%d: turn %+.0f, drive %.0fmm"
                  % (_i, len(r.waypoints) - 1, _turn, _dist), "i")
            _mm, _rs = _fwd(_dist, tgt)
            if tgt != "home":
                _p5_retrace.append((_act, _mm))
            if _rs == "ARRIVED":
                _stp(); return True
            if _rs in ("STOP", "NO_ENC"):
                _stp(); return False
            if _rs == "BLOCKED":
                event("P5 gridnav: blocked mid-leg - replanning from here", "w")
                _stp()
                return _gridnav(tgt)
        _stp()
        return True

    def _sr_face(target_x, target_y, tag):
        """Turn until we face a POINT, and make the LiDAR confirm it."""
        for k in range(1, SR_FACE_TRIES + 1):
            with _odom_lock:
                cx, cy, cth = _p5_odom["x"], _p5_odom["y"], _p5_odom["theta"]
            want = _m.degrees(_m.atan2(target_x - cx, target_y - cy))
            err = _wrap180(want - _m.degrees(cth))
            if abs(err) <= SR_FACE_TOL_DEG:
                event("  %s: facing (%.0f,%.0f), err %+.1f deg - confirmed"
                      % (tag, target_x, target_y, err), "k")
                return True
            if abs(err) < SR_MIN_TURN_DEG:
                return True
            # Split a big turn. Measured today: on an +85 deg turn the gyro
            # said +77 and the LiDAR said +59 - an 18 deg disagreement, which
            # sent the correction loop hunting (+59, +29, -8, +8) and left the
            # rover pointing 46 deg off the zone. On every SMALL turn the same
            # day the two agreed to 1-3 deg. So never ask for more than
            # SR_SPLIT_DEG at once.
            # Split into as MANY parts as needed. This used to be
            # [err/2, err/2], so a 101 deg turn became two 50.5 deg commands -
            # both far above the 30 deg limit it claimed to enforce.
            _n = max(1, int(_m.ceil(abs(err) / SR_SPLIT_DEG)))
            parts = [err / _n] * _n
            event("  %s: %+.0f deg to face (%.0f,%.0f) [try %d/%d]%s"
                  % (tag, err, target_x, target_y, k, SR_FACE_TRIES,
                     "" if len(parts) == 1 else " - split into 2"), "k")
            for _p in parts:
                if _turn_checked(tag, _p) is None:
                    return False
        with _odom_lock:
            cth = _p5_odom["theta"]
        event("  %s: could not confirm heading after %d tries"
              % (tag, SR_FACE_TRIES), "e")
        return False

    def _simple_out(tgt):
        """Steps 1-5: plan, small left turn, forward, face the zone, forward."""
        tc = TARGET_COORDS.get(tgt)
        if not tc:
            return False
        gx, gy = float(tc["x"]), float(tc["y"])
        with _odom_lock:
            sx, sy = _p5_odom["x"], _p5_odom["y"]
        try:
            obs = [(float(o[0]), float(o[1]), float(o[2]))
                   for o in dia_obstacles(tgt)]
        except Exception:
            obs = []
        # Wipe the recorded route FIRST. These values drive the return, and a
        # run that aborted partway used to leave stale distances behind - the
        # rover would then reverse a leg it never drove.
        for _k in ("turn1", "leg1", "turn2", "leg5", "mid"):
            _sr_meta.pop(_k, None)
        mx, my = sr_pick_mid(sx, sy, gx, gy, obs)
        event("P5 ROUTE %s: mid (%.0f,%.0f) then zone (%.0f,%.0f) | %d obstacle(s)"
              % (tgt.upper(), mx, my, gx, gy, len(obs)), "k")
        try:
            with lock:
                S["route_path"] = [{"x": 0.0, "y": 0.0},
                                   {"x": mx - sx, "y": my - sy},
                                   {"x": gx - sx, "y": gy - sy}]
                S["route_msg"] = "ROUTE %s: out-left then face the zone" % tgt.upper()
        except Exception:
            pass

        # --- 2. turn outwards, just a little, to the LEFT
        with _odom_lock:
            _th_before = _p5_odom["theta"]
        if not _sr_face(mx, my, "step2 turn-out"):
            return False
        with _odom_lock:
            _sr_meta["turn1"] = _m.degrees(_p5_odom["theta"] - _th_before)
        # --- 3. go forwards
        d1 = _m.hypot(mx - sx, my - sy)
        _sr_meta["leg1"] = 0.0        # so a skipped leg cannot replay a stale one
        if d1 > SR_MIN_LEG_MM:
            mm, rs = _fwd(d1, tgt, duty=SR_DRIVE_DUTY)
            _sr_meta["leg1"] = mm
            event("P5 ROUTE step3: forward %.0f/%.0fmm (%s)" % (mm, d1, rs), "i")
            _rl_observe_here("after leg1")
            if rs in ("STOP", "NO_ENC"):
                return False
        # --- 4. turn SLOWLY to face the MIDDLE OF THE ZONE (not "forward")
        with _odom_lock:
            _th_before2 = _p5_odom["theta"]
        if not _sr_face(gx, gy, "step4 face-zone"):
            return False
        with _odom_lock:
            _sr_meta["turn2"] = _m.degrees(_p5_odom["theta"] - _th_before2)
        # --- 5. forward, FULL STOP 30mm short of the zone centre
        with _odom_lock:
            cx, cy = _p5_odom["x"], _p5_odom["y"]
        gap = _m.hypot(gx - cx, gy - cy) - SR_ZONE_STOP_MM
        driven = 0.0
        if gap > SR_MIN_LEG_MM:
            # Stop when the CHASSIS is SR_ZONE_STOP_MM from whatever is
            # ahead. The LiDAR is LIDAR_TO_FRONT behind the nose, so the sensor
            # reads that much more.
            driven, rs = _fwd(gap, tgt, arrive=False, duty=SR_APPROACH_DUTY,
                              stop_front=SR_ZONE_STOP_MM + LIDAR_TO_FRONT)
            event("P5 ROUTE step5: forward %.0f/%.0fmm, stopping %.0fmm short (%s)"
                  % (driven, gap, SR_ZONE_STOP_MM, rs), "i")
            if rs in ("STOP", "NO_ENC"):
                return False
        _stp()
        _sr_meta["leg5"] = driven
        _sr_meta["mid"] = (mx, my)      # the corridor we came out through
        _rl_observe_here("at zone")
        with _odom_lock:
            fx, fy, fth = _p5_odom["x"], _p5_odom["y"], _p5_odom["theta"]
        event("P5 ROUTE: AT ZONE (%.0f,%.0f) hdg %+.0f, %.0fmm from centre"
              % (fx, fy, _m.degrees(fth), _m.hypot(gx - fx, gy - fy)), "k")
        return True

    def _sr_turn(deg, tag):
        """One turn, split so nothing large is ever commanded in one go."""
        if abs(deg) < SR_MIN_TURN_DEG:
            return True
        _n = max(1, int(_m.ceil(abs(deg) / SR_SPLIT_DEG)))
        parts = [deg / _n] * _n
        event("  %s: %+.0f deg%s" % (tag, deg,
              "" if len(parts) == 1 else " (split into %d)" % len(parts)), "k")
        for _p in parts:
            if _turn_checked(tag, _p) is None:
                return False
        return True

    def _sr_reverse(mm, tag):
        """Reverse a measured distance, retrying if the rear guard shortens it."""
        want = float(mm)
        done = 0.0
        for _try in range(1, 4):
            left = want - done
            if left < SR_MIN_LEG_MM:
                break
            got, rs = _fwd(left, "home", rev=True, arrive=False,
                           duty=SR_DRIVE_DUTY)
            done += got
            event("P5 ROUTE %s: reversed %.0f/%.0fmm (%s)"
                  % (tag, done, want, rs), "i")
            if rs in ("STOP", "NO_ENC"):
                return False
            if got < 15.0:
                # Blocked and not moving. STOP - do not nudge blind, that is
                # what swung the tail into the obstacle last time.
                event("P5 ROUTE %s: BLOCKED with %.0fmm to go - stopping"
                      % (tag, want - done), "e")
                return False
        return True

    def _smart(tgt_name, gx, gy):
        """Measure, see, plan, drive ONE leg, replan. The obstacle can be
        anywhere and can move; the goal is a coordinate, not a script."""
        if not (SMART_OK and SMART_ON):
            return None
        if not _rl_ready():
            event("P5 SMART: no map - refusing to navigate on dead reckoning",
                  "e")
            return None
        t0 = time.time()
        _turns = 0
        _noprog = 0
        _lost = 0

        def _recover(mode, back_rev, note=""):
            """Diagnose, act, escalate. Returns True if worth another look."""
            if not AGENT_ON:
                return False
            if _AGENT.get("recoveries", 0) >= AGENT_MAX_RECOVERY:
                event("P5 AGENT: out of recoveries (%d) - stopping on '%s' "
                      "rather than thrashing"
                      % (_AGENT["recoveries"], mode), "e")
                return False
            _AGENT["recoveries"] = _AGENT.get("recoveries", 0) + 1
            _AGENT["last"] = mode
            _n = _AGENT["recoveries"]

            if mode == "no_route":
                # Movement can open a blocked ROUTE. It can never unbury a
                # blocked GOAL, so do not shuffle about pretending it might.
                _buried = ("goal (" in note
                           and ("unreachable" in note or "is blocked" in note))
                if _buried and _n % 2 == 0:
                    event("P5 AGENT [%d]: the GOAL itself is blocked, not the "
                          "route - moving cannot fix that. Stopping." % _n, "e")
                    return False
                if _n % 2 == 1:
                    # One flickering return can close a gap that is open. The
                    # scan is re-read from scratch on the next leg anyway, so
                    # simply looking again is the cheapest thing that works.
                    event("P5 AGENT [%d]: no route - looking again before "
                          "believing it" % _n, "w")
                    time.sleep(0.6)
                    return True
                event("P5 AGENT [%d]: still no route - backing off %.0fmm to "
                      "see round it" % (_n, AGENT_BACKOFF_MM), "w")
                _bm, _brs = _fwd(AGENT_BACKOFF_MM, tgt_name, rev=(not back_rev),
                                 arrive=False, duty=SR_DRIVE_DUTY)
                _stp()
                return _brs not in ("STOP", "NO_ENC")

            if mode == "blocked":
                if _n % 2 == 1:
                    # The space we came from is known good - we were just in
                    # it - so retreating is the safe direction.
                    event("P5 AGENT [%d]: blocked - backing off %.0fmm the way "
                          "we came" % (_n, AGENT_BACKOFF_MM), "w")
                    _bm, _brs = _fwd(AGENT_BACKOFF_MM, tgt_name,
                                     rev=(not back_rev), arrive=False,
                                     duty=SR_DRIVE_DUTY)
                    _stp()
                    return _brs not in ("STOP", "NO_ENC")
                event("P5 AGENT [%d]: still blocked - turning %.0f to try a "
                      "different line" % (_n, AGENT_TURN_DEG), "w")
                _ok = _sr_turn(AGENT_TURN_DEG if _n % 4 < 2 else -AGENT_TURN_DEG,
                               "agent%d" % _n)
                _stp()
                return _ok

            return False
        event("P5 SMART: navigating to %s (%.0f,%.0f) - replanning every leg"
              % (tgt_name.upper(), gx, gy), "k")

        _rev_last = False
        for _st in range(SMART_MAX_STEPS):
            # _fwd and yaw_spin both honour stop_requested, so STOP always
            # reaches the rover - but only once it is already moving. Between
            # legs we settle the LiDAR and plan, and STOP was not looked at in
            # that window. Look at it here so it is obeyed immediately.
            if stop_requested:
                event("P5 SMART: STOP", "w")
                return False
            if time.time() - t0 > SMART_TIMEOUT_S:
                event("P5 SMART: out of time after %d legs" % _st, "e")
                return False

            # ---- 1. MEASURE. Never plan from a pose we have not checked.
            if _st > 0:
                _fok, _ = _rl_fix("smart leg %d" % _st)
                if _fok:
                    _lost = 0
                else:
                    _lost += 1
                    if AGENT_ON and _lost >= AGENT_LOST_LEGS:
                        # The pose is what everything else is built on. Do not
                        # drive on one we cannot verify - that is how the rover
                        # ended up believing it was at y = -378.
                        _rok, _rnote = _agent_relocalise()
                        event("P5 AGENT relocalise: %s" % _rnote,
                              "k" if _rok else "e")
                        if not _rok:
                            event("P5 AGENT: lost, and a wide search did not "
                                  "find it either - stopping rather than "
                                  "driving on a pose I cannot verify", "e")
                            return False
                        _lost = 0
            pose = _smart_pose()
            if not _rl_in_arena(pose[0], pose[1]):
                event("P5 SMART: pose (%.0f,%.0f) is outside the arena - the "
                      "rover cannot be there. Stopping rather than driving on "
                      "a number that cannot be true." % (pose[0], pose[1]), "e")
                return False

            _rem = _m.hypot(gx - pose[0], gy - pose[1])
            if _rem <= SMART_ARRIVE_MM:
                event("P5 SMART: ARRIVED at %s - %.0fmm from (%.0f,%.0f) after "
                      "%d legs" % (tgt_name.upper(), _rem, gx, gy, _st), "k")
                return True

            # ---- 2. SEE. Live scan, so a moved obstacle stops mattering.
            _obs = _smart_obstacles(pose)
            _keep = _smart_keepouts()

            # ---- 3. PLAN. A* over the costmap, every single leg.
            try:
                _res = _SC.plan(pose, (gx, gy), _obs, _keep)
            except Exception as _pe:
                event("P5 SMART: planner error: %s" % _pe, "e")
                return False
            _SMART["plans"] = _SMART.get("plans", 0) + 1
            if not _res.get("ok"):
                event("P5 SMART: no route - %s" % _res.get("note", "?"), "w")
                if _recover("no_route", _rev_last, _res.get("note", "")):
                    continue
                event("P5 SMART: no route, and recovery did not open one", "e")
                return False
            _path = list(_res.get("path") or [])
            if len(_path) < 2:
                event("P5 SMART: empty route - %s" % _res.get("note", "?"), "e")
                return False
            _nx, _ny = _path[1]
            event("P5 SMART leg %d: %.0fmm to go, %d legs planned, %s "
                  "[%d scan pts, %d keepouts]"
                  % (_st + 1, _rem, len(_path) - 1, _res.get("note", ""),
                     len(_obs), len(_keep)), "k")

            # ---- 4. DRIVE ONE LEG.
            _lx, _ly = _nx - pose[0], _ny - pose[1]
            _leg = _m.hypot(_lx, _ly)
            _brg = _wrap180(_m.degrees(_m.atan2(_lx, _ly))
                            - _m.degrees(pose[2]))

            # RULE: never turn around - reverse if that turns less.
            _rev = abs(_brg) > SMART_REVERSE_DEG
            _aim = (_brg - 180.0 if _brg > 0 else _brg + 180.0) if _rev else _brg

            if abs(_aim) > SMART_TURN_TOL_DEG:
                # RULE: a turn must earn its keep.
                if _turns >= SMART_MAX_TURNS:
                    event("P5 SMART: turn budget spent (%d turns, no progress) "
                          "- stopping rather than orbiting" % _turns, "e")
                    return False
                if not _sr_turn(_aim, "smart%d aim" % (_st + 1)):
                    return False
                _turns += 1
                _stp()

            _cap = SMART_STEP_NEAR_MM if _rem < SMART_NEAR_MM else SMART_STEP_MM
            _want = max(0.0, min(_leg, _cap))
            if _want < 25.0:
                # The next waypoint is on top of us; take the one after it.
                _want = min(_cap, max(60.0, _rem))
            _rev_last = _rev
            _mm, _rs = _fwd(_want, tgt_name, rev=_rev, arrive=False,
                            duty=SR_DRIVE_DUTY)
            _SMART["legs"] = _SMART.get("legs", 0) + 1
            event("P5 SMART leg %d: %s %.0f/%.0fmm (%s)"
                  % (_st + 1, "reversed" if _rev else "drove", _mm, _want, _rs),
                  "i")
            _stp()
            if _rs in ("STOP", "NO_ENC"):
                event("P5 SMART: stopped", "w")
                return False
            if _mm > 20.0:
                _turns = 0        # real progress re-earns the turn budget
                _noprog = 0
            else:
                # Replanning against an obstacle that is not moving achieves
                # nothing. Without this the rover sat through all 28 legs
                # before admitting it was stuck.
                _noprog += 1
                if _noprog >= SMART_NOPROGRESS_LEGS:
                    if _recover("blocked", _rev):
                        _noprog = 0
                        continue
                    event("P5 SMART: %d legs with no progress - the way is "
                          "blocked and recovery did not open it. Stopping."
                          % _noprog, "e")
                    return False
            # A BLOCKED leg is not a failure: the next plan sees the thing
            # that blocked us, because the scan is re-read from scratch.

        event("P5 SMART: %d legs without arriving - stopping honestly"
              % SMART_MAX_STEPS, "e")
        return False

    def _simple_home():
        """REVERSE THE ODOMETRY OF THE WAY OUT.

            out:  turn1 -> drive1 -> turn2 -> drive2
            back: reverse drive2 -> undo turn2 -> reverse drive1 -> undo turn1

        Two reverses, two turns. The corridor is clear by construction - the
        rover drove it forwards a moment ago - which is what every previous
        return failed to guarantee.
        """
        hx = float(TARGET_COORDS["home"]["x"])
        hy = float(TARGET_COORDS["home"]["y"])
        leg2 = float(_sr_meta.get("leg5", 0.0))
        leg1 = float(_sr_meta.get("leg1", 0.0))
        t2 = float(_sr_meta.get("turn2", 0.0))
        t1 = float(_sr_meta.get("turn1", 0.0))
        event("P5 ROUTE home: reversing the way out - back %.0fmm, undo %+.0f, "
              "back %.0fmm, undo %+.0f" % (leg2, -t2, leg1, -t1), "k")

        # --- 8. reverse drive2, back to the mid point.
        # A BLOCKED leg here must NOT end the mission. The guard stopping us is
        # correct - something really was behind - but after undoing turn2 the
        # rover points down a DIFFERENT line (the long leg home), which may be
        # perfectly clear. Aborting here is what left it stranded at the zone
        # having "just gone straight back and stopped".
        if leg2 > SR_MIN_LEG_MM:
            if not _sr_reverse(leg2, "step8 back off leg2"):
                event("P5 ROUTE: step8 blocked - carrying on to the turn, the "
                      "next leg runs down a different line", "w")
        _stp()
        _rl_fix("after step8")
        # --- 9. undo turn2, so the tail lies along leg1
        if not _sr_turn(-t2, "step9 undo turn2"):
            _stp()
            return False
        _stp()
        _rl_fix("after step9")
        # --- 10. reverse drive1, back to the start box. Same rule: a block
        # here stops the reversing but we still square up and report honestly,
        # rather than throwing a mission error and leaving the rover skewed.
        if leg1 > SR_MIN_LEG_MM:
            if not _sr_reverse(leg1, "step10 back down leg1"):
                event("P5 ROUTE: step10 blocked - squaring up where we are", "w")
        _stp()
        _rl_fix("after step10")
        # --- 11. undo turn1, facing forward again
        _sr_turn(-t1, "step11 undo turn1")
        _stp()
        _rl_fix("after step11")
        # --- 11c. CLOSE THE LOOP. Everything above reverses ODOMETRIC
        # distances, so it inherits whatever error the outbound accumulated.
        # On 2026-08-25 that was ~400mm and the rover finished believing it
        # was at y=-378, outside the arena. Measure where we actually are and
        # drive the REMAINDER, rather than trusting the stored legs.
        if RL_ON and _rl_ready():
            _cturns = 0
            for _cl in range(RL_HOME_TRIES):
                _clok, _ = _rl_fix("home close %d" % (_cl + 1))
                if not _clok:
                    event("P5 RL: cannot measure the pose - leaving the "
                          "approach open-loop rather than driving on a guess",
                          "w")
                    break
                with _odom_lock:
                    _cx, _cy, _cth = (_p5_odom["x"], _p5_odom["y"],
                                      _p5_odom["theta"])
                _cdx = hx - _cx
                _cdy = hy - _cy
                _crem = _m.hypot(_cdx, _cdy)
                if _crem <= RL_HOME_TOL_MM:
                    event("P5 RL: %.0fmm from the dock point - close enough"
                          % _crem, "k")
                    break
                _cbrg = _wrap180(_m.degrees(_m.atan2(_cdx, _cdy))
                                 - _m.degrees(_cth))

                # RULE: NEVER TURN AROUND. If home is behind us, back toward
                # it. Turning 148 deg is five or six arcs on this chassis and
                # is what left the rover pirouetting beside the obstacle.
                _crev = abs(_cbrg) > RL_REVERSE_DEG
                if _crev:
                    _caim = _cbrg - 180.0 if _cbrg > 0 else _cbrg + 180.0
                else:
                    _caim = _cbrg
                event("P5 RL close %d: %.0fmm to go, bearing %+.0f - %s"
                      % (_cl + 1, _crem, _cbrg,
                         ("reversing (aim %+.0f), not turning %.0f around"
                          % (_caim, _cbrg)) if _crev else "driving forward"),
                      "k")

                if abs(_caim) > SR_FACE_TOL_DEG:
                    # RULE: a turn must earn its keep.
                    if _cturns >= RL_MAX_TURNS:
                        event("P5 RL: turn budget spent (%d) - stopping rather "
                              "than orbiting the dock" % _cturns, "w")
                        break
                    if not _sr_turn(_caim, "step11c aim home"):
                        break
                    _cturns += 1
                _stp()
                _cstep = min(_crem, RL_HOME_MAX_STEP_MM)
                _cmm, _crs = _fwd(_cstep, "home", rev=_crev, arrive=False,
                                  duty=SR_DRIVE_DUTY)
                event("P5 RL close %d: %s %.0f/%.0fmm (%s)"
                      % (_cl + 1, "reversed" if _crev else "drove",
                         _cmm, _cstep, _crs), "i")
                _stp()
                if _crs in ("STOP", "NO_ENC"):
                    break
                if _cmm > 20.0:
                    _cturns = 0        # a real drive re-earns the turn budget
                elif _crs in ("BLOCKED", "FRONTSTOP"):
                    # RULE: if a direction is blocked, try the other one. The
                    # guard is right - something IS there - but standing still
                    # 400mm from home is not an answer.
                    _cmm2, _crs2 = _fwd(min(200.0, _crem), "home",
                                        rev=not _crev, arrive=False,
                                        duty=SR_DRIVE_DUTY)
                    event("P5 RL close %d: %s blocked, tried the other way: "
                          "%s %.0fmm (%s)"
                          % (_cl + 1, "reverse" if _crev else "forward",
                             "drove" if _crev else "reversed", _cmm2, _crs2),
                          "i")
                    _stp()
                    if _crs2 in ("STOP", "NO_ENC"):
                        break
        # --- 11a. settle back into the box. The rover arrives on the box edge;
        # the operator wants it a further 200mm back, properly inside.
        if SR_FINAL_BACK_MM > SR_MIN_LEG_MM:
            _bm, _brs = _fwd(SR_FINAL_BACK_MM, "home", rev=True, arrive=False,
                             duty=SR_DRIVE_DUTY)
            event("P5 ROUTE step11a: settled %.0f/%.0fmm back into the box (%s)"
                  % (_bm, SR_FINAL_BACK_MM, _brs), "i")
        # --- 11b. square to the arena, using whatever heading we ended on
        with _odom_lock:
            cth = _p5_odom["theta"]
        sq = _wrap180(0.0 - _m.degrees(cth))
        if abs(sq) > SR_FACE_TOL_DEG:
            _sr_turn(sq, "step11 square")
        _stp()
        with _odom_lock:
            fx, fy, fth = _p5_odom["x"], _p5_odom["y"], _p5_odom["theta"]
        event("P5 ROUTE: HOME (%.0f,%.0f) hdg %+.0f, %.0fmm from the dock point"
              % (fx, fy, _m.degrees(fth), _m.hypot(hx - fx, hy - fy)), "k")
        if not _rl_in_arena(fx, fy):
            event("P5 ROUTE: pose (%.0f,%.0f) is OUTSIDE the arena - the rover "
                  "cannot be there, so this HOME report is not trustworthy. "
                  "Re-place the rover in the box and RESET ODOM before the "
                  "next run." % (fx, fy), "e")
        if RL_ON:
            event("P5 RL: %d fixes accepted, %d rejected, map %d pts"
                  % (_RL.get("fixes", 0), _RL.get("rejects", 0),
                     len(_RL["cloud"]) if _RL.get("cloud") is not None else 0),
                  "k")
        return True

    def _diamond(tgt):
        plan = dia_plan(tgt)
        if not plan.get("ok"):
            # A refusal mid-mission strands the rover. Retreat a little the
            # way we came - which is known clear, we just drove it - and try
            # once more. The geometry often opens up with a bit more room.
            event("P5 %s" % plan.get("msg", "?"), "w")
            # Move AWAY from the target - that is what opens the geometry up.
            # Which way that is depends on where the rover happens to be
            # facing: after docking it faces AWAY from home, so reversing
            # would push it toward the very obstacle that blocked the route.
            _mkb = marker_copy(tgt)
            _relb = signed_angle(float(_mkb["angle"])) if _mkb else 0.0
            _revb = abs(_relb) <= 90.0
            event("P5 %s: backing off %.0fmm (%s, away from the target) and "
                  "replanning once"
                  % (tgt.upper(), PLAN_BACKOFF_MM,
                     "reverse" if _revb else "forward"), "k")
            _b, _br = _fwd(PLAN_BACKOFF_MM, tgt, rev=_revb)
            time.sleep(DOCK_SETTLE_S)
            event("P5 %s: backed off %.0fmm (%s)" % (tgt.upper(), _b, _br), "i")
            plan = dia_plan(tgt)
        event("P5 %s" % plan.get("msg", "?"), "k" if plan.get("ok") else "e")
        if not plan.get("ok"):
            # The diamond shape cannot express this route. That is NOT the same
            # as no route existing - fall back to grid A*, which has no shape.
            event("P5 %s: diamond shape cannot fit - trying grid A*"
                  % tgt.upper(), "w")
            if _gridnav(tgt):
                return True
            with lock:
                MISSION["last_error"] = plan.get("msg", "no route")
            return False
        with lock:
            S["route_path"] = plan["path"]
            S["route_msg"] = plan["msg"]
        aim = float(plan.get("aim") or 0.0)
        _aim_act = 0.0
        if abs(aim) > 3.0:
            event("P5 DIAMOND: squaring up %+.0f deg to %s first"
                  % (aim, tgt.upper()), "i")
            # A near-180 turn is the one case the scan match can get
            # confidently wrong (it cannot tell +180 from -180), so split it.
            _parts = [aim] if abs(aim) <= TURN_SPLIT_DEG else [aim / 2.0, aim / 2.0]
            if len(_parts) > 1:
                event("P5 DIAMOND: %+.0f deg is near the scan-match 180 deg\n"
                      "         ambiguity - taking it in %d steps"
                      % (aim, len(_parts)), "k")
            for _p in _parts:
                _r = _turn_checked("aim", _p)
                if _r is None:
                    _stp(); return False
                _aim_act += _r
        if plan["mode"] == "dock_only":
            event("P5 already within dock range - skipping the route", "k")
            legs = ()
        elif plan["mode"] == "straight":
            legs = ((0.0, float(plan["reach"]), "straight"),)
        else:
            event("  apex (%.0f,%.0f) handover (%.0f,%.0f) clearance +%.0fmm vs %d obstacles"
                  % (plan["apex"][0], plan["apex"][1], plan["handover"][0],
                     plan["handover"][1], min(plan["clearance"], 9999.0),
                     plan["n_obs"]), "i")
            legs = ((float(plan["turn1"]), float(plan["L1"]), "leg1"),
                    (float(plan["turn2"]), float(plan["L2"]), "leg2"))
        for (_turn, _leg, _tag) in legs:
            if stop_requested:
                _stp(); return False
            _act = 0.0
            if abs(_turn) >= 1.0:
                _act = _turn_checked(_tag, _turn)
                if _act is None:
                    _stp(); return False
            if not _dia_verify(_tag, _leg):
                _stp(); return False
            mm_done, reason = _fwd(_leg, tgt)
            if tgt != "home":
                # Fold the squaring-up turn into leg1's recorded turn. Recording
                # it separately would make the way home THREE segments again;
                # dropping it would leave the retrace unable to undo it, which
                # is one reason "Could not reach home" kept firing.
                _p5_retrace.append((_act + _aim_act, mm_done))
                _aim_act = 0.0
            event("P5 %s: turned %+.0f deg, drove %.0f/%.0fmm (%s)"
                  % (_tag, _act, mm_done, _leg, reason), "i")
            if reason == "ARRIVED":
                _stp(); return True
            if reason in ("STOP", "NO_ENC"):
                _stp(); return False
            if reason == "BLOCKED":
                event("P5 %s: front guard tripped - backing off %.0fmm"
                      % (_tag, AUTONAV_BACKOFF_MM), "w")
                _b, _ = _fwd(AUTONAV_BACKOFF_MM, tgt, rev=True)
                if tgt != "home":
                    _p5_retrace.append((0.0, -_b))
                _stp(); return False
        _stp()
        return True

    # ===== RETURN SEQUENCE (operator-specified) ==============================
    # Going out is untouched; this is only for HOME.
    #   1. turn RIGHT 45   2. all four BACKWARDS past the obstacle's latitude
    #   3. hold, check pose   4. LEFT 45, then LEFT 45 again
    #   5. BACKWARDS again    6. LiDAR docks and squares to 0
    # Reversing while facing h travels along bearing h+180, so this is the same
    # diamond traversed backwards. The legs are SOLVED, not guessed - two
    # unknowns from two equations - so the pair lands on HOME from wherever the
    # dock actually left the rover.
    RET_STANDOFF_MM = 110.0
    RET_POSE_HOLD_S = 1.0

    def _ret_solve(sx, sy, sth_deg):
        h1 = sth_deg + 45.0                 # after step 1
        h2 = h1 - 90.0                      # after step 4
        b1 = math.radians(h1 + 180.0)       # reversing = travel along heading+180
        b2 = math.radians(h2 + 180.0)
        d1 = (math.sin(b1), math.cos(b1))
        d2 = (math.sin(b2), math.cos(b2))
        gx, gy = TARGET_COORDS["home"]["x"], TARGET_COORDS["home"]["y"]
        dx, dy = gx - sx, gy - sy
        dist = math.hypot(dx, dy)
        if dist < 1.0:
            return None
        tx = gx - dx / dist * RET_STANDOFF_MM
        ty = gy - dy / dist * RET_STANDOFF_MM
        det = d1[0] * d2[1] - d1[1] * d2[0]
        if abs(det) < 1e-9:
            return None
        rx, ry = tx - sx, ty - sy
        L1 = (rx * d2[1] - ry * d2[0]) / det
        L2 = (d1[0] * ry - d1[1] * rx) / det
        if L1 <= 20.0 or L2 <= 20.0:
            return None
        apex = (sx + d1[0] * L1, sy + d1[1] * L1)
        hand = (apex[0] + d2[0] * L2, apex[1] + d2[1] * L2)
        return L1, L2, apex, hand

    def _return_home():
        with _odom_lock:
            sx, sy, sth = _p5_odom["x"], _p5_odom["y"], _p5_odom["theta"]
        sol = _ret_solve(sx, sy, math.degrees(sth))
        if not sol:
            event("P5 RETURN: cannot solve the return legs from (%.0f,%.0f)"
                  % (sx, sy), "e")
            return False
        L1, L2, apex, hand = sol
        obs = dia_obstacles("home")
        worst = None
        for (ox, oy, orad) in obs:
            c = min(dia_seg_clear(sx, sy, apex[0], apex[1], ox, oy),
                    dia_seg_clear(apex[0], apex[1], hand[0], hand[1], ox, oy)) \
                - (DIA_ROBOT_R + orad)
            worst = c if worst is None else min(worst, c)
        event("P5 RETURN: +45 | back %.0fmm to apex (%.0f,%.0f) | -45 -45 | "
              "back %.0fmm | dock. %s"
              % (L1, apex[0], apex[1], L2,
                 ("clearance %+.0fmm vs %d obstacles" % (worst, len(obs)))
                 if worst is not None else "no obstacles seen"), "k")
        if worst is not None and worst < 0:
            # The reverse diamond is a FIXED shape - mirror the way out. When an
            # obstacle sits where that shape wants to go it can only refuse, and
            # refusing strands the rover at the zone (observed twice). But the
            # FORWARD planner solves leg lengths and side from live LiDAR, and
            # it had already found a clean route past this very obstacle on the
            # way out. So fall back to it rather than giving up: drive home
            # forwards on a freshly solved diamond.
            event("P5 RETURN: reverse legs would clip an obstacle by %.0fmm - "
                  "planning a fresh diamond home instead" % (-worst), "w")
            if _diamond("home"):
                return _face_and_drive("home")
            event("P5 RETURN: no route home either way - stopping", "e")
            with lock:
                MISSION["last_error"] = "return legs blocked"
            return False
        _ct, _st2 = math.cos(sth), math.sin(sth)

        def _w2r(wx, wy):
            _dx, _dy = wx - sx, wy - sy
            return {"x": _dx * _ct - _dy * _st2, "y": _dx * _st2 + _dy * _ct}

        with lock:
            S["route_path"] = [_w2r(sx, sy), _w2r(apex[0], apex[1]),
                               _w2r(hand[0], hand[1]),
                               _w2r(TARGET_COORDS["home"]["x"],
                                    TARGET_COORDS["home"]["y"])]
            S["route_msg"] = ("RETURN: +45, back %.0f, -90, back %.0f, dock"
                              % (L1, L2))

        # -- 1. turn RIGHT 45 ------------------------------------------------
        event("P5 RETURN step1: turning RIGHT 45", "k")
        if _turn_checked("ret-45R", 45.0) is None:
            _stp(); return False
        # -- 2. all four BACKWARDS to the apex --------------------------------
        event("P5 RETURN step2: all four BACKWARDS %.0fmm" % L1, "k")
        _md, _rs = _fwd(L1, "home", rev=True, arrive=False)
        event("P5 RETURN step2: backed %.0f/%.0fmm (%s)" % (_md, L1, _rs), "i")
        if _rs in ("STOP", "NO_ENC"):
            _stp(); return False
        # -- 3. stop and look at the pose -------------------------------------
        _stp()
        time.sleep(RET_POSE_HOLD_S)
        with _odom_lock:
            _px, _py, _pt = _p5_odom["x"], _p5_odom["y"], _p5_odom["theta"]
        event("P5 RETURN step3: pose (%.0f,%.0f) hdg %+.0f | apex wanted "
              "(%.0f,%.0f), off by %.0fmm"
              % (_px, _py, ((math.degrees(_pt) + 180.0) % 360.0) - 180.0,
                 apex[0], apex[1], math.hypot(_px - apex[0], _py - apex[1])), "k")
        # -- 4. LEFT 45, then LEFT 45 again ------------------------------------
        for _i in (1, 2):
            event("P5 RETURN step4.%d: turning LEFT 45" % _i, "k")
            if _turn_checked("ret-45L%d" % _i, -45.0) is None:
                _stp(); return False
        # -- 5. BACKWARDS again -------------------------------------------------
        event("P5 RETURN step5: all four BACKWARDS %.0fmm" % L2, "k")
        _md2, _rs2 = _fwd(L2, "home", rev=True, arrive=False)
        event("P5 RETURN step5: backed %.0f/%.0fmm (%s)" % (_md2, L2, _rs2), "i")
        if _rs2 in ("STOP", "NO_ENC"):
            _stp(); return False
        # -- 6. LiDAR docks and squares to 0 -------------------------------------
        _stp()
        event("P5 RETURN step6: LiDAR dock and square to 0", "k")
        return _face_and_drive("home")

    if target == "teach":
        wps = list(_teach.get("replay") or [])
        if not wps:
            event("TEACH: nothing loaded to replay", "e")
            return False
        event("TEACH REPLAY: %d waypoints" % len(wps), "k")
        for _i, _w in enumerate(wps):
            if stop_requested:
                _stp(); return False
            with _odom_lock:
                _cx, _cy, _ct = _p5_odom["x"], _p5_odom["y"], _p5_odom["theta"]
            _dx, _dy = float(_w["x"]) - _cx, float(_w["y"]) - _cy
            _d = math.hypot(_dx, _dy)
            if _d < 20.0:
                continue
            _b = math.degrees(math.atan2(_dx, _dy)) - math.degrees(_ct)
            _b = ((_b + 180.0) % 360.0) - 180.0
            event("TEACH wp%d/%d: turn %+.0f, drive %.0fmm"
                  % (_i + 1, len(wps), _b, _d), "i")
            if abs(_b) > 3.0 and _turn_checked("teach%d" % (_i + 1), _b) is None:
                _stp(); return False
            _mm, _rs = _fwd(_d, "home", arrive=False)
            if _rs in ("STOP", "NO_ENC"):
                _stp(); return False
        _stp()
        event("TEACH REPLAY: done", "k")
        return True

    if target == "home":
        if SMART_ON and SMART_OK:
            _sh = _smart("home", float(TARGET_COORDS["home"]["x"]),
                         float(TARGET_COORDS["home"]["y"]))
            if _sh is not None:
                return _sh
            event("P5 SMART unavailable for home - falling back to the "
                  "scripted retrace", "w")
        if SIMPLE_ROUTE:
            return _simple_home()
        return _return_home()

    if SMART_ON and SMART_OK and target in TARGET_COORDS:
        _so = _smart(target, float(TARGET_COORDS[target]["x"]),
                     float(TARGET_COORDS[target]["y"]))
        if _so is not None:
            return _so
        event("P5 SMART unavailable - falling back to the scripted route", "w")
    if SIMPLE_ROUTE:
        # the operator's route ends AT the zone - step 7 is
        # explicitly 'done, no extra turning', so no dock follows
        return _simple_out(target)
    if not (_diamond(target) if DIAMOND_ROUTE else _autonav(target)):
        _stp(); return False

    if target != "home":
        with _odom_lock:
            _p5_retrace_meta["theta"] = _p5_odom["theta"]
    event(f"P5 segments done → final approach","k")
    _mkb = marker_copy(target)
    _a0 = float(_mkb["angle"]) if _mkb and _mkb.get("locked") else 0
    _d0 = float(_mkb["dist"]) if _mkb and _mkb.get("locked") else 0
    result = _face_and_drive(target)
    _mka = marker_copy(target)
    _a1 = float(_mka["angle"]) if _mka and _mka.get("locked") else _a0
    _d1 = float(_mka["dist"]) if _mka and _mka.get("locked") else _d0
    # The docking turn and the dock approach are deliberately NOT recorded.
    # Recording them is what produced a THREE-segment retrace ("3 segments
    # backward") when the operator asked for two joints out and two back.
    # The way home is the two diamond legs, reversed - nothing else. The final
    # positioning at home is the LiDAR dock's job, exactly as it is at M2.
    if target != "home":
        event("P5 retrace holds %d segment(s) - 2 joints home" % len(_p5_retrace), "i")
    return result


def mission_worker(target):
    # PHASE5 pre-flight: log front + marker state so we can see why mission fails fast
    with lock:
        f0 = S.get("front_raw", 0)
        m_state = dict(S.get("markers", {}))
    m_target = m_state.get(target if target != "test" else "m1")
    if m_target:
        event(f"PRE-FLIGHT {target}: front={f0}mm | target_dist={m_target.get('dist',0):.0f}mm "
              f"angle={m_target.get('angle',0):.0f}° | crit_front={B6_CRITICAL_FRONT_RAW}", "i")
    else:
        event(f"PRE-FLIGHT {target}: front={f0}mm | TARGET NOT SET", "e")

    global mission_active, stop_requested, auto_cooldown_until
    mission_active = True
    stop_requested = False
    set_led("mission")
    auto_cooldown_until = time.time() + AUTO_COOLDOWN_S
    with lock:
        MISSION.update({"state": "RUNNING", "target": target.upper(), "message": "Starting", "last_error": "", "started_at": time.time(), "finished_at": 0, "moved_mm": 0})
    log_mark("MISSION START -> %s" % target.upper(), "")
    bot = None
    try:
        if not robot_enabled:
            raise RuntimeError("ROBOT is OFF")
        if target != "teach":
            if not marker_copy(target) or not marker_copy(target).get("locked"):
                raise RuntimeError(f"{target.upper()} marker not locked")
        if target not in ("home", "teach") and (not marker_copy("home") or not marker_copy("home").get("locked")):
            raise RuntimeError("HOME marker not locked")
        if target != "teach":
            plan_route(target)
        bot = open_bot()
        stop_bot(bot)
        if not _p5_navdrive(bot, target):
            # _diamond/_return_home put the specific reason here; do not
            # replace it with a generic one - that detail is the difference
            # between diagnosing a stop and guessing at it.
            with lock:
                _why = MISSION.get("last_error") or ""
            raise RuntimeError(_why or "Could not reach target")
        if target not in ("home", "teach"):
            stop_bot(bot)
            event("HOLD %.0fs at %s" % (ZONE_HOLD_S, target.upper()), "k")
            _th = time.time()
            while time.time() - _th < ZONE_HOLD_S:
                if stop_requested: break
                time.sleep(0.1)
            spray_step(bot)
            plan_route("home")
            if not _p5_navdrive(bot, "home"):
                with lock:
                    _why = MISSION.get("last_error") or ""
                raise RuntimeError(_why or "Could not reach home")
        stop_bot(bot)
        with lock:
            MISSION.update({"state": "DONE", "message": "Mission complete", "finished_at": time.time()})
        event("Mission complete", "k")
        log_mark("MISSION DONE  -> %s" % target.upper(), "complete")
    except Exception as e:
        stop_bot(bot)
        with lock:
            MISSION.update({"state": "ERROR", "message": str(e), "last_error": str(e), "finished_at": time.time()})
        event("Mission error: " + str(e), "e")
        log_mark("MISSION ERROR -> %s" % target.upper(), str(e)[:160])
    finally:
        try:
            if bot:
                pump_off(bot)
        except Exception:
            pass
        stop_bot(bot)
        mission_active = False
        set_led("idle")
        auto_cooldown_until = time.time() + AUTO_COOLDOWN_S


def start_mission(target):
    global mission_active, stop_requested
    if mission_active:
        return False, "Mission already running"
    if target not in ["m1", "m2", "home", "teach"]:
        return False, "Bad target"
    stop_requested = False
    mission_active = True
    threading.Thread(target=mission_worker, args=(target,), daemon=True).start()
    return True, f"Started {target.upper()}"


def auto_loop():
    global auto_cooldown_until
    while True:
        with lock:
            a1 = ESP["alert1"]
            a2 = ESP["alert2"]
        if auto_enabled and robot_enabled and not mission_active and time.time() >= auto_cooldown_until:
            if a1:
                ok, _ = start_mission("m1")
                if ok:
                    event("AUTO ALERT1 -> M1", "w")
            elif a2:
                ok, _ = start_mission("m2")
                if ok:
                    event("AUTO ALERT2 -> M2", "w")
        time.sleep(0.25)



def preferred_face_target():
    """
    Priority:
    1. If ALERT2 is active and M2 is locked, face M2.
    2. Otherwise face M1 if M1 is locked.
    This matches FPMS demo behavior: default attention is M1, but M2 alert overrides.
    """
    with lock:
        a2 = bool(ESP.get("alert2"))
        a1 = bool(ESP.get("alert1"))

    m2 = marker_copy("m2")
    m1 = marker_copy("m1")

    if a2 and m2 and m2.get("locked"):
        return "m2"

    if m1 and m1.get("locked"):
        return "m1"

    if a1 and m1 and m1.get("locked"):
        return "m1"

    return None


def face_hold_loop():
    """
    B5 continuous target facing.
    Only active when:
    - ROBOT is ON
    - no mission is active
    - M1/M2 target is locked

    It keeps the chassis pointed at the selected marker using live LiDAR angle.
    This is not run during mission movement so it does not fight drive control.
    """
    global stop_requested

    bot = None
    last_target = None

    while True:
        try:
            if (not FACE_HOLD_ENABLED) or (not robot_enabled) or mission_active:
                if bot is not None:
                    stop_bot(bot)
                    pump_off(bot)
                    try:
                        del bot
                    except Exception:
                        pass
                    bot = None
                time.sleep(0.20)
                continue

            target = preferred_face_target()

            if not target:
                if bot is not None:
                    stop_bot(bot)
                time.sleep(0.20)
                continue

            m = marker_copy(target)
            if not m or not m.get("locked"):
                if bot is not None:
                    stop_bot(bot)
                time.sleep(0.20)
                continue

            # Do not spin when extremely close to the target.
            if float(m.get("dist", 99999)) < FACE_HOLD_MIN_DIST:
                if bot is not None:
                    stop_bot(bot)
                time.sleep(0.20)
                continue

            if bot is None:
                bot = open_bot()
                stop_bot(bot)
                last_target = target
                event(f"FACE-HOLD active: {target.upper()}", "i")

            if last_target != target:
                stop_bot(bot)
                last_target = target
                event(f"FACE-HOLD switched to {target.upper()}", "w")

            err = signed_angle(float(m["angle"]))

            with lock:
                if MISSION.get("state") in ["IDLE", "DONE", "ERROR", "STOPPING"]:
                    MISSION["state"] = "FACE-HOLD"
                    MISSION["target"] = target.upper()
                    MISSION["message"] = f"Facing {target.upper()}: err={err:.1f}°"

            if abs(err) <= FACE_HOLD_TOL_DEG:
                stop_bot(bot)
            else:
                spin(bot, 1 if err > 0 else -1)

            time.sleep(FACE_HOLD_INTERVAL_S)

        except Exception as e:
            event("Face-hold error: " + str(e), "e")
            try:
                if bot is not None:
                    stop_bot(bot)
            except Exception:
                pass
            try:
                del bot
            except Exception:
                pass
            bot = None
            time.sleep(0.5)


app = Flask(__name__)

PAGE = r'''
<!doctype html><html><head><meta charset="utf-8"><title>FPMS B6 REAL WORKING</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#040911;color:#e8f7ff;font-family:Consolas,monospace;overflow:hidden}.top{height:58px;background:#071629;border-bottom:2px solid #ff4b70;padding:8px 14px;display:flex;justify-content:space-between;align-items:center}h1{margin:0;color:#ff4b70;letter-spacing:4px;font-size:22px}.sub{font-size:12px;color:#98d4ff}.main{height:calc(100vh - 58px);display:grid;grid-template-columns:1fr 360px;gap:8px;padding:8px}.panel{background:#071629;border:1px solid #28506f;border-radius:12px;padding:10px;min-height:0}.h{color:#00b7ff;letter-spacing:3px;font-weight:900;font-size:13px;border-bottom:1px solid #28506f;padding-bottom:6px;margin-bottom:8px}#mapbox{height:calc(100% - 28px);position:relative;background:#020711;border:1px solid #173450;border-radius:10px}canvas{position:absolute;left:0;top:0;width:100%;height:100%}.grid2{display:grid;grid-template-columns:1fr 1fr;gap:6px}button{background:#071427;border:1px solid #2e76aa;color:#e8f5ff;border-radius:9px;padding:8px;font-family:Consolas;font-weight:900}.green{border-color:#3af07a;color:#3af07a}.yellow{border-color:#ffbf00;color:#ffbf00}.danger{border-color:#ff4b70;color:#ff4b70}.active{background:#241900;border-color:#ffbf00;color:#ffbf00}.card{background:#020711;border:1px solid #1d4163;border-radius:9px;padding:8px;margin-top:6px}.big{font-size:18px;color:#00b7ff;font-weight:900}.small{font-size:11px;color:#98d4ff}.ok{color:#3af07a}.bad{color:#ff4b70}.warn{color:#ffbf00}#events{height:86px;overflow:auto;font-size:10px;white-space:pre-wrap}#leftDist{position:absolute;left:10px;top:10px;z-index:10;width:245px;background:rgba(2,7,17,.86);border:1px solid #1d4163;border-radius:10px;padding:9px;font-size:12px;line-height:1.45;color:#98d4ff}#leftDist .title{color:#00b7ff;letter-spacing:2px;font-weight:900;margin-bottom:5px}#leftDist b{color:#e8f7ff}#leftDist .ok{color:#3af07a}#leftDist .bad{color:#ff4b70}</style></head>
<body><div class="top"><div><h1>FPMS B6 REAL WORKING</h1><div class="sub">1000 × 1200mm arena (operator-measured) • one webserver • strong lock • run M1/home</div></div><div id="clock"></div></div>
<div class="main"><div class="panel"><div class="h">LIVE MAP</div><div id="mapbox"><div id="leftDist"><div class="title">ROBOT POSITION</div><div id="odomDisplay">Waiting...</div></div><canvas id="grid"></canvas><canvas id="dyn"></canvas></div></div>
<div class="panel"><div class="h">WAYPOINTS (FIXED)</div><div class="card"><div class="small"><span style="color:#ff4b70">M1: (90, 1110)</span> &bull; <span style="color:#ffbf00">M2: (910, 1110)</span> &bull; <span style="color:#3af07a">HOME: (843, 158)</span></div></div><div class="grid2"><button id="b_obs" onclick="setMode('obstacle')" style="border-color:#ff4b70;color:#ff4b70;font-size:16px;padding:12px">+ OBSTACLE (or right-click map)</button><button class="danger" onclick="clearMarkers()">RESET ODOM</button></div>
<div class="h" style="margin-top:10px">LOGS</div><div class="grid2"><button class="green" onclick="logShow('')">SHOW LOG</button><button class="yellow" onclick="logShow('P5 ')">MISSION ONLY</button></div><pre id="logBox" style="max-height:210px;overflow:auto;font-size:10px;line-height:1.35;background:#04121a;border:1px solid #123;padding:6px;white-space:pre-wrap;margin:6px 0">log: press SHOW LOG</pre><div class="h" style="margin-top:10px">TEACH &amp; REPEAT</div><div class="grid2"><button style="border-color:#00b7ff;color:#00b7ff" onclick="tDrive('fwd')">&#9650; FWD</button><button style="border-color:#00b7ff;color:#00b7ff" onclick="tDrive('back')">&#9660; BACK</button><button style="border-color:#00b7ff;color:#00b7ff" onclick="tDrive('left')">&#9664; LEFT</button><button style="border-color:#00b7ff;color:#00b7ff" onclick="tDrive('right')">RIGHT &#9654;</button></div><div class="grid2"><button id="tRecBtn" class="danger" onclick="tRec()">REC</button><button class="green" onclick="tSave()">SAVE RUN</button><button class="yellow" onclick="tPreview()">DRAW SAVED</button><button class="green" onclick="tReplay()">REPLAY SAVED</button></div><div class="card"><div id="tMsg" class="small">teach: idle</div></div><div class="h" style="margin-top:10px">MISSION</div><div class="grid2"><button id="robotBtn" class="danger" onclick="toggleRobot()">ROBOT OFF</button><button id="autoBtn" class="danger" onclick="toggleAuto()">AUTO OFF</button><button class="green" onclick="runMission('m1')">TEST FULL M1</button><button class="green" onclick="runMission('m2')">RUN M2</button><button class="yellow" onclick="runMission('home')">RUN HOME</button><button class="danger" onclick="stopMission()">STOP</button></div><div class="grid2"><button style="border-color:#00b7ff;color:#00b7ff" onclick="fetch('/api/test_spray',{method:'POST'})">TEST SPRAY</button></div><div class="grid2"><button style="border-color:#ffd93d;color:#ffd93d" onclick="planMission('m2')" id="planM2Btn">PLAN M2 (no drive)</button><button style="border-color:#ffd93d;color:#ffd93d" onclick="planMission('home')" id="planHomeBtn">PLAN HOME</button></div><div class="grid2"><button class="green" onclick="queueTarget('m2')" id="queueM2Btn">QUEUE M2</button><button class="green" onclick="queueTarget('m1')" id="queueM1Btn">QUEUE M1</button></div><div class="card"><div id="mission" class="big">--</div><div id="msg" class="small">--</div><div id="routeMsg" class="small">--</div></div>
<div class="h" style="margin-top:10px">ESP-NOW</div><div class="grid2"><div class="card"><div class="small">NODE1</div><div id="n1" class="big">--</div></div><div class="card"><div class="small">ALERT1</div><div id="a1" class="big">--</div></div><div class="card"><div class="small">NODE2</div><div id="n2" class="big">--</div></div><div class="card"><div class="small">ALERT2</div><div id="a2" class="big">--</div></div></div><div id="lastEsp" class="card small">--</div>
<div class="h" style="margin-top:10px">LIVE DISTANCES</div><div id="mread" class="card small">--</div>
<div class="h" style="margin-top:10px">AI VISION</div><div class="card"><a href="/cam" target="_blank" style="color:#00b7ff">Open Camera Feed</a> | <img src="http://'+location.hostname+':8086/stream" style="width:100%;max-height:180px;border-radius:8px;margin-top:6px;border:1px solid #28506f" onerror="this.style.display='none'"></div><div class="h" style="margin-top:10px">DIAGNOSTICS</div><div class="grid2"><div class="card"><div class="small">STATUS</div><div id="status" class="big">--</div></div><div class="card"><div class="small">SCAN</div><div id="hz" class="big">0</div></div><div class="card"><div class="small">POINTS</div><div id="points" class="big">0</div></div><div class="card"><div class="small">FRONT</div><div id="front" class="big">--</div></div><div class="card"><div class="small">BATTERY</div><div id="batt" class="big">--</div></div></div>
<div class="h" style="margin-top:10px">EVENTS</div><div id="events" class="card"></div></div></div>
<script>
const XMIN=-100,XMAX=1100,YMIN=-100,YMAX=1300,ROBOT_W=230,LIDAR_FRONT=160,TARGET_STOP=300,FRONT_STOP=300,ROUTE_RADIUS=185;let scale=1,ox=0,oy=0,mode=null,scan=[],markers={},route=[],blocked=[],odom={x:0,y:0,theta:0};function robotToWorld(rx,ry){let ct=Math.cos(odom.theta),st=Math.sin(odom.theta);return[odom.x+rx*ct+ry*st,odom.y-rx*st+ry*ct]}const grid=document.getElementById('grid'),dyn=document.getElementById('dyn'),box=document.getElementById('mapbox'),g=grid.getContext('2d'),d=dyn.getContext('2d');function $(x){return document.getElementById(x)}function mmToPix(x,y){return[ox+x*scale,oy-y*scale]}function pixToMm(px,py){return[(px-ox)/scale,(oy-py)/scale]}function resize(){let r=box.getBoundingClientRect();grid.width=dyn.width=Math.floor(r.width);grid.height=dyn.height=Math.floor(r.height);scale=Math.min(grid.width/(XMAX-XMIN),grid.height/(YMAX-YMIN))*.96;ox=grid.width/2-(XMIN+XMAX)/2*scale;oy=grid.height/2+(YMIN+YMAX)/2*scale;drawGrid();drawDyn()}function drawGrid(){g.clearRect(0,0,grid.width,grid.height);let[x0,yt]=mmToPix(XMIN,YMAX),[x1,yb]=mmToPix(XMAX,YMIN);g.fillStyle='rgba(0,55,28,.25)';g.fillRect(x0,yt,x1-x0,yb-yt);g.strokeStyle='#00d66b';g.lineWidth=2;g.strokeRect(x0,yt,x1-x0,yb-yt);for(let x=XMIN;x<=XMAX;x+=100){let[px]=mmToPix(x,0);g.strokeStyle=x%500?'rgba(80,190,255,.16)':'rgba(80,190,255,.36)';g.beginPath();g.moveTo(px,yt);g.lineTo(px,yb);g.stroke()}for(let y=YMIN;y<=YMAX;y+=100){let[,py]=mmToPix(0,y);g.strokeStyle=y%500?'rgba(80,190,255,.16)':'rgba(80,190,255,.36)';g.beginPath();g.moveTo(x0,py);g.lineTo(x1,py);g.stroke()}/* Draw arena boundary 1000x1200mm (operator-measured) */let[ax0,ay0]=mmToPix(0,1200);let[ax1,ay1]=mmToPix(1000,0);g.strokeStyle='#00ff88';g.lineWidth=3;g.strokeRect(ax0,ay0,ax1-ax0,ay1-ay0);g.fillStyle='rgba(0,255,136,.06)';g.fillRect(ax0,ay0,ax1-ax0,ay1-ay0);/* Arena labels */g.fillStyle='#00ff88';g.font='bold 10px Consolas';g.textAlign='center';g.fillText('1000 x 1200mm',ax0+(ax1-ax0)/2,ay1+14);g.textAlign='left';let[,s1]=mmToPix(0,FRONT_STOP),[,s2]=mmToPix(0,TARGET_STOP);g.setLineDash([7,6]);g.strokeStyle='#ffbf00';g.beginPath();g.moveTo(x0,s1);g.lineTo(x1,s1);g.stroke();g.strokeStyle='#ff4b70';g.beginPath();g.moveTo(x0,s2);g.lineTo(x1,s2);g.stroke();g.setLineDash([])}function mc(n){return n==='m1'?'#ff4b70':n==='m2'?'#ffbf00':'#3af07a'}function drawMarker(n){let m=markers[n];if(!m)return;let[wx,wy]=robotToWorld(m.x,m.y);let[px,py]=mmToPix(wx,wy),c=mc(n);d.strokeStyle=m.locked?c:'#888';d.lineWidth=3;d.beginPath();d.arc(px,py,14,0,Math.PI*2);d.stroke();d.fillStyle=c;d.font='bold 12px Consolas';d.textAlign='center';d.fillText(n.toUpperCase(),px,py-18);d.textAlign='left'}function drawRoute(){if(!route||route.length<2)return;d.lineJoin='round';d.lineCap='round';d.beginPath();route.forEach((p,i)=>{let[wx,wy]=robotToWorld(p.x,p.y);let[px,py]=mmToPix(wx,wy);if(i===0)d.moveTo(px,py);else d.lineTo(px,py)});d.strokeStyle='rgba(58,240,122,.18)';d.lineWidth=ROUTE_RADIUS*2*scale;d.stroke();d.beginPath();route.forEach((p,i)=>{let[wx,wy]=robotToWorld(p.x,p.y);let[px,py]=mmToPix(wx,wy);if(i===0)d.moveTo(px,py);else d.lineTo(px,py)});d.strokeStyle='#3af07a';d.lineWidth=4;d.stroke()}let needsDraw=false;function drawDyn(){d.clearRect(0,0,dyn.width,dyn.height);for(const p of scan){let[wx,wy]=robotToWorld(p[0],p[1]);let[px,py]=mmToPix(wx,wy);d.fillStyle='rgb(240,210,255)';d.fillRect(px-2,py-2,4,4)}for(const p of blocked){let[px,py]=mmToPix(p.x,p.y);d.fillStyle='#ff4b70';d.beginPath();d.arc(px,py,5,0,Math.PI*2);d.fill()}if(window.obstacles){for(const ob of window.obstacles){let[px,py]=mmToPix(ob.x,ob.y);let rPx=(ob.r||150)*scale;d.fillStyle='rgba(255,75,112,0.35)';d.strokeStyle='#ff4b70';d.lineWidth=2;d.beginPath();d.arc(px,py,rPx,0,Math.PI*2);d.fill();d.stroke();d.fillStyle='#ff4b70';d.font='bold 11px Consolas';d.textAlign='center';d.fillText('NO-GO',px,py-rPx-4);d.textAlign='left'}}/* Draw auto-detected obstacles */if(window.autoObs){for(const ao of window.autoObs){let[px,py]=mmToPix(ao.x,ao.y);d.fillStyle='rgba(255,165,0,0.6)';d.beginPath();d.arc(px,py,4,0,Math.PI*2);d.fill()}}drawRoute();/* Draw robot as rectangle at odom position */let rv=[[-ROBOT_W/2,LIDAR_FRONT],[ROBOT_W/2,LIDAR_FRONT],[ROBOT_W/2,-80],[-ROBOT_W/2,-80]];d.beginPath();rv.forEach((v,i)=>{let[wx,wy]=robotToWorld(v[0],v[1]);let[px,py]=mmToPix(wx,wy);if(i===0)d.moveTo(px,py);else d.lineTo(px,py)});d.closePath();d.fillStyle='rgba(0,183,255,.3)';d.strokeStyle='#00b7ff';d.lineWidth=2;d.fill();d.stroke();/* Direction indicator line */let[fx,fy]=robotToWorld(0,LIDAR_FRONT+40);let[fpx,fpy]=mmToPix(fx,fy);let[cx,cy]=robotToWorld(0,0);let[cpx,cpy]=mmToPix(cx,cy);d.beginPath();d.moveTo(cpx,cpy);d.lineTo(fpx,fpy);d.strokeStyle='#ff4b70';d.lineWidth=3;d.stroke();/* Fixed coordinate markers - always drawn at world positions */let waypoints=[{n:'HOME',x:842.5,y:157.5,c:'#3af07a'},{n:'M1',x:90,y:1110,c:'#ff4b70'},{n:'M2',x:910,y:1110,c:'#ffbf00'}];waypoints.forEach(w=>{let[px,py]=mmToPix(w.x,w.y);d.strokeStyle=w.c;d.lineWidth=2;d.beginPath();d.arc(px,py,12,0,Math.PI*2);d.stroke();d.fillStyle=w.c;d.font='bold 11px Consolas';d.textAlign='center';d.fillText(w.n,px,py-16);d.textAlign='left'});/* Also draw old markers if set */drawMarker('m1');drawMarker('m2');drawMarker('home')}function setMode(m){mode=m;['m1','m2','home'].forEach(x=>$('b_'+x).classList.remove('active'));$('b_'+m).classList.add('active')}dyn.addEventListener('contextmenu',async e=>{e.preventDefault();let r=dyn.getBoundingClientRect();let[x,y]=pixToMm(e.clientX-r.left,e.clientY-r.top);let js=await(await fetch('/api/add_obstacle',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({x:x,y:y,r:120})})).json();if(!js.ok)alert(js.msg||'failed')});
dyn.addEventListener('contextmenu',async e=>{e.preventDefault();let r=dyn.getBoundingClientRect();let[x,y]=pixToMm(e.clientX-r.left,e.clientY-r.top);let js=await(await fetch('/api/add_obstacle',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({x:x,y:y,r:120})})).json();if(!js.ok)alert(js.msg||'failed')});
dyn.addEventListener('click',async e=>{if(!mode){alert('Choose marker first');return}let r=dyn.getBoundingClientRect();let[x,y]=pixToMm(e.clientX-r.left,e.clientY-r.top);let url=(mode==='obstacle')?'/api/add_obstacle':'/api/set_marker';let body=(mode==='obstacle')?{x:x,y:y,r:100}:{name:mode,x:x,y:y};let js=await(await fetch(url,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)})).json();if(!js.ok)alert(js.msg||'failed')});async function clearMarkers(){await fetch('/api/clear_markers',{method:'POST'});await fetch('/api/clear_obstacles',{method:'POST'})}async function toggleRobot(){await fetch('/api/toggle_robot',{method:'POST'});poll()}async function toggleAuto(){await fetch('/api/toggle_auto',{method:'POST'});poll()}async function runMission(t){if(!confirm('Robot will move. Area clear?'))return;let js=await(await fetch('/api/run',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({target:t})})).json();if(!js.ok)alert(js.msg)}async function queueTarget(t){let js=await(await fetch('/api/queue',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({target:t})})).json();if(js.ok){let b=document.getElementById('queue'+t.charAt(0).toUpperCase()+t.slice(1)+'Btn');if(b){b.textContent=t.toUpperCase()+' QUEUED';b.className='yellow'}}}
async function planMission(t){let js=await(await fetch('/api/plan_preview',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({target:t})})).json();$('routeMsg').textContent=(js.msg||'no plan');poll()}let tName='';async function logShow(g){let r=await fetch('/api/logs/tail?n=200'+(g?('&grep='+encodeURIComponent(g)):''));let js=await r.json();let b=$('logBox');if(!js.ok){b.textContent='log: '+js.msg;return}b.textContent=js.lines.join('\n');b.scrollTop=b.scrollHeight}async function tPost(u,b){let r=await fetch(u,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(b||{})});return await r.json()}async function tDrive(dir){let big=(dir==='left'||dir==='right');let js=await tPost('/api/teach/drive',{dir:dir,duty:big?50:28,ms:big?170:280});$('tMsg').textContent=js.ok?('teach: '+dir+'  L='+js.step.left_mm+'mm R='+js.step.right_mm+'mm  steps='+js.n+(js.rec?' [REC]':' [not recording]')):('teach: '+js.msg)}async function tRec(){let on=$('tRecBtn').textContent==='REC';let js=await tPost('/api/teach/rec',{on:on});$('tRecBtn').textContent=js.rec?'STOP REC':'REC';$('tRecBtn').className=js.rec?'green':'danger';$('tMsg').textContent='teach: '+(js.rec?'RECORDING':'stopped')+', '+js.n+' steps'}async function tSave(){let n=prompt('name this run','run1');if(!n)return;let js=await tPost('/api/teach/save',{name:n});tName=n;$('tMsg').textContent=js.ok?('teach: saved '+js.steps+' steps, '+js.waypoints+' waypoints -> '+js.file):('teach: '+js.msg)}async function tPreview(){let n=prompt('which run?',tName||'run1');if(!n)return;let js=await tPost('/api/teach/preview',{name:n});tName=n;$('tMsg').textContent=js.ok?('teach: drew '+js.points+' points'):('teach: '+js.msg);poll()}async function tReplay(){let n=prompt('replay which run?',tName||'run1');if(!n)return;if(!confirm('Robot will drive the recorded path. Area clear?'))return;let js=await tPost('/api/teach/replay',{name:n});tName=n;$('tMsg').textContent='teach: '+(js.msg||'')}async function stopMission(){await fetch('/api/stop',{method:'POST'})}function line(n,m){return m?`${n.toUpperCase()}: ${m.locked?'LOCKED':'LOST'} dist=${Math.round(m.dist)}mm gap=${Math.round(m.front_gap)}mm angle=${Math.round(m.angle)}°`:`${n.toUpperCase()}: empty`}function leftLine(n,m){if(!m)return `<b>${n.toUpperCase()}</b>: <span class="bad">EMPTY</span>`;let cls=m.locked?'ok':'bad';return `<b>${n.toUpperCase()}</b>: <span class="${cls}">${m.locked?'LOCKED':'LOST'}</span><br>`+`&nbsp;dist ${Math.round(m.dist)}mm | gap ${Math.round(m.front_gap)}mm<br>`+`&nbsp;angle ${Math.round(m.angle)}° | pts ${m.points||0}`}async function poll(){try{let s=await(await fetch('/api/state?t='+Date.now())).json();scan=s.scan||[];markers=s.markers||{};route=s.route_path||[];blocked=s.blocked_points||[];odom=s.odom||{x:0,y:0,theta:0};window.obstacles=s.obstacles||[];window.autoObs=s.auto_obstacles||[];$('status').textContent=s.status;$('hz').textContent=s.scan_hz;$('points').textContent=s.points;$('front').textContent=s.front_raw||'--';if($('batt'))$('batt').textContent=(s.battery_v||0)+'V';$('mission').textContent=s.mission.state+' → '+s.mission.target;$('msg').textContent=s.mission.message;$('routeMsg').textContent=s.route_msg;$('robotBtn').textContent=s.robot_enabled?'ROBOT ON':'ROBOT OFF';$('robotBtn').className=s.robot_enabled?'green':'danger';$('autoBtn').textContent=s.auto_enabled?'AUTO ON':'AUTO OFF';$('autoBtn').className=s.auto_enabled?'green':'danger';$('n1').textContent=s.esp.n1_online?'ONLINE':'OFFLINE';$('a1').textContent=s.esp.alert1?'ALERT':'CLEAR';$('n2').textContent=s.esp.n2_online?'ONLINE':'OFFLINE';$('a2').textContent=s.esp.alert2?'ALERT':'CLEAR';$('lastEsp').textContent='Last ESP: '+(s.esp.last_line||'none')+' | age '+s.esp.age_s+'s';$('mread').innerHTML=line('m1',markers.m1)+'<br>'+line('m2',markers.m2)+'<br>'+line('home',markers.home);if($('odomDisplay')){$('odomDisplay').innerHTML='<b>X:</b> '+Math.round(odom.x)+'mm <b>Y:</b> '+Math.round(odom.y)+'mm <b>HDG:</b> '+(odom.theta*180/Math.PI).toFixed(1)+'°'}if(false){$('leftDist').innerHTML='<div class="title">LIVE DISTANCES</div>'+leftLine('m1',markers.m1)+'<hr style="border-color:#173450">'+leftLine('m2',markers.m2)+'<hr style="border-color:#173450">'+leftLine('home',markers.home)+'<hr style="border-color:#173450">'+`<b>FRONT</b>: ${s.front_raw||'--'}mm`;}$('events').textContent=(s.events||[]).slice().reverse().map(e=>'['+e.t+'] '+e.msg).join('\n');requestAnimationFrame(drawDyn)}catch(e){$('msg').textContent='Poll error '+e}setTimeout(poll,650)}window.addEventListener('resize',resize);resize();poll();setInterval(()=>{$('clock').textContent=new Date().toLocaleTimeString()},1000);
</script></body></html>
'''


@app.route('/')
def index():
    return render_template_string(PAGE)


@app.route('/api/state')
def api_state():
    with lock:
        return jsonify({
            "status": S["status"],
            "scan_hz": S["scan_hz"],
            "points": S["points"],
            "front_raw": S["front_raw"],
            "front_gap": S["front_gap"],
            "scan": list(S["ui_scan"]),
            "markers": dict(S["markers"]),
            "odom": dict(_p5_odom),
            "obstacles": list(S.get("obstacles", [])),
            "auto_obstacles": list(S.get("auto_obstacles", [])),
            "route_path": list(S["route_path"]),
            "blocked_points": list(S["blocked_points"]),
            "route_msg": S["route_msg"],
            "events": list(S["events"]),
            "esp": dict(ESP),
            "mission": dict(MISSION),
            "robot_enabled": robot_enabled,
            "battery_v": S.get("battery_v", 0.0),
            "auto_enabled": auto_enabled,
            "mission_active": mission_active
        })


@app.route('/api/set_marker', methods=['POST'])
def api_set_marker():
    data = request.get_json(force=True)
    name = str(data.get('name', '')).lower()
    if name not in ['m1', 'm2', 'home']:
        return jsonify(ok=False, msg='bad marker')
    pts = scan_points(True)
    p = nearest_point(float(data.get('x', 0)), float(data.get('y', 0)), pts, MARKER_SNAP_MM)
    if not p:
        return jsonify(ok=False, msg='No LiDAR dot close enough')
    m = make_cluster(p, pts)
    with lock:
        S['markers'][name] = m
    event(f'{name.upper()} locked dist={m["dist"]:.0f}mm angle={m["angle"]:.1f}', 'k')
    return jsonify(ok=True)


@app.route('/api/clear_markers', methods=['POST'])
def api_clear_markers():
    with lock:
        S['markers'] = {'m1': None, 'm2': None, 'home': None}
        S['route_path'] = []
        S['blocked_points'] = []
    _p5_odom_reset()
    _active_markers.clear()
    event('Markers + odom cleared', 'w')
    return jsonify(ok=True)


@app.route('/api/toggle_robot', methods=['POST'])
def api_toggle_robot():
    global robot_enabled
    robot_enabled = not robot_enabled
    if not robot_enabled:
        stop_bot()
    event('ROBOT ON' if robot_enabled else 'ROBOT OFF', 'w' if robot_enabled else 'k')
    return jsonify(ok=True, robot_enabled=robot_enabled)


@app.route('/api/toggle_auto', methods=['POST'])
def api_toggle_auto():
    global auto_enabled
    auto_enabled = not auto_enabled
    event('AUTO ON' if auto_enabled else 'AUTO OFF', 'w' if auto_enabled else 'k')
    return jsonify(ok=True, auto_enabled=auto_enabled)


@app.route('/api/queue', methods=['POST'])
def api_queue_target():
    data = request.json or {}
    t = data.get("target", "").lower()
    if t not in ["m1", "m2"]:
        return jsonify(ok=False, msg="Bad target")
    if not mission_active:
        return jsonify(ok=False, msg="No active mission — use RUN instead")
    _mission_queue.append(t)
    event(f"QUEUED {t.upper()} (queue: {[x.upper() for x in _mission_queue]})", "k")
    return jsonify(ok=True, msg=f"{t.upper()} queued")

@app.route('/api/run', methods=['POST'])
def api_run():
    data = request.get_json(force=True)
    target = str(data.get('target', '')).lower()
    ok, msg = start_mission(target)
    return jsonify(ok=ok, msg=msg)


@app.route('/api/test_spray', methods=['POST'])
def api_test_spray():
    try:
        bot = open_bot()
        if bot:
            event("TEST SPRAY: 1 second", "w")
            fpms_spray(1000)
            time.sleep(1.2)
            fpms_pump_off()
            event("TEST SPRAY: done", "k")
            return jsonify(ok=True, msg="Spray tested")
        return jsonify(ok=False, msg="No bot")
    except Exception as e:
        return jsonify(ok=False, msg=str(e))

@app.route('/cam')
def cam_redirect():
    from flask import redirect
    return redirect(f'http://{request.host.split(":")[0]}:8086')

@app.route('/api/stop', methods=['POST'])
def api_stop():
    global stop_requested
    stop_requested = True
    stop_bot()
    with lock:
        MISSION['state'] = 'STOPPING'
        MISSION['message'] = 'Stop requested'
    event('Stop requested', 'w')
    return jsonify(ok=True)


@app.route('/api/plan', methods=['POST'])
def api_plan():
    data = request.get_json(force=True)
    target = str(data.get('target', '')).lower()
    if target not in ['m1', 'm2', 'home', 'teach']:
        return jsonify(ok=False, msg='bad target')
    return jsonify(plan_route(target))




# ============================================================
# FPMS B6 STABLE TURN / FACE / RETURN OVERRIDES
# ============================================================

# B6 philosophy:
# - Do not rely on weak continuous turns.
# - Use strong short tank-turn pulses.
# - After every pulse, stop and re-read the LiDAR marker angle.
# - If the error gets worse, flip runtime turn direction.
# - Home can be handled by driving backward if it is behind the robot.
# - Spray is disabled for now.


B6_TURN_POWER = 50
B6_TURN_PULSE_S = 0.14
B6_TURN_SETTLE_S = 0.10
B6_FACE_TOL_DEG = 7
B6_DRIVE_ANGLE_TOL_DEG = 16
B6_TARGET_STOP_RAW = 400
B6_HOME_STOP_RAW = 5  # bird-eye: tighter tolerance for odom-based return
B6_CRITICAL_FRONT_RAW = 120
B6_SLOW_APPROACH_RAW = 430
B6_FINE_FORWARD_POWER = 17
B6_FINE_BACKWARD_POWER = -17
B6_FORWARD_POWER = 26    # PHASE5: flipped — new chassis is opposite sign
B6_BACKWARD_POWER = -26  # PHASE5: flipped — new chassis is opposite sign
B6_HOME_BACKWARD_ANGLE = 105
B6_FACEHOLD_INTERVAL_S = 0.42
B6_FACEHOLD_MIN_DIST = 430
B6_AUTO_FACEHOLD = False   # MUST stay False   # PHASE5: off during testing

# Runtime correction. If first turn direction is wrong, the code flips this.
B6_RUNTIME_TURN_SIGN = 1


def b6_motor_stop(bot):
    try:
        bot.set_motor(0, 0, 0, 0)
    except Exception:
        pass


def b6_forward(bot, fine=False):
    p = B6_FINE_FORWARD_POWER if fine else B6_FORWARD_POWER
    bot.set_motor(p, p, p, p)


def b6_backward(bot, fine=False):
    p = B6_FINE_BACKWARD_POWER if fine else B6_BACKWARD_POWER
    bot.set_motor(p, p, p, p)


def b6_tank_turn(bot, direction, power=None, pulse=True):
    """
    direction: +1 or -1.
    Pattern uses one side forward, one side backward:
    left forward/right backward or the reverse.
    On this robot, raw negative = forward, raw positive = backward.
    """
    global B6_RUNTIME_TURN_SIGN

    p = int(power or B6_TURN_POWER)
    d = 1 if direction > 0 else -1
    d *= TURN_SIGN
    d *= B6_RUNTIME_TURN_SIGN

    if d > 0:
        # left forward, right backward
        bot.set_motor(-p, -p, p, p)
    else:
        # left backward, right forward
        bot.set_motor(p, p, -p, -p)

    if pulse:
        time.sleep(B6_TURN_PULSE_S)
        b6_motor_stop(bot)
        time.sleep(B6_TURN_SETTLE_S)


def b6_marker_error(target, mode="forward"):
    m = marker_copy(target)
    if not m or not m.get("locked"):
        return None, None

    angle = float(m["angle"])
    dist = float(m["dist"])

    if mode == "backward":
        err = signed_angle(angle - 180.0)
    else:
        err = signed_angle(angle)

    return err, dist


def b6_choose_drive_mode(target):
    """
    Real working B6 behavior:
    M1/M2 = forward.
    HOME = backward when HOME is behind/side-behind.
    """
    if target != "home":
        return "forward"

    m = marker_copy("home")
    if not m:
        return "forward"

    a = abs(signed_angle(float(m["angle"])))

    if a >= 70:
        return "backward"

    return "forward"

    m = marker_copy("home")
    if not m:
        return "forward"

    a = abs(signed_angle(float(m["angle"])))

    # If HOME is anywhere mostly behind us, reverse into it.
    if a >= 70:
        return "backward"

    return "forward"


def b6_face_marker(bot, target, mode=None, timeout=12.0):
    """
    Stable LiDAR face routine.
    It turns in short tank pulses and re-checks the marker after each pulse.
    This is much better for a heavy 4-wheel skid-steer robot than weak continuous turning.
    """
    global B6_RUNTIME_TURN_SIGN, stop_requested

    if mode is None:
        mode = b6_choose_drive_mode(target)

    event(f"B6 facing {target.upper()} for {mode}", "i")

    t0 = time.time()
    last_abs = None
    bad_steps = 0

    while time.time() - t0 < timeout:
        if stop_requested:
            b6_motor_stop(bot)
            return False

        err, dist = b6_marker_error(target, mode)
        if err is None:
            b6_motor_stop(bot)
            event(f"{target.upper()} marker lost during B6 face", "e")
            return False

        with lock:
            MISSION["message"] = f"B6 face {target.upper()} {mode}: err={err:.1f}° dist={dist:.0f}mm"

        if abs(err) <= B6_FACE_TOL_DEG:
            b6_motor_stop(bot)
            event(f"B6 face complete {target.upper()} err={err:.1f}°", "k")
            return True

        before = abs(err)
        direction = 1 if err > 0 else -1

        # Strong pulse turn.
        b6_tank_turn(bot, direction, pulse=True)

        err2, dist2 = b6_marker_error(target, mode)
        if err2 is None:
            continue

        after = abs(err2)

        # If turning made it worse, flip runtime sign.
        if last_abs is not None and after > before + 4:
            bad_steps += 1
        else:
            bad_steps = 0

        if bad_steps >= 2:
            B6_RUNTIME_TURN_SIGN *= -1
            bad_steps = 0
            event("B6 flipped runtime turn direction", "w")

        last_abs = after

    b6_motor_stop(bot)
    event(f"B6 face timeout {target.upper()}", "e")
    return False


# Override older face_marker name too.
def face_marker(bot, target, timeout=12.0):
    return b6_face_marker(bot, target, mode=None, timeout=timeout)


def face_marker_for_mode(bot, target, mode="forward", timeout=12.0):
    return b6_face_marker(bot, target, mode=mode, timeout=timeout)


def b6_front_too_close(target, dist):
    with lock:
        front = S.get("front_raw", 0)

    if not front:
        return False

    # When target is basically reached, close front is expected.
    if dist <= B6_TARGET_STOP_RAW + 25:
        return False

    return front <= B6_CRITICAL_FRONT_RAW


def drive_to_marker(bot, target, timeout=MISSION_TIMEOUT_S):
    # PHASE5 entry diagnostic
    _m0 = marker_copy(target)
    with lock:
        _f = S.get("front_raw", 0)
    if _m0:
        event(f"DRIVE→{target.upper()}: dist={_m0['dist']:.0f}mm angle={_m0['angle']:.1f}° front={_f}mm stop_at={(340 if target=='home' else 380)}mm crit={200}mm", "i")
    """
    B6 LiDAR odometry:
    - distance to locked marker is the odometry ruler.
    - if start_dist = 700 and now = 450, moved about 250 mm.
    - forward to M1/M2; backward to HOME if HOME is behind.
    """
    global stop_requested

    m0 = marker_copy(target)
    if not m0 or not m0.get("locked"):
        event(f"B6 cannot drive: {target.upper()} not locked", "e")
        return False

    start_dist = float(m0["dist"])
    mode = b6_choose_drive_mode(target)
    stop_raw = B6_HOME_STOP_RAW if target == "home" else B6_TARGET_STOP_RAW

    if not b6_face_marker(bot, target, mode=mode, timeout=12):
        return False

    event(f"B6 driving {mode} to {target.upper()} until {stop_raw}mm", "i")

    t0 = time.time()
    last_reface = 0

    while time.time() - t0 < timeout:
        if stop_requested:
            b6_motor_stop(bot)
            return False

        m = marker_copy(target)
        if not m or not m.get("locked"):
            b6_motor_stop(bot)
            event(f"{target.upper()} marker lost while B6 driving", "e")
            return False

        dist = float(m["dist"])
        err, _ = b6_marker_error(target, mode)

        if err is None:
            b6_motor_stop(bot)
            return False

        if mode == "backward":
            moved = abs(dist - start_dist)
        else:
            moved = max(0, start_dist - dist)

        with lock:
            MISSION["moved_mm"] = round(moved, 1)
            MISSION["message"] = (
                f"B6 {mode} {target.upper()} stop={stop_raw:.0f}: "
                f"dist={dist:.0f}mm moved={moved:.0f}mm err={err:.1f}°"
            )

        # Stop at safe target distance.
        if dist <= stop_raw:
            b6_motor_stop(bot)
            event(f"B6 reached {target.upper()} dist={dist:.0f}mm", "k")
            return True

        # Emergency front stop only for forward driving.
        if mode == "forward" and b6_front_too_close(target, dist):
            b6_motor_stop(bot)
            event(f"B6 emergency front stop (front={dist:.0f}mm gap, dist_to_target={dist:.0f}mm)", "e")
            return False   # PHASE5: was True; emergency stop is NOT success

        # Re-face if angle goes bad.
        if abs(err) > B6_DRIVE_ANGLE_TOL_DEG and time.time() - last_reface > 0.7:
            b6_motor_stop(bot)
            if not b6_face_marker(bot, target, mode=mode, timeout=6):
                return False
            last_reface = time.time()

        fine = dist <= B6_SLOW_APPROACH_RAW

        if mode == "backward":
            b6_backward(bot, fine=fine)
        else:
            b6_forward(bot, fine=fine)

        time.sleep(0.06)

    b6_motor_stop(bot)
    event(f"B6 drive timeout {target.upper()}", "e")
    return False


def _old_servo_spray_step(bot):
    event(f"B6 SPRAY ON: S1 angle {SPRAY_ON_ANGLE}", "w")
    try:
        bot.set_pwm_servo(SPRAY_SERVO_ID, SPRAY_ON_ANGLE)
        time.sleep(SPRAY_SECONDS)
        bot.set_pwm_servo(SPRAY_SERVO_ID, SPRAY_OFF_ANGLE)
        event("B6 SPRAY OFF", "k")
        time.sleep(0.2)
        return True
    except Exception as e:
        event("B6 spray error: " + str(e), "e")
        try:
            bot.set_pwm_servo(SPRAY_SERVO_ID, SPRAY_OFF_ANGLE)
        except Exception:
            pass
        return False


def b6_preferred_face_target():
    """
    Priority:
    - If ALERT2 and M2 locked: face M2
    - Else if ALERT1 and M1 locked: face M1
    - Else face M1 by default if locked
    """
    with lock:
        a1 = bool(ESP.get("alert1"))
        a2 = bool(ESP.get("alert2"))

    m1 = marker_copy("m1")
    m2 = marker_copy("m2")

    if a2 and m2 and m2.get("locked"):
        return "m2"

    if a1 and m1 and m1.get("locked"):
        return "m1"

    if m1 and m1.get("locked"):
        return "m1"

    return None


def face_hold_loop():
    """
    Always-face loop.
    It only turns when robot is ON and no mission is active.
    It uses B6 pulse turns so it should not stall like the old weak turn.
    """
    bot = None
    last_target = None

    while True:
        try:
            if (not B6_AUTO_FACEHOLD) or (not robot_enabled) or mission_active:
                if bot is not None:
                    b6_motor_stop(bot)
                    try:
                        del bot
                    except Exception:
                        pass
                    bot = None
                time.sleep(0.20)
                continue

            target = b6_preferred_face_target()
            if not target:
                if bot is not None:
                    b6_motor_stop(bot)
                time.sleep(0.20)
                continue

            m = marker_copy(target)
            if not m or not m.get("locked"):
                if bot is not None:
                    b6_motor_stop(bot)
                time.sleep(0.20)
                continue

            if float(m.get("dist", 99999)) < B6_FACEHOLD_MIN_DIST:
                if bot is not None:
                    b6_motor_stop(bot)
                time.sleep(0.20)
                continue

            if bot is None:
                bot = open_bot()
                b6_motor_stop(bot)
                last_target = target
                event(f"B6 FACE-HOLD active: {target.upper()}", "i")

            if target != last_target:
                b6_motor_stop(bot)
                last_target = target
                event(f"B6 FACE-HOLD switched to {target.upper()}", "w")

            err, dist = b6_marker_error(target, mode="forward")
            if err is None:
                time.sleep(0.20)
                continue

            with lock:
                if MISSION.get("state") in ["IDLE", "DONE", "ERROR", "STOPPING", "FACE-HOLD"]:
                    MISSION["state"] = "FACE-HOLD"
                    MISSION["target"] = target.upper()
                    MISSION["message"] = f"B6 face-hold {target.upper()}: err={err:.1f}°"

            if abs(err) <= B6_FACE_TOL_DEG:
                b6_motor_stop(bot)
            else:
                b6_tank_turn(bot, 1 if err > 0 else -1, pulse=True)

            time.sleep(B6_FACEHOLD_INTERVAL_S)

        except Exception as e:
            event("B6 face-hold error: " + str(e), "e")
            try:
                if bot is not None:
                    b6_motor_stop(bot)
            except Exception:
                pass
            bot = None
            time.sleep(0.5)


@app.route('/api/debug_obstacles')
def api_debug_obstacles():
    """PHASE5 diagnostic: show what the planner sees as obstacles vs filters out.
    Helps verify the self-filter isn't eating real obstacles."""
    pts = scan_points(True)
    m1 = marker_copy("m1")
    obs = planning_obstacles(pts, m1)
    obs_set = set((round(o["x"],1), round(o["y"],1)) for o in obs)
    filtered = []
    kept = []
    for p in pts:
        key = (round(p["x"],1), round(p["y"],1))
        if key in obs_set:
            kept.append({"x": p["x"], "y": p["y"]})
        else:
            filtered.append({"x": p["x"], "y": p["y"]})
    return jsonify({
        "total_points": len(pts),
        "kept_as_obstacles": len(kept),
        "filtered_as_self_or_target": len(filtered),
        "kept": kept[:200],
        "filtered": filtered[:200],
        "footprint_radius_mm": 140,
    })


@app.route('/api/add_obstacle', methods=['POST'])
def api_add_obstacle():
    """PHASE5: place a keepout zone at clicked (x,y) in robot frame, radius default 150mm."""
    data = request.get_json(force=True)
    x = float(data.get('x', 0))
    y = float(data.get('y', 0))
    r = float(data.get('r', 150))
    with lock:
        S['obstacles'].append({"x": x, "y": y, "r": r})
        n = len(S['obstacles'])
    event(f"KEEPOUT zone #{n} placed at ({x:.0f},{y:.0f}) r={r:.0f}mm", "w")
    return jsonify(ok=True, count=n)


@app.route('/api/reset_odom', methods=['POST'])
def api_reset_odom():
    #_p5_odom_reset()  # bird-eye: keep odom across missions
    with lock: S['obstacles'] = []
    event("Odom + keepouts reset to (0,0,0°)", "w")
    return jsonify(ok=True)


@app.route('/api/clear_obstacles', methods=['POST'])
def api_clear_obstacles():
    with lock:
        n = len(S['obstacles'])
        S['obstacles'] = []
    event(f"Cleared {n} keepout zones", "k")
    return jsonify(ok=True)



@app.route("/api/debug_scan")
def api_debug_scan():
    """Read-only diagnostic: what does the raw LiDAR buffer actually contain,
    and how many returns survive each stage of the scan_points() filter?"""
    with lock:
        sc = list(disp_scan)
    hits = [(deg, v[0]) for deg, v in enumerate(sc) if v]
    dists = sorted(d for _, d in hits)
    sectors = {}
    for deg, d in hits:
        s = (deg // 45) * 45
        sectors.setdefault(s, []).append(d)
    stage_world = 0
    stage_window = 0
    for deg, d in hits:
        x, y = deg_xy(deg, d)
        if in_world(x, y):
            stage_world += 1
            if (-200 <= x <= ARENA_X_MAX + 200 and
                    -200 <= y <= ARENA_Y_MAX + 200):
                stage_window += 1
    return jsonify(
        raw_returns=len(hits),
        min_mm=(dists[0] if dists else None),
        max_mm=(dists[-1] if dists else None),
        median_mm=(dists[len(dists) // 2] if dists else None),
        survive_in_world=stage_world,
        survive_window=stage_window,
        sector_counts=dict((str(k), len(v)) for k, v in sorted(sectors.items())),
        sector_min_mm=dict((str(k), min(v)) for k, v in sorted(sectors.items())),
        max_lidar_mm=MAX_LIDAR_MM,
        world_bounds=[WORLD_X_MIN, WORLD_X_MAX, WORLD_Y_MIN, WORLD_Y_MAX],
    )



@app.route("/api/debug_imu")
def api_debug_imu():
    """READ-ONLY. Sample the board's fused yaw, the gyro rate and the encoders
    for ~2s. Issues NO motor command. Used to decide which rotation reference
    _spin() should close its loop on (integrated gyro rate under-reads ~4x)."""
    b = _odom_bot
    if b is None:
        return jsonify(ok=False, msg="odom bot not open")
    samples = []
    t0 = time.time()
    while time.time() - t0 < 2.0:
        row = {"t": round(time.time() - t0, 2)}
        try:
            a = b.get_imu_attitude_data()
            row["attitude"] = [round(float(v), 3) for v in a] if a else None
        except Exception as e:
            row["attitude_err"] = str(e)
        try:
            g = b.get_gyroscope_data()
            row["gyro"] = [round(float(v), 4) for v in g] if g else None
        except Exception as e:
            row["gyro_err"] = str(e)
        try:
            e_ = b.get_motor_encoder()
            row["enc"] = list(e_) if e_ else None
        except Exception as ex:
            row["enc_err"] = str(ex)
        samples.append(row)
        time.sleep(0.2)
    yaws = [s["attitude"][2] for s in samples
            if s.get("attitude") and len(s["attitude"]) >= 3]
    gz = [s["gyro"][2] for s in samples if s.get("gyro") and len(s["gyro"]) >= 3]
    return jsonify(
        ok=True,
        n=len(samples),
        yaw_first=(yaws[0] if yaws else None),
        yaw_last=(yaws[-1] if yaws else None),
        yaw_min=(min(yaws) if yaws else None),
        yaw_max=(max(yaws) if yaws else None),
        yaw_drift=(round(yaws[-1] - yaws[0], 3) if yaws else None),
        gz_min=(min(gz) if gz else None),
        gz_max=(max(gz) if gz else None),
        enc_first=(samples[0].get("enc") if samples else None),
        enc_last=(samples[-1].get("enc") if samples else None),
        sample0=(samples[0] if samples else None),
    )





@app.route('/api/logs/tail')
def api_logs_tail():
    """Last n lines of the persistent log, so it can be read without ssh."""
    try:
        n = max(1, min(2000, int(request.args.get('n', 150))))
    except Exception:
        n = 150
    grep = (request.args.get('grep') or '').strip()
    try:
        with open(LOG_FILE) as f:
            lines = [l.rstrip('\n') for l in f]
        if grep:
            lines = [l for l in lines if grep.lower() in l.lower()]
        size = os.path.getsize(LOG_FILE)
    except Exception as e:
        return jsonify(ok=False, msg=str(e))
    return jsonify(ok=True, lines=lines[-n:], total=len(lines), bytes=size,
                   file=LOG_FILE)


@app.route('/api/logs/runs')
def api_logs_runs():
    """Just the mission banners - a quick index of every run."""
    try:
        with open(LOG_FILE) as f:
            marks = [l.rstrip('\n') for l in f if l.startswith('===== MISSION')]
    except Exception as e:
        return jsonify(ok=False, msg=str(e))
    return jsonify(ok=True, runs=marks[-60:])


@app.route('/api/teach/drive', methods=['POST'])
def api_teach_drive():
    """One short bounded burst. Bounded in duty and duration by construction."""
    d = request.get_json(force=True) or {}
    step, msg = teach_burst(str(d.get('dir', '')), int(d.get('duty', 30)),
                            int(d.get('ms', 250)))
    if step is None:
        return jsonify(ok=False, msg=msg)
    return jsonify(ok=True, step=step, n=len(_teach["steps"]), rec=_teach["rec"])


@app.route('/api/teach/rec', methods=['POST'])
def api_teach_rec():
    d = request.get_json(force=True) or {}
    on = bool(d.get('on', True))
    if on:
        with _odom_lock:
            sx, sy, sth = _p5_odom["x"], _p5_odom["y"], _p5_odom["theta"]
        _teach.update({"rec": True, "steps": [], "t0": time.time(),
                       "start": (sx, sy, math.degrees(sth))})
        event("TEACH: recording from (%.0f,%.0f)" % (sx, sy), "k")
    else:
        _teach["rec"] = False
        event("TEACH: stopped, %d steps" % len(_teach["steps"]), "k")
    return jsonify(ok=True, rec=_teach["rec"], n=len(_teach["steps"]))


@app.route('/api/teach/save', methods=['POST'])
def api_teach_save():
    d = request.get_json(force=True) or {}
    if not _teach["steps"]:
        return jsonify(ok=False, msg="nothing recorded")
    _teach["rec"] = False
    fn, doc = teach_save(str(d.get('name', 'run')))
    event("TEACH: saved %d steps -> %s" % (len(doc["steps"]), fn), "k")
    return jsonify(ok=True, file=fn, steps=len(doc["steps"]),
                   waypoints=len(doc["waypoints"]))


@app.route('/api/teach/list')
def api_teach_list():
    return jsonify(ok=True, runs=teach_list(), rec=_teach["rec"],
                   n=len(_teach["steps"]))


@app.route('/api/teach/get')
def api_teach_get():
    """The whole recording, for export."""
    try:
        return jsonify(ok=True, doc=teach_load(request.args.get('name', '')))
    except Exception as e:
        return jsonify(ok=False, msg=str(e))


@app.route('/api/teach/preview', methods=['POST'])
def api_teach_preview():
    """Draw a saved run on the map without moving. Nothing drives."""
    d = request.get_json(force=True) or {}
    try:
        doc = teach_load(str(d.get('name', '')))
    except Exception as e:
        return jsonify(ok=False, msg=str(e))
    with _odom_lock:
        rx, ry, rt = _p5_odom["x"], _p5_odom["y"], _p5_odom["theta"]
    ct, st = math.cos(rt), math.sin(rt)
    pts = []
    for p in (doc.get("path") or []):
        dx, dy = p["x"] - rx, p["y"] - ry
        pts.append({"x": dx * ct - dy * st, "y": dx * st + dy * ct})
    with lock:
        if len(pts) >= 2:
            S["route_path"] = pts
        S["route_msg"] = "TEACH %s: %d steps, %d waypoints" % (
            doc.get("name"), len(doc.get("steps") or []),
            len(doc.get("waypoints") or []))
    return jsonify(ok=True, points=len(pts),
                   waypoints=len(doc.get("waypoints") or []))


@app.route('/api/teach/replay', methods=['POST'])
def api_teach_replay():
    d = request.get_json(force=True) or {}
    try:
        doc = teach_load(str(d.get('name', '')))
    except Exception as e:
        return jsonify(ok=False, msg=str(e))
    _teach["replay"] = doc.get("waypoints") or []
    if not _teach["replay"]:
        return jsonify(ok=False, msg="that run has no waypoints")
    ok, msg = start_mission("teach")
    return jsonify(ok=ok, msg=msg, waypoints=len(_teach["replay"]))


@app.route('/api/motor_test', methods=['POST'])
def api_motor_test():
    """WHEELS OFF THE GROUND. Drive ONE motor (or all four) at a given duty so
    the operator can see which wheels actually break loose, and at what duty.

    This is the diagnostic for "only two motors are turning": if M2 spins at 30
    but M1 needs 45, the turn controller must never command below 45.
    body: {"motor": 1|2|3|4|0, "duty": 40, "secs": 1.0}   motor 0 = all four
    """
    if mission_active:
        return jsonify(ok=False, msg='mission active - press STOP first')
    if not robot_enabled:
        return jsonify(ok=False, msg='ROBOT is OFF - turn it on first')
    data = request.get_json(force=True) or {}
    try:
        motor = int(data.get('motor', 0))
        duty = int(data.get('duty', 40))
        secs = float(data.get('secs', 1.0))
    except Exception:
        return jsonify(ok=False, msg='bad args')
    if motor not in (0, 1, 2, 3, 4):
        return jsonify(ok=False, msg='motor must be 0..4')
    duty = max(-90, min(90, duty))
    secs = max(0.1, min(3.0, secs))
    b = open_bot()
    if b is None:
        return jsonify(ok=False, msg='cannot open motor board')
    e0 = None
    try:
        e0 = b.get_motor_encoder()
    except Exception:
        pass
    m = [0, 0, 0, 0]
    if motor == 0:
        m = [duty, duty, duty, duty]
    else:
        m[motor - 1] = duty
    event("MOTOR TEST m%d duty=%d for %.1fs" % (motor, duty, secs), "k")
    try:
        b.set_motor(m[0], m[1], m[2], m[3])
        time.sleep(secs)
    finally:
        try:
            b.set_motor(0, 0, 0, 0)
        except Exception:
            pass
    e1 = None
    try:
        e1 = b.get_motor_encoder()
    except Exception:
        pass
    delta = None
    if e0 and e1:
        delta = [int(e1[i] - e0[i]) for i in range(4)]
    return jsonify(ok=True, motor=motor, duty=duty, secs=secs,
                   sent=m, enc_delta=delta,
                   note='encoder deltas are unreliable while odom polls the '
                        'same serial link - TRUST YOUR EYES, not this number')


@app.route('/api/plan_preview', methods=['POST'])
def api_plan_preview():
    """Plan the route and draw it, WITHOUT driving. Nothing moves."""
    data = request.get_json(force=True) or {}
    target = str(data.get('target', 'm2')).lower()
    plan = dia_plan(target)
    with lock:
        if plan.get('path'):
            S["route_path"] = plan['path']
        S["route_msg"] = ("PREVIEW " if plan.get('ok') else "PREVIEW FAILED ") + \
                         str(plan.get('msg', ''))
    event("PREVIEW %s" % plan.get('msg', '?'), "k" if plan.get('ok') else "w")
    return jsonify(**plan)


@app.route('/api/test_turn', methods=['POST'])
def api_test_turn():
    """Operator-triggered ISOLATED turn, so turn accuracy can be checked without
    running a whole mission. Turns in place by `deg` and reports measured yaw."""
    global mission_active
    data = request.get_json(force=True)
    try:
        deg = float(data.get('deg', 45))
    except Exception:
        return jsonify(ok=False, msg='bad deg')
    if abs(deg) > 180:
        return jsonify(ok=False, msg='use |deg| <= 180')
    if mission_active:
        return jsonify(ok=False, msg='mission active - press STOP first')
    if not robot_enabled:
        return jsonify(ok=False, msg='ROBOT is OFF - turn it on first')
    b = open_bot()
    if b is None:
        return jsonify(ok=False, msg='cannot open motor board')
    y0 = yaw_read(b)
    event("TEST TURN %+.0f deg requested" % deg, "k")
    try:
        got = yaw_spin(b, deg)
    finally:
        try: b.set_motor(0, 0, 0, 0)
        except Exception: pass
    y1 = yaw_read(b)
    return jsonify(ok=True, requested=deg, measured=round(got, 1),
                   err=round(deg - got, 1),
                   yaw_before=y0, yaw_after=y1,
                   yaw_sign=TURN_YAW_SIGN)



def _scan_vec():
    """360-bin range vector from the live LiDAR buffer (0 = no return)."""
    with lock:
        sc = list(disp_scan)
    return [(v[0] if v else 0) for v in sc]


def _best_shift(r0, r1, step=2, min_pairs=40):
    """Rotation (deg) that best aligns scan r1 onto r0, by brute-force search.

    If the chassis rotated by +s, a feature previously at bin a is now at a-s,
    so r1[a] ~= r0[a+s]. Returns (shift, mean_abs_residual, pairs). This is
    ground truth that shares NO hardware with the gyro or the fused yaw, which
    is the whole point - this rover has had two self-consistent sensor loops
    hide wrong polarities already.
    """
    best_s, best_m, best_n = None, None, 0
    for s in range(360):
        tot = 0.0
        n = 0
        for a in range(0, 360, step):
            x = r1[a]
            y = r0[(a + s) % 360]
            if x and y:
                tot += abs(x - y)
                n += 1
        if n >= min_pairs:
            m = tot / n
            if best_m is None or m < best_m:
                best_s, best_m, best_n = s, m, n
    return best_s, best_m, best_n


def _wrap180(d):
    while d > 180: d -= 360
    while d <= -180: d += 360
    return d


@app.route('/api/turn_verify', methods=['POST'])
def api_turn_verify():
    """Turn in place, then measure the REAL rotation by LiDAR scan matching.

    Reports the commanded angle, what the fused yaw thinks, and what the LiDAR
    independently measured. Agreement between yaw and LiDAR is the acceptance
    test; the gyro is not trusted at all any more.
    """
    global mission_active
    data = request.get_json(force=True)
    try:
        deg = float(data.get('deg', 45))
    except Exception:
        return jsonify(ok=False, msg='bad deg')
    if abs(deg) > 180:
        return jsonify(ok=False, msg='use |deg| <= 180')
    if mission_active:
        return jsonify(ok=False, msg='mission active - press STOP first')
    if not robot_enabled:
        return jsonify(ok=False, msg='ROBOT is OFF')
    b = open_bot()
    if b is None:
        return jsonify(ok=False, msg='cannot open motor board')

    time.sleep(0.6)
    r0 = _scan_vec()
    y0 = yaw_read(b)
    n0 = sum(1 for v in r0 if v)
    if n0 < 60:
        return jsonify(ok=False, msg='too few LiDAR returns (%d) to verify' % n0)

    event("TURN VERIFY %+.0f deg" % deg, "k")
    try:
        got = yaw_spin(b, deg)
    finally:
        try: b.set_motor(0, 0, 0, 0)
        except Exception: pass

    time.sleep(1.0)               # let the LiDAR complete fresh revolutions
    r1 = _scan_vec()
    y1 = yaw_read(b)
    shift, resid, pairs = _best_shift(r0, r1)

    lidar_deg = _wrap180(shift) if shift is not None else None
    yaw_deg = _wrap180(y1 - y0) if (y0 is not None and y1 is not None) else None

    # Which sign convention links LiDAR bins to yaw? Report both readings and
    # the two candidate agreements rather than assuming.
    agree = None
    if lidar_deg is not None and yaw_deg is not None:
        agree = min(abs(_wrap180(lidar_deg - yaw_deg)),
                    abs(_wrap180(-lidar_deg - yaw_deg)))

    return jsonify(
        ok=True,
        requested=deg,
        yaw_measured=(round(yaw_deg, 1) if yaw_deg is not None else None),
        yaw_reported_by_spin=round(got, 1),
        lidar_measured_abs=(round(lidar_deg, 1) if lidar_deg is not None else None),
        lidar_vs_yaw_mismatch=(round(agree, 1) if agree is not None else None),
        match_residual_mm=(round(resid, 1) if resid is not None else None),
        match_pairs=pairs,
        scan_returns_before=n0,
        scan_returns_after=sum(1 for v in r1 if v),
        yaw_before=y0, yaw_after=y1,
        yaw_sign=TURN_YAW_SIGN,
    )



@app.route('/api/calib_turn', methods=['POST'])
def api_calib_turn():
    """Open-loop calibration spin. Drives ONE raw motor pattern for `sec`
    seconds and reports what every sensor said, against LiDAR scan-matching as
    ground truth.

    Pattern is named A/B rather than left/right on purpose: which pattern turns
    which way is one of the things being measured, not assumed. Nothing here
    closes a loop, so no sensor can hide its own error.
    """
    global mission_active, stop_requested
    data = request.get_json(force=True)
    try:
        sec = float(data.get('sec', 3.0))
        pw = int(data.get('power', 30))
        pat = str(data.get('pattern', data.get('dir', 'a'))).lower()
    except Exception:
        return jsonify(ok=False, msg='bad args')
    if not (0.2 <= sec <= 5.0):
        return jsonify(ok=False, msg='sec must be 0.2..5.0')
    if not (10 <= pw <= 40):
        return jsonify(ok=False, msg='power must be 10..40')
    if pat in ('a', 'left', 'l'):
        pat = 'A'
    elif pat in ('b', 'right', 'r'):
        pat = 'B'
    else:
        return jsonify(ok=False, msg="pattern must be A or B")
    if mission_active:
        return jsonify(ok=False, msg='mission active - press STOP first')
    if not robot_enabled:
        return jsonify(ok=False, msg='ROBOT is OFF')
    b = open_bot()
    if b is None:
        return jsonify(ok=False, msg='cannot open motor board')

    def _enc():
        try:
            e = b.get_motor_encoder()
            return list(e) if e else None
        except Exception:
            return None

    def _gz():
        try:
            g = b.get_gyroscope_data()
            return float(g[2]) if g else 0.0
        except Exception:
            return 0.0

    time.sleep(0.6)
    r0 = _scan_vec()
    n0 = sum(1 for v in r0 if v)
    if n0 < 60:
        return jsonify(ok=False, msg='too few LiDAR returns (%d)' % n0)
    y0 = yaw_read(b)
    e0 = _enc()

    # An explicit, bounded, operator-triggered calibration clears a latched STOP.
    # Otherwise the run silently does nothing and reads like a dead motor board.
    if stop_requested:
        event("CALIB: clearing latched STOP", "w")
        stop_requested = False
    gyro_int = 0.0          # integrated gyro rate, treating it as rad/s
    yaw_track = []
    t0 = time.time()
    lt = t0
    event("CALIB pattern %s power %d for %.1fs" % (pat, pw, sec), "k")
    try:
        while time.time() - t0 < sec:
            if stop_requested:
                break
            if pat == 'A':
                b.set_motor(-pw, -pw, +pw, +pw)
            else:
                b.set_motor(+pw, +pw, -pw, -pw)
            now = time.time()
            dt = now - lt
            lt = now
            if 0 < dt < 0.5:
                gyro_int += _gz() * dt
            yv = yaw_read(b)
            if yv is not None:
                yaw_track.append(round(yv, 2))
            time.sleep(0.08)
    finally:
        try: b.set_motor(0, 0, 0, 0)
        except Exception: pass

    time.sleep(1.2)          # coast out, then let the LiDAR finish revolutions
    r1 = _scan_vec()
    y1 = yaw_read(b)
    e1 = _enc()
    shift, resid, pairs = _best_shift(r0, r1)

    lidar_deg = _wrap180(shift) if shift is not None else None
    yaw_deg = _wrap180(y1 - y0) if (y0 is not None and y1 is not None) else None
    gyro_deg = math.degrees(gyro_int)

    enc_delta = None
    enc_lr = None
    if e0 and e1 and len(e0) == 4 and len(e1) == 4:
        enc_delta = [e1[i] - e0[i] for i in range(4)]
        # left pair vs right pair, whichever way they are wired
        enc_lr = [enc_delta[0] + enc_delta[1], enc_delta[2] + enc_delta[3]]

    def _ratio(truth, meas):
        if truth is None or meas is None or abs(meas) < 1e-6:
            return None
        return round(abs(truth) / abs(meas), 3)

    return jsonify(
        ok=True,
        pattern=pat, power=pw, seconds=sec,
        lidar_rotation_deg=(round(lidar_deg, 1) if lidar_deg is not None else None),
        lidar_shift_raw=shift,
        match_residual_mm=(round(resid, 1) if resid is not None else None),
        match_pairs=pairs,
        yaw_delta_deg=(round(yaw_deg, 1) if yaw_deg is not None else None),
        gyro_integral_deg=round(gyro_deg, 1),
        gyro_scale_error=_ratio(lidar_deg, gyro_deg),
        yaw_scale_error=_ratio(lidar_deg, yaw_deg),
        enc_delta=enc_delta,
        enc_left_right=enc_lr,
        yaw_before=y0, yaw_after=y1,
        yaw_track=yaw_track[:40],
        scan_returns=[n0, sum(1 for v in r1 if v)],
    )



_SCAN_REF = {"vec": None, "t": 0.0}


@app.route('/api/scan_ref', methods=['POST'])
def api_scan_ref():
    """Latch the current LiDAR frame as a heading reference. No motion."""
    v = _scan_vec()
    n = sum(1 for x in v if x)
    if n < 60:
        return jsonify(ok=False, msg='too few returns (%d)' % n)
    _SCAN_REF["vec"] = v
    _SCAN_REF["t"] = time.time()
    return jsonify(ok=True, returns=n)


@app.route('/api/scan_cmp', methods=['GET'])
def api_scan_cmp():
    """Rotation from the latched reference to now. No motion.

    Measuring a whole turn SEQUENCE against one reference beats summing the
    per-turn numbers: if the rover ends near where it started, there is almost
    no translation left to bias the rotational match, so the residual is a
    trustworthy confidence signal in a way a single big turn's never is.
    """
    if _SCAN_REF["vec"] is None:
        return jsonify(ok=False, msg='no reference latched')
    v = _scan_vec()
    shift, resid, pairs = _best_shift(_SCAN_REF["vec"], v)
    return jsonify(
        ok=True,
        rotation_deg=(_wrap180(shift) if shift is not None else None),
        residual_mm=(round(resid, 1) if resid is not None else None),
        pairs=pairs,
        age_s=round(time.time() - _SCAN_REF["t"], 1),
        returns=sum(1 for x in v if x),
    )



@app.route('/api/set_rbias', methods=['POST'])
def api_set_rbias():
    """Read or set RIGHT_DUTY_BIAS live, so it can be swept without a restart."""
    global RIGHT_DUTY_BIAS
    data = request.get_json(force=True, silent=True) or {}
    if 'bias' in data:
        try:
            v = float(data['bias'])
        except Exception:
            return jsonify(ok=False, msg='bad bias')
        if not (-20.0 <= v <= 20.0):
            return jsonify(ok=False, msg='bias must be -20..20')
        RIGHT_DUTY_BIAS = v
        event("RIGHT_DUTY_BIAS = %.1f" % v, "k")
    return jsonify(ok=True, bias=RIGHT_DUTY_BIAS)



@app.route('/api/test_straight', methods=['POST'])
def api_test_straight():
    """Open-loop straight burst, to measure VEER.

    Deliberately open-loop: the normal drive path has a heading-correction term
    that would hide a side-to-side imbalance rather than reveal it. Reports the
    encoder left:right balance and the rotation LiDAR saw. Straight = both ~0.

    Forward is NEGATIVE duty on this chassis (see the file header).
    """
    global mission_active
    data = request.get_json(force=True, silent=True) or {}
    try:
        sec = float(data.get('sec', 1.0))
        pw = int(data.get('power', 30))
        rev = bool(data.get('rev', False))
    except Exception:
        return jsonify(ok=False, msg='bad args')
    if not (0.2 <= sec <= 3.0):
        return jsonify(ok=False, msg='sec must be 0.2..3.0')
    if not (10 <= pw <= 40):
        return jsonify(ok=False, msg='power must be 10..40')
    if mission_active:
        return jsonify(ok=False, msg='mission active - press STOP first')
    if not robot_enabled:
        return jsonify(ok=False, msg='ROBOT is OFF')

    need = 600 if not rev else 0
    with lock:
        gap = S.get("front_gap", 0)
    if not rev and (not gap or gap < need):
        return jsonify(ok=False, msg='front gap %s mm < %d needed' % (gap, need))

    b = open_bot()
    if b is None:
        return jsonify(ok=False, msg='cannot open motor board')

    global stop_requested
    if stop_requested:
        stop_requested = False
        event("STRAIGHT: clearing latched STOP", "w")

    def _enc():
        try:
            e = b.get_motor_encoder()
            return list(e) if e else None
        except Exception:
            return None

    time.sleep(0.5)
    r0 = _scan_vec()
    n0 = sum(1 for v in r0 if v)
    if n0 < 60:
        return jsonify(ok=False, msg='too few LiDAR returns (%d)' % n0)
    e0 = _enc()

    d = pw if rev else -pw          # negative duty drives forward
    event("STRAIGHT %s pw%d %.1fs (gap %s)" % ("REV" if rev else "FWD", pw, sec, gap), "k")
    t0 = time.time()
    try:
        while time.time() - t0 < sec:
            if stop_requested:
                break
            b.set_motor(d, d, d, d)
            time.sleep(0.05)
    finally:
        try: b.set_motor(0, 0, 0, 0)
        except Exception: pass

    time.sleep(1.2)
    e1 = _enc()
    r1 = _scan_vec()
    shift, resid, pairs = _best_shift(r0, r1)

    enc_lr = None
    ratio = None
    if e0 and e1 and len(e0) == 4 and len(e1) == 4:
        dd = [e1[i] - e0[i] for i in range(4)]
        enc_lr = [dd[0] + dd[1], dd[2] + dd[3]]
        if enc_lr[1]:
            ratio = round(abs(enc_lr[0]) / abs(enc_lr[1]), 3)

    return jsonify(
        ok=True, power=pw, seconds=sec, reverse=rev,
        veer_deg=(_wrap180(shift) if shift is not None else None),
        residual_mm=(round(resid, 1) if resid is not None else None),
        pairs=pairs,
        enc_left_right=enc_lr, enc_ratio=ratio,
        rbias=RIGHT_DUTY_BIAS,
        front_gap_before=gap,
    )




# =============================================================================
# TURN CONTROLLER v3 - equal WHEEL SPEED, slow, IMU-closed
# =============================================================================
TURN_HZ3           = 20.0    # control ticks/s (IMU + encoder read per tick)
TURN_RATE_FAST     = 600.0   # counts/s per side pair  (~13 deg/s) - "slow"
TURN_RATE_SLOW     = 200.0   # counts/s when nearly there (~4 deg/s)
TURN_RATE_PER_DEG  = 26.0    # taper: target rate = |remaining| * this
TURN_DUTY_MAX      = 46      # ceiling - "powerful": the loop may need it
TURN_DUTY_MIN      = 24      # both sides always at least this - all four wheels turn
TURN_DUTY_CRUISE   = 32      # duty when far from target; tapers to MIN as it closes
TURN_TRIM_WIN_S    = 0.30    # encoder averaging window for the balance trim
TURN_TRIM_STEP     = 1.0     # duty per window - deliberately slow
TURN_TRIM_MAX      = 0.0     # DISABLED - see below. 8.0 to re-enable.
#   The balance trim reads encoders, and encoder reads on this rover are
#   NOT trustworthy while odom_loop is polling the same board: one 90deg
#   turn reported M1=11422/M2=3118 and M3=-183/M4=-2911, another reported
#   M1=16649/M2=220, and an open-loop burst minutes earlier had the left
#   pair balanced at -688/-728. The counts were also ~5x too large for the
#   angle turned. Servoing on that is worse than not servoing, so both
#   sides now get the SAME duty and the IMU alone closes the angle.
#   Fix the encoder read path (one owner for the serial link) before
#   re-enabling this - do not re-tune it against these numbers.
TURN_DUTY_FF       = 22.0    # feedforward seed, right at the measured deadzone
TURN_KP3           = 0.010   # duty per (count/s) of rate error
TURN_KI3           = 0.030   # duty per count of accumulated rate error
TURN_SETTLE_S      = 0.40
TURN_TOL3_DEG      = 2.5
TURN_MAX_S         = 22.0
TURN_STALL_S       = 2.5
TURN_ATTEMPTS      = 4


# TURN v5 - the LiDAR closes the turn. The IMU is only a witness.
#
# v4 was mechanically fine (all four wheels moved) but it closed the loop on
# yaw_read()*YAW_SCALE*YAW_MEAS_SIGN, and YAW_SCALE is wrong: v4 reported
# "rotated +90.0 (err +0.0)" on a turn the LiDAR measured at +162, with the odom
# heading independently landing at 112.8 deg. YAW_SCALE has been "corrected" in
# both directions across sessions and cannot be trusted.
#
# LiDAR scan-matching needs NO scale constant and shares no hardware with the
# IMU, so it is the reference. The loop is:
#     latch a reference scan
#     repeat: measure rotation vs reference
#             if within tolerance -> done
#             pulse the motors briefly, STOP, settle, measure again
#
# Every measurement is taken STANDING STILL. That is what kills the overshoot:
# there is no coasting left to account for by the time we read the angle, and
# no momentum can build because the motors are never on for long. Each pulse is
# short and POWERFUL (all four wheels, well above breakaway) while the net
# rotation stays slow - which is what "slow and powerful" actually requires.
# ============================================================================
TURN_V5_ENABLED    = True
TURN_V5_TOL        = 3.0    # deg; the scan match has 1 deg resolution
TURN_V5_MAX_S      = 60.0
TURN_V5_SETTLE_S   = 0.55   # the buffer swaps on the LiDAR's OWN revolution
                            # boundary, not on motor-stop, so allow several
                            # revolutions (measured 9.9Hz) plus mechanical settle
TURN_V5_PULSE_D    = 55     # duty - comfortably above every wheel's breakaway
TURN_V5_PULSE_BIG  = 0.16   # pulse length when far from target. Operator
                            # called the second turn 'too harsh' twice, so
                            # shorter bursts - same duty, so the wheels
                            # still break loose, just less per pulse.
TURN_V5_PULSE_SML  = 0.07   # pulse length when close
TURN_V5_BIG_DEG    = 40.0   # switch to the short fine pulses earlier, so
                            # the last 40 deg of every turn is gentle
TURN_V5_MAXPULSE   = 70
TURN_V5_MIN_PAIRS  = 45     # below this the scan match is not trustworthy.
                            # Was 60; at M2 the rover sits in a corner with
                            # fewer usable bearings and the match was being
                            # rejected, dropping the dock onto the IMU.
TURN_V5_MAX_RESID  = 450.0  # was 300; at the zone the rover sits in a
                            # corner and a good match still scored 341,
                            # so it was rejected and the turn fell to the
                            # IMU, which then turned the wrong amount
TURN_SEARCH_PAD    = 35.0   # search this far beyond the commanded angle
TURN_RATIO_MAX     = 0.70   # best cost / median cost. A real match scores ~0.02-0.03
                            # of a random shift IN SIMULATION, but REAL scans in this room score
                            # 0.20-0.22 mid-arena and 0.40-0.50 NEAR THE ZONE, where the rover
                            # sits close to structure and the cost curve flattens. 0.40
                            # rejected every dock turn and aborted the mission. This is
                            # now a GARBAGE-ONLY check: the runaway case it was meant to
                            # catch is already caught by the global-beat veto (true shift
                            # scored 13 vs the windowed 365 - a 28x tell). The turn that
                            # lied scored 0.63, so 0.40 separates them. Calibrated on the
                            # robot, not in the simulator - 0.15 rejected every real turn.
TURN_GLOBAL_BEAT   = 0.5    # a shift outside the window must fit at least twice
                            # as well before we distrust the windowed answer.
TURN_GLOBAL_MIN_SEP= 20     # ...and be at least this many degrees away from it.
TURN_V5_CONF       = 1.12   # the runner-up angle must fit this much WORSE.
                            # Was 1.25, which is too strict in a corner.
TURN_V5_FALLBACK_N = 4      # consecutive unusable LiDAR reads before giving
                            # up. Do NOT keep turning on the IMU: its scale
                            # is wrong, and that is exactly what span the
                            # rover through 15 pulses at the dock.
DOCK_FACE_DEG      = 25.0   # only turn during the dock if worse than this
DOCK_MAX_SPINS     = 1      # ...and at most ONCE. Chasing a bearing to a
                            # point you are standing on walks you in a
                            # circle around it.
DOCK_BEARING_MIN_MM = 150.0 # below this, the bearing to the target is
                            # meaningless - a few mm of position error
                            # swings it tens of degrees. Never steer on it.
DOCK_SQUARE_TOL    = 4.0    # square up to 'straight' within this
DOCK_NUDGE_MIN_MM  = 25.0   # ignore anything smaller than this
DOCK_NUDGE_MAX_MM  = 250.0  # and never nudge further than this in one go
TURN_ABORT_DEG     = 25.0   # abort a leg only on a genuinely large shortfall
TURN_SPLIT_DEG     = 120.0  # split turns bigger than this. The scan match
                            # cannot distinguish +180 from -180, so a single
                            # near-180 turn is the one case where it can be
                            # confidently wrong AND drive the wrong way.
DOCK_LAT_MIN       = 25.0   # ignore sideways error smaller than this
DOCK_LAT_MAX       = 250.0  # and do not try to dogleg more than this
REAR_MIN_TRUST_MM = 150.0   # was 230: anything nearer was dismissed as our
                            # own chassis, so an obstacle we were about to
                            # reverse INTO was invisible exactly when it
                            # mattered. The rover rammed a box backwards.  # A return behind us closer than this is our own
                            # chassis leaking past SELF_FILTER_MM (165), not
                            # an obstacle - the half-diagonal is about the
                            # same. Readings of 161-175mm cut every reverse
                            # to nothing: the guard was braking for itself.
                            # Below this the LiDAR simply cannot tell us
                            # anything useful, so we do not pretend it can.
REV_CLEAR_MM       = 90.0
REV_STOP_MM        = 170.0  # stop the reverse if anything is this close behind
                            # (chassis tail returns nothing above 150mm - measured
                            #  893mm clear with the arena empty, so this is honest)   # keep this much between the tail and whatever is
                            # behind when reversing. Cannot see closer than
                            # SELF_FILTER_MM (165) - our own body - so this is
                            # a clamp on the MOVE, not a proximity alarm.
DOCK_SETTLE_S      = 0.5    # odom_loop integrates asynchronously, so reading
                            # _p5_odom the instant _fwd returns gives a STALE
                            # pose. The dock reversed 93mm on a stale reading
                            # when it needed 21. Let it catch up first.
PLAN_BACKOFF_MM    = 100.0  # if no route exists, retreat this far the way we
                            # came (known clear) and replan once
RETRACE_HOME       = False  # False = plan a fresh diamond home (self-
                            # correcting). True = replay the outbound legs
                            # backwards, which is blind and broke twice.
TURN_V5_STALL_N    = 5      # dead pulses before escalating the duty
TURN_V5_DUTY_CAP   = 80


_LIDAR_WHY = ""


def lidar_rotation(ref, expect=None):
    """Rotation (deg, signed) since the reference scan, or None if not trusted.

    History, because both extremes have already bitten this robot:

      * Searching all 360 once let a flat wall fit 3% better than the truth
        (395 vs 382) and VETO a good measurement.
      * Windowing to the commanded angle +/- TURN_SEARCH_PAD fixed that, but
        then a turn that really went ~171 deg was clamped into a 90 deg window
        and reported as a confident +84. The residual was 365mm where the truth
        scored 13mm - a 28x tell that nothing looked at, because the ambiguity
        test is skipped when windowed and 365 passes TURN_V5_MAX_RESID (450).

    So: keep the window as the ANSWER, but always build the full cost curve and
    let it VETO. Two published tests, from Cartographer's min_score and CSM's
    restart_threshold_mean_error - a match is only believable if it is much
    better than a RANDOM shift:

        ratio = cost[best] / median(cost)      good ~0.02-0.03, the bad one 0.63

    If some shift far outside the window fits dramatically better, the window
    missed the truth and we say so instead of driving on it.
    """
    global _LIDAR_WHY
    if not ref:
        _LIDAR_WHY = "no reference scan"
        return None
    try:
        cur = _scan_vec()
    except Exception:
        _LIDAR_WHY = "no scan"
        return None

    try:
        import numpy as _np
        _c = _np.asarray(cur, dtype=float)
        _r = _np.asarray(ref, dtype=float)
        if _c.size != 360 or _r.size != 360:
            _LIDAR_WHY = "scan length %d/%d" % (_c.size, _r.size)
            return None
        _A = _np.arange(0, 360, 2)                 # same bearings the old loop used
        _S = _np.arange(360)
        _idx = (_A[None, :] + _S[:, None]) % 360   # [shift, bearing]
        _R = _r[_idx]
        _C = _c[_A][None, :]
        _M = (_R > 0) & (_C > 0)
        _n = _M.sum(1)
        _d = _np.where(_M, _np.abs(_R - _C), 0.0).sum(1)
        with _np.errstate(invalid="ignore"):
            cost = _np.where(_n >= TURN_V5_MIN_PAIRS, _d / _np.maximum(_n, 1), _np.nan)
    except Exception as _e:
        _LIDAR_WHY = "cost curve failed: %s" % _e
        return None

    if not _np.isfinite(cost).any():
        _LIDAR_WHY = "too few overlapping bearings (need %d)" % TURN_V5_MIN_PAIRS
        return None

    g_s = int(_np.nanargmin(cost))
    med = float(_np.nanmedian(cost))

    if expect is None:
        best_s = g_s
        windowed = False
    else:
        lo = int(min(0.0, expect) - TURN_SEARCH_PAD)
        hi = int(max(0.0, expect) + TURN_SEARCH_PAD)
        w = _np.array([s % 360 for s in range(lo, hi + 1)], dtype=int)
        wc = cost[w]
        if not _np.isfinite(wc).any():
            _LIDAR_WHY = "too few overlapping bearings (need %d)" % TURN_V5_MIN_PAIRS
            return None
        best_s = int(w[int(_np.nanargmin(wc))])
        windowed = True

    best_m = float(cost[best_s])

    # --- VETO 1: did some shift far outside the window fit dramatically better?
    if windowed:
        sep = abs(((g_s - best_s + 180) % 360) - 180)
        if sep > TURN_GLOBAL_MIN_SEP and cost[g_s] < best_m * TURN_GLOBAL_BEAT:
            _LIDAR_WHY = ("window missed it: %+d fits %.0f but %+d fits %.0f "
                          "- the turn overshot the search band"
                          % (((best_s + 180) % 360) - 180, best_m,
                             ((g_s + 180) % 360) - 180, cost[g_s]))
            return None

    # --- VETO 2: is the winner actually better than a random shift?
    if med > 1e-6:
        ratio = best_m / med
        if ratio > TURN_RATIO_MAX:
            _LIDAR_WHY = ("weak match: %.0f vs median %.0f (ratio %.2f > %.2f)"
                          % (best_m, med, ratio, TURN_RATIO_MAX))
            return None

    if best_m > TURN_V5_MAX_RESID:
        _LIDAR_WHY = "residual %.0f > %.0f" % (best_m, TURN_V5_MAX_RESID)
        return None

    if not windowed:
        runner = None
        for s in range(360):
            if abs(((s - best_s + 180) % 360) - 180) < 15:
                continue
            m = cost[s]
            if _np.isfinite(m) and (runner is None or m < runner):
                runner = float(m)
        if runner is not None and best_m and runner < best_m * TURN_V5_CONF:
            _LIDAR_WHY = ("ambiguous: another angle fits nearly as well "
                          "(%.0f vs %.0f)" % (runner, best_m))
            return None

    # --- sub-bin refinement (Diosi & Kleeman parabolic interpolation).
    # One bin is 1 deg, which at 2600mm range is 45mm of arc - worth refining.
    sub = 0.0
    a_, b_, c_ = cost[(best_s - 1) % 360], cost[best_s], cost[(best_s + 1) % 360]
    if _np.isfinite(a_) and _np.isfinite(c_) and a_ > b_ and c_ > b_:
        D = a_ + c_ - 2.0 * b_
        if abs(D) > 1e-9:
            d_ = (a_ - c_) / (2.0 * D)
            if abs(d_) < 1.0:
                sub = float(d_)

    val = ((best_s + 180.0) % 360.0) - 180.0 + sub
    if expect is not None and abs(val) > abs(expect) + 60.0:
        _LIDAR_WHY = "implausible %+.0f for a %+.0f turn" % (val, expect)
        return None
    _LIDAR_WHY = ""
    return val


# ============================================================
# SIMPLE ROUTE - the operator's exact mission shape
# ============================================================
SIMPLE_ROUTE      = True    # False -> the old diamond
SR_FRONT_CONE     = 20     # half-angle of the raw front cone, degrees
SR_SELF_MM        = 150.0  # returns nearer than this are our own structure
SR_ZONE_STOP_MM   = 150.0   # full stop this far from the zone centre.
                            # 30 meant CONTACT: odom under-reads the distance
                            # travelled, so 'stopped 229mm short' was the rover
                            # physically touching the node. 100 buys margin for
                            # that error rather than pretending it is not there.
SR_HOME_STOP_MM   = 50.0    # reverse until this far from home
SR_OUT_CLEAR_MM   = 240.0   # how far LEFT of the direct line the mid point sits
SR_FACE_TOL_DEG   = 3.0     # "LiDAR confirms it faces the zone" means this
SR_FACE_TRIES     = 3       # one turn plus at most two LiDAR corrections
SR_SPLIT_DEG      = 30.0   # never command more than this in one go
SR_MIN_OUT_DEG    = 46.0   # operator wants a wider turn out
SR_FINAL_BACK_MM  = 200.0  # settle this far back into the start box at the end
SR_NUDGE_DEG      = 22.0   # small correction when a reverse is blocked
SR_BACKOFF_MM     = 180.0  # step8: clear the node, no more. Reversing the
                           # whole approach leg is what turned a 43 deg
                           # rear-on-home turn into an 85 deg one.   # the FIRST turn must be at least this - a shallow
                           # turn-out is what forced a 79 deg second turn.
                           # MEASURED TRADE-OFF with the obstacle under M2:
                           #   min-out 10-20 -> turn2 65, leg2 379, total 87 deg
                           #   min-out 30    -> turn2 75, leg2 487, total 106
                           #   min-out 50    -> turn2 97, leg2 719, total 148
                           # A BIGGER first turn makes the second turn AND the
                           # final approach worse. 20 gives the least turning.
SR_DRIVE_DUTY     = 24     # 20 crawled at ~28mm/s and legs hit the timeout
SR_APPROACH_DUTY  = 25     # MEASURED CLIFF: duty 24 gives ~205mm/s, duty 22
                           # gives ~21mm/s - a 10x drop for 2 counts. The real
                           # drive threshold is ~23-24, not the 18 assumed. At
                           # 22 the approach crawled and timed out at 478/795mm,
                           # leaving the rover 356mm from the zone.
SR_MIN_TURN_DEG   = 2.0
SR_MIN_LEG_MM     = 30.0
_sr_meta          = {}      # carries leg-5 distance from the out leg to the return

# ============================================================
# HYBRID TURN - continuous gyro motion, LiDAR verification
# ============================================================
# The nationals build turned in ONE FLUID MOTION: set the motors once, then
# integrate the gyro RATE at 20Hz until the angle is reached. The later
# "improvement" replaced that with pulse-stop-scanmatch-repeat, up to 12 times
# per turn - which is the visible 5-degree stepping the operator objects to.
#
# But pure gyro is not trustworthy either: this one under-reads, and by an
# inconsistent amount (measured ratios 1.62 / 1.84 / 1.91 against the LiDAR on
# three turns today). That is a SCALE error, so it can be LEARNED. Hence:
#
#   GYRO  drives the motion   - high rate, works WHILE MOVING, smooth
#   LIDAR verifies at the end - absolute, drift-free, and it TEACHES the gyro
#                               its scale factor for the next turn
#
# Neither works alone. The gyro cannot give absolute angle; the LiDAR cannot
# measure during motion because a moving scan is smeared. Together they cover
# exactly each other's weakness - that is what "hybrid" means here.
#
# This also fills a real hole: ODOM_INTEGRATE_THETA is False, so heading comes
# ONLY from lidar_rotation. When that vetoes, the robot currently has no
# heading source at all. The gyro is that source.

USE_HYBRID_TURN = True    # False -> fall back to the old pulsed v5
HYB_DUTY        = 50      # ~65 deg/s measured. duty 30 gives only 16 deg/s and
                          # cannot finish a 90 turn.
HYB_COAST       = 0.985   # we now decelerate, so stop much closer to target
HYB_ALPHA_DPS2  = 55.0    # deceleration. Halved with the cruise rate so the
                          # ramp-down starts EARLIER and eases in further out.
HYB_MAX_DPS     = 34.0    # cruise rate. Was 60 - momentum is what makes a
                          # turn overshoot, and the operator saw it going
                          # too fast. Slower costs a second and buys aim.
HYB_MIN_DPS_CMD = 20.0    # matches the 33 duty floor
HYB_DUTY_BIAS   = 23.5    # duty at zero rate (deadzone ~18-22)
HYB_DPS_PER_DUTY = 2.45   # measured slope
HYB_DUTY_FLOOR  = 33      # never drop below this while turning.
                          # Was 25: the deceleration ramp lowered duty as it
                          # approached the target and the WEAKEST motors quit
                          # first - the operator saw top-right and bottom-left
                          # stop while the other two kept going. A skid-steer
                          # turn needs both wheels on each side driving the
                          # whole time; a stalled corner scrubs and skews the
                          # turn. 33 keeps all four moving.    # cut the motor this fraction in; the chassis coasts
HYB_TOL_DEG     = 3.0     # close enough to stop correcting
HYB_MAX_PASSES  = 3       # one main motion + at most two short corrections
HYB_SETTLE_S    = 0.35    # let the chassis stop before the LiDAR reads
HYB_MIN_DPS     = 12.0    # conservative floor, used ONLY for the timeout
HYB_HZ          = 20.0
_HYB_GSCALE     = [1.0]   # learned gyro scale; a list so it persists
_HYB_GSCALE_MIN = 0.25
_HYB_GSCALE_MAX = 8.0


def sr_pick_mid(sx, sy, gx, gy, obstacles):
    """One intermediate point, always LEFT of the start->goal line.

    Chooses the route that TURNS LEAST while still clearing every obstacle.

    The previous version pinned the mid point to the middle of the direct line
    and pushed it left until clear.  That minimised OFFSET, and nothing in it
    considered turning - which is how it produced an 85 degree second turn.  We
    now search along-track position as well, and score by the biggest single
    turn the route demands.

    Hard rule from the operator: it NEVER goes right of the line, and never
    crosses into the right half of the arena.
    """
    dx, dy = gx - sx, gy - sy
    L = math.hypot(dx, dy)
    if L < 1.0:
        return (sx, sy)
    ux, uy = dx / L, dy / L
    nx, ny = -uy, ux                     # LEFT normal (0 = +Y, +ve clockwise)

    def _brg(ax, ay, bx, by):
        return math.degrees(math.atan2(bx - ax, by - ay))

    def _wrap(a):
        return ((a + 180.0) % 360.0) - 180.0

    start_brg = _brg(sx, sy, gx, gy)
    best = None
    for frac in (0.30, 0.38, 0.46, 0.54, 0.62, 0.70, 0.78, 0.86):
        bx, by = sx + ux * L * frac, sy + uy * L * frac
        for off in range(40, 761, 20):
            mx, my = bx + nx * off, by + ny * off
            if not (ROBOT_R_SR <= mx <= ARENA_X_MAX - ROBOT_R_SR and
                    ROBOT_R_SR <= my <= ARENA_Y_MAX - ROBOT_R_SR):
                continue
            ok = True
            for (ox, oy, orad) in obstacles:
                need = DIA_ROBOT_R + orad + 40.0
                if (dia_seg_clear(sx, sy, mx, my, ox, oy) < need or
                        dia_seg_clear(mx, my, gx, gy, ox, oy) < need):
                    ok = False
                    break
            if not ok:
                continue
            b1 = _brg(sx, sy, mx, my)
            b2 = _brg(mx, my, gx, gy)
            t1 = abs(_wrap(b1 - start_brg))     # turn away from the direct line
            t2 = abs(_wrap(b2 - b1))            # the turn onto the zone
            leg2 = math.hypot(gx - mx, gy - my)
            # The two turns are COUPLED: a lazy turn-out means the second leg
            # reaches the zone side-on and needs a huge turn. Scoring by
            # "smallest largest turn" therefore picked a shallow 26 deg first
            # turn and paid for it with 79 deg on the second. So: turn out
            # HARD (at least SR_MIN_OUT_DEG), then minimise the turn onto the
            # zone, then keep the final approach SHORT.
            if t1 < SR_MIN_OUT_DEG:
                continue
            # Prefer the mid point FURTHER ALONG the route: that lengthens
            # leg1 and shortens leg2, which is what the operator asked for
            # ("did not go forward enough after the first turn", "after the
            # second turn it went too forward").
            score = (round(t2 / 5.0), round(leg2 / 40.0), -round(frac * 10.0))
            if best is None or score < best[0]:
                best = (score, mx, my, t1, t2, off)
    if best is None:
        mx = sx + ux * L * 0.5 + nx * SR_OUT_CLEAR_MM
        my = sy + uy * L * 0.5 + ny * SR_OUT_CLEAR_MM
        mx = min(max(mx, ROBOT_R_SR), ARENA_X_MAX - ROBOT_R_SR)
        my = min(max(my, ROBOT_R_SR), ARENA_Y_MAX - ROBOT_R_SR)
        return (mx, my)
    _, mx, my, t1, t2, off = best
    try:
        event("P5 plan: mid (%.0f,%.0f) %.0fmm left | turns %.0f then %.0f deg"
              % (mx, my, off, t1, t2), "k")
    except Exception:
        pass
    return (mx, my)


ROBOT_R_SR = 115.0


def yaw_spin_hybrid(bot, deg):
    """Turn `deg` in continuous motion; return LiDAR-measured degrees or None.

    None means "no usable measurement" - callers must not drive on that.
    """
    global _LIDAR_WHY
    want = float(deg)
    if abs(want) < 2.0:
        return 0.0

    def _hgz():
        try:
            g = bot.get_gyroscope_data()
            return float(g[2]) if g else 0.0
        except Exception:
            return 0.0

    def _hstp():
        try:
            bot.set_motor(0, 0, 0, 0)
        except Exception:
            pass

    total = 0.0
    remaining = want
    for _pass in range(1, HYB_MAX_PASSES + 1):
        if abs(remaining) < HYB_TOL_DEG:
            break
        try:
            ref = _scan_vec()
        except Exception:
            ref = None

        sgn = 1.0 if remaining > 0 else -1.0
        d = sgn * TURN_SIGN
        pw = int(HYB_DUTY)
        # ONE command, then let it run. All four wheels, sides opposed.
        if d > 0:
            bot.set_motor(-pw, -pw, pw, pw)
        else:
            bot.set_motor(pw, pw, -pw, -pw)

        target_rad = abs(math.radians(remaining)) * HYB_COAST
        ig = 0.0
        t0 = time.time()
        lt = t0
        _last_duty = 0
        # timeout from a CONSERVATIVE rate, so a wrong gyro scale can never
        # spin us indefinitely - the guard the pure-gyro version never had
        t_max = abs(remaining) / HYB_MIN_DPS + 2.0
        while True:
            if stop_requested:
                _hstp()
                return None
            now = time.time()
            dt = now - lt
            lt = now
            if 0 < dt < 0.5:
                ig += abs(_hgz()) * dt * _HYB_GSCALE[0]
            if ig >= target_rad:
                break
            # --- DECELERATE INTO THE TARGET (nav2 rotateToHeading) ---------
            # w <= sqrt(2*alpha*remaining) is exactly a constant-deceleration
            # ramp, and it is closed on REMAINING ANGLE - so a tired battery
            # makes the turn slower, never longer.  Without this the turn ran
            # flat out and overshot by ~30 deg.
            _rem = max(0.0, target_rad - ig)
            _w_allow = math.sqrt(2.0 * math.radians(HYB_ALPHA_DPS2) * _rem)
            _w = min(math.radians(HYB_MAX_DPS), _w_allow)
            _w = max(_w, math.radians(HYB_MIN_DPS_CMD))
            # duty <-> rate, measured on this rover: duty 30 -> 16 deg/s,
            # duty 50 -> ~65 deg/s.  Slope 2.45 deg/s per duty count.
            _duty = int(round(HYB_DUTY_BIAS + math.degrees(_w) / HYB_DPS_PER_DUTY))
            _duty = max(HYB_DUTY_FLOOR, min(HYB_DUTY, _duty))
            if _duty != _last_duty:
                _last_duty = _duty
                if d > 0:
                    bot.set_motor(-_duty, -_duty, _duty, _duty)
                else:
                    bot.set_motor(_duty, _duty, -_duty, -_duty)
            if now - t0 > t_max:
                event("  turn: timeout at %.0f/%.0f deg (gyro scale %.2f may be "
                      "wrong) - stopping, letting the LiDAR decide"
                      % (math.degrees(ig), abs(remaining), _HYB_GSCALE[0]), "w")
                break
            time.sleep(1.0 / HYB_HZ)
        _hstp()
        time.sleep(HYB_SETTLE_S)

        gyro_deg = math.degrees(ig) * sgn
        got = None
        if ref:
            try:
                got = lidar_rotation(ref, remaining)
            except Exception:
                got = None

        if got is None:
            # Do NOT abandon the turn. Fall back to the gyro estimate, say so,
            # and do not learn a scale factor from an unverified number.
            event("  turn pass %d: LiDAR could not verify (%s) - trusting gyro "
                  "%+.0f deg" % (_pass, _LIDAR_WHY or "?", gyro_deg), "w")
            total += gyro_deg
            remaining = want - total
            continue

        asked = remaining
        total += got
        remaining = want - total
        # LEARN: the LiDAR is the truth, so it calibrates the gyro's scale.
        if abs(gyro_deg) > 8.0 and abs(got) > 8.0:
            obs = abs(got) / max(abs(gyro_deg), 1e-6) * _HYB_GSCALE[0]
            obs = max(_HYB_GSCALE_MIN, min(_HYB_GSCALE_MAX, obs))
            _HYB_GSCALE[0] += 0.35 * (obs - _HYB_GSCALE[0])
        event("  turn pass %d: asked %+.0f, gyro %+.0f, LiDAR %+.0f "
              "(total %+.0f, %+.0f to go; gyro scale now %.2f)"
              % (_pass, asked, gyro_deg, got, total, remaining,
                 _HYB_GSCALE[0]), "k")

    if abs(total) < 1e-9 and abs(want) >= 2.0:
        return None
    return total


def yaw_spin_v5(bot, deg):
    if abs(deg) < 1.0:
        return 0.0
    # Settle BEFORE latching the reference. This is entered the instant the
    # previous drive returns, while the chassis is still coasting, so the
    # reference was being smeared across a moving pose - every later
    # comparison then ran against a blurred baseline and the residual never
    # came down (492mm, and the turn refused). Same defect that was already
    # fixed for the FINAL reading; the reference was left out.
    try:
        bot.set_motor(0, 0, 0, 0)
    except Exception:
        pass
    time.sleep(TURN_V5_SETTLE_S)
    ref = None
    try:
        ref = _scan_vec()
    except Exception:
        pass
    y0 = yaw_read(bot)

    def _imu():
        y = yaw_read(bot)
        if y is None or y0 is None:
            return None
        return yaw_wrap(y - y0) * YAW_SCALE * YAW_MEAS_SIGN

    def _stp5():
        try:
            bot.set_motor(0, 0, 0, 0)
        except Exception:
            pass

    def _pulse(secs, rem, duty):
        """ALL FOUR wheels, identical magnitude, one side forward one side back."""
        s = TURN_YAW_SIGN if TURN_YAW_SIGN is not None else 1
        d = (1 if rem > 0 else -1) * s * TURN_SIGN
        p = int(round(abs(duty)))
        bot.set_motor(-p * d, -p * d, p * d, p * d)
        time.sleep(secs)
        _stp5()

    if ref is None or lidar_rotation(ref, deg) is None:
        event("  turn: LiDAR cannot measure at all (%s) - refusing to turn"
              % (_LIDAR_WHY or "?"), "e")
        return 0.0

    t0 = time.time()
    turned = 0.0
    duty = float(TURN_V5_PULSE_D)
    dead = 0
    n = 0
    fb = 0
    src = "LiDAR"
    while n < TURN_V5_MAXPULSE:
        if stop_requested:
            _stp5(); break
        if time.time() - t0 > TURN_V5_MAX_S:
            event("  turn v5: out of time at %+.1f/%+.1f" % (turned, deg), "w")
            break
        lr = lidar_rotation(ref, deg)
        if lr is not None:
            turned = lr; src = "LiDAR"; fb = 0
        else:
            fb += 1
            _stp5()
            if fb <= TURN_V5_FALLBACK_N:
                # One ambiguous frame is not a failure. The match is
                # momentarily ambiguous near walls by its own design, and
                # breaking on the first one ended a mission for a shortfall
                # it had caused itself. Settle and look again.
                event("  turn: LiDAR unusable (%s) - settling and retrying "
                      "%d/%d" % (_LIDAR_WHY or "?", fb, TURN_V5_FALLBACK_N), "w")
                time.sleep(TURN_V5_SETTLE_S)
                continue
            event("  turn: LiDAR unusable %d times (%s) - stopping at "
                  "%+.1f/%+.1f. NOT turning on the IMU: its scale is wrong."
                  % (fb, _LIDAR_WHY or "?", turned, deg), "e")
            break
        rem = deg - turned
        if abs(rem) <= TURN_V5_TOL:
            break
        before = turned
        _pulse(TURN_V5_PULSE_BIG if abs(rem) > TURN_V5_BIG_DEG else TURN_V5_PULSE_SML,
               rem, duty)
        n += 1
        time.sleep(TURN_V5_SETTLE_S)
        chk = lidar_rotation(ref, deg)
        if chk is not None and abs(chk - before) < 1.0:
            dead += 1
            if dead >= TURN_V5_STALL_N:
                if duty < TURN_V5_DUTY_CAP:
                    duty = min(TURN_V5_DUTY_CAP, duty + 8.0)
                    event("  turn v5: not moving, raising duty to %d" % int(duty), "w")
                    dead = 0
                else:
                    _stp5()
                    event("  turn v5: STUCK at %+.1f/%+.1f even at duty %d - "
                          "check the motors (/api/motor_test)" % (turned, deg, int(duty)), "e")
                    break
        else:
            dead = 0
    _stp5()
    # Settle BEFORE the final reading. Every mid-turn reading is preceded by
    # a settle; this one was not, so it was taken while the chassis was still
    # coasting and the scan was smeared across two headings - it read ~16 deg
    # high, which is what made the independent check downstream call the turn
    # a failure.
    time.sleep(TURN_V5_SETTLE_S)
    lr = lidar_rotation(ref, deg)
    if lr is not None:
        turned = lr
    iv = _imu()
    event("  rotated %+.1f by %s in %d pulses (tgt %+.1f, err %+.1f; IMU said %s)"
          % (turned, src, n, deg, deg - turned,
             ("%+.1f" % iv) if iv is not None else "?"), "i")
    return turned


def yaw_spin(bot, deg):
    # One implementation. There used to be four (legacy/v3/v4/v5) with
    # fallbacks between them; the IMU-based ones are actively harmful
    # because that sensor's scale is wrong, and guessing with it is what
    # drove the rover out of the arena.
    if USE_HYBRID_TURN:
        return yaw_spin_hybrid(bot, deg)
    return yaw_spin_v5(bot, deg)



# ============================================================================
# MQTT SCAN BRIDGE - keeps the :8090 operator console alive while phase6 owns
# the LiDAR.
#
# The chain the console needs:
#   phase6 disp_scan -> MQTT fpms/<thing>/telemetry/lidar -> fpms_lidar_ros.py
#     -> ROS /scan_lidar -> rosbridge :9090 -> console.html
#
# fpms-rover-agent used to be the publisher, but phase6's unit has
# Conflicts=fpms-rover-agent.service (it has to, to get the serial port), so the
# topic went silent and the console drew "LIDAR ABSENT". Nothing was broken -
# the frames just had no publisher any more. This supplies them.
#
# Contract, taken from fpms-rover-agent.py (the original publisher) and
# fpms_lidar_ros.py (the consumer):
#   ranges_m  EXACTLY 360 floats, METRES, index = scanner degree, 0 = straight
#             ahead, increasing clockwise. That is precisely how disp_scan is
#             indexed, so it maps across one-for-one. 0.0 means "no return".
#             A wrong length does not crash the consumer - it silently rotates
#             the drawn scan, which is worse. Hence the explicit pad/truncate.
#   Never send "stale": true - the consumer drops those frames on purpose.
#   QoS 0, no retain, distinct client id (reusing the agent's would make the
#   broker disconnect whichever client connected first).
# Rate matters: fpms_lidar_ros treats >1.0s of silence as stale and stops
# feeding ROS, and the console declares ABSENT after 3.0s.
#
# This is best-effort telemetry and must NEVER affect navigation: it holds the
# scan lock only long enough to copy the buffer, and every failure is swallowed
# and reported once.
# ============================================================================
MQTT_BRIDGE_ENABLED = True
MQTT_BRIDGE_HZ      = 10.0
MQTT_RANGE_MAX_M    = 6.0
MQTT_CONF_PATH      = "/etc/fpms/config.env"


def _mqtt_config(path=MQTT_CONF_PATH):
    """Same KEY=VALUE format the other FPMS services read, env overrides win."""
    cfg = {}
    try:
        with open(path) as f:
            for line in f:
                line = line.strip()
                if line and not line.startswith("#") and "=" in line:
                    k, v = line.split("=", 1)
                    cfg[k.strip()] = v.strip().strip('"').strip("'")
    except Exception:
        pass
    for k in ("FPMS_THING_NAME", "FPMS_MQTT_HOST", "FPMS_MQTT_PORT",
              "FPMS_MQTT_USER", "FPMS_MQTT_PASS"):
        if os.environ.get(k):
            cfg[k] = os.environ[k]
    return cfg


def mqtt_scan_loop():
    if not MQTT_BRIDGE_ENABLED:
        return
    import json as _json
    try:
        import paho.mqtt.client as _mq
        from paho.mqtt.client import CallbackAPIVersion as _CAV
    except Exception as _e:
        event("MQTT bridge: paho unavailable (%s) - :8090 console stays ABSENT" % _e, "w")
        return
    cfg = _mqtt_config()
    thing = cfg.get("FPMS_THING_NAME", "rover2")
    topic = "fpms/%s/telemetry/lidar" % thing
    host = cfg.get("FPMS_MQTT_HOST", "127.0.0.1")
    try:
        port = int(cfg.get("FPMS_MQTT_PORT", "1883") or 1883)
    except Exception:
        port = 1883
    try:
        cl = _mq.Client(client_id="%s-phase6-lidar" % thing,
                        callback_api_version=_CAV.VERSION2)
        if cfg.get("FPMS_MQTT_USER"):
            cl.username_pw_set(cfg["FPMS_MQTT_USER"], cfg.get("FPMS_MQTT_PASS", ""))
        cl.connect(host, port, keepalive=30)
        cl.loop_start()
    except Exception as _e:
        event("MQTT bridge: cannot reach broker %s:%s (%s)" % (host, port, _e), "w")
        return
    event("MQTT bridge: republishing scan -> %s at %.0fHz" % (topic, MQTT_BRIDGE_HZ), "k")
    interval = 1.0 / max(0.5, MQTT_BRIDGE_HZ)
    sent = 0
    warned = False
    while True:
        t0 = time.time()
        try:
            with lock:
                sc = list(disp_scan)
            ranges = []
            pts = 0
            for v in sc:
                d = 0
                try:
                    if v and v[0]:
                        d = int(v[0])
                except Exception:
                    d = 0
                if d > 0:
                    pts += 1
                    ranges.append(round(min(d / 1000.0, MQTT_RANGE_MAX_M), 3))
                else:
                    ranges.append(0.0)
            if len(ranges) < 360:
                ranges.extend([0.0] * (360 - len(ranges)))
            ranges = ranges[:360]
            if pts:
                cl.publish(topic, _json.dumps({
                    "ranges_m": ranges,
                    "range_max_m": MQTT_RANGE_MAX_M,
                    "heading_deg": 0,
                    "points": pts,
                    "ts": time.time(),
                    "thing": thing,
                    "src": "phase6",
                }), qos=0)
                sent += 1
                if sent == 1:
                    event("MQTT bridge: first frame away (%d points) - console "
                          "should clear LIDAR ABSENT" % pts, "k")
        except Exception as _e:
            if not warned:
                warned = True
                event("MQTT bridge: publish failing (%s) - navigation unaffected" % _e, "w")
        _dt = time.time() - t0
        time.sleep(max(0.02, interval - _dt))


if __name__ == '__main__':
    event('FPMS PHASE 5 (B6 + tuned) starting', 'i')
    threading.Thread(target=lidar_loop, daemon=True).start()
    threading.Thread(target=mqtt_scan_loop, daemon=True).start()
    threading.Thread(target=esp_loop, daemon=True).start()
    threading.Thread(target=metrics_loop, daemon=True).start()
    threading.Thread(target=odom_loop, daemon=True).start()
    threading.Thread(target=auto_loop, daemon=True).start()
    #threading.Thread(target=face_hold_loop, daemon=True).start()  # disabled
    app.run(host='0.0.0.0', port=WEB_PORT, threaded=True, debug=False, use_reloader=False)
