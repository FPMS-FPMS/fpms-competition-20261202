#!/usr/bin/env python3
"""water_refill_r1 - Rover 1's water refill: ROVER 2's SEQUENCE, MIRRORED (operator 2026-11-04: "must be exactly
like water refill on Rover 2").

Rover 2 (fpms_rover2/scripts/water_refill.py, final 2026-10-27):
    1 turn 90 LEFT   1b arm ALL THE WAY UP (130), 2 s   2 forward 160   3 arm ALL THE WAY DOWN (0) - it stays down
    4 refill 2 s     6 back 185 (forward + 25, deliberate)   7 turn to face forward (ABSOLUTE heading, up to 3 tries)
    7b straight back onto HOME   8 prime the spray line 500 ms at HOME   finally: wheels stopped, arm left where it is
Rover 1, the same steps, with:
    * the water is to Rover 1's RIGHT -> turn 90 RIGHT (absolute 0 deg from HOME's 90)
    * the arm is servo S1 on the motor board, Rover 2's values (operator, tested 2026-11-04: 0 = down in the water,
      130 = all the way up, 90 = carry) - /servo_s1
    * the forward distance is MEASURED by the depth camera after the turn (operator), stopping the NOSE 100 mm short
      of the bowl's near edge (operator); back = forward + 25 (Rover 2's extra)
    * pumps: R1ESP via /fpms/pump/cmd ("REFILL 2000", "SPRAY 500"); the 2 s refill is a fixed time - Rover 1's water
      sensor is corroded, so there is no level cap
    * Rover 1's proven moves from m3_pursuit: turn_to (closed on the gyro), _straight (stops for anything within
      100 mm of the bumper), back_off, finish_home (square up + close on HOME)

    python3 water_refill_r1.py          pre-flight only - moves NOTHING
    python3 water_refill_r1.py --go     the refill
    python3 water_refill_r1.py --go --near-home   the refill straight from the M1 return (2026-12-03: any heading, the
                                        first turn is absolute; Cortex passes it after a skipped HOME square-up)
The last line printed is JSON: {"ok": ..., "why"/"detail": ...}.

RELIABLE REFILL (2026-11-05 evening, operator: "Make it so Water refill works every time"). Every refill log and the
11-04 recordings showed three causes, each fixed here (m3_pursuit is NOT changed - M3/M1 stay the saved build):
  1. TURNS CLOSE ON THE RAW GYRO. m3_pursuit's turn closes on the board's FUSED 9-axis heading (/odom). On the refill's
     90 deg turns at HOME it read 5-6 deg short (LiDAR -90.7 / gyro -91.0 / board -85.9) and twice ran the WRONG WAY
     (11-04 17:47: board +8.4 while the LiDAR saw -10; 11-05 18:46: 14 wrong-way stops). The raw /imu/data_raw z,
     integrated per sample, matched the LiDAR within 0.5 deg on those turns. Every turn here is closed on it, stops on
     a real wrong way / no progress, and is then checked on the LiDAR pose (or the gyro when no fix lands).
  2. THE ARM DRAGGED. The arm stayed DOWN (S1 0) from the refill to the end - every back-out, the 90 deg turn home and
     the return - and the NEXT refill's first turn started with it down (18:46). Now: rest (15) before the first
     turn, UP (110) out of the water before backing out, rest (15) before the turn home; it is left at rest.
  3. NO DIAGONAL REVERSE NEAR HOME. The pure-pursuit reverse to HOME rotated the rover 30-90 deg beside the wall and the
     back boundary (16:12 hit the boundary; 16:42 243 mm; 17:26 and 18:34 ended against the wall), then a 40 deg
     square-up pivot slid it +48 mm. Now the rover turns to face forward AWAY from HOME, backs out of the bowl to
     HOME's line first (the turn slides it right ~80-120 mm), and comes back STRAIGHT, holding its heading on the
     gyro (angled at most 6 deg to take up the sideways error), stopping short of HOME - never behind it.
  Also: battery >= 10.7 V (operator), the gyro must be live, and a bowl simply closer than usual is
  accepted (17:26: forward 119 < 120 was refused although the face was beyond the arm zone).
"""
import json
import shutil
import threading
import math
import os
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
_argv = list(sys.argv)
sys.argv = [sys.argv[0]]                 # m3_pursuit reads sys.argv; keep its defaults
import m3_pursuit as m                   # noqa: E402
import look_dock as ld                   # noqa: E402
sys.argv = _argv

import numpy as np                       # noqa: E402
import rclpy                             # noqa: E402
from std_msgs.msg import Float32, Int32, String   # noqa: E402
from geometry_msgs.msg import Twist      # noqa: E402
from sensor_msgs.msg import Imu          # noqa: E402

HOME_FACE = 90.0
WATER_TURN = -80.0               # RIGHT (Rover 2: +90 left). 2026-11-17 18:38: 80 (operator: still 5 over at 85)
TURN_TOL_DEG = 12.0  # 20:21 recording: the camera aims at the bowl after the turn, so the turn only has to point roughly at it
TURN_TOL_OLD = 4.0               # Rover 2 uses 1.5, but Rover 1's in-place turn does not correct under ~6 deg ("already
                                 # within 6.0 deg") - 1.5 would abort on a 2 deg residual. 4 deg = ~20 mm at the bowl
TURN_TRIES = 4
TURN_AIM_DEG = 6.0               # micro turns aim this close; TURN_TOL_DEG stays the abort limit
SERVO_TOPIC = "/servo_s4"   # OPERATOR 2026-11-12: "Servo is now S4" (was /servo_s1)
SERVO_DEPLOY = 0                 # down, in the water
SERVO_FULL_UP = 35               # OPERATOR 2026-11-20: "make arm go up 40 degrees less" (was 75; 11-15: 90 too much; never > 110)
SERVO_MEASURE = 60   # OPERATOR 2026-11-20 (2nd): "measure at 60, drive at 35" - at 20 the arm + tube hid the bowl (19:18); 11-04: 130 "30 degrees too high"
SERVO_MEASURE_OLD = 130              # the camera measures the bowl with the arm here: at 110 the arm (150-300 mm, 200-250 high)
                                 # and its hanging tube (300-350 mm, 30-66 high) are in view - 18:42 measured the arm as the bowl
BOWL_MAX_HEIGHT_MM = 150.0       # the bowl is low; anything taller in the path is the rover's own arm
SERVO_FULL_SETTLE_S = 2.0
NOSE_GAP_MM = 60.0               # OPERATOR 2026-11-04 18:05: 60 mm (20 went too far - the arm came down on the bowl)
APPROACH_HOLD_K, APPROACH_HOLD_W = 1.5, 0.4   # rad/s per rad, cap - voice_drive's hold, straight on 2026-11-11
APPROACH_BACK_K, APPROACH_BACK_W = 2.5, 0.6   # 2026-11-20: reversing twisted 4-20 deg (wheel slip) - hold harder backing
APPROACH_STALL_S = 0.8           # no 5 mm of progress for this long = pressing on the bowl
APPROACH_EXTRA_MM = -47.0        # 20:20 operator: 120 mm too close at 299 (face 396) -> 179. WAS +100 (19:0x: "100 closer")
BACK_COAST_MM = 40.0             # 21:19: asked 289 back, backed 339 at 0.12 (20:18: +30)
HOME_FIX_MAX_MM = 120.0          # the pose may correct the mirror's end by at most this (a bigger "error" = a pose glitch)             # 20:18: asked 299 back, coasted to 329 - the reverse coasts ~30 mm after the stop        # OPERATOR 2026-11-12 (calibration run): "the rover needs to go 100 mm closer - the pump didn't go in water"
APPROACH_COAST_MM = 52.0         # MEASURED 2026-11-04 18:48: commanded 241, moved 293 at 0.14 m/s (30 left the nose ~38 mm from the bowl)
FWD_MIN_MM, FWD_MAX_MM = 80.0, 600.0   # from HOME the bowl measured 377-451 mm -> 207-281 forward. The ARM is excluded by
                                       # BOWL_NEAR_IGNORE_MM (faces nearer than 260 are never the bowl: 18:42 measured the
                                       # arm at 171 -> forward 1 -> pumped at HOME), so any face beyond it gives >= 90 mm.
                                       # 2026-11-05 17:26: a real bowl 179 mm from the nose (forward 119) was refused at 120.
BOWL_NEAR_IGNORE_MM = 260.0      # depth closer than this to the scanner is the rover's own raised arm (seen ~171 mm), never the bowl
BACK_EXTRA_MM = 25.0             # Rover 2: the return is 25 mm longer, deliberately
REFILL_MS = 2000                 # operator: "full stop after 2 seconds"
PRIME_MS = 500                   # Rover 2 step 8
NEAR = {"on": False}             # 2026-12-03 --near-home (operator "skip the stop at HOME"): set in main()
START_GATE_MM, START_GATE_DEG = 150.0, 15.0  # 2026-11-12: 8 refused auto-refills (M1 return ended 10 off); the first turn is ABSOLUTE on the gyro, it absorbs it.  WAS 8.0   # 2026-11-05 20:01: M1 ended 65 mm off and the refill REFUSED - missions end 50-115 off; the camera aims, the return uses the pose
HOME_DRIVE_MAX_MM = 600.0         # further than this after a refill is not a refill's slide - do not drive on a guess
BOWL_ABOVE_MM = 25.0             # standing above the carpet
BOWL_MIN_PX = 250
# THE BOWL'S SIZE (2026-11-15: the bowl was out of view and it took a 70-87 mm, 480-1776 px object -> drove at it). Every
# real bowl in 15 measurements 11-12..11-13: 111-157 mm tall, >= 5678 px scaled to 400 mm (px * (face/400)^2).
BOWL_MIN_TOP_MM = 100.0
BOWL_MIN_SIZE400 = 3000.0
BOWL_SEARCH_HALF_MM = 260.0      # 20:42/20:45: the bowl sat -180..+20; +-120 + "biggest" took ROVER 2 (700 mm) twice
BOWL_TALL_MM = 165.0             # the bowl's clump tops out at 126-131 mm; Rover 2 246, the rover's own tube 264
BOWL_FIND_MAX_MM = 750.0         # the bowl's face after the turn: 340-400 mm; Rover 2 sat at 700-980
STOP_FACE_MM = 217.0             # STEREO STOP: bowl face this far from the scanner = nose 107 mm off it (20:18 drove to
                                 # face 97 and the operator said "120 mm too close"). ~/.fpms_refill_cal.json stop_face_mm overrides.
BOWL_FACE_OK = (280.0, 380.0)    # 2026-11-17: every GOOD refill's stereo bowl face: 11-16 19:26 343, 20:48 322, 11-17 17:27 344.
                                 # 17:50 (after the 85 deg turn) read 413 at an angle (8816 px, 111 mm off-centre) and drove too far
R2_FWD_END_X_MAX = 315.0         # 2026-11-20 18:25 operator: "went 80mm too close to lake" (18:24 ended x ~365 at 395) - WAS 395
R2_FWD_END_X_MAX_OLD = 395.0         # ENCODERS: the good refills ended at HOME-x + moved = 382, 385, 393 (17:50: 444 = "100 mm too close")
R2_FWD_MIN_MM = 100.0
STEREO_COAST_MM = 35.0           # the approach rolls on ~25-50 mm after the stop command at 0.14 m/s
BOWL_SIDE_TOL_MM = 40.0          # aim until the bowl centre is this close to the rover's axis
BOWL_SIDE_MAX_MM = 55.0          # never lower the tube further off than this (18:48 went in at 34 off; bowl ~175 wide)
BOWL_AIM_TRIES = 2               # measure, ONE aim turn if off, measure again (the old 3 aims chased 3 different objects
                                 # because "the biggest" changed; the NEAREST LOW object does not)
BOWL_LAST = {}                   # measure_bowl's last face / centre, for the aim

# --- RELIABLE REFILL 2026-11-05 (see the docstring) ---
ARM_REST = 15                    # OPERATOR 2026-11-05: 0 "too low", 15 "Perfect" - the arm's resting / turning height
ARM_SETTLE_S = 1.0
ARM_EARLY = [0.0]                # 2026-11-17: the arm goes to rest DURING the pre-flight (a --go run) - its settle is spent there
BATTERY_MIN_V = 10.2             # OPERATOR 2026-11-28: lowered 10.7 -> 10.2 (refill was refusing). 2026-11-05: "11.3V is fine. anything below 10.7V is bad"
GT_W = 1.0                       # rad/s in-place turn. 2026-11-15: 0.8 ran the reversing side at 0.069 m/s (bag
                                 # run_20261115_135520) - the carpet's stick zone (< ~0.10): it stalled 0.9 s mid-turn,
                                 # pivoted unevenly and crept forward ("it went forward while turning"). 1.0 = W_CMD_MAX,
                                 # the proven pivot rate.
# STATIONARY TURN (2026-11-15 operator, 3rd time: "it went forward WHILE turning! it should be a stationary turn! this is
# a recurring issue ... change code so this never happens again"). A skid-steer pivot crabs when one side grips less
# (bag 13:55: M3 dragged the wrong way; 15:09: the turns moved it ~130 mm sideways + 90 forward, the bowl came too close).
# The four encoders say it: their MEAN travel is the rover's forward/back drift (a true pivot = 0). The turn now pushes
# back against it with linear speed, 30 Hz, so both sides keep turning about the middle.
GT_HOLD_K = 3.0                  # m/s of correction per m of drift (20 mm -> 0.06 m/s back)
GT_HOLD_VMAX = 0.08              # never more than this
GT_HOLD_DEADBAND_MM = 3.0
GT_LEAD_DEG = 1.0                # stop this short: the rover keeps going ~1 deg (and springs back 1-3 on the gyro)
GT_WRONG_DEG = 8.0               # the RAW gyro says this far the wrong way = a real wrong rotation - stop
GT_STALL_S = 2.5                 # after this long ...
GT_STALL_MIN_DEG = 3.0           # ... less than this (or 40 % of a small turn) = not turning: stop
GT_MIN_DPS = 6.0                 # slowest real in-place rate; sets the time cap
GT_BIAS_MAX_DPS = 1.0            # a still rover's gyro offset is far below this; larger = it is moving, use 0
FIX_WAIT_S = 10.0                # after a turn: wait this long for the LiDAR to accept a fix (pivots pause the fixes)
FACE_AIM_DEG = 3.0               # facing forward before the straight return: within this
BACK_TO_DX_MM = 16.0             # back out of the bowl until the scanner is at HOME's x + this (186 + 16 = 202; the
                                 # back-out coasts ~25 mm more -> ~177). 11-04 20:31 turned home from x 177 and touched
                                 # nothing - never further left than that (the left border is below the LiDAR). The
                                 # turn home then slides it right ~80-120 mm; the straight return takes up some of it.
BACK_MORE_MAX_MM = 150.0         # never back out more than (forward + 25) + this
BACK_COAST_MM = 25.0             # back_off keeps going ~25-35 mm after it stops
CORNER_X_MIN = None
SWEEP_X_MIN = None               # the turn home's body sweep never further left than the PROVEN one: set below from
                                 # 11-04 20:31's real turn point (177, 367, -5.8), which touched nothing
RET_STOP_SHORT_MM = 30.0         # the straight return stops this far short of HOME (never behind it: the back boundary)
RET_COAST_MM = 25.0              # the rover keeps going ~25-35 mm after the reverse stops (back_off overshoots)
RET_V = 0.12                     # m/s, back_off's proven reverse speed
RET_ANGLE_MAX_DEG = 6.0          # the straight return may be angled this much to take up the sideways error ...
RET_ANGLE_MIN_RUN_MM = 150.0     # ... only on a run this long (a short one gains < 15 mm and costs two small turns)
RET_HOLD_K = 0.04                # rad/s per deg of heading error (gyro) while reversing
RET_HOLD_W_MAX = 0.25
RET_DY_MAX_MM = 700.0            # further than this from HOME (along y) is not a refill's slide - do not drive on it
RET_DX_MAX_MM = 350.0
HOME_FINE_TOL_DEG = 1.5          # HOME's final heading (m3_pursuit HOME_MICRO_TOL)
GYRO = {"s": [], "t": []}        # (time, rad/s) of every /imu/data_raw sample (+ the times, for bisect)
HEAD = {"h0": None, "t0": 0.0, "bias": 0.0, "fix": True, "f0": None}   # the heading to BELIEVE (see head_now)
_N = [None]                      # the refill's node (for the board IMU in head_now / head_anchor)
IMU_TURNS = True                 # 2026-11-17 18:13 operator: "it turned 110 degrees instead of 85" - the RAW gyro under-counts
                                 # the board-spin pivots (gyro 88.8 while the LiDAR shows ~101); the BOARD IMU matched the LiDAR
                                 # within 1 deg (94.0 vs 95.0). Every refill heading + turn is closed on the board IMU now.
R2_FINE_ACCEPT_DEG = 5.0         # after a rotation, a residual this small is accepted: the smallest turn Rover 1 can make is
                                 # ~6 deg (asked 4.0 -> 8.9, 6.3 -> 12.0 at 18:14: the corrections rocked it back and forth)
HEAD_LIDAR_MAX_DEG = 30.0        # an "accepted" LiDAR fix this far from the gyro's heading is a false lock - ignored
CAMERA_WAIT_S = 12.0             # the depth camera drops off USB in the pivots (19:28: 4 x in 10 s) - wait for it ...
CAMERA_RESTART_WAIT_S = 25.0     # ... else restart its service (the pre-flight does the same) and wait this long
VOLT = {"v": None, "t": 0.0}
# 2026-12-03 OPERATOR: "Rover 1 keeps stopping its water refill. Even if one sensor modality isn't working for water
# refill, it should still go." (the depth camera stopped streaming and every refill stopped at the pre-flight). A sensor
# that is NOT WORKING (no depth frames, no LiDAR scan, no pose lock, no raw gyro, no /voltage reading) is now a WARN and
# the refill GOES without it: camera -> blind to the bowl's coordinate on the encoders (the 2026-11-20 rule); LiDAR /
# pose -> no wall check, no pose corrections, the turns on the IMU; raw gyro -> the board IMU. What a WORKING sensor
# MEASURES still stops it (off HOME on a locked pose, a wall in the turn, a low battery), and so do the actuators (arm
# servo, pump bridge) and having NO heading sensor at all (raw gyro AND board IMU both silent).
DOWN = {"camera": False, "lidar": False, "pose": False, "gyro": False}
DOWN_TXT = []                    # the sensors the refill went without, added to its result line


def _proven_sweep():
    return sweep_min_x(177.0, 367.0, -5.8), corner_min_x(177.0, 367.0, -5.8)


def log(s=""):
    print(s, flush=True)


def finish(ok, text):
    if DOWN_TXT:
        text = "%s [WITHOUT (not working): %s]" % (text, ", ".join(DOWN_TXT))
    print(json.dumps({"ok": ok, ("detail" if ok else "why"): text}), flush=True)
    return 0 if ok else 1


def camera_depth_hz(n, wait_s=3.0):
    stats = []
    sub = n.create_subscription(String, "/camera/preview/stats", lambda msg: stats.append(json.loads(msg.data)), 5)
    t = time.time()
    while not stats and time.time() - t < wait_s:
        time.sleep(0.05)
    n.destroy_subscription(sub)
    return (stats[-1].get("depth_hz") or 0.0) if stats else 0.0


def bowl_points(d, K, step=1):
    """depth (mm, NaN = none; full-res or step-downsampled, aligned to colour) -> body-frame bx, by, hgt, rows."""
    fx, cx, fy, cy = K[0], K[2], K[4], K[5]
    H, W = d.shape
    v, u = np.mgrid[0:H, 0:W]
    ok = np.isfinite(d) & (d > 150) & (d < 1500)
    Z = d[ok]
    X, Y = (u[ok] * step - cx) * Z / fx, (v[ok] * step - cy) * Z / fy
    mnt = ld.mount()
    try:
        mf = json.load(open(ld.MOUNT_F))
        h_mount, pitch = float(mf.get("height_mm", 241.0)), math.radians(float(mf.get("pitch_down_deg", 2.9)))
    except Exception:
        h_mount, pitch = 241.0, math.radians(2.9)
    fwd_h = Z * math.cos(pitch) - Y * math.sin(pitch)
    hgt = h_mount - Z * math.sin(pitch) - Y * math.cos(pitch)
    yaw = math.radians(mnt["yaw_left_deg"])
    left = -X
    bx = mnt["lens_fwd_mm"] + fwd_h * math.cos(yaw) - left * math.sin(yaw)
    by = mnt["lens_left_mm"] + fwd_h * math.sin(yaw) + left * math.cos(yaw)
    return bx, by, hgt, v[ok] * step


def bowl_clumps(bx, by, hgt, rows, H):
    """Objects ahead as 8-connected clumps on a 20 mm floor grid, with their TOP height: [dict] nearest first."""
    sel = (hgt > BOWL_ABOVE_MM) & (np.abs(by) < BOWL_SEARCH_HALF_MM) & (bx > 150) & (bx < BOWL_FIND_MAX_MM + 300)
    if sel.sum() < 20:
        return []
    gx, gy = np.floor(bx[sel] / 20.0).astype(np.int32), np.floor(by[sel] / 20.0).astype(np.int32)
    cnt = {}
    for k in zip(gx.tolist(), gy.tolist()):
        cnt[k] = cnt.get(k, 0) + 1
    cells = {k for k, c in cnt.items() if c >= 2}
    lab = {}
    nlab = 0
    for k in cells:
        if k in lab:
            continue
        lab[k] = nlab
        st = [k]
        while st:
            a0, b0 = st.pop()
            for da in (-1, 0, 1):
                for db in (-1, 0, 1):
                    nb = (a0 + da, b0 + db)
                    if nb in cells and nb not in lab:
                        lab[nb] = nlab
                        st.append(nb)
        nlab += 1
    L = np.array([lab.get(k, -1) for k in zip(gx.tolist(), gy.tolist())])
    X, Y, Hh, R = bx[sel], by[sel], hgt[sel], rows[sel]
    out = []
    for i in range(nlab):
        k = L == i
        if k.sum() < 40:
            continue
        xs = X[k]
        face = float(np.percentile(xs, 3))
        near = k & (X <= face + 60.0)
        out.append({"px": int(k.sum()), "face": face, "back": float(np.percentile(xs, 97)),
                    "side": float(np.median(Y[near])) if near.any() else float(np.median(Y[k])),
                    "top": float(np.percentile(Hh[k], 98)), "cut": bool(R[k].max() >= H - 3)})
    out.sort(key=lambda c: c["face"])
    return out


def measure_bowl(n):
    """(forward_mm, text) from the depth camera, facing the water; (None, why) if no believable bowl.
    THE BOWL = the NEAREST LOW object (top <= BOWL_TALL_MM) at least BOWL_NEAR_IGNORE_MM ahead (2026-11-12 20:42 and
    20:45: "the biggest object in +-120 mm" was ROVER 2 at 721-735 mm, 246 mm tall - the rover drove 518 mm and hit
    the bowl twice; the bowl was 340-420 mm ahead, 80 mm right, 126-131 mm tall)."""
    z, why = m._camera_capture(n, "/tmp/fpms_refill_view.npz")
    if z is None:
        return None, why
    D = z["depth"].astype(np.float32)
    D[D == 0] = np.nan
    import warnings
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        d = np.nanmedian(D, 0)
    bx, by, hgt, rows = bowl_points(d, z["depth_K"])
    cs = bowl_clumps(bx, by, hgt, rows, d.shape[0])
    low = [c for c in cs if c["top"] <= BOWL_TALL_MM and c["face"] >= BOWL_NEAR_IGNORE_MM and c["face"] <= BOWL_FIND_MAX_MM
           and c["px"] >= BOWL_MIN_PX and c["top"] >= BOWL_MIN_TOP_MM
           and c["px"] * (c["face"] / 400.0) ** 2 >= BOWL_MIN_SIZE400]
    seen = "; ".join("%d px at %.0f mm, %+.0f side, %.0f tall%s" % (c["px"], c["face"], c["side"], c["top"],
                                                                   " (TOO TALL)" if c["top"] > BOWL_TALL_MM else "")
                     for c in cs[:4])
    if not low:
        return None, ("nothing BOWL-SIZED (%.0f-%.0f mm tall, >= %.0f px at 400 mm) 260-750 mm ahead - no bowl [seen: %s]"
                      % (BOWL_MIN_TOP_MM, BOWL_TALL_MM, BOWL_MIN_SIZE400, seen or "nothing"))
    c = low[0]
    BOWL_LAST.clear()
    BOWL_LAST.update(face=c["face"], side=c["side"], back=c["back"], top=c["top"])
    fwd = c["face"] - m.BODY_FRONT - NOSE_GAP_MM + APPROACH_EXTRA_MM
    txt = ("bowl = nearest LOW object: face %.0f mm ahead of the scanner, centre %+.0f mm left, %.0f mm tall, %d px "
           "-> forward ~%.0f [all: %s]" % (c["face"], c["side"], c["top"], c["px"], fwd, seen))
    if not (FWD_MIN_MM <= fwd <= FWD_MAX_MM):
        return None, txt + " - outside %.0f..%.0f mm, NOT believed" % (FWD_MIN_MM, FWD_MAX_MM)
    return fwd, txt


class _LiveDepth:
    """The latest aligned depth frame, on its OWN node + executor thread, keep-last-1 (2026-11-12 21:08: on the main
    node the 600 KB frames at 15 Hz delayed the gyro samples). Made for the approach only, close() after."""
    def __init__(self):
        from sensor_msgs.msg import CameraInfo, Image
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
        self.img, self.t, self.K = None, 0.0, None
        self.node = rclpy.create_node("fpms_refill_depth")
        q = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.node.create_subscription(Image, "/camera/depth/image_raw", self._img, q)
        self.node.create_subscription(CameraInfo, "/camera/depth/camera_info", self._info, q)
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)
        threading.Thread(target=self.ex.spin, daemon=True).start()

    def close(self):
        try:
            self.ex.shutdown(timeout_sec=1.0)
        except Exception:
            pass
        try:
            self.node.destroy_node()
        except Exception:
            pass

    def _img(self, msg):
        self.img, self.t = msg, time.time()

    def _info(self, msg):
        self.K = list(msg.k)

    def frame(self, step=4):
        m_ = self.img
        if m_ is None or self.K is None or m_.encoding not in ("16UC1", "mono16"):
            return None
        d = np.frombuffer(bytes(m_.data), np.uint16).reshape(m_.height, m_.width)[::step, ::step].astype(np.float32)
        d[d == 0] = np.nan
        return d


_LIVE = []


def approach_stereo(n, face0, side0, stop_face, cap_mm=None, v=None):
    """Drive at the bowl CLOSED ON THE STEREO DEPTH (operator 2026-11-12 20:47: "You need to use stereo!"): every new
    depth frame re-measures the bowl's front edge (low points in a window around where it should be); between frames
    the wheel distance carries it on. Stops at stop_face (+ the coast), on a stall, or at the cap. Gyro heading held.
    -> (moved_mm, last face estimate, how many live fixes)."""
    live = _LiveDepth()
    t = time.time()
    while (live.img is None or live.K is None) and time.time() - t < 2.0:
        time.sleep(0.05)
    v = m.CORR_V_FWD if v is None else v
    op0 = getattr(n, 'op', None)
    x0, y0 = n.ap[0], n.ap[1]

    def moved():
        o = getattr(n, 'op', None)
        if op0 is not None and o is not None and time.time() - getattr(n, 'op_t', 0.0) < 0.3:
            return math.hypot(o[0] - op0[0], o[1] - op0[1])
        return math.hypot(n.ap[0] - x0, n.ap[1] - y0)
    face_ref, mv_ref, side = face0, 0.0, side0
    fixes, last_img_t, last_fix_face = 0, 0.0, None
    cap = max(0.0, face0 - stop_face) + 60.0
    if cap_mm is not None:
        cap = min(cap, cap_mm)                       # 2026-11-17: the ENCODERS never drive past the proven bowl spot
    h_start = head_now(n)
    y_imu0 = n.fused_yaw() if hasattr(n, 'fused_yaw') else None

    def hold_err():                                  # 2026-11-17 operator: "use its encoders and also the IMU + stereo camera"
        if y_imu0 is not None:                       # the BOARD IMU holds the heading (the raw gyro as the fallback)
            y = n.fused_yaw()
            if y is not None:
                return m.wrap(y_imu0 - y)
        return m.wrap(h_start - head_now(n))
    best, best_t, t0 = 0.0, time.time(), time.time()
    why = "time cap"
    while time.time() - t0 < cap / (v * 1000.0) + 3.0:
        mv = moved()
        if live.t > last_img_t and live.t - last_img_t >= 0.08:
            last_img_t = live.t
            d = live.frame()
            if d is not None:
                bx, by, hgt, rows = bowl_points(d, live.K, step=4)
                pred = face_ref - (mv - mv_ref)
                w = ((hgt > BOWL_ABOVE_MM) & (hgt < BOWL_TALL_MM) & (np.abs(by - side) < 140.0)
                     & (bx > pred - 110.0) & (bx < pred + 170.0) & (bx > 150.0))
                if w.sum() >= 25:
                    f = float(np.percentile(bx[w], 5))
                    face_ref, mv_ref, fixes, last_fix_face = f, mv, fixes + 1, f
                    near = w & (bx <= f + 60.0)
                    if near.sum() >= 10:
                        side += 0.3 * (float(np.median(by[near])) - side)
        face_now = face_ref - (mv - mv_ref)
        if face_now <= stop_face + STEREO_COAST_MM:
            why = "stereo: bowl face %.0f mm ahead (stop at %.0f + %.0f coast)" % (face_now, stop_face, STEREO_COAST_MM)
            break
        if mv >= cap:
            why = "cap: %.0f mm driven" % mv
            break
        if mv > best + 5.0:
            best, best_t = mv, time.time()
        elif time.time() - best_t > APPROACH_STALL_S and time.time() - t0 > 1.0:
            why = "no progress for %.1f s at %.0f mm - pressing on something" % (APPROACH_STALL_S, mv)
            break
        tw = Twist()
        tw.linear.x = v
        tw.angular.z = max(-APPROACH_HOLD_W, min(APPROACH_HOLD_W, APPROACH_HOLD_K * math.radians(hold_err())))
        n.pub.publish(tw)
        time.sleep(m.CMD_DT)
    n.stop()
    live.close()                                     # no depth frames during the pump, the back-out and the turns
    time.sleep(m.TURN_SETTLE_S)
    mv = moved()
    face_end = face_ref - (mv - mv_ref)
    log("   stopped: %s | %d live stereo fixes (last %s mm) | moved %.0f, face now ~%.0f mm, heading %+.1f"
        % (why, fixes, "%.0f" % last_fix_face if last_fix_face is not None else "-", mv, face_end,
           -hold_err()))
    approach_stereo.last_why = why
    return mv, face_end, fixes


def approach(n, dist_mm, back=False, v=None):
    """Straight forward dist_mm WITHOUT the LiDAR bumper guard (m3_pursuit._straight, minus its corridor check).
    Refill 2026-11-04 17:47: with the arm UP the guard saw "something 164 mm ahead" at once - most likely the arm
    itself in the scan plane - and the approach moved 0 mm. The depth camera has just measured the path clear up to
    the bowl and this stops NOSE_GAP_MM short of it. Returns the distance moved (encoders, else the pose)."""
    x0, y0 = n.ap[0], n.ap[1]
    if v is not None:
        v = -abs(v) if back else abs(v)
    else:
        v = -abs(m.CORR_V_BACK) if back else m.CORR_V_FWD

    def odo():
        op = getattr(n, 'op', None)
        return op if (op is not None and time.time() - getattr(n, 'op_t', 0.0) < 0.3) else None
    o0 = odo()

    def moved():
        o = odo()
        if o0 is not None and o is not None:
            return math.hypot(o[0] - o0[0], o[1] - o0[1])
        return math.hypot(n.ap[0] - x0, n.ap[1] - y0)
    t0 = time.time()
    h_start = head_now(n)              # 2026-11-12 19:14: NO steering here yawed it 13 deg right in 246 mm -> hold the gyro heading
    best, best_t = 0.0, t0
    while time.time() - t0 < dist_mm / (abs(v) * 1000.0) + 1.5:
        mv = moved()
        if mv >= dist_mm:
            break
        if mv > best + 5.0:
            best, best_t = mv, time.time()
        elif time.time() - best_t > APPROACH_STALL_S and time.time() - t0 > 1.0:
            log("   no progress for %.1f s at %.0f mm - %s, stopping" % (APPROACH_STALL_S, mv, "something behind" if back else "against the bowl"))
            break
        tw = Twist()
        tw.linear.x = v
        err = m.wrap(h_start - head_now(n))           # +w = LEFT (settled 2026-10)
        hk, hw_ = (APPROACH_BACK_K, APPROACH_BACK_W) if back else (APPROACH_HOLD_K, APPROACH_HOLD_W)
        tw.angular.z = max(-hw_, min(hw_, hk * math.radians(err)))
        n.pub.publish(tw)
        time.sleep(m.CMD_DT)
    n.stop()
    log("   heading held: %+.1f deg from the start of the %s" % (m.wrap(head_now(n) - h_start), "back-out" if back else "approach"))
    time.sleep(m.TURN_SETTLE_S)
    return moved()


def pump(n, pub, state, cmd, ms, label):
    """Send a pump command and wait for its ON/OFF lines on /fpms/pump/state. True if confirmed."""
    state.clear()
    pub.publish(String(data="%s %d" % (cmd, ms)))
    log("   -> /fpms/pump/cmd %s %d" % (cmd, ms))
    t = time.time()
    on = off = False
    refused = None
    while time.time() - t < ms / 1000.0 + 4.0:
        for s in list(state):              # esp_alert_node: JSON {pump, on, ms, why} per PUMP line, or {ok: false, why}
            try:
                r = json.loads(s)
            except Exception:
                continue
            if r.get("ok") is False:
                refused = r.get("why")
            if str(r.get("pump", "")).upper() != cmd:
                continue
            if r.get("on"):
                on = True
            elif on:
                off = True
            elif str(r.get("why", "")) == "done" and float(r.get("ms") or 0) >= 0.9 * ms:
                # 2026-11-23 00:37 (operator: "Why'd it start another water refill? It didn't need it"): the board logged
                # "PUMP REFILL OFF 1021 ms (done)" twice but its ON line never reached the bridge - the refill counted as
                # FAILED, the spray count stayed at 2 and Cortex refilled again. A full run reported "done" IS a pump run.
                on = off = True
                log("   %s: the board's ON line was missed, but it reports OFF after %s ms (done) - counted as pumped"
                    % (label, r.get("ms")))
        if (on and off) or refused:
            break
        time.sleep(0.1)
    if refused:
        log("   %s: REFUSED by the pump bridge: %s" % (label, refused))
        return False
    log("   %s: %s" % (label, "pump ON then OFF - confirmed" if (on and off) else
                         "NOT confirmed on /fpms/pump/state (%s)" % (state[-1][:120] if state else "nothing")))
    return on and off


CAL_F = os.path.expanduser("~/.fpms_refill_cal.json")   # 2026-11-12 operator calibration: turn + bowl distance


def at_home(n, face=None, any_heading=False):
    p = n.ap
    dist = math.hypot(p[0] - m.HOME_XY[0], p[1] - m.HOME_XY[1])
    dh = m.wrap(p[2] - (HOME_FACE if face is None else face))
    if any_heading:
        # 2026-12-03 --near-home: Cortex sends the M1 return straight into the refill (no square-up at HOME) - the
        # POSITION gate stays, the heading is not gated (the first turn ends at an ABSOLUTE heading)
        return dist <= START_GATE_MM, "(%.0f, %.0f) hdg %.1f - %.0f mm from HOME (any heading: --near-home, the first " \
            "turn is absolute)" % (p[0], p[1], p[2], dist)
    return dist <= START_GATE_MM and abs(dh) <= START_GATE_DEG, "(%.0f, %.0f) hdg %.1f - %.0f mm / %+.1f deg from HOME" % (
        p[0], p[1], p[2], dist, dh)


def _on_gyro(msg):
    s, ts = GYRO["s"], GYRO["t"]
    now = time.time()
    st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    # THE SENSOR'S OWN TIME (2026-11-12 21:08): receipt times bunched up behind the depth frames and the gyro heading
    # ran 51 deg off in a 163 mm approach. Same clock as time.time() (measured lag 4-46 ms); receipt time as fallback.
    t = now      # RECEIPT time again: 21:19 on the sensor stamps the turn saw the gyro STALE mid-pivot and stopped at
                 # -64 of -80 (every receipt-time turn today was fine; the depth flood it was for is gone from SIMPLE6)
    s.append((t, float(msg.angular_velocity.z)))
    ts.append(t)
    if len(s) > 9000:                                  # ~15 min at 10 Hz - a refill is ~2 min
        del s[:-6000]
        del ts[:-6000]


def _on_volt(msg):
    VOLT["v"], VOLT["t"] = float(msg.data), time.time()


def gyro_live(wait_s=2.0, lookback=False):
    """(ok, text): the raw gyro is arriving and NOT frozen (2026-11-05 17:35: a dead reader gave exactly 0.0).
    lookback=True judges the LAST wait_s seconds already received (no waiting)."""
    t = time.time()
    if lookback:
        t -= wait_s
    while time.time() - t < wait_s:
        time.sleep(0.1)
    recent = [g for (ts, g) in GYRO["s"] if ts >= t - 0.1]
    distinct = len(set(round(g, 6) for g in recent))
    return (len(recent) >= 5 and distinct >= 3), "%d samples in %.0f s, %d distinct" % (len(recent), wait_s, distinct)


def gyro_since(t0, t1=None):
    """Degrees turned (+ = left) by the raw gyro between t0 and t1 (now), trapezoid over the samples."""
    import bisect
    t1 = time.time() if t1 is None else t1
    ts, ss = GYRO["t"], GYRO["s"]
    n_ = min(len(ts), len(ss))
    i0 = bisect.bisect_left(ts, t0, 0, n_)
    i1 = bisect.bisect_right(ts, t1, 0, n_)
    s = ss[i0:i1]
    tot = 0.0
    for (ta, ga), (tb, gb) in zip(s, s[1:]):
        tot += 0.5 * (ga + gb) * (tb - ta)
    return math.degrees(tot)


def gyro_bias():
    """The still rover's gyro offset (deg/s) over the last second; 0 if it looks like motion."""
    now = time.time()
    s = [g for (ts, g) in list(GYRO["s"]) if now - 1.0 <= ts <= now]
    if len(s) < 4:
        return 0.0
    b = math.degrees(sorted(s)[len(s) // 2])
    return b if abs(b) <= GT_BIAS_MAX_DPS else 0.0


SIMPLE6 = True                   # OPERATOR 2026-11-12 21:12, after 4 refills that hit the bowl / overturned / got lost:
                                 # "IT SHOULD BE SIMPLE: stationary 80 degree turn, arm up, forward slowly, arm down,
                                 # refill, back". No aim turns, no pose, no LiDAR heading, no live depth while moving.
SIMPLE_TURN_DEG = -80.0          # the operator's number, RIGHT (the 90s overturned)
SIMPLE_V = 0.12                  # "forward slowly" (0.10 is the stick-slip stall)
SIMPLE_STOP_FACE_MM = 180.0      # 2026-11-27 operator: "50mm closer to the water (lake)" (was 230; the bowl is by the lake). stereo stop = bowl face this far from the scanner.
                                 # (20:18 face ~97 was "120 mm too close"; 21:08 face ~203 "didn't go forward")
SIMPLE_COAST_MM = 40.0           # 21:19: asked 278, moved 319 at 0.12 m/s - it rolls on ~40 mm


SIMPLE_SQUARE_DEG = 3.0          # after the turn back: correct a heading error bigger than this (17:02 overturned +6.7)
SIMPLE_HOME_FIX_ALONG_MM = 300.0  # ...or this far when it is mostly FRONT-BACK (18:58: the turn back slid it 116 mm
SIMPLE_HOME_FIX_SIDE_MM = 120.0   #    forward; it ended 222 mm off, 52 sideways, and was left there) - a straight move fixes that
SIMPLE_HOME_FIX_MM = 200.0       # then close onto HOME straight (no pivots) ONLY with a locked pose and <= this far
                                 # (19:25 an unbounded pose-driven return went out of bounds; 17:02 ended 166 mm off)


REAR_DOCK_TOL_MM = 12.0          # 2026-11-13 operator: "when it's home after the refill it should go BACKWARDS till it's
REAR_DOCK_MAX_MM = 150.0
REAR_DOCK_SKIP_MM = 30.0         # 2026-11-15: the LOCKED pose said ON HOME (15 mm) and the rear sector read 457 for a FIXED
                                 # wall that reads 366 -> the dock backed 87 mm, ended 76 mm behind HOME (operator: "7-8 cm
                                 # behind"), M3 found no route. Locked + within this of HOME = the pose wins, no dock.
REAR_DOCK_JUMP_MM = 35.0         # after a move the reading must change by the move (+- this), or it is not believed
REAR_SECTOR_DEG = (175.0, 185.0) # straight-behind distance (recorded on the mark: home_rear_mm in ~/.fpms_refill_cal.json)
                                 # is a check the pose drift cannot fool


def rear_distance(n):
    """Median straight-back distance (mm) from the scanner to what is behind, body 175-185 deg; None if unseen."""
    sc = getattr(n, 'sc', None)
    if sc is None:
        return None
    v = []
    for k, r in enumerate(sc.ranges):
        if not (math.isfinite(r) and 0.1 < r < 3.0):
            continue
        a = (math.degrees(sc.angle_min + k * sc.angle_increment) + m.LASER_YAW) % 360.0
        if REAR_SECTOR_DEG[0] <= a < REAR_SECTOR_DEG[1]:
            v.append(r * 1000.0 * abs(math.cos(math.radians(a))))
    if len(v) < 5:
        return None
    v.sort()
    return v[len(v) // 2]


REAR_DOCK_ON = False             # 2026-11-15 OFF (operator: "went backwards out of the arena"): the straight-behind
                                 # sector is partly blind - it read 457 and 789 for a fixed wall that reads 366 and drove
                                 # 87 / 150 mm wrong. END AT HOME closes on the locked LiDAR pose instead.


def rear_dock(n):
    """Back (or forward) until the straight-behind distance matches HOME's recorded one: 3 moves, bounded."""
    if not REAR_DOCK_ON:
        log("   rear dock: OFF (the rear scanner sector is not reliable) - ending on the LiDAR pose")
        return
    try:
        want = float(json.load(open(CAL_F))["home_rear_mm"])
    except Exception:
        log("   rear dock: no home_rear_mm recorded yet - skipped")
        return
    prev = None                                   # (reading, signed move) of the last step
    for k in range(1, 4):
        time.sleep(0.8)
        ds = [d for d in (rear_distance(n) for _ in range(5)) if d is not None]
        if not ds:
            log("   rear dock: nothing seen behind - stopping here")
            return
        d = sorted(ds)[len(ds) // 2]
        if prev is not None:
            expect = prev[0] - prev[1]                # backing (+) shortens the distance behind
            if abs(d - expect) > REAR_DOCK_JUMP_MM:
                log("   rear dock: the reading JUMPED - %.0f mm behind, expected %.0f after that move (the rear sector is "
                    "partly blind) - not believed, stopping here" % (d, expect))
                return
        err = d - want
        if abs(err) <= REAR_DOCK_TOL_MM:
            log("   rear dock: %.0f mm behind, HOME is %.0f - ON HOME" % (d, want))
            return
        mv = max(-REAR_DOCK_MAX_MM, min(REAR_DOCK_MAX_MM, err))
        log("   rear dock %d: %.0f mm behind, HOME is %.0f -> %s %.0f mm" % (k, d, want, "BACK" if mv > 0 else "forward", abs(mv)))
        got = approach(n, max(5.0, abs(mv) - 10.0), back=(mv > 0), v=0.10 if abs(mv) < 60 else SIMPLE_V)
        log("      moved %.0f mm" % got)
        prev = (d, got if mv > 0 else -got)


def end_at_home(n, head_err):
    """END AT HOME (operator 2026-11-13: it did not end at home): square up on the gyro, then a short straight close
    onto HOME if the LiDAR pose is locked and HOME is near; otherwise report and stay."""
    if abs(head_err) > SIMPLE_SQUARE_DEG:
        log("   %+.1f deg off forward after the turn back - squaring up" % head_err)
        g, w = gyro_turn(n, -head_err, "square up")
        log("   turned %+.1f (%s)" % (g, w))
    time.sleep(1.5)
    p = n.ap
    d = math.hypot(p[0] - m.HOME_XY[0], p[1] - m.HOME_XY[1])
    hr = math.radians(p[2])
    side_err = -(p[0] - m.HOME_XY[0]) * math.sin(hr) + (p[1] - m.HOME_XY[1]) * math.cos(hr)   # + = HOME is to the right
    log("\n   end: pose (%.0f, %.0f) hdg %.1f - %.0f mm from HOME (%.0f mm sideways)" % (p[0], p[1], p[2], d, side_err))
    if d <= 25.0:
        log("   on HOME")
    elif ((d <= SIMPLE_HOME_FIX_MM or (d <= SIMPLE_HOME_FIX_ALONG_MM and abs(side_err) <= SIMPLE_HOME_FIX_SIDE_MM))
          and pose_trusted(n)):
        log("   locked pose, %.0f mm off: a short STRAIGHT close onto HOME (no pivots)" % d)
        straight_home(n, "END AT HOME")
    else:
        log("   NOT driving on the pose (%s) - left here" % ("%.0f mm is beyond %.0f" % (d, SIMPLE_HOME_FIX_MM)
                                                            if d > SIMPLE_HOME_FIX_MM else "the pose is not locked"))
    time.sleep(0.5)
    p = n.ap
    d2 = math.hypot(p[0] - m.HOME_XY[0], p[1] - m.HOME_XY[1])
    if d2 <= REAR_DOCK_SKIP_MM and pose_trusted(n):
        log("   rear dock: not needed - the LOCKED LiDAR pose says ON HOME (%.0f mm); the straight-behind sector is partly "
            "blind (11-15 it read 91 mm wrong against the fixed wall), so it never overrides a locked pose" % d2)
    else:
        rear_dock(n)


TUBE_SIDE_MM = -56.0             # the TUBE hangs this far RIGHT of the camera's centre line (2026-11-13: refills went in
                                 # with the bowl at -14/-35/-83/-98 mm, missed at -153 and +80 -> centre of the good range)
SIMPLE_AIM_MIN_MM = 45.0         # aim only when the bowl centre is further than this from the TUBE's line
SIMPLE_AIM_GAIN = 0.45           # 19:43: a 9.7 deg aim moved the bowl 160 mm in the camera (the pivot slides too),
                                 # rotation alone predicts 71 -> turn ~0.45 of the geometric angle
SIMPLE_AIM_MAX_DEG = 12.0        # never aim further than this
SQUARE_TOL_MM = 15.0             # sideways (arena x) error left alone
SQUARE_STEP_MAX_MM = 120.0       # one correction move at most this long
SQUARE_TOTAL_MAX_MM = 160.0      # all corrections together (overshoot fixes included)


SQUARE_EDGE_MARGIN_MM = 15.0     # backing along the bowl line: body corners + the turn back's sweep stay this much
                                 # INSIDE the proven 11-04 line (18:58: squared to HOME's x and the left side went out)


def _square_back_limit(p, want):
    """The longest back move (<= want) that keeps the body corners AND the turn back's sweep right of the proven left
    line + SQUARE_EDGE_MARGIN_MM (back_out_limit's test, with a margin)."""
    hr = math.radians(p[2])
    d = want
    while d > 0:
        e = d + BACK_COAST_MM
        x, y = p[0] - e * math.cos(hr), p[1] - e * math.sin(hr)
        if (corner_min_x(x, y, p[2]) >= CORNER_X_MIN + SQUARE_EDGE_MARGIN_MM
                and sweep_min_x(x, y, p[2]) >= SWEEP_X_MIN + SQUARE_EDGE_MARGIN_MM):
            return d
        d -= 5.0
    return 0.0


def square_on_bowl_axis(n):
    """SIDEWAYS FIX BEFORE THE TURN BACK (2026-11-13, WORKING R2 lesson 13; 17:24 the refill ended ~90 mm RIGHT of
    HOME and straight moves after the turn cannot fix sideways). Still facing the bowl, the bowl line IS HOME's
    sideways axis (arena x): move along it until x matches HOME's, re-reading the locked pose after every move, up to
    3 moves. Straight moves only, bounded; a pose that is not locked = no move (11-12 the pose near the bowl was
    126 mm wrong once). The turn back's own slide is logged so it can be learned."""
    used = 0.0
    for k in range(1, 4):
        time.sleep(1.0)
        if not pose_trusted(n):
            log("   square on the bowl line: the pose is not locked - not moving")
            return
        p = n.ap
        dx = p[0] - m.HOME_XY[0]
        c = math.cos(math.radians(p[2]))
        if abs(dx) <= SQUARE_TOL_MM:
            log("   square on the bowl line: x %+.0f mm from HOME's - square" % dx)
            return
        if c < 0.7:
            log("   square on the bowl line: heading %.0f is not along the bowl line - not moving" % p[2])
            return
        d = -dx / c                                   # + = forward (toward the bowl), - = back
        room = min(SQUARE_STEP_MAX_MM, SQUARE_TOTAL_MAX_MM - used)
        if room <= 5.0:
            log("   square on the bowl line: x %+.0f mm, but the %.0f mm allowance is used - leaving it" % (dx, SQUARE_TOTAL_MAX_MM))
            return
        d = max(-room, min(room, d))
        if d < 0:
            lim = _square_back_limit(p, abs(d))
            if lim < abs(d) - 1.0:
                log("   square on the bowl line %d: x %+.0f mm, but the LEFT EDGE allows only %.0f mm back (corners and the turn"
                    " back's sweep stay %.0f mm inside the proven line) - it will end a little right of HOME"
                    % (k, dx, lim, SQUARE_EDGE_MARGIN_MM))
            if lim <= 5.0:
                return
            d = -lim
        cmd = max(5.0, abs(d) - 0.5 * (SIMPLE_COAST_MM if d > 0 else BACK_COAST_MM))   # it rolls on after the stop
        log("   square on the bowl line %d: x %+.0f mm from HOME's -> %s %.0f mm" % (k, dx, "forward" if d > 0 else "back", abs(d)))
        got = approach(n, cmd, back=(d < 0), v=SIMPLE_V)
        used += got
        log("      moved %.0f mm" % got)


# ROVER 2's REFILL ON ROVER 1 (2026-11-15, the operator via the Rover 2 session: "Beautiful refill ... send your EXACT
# code to rover 1 chat, and tell it to just RUN that code + rover 1 data and stereo depth camera"). Rover 2's
# water_refill.py (commit 21ef778, ~/R2-REFILL-CODE-20261115) STEP FOR STEP, its logic and thresholds unchanged; Rover 1's
# own parts do the moving: gyro_turn (raw gyro + the stationary hold), approach (straight), the S4 arm, R1ESP's
# /fpms/pump/cmd, the Orbbec bowl measurement, wait_fix (the LiDAR pose). Rover 2's step "PUMP RESET" (60 s DEEPSLEEP)
# is its own water board's firmware (v8.6+): R1ESP has no such command and its pump confirms ON/OFF on every refill.
R2PORT = True
# THE PERFECT REFILL (operator 2026-11-22 16:35 "Perfect. That's one perfect water refill. Save it NOW"; wired in 2026-11-23
# after the auto-refill "overshot by 10 degrees, and it should've gone 100 mm closer to bowl"): the turns at board spin 50
# (spin 60 under-reads ~12 %: the old "80" turned a true ~90), the turn to the water RELATIVE on the board IMU (-76.2 =
# true -78.2, scan-matched), and the live stereo may drive up to REFILL_STEREO_EXTRA_MM past the x cap to its stop face.
REFILL_SPIN_SPEED = 50
REFILL_TURN_IMU_DEG = -76.2      # board IMU at spin 50 (refill_perfect/REFILL_PERFECT_20261122.md step 1: -70.2 + -6.0)
REFILL_TURN_TRUE_DEG = -78.2     # the true turn it makes (for the sweep check and the "still facing the water" tests)
REFILL_STEREO_EXTRA_MM = 100.0
R2_TURN_DEG = -80.0            # 2026-11-17 18:38 operator: "still overturned by 5 degrees" (board IMU 83.8, LiDAR 87.6). Was -85 (17:3x "85 instead of 90")
                                 # the turn"; at 90 the bowl was ~130 mm left of the tube - the operator: "it over turned")
                                 # Rover 1: its bowl is on HOME's right (Rover 2's on its left)
R2_TURN_TOL_DEG = 8.0            # 2026-11-27 operator "it turned and turned back, make sure it doesn't happen": the turn to the water ended 3.1 deg off and 3.0 aborted it; the bowl-aim step corrects the angle after, so 8 deg is fine. (was 3.0)s
                                 # smallest turn correction is ~6 deg, so 1.5 forced over-corrections (19:15: -13 deg)
R2_TURN_TRIES = 3
R2_FACE_TOL_DEG = 3.0            # Rover 2 step 7: 2.0; Rover 1 cannot correct under ~6 deg (see R2_TURN_TOL_DEG)
REFILL_STEP_CLEAR = 150.0  # 2026-12-02 operator "loosen 170 -> 150": 3 auto-refills refused at 168-169 after M1 #57 (HOME -52 mm x, the start
                           # box's LEFT wall at x ~-33 beside the straight 30 mm step). Body half is 120 now (was 145): 150 = 30 mm of air.
                           # (2026-11-26: 200 -> 170, it refused at 193.)
REFILL_PIVOT_AIR = 15.0  # 2026-12-02 operator "lower it 30 -> 15 mm": HOME ended 31-41 mm left after M1 #59-#61 and the -78 turn
                         # kept only ~21-31 mm of the left booth wall (15:51 refill announced, then refused). Was 30.0. 2026-11-26 operator: the refill turn-to-water clearance (was REFILL_PIVOT_AIR=60). It drifts ~40 mm off HOME after a run; 51 mm clear of the wall is non-colliding.
R2_MANUAL_MS = 4000    # 2026-11-26 operator: 5 s was 1 s too long -> 4 s (the REFILL button)
                       # (tank 438 -> 459, no rise) - the pump needs a steady run after the kick-start to pull water
R2_AUTO_MS = 1000    # 2026-11-27 operator: "refill 1.5 s less" -> back to 1000 (was 2500 = 1000 + 1500 on 11-24)
R2_MIN_PUMP_MS = 1000            # 2026-11-27 lowered with R2_AUTO_MS (-1.5 s) so the max() floor doesn't keep it at 2500
R2_KICKS, R2_KICK_MS, R2_KICK_GAP_MS = 0, 200, 150    # 2026-11-16: 0 - R1ESP firmware v6 kicks INSIDE the board (one command)
R2_PUMP_TRIES = 2                # a refill whose pump never confirmed ON is tried ONCE more
R2_LEG_FIX_MIN_MM = 40.0         # 6b: only beyond this (a smaller move coasts and oscillates)
R2_LEG_FIX_TRIES = 2
R2_HOME_FIX_MIN_MM = 30.0        # 7b: closer than this is on HOME
R2_HOME_FIX_MAX_MM = 300.0       # ...further is not a refill's slide - do not guess
R2_HOME_FIX_TRIES = 3
R2_LIVE_FIX_MAX_DEG = 6.0        # a live-pose heading fix bigger than this = the pose is wrong
R2_MOVE_V = 0.12                 # the small correction moves - 2026-11-20: was 0.10 = the stick-slip stall (moved 0-3 mm)
TURNBACK_SHIFT_SCALE = 0.5       # 2026-11-20: the turn back moves the scanner left ~HALF of the 48 mm spin-centre model
                                 # (4 refills ended +12..+34 mm RIGHT of 6b's prediction, mean +24)
BACK_OVER_MM = 20.0              # 2026-11-20: the back-out delivered moved + 9..26 mm (4 refills)
BACK_EXTRA_MAX_MM = 80.0         # step 6 backs out at most this much further than the approach, to land on HOME's x
UNSTEP_COAST_MM = 35.0           # 2026-11-20: undoing the step at 0.12 m/s rolled on 27-54 mm (66 -> 120 = 27 mm behind HOME)
R2_MOVE_COAST_MM = 35.0          # MEASURED 2026-11-15, 7 refill moves (6b/7b): asked +32..+50 mm (was 15 -> the
                                 # operator: "it went backwards too much by 100mm on docking home")


PROBE = {}                                           # 2026-12-03 diagnostic: turn windows


def _probe_start(n):
    """2026-12-03 operator-approved DIAGNOSTIC (WORKING R1 + R2): which heading source falls short on the refill's turns?
    The raw gyro, the board's fused yaw (/odom) and the LiDAR pose are read over the SAME window. Logs only - nothing
    decides on it; a dead (or untrusted) source prints "dead"."""
    try:
        return {"t": time.time(), "f": _fused(n),
                "l": n.ap[2] if (n.ap is not None and not DOWN["lidar"] and not DOWN["pose"]) else None}
    except Exception:
        return None


def _probe_log(n, pr, label):
    try:
        if pr is None:
            return
        t1 = time.time()
        g = None
        if GYRO["s"] and t1 - GYRO["s"][-1][0] <= 0.5 and GYRO["s"][0][0] <= pr["t"] + 0.5:
            g = gyro_since(pr["t"], t1) - (HEAD.get("bias") or 0.0) * (t1 - pr["t"])
        f1 = _fused(n)
        f = m.wrap(f1 - pr["f"]) if (f1 is not None and pr["f"] is not None) else None
        l1 = n.ap[2] if (n.ap is not None and not DOWN["lidar"] and not DOWN["pose"]) else None
        lt = m.wrap(l1 - pr["l"]) if (l1 is not None and pr["l"] is not None) else None

        def fmt(v):
            return "dead" if v is None else "%+.1f" % v
        log("   TURN CHECK (%s, %.1f s): raw gyro said %s, board IMU (fused) said %s, LiDAR %s%s"
            % (label, t1 - pr["t"], fmt(g), fmt(f), fmt(lt), "" if lt is None else " (%.1f -> %.1f)" % (pr["l"], l1)))
    except Exception as e:                           # a diagnostic must never stop a refill
        log("   TURN CHECK (%s): not logged (%s)" % (label, e))


def _r2_live(n, label):
    """Rover 2's pose_at_home: a fresh accepted LiDAR fix -> (x, y, heading), or None."""
    if DOWN["lidar"]:
        return None                                  # 2026-12-03: no LiDAR scan - no fix will come (skips the 10 s wait)
    # 2026-12-03 ~19:55 operator "apply the refill speed fix": no /pose feed, or a pose lock that is STILL bad, cannot give
    # a fix either - 4 x 10 s waits made such a refill ~72 s instead of ~33 s (offline harness). A lock that has
    # RECOVERED since the pre-flight is still waited for and used.
    if DOWN["pose"] and n.lock_bad(getattr(m, "FOREST_START_MIN", m.SCORE_MIN), True) is not None:
        return None
    wait_fix(n, label)
    if not pose_trusted(n):
        return None
    q = n.ap
    return q[0], q[1], q[2]


def _r2_turn_to(n, target_h, label, tol=R2_TURN_TOL_DEG, tries=R2_TURN_TRIES):
    """Rover 2's turn.to_bearing: gyro turns (stationary hold) to an ABSOLUTE heading. -> (ok, deg off)."""
    for k in range(1, tries + 1):
        off = m.wrap(target_h - head_now(n))
        if abs(off) <= tol or (k > 1 and abs(off) <= R2_FINE_ACCEPT_DEG):
            return True, off
        gyro_turn(n, off, "%s (%d)" % (label, k))
        time.sleep(0.5)
    off = m.wrap(target_h - head_now(n))
    return abs(off) <= tol, off


def _r2_move(n, mm, back, label):
    # 2026-11-20: a short move asks the FULL distance (15:50: 40-41 mm asked 5-6 after the coast cut and moved 0, twice)
    ask = abs(mm) if abs(mm) < 2.0 * R2_MOVE_COAST_MM else abs(mm) - R2_MOVE_COAST_MM
    got = approach(n, max(5.0, ask), back=back, v=R2_MOVE_V)
    log("   %s: moved %.0f mm %s" % (label, got, "back" if back else "forward"))
    n.stop()
    time.sleep(0.5)
    return got


def _r2_abort_home(n, arm, h0, why):
    """AUDIT 2026-11-15 (Rover 2 session #R3): an abort BEFORE the water left Rover 1 turned ~80 deg on HOME (arm at
    60) - the next mission's start gate refused. Arm to rest, turn back to forward, then report."""
    arm_to(arm, ARM_REST, "rest (abort)")
    ok, off = _r2_turn_to(n, h0, "abort: back to forward")
    log("   abort: turned back to forward (%+.1f deg off)%s" % (off, "" if ok else " - NOT square"))
    _unstep(n)                                       # 2026-11-20: undo a step-first, back where it started
    return finish(False, why)


# STEP FIRST (2026-11-20, operator: "yes make the refill go forward first"; the WRO test booth has a wall ~89 mm behind
# the body on HOME, and Rover 2's refill aborted when its turning corner came within 53 mm of it).
REFILL_STEP_MM = (0.0, 30.0, 60.0, 100.0, 150.0)   # 0 first: no step when the turn already clears
REFILL_PRE_FWD_MM = 100.0   # 2026-11-27 operator "after M1, before the refill, move forward 100 mm": the auto-refill after a mission ended too far back; nudge forward first (the back-out at the end still targets HOME_XY, so it returns to HOME)
STEP_DONE = {"mm": 0.0}                           # the step this refill made, undone before it ends


def _scan_points(n, scans=6):
    """Arena points of the last few LiDAR scans at the live pose (m3_pursuit's own conversion)."""
    pts, seen, last, t0 = [], 0, None, time.time()
    while seen < scans and time.time() - t0 < 4.0:
        sc, p = getattr(n, "sc", None), n.ap
        if sc is not None and sc is not last and p is not None:
            last, seen = sc, seen + 1
            for k, r in enumerate(sc.ranges):
                mm = r * 1000.0
                if not (math.isfinite(r) and mm > 35.0 and r < sc.range_max):
                    continue
                a = sc.angle_min + k * sc.angle_increment + math.radians(m.LASER_YAW)
                if mm < m.SELF_MAX_MM and m.SELF_LO <= m.wrap(math.degrees(a)) <= m.SELF_HI:
                    continue
                th = math.radians(p[2]) + a
                pts.append((p[0] + mm * math.cos(th), p[1] + mm * math.sin(th)))
        time.sleep(0.05)
    return pts


def step_for_turn(n, h_out):
    """How far to step straight ahead before the stationary turn to h_out: the swept body (m.pivot_air, about the
    measured spin centre) must keep REFILL_PIVOT_AIR from every LiDAR point. -> (step mm, why) or (None, why)."""
    pts = _scan_points(n)
    if len(pts) < 50:
        return None, "no LiDAR scan to check the turn's room (%d points)" % len(pts)
    o = m._obs_np(pts)
    p = n.ap
    h = p[2]
    turn = m.wrap(h_out - h)
    for d in REFILL_STEP_MM:
        st = (p[0] + d * math.cos(math.radians(h)), p[1] + d * math.sin(math.radians(h)))
        if d > 0:
            c = m.seg_clearance((p[0], p[1]), st, pts)
            if c is not None and c < REFILL_STEP_CLEAR:
                return None, ("the %+.0f deg turn needs a step of %.0f mm, but that corridor clears only %.0f mm (needs %.0f)"
                              % (turn, d, c, REFILL_STEP_CLEAR))
        air = m.pivot_air(st, h, o, h_out)
        if air >= REFILL_PIVOT_AIR:
            return d, "the %+.0f deg turn keeps %.0f mm of air%s (needs %.0f)" % (
                turn, air, (" after a %.0f mm step" % d) if d else " from here", REFILL_PIVOT_AIR)
    return None, "even a %.0f mm step leaves the %+.0f deg turn too close to something (needs %.0f mm of air)" % (
        REFILL_STEP_MM[-1], turn, REFILL_PIVOT_AIR)


def _unstep(n):
    """Reverse the step-first (the measured distance), facing forward again."""
    d = STEP_DONE["mm"]
    STEP_DONE["mm"] = 0.0
    if d > 5.0:
        ask = max(20.0, d - UNSTEP_COAST_MM)              # 2026-11-20: the full distance rolled 27-54 mm too far back
        log("\n   undo the step-first: back %.0f mm (asks %.0f, it rolls on ~%.0f)" % (d, ask, UNSTEP_COAST_MM))
        got = approach(n, ask, back=True, v=SIMPLE_V)
        log("   back the step-first: moved %.0f mm back" % got)


def r2_refill(n, arm, pcmd, pstate):
    try:
        stop = float(json.load(open(CAL_F)).get("simple_stop_face_mm", SIMPLE_STOP_FACE_MM))
    except Exception:
        stop = SIMPLE_STOP_FACE_MM
    log("\nROVER 2's REFILL (water_refill.py 21ef778) on Rover 1 - Rover 1's data + the stereo camera")
    log("PUMP RESET: skipped - Rover 2's 60 s DEEPSLEEP is its water board's firmware; Rover 1's R1ESP has none")
    h0 = HOME_FACE                                   # finish facing HOME's forward (absolute, like Rover 2's chain mode)
    m.ST_SPIN_SPEED = REFILL_SPIN_SPEED              # 2026-11-23 THE PERFECT REFILL: every refill turn at spin 50
    if NEAR["on"]:
        # 2026-12-03 --near-home (operator "skip the stop at HOME"): it arrives near HOME at ANY heading - the turn to
        # the water ends where the perfect refill's turn from HOME_FACE ends (ABSOLUTE)
        h_water = m.wrap(HOME_FACE + REFILL_TURN_TRUE_DEG)
    else:
        h_water = m.wrap(head_now(n) + REFILL_TURN_TRUE_DEG)   # where the perfect turn leaves it (was HOME_FACE + R2_TURN_DEG)
    log("   THE PERFECT REFILL: turns at board spin %d, the turn to the water %+.1f on the board IMU (true %+.1f)"
        % (REFILL_SPIN_SPEED, REFILL_TURN_IMU_DEG, REFILL_TURN_TRUE_DEG))
    IMU_HOME.update(f=n.fused_yaw() if hasattr(n, "fused_yaw") else None, h=head_now(n), x=n.ap[0])   # 2026-11-17: the board IMU + HOME's x
    arm_to(arm, ARM_REST, "rest, for the turn", settle=max(0.0, ARM_SETTLE_S - (time.time() - ARM_EARLY[0])))
    # 2026-11-27: a pre-refill forward nudge was REVERTED - it left the rover ~146 mm forward of HOME (the +y move is
    # not undone by the refill's return, which only corrects x), and the square-up then failed. Reimplement by UNDOING
    # the nudge at the end (move back by the same amount after the final face-forward) before re-enabling.
    log("\nheading to come back to: %+.1f (now %+.1f)" % (h0, head_now(n)))

    # 0b. STEP FIRST (2026-11-20): the turn below must not sweep the body into a wall behind HOME
    STEP_DONE["mm"] = 0.0
    sd, sinfo = step_for_turn(n, h_water) if not DOWN["lidar"] else (None, "no LiDAR scan (pre-flight)")
    if sd is None and (DOWN["lidar"] or sinfo.startswith("no LiDAR scan")):
        # 2026-12-03 operator: a sensor that is not working never stops the refill - turn in place, unchecked
        log("   NO LiDAR SCAN (%s) - turning in place WITHOUT the wall check (a dead sensor never stops the refill)" % sinfo)
        if not DOWN["lidar"]:
            DOWN["lidar"] = True
            DOWN_TXT.append("LiDAR")
        sd, sinfo = 0.0, "no LiDAR - not checked"
    if sd is None:
        log("   NOT TURNING: %s" % sinfo)
        return finish(False, "refill not started: %s" % sinfo)
    if sd > 0:
        log("\n0b. STEP FIRST %.0f mm straight ahead: %s" % (sd, sinfo))
        target, air1 = sd, -1.0
        for k in range(1, 4):
            more = target - STEP_DONE["mm"]
            if more > 3.0:
                got = approach(n, more, v=SIMPLE_V)          # the FULL distance (19:4x: _r2_move's coast cut 30 to 5)
                STEP_DONE["mm"] += got
                log("   0b step %d: moved %.0f mm (total %.0f)" % (k, got, STEP_DONE["mm"]))
            pts1 = _scan_points(n)
            p1 = n.ap
            air1 = m.pivot_air((p1[0], p1[1]), p1[2], m._obs_np(pts1), h_water)
            if air1 >= REFILL_PIVOT_AIR:
                break
            nxt = [d for d in REFILL_STEP_MM if d > STEP_DONE["mm"] + 10.0]
            if not nxt:
                break
            hr = math.radians(p1[2])
            ext = nxt[0] - STEP_DONE["mm"]
            c = m.seg_clearance((p1[0], p1[1]), (p1[0] + ext * math.cos(hr), p1[1] + ext * math.sin(hr)), pts1)
            if c is not None and c < REFILL_STEP_CLEAR:
                log("   the turn keeps %.0f mm; a further %.0f mm step's corridor clears only %.0f mm - not stepping more"
                    % (air1, ext, c))
                break
            log("   the turn keeps only %.0f mm after %.0f mm - stepping on to %.0f" % (air1, STEP_DONE["mm"], nxt[0]))
            target = nxt[0]
        if air1 < REFILL_PIVOT_AIR:
            log("   after the step the turn keeps only %.0f mm (needs %.0f) - stepping back, NOT turning" % (air1, REFILL_PIVOT_AIR))
            _unstep(n)
            return finish(False, "refill not started: the turn to the water would come within %.0f mm of something" % air1)
        log("   turn check after the %.0f mm step: %.0f mm of air (needs %.0f)" % (STEP_DONE["mm"], air1, REFILL_PIVOT_AIR))
    else:
        log("   turn check: %s - no step needed" % sinfo)

    PROBE["turn1"] = _probe_start(n)                 # 2026-12-03 diagnostic (logs only)
    turn1 = REFILL_TURN_IMU_DEG
    if NEAR["on"]:
        # 2026-12-03 --near-home: the ACTUAL turn from where it arrived, scaled true -> board IMU like the perfect turn
        hn1 = head_now(n)
        true1 = m.wrap(h_water - hn1)
        turn1 = true1 * (REFILL_TURN_IMU_DEG / REFILL_TURN_TRUE_DEG)
        log("\n1. turn %.1f %s on the board IMU at spin %d (--near-home: from %+.1f to the water's absolute %+.1f = true "
            "%+.1f), tolerance %.1f" % (abs(turn1), "RIGHT" if turn1 < 0 else "LEFT", REFILL_SPIN_SPEED, hn1, h_water,
                                        true1, R2_TURN_TOL_DEG))
    else:
        log("\n1. turn %.1f RIGHT on the board IMU at spin %d (the perfect refill: true %.1f), tolerance %.1f"
            % (abs(REFILL_TURN_IMU_DEG), REFILL_SPIN_SPEED, abs(REFILL_TURN_TRUE_DEG), R2_TURN_TOL_DEG))
    got1, why1 = imu_turn(n, turn1, "turn to the water")
    e1 = m.wrap(turn1 - got1)
    if abs(e1) > R2_TURN_TOL_DEG:
        got1b, _w = imu_turn(n, e1, "turn to the water (finish)")
        e1 = m.wrap(e1 - got1b)
    ok1 = abs(e1) <= R2_TURN_TOL_DEG
    log("   %s (%+.1f deg off), heading %+.1f" % ("ok" if ok1 else "SHORT", e1, head_now(n)))
    if not ok1:
        log("   ABORTING before the water: a short turn puts the tube beside the tank, not in it.")
        return _r2_abort_home(n, arm, h0, "the turn to the water ended %+.1f deg off (tolerance %.1f) - aborted before the "
                              "water, turned back to forward" % (e1, R2_TURN_TOL_DEG))

    log("\n1b. S4 to %d (measuring height): the STEREO camera measures the bowl (Rover 2 drove a fixed 293 mm)"
        % SERVO_MEASURE)
    arm(SERVO_MEASURE, "measuring height")
    time.sleep(SERVO_FULL_SETTLE_S)
    BOWL_LAST.clear()
    if DOWN["camera"]:
        # 2026-12-03: the pre-flight found the depth camera not streaming - one quick look, else straight to BLIND
        # (no 3 x 12 s waits for a camera that is already known dead)
        hz_now = camera_depth_hz(n, 2.0)
        if hz_now >= 1.0:
            log("   the depth camera is streaming again (%.1f Hz) - measuring the bowl" % hz_now)
            DOWN["camera"] = False
            if "depth camera" in DOWN_TXT:
                DOWN_TXT.remove("depth camera")
    if DOWN["camera"]:
        fwd, mwhy = None, "the depth camera is NOT streaming (pre-flight and now) - not measuring"
    else:
        fwd, mwhy = measure_bowl(n)
        for _r in range(3):
            if fwd is not None or not ("no camera frames" in mwhy or "not running" in mwhy):
                break
            log("   %s - waiting for the camera, then measuring again (%d)" % (mwhy, _r + 1))
            wait_camera(n)
            time.sleep(1.0)
            BOWL_LAST.clear()
            fwd, mwhy = measure_bowl(n)
    log("   " + mwhy)
    face = BOWL_LAST.get("face")                     # a bowl-sized object even if its distance was out of range
    blind = face is None
    if blind:
        # 2026-11-20 operator: "EVEN IF CAMERA CANT SEE IT it should run blind against the coordinate"
        log("   NO BOWL SEEN - running BLIND to the bowl's coordinate (operator 2026-11-20)")
    elif face < stop + 10.0:
        log("   ABORTING: the bowl is already closer than the stop distance - not driving to the water.")
        return _r2_abort_home(n, arm, h0, "the bowl is already closer than the stop distance - did not drive (%s)" % mwhy[:120])
    if not blind:
        # 2026-11-24 operator "it went too much forward, and not close enough to bowl": r2_refill drove STRAIGHT and never
        # corrected the bowl's sideways offset (it sat ~132 mm right of the tube). ONE stationary aim turn onto the
        # measured centre - the simple path's proven aim (gyro_turn + = LEFT; + side = LEFT). Arm still up, before the
        # pump: no dry-pump risk. Re-measure the face after.
        side_a = BOWL_LAST.get("side", 0.0) - TUBE_SIDE_MM
        if abs(side_a) > SIMPLE_AIM_MIN_MM:
            want_aim = max(-SIMPLE_AIM_MAX_DEG, min(SIMPLE_AIM_MAX_DEG, SIMPLE_AIM_GAIN * math.degrees(math.atan2(side_a, face))))
            log("\n1a. AIM at the bowl %+.1f deg: its centre is %.0f mm %s of the tube" % (want_aim, abs(side_a), "LEFT" if side_a > 0 else "RIGHT"))
            aim_got, awhy = gyro_turn(n, want_aim, "aim at the bowl")
            log("   aimed %+.1f (%s)" % (aim_got, awhy))
            time.sleep(0.5)
            _fa, mwhy_a = measure_bowl(n)
            log("   after the aim: " + mwhy_a)
            if BOWL_LAST.get("face") is not None:
                face = BOWL_LAST.get("face")
        else:
            log("   the bowl centre is %.0f mm off the tube - within %.0f, no aim" % (abs(side_a), SIMPLE_AIM_MIN_MM))
    log("\n1b. S4 UP to %d before driving to the water" % SERVO_FULL_UP)
    arm(SERVO_FULL_UP, "up for the drive")
    # 2026-11-17 operator: "it went 100 mm too close at the water refill bowl - it needs to use its ENCODERs and also the
    # IMU + stereo camera". CLOSED LOOP: the stereo re-measures the bowl face on every depth frame (stop at `stop`), the
    # encoders measure the drive and cap it at the good refills' end spot, the board IMU holds the heading.
    if blind:
        x0 = IMU_HOME.get("x") if IMU_HOME.get("x") is not None else n.ap[0]
        enc_cap = max(R2_FWD_MIN_MM, R2_FWD_END_X_MAX - x0)
        dist = max(0.0, enc_cap - SIMPLE_COAST_MM)
        log("\n2. forward BLIND to the bowl's coordinate on the encoders: %.0f mm (+~%.0f coast) - HOME x %.0f -> x %.0f, where "
            "every good refill ended" % (dist, SIMPLE_COAST_MM, x0, R2_FWD_END_X_MAX))
        moved = approach(n, dist, v=SIMPLE_V) if dist > 5 else 0.0
        face_end, nfix = float("nan"), 0
        swhy = "blind" if moved >= dist - 40.0 else "no progress (blind)"
        log("   moved %.0f mm (encoders), ends x ~%.0f | %s" % (moved, x0 + moved, swhy))
    else:
        face0 = face
        if not (BOWL_FACE_OK[0] <= face <= BOWL_FACE_OK[1]):
            face0 = min(max(face, BOWL_FACE_OK[0]), BOWL_FACE_OK[1])
            log("   the stereo face %.0f mm is outside every good refill's %.0f-%.0f (seen at an angle?) - starting from %.0f;"
                " the live stereo and the encoder cap decide" % (face, BOWL_FACE_OK[0], BOWL_FACE_OK[1], face0))
        x0 = IMU_HOME.get("x") if IMU_HOME.get("x") is not None else n.ap[0]
        enc_cap = max(R2_FWD_MIN_MM, R2_FWD_END_X_MAX - x0)
        cap_drive = enc_cap - SIMPLE_COAST_MM
        if face <= BOWL_FIND_MAX_MM:                 # 2026-11-23: the stereo saw the bowl further - let it drive there
            cap_drive = max(cap_drive, min(cap_drive + REFILL_STEREO_EXTRA_MM, face - stop - STEREO_COAST_MM))
        dist = max(0.0, min(max(face0, min(face, BOWL_FIND_MAX_MM)) - stop - STEREO_COAST_MM, cap_drive))
        log("\n2. forward to the bowl, CLOSED LOOP: stereo (face %.0f, stop at %.0f) | encoders (at most %.0f mm: HOME x %.0f, the "
            "good refills ended by x %.0f, + up to %.0f where the stereo sees the bowl further) | board IMU holds the heading"
            % (face0, stop, cap_drive, x0, R2_FWD_END_X_MAX, REFILL_STEREO_EXTRA_MM))
        if dist > 5:
            moved, face_end, nfix = approach_stereo(n, face0, BOWL_LAST.get("side", 0.0), stop,
                                                    cap_mm=cap_drive, v=SIMPLE_V)
        else:
            moved, face_end, nfix = 0.0, face0, 0
        swhy = getattr(approach_stereo, "last_why", "")
        log("   moved %.0f mm (encoders), ends x ~%.0f | bowl face ~%.0f mm | %d live stereo fixes | %s"
            % (moved, x0 + moved, face_end, nfix, swhy))
    short_ok = min(40.0, max(10.0, 0.5 * dist))      # 2026-11-20 19:05: a 31 mm drive stalled at 9 and pumped air
    if dist > 5 and moved < dist - short_ok and swhy.startswith(("no progress", "time cap")):
        # DRY-PUMP GUARD (Rover 2 session review 2026-11-15): approach() stops on a stall or its time cap - a short drive
        # would put the tube down BESIDE the bowl and run the pump DRY. Never lower the arm or pump then: back out,
        # arm to rest, turn back to forward.
        log("   STOPPED SHORT: moved %.0f of %.0f mm - the tube would miss the water; NOT lowering the arm, NOT pumping"
            % (moved, dist))
        back = approach(n, max(5.0, moved - BACK_COAST_MM), back=True, v=SIMPLE_V) if moved > 5 else 0.0
        return _r2_abort_home(n, arm, h0, "stopped %.0f mm short of the bowl - did not pump (backed %.0f)" % (dist - moved, back))

    log("\n3. S4 ALL THE WAY DOWN - into the water (it stays down from here on)")
    n.stop()
    arm(SERVO_DEPLOY, "down in the water")
    time.sleep(SERVO_FULL_SETTLE_S)

    manual = os.environ.get("FPMS_REFILL_MANUAL") == "1"
    ms = R2_MANUAL_MS if manual else max(R2_MIN_PUMP_MS, R2_AUTO_MS)   # manual: no floor (operator 2026-11-17)
    log("\n4. refill %d ms + the board's ~1.05 s kick - %s" % (ms, "pressed by hand / voice (any time, full or not)" if manual
                                                              else "auto-refill (never less than %d)" % R2_MIN_PUMP_MS))
    pumped = False
    for attempt in range(1, R2_PUMP_TRIES + 1):
        # KICK-START (2026-11-15 17:50 operator: "the pump didn't even trigger" - R1ESP said ON then OFF, so the pin
        # switched but the pump stayed SILENT; Rover 2's proven fix, fw v8.8: 3 x 200 ms full-power kicks, then the run)
        for _k in range(R2_KICKS):
            pcmd.publish(String(data="REFILL %d" % R2_KICK_MS))
            time.sleep((R2_KICK_MS + R2_KICK_GAP_MS) / 1000.0)
        log("   pump kick-start: %s" % ("in R1ESP's firmware (v6), one command" if R2_KICKS == 0 else "%d x %d ms" % (R2_KICKS, R2_KICK_MS)))
        pumped = pump(n, pcmd, pstate, "REFILL", ms, "refill")
        if pumped:
            break
        if attempt < R2_PUMP_TRIES:
            log("   PUMP DID NOT TRIGGER (never confirmed ON) - trying again (%d/%d)" % (attempt + 1, R2_PUMP_TRIES))
            time.sleep(1.0)

    back_req = max(5.0, moved - BACK_COAST_MM)
    # 2026-11-20 (operator: "when docking home it ended ... too right"): every refill today ended 19-36 mm RIGHT of
    # HOME. Back out far enough that the TURN BACK leaves the scanner on HOME's x - one long move (short corrections
    # stall or overshoot); never more than BACK_EXTRA_MAX_MM beyond the approach, and never less than the approach.
    lp6 = _r2_live(n, "6 (before the back-out)") if moved > 5 else None
    _probe_log(n, PROBE.get("turn1"), "turn 1 to the water + the straight approach")
    if lp6 is not None and abs(m.wrap(lp6[2] - h_water)) <= 15.0:
        c6 = max(0.5, math.cos(math.radians(lp6[2])))
        shift6 = TURNBACK_SHIFT_SCALE * m.PIVOT_BACK * (math.cos(math.radians(h0)) - math.cos(math.radians(lp6[2])))
        need = (lp6[0] + shift6 - m.HOME_XY[0]) / c6
        extra = min(BACK_EXTRA_MAX_MM, max(0.0, need - (moved + BACK_OVER_MM)))
        log("   6: scanner %+.0f mm right of HOME's x; landing on it after the turn back needs ~%.0f mm back (the plain "
            "back-out gives ~%.0f)%s" % (lp6[0] - m.HOME_XY[0], need, moved + BACK_OVER_MM,
                                         " -> %.0f mm further" % extra if extra > 0 else ""))
        back_req += extra
    log("\n6. back %.0f mm (the approach measured %.0f)" % (back_req + BACK_COAST_MM, moved))
    back = approach(n, back_req, back=True, v=SIMPLE_V) if moved > 5 else 0.0
    log("   moved %.0f mm back" % back)
    if moved > 5 and back < 0.7 * back_req:
        log("   STOPPED: did not back off the full %.0f mm - not turning beside the tank." % moved)
        arm_to(arm, ARM_REST, "rest (abort beside the tank)")    # AUDIT #R4: never leave the tube down; no turn here
        return finish(False, "did not back off the full %.0f mm (backed %.0f) - stopped beside the tank" % (moved, back))
    # 6b. still facing the water (arena +x): put HOME's x under the rover on the LIVE pose before the turn
    for leg_try in range(1, R2_LEG_FIX_TRIES + 1):
        lp = _r2_live(n, "6b")
        if lp is None or abs(m.wrap(lp[2] - h_water)) > 15.0:
            log("   6b: no usable live pose facing the water - not correcting")
            break
        # SPIN CENTRE (2026-11-15 operator: "it went backwards too much by 100mm on docking home"): Rover 1 turns about
        # m.PIVOT_BACK (48 mm) BEHIND the scanner, so the turn back to forward moves the scanner by
        # PIVOT_BACK * (cos h0 - cos h) in x. Put the scanner where the TURN BACK will leave it on HOME's x.
        shift = TURNBACK_SHIFT_SCALE * m.PIVOT_BACK * (math.cos(math.radians(h0)) - math.cos(math.radians(lp[2])))
        dx = lp[0] + shift - m.HOME_XY[0]
        log("   6b (%d): %.0f mm %s of HOME after the turn back (scanner %+.0f, the turn moves it %+.0f)"
            % (leg_try, abs(dx), "RIGHT" if dx > 0 else "left", lp[0] - m.HOME_XY[0], shift))
        if abs(dx) < R2_LEG_FIX_MIN_MM:
            break
        if abs(dx) > R2_HOME_FIX_MAX_MM:
            log("   6b: %.0f mm is more than this leg can be off - not guessing" % abs(dx))
            break
        _r2_move(n, dx, dx > 0, "6b onto HOME's line")

    PROBE["face"] = _probe_start(n)                  # 2026-12-03 diagnostic (logs only)
    log("\n7. turn %.0f LEFT to face forward (absolute %+.1f)" % (abs(R2_TURN_DEG), h0))
    for attempt in range(1, 4):
        off = m.wrap(h0 - head_now(n))
        if abs(off) <= R2_FACE_TOL_DEG or (attempt > 1 and abs(off) <= R2_FINE_ACCEPT_DEG):
            log("   facing forward: %+.1f deg off - good" % off)
            break
        log("   attempt %d: %+.1f deg off" % (attempt, off))
        _r2_turn_to(n, h0, "face forward", tries=1)
    off = m.wrap(h0 - head_now(n))
    if abs(off) > R2_FINE_ACCEPT_DEG:
        log("   NOT facing forward after 3 attempts (%+.1f deg off) - not at HOME." % off)
        return finish(False, "refill %s, but NOT facing forward (%+.1f deg off) - not at HOME"
                      % ("done" if pumped else "pump not confirmed", off))
    # 7a. SQUARE ON THE BOARD IMU (2026-11-17 operator: "didn't end facing home properly"; 11-16: "listen to its IMU"):
    # the board's fused heading since HOME decides, up to 2 turns; then the live LiDAR pose below checks it
    for k7 in range(1, IMU_SQUARE_TRIES + 1):
        time.sleep(0.5)
        hi = imu_heading(n)
        if hi is None:
            log("   7a. no board-IMU heading (no /odom) - kept the gyro's facing")
            break
        ei = m.wrap(hi - h0)
        log("   7a. board IMU: facing %.1f = %+.1f deg from forward (the raw gyro believed %.1f, the pose says %.1f)"
            % (hi, ei, head_now(n), n.ap[2]))
        if abs(ei) <= IMU_SQUARE_TOL_DEG:
            log("       square on the board IMU")
            break
        imu_turn(n, -ei, "square on the board IMU %d" % k7)
    _unstep(n)                                       # 2026-11-20: undo a step-first before 7b closes onto HOME
    off = m.wrap(h0 - head_now(n))                   # 2026-11-20: the gyro's heading NOW (the undo twisted it 20 deg once)
    live_ok = True
    lp = _r2_live(n, "face forward")
    _probe_log(n, PROBE.get("face"), "face-forward turn")
    if lp is not None:
        d_live = m.wrap(h0 - lp[2])
        if abs(d_live) > R2_LIVE_FIX_MAX_DEG and abs(m.wrap(d_live - off)) > R2_LIVE_FIX_MAX_DEG:
            live_ok = False
            log("   live pose says %+.1f deg off forward but the gyro turn says %+.1f - the pose is wrong (> %.0f deg "
                "apart): NOT turning, NOT moving on it" % (-d_live, off, R2_LIVE_FIX_MAX_DEG))
        elif abs(d_live) > R2_FINE_ACCEPT_DEG:          # 2026-11-17: was 1.5 - corrections under ~6 deg rock it
            g, w = gyro_turn(n, d_live, "face forward (live pose)")
            log("   live pose said %+.1f deg off forward - turned %+.1f (%s)" % (-d_live, g, w))
    for fix_try in range(1, R2_HOME_FIX_TRIES + 1):
        lp = _r2_live(n, "7b") if live_ok else None
        if lp is None:
            break
        fwd = lp[1] - m.HOME_XY[1]                   # facing +90: arena +y is forward
        log("\n7b. back onto HOME (%d): %.0f mm %s of it" % (fix_try, abs(fwd), "forward" if fwd > 0 else "behind"))
        if abs(fwd) < R2_HOME_FIX_MIN_MM or (fix_try > 1 and abs(fwd) < R2_LEG_FIX_MIN_MM):
            log("   on HOME")
            break
        if abs(fwd) > R2_HOME_FIX_MAX_MM:
            log("   %.0f mm is more than a refill can slide - not guessing, staying here" % abs(fwd))
            break
        _r2_move(n, fwd, fwd > 0, "onto HOME")

    log("\n8. prime the spray line: %d ms at HOME" % PRIME_MS)
    pump(n, pcmd, pstate, "SPRAY", PRIME_MS, "prime")
    q = n.ap
    log("\nfinished at (%.0f, %.0f) hdg %.1f - %.0f mm from HOME" % (q[0], q[1], q[2],
                                                                 math.hypot(q[0] - m.HOME_XY[0], q[1] - m.HOME_XY[1])))
    if not pumped:
        return finish(False, "refill pump not confirmed on /fpms/pump/state (forward %.0f, back %.0f) - back at HOME"
                      % (moved, back))
    return finish(True, "refilled %d ms (ROVER 2's refill: turn %.0f, forward %.0f, back %.0f)"
                  % (ms, abs(R2_TURN_DEG), moved, back))


def simple_refill(n, arm, pcmd, pstate):
    """The operator's six steps, nothing else."""
    try:
        stop = float(json.load(open(CAL_F)).get("simple_stop_face_mm", SIMPLE_STOP_FACE_MM))
    except Exception:
        stop = SIMPLE_STOP_FACE_MM
    log("\nSIMPLE REFILL: stationary %+.0f turn, arm up, forward slowly, arm down, refill, back, turn back" % SIMPLE_TURN_DEG)
    arm_to(arm, ARM_REST, "rest, for the turn")
    # START HEADING (2026-11-13): a refill that starts a few degrees off forward (17:02 left it at +6.7) points the
    # 80 deg turn off the bowl. The locked pose heading at rest (pre-flight checked the lock) folds that offset into
    # the SAME single stationary turn, and the turn back ends facing forward.
    off = max(-15.0, min(15.0, m.wrap(n.ap[2] - HOME_FACE)))
    want = SIMPLE_TURN_DEG - off
    log("\n1. STATIONARY turn %.0f deg RIGHT (gyro) - %.0f + the %+.1f deg it starts off forward" % (abs(want), abs(SIMPLE_TURN_DEG), off))
    got, gwhy = gyro_turn(n, want, "turn to the water")
    log("   turned %+.1f (%s)" % (got, gwhy))
    time.sleep(0.5)
    log("\n2. arm UP - and ONE stereo measurement of the bowl before moving")
    arm(SERVO_MEASURE, "measuring height")
    time.sleep(SERVO_FULL_SETTLE_S)
    fwd, mwhy = measure_bowl(n)
    for _r in range(3):                               # 2026-11-13 17:02 just after boot: "no camera frames" -> wait, retry
        if fwd is not None or not ("no camera frames" in mwhy or "not running" in mwhy):
            break
        log("   %s - waiting for the camera, then measuring again (%d)" % (mwhy, _r + 1))
        wait_camera(n)
        time.sleep(1.0)
        fwd, mwhy = measure_bowl(n)
    log("   " + mwhy)
    face = BOWL_LAST.get("face") if fwd is not None else None
    if face is None:
        log("   NO BOWL SEEN AHEAD - not driving. Turning back.")
        arm_to(arm, ARM_REST, "rest")
        g_b, _w = gyro_turn(n, -(got + off), "turn back")
        end_at_home(n, off + got + g_b)
        return finish(False, "no bowl seen after the turn - did not drive (%s)" % mwhy[:120])
    # ONE AIM (2026-11-13 19:10: "it missed the water refill" - after the 80 deg turn the bowl centre was 153 mm RIGHT
    # of the tube's line; every refill today had it 83-153 mm right). One stationary gyro turn onto the measured
    # centre, one re-measure for the distance - no second aim (the old 3-aim loop chased different objects).
    aim = 0.0
    side = BOWL_LAST.get("side", 0.0) - TUBE_SIDE_MM          # + = the bowl is LEFT of the TUBE
    if abs(side) <= SIMPLE_AIM_MIN_MM:
        log("   the bowl centre is %.0f mm %s of the tube - no aim, the 80 deg turn is right" % (abs(side), "LEFT" if side > 0 else "RIGHT"))
    else:
        want_aim = max(-SIMPLE_AIM_MAX_DEG, min(SIMPLE_AIM_MAX_DEG, SIMPLE_AIM_GAIN * math.degrees(math.atan2(side, face))))
        log("\n2b. ONE small aim turn %+.1f deg: the bowl centre is %.0f mm %s of the TUBE's line" % (
            want_aim, abs(side), "LEFT" if side > 0 else "RIGHT"))
        aim, awhy = gyro_turn(n, want_aim, "aim at the bowl")
        log("   turned %+.1f (%s)" % (aim, awhy))
        time.sleep(0.5)
        fwd2, mwhy2 = measure_bowl(n)
        log("   after the aim: " + mwhy2)
        if fwd2 is not None:
            face = BOWL_LAST.get("face", face)
    arm(SERVO_FULL_UP, "arm up for the drive")
    dist = max(0.0, face - stop - SIMPLE_COAST_MM)
    log("\n3. forward SLOWLY (%.2f m/s) %.0f mm: the bowl face is %.0f mm ahead, stop with it at %.0f (nose %.0f mm off)"
        % (SIMPLE_V, dist, face, stop, stop - m.BODY_FRONT))
    moved = approach(n, dist, v=SIMPLE_V) if dist > 5 else 0.0
    log("   moved %.0f mm" % moved)
    log("\n4. arm DOWN into the water")
    arm(SERVO_DEPLOY, "down in the water")
    time.sleep(1.0)
    log("\n5. refill %d ms" % REFILL_MS)
    pumped = pump(n, pcmd, pstate, "REFILL", REFILL_MS, "refill")
    log("\n6. BACK %.0f mm - exactly what it drove in (the arm stays down)" % moved)
    back = 0.0
    if moved > 5:
        back = approach(n, max(5.0, moved - BACK_COAST_MM), back=True, v=SIMPLE_V)
        log("   backed %.0f mm" % back)
    log("\n6b. SQUARE the sideways position on the bowl line before turning back (it cannot be fixed after)")
    square_on_bowl_axis(n)
    p_pre = n.ap
    back_turn = -(got + aim + off)                    # ends facing forward (90): undoes the 80, the aim and the start offset
    log("\n7. STATIONARY turn back %.0f deg LEFT (the same turn, mirrored, ending facing forward)" % abs(back_turn))
    got2, gwhy2 = gyro_turn(n, back_turn, "turn back")
    log("   turned %+.1f (%s)" % (got2, gwhy2))
    time.sleep(1.0)
    p_post = n.ap
    log("   the turn back moved the pose %+.0f mm x, %+.0f mm y (learn the slide from these)" % (p_post[0] - p_pre[0], p_post[1] - p_pre[1]))
    end_at_home(n, off + got + aim + got2)
    log("\n8. prime the spray line: %d ms" % PRIME_MS)
    pump(n, pcmd, pstate, "SPRAY", PRIME_MS, "prime")
    if not pumped:
        return finish(False, "refill pump not confirmed on /fpms/pump/state (turned %+.0f, forward %.0f, back %.0f)" % (got, moved, back))
    return finish(True, "refilled %d ms (SIMPLE: turned %+.0f, forward %.0f, back %.0f, turned back %+.0f)"
                  % (REFILL_MS, got, moved, back, got2))


STALL_RETRY_TRIES = 2            # 2026-11-20 19:03: a turn stuck on the fixed duty finishes on the board's spin


def _strong_by(n, meas, deg, label):
    """m3_pursuit.StrongTurnR1.by(), but a turn that stalls (NOT TURNING: the fixed duty-70 correction stood still - all
    four wheels SLEEPING at 11.0 V, 2026-11-20 19:03 and twice on 11-16) is FINISHED ON THE BOARD'S SPIN, which holds its
    own wheel speed, instead of giving up. Refill only; the mission module's settings are put back. -> (ok, got, why)"""
    ok, got, why = m.StrongTurnR1(n, meas, log=log).by(deg, label)
    for k in range(1, STALL_RETRY_TRIES + 1):
        rem = deg - got
        if ok or "NOT TURNING" not in why or abs(rem) <= R2_TURN_TOL_DEG:
            break
        v = getattr(n, "volt", None)
        log("   STUCK on the fixed duty %d (battery %s): finishing the last %+.1f deg on the BOARD'S SPIN %d (%d/%d)"
            % (m.ST_PWM_DUTY_FINE, "%.1f V" % v if v else "?", rem, m.ST_SPIN_SPEED, k, STALL_RETRY_TRIES))
        old = (m.ST_PWM_FINE_DEG, m.ST_ONE_SHOT_DEG)
        try:
            m.ST_PWM_FINE_DEG = 0.0                      # every size on the board's spin (its own speed loop)
            m.ST_ONE_SHOT_DEG = 0.0                      # no micro turns: they stalled the same way
            ok, got2, why = m.StrongTurnR1(n, meas, log=log).by(rem, "%s (board spin %d)" % (label, k))
        finally:
            m.ST_PWM_FINE_DEG, m.ST_ONE_SHOT_DEG = old
        got += got2
        why = "%s (finished on the board's spin)" % why
        ok = ok or abs(deg - got) <= R2_TURN_TOL_DEG
    return ok, got, why


def gyro_turn(n, deg, label=""):
    """Turn deg (+ = LEFT) in place: ROVER 2's StrongTurn bursts (m3_pursuit.StrongTurnR1), measured on the RAW gyro
    standing still after each burst. Returns (degrees turned, why)."""
    if abs(deg) < 0.5:
        return 0.0, "nothing to do"
    n.stop()
    bias = gyro_bias()
    t_ref = time.time()

    y0 = _fused(n)

    def meas():
        now = time.time()
        g = None
        if GYRO["s"] and now - GYRO["s"][-1][0] <= 0.5:
            g = gyro_since(t_ref, now) - bias * (now - t_ref)
        if y0 is not None:                                    # 2026-11-17: CLOSED ON THE BOARD IMU
            y = _fused(n)
            if y is not None:
                f = m.wrap(y - y0)
                if not (g is not None and abs(g) > 3.0 and f * g < 0):   # backwards board IMU -> the raw gyro
                    return f
        return g
    ok, got, why = _strong_by(n, meas, deg, label)    # 2026-11-20: a stalled turn finishes on the board's spin
    log("  %s turn %+.1f deg%s: turned %+.1f (%s)" % ("board-IMU" if y0 is not None else "gyro", deg,
                                                       (" (" + label + ")") if label else "", got, why))
    return got, why


IMU_HOME = {"f": None, "h": None}     # the board's fused yaw + the heading, taken ON HOME at the start of the refill
IMU_SQUARE_TOL_DEG, IMU_SQUARE_TRIES = 5.0, 0   # 2026-11-18 audit B: OFF - step 7 squares on the board IMU already (head_now);
                                                # 7a's other anchor disagreed by ~5 deg and its 'fix' left 18:59's refill 7 off


def imu_heading(n):
    """THE BOARD IMU's heading (operator 2026-11-16 "it needs to listen to its IMU"; 11-17 "didn't end facing home
    properly"): the start heading + the board's fused yaw (/odom ~20 Hz, fused on the board) since. The raw /imu/data_raw
    (10 Hz, integrated here) under-counts fast pivots - the board spin turns at up to 82 deg/s."""
    y = n.fused_yaw() if hasattr(n, "fused_yaw") else None
    if IMU_HOME["f"] is None or y is None:
        return None
    return m.wrap(IMU_HOME["h"] + m.wrap(y - IMU_HOME["f"]))


def imu_turn(n, deg, label=""):
    """Turn deg (+ = LEFT), CLOSED ON THE BOARD IMU (fused yaw); the raw gyro if there is no /odom."""
    y0 = n.fused_yaw() if hasattr(n, "fused_yaw") else None
    if y0 is None:
        return gyro_turn(n, deg, label + " (no board IMU - raw gyro)")
    n.stop()

    def meas():
        y = n.fused_yaw()
        return None if y is None else m.wrap(y - y0)
    ok, got, why = _strong_by(n, meas, deg, label)    # 2026-11-20: a stalled turn finishes on the board's spin
    log("  board-IMU turn %+.1f deg%s: turned %+.1f (%s)" % (deg, (" (" + label + ")") if label else "", got, why))
    return got, why


def _fused(n=None):
    nn = n if n is not None else _N[0]
    try:
        return nn.fused_yaw() if (IMU_TURNS and nn is not None and hasattr(nn, "fused_yaw")) else None
    except Exception:
        return None


def head_anchor(h, fix=True):
    HEAD.update(h0=h, t0=time.time(), fix=fix, f0=_fused())


def head_now(n=None):
    """THE HEADING TO BELIEVE (2026-11-05 19:28): the last accepted LiDAR heading + the raw gyro since. The pose node
    carries the BOARD's heading through a pivot, and in the refill's turn at HOME that ran BACKWARDS (+94 for a real
    -89) - the pose came out 180 deg wrong and never re-locked, and the abort turned the wrong way on it."""
    if HEAD["h0"] is None:
        return n.ap[2] if n is not None else 0.0
    now = time.time()
    raw = m.wrap(HEAD["h0"] + gyro_since(HEAD["t0"], now) - HEAD["bias"] * (now - HEAD["t0"]))
    y = _fused(n)
    if HEAD.get("f0") is not None and y is not None:          # 2026-11-17: the BOARD IMU since the anchor
        imu = m.wrap(HEAD["h0"] + m.wrap(y - HEAD["f0"]))
        d_raw, d_imu = m.wrap(raw - HEAD["h0"]), m.wrap(imu - HEAD["h0"])
        if not (abs(d_raw) > 3.0 and d_raw * d_imu < 0):     # the board IMU running BACKWARDS (11-05) -> the raw gyro
            return imu
    return raw


def pose_trusted(n):
    return HEAD["fix"] and n.lock_bad(getattr(m, "FOREST_START_MIN", m.SCORE_MIN), True) is None   # FOREST 2026-11-06 (was 0.45)


def wait_fix(n, label, h_before=None, turned=None):
    """After a turn: stand still until the LiDAR pose accepts a fresh fix (pivots pause the fixes). Returns the
    heading to believe: the pose's if a fix landed, else the gyro's (h_before + turned) when given."""
    n.stop()
    p0, t0 = n.ap, time.time()

    def accepted():
        return getattr(n, "score_t", 0.0) > t0 + 0.5 and (getattr(n, "score", None) or 0.0) >= m.SCORE_MIN
    while time.time() - t0 < FIX_WAIT_S and not accepted():
        time.sleep(0.1)
    if accepted():
        t1 = time.time()
        while time.time() - t1 < m.TURN_CATCHUP_S:
            time.sleep(0.1)
        p1 = n.ap
        hg = head_now(n)
        log("    pose caught up %.0f mm / %+.1f deg in %.1f s (%s)"
            % (math.hypot(p1[0] - p0[0], p1[1] - p0[1]), m.wrap(p1[2] - p0[2]), time.time() - t0, label))
        d = m.wrap(p1[2] - hg)
        if abs(d) > HEAD_LIDAR_MAX_DEG:
            log("    LiDAR heading %.1f is %.0f deg from the gyro's %.1f - a FALSE lock, ignored; believing the gyro"
                % (p1[2], d, hg))
            HEAD["fix"] = False
            return hg, False
        if abs(d) > 8.0:
            log("    NOTE: the LiDAR heading %.1f and the gyro's %.1f differ by %.1f deg - believing the LiDAR" % (p1[2], hg, d))
        head_anchor(p1[2], True)
        return p1[2], True
    h = head_now(n)
    HEAD["fix"] = False
    log("    NO ACCEPTED LiDAR FIX in %.0f s (score %s) - believing the GYRO's heading %.1f (%s)"
        % (FIX_WAIT_S, ("%.2f" % n.score) if getattr(n, "score", None) is not None else "none", h, label))
    return h, False


def wait_camera(n):
    """The depth camera dropped out (USB, in the pivots): wait for its frames, else restart its service. Hz."""
    t = time.time()
    hz = camera_depth_hz(n, 2.0)
    while hz < 1.0 and time.time() - t < CAMERA_WAIT_S:
        hz = camera_depth_hz(n, 2.0)
    if hz < 1.0:
        # NEVER restart fpms-camera-rover1 on a running rover: stopping the Orbbec driver CRASHED THE KERNEL (2026-11-16)
        log("   the camera is still not streaming - NOT restarting its service (that crashed the kernel); going on without it")
    log("   camera: %.1f Hz" % hz)
    return hz


def turn_abs(n, heading, label, aim=TURN_AIM_DEG):
    """Turn to an absolute heading on the gyro, checked on the LiDAR after every try. Returns (ok, err) with
    err = facing - heading (the old convention); ok = within TURN_TOL_DEG. Two real wrong-way / stalled tries = stop."""
    h_est = head_now(n)                  # NOT n.ap[2]: after a pivot without a LiDAR fix the pose can be 180 deg off
    err = m.wrap(h_est - heading)
    bad = 0
    for k in range(1, TURN_TRIES + 1):
        if abs(err) <= aim:
            return True, err
        got, why = gyro_turn(n, -err, label)
        if not why.startswith("done") and not why.startswith("time cap"):
            bad += 1
        h_est, fixed = wait_fix(n, label)
        err = m.wrap(h_est - heading)
        log("   %s try %d: facing %.1f, %+.1f deg off" % (label, k, h_est, err))
        if bad >= 2:
            log("   %s: STOPPING the turns - %s twice. The rover is not turning as commanded (battery low? arm or a "
                "wheel dragging?)" % (label, why.split(" (")[0]))
            break
    return abs(err) <= aim or abs(err) <= TURN_TOL_DEG, err


def sweep_min_x(x, y, h, h_to=90.0):
    """The left-most x any body corner reaches turning in place from heading h to h_to about the spin centre
    (m3_pursuit.PIVOT_BACK behind the scanner). Conservative: ignores the slide, which carries it RIGHT."""
    hr = math.radians(h)
    cx, cy = x - m.PIVOT_BACK * math.cos(hr), y - m.PIVOT_BACK * math.sin(hr)
    lo = 1e9
    n_ = max(2, int(abs(m.wrap(h_to - h)) / 2.0) + 1)
    for i in range(n_ + 1):
        th = math.radians(h + m.wrap(h_to - h) * i / n_)
        for f, l in ((m.BODY_FRONT, m.sf.ROVER_HALF), (m.BODY_FRONT, -m.sf.ROVER_HALF),
                     (-m.BODY_BACK, m.sf.ROVER_HALF), (-m.BODY_BACK, -m.sf.ROVER_HALF)):
            fr = f + m.PIVOT_BACK
            lo = min(lo, cx + fr * math.cos(th) - l * math.sin(th))
    return lo


def corner_min_x(x, y, h):
    """The left-most body corner standing at (x, y) facing h."""
    hr = math.radians(h)
    return min(x + f * math.cos(hr) - l * math.sin(hr)
               for f in (m.BODY_FRONT, -m.BODY_BACK) for l in (m.sf.ROVER_HALF, -m.sf.ROVER_HALF))


def back_out_limit(p, want):
    """The longest back-out (<= want) after which neither the rover standing there nor its turn home reaches
    further left than the PROVEN 11-04 20:31 back-out end / turn home did."""
    hr = math.radians(p[2])
    d = want
    while d > 0:
        e = d + BACK_COAST_MM
        x, y = p[0] - e * math.cos(hr), p[1] - e * math.sin(hr)
        if corner_min_x(x, y, p[2]) >= CORNER_X_MIN and sweep_min_x(x, y, p[2]) >= SWEEP_X_MIN:
            return d
        d -= 10.0
    return 0.0


def arm_to(arm, a, label, settle=ARM_SETTLE_S):
    arm(a, label)
    time.sleep(settle)


def reverse_hold(n, hold_deg, y_stop, cap_mm):
    """Reverse STRAIGHT at RET_V holding heading hold_deg on the gyro, until the pose is at y_stop (+ the coast) or
    cap_mm is driven; stops for anything in the body corridor behind the tail (m3_pursuit's guard). (moved, why)."""
    x0, y0, h0 = n.ap
    bias = gyro_bias()
    t0 = time.time()

    def odo():
        op = getattr(n, "op", None)
        return op if (op is not None and time.time() - getattr(n, "op_t", 0.0) < 0.3) else None
    o0 = odo()

    def moved():
        o = odo()
        if o0 is not None and o is not None:
            return math.hypot(o[0] - o0[0], o[1] - o0[1])
        return math.hypot(n.ap[0] - x0, n.ap[1] - y0)
    why, last, run = "time cap", None, 0
    tcap = cap_mm / (RET_V * 1000.0) + 4.0
    while time.time() - t0 < tcap:
        if n.ap[1] <= y_stop + RET_COAST_MM:
            why = "at HOME's line"
            break
        if moved() >= cap_mm:
            why = "drove the planned %.0f mm" % cap_mm
            break
        sc = n.sc
        st = getattr(getattr(sc, "header", None), "stamp", None)
        if sc is not None and st != last:
            last = st
            ok, cwhy = m._corridor_clear(n, False, 100.0)
            run = 0 if ok else run + 1
            if run >= m.sf.GUARD_SCANS:
                why = "STOP: %s" % cwhy
                break
        now = time.time()
        h = h0 + gyro_since(t0, now) - bias * (now - t0)
        w = max(-RET_HOLD_W_MAX, min(RET_HOLD_W_MAX, RET_HOLD_K * m.wrap(hold_deg - h)))
        tw = Twist()
        tw.linear.x = -RET_V
        tw.angular.z = w
        n.pub.publish(tw)
        time.sleep(m.CMD_DT)
    n.stop()
    time.sleep(m.TURN_SETTLE_S)
    return moved(), why


def home_fine(n, label):
    """Heading to within HOME_FINE_TOL_DEG of HOME_FACE with small gyro turns, each checked on the LiDAR."""
    for k in range(3):
        err = m.wrap(m.HOME_FACE - head_now(n))
        if abs(err) <= HOME_FINE_TOL_DEG:
            return
        got, why = gyro_turn(n, err, "%s %d" % (label, k + 1))
        wait_fix(n, label)
        if not why.startswith("done"):
            return


def straight_home(n, why_txt):
    """THE RETURN (2026-11-05): facing ~forward AWAY from HOME, come back STRAIGHT - angled at most RET_ANGLE_MAX_DEG
    to take up the sideways error - stop short of HOME, then square up with small turns and close in along the
    heading (m3_pursuit.home_correct). Never a pivot beside the wall / back boundary, never a diagonal pursuit."""
    log("\n%s: straight back onto HOME" % why_txt)
    h, fixed = wait_fix(n, "before the return")
    bad = n.lock_bad(getattr(m, "FOREST_START_MIN", m.SCORE_MIN), True) or (None if fixed else "the LiDAR has not re-locked since the turns")
    p = n.ap
    dx, dy = p[0] - m.HOME_XY[0], p[1] - m.HOME_XY[1]
    log("   at (%.0f, %.0f) hdg %.1f: %+.0f mm right, %+.0f mm ahead of HOME" % (p[0], p[1], p[2], dx, dy))
    if bad:
        log("   NOT driving the return: %s - stopped here, put it on HOME" % bad)
        return False, "pose not trusted for the return: %s" % bad
    if abs(m.wrap(p[2] - m.HOME_FACE)) > 15.0:
        ok, e = turn_abs(n, m.HOME_FACE, "face forward for the return", aim=FACE_AIM_DEG)
        p = n.ap
        dx, dy = p[0] - m.HOME_XY[0], p[1] - m.HOME_XY[1]
        if abs(m.wrap(p[2] - m.HOME_FACE)) > 15.0:
            log("   NOT driving the return: still facing %.1f" % p[2])
            return False, "could not face forward for the return (%.1f deg)" % p[2]
    if dy > RET_DY_MAX_MM or abs(dx) > RET_DX_MAX_MM or dy < -60.0:
        log("   NOT driving the return: %+.0f / %+.0f mm is not where a refill leaves it - stopped here" % (dx, dy))
        return False, "%.0f mm right / %.0f mm ahead of HOME - not a refill's slide, not driven" % (dx, dy)
    run = dy - RET_STOP_SHORT_MM
    if run > RET_COAST_MM + 20.0:
        ang = math.degrees(math.atan2(dx, run)) if run >= RET_ANGLE_MIN_RUN_MM else 0.0
        ang = max(-RET_ANGLE_MAX_DEG, min(RET_ANGLE_MAX_DEG, ang))
        hold = m.HOME_FACE - ang                      # nose a little RIGHT to back a little LEFT (and vice versa)
        e = m.wrap(hold - p[2])
        if abs(e) > 1.0:
            got, why = gyro_turn(n, e, "aim the return %+.1f deg" % -ang)
            wait_fix(n, "aim the return", p[2], got)
        cap = run / max(0.5, math.cos(math.radians(ang))) + 30.0
        log("   reversing straight, heading held at %.1f (%+.1f deg to take up %+.0f mm sideways), to %.0f mm short of "
            "HOME (%.0f mm)" % (hold, -ang, dx, RET_STOP_SHORT_MM, cap))
        got_mm, why = reverse_hold(n, hold, m.HOME_XY[1] + RET_STOP_SHORT_MM, cap)
        log("   reversed %.0f mm (%s)" % (got_mm, why))
        wait_fix(n, "after the return")
    home_fine(n, "square up at HOME")
    m.home_correct(n)
    home_fine(n, "square up at HOME (fine)")
    p = n.ap
    log("  HOME: final pose (%.0f, %.0f) hdg %.1f = %+.0f mm x, %+.0f mm y, %+.1f deg from HOME (186, 245, 90)"
        % (p[0], p[1], p[2], p[0] - m.HOME_XY[0], p[1] - m.HOME_XY[1], m.wrap(p[2] - m.HOME_FACE)))
    m.report_home(n, p)
    return True, ""


def back_onto_home(n, obs, why, arm=None):
    """Any abort: arm to rest, face forward, then the straight return."""
    if arm is not None:
        arm_to(arm, ARM_REST, "rest - before turning")
    if abs(m.wrap(head_now(n) - HOME_FACE)) > FACE_AIM_DEG:
        turn_abs(n, HOME_FACE, "back to forward", aim=FACE_AIM_DEG)
    return straight_home(n, why)


def main():
    global SWEEP_X_MIN, CORNER_X_MIN, WATER_TURN
    SWEEP_X_MIN, CORNER_X_MIN = _proven_sweep()
    # SITE (2026-11-09): a WATER target in ~/.fpms_zones.json sets the turn (the bowl's bearing from HOME); an OPEN site
    # (no carpet) has no carpet wall to keep the turn home away from
    try:
        _z = json.load(open(os.path.expanduser("~/.fpms_zones.json")))
        _site = _z.get("_site") if isinstance(_z.get("_site"), dict) else {}
        if isinstance(_z.get("WATER"), list) and _site:
            b = math.degrees(math.atan2(_z["WATER"][1] - m.HOME_XY[1], _z["WATER"][0] - m.HOME_XY[0]))
            WATER_TURN = m.wrap(b - HOME_FACE)
            log("SITE %s: the bowl is at (%.0f, %.0f) - turn %+.0f deg to it" % (_site.get("name", "?"), _z["WATER"][0], _z["WATER"][1], WATER_TURN))
        if _site and _site.get("bounds") is None:
            SWEEP_X_MIN, CORNER_X_MIN = -1e9, -1e9
        if _site.get("start_lock_min") is not None:
            m.FOREST_START_MIN = max(0.25, min(0.6, float(_site["start_lock_min"])))
    except Exception as e:
        log("site: %s - using the carpet refill" % e)
    # CALIBRATION (2026-11-12, operator: "I'll turn it to face the bowl, then you calibrate it"): the turn to the bowl
    # measured from the heading the operator set by hand; used whenever no site WATER target sets it
    try:
        _c = json.load(open(CAL_F))
        # SIMPLE 2026-11-12 (operator): the turn is exactly 90 RIGHT - the calibrated -92.7 is kept on file only
        log("calibration on file (turn %+.1f, bowl %s mm) - SIMPLE mode turns exactly -90" % (float(_c["turn_deg"]), _c.get("bowl_forward_mm")))
    except FileNotFoundError:
        pass
    except Exception as e:
        log("refill calibration unreadable (%s) - using %+.0f deg" % (e, WATER_TURN))
    go = "--go" in sys.argv
    calibrate = "--calibrate" in sys.argv
    from_facing = "--from-facing" in sys.argv or calibrate
    NEAR["on"] = "--near-home" in sys.argv and not from_facing   # 2026-12-03 operator "skip the stop at HOME"
    rclpy.init()
    n = m.Pursuit()
    _N[0] = n                                        # 2026-11-17: the board IMU for head_now / head_anchor
    servo = n.create_publisher(Int32, SERVO_TOPIC, 10)
    pcmd = n.create_publisher(String, "/fpms/pump/cmd", 10)
    pstate = []
    n.create_subscription(String, "/fpms/pump/state", lambda msg: pstate.append(msg.data), 20)
    n.create_subscription(Imu, m.GYRO_TOPIC, _on_gyro, 50)
    n.create_subscription(Float32, "/voltage", _on_volt, 10)
    arm_set = []

    def arm(a, label):
        for _ in range(2):
            servo.publish(Int32(data=a))
            time.sleep(0.1)
        arm_set.append(a)
        log("   arm S4 -> %d (%s)" % (a, label))

    try:
        log("=" * 70)
        log("  ROVER 1 WATER REFILL - Rover 2's sequence, mirrored%s" % ("" if go else "   (PRE-FLIGHT ONLY)"))
        log("=" * 70)
        warns = []                                    # 2026-12-03: (key, short name, text) - sensors NOT working: go without
        if not n.wait():
            # 2026-12-03 operator: a sensor that is not working never stops the refill (was: "no pose or scan feed")
            if n.ap is None:
                n.ap = (m.HOME_XY[0], m.HOME_XY[1], HOME_FACE)
                warns.append(("pose", "pose", "no /pose feed in 10 s - taken as ON HOME, facing forward (Cortex refills "
                                              "only from HOME)" + (" - --near-home: the ARRIVAL HEADING IS NOT KNOWN, the "
                                              "turn to the water is taken from 90" if NEAR["on"] else "")))
            if getattr(n, "sc", None) is None:
                warns.append(("lidar", "LiDAR", "no LiDAR scan in 10 s - no wall check, no pose corrections"))
            for _k, _s, _t in warns:
                DOWN[_k] = True
        t = time.time()
        while (servo.get_subscription_count() == 0 or pcmd.get_subscription_count() == 0) and time.time() - t < 4:
            time.sleep(0.1)
        if go and servo.get_subscription_count() > 0:
            # 2026-11-17 operator: "it took 12 seconds for water refill to start" - the arm's 1 s move to rest runs
            # beside the pre-flight now (rest is the safe height; nothing else moves until the pre-flight passes)
            arm(ARM_REST, "rest, for the turn - sent now, it settles during the pre-flight")
            ARM_EARLY[0] = time.time()
        checks = []
        # 2026-12-03: the pose lock FIRST - it decides whether the on-HOME check below can be believed
        bad = n.lock_bad(getattr(m, "FOREST_START_MIN", m.SCORE_MIN), True)   # FOREST 2026-11-06: 0.33 (was 0.45)
        t = time.time()
        while bad and not DOWN["pose"] and time.time() - t < max(6.0, getattr(m, "START_WAIT_S", 6.0)):
            # the score topic has multi-second gaps; drive_path waits the same way before refusing
            time.sleep(0.2)
            bad = n.lock_bad(getattr(m, "FOREST_START_MIN", m.SCORE_MIN), True)   # FOREST 2026-11-06: 0.33 (was 0.45)
        lock_ok = bad is None and not DOWN["pose"]
        if calibrate:
            # facing the bowl by hand: the turn IS what we measure - only the position must be HOME
            ok_home, home_txt = at_home(n, face=n.ap[2])
        else:
            ok_home, home_txt = at_home(n, face=(HOME_FACE + WATER_TURN) if from_facing else None, any_heading=NEAR["on"])
        home_line = "on HOME %s%s" % (home_txt, " (facing the bowl)" if from_facing else "")
        if lock_ok or ok_home:
            checks.append((ok_home, home_line))       # a WORKING pose lock that says "not on HOME" still stops it
        elif not DOWN["pose"]:
            warns.append(("pose", "pose lock", "%s - NOT believed, the pose lock is not working (%s): going on as ON HOME"
                          % (home_line, bad)))
        if lock_ok:
            checks.append((True, "pose lock ok, score %.2f" % n.score))
        elif not DOWN["pose"]:
            warns.append(("pose", "pose lock", "pose lock %s - no pose corrections, the turns run on the IMU" % bad))
        checks.append((servo.get_subscription_count() > 0, "arm servo topic %s has the driver listening" % SERVO_TOPIC))
        checks.append((pcmd.get_subscription_count() > 0, "pump bridge listening on /fpms/pump/cmd"))
        _cam = {}
        _ct = threading.Thread(target=lambda: _cam.__setitem__("hz", camera_depth_hz(n, 1.2)), daemon=True)   # 11-17: 3 -> 1.2 s
        _ct.start()                                   # beside the 2 s obstacle survey below
        obs, nsc = n.obstacles(seconds=1.0)          # 1 s (was 2): the turn needs 60 mm and has ~560; starts sooner
        _ct.join(4.0)
        hz = _cam.get("hz", 0.0)
        if hz < 1.0:
            # NEVER restart fpms-camera-rover1 here (kernel crash 2026-11-16). 2026-12-03: one more 2 s look (the stats
            # topic can miss a short window), then NOT streaming = a WARN: the refill runs BLIND to the bowl's coordinate
            hz = camera_depth_hz(n, 2.0)
        if hz >= 1.0:
            checks.append((True, "depth camera streaming (%.1f Hz)" % hz))
        else:
            warns.append(("camera", "depth camera", "depth camera NOT streaming (%.1f Hz) - BLIND to the bowl's coordinate "
                                                    "on the encoders" % hz))
        o = m._obs_np(obs or [])
        h0 = n.ap[2]
        hw = HOME_FACE + WATER_TURN
        if NEAR["on"]:
            hw = m.wrap(HOME_FACE + REFILL_TURN_TRUE_DEG)   # 2026-12-03 --near-home: the turn r2_refill will really make
        lidar_dead = DOWN["lidar"] or getattr(n, "sc", None) is None
        air = m.pivot_air((n.ap[0], n.ap[1]), h0, o, hw)
        need = min(m.turn_air_needed(h0, hw), REFILL_PIVOT_AIR)  # 2026-11-26: the refill tolerates REFILL_PIVOT_AIR
        step_txt, step_ok = "", False
        if air < need and not lidar_dead:
            # 2026-11-20 STEP FIRST: r2_refill steps straight ahead before the turn - pass when a step clears it
            for d in REFILL_STEP_MM[1:]:
                st = (n.ap[0] + d * math.cos(math.radians(h0)), n.ap[1] + d * math.sin(math.radians(h0)))
                c = m.seg_clearance((n.ap[0], n.ap[1]), st, obs or [])
                if c is not None and c < REFILL_STEP_CLEAR:
                    step_txt = " - a %.0f mm step's corridor clears only %.0f mm" % (d, c)
                    break
                a2 = m.pivot_air(st, h0, o, hw)
                if a2 >= need:
                    step_ok = True
                    step_txt = " from here; after a %.0f mm step first it keeps %.0f mm - the refill steps first" % (d, a2)
                    break
        # 2026-12-02 (operator: "It announced it was going but didn't go"): the survey above drops thin returns - the left
        # booth WALL - so it said "528 mm clear" while the refill's own raw-scan check (step_for_turn) then refused. The
        # pre-flight now runs THAT check too: READY means the refill really turns.
        _sd, _swhy = step_for_turn(n, hw) if not lidar_dead else (None, "no LiDAR scan")
        if lidar_dead or (_sd is None and _swhy.startswith("no LiDAR scan")):
            # 2026-12-03: the LiDAR is not working - nothing to check the turn against; it turns in place, unchecked
            warns.append(("lidar", "LiDAR", "%s - the turn to the water is NOT checked for walls (turns in place)" % _swhy))
        else:
            checks.append((air >= need or step_ok, "the %+.0f deg turn to the water sweeps %.0f mm clear (needs %.0f)%s"
                           % (m.wrap(hw - h0) if NEAR["on"] else WATER_TURN, air, need, step_txt)))
            checks.append((_sd is not None, "the refill's own wall check (every LiDAR return): %s" % _swhy))
        g_ok, g_txt = gyro_live(1.0, lookback=True)   # the samples from the survey (1 s)
        t_g = time.time()                             # 2026-11-17 17:23: a fresh process hears the gyro only ~1.5-2 s in (DDS
        while not g_ok and time.time() - t_g < 5.0:   # discovery) - "0 samples in 1 s" failed a refill AFTER it was announced
            time.sleep(0.5)
            g_ok, g_txt = gyro_live(1.0, lookback=True)
        if g_ok:
            checks.append((True, "raw gyro live for the turns (%s)" % g_txt))
        elif _fused(n) is not None:
            # 2026-12-03: every refill turn closes on the board IMU (/odom) first anyway - the raw gyro is its backup
            warns.append(("gyro", "raw gyro", "raw gyro NOT live (%s) - the turns run on the board IMU (/odom)" % g_txt))
        else:
            checks.append((False, "NO heading sensor for the turns: the raw gyro is not live (%s) AND the board IMU "
                                  "(/odom) is silent" % g_txt))
        t = time.time()
        while VOLT["v"] is None and time.time() - t < 3.0:
            time.sleep(0.1)
        vb = VOLT["v"]
        if vb is not None:
            checks.append((vb >= BATTERY_MIN_V, "battery %.2f V (needs %.1f for the 90 deg turns - charge it)"
                           % (vb, BATTERY_MIN_V)))
        else:
            warns.append((None, "battery reading", "battery: no /voltage reading - going on without it"))
        if calibrate:
            checks = [c for c in checks if "sweeps" not in c[1]]          # no turn is driven when calibrating
        for c, txt in checks:
            log("  %s %s" % ("PASS" if c else "FAIL", txt))
        for _k, _s, _t in warns:
            log("  WARN %s" % _t)
            if _k:
                DOWN[_k] = True
            if _s not in DOWN_TXT:
                DOWN_TXT.append(_s)
        if warns and all(c for c, _ in checks):
            log("  -> %d sensor(s) NOT working (%s) - the refill GOES without them (operator 2026-12-03)"
                % (len(DOWN_TXT), ", ".join(DOWN_TXT)))
        if not all(c for c, _ in checks):
            return finish(False, "pre-flight: " + "; ".join(txt for c, txt in checks if not c))
        if calibrate:
            h = n.ap[2]
            turn = m.wrap(h - HOME_FACE)
            log("\nCALIBRATE: Rover 1 faces %.1f deg = a %+.1f deg turn from HOME's %.0f (operator turned it by hand)"
                % (h, turn, HOME_FACE))
            arm(SERVO_MEASURE, "measuring height")
            time.sleep(SERVO_FULL_SETTLE_S)
            fwd, mwhy = measure_bowl(n)
            log("   %s" % mwhy)
            side = BOWL_LAST.get("side") if fwd is not None else None
            cal = {"turn_deg": round(turn, 1), "heading_deg": round(h, 1), "bowl_forward_mm": None if fwd is None else round(fwd),
                   "bowl_side_mm": None if side is None else round(side), "pose": [round(n.ap[0]), round(n.ap[1])],
                   "measured": time.strftime("%Y-%m-%d %H:%M"), "note": mwhy}
            if fwd is None:
                arm_to(arm, ARM_REST, "rest")
                return finish(False, "calibration: no believable bowl in view - %s" % mwhy)
            try:
                if os.path.exists(CAL_F):
                    shutil.copy2(CAL_F, CAL_F + ".before-" + time.strftime("%Y%m%d-%H%M%S"))
            except Exception:
                pass
            json.dump(cal, open(CAL_F, "w"), indent=1)
            arm_to(arm, ARM_REST, "rest")
            return finish(True, "CALIBRATED: turn %+.1f deg, bowl %d mm ahead, centre %+d mm off the axis - saved %s"
                          % (turn, cal["bowl_forward_mm"], cal["bowl_side_mm"] or 0, CAL_F))
        if not go:
            log("\n  (pre-flight only - nothing moved. --go to refill)")
            return finish(True, "pre-flight passed - nothing moved")

        if os.environ.get("FPMS_ANNOUNCED"):
            pass                                      # Cortex already said it the moment the refill started
        else:
          try:
            import socket as _sk
            _u = _sk.socket(_sk.AF_INET, _sk.SOCK_DGRAM)
            _u.sendto(b"refill_go_en", ("127.0.0.1", 8796))
            _u.sendto(b"queue refill_go_es", ("127.0.0.1", 8796))
            log("ANNOUNCE: \"My pumps are empty, I'm going to water refill\" (+ Spanish)")
          except Exception as e:
            log("announce failed: %s" % e)
        HEAD["bias"] = gyro_bias()
        head_anchor(n.ap[2], not DOWN["pose"])        # on HOME, the pose is trusted (pre-flight) - unless its lock is not working (12-03)
        if R2PORT:
            return r2_refill(n, arm, pcmd, pstate)
        if SIMPLE6:
            return simple_refill(n, arm, pcmd, pstate)
        log("\n0. arm to rest (%d) before turning - a previous refill may have left it DOWN (0) on the carpet" % ARM_REST)
        arm_to(arm, ARM_REST, "rest, for the turn")

        log("\n1. turn 90 RIGHT to the water (absolute %.0f deg), closed on the gyro" % hw)
        ok1, e1 = turn_abs(n, hw, "turn to the water")
        if not ok1:
            log("   ABORTING before the water: the turn ended more than %.0f deg off - the camera may not see the bowl." % TURN_TOL_DEG)
            back_onto_home(n, obs, "ABORTED", arm)
            return finish(False, "the turn to the water ended %+.1f deg off (needs %.1f)" % (e1, TURN_TOL_DEG))

        log("\n1b. arm up to %d (the operator's driving height) to MEASURE" % SERVO_MEASURE)
        arm(SERVO_MEASURE, "driving height, measuring from here")
        time.sleep(SERVO_FULL_SETTLE_S)

        log("\n2. measure the bowl with the depth camera, and AIM at its centre")
        fwd, mwhy, side = None, "", None
        for k in range(1, BOWL_AIM_TRIES + 1):
            fwd, mwhy = measure_bowl(n)
            for _r in range(2):                       # 2026-11-05 19:28: the camera dropped off USB in the turn
                if fwd is not None or not ("no camera frames" in mwhy or "not running" in mwhy):
                    break
                log("   %s - waiting for the camera (it drops off USB in the pivots)" % mwhy)
                wait_camera(n)
                fwd, mwhy = measure_bowl(n)
            log("   %s" % mwhy)
            if fwd is None:
                break
            side, face = BOWL_LAST["side"], BOWL_LAST["face"]
            if abs(side) <= BOWL_SIDE_TOL_MM:
                log("   the bowl centre is %+.0f mm off the axis - aimed" % side)
                break
            if k == BOWL_AIM_TRIES:
                break
            ang = math.degrees(math.atan2(side, face))
            log("   AIM %d: the bowl centre is %+.0f mm %s -> turn %+.1f deg onto it" % (k, side, "left" if side > 0 else "right", ang))
            got, gwhy = gyro_turn(n, ang, "aim at the bowl")
            wait_fix(n, "aim at the bowl")
        if fwd is not None and side is not None and abs(side) > BOWL_SIDE_MAX_MM:
            log("   note: the bowl centre is %+.0f mm off the axis - SIMPLE mode carries on (operator 2026-11-12)" % side)
        arm(SERVO_FULL_UP, "the operator's driving height")
        time.sleep(1.0)
        if fwd is None:
            try:
                fwd = float(json.load(open(CAL_F))["bowl_forward_mm"]) + APPROACH_EXTRA_MM
                log("   no bowl straight ahead (%s) - using the CALIBRATED distance: forward %.0f mm" % (mwhy, fwd))
            except Exception:
                log("   ABORTING: no believable bowl and no calibration - turning back to face forward, nothing else moved")
                back_onto_home(n, obs, "ABORTED", arm)
                return finish(False, "camera: " + mwhy)

        stop_face = STOP_FACE_MM
        try:
            stop_face = float(json.load(open(CAL_F)).get("stop_face_mm", STOP_FACE_MM))
        except Exception:
            pass
        face0 = BOWL_LAST.get("face")
        if face0 is None:
            face0 = fwd + m.BODY_FRONT + NOSE_GAP_MM - APPROACH_EXTRA_MM   # the calibrated distance (no bowl seen)
        log("\n2b. forward CLOSED ON THE STEREO DEPTH: bowl face %.0f -> stop at %.0f mm (nose %.0f mm off the bowl)"
            % (face0, stop_face, stop_face - m.BODY_FRONT))
        moved, face_end, nfix = approach_stereo(n, face0, BOWL_LAST.get("side", 0.0), stop_face)
        if face_end > stop_face + 60.0:   # 19:14: judged on the +100 target, aborted AT the bowl
            # NEVER PUMP AWAY FROM THE BOWL (2026-11-04 17:47: the old "something within 130 mm of the nose = the
            # bowl" shortcut pumped 2 s DRY at HOME - the something was the raised arm). Rover 2: "did not reach".
            log("   ABORTING: did not reach the water - NOT pumping. Backing out and facing forward.")
            if moved > 5:
                want, got = moved + BACK_EXTRA_MM, 0.0
                for _k in range(3):
                    got += n.back_off(want - got)
                    if got >= want - 40.0:
                        break
                    time.sleep(2.0)
                if got < moved - 40.0:
                    arm_to(arm, ARM_REST, "rest")
                    log("   STOPPED: backed off only %.0f of %.0f mm - not turning beside the bowl" % (got, want))
                    return finish(False, "aborted and could not back away from the bowl (%.0f of %.0f mm)" % (got, want))
            back_onto_home(n, obs, "ABORTED", arm)
            return finish(False, "drove %.0f of %.0f mm to the water - not pumped" % (moved, fwd))

        log("\n3. arm ALL THE WAY DOWN - into the water (it stays down from here on, as on Rover 2)")
        n.stop()
        arm(SERVO_DEPLOY, "down in the water")
        time.sleep(SERVO_FULL_SETTLE_S)

        log("\n4. refill %d ms" % REFILL_MS)
        pumped = pump(n, pcmd, pstate, "REFILL", REFILL_MS, "refill")

        log("\n5. the arm STAYS DOWN (operator 2026-11-12 20:20: it stays at its place after it goes down at the lake)")

        back = moved
        log("\n6. back %.0f mm - EXACTLY what the wheels drove in (SIMPLE: mirror the way in, gyro heading held; 11-12 19:25 "
            "the pose-based back-out was 362 for a 236 approach and drove it out of bounds)" % back)
        got = 0.0
        for k in range(1, 4):
            g = approach(n, max(5.0, back - got - (BACK_COAST_MM if k == 1 else 0.0)), back=True)
            got += g
            log("   back-out try %d: %.0f mm (total %.0f of %.0f)" % (k, g, got, back))
            if got >= back - 15.0:
                break
            time.sleep(1.5)
        if got < back - 40.0:
            log("   STOPPED: did not back off the full %.0f mm - not turning beside the bowl." % back)
            return finish(False, "backed off only %.0f of %.0f mm from the bowl" % (got, back))


        log("\n7. turn 90 LEFT to face forward (absolute %.0f deg), closed on the gyro" % HOME_FACE)
        ok7, e7 = turn_abs(n, HOME_FACE, "face forward", aim=FACE_AIM_DEG)
        if not ok7:
            log("   NOT facing forward after %d tries (%+.1f deg off)" % (TURN_TRIES, e7))

        # SIMPLE: no pose-driven "onto HOME" leg - the mirror IS the return (19:25 it reversed 85 mm on a wrong pose)
        p = n.ap
        d_home = math.hypot(p[0] - m.HOME_XY[0], p[1] - m.HOME_XY[1])
        log("\n7b. back where it turned (mirror). The pose says (%.0f, %.0f) hdg %.1f - %.0f mm from HOME" % (p[0], p[1], p[2], d_home))
        if 25.0 < d_home <= HOME_FIX_MAX_MM and pose_trusted(n):
            log("   locked pose, %.0f mm off: a short straight onto HOME" % d_home)
            straight_home(n, "RETURN (short)")
        elif d_home > HOME_FIX_MAX_MM:
            log("   %.0f mm is more than %.0f - NOT driving on the pose (it glitches near the bowl); left at the mirror point"
                % (d_home, HOME_FIX_MAX_MM))

        if not pumped:
            log("\nREFILL NOT CONFIRMED by the pump bridge - back at HOME. Look at the tank.")
            return finish(False, "refill pump not confirmed on /fpms/pump/state - back at HOME")

        log("\n8. prime the spray line: %d ms at HOME" % PRIME_MS)
        pump(n, pcmd, pstate, "SPRAY", PRIME_MS, "prime")
        ok_h, txt_h = at_home(n)
        return finish(True, "refilled %d ms (forward %.0f, back %.0f), primed %d ms - now %s"
                      % (REFILL_MS, moved, got, PRIME_MS, txt_h))
    except Exception as e:
        log("ERROR: %s" % e)
        return finish(False, "refill error: %s" % e)
    finally:
        try:
            n.stop()                         # wheels zeroed; the arm is left at rest (ARM_REST) by the sequence
        except Exception:
            pass
        # 2026-11-28 operator "water refill failed": the refill COMPLETED (ok:true) but destroy_node()/rclpy.shutdown()
        # threw a C++ "terminate called without an active exception" at exit - a non-zero abort that Cortex read as a
        # failure. os._exit below skips the crashing rclpy teardown (the result is already printed), exiting cleanly.


if __name__ == "__main__":
    _rc = main()
    os._exit(_rc if isinstance(_rc, int) else 0)
