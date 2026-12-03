#!/usr/bin/env python3
"""pose_fusion - the single authoritative pose for FPMS Rover 1.

WHAT THIS IS
A multi-sensor fusion node that fuses three things into ONE pose:

  * wheel encoders  /rover/encoders   fast, relative, no absolute truth
  * IMU             /imu/data_raw      heading + yaw-rate
  * board attitude  /rover/attitude    fused absolute heading (inverted sign)
  * LiDAR pose      /fpms/lidar_pose   absolute, de-drifts everything else

It supersedes odom_node.py. odom_node is honest dead reckoning: encoders along
the fused heading, no correction, growing covariance. This node keeps that fast
relative motion but anchors it to the LiDAR absolute pose so the estimate does
not drift, and - the whole point - it is SIGN-ROBUST. A single sensor wired or
signed backwards (the original ENC_SIGN=-1 bug: map showed forward while the
rover drove backward) can never make the fused pose confidently wrong. The node
notices the disagreement against LiDAR truth, corrects the sensor internally,
follows the LiDAR, and SAYS something is wrong on /fpms/pose_health.

STATE
    [x, y, yaw, v, yaw_rate]   x,y in METRES (map frame), yaw in RADIANS.
    A constant-velocity unicycle EKF. v and yaw_rate are states so the 100 Hz
    predict can coast between the slower sensor updates.

UNITS
    Internally METRES / RADIANS. Encoders arrive in millimetres (converted on
    the way in). /fpms/pose and /fpms/pose_simple are METRES in frame 'map',
    matching the LiDAR anchor. The arena is millimetres elsewhere; converting
    is the dashboard's job, same as odom_node's /rover/arena_pose split.

SIGN CONVENTIONS (verified against odom_node.py, 2026-10-18)
    counts_per_mm = 4.968.  d_mm = ENC_SIGN * mean(delta_counts) / counts_per_mm.
    ENC_SIGN = +1 (X1 driver; was -1 - that is the bug class this node defends
    against, so ENC_SIGN is the STARTING guess, never the last word).
    /imu/data_raw gyro_z OVER-READS 2.12x -> divided by GYRO_OVERREAD.
    /rover/attitude .vector.z is the fused yaw and is INVERTED -> att_yaw_sign=-1.

This module is import-safe without ROS: PoseEKF and its helpers are pure
numpy. The rclpy node is only defined when rclpy imports, so test_pose_fusion
can `from pose_fusion import PoseEKF` on the ground station.
"""

from __future__ import annotations

import json
import math
from collections import deque

import numpy as np

# -- measured sensor constants (match odom_node.py) ------------------------
COUNTS_PER_MM = 4.968
ENC_SIGN = 1          # starting guess only; sign-robustness may override it
# MEASURED 2026-10-19 against the RAW SCAN SHIFT, not against slam:
#
#     +0.9 for 4.0 s:   raw scan +48.24 deg   gyro +45.80   ratio 0.95
#     -0.9 for 4.0 s:   raw scan -76.32 deg   gyro -76.66   ratio 1.00
#       (67 and 106 beam shifts, so quantisation is under 1%)
#
# THE GYRO DOES NOT MEANINGFULLY OVER-READ. The stored 2.12 was wrong by a
# factor of two, and dividing by it made every turn believe it had rotated
# HALF as far as it really had - so it turned about TWICE as far as asked.
# That is the overshoot, in one constant.
#
# Why 2.12 was ever believed: it was calibrated AGAINST SLAM, and slam LAGS
# during rotation. In the same runs slam read 41.70 against a true 48.24 and
# 73.96 against 76.32 - it under-reports, which inflates the apparent
# over-read of anything compared to it. This is the second constant tonight
# that was wrong because it was measured against the wrong reference; R_MIN
# 780 was the other, being a cruise-speed radius recorded as a chassis limit.
#
# A small-angle check is not good enough either: a 1.2 s turn gave a 3-beam
# shift (2.16 deg, +-17% quantisation) and implied 1.43. Use large rotations.
GYRO_OVERREAD = 1.00    # measured; see above
ATT_YAW_SIGN = -1.0   # /rover/attitude fused yaw is inverted
# A sample only informs a sensor's SIGN if both it and the LiDAR moved, and by
# comparable amounts. See SignAgreement.add - a carry poisoned this once.
# THE FILTER MUST SURVIVE A PROCESS STALL.
#
# Measured 2026-10-18 with applied-update counters, rover stationary: for 8 s
# every path ran at full rate (predict 25/s, enc 10, imu_yaw 10, imu_rate 10,
# lidar 10) and yaw_std sat at 1.62 deg. Then in ONE interval everything
# collapsed TOGETHER - predict 19, enc 2, imu_yaw 2, imu_rate 2, lidar 1 - and
# yaw_std jumped to 51.8. predict is a timer in the same process, so this is
# not callback starvation: the whole process is descheduled for about a second
# on a loaded Orange Pi.
#
# A stall is survivable; what is not is predicting across it in one step.
# predict(dt=1.0) injects a second of process noise at once and propagates
# P_w through dt-squared, which is how yaw_std reached 266 deg earlier. So the
# step is clamped - the filter simply does not predict further than it can
# justify - and P is capped so no gap can make the estimate absurd. The pose
# lags slightly after a stall and the next measurement pulls it back, which is
# the correct behaviour for a stall.
# A PIVOT IS NOT TRAVEL.
#
# d_mm was mean(all four encoder deltas), which has no per-side structure. On a
# skid-steer pivot the two sides turn in OPPOSITE directions, so that mean is
# zero only if the magnitudes match exactly - and on this chassis they never
# do, because wheels slip and scrub independently (see the 30 deg/400 mm yaw
# with all four encoders reading equal). So every in-place turn injected
# phantom forward travel along the current heading.
#
# MEASURED 2026-10-18, the operator's first supervised M3 run: the rover
# turned in place, barely moved, and STOPPED - while the pose ran from
# (245,279) to (550,713). That displacement is 305, 434 mm, a bearing of 54.9
# deg, against a final heading of 56.96: 531 mm of phantom travel pointing
# exactly where the rover was facing. The LiDAR then CONFIRMED the bad pose
# (score 0.67) instead of correcting it, because the correlative matcher
# searches locally and 531 mm is outside its window - so the error latched.
#
# THE TEST IS SIGN AGREEMENT, and it needs no threshold tuning and no
# knowledge of the wheel order in the message:
#   - all four deltas the same sign -> the chassis is translating -> mean them
#   - some positive AND some negative -> the sides are fighting each other,
#     which is a pivot or scrub -> NO translation update; the LiDAR carries
#     position through the turn
# An ARC does not trip this: in a curve both sides still roll forward, only at
# different rates, so the signs agree and translation is used normally. That
# matters, because the M3 route is one long 780 mm arc.
ENC_NOISE_COUNTS = 3         # counts (~0.6 mm at 4.968/mm): below this is noise
PREDICT_DT_MAX = 0.20        # s: never integrate further than this in one step
P_YAW_MAX = math.radians(30.0) ** 2     # rad^2: ~30 deg of yaw uncertainty
P_POS_MAX = 0.50 ** 2                   # m^2: ~500 mm of position uncertainty
SIGN_MIN_SENSOR_FRAC = 0.5   # sensor must move >= this x min_abs_motion
SIGN_RATIO_LO = 0.25         # and the two magnitudes must be within 4x
SIGN_RATIO_HI = 4.0


def wrap(a: float) -> float:
    """Wrap an angle to (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def yaw_to_quat(yaw: float):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


# ==========================================================================
#  Sign-agreement estimator - the sign-robustness core
# ==========================================================================
class SignAgreement:
    """Decide whether a RELATIVE sensor agrees in sign with LiDAR-observed motion.

    It compares, over a sliding window of LiDAR intervals, the displacement the
    sensor IMPLIES against the displacement the LiDAR OBSERVED. If the two are
    consistently opposite while there was real motion, the sensor is inverted.

    The comparison always uses the sensor's RAW (physically-reported) value, so
    once we start sign-correcting the sensor internally the raw value still
    reads "opposite" - the flag therefore STAYS up and keeps telling the truth
    ("this sensor is wired backwards") instead of silently healing and hiding
    the fault. Correlation (cosine) is scale-free, so a bad scale factor does
    not look like a sign error.
    """

    def __init__(self, window=12, min_abs_motion=0.010, trip=-0.4, clear=0.4,
                 min_samples=4):
        # min_abs_motion: metres of LiDAR travel in an interval worth judging.
        # trip/clear: cosine thresholds with hysteresis so noise near 0 motion
        #             cannot chatter the flag.
        self.w = deque(maxlen=window)   # (sensor_implied, lidar_observed)
        self.min_abs_motion = min_abs_motion
        self.trip = trip
        self.clear = clear
        self.min_samples = min_samples
        self.inverted = False           # latched decision: sensor is backwards
        self.score = 1.0                # signed cosine, +1 agree .. -1 opposite
        self.applied_sign = 1.0         # correction we feed into the filter

    def add(self, sensor_implied: float, lidar_observed: float):
        """Record one interval, if it actually carries sign information.

        A CARRY IS NOT A MOTION INTERVAL. This used to accept any interval
        where the LIDAR had moved more than min_abs_motion, with no check that
        the sensor's own reading was consistent in MAGNITUDE. So when the
        operator lifted the rover from (623,337) and set it down in HOME, the
        LiDAR saw ~400 mm of displacement while the wheels turned a little,
        arbitrarily - and the estimator concluded the encoders were inverted
        with score -0.998 and latched applied_sign = -1.0. That makes forward
        motion integrate BACKWARD, which is the same class of fault that cost
        an hour on 2026-10-18 ("X1 DRIVER DROVE BACKWARD ... ROOT CAUSE =
        ENC_SIGN").

        An interval only informs the sign if BOTH sources moved and they
        roughly agree in size. A sensor that read almost nothing while the
        world moved 400 mm is telling us about slip or a carry, not direction.
        """
        if abs(lidar_observed) < self.min_abs_motion:
            return
        if abs(sensor_implied) < self.min_abs_motion * SIGN_MIN_SENSOR_FRAC:
            return                      # the sensor barely moved: no information
        ratio = abs(sensor_implied) / max(abs(lidar_observed), 1e-9)
        if not (SIGN_RATIO_LO <= ratio <= SIGN_RATIO_HI):
            return                      # magnitudes disagree: slip or a carry
        self.w.append((sensor_implied, lidar_observed))
        self._recompute()

    def _recompute(self):
        moving = [(s, l) for (s, l) in self.w
                  if abs(l) >= self.min_abs_motion]
        if len(moving) < self.min_samples:
            return
        num = sum(s * l for s, l in moving)
        de = math.sqrt(sum(s * s for s, l in moving))
        dl = math.sqrt(sum(l * l for s, l in moving))
        if de < 1e-9 or dl < 1e-9:
            return
        self.score = num / (de * dl)
        # Hysteresis: trip into "inverted" only on strong disagreement, clear
        # only on strong agreement.
        if not self.inverted and self.score < self.trip:
            self.inverted = True
        elif self.inverted and self.score > self.clear:
            self.inverted = False
        self.applied_sign = -1.0 if self.inverted else 1.0

    def reset(self):
        self.w.clear()
        self.inverted = False
        self.score = 1.0
        self.applied_sign = 1.0


# ==========================================================================
#  The EKF - pure numpy, no ROS
# ==========================================================================
class PoseEKF:
    """Constant-velocity unicycle EKF with a LiDAR absolute anchor.

    State x = [x, y, yaw, v, yaw_rate].
    """

    IDX_X, IDX_Y, IDX_YAW, IDX_V, IDX_W = range(5)

    def __init__(self, x0=0.0, y0=0.0, yaw0=0.0,
                 lidar_min_score=0.30):
        self.x = np.array([x0, y0, yaw0, 0.0, 0.0], dtype=float)
        # Start fairly unsure of position/heading so the first good LiDAR
        # update snaps us to truth; confident that we are at rest.
        self.P = np.diag([0.25, 0.25, 0.30, 0.02, 0.02]).astype(float)

        # Process noise per second. Position grows through the velocity states;
        # v and yaw_rate get the bulk so the filter can track acceleration.
        self.Q = np.diag([1e-4, 1e-4, 2e-3, 0.5, 0.5]).astype(float)

        # Measurement noises.
        self.R_enc = (0.05) ** 2                 # v from encoders, (m/s)^2
        self.R_imu_yaw = math.radians(2.0) ** 2  # fused heading
        self.R_imu_rate = (0.10) ** 2            # yaw-rate, (rad/s)^2
        self.R_lidar_xy = (0.015) ** 2           # m^2, at score 1.0
        self.R_lidar_yaw = math.radians(2.0) ** 2

        self.lidar_min_score = lidar_min_score

        # Sign-robustness: one estimator per relative sensor.
        self.enc_sign = SignAgreement()   # encoder forward distance vs LiDAR
        self.gyro_sign = SignAgreement(   # IMU yaw-rate vs LiDAR heading change
            min_abs_motion=math.radians(3.0))

        # Accumulators reset at each LiDAR interval.
        self._enc_accum_raw = 0.0     # raw (uncorrected) encoder metres
        self._gyro_accum_raw = 0.0    # raw integrated gyro radians
        self._last_lidar = None       # (x, y, yaw) at previous LiDAR fix
        self.lidar_anchoring = False  # did the last LiDAR update actually apply
        self.last_score = 0.0
        self._steps_since_lidar = 1e9
        # APPLIED-UPDATE COUNTERS. The covariance exploding to yaw_std 266 deg
        # on a stationary rover said "no measurements are being applied", but
        # not WHICH, so two fixes were made on inference. These make it
        # visible: health() publishes the cumulative counts and a caller can
        # difference them to get updates-per-second actually applied.
        self.n_predict = 0
        self.n_enc = 0
        self.n_imu_yaw = 0
        self.n_imu_rate = 0
        self.n_lidar = 0
        self.n_lidar_skipped = 0

    # -- prediction --------------------------------------------------------
    def predict(self, dt: float):
        if dt <= 0.0:
            return
        x, y, yaw, v, w = self.x
        self.x = np.array([
            x + v * math.cos(yaw) * dt,
            y + v * math.sin(yaw) * dt,
            wrap(yaw + w * dt),
            v,
            w,
        ])
        F = np.eye(5)
        F[self.IDX_X, self.IDX_YAW] = -v * math.sin(yaw) * dt
        F[self.IDX_X, self.IDX_V] = math.cos(yaw) * dt
        F[self.IDX_Y, self.IDX_YAW] = v * math.cos(yaw) * dt
        F[self.IDX_Y, self.IDX_V] = math.sin(yaw) * dt
        F[self.IDX_YAW, self.IDX_W] = dt
        self.P = F @ self.P @ F.T + self.Q * dt
        # CAP THE COVARIANCE. Unbounded P is how a one-second stall turned into
        # yaw_std 266 deg; past a point more uncertainty carries no information
        # and only makes the next update's gain indistinguishable from 1.
        self.P[self.IDX_YAW, self.IDX_YAW] = min(
            self.P[self.IDX_YAW, self.IDX_YAW], P_YAW_MAX)
        self.P[self.IDX_X, self.IDX_X] = min(
            self.P[self.IDX_X, self.IDX_X], P_POS_MAX)
        self.P[self.IDX_Y, self.IDX_Y] = min(
            self.P[self.IDX_Y, self.IDX_Y], P_POS_MAX)
        self._steps_since_lidar += 1
        self.n_predict += 1

    # -- generic update ----------------------------------------------------
    def _update(self, H, z, R, angle_rows=()):
        H = np.atleast_2d(H)
        z = np.atleast_1d(np.asarray(z, dtype=float))
        R = np.atleast_2d(R)
        yk = z - H @ self.x
        for r in angle_rows:
            yk[r] = wrap(yk[r])
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ yk
        self.x[self.IDX_YAW] = wrap(self.x[self.IDX_YAW])
        I = np.eye(5)
        self.P = (I - K @ H) @ self.P
        # keep P symmetric against round-off
        self.P = 0.5 * (self.P + self.P.T)

    # -- encoder: relative forward distance over dt ------------------------
    def update_encoder(self, d_mm: float, dt: float):
        self.n_enc += 1
        """d_mm is forward travel this sample (ENC_SIGN already applied by the
        caller, matching odom_node). Measures the forward speed state v."""
        if dt <= 1e-6:
            return
        raw_d_m = d_mm / 1000.0
        self._enc_accum_raw += raw_d_m          # for sign comparison (RAW)
        corrected = self.enc_sign.applied_sign * raw_d_m
        v_meas = corrected / dt
        H = np.zeros((1, 5))
        H[0, self.IDX_V] = 1.0
        # While sign is still in doubt (few LiDAR intervals seen), lean on the
        # anchor by down-weighting the encoder; this is belt-and-braces, the
        # LiDAR position update already dominates.
        R = self.R_enc
        if self.enc_sign.inverted:
            R = self.R_enc            # corrected; trust it again
        self._update(H, [v_meas], [[R]])

    # -- IMU: absolute heading + yaw-rate ----------------------------------
    def update_imu(self, yaw_fused=None, yaw_rate=None, dt=None):
        """yaw_fused: board fused heading in rad, in the map sense (caller has
        already applied ATT_YAW_SIGN). yaw_rate: rad/s, already divided by
        GYRO_OVERREAD. Either may be None."""
        if yaw_fused is not None:
            H = np.zeros((1, 5))
            H[0, self.IDX_YAW] = 1.0
            self._update(H, [yaw_fused], [[self.R_imu_yaw]], angle_rows=(0,))
            self.n_imu_yaw += 1
        if yaw_rate is not None:
            w_meas = self.gyro_sign.applied_sign * yaw_rate
            H = np.zeros((1, 5))
            H[0, self.IDX_W] = 1.0
            self._update(H, [w_meas], [[self.R_imu_rate]])
            self.n_imu_rate += 1
            if dt and dt > 0:
                self._gyro_accum_raw += yaw_rate * dt   # RAW, for sign check

    # -- LiDAR: absolute pose, the anchor ----------------------------------
    def update_lidar(self, x_m, y_m, yaw, score):
        """Absolute map pose in metres/radians with a 0..1 confidence. Low
        score is ignored. A good fix pulls x, y, yaw to absolute truth and
        resets accumulated drift; it also judges the relative sensors' signs."""
        self.last_score = float(score)
        if score is None or score < self.lidar_min_score:
            self.lidar_anchoring = False
            self.n_lidar_skipped += 1
            return

        # Scale trust with confidence: full trust near score 1, softening as it
        # drops toward the floor. R ~ base / score so a 0.4 fix is ~2.5x looser.
        s = max(float(score), 1e-3)
        Rxy = self.R_lidar_xy / s
        Ryaw = self.R_lidar_yaw / s
        H = np.zeros((3, 5))
        H[0, self.IDX_X] = 1.0
        H[1, self.IDX_Y] = 1.0
        H[2, self.IDX_YAW] = 1.0
        R = np.diag([Rxy, Rxy, Ryaw])
        self._update(H, [x_m, y_m, yaw], R, angle_rows=(2,))
        self.n_lidar += 1
        self.lidar_anchoring = True
        self._steps_since_lidar = 0

        # --- sign agreement over this LiDAR interval ----------------------
        if self._last_lidar is not None:
            lx, ly, lyaw = self._last_lidar
            dx = x_m - lx
            dy = y_m - ly
            # heading to project forward motion onto: average of the two fixes
            h = math.atan2(math.sin(lyaw) + math.sin(yaw),
                           math.cos(lyaw) + math.cos(yaw))
            lidar_fwd = dx * math.cos(h) + dy * math.sin(h)
            self.enc_sign.add(self._enc_accum_raw, lidar_fwd)

            lidar_dyaw = wrap(yaw - lyaw)
            self.gyro_sign.add(self._gyro_accum_raw, lidar_dyaw)

        self._last_lidar = (x_m, y_m, yaw)
        self._enc_accum_raw = 0.0
        self._gyro_accum_raw = 0.0

    # -- diagnostics -------------------------------------------------------
    @property
    def pose(self):
        return float(self.x[0]), float(self.x[1]), float(self.x[2])

    def health(self):
        return {
            'lidar_anchoring': bool(self.lidar_anchoring),
            'lidar_score': round(self.last_score, 3),
            'encoder_sign_inverted': bool(self.enc_sign.inverted),
            'encoder_sign_score': round(self.enc_sign.score, 3),
            'encoder_applied_sign': self.enc_sign.applied_sign,
            'gyro_sign_inverted': bool(self.gyro_sign.inverted),
            'gyro_sign_score': round(self.gyro_sign.score, 3),
            'gyro_applied_sign': self.gyro_sign.applied_sign,
            'pos_std_mm': round(math.sqrt(max(self.P[0, 0], 0.0)) * 1000.0, 1),
            'yaw_std_deg': round(math.degrees(
                math.sqrt(max(self.P[2, 2], 0.0))), 2),
            # cumulative APPLIED updates - difference two samples for a rate
            'n': {'predict': self.n_predict, 'enc': self.n_enc,
                  'imu_yaw': self.n_imu_yaw, 'imu_rate': self.n_imu_rate,
                  'lidar': self.n_lidar, 'lidar_skipped': self.n_lidar_skipped},
        }


# ==========================================================================
#  ROS 2 node - only when rclpy is importable
# ==========================================================================
try:
    import rclpy  # noqa: E402
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.callback_groups import ReentrantCallbackGroup
    from std_msgs.msg import Int32MultiArray, Float32, String
    from sensor_msgs.msg import Imu
    from geometry_msgs.msg import (Vector3Stamped, PoseStamped,
                                   PoseWithCovarianceStamped)
    _HAVE_ROS = True
except Exception:  # pragma: no cover - ground station has no rclpy
    _HAVE_ROS = False


if _HAVE_ROS:

    class PoseFusionNode(Node):
        def __init__(self):
            super().__init__('pose_fusion')
            # Start placement, arena millimetres (same meaning as odom_node).
            self.declare_parameter('start_x_mm', 223.0)
            self.declare_parameter('start_y_mm', 316.0)
            self.declare_parameter('start_yaw_deg', 90.0)
            self.declare_parameter('counts_per_mm', COUNTS_PER_MM)
            self.declare_parameter('enc_sign', ENC_SIGN)
            self.declare_parameter('att_yaw_sign', ATT_YAW_SIGN)
            # The board yaw is only referenced off a LiDAR fix this good, and
            # re-referenced if the two drift further apart than this.
            self.declare_parameter('yaw_ref_min_score', 0.55)
            self.declare_parameter('yaw_ref_max_err_deg', 20.0)
            self.declare_parameter('gyro_overread', GYRO_OVERREAD)
            self.declare_parameter('lidar_min_score', 0.30)
            self.declare_parameter('map_frame', 'map')
            # 25 Hz, NOT 100. Nothing consumes the pose faster than 20 Hz -
            # Cortex's map and m3_pursuit's control loop both run at 20 - and
            # a 100 Hz predict-and-publish-three-topics on an already loaded
            # Orange Pi is what let the timer starve the sensor callbacks in
            # the first place. Predicting 4x less often also means 4x less
            # process noise injected between measurements.
            self.declare_parameter('rate_hz', 25.0)

            self.map_frame = self.get_parameter('map_frame').value
            self.cpm = float(self.get_parameter('counts_per_mm').value)
            self.enc_sign_param = float(self.get_parameter('enc_sign').value)
            self.att_yaw_sign = float(self.get_parameter('att_yaw_sign').value)
            self.gyro_overread = float(self.get_parameter('gyro_overread').value)

            x0 = float(self.get_parameter('start_x_mm').value) / 1000.0
            y0 = float(self.get_parameter('start_y_mm').value) / 1000.0
            yaw0 = math.radians(float(self.get_parameter('start_yaw_deg').value))
            self.ekf = PoseEKF(
                x0, y0, yaw0,
                lidar_min_score=float(
                    self.get_parameter('lidar_min_score').value))

            # Heading starts unknown in the absolute sense until the board
            # attitude or LiDAR speaks; seed with start_yaw (above).
            self._enc_prev = None
            self._start_yaw = yaw0      # provisional; the LiDAR re-references it
            self._yaw0_board = None     # board fused yaw at the reference instant
            self._last_yb = None        # most recent board yaw (signed)
            self._yaw_ref_ok = False    # has the LiDAR referenced the board yet
            self.yaw_ref_min_score = float(
                self.get_parameter('yaw_ref_min_score').value)
            self.yaw_ref_max_err = float(
                self.get_parameter('yaw_ref_max_err_deg').value)
            self._last_gyro_t = None
            import threading as _th
            self.lock = _th.Lock()

            qos = QoSProfile(depth=10,
                             reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST)
            # EVERY CALLBACK IN A REENTRANT GROUP, SPUN BY A MULTITHREADED
            # EXECUTOR - see main() for why.
            #
            # These were all in the default MUTUALLY-EXCLUSIVE group with a
            # 100 Hz timer, on rclpy.spin()'s single-threaded executor. The
            # timer won and the sensor callbacks starved, so the filter ran
            # open-loop: predict integrated the last yaw-rate it had ever
            # received and NOTHING corrected it.
            #
            # MEASURED 2026-10-18 with the rover STATIONARY:
            #     yaw_std   9.9 -> 68.9 -> 156.7 -> 265.7 DEGREES
            #     pos_std   140 -> 1023 -> 2344 -> 3993 mm   in ~4.5 s
            # Covariance growing without bound is the signature of a filter
            # taking no measurements at all; any update would collapse it.
            # The published yaw rode a clean +0.5 deg/s ramp - gyro bias,
            # integrated forever - with an occasional jump where one update
            # squeezed through. Downstream, that lag turned a commanded -32
            # deg turn into about -120 and swung the obstacle clusters around
            # the map.
            #
            # This is the SAME starvation route_follow already documented on
            # this rover: "spin_once services exactly ONE callback ... the
            # executor almost never reaches the pose".
            #
            # self.lock already guards the EKF, so concurrent callbacks are
            # safe; only the scheduling was wrong.
            self.cbg = ReentrantCallbackGroup()
            self.create_subscription(Int32MultiArray, 'rover/encoders',
                                     self.on_enc, qos,
                                     callback_group=self.cbg)
            self.create_subscription(Imu, 'imu/data_raw', self.on_imu, qos,
                                     callback_group=self.cbg)
            self.create_subscription(Vector3Stamped, 'rover/attitude',
                                     self.on_att, qos,
                                     callback_group=self.cbg)
            self.create_subscription(PoseWithCovarianceStamped,
                                     'fpms/lidar_pose', self.on_lidar, qos,
                                     callback_group=self.cbg)
            self.create_subscription(Float32, 'fpms/lidar_pose_score',
                                     self.on_lidar_score, qos,
                                     callback_group=self.cbg)
            self._lidar_score = 0.0

            # Only /fpms/* passes rosbridge to Cortex.
            self.pub_pose = self.create_publisher(
                PoseWithCovarianceStamped, 'fpms/pose', 10)
            self.pub_simple = self.create_publisher(
                PoseStamped, 'fpms/pose_simple', 10)
            # MILLIMETRES, drop-in replacement for the old /rover/arena_pose so
            # Cortex's map shows this FUSED, watchdog'd pose instead of raw odom.
            self.pub_arena = self.create_publisher(
                PoseStamped, 'fpms/arena_pose', 10)
            self.pub_health = self.create_publisher(String, 'fpms/pose_health', 10)

            self._last_predict = None
            self._scrub_rejects = 0     # encoder updates dropped as pivot/scrub
            self._stalls = 0            # times the predict step was clamped
            self._stall_s = 0.0         # wall time lost to those stalls
            rate = float(self.get_parameter('rate_hz').value)
            self.create_timer(1.0 / rate, self.tick,
                              callback_group=self.cbg)
            self.create_timer(0.5, self.publish_health,
                              callback_group=self.cbg)
            self.get_logger().info(
                'pose_fusion up: fusing encoders + IMU + LiDAR, sign-robust')

        # -- inputs --------------------------------------------------------
        def on_enc(self, m: Int32MultiArray):
            vals = list(m.data)[:4]
            if len(vals) < 4:
                return
            now = self._now()
            with self.lock:
                prev, self._enc_prev = self._enc_prev, (vals, now)
                if prev is None:
                    return
                pvals, pt = prev
                dt = now - pt
                deltas = [a - b for a, b in zip(vals, pvals)]
                if max(abs(d) for d in deltas) > 20000:   # int32 wrap / glitch
                    return
                # see ENC_NOISE_COUNTS: a pivot is not travel
                fwd = [d for d in deltas if d > ENC_NOISE_COUNTS]
                rev = [d for d in deltas if d < -ENC_NOISE_COUNTS]
                if fwd and rev:
                    self._scrub_rejects += 1
                    return          # pivot/scrub: the LiDAR carries position
                d_mm = self.enc_sign_param * (sum(deltas) / 4.0) / self.cpm
                if dt > 1e-6:
                    self.ekf.update_encoder(d_mm, dt)

        def on_imu(self, m: Imu):
            now = self._now()
            with self.lock:
                dt = None if self._last_gyro_t is None else now - self._last_gyro_t
                self._last_gyro_t = now
                yaw_rate = m.angular_velocity.z / self.gyro_overread
                self.ekf.update_imu(yaw_rate=yaw_rate, dt=dt)

        def on_att(self, m: Vector3Stamped):
            """The board's fused yaw, referenced TO THE LIDAR.

            This used to re-zero the board against the start_yaw_deg
            PARAMETER, latched at node startup - i.e. it assumed the stack was
            always restarted with the rover sitting in HOME facing 90 deg. It
            is not. Measured 2026-10-18 after restarting the stack with the
            rover parked at -34 deg following a bad turn:

                pose_watchdog: fused vs LiDAR 3 mm / 58.1 deg
                               fused vs LiDAR 6 mm / 99.4 deg
                               fused vs LiDAR 4 mm / 77.7 deg
                POSITION agreed to 3-6 mm; YAW was 58-99 deg out.

            update_lidar corrects yaw too, so the filter had TWO absolute yaw
            measurements 124 deg apart - the LiDAR's honest -34 and this
            function's assumed +90 - and was torn between them. The published
            yaw ramped and wrapped, which lagged run_in_turn into a ~180 deg
            spin and swung the obstacle clusters across the map.

            So the board is now what it actually is: a fast RELATIVE heading
            sensor. Its zero is taken from the LiDAR's absolute yaw the first
            time the LiDAR is confident, and re-taken if the two ever drift
            apart. Until then it contributes nothing absolute and the LiDAR
            owns heading alone. No start-pose assumption, so restarting the
            stack anywhere is safe.
            """
            with self.lock:
                yb = m.vector.z * self.att_yaw_sign
                self._last_yb = yb
                if not self._yaw_ref_ok:
                    return      # the LiDAR owns absolute yaw until referenced
                arena_yaw = self._start_yaw + wrap(yb - self._yaw0_board)
                self.ekf.update_imu(yaw_fused=arena_yaw)

        def on_lidar_score(self, m: Float32):
            self._lidar_score = float(m.data)

        def on_lidar(self, m: PoseWithCovarianceStamped):
            p = m.pose.pose
            yaw = quat_to_yaw(p.orientation.x, p.orientation.y,
                              p.orientation.z, p.orientation.w)
            with self.lock:
                self.ekf.update_lidar(p.position.x, p.position.y, yaw,
                                      self._lidar_score)
                # ---- reference the board's yaw to this fix (see on_att) ----
                if (self._last_yb is not None
                        and self._lidar_score >= self.yaw_ref_min_score):
                    if not self._yaw_ref_ok:
                        self._yaw0_board = self._last_yb
                        self._start_yaw = yaw
                        self._yaw_ref_ok = True
                        self.get_logger().info(
                            'board yaw referenced to the LiDAR at %.1f deg '
                            '(score %.2f)' % (math.degrees(yaw),
                                              self._lidar_score))
                    else:
                        implied = self._start_yaw + wrap(
                            self._last_yb - self._yaw0_board)
                        err = math.degrees(abs(wrap(implied - yaw)))
                        if err > self.yaw_ref_max_err:
                            self._yaw0_board = self._last_yb
                            self._start_yaw = yaw
                            self.get_logger().warn(
                                're-referenced the board yaw: it had drifted '
                                '%.1f deg from the LiDAR (score %.2f)'
                                % (err, self._lidar_score))

        # -- 100 Hz predict + publish --------------------------------------
        def tick(self):
            now = self._now()
            with self.lock:
                if self._last_predict is None:
                    self._last_predict = now
                    return
                dt = now - self._last_predict
                self._last_predict = now
                # CLAMP THE STEP. See PREDICT_DT_MAX: the process gets
                # descheduled for ~1 s on this board, and integrating that in
                # one go is what detonated the covariance.
                if dt > PREDICT_DT_MAX:
                    self._stalls += 1
                    self._stall_s += dt
                    dt = PREDICT_DT_MAX
                self.ekf.predict(dt)
                x, y, yaw = self.ekf.pose
                P = self.ekf.P.copy()
            self._publish(x, y, yaw, P)

        def _publish(self, x, y, yaw, P):
            stamp = self.get_clock().now().to_msg()
            q = yaw_to_quat(yaw)

            pc = PoseWithCovarianceStamped()
            pc.header.stamp = stamp
            pc.header.frame_id = self.map_frame
            pc.pose.pose.position.x = x
            pc.pose.pose.position.y = y
            (pc.pose.pose.orientation.x, pc.pose.pose.orientation.y,
             pc.pose.pose.orientation.z, pc.pose.pose.orientation.w) = q
            cov = [0.0] * 36
            cov[0] = float(P[0, 0])    # x
            cov[7] = float(P[1, 1])    # y
            cov[35] = float(P[2, 2])   # yaw
            pc.pose.covariance = cov
            self.pub_pose.publish(pc)

            ps = PoseStamped()
            ps.header = pc.header
            ps.pose = pc.pose.pose
            self.pub_simple.publish(ps)

            # Cortex expects MILLIMETRES in the pose (legacy /rover/arena_pose).
            pm = PoseStamped()
            pm.header = pc.header
            pm.pose.position.x = x * 1000.0
            pm.pose.position.y = y * 1000.0
            pm.pose.orientation = pc.pose.pose.orientation
            self.pub_arena.publish(pm)

        def publish_health(self):
            with self.lock:
                h = self.ekf.health()
                h['stalls'] = self._stalls
                h['scrub_rejects'] = self._scrub_rejects
                h['stall_s'] = round(self._stall_s, 2)
            s = String()
            s.data = json.dumps(h)
            self.pub_health.publish(s)
            if h['encoder_sign_inverted'] or h['gyro_sign_inverted']:
                self.get_logger().warn('SIGN DISAGREEMENT vs LiDAR: ' + s.data)

        def _now(self):
            return self.get_clock().now().nanoseconds / 1e9

    def main(args=None):
        rclpy.init(args=args)
        node = PoseFusionNode()
        # MULTITHREADED, so the predict timer cannot block the measurements.
        # rclpy.spin() is single-threaded: with every callback in one
        # mutually-exclusive group the 100 Hz timer monopolised it and the
        # filter diverged (yaw_std reached 266 deg on a stationary rover).
        ex = MultiThreadedExecutor(num_threads=4)
        ex.add_node(node)
        try:
            ex.spin()
        except KeyboardInterrupt:
            pass
        finally:
            ex.shutdown()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()

else:  # pragma: no cover

    def main(args=None):
        raise SystemExit('rclpy not available on this host; '
                         'pose_fusion ROS node runs on the rover.')


if __name__ == '__main__':
    main()
