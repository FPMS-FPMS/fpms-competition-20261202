#!/usr/bin/env python3
"""Rover 1's pose from MATH on the sensors, not from assumptions (2026-11-16, SHADOW MODE).

Operator 2026-11-16: "its pose is always about rover ASSUMPTIONS, not MATH on IMU and LiDAR and camera."

fpms_pose_r1 (the pose everything drives on today) takes its HEADING from the board's fused yaw only - a black box
that lagged 2-3 s after pivots and read 94-142 % of the real turn on 11-16 - lets the scan pull the heading at most
25 % per fix within +-6 deg, and does no scan fixes at all while turning or for 0.8 s after.

This node is an Extended Kalman Filter. Every number it changes comes from a measurement, with an uncertainty:

  state     x, y (mm, arena), heading th (rad, + = left), gyro bias bg (rad/s), gyro scale s
  PREDICT   raw gyro /imu/data_raw:   th += s * (gz - bg) * dt         (not the board's fused yaw)
            wheels /rover/encoders:   x, y += d * (cos th, sin th), d = mean of the two side distances; a wheel
                                      reading ~0 while its side partner turns is flagged DEAD and its partner used
  UPDATE    LiDAR /scan_fixed vs the map, for x, y AND th, every ~0.3 s, INCLUDING while turning: each scan is
            de-skewed by the gyro rate across its 0.1 s sweep. Its uncertainty follows the match score; it is gated
            by Mahalanobis distance, so a bad match cannot drag the pose.
            ZERO-RATE: wheels still and gyro quiet -> the gyro bias is measured (no "heading hold" hack).
            The gyro SCALE is learned automatically from LiDAR heading fixes after turns (it is in the state).
  CAMERA    not yet: the maple detector lives inside m3_pursuit and publishes no topic. Next step: publish its
            bearing, and this node takes it as a bearing-only update on the known M3 coordinate.

The map is learned standing still where the pose STARTS: from the current /fpms/arena_pose (same frame as everything
else), or from HOME after an operator RESET POSE ("/fpms/pose/reset" "home" - the operator's statement, a fact).

2026-11-21 (operator: "Fuse LiDAR, IMU and encoders all the time ... the existing version ONLY uses 1 at a time"): now runs
ON ROVER 1 itself (8-core board; the pose node runs there too), still SHADOW: it starts from "/fpms/pose/reset" "home"
or "at X Y H" (the trees' placement) and logs itself next to the current pose to ~/fusion_logs/track-<date>.ndjson
(5 Hz) so every real run compares the two. Formerly ran on the laptop over rosbridge. Topics, ROS_DOMAIN_ID=21:
  publishes /fpms/arena_pose_math (PoseStamped, arena mm) and /fpms/pose_math/status (String JSON, 2 Hz).
Nothing reads them for driving: the dashboard draws them next to the current pose, so both can be compared on
real runs before anything is switched over.
"""
import json
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fpms_pose_r1 as P   # noqa: E402  (its OnlineMap, scan_points, to_arena, HOME, GRID_MM - one definition)

# --- noise model (1 sigma) -------------------------------------------------------------------------------------
GYRO_NOISE = 0.03          # rad/s white noise on the raw rate
BIAS_WALK = 2e-4           # rad/s per sqrt(s)
SCALE_WALK = 2e-3          # per sqrt(s)
SCALE0, SCALE0_SIG = 1.0, 0.25
BIAS0_SIG = 0.02
ODO_ALONG = 0.05           # fraction of distance
ODO_CROSS = 0.03           # fraction of distance (skid-steer side slip)
SCRUB_XY = 0.02            # fraction of |L-R|/2 while the sides disagree (pivot scrub)
INIT_SIG_XY, INIT_SIG_TH = 30.0, math.radians(3.0)
# --- wheels --------------------------------------------------------------------------------------------------------
COUNTS_PER_MM = P.COUNTS_PER_MM
LEFT, RIGHT = (0, 1), (2, 3)   # board order M1..M4: M1, M2 = left (proven 11-16)
ENC_NOISE = 3
ENC_JUMP = 20000
DEAD_MOVE = 30             # partner moved more than this ...
DEAD_N = 15                # ... while this wheel read ~0, this many samples in a row -> DEAD
# --- scan -------------------------------------------------------------------------------------------------------------
SCAN_EVERY_S = 0.3
SCAN_T = 0.1               # sweep time when the message does not say
MIN_SCORE = P.MIN_SCORE
GATE_CHI2 = 16.3           # 3 dof, 99.9 %
FORCE_AFTER = 6            # this many gated-out GOOD matches in a row = the filter is wrong, take it inflated
SEED_SCANS = 20
KF_MOVE_MM, KF_TURN_DEG, KF_SCORE, KF_NOVEL = P.KF_MOVE_MM, P.KF_TURN_DEG, P.KF_SCORE, P.KF_NOVEL
# --- zero rate ----------------------------------------------------------------------------------------------------------
ZR_STILL_S = 0.6
ZR_MAX = 0.08              # rad/s
ZR_SIG = 0.01


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class MathPose:
    """The filter, no ROS in it (testable offline). Every method takes `now` (s)."""

    def __init__(self, log=print):
        self.log = log
        self.X = None                 # [x, y, th, bg, s]
        self.Pm = None
        self.map = None
        self.seeding = []
        self.init_src = None
        self.gz_t = None
        self.gz_last = 0.0
        self.enc_prev = None
        self.zero_n = [0, 0, 0, 0]
        self.dead = [False] * 4
        self.last_motion_t = 0.0
        self.last_scan_t = 0.0
        self.kf_pose = None
        self.fails = 0
        self.events = []              # (t, source, text)
        self.n = {'gyro': 0, 'enc': 0, 'scan_ok': 0, 'scan_rej': 0, 'scan_gated': 0, 'zero_rate': 0}
        self.score = None

    # -- start --------------------------------------------------------------------------------------------------------
    def start(self, now, x, y, h_deg, src):
        self.X = np.array([x, y, math.radians(h_deg), 0.0, SCALE0])
        self.Pm = np.diag([INIT_SIG_XY ** 2, INIT_SIG_XY ** 2, INIT_SIG_TH ** 2, BIAS0_SIG ** 2, SCALE0_SIG ** 2])
        self.map, self.seeding, self.kf_pose, self.init_src = None, [], None, src
        self.fails = 0
        self._ev(now, 'start', '%s: (%.0f, %.0f) %+.1f deg - learning the map here, keep still' % (src, x, y, h_deg))

    def _ev(self, now, src, txt):
        self.events = (self.events + [(round(now, 2), src, txt)])[-12:]
        self.log('[%s] %s' % (src, txt))

    # -- predict: gyro ----------------------------------------------------------------------------------------------
    def on_gyro(self, now, gz):
        if self.gz_t is None or self.X is None:
            self.gz_t, self.gz_last = now, gz
            return
        dt = now - self.gz_t
        self.gz_t = now
        if not (0.0 < dt < 0.5):
            self.gz_last = gz
            return
        g = 0.5 * (gz + self.gz_last)          # trapezoid over the interval
        self.gz_last = gz
        th, bg, s = self.X[2], self.X[3], self.X[4]
        self.X[2] = wrap(th + s * (g - bg) * dt)
        F = np.eye(5)
        F[2, 3] = -s * dt
        F[2, 4] = (g - bg) * dt
        Q = np.zeros((5, 5))
        Q[2, 2] = (s * GYRO_NOISE * dt) ** 2
        Q[3, 3] = BIAS_WALK ** 2 * dt
        Q[4, 4] = SCALE_WALK ** 2 * dt
        self.Pm = F @ self.Pm @ F.T + Q
        self.n['gyro'] += 1
        # ZERO RATE: wheels still + gyro quiet -> measure the bias (z = gz, h = bg)
        if now - self.last_motion_t > ZR_STILL_S and abs(gz) < ZR_MAX:
            H = np.zeros((1, 5))
            H[0, 3] = 1.0
            self._update(np.array([gz - self.X[3]]), H, np.array([[ZR_SIG ** 2]]))
            self.n['zero_rate'] += 1

    def rate(self):
        return 0.0 if self.X is None else self.X[4] * (self.gz_last - self.X[3])

    # -- predict: wheels ----------------------------------------------------------------------------------------------
    def on_enc(self, now, vals):
        vals = list(vals)[:4]
        if len(vals) < 4:
            return
        prev, self.enc_prev = self.enc_prev, vals
        if prev is None or self.X is None:
            return
        d = [a - b for a, b in zip(vals, prev)]
        if max(abs(v) for v in d) > ENC_JUMP:
            return
        if max(abs(v) for v in d) > ENC_NOISE:
            self.last_motion_t = now
        # DEAD WHEEL: ~0 while its side partner clearly turns, DEAD_N samples running (board M3, 11-16 refill)
        for side in (LEFT, RIGHT):
            for i, j in ((side[0], side[1]), (side[1], side[0])):
                if abs(d[i]) <= ENC_NOISE and abs(d[j]) > DEAD_MOVE:
                    self.zero_n[i] += 1
                    if self.zero_n[i] >= DEAD_N and not self.dead[i]:
                        self.dead[i] = True
                        self._ev(now, 'wheels', 'board M%d reads ~0 while M%d turns - its encoder is ignored' % (i + 1, j + 1))
                elif abs(d[i]) > ENC_NOISE:
                    self.zero_n[i] = 0
                    if self.dead[i]:
                        self.dead[i] = False
                        self._ev(now, 'wheels', 'board M%d counts again - back in use' % (i + 1))

        def side_mm(side):
            use = [d[k] for k in side if not self.dead[k]] or [d[k] for k in side]
            return sum(use) / len(use) / COUNTS_PER_MM
        L, R = side_mm(LEFT), side_mm(RIGHT)
        dist = 0.5 * (L + R)
        if abs(dist) < 0.05 and abs(L - R) < 0.1:
            return
        th = self.X[2]
        c, s_ = math.cos(th), math.sin(th)
        self.X[0] += dist * c
        self.X[1] += dist * s_
        F = np.eye(5)
        F[0, 2] = -dist * s_
        F[1, 2] = dist * c
        sa = ODO_ALONG * abs(dist) + 0.5
        sc = ODO_CROSS * abs(dist) + SCRUB_XY * abs(L - R) / 2.0 + 0.5
        Rot = np.array([[c, -s_], [s_, c]])
        Qxy = Rot @ np.diag([sa ** 2, sc ** 2]) @ Rot.T
        Q = np.zeros((5, 5))
        Q[:2, :2] = Qxy
        self.Pm = F @ self.Pm @ F.T + Q
        self.n['enc'] += 1

    # -- update: LiDAR vs the map -----------------------------------------------------------------------------------
    def on_scan(self, now, ranges, a0, inc, sweep_t=None):
        """Returns the match score when a match was made, else None."""
        if self.X is None:
            return None
        pts = self._deskew(ranges, a0, inc, sweep_t or SCAN_T)
        still = now - self.last_motion_t > 0.5 and abs(self.rate()) < 0.05
        if self.map is None:
            if not still:
                if self.seeding:
                    self._ev(now, 'map', 'moved while learning - starting the map again')
                self.seeding = []
                return None
            if len(pts) >= 20:
                self.seeding.append(pts)
            if len(self.seeding) >= SEED_SCANS:
                here = self.pose_deg()
                m = P.OnlineMap(*P.GRID_MM)
                n = m.add_points(np.vstack([P.to_arena(p, here) for p in self.seeding]))
                self.seeding = []
                if n >= 30:
                    self.map, self.kf_pose = m, here
                    self._ev(now, 'map', 'map learned at (%.0f, %.0f) %+.1f: %d points' % (here[0], here[1], here[2], n))
            return None
        if now - self.last_scan_t < SCAN_EVERY_S or len(pts) < P.MIN_PTS:
            return None
        self.last_scan_t = now
        prior = self.pose_deg()
        sig_th = math.degrees(math.sqrt(self.Pm[2, 2]))
        res = self.map.locate_narrow(pts, prior, min(20.0, max(3.0, 3.0 * sig_th)))
        if res is None:
            return None
        tx, ty, th_deg, score = res[0], res[1], res[2], float(res[3])
        self.score = score
        if score < MIN_SCORE:
            self.n['scan_rej'] += 1
            return score
        sxy = 10.0 + 90.0 * (1.0 - score)
        sth = math.radians(0.8 + 6.0 * (1.0 - score))
        turning = abs(self.rate()) > math.radians(10.0)
        if turning:
            sxy, sth = sxy * 1.5, sth * 1.5        # de-skewed, but a spinning scan is still the weaker one
        z = np.array([tx - self.X[0], ty - self.X[1], wrap(math.radians(th_deg) - self.X[2])])
        H = np.zeros((3, 5))
        H[0, 0] = H[1, 1] = H[2, 2] = 1.0
        Rm = np.diag([sxy ** 2, sxy ** 2, sth ** 2])
        S = H @ self.Pm @ H.T + Rm
        d2 = float(z @ np.linalg.solve(S, z))
        if d2 > GATE_CHI2:
            self.fails += 1
            self.n['scan_gated'] += 1
            if self.fails < FORCE_AFTER or score < 0.6:
                return score
            Rm = Rm * (d2 / GATE_CHI2)               # persistent good matches disagree: the FILTER is wrong
            self._ev(now, 'lidar', '%d good matches in a row disagreed (d2 %.0f) - taking the LiDAR, inflated' % (self.fails, d2))
        self.fails = 0
        self._update(z, H, Rm)
        self.n['scan_ok'] += 1
        if abs(z[2]) > math.radians(2.0) or math.hypot(z[0], z[1]) > 40.0:
            self._ev(now, 'lidar', 'fix %+.0f/%+.0f mm, %+.1f deg (score %.2f%s) -> gyro scale %.2f' % (
                z[0], z[1], math.degrees(z[2]), score, ', turning' if turning else '', self.X[4]))
        if score >= KF_SCORE and not turning:
            here = self.pose_deg()
            if (math.hypot(here[0] - self.kf_pose[0], here[1] - self.kf_pose[1]) >= KF_MOVE_MM
                    or abs(P.norm(here[2] - self.kf_pose[2])) >= KF_TURN_DEG):
                self.map.add_points(P.to_arena(pts, here), novel_below=KF_NOVEL)
                self.kf_pose = here
        return score

    def _deskew(self, ranges, a0, inc, sweep_t):
        """Body-frame points at the END of the sweep: a point taken dt before the end is rotated back by w*dt."""
        r = np.asarray(ranges, dtype=np.float64)
        n = len(r)
        ang = a0 + np.arange(n) * inc
        w = self.rate()
        if n > 1 and abs(w) > 1e-3:
            ang = ang - w * sweep_t * (1.0 - np.arange(n) / (n - 1.0))
        good = np.isfinite(r) & (r >= P.RANGE_MIN_M)
        r, ang = r[good] * 1000.0, ang[good] + math.radians(P.LASER_YAW_DEG)
        return np.column_stack((r * np.cos(ang), r * np.sin(ang)))

    def _update(self, z, H, Rm):
        S = H @ self.Pm @ H.T + Rm
        K = self.Pm @ H.T @ np.linalg.inv(S)
        self.X = self.X + K @ z
        self.X[2] = wrap(self.X[2])
        self.X[4] = min(2.5, max(0.4, self.X[4]))
        I_KH = np.eye(5) - K @ H
        self.Pm = I_KH @ self.Pm @ I_KH.T + K @ Rm @ K.T     # Joseph form: stays symmetric positive

    # -- out ------------------------------------------------------------------------------------------------------------
    def pose_deg(self):
        return (float(self.X[0]), float(self.X[1]), math.degrees(self.X[2]))

    def status(self, now, other=None):
        if self.X is None:
            return {'ok': False, 'why': 'waiting for a start pose (current /fpms/arena_pose or RESET POSE)'}
        x, y, h = self.pose_deg()
        st = {'ok': self.map is not None, 'x_mm': round(x, 1), 'y_mm': round(y, 1), 'h_deg': round(h, 2),
              'sig_x_mm': round(math.sqrt(self.Pm[0, 0]), 1), 'sig_y_mm': round(math.sqrt(self.Pm[1, 1]), 1),
              'sig_h_deg': round(math.degrees(math.sqrt(self.Pm[2, 2])), 2),
              'cov_xy': [[round(float(self.Pm[0, 0]), 1), round(float(self.Pm[0, 1]), 1)],
                         [round(float(self.Pm[1, 0]), 1), round(float(self.Pm[1, 1]), 1)]],
              'gyro_bias_dps': round(math.degrees(self.X[3]), 3), 'gyro_scale': round(float(self.X[4]), 3),
              'dead_wheels': ['M%d' % (i + 1) for i in range(4) if self.dead[i]],
              'map': 'learned' if self.map is not None else 'learning (%d/%d still scans)' % (len(self.seeding), SEED_SCANS),
              'score': None if self.score is None else round(self.score, 3), 'start': self.init_src,
              'counts': dict(self.n), 'events': self.events[-6:]}
        if other is not None:
            st['vs_current'] = {'dx_mm': round(x - other[0], 1), 'dy_mm': round(y - other[1], 1),
                                'dh_deg': round(P.norm(h - other[2]), 2)}
        return st


def _run_node():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from sensor_msgs.msg import Imu, LaserScan
    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import Int32MultiArray, String

    def yaw_of(q):
        return math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))

    class Node_(Node):
        def __init__(self):
            super().__init__('fpms_pose_math')
            be = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
            self.f = MathPose(log=self.get_logger().info)
            self.cur = None
            self.pub = self.create_publisher(PoseStamped, '/fpms/arena_pose_math', 10)
            self.pub_st = self.create_publisher(String, '/fpms/pose_math/status', 10)
            self.create_subscription(Imu, '/imu/data_raw', lambda m: self.f.on_gyro(time.time(), float(m.angular_velocity.z)), be)
            self.create_subscription(Int32MultiArray, '/rover/encoders', lambda m: self.f.on_enc(time.time(), list(m.data)), 20)
            self.create_subscription(LaserScan, '/scan_fixed', self.on_scan, be)
            self.create_subscription(PoseStamped, '/fpms/arena_pose', self.on_cur, 10)
            self.create_subscription(String, '/fpms/pose/reset', self.on_reset, 5)
            self.create_timer(0.05, self.publish)
            self.create_timer(0.5, self.publish_status)
            self.create_timer(0.2, self.track)               # 2026-11-21: fused vs current, 5 Hz, for every real run
            os.makedirs(os.path.expanduser('~/fusion_logs'), exist_ok=True)

        def track(self):
            if self.f.X is None or self.cur is None:
                return
            x, y, h = self.f.pose_deg()
            rec = {'t': round(time.time(), 2), 'fused': [round(x, 1), round(y, 1), round(h, 2)],
                   'cur': [round(self.cur[0], 1), round(self.cur[1], 1), round(self.cur[2], 2)],
                   'sig': [round(math.sqrt(self.f.Pm[0, 0]), 1), round(math.sqrt(self.f.Pm[1, 1]), 1),
                           round(math.degrees(math.sqrt(self.f.Pm[2, 2])), 2)],
                   'rate_dps': round(math.degrees(self.f.rate()), 1), 'scale': round(float(self.f.X[4]), 3),
                   'bias_dps': round(math.degrees(self.f.X[3]), 3), 'score': self.f.score,
                   'map': self.f.map is not None, 'dead': [i + 1 for i in range(4) if self.f.dead[i]]}
            try:
                with open(os.path.expanduser('~/fusion_logs/track-%s.ndjson' % time.strftime('%Y%m%d')), 'a') as fh:
                    fh.write(json.dumps(rec) + '\n')
            except Exception:
                pass

        def on_cur(self, m):
            self.cur = (m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation))
            if self.f.X is None:
                self.f.start(time.time(), *self.cur, src='current /fpms/arena_pose')

        def on_reset(self, m):
            cmd = (m.data or '').strip().lower()
            if cmd == 'home':
                self.f.start(time.time(), *P.HOME, src='operator RESET POSE = on HOME')
            elif cmd.startswith('at '):                  # 2026-11-21: the trees' placement (place_trees.py)
                try:
                    x, y, h = (float(v) for v in cmd.split()[1:4])
                except Exception:
                    return
                self.f.start(time.time(), x, y, h, src='placed from the trees')

        def on_scan(self, m):
            t = m.scan_time if m.scan_time > 0 else None
            self.f.on_scan(time.time(), m.ranges, m.angle_min, m.angle_increment, t)

        def publish(self):
            if self.f.X is None or self.f.map is None:
                return
            x, y, h = self.f.pose_deg()
            ps = PoseStamped()
            ps.header.stamp = self.get_clock().now().to_msg()
            ps.header.frame_id = 'arena'
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(math.radians(h) / 2.0), math.cos(math.radians(h) / 2.0)
            self.pub.publish(ps)

        def publish_status(self):
            s = String()
            s.data = json.dumps(self.f.status(time.time(), self.cur))
            self.pub_st.publish(s)

    rclpy.init()
    n = Node_()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    _run_node()
