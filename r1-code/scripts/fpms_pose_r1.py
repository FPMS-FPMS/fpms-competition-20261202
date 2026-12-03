#!/usr/bin/env python3
"""Rover 1's pose - ANY ROOM (2026-10-25). It STARTS AT HOME, tracks on
odometry, and corrects its POSITION against a map it LEARNS ITSELF, standing
on HOME, every time it is reset. No room is stored or assumed.

Operator, 2026-10-25: "THE ROVER CANNOT LOCALISE ITS POSITION FROM THE ROOM!
MAKE IT SO IT CAN WORK AND NAVIGATE IN ANY TYPE OF ROOM! ... If it always
starts at home, it can do it using IMU, lidar, and encoders."

WHAT IT REPLACES. The 2026-10-21 node matched every scan against
~/arena_ref.npz, a map of THIS room, anchored by a start-box file - so a
changed room (furniture moved, a venue) meant a failed lock, an automatic
relearn and an anchoring window that could teleport the pose. All of that is
gone: the map is built at HOME on every RESET (and at boot), in the arena
frame, from 2 s of still scans, and it grows by keyframes as the rover drives.

MEASURED on run 1 of 2026-10-25 (tmp/anyroom, replayed through this file's
PoseCore): wheels + gyro alone drift ~250 mm by M1 and back at HOME; with the
self-learned map ~30-60 mm in this room, and never worse than wheels + gyro
when the scan was cut to 1 m (an empty hall) or crowded with moving 'legs'.
HEADING comes from the gyro/odometry only - letting the scan steer it gave
11-17 deg errors in poor scenes (the gyro alone stays within ~5 deg).

THE CONTRACT
  * Boot and every RESET: the rover IS on HOME (223, 316, 90). It must stand
    still while the map is learned (~2 s); until then pose_ok is False and no
    score is published, so m3_pursuit will not start a run.
  * Odometry is the backbone: heading from /odom yaw (a step over
    YAW_STEP_MAX_DEG in one message is an odometry reset, not a turn),
    translation from the wheels (the 2026-10-21 sign-agreement rule, which
    replays best; one wheel against three while not turning is outvoted).
  * The scan corrects POSITION only, every FIX_EVERY_S, in a narrow search
    (+-140 mm, heading +-YAW_HALF_DEG) around the odometry pose; a fix scoring
    under MIN_SCORE or implying over MAX_JUMP_MM is rejected. The pull is BLEND
    (BLEND_STILL standing still), scaled by how many of the last fixes were
    accepted (squared) so a failing scene cannot drag the pose.
  * No fixes while turning in place nor PIVOT_QUIET_S after; full BLEND for
    PIVOT_CATCHUP_S after that, so the turn's slide is absorbed before the next
    leg (m3_pursuit's settle_after_turn waits for it).
  * Keyframes: every KF_MOVE_MM / KF_TURN_DEG, on a fix scoring KF_SCORE, the
    scan's NEW points (not yet explained by the map) are added.

Publishes (unchanged, so m3_pursuit, Cortex and the dashboards read it as before)
  /fpms/arena_pose        PoseStamped, arena frame, mm, 20 Hz
  /fpms/lidar_pose_score  Float32, every computed fix (accepted or not)
  /fpms/pose_ok           Bool, an ACCEPTED fix within FIX_STALE_S
  /fpms/pose_r1/status    String JSON, 1 Hz
Listens
  /odom, /rover/encoders, /scan_fixed
  /fpms/pose/reset        String "home" -> the rover IS on HOME: relearn from here
"""
import json
import math
import os
import sys
import time

import numpy as np

HOME = (186.0, 245.0, 90.0)   # NEW CHASSIS 2026-11-03: the new scanner's place in the start box (was 223, 316)
LASER_YAW_DEG = 6.0848      # scanner mount offset - a constant, never optional
RANGE_MIN_M = 0.17          # scan_fixer's floor: inside it is the rover itself
ACCUMULATE = 3              # scans stacked per fix
COUNTS_PER_MM = 4.968       # 4868.5 counts over a tape-measured 980 mm
ENC_SIGN = 1                # X1 driver: positive delta = forward
ENC_NOISE_COUNTS = 3        # below this a wheel is standing still
ENC_MAX_JUMP = 20000        # one sample larger than this is a glitch, not motion
ENC_MIN_AGREE = 3           # wheels that must move the same way to translate
TURNING_DPS = 3.0           # odometry yaw rate above this = turning
TURNING_WINDOW_S = 0.3
# 2026-11-03: 20 threw away REAL turns - the board updates its fused yaw ~10x/s, so the FPMS turn moved
# -25.7/+22.4/-22.5/+20.6 deg between two updates and the pose lost ~20 deg per turn (LiDAR: turn -48.9,
# fused -50.1, pose -27.7). /reset_odom is a service nothing in the live path calls. 60 = only a reset.
YAW_STEP_MAX_DEG = 60.0
# HEADING HOLD (2026-11-09): in the forest (11-06) the board's fused yaw wandered while the rover stood still (it read
# 158 deg on HOME at 90), the map stopped matching and the lock decayed 0.98 -> 0.2. Real heading changes come with
# wheel motion (a turn in place spins the wheels) or are quick (carried by hand); SLOW yaw change with all wheels still
# for HOLD_AFTER_S is drift and is ignored.
HOLD_AFTER_S = 2.0
# CARRY MODE (2026-11-09, site setup "carry Rover 1 to each target and press SET"): lifted, the wheels report no travel,
# so the SCAN must carry the position - full pull, a wider jump window, no heading hold. Off on RESET POSE / after 15 min.
CARRY_BLEND = 0.6
CARRY_JUMP_MM = 600.0
CARRY_MAX_S = 900.0
DRIFT_DPS = 1.0     # one /odom message turning more = a frame reset (/reset_odom), not a turn
MAX_JUMP_MM = 300.0
FIX_EVERY_S = 0.5
BLEND = 0.35
BLEND_STILL = 0.05          # standing still: no shimmer from +-6 mm fix scatter
STILL_S = 0.5
MIN_SCORE = 0.45
FIX_STALE_S = 3.0
PIVOT_QUIET_S = 0.8         # no fix while turning in place, nor this long after
PIVOT_CATCHUP_S = 3.0       # ...then full BLEND standing still, to absorb the turn's slide
YAW_HALF_DEG = 6.0          # heading search +-this around odometry (was 3: too narrow for the new chassis' errors)
HEADING_BLEND = 0.25        # 2026-11-03: a good fix pulls the heading this fraction toward the scan's best heading
HEADING_MIN_SCORE = 0.6     # ...only fixes at least this good, and only while moving or just after a turn
ADAPT_N = 10                # fixes remembered for the adaptive pull
MIN_PTS = 60                # fewer stacked scan points than this: no fix
SEED_SCANS = 20             # ~2 s at 10 Hz standing still on HOME
KF_MOVE_MM = 250.0
KF_TURN_DEG = 30.0
KF_SCORE = 0.6
KF_NOVEL = 0.5              # only points the map does not explain yet (field value under this)
GRID_MM = (-6000.0, -6000.0, 8000.0, 9000.0)   # x0, y0, x1, y1 of the map, arena mm (14 x 15 m)

sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/fpms_rover1/scripts'))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
# Reuse the matcher that is proven to 1-3 mm when seeded; what we strip from it
# is its AUTHORITY - it may nudge a position, never propose one or a heading.
from lidar_localizer import ScanMatcher   # noqa: E402


def norm(a):
    a = (a + 180.0) % 360.0 - 180.0
    return a


class OnlineMap(ScanMatcher):
    """ScanMatcher whose likelihood field lives on a FIXED grid, so points can
    be stamped in incrementally (max-stamped Gaussian, as set_reference)."""

    def __init__(self, x0, y0, x1, y1, **kw):
        super().__init__(ref_pts=None, **kw)
        self.ox, self.oy = float(x0), float(y0)
        nx = int(math.ceil((x1 - x0) / self.res)) + 1
        ny = int(math.ceil((y1 - y0) / self.res)) + 1
        self.field = np.zeros((ny, nx), dtype=np.float32)
        self.rad = int(math.ceil(3.0 * self.sigma_mm / self.res))
        ax = np.arange(-self.rad, self.rad + 1) * self.res
        kx, ky = np.meshgrid(ax, ax)
        self.kernel = np.exp(-(kx * kx + ky * ky) / (2.0 * self.sigma_mm ** 2)).astype(np.float32)
        self.n_pts = 0

    def add_points(self, pts, novel_below=None):
        """Stamp arena points (mm); novel_below skips points the field already
        explains. Returns how many were stamped."""
        pts = np.asarray(pts, dtype=np.float64).reshape(-1, 2)
        if len(pts) == 0:
            return 0
        key = np.round(pts / self.res).astype(np.int64)          # one point per cell
        _, keep = np.unique(key, axis=0, return_index=True)
        pts = pts[np.sort(keep)]
        if novel_below is not None and self.ready:
            pts = pts[self._lookup(pts[:, 0], pts[:, 1]) < novel_below]
        ny, nx = self.field.shape
        rad, kern = self.rad, self.kernel
        cix = np.round((pts[:, 0] - self.ox) / self.res).astype(int)
        ciy = np.round((pts[:, 1] - self.oy) / self.res).astype(int)
        n = 0
        for cx, cy in zip(cix, ciy):
            x0, x1 = cx - rad, cx + rad + 1
            y0, y1 = cy - rad, cy + rad + 1
            x0c, x1c, y0c, y1c = max(0, x0), min(nx, x1), max(0, y0), min(ny, y1)
            if x0c >= x1c or y0c >= y1c:
                continue
            patch = kern[y0c - y0:y0c - y0 + (y1c - y0c), x0c - x0:x0c - x0 + (x1c - x0c)]
            view = self.field[y0c:y1c, x0c:x1c]
            np.maximum(view, patch, out=view)
            n += 1
        self.n_pts += n
        self.ready = self.n_pts >= 3
        return n

    def locate_narrow(self, scan_xy_body, prior, yaw_half):
        """locate()'s tracking search with the heading box limited to +-yaw_half."""
        pts = np.asarray(scan_xy_body, dtype=np.float64).reshape(-1, 2)
        if pts.shape[0] < 8 or not self.ready:
            return None
        if pts.shape[0] > self.max_points:
            pts = pts[np.linspace(0, pts.shape[0] - 1, self.max_points).astype(int)]
        best = (prior[0], prior[1], prior[2], -1.0)
        for xy_half, xy_step, yh, ys in ((140.0, 20.0, yaw_half, max(1.0, yaw_half / 4.0)),
                                         (36.0, 6.0, min(2.0, yaw_half), 0.5),
                                         (12.0, 2.0, 0.5, 0.25)):
            best = self._search(pts, best[0], best[1], best[2], xy_half, xy_step, yh, ys)
        return best[0], best[1], best[2] % 360.0, best[3]


def scan_points(ranges, a0, inc):
    """Body-frame scan points (mm) from a LaserScan's ranges."""
    r = np.asarray(ranges, dtype=np.float64)
    ang = a0 + np.arange(len(r)) * inc
    good = np.isfinite(r) & (r >= RANGE_MIN_M)
    r, ang = r[good] * 1000.0, ang[good] + math.radians(LASER_YAW_DEG)
    return np.column_stack((r * np.cos(ang), r * np.sin(ang)))


def to_arena(pts, pose):
    h = math.radians(pose[2])
    c, s = math.cos(h), math.sin(h)
    return np.column_stack((pose[0] + c * pts[:, 0] - s * pts[:, 1],
                            pose[1] + s * pts[:, 0] + c * pts[:, 1]))


class PoseCore:
    """The estimator, with no ROS in it - the node feeds it, the offline replay
    (tmp/anyroom) feeds it the recorded run, and both run THIS code. Every
    method takes the time `now` (s) it should use."""

    def __init__(self, now, log=None):
        self.log = log or (lambda m: None)
        self.pose = list(HOME)
        self.odom_prev = None
        self.enc_prev = None
        self.n_pivot = self.n_pivot_skip = self.n_yawjump = self.n_outlier = 0
        self.last_wheel_t = -1e9
        self.yaw_held = 0.0
        self.carry_t = None
        self.reset(now, why='boot')

    # -- RESET: the rover IS on HOME; learn the map from here ---------------
    def carrying(self, now):
        if self.carry_t is not None and now - self.carry_t > CARRY_MAX_S:
            self.carry_t = None
            self.log('carry mode ended by itself after %.0f min' % (CARRY_MAX_S / 60))
        return self.carry_t is not None

    def reset(self, now, why='operator reset', at=None):
        self.carry_t = None
        # 2026-11-21 (operator: "placement proof ... use the objects on M3, M1"): "at X Y H" from place_trees.py
        self.pose = list(at) if at is not None else list(HOME)
        self.start_label = 'HOME' if at is None else 'the trees\' placement (%.0f, %.0f) %.1f' % tuple(at)
        self.map = None
        self.seeding = []
        self.buf = []
        self.recent = []
        self.kf_pose = None
        self.n_fix = self.n_rej = self.n_kf = 0
        self.hdg_corr = 0.0     # total heading correction applied from the scan (deg)
        self.last_score = None
        self.last_ok_t = -1e9           # pose_ok stays False until the map exists
        self.last_fix_t = -1e9
        self.last_motion_t = -1e9
        self.last_turn_t = -1e9
        self.last_pivot_t = -1e9
        self.map_info = 'learning from %s - keep the rover still' % self.start_label
        self.fix_info = {'ok': None, 'why': '%s: on %s - learning, keep still' % (why, self.start_label)}

    # -- odometry ---------------------------------------------------------------
    def on_odom(self, now, yaw_deg):
        """HEADING from odometry yaw. Its position is ignored (the four-wheel
        mean fabricates travel in a pivot); translation comes from on_enc."""
        if self.odom_prev is None:
            self.odom_prev = (yaw_deg, now)
            return
        prev, tprev = self.odom_prev
        dyaw = norm(yaw_deg - prev)
        self.odom_prev = (yaw_deg, now)
        if abs(dyaw) > YAW_STEP_MAX_DEG:
            # /reset_odom re-zeroes the board's yaw: a step, not a turn (review)
            self.n_yawjump += 1
            self.log('odometry heading stepped %+.1f deg in one message - taken as an '
                     'odometry reset, not a turn' % dyaw)
            return
        dt = now - tprev
        if (now - self.last_wheel_t) > HOLD_AFTER_S and dt > 0 and abs(dyaw) / dt < DRIFT_DPS and not self.carrying(now):
            self.yaw_held += dyaw                      # wheels still + slow = drift: hold the heading
            return
        self.pose[2] = norm(self.pose[2] + dyaw)
        if dt > 0 and abs(dyaw) / dt > TURNING_DPS:
            self.last_turn_t = now
        if abs(dyaw) > 0.05:
            self.last_motion_t = now

    def on_enc(self, now, vals):
        """FORWARD TRAVEL from the wheels, with the sign-agreement guard - the
        2026-10-21 rule, kept EXACTLY: replayed on run 1 (wheels + gyro only) it
        beat a median rule (M1 260 mm vs 330) and a gyro-gated one (334). Fewer
        than 3 wheels agreeing, or two against two, is a turn in place.
        ONE addition (review): one wheel against three while NOT turning is an
        outlier wheel ([40,40,40,-400] moved the pose -14 mm on the mean) - the
        three decide. Turning, the four-wheel mean stays (dropping it cost 70 mm)."""
        vals = list(vals)[:4]
        if len(vals) < 4:
            return
        prev, self.enc_prev = self.enc_prev, vals
        if prev is None:
            return
        deltas = [ENC_SIGN * (a - b) for a, b in zip(vals, prev)]
        if max(abs(d) for d in deltas) > ENC_MAX_JUMP:
            return                                   # a glitch, not motion
        moving = [d for d in deltas if abs(d) > ENC_NOISE_COUNTS]
        if not moving:
            return                                   # standing still
        self.last_wheel_t = now
        fwd = sum(1 for d in moving if d > 0)
        back = len(moving) - fwd
        if max(fwd, back) < ENC_MIN_AGREE or (fwd and back and min(fwd, back) >= 2):
            # The sides disagree: a turn in place or a scrub. It turned; it did
            # not move (531 mm of phantom travel came from counting this).
            self.n_pivot += 1
            self.last_pivot_t = now
            return
        if fwd and back and now - self.last_turn_t >= TURNING_WINDOW_S:
            self.n_outlier += 1
            d = sum(x for x in moving if (x > 0) == (fwd > back)) / float(max(fwd, back))
        else:
            d = sum(deltas) / 4.0
        d_mm = d / COUNTS_PER_MM
        self.last_motion_t = now
        h = math.radians(self.pose[2])
        self.pose[0] += d_mm * math.cos(h)
        self.pose[1] += d_mm * math.sin(h)

    # -- the scan -----------------------------------------------------------------
    def on_scan(self, now, pts):
        """pts: body-frame scan points (mm). Returns the fix score when one was
        computed (accepted or not), else None."""
        still = (now - self.last_motion_t) > STILL_S and (now - self.last_turn_t) > STILL_S
        if self.map is None:
            # LEARNING THE ROOM, on HOME, standing still
            if not still:
                if self.seeding:
                    self.log('moved while learning the room - starting again')
                self.seeding = []
                self.fix_info = {'ok': None, 'why': 'learning the room from HOME - keep the rover STILL'}
                return None
            if len(pts) >= MIN_PTS // 3:
                self.seeding.append(pts)
            self.map_info = 'learning from HOME (%d/%d scans) - keep still' % (len(self.seeding), SEED_SCANS)
            if len(self.seeding) >= SEED_SCANS:
                # at the pose odometry has NOW: HOME, unless it moved while learning
                # (the restart only discards the scans - odometry kept the motion)
                here = tuple(self.pose)
                m = OnlineMap(*GRID_MM)
                n = m.add_points(np.vstack([to_arena(p, here) for p in self.seeding]))
                self.seeding = []
                if n < 30:
                    self.map_info = 'HOME sees almost nothing (%d points) - odometry only, retrying' % n
                    self.log(self.map_info)
                    return None
                self.map = m
                self.kf_pose = here
                self.last_ok_t = now
                self.map_info = 'learned at %s %s: %d points' % (self.start_label, time.strftime('%H:%M:%S'), n)
                self.fix_info = {'ok': True, 'why': 'room learned at HOME (%d points)' % n}
                self.log('ROOM LEARNED at HOME: %d map points - no stored room is used' % n)
            return None
        if now - self.last_pivot_t < PIVOT_QUIET_S:
            self.buf = []                            # stacked while spinning = smeared
            self.n_pivot_skip += 1
            self.fix_info = {'ok': None, 'why': 'turning in place - odometry only, no scan fix'}
            return None
        self.buf.append(pts)
        if len(self.buf) > ACCUMULATE:
            self.buf.pop(0)
        if now - self.last_fix_t < FIX_EVERY_S:
            return None
        self.last_fix_t = now
        stack = np.vstack(self.buf)
        if len(stack) < MIN_PTS:
            self.fix_info = {'ok': False, 'why': 'only %d scan points - odometry only' % len(stack)}
            return None
        prior = tuple(self.pose)
        res = self.map.locate_narrow(stack, prior, YAW_HALF_DEG)
        if res is None:
            return None
        tx, ty, th, score = res[0], res[1], norm(res[2]), float(res[3])
        self.last_score = score
        jump = math.hypot(tx - prior[0], ty - prior[1])
        carry = self.carrying(now)
        ok = score >= MIN_SCORE and jump <= (CARRY_JUMP_MM if carry else MAX_JUMP_MM)
        self.recent = (self.recent + [1.0 if ok else 0.0])[-ADAPT_N:]
        if not ok:
            self.n_rej += 1
            self.fix_info = {'ok': False, 'score': round(score, 3),
                             'why': ('score %.3f below %.2f' % (score, MIN_SCORE)) if score < MIN_SCORE
                             else 'rejected a %.0f mm jump' % jump}
            return score
        catching_up = (now - self.last_pivot_t) < PIVOT_QUIET_S + PIVOT_CATCHUP_S
        b = BLEND if (catching_up or not still) else BLEND_STILL
        trust = sum(self.recent) / len(self.recent) if len(self.recent) >= 4 else 1.0
        b *= trust * trust
        if carry:
            b = CARRY_BLEND                          # carried: the scan is the only thing that sees the move
        self.pose[0] += b * (tx - prior[0])          # POSITION only: the heading is the gyro's
        self.pose[1] += b * (ty - prior[1])
        if score >= HEADING_MIN_SCORE and (not still or catching_up or carry):
            dh = HEADING_BLEND * trust * norm(th - prior[2])   # the scan corrects the HEADING too, gently
            self.pose[2] = norm(self.pose[2] + dh)
            self.hdg_corr += dh
        self.n_fix += 1
        self.last_ok_t = now
        self.fix_info = {'ok': True, 'score': round(score, 3), 'moved_mm': round(jump, 1),
                         'pull': round(b, 3)}
        if score >= KF_SCORE and self.kf_pose is not None:
            moved = math.hypot(tx - self.kf_pose[0], ty - self.kf_pose[1])
            turned = abs(norm(th - self.kf_pose[2]))
            if moved >= KF_MOVE_MM or turned >= KF_TURN_DEG:
                self.map.add_points(to_arena(pts, (tx, ty, th)), novel_below=KF_NOVEL)
                self.kf_pose = (tx, ty, th)
                self.n_kf += 1
        return score

    def pose_ok(self, now):
        return (now - self.last_ok_t) < FIX_STALE_S

    def status(self, now):
        st = dict(self.fix_info)
        st.update({'mode': 'any-room (map learned at HOME on every reset)', 'carry': self.carrying(now),
                   'x_mm': round(self.pose[0], 1), 'y_mm': round(self.pose[1], 1),
                   'h_deg': round(self.pose[2], 2),
                   'from_home_mm': round(math.hypot(self.pose[0] - HOME[0], self.pose[1] - HOME[1]), 1),
                   'score': None if self.last_score is None else round(self.last_score, 3),
                   'fixes': self.n_fix, 'rejected': self.n_rej, 'keyframes': self.n_kf, 'hdg_corr_deg': round(self.hdg_corr, 1),
                   'trust': round(sum(self.recent) / len(self.recent), 2) if self.recent else None,
                   'room': self.map_info,
                   'odom': self.odom_prev is not None, 'enc': self.enc_prev is not None,
                   'still': (now - self.last_motion_t) > STILL_S,
                   'pivot_quiet': (now - self.last_pivot_t) < PIVOT_QUIET_S,
                   'pivot_samples_refused': self.n_pivot, 'pivot_scans_skipped': self.n_pivot_skip,
                   'outlier_wheel_samples': self.n_outlier, 'odom_yaw_steps_ignored': self.n_yawjump,
                   'pose_ok': self.pose_ok(now),
                   'since_fix_s': round(now - self.last_ok_t, 1) if self.last_ok_t > 0 else None})
        return st


def _run_node():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import Bool, Float32, Int32MultiArray, String

    def yaw_of(q):
        return math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                       1.0 - 2.0 * (q.y * q.y + q.z * q.z)))

    class PoseR1(Node):
        def __init__(self):
            super().__init__('fpms_pose_r1')
            q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                           history=HistoryPolicy.KEEP_LAST)
            # m3_pursuit, Cortex and the dashboards read /fpms/arena_pose; m3_pursuit
            # GATES on the score and pose_ok - all four exactly as before.
            self.pub = self.create_publisher(PoseStamped, '/fpms/arena_pose', 10)
            self.pub_score = self.create_publisher(Float32, '/fpms/lidar_pose_score', q)
            self.pub_ok = self.create_publisher(Bool, '/fpms/pose_ok', q)
            self.pub_st = self.create_publisher(String, '/fpms/pose_r1/status', 10)
            self.core = PoseCore(time.time(), log=self.get_logger().warning)
            self.create_subscription(Odometry, '/odom', self.on_odom, 20)
            self.create_subscription(Int32MultiArray, '/rover/encoders', self.on_enc, 20)
            self.create_subscription(LaserScan, '/scan_fixed', self.on_scan, q)
            self.create_subscription(String, '/fpms/pose/reset', self.on_reset, 5)
            self.create_timer(0.05, self.publish)       # 20 Hz out
            self.create_timer(1.0, self.publish_status)
            self.get_logger().info('fpms_pose_r1 ANY-ROOM: starting at HOME %s, learning the room '
                                   'from here - keep the rover still' % (HOME,))

        def on_odom(self, m):
            self.core.on_odom(time.time(), yaw_of(m.pose.pose.orientation))

        def on_enc(self, m):
            self.core.on_enc(time.time(), list(m.data))

        def on_scan(self, m):
            score = self.core.on_scan(time.time(), scan_points(m.ranges, m.angle_min, m.angle_increment))
            if score is not None:
                s = Float32()
                s.data = float(score)
                self.pub_score.publish(s)

        def on_reset(self, m):
            cmd = (m.data or '').strip().lower()
            if cmd in ('carry on', 'carry off'):
                self.core.carry_t = time.time() if cmd == 'carry on' else None
                self.get_logger().warning('CARRY MODE %s - %s' % (
                    'ON' if self.core.carry_t else 'OFF',
                    'the scan alone carries the position while the rover is lifted' if self.core.carry_t
                    else 'normal wheel + scan tracking'))
                return
            if cmd == 'home':
                self.core.reset(time.time())
                self.get_logger().warning('pose reset to HOME by operator - learning the room from here')
            elif cmd.startswith('at '):
                # 2026-11-21: placement-proof start - place_trees.py measured where the rover stands from the trees
                try:
                    x, y, h = (float(v) for v in cmd.split()[1:4])
                    if not (abs(x) < 6000 and abs(y) < 6000 and math.isfinite(h)):
                        raise ValueError('out of range')
                except Exception as e:
                    self.get_logger().error('pose reset "%s" ignored: %s' % (cmd, e))
                    return
                self.core.reset(time.time(), why='placed from the trees', at=(x, y, (h + 180.0) % 360.0 - 180.0))
                self.get_logger().warning('pose PLACED from the trees at (%.0f, %.0f) %.1f - learning from there' % (x, y, h))

        def publish(self):
            p = self.core.pose
            ps = PoseStamped()
            ps.header.stamp = self.get_clock().now().to_msg()
            ps.header.frame_id = 'arena'
            ps.pose.position.x = float(p[0])
            ps.pose.position.y = float(p[1])
            h = math.radians(p[2])
            ps.pose.orientation.z = math.sin(h / 2.0)
            ps.pose.orientation.w = math.cos(h / 2.0)
            self.pub.publish(ps)
            ok = Bool()
            ok.data = self.core.pose_ok(time.time())
            self.pub_ok.publish(ok)

        def publish_status(self):
            m = String()
            m.data = json.dumps(self.core.status(time.time()))
            self.pub_st.publish(m)

    rclpy.init()
    n = PoseR1()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    _run_node()
