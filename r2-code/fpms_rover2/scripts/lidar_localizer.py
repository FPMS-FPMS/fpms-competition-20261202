#!/usr/bin/env python3
"""lidar_localizer - absolute pose in the arena frame, from anywhere.

WHY THIS EXISTS, AND WHY IT IS NOT slam_toolbox.
The stack just failed in the worst possible way: wheel odometry had an
inverted sign, so the dashboard confidently drew the rover driving FORWARD
while it physically reversed. Nothing in the dead-reckoning chain could catch
that, because every part of that chain was integrating the same wrong number.
The only cure for "confidently lost" is a sensor that reads the room directly
and owes nothing to the wheels.

slam_toolbox is banned here for a different failure (see the notes): in a
1.3x1.95 m arena its loop closure re-optimises and TELEPORTS the pose, and a
frozen slam pose reads as perfect 0.0 mm precision while being flat wrong. So
this does what AMCL does, not what SLAM does: it localises against a FIXED
reference map that it never edits at runtime. No map building, no loop
closure, nothing to re-optimise and jump.

THE METHOD is correlative scan-to-map matching (Olson-style), coarse-to-fine:
  - The reference is a point set of the ROOM (walls, furniture around the mat)
    in arena millimetres. The mat itself is mostly open, so the features that
    pin an absolute pose live off the mat - that is deliberate.
  - Off that reference we precompute a likelihood field (each cell scores how
    close it is to a reference point). Scoring a candidate pose is then a
    vectorised gather, not a nearest-neighbour search.
  - A WIDE search (whole mat x yaw 0..360) recovers the pose from nothing -
    "from anywhere". A NARROW search around the last estimate tracks cheaply
    once locked. The returned score (0..1) is how downstream decides which of
    those two it is, and whether to trust the fix at all.

UNITS. Everything inside is arena MILLIMETRES and degrees, CCW, heading 90 deg
= +y, exactly as odom_node / zone_map / pose_fix use. Only the published
ROS pose is converted to metres + quaternion, because that is what the rest of
the ROS graph expects.
"""
from __future__ import annotations

import math
import os

import numpy as np

# -- arena, from the team's measurements -----------------------------------
MAT_W_MM = 1300.0
MAT_H_MM = 1950.0

# The D500 is mounted ASKEW: every beam bearing is 6.0848 deg (0.10620 rad)
# off the body forward axis. TF knew this; the dashboard did not, and that
# cost a day. Add it to every beam angle. See [[rover1-lidar-mounted-askew]].
LASER_YAW_RAD = 0.10620

# THE ROVER SEES ITSELF. Its own cable/standoff returns sit at beam bearings
# ~ +90..+150 deg (rear-left) and travel WITH the body, so they argue for
# whatever pose the matcher already believes - poison for an absolute fix.
# Exclude by ANGLE, which is fixed, not by range (the body is only 41 mm away
# at the scanner and /scan_fixed's 170 mm floor already blanks most of it).
SELF_ANGLE_MIN_DEG = 90.0
SELF_ANGLE_MAX_DEG = 150.0

# Beams shorter than this, or non-finite, are invalid. The D500 reads to
# 41 mm; anything below that is noise, not a surface.
# AMBIGUITY: "it fits here" is not "it only fits here"
#
# The score this matcher returns is mean(likelihood) at the argmax. That is a
# measure of FIT. It carries no information about whether the geometry pins the
# answer down, and a correlative matcher in a near-symmetric room will happily
# report a confident score at the wrong place.
#
# MEASURED TWICE on this rover:
#   2026-10-18  the reference map was recorded off-HOME. Every later fix read
#               ~200 mm from truth at a comfortable score of 0.73, the fusion
#               agreed with it to 1-6 mm, and the global re-lock (relock_score
#               0.45) never fired because 0.73 is not a low score.
#   2026-10-19  the same reference, nine hours later, with the rover confirmed
#               ON HOME: 141 mm out at 0.728. The room had changed; re-recording
#               restored 12 mm at 0.984.
#
# Both times the score was mid-range and STABLE, which is the worst possible
# failure signature: nothing downstream has any reason to escalate.
#
# Rover 2 solves the same problem in fpms_localise.py by testing the
# determinant of the NORMALISED normal matrix H'WH/sum(w) - explicitly refusing
# to copy the reference implementation's bare `D < 0.001` because "an absolute
# determinant threshold is meaningless when the weights are unnormalised". That
# is a conditioning test: does this scan CONSTRAIN the solve.
#
# A correlative matcher has no normal matrix, so the equivalent here is the
# detection margin: how much better is the winner than the best DISTINCT
# alternative? A unique solution is an isolated peak. An ambiguous one has a
# rival somewhere else - displaced, or flipped in yaw - scoring nearly as well.
#
# A candidate counts as distinct if it is far in TRANSLATION or far in YAW. The
# yaw term matters on its own: a near-symmetric room's classic failure is a
# 180 degree flip at the correct position, which no translation test would see.
AMBIG_EXCL_MM = 180.0      # a rival nearer than this is the same peak
AMBIG_EXCL_DEG = 25.0      # ...or within this yaw of it
# The margin does not gate the fix, it SIZES ITS COVARIANCE. A hard threshold
# would need a magic number nobody has measured; inflating the uncertainty
# needs none and degrades gracefully - the EKF then down-weights an ambiguous
# fix by itself, which is what a covariance is for.
#
# This is the actual bug from 2026-10-18/19. _publish derived the covariance
# from the SCORE alone, so a confidently-wrong match (0.73, ~200 mm out) got a
# TIGHT covariance and dominated the fusion. The fused pose agreed with it to
# 1-6 mm while both were 200 mm from reality. A fix that cannot tell where it
# is must say so in the one field the filter actually reads.
AMBIG_MIN = 0.05           # floor, so a tie inflates sigma 20x rather than /0
# WHERE THE MARGIN IS MEASURED, and why not everywhere.
#
# First attempt asked for it on the FINAL refinement stage, whose box is
# +/-12 mm. Every pose in a 12 mm box is within AMBIG_EXCL_MM of the winner, so
# no distinct rival could ever be found, the "none found" case defaulted to
# 0.0 (= ambiguous), and every fix - including a verified 12 mm-accurate one -
# came out with a 630 mm sigma. Measured, caught, corrected.
#
# Ambiguity is a property of the ACQUISITION. The tracking search only ever
# looks within +/-140 mm of the prior, so by construction it cannot see a rival
# on the far side of the mat - which is exactly the failure that mattered: the
# GLOBAL search picking a confidently wrong place. So the margin is computed on
# the global coarse sweep (whole mat, 50 mm steps - room for a 180 mm
# exclusion) and then carried as a property of the lock until the next
# re-acquire.
#
# "No distinct rival anywhere on the mat" means UNIQUE, so it defaults to 1.0.
AMBIG_DEFAULT = 1.0

# THE COVARIANCE IS CALIBRATED, NOT GUESSED.
#
# The old model was pos_sigma = 0.03/score, linear in 1/score. Measured on this
# rover 2026-10-19, same rover, same position, two reference maps:
#
#     score 0.97  ->  real error  19 mm   (good reference, re-recorded)
#     score 0.73  ->  real error 139 mm   (stale reference, room had changed)
#
# A 7.3x worse error moved that model by 1.3x. THAT is why a confidently-wrong
# fix "sat in the filter looking as good as a strong one" - not because nothing
# measured the problem, but because the one field the EKF reads barely changed.
# The score discriminated cleanly all along; the covariance threw it away.
#
# Fitted through both points: sigma = SIG_REF * (S_REF/score)^SIG_POW
#     19 mm * (0.97/0.73)^7 = 19 * 7.3 = 139 mm      <- both points, exactly
#
# TWO POINTS IS A THIN FIT and the exponent is doing a lot of work. It is
# honest about direction and magnitude where it matters (a degraded fix is
# discounted hard) and it cannot be worse than linear-in-1/score, which was
# fitted to nothing at all. Re-fit when there are more paired
# (score, true error) samples - the pairs only exist when the rover is on a
# known pose, so collect them at every HOME placement.
SIG_REF_M = 0.019          # m of real error measured at S_REF
S_REF = 0.97               # the score it was measured at
SIG_POW = 7.0              # fitted through (0.97, 19mm) and (0.73, 139mm)
SIG_MAX_M = 1.50           # never claim better than useless; cap the blow-up
RANGE_MIN_M = 0.041


# ==========================================================================
# PURE-PYTHON MATCHER CORE (no ROS, importable by the offline test)
# ==========================================================================
class ScanMatcher:
    """Correlative scan-to-map matcher against a FIXED reference point set.

    The reference never changes after construction - this is localisation,
    not mapping. Build once from arena_ref.npz, then call locate() per scan.
    """

    def __init__(self, ref_pts=None, resolution_mm=20.0, sigma_mm=70.0,
                 max_points=160, logger=None):
        """ref_pts: Nx2 float array in arena mm, or None (matcher stays idle).

        resolution_mm  likelihood-field cell size. Finer = sharper peak but
                       more memory; 20 mm is well under the sensor's own
                       0.72 deg beam spacing at arena range.
        sigma_mm       width of the per-point kernel. This is the matcher's
                       tolerance to map error and to the mat's few real
                       objects not being in the reference; too tight and a
                       slightly-off reference never scores, too loose and the
                       peak is flat and the pose wanders.
        max_points     live scans are subsampled to this many beams before
                       matching, so cost does not depend on the 500-505 count.
        """
        self._log = logger or (lambda m: None)
        self.res = float(resolution_mm)
        self.sigma_mm = float(sigma_mm)
        self.max_points = int(max_points)
        self.ready = False
        self.field = None
        self.ox = self.oy = 0.0
        if ref_pts is not None:
            self.set_reference(ref_pts)

    # -- reference -> likelihood field --------------------------------------
    def set_reference(self, ref_pts):
        pts = np.asarray(ref_pts, dtype=np.float64).reshape(-1, 2)
        if pts.shape[0] < 3:
            self._log('reference has <3 points; matcher stays idle')
            self.ready = False
            return
        # Grid spans the reference bbox plus a 3-sigma skirt so a point's
        # kernel is never clipped at the edge.
        pad = 3.0 * self.sigma_mm
        self.ox = float(pts[:, 0].min() - pad)
        self.oy = float(pts[:, 1].min() - pad)
        nx = int(math.ceil((pts[:, 0].max() + pad - self.ox) / self.res)) + 1
        ny = int(math.ceil((pts[:, 1].max() + pad - self.oy) / self.res)) + 1
        field = np.zeros((ny, nx), dtype=np.float32)

        # Precompute one Gaussian kernel and stamp it at every reference
        # point, keeping the MAXIMUM where kernels overlap. Max, not sum, so
        # the field stays a proper 0..1 likelihood and a dense cluster of
        # reference points does not outscore a sparse but correct wall.
        rad = int(math.ceil(3.0 * self.sigma_mm / self.res))
        ax = np.arange(-rad, rad + 1) * self.res
        kx, ky = np.meshgrid(ax, ax)
        kernel = np.exp(-(kx * kx + ky * ky) / (2.0 * self.sigma_mm ** 2)).astype(np.float32)

        cix = np.round((pts[:, 0] - self.ox) / self.res).astype(int)
        ciy = np.round((pts[:, 1] - self.oy) / self.res).astype(int)
        for cx, cy in zip(cix, ciy):
            x0, x1 = cx - rad, cx + rad + 1
            y0, y1 = cy - rad, cy + rad + 1
            kx0 = max(0, -x0); ky0 = max(0, -y0)
            x0c, x1c = max(0, x0), min(nx, x1)
            y0c, y1c = max(0, y0), min(ny, y1)
            if x0c >= x1c or y0c >= y1c:
                continue
            patch = kernel[ky0:ky0 + (y1c - y0c), kx0:kx0 + (x1c - x0c)]
            view = field[y0c:y1c, x0c:x1c]
            np.maximum(view, patch, out=view)

        self.field = field
        self.ready = True
        self._log(f'reference: {pts.shape[0]} pts, field {nx}x{ny} @ {self.res:.0f} mm '
                  f'covering x[{self.ox:.0f},{self.ox + nx * self.res:.0f}] '
                  f'y[{self.oy:.0f},{self.oy + ny * self.res:.0f}] mm')

    # -- scoring ------------------------------------------------------------
    def _lookup(self, xs, ys):
        """Likelihood-field value at arena points (mm). Out of bounds -> 0."""
        ix = np.round((xs - self.ox) / self.res).astype(np.intp)
        iy = np.round((ys - self.oy) / self.res).astype(np.intp)
        ny, nx = self.field.shape
        ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
        out = np.zeros(xs.shape, dtype=np.float32)
        out[ok] = self.field[iy[ok], ix[ok]]
        return out

    def _search(self, pts, cx, cy, cyaw_deg, xy_half, xy_step, yaw_half,
                yaw_step, want_margin=False):
        """Best (x,y,yaw,score) over a box around (cx,cy,cyaw_deg).

        Vectorised per yaw: rotate the scan once, then score the whole
        translation grid in one gather. The python loop is only over yaw.

        want_margin also finds the best DISTINCT rival (see AMBIG_EXCL_MM) and
        records it on self.last_runner / self.last_margin. Only the final
        refinement stage asks for it, so the cost is one extra pass over a grid
        that was computed anyway.
        """
        xs = np.arange(cx - xy_half, cx + xy_half + 1e-6, xy_step)
        ys = np.arange(cy - xy_half, cy + xy_half + 1e-6, xy_step)
        yaws = np.arange(cyaw_deg - yaw_half, cyaw_deg + yaw_half + 1e-6, yaw_step)
        gx, gy = np.meshgrid(xs, ys)
        gx = gx.ravel()[:, None]          # M x 1
        gy = gy.ravel()[:, None]
        px, py = pts[:, 0], pts[:, 1]     # N
        best = (cx, cy, cyaw_deg, -1.0)
        grids = [] if want_margin else None
        for yaw in yaws:
            r = math.radians(yaw)
            c, s = math.cos(r), math.sin(r)
            rx = c * px - s * py          # body -> arena rotation, N
            ry = s * px + c * py
            X = gx + rx[None, :]          # M x N
            Y = gy + ry[None, :]
            score = self._lookup(X.ravel(), Y.ravel()).reshape(X.shape).mean(axis=1)
            if want_margin:
                grids.append(score)
            j = int(score.argmax())
            if score[j] > best[3]:
                best = (float(gx[j, 0]), float(gy[j, 0]), float(yaw), float(score[j]))
        if want_margin:
            self._runner_up(grids, yaws, gx.ravel(), gy.ravel(), best)
        return best

    def _runner_up(self, grids, yaws, gxf, gyf, best):
        """Best score at a pose DISTINCT from the winner -> the detection margin.

        Distinct = far in translation OR far in yaw, so a 180 degree flip at the
        right position is caught as well as a displaced rival.
        """
        bx, by, byaw, bscore = best
        far_xy = ((gxf - bx) ** 2 + (gyf - by) ** 2) > (AMBIG_EXCL_MM ** 2)
        runner = -1.0
        rpose = None
        for k, yaw in enumerate(yaws):
            dyaw = abs((yaw - byaw + 180.0) % 360.0 - 180.0)
            mask = far_xy if dyaw <= AMBIG_EXCL_DEG else None
            sc = grids[k]
            if mask is None:
                j = int(sc.argmax())                 # whole row is distinct
            else:
                if not mask.any():
                    continue
                masked = np.where(mask, sc, -1.0)
                j = int(masked.argmax())
                if masked[j] < 0.0:
                    continue
            if sc[j] > runner:
                runner = float(sc[j])
                rpose = (float(gxf[j]), float(gyf[j]), float(yaw))
        self.last_runner = runner
        self.last_runner_pose = rpose
        # margin: 1.0 = the winner stands alone, 0.0 = a rival ties it.
        # runner < 0 means NO distinct rival existed in the searched region,
        # which is evidence of uniqueness - not of ambiguity.
        if runner < 0.0 or bscore <= 0.0:
            self.last_margin = AMBIG_DEFAULT
        else:
            self.last_margin = max(0.0, 1.0 - runner / bscore)

    last_runner = -1.0
    last_runner_pose = None
    last_margin = AMBIG_DEFAULT
    lock_margin = AMBIG_DEFAULT      # ambiguity of the last GLOBAL acquisition

    def locate(self, scan_xy_body, prior=None):
        """Absolute pose from a body-frame scan -> (x_mm, y_mm, yaw_deg, score).

        prior=(x,y,yaw) runs the NARROW tracking search around it. prior=None
        runs the WIDE global search (whole mat x full yaw) that recovers the
        pose from anywhere. score is 0..1; low score means do not trust it -
        the caller should drop back to a global search or hold its last fix.
        """
        if not self.ready:
            return None
        pts = np.asarray(scan_xy_body, dtype=np.float64).reshape(-1, 2)
        if pts.shape[0] < 8:
            return None
        # Subsample to a fixed budget so cost is independent of the 500-505
        # point variability, and evenly so partial views stay representative.
        if pts.shape[0] > self.max_points:
            idx = np.linspace(0, pts.shape[0] - 1, self.max_points).astype(int)
            pts = pts[idx]

        if prior is None:
            # GLOBAL: coarse sweep of the whole mat and all yaws, then two
            # refinements. Only paid when lost - locked tracking never
            # reaches here.
            # The ONLY search wide enough to see a rival across the mat, so
            # the ambiguity of this acquisition is measured here and kept.
            best = self._search(pts, MAT_W_MM / 2.0, MAT_H_MM / 2.0, 180.0,
                                 xy_half=MAT_W_MM / 2.0 + 50.0, xy_step=50.0,
                                 yaw_half=180.0, yaw_step=5.0,
                                 want_margin=True)
            self.lock_margin = self.last_margin
            stages = [(60.0, 12.0, 8.0, 2.0), (18.0, 3.0, 2.0, 0.5)]
        else:
            # LOCAL: tight box around the prior, two refinements. Cheap enough
            # for every scan at 10 Hz.
            best = (prior[0], prior[1], prior[2], -1.0)
            stages = [(140.0, 20.0, 16.0, 3.0),
                      (36.0, 6.0, 4.0, 1.0),
                      (12.0, 2.0, 1.0, 0.25)]

        for xy_half, xy_step, yaw_half, yaw_step in stages:
            best = self._search(pts, best[0], best[1], best[2],
                                 xy_half, xy_step, yaw_half, yaw_step)
        # Tracking inherits the acquisition's margin: refining inside a 12 mm
        # box tells you nothing new about uniqueness.
        self.last_margin = self.lock_margin
        x, y, yaw, score = best
        return x, y, (yaw % 360.0), score


# ==========================================================================
# ROS 2 NODE WRAPPER (only imported/run under rclpy; the core above is pure)
# ==========================================================================
def _run_node():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Float32

    DEFAULT_REF = os.path.expanduser('~/arena_ref.npz')

    def yaw_to_quat(yaw_rad):
        # Same convention as odom_node.yaw_to_quat.
        return (0.0, 0.0, math.sin(yaw_rad / 2.0), math.cos(yaw_rad / 2.0))

    class LidarLocalizer(Node):
        def __init__(self):
            super().__init__('lidar_localizer')
            self.declare_parameter('ref_path', DEFAULT_REF)
            self.declare_parameter('accumulate', 3)      # scans stacked per fix
            self.declare_parameter('relock_score', 0.45)  # below -> go global
            self.declare_parameter('resolution_mm', 20.0)
            self.declare_parameter('sigma_mm', 70.0)

            ref_path = str(self.get_parameter('ref_path').value)
            self.n_acc = int(self.get_parameter('accumulate').value)
            self.relock = float(self.get_parameter('relock_score').value)

            ref = self._load_ref(ref_path)
            self.matcher = ScanMatcher(
                ref_pts=ref,
                resolution_mm=float(self.get_parameter('resolution_mm').value),
                sigma_mm=float(self.get_parameter('sigma_mm').value),
                logger=self.get_logger().info)

            # BEST_EFFORT / KEEP_LAST, matching scan_fixer and zone_map so the
            # subscription actually connects to /scan_fixed.
            q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                           history=HistoryPolicy.KEEP_LAST)
            self.pub_pose = self.create_publisher(
                PoseWithCovarianceStamped, '/fpms/lidar_pose', q)
            self.pub_score = self.create_publisher(Float32, '/fpms/lidar_pose_score', q)
            # how ALONE the winning pose is: 1.0 = isolated peak, 0.0 = tied
            self.pub_margin = self.create_publisher(
                Float32, '/fpms/lidar_pose_margin', q)
            self.create_subscription(LaserScan, '/scan_fixed', self.on_scan, q)

            self.buf = []            # recent body-point arrays to stack
            self.last = None         # last (x,y,yaw) estimate -> prior
            self.n = 0
            self.create_timer(10.0, self._log)
            if not self.matcher.ready:
                self.get_logger().warn(
                    f'no usable reference at {ref_path}: publishing NOTHING until one exists '
                    f'(expected npz with "pts" Nx2 in arena mm)')
            self.get_logger().info('lidar_localizer up: /scan_fixed -> /fpms/lidar_pose')

        def _load_ref(self, path):
            # G.read_text()-style silent-empty traps do not apply to np.load,
            # but a missing/corrupt file must fail CLOSED: no reference means
            # publish nothing, never a fabricated pose.
            if not os.path.exists(path):
                self.get_logger().warn(f'reference {path} absent')
                return None
            try:
                with np.load(path) as z:
                    if 'pts' not in z:
                        self.get_logger().error(f'{path} has no "pts" array')
                        return None
                    return np.asarray(z['pts'], dtype=np.float64)
            except Exception as e:
                self.get_logger().error(f'cannot load reference {path}: {e!r}')
                return None

        def _scan_to_body(self, m):
            """LaserScan -> Nx2 body-frame points in mm (laser_yaw applied,
            self-returns and invalid beams dropped)."""
            r = np.asarray(m.ranges, dtype=np.float64)
            i = np.arange(r.size)
            bearing = m.angle_min + i * m.angle_increment          # raw beam angle, rad
            # Exclude the rover's own structure by ANGLE (fixed bearing).
            bdeg = np.degrees(bearing) % 360.0
            self_ret = (bdeg >= SELF_ANGLE_MIN_DEG) & (bdeg <= SELF_ANGLE_MAX_DEG)
            good = np.isfinite(r) & (r >= RANGE_MIN_M) & (r <= m.range_max) & (~self_ret)
            r = r[good]
            ang = bearing[good] + LASER_YAW_RAD                     # askew-mount correction
            rmm = r * 1000.0
            return np.column_stack((rmm * np.cos(ang), rmm * np.sin(ang)))

        def on_scan(self, m):
            if not self.matcher.ready:
                return
            body = self._scan_to_body(m)
            if body.shape[0] < 8:
                return
            # Stack a few scans for density/partial-view robustness. Valid
            # only because the rover moves little in ~0.3 s; the matcher's
            # sigma absorbs that residual motion.
            self.buf.append(body)
            if len(self.buf) > self.n_acc:
                self.buf.pop(0)
            stacked = np.vstack(self.buf)

            # Seed from the last fix when we have a confident one; otherwise
            # search globally. This is what makes it work "from anywhere":
            # lose the lock and it re-acquires without a prior.
            prior = self.last
            res = self.matcher.locate(stacked, prior=prior)
            if res is None:
                return
            x, y, yaw, score = res
            if prior is not None and score < self.relock:
                # Tracking fit went bad (kidnapped, or drifted off the
                # reference). Re-acquire globally before trusting anything.
                res = self.matcher.locate(stacked, prior=None)
                if res is not None:
                    x, y, yaw, score = res

            self.last = (x, y, yaw) if score >= self.relock else None
            self.n += 1
            # Read the margin AFTER the final locate() - a re-acquire above
            # overwrites it, and the margin must describe the fix being
            # published, not the one that was rejected.
            self._publish(m.header.stamp, x, y, yaw, score,
                          self.matcher.last_margin)

        def _publish(self, stamp, x_mm, y_mm, yaw_deg, score, margin=-1.0):
            msg = PoseWithCovarianceStamped()
            msg.header.stamp = stamp
            msg.header.frame_id = 'map'          # arena frame == map frame
            msg.pose.pose.position.x = x_mm / 1000.0      # mm -> m for ROS
            msg.pose.pose.position.y = y_mm / 1000.0
            msg.pose.pose.position.z = 0.0
            qx, qy, qz, qw = yaw_to_quat(math.radians(yaw_deg))
            msg.pose.pose.orientation.x = qx
            msg.pose.pose.orientation.y = qy
            msg.pose.pose.orientation.z = qz
            msg.pose.pose.orientation.w = qw
            # Covariance from the score: a weak match must announce itself as
            # uncertain, not sit in the filter looking as good as a strong one.
            s = min(max(score, 1e-3), 1.0)
            # Calibrated against measured error (see SIG_REF_M). Steep on
            # purpose: a score of 0.73 earned 139 mm of real error and must
            # enter the filter saying so.
            sig = SIG_REF_M * (S_REF / s) ** SIG_POW
            # Ambiguity is a SECOND, weaker term. Measured 2026-10-19 it
            # separated good from confidently-wrong only 0.45 vs 0.34, so it is
            # not trusted to decide anything on its own - it only widens an
            # already-suspect fix. margin < 0 means "not measured".
            if margin >= 0.0:
                sig *= 1.0 / max(margin, AMBIG_MIN) ** 0.5
            sig = min(sig, SIG_MAX_M)
            pos_var = sig ** 2
            # yaw tracks position: same score, same confidence story
            yaw_var = (math.radians(2.0) * (sig / SIG_REF_M) ** 0.5) ** 2
            cov = [0.0] * 36
            cov[0] = pos_var      # x
            cov[7] = pos_var      # y
            cov[35] = yaw_var     # yaw
            msg.pose.covariance = cov
            self.pub_pose.publish(msg)
            self.pub_score.publish(Float32(data=float(score)))
            self.pub_margin.publish(Float32(data=float(margin)))

        def _log(self):
            if self.last is None:
                self.get_logger().info(f'{self.n} fixes; currently NO lock (searching global)')
            else:
                x, y, yaw = self.last
                self.get_logger().info(
                    f'{self.n} fixes; last ({x:.0f}, {y:.0f}) mm @ {yaw:.1f} deg')

    rclpy.init()
    node = LidarLocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    _run_node()


if __name__ == '__main__':
    main()
