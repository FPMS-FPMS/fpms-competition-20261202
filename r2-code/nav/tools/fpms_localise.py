#!/usr/bin/env python3
"""
FPMS LiDAR localisation - likelihood-field scan-to-MAP matching.

WHY THIS EXISTS
---------------
phase6 estimates heading with lidar_rotation() (golden.py:4886), a
rotation-only scan-to-SCAN matcher: it searches for the single angular shift
that best aligns the current 360-bin range vector against a latched reference.
That model has no translation term. A skid-steer turn on this chassis also
moves the body, and body motion changes ranges in a way no rotation can
explain, so the residual exceeds TURN_V5_MAX_RESID (450mm) and the match is
vetoed. Every veto falls back to the gyro (golden.py:5289), a sensor recorded
as under-reading ~1.6x with inverted sign.

Worse, position is never corrected at all: _p5_odom["x"]/["y"] are only ever
integrated from get_motion_data() (golden.py:1094) and are never assigned from
any LiDAR quantity anywhere in phase6. The return trip replays the outbound
legs in reverse from _sr_meta, so outbound error is reproduced rather than
removed.

This module estimates the FULL pose (x, y, theta) by matching the live scan
against a map of the environment. Translation is a free parameter, so chassis
motion is measured rather than vetoed, and position is observed rather than
dead-reckoned.

FRAME CONVENTIONS - verified, do not "fix" these
------------------------------------------------
Scan (golden.py:5462 contract, and parse_d500 at golden.py:453):
    ranges are indexed by INTEGER DEGREE, 0 = straight ahead, increasing
    CLOCKWISE. The MQTT bridge publishes metres; disp_scan holds millimetres.
    A zero means "no return".
Arena (golden.py:1594-1596, confirmed at five sites):
    theta in radians, 0 = +Y ("up the arena"), increasing toward +X
    (clockwise). Heading vector is (sin t, cos t).

Both angles are therefore clockwise-positive, which makes the transform of a
scan bin b at range r from pose (x, y, t) simply:
    ax = x + r*sin(t + b)
    ay = y + r*cos(t + b)
That identity is the whole geometry of this file.

NOTE ON RANGE: phase6 drops returns beyond MAX_LIDAR_MM = 2600 at parse time
(golden.py:479), so the map is a 2.6m-radius view. In a 1000x1200 arena that
still covers the whole arena plus surrounding room structure.
"""

import json
import math

import numpy as np

CELL_MM = 20.0          # likelihood field resolution
SIGMA_MM = 70.0         # match tolerance: scan noise + map staleness
MARGIN_MM = 700.0       # field padding around the map cloud
MAX_RANGE_MM = 2600.0   # matches phase6 MAX_LIDAR_MM
MIN_RANGE_MM = 170.0    # matches phase6 SELF_FILTER_MM (165) with a little slack


# --------------------------------------------------------------- scan helpers

def frame_ranges_mm(fr):
    """MQTT telemetry frame -> 360-element millimetre array.

    The bridge publishes metres (golden.py:5550); everything here is mm.
    """
    r = fr.get("ranges_m") or []
    out = np.zeros(360, dtype=np.float64)
    n = min(360, len(r))
    if n:
        out[:n] = np.asarray(r[:n], dtype=np.float64) * 1000.0
    return out


def median_ranges_mm(frames, min_hits_frac=0.34):
    """Per-bearing median over several frames -> one low-noise 360 array.

    A bearing is kept only if enough frames saw a return there. Flickering
    edge bins would otherwise inject phantom points into the map.
    """
    if not frames:
        return np.zeros(360)
    arr = np.stack([frame_ranges_mm(f) for f in frames])
    out = np.zeros(360)
    need = max(2, int(len(frames) * min_hits_frac))
    for i in range(360):
        col = arr[:, i]
        col = col[col > 0]
        if len(col) >= need:
            out[i] = float(np.median(col))
    return out


def median_of_mm_arrays(arrays, min_hits_frac=0.34):
    """Per-bearing median over several 360-element mm arrays.

    Same as median_ranges_mm but for callers that already hold millimetres -
    inside phase6, _scan_vec() (golden.py:4348) hands over the raw buffer in
    mm, and round-tripping it through metres only adds float noise.
    """
    if not arrays:
        return np.zeros(360)
    arr = np.stack([np.asarray(a, dtype=np.float64) for a in arrays])
    out = np.zeros(360)
    need = max(2, int(len(arrays) * min_hits_frac))
    for i in range(360):
        col = arr[:, i]
        col = col[col > 0]
        if len(col) >= need:
            out[i] = float(np.median(col))
    return out


def ranges_to_local(ranges_mm):
    """360 mm array -> (N,2) sensor-frame points, x = right, y = forward.

    This is the pose-zero case of the arena transform: x = r*sin(b),
    y = r*cos(b) for bin b.
    """
    idx = np.nonzero(ranges_mm > 0)[0]
    if len(idx) == 0:
        return np.zeros((0, 2))
    r = ranges_mm[idx]
    keep = (r >= MIN_RANGE_MM) & (r <= MAX_RANGE_MM)
    idx, r = idx[keep], r[keep]
    if len(idx) == 0:
        return np.zeros((0, 2))
    a = np.radians(idx.astype(np.float64))
    return np.stack([r * np.sin(a), r * np.cos(a)], axis=1)


def local_to_arena(local, pose):
    """(N,2) sensor-frame points -> arena mm, given pose (x, y, theta).

    Rotation is clockwise-positive from +Y, so for a local point
    (px = right, py = forward):
        ax = x + py*sin(t) + px*cos(t)
        ay = y + py*cos(t) - px*sin(t)
    """
    x, y, t = pose
    c, s = math.cos(t), math.sin(t)
    px, py = local[:, 0], local[:, 1]
    return np.stack([x + py * s + px * c,
                     y + py * c - px * s], axis=1)


# ------------------------------------------------------------ likelihood field

class LikelihoodField:
    """Gaussian-of-distance-to-nearest-map-point grid with O(1) lookup.

    This is the standard likelihood-field sensor model: precompute a Euclidean
    distance transform of the map once, then scoring a pose is N array lookups
    instead of N nearest-neighbour searches. That is what makes a three-stage
    pose search cheap enough to run inside a control loop.
    """

    def __init__(self, cloud_mm, cell=CELL_MM, sigma=SIGMA_MM, margin=MARGIN_MM):
        from scipy import ndimage
        p = np.asarray(cloud_mm, dtype=np.float64)
        if len(p) < 10:
            raise ValueError("map needs >=10 points, got %d" % len(p))
        self.cell, self.sigma = float(cell), float(sigma)
        self.x0 = float(p[:, 0].min() - margin)
        self.y0 = float(p[:, 1].min() - margin)
        self.w = int((p[:, 0].max() + margin - self.x0) / cell) + 2
        self.h = int((p[:, 1].max() + margin - self.y0) / cell) + 2
        occ = np.ones((self.h, self.w), dtype=bool)
        ci = np.clip(((p[:, 0] - self.x0) / cell).astype(int), 0, self.w - 1)
        ri = np.clip(((p[:, 1] - self.y0) / cell).astype(int), 0, self.h - 1)
        occ[ri, ci] = False
        dist = ndimage.distance_transform_edt(occ) * cell
        self.field = np.exp(-0.5 * (dist / self.sigma) ** 2).astype(np.float32)
        self.cloud = p
        self.n_map = len(p)

    # -- single-pose scoring ------------------------------------------------

    def score_pose(self, local, pose):
        pts = local_to_arena(local, pose)
        return self._score_arena(pts)

    def _score_arena(self, pts):
        ci = ((pts[:, 0] - self.x0) / self.cell).astype(np.int32)
        ri = ((pts[:, 1] - self.y0) / self.cell).astype(np.int32)
        ok = (ci >= 0) & (ci < self.w) & (ri >= 0) & (ri < self.h)
        v = np.zeros(len(pts), dtype=np.float32)
        if ok.any():
            v[ok] = self.field[ri[ok], ci[ok]]
        return float(v.mean()), float((v > 0.5).mean())

    # -- batched pose-grid scoring -----------------------------------------

    def score_batch(self, local, thetas, txs, tys):
        """Score a full (theta, ty, tx) pose grid.

        Rotating the cloud once per theta and then broadcasting translations
        is what keeps this fast: translation is a pure index offset into the
        field, so the inner work is array indexing, not trigonometry.
        """
        TX = np.asarray(txs, dtype=np.float64)
        TY = np.asarray(tys, dtype=np.float64)
        out = np.empty((len(thetas), len(TY), len(TX)), dtype=np.float32)
        px, py = local[:, 0], local[:, 1]
        for ti, t in enumerate(thetas):
            c, s = math.cos(t), math.sin(t)
            rx = py * s + px * c
            ry = py * c - px * s
            ci = ((rx[None, :] + TX[:, None] - self.x0) / self.cell)
            ci = ci.astype(np.int32)                       # (nTX, N)
            okc = (ci >= 0) & (ci < self.w)
            cic = np.clip(ci, 0, self.w - 1)
            for yi in range(len(TY)):
                ri = int(0)  # placeholder to keep names obvious below
                riv = ((ry + TY[yi] - self.y0) / self.cell).astype(np.int32)
                okr = (riv >= 0) & (riv < self.h)
                rvc = np.clip(riv, 0, self.h - 1)
                vals = self.field[rvc[None, :], cic]       # (nTX, N)
                good = okr[None, :] & okc
                out[ti, yi, :] = np.where(good, vals, 0.0).mean(axis=1)
        return out


# ----------------------------------------------------------------- localiser

class Localiser:
    """Three-stage coarse-to-fine pose search seeded by a prior."""

    def __init__(self, field, lidar_offset=(0.0, 0.0)):
        self.field = field
        # Sensor position in the chassis frame (x = right, y = forward), mm.
        # Zero until calibrated by an in-place spin; see calibrate_offset().
        self.lidar_offset = tuple(lidar_offset)

    def localise(self, ranges_mm, prior, win_mm=300.0, win_deg=25.0):
        """Estimate sensor pose from a raw 360 mm array, seeded by `prior`.

        Returns a dict. `ok` False means the scan was unusable; a low
        `inlier` or `margin` means the pose is not trustworthy even when
        `ok` is True - the caller must check, not just read `pose`.
        """
        local = ranges_to_local(ranges_mm)
        if len(local) < 40:
            return {"ok": False, "reason": "only %d usable returns" % len(local)}
        px, py, pt = float(prior[0]), float(prior[1]), float(prior[2])

        # stage 1 - coarse: 40mm / 2deg over the full prior window
        th = np.radians(np.arange(-win_deg, win_deg + 1e-9, 2.0)) + pt
        tx = np.arange(-win_mm, win_mm + 1e-9, 40.0) + px
        ty = np.arange(-win_mm, win_mm + 1e-9, 40.0) + py
        sc = self.field.score_batch(local, th, tx, ty)
        pose, peak, second = _peak(sc, th, tx, ty)
        coarse_peak, coarse_second = peak, second

        # stage 2 - medium: 9mm / 0.5deg
        th = np.radians(np.arange(-2.5, 2.5 + 1e-9, 0.5)) + pose[2]
        tx = np.arange(-45.0, 45.0 + 1e-9, 9.0) + pose[0]
        ty = np.arange(-45.0, 45.0 + 1e-9, 9.0) + pose[1]
        sc = self.field.score_batch(local, th, tx, ty)
        pose, peak, _ = _peak(sc, th, tx, ty)

        # stage 3 - fine: 2.5mm / 0.15deg
        th = np.radians(np.arange(-0.6, 0.6 + 1e-9, 0.15)) + pose[2]
        tx = np.arange(-10.0, 10.0 + 1e-9, 2.5) + pose[0]
        ty = np.arange(-10.0, 10.0 + 1e-9, 2.5) + pose[1]
        sc = self.field.score_batch(local, th, tx, ty)
        pose, peak, _ = _peak(sc, th, tx, ty)

        mean_v, inlier = self.field._score_arena(local_to_arena(local, pose))
        # Peak sharpness: how much better the winner is than the best pose
        # well away from it. A flat landscape means the scene cannot pin the
        # pose down (a long featureless corridor), and must not be trusted.
        margin = (coarse_peak - coarse_second) / coarse_peak if coarse_peak > 1e-6 else 0.0
        return {
            "ok": True,
            "pose": (float(pose[0]), float(pose[1]), float(pose[2])),
            "theta_deg": math.degrees(pose[2]) % 360.0,
            "score": float(mean_v),
            "inlier": float(inlier),
            "margin": float(margin),
            "n_points": int(len(local)),
            "d_prior_mm": float(math.hypot(pose[0] - px, pose[1] - py)),
            "d_prior_deg": float(math.degrees(_wrap(pose[2] - pt))),
        }


def _peak(sc, th, tx, ty):
    """Argmax of a (theta, ty, tx) score cube plus the best rival peak."""
    k = int(np.argmax(sc))
    ti, yi, xi = np.unravel_index(k, sc.shape)
    best = float(sc[ti, yi, xi])
    masked = sc.copy()
    t0, t1 = max(0, ti - 2), min(sc.shape[0], ti + 3)
    y0, y1 = max(0, yi - 3), min(sc.shape[1], yi + 4)
    x0, x1 = max(0, xi - 3), min(sc.shape[2], xi + 4)
    masked[t0:t1, y0:y1, x0:x1] = -1.0
    second = float(masked.max()) if masked.size else 0.0
    return (float(tx[xi]), float(ty[yi]), float(th[ti])), best, second


def _wrap(a):
    """Wrap radians to (-pi, pi]."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


# --------------------------------------------------------------------- map io

def build_map(frames_by_pose):
    """Build a map point cloud from [(frames, pose), ...].

    Each entry is a list of raw telemetry frames captured while stationary at
    a known arena pose. Median-filtering each vantage point before adding it
    keeps flicker out of the map.
    """
    clouds = []
    for frames, pose in frames_by_pose:
        med = median_ranges_mm(frames)
        local = ranges_to_local(med)
        if len(local) >= 20:
            clouds.append(local_to_arena(local, pose))
    if not clouds:
        raise ValueError("no usable vantage points")
    return np.vstack(clouds)


def save_map(path, cloud, meta=None):
    with open(path, "w") as fh:
        json.dump({"cloud": np.asarray(cloud).round(1).tolist(),
                   "meta": meta or {}}, fh)


def load_map(path):
    with open(path) as fh:
        d = json.load(fh)
    return np.asarray(d["cloud"], dtype=np.float64), d.get("meta", {})
