"""Where Rover 2 sits vs its HOME mark, from THREE LANDMARKS ONLY: M1 (orange tree), M3 (red maple), Rover 1 (parked on
its HOME). Never the obstacles, never M2, never the backdrop (operator 2026-11-21: "it should get its relative pose based on
M1, R1, and M3. NEVER THE OBSTACLES or M2").

Body frame = x forward, y left (mm), as fpms_pose_core's seed_body.
SAVE (Set HOME here): from the view at the mark, each landmark's own LiDAR points = the points within SEARCH_MM of its
  expected place that are no more than FRONT_MM behind the nearest of them (the tree, not the backdrop 7-30 cm behind it).
CHECK (every Reset Pose): ICP of the live view onto those landmark points only (gate 300 -> 40 mm, each landmark weighted
  equally), then each landmark's residual; one that disagrees (> DROP_MM, e.g. Rover 1 parked off its HOME) is dropped and
  the pose solved from the other two. Fewer than two landmarks = no answer (never guess).
Result (forward_mm, left_mm, deg) = the rover's pose in the mark frame: + = forward / left / turned left."""
import math
import os

import numpy as np

LM_PATH = os.path.expanduser("~/.fpms_home_landmarks.npz")
# Expected places in the mark's body frame (x fwd, y left), measured 2026-11-21 16:3x from HOME (still scans):
#   M1 tree 16-21 deg left at 1.57-1.72 m, M3 maple 36-39 deg left at 1.81-1.86 m, Rover 1 59-70 deg left at 1.14-1.24 m.
EXPECTED = {"M1": (1536.0, 514.0), "M3": (1452.0, 1114.0), "R1": (512.0, 1074.0)}
SEARCH_MM = 300.0
FRONT_MM = 150.0
MIN_PTS = 3
DROP_MM = 30.0
GATES = (300.0, 200.0, 120.0, 80.0, 60.0, 40.0, 40.0, 40.0)


def extract(body, log=print):
    """{name: Nx2 points} of each landmark in the view `body` (Nx2), or a smaller dict for the ones not found."""
    body = np.asarray(body, dtype=float)
    rng = np.hypot(body[:, 0], body[:, 1])
    out = {}
    for name, e in EXPECTED.items():
        near = np.hypot(body[:, 0] - e[0], body[:, 1] - e[1]) < SEARCH_MM
        if near.sum() < MIN_PTS:
            log("HOME landmarks: %s NOT found near (%.0f fwd, %.0f left)" % (name, e[0], e[1]))
            continue
        front = near & (rng <= rng[near].min() + FRONT_MM)
        pts = body[front]
        out[name] = pts
        c = pts.mean(axis=0)
        log("HOME landmarks: %s = %d points, centre %.0f mm ahead, %.0f mm left (%.1f deg, %.0f mm)"
            % (name, len(pts), c[0], c[1], math.degrees(math.atan2(c[1], c[0])), math.hypot(*c)))
    return out


def save(body, log=print):
    lms = extract(body, log)
    np.savez(LM_PATH, **lms)
    return lms


def load():
    try:
        d = np.load(LM_PATH)
        return {k: d[k] for k in d.files}
    except Exception:                                        # noqa: BLE001
        return None


def _fit(P, Q, W):
    """Weighted 2-D rigid fit: R, t with R @ P + t ~= Q."""
    w = W / W.sum()
    pc, qc = (P * w[:, None]).sum(0), (Q * w[:, None]).sum(0)
    H = ((P - pc) * w[:, None]).T @ (Q - qc)
    th = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    return R, qc - R @ pc, th


def _icp(lms, live, names):
    R, t, th = np.eye(2), np.zeros(2), 0.0
    resid = {}
    for gate in GATES:
        P, Q, W = [], [], []
        moved = live @ R.T + t
        for n in names:
            ref = lms[n]
            d = np.hypot(moved[:, None, 0] - ref[None, :, 0], moved[:, None, 1] - ref[None, :, 1])
            j = d.argmin(axis=1)
            ok = d[np.arange(len(live)), j] < gate
            if ok.sum() < MIN_PTS:
                resid[n] = None
                continue
            P.append(live[ok]); Q.append(ref[j[ok]]); W.append(np.full(ok.sum(), 1.0 / ok.sum()))
            resid[n] = float(np.median(d[np.arange(len(live)), j][ok]))
        if sum(1 for n in names if resid.get(n) is not None) < 2:
            return None
        R, t, th = _fit(np.vstack(P), np.vstack(Q), np.concatenate(W))
    # final residual per landmark, with the final transform
    moved = live @ R.T + t
    for n in names:
        ref = lms[n]
        d = np.hypot(moved[:, None, 0] - ref[None, :, 0], moved[:, None, 1] - ref[None, :, 1]).min(axis=1)
        ok = d < GATES[-1]
        resid[n] = float(np.median(d[ok])) if ok.sum() >= MIN_PTS else None
    return R, t, th, resid


CELL_MM = 8.0
HIT_MM = 20.0            # a saved landmark point is "seen" when a live return is this close at the candidate placement
SEEN_MIN = 0.70          # a landmark counts when this share of its saved points is seen
SEARCH = ((200.0, 20.0, 8.0, 1.0), (24.0, 4.0, 1.2, 0.2), (5.0, 1.0, 0.25, 0.05))   # (+-mm, step, +-deg, step)


class _Live:
    """The live returns as a dilated occupancy grid: hit(points) -> bool per point."""
    def __init__(self, body):
        self.o = body.min(axis=0) - 100.0
        ij = np.floor((body - self.o) / CELL_MM).astype(int)
        self.g = np.zeros(ij.max(axis=0) + 3 + int(HIT_MM / CELL_MM) * 2, dtype=bool)
        k = int(round(HIT_MM / CELL_MM))
        for dx in range(-k, k + 1):
            for dy in range(-k, k + 1):
                if dx * dx + dy * dy <= k * k:
                    self.g[np.clip(ij[:, 0] + dx + k, 0, None), np.clip(ij[:, 1] + dy + k, 0, None)] = True
        self.k = k

    def hit(self, pts):
        ij = np.floor((pts - self.o) / CELL_MM).astype(int) + self.k
        ok = (ij[:, 0] >= 0) & (ij[:, 1] >= 0) & (ij[:, 0] < self.g.shape[0]) & (ij[:, 1] < self.g.shape[1])
        out = np.zeros(len(pts), dtype=bool)
        out[ok] = self.g[ij[ok, 0], ij[ok, 1]]
        return out


def _to_live(ref, f, l, deg):
    """Mark-frame points as a rover at (f, l, deg) in the mark frame sees them."""
    th = math.radians(deg)
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    return (ref - np.array([f, l])) @ R


def _search(lms, names, live, c=(0.0, 0.0, 0.0)):
    best = (c[0], c[1], c[2], -1.0)
    for mm, st, dg, dst in SEARCH:
        f0, l0, d0 = best[0], best[1], best[2]
        fs = np.arange(f0 - mm, f0 + mm + 1e-6, st); ls = np.arange(l0 - mm, l0 + mm + 1e-6, st)
        for deg in np.arange(d0 - dg, d0 + dg + 1e-6, dst):
            score = np.zeros((len(fs), len(ls)))
            for n in names:
                base = _to_live(lms[n], 0.0, 0.0, deg)           # rotation; the translation shifts in the rotated frame
                th = math.radians(deg); c_, s_ = math.cos(th), math.sin(th)
                hits = np.zeros((len(fs), len(ls)))
                for i, f in enumerate(fs):
                    # (ref - t) @ R = ref @ R - t @ R
                    sh = base - np.column_stack((f * c_ + ls * s_, -f * s_ + ls * c_))[:, None, :]
                    hits[i] = live.hit(sh.reshape(-1, 2)).reshape(len(ls), -1).mean(axis=1)
                score += hits / len(names)
            i, j = np.unravel_index(score.argmax(), score.shape)
            if score[i, j] > best[3]:
                best = (fs[i], ls[j], deg, score[i, j])
    seen = {n: float(live.hit(_to_live(lms[n], *best[:3])).mean()) for n in names}
    return best, seen


AGREE_MM, AGREE_DEG = 15.0, 0.6


def _refine(lms, names, body, init):
    """Fine fit from `init` on the landmark points only (gates 40 -> 20 mm): (f, l, deg, {name: median residual})."""
    th = math.radians(init[2])
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]]); t = np.array(init[:2], dtype=float)
    res = {}
    for gate in (40.0, 30.0, 25.0, 20.0, 20.0, 20.0):
        m = body @ R.T + t                                   # live -> mark frame
        P, Q, W = [], [], []
        for n in names:
            d = np.hypot(m[:, None, 0] - lms[n][None, :, 0], m[:, None, 1] - lms[n][None, :, 1])
            j = d.argmin(axis=1); dd = d[np.arange(len(m)), j]; ok = dd < gate
            if ok.sum() < MIN_PTS:
                return None
            P.append(body[ok]); Q.append(lms[n][j[ok]]); W.append(np.full(ok.sum(), 1.0 / ok.sum()))
            res[n] = float(np.median(dd[ok]))
        R, t, th = _fit(np.vstack(P), np.vstack(Q), np.concatenate(W))
    return float(t[0]), float(t[1]), math.degrees(th), res


def _solve(lms, names, body, live):
    b, seen = _search(lms, names, live)
    if min(seen.values()) < SEEN_MIN:
        return None, seen
    r = _refine(lms, names, body, b[:3])
    return r, seen


def _agree(a, b):
    return abs(a[0] - b[0]) <= AGREE_MM and abs(a[1] - b[1]) <= AGREE_MM and abs(a[2] - b[2]) <= AGREE_DEG


def where(lms, body, log=None):
    """(forward_mm, left_mm, deg, info) of the rover vs the mark, or None (never a guess).
    Robust start = the placement lining up the most landmark points; precise answer = a fine fit on the landmark points
    only. Each PAIR of landmarks is solved too: if one landmark is hidden or moved (Rover 1 parked off its HOME), the two
    pairs that contain it disagree with the third pair, and it is dropped. Ambiguous = refuse."""
    body = np.asarray(body, dtype=float)
    names = [n for n in ("M1", "M3", "R1") if n in lms]
    if len(names) < 2:
        return None
    live = _Live(body)
    pairs = {}
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            r, seen = _solve(lms, [names[i], names[j]], body, live)
            if r is not None:
                pairs[(names[i], names[j])] = (r, seen)
    if not pairs:
        return None
    if len(names) == 3 and len(pairs) == 3 and all(_agree(p[0], q[0]) for p in pairs.values() for q in pairs.values()):
        r, seen = _solve(lms, names, body, live)
        if r is not None:
            return r[0], r[1], r[2], {"used": names, "dropped": [], "resid_mm": {n: round(v, 1) for n, v in r[3].items()}}
    # one landmark is off: keep the pair that does not contain it - it must be the ONLY pair standing alone
    for keep, (r, seen) in pairs.items():
        odd = [n for n in names if n not in keep]
        others = [p for k, p in pairs.items() if k != keep]
        if len(names) == 3 and others and any(_agree(r, p[0]) for p in others):
            continue                                          # agrees with a pair holding the odd one: not the culprit
        if len(names) == 3 and len(pairs) == 3 and _agree(others[0][0], others[1][0]):
            continue                                          # the other two agree with each other: THIS pair is odd
        return r[0], r[1], r[2], {"used": list(keep), "dropped": odd, "resid_mm": {n: round(v, 1) for n, v in r[3].items()}}
    return None
