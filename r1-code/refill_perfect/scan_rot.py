"""TRUE signed rotation between two sets of LiDAR scans (before / after a turn in place), on the LAPTOP (never on the board).
Brute force: every rotation -180..180 (1 deg) x translation +-250 mm (25 mm), scored by how many AFTER points land on an
occupied cell of the BEFORE map; then refined (0.2 deg, 5 mm). Prints the best 3 rotations (a symmetric room would show
two close peaks). + = the rover turned LEFT (CCW).
    python3 scan_rot.py checked_turn_<stamp>.json"""
import json, math, sys
import numpy as np

LY = math.radians(6.0848)
CELL = 10.0


def pts(scans):
    out = []
    for amin, inc, rr in scans:
        for i, r in enumerate(rr):
            if 0.15 < r < 5.0:
                a = amin + i * inc + LY
                out.append((r * math.cos(a) * 1000.0, r * math.sin(a) * 1000.0))
    return np.array(out)


def occ(B, dil=2):
    lo = B.min(0) - 400.0
    ij = ((B - lo) / CELL).astype(int)
    shape = ij.max(0) + 1 + 900 // int(CELL)
    G = np.zeros(shape, bool)
    G[ij[:, 0], ij[:, 1]] = True
    for _ in range(dil):
        G2 = G.copy()
        G2[1:, :] |= G[:-1, :]; G2[:-1, :] |= G[1:, :]; G2[:, 1:] |= G[:, :-1]; G2[:, :-1] |= G[:, 1:]
        G = G2
    return G, lo


def score(G, lo, A, phi, tx, ty):
    c, s = math.cos(phi), math.sin(phi)
    X = A[:, 0] * c - A[:, 1] * s + tx
    Y = A[:, 0] * s + A[:, 1] * c + ty
    i = ((X - lo[0]) / CELL).astype(int)
    j = ((Y - lo[1]) / CELL).astype(int)
    ok = (i >= 0) & (j >= 0) & (i < G.shape[0]) & (j < G.shape[1])
    return int(G[i[ok], j[ok]].sum())


def main(f):
    d = json.load(open(f))
    B, A = pts(d['before']), pts(d['after'])
    rng = np.random.default_rng(0)
    A = A[rng.choice(len(A), min(900, len(A)), replace=False)]
    G, lo = occ(B)
    res = []
    T = np.arange(-250.0, 251.0, 25.0)
    for deg in range(-180, 180):
        phi = math.radians(deg)
        best = max((score(G, lo, A, phi, tx, ty), tx, ty) for tx in T for ty in T)
        res.append((best[0], deg, best[1], best[2]))
    res.sort(reverse=True)
    peaks = []
    for r in res:
        if all(abs(((r[1] - p[1] + 180) % 360) - 180) > 10 for p in peaks):
            peaks.append(r)
        if len(peaks) == 3:
            break
    s0, d0, tx0, ty0 = peaks[0]
    fine = max((score(G, lo, A, math.radians(d0 + dd), tx0 + ex, ty0 + ey), d0 + dd, tx0 + ex, ty0 + ey)
               for dd in np.arange(-1.5, 1.51, 0.2) for ex in np.arange(-25, 26, 5.0) for ey in np.arange(-25, 26, 5.0))
    print('%s: asked %+.1f | IMU %s | raw gyro %+.1f' % (f.split('/')[-1], d['asked'],
          '%+.1f' % d['imu'] if d['imu'] is not None else '-', d['gyro']))
    print('  TRUE (scan match): %+.1f deg (%d of %d points on the before-map) | other peaks: %s' % (
        fine[1], fine[0], len(A), ', '.join('%+d deg (%d)' % (p[1], p[0]) for p in peaks[1:])))
    print('  after the zero: gyro %s deg/s' % ' '.join('%+.1f' % c for c in d['creep_dps']))


if __name__ == '__main__':
    main(sys.argv[1])
