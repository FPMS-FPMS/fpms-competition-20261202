"""How far the body has rotated, measured from the RAW LiDAR scan.

WHY THIS EXISTS. The pivot used to close its loop on slam_toolbox's heading,
and slam cannot be trusted to report a turn on this rover. Measured 2026-10-14
during a single 1.2 s pivot:

    raw LiDAR scan   +36 deg
    raw gyro-z       +29 deg
    slam / arena     +1.7 deg

and standing still, SETTLED to 0 mm and 0.07 deg over 4 s, slam placed the
rover at (-532, 156) - off the mat - having moved its own stationary estimate
by about 640 mm between two reads. The scan itself was healthy at 9.99 Hz the
whole time, so this is slam's map matching, not the sensor. A frozen or lost
slam pose reads as PERFECT precision, which is the trap: repeated looks agree
to 0.0 mm and the number is still wrong.

So for the two or three seconds a pivot lasts, do not ask where the rover IS.
Ask only how far it has TURNED, which the raw scan answers directly:

  for a static room, a body rotation of d moves a feature from sensor angle t
  to t-d, so the whole range profile shifts by d/angle_increment beams. ROS
  LaserScan has index increasing with angle and CCW positive, so the SIGN of
  the shift is the sign of the physical rotation.

No map, no TF, no localisation, nothing to lose track of. It is also ABSOLUTE
against the reference scan rather than integrated, so unlike the gyro it
neither drifts nor needs a scale factor.

LIMITS, so this is not trusted further than it goes:
  - it measures rotation about the SCANNER, so a large translation during the
    turn contaminates it. A pivot translates little, and the caller already
    aborts past 130 mm of drift; `confident` also reports the residual.
  - resolution is one beam, 0.72 deg on the LD19's 500 points.
  - it only knows rotation SINCE the reference scan, so the caller still needs
    a heading source to decide what to aim AT. That is slam's job and this
    does not replace it.
"""
import math
import numpy as np

MIN_R, MAX_R = 0.17, 12.0


def prep(scan):
    """Ranges as float32 with everything unusable set to NaN.

    Short returns go too: the LD19 sees the rover's own cable at about 48 mm,
    and that rotates WITH the body, so it would argue for zero rotation.
    """
    r = np.asarray(scan.ranges, dtype=np.float32).copy()
    r[~np.isfinite(r) | (r < MIN_R) | (r > MAX_R)] = np.nan
    return r


class ScanRotation:
    """Rotation since a reference scan, in degrees, CCW positive."""

    def __init__(self, ref_scan):
        self.ref = prep(ref_scan)
        self.inc = math.degrees(ref_scan.angle_increment)
        self.n = self.ref.size
        self.last_k = 0

    def rotation(self, scan, window=24):
        """-> (degrees_ccw, residual, confident)

        Searches near the previous answer first, which keeps this ~1 ms in a
        10 Hz loop, and falls back to the full circle when that fit is poor -
        on the first call, or if the rover was moved between frames.
        """
        b = prep(scan)
        n = min(self.n, b.size)
        a, b = self.ref[:n], b[:n]
        near = self._search(a, b, n, range(self.last_k - window,
                                          self.last_k + window + 1))
        full = None
        if near is None or near[1] > 0.25:
            half = n // 2
            full = self._search(a, b, n, range(-half, half + 1))
        best = full if (near is None or (full is not None and full[1] < near[1])) else near
        if best is None:
            return 0.0, float('inf'), False
        k, resid, used = best
        self.last_k = k
        # Confident when the fit is tight AND most of the beams took part.
        # A sparse overlap can fit anything.
        return k * self.inc, resid, (resid < 0.25 and used > n * 0.35)

    def _search(self, a, b, n, ks):
        best = None
        for k in ks:
            kk = ((k % n) + n) % n
            ar = np.roll(a, -kk)          # ar[i] = a[i+k]
            m = np.isfinite(ar) & np.isfinite(b)
            used = int(m.sum())
            if used < n // 8:
                continue
            d = ar[m] - b[m]
            resid = float(np.dot(d, d)) / used
            if best is None or resid < best[1]:
                kc = k - n if k > n // 2 else (k + n if k < -n // 2 else k)
                best = (kc, resid, used)
        return best
