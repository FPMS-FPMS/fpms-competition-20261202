"""Is the LiDAR's view blocked by something ON the rover? (2026-10-26)

At 15:57 a part of the rover (spray tube / its arm / a cable - it was moved when
the rover was slid back onto HOME) sat 7-8 cm in front of the scanner from -13
to +5 deg. Everything under 0.17 m is dropped as "the rover itself", so the M1
planner saw an EMPTY path straight ahead, planned a straight line through the
obstacle box hidden behind it, turned, saw the box, and refused - the third
unexplained "mission stopped" of the day.

Measured on every scan of the 14:54 and 15:22 recordings: a clear scanner has
ZERO beams closer than 15 cm (median 0, max 0). Blocked: 19 per scan. So a
handful of such beams, steady across scans, means something is in front of it.
"""
import time
import math

NEAR_M = 0.15            # closer than this is inside the rover's own outline
MIN_BEAMS = 3            # per scan (median over the scans looked at)
ARM_SECTOR_DEG = (-88.0, -28.0)   # operator 2026-10-26 21:52: "ignore the arm in the LiDAR". The refill
                                  # leaves the arm at 0 (lowest); the tube then sits 8 cm away at
                                  # -81..-34 deg. Near beams there are the arm, not a blocked view.


def near_beams(scan):
    """[(bearing_deg, range_m)] of the beams closer than NEAR_M."""
    out = []
    for i, r in enumerate(scan.ranges):
        if r == r and 0.0 < r < NEAR_M:
            a = (math.degrees(scan.angle_min + i * scan.angle_increment) + 180.0) % 360.0 - 180.0
            if ARM_SECTOR_DEG[0] <= a <= ARM_SECTOR_DEG[1]:
                continue                     # the spray arm (see ARM_SECTOR_DEG)
            out.append((a, r))
    return out


def assess(scans):
    """(blocked: bool, text) from a list of LaserScans."""
    if not scans:
        return False, "no scans to check"
    counts = sorted(len(near_beams(s)) for s in scans)
    med = counts[len(counts) // 2]
    if med < MIN_BEAMS:
        return False, "LiDAR view clear (%d beams under %.0f cm)" % (med, NEAR_M * 100)
    # 2026-10-29: the middle scan by TIME could have 0 near beams while the median COUNT said
    # blocked -> IndexError below (7x in the pose node). Use a scan that is actually blocked.
    beams = max((near_beams(s) for s in scans), key=len)
    if not beams:
        return False, "LiDAR view clear (no near beams)"
    angs = sorted(a for a, _ in beams)
    rng = sorted(r for _, r in beams)[len(beams) // 2]
    return True, ("LIDAR BLOCKED: %d beams closer than %.0f cm, at %+.0f..%+.0f deg, %.0f cm away - something "
                  "is in front of the scanner (spray tube, its arm, a cable?)" % (med, NEAR_M * 100, angs[0], angs[-1], rng * 100))


def check(chassis, n=5, timeout=4.0, wait_clear_s=20.0):
    """Look at n fresh scans from the stack's Chassis. (blocked, text)."""
    # 2026-10-30: a hand or a person close to the scanner must not end a mission before it starts
    t0 = time.time()
    while True:
        scans = []
        for _ in range(n):
            s = chassis.fresh_scan(timeout=timeout)
            if s is not None:
                scans.append(s)
        res = assess(scans)
        if not res[0] or time.time() - t0 >= wait_clear_s:
            return res
        time.sleep(1.0)
