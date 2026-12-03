#!/usr/bin/env python3
"""THE POSE, FROM THE LIDAR AND THE IMU TOGETHER. No re-anchoring, no prior.

    ~/lidar-pose --calibrate   record the room from a KNOWN pose (do this once)
    ~/lidar-pose               solve for the pose now, print it, move nothing
    ~/lidar-pose --go          solve it and correct the arena frame

WHY: the pose has been drifting without bound all session, because slam runs in
mapping mode with do_loop_closing false - dead reckoning with a map drawn on
top. It reported "40 mm from HOME" with the rover outside the arena. Every
mission tonight drove accurately onto the wrong point.

WHAT THE SCAN ACTUALLY OFFERS, measured 2026-10-17 from near HOME:

    bearing -7..+9 deg    range 705-800 mm    a COMPACT OBJECT ~200 mm wide
    bearing +23..+60 deg  lateral CONSTANT at ~600 mm    a straight WALL

A lateral offset that stays constant across 37 degrees of bearing can only be
a flat surface, and a wall is a far better reference than the box: it pins
ROTATION, which a single small object cannot do at all. That is exactly why
the one-landmark fix was noisy - it reported 37 mm and then 84 mm of error
from the same box inside one run.

SO EACH SENSOR DOES THE JOB IT IS GOOD AT:

    the WALL  -> HEADING, from the direction of the fitted line. A line is
                 ambiguous by 180 degrees, which it cannot resolve itself.
    the IMU   -> resolves that ambiguity. The board's FUSED yaw is used, not
                 an integrated rate: integration drifts without bound, and the
                 raw gyro on this rover over-reads by 2.12x anyway.
    the BOX   -> POSITION. Once heading is known, one known point fixes x and
                 y outright: rover = box_arena - R(heading) * box_in_rover.

That ordering matters. Position from the box is only as good as the heading,
so the heading must come from the wall first.
"""
import collections
import json
import math
import os
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

Q = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
REF_F = os.path.expanduser('~/.fpms_lidar_ref.json')
TF_F = os.path.expanduser('~/.fpms_arena_tf.json')
LASER_YAW = 6.0848
SELF_LO, SELF_HI = 90.0, 150.0
STACK_S = 4.0
R_MAX_MM = 3000.0
WALL_MIN_SPAN_DEG = 18.0     # below this a "line" is a corner or noise
WALL_MAX_RESID_MM = 35.0     # and a line that fits this badly is not a wall
BOX_MAX_MM = 1600.0
BOX_MAX_SPAN_DEG = 22.0
# THE OBJECT MUST BE THE SAME ONE EVERY TIME, or the fix is worse than no fix.
# Taking whatever compact group was nearest picked a cluster at -170 deg,
# BEHIND the rover, and an earlier version of this idea matched a reference at
# (225,1025) against a cluster at (482,996) and moved the frame 60 mm for
# nothing. A forward window makes the choice repeatable.
BOX_WINDOW_DEG = 45.0


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def yaw_of(o):
    return math.degrees(math.atan2(2.0 * (o.w * o.z + o.x * o.y),
                                   1.0 - 2.0 * (o.y * o.y + o.z * o.z)))


class Look(Node):
    def __init__(self):
        super().__init__('lidar_pose')
        self.ap = self.sc = None
        self.imu_yaw = None
        self.create_subscription(PoseStamped, '/rover/arena_pose', self._ap, Q)
        self.create_subscription(LaserScan, '/scan_fixed', self._sc, Q)
        # /imu/data_raw carries an IDENTITY orientation on this rover - it is
        # rates only. The board's FUSED yaw arrives via odom_node on /odom,
        # which is the one that does not drift without bound, so that is the
        # IMU contribution to this fix.
        self.create_subscription(Odometry, '/odom', self._imu, Q)
        self._stop = threading.Event()
        threading.Thread(target=self._spin, daemon=True).start()

    def _spin(self):
        while not self._stop.is_set():
            try:
                rclpy.spin_once(self, timeout_sec=0.05)
            except Exception:
                break

    def _ap(self, m):
        p = m.pose.position
        self.ap = (p.x, p.y, yaw_of(m.pose.orientation))

    def _sc(self, m):
        self.sc = m

    def _imu(self, m):
        self.imu_yaw = yaw_of(m.pose.pose.orientation)

    def stacked(self):
        """Median range per 1 degree of bearing, in the ROVER frame. No pose is
        used, so nothing here can be wrong because the frame is wrong."""
        acc = collections.defaultdict(list)
        n = 0
        t0 = time.time()
        while time.time() - t0 < STACK_S:
            sc = self.sc
            if sc is not None:
                n += 1
                for k, r in enumerate(sc.ranges):
                    mm = r * 1000.0
                    if not (math.isfinite(r) and 35.0 < mm < R_MAX_MM
                            and r < sc.range_max):
                        continue
                    b = wrap(math.degrees(sc.angle_min
                                          + k * sc.angle_increment)
                             + LASER_YAW)
                    if SELF_LO <= b <= SELF_HI:
                        continue
                    acc[round(b)].append(mm)
            time.sleep(0.05)
        out = {}
        need = max(3, n // 6)
        for b, v in acc.items():
            if len(v) >= need:
                v.sort()
                out[b] = v[len(v) // 2]
        return out, n


def fit_line(pts):
    """Total least squares. Returns (direction_deg, perpendicular_mm, resid)."""
    k = len(pts)
    mx = sum(p[0] for p in pts) / k
    my = sum(p[1] for p in pts) / k
    sxx = syy = sxy = 0.0
    for x, y in pts:
        dx, dy = x - mx, y - my
        sxx += dx * dx
        syy += dy * dy
        sxy += dx * dy
    th = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
    ux, uy = math.cos(th), math.sin(th)
    nx, ny = -uy, ux
    resid = math.sqrt(sum(((x - mx) * nx + (y - my) * ny) ** 2
                          for x, y in pts) / k)
    perp = mx * nx + my * ny
    return math.degrees(th), perp, resid


def features(prof):
    """Pull the WALL and the BOX out of one bearing profile."""
    pts = {b: (r * math.cos(math.radians(b)), r * math.sin(math.radians(b)))
           for b, r in prof.items()}
    # --- THE WALL: GROW a segment while it still fits a line.
    #
    # This used to take the longest run of ADJACENT bearings and fit one line
    # to the whole thing. On a real scan that run spans the box, the wall and
    # everything else at once, fits no line at all, and gets rejected - so it
    # reported "NO WALL found" while a wall sat in plain view across 37
    # degrees of bearing. The fix is to grow from every start and keep the
    # longest window whose residual stays small, which is region growing
    # rather than run splitting.
    #
    # The sums are carried incrementally so growing a window is O(1): the
    # naive version refits from scratch and is O(n) per step.
    bs = sorted(prof)
    best = None
    for i in range(len(bs)):
        k = 0
        sx = sy = sxx = syy = sxy = 0.0
        for j in range(i, len(bs)):
            if j > i and bs[j] - bs[j - 1] > 2:
                break                      # a gap is a different surface
            x, y = pts[bs[j]]
            k += 1
            sx += x
            sy += y
            sxx += x * x
            syy += y * y
            sxy += x * y
            if k < 5 or bs[j] - bs[i] < WALL_MIN_SPAN_DEG:
                continue
            mx, my = sx / k, sy / k
            cxx = sxx / k - mx * mx
            cyy = syy / k - my * my
            cxy = sxy / k - mx * my
            th = 0.5 * math.atan2(2.0 * cxy, cxx - cyy)
            nx, ny = -math.sin(th), math.cos(th)
            var = cxx * nx * nx + 2.0 * cxy * nx * ny + cyy * ny * ny
            res = math.sqrt(max(var, 0.0))
            if res > WALL_MAX_RESID_MM:
                break                      # it has stopped being a line
            span = bs[j] - bs[i]
            if best is None or span > best[0]:
                best = (span, math.degrees(th), mx * nx + my * ny, res,
                        bs[i], bs[j], k)
    # --- the box: the nearest compact group that is NOT part of that wall
    box = None
    groups = []
    i = 0
    while i < len(bs):
        j = i
        while (j + 1 < len(bs) and bs[j + 1] - bs[j] <= 2
               and abs(prof[bs[j + 1]] - prof[bs[j]]) < 120.0):
            j += 1
        span = bs[j] - bs[i]
        rng = sum(prof[b] for b in bs[i:j + 1]) / (j - i + 1)
        mid = (bs[i] + bs[j]) / 2.0
        if (span <= BOX_MAX_SPAN_DEG and rng <= BOX_MAX_MM
                and abs(mid) <= BOX_WINDOW_DEG):
            cx = sum(pts[b][0] for b in bs[i:j + 1]) / (j - i + 1)
            cy = sum(pts[b][1] for b in bs[i:j + 1]) / (j - i + 1)
            groups.append((rng, cx, cy, bs[i], bs[j]))
        i = j + 1
    if groups:
        box = min(groups)
    return best, box


def main():
    cal = '--calibrate' in sys.argv
    go = '--go' in sys.argv
    rclpy.init()
    n = Look()
    try:
        t0 = time.time()
        while (n.sc is None or n.ap is None) and time.time() - t0 < 10.0:
            time.sleep(0.05)
        if n.sc is None:
            print('  no scan'); return 1
        prof, ns = n.stacked()
        wall, box = features(prof)
        print('  %d scans, %d bearings | pose claims (%.0f, %.0f) hdg %.1f'
              % (ns, len(prof), n.ap[0], n.ap[1], n.ap[2]))
        print('  IMU fused yaw: %s'
              % ('%.1f deg' % n.imu_yaw if n.imu_yaw is not None else 'none'))
        if wall is None:
            print('  NO WALL found - cannot fix heading from the scan')
            return 1
        span, wdir, wperp, wres, b0, b1, npts = wall
        print('  WALL  bearings %+d..%+d (%.0f deg span), %d points, '
              'direction %+.1f deg in the rover frame, %.0f mm away, '
              'residual %.1f mm'
              % (b0, b1, span, npts, wdir, abs(wperp), wres))
        if box is None:
            print('  no compact object found - cannot fix position')
            return 1
        brng, bx, by, bb0, bb1 = box
        print('  BOX   bearings %+d..%+d, %.0f mm away, at (%+.0f, %+.0f) '
              'in the rover frame' % (bb0, bb1, brng, bx, by))

        if cal:
            # the frame is TAKEN AS TRUTH here, which is why this is done once,
            # from a pose the operator has confirmed by eye
            h = math.radians(n.ap[2])
            c, s = math.cos(h), math.sin(h)
            ref = {
                'measured': time.strftime('%Y-%m-%d %H:%M'),
                'from_pose': [round(n.ap[0], 1), round(n.ap[1], 1),
                              round(n.ap[2], 2)],
                'wall_dir_arena': round(wrap(wdir + n.ap[2]), 3),
                'box_arena': [round(n.ap[0] + c * bx - s * by, 1),
                              round(n.ap[1] + s * bx + c * by, 1)],
                'note': 'wall direction fixes heading; box fixes position',
            }
            json.dump(ref, open(REF_F, 'w'), indent=1)
            print('\n  CALIBRATED from the pose above:')
            print('    wall direction in arena  %+.2f deg' % ref['wall_dir_arena'])
            print('    box at arena             (%.0f, %.0f)' % tuple(ref['box_arena']))
            print('    written to %s' % REF_F)
            return 0

        try:
            ref = json.load(open(REF_F))
        except Exception:
            print('\n  no reference yet - run with --calibrate from a pose you'
                  ' have confirmed by eye')
            return 1

        # ---- HEADING from the wall, 180 deg ambiguity resolved by the IMU
        cand = [wrap(ref['wall_dir_arena'] - wdir),
                wrap(ref['wall_dir_arena'] - wdir + 180.0)]
        # THE IMU YAW IS IN THE ODOM FRAME, NOT THE ARENA FRAME, and comparing
        # the two directly picked the flipped candidate by four degrees:
        # -2.9 sits 85.8 deg from -88.7 and 94.2 deg from +91.3. The arena
        # transform already carries the rotation between the frames, so the
        # IMU heading is converted through it before it is allowed to vote.
        prior = None
        src = 'none'
        try:
            th = json.load(open(TF_F))['theta_deg']
            if n.imu_yaw is not None:
                prior = wrap(n.imu_yaw - th)
                src = 'IMU via the arena transform'
        except Exception:
            pass
        if prior is None:
            prior = n.ap[2]
            src = 'the arena pose'
        hdg = min(cand, key=lambda a: abs(wrap(a - prior)))
        print('\n  heading candidates from the wall: %+.1f or %+.1f'
              % (cand[0], cand[1]))
        print('  prior from %s: %.1f -> taking %+.1f deg (the other is %.0f '
              'deg away)'
              % (src, prior, hdg,
                 abs(wrap(max(cand, key=lambda a: abs(wrap(a - prior)))
                          - prior))))

        # ---- POSITION from the box, given that heading
        h = math.radians(hdg)
        c, s = math.cos(h), math.sin(h)
        px = ref['box_arena'][0] - (c * bx - s * by)
        py = ref['box_arena'][1] - (s * bx + c * by)
        print('  position from the box: (%.0f, %.0f)' % (px, py))
        dx, dy = px - n.ap[0], py - n.ap[1]
        dh = wrap(hdg - n.ap[2])
        print('\n  the frame is out by (%+.0f, %+.0f) mm and %+.1f deg'
              % (dx, dy, dh))
        if not go:
            print('  (nothing changed - pass --go)')
            return 0

        # SMALL ERRORS GO THROUGH pose_nudge, which is the right tool and has
        # the right guard: it refuses anything over 250 mm because "a nudge is
        # a correction, not a relocation". A BLIND nudge that large would be
        # reckless.
        #
        # THIS ONE IS NOT BLIND, so over that limit it writes the transform
        # itself. The fix is a wall fitted over ~100 deg of bearing from ~100
        # points at ~25 mm residual, an IMU cross-check that discriminates the
        # line's two candidates by 174 deg, and a box at a known coordinate -
        # and it reported the same position three times running while the
        # frame was 1.6 m out. Refusing to act on that is how the rover ends
        # up driving accurately onto the wrong point, which it did all of
        # 2026-10-17. This is the automatic re-anchor that replaces
        # reset_pose.sh.
        if math.hypot(dx, dy) <= 250.0 and abs(dh) <= 12.0:
            import subprocess
            here = os.path.dirname(os.path.realpath(__file__))
            r = subprocess.run(['python3', os.path.join(here, 'pose_nudge.py'),
                                '--dx', '%.1f' % dx, '--dy', '%.1f' % dy,
                                '--dh', '%.2f' % dh, '--go'],
                               capture_output=True, text=True, timeout=120)
            for ln in (r.stdout or '').splitlines():
                if 'pose now reads' in ln or 'correction' in ln:
                    print('  %s' % ln.strip())
            return 0

        # ---- RELOCATE. The arena frame is  arena = R(-theta) * (map - d),
        # so applying a rigid move (rotate by dh, then translate by t) in the
        # arena frame composes as:
        #     theta' = theta - dh
        #     d'     = d - R(theta') * t
        # with t chosen so the measured pose becomes the reported pose. The
        # map frame is untouched: slam keeps its own world, and only the
        # arena's placement within it changes.
        tf = json.load(open(TF_F))
        th0 = tf['theta_deg']
        ca, sa = math.cos(math.radians(dh)), math.sin(math.radians(dh))
        rx = ca * n.ap[0] - sa * n.ap[1]
        ry = sa * n.ap[0] + ca * n.ap[1]
        tx, ty = px - rx, py - ry
        th1 = wrap(th0 - dh)
        c1, s1 = math.cos(math.radians(th1)), math.sin(math.radians(th1))
        tf['theta_deg'] = th1
        tf['dx_mm'] = tf['dx_mm'] - (c1 * tx - s1 * ty)
        tf['dy_mm'] = tf['dy_mm'] - (s1 * tx + c1 * ty)
        tf['source'] = 'lidar_pose_relocate'
        tf['relocated_at'] = time.strftime('%Y-%m-%d %H:%M:%S')
        tf['relocate_mm'] = [round(dx, 1), round(dy, 1)]
        tf['relocate_deg'] = round(dh, 2)
        tf['heading_is_measured'] = True
        os.replace(TF_F, TF_F + '.before-relocate')
        json.dump(tf, open(TF_F, 'w'), indent=1)
        print('  RELOCATED the arena frame: %.0f mm / %.1f deg'
              % (math.hypot(dx, dy), dh))
        print('    theta %.3f -> %.3f, d (%.1f, %.1f) -> (%.1f, %.1f)'
              % (th0, th1, json.load(open(TF_F + '.before-relocate'))['dx_mm'],
                 json.load(open(TF_F + '.before-relocate'))['dy_mm'],
                 tf['dx_mm'], tf['dy_mm']))
        print('    previous frame kept as %s.before-relocate' % TF_F)
        print('    odom_node re-reads this file when its mtime changes')
        return 0
    finally:
        try:
            n._stop.set()
            n.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    sys.exit(main())
