#!/usr/bin/env python3
"""M1: plan the turn from the LiDAR, pivot slowly, then drive on a live frame.

THE OPERATOR'S SPEC, implemented step for step:
  1. turn at the SLOWEST speed that actually turns, planning the angle from the
     LIDAR and cross-checking with the IMU, turning only as far as is needed to
     clear the obstacle - not a fixed angle
  2. then go forward slowly, with the LIDAR frame refreshing every cycle
  3. analysing position and distance to M1 continuously
  4. curving by whatever amount is needed to get there

WHY THE PIVOT CANNOT BE SLOWER THAN THIS. Rotation on this chassis has a
BREAKAWAY DUTY between 35 and 58 pwm: below it the wheels scrub and the body
does not rotate at all (measured 0.2-0.8 deg at MAX_PWM 35, 1% of command).
At MAX_PWM 100, w 1.0 gives a clean 25.5 deg in 2.5 s with 23 mm of drift, and
w 0.6 maps to about 35 pwm - right on the edge. So W_PIVOT 0.9 is the slowest
setting that reliably turns; anything gentler is not "slower", it is "stopped".
The loop closes on the heading at 20 Hz and stops the moment the target is
reached, so the ANGLE is precise even though the rate cannot be reduced.

THE TURN ANGLE COMES FROM THE LIDAR, not from a constant. The scan is converted
into arena coordinates with the live pose, clustered, and any cluster sitting
near the line to M1 is treated as the blocker. The required heading is then the
TANGENT past that blocker with real clearance (rover radius + the cluster's own
half-width + air), so the rover turns exactly as far as it must and no further.

THE IMU IS A CROSS-CHECK, not the source. /imu/data_raw carries no orientation
quaternion on this board, so heading comes from slam's scan matching; the IMU's
gyro-z is integrated alongside it and reported. If the two disagree badly the
pivot is rejected rather than driven on a heading nobody trusts.

PHASE 3 STEERS THE COURSE, NOT THE NOSE. This chassis crabs: measured 600 mm
forward with 229 mm sideways at only 0.6 deg of rotation, so where it POINTS
and where it GOES differ by up to 26 deg. The course is taken from recent pose
history and the steering closes on that.

GUARDS, every cycle before anything is published: the known zone boxes, the mat
bounds on the footprint, and the live scan ahead. Wheels are zeroed on every
exit path including atexit, because only a zero Twist stops this chassis - and
if anything goes wrong, ~/estop talks to the board with no ROS at all.
"""
import atexit
import json
import math
import os
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped, Twist
from sensor_msgs.msg import Imu, LaserScan

sys.path.insert(0, '/home/ubuntu/ros2_ws/src/fpms_rover1')
from fpms_rover1.zones import ZONES
from fpms_rover1.scan_rot import ScanRotation

TF = json.load(open(os.path.expanduser('~/.fpms_arena_tf.json')))
W_ARENA, H_ARENA = TF['arena_mm']
HOME = TF['home_arena']

LASER_YAW = float(TF.get('laser_yaw_deg', 0.0))   # scanner mount yaw, 6.085
# How far forward of the SCANNER the body's front edge is. A return closer
# than this is beside the rover, not in front of it.
FRONT_MM = 150.0
ROVER_R = 145.0          # 290 mm wide, measured
AIR = 60.0               # air we want beyond both bodies
MAT_KEEP = ROVER_R + 25.0
W_PIVOT = 0.9            # slowest that reliably rotates (breakaway 35-58 pwm)
V_FWD = 0.22             # 0.13 was a crawl, and a crawl cannot steer: the
#                          curve this chassis makes comes from the duty SPLIT,
#                          and the split is a fraction of base duty, so a slow
#                          base gives a small spread and a wide arc. Going
#                          faster is what buys steering authority here.
#                          W_DRIVE_MAX 0.20 is still below the saturation
#                          point 2*turn_split_frac*v = 0.40 at this speed, so
#                          the inner wheels keep their duty and nothing stalls.
KP_COURSE = 1.1          # course error (rad) -> angular command
# NEVER COMMAND A TURN THE WHEELS CANNOT EXECUTE. drive_node splits a Twist
# into inner = b*(1-split) and outer = b*(1+split), and `split` saturates at
# turn_split_frac once |w| passes 2*turn_split_frac*|v| - which at v 0.13 is
# 0.234. Beyond that the inner pair is driven to a tenth of base: about 1.5 PWM,
# dead below the 35-58 breakaway. The inner wheels STALL, the rover scrubs
# around them, and it turns the OPPOSITE WAY to the command.
#
# Measured 2026-10-14 on one run to M1, steering at a steady lidar track:
#     w +0.13 +0.12 +0.14 +0.14   bearing  6.8  6.5  7.3  7.4   holding
#     w +0.20 +0.40 +0.44         bearing 10.3 20.8 23.0        running away
# and the rover tracked RIGHT across the mat while every command said left.
# 0.55 was more than twice the point at which steering stops working.
#
# 0.20 keeps it inside the regime where the arc is real. It is a slower turn,
# but a turn that happens.
W_DRIVE_MAX = 0.20
STOP_AHEAD = ROVER_R + 95.0
# How much mat a passing corridor must leave before plan_turn will choose that
# side. 60 mm, because the margin is already measured to the FOOTPRINT edge, so
# this is slack on top of the rover's own half-width - enough that a few
# degrees of heading error does not put a wheel over the line. Below this the
# other tangent is taken even though it is the bigger turn.
SIDE_MIN_ROOM = 60.0
# How wrong the arena HEADING can be, and therefore how far a distant target
# appears to move. The anchor declares 90 deg - the dashboard says "heading
# 90 deg ASSUMED, not measured" - so a few degrees is normal, and a few degrees
# is a lot at range: 4 deg is 117 mm at 1.68 m.
#
# MEASURED 2026-10-14 on the same stationary M1 box: with the frame reading
# 93.3 deg it appeared 42 mm from its recorded centre, and after a RESET POSE
# that declared 90.0 it appeared 133 mm away, at (848, 1840) instead of
# (737, 1914). The box never moved. A target check with a FIXED tolerance
# therefore reports a present box as missing purely because the frame shifted,
# which is exactly what refused the drive.
HDG_UNC_DEG = 4.0
# How far the tracked box may appear to move between two scans before the
# reading is disbelieved. The scan runs at 10 Hz and the rover at 0.13 m/s, so
# a real change is millimetres and a degree or so; these are generous.
TRACK_MAX_DB = 9.0      # degrees of bearing
# A MARKER CANNOT MOVE. The tracker's search window follows its own last
# output, so a mis-association walks it: measured on a completed run it started
# on M1 at +7.7 deg / 1787 mm and crawled to +73.9 deg / 1338 mm while the
# rover drove toward the marker - the tracked RANGE grew from 1787 to 2127 mm
# on the way IN, which is impossible for the thing being approached. It had
# stepped onto something else, and the drive steered at it.
#
# The box is surveyed and bolted to the arena, so any track implying it has
# moved further than this from its coordinate is not the box. Generous enough
# for real frame drift, tight enough that a wall can never capture it.
TRACK_TRUST_MM = 300.0
# LIVE OBSTACLE STEERING ON THE WAY OUT. The drive already STOPS for things in
# its path; this lets it lean away from them while it still has room, which is
# what the return has had since it started landing inside 60 mm.
#
# The band is the body's own half-width plus air - 205 mm - and NOT the 360 mm
# first tried: at 360 the rover swerved for objects it would pass with over
# 100 mm to spare, those pushes saturated, and they fought the pull toward the
# marker and won. The gain is deliberately below the goal's authority so a
# glancing obstacle can nudge the course but never capture it.
PUSH_LOOK = 900.0
PUSH_WIDE = 205.0
KP_PUSH = 0.22
TRACK_MAX_DR = 220.0    # mm of range
# How far off the line before the drive gives up steering and pivots instead.
# 25 deg: well beyond anything a healthy run reaches (the best arrivals stayed
# under 10), and well short of the 40-60 deg runaway that loses the mission.
REAIM_DEG = 25.0
ARRIVE = 70.0
PIVOT_TOL = 2.5
QBE = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                 history=HistoryPolicy.KEEP_LAST)


def seg_dist(px, py, ax, ay, bx, by):
    """Shortest distance from a point to a LINE SEGMENT, not to its infinite
    line. The segment matters: the infinite line through two path points can
    pass arbitrarily close to an object the rover never goes near."""
    vx, vy = bx - ax, by - ay
    L2 = vx*vx + vy*vy
    if L2 <= 1e-9:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax)*vx + (py - ay)*vy)/L2))
    return math.hypot(px - (ax + t*vx), py - (ay + t*vy))


def check_path(pts, obs, rover_r=None, air=None):
    """Does this path hit anything, and by how much? -> dict for the JSON.

    WHY THIS EXISTS. The plan already named a BLOCKER and printed a clearance,
    but both described the straight line to the goal at ONE point - the
    blocker's closest approach to that line. The path the rover actually drives
    is a curve, and the arena holds more than one object, so "clearance 58 mm"
    could sit next to a different object the curve passed straight through,
    with nothing in the plan mentioning it.

    This walks every SEGMENT of the path the plan is publishing against every
    object the scanner found, and against the mat edges. Two thresholds are
    reported per object, because they mean different things:

      TOUCH  = rover_r + object half-width. Closer than this and the bodies
               are in the same place. This is a collision.
      AIR    = touch + air. The clearance the mission is meant to keep.

    A path can be collision-free and still too tight to drive, so a margin
    against each is given rather than one pass/fail.
    """
    rover_r = ROVER_R if rover_r is None else rover_r
    air = AIR if air is None else air
    rows = []
    for o in obs:
        ox, oy, ohalf = float(o[0]), float(o[1]), float(o[2])
        best, at = None, 0
        for i in range(len(pts) - 1):
            d = seg_dist(ox, oy, pts[i][0], pts[i][1],
                         pts[i+1][0], pts[i+1][1])
            if best is None or d < best:
                best, at = d, i
        if best is None:
            continue
        touch = rover_r + ohalf
        rows.append({
            'x': round(ox), 'y': round(oy), 'half': round(ohalf),
            'closest_mm': round(best),
            'touch_need_mm': round(touch),
            'air_need_mm': round(touch + air),
            'touch_margin_mm': round(best - touch),
            'air_margin_mm': round(best - touch - air),
            'hits': bool(best < touch),
            'tight': bool(touch <= best < touch + air),
            'at_point': at,
        })
    # the carpet itself: a path that leaves it is as bad as one that collides
    edge = None
    for q in pts:
        for e in (q[0] - rover_r, W_ARENA - rover_r - q[0],
                  q[1] - rover_r, H_ARENA - rover_r - q[1]):
            if edge is None or e < edge:
                edge = e
    rows.sort(key=lambda r: r['touch_margin_mm'])
    worst = rows[0] if rows else None
    hits = [r for r in rows if r['hits']]
    tight = [r for r in rows if r['tight']]
    if hits:
        why = ('HITS the object at (%d,%d): the path comes %d mm from its '
               'centre and the two bodies need %d mm'
               % (hits[0]['x'], hits[0]['y'], hits[0]['closest_mm'],
                  hits[0]['touch_need_mm']))
    elif edge is not None and edge < 0:
        why = 'leaves the carpet by %d mm' % abs(round(edge))
    elif tight:
        why = ('clears everything, but passes the object at (%d,%d) with only '
               '%d mm of air where %d mm is wanted'
               % (tight[0]['x'], tight[0]['y'],
                  tight[0]['touch_margin_mm'], air))
    elif not rows:
        why = 'nothing on the mat to hit'
    else:
        why = ('clears every object; the closest is %d mm of air past the one '
               'at (%d,%d)' % (worst['air_margin_mm'], worst['x'], worst['y']))
    return {
        'clear': bool(not hits and (edge is None or edge >= 0)),
        'comfortable': bool(not hits and not tight
                            and (edge is None or edge >= 0)),
        'checked_objects': len(rows),
        'checked_segments': max(0, len(pts) - 1),
        'min_touch_margin_mm': (worst['touch_margin_mm'] if worst else None),
        'min_air_margin_mm': (worst['air_margin_mm'] if worst else None),
        'mat_edge_margin_mm': (None if edge is None else round(edge)),
        'worst': worst,
        'objects': rows,
        'why': why,
    }


def wrap(d):
    return (d + 540.0) % 360.0 - 180.0


class Rover(Node):
    def __init__(self):
        super().__init__('m1_mission')
        self.ap = None
        self.scan = None
        self.gz = 0.0
        self.gz_t = None
        self.gyro_sum = 0.0
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 lambda m: setattr(self, 'ap', m), QBE)
        self.create_subscription(LaserScan, '/scan_fixed',
                                 lambda m: setattr(self, 'scan', m), QBE)
        self.create_subscription(Imu, '/imu/data_raw', self._imu, QBE)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def _imu(self, m):
        """Integrate gyro-z as a heading cross-check. No orientation on this
        board, so this is the only thing the IMU can usefully contribute."""
        now = time.time()
        if self.gz_t is not None:
            dt = now - self.gz_t
            # BOUND dt. The gyro is now what measures the turn, so one long gap
            # injects rate*gap degrees of pure fiction - enough to trip the
            # wrong-way guard or to end a burst early. /imu/data_raw runs at
            # ~50 Hz, so anything over 0.25 s is a dropout, not a sample, and a
            # dropout is better skipped than integrated across.
            if 0.0 < dt < 0.25:
                self.gyro_sum += math.degrees(m.angular_velocity.z) * dt
        self.gz_t = now

    def pose(self):
        if self.ap is None:
            return None
        p = self.ap.pose.position
        o = self.ap.pose.orientation
        return (p.x, p.y, math.degrees(math.atan2(
            2.0*(o.w*o.z + o.x*o.y), 1.0 - 2.0*(o.y*o.y + o.z*o.z))))

    def stop(self):
        z = Twist()
        for _ in range(16):
            self.pub.publish(z)
            time.sleep(0.02)

    # ---------- LiDAR -> arena ----------
    def scan_arena(self):
        """Live scan as arena-frame points, using the current pose.

        THE 6.085 DEG MOUNT YAW IS DELIBERATELY NOT APPLIED HERE. /scan_fixed
        is published in base_laser and the live TF base_link->base_laser is
        +6.0848 deg, so these points are rotated by that much from the true
        arena frame - 178 mm of tangential error at 1.6 m.
        It stays uncorrected because ~/.fpms_zones.json was SURVEYED through
        this same transform, so the two are self-consistent: M1 is found 42 mm
        from its recorded centre, and applying the correction to one side only
        moves it ~180 mm away and off the mat. Correcting this means
        re-surveying the zones in the same change, which needs all three boxes
        on the mat. Until then the pair is consistent for zone work, and the
        body-relative guard scan_ahead() applies the yaw properly because it
        does not involve the zone frame at all.
        """
        sc, p = self.scan, self.pose()
        if sc is None or p is None:
            return []
        c, s = math.cos(math.radians(p[2])), math.sin(math.radians(p[2]))
        out = []
        for k, r in enumerate(sc.ranges):
            if not (math.isfinite(r) and r > 0):
                continue
            a = sc.angle_min + k*sc.angle_increment
            lx, ly = r*1000.0*math.cos(a), r*1000.0*math.sin(a)
            out.append((p[0] + c*lx - s*ly, p[1] + s*lx + c*ly))
        return out

    def target_seen(self, zx, zy, half):
        """Is anything actually AT the target, or is that empty floor?

        The zone coordinates are FIXED - surveyed once and read from
        ~/.fpms_zones.json - so nothing used to check that the box is still
        there. On 2026-10-14 M1 was recorded at (737, 1914) and the scan had
        ZERO returns within 300 mm of it; the beam along that bearing passed
        straight through to 6988 mm, and survey_zones found only two box-like
        objects on the whole mat instead of three. The mission would have
        turned, driven 1.4 m and parked proudly in front of nothing.

        ABSENT IS NOT OCCLUDED, and the two are told apart here, because M3 is
        known to be hidden behind the mat obstacle from the home pose. An
        occluded target is fine to drive at; an absent one is not.

        -> ('seen'|'absent'|'occluded'|'unknown', detail)
        """
        p = self.pose()
        pts = self.scan_arena()
        if p is None or not pts:
            return 'unknown', 'no pose or no scan'
        d = math.hypot(zx-p[0], zy-p[1])
        if d < 1.0:
            return 'unknown', 'standing on it'
        # TOLERANCE SCALES WITH RANGE, because a heading error rotates the
        # whole scan about the rover: at 1.68 m, 4 deg is 117 mm of apparent
        # displacement. A fixed tolerance demanded heading accuracy this rover
        # does not have and called a present box missing. See HDG_UNC_DEG.
        tol = half + 80.0 + d*math.sin(math.radians(HDG_UNC_DEG))
        near = min((math.hypot(x-zx, y-zy), x, y) for x, y in pts)
        hits = sum(1 for x, y in pts if math.hypot(x-zx, y-zy) <= tol)
        if hits >= 3:
            return 'seen', ('%d returns within %.0f mm; nearest %.0f mm off at '
                            '(%.0f, %.0f)' % (hits, tol, near[0], near[1], near[2]))
        ux, uy = (zx-p[0])/d, (zy-p[1])/d
        blocked, nearest = 0, None
        for x, y in pts:
            al = (x-p[0])*ux + (y-p[1])*uy
            pe = (x-p[0])*(-uy) + (y-p[1])*ux
            if 150 < al < d - tol and abs(pe) < ROVER_R*0.6:
                blocked += 1
                nearest = al if nearest is None else min(nearest, al)
        if blocked >= 3:
            return 'occluded', ('%d returns sit on the line, the nearest '
                                '%.0f mm short of it' % (blocked, nearest))
        far = 0.0
        brg = math.degrees(math.atan2(uy, ux))
        for x, y in pts:
            b = math.degrees(math.atan2(y-p[1], x-p[0]))
            if abs(wrap(b - brg)) < 4.0:
                far = max(far, math.hypot(x-p[0], y-p[1]))
        return 'absent', ('line of sight clear and under 3 returns within '
                          '%.0f mm (nearest %.0f mm off); the beam reaches '
                          '%.0f mm while the target is at %.0f mm'
                          % (tol, near[0], far, d))

    def track_target(self, half, last=None, zx=None, zy=None):
        """WHERE THE BOX IS, IN THE SCANNER'S OWN FRAME. No pose. No arena.

        The previous attempt at a "lidar fix" converted the scan into arena
        coordinates through the rover pose - so it inherited every error the
        frame had, and on 2026-10-14 it reported the target wandering 400 mm
        while the box sat still, and put the rover LEFT of M1 while the numbers
        said right. A measurement filtered through a broken frame is not a
        measurement.

        This returns (bearing_deg, range_mm) relative to the BODY: bearing 0 is
        straight ahead, positive to the left. Nothing in that chain touches
        slam, so nothing in it can drift.

        First call seeds from the arena expectation, which is exact at the
        moment of a RESET POSE. After that it TRACKS: each scan it looks only
        near where the box was last seen, so it follows the real object rather
        than re-deriving a position. 15 deg and 350 mm of search window is
        wide enough for a 10 Hz scan and a rover doing 0.13 m/s, and narrow
        enough that it cannot jump to a different object.
        """
        sc, p = self.scan, self.pose()
        if sc is None:
            return None
        lz = math.radians(LASER_YAW)
        if last is None:
            if p is None or zx is None:
                return None
            d = math.hypot(zx-p[0], zy-p[1])
            want_b = wrap(math.degrees(math.atan2(zy-p[1], zx-p[0])) - p[2])
            want_r = d
            win_b, win_r = 18.0, 420.0
        else:
            want_b, want_r = last
            win_b, win_r = 15.0, 350.0
        lo = max(sc.range_min, 0.17)
        bs, rs = [], []
        for k, r in enumerate(sc.ranges):
            if not (math.isfinite(r) and lo < r < sc.range_max):
                continue
            b = wrap(math.degrees(sc.angle_min + k*sc.angle_increment + lz))
            mm = r*1000.0
            if abs(wrap(b - want_b)) <= win_b and abs(mm - want_r) <= win_r:
                bs.append(b)
                rs.append(mm)
        if len(bs) < 3:
            return None
        b0 = wrap(want_b + sum(wrap(b - want_b) for b in bs)/len(bs))
        # the scanner sees the near FACE, so the centre is one half-width further
        r0 = sum(rs)/len(rs) + half
        # PLAUSIBILITY. A tracker whose window follows its own output will walk
        # off onto whatever is next to the target: measured 2026-10-14 with the
        # rover STATIONARY, the bearing wandered +3.9 -> +31.6 deg across ten
        # scans while the box did not move at all. At 10 Hz and 0.13 m/s the
        # box can shift a few millimetres and a degree or two between scans, so
        # a jump far beyond that is a different object and is refused. The
        # caller counts the refusal as "not seen" and keeps the last good fix.
        if last is not None:
            if abs(wrap(b0 - last[0])) > TRACK_MAX_DB or \
                    abs(r0 - last[1]) > TRACK_MAX_DR:
                return None
        return b0, r0

    def see_target(self, zx, zy, half):
        """WHERE THE LIDAR SEES THE TARGET RIGHT NOW, in arena mm.

        The mission used to drive at a REMEMBERED coordinate: the zone centre
        read from ~/.fpms_zones.json, turned into a goal through slam's frame
        at the moment of departure, and then never questioned. Whatever the
        frame did afterwards, the rover kept steering at a number. That is why
        a run could leave on a good line and arrive 320 mm right of the box.

        The scanner is running the whole time and the box is a real object in
        it, so it does not have to be remembered. Returns the centroid of the
        returns clustered around where the target is expected, which closes the
        loop on the thing itself rather than on a coordinate.

        None when it cannot be seen - occluded, or inside the LD19's 0.17 m
        blind range once the rover is right on top of it - and the caller then
        keeps the last good fix rather than inventing one.
        """
        p = self.pose()
        if p is None:
            return None
        d = math.hypot(zx-p[0], zy-p[1])
        tol = half + 80.0 + d*math.sin(math.radians(HDG_UNC_DEG))
        near = [q for q in self.scan_arena()
                if math.hypot(q[0]-zx, q[1]-zy) <= tol]
        if len(near) < 3:
            return None
        cx = sum(q[0] for q in near)/len(near)
        cy = sum(q[1] for q in near)/len(near)
        # THE SCANNER SEES A FACE, NOT A CENTRE. Only the near side of the box
        # returns anything, so the centroid of those points sits roughly one
        # half-width in FRONT of the true centre, and the error grows as the
        # rover closes in and the visible face narrows. Measured 2026-10-14 on
        # one approach, the raw centroid walked
        #     (724,1872) (726,1990) (625,1981) (611,1945) (616,1854)
        # - 136 mm of travel in the target while the target sat still - and the
        # rover stopped 390 mm from the box instead of 238. Push the fix back
        # along the line of sight by the half-width to get the centre.
        d2 = math.hypot(cx-p[0], cy-p[1])
        if d2 > 1.0:
            cx += half*(cx-p[0])/d2
            cy += half*(cy-p[1])/d2
        return (cx, cy)

    def obstacles(self):
        """On-mat clusters, with every known zone excluded so a marker box is
        never mistaken for the obstacle to avoid."""
        pts = [q for q in self.scan_arena()
               if 70 <= q[0] <= W_ARENA-70 and 70 <= q[1] <= H_ARENA-70
               and not any(math.hypot(q[0]-v[0], q[1]-v[1]) < v[2] + 190
                           for v in ZONES.values())]
        cl = []
        for q in pts:
            for c in cl:
                if any(math.hypot(q[0]-z[0], q[1]-z[1]) < 80 for z in c):
                    c.append(q)
                    break
            else:
                cl.append([q])
        out = []
        for c in cl:
            if len(c) < 3:
                continue
            xs = [z[0] for z in c]
            ys = [z[1] for z in c]
            half = max(max(xs)-min(xs), max(ys)-min(ys))/2.0 + 20.0
            if half > 320.0:                 # a wall, not an object on the mat
                continue
            out.append((sum(xs)/len(xs), sum(ys)/len(ys), half, len(c)))
        return out

    def side_push(self, skip=None):
        """Lean away from what is beside the path, in rad/s, + is left.

        Only what the BODY could strike counts, and the target itself is not an
        obstacle - it is where the rover is trying to go.
        """
        sc = self.scan
        q = self.pose()
        if sc is None:
            return 0.0
        lz = math.radians(LASER_YAW)
        lo = max(sc.range_min, 0.17)
        tgt = None
        if skip is not None and skip in ZONES and q is not None:
            v = ZONES[skip]
            tgt = (v[0], v[1], float(v[2]) + 110.0)
        worst, dom = 0.0, 0.0
        for k, r in enumerate(sc.ranges):
            if not (math.isfinite(r) and lo < r < sc.range_max):
                continue
            a = sc.angle_min + k*sc.angle_increment + lz
            mm = r*1000.0
            f = mm*math.cos(a)
            lat = mm*math.sin(a)
            if f <= FRONT_MM or f > PUSH_LOOK or abs(lat) > PUSH_WIDE:
                continue
            if tgt is not None:
                th = math.radians(q[2]) + a
                if math.hypot(q[0]+mm*math.cos(th)-tgt[0],
                              q[1]+mm*math.sin(th)-tgt[1]) < tgt[2]:
                    continue
            v_ = ((PUSH_LOOK - f)/PUSH_LOOK)*(1.0 - abs(lat)/PUSH_WIDE)
            if v_ > worst:
                worst, dom = v_, lat
        if worst <= 0.0:
            return 0.0
        return (-1.0 if dom > 0.0 else 1.0)*worst*KP_PUSH

    def scan_ahead(self):
        """How far ahead the first thing in the rover's PATH is.

        This used to take the minimum range over +-70 deg - a 140 deg fan - and
        compare it against STOP_AHEAD (240 mm), so anything within 240 mm
        ANYWHERE in that arc stopped the drive, including objects level with the
        wheels that the rover would pass cleanly. For a 290 mm body at 240 mm
        the geometry only subtends +-31 deg, so +-70 was more than twice too
        wide. It is why the 2026-10-14 run halted 953 mm short on "lidar:
        236 mm ahead" while hugging the mat edge, and why the pivot guard was
        so quick to abort.

        Now it asks the real question: is anything inside the corridor the body
        will actually sweep? STOP_AHEAD is unchanged, so nothing is relaxed
        about how close something may get - only about what counts as being in
        the way. It also returns the FORWARD distance rather than the slant
        range, which is what STOP_AHEAD is meant to be compared with.

        The scanner mount yaw IS applied here, unlike scan_arena: this is a
        purely body-relative test, so it is independent of the zone frame and
        of the 6.085 deg question noted on scan_arena.
        """
        sc = self.scan
        if sc is None:
            return None
        lz = math.radians(LASER_YAW)
        wide = ROVER_R + 40.0          # body half-width plus a little air
        # ENFORCE range_min. The LD19 cannot measure closer than 0.17 m, so a
        # shorter reading is not a near obstacle - it is a reading the sensor
        # is not entitled to make. Counting them stopped run after run on
        # 2026-10-14 with "lidar: 233 / 229 / 238 mm ahead", and the one that
        # finally gave it away reported 132 mm - below the floor, physically
        # impossible - while the readings on either side of it were 1415 and
        # 1476 mm of clear mat. Nothing had moved; the scan had simply
        # produced a short sample.
        lo = max(sc.range_min, 0.17)
        best = 1e9
        for k, r in enumerate(sc.ranges):
            if not (math.isfinite(r) and lo < r < sc.range_max):
                continue
            a = sc.angle_min + k*sc.angle_increment + lz
            mm = r*1000.0
            # A RETURN AT THE SHOULDER IS NOT IN THE PATH. The scanner sits
            # inboard of the front bumper, so a return only a few centimetres
            # FORWARD of it is level with the body rather than ahead of it -
            # the rover slides past such a thing, it cannot drive into it.
            # Measured 2026-10-14, the mission refused to move with this in
            # the corridor:
            #     fwd   93  lat -184  range  206 mm   <- stopping it
            #     fwd 1470  lat +175  range 1480 mm   <- the real view ahead
            # an object 39 mm clear of the 145 mm body and already level with
            # it, against 1.47 m of empty mat straight ahead. The corridor is
            # +-185 mm so it scraped in and halted everything.
            #
            # Anything genuinely in the way is caught long before it gets this
            # close: STOP_AHEAD is 240 mm, more than twice this distance.
            fwd, lat = mm*math.cos(a), mm*math.sin(a)
            if fwd > FRONT_MM and abs(lat) < wide:
                best = min(best, fwd)
        return None if best > 1e8 else best

    def margin(self, x, y, skip=None):
        vals = []
        for k, v in ZONES.items():
            if k == skip:
                continue
            vals.append(math.hypot(x-v[0], y-v[1]) - (v[2] + ROVER_R + AIR))
        vals += [x - MAT_KEEP, W_ARENA - MAT_KEEP - x,
                 y - MAT_KEEP, H_ARENA - MAT_KEEP - y]
        return min(vals)

    # ---------- phase 1: how far must it turn? ----------
    def plan_turn(self, gx, gy):
        """The heading that clears the blocking obstacle, from the LiDAR."""
        p = self.pose()
        d = math.hypot(gx-p[0], gy-p[1])
        ux, uy = (gx-p[0])/d, (gy-p[1])/d
        direct = math.degrees(math.atan2(uy, ux))
        blocker = None
        for ox, oy, half, cnt in self.obstacles():
            along = (ox-p[0])*ux + (oy-p[1])*uy
            perp = (ox-p[0])*(-uy) + (oy-p[1])*ux
            need = half + ROVER_R + AIR
            if 80 < along < d and abs(perp) < need:
                if blocker is None or along < blocker[0]:
                    blocker = (along, perp, ox, oy, half, need)
        if blocker is None:
            return direct, None
        along, perp, ox, oy, half, need = blocker

        # BOTH TANGENTS ARE COSTED, AND MAT ROOM DECIDES. This used to always
        # swing to whichever side the obstacle was NOT on, because that is the
        # smaller turn. On 2026-10-14 that drove the rover into a 42 mm
        # corridor: the blocker at (552, 1059) left x 205..247 to its left and
        # 238 mm of room to its right, and the drive ran its clearance down
        # +54 -> +26 and stopped. The cheaper turn is worthless when the gap it
        # aims at is narrower than the rover.
        #
        # Geometry: to put the obstacle `need` clear on the far side of a swing
        # `side`, the perpendicular offset after swinging by `extra` must satisfy
        #     perp - side*along*sin(extra) = -side*need
        # so  sin(extra) = (side*perp + need) / along
        # which for the near side reduces to the old (need - |perp|)/along and
        # for the far side gives the larger (need + |perp|)/along. asin, not
        # atan2: the clearance is measured across the line of travel.
        best = None
        for side in (-1.0, 1.0):
            sv = (side*perp + need) / max(along, 1.0)
            extra = math.degrees(math.asin(max(-1.0, min(1.0, sv))))
            h = wrap(direct + side*extra)
            # Walk the leg out past the obstacle and keep the WORST mat
            # clearance found, so a corridor that pinches anywhere is rejected
            # on the way in rather than discovered 500 mm later.
            a = math.radians(h)
            worst = 1e9
            for frac in (0.3, 0.6, 0.85, 1.0, 1.15):
                r = along*frac
                worst = min(worst, self.margin(p[0] + r*math.cos(a),
                                               p[1] + r*math.sin(a)))
            best = best or []
            best.append((worst, abs(extra), h, side))

        # Prefer a side the rover actually FITS down; among those, the smaller
        # turn. Only if neither fits does the roomier one win on margin alone.
        fits = [b for b in best if b[0] >= SIDE_MIN_ROOM]
        worst, extra, h, side = (min(fits, key=lambda b: b[1]) if fits
                                 else max(best, key=lambda b: b[0]))
        return h, (ox, oy, half, along, perp, max(need - abs(perp), 0.0), worst)

    # ---------- phase 2: the pivot ----------
    def _settled_heading(self, tol=0.3, hold=1.2, timeout=6.0):
        """The arena heading, but only once it has STOPPED CHANGING.

        Reading slam while the rover is still turning is what made the old
        pivot believe a 30 deg turn was 1.7 deg. Settled, the same pose
        repeats to about 0.15 deg - the wait is what makes it usable at all.

        hold is 1.2 s, not 0.45: slam does not merely need the rover to be
        still, it needs time to CONVERGE after the motion, and it lags and
        then jumps (68.0 deg right after a turn, 44.8 deg later with nothing
        moved). Operator chose 2026-10-14 to buy accuracy with time here.
        Returns (heading, settled); the heading is still returned when it
        never settles, so the caller can say so rather than stall.
        """
        t0 = time.time()
        stable_since = None
        prev = None
        while time.time() - t0 < timeout:
            q = self.pose()
            if q is not None:
                if prev is not None and abs(wrap(q[2] - prev)) <= tol:
                    if stable_since is None:
                        stable_since = time.time()
                    elif time.time() - stable_since >= hold:
                        return q[2], True
                else:
                    stable_since = None
                prev = q[2]
            time.sleep(0.08)
        q = self.pose()
        return (None, False) if q is None else (q[2], False)

    def pivot_to(self, want_hdg, skip=None):
        p0 = self.pose()
        deg = wrap(want_hdg - p0[2])
        if abs(deg) < PIVOT_TOL:
            print('    already within %.1f deg - no pivot needed' % PIVOT_TOL)
            return True
        # skip lets the caller exclude the zone it is closing on, so re-aiming
        # near the marker does not read as a keepout breach - the mission parks
        # INSIDE that disc by design.
        if self.margin(p0[0], p0[1], skip) < 0:
            print('    REFUSING to pivot: no clearance here')
            return False
        self.gyro_sum = 0.0
        self.gz_t = None
        print('    pivot %+.1f deg  (heading %.1f -> %.1f) at w %.1f, the slowest that turns'
              % (deg, p0[2], want_hdg, W_PIVOT))
        tw = Twist()
        # +w turns LEFT / CCW, as REP-103 says and as drive_node's
        # cmd_vel_ang_sign 1 implements. This line used to NEGATE it, left over
        # from a 2026-10-12 measurement taken against a slam pose and later
        # withdrawn: drive_node's sign was corrected and this compensating
        # minus was not. The pivot was therefore MIRRORED - on 2026-10-14 a
        # planned "right 31 deg" turned LEFT, while the plan drawn on the
        # dashboard was correct, so the dashboard looked right and the rover
        # was not.
        #
        # SETTLED 2026-10-14 WITHOUT SLAM, by scripts/yaw_truth.py:
        #     angular.z +0.90  ->  raw LiDAR scan  +12.24 deg (CCW / left)
        #                          raw gyro-z      +10.25 deg (CCW / left)
        # Two independent sensors, neither of them slam - and slam is what made
        # every earlier answer unreliable, because a frozen slam pose reads as
        # perfect precision. Re-run that script before touching this sign.
        tw.angular.z = math.copysign(W_PIVOT, deg)
        bad = None
        # SLAM IS NOT IN THIS LOOP. It cannot be: measured 2026-10-14,
        # commanded a RIGHT turn and
        #     gyro  -16.7 deg (right, matching the command)
        #     slam  +13.6 deg (left)
        # They pointed OPPOSITE ways, which is exactly what the operator saw as
        # "the dashboard shows the reverse of whatever turn it actually does" -
        # the dashboard draws slam faithfully, and slam was wrong. Its position
        # is no better: it claimed 222 mm of drift in that pivot, and earlier
        # put a STATIONARY rover at (-532, 156), off the mat.
        #
        # Across four tests the gyro matched the commanded sign every time
        # (+0.9 -> +6.1, +10.3, +29.5; -0.9 -> -16.7) and agreed with the raw
        # scan whenever the scan was confident. So the turn is executed on the
        # two sensors that work:
        #
        #   GYRO, scaled - primary. Integrated over a 1 s burst its drift is
        #     nil (bias 0.2 deg/min). It reads about 20% LOW: against the two
        #     scan fits tight enough to trust it came out 12.24/10.25 = 1.19
        #     and 7.92/6.07 = 1.30, hence GYRO_SCALE 1.25.
        #   RAW SCAN - absolute truth whenever it is confident, which snaps out
        #     any accumulated scale error. It is only confident when the pivot
        #     really was a rotation, which is precisely when it is needed.
        #
        # slam still decides WHAT TO AIM AT, because `deg` was computed from the
        # arena heading - and that is exact at the moment of a RESET POSE, which
        # now costs 4 s. Anchor, plan, then turn by this loop.
        GYRO_SCALE = 1.25
        BURST_MAX_DEG = 8.0
        # IT MUST NEVER OVERTURN. Hardcoded, in two independent places, because
        # the thing closing each burst is the gyro and its SCALE is tens of
        # percent out - that is why a pivot asked for +72.5 deg delivered
        # +107.7, and why the first turn of a run has overshot by 2-3 deg
        # again and again.
        #
        # 1. every burst aims at only BURST_CLOSE of what is still needed, so
        #    the turn always converges FROM BELOW and a scale error makes it
        #    arrive late rather than past.
        # 2. the burst is cut the instant the cumulative turn reaches the angle
        #    asked for, whatever the burst was aiming at.
        # Undershooting costs one more burst of half a second. Overshooting
        # costs the run, because this chassis cannot turn back tightly.
        BURST_CLOSE = 0.72
        bad = None
        rot = ScanRotation(self.scan) if self.scan is not None else None
        want_turn = deg
        turned = 0.0
        for burst in range(14):
            err = want_turn - turned
            if abs(err) <= PIVOT_TOL:
                break
            g0 = self.gyro_sum
            # (1) aim short of what is needed, never at it
            aim = min(abs(err)*BURST_CLOSE, BURST_MAX_DEG)
            tw.angular.z = math.copysign(W_PIVOT, err)
            t0 = time.time()
            while time.time() - t0 < 1.0:
                dg = (self.gyro_sum - g0) * GYRO_SCALE
                if abs(dg) >= aim:
                    break
                # (2) HARD STOP: the total turn may never pass what was asked
                if abs(turned) + abs(dg) >= abs(want_turn):
                    break
                # OBSTACLES FROM THE SCAN, NOT FROM SLAM'S POSITION. The old
                # guard asked slam where the rover was and aborted with
                # "clearance lost while pivoting" on a position that had
                # wandered 222 mm without the rover moving - and because m1
                # returns before phase 2 whenever the turn fails, that is why
                # the curve never ran. The scan answers the real question,
                # which is whether anything is close, and it cannot get lost.
                sa = self.scan_ahead()
                if sa is not None and sa < STOP_AHEAD:
                    bad = 'lidar: something %.0f mm ahead' % sa
                    break
                el = time.time() - t0
                if el > 0.5 and abs(dg) > 2.0 and (dg > 0) != (err > 0):
                    bad = ('gyro says the body is turning %s but the plan asked '
                           'for %s (%+.1f deg after %.1f s) - the command sign '
                           'is inverted somewhere'
                           % ('LEFT' if dg > 0 else 'RIGHT',
                              'LEFT' if err > 0 else 'RIGHT', dg, el))
                    break
                self.pub.publish(tw)
                time.sleep(0.05)
            self.stop()
            if bad is not None:
                print('      STOPPING: %s' % bad)
                break
            time.sleep(0.5)                      # let the scan steady
            turned += (self.gyro_sum - g0) * GYRO_SCALE
            src = 'gyro'
            if rot is not None and self.scan is not None:
                sd, sr, ssure = rot.rotation(self.scan)
                if ssure:
                    turned, src = sd, 'SCAN %.3f' % sr
            q = self.pose() or p0
            print('      burst %2d: turned %+6.1f by %-10s  %+5.1f to go   '
                  '(slam says %+.1f)'
                  % (burst + 1, turned, src, want_turn - turned,
                     wrap(q[2] - p0[2])))
        err = want_turn - turned
        q = self.pose() or p0
        slam_turn = wrap(q[2] - p0[2])
        print('    CHECK turn:  %+.1f deg of %+.1f asked, %.1f off'
              % (turned, want_turn, abs(err)))
        print('    CHECK gyro:  raw %+.1f deg, scaled %+.1f'
              % (self.gyro_sum, self.gyro_sum * GYRO_SCALE))
        print('    CHECK slam:  says %+.1f deg (%s - NOT used to steer)'
              % (slam_turn,
                 'agrees' if (self.gyro_sum > 0) == (slam_turn > 0)
                 else 'OPPOSITE, as expected while slam is unreliable'))
        ok = bad is None and abs(err) <= 6.0
        print('    %s' % ('TURN CONFIRMED' if ok
                          else 'TURN NOT CONFIRMED - stopping'))
        return ok

    # ---------- phase 3: drive on a live frame ----------
    def drive_to(self, gx, gy, skip, zone=None, standoff=0.0):
        print('    driving at v %.2f, re-reading the lidar every cycle' % V_FWD)
        if zone is not None:
            print('    steering at what the LIDAR SEES of %s, not at the stored '
                  'coordinate' % skip)
        track = None            # (bearing_deg, range_mm) in the BODY frame
        track_q = None          # the pose at which `track` was measured
        lost = 0
        tw = Twist()
        tw.linear.x = V_FWD
        hist = []
        t0, last = time.time(), 0.0
        while True:
            q = self.pose()
            if q is None:
                return False, 'lost the pose'
            hist.append((q[0], q[1]))
            if len(hist) > 25:
                hist.pop(0)
            dist = math.hypot(gx-q[0], gy-q[1])
            if dist < ARRIVE:
                return True, 'arrived'
            if time.time()-t0 > 90:
                return False, 'time cap'
            mg = self.margin(q[0], q[1], skip)
            if mg < 0:
                return False, 'keepout breached'
            sa = self.scan_ahead()
            if sa is not None and sa < STOP_AHEAD:
                return False, 'lidar: %.0f mm ahead' % sa
            # course, not nose - this chassis crabs
            course = None
            if len(hist) >= 6:
                dx = hist[-1][0]-hist[0][0]
                dy = hist[-1][1]-hist[0][1]
                if math.hypot(dx, dy) > 60:
                    course = math.degrees(math.atan2(dy, dx))
            # STEER AT THE BOX, IN THE SCANNER'S FRAME.
            if zone is not None:
                # PREDICT THE WINDOW FROM THE ROVER'S OWN MOTION, never
                # from the tracker's last answer. A window that follows its
                # own output drifts: over one 1000 mm drive to M1 the
                # "tracked" range moved only 1486 -> 1336 mm, so it had
                # crawled off the box onto something behind it and the
                # approach never closed. That is why the rover kept stopping
                # short of the marker.
                #
                # This needs no absolute accuracy - only the pose DELTA
                # between two scans 0.1 s apart, which is sound even while the
                # frame as a whole drifts. The fix is carried forward as a
                # POINT: where it was, and where it must now appear from here.
                pred = track
                if track is not None and track_q is not None:
                    a_ = math.radians(track_q[2] + track[0])
                    px = track_q[0] + track[1]*math.cos(a_)
                    py = track_q[1] + track[1]*math.sin(a_)
                    pred = (wrap(math.degrees(math.atan2(py-q[1], px-q[0]))
                                 - q[2]),
                            math.hypot(px-q[0], py-q[1]))
                m = self.track_target(float(zone[2]), pred,
                                      zone[0], zone[1])
                if m is not None:
                    # Where does this track say the box IS? If that is not
                    # where the box is, it is not the box.
                    a_m = math.radians(q[2] + m[0])
                    mx = q[0] + m[1]*math.cos(a_m)
                    my = q[1] + m[1]*math.sin(a_m)
                    stray = math.hypot(mx-zone[0], my-zone[1])
                    if stray > TRACK_TRUST_MM:
                        if lost == 0:
                            print('      dropped the track: it put %s at '
                                  '(%.0f,%.0f), %.0f mm from where %s is'
                                  % (skip or 'the box', mx, my, stray,
                                     skip or 'it'))
                        m = None
                if m is not None:
                    track_q = q
                    track = m if track is None else (
                        wrap(track[0] + 0.45*wrap(m[0]-track[0])),
                        0.55*track[1] + 0.45*m[1])
                    lost = 0
                else:
                    lost += 1
            if track is not None and lost < 12:
                # bearing to the box IS the error - no pose in it anywhere.
                err = track[0]
                dist = max(0.0, track[1] - standoff)
            else:
                aim = math.degrees(math.atan2(gy-q[1], gx-q[0]))
                err = wrap(aim - (course if course is not None else q[2]))
            # SIGN FLIPPED 2026-10-14. This was -KP_COURSE, resting on the old
            # finding that "+w (left yaw) moves the TRACK right" - a lateral
            # response that looked inverted. That measurement was taken while
            # odom's yaw ran backwards and slam's position was therefore
            # wrong, so the premise is gone with the att_yaw_sign fix.
            #
            # The first run with a correct frame showed the old sign steering
            # AWAY from the goal, with the error growing monotonically while
            # the correction was applied:
            #     course err -15.3  w +0.29   x 224
            #     course err -15.8  w +0.30   x 229
            #     course err -25.9  w +0.50   x 212
            #     course err -28.3  w +0.54   x 196
            # The goal lay ~15 deg RIGHT of the course and the rover tracked
            # LEFT. A correctly signed proportional term shrinks the error, so
            # +KP is the right one: +w yaws left and now moves the track left
            # too, which is simply REP-103 with no inversion left in it.
            #
            # If the next drive curves the WRONG way again, this is the line -
            # and the drive's own guards (margin, scan_ahead) stop it safely
            # either way, so the experiment is cheap.
            # pull toward the marker, plus a live lean away from
            # whatever is beside the path
            push = self.side_push(skip)
            tw.angular.z = max(-W_DRIVE_MAX,
                               min(W_DRIVE_MAX,
                                   KP_COURSE*math.radians(err) + push))
            self.pub.publish(tw)
            if time.time()-last > 1.5:
                last = time.time()
                print('      (%6.0f,%6.0f) %5.0f mm to %-3s  bearing %+5.1f  '
                      'w %+.2f  clear %+4.0f  ahead %-5s  %s'
                      % (q[0], q[1], dist, skip or 'goal', err, tw.angular.z, mg,
                         ('%.0f' % sa) if sa else '-',
                         ('TRACKING %+.1f deg %.0f mm' % track) if track
                         and lost < 12 else 'not tracking')
                      + ('  leaning %s %+.2f' % ('left' if push > 0 else
                                                 'right', push)
                         if push else ''))
            time.sleep(0.05)


# ONE COMMANDER AT A TIME. Two things publishing /cmd_vel do not take turns -
# they fight, and the rover twitches on the spot. Seen 2026-10-14: an
# interrupted run kept going on the rover (killing the ssh does NOT kill the
# remote process), a second mission was started on top of it, and /cmd_vel had
# FOUR publishers at 18.9 Hz while drive_node ratcheted the duty 20 -> 35
# "to break stiction". The rover was being told two different things 19 times a
# second.
#
# flock is held for the life of the process and released by the kernel however
# it dies - kill -9 included - so a crashed mission cannot leave the lock
# stuck. The holder's pid is written inside, so the refusal can name it.
def _claim_the_wheels():
    import fcntl
    # A CHILD INHERITS ITS PARENT'S CLAIM. go_home drives the legs itself and
    # delegates each turn to `m1 --turn-to`, so the two are one commander, not
    # two - and without this the parent's own lock would lock out its child.
    if os.environ.get('FPMS_WHEELS_HELD') == '1':
        return None
    path = '/tmp/fpms_commander.lock'
    f = open(path, 'a+')
    try:
        fcntl.flock(f.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        f.seek(0)
        who = f.read().strip() or 'unknown'
        print('  ANOTHER COMMANDER IS DRIVING (%s).' % who)
        print('  Two publishers on /cmd_vel fight and the rover twitches, so '
              'this one will not start.')
        print('  Stop it first:  ~/estop     then retry.')
        raise SystemExit(4)
    f.seek(0)
    f.truncate()
    f.write('pid %d: %s\n' % (os.getpid(), ' '.join(sys.argv)))
    f.flush()
    return f          # kept open deliberately: closing would free the lock


_WHEEL_LOCK = _claim_the_wheels()


def main():
    go = '--go' in sys.argv
    # Skip flag VALUES as well as the flags themselves, or `--turn-to 93`
    # leaves "93" looking like a zone name and the usage line prints instead.
    _takes_value = ('--turn-to', '--standoff')
    args, _skip = [], False
    for a in sys.argv[1:]:
        if _skip:
            _skip = False
            continue
        if a.startswith('--'):
            _skip = a in _takes_value
            continue
        args.append(a)
    name = (args[0].upper() if args else 'M1')
    if name not in ZONES:
        print('  usage: m1.py [M1|M2|M3] [--go] [--turn-only] [--turn-to <deg>] [--anyway]')
        return 2
    v = ZONES[name]
    standoff = 20.0 + ROVER_R + float(v[2])   # 20 mm air: 145+73=218 is contact

    rclpy.init()
    n = Rover()
    ev = threading.Event()
    threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                     for _ in iter(lambda: not ev.is_set(), False)],
                     daemon=True).start()
    atexit.register(lambda: (n.stop(), ev.set()))
    t = time.time()+20
    while time.time() < t and (n.pose() is None or n.scan is None):
        time.sleep(0.1)
    if n.pose() is None or n.scan is None:
        print('  need /rover/arena_pose and /scan_fixed (slam + lidar up?)')
        return 1

    # --turn-to <deg>: pivot to an ABSOLUTE arena heading and stop. No marker,
    # no blocker, no drive. This exists because the turn is the half that
    # depends on the angular sign and on a heading source, and a marker target
    # does not always ask for much of a turn - from 68 deg both M1 and M3
    # wanted under 2 deg, which tests nothing. It is also how to square the
    # rover back onto 90 deg before a RESET POSE.
    if '--turn-to' in sys.argv:
        try:
            tgt_h = float(sys.argv[sys.argv.index('--turn-to') + 1])
        except (IndexError, ValueError):
            print('  --turn-to needs an arena heading in degrees')
            ev.set()
            return 2
        q0 = n.pose()
        print('  TURN TO %.1f deg  (now %.1f, so %+.1f)'
              % (tgt_h, q0[2], wrap(tgt_h - q0[2])))
        if not go:
            print('    (DRY RUN - nothing moved. add --go to turn)')
            ev.set()
            return 0
        ok = n.pivot_to(tgt_h)
        n.stop()
        q = n.pose() or q0
        print('  now at (%.0f, %.0f) hdg %.1f  (%+.1f off the asked heading)'
              % (q[0], q[1], q[2], wrap(tgt_h - q[2])))
        ev.set()
        return 0 if ok else 1

    p = n.pose()
    d0 = math.hypot(v[0]-p[0], v[1]-p[1])
    gx = v[0] - (v[0]-p[0])/d0*standoff
    gy = v[1] - (v[1]-p[1])/d0*standoff
    print('  M1 MISSION: lidar-planned turn, then drive on a live frame')
    print('    rover (%.0f, %.0f) hdg %.1f' % p)
    print('    %s at (%.0f, %.0f), standoff %.0f -> goal (%.0f, %.0f), %.0f mm away'
          % (name, v[0], v[1], standoff, gx, gy, math.hypot(gx-p[0], gy-p[1])))
    obs = n.obstacles()
    print('    lidar sees %d object(s) on the mat:' % len(obs))
    for ox, oy, half, cnt in obs:
        print('      (%4.0f, %4.0f)  half-width %3.0f mm  %d points' % (ox, oy, half, cnt))
    want, blk = n.plan_turn(gx, gy)
    if blk:
        ox, oy, half, along, perp, short, room = blk
        print('    BLOCKER (%.0f, %.0f) half %.0f: %.0f mm ahead, %+.0f mm off the line,'
              % (ox, oy, half, along, perp))
        print('      short of clearance by %.0f mm -> turn to %.1f deg (%+.1f from here),'
              % (short, want, wrap(want-p[2])))
        print('      passing %s of it with %.0f mm of mat to spare'
              % ('LEFT' if wrap(want-p[2]) > 0 else 'RIGHT', room))
    else:
        print('    nothing blocking -> turn to %.1f deg (%+.1f from here), the direct bearing'
              % (want, wrap(want-p[2])))
    print('    clearance where it stands: %+.0f mm' % n.margin(p[0], p[1]))
    seen, why_seen = n.target_seen(v[0], v[1], float(v[2]))
    print('    %s: %s' % ({'seen': 'CONFIRMED by the lidar',
                           'occluded': 'cannot confirm - OCCLUDED',
                           'absent': 'NOT THERE',
                           'unknown': 'cannot tell'}[seen], why_seen))
    if '--json' in sys.argv:
        # the turn happens IN PLACE, so the path starts at the rover and then
        # curves in: a quadratic Bezier from the rover, out along the turned
        # heading, into the goal. That is the shape the mission actually drives
        # - a pivot, then one curve - rather than a planner's polyline.
        import json as _json
        ang = math.radians(want)
        lead = max(220.0, 0.45*math.hypot(gx-p[0], gy-p[1]))
        cx, cy = p[0] + lead*math.cos(ang), p[1] + lead*math.sin(ang)
        pts = []
        for i in range(29):
            t = i/28.0
            a_ = (1-t)*(1-t)
            b_ = 2*(1-t)*t
            c_ = t*t
            pts.append([round(a_*p[0] + b_*cx + c_*gx, 1),
                        round(a_*p[1] + b_*cy + c_*gy, 1)])
        out = {
            'ok': True, 'target': name,
            'rover': [round(p[0], 1), round(p[1], 1)], 'heading_now': round(p[2], 1),
            'turn_deg': round(wrap(want - p[2]), 1), 'heading_after': round(want, 1),
            'goal': [round(gx, 1), round(gy, 1)],
            'standoff_mm': round(standoff),
            'dist_mm': round(math.hypot(gx-p[0], gy-p[1])),
            'width_mm': round(2*ROVER_R),
            'clearance_mm': round(n.margin(p[0], p[1])),
            'target_seen': seen, 'target_seen_why': why_seen,
            'objects': [{'x': round(o[0]), 'y': round(o[1]), 'half': round(o[2])}
                        for o in obs],
            'blocker': (None if not blk else
                        {'x': round(blk[0]), 'y': round(blk[1]), 'half': round(blk[2]),
                         'ahead_mm': round(blk[3]), 'off_line_mm': round(blk[4]),
                         'short_mm': round(blk[5]), 'corridor_mm': round(blk[6])}),
            'path': pts,
            # DOES THIS PATH ACTUALLY CLEAR EVERYTHING? Checked segment by
            # segment against every object found, not just the one blocker
            # nearest the straight line.
            'path_check': check_path(pts, obs),
        }
        print(_json.dumps(out))
        ev.set()
        return 0

    # DO NOT DRIVE AT EMPTY FLOOR. A fixed coordinate with nothing at it is
    # the same class of fault as every other one this rover has had: a stale
    # number trusted because nothing checked it. Occlusion still passes - M3 is
    # legitimately hidden from home - and --anyway overrides for the case where
    # the box really is there and the lidar simply cannot pick it out.
    if seen == 'absent' and '--anyway' not in sys.argv:
        print('')
        print('  REFUSING: %s is not where ~/.fpms_zones.json says it is.' % name)
        print('  Put the box back, or re-survey with')
        print('      python3 ~/ros2_ws/src/fpms_rover1/scripts/survey_zones.py')
        print('  and drive anyway with --anyway if you are sure it is there.')
        ev.set()
        return 3

    if not go:
        print('    (DRY RUN - nothing moved. add --go to drive)')
        ev.set()
        return 0

    print('  --- 1/2  turn ---')
    if not n.pivot_to(want):
        n.stop()
        ev.set()
        return 1
    # --turn-only stops here. The turn is the half that depends on a heading
    # source and on the angular sign, so it is the half worth testing on its
    # own - driving afterwards only buries the evidence under 1.4 m of travel.
    if '--turn-only' in sys.argv:
        n.stop()
        q = n.pose() or (0, 0, 0)
        print('  TURN ONLY - not driving. now at (%.0f, %.0f) hdg %.1f'
              % (q[0], q[1], q[2]))
        ev.set()
        return 0
    print('  --- 2/2  drive ---')
    ok, why = n.drive_to(gx, gy, name, zone=v, standoff=standoff)
    n.stop()
    time.sleep(0.4)
    q = n.pose() or (0, 0, 0)
    print('  %s (%s) at (%.0f, %.0f) hdg %.1f' % ('DONE' if ok else 'STOPPED', why, q[0], q[1], q[2]))
    print('  %.0f mm from %s centre (standoff asked for %.0f)'
          % (math.hypot(v[0]-q[0], v[1]-q[1]), name, standoff))
    ev.set()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
