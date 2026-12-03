#!/usr/bin/env python3
"""M3 by preprogrammed coordinate: check, one turn, then ONE live-steered curve.

    ~/m3-nav              plan, check, print. Moves nothing.
    ~/m3-nav --go         fly it
    ~/m3-nav M1 --go      any surveyed zone

THE SHAPE OF THE MISSION, and why each piece is where it is:

  1  PLAN      Nav2's SmacPlanner2D, to a preprogrammed surveyed coordinate.
               The destination is NOT seen: M3 sits below the scan plane at
               this range (measured - 17 returns at 1829 mm, NOT ONE in 1777
               scans at 1351 mm, with solid returns 212-526 mm behind it), so
               nothing here waits to see the marker and nothing gates on it.
  2  CHECK     ~/safety's pre-flight checks on THAT path, before anything
               moves: right zone, on the mat, no reversals, a curve this
               chassis can drive, and the body actually fits past what the
               scanner can see.
  3  ONE TURN  only if the nose is too far off THE BOW for the curve to
               absorb - and the heading comes from the bow, because the bow is
               what gets driven. ~/spin turns all four wheels and closes on
               slam: measured 11 deg/s, inside 2 deg, 3-22 mm of body drift.
               The old 55 deg threshold came from the old wrapper's 0.78-1.45
               deg/s and 75-125 mm of drift, which measured the WRAPPER and
               not the chassis. A turn moves the start, so the goal and the
               bow are both re-chosen afterwards from where the rover is.
  4  DRIVE     the CHECKED path, driven by route_curve's course-steered
               follower. NOT MPPI: MPPI models a differential-drive robot
               where +w curves the track left, and THIS CHASSIS CRABS with an
               INVERTED lateral response - a left yaw moves the TRACK right.
               So every correction it made to rejoin the path pushed the track
               further off. Measured twice on 2026-10-17: tracked 4-8 deg
               right of the bearing it needed the whole way, never corrected,
               and ended 486 mm right of a goal it had passed within 137 mm.
  5  GUARD     the wrong-way guard runs the whole way: off the mat, or driving
               away from the goal, and it stops.

The path that is CHECKED is the path that is DRIVEN - nothing re-plans it
between the gate and the wheels, which is why neither NavigateToPose nor
FollowPath drives it any more.

STOPPING IS NOT CANCELLING. A cancelled action once left this rover driving
1.33 m un-owned, because the board LATCHES the last motor command. So a guard
fault cancels AND THEN CONFIRMS the rover actually stopped, falling back to
~/estop - raw serial, no ROS - if it did not.
"""
import json
import math
import os
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)

import rclpy                                            # noqa: E402
from rclpy.action import ActionClient                   # noqa: E402
from rclpy.node import Node                             # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy     # noqa: E402
from rclpy.executors import SingleThreadedExecutor       # noqa: E402
from geometry_msgs.msg import PoseStamped               # noqa: E402
from sensor_msgs.msg import LaserScan                  # noqa: E402
from nav_msgs.msg import Path                          # noqa: E402
from std_msgs.msg import Header                        # noqa: E402
from builtin_interfaces.msg import Duration            # noqa: E402
from nav2_msgs.action import ComputePathToPose, SmoothPath   # noqa: E402

import safety as sf                                     # noqa: E402
import importlib.util as _ilu                           # noqa: E402

# route_curve owns the path SHAPING that is proven on this arena: the via-lane
# detour through the measured lane, and the local SimpleSmoother-style pass
# that gets the radius up. Imported rather than duplicated.
_spec = _ilu.spec_from_file_location('rc', os.path.join(HERE, 'route_curve.py'))
rc = _ilu.module_from_spec(_spec)
_spec.loader.exec_module(rc)

TF_F = os.path.expanduser('~/.fpms_arena_tf.json')
TURN_NEEDED_DEG = 8.0       # below this the curve absorbs it; see note above
SCAN_TRIES = 6              # the cold-start zero-sample race, retried
WANT_EDGE_MM = 70.0         # plan_xy's own comfort margin to the drivable edge
WANT_R_MM = sf.R_DRIVABLE + 100.0   # a radius with room, not one on the line
POSE_TOPIC = '/rover/arena_pose'
ARRIVE_MM = 90.0
Q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)


class M3Nav(Node):
    def __init__(self):
        super().__init__('m3_nav')
        self.pose = None
        self.pose_t = 0.0
        self.create_subscription(PoseStamped, POSE_TOPIC, self._pose, Q)
        self.sc = None
        self.create_subscription(LaserScan, '/scan_fixed', self._scan, Q)
        self.plan_ac = ActionClient(self, ComputePathToPose,
                                    'compute_path_to_pose')
        self.smooth_ac = ActionClient(self, SmoothPath, 'smooth_path')
        self._stop = threading.Event()
        threading.Thread(target=self._spin, daemon=True).start()

    def _spin(self):
        while not self._stop.is_set():
            try:
                rclpy.spin_once(self, timeout_sec=0.05)
            except Exception:
                break

    def _pose(self, m):
        # /rover/arena_pose IS ALREADY IN MILLIMETRES - no scaling. Multiplying
        # by 1000 "to convert from metres" printed the rover at (223037,
        # 316040) and turned the heading decision into nonsense (+144.7 deg of
        # "turn needed" on a route that needs none). ~/pose prints 223.0 for
        # the same message, which is the giveaway.
        q = m.pose.orientation
        self.pose = (m.pose.position.x, m.pose.position.y,
                     math.degrees(math.atan2(2.0 * (q.w * q.z),
                                             1.0 - 2.0 * q.z * q.z)))
        self.pose_t = time.time()

    def _scan(self, m):
        self.sc = m

    def obstacle_points(self):
        """Every on-mat scan return, in arena mm - one scan, unfiltered.

        route_curve's lane_via stacks these itself, so this is deliberately
        the raw single-sweep version, matching what it expects from
        route_follow's Rover.
        """
        sc, q = self.sc, self.pose
        if sc is None or q is None:
            return []
        out = []
        lz = math.radians(6.0848)
        for k, r in enumerate(sc.ranges):
            mm = r * 1000.0
            if not (math.isfinite(r) and mm > 35.0 and r < sc.range_max):
                continue
            a = sc.angle_min + k * sc.angle_increment + lz
            deg = (math.degrees(a) + 180.0) % 360.0 - 180.0
            if 90.0 <= deg <= 150.0:
                continue
            th = math.radians(q[2]) + a
            x = q[0] + mm * math.cos(th)
            y = q[1] + mm * math.sin(th)
            if 0.0 <= x <= 1300.0 and 0.0 <= y <= 1950.0:
                out.append((x, y))
        return out

    def spin(self, t=0.05):
        """route_curve's helpers call this; the spin thread does the work."""
        time.sleep(t)

    def solid_obstacles(self, seconds=0.7, frac=0.20, cell=50.0):
        # 1.2 s is ~12 sweeps at 10 Hz. What the 20% solidity threshold needs
        # is a COUNT of independent samples, not a long window: 49 sweeps and
        # 12 sweeps gave 31 and 30 solid cells on the same scene. A transient
        # has to appear in a fifth of them either way.
        """Obstacles that are REALLY there, from stacked scans.

        ONE SCAN IS MOSTLY NOISE, and a single snapshot has already produced
        three wrong answers on this rover - including a report that two
        staggered objects closed the mat to any route, which sent the operator
        looking for furniture that was not there. 214 stacked samples at a 20%
        threshold left ONE real object and a clear lane.

        The rover's own structure is excluded BY ANGLE: every close self-return
        sits between +90 and +150 degrees, down to 41 mm.
        """
        import collections
        acc = collections.Counter()
        nsc = 0
        t0 = time.time()
        while time.time() - t0 < seconds:
            sc, q = self.sc, self.pose
            if sc is not None and q is not None:
                nsc += 1
                lz = math.radians(6.0848)
                for k, r in enumerate(sc.ranges):
                    mm = r * 1000.0
                    if not (math.isfinite(r) and mm > 35.0
                            and r < sc.range_max):
                        continue
                    a = sc.angle_min + k * sc.angle_increment + lz
                    deg = (math.degrees(a) + 180.0) % 360.0 - 180.0
                    if 90.0 <= deg <= 150.0:
                        continue
                    th = math.radians(q[2]) + a
                    x = q[0] + mm * math.cos(th)
                    y = q[1] + mm * math.sin(th)
                    if 0.0 <= x <= 1300.0 and 0.0 <= y <= 1950.0:
                        acc[(int(x // cell) * cell, int(y // cell) * cell)] += 1
            time.sleep(0.05)
        if nsc < 12:
            return None, nsc
        thr = max(2, int(frac * nsc))
        return ([(cx + cell / 2.0, cy + cell / 2.0)
                 for (cx, cy), c in acc.items() if c >= thr], nsc)

    def wait_pose(self, t=8.0):
        t0 = time.time()
        while time.time() - t0 < t:
            if self.pose is not None:
                return self.pose
            time.sleep(0.05)
        return None


def tf_load():
    with open(TF_F) as f:
        return json.load(f)


def to_arena(tf, mx_mm, my_mm):
    th = -math.radians(tf['theta_deg'])
    ux, uy = mx_mm - tf['dx_mm'], my_mm - tf['dy_mm']
    return (math.cos(th) * ux - math.sin(th) * uy,
            math.sin(th) * ux + math.cos(th) * uy)


GOAL_CACHE = '/tmp/fpms_goal_cache.json'


def plan_goal(zone):
    """The goal for a zone, from ~/plan_xy.py, CACHED on its inputs.

    plan_xy owns the arc-standoff logic and must keep owning it - a second
    copy of that arithmetic would drift from the planner's silently, which is
    the mistake this project has already made with marker coordinates. But it
    is a separate process, and paying a full rclpy startup to be told the same
    goal again is most of what made planning slow.

    The goal depends on exactly two files: the surveyed zones and the arena
    transform. Key the cache on their mtimes and it is correct by
    construction - re-anchor or re-survey and the cache misses, as it should.
    """
    zf = os.path.expanduser('~/.fpms_zones.json')
    tf = os.path.expanduser('~/.fpms_arena_tf.json')
    try:
        key = [zone, os.path.getmtime(zf), os.path.getmtime(tf)]
    except OSError:
        key = None
    if key is not None:
        try:
            c = json.load(open(GOAL_CACHE))
            if c.get('key') == key:
                return c['goal']
        except Exception:
            pass
    r = subprocess.run(['python3', os.path.expanduser('~/plan_xy.py'), zone],
                       capture_output=True, text=True, timeout=300)
    for line in reversed((r.stdout or '').splitlines()):
        if line.strip().startswith('{'):
            d = json.loads(line.strip())
            if key is not None and d.get('ok'):
                try:
                    json.dump({'key': key, 'goal': d}, open(GOAL_CACHE, 'w'))
                except Exception:
                    pass
            return d
    return None


def rc_path_to_ros(template, pts, tf):
    """Turn shaped arena points back into the ROS Path that MPPI will follow.

    The header and frame come from the path Nav2 produced, so nothing
    downstream has to care that the geometry was reshaped in between.
    """
    from nav_msgs.msg import Path
    out = Path()
    out.header = template.header
    c = math.cos(math.radians(tf['theta_deg']))
    s2 = math.sin(math.radians(tf['theta_deg']))
    for i, (ax, ay) in enumerate(pts):
        ps = PoseStamped()
        ps.header = template.header
        ps.pose.position.x = (c * ax - s2 * ay + tf['dx_mm']) / 1000.0
        ps.pose.position.y = (s2 * ax + c * ay + tf['dy_mm']) / 1000.0
        nx, ny = pts[min(i + 1, len(pts) - 1)]
        yaw = math.atan2(ny - ay, nx - ax) + math.radians(tf['theta_deg'])
        ps.pose.orientation.z = math.sin(yaw / 2.0)
        ps.pose.orientation.w = math.cos(yaw / 2.0)
        out.poses.append(ps)
    return out


def hard_stop(why):
    """Cancel is not enough: this board latches the last motor command."""
    print('    STOPPING: %s' % why, flush=True)
    try:
        subprocess.run(['python3', os.path.expanduser('~/estop')],
                       capture_output=True, text=True, timeout=40)
        print('    ~/estop sent (raw serial) - motors zeroed', flush=True)
    except Exception as e:
        print('    ESTOP FAILED (%s) - PULL THE POWER' % e, flush=True)


PIN_TURN_STEP = 4.0          # the resolution the answer is quoted at
PIN_TURN_MAX = 80.0          # the whole range, so the answer is not clipped
# THE PATH RADIUS FLOOR IS NOT sf.R_DRIVABLE.
#
# 780 mm is the tightest circle this chassis can COMMAND - w 0.30 at v 0.22,
# and w cannot go higher because the inner duty is already 8.2 against a floor
# of 9, so the inner wheel stalls. A path sitting ON that limit spends the
# entire steering budget following its own nominal curve and has nothing left
# to correct cross-track with.
#
# Measured 2026-10-17, driving a path gated at 780: cross-track went
# 0 -> +3 -> -14 -> -32 -> -101 -> -185 -> -291 -> -405 mm with w pinned at
# +0.30 for five consecutive cycles, and the rover left the mat. The follower
# was saturated, not mis-signed. Two earlier MPPI runs overran by 283 and
# 314 mm through the same gate.
#
# So a path may use only part of the authority, and the rest is for steering:
#     R_path = V_CURVE / (W_CURVE_MAX * USABLE)
#            = 0.22 / (0.30 * 0.60) = 1222 mm
# That is the number paths are gated on. sf.R_DRIVABLE stays what it is - a
# measured property of the chassis - and is still the floor the pre-flight
# check reports against.
PATH_AUTHORITY = 0.60
R_WANT_MM = 0.22 / (0.30 * PATH_AUTHORITY) * 1000.0


def least_turn_plan(q, zone_arena, obs, need, base_standoff=300.0):
    """The SMALLEST pre-turn for which ONE curve reaches the zone with margin.

    ONE FLUID MOTION WITH NO TURN AT ALL IS NOT AVAILABLE HERE, and that is
    geometry rather than tuning. Measured 2026-10-17 from HOME, with a solid
    250 mm object lying across the route at y 1075 (five cells at 700+ hits
    across 147 scans):

        to pass it on the right the body centre needs x >= ~570 by y = 1075
        that is +347 mm of lateral in 759 mm, starting with no lateral rate
        the 780 mm floor radius delivers 342 mm
        passing on the left would need x <= -45, off the mat

    Short by five millimetres. So the honest question is not whether to turn
    but HOW LITTLE, and the sweep answers it with the real gate rather than an
    estimate: turns of 0, 4, 8, 12, 16 and 20 deg have NO curve that clears,
    24 deg clears at 824 mm, 28 deg at 835 mm.

    R_WANT_MM is why this takes 28 and not 24. 824 mm is 44 mm over a floor
    that was measured, not derived, and this chassis crabs; a gate that passes
    things sitting on its own limit will pass something undrivable the day the
    measurement is 5% out. Operator's call, and the right one.

    Returns (turn_to_heading, (gx, gy, gyaw), pts, clearance, radius, tried).
    """
    zx, zy = zone_arena[0], zone_arena[1]
    lo = sf.ROVER_HALF + sf.AIR
    hi_x, hi_y = sf.MAT_W - lo, sf.MAT_H - lo
    tried = 0
    delta = 0.0
    while delta <= PIN_TURN_MAX:
        for sign in ((0.0,) if delta == 0.0 else (-1.0, 1.0)):
            hdg = q[2] + sign * delta
            tried += 1
            so = base_standoff
            while so <= base_standoff + 460.0:
                best = None
                for dd in range(-180, 180, 5):
                    t = math.radians(dd)
                    gx, gy = zx + so * math.cos(t), zy + so * math.sin(t)
                    if not (lo <= gx <= hi_x and lo <= gy <= hi_y):
                        continue
                    if min(gx - lo, hi_x - gx,
                           gy - lo, hi_y - gy) < WANT_EDGE_MM:
                        continue
                    gyaw = math.degrees(math.atan2(zy - gy, zx - gx))
                    pts, cl, r = rc.pinned_curve(
                        (q[0], q[1]), hdg, (gx, gy), gyaw, obs, need,
                        samples=90, handles=rc.PIN_SCREEN)
                    if pts is None:
                        continue
                    clv = 1e9 if cl is None else cl
                    rv = 1e9 if r is None else r
                    if clv < need or rv < R_WANT_MM:
                        continue
                    k = min(rv, 4000.0)
                    if best is None or k > best[0]:
                        best = (k, gx, gy, gyaw)
                if best is not None:
                    _, gx, gy, gyaw = best
                    # RE-SHAPE THE WINNER FINELY. The screen used three
                    # handles; the fine grid is what gets driven, and it can
                    # only improve on what the screen already accepted.
                    pts, cl, r = rc.pinned_curve((q[0], q[1]), hdg,
                                                 (gx, gy), gyaw, obs, need)
                    if pts is None or (cl is not None and cl < need) or \
                            (r is not None and r < sf.R_DRIVABLE):
                        pts, cl, r = rc.pinned_curve(
                            (q[0], q[1]), hdg, (gx, gy), gyaw, obs, need,
                            handles=rc.PIN_SCREEN)
                    if pts is not None:
                        return hdg, (gx, gy, gyaw), pts, cl, r, tried
                so += 20.0
        delta += PIN_TURN_STEP
    return None


def stacked_obstacles(n, tries=SCAN_TRIES):
    """solid_obstacles, RETRIED.

    It returns None when fewer than 12 sweeps arrived, and then nothing is
    checked and nothing moves - which is the right failure, because checking a
    path against obstacles it cannot see is how a rover drives into one. But
    on a cold start that is a RACE and not a fault: the scan pipeline is still
    coming up, and one M3 plan aborted with "ONLY 0 scan samples" seconds
    before the same plan ran clean. So wait and ask again rather than making
    the operator re-run the mission.
    """
    for i in range(tries):
        obs, nsc = n.solid_obstacles()
        if obs is not None:
            return obs, nsc
        print('    only %d scan sweeps - waiting for the scan pipeline '
              '(%d of %d)' % (nsc, i + 1, tries), flush=True)
        for _ in range(40):
            n.spin(0.05)
    return None, 0


def best_arc_goal(zone_arena, start, obs, need, base_standoff=300.0,
                  turn_band=3.0):
    """The standoff point around an OUTSIDE-THE-ARENA marker that this chassis
    can actually drive to, chosen on the CURVE as well as the edge.

    WHY THIS IS NOT IN plan_xy, which owns every other goal on this rover.
    plan_xy scores arc candidates on one thing - margin to the drivable edge -
    because that is all it can see. It has no scan pipeline, so it cannot know
    how far the bow to a candidate has to bulge to clear an obstacle, and the
    bulge is what decides whether the curve is drivable: radius goes as
    chord squared over sagitta, so a goal that shortens the chord or demands
    more bulge is tighter even when it looks roomier.

    MEASURED on M3 from HOME, 2026-10-17. plan_xy's pick - 540 mm at -60 deg,
    (463,1511) - has a comfortable 84 mm of edge margin and a bow of 767-831 mm
    against the 780 mm this chassis sustains, so the gate refused it. 640 mm at
    -50 deg has MORE edge margin (106 mm) AND a 3395 mm bow, four times what is
    needed. 69 of the 108 candidates on that arc clear both tests; plan_xy
    happened to pick one of the 39 that do not. Teaching plan_xy this would
    mean a second copy of solid_obstacles, and a second copy of that arithmetic
    drifting from the first is a mistake this project has already made with
    marker coordinates - so the choice lives here, where the obstacles are.

    AND IT COSTS THE LEAST TURN, which is the whole point and was got wrong
    first time round. A symmetric quadratic Bezier puts all of its lateral
    offset at the midpoint, so its control point sits 2*sag off the chord and
    IT DEPARTS AT TWICE THE ANGLE THE GEOMETRY NEEDS. Measured from HOME: the
    object on the mat (x 125-375 at y 1125-1225, squarely on the line to M3)
    needs the body at x >= 545 by y = 1175, which is a bearing 20.4 deg off
    the nose - and the bow asked for 43.5, then spent the next 64 deg curving
    back. The rover was turned twice as far as the obstacle asked.
    A STRAIGHT LINE departs at the minimum angle the geometry allows and has
    no radius to fail, so bow_path returns it untouched when one clears. So
    candidates are ranked on the TURN they cost, and a straight shot wins on
    its own merits rather than by being special-cased.

    Proximity has not been thrown away: everything within turn_band degrees of
    the cheapest turn counts as equally cheap, and the nearest standoff in that
    band wins - which is plan_xy's own rule, applied second instead of first.
    """
    # THE GOAL BOX IS THE PHYSICAL ONE, not the costmap's.
    #
    # This carried plan_xy's 170 mm costmap inflation on top of the body
    # margin, and that inflation is a planner cost, not a thing the rover can
    # collide with. It pushed the nearest legal goal 417 mm from M3 and the
    # chosen one 680 mm, so a run that "arrived 86 mm from the goal" stopped
    # 709 mm short of the marker - measured by lidar against a landmark.
    # Operator, correctly: it never got to M3.
    #
    # What the body actually needs is ROVER_HALF + AIR from the mat edge.
    # With that, (240,1710) is legal and sits 273 mm from M3.
    zx, zy = zone_arena[0], zone_arena[1]
    lo = sf.ROVER_HALF + sf.AIR
    hi = sf.MAT_W - sf.ROVER_HALF - sf.AIR
    blo = sf.ROVER_HALF + sf.AIR
    bhi = sf.MAT_H - sf.ROVER_HALF - sf.AIR
    gx0, gy0, hdg0 = start[0], start[1], start[2]
    rows = []
    so = base_standoff
    while so <= base_standoff + 460.0:
        for dd in range(-180, 180, 5):
            t = math.radians(dd)
            gx, gy = zx + so * math.cos(t), zy + so * math.sin(t)
            if not (lo <= gx <= hi and blo <= gy <= bhi):
                continue
            edge = min(gx - lo, hi - gx, gy - blo, bhi - gy)
            # SCORE CANDIDATES ON THE CURVE THAT WILL BE DRIVEN, which now
            # leaves along the nose. Scoring with bow_path and then driving a
            # pinned curve would choose a goal for a different shape.
            gyaw = math.degrees(math.atan2(zy - gy, zx - gx))
            # COARSE here on purpose: this runs once per arc candidate -
            # 327 of them - so the fine grid would cost 40k curve
            # evaluations. The winner is re-shaped finely below.
            bow, cl, r = rc.pinned_curve((gx0, gy0), hdg0, (gx, gy), gyaw,
                                         obs, need, samples=90,
                                         handles=rc.PIN_COARSE)
            if bow is None or (cl is not None and cl < need) or \
                    (r is not None and r < sf.R_DRIVABLE):
                bow, cl, r = rc.bow_path((start[0], start[1]), (gx, gy),
                                         obs, need)
            if bow is None:
                continue
            # bow_path returns None for clearance when nothing is near the
            # path and None for radius when it is straight. Those are the BEST
            # possible answers, not missing ones, so they read as no limit.
            brg = math.degrees(math.atan2(gy - start[1], gx - start[0]))
            dep = brg
            if bow is not None and len(bow) > 3:
                dep = math.degrees(math.atan2(bow[3][1] - bow[0][1],
                                              bow[3][0] - bow[0][0]))
            rows.append((so, dd, gx, gy, edge,
                         1e9 if cl is None else cl,
                         1e9 if r is None else r,
                         abs((dep - start[2] + 180.0) % 360.0 - 180.0)))
        # the standoff steps out 20 mm at a time; the increment belongs to
        # the while, not to the bearing loop above it
        so += 20.0
    ok = [x for x in rows if x[5] >= need and x[6] >= WANT_R_MM
          and x[4] >= WANT_EDGE_MM]
    if ok:
        # GETTING THERE COMES FIRST. Ranking on turn cost alone was a
        # mistake: it preferred far goals, because a goal further out needs
        # less of a swing to line up on, and the standoff grew from 540 to
        # 680 mm - so the mission "succeeded" while stopping 709 mm short of
        # the marker. The point of the mission is the marker.
        #
        # So: NEAREST standoff that clears every test, and the turn cost
        # decides only between goals at effectively the same distance. A
        # standoff band of one grid step keeps that comparison meaningful.
        nearest = min(x[0] for x in ok)
        band = [x for x in ok if x[0] <= nearest + 20.0]
        return min(band, key=lambda x: (x[7], -x[4])), len(rows), len(ok), True
    # Nothing comfortable. Hand back the roomiest curve that is still LEGAL so
    # the gate gets the best shot the arc offers, rather than refusing from a
    # goal that was never the best one on it.
    legal = [x for x in rows if x[5] >= need and x[6] >= sf.R_DRIVABLE]
    if legal:
        return (min(legal, key=lambda x: (x[0], x[7])), len(rows), 0, False)
    return None, len(rows), 0, False


def do_turn(to_heading):
    """Turn with ~/spin, as a PROCESS.

    ~/spin is the only turn on this rover that uses all four wheels, closes on
    settled slam and lands inside 2 deg, and it owns its own rclpy context and
    its own per-direction calibration file. Importing it into this process
    would mean two rclpy contexts, so it is run the way the operator runs it.
    """
    r = subprocess.run(['python3', os.path.join(HERE, 'spin_turn.py'),
                        '--to', '%.2f' % to_heading, '--go'],
                       capture_output=True, text=True, timeout=300)
    keep = ('asked', 'LiDAR confirms', 'error', 'body moved', 'heading',
            'inside the coast', 'took', 'drift nulling', 'turning ')
    for line in (r.stdout or '').splitlines():
        s = line.strip()
        if any(k in s for k in keep):
            print('    %s' % s, flush=True)
    if r.returncode != 0:
        print('    the turn exited %d' % r.returncode, flush=True)
    return r.returncode == 0


def main():
    go = '--go' in sys.argv
    # --json: one line of machine-readable verdicts, for the dashboard.
    #
    # The dashboard used to call ~/safety, which checks the PLANNER'S RAW PATH
    # with no obstacle data: it reported "371 mm tightest" and "nothing near
    # the path in 0 returns" while this runner, on the smoothed and shaped
    # path with stacked scan returns, reported 712 mm and 163 mm. Two
    # different answers to the same question is worse than one inconvenient
    # one, so the dashboard now asks the thing that would actually drive.
    as_json = '--json' in sys.argv
    zone = 'M3'
    for a in sys.argv[1:]:
        if a in ('M1', 'M2', 'M3'):
            zone = a

    print('=' * 68)
    print('  %s BY COORDINATE - check, one turn, one live-steered curve' % zone)
    print('=' * 68)

    d = plan_goal(zone)
    if d is None or not d.get('ok'):
        print('  NO PLAN: %s' % ((d or {}).get('why', 'planner returned '
                                               'nothing')))
        return 1
    goal = d['goal_arena']
    print('\n  planner: %d poses, %.0f mm, %d reversals'
          % (len(d['path']), d['length_mm'], d.get('reversals', 0)))
    if d.get('approach_why'):
        print('  %s' % d['approach_why'])
    print('  goal (%.0f, %.0f) yaw %.1f, standoff %.0f mm'
          % (goal[0], goal[1], goal[2], d.get('standoff_mm', 0)))

    # THE PLANNER'S RAW PATH IS NOT READ HERE ANY MORE. It used to decide the
    # turn, and that was wrong: what gets CHECKED and DRIVEN is the bow or the
    # smoothed path below, and from HOME the raw path's departure heading
    # disagreed with the bow's by 45 degrees - so the turn test passed on a
    # path nothing drives. The heading now comes from the bow itself.

    rclpy.init()
    n = M3Nav()
    try:
        q = n.wait_pose()
        if q is None:
            print('\n  NO POSE on %s - is slam up? Nothing moved.' % POSE_TOPIC)
            return 1
        print('\n  rover at (%.0f, %.0f) hdg %.1f' % q)

        # ---- TRY THE BOW FIRST, because it almost always wins.
        #
        # Measured on every M3 plan so far: the planner's own path comes back
        # at 638-655 mm tightest radius and FAILS the drivable check, while
        # the bow clears at 1467-2067 mm. Running the planner's path through
        # the smoother's action server first, only to reject it, cost a
        # round trip and 3 s of smoothing budget for an answer already known.
        #
        # So: shape the bow from plan_xy's own path (which Nav2 already
        # planned - asking ComputePathToPose again for the same route was a
        # second full planning cycle), gate it, and only fall back to the
        # smoother and the via lane if the bow does not clear.
        # OBSTACLES FIRST, because both the goal and the turn depend on them.
        # This used to come AFTER the turn decision, which is exactly how the
        # turn came to be decided from the planner's raw path: no other path
        # existed yet at that point in the run.
        obs, nsc = stacked_obstacles(n)
        if obs is None:
            print('  NO SCAN DATA after %d tries - not checking a path '
                  'against obstacles I cannot see. Nothing moved.'
                  % SCAN_TRIES)
            return 1
        print('  %d solid obstacle cells from %d stacked scans'
              % (len(obs), nsc))
        need = sf.ROVER_HALF + sf.AIR

        zarena = d.get('zone_arena') or [1e9, 1e9]
        bow = bcl = br = None
        # TWO ROUNDS AT MOST. One turn, then one re-shape from where the turn
        # actually left the rover - and then drive whatever that gives. A
        # third round would be chasing a fixed point that does not exist,
        # because every turn moves the start that defines the bow.
        for attempt in (1, 2):
            # ---- ONE CURVE, AND THE LEAST TURN THAT MAKES IT DRIVABLE.
            #
            # This used to choose a goal first and then shape a path to it,
            # which got the order wrong: the goal that is cheapest to aim at
            # is not the goal that can be reached in one motion. The turn and
            # the curve are one decision, so they are made together, and the
            # turn is read from the heading the curve is PINNED to rather than
            # measured off its first few points - that measurement reported
            # 60.3 deg for a curve constructed to leave at 90.
            pick = least_turn_plan(q, zarena, obs, need)
            if pick is None:
                # A REFUSAL HERE IS THE ANSWER, NOT A PROMPT TO TRY SOMETHING
                # LOOSER. This used to `break` and fall through to the
                # planner-and-smoother branch, which gates on sf.R_DRIVABLE -
                # the saturation limit - and on 2026-10-17 that branch then
                # drove a 939 mm bow with w pinned at the cap, cross-track
                # hunting +184/-190 mm, and the rover left the mat. If no
                # curve clears the authority floor then this route cannot be
                # driven as one curve, and the honest move is to say so.
                print('  NO single curve reaches %s from here at any turn up '
                      'to %.0f deg, with a %.0f mm path floor.'
                      % (zone, PIN_TURN_MAX, R_WANT_MM))
                print('  Nothing moved. This route needs more than one curve,'
                      ' or the obstacle moved.')
                return 1
            dep, gl, bow, bcl, br, tried = pick
            shape = 'pinned'
            stand = math.hypot(gl[0] - zarena[0], gl[1] - zarena[1])
            if abs(gl[0] - goal[0]) > 1.0 or abs(gl[1] - goal[1]) > 1.0:
                print('  goal and turn chosen TOGETHER, least turn first '
                      '(%d start headings tried)' % tried)
                print('    (%.0f, %.0f) yaw %.1f - %.0f mm from %s, clearance '
                      '%.0f mm, tightest %s'
                      % (gl[0], gl[1], gl[2], stand, zone,
                         bcl if bcl is not None else 0.0,
                         ('%.0f mm' % br) if br else 'straight'))
                print('    plan_xy had (%.0f, %.0f) at %.0f mm - it scores '
                      'edge margin only and cannot see the obstacles'
                      % (goal[0], goal[1],
                         math.hypot(goal[0] - zarena[0],
                                    goal[1] - zarena[1])))
            goal = gl
            d['standoff_mm'] = stand
            err = (dep - q[2] + 180.0) % 360.0 - 180.0
            print('  the CURVE is pinned to %.1f deg, nose at %.1f -> %+.1f deg'
                  % (dep, q[2], err))
            if abs(err) < TURN_NEEDED_DEG:
                print('  under %.0f deg - the curve absorbs it, no turn'
                      % TURN_NEEDED_DEG)
                break
            if not go:
                print('  over %.0f deg - ONE turn to %.1f needed before the '
                      'curve (nothing moved)' % (TURN_NEEDED_DEG, dep))
                break
            if attempt == 2:
                print('  still %+.1f deg off after the turn - driving it; '
                      'MPPI and the ahead-guard own the rest' % err)
                break
            print('  over %.0f deg - turning to %.1f before the curve'
                  % (TURN_NEEDED_DEG, dep))
            do_turn(dep)
            # THE TURN MOVES THE START, SO THE BOW CHANGES. Measured: a 43.5
            # deg turn landed inside 1.3 deg but drifted the body 22 mm, which
            # shortened the chord 21 mm and took the bow from 875 mm to 767 -
            # under the floor, on a route that had passed before the turn. So
            # the goal and the bow are both re-chosen from where the rover now
            # is, rather than driving a curve computed for a pose it has left.
            q2 = n.wait_pose()
            if q2 is None:
                print('  LOST THE POSE after the turn. Nothing more moved.')
                return 1
            q = q2
            print('  rover now at (%.0f, %.0f) hdg %.1f - re-shaping' % q)
            o2, n2 = stacked_obstacles(n)
            if o2 is not None:
                obs, nsc = o2, n2

        if bow is not None:
            print('  %s curve: %d points, clearance %s, tightest %s'
                  % (shape, len(bow),
                     ('%.0f mm' % bcl) if bcl else 'nothing near',
                     ('%.0f mm' % br) if br else 'straight'))
        if (bow is not None and (bcl is None or bcl >= need)
                and (br is None or br >= sf.R_DRIVABLE)):
            print('  it clears both tests - taking it')
            ok, rows = sf.check_plan(zone, goal, bow, obs,
                                     zone_arena=d.get('zone_arena'),
                                     standoff=d.get('standoff_mm'))
            print('\n  --- pre-flight, on the path that will be driven ---')
            for nm, v, t in rows:
                print('  %-4s %-38s %s'
                      % ('PASS' if v is True else
                         ('----' if v is None else 'FAIL'), nm, t))
            if ok:
                if not go:
                    print('\n  (nothing moved - pass --go)')
                    return 0
                tf0 = tf_load()
                hdr = Header()
                hdr.frame_id = 'map'
                hdr.stamp = n.get_clock().now().to_msg()
                tmpl = Path()
                tmpl.header = hdr
                smoothed = rc_path_to_ros(tmpl, bow, tf0)
                fast = True
            else:
                print('\n  the bow did not pass the gate - falling back')
                fast = False
        else:
            fast = False

        # ---- the long way: plan, SMOOTH, then CHECK WHAT WILL BE DRIVEN
        if not fast:
        #
        # The order matters and it was wrong the first time. Checking the
        # planner's raw output and then driving something else is not a gate at
        # all - and the raw 8-connected grid path is NOT drivable here: the
        # safety check measured its tightest radius at 371 mm against the
        # 780 mm this chassis sustains, and refused it. Correctly. The
        # smoother is what makes it drivable, so the smoother runs first and
        # the gate measures its output.
            if not n.plan_ac.wait_for_server(timeout_sec=20.0):
                print('  no compute_path_to_pose server'); return 1
            tf = tf_load()
            pg = ComputePathToPose.Goal()
            pg.planner_id = 'GridBased'
            pg.use_start = False
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            c, s = (math.cos(math.radians(tf['theta_deg'])),
                    math.sin(math.radians(tf['theta_deg'])))
            ps.pose.position.x = (c*goal[0] - s*goal[1] + tf['dx_mm']) / 1000.0
            ps.pose.position.y = (s*goal[0] + c*goal[1] + tf['dy_mm']) / 1000.0
            yaw = math.radians(goal[2] + tf['theta_deg'])
            ps.pose.orientation.z = math.sin(yaw/2.0)
            ps.pose.orientation.w = math.cos(yaw/2.0)
            pg.goal = ps
            fut = n.plan_ac.send_goal_async(pg)
            t0 = time.time()
            while not fut.done() and time.time() - t0 < 40.0:
                time.sleep(0.05)
            gh = fut.result()
            rf = gh.get_result_async()
            t0 = time.time()
            while not rf.done() and time.time() - t0 < 90.0:
                time.sleep(0.05)
            nav_path = rf.result().result.path
            if not nav_path.poses:
                print('  the planner returned an empty path'); return 1

            # ---- SMOOTH IT, with nav2_smoother's own server
            smoothed = nav_path
            if n.smooth_ac.wait_for_server(timeout_sec=15.0):
                sg = SmoothPath.Goal()
                sg.path = nav_path
                sg.smoother_id = 'simple_smoother'
                # MAX_SMOOTHING_DURATION MUST BE SET. Left unset it defaults to
                # ZERO, and the server then interrupts the smoother immediately:
                #
                #   "Smoothing time exceeded allowed duration of -0.00"
                #   "did not complete smoothing in specified time limit(0.000000
                #    seconds) and was interrupted after 0.000986 seconds"
                #
                # The path came back with the same 48 poses and a 372 mm tightest
                # radius against 371 mm raw - untouched, and the safety gate
                # refused it. The smoother was never the problem; the goal was.
                sg.max_smoothing_duration = Duration(sec=1, nanosec=500000000)
                # FALSE, DELIBERATELY. With collision checking on, SimpleSmoother
                # REVERTS any corner it rounds that touches the inflated costmap -
                # and since rounding a grid staircase is exactly what cuts corners,
                # it undid its own work: measured, 48 poses in and 48 out, tightest
                # radius 372 mm against 371 mm raw, i.e. no change at all.
                #
                # The clearance is not being given up, it is being checked
                # somewhere better: the gate below measures the smoothed path
                # against STACKED scan returns and refuses it if the body does not
                # fit. That check uses the real obstacle set rather than an
                # inflated grid, and it is the authority on whether this drives.
                sg.check_for_collisions = False
                sfut = n.smooth_ac.send_goal_async(sg)
                t0 = time.time()
                while not sfut.done() and time.time() - t0 < 20.0:
                    time.sleep(0.05)
                sgh = sfut.result()
                if sgh is not None and sgh.accepted:
                    srf = sgh.get_result_async()
                    t0 = time.time()
                    while not srf.done() and time.time() - t0 < 40.0:
                        time.sleep(0.05)
                    sres = srf.result()
                    if sres is not None and sres.result.path.poses:
                        smoothed = sres.result.path
                        print('  smoothed: %d poses -> %d, %s'
                              % (len(nav_path.poses), len(smoothed.poses),
                                 'collision-checked' if not sres.result.was_completed
                                 else 'converged'))
                    else:
                        print('  the smoother returned nothing - using the raw path')
                else:
                    print('  the smoother refused the path - using the raw path')
            else:
                print('  NO smooth_path server - using the raw path, which the '
                      'gate will almost certainly refuse')

            # ---- THE GATE, on the smoothed path, in arena coordinates
            tf0 = tf_load()
            spath = [to_arena(tf0, q2.pose.position.x * 1000.0,
                              q2.pose.position.y * 1000.0)
                     for q2 in smoothed.poses]
            obs, nsc = stacked_obstacles(n)
            if obs is None:
                print('  NO SCAN DATA after %d tries - not checking a path '
                      'against obstacles I cannot see. Nothing moved.'
                      % SCAN_TRIES)
                return 1
            print('  %d solid obstacle cells from %d stacked scans' % (len(obs), nsc))
            ok, rows = sf.check_plan(zone, goal, spath, obs,
                                     zone_arena=d.get('zone_arena'),
                                     standoff=d.get('standoff_mm'))
            print('\n  --- pre-flight, on the path that will be driven ---')
            for nm, v, t in rows:
                print('  %-4s %-38s %s'
                      % ('PASS' if v is True else ('----' if v is None else 'FAIL'),
                         nm, t))
            if not ok:
                # NAV2'S PLANNER + SMOOTHER IS NOT ENOUGH IN THIS ARENA, measured:
                # the 2D grid path smooths to a 655 mm tightest radius against the
                # 780 mm this chassis sustains, and runs 109 mm from an obstacle
                # against a 145 mm half-body. Raising cost_travel_multiplier from
                # 2 to 5 changed the clearance not at all (109 mm either way), and
                # Hybrid-A* cannot produce a forward-only path here at all.
                #
                # What DOES work is routing through the lane the stacked scans
                # actually measure, then smoothing locally: that produced 993-1649
                # mm radii with 162-307 mm of clearance on this same geometry. So
                # the official stack plans and follows, and the shaping that this
                # arena needs happens in between.
                print('\n  the planner path will not do - reshaping')
                need = sf.ROVER_HALF + sf.AIR

                # ---- A BOW FIRST. One continuous arc from here to the goal,
                # bowed just far enough to clear what the scanner sees.
                #
                # This is tried BEFORE the via-lane detour because a via point puts
                # a CORNER in the path, and the corner is what the chassis cannot
                # drive. Measured on this exact route from HOME: the cornered
                # version smoothed to a 712 mm tightest radius - tighter than the
                # 780 mm the body sustains - so the gate refused a route that had
                # 163 mm of clearance and plenty of room. The space was there; the
                # shape was wasting it.
                #
                # The same clearance as one arc is nearly free: 90 mm of sagitta
                # over the 1219 mm chord gives 174 mm of clearance at a 2064 mm
                # radius, against 85 mm for the straight line.
                bow, bcl, br = rc.bow_path((q[0], q[1]), (goal[0], goal[1]),
                                           obs, need)
                if bow is not None:
                    print('    bow: %d points, clearance %s, tightest %s'
                          % (len(bow),
                             ('%.0f mm' % bcl) if bcl else 'nothing near',
                             ('%.0f mm' % br) if br else 'straight'))
                if (bow is not None
                        and (bcl is None or bcl >= need)
                        and (br is None or br >= sf.R_DRIVABLE)):
                    shaped, clear2, tight2, ws2 = bow, bcl, br, 0.0
                    print('    the bow clears and is drivable - taking it')
                else:
                    print('    the bow will not do - trying the measured lane')
                    shaped, clear2, tight2, ws2 = rc.make_curve(spath, obs, need)
                print('    local shaping: %d points, clearance %s, tightest %s'
                      % (len(shaped),
                         ('%.0f mm' % clear2) if clear2 else 'nothing near',
                         ('%.0f mm' % tight2) if tight2 else 'straight'))
                if (tight2 is not None and tight2 < sf.R_DRIVABLE) or \
                        (clear2 is not None and clear2 < need):
                    via, note = rc.lane_via(n, q[1], goal[1],
                                            line=((q[0], q[1]), (goal[0], goal[1])))
                    print('    %s' % note)
                    if via is not None:
                        leg1 = rc.resample([(q[0], q[1]), (via[0], via[1])],
                                           rc.RESAMPLE_MM)
                        leg2 = rc.resample([(via[0], via[1]), (goal[0], goal[1])],
                                           rc.RESAMPLE_MM)
                        cand = leg1 + leg2[1:]
                        shaped, clear2, tight2, ws2 = rc.make_curve(
                            cand, obs, need, pin=(len(leg1) - 1,))
                        print('    via the lane: %d points, clearance %s, '
                              'tightest %s'
                              % (len(shaped),
                                 ('%.0f mm' % clear2) if clear2 else 'nothing near',
                                 ('%.0f mm' % tight2) if tight2 else 'straight'))
                ok, rows = sf.check_plan(zone, goal, shaped, obs,
                                         zone_arena=d.get('zone_arena'),
                                         standoff=d.get('standoff_mm'))
                print('\n  --- pre-flight, on the shaped path ---')
                for nm, v, t in rows:
                    print('  %-4s %-38s %s'
                          % ('PASS' if v is True else
                             ('----' if v is None else 'FAIL'), nm, t))
                if not ok:
                    if as_json:
                        print(json.dumps({'ok': False, 'zone': zone,
                                          'stage': 'shaped',
                                          'goal': [goal[0], goal[1]],
                                          'checks': [{'name': a, 'ok': b,
                                                      'detail': c}
                                                     for a, b, c in rows]}))
                    else:
                        print('\n  REFUSED: no route this chassis can drive. '
                              'Nothing moved.')
                    return 1
                # rebuild the ROS path from the shaped arena points for FollowPath
                smoothed = rc_path_to_ros(smoothed, shaped, tf0)
            if as_json:
                print(json.dumps({'ok': ok, 'zone': zone, 'stage': 'ready',
                                  'goal': [goal[0], goal[1]],
                                  'checks': [{'name': a, 'ok': b, 'detail': c}
                                             for a, b, c in rows]}))
                if not go:
                    return 0
            if not go:
                print('\n  (nothing moved - pass --go)')
                return 0
            print('\n  driving the checked path: %d poses' % len(smoothed.poses))

        # ---- 5. DRIVE IT WITH THE FOLLOWER THAT KNOWS THIS CHASSIS.
        #
        # This was FollowPath + MPPI until 2026-10-17 and it failed the same
        # way twice in a row. Operator, watching it: "it turns the wrong way.
        # it turns to the right instead of left."
        #
        #   required bearing to the goal      69.8 deg
        #   actual track, sample to sample    64.0  65.7  65.6  61.8
        #   nose          64.4 62.3 65.6 69.2 69.8 57.9 -> 42.4 after the stop
        #   goal (660,1512), ended (1146,1818) = 486 mm RIGHT of it
        #
        # MPPI models a differential-drive robot, where +w curves the track
        # left. THIS CHASSIS CRABS and its lateral response is INVERTED - a
        # left yaw moves the TRACK right - so every correction MPPI made to
        # rejoin the path drove the track further off and the error grew
        # monotonically. route_curve had already measured that and written it
        # down: "+12.8 -> +20.8 -> +36.6, with w pinned at the cap the whole
        # way, until the goal was behind it".
        #
        # drive_curve is the law that is proven here: it takes the COURSE from
        # the position history, so it is the direction the body is really
        # travelling, crab included, and drives THAT onto the path's tangent
        # with a cross-track term. It held a line to 30-70 mm across eleven M1
        # missions and put M3 within 28 mm. It also steers around what the
        # scan sees instead of only stopping, and it owns its own arrival,
        # off-mat, boxed-in and timeout guards.
        #
        # The path is converted back to arena mm here rather than threaded
        # through every branch above, because `smoothed` is the one thing all
        # of them agree on: it is exactly what the gate measured.
        tfd = tf_load()
        drive_path = [to_arena(tfd, ps.pose.position.x * 1000.0,
                               ps.pose.position.y * 1000.0)
                      for ps in smoothed.poses]
        if len(drive_path) < 2:
            print('  the checked path has %d point(s) - nothing to drive'
                  % len(drive_path))
            return 1

        # THE LAST GATE, AND IT APPLIES TO EVERY BRANCH. The pre-flight check
        # above reports against sf.R_DRIVABLE because that is a real measured
        # property of the chassis, but what decides whether a path can be
        # FOLLOWED is how much steering authority is left over after tracking
        # it - see R_WANT_MM. Measured twice on 2026-10-17: paths at 939 and
        # 952 mm passed the pre-flight and then saturated w at the cap and
        # left the mat. So nothing drives without the margin, whichever
        # branch shaped it.
        rr = rc.max_curvature(rc.resample(drive_path, rc.RESAMPLE_MM))
        if rr is not None and rr < R_WANT_MM:
            print('  REFUSED: the path is %.0f mm at its tightest and the '
                  'follower needs %.0f mm to have anything left for steering.'
                  % (rr, R_WANT_MM))
            print('  Nothing moved. %s' % (
                'It passed the %.0f mm pre-flight floor, which is the '
                'chassis limit, not a drivable path.' % sf.R_DRIVABLE))
            return 1
        print('  path authority: %s tightest against a %.0f mm floor'
              % (('%.0f mm' % rr) if rr else 'straight', R_WANT_MM))
        # THE FOLLOWER NEEDS ITS OWN EXECUTOR, not start_spinning().
        #
        # start_spinning uses rclpy.spin_once(self), which services the GLOBAL
        # executor - and this process already has m3_nav's own node spinning
        # on it. With two nodes on one executor the follower's pose callback
        # never got serviced and it declared "never received a pose" after 8 s
        # while an independent check measured /rover/arena_pose at a steady
        # 20 Hz. Standalone ~/curve has the global executor to itself, which
        # is exactly why it has never hit this.
        #
        # route_follow's own docstring explains why a dedicated spin THREAD is
        # needed at all: /imu/data_raw at 50 Hz against the pose's 20 means a
        # loop calling spin_once itself almost never reaches the pose - it
        # measured ONE pose in 2.3 s. So the thread stays; only the executor
        # becomes private.
        rover = rc.Curver()
        rex = SingleThreadedExecutor()
        rex.add_node(rover)
        rex_stop = threading.Event()

        def _spin_rover():
            while not rex_stop.is_set():
                try:
                    rex.spin_once(timeout_sec=0.05)
                except Exception:
                    break

        threading.Thread(target=_spin_rover, daemon=True).start()

        def drop_rover():
            rex_stop.set()
            try:
                rex.remove_node(rover)
            except Exception:
                pass
            try:
                rover.destroy_node()
            except Exception:
                pass

        t0 = time.time()
        while rover.pose() is None and time.time() - t0 < 8.0:
            time.sleep(0.05)
        if rover.pose() is None:
            drop_rover()
            print('  the follower never received a pose (%d pose, %d scan, '
                  '%d imu messages). Nothing moved.'
                  % (rover.n_pose, rover.n_scan, rover.n_imu))
            return 1
        print('\n  --- driving, course-steered (not nose-steered) ---')
        try:
            ok2, why2 = rover.drive_curve(drive_path, goal_yaw=goal[2],
                                          label=zone)
        except Exception as e:
            ok2, why2 = False, 'the follower raised %s' % e
        p = rover.pose() or n.pose or q
        left = math.hypot(goal[0] - p[0], goal[1] - p[1])
        if not ok2:
            # drive_curve stops itself with a zero Twist, which IS the stop
            # this chassis respects. But the board LATCHES, so confirm the
            # rover really stopped instead of trusting it - and only escalate
            # to ~/estop if it did not. Escalating every time is not free:
            # ~/estop kills drive_node AND every Nav2 node by design, so an
            # unnecessary one leaves nothing able to drive the recovery.
            rover.stop()
            a = rover.pose()
            time.sleep(0.5)
            b = rover.pose()
            crept = (math.hypot(b[0] - a[0], b[1] - a[1])
                     if (a and b) else 0.0)
            print('  STOPPED: %s' % (why2 or 'the follower gave up'))
            if crept > 15.0:
                hard_stop('still moving %.0f mm after the stop' % crept)
            else:
                print('    confirmed stopped (%.0f mm of creep)' % crept)
            print('  (%.0f, %.0f) hdg %.1f, %.0f mm from the goal'
                  % (p[0], p[1], p[2], left))
            drop_rover()
            return 1
        drop_rover()
        print('\n' + '=' * 68)
        print('  FINISHED. (%.0f, %.0f) hdg %.1f, %.0f mm from the goal'
              % (p[0], p[1], p[2], left))
        print('=' * 68)
        return 0 if left <= ARRIVE_MM * 2 else 1
    finally:
        try:
            n._stop.set()
            n.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    sys.exit(main())
