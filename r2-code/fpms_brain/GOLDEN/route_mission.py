#!/usr/bin/env python3
"""M2 the way the operator drew it: Turn 1, Move 1, Turn 2, Move 2 (dock).

    python3 route_mission.py              pre-flight only, drives nothing
    python3 route_mission.py --plan       pre-flight + ask Nav2 for the route
    python3 route_mission.py --run        actually drive it

WHY THIS EXISTS ALONGSIDE m2_mission.py
---------------------------------------
m2_mission hands a goal to Nav2 and lets the MPPI controller drive. That was
tried on 2026-08-25 and the operator's report was: "it did not succeed, it
failed, it's exactly 800mm left of the zone, and it was too complex, and it
spun too much. It wasn't A* or shortest path."

Every part of that is explained by ONE architectural choice: a sampling
controller re-steers continuously, so on a chassis that ARCS through a ~143mm
pivot radius every correction is also a 143mm translation. The rover walks
itself sideways while "following" the path. MPPI was doing its job; the job is
wrong for this chassis.

So this file keeps Nav2 for the half it is genuinely good at - A* over a
costmap that has the obstacle in it - and throws away the half that hurts.
Execution is discrete: turn, then drive straight, then re-measure. Between
segments the rover is stationary and its pose is re-read, so the arc error
from a turn is OBSERVED rather than accumulated.

    PLAN     Nav2 ComputePathToPose        - A*, obstacle may be anywhere
    REDUCE   fpms_route.simplify_path      - dense grid path -> corners
    TURN 1   turn_to(), closed on the LiDAR
    MOVE 1   drive(), straight, corridor-monitored, until CLEAR of the obstacle
    TURN 2   turn_to(bearing to the zone)  - the "look EXACTLY at it" step
    MOVE 2   lidar_dock.dock()             - the crawl that already worked

THE TURN IS CLOSED ON THE LIDAR, NOT ON ANY YAW SOURCE
------------------------------------------------------
No yaw source on this rover has ever survived a measurement. The board's fused
yaw under-read by 1.60x and was sign-inverted; the gyro RATE under-read by
about 4x (38.7 deg asked, 36.0 measured, ~145 observed); odometry theta was
once frozen at exactly 0.0 across 139 degrees of real turning. Meanwhile a
rotation-only scan match resolves to 0.09 degrees on a 1.05 degree bin in
test, holds to 0.14 degrees when the turn also translates the body 143mm, and
to 0.3 degrees with 15% of returns dropped. See test_route.py.

(Scan matching for POSITION is a different question and the answer there is
no: it invented ~800mm of error in this arena, because the boundary is floor
tape the scanner looks straight over and there is nothing static to fix a
position against. Rotation only needs the room to keep its silhouette.)

SAFETY
------
 - The bridge boots DISARMED; this arms for the drive and disarms in a finally
   block, so a crash or Ctrl-C still leaves the wheels gated.
 - Every drive is bounded by distance AND time AND a corridor check.
 - Every turn is bounded by measured degrees AND time.
 - --run refuses unless pre-flight passes.
"""
import argparse
import json
import io
import math
import os
import signal
import sys
import time

import fpms_route as R
import lidar_dock
import rclpy
import tf2_ros
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import (DurabilityPolicy, QoSProfile,
                       ReliabilityPolicy)
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool, Float32, Int32MultiArray

# --- arena, in millimetres. fpms_missions.py is the source of truth for these
ARENA_W, ARENA_H = 1000.0, 1200.0
HOME = (842.5, 157.5)
M2 = (880.0, 1075.0)

# --- map frame == the rover's boot frame: map +x is arena +Y, map +y arena -X
def arena_to_map(ax, ay):
    return (ay - HOME[1]) / 1000.0, -(ax - HOME[0]) / 1000.0


def map_to_arena(mx, my):
    return HOME[0] - my * 1000.0, HOME[1] + mx * 1000.0


# --- driving -----------------------------------------------------------------
# Turn rate vs duty on this chassis is 6.3x NON-LINEAR. Duty 30 yields about
# 16 deg/s and could never finish a 90 degree turn inside its timeout; 50 is
# the measured floor for a turn that completes. Do not lower these to make the
# rover "gentler" - a turn that cannot finish is not gentle, it is a runaway.
TURN_DUTY = 50            # kept for turn_check.py
TURN_HZ = 20.0
# 0.9s, not 0.45. The body rings after the wheels stop and /scan_lidar only
# arrives at 9.4Hz, so a shorter settle measures a rover that is still moving.
TURN_SETTLE_S = 0.9
# 3.0 deg, because that is near the smallest turn this chassis can express: at
# duty 30 a minimum-length burst delivers about 3 degrees, most of it coast.
# A tolerance below the hardware's resolution is a loop that cannot terminate.
TURN_TOL_DEG = 2.5
# Aim at 60% of what remains, every time. The sequence converges from below,
# so it CANNOT overshoot by construction - the operator's requirement that the
# second turn must not overshoot. 0.6^n reaches 5% of a 48 degree turn in about
# four bursts.
TURN_APPROACH = 0.6
TURN_MIN_BURST_S = 0.14
# 1.4s and 14 tries. The failed run of 2026-08-26 STRANDED the rover: the
# return needed a 115 degree turn, each 1.0s burst was delivering only 11-15
# degrees, and the loop hit its 8-try ceiling with 14.3 degrees still to go -
# so the turn reported OUT OF TOLERANCE, the leg was abandoned, and the rover
# was left facing nowhere. Running out of attempts mid-turn is a worse failure
# than taking longer, and every burst is still individually bounded.
TURN_MAX_BURST_S = 1.4
TURN_MAX_TRIES = 14
# MEASURED 2026-08-26, degrees per second INCLUDING coast, per duty. Starting
# points only: turn_to() re-estimates each from what the burst actually
# delivered, so the rover recalibrates itself on the day's floor and battery.
TURN_RATE_DPS = {50: 43.0, 42: 36.0, 36: 12.0, 30: 7.0}
# The heading the rover is placed on in the start box, and the one it must be
# left on: arena +Y, straight up the arena at the zone. A rover that finishes
# home but crooked is not ready for the next run, and re-anchoring on a crooked
# pose bakes that error into the whole arena frame.
HOME_HEADING_DEG = 90.0
# The last reverse home stops short, because clamp_to_arena trims any leg that
# would end outside the arena AND back_out then cuts early by its own lead.
# Both are deliberate - together they are what stopped the rover reversing out
# the back of the arena - so instead of loosening either, the retrace finishes
# by reversing whatever distance is actually left. Self-limiting: the top-up IS
# the measured residual, so at HOME it is zero and nothing happens.
HOME_TOPUP_MIN_MM = 50.0
HOME_TOPUP_MAX_MM = 420.0
# Only reverse if HOME is genuinely behind. If it has ended up in front, that
# is a different failure and quietly driving forward would hide it.
HOME_TOPUP_BEHIND_TOL_DEG = 50.0

# The operator's requirement, raised twice. First: "that first turn has to turn
# more than 30 degrees" - not a token 9 degree lean past an obstacle at arm's
# length. Then, having watched 32 work: "turning wasn't strong enough, still".
# 45 is the angle the sketch actually draws, and it buys real clearance: at a
# 600mm leg it puts the rover 424mm to the side of the straight line instead of
# 318mm, so the body passes the obstacle with room rather than skimming it.
MIN_FIRST_TURN_DEG = 45.0
# The rover drove OUT OF THE ARENA on 2026-08-26, finishing at (993, 1163) in a
# 1000x1200 box. Nothing objected: the keepout mask is grown 100mm past the
# tape so the planner may legally route into that band, and a 198mm drive
# overshoot carried the body the rest of the way. The mask cannot be tightened
# without stopping the rover rotating at the zone, so the leg length is clamped
# here instead - the arena is known, and no leg has any business ending outside
# it.
ARENA_EDGE_KEEP_MM = 60.0

DRIVE_DUTY = 26           # phase6's measured forward duty
DRIVE_HZ = 20.0
DRIVE_KPH = 10.0          # heading hold, duty counts per radian of error
DRIVE_CORR_MAX = 6.0
COUNTS_PER_MM = 5.5
# MEASURED 2026-08-26: asked for 508mm, travelled 706mm. The loop stops when
# the ticks reach the target, but the body carries ~200mm further while the
# duty decays and the wheels settle. That overshoot drove the rover to arena
# (993, 1163) - OUTSIDE a 1000x1200 arena - because the keepout mask is grown
# 100mm past the tape and so did not object.
# Self-calibrating: each drive measures its own overshoot and the next one cuts
# earlier by that much.
DRIVE_LEAD_MM = 150.0
DRIVE_LEAD_MAX_MM = 300.0

BODY_HALF_MM = 115.0      # footprint half-width
CORRIDOR_HALF_MM = 150.0  # body plus a 35mm margin each side
FRONT_STOP_MM = 260.0     # abort a straight leg if something is this close
CLEAR_MARGIN_MM = 180.0   # the obstacle must be this far outside the corridor

TF_FRESH_S = 2.0
MIN_RETURNS = 60
POSE_MARGIN_MM = 700.0


class Route(Node):
    def __init__(self):
        super().__init__("fpms_route_mission")
        self.scan = None
        self.ticks = None
        self.ticks_t = 0.0
        self.imu_yaw = 0.0
        self._tick0 = None
        self._rate = dict(TURN_RATE_DPS)
        # THE LIDAR IS THE HEADING AUTHORITY. The gyro under-reads
        # fast rotation, so every turn compares the two and folds the
        # difference in here. here() adds it, which keeps the mission's
        # bearings honest without touching TF, which Nav2 owns.
        self.heading_bias = 0.0
        self._drive_lead = DRIVE_LEAD_MM
        self.create_subscription(LaserScan, "/scan_lidar", self._on_scan, 5)
        self.create_subscription(Int32MultiArray, "/wheel_ticks",
                                 self._on_ticks, 10)
        self.create_subscription(Imu, "/imu", self._on_imu, 10)
        # The board's own FUSED yaw, as an independent witness. It is
        # absolute and needs no scale, and over 138 degrees of turning
        # it tracked truth to 3.5 degrees while the stack's integrated
        # gyro was out by 112. fpms_odom_tf now steers by it, so this
        # is here to CHECK that, not to duplicate it.
        self.board_yaw = None
        self.create_subscription(Float32, "/board_yaw",
                                 self._on_board_yaw, 10)
        self.duty_pub = self.create_publisher(Int32MultiArray, "/cmd_duty", 10)
        self.arm_pub = self.create_publisher(Bool, "/bridge_arm", 10)
        self.planner = ActionClient(self, ComputePathToPose,
                                    "compute_path_to_pose")
        self.tf_buf = tf2_ros.Buffer()
        self.tf_lis = tf2_ros.TransformListener(self.tf_buf, self)
        self.clear_global = self.create_client(
            ClearEntireCostmap, "/global_costmap/clear_entirely_global_costmap")
        self.clear_local = self.create_client(
            ClearEntireCostmap, "/local_costmap/clear_entirely_local_costmap")
        # The costmap is published TRANSIENT_LOCAL (latched). Subscribing with
        # the default volatile QoS silently matches nothing and the grid never
        # arrives - which would make every shortcut unverifiable.
        self.costmap = None
        self.create_subscription(
            OccupancyGrid, "/global_costmap/costmap", self._on_costmap,
            QoSProfile(depth=1,
                       reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))

    # ---- subscriptions
    def _on_scan(self, s):
        self.scan = s

    def _on_costmap(self, m):
        self.costmap = R.Grid(m.info.width, m.info.height, m.info.resolution,
                              m.info.origin.position.x,
                              m.info.origin.position.y, list(m.data))

    def grid(self, timeout=8.0):
        t0 = time.time()
        while self.costmap is None and time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
        return self.costmap

    def _on_ticks(self, m):
        self.ticks = list(m.data)
        self.ticks_t = time.time()

    def _on_board_yaw(self, m):
        self.board_yaw = float(m.data)

    def _on_imu(self, m):
        q = m.orientation
        self.imu_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                  1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def pump(self, seconds):
        t0 = time.time()
        while time.time() - t0 < seconds:
            rclpy.spin_once(self, timeout_sec=0.02)

    def fresh_scan(self, timeout=3.0):
        """A scan that ARRIVED AFTER this call. Never reuse a latched one for
        a rotation measurement - a stale scan measures a turn as zero."""
        self.scan = None
        t0 = time.time()
        while self.scan is None and time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
        return self.scan

    # ---- the io surface lidar_dock.dock() drives the rover through
    def front(self):
        s = self.scan
        if s is None:
            return None
        return lidar_dock.front_clearance_mm(
            s.ranges, s.angle_min, s.angle_increment, s.range_max)

    def travelled(self):
        if self.ticks is None:
            return 0.0
        if self._tick0 is None:
            self._tick0 = list(self.ticks)
        d = [abs(a - b) for a, b in zip(self.ticks, self._tick0)]
        return (sum(d) / float(len(d))) / COUNTS_PER_MM

    def yaw(self):
        return self.imu_yaw

    def ticks_ok(self):
        return self.ticks is not None and (time.time() - self.ticks_t) < 2.5

    def duty(self, l, r):
        m = Int32MultiArray()
        m.data = [int(round(l)), int(round(l)), int(round(r)), int(round(r))]
        self.duty_pub.publish(m)
        rclpy.spin_once(self, timeout_sec=0.01)

    def stop(self):
        for _ in range(4):
            m = Int32MultiArray()
            m.data = [0, 0, 0, 0]
            self.duty_pub.publish(m)
            rclpy.spin_once(self, timeout_sec=0.02)

    def arm(self, on):
        m = Bool()
        m.data = bool(on)
        sent = 0
        for _ in range(6):
            try:
                self.arm_pub.publish(m)
                sent += 1
                rclpy.spin_once(self, timeout_sec=0.05)
            except Exception:
                pass
            time.sleep(0.1)
        print("  bridge %s (%d/6 published)"
              % ("ARMED" if on else "DISARMED", sent))
        return sent > 0

    # ---- pose
    def tf_lookup(self, parent, child, timeout=8.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            try:
                return self.tf_buf.lookup_transform(parent, child,
                                                    rclpy.time.Time())
            except Exception:
                rclpy.spin_once(self, timeout_sec=0.05)
        return None

    def here(self):
        """(arena_x, arena_y, heading_deg_in_arena) or None.

        Heading is reported in ARENA degrees, where +Y (towards M2) is 90 -
        the direction the rover faces when it is placed in the start box.
        """
        t = self.tf_lookup("map", "base_footprint", timeout=3.0)
        if t is None:
            return None
        mx = t.transform.translation.x
        my = t.transform.translation.y
        q = t.transform.rotation
        map_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        ax, ay = map_to_arena(mx, my)
        return ax, ay, math.degrees(map_yaw) + 90.0 + self.heading_bias

    # ---- planning: Nav2's A*, over a costmap that has the obstacle in it
    def clear_costmaps(self):
        for cli, name in ((self.clear_global, "global"),
                          (self.clear_local, "local")):
            if cli.wait_for_service(timeout_sec=5.0):
                fut = cli.call_async(ClearEntireCostmap.Request())
                rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
            else:
                print("  (%s costmap clear service absent)" % name)

    def plan(self, from_xy, to_xy, planner_id="ThetaStar"):
        """A* from Nav2. Returns a list of (arena_x, arena_y) or None."""
        if not self.planner.wait_for_server(timeout_sec=15.0):
            print("  ComputePathToPose action server not available")
            return None
        g = ComputePathToPose.Goal()
        now = self.get_clock().now().to_msg()
        sx, sy = arena_to_map(*from_xy)
        gx, gy = arena_to_map(*to_xy)
        g.start.header.frame_id = "map"
        g.start.header.stamp = now
        g.start.pose.position.x = float(sx)
        g.start.pose.position.y = float(sy)
        g.start.pose.orientation.w = 1.0
        g.goal.header.frame_id = "map"
        g.goal.header.stamp = now
        g.goal.pose.position.x = float(gx)
        g.goal.pose.position.y = float(gy)
        g.goal.pose.orientation.w = 1.0
        g.use_start = True
        # MUST be named. With more than one planner configured,
        # planner_server rejects an empty planner_id outright:
        # "planner  is not a valid planner". It only defaults when
        # exactly one plugin is loaded.
        g.planner_id = planner_id or "ThetaStar"
        fut = self.planner.send_goal_async(g)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=20.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            print("  plan REJECTED")
            return None
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rf, timeout_sec=25.0)
        res = rf.result()
        if res is None or res.status != GoalStatus.STATUS_SUCCEEDED:
            print("  plan FAILED (status %s)"
                  % (None if res is None else res.status))
            return None
        poses = res.result.path.poses
        if len(poses) < 2:
            print("  plan returned %d poses - unusable" % len(poses))
            return None
        # MAP metres, not arena mm: the costmap the shortcutter checks
        # against is addressed in map metres, and converting twice is how a
        # frame bug gets in.
        return [(p.pose.position.x, p.pose.position.y) for p in poses]

    # ---- TURN: timed bursts, measured stationary, always approached from below
    #
    # WHY NOT A NORMAL CLOSED LOOP. The obvious design - command the turn and
    # stop when the measured angle reaches the target - was tried and overshot
    # by 2.6x (asked 20 deg, delivered 49). Two reasons, both measured:
    #   /scan_lidar arrives at 9.4Hz via MQTT, and at duty 50 this chassis
    #   turns ~43 deg/s, so the body moves ~4.5 degrees between consecutive
    #   feedback samples before latency is even counted; and
    #   it COASTS a long way after duty goes to zero.
    # A loop that reacts to "I have arrived" therefore always arrives late.
    #
    # So each move is a burst of fixed DURATION, sized from a measured rate,
    # after which the wheels stop and the rotation is measured with the body
    # STILL. A stationary-to-stationary scan match is not smeared and is the
    # measurement that resolves to a tenth of a degree.
    #
    # Every burst aims at only TURN_APPROACH of what remains, so the sequence
    # converges from below and cannot overshoot by construction - which is the
    # operator's requirement that the second turn must not overshoot. The rate
    # model self-calibrates from each burst, so the constants below are a
    # starting point, not a claim.

    def _pick_duty(self, deg):
        """Turn rate vs duty is 6.3x NON-LINEAR on this chassis, measured:
        ~43 deg/s at duty 50, 36 at 42, 12 at 36, 7 at 30. Below ~30 it does
        not reliably break stiction at all."""
        # 42 is the CEILING, not 50. MEASURED 2026-08-26: a duty-50 burst of
        # 1.0s turned the rover 77.8 deg by LiDAR but only 68.5 deg by gyro -
        # the two witnesses, which agree to 0.05 deg at duty 42, diverged by
        # 9.2 deg. The gyro under-reads when the body turns fast. Nothing is
        # gained by the extra speed: a 77 deg turn takes about 7s either way,
        # because the approach is what costs the time, not the first burst.
        if deg >= 12.0:
            return 42
        if deg >= 5.0:
            return 36
        return 30

    def _burst(self, duty, seconds, ccw):
        """Turn at `duty` for `seconds`, stop, then measure it standing still.

        Returns measured degrees (CCW positive), or None if the LiDAR could
        not measure it. The during-burst accumulation is kept only as a PRIOR
        for the stationary match: it is smeared and rough, but it is enough to
        stop a large turn aliasing onto the wrong shift.
        """
        s0 = self.fresh_scan()
        if s0 is None:
            return None
        inc = s0.angle_increment
        before = list(s0.ranges)
        prev = before
        acc = 0.0
        sign = 1.0 if ccw else -1.0
        # both left wheels one way, both right the other, ALL FOUR moving.
        # Never let a side reach zero: the chassis then pivots about that
        # wheel rather than about its centre, which is a much larger
        # translation than the arc it is supposed to make.
        l, r = -sign * duty, sign * duty
        t0 = time.time()
        while time.time() - t0 < seconds:
            self.duty(l, r)
            time.sleep(1.0 / TURN_HZ)
            s2 = self.scan
            if s2 is None or s2 is prev:
                continue
            d = R.rotation_between(prev, list(s2.ranges), inc, max_deg=25.0,
                                   range_max=s2.range_max)
            if d is not None:
                acc += d
                prev = list(s2.ranges)
        self.stop()
        self.pump(TURN_SETTLE_S)
        s3 = self.fresh_scan()
        if s3 is None:
            return acc
        got = R.rotation_between(before, list(s3.ranges), inc, max_deg=30.0,
                                 range_max=s3.range_max, centre_deg=acc)
        return acc if got is None else got

    def turn_to(self, target_bearing_deg, label="", tol=None):
        """Turn to an ARENA bearing. Returns (ok, achieved_bearing_deg)."""
        tol = TURN_TOL_DEG if tol is None else tol
        pose = self.here()
        if pose is None:
            print("  turn: no pose")
            return False, None
        want = R.ang_diff_deg(target_bearing_deg, pose[2])
        print("  %s: heading %+.1f -> %+.1f  (turn %+.1f deg)"
              % (label or "turn", pose[2], target_bearing_deg, want))
        if abs(want) < tol:
            print("    already within %.1f deg, not turning" % tol)
            return True, pose[2]

        turned = 0.0
        for k in range(TURN_MAX_TRIES):
            rem = R.ang_diff_deg(want, turned)
            if abs(rem) < tol:
                break
            aim = abs(rem) * TURN_APPROACH
            duty = self._pick_duty(aim)
            rate = self._rate.get(duty, 20.0)
            secs = max(TURN_MIN_BURST_S, min(TURN_MAX_BURST_S, aim / rate))
            got = self._burst(duty, secs, rem > 0)
            if got is None:
                self.stop()
                print("    ABORT: the LiDAR could not measure the turn")
                return False, None
            turned += got
            # self-calibrate: what this duty actually delivers per second,
            # coast included, on this floor, today.
            if abs(got) > 1.0:
                meas = abs(got) / secs
                self._rate[duty] = 0.5 * rate + 0.5 * meas
            print("    burst %d: duty %d for %.2fs -> %+6.2f deg  "
                  "(wanted %+.1f, %+.1f still to go)"
                  % (k + 1, duty, secs, got, rem,
                     R.ang_diff_deg(want, turned)))
            if abs(got) < 1.0 and duty >= 50:
                print("    the wheels are not breaking free at full duty")
                break

        # Fold the gyro/LiDAR disagreement into the heading bias. `turned` is
        # the LiDAR's total for this turn and is the number to believe; the
        # odometry's own delta over the same interval is the one that drifts.
        raw2 = self.here()
        if raw2 is not None:
            odom_delta = R.ang_diff_deg(raw2[2], pose[2])
            slip = R.ang_diff_deg(turned, odom_delta)
            if abs(slip) > 0.5:
                self.heading_bias += slip
                print("    heading bias %+.2f deg (gyro slipped %+.2f during "
                      "this turn; LiDAR is the authority)"
                      % (self.heading_bias, slip))

        err = R.ang_diff_deg(want, turned)
        ok = abs(err) < tol
        pose2 = self.here()
        print("    turn %s: %+.1f deg delivered, %+.1f deg error, "
              "heading now %+.1f"
              % ("OK" if ok else "OUT OF TOLERANCE", turned, err,
                 pose2[2] if pose2 else float("nan")))
        return ok, (pose2[2] if pose2 else None)

    # ---- DRIVE: straight, corridor-monitored
    def drive(self, distance_mm, label="", stop_when_clear_of=None):
        """Drive straight. Returns (ok, travelled_mm, reason).

        stop_when_clear_of: if given, an (bearing_deg, range_mm) obstacle in
        the ARENA frame that this leg exists to get past. The leg will not
        finish early, but it WILL extend past distance_mm (up to 1.5x) if the
        obstacle is still inside the corridor - which is the operator's
        "move forward until CLEAR of obstacle".
        """
        print("  %s: drive %.0fmm" % (label or "move", distance_mm))
        self._tick0 = None
        self.pump(0.4)
        self.travelled()
        yaw0 = self.yaw()
        t0 = time.time()
        dt = 1.0 / DRIVE_HZ
        # CUT EARLY. The body carries on after the duty stops; how far is
        # measured from the previous drive rather than assumed.
        cut = max(40.0, distance_mm - self._drive_lead)
        limit_s = max(8.0, distance_mm / 90.0 + 6.0)
        hard_max = distance_mm * 1.5 if stop_when_clear_of else distance_mm
        reason, ok = "arrived", True
        last_dm, last_t = 0.0, t0

        while True:
            dm = self.travelled()
            s = self.scan
            front = None
            if s is not None:
                front = R.corridor_clear_mm(
                    s.ranges, s.angle_min, s.angle_increment, s.range_max,
                    0.0, CORRIDOR_HALF_MM, 1200.0)

            if front is not None and front <= FRONT_STOP_MM:
                reason, ok = "obstacle at %.0fmm" % front, False
                break
            if dm >= cut:
                if not stop_when_clear_of:
                    break
                if front is None or front > distance_mm:
                    break
                if dm >= hard_max:
                    reason, ok = "still not clear after %.0fmm" % dm, False
                    break
            if not self.ticks_ok():
                reason, ok = "wheel ticks stale", False
                break
            now = time.time()
            if dm - last_dm > 8.0:
                last_dm, last_t = dm, now
            elif now - last_t > 3.0:
                reason, ok = "stalled at %.0fmm" % dm, False
                break
            if now - t0 > limit_s:
                reason, ok = "timeout at %.0fmm" % dm, False
                break

            e = R.ang_norm(self.yaw() - yaw0)
            c = max(-DRIVE_CORR_MAX, min(DRIVE_CORR_MAX, e * DRIVE_KPH))
            self.duty(DRIVE_DUTY - c, DRIVE_DUTY + c)
            time.sleep(dt)

        self.stop()
        self.pump(0.35)
        dm = self.travelled()
        if ok and reason == "arrived":
            over = dm - cut
            if 0.0 <= over <= DRIVE_LEAD_MAX_MM:
                self._drive_lead = min(DRIVE_LEAD_MAX_MM,
                                       0.5 * self._drive_lead + 0.5 * over)
        print("    %s %.0fmm of %.0fmm asked (cut at %.0f, carried %.0f; "
              "lead now %.0f) (%s)"
              % ("moved" if ok else "STOPPED after", dm, distance_mm, cut,
                 dm - cut, self._drive_lead, reason))
        return ok, dm, reason

    def run_dock(self, distance_mm):
        self._tick0 = None
        self.pump(1.2)
        self.travelled()
        print("  dock: crawling up to %.0fmm, LiDAR stop at %.0fmm"
              % (distance_mm, lidar_dock.DOCK_LIDAR_STOP_MM))
        return lidar_dock.dock(self, distance_mm,
                               log=lambda m: print("    " + m))


    def back_out(self, mm=400.0):
        """Reverse straight back, watching the REAR with the LiDAR.

        Backing up blind has already lost a run on this rover. The scanner is
        360 degrees, so there is no reason to: the same corridor test that
        guards forward motion works at 180 degrees.
        """
        # CUT EARLY, exactly as drive() does. Reversing had no lead
        # compensation and carried ~175mm past every target: asked 652 it did
        # 818, asked 551 it did 737, and the retrace ran out the back of the
        # arena to y = -259. The forward drive had the same fault and the same
        # cure; it simply was not carried across.
        cut = max(40.0, mm - self._drive_lead)
        print("  back out %.0fmm (cut at %.0f, watching the rear)" % (mm, cut))
        self._tick0 = None
        self.pump(0.4)
        self.travelled()
        yaw0 = self.yaw()
        t0 = time.time()
        dt = 1.0 / DRIVE_HZ
        ok, reason = True, "clear"
        while True:
            dm = self.travelled()
            if dm >= cut:
                break
            s = self.scan
            if s is not None:
                rear = R.corridor_clear_mm(
                    s.ranges, s.angle_min, s.angle_increment, s.range_max,
                    180.0, CORRIDOR_HALF_MM, 900.0)
                if rear is not None and rear <= FRONT_STOP_MM:
                    ok, reason = False, "something %.0fmm behind" % rear
                    break
            if not self.ticks_ok():
                ok, reason = False, "wheel ticks stale"
                break
            if time.time() - t0 > mm / 60.0 + 8.0:
                ok, reason = False, "timeout at %.0fmm" % dm
                break
            e = R.ang_norm(self.yaw() - yaw0)
            c = max(-DRIVE_CORR_MAX, min(DRIVE_CORR_MAX, e * DRIVE_KPH))
            self.duty(-(DRIVE_DUTY) - c, -(DRIVE_DUTY) + c)
            time.sleep(dt)
        self.stop()
        self.pump(0.35)
        dm = self.travelled()
        if ok:
            over = dm - cut
            if 0.0 <= over <= DRIVE_LEAD_MAX_MM:
                self._drive_lead = min(DRIVE_LEAD_MAX_MM,
                                       0.5 * self._drive_lead + 0.5 * over)
        print("    backed out %.0fmm of %.0fmm asked (carried %.0f; lead now "
              "%.0f) (%s)" % (dm, mm, dm - cut, self._drive_lead, reason))
        return ok


# lidar_dock.dock() expects these exact names; they already match.

def _waterd(path, method="GET", timeout=15):
    import urllib.request
    req = urllib.request.Request("http://127.0.0.1:8087" + path, method=method)
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read().decode())



def preflight(n):
    print("PRE-FLIGHT")
    s = n.fresh_scan(timeout=10.0)
    if s is None:
        print("  NO LIDAR - /scan_lidar is silent. fpms-rover-agent owns the")
        print("  LiDAR serial port and feeds it over MQTT; if it is stopped,")
        print("  the scan dies. Check it is running.")
        return False
    usable = sum(1 for r in s.ranges
                 if r is not None and math.isfinite(r) and r > 0.05)
    print("  LiDAR returns          %d (need %d)" % (usable, MIN_RETURNS))
    if usable < MIN_RETURNS:
        return False

    pose = n.here()
    if pose is None:
        print("  map -> base_footprint  NOT AVAILABLE - nothing is publishing")
        print("  the map frame, so there is no frame to navigate in.")
        return False
    ax, ay, hdg = pose
    print("  rover is at arena     (%.0f, %.0f) heading %+.1f deg"
          % (ax, ay, hdg))
    off = math.hypot(ax - HOME[0], ay - HOME[1])
    print("  distance from HOME    %.0fmm" % off)
    if off > POSE_MARGIN_MM:
        print("  that is a long way from the start box. Either the rover is")
        print("  not in it, or the map was anchored somewhere else. Re-anchor")
        print("  before running: ./anchor_and_go.sh")
        return False

    d = math.hypot(M2[0] - ax, M2[1] - ay)
    brg = R.bearing_deg((ax, ay), M2)
    print("  M2 is                 %.0fmm away, bearing %+.1f deg (turn %+.1f)"
          % (d, brg, R.ang_diff_deg(brg, hdg)))

    ob = R.obstacle_bearing_mm(s.ranges, s.angle_min, s.angle_increment,
                               s.range_max)
    if ob is None:
        print("  obstacle              NOTHING seen within 1400mm")
    else:
        b, rmm, cnt = ob
        print("  obstacle              bearing %+.1f deg, %.0fmm, %d returns"
              % (b, rmm, cnt))
    corr = R.corridor_clear_mm(s.ranges, s.angle_min, s.angle_increment,
                               s.range_max, 0.0, CORRIDOR_HALF_MM, 1300.0)
    print("  straight ahead        %s"
          % ("clear to 1300mm" if corr is None else "blocked at %.0fmm" % corr))
    return True




# ---------------------------------------------------------------------------
# the route, as the operator drew it
# ---------------------------------------------------------------------------
#
# The sketch is: turn onto a heading that clears the obstacle, drive until
# clear, turn to look EXACTLY at the zone, drive in and dock. This loop is
# that, written so it also handles the two cases the sketch does not draw -
# no obstacle at all, and an obstacle needing more than one detour leg -
# without ever adding a turn it does not need.
#
# Each pass asks ONE question: is the straight line to the target clear? If
# yes, turn to it and finish. If no, take exactly one detour leg towards the
# first corner A* offers, and ask again. On a clear arena that is one turn and
# one move; with the obstacle in the way it is the two the operator drew.
#
# The pose is re-measured between legs and never accumulated across them,
# which is what makes the ~143mm sideways translation of an arcing turn a
# measured quantity rather than a growing error.

MAX_LEGS = 4



def clamp_to_arena(pose, bearing_deg, length_mm):
    """Shorten a leg so it cannot end outside the arena. Returns mm."""
    b = math.radians(bearing_deg)
    cx, sy = math.cos(b), math.sin(b)
    lo, hi = ARENA_EDGE_KEEP_MM, None
    best = length_mm
    for _ in range(40):
        x = pose[0] + best * cx
        y = pose[1] + best * sy
        if (ARENA_EDGE_KEEP_MM <= x <= ARENA_W - ARENA_EDGE_KEEP_MM
                and ARENA_EDGE_KEEP_MM <= y <= ARENA_H - ARENA_EDGE_KEEP_MM):
            break
        best *= 0.9
        if best < 60.0:
            best = 0.0
            break
    return best


def n_grid_of(n):
    return n.costmap if n.costmap is not None else n.grid(4.0)

MIN_LEG_MM = 150.0        # never turn for a leg shorter than this
# How far SIDEWAYS the detour must carry the body to pass an obstacle sitting
# on the direct line: the corridor half-width, plus the obstacle's own radius,
# plus margin. The leg follows from the geometry - lateral = leg * sin(turn) -
# so a long leg at a big angle buys no extra clearance, it just throws the
# rover across the arena and forces a huge turn back.
DETOUR_LATERAL_MM = 250.0
DETOUR_MIN_LEG_MM = 260.0
DOCK_HANDOVER_MM = 520.0  # inside this, stop planning and let the dock finish


def line_to_target_clear(n, pose, target):
    """Both witnesses must agree before committing to drive straight in.

    The COSTMAP knows things the scanner cannot currently see - it remembers -
    and it knows the arena boundary, which is floor tape and invisible to the
    LiDAR. The LIDAR knows what is actually there right now. Trusting either
    alone has already cost a run on this rover.
    """
    reasons = []
    g = n.costmap
    if g is not None:
        a = arena_to_map(pose[0], pose[1])
        b = arena_to_map(target[0], target[1])
        # CORRIDOR_HALF_MM, not the centre line. The body is 115mm
        # half-width but the footprint's inscribed radius is only 80mm, so a
        # centre-line test under-measures it by 35mm a side - it accepted a
        # shortcut with 13mm of real clearance on 2026-08-26.
        if not g.line_clear(a, b, CORRIDOR_HALF_MM / 1000.0):
            reasons.append("costmap says the straight line is blocked")
    else:
        reasons.append("no costmap to check against")

    s = n.scan
    if s is not None:
        want = R.bearing_deg((pose[0], pose[1]), target)
        # the corridor is measured in the SCANNER's frame, so the target
        # bearing has to be expressed relative to where the rover points
        rel = R.ang_diff_deg(want, pose[2])
        d = math.hypot(target[0] - pose[0], target[1] - pose[1])
        blocked = R.corridor_clear_mm(
            s.ranges, s.angle_min, s.angle_increment, s.range_max,
            rel, CORRIDOR_HALF_MM, max(0.0, d - CLEAR_MARGIN_MM))
        if blocked is not None:
            reasons.append("LiDAR sees something at %.0fmm in the corridor"
                           % blocked)
    else:
        reasons.append("no scan")
    return (not reasons), reasons


def go_to(n, target, label, planner="ThetaStar", dock=True, legs_out=None):
    """Drive to `target` (arena mm). Returns True if it arrived.

    Every leg actually driven is appended to legs_out as (bearing, mm) so the
    return can REVERSE back along the same path instead of turning round.
    """
    last_resort = False
    for leg in range(1, MAX_LEGS + 1):
        pose = n.here()
        if pose is None:
            print("  lost the pose - stopping")
            return False
        d = math.hypot(target[0] - pose[0], target[1] - pose[1])
        print("")
        print("-- leg %d: at arena (%.0f, %.0f) heading %+.1f, %s is %.0fmm "
              "away" % (leg, pose[0], pose[1], pose[2], label, d))

        clear, why = line_to_target_clear(n, pose, target)
        # BEING CLOSE IS NOT A REASON TO DRIVE AT SOMETHING. An earlier version
        # took this branch whenever the target was inside DOCK_HANDOVER_MM even
        # when the line was known to be blocked, on the theory that the guard
        # would sort it out. On 2026-08-26 the return leg did exactly that from
        # 395mm, met something at 169mm, stopped dead and abandoned the
        # mission. The shortcut is now a LAST RESORT only - taken when the
        # planner has already failed to find anything better.
        if clear or (last_resort and d <= DOCK_HANDOVER_MM):
            if clear:
                print("  the straight line to %s is clear" % label)
            else:
                print("  no plan available and %s is only %.0fmm away - "
                      "trying the direct approach as a last resort (%s)"
                      % (label, d, "; ".join(why)))
            brg = R.bearing_deg((pose[0], pose[1]), target)
            # tighter than the detour turns: this is the one the operator
            # said must not overshoot, and it decides where the dock ends up.
            ok, _ = n.turn_to(brg, "Turn (look at %s)" % label, tol=2.0)
            if not ok:
                print("  could not square up on %s" % label)
                return False
            pose = n.here()
            d = math.hypot(target[0] - pose[0], target[1] - pose[1])
            # THE FINAL APPROACH IS A GUARDED DRIVE, NOT A LIDAR DOCK.
            #
            # A LiDAR dock needs a target the LiDAR can see, and this one
            # cannot see the zone: the scanner sits 110mm up and looks straight
            # over it - measured, nothing is detected anywhere near M2, and
            # m2_mission documents the same thing. So there is nothing to home
            # on, and lidar_dock.dock() homed on the only thing there WAS.
            #
            # Measured 2026-08-26: approaching M2 from 596mm, the obstacle lay
            # at 400mm range and 29 degrees off the nose - inside the dock's
            # +-30 degree CONE, which at that range is 400mm wide. Its target
            # test (is this return no nearer than distance-to-target minus
            # 220mm?) gave 400 >= 376, so it classified the obstacle as the
            # zone, crawled up to it and stopped 330mm short. Twice.
            #
            # drive() is the right primitive: distance from the wheels, and a
            # RECTANGULAR corridor of the body's own width as the guard, so
            # something 29 degrees off the nose is correctly ignored rather
            # than mistaken for a destination. It is also the primitive that
            # actually tracks - Move 1 logged 482mm of ticks against 473mm of
            # arena travel, while the crawl logged 418mm against 51mm, because
            # duty 18 is below this chassis's ~33 duty floor and the odometry
            # stops advancing while the wheels still turn.
            d = min(d, clamp_to_arena(pose, R.bearing_deg(
                (pose[0], pose[1]), target), d))
            ok, moved, reason = n.drive(d, "Approach %s" % label)
            if legs_out is not None and moved > 40.0:
                legs_out.append((brg, moved))
            fin = n.here()
            err = math.hypot(target[0] - fin[0], target[1] - fin[1])
            print("  %s %s (%s), moved %.0fmm, now arena (%.0f, %.0f) "
                  "-> %.0fmm from %s"
                  % ("approach" if dock else "move", "OK" if ok else "FAILED",
                     reason, moved, fin[0], fin[1], err, label))
            if ok:
                return True
            # A leg that stopped on an obstacle is not a failed mission, it is
            # new information. Go round again and let the planner use it.
            if "obstacle" in reason and leg < MAX_LEGS:
                print("  stopped on something; re-planning rather than "
                      "giving up")
                last_resort = False
                n.clear_costmaps()
                continue
            return False

        print("  not clear: %s" % "; ".join(why))
        n.clear_costmaps()
        path = n.plan((pose[0], pose[1]), target, planner)
        if not path:
            if d <= DOCK_HANDOVER_MM and not last_resort:
                print("  no plan, but %s is close - retrying as a last resort"
                      % label)
                last_resort = True
                continue
            print("  no plan - stopping")
            return False
        short = R.shortcut_path(path, n.grid(),
                                CORRIDOR_HALF_MM / 1000.0)
        wps = [map_to_arena(x, y) for x, y in short]
        print("  A* %d poses -> %d corners after string-pulling"
              % (len(path), len(wps)))

        nxt = None
        for w in wps[1:]:
            if math.hypot(w[0] - pose[0], w[1] - pose[1]) >= MIN_LEG_MM:
                nxt = w
                break
        if nxt is None:
            nxt = wps[-1]
        seg = math.hypot(nxt[0] - pose[0], nxt[1] - pose[1])
        brg = R.bearing_deg((pose[0], pose[1]), nxt)
        print("  planner corner: arena (%.0f, %.0f), %.0fmm at bearing %+.1f "
              "(turn %+.1f)"
              % (nxt[0], nxt[1], seg, brg, R.ang_diff_deg(brg, pose[2])))

        # THE FIRST TURN MUST BE A REAL DETOUR - more than 32 degrees.
        # The planner returns the tautest legal line, which here was a 9 degree
        # lean holding ~200mm of clearance for 700mm of travel alongside the
        # obstacle. Legal, but far too close on a rover whose heading is only
        # good to a couple of degrees, and a turn this chassis cannot make
        # cleanly anyway.
        # ONLY ON THE FIRST LEG. The operator's requirement is that the
        # opening detour be a real turn, not a lean past the obstacle. Applying
        # it to every re-plan is different and harmful: on 2026-08-26 the
        # return leg was boxed into a corner where no heading beyond 32 degrees
        # was clear, so the rule refused to drive at all and stranded the rover
        # 868mm from home. Later legs are corrections, and a correction is
        # allowed to be small.
        if leg == 1 and abs(R.ang_diff_deg(brg, pose[2])) < MIN_FIRST_TURN_DEG:
            g = n_grid_of(n)
            ob_arena_brg = None
            if n.scan is not None:
                ob = R.obstacle_bearing_mm(
                    n.scan.ranges, n.scan.angle_min, n.scan.angle_increment,
                    n.scan.range_max)
                if ob:
                    ob_arena_brg = pose[2] + ob[0]

            def clear(c):
                if g is None:
                    return False
                return g.line_clear(arena_to_map(pose[0], pose[1]),
                                    arena_to_map(c[0], c[1]),
                                    CORRIDOR_HALF_MM / 1000.0)

            wnxt, wbrg, extra = R.widen_turn(
                pose, nxt, MIN_FIRST_TURN_DEG, clear, ob_arena_brg)
            if wnxt is None:
                print("  REFUSING TO DRIVE: no heading at or beyond %.0f "
                      "degrees is clear, and the operator requires the first "
                      "turn to be a real detour. Nothing has moved."
                      % MIN_FIRST_TURN_DEG)
                return False
            nxt, brg = wnxt, wbrg
            seg = math.hypot(nxt[0] - pose[0], nxt[1] - pose[1])
            # SIZE THE LEG BY WHAT IT MUST CLEAR, not by the corner the planner
            # picked for a much gentler turn. Inheriting that length and
            # swinging it round to 45 degrees sent the rover 444mm sideways to
            # clear a ~100mm offset, and made turn 2 an 80 degree crank.
            t = abs(math.sin(math.radians(R.ang_diff_deg(brg, pose[2]))))
            if t > 0.05:
                want = max(DETOUR_MIN_LEG_MM, DETOUR_LATERAL_MM / t)
                if want < seg:
                    print("  leg shortened %.0f -> %.0fmm: %.0fmm of lateral "
                          "clearance is all this detour needs"
                          % (seg, want, DETOUR_LATERAL_MM))
                    seg = want
                    nxt = (pose[0] + seg * math.cos(math.radians(brg)),
                           pose[1] + seg * math.sin(math.radians(brg)))
            print("  widened to a real detour: arena (%.0f, %.0f), %.0fmm at "
                  "bearing %+.1f (turn %+.1f, %.0f deg past the minimum)"
                  % (nxt[0], nxt[1], seg, brg,
                     R.ang_diff_deg(brg, pose[2]), extra))

        capped = clamp_to_arena(pose, brg, seg)
        if capped < seg - 1.0:
            print("  leg shortened %.0f -> %.0fmm so it ends inside the arena"
                  % (seg, capped))
            seg = capped
        if seg <= 0.0:
            print("  every length on this bearing ends outside the arena")
            return False
        ok, _ = n.turn_to(brg, "Turn %d" % leg)
        if not ok:
            return False
        ok, moved, reason = n.drive(seg, "Move %d" % leg,
                                    stop_when_clear_of=True)
        if legs_out is not None and moved > 40.0:
            legs_out.append((brg, moved))
        if not ok and "obstacle" in reason:
            print("  the leg stopped early on an obstacle; re-planning")
        elif not ok:
            print("  leg failed: %s" % reason)
            return False
    print("  gave up after %d legs" % MAX_LEGS)
    return False



def retrace(n, legs):
    """Go home BACKWARDS, along the path that was just driven.

    OPERATOR REQUIREMENT: "2 STRONG turns, 2 movement, and REVERSE/BACKWARDS
    going back."

    It is also the right thing mechanically. Turning round to drive home
    forwards costs a ~180 degree turn taken in the tightest corner of the
    arena, and this chassis ARCS - a half turn translates the body a couple of
    hundred millimetres, which is how it ended up outside the arena on an
    earlier run. Reversing needs NO large turn at all: the rover is already
    pointing along the last leg, so it simply backs down it.

    Each leg is reversed in the order it was driven, backwards. Between legs
    the rover squares onto the previous leg's heading, which is a small turn,
    not a reversal. The LiDAR watches the REAR corridor throughout - the
    scanner is 360 degrees, so backing up blind was never necessary.
    """
    if not legs:
        print("  no outbound legs recorded - nothing to retrace")
        return False
    print("  retracing %d leg(s) in reverse, backwards" % len(legs))
    ok_all = True
    for i, (bearing, dist) in enumerate(reversed(legs), 1):
        pose = n.here()
        if pose is None:
            return False
        err = R.ang_diff_deg(bearing, pose[2])
        print("")
        print("  -- retrace %d/%d: reverse %.0fmm along bearing %+.1f"
              % (i, len(legs), dist, bearing))
        if abs(err) > TURN_TOL_DEG:
            okt, _ = n.turn_to(bearing, "square up to retrace leg %d" % i)
            if not okt:
                print("     could not square up; stopping the retrace")
                return False
        # a reverse leg has no more business ending outside the arena than a
        # forward one. The retrace ran out to y = -259 on 2026-08-26.
        capped = clamp_to_arena(pose, bearing + 180.0, dist)
        if capped < dist - 1.0:
            print("     shortened %.0f -> %.0fmm to stay inside the arena"
                  % (dist, capped))
            dist = capped
        if dist <= 0.0:
            print("     no reverse length stays inside the arena")
            return False
        if not n.back_out(dist):
            print("     the reverse leg did not complete")
            ok_all = False
            break
    return ok_all


def spray(ms=3000):
    """waterd owns the ESP32-S3 serial port. Never open it directly."""
    try:
        print("  spray: %dms" % ms)
        r = _waterd("/spray?ms=%d" % ms, method="POST")
        print("  waterd: %s" % json.dumps(r)[:200])
        time.sleep(ms / 1000.0 + 1.0)
        print("  water status: %s" % json.dumps(_waterd("/status"))[:200])
        return True
    except Exception as e:
        print("  spray FAILED: %s" % e)
        return False


class _Tee(object):
    """Everything printed also goes to a file. Unbuffered, so a killed run
    still leaves its log. An entire run's record was lost to a /dev/null
    redirect once; once was enough."""

    def __init__(self, path):
        self.f = io.open(path, "w", encoding="utf-8")
        self.out = sys.stdout

    def write(self, d):
        self.out.write(d)
        try:
            self.f.write(d)
            self.f.flush()
        except Exception:
            pass

    def flush(self):
        self.out.flush()
        try:
            self.f.flush()
        except Exception:
            pass


def _start_log():
    d = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")
    try:
        os.makedirs(d)
    except OSError:
        pass
    n = 1
    while os.path.exists(os.path.join(d, "run-%03d.log" % n)):
        n += 1
    p = os.path.join(d, "run-%03d.log" % n)
    sys.stdout = _Tee(p)
    print("logging this run to %s" % p)
    return p


def main():
    _start_log()
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", action="store_true", help="actually drive")
    ap.add_argument("--plan", action="store_true", help="plan, do not move")
    ap.add_argument("--planner", default="ThetaStar",
                    help="ThetaStar (any-angle, default) or GridBased")
    ap.add_argument("--no-spray", action="store_true")
    ap.add_argument("--no-return", action="store_true",
                    help="stop at the zone, do not drive home")
    ap.add_argument("--target", default="M2", help="M2 or HOME")
    a = ap.parse_args()
    target = M2 if a.target.upper() == "M2" else HOME

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n = Route()
    n.pump(1.5)
    rc = 1
    try:
        if not preflight(n):
            print("")
            print("PRE-FLIGHT FAILED - not moving.")
            return 1
        print("")
        print("PRE-FLIGHT OK")
        if not (a.plan or a.run):
            print("(pre-flight only. --plan to plan, --run to drive.)")
            return 0

        pose = n.here()
        print("")
        print("PLAN")
        n.clear_costmaps()
        path = n.plan((pose[0], pose[1]), target, a.planner)
        if not path:
            return 1
        g = n.grid()
        if g is None:
            print("  WARNING: no costmap arrived, so shortcuts cannot be "
                  "verified; using the raw A* path as-is")
        short = R.shortcut_path(path, g, CORRIDOR_HALF_MM / 1000.0)
        wps = [map_to_arena(x, y) for x, y in short]
        print("  A* returned %d poses -> %d corners after string-pulling"
              % (len(path), len(wps)))
        for i, (turn, move, xy) in enumerate(
                R.turns_in([(x / 1000.0, y / 1000.0) for x, y in wps],
                           pose[2]), 1):
            print("  Turn %d %+7.1f deg   Move %d %6.0fmm  -> arena (%.0f, %.0f)"
                  % (i, turn, i, move * 1000.0,
                     xy[0] * 1000.0, xy[1] * 1000.0))
        if not a.run:
            print("")
            print("(--plan only, nothing moved.)")
            return 0

        print("")
        print("DRIVE")
        if not n.arm(True):
            print("  could not arm")
            return 1

        legs = []
        if not go_to(n, target, a.target.upper(), a.planner, dock=True,
                     legs_out=legs):
            print("")
            print("OUTBOUND FAILED")
            return 1
        print("")
        print("ARRIVED at %s" % a.target.upper())

        if not a.no_spray:
            print("")
            print("SPRAY")
            spray()

        if not a.no_return:
            print("")
            print("RETURN - reversing back along the outbound path")
            retraced = retrace(n, legs)
            if not retraced:
                # only if the retrace could not finish: fall back to planning
                print("")
                print("  retrace incomplete - planning the rest of the way")
                go_to(n, HOME, "HOME", a.planner, dock=False)

            # FACE FORWARDS. The rover arrives home pointing back down the last
            # leg, because it reversed along it. Square it onto the start-box
            # heading so it is ready to run again, and so the next re-anchor
            # does not bake a crooked frame into the whole arena.
            # TOP UP THE REVERSE. The operator's one request on the run
            # that worked: "make it move back more on that last movement
            # backwards home".
            pose = n.here()
            if pose is not None:
                d = math.hypot(pose[0] - HOME[0], pose[1] - HOME[1])
                brg = R.bearing_deg((pose[0], pose[1]), HOME)
                behind = abs(abs(R.ang_diff_deg(brg, pose[2])) - 180.0)
                print("")
                print("  HOME is %.0fmm away, %.0f deg off straight back"
                      % (d, behind))
                if d < HOME_TOPUP_MIN_MM:
                    print("  close enough - no top-up needed")
                elif d > HOME_TOPUP_MAX_MM:
                    print("  %.0fmm is further than a top-up should ever "
                          "close (%.0fmm). Something went wrong earlier in "
                          "the run; not papering over it here."
                          % (d, HOME_TOPUP_MAX_MM))
                else:
                    # SQUARE UP SO HOME IS BEHIND, THEN REVERSE INTO IT.
                    # The last retrace leg gets trimmed by clamp_to_arena, so
                    # the rover stops short ALONG its bearing while whatever
                    # lateral error the outbound accumulated is still there -
                    # a residual at an angle, not one straight back. Widening
                    # the tolerance would only reverse in an increasingly
                    # wrong direction; turning first lands on HOME from any
                    # angle, and the rover still never drives forward here.
                    if behind > TURN_TOL_DEG:
                        away = R.ang_diff_deg(brg + 180.0, 0.0)
                        print("  HOME is %.0f deg off straight back - turning "
                              "to put it directly behind, then reversing"
                              % behind)
                        okt, _ = n.turn_to(away, "point away from HOME",
                                           tol=2.0)
                        if not okt:
                            print("  could not square up; leaving it")
                            extra = 0.0
                        else:
                            pose = n.here()
                            d = math.hypot(pose[0] - HOME[0],
                                           pose[1] - HOME[1]) if pose else d
                            extra = min(d, HOME_TOPUP_MAX_MM)
                    else:
                        extra = min(d, HOME_TOPUP_MAX_MM)
                    if extra > HOME_TOPUP_MIN_MM:
                        print("  reversing the remaining %.0fmm" % extra)
                        n.back_out(extra)
                    fin = n.here()
                    if fin:
                        print("  now %.0fmm from HOME"
                              % math.hypot(fin[0] - HOME[0],
                                           fin[1] - HOME[1]))

            print("")
            print("  squaring up to face forwards")
            n.turn_to(HOME_HEADING_DEG, "face forwards", tol=2.0)
            fin = n.here()
            print("")
            print("finished at arena (%.0f, %.0f), %.0fmm from HOME"
                  % (fin[0], fin[1],
                     math.hypot(fin[0] - HOME[0], fin[1] - HOME[1])))
        rc = 0
    finally:
        try:
            n.stop()
            n.arm(False)
        except Exception:
            pass
        try:
            n.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass
    return rc


if __name__ == "__main__":
    signal.signal(signal.SIGINT, lambda *_: sys.exit(130))
    sys.exit(main())
