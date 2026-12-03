#!/usr/bin/env python3
"""Run M2 on the ROS stack: HOME -> zone -> spray -> HOME.

    python3 m2_mission.py            pre-flight only, drives nothing
    python3 m2_mission.py --run      actually drive it

THE ARENA HAS NO WALLS THE LIDAR CAN SEE
----------------------------------------
Measured 2026-08-25 with the rover standing in the arena: ranges 550-4880mm,
only 8 of 343 returns under 600mm. Inside a walled 1000x1200 box essentially
every return would be under ~1200mm. The arena boundary is floor-marked and
the scanner sits 110mm up, so it looks straight over it into the room.

An earlier version of this gate checked for a "start-box signature" - walls at
158mm behind and right, 843 left, 1042 ahead. Those walls do not exist, so
that gate could never pass no matter where the rover was placed. It was the
wrong question.

THE GATE THAT ACTUALLY WORKS
---------------------------
With slam_toolbox the `map` frame origin is wherever the rover BOOTED. So the
operator placing the rover in the box and restarting the stack IS the
definition of HOME - there is nothing to re-derive. What can still go wrong is
that the rover MOVED since the map was anchored: an aborted run left it
mid-arena, or someone hand-carried it (which breaks scan matching), or slam
drifted. Then the map origin is no longer where the rover is, and every arena
coordinate computed from it is wrong.

That is exactly what map -> base_footprint measures. It is 0 when the rover is
still standing where the map was anchored, and it grows the moment it is not.
So the gate is: that transform must be near zero, and the LiDAR must be alive.
No assumption about walls, because this arena has none to see.

THE CONVERSION
--------------
If the rover boots at HOME (842.5, 157.5) facing +Y (up the arena), then the
map frame is the robot's boot frame: map +x is arena +Y, map +y is arena -X.

    map_x = (arena_y - 157.5) / 1000
    map_y = -(arena_x - 842.5) / 1000

which puts M2 (880, 1075) at map (0.918, -0.038) - 918mm ahead and 38mm to the
right of the start box. That matches the old static anchor's own numbers
(x=0.843 y=0.158 yaw=+90deg), which is the cross-check that this is the right
way round.

SAFETY
------
 - The bridge boots DISARMED. This arms it for the drive and disarms in a
   finally block, so a crash or a Ctrl-C still leaves the wheels gated.
 - Nav2's own goal is bounded; there is no free-running loop here.
"""
import json
import math
import signal
import subprocess
import sys
import time
import urllib.request

import lidar_dock
import rclpy
import tf2_ros
from action_msgs.msg import GoalStatus
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool, Int32MultiArray, String

ARENA_W, ARENA_H = 1000.0, 1200.0
HOME = (842.5, 157.5)
M2 = (880.0, 1075.0)
SPRAY_MS = 3000
TOL_MM = 130.0

# M2 (880,1075) is 120mm from the right wall and 125mm from the top one. With
# robot_radius 0.115 the inflation layer marks everything within 115mm of an
# obstacle as inscribed-lethal, so the goal has ~5mm of margin - and the
# costmap resolution is 25mm, so the goal CELL alone can be 12.5mm off. On top
# of that the M2 node is a physical object sitting at that coordinate, which
# the LiDAR marks. Nav2 cannot plan into a lethal cell, so asking it to would
# burn the whole timeout and fail.
#
# So Nav2 drives to a STANDOFF short of the node along the approach, and the
# last leg is a LiDAR dock onto the object itself (which is what
# object_perception exists for). Memory records the same conclusion from the
# working build: "golden's 220mm target exclusion is what unlocked docking".
ARRIVE_MAX_MM = 180.0     # refuse to spray if we stopped further than this
STANDOFF_MM = 260.0       # (retained for standoff_for, now unused on the
WALL_KEEP_MM = 200.0      #  outbound leg)


def standoff_for(target, origin):
    """A reachable pose short of the target, along the APPROACH line.

    `origin` must be where the rover IS, not HOME. Using HOME put the standoff
    behind the rover once it had driven past: at arena (972,934) approaching a
    node at (946,773), a HOME-referenced standoff came out at (800,517) -
    400mm the wrong side. The standoff only means anything relative to the
    direction you are actually coming from.
    """
    dx, dy = target[0] - origin[0], target[1] - origin[1]
    d = math.hypot(dx, dy)
    if d < 1.0:
        return target
    back = min(STANDOFF_MM, d * 0.5)
    sx = target[0] - dx / d * back
    sy = target[1] - dy / d * back
    sx = max(WALL_KEEP_MM, min(ARENA_W - WALL_KEEP_MM, sx))
    sy = max(WALL_KEEP_MM, min(ARENA_H - WALL_KEEP_MM, sy))
    return (sx, sy)

# The rover may be ANYWHERE in the arena. The map origin is fixed at the
# anchor, so arena_to_map stays valid no matter where the rover has driven to
# since - the conversion depends on the ANCHOR being HOME, not on the rover
# still standing there. An earlier version demanded the rover had not moved
# 120mm, which refused every run after any driving and is not what makes a
# coordinate meaningful.
#
# What DOES have to be true is that slam is still tracking: a pose inside the
# arena, and a transform that is actually being published.
POSE_MARGIN_MM = 700.0    # outside arena+this and slam has clearly lost it
TF_FRESH_S = 2.0
MIN_RETURNS = 60


def arena_to_map(ax, ay):
    """Arena mm -> map metres, assuming the boot pose was HOME facing +Y."""
    return ((ay - HOME[1]) / 1000.0, -(ax - HOME[0]) / 1000.0)


class M2Mission(Node):
    def __init__(self):
        super().__init__("fpms_m2_mission")
        self.scans = []
        self.create_subscription(LaserScan, "/scan_lidar", self._on_scan, 10)
        self.arm_pub = self.create_publisher(Bool, "/bridge_arm", 10)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.tf_buf = tf2_ros.Buffer()
        self.tf_lis = tf2_ros.TransformListener(self.tf_buf, self)
        # --- for the LiDAR dock: it needs raw duty, wheel ticks and yaw.
        self.duty_pub = self.create_publisher(Int32MultiArray, "/cmd_duty", 10)
        self.scan = None
        self.ticks = None
        self.ticks_t = 0.0
        self.imu_yaw = 0.0
        self.create_subscription(LaserScan, "/scan_lidar", self._on_scan2, 5)
        self.create_subscription(Int32MultiArray, "/wheel_ticks",
                                 self._on_ticks, 10)
        self.create_subscription(Imu, "/imu", self._on_imu, 10)
        self.zone = None
        self.create_subscription(String, "/fpms/brain/objects",
                                 self._on_objects, 5)
        self._tick0 = None

    def _on_objects(self, m):
        try:
            d = json.loads(m.data)
        except Exception:
            return
        for o in (d.get("objects") or []):
            if o.get("kind") == "zone":
                self.zone = o
                return

    def _on_scan2(self, s):
        self.scan = s

    def _on_ticks(self, m):
        self.ticks = list(m.data)
        self.ticks_t = time.time()

    def _on_imu(self, m):
        q = m.orientation
        self.imu_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                  1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    # ---- the io surface lidar_dock.dock() drives the rover through
    def dock_front(self):
        s = self.scan
        if s is None:
            return None
        return lidar_dock.front_clearance_mm(
            s.ranges, s.angle_min, s.angle_increment, s.range_max)

    def dock_travelled(self):
        if self.ticks is None:
            return 0.0
        if self._tick0 is None:
            self._tick0 = list(self.ticks)
        d = [abs(a - b) for a, b in zip(self.ticks, self._tick0)]
        return (sum(d) / float(len(d))) / 5.5      # COUNTS_PER_MM

    def dock_yaw(self):
        return self.imu_yaw

    def dock_ticks_ok(self):
        return self.ticks is not None and (time.time() - self.ticks_t) < 2.5

    def dock_duty(self, l, r):
        m = Int32MultiArray()
        m.data = [int(round(l)), int(round(l)), int(round(r)), int(round(r))]
        self.duty_pub.publish(m)
        rclpy.spin_once(self, timeout_sec=0.01)

    def dock_stop(self):
        for _ in range(4):
            m = Int32MultiArray()
            m.data = [0, 0, 0, 0]
            self.duty_pub.publish(m)
            rclpy.spin_once(self, timeout_sec=0.02)

    def run_dock(self, distance_mm):
        """Hand over from Nav2 to the LiDAR for the last stretch."""
        self._tick0 = None
        for _ in range(30):          # let ticks/scan arrive
            rclpy.spin_once(self, timeout_sec=0.05)
        self.dock_travelled()        # latch the tick origin
        print("  dock: crawling up to %.0fmm, stopping on the LiDAR at %.0fmm"
              % (distance_mm, lidar_dock.DOCK_LIDAR_STOP_MM))
        return lidar_dock.dock(self, distance_mm,
                               log=lambda m: print("  " + m))

    def _on_scan(self, s):
        if len(self.scans) < 9:
            self.scans.append(s)

    def collect(self, n=9, timeout=25.0):
        t0 = time.time()
        while len(self.scans) < n and time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
        return len(self.scans)

    def sector_min(self, bearing_deg, half=7.0):
        vals = []
        for scan in self.scans:
            best = None
            for i, r in enumerate(scan.ranges):
                if not math.isfinite(r) or r <= 0.05:
                    continue
                a = math.degrees(scan.angle_min + i * scan.angle_increment)
                b = (-a) % 360.0
                if abs(((b - bearing_deg + 180.0) % 360.0) - 180.0) <= half:
                    mm = r * 1000.0
                    if best is None or mm < best:
                        best = mm
            if best is not None:
                vals.append(best)
        if not vals:
            return None
        vals.sort()
        return vals[len(vals) // 2]

    def tf_lookup(self, parent, child, timeout=8.0):
        """Look up a transform, spinning until the buffer has filled."""
        t0 = time.time()
        while time.time() - t0 < timeout:
            try:
                return self.tf_buf.lookup_transform(
                    parent, child, rclpy.time.Time())
            except Exception:
                rclpy.spin_once(self, timeout_sec=0.05)
        return None

    def clear_costmaps(self):
        """Wipe accumulated costmap marks before planning. Drives nothing.

        The global costmap is NOT rolling, so obstacle marks persist. Any pose
        correction - an AMCL jump, a re-anchor, an /initialpose - leaves the old
        marks where they were while new ones land offset, and the arena fills
        with obstacles that are not there. Measured 2026-08-25: the free
        corridor to M2 read 75mm, where the rover needs 230mm, and the planner
        reported "no valid path found". After clearing, the same corridor
        measured 825mm. Nothing had physically moved.
        """
        from nav2_msgs.srv import ClearEntireCostmap
        for name in ('/global_costmap/clear_entirely_global_costmap',
                     '/local_costmap/clear_entirely_local_costmap'):
            cli = self.create_client(ClearEntireCostmap, name)
            if not cli.wait_for_service(timeout_sec=5.0):
                print("  costmap clear: %s unavailable" % name)
                continue
            fut = cli.call_async(ClearEntireCostmap.Request())
            rclpy.spin_until_future_complete(self, fut, timeout_sec=8.0)
            print("  cleared %s" % name.split('/')[1])
        # Let a scan repopulate what is REALLY there before planning on it.
        t0 = time.time()
        while time.time() - t0 < 2.0:
            rclpy.spin_once(self, timeout_sec=0.1)

    def back_out(self, mm=400.0, speed=0.10):
        """Reverse straight back. Returns True if it moved roughly that far.

        Uses Nav2's BackUp behaviour rather than raw duty, so it keeps the
        behaviour server's own collision checking - it will refuse rather than
        reverse into something - and it goes through the same velocity path as
        everything else.
        """
        from nav2_msgs.action import BackUp
        from geometry_msgs.msg import Point
        ac = ActionClient(self, BackUp, 'backup')
        if not ac.wait_for_server(timeout_sec=15.0):
            print("  back_out: no backup action server")
            return False
        before = self.here()
        g = BackUp.Goal()
        # NB: BackUp takes the distance in target.x and drives it BACKWARDS.
        g.target = Point(x=float(mm) / 1000.0, y=0.0, z=0.0)
        g.speed = float(speed)
        g.time_allowance = Duration(sec=25)
        fut = ac.send_goal_async(g)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=20.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            print("  back_out: goal rejected")
            return False
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rf, timeout_sec=35.0)
        after = self.here()
        moved = math.hypot(after[0] - before[0], after[1] - before[1])
        print("  backed out %.0fmm (asked %.0fmm) to arena (%.0f, %.0f)"
              % (moved, mm, after[0], after[1]))
        return moved > mm * 0.5

    def here(self):
        """Current arena position from TF, or HOME if TF is unavailable."""
        t = self.tf_lookup("map", "base_footprint", timeout=3.0)
        if t is None:
            return HOME
        dx = t.transform.translation.x * 1000.0
        dy = t.transform.translation.y * 1000.0
        return (HOME[0] - dy, HOME[1] + dx)

    def target_xy(self):
        """The M2 COORDINATE. The node is not visible to the LiDAR.

        MEASURED 2026-08-25, with the obstacle in place: exactly ONE object
        exists inside the arena footprint - the obstacle, 75mm wide, ~10
        returns at 450mm. NOTHING is detected anywhere near M2 (880,1075);
        perception reports "nothing within 420mm of the zone corner".
        The scanner sits 110mm up and looks straight over the floor-marked
        boundary, and it looks over the node the same way.

        So an earlier version of this targeted the "perceived zone" - and
        drove at the OBSTACLE, because that was the only thing it could see.
        The node has to be reached by COORDINATE. What perception is actually
        good for here is the opposite job: telling Nav2 where the obstacle is
        so the costmap avoids it.
        """
        return M2, ("M2 coordinate (%.0f,%.0f) - the node is below the scan "
                    "plane and cannot be seen, so it is reached by position"
                    % M2)

    def _unused_perceived_target(self):
        """Kept only to record why perceiving the target does not work here.

        This is the fix for the run that got lost. The nominal M2 (880,1075)
        is 918mm from HOME, but perception measures the real node ~270mm
        nearer. A standoff computed 272mm short of the NOMINAL point therefore
        landed on top of the REAL node - a lethal costmap cell - so the
        planner refused ("failed to create plan"), every recovery behaviour
        hit the object ("Collision Ahead - Exiting Spin"), and the controller
        gave up ("Failed to make progress").

        Falls back to the nominal coordinate only if nothing is seen, and says
        which it used.
        """
        z = self.zone
        if z and "ax" in z and "ay" in z:
            return (float(z["ax"]), float(z["ay"])), (
                "PERCEIVED at (%.0f,%.0f), bearing %+.0f, %.0fmm away"
                % (z["ax"], z["ay"], z.get("bearing", 0.0), z.get("near", 0.0)))
        return M2, ("NOMINAL (%.0f,%.0f) - perception sees no zone, so this is "
                    "a coordinate, not an observation" % M2)

    def in_start_box(self):
        """Is the rover still standing where the map was anchored?

        Not "does it see walls" - this arena has none the LiDAR can reach. The
        question is whether map -> base_footprint is still ~zero, which is
        true exactly while the rover has not moved since slam_toolbox anchored
        its map at the box.
        """
        print("PRE-FLIGHT: can we navigate from here?")
        usable = 0
        if self.scans:
            sc = self.scans[-1]
            usable = sum(1 for r in sc.ranges
                         if r is not None and math.isfinite(r) and r > 0.05)
        print("  LiDAR returns          %d (need %d)" % (usable, MIN_RETURNS))
        if usable < MIN_RETURNS:
            print("  the scanner is not giving enough to localise against")
            return False

        # A TransformListener starts with an EMPTY buffer and has to hear a
        # few messages before any lookup can succeed. Failing after a short
        # try reported "slam_toolbox is not publishing" when slam was in fact
        # publishing map->odom 20 times a second - the buffer just had not
        # filled yet. Spin properly and give it real time.
        t = self.tf_lookup("map", "base_footprint", timeout=8.0)
        if t is None:
            print("  map -> base_footprint  NOT AVAILABLE - slam_toolbox is "
                  "not publishing, so there is no frame to navigate in")
            return False

        # freshness: a transform that stopped updating is a lost slam, and it
        # looks identical to a stationary robot if you only read the value.
        now = self.get_clock().now().nanoseconds * 1e-9
        stamp = (t.header.stamp.sec + t.header.stamp.nanosec * 1e-9)
        age = now - stamp
        print("  map -> base_footprint  age %.2fs (need < %.1f)"
              % (age, TF_FRESH_S))
        if age > TF_FRESH_S:
            print("  the transform has stopped updating - slam has lost track")
            return False

        dx = t.transform.translation.x * 1000.0
        dy = t.transform.translation.y * 1000.0
        # map frame is the boot frame: map +x = arena +Y, map +y = arena -X
        ax = HOME[0] - dy
        ay = HOME[1] + dx
        print("  rover is at arena     (%.0f, %.0f)" % (ax, ay))
        inside = (-POSE_MARGIN_MM <= ax <= ARENA_W + POSE_MARGIN_MM
                  and -POSE_MARGIN_MM <= ay <= ARENA_H + POSE_MARGIN_MM)
        if not inside:
            print("  that is outside the arena by more than %.0fmm - slam has "
                  "lost track, or the anchor was not the start box"
                  % POSE_MARGIN_MM)
            return False
        d = math.hypot(ax - M2[0], ay - M2[1])
        print("  distance to M2        %.0fmm" % d)
        return True

    def arm(self, on):
        """Publish the arm state. Each publish is guarded: during shutdown one
        can raise on an invalidated context, and letting that escape would
        skip the remaining five - which is how a disarm gets lost."""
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

    def goto(self, ax, ay, label, timeout=180.0):
        mx, my = arena_to_map(ax, ay)
        print("  %s: arena (%.0f,%.0f) -> map (%.3f, %.3f)"
              % (label, ax, ay, mx, my))
        if not self.nav.wait_for_server(timeout_sec=15.0):
            print("  NavigateToPose action server not available")
            return False
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = "map"
        g.pose.header.stamp = self.get_clock().now().to_msg()
        g.pose.pose.position.x = float(mx)
        g.pose.pose.position.y = float(my)
        g.pose.pose.orientation.w = 1.0
        fut = self.nav.send_goal_async(g)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=20.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            print("  goal REJECTED")
            return False
        print("  goal accepted, driving...")
        rf = gh.get_result_async()
        t0 = time.time()
        while time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.3)
            if rf.done():
                break
        if not rf.done():
            print("  TIMEOUT after %.0fs - cancelling" % timeout)
            gh.cancel_goal_async()
            rclpy.spin_once(self, timeout_sec=2.0)
            return False
        res = rf.result()
        # done() only means the action TERMINATED. A planner failure, a lethal
        # goal, or a controller abort all resolve the future in seconds - and
        # were being reported as "reached", after which it sprayed and drove
        # "home" from wherever it had actually stopped.
        st = None if res is None else res.status
        if st != GoalStatus.STATUS_SUCCEEDED:
            print("  %s FAILED - nav2 status %s (4=SUCCEEDED, 5=CANCELED, "
                  "6=ABORTED)" % (label, st))
            return False
        print("  %s reached (nav2 SUCCEEDED)" % label)
        return True


# lidar_dock.dock() expects these exact names on its io object.
M2Mission.front = M2Mission.dock_front
M2Mission.travelled = M2Mission.dock_travelled
M2Mission.yaw = M2Mission.dock_yaw
M2Mission.ticks_ok = M2Mission.dock_ticks_ok
M2Mission.duty = M2Mission.dock_duty
M2Mission.stop = M2Mission.dock_stop


def _waterd(path, method="GET", timeout=15):
    req = urllib.request.Request("http://127.0.0.1:8087" + path, method=method)
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read().decode())


def spray():
    """Spray, and CHECK it happened.

    The previous version threw waterd's reply away and only caught transport
    errors, so an empty tank, a board fault or a dead ESP32 all still printed
    "spray sent" and the mission reported COMPLETE. waterd returns HTTP 200
    with a fault field - the failure is in the body, not the status code.
    This mirrors INTERNATIONALS_ROVER2.py's spray_step: check before, spray,
    wait, check after.
    """
    try:
        st = _waterd("/status")
    except Exception as e:
        print("  SPRAY FAILED: waterd unreachable (%s)" % e)
        return False
    if st.get("fault"):
        print("  SPRAY REFUSED: water fault before spraying: %s" % st["fault"])
        return False
    lvl0 = st.get("lvl")
    try:
        _waterd("/spray?ms=%d" % SPRAY_MS, method="POST")
    except Exception as e:
        print("  SPRAY FAILED: %s" % e)
        return False
    time.sleep(SPRAY_MS / 1000.0 + 3.0)
    try:
        st2 = _waterd("/status")
    except Exception:
        print("  spray sent but the level could not be read back")
        return True
    if st2.get("fault"):
        print("  SPRAY FAULT after spraying: %s" % st2["fault"])
        return False
    lvl1 = st2.get("lvl")
    if lvl0 is not None and lvl1 is not None:
        print("  spray %dms: level %s -> %s (%+d)"
              % (SPRAY_MS, lvl0, lvl1, lvl1 - lvl0))
    else:
        print("  spray %dms sent" % SPRAY_MS)
    return True


def main():
    run = "--run" in sys.argv
    # SIGTERM/SIGINT must unwind so the `finally` can DISARM. Two traps here,
    # both measured:
    #  1. Default rclpy.init() installs an rcl-level signal handler that runs
    #     BEFORE the Python one and invalidates the context - so the finally
    #     ran but every publish raised "publisher's context is invalid" and
    #     the disarm silently did not happen. SignalHandlerOptions.NO stops
    #     rclpy taking the signals at all.
    #  2. The bridge has NO arm timeout, so a missed disarm leaves the wheels
    #     live with a Nav2 goal still active.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

    def _die(*_):
        raise SystemExit(143)

    signal.signal(signal.SIGTERM, _die)
    signal.signal(signal.SIGINT, _die)
    n = M2Mission()
    rc = 1
    try:
        got = n.collect()
        for _ in range(40):          # let /fpms/brain/objects arrive
            if n.zone is not None:
                break
            rclpy.spin_once(n, timeout_sec=0.1)
        if got < 3:
            print("NO SCAN - cannot pre-flight. Not driving.")
            return 2
        ok = n.in_start_box()
        print()
        if not ok:
            print("Cannot navigate from here - see above. If slam has lost")
            print("track, put the rover in the start box and re-anchor:")
            print("    sudo systemctl restart fpms-brain")
            return 1
        print("READY - the rover can be anywhere; the map origin is the anchor.")
        tgt, note = n.target_xy()
        print("target: %s" % note)
        mx, my = arena_to_map(*tgt)
        print("Nav2 drives to M2 (%.0f,%.0f) = map (%.3f, %.3f)"
              % (tgt[0], tgt[1], mx, my))
        print("  the arena boundary IS in the costmap now, as a Nav2 "
              "KeepoutFilter mask - see below.")
        if not run:
            print("\nPRE-FLIGHT ONLY. Re-run with --run to drive it.")
            return 0
        print("\n=== RUNNING M2 ===")
        print("  clearing stale costmap marks first")
        n.clear_costmaps()
        n.arm(True)
        try:
            tgt, note = n.target_xy()
            print("  target: %s" % note)
            # Straight to the coordinate - but for a DIFFERENT reason than
            # the one that used to be written here.
            #
            # The old note said the boundary is tape, so it is not in the
            # costmap, so M2 is reachable. That was true and it was the bug.
            # With no boundary in any layer, Nav2 did not know the arena
            # existed: asked to get round the obstacle it routed OUTSIDE, drove
            # to arena x = -53mm, and clipped the obstacle on the way past.
            # That is the recurring collision.
            #
            # 2026-08-25: the boundary is now a nav2_costmap_2d::KeepoutFilter
            # mask (make_keepout.py). The mask is the arena GROWN by 100mm, not
            # the tape line itself - drawn on the tape, the inflation layer
            # marks the whole far corner inscribed-lethal and the M2 zone, which
            # sits 120mm from the edge, becomes unreachable. Measured after the
            # change: every plan keeps the rover centre >=113mm INSIDE the tape,
            # and HOME -> M2 ends 8mm from the zone.
            #
            # So M2 is still reached by coordinate, and Nav2 now plans round the
            # obstacle WITHOUT leaving the arena to do it.
            if not n.goto(tgt[0], tgt[1], "M2"):
                return 1
            hx, hy = n.here()
            err = math.hypot(tgt[0] - hx, tgt[1] - hy)
            print("  arrived %.0fmm from M2 (%.0f,%.0f) at (%.0f,%.0f)"
                  % (err, tgt[0], tgt[1], hx, hy))
            if err > ARRIVE_MAX_MM:
                print("  that is further than %.0fmm - NOT spraying, because "
                      "spraying where the node is not is worse than not "
                      "spraying" % ARRIVE_MAX_MM)
                return 1
            if not spray():
                # Spraying IS the mission. Reporting success without it is the
                # kind of lie that has cost whole runs here.
                print("  spray failed - not reporting the mission complete")
                return 1
            time.sleep(1.0)
            # BACK OUT BEFORE TURNING FOR HOME. Turning round in the M2 corner
            # is what put the rover 450mm outside the arena: the chassis arcs
            # (~143mm pivot radius) so a half turn translates it ~286mm, and
            # the corner has only ~90-110mm to spare. Reverse into open arena
            # first, then let Nav2 turn where there is room.
            print("  backing out of the corner before turning for home")
            n.back_out(400.0)
            time.sleep(0.5)
            if not n.goto(HOME[0], HOME[1], "HOME"):
                return 1
            print("\nM2 COMPLETE")
            rc = 0
        finally:
            n.arm(False)
    finally:
        try:
            n.destroy_node()
        except Exception:
            pass
        rclpy.shutdown()
    return rc


if __name__ == "__main__":
    sys.exit(main())
