#!/usr/bin/env python3
"""Rover 2 arena pose - ANY ROOM (2026-10-26).

    python3 scripts/fpms_pose.py        (fpms-pose.service runs this)

Operator, 2026-10-26: "THE ROVER CANNOT LOCALISE ITS POSITION FROM THE ROOM!
MAKE IT SO IT CAN WORK AND NAVIGATE IN ANY TYPE OF ROOM! ... If it always
starts at home, it can do it using IMU, lidar, and encoders."

WHAT IT REPLACES. The old node matched >= 3 furniture-sized LiDAR clusters
against the ones recorded at HOME and took heading AND position from them. On
2026-10-26 (M1 + M2, recorded and replayed) it was 350 mm off when M2 stopped on
the way home - M2 reversed into the obstacle and the Cortex map drew the room
in the wrong place. A room without three such objects gave no fix at all.

HOW (fpms_pose_core.PoseCore - the same code the offline replay runs):
  * Boot and every RESET (/fpms/pose/reset "home"): the rover IS on HOME. It
    learns the room's shape from 2 s of still scans; pose_ok is False until then.
  * Heading = /odom yaw (gyro-integrated, fpms_odom_tf). On the 2026-10-26
    recording the scan agreed with it to a median 0.0 deg, worst 2.5 deg.
  * Travel = /odom distance along that heading; NOT while turning fast in place
    (dropping it was best on the recording).
  * The scan corrects POSITION every 0.5 s in a narrow search; keyframes grow
    the map with STATIC points only; a fix that would pull the pose further
    from wheels+gyro than drift can explain is refused.
  Replay of the 2026-10-26 runs: agrees with the position measured from the
  scan itself to ~17 mm where the old node was 350 mm off; range cut to 1.0 m
  (an empty hall) <= 96 mm; 6 people walking <= 18 mm; both at once ~ wheels.

Publishes (same names and fields as before, so M1, scurve, Cortex read it)
  /rover/arena_pose, /fpms/pose/arena  PoseStamped, frame "arena", METRES, 20 Hz
  /fpms/pose/status    String JSON: x_mm y_mm h_deg fix{ok,why} fix_age_s
                       world_landmarks (0) + the core's own status
  /fpms/pose/landmarks String JSON: {"landmarks": [], "home": {...}} - no
                       fixed landmarks any more (Cortex drew a fixed box from them)
Listens  /odom, /scan_lidar, /fpms/pose/reset ("home")
Publishes no motion.
"""
import json
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fpms_pose_core as C   # noqa: E402
import lidar_health          # noqa: E402

import rclpy                                          # noqa: E402
from rclpy.node import Node                           # noqa: E402
from rclpy.qos import qos_profile_sensor_data         # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from nav_msgs.msg import Odometry                     # noqa: E402
from sensor_msgs.msg import LaserScan                 # noqa: E402
from geometry_msgs.msg import PoseStamped             # noqa: E402
from std_msgs.msg import String                       # noqa: E402

PUB_HZ = 20.0
HOME_REF_PATH = os.path.expanduser("~/.fpms_home_ref.npy")   # the view FROM the HOME mark


def yaw_of(q):
    return math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))


class Pose(Node):
    def __init__(self):
        super().__init__("fpms_pose")
        ref = None
        try:
            import numpy as np
            ref = np.load(HOME_REF_PATH)
        except Exception:
            pass
        self.core = C.PoseCore(time.monotonic(), log=self.get_logger().warning, home_ref=ref)
        # 2026-12-02 step 2: the saved live map; the BOOT learn places itself in it (C._boot_place)
        self.core.room_ref = C.load_room_map()
        self.core.room_refs = [self.core.room_ref, C.load_room_map(C.ROOM_MAP_PREV)]
        self.core.boot_hint = C.load_last_pose() if self.core.room_ref is not None else None
        self.hint_last = None
        self.room_saved = {"n": -1, "t": 0.0, "visit": None, "map": None}
        self.create_timer(5.0, self._save_room)
        try:                                          # 2026-11-21: the HOME check uses M1, M3 and Rover 1 only
            import home_landmarks as HL
            self.core.home_lms = HL.load()
        except Exception:                             # noqa: BLE001
            self.core.home_lms = None
        self.save_home = False
        self.create_timer(0.5, self._save_home_when_learned)
        self.create_subscription(Odometry, "/odom", self._on_odom, 20)
        self.create_subscription(LaserScan, "/scan_lidar", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(String, "/fpms/pose/reset", self._on_reset, 5)
        self.p_pose = self.create_publisher(PoseStamped, "/rover/arena_pose", 10)
        self.p_pose2 = self.create_publisher(PoseStamped, "/fpms/pose/arena", 10)
        self.p_stat = self.create_publisher(String, "/fpms/pose/status", 10)
        self.p_lm = self.create_publisher(String, "/fpms/pose/landmarks", 5)
        self.create_timer(1.0 / PUB_HZ, self._publish)
        self.create_timer(0.5, self._status)
        self.create_timer(2.0, self._pub_world)
        self.get_logger().info("fpms_pose ANY-POSITION: learning the room from here, then placing it in the saved room "
                               "map (%s) - keep the rover still ~2 s" % ("%d points, saved %.0f min ago" % (
                                   len(self.core.room_ref["pts"]), (time.time() - self.core.room_ref["saved_at"]) / 60.0)
                                   if self.core.room_ref else "none yet"))

    # MONOTONIC time throughout: the rover boots with a stale clock and NTP steps
    # it forward - wall time would turn that step into "still for minutes".
    def _on_odom(self, m):
        p = m.pose.pose.position
        self.core.on_odom(time.monotonic(), p.x * 1000.0, p.y * 1000.0, yaw_of(m.pose.pose.orientation))

    def _on_scan(self, m):
        self.core.on_scan(time.monotonic(), C.scan_points(m.ranges, m.angle_min, m.angle_increment))
        # something ON the rover in front of the scanner? (the Cortex R2 page shows it)
        self.recent_scans = (getattr(self, "recent_scans", []) + [m])[-5:]

    def _on_reset(self, m):
        cmd = (m.data or "").strip().lower()
        if cmd == "home":
            self.core.reset(time.monotonic())
            self.get_logger().warning("pose reset to HOME - learning the room here (keep me still ~3 s)")
        elif cmd == "sethome":
            # a NEW HOME mark (a new room): forget the old view, learn here, save this view
            self.core.set_home_ref(None)
            self.core.home_lms = None                 # learned again from THIS view when the mark is saved
            self.core.reset(time.monotonic(), why="Set HOME here")
            self.save_home = True
            self.get_logger().warning("SET HOME HERE by operator - learning the room and saving this spot as the HOME mark")

    def _save_home_when_learned(self):
        # a new room (the view did not match the saved mark) saves its own mark by itself
        hc = getattr(self.core, "home_check", None) or {}
        if hc.get("new_room") and self.core.map is not None and self.core.seed_body is not None:
            hc["new_room"] = False
            self.save_home = True
        if self.save_home and self.core.map is not None and self.core.seed_body is not None:
            import numpy as np
            np.save(HOME_REF_PATH, self.core.seed_body)
            self.core.set_home_ref(self.core.seed_body)
            try:                                      # 2026-11-21: M1, M3 and Rover 1 as seen from the mark
                import home_landmarks as HL
                self.core.home_lms = HL.save(self.core.seed_body, log=self.get_logger().warning)
            except Exception as e:                    # noqa: BLE001
                self.get_logger().error("HOME landmarks NOT saved: %s" % e)
            self.save_home = False
            self.get_logger().warning("HOME mark saved (%d points) - every reset now checks it is on this spot"
                                      % len(self.core.seed_body))

    def _save_room(self):
        """2026-12-02: keep ~/.fpms_room_map.npz = the live map (arena mm) + where the rover has been, so the next boot
        can place itself from ANY position. Only while the pose is fixed; at most every 30 s once the map grows."""
        c, now = self.core, time.monotonic()
        if c.map is None or not c.pose_ok(now) or (c.last_score is not None and c.last_score < 0.6):
            return
        rs = self.room_saved
        if rs["map"] is not c.map:                       # a new learn (boot / reset): start the visited box afresh
            pr = getattr(c, "placed_ref", None)    # placed in a saved map: keep the area it covered (search box)
            ref = c.room_refs[pr] if (pr is not None and getattr(c, "room_refs", None)) else None
            rs.update(map=c.map, n=-1, visit=tuple(ref["visit"]) if ref else None)
        x, y = c.pose[0], c.pose[1]
        v = rs["visit"] or (x, y, x, y)
        rs["visit"] = (min(v[0], x), min(v[1], y), max(v[2], x), max(v[3], y))
        if c.map.n_pts != rs["n"] and (rs["n"] < 0 or now - rs["t"] >= 30.0):
            try:
                if rs["n"] < 0 and getattr(c, "placed_ref", None) != 0 and os.path.exists(C.ROOM_MAP_PATH):
                    os.replace(C.ROOM_MAP_PATH, C.ROOM_MAP_PREV)   # a new frame: keep the old map as the fallback
                    self.get_logger().warning("room map: a new frame (%s) - the old map is kept as %s"
                                              % ((getattr(c, "placement", None) or {}).get("how"), C.ROOM_MAP_PREV))
                C.save_room_map(c.map.points(), rs["visit"])
                rs.update(n=c.map.n_pts, t=now)
            except Exception as e:                       # noqa: BLE001
                self.get_logger().error("room map NOT saved: %s" % e)
        if rs["n"] >= 0:                                 # where it is parked, in the saved map's frame
            p, hl = c.pose, self.hint_last
            if hl is None or math.hypot(p[0] - hl[0], p[1] - hl[1]) > 10.0 or abs(C.norm(p[2] - hl[2])) > 1.0:
                try:
                    C.save_last_pose(p)
                    self.hint_last = tuple(p)
                except Exception as e:                   # noqa: BLE001
                    self.get_logger().error("last pose NOT saved: %s" % e)

    def _publish(self):
        x, y, h = self.core.pose
        m = PoseStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "arena"
        m.pose.position.x = x / 1000.0
        m.pose.position.y = y / 1000.0
        r = math.radians(h)
        m.pose.orientation.z = math.sin(r / 2.0)
        m.pose.orientation.w = math.cos(r / 2.0)
        self.p_pose.publish(m)
        self.p_pose2.publish(m)

    def _status(self):
        now = time.monotonic()
        c = self.core
        ok = c.pose_ok(now)
        x, y, h = c.pose
        st = {"x_mm": round(x, 1), "y_mm": round(y, 1), "h_deg": round(h, 1),
              "fix_age_s": round(now - c.last_ok_t, 1) if c.last_ok_t > 0 else None,
              "world_landmarks": 0,
              # m1_run.live_pose and Cortex read fix.ok / fix.why
              "fix": {"ok": bool(ok), "why": (c.fix_info.get("why") or ("scan fix" if c.fix_info.get("ok") else "?"))},
              "mode": "any-position (boot: placed in the saved room map; Reset Pose = HOME)",
              "placement": getattr(c, "placement", None),
              "room": c.map_info, "score": None if c.last_score is None else round(c.last_score, 3),
              "fixes": c.n_fix, "rejected": c.n_rej, "keyframes": c.n_kf,
              "from_wheels_mm": round(math.hypot(x - c.dr[0], y - c.dr[1]), 1),
              "driven_mm": round(c.driven),
              "heading_check_deg": (round(c.hdiff[-1][1], 1) if getattr(c, "hdiff", None) else None),
              "turns_closed": getattr(c, "n_tc", 0), "last_turn": getattr(c, "last_tc", None),
              "home_mark": c.home_ref is not None, "home_check": getattr(c, "home_check", None),
              # 2026-11-21: a check is only about NOW if the wheels have not moved since it was taken
              "home_check_fresh": (getattr(c, "home_check", None) is not None
                                   and c.driven - getattr(c, "home_check_driven", -1e9) < 50.0),
              "home_check_age_s": (round(now - c.home_check_t) if getattr(c, "home_check_t", None) is not None
                                   else None),
              "locked": c.locked(time.monotonic())}
        blocked, why = lidar_health.assess(getattr(self, "recent_scans", []))
        st["lidar_blocked"] = why if blocked else None
        self.p_stat.publish(String(data=json.dumps(st)))

    def _pub_world(self):
        self.p_lm.publish(String(data=json.dumps({"landmarks": [],
                                                  "home": {"x": C.HOME[0], "y": C.HOME[1], "h": C.HOME[2]}})))


def main():
    rclpy.init()
    n = Pose()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
