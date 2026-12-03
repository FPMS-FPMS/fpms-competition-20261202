#!/usr/bin/env python3
"""Rover 2 arena pose: wheel odometry, corrected against FIXED landmarks.

    python3 scripts/fpms_pose.py        run as a node (background)

The "Google Maps" contract: the world is fixed and the rover moves on it.

  * The WORLD is the arena frame (mm, heading 90 = +Y, CCW positive), HOME at
    (842.5, 157.5) facing 90. Landmarks - M1, the obstacle, M2, the room's
    furniture legs - are recorded once, at HOME, as FIXED world points and
    saved to ~/.fpms_world_landmarks.json. They never move on the map.
  * Between fixes the pose follows /odom (wheel + IMU, 20 Hz) through a 2-D
    offset odom->arena. Odometry is smooth but drifts (266 mm after one
    evening's driving on 2026-09-27).
  * ~2x a second the live landmark clusters are placed on the map with the
    CURRENT pose estimate, paired with the nearest fixed landmark (the prior
    is what square_up.py lacked - without it a 2-landmark set matched swapped
    and answered -103 deg for a rover 62 deg the other way), and a 2-D
    Procrustes fit gives the absolute pose. It is applied only with
    >= MIN_MATCH agreeing landmarks, rms <= MAX_RMS, and a jump no bigger
    than MAX_JUMP - otherwise odometry carries on alone and the status says
    so.

Publishes
  /rover/arena_pose     geometry_msgs/PoseStamped, frame "arena", metres
  /fpms/pose/arena      the same message. The rover's rosbridge only lets a
                        browser see /fpms/* and a few sensor topics - a
                        deliberate whitelist so no tab can reach /cmd_vel -
                        so the map reads THIS one. Do not widen the glob.
  /fpms/pose/status     std_msgs/String JSON: x_mm y_mm h_deg source fix...
  /fpms/pose/landmarks  std_msgs/String JSON: the fixed world landmarks
Listens
  /fpms/pose/reset      std_msgs/String: "home" -> the rover IS at HOME:
                        set the pose there and re-record the landmarks

A new node. Reads /odom and /scan_lidar only; publishes no motion.
"""
import json, math, os, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String

HOME = (842.5, 157.5, 90.0)
WORLD_PATH = os.path.expanduser("~/.fpms_world_landmarks.json")
LM_W = (60.0, 320.0)
LM_MAX_RANGE = 2500.0
LM_MIN_RET = 5
GAP_MM = 90.0                 # cluster split, as the stack's Perception
PAIR_GATE_MM = 200.0
MIN_MATCH = 3
MAX_RMS = 30.0
MAX_JUMP_MM = 300.0
MAX_JUMP_DEG = 15.0
FIX_EVERY_S = 0.5
BLEND = 0.35                  # apply this fraction of each fix: stationary it
                              # jittered +-5 mm per fix when applied in full
PUB_HZ = 10.0


def rot(p, deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return (c * p[0] - s * p[1], s * p[0] + c * p[1])


def norm(d):
    return (d + 180.0) % 360.0 - 180.0


def procrustes(src, dst):
    """th (deg), t, rms with dst ~= R(th) src + t."""
    n = len(src)
    sx = sum(p[0] for p in src) / n; sy = sum(p[1] for p in src) / n
    dx = sum(p[0] for p in dst) / n; dy = sum(p[1] for p in dst) / n
    a = b = 0.0
    for (p, q) in zip(src, dst):
        px, py, qx, qy = p[0] - sx, p[1] - sy, q[0] - dx, q[1] - dy
        a += px * qx + py * qy
        b += px * qy - py * qx
    th = math.degrees(math.atan2(b, a))
    rc = rot((sx, sy), th)
    t = (dx - rc[0], dy - rc[1])
    e = 0.0
    for (p, q) in zip(src, dst):
        r = rot(p, th)
        e += (r[0] + t[0] - q[0]) ** 2 + (r[1] + t[1] - q[1]) ** 2
    return th, t, math.sqrt(e / n)


def clusters(scan):
    """[(x, y, width_mm, n)] landmark candidates in the ROVER frame (mm),
    centre point (surface range + width/2)."""
    pts = []
    for i, d in enumerate(scan.ranges):
        if not d or d < 0.17 or d >= scan.range_max or d * 1000 > LM_MAX_RANGE:
            continue
        a = scan.angle_min + i * scan.angle_increment
        pts.append((a, d * 1000.0))
    out, cur = [], []
    def flush(g):
        if len(g) < LM_MIN_RET:
            return
        r = sum(p[1] for p in g) / len(g)
        span = abs(g[-1][0] - g[0][0])
        w = 2.0 * r * math.sin(span / 2.0)
        if not (LM_W[0] <= w <= LM_W[1]):
            return
        b = sum(p[0] for p in g) / len(g)
        rc = r + w / 2.0
        out.append((rc * math.cos(b), rc * math.sin(b), w, len(g)))
    for p in pts:
        if cur and abs(p[1] - cur[-1][1]) > GAP_MM:
            flush(cur); cur = []
        cur.append(p)
    flush(cur)
    return out


class Pose(Node):
    def __init__(self):
        super().__init__("fpms_pose")
        self.odom = None                     # (x_mm, y_mm, yaw_deg)
        self.off = None                      # (dth_deg, tx, ty) odom->arena
        self.scans = []
        self.world = self._load()
        self.last_fix = None
        self.fix_info = {"ok": False, "why": "no fix yet"}
        self.create_subscription(Odometry, "/odom", self._on_odom, 20)
        self.create_subscription(LaserScan, "/scan_lidar", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(String, "/fpms/pose/reset", self._on_reset, 5)
        self.p_pose = self.create_publisher(PoseStamped, "/rover/arena_pose", 10)
        self.p_pose2 = self.create_publisher(PoseStamped, "/fpms/pose/arena", 10)
        self.p_stat = self.create_publisher(String, "/fpms/pose/status", 10)
        self.p_lm = self.create_publisher(String, "/fpms/pose/landmarks", 5)
        self.create_timer(1.0 / PUB_HZ, self._publish)
        self.create_timer(FIX_EVERY_S, self._fix)
        self.create_timer(2.0, self._pub_world)
        self.get_logger().info("fpms_pose up; %d fixed landmarks loaded" % len(self.world))

    # ---------------------------------------------------------------- io
    def _load(self):
        try:
            return json.load(open(WORLD_PATH))["landmarks"]
        except Exception:
            return []

    def _on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        self.odom = (m.pose.pose.position.x * 1000.0, m.pose.pose.position.y * 1000.0, yaw)
        if self.off is None:                 # first odom: assume HOME until told otherwise
            self._set_pose(*HOME)
            self.fix_info = {"ok": False, "why": "assumed HOME at start - press Reset Pose at HOME"}

    def _on_scan(self, m):
        self.scans.append(m)
        if len(self.scans) > 3:
            self.scans.pop(0)

    # ------------------------------------------------------------- pose
    def _set_pose(self, x, y, h):
        ox, oy, oyaw = self.odom
        dth = norm(h - oyaw)
        r = rot((ox, oy), dth)
        self.off = (dth, x - r[0], y - r[1])

    def pose(self):
        if self.odom is None or self.off is None:
            return None
        ox, oy, oyaw = self.odom
        dth, tx, ty = self.off
        r = rot((ox, oy), dth)
        return (r[0] + tx, r[1] + ty, norm(oyaw + dth))

    def _landmarks_now(self):
        """Median of the clusters over the last scans, rover frame."""
        tracks = []
        for s in self.scans:
            for (x, y, w, n) in clusters(s):
                for tr in tracks:
                    mx = sum(p[0] for p in tr) / len(tr); my = sum(p[1] for p in tr) / len(tr)
                    if math.hypot(x - mx, y - my) < 90.0:
                        tr.append((x, y, w)); break
                else:
                    tracks.append([(x, y, w)])
        need = max(2, len(self.scans) - 1)
        out = []
        for tr in tracks:
            if len(tr) >= need:
                k = len(tr) // 2
                out.append((sorted(p[0] for p in tr)[k], sorted(p[1] for p in tr)[k], sorted(p[2] for p in tr)[k]))
        return out

    def _on_reset(self, m):
        if self.odom is None:
            return
        self._set_pose(*HOME)
        live = self._landmarks_now()
        world = []
        for (x, y, w) in live:
            wx, wy = rot((x, y), HOME[2])
            world.append({"x": round(wx + HOME[0], 1), "y": round(wy + HOME[1], 1), "w": round(w)})
        self.world = world
        try:
            tmp = WORLD_PATH + ".tmp"
            json.dump({"recorded": time.strftime("%Y-%m-%d %H:%M:%S"), "at": "HOME", "landmarks": world}, open(tmp, "w"), indent=1)
            os.replace(tmp, WORLD_PATH)
        except Exception as e:
            self.get_logger().warn("could not save landmarks: %s" % e)
        self.fix_info = {"ok": True, "why": "RESET at HOME, %d landmarks recorded" % len(world), "matched": len(world), "rms": 0.0}
        self.last_fix = time.time()
        self.get_logger().info("reset at HOME, %d landmarks recorded" % len(world))
        self._pub_world()

    def _fix(self):
        p = self.pose()
        if p is None or len(self.world) < MIN_MATCH or len(self.scans) < 2:
            return
        live = self._landmarks_now()
        src, dst, used = [], [], set()
        for (x, y, w) in live:
            wx, wy = rot((x, y), p[2]); wx += p[0]; wy += p[1]      # where the prior puts it
            best, bd = None, PAIR_GATE_MM
            for j, L in enumerate(self.world):
                if j in used or abs(L["w"] - w) > 90.0:
                    continue
                d = math.hypot(L["x"] - wx, L["y"] - wy)
                if d < bd:
                    best, bd = j, d
            if best is not None:
                used.add(best)
                src.append((x, y)); dst.append((self.world[best]["x"], self.world[best]["y"]))
        if len(src) < MIN_MATCH:
            self.fix_info = {"ok": False, "why": "only %d landmark(s) matched" % len(src), "matched": len(src)}
            return
        th, t, rms = procrustes(src, dst)
        # OUTLIER REJECTION: one noisy cluster (a chair leg that splits, a
        # person walking through) can loosen a 10-landmark fit from ~18 mm to
        # ~40 mm and throw away a good fix. Drop the worst-fitting pair and
        # refit, while at least MIN_MATCH remain.
        dropped = 0
        while rms > MAX_RMS and len(src) > MIN_MATCH and dropped < 3:
            res = []
            for (a, b) in zip(src, dst):
                r = rot(a, th)
                res.append(math.hypot(r[0] + t[0] - b[0], r[1] + t[1] - b[1]))
            k = res.index(max(res))
            del src[k]; del dst[k]; dropped += 1
            th, t, rms = procrustes(src, dst)
        if rms > MAX_RMS:
            self.fix_info = {"ok": False, "why": "fit too loose (%.0f mm)" % rms, "matched": len(src), "rms": round(rms, 1)}
            return
        jump = math.hypot(t[0] - p[0], t[1] - p[1]); djump = abs(norm(th - p[2]))
        if jump > MAX_JUMP_MM or djump > MAX_JUMP_DEG:
            self.fix_info = {"ok": False, "why": "rejected a %.0f mm / %.0f deg jump" % (jump, djump), "matched": len(src), "rms": round(rms, 1)}
            return
        bx = p[0] + BLEND * (t[0] - p[0]); by = p[1] + BLEND * (t[1] - p[1])
        bh = p[2] + BLEND * norm(th - p[2])
        self._set_pose(bx, by, bh)
        self.last_fix = time.time()
        self.fix_info = {"ok": True, "why": "landmark fix", "matched": len(src), "rms": round(rms, 1),
                         "dropped": dropped,
                         "moved_mm": round(jump), "turned_deg": round(djump, 1)}

    def _publish(self):
        p = self.pose()
        if p is None:
            return
        m = PoseStamped()
        m.header.stamp = self.get_clock().now().to_msg(); m.header.frame_id = "arena"
        m.pose.position.x = p[0] / 1000.0; m.pose.position.y = p[1] / 1000.0
        h = math.radians(p[2])
        m.pose.orientation.z = math.sin(h / 2.0); m.pose.orientation.w = math.cos(h / 2.0)
        self.p_pose.publish(m)
        self.p_pose2.publish(m)
        st = {"x_mm": round(p[0], 1), "y_mm": round(p[1], 1), "h_deg": round(p[2], 1),
              "fix_age_s": None if self.last_fix is None else round(time.time() - self.last_fix, 1),
              "world_landmarks": len(self.world), "fix": self.fix_info}
        self.p_stat.publish(String(data=json.dumps(st)))

    def _pub_world(self):
        self.p_lm.publish(String(data=json.dumps({"landmarks": self.world,
                                                  "home": {"x": HOME[0], "y": HOME[1], "h": HOME[2]}})))


def main():
    rclpy.init()
    n = Pose()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    main()
