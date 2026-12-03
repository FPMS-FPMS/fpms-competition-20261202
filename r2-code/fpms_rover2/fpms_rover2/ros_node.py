"""The ROS 2 Humble layer. Everything above this file is hardware-free.

This is deliberately the ONLY module that imports rclpy. geometry, planner,
estimator, safety, motion and mission are all pure Python and all tested on a
laptop without a robot - which is why the test suite can encode a collision as
a regression test instead of as a comment.

ROS 2 HUMBLE ONLY. A Jazzy/Iron/Kilted node on the same network can crash the
robot's Humble nodes with std::bad_alloc.

    ROS_DOMAIN_ID=20
    FASTRTPS_DEFAULT_PROFILES_FILE=/etc/fpms/fastdds_udp_only.xml
"""
import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Int32MultiArray, String

from . import geometry as G
from . import planner as P
from . import safety as S
from .estimator import PoseEstimator, _clean


SCAN_TOPIC = "/scan_lidar"          # NOT /scan. This has cost time twice.
IMU_TOPIC = "/imu"
ODOM_TOPIC = "/odom"
DUTY_TOPIC = "/cmd_duty"
ESTOP_TOPIC = "/estop"
ARM_TOPIC = "/bridge_arm"
CAMERA_TOPIC = "/fpms/camera/detections"

CAMERA_HFOV_DEG = 60.0
CAMERA_STALE_S = 3.0
# THE DETECTOR IS PRECISE BUT INTERMITTENT, AND THIS IS MEASURED.
# 50 frames at 2.0 Hz, rover parked 466mm from the vase, facing it:
#   the vase appears in 10 of 50 frames             - 20%
#   confidence when it appears  0.23 / 0.28 / 0.34  - min / median / max
#   bearing when it appears     -7.0 / -6.9 / -6.9  - a 0.1 degree spread
# So when it sees the vase it is worth 0.1 degrees, and four frames in five
# it sees nothing at all. Any FIXED window is then a lottery: run 194 asked
# for one frame and lost; the 2.5s window that replaced it holds 5 frames
# and had a 26% chance of finding two, and run 195 lost that one too - after
# a 904mm drive that ended 4mm from its target.
#
# So POLL, with early exit. Stop the moment the evidence is in; keep looking
# up to CAMERA_MAX_WAIT_S before giving up. At the measured 20% that is a 97%
# chance of confirming, and when the detector is cooperating it returns in
# about a second. The rover is parked at the dock - waiting costs nothing but
# time, and vetoing a good dock costs the whole mission.
FIND_WIDTH_MIN = 0.30     # a cluster claiming to be a known object must
FIND_WIDTH_MAX = 1.60     # be this fraction of its real width. A vase seen
                          # edge-on shows a narrow arc, so the lower bound is
                          # generous; a wall is far too wide either way.
FIND_MIN_RETURNS = 5      # and be supported by at least this many returns
CAMERA_MAX_WAIT_S = 12.0
CAMERA_MIN_FRAMES = 2     # two frames, so a single spurious box cannot
                          # authorise the pump. With the bearing agreeing to
                          # 0.1 degrees, two is real evidence.
SCAN_STALE_S = 1.5
MIN_RETURNS = 120


class RoverNode(Node):
    """Sensors in, duty out. Owns no policy."""

    def __init__(self):
        super().__init__("fpms_rover2")
        self.scan_msg = None
        self.scan_t = 0.0
        self.imu_rate_dps = 0.0
        self.imu_integral = 0.0
        self.imu_t = None
        self.odom_mm = 0.0
        self.odom_t = 0.0
        self.cam = None
        self.cam_t = 0.0
        self.cam_hist = []          # (t, parsed) for the last few seconds
        self.estop = S.EstopWatch()

        latched = QoSProfile(depth=1,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(LaserScan, SCAN_TOPIC, self._on_scan, 10)
        self.create_subscription(Imu, IMU_TOPIC, self._on_imu, 20)
        self.create_subscription(Odometry, ODOM_TOPIC, self._on_odom, 20)
        self.create_subscription(String, CAMERA_TOPIC, self._on_cam, 10)
        self.create_subscription(Bool, ESTOP_TOPIC, self._on_estop, latched)
        self.duty_pub = self.create_publisher(Int32MultiArray, DUTY_TOPIC, 10)
        self.arm_pub = self.create_publisher(Bool, ARM_TOPIC, 10)

        self._odom0 = None
        self._last_xy = None

    # -- callbacks ----------------------------------------------------------
    def _on_scan(self, m):
        self.scan_msg = m
        self.scan_t = time.time()

    def _on_imu(self, m):
        """Integrate the gyro's z rate. It under-reads by ~4x and cannot be
        trusted as an angle - but integrated it still knows WHICH WAY and
        roughly how far, which is exactly what gates a scan match."""
        now = time.time()
        rate = math.degrees(m.angular_velocity.z)
        if self.imu_t is not None:
            self.imu_integral += rate * (now - self.imu_t)
        self.imu_t = now
        self.imu_rate_dps = rate

    def _on_odom(self, m):
        p = m.pose.pose.position
        xy = (p.x * 1000.0, p.y * 1000.0)
        if self._last_xy is not None:
            self.odom_mm += math.hypot(xy[0] - self._last_xy[0],
                                       xy[1] - self._last_xy[1])
        self._last_xy = xy
        self.odom_t = time.time()

    def _on_cam(self, m):
        try:
            parsed = json.loads(m.data)
        except Exception:
            return
        now = time.time()
        self.cam = parsed
        self.cam_t = now
        self.cam_hist.append((now, parsed))
        cut = now - CAMERA_MAX_WAIT_S - 2.0
        while self.cam_hist and self.cam_hist[0][0] < cut:
            self.cam_hist.pop(0)

    def _on_estop(self, m):
        self.estop.on_estop(bool(m.data), time.time())


class Chassis:
    """The interface motion.py drives. See its docstring for the contract."""

    def __init__(self, node, log=print):
        self.n = node
        self.log = log
        self._travel0 = None

    def pump(self, seconds):
        t0 = time.time()
        while time.time() - t0 < seconds:
            rclpy.spin_once(self.n, timeout_sec=0.01)

    def duty(self, left, right):
        if self.n.estop.blocking():
            self.stop()
            raise RuntimeError(self.n.estop.why())
        m = Int32MultiArray()
        m.data = [int(left), int(left), int(right), int(right)]
        self.n.duty_pub.publish(m)

    def stop(self):
        m = Int32MultiArray()
        m.data = [0, 0, 0, 0]
        for _ in range(3):
            self.n.duty_pub.publish(m)
            rclpy.spin_once(self.n, timeout_sec=0.01)

    def scan(self):
        if self.n.scan_msg is None:
            return None
        if time.time() - self.n.scan_t > SCAN_STALE_S:
            return None
        return self.n.scan_msg

    def fresh_scan(self, timeout=2.0):
        """A scan that ARRIVED after this call. The turn measurement is a
        stationary match between two specific scans; reusing a stale one
        measures a rotation that has not happened yet."""
        mark = self.n.scan_t
        t0 = time.time()
        while time.time() - t0 < timeout:
            rclpy.spin_once(self.n, timeout_sec=0.02)
            if self.n.scan_t > mark and self.n.scan_msg is not None:
                return self.n.scan_msg
        return None

    def reset_travel(self):
        self._travel0 = self.n.odom_mm

    def travelled_mm(self):
        if self._travel0 is None:
            self.reset_travel()
        return abs(self.n.odom_mm - self._travel0)

    def reset_gyro(self):
        self.n.imu_integral = 0.0
        self.n.imu_t = None

    def gyro_integral_deg(self):
        return self.n.imu_integral

    def ticks_ok(self):
        return (time.time() - self.n.odom_t) < 1.0


class Perception:
    """Clusters, landmarks, and the camera's opinion."""

    CLUSTER_GAP_MM = 140.0     # a jump this big between adjacent returns
                               # ends a cluster
    CLUSTER_MIN_RETURNS = 4

    def __init__(self, node, pose, log=print):
        self.n = node
        self.pose = pose
        self.log = log

    def _points(self, scan):
        out = []
        for i, r in enumerate(_clean(scan.ranges, scan.range_max)):
            if r is None:
                continue
            deg = math.degrees(scan.angle_min + i * scan.angle_increment)
            out.append((deg, r * 1000.0))
        return out

    def clusters(self, scan=None):
        """(bearing, range, width_mm, n) for each contiguous object."""
        scan = scan or self.n.scan_msg
        if scan is None:
            return []
        pts = self._points(scan)
        if len(pts) < self.CLUSTER_MIN_RETURNS:
            return []
        groups, cur = [], [pts[0]]
        for prev, p in zip(pts, pts[1:]):
            if abs(p[1] - prev[1]) > self.CLUSTER_GAP_MM:
                groups.append(cur)
                cur = []
            cur.append(p)
        groups.append(cur)

        out = []
        for g in groups:
            if len(g) < self.CLUSTER_MIN_RETURNS:
                continue
            b = sum(p[0] for p in g) / len(g)
            r = sum(p[1] for p in g) / len(g)
            span = abs(g[-1][0] - g[0][0])
            width = 2.0 * r * math.sin(math.radians(span / 2.0))
            out.append((b, r, width, len(g)))
        return out

    def obstacles_from(self, scan):
        """One scan's clusters, in ARENA coordinates, as planner objects."""
        out = []
        x, y, h = self.pose.snapshot()
        for b, r, width, n in self.clusters(scan):
            world_b = G.norm_deg(h + b)
            xy = G.project((x, y), world_b, r)
            if not G.plausible_object(xy):
                continue
            out.append(P.Obstacle(xy, max(width, 2 * P.OBSTACLE_R_MIN_MM) / 2.0,
                                  n))
        return out

    def obstacles(self, chassis=None, scans=5, min_seen=3, log=None):
        """The obstacle map, agreed across SEVERAL scans. Never one.

        WHY THIS IS NOT A SINGLE SCAN. Run 191's pre-flight read 339 usable
        returns; a minute later, with nothing moved, it read 172 and the
        arena looked empty - and it refused to drive on that. Fifteen scans
        sampled straight afterwards were rock steady at 335-341 with the
        obstacle visible dead ahead in 15 of 15. So the 172 was ONE bad scan,
        and the mission had been planning its whole route from exactly one
        sample of a sensor already known to drop a third of its returns.

        The floor guard learned this lesson the hard way and uses a rolling
        window. Perception gets the same discipline: a cluster has to appear
        in `min_seen` of `scans` before it is real. The position reported is
        the mean of the sightings, which also cuts the range noise.

        Falls back to a single scan when no chassis is available - the same
        answer as before, so nothing that cannot wait is blocked.
        """
        if chassis is None:
            return self.obstacles_from(None)

        sightings = []
        for _ in range(scans):
            s = chassis.fresh_scan(timeout=2.0)
            if s is None:
                continue
            sightings.append(self.obstacles_from(s))
        if not sightings:
            return []

        # group across scans by proximity
        groups = []
        for one in sightings:
            for o in one:
                for g in groups:
                    if G.dist_mm(o.xy, g[0].xy) < P.MERGE_MM:
                        g.append(o)
                        break
                else:
                    groups.append([o])

        out, dropped = [], []
        for g in groups:
            if len(g) < min_seen:
                dropped.append((g[0], len(g)))
                continue
            mx = sum(o.xy[0] for o in g) / len(g)
            my = sum(o.xy[1] for o in g) / len(g)
            rad = sum(o.radius_mm for o in g) / len(g)
            out.append(P.Obstacle((mx, my), rad,
                                  sum(o.n_returns for o in g) // len(g)))
        if log is not None:
            log("  obstacle map agreed over %d scans (a cluster must appear "
                "in %d of them)" % (len(sightings), min_seen))
            for o, seen in dropped:
                log("    ignored a cluster at (%.0f, %.0f) seen in only %d "
                    "of %d scans" % (o.xy[0], o.xy[1], seen, len(sightings)))
        return out

    def find(self, target_xy, gate_deg=22.0, gate_mm=320.0,
             radius_mm=None, log=None):
        """(bearing, SURFACE range, width) of the target cluster, or None.

        THE RANGE RETURNED IS TO THE SURFACE, which is what the scanner
        actually measures. Callers add the object's own radius to get a
        centre-to-centre distance, because only the caller knows which object
        it asked about. This used to return `r + width/2` as a pseudo-centre,
        and a caller that then added the known radius counted it twice - 90mm
        too far on run 216, which is 7 degrees of heading error at that range
        and exactly the overshoot that showed up in the final turn.

        IT ALSO CHECKS THE SIZE. Gating on bearing and range alone cannot
        tell M1 from a wall segment that happens to be in the window - and
        because the gate is centred on the expectation, whatever comes back
        always looks plausible. The aim loop opens those gates to +-45 deg
        and +-700mm, which is most of a room. A cluster claiming to be a
        263mm vase has to be roughly vase-sized.

        Returns None quietly when nothing qualifies: the zone vases sit below
        the beam plane at range and ARE invisible at pre-flight. Anything
        keyed on seeing one must fall back to the hardcoded coordinate.
        """
        x, y, h = self.pose.snapshot()
        want_b = G.diff_deg(G.bearing_deg((x, y), target_xy), h)
        want_r = G.dist_mm((x, y), target_xy)
        rad = G.ZONE_RADIUS_MM if radius_mm is None else radius_mm
        lo, hi = FIND_WIDTH_MIN * 2.0 * rad, FIND_WIDTH_MAX * 2.0 * rad
        best, rejected = None, []
        for b, r, width, n in self.clusters():
            r_centre = r + rad
            why = None
            if abs(G.norm_deg(b - want_b)) > gate_deg:
                why = "bearing %+.0f, wanted %+.0f" % (b, want_b)
            elif abs(r_centre - want_r) > gate_mm:
                why = "centre %.0fmm, wanted %.0f" % (r_centre, want_r)
            elif not (lo <= width <= hi):
                why = ("%.0fmm wide, not %.0f-%.0f for a %.0fmm object"
                       % (width, lo, hi, 2.0 * rad))
            elif n < FIND_MIN_RETURNS:
                why = "only %d returns" % n
            if why is not None:
                rejected.append("%+.1f deg / %.0fmm: %s" % (b, r, why))
                continue
            score = (abs(G.norm_deg(b - want_b))
                     + abs(r_centre - want_r) / 50.0)
            if best is None or score < best[0]:
                best = (score, b, r, width, n)
        if log is not None:
            if best is None:
                log("    no cluster qualifies as the landmark"
                    + ("; rejected " + "; ".join(rejected[:4])
                       if rejected else ""))
            else:
                log("    landmark: %+.1f deg, %.0fmm surface, %.0fmm wide, "
                    "%d returns (%d other cluster(s) rejected)"
                    % (best[1], best[2], best[3], best[4], len(rejected)))
        return None if best is None else (best[1], best[2], best[3])

    def camera_bearing(self):
        """Bearing of the nearest camera detection, or None."""
        if self.cam_stale():
            return None
        dets = (self.n.cam or {}).get("detections") or []
        if not dets:
            return None
        return float(dets[0].get("bearing_deg", 0.0))

    def cam_stale(self):
        return (self.n.cam is None
                or time.time() - self.n.cam_t > CAMERA_STALE_S)

    def camera_says(self, bearing_deg, tol_deg=15.0, chassis=None,
                    expect=None):
        """(verdict, detail). CONFIRMS - never overrides.

        Judged over CAMERA_WINDOW_S of frames, not one. The camera has a
        ~+-30 deg field of view and no range. Outside that it cannot see the
        target at all, and "cannot see" must not read as "not there" - so
        OUT OF FOV is not a veto.
        """
        if abs(bearing_deg) > CAMERA_HFOV_DEG / 2.0:
            return "OUT OF FOV", ("%+.1f deg is outside the camera's +-%.0f deg"
                                  % (bearing_deg, CAMERA_HFOV_DEG / 2.0))
        if self.n.cam is None and chassis is None:
            return "NO DATA", "nothing on %s yet" % CAMERA_TOPIC

        # ONLY FRAMES FROM WHERE THE ROVER IS STANDING NOW.
        # cam_hist reaches back 14 seconds, which spans the last leg of the
        # drive - frames taken while approaching, pointing somewhere else,
        # at a different range. Those are not evidence about this dock. When
        # we are able to wait for fresh ones, ignore everything older than
        # this call; when we cannot (chassis is None) fall back to the
        # buffer, because a stale opinion beats no opinion for a caller that
        # is only asking out of interest.
        started = time.time()
        floor_ts = started if chassis is not None else 0.0
        deadline = started + (CAMERA_MAX_WAIT_S if chassis else 0.0)
        seen_stamps, hits, best, frames = set(), [], None, 0
        while True:
            for ts, f in list(self.n.cam_hist):
                if ts < floor_ts or ts in seen_stamps:
                    continue
                seen_stamps.add(ts)
                frames += 1
                # PREFER THE LABEL WE ASKED ABOUT.
                # This used to take whichever detection was nearest in
                # BEARING and ignore what it was. Across the runs of
                # 2026-09-04 it "CONFIRMED" the target as 'vase' six times,
                # 'cup' six times, 'fire-like' twice and 'refrigerator' once.
                # Harmless while the camera cannot veto the spray; wrong the
                # moment it can, and misleading in the log either way.
                dets = f.get("detections") or []
                if expect:
                    want = [d for d in dets
                            if str(d.get("label", "")).lower() in expect]
                    dets = want or dets
                near = None
                for d in dets:
                    db = abs(float(d.get("bearing_deg", 0.0)) - bearing_deg)
                    if near is None or db < near[0]:
                        near = (db, d)
                if near is None:
                    continue
                if best is None or near[0] < best[0]:
                    best = near
                if near[0] <= tol_deg:
                    hits.append(near)
            if len(hits) >= CAMERA_MIN_FRAMES:
                break                       # EARLY EXIT: the evidence is in
            if chassis is None or time.time() >= deadline:
                break
            chassis.pump(0.2)

        if self.n.cam is None:
            return "NO DATA", "nothing on %s yet" % CAMERA_TOPIC
        if self.cam_stale():
            return "STALE", ("camera frames are %.1fs old"
                             % (time.time() - self.n.cam_t))

        if len(hits) >= CAMERA_MIN_FRAMES:
            d = hits[0][1]
            label = str(d.get("label", "?"))
            matched = (not expect) or label.lower() in expect
            return ("CONFIRMED" if matched else "SEES SOMETHING ELSE",
                    ("sees '%s'%s at %+.1f deg in %d of %d frames, %.1f deg "
                     "from the LiDAR's answer"
                     % (label, "" if matched else " (not %s)"
                        % "/".join(sorted(expect)),
                        float(d.get("bearing_deg", 0.0)), len(hits), frames,
                        hits[0][0])))
        if hits:
            # It DID see it where the LiDAR said, just not often enough.
            # That is a shortage of evidence, not a contradiction, and
            # calling it DISAGREES reads as the camera arguing with the
            # LiDAR when the two actually agreed to a degree and a half.
            d = hits[0][1]
            return "UNCONFIRMED", ("saw '%s' at %+.1f deg (%.1f deg from the "
                                   "LiDAR) in only %d of %d frames over "
                                   "%.0fs - needed %d"
                                   % (d.get("label", "?"),
                                      float(d.get("bearing_deg", 0.0)),
                                      hits[0][0], len(hits), frames,
                                      CAMERA_MAX_WAIT_S, CAMERA_MIN_FRAMES))
        if best is not None:
            return "DISAGREES", ("nearest detection '%s' is at %+.1f deg, "
                                 "%.1f deg from where the LiDAR puts the "
                                 "target, across %d frames"
                                 % (best[1].get("label", "?"),
                                    float(best[1].get("bearing_deg", 0.0)),
                                    best[0], frames))
        return "NOT SEEN", ("camera saw nothing in its field of view across "
                            "%d frames" % frames)


class Actuators:
    def __init__(self, node, log=print):
        self.n = node
        self.log = log

    def arm(self, on):
        """Arm or disarm the duty bridge. False means it did NOT take.

        The bridge boots DISARMED and gates every /cmd_duty on this topic.
        Arm for the drive, disarm in a finally block, so a crash or Ctrl-C
        still leaves the wheels gated.

        WAIT FOR A MATCHED SUBSCRIBER FIRST. Publishing into a topic nobody
        has matched yet SUCCEEDS and does nothing, which is exactly what
        run-114 did: "bridge ARMED (6/6 published)" followed by every duty
        burst delivering 0.0 degrees, and the bridge journal reading
        "/cmd_duty [...] IGNORED -- bridge is DISARMED". Six messages LEAVING
        is not evidence that any ARRIVED. And time.sleep does not spin the
        executor, so a sleep-based wait never even progresses discovery.
        """
        m = Bool()
        m.data = bool(on)
        t0 = time.time()
        while (self.n.arm_pub.get_subscription_count() < 1
               and time.time() - t0 < 8.0):
            rclpy.spin_once(self.n, timeout_sec=0.1)
        subs = self.n.arm_pub.get_subscription_count()
        if subs < 1 and on:
            # 2026-12-02 operator ("no errors that stop it from moving"): heal before giving up - restart the bridge
            # once (nothing moves while it is disarmed), wait for it to match again, then arm
            self.log("  nothing subscribed to %s after %.1fs - restarting fpms-stm32-bridge once" % (ARM_TOPIC, time.time() - t0))
            _heal_restart("fpms-stm32-bridge", self.log)
            t1 = time.time()
            while self.n.arm_pub.get_subscription_count() < 1 and time.time() - t1 < 15.0:
                rclpy.spin_once(self.n, timeout_sec=0.1)
            subs = self.n.arm_pub.get_subscription_count()
        if subs < 1:
            self.log("  CANNOT %s: nothing subscribed to %s after %.1fs. "
                     "fpms-stm32-bridge owns that topic and gates every "
                     "/cmd_duty on it - check the service is running."
                     % ("ARM" if on else "DISARM", ARM_TOPIC,
                        time.time() - t0))
            return False
        for _ in range(6):
            self.n.arm_pub.publish(m)
            rclpy.spin_once(self.n, timeout_sec=0.05)
        self.log("  bridge %s (%d subscriber(s) matched)"
                 % ("ARMED" if on else "DISARMED", subs))
        return True

    def _tank_raw(self, n=3):
        """Median raw tank level from waterd (the rover is standing still), or None."""
        import urllib.request
        v = []
        for _ in range(n):
            try:
                with urllib.request.urlopen("http://127.0.0.1:8087/status", timeout=1) as r:
                    x = json.loads(r.read().decode()).get("raw")
                if isinstance(x, (int, float)) and 0 < x < 4095:
                    v.append(float(x))
            except Exception:
                pass
            time.sleep(0.15)
        return sorted(v)[len(v) // 2] if v else None

    def spray_check(self):
        """After the spray hold: did water actually LEAVE the tank? 2026-10-29 18:14: the board
        pin was ON, nobody saw a spray - only the tank level can say. Log only, never a refusal."""
        a, b = getattr(self, "_spray_raw0", None), self._tank_raw()
        if a is None or b is None:
            self.log("    TANK CHECK: no level reading (%s -> %s)" % (a, b)); return None
        drop = a - b
        if drop >= 15:
            self.log("    TANK CHECK: level %d -> %d (-%d raw): water left the tank - it SPRAYED" % (a, b, drop))
            return True
        # 2026-10-30: this said NO WATER CAME OUT on a spray the operator saw hit M1 (strip +366). The
        # strip cannot tell; information only.
        self.log("    TANK CHECK: strip %d -> %d (%+d raw): no drop seen - the strip is unreliable, this proves nothing" % (a, b, -drop))
        return False

    def spray(self, ms):
        """Through waterd, which owns the pump.

        NOT down a serial port. ESP_PORT carries a stray '-port0' the real
        symlink does not have, so every direct write raised FileNotFoundError,
        was caught, and the mission carried on having sprayed nothing. That is
        worse than an error, because it looks like a pass.
        """
        import urllib.request

        def send():
            req = urllib.request.Request(
                "http://127.0.0.1:8087/spray?ms=%d" % int(ms), method="POST")
            with urllib.request.urlopen(req, timeout=20) as r:
                return json.loads(r.read().decode())

        def pin_on(wait_s=1.5):
            # 2026-10-29 M1 17:59: "sprayed: True" = waterd ACCEPTED the command; the operator
            # saw no spray. Only the BOARD's own spray pin (its ST line) proves the pump ran.
            t = time.time()
            while time.time() - t < wait_s:
                try:
                    with urllib.request.urlopen("http://127.0.0.1:8087/status", timeout=1) as r:
                        st = json.loads(r.read().decode())
                    if st.get("spray") in (1, True, "1") or st.get("state") == "SPRAY":
                        return True
                except Exception:
                    pass
                time.sleep(0.1)
            return False

        self._spray_raw0 = self._tank_raw()
        try:
            for attempt in (1, 2):
                out = send()
                self.log("    waterd: %s" % out)
                if not out.get("ok", True):
                    return False
                if pin_on():
                    self.log("    BOARD SPRAY PIN: ON (the spray pump is running)%s"
                             % (" - on the 2nd try" if attempt == 2 else ""))
                    return True
                self.log("    BOARD SPRAY PIN: NEVER ON after attempt %d%s"
                         % (attempt, " - sending it again" if attempt == 1 else ""))
            self.log("    SPRAY PUMP NEVER SWITCHED ON - the water board did not run it")
            return False
        except Exception as e:
            self.log("    spray failed: %s" % e)
            return False


def _heal_restart(unit, log):
    """2026-12-02 (operator: "no errors that stop it from moving"): restart one unit before the start, nothing moving."""
    import subprocess
    try:
        rc = subprocess.call(["sudo", "-n", "systemctl", "restart", unit], stdout=subprocess.DEVNULL,
                             stderr=subprocess.DEVNULL, timeout=40)
    except Exception as e:                       # noqa: BLE001
        rc = "error %s" % e
    log("  HEAL   restarted %s (rc %s)" % (unit, rc))
    return rc == 0


def _heal_lidar(chassis, log):
    """A silent LiDAR at the start is healed, not refused: restart its ROS bridge, then the agent owning its port."""
    for unit, wait in (("fpms-lidar-ros", 12.0), ("fpms-rover-agent", 20.0)):
        log("  LIDAR  SILENT on %s - restarting %s (nothing is moving yet)" % (SCAN_TOPIC, unit))
        _heal_restart(unit, log)
        s = chassis.fresh_scan(timeout=wait)
        if s is not None:
            log("  lidar  back after restarting %s" % unit)
            return s
    return None


def preflight(node, chassis, perception, log=print):
    """Refuse to drive on a sensor that is not there. Returns (ok, notes)."""
    notes = []
    ok = True

    if node.estop.blocking():
        log("  ESTOP  LATCHED")
        log("         " + node.estop.why())
        return False, ["/estop latched"]
    log("  estop  clear")

    s = chassis.fresh_scan(timeout=10.0)
    if s is None:
        s = _heal_lidar(chassis, log)
    if s is None:
        log("  LIDAR  STILL SILENT after restarting fpms-lidar-ros and fpms-rover-agent - DRIVING ANYWAY on wheels + "
            "gyro, NO obstacle sensing (operator 2026-12-02: no error may stop it moving). Hands: rover2 fix, 'LiDAR'.")
        notes.append("NO LIDAR - driving blind")
    if s is not None:                 # 2026-12-02: no LiDAR = nothing to judge here
        # FIVE SCANS, JUDGED ON THE MEDIAN. One bad scan (run 191 read 172 where
        # the fifteen either side of it read 335-341) is not a reason to refuse
        # to drive, and it is not a reason to drive either - so ask more than
        # once and take the middle answer.
        counts = []
        for _ in range(5):
            s2 = chassis.fresh_scan(timeout=2.0) or s
            counts.append(sum(1 for r in s2.ranges
                              if r is not None and math.isfinite(r) and r > 0.05))
            s = s2
        counts.sort()
        usable = counts[len(counts) // 2]
        log("  lidar  %d usable returns, median of %d scans (need %d)%s"
            % (usable, len(counts), MIN_RETURNS,
               "  [spread %d-%d]" % (counts[0], counts[-1])
               if counts[-1] - counts[0] > 40 else ""))
        if usable < MIN_RETURNS:
            log("  lidar  only %d usable returns - DRIVING ANYWAY (operator 2026-12-02: no error may stop it moving)"
                % usable)
            notes.append("only %d LiDAR returns" % usable)

    # WAIT FOR IT PROPERLY. DDS discovery is not instant: a subscription
    # created moments ago has to match the publisher before any sample
    # arrives, and `ros2 topic hz /imu` prints "does not appear to be
    # published yet" and then immediately reports 25 Hz for exactly this
    # reason. Pre-flight waited 0.5s and declared a healthy 25 Hz IMU dead,
    # which blocked run 191 for no reason. The scan check already waits 10s;
    # this is the same discipline applied to the other sensor.
    t0 = time.time()
    while node.imu_t is None and time.time() - t0 < 6.0:
        chassis.pump(0.2)
    if node.imu_t is None:
        log("  imu    SILENT after 6.0s - turns will run without the alias "
            "gate. Check: ros2 topic hz /imu")
        notes.append("no IMU")
    else:
        log("  imu    live, %.1f deg/s at rest" % node.imu_rate_dps)
        if abs(node.imu_rate_dps) > 2.0:
            log("         WARNING: that is not 'at rest'. Let it settle.")

    # Same discovery race as the IMU above, and I fixed that one and not
    # this one in the same edit. odom_t starts at 0.0, so ticks_ok() is
    # false until the first sample lands - and /odom publishes at a healthy
    # 20 Hz. Wait for it before calling it dead.
    t0 = time.time()
    while not chassis.ticks_ok() and time.time() - t0 < 6.0:
        chassis.pump(0.2)
    if not chassis.ticks_ok():
        log("  odom   STALE after 6.0s - restarting fpms-stm32-bridge once (nothing is moving yet)")
        _heal_restart("fpms-stm32-bridge", log)
        t0 = time.time()
        while not chassis.ticks_ok() and time.time() - t0 < 15.0:
            chassis.pump(0.2)
    if not chassis.ticks_ok():
        log("  odom   STILL STALE after a motor-board restart - wheel distance cannot be measured, so every straight "
            "move would stop at once. Hands: power-cycle the rover (rover2 fix, 'motors').")
        ok = False
        notes.append("stale odometry")
    else:
        log("  odom   live")

    t0 = time.time()
    while perception.cam_stale() and time.time() - t0 < 4.0:
        chassis.pump(0.2)
    if perception.cam_stale():
        log("  camera stale or silent - the spray confirmation will veto")
        notes.append("camera stale")
    else:
        log("  camera live")

    if s is not None:                 # 2026-12-02: no LiDAR = nothing to judge here
        gap = S.nearest_body_gap_mm(s.ranges, s.angle_min, s.angle_increment,
                                    s.range_max)
        log("  space  nearest object is %.0fmm from the BODY"
            % (gap if gap is not None else -1))

        cl = perception.clusters(s)
        log("  saw    %d cluster(s) on the floor" % len(cl))
        for b, r, w, n in cl[:6]:
            log("           %+7.1f deg  %6.0f mm  %4.0f mm wide  (%d returns)"
                % (b, r, w, n))
    return ok, notes
