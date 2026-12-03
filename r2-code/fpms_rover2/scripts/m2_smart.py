#!/usr/bin/env python3
"""M2 SMART - adapts while it drives. A SEPARATE mission: Run M1 / Run M2
(the demo buttons) do not import or call this file.

    python3 scripts/m2_smart.py          plan only - drives nothing
    python3 scripts/m2_smart.py --run

What it adds on top of the working M2 (m2_run.py, tag M2-STEP-WORKS-20260930):

  1. LIVE REROUTE OUT. The outbound is the live planner (~/FPMSM2PERFECT,
     tag M2-LIVE-PLANNER-20260904): re-surveys every 60 mm while driving and
     re-solves the route if the obstacle moves. It logs every leg it really
     drove - re-planned ones included - so the retrace follows the real path.
  2. DASHBOARD POSE. At the start it tells fpms_pose "the rover is at HOME"
     (the same Reset Pose the map tab sends), so the map is aligned. Before
     every leg home it reads fpms_pose's landmark fix and, when that fix is
     fresh and sane, pulls its own dead-reckoned pose toward it.
  3. SPEED. Reverses fast while the lane behind is long and clear, then
     drops to the calibrated speed for the last 250 mm, so it still stops
     where the calibration says. Slows back down if anything closes in.
  4. POWER. Reads the battery. A low battery gets no speed boost.
  5. ADAPT. If the way back along a leg stays blocked after waiting, it
     looks for another clear straight line - to the next point on the path,
     or straight to HOME - checks it against the LiDAR, and takes it.
     Never reverses into anything; stops if no line is clear.
"""
import argparse, json, math, os, subprocess, sys, time
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rclpy
from std_msgs.msg import String
from sensor_msgs.msg import BatteryState
from fpms_rover2 import geometry as G
from fpms_rover2 import safety as S
from fpms_rover2 import learned as L
from fpms_rover2 import ros_node as R
from fpms_rover2.estimator import PoseEstimator
from fpms_rover2.motion import StrongTurn
import m2_run
from m2_run import log, RX_LEG, RX_POSE, RX_SPRAY, rear_body_gap, wait_clear

LIVE = os.path.expanduser("~/FPMSM2PERFECT")
DUTY = 26                    # the calibrated reverse speed (rev_lead/rev_scale)
DUTY_FAST = {"good": 36, "ok": 31, "low": 26}
BATT_GOOD_V, BATT_OK_V = 11.4, 10.6
SLOW_LAST_MM = 250.0         # calibrated speed for the end of every reverse
FAST_NEEDS_MM = 450.0        # lane behind must be this much longer than the move
HZ = 20.0
STALL_S = 2.0
LANE_BODY_MM = 130.0 + 45.0  # half body width + margin, for a candidate line
POSE_FIX_MAX_AGE_S = 2.0
POSE_FIX_MAX_JUMP_MM = 250.0
POSE_FIX_GAIN = 0.6


# ------------------------------------------------------------------ outbound
def outbound(plan_only):
    cmd = [sys.executable, "-u", "run_mission.py", "--target", "M2"]
    cmd += ["--plan"] if plan_only else ["--run", "--no-return"]
    p = subprocess.Popen(cmd, cwd=LIVE, stdout=subprocess.PIPE,
                         stderr=subprocess.STDOUT, text=True, bufsize=1)
    legs, pose, sprayed, quiet = [], None, None, False
    for line in p.stdout:
        line = line.rstrip("\n")
        m = RX_LEG.search(line)
        if m:
            legs.append({"n": int(m.group(1)), "start": (float(m.group(4)), float(m.group(5)))})
        m = RX_POSE.search(line)
        if m:
            pose = (float(m.group(1)), float(m.group(2)), float(m.group(3)))
        m = RX_SPRAY.search(line)
        if m:
            sprayed = m.group(1) == "True"
        if "--no-return: stopping at the target" in line:
            quiet = True
        if not quiet:
            print(line, flush=True)
    return p.wait(), legs, pose, sprayed


# ------------------------------------------------------------ the smart bits
class Senses:
    """Dashboard pose + battery, fed by subscriptions on the mission node."""
    def __init__(self, node):
        self.pose = None; self.pose_t = 0.0; self.batt = None
        node.create_subscription(String, "/fpms/pose/status", self._pose, 10)
        node.create_subscription(BatteryState, "/battery", self._batt, 10)
        self.reset_pub = node.create_publisher(String, "/fpms/pose/reset", 5)

    def _pose(self, m):
        try:
            self.pose = json.loads(m.data); self.pose_t = time.time()
        except Exception:
            pass

    def _batt(self, m):
        if m.voltage and m.voltage > 3.0:
            self.batt = float(m.voltage)

    def power_class(self):
        if self.batt is None:
            return "ok"
        return "good" if self.batt >= BATT_GOOD_V else "ok" if self.batt >= BATT_OK_V else "low"


def dashboard_fix(senses, pose):
    """Pull the dead-reckoned pose toward fpms_pose's landmark fix."""
    st = senses.pose
    if not st or time.time() - senses.pose_t > 1.5:
        return "no dashboard pose"
    fix = st.get("fix") or {}
    age = st.get("fix_age_s")
    if not fix.get("ok") or age is None or age > POSE_FIX_MAX_AGE_S:
        return "dashboard pose has no fresh landmark fix"
    fx, fy, fh = st["x_mm"], st["y_mm"], st["h_deg"]
    jump = G.dist_mm(pose.xy, (fx, fy)); dh = G.diff_deg(fh, pose.heading)
    if jump > POSE_FIX_MAX_JUMP_MM or abs(dh) > 20.0:
        return "dashboard pose disagrees by %.0f mm / %+.0f deg - ignored" % (jump, dh)
    g = POSE_FIX_GAIN
    pose.xy = (pose.xy[0] + g * (fx - pose.xy[0]), pose.xy[1] + g * (fy - pose.xy[1]))
    pose.heading = G.norm_deg(pose.heading + g * dh)
    return "POSE FIX from dashboard: moved %.0f mm, %+.1f deg" % (jump * g, dh * g)


def dashboard_pose(senses, chassis, reads=5):
    """The dashboard's landmark pose: MEDIAN of `reads` fresh fixes.
    2026-09-30: 3 fixes spread 34 mm and the old all-must-agree-within-25
    rule threw the whole reading away and skipped the home correction.
    The median ignores one noisy fix; only a wide spread is refused.
    Returns ((x, y, h), why) or (None, why)."""
    got = []; last_t = 0.0; t0 = time.time()
    while len(got) < reads and time.time() - t0 < 8.0:
        chassis.pump(0.15)
        st = senses.pose
        if not st or senses.pose_t == last_t:
            continue
        last_t = senses.pose_t
        fix = st.get("fix") or {}
        if not fix.get("ok") or (st.get("fix_age_s") if st.get("fix_age_s") is not None else 99) > 1.5:
            continue
        got.append((st["x_mm"], st["y_mm"], st["h_deg"]))
    if len(got) < 3:
        return None, "only %d fresh landmark fix(es) from the dashboard" % len(got)
    med = lambda v: sorted(v)[len(v) // 2]
    x, y = med([g[0] for g in got]), med([g[1] for g in got])
    h = G.norm_deg(got[0][2] + med([G.diff_deg(g[2], got[0][2]) for g in got]))
    near = sorted(G.dist_mm((x, y), g[:2]) for g in got)
    if near[len(near) // 2] > 40.0:
        return None, "dashboard fixes scattered (half are > 40 mm from the median)"
    return (x, y, h), "ok (median of %d, spread %.0f mm)" % (len(got), near[-1])


def home_from_dashboard(chassis, turn, pose, senses, home_xy, fast):
    """Close on HOME using the DASHBOARD pose (landmarks recorded at the
    start), not dead reckoning. 2026-09-30: dead reckoning said "home";
    the dashboard said 150-230 mm off. Up to 3 corrections."""
    for k in range(1, 4):
        dp, why = dashboard_pose(senses, chassis)
        if dp is None:
            log("HOME CHECK: %s - keeping dead reckoning" % why); return False
        dr = G.dist_mm(pose.xy, dp[:2])
        if dr > 100.0:
            # 2026-09-30: the map had drifted; dead reckoning said "home",
            # the dashboard said 129 mm off, and chasing it zig-zagged the
            # rover through three turns. Two sources that disagree this much
            # are not a correction - stay put and say so.
            log("HOME CHECK: dashboard and my own tracking disagree by %.0f mm - "
                "not chasing either; the map will be reset" % dr)
            return False
        pose.xy = (dp[0], dp[1]); pose.heading = dp[2]
        off = G.dist_mm(pose.xy, home_xy)
        log("HOME CHECK %d: dashboard says (%.0f, %.0f) heading %+.1f - %.0f mm from HOME"
            % (k, dp[0], dp[1], dp[2], off))
        if off <= m2_run.HOME_OK_MM * 0.6:
            return True
        if off > 400.0:
            log("  %.0f mm is too far to trust a correction - stopping" % off); return False
        # home is usually BEHIND after a reverse: back into it rear-first;
        # if it is in front, drive forward to it
        ahead = abs(G.diff_deg(G.bearing_deg(pose.xy, home_xy), pose.heading)) < 90.0
        if ahead:
            want = G.bearing_deg(pose.xy, home_xy)
            okt, _, w = turn.to_bearing(want, "face HOME")
            if not okt:
                log("  TURN STOPPED: %s" % w); return False
            d = G.dist_mm(pose.xy, home_xy)
            log("HOME FIX: forward %.0f mm" % d)
            ok, moved, w = senses.drive.go(d, label="home fix")
        else:
            log("HOME FIX: backing %.0f mm into HOME" % off)
            ok, w = reverse_to(chassis, turn, pose, home_xy, DUTY, "HOME")
        if not ok:
            log("  home fix stopped: %s" % w); return False
    dp, _ = dashboard_pose(senses, chassis)
    if dp:
        pose.xy = (dp[0], dp[1]); pose.heading = dp[2]
    return G.dist_mm(pose.xy, home_xy) <= m2_run.HOME_OK_MM


def straight_nudge(chassis, pose, senses, home_xy):
    """After squaring up: fix the along-track error with STRAIGHT moves only.
    Turns shift this body up to 148 mm (measured), so no turn here."""
    for k in range(1, 3):
        dp, why = dashboard_pose(senses, chassis)
        if dp is None:
            log("NUDGE: %s" % why); return
        pose.xy = (dp[0], dp[1]); pose.heading = dp[2]
        h = math.radians(dp[2])
        ex, ey = home_xy[0] - dp[0], home_xy[1] - dp[1]
        along = ex * math.cos(h) + ey * math.sin(h)       # + = HOME is ahead
        side = -ex * math.sin(h) + ey * math.cos(h)
        log("NUDGE %d: HOME is %+.0f mm ahead, %+.0f mm to the side" % (k, along, side))
        if abs(along) < 20.0 or abs(along) > 200.0:
            return
        if along > 0:
            senses.drive.go(along, label="nudge forward")
        else:
            moved, why = m2_run.reverse_patient(chassis, -along)
            pose.apply_move(-moved)


def arena_points(scan, pose):
    pts = []
    for i, r in enumerate(scan.ranges):
        if not r or r < 0.17 or r >= scan.range_max:
            continue
        a = math.radians(pose.heading) + scan.angle_min + i * scan.angle_increment
        pts.append((pose.xy[0] + r * 1000.0 * math.cos(a), pose.xy[1] + r * 1000.0 * math.sin(a)))
    return pts


def line_clearance(pts, a, b):
    """Smallest distance from any point to segment a-b (the rover's own
    start point excluded by ignoring points within 200 mm of a)."""
    ax, ay = a; bx, by = b; dx, dy = bx - ax, by - ay; L2 = dx * dx + dy * dy or 1.0
    best = 1e9
    for px, py in pts:
        if math.hypot(px - ax, py - ay) < 220.0:
            continue
        t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
        best = min(best, math.hypot(px - (ax + t * dx), py - (ay + t * dy)))
    return best


def reverse_smart(chassis, dist_mm, fast_duty):
    """One fluid reverse: fast while the lane is long and clear, calibrated
    speed for the last SLOW_LAST_MM. Guards look BEHIND only."""
    st = L.load()
    lead, scale = st["rev_lead"], st["rev_scale"]
    cut = max(20.0, dist_mm / scale - lead)
    slow_at = max(0.0, cut - SLOW_LAST_MM / scale)
    chassis.reset_travel(); chassis.pump(0.2)
    base = chassis.travelled_mm()
    t0 = last_t = time.time(); last_w = 0.0; stamp = None; why = "completed"
    lane = None; top = DUTY
    while True:
        w = chassis.travelled_mm() - base
        long_lane = lane is not None and lane - 200.0 > (cut - w) * scale + FAST_NEEDS_MM
        duty = fast_duty if (w < slow_at and long_lane) else DUTY
        top = max(top, duty)
        chassis.duty(-duty, -duty)
        chassis.pump(1.0 / HZ)
        w = chassis.travelled_mm() - base
        if w >= cut:
            break
        s = chassis.scan()
        if s is not None:
            st_ = (s.header.stamp.sec, s.header.stamp.nanosec)
            if st_ != stamp:
                stamp = st_
                lane = S.corridor_clear_mm(s.ranges, s.angle_min, s.angle_increment,
                                           s.range_max, 180.0, S.CORRIDOR_HALF_MM, 3000.0)
                stop_at = S.REAR_STOP_MM + (60.0 if duty > DUTY else 0.0)
                if lane is not None and lane <= stop_at:
                    why = "BLOCKED: something %.0f mm behind in the lane" % lane; break
                n = rear_body_gap(s)
                if n is not None and n[0] < m2_run.SIDE_MIN_MM:
                    why = "BLOCKED: body %.0f mm from something behind at %+.0f deg" % (n[0], n[1]); break
        now = time.time()
        if w - last_w > 5.0:
            last_w, last_t = w, now
        elif now - last_t > STALL_S:
            why = "stalled at %.0f wheel-mm" % w; break
        if now - t0 > dist_mm / 40.0 + 8.0:
            why = "timeout"; break
    chassis.stop(); chassis.pump(0.45)
    return (chassis.travelled_mm() - base) * scale, why, top


def reverse_to(chassis, turn, pose, target, fast_duty, label):
    """Rear toward target, then reverse to it. (ok, why)."""
    want = G.norm_deg(G.bearing_deg(pose.xy, target) + 180.0)
    okt, _, why = turn.to_bearing(want, "rear toward %s" % label)
    if not okt:
        return False, "TURN STOPPED: %s" % why
    d = G.dist_mm(pose.xy, target)
    total, tries = 0.0, 0
    while True:
        moved, why, top = reverse_smart(chassis, d - total, fast_duty)
        total += moved; pose.apply_move(-moved)
        log("  reversed %.0f of %.0f mm to %s (top speed %d%%, %s)" % (total, d, label, top, why))
        if not why.startswith("BLOCKED") or d - total < 40.0:
            return (why == "completed" or d - total < 40.0), why
        if tries >= m2_run.BLOCKED_RETRIES:
            return False, why
        tries += 1
        log("  PATH BEHIND BLOCKED (%s) - waiting up to %.0f s (try %d of %d)"
            % (why, m2_run.BLOCKED_WAIT_S, tries, m2_run.BLOCKED_RETRIES))
        if not wait_clear(chassis, m2_run.BLOCKED_WAIT_S):
            return False, why + " - did not clear"
        log("  path clear - carrying on, %.0f mm to go" % (d - total))


def come_home(legs, pose_xyh, senses_box):
    node = senses_box["node"]; chassis = senses_box["chassis"]; senses = senses_box["senses"]
    act = R.Actuators(node, log=log)
    pose = PoseEstimator(xy=pose_xyh[:2], heading_deg=pose_xyh[2])
    try:
        if node.estop.blocking():
            log("ESTOP LATCHED - not driving home"); return False, pose
        if not act.arm(True):
            return False, pose
        power = senses.power_class()
        fast = DUTY_FAST[power]
        log("POWER: battery %s -> %s, reverse top speed %d%%" % (
            "%.2f V" % senses.batt if senses.batt else "unknown", power, fast))
        turn = StrongTurn(chassis, pose, log=log)
        from fpms_rover2.motion import StraightDrive
        senses.drive = StraightDrive(chassis, pose, log=log)
        log("UNDOCK: straight back %.0f mm before turning" % m2_run.UNDOCK_MM)
        moved, why, _ = reverse_smart(chassis, m2_run.UNDOCK_MM, DUTY)
        pose.apply_move(-moved)
        if why != "completed":
            log("  undock blocked (%s) - waiting" % why)
            if not wait_clear(chassis, m2_run.BLOCKED_WAIT_S):
                return False, pose
            moved, why, _ = reverse_smart(chassis, m2_run.UNDOCK_MM - moved, DUTY)
            pose.apply_move(-moved)
        # waypoints home: every leg start, newest first; the last one is HOME
        waypoints = [l["start"] for l in sorted(legs, key=lambda l: -l["n"])]
        i = 0
        while i < len(waypoints):
            chassis.pump(0.3)
            log("  " + dashboard_fix(senses, pose))
            wp = waypoints[i]
            if G.dist_mm(pose.xy, wp) < 40.0 or (i < len(waypoints) - 1 and m2_run.passed(pose, wp)):
                log("  waypoint (%.0f, %.0f) already passed - skipping to the next" % wp)
                i += 1; continue
            label = "HOME" if i == len(waypoints) - 1 else "waypoint %d" % (len(waypoints) - i)
            log("RETRACE to %s (%.0f, %.0f), %.0f mm" % (label, wp[0], wp[1], G.dist_mm(pose.xy, wp)))
            ok, why = reverse_to(chassis, turn, pose, wp, fast, label)
            if ok:
                i += 1; continue
            # ---- ADAPT: find another clear straight line home -------------
            log("REROUTE: the way to %s is blocked (%s) - looking for another line" % (label, why))
            s = chassis.fresh_scan(timeout=2.0)
            pts = arena_points(s, pose) if s is not None else []
            found = None
            for j in range(i + 1, len(waypoints)):
                c = line_clearance(pts, pose.xy, waypoints[j])
                log("  line to %s: %.0f mm clear (need %.0f)" % (
                    "HOME" if j == len(waypoints) - 1 else "waypoint %d" % (len(waypoints) - j), c, LANE_BODY_MM))
                if c >= LANE_BODY_MM:
                    found = j; break
            if found is None:
                log("REROUTE FAILED: no clear line home - stopping safely"); return False, pose
            log("REROUTE: taking the clear line, skipping %d point(s)" % (found - i))
            i = found
        home_xy = G.HOME_XY      # the dashboard was reset to THIS at the start
        trusted = home_from_dashboard(chassis, turn, pose, senses, home_xy, fast)
        senses.trusted = trusted
        dp, _ = dashboard_pose(senses, chassis) if trusted else (None, "")
        if dp:
            pose.heading = dp[2]
            log("SQUARE UP to +90.0 (dashboard heading %+.1f)" % dp[2])
        else:
            log("SQUARE UP to +90.0")
        okt, _, why = turn.to_bearing(90.0, "square up")
        if not okt:
            log("  could not square up: %s" % why)
        if trusted:
            straight_nudge(chassis, pose, senses, home_xy)
            dp, why = dashboard_pose(senses, chassis)
            if dp:
                pose.xy = (dp[0], dp[1]); pose.heading = dp[2]
                log("FINAL (dashboard): (%.0f, %.0f) heading %+.1f" % dp)
        # mission + home check 100% over -> re-align the dashboard map
        if G.dist_mm(pose.xy, home_xy) <= m2_run.HOME_OK_MM or not trusted:
            m2_run.reset_dashboard_pose(node, chassis)
        return True, pose
    finally:
        try:
            chassis.stop(); act.arm(False)
        except Exception:
            pass


def align(senses, chassis):
    """REPORT where the live pose puts the rover - NO reset (2026-10-26). The
    any-room fpms_pose RELEARNS THE ROOM on a reset, from wherever the rover
    stands; resetting at the start of every attempt (attempt 2 starts wherever the
    first came back to) re-anchored the frame on that error. Only the operator's
    Reset Pose, with the rover ON HOME, relearns the room."""
    chassis.pump(0.8)
    st = senses.pose
    if st:
        log("POSE: live (%.0f, %.0f) h %+.1f - %.0f mm from HOME (kept, not reset)"
            % (st["x_mm"], st["y_mm"], st["h_deg"], G.dist_mm((st["x_mm"], st["y_mm"]), G.HOME_XY)))
    else:
        log("POSE: no live pose message")


def report(sprayed, ok, p, legs):
    """HOME = where this run STARTED (the first leg's start, in the same frame
    the retrace used). The nominal HOME mark is logged too."""
    log("")
    if p is None:
        log("M2 DONE: sprayed %s, back home YES - never left the start, 0 mm from HOME" % sprayed)
        return 0 if sprayed else 1
    start = min(legs, key=lambda l: l["n"])["start"] if legs else G.HOME_XY
    home = G.dist_mm(p.xy, start)
    log("  (%.0f mm from the nominal HOME mark; %.0f mm from where it started)"
        % (G.dist_mm(p.xy, G.HOME_XY), home))
    log("M2 DONE: sprayed %s, back home %s - finished (%.0f, %.0f) heading %+.1f, %.0f mm from HOME"
        % (sprayed, "YES" if ok and home <= m2_run.HOME_OK_MM else "NO", p.xy[0], p.xy[1], p.heading, home))
    return 0 if ok and sprayed else 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", action="store_true")
    ap.add_argument("--return-from", metavar="X,Y,H")
    ap.add_argument("--legs", metavar="X1,Y1;X2,Y2")
    ap.add_argument("--home-fix", action="store_true",
                    help="only: read the dashboard pose and close on HOME from here")
    a = ap.parse_args()
    log("M2 SMART: live reroute out, dashboard pose, adaptive speed + power, reroute home")
    rclpy.init()
    node = R.RoverNode(); chassis = R.Chassis(node, log=log); senses = Senses(node)
    box = {"node": node, "chassis": chassis, "senses": senses}
    try:
        t0 = time.time()                 # DDS discovery: 1.5 s was not enough
        while time.time() - t0 < 8.0 and (senses.pose is None or senses.batt is None):
            chassis.pump(0.2)
        log("SENSES: battery %s (%s) | dashboard pose %s" % (
            "%.2f V" % senses.batt if senses.batt else "unknown", senses.power_class(),
            "live" if senses.pose else "NOT SEEN"))
        import lidar_health
        blocked, lwhy = lidar_health.check(chassis)
        log("LIDAR: %s" % lwhy)
        if blocked:
            log("M2 STOPPED: NOT moving - I cannot see ahead.")
            return 1
        if a.home_fix:
            act = R.Actuators(node, log=log)
            dp, why = dashboard_pose(senses, chassis)
            if dp is None:
                log("HOME CHECK: %s" % why); return 1
            pose = PoseEstimator(xy=dp[:2], heading_deg=dp[2])
            turn = StrongTurn(chassis, pose, log=log)
            from fpms_rover2.motion import StraightDrive
            senses.drive = StraightDrive(chassis, pose, log=log)
            if node.estop.blocking() or not act.arm(True):
                log("not armed"); return 1
            try:
                home_from_dashboard(chassis, turn, pose, senses, G.HOME_XY, DUTY)
                okt, _, why = turn.to_bearing(90.0, "square up")
                straight_nudge(chassis, pose, senses, G.HOME_XY)
                dp, _ = dashboard_pose(senses, chassis)
                if dp:
                    log("FINAL (dashboard): (%.0f, %.0f) heading %+.1f - %.0f mm from HOME"
                        % (dp[0], dp[1], dp[2], G.dist_mm(dp[:2], G.HOME_XY)))
            finally:
                chassis.stop(); act.arm(False)
            return 0
        if a.return_from:
            x, y, h = (float(v) for v in a.return_from.split(","))
            legs = [{"n": k, "start": tuple(float(v) for v in pt.split(","))}
                    for k, pt in enumerate(a.legs.split(";"), 1)]
            ok, p = come_home(legs, (x, y, h), box)
            return report(True, ok, p, legs)
        if not a.run:
            outbound(plan_only=True)
            log(""); log("(plan only - nothing driven. --run to drive.)"); return 0
        # ADAPT: an outbound that cannot reach M2 comes home by its own path
        # and tries ONCE more from a fresh start (new pose, new survey).
        for attempt in (1, 2):
            if attempt == 2:
                log("")
                log("ADAPT: attempt 2 - back at the start, surveying again")
            align(senses, chassis)
            rc, legs, pose, sprayed = outbound(plan_only=False)
            log("")
            log("OUTBOUND DONE: sprayed %s | %d leg(s) | at %s" % (
                sprayed, len(legs), "(%.0f, %.0f) heading %+.1f" % pose if pose else "?"))
            for l in legs:
                log("  leg %d from (%.0f, %.0f)" % (l["n"], l["start"][0], l["start"][1]))
            if pose is None:
                log("M2 STOPPED: the outbound did not report its pose - not driving blind")
                return 1
            if not legs:
                if sprayed:
                    break
                log("  it never left the start - nothing to retrace")
                if attempt == 2:
                    break
                continue
            ok, p = come_home(legs, pose, box)
            if sprayed or not ok:
                break
        return report(bool(sprayed), ok if legs else True, p if legs else None, legs)
    finally:
        try:
            chassis.stop()
        except Exception:
            pass
        node.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
