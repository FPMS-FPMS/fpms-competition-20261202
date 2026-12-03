#!/usr/bin/env python3
"""M2, step by step: the PROVEN outbound, then RETRACE the same path home.

    python3 scripts/m2_run.py            plan only - drives nothing
    python3 scripts/m2_run.py --run

WHY (2026-09-30). The proven M2 reached M2 and sprayed every time, wherever
the obstacle box was - its planner routes around it. What failed, twice, was
the way HOME: the proven return backs down a DIFFERENT, diagonal line, and
with the box ~9 cm off its tested spot that line clipped it - the reverse
floor guard stopped the rover 340-426 mm short of HOME.

So:
  1. OUTBOUND: the proven stack, UNCHANGED - run_mission.py --run
     --no-return: plan around the box, drive, dock, spray, stop at M2.
  2. RETURN: retrace the legs it just drove, in reverse, from the points
     it logged. The path in was clear, so the path back is clear -
     wherever the box is. For each leg: turn so the REAR points at the
     leg's start point, reverse to it; then square up facing forward.
  3. The reverses are one fluid move each on the encoders (as M1), with
     live guards - nothing in the 165 mm lane behind within REAR_STOP_MM,
     nothing within SIDE_MIN_MM of the body - and they WAIT for a blocked
     path to clear (a foot, a bag) instead of giving up: BLOCKED_WAIT_S,
     BLOCKED_RETRIES. They never reverse INTO anything.

The protected M2 modules are not edited: this is a new file.
"""
import argparse, signal, math, os, re, subprocess, sys, time
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import rclpy
from fpms_rover2 import geometry as G
from fpms_rover2 import safety as S
from fpms_rover2 import learned as L
from fpms_rover2 import ros_node as R
from fpms_rover2.estimator import PoseEstimator
from fpms_rover2.motion import StrongTurn

STACK = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DUTY = 26
HZ = 20.0
SIDE_MIN_MM = 40.0
STALL_S = 2.0
BLOCKED_WAIT_S = 10.0
BLOCKED_RETRIES = 3
CLEAR_HOLD_S = 1.5
HOME_OK_MM = 60.0
UNDOCK_MM = 150.0          # straight back BEFORE the first turn. The dock parks
                           # the nose ~16 mm off the M2 object; the first turn
                           # of the first retrace swung a corner into it and the
                           # turn guard (rightly) refused - run 2026-09-30 20:37.

RX_LEG = re.compile(r"leg (\d+) driven (\d+)mm on ([+-][\d.]+), from \((-?\d+), (-?\d+)\)")
RX_POSE = re.compile(r"pose \((-?\d+), (-?\d+)\) heading ([+-]?[\d.]+) \|")
RX_SPRAY = re.compile(r"sprayed: (True|False)")



def _sigterm_to_interrupt(*_):
    # the FIRST STOP stops the run; later ones are ignored so the finally (motor
    # stop, disarm) completes - 2026-10-26 17:08 a repeated STOP interrupted it
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    raise KeyboardInterrupt

def log(*a):
    print(" ".join(str(x) for x in a), flush=True)


# ------------------------------------------------------------------ outbound
RX_MOVE = re.compile(r"MOVE (\d+) forward")
RX_MOVED = re.compile(r"moved (\d+)mm \(wheel")


def outbound(plan_only, watch=None):
    """Run the proven M2 outbound; stream its log; return what it reported."""
    cmd = [sys.executable, "-u", "run_mission.py", "--target", "M2"]
    cmd += ["--plan"] if plan_only else ["--run", "--no-return"]
    p = subprocess.Popen(cmd, cwd=STACK, stdout=subprocess.PIPE,
                         stderr=subprocess.STDOUT, text=True, bufsize=1)
    legs, pose, sprayed, quiet = [], None, None, False
    real_starts, cur = {}, 0
    for line in p.stdout:
        line = line.rstrip("\n")
        mv = RX_MOVE.search(line)
        if mv:
            cur = int(mv.group(1))
        # the END of leg n (just after a STRAIGHT drive - the live pose has been
        # corrected all the way along it) is where leg n+1 starts. Taken here, not
        # at "MOVE n": that is printed right after a turn in place, before
        # fpms_pose has absorbed the turn's slide.
        if cur and RX_MOVED.search(line) and watch is not None:
            lp = watch.now()
            if lp is not None:
                real_starts[cur + 1] = lp[:2]
        m = RX_LEG.search(line)
        if m:
            legs.append({"n": int(m.group(1)), "mm": float(m.group(2)), "bearing": float(m.group(3)),
                         "start": (float(m.group(4)), float(m.group(5)))})
        m = RX_POSE.search(line)
        if m:
            pose = (float(m.group(1)), float(m.group(2)), float(m.group(3)))
        m = RX_SPRAY.search(line)
        if m:
            sprayed = m.group(1) == "True"
        # The outbound's own summary says "REACHED THE TARGET AND SPRAYED"
        # before we have even started home - keep it out of the live log (and
        # away from the narrator's verdict); the parse above still sees it.
        if "--no-return: stopping at the target" in line:
            quiet = True
        if not quiet:
            print(line, flush=True)
    rc = p.wait()
    return rc, legs, pose, sprayed, real_starts


# ------------------------------------------------------------------- return
def rear_body_gap(s):
    """Smallest BODY gap to anything BEHIND the axle line (|bearing| > 90).
    Backing straight up only closes on things behind; a thing in FRONT is
    being moved AWAY from. The first version checked all 360 deg and would
    not undock from M2 because the M2 object was 16 mm in front (-21 deg)."""
    best = None
    for i, r in enumerate(s.ranges):
        if not r or r < 0.17 or r >= s.range_max:
            continue
        deg = math.degrees(s.angle_min + i * s.angle_increment)
        deg = (deg + 180.0) % 360.0 - 180.0
        if abs(deg) <= 90.0:
            continue
        gap = G.body_clearance_mm(deg, r * 1000.0)
        if best is None or gap < best[0]:
            best = (gap, deg)
    return best


def rear_clear(chassis):
    s = chassis.fresh_scan(timeout=2.0)
    if s is None:
        return False
    lane = S.corridor_clear_mm(s.ranges, s.angle_min, s.angle_increment, s.range_max,
                               180.0, S.CORRIDOR_HALF_MM, 1500.0)
    if lane is not None and lane <= S.REAR_STOP_MM + 30.0:
        return False
    n = rear_body_gap(s)
    return not (n is not None and n[0] < SIDE_MIN_MM + 15.0)


def wait_clear(chassis, timeout_s):
    t0, since = time.time(), None
    while time.time() - t0 < timeout_s:
        if rear_clear(chassis):
            since = since or time.time()
            if time.time() - since >= CLEAR_HOLD_S:
                return True
        else:
            since = None
        chassis.pump(0.1)
    return False


def reverse_once(chassis, dist_mm):
    """One continuous reverse on the encoders. (real_mm, why)."""
    st = L.load()
    lead, scale = st["rev_lead"], st["rev_scale"]
    cut = max(20.0, dist_mm / scale - lead)
    chassis.reset_travel(); chassis.pump(0.2)
    base = chassis.travelled_mm()
    t0 = last_t = time.time(); last_w = 0.0; stamp = None; why = "completed"
    while True:
        chassis.duty(-DUTY, -DUTY)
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
                                           s.range_max, 180.0, S.CORRIDOR_HALF_MM, 1500.0)
                if lane is not None and lane <= S.REAR_STOP_MM:
                    why = "BLOCKED: something %.0f mm behind in the lane" % lane; break
                n = rear_body_gap(s)
                if n is not None and n[0] < SIDE_MIN_MM:
                    why = "BLOCKED: body %.0f mm from something behind at %+.0f deg" % (n[0], n[1]); break
        now = time.time()
        if w - last_w > 5.0:
            last_w, last_t = w, now
        elif now - last_t > STALL_S:
            why = "stalled at %.0f wheel-mm" % w; break
        if now - t0 > dist_mm / 40.0 + 8.0:
            why = "timeout"; break
    chassis.stop(); chassis.pump(0.45)
    return (chassis.travelled_mm() - base) * scale, why


def undock(chassis, act, log, dist_mm):
    """reverse_patient, but survive a motor-link glitch. 2026-10-29 22:47: the spray pump's
    switch-on spike broke the motor board's USB link ("urb stopped") right as the undock began:
    "undocked 0 mm (stalled at 0 wheel-mm)" and M2 stopped 919 mm from HOME. Wheels that did
    not turn AT ALL (< 20 mm, stalled) = the link, not an obstacle: wait, re-arm, try again."""
    moved, why = reverse_patient(chassis, dist_mm)
    for attempt in (1, 2):
        if why == "completed" or moved >= 20.0 or "stalled" not in why:
            break
        log("  wheels did not turn (%s) - motor link glitch? waiting 3 s, re-arming, trying again (%d/2)"
            % (why, attempt))
        chassis.stop(); chassis.pump(3.0)
        act.arm(True)
        m2, why = reverse_patient(chassis, dist_mm - moved)
        moved += m2
    return moved, why


def reverse_patient(chassis, dist_mm):
    total, tries = 0.0, 0
    while True:
        moved, why = reverse_once(chassis, dist_mm - total)
        total += moved
        if not why.startswith("BLOCKED") or dist_mm - total < 40.0:
            return total, (why if why != "completed" or dist_mm - total >= 40.0 else "completed")
        if tries >= BLOCKED_RETRIES:
            return total, why + " - still blocked after %d waits" % tries
        tries += 1
        log("  PATH BEHIND BLOCKED (%s) - waiting up to %.0f s for it to clear (try %d of %d)"
            % (why, BLOCKED_WAIT_S, tries, BLOCKED_RETRIES))
        if not wait_clear(chassis, BLOCKED_WAIT_S):
            return total, why + " - did not clear in %.0f s" % BLOCKED_WAIT_S
        log("  path clear - carrying on, %.0f mm to go" % (dist_mm - total))



REFILL_BELOW_PCT = float(os.environ.get("FPMS_REFILL_BELOW", "31"))


def refill_wanted(log):
    """Operator 2026-10-26: "it shouldn't stop at the zone - it should realise there needs
    to be a water refill, turn, lift arm, forward, drop arm, refill, back, face home".
    True when Cortex started this run with auto-refill ON (FPMS_AUTO_REFILL=1) and the
    level node says the tank is below REFILL_BELOW_PCT: the mission then skips its final
    face-forward turn and hands straight to water_refill.py --chain."""
    if os.environ.get("FPMS_AUTO_REFILL") != "1":
        return False
    # 2026-11-20 operator: no level sensor - Cortex refills after every 3rd spray (count), never on the level
    if os.environ.get("FPMS_LEVEL_SENSOR") != "1":
        return False
    import json as _j, urllib.request as _u
    try:
        with _u.urlopen("http://127.0.0.1:8088/", timeout=2) as r:
            pct = float(_j.load(r).get("pct"))
    except Exception as e:
        log("   water level unknown (%s) - no refill from here" % e)
        return False
    if pct < REFILL_BELOW_PCT:
        log("   WATER %.0f %% (< %.0f %%): straight into the refill - no stop at HOME" % (pct, REFILL_BELOW_PCT))
        return True
    return False


def run_refill_chain(log):
    import subprocess as _sp
    log("")
    log("WATER REFILL (straight on from this mission)")
    return _sp.call([sys.executable, "-u", os.path.join(os.path.dirname(os.path.abspath(__file__)), "water_refill.py"),
                     "--run", "--chain"])


CHAIN_REFILL = False

FIX_TRUST_MM = 30.0

# ---------------------------------------------------------------- live pose
# 2026-10-26, run 2: retracing DEAD-RECKONED legs put the rover 110 mm sideways
# (wheel slip in the turns) and it reversed into the obstacle, 589 mm short of
# HOME. The return is now CLOSED-LOOP on fpms_pose (any-room: the room learned at
# HOME, scan-matched; replay of that run: ~17 mm where dead reckoning was 190):
# the outbound's real leg ends are taken from the live pose, and the way home
# FOLLOWS each leg backwards on the live pose (scurve.follow, reverse). No live
# pose = the old leg retrace.
ARRIVE_MM = 35.0
SKIP_WAYPOINT_MM = 50.0       # an ELBOW this close after the undock is skipped: 16:22 the rover
                              # turned 24 deg and reversed 31 mm to reach one 41 mm away (10 s).
                              # Straight to the next point instead - the line is <= 50 mm off the
                              # leg it retraces, and the rear guards stay on.
SETTLE_AFTER_MOVE_S = 1.0     # was 2.5 when fpms_pose silenced the scan after every slow turn;
                              # since M1HIT-FIX it keeps fixing through them (each turn burst
                              # already stands 0.9 s to measure)
POSE_FRESH_S = 1.5


class PoseWatch:
    """/fpms/pose/status in a background thread (its own node + executor)."""

    def __init__(self):
        import threading
        from std_msgs.msg import String
        from rclpy.executors import SingleThreadedExecutor
        self.node = rclpy.create_node("m2_pose_watch")
        self.d, self.t = None, 0.0
        self.node.create_subscription(String, "/fpms/pose/status", self._cb, 10)
        self.ex = SingleThreadedExecutor(); self.ex.add_node(self.node)
        self.th = threading.Thread(target=self._spin, daemon=True); self.th.start()

    def _spin(self):
        try:
            self.ex.spin()
        except Exception:
            pass

    def _cb(self, m):
        import json
        try:
            self.d, self.t = json.loads(m.data), time.monotonic()
        except Exception:
            pass

    def now(self):
        """(x, y, heading) if fpms_pose is fresh and has a scan fix, else None."""
        d = self.d
        if d is None or time.monotonic() - self.t > POSE_FRESH_S or not (d.get("fix") or {}).get("ok"):
            return None
        return (float(d["x_mm"]), float(d["y_mm"]), float(d["h_deg"]))

    def settled(self, chassis, wait_s=SETTLE_AFTER_MOVE_S):
        chassis.stop(); chassis.pump(wait_s)
        return self.now()

    def close(self):
        """Stop the spin thread, THEN destroy the node. 2026-10-26: M2 finished
        "back home YES" and then died with exit 134 (SIGABRT): the executor thread
        was still inside spin() when rclpy shut the context down underneath it,
        and Cortex/auto-refill read the 134 as a failed run."""
        try:
            self.ex.shutdown(timeout_sec=2.0)
        except Exception:
            pass
        self.th.join(timeout=3.0)
        try:
            self.node.destroy_node()
        except Exception:
            pass


def rear_safety(chassis):
    """For the follower: a reason to stop while reversing, else None (the same
    two guards as reverse_once: the lane behind and the body gap behind)."""
    s = chassis.scan()
    if s is None:
        return None
    lane = S.corridor_clear_mm(s.ranges, s.angle_min, s.angle_increment, s.range_max,
                               180.0, S.CORRIDOR_HALF_MM, 1500.0)
    if lane is not None and lane <= S.REAR_STOP_MM:
        return "BLOCKED: something %.0f mm behind in the lane" % lane
    n = rear_body_gap(s)
    if n is not None and n[0] < SIDE_MIN_MM:
        return "BLOCKED: body %.0f mm from something behind at %+.0f deg" % (n[0], n[1])
    return None


def line_path(a, b, step=10.0):
    """Points every `step` mm from a to b (arena mm) - the follower's format."""
    d = G.dist_mm(a, b)
    n = max(2, int(d / step) + 1)
    return [(a[0] + (b[0] - a[0]) * k / (n - 1), a[1] + (b[1] - a[1]) * k / (n - 1)) for k in range(n)]


def retrace_live(watch, waypoints):
    """Closed-loop way home through the REAL leg starts: each leg is FOLLOWED
    backwards on the live pose (scurve.follow reverse - pure pursuit, the
    controller that brings M1 back within ~13 mm of its line), one turn in
    place at each elbow, square up at HOME. 2026-10-26 run 3: the first
    closed-loop version reversed in 300 mm pieces with a 2.5 s settle around
    each - it got home (22 mm) but took 100 s of stop-start ("horrible")."""
    import scurve
    node = R.RoverNode(); chassis = R.Chassis(node, log=log)
    act = R.Actuators(node, log=log)
    p0 = watch.now()
    pose = PoseEstimator(xy=p0[:2], heading_deg=p0[2])
    chassis.pump(1.0)
    try:
        if node.estop.blocking():
            log("ESTOP LATCHED - not driving home"); return False, None
        if not act.arm(True):
            return False, None
        turn = StrongTurn(chassis, pose, log=log)
        log("UNDOCK: straight back %.0f mm before turning" % UNDOCK_MM)
        moved, why = undock(chassis, act, log, UNDOCK_MM)
        log("  undocked %.0f mm (%s)" % (moved, why))
        if why != "completed":
            return False, watch.settled(chassis)
        for wi, target in enumerate(waypoints):
            last = wi == len(waypoints) - 1
            label = "HOME" if last else "leg %d start" % (len(waypoints) - wi)
            p = watch.settled(chassis)
            if p is None:
                log("  LIVE POSE LOST (fpms_pose has no fresh scan fix) - stopping here"); return False, None
            d = G.dist_mm(p[:2], target)
            if not last and passed(types_pose(p), target):
                log("TO %s (%.0f, %.0f): already passed (%.0f mm) - next" % (label, target[0], target[1], d)); continue
            if d <= ARRIVE_MM or (not last and d <= SKIP_WAYPOINT_MM):
                log("  at %s: %.0f mm off (live pose) - next" % (label, d)); continue
            want = G.norm_deg(G.bearing_deg(p[:2], target) + 180.0)
            dturn = G.diff_deg(want, p[2])
            log("TO %s (%.0f, %.0f): live pose (%.0f, %.0f) h %+.1f, %.0f mm, rear turn %+.1f"
                % (label, target[0], target[1], p[0], p[1], p[2], d, dturn))
            if abs(dturn) > 3.0:
                okt, _, whyt = turn.by(dturn, "rear toward %s" % label)
                if not okt:
                    log("  TURN STOPPED: %s" % whyt); return False, watch.settled(chassis)
                p = watch.settled(chassis)
                if p is None:
                    log("  LIVE POSE LOST after the turn - stopping here"); return False, None
            # the follower reverses along the line target <- here (frame = arena: mm, rad)
            path = line_path(target, p[:2])
            for attempt in range(1 + BLOCKED_RETRIES):
                okf, whyf, done, _ = scurve.follow(chassis, node, path, log, reverse=True,
                                                   safety=lambda: rear_safety(chassis), frame=(0.0, 0.0, 0.0))
                log("  reversed along the line to %s: %s (%.0f mm)" % (label, "ok" if okf else whyf, done))
                if okf:
                    break
                if not whyf.startswith("BLOCKED") or attempt == BLOCKED_RETRIES:
                    return False, watch.settled(chassis)
                log("  PATH BEHIND BLOCKED - waiting up to %.0f s for it to clear (try %d of %d)"
                    % (BLOCKED_WAIT_S, attempt + 1, BLOCKED_RETRIES))
                if not wait_clear(chassis, BLOCKED_WAIT_S):
                    log("  did not clear - stopping here"); return False, watch.settled(chassis)
                q = watch.settled(chassis)
                if q is None:
                    return False, None
                path = line_path(target, q[:2])
        p = watch.settled(chassis)
        global CHAIN_REFILL
        if p is not None and G.dist_mm(p[:2], G.HOME_XY) <= HOME_OK_MM and refill_wanted(log):
            CHAIN_REFILL = True               # no square-up: the refill turns straight to the bowl
            return True, p
        if p is not None and abs(G.diff_deg(90.0, p[2])) > 2.0:
            log("SQUARE UP to +90.0 (live heading %+.1f)" % p[2])
            okt, _, whyt = turn.by(G.diff_deg(90.0, p[2]), "square up")
            if not okt:
                log("  could not square up: %s" % whyt)
            p = watch.settled(chassis)
        return True, p
    finally:
        try:
            chassis.stop(); act.arm(False)
        except Exception:
            pass
        node.destroy_node()

def types_pose(p):
    """passed() wants an object with .xy and .heading."""
    class _P:
        pass
    o = _P(); o.xy = (p[0], p[1]); o.heading = p[2]
    return o


def retrace_start(legs, pose):
    """Where the retrace starts: the end of the LAST LEG as driven, in the same
    dead-reckoned frame the leg start points were logged in.

    2026-10-26: the outbound ended with a landmark fix that moved the pose 115 mm
    (camera: "sees something else"), but the leg starts are pre-fix. Retracing
    pre-fix points from a post-fix pose mixed two frames: it reversed onto
    "HOME" ~87 mm right of the real HOME - the right side of the rover off the
    carpet - then reported "9 mm from HOME" and reset the map over it. Retrace =
    undo what was driven, so it starts where the driving says it ended.
    Heading stays the reported one (gyro)."""
    if not legs or pose is None:
        return pose, None
    last = max(legs, key=lambda l: l["n"])
    b = math.radians(last["bearing"])
    end = (last["start"][0] + last["mm"] * math.cos(b), last["start"][1] + last["mm"] * math.sin(b))
    jump = math.hypot(pose[0] - end[0], pose[1] - end[1])
    if jump <= FIX_TRUST_MM:
        return pose, jump
    return (end[0], end[1], pose[2]), jump


def reset_dashboard_pose(node, chassis):
    """NO automatic pose reset any more (2026-10-26). It existed because the old
    landmark pose DRIFTED; the any-room pose does not (replay: ~17 mm), and its
    reset RELEARNS THE ROOM from wherever the rover stands - so every auto-reset
    re-anchored the frame on that run's parking error (up to 35 mm / 4 deg, and
    4 deg is ~120 mm at M1), adding up run after run. On 2026-10-26 15:28 one did
    exactly that, 25 mm off the boot HOME. Only the operator's Reset Pose (rover
    ON HOME) relearns the room now."""
    log("POSE KEPT: no automatic reset - the room learned at HOME stays the frame")

def passed(pose, target):
    """True if the rover has already PASSED target on the way home: it is
    within 40 mm, or it is within 150 mm AND not behind the rear (a rear-first
    reverse to it would need a turn of more than 90 deg). 2026-09-30: the 150 mm undock
    carried the rover 44 mm PAST leg 2's start; it then tried a 170 deg
    swing beside the M2 object to point its rear at a point in front of it.
    A passed point is skipped - go straight for the next one."""
    d = G.dist_mm(pose.xy, target)
    if d < 40.0:
        return True
    rear = G.norm_deg(pose.heading + 180.0)
    return d < 150.0 and abs(G.diff_deg(G.bearing_deg(pose.xy, target), rear)) > 90.0


def retrace(legs, pose_xyh):
    if not rclpy.ok():
        rclpy.init()
    # SIGTERM (Cortex STOP) -> the same path as Ctrl-C, with ROS still up, so the
    # finally below sends the motor stop at once. rclpy's own SIGTERM handler shut
    # ROS down FIRST, the stop could not be published, and only the bridge's
    # 0.7 s deadman stopped the wheels (2026-10-26 audit, STOP test on m1_run).
    signal.signal(signal.SIGTERM, _sigterm_to_interrupt)
    node = R.RoverNode(); chassis = R.Chassis(node, log=log)
    act = R.Actuators(node, log=log)
    pose = PoseEstimator(xy=pose_xyh[:2], heading_deg=pose_xyh[2])
    chassis.pump(1.0)
    ok = True
    try:
        if node.estop.blocking():
            log("ESTOP LATCHED - not driving home"); return False, pose
        if not act.arm(True):
            return False, pose
        turn = StrongTurn(chassis, pose, log=log)
        log("UNDOCK: straight back %.0f mm before turning" % UNDOCK_MM)
        moved, why = undock(chassis, act, log, UNDOCK_MM)
        pose.apply_move(-moved)
        log("  undocked %.0f mm (%s)" % (moved, why))
        if why != "completed":
            return False, pose
        for leg in sorted(legs, key=lambda l: -l["n"]):
            target = leg["start"]
            d = G.dist_mm(pose.xy, target)
            if leg["n"] != 1 and passed(pose, target):
                log("RETRACE leg %d: start (%.0f, %.0f) already passed - skipping to the next"
                    % (leg["n"], target[0], target[1]))
                continue
            if d < 40.0:
                continue
            want = G.norm_deg(G.bearing_deg(pose.xy, target) + 180.0)   # rear at the target
            log("RETRACE leg %d: rear toward (%.0f, %.0f), turn %+.1f, then reverse %.0f mm"
                % (leg["n"], target[0], target[1], G.diff_deg(want, pose.heading), d))
            okt, _, why = turn.to_bearing(want, "rear toward leg %d start" % leg["n"])
            if not okt:
                log("  TURN STOPPED: %s" % why); ok = False; break
            d = G.dist_mm(pose.xy, target)
            log("RETRACE leg %d: reversing %.0f mm" % (leg["n"], d))
            moved, why = reverse_patient(chassis, d)
            pose.apply_move(-moved)
            log("  reversed %.0f of %.0f mm (%s)" % (moved, d, why))
            if why != "completed":
                ok = False; break
        if ok:
            log("SQUARE UP to +90.0")
            okt, got, why = turn.to_bearing(90.0, "square up")
            if not okt:
                log("  could not square up: %s" % why)
            if G.dist_mm(pose.xy, G.HOME_XY) <= HOME_OK_MM:
                reset_dashboard_pose(node, chassis)
        return ok, pose
    finally:
        try:
            chassis.stop(); act.arm(False)
        except Exception:
            pass
        node.destroy_node()            # main() owns rclpy


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", action="store_true")
    ap.add_argument("--return-from", metavar="X,Y,H",
                    help="skip the outbound: the rover is at X,Y heading H (arena)")
    ap.add_argument("--legs", metavar="X1,Y1;X2,Y2",
                    help="with --return-from: the leg start points, in order")
    a = ap.parse_args()
    if a.return_from:
        x, y, h = (float(v) for v in a.return_from.split(","))
        legs = [{"n": i, "mm": 0.0, "bearing": 0.0, "start": tuple(float(v) for v in pt.split(","))}
                for i, pt in enumerate(a.legs.split(";"), 1)]
        log("M2 RETURN ONLY from (%.0f, %.0f) heading %+.1f, retracing %d leg(s)" % (x, y, h, len(legs)))
        ok, p = retrace(legs, (x, y, h))
        home = G.dist_mm(p.xy, G.HOME_XY)
        log("M2 DONE: sprayed True, back home %s - finished (%.0f, %.0f) heading %+.1f, %.0f mm from HOME"
            % ("YES" if ok and home <= HOME_OK_MM else "NO", p.xy[0], p.xy[1], p.heading, home))
        return 0 if ok else 1
    log("M2 STEP BY STEP: 1) proven outbound  2) the way home, closed-loop on the live pose")
    rclpy.init()
    signal.signal(signal.SIGTERM, _sigterm_to_interrupt)
    watch = PoseWatch()
    try:
        return _m2(a, watch)
    finally:
        watch.close()
        rclpy.try_shutdown()


def _m2(a, watch):
    t = time.time()
    while watch.now() is None and time.time() - t < 3.0:
        time.sleep(0.1)
    # A RoverNode, not a bare rclpy node: Chassis reads the node's scan_t /
    # scan_msg, which only RoverNode has (2026-10-26 12:29 + 12:30: a bare node
    # crashed M2 here before it moved). Checked in plan-only too, so a dry run
    # exercises it.
    import lidar_health
    n_ = R.RoverNode(); ch_ = R.Chassis(n_, log=log)
    try:
        blocked, lwhy = lidar_health.check(ch_)
    finally:
        n_.destroy_node()
    log("LIDAR: %s" % lwhy)
    if blocked and a.run:
        log("M2 STOPPED: NOT moving - I cannot see ahead.")
        return 1
    log("LIVE POSE: %s" % ("fpms_pose (%.0f, %.0f) h %+.1f - the way home will close the loop on it" % watch.now()
                           if watch.now() else "NONE (fpms_pose has no scan fix)"))
    # 2026-10-26 16:04: carried back to HOME after a stopped run, the pose still said
    # (593, 964) with no fix - M2 would have driven out and retraced its legs BLIND
    # (the way home that stopped 589 mm short this morning). No live pose at HOME = no run.
    # 2026-10-27: 'random' start refusals (19:13, 20:30, 15:30) - ONE message was read and a fix a moment stale refused the run. Now it keeps listening up to 10 s for a fresh fix at HOME.
    at_home_ = lambda p_: p_ is not None and G.dist_mm(p_[:2], G.HOME_XY) <= 150.0 and abs(G.diff_deg(p_[2], 90.0)) <= 15.0
    lp = watch.now(); t_w = time.time()
    while a.run and not at_home_(lp) and time.time() - t_w < 10.0:
        time.sleep(0.2); lp = watch.now()
    if a.run and not at_home_(lp):
        log("M2 STOPPED: NOT moving - my live position is not fixed at HOME (%s). Put me on HOME "
            "facing forward and press Reset Pose, then run again."
            % ("no scan fix" if lp is None else "(%.0f, %.0f) h %+.1f" % lp))
        return 1
    rc, legs, pose, sprayed, real = outbound(plan_only=not a.run, watch=watch)
    if not a.run:
        log("")
        log("(plan only - the return will retrace these legs backwards. --run to drive.)")
        return 0
    log("")
    log("OUTBOUND DONE: sprayed %s | %d leg(s) | at %s" % (
        sprayed, len(legs), "(%.0f, %.0f) heading %+.1f" % pose if pose else "?"))
    for l in legs:
        log("  leg %d: %.0f mm on %+.1f from (%.0f, %.0f)" % (l["n"], l["mm"], l["bearing"], l["start"][0], l["start"][1]))
    if rc != 0:
        # 2026-10-26 audit: rc was ignored. Cortex STOP (SIGTERM) or a refused
        # turn ends the outbound with legs + an early pose already logged, and
        # this then DROVE HOME after the operator had pressed STOP.
        log("M2 STOPPED: the outbound ended with exit %d (stopped or failed) - not driving home." % rc)
        log("  The rover stays where it is. Bring it home by hand or with the return-only command.")
        return 1
    if not legs or pose is None:
        log("M2 STOPPED: the outbound did not report its legs/pose - not driving home blind")
        return 1
    n_legs = max(l["n"] for l in legs)
    if watch.now() is not None and all(k in real for k in range(2, n_legs + 1)):
        waypoints = [real[k] for k in range(n_legs, 1, -1)] + [G.HOME_XY]
        log("WAY HOME, CLOSED-LOOP: through %s then HOME" % ", ".join("(%.0f, %.0f)" % w for w in waypoints[:-1]))
        ok, p = retrace_live(watch, waypoints)
        home = G.dist_mm(p[:2], G.HOME_XY) if p else -1
        if ok and p is not None and home <= HOME_OK_MM:
            reset_dashboard_pose(None, None)
        log("")
        log("M2 DONE: sprayed %s, back home %s - finished %s, %s from HOME (live pose)"
            % (sprayed, "YES" if ok and 0 <= home <= HOME_OK_MM else "NO",
               "(%.0f, %.0f) heading %+.1f" % p if p else "(no live pose)", "%.0f mm" % home if p else "?"))
        return 0 if ok and sprayed and 0 <= home <= HOME_OK_MM else 1
    log("WAY HOME: no live pose for every leg (%s) - retracing the legs blind" % sorted(real))
    start, jump = retrace_start(legs, pose)
    if start is not pose:
        log("RETRACE FROM THE LEGS: the dock pose (%.0f, %.0f) is %.0f mm from the end of the legs as driven"
            " (%.0f, %.0f) - a landmark fix. The legs are in the driven frame, so the way home starts there."
            % (pose[0], pose[1], jump, start[0], start[1]))
    ok, p = retrace(legs, start)
    home = G.dist_mm(p.xy, G.HOME_XY)
    log("")
    log("M2 DONE: sprayed %s, back home %s - finished (%.0f, %.0f) heading %+.1f, %.0f mm from HOME"
        % (sprayed, "YES" if ok and home <= HOME_OK_MM else "NO", p.xy[0], p.xy[1], p.heading, home))
    return 0 if ok and sprayed else 1


if __name__ == "__main__":
    rc = main()
    if rc == 0 and CHAIN_REFILL:
        rc = run_refill_chain(log)
    sys.exit(rc)
