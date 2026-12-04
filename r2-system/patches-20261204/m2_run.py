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
SMOOTH_HOME = False         # 2026-11-21 operator: backwards, turn, backwards, turn - no curves. Was True
_SMOOTH_HOME_OLD = True          # 2026-11-13: one rounded reverse through the elbow (no stop + 71 deg turn)
SMOOTH_R_MM = 300.0
SMOOTH_FINAL_MM = 0.0       # ...and the last this-many mm straight back up the HOME axis (arrive facing +90)
# 2026-11-15 operator: M2 return "weird": turn at the end (arrived h+125 then 4 jerky bursts in place), slow /
# stuttered and wide (51 mm off) in the corner. HOOK_HOME: the reverse CURVES onto the HOME axis over its
# last ~180 mm (an arc tangent to +90 at HOME), so it arrives facing forward with no turn on the spot, and the
# elbow corner may use 85 % of the short leg toward the tree (it was cut to 45 % = a ~150 mm radius, which
# saturated the follower = the stutter and the overshoot). Used only when the LiDAR says the new path is no
# closer to anything than the old one; otherwise the old path, exactly as before.
HOOK_HOME = False           # 2026-11-21: no curves (was True)
HOOK_R_MM = 250.0           # radius of the curve onto the HOME axis (48 mm right of the old line at most)
HOOK_MAX_DEG = 60.0         # a bigger swing than this onto the axis = do not hook
ELBOW_Q_FRAC = 0.85         # the elbow corner may start this far along the leg toward the tree
HOOK_MARGIN_MM = 10.0       # the new path may come at most this much closer to a LiDAR point than the old
DIRECT_HOME = True          # 2026-11-13: straight home when the LiDAR sees the line clear (skip the elbow)
DIRECT_CORRIDOR_MM = 130.0 + 90.0   # body half-width + margin each side of the reverse line
FORCE_HOME_TURNS = True     # 2026-11-13 operator: "rather it end up proper than refuse to hit obstacle" - the way-home turns only SHORTEN near an obstacle, never stop (M2 stalled 549 + 741 mm out)
TURN_BACKOFF_MM = 100.0    # 2026-11-13: a refused turn home -> back straight out this much and try again...
TURN_BACKOFF_TRIES = 3     # ...up to this many times
POST_SPRAY_RECOVER_S = 6.0 # 2026-11-25: after the spray pump, wait this long for a fresh scan (USB recovered) before driving home
UNDOCK_WAIT_S = 5.0        # 2026-11-24 operator: a person behind during the undock - wait this long for them to move
UNDOCK_MM = 150.0          # straight back BEFORE the first turn. The dock parks
                           # the nose ~16 mm off the M2 object; the first turn
                           # of the first retrace swung a corner into it and the
                           # turn guard (rightly) refused - run 2026-09-30 20:37.

T_START = time.time()           # the smooth path file must be from THIS run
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


TARGET = "M2"                # 2026-11-22: set by --target in main (M1 runs on this planner too)


WARM = {"proc": None, "rm_go": None, "out": None, "busy": None, "t_go": None, "ready": None}
READY_PY = os.path.expanduser("~/fpms_rover2/scripts/ready.py")   # the one Cortex ran (NOT scripts/ready.py here)


def _ready_mod():
    """~/fpms_rover2/scripts/ready.py as a module (its pose verdict + waterd helpers) - loaded once, while waiting."""
    if WARM["ready"] is None:
        import importlib.util
        sp = importlib.util.spec_from_file_location("fpms_ready_r2", READY_PY)
        m = importlib.util.module_from_spec(sp); sp.loader.exec_module(m)
        WARM["ready"] = m
    return WARM["ready"]


def _warm_release(watch):
    """2026-12-02 step 1 (operator: "under a second mission starts"). What Cortex ran before every start -
    ready.py --release --pose MM DEG --reset MODE (~4 s: two brand-new ROS nodes) - done here from what this
    pre-loaded M2 has held all along: the latched /estop, waterd, the live pose status.
    Same rules as ready.py. True = start now. False = something needs the real ready.py (an e-stop latched while
    waiting, a water fault): the caller exits 99 and run-m2step does the normal start, ready.py first."""
    spec = os.environ.get("FPMS_RELEASE")
    if spec is None:                      # an older Cortex: it ran ready.py --release itself before the go
        return True
    a_ = spec.split()
    mode = a_[a_.index("--reset") + 1] if "--reset" in a_ else "never"
    if watch.estop_ever:
        log("RELEASE: the e-stop was latched while this pre-loaded M2 waited (%s now) - the normal start "
            "clears it" % ("still latched" if watch.estop_last else "since released"))
        return False
    rm = _ready_mod()
    w = rm.water()
    if w is not None and (w.get("fault") or w.get("state") == "FAULT"):
        log("RELEASE: water board fault %s - the normal start clears it" % w.get("fault"))
        return False
    log("RELEASE: estop clear, water board OK%s (pre-loaded M2, no new ROS node)"
        % ("" if w is not None else " | WARN: waterd not answering"))
    if "--pose" not in a_:
        return True
    i = a_.index("--pose")
    mm, deg = float(a_[i + 1]), float(a_[i + 2])

    def fresh(wait_s):
        t_ = time.time()
        while time.time() - t_ < wait_s:
            if watch.d is not None and time.monotonic() - watch.t <= 2.0:
                return watch.d
            time.sleep(0.05)
        return None
    d = fresh(3.0)
    v, txt = rm.pose_verdict(d, mm, deg)
    t = time.time()
    while v == "learning" and time.time() - t < 15.0:      # a Reset Pose just before the start
        time.sleep(0.2); d = fresh(3.0); v, txt = rm.pose_verdict(d, mm, deg)
    if v == "ok":
        log("POSE: fixed, %s - kept" % txt)
    elif v == "silent":
        log("POSE: no answer from the pose node in 3 s - not resetting; the mission checks it itself")
    # 2026-12-02 roadmap step 2 (any position): a FIXED pose away from HOME is where the boot placed the rover
    # in the saved room map - it is right. Never reset it to HOME (that moved the whole map), whoever started it.
    elif mode == "never" or v == "off":
        if v == "off":
            log("POSE: fixed, %s - kept (placed in the saved room map; a fixed pose is never reset)" % txt)
        else:
            log("POSE: %s (%s) - not resetting it (%s start)" % (v, txt, "sensor/auto" if mode != "never" else "this"))
    elif watch.reset_pub.get_subscription_count() == 0:
        log("POSE: %s (%s) - the pose node is not listening, could not reset" % (v, txt))
    else:
        from std_msgs.msg import String
        room0 = (d or {}).get("room")
        watch.reset_pub.publish(String(data="home"))
        t = time.time()
        while time.time() - t < 20.0:
            time.sleep(0.2)
            d2 = fresh(3.0)
            v2, txt2 = rm.pose_verdict(d2, mm, deg)
            if v2 == "ok" and (d2 or {}).get("room") != room0:
                log("POSE: was %s (%s) - RESET to HOME here and learned the room (%s)" % (v, txt, (d2 or {}).get("room")))
                break
        else:
            log("POSE: was %s (%s) - reset to HOME, but the room was not learned in 20 s (keep the rover still)" % (v, txt))
    return True


def _warm_abandon():
    """Hand the start back (exit 99): stop the pre-spawned run_mission - it is still waiting and has sent nothing."""
    p_ = WARM["proc"]
    if p_ is not None and p_.poll() is None:
        p_.terminate()
        try:
            p_.wait(3)
        except subprocess.TimeoutExpired:
            p_.kill(); p_.wait(2)


def _pid_alive(pid):
    try:
        os.kill(pid, 0)
        return True
    except OSError:
        return False


def _warm_wait(a):
    """2026-11-22 WARM START. Pre-spawn run_mission (waiting before its PRE-FLIGHT), heartbeat DIR/ready, wait for
    DIR/go. Then send all output to the go's file and apply its env. Nothing moves before the go."""
    import json, threading
    d = os.path.abspath(a.warm)
    os.makedirs(d, exist_ok=True)
    try:                                  # 2026-12-01: a busy marker left by a crashed run - drop it if every pid is gone
        if not any(_pid_alive(int(x)) for x in open(os.path.join(d, "busy")).read().split()):
            os.remove(os.path.join(d, "busy"))
    except (OSError, ValueError):
        pass
    rm_go = os.path.join(d, "rm.go.%d" % os.getpid())
    if os.path.exists(rm_go):
        os.remove(rm_go)
    cmd = [sys.executable, "-u", "run_mission.py", "--target", TARGET, "--wait-go", rm_go]
    cmd += ["--run", "--no-return"] if a.run else ["--plan"]
    WARM["proc"] = subprocess.Popen(cmd, cwd=STACK, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
    WARM["rm_go"] = rm_go
    ready, go = os.path.join(d, "ready"), os.path.join(d, "go")
    stop = threading.Event()

    def beat():
        while not stop.is_set():
            try:
                with open(ready + ".tmp", "w") as f:
                    f.write("%d %s\n" % (os.getpid(), "run" if a.run else "plan"))
                os.replace(ready + ".tmp", ready)
            except OSError:
                pass
            stop.wait(1.0)
    _ready_mod()                          # 2026-12-02: loaded now, not at the go
    time.sleep(2.0)                       # let the pose watch + run_mission discover before saying "ready"
    th = threading.Thread(target=beat, daemon=True); th.start()
    log("WARM: pre-loaded (run_mission pid %d), waiting for Run M2" % WARM["proc"].pid)
    taken = go + ".taken.%d" % os.getpid()
    while True:
        if WARM["proc"].poll() is not None:
            stop.set()
            raise SystemExit("WARM: the pre-spawned run_mission exited (%s) - restarting" % WARM["proc"].returncode)
        try:
            os.rename(go, taken)          # atomic: only one warm process takes a go
            WARM["t_go"] = time.time()
            break
        except OSError:
            time.sleep(0.03)
    stop.set()
    try:
        os.remove(ready)
    except OSError:
        pass
    busy = os.path.join(d, "busy")       # 2026-12-01: "a mission is running" for fpms-mission-busy (Cortex BUSY, keep-prime)
    try:
        with open(busy + ".tmp", "w") as f:
            f.write("%d %d\n" % (os.getpid(), WARM["proc"].pid))
        os.replace(busy + ".tmp", busy)
        WARM["busy"] = busy
    except OSError:
        pass
    try:
        req = json.load(open(taken))
    except Exception:                     # noqa: BLE001
        req = {}
    try:
        os.remove(taken)
    except OSError:
        pass
    for k, v in (req.get("env") or {}).items():
        os.environ[str(k)] = str(v)
    out = req.get("out")
    if out:
        sys.stdout.flush(); sys.stderr.flush()
        fd = os.open(out, os.O_WRONLY | os.O_APPEND | os.O_CREAT, 0o644)
        os.dup2(fd, 1); os.dup2(fd, 2); os.close(fd)
        WARM["out"] = out
    log("WARM START: Run M2 taken - pre-loaded, no start-up wait")


def outbound(plan_only, watch=None):
    """Run the proven M2 outbound; stream its log; return what it reported."""
    cmd = [sys.executable, "-u", "run_mission.py", "--target", TARGET]
    cmd += ["--plan"] if plan_only else ["--run", "--no-return"]
    if WARM["proc"] is not None:
        # 2026-11-22 warm start: run_mission is already up and waiting - release it
        p = WARM["proc"]
        if WARM["t_go"] is not None:
            log("WARM: start checks took %.2f s after Run - the outbound starts now" % (time.time() - WARM["t_go"]))
        open(WARM["rm_go"], "w").close()
    else:
        p = subprocess.Popen(cmd, cwd=STACK, stdout=subprocess.PIPE,
                             stderr=subprocess.STDOUT, text=True, bufsize=1)
    legs, pose, sprayed, quiet = [], None, None, False
    real_starts, cur = {}, 0
    global PRE_SPOT_LIVE
    PRE_SPOT_LIVE, pre_wait = None, False
    for line in p.stdout:
        line = line.rstrip("\n")
        # 2026-11-22: the room-to-turn spot = the live pose right after THAT move (legs can be split by a re-plan)
        if "ROOM TO TURN:" in line:
            pre_wait = True
        elif pre_wait and cur == 0 and RX_MOVED.search(line) and watch is not None:
            pre_wait = False
            lp, t_lp = watch.now(), time.time()
            while lp is None and time.time() - t_lp < 1.5:
                time.sleep(0.1)
                lp = watch.now()
            if lp is not None:
                PRE_SPOT_LIVE = (round(lp[0]), round(lp[1]))
        mv = RX_MOVE.search(line)
        if mv:
            cur = int(mv.group(1))
        # the END of leg n (just after a STRAIGHT drive - the live pose has been
        # corrected all the way along it) is where leg n+1 starts. Taken here, not
        # at "MOVE n": that is printed right after a turn in place, before
        # fpms_pose has absorbed the turn's slide.
        if cur and RX_MOVED.search(line) and watch is not None:
            lp, t_lp = watch.now(), time.time()
            while lp is None and time.time() - t_lp < 1.5:     # 2026-11-21 audit: one missed read made the return blind
                time.sleep(0.1)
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
def _estop_settle(node, chassis, wait_s=3.0):
    """2026-11-21 audit: a NEW node must have discovered the /estop publisher (latched value delivered) before
    estop.blocking() means anything - arming clears the bridge's latch."""
    t0 = time.time()
    while time.time() - t0 < wait_s and node.count_publishers(R.ESTOP_TOPIC) == 0:
        chassis.pump(0.1)
    chassis.pump(0.5)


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
        if s is None:                     # 2026-11-21 audit: silent LiDAR was read as clear
            why = "BLOCKED: LiDAR silent (no scan for %.1f s) - stopping" % R.SCAN_STALE_S; break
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
    """reverse_patient, surviving a motor-link glitch. 2026-10-29 22:47 + 23:18: the spray pump's
    spike stopped motor commands reaching the board: "undocked 0 mm (stalled at 0 wheel-mm)".
    Wheels that did not turn AT ALL = the link, not an obstacle: wait, re-arm, try again."""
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
    # 2026-10-30: the CURRENT refill (arm filter, pump-pin log), not this 27 Oct copy's
    cur = os.path.expanduser("~/fpms_rover2")
    # 2026-12-02: _run_home, not _sp.call - a STOP here SIGKILLed the refill (no motor stop / disarm in its finally)
    return _run_home([sys.executable, "-u", os.path.join(cur, "scripts", "water_refill.py"), "--run", "--chain"],
                     cur, timeout=None)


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
        # 2026-12-02 step 1: the latched /estop and the Reset Pose publisher, held the whole time a warm M2 waits,
        # so the start needs no new ROS node (see _warm_release)
        from std_msgs.msg import Bool
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        self.estop_last, self.estop_ever = None, False
        self.node.create_subscription(Bool, "/estop", self._on_estop,
                                      QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                                 durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.reset_pub = self.node.create_publisher(String, "/fpms/pose/reset", 5)
        self.ex = SingleThreadedExecutor(); self.ex.add_node(self.node)
        self.th = threading.Thread(target=self._spin, daemon=True); self.th.start()

    def _spin(self):
        try:
            self.ex.spin()
        except Exception:
            pass

    def _on_estop(self, m):
        self.estop_last = bool(m.data)
        if m.data:                        # run_mission's EstopWatch latches for good on a True - so does this
            self.estop_ever = True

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
    if s is None:                         # 2026-11-21 audit: silent LiDAR was read as clear
        return "BLOCKED: LiDAR silent (no scan for %.1f s) - stopping" % R.SCAN_STALE_S
    lane = S.corridor_clear_mm(s.ranges, s.angle_min, s.angle_increment, s.range_max,
                               180.0, S.CORRIDOR_HALF_MM, 1500.0)
    if lane is not None and lane <= S.REAR_STOP_MM:
        return "BLOCKED: something %.0f mm behind in the lane" % lane
    n = rear_body_gap(s)
    if n is not None and n[0] < SIDE_MIN_MM:
        return "BLOCKED: body %.0f mm from something behind at %+.0f deg" % (n[0], n[1])
    return None


PRE_SPOT = None              # 2026-11-22: leg 1's real start when the room-to-turn move ran (set in main)
PRE_SPOT_LIVE = None         # 2026-11-22: the live pose right after the room-to-turn move (set in outbound)
PRE_SPOT_MIN_MM = 20.0       # leg 1 starting further than this from HOME = a room-to-turn move happened
PRE_SPOT_NEAR_MM = 60.0      # the last move counts as "the pre-move retraced" when it starts this close to that spot
PRE_SPOT_MAX_MM = 120.0      # ...and is no longer than this (M2_PRE_FWD_MM is 50)


HOME_HEADING_DEG = 90.0      # 2026-11-22: the heading the rover starts (and must end) on at HOME


PRE_FINAL_MAX_MM = 200.0     # 2026-11-22: straight-in along the HOME heading only from at most this far in front
HOME_SQUARE_FWD_MM = 75.0    # 2026-11-24: if the square-up turn is wall-blocked, nudge forward this far for room, then back

def _square_cw(h):
    # 2026-11-29: square up to +90 the SHORTEST way (minimal turn, least drift).
    d = G.diff_deg(90.0, h)
    return d  # 2026-11-29: SHORTEST way (force-right reverted: a forced-right spin drifted it off home, ended facing right)


def _axis_front(home, p):
    """mm in FRONT of HOME along the HOME heading."""
    h = math.radians(HOME_HEADING_DEG)
    return (p[0] - home[0]) * math.cos(h) + (p[1] - home[1]) * math.sin(h)


def _axis_side(home, p):
    """mm to the LEFT (+) / right (-) of the HOME line."""
    h = math.radians(HOME_HEADING_DEG)
    return -(p[0] - home[0]) * math.sin(h) + (p[1] - home[1]) * math.cos(h)


def _home_axis(home, p):
    """2026-11-22: where reversing STRAIGHT back along the HOME heading from p ends level with HOME."""
    h = math.radians(HOME_HEADING_DEG)
    back = (p[0] - home[0]) * math.cos(h) + (p[1] - home[1]) * math.sin(h)      # distance in front of HOME
    return (p[0] - back * math.cos(h), p[1] - back * math.sin(h))


# 2026-12-04 operator "the last r2 failed! why?? fix": the 16:06 sensor M2 sprayed but ended 62 mm BESIDE HOME
# ("back home NO", rc 1); the two before ended 48 and 57 mm off. The way home's last rear turn (-100 deg, 113 mm from HOME)
# moved the pose to 230 mm off (the turn in place pivots ahead of the scanner), the square-up fixes the HEADING only, and
# nothing corrected the side error. After the square-up, the LIVE pose now decides (same idea as m1_simple.park_fix):
PARK_OK_MM = 40.0            # parked = within this of HOME (back home YES is 60)
PARK_ROUNDS = 2
PARK_SETTLE_S = 1.2          # the turn's own scan fix lands ~1 s after it closes
PARK_SIDE_MIN_MM = 30.0      # a side error >= this: forward for room, angle toward HOME's line, drive, square, reverse in
PARK_ALONG_MIN_MM = 25.0     # an error along the heading >= this: straight forward / back onto HOME
PARK_ROOM_MM = 80.0          # the wall ~64 mm behind the body at HOME: room before any turn (HOME_SQUARE_FWD_MM is 75)
PARK_ANGLE_DEG = 35.0        # the side move is driven at this angle off +90 (small turns: small pivot shifts, and the
                             # turn back to +90 about the same centre cancels the first one's)
PARK_ANGLE_MAX_MM = 260.0    # longest angled move (a side error of ~150 mm)


def park_on_home(chassis, watch, turn, pose, p):
    """2026-12-04: after the square-up, put the SCANNER on HOME facing +90 using the live pose. Never refuses: a refused
    turn squares up and ends the fixing; no live pose = nothing done. Returns the final settled pose."""
    from fpms_rover2.motion import StraightDrive
    drive = StraightDrive(chassis, pose, log=log)
    home = G.HOME_XY
    for r in range(1, PARK_ROUNDS + 1):
        q = watch.settled(chassis, PARK_SETTLE_S)
        if q is None:
            log("  PARK FIX: no live pose - leaving it here")
            return p
        p = q
        d = G.dist_mm(p[:2], home)
        if abs(G.diff_deg(HOME_HEADING_DEG, p[2])) > 30.0:
            log("  PARK FIX: heading %+.1f is not squared - not fixing the position" % p[2])
            return p
        if d <= PARK_OK_MM:
            if r > 1:
                log("  PARK FIX: on HOME - (%.0f, %.0f) h %+.1f, %.0f mm" % (p[0], p[1], p[2], d))
            return p
        hr = math.radians(p[2])
        dx, dy = home[0] - p[0], home[1] - p[1]
        along = dx * math.cos(hr) + dy * math.sin(hr)          # + = HOME is ahead
        side = -dx * math.sin(hr) + dy * math.cos(hr)          # + = HOME is to the LEFT
        log("PARK FIX %d: (%.0f, %.0f) h %+.1f is %.0f mm off HOME - %.0f mm %s, %.0f mm %s"
            % (r, p[0], p[1], p[2], d, abs(along), "ahead" if along > 0 else "behind", abs(side),
               "left" if side > 0 else "right"))
        if abs(side) >= PARK_SIDE_MIN_MM:
            sgn = 1.0 if side > 0 else -1.0
            run = min(PARK_ANGLE_MAX_MM, abs(side) / math.sin(math.radians(PARK_ANGLE_DEG)))
            _, mv, why = drive.go(PARK_ROOM_MM, label="park fix: forward for room")
            log("  park fix: forward %.0f mm for room (%s)" % (mv, why))
            q = watch.settled(chassis, PARK_SETTLE_S) or p
            okt, _, whyt = turn.by(G.diff_deg(HOME_HEADING_DEG + sgn * PARK_ANGLE_DEG, q[2]),
                                   "park fix: angle %s toward HOME's line" % ("left" if sgn > 0 else "right"),
                                   allow_arc=False)
            if okt:
                _, mv, why = drive.go(run, label="park fix: across onto HOME's line")
                log("  park fix: %.0f of %.0f mm at %+.0f deg (%s)" % (mv, run, sgn * PARK_ANGLE_DEG, why))
            else:
                log("  park fix: the angle turn was refused (%s) - squaring up and stopping the fix" % whyt)
            q = watch.settled(chassis, PARK_SETTLE_S) or p
            okt2, _, why2 = turn.by(G.diff_deg(HOME_HEADING_DEG, q[2]), "park fix: square up", allow_arc=False)
            p = watch.settled(chassis, PARK_SETTLE_S) or q
            if not okt or not okt2:
                log("  park fix: square up %s - (%.0f, %.0f) h %+.1f" % ("ok" if okt2 else why2, p[0], p[1], p[2]))
                return p
        hr = math.radians(p[2])
        dx, dy = home[0] - p[0], home[1] - p[1]
        along = dx * math.cos(hr) + dy * math.sin(hr)
        if abs(along) >= PARK_ALONG_MIN_MM:
            kw = {"floor_half_mm": G.BODY_HALF_MM + 20.0} if along < 0 else {}
            _, mv, why = drive.go(abs(along), reverse=along < 0,
                                  label="park fix: %s onto HOME" % ("back" if along < 0 else "forward"), **kw)
            log("  park fix: %s %.0f of %.0f mm (%s)" % ("back" if along < 0 else "forward", mv, abs(along), why))
        elif abs(side) < PARK_SIDE_MIN_MM:
            break                                   # off by less than one drivable move - leave it
    p = watch.settled(chassis, PARK_SETTLE_S) or p
    log("  PARK FIX: done - (%.0f, %.0f) h %+.1f, %.0f mm from HOME" % (p[0], p[1], p[2], G.dist_mm(p[:2], home)))
    return p


def rear_body_only(chassis):
    """2026-11-22: the reverse guard for the room-to-turn move retraced into HOME - the BODY gap behind only."""
    s = chassis.scan()
    if s is None:
        return "BLOCKED: LiDAR silent (no scan for %.1f s) - stopping" % R.SCAN_STALE_S
    n = rear_body_gap(s)
    if n is not None and n[0] < SIDE_MIN_MM:
        return "BLOCKED: body %.0f mm from something behind at %+.0f deg" % (n[0], n[1])
    return None


# 2026-11-16 16:28 operator "STOP IT! NOTHING WAS BEHIND IT": one scan put "something 210 mm behind in the lane" on
# the way home; from 575 mm the LiDAR then saw NOTHING at that spot. A real obstacle is there scan after scan; a phantom
# (dust, a glint) is not. The LANE stop now needs REAR_CONFIRM_SCANS distinct scans in a row (~0.3 s, ~40 mm at reverse
# speed - the lane still stops ~60 mm before the body's back). The body-gap check (something touching-close) stays instant.
REAR_CONFIRM_SCANS = 3
_REAR = {"stamp": None, "n": 0}


def rear_safety_confirmed(chassis):
    s = chassis.scan()
    if s is None:                         # 2026-11-21 audit: silent LiDAR was read as clear
        return "BLOCKED: LiDAR silent (no scan for %.1f s) - stopping" % R.SCAN_STALE_S
    n = rear_body_gap(s)
    if n is not None and n[0] < SIDE_MIN_MM:
        return "BLOCKED: body %.0f mm from something behind at %+.0f deg" % (n[0], n[1])
    lane = S.corridor_clear_mm(s.ranges, s.angle_min, s.angle_increment, s.range_max,
                               180.0, S.CORRIDOR_HALF_MM, 1500.0)
    stamp = (s.header.stamp.sec, s.header.stamp.nanosec)
    if lane is not None and lane <= S.REAR_STOP_MM:
        if stamp != _REAR["stamp"]:
            _REAR["stamp"] = stamp
            _REAR["n"] += 1
        if _REAR["n"] >= REAR_CONFIRM_SCANS:
            return "BLOCKED: something %.0f mm behind in the lane (%d scans in a row)" % (lane, _REAR["n"])
        return None
    _REAR["n"] = 0
    _REAR["stamp"] = stamp
    return None


def line_path(a, b, step=10.0):
    """Points every `step` mm from a to b (arena mm) - the follower's format."""
    d = G.dist_mm(a, b)
    n = max(2, int(d / step) + 1)
    return [(a[0] + (b[0] - a[0]) * k / (n - 1), a[1] + (b[1] - a[1]) * k / (n - 1)) for k in range(n)]


def direct_line_clear(chassis, p, target):
    """True if no LiDAR return lies within DIRECT_CORRIDOR_MM of the straight line p -> target (the body
    reversing along it, plus margin). Points within 170 mm of the scanner are the rover itself."""
    s_ = chassis.scan()
    if s_ is None:
        return False, "no scan - keeping the elbow"
    x0, y0, h = p[0], p[1], math.radians(p[2])
    tx, ty = target
    dx, dy = tx - x0, ty - y0
    L = math.hypot(dx, dy)
    if L < 1.0:
        return False, "already at HOME"
    ux, uy = dx / L, dy / L
    worst = None
    for i, r in enumerate(s_.ranges):
        if not r or not (0.17 < r < min(s_.range_max, 3.0)):
            continue
        a_ = h + s_.angle_min + i * s_.angle_increment
        px, py = x0 + r * 1000.0 * math.cos(a_), y0 + r * 1000.0 * math.sin(a_)
        t = (px - x0) * ux + (py - y0) * uy
        if t < 0.0 or t > L + 150.0:
            continue
        off = abs((px - x0) * uy - (py - y0) * ux)
        if worst is None or off < worst:
            worst = off
    if worst is not None and worst < DIRECT_CORRIDOR_MM:
        return False, "line to HOME passes %.0f mm from something (need %.0f) - via the elbow" % (worst, DIRECT_CORRIDOR_MM)
    return True, "line to HOME clear (%s) - reversing STRAIGHT home, skipping the elbow" % (
        "nearest %.0f mm off it" % worst if worst is not None else "nothing near it")


def fillet_path(a, b, c, r_mm, step=10.0):
    """Polyline a -> b -> c (arena mm) with the corner at b rounded by radius r_mm (shrunk if a leg is
    too short). Returned in the follower's order: a first. Reversing along it from c ends at a."""
    def unit(p, q):
        d = G.dist_mm(p, q); return ((q[0] - p[0]) / d, (q[1] - p[1]) / d), d
    (u1, d1), (u2, d2) = unit(b, a), unit(b, c)          # from the corner out along each leg
    cosang = max(-1.0, min(1.0, u1[0] * u2[0] + u1[1] * u2[1]))
    ang = math.acos(cosang)                               # interior angle at b
    if ang > math.radians(170.0) or ang < math.radians(20.0):
        return line_path(a, b, step)[:-1] + line_path(b, c, step)
    t = r_mm / math.tan(ang / 2.0)
    t = min(t, 0.45 * d1, 0.45 * d2)
    r = t * math.tan(ang / 2.0)
    t1 = (b[0] + u1[0] * t, b[1] + u1[1] * t)            # on leg b->a
    t2 = (b[0] + u2[0] * t, b[1] + u2[1] * t)            # on leg b->c
    bis = (u1[0] + u2[0], u1[1] + u2[1]); bl = math.hypot(*bis)
    h = r / math.sin(ang / 2.0)
    o = (b[0] + bis[0] / bl * h, b[1] + bis[1] / bl * h)  # arc centre
    a1, a2 = math.atan2(t1[1] - o[1], t1[0] - o[0]), math.atan2(t2[1] - o[1], t2[0] - o[0])
    da = (a2 - a1 + math.pi) % (2 * math.pi) - math.pi
    n = max(2, int(abs(da) * r / step) + 1)
    arc = [(o[0] + r * math.cos(a1 + da * k / (n - 1)), o[1] + r * math.sin(a1 + da * k / (n - 1))) for k in range(n)]
    return line_path(a, t1, step)[:-1] + arc[:-1] + line_path(t2, c, step)


def _fillet_corner(a, b, c, r_mm, fa, fc, step=10.0):
    """Corner a -> b -> c rounded (radius r_mm, shrunk to fa of |ab| and fc of |bc|). Follower order: a first."""
    def unit(p, q):
        d = G.dist_mm(p, q); return ((q[0] - p[0]) / d, (q[1] - p[1]) / d), d
    (u1, d1), (u2, d2) = unit(b, a), unit(b, c)
    ang = math.acos(max(-1.0, min(1.0, u1[0] * u2[0] + u1[1] * u2[1])))
    if ang > math.radians(170.0) or ang < math.radians(20.0):
        return line_path(a, b, step)[:-1] + line_path(b, c, step)
    t = min(r_mm / math.tan(ang / 2.0), fa * d1, fc * d2)
    r = t * math.tan(ang / 2.0)
    t1 = (b[0] + u1[0] * t, b[1] + u1[1] * t); t2 = (b[0] + u2[0] * t, b[1] + u2[1] * t)
    bis = (u1[0] + u2[0], u1[1] + u2[1]); bl = math.hypot(*bis); h = r / math.sin(ang / 2.0)
    o = (b[0] + bis[0] / bl * h, b[1] + bis[1] / bl * h)
    a1, a2 = math.atan2(t1[1] - o[1], t1[0] - o[0]), math.atan2(t2[1] - o[1], t2[0] - o[0])
    da = (a2 - a1 + math.pi) % (2 * math.pi) - math.pi
    n = max(2, int(abs(da) * r / step) + 1)
    arc = [(o[0] + r * math.cos(a1 + da * k / (n - 1)), o[1] + r * math.sin(a1 + da * k / (n - 1))) for k in range(n)]
    return line_path(a, t1, step)[:-1] + arc[:-1] + line_path(t2, c, step)


def hook_home_path(home, elbow, q, r_hook=None, r_elbow=None, home_h=90.0, step=10.0):
    """HOME -> (arc tangent to home_h at HOME, curving toward the elbow) -> straight to the elbow ->
    rounded elbow -> q. Follower order: HOME first, so reversing along it from q ARRIVES at HOME on the
    axis. Returns (path, swing deg) or (None, why)."""
    r_hook = HOOK_R_MM if r_hook is None else r_hook
    r_elbow = SMOOTH_R_MM if r_elbow is None else r_elbow
    H = math.radians(home_h)
    f = (math.cos(H), math.sin(H)); nl = (-math.sin(H), math.cos(H))
    ex, ey = elbow[0] - home[0], elbow[1] - home[1]
    side = 1.0 if ex * nl[0] + ey * nl[1] > 0 else -1.0
    c = (home[0] + side * r_hook * nl[0], home[1] + side * r_hook * nl[1])

    def at(th):                                    # point and heading after turning th rad round the arc
        ca, sa = math.cos(side * th), math.sin(side * th)
        vx, vy = home[0] - c[0], home[1] - c[1]
        return (c[0] + vx * ca - vy * sa, c[1] + vx * sa + vy * ca), H + side * th

    def cross(th):
        (px, py), hh = at(th)
        return math.cos(hh) * (elbow[1] - py) - math.sin(hh) * (elbow[0] - px)
    lo, hi = 0.0, math.radians(HOOK_MAX_DEG)
    f0, f1 = cross(lo), cross(hi)
    if f0 == 0.0 or f0 * f1 > 0:
        return None, "the elbow is not reachable with a %.0f deg hook" % HOOK_MAX_DEG
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if cross(mid) * f0 > 0:
            lo = mid
        else:
            hi = mid
    th = 0.5 * (lo + hi)
    if math.degrees(th) < 3.0:
        return None, "the elbow is already on the HOME axis - no hook needed"
    A, hh = at(th)
    if (elbow[0] - A[0]) * math.cos(hh) + (elbow[1] - A[1]) * math.sin(hh) < 100.0:
        return None, "the elbow is too close to HOME to hook"
    n = max(2, int(r_hook * th / step) + 1)
    arc = [at(th * k / (n - 1))[0] for k in range(n)]
    return arc[:-1] + _fillet_corner(A, elbow, q, r_elbow, 0.45, ELBOW_Q_FRAC, step), math.degrees(th)


def path_clearance(chassis, p, path):
    """Nearest LiDAR return (mm) to any point of the path, from the scan at pose p. None = no scan.
    Returns within 170 mm of the scanner are the rover itself."""
    s_ = chassis.scan()
    if s_ is None:
        return None
    x0, y0, h = p[0], p[1], math.radians(p[2])
    pts = path[::2]
    worst = 1e9
    for i, r in enumerate(s_.ranges):
        if not r or not (0.17 < r < min(s_.range_max, 3.0)):
            continue
        a_ = h + s_.angle_min + i * s_.angle_increment
        px, py = x0 + r * 1000.0 * math.cos(a_), y0 + r * 1000.0 * math.sin(a_)
        for (x, y) in pts:
            d = (px - x) ** 2 + (py - y) ** 2
            if d < worst:
                worst = d
    return math.sqrt(worst)


def fillet_poly(pts, r_mm, step=10.0):
    """Polyline pts[0] -> ... -> pts[-1] with every inner corner rounded (radius r_mm, shrunk where a leg is
    short). Follower order: pts[0] first (the reverse ends there)."""
    if len(pts) < 3:
        return line_path(pts[0], pts[-1], step)
    out, cur = [], pts[0]
    for i in range(1, len(pts) - 1):
        a, b, c = pts[i - 1], pts[i], pts[i + 1]
        d1, d2 = G.dist_mm(b, a), G.dist_mm(b, c)
        u1 = ((a[0] - b[0]) / d1, (a[1] - b[1]) / d1); u2 = ((c[0] - b[0]) / d2, (c[1] - b[1]) / d2)
        ang = math.acos(max(-1.0, min(1.0, u1[0] * u2[0] + u1[1] * u2[1])))
        if ang > math.radians(170.0) or ang < math.radians(20.0):
            out += line_path(cur, b, step)[:-1]; cur = b; continue
        t = min(r_mm / math.tan(ang / 2.0), 0.45 * d1, 0.45 * d2)
        r = t * math.tan(ang / 2.0)
        t1 = (b[0] + u1[0] * t, b[1] + u1[1] * t); t2 = (b[0] + u2[0] * t, b[1] + u2[1] * t)
        bis = (u1[0] + u2[0], u1[1] + u2[1]); bl = math.hypot(*bis); h = r / math.sin(ang / 2.0)
        o = (b[0] + bis[0] / bl * h, b[1] + bis[1] / bl * h)
        a1, a2 = math.atan2(t1[1] - o[1], t1[0] - o[0]), math.atan2(t2[1] - o[1], t2[0] - o[0])
        da = (a2 - a1 + math.pi) % (2 * math.pi) - math.pi
        n = max(2, int(abs(da) * r / step) + 1)
        out += line_path(cur, t1, step)[:-1]
        out += [(o[0] + r * math.cos(a1 + da * k / (n - 1)), o[1] + r * math.sin(a1 + da * k / (n - 1))) for k in range(n - 1)]
        cur = t2
    return out + line_path(cur, pts[-1], step)


def _recovered_after_pump(chassis, log, wait_s=POST_SPRAY_RECOVER_S):
    """2026-11-25: the spray/refill pump's spike resets the motor board + LiDAR over USB. True once a fresh scan proves
    they recovered; False if not within wait_s (driving then would be blind - it overshot the arena on the refill)."""
    if chassis.fresh_scan(timeout=1.0) is not None:
        return True
    log("  waiting up to %.0f s for the motor board + LiDAR to recover from the pump spike..." % wait_s)
    t = time.time()
    while time.time() - t < wait_s:
        if chassis.fresh_scan(timeout=1.0) is not None:
            log("  recovered (fresh scan)")
            return True
        chassis.pump(0.3)
    return False


def retrace_live(watch, waypoints):
    """Closed-loop way home through the REAL leg starts: each leg is FOLLOWED
    backwards on the live pose (scurve.follow reverse - pure pursuit, the
    controller that brings M1 back within ~13 mm of its line), one turn in
    place at each elbow, square up at HOME. 2026-10-26 run 3: the first
    closed-loop version reversed in 300 mm pieces with a 2.5 s settle around
    each - it got home (22 mm) but took 100 s of stop-start ("horrible")."""
    import scurve
    p0 = watch.now()
    if p0 is None:                        # 2026-11-21 audit: stale pose = TypeError here, before anything moved
        log("WAY HOME: no live pose right now - not driving home (carry me home, press Reset Pose)")
        return False, None
    node = R.RoverNode(); chassis = R.Chassis(node, log=log)
    act = R.Actuators(node, log=log)
    pose = PoseEstimator(xy=p0[:2], heading_deg=p0[2])
    chassis.pump(1.0)
    _estop_settle(node, chassis)
    try:
        if node.estop.blocking():
            log("ESTOP LATCHED - not driving home"); return False, None
        if not act.arm(True):
            return False, None
        if not _recovered_after_pump(chassis, log):
            log("WAY HOME: the motor board / LiDAR did NOT recover after the spray (pump USB spike) - NOT driving home "
                "blind. Carry me to HOME facing forward, then press Reset Pose.")
            return False, None
        turn = StrongTurn(chassis, pose, log=log)
        log("UNDOCK: straight back %.0f mm before turning" % UNDOCK_MM)
        moved, why = undock(chassis, act, log, UNDOCK_MM)
        log("  undocked %.0f mm (%s)" % (moved, why))
        if str(why).startswith("BLOCKED"):
            # 2026-11-24 operator: the blocker behind was a PERSON (Alex stepped in). Wait for them to move; if they do,
            # finish backing out; if they stay, route around below - never just strand (M1 22:45 stranded 1.1 m out).
            log("  undock blocked behind - waiting up to %.0f s for it to move (it may be someone standing there)" % UNDOCK_WAIT_S)
            if wait_clear(chassis, UNDOCK_WAIT_S):
                mv2, why = undock(chassis, act, log, max(20.0, UNDOCK_MM - moved))
                moved += mv2
                log("  it cleared - undocked %.0f mm more (%s)" % (mv2, why))
        if why != "completed":
            # 2026-11-20 booth 18:44: the straight undock lane is blocked (a person who stayed, or the maple 74 mm off
            # the back corner). Turn the REAR toward the elbow (away from it) and reverse along the route, not give up.
            if str(why).startswith("BLOCKED") and len(waypoints) >= 1:
                log("  still blocked behind after waiting - routing around it (rear toward the route)")
            else:
                return False, watch.settled(chassis)
        # 2026-11-13 operator: "return took some time" (32 s: stop at the elbow + a 71 deg turn there).
        # If the LiDAR sees the straight line to HOME clear, reverse straight home and skip the elbow.
        if DIRECT_HOME and len(waypoints) > 1:
            p0 = watch.settled(chassis)
            okd, whyd = direct_line_clear(chassis, p0, waypoints[-1]) if p0 is not None else (False, "no live pose")
            log("DIRECT HOME? %s" % whyd)
            if okd:
                # 2026-11-22: keep the room-to-turn spot - the last move into HOME is the pre-move retraced
                waypoints = waypoints[-2:] if (PRE_SPOT is not None and len(waypoints) >= 2
                                               and tuple(waypoints[-2]) == PRE_SPOT) else [waypoints[-1]]
        # 2026-11-13 operator "return took some time": ONE smooth reverse through the elbow (rounded corner,
        # like M1's way back) instead of stop - 71 deg turn - stop. Any failure that is not a person behind
        # falls back to the stop-and-turn legs below, from wherever it is.
        if SMOOTH_HOME and len(waypoints) == 2:
            p = watch.settled(chassis)
            if p is not None:
                elbow, home = waypoints
                want = G.norm_deg(G.bearing_deg(p[:2], elbow) + 180.0)
                dturn = G.diff_deg(want, p[2])
                okt = True
                if abs(dturn) > 12.0:
                    okt, _, whyt = turn.by(dturn, "rear toward the elbow", force=FORCE_HOME_TURNS)
                    if not okt:
                        log("  smooth home: could not line up (%s) - the stop-and-turn way" % whyt)
                if okt:
                    q = watch.settled(chassis) or p
                    # 2026-11-13 operator "fix the square up": the curve ended at HOME heading +133 and then turned
                    # 43 deg in place. End the path with a STRAIGHT run up the HOME axis (from SMOOTH_FINAL_MM in
                    # front of HOME) so it arrives facing forward.
                    ax = (home[0], home[1] + SMOOTH_FINAL_MM)
                    if SMOOTH_FINAL_MM > 0 and G.dist_mm(ax, elbow) > 150.0 and elbow[1] > ax[1]:
                        path = fillet_poly([home, ax, elbow, q[:2]], SMOOTH_R_MM)
                    else:
                        path = fillet_path(home, elbow, q[:2], SMOOTH_R_MM)
                    hooked = False
                    if HOOK_HOME:
                        hp, info = hook_home_path(home, elbow, q[:2])
                        if hp is None:
                            log("HOOK HOME: not used (%s)" % info)
                        else:
                            c_old, c_new = path_clearance(chassis, q, path), path_clearance(chassis, q, hp)
                            if c_old is None or c_new is None:
                                log("HOOK HOME: not used (no LiDAR scan to check it)")
                            elif c_new >= min(c_old, DIRECT_CORRIDOR_MM) - HOOK_MARGIN_MM:
                                log("HOOK HOME: curving onto the HOME axis (%.0f deg hook) - nearest thing %.0f mm "
                                    "(old path %.0f mm)" % (info, c_new, c_old))
                                path, hooked = hp, True
                            else:
                                log("HOOK HOME: not used - it passes %.0f mm from something, the old path %.0f mm"
                                    % (c_new, c_old))
                    log("SMOOTH HOME: one reverse through the elbow (%.0f, %.0f), corner radius %.0f mm, %d points%s"
                        % (elbow[0], elbow[1], SMOOTH_R_MM, len(path), ", arriving on the HOME axis" if hooked else ""))
                    okf, whyf, done, _ = scurve.follow(chassis, node, path, log, reverse=True,
                                                       safety=lambda: rear_safety_confirmed(chassis),
                                                       frame=(0.0, 0.0, 0.0))
                    log("  smooth home: %s (%.0f mm)" % ("ok" if okf else whyf, done))
                    if okf:
                        waypoints = []
                    else:
                        log("  smooth home did not finish - the stop-and-turn way from here")
                        # 2026-11-16 16:28: it then drove BACK to the elbow it had already passed (a 168 deg turn beside
                        # the obstacle). Once the smooth reverse got past the elbow, only HOME is left.
                        je = min(range(len(path)), key=lambda i: G.dist_mm(path[i], elbow))
                        to_elbow = sum(G.dist_mm(path[i], path[i + 1]) for i in range(je, len(path) - 1))
                        if done >= to_elbow - 30.0:
                            log("  already past the elbow (%.0f of %.0f mm) - straight to HOME from here" % (done, to_elbow))
                            waypoints = [home]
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
            # 2026-11-22: the last move from the room-to-turn spot into HOME = the pre-move retraced: face the HOME
            # heading HERE (room to turn) and reverse straight back along it - never square up beside the wall
            pre_final = (last and PRE_SPOT is not None and wi > 0 and tuple(waypoints[wi - 1]) == PRE_SPOT
                         and abs(_axis_side(target, p)) <= HOME_OK_MM and 0.0 < _axis_front(target, p) <= PRE_FINAL_MAX_MM)
            if last and PRE_SPOT is not None and not pre_final:
                log("  (not the straight-in: %.0f mm beside the HOME line, %.0f mm in front of HOME)"
                    % (_axis_side(target, p), _axis_front(target, p)))
            if pre_final:
                want = HOME_HEADING_DEG
            dturn = G.diff_deg(want, p[2])
            log("TO %s (%.0f, %.0f): live pose (%.0f, %.0f) h %+.1f, %.0f mm, rear turn %+.1f"
                % (label, target[0], target[1], p[0], p[1], p[2], d, dturn))
            if abs(dturn) > 150.0:
                log("TO %s: rear turn %+.0f deg is impossibly large = a FLIPPED/bad pose. STOPPING rather than spinning. Reset Pose and re-run." % (label, dturn))
                return False, watch.settled(chassis)
            if abs(dturn) > 3.0:
                okt, _, whyt = turn.by(dturn, "rear toward %s" % label, force=FORCE_HOME_TURNS)
                # 2026-11-13: M2 at 200 mm undocked 153 mm and sat 32 mm beside the obstacle - the first turn home
                # was refused and it stopped 741 mm from HOME. Back STRAIGHT out further (away from the dock side)
                # and try the turn again before giving up.
                for back_try in range(1, TURN_BACKOFF_TRIES + 1):
                    if okt:
                        break
                    log("  turn refused (%s) - backing straight out %.0f mm more for room (%d/%d)"
                        % (whyt, TURN_BACKOFF_MM, back_try, TURN_BACKOFF_TRIES))
                    bm, bwhy = reverse_patient(chassis, TURN_BACKOFF_MM)
                    log("  backed %.0f mm (%s)" % (bm, bwhy))
                    p = watch.settled(chassis)
                    if p is None:
                        break
                    want = G.norm_deg(G.bearing_deg(p[:2], target) + 180.0)
                    dturn = G.diff_deg(want, p[2])
                    okt, _, whyt = turn.by(dturn, "rear toward %s (after backing %d)" % (label, back_try), force=FORCE_HOME_TURNS)
                if not okt:
                    log("  TURN STOPPED: %s" % whyt); return False, watch.settled(chassis)
                p = watch.settled(chassis)
                if p is None:
                    log("  LIVE POSE LOST after the turn - stopping here"); return False, None
            # the follower reverses along the line target <- here (frame = arena: mm, rad)
            path = line_path(_home_axis(target, p) if pre_final else target, p[:2])
            # 2026-11-22: the last move from the room-to-turn spot into HOME is the space the rover drove OUT of; the
            # 225 mm lane check cannot pass the booth wall 64 mm behind the body. Guard it by the BODY gap (40 mm).
            body_only = pre_final
            if body_only:
                log("  into HOME along the room-to-turn move (%.0f mm): watching the BODY gap behind, not the lane" % d)
            guard = (lambda: rear_body_only(chassis)) if body_only else (lambda: rear_safety(chassis))
            for attempt in range(1 + BLOCKED_RETRIES):
                okf, whyf, done, _ = scurve.follow(chassis, node, path, log, reverse=True,
                                                   safety=guard, frame=(0.0, 0.0, 0.0))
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
                path = line_path(_home_axis(target, q) if pre_final else target, q[:2])
        p = watch.settled(chassis)
        global CHAIN_REFILL
        if p is not None and G.dist_mm(p[:2], G.HOME_XY) <= HOME_OK_MM and refill_wanted(log):
            CHAIN_REFILL = True               # no square-up: the refill turns straight to the bowl
            return True, p
        if p is not None and abs(G.diff_deg(90.0, p[2])) > 120.0:
            log("SQUARE-UP SKIPPED: heading %+.1f needs %+.0f deg to +90 = a FLIPPED/bad pose; NOT spinning (rover reversed into HOME facing ~forward). Reset Pose if it is off." % (p[2], G.diff_deg(90.0, p[2])))
        elif p is not None and abs(G.diff_deg(90.0, p[2])) > 2.0:
            log("SQUARE UP to +90.0 (live heading %+.1f)" % p[2])
            okt, _, whyt = turn.by(_square_cw(p[2]), "square up (right)", allow_arc=False)
            p = watch.settled(chassis) or p
            if not okt or abs(G.diff_deg(90.0, p[2])) > 2.0:
                # 2026-11-24 operator: the wall behind HOME blocks the in-place turn. Make room forward, turn, reverse back.
                from fpms_rover2.motion import StraightDrive
                drive = StraightDrive(chassis, pose, log=log)
                log("  in-place turn blocked (%s) - forward %.0f mm for room, then back onto HOME" % (whyt, HOME_SQUARE_FWD_MM))
                _, mv, whyf = drive.go(HOME_SQUARE_FWD_MM, label="square-up: forward for room")
                log("  forward %.0f mm (%s)" % (mv, whyf))
                q = watch.settled(chassis) or p
                okt2, _, why2 = turn.by(_square_cw(q[2]), "square up (with room, right)", allow_arc=False)
                log("  turned to +90: %s" % ("ok" if okt2 else why2))
                if mv > 5.0:
                    _, back, whyb = drive.go(mv, reverse=True, label="square-up: back onto HOME",
                                             floor_half_mm=G.BODY_HALF_MM + 20.0)
                    log("  reversed %.0f mm back onto HOME (%s)" % (back, whyb))
                p = watch.settled(chassis) or p
                if abs(G.diff_deg(90.0, p[2])) > 2.0:
                    log("  still %+.1f deg off - carry me onto HOME facing forward" % G.diff_deg(90.0, p[2]))
                else:
                    log("  square: facing %+.1f, %.0f mm from HOME" % (p[2], G.dist_mm(p[:2], G.HOME_XY)))
        if p is not None and abs(G.diff_deg(90.0, p[2])) <= 120.0:
            p = park_on_home(chassis, watch, turn, pose, p)     # 2026-12-04: the side error too, on the live pose
        return True, p
    finally:
        try:
            chassis.stop(); act.arm(False)
        except Exception:
            pass
        node.destroy_node()

SMOOTH_PATH_FILE = os.path.expanduser("~/.fpms_m2_smooth_path.json")
SMOOTH_REAR_STOP_MM = 60.0


def load_smooth_path(since):
    """The path the smooth outbound drove THIS run (written after `since`), or None."""
    import json
    try:
        d = json.load(open(SMOOTH_PATH_FILE))
    except Exception:                                        # noqa: BLE001
        return None
    if float(d.get("t", 0)) < since or len(d.get("path", [])) < 5:
        return None
    return [(float(x), float(y)) for x, y in d["path"]]


def smooth_return(watch, path):
    """2026-11-20 19:11 (operator: "too wide of a return, and hit lake"): back along the SAME curve the outbound drove,
    pure pursuit in reverse on the live pose (Rover 1's way home), then square up on HOME. The rear is watched by the
    BODY gap behind (the path passes the obstacle at the planned 85 mm, so a wide lane check would stop on it)."""
    import scurve
    p0 = watch.now()
    if p0 is None:                        # 2026-11-21 audit: stale pose = TypeError here, before anything moved
        log("WAY HOME: no live pose right now - not driving home (carry me home, press Reset Pose)")
        return False, None
    node = R.RoverNode(); chassis = R.Chassis(node, log=log)
    act = R.Actuators(node, log=log)
    pose = PoseEstimator(xy=p0[:2], heading_deg=p0[2])
    chassis.pump(1.0)
    _estop_settle(node, chassis)
    try:
        if node.estop.blocking():
            log("ESTOP LATCHED - not driving home"); return False, None
        if not act.arm(True):
            return False, None
        if not _recovered_after_pump(chassis, log):
            log("WAY HOME: the motor board / LiDAR did NOT recover after the spray (pump USB spike) - NOT driving home "
                "blind. Carry me to HOME facing forward, then press Reset Pose.")
            return False, None
        turn = StrongTurn(chassis, pose, log=log)
        p = watch.settled(chassis)
        if p is None:
            return False, None
        k = max(0, len(path) - 21)
        end_b = G.bearing_deg(path[k], path[-1])          # the heading the outbound arrived with
        d = G.diff_deg(end_b, p[2])
        if abs(d) > 12.0:
            log("SMOOTH HOME: nose back onto the path's line first (%+.1f deg)" % d)
            turn.by(d, "back onto the path line", force=FORCE_HOME_TURNS)

        def rear_guard():
            s = chassis.scan()
            if s is None:                 # 2026-11-21 audit: silent LiDAR was read as clear
                return "BLOCKED: LiDAR silent (no scan for %.1f s) - stopping" % R.SCAN_STALE_S
            n = rear_body_gap(s)
            if n is not None and n[0] < SMOOTH_REAR_STOP_MM:
                return "BLOCKED: body %.0f mm from something behind at %+.0f deg" % (n[0], n[1])
            return None
        length = sum(G.dist_mm(path[i], path[i + 1]) for i in range(len(path) - 1))
        log("SMOOTH HOME: reversing along the outbound curve (%.0f mm)" % length)
        okf, whyf, done, _ = scurve.follow(chassis, node, path, log, reverse=True, safety=rear_guard,
                                           frame=(0.0, 0.0, 0.0))
        log("  smooth home: %s (%.0f of %.0f mm)" % ("ok" if okf else whyf, done, length))
        p = watch.settled(chassis)
        if not okf and str(whyf).startswith("BLOCKED"):
            return False, p
        global CHAIN_REFILL
        if p is not None and G.dist_mm(p[:2], G.HOME_XY) <= HOME_OK_MM and refill_wanted(log):
            CHAIN_REFILL = True
            return True, p
        if p is not None and abs(G.diff_deg(90.0, p[2])) > 120.0:
            log("SQUARE-UP SKIPPED: heading %+.1f needs %+.0f deg to +90 = a FLIPPED/bad pose; NOT spinning (rover reversed into HOME facing ~forward). Reset Pose if it is off." % (p[2], G.diff_deg(90.0, p[2])))
        elif p is not None and abs(G.diff_deg(90.0, p[2])) > 2.0:
            log("SQUARE UP to +90.0 (live heading %+.1f)" % p[2])
            okt, _, whyt = turn.by(_square_cw(p[2]), "square up (right)", allow_arc=False)
            p = watch.settled(chassis) or p
            if not okt or abs(G.diff_deg(90.0, p[2])) > 2.0:
                # 2026-11-24 operator: the wall behind HOME blocks the in-place turn. Make room forward, turn, reverse back.
                from fpms_rover2.motion import StraightDrive
                drive = StraightDrive(chassis, pose, log=log)
                log("  in-place turn blocked (%s) - forward %.0f mm for room, then back onto HOME" % (whyt, HOME_SQUARE_FWD_MM))
                _, mv, whyf = drive.go(HOME_SQUARE_FWD_MM, label="square-up: forward for room")
                log("  forward %.0f mm (%s)" % (mv, whyf))
                q = watch.settled(chassis) or p
                okt2, _, why2 = turn.by(_square_cw(q[2]), "square up (with room, right)", allow_arc=False)
                log("  turned to +90: %s" % ("ok" if okt2 else why2))
                if mv > 5.0:
                    _, back, whyb = drive.go(mv, reverse=True, label="square-up: back onto HOME",
                                             floor_half_mm=G.BODY_HALF_MM + 20.0)
                    log("  reversed %.0f mm back onto HOME (%s)" % (back, whyb))
                p = watch.settled(chassis) or p
                if abs(G.diff_deg(90.0, p[2])) > 2.0:
                    log("  still %+.1f deg off - carry me onto HOME facing forward" % G.diff_deg(90.0, p[2]))
                else:
                    log("  square: facing %+.1f, %.0f mm from HOME" % (p[2], G.dist_mm(p[:2], G.HOME_XY)))
        if p is not None and abs(G.diff_deg(90.0, p[2])) <= 120.0:
            p = park_on_home(chassis, watch, turn, pose, p)     # 2026-12-04: the side error too, on the live pose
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
        if not _recovered_after_pump(chassis, log):
            log("WAY HOME: the motor board / LiDAR did NOT recover after the spray (pump USB spike) - NOT driving home "
                "blind. Carry me to HOME facing forward, then press Reset Pose.")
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
            okt, got, why = turn.by(_square_cw(pose.heading), "square up (right)", allow_arc=False)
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
    ap.add_argument("--target", default="M2", help="2026-11-22: the zone to drive to (M1 uses M2's planner)")
    ap.add_argument("--warm", metavar="DIR", default=None,
                    help="2026-11-22 warm start: pre-load and wait for DIR/go (see m2_warm_client.py)")
    ap.add_argument("--return-from", metavar="X,Y,H",
                    help="skip the outbound: the rover is at X,Y heading H (arena)")
    ap.add_argument("--legs", metavar="X1,Y1;X2,Y2",
                    help="with --return-from: the leg start points, in order")
    a = ap.parse_args()
    global TARGET
    TARGET = a.target
    if a.return_from:
        x, y, h = (float(v) for v in a.return_from.split(","))
        legs = [{"n": i, "mm": 0.0, "bearing": 0.0, "start": tuple(float(v) for v in pt.split(","))}
                for i, pt in enumerate(a.legs.split(";"), 1)]
        log("M2 RETURN ONLY from (%.0f, %.0f) heading %+.1f, retracing %d leg(s)" % (x, y, h, len(legs)))
        ok, p = retrace(legs, (x, y, h))
        home = G.dist_mm(p.xy, G.HOME_XY)
        log(TARGET + " DONE: sprayed True, back home %s - finished (%.0f, %.0f) heading %+.1f, %.0f mm from HOME"
            % ("YES" if ok and home <= HOME_OK_MM else "NO", p.xy[0], p.xy[1], p.heading, home))
        return 0 if ok else 1
    log("M2 STEP BY STEP: 1) proven outbound  2) the way home, closed-loop on the live pose")
    rclpy.init()
    signal.signal(signal.SIGTERM, _sigterm_to_interrupt)
    watch = PoseWatch()
    if a.warm:
        _warm_wait(a)                    # 2026-11-22: pre-loaded - returns at the operator's Run M2
    try:
        if a.warm and not _warm_release(watch):
            log("WARM: handing this start to the normal start-up (exit 99)")
            _warm_abandon()
            return 99
        rc = _m2(a, watch)
        return _never_strand(a, watch, rc)
    finally:
        watch.close()
        rclpy.try_shutdown()


NOFIX_WAIT_S = 20.0           # 2026-12-02 step 6: no live fix at the go -> wait this long for fpms_pose, then run anyway


STOP_MARK = "/tmp/fpms-operator-stop"     # 2026-12-02: Cortex STOP / `rover2 stop` touch it BEFORE the SIGTERMs
STOP_MARK_S = 120.0                        # = Cortex STOP_HOLD_S


def operator_stop_age():
    """Seconds since the operator last pressed STOP (the marker's age), or None if not in the last STOP_MARK_S."""
    try:
        age = time.time() - os.stat(STOP_MARK).st_mtime
    except OSError:
        return None
    return age if age < STOP_MARK_S else None


def _off_home(lp):
    return G.dist_mm(lp[:2], G.HOME_XY) > 150.0 or abs(G.diff_deg(lp[2], 90.0)) > 15.0


def _run_home(cmd, cwd, env=None, timeout=150):
    """2026-12-02: run the drive home; never SIGKILL it. subprocess.call() answers a STOP (KeyboardInterrupt) or its
    timeout with SIGKILL - the child's finally (motor stop + DISARM) never ran, only the bridge's 0.7 s deadman. Here
    the child gets SIGTERM = its own STOP path, 5 s to finish, and only then a kill."""
    import subprocess
    p = subprocess.Popen(cmd, cwd=cwd, env=env)
    try:
        return p.wait(timeout=timeout)
    except BaseException as e:                 # TimeoutExpired, KeyboardInterrupt (STOP)
        try:
            p.terminate()
            p.wait(5)
        except BaseException:                  # noqa: BLE001
            p.kill()
        if isinstance(e, subprocess.TimeoutExpired):
            return 124
        raise


def _go_home_first(auto=False):
    """2026-12-02 step 6: a start off HOME is never refused - drive onto HOME with M1 SIMPLE (A* legs in reverse,
    square up to +90), in its own process (it arms and disarms the bridge itself), then carry on.
    auto=True (the never-strand drive home after a failed run): FPMS_AUTO_HOME=1 makes m1_simple refuse by itself
    if the operator pressed STOP in the last STOP_MARK_S - it checks the marker again as it starts."""
    cmd = [sys.executable, "-u", os.path.join(STACK, "scripts", "m1_simple.py"), "--run", "--to-home"]
    env = dict(os.environ, FPMS_AUTO_HOME="1") if auto else None
    sys.stdout.flush()
    rc = _run_home(cmd, STACK, env=env)
    log("TO HOME first: finished (exit %s)" % rc)
    time.sleep(1.0)                       # a fresh live pose after the park
    return rc


def _never_strand(a, watch, rc):
    """2026-12-02 operator ("check all code for any errors that stop it from moving - I don't want any"): a failed
    outbound or way home (no live pose, the board slow after the pump, a refused turn, a blocked leg) used to leave the
    rover where it stopped. Now it finishes with M1 SIMPLE's A* drive home.
    NEVER after STOP (10-26: M2 drove home after the operator pressed STOP): Cortex STOP is SIGTERM -> KeyboardInterrupt,
    which never reaches here - and because the outbound child can die a moment before this process, the STOP marker
    (touched before the SIGTERMs) is checked here AND again by the drive home as it starts. A latched e-stop: no."""
    if not a.run or rc in (0, 99):
        return rc
    age = operator_stop_age()
    if age is not None:
        log(TARGET + ": the operator pressed STOP %.0f s ago - NOT driving home by myself" % age)
        return rc
    if watch.estop_ever or watch.estop_last or rc == 3:
        # arming clears the bridge's latch (run_mission 11-21): after ANY e-stop this run, never arm by myself
        log(TARGET + ": the e-stop was pressed during this run - NOT driving home by myself")
        return rc
    lp = watch.now()
    if lp is not None and not _off_home(lp):
        return rc
    log("")
    log(TARGET + ": the run ended away from HOME (%s) - NOT staying here: driving home on M1 SIMPLE's planner"
        % ("no live pose" if lp is None else "(%.0f, %.0f) h %+.1f, %.0f mm from HOME"
           % (lp[0], lp[1], lp[2], G.dist_mm(lp[:2], G.HOME_XY))))
    _go_home_first(auto=True)
    return rc


def _m2(a, watch):
    t = time.time()
    while watch.now() is None and time.time() - t < 8.0:   # 2026-11-13: 3 s missed the first pose once (DDS discovery) -> "no scan fix" at HOME
        time.sleep(0.1)
    # A RoverNode, not a bare rclpy node: Chassis reads the node's scan_t /
    # scan_msg, which only RoverNode has (2026-10-26 12:29 + 12:30: a bare node
    # crashed M2 here before it moved). Checked in plan-only too, so a dry run
    # exercises it.
    # 2026-11-22 fast start: fpms_pose already reports "lidar_blocked" (the same beams-under-15-cm check) in the status
    # PoseWatch holds - a separate RoverNode + Chassis here cost ~2 s per start. The old check only without a status.
    st_ = watch.d if watch.d is not None and time.monotonic() - watch.t <= POSE_FRESH_S else None
    if st_ is not None and not st_.get("lidar_blocked"):
        blocked, lwhy = False, "LiDAR view clear (from fpms_pose)"
    else:                                   # blocked (or no status): the old check - it WAITS up to 20 s for a hand to clear
        import lidar_health
        n_ = R.RoverNode(); ch_ = R.Chassis(n_, log=log)
        try:
            blocked, lwhy = lidar_health.check(ch_)
        finally:
            n_.destroy_node()
    log("LIDAR: %s" % lwhy)
    if blocked and a.run:
        # 2026-12-02 operator ("no errors that stop it from moving"): was "STOPPED: NOT moving - I cannot see ahead".
        # lidar_health already WAITED up to 20 s for the view to clear; the drive itself still watches every leg.
        log(TARGET + ": the LiDAR view is still blocked after the wait - DRIVING ANYWAY (the legs are watched live)")
    lp0 = watch.now()                     # 2026-11-21 audit: read ONCE (stale between two reads = TypeError)
    log("LIVE POSE: %s" % ("fpms_pose (%.0f, %.0f) h %+.1f - the way home will close the loop on it" % lp0
                           if lp0 else "NONE (fpms_pose has no scan fix)"))
    # 2026-10-26 16:04: carried back to HOME after a stopped run, the pose still said
    # (593, 964) with no fix - M2 would have driven out and retraced its legs BLIND
    # (the way home that stopped 589 mm short this morning). No live pose at HOME = no run.
    # 2026-12-02 ROADMAP STEP 6 (operator: never refuse a run on pose). Was: no fix or off HOME -> "STOPPED: NOT moving".
    # Now: no fix -> wait for fpms_pose (it places itself ~20 s after a boot), then run from HOME on the legs; a fixed pose
    # off HOME -> drive onto HOME first (M1 SIMPLE's A*, in reverse, square up), then the proven M2 from HOME.
    lp = watch.now()
    if a.run and lp is None:
        log("LIVE POSE: none yet - waiting up to %.0f s for fpms_pose" % NOFIX_WAIT_S)
        t2 = time.time()
        while watch.now() is None and time.time() - t2 < NOFIX_WAIT_S:
            time.sleep(0.2)
        lp = watch.now()
    went_home = False
    if a.run and lp is None:
        log(TARGET + ": NO LIVE POSE - NOT refusing (never refuse on pose): assuming I am on HOME facing forward; "
            "the way home retraces my legs.")
    elif a.run and _off_home(lp):
        log(TARGET + ": I am at (%.0f, %.0f) h %+.1f - %.0f mm / %+.1f deg from HOME. NOT refusing: driving onto HOME "
            "first, then %s." % (lp[0], lp[1], lp[2], G.dist_mm(lp[:2], G.HOME_XY), G.diff_deg(lp[2], 90.0), TARGET))
        _go_home_first()
        went_home = True
        lp = watch.now()
        if lp is None or _off_home(lp):
            log(TARGET + ": still not on HOME (%s) - running %s from here anyway (never refuse)"
                % ("no live pose" if lp is None else "(%.0f, %.0f) h %+.1f" % lp, TARGET))
    if a.run:
        # 2026-11-21 operator "Rover guides me": the start must be ON the HOME mark, or the first turn changes run to run
        sys.path.append(os.path.expanduser("~/fpms_rover2/scripts"))   # APPEND: insert(0) made M2 import M1's scurve
        import home_gate
        st_h = watch.d if watch.d is not None and time.monotonic() - watch.t <= 2.0 else None
        okh, whyh = home_gate.check(log=log, st=st_h)   # 2026-12-02: the status already held - no new ROS node
        log("HOME MARK: %s" % whyh)
        if not okh and not went_home and watch.now() is not None:
            log(TARGET + ": not on the HOME mark (%s) - driving onto HOME first" % whyh)
            _go_home_first()
            st_h = watch.d if watch.d is not None and time.monotonic() - watch.t <= 2.0 else None
            okh, whyh = home_gate.check(log=log, st=st_h)
            log("HOME MARK: %s" % whyh)
        if not okh:
            log(TARGET + ": HOME mark not confirmed (%s) - running anyway (step 6: never refuse on pose)" % whyh)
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
        log(TARGET + " STOPPED: the outbound ended with exit %d (stopped or failed) - not retracing its legs." % rc)
        return 1
    if not legs or pose is None:
        log(TARGET + " STOPPED: the outbound did not report its legs/pose - not driving home blind")
        return 1
    n_legs = max(l["n"] for l in legs)
    spath = load_smooth_path(T_START)
    if spath is not None and watch.now() is not None:
        log("WAY HOME, SMOOTH: back along the curve the outbound drove (%d points)" % len(spath))
        ok, p = smooth_return(watch, spath)
        home = G.dist_mm(p[:2], G.HOME_XY) if p else -1
        if ok and p is not None and home <= HOME_OK_MM:
            reset_dashboard_pose(None, None)
        log("")
        log(TARGET + " DONE: sprayed %s, back home %s - finished %s, %s from HOME (live pose)"
            % (sprayed, "YES" if ok and 0 <= home <= HOME_OK_MM else "NO",
               "(%.0f, %.0f) heading %+.1f" % p if p else "(no live pose)", "%.0f mm" % home if p else "?"))
        return 0 if ok and sprayed and 0 <= home <= HOME_OK_MM else 1
    if watch.now() is not None and all(k in real for k in range(2, n_legs + 1)):
        waypoints = [real[k] for k in range(n_legs, 1, -1)] + [G.HOME_XY]
        # 2026-11-22: leg 1 may start AFTER the "room to turn" move (the booth wall behind HOME) - go back through
        # that spot and retrace the straight move, never a diagonal into HOME past the wall.
        # 2026-11-22: the spot is the LIVE pose after the room-to-turn move (a re-plan can split leg 1 - 14:59 its
        # "start" was 232 mm out); leg 1's start only as a fallback, and only when it is that close to HOME
        l1 = next((l for l in legs if l["n"] == 1), None)
        spot = PRE_SPOT_LIVE
        if spot is None and l1 is not None and G.dist_mm(l1["start"], G.HOME_XY) <= PRE_SPOT_MAX_MM:
            spot = tuple(l1["start"][:2])
        if spot is not None and G.dist_mm(spot, G.HOME_XY) > PRE_SPOT_MIN_MM:
            waypoints.insert(-1, tuple(spot))
            global PRE_SPOT
            PRE_SPOT = tuple(spot)
            log("WAY HOME: the room-to-turn move ended at (%.0f, %.0f), %.0f mm from HOME (%s) - back through it, then "
                "straight back into HOME" % (PRE_SPOT[0], PRE_SPOT[1], G.dist_mm(spot, G.HOME_XY),
                                             "live pose" if PRE_SPOT_LIVE is not None else "leg 1 start"))
        log("WAY HOME, CLOSED-LOOP: through %s then HOME" % ", ".join("(%.0f, %.0f)" % w for w in waypoints[:-1]))
        ok, p = retrace_live(watch, waypoints)
        home = G.dist_mm(p[:2], G.HOME_XY) if p else -1
        if ok and p is not None and home <= HOME_OK_MM:
            reset_dashboard_pose(None, None)
        log("")
        log(TARGET + " DONE: sprayed %s, back home %s - finished %s, %s from HOME (live pose)"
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
    log(TARGET + " DONE: sprayed %s, back home %s - finished (%.0f, %.0f) heading %+.1f, %.0f mm from HOME"
        % (sprayed, "YES" if ok and home <= HOME_OK_MM else "NO", p.xy[0], p.xy[1], p.heading, home))
    return 0 if ok and sprayed else 1


if __name__ == "__main__":
    rc = 1
    try:
        rc = main()
        if rc == 0 and CHAIN_REFILL:
            rc = run_refill_chain(log)
    finally:
        if WARM["busy"]:                  # 2026-12-01: free only once the outbound child is gone too
            try:
                if WARM["proc"] is None or WARM["proc"].poll() is not None:
                    os.remove(WARM["busy"])
            except OSError:
                pass
        if WARM["out"]:                   # 2026-11-22 warm start: the client waits for this
            try:
                sys.stdout.flush()
                with open(WARM["out"] + ".rc.tmp", "w") as f:
                    f.write("%s\n" % (rc if isinstance(rc, int) else 1))
                os.replace(WARM["out"] + ".rc.tmp", WARM["out"] + ".rc")
            except OSError:
                pass
    sys.exit(rc)
