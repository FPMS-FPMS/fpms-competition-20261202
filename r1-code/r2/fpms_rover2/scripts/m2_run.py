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
import argparse, math, os, re, subprocess, sys, time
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


def log(*a):
    print(" ".join(str(x) for x in a), flush=True)


# ------------------------------------------------------------------ outbound
def outbound(plan_only):
    """Run the proven M2 outbound; stream its log; return what it reported."""
    cmd = [sys.executable, "-u", "run_mission.py", "--target", "M2"]
    cmd += ["--plan"] if plan_only else ["--run", "--no-return"]
    p = subprocess.Popen(cmd, cwd=STACK, stdout=subprocess.PIPE,
                         stderr=subprocess.STDOUT, text=True, bufsize=1)
    legs, pose, sprayed, quiet = [], None, None, False
    for line in p.stdout:
        line = line.rstrip("\n")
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
    return rc, legs, pose, sprayed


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


def reset_dashboard_pose(node, chassis):
    """The mission is OVER and the rover is home: tell fpms_pose "you are at
    HOME" so the dashboard map starts the next run aligned (operator,
    2026-09-30: "after it's home ... it should always reset pose
    automatically"). Re-sent a few times - a single message was lost once."""
    from std_msgs.msg import String
    pub = node.create_publisher(String, "/fpms/pose/reset", 5)
    for _ in range(4):
        pub.publish(String(data="home"))
        chassis.pump(0.4)
    log("POSE RESET: dashboard map set to HOME")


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
    rclpy.init()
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
        moved, why = reverse_patient(chassis, UNDOCK_MM)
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
        node.destroy_node(); rclpy.shutdown()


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
    log("M2 STEP BY STEP: 1) proven outbound  2) retrace the same path home")
    rc, legs, pose, sprayed = outbound(plan_only=not a.run)
    if not a.run:
        log("")
        log("(plan only - the return will retrace these legs backwards. --run to drive.)")
        return 0
    log("")
    log("OUTBOUND DONE: sprayed %s | %d leg(s) | at %s" % (
        sprayed, len(legs), "(%.0f, %.0f) heading %+.1f" % pose if pose else "?"))
    for l in legs:
        log("  leg %d: %.0f mm on %+.1f from (%.0f, %.0f)" % (l["n"], l["mm"], l["bearing"], l["start"][0], l["start"][1]))
    if not legs or pose is None:
        log("M2 STOPPED: the outbound did not report its legs/pose - not driving home blind")
        return 1
    ok, p = retrace(legs, pose)
    home = G.dist_mm(p.xy, G.HOME_XY)
    log("")
    log("M2 DONE: sprayed %s, back home %s - finished (%.0f, %.0f) heading %+.1f, %.0f mm from HOME"
        % (sprayed, "YES" if ok and home <= HOME_OK_MM else "NO", p.xy[0], p.xy[1], p.heading, home))
    return 0 if ok and sprayed else 1


if __name__ == "__main__":
    sys.exit(main())
