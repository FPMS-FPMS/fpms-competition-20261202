#!/usr/bin/env python3
"""FULL M1, the sequence proven step by step on 2026-09-27, with the approach
and the return as ONE fluid move each on the wheel encoders.

    python3 scripts/m1_run.py            plan only - moves nothing
    python3 scripts/m1_run.py --run

  1. From the box: find M1 on the LiDAR (first object LEFT of the nose) and
     RECORD its bearing + range - that is the reference for coming home.
  2. Turn onto M1, aimed just LEFT of it so the obstacle clears the forward
     path by >= NEED_MM (aim_clear).
  3. ONE fluid forward leg (StraightDrive: encoders + learned coast) to
     --stop-mm of body gap from M1. Checked on the LiDAR after.
  4. Spray (waterd), holding still until the pump has finished.
  5. ONE fluid reverse on the encoders back to M1's recorded range.
     Not StraightDrive: its reverse FLOOR guard wants a 205 mm side lane and
     the obstacle sits ~184 mm off this line - it would trip at once. This
     loop keeps its own live guards: the 165 mm lane behind (stop at
     REAR_STOP_MM) and nothing within SIDE_MIN_MM of the body.
  6. Turn until M1 is back at its recorded bearing = the box heading, from a
     landmark, not from summed turns.
Imports the proven modules, edits none of them.
"""
import argparse, signal, math, os, sys, time
# 2026-11-21 audit (operator): use M2's package - board-spin + gyro-stop turns, the LiDAR sign fix, a silent LiDAR stops.
# FPMS_R2_OLD_PKG=1 = the old ~/fpms_rover2 package.
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))) if os.environ.get("FPMS_R2_OLD_PKG") == "1"
                else os.path.expanduser("~/m2-flawless/fpms_rover2"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rclpy
from fpms_rover2 import geometry as G
from fpms_rover2 import safety as S
from fpms_rover2 import learned as L
from fpms_rover2 import ros_node as R
from fpms_rover2.estimator import PoseEstimator
from fpms_rover2.motion import StrongTurn
from fpms_rover2.mission import SPRAY_MS
import face_m1, aim_clear
import m1_sense             # 2026-11-15: aim at the plant the LiDAR / camera SEE, not only the coordinates
M1_POSE_AIM_BIAS_DEG = float(os.environ.get("M1_POSE_AIM_BIAS_DEG", "-8"))   # - = right; position-only aims only
import lidar_health
face_m1.M1_MM = (250.0, float(__import__("os").environ.get("M1_FAR_MM", "1600")))         # track it all the way in
face_m1.M1_W = (float(__import__("os").environ.get("M1_MIN_W", "50")), 420.0)

FRONT = G.LIDAR_TO_FRONT_MM
NEED_MM = float(os.environ.get("M1_NEED_MM", "190"))   # venue override
SHORT_OK_MM = 150.0
DUTY = 26
HZ = 20.0
SIDE_MIN_MM = 40.0
STALL_S = 2.0


M1_EXPECT_DEG = float(__import__("os").environ.get("M1_EXPECT_DEG", "26.0"))
if "M1_MIN_N" in __import__("os").environ:      # venue override: far M1 shows only 3 returns
    R.Perception.CLUSTER_MIN_RETURNS = min(R.Perception.CLUSTER_MIN_RETURNS, int(__import__("os").environ["M1_MIN_N"]))
M1_LEFT_OF = 12.0
# COORDINATE MODE (2026-10-25, operator: "this is why we use COORDINATES").
# M1 and HOME on the arena carpet grid (mm; +x right, +y forward, the grid of
# ~/.fpms_zones.json and Cortex's map). When set, M1 is NOT searched for on the
# LiDAR - a LiDAR search locked onto the water bowl at +117 deg. The live scan
# is still used to aim clear of the box and to stop.
_E = os.environ
COORD = None
if _E.get("M1_X") and _E.get("M1_Y"):
    COORD = (float(_E["M1_X"]), float(_E["M1_Y"]),
             float(_E.get("R2_HOME_X", "1098")), float(_E.get("R2_HOME_Y", "346")))


CAM_CONFIRM_TOL = 10.0
M1_AHEAD_DEG = 35.0          # 2026-11-21 audit: 'ahead' for the coast allowance below
M1_AHEAD_COAST_MM = 50.0     # duty 22 coasts ~55 mm after a stop
# What counts as "M1" for the camera. M1 is a potted plant next to a yogurt cup;
# from 400-900 mm the detector labels the dark pot "bowl" and the cup "cup".
# Only ever accepted at M1's coordinate bearing (+/- CAM_CONFIRM_TOL).
face_m1.CAM_LABELS = set(face_m1.CAM_LABELS) | {"bowl", "cup"}      # camera bearing must be within this of the coordinate bearing
CONFIRM_AT_MM = 850.0
NEAR_HOME_MM = 120.0         # coordinate mode: a reverse this close to complete still turns back
# The rover's own spray tube crosses the RIGHT of the camera picture (LiDAR
# bearings about -8 to -24 deg at the rows a plant appears in). M1 seen from the
# check point sits at about -12 deg = right behind it (2026-10-25: the detector
# called the tube a person and never saw M1). So for the look the rover turns
# until M1 is at VIEW_AT_DEG, clear left of the tube, then turns back exactly.
TUBE_RIGHT_OF_DEG = -4.0
VIEW_AT_DEG = 3.0       # if HOME can't identify M1: stop this far (LiDAR to M1) and look again


PEOPLE = {"person", "Aryan"}      # custom_labels.json renames COCO class 0


TUBE_LABELS = {"knife", "toothbrush", "baseball bat", "fork", "spoon", "scissors", "umbrella"}
M1_LABELS = {"potted plant", "vase", "bowl", "bottle", "cup"}



def _sigterm_to_interrupt(*_):
    # the FIRST STOP stops the run; later ones are ignored so the finally (motor
    # stop, disarm) completes - 2026-10-26 17:08 a repeated STOP interrupted it
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    raise KeyboardInterrupt

FIREWALL_SPRAY_MS = 6000
M1_CAM_TOL_DEG = 25.0   # 2026-10-26 operator: "the steering turn overturned", "didn't reorient". At the end
                        # of the curve the cup was at +15..+18 deg (left) in 6 runs and the old +-14 deg
                        # window threw it away; the perfect spray spot has it at +3.4. Centre on it.


# 2026-10-29 18:04: the camera called M1 "cell phone@+24", nothing was named, the rover sprayed
# STRAIGHT AHEAD and missed M1 on its left. M1 always sits LEFT of where the path ends: the
# camera found it at +19.2, +8.5, +5.7, +15.0 (+17, +18 seen) on 26-29 Oct. Remember where the
# camera finds it; when it cannot name M1, turn there instead of 0.
M1_AIM_FILE = os.path.expanduser("~/.fpms_m1_aim.json")
M1_AIM_SEED = [19.2, 8.5, 5.7, 15.0, 17.0, 18.0]
NEAR_LABELS = {"cell phone"}     # what the detector also calls M1 - only next to the learned bearing
NEAR_TOL_DEG = 12.0


def learned_aim():
    """Median camera bearing of M1 at the end of the drive (deg, + = left)."""
    import json
    try:
        with open(M1_AIM_FILE) as f:
            v = [float(x) for x in json.load(f).get("bearings", [])]
    except Exception:
        v = []
    v = (v or M1_AIM_SEED)[-10:]
    s = sorted(v)
    return s[len(s) // 2]


def remember_aim(b):
    import json
    if not (2.0 <= b <= M1_CAM_TOL_DEG):            # only real left offsets, never a 0 fallback
        return
    try:
        with open(M1_AIM_FILE) as f:
            v = [float(x) for x in json.load(f).get("bearings", [])]
    except Exception:
        v = list(M1_AIM_SEED)
    with open(M1_AIM_FILE, "w") as f:
        json.dump({"bearings": (v + [round(b, 1)])[-10:]}, f)


def pick_m1(labels, tol=M1_CAM_TOL_DEG, learned=None, center=0.0):
    """From {label: [bearings]} pick the M1 pot/cup bearing, or None.
    Camera bearing = LiDAR bearing to ~1 deg (measured 2026-10-25 on the
    obstacle: camera +2.6, LiDAR +1.5). The rover's own spray tube crosses the
    picture at camera -1..-11 deg and the detector calls it knife / toothbrush /
    baseball bat - or 'bottle', which is also what it calls the M1 pot. So:
    tube labels never count, people never count, and a 'bottle' inside the
    tube band does not count either. Only pot/cup labels may steer the aim."""
    TUBE_BAND = (-11.0, -1.0)
    cand = []
    for lab, bs in labels.items():
        near_only = lab in NEAR_LABELS and lab not in M1_LABELS
        if lab in PEOPLE or lab in TUBE_LABELS or (lab not in M1_LABELS and not near_only):
            continue
        for b in bs:
            if abs(b - center) > tol:     # 2026-11-21 audit: around where the live pose puts M1 (was: the nose)
                continue
            if near_only and (learned is None or abs(b - learned) > NEAR_TOL_DEG):
                continue
            if lab == "bottle" and TUBE_BAND[0] <= b <= TUBE_BAND[1]:
                continue
            cand.append((lab, b))
    if not cand:
        return None, None
    real = [c for c in cand if c[0] in M1_LABELS]
    if real:                                        # a real M1 label always beats a near-only one
        cand = real
    lab, b = min(cand, key=lambda c: abs(c[1] - center))
    same = [x for l_, x in cand if l_ == lab and abs(x - b) < 4.0]
    return sum(same) / len(same), lab


LIVE_AIM_MAX_DEG = 20.0


def live_aim(node, chassis):
    """Bearing to M1's COORDINATES from the live pose (deg, + = left), or None if there is no good fix.
    2026-11-06 forest: the camera could not name M1 and the rover turned +7.9 deg - the median of
    INDOOR runs - while its live pose said M1 was +0.6 deg off the nose. Habits from one room are
    wrong in the next one; the coordinates and the pose are what the drive itself used."""
    lp, why = live_pose(node, chassis, wait_s=3.0)
    if lp is None or COORD is None or _score(why) < START_MIN_SCORE:
        return None
    b = (math.degrees(math.atan2(COORD[1] - lp[1], COORD[0] - lp[0])) - lp[2] + 180.0) % 360.0 - 180.0
    return b if abs(b) <= LIVE_AIM_MAX_DEG else None


def cam_at_m1(node, chassis, log, window=2.0, tol=M1_CAM_TOL_DEG):
    """At M1 (~400 mm, facing it): where is the M1 pot/cup in the picture?"""
    hits, frames, labels = face_m1.camera(node, chassis, window=window)
    seen = ", ".join("%s@%+.0f" % (k, sum(v) / len(v)) for k, v in labels.items()) or "nothing"
    person = [x for lab, bs in labels.items() if lab in PEOPLE for x in bs if abs(x) <= 25.0]
    if frames == 0:
        return None, "camera sent no frames", person
    la = live_aim(node, chassis)
    # 2026-11-21 audit: with a live aim, only a pot/cup within CAM_CONFIRM_TOL of IT counts (it accepted the maple or
    # the bowl anywhere within 25 deg of the nose); without one, the old +-tol around the nose.
    b, lab = pick_m1(labels, CAM_CONFIRM_TOL if la is not None else tol,
                     learned=la if la is not None else learned_aim(), center=la if la is not None else 0.0)
    if b is None:
        return None, "%d frame(s); saw %s" % (frames, seen), person
    return b, "%s at %+.1f (%d frames); saw %s" % (lab, b, frames, seen), person


def m1_from_live_pose(node, chassis, settle_s=2.5):
    """M1 relative to the rover NOW, from the live scan-matched pose and M1's
    COORDINATES: (forward_mm, left_mm, bearing_deg, range_mm) or None.
    2026-10-26 (recorded + replayed): the path was planned from M1's position
    BEFORE the turn in place, rotated by the PLANNED turn - the real turn and its
    slide were ignored, and the final 'point at M1' used the same frame. The
    rover stopped with M1 7.6 deg to its left while its check said -0.9, did not
    correct, and stopped ~120 mm off. Settle first: fpms_pose takes no fixes for
    0.8 s after a pivot and then catches up."""
    chassis.stop(); chassis.pump(settle_s)
    lp, why = live_pose(node, chassis, wait_s=3.0)
    if lp is None:
        return None
    dx, dy = COORD[0] - lp[0], COORD[1] - lp[1]
    h = math.radians(lp[2])
    fwd = dx * math.cos(h) + dy * math.sin(h)
    left = -dx * math.sin(h) + dy * math.cos(h)
    return fwd, left, math.degrees(math.atan2(left, fwd)), math.hypot(dx, dy)


SPRAY_BEYOND_MM = 200.0


def spray_decision(people_seen, cb, pose_txt="", summary="", fallback=0.0,
                   fallback_src="where the camera found M1 in recent runs"):
    """(spray, bearing, log lines). The rover ALWAYS sprays once the drive arrived.
    2026-10-26: three rules each cost a spray - a person veto (19:44, "THE JUDGES WILL
    STAND NEAR THE SPRAY"), an elif chain that skipped the fallback, and (19:58) a live
    pose check that wanted a scan fix from the last 5 s. The drive followed its path to
    400 mm in front of M1, facing it - that IS the answer. The camera only aims:
      the camera names M1  -> spray, centred on its bearing
      it cannot            -> spray straight ahead (the path ends facing M1)
    test_spray_decision.py covers every combination."""
    lines = []
    if people_seen:
        lines.append("camera sees people (%s) - spraying anyway (people never stop the spray)" % summary)
    if cb is not None:
        return True, cb, lines
    lines.append("CAMERA could not name M1 (%s) - turning %+.1f deg to %s"
                 " (%s)" % (summary, fallback, fallback_src, pose_txt or "live pose not checked"))
    return True, fallback, lines


def pose_at_m1(node, chassis, max_bearing=8.0, max_extra_mm=100.0, planned_mm=None):
    """Is the rover where M1 should be, by the LIVE scan-matched pose (fpms_pose:
    room learned at HOME, ~17 mm on the 2026-10-26 replay)? (ok, text).
    2026-10-26: at a correctly reached M1 the camera's detector could not name the
    pot and - as a hard gate - cancelled the spray; the LiDAR cannot confirm it
    either (the pot is BELOW the scan plane: nothing came back from M1's spot at
    440 mm). M1 is defined by COORDINATES, so the pose is the confirmation."""
    lp, why = live_pose(node, chassis, wait_s=3.0)
    if lp is None:
        return False, "no live pose (%s)" % why
    mx, my = COORD[0], COORD[1]
    rng = math.hypot(mx - lp[0], my - lp[1])
    brg = (math.degrees(math.atan2(my - lp[1], mx - lp[0])) - lp[2] + 180.0) % 360.0 - 180.0
    txt = "live pose: M1 %+.1f deg, %.0f mm (centre)" % (brg, rng)
    if abs(brg) > max_bearing:
        return False, txt + " - not facing it"
    if planned_mm is not None and rng > planned_mm + max_extra_mm:
        return False, txt + " - further than planned (%.0f)" % planned_mm
    return True, txt


R2_TO_CARPET = (255.5, 188.5)   # Rover 2 map frame + this = carpet grid (HOME 842.5,157.5 = 1098,346)


def live_pose(node, chassis, wait_s=4.0):
    """Rover 2's own localised pose (/fpms/pose/status: any-room fpms_pose -
    odometry + scan matching to the room learned at HOME). Returns (x_mm, y_mm,
    heading_deg) in the CARPET grid, or None if there is no recent scan fix."""
    import json
    from std_msgs.msg import String
    # 2026-10-27: 'random' start refusals (19:13, 20:30, 15:30) - ONE message was read and a fix a moment stale refused the run. Now it keeps listening up to wait_s for a FRESH fix.
    got = {}
    sub = node.create_subscription(String, "/fpms/pose/status",
                                   lambda m: got.__setitem__("d", m.data), 10)
    t = time.time(); d = None
    try:
        while time.time() - t < wait_s:
            chassis.pump(0.1)
            if "d" not in got:
                continue
            try:
                d = json.loads(got.pop("d"))
            except Exception:
                continue
            fix = d.get("fix") or {}
            if fix.get("ok") and float(d.get("fix_age_s") if d.get("fix_age_s") is not None else 99) <= 5.0:
                break
    finally:
        node.destroy_subscription(sub)
    if d is None:
        return None, "no pose message"
    fix = d.get("fix") or {}
    if not fix.get("ok") or float(d.get("fix_age_s") if d.get("fix_age_s") is not None else 99) > 5.0:
        return None, "no recent landmark fix (%s)" % fix.get("why", "?")
    return ((float(d["x_mm"]) + R2_TO_CARPET[0], float(d["y_mm"]) + R2_TO_CARPET[1],
             float(d["h_deg"])), "scan-matched to the room learned at HOME, score %s" % d.get("score", "?"))


START_MIN_SCORE = 0.6      # a live pose must match the learned room at least this well to plan M1 on


def _score(why):
    """The match score inside live_pose()'s text ("... score 0.938"); unknown = 1.0 (not blocking)."""
    import re as _re
    m = _re.search(r"score ([0-9.]+)", str(why))
    return float(m.group(1)) if m else 1.0


def at_home(perc, chassis):
    """Is the rover really in its HOME box facing forward? From HOME the LiDAR
    sees the obstacle at HOME_OBST (bearing, range), measured 2026-10-25. The
    coordinates are only right from HOME: a rover left turned 20 deg by a
    stalled run would otherwise plan a perfectly wrong route."""
    eb, er = float(_E.get("HOME_OBST_DEG", "2")), float(_E.get("HOME_OBST_MM", "570"))
    best = None
    for _ in range(3):
        sc = chassis.fresh_scan(timeout=4.0)
        if sc is None:
            continue
        for (b, r, w, n) in perc.clusters(sc):
            if 300 < r < 1000 and abs(b - eb) < 40 and (best is None or abs(b - eb) < abs(best[0] - eb)):
                best = (b, r)
    if best is None:
        return False, "no obstacle seen ahead (expected %+.0f deg %.0f mm)" % (eb, er)
    ok = abs(best[0] - eb) <= 5.0 and abs(best[1] - er) <= 90.0
    return ok, "obstacle at %+.1f deg %.0f mm (HOME: %+.0f deg %.0f mm)" % (best[0], best[1], eb, er)


def odom_yaw_deg(node, chassis):
    import scurve
    od = scurve._Pose(node); t = time.time()
    while od.v is None and time.time() - t < 2.0:
        chassis.pump(0.05)
    node.destroy_subscription(od.sub)
    return math.degrees(od.v[2]) if od.v else None


BLOCK_REACH_MM = 250.0   # scan points this close to the body when a stop happens = the blocker, remembered
BLOCK_CLUSTER_MM = 150.0  # ...but only those this close to the CLOSEST one (the thing that stopped it)


def blocker_points_world(node, chassis, reach_mm=BLOCK_REACH_MM):
    """2026-11-05: M1 stopped 440 mm out, body 28 mm from the obstacle - more of it stuck out than HOME
    could see. The returns near the body when it stopped, in the ROOM frame (live pose), so the
    re-plan from the start can clear them too."""
    # THE SAME FRAME AS THE RE-PLAN: live_pose() (venue coordinates). 21:17 this read /fpms/pose/arena,
    # which is (868, 147) where live_pose says (1123, 336) - the points landed ~320 mm off, on the
    # rover's own track, and no line cleared them.
    lp, _why = live_pose(node, chassis, wait_s=3.0)
    s_ = chassis.scan()
    if lp is None or s_ is None:
        return []
    x0, y0, h = lp[0], lp[1], math.radians(lp[2])
    near = []
    for i, r in enumerate(s_.ranges):
        if not r or not (0.17 < r < s_.range_max):
            continue
        b = s_.angle_min + i * s_.angle_increment
        g = G.body_clearance_mm(math.degrees(b), r * 1000.0)
        if g < -S.SELF_INSIDE_MM or g > reach_mm:
            continue
        near.append((g, r * 1000.0 * math.cos(b), r * 1000.0 * math.sin(b)))
    if not near:
        return []
    # ONLY THE THING THAT STOPPED IT (21:03: every return within 250 mm of the body made the re-plan
    # find no line - the wider line must still pass what is on the other side): the cluster within
    # BLOCK_CLUSTER_MM of the closest return.
    _, cx, cy = min(near)
    keep = [(x, y) for _, x, y in near if math.hypot(x - cx, y - cy) <= BLOCK_CLUSTER_MM]
    return [(x0 + x * math.cos(h) - y * math.sin(h), y0 + x * math.sin(h) + y * math.cos(h)) for x, y in keep]


def run_scurve(a, box, node, chassis, turn, act, log, sc, need_cam=False):
    """M1: turn on the spot to FACE M1, drive to it on a line with only a slight
    steer round the obstacle, point at it, camera-confirm, spray, reverse the
    same line, turn back to face forward. Every failure backs out to the start."""
    import scurve
    path = sc["path"]

    def safety(rear_only=False):
        s_ = chassis.scan()
        if s_ is None:
            return "LiDAR silent (no scan for 1.5 s)"        # was None = clear: drove blind
        if rear_only:
            # backing out / home: only what is behind can be hit (m2_run.rear_body_gap)
            best = None
            for i, r in enumerate(s_.ranges):
                if not r or not (0.17 < r < s_.range_max):
                    continue
                b = math.degrees(s_.angle_min + i * s_.angle_increment)
                b = (b + 180.0) % 360.0 - 180.0
                if abs(b) <= 90.0:
                    continue
                g = G.body_clearance_mm(b, r * 1000.0)
                if g < -S.SELF_INSIDE_MM:
                    continue
                if best is None or g < best[0]:
                    best = (g, b)
            if best is not None and best[0] < scurve.BODY_STOP_MM:
                return "body %.0f mm from something behind at %+.0f deg" % best
            return None
        n = S.nearest_return(s_.ranges, s_.angle_min, s_.angle_increment, s_.range_max)
        # 2026-11-21 audit: duty 22 coasts ~55 mm after the stop (12:16: paused at 57 mm, ended at 2 mm on the pot).
        # Something AHEAD stops it M1_AHEAD_COAST_MM earlier; the sides keep the old 60 (passing beside things).
        if n is not None and abs(n[0]) <= M1_AHEAD_DEG and n[2] < scurve.BODY_STOP_MM + M1_AHEAD_COAST_MM:
            return "body %.0f mm from something AHEAD at %+.0f deg (coast allowance %.0f)" % (n[2], n[0], M1_AHEAD_COAST_MM)
        if n is not None and n[2] < scurve.BODY_STOP_MM:
            # 2026-10-29: say HOW BIG it is - 1-3 beams = a foot / tube / hand, many = the box
            near = [math.degrees(s_.angle_min + i * s_.angle_increment) for i, r in enumerate(s_.ranges)
                    if r and 0.17 < r < s_.range_max
                    and G.body_clearance_mm(math.degrees(s_.angle_min + i * s_.angle_increment), r * 1000.0) < scurve.BODY_STOP_MM + 40.0]
            return "body %.0f mm from something at %+.0f deg (%d beams, %+.0f..%+.0f deg)" % (
                n[2], n[0], len(near), min(near) if near else n[0], max(near) if near else n[0])
        return None

    safety_rev = lambda: safety(rear_only=True)
    yaw0 = odom_yaw_deg(node, chassis)
    if "face" in sc:
        log(""); log("2. TURN %+.1f deg on the spot" % sc["face"])
        okf, _, whyf = turn.by(sc["face"], "turn until the line is clear")
        if not okf:
            log("   TURN STOPPED: %s - NOT driving" % whyf)
            face_start(node, chassis, turn, yaw0, log); return 1
        if "straight" in sc:                       # aim mode: keep THIS turn, re-fit the line on the real scan
            mr = m1_from_live_pose(node, chassis)
            if mr is not None:
                log("   after the turn (live pose): M1 %+.1f deg, %.0f mm - the line is planned to THAT"
                    " (was %+.1f deg by the planned turn)" % (mr[2], mr[3], math.degrees(math.atan2(sc["target"][1], sc["target"][0]))))
                sc["target"] = (mr[0], mr[1])
            extra_pts = []
            blk_w = getattr(a, "_blk_world", None)
            if blk_w:
                # 21:20: the re-fit after the turn used the fresh scan only and walked the line back
                # towards the corner the re-plan had cleared (paused 28 mm from it). Keep it here too.
                lpb, _wb = live_pose(node, chassis, wait_s=3.0)
                if lpb is not None:
                    cb_, sb_ = math.cos(math.radians(-lpb[2])), math.sin(math.radians(-lpb[2]))
                    extra_pts = [((bx - lpb[0]) * cb_ - (by - lpb[1]) * sb_, (bx - lpb[0]) * sb_ + (by - lpb[1]) * cb_)
                                 for bx, by in blk_w]
            rr = scurve.replan_after_turn(aim_clear.points(chassis) + extra_pts, sc["target"], a.stop_mm + FRONT)
            if rr is None:
                log("   after the turn the line is not clear, even with 8 deg more - turning back, NOT driving")
                face_start(node, chassis, turn, yaw0, log); return 1
            extra, r, M_after = rr
            if extra > 0:
                oke, _, whye = turn.by(extra, "a little more left to clear the obstacle")
                log("   line %s - turned %.1f deg more left: %s"
                    % ("just short of clear" if oke else "short", extra, "ok" if oke else whye))
                if not oke:
                    face_start(node, chassis, turn, yaw0, log); return 1
                sc["face"] += extra
                sc["target"] = M_after
            p_, R_, psi_, cl_, s1_ = r
            sc = dict(sc, path=p_, R=R_, psi=psi_, clear=cl_, straight=s1_, r_min=R_ or 9e9,
                      length=sum(math.hypot(p_[i][0] - p_[i - 1][0], p_[i][1] - p_[i - 1][1]) for i in range(1, len(p_))))
            path = sc["path"]
            log("   turned. Straight %.0f mm, %s, obstacle %.0f mm from the line"
                % (sc["straight"], "no curve" if R_ is None else "then a %+.1f deg curve (radius %.0f mm)" % (psi_, R_),
                   cl_ or -1))
        else:
            sc2, why2 = scurve.plan_steer(aim_clear.points(chassis), box[1], a.stop_mm + FRONT)
            if sc2 is None:
                log("   after the turn: %s - turning back, NOT driving" % why2)
                face_start(node, chassis, turn, yaw0, log); return 1
            sc2["target"] = sc["target"]
            sc = sc2
            path = sc["path"]
            log("   facing M1. Drive %.0f mm, slight steer %s, obstacle %.0f mm from the path"
                % (sc["length"], "%+.0f mm" % sc["A"] if sc["A"] else "none", sc["clear"] or -1))
    log(""); log("3. DRIVE TO M1: %.0f mm, obstacle %.0f mm from the line" % (sc["length"], sc["clear"] or -1))
    ok, why, done, frame = scurve.follow(chassis, node, path, log, safety=safety)
    log("   %s after %.0f mm (%s)" % ("arrived" if ok else "STOPPED", done, why))
    if not ok:
        a._blockers, a._back_at_start = None, False
        if str(why).startswith("body ") and not getattr(a, "_replanned", False):
            a._blockers = blocker_points_world(node, chassis)
            log("   remembered %d point(s) of what stopped me, for one re-plan from the start" % len(a._blockers))
        # back out along the part already driven
        cum, k = 0.0, 0
        while k + 1 < len(path) and cum < done:
            cum += math.hypot(path[k + 1][0] - path[k][0], path[k + 1][1] - path[k][1]); k += 1
        okb = k < 2                                # barely left the start: nothing to back out
        if k >= 2 and frame is not None:
            okb, whyb, _, _ = scurve.follow(chassis, node, path[:k + 1], log, reverse=True,
                                            safety=safety_rev, frame=frame)
            log("   backed out along the line: %s" % ("ok" if okb else whyb))
            if not okb and "off the path" in whyb:
                okb = recover_to_start(node, chassis, turn, frame, log)
        # never turn on the spot beside whatever stopped it (2026-10-26 audit: the
        # 16:50 rule covered the way back only)
        if okb:            # back at the start, away from whatever stopped it: square up (16:59 left it +24 deg)
            a._back_at_start = face_start(node, chassis, turn, yaw0, log)
        else:
            log("   NOT turning: stopped (%s) - the rover stays where it is" % why)
        log("   NOT spraying"); return 1

    if getattr(a, "firewall", False):
        return firewall_return(node, chassis, turn, act, log, path, frame, yaw0, safety_rev, safety)

    # point straight at M1 before spraying (pure pursuit can arrive a few deg off)
    aim_fix = 0.0
    od = scurve._Pose(node); t_ = time.time()
    while od.v is None and time.time() - t_ < 2.0:
        chassis.pump(0.05)
    node.destroy_subscription(od.sub)
    mr = m1_from_live_pose(node, chassis, settle_s=1.5)
    if mr is not None:
        aim_fix = mr[2]
        log("   at the end (live pose): M1 %+.1f deg off the nose, %.0f mm" % (aim_fix, mr[3]))
        if abs(aim_fix) > 3.0:
            okt, _, whyt = turn.by(aim_fix, "point at M1")
            log("   pointed at M1 (%+.1f deg): %s" % (aim_fix, "ok" if okt else whyt))
            if not okt:
                aim_fix = 0.0
        else:
            aim_fix = 0.0
    elif od.v:
        ox0, oy0, oyaw0 = frame
        dx, dy = od.v[0] - ox0, od.v[1] - oy0
        c_, s_ = math.cos(-oyaw0), math.sin(-oyaw0)
        px, py = dx * c_ - dy * s_, dx * s_ + dy * c_
        th = math.degrees(math.atan2(math.sin(od.v[2] - oyaw0), math.cos(od.v[2] - oyaw0)))
        mf, ml = sc["target"]
        want = math.degrees(math.atan2(ml - py, mf - px))
        aim_fix = (want - th + 180.0) % 360.0 - 180.0
        log("   at the end: M1 %+.1f deg off the nose" % aim_fix)
        if abs(aim_fix) > 4.0:
            okt, _, whyt = turn.by(aim_fix, "point at M1")
            log("   pointed at M1 (%+.1f deg): %s" % (aim_fix, "ok" if okt else whyt))
            if not okt:
                aim_fix = 0.0
        else:
            aim_fix = 0.0

    if need_cam:
        # HOME could not identify M1 at 1.7 m; here it is ~400 mm straight ahead,
        # big, and clear of the spray tube. Not identified = back home, no spray.
        cb, summary, people = cam_at_m1(node, chassis, log)
        # Operator 2026-10-26: "THE JUDGES WILL STAND NEAR THE SPRAY" - people never stop
        # the spray (the person veto is gone); they are only mentioned in the log.
        ptxt = ""
        if cb is None:                             # only for the log - it no longer decides anything
            ptxt = pose_at_m1(node, chassis, planned_mm=a.stop_mm + FRONT)[1]
        named = cb is not None
        fb = live_aim(node, chassis) if cb is None else None
        fb_src = ("M1's coordinates by the live pose" if fb is not None
                  else "where the camera found M1 in recent runs")
        # 2026-11-15 operator: "M1 kind of missed. The rover was a BIT on the left side. Should've used the
        # camera." The detector cannot name this plant, so look for it: LiDAR cluster near M1 (aims), tall
        # green column in the picture (confirms; aims only if the LiDAR sees nothing). Never more than 15 deg
        # from the coordinate bearing; nothing found = the coordinates, exactly as before.
        if cb is None and fb is not None:
            try:
                sb, ssrc = m1_sense.sense(chassis.scan(), fb, mr[3] if mr is not None else None, log=log)
            except Exception as e:                                       # noqa: BLE001
                sb, ssrc = None, None
                log("   M1 sensing failed (%s) - M1's coordinates" % e)
            if sb is not None:
                log("   M1 SEEN: aiming %+.1f deg at %s (coordinates said %+.1f)" % (sb, ssrc, fb))
                fb, fb_src = sb, ssrc
            elif M1_POSE_AIM_BIAS_DEG:
                # 2026-11-15 17:17 operator: position-only aim sprayed "a little (~5 cm)" LEFT of the plant; when the
                # sensors found it today it was 6 deg (LiDAR) / 21 deg (camera) RIGHT of the pose's bearing
                log("   nothing SEEN - position-only aim %+.1f, plus the operator's %+.1f deg (more right) -> %+.1f"
                    % (fb, M1_POSE_AIM_BIAS_DEG, fb + M1_POSE_AIM_BIAS_DEG))
                fb = fb + M1_POSE_AIM_BIAS_DEG
                fb_src = "M1's coordinates by the live pose + the operator's %+.0f deg" % M1_POSE_AIM_BIAS_DEG
        spray, cb, lines = spray_decision(bool(people), cb, ptxt, summary,
                                          fallback=fb if fb is not None else 0.0,   # 2026-11-21 audit: was learned_aim() (~10 deg LEFT)
                                          fallback_src=fb_src)
        if named:
            remember_aim(cb)
        for line in lines:
            log("   " + line)
        if not spray:
            log("   NOT spraying")
            okb, whyb, _, _ = scurve.follow(chassis, node, path, log, reverse=True, safety=safety_rev, frame=frame)
            log("   back along the line: %s" % ("ok" if okb else whyb))
            if not okb and "off the path" in whyb:
                okb = recover_to_start(node, chassis, turn, frame, log)
            if okb:
                face_start(node, chassis, turn, yaw0, log)
            else:
                log("   NOT turning: the way back stopped (%s) - the rover stays where it is" % whyb)
            return 1
        log("   M1 %s at %+.1f deg - %s" % ("confirmed" if named else "by recent runs", cb, summary))
        if abs(cb) > 3.0:
            okc, _, whyc = turn.by(cb, "centre on M1 (camera)" if named else "face M1 (where it was in recent runs)")
            log("   %s (%+.1f deg): %s" % ("centred on what the camera sees" if named else "turned to where M1 was in recent runs",
                                         cb, "ok" if okc else whyc))

    crept = creep(chassis, CREEP_MM, log, cam_wfrac=CREEP_CAM_WFRAC)

    log(""); log("4. SPRAY")
    chassis.stop(); chassis.pump(1.0)
    sprayed = act.spray(SPRAY_MS)
    chassis.pump(SPRAY_MS / 1000.0 + 1.5)
    if sprayed:
        act.spray_check()
    log("   sprayed: %s" % sprayed)

    if crept > 5:
        import m2_run
        back, bwhy = m2_run.reverse_patient(chassis, crept)
        log("   backed out the %.0f mm creep: %.0f mm (%s)" % (crept, back, bwhy))

    # Operator 2026-10-26 16:50: "it needs to reverse its steps coming home". The
    # point + camera turns at M1 leave it facing off its own track; undo them so the
    # reverse starts along the line it drove in on (then follow() closes the small
    # sideways offset gently instead of swinging the rear corner in).
    y_now = odom_yaw_deg(node, chassis)
    if y_now is not None and len(path) >= 2:
        t_end = math.degrees(math.atan2(path[-1][1] - path[-2][1], path[-1][0] - path[-2][0]))
        d_back = (t_end - (y_now - math.degrees(frame[2])) + 180.0) % 360.0 - 180.0
        if abs(d_back) > 1.5:
            okt, _, whyt = turn.by(d_back, "back onto the line's heading")
            log("   turned %+.1f deg back onto the heading it arrived on: %s" % (d_back, "ok" if okt else whyt))
    log(""); log("5. BACK TO THE START (the same line, reversing)")
    okb, whyb, doneb, _ = scurve.follow(chassis, node, path_to_home(path, frame, log), log, reverse=True, safety=safety_rev, frame=frame)
    log("   %s after %.0f mm (%s)" % ("home" if okb else "STOPPED", doneb, whyb))
    if not okb and "off the path" in whyb:
        okb = recover_to_start(node, chassis, turn, frame, log)
    global CHAIN_REFILL
    if okb and refill_wanted(log):
        CHAIN_REFILL = True                   # the refill turns straight to the bowl from here
    elif okb:
        if not face_start(node, chassis, turn, yaw0, log) or not finish_on_home(node, chassis, turn, log, safety, safety_rev):
            okb = False
            log("   back at the start but NOT confirmed on HOME facing forward - NOT home")
    else:
        # 2026-10-26 15:37: stopped against the obstacle, it then turned -13 deg on the
        # spot beside it. A stopped return stays put - nothing more moves.
        log("   NOT turning: the way back stopped (%s) - the rover stays where it is." % whyb)
        log("   Carry it back to HOME facing forward and press Reset Pose before the next run.")
    if okb:
        # say where it really is (live pose) - information, never a refusal
        lp_, _w = live_pose(node, chassis, wait_s=3.0)
        if lp_ is not None:
            hx_, hy_ = COORD[2], COORD[3]
            log("   end check (live pose): %.0f mm from HOME, heading %+.1f" % (
                math.hypot(lp_[0] - hx_, lp_[1] - hy_), lp_[2] - 90.0))
    log("M1 DONE: sprayed %s, %s" % (sprayed, "back at the start" if okb else "return stopped early - NOT home"))
    return 0 if okb else 1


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
CREEP_MM = float(_E.get("M1_CREEP_MM", "200"))   # fixed creep when the camera cannot size M1: 18:50 the camera-stopped creep found the spray spot at 206 mm; 150 left it short (operator 17:06, 19:14)
CREEP_DUTY = 22                                   # the drive's proven slow duty (BASE in scurve.py)
CREEP_NOSE_STOP_MM = 70.0   # 2026-11-21 audit: was 30 with a ~40 mm coast = contact.                         # stop if anything gets this close to the nose
# 2026-10-26 17:20: the spray distance was blind - the creep was a fixed 150 mm from a
# stop computed from M1's COORDINATES, so a HOME placed 40 mm off left the spray ~100 mm
# short. The operator put the rover at the PERFECT spray spot: M1 (the cup) is 250 px of
# 640 wide there (0.391; 20 frames, 248-251). The creep now stops when M1 looks that
# big. ONE straight creep - it never backs up or turns to fine-tune (operator: "make
# sure it doesn't tweak at the zone").
CREEP_CAM_WFRAC = float(_E.get("M1_CAM_WFRAC", "0"))      # 0 = no calibration: fixed creep
CREEP_MAX_MM = 300.0                                       # the camera may ask for more, never past this
CREEP_COAST_MM = 40.0                                      # the slow creep coasts ~40 mm after the cut
CREEP_CAM_LAG_MM = 10.0                                    # each width is ~0.16 s old: ~10 mm of creep
CAM_URL = "http://127.0.0.1:8095/api/camera"               # the detector itself: ~6 Hz, ~0.02 s old


CAM_CENTRE_DEG = 8.0          # M1 is dead ahead when the creep starts. 2026-10-26 18:15 the camera
CAM_HFOV_DEG = 60.0           # could not see the M1 cup and the creep tracked the OBSTACLE pot at
                              # +19 deg ("cup" too): its size hardly changes, the fit asked for
                              # 2510 mm and the creep ran to its 300 mm limit. Centre only.


def cam_m1_width(min_conf=0.4):
    """Width (fraction of the frame) of the M1 cup the camera sees DEAD AHEAD now, or None."""
    import json as _j, urllib.request as _u
    try:
        with _u.urlopen(CAM_URL, timeout=0.25) as r:
            d = _j.load(r)
    except Exception:
        return None
    meta = d.get("meta") or {}
    W = float(meta.get("width") or 640)
    best = None
    for x in meta.get("detections") or []:
        b = x.get("box")
        if not b or x.get("label") not in M1_LABELS or float(x.get("conf") or 0) < min_conf:
            continue
        off = abs((b[0] + b[2]) / 2.0 - W / 2.0)
        if off * CAM_HFOV_DEG / W > CAM_CENTRE_DEG:        # not dead ahead: not M1
            continue
        key = (x.get("label") != "cup", off)                # the cup first, then the most central
        if best is None or key < best[0]:
            best = (key, (b[2] - b[0]) / W)
    return None if best is None else best[1]


def creep(chassis, mm, log, cam_wfrac=0.0):
    """After pointing + centring on M1 from the safe distance: roll STRAIGHT in
    `mm` more, slowly, on the wheel encoders, so the spray lands from closer.
    Turning never happens this close to the pot (the nose corners would sweep
    within ~10 mm of it). Stops early if the LiDAR sees anything within
    CREEP_NOSE_STOP_MM of the nose. Returns the mm actually driven."""
    if mm <= 0:
        return 0.0
    cam = []                                       # (travel mm, 1 / width) - 1/width is LINEAR in distance
    if cam_wfrac > 0:
        w0 = cam_m1_width()
        if w0 is not None and w0 >= cam_wfrac:
            log("   M1 already looks %.0f px wide (spray spot: %.0f) - no creep" % (w0 * 640, cam_wfrac * 640))
            return 0.0
        if w0 is None:
            log("   camera does not see M1 - fixed %.0f mm creep" % mm); cam_wfrac = 0.0
        else:
            cam.append((0.0, 1.0 / w0)); mm = CREEP_MAX_MM
    chassis.reset_travel(); chassis.pump(0.1)
    t0 = time.time(); why = "done"; t_cam = 0.0; aim = None; seen_t = time.time()
    while True:
        chassis.duty(CREEP_DUTY, CREEP_DUTY)
        chassis.pump(0.05)
        w = chassis.travelled_mm()
        if cam_wfrac > 0 and time.time() - t_cam >= 0.15:
            t_cam = time.time()
            wf = cam_m1_width()
            if wf is None and time.time() - seen_t > 0.5:
                # lost M1 mid-creep: nothing else can judge the distance (M1 is below the
                # LiDAR plane) - never more than the plain fixed creep
                why = "camera lost M1 - fixed %.0f mm creep" % CREEP_MM
                cam_wfrac = 0.0; aim = None; mm = CREEP_MM
            if wf is not None:
                seen_t = time.time()
                cam.append((w, 1.0 / wf))
                if wf >= cam_wfrac:
                    why = "M1 looks %.0f px wide (spray spot %.0f)" % (wf * 640, cam_wfrac * 640); break
                if len(cam) >= 4 and cam[-1][0] - cam[0][0] >= 25.0:
                    n = len(cam); mx = sum(c[0] for c in cam) / n; my = sum(c[1] for c in cam) / n
                    sxx = sum((c[0] - mx) ** 2 for c in cam)
                    a = sum((c[0] - mx) * (c[1] - my) for c in cam) / sxx if sxx > 0 else 0.0
                    if a < 0:                      # closing in: where does M1 reach the spray-spot size?
                        aim = mx + (1.0 / cam_wfrac - my) / a
                        if aim > 1.5 * CREEP_MAX_MM and len(cam) >= 6 and cam[-1][0] - cam[0][0] >= 60.0:
                            # not believable (18:15: 2510 mm - it was not M1): the fixed creep. Judged
                            # only on a settled fit - early readings are noisy and wrongly tripped it
                            why = "camera prediction %.0f mm is not believable - fixed %.0f mm creep" % (aim, CREEP_MM)
                            cam_wfrac = 0.0; aim = None; mm = CREEP_MM
        if aim is not None and w >= min(aim + CREEP_CAM_LAG_MM, CREEP_MAX_MM) - CREEP_COAST_MM:
            why = "camera: M1 reaches the spray-spot size at %.0f mm - cut for the coast" % aim; break
        if w >= mm - CREEP_COAST_MM:               # ~40 mm coast at this duty
            if cam_wfrac > 0:
                why = "max creep %.0f mm" % CREEP_MAX_MM
            break
        s_ = chassis.scan()
        if s_ is not None:
            c = S.corridor_clear_mm(s_.ranges, s_.angle_min, s_.angle_increment, s_.range_max,
                                    0.0, S.CORRIDOR_HALF_MM, 1000.0)
            if c is not None and c - FRONT <= CREEP_NOSE_STOP_MM:
                why = "something %.0f mm from the nose" % (c - FRONT); break
        if time.time() - t0 > mm / 40.0 + 4.0:
            why = "timeout"; break
    chassis.stop(); chassis.pump(0.4)
    got = chassis.travelled_mm()
    log("   crept %.0f mm closer (%s)" % (got, why))
    if cam_wfrac > 0:
        wf = cam_m1_width()
        if wf is not None:
            log("   M1 now %.0f px wide (spray spot %.0f)" % (wf * 640, cam_wfrac * 640))
    return got


def recover_to_start(node, chassis, turn, frame, log):
    """The curve back stopped off its line: don't strand the rover. Turn so the
    TAIL points at the start, reverse straight to it (rear guard on), done.
    Positions are the same pose frame the drive used."""
    import scurve, m2_run
    od = scurve._Pose(node); t = time.time()
    while od.v is None and time.time() - t < 2.0:
        chassis.pump(0.05)
    node.destroy_subscription(od.sub)
    if od.v is None:
        log("   recovery: no pose - stopping here"); return False
    ox0, oy0, oyaw0 = frame
    dx, dy = od.v[0] - ox0, od.v[1] - oy0
    c_, s_ = math.cos(-oyaw0), math.sin(-oyaw0)
    px, py = dx * c_ - dy * s_, dx * s_ + dy * c_
    th = math.degrees(math.atan2(math.sin(od.v[2] - oyaw0), math.cos(od.v[2] - oyaw0)))
    dist = math.hypot(px, py)
    if dist < 60:
        return True
    tail_to_start = math.degrees(math.atan2(py, px))      # the nose must point AWAY from the start
    t_by = (tail_to_start - th + 180.0) % 360.0 - 180.0
    log("   recovery: %.0f mm from the start - turn %+.1f so the tail faces it, then reverse straight"
        % (dist, t_by))
    if abs(t_by) > 1.5:
        ok, _, why = turn.by(t_by, "tail to the start")
        if not ok:
            log("   recovery turn stopped: %s" % why); return False
    back, why = m2_run.reverse_patient(chassis, dist)
    log("   recovery reverse: %.0f of %.0f mm (%s)" % (back, dist, why))
    return why == "completed" or back >= dist - NEAR_HOME_MM


HOME_REDRIVE_MM = 60.0     # further than this from HOME at the end of the return: drive back onto it...
HOME_REDRIVE_MAX_TURN = 30.0   # ...only if that needs no big pivot: 18:10, +69 then -64 deg moved it from 95 to 104 mm
HOME_BEND_MM = 500.0       # the way back bends onto real HOME over this last stretch
HOME_BEND_MAX_MM = 250.0   # further off than this it is not "a bit off HOME": keep the run's own start
# 2026-11-12 operator: M1 ended 40 mm too far BACK (live pose said 23 mm off HOME). The way back ends
# this far FORWARD of HOME (arena +y = forward at heading 90). Venue file: M1_HOME_FWD_MM.
M1_HOME_FWD_MM = float(_E.get("M1_HOME_FWD_MM", "0"))
HOME_END = (G.HOME_XY[0], G.HOME_XY[1] + M1_HOME_FWD_MM)


def path_to_home(path, frame, log=None):
    """The way back ends on real HOME, not on where this run started, so errors cannot add up from run
    to run. path[0] = the run's start in the frame (x, y, yaw) that scurve.follow steers in. Only the
    last HOME_BEND_MM moves, smoothly, and the far end (M1, the obstacle side) stays as driven."""
    if frame is None or len(path) < 2:
        return path
    dx, dy = HOME_END[0] - frame[0], HOME_END[1] - frame[1]
    c, s_ = math.cos(-frame[2]), math.sin(-frame[2])
    hx, hy = dx * c - dy * s_, dx * s_ + dy * c
    ex, ey = hx - path[0][0], hy - path[0][1]
    off = math.hypot(ex, ey)
    if off > HOME_BEND_MAX_MM:
        if log:
            log("   this run started %.0f mm from HOME - too far to bend onto it, going back to its start" % off)
        return path
    out, along = [], 0.0
    for i, (x, y) in enumerate(path):
        if i:
            along += math.hypot(x - path[i - 1][0], y - path[i - 1][1])
        w = max(0.0, 1.0 - along / HOME_BEND_MM) ** 2
        out.append((x + w * ex, y + w * ey))
    if log and off > 5.0:
        log("   this run started %.0f mm from HOME: the way back bends onto real HOME" % off)
    return out


def finish_on_home(node, chassis, turn, log, safety, safety_rev):
    """2026-10-30 test campaign: M1 returned to where THAT RUN started and turned to the heading THAT
    RUN started with, so errors added up: 7, 16, 19, 19, 37, 57, 84 mm and +5.4 deg over 7 runs. End on
    absolute HOME instead, on the live pose (M2 already does). False = could not confirm it."""
    import scurve
    lp, why = live_pose(node, chassis, wait_s=4.0)
    if lp is None:
        log("   no live pose at the end (%s) - cannot square on HOME" % why)
        return False
    x, y, h = lp[0] - R2_TO_CARPET[0], lp[1] - R2_TO_CARPET[1], lp[2]
    d = G.dist_mm((x, y), HOME_END)
    rev, dt = True, None
    if d > HOME_REDRIVE_MM:
        to_home = G.bearing_deg((x, y), HOME_END)
        d_fwd, d_rev = G.diff_deg(to_home, h), G.diff_deg(G.norm_deg(to_home + 180.0), h)
        rev = abs(d_rev) <= abs(d_fwd)
        dt = d_rev if rev else d_fwd
        if abs(dt) > HOME_REDRIVE_MAX_TURN:
            log("   %.0f mm from HOME (live pose), to one side: not worth two big pivots - the next run's way back bends onto it" % d)
            dt = None
    if d > HOME_REDRIVE_MM and dt is not None:
        log("   %.0f mm from HOME (live pose): turning %+.1f, then %s onto it" % (d, dt, "reversing" if rev else "forward"))
        if abs(dt) > 3.0:
            okt, _, whyt = turn.by(dt, "line up with HOME")
            if not okt:
                log("   could not line up with HOME: %s" % whyt)
                return False
            lp, why = live_pose(node, chassis, wait_s=4.0)
            if lp is None:
                log("   no live pose after lining up (%s)" % why)
                return False
            x, y = lp[0] - R2_TO_CARPET[0], lp[1] - R2_TO_CARPET[1]
        n = max(6, int(G.dist_mm((x, y), HOME_END) / 10.0))
        hx, hy = HOME_END
        path = ([(hx + (x - hx) * i / n, hy + (y - hy) * i / n) for i in range(n + 1)] if rev
                else [(x + (hx - x) * i / n, y + (hy - y) * i / n) for i in range(n + 1)])
        okf, whyf, done, _ = scurve.follow(chassis, node, path, log, reverse=rev,
                                           safety=safety_rev if rev else safety, frame=(0.0, 0.0, 0.0))
        log("   back onto HOME: %s (%.0f mm)" % ("ok" if okf else whyf, done))
        if not okf:
            return False
    for _try in range(2):
        lp, why = live_pose(node, chassis, wait_s=4.0)
        if lp is None:
            log("   no live pose to square on (%s)" % why)
            return False
        off = G.diff_deg(90.0, lp[2])
        if abs(off) <= 1.5:
            log("   square on HOME: %+.1f deg off" % -off)
            return True
        okt, _, whyt = turn.by(off, "square on HOME")
        log("   squared on HOME %+.1f deg: %s" % (off, "ok" if okt else whyt))
        if not okt:
            return False
    return True


def firewall_return(node, chassis, turn, act, log, path, frame, yaw0, safety_rev, safety=None):
    """Operator 2026-10-30 "firewall": go to M1, and on the way back spray 6 s while going
    backwards. No camera, no creep, no spray at M1: the same line as M1, reversed, with the pump
    on. The pump starts just before the wheels: the pump's switch-on spike can stop motor commands
    reaching the board, and the bridge's motor watchdog needs real duty to notice and recover."""
    import scurve, urllib.request
    log(""); log("4. BACK TO THE START, SPRAYING %.0f s WHILE REVERSING" % (FIREWALL_SPRAY_MS / 1000.0))
    chassis.stop(); chassis.pump(0.5)
    sprayed = act.spray(FIREWALL_SPRAY_MS)
    if not sprayed:
        log("   the spray did not start - reversing home anyway")
    okb, whyb, doneb, _ = scurve.follow(chassis, node, path_to_home(path, frame, log), log, reverse=True, safety=safety_rev, frame=frame)
    log("   %s after %.0f mm (%s)" % ("home" if okb else "STOPPED", doneb, whyb))
    if not okb:
        try:                                  # stopped short: no spraying on one spot
            urllib.request.urlopen(urllib.request.Request("http://127.0.0.1:8087/stop", method="POST"), timeout=3).read()
            log("   pump off")
        except Exception as e:
            log("   could not send pump off (it stops by itself within 6 s): %s" % e)
        if "off the path" in whyb:
            okb = recover_to_start(node, chassis, turn, frame, log)
    if okb:
        if not face_start(node, chassis, turn, yaw0, log) or not finish_on_home(node, chassis, turn, log, safety or safety_rev, safety_rev):
            okb = False
            log("   back at the start but NOT confirmed on HOME facing forward - NOT home")
    else:
        log("   NOT turning: the way back stopped (%s) - the rover stays where it is." % whyb)
        log("   Carry it back to HOME facing forward and press Reset Pose before the next run.")
    if okb:
        lp_, _w = live_pose(node, chassis, wait_s=3.0)
        if lp_ is not None:
            log("   end check (live pose): %.0f mm from HOME, heading %+.1f" % (
                math.hypot(lp_[0] - COORD[2], lp_[1] - COORD[3]), lp_[2] - 90.0))
    log("FIREWALL DONE: sprayed %s, %s" % (sprayed, "back at the start" if okb else "return stopped early - NOT home"))
    return 0 if okb else 1


def face_start(node, chassis, turn, yaw0, log):
    """Turn back to the heading the rover started with (odometry yaw). True = facing forward.
    2026-10-29 audit: it returned nothing, so a failed or refused turn still logged
    "back at the start" and exit 0 (16:10 handed the refill a rover 25 deg crooked)."""
    y = odom_yaw_deg(node, chassis)
    if y is None or yaw0 is None:
        log("   no odometry yaw - not squaring"); return False
    d = (yaw0 - y + 180.0) % 360.0 - 180.0
    if abs(d) <= 1.5:
        log("   facing forward (%+.1f deg off)" % -d); return True
    ok, _, why = turn.by(d, "face forward")
    log("   turned %+.1f deg to face forward: %s" % (d, "ok" if ok else why))
    if not ok:
        return False
    y2 = odom_yaw_deg(node, chassis)
    off = None if y2 is None else (yaw0 - y2 + 180.0) % 360.0 - 180.0
    if off is not None and abs(off) > 4.0:
        log("   still %+.1f deg off forward after the turn" % -off); return False
    return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", action="store_true")
    # 2026-11-21: the nose stand-off before the creep is a venue setting (M1_STOP_MM); 200 put the nose INTO the pot
    ap.add_argument("--stop-mm", type=float, default=float(_E.get("M1_STOP_MM", "200")))
    ap.add_argument("--firewall", action="store_true", help="to M1, then spray 6 s while reversing home")
    a = ap.parse_args()
    t0 = time.time()
    def log(*x):
        print("%s %6.1fs %s" % (time.strftime("%H:%M:%S"), time.time() - t0,
                                " ".join(str(v) for v in x)), flush=True)
    rclpy.init()
    # SIGTERM (Cortex STOP) -> the same path as Ctrl-C, with ROS still up, so the
    # finally below sends the motor stop at once. rclpy's own SIGTERM handler shut
    # ROS down FIRST, the stop could not be published, and only the bridge's
    # 0.7 s deadman stopped the wheels (2026-10-26 audit, STOP test on m1_run).
    signal.signal(signal.SIGTERM, _sigterm_to_interrupt)
    node = R.RoverNode(); chassis = R.Chassis(node, log=log)
    pose = PoseEstimator(); perc = R.Perception(node, pose, log=log)
    act = R.Actuators(node, log=log)
    chassis.pump(1.0)
    armed = False
    try:
        if node.estop.blocking():
            log("ESTOP LATCHED - not moving"); return 1
        blocked, lwhy = lidar_health.check(chassis)
        log("LIDAR: %s" % lwhy)
        if blocked:
            log("NOT moving - I cannot see ahead."); return 1
        # 2026-10-26 audit: ONE mode. The old LiDAR-box flow (no venue file) and
        # M1_MODE steer/scurve/legs were reachable by a missing file or one venue
        # line, and none of them is the proven M1 (tag M1-FINAL-20261026). Deleted.
        if not COORD:
            log("NO VENUE FILE (~/.fpms_m1_venue with M1_X, M1_Y, R2_HOME_X, R2_HOME_Y) - not moving"); return 1
        if _E.get("M1_MODE", "aim") != "aim":
            log("M1_MODE=%s is not supported (only aim) - not moving" % _E.get("M1_MODE")); return 1
        # ---- 1. M1 from its COORDINATES and the live pose ------------------
        if True:
            mx, my, hx, hy = COORD
            lp, lwhy = live_pose(node, chassis, wait_s=10.0)
            # 2026-10-26 20:30: M1 pressed straight after Reset Pose, while the pose was
            # still learning the room (~3 s, rover still) - it refused instead of waiting.
            t_learn = time.time()
            while lp is None and "learning the room" in lwhy and time.time() - t_learn < 15.0:
                log("   waiting for the pose to finish learning the room from HOME (keep still)...")
                chassis.pump(1.0)
                lp, lwhy = live_pose(node, chassis)
            # 2026-11-06 forest: one start read heading 103.5 at score 0.30 (a minute later 89.0 at 0.94) and
            # planned toward the wrong place. Wait for a GOOD match before planning on it.
            t_sc = time.time()
            while lp is not None and _score(lwhy) < START_MIN_SCORE and time.time() - t_sc < 15.0:
                log("   pose match score %.2f is too low to plan on (want %.2f) - looking again" % (_score(lwhy), START_MIN_SCORE))
                chassis.pump(1.0)
                lp, lwhy = live_pose(node, chassis)
            if lp is not None and _score(lwhy) < START_MIN_SCORE:
                log("NOT MOVING: my position match stayed weak (score %.2f) for 15 s - keep people and moving "
                    "things away from me, then run again" % _score(lwhy))
                return 1
            if a.run:
                # 2026-11-21 operator "Rover guides me": start ON the HOME mark, or every turn changes run to run
                import home_gate
                okh, whyh = home_gate.check(log=log)
                log("HOME MARK: %s" % whyh)
                if not okh:
                    log("M1 STOPPED: NOT moving - not on the HOME mark: %s" % whyh)
                    return 1
            if lp is not None and math.hypot(lp[0] - hx, lp[1] - hy) < 250 and abs(lp[2] - 90.0) < 20:
                px, py, ph = lp
                src = "LIVE POSE (%s): rover at (%.0f, %.0f) heading %.1f" % (lwhy, px, py, ph)
            else:
                home_ok, home_why = at_home(perc, chassis)
                log("HOME CHECK: %s - %s (pose: %s)" % ("OK" if home_ok else "NOT AT HOME", home_why,
                    lwhy if lp is None else "(%.0f, %.0f) h %.1f - too far from HOME" % lp))
                if not home_ok:
                    log("NOT MOVING. Put the rover in its HOME box facing forward, then run again.")
                    return 1
                # 2026-10-26 16:04: carried back to HOME after a stopped run, the HOME
                # check passed - but the drive steers on /fpms/pose/arena, which still
                # said (593, 964). Never drive on a pose that is not fixed at HOME.
                log("NOT MOVING: my live position is not fixed at HOME (%s). Put me on HOME facing "
                    "forward and press Reset Pose, then run again." % lwhy)
                return 1
            world = math.degrees(math.atan2(my - py, mx - px))       # 0 = +x, 90 = +y
            rel = (world - ph + 180.0) % 360.0 - 180.0                 # + = left of the nose
            box = (rel, math.hypot(mx - px, my - py), 0.0)
            log("1. M1 from COORDINATES (%.0f, %.0f) - %s: %+.1f deg left, %.0f mm"
                % (mx, my, src, box[0], box[1]))
        import scurve
        if True:  # the one mode: aim
            sc, swhy = scurve.plan_aim(aim_clear.points(chassis), box[0], box[1], a.stop_mm + FRONT)
            # 2026-10-30: was 2 x 2 s - people near the line must not end the mission; they move
            for _retry in range(15):
                # 2026-10-26 21:15: one start found no clear line, the very next scan (16 s
                # later, nothing moved) planned normally - something passed through the view.
                # Look again before giving up.
                if sc is not None:
                    break
                log("PLAN: %s - looking again in 2 s" % swhy)
                chassis.pump(2.0)
                sc, swhy = scurve.plan_aim(aim_clear.points(chassis), box[0], box[1], a.stop_mm + FRONT)
            if sc is None:
                log("PLAN: %s - NOT MOVING" % swhy); return 1
            log("PLAN: turn %+.1f on the spot (%.1f past M1) so the line ahead clears the obstacle by"
                " %.0f mm; straight %.0f mm; %s; stop %.0f mm short facing M1, point + camera-centre,"
                " creep %.0f mm closer, spray, back out, the same line back, turn back to face forward"
                % (sc["face"], sc["face"] - box[0], sc["clear"] or -1, sc["straight"],
                   "M1 is on the line - no curve" if sc["R"] is None else
                   "then ONE gentle curve (radius %.0f mm) of %+.1f deg until M1 is dead ahead" % (sc["R"], sc["psi"]),
                   a.stop_mm + FRONT, CREEP_MM))
        if not a.run:
            log("(plan only - --run to do it)"); return 0
        if not act.arm(True):
            return 1
        armed = True
        turn = StrongTurn(chassis, pose, log=lambda *x: None)
        rc = run_scurve(a, box, node, chassis, turn, act, log, sc, need_cam=True)
        # ONE RE-PLAN (operator 2026-11-05 "We need to fix M1"): something the HOME scan could not see
        # stopped it. It is back at the start facing forward: plan again on a fresh scan PLUS what
        # stopped it, and go once more. No clear line = stays home, as before.
        blk = getattr(a, "_blockers", None)
        if rc == 1 and blk and getattr(a, "_back_at_start", False):
            a._replanned, a._blockers, a._blk_world = True, None, blk
            lp2, lwhy2 = live_pose(node, chassis, wait_s=6.0)
            if lp2 is None:
                log("RE-PLAN: no live pose (%s) - not trying again" % lwhy2); return rc
            px2, py2, ph2 = lp2
            c_, s_ = math.cos(math.radians(-ph2)), math.sin(math.radians(-ph2))
            local = [((bx - px2) * c_ - (by - py2) * s_, (bx - px2) * s_ + (by - py2) * c_) for bx, by in blk]
            world2 = math.degrees(math.atan2(my - py2, mx - px2))
            box = ((world2 - ph2 + 180.0) % 360.0 - 180.0, math.hypot(mx - px2, my - py2), 0.0)
            log(""); log("RE-PLAN from the start: a fresh scan plus %d point(s) of what stopped me (%s); M1 %+.1f deg, %.0f mm"
                         % (len(local), ", ".join("(%.0f, %.0f)" % p for p in local[:6]), box[0], box[1]))
            sc2, why2 = scurve.plan_aim(aim_clear.points(chassis) + local, box[0], box[1], a.stop_mm + FRONT)
            if sc2 is None:
                log("RE-PLAN: %s - staying home, NOT trying again" % why2); return rc
            log("RE-PLAN: turn %+.1f on the spot (was %+.1f), the line clears everything by %.0f mm; straight %.0f mm; %s"
                % (sc2["face"], sc["face"], sc2["clear"] or -1, sc2["straight"],
                   "no curve" if sc2["R"] is None else "then one curve (radius %.0f mm) of %+.1f deg" % (sc2["R"], sc2["psi"])))
            return run_scurve(a, box, node, chassis, turn, act, log, sc2, need_cam=True)
        return rc
    finally:
        try:
            chassis.stop()
        except Exception:
            pass
        try:
            if armed:
                act.arm(False)
        except Exception:
            pass
        node.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    rc = main()
    if rc == 0 and CHAIN_REFILL:
        rc = run_refill_chain(print)
    sys.exit(rc)
