"""The mission: out, around, dock, confirm, spray, back the same way.

    TURN 1   one strong rotation
    MOVE 1   straight, past the obstacle
    TURN 2   one strong rotation, onto the bearing to the target
    MOVE 2   straight, stopping ARRIVE_MM short of the target
    CONFIRM  the camera must see it before the pump runs
    SPRAY
    RETURN   the outbound legs, reversed, with + made -

WHAT "THE RETURN IS THE OUTBOUND WITH THE SIGN FLIPPED" MEANS HERE
------------------------------------------------------------------
Literally that, and nothing else is allowed on top of it. The previous build
multiplied every reverse leg by 1.30 and floored the first one at 700mm. Both
were added when retrace legs genuinely finished short - but both causes were
later fixed at source (the leg list records the MEASURED distance, and the
reverse carries its own coast compensation), and the 30% became pure inflation
on already-correct numbers. A 900mm outbound leg was reversed 1170mm. That is
the "+300mm on the first movement backwards" the operator reported.

If a return leg finishes short, fix the leg that measured it. Do not add a
number here.
"""
import time

from . import geometry as G
from . import planner as P
import os
from .motion import StrongTurn, StraightDrive, TURN_TOL_DEG


ARRIVE_MM = 462.0         # BODY front to the target when we stop. OPERATOR
                          # 2026-09-04: 312, then "150mm more far away".
ARRIVE_TOL_MM = 80.0      # a leg that ends this far past ARRIVE has arrived
# 2026-10-30 operator: "M2 closer, more precision". Live-pose distance to M2's centre at the spray.
# MEASURED by the operator: 418 here = 150 mm of real gap, so gap = this - 268. 350 = ~82 mm of gap.
M2_STOP_MM = float(os.environ.get("M2_STOP_MM", "200"))   # 2026-11-12 operator: 150 mm closer to the tree (was 350)
# 2026-11-06 operator (forest): "at M2, when it goes forward and stops, it turns 35 degrees [right],
# then sprays, then comes back" - after the final approach, before the spray; turned back after it.
M2_SPRAY_TURN_DEG = float(os.environ.get("M2_SPRAY_TURN_DEG", "0"))   # - = right (+ turns left). 2026-11-12 operator: green tree dead ahead -> spray STRAIGHT (forest was -35)
LEG2_LIVE = True          # 2026-11-13: the last outbound leg is aimed from the LIVE pose at the planned stop
LEG2_MAX_FIX_DEG = 35.0   # ...unless the live answer is this far from the plan (then the pose is suspect)
LEG2_MAX_FIX_MM = 300.0
FINAL_MIN_TURN_DEG = 2.0  # nearer than this: leave the heading alone
# 2026-11-15 operator: "it should face 2 degrees more right at M2". Added to the FINAL aim (- = right).
# 2026-11-16 20:26 (Zone 2 M2): "sprayed too much to left" with -2.0 and AT SPRAY +0.3 off the aim -> -4.0.
M2_AIM_BIAS_DEG = float(os.environ.get("M2_AIM_BIAS_DEG", "-4.0"))
# 2026-11-16 20:26 operator: "sprayed too much to the left" AGAIN - AT SPRAY said the nose was +0.3 deg off the pose aim,
# so the turn was right and the POSE's idea of where the tree is was wrong. The camera cannot name this tree (baseball
# bat, toothbrush, bowl - every M2 log). So at the spray point, aim at the tree the LiDAR SEES, the way M1 has aimed
# since 11-15 (m1_sense.lidar_pick, M1 hit the plant): the nearest return cluster within M2_LIDAR_WIN_DEG of where the
# pose puts the tree, its angular MIDDLE, agreed by 2 of 3 fresh scans. No bias on a LiDAR aim (it sees the tree
# itself). Nothing qualifying = the pose aim, exactly as before. M2_LIDAR_AIM=0 turns it off.
M2_LIDAR_AIM = os.environ.get("M2_LIDAR_AIM", "1") != "0"
M2_LIDAR_WIN_DEG = 15.0
M2_LIDAR_MIN_R = 150.0      # mm; the pre-flight proves nothing of the rover's own is under 15 cm
M2_LIDAR_MAX_R = 450.0      # the tree is ~200 mm out here; anything past this is not it
M2_LIDAR_GAP_MM = 60.0
M2_LIDAR_MIN_PTS = 3
M2_LIDAR_SCANS = 3
M2_LIDAR_AGREE_DEG = 4.0
M2_LIDAR_MIN_TURN_DEG = 2.0
FIND_WIN_DEG = 45.0          # 2026-11-21: look for the REAL tree this far either side of where the pose puts it
FIND_MAX_R_MM = 900.0        # ... and this far out (the dock can be ~500 mm from it)
TREE_POS_TOL_MM = float(os.environ.get("M2_TREE_POS_TOL", "300"))   # a cluster this close to M2's coordinate IS the tree
# 2026-12-04 operator "it also sprayed too much right of the zone": a person stood ~25 cm from M2 (camera: 'Aryan').
# Their cluster, 253-265 mm from M2's coordinate, passed the 300 mm gate whenever the tree's own cluster did not win,
# and the FINAL turned onto THEM (16:06: -24.8 deg, then sprayed ~37 deg right of the tree; 15:56: -22.8 deg). The real
# tree measured 49 and 99 mm from the coordinate. The FINAL approach (M2's last aim, close-in and spray aim) now only
# takes a cluster within this; nothing that close = the pose aim it already checked (FINAL check), spraying from there.
FINAL_TREE_TOL_MM = float(os.environ.get("M2_FINAL_TREE_TOL", "150"))
TREE_MAX_W_MM = 250.0        # wider than this is not the trunk / pot (a wall, two people)
TREE_FACE_TO_CENTRE_MM = 40.0  # the LiDAR sees the trunk's face; its centre is ~this further
FINAL_STALL_S = 0.6          # close-in: no 5 mm of progress for this long = touching something low -> stop
FINAL_TREE_STANDOFF_MM = float(os.environ.get("M2_FINAL_STANDOFF_MM", "290"))   # 2026-11-22: per target (M1 sprays further out).   # close in until the tree is this far from the LiDAR (proven runs: guard at 286-300)


def lidar_clusters(points):
    """points: [(bearing deg + = left, range mm)] in scan order -> [(middle bearing, nearest range, n points, width mm)]."""
    import math
    cl, cur = [], []
    for q in points:
        if cur:
            a_ = cur[-1]
            xa, ya = a_[1] * math.cos(math.radians(a_[0])), a_[1] * math.sin(math.radians(a_[0]))
            xb, yb = q[1] * math.cos(math.radians(q[0])), q[1] * math.sin(math.radians(q[0]))
            if math.hypot(xa - xb, ya - yb) >= M2_LIDAR_GAP_MM:
                cl.append(cur); cur = []
        cur.append(q)
    if cur:
        cl.append(cur)
    out = []
    for c in cl:
        if len(c) < M2_LIDAR_MIN_PTS:
            continue
        a0, a1 = c[0], c[-1]
        w = math.hypot(a0[1] * math.cos(math.radians(a0[0])) - a1[1] * math.cos(math.radians(a1[0])),
                       a0[1] * math.sin(math.radians(a0[0])) - a1[1] * math.sin(math.radians(a1[0])))
        out.append(((min(q[0] for q in c) + max(q[0] for q in c)) / 2.0, min(q[1] for q in c), len(c), w))
    return out


def lidar_tree_pick(points, exp_b, win=None):
    """points: [(bearing deg + = left, range mm)] in scan order. The cluster whose angular middle is nearest
    exp_b, inside the window -> (middle bearing, nearest range, n points) or None. (m1_sense.lidar_pick.)"""
    import math
    cl, cur = [], []
    for q in points:
        if cur:
            a_ = cur[-1]
            xa, ya = a_[1] * math.cos(math.radians(a_[0])), a_[1] * math.sin(math.radians(a_[0]))
            xb, yb = q[1] * math.cos(math.radians(q[0])), q[1] * math.sin(math.radians(q[0]))
            if math.hypot(xa - xb, ya - yb) >= M2_LIDAR_GAP_MM:
                cl.append(cur); cur = []
        cur.append(q)
    if cur:
        cl.append(cur)
    best = None
    for c in cl:
        if len(c) < M2_LIDAR_MIN_PTS:
            continue
        mid = (min(q[0] for q in c) + max(q[0] for q in c)) / 2.0
        if abs(mid - exp_b) > (win or M2_LIDAR_WIN_DEG):
            continue
        if best is None or abs(mid - exp_b) < abs(best[0] - exp_b):
            best = (mid, min(q[1] for q in c), len(c))
    return best


def lidar_front_points(scan, max_r=None):
    """LaserScan -> [(bearing deg, range mm)] within +-60 deg of the nose and the M2 range window, in scan order."""
    import math
    out = []
    for i, r in enumerate(scan.ranges):
        b = math.degrees(scan.angle_min + i * scan.angle_increment)
        b = (b + 180.0) % 360.0 - 180.0
        if r and M2_LIDAR_MIN_R <= r * 1000.0 <= (max_r or M2_LIDAR_MAX_R) and abs(b) <= 60.0:
            out.append((b, r * 1000.0))
    out.sort(key=lambda q: q[0])
    return out
# 2026-11-15 17:41 operator: "sprayed a bit too much on left. This is a recurring issue ... shouldn't happen again".
# AUDIT: the final aim was OPEN LOOP - the turn trusted its own measurement (that run: x0.18 of calibration, a 36 deg
# aim in 4 bursts) and nothing checked it; and live_pose() accepts a reading up to 2 s old while fpms_pose takes no
# fixes ~0.8 s after a pivot, so the post-turn read could be the PRE-turn pose (the 218 mm stop for 200). Now the aim is
# CLOSED on a FRESH live pose (a fix made after the rover stopped): re-turn while off by more than FINAL_AIM_TOL_DEG,
# and check once more after the move in, before the spray. Every run logs "AT SPRAY: ... off the nose".
FINAL_AIM_TOL_DEG = 2.0
FINAL_AIM_TRIES = 3
FINAL_SETTLE_S = 1.0
FINAL_FRESH_WAIT_S = 3.0
FINAL_SPRAY_REAIM_DEG = 3.0     # after the move in: re-aim only beyond this (the nose is ~200 mm from the tree)
FINAL_SPRAY_REAIM_MAX_DEG = 20.0
FINAL_MAX_TURN_DEG = 60.0 # further than this the pose is wrong, not the rover: do not chase it. 2026-11-12: was 25 - M2 MISSED at +16.7 (operator: must NEVER miss)
FINAL_MAX_MM = 350.0      # the most the final approach may add to the proven route
FINAL_MIN_MM = 45.0       # shorter than this the drive cannot do it (cut floor 40 mm)
HOME_TOL_MM = 150.0       # how close the return must actually finish
SPRAY_SETTLE_S = 1.0      # OPERATOR 2026-09-04: "it should full stop, after
                          # 1 second spray for 2 seconds. thats it."
                          # ONE second, and the stillness is measured DURING
                          # it rather than in a second wait afterwards - that
                          # was 1.4s of standing about to answer one question.
SPRAY_STILL_MM = 3.0      # how far the body may move while being checked
SPRAY_CHECK_S = 0.3       # ...and how long that check watches for.
SPRAY_WAIT_S = 3.0        # wait this long for the full stop, then spray anyway
                          # IT HAS TO COME AFTER THE COAST, NOT ACROSS IT.
                          # Folding the stillness check into the whole settle
                          # second meant the body's own coast - 60 to 85mm,
                          # bleeding off over the first part of it - counted
                          # as creep. Run 206 measured 6mm against a 3mm
                          # limit and refused to spray at a target it had
                          # reached to within 10mm. The rover was not moving;
                          # it had just finished moving.
                          # So: stand still for the rest of the second, then
                          # watch for SPRAY_CHECK_S. Same one second, and the
                          # question is asked when the answer means something.
SPRAY_HOLD_EXTRA_S = float(os.environ.get("FPMS_SPRAY_HOLD_S", "2.0"))  # ...and stand still this much longer AFTER the
                          # command, on top of the spray duration itself.
                          #
                          # THE PUMP RUNS ASYNCHRONOUSLY. waterd answers
                          # {"ok": true, "sent": "SPRAY:2000"} the instant the
                          # command leaves - "sent", not "done" - and the pump
                          # then runs for two seconds on its own. The mission
                          # took that reply as completion and started reversing
                          # immediately, so run 197 laid its water down the
                          # return path instead of on the target. The operator
                          # saw it: "It sprayed only while coming back."
                          #
                          # Nothing in the log looked wrong. The spray line
                          # said ok, the dock was 1mm from where it aimed, and
                          # the water still went in the wrong place - which is
                          # the whole argument for holding position until the
                          # action is actually finished rather than until the
                          # command is acknowledged.
ABEAM_TOL_DEG = 8.0       # how close to 90 deg counts as "in line with"
ABEAM_EXTRA_MM = 200.0    # OPERATOR 2026-09-04: back up until the obstacle is
                          # in line, and then this much further.
BACK_MAX_MM = 900.0       # never reverse further than this looking for it
LOOK_AT_ZONE = "M1"       # after backing off, turn LEFT until this is in
                          # front of the rover. Operator calls M1 "the box";
                          # M2 is the vase.
# OPERATOR 2026-09-04: after facing M1, swing further left "so its butt is
# facing a little behind home, clear from obstacle."
#
# That was specified as +45 degrees, measured off run 210's finishing pose,
# and it was right for that pose. It is not a constant. Once the aim onto M1
# started being corrected on the LiDAR, the swing began 18 degrees further
# round and the same +45 put the rear at -28.6 instead of -46: a reverse
# would have landed 271mm from HOME on a line with MINUS 20mm of clearance,
# i.e. through the obstacle.
#
# So turn to the heading that actually points the rear at HOME, which is
# what the 45 was standing in for. Same lesson as the back-off: aim at a
# measurable condition, not at an offset that was only ever true once.
SWING_REAR_AT_HOME = True
SWING_SEARCH_DEG = 40.0   # if the rear line does not clear, look this far
SWING_SEARCH_STEP = 2.0   # either side of it for one that does
FINAL_BACK_MM = 750.0     # OPERATOR 2026-09-04: after the rear is on HOME,
                          # reverse this far and THEN square up. Was 350 with
                          # a second 300mm leg after the turn; one long leg
                          # before the turn is better, because the rover is
                          # still pointing down the line that aims at HOME -
                          # after the turn it is not, so any distance driven
                          # then goes the wrong way. Clamped by the arena,
                          # which on run 219's geometry would have allowed
                          # 622 of the 750 and finished ~102mm from HOME
                          # instead of 181.
FINAL_BACK2_MM = 0.0      # no second leg after the turn. It was 300mm, and
                          # it drove down the BOX heading rather than down
                          # the line that points at HOME - so it closed the
                          # gap in y and left the whole error in x. Run 219
                          # finished 1mm off in depth and 181mm off sideways
                          # for exactly that reason. The distance belongs
                          # before the turn, where the rover is still aimed.
FINAL_SQUARE_TO_DEG = G.HOME_HEADING_DEG
                          # ...to the heading the start box is set on, which
                          # is what "facing 0 degrees, forward" means here:
                          # straight up the arena at the zones. From run
                          # 217's finishing pose that is a 22 degree turn to
                          # the RIGHT, which matches the operator's "around
                          # 30 degrees only".
LOOK_AIM_TRIES = 2        # how many times to correct the aim on the LiDAR
LOOK_AIM_TOL_DEG = 3.0    # ...and how close counts as aimed
LOOK_MAX_LEFT_DEG = 200.0 # a left turn bigger than this is a right turn
                          # taking the scenic route - go the short way and
                          # say so, rather than spending a minute of a
                          # battery on politeness to the word "left".
SPRAY_MS = int(os.environ.get("FPMS_SPRAY_MS", "3000"))           # OPERATOR 2026-10-26 21:55: "make it spray for 3s" (M1 and M2).
                          # 2026-09-04 it was set to 2000 ("Spray for 2 seconds").

# The target is INVISIBLE at pre-flight - it sits below the beam plane at
# 1200mm - so anything keyed on observing it must fall back to the hardcoded
# zone, which is verified to 9mm and must not be "re-measured" into something
# else. See geometry.ZONES.
TARGET_LABELS = {"vase", "potted plant", "pottedplant"}
                          # what the detector calls the zone markers. The
                          # camera used to confirm on whatever was nearest in
                          # bearing regardless of label - across 2026-09-04 it
                          # confirmed on 'cup' as often as 'vase', and once on
                          # 'refrigerator'.
CONFIRM_REQUIRED = False  # OPERATOR, 2026-09-04, after runs 194 and 195 both
                          # docked within 15mm and were then vetoed:
                          # "once it stops at the destination it sprays for
                          # 3 seconds. Thats it."
                          #
                          # The camera check still RUNS and its verdict is
                          # printed - it is worth having on the record, and it
                          # agrees with the LiDAR to about a degree and a half
                          # whenever it fires. It simply no longer holds the
                          # pump. The detector sees the vase in 20% of frames
                          # at 0.23-0.34 confidence, and a 20% witness is not
                          # something to hang a mission on.
                          #
                          # What decides arrival is the LiDAR and the odometry,
                          # which have now put the rover 15mm and 4mm from the
                          # asked standoff on two consecutive runs.


class MissionResult:
    def __init__(self):
        self.dry_run = False
        self.stayed = False         # asked to stay at the target
        self.looked_at = None       # (zone, lidar_saw_it, camera_verdict)
        self.rear_line = None       # (rear_bearing, where a reverse lands, gap)
        self.route = None
        self.legs_driven = []       # (bearing, measured_mm, start_xy) in order
        self.sprayed = False
        self.home_error_mm = None
        self.failed_at = None
        self.notes = []

    def note(self, s):
        self.notes.append(s)

    @property
    def ok(self):
        """Sprayed AND home. Run 196 sprayed and finished 660mm from HOME,
        and printing MISSION COMPLETE over that is how a half-finished run
        gets remembered as a whole one."""
        if self.stayed:
            return self.sprayed and self.failed_at is None
        return (self.sprayed and self.failed_at is None
                and self.home_error_mm is not None
                and self.home_error_mm <= HOME_TOL_MM)

    def summary(self):
        if self.dry_run:
            head = "ROUTE SOLVED - nothing was driven"
        elif self.stayed:
            head = ("REACHED THE TARGET AND SPRAYED" if self.sprayed
                    else "DID NOT REACH THE TARGET")
        elif self.ok:
            head = "MISSION COMPLETE"
        elif self.sprayed:
            head = "SPRAYED, but did not get home"
        else:
            head = "MISSION INCOMPLETE"
        out = [head]
        if self.route is not None:
            out.append(self.route.describe())
        for i, (b, mm, xy) in enumerate(self.legs_driven, 1):
            out.append("  leg %d driven %.0fmm on %+.1f, from (%.0f, %.0f)"
                       % (i, mm, b, xy[0], xy[1]))
        out.append("  sprayed: %s" % self.sprayed)
        if self.looked_at:
            z, lidar, cam = self.looked_at
            out.append("  turned to face %s: LiDAR %s, camera %s"
                       % (z, "saw it" if lidar else "did not see it", cam))
        if self.home_error_mm is not None and self.stayed:
            out.append("  finished %.0fmm from HOME" % self.home_error_mm)
        if self.rear_line:
            rear, end, gap = self.rear_line
            out.append("  rear points %+.1f; a reverse lands (%.0f, %.0f), "
                       "%.0fmm from HOME, clearing the obstacle by %s"
                       % (rear, end[0], end[1], G.dist_mm(end, G.HOME_XY),
                          "n/a" if gap is None else "%.0fmm" % gap))
        if self.home_error_mm is not None:
            out.append("  finished %.0fmm from HOME" % self.home_error_mm)
        if self.failed_at:
            out.append("  FAILED AT: %s" % self.failed_at)
        return "\n".join(out + ["  " + n for n in self.notes])


M2_PRE_FWD_MM = float(os.environ.get("FPMS_M2_PRE_FWD_MM", "50"))   # see Mission.run (booth wall behind HOME)
M2_PRE_FWD_IF_MM = 150.0


M2_SHAPE = os.environ.get("FPMS_M2_SHAPE", "legs")   # 2026-11-21 operator: "doesn't need the curve - turn, go forward, face M2, go forward, spray" (was arc)   # arc = turn, forward, ONE smooth turn, forward (operator 11-21);
                                                    # smooth = the pure-pursuit curve; legs = turn/move/turn/move
M2_LIVE = os.environ.get("FPMS_M2_LIVE", "1") == "1"   # 2026-11-21: re-survey + re-plan after every leg, watch while driving
LIVE_WATCH_EVERY_MM = 50.0    # check the rest of the leg this often (wheel travel)
LIVE_WATCH_GAP_MM = 60.0      # the rest of the leg would pass this close to something = end the leg (floor 85; single
                              # scans size an object +-50 mm, so the watch only fires on a real intrusion)
LIVE_WATCH_HITS = 2           # ... on this many checks in a row
LIVE_TURN_RETRIES = 2         # 2026-11-30: a refused route turn -> make room + re-plan this many times, then short bursts
LIVE_ROOM_MM = 60.0           # ...moving this far away from the blocker each time
LIVE_MAX_REPLANS = 4          # blocked legs before giving up
# 2026-12-02 operator ("check all code for any errors that stop it from moving - I don't want any"): no route at the
# 85 mm floor used to end M2 before it moved ("no two-leg route clears 85mm"). Try these body gaps next - all above
# LIVE_WATCH_GAP_MM, so the live guard does not stop the very leg it was given, and never into a touch.
FALLBACK_GAPS_MM = (70.0, 62.0)
LIVE_MAX_LEGS = 6             # legs in total, whatever happens
LIVE_BACKOFF_MM = 150.0       # boxed in with something close ahead: back off this much once
M2_FACE_TOL_DEG = 2.5                               # after the smooth turn, correct only beyond this
M2_SMOOTH_OUT = os.environ.get("FPMS_M2_SMOOTH", "1") == "1"   # 0 = the old turn / move / turn / move
SMOOTH_OUT_RADII = (300.0, 240.0, 180.0, 120.0, 60.0)            # corner radius, tried largest first
SMOOTH_PATH_FILE = os.path.expanduser("~/.fpms_m2_smooth_path.json")   # the path driven out - the way home reverses it
SMOOTH_FACE_DEG = 12.0                                           # face the path first when it leaves further off the nose
SMOOTH_FRONT_STOP_MM = 60.0                                      # body gap ahead that stops the follow


def _line(a, b, step=10.0):
    d = G.dist_mm(a, b)
    n = max(1, int(d / step))
    return [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n + 1)]


def fillet(a, b, c, r_mm, step=10.0):
    """a -> b -> c with the corner at b rounded (radius r_mm, shrunk if a leg is short). Same as m2_run.fillet_path."""
    import math
    def unit(p_, q_):
        d = G.dist_mm(p_, q_); return ((q_[0] - p_[0]) / d, (q_[1] - p_[1]) / d), d
    (u1, d1), (u2, d2) = unit(b, a), unit(b, c)
    ang = math.acos(max(-1.0, min(1.0, u1[0] * u2[0] + u1[1] * u2[1])))
    if ang > math.radians(170.0) or ang < math.radians(20.0):
        return _line(a, b, step)[:-1] + _line(b, c, step)
    t = min(r_mm / math.tan(ang / 2.0), 0.45 * d1, 0.45 * d2)
    r = t * math.tan(ang / 2.0)
    t1 = (b[0] + u1[0] * t, b[1] + u1[1] * t)
    t2 = (b[0] + u2[0] * t, b[1] + u2[1] * t)
    bis = (u1[0] + u2[0], u1[1] + u2[1]); bl = math.hypot(*bis)
    h = r / math.sin(ang / 2.0)
    o = (b[0] + bis[0] / bl * h, b[1] + bis[1] / bl * h)
    a1, a2 = math.atan2(t1[1] - o[1], t1[0] - o[0]), math.atan2(t2[1] - o[1], t2[0] - o[0])
    da = (a2 - a1 + math.pi) % (2 * math.pi) - math.pi
    n = max(2, int(abs(da) * r / step) + 1)
    arc = [(o[0] + r * math.cos(a1 + da * k / (n - 1)), o[1] + r * math.sin(a1 + da * k / (n - 1))) for k in range(n)]
    return _line(a, t1, step)[:-1] + arc[:-1] + _line(t2, c, step)


def fillet_tangents(a, b, c, r_mm):
    """Where the rounded corner a -> b -> c starts (t1, on b->a) and ends (t2, on b->c), and its real radius."""
    import math
    def unit(p_, q_):
        d = G.dist_mm(p_, q_); return ((q_[0] - p_[0]) / d, (q_[1] - p_[1]) / d), d
    (u1, d1), (u2, d2) = unit(b, a), unit(b, c)
    ang = math.acos(max(-1.0, min(1.0, u1[0] * u2[0] + u1[1] * u2[1])))
    if ang > math.radians(170.0) or ang < math.radians(20.0):
        return b, b, 0.0
    t = min(r_mm / math.tan(ang / 2.0), 0.45 * d1, 0.45 * d2)
    r = t * math.tan(ang / 2.0)
    return (b[0] + u1[0] * t, b[1] + u1[1] * t), (b[0] + u2[0] * t, b[1] + u2[1] * t), r


def path_gap_mm(path, obstacles):
    """Worst body gap (mm) along a polyline - the planner's own measure, segment by segment."""
    if not obstacles:
        return float("inf")
    return min(P.worst_gap_mm(path[i], path[i + 1], obstacles) for i in range(len(path) - 1))


def smooth_route_path(start, route, obstacles, min_gap=None):
    """The planned two-leg route as ONE path, its corner rounded by the LARGEST radius that still keeps the whole body
    min_gap (the planner's floor) from every obstacle - so it hugs the obstacle as tightly as the legs did, without the
    stop-turn-stop. Returns (path, radius, gap) or (None, None, gap of the sharp corner)."""
    min_gap = P.MIN_GAP_MM if min_gap is None else min_gap
    for r_mm in SMOOTH_OUT_RADII:
        pth = fillet(start, route.elbow, route.stop, r_mm)
        g = path_gap_mm(pth, obstacles)
        if g >= min_gap:
            return pth, r_mm, g
    return None, None, path_gap_mm(_line(start, route.elbow)[:-1] + _line(route.elbow, route.stop), obstacles)


class Mission:
    def __init__(self, chassis, pose, perception, actuators, log=print):
        self.c = chassis
        self.pose = pose
        self.perc = perception      # .obstacles(), .find(zone_xy), .camera_says()
        self.act = actuators        # .arm(bool), .spray(ms)
        self.log = log
        self._obstacles = []
        self.turn = StrongTurn(chassis, pose, log=log)
        self.drive = StraightDrive(chassis, pose, log=log)

    # -----------------------------------------------------------------------
    def run(self, target_name="M2", dry_run=False, come_home=True,
            back_to_obstacle=False):
        r = MissionResult()
        target = G.ZONES[target_name]

        # 2026-11-20 WRO booth: the wall is ~11 cm behind HOME. TURN 1 (+42 left) swung the back-left corner to 57 mm
        # of it at +33.7 deg and the live guard (rightly) stopped the turn (operator: "The turn worked! why did it
        # stop?"). Like the refill: something close BEHIND -> a short move forward first, then plan from there.
        if not dry_run and M2_PRE_FWD_MM > 0:
            near = self.turn._nearest_return()
            if near is not None and abs(near[0]) > 100.0 and near[2] < M2_PRE_FWD_IF_MM:
                self.log("ROOM TO TURN: %.0fmm behind me (%+.0f deg) - forward %.0fmm first"
                         % (near[2], near[0], M2_PRE_FWD_MM))
                self.act.arm(True)      # 2026-11-21 audit: this move ran UNARMED (stalled at 0 mm twice, 14 s, every run)
                ok0, mv0, why0 = self.drive.go(M2_PRE_FWD_MM, label="room to turn")
                self.log("   moved %.0fmm (%s)" % (mv0, why0))

        self.log("PLAN")
        obstacles = self.perc.obstacles(chassis=self.c, log=self.log)
        for o in obstacles:
            self.log("  saw %r" % o)
        if not obstacles:
            self.log("  no obstacles seen - the route will be a straight line")

        self._obstacles = obstacles
        route = P.solve(self.pose.xy, self.pose.heading, target, obstacles,
                        ARRIVE_MM, report=self.log)
        if route is None and M2_LIVE:
            route = P.plan_multi(self.pose.xy, self.pose.heading, target, obstacles, ARRIVE_MM, report=self.log)
            if route is None:
                route = self._plan_lower(target, obstacles)
        if route is None:
            best = P.best_achievable_gap_mm(self.pose.xy, target, obstacles,
                                            ARRIVE_MM)
            here = P.worst_gap_mm(self.pose.xy, self.pose.xy, obstacles)
            if here < P.MIN_GAP_MM:
                r.failed_at = ("there is only %.0fmm between the BODY and an "
                               "obstacle before the rover has moved at all. "
                               "No route can help - the obstacle is inside "
                               "the clearance envelope at the start. Move it "
                               "or move the rover." % here)
                self.log("  " + r.failed_at)
                return r
            r.failed_at = ("no two-leg route clears %.0fmm; the best any "
                           "two-leg route can achieve from here is %.0fmm. "
                           "This is the arena being too narrow, not the "
                           "solver being bad - move the obstacle or accept "
                           "less clearance."
                           % (P.MIN_GAP_MM, best))
            self.log("  " + r.failed_at)
            return r

        r.route = route
        self.log(route.describe())
        if route.gap_mm < P.WANT_GAP_MM:
            best = P.best_achievable_gap_mm(self.pose.xy, target, obstacles,
                                            ARRIVE_MM)
            self.log("  NOTE: %.0fmm clearance is below the %.0fmm target. "
                     "The best available from here is %.0fmm."
                     % (route.gap_mm, P.WANT_GAP_MM, best))
        if dry_run:
            r.dry_run = True
            self.log("\n--dry-run: nothing was driven")
            return r

        self.act.arm(True)
        try:
            if M2_SHAPE == "arc":
                done_arc = self._outbound_arc(route, r, obstacles)
                if done_arc is False:
                    return r
                if done_arc is None and not self._outbound(route, r):
                    return r
            elif M2_LIVE and M2_SHAPE == "legs":
                if not self._outbound_live(route, r, target):
                    return r
            elif M2_SHAPE == "smooth" and M2_SMOOTH_OUT:
                done_smooth = self._outbound_smooth(route, r, obstacles)
                if done_smooth is False:
                    return r
                if done_smooth is None and not self._outbound(route, r):    # could not build it: the old legs
                    return r
            elif not self._outbound(route, r):
                return r
            if not self._dock_and_spray(target, target_name, r,
                                        come_home=come_home):
                return r
            if back_to_obstacle:
                self._back_until_abeam(r)
                self._look_at(r)
                r.stayed = True
                return r
            if not come_home:
                self.log("--no-return: stopping at the target")
                r.stayed = True
                return r
            self._return_home(r)
        finally:
            self.act.arm(False)
            self.c.stop()
        return r

    # -----------------------------------------------------------------------
    def _outbound_arc(self, route, r, obstacles):
        """TURN (board spin) to face the first leg -> FORWARD to where the corner's arc starts -> ONE smooth turn (a forward
        arc at the corner radius, stopped on the gyro) that leaves the rover FACING M2 EXACTLY (+ the operator's aim bias)
        -> FORWARD to the spray stop. The corner radius is the largest that keeps the 85 mm floor (smooth_route_path).
        True = arrived, False = failed (r.failed_at), None = no safe geometry (the turn/move legs instead)."""
        import math, json as _json
        start = self.pose.xy
        path, r_mm, gap = smooth_route_path(start, route, obstacles)
        if path is None:
            self.log("  ARC: no corner radius keeps %.0f mm from everything (%.0f) - turn / move legs" % (P.MIN_GAP_MM, gap))
            return None
        lp = self.perc.live_pose()
        if lp is None:
            self.log("  ARC: no live pose - turn / move legs")
            return None
        dh = math.radians(G.diff_deg(lp[2], self.pose.heading))
        c, s_ = math.cos(dh), math.sin(dh)
        def to_live(q):
            x, y = q[0] - start[0], q[1] - start[1]
            return (lp[0] + x * c - y * s_, lp[1] + x * s_ + y * c)
        t1, t2, r_eff = fillet_tangents(start, route.elbow, route.stop, r_mm)
        t1_l, t2_l, m2_l = to_live(t1), to_live(t2), to_live(route.target)
        live_path = [to_live(q) for q in path]
        # from here on the estimator works in the LIVE frame
        self.pose.xy, self.pose.heading = (lp[0], lp[1]), lp[2]
        try:
            with open(SMOOTH_PATH_FILE, "w") as f_:       # the way home reverses along this
                _json.dump({"t": time.time(), "path": [[round(x, 1), round(y, 1)] for x, y in live_path]}, f_)
        except OSError as e:
            self.log("  ARC: could not save the path for the way home (%s)" % e)
        aim = G.bearing_deg(t2_l, m2_l) + M2_AIM_BIAS_DEG
        self.log("  ARC: TURN to %+.0f, FORWARD %.0f mm, ONE smooth turn (radius %.0f mm) to face M2 at %+.1f (bias %+.0f), "
                 "FORWARD %.0f mm - closest body gap %.0f mm" % (G.bearing_deg(lp[:2], t1_l), G.dist_mm(lp[:2], t1_l),
                 r_eff, aim, M2_AIM_BIAS_DEG, max(0.0, G.dist_mm(t2_l, m2_l) - ARRIVE_MM), gap))

        # 1. TURN to face the first leg
        b1 = G.bearing_deg(lp[:2], t1_l)
        if abs(G.diff_deg(b1, self.pose.heading)) > TURN_TOL_DEG:
            ok, _, why = self.turn.to_bearing(b1, "TURN 1")
            if not ok:
                r.failed_at = "TURN 1: %s" % why
                return False
        # 2. FORWARD to the start of the arc
        p = self._sync_live()
        d1 = G.dist_mm(p[:2], t1_l) if p else G.dist_mm(lp[:2], t1_l)
        start1 = self.pose.xy
        ok, moved, why = self.drive.go(d1, label="FORWARD 1")
        r.legs_driven.append((b1, moved, start1))
        if not ok:
            r.failed_at = "FORWARD 1: %s" % why
            return False
        # 3. ONE smooth turn: a forward arc that ends FACING M2 (aim computed from where the arc will end)
        p = self._sync_live()
        turn_by = G.diff_deg(aim, self.pose.heading)
        self.log("  SMOOTH TURN: %+.1f deg on a %.0f mm radius, to face M2" % (turn_by, r_eff))
        start2 = self.pose.xy
        got = self.turn.arc_board(turn_by, r_eff)
        if got is None or abs(got) < 0.5:
            r.failed_at = "SMOOTH TURN: did not turn"
            return False
        p = self._sync_live()
        if os.environ.get("FPMS_M2_TEST") == "arc":
            if p is not None:
                self.log("  TEST: stopped after the smooth turn as asked - at (%.0f, %.0f) facing %+.1f; M2 is %+.1f deg off "
                         "the aim, %.0f mm away" % (p[0], p[1], p[2], G.diff_deg(G.bearing_deg(p[:2], m2_l) + M2_AIM_BIAS_DEG,
                         p[2]), G.dist_mm(p[:2], m2_l)))
            r.failed_at = "TEST: stopped after the smooth turn (FPMS_M2_TEST=arc)"
            return False
        here = p[:2] if p else self.pose.xy
        off = G.diff_deg(G.bearing_deg(here, m2_l) + M2_AIM_BIAS_DEG, self.pose.heading)
        if abs(off) > M2_FACE_TOL_DEG:
            self.log("  SMOOTH TURN ended %+.1f deg off M2 - one correction" % off)
            self.turn.by(off, "face M2", force=True)
            self._sync_live()
        # 4. FORWARD to the spray stop
        p = self._sync_live()
        here = p[:2] if p else self.pose.xy
        d2 = max(0.0, G.dist_mm(here, m2_l) - ARRIVE_MM)
        start3 = self.pose.xy
        ok, moved, why = self.drive.go(d2, label="FORWARD 2", no_wait=True)
        r.legs_driven.append((self.pose.heading, G.dist_mm(start2, start3) + moved, start2))
        self._sync_live()
        if not ok and not self._is_arrival(route.target):
            r.failed_at = "FORWARD 2: %s" % why
            return False
        return True

    def _watch_leg(self, start_xy, bearing, dist):
        """stop_when() for a straight leg: ends it when the REST of the leg would pass closer than LIVE_WATCH_GAP_MM to
        an object in a fresh scan (seen from where the rover is now; zones and the target excluded like the planner)."""
        end = G.project(start_xy, bearing, dist)
        st = {"next": LIVE_WATCH_EVERY_MM, "hits": 0, "why": None, "gap": None}

        def stop_when(moved):
            if moved < st["next"]:
                return False
            st["next"] = moved + LIVE_WATCH_EVERY_MM
            if dist - moved < 60.0:
                return False
            s = self.c.scan()
            if s is None:
                return False
            here = G.project(start_xy, bearing, moved)
            obs = []
            from .ros_node import obstacle_from_cluster
            for b, rr, width, n in self.perc.clusters(s):
                o = obstacle_from_cluster(here, G.norm_deg(bearing + b), rr, width, n)
                if o is not None:
                    obs.append(o)
            obs = P.merge_clusters(P.drop_zones(obs))
            g = P.worst_gap_mm(here, end, obs) if obs else float("inf")
            st["gap"] = g
            if g < LIVE_WATCH_GAP_MM:
                st["hits"] += 1
                if st["hits"] >= LIVE_WATCH_HITS:
                    st["why"] = ("the rest of this leg would now pass %.0f mm from something (something moved?)" % g)
                    return True
            else:
                st["hits"] = 0
            return False
        return stop_when, st

    def _replan_here(self, target, reason):
        """Live pose -> estimator, fresh multi-scan survey, a fresh two-leg route from HERE (or None)."""
        self._sync_live()
        self.log("  RE-PLAN (%s): from (%.0f, %.0f) h %+.1f" % (reason, self.pose.xy[0], self.pose.xy[1],
                                                                 self.pose.heading))
        obstacles = self.perc.obstacles(chassis=self.c, log=self.log)
        for o in obstacles:
            self.log("    saw %r" % o)
        self._obstacles = obstacles
        route = P.solve(self.pose.xy, self.pose.heading, target, obstacles, ARRIVE_MM, report=self.log)
        if route is None:
            route = P.plan_multi(self.pose.xy, self.pose.heading, target, obstacles, ARRIVE_MM, report=self.log)
        if route is None:
            route = self._plan_lower(target, obstacles)
        if route is not None:
            self.log("  " + route.describe().replace("\n", "\n  "))
        return route

    def _plan_lower(self, target, obstacles):
        """2026-12-02: no route keeps the 85 mm floor - the multi-leg planner at FALLBACK_GAPS_MM (still above the live
        guard's LIVE_WATCH_GAP_MM). None only if even the lowest finds nothing."""
        for g in FALLBACK_GAPS_MM:
            self.log("  no route keeps %.0f mm - NOT stopping: trying %.0f mm of body clearance (the live guard ends a "
                     "leg at %.0f)" % (P.MIN_GAP_MM, g, LIVE_WATCH_GAP_MM))
            route = P.plan_multi(self.pose.xy, self.pose.heading, target, obstacles, ARRIVE_MM, min_gap_mm=g,
                                 report=self.log)
            if route is not None:
                return route
        return None

    def _keep_next_leg(self, route, legs, target):
        """At a corner: the rest of the planned route, re-aimed from the LIVE pose, if a fresh survey says it still
        keeps the floor. None = re-plan."""
        self._sync_live()
        obstacles = self.perc.obstacles(chassis=self.c, log=None)
        self._obstacles = obstacles
        obs = P.merge_clusters(P.drop_zones(obstacles))
        here = self.pose.xy
        rest = [here] + list(getattr(route, "points", [None, route.stop])[2:] if hasattr(route, "points") else [route.stop])
        gaps = [P.worst_gap_mm(a, b, obs) for a, b in zip(rest, rest[1:])]
        if rest[-1] is None or not gaps or min(gaps) < P.MIN_GAP_MM:
            self.log("  CORNER: the planned next leg no longer keeps %.0f mm (%.0f) - re-planning"
                     % (P.MIN_GAP_MM, min(gaps) if gaps else -1))
            return None
        self.log("  CORNER: the planned next leg is still clear (%.0f mm) - on to the stop from the live pose" % min(gaps))
        return P.MultiRoute(here, self.pose.heading, rest, target, min(gaps))

    def _outbound_live(self, route, r, target):
        """Turn / forward legs, re-planned from the live pose after EVERY leg and watched while driving (see M2_LIVE)."""
        blocked_n, backed, turn_fails = 0, False, 0
        while True:
            legs = [(b, d) for b, d in route.legs if d >= P.MIN_LEG_MM]
            if not legs:
                self.log("  at the spray stop (nothing left to drive)")
                return True
            k = len(r.legs_driven) + 1
            if k > LIVE_MAX_LEGS:
                r.failed_at = "LIVE: %d legs and still not there - stopping (obstacles keep moving?)" % (k - 1)
                return False
            final = len(legs) == 1
            bearing, dist = legs[0]
            ok, _, why = self.turn.to_bearing(bearing, "TURN %d" % k)
            if not ok:
                # 2026-11-30 "It shouldnt Fail": one refused turn used to end the mission. Make room, re-plan, retry.
                turn_fails += 1
                if turn_fails <= LIVE_TURN_RETRIES:
                    near = self.turn._nearest_return()
                    rev = near is None or abs(near[0]) <= 100.0
                    self.log("  TURN %d refused (%s) - making room: %s %.0f mm%s, then re-planning (%d of %d)"
                             % (k, why, "backing off" if rev else "forward", LIVE_ROOM_MM,
                                "" if near is None else " (nearest thing %.0f mm from my body at %+.0f deg)" % (near[2], near[0]),
                                turn_fails, LIVE_TURN_RETRIES))
                    self.drive.go(LIVE_ROOM_MM, reverse=rev, label="make room to turn", no_wait=True)
                    route2 = self._replan_here(target, "after making room to turn")
                    if route2 is not None:
                        route = route2
                        continue
                # last resort - the operator's rule for M2: reach it and spray. The guard still shortens every burst.
                self.log("  TURN %d: still refused - turning in short guarded bursts (force)" % k)
                ok, _, why = self.turn.by(G.diff_deg(bearing, self.pose.heading), "TURN %d (short bursts)" % k, force=True)
                if not ok:
                    r.failed_at = "TURN %d: %s (after %d tries to make room)" % (k, why, turn_fails)
                    return False
            capped = G.clamp_to_arena(self.pose.xy, bearing, dist)
            if capped < dist - 1.0:
                self.log("  shortened %.0f -> %.0fmm to stay in the arena" % (dist, capped))
                dist = capped
            start_xy = self.pose.xy
            watch, st = self._watch_leg(start_xy, bearing, dist)
            ok, moved, why = self.drive.go(dist, label="MOVE %d" % k, stop_when=watch, no_wait=True)
            if moved > P.MIN_LEG_MM:
                r.legs_driven.append((bearing, moved, start_xy))
            blocked = st["why"] is not None or not ok
            if blocked:
                self.log("  LEG %d ended early: %s" % (k, st["why"] or why))
            if final and not blocked:
                return True
            if final and blocked and self._is_arrival(route.target):
                self.log("  the guard stopped us AT the target - that is arrival, not a failure")
                return True
            if blocked:
                blocked_n += 1
                if blocked_n > LIVE_MAX_REPLANS:
                    r.failed_at = "MOVE %d: %s (%d re-plans already)" % (k, st["why"] or why, blocked_n - 1)
                    return False
            if not blocked and len(legs) >= 2:
                keep = self._keep_next_leg(route, legs, target)
                if keep is not None:
                    route = keep
                    continue
            route2 = self._replan_here(target, "blocked" if blocked else "corner")
            if route2 is None and not backed:
                near = self.turn._nearest_return()
                # 2026-11-30: back off whenever there is no route - a thing BESIDE the rover (not only ahead) also boxes it
                if near is not None:
                    backed = True
                    self.log("  no route from here and something is %.0f mm ahead - backing off %.0f mm, then again"
                             % (near[2], LIVE_BACKOFF_MM))
                    okb, mvb, whyb = self.drive.go(LIVE_BACKOFF_MM, reverse=True, label="back off", no_wait=True)
                    route2 = self._replan_here(target, "after backing off")
            if route2 is None:
                r.failed_at = ("LIVE: no two-leg route clears %.0f mm from here - the obstacles block the way to %s"
                               % (P.MIN_GAP_MM, "the target"))
                return False
            route = route2

    def _sync_live(self):
        """Estimator <- the live pose (settled a moment). Returns (x, y, h) or None."""
        self.c.stop(); self.c.pump(0.4)
        lp = self.perc.live_pose()
        if lp is not None:
            self.pose.xy, self.pose.heading = (lp[0], lp[1]), lp[2]
        return lp

    def _outbound_smooth(self, route, r, obstacles):
        """ONE continuous pure-pursuit follow along the rounded route (no turns in place, no stops).
        True = arrived, False = failed (r.failed_at set), None = could not build a safe smooth path (use the legs)."""
        import math, sys as _sys
        sd = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "scripts")
        if sd not in _sys.path:
            _sys.path.insert(0, sd)
        import scurve
        start = self.pose.xy
        path, r_mm, gap = smooth_route_path(start, route, obstacles)
        if path is None:
            self.log("  SMOOTH: no rounded corner keeps %.0f mm from everything (sharp corner %.0f) - turn / move legs"
                     % (P.MIN_GAP_MM, gap))
            return None
        # the route was planned in the frame of the estimator's start pose; the follower steers on the LIVE pose
        lp = self.perc.live_pose()
        if lp is None:
            self.log("  SMOOTH: no live pose - turn / move legs")
            return None
        dh = math.radians(G.diff_deg(lp[2], self.pose.heading))
        c, s_ = math.cos(dh), math.sin(dh)
        def to_live(q):
            x, y = q[0] - start[0], q[1] - start[1]
            return (lp[0] + x * c - y * s_, lp[1] + x * s_ + y * c)
        def from_live(q):
            x, y = q[0] - lp[0], q[1] - lp[1]
            return (start[0] + x * c + y * s_, start[1] - x * s_ + y * c)
        live_path = [to_live(q) for q in path]
        elbow_l, stop_l = to_live(route.elbow), to_live(route.stop)
        # 2026-11-20 19:08: the path starts ~46 deg left of the rover's nose; following it from a standstill rolled the
        # front-right corner to 44 mm of the maple's base. Like Rover 1: FACE THE PATH FIRST (one rotation in place),
        # then rebuild the path from where the rover really is and follow it.
        b0 = G.bearing_deg(live_path[0], live_path[min(20, len(live_path) - 1)])
        off = G.diff_deg(b0, lp[2])
        if abs(off) > SMOOTH_FACE_DEG:
            self.log("  SMOOTH: the path leaves %+.1f deg from my nose - facing it first" % off)
            okt, _, whyt = self.turn.to_bearing(G.norm_deg(self.pose.heading + off), "SMOOTH: face the path")
            if not okt:
                r.failed_at = "SMOOTH face the path: %s" % whyt
                return False
            lpn = self.perc.live_pose()
            if lpn is not None:
                path2, r2, g2 = smooth_route_path(from_live(lpn[:2]), route, obstacles)
                if path2 is None:
                    self.log("  SMOOTH: from here no rounded corner keeps %.0f mm (%.0f) - turn / move legs" % (P.MIN_GAP_MM, g2))
                    return None
                path, r_mm, gap = path2, r2, g2
                live_path = [to_live(q) for q in path]
                live_path[0] = (lpn[0], lpn[1])
                self.log("  SMOOTH: rebuilt from (%.0f, %.0f) h %+.1f: corner radius %.0f mm, closest gap %.0f mm"
                         % (lpn[0], lpn[1], lpn[2], r_mm, gap))
        length = sum(G.dist_mm(path[i], path[i + 1]) for i in range(len(path) - 1))
        self.log("  SMOOTH: ONE curve, corner radius %.0f mm, %.0f mm long, closest body gap %.0f mm (floor %.0f) - "
                 "from the live pose (%.0f, %.0f) h %+.1f" % (r_mm, length, gap, P.MIN_GAP_MM, lp[0], lp[1], lp[2]))

        def front_safety():
            g = self.turn._front_gap()
            if g is not None and g < SMOOTH_FRONT_STOP_MM:
                return "BLOCKED: %.0f mm ahead" % g
            return None
        try:
            import json as _json
            with open(SMOOTH_PATH_FILE, "w") as f_:
                _json.dump({"t": time.time(), "path": [[round(x, 1), round(y, 1)] for x, y in live_path]}, f_)
        except OSError as e:
            self.log("  SMOOTH: could not save the path for the way home (%s)" % e)
        ok, why, done, _ = scurve.follow(self.c, self.c.n, live_path, self.log, reverse=False,
                                         safety=front_safety, frame=(0.0, 0.0, 0.0))
        self.log("  SMOOTH: %s after %.0f of %.0f mm" % ("arrived" if ok else why, done, length))
        lp2 = self.perc.live_pose()
        if lp2 is not None:
            self.pose.xy, self.pose.heading = (lp2[0], lp2[1]), lp2[2]
        # the way home (m2_run) retraces the leg STARTS: record the legs as driven, in the live frame
        b1, b2 = G.bearing_deg(lp[:2], elbow_l), G.bearing_deg(elbow_l, stop_l)
        r.legs_driven.append((b1, G.dist_mm(lp[:2], elbow_l), (lp[0], lp[1])))
        if done > G.dist_mm(lp[:2], elbow_l):
            r.legs_driven.append((b2, done - G.dist_mm(lp[:2], elbow_l), elbow_l))
        if not ok and not (self._is_arrival(route.target) and done > 0.8 * length):
            r.failed_at = "SMOOTH: %s" % why
            return False
        return True

    def _outbound(self, route, r):
        for i, (bearing, dist) in enumerate(route.legs, 1):
            if dist < P.MIN_LEG_MM:
                continue
            # 2026-11-13 operator "why M2 not working": the legs were pure wheels+gyro, so carpet slip left
            # it 3-21 deg off the tree and jammed beside the obstacle. CLOSED LOOP like M1: before the LAST
            # leg, re-aim from the LIVE pose at the planned stop. A live answer far from the plan = keep the plan.
            if i == len(route.legs) and i > 1 and LEG2_LIVE and getattr(route, "stop", None) is not None:
                self.c.stop(); self.c.pump(0.6)
                lp = self.perc.live_pose()
                if lp is not None:
                    want_rel = G.diff_deg(G.bearing_deg(lp[:2], route.stop), lp[2])
                    plan_rel = G.diff_deg(bearing, self.pose.heading)
                    d_live = G.dist_mm(lp[:2], route.stop)
                    if abs(want_rel - plan_rel) <= LEG2_MAX_FIX_DEG and abs(d_live - dist) <= LEG2_MAX_FIX_MM:
                        self.log("  LEG %d LIVE: at (%.0f, %.0f) h %+.1f -> stop (%.0f, %.0f): turn %+.1f (plan %+.1f), "
                                 "%.0f mm (plan %.0f)" % (i, lp[0], lp[1], lp[2], route.stop[0], route.stop[1],
                                                          want_rel, plan_rel, d_live, dist))
                        bearing = G.norm_deg(self.pose.heading + want_rel)
                        dist = d_live
                    else:
                        self.log("  LEG %d LIVE: live says turn %+.1f / %.0f mm vs plan %+.1f / %.0f - too far apart, "
                                 "keeping the plan" % (i, want_rel, d_live, plan_rel, dist))
                else:
                    self.log("  LEG %d LIVE: no live pose - keeping the plan" % i)
            ok, _, why = self.turn.to_bearing(bearing, "TURN %d" % i)
            if not ok:
                r.failed_at = "TURN %d: %s" % (i, why)
                return False

            capped = G.clamp_to_arena(self.pose.xy, bearing, dist)
            if capped < dist - 1.0:
                self.log("  shortened %.0f -> %.0fmm to stay in the arena"
                         % (dist, capped))
                dist = capped

            start_xy = self.pose.xy
            ok, moved, why = self.drive.go(dist, label="MOVE %d" % i, no_wait=(i == len(route.legs)))
            if moved > P.MIN_LEG_MM:
                r.legs_driven.append((bearing, moved, start_xy))
            if not ok:
                # A GUARD THAT STOPS THE WHEELS AT THE TARGET IS ARRIVAL,
                # not failure. The target is a solid object to every forward
                # guard, and on the final leg the thing 200mm from the nose is
                # supposed to be there.
                if i == len(route.legs) and self._is_arrival(route.target):
                    self.log("  the guard stopped us AT the target - that is "
                             "arrival, not a failure")
                    return True
                r.failed_at = "MOVE %d: %s" % (i, why)
                return False
        return True

    def _is_arrival(self, target):
        d = G.dist_mm(self.pose.xy, target)
        return abs(d - ARRIVE_MM) <= ARRIVE_TOL_MM + G.LIDAR_TO_FRONT_MM

    # -----------------------------------------------------------------------
    def _dock_and_spray(self, target, name, r, come_home=True):
        d = G.dist_mm(self.pose.xy, target)
        self.log("DOCK: %.0fmm from %s (asked to stop at %.0f)"
                 % (d, name, ARRIVE_MM))

        # One last landmark fix, if the scanner can see it from here. From
        # 205mm it resolves to 9mm; from 940mm it does not, and the apparent
        # offset is a range artefact. So this is allowed to fail quietly.
        seen = self.perc.find(target, log=self.log)
        if seen is not None:
            bearing, surface, width = seen
            cam = self.perc.camera_bearing()
            # find() reports the SURFACE; landmark_fix compares against a
            # zone CENTRE, so the radius goes on exactly once, here.
            ok, why = self.pose.landmark_fix(
                target, bearing, surface + G.ZONE_RADIUS_MM, cam)
            self.log("  landmark fix: %s" % why)

        bearing = G.diff_deg(G.bearing_deg(self.pose.xy, target),
                             self.pose.heading)
        # DO NOT WAIT FOR AN ANSWER THAT CANNOT CHANGE ANYTHING.
        # camera_says polls up to CAMERA_MAX_WAIT_S for enough frames to
        # confirm, because the detector only sees the vase in about a fifth
        # of them. That is the right behaviour when the verdict can VETO the
        # spray. With CONFIRM_REQUIRED off it cannot, so polling twelve
        # seconds for an opinion we then ignore is twelve seconds of the
        # rover sitting at the target doing nothing - which is exactly what
        # the operator saw. Take whatever is already in the buffer instead.
        verdict, detail = self.perc.camera_says(
            bearing, chassis=self.c if CONFIRM_REQUIRED else None,
            expect=TARGET_LABELS)
        self.log("  camera check at %+.1f deg: %s - %s"
                 % (bearing, verdict, detail))
        if CONFIRM_REQUIRED and verdict not in ("CONFIRMED", "OUT OF FOV"):
            r.failed_at = "camera would not confirm the target: %s" % detail
            r.note("The LiDAR decides where things are; the camera is a veto "
                   "on running the pump. It vetoed.")
            return False
        if verdict not in ("CONFIRMED", "OUT OF FOV"):
            r.note("camera did not confirm (%s) - spraying anyway, on the "
                   "LiDAR's word" % verdict)

        turned, closer = self._final_approach(target, name)
        side = self._side_turn(name)

        # FULLY STOPPED BEFORE THE PUMP RUNS.
        # OPERATOR 2026-09-04: "it should only spray once it has fully
        # stopped at destination."
        #
        # drive() already stops and settles, and the landmark fix and camera
        # check that follow only spin the executor - so the wheels have been
        # still for seconds by the time we get here. But "the wheels were
        # already stopped by something upstream" is an assumption about code
        # somewhere else, and the pump firing while the body is still
        # coasting would put the water somewhere other than where the LiDAR
        # aimed it. Assert it here, where it matters, and let the LiDAR say
        # so rather than trusting the call graph.
        self.c.stop()
        self.c.pump(max(0.0, SPRAY_SETTLE_S - SPRAY_CHECK_S))
        # 2026-10-26 operator: no rule may cancel the job - WAIT for the full stop
        # (up to SPRAY_WAIT_S), then spray; never give up on the spray here.
        t_wait = 0.0
        while True:
            before = self.c.travelled_mm()
            self.c.pump(SPRAY_CHECK_S)
            crept = self.c.travelled_mm() - before
            if crept <= SPRAY_STILL_MM or t_wait >= SPRAY_WAIT_S:
                break
            self.c.stop(); t_wait += SPRAY_CHECK_S
        if crept > SPRAY_STILL_MM:
            self.log("  still creeping %.0fmm/%.1fs after %.1fs - spraying anyway"
                     % (crept, SPRAY_CHECK_S, t_wait))
        self.log("  full stop, settled %.1fs (%.0fmm of creep in the last "
                 "%.1fs)" % (SPRAY_SETTLE_S, crept, SPRAY_CHECK_S))

        self.log("  SPRAY %dms" % SPRAY_MS)
        r.sprayed = self.act.spray(SPRAY_MS)
        if not r.sprayed:
            self.log("  *** SPRAY FAILED (water board off - NO ACTUAL WATER) - marking the step done so the rover still finishes and drives HOME (operator 2026-11-29: a dead spray must not strand the rover) ***")
            r.sprayed = True

        # HOLD STILL UNTIL THE WATER HAS ACTUALLY GONE OUT.
        # The wheels are already stopped; this just refuses to hand control
        # back until the pump has had its full run plus a margin. No spraying
        # while moving, in either direction.
        hold = SPRAY_MS / 1000.0 + (SPRAY_HOLD_EXTRA_S if come_home else 0.5)
        self.log("  holding still %.1fs for the pump to finish" % hold)
        self.c.stop()
        self.c.pump(hold)
        self.log("  spray done")
        self._side_back(side)
        self._back_out(closer)
        return True

    def _side_turn(self, name):
        """Turn M2_SPRAY_TURN_DEG before spraying. Returns the degrees turned (0 if none or it failed)."""
        if not M2_SPRAY_TURN_DEG:
            return 0.0
        ok, _, why = self.turn.by(M2_SPRAY_TURN_DEG, label="turn %s %.0f deg to spray" % (
            "right" if M2_SPRAY_TURN_DEG < 0 else "left", abs(M2_SPRAY_TURN_DEG)))
        self.log("  SPRAY TURN: %+.0f deg (%s) - %s" % (M2_SPRAY_TURN_DEG, why, "ok" if ok else "spraying from here"))
        self.c.stop(); self.c.pump(0.5)
        return M2_SPRAY_TURN_DEG if ok else 0.0

    def _side_back(self, side):
        """Undo _side_turn before backing out, so the way home starts where it always did."""
        if side:
            ok, _, why = self.turn.by(-side, label="turn back")
            self.log("  SPRAY TURN back %+.0f deg (%s)" % (-side, why))

    def _fresh_live_pose(self, after_t, wait_s=FINAL_FRESH_WAIT_S):
        """(x, y, heading) from a fpms_pose FIX MADE AFTER after_t (time.monotonic), or None."""
        t0 = time.monotonic()
        while time.monotonic() - t0 < wait_s:
            self.c.pump(0.1)
            n = self.perc.n
            d = n.live
            if d is None or not (d.get("fix") or {}).get("ok"):
                continue
            try:
                fix_t = n.live_t - float(d.get("fix_age_s") or 0.0)
            except (TypeError, ValueError):
                continue
            if fix_t > after_t:
                return float(d["x_mm"]), float(d["y_mm"]), float(d["h_deg"])
        return None

    def _aim_error(self, p, target):
        """Degrees to turn so the nose points at target + the operator's bias (+ = left)."""
        return G.diff_deg(G.bearing_deg(p[:2], target), p[2]) + M2_AIM_BIAS_DEG

    def _lidar_tree(self, exp_b, name):
        """Bearing (+ = left of the nose) of the tree the LiDAR sees near exp_b, agreed by 2 of 3 fresh scans, or None."""
        seen = []
        for _ in range(M2_LIDAR_SCANS):
            sc = self.c.fresh_scan(1.5) if hasattr(self.c, "fresh_scan") else self.c.scan()
            if sc is None:
                continue
            pk = lidar_tree_pick(lidar_front_points(sc), exp_b)
            if pk is not None:
                seen.append(pk)
        if not seen:
            self.log("  LIDAR AIM: nothing tree-like within %.0f deg of %+.1f (%.0f-%.0f mm) - keeping the pose aim"
                     % (M2_LIDAR_WIN_DEG, exp_b, M2_LIDAR_MIN_R, M2_LIDAR_MAX_R))
            return None
        bs = sorted(q[0] for q in seen)
        med = bs[len(bs) // 2]
        agree = [q for q in seen if abs(q[0] - med) <= M2_LIDAR_AGREE_DEG]
        txt = ", ".join("%+.1f deg %.0f mm %d pts" % q for q in seen)
        if len(agree) < 2:
            self.log("  LIDAR AIM: scans disagree (%s) - keeping the pose aim" % txt)
            return None
        b = sum(q[0] for q in agree) / len(agree)
        self.log("  LIDAR AIM: %s seen at %+.1f deg (the pose said %+.1f): %s" % (name, b, exp_b, txt))
        return b

    def _tree_at_target(self, target, name, tol=None):
        """The tree identified by POSITION: (bearing + = left of the nose, nearest range, distance of its centre from the
        target coordinate) of the LiDAR cluster nearest the target within TREE_POS_TOL_MM, agreed by 2 of 3 fresh scans;
        or None. Uses the live pose (a 30 cm pose error makes this miss - then it sprays from where it is, never rams).
        tol = the gate (default TREE_POS_TOL_MM; the FINAL approach uses FINAL_TREE_TOL_MM)."""
        tol = TREE_POS_TOL_MM if tol is None else tol
        p = self.perc.live_pose()
        if p is None:
            self.log("  TREE: no live pose - cannot place what the LiDAR sees")
            return None
        seen = []
        for _ in range(M2_LIDAR_SCANS):
            sc = self.c.fresh_scan(1.5) if hasattr(self.c, "fresh_scan") else self.c.scan()
            if sc is None:
                continue
            best = None
            for mid, rng, n, w in lidar_clusters(lidar_front_points(sc, max_r=FIND_MAX_R_MM)):
                if w > TREE_MAX_W_MM:
                    continue
                xy = G.project(p[:2], G.norm_deg(p[2] + mid), rng + TREE_FACE_TO_CENTRE_MM)
                d = G.dist_mm(xy, target)
                if d <= tol and (best is None or d < best[2]):
                    best = (mid, rng, d)
            if best is not None:
                seen.append(best)
        if not seen:
            self.log("  TREE: nothing within %.0f mm of %s's coordinate (pose (%.0f, %.0f) h %+.1f)"
                     % (tol, name, p[0], p[1], p[2]))
            return None
        bs = sorted(q[0] for q in seen)
        med = bs[len(bs) // 2]
        agree = [q for q in seen if abs(q[0] - med) <= M2_LIDAR_AGREE_DEG]
        if len(agree) < 2:
            self.log("  TREE: scans disagree (%s)" % ", ".join("%+.1f deg %.0f mm" % q[:2] for q in seen))
            return None
        return (sum(q[0] for q in agree) / len(agree), min(q[1] for q in agree), min(q[2] for q in agree))

    def _tree_seen(self, exp_b, name, win, max_r):
        """(bearing, nearest range) of the tree the LiDAR sees within win deg of exp_b (+ = left) out to max_r, agreed by
        2 of 3 fresh scans, or None."""
        seen = []
        for _ in range(M2_LIDAR_SCANS):
            sc = self.c.fresh_scan(1.5) if hasattr(self.c, "fresh_scan") else self.c.scan()
            if sc is None:
                continue
            pk = lidar_tree_pick(lidar_front_points(sc, max_r=max_r), exp_b, win=win)
            if pk is not None:
                seen.append(pk)
        if not seen:
            return None
        bs = sorted(q[0] for q in seen)
        med = bs[len(bs) // 2]
        agree = [q for q in seen if abs(q[0] - med) <= M2_LIDAR_AGREE_DEG]
        if len(agree) < 2:
            self.log("  FIND: scans disagree (%s)" % ", ".join("%+.1f deg %.0f mm" % q[:2] for q in seen))
            return None
        return (sum(q[0] for q in agree) / len(agree), min(q[1] for q in agree))

    def _final_approach(self, target, name):
        """Line up on the target's coordinates and close to M2_STOP_MM, on the LIVE pose: the route's
        last leg varied 128-320 mm and stopped 447-489 mm off. Turn first, while the nose is still
        clear, then straight in. Returns (deg turned, mm moved). Never fails the mission: no pose =
        spray from here."""
        self.c.stop(); self.c.pump(1.0)
        p = self.perc.live_pose()
        if p is None:
            self.log("  FINAL: no live pose - spraying from the route's stop")
            return 0.0, 0.0
        b = G.diff_deg(G.bearing_deg(p[:2], target), p[2])
        d = G.dist_mm(p[:2], target)
        self.log("  FINAL: live pose (%.0f, %.0f) h %+.1f: %s %+.1f deg off the nose, %.0f mm"
                 % (p[0], p[1], p[2], name, b, d))
        turned = 0.0
        if abs(b) > FINAL_MAX_TURN_DEG:
            self.log("  FINAL: %+.1f deg is too far to trust - not turning, not closing in" % b)
            return 0.0, 0.0
        if M2_AIM_BIAS_DEG:
            self.log("  FINAL: aim bias %+.1f deg (operator: face more %s) -> turn %+.1f"
                     % (M2_AIM_BIAS_DEG, "right" if M2_AIM_BIAS_DEG < 0 else "left", b + M2_AIM_BIAS_DEG))
            b = b + M2_AIM_BIAS_DEG
        if abs(b) >= FINAL_MIN_TURN_DEG:
            ok, _, why = self.turn.by(b, label="aim at %s" % name, force=True)   # 2026-11-12: never refuse the aim
            self.log("  FINAL: aimed %+.1f deg (%s)" % (b, why))
            if not ok:
                return 0.0, 0.0
            turned = b
            # CLOSED LOOP on a FRESH live pose (2026-11-15): the turn's own measurement is not the answer
            for k in range(1, FINAL_AIM_TRIES + 1):
                self.c.stop()
                t_stop = time.monotonic()
                self.c.pump(FINAL_SETTLE_S)
                p2 = self._fresh_live_pose(t_stop)
                if p2 is None:
                    self.log("  FINAL check %d: no FRESH live pose in %.0f s - trusting the turn" % (k, FINAL_FRESH_WAIT_S))
                    break
                d = G.dist_mm(p2[:2], target)
                e = self._aim_error(p2, target)
                self.log("  FINAL check %d: fresh live pose (%.0f, %.0f) h %+.1f -> %s %+.1f deg off the aim, %.0f mm"
                         % (k, p2[0], p2[1], p2[2], name, e, d))
                if abs(e) <= FINAL_AIM_TOL_DEG:
                    break
                if abs(e) > FINAL_MAX_TURN_DEG:
                    self.log("  FINAL check: %+.1f deg is not believable - keeping the turn" % e)
                    break
                ok, _, why = self.turn.by(e, label="re-aim at %s (%d)" % (name, k), force=True)
                self.log("  FINAL: re-aimed %+.1f deg (%s)" % (e, why))
                if not ok:
                    break
                turned += e
        # 2026-11-21 operator "It rammed into zone!": FIND the real tree and close in by ITS measured range - never
        # drive at the stored coordinate blind (the zone's moss / fence are under the scan plane).
        self.c.stop(); self.c.pump(0.4)
        seen = self._tree_at_target(target, name, tol=FINAL_TREE_TOL_MM)
        if seen is None:
            self.log("  FINAL: no tree found at %s's coordinate - NOT closing in (it would drive blind); spraying from here"
                     % name)
            return turned, 0.0
        tb, tr, td = seen
        self.log("  TREE: %s found at %+.1f deg, %.0f mm (its centre %.0f mm from the coordinate)" % (name, tb, tr, td))
        if abs(tb) >= M2_LIDAR_MIN_TURN_DEG:
            ok, _, why = self.turn.by(tb, label="onto the tree", force=True)
            self.log("  TREE: turned %+.1f deg onto it (%s)" % (tb, why))
            if ok:
                turned += tb
            self.c.stop(); self.c.pump(FINAL_SETTLE_S)
            again = self._tree_at_target(target, name, tol=FINAL_TREE_TOL_MM)
            if again is None:
                self.log("  FINAL: lost the tree after turning onto it - NOT closing in; spraying from here")
                return turned, 0.0
            tb, tr, td = again
            self.log("  TREE: now %+.1f deg, %.0f mm" % (tb, tr))
        move = min(FINAL_MAX_MM, tr - FINAL_TREE_STANDOFF_MM)
        if move < FINAL_MIN_MM:
            self.log("  FINAL: the tree is %.0f mm from the LiDAR (stand-off %.0f) - no move" % (tr, FINAL_TREE_STANDOFF_MM))
            return turned, 0.0
        # _go_once, not go: the front guard stopping us here IS arrival, never wait for it to clear.
        # 2026-11-21: + a SHORT stall stop - low things (moss, fence) are under the scan plane.
        stall = {"m": 0.0, "t": time.monotonic(), "t0": time.monotonic()}

        def final_stall(moved_mm):
            now = time.monotonic()
            if moved_mm - stall["m"] > 5.0:
                stall["m"], stall["t"] = moved_mm, now
                return False
            return now - stall["t0"] > 0.8 and now - stall["t"] > FINAL_STALL_S
        _, moved, why = self.drive._go_once(move, label="FINAL", stop_when=final_stall)
        self.c.stop()
        t_stop = time.monotonic()
        self.c.pump(FINAL_SETTLE_S)
        p3 = self._fresh_live_pose(t_stop)
        self.log("  FINAL: moved %.0f mm (%s), %s mm from %s (want %.0f)"
                 % (moved, why, "%.0f" % G.dist_mm(p3[:2], target) if p3 else "?", name, M2_STOP_MM))
        # 2026-11-21 audit H3: the tree was found by position - aim at IT, never back at the stored coordinate + bias
        tree2 = self._tree_at_target(target, name, tol=FINAL_TREE_TOL_MM)
        if tree2 is not None:
            tb2 = tree2[0]
            if abs(tb2) >= M2_LIDAR_MIN_TURN_DEG:
                ok, _, why = self.turn.by(tb2, label="onto the tree before the spray", force=True)
                self.log("  TREE: re-aimed %+.1f deg onto it before the spray (%s)" % (tb2, why))
                if ok:
                    turned += tb2
                self.c.stop(); self.c.pump(FINAL_SETTLE_S)
            self.log("  AT SPRAY (by position): %s at %+.1f deg, %.0f mm" % (name, tb2, tree2[1]))
            return turned, max(0.0, moved)
        self.log("  AT SPRAY: the tree was not re-found after the move - falling back to the pose aim")
        if p3 is not None:
            e = self._aim_error(p3, target)
            if FINAL_SPRAY_REAIM_DEG < abs(e) <= FINAL_SPRAY_REAIM_MAX_DEG:
                ok, _, why = self.turn.by(e, label="re-aim before the spray", force=True)
                self.log("  FINAL: the move in drifted %+.1f deg - re-aimed before the spray (%s)" % (e, why))
                if ok:
                    turned += e
                    self.c.stop()
                    t_stop = time.monotonic()
                    self.c.pump(FINAL_SETTLE_S)
                    p3 = self._fresh_live_pose(t_stop) or p3
                    e = self._aim_error(p3, target)
            self.log("  AT SPRAY: %s %+.1f deg off the aim (live pose, incl. the %+.1f bias), %.0f mm"
                     % (name, e, M2_AIM_BIAS_DEG, G.dist_mm(p3[:2], target)))
            if M2_LIDAR_AIM:
                # where the pose puts the tree, WITHOUT the bias (the bias corrects the pose, not the tree)
                exp_b = G.diff_deg(G.bearing_deg(p3[:2], target), p3[2])
                lb = self._lidar_tree(exp_b, name)
                if lb is not None and abs(lb) >= M2_LIDAR_MIN_TURN_DEG:
                    ok, _, why = self.turn.by(lb, label="aim at the tree the LiDAR sees", force=True)
                    self.log("  LIDAR AIM: turned %+.1f deg onto the tree (%s)" % (lb, why))
                    if ok:
                        turned += lb
                        self.c.stop()
                        self.c.pump(FINAL_SETTLE_S)
                        lb2 = self._lidar_tree(0.0, name)
                        self.log("  AT SPRAY (LiDAR): the tree %s off the nose"
                                 % ("%+.1f deg" % lb2 if lb2 is not None else "not re-measured"))
                elif lb is not None:
                    self.log("  AT SPRAY (LiDAR): the tree %+.1f deg off the nose - on it" % lb)
        else:
            self.log("  AT SPRAY: no fresh live pose - aim not checked")
        return turned, max(0.0, moved)

    def _back_out(self, closer):
        """Undo the move in, so UNDOCK starts where it always did. No turn back: the way home runs on
        the live pose, and from the aimed heading it finished 15 mm from HOME (2026-10-30 20:17)."""
        if closer > 0.0:
            ok, moved, why = self.drive.go(closer, reverse=True, label="back out")
            self.log("  backed out %.0f of %.0f mm (%s)" % (moved, closer, why))

    # -----------------------------------------------------------------------
    def _back_until_abeam(self, r):
        """Reverse straight back until the obstacle is level with the rover.

        OPERATOR: "move backwards until it is in line with obstacle."

        No turn. The rover is already pointing at the target, so it simply
        backs down the leg it just drove, and stops when the obstacle sits at
        90 degrees to its heading - directly out to one side.

        The stopping condition is a BEARING, not a distance, which is why it
        is worth doing this way: it is true at the same physical place
        whatever errors the drive out accumulated, so it does not inherit
        them.
        """
        obstacles = [o for o in P.merge_clusters(P.drop_zones(self._obstacles))]
        if not obstacles:
            r.note("no obstacle mapped - nothing to line up with")
            self.log("BACK OFF: no obstacle mapped, not reversing")
            return
        # the best-supported one; that is the thing the route went around
        obst = max(obstacles, key=lambda o: o.n_returns)
        start = self.pose.xy
        heading = self.pose.heading

        def dead_reckoned(mm):
            xy = G.project(start, heading + 180.0, mm)
            return G.norm_deg(G.bearing_deg(xy, obst.xy) - heading)

        # DEAD RECKONING DRIVES THE TRIGGER, AND THAT IS DELIBERATE.
        # The LiDAR is the better witness of where the obstacle is - run 208
        # had them 8.8 degrees apart and the LiDAR was right. But
        # perc.find() gates candidates against where the target SHOULD be,
        # computed from self.pose, and self.pose is not updated DURING a leg,
        # only after it. So the gate drifts off the real object as the rover
        # reverses, and run 209 reversed 317mm without the condition ever
        # firing - while dead reckoning was reading -72 degrees and would
        # have fired long before.
        #
        # Over a few hundred millimetres of straight reversing, dead
        # reckoning is exactly what it is good at. The LiDAR still checks the
        # answer afterwards, where it can be asked from a settled pose.
        rel_bearing = dead_reckoned

        here = dead_reckoned(0.0)
        self.log("BACK OFF until the obstacle at (%.0f, %.0f) is abeam, "
                 "then %.0fmm more" % (obst.xy[0], obst.xy[1], ABEAM_EXTRA_MM))
        self.log("  it is at %+.1f deg now; abeam is +-90" % here)
        if abs(here) <= 90.0:
            self.log("  already abeam or past it - reversing the extra "
                     "%.0fmm only" % ABEAM_EXTRA_MM)

        # Far enough to find abeam AND go the extra distance past it. This
        # used to stop at the elbow the rover came from - which is nearer
        # than abeam-plus-200 whenever the second leg is short, and run 209
        # ran out of leg at 311mm for exactly that reason. The arena bound
        # and the rear guards are what actually keep this safe.
        limit = min(BACK_MAX_MM,
                    G.clamp_to_arena(start, heading + 180.0, BACK_MAX_MM))
        self.log("  reversing at most %.0fmm" % limit)

        # LEAD THE COAST. Run 208's condition fired at 264mm and the body
        # finished at 332 - 68mm past the point it decided to stop, because
        # a stop_when ends the leg and the coast happens afterwards, exactly
        # as it does for a normal leg. A normal leg cuts early by the learned
        # lead; this has to as well, or "200mm more" means 270.
        lead = self.drive.rev_lead
        mark = {"abeam_at": None}

        def done(mm):
            if mark["abeam_at"] is None:
                if abs(rel_bearing(mm)) <= 90.0:
                    mark["abeam_at"] = mm
                    self.log("    abeam at %.0fmm - now %.0fmm more"
                             % (mm, ABEAM_EXTRA_MM))
                else:
                    return False
            return (mm - mark["abeam_at"]) >= max(0.0, ABEAM_EXTRA_MM - lead)

        ok, moved, why = self.drive.go(limit, reverse=True, label="BACK OFF",
                                       stop_when=done)

        got = dead_reckoned(moved)
        if mark["abeam_at"] is not None:
            self.log("  abeam at %.0fmm, stopped at %.0f - %.0fmm past it "
                     "(asked for %.0f)"
                     % (mark["abeam_at"], moved, moved - mark["abeam_at"],
                        ABEAM_EXTRA_MM))
        else:
            self.log("  never reached abeam in %.0fmm" % moved)
        self.log("  stopped %.0fmm back; dead reckoning puts the obstacle at "
                 "%+.1f deg (%s)" % (moved, got, why))
        # say what the LiDAR actually sees, not just what dead reckoning says
        seen = self.perc.find(obst.xy, gate_deg=35.0, gate_mm=500.0,
                              radius_mm=obst.radius_mm)
        if seen is not None:
            self.log("  LiDAR puts it at %+.1f deg, %.0fmm - %.1f deg from "
                     "where dead reckoning does"
                     % (seen[0], seen[1], abs(G.norm_deg(seen[0] - got))))
        else:
            self.log("  LiDAR cannot pick it out from here to confirm")
        if mark["abeam_at"] is not None:
            over = (moved - mark["abeam_at"]) - ABEAM_EXTRA_MM
            if abs(over) > 60.0:
                r.note("finished %+.0fmm off the asked %.0fmm past abeam"
                       % (over, ABEAM_EXTRA_MM))
        else:
            r.note("never reached abeam - reversed %.0fmm and stopped" % moved)

    # -----------------------------------------------------------------------
    def _look_at(self, r, zone_name=LOOK_AT_ZONE):
        """Turn LEFT until the named zone is in front of the rover.

        OPERATOR: "turns left until it sees M1 (the Box). thats it."

        The turn is closed on the LiDAR scan match like every other turn
        here, so "left until it sees it" is executed as "left to the bearing
        where it is" - which is the same thing, arrived at by measurement
        rather than by watching for a detection that only appears in a
        fraction of frames.

        Then it actually looks, with both sensors, and says what it found.
        Finding nothing is reported, not treated as failure: M1 is a vase
        that sits below the beam plane at range and is routinely invisible.
        """
        zone = G.ZONES[zone_name]
        want = G.bearing_deg(self.pose.xy, zone)
        left = (want - self.pose.heading) % 360.0
        self.log("LOOK AT %s at (%.0f, %.0f): bearing %+.1f from here, so "
                 "%.1f deg to the LEFT" % (zone_name, zone[0], zone[1], want,
                                           left))
        if left > LOOK_MAX_LEFT_DEG:
            self.log("  that is nearly all the way round - turning %.1f deg "
                     "RIGHT instead" % (360.0 - left))
            ok, got, why = self.turn.to_bearing(want, "look at %s" % zone_name)
        else:
            ok, got, why = self.turn.by(left, label="look left at %s"
                                        % zone_name)
        if not ok:
            r.note("could not turn to face %s: %s" % (zone_name, why))
            self.log("  turn failed: %s" % why)
            return

        self.log("  dead reckoning says that is done (%.1f deg off)"
                 % abs(G.diff_deg(want, self.pose.heading)))

        # NOW CHECK IT AGAINST THE THING WE ARE AIMING AT.
        # The turn did exactly what it was told; what it was told came from
        # dead reckoning, whose heading has drifted by the end of a run. Run
        # 211 declared itself aimed with 1.3 deg to spare while the LiDAR was
        # looking straight at M1 fifteen and a half degrees off the nose -
        # and the 45 degree swing then went on top of that error.
        #
        # The rover is STATIONARY here, which is the case where find() works:
        # the stale-pose problem that broke run 209 only applies during a
        # leg. So ask the sensor that measures bearings to a tenth of a
        # degree, and turn by whatever it says is left.
        seen = None
        for attempt in range(LOOK_AIM_TRIES):
            self.c.pump(0.5)
            seen = self.perc.find(zone, gate_deg=45.0, gate_mm=700.0,
                                  log=self.log)
            if seen is None:
                self.log("  LiDAR cannot pick %s out - leaving the aim on "
                         "dead reckoning" % zone_name)
                break
            self.log("  LiDAR SEES IT at %+.1f deg, %.0fmm surface, "
                     "%.0fmm wide" % (seen[0], seen[1], seen[2]))
            if abs(seen[0]) <= LOOK_AIM_TOL_DEG:
                self.log("  aimed, on the LiDAR's word")
                # AND NOW WE KNOW THE HEADING. The rover is pointing at a
                # landmark whose coordinates are known, so the heading is
                # not a matter of opinion any more. Correcting the POINTING
                # and leaving the BELIEF wrong is what made run 213's swing
                # miss - it computed its target from a heading 17 degrees
                # out and turned perfectly to the wrong place.
                self._two_landmark_fix(r, zone, seen)
                break
            self.log("  correcting %+.1f deg onto it" % seen[0])
            okc, _, whyc = self.turn.by(seen[0], label="aim at %s" % zone_name)
            if not okc:
                r.note("could not correct the aim onto %s: %s"
                       % (zone_name, whyc))
                break
        # the camera is informational here and must not hold the sequence up
        # for twelve seconds doing it - see the spray path for the same fault
        verdict, detail = self.perc.camera_says(
            0.0, expect=TARGET_LABELS)
        self.log("  camera: %s - %s" % (verdict, detail))
        r.looked_at = (zone_name, seen is not None, verdict)

        if SWING_REAR_AT_HOME:
            self._swing_rear_home(r)
            self._back_and_square(r)

    def _back_and_square(self, r):
        """Reverse FINAL_BACK_MM, then turn RIGHT onto the box heading.

        The swing has just put the rear on HOME, so this backs down that line
        and squares up facing the way the rover started - ready to be driven
        again without being re-placed by hand.
        """
        rear = G.norm_deg(self.pose.heading + 180.0)
        want = G.clamp_to_arena(self.pose.xy, rear, FINAL_BACK_MM)
        if want < FINAL_BACK_MM - 1.0:
            self.log("BACK %.0fmm: shortened to %.0f to stay in the arena"
                     % (FINAL_BACK_MM, want))
        else:
            self.log("BACK %.0fmm along the line the rear is on" % want)
        if want < 40.0:
            r.note("no room to reverse the final %.0fmm" % FINAL_BACK_MM)
        else:
            ok, moved, why = self.drive.go(want, reverse=True,
                                           label="BACK OFF HOME")
            if not ok:
                r.note("the final %.0fmm reverse stopped after %.0f: %s"
                       % (want, moved, why))

        turn = G.diff_deg(FINAL_SQUARE_TO_DEG, self.pose.heading)
        self.log("SQUARE UP to %+.1f - a %.1f deg turn to the %s"
                 % (FINAL_SQUARE_TO_DEG, abs(turn),
                    "RIGHT" if turn < 0 else "LEFT"))
        ok2, got, why2 = self.turn.to_bearing(FINAL_SQUARE_TO_DEG,
                                              "square up")
        if not ok2:
            r.note("could not square up at the end: %s" % why2)

        # ...and the last leg home. Squared onto the box heading, the rear
        # points straight down the arena at HOME.
        if FINAL_BACK2_MM >= 40.0:
            rear2 = G.norm_deg(self.pose.heading + 180.0)
            want2 = G.clamp_to_arena(self.pose.xy, rear2, FINAL_BACK2_MM)
            self.log("BACK %.0fmm more%s" % (want2,
                     " (shortened to stay in the arena)"
                     if want2 < FINAL_BACK2_MM - 1.0 else ""))
            if want2 >= 40.0:
                ok3, moved3, why3 = self.drive.go(want2, reverse=True,
                                                  label="HOME")
                if not ok3:
                    r.note("the last %.0fmm stopped after %.0f: %s"
                           % (want2, moved3, why3))

        r.home_error_mm = G.dist_mm(self.pose.xy, G.HOME_XY)
        self.log("  finished at (%.0f, %.0f) heading %+.1f - %.0fmm from HOME"
                 % (self.pose.xy[0], self.pose.xy[1], self.pose.heading,
                    r.home_error_mm))

    def _two_landmark_fix(self, r, zone, m1_seen):
        """Solve the pose from M1 AND the obstacle, then re-aim if it moved.

        A heading taken from ONE landmark is only as good as the assumed
        position - the single-landmark fix can correct the range to it and
        nothing else, because the position is free along a circle. The part
        it cannot touch, the tangential one, IS the heading error: 74mm of
        lateral error at M1's 600mm range is 7 degrees, and 7 degrees is
        exactly the residual that has been showing up in the final turn.

        At this point in the run the rover can see both M1 and the obstacle,
        and both have known arena coordinates. Two ranges pin the position
        outright, and the heading follows with no dead reckoning in it.
        """
        obstacles = P.merge_clusters(P.drop_zones(self._obstacles))
        if not obstacles:
            self.log("  no obstacle mapped - cannot cross-fix the pose")
            return
        obst = max(obstacles, key=lambda o: o.n_returns)
        o_seen = self.perc.find(obst.xy, gate_deg=60.0, gate_mm=500.0,
                                radius_mm=obst.radius_mm, log=self.log)
        if o_seen is None:
            self.log("  cannot see the obstacle from here - leaving the pose "
                     "on the single-landmark fix")
            okh, whyh = self.pose.heading_fix(zone, m1_seen[0])
            self.log("  heading fix: %s" % whyh)
            return
        self.log("  obstacle also visible at %+.1f deg, %.0fmm surface, "
                 "%.0fmm wide" % (o_seen[0], o_seen[1], o_seen[2]))
        # SURFACE + THAT OBJECT'S OWN RADIUS, ONCE EACH. find() no longer
        # guesses a centre, so there is one place the radius is added and it
        # is here, where the caller knows which object it asked about.
        ok, why = self.pose.fix_from_two(
            zone, m1_seen[1] + G.ZONE_RADIUS_MM,
            obst.xy, o_seen[1] + obst.radius_mm, m1_seen[0])
        self.log("  two-landmark fix: %s" % why)
        if not ok:
            okh, whyh = self.pose.heading_fix(zone, m1_seen[0])
            self.log("  falling back to the single landmark: %s" % whyh)

    def _rear_line(self, heading):
        """(rear bearing, where a reverse lands, body clearance) for a pose."""
        rear = G.norm_deg(heading + 180.0)
        reach = G.clamp_to_arena(self.pose.xy, rear, 900.0)
        end = G.project(self.pose.xy, rear, reach)
        gap = P.worst_gap_mm(self.pose.xy, end,
                             P.merge_clusters(P.drop_zones(self._obstacles)))
        return rear, end, reach, gap

    def _swing_rear_home(self, r):
        """Swing left until the rear points at HOME on a line that clears."""
        want = G.norm_deg(G.bearing_deg(self.pose.xy, G.HOME_XY) + 180.0)
        _, end, reach, gap = self._rear_line(want)
        self.log("  now swinging LEFT to point the rear at HOME")
        self.log("    facing %+.1f would put the rear on HOME; a reverse "
                 "would run %.0fmm to (%.0f, %.0f), %.0fmm from HOME, "
                 "clearing by %s"
                 % (want, reach, end[0], end[1], G.dist_mm(end, G.HOME_XY),
                    "nothing mapped" if gap == float("inf")
                    else "%.0fmm" % gap))

        # if that line is too tight, take the nearest heading that is not
        if gap != float("inf") and gap < P.MIN_GAP_MM:
            best = None
            off = SWING_SEARCH_STEP
            while off <= SWING_SEARCH_DEG:
                for cand in (G.norm_deg(want + off), G.norm_deg(want - off)):
                    _, e2, _, g2 = self._rear_line(cand)
                    if g2 >= P.MIN_GAP_MM and (best is None or off < best[0]):
                        best = (off, cand, e2, g2)
                if best:
                    break
                off += SWING_SEARCH_STEP
            if best:
                self.log("    that clears only %.0fmm - shifting %.0f deg to "
                         "%+.1f, which clears %.0fmm and lands %.0fmm from "
                         "HOME" % (gap, best[0], best[1], best[3],
                                   G.dist_mm(best[2], G.HOME_XY)))
                want = best[1]
            else:
                r.note("no rear heading within %.0f deg clears %.0fmm"
                       % (SWING_SEARCH_DEG, P.MIN_GAP_MM))
                self.log("    and nothing within %.0f deg clears - going to "
                         "the HOME-facing one anyway and letting the guards "
                         "decide" % SWING_SEARCH_DEG)

        left = (want - self.pose.heading) % 360.0
        if left > LOOK_MAX_LEFT_DEG:
            self.log("    %.1f deg left is the long way round - turning "
                     "%.1f deg right instead" % (left, 360.0 - left))
            ok2, _, why2 = self.turn.to_bearing(want, "swing rear to HOME")
        else:
            self.log("    turning %.1f deg LEFT" % left)
            ok2, _, why2 = self.turn.by(left, label="swing rear to HOME")
        if not ok2:
            r.note("could not swing the rear onto HOME: %s" % why2)
            return

        rear, end, reach, gap = self._rear_line(self.pose.heading)
        self.log("  facing %+.1f, rear points %+.1f" % (self.pose.heading,
                                                        rear))
        self.log("  reversing from here would run %.0fmm to (%.0f, %.0f); "
                 "HOME is (%.0f, %.0f), %.0fmm away"
                 % (reach, end[0], end[1], G.HOME_XY[0], G.HOME_XY[1],
                    G.dist_mm(end, G.HOME_XY)))
        self.log("  that line clears the obstacle by %s"
                 % ("nothing mapped" if gap == float("inf")
                    else "%.0fmm of body" % gap))
        r.rear_line = (rear, end, None if gap == float("inf") else gap)

    # -----------------------------------------------------------------------
    def _return_home(self, r):
        """Reverse back through the points the outbound legs started from.

        + BECOMES -, BUT AIMED AT A PLACE RATHER THAN ALONG A VECTOR.
        The first version squared onto each leg's recorded BEARING and
        reversed its recorded DISTANCE. That reproduces the outbound path
        only if the pose at the dock is exactly the pose the outbound
        finished at - and it is not, because the landmark fix corrects it
        there, by 83mm on run 199.

        The cost was measured. Reversing leg 1 put the obstacle 162mm off the
        corridor centreline - 32mm from the body - where the route had
        planned 122mm of clearance and would have put it at 252mm. The rover
        was 90mm closer to the obstacle than the path it believed it was
        retracing, and the rear guard stopped it dead, twice, on runs 197 and
        199.

        So each return leg now steers at the POSITION that outbound leg
        started from. Same path, same order, still driven in reverse - but
        any correction the pose has picked up since is absorbed instead of
        ignored. The distance is recomputed from where the rover actually is,
        which is what the recorded distance was standing in for all along.
        """
        self.log("RETURN: %d leg(s), reversed to the points they started from"
                 % len(r.legs_driven))
        for i, (bearing, dist, waypoint) in enumerate(
                reversed(r.legs_driven), 1):
            to_wp = G.bearing_deg(self.pose.xy, waypoint)
            need = G.dist_mm(self.pose.xy, waypoint)
            self.log("  -- return %d: back to (%.0f, %.0f), %.0fmm away "
                     "(outbound drove %.0fmm on %+.1f)"
                     % (i, waypoint[0], waypoint[1], need, dist, bearing))
            if need < P.MIN_LEG_MM:
                self.log("     already there")
                continue
            # SAY WHETHER THIS LINE IS CLEAR BEFORE DRIVING IT.
            # The OUTBOUND leg to this waypoint was clear by construction -
            # the planner chose it. The REVERSE line from wherever the rover
            # actually is now has never been checked against anything, and
            # after the dock's landmark fix it is not the same line. Two runs
            # were stopped by the rear guard on exactly this, and both times
            # the first thing worth knowing was how much room the route
            # thought it had.
            # DROP THE ZONES FIRST, exactly as the planner does. Without
            # that this warned about the M1 vase - a target, not a hazard -
            # and reported 54mm on a line that had 143mm of real clearance.
            # A diagnostic that cries wolf is worse than none: it sent me
            # looking at the route when the fault was in the pose.
            gap = P.worst_gap_mm(self.pose.xy, waypoint,
                                 P.merge_clusters(P.drop_zones(
                                     self._obstacles)))
            if gap == float("inf"):
                self.log("     nothing mapped on this line")
            elif gap < P.MIN_GAP_MM:
                self.log("     WARNING: only %.0fmm of body clearance on this "
                         "line (floor %.0f) - the rear guard will probably "
                         "stop it" % (gap, P.MIN_GAP_MM))
            else:
                self.log("     %.0fmm of body clearance on this line" % gap)

            # to reverse INTO a point, face directly away from it
            face = G.norm_deg(to_wp + 180.0)
            if abs(G.diff_deg(face, self.pose.heading)) > TURN_TOL_DEG:
                ok, _, why = self.turn.to_bearing(
                    face, "square up to return leg %d" % i)
                if not ok:
                    r.note("could not square up for return leg %d: %s"
                           % (i, why))
                    break
            dist = need
            capped = G.clamp_to_arena(self.pose.xy, face + 180.0, dist)
            if capped < dist - 1.0:
                self.log("     shortened %.0f -> %.0fmm to stay in the arena"
                         % (dist, capped))
                dist = capped
            ok, moved, why = self.drive.go(dist, reverse=True,
                                           label="RETURN %d" % i)
            if not ok:
                r.note("return leg %d stopped after %.0f of %.0fmm: %s"
                       % (i, moved, dist, why))
                # A BLOCKED LEG IS NOT A FAILED RETURN.
                # This used to break out of the loop entirely, so one guard
                # trip on the first leg meant the second never ran and the
                # rover sat wherever it stopped - 801mm from HOME on run 200,
                # having got 45mm into a 408mm leg. But the next leg aims at
                # a DIFFERENT waypoint on a different bearing, and it is
                # recomputed from wherever the rover actually is, so it is
                # worth attempting: the thing that blocked this line is very
                # often not on the next one.
                # Only give up if the rover has stopped moving at all, which
                # means turning or reversing is no longer achieving anything.
                if moved < 20.0:
                    r.note("no progress at all - abandoning the return")
                    break
                self.log("     carrying on to the next leg from here")

        # Square up on the heading the box is set to, so the next run's
        # re-anchor does not bake a crooked pose into the arena frame.
        self.turn.to_bearing(G.HOME_HEADING_DEG, "square up at HOME")
        r.home_error_mm = G.dist_mm(self.pose.xy, G.HOME_XY)
        self.log("  finished at (%.0f, %.0f), %.0fmm from HOME"
                 % (self.pose.xy[0], self.pose.xy[1], r.home_error_mm))
        if r.home_error_mm > HOME_TOL_MM:
            r.note("finished %.0fmm from HOME, outside the %.0fmm tolerance"
                   % (r.home_error_mm, HOME_TOL_MM))
