#!/usr/bin/env python3
"""M2 the way the operator drew it: Turn 1, Move 1, Turn 2, Move 2 (dock).

    python3 route_mission.py              pre-flight only, drives nothing
    python3 route_mission.py --plan       pre-flight + ask Nav2 for the route
    python3 route_mission.py --run        actually drive it

WHY THIS EXISTS ALONGSIDE m2_mission.py
---------------------------------------
m2_mission hands a goal to Nav2 and lets the MPPI controller drive. That was
tried on 2026-08-25 and the operator's report was: "it did not succeed, it
failed, it's exactly 800mm left of the zone, and it was too complex, and it
spun too much. It wasn't A* or shortest path."

Every part of that is explained by ONE architectural choice: a sampling
controller re-steers continuously, so on a chassis that ARCS through a ~143mm
pivot radius every correction is also a 143mm translation. The rover walks
itself sideways while "following" the path. MPPI was doing its job; the job is
wrong for this chassis.

So this file keeps Nav2 for the half it is genuinely good at - A* over a
costmap that has the obstacle in it - and throws away the half that hurts.
Execution is discrete: turn, then drive straight, then re-measure. Between
segments the rover is stationary and its pose is re-read, so the arc error
from a turn is OBSERVED rather than accumulated.

    PLAN     Nav2 ComputePathToPose        - A*, obstacle may be anywhere
    REDUCE   fpms_route.simplify_path      - dense grid path -> corners
    TURN 1   turn_to(), closed on the LiDAR
    MOVE 1   drive(), straight, corridor-monitored, until CLEAR of the obstacle
    TURN 2   turn_to(bearing to the zone)  - the "look EXACTLY at it" step
    MOVE 2   lidar_dock.dock()             - the crawl that already worked

THE TURN IS CLOSED ON THE LIDAR, NOT ON ANY YAW SOURCE
------------------------------------------------------
No yaw source on this rover has ever survived a measurement. The board's fused
yaw under-read by 1.60x and was sign-inverted; the gyro RATE under-read by
about 4x (38.7 deg asked, 36.0 measured, ~145 observed); odometry theta was
once frozen at exactly 0.0 across 139 degrees of real turning. Meanwhile a
rotation-only scan match resolves to 0.09 degrees on a 1.05 degree bin in
test, holds to 0.14 degrees when the turn also translates the body 143mm, and
to 0.3 degrees with 15% of returns dropped. See test_route.py.

(Scan matching for POSITION is a different question and the answer there is
no: it invented ~800mm of error in this arena, because the boundary is floor
tape the scanner looks straight over and there is nothing static to fix a
position against. Rotation only needs the room to keep its silhouette.)

SAFETY
------
 - The bridge boots DISARMED; this arms for the drive and disarms in a finally
   block, so a crash or Ctrl-C still leaves the wheels gated.
 - Every drive is bounded by distance AND time AND a corridor check.
 - Every turn is bounded by measured degrees AND time.
 - --run refuses unless pre-flight passes.
"""
import argparse
import json
import io
import math
import os
import signal
import sys
import time

import fpms_route as R
import fpms_lake as lake
import lidar_dock
import rclpy
import tf2_ros
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import (DurabilityPolicy, QoSProfile,
                       ReliabilityPolicy)
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool, Float32, Int32MultiArray, String

# --- arena, in millimetres. fpms_missions.py is the source of truth for these
ARENA_W, ARENA_H = 1000.0, 1200.0
# WHERE THE ROVER MAY DRIVE is ARENA_W/H above. WHERE A DETECTED OBJECT MAY
# PLAUSIBLY BE is wider: M1 measures at y=1204, just past the driveable
# bound, and find_node_cluster used to reject any lock resolving outside the
# arena - which would throw away the real zone. Widening ARENA_H instead
# would let clamp_to_arena drive the rover INTO the zones, so the two bounds
# are kept apart deliberately.
OBJ_X_MIN, OBJ_X_MAX = -100.0, 1100.0
# Raised from 1400 on 2026-09-03: the FIXED zones sit at y=1357.5, so a lock
# that resolves even 45mm long of M2 used to fall outside the bound and be
# thrown away as "cannot be the node" before NODE_POS_TOL_MM ever got a say.
# Widening THIS is safe - it only says where an object may plausibly be.
# Widening ARENA_H is NOT, and is a different number for that reason.
OBJ_Y_MIN, OBJ_Y_MAX = -100.0, 1700.0
HOME = (842.5, 157.5)
# MEASURED on the LiDAR 2026-09-02 with the rover verified in the box, and
# identified by the operator: "Vase is M2, box is M1". Both zones are real
# objects the scanner can see once they are inside its range - they were
# invisible earlier only because they sat further out AND the obstacle at
# 510mm was directly in front of M2, occluding it.
#
# FIXED BY THE OPERATOR 2026-09-03. This is no longer a measurement and must
# not be "re-measured" into something else: every failure of the 2026-09-02
# session traced to a zone constant that had drifted from the truth, and the
# answer is to stop chasing the LiDAR and pin the geometry down.
#
#   "M2 is exactly 1000mm in front of the TIP of the rover, so 1200 mm away
#    from lidar scan view."
#
# The tip is LIDAR_TO_FRONT_MM (200) ahead of the scanner, so 1000 + 200 =
# 1200mm of LiDAR range, straight ahead of HOME on heading 90:
#     (842.5, 157.5 + 1200) = (842.5, 1357.5)
#
# NOTE it sits past ARENA_H (1200). That is intended and is exactly why
# OBJ_Y_MAX exists as a separate, wider bound - the zones are OUTSIDE the
# driveable arena. Do NOT widen ARENA_H to match, because clamp_to_arena
# would then happily drive the rover into the zone.
M2 = (842.5, 1357.5)
# ZONE 1, added 2026-08-28. The midpoint of the two ZONE CENTRES, (90,1110)
# and (910,1110). NOT the midpoint of the constants in this file: M2 above is
# a dock pose, pulled in because 910 + 115 of body overhangs the 1000mm wall,
# so averaging the constants would land at (485, 1092.5) - 25mm out on a rover
# that docks to tens of millimetres. Zone 1 needs no dock offset: at x=500 the
# body spans 385-615, clear of both side walls.
# FIXED BY THE OPERATOR 2026-09-03, same standing as M2 above.
#
#   "M1 is exactly 430mm to the left of M2, facing rover."
#
# Left, for a rover facing arena +Y with CCW positive, is arena -X. A pure
# lateral offset at M2's distance:
#     (842.5 - 430, 1357.5) = (412.5, 1357.5)
#
# History, so nobody re-derives it: M1 was ONCE (500,1110), invented as the
# midpoint of two zone centres rather than measured. That put a phantom
# hazard in the MIDDLE of the arena and made a two-leg path to M2 look
# impossible whatever its shape. It was then measured three times in one day
# at (325,1071), (371,1107) and (297,1249) because the box kept being moved.
# It is FIXED now.
M1 = (412.5, 1357.5)
TARGETS = {"M1": M1, "M2": M2, "HOME": HOME}

# --- map frame == the rover's boot frame: map +x is arena +Y, map +y arena -X
def arena_to_map(ax, ay):
    return (ay - HOME[1]) / 1000.0, -(ax - HOME[0]) / 1000.0


def map_to_arena(mx, my):
    return HOME[0] - my * 1000.0, HOME[1] + mx * 1000.0


# --- driving -----------------------------------------------------------------
# Turn rate vs duty on this chassis is 6.3x NON-LINEAR. Duty 30 yields about
# 16 deg/s and could never finish a 90 degree turn inside its timeout; 50 is
# the measured floor for a turn that completes. Do not lower these to make the
# rover "gentler" - a turn that cannot finish is not gentle, it is a runaway.
TURN_DUTY = 50            # kept for turn_check.py
TURN_HZ = 20.0
# 0.9s, not 0.45. The body rings after the wheels stop and /scan_lidar only
# arrives at 9.4Hz, so a shorter settle measures a rover that is still moving.
TURN_SETTLE_S = 0.9
# 3.0 deg, because that is near the smallest turn this chassis can express: at
# duty 30 a minimum-length burst delivers about 3 degrees, most of it coast.
# A tolerance below the hardware's resolution is a loop that cannot terminate.
TURN_TOL_DEG = 2.5
# HEADING BIAS PLAUSIBILITY BOUND, added 2026-09-03.
#
# heading_bias was an unbounded accumulator with no sanity check at all:
# here() returns degrees(map_yaw) + 90 + heading_bias and never wraps, which
# is how run-090 came to print a heading of +464.6 degrees. One bad LiDAR
# rotation match injected +93.9 degrees in a SINGLE turn in run-095.
#
# A gyro cannot drift 94 degrees in one turn. A disagreement that large is
# not slip, it is a bad match, and folding it in corrupts every subsequent
# leg - which is why it bit hardest on RETURN legs, after the errors had had
# time to accumulate. Reject the outlier instead of believing it.
POS_SLIP_MAX_MM = 200.0    # per-leg: a wheel/LiDAR travel disagreement
                           # larger than this is not genuine drift, it is
                           # a different object or a bad match - the same
                           # discipline as SLIP_MAX_DEG below, for distance.
POS_BIAS_MAX_MM = 350.0    # total: the accumulator is clamped here.
SLIP_MAX_DEG = 15.0        # per-turn: above this the LiDAR match is wrong,
                           # not the gyro, so the sample is DISCARDED.
HEADING_BIAS_MAX_DEG = 30.0  # total: the accumulator is clamped here. If it
                             # ever saturates, something is genuinely wrong
                             # and the log says so rather than drifting on.
# The rover physically overshoots what the yaw reports - operator measured
# about 4 degrees on a 58 degree turn, roughly 7%, while the log claimed a
# 1.5 degree UNDERSHOOT. Both hold only if the yaw under-reads, so this is a
# scale rather than an offset. Confirm on the next run and adjust: short means
# raise it toward 1.0, still long means lower it.
TURN_TRIM = 1.00           # WAS 0.93, removed 2026-09-03. It shrank
                           # every turn request 7% before the closed
                           # loop started, so each turn converged to
                           # within tolerance of a target that was
                           # already short - run-140 Turn 2 asked -84.2,
                           # trimmed to -78.3, delivered -76.7. The trim
                           # was calibrated when the GYRO was the witness;
                           # _burst() measures by LiDAR now and the two
                           # agree to 1-2 deg, so it was double-counting.
# Reverse this far at the very end of every mission. Operator requirement.
END_BACKOFF_MM = 500.0    # OPERATOR 2026-09-03: "increase the first
                          # backwards movement going home by a lot"
                          # after watching run-124. Was 200.0 (itself
                          # raised from 150 earlier). back_out()'s own
                          # rear SAFETY FLOOR still stops it early if
                          # something is actually behind it.
# Set by the SIGTERM handler. A run the operator stopped does not get the
# end-of-mission back-off - STOP means stop.
STOPPED_BY_OPERATOR = False
# A retrace leg that got this far has substantially done its job. Below it,
# the leg really was blocked and pretending otherwise would compound the error.
POST_SPRAY_MIN_MM = 700.0 # Operator, 2026-09-01: 90cm, then "too much by
                          # 200mm" after run-083, which he otherwise called
                          # nearly perfect. 900 - 200 = 700. Applied as a FLOOR
                          # on the first retrace leg, still clamped by the
                          # arena so it cannot ask to drive off the floor.
RETRACE_EXTRA = 1.30      # Operator, 2026-09-01: reverse 30% further after
                          # the spray. Every retrace leg has finished short -
                          # the approach cuts early by APPROACH_LEAD_MM and the
                          # rear guard trims more - so unwinding the SAME
                          # distance can never undo the outbound. Applied to
                          # the leg length before the arena clamp, so it can
                          # ask for more but still cannot leave the floor.
HOME_ARRIVE_TOL_MM = 150.0  # how close the retrace must actually leave
                          # the rover to HOME before the mission accepts
                          # it. run-171's retrace reported success from
                          # 524mm out, so the planner fallback - the only
                          # thing that could recover - never ran.
RETRACE_OK_FRACTION = 0.80
# Aim at 60% of what remains, every time. The sequence converges from below,
# so it CANNOT overshoot by construction - the operator's requirement that the
# second turn must not overshoot. 0.6^n reaches 5% of a 48 degree turn in about
# four bursts.
TURN_APPROACH = 0.6
TURN_MIN_BURST_S = 0.14
# 1.4s and 14 tries. The failed run of 2026-08-26 STRANDED the rover: the
# return needed a 115 degree turn, each 1.0s burst was delivering only 11-15
# degrees, and the loop hit its 8-try ceiling with 14.3 degrees still to go -
# so the turn reported OUT OF TOLERANCE, the leg was abandoned, and the rover
# was left facing nowhere. Running out of attempts mid-turn is a worse failure
# than taking longer, and every burst is still individually bounded.
TURN_STICTION_BURST_S = 0.55  # a burst that follows a DEAD one is sized
                          # by this, not by aim/rate. run-173 climbed the
                          # duty ladder to 50 while aim/rate collapsed the
                          # pulse to 0.14s - the strongest duty for the
                          # shortest time allowed, exactly when the wheels
                          # had stopped. Overshoot is not a risk when
                          # nothing is turning.
TURN_MAX_BURST_S = 1.4
TURN_MAX_TRIES = 14
# MEASURED 2026-08-26, degrees per second INCLUDING coast, per duty. Starting
# points only: turn_to() re-estimates each from what the burst actually
# delivered, so the rover recalibrates itself on the day's floor and battery.
TURN_RATE_DPS = {50: 77.8, 42: 36.0, 36: 12.0, 30: 7.0}
                          # 50 is the LiDAR-MEASURED 77.8 deg/s from the
                          # comment above _pick_duty, not the stale 43.0
                          # the docstring quoted - sizing secs = aim/rate
                          # off 43 would run bursts at half the real rate.
BURST_PLAUSIBLE_MULT = 2.5  # a single burst delivering more than this
                            # many times the STATIC calibration's rate*
                            # duration is a corrupted scan match, not
                            # real motion - discarded before it can
                            # corrupt `turned`, the number that decides
                            # when the turn loop stops.
RATE_LEARN_MIN_FRAC = 0.15  # LOWERED 2026-09-03 from 0.35: at 11.4V
                            # the chassis genuinely turns at about a
                            # quarter of its 12.0-12.5V calibration, and
                            # 0.35 rejected EVERY real measurement in
                            # run-138, pinning self._rate at a speed the
                            # rover did not have. A weak battery is not a
                            # corrupted match. The raw-burst bound
                            # (BURST_PLAUSIBLE_MULT) is what keeps a bad
                            # single reading out of `turned`.
                            # a self._rate update outside this band of
RATE_LEARN_MAX_FRAC = 2.5   # the STATIC TURN_RATE_DPS is discarded, not
                            # believed - see the note on self._rate below.
# The heading the rover is placed on in the start box, and the one it must be
# left on: arena +Y, straight up the arena at the zone. A rover that finishes
# home but crooked is not ready for the next run, and re-anchoring on a crooked
# pose bakes that error into the whole arena frame.
HOME_HEADING_DEG = 90.0
# The last reverse home stops short, because clamp_to_arena trims any leg that
# would end outside the arena AND back_out then cuts early by its own lead.
# Both are deliberate - together they are what stopped the rover reversing out
# the back of the arena - so instead of loosening either, the retrace finishes
# by reversing whatever distance is actually left. Self-limiting: the top-up IS
# the measured residual, so at HOME it is zero and nothing happens.
HOME_TOPUP_MIN_MM = 50.0
HOME_TOPUP_MAX_MM = 420.0
OBSTACLE_FIX_MAX_MM = 700.0  # how far the obstacle fix may disagree with odom
                             # before it is the fix that is suspect
# Only reverse if HOME is genuinely behind. If it has ended up in front, that
# is a different failure and quietly driving forward would hide it.
HOME_TOPUP_BEHIND_TOL_DEG = 50.0

# The operator's requirement, raised twice. First: "that first turn has to turn
# more than 30 degrees" - not a token 9 degree lean past an obstacle at arm's
# length. Then, having watched 32 work: "turning wasn't strong enough, still".
# 45 is the angle the sketch actually draws, and it buys real clearance: at a
# 600mm leg it puts the rover 424mm to the side of the straight line instead of
# 318mm, so the body passes the obstacle with room rather than skimming it.
MIN_FIRST_TURN_DEG = 50.0
# 55 -> 50 on 2026-09-02, and this is the one value that satisfies BOTH of the
# operator's requirements at once. He wants a strong first turn, and he wants
# the leg to finish LEVEL WITH THE OBSTACLE. Those fight each other: passing
# the obstacle on the left costs 555*tan(turn) of lateral travel out of a
# start box only 842mm from the wall. Measured against the arc the chassis
# actually makes (run-092: a +48.7 turn moved the rover 76mm back and RIGHT):
#
#   delivered  leg    ends at    body off  gap past   clears   reaches
#     turn            (x, y)      wall     obstacle   floor?   level?
#      30      689  ( 522, 713)    407       158        NO      yes
#      35      736  ( 447, 713)    332       204      marginal  yes
#      40      796  ( 362, 713)    247       248       yes      yes
#      44      855  ( 283, 713)    168       283       yes      yes
#      48      926  ( 191, 713)     76       316       yes      yes
#      52      916  ( 160, 652)     45       348       yes    61mm short
#
# Below ~35 the path does not clear the obstacle - run-094 delivered 35.1 and
# stopped on the 200mm floor with the obstacle 186mm ahead. Above ~48 the wall
# arrives before the obstacle line does. The usable band is 40-48 DELIVERED,
# and this rover delivers about 0.885 of what it is asked (35.1/40, 49.0/55),
# so 50 asked lands near 44 - the middle of the band.
# Was 45.0, and run-042 turned exactly +45.1 on the first leg. The operator
# watched it and asked for more: a steeper opening turn buys the same lateral
# clearance in a shorter first leg, which is what leaves less to correct on
# the second turn. Turn 2 there was -58.1 deg and Move 2 was 439mm, both of
# which the operator called too much.
# The rover drove OUT OF THE ARENA on 2026-08-26, finishing at (993, 1163) in a
# 1000x1200 box. Nothing objected: the keepout mask is grown 100mm past the
# tape so the planner may legally route into that band, and a 198mm drive
# overshoot carried the body the rest of the way. The mask cannot be tightened
# without stopping the rover rotating at the zone, so the leg length is clamped
# here instead - the arena is known, and no leg has any business ending outside
# it.
ARENA_EDGE_KEEP_MM = 60.0
# clamp_to_arena keeps the POSE 60mm inside the tape, but the body is
# LIDAR_TO_SIDE_MM = 115mm either side, so a leg it calls legal can still
# finish with 55mm of chassis through the wall. That is how run-091 and
# run-092 both ended up jammed against the left edge with the turn guard
# refusing to move. Legs aimed deliberately across the arena use this.
BODY_EDGE_KEEP_MM = 150.0
# ---- the dogleg the operator drew, 2026-09-02 -----------------------------
# Two legs: out to the left past the obstacle, then in to M2. He labelled the
# clearance "200 mm", and clearance - not the elbow position - is the thing
# being specified. It cannot actually be had: HOME sits directly below the
# obstacle (both x ~ 842) with 692mm of room to the left, and clearing 435mm
# perpendicular on a diagonal needs 771mm of lateral travel. Searched over
# every (turn, leg) pair, the ceiling for a two-leg path is 138mm, at a +45.5
# turn and a 970mm leg with the elbow at (151, 870). A three-leg path reaches
# 187mm but costs two more turns, and turns are where the heading bias blows
# up. Operator chose the two-leg.
#
# So the planner SOLVES for it rather than being told an angle: pick the turn
# and leg that maximise the WORST clearance over both legs, subject to the
# body staying inside the arena. That is a number the geometry can be checked
# against, unlike MIN_FIRST_TURN_DEG, which was a proxy for clearance that
# stopped tracking it once the obstacle moved.
OBSTACLE_RADIUS_MM = 120.0
# THE OTHER MARKER IS A HAZARD TOO. run-096 solved a beautiful dogleg round
# the obstacle - 152mm of clearance - and routed leg 2 within 22mm of M1,
# because nothing in the planner had ever been told M1 was there. The
# operator stopped it. Every non-target marker is now scored the same way
# the obstacle is.
#
# It also puts a hard ceiling on this arena. M1 (500,1110) sits directly
# between any left-side elbow and M2, so leg 2 always sweeps past it, and
# searched exhaustively the best worst-case gap is 94mm - for a two-leg
# dogleg AND for a three-leg path. The safety floor trips at 75mm of body
# clearance, so there are 19mm to play with, against a measured ~105mm of
# position drift over a 1086mm leg. The margin is smaller than the error.
# ALWAYS STOP 300MM AWAY FROM THE ZONES. Operator, 2026-09-02, in capitals.
# It is not only the docking standoff - it is a keep-away that applies to the
# whole route. A zone the rover is not driving to is scored as a hazard the
# BODY must stay ZONE_STANDOFF_MM clear of, not merely avoid touching. The
# target zone itself is excluded from the hazard list (path_hazards) because
# the approach is deliberately built to finish exactly ZONE_STANDOFF_MM short
# of it - scoring it as a hazard too would make every plan look impossible.
# OPERATOR DECISION 2026-09-03, option (a): the ROUTING keep-away is
# relaxed to 200mm so the rover may PASS a zone it is not driving to at
# 200mm in transit. THE DOCKING STANDOFF IS UNCHANGED - ZONE_STANDOFF_MM is
# still 300mm, and the approach still finishes exactly 300mm short of the
# target zone. He was given the numbers first: with the obstacle on the
# HOME->M2 line, the only route honouring 300mm everywhere had 4mm of margin
# against an 85mm floor, on a rover whose measured position drift is ~105mm
# per metre. Relaxing transit buys a route with 195mm across +-6 deg.
MARKER_KEEP_MM = 200.0   # pre-flight measures the obstacle's POSITION,
                             # not its size; this is the measured stand-in
DOGLEG_TURN_MIN = 15.0
DOGLEG_TURN_MAX = 70.0
DOGLEG_TURN_STEP = 0.5
DOGLEG_LEG_MIN = 250.0
DOGLEG_LEG_MAX = 1250.0
DOGLEG_LEG_STEP = 10.0
# MEASURED delivered/asked: 35.1/40 = 0.88, 49.0/55 = 0.89, 45.1/50 = 0.90.
# The turn under-delivers repeatably, so the ASK is scaled up to land on the
# solved angle. This is not fighting the underturn - the leg is still re-solved
# from whatever heading is actually reached, so an error here degrades into a
# slightly shorter or longer leg rather than into a collision.
TURN1_BIAS_DEG = 4.0      # OPERATOR 2026-09-04: "increase the first turn
                          # by 4 degrees". Additive, applied in the
                          # direction the turn already goes, so it only
                          # ever makes the turn bigger. Set 0.0 to drop.
TURN2_BIAS_DEG = 4.0      # "...and increase the second turn by 4
                          # degrees". Same rule, on the leg-2 bearing.
TURN_DELIVER_RATIO = 1.00
# WAS 0.885, corrected 2026-09-04. This inflates every solver-chosen
# turn (_ask = _t / TURN_DELIVER_RATIO) and was calibrated while
# TURN_TRIM = 0.93 shrank the target again inside turn_to(); the two
# cancelled. TURN_TRIM went to 1.00 on 2026-09-03 and left this
# uncancelled, so every first turn since has been commanded 13% wide -
# a 60 deg solved turn sent as 67.8. turn_to() is a closed loop
# measured by LiDAR to TURN_TOL_DEG, so the honest command is exactly
# the angle the solver validated.
# THE FLOOR THAT WILL ACTUALLY STOP THE LEG. drive()'s hard floor is a
# corridor FLOOR_HALF_MM (190) either side of the nose: it trips when the
# obstacle's SURFACE comes within 190mm of the nose axis, which is a BODY
# clearance of 190 - 115 = 75mm. run-094 turned 35.1 deg, put the surface
# 184mm across, and died on "object 186mm ahead (min 200)" 411mm into the
# leg. So a leg is never STARTED unless the solver says it clears this with
# margin - turning further is free, and aborting halfway is not.
CAMERA_HFOV_DEG = 60.0      # fpms_camera_awareness's DEFAULT_HFOV_DEG.
                            # Confirmation only: outside +-30 deg the
                            # camera sees nothing, and that is not
                            # evidence that nothing is there.
DOGLEG_MIN_GAP_MM = 85.0    # drive()'s hard floor is a corridor
                            # FLOOR_HALF_MM (190) either side of the nose, so
                            # it trips at a BODY clearance of 190 - 115 = 75mm.
                            # This is that plus 10.
                            #
                            # It was 115 for one build, which was ABOVE what
                            # this arena can deliver: with M1 scored as a
                            # hazard the best worst-case gap anywhere is 94mm,
                            # so every candidate failed the guard and the
                            # solved dogleg was never driven. A guard set
                            # above the achievable ceiling is not a safety
                            # feature, it is a silent disable.
# Below this, the run is tighter than the rover's own position error and the
# operator is told so before it moves. MEASURED run-096: planned elbow
# (155, 855), actual (84, 933) - 105mm of drift over a 1086mm leg.
DOGLEG_COMFORT_GAP_MM = 150.0

DRIVE_DUTY = 26           # phase6's measured forward duty
DRIVE_HZ = 20.0
DRIVE_KPH = 10.0          # heading hold, duty counts per radian of error
DRIVE_CORR_MAX = 6.0
COUNTS_PER_MM = 6.44
# Was 5.5, and that is why every move came up short - the operator saw the
# first forward move fall well before its target. travelled() is
# mean_counts / COUNTS_PER_MM, so a value BELOW the truth makes the rover
# believe it has gone further than it has and cut the move early.
#
# 6.44 is MEASURED against the LiDAR, 20 samples over 16-310mm (a 19:1 range):
# raw_ticks = 1.2018 * actual - 1.6mm, so a pure scale error with no fixed
# offset. 6.44/5.5 = 1.171, so every move gets 17% longer - including the
# first one. The measurement is a property of the wheels, not of this build,
# so it is valid here even though the rest of the file is untouched.
# MEASURED 2026-08-26: asked for 508mm, travelled 706mm. The loop stops when
# the ticks reach the target, but the body carries ~200mm further while the
# duty decays and the wheels settle. That overshoot drove the rover to arena
# (993, 1163) - OUTSIDE a 1000x1200 arena - because the keepout mask is grown
# 100mm past the tape and so did not object.
# Self-calibrating: each drive measures its own overshoot and the next one cuts
# earlier by that much.
DRIVE_LEAD_MM = 150.0
DRIVE_LEAD_MAX_MM = 300.0
# --- LiDAR cross-check on straight legs. INSTRUMENTATION ONLY. -------------
# It measures how far the body actually moved and prints the disagreement with
# the wheels. It does NOT feed the pose. Scan-matching the whole room was tried
# on 2026-08-25 and INVENTED ~800mm of error (see up-odom in bringup.sh and
# fpms-keepout-and-amcl-build), because the arena boundary is tape the scanner
# looks over and the room changes appearance completely across a 1.2m run. The
# obstacle is different: one hard, isolated, well-characterised cluster at a
# known arena position. Ranging against THAT is a measurement; matching the
# room was a guess.
LIDAR_XCHECK_MAX_BEARING_DEG = 85.0   # NOT 55. run-075 refused both of its
                                      # measurements as "geometry too flat" at
                                      # 57 and 63 deg, and they were nothing of
                                      # the kind - solving the same leg at 30,
                                      # 45, 57, 63, 75 and 85 deg recovers the
                                      # true 599mm to 0.0mm every time. The
                                      # real degeneracy is the obstacle going
                                      # abeam, and the discriminant already
                                      # catches that.
LIDAR_XCHECK_TOL_DEG = 20.0           # implied vs observed bearing, or it is
                                      # a different object
BACK_LEAD_START_MM = 250.0 # Reverse and forward do NOT coast the same, and
                          # sharing one model corrupts both. run-072, in one
                          # run: forward carried 106 and 172mm, reverse carried
                          # 250 and 251. The forward approach pulled the shared
                          # lead down to 128 and the next reverse then overran
                          # by 122mm; the retrace overshot HOME by ~183mm total
                          # and left the rover at y=-12, outside the arena and
                          # too boxed in to square up. Seeded from measurement.
APPROACH_LEAD_MM = 230.0  # The dock approach must never overrun into the node.
                          # DRIVE_DUTY is 26, already at this chassis's ~33
                          # stiction floor, so "approach slower" is not
                          # available - below it the odometry stalls while the
                          # wheels still turn. What IS available is cutting
                          # earlier: run-065 measured 204mm of coast against a
                          # 150mm lead and drove 54mm INTO the zone. This is
                          # the worst coast measured, used as a floor for the
                          # final approach only.
TURN_HARD_FLOOR_MM = 175.0  # below this the return is about to vanish into the
                          # 170mm self-filter: stop, no reasoning.
TURN_BODY_MIN_MM = 60.0   # ABSOLUTE body clearance below which a turn stops.
                          # Replaces the closing test, which was the wrong
                          # question: the chassis ARCS through a 143mm radius,
                          # so ANY turn near an object swings the body closer
                          # before it swings away. run-080 aborted three turns
                          # on drops of 8, 9 and 12mm with 168-197mm of real
                          # clearance in hand, killed the retrace, and reversed
                          # only the 180mm end back-off - the "barely went back
                          # 10cm" the operator saw. The scanner is not noisy
                          # (six samples at rest: 540mm every time), so those
                          # drops were real geometry, and reacting to them was
                          # the mistake. What matters is how much room is
                          # actually left, and 60mm of BODY clearance is that.
TURN_CLOSING_MM = 8.0     # retained for reference; no longer gates a turn.
TURN_MAX_TRIES_CLOSE = 40 # A shortened burst turns ~6 deg instead of ~30, so a
                          # fixed 14-try budget buys only ~84 deg and a 98 deg
                          # turn simply runs out - which is how run-066 failed
                          # to face HOME from 161mm away and got lost. Each
                          # burst that close-mode shortens buys back one try.

BODY_HALF_MM = 115.0      # footprint half-width
# ---------------------------------------------------------------------------
# WHERE THE SCANNER ACTUALLY SITS. Measured by the operator 2026-09-01.
# The LiDAR is NOT at the centre of the body: 70mm from the front tip and
# 140mm from the back, so the footprint is 210 x 230mm and the scanner sits
# 35mm FORWARD of centre.
#
# This matters because every range the scanner reports is measured from the
# SCANNER, and the front of the rover is 70mm closer to whatever is ahead.
# Holding "150mm short" of the node left the bumper 80mm away, which is why
# the rover kept clipping the zone.
#
# The static TF says base_link -> laser_frame is [0, 0, 0.065] - z only, no
# longitudinal offset - so base_link IS the scanner position horizontally.
# That is left alone deliberately: HOME, M1, M2 and COUNTS_PER_MM were all
# measured against this frame, and shifting it would invalidate every one of
# them. The body extent is applied explicitly here instead.
LIDAR_TO_FRONT_MM = 200.0  # OPERATOR-MEASURED 2026-09-03, was 70.0. This
                           # is a SAFETY constant, not a cosmetic one: it is
                           # how far the body sticks out past the scanner, so
                           # believing 70 when the truth is 200 means the code
                           # thinks it has 130mm MORE room than it has and
                           # will drive 130mm closer to everything than it
                           # intends. Body length is now 200 + 140 = 340mm.
LIDAR_TO_BACK_MM = 140.0
LIDAR_TO_SIDE_MM = 115.0
SPRAY_STANDOFF_MM = 170.0  # BODY front to the node when spraying
CORRIDOR_HALF_MM = 150.0  # body plus a 35mm margin each side
FRONT_STOP_MM = 300.0     # abort a straight leg if something is this close.
                          # 300 = 150mm required clearance + 142mm worst
                          # measured coast after the duty stops. At 260
                          # the body could still finish inside 150mm.
CLEAR_MARGIN_MM = 180.0   # the obstacle must be this far outside the corridor
OBSTACLE_MIN_MM = 200.0   # HARD LiDAR floor: never let a VISIBLE object
                          # closer than this to the nose. Last resort,
                          # stricter than FRONT_STOP, covers arcing/lateral.
FLOOR_HALF_MM = 190.0     # width of the floor check box (body + margin)
FLOOR_CONFIRM_SCANS = 2   # consecutive scans that must agree before the
                          # hard floor ends a leg. Runs 162 and 167 both
                          # died mid-leg on a lone return at the nose that
                          # was not there before or after. A real obstacle
                          # survives one more scan; a phantom does not.
TURN_SLOW_MM = 320.0      # inside this, shorten the bursts so the guard
                          # actually re-measures instead of arcing blind
TURN_CLOSE_NEAR_MM = 150.0  # inside this the full 0.30s cap applies -
                          # run-064 swept into an object at 180mm, so
                          # this is the range that cap was written for.
TURN_CLOSE_BURST_MAX_S = 0.70  # ceiling on the scaled proximity cap.
TURN_CLOSE_BURST_S = 0.30 # a 1.40s burst arcs ~30 deg = ~75mm of body travel;
                          # run-064 saw an object at 180mm, allowed the burst
                          # because it "was not closing", and swept into it.
NODE_GATE_DEG = 22.0      # how far the node may be off the predicted bearing
NODE_GATE_MM = 320.0      # ...and off the predicted range
NODE_POS_TOL_MM = 100.0   # a lock must resolve within this of where the node
                          # SHOULD be. run-072 accepted a 158mm-wide cluster
                          # resolving to (915,1184) - 114mm off and hard against
                          # the arena's top edge at y=1200. That is the
                          # boundary, not the node. run-068's real node resolved
                          # 25mm out, so 100mm keeps the truth and drops the
                          # near-misses.
NODE_MARGIN_MM = 40.0     # A lock must sit CLOSER TO THE NODE THAN TO THE
                          # OBSTACLE, by this margin. A fixed exclusion radius
                          # cannot work: the obstacle is only 244mm from M2, so
                          # any radius wide enough to exclude it also excludes
                          # the node, and docking never happens. Nearest-of-two
                          # has no magic number and degrades gracefully.
NODE_MAX_WIDTH_MM = 190.0 # MEASURED, not assumed. run-068 saw a 140mm-wide,
                          # 40-return cluster resolving 25mm from M2, inside
                          # the arena and 255mm clear of the obstacle - that is
                          # the node, and a 110mm cap threw the real detection
                          # away. The zone is a broad marker, not a post. What
                          # rejects run-066's 150mm wall is the ARENA-BOUNDS
                          # test (it resolved to x=1018 in a 1000mm arena),
                          # which is a fact about position, not size.
NODE_FACE_TOL_DEG = 3.0   # "perfectly facing it"
NODE_CREEP_MAX_MM = 400.0 # the dock creep is a short final move, never a leg
NODE_LOCK_TRIES = 3
# ---- closed-loop servo, driven through /cmd_vel ----------------------------
# Operator, 2026-09-02: "You're building this on a ROS stack, USE ROS."
# Twist on /cmd_vel, converted by fpms_cmd_vel_to_duty with its measured duty
# curve. Used ONLY where the job is genuinely a loop - facing a cluster and
# creeping onto it. Straight legs still go through drive(), which is accurate
# and carries every guard already learned.
#
# MEASURED on the bench 2026-09-02: a commanded 18 deg/s came out as duty 41
# and delivered 10.7 deg/s, so the shim runs about 60% of what is asked; and a
# closed loop on /odom yaw settled 0.04 deg from target, against the +-2 deg
# and three attempts the open-loop bursts needed.
SERVO_HZ = 10.0
SERVO_KP = 1.4            # deg/s of yaw per deg of bearing error
SERVO_W_MIN_DPS = 16.0    # below ~15 the duty the shim picks is under the
                          # stiction floor and the wheels never break free
SERVO_W_MAX_DPS = 45.0
SERVO_V_MM_S = 60.0       # "slowly approach" - operator, 2026-09-02
SERVO_MISS_MAX = 12       # cycles the target may be invisible before giving up
SERVO_TIMEOUT_S = 30.0
SERVO_APPROACH_TIMEOUT_S = 45.0
SERVO_SWEEP_MAX_DEG = 370.0   # a loop bound, not a policy: one full turn plus
                              # margin, so a forced-direction servo that can
                              # never see its target stops instead of spinning
OBSTACLE_XY = None        # the NEAREST obstacle, kept for the code that
                          # wants a single one (pose_from_obstacle, the
                          # find_node_cluster rejection). The full list
                          # is OBSTACLES - see find_obstacles().
TURN_FLOOR_MM = 200.0     # a turn ARCS (2*143*sin(t/2), up to 278mm), so
                          # it can sweep the body into something the
                          # forward corridor never saw. Abort a turn only
                          # if a visible object is this close AND CLOSING -
                          # refusing outright once stranded the rover,
                          # because turning is how it recovers.

TF_FRESH_S = 2.0
MIN_RETURNS = 60
POSE_MARGIN_MM = 700.0
MISSION_START_TOL_MM = 120.0  # run-118, 2026-09-03: a --run launched
                              # from 644mm off HOME turned the WRONG
                              # WAY and drove into the far corner.
                              # The operator's route is drawn FROM
                              # the start box; it only comes out
                              # looking like his sketch if the
                              # mission actually starts there.


class Route(Node):
    def __init__(self):
        super().__init__("fpms_route_mission")
        self.scan = None
        self.ticks = None
        self.ticks_t = 0.0
        self.imu_yaw = 0.0
        self._tick0 = None
        self._rate = dict(TURN_RATE_DPS)
        # THE LIDAR IS THE HEADING AUTHORITY. The gyro under-reads
        # fast rotation, so every turn compares the two and folds the
        # difference in here. here() adds it, which keeps the mission's
        # bearings honest without touching TF, which Nav2 owns.
        self.heading_bias = 0.0
        self.pos_bias = (0.0, 0.0)  # arena mm, LiDAR-anchored - see
                                    # drive()'s x-check and here() below
        self._drive_lead = DRIVE_LEAD_MM
        self._back_lead = BACK_LEAD_START_MM
        self._odo_scale = 1.0   # real mm per WHEEL mm, learned from
                                # drive()'s x-check. run-184 measured
                                # 496mm of wheel travel against 561mm by
                                # LiDAR: legs are commanded in wheel mm
                                # and plans are written in arena mm, and
                                # on this chassis they are 13% apart.
                                # 1.0 until measured, so a run whose
                                # x-check never resolves is unchanged.
        self.create_subscription(LaserScan, "/scan_lidar", self._on_scan, 5)
        # CAMERA AS CONFIRMATION, operator 2026-09-03. JSON on a
        # String: {"fresh", "age_s", "detections":[{"label",
        # "conf", "bearing_deg"}]}. Positive bearing is LEFT, the
        # same sign convention as the LiDAR.
        self._cam = None
        self.create_subscription(String, "/fpms/camera/detections",
                                 self._on_cam, 5)
        self.create_subscription(Int32MultiArray, "/wheel_ticks",
                                 self._on_ticks, 10)
        self.create_subscription(Imu, "/imu", self._on_imu, 10)
        # The board's own FUSED yaw, as an independent witness. It is
        # absolute and needs no scale, and over 138 degrees of turning
        # it tracked truth to 3.5 degrees while the stack's integrated
        # gyro was out by 112. fpms_odom_tf now steers by it, so this
        # is here to CHECK that, not to duplicate it.
        self.board_yaw = None
        self.create_subscription(Float32, "/board_yaw",
                                 self._on_board_yaw, 10)
        self.duty_pub = self.create_publisher(Int32MultiArray, "/cmd_duty", 10)
        self.vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.arm_pub = self.create_publisher(Bool, "/bridge_arm", 10)
        self.planner = ActionClient(self, ComputePathToPose,
                                    "compute_path_to_pose")
        self.tf_buf = tf2_ros.Buffer()
        self.tf_lis = tf2_ros.TransformListener(self.tf_buf, self)
        self.clear_global = self.create_client(
            ClearEntireCostmap, "/global_costmap/clear_entirely_global_costmap")
        self.clear_local = self.create_client(
            ClearEntireCostmap, "/local_costmap/clear_entirely_local_costmap")
        # The costmap is published TRANSIENT_LOCAL (latched). Subscribing with
        # the default volatile QoS silently matches nothing and the grid never
        # arrives - which would make every shortcut unverifiable.
        self.costmap = None
        self.create_subscription(
            OccupancyGrid, "/global_costmap/costmap", self._on_costmap,
            QoSProfile(depth=1,
                       reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))

    # ---- subscriptions
    def _on_scan(self, s):
        self.scan = s

    def _on_costmap(self, m):
        self.costmap = R.Grid(m.info.width, m.info.height, m.info.resolution,
                              m.info.origin.position.x,
                              m.info.origin.position.y, list(m.data))

    def grid(self, timeout=8.0):
        t0 = time.time()
        while self.costmap is None and time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
        return self.costmap

    def _on_ticks(self, m):
        self.ticks = list(m.data)
        self.ticks_t = time.time()

    def _on_board_yaw(self, m):
        self.board_yaw = float(m.data)

    def _on_imu(self, m):
        q = m.orientation
        self.imu_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                  1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def pump(self, seconds):
        t0 = time.time()
        while time.time() - t0 < seconds:
            rclpy.spin_once(self, timeout_sec=0.02)

    def fresh_scan(self, timeout=3.0):
        """A scan that ARRIVED AFTER this call. Never reuse a latched one for
        a rotation measurement - a stale scan measures a turn as zero."""
        self.scan = None
        t0 = time.time()
        while self.scan is None and time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
        return self.scan

    # ---- the io surface lidar_dock.dock() drives the rover through
    def front(self):
        s = self.scan
        if s is None:
            return None
        return lidar_dock.front_clearance_mm(
            s.ranges, s.angle_min, s.angle_increment, s.range_max)

    def travelled(self):
        if self.ticks is None:
            return 0.0
        if self._tick0 is None:
            self._tick0 = list(self.ticks)
        d = [abs(a - b) for a, b in zip(self.ticks, self._tick0)]
        return (sum(d) / float(len(d))) / COUNTS_PER_MM

    def yaw(self):
        return self.imu_yaw

    def ticks_ok(self):
        return self.ticks is not None and (time.time() - self.ticks_t) < 2.5

    def duty(self, l, r):
        m = Int32MultiArray()
        m.data = [int(round(l)), int(round(l)), int(round(r)), int(round(r))]
        self.duty_pub.publish(m)
        rclpy.spin_once(self, timeout_sec=0.01)

    def stop(self):
        for _ in range(4):
            m = Int32MultiArray()
            m.data = [0, 0, 0, 0]
            self.duty_pub.publish(m)
            rclpy.spin_once(self, timeout_sec=0.02)

    def arm(self, on):
        """Arm or disarm the duty bridge. False means it did NOT take.

        WAIT FOR A MATCHED SUBSCRIBER FIRST. Publishing into a topic nobody
        has matched yet succeeds and does nothing, which is exactly what
        run-114 did: "bridge ARMED (6/6 published)" followed by every duty
        burst delivering 0.0 degrees and the bridge journal reading
        "/cmd_duty [...] IGNORED -- bridge is DISARMED". Six messages LEAVING
        is not evidence that any ARRIVED. time.sleep does not spin the
        executor, so the old loop never even progressed discovery.
        """
        m = Bool()
        m.data = bool(on)
        t0 = time.time()
        while (self.arm_pub.get_subscription_count() < 1
               and time.time() - t0 < 8.0):
            rclpy.spin_once(self, timeout_sec=0.1)
        subs = self.arm_pub.get_subscription_count()
        if subs < 1:
            print("  CANNOT %s: nothing has subscribed to /bridge_arm after "
                  "%.1fs. fpms-stm32-bridge owns that topic and gates every "
                  "/cmd_duty on it - check the service is running."
                  % ("ARM" if on else "DISARM", time.time() - t0))
            return False
        sent = 0
        for _ in range(6):
            try:
                self.arm_pub.publish(m)
                sent += 1
            except Exception:
                pass
            rclpy.spin_once(self, timeout_sec=0.05)
            time.sleep(0.1)
        print("  bridge %s (%d/6 published, %d subscriber(s) matched)"
              % ("ARMED" if on else "DISARMED", sent, subs))
        return sent > 0

    # ---- pose
    def tf_lookup(self, parent, child, timeout=8.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            try:
                return self.tf_buf.lookup_transform(parent, child,
                                                    rclpy.time.Time())
            except Exception:
                rclpy.spin_once(self, timeout_sec=0.05)
        return None

    def here(self):
        """(arena_x, arena_y, heading_deg_in_arena) or None.

        Heading is reported in ARENA degrees, where +Y (towards M2) is 90 -
        the direction the rover faces when it is placed in the start box.
        """
        t = self.tf_lookup("map", "base_footprint", timeout=3.0)
        if t is None:
            return None
        mx = t.transform.translation.x
        my = t.transform.translation.y
        q = t.transform.rotation
        map_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        ax, ay = map_to_arena(mx, my)
        return (ax + self.pos_bias[0], ay + self.pos_bias[1],
                math.degrees(map_yaw) + 90.0 + self.heading_bias)

    # ---- planning: Nav2's A*, over a costmap that has the obstacle in it
    def _on_cam(self, m):
        try:
            self._cam = json.loads(m.data)
        except (ValueError, TypeError):
            self._cam = None

    def camera_says(self, bearing_deg, tol_deg=15.0):
        """Does the CAMERA agree something is at `bearing_deg`?

        Returns (verdict, detail). Confirmation only - it never overrides the
        LiDAR. The camera's FOV is about +-30 degrees, so an obstacle outside
        it produces no detection, and that is NOT evidence of absence. An
        empty sector from a sensor that cannot see there says nothing.
        """
        d = self._cam
        if d is None:
            return "NO DATA", "nothing on /fpms/camera/detections yet"
        if not d.get("fresh"):
            return "STALE", "camera frames are %.1fs old" % float(
                d.get("age_s", -1.0))
        if abs(R.ang_diff_deg(bearing_deg, 0.0)) > CAMERA_HFOV_DEG / 2.0:
            return "OUT OF FOV", ("%+.1f deg is outside the camera's +-%.0f "
                                  "deg field of view" % (bearing_deg,
                                                         CAMERA_HFOV_DEG / 2.0))
        dets = d.get("detections") or []
        if not dets:
            return "NOT SEEN", "camera sees nothing in its field of view"
        best, berr = None, None
        for det in dets:
            try:
                b = float(det.get("bearing_deg"))
            except (TypeError, ValueError):
                continue
            err = abs(R.ang_diff_deg(b, bearing_deg))
            if berr is None or err < berr:
                best, berr = det, err
        if best is None:
            return "NOT SEEN", "no detection carried a bearing"
        if berr <= tol_deg:
            return "CONFIRMED", ("camera sees '%s' at %+.1f deg, %.1f deg "
                                 "from the LiDAR's %+.1f"
                                 % (best.get("label", "?"),
                                    float(best["bearing_deg"]), berr,
                                    bearing_deg))
        return "DISAGREES", ("nearest camera detection '%s' is at %+.1f deg, "
                             "%.1f deg away from the LiDAR's %+.1f"
                             % (best.get("label", "?"),
                                float(best["bearing_deg"]), berr, bearing_deg))

    def clear_costmaps(self):
        for cli, name in ((self.clear_global, "global"),
                          (self.clear_local, "local")):
            if cli.wait_for_service(timeout_sec=5.0):
                fut = cli.call_async(ClearEntireCostmap.Request())
                rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
            else:
                print("  (%s costmap clear service absent)" % name)

    def plan(self, from_xy, to_xy, planner_id="ThetaStar"):
        """A* from Nav2. Returns a list of (arena_x, arena_y) or None."""
        if not self.planner.wait_for_server(timeout_sec=15.0):
            print("  ComputePathToPose action server not available")
            return None
        g = ComputePathToPose.Goal()
        now = self.get_clock().now().to_msg()
        sx, sy = arena_to_map(*from_xy)
        gx, gy = arena_to_map(*to_xy)
        g.start.header.frame_id = "map"
        g.start.header.stamp = now
        g.start.pose.position.x = float(sx)
        g.start.pose.position.y = float(sy)
        g.start.pose.orientation.w = 1.0
        g.goal.header.frame_id = "map"
        g.goal.header.stamp = now
        g.goal.pose.position.x = float(gx)
        g.goal.pose.position.y = float(gy)
        g.goal.pose.orientation.w = 1.0
        g.use_start = True
        # MUST be named. With more than one planner configured,
        # planner_server rejects an empty planner_id outright:
        # "planner  is not a valid planner". It only defaults when
        # exactly one plugin is loaded.
        g.planner_id = planner_id or "ThetaStar"
        fut = self.planner.send_goal_async(g)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=20.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            print("  plan REJECTED")
            return None
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rf, timeout_sec=25.0)
        res = rf.result()
        if res is None or res.status != GoalStatus.STATUS_SUCCEEDED:
            print("  plan FAILED (status %s)"
                  % (None if res is None else res.status))
            return None
        poses = res.result.path.poses
        if len(poses) < 2:
            print("  plan returned %d poses - unusable" % len(poses))
            return None
        # MAP metres, not arena mm: the costmap the shortcutter checks
        # against is addressed in map metres, and converting twice is how a
        # frame bug gets in.
        return [(p.pose.position.x, p.pose.position.y) for p in poses]

    # ---- TURN: timed bursts, measured stationary, always approached from below
    #
    # WHY NOT A NORMAL CLOSED LOOP. The obvious design - command the turn and
    # stop when the measured angle reaches the target - was tried and overshot
    # by 2.6x (asked 20 deg, delivered 49). Two reasons, both measured:
    #   /scan_lidar arrives at 9.4Hz via MQTT, and at duty 50 this chassis
    #   turns ~43 deg/s, so the body moves ~4.5 degrees between consecutive
    #   feedback samples before latency is even counted; and
    #   it COASTS a long way after duty goes to zero.
    # A loop that reacts to "I have arrived" therefore always arrives late.
    #
    # So each move is a burst of fixed DURATION, sized from a measured rate,
    # after which the wheels stop and the rotation is measured with the body
    # STILL. A stationary-to-stationary scan match is not smeared and is the
    # measurement that resolves to a tenth of a degree.
    #
    # Every burst aims at only TURN_APPROACH of what remains, so the sequence
    # converges from below and cannot overshoot by construction - which is the
    # operator's requirement that the second turn must not overshoot. The rate
    # model self-calibrates from each burst, so the constants below are a
    # starting point, not a claim.

    def _pick_duty(self, deg):
        """Turn rate vs duty is 6.3x NON-LINEAR on this chassis, measured:
        ~43 deg/s at duty 50, 36 at 42, 12 at 36, 7 at 30. Below ~30 it does
        not reliably break stiction at all."""
        # 42 is the CEILING, not 50. MEASURED 2026-08-26: a duty-50 burst of
        # 1.0s turned the rover 77.8 deg by LiDAR but only 68.5 deg by gyro -
        # the two witnesses, which agree to 0.05 deg at duty 42, diverged by
        # 9.2 deg. The gyro under-reads when the body turns fast. Nothing is
        # gained by the extra speed: a 77 deg turn takes about 7s either way,
        # because the approach is what costs the time, not the first burst.
        # STRONGER TURNING, operator 2026-09-03. Duty 50 only for the
        # far-from-target opening swing; every fine tier below is
        # untouched. Safer than when this was tried earlier today:
        # TURN_TRIM no longer shrinks the target, and
        # BURST_PLAUSIBLE_MULT keeps a corrupted burst out of `turned`.
        if deg >= 25.0:
            return 50
        if deg >= 12.0:
            return 42
        if deg >= 5.0:
            return 36
        return 30

    def _burst(self, duty, seconds, ccw):
        """Turn at `duty` for `seconds`, stop, then measure it standing still.

        Returns measured degrees (CCW positive), or None if the LiDAR could
        not measure it. The during-burst accumulation is kept only as a PRIOR
        for the stationary match: it is smeared and rough, but it is enough to
        stop a large turn aliasing onto the wrong shift.
        """
        s0 = self.fresh_scan()
        if s0 is None:
            return None
        inc = s0.angle_increment
        before = list(s0.ranges)
        prev = before
        acc = 0.0
        sign = 1.0 if ccw else -1.0
        # both left wheels one way, both right the other, ALL FOUR moving.
        # Never let a side reach zero: the chassis then pivots about that
        # wheel rather than about its centre, which is a much larger
        # translation than the arc it is supposed to make.
        l, r = -sign * duty, sign * duty
        t0 = time.time()
        while time.time() - t0 < seconds:
            self.duty(l, r)
            time.sleep(1.0 / TURN_HZ)
            s2 = self.scan
            if s2 is None or s2 is prev:
                continue
            d = R.rotation_between(prev, list(s2.ranges), inc, max_deg=25.0,
                                   range_max=s2.range_max)
            if d is not None:
                acc += d
                prev = list(s2.ranges)
        self.stop()
        self.pump(TURN_SETTLE_S)
        s3 = self.fresh_scan()
        if s3 is None:
            return acc
        got = R.rotation_between(before, list(s3.ranges), inc, max_deg=30.0,
                                 range_max=s3.range_max, centre_deg=acc)
        return acc if got is None else got

    def nearest_visible_mm(self):
        """Closest gap between the BODY and anything, mm, or None.

        Omnidirectional on purpose: an arcing turn moves the body sideways,
        so the forward corridor is the wrong question. Returns under the
        scanner's 170mm self-filter are DISCARDED UPSTREAM and can never
        appear here - which is exactly why every guard must trip while the
        object is still further away than that.

        This is a BODY clearance, not a scanner range: the scanner sits 70mm
        behind the front tip and 115mm from each side, so a 170mm return dead
        ahead is only 100mm of actual clearance.
        """
        s = self.scan
        if s is None:
            return None
        best = None
        for i, r in enumerate(R._clean(s.ranges, s.range_max, 0.17)):
            if r is None:
                continue
            mm = r * 1000.0
            ang = math.degrees(s.angle_min + i * s.angle_increment)
            if R._self_masked(ang, mm):
                continue
            gap = body_clearance_mm(ang, mm)
            if best is None or gap < best:
                best = gap
        return best

    def pose_from_obstacle(self):
        """Arena (x, y) derived from the obstacle sighting, or None.

        ONE known landmark, not the whole room. OBSTACLE_XY is measured at
        pre-flight with the rover verified in the start box, so it is a real
        fiducial - and ranging on a single hard cluster is the thing the
        scanner is actually good at. This is the correction that room
        scan-matching could not give without inventing 800mm of error
        (see up-odom in bringup.sh).

        Gated hard: the answer must land inside the arena and must not
        disagree with odometry by more than OBSTACLE_FIX_MAX_MM, or the
        cluster was something else and the fix is discarded.
        """
        if OBSTACLE_XY is None:
            return None
        p = self.here()
        if p is None:
            return None
        s = self.fresh_scan(timeout=2.0) or self.scan
        if s is None:
            return None
        ob = R.obstacle_bearing_mm(s.ranges, s.angle_min, s.angle_increment,
                                   s.range_max)
        if ob is None:
            return None
        b, r, _n = ob
        th = math.radians(p[2] + b)
        fx = OBSTACLE_XY[0] - r * math.cos(th)
        fy = OBSTACLE_XY[1] - r * math.sin(th)
        if not (-200.0 <= fx <= ARENA_W + 200.0
                and -200.0 <= fy <= ARENA_H + 200.0):
            print("  obstacle fix (%.0f, %.0f) is off the floor - ignoring"
                  % (fx, fy))
            return None
        gap = math.hypot(fx - p[0], fy - p[1])
        if gap > OBSTACLE_FIX_MAX_MM:
            print("  obstacle fix (%.0f, %.0f) disagrees with odom by %.0fmm "
                  "- too far to trust, ignoring" % (fx, fy, gap))
            return None
        return (fx, fy, gap)

    def cmd_vel(self, v_mm_s, w_deg_s):
        """One Twist on /cmd_vel. mm/s and deg/s in, SI out."""
        t = Twist()
        t.linear.x = float(v_mm_s) / 1000.0
        t.angular.z = math.radians(float(w_deg_s))
        self.vel_pub.publish(t)
        rclpy.spin_once(self, timeout_sec=0.01)

    def halt(self):
        """Stop on BOTH channels. The shim holds the last cmd_vel for up to
        MAX_PERIOD_MS before its watchdog fires, and the bridge obeys duty."""
        self.cmd_vel(0.0, 0.0)
        self.stop()

    def servo_face(self, measure, label, tol_deg, sense=0,
                   timeout_s=SERVO_TIMEOUT_S):
        """Turn until measure() reads 0 degrees. Closed loop at SERVO_HZ.

        `measure` returns the bearing of the thing to face, or None if it is
        not visible this cycle. `sense` forces the direction: -1 clockwise
        only, +1 counter-clockwise only, 0 take the short way.

        Forcing a direction is safe because the loop stops on what it SEES:
        a clockwise sweep carries the target's bearing up through +180, round
        to -180 and back to zero.
        """
        way = {0: "shortest way", -1: "clockwise only",
               1: "counter-clockwise only"}[sense]
        print("    servo: turning until %s is 0 deg ahead (tol %.1f, %s)"
              % (label, tol_deg, way))
        t0 = time.time()
        misses = 0
        swept = 0.0
        last = None
        while time.time() - t0 < timeout_s:
            b = measure()
            if b is None:
                misses += 1
                self.cmd_vel(0.0, 0.0)
                if misses > SERVO_MISS_MAX:
                    self.halt()
                    print("    servo LOST %s for %d cycles - stopping"
                          % (label, misses))
                    return False
                time.sleep(1.0 / SERVO_HZ)
                continue
            misses = 0
            last = b
            if abs(b) <= tol_deg:
                self.halt()
                print("    servo: %s is %+.1f deg ahead - facing it"
                      % (label, b))
                return True
            # THE GUARD STAYS. A turn arcs the body, so it can sweep into
            # something the forward corridor never saw - the lesson of run-064.
            nv = self.nearest_visible_mm()
            if nv is not None and nv <= TURN_BODY_MIN_MM:
                self.halt()
                print("    servo ABORT: only %.0fmm of BODY clearance left "
                      "(floor %.0f)" % (nv, TURN_BODY_MIN_MM))
                return False
            d = float(sense) if sense else (1.0 if b > 0.0 else -1.0)
            w = min(SERVO_W_MAX_DPS, max(SERVO_W_MIN_DPS, abs(b) * SERVO_KP))
            self.cmd_vel(0.0, d * w)
            time.sleep(1.0 / SERVO_HZ)
            swept += w / SERVO_HZ
            if swept > SERVO_SWEEP_MAX_DEG:
                self.halt()
                print("    servo: swept %.0f deg without facing %s - stopping"
                      % (swept, label))
                return False
        self.halt()
        print("    servo TIMEOUT after %.0fs facing %s (last %s)"
              % (timeout_s, label,
                 "%+.1f deg" % last if last is not None else "never seen"))
        return False

    def servo_approach(self, measure, label, standoff_mm,
                       timeout_s=SERVO_APPROACH_TIMEOUT_S):
        """Creep in until the BODY FRONT is standoff_mm short of the cluster.

        measure() returns (bearing_deg, range_mm) or None. The scanner sits
        LIDAR_TO_FRONT_MM behind the front tip, so it must still read
        standoff + LIDAR_TO_FRONT_MM. Re-measured every cycle, so the coast
        costs a few mm rather than the whole standoff.
        """
        want = standoff_mm + LIDAR_TO_FRONT_MM
        print("    creeping in slowly: stop when the BODY is %.0fmm from %s "
              "(scanner reads %.0fmm)" % (standoff_mm, label, want))
        t0 = time.time()
        misses = 0
        while time.time() - t0 < timeout_s:
            m = measure()
            if m is None:
                misses += 1
                self.cmd_vel(0.0, 0.0)
                if misses > SERVO_MISS_MAX:
                    self.halt()
                    print("    approach LOST %s for %d cycles - stopping "
                          "where it is" % (label, misses))
                    return False
                time.sleep(1.0 / SERVO_HZ)
                continue
            misses = 0
            b, rng = m
            if rng <= want:
                self.halt()
                print("    DOCKED: scanner %.0fmm, BODY %.0fmm from %s, "
                      "facing %+.1f deg"
                      % (rng, rng - LIDAR_TO_FRONT_MM, label, b))
                return True
            w = max(-SERVO_W_MAX_DPS, min(SERVO_W_MAX_DPS, b * SERVO_KP))
            self.cmd_vel(SERVO_V_MM_S, w)
            time.sleep(1.0 / SERVO_HZ)
        self.halt()
        print("    approach TIMEOUT on %s" % label)
        return False

    def find_node_cluster(self, target, label, verbose=False):
        """The node on the LiDAR, or None. (bearing, range, width, n, cx, cy).

        Every rejection dock_on_node used to make lives HERE, so the servo
        loops re-apply them on EVERY cycle and cannot walk off the node onto
        the obstacle between measurements.
        """
        pose = self.here()
        if pose is None:
            return None
        s = self.fresh_scan()
        if s is None:
            return None
        dx, dy = target[0] - pose[0], target[1] - pose[1]
        rng_pred = math.hypot(dx, dy)
        brg_pred = R.ang_diff_deg(math.degrees(math.atan2(dy, dx)), pose[2])
        cands = []
        for run_ in lake.clusters(list(s.ranges), s.angle_min,
                                  s.angle_increment, s.range_max):
            b_, r_, w_, n_ = lake.describe(run_)
            if n_ < lake.MIN_RETURNS or n_ > lake.MAX_RETURNS:
                continue
            if not (lake.MARKER_MIN_MM <= w_ <= NODE_MAX_WIDTH_MM):
                continue
            if abs(R.ang_diff_deg(b_, brg_pred)) > NODE_GATE_DEG:
                continue
            if abs(r_ - rng_pred) > NODE_GATE_MM:
                continue
            th_ = math.radians(pose[2] + b_)
            px = pose[0] + r_ * math.cos(th_)
            py = pose[1] + r_ * math.sin(th_)
            cands.append((math.hypot(px - target[0], py - target[1]),
                          b_, r_, w_, n_, px, py))
        if not cands:
            if verbose:
                print("    NO LOCK: nothing node-shaped near the prediction "
                      "(%.0fmm at %+.1f deg)." % (rng_pred, brg_pred))
            return None
        cands.sort()
        if verbose and len(cands) > 1:
            print("    %d candidates; taking the one nearest %s (%.0fmm) "
                  "over the next (%.0fmm)"
                  % (len(cands), label, cands[0][0], cands[1][0]))
        derr, brg, rng, width, n, cx, cy = cands[0]
        if verbose:
            print("    candidate: %+.1f deg, %.0fmm, %.0fmm wide, %d returns "
                  "-> arena (%.0f, %.0f), %.0fmm from %s"
                  % (brg, rng, width, n, cx, cy, derr, label))
        if not (OBJ_X_MIN <= cx <= OBJ_X_MAX
                and OBJ_Y_MIN <= cy <= OBJ_Y_MAX):
            if verbose:
                print("    REFUSING: resolves to arena (%.0f, %.0f), outside "
                      "even the object bounds (%.0f..%.0f, %.0f..%.0f) - it "
                      "cannot be the node"
                      % (cx, cy, OBJ_X_MIN, OBJ_X_MAX, OBJ_Y_MIN, OBJ_Y_MAX))
            return None
        if OBSTACLE_XY is not None:
            dob = math.hypot(cx - OBSTACLE_XY[0], cy - OBSTACLE_XY[1])
            if derr + NODE_MARGIN_MM >= dob:
                if verbose:
                    print("    REFUSING: %.0fmm from %s but %.0fmm from the "
                          "OBSTACLE at arena (%.0f, %.0f) - that is the "
                          "obstacle, not %s"
                          % (derr, label, dob, OBSTACLE_XY[0],
                             OBSTACLE_XY[1], label))
                return None
        if derr > NODE_POS_TOL_MM:
            if verbose:
                print("    REFUSING: resolves %.0fmm from where %s should be "
                      "(tolerance %.0f)" % (derr, label, NODE_POS_TOL_MM))
            return None
        return (brg, rng, width, n, cx, cy)

    def dock_on_node(self, target, label, standoff_mm):
        """TRUE DOCK: lock the node on the LiDAR, face it exactly, creep in.

        Returns True only if it docked on a REAL lock. False means "I could
        not prove I was looking at the node", and the caller keeps the
        positional standoff it already has - which is the honest fallback,
        because homing on the wrong cluster is how lidar_dock drove into the
        obstacle twice.

        The obstacle is rejected TWICE over: a lock must resolve within
        NODE_POS_TOL_MM of where the node should be (the obstacle sits 244mm
        from M2, so that alone excludes it), and it must not be within
        NODE_VS_OBSTACLE_MM of the obstacle actually measured at pre-flight.
        """
        # CLOSED LOOP. Operator, 2026-09-02: "make it lock on, and turn until
        # the zone cluster is 0 degrees in front of it, then slowly approach
        # and stop 300mm before cluster."
        #
        # The old version computed one turn from one scan and fired timed duty
        # bursts at it. Worse, an empty scan returned False immediately, so
        # NODE_LOCK_TRIES was dead code: run-091 printed one NO LOCK and gave
        # up without ever re-scanning.
        for attempt in range(1, NODE_LOCK_TRIES + 1):
            got = self.find_node_cluster(target, label, verbose=True)
            if got is None:
                if attempt < NODE_LOCK_TRIES:
                    print("    no lock on try %d of %d - re-scanning"
                          % (attempt, NODE_LOCK_TRIES))
                    self.pump(0.6)
                    continue
                return False
            brg, rng, width, n, cx, cy = got
            print("    LOCKED on %s: %+.1f deg, scanner %.0fmm, body %.0fmm "
                  "off, resolves to arena (%.0f, %.0f)"
                  % (label, brg, rng, rng - LIDAR_TO_FRONT_MM, cx, cy))

            def _bearing():
                g = self.find_node_cluster(target, label)
                return None if g is None else g[0]

            def _bearing_range():
                g = self.find_node_cluster(target, label)
                return None if g is None else (g[0], g[1])

            if not self.servo_face(_bearing, label, NODE_FACE_TOL_DEG):
                if attempt < NODE_LOCK_TRIES:
                    print("    could not face it on try %d - trying again"
                          % attempt)
                    continue
                return False
            return self.servo_approach(_bearing_range, label, standoff_mm)
        return False

    def turn_to(self, target_bearing_deg, label="", tol=None):
        """Turn to an ARENA bearing. Returns (ok, achieved_bearing_deg)."""
        tol = TURN_TOL_DEG if tol is None else tol
        pose = self.here()
        if pose is None:
            print("  turn: no pose")
            return False, None
        want = R.ang_diff_deg(target_bearing_deg, pose[2]) * TURN_TRIM
        print("  %s: heading %+.1f -> %+.1f  (turn %+.1f deg, trimmed x%.2f)"
              % (label or "turn", pose[2], target_bearing_deg, want,
                 TURN_TRIM))
        if abs(want) < tol:
            print("    already within %.1f deg, not turning" % tol)
            return True, pose[2]

        turned = 0.0
        duty_floor = 0
        dead = 0
        prev_nv = None
        budget = TURN_MAX_TRIES
        near0 = self.nearest_visible_mm()
        if near0 is not None and near0 <= TURN_FLOOR_MM:
            print("    note: turning with an object %.0fmm away" % near0)
        for k in range(TURN_MAX_TRIES_CLOSE):
            if k >= budget:
                print("    out of turn budget after %d bursts" % k)
                break
            rem = R.ang_diff_deg(want, turned)
            if abs(rem) < tol:
                break
            # PROXIMITY GUARD. Abort only on something close AND closing:
            # a rover that is already near an object must still be able to
            # turn AWAY from it.
            nv = self.nearest_visible_mm()
            close = nv is not None and nv <= TURN_SLOW_MM
            if nv is not None and nv <= TURN_FLOOR_MM:
                # DO NOT refuse outright. The rover finishes every dock
                # standoff_mm from the node, so it is ALWAYS inside the floor
                # when it must turn to start the retrace - a blanket abort
                # makes the return impossible by construction, which is what
                # killed run-065's retrace twice. Bursts here are already
                # capped to 0.30s (~6 deg, ~15mm of arc), so "is it closing"
                # is now a meaningful question, which it was not at 1.40s.
                # THE SAME LESSON, ONE LEVEL DOWN. An unconditional abort
                # below TURN_HARD_FLOOR_MM read well but was fatal: the rover
                # docks ZONE_STANDOFF_MM from the node and its nearest return
                # is then ~170mm, so run-068 aborted every single turn after
                # arriving - the retrace, the replan and the recovery - and
                # finished 903mm from HOME. It is the third time a blanket
                # refusal has made the return impossible by construction.
                # Closing is the only test that distinguishes "parked next to
                # the node" from "arcing into it", and at 0.30s bursts it is
                # a fair test.
                if nv <= TURN_BODY_MIN_MM:
                    self.stop()
                    print("    ABORT: only %.0fmm of BODY clearance left "
                          "(floor %.0f) - stopping before contact"
                          % (nv, TURN_BODY_MIN_MM))
                    h = self.here()
                    return False, (h[2] if h else None)
                print("    %.0fmm of body clearance - turning in short bursts"
                      % nv)
            elif close:
                print("    close: object %.0fmm away - short bursts" % nv)
            prev_nv = nv
            if nv is not None and (near0 is None or nv < near0):
                near0 = nv
            aim = abs(rem) * TURN_APPROACH
            duty = max(self._pick_duty(aim), duty_floor)
            rate = self._rate.get(duty, 20.0)
            secs = max(TURN_MIN_BURST_S, min(TURN_MAX_BURST_S, aim / rate))
            # A BURST MAY NEVER DELIVER MORE THAN IS LEFT TO TURN.
            # secs is sized off the LEARNED self._rate, and
            # RATE_LEARN_MIN_FRAC (0.15, widened for the weak battery)
            # lets that rate sit as low as 11.7 deg/s at duty 50 while
            # the floor actually delivers 77.8. Sizing off 11.7 pins
            # secs at the 1.4s clamp and turns ~109 deg where 60 were
            # wanted. TURN_APPROACH = 0.6 is only 'cannot overshoot by
            # construction' if `rate` is right - an open-loop
            # assumption inside a closed loop - and
            # BURST_PLAUSIBLE_MULT bounds at 272 deg, so it does not
            # catch this. Cap by whichever witness claims the FASTEST
            # rate, so a wrong learned rate can no longer overshoot.
            # TURN_MIN_BURST_S still wins: a burst too short to break
            # stiction turns nothing and would stall the loop.
            _fastest = max(rate, TURN_RATE_DPS.get(duty, rate))
            # NOT WHILE THE WHEELS ARE STALLED. This cap exists so a
            # wrong learned rate cannot overshoot, and a stalled rover
            # cannot overshoot anything. run-169: with 11.8 deg left it
            # prescribed 11.8/77.8 = 0.15s at duty 50, and a pulse that
            # short cannot break stiction on an 11.0V pack - so it kept
            # ordering bursts too short to move the wheels exactly when
            # they had stopped moving. `dead` resets on any good burst.
            if _fastest > 0.0 and not dead:
                secs = max(TURN_MIN_BURST_S,
                           min(secs, abs(rem) / _fastest))
            elif dead:
                # LENGTHEN it, do not merely leave it alone. aim/rate had
                # already collapsed run-173's recovery burst to 0.14s at
                # duty 50 before the cap was ever consulted.
                _kick = min(TURN_MAX_BURST_S, TURN_STICTION_BURST_S)
                if secs < _kick:
                    print("    last burst did not move the wheels - "
                          "%.2fs -> %.2fs to break stiction"
                          % (secs, _kick))
                    secs = _kick
                else:
                    print("    last burst did not move the wheels - "
                          "keeping the full %.2fs" % secs)
            if close:
                # SCALE THE PROXIMITY CAP WITH ACTUAL CLEARANCE. A
                # flat 0.30s applied to anything inside TURN_SLOW_MM
                # (320mm): run-145's Turn 2 sat at 255-211mm the whole
                # way and took 19 bursts for 73 deg. Full 0.30s is
                # kept inside TURN_CLOSE_NEAR_MM, the range run-064
                # actually swept into something at; beyond that it
                # opens out linearly.
                _cap = TURN_CLOSE_BURST_S
                if nv is not None and nv > TURN_CLOSE_NEAR_MM:
                    _cap = min(TURN_CLOSE_BURST_MAX_S,
                               TURN_CLOSE_BURST_S
                               * (nv / TURN_CLOSE_NEAR_MM))
                secs = min(secs, _cap)
                # buy back the try this shortening cost, so proximity slows
                # the turn down without making it impossible
                budget = min(TURN_MAX_TRIES_CLOSE, budget + 1)
            got = self._burst(duty, secs, rem > 0)
            if got is None:
                self.stop()
                print("    ABORT: the LiDAR could not measure the turn")
                return False, None
            # PLAUSIBILITY BOUND ON THE RAW BURST, not just the rate
            # learned from it. run-136: a burst commanded POSITIVE
            # measured -13.02 deg near the obstacle - a corrupted scan
            # match, not real motion - and it went straight into
            # `turned` uncontested, which is the number that actually
            # decides when this loop stops (the rate bound below only
            # protects self._rate). Discarded and re-scanned instead.
            _static_rate = TURN_RATE_DPS.get(duty, rate)
            _max_plausible = _static_rate * secs * BURST_PLAUSIBLE_MULT
            if abs(got) > _max_plausible:
                print("    IGNORING a %+.2f deg burst measurement "
                      "(max plausible %.1f for duty %d over %.2fs) - "
                      "a corrupted match, not real motion; re-scanning"
                      % (got, _max_plausible, duty, secs))
                continue
            turned += got
            # self-calibrate: what this duty actually delivers per second,
            # coast included, on this floor, today. BOUNDED against the
            # STATIC calibration - run-128, 2026-09-03: nothing stopped
            # one corrupted measurement (near-obstacle scans, exactly like
            # the 0mm-clearance abort one leg earlier) from dragging this
            # table down to a quarter of the true rate, and every later
            # turn in that run inherited the corruption - a 20.7 deg ask
            # overshot to 28.84 deg on a single burst as a result. The
            # bound is against TURN_RATE_DPS, not the current (possibly
            # already drifted) self._rate, or it could walk away from the
            # truth one bad update at a time exactly like this one did.
            if abs(got) > 1.0:
                meas = abs(got) / secs
                _base = TURN_RATE_DPS.get(duty, rate)
                if not (RATE_LEARN_MIN_FRAC * _base
                        <= meas <= RATE_LEARN_MAX_FRAC * _base):
                    print("    IGNORING a %.1f deg/s rate measurement "
                          "(plausible band %.1f-%.1f for duty %d) - "
                          "likely a corrupted match, not the real rate"
                          % (meas, RATE_LEARN_MIN_FRAC * _base,
                             RATE_LEARN_MAX_FRAC * _base, duty))
                else:
                    self._rate[duty] = 0.5 * rate + 0.5 * meas
            print("    burst %d: duty %d for %.2fs -> %+6.2f deg  "
                  "(wanted %+.1f, %+.1f still to go)"
                  % (k + 1, duty, secs, got, rem,
                     R.ang_diff_deg(want, turned)))
            # ESCALATE. _pick_duty's ceiling is 42, so the old test
            # (duty >= 50) could NEVER be true and a stuck turn burned all
            # TURN_MAX_TRIES bursts at a duty that was not moving the wheels.
            # 42 is the real ceiling: duty 50 makes the gyro under-read by
            # 9 deg, which is why it is not used.
            if abs(got) < 1.0:
                dead += 1
                # THE FLOOR MAY REACH 50. The old 42 ceiling was set
                # because duty 50 made the GYRO under-read by 9 deg;
                # _burst() measures by LiDAR now, the slip check is
                # capped at SLIP_MAX_DEG, and _pick_duty already
                # commands 50 for large angles. Operator 2026-09-04:
                # "MAKE TURNING MUCH STRONGER".
                if duty_floor < 50:
                    duty_floor = (36 if duty_floor < 36 else
                                  42 if duty_floor < 42 else 50)
                    print("    burst delivered %+.2f deg - raising duty floor "
                          "to %d" % (got, duty_floor))
                elif dead >= 3:
                    print("    the wheels are not breaking free at duty 42 "
                          "after %d dead bursts." % dead)
                    print("    LIKELIEST CAUSE: the bridge is DISARMED - it "
                          "accepts /cmd_duty and discards it, which looks "
                          "exactly like this. Check ARM before blaming "
                          "friction or the battery.")
                    break
            else:
                dead = 0

        # Fold the gyro/LiDAR disagreement into the heading bias. `turned` is
        # the LiDAR's total for this turn and is the number to believe; the
        # odometry's own delta over the same interval is the one that drifts.
        raw2 = self.here()
        if raw2 is not None:
            odom_delta = R.ang_diff_deg(raw2[2], pose[2])
            slip = R.ang_diff_deg(turned, odom_delta)
            if abs(slip) > SLIP_MAX_DEG:
                # Not slip. A gyro cannot move this far in one turn, so the
                # LiDAR rotation match is the thing that is wrong. Discard it.
                print("    IGNORING a %+.2f deg gyro/LiDAR disagreement over "
                      "one turn (cap %.0f). That is not slip, it is a bad "
                      "rotation match; heading bias stays %+.2f."
                      % (slip, SLIP_MAX_DEG, self.heading_bias))
            elif abs(slip) > 0.5:
                self.heading_bias += slip
                if abs(self.heading_bias) > HEADING_BIAS_MAX_DEG:
                    clamped = math.copysign(HEADING_BIAS_MAX_DEG,
                                            self.heading_bias)
                    print("    heading bias SATURATED at %+.2f deg (would be "
                          "%+.2f). Something is wrong with the heading "
                          "reference - do not trust this run's geometry."
                          % (clamped, self.heading_bias))
                    self.heading_bias = clamped
                print("    heading bias %+.2f deg (gyro slipped %+.2f during "
                      "this turn; LiDAR is the authority)"
                      % (self.heading_bias, slip))

        err = R.ang_diff_deg(want, turned)
        ok = abs(err) < tol
        pose2 = self.here()
        print("    turn %s: %+.1f deg delivered, %+.1f deg error, "
              "heading now %+.1f"
              % ("OK" if ok else "OUT OF TOLERANCE", turned, err,
                 pose2[2] if pose2 else float("nan")))
        return ok, (pose2[2] if pose2 else None)

    # ---- DRIVE: straight, corridor-monitored
    def drive(self, distance_mm, label="", stop_when_clear_of=None,
              clear_to=None, max_mm=None, min_lead=None):
        """Drive straight. Returns (ok, travelled_mm, reason).

        stop_when_clear_of: if given, an (bearing_deg, range_mm) obstacle in
        the ARENA frame that this leg exists to get past. The leg will not
        finish early, but it WILL extend past distance_mm (up to 1.5x) if the
        obstacle is still inside the corridor - which is the operator's
        "move forward until CLEAR of obstacle".
        """
        # ASK THE WHEELS FOR THE DISTANCE THAT ACTUALLY GETS TRAVELLED.
        # The caller's request is in ARENA mm; everything below counts
        # WHEEL mm. Converting here is what makes a 460mm plan travel
        # 460mm instead of 561mm. max_mm goes through too, so the arena
        # guard and the hunt ceiling stay in the same unit as the loop
        # that tests them; `lead` is already learned in wheel mm.
        if self._odo_scale > 0.0 and abs(self._odo_scale - 1.0) > 0.01:
            _want = distance_mm
            distance_mm = distance_mm / self._odo_scale
            if max_mm is not None:
                max_mm = max_mm / self._odo_scale
            print("    odometry scale %.3f (real mm per wheel mm): "
                  "asking the wheels for %.0fmm to travel %.0fmm"
                  % (self._odo_scale, distance_mm, _want))
        print("  %s: drive %.0fmm" % (label or "move", distance_mm))
        self._tick0 = None
        self.pump(0.4)
        self.travelled()
        yaw0 = self.yaw()
        t0 = time.time()
        dt = 1.0 / DRIVE_HZ
        # CUT EARLY. The body carries on after the duty stops; how far is
        # measured from the previous drive rather than assumed.
        lead = self._drive_lead
        if min_lead is not None and min_lead > lead:
            print("    using the approach lead %.0fmm (learned %.0fmm) so the "
                  "coast cannot carry us into the node" % (min_lead, lead))
            lead = min_lead
        cut = max(40.0, distance_mm - lead)
        limit_s = max(8.0, distance_mm / 90.0 + 6.0)
        # How far past the estimate the leg may run while hunting for clearance.
        # 1.5x was not enough to get past a real obstacle; 2.0x is, and the
        # arena clamp still stops it leaving the floor.
        hard_max = distance_mm * 2.0 if stop_when_clear_of else distance_mm
        # The clearance hunt may extend the leg, but not off the floor. The
        # caller passes how far the arena allows on this bearing; without it
        # a leg could run to twice its planned length straight out of bounds,
        # which is how run-054 ended a leg at y=1200 and docked 159mm out.
        if max_mm is not None:
            hard_max = min(hard_max, max(distance_mm, max_mm))
        ob0 = None
        if self.scan is not None:
            ob0 = R.obstacle_bearing_mm(
                self.scan.ranges, self.scan.angle_min,
                self.scan.angle_increment, self.scan.range_max)
        # ARENA GUARD ON DELIVERED TRAVEL. run-113 asked for 1020mm
        # and delivered 1122mm - "cut at 876, carried 246" against a
        # 144mm lead estimate - which put the rover at y=1262, off
        # the 1200mm floor entirely, where Nav2 had no costmap under
        # it and it could neither turn nor reverse out.
        #
        # max_mm already bounds the LOOP, but the overshoot is COAST
        # after the duty stops, so the cut has to come earlier rather
        # than the stop later. The zones sit OUTSIDE the arena now,
        # so every approach is aimed past the boundary and only the
        # standoff keeps the rover on the floor.
        _p0 = self.here()
        if _p0 is not None:
            _room = clamp_to_arena(_p0, _p0[2],
                                   max(hard_max, distance_mm))
            _acut = max(40.0, _room - lead)
            if _acut < cut:
                print("    arena guard: %.0fmm of floor left on this "
                      "heading, so cutting at %.0fmm not %.0fmm - the "
                      "body coasts about %.0fmm after the cut"
                      % (_room, _acut, cut, lead))
                cut = _acut
            if _room < hard_max:
                hard_max = max(_room, 40.0)
        reason, ok = "arrived", True
        _floor_hits = 0   # DISTINCT scans agreeing something is inside
                          # the floor - see FLOOR_CONFIRM_SCANS
        _floor_stamp = None  # header stamp of the last counted scan.
                          # self.duty() spins the executor every
                          # iteration, so this loop turns much faster
                          # than the ~10Hz LiDAR and would otherwise
                          # count one physical scan twice.
        hunted = False          # did the clearance hunt extend this leg?
        last_dm, last_t = 0.0, t0

        while True:
            dm = self.travelled()
            s = self.scan
            front = None
            if s is not None:
                front = R.corridor_clear_mm(
                    s.ranges, s.angle_min, s.angle_increment, s.range_max,
                    0.0, CORRIDOR_HALF_MM, 1200.0)

            # HARD SAFETY FLOOR. Anything the LiDAR can see must never
            # enter a 150mm bubble around the nose. Wider box than the drive
            # corridor so a thing just off the nose still halts us, and a
            # closer trip range than FRONT_STOP so this is a genuine last
            # resort rather than the planner. The zone NODE is invisible to
            # the scanner (it sits below the beam), so its 15cm is positional
            # (ZONE_STANDOFF_MM), not here.
            if s is not None:
                near = R.corridor_clear_mm(
                    s.ranges, s.angle_min, s.angle_increment, s.range_max,
                    0.0, FLOOR_HALF_MM, 700.0)
                if near is not None and near <= OBSTACLE_MIN_MM:
                    # TWICE, NOT ONCE. A single scan is one sample of
                    # one sector; runs 162 and 167 both died mid-leg on
                    # a lone return at the nose (217mm and 203mm) that
                    # a 25-scan sweep straight afterwards could not
                    # find. A real obstacle is still there on the next
                    # scan; this costs ~20mm of a 200mm margin.
                    _st = (s.header.stamp.sec, s.header.stamp.nanosec)
                    if _st != _floor_stamp:
                        _floor_stamp = _st
                        _floor_hits += 1
                        if _floor_hits < FLOOR_CONFIRM_SCANS:
                            print("    floor saw something at %.0fmm "
                                  "ahead - waiting for another scan to "
                                  "confirm before ending the leg"
                                  % near)
                    if _floor_hits >= FLOOR_CONFIRM_SCANS:
                        reason, ok = ("SAFETY FLOOR: object %.0fmm ahead "
                                      "(min %.0f, seen %d scans running)"
                                      % (near, OBSTACLE_MIN_MM,
                                         _floor_hits)), False
                        break
                else:
                    _floor_hits = 0
                    _floor_stamp = None
            if front is not None and front <= FRONT_STOP_MM:
                reason, ok = "obstacle at %.0fmm" % front, False
                break
            if dm >= cut:
                if not stop_when_clear_of:
                    break
                # HAVE WE PASSED IT? Ask along the line to the TARGET, not
                # along the nose - the leg exists to move sideways off that
                # line. The target's bearing in the rover frame is recomputed
                # from distance travelled: exact for a straight leg at held
                # heading, and free, where a TF lookup would cost seconds.
                done = False
                if clear_to is not None and s is not None:
                    b0, r0 = clear_to
                    fwd = r0 * math.cos(math.radians(b0)) - dm
                    side = r0 * math.sin(math.radians(b0))
                    btgt = math.degrees(math.atan2(side, fwd))
                    rtgt = math.hypot(fwd, side)
                    room = R.corridor_clear_mm(
                        s.ranges, s.angle_min, s.angle_increment,
                        s.range_max, btgt, CORRIDOR_HALF_MM,
                        min(2500.0, rtgt + CLEAR_MARGIN_MM))
                    # Clear means: nothing in the corridor between here and
                    # the target. Same units, same line.
                    done = (room is None or room >= rtgt)
                    if done:
                        print("      line to the target is clear at %.0fmm "
                              "(bearing %+.1f) - detour done" % (dm, btgt))
                else:
                    done = (front is None or front > distance_mm)
                if done:
                    break
                # Past `cut` and still hunting: everything from here on is
                # DELIBERATE extra travel, not the body coasting.
                hunted = True
                if dm >= hard_max:
                    reason, ok = "still not clear after %.0fmm" % dm, False
                    break
            if not self.ticks_ok():
                reason, ok = "wheel ticks stale", False
                break
            now = time.time()
            if dm - last_dm > 8.0:
                last_dm, last_t = dm, now
            elif now - last_t > 3.0:
                reason, ok = "stalled at %.0fmm" % dm, False
                break
            if now - t0 > limit_s:
                reason, ok = "timeout at %.0fmm" % dm, False
                break

            e = R.ang_norm(self.yaw() - yaw0)
            c = max(-DRIVE_CORR_MAX, min(DRIVE_CORR_MAX, e * DRIVE_KPH))
            self.duty(DRIVE_DUTY - c, DRIVE_DUTY + c)
            time.sleep(dt)

        self.stop()
        self.pump(0.35)
        dm = self.travelled()
        # LEARN COAST ONLY FROM A LEG THAT WAS NOT EXTENDED. On a hunted
        # leg `dm - cut` is hunt distance plus coast; run-063 logged 425mm of
        # it as "carried". Feeding that to the lead makes every LATER leg cut
        # short, so one long detour quietly ruins the rest of the run.
        if ok and reason == "arrived" and not hunted:
            over = dm - cut
            if 0.0 <= over <= DRIVE_LEAD_MAX_MM:
                self._drive_lead = min(DRIVE_LEAD_MAX_MM,
                                       0.5 * self._drive_lead + 0.5 * over)
        print("    %s %.0fmm of %.0fmm asked (cut at %.0f, %s %.0f; "
              "lead now %.0f) (%s)"
              % ("moved" if ok else "STOPPED after", dm, distance_mm, cut,
                 "hunted+carried" if hunted else "carried",
                 dm - cut, self._drive_lead, reason))
        # LiDAR CROSS-CHECK. Logs only; nothing downstream reads this.
        if ob0 is not None and dm > 60.0:
            s2 = self.fresh_scan(timeout=2.0) or self.scan
            ob1 = None
            if s2 is not None:
                ob1 = R.obstacle_bearing_mm(
                    s2.ranges, s2.angle_min, s2.angle_increment, s2.range_max)
            if ob1 is None:
                print("    x-check: obstacle not visible after the leg")
            else:
                dl, why = lidar_travel_mm(ob0[0], ob0[1], ob1[0], ob1[1], dm)
                if dl is None:
                    print("    x-check: %s" % why)
                else:
                    print("    x-check: wheels %.0fmm, LiDAR %.0fmm, "
                          "disagreement %+.0fmm (%+.0f%%)  [obstacle "
                          "%.0fmm@%+.0f -> %.0fmm@%+.0f]"
                          % (dm, dl, dl - dm, 100.0 * (dl - dm) / max(1.0, dm),
                             ob0[1], ob0[0], ob1[1], ob1[0]))
                    # FOLD IT IN. Operator 2026-09-03: "odometry should
                    # match going to zone, and coming back home." This
                    # used to be logged only; wheel-only drift then
                    # accumulated silently and the return trip was never
                    # grounded in the same reference as the outbound one.
                    # Same discipline as heading_bias: bounded and
                    # LiDAR-anchored, or discarded as a bad match.
                    _slip = dl - dm
                    if abs(_slip) > POS_SLIP_MAX_MM:
                        print("    IGNORING a %+.0fmm wheel/LiDAR gap "
                              "(cap %.0f) - too large to be genuine "
                              "drift, likely a different object"
                              % (_slip, POS_SLIP_MAX_MM))
                    else:
                        _p = self.here()
                        if _p is not None:
                            _h = math.radians(_p[2])
                            _nx = self.pos_bias[0] + _slip * math.cos(_h)
                            _ny = self.pos_bias[1] + _slip * math.sin(_h)
                            _mag = math.hypot(_nx, _ny)
                            if _mag > POS_BIAS_MAX_MM:
                                _k = POS_BIAS_MAX_MM / _mag
                                _nx *= _k
                                _ny *= _k
                            self.pos_bias = (_nx, _ny)
                            print("    position bias now (%+.0f, %+.0f)mm "
                                  "- LiDAR is the authority"
                                  % (_nx, _ny))
                        # AND LEARN THE SCALE, so the NEXT leg is asked
                        # for the right number rather than corrected
                        # after the fact. Bounded and smoothed for the
                        # same reason as every other learned value here:
                        # a ratio outside ODO_SCALE_MIN/MAX is a bad
                        # obstacle match, not drift.
                        if dm > 120.0:
                            _ratio = dl / dm
                            if ODO_SCALE_MIN <= _ratio <= ODO_SCALE_MAX:
                                _new = (self._odo_scale * (1.0 - ODO_SCALE_GAIN)
                                        + _ratio * ODO_SCALE_GAIN)
                                print("    odometry scale %.3f -> %.3f "
                                      "(this leg measured %.3f)"
                                      % (self._odo_scale, _new, _ratio))
                                self._odo_scale = _new
                            else:
                                print("    IGNORING an odometry ratio of "
                                      "%.3f (band %.2f-%.2f) - not real "
                                      "drift"
                                      % (_ratio, ODO_SCALE_MIN,
                                         ODO_SCALE_MAX))
        return ok, dm, reason

    def run_dock(self, distance_mm):
        self._tick0 = None
        self.pump(1.2)
        self.travelled()
        print("  dock: crawling up to %.0fmm, LiDAR stop at %.0fmm"
              % (distance_mm, lidar_dock.DOCK_LIDAR_STOP_MM))
        return lidar_dock.dock(self, distance_mm,
                               log=lambda m: print("    " + m))


    def back_out(self, mm=400.0):
        """Reverse straight back, watching the REAR with the LiDAR.

        Backing up blind has already lost a run on this rover. The scanner is
        360 degrees, so there is no reason to: the same corridor test that
        guards forward motion works at 180 degrees.
        """
        # CUT EARLY, exactly as drive() does. Reversing had no lead
        # compensation and carried ~175mm past every target: asked 652 it did
        # 818, asked 551 it did 737, and the retrace ran out the back of the
        # arena to y = -259. The forward drive had the same fault and the same
        # cure; it simply was not carried across.
        cut = max(40.0, mm - self._back_lead)
        print("  back out %.0fmm (cut at %.0f, watching the rear)" % (mm, cut))
        self._tick0 = None
        self.pump(0.4)
        self.travelled()
        yaw0 = self.yaw()
        t0 = time.time()
        dt = 1.0 / DRIVE_HZ
        ok, reason = True, "clear"
        while True:
            dm = self.travelled()
            if dm >= cut:
                break
            s = self.scan
            if s is not None:
                rear = R.corridor_clear_mm(
                    s.ranges, s.angle_min, s.angle_increment, s.range_max,
                    180.0, CORRIDOR_HALF_MM, 900.0)
                if rear is not None and rear <= FRONT_STOP_MM:
                    ok, reason = False, "something %.0fmm behind" % rear
                    break
                floor = R.corridor_clear_mm(
                    s.ranges, s.angle_min, s.angle_increment, s.range_max,
                    180.0, FLOOR_HALF_MM, 700.0)
                if floor is not None and floor <= OBSTACLE_MIN_MM:
                    ok, reason = False, ("SAFETY FLOOR: %.0fmm behind "
                                         "(min %.0f)" % (floor, OBSTACLE_MIN_MM))
                    break
            if not self.ticks_ok():
                ok, reason = False, "wheel ticks stale"
                break
            if time.time() - t0 > mm / 60.0 + 8.0:
                ok, reason = False, "timeout at %.0fmm" % dm
                break
            e = R.ang_norm(self.yaw() - yaw0)
            c = max(-DRIVE_CORR_MAX, min(DRIVE_CORR_MAX, e * DRIVE_KPH))
            self.duty(-(DRIVE_DUTY) - c, -(DRIVE_DUTY) + c)
            time.sleep(dt)
        self.stop()
        self.pump(0.35)
        dm = self.travelled()
        if ok:
            over = dm - cut
            if 0.0 <= over <= DRIVE_LEAD_MAX_MM:
                self._back_lead = min(DRIVE_LEAD_MAX_MM,
                                      0.5 * self._back_lead + 0.5 * over)
        print("    backed out %.0fmm of %.0fmm asked (carried %.0f; lead now "
              "%.0f) (%s)" % (dm, mm, dm - cut, self._back_lead, reason))
        # Carried on the node rather than changing the return type: other
        # callers (lidar_dock among them) depend on this being a bool.
        self._last_back_mm = dm
        self._last_back_reason = reason
        return ok


# lidar_dock.dock() expects these exact names; they already match.

def _waterd(path, method="GET", timeout=15):
    import urllib.request
    req = urllib.request.Request("http://127.0.0.1:8087" + path, method=method)
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read().decode())



def preflight(n, target=None, target_name="M2"):
    print("PRE-FLIGHT")
    s = n.fresh_scan(timeout=10.0)
    if s is None:
        print("  NO LIDAR - /scan_lidar is silent. fpms-rover-agent owns the")
        print("  LiDAR serial port and feeds it over MQTT; if it is stopped,")
        print("  the scan dies. Check it is running.")
        return False
    usable = sum(1 for r in s.ranges
                 if r is not None and math.isfinite(r) and r > 0.05)
    print("  LiDAR returns          %d (need %d)" % (usable, MIN_RETURNS))
    if usable < MIN_RETURNS:
        return False

    pose = n.here()
    if pose is None:
        print("  map -> base_footprint  NOT AVAILABLE - nothing is publishing")
        print("  the map frame, so there is no frame to navigate in.")
        return False
    ax, ay, hdg = pose
    print("  rover is at arena     (%.0f, %.0f) heading %+.1f deg"
          % (ax, ay, hdg))
    off = math.hypot(ax - HOME[0], ay - HOME[1])
    print("  distance from HOME    %.0fmm" % off)
    if off > POSE_MARGIN_MM:
        print("  that is a long way from the start box. Either the rover is")
        print("  not in it, or the map was anchored somewhere else. Re-anchor")
        print("  before running: ./anchor_and_go.sh")
        return False

    tgt = M2 if target is None else target
    d = math.hypot(tgt[0] - ax, tgt[1] - ay)
    brg = R.bearing_deg((ax, ay), tgt)
    print("  %-3s is                %.0fmm away, bearing %+.1f deg (turn %+.1f)"
          % (target_name, d, brg, R.ang_diff_deg(brg, hdg)))

    global OBSTACLE_XY, OBSTACLES
    OBSTACLES = find_obstacles(s, pose)
    OBSTACLE_XY = OBSTACLES[0][0] if OBSTACLES else None
    if not OBSTACLES:
        print("  obstacles             NONE on the arena floor. An empty\n"
              "                        sweep is NOT proof: the zones sit\n"
              "                        below the beam plane at distance.")
    else:
        print("  obstacles             %d on the arena floor" % len(OBSTACLES))
        for i, (xy, rad) in enumerate(OBSTACLES, 1):
            dd = math.hypot(xy[0] - ax, xy[1] - ay)
            bb = R.ang_diff_deg(R.bearing_deg((ax, ay), xy), hdg)
            print("    %d: arena (%.0f, %.0f)  r=%.0fmm  %.0fmm away, "
                  "bearing %+.1f" % (i, xy[0], xy[1], rad, dd, bb))
    corr = R.corridor_clear_mm(s.ranges, s.angle_min, s.angle_increment,
                               s.range_max, 0.0, CORRIDOR_HALF_MM, 1300.0)
    print("  straight ahead        %s"
          % ("clear to 1300mm" if corr is None else "blocked at %.0fmm" % corr))
    return True




# ---------------------------------------------------------------------------
# the route, as the operator drew it
# ---------------------------------------------------------------------------
#
# The sketch is: turn onto a heading that clears the obstacle, drive until
# clear, turn to look EXACTLY at the zone, drive in and dock. This loop is
# that, written so it also handles the two cases the sketch does not draw -
# no obstacle at all, and an obstacle needing more than one detour leg -
# without ever adding a turn it does not need.
#
# Each pass asks ONE question: is the straight line to the target clear? If
# yes, turn to it and finish. If no, take exactly one detour leg towards the
# first corner A* offers, and ask again. On a clear arena that is one turn and
# one move; with the obstacle in the way it is the two the operator drew.
#
# The pose is re-measured between legs and never accumulated across them,
# which is what makes the ~143mm sideways translation of an arcing turn a
# measured quantity rather than a growing error.

MAX_LEGS = 2              # OPERATOR 2026-09-03: "ther eshoudl only be
                          # 2 legs". Leg 2 now drives the dogleg's own
                          # pre-validated route to the standoff, so a
                          # third leg can only re-solve from a worse
                          # position. Two is also the shape he drew.



def lidar_travel_mm(b0, r0, b1, r1, wheel_mm):
    """How far the body moved along its heading, from the obstacle's range.

    Straight leg at held heading only. Solve

        r1^2 = (r0*cos b0 - d)^2 + (r0*sin b0)^2

    for d, taking the root nearest the wheels' own answer, then CHECK the
    bearing that solution implies against the bearing actually observed - if
    they disagree it was a different object and the answer is thrown away.

    Returns (d_mm, why). d_mm is None when the geometry cannot answer.
    """
    if abs(b0) > LIDAR_XCHECK_MAX_BEARING_DEG:
        return None, "obstacle %.0f deg off the nose - geometry too flat" % b0
    along = r0 * math.cos(math.radians(b0))
    across = r0 * math.sin(math.radians(b0))
    disc = r1 * r1 - across * across
    if disc < 0.0:
        return None, "no solution - the obstacle went abeam"
    root = math.sqrt(disc)
    d = min((along - root, along + root), key=lambda c: abs(c - wheel_mm))
    implied = math.degrees(math.atan2(across, along - d))
    if abs(R.ang_diff_deg(implied, b1)) > LIDAR_XCHECK_TOL_DEG:
        return None, ("different object (implies %+.0f deg, saw %+.0f)"
                      % (implied, b1))
    return d, ""


def body_extent_mm(bearing_deg):
    """How far the BODY reaches from the scanner along `bearing_deg`, mm.

    The footprint is a rectangle around the scanner: +LIDAR_TO_FRONT_MM ahead,
    LIDAR_TO_BACK_MM behind, LIDAR_TO_SIDE_MM either side. Exact for a
    rectangle - the distance from the origin to whichever pair of edges the
    ray leaves through.
    """
    th = math.radians(bearing_deg)
    c, sn = math.cos(th), math.sin(th)
    ts = []
    if abs(c) > 1e-9:
        ts.append((LIDAR_TO_FRONT_MM if c > 0 else LIDAR_TO_BACK_MM) / abs(c))
    if abs(sn) > 1e-9:
        ts.append(LIDAR_TO_SIDE_MM / abs(sn))
    return min(ts) if ts else LIDAR_TO_SIDE_MM


def body_clearance_mm(bearing_deg, range_mm):
    """Range from the scanner -> gap from the BODY. Never negative."""
    return max(0.0, range_mm - body_extent_mm(bearing_deg))


def obstacle_gap_mm(a, b, ob, hard_mm):
    """Smallest BODY-to-surface gap between segment a->b and a round obstacle.

    hard_mm is the part of the distance that is hardware and can never be
    clearance: the body half-width plus the obstacle's radius.
    """
    vx, vy = b[0] - a[0], b[1] - a[1]
    L = math.hypot(vx, vy)
    if L < 1.0:
        return 9999.0
    ux, uy = vx / L, vy / L
    rx, ry = ob[0] - a[0], ob[1] - a[1]
    s = max(0.0, min(L, rx * ux + ry * uy))
    return math.hypot(rx - s * ux, ry - s * uy) - hard_mm



# --- obstacles, anywhere -----------------------------------------------------
# The operator may put the obstacle ANYWHERE, so nothing here may assume a
# count, a bearing sector or a maximum range. What makes that tractable is
# that M1 and M2 are now FIXED: a cluster near one of them IS that zone, and
# everything else on the arena floor that is not the rover is an obstacle.
OBSTACLES = []            # [(xy, radius_mm)], every obstacle seen at pre-flight
FLOOR_CLUSTERS = []       # EVERY on-floor cluster including the zone vases.
                          # Nav2's costmap is built from the raw scan and
                          # does not know our zone classification, so a
                          # PLANNING GOAL has to clear the vase even though
                          # HAZARD SCORING must not avoid the target.
LANDMARK_EXCLUDE_MM = 320.0  # a cluster this close to a FIXED zone is that
                             # zone, not an obstacle.
                             # WAS 250, raised 2026-09-04. The M2 vase
                             # measures 263mm from hardcoded M2 and the M1
                             # vase 250mm from M1 - both on or outside the
                             # old radius, so the rover classified its own
                             # target as an obstacle and planned routes
                             # AROUND it. That is why leg 1 kept growing
                             # (940mm in run-154), why that route re-solved
                             # to -39mm of clearance, and why A* aborted on
                             # runs 147 and 150 with the goal inside the
                             # vase's inflation. The real obstacle is 858mm
                             # from M2 and 951mm from M1, so nothing that
                             # must be avoided is swallowed by 320.
OBSTACLE_MIN_RADIUS_MM = 80.0   # never trust a hazard smaller than this
OBSTACLE_MAX_RADIUS_MM = 400.0  # nor treat one cluster as bigger than this
OBSTACLE_FLOOR_MARGIN_MM = 150.0  # how far past the arena edge still counts as
                                  # "on the floor". Beyond it, it is the room.



OBSTACLE_MERGE_MM = 260.0   # two detections closer than this are ONE object.
                            # A dropped ray splits a cluster in half, each
                            # half is floored to OBSTACLE_MIN_RADIUS_MM, and
                            # the pair then spans wider than the real thing.
                            # run-114 saw one cup as (895,645) r=80 plus
                            # (761,681) r=80 where it had measured as
                            # (858,647) r=114, and the route it could solve
                            # fell from 201mm of clearance to 85mm.


def merge_obstacles(obs):
    """Fuse detections that are really one object. [(xy, radius)] -> same."""
    out = [(list(xy), rad) for xy, rad in obs]
    changed = True
    while changed and len(out) > 1:
        changed = False
        for i in range(len(out)):
            for j in range(i + 1, len(out)):
                (ax, ay), ar = out[i]
                (bx, by), br = out[j]
                d = math.hypot(ax - bx, ay - by)
                if d > OBSTACLE_MERGE_MM:
                    continue
                cx, cy = (ax + bx) / 2.0, (ay + by) / 2.0
                # radius that still covers BOTH surfaces from the new centre
                rad = max(math.hypot(ax - cx, ay - cy) + ar,
                          math.hypot(bx - cx, by - cy) + br)
                out[i] = ([cx, cy], min(rad, OBSTACLE_MAX_RADIUS_MM))
                out.pop(j)
                changed = True
                break
            if changed:
                break
    return [((xy[0], xy[1]), rad) for xy, rad in out]


def find_obstacles(scan, pose):
    """[(xy, radius_mm)] for everything on the arena floor that is not a zone.

    Gate-free by construction: it is not looking for anything in particular,
    so there is no prediction to gate against. A cluster is discarded only if
    it is a known FIXED zone, or it is off the arena floor entirely.
    """
    global FLOOR_CLUSTERS
    out = []
    allc = []
    if scan is None or pose is None:
        return out
    for run_ in lake.clusters(list(scan.ranges), scan.angle_min,
                              scan.angle_increment, scan.range_max):
        b_, r_, w_, n_ = lake.describe(run_)
        if n_ < lake.MIN_RETURNS or n_ > lake.MAX_RETURNS:
            continue
        if r_ < 120.0:          # the rover's own body
            continue
        th = math.radians(pose[2] + b_)
        px = pose[0] + r_ * math.cos(th)
        py = pose[1] + r_ * math.sin(th)
        if not (-OBSTACLE_FLOOR_MARGIN_MM <= px
                <= ARENA_W + OBSTACLE_FLOOR_MARGIN_MM
                and -OBSTACLE_FLOOR_MARGIN_MM <= py
                <= ARENA_H + OBSTACLE_FLOOR_MARGIN_MM):
            continue            # the room, not the arena
        rad = min(max(w_ / 2.0, OBSTACLE_MIN_RADIUS_MM),
                  OBSTACLE_MAX_RADIUS_MM)
        # EVERY on-floor cluster, zone or not - what Nav2's costmap
        # actually contains. The PLANNING GOAL is checked against this.
        allc.append(((px, py), rad))
        if any(math.hypot(px - m[0], py - m[1]) <= LANDMARK_EXCLUDE_MM
               for m in (M1, M2)):
            continue            # a FIXED zone, and zones are scored separately
        out.append(((px, py), rad))
    FLOOR_CLUSTERS = merge_obstacles(allc)
    out = merge_obstacles(out)
    out.sort(key=lambda o: math.hypot(o[0][0] - pose[0],
                                      o[0][1] - pose[1]))
    return out


def observed_zone_xy(target):
    """Where the LiDAR actually sees the target zone's vase, or None.

    The zones are hardcoded and the vases measure ~255mm nearer, so any
    distance that must be right AT the vase - the spray standoff above all -
    has to be taken from this rather than from the constant.
    """
    best, bd = None, None
    for xy, _r in (FLOOR_CLUSTERS or []):
        d = math.hypot(xy[0] - target[0], xy[1] - target[1])
        if d <= LANDMARK_EXCLUDE_MM and (bd is None or d < bd):
            best, bd = xy, d
    if best is not None:
        return best
    # FALL BACK TO THE HARDCODED ZONE. It is right: run-170 locked the vase
    # from 205mm and resolved it 9mm from M2 off 26 returns. The ~255mm
    # disagreement measured earlier was from 940mm off 6-7 returns clipping
    # the top of the vase - a range artifact, not an offset.
    #
    # This matters most where it used to return None: the vase is NOT seen at
    # pre-flight (the zones sit below the beam plane at that distance), so
    # FLOOR_CLUSTERS holds no vase and returning None disabled both the
    # standoff clamp and the arrival test. run-170 drove to 205mm of M2, the
    # dock pass servo-faced it to "0mm of BODY clearance" - contact - and the
    # mission ended without spraying, having arrived.
    return (target[0], target[1])


def blocked_by_target_zone(pose, target):
    """Did the safety floor stop us on the TARGET ZONE itself?

    Returns (arrived, mm_to_vase, deg_off_nose). Judged against the vase the
    LiDAR actually sees (FLOOR_CLUSTERS), because the observed vase and the
    hardcoded zone differ by ~255mm here and the hardcoded one is outside
    the dock window from a correct stopping point.
    """
    if pose is None:
        return False, None, None
    for xy, _r in (FLOOR_CLUSTERS or []):
        if math.hypot(xy[0] - target[0],
                      xy[1] - target[1]) > LANDMARK_EXCLUDE_MM:
            continue                      # not the target zone's vase
        d = math.hypot(xy[0] - pose[0], xy[1] - pose[1])
        off = abs(R.ang_diff_deg(
            R.bearing_deg((pose[0], pose[1]), xy), pose[2]))
        if d <= ZONE_STANDOFF_MM + MIN_LEG_MM and off <= 45.0:
            return True, d, off
    return False, None, None


def path_hazards(target):
    """Everything the path must keep away from: (point, radius).

    EVERY obstacle seen at pre-flight, plus every marker that is NOT
    the one being driven to. The target zone is deliberately excluded:
    the approach is built to finish exactly ZONE_STANDOFF_MM short of
    it, and scoring it as a hazard as well makes every plan look
    impossible.
    """
    out = []
    for xy, rad in (OBSTACLES or []):
        out.append((xy, rad))
    if not OBSTACLES and OBSTACLE_XY is not None:
        out.append((OBSTACLE_XY, OBSTACLE_RADIUS_MM))
    for m in (M1, M2):
        if math.hypot(m[0] - target[0], m[1] - target[1]) > 1.0:
            out.append((m, MARKER_KEEP_MM))
    return out


def worst_physical_gap(pts, target):
    """Smallest BODY-to-SURFACE gap - the number the safety floor cares about.

    The 300mm zone keep-away is POLICY: the operator wants the rover to stay
    well off the zones. drive()'s hard floor is PHYSICS: it trips when a
    return comes within FLOOR_HALF_MM of the nose. Scoring both into one
    number made DOGLEG_MIN_GAP_MM compare a floor against a policy distance,
    so a route that satisfied the operator's rule with 9mm to spare was
    rejected as if it were 9mm from a collision. They are measured
    separately now.
    """
    haz = []
    for xy, rad in (OBSTACLES or []):
        haz.append((xy, rad))
    if not OBSTACLES and OBSTACLE_XY is not None:
        haz.append((OBSTACLE_XY, OBSTACLE_RADIUS_MM))
    for m in (M1, M2):
        if math.hypot(m[0] - target[0], m[1] - target[1]) > 1.0:
            haz.append((m, 0.0))
    return worst_hazard_gap(pts, haz)


def worst_hazard_gap(pts, hazards):
    """Smallest BODY-to-surface gap between a polyline and any hazard."""
    worst = None
    for a, b in zip(pts, pts[1:]):
        for p, r in hazards:
            g = obstacle_gap_mm(a, b, p, LIDAR_TO_SIDE_MM + r)
            if worst is None or g < worst:
                worst = g
    return 9999.0 if worst is None else worst


def dogleg_gap(pose, brg_deg, leg_mm, ob, target, hard_mm, stand_mm):
    """(worst gap over both legs, elbow) for one candidate, or (None, None).

    Leg 2 ends stand_mm SHORT of the target, because that is where the rover
    actually stops - running it to the target makes every candidate look
    worse than it is and hides the good ones.
    """
    e = (pose[0] + leg_mm * math.cos(math.radians(brg_deg)),
         pose[1] + leg_mm * math.sin(math.radians(brg_deg)))
    if not (BODY_EDGE_KEEP_MM <= e[0] <= ARENA_W - BODY_EDGE_KEEP_MM
            and BODY_EDGE_KEEP_MM <= e[1] <= ARENA_H - BODY_EDGE_KEEP_MM):
        return None, None
    vx, vy = target[0] - e[0], target[1] - e[1]
    L = math.hypot(vx, vy)
    if L <= stand_mm:
        return None, None
    f = (e[0] + vx / L * (L - stand_mm), e[1] + vy / L * (L - stand_mm))
    return worst_hazard_gap([(pose[0], pose[1]), e, f],
                            path_hazards(target)), e


def best_leg_for_heading(pose, brg_deg, ob, target, hard_mm, stand_mm):
    """Leg length on a FIXED heading that maximises the worst clearance."""
    best_l, best_g, best_e = None, None, None
    l = DOGLEG_LEG_MIN
    while l <= DOGLEG_LEG_MAX:
        g, e = dogleg_gap(pose, brg_deg, l, ob, target, hard_mm, stand_mm)
        if g is not None and (best_g is None or g > best_g):
            best_l, best_g, best_e = l, g, e
        l += DOGLEG_LEG_STEP
    return best_l, best_g, best_e



def best_leg_for_heading_shortest(pose, brg_deg, target, stand_mm, want_gap,
                                  floor_gap):
    """SHORTEST leg at a FIXED heading reaching want_gap of PHYSICAL
    clearance - same preference order as solve_dogleg_shortest, but only
    leg length is free here, not the bearing.

    best_leg_for_heading picks the leg with the MAXIMUM policy gap, which is
    a different question: on run-116 it picked a 250mm leg over the 680mm
    one already verified for the opening turn, because the policy score
    (which has the 200mm zone keep-away baked in) peaked early, even though
    the 680mm leg had 203mm of PHYSICAL room and the 250mm one only 92mm of
    policy margin. Returns (leg, policy_gap, elbow) - same shape as
    best_leg_for_heading - or three Nones.
    """
    r = math.radians(brg_deg)
    cands = []
    l = DOGLEG_LEG_MIN
    while l <= DOGLEG_LEG_MAX:
        e = (pose[0] + l * math.cos(r), pose[1] + l * math.sin(r))
        if (BODY_EDGE_KEEP_MM <= e[0] <= ARENA_W - BODY_EDGE_KEEP_MM
                and BODY_EDGE_KEEP_MM <= e[1] <= ARENA_H - BODY_EDGE_KEEP_MM):
            vx, vy = target[0] - e[0], target[1] - e[1]
            L = math.hypot(vx, vy)
            if L > stand_mm:
                f = (e[0] + vx / L * (L - stand_mm),
                     e[1] + vy / L * (L - stand_mm))
                pts = [(pose[0], pose[1]), e, f]
                phys = worst_physical_gap(pts, target)
                pol = worst_hazard_gap(pts, path_hazards(target))
                cands.append((phys, pol, l, e))
        l += DOGLEG_LEG_STEP
    for pred in (lambda c: c[0] >= want_gap and c[1] >= 0.0,
                 lambda c: c[0] >= want_gap,
                 lambda c: c[0] >= floor_gap):
        ok = [c for c in cands if pred(c)]
        if ok:
            c = min(ok, key=lambda c: c[2])
            return c[2], c[1], c[3]
    return None, None, None


def solve_dogleg(pose, ob, target, hard_mm, stand_mm):
    """(turn, leg, gap, elbow) maximising the worst clearance. Both sides."""
    bt = bl = bg = be = None
    t = DOGLEG_TURN_MIN
    while t <= DOGLEG_TURN_MAX:
        for side in (1.0, -1.0):
            brg = pose[2] + side * t
            l, g, e = best_leg_for_heading(pose, brg, ob, target,
                                           hard_mm, stand_mm)
            if g is not None and (bg is None or g > bg):
                bt, bl, bg, be = side * t, l, g, e
        t += DOGLEG_TURN_STEP
    return bt, bl, bg, be



DOGLEG3_TURN_MAX = 110.0   # a three-leg route needs a bigger opening turn
DOGLEG3_TURN_STEP = 10.0   # coarse ON PURPOSE: only leg 1 is committed and
DOGLEG3_LEG_STEP = 100.0   # the whole thing is re-solved after every leg


def solve_three_leg(pose, target, hard_mm, stand_mm):
    """Best THREE-leg route: (b1, l1, e1, b2, l2, e2, f, phys, pol) or Nones.

    Scored with worst_physical_gap - the same function the dogleg guard and
    drive()'s floor are derived from - so a route that scores well here is
    one the guards will also accept. Prefers routes that additionally satisfy
    the zone keep-away policy, but will return a physically safe route that
    breaks the policy rather than nothing at all; the caller reports which.
    """
    p0 = (pose[0], pose[1])

    def inside(p):
        return (BODY_EDGE_KEEP_MM <= p[0] <= ARENA_W - BODY_EDGE_KEEP_MM
                and BODY_EDGE_KEEP_MM <= p[1] <= ARENA_H - BODY_EDGE_KEEP_MM)

    best = None       # best physical, whatever the policy says
    best_ok = None    # best that ALSO satisfies the policy
    b1 = pose[2] - DOGLEG3_TURN_MAX
    while b1 <= pose[2] + DOGLEG3_TURN_MAX + 1e-6:
        r1 = math.radians(b1)
        l1 = DOGLEG_LEG_MIN
        while l1 <= 900.0:
            e1 = (p0[0] + l1 * math.cos(r1), p0[1] + l1 * math.sin(r1))
            if not inside(e1):
                l1 += DOGLEG3_LEG_STEP
                continue
            if worst_physical_gap([p0, e1], target) < hard_mm:
                l1 += DOGLEG3_LEG_STEP
                continue
            b2 = b1 - DOGLEG3_TURN_MAX
            while b2 <= b1 + DOGLEG3_TURN_MAX + 1e-6:
                r2 = math.radians(b2)
                l2 = 200.0
                while l2 <= 900.0:
                    e2 = (e1[0] + l2 * math.cos(r2), e1[1] + l2 * math.sin(r2))
                    if not inside(e2):
                        l2 += DOGLEG3_LEG_STEP
                        continue
                    vx, vy = target[0] - e2[0], target[1] - e2[1]
                    L = math.hypot(vx, vy)
                    if L <= stand_mm:
                        l2 += DOGLEG3_LEG_STEP
                        continue
                    f = (e2[0] + vx / L * (L - stand_mm),
                         e2[1] + vy / L * (L - stand_mm))
                    pts = [p0, e1, e2, f]
                    phys = worst_physical_gap(pts, target)
                    pol = worst_hazard_gap(pts, path_hazards(target))
                    cand = (b1, l1, e1, b2, l2, e2, f, phys, pol)
                    if best is None or phys > best[7]:
                        best = cand
                    if phys >= hard_mm and pol >= 0.0:
                        if best_ok is None or phys > best_ok[7]:
                            best_ok = cand
                    l2 += DOGLEG3_LEG_STEP
                b2 += DOGLEG3_TURN_STEP
            l1 += DOGLEG3_LEG_STEP
        b1 += DOGLEG3_TURN_STEP
    chosen = best_ok if best_ok is not None else best
    if chosen is None:
        return (None,) * 9
    return chosen



DOGLEG_WANT_GAP_MM = 120.0  # OPERATOR 2026-09-03, revised after watching
                            # run-126: "i accesp 120 clearance." Every run
                            # today topped out at 85-91mm against the
                            # original 200mm target with the obstacle in
                            # its present vicinity - the geometry genuinely
                            # did not have 200mm to give. Was 200.0, the
                            # number on his original sketch.
                            # solve_dogleg_shortest returns the SHORTEST
                            # two-leg route reaching this, not the widest.
DOGLEG_SHORT_TURN_STEP = 1.0
DOGLEG_SHORT_LEG_STEP = 10.0


def dogleg_candidates(pose, target, stand_mm):
    """[(phys, pol, turn, leg, elbow, standoff, total)] for two-leg routes."""
    p0 = (pose[0], pose[1])
    out = []
    t = 5.0
    while t <= 85.0:
        for side in (1.0, -1.0):
            brg = pose[2] + side * t
            r = math.radians(brg)
            l = DOGLEG_LEG_MIN
            while l <= 1100.0:
                e = (p0[0] + l * math.cos(r), p0[1] + l * math.sin(r))
                if not (BODY_EDGE_KEEP_MM <= e[0]
                        <= ARENA_W - BODY_EDGE_KEEP_MM
                        and BODY_EDGE_KEEP_MM <= e[1]
                        <= ARENA_H - BODY_EDGE_KEEP_MM):
                    l += DOGLEG_SHORT_LEG_STEP
                    continue
                vx, vy = target[0] - e[0], target[1] - e[1]
                L = math.hypot(vx, vy)
                if L <= stand_mm:
                    l += DOGLEG_SHORT_LEG_STEP
                    continue
                f = (e[0] + vx / L * (L - stand_mm),
                     e[1] + vy / L * (L - stand_mm))
                pts = [p0, e, f]
                out.append((worst_physical_gap(pts, target),
                            worst_hazard_gap(pts, path_hazards(target)),
                            side * t, l, e, f,
                            l + math.hypot(f[0] - e[0], f[1] - e[1])))
                l += DOGLEG_SHORT_LEG_STEP
        t += DOGLEG_SHORT_TURN_STEP
    return out


def solve_dogleg_shortest(pose, target, stand_mm, want_gap, floor_gap):
    """SHORTEST-TURN two-leg route reaching want_gap of PHYSICAL clearance.

    Ranked by TURN-1 MAGNITUDE among the routes that are clear enough, not
    by path length or clearance. OPERATOR 2026-09-03, watching run-124:
    "take a slightly less turn on the first turn, and more turn on
    second" - among qualifying candidates, take the one that turns the
    LEAST at the elbow, and let the leg-2 re-plan (Nav2, untouched here)
    pick up whatever correction is left from wherever that smaller turn
    leaves the rover.

    Preference order, each a strict subset of the one before:
      1. reaches want_gap AND satisfies the zone keep-away policy
      2. reaches want_gap
      3. beats the hard safety floor
    Returns (turn, leg, elbow, standoff, phys, pol, total, why) or 8 Nones.
    """
    cands = dogleg_candidates(pose, target, stand_mm)
    if not cands:
        return (None,) * 8
    for pred, why in (
            (lambda c: c[0] >= want_gap and c[1] >= 0.0,
             "reaches %.0fmm and stays outside every zone keep-away"
             % want_gap),
            (lambda c: c[0] >= want_gap,
             "reaches %.0fmm" % want_gap),
            (lambda c: c[0] >= floor_gap,
             "clears the %.0fmm safety floor but NOT the %.0fmm asked for"
             % (floor_gap, want_gap))):
        ok = [c for c in cands if pred(c)]
        if ok:
            # SMALLEST TURN-1, then shortest route as the tiebreak.
            # Operator 2026-09-04: "the First turn was great" - the
            # +29 deg opening stays. Length cannot be the primary key:
            # turn and leg trade off directly, and at +29 deg the
            # elbow genuinely has to travel ~910mm before LEG 2 clears
            # the obstacle (at a 256mm leg 1 it passes with 62mm of
            # body clearance, under the 85mm floor). Ranking by length
            # would buy a shorter leg by taking the turn back up.
            c = min(ok, key=lambda c: (abs(c[2]), c[6]))
            return (c[2], c[3], c[4], c[5], c[0], c[1], c[6], why)
    return (None,) * 8


def clamp_to_arena(pose, bearing_deg, length_mm):
    """Shorten a leg so it cannot end outside the arena. Returns mm."""
    b = math.radians(bearing_deg)
    cx, sy = math.cos(b), math.sin(b)
    lo, hi = ARENA_EDGE_KEEP_MM, None
    best = length_mm
    for _ in range(40):
        x = pose[0] + best * cx
        y = pose[1] + best * sy
        if (ARENA_EDGE_KEEP_MM <= x <= ARENA_W - ARENA_EDGE_KEEP_MM
                and ARENA_EDGE_KEEP_MM <= y <= ARENA_H - ARENA_EDGE_KEEP_MM):
            break
        best *= 0.9
        if best < 60.0:
            best = 0.0
            break
    return best


def turn_that_fits(pose, want_deg):
    """Trim a turn to what the arena can actually accommodate.

    The chassis arcs, so turning also moves the body. Returns the signed turn
    to attempt, which may be smaller than asked, plus a note explaining any
    reduction.
    """
    want = R.ang_diff_deg(want_deg, 0.0)
    edge = min(pose[0], ARENA_W - pose[0], pose[1], ARENA_H - pose[1])
    if edge <= 0.0:
        # ALREADY OUTSIDE. The room test asks "will this arc carry me out?",
        # which has no meaning here - outside the arena, turning is how it gets
        # back, and refusing to turn strands it. Only the blanket cap applies;
        # the arena clamp on the following drive stops it going further out.
        limited = math.copysign(min(abs(want), MAX_LEG_TURN_DEG), want)
        if abs(want) <= MAX_LEG_TURN_DEG:
            return want, ""
        return limited, ("outside the arena by %.0fmm - turning %+.0f of the "
                         "%+.0f asked, capped only by the %.0f deg limit"
                         % (-edge, limited, want, MAX_LEG_TURN_DEG))
    room = max(0.0, edge - TURN_ROOM_MARGIN_MM)
    # chord = 2*R*sin(theta/2)  ->  theta = 2*asin(chord / 2R)
    ratio = min(1.0, room / (2.0 * PIVOT_RADIUS_MM))
    fits = math.degrees(2.0 * math.asin(ratio))
    limit = min(MAX_LEG_TURN_DEG, fits)
    if abs(want) <= limit:
        return want, ""
    trimmed = math.copysign(limit, want)
    return trimmed, ("%.0f deg needs %.0fmm of room to arc through and only "
                     "%.0fmm is available before the arena edge - turning "
                     "%+.0f instead"
                     % (abs(want),
                        2.0 * PIVOT_RADIUS_MM
                        * math.sin(math.radians(abs(want)) / 2.0),
                        room, trimmed))


def n_grid_of(n):
    return n.costmap if n.costmap is not None else n.grid(4.0)

MIN_LEG_MM = 150.0        # never turn for a leg shorter than this
ODO_SCALE_MIN = 0.75      # real mm per WHEEL mm must stay in this band.
ODO_SCALE_MAX = 1.35      # run-184 measured 1.13. Outside it, the
                          # x-check matched a different object.
ODO_SCALE_GAIN = 0.5      # EMA weight, so one leg cannot swing it.
# NEVER swing a single leg further than this. The chassis ARCS through a ~143mm
# pivot radius, so a half turn also translates the body a couple of hundred
# millimetres sideways - run-042's recovery took a 167 degree turn and walked
# straight out of the arena. go_to re-plans every leg, so a bigger turn is
# taken as a capped turn plus a short step and re-planned from there.
MAX_LEG_TURN_DEG = 110.0
# MEASURED twice on this chassis: it does not pivot about its centre, it arcs
# about a point roughly this far off it. So any turn of dtheta also TRANSLATES
# the body by the chord 2*R*sin(dtheta/2) - 278mm for a 153 degree turn, which
# is what put run-053 outside the arena from a start 158mm off the wall.
PIVOT_RADIUS_MM = 143.0
# Keep this much clear of the arena edge when deciding how far it may swing.
TURN_ROOM_MARGIN_MM = 40.0
MAX_CAPPED_LEG_MM = 300.0
# How far SIDEWAYS the detour must carry the body to pass an obstacle sitting
# on the direct line: the corridor half-width, plus the obstacle's own radius,
# plus margin. The leg follows from the geometry - lateral = leg * sin(turn) -
# so a long leg at a big angle buys no extra clearance, it just throws the
# rover across the arena and forces a huge turn back.
DETOUR_LATERAL_MM = 375.0
# Was 250. The operator asked for 50 percent more: run-042 finished its detour
# with the obstacle still on the line, so turn 2 became a 58 degree crank.
# This only sets the OPENING estimate now - the leg then drives on until the
# LiDAR says the line to the target is actually clear.
DETOUR_MIN_LEG_MM = 260.0
# Stop this far SHORT of the zone. The rover was driving into it. Applied to
# POSITION, not to a LiDAR range: the scanner cannot see the zone at all (it
# looks over it), which is why lidar_dock homed on the obstacle instead.
ZONE_ARRIVE_SLACK_MM = 60.0  # aim the standoff clamp this much further
                          # out than ZONE_ARRIVE_MM. max_mm bounds the
                          # drive LOOP but not the COAST after the duty
                          # stops: run-172 asked 452mm, delivered 498mm,
                          # and finished 169mm from the vase instead of
                          # 312 - 59mm of body clearance against a 60mm
                          # turn floor, so nothing could rotate after.
ZONE_ARRIVE_TOL_MM = 80.0 # how far past ZONE_ARRIVE_MM a COMPLETED leg
                          # may finish and still count as arrival. The
                          # failure path is looser (the dock window),
                          # because a guard stopping the wheels at the
                          # vase is itself the evidence; a leg that
                          # simply ended is not.
ZONE_ARRIVE_MM = 462.0    # OPERATOR 2026-09-04, after the first complete
                          # mission (run-176, docked 280mm, sprayed, home
                          # to 65mm): "this time it stops 150MM more far
                          # away to the zone". Was 312.
                          # ORIGINALLY 2026-09-04: "make it stop 312mm away
                          # from zne". Measured from the vase the LiDAR
                          # SEES, not from hardcoded M2 - the two differ
                          # by ~255mm, so ZONE_STANDOFF_MM measured from
                          # the constant left ~45mm of real clearance and
                          # run-168 drove into the vase.
ZONE_STANDOFF_MM = 300.0  # Operator, 2026-09-01: stop 300mm from the zone.
                          # Also the thing that should unblock the dock: at
                          # 150mm the approach overran and finished BESIDE the
                          # node - run-081 looked for it at 168mm and 65 deg
                          # off the nose, almost abeam, which is why it kept
                          # reporting NO LOCK. Stopping further back leaves the
                          # node ahead where the scanner can resolve it, and
                          # dock_on_node then creeps in to SPRAY_STANDOFF_MM.
DOCK_HANDOVER_MM = 520.0  # inside this, stop planning and let the dock finish


def line_to_target_clear(n, pose, target):
    """Both witnesses must agree before committing to drive straight in.

    The COSTMAP knows things the scanner cannot currently see - it remembers -
    and it knows the arena boundary, which is floor tape and invisible to the
    LiDAR. The LIDAR knows what is actually there right now. Trusting either
    alone has already cost a run on this rover.
    """
    reasons = []
    g = n.costmap
    if g is not None:
        a = arena_to_map(pose[0], pose[1])
        b = arena_to_map(target[0], target[1])
        # CORRIDOR_HALF_MM, not the centre line. The body is 115mm
        # half-width but the footprint's inscribed radius is only 80mm, so a
        # centre-line test under-measures it by 35mm a side - it accepted a
        # shortcut with 13mm of real clearance on 2026-08-26.
        if not g.line_clear(a, b, CORRIDOR_HALF_MM / 1000.0):
            reasons.append("costmap says the straight line is blocked")
    else:
        reasons.append("no costmap to check against")

    s = n.scan
    if s is not None:
        want = R.bearing_deg((pose[0], pose[1]), target)
        # the corridor is measured in the SCANNER's frame, so the target
        # bearing has to be expressed relative to where the rover points
        rel = R.ang_diff_deg(want, pose[2])
        d = math.hypot(target[0] - pose[0], target[1] - pose[1])
        blocked = R.corridor_clear_mm(
            s.ranges, s.angle_min, s.angle_increment, s.range_max,
            rel, CORRIDOR_HALF_MM, max(0.0, d - CLEAR_MARGIN_MM))
        if blocked is not None:
            reasons.append("LiDAR sees something at %.0fmm in the corridor"
                           % blocked)
    else:
        reasons.append("no scan")
    return (not reasons), reasons




# --- the operator's scripted M2 choreography, 2026-09-03 --------------------
M2_LEG1_MM = 450.0        # turn to face M1, drive this far or until abeam
                          # the obstacle, whichever comes first
M2_BACKOFF1_MM = 450.0    # reverse this far after spraying
M2_BACKOFF2_MM = 500.0    # then reverse this far more, tail toward HOME
SEARCH_SWEEP_STEP_DEG = 10.0
SEARCH_SWEEP_MAX_DEG = 60.0  # BOUNDED - never an unbounded spin


def search_and_dock(n, target, label, standoff_mm,
                    sweep_step_deg=SEARCH_SWEEP_STEP_DEG,
                    sweep_max_deg=SEARCH_SWEEP_MAX_DEG):
    """Lock target on the LiDAR (camera CONFIRMS, never overrides), face it,
    creep in to standoff_mm. Returns True only on a real dock.

    target's position is FIXED, so find_node_cluster's gate is built from a
    PREDICTED bearing computed from the tracked pose, not a guess - it
    usually locks on the very first look. The sweep below exists only for
    when tracked pose has drifted enough that the prediction misses the
    gate; it is bounded, and gives up cleanly rather than spinning forever.
    """
    def try_lock():
        got = n.find_node_cluster(target, label, verbose=True)
        if got is None:
            return None
        v, det = n.camera_says(got[0])
        print("    camera check: %s - %s" % (v, det))
        return got

    got = try_lock()
    if got is None:
        print("    not locked on the first look - sweeping slowly to search "
              "(bounded to +-%.0f deg)" % sweep_max_deg)
        base = n.here()
        if base is None:
            return False
        found = False
        for direction in (1.0, -1.0):
            swept = 0.0
            while swept < sweep_max_deg:
                swept += sweep_step_deg
                want = R.ang_diff_deg(base[2] + direction * swept, 0.0)
                if not n.turn_to(want, "search sweep for %s" % label,
                                 tol=4.0)[0]:
                    break
                got = try_lock()
                if got is not None:
                    found = True
                    break
            if found:
                break
        if not found:
            print("    %s never locked within +-%.0f deg - giving up "
                  "rather than searching further" % (label, sweep_max_deg))
            return False

    def _bearing():
        g = n.find_node_cluster(target, label)
        return None if g is None else g[0]

    def _bearing_range():
        g = n.find_node_cluster(target, label)
        return None if g is None else (g[0], g[1])

    if not n.servo_face(_bearing, label, NODE_FACE_TOL_DEG):
        return False
    return n.servo_approach(_bearing_range, label, standoff_mm)


def run_m2_scripted(n, do_spray=True):
    """The operator's own words, 2026-09-03, driven step by step:

    1. Turn to face M1.
    2. Drive to M1, capped at M2_LEG1_MM (450mm) or sooner if that would
       carry the body past the point directly abeam the obstacle - computed
       analytically as the obstacle's projection onto the heading, not
       found by driving at it.
    3-5. Lock M2 on the LiDAR (camera confirms), face it - correcting any
       overshoot by re-measuring every cycle - and creep in to the 300mm
       standoff (ZONE_STANDOFF_MM).
    6. Spray, if authorised.
    7. Reverse M2_BACKOFF1_MM (450mm).
    8. Turn so HOME is directly behind (nose away, tail toward home) -
       reversing then makes progress toward it, matching every other
       return leg in this codebase rather than a 180 degree turn-and-drive.
    9. Reverse M2_BACKOFF2_MM (500mm) more.
    10. Turn to face forward (HOME_HEADING_DEG) - computed live from
       wherever the rover actually is, not assumed to be exactly the
       operator's ~39 degree estimate.
    """
    print("")
    print("SCRIPTED M2 MISSION")

    pose = n.here()
    if pose is None:
        print("  no pose - stopping")
        return False
    brg1 = R.bearing_deg((pose[0], pose[1]), M1)
    print("  1. turn to face M1 (bearing %+.1f deg)" % brg1)
    if not n.turn_to(brg1, "Turn to face M1")[0]:
        print("  could not turn to face M1 - stopping")
        return False

    pose = n.here()
    s = n.fresh_scan(timeout=5.0)
    obs = find_obstacles(s, pose) if (s is not None and pose is not None) \
        else []
    leg1 = M2_LEG1_MM
    if obs:
        ob_xy, _ob_r = obs[0]
        h = math.radians(pose[2])
        along = ((ob_xy[0] - pose[0]) * math.cos(h)
                 + (ob_xy[1] - pose[1]) * math.sin(h))
        if 0.0 < along < leg1:
            print("  obstacle at arena (%.0f, %.0f) is abeam at %.0fmm - "
                  "shorter than the %.0fmm asked, stopping there"
                  % (ob_xy[0], ob_xy[1], along, leg1))
            leg1 = along
    print("  2. drive %.0fmm toward M1" % leg1)
    ok, moved, reason = n.drive(leg1, "Leg 1: toward M1")
    if not ok:
        print("  leg 1 failed: %s - stopping" % reason)
        return False

    print("  3-5. search, lock, face and creep in to M2")
    if not search_and_dock(n, M2, "M2", ZONE_STANDOFF_MM):
        print("  could not dock on M2 - stopping before spraying")
        return False

    if do_spray:
        print("  6. spray")
        spray()
    else:
        print("  6. spray SKIPPED (--no-spray)")

    print("  7. reverse %.0fmm" % M2_BACKOFF1_MM)
    pose = n.here()
    cap1 = M2_BACKOFF1_MM
    if pose is not None:
        away = R.ang_diff_deg(pose[2] + 180.0, 0.0)
        cap1 = clamp_to_arena(pose, away, M2_BACKOFF1_MM)
        if cap1 < M2_BACKOFF1_MM - 1.0:
            print("    shortened %.0f -> %.0fmm to stay inside the arena"
                  % (M2_BACKOFF1_MM, cap1))
    n.back_out(cap1)

    pose = n.here()
    if pose is None:
        print("  no pose - stopping before the return turn")
        return False
    brg_home = R.bearing_deg((pose[0], pose[1]), HOME)
    tail_home = R.ang_diff_deg(brg_home + 180.0, 0.0)
    print("  8. turn so HOME is directly behind (bearing %+.1f deg)"
          % tail_home)
    if not n.turn_to(tail_home, "Turn tail toward HOME")[0]:
        print("  could not turn toward HOME - stopping")
        return False

    print("  9. reverse %.0fmm" % M2_BACKOFF2_MM)
    pose = n.here()
    cap2 = M2_BACKOFF2_MM
    if pose is not None:
        away2 = R.ang_diff_deg(pose[2] + 180.0, 0.0)
        cap2 = clamp_to_arena(pose, away2, M2_BACKOFF2_MM)
        if cap2 < M2_BACKOFF2_MM - 1.0:
            print("    shortened %.0f -> %.0fmm to stay inside the arena"
                  % (M2_BACKOFF2_MM, cap2))
    n.back_out(cap2)

    pose = n.here()
    if pose is not None:
        want = R.ang_diff_deg(HOME_HEADING_DEG, pose[2])
        print("  10. turn to face forward (%.1f deg needed; the operator "
              "estimated about +39)" % want)
        n.turn_to(HOME_HEADING_DEG, "Square to forward")
        pose = n.here()
        if pose is not None:
            print("  final pose arena (%.0f, %.0f) heading %+.1f, %.0fmm "
                  "from HOME"
                  % (pose[0], pose[1], pose[2],
                     math.hypot(pose[0] - HOME[0], pose[1] - HOME[1])))
    return True


COSTMAP_INFLATION_MM = 160.0  # nav2_params.yaml inflation_radius 0.16.
GOAL_CLEAR_EXTRA_MM = 30.0    # the vase's measured position moves ~10mm
                              # between scans; do not sit on the edge.


def goal_clear_of_obstacles(g):
    """Is g far enough from every pre-flight obstacle for Nav2 to plan?

    NavFn refuses a goal in inflated cost and aborts with status 6;
    ThetaStar quietly accepts one. A goal 55mm from a real vase is
    wrong either way - the planner that refused it was right.
    """
    for xy, r in (FLOOR_CLUSTERS or OBSTACLES):
        need = r + COSTMAP_INFLATION_MM + GOAL_CLEAR_EXTRA_MM
        if math.hypot(g[0] - xy[0], g[1] - xy[1]) < need:
            return False
    return True


def plannable_goal(pose, target):
    """A goal Nav2 can actually reach, on the line to `target`.

    THE ZONES SIT OUTSIDE THE DRIVEABLE ARENA. M2 is at y=1357.5 and ARENA_H
    is 1200, so asking A* for a path to the zone itself asks it to leave its
    own costmap, and it aborts - status 6, which is exactly what run-109 did
    on the very first plan after the zones were fixed.

    The rover never drives to the zone in any case: it stops
    ZONE_STANDOFF_MM short and docks from there. So plan to THAT point, and
    if it is still outside the arena, walk it back along the line until it is
    inside. Returns the current position if nothing on the line qualifies,
    which the caller reads as "no useful plan" rather than a crash.
    """
    vx, vy = target[0] - pose[0], target[1] - pose[1]
    L = math.hypot(vx, vy)
    if L < 1.0:
        return (pose[0], pose[1])
    ux, uy = vx / L, vy / L
    back = ZONE_STANDOFF_MM
    while back < L:
        gx = target[0] - ux * back
        gy = target[1] - uy * back
        if (ARENA_EDGE_KEEP_MM <= gx <= ARENA_W - ARENA_EDGE_KEEP_MM
                and ARENA_EDGE_KEEP_MM <= gy <= ARENA_H - ARENA_EDGE_KEEP_MM
                and goal_clear_of_obstacles((gx, gy))):
            return (gx, gy)
        back += 25.0
    return (pose[0], pose[1])



def safe_leg_for_bearing(pose, brg_deg, target, floor_gap, max_leg_mm):
    """Longest leg on brg_deg, up to max_leg_mm, keeping floor_gap of
    PHYSICAL clearance from every hazard. Returns (leg_mm, gap_mm) or
    (None, None) if nothing on this bearing is safe, not even close in.
    """
    r = math.radians(brg_deg)
    best_l, best_g = None, None
    l = 80.0
    while l <= max_leg_mm:
        e = (pose[0] + l * math.cos(r), pose[1] + l * math.sin(r))
        if not (BODY_EDGE_KEEP_MM <= e[0] <= ARENA_W - BODY_EDGE_KEEP_MM
                and BODY_EDGE_KEEP_MM <= e[1] <= ARENA_H - BODY_EDGE_KEEP_MM):
            break
        g = worst_physical_gap([(pose[0], pose[1]), e], target)
        if g >= floor_gap:
            best_l, best_g = l, g
        l += 20.0
    return best_l, best_g


def go_to(n, target, label, planner="ThetaStar", dock=True, legs_out=None):
    """Drive to `target` (arena mm). Returns True if it arrived.

    Every leg actually driven is appended to legs_out as (bearing, mm) so the
    return can REVERSE back along the same path instead of turning round.
    """
    last_resort = False
    _dogleg_standoff = None   # leg 2 drives THIS, not a fresh Nav2
                              # corner - see the note where it is set
    # MAX_LEGS + 1: the last pass may ONLY approach and dock, never
    # start a new detour. The dock block sits at the TOP of an
    # iteration, so with MAX_LEGS driving legs there was no iteration
    # left to run it - run-145 arrived 282mm from M2, well inside the
    # 450mm dock window, and quit without spraying. See the guard in
    # the not-clear branch below, which is what keeps this at two
    # DRIVING legs.
    for leg in range(1, MAX_LEGS + 2):
        pose = n.here()
        if pose is None:
            print("  lost the pose - stopping")
            return False
        d = math.hypot(target[0] - pose[0], target[1] - pose[1])
        print("")
        print("-- leg %d: at arena (%.0f, %.0f) heading %+.1f, %s is %.0fmm "
              "away" % (leg, pose[0], pose[1], pose[2], label, d))

        clear, why = line_to_target_clear(n, pose, target)
        # LOCK-AND-CREEP AHEAD OF THE CORRIDOR CHECK. Operator, 2026-09-03,
        # after run-126 never once tried this: "the second turn didnt use
        # lidar or camera to detect the Vase... then slowly crawl forward."
        # dock_on_node used to run ONLY from the "line is clear" branch
        # below, and an obstacle sitting on the direct line can keep that
        # corridor test failing for the WHOLE mission - which is exactly
        # what happened. Checking for a lock here is safe: find_node_cluster
        # gates on the position PREDICTED from the FIXED target, so it can
        # only succeed once the rover is genuinely close and aligned; it
        # cannot skip ahead from somewhere really still blocked.
        # A PENDING VALIDATED DOGLEG LEG WINS. This block used to run
        # first and end in `continue`, so a lock that failed its
        # face-up burned a driving leg without moving - run-164, where
        # the servo lost M2 for 13 cycles and the mission then ran out
        # of legs. run-160 succeeded on identical code purely because
        # the LiDAR got NO lock from the elbow and the dogleg leg ran.
        # Still available for the dock pass and whenever the solver
        # produced no dogleg, which is where lock-and-creep belongs.
        # DOCK PASS ONLY. Keying this on _dogleg_standoff only ever
        # covered leg 2+, because the standoff does not exist yet on leg 1 -
        # and leg 1 is exactly where it keeps failing. Measured over every
        # run today: 4 runs took a lock from the start box and all 4 failed;
        # 4 runs got no lock and all 4 sprayed. A lock off 3 returns at
        # 1.1m does not get to preempt a dogleg the planner has solved and
        # validated. The block ends in `continue`, so every failed attempt
        # spends a DRIVING leg - run-183 spent both on 276mm and 25mm.
        _driving_leg = leg <= MAX_LEGS
        if _driving_leg and dock and not clear:
            print("  driving leg %d of %d - not handing it to a node lock "
                  "that may not hold; lock-and-creep runs on the dock pass"
                  % (leg, MAX_LEGS))
        if dock and not clear and not _driving_leg:
            _locked = n.find_node_cluster(target, label, verbose=True)
            if _locked is not None:
                _brg = _locked[0]
                _v, _det = n.camera_says(_brg)
                print("  %s is lockable on the LiDAR right now (%+.1f deg) "
                      "- camera check: %s (%s)" % (label, _brg, _v, _det))
                print("  taking the closed-loop lock instead of another "
                      "planner turn")

                def _bearing():
                    g = n.find_node_cluster(target, label)
                    return None if g is None else g[0]

                def _bearing_range():
                    g = n.find_node_cluster(target, label)
                    return None if g is None else (g[0], g[1])

                if n.servo_face(_bearing, label, NODE_FACE_TOL_DEG):
                    if n.servo_approach(_bearing_range, label,
                                        ZONE_STANDOFF_MM):
                        fin = n.here()
                        if legs_out is not None and fin is not None:
                            _mv = math.hypot(fin[0] - pose[0],
                                             fin[1] - pose[1])
                            if _mv > 40.0:
                                legs_out.append((R.bearing_deg(
                                    (pose[0], pose[1]), (fin[0], fin[1])),
                                    _mv))
                        return True
                    print("  locked and faced but the creep-in did not "
                          "finish - falling back to the planner")
                else:
                    print("  lock did not hold through the face-up - "
                          "falling back to the planner")
                continue

        # BEING CLOSE IS NOT A REASON TO DRIVE AT SOMETHING. An earlier version
        # took this branch whenever the target was inside DOCK_HANDOVER_MM even
        # when the line was known to be blocked, on the theory that the guard
        # would sort it out. On 2026-08-26 the return leg did exactly that from
        # 395mm, met something at 169mm, stopped dead and abandoned the
        # mission. The shortcut is now a LAST RESORT only - taken when the
        # planner has already failed to find anything better.
        if clear or (last_resort and d <= DOCK_HANDOVER_MM):
            if clear:
                print("  the straight line to %s is clear" % label)
            else:
                print("  no plan available and %s is only %.0fmm away - "
                      "trying the direct approach as a last resort (%s)"
                      % (label, d, "; ".join(why)))
            brg = R.bearing_deg((pose[0], pose[1]), target)
            # tighter than the detour turns: this is the one the operator
            # said must not overshoot, and it decides where the dock ends up.
            ok, _ = n.turn_to(brg, "Turn (look at %s)" % label, tol=2.0)
            if not ok:
                print("  could not square up on %s" % label)
                return False
            pose = n.here()
            d = math.hypot(target[0] - pose[0], target[1] - pose[1])
            # THE FINAL APPROACH IS A GUARDED DRIVE, NOT A LIDAR DOCK.
            #
            # A LiDAR dock needs a target the LiDAR can see, and this one
            # cannot see the zone: the scanner sits 110mm up and looks straight
            # over it - measured, nothing is detected anywhere near M2, and
            # m2_mission documents the same thing. So there is nothing to home
            # on, and lidar_dock.dock() homed on the only thing there WAS.
            #
            # Measured 2026-08-26: approaching M2 from 596mm, the obstacle lay
            # at 400mm range and 29 degrees off the nose - inside the dock's
            # +-30 degree CONE, which at that range is 400mm wide. Its target
            # test (is this return no nearer than distance-to-target minus
            # 220mm?) gave 400 >= 376, so it classified the obstacle as the
            # zone, crawled up to it and stopped 330mm short. Twice.
            #
            # drive() is the right primitive: distance from the wheels, and a
            # RECTANGULAR corridor of the body's own width as the guard, so
            # something 29 degrees off the nose is correctly ignored rather
            # than mistaken for a destination. It is also the primitive that
            # actually tracks - Move 1 logged 482mm of ticks against 473mm of
            # arena travel, while the crawl logged 418mm against 51mm, because
            # duty 18 is below this chassis's ~33 duty floor and the odometry
            # stops advancing while the wheels still turn.
            if dock and d > ZONE_STANDOFF_MM + MIN_LEG_MM:
                # Stop short of the zone rather than in it. Position-based:
                # the LiDAR cannot see the zone, so there is nothing to range
                # against - see the note above.
                print("  holding %.0fmm short of %s so it does not drive "
                      "into it" % (ZONE_STANDOFF_MM, label))
                d -= ZONE_STANDOFF_MM
            d = min(d, clamp_to_arena(pose, R.bearing_deg(
                (pose[0], pose[1]), target), d))
            ok, moved, reason = n.drive(d, "Approach %s" % label,
                                        min_lead=APPROACH_LEAD_MM
                                        if dock else None)
            if legs_out is not None and moved > 40.0:
                legs_out.append((brg, moved))
            if ok and dock:
                print("  TRUE DOCK: looking for %s on the LiDAR" % label)
                # Operator, 2026-09-02: "stop 300mm before cluster."
                if not n.dock_on_node(target, label, ZONE_STANDOFF_MM):
                    print("  keeping the %.0fmm positional standoff instead"
                          % ZONE_STANDOFF_MM)
            fin = n.here()
            err = math.hypot(target[0] - fin[0], target[1] - fin[1])
            print("  %s %s (%s), moved %.0fmm, now arena (%.0f, %.0f) "
                  "-> %.0fmm from %s"
                  % ("approach" if dock else "move", "OK" if ok else "FAILED",
                     reason, moved, fin[0], fin[1], err, label))
            if ok:
                return True
            # A leg that stopped on an obstacle is not a failed mission, it is
            # new information. Go round again and let the planner use it.
            if "obstacle" in reason and leg < MAX_LEGS:
                print("  stopped on something; re-planning rather than "
                      "giving up")
                last_resort = False
                n.clear_costmaps()
                continue
            return False

        # THE DRIVING LEGS ARE SPENT. Reaching here on the extra pass
        # means the line to the target is still not clear and a new
        # detour would be a third driving leg, which the operator
        # ruled out. Stop instead of planning one.
        if leg > MAX_LEGS:
            print("  the %d driving legs are used up and the line to "
                  "%s is still not clear - not starting another detour"
                  % (MAX_LEGS, label))
            break
        print("  not clear: %s" % "; ".join(why))
        n.clear_costmaps()
        _goal = plannable_goal(pose, target)
        if _goal != target:
            print("  planning to the %.0fmm standoff at arena "
                  "(%.0f, %.0f) - %s itself is outside the costmap"
                  % (ZONE_STANDOFF_MM, _goal[0], _goal[1], label))
        path = n.plan((pose[0], pose[1]), _goal, planner)
        if not path:
            if d <= DOCK_HANDOVER_MM and not last_resort:
                print("  no plan, but %s is close - retrying as a last resort"
                      % label)
                last_resort = True
                continue
            print("  no plan - stopping")
            return False
        short = R.shortcut_path(path, n.grid(),
                                CORRIDOR_HALF_MM / 1000.0)
        wps = [map_to_arena(x, y) for x, y in short]
        print("  A* %d poses -> %d corners after string-pulling"
              % (len(path), len(wps)))

        nxt = None
        for w in wps[1:]:
            if math.hypot(w[0] - pose[0], w[1] - pose[1]) >= MIN_LEG_MM:
                nxt = w
                break
        if nxt is None:
            nxt = wps[-1]
        seg = math.hypot(nxt[0] - pose[0], nxt[1] - pose[1])
        brg = R.bearing_deg((pose[0], pose[1]), nxt)
        print("  planner corner: arena (%.0f, %.0f), %.0fmm at bearing %+.1f "
              "(turn %+.1f)"
              % (nxt[0], nxt[1], seg, brg, R.ang_diff_deg(brg, pose[2])))
        # LEG 2 IS THE DOGLEG'S OWN SECOND LEG, not this corner. The
        # solver validated elbow -> standoff end to end at the asked
        # clearance; Nav2's corner knows nothing about that margin and
        # has tripped the floor on the obstacle run after run.
        if leg >= 2 and _dogleg_standoff is not None:
            nxt = _dogleg_standoff
            seg = math.hypot(nxt[0] - pose[0], nxt[1] - pose[1])
            brg = R.bearing_deg((pose[0], pose[1]), nxt)
            if TURN2_BIAS_DEG:
                # OPERATOR BIAS on the second turn, same rule as the
                # first: widen, never flip. The leg still drives to the
                # validated standoff distance, aimed 4 deg further round.
                _t2 = R.ang_diff_deg(brg, pose[2])
                _b2 = math.copysign(TURN2_BIAS_DEG, _t2 if _t2 else 1.0)
                print("  operator bias %+.1f deg on the second turn: "
                      "%+.1f -> %+.1f" % (_b2, _t2, _t2 + _b2))
                brg = R.ang_diff_deg(brg + _b2, 0.0)
            print("  LEG 2 = the dogleg's validated second leg to the "
                  "standoff arena (%.0f, %.0f), %.0fmm at bearing %+.1f "
                  "(turn %+.1f) - not the Nav2 corner above"
                  % (nxt[0], nxt[1], seg, brg,
                     R.ang_diff_deg(brg, pose[2])))
            no_hunt = True

        # THE FIRST TURN MUST BE A REAL DETOUR - more than 32 degrees.
        # The planner returns the tautest legal line, which here was a 9 degree
        # lean holding ~200mm of clearance for 700mm of travel alongside the
        # obstacle. Legal, but far too close on a rover whose heading is only
        # good to a couple of degrees, and a turn this chassis cannot make
        # cleanly anyway.
        # ONLY ON THE FIRST LEG. The operator's requirement is that the
        # opening detour be a real turn, not a lean past the obstacle. Applying
        # it to every re-plan is different and harmful: on 2026-08-26 the
        # return leg was boxed into a corner where no heading beyond 32 degrees
        # was clear, so the rule refused to drive at all and stranded the rover
        # 868mm from home. Later legs are corrections, and a correction is
        # allowed to be small.
        abeam_leg = False
        # SEPARATE FROM abeam_leg ON PURPOSE - see the drive below. abeam_leg
        # means "the post-turn re-solve is still valid" and gets cleared in
        # five different give-up paths; no_hunt means "this leg came out of
        # the dogleg solver", which stays true whatever the re-solve did.
        no_hunt = False
        if leg == 1 and OBSTACLE_XY is not None:
            # SOLVE the dogleg instead of widening a planner corner. The old
            # rule turned "at least MIN_FIRST_TURN_DEG" and sized the leg for
            # DETOUR_LATERAL_MM of sideways offset - two proxies for
            # clearance that stopped tracking it. This asks the question
            # directly: which (turn, leg) leaves the most room between the
            # BODY and the obstacle, over BOTH legs of the dogleg, with the
            # body inside the arena?
            _hard = LIDAR_TO_SIDE_MM + OBSTACLE_RADIUS_MM
            # CAMERA AS CONFIRMATION. The LiDAR decides; the camera
            # is asked whether it agrees. It cannot veto - its FOV is
            # only +-30 deg and a real obstacle can sit outside it.
            if OBSTACLE_XY is not None:
                _obrg = R.ang_diff_deg(
                    R.bearing_deg((pose[0], pose[1]), OBSTACLE_XY),
                    pose[2])
                _cv, _cd = n.camera_says(_obrg)
                print("  camera check, obstacle at %+.1f deg: %s"
                      % (_obrg, _cv))
                print("    %s" % _cd)
            # SHORTEST FIRST - the operator asked for the shortest
            # path, with the clearance he wants set by
            # DOGLEG_WANT_GAP_MM. Three legs are the fallback.
            (_st, _sl, _se, _sf, _sphys, _spol,
             _stot, _swhy) = solve_dogleg_shortest(
                pose, target, ZONE_STANDOFF_MM,
                DOGLEG_WANT_GAP_MM, DOGLEG_MIN_GAP_MM)
            _t, _l, _g, _e = solve_dogleg(pose, OBSTACLE_XY, target,
                                          _hard, ZONE_STANDOFF_MM)
            # A THIRD LEG WHEN TWO ARE NOT ENOUGH. With the obstacle on the
            # line to the target, the best two-leg dogleg measured 9-14mm of
            # body clearance across the turn range against an 85mm floor,
            # while a three-leg route reached 211mm. Solve both and take
            # whichever actually leaves more room; only leg 1 is committed
            # either way, and the route is re-solved from the measured pose
            # after every leg.
            _3 = solve_three_leg(pose, target, DOGLEG_MIN_GAP_MM,
                                 ZONE_STANDOFF_MM)
            _3b1, _3l1, _3e1, _3b2, _3l2, _3e2, _3f, _3phys, _3pol = _3
            _2phys = None
            if _e is not None:
                _vx, _vy = target[0] - _e[0], target[1] - _e[1]
                _L = math.hypot(_vx, _vy)
                if _L > ZONE_STANDOFF_MM:
                    _f2 = (_e[0] + _vx / _L * (_L - ZONE_STANDOFF_MM),
                           _e[1] + _vy / _L * (_L - ZONE_STANDOFF_MM))
                    _2phys = worst_physical_gap(
                        [(pose[0], pose[1]), _e, _f2], target)
            if _st is not None and _sphys >= DOGLEG_MIN_GAP_MM:
                print("  SHORTEST TWO-LEG ROUTE - %s" % _swhy)
                print("    turn %+.1f deg, leg %.0fmm -> elbow arena "
                      "(%.0f, %.0f)" % (_st, _sl, _se[0], _se[1]))
                print("    then in to the standoff at arena "
                      "(%.0f, %.0f); total path %.0fmm"
                      % (_sf[0], _sf[1], _stot))
                print("    PHYSICAL body-to-surface gap %.0fmm "
                      "(floor %.0f, asked for %.0f); with the %.0fmm "
                      "zone keep-away scored in, %.0fmm"
                      % (_sphys, DOGLEG_MIN_GAP_MM,
                         DOGLEG_WANT_GAP_MM, MARKER_KEEP_MM, _spol))
                if _sphys < DOGLEG_WANT_GAP_MM:
                    print("    NOTE: this is under the %.0fmm asked "
                          "for. Measured drift is about 105mm per "
                          "metre, so there is %.0fmm of real margin."
                          % (DOGLEG_WANT_GAP_MM, _sphys - 75.0))
                _ask = _st / TURN_DELIVER_RATIO
                if TURN1_BIAS_DEG:
                    # OPERATOR BIAS, in the direction of the turn so it
                    # always widens rather than flipping or shrinking.
                    _b1 = math.copysign(TURN1_BIAS_DEG,
                                        _ask if _ask else 1.0)
                    print("    operator bias %+.1f deg on the first "
                          "turn: %+.1f -> %+.1f"
                          % (_b1, _ask, _ask + _b1))
                    _ask += _b1
                print("    asking for %+.1f deg to land on %+.1f - "
                      "this turn delivers about %.0f%% of what it is "
                      "asked" % (_ask, _st, TURN_DELIVER_RATIO * 100.0))
                brg = R.ang_diff_deg(pose[2] + _ask, 0.0)
                seg = _sl
                nxt = _se
                abeam_leg = True
                no_hunt = True
                # CARRY THE VALIDATED SECOND LEG. leg 2 used to ask
                # Nav2 for a fresh corner and throw this away, which
                # is how a route proven at 120mm turned into a leg
                # that tripped the safety floor on the obstacle.
                _dogleg_standoff = _sf
            elif _3b1 is not None and (_2phys is None or _3phys > _2phys):
                print("  THREE-LEG route solved - it leaves more room than "
                      "the two-leg dogleg (%s vs %.0fmm of BODY clearance)"
                      % ("no dogleg" if _2phys is None
                         else "%.0fmm" % _2phys, _3phys))
                print("    leg 1  turn %+.1f deg  %.0fmm -> arena (%.0f, %.0f)"
                      % (R.ang_diff_deg(_3b1, pose[2]), _3l1,
                         _3e1[0], _3e1[1]))
                print("    leg 2  turn %+.1f deg  %.0fmm -> arena (%.0f, %.0f)"
                      % (R.ang_diff_deg(_3b2, _3b1), _3l2, _3e2[0], _3e2[1]))
                print("    leg 3            -> standoff arena (%.0f, %.0f)"
                      % (_3f[0], _3f[1]))
                print("    worst BODY-to-surface gap %.0fmm (floor %.0f); "
                      "with the %.0fmm zone keep-away scored in, %.0fmm"
                      % (_3phys, DOGLEG_MIN_GAP_MM, MARKER_KEEP_MM, _3pol))
                if _3pol < 0.0:
                    print("    NOTE: this route enters a zone's %.0fmm "
                          "keep-away by %.0fmm. That is POLICY, not a "
                          "collision - the physical gap above is the physics."
                          % (MARKER_KEEP_MM, -_3pol))
                _ask3 = R.ang_diff_deg(_3b1, pose[2]) / TURN_DELIVER_RATIO
                print("    COMMITTING LEG 1 ONLY, then re-solving from the "
                      "pose actually reached. Asking %+.1f deg to land on "
                      "%+.1f." % (_ask3, R.ang_diff_deg(_3b1, pose[2])))
                brg = R.ang_diff_deg(pose[2] + _ask3, 0.0)
                seg = _3l1
                nxt = _3e1
                abeam_leg = True
                no_hunt = True
            elif _t is None:
                print("  no dogleg clears the obstacle from here; falling "
                      "back to the planner corner")
            else:
                _ask = _t / TURN_DELIVER_RATIO
                print("  DOGLEG solved: turn %+.1f, leg %.0fmm -> elbow arena "
                      "(%.0f, %.0f), then in to %s"
                      % (_t, _l, _e[0], _e[1], label))
                print("    worst BODY clearance to ANY hazard: %.0fmm "
                      "(obstacle at arena (%.0f, %.0f), and every marker "
                      "that is not %s)"
                      % (_g, OBSTACLE_XY[0], OBSTACLE_XY[1], label))
                if _g < DOGLEG_COMFORT_GAP_MM:
                    print("    NARROW: %.0fmm is under the %.0fmm this arena "
                          "wants. The safety floor trips at 75mm, so there "
                          "are %.0fmm to play with - and the measured "
                          "position drift on a leg this long is about 105mm. "
                          "If it clips something, that is why."
                          % (_g, DOGLEG_COMFORT_GAP_MM, _g - 75.0))
                print("    asking for %+.1f deg to land on %+.1f - this turn "
                      "delivers about %.0f%% of what it is asked"
                      % (_ask, _t, TURN_DELIVER_RATIO * 100.0))
                brg = R.ang_diff_deg(pose[2] + _ask, 0.0)
                seg = _l
                nxt = _e
                abeam_leg = True
                no_hunt = True
        if leg == 1 and not abeam_leg and abs(
                R.ang_diff_deg(brg, pose[2])) < MIN_FIRST_TURN_DEG:
            g = n_grid_of(n)
            ob_arena_brg = None
            if n.scan is not None:
                ob = R.obstacle_bearing_mm(
                    n.scan.ranges, n.scan.angle_min, n.scan.angle_increment,
                    n.scan.range_max)
                if ob:
                    ob_arena_brg = pose[2] + ob[0]

            def clear(c):
                if g is None:
                    return False
                return g.line_clear(arena_to_map(pose[0], pose[1]),
                                    arena_to_map(c[0], c[1]),
                                    CORRIDOR_HALF_MM / 1000.0)

            wnxt, wbrg, extra = R.widen_turn(
                pose, nxt, MIN_FIRST_TURN_DEG, clear, ob_arena_brg)
            if wnxt is None:
                print("  REFUSING TO DRIVE: no heading at or beyond %.0f "
                      "degrees is clear, and the operator requires the first "
                      "turn to be a real detour. Nothing has moved."
                      % MIN_FIRST_TURN_DEG)
                return False
            nxt, brg = wnxt, wbrg
            seg = math.hypot(nxt[0] - pose[0], nxt[1] - pose[1])
            # SIZE THE LEG BY WHAT IT MUST CLEAR, not by the corner the planner
            # picked for a much gentler turn. Inheriting that length and
            # swinging it round to 45 degrees sent the rover 444mm sideways to
            # clear a ~100mm offset, and made turn 2 an 80 degree crank.
            t = abs(math.sin(math.radians(R.ang_diff_deg(brg, pose[2]))))
            if t > 0.05:
                want = max(DETOUR_MIN_LEG_MM, DETOUR_LATERAL_MM / t)
                if want < seg:
                    print("  leg shortened %.0f -> %.0fmm: %.0fmm of lateral "
                          "clearance is all this detour needs"
                          % (seg, want, DETOUR_LATERAL_MM))
                    seg = want
                    nxt = (pose[0] + seg * math.cos(math.radians(brg)),
                           pose[1] + seg * math.sin(math.radians(brg)))
            print("  widened to a real detour: arena (%.0f, %.0f), %.0fmm at "
                  "bearing %+.1f (turn %+.1f, %.0f deg past the minimum)"
                  % (nxt[0], nxt[1], seg, brg,
                     R.ang_diff_deg(brg, pose[2]), extra))

        # VALIDATE THE CORNER AGAINST REAL HAZARDS - EVERY LEG, not just
        # leg 1. The dogleg solver already checks its own elbow; nothing
        # checked leg 2+'s Nav2 corner at all before this, which is why
        # leg 2/3 kept ending up pinned or aborting near the obstacle even
        # after leg 1 was fixed (run-132 leg 3: 27mm; run-134 leg 2: ran
        # out of turn budget still short, deep in near-obstacle rejects).
        # Nav2's BEARING is trusted as the shape of its avoidance; only the
        # LENGTH it cut the corner at is second-guessed here.
        if not abeam_leg:
            _cg = worst_physical_gap([(pose[0], pose[1]), nxt], target)
            if _cg < DOGLEG_MIN_GAP_MM:
                print("  planner corner is only %.0fmm of physical "
                      "clearance (floor %.0f) - looking for a safer "
                      "length on the same heading before turning"
                      % (_cg, DOGLEG_MIN_GAP_MM))
                _sl, _sg = safe_leg_for_bearing(
                    pose, brg, target, DOGLEG_MIN_GAP_MM, seg)
                if _sl is not None:
                    print("    shortening %.0f -> %.0fmm keeps %.0fmm "
                          "clear" % (seg, _sl, _sg))
                    seg = _sl
                    nxt = (pose[0] + seg * math.cos(math.radians(brg)),
                          pose[1] + seg * math.sin(math.radians(brg)))
                else:
                    print("    REFUSING TO DRIVE: nothing on this "
                          "heading clears %.0fmm, not even close in - "
                          "stopping rather than turning toward it"
                          % DOGLEG_MIN_GAP_MM)
                    return False
        # CAP THE TURN. A leg needing more than MAX_LEG_TURN_DEG is taken as
        # a bounded turn plus a short step; the next iteration re-plans from
        # there. See MAX_LEG_TURN_DEG.
        _need = R.ang_diff_deg(brg, pose[2])
        if abs(_need) > MAX_LEG_TURN_DEG:
            _new = pose[2] + math.copysign(MAX_LEG_TURN_DEG, _need)
            print("  turn %+.1f deg exceeds the %.0f deg cap - turning %+.1f "
                  "and re-planning after a short step (the chassis arcs, so a "
                  "big turn also walks the body sideways)"
                  % (_need, MAX_LEG_TURN_DEG,
                     math.copysign(MAX_LEG_TURN_DEG, _need)))
            brg = R.ang_diff_deg(_new, 0.0)
            # Not pointing where the planner wanted, so do not drive the whole
            # planned distance along the wrong bearing.
            seg = min(seg, MAX_CAPPED_LEG_MM)

        capped = clamp_to_arena(pose, brg, seg)
        if capped < seg - 1.0:
            print("  leg shortened %.0f -> %.0fmm so it ends inside the arena"
                  % (seg, capped))
            seg = capped
        if seg <= 0.0:
            print("  every length on this bearing ends outside the arena")
            return False
        ok, _ = n.turn_to(brg, "Turn %d" % leg)
        if not ok:
            return False
        if abeam_leg:
            # RE-SOLVE THE LEG FROM THE HEADING ACTUALLY REACHED.
            #
            # Operator, 2026-09-02: "it underturned on the first turn." It
            # always does - run-094 asked +40, TURN_TRIM cut it to +37.2, and
            # the loop delivered +35.1 inside its tolerance. The ask is now
            # scaled by TURN_DELIVER_RATIO to compensate, but compensation is
            # never exact, and the turn also ARCS the body (run-092: a +48.7
            # turn moved the rover 76mm back and right). So the leg length is
            # re-solved here against the real heading and the real position,
            # by the same optimiser that chose them.
            _p2 = n.here()
            if _p2 is None:
                print("  no pose after the turn; driving the planned leg")
                abeam_leg = False
            else:
                _hard = LIDAR_TO_SIDE_MM + OBSTACLE_RADIUS_MM
                _l2, _g2, _e2 = best_leg_for_heading_shortest(
                    _p2, _p2[2], target, ZONE_STANDOFF_MM,
                    DOGLEG_WANT_GAP_MM, DOGLEG_MIN_GAP_MM)
                if _l2 is None:
                    print("  asked %+.0f and got %+.0f, and no leg on that "
                          "heading clears the obstacle - driving the planned "
                          "leg and re-planning after it"
                          % (R.ang_diff_deg(brg, pose[2]),
                             R.ang_diff_deg(_p2[2], pose[2])))
                    abeam_leg = False
                else:
                    print("  asked %+.1f deg and got %+.1f; re-solved the leg "
                          "off THAT heading: %.0fmm -> elbow arena "
                          "(%.0f, %.0f), worst clearance %.0fmm"
                          % (R.ang_diff_deg(brg, pose[2]),
                             R.ang_diff_deg(_p2[2], pose[2]),
                             _l2, _e2[0], _e2[1], _g2))
                    _pts = [(_p2[0], _p2[1]), _e2]
                    _vx = target[0] - _e2[0]
                    _vy = target[1] - _e2[1]
                    _L = math.hypot(_vx, _vy)
                    if _L > ZONE_STANDOFF_MM:
                        _pts.append((_e2[0] + _vx/_L*(_L - ZONE_STANDOFF_MM),
                                     _e2[1] + _vy/_L*(_L - ZONE_STANDOFF_MM)))
                    _phys = worst_physical_gap(_pts, target)
                    print("    physical clearance to the nearest thing: "
                          "%.0fmm (safety floor trips at 75); margin beyond "
                          "the %.0fmm zone keep-away: %.0fmm"
                          % (_phys, MARKER_KEEP_MM, _g2))
                    if _phys < DOGLEG_MIN_GAP_MM:
                        # Too tight to start. The floor is a corridor
                        # FLOOR_HALF_MM either side of the nose, so this leg
                        # would abort partway - which is worse than turning
                        # further now, because it leaves the rover beside the
                        # obstacle with the whole plan to redo.
                        print("    only %.0fmm of clearance, and the safety "
                              "floor needs %.0f - turning further rather "
                              "than starting a leg that will abort"
                              % (_g2, DOGLEG_MIN_GAP_MM))
                        _fix = None
                        _extra = DOGLEG_TURN_STEP
                        while _extra <= 25.0:
                            for _sg in (1.0, -1.0):
                                _hh = _p2[2] + _sg * _extra
                                _l3, _g3, _e3 = best_leg_for_heading_shortest(
                                    _p2, _hh, target, ZONE_STANDOFF_MM,
                                    DOGLEG_WANT_GAP_MM, DOGLEG_MIN_GAP_MM)
                                if _l3 is not None and _g3 >= DOGLEG_MIN_GAP_MM:
                                    _fix = (_hh, _l3, _g3, _e3)
                                    break
                            if _fix:
                                break
                            _extra += DOGLEG_TURN_STEP
                        if _fix is None:
                            print("    no heading within 25 deg clears it "
                                  "either; driving the planned leg and "
                                  "re-planning after it")
                            abeam_leg = False
                        else:
                            _hh, _l3, _g3, _e3 = _fix
                            print("    %+.1f deg more gets %.0fmm; turning "
                                  "again to %+.1f"
                                  % (R.ang_diff_deg(_hh, _p2[2]), _g3, _hh))
                            _ok2, _ = n.turn_to(
                                R.ang_diff_deg(_hh, 0.0), "Turn %d (again)"
                                % leg)
                            _p3 = n.here()
                            if not _ok2 or _p3 is None:
                                print("    second turn failed; driving the "
                                      "planned leg")
                                abeam_leg = False
                            else:
                                _l4, _g4, _e4 = best_leg_for_heading_shortest(
                                    _p3, _p3[2], target, ZONE_STANDOFF_MM,
                                    DOGLEG_WANT_GAP_MM, DOGLEG_MIN_GAP_MM)
                                if _l4 is None:
                                    abeam_leg = False
                                else:
                                    print("    now %+.1f deg, leg %.0fmm, "
                                          "clearance %.0fmm"
                                          % (R.ang_diff_deg(_p3[2], pose[2]),
                                             _l4, _g4))
                                    seg, pose, brg = _l4, _p3, _p3[2]
                    if abeam_leg and _g2 >= DOGLEG_MIN_GAP_MM:
                        seg = _l2
                        pose = _p2
                        brg = _p2[2]
        # Where the target sits in the rover's frame once it has turned onto
        # the detour bearing. drive() rolls this forward by distance travelled
        # to decide whether the obstacle has actually been passed.
        _tb = R.ang_diff_deg(R.bearing_deg((pose[0], pose[1]), target), brg)
        _tr = math.hypot(target[0] - pose[0], target[1] - pose[1])
        # END THIS LEG ZONE_ARRIVE_MM FROM THE VASE THE LIDAR SEES.
        # Every standoff here is measured from hardcoded M2, which sits
        # ~255mm beyond the real vase, so a 300mm standoff was really
        # asking for ~45mm and run-168 made contact. Only shortens, and
        # only when the LiDAR actually saw the zone.
        if dock:
            _vase = observed_zone_xy(target)
            if _vase is not None:
                _dv = math.hypot(_vase[0] - pose[0], _vase[1] - pose[1])
                # AIM PAST THE STANDOFF BY THE SLACK. The drive coasts
                # after the cut, so aiming exactly at ZONE_ARRIVE_MM
                # lands well inside it - 169mm on a 312mm target in
                # run-172, which is under the turn floor.
                _room = _dv - ZONE_ARRIVE_MM - ZONE_ARRIVE_SLACK_MM
                if _room < seg:
                    print("    the vase is %.0fmm away and the stop is "
                          "%.0fmm from it (+%.0fmm for coast), so this "
                          "leg is %.0fmm not %.0fmm"
                          % (_dv, ZONE_ARRIVE_MM, ZONE_ARRIVE_SLACK_MM,
                             max(40.0, _room), seg))
                    seg = max(40.0, _room)
                    # AND NO HUNT ON IT. With stop_when_clear_of set,
                    # drive()'s hard_max is distance * 2.0 and the clearance
                    # hunt may extend the leg - run-175 asked 530mm and
                    # delivered 640mm, "hunted+carried 251", finishing 172mm
                    # from M2 instead of 312mm. Hunting for a spot where the
                    # obstacle goes abeam is right on a detour leg and wrong
                    # on the last leg into the zone, where the distance IS
                    # the point. Only ever set on a docking leg the clamp
                    # actually shortened, so detour legs are untouched.
                    if not no_hunt:
                        print("    and no clearance hunt on it - this leg's "
                              "length is the standoff, not a suggestion")
                    no_hunt = True
        # How far the arena permits on this bearing, so the clearance hunt
        # cannot extend the leg out of bounds.
        _arena_max = clamp_to_arena(pose, brg, seg * 2.0)
        if no_hunt:
            # NO CLEARANCE HUNT on this leg. hard_max is distance*2.0 whenever
            # stop_when_clear_of is set, and that is the ENTIRE run-091
            # overshoot: 458mm asked, "cut at 308, hunted+carried 546", 854mm
            # driven, leg 2 begun 380mm off the planned corner. The leg now
            # ends where it was told to, which is level with the obstacle.
            # drive() is accurate when it is not hunting - run-092 Move 2 put
            # 590mm on a 599mm request.
            ok, moved, reason = n.drive(seg, "Move %d" % leg,
                                        max_mm=min(seg, _arena_max))
        else:
            ok, moved, reason = n.drive(seg, "Move %d" % leg,
                                        stop_when_clear_of=True,
                                        clear_to=(_tb, _tr),
                                        max_mm=_arena_max)
        if legs_out is not None and moved > 40.0:
            legs_out.append((brg, moved))
        # A LEG THAT FINISHED AT THE STANDOFF HAS ARRIVED. With the
        # 312mm clamp above, Move 2 now ends normally rather than on a
        # guard, and every arrival test below only runs on a FAILED
        # leg - so a correct approach would fall through to the dock
        # pass, sit 567mm from hardcoded M2 (312 + the 255mm offset),
        # miss the 450mm window, and end on "driving legs are used
        # up" having stopped in exactly the right place.
        if ok and dock:
            _vase = observed_zone_xy(target)
            if _vase is not None:
                _fin = n.here() or pose
                _dv = math.hypot(_vase[0] - _fin[0],
                                 _vase[1] - _fin[1])
                if _dv <= ZONE_ARRIVE_MM + ZONE_ARRIVE_TOL_MM:
                    print("  ARRIVED at %s: %.0fmm from the vase "
                          "(asked to stop at %.0f)"
                          % (label, _dv, ZONE_ARRIVE_MM))
                    return True
        # STOPPING ON THE TARGET ZONE IS ARRIVAL, whatever stopped it.
        # The vase is a physical object, so every forward guard stops
        # for it just as it would for an obstacle: run-160 ended on the
        # SAFETY FLOOR at 196mm, run-168 on FRONT_STOP at 274mm, and
        # both were the standoff. Checking only one of those reasons
        # sent run-168 into a re-plan and a servo face-up against a
        # vase already at zero clearance, and it finished without
        # spraying having arrived. Judged against the vase the LiDAR
        # sees, not hardcoded M2, which is ~255mm further on.
        if not ok and dock:
            _here = n.here() or pose
            _arr, _d, _off = blocked_by_target_zone(_here, target)
            if _arr:
                print("  this leg stopped on %s ITSELF - %.0fmm from "
                      "the vase, %.0f deg off the nose (%s). That is "
                      "the standoff, not a failed leg."
                      % (label, _d, _off, reason))
                return True
        if not ok and "obstacle" in reason:
            print("  the leg stopped early on an obstacle; re-planning")
        elif not ok:
            print("  leg failed: %s" % reason)
            return False
    print("  gave up after %d driving legs" % MAX_LEGS)
    return False



def retrace(n, legs):
    """Go home BACKWARDS, along the path that was just driven.

    OPERATOR REQUIREMENT: "2 STRONG turns, 2 movement, and REVERSE/BACKWARDS
    going back."

    It is also the right thing mechanically. Turning round to drive home
    forwards costs a ~180 degree turn taken in the tightest corner of the
    arena, and this chassis ARCS - a half turn translates the body a couple of
    hundred millimetres, which is how it ended up outside the arena on an
    earlier run. Reversing needs NO large turn at all: the rover is already
    pointing along the last leg, so it simply backs down it.

    Each leg is reversed in the order it was driven, backwards. Between legs
    the rover squares onto the previous leg's heading, which is a small turn,
    not a reversal. The LiDAR watches the REAR corridor throughout - the
    scanner is 360 degrees, so backing up blind was never necessary.
    """
    if not legs:
        print("  no outbound legs recorded - nothing to retrace")
        return False
    print("  retracing %d leg(s) in reverse, backwards" % len(legs))
    ok_all = True
    for i, (bearing, dist) in enumerate(reversed(legs), 1):
        dist *= RETRACE_EXTRA
        if i == 1 and dist < POST_SPRAY_MIN_MM:
            print("     first leg raised %.0f -> %.0fmm (90cm after the spray)"
                  % (dist, POST_SPRAY_MIN_MM))
            dist = POST_SPRAY_MIN_MM
        pose = n.here()
        if pose is None:
            return False
        err = R.ang_diff_deg(bearing, pose[2])
        print("")
        print("     (%.0fmm outbound x%.2f)" % (dist / RETRACE_EXTRA,
                                                 RETRACE_EXTRA))
        print("  -- retrace %d/%d: reverse %.0fmm along bearing %+.1f"
              % (i, len(legs), dist, bearing))
        if abs(err) > TURN_TOL_DEG:
            okt, _ = n.turn_to(bearing, "square up to retrace leg %d" % i)
            if not okt:
                print("     could not square up; stopping the retrace")
                return False
        # a reverse leg has no more business ending outside the arena than a
        # forward one. The retrace ran out to y = -259 on 2026-08-26.
        capped = clamp_to_arena(pose, bearing + 180.0, dist)
        if capped < dist - 1.0:
            print("     shortened %.0f -> %.0fmm to stay inside the arena"
                  % (dist, capped))
            dist = capped
        if dist <= 0.0:
            print("     no reverse length stays inside the arena")
            return False
        if not n.back_out(dist):
            got = getattr(n, "_last_back_mm", 0.0)
            frac = got / dist if dist > 0 else 0.0
            why = getattr(n, "_last_back_reason", "")
            blocked = ("behind" in why) or ("FLOOR" in why)
            if frac >= RETRACE_OK_FRACTION or blocked:
                # Substantially done, OR stopped by something behind us. The
                # comment below is the whole argument and it does not depend
                # on the fraction: the NEXT leg turns onto a different
                # bearing, so whatever blocked the rear is very likely not in
                # the way there. run-066 did 67% of a leg, was stopped by a
                # real object at 295mm, abandoned the whole retrace over it,
                # and then got lost replanning - while sitting 161mm from
                # HOME. Only a genuine fault (stall, stale ticks, timeout)
                # should end the unwind.
                if blocked and frac < RETRACE_OK_FRACTION:
                    print("     stopped at %.0f%% by something behind (%s) - "
                          "the next leg is a different bearing, continuing "
                          "the retrace" % (frac * 100.0, why))
                else:
                    print("     stopped %.0fmm short (%.0f%% of the leg) - "
                          "close enough, continuing the retrace"
                          % (dist - got, frac * 100.0))
            else:
                print("     the reverse leg did not complete (%.0fmm of "
                      "%.0fmm, %.0f%%) - abandoning the retrace"
                      % (got, dist, frac * 100.0))
                ok_all = False
                break
    return ok_all


def spray(ms=3000):
    """waterd owns the ESP32-S3 serial port. Never open it directly."""
    try:
        print("  spray: %dms" % ms)
        r = _waterd("/spray?ms=%d" % ms, method="POST")
        print("  waterd: %s" % json.dumps(r)[:200])
        time.sleep(ms / 1000.0 + 1.0)
        print("  water status: %s" % json.dumps(_waterd("/status"))[:200])
        return True
    except Exception as e:
        print("  spray FAILED: %s" % e)
        return False


class _Tee(object):
    """Everything printed also goes to a file. Unbuffered, so a killed run
    still leaves its log. An entire run's record was lost to a /dev/null
    redirect once; once was enough."""

    def __init__(self, path):
        self.f = io.open(path, "w", encoding="utf-8")
        self.out = sys.stdout

    def write(self, d):
        self.out.write(d)
        try:
            self.f.write(d)
            self.f.flush()
        except Exception:
            pass

    def flush(self):
        self.out.flush()
        try:
            self.f.flush()
        except Exception:
            pass


def _start_log():
    d = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")
    try:
        os.makedirs(d)
    except OSError:
        pass
    n = 1
    while os.path.exists(os.path.join(d, "run-%03d.log" % n)):
        n += 1
    p = os.path.join(d, "run-%03d.log" % n)
    sys.stdout = _Tee(p)
    print("logging this run to %s" % p)
    return p


def main():
    _start_log()
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", action="store_true", help="actually drive")
    ap.add_argument("--plan", action="store_true", help="plan, do not move")
    ap.add_argument("--planner", default="ThetaStar",
                    help="ThetaStar (any-angle, default) or GridBased")
    ap.add_argument("--no-spray", action="store_true")
    ap.add_argument("--no-return", action="store_true",
                    help="stop at the zone, do not drive home")
    ap.add_argument("--target", default="M2", help="M1, M2 or HOME")
    ap.add_argument("--scripted", action="store_true",
                    help="the operator's literal M2 choreography, "
                    "not the A*/dogleg solver. M2 only.")
    a = ap.parse_args()
    if a.target.upper() not in TARGETS:
        print("unknown target %r - use M1, M2 or HOME" % a.target)
        return 2
    target = TARGETS[a.target.upper()]

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n = Route()
    n.pump(1.5)
    rc = 1
    drove = False
    try:
        if not preflight(n, target, a.target.upper()):
            print("")
            print("PRE-FLIGHT FAILED - not moving.")
            return 1
        print("")
        print("PRE-FLIGHT OK")
        if not (a.plan or a.run):
            print("(pre-flight only. --plan to plan, --run to drive.)")
            return 0

        pose = n.here()
        if a.run:
            _off = math.hypot(pose[0] - HOME[0], pose[1] - HOME[1])
            if _off > MISSION_START_TOL_MM:
                print("")
                print("REFUSING TO DRIVE: %.0fmm from HOME (limit "
                      "%.0f)." % (_off, MISSION_START_TOL_MM))
                print("  A mission must start SQUARE IN THE START "
                      "BOX, not wherever a previous run happened "
                      "to stop. run-118 launched 644mm from HOME "
                      "and turned the wrong way as a result.")
                print("  Put the rover back in the box and run "
                      "reanchor.sh, then try again.")
                return 1
        if a.scripted:
            if a.target.upper() != "M2":
                print("--scripted is M2 only")
                return 2
            if not a.run:
                print("")
                print("(pre-flight only for --scripted; add --run "
                      "to drive.)")
                return 0
            print("")
            if not n.arm(True):
                print("  could not arm")
                return 1
            drove = True
            ok = run_m2_scripted(n, do_spray=not a.no_spray)
            n.arm(False)
            return 0 if ok else 1
        print("")
        print("PLAN")
        n.clear_costmaps()
        _goal = plannable_goal(pose, target)
        if _goal != target:
            print("  planning to the %.0fmm standoff at arena "
                  "(%.0f, %.0f) - the zone itself is outside the "
                  "costmap" % (ZONE_STANDOFF_MM, _goal[0], _goal[1]))
        path = n.plan((pose[0], pose[1]), _goal, a.planner)
        if not path:
            return 1
        g = n.grid()
        if g is None:
            print("  WARNING: no costmap arrived, so shortcuts cannot be "
                  "verified; using the raw A* path as-is")
        short = R.shortcut_path(path, g, CORRIDOR_HALF_MM / 1000.0)
        wps = [map_to_arena(x, y) for x, y in short]
        print("  A* returned %d poses -> %d corners after string-pulling"
              % (len(path), len(wps)))
        _turns = list(R.turns_in(
            [(x / 1000.0, y / 1000.0) for x, y in wps], pose[2]))
        for i, (turn, move, xy) in enumerate(_turns, 1):
            print("  Turn %d %+7.1f deg   Move %d %6.0fmm  -> arena (%.0f, %.0f)"
                  % (i, turn, i, move * 1000.0,
                     xy[0] * 1000.0, xy[1] * 1000.0))
        # THE REAL LEG-1 TURN, if the direct line stays blocked. Nav2's
        # first corner above is what a CLEAR path would use; go_to's
        # leg==1 branch overrides it with this solver whenever OBSTACLES
        # is non-empty, which the printout above never reflected - the
        # preview said +30 while the drive actually turned +58.
        if OBSTACLES:
            _dt, _dl, _de, _df, _dphys, _dpol, _dtot, _dwhy = (
                solve_dogleg_shortest(pose, target, ZONE_STANDOFF_MM,
                                     DOGLEG_WANT_GAP_MM,
                                     DOGLEG_MIN_GAP_MM))
            if _dt is not None:
                print("  (an obstacle is present - leg 1 will ACTUALLY "
                      "turn %+.1f deg, not the %+.1f deg Turn 1 above - "
                      "%s)"
                      % (_dt, _turns[0][0] if _turns else 0.0, _dwhy))
        if not a.run:
            print("")
            print("(--plan only, nothing moved.)")
            return 0

        print("")
        print("DRIVE")
        if not n.arm(True):
            print("  could not arm")
            return 1
        drove = True

        legs = []
        if not go_to(n, target, a.target.upper(), a.planner, dock=True,
                     legs_out=legs):
            print("")
            print("OUTBOUND FAILED")
            # GO HOME ANYWAY. This used to return immediately, leaving
            # the rover stranded wherever it stopped - which is why it
            # had to be physically carried back to the box after every
            # failed run on 2026-09-03. A failed outbound is exactly
            # when getting home matters most. dock=False: HOME is not a
            # zone to dock on. The exit code still reports the mission
            # as failed; this only tries to leave the rover somewhere
            # useful rather than mid-arena.
            print("")
            print("RETURNING HOME anyway, so the rover is not left "
                  "stranded mid-arena")
            try:
                if go_to(n, HOME, "HOME", a.planner, dock=False):
                    print("  back at HOME")
                else:
                    print("  could not get all the way home - the end-of-mission back-off and square-up still run below")
            except Exception as _e:
                print("  return home failed: %s" % _e)
            return 1
        print("")
        print("ARRIVED at %s" % a.target.upper())

        if not a.no_spray:
            print("")
            print("SPRAY")
            spray()

        if not a.no_return:
            print("")
            print("RETURN - reversing back along the outbound path")
            retraced = retrace(n, legs)
            # WHERE IS IT, not whether the retrace liked itself. run-171
            # returned success having left the rover 524mm from HOME and
            # 24mm from contact, so this fallback never ran. The retrace
            # reverses blind - a rear floor and nothing else - and once a
            # leg stops short every later leg starts from somewhere the
            # outbound never was. go_to plans FORWARD, which is where the
            # costmap, the clearance solver and the camera all look.
            _hp = n.here()
            _hd = None
            if _hp is not None:
                _hd = math.hypot(HOME[0] - _hp[0], HOME[1] - _hp[1])
            if not retraced or (_hd is not None
                                and _hd > HOME_ARRIVE_TOL_MM):
                print("")
                if _hd is not None:
                    print("  the retrace %s and the rover is %.0fmm from "
                          "HOME (want under %.0f) - planning the rest of "
                          "the way forward"
                          % ("finished" if retraced else "did not finish",
                             _hd, HOME_ARRIVE_TOL_MM))
                else:
                    print("  retrace incomplete - planning the rest of "
                          "the way")
                # MAKE ROOM TO TURN FIRST. A retrace that failed outright
                # has not backed away from the zone at all - run-172's
                # second leg moved 0mm - so the plan below would start
                # from a pose too close to rotate, and its first act is a
                # turn. Reversing is the one always-safe move here: away
                # from the zone just sprayed, the direction the mission
                # wants anyway, and back_out watches the rear itself.
                print("  backing off first so there is room to turn")
                n.back_out(250.0)
                go_to(n, HOME, "HOME", a.planner, dock=False)

            # FACE FORWARDS. The rover arrives home pointing back down the last
            # leg, because it reversed along it. Square it onto the start-box
            # heading so it is ready to run again, and so the next re-anchor
            # does not bake a crooked frame into the whole arena.
            # TOP UP THE REVERSE. The operator's one request on the run
            # that worked: "make it move back more on that last movement
            # backwards home".
            pose = n.here()
            if pose is not None:
                # WHERE ARE WE, REALLY? By the end of a run the odometry has
                # accumulated everything: run-084 finished claiming 465mm from
                # HOME and outside the arena, while the operator measured
                # ~200mm and squarely on the floor. Deciding whether to correct
                # the drift, using the drifted number, is how the correction
                # got skipped entirely - 465 > the 420mm cap, so nothing ran.
                # The obstacle is a surveyed landmark; ask it instead.
                fix = n.pose_from_obstacle()
                if fix is not None:
                    print("")
                    print("  LiDAR fix off the obstacle: odom (%.0f, %.0f) -> "
                          "(%.0f, %.0f), %.0fmm apart - using the fix"
                          % (pose[0], pose[1], fix[0], fix[1], fix[2]))
                    pose = (fix[0], fix[1], pose[2])
                d = math.hypot(pose[0] - HOME[0], pose[1] - HOME[1])
                brg = R.bearing_deg((pose[0], pose[1]), HOME)
                behind = abs(abs(R.ang_diff_deg(brg, pose[2])) - 180.0)
                print("")
                print("  HOME is %.0fmm away, %.0f deg off straight back"
                      % (d, behind))
                if d < HOME_TOPUP_MIN_MM:
                    print("  close enough - no top-up needed")
                elif d > HOME_TOPUP_MAX_MM:
                    print("  %.0fmm is further than a top-up should ever "
                          "close (%.0fmm). Something went wrong earlier in "
                          "the run; not papering over it here."
                          % (d, HOME_TOPUP_MAX_MM))
                else:
                    # SQUARE UP SO HOME IS BEHIND, THEN REVERSE INTO IT.
                    # The last retrace leg gets trimmed by clamp_to_arena, so
                    # the rover stops short ALONG its bearing while whatever
                    # lateral error the outbound accumulated is still there -
                    # a residual at an angle, not one straight back. Widening
                    # the tolerance would only reverse in an increasingly
                    # wrong direction; turning first lands on HOME from any
                    # angle, and the rover still never drives forward here.
                    if behind > TURN_TOL_DEG:
                        away = R.ang_diff_deg(brg + 180.0, 0.0)
                        print("  HOME is %.0f deg off straight back - turning "
                              "to put it directly behind, then reversing"
                              % behind)
                        # THE ONE TURN THAT NEVER CHECKED ITS ROOM. Every other
                        # turn goes through turn_that_fits; this one asked for
                        # the full swing regardless. The chassis ARCS, so
                        # run-081's 130 deg turn walked the body
                        # 2*143*sin(65) = 259mm and finished at y=-70, outside
                        # the arena with no room to back off. Cap it the same
                        # way as the rest: a reverse from a slightly wrong
                        # heading lands near HOME, a turn out of the arena
                        # cannot be recovered from.
                        ph = n.here()
                        if ph is not None:
                            want = R.ang_diff_deg(away, ph[2])
                            use, why = turn_that_fits(ph, want)
                            if why:
                                print("  %s" % why)
                            away = R.ang_diff_deg(ph[2] + use, 0.0)
                        okt, _ = n.turn_to(away, "point away from HOME",
                                           tol=2.0)
                        if not okt:
                            print("  could not square up; leaving it")
                            extra = 0.0
                        else:
                            p2 = n.here()
                            f2 = n.pose_from_obstacle()
                            if f2 is not None:
                                p2 = (f2[0], f2[1], p2[2] if p2 else 0.0)
                            d = math.hypot(p2[0] - HOME[0],
                                           p2[1] - HOME[1]) if p2 else d
                            extra = min(d, HOME_TOPUP_MAX_MM)
                    else:
                        extra = min(d, HOME_TOPUP_MAX_MM)
                    if extra > HOME_TOPUP_MIN_MM:
                        # EVERY other reverse is clamped to the arena; this one
                        # was not, and run-069 used it to reverse from 109mm
                        # from HOME out to x=1026 in a 1000mm arena, finishing
                        # 232mm away and with no room left to back off.
                        ph = n.here()
                        if ph is not None:
                            room = clamp_to_arena(
                                ph, R.ang_diff_deg(ph[2] + 180.0, 0.0), extra)
                            if room < extra - 1.0:
                                print("  top-up shortened %.0f -> %.0fmm to "
                                      "stay inside the arena" % (extra, room))
                                extra = room
                        if extra > HOME_TOPUP_MIN_MM:
                            print("  reversing the remaining %.0fmm" % extra)
                            n.back_out(extra)
                    fin = n.here()
                    if fin:
                        print("  now %.0fmm from HOME"
                              % math.hypot(fin[0] - HOME[0],
                                           fin[1] - HOME[1]))

            print("")
            print("  squaring up to face forwards")
            # Operator, 2026-09-02: "it went home perfectly, BUT STILL
            # FRICKING TURNED LEFT AND DID A 360. HARDCODE IT TO TURN RIGHT
            # UNTIL OBSTACLE IS 0DEGREES IN FRONT OF IT."
            #
            # Clockwise only - no more picking the short way and unwinding it
            # on the next attempt. And it aims at the OBSTACLE on the LiDAR
            # rather than at an odometry heading: run-091 finished this
            # manoeuvre carrying +6.16 deg of accumulated heading bias, so
            # "+90.0" was not actually forward. The obstacle is a real
            # landmark and it does not drift.
            _faced = False
            if OBSTACLE_XY is not None:
                def _ob_bearing():
                    s = n.scan
                    if s is None:
                        return None
                    ob = R.obstacle_bearing_mm(s.ranges, s.angle_min,
                                               s.angle_increment, s.range_max)
                    return None if ob is None else ob[0]

                _faced = n.servo_face(_ob_bearing, "the obstacle", 3.0,
                                      sense=-1)
                if not _faced:
                    print("  could not put the obstacle dead ahead; falling "
                          "back to the odometry heading")
            if not _faced:
                _p = n.here()
                if _p is not None:
                    _want = R.ang_diff_deg(HOME_HEADING_DEG, _p[2])
                    _use, _why = turn_that_fits(_p, _want)
                    if _why:
                        print("  %s" % _why)
                    n.turn_to(R.ang_diff_deg(_p[2] + _use, 0.0),
                              "face forwards", tol=2.0)
                else:
                    n.turn_to(HOME_HEADING_DEG, "face forwards", tol=2.0)
            fin = n.here()
            print("")
            print("finished at arena (%.0f, %.0f), %.0fmm from HOME"
                  % (fin[0], fin[1],
                     math.hypot(fin[0] - HOME[0], fin[1] - HOME[1])))
        rc = 0
    finally:
        # END BACK-OFF (always). Runs on success, on failure and on a stop -
        # "done with the mission" includes being stopped. BEFORE the disarm,
        # because a disarmed bridge ignores every wheel command and this would
        # otherwise silently do nothing.
        try:
            n.stop()
            if not drove:
                raise RuntimeError("did not drive (plan/pre-flight only) - no back-off")
            if STOPPED_BY_OPERATOR:
                raise RuntimeError("stopped by the operator - no back-off")
            print("")
            # CLAMP TO THE ARENA. run-064 finished the return already 142mm
            # outside, then backed off 150mm more and ended at x=1240 - a
            # quarter of a metre beyond a 1000mm arena. Backing "off" must
            # never be backing further out.
            want_back = END_BACKOFF_MM
            hb = n.here()
            if hb is not None:
                th = math.radians(hb[2])
                room = clamp_to_arena(hb, R.ang_diff_deg(hb[2] + 180.0, 0.0),
                                      END_BACKOFF_MM)
                if room < END_BACKOFF_MM - 1.0:
                    print("  back-off limited to %.0fmm of %.0fmm: the arena "
                          "edge is behind us" % (max(0.0, room), END_BACKOFF_MM))
                    want_back = max(0.0, room)
            if want_back < MIN_LEG_MM:
                raise RuntimeError(
                    "no room to back off without leaving the arena")
            print("  end of mission: backing off %.0fmm" % want_back)
            n.arm(True)
            moved_back = n.back_out(want_back)
            print("  end back-off %s" % ("done" if moved_back else
                                         "did not complete"))
            here = n.here()
            if here is not None:
                off = R.ang_diff_deg(HOME_HEADING_DEG, here[2])
                print("  final pose arena (%.0f, %.0f) heading %+.1f "
                      "(%+.0f deg off forward)"
                      % (here[0], here[1], here[2], off))
        except Exception as e:
            # Never let a failed back-off hide why the mission actually ended.
            print("  end back-off skipped/failed: %s" % e)

        # ------------------------------------------------------------------
        # FACING FORWARD IS NOT PART OF THE BACK-OFF. run-086 finished at
        # heading +124.5 - 34.5 deg off - because it needed -135, was capped
        # at MAX_LEG_TURN_DEG, and the retry loop that exists for exactly this
        # sat INSIDE the back-off's try. The back-off raised "no room to back
        # off without leaving the arena", the except swallowed it, and the
        # retries never ran. The operator saw a rover that turned partway and
        # stopped. Retrying is cheap, costs no travel, and is the last thing
        # the operator looks at.
        # SQUARE UP. THIS MUST RUN WHATEVER THE BACK-OFF DID.
        # rover and the room available has changed. The first attempt
        # happens hard against the arena edge, which is the worst place
        # to ask for a big turn.
        # SQUARE UP PROPERLY. One attempt is not enough: turn_that_fits
        # caps the turn by the room to the arena edge, and the chassis
        # ARCS, so each capped turn MOVES the body and changes how much
        # room the next one has. run-065 finished +40 deg off forward
        # after a single capped attempt. Keep going while it is still
        # making progress.
        for attempt in range(2, 5):
            here = n.here()
            if here is None:
                break
            off = R.ang_diff_deg(HOME_HEADING_DEG, here[2])
            if abs(off) <= 3.0:
                print("  square: %+.1f deg off forward - good" % off)
                break
            use, why = turn_that_fits(here, off)
            if abs(use) < 2.0:
                print("  no room left to square up (%+.0f deg off, %s)"
                      % (off, why or "capped to nothing"))
                break
            print("  attempt %d at square: %+.0f deg off forward"
                  % (attempt, off))
            if why:
                print("  %s" % why)
            n.turn_to(R.ang_diff_deg(here[2] + use, 0.0),
                      "face forwards (%d)" % attempt, tol=2.0)

        try:
            n.stop()
            n.arm(False)
        except Exception:
            pass
        try:
            n.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass
    return rc


if __name__ == "__main__":
    signal.signal(signal.SIGINT, lambda *_: sys.exit(130))
    # SIGTERM is what the dashboard STOP sends. Unhandled it kills the process
    # outright - no stop(), no disarm, wheels left commanded until the bridge
    # deadman catches it. Handled, the finally block runs and shuts down
    # properly. It also records that the END was an operator stop, so the
    # end-of-mission back-off is skipped: STOP means stop.
    def _on_term(*_):
        global STOPPED_BY_OPERATOR
        STOPPED_BY_OPERATOR = True
        sys.exit(143)
    signal.signal(signal.SIGTERM, _on_term)
    sys.exit(main())
