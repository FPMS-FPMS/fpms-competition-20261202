#!/usr/bin/env python3
"""ONE TURN AT THE START, THEN ONE CONTINUOUS CURVE TO THE GOAL.

    ~/curve M3            plan and print, move nothing
    ~/curve M3 --go       drive it
    ~/curve M3 --go --face    ...and end facing the marker
    ~/curve 600,700 --go      a raw arena coordinate works too

WHY THIS EXISTS, AND WHY IT IS NOT route_follow.

route_follow drives a plan as STRAIGHT SEGMENTS JOINED BY PIVOTS. That is
accurate - it put M1 within 43-110 mm over eleven consecutive runs - but every
corner is a stop, a turn and a start, and each pivot needs about three bursts
to place because this chassis cannot size a turn in one go (the measured gyro
scale ranged 0.767 to 1.742 across this session's turns). On a 2-segment M3 run
that is roughly fifteen separate little movements, and watching it, it fidgets.

So this follower never pivots mid-route. It turns ONCE, at the start, onto the
path's initial tangent, and then STEERS CONTINUOUSLY all the way to the goal.
The shortest path still comes from Nav2 - this changes how it is DRIVEN, not
what is driven.

THE OFFICIAL TECHNIQUE, AND WHAT IS ACTUALLY INSTALLED HERE.

Nav2's own answer to "make a grid path drivable" is a path smoother, and the
one built for curvature constraints is nav2_constrained_smoother: it runs a
Ceres optimisation over path length, smoothness, obstacle distance and
curvature, with minimum_turning_radius and w_curve enforcing the radius. IT IS
NOT INSTALLED ON THIS ROVER - only nav2_smoother's SimpleSmoother and
SavitzkyGolaySmoother are, and neither is started by nav_up.sh.

Adding smoother_server to nav_up.sh would put another lifecycle node in the
chain that M1 depends on, and if it failed to activate the whole six-node
lifecycle would fail with it - which is exactly how a previous RESET POSE
regression killed every drive. So SimpleSmoother's algorithm runs HERE instead,
in about fifteen lines, on the path Nav2 already returned. It is the same
gradient descent: each interior point is pulled back toward where the planner
put it (w_data) and toward the average of its neighbours (w_smooth), iterated
to convergence. Doing it locally also means it can be checked against the LIVE
scan before anything moves, which a lifecycle node downstream of the planner
cannot be.

Then the path is followed by PURE PURSUIT, the standard curve follower and the
basis of Nav2's own RegulatedPurePursuitController: aim at a point a fixed
distance ahead on the path and command the curvature that would reach it,

    k = 2 * y_local / L^2

with y_local the lookahead point's lateral offset in the rover frame. The
lookahead length is the one tuning knob and it is the proven one: M1's single
fluid motion needed it brought from 1.0 m to 0.28 m before it would hold a
curve - 64 mm, 13 s, zero cusps around an obstacle. Longer than that and it
converges too slowly to stay on a 1.3 x 1.95 m mat; shorter and it oscillates.

WHAT THE CHASSIS WILL AND WILL NOT DO, measured, because it bounds everything:

  - It CRABS rather than arcs: 600 mm forward with 229 mm of sideways travel at
    0.6 deg of rotation. The curve it actually makes is a crab, not a wheel
    arc, and the proven tightest is a 790 mm radius - that cleared an obstacle
    by 246 mm in one fluid motion with zero reversals. R_MIN_MM below is 800.
  - Steering SATURATES: inner duty >= 18 and outer <= 35 caps the difference at
    8.5, so every request of w >= 0.145 produces identical duties. Asking for
    more w does not tighten the curve; only MAX_PWM does. W_MAX of 0.20 is
    therefore already the full available curve and the clamp is honest about it.
  - Its turning radius is ASYMMETRIC - 1334 mm right against 2744 mm left over
    the same 360 mm of travel - which is why no single-radius kinematic planner
    (Hybrid-A*, Dubins, Reeds-Shepp) was used to plan this. The planner stays
    2D and free of a turning model; the follower deals with what the body does.

~/estop stops it. estop also kills drive_node, and nothing else restarts it.
"""
import math
import os
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rclpy                                            # noqa: E402
import route_follow as rf                               # noqa: E402
from geometry_msgs.msg import Twist                     # noqa: E402

V_CURVE = rf.V_FWD            # 0.22 - below this the duty split cannot steer
LOOKAHEAD_MM = 280.0          # proven on M1's one fluid motion (1.0 m failed)
# THE CAP AND THE ACCEPTED RADIUS HAVE TO AGREE, AND THEY DID NOT.
#
# R = V / w. At V_CURVE 0.22 and the old cap of rf.W_MAX = 0.20 the tightest
# curve the follower can ASK FOR is 1100 mm - while make_curve was accepting
# reference curves down to 790 mm because that is what the chassis has been
# measured to drive. So the follower was handed a curve it could not request.
#
# Measured, driving exactly that: w sat pinned at +0.20 for the whole run while
# the lookahead angle grew -10.6 -> +7.4 -> +19.5 -> +30.6 -> +35.4 -> +41.8
# deg. It was not a steering fault or a tracking gain: the command was
# saturated and the rover simply could not turn as hard as its own reference
# path required. It drifted right until the ahead-guard stopped it at 212 mm.
#
# rf.W_MAX is 0.20 because it is the cap for HOLDING A STRAIGHT LINE, where
# more authority only invites oscillation. Carving a curve is a different job.
# The old "every w >= 0.145 gives identical duties" ceiling came from MAX_PWM
# 35; drive_node now reports "pwm cap 100", so the duty split is no longer the
# limit it was.
W_CURVE_MAX = 0.30            # R = 0.22/0.30 = 733 mm, which covers the 790 mm
#                               curve the chassis has actually been measured
#                               driving (246 mm clearance, zero reversals)
R_MIN_MM = 780.0              # and the accepted curve now sits INSIDE that,
#                               so a curve this follower accepts is a curve it
#                               can still ask for with authority in hand
ARRIVE_MM = rf.ARRIVE_MM      # 80
AIM_TOL = 55.0                # NO PIVOT FOR ANYTHING THE CURVE CAN ABSORB.
# It was 6 deg, which meant a robotic little pivot before almost every run. The
# smooth control law converges on heading as it drives, so a turn only has to
# be paid for in place when it is too big to curve out of - and 55 deg of
# heading error costs about 700 mm of arc at the 733 mm this chassis drives,
# which fits inside this arena.
AIM_AHEAD_MM = 500.0          # HOW FAR ALONG THE PATH THE FIRST TURN AIMS.
# It used to aim at the 6th path point - 240 mm along - and that is not where
# the route goes, it is where the planner's first grid step goes. From HOME the
# planner leaves heading almost due north before bending, so the tangent came
# out at 88.1 deg against a nose at 88.0 and the turn was SKIPPED entirely:
# "the one turn: the curve leaves at 88.1 deg, the nose is at 88.0 -> +0.1 deg
# / under 6 deg - the curve absorbs it, not turning". The operator asked for a
# turn first and watched it not turn.
#
# Half a metre of path is long enough to express where the route is actually
# heading - through the lane it has chosen - so the rover makes the real turn
# while standing still, and the curve then only has to hold it.
PIVOT_SWEEP_MM = 200.0        # the radius a BODY CORNER sweeps through while
#                               the rover pivots. The body is a measured 290 mm
#                               wide (half 145) and its length is not measured,
#                               so this is deliberately bigger than the half
#                               width: a corner is further from the centre than
#                               a side is, and swinging one off the carpet is
#                               not a thing to be optimistic about.
#
# WHY THIS EXISTS. Pivoting with part of the body off the mat does not just
# drift, it turns THE WRONG WAY: commanded -112.7 deg (RIGHT) at (110,286),
# where 35 mm of body hung off, and the rover went LEFT, 127.6 -> 162.1, with
# the operator watching. Another pivot at (190,390), 20 mm of margin, travelled
# 49 deg off its own commanded heading with the gyro scale reading 1.742
# against a normal 1.0-1.15. Inside the mat, every pivot all day landed
# 0.3-2.5 deg off. One side's wheels on floor and the others on carpet is a
# scrub across two grips, and the encoders cannot see a wheel that spins
# without biting.
PIVOT_ROOM_EXTRA = 40.0       # aim this far past merely fitting
TRANSLATE_MAX_MM = 420.0
RUNIN_MM = 380.0              # ARRIVE ALREADY FACING THE TARGET.
# The final pivot is the worst motion this chassis makes. Measured in both of
# drive_node's turn modes, in place, on the mat:
#     arc  26/-10 cap 60 : 0.78-1.04 deg/s, 7-15 deg off, ~100 mm of drift
#     spin        cap 100: 1.43-1.45 deg/s, 7-8.5 deg off, 75-125 mm of drift
# Forty degrees costs 22-32 seconds, lands up to 15 deg out, and translates the
# body 100 mm while it is supposed to be turning on the spot. That is the
# four-wheel scrub this chassis has always had - no parameter fixes it, and the
# facing pivot after an otherwise good M3 run left the nose 7.5 deg off M3
# after three attempts and 26 seconds.
#
# But it turns WELL while moving: the curve held its course to single-digit
# millimetres the whole way up the mat. So the last stretch of the path is
# replaced by a straight run-in along the heading the rover is meant to finish
# on. It drives onto the goal already pointing at the marker, and there is no
# pivot left to get wrong.
AVOID_START_MM = 520.0        # start steering away at this much centre room
HARD_STOP_MM = 190.0          # and only stop when it is this close AND boxed
KP_AVOID = 0.26               # how hard to lean away; W_CURVE_MAX is 0.30, so
#                               a full-urgency avoid can use most of the
#                               available authority and still leave the path
#                               terms a say
WRONG_WAY_DEG = 75.0          # lookahead this far off the nose = something is
#                               wrong; stop rather than carve a huge circle
SMOOTH_ITERS = 1000           # SimpleSmoother's own default. 60 was not
#                               enough: the data term held the path on the
#                               planner's zigzag and the result still had
#                               235 mm-radius kinks in it.
SMOOTH_TOL = 0.05             # mm of total movement in a pass = converged
REFINE = 2                    # SimpleSmoother's do_refinement/refinement_num:
#                               run the whole smoothing again on its own output
W_DATA = 0.20                 # SimpleSmoother's defaults, both of them
W_SMOOTH = 0.30
R_DRIVABLE_MM = 780.0        # the tightest sustained curve, measured
# +1 because the lateral response is inverted - see the note in drive_curve.
# Set it to -1.0 to get the textbook differential-drive sign back.
XTRACK_SIGN = +1.0
RESAMPLE_MM = 40.0            # even spacing first, or smoothing pulls hardest
#                               where the planner happened to put points
PRINT_EVERY = 0.7
# ---- HOW FAST THE STEERING ACTUALLY SEES, MEASURED ----------------------
# /scan          10.0 Hz, arriving 1-4 ms after its own stamp
# /imu/data_raw  24.3 Hz
# /rover/arena_pose and /odom  20.0 Hz
#
# The scanner is NOT the limit: 10 Hz is the motor's rotation rate (5000
# measurements/s over 501 rays) with no parameter to raise it, and the data is
# already 1-4 ms old when it lands. The limit was this loop.
#
# The course was differenced over 12 pose samples at 20 Hz - a 0.6 s window,
# so the steering closed on where the rover had been 0.3 s earlier, which at
# 220 mm/s is 66 mm of stale information. Three things change that:
#
#  1. history is keyed on NEW POSES, not loop iterations, so running the loop
#     faster cannot fill it with duplicates of the same pose.
#  2. the window is a TRAVEL DISTANCE, not a sample count, so it is the same
#     0.2 s of lag whatever the loop or pose rate does.
#  3. the measured course is EXTRAPOLATED forward by the gyro's turn rate
#     over that lag. The gyro runs at 24 Hz with a 0.2 deg/min bias, so over
#     a fifth of a second it is as good as truth, and it is the only signal
#     here that knows what the body is doing RIGHT NOW.
# ---- THE SMOOTH CONTROL LAW (Park & Kuipers) ---------------------------
# Nav2's own graceful controller, nav2_graceful_controller, implements this and
# it is the right law for what this rover has to do: it converges to a target
# POSE - position AND heading - as one continuous motion, with no singularity
# and no rotation in place. The heading comes out of the curve instead of being
# bolted on afterwards as a pivot, which matters here because the pivot is the
# single worst motion this chassis makes: measured in both of drive_node's turn
# modes, 40 degrees cost 22-32 s, landed 7-15 deg out, and translated the body
# 75-125 mm while supposedly turning on the spot.
#
# From nav2's smooth_control_law.cpp and ego_polar_coords.hpp (Apache-2.0):
#
#     line_of_sight = atan2(-dY, dX)
#     r     = hypot(dX, dY)
#     phi   = normalize(target_yaw  + line_of_sight)
#     delta = normalize(current_yaw + line_of_sight)
#     prop     = k_delta * (delta - atan(-k_phi * phi))
#     feedback = (1 + k_phi/(1 + (k_phi*phi)^2)) * sin(delta)
#     curvature = -1/r * (prop + feedback)
#
# phi is the target's orientation about the line of sight and delta the
# rover's, so the law steers toward the target AND lines up with how it should
# be met. k_phi 0 degenerates to a plain waypoint follower.
#
# Two deliberate departures, both measured on this rover:
#
#  - the law uses the NOSE heading, and this chassis CRABS - 600 mm forward
#    with 229 mm sideways - so the nose is not the travel direction. Nose-based
#    pure pursuit diverged here (+12.8 -> +20.8 -> +36.6 deg, saturated). The
#    cross-track term is therefore kept alongside the law to absorb the crab,
#    and the course-over-ground estimate still feeds that term.
#  - the linear velocity is NOT scaled down on curvature the way nav2 does.
#    Below about 0.2 m/s the duty split on this chassis stops steering at all
#    and it stalls, so slowing into a curve would lose the very authority the
#    curve needs. Speed only ramps down inside the slowdown radius.
# GAINS CHOSEN AGAINST THIS ARENA'S GEOMETRY, not copied. Swept offline over
# the motion targets a real M3 run actually presents, looking for demands the
# chassis can meet (its tightest measured curve is 780 mm):
#     k_phi 2.0 k_delta 2.0  ->  704, 400, 142 mm   all saturated
#     k_phi 1.5 k_delta 1.5  ->  895, 510, 224 mm
#     k_phi 1.5 k_delta 1.0  -> 1034, 590, 342 mm
# Nav2's own guidance is k_delta around 2 with k_phi non-zero, but its example
# robots turn far tighter than this one. Gentler gains keep the demand inside
# what the body can drive, and the path itself already carries the shape - the
# law's job is to track it smoothly and to land the final heading.
K_PHI = 1.5
K_DELTA = 1.0
MOTION_TARGET_MM = 420.0      # nav2 suggests ~1 m; this arena is 1.3 x 1.95 m
SLOWDOWN_MM = 260.0           # only ramp speed down this close to the goal
V_MIN = 0.20                  # below this it cannot steer, so this is a floor
LOOP_DT = 0.02                # 50 Hz commands, was 20
COURSE_SPAN_MM = 50.0         # ~0.23 s of travel at V_CURVE
COURSE_MIN_MM = 18.0          # below this the angle is noise
GYRO_LEAD = 1.0               # how much of the measured lag to extrapolate
# ---- ONE CONTINUOUS TURN, NOT SIXTEEN LITTLE ONES ----------------------
# route_follow's pivot caps each burst at BURST_MAX_DEG = 8 deg and stops,
# settles and re-reads slam after every one, up to 16 times. A 92 deg turn
# therefore needs twelve or more bursts with about 0.6 s of settling each, and
# measured it took 30-45 s and then RAN OUT OF BURSTS 30.2 deg short:
# "pivot -92.4 deg (RIGHT): 161.6 -> 69.2 / landed 99.4 (30.2 off)". Both
# complaints - too slow, and wrong - come out of that one cap.
#
# This turns ONCE, continuously, closing on the integrated gyro, stops short by
# the measured coast, lets slam settle, and corrects at most once. Two motions
# instead of sixteen. M1's pivot is deliberately left exactly as it is.
#
# The gyro is trustworthy for the DURATION of a turn: its bias is 0.2 deg/min,
# which is nothing over ten seconds. It is the SCALE that varies (0.767-1.742
# measured across one session), so the scale is persisted between runs and
# re-measured against settled slam after every turn.
# MEASURED: IT UNDER-DELIVERS, IT DOES NOT COAST PAST.
#   asked -37.5, target was 31.5 after the coast allowance, body did -27.8
#   asked  -9.7, target was  6.3 after the coast allowance, body did  -5.5
# Both short of even the reduced target, so subtracting 6 deg of coast was
# making a turn that already fell short fall further short - it landed 4.2 deg
# off after two attempts and gave up. The coast allowance is now nominal and
# the learned gyro scale does the work; it is saved between runs and
# re-measured against settled slam after every turn.
COAST_DEG = 2.0
TURN_TOL = 2.5                # good enough to hand over to the curve
TURN_TRIES = 3                # 2 was not enough to converge from a bad scale
TURN_RATE_DEG_S = 10.0        # measured: about 25 deg per 2.5 s at W_PIVOT
SCALE_FILE = os.path.expanduser('~/.fpms_gyro_scale.json')
SCALE_DEFAULT = 1.08          # mean of today's measured 1.026-1.129


def resample(pts, step):
    """Even spacing, so the smoother is not biased by planner point density."""
    if len(pts) < 2:
        return list(pts)
    out = [pts[0]]
    carry = 0.0
    for i in range(len(pts) - 1):
        ax, ay = pts[i]
        bx, by = pts[i + 1]
        seg = math.hypot(bx - ax, by - ay)
        if seg < 1e-6:
            continue
        t = step - carry
        while t <= seg:
            out.append((ax + (bx - ax) * t / seg, ay + (by - ay) * t / seg))
            t += step
        carry = (carry + seg) % step
    if math.hypot(out[-1][0] - pts[-1][0], out[-1][1] - pts[-1][1]) > 1.0:
        out.append(pts[-1])
    return out


def smooth(pts, w_data=W_DATA, w_smooth=W_SMOOTH, iters=SMOOTH_ITERS,
           refine=REFINE, pin=()):
    """SimpleSmoother's gradient descent, with the ends pinned.

    new[i] += w_data*(orig[i]-new[i]) + w_smooth*(new[i-1]+new[i+1]-2*new[i])

    The start must stay put because the rover is standing on it, and the goal
    must stay put because it is the goal.
    """
    if len(pts) < 3:
        return list(pts)
    anchor = [tuple(p) for p in pts]
    cur = [list(p) for p in pts]
    for _ in range(refine + 1):
        for _ in range(iters):
            moved = 0.0
            for i in range(1, len(cur) - 1):
                # PINNED POINTS DO NOT MOVE. A via point is chosen precisely
                # because it is the one place the body fits, and as an interior
                # point the smoother drags it straight back toward the line it
                # was put there to avoid: the via route measured the same
                # 142 mm clearance as the direct one until this existed.
                if i in pin:
                    continue
                for d in (0, 1):
                    was = cur[i][d]
                    cur[i][d] += (w_data * (anchor[i][d] - cur[i][d])
                                  + w_smooth * (cur[i - 1][d] + cur[i + 1][d]
                                                - 2.0 * cur[i][d]))
                    moved += abs(cur[i][d] - was)
            if moved < SMOOTH_TOL:
                break
        # refinement smooths its OWN output, which is what lets it leave the
        # planner's grid staircase behind instead of hovering next to it
        anchor = [(c[0], c[1]) for c in cur]
    return [(c[0], c[1]) for c in cur]


START_SKIP_MM = 250.0


def path_clearance(pts, obs, start_skip=START_SKIP_MM):
    """Closest obstacle to the polyline, or None if nothing is near it.

    OBSTACLES THE ROVER IS ALREADY PARKED BESIDE ARE NOT ROUTE FAULTS, and
    this file had the rule missing while safety.py had it - so the two
    disagreed about the same path. At HOME the nearest solid cell is 103 mm
    away at (175,225): the START BOX the rover stands in, 48 mm left and 91 mm
    behind. Counting it capped every candidate at 103-109 mm and threw away a
    bow with a 10321 mm radius - essentially a straight line, and the best
    route on offer - for a box the rover was demonstrably not touching.

    The division of responsibility is the same as in safety.py: this judges
    the ROUTE, and the near field is judged live by things that can see it -
    the collision monitor's 100-340 mm stop polygon and the drive's own
    ahead-guard. A static check run before the wheels turn is the wrong tool
    for "something is beside me right now".
    """
    if obs and pts and start_skip > 0.0:
        sx, sy = pts[0][0], pts[0][1]
        obs = [o for o in obs
               if math.hypot(o[0] - sx, o[1] - sy) > start_skip]
        if not obs:
            return None
    worst = None
    for i in range(len(pts) - 1):
        ax, ay = pts[i]
        bx, by = pts[i + 1]
        for ox, oy in obs:
            d = rf.seg_point_dist(ox, oy, ax, ay, bx, by)
            if worst is None or d < worst:
                worst = d
    return worst


def max_curvature(pts, span_mm=LOOKAHEAD_MM / 2.0):
    """Tightest radius the FOLLOWER will see, in mm.

    Measured across a baseline of about half the lookahead, not between
    adjacent points. Adjacent points are 40 mm apart after resampling, and a
    circumradius over 40 mm triples reports resampling noise: the same path
    measured that way came out at 107-235 mm while the curve a 280 mm
    lookahead actually tracks is metres wide. Pure pursuit averages over
    roughly span_mm of path, so that is the scale that matters.
    """
    # IT MUST MEASURE THE ENDS. This ran range(step, len(pts) - step), so
    # with span 140 mm and 40 mm resampling it skipped the first and last
    # THREE points - 120 mm at each end. That is exactly where a curve pinned
    # to a start heading bends hardest: on the M3 route one such curve swung
    # 30 deg inside its first 120 mm, a ~230 mm radius, and this function
    # reported the path as 781 mm because it never looked there. The gate then
    # passed a curve whose tightest section had not been measured.
    #
    # Near an end the baseline shrinks to whatever points exist. A shorter
    # baseline is noisier, but it errs TIGHT, and a gate should err tight.
    tight = None
    step = max(1, int(round(span_mm / max(RESAMPLE_MM, 1.0))))
    for i in range(len(pts)):
        lo = max(0, i - step)
        hi = min(len(pts) - 1, i + step)
        if lo == i or hi == i:
            continue
        ax, ay = pts[lo]
        bx, by = pts[i]
        cx, cy = pts[hi]
        # circumradius of the three points: R = abc / 4K
        a = math.hypot(bx - ax, by - ay)
        b = math.hypot(cx - bx, cy - by)
        c = math.hypot(cx - ax, cy - ay)
        k2 = abs((bx - ax) * (cy - ay) - (by - ay) * (cx - ax))
        if k2 < 1e-9 or a < 1e-6 or b < 1e-6:
            continue
        r = a * b * c / (2.0 * k2)
        if tight is None or r < tight:
            tight = r
    return tight


def make_curve(pts, obs, need, pin=()):
    """Resample, smooth, and keep the smoothing only while it stays clear.

    SimpleSmoother checks the smoothed path for collisions and fails rather
    than return something undrivable. Same idea: back the smoothing off until
    the curve keeps the body clear, and if even the raw path does not, say so
    and let the caller decide - the live guard is still watching either way.
    """
    raw = resample(pts, RESAMPLE_MM)
    raw_clear = path_clearance(raw, obs)
    # resample() changes the indexing, so a pin given in INPUT indices has to
    # be mapped onto the resampled path by position, not by number.
    if pin:
        want = [pts[i] for i in pin if 0 <= i < len(pts)]
        pin = set()
        for wx, wy in want:
            pin.add(min(range(len(raw)),
                        key=lambda j: math.hypot(raw[j][0] - wx,
                                                 raw[j][1] - wy)))
    best = None
    tried_all = [(raw_clear, 0.0, raw, max_curvature(raw))]
    for ws in (W_SMOOTH, 0.20, 0.12, 0.06):
        cand = smooth(raw, W_DATA, ws, pin=pin)
        cl = path_clearance(cand, obs)
        r = max_curvature(cand)
        # CLEARANCE IS THE GATE, NOT CURVATURE. The follower clamps its own
        # curvature to 1/R_MIN_MM, so it physically cannot ask the chassis for
        # a curve tighter than the 790 mm it has been measured to make; a
        # tighter reference path just gets cut, and the live ahead-guard is
        # what catches that. Clearance is the thing nothing downstream can fix,
        # so that is what a candidate has to earn.
        ok_clear = (cl is None or cl >= need)
        print('    smoothing w_smooth %.2f -> clearance %s, tightest radius '
              '%s   %s'
              % (ws, ('%.0f mm' % cl) if cl else 'nothing near',
                 ('%.0f mm' % r) if r else 'straight',
                 'OK' if ok_clear else 'too close'))
        tried_all.append((cl, ws, cand, r))
        if ok_clear:
            best = (cand, cl, r, ws)
            break
    if best is None:
        # NOTHING MADE `need`, SO TAKE THE ROOMIEST - NOT THE RAW PATH.
        # Falling back to the planner path as it came was wrong: smoothing
        # IMPROVES clearance here, because rounding off a grid staircase moves
        # the path off the corners that poke toward obstacles. Measured on a
        # path deliberately run close past the mat obstacle: w_smooth 0.30 gave
        # 84 mm and the raw path 76 mm, and the old fallback threw away the
        # better one. Same mistake the segment chooser made, same fix.
        tried = [(cl, ws, cand, r) for (cl, ws, cand, r) in tried_all]
        roomiest = max(tried, key=lambda t: ((t[0] if t[0] is not None
                                              else 1e9), t[1]))
        print('    nothing made %.0f mm - taking the ROOMIEST of them: '
              '%s at w_smooth %.2f' % (need,
                                       ('%.0f mm' % roomiest[0])
                                       if roomiest[0] else 'nothing near',
                                       roomiest[1]))
        print('      (the raw planner path was %s - smoothing a grid '
              'staircase moves it OFF the corners that poke out)'
              % (('%.0f mm' % raw_clear) if raw_clear else 'nothing near'))
        print('      the live ahead-guard still stops it if that is wrong')
        return roomiest[2], roomiest[0], roomiest[3], roomiest[1]
    return best[0], best[1], best[2], best[3]


ROVER_R_MAT = 170.0   # body half-width plus the air the mat
#                       bounds are always quoted with
COMFY_MM = 215.0      # clearance below this is worth a detour for
BAND_MM = 50.0        # the y resolution the lane is measured at
SOLID_FRAC = 0.20     # a cell must appear in this share of samples to count


def bow_path(start, goal, obs, need, max_sag=420.0, step=18.0,
             samples=90):
    """One continuous BOW from start to goal that clears the obstacles.

    WHY A BOW RATHER THAN A VIA POINT. Routing round an obstacle by joining
    two straight legs at a via point puts a CORNER in the path, and a corner
    is the one thing this chassis cannot drive. Measured on the M3 route from
    HOME: a 14 degree corner at the via point smoothed down to a 712 mm
    tightest radius against the 780 mm the body sustains - so the gate refused
    a route with 163 mm of clearance and plenty of room. The space was there;
    the shape was wrong.

    The same clearance as one smooth arc is nearly free. The straight line from
    HOME to M3's standoff passes 101 mm from the mat obstacle's edge and needs
    about 70 mm more, and a 70 mm sagitta over a 1219 mm chord is a 2654 mm
    radius - four times gentler than the chassis needs, where the cornered
    version was tighter than it can drive.

    So: try increasing lateral offsets, both ways, and take the SMALLEST bow
    that clears. A quadratic Bezier through a control point offset 2*sag from
    the midpoint passes exactly sag from it, which is why the control point is
    doubled below.
    """
    (sx, sy), (gx, gy) = (start[0], start[1]), (goal[0], goal[1])
    dx, dy = gx - sx, gy - sy
    chord = math.hypot(dx, dy)
    if chord < 1.0:
        return None, None, None
    ux, uy = dx / chord, dy / chord
    nx, ny = -uy, ux                      # left-hand normal
    mx, my = (sx + gx) / 2.0, (sy + gy) / 2.0

    def bez(cx, cy):
        out = []
        for i in range(samples + 1):
            t = i / float(samples)
            a = (1.0 - t) ** 2
            b = 2.0 * (1.0 - t) * t
            c = t * t
            out.append((a * sx + b * cx + c * gx, a * sy + b * cy + c * gy))
        return out

    best = None
    sag = 0.0
    while sag <= max_sag:
        for side in (1.0, -1.0) if sag > 0 else (1.0,):
            cx = mx + nx * side * 2.0 * sag
            cy = my + ny * side * 2.0 * sag
            pts = bez(cx, cy)
            if any(not (ROVER_R_MAT <= x <= 1300.0 - ROVER_R_MAT
                        and ROVER_R_MAT <= y <= 1950.0 - ROVER_R_MAT)
                   for x, y in pts):
                continue
            cl = path_clearance(pts, obs)
            if cl is None or cl >= need:
                r = max_curvature(pts)
                return pts, cl, r
            if best is None or (cl or 0) > (best[1] or 0):
                best = (pts, cl, max_curvature(pts))
        sag += step
    return best if best else (None, None, None)


# THE HANDLE GRID MUST REACH DOWN TO ~0.1 OF THE CHORD. Measured on the M3
# route 2026-10-17: the only pinned curve that cleared the obstacle AND the
# 780 mm floor used d0 = 0.15 of the chord, and a grid starting at 0.25 missed
# it entirely and fell back to a bow that needed a 41 deg pivot. A SHORT start
# handle is what lets the curve commit to its deviation early, which is
# exactly what an obstacle sitting dead ahead demands.
PIN_FINE = tuple(round(0.10 + 0.05 * i, 2) for i in range(19))   # 0.10 .. 1.00
PIN_COARSE = (0.15, 0.25, 0.40, 0.60, 0.85)
# three handles, for SCREENING only: the least-turn search asks "does any
# curve clear from this heading at all", thousands of times, and a 25-combo
# grid makes that cost minutes. The winner is always re-shaped on PIN_FINE.
PIN_SCREEN = (0.15, 0.35, 0.60)


def pinned_curve(start, start_hdg_deg, goal, goal_yaw_deg, obs, need,
                 samples=160, handles=PIN_FINE):
    """ONE FLUID MOTION: a curve that LEAVES ALONG THE NOSE and arrives on the
    approach heading, with no stationary turn at either end.

    WHY NOT bow_path. A symmetric quadratic Bezier puts its control point off
    the chord, so it DEPARTS OFF-AXIS - measured 32-43 deg off the straight
    bearing on the M3 route - and the rover has to be pivoted onto that
    tangent before it can start. Operator, twice: "IT OVERSHOT. IT ONLY NEEDS
    TO CLEAR OBSTACLE BY 2 DEGREES", and "I WANT ONE FLUID MISSION".

    That pivot is also self-defeating. Measured 2026-10-17: a 43.5 deg pivot
    landed inside 1.3 deg but drifted the body 22 mm, which shortened the
    chord and took the bow from 875 mm to 767 - under the 780 mm floor, on a
    route that had passed before the pivot. Shaping the path so no pivot is
    needed removes that whole loop.

    A CUBIC pins both ends:
        P1 = P0 + d0 * u(start_hdg)   so the DEPARTURE tangent is the nose
        P2 = P3 - d1 * u(goal_yaw)    so the ARRIVAL tangent faces the marker
    Everything between is free, and the two handle lengths are what gets
    searched. Short handles turn hard early; long ones sweep lazily and may
    leave the mat. Both ends being pinned is what makes it an S when the
    obstacle sits between the rover and the target, which is the shape that
    works on this arena.

    Returns (pts, clearance, tightest_radius) exactly like bow_path, so
    callers can treat the two interchangeably. radius None means straight,
    clearance None means nothing near the path.
    """
    (sx, sy), (gx, gy) = (start[0], start[1]), (goal[0], goal[1])
    chord = math.hypot(gx - sx, gy - sy)
    if chord < 1.0:
        return None, None, None
    u0 = (math.cos(math.radians(start_hdg_deg)),
          math.sin(math.radians(start_hdg_deg)))
    u1 = (math.cos(math.radians(goal_yaw_deg)),
          math.sin(math.radians(goal_yaw_deg)))

    def cubic(d0, d1):
        p1 = (sx + u0[0] * d0, sy + u0[1] * d0)
        p2 = (gx - u1[0] * d1, gy - u1[1] * d1)
        out = []
        for i in range(samples + 1):
            t = i / float(samples)
            m = 1.0 - t
            a, b, c, d = m*m*m, 3.0*m*m*t, 3.0*m*t*t, t*t*t
            out.append((a*sx + b*p1[0] + c*p2[0] + d*gx,
                        a*sy + b*p1[1] + c*p2[1] + d*gy))
        return out

    best = None
    for f0 in handles:
        for f1 in handles:
            pts = cubic(f0 * chord, f1 * chord)
            if any(not (ROVER_R_MAT <= x <= 1300.0 - ROVER_R_MAT
                        and ROVER_R_MAT <= y <= 1950.0 - ROVER_R_MAT)
                   for x, y in pts):
                continue
            # MEASURE ON THE SPACING max_curvature ASSUMES. It steps
            # span_mm / RESAMPLE_MM points apart, so a curve sampled at some
            # other spacing is measured over the wrong baseline and reports
            # resampling noise instead of the radius the follower tracks.
            pr = resample(pts, RESAMPLE_MM)
            cl = path_clearance(pr, obs)
            r = max_curvature(pr)
            ok = ((cl is None or cl >= need)
                  and (r is None or r >= R_DRIVABLE_MM))
            # THE GENTLEST curve that clears wins, then the shortest. The
            # first passing candidate is not good enough: on this route the
            # passing band runs from 788 mm - eight millimetres over the
            # floor - up to several metres, and taking the first one found
            # would drive the tightest legal curve instead of the easiest.
            key = (1 if ok else 0, min(r if r else 1e9, 4000.0),
                   -_path_len_pts(pr))
            if best is None or key > best[0]:
                best = (key, pr, cl, r, f0, f1)
    if best is None:
        return None, None, None
    return best[1], best[2], best[3]


def _path_len_pts(pts):
    return sum(math.hypot(pts[i+1][0]-pts[i][0], pts[i+1][1]-pts[i][1])
               for i in range(len(pts)-1))


def lane_via(n, y_from, y_to, seconds=8.0, line=None):
    """Find the roomiest lane across the pinch between two y values.

    WHY A VIA POINT AT ALL. The planner minimises LENGTH, so from HOME it
    threads the gap to the LEFT of the mat obstacle: measured, a path running
    x 236-551 with 171 mm of clearance - one millimetre over the body - and a
    tightest radius of 401 mm, which this chassis cannot drive (it manages
    733 mm). The shortest path and the drivable path are not the same path.

    Meanwhile the same scan, STACKED, showed a clean lane to the RIGHT of that
    obstacle: legal centre positions x 545-1115 through every band. So the
    route is planned through the middle of the roomiest lane instead, and the
    curve comes out gentle rather than a 401 mm hairpin against an obstacle.

    STACKED, because one scan is mostly noise. A single sweep of this scanner
    reported two staggered blockers that between them closed the mat - the
    corridor tool agreed, and both were wrong. 214 stacked samples at a 20%
    solidity threshold left ONE real object. Transient returns are the reason
    this rover has been told to move furniture that was never there.
    """
    import collections
    acc = collections.Counter()
    t0 = time.time()
    nsc = 0
    while time.time() - t0 < seconds:
        o = n.obstacle_points()
        if o:
            nsc += 1
            for ox, oy in o:
                acc[(int(ox // BAND_MM) * BAND_MM,
                     int(oy // BAND_MM) * BAND_MM)] += 1
        n.spin(0.05)
    if nsc < 20:
        return None, 'only %d scan samples - not trusting a lane from that' % nsc
    thr = max(2, int(SOLID_FRAC * nsc))
    lo_x, hi_x = rf.ROVER_R + rf.AIR, 1300.0 - rf.ROVER_R - rf.AIR
    y0 = min(y_from, y_to)
    y1 = max(y_from, y_to)
    pinch = None       # the band whose widest legal run is narrowest
    for yb in [y0 + i * BAND_MM
               for i in range(int((y1 - y0) / BAND_MM) + 1)]:
        key_y = int(yb // BAND_MM) * BAND_MM
        xs = sorted(x + BAND_MM / 2.0 for (x, yy), c in acc.items()
                    if yy == key_y and c >= thr)
        runs = []
        edges = [lo_x - 1e4] + xs + [hi_x + 1e4]
        for i in range(len(edges) - 1):
            a = max(edges[i] + (rf.ROVER_R + rf.AIR), lo_x)
            b = min(edges[i + 1] - (rf.ROVER_R + rf.AIR), hi_x)
            if b >= a:
                runs.append((a, b))
        if not runs:
            return None, ('band y %.0f is closed to a %.0f mm body'
                          % (yb, 2 * rf.ROVER_R))
        widest = max(runs, key=lambda r: r[1] - r[0])
        if pinch is None or (widest[1] - widest[0]) < (pinch[1][1]
                                                       - pinch[1][0]):
            pinch = (yb, widest)
    if pinch is None:
        return None, 'no bands to measure'
    yb, (a, b) = pinch
    # THE LEAST DETOUR THAT STILL CLEARS, not the middle of the lane.
    #
    # Taking the middle put the via point at x 812 while the goal sits at
    # x 463, so the route went out to the right and then HAIRPINNED back: the
    # corner at the via point was 77 deg and smoothing could only open it to a
    # 108 mm radius against the 733 mm this chassis drives. Clearance is not
    # worth having if the path that gets it cannot be driven.
    #
    # So the via point is the legal x NEAREST to where the straight line from
    # the rover to the goal crosses this band. If the line already passes
    # through the lane, the via point is on it and costs nothing; if not, the
    # route moves over by the smallest amount that clears, which keeps the
    # corner shallow and the curve drivable.
    want_x = (a + b) / 2.0
    how = 'its middle'
    if line is not None:
        (rx, ry), (gx, gy) = line
        if abs(gy - ry) > 1.0:
            t = (yb - ry) / (gy - ry)
            cross = rx + t * (gx - rx)
            want_x = max(a, min(b, cross))
            how = ('the legal x nearest the straight line (which crosses at '
                   'x %.0f)' % cross)
    return (want_x, yb), ('the tightest band is y %.0f, legal x %.0f-%.0f, so '
                          'via %s: x %.0f' % (yb, a, b, how, want_x))


def solid_obstacles(n, seconds=8.0):
    """The obstacles that are REALLY there, from stacked scans.

    ONE SCAN IS MOSTLY NOISE, and single-snapshot obstacle sets have now cost
    this project three separate wrong answers:

      - a one-shot read of this mat reported two staggered blockers that
        between them closed it to any route. The corridor tool agreed. 214
        stacked samples at a 20% threshold left ONE real object, and a clean
        lane at x 545-1115. Nothing needed moving.
      - the clearance check vetoed paths at "4 mm" and "152 mm" that the
        stacked lane analysis showed clearing by 170, because a transient
        return sat on the path for one sweep.
      - the marker tracker locked onto a wall for 5934 scans; it took stacking
        to see that M3 itself returned nothing at all.

    So every clearance decision here is made against cells seen in at least
    SOLID_FRAC of samples, which is the same evidence the lane analysis uses -
    and the two can no longer contradict each other.

    The live ahead-guard still runs off the RAW scan while driving, which is
    the right place for a single return to matter: something that appears in
    front of the rover right now should stop it, even once.
    """
    import collections
    acc = collections.Counter()
    t0 = time.time()
    nsc = 0
    while time.time() - t0 < seconds:
        o = n.obstacle_points()
        if o:
            nsc += 1
            for ox, oy in o:
                acc[(int(ox // BAND_MM) * BAND_MM,
                     int(oy // BAND_MM) * BAND_MM)] += 1
        n.spin(0.05)
    if nsc < 20:
        return None, nsc
    thr = max(2, int(SOLID_FRAC * nsc))
    pts = [(x + BAND_MM / 2.0, y + BAND_MM / 2.0)
           for (x, y), c in acc.items() if c >= thr]
    return pts, nsc


def load_scale():
    try:
        import json
        v = float(json.load(open(SCALE_FILE))['gyro_scale'])
        if 0.5 < v < 2.0:
            return v, 'remembered %.3f' % v
    except Exception:
        pass
    return SCALE_DEFAULT, 'default %.2f' % SCALE_DEFAULT


def save_scale(v):
    try:
        import json
        if 0.5 < v < 2.0:
            json.dump({'gyro_scale': v, 'when': time.time()},
                      open(SCALE_FILE, 'w'))
    except Exception:
        pass


def smooth_curvature(x, y, hdg_deg, tx, ty, t_yaw_deg):
    """Park & Kuipers curvature toward a target POSE, 1/mm.

    Transcribed from nav2's smooth_control_law.cpp and ego_polar_coords.hpp.
    Positive is a LEFT turn, which on this rover is a positive angular.z -
    proven separately by raw scan, raw gyro and slam together.

    Clamped to the tightest curve this chassis has been measured to drive, so
    the law can never ask for a radius the body cannot make.
    """
    dX, dY = tx - x, ty - y
    r = math.hypot(dX, dY)
    if r < 1e-6:
        return 0.0
    los = math.atan2(-dY, dX)
    phi = math.radians(rf.wrap(t_yaw_deg + math.degrees(los)))
    delta = math.radians(rf.wrap(hdg_deg + math.degrees(los)))
    prop = K_DELTA * (delta - math.atan(-K_PHI * phi))
    fb = (1.0 + (K_PHI / (1.0 + (K_PHI * phi) ** 2))) * math.sin(delta)
    kappa = -(1.0 / r) * (prop + fb)
    return max(-1.0 / R_MIN_MM, min(1.0 / R_MIN_MM, kappa))


class Curver(rf.Rover):
    """route_follow's Rover, with one continuous-curve drive added."""

    def sectors(self, sign=1.0):
        """Nearest return in the LEFT, CENTRE and RIGHT forward sectors, mm.

        Same beam handling as ahead(): the raw scan so it reads right down to
        the sensor, and the rover's own structure excluded BY ANGLE because
        every close self-return sits between +100 and +140 deg.

        ahead() answers "is anything in front of me", which is the right
        question for a guard and the wrong one for steering - it can only ever
        say stop. These three sectors say WHICH WAY IS CLEARER, which is what
        live steering needs.
        """
        sc = self.sc
        if sc is None:
            return None, None, None
        st = (sc.header.stamp.sec, sc.header.stamp.nanosec)
        if getattr(self, '_sec_seen', None) == st:
            return self._sec_val
        lz = math.radians(rf.LASER_YAW)
        lo = ctr = hi = None
        for k, r in enumerate(sc.ranges):
            mm = r * 1000.0
            if not (math.isfinite(r) and mm > rf.RAW_FLOOR_MM
                    and r < sc.range_max):
                continue
            a = sc.angle_min + k * sc.angle_increment + lz
            deg = rf.wrap(math.degrees(a))
            if rf.SELF_LO <= deg <= rf.SELF_HI:
                continue
            if sign < 0:
                deg = rf.wrap(deg + 180.0)
            if abs(deg) > 75.0:
                continue
            if abs(deg) <= 22.0:
                if ctr is None or mm < ctr:
                    ctr = mm
            elif deg > 0:
                if lo is None or mm < lo:
                    lo = mm
            else:
                if hi is None or mm < hi:
                    hi = mm
        self._sec_seen = st
        self._sec_val = (lo, ctr, hi)
        return self._sec_val

    def turn_to(self, want_hdg, why=''):
        """Turn to an absolute heading in ONE continuous motion."""
        q0 = self.pose()
        if q0 is None:
            return False, 'no pose'
        want_turn = rf.wrap(want_hdg - q0[2])
        if abs(want_turn) < rf.MIN_PIVOT:
            print('      %+.1f deg is under the %.0f this chassis can place - '
                  'skipping' % (want_turn, rf.MIN_PIVOT))
            return True, 'skipped'
        scale, how = load_scale()
        print('      ONE turn %+.1f deg (%s) %.1f -> %.1f, gyro scale %s'
              % (want_turn, 'LEFT' if want_turn > 0 else 'RIGHT',
                 q0[2], want_hdg, how))

        for attempt in range(1, TURN_TRIES + 1):
            q = self.pose() or q0
            left = rf.wrap(want_hdg - q[2])
            if abs(left) <= TURN_TOL:
                break
            if attempt > 1 and abs(left) < rf.MIN_PIVOT:
                print('        %.1f deg left, under the %.0f it can place - '
                      'leaving it' % (abs(left), rf.MIN_PIVOT))
                break
            target = abs(left) - (COAST_DEG if abs(left) > COAST_DEG * 2 else
                                  abs(left) * 0.35)
            g0 = self.gyro
            tw = Twist()
            tw.linear.x = 0.0
            tw.angular.z = math.copysign(rf.W_PIVOT, left)
            t0 = time.time()
            cap = 3.0 + abs(left) / (TURN_RATE_DEG_S * 0.45)
            turned = 0.0
            while True:
                turned = (self.gyro - g0) * scale
                if abs(turned) >= target:
                    break
                if time.time() - t0 > cap:
                    print('        out of time after %.1f s having turned '
                          '%+.1f of %+.1f' % (time.time()-t0, turned, left))
                    break
                # WRONG WAY: do not keep pushing a direction the body is not
                # taking. A jammed rover pivots about its contact point and
                # goes the other way - measured, -112.7 commanded, went LEFT.
                if (time.time() - t0 > 1.2 and abs(turned) > 3.0
                        and (turned > 0) != (left > 0)):
                    self.stop()
                    return False, ('the body turned %+.1f against a %+.1f '
                                   'request - jammed, not mis-signed'
                                   % (turned, left))
                self.pub.publish(tw)
                self.spin(0.02)
            self.stop()
            self.settle()
            q2 = self.pose() or q
            true_turn = rf.wrap(q2[2] - q[2])
            raw = (self.gyro - g0)
            if abs(raw) > 4.0 and raw * true_turn > 0:
                ns = true_turn / raw
                if 0.5 < abs(ns) < 2.0:
                    scale = abs(ns)
                    save_scale(scale)
            off = rf.wrap(want_hdg - q2[2])
            print('        turn %d: asked %+.1f, body did %+.1f, now %.1f '
                  '(%.1f off), scale now %.3f'
                  % (attempt, left, true_turn, q2[2], abs(off), scale))
            if abs(off) <= TURN_TOL:
                break
        q3 = self.pose() or q0
        off = rf.wrap(want_hdg - q3[2])
        return abs(off) <= rf.PIVOT_OK, '%.1f off' % abs(off)

    def drive_curve(self, path, goal_yaw=None, label=''):
        """Pure pursuit along `path` until the last point is reached.

        No pivots. One Twist stream, steering the whole way. Returns
        (ok, why).
        """
        gx, gy = path[-1]
        idx = 0
        hist = []
        t0 = time.time()
        last_print = 0.0
        cap = 8.0 + 1.6 * (self._path_len(path) / 1000.0) * (1.0 / V_CURVE)
        worst_x = 0.0
        while True:
            q = self.pose()
            if q is None:
                self.stop()
                return False, 'POSITION FEED DEAD'
            x, y, h = q
            if self.stale():
                self.stop()
                return False, 'POSITION FEED STALE'
            left = math.hypot(gx - x, gy - y)
            if left <= ARRIVE_MM:
                self.stop()
                print('      arrived: %.0f mm from the end of the curve' % left)
                return True, ''
            if time.time() - t0 > cap:
                self.stop()
                return False, ('out of time after %.0f s, %.0f mm short'
                               % (time.time() - t0, left))
            if not self.on_mat(x, y):
                self.stop()
                return False, 'off the mat at (%.0f,%.0f)' % (x, y)
            # LIVE STEERING: STEER AROUND IT, DO NOT JUST STOP.
            #
            # The guard used to halt the moment anything came within
            # STOP_AHEAD (300 mm), and that is what ended the last two runs -
            # "corridor closed to 270 mm at (272,707)", "corridor closed to
            # 212 mm at (543,1159)" - both while there was clear room to one
            # side. A path follower that can only stop is not live steering.
            #
            # So the three forward sectors are read every cycle off the raw
            # scan, and when the middle one tightens the steering is biased
            # toward whichever side is clearer, in proportion to how close it
            # has got. It only gives up when the middle is inside HARD_STOP
            # AND neither side offers a way past - boxed in, which is the one
            # case where stopping is the answer.
            s_left, s_ctr, s_right = self.sectors(1.0)
            avoid = 0.0
            if s_ctr is not None and s_ctr < AVOID_START_MM:
                lf = s_left if s_left is not None else 1e9
                rf_ = s_right if s_right is not None else 1e9
                if (s_ctr < HARD_STOP_MM and lf < HARD_STOP_MM
                        and rf_ < HARD_STOP_MM):
                    self.stop()
                    return False, ('BOXED IN at (%.0f,%.0f): centre %.0f, '
                                   'left %.0f, right %.0f mm - no way past'
                                   % (x, y, s_ctr, lf, rf_))
                urg = min(1.0, (AVOID_START_MM - s_ctr)
                          / max(1.0, AVOID_START_MM - HARD_STOP_MM))
                avoid = KP_AVOID * urg * (1.0 if lf > rf_ else -1.0)
                if time.time() - last_print > PRINT_EVERY:
                    print('        LIVE: centre %.0f mm, left %s, right %s '
                          '-> steering %s by %+.2f'
                          % (s_ctr,
                             ('%.0f' % lf) if lf < 1e9 else 'open',
                             ('%.0f' % rf_) if rf_ < 1e9 else 'open',
                             'LEFT' if avoid > 0 else 'RIGHT', avoid),
                          flush=True)

            # STEER THE COURSE OVER GROUND, NOT THE NOSE.
            #
            # This chassis does not arc, it CRABS: 600 mm forward with 229 mm
            # of sideways travel at 0.6 deg of rotation, measured. Its lateral
            # response is also inverted relative to the nose - a left yaw moves
            # the TRACK right - so where the nose points is not where the body
            # is going, and pure pursuit on the heading steers the wrong thing.
            #
            # Measured, driving pure pursuit on the nose from HOME: it tracked
            # well while the correction was small (-8.5 -> -3.6 -> +2.3 deg)
            # and then diverged monotonically, +12.8 -> +20.8 -> +36.6, with w
            # pinned at the cap the whole way, until the goal was behind it and
            # it had to be abandoned 151 mm short at (613,1528).
            #
            # So this uses the control law that is actually proven on this
            # rover - the one that held a straight line to 30-70 mm across
            # eleven consecutive M1 missions: the COURSE is taken from the
            # position history, so it IS the direction the body is travelling,
            # crab included, and it is driven onto the path's own tangent while
            # the cross-track term pulls the body back onto the line. The only
            # change here is that the reference tangent comes from a curve
            # instead of from one straight segment.
            # only a NEW pose carries new information
            if not hist or (x, y) != (hist[-1][0], hist[-1][1]):
                hist.append((x, y, time.time(), self.gyro))
                while len(hist) > 60:
                    hist.pop(0)
            course = None
            lag = 0.0
            if len(hist) >= 2:
                # walk back until the travel span is covered
                j = len(hist) - 1
                while j > 0:
                    if math.hypot(hist[-1][0] - hist[j][0],
                                  hist[-1][1] - hist[j][1]) >= COURSE_SPAN_MM:
                        break
                    j -= 1
                hdx = hist[-1][0] - hist[j][0]
                hdy = hist[-1][1] - hist[j][1]
                if math.hypot(hdx, hdy) >= COURSE_MIN_MM:
                    course = math.degrees(math.atan2(hdy, hdx))
                    # the measured course belongs to the MIDDLE of that
                    # window, so that is how stale it is
                    lag = (hist[-1][2] - hist[j][2]) * 0.5
                    if lag > 0.01:
                        rate = rf.wrap(self.gyro - hist[j][3]) / max(
                            hist[-1][2] - hist[j][2], 1e-3)
                        course = rf.wrap(course + GYRO_LEAD * rate * lag)

            # closest point on the path, searching forward only so progress
            # cannot slide backwards onto a part already driven
            best_i, best_d = idx, None
            for j in range(idx, min(len(path), idx + 24)):
                dj = math.hypot(path[j][0] - x, path[j][1] - y)
                if best_d is None or dj < best_d:
                    best_i, best_d = j, dj
            idx = best_i
            # the tangent a little way ahead, which is the course to want
            ti = min(len(path) - 1, idx + max(1, int(LOOKAHEAD_MM /
                                                     RESAMPLE_MM)))
            if ti <= idx:
                ti = len(path) - 1
            want_course = math.degrees(math.atan2(path[ti][1] - path[idx][1],
                                                  path[ti][0] - path[idx][0]))
            # signed cross-track about that tangent: + is left of the path
            ux = math.cos(math.radians(want_course))
            uy = math.sin(math.radians(want_course))
            xtrack = -(x - path[idx][0]) * uy + (y - path[idx][1]) * ux

            # ---- the motion target: a POSE on the path ahead
            mi = idx
            runsum = 0.0
            while mi < len(path) - 1 and runsum < MOTION_TARGET_MM:
                runsum += math.hypot(path[mi+1][0] - path[mi][0],
                                     path[mi+1][1] - path[mi][1])
                mi += 1
            tx, ty = path[mi]
            if mi >= len(path) - 1 and goal_yaw is not None:
                # at the end the target orientation IS the heading to finish
                # on, so the law lines the body up without a pivot
                t_yaw = math.radians(goal_yaw)
            else:
                nj = min(len(path) - 1, mi + 2)
                t_yaw = math.atan2(path[nj][1] - path[mi][1],
                                   path[nj][0] - path[mi][0])

            if math.hypot(tx - x, ty - y) < 1.0:
                idx = min(idx + 1, len(path) - 1)
                continue
            kappa = smooth_curvature(x, y, h, tx, ty, math.degrees(t_yaw))

            v = V_CURVE
            if left < SLOWDOWN_MM:
                v = max(V_MIN, V_CURVE * (left / SLOWDOWN_MM))
            w = kappa * (v * 1000.0)

            # THE CROSS-TRACK SIGN IS INVERTED ON THIS CHASSIS.
            #
            # This was `-KP_XTRACK * xtrack`, commented "left of the line ->
            # steer right", which is right for a differential robot and wrong
            # here: this chassis CRABS, and a left yaw moves the TRACK RIGHT.
            # So steering right to recover from the left pushed the body
            # further left.
            #
            # MEASURED 2026-10-17, one run, both directions diverging IN THE
            # DIRECTION OF THE CORRECTION, on a path whose own tightest radius
            # was 1370 mm while w sat at the 0.30 cap almost throughout:
            #
            #   off line  -0  +57  +83  +74  -34 -127 -255 -380
            #   w        -.28 -.30 -.30 -.18 +.30 +.30 +.30 +.30
            #
            #   left of the line  (+57) -> w negative -> further left  (+83)
            #   right of the line (-34) -> w positive -> further right (-380)
            #
            # Four drives ended off the mat this way. It only shows up once
            # |xtrack| passes HOLD_MM, which is why the course term carried
            # the proven M1 runs: below that threshold this term never fires.
            if abs(xtrack) > rf.HOLD_MM:
                w += XTRACK_SIGN * rf.KP_XTRACK * xtrack
            if course is not None and abs(rf.wrap(want_course - course)) > \
                    WRONG_WAY_DEG:
                self.stop()
                return False, ('travelling %.0f deg off the curve at '
                               '(%.0f,%.0f) - not carving that'
                               % (abs(rf.wrap(want_course - course)), x, y))
            # the live term is added LAST and deliberately outweighs the path:
            # the plan is a suggestion, what the scanner can see right now is
            # not
            w += avoid
            w = max(-W_CURVE_MAX, min(W_CURVE_MAX, w))
            worst_x = max(worst_x, abs(xtrack))

            tw = Twist()
            tw.linear.x = v
            tw.angular.z = w
            self.pub.publish(tw)

            if time.time() - last_print > PRINT_EVERY:
                last_print = time.time()
                print('        (%5.0f,%5.0f) %4.0f mm  off line %+5.0f  '
                      'course %s (lag %.0f ms)  R %s  v %.2f w %+.2f'
                      % (x, y, left, xtrack,
                         ('%5.1f' % course) if course is not None
                         else ' ----', lag * 1000.0,
                         ('%5.0f' % (1.0 / abs(kappa))) if abs(kappa) > 1e-9
                         else 'straight', v, w), flush=True)
            self.spin(LOOP_DT)

    @staticmethod
    def _path_len(path):
        return sum(math.hypot(path[i + 1][0] - path[i][0],
                              path[i + 1][1] - path[i][1])
                   for i in range(len(path) - 1))


def main():
    go = '--go' in sys.argv
    face = '--face' in sys.argv
    target = 'M3'
    for a in sys.argv[1:]:
        if a in ('M1', 'M2', 'M3', 'HOME'):
            target = a
        elif ',' in a and a.replace(',', '').replace('.', '').replace(
                '-', '').isdigit():
            target = a
    print('=' * 66)
    print('  CURVE TO %s   -   one turn, then continuous steering' % target)
    print('=' * 66)

    # CLEAR THE COSTMAPS FIRST. A rover that has just driven somewhere has
    # left marks along the way, and they do not clear themselves: measured,
    # straight after a run up the mat and back, EVERY goal in the far half was
    # refused - (463,1511), (463,1400), (550,1500), (650,1500), (463,1300),
    # (700,1600) - while HOME 71 mm away planned in 3 poses, and the same M3
    # goal had planned in 49 poses minutes earlier. The refusal says "no path
    # found - unreachable with this turning radius, or blocked by the keepout
    # mask", which points at the planner and the mask and away from the cause.
    # It costs about a second.
    for svc in ('/global_costmap/clear_entirely_global_costmap',
                '/local_costmap/clear_entirely_local_costmap'):
        try:
            subprocess.run(['ros2', 'service', 'call', svc,
                            'nav2_msgs/srv/ClearEntireCostmap', '{}'],
                           capture_output=True, text=True, timeout=40)
        except Exception:
            pass
    time.sleep(2.0)

    # rf.plan returns (dict, None) or (None, why) - NOT a bare dict.
    d, why = rf.plan(target)
    if d is None:
        print('  planner said no: %s' % why)
        return 1
    pts = [(p[0], p[1]) for p in d['path']]
    print('\n  planner: %d poses, %.0f mm, %d reversals'
          % (len(pts), d['length_mm'], d.get('reversals', 0)))
    if d.get('approach_why'):
        print('  %s' % d['approach_why'])

    rclpy.init()
    n = Curver()
    n.start_spinning()
    try:
        q = n.pose()
        for _ in range(40):
            if q is not None:
                break
            n.spin(0.1)
            q = n.pose()
        if q is None:
            print('  NO POSE - is slam up? nothing moved.')
            return 1
        print('  rover at (%.0f, %.0f) hdg %.1f' % q)

        # IS ANYTHING LISTENING? ~/estop KILLS drive_node and nothing else
        # restarts it, so every Twist published afterwards goes nowhere and
        # every tool reports its own commands back as failures. This exact
        # thing just cost a run: the translation moved 0 mm and the pivot came
        # back "landed 162.1 (93.0 off)" - not a steering fault, not a traction
        # fault, simply nobody on the other end of the topic. It also cost an
        # earlier M3 run, where the log read "landed 90.0 (18.0 off)" while the
        # rover sat still. Two sessions, same cause, so it is checked here.
        # ASK THE GRAPH THE WAY THE GRAPH ANSWERS RELIABLY HERE.
        #
        # count_subscribers() from inside this process is not trustworthy on
        # this rover: it returned 0 - even after polling for five seconds -
        # while `ros2 topic info /cmd_vel` in another process reported
        # "Subscription count: 1" and drive_node's own log said "CAN MOVE THE
        # ROBOT". This box has a known DDS discovery trap that needs a
        # UDP-only profile from /etc/environment, and a fresh rclpy process
        # does not always see the graph the CLI sees.
        #
        # The first version of this check believed its own false negative,
        # which sent me to start a SECOND drive_node - and two of those
        # writing the serial board fight over the motors. So the check now
        # uses the answer that has been correct every time, even though it
        # costs a second, and it is only run once at startup.
        try:
            out = subprocess.run(['ros2', 'node', 'list'],
                                 capture_output=True, text=True, timeout=25)
            names = [ln.strip() for ln in (out.stdout or '').splitlines()
                     if ln.strip().endswith('drive_node')]
        except Exception as e:
            names = None
            print('  could not list nodes (%s) - going on, and the drive will '
                  'report it if nothing moves' % e)
        if names is not None:
            if len(names) > 1:
                print('\n  %d drive_nodes ARE RUNNING: %s'
                      % (len(names), ', '.join(names)))
                print('  Two of them writing the board will fight over the '
                      'motors. Fix it before driving:')
                print('      bash ~/ros2_ws/src/fpms_rover1/scripts/'
                      'drive_up.sh')
                print('  (it kills every drive_node by binary path, then '
                      'starts exactly one)')
                return 1
            if not names:
                print('\n  drive_node IS NOT RUNNING - so nothing can move.')
                print('  ~/estop kills it, and neither home-reset nor nav-up '
                      'brings it back:')
                print('      bash ~/ros2_ws/src/fpms_rover1/scripts/'
                      'drive_up.sh')
                print('  Not pretending to drive.')
                return 1
            print('  drive_node is running (one of it)')

        # WAIT FOR A SCAN, NOT JUST A POSE. The pose arrives at 20 Hz and is
        # usually there on the first read, so the pose wait above exits
        # immediately and the scan buffer is still empty. That printed
        # "from 0 on-mat returns" and "clearance nothing near" - the clearance
        # GATE, the one thing standing between this curve and an obstacle,
        # silently passed because it had no data. A blind check that reports OK
        # is worse than no check.
        obs, nsc = solid_obstacles(n)
        if obs is None:
            print('\n  ONLY %d scan samples - the scan is not feeding. Not '
                  'driving a curve past obstacles I cannot see.' % nsc)
            return 1
        print('  %d solid obstacle cells from %d stacked scan samples '
              '(transient returns dropped)' % (len(obs), nsc))
        need = rf.ROVER_R + rf.AIR
        # the run-in: the last RUNIN_MM approaches the goal along goal_yaw
        gyaw = d['goal_arena'][2] if len(d['goal_arena']) > 2 else None
        if gyaw is not None and face:
            gx0, gy0 = d['goal_arena'][0], d['goal_arena'][1]
            ex = gx0 - RUNIN_MM * math.cos(math.radians(gyaw))
            ey = gy0 - RUNIN_MM * math.sin(math.radians(gyaw))
            if n.on_mat(ex, ey):
                cut = min(range(len(pts)),
                          key=lambda i: math.hypot(pts[i][0] - ex,
                                                   pts[i][1] - ey))
                run_in = resample([(ex, ey), (gx0, gy0)], RESAMPLE_MM)
                pts = pts[:cut + 1] + run_in
                # DELIBERATELY NOT PINNED. Pinning the entry held that corner
                # SHARP, and a sharp corner there is unfollowable: turning 45
                # deg at the 780 mm this chassis drives needs 613 mm of arc,
                # while the run-in is 380 mm long. Measured against the law,
                # a pinned entry demanded a 142-677 mm radius however the
                # gains were set - geometry, not tuning. Letting the smoother
                # ROUND it is what makes the heading arrive gradually, which
                # is the whole point of approaching on a heading at all.
                runin_i = None
                print('  the last %.0f mm runs in along %.1f deg, from '
                      '(%.0f,%.0f) - so it ARRIVES facing %s and needs no '
                      'final pivot' % (RUNIN_MM, gyaw, ex, ey, target))
            else:
                runin_i = None
                print('  a %.0f mm run-in would start off the mat at '
                      '(%.0f,%.0f) - keeping the plain approach'
                      % (RUNIN_MM, ex, ey))
        else:
            runin_i = None

        print('\n  shaping the planner path into one curve, from %d on-mat '
              'returns:' % len(obs))
        path, clear, tight, ws = make_curve(
            pts, obs, need, pin=((runin_i,) if runin_i is not None else ()))
        print('  the curve: %d points, %.0f mm long, clearance %s, tightest '
              'radius %s'
              % (len(path), Curver._path_len(path),
                 ('%.0f mm' % clear) if clear else 'nothing near',
                 ('%.0f mm' % tight) if tight else 'straight'))

        # IS THERE A ROOMIER WAY ROUND? The shortest path is not always the
        # drivable one - see lane_via's note. Only bother if this one is tight
        # on clearance or asks for a curve the chassis cannot make.
        tight_curve = (tight is not None and tight < R_MIN_MM)
        if (clear is not None and clear < COMFY_MM) or tight_curve:
            why_look = []
            if clear is not None and clear < COMFY_MM:
                why_look.append('%.0f mm of clearance' % clear)
            if tight_curve:
                why_look.append('a %.0f mm radius this chassis cannot drive '
                                '(it manages %.0f)'
                                % (tight, V_CURVE * 1000.0 / W_CURVE_MAX))
            print('\n  that path has %s - looking for a roomier lane'
                  % ' and '.join(why_look))
            via, note = lane_via(n, q[1], d['goal_arena'][1],
                                 line=((q[0], q[1]),
                                       (d['goal_arena'][0],
                                        d['goal_arena'][1])))
            print('    %s' % note)
            if via is not None:
                d2, why2 = rf.plan('%.0f,%.0f' % (via[0], via[1]))
                if d2 is not None:
                    leg1 = [(pp[0], pp[1]) for pp in d2['path']]
                    # THE SECOND LEG RUNS FROM THE VIA POINT TO THE GOAL.
                    #
                    # It cannot be planned: Nav2 plans from where the rover IS,
                    # and the rover is not at the via point yet. The first
                    # attempt instead rejoined the DIRECT path at its nearest
                    # point, which sent the route out right to the via point
                    # and then back left to rejoin - a V with a 49 mm radius at
                    # the bottom. It was rejected, correctly, but by accident.
                    #
                    # A straight line from the via point to the goal is the
                    # right second leg, and it is checked against the live
                    # scan like everything else: the whole reason the via point
                    # sits in the middle of the roomiest band is that the way
                    # on from there is open.
                    gx2, gy2 = d['goal_arena'][0], d['goal_arena'][1]
                    # THE VIA ROUTE MUST KEEP THE RUN-IN. Going straight from
                    # the via point to the goal throws the approach heading
                    # away: measured, that leg ran along 86.9 deg while the
                    # goal wanted 120, so the rover arrived square to the wrong
                    # heading and the run-in's whole purpose - arriving already
                    # facing the marker - was lost. It finished 39.9 deg off and
                    # had to pay for the pivot anyway.
                    #
                    # So the via route is via -> run-in entry -> goal, and the
                    # smoother rounds both corners.
                    if gyaw is not None and face:
                        ex2 = gx2 - RUNIN_MM * math.cos(math.radians(gyaw))
                        ey2 = gy2 - RUNIN_MM * math.sin(math.radians(gyaw))
                        if n.on_mat(ex2, ey2):
                            leg2 = (resample([(via[0], via[1]), (ex2, ey2)],
                                             RESAMPLE_MM)
                                    + resample([(ex2, ey2), (gx2, gy2)],
                                               RESAMPLE_MM)[1:])
                            print('    the via route keeps the %.0f mm run-in, '
                                  'entering at (%.0f,%.0f) along %.1f deg'
                                  % (RUNIN_MM, ex2, ey2, gyaw))
                        else:
                            leg2 = resample([(via[0], via[1]), (gx2, gy2)],
                                            RESAMPLE_MM)
                    else:
                        leg2 = resample([(via[0], via[1]), (gx2, gy2)],
                                        RESAMPLE_MM)
                    cand_pts = leg1 + leg2[1:]
                    cand, c2, t2, w2 = make_curve(
                        cand_pts, obs, need, pin=(len(leg1) - 1,))
                    print('    via-lane curve: %.0f mm, clearance %s, '
                          'tightest radius %s'
                          % (Curver._path_len(cand),
                             ('%.0f mm' % c2) if c2 else 'nothing near',
                             ('%.0f mm' % t2) if t2 else 'straight'))
                    # A PATH THE BODY CANNOT DRIVE IS WORTH LESS THAN A
                    # FEW MILLIMETRES OF CLEARANCE.
                    #
                    # This test used to demand better clearance, full stop, and
                    # it therefore kept a direct path with a 77 mm tightest
                    # radius - undrivable, the chassis manages 733 - over a via
                    # route at 993 mm, to gain 19 mm of clearance. The rover
                    # would have been sent at a curve it cannot make, cut the
                    # corner, and met the obstacle the clearance was protecting.
                    #
                    # So: if the direct path asks for a curve the body cannot
                    # drive and the via route can be driven, the via route wins
                    # as long as the body still FITS through it. Otherwise fall
                    # back to preferring clearance, as before.
                    fits = (c2 is None or c2 >= rf.ROVER_R + 10.0)
                    direct_undrivable = (tight is not None
                                         and tight < R_MIN_MM)
                    via_drivable = (t2 is None or t2 >= R_MIN_MM)
                    if direct_undrivable and via_drivable and fits:
                        better = True
                        print('    the direct path asks for %.0f mm of radius '
                              'and the body cannot drive it; the via route '
                              'can (%.0f mm) and still fits (%.0f mm)'
                              % (tight, t2 or 0, c2 or 0))
                    else:
                        better = ((c2 or 1e9) > (clear or 0) + 20.0
                                  and (t2 is None or t2 >= (tight or 0)))
                    if better:
                        print('    TAKING THE VIA LANE: %s clearance for '
                              '%.0f mm more driving'
                              % (('%.0f vs %.0f mm' % (c2, clear))
                                 if (c2 and clear) else 'more',
                                 Curver._path_len(cand)
                                 - Curver._path_len(path)))
                        path, clear, tight, ws = cand, c2, t2, w2
                    else:
                        print('    not better - keeping the direct path')
                else:
                    print('    the planner would not go via there: %s' % why2)

        # ---- ROOM TO PIVOT, BEFORE PIVOTING. Straight travel only.
        def corner_room(px, py):
            return min(px, 1300.0 - px, py, 1950.0 - py)

        room = corner_room(q[0], q[1])
        ax0, ay0 = path[0]
        bi0, run0 = len(path) - 1, 0.0
        for i in range(1, len(path)):
            run0 += math.hypot(path[i][0] - path[i-1][0],
                               path[i][1] - path[i-1][1])
            if run0 >= AIM_AHEAD_MM:
                bi0 = i
                break
        tangent0 = math.degrees(math.atan2(path[bi0][1] - ay0,
                                           path[bi0][0] - ax0))
        turn0 = rf.wrap(tangent0 - q[2])
        if abs(turn0) >= AIM_TOL and room < PIVOT_SWEEP_MM:
            want_room = PIVOT_SWEEP_MM + PIVOT_ROOM_EXTRA
            # which way is "inward" from the nearest edge
            vx = vy = 0.0
            if q[0] - 0.0 == room:
                vx = 1.0
            elif 1300.0 - q[0] == room:
                vx = -1.0
            elif q[1] - 0.0 == room:
                vy = 1.0
            else:
                vy = -1.0
            inward = math.degrees(math.atan2(vy, vx))
            esign = 1.0 if abs(rf.wrap(inward - q[2])) <= 90.0 else -1.0
            travel = rf.wrap(q[2] + (0.0 if esign > 0 else 180.0))
            eff = math.cos(math.radians(rf.wrap(inward - travel)))
            short = want_room - room
            need_mm = min(TRANSLATE_MAX_MM, short / max(0.25, abs(eff)))
            print('\n  NOT ENOUGH ROOM TO PIVOT: a corner sweeps %.0f mm and '
                  'the nearest edge is %.0f mm away.' % (PIVOT_SWEEP_MM, room))
            print('    the one turn is %+.1f deg, which would swing a corner '
                  'off the carpet - and a pivot with a wheel off the carpet '
                  'turns the WRONG WAY, measured twice.' % turn0)
            print('    so: %s %.0f mm straight first, no turn at all '
                  '(%.0f%% of it goes inward)'
                  % ('FORWARD' if esign > 0 else 'REVERSE', need_mm,
                     100.0 * abs(eff)))
            if go:
                t0 = time.time()
                sx0, sy0 = q[0], q[1]
                while time.time() - t0 < 18.0:
                    qq = n.pose()
                    if qq is None:
                        break
                    if corner_room(qq[0], qq[1]) >= want_room:
                        break
                    if math.hypot(qq[0]-sx0, qq[1]-sy0) >= need_mm:
                        break
                    a = n.ahead(esign)
                    if a is not None and a < rf.STOP_AHEAD:
                        print('    corridor closed to %.0f mm - stopping '
                              'there' % a)
                        break
                    tw = Twist()
                    tw.linear.x = V_CURVE * esign
                    tw.angular.z = 0.0      # straight. no turn near an edge.
                    n.pub.publish(tw)
                    n.spin(0.05)
                n.stop()
                n.settle()
                q = n.pose() or q
                print('    now (%.0f, %.0f) hdg %.1f, %.0f mm of room'
                      % (q[0], q[1], q[2], corner_room(q[0], q[1])))
                # the curve was planned from the OLD pose - replan from here
                d2, why2 = rf.plan(target)
                if d2 is not None:
                    pts2 = [(p2[0], p2[1]) for p2 in d2['path']]
                    obs = n.obstacle_points()
                    print('    replanned from here: %d poses, %.0f mm'
                          % (len(pts2), d2['length_mm']))
                    path, clear, tight, ws = make_curve(pts2, obs, need)
                    print('    the curve now: %d points, %.0f mm, clearance '
                          '%s, tightest radius %s'
                          % (len(path), Curver._path_len(path),
                             ('%.0f mm' % clear) if clear else 'nothing near',
                             ('%.0f mm' % tight) if tight else 'straight'))
                    d = d2

        # the ONE turn: onto the curve's initial tangent
        ax, ay = path[0]
        bi, run = len(path) - 1, 0.0
        for i in range(1, len(path)):
            run += math.hypot(path[i][0] - path[i-1][0],
                              path[i][1] - path[i-1][1])
            if run >= AIM_AHEAD_MM:
                bi = i
                break
        bx, by = path[bi]
        tangent = math.degrees(math.atan2(by - ay, bx - ax))
        print('\n  aiming at the path %.0f mm along, at (%.0f,%.0f)'
              % (run, bx, by))
        need_turn = rf.wrap(tangent - q[2])
        print('\n  the one turn: the curve leaves at %.1f deg, the nose is at '
              '%.1f -> %+.1f deg' % (tangent, q[2], need_turn))
        if abs(need_turn) < AIM_TOL:
            print('    under %.0f deg - the curve absorbs it, not turning'
                  % AIM_TOL)
        if not go:
            print('\n  (nothing moved - pass --go)')
            return 0

        if abs(need_turn) >= AIM_TOL:
            ok, why = n.turn_to(tangent, 'onto the curve')
            if not ok:
                print('    the one turn failed: %s' % why)
                n.stop()
                return 1
            n.settle()

        print('\n  --- the curve, one continuous motion ---')
        ok, why = n.drive_curve(
            path, goal_yaw=(d['goal_arena'][2] if (face and
                            len(d['goal_arena']) > 2) else None))
        n.stop()
        q2 = n.pose() or q
        if not ok:
            print('\n  STOPPED: %s' % why)
            print('  at (%.0f, %.0f) hdg %.1f' % q2)
            return 1

        if face and target in ('M1', 'M2', 'M3'):
            zx, zy = d['zone_arena'][0], d['zone_arena'][1]
            want = math.degrees(math.atan2(zy - q2[1], zx - q2[0]))
            off_now = abs(rf.wrap(want - q2[2]))
            print('\n  --- facing %s ---' % target)
            print('    the run-in left the nose %.1f deg off %s'
                  % (off_now, target))
            # Only pivot if the run-in did NOT do the job. An in-place turn
            # costs 22-32 s, lands up to 15 deg out and drifts the body 100 mm,
            # so it is worth much less than it looks.
            if off_now <= 8.0:
                print('    close enough - not paying for a pivot that drifts '
                      '100 mm to gain %.1f deg' % off_now)
            else:
                n.turn_to(want, 'facing the marker')
            n.settle()
            q2 = n.pose() or q2
            got = rf.wrap(math.degrees(math.atan2(zy - q2[1], zx - q2[0]))
                          - q2[2])
            print('    nose is %.1f deg off %s' % (abs(got), target))

        gx, gy = path[-1]
        print('\n' + '=' * 66)
        print('  ARRIVED. (%.0f, %.0f) hdg %.1f, %.0f mm from the goal'
              % (q2[0], q2[1], q2[2], math.hypot(gx - q2[0], gy - q2[1])))
        print('=' * 66)
        return 0
    finally:
        try:
            n.stop()
            n.stop_spinning()
            n.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    sys.exit(main())
