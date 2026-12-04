#!/usr/bin/env python3
"""M3 in ONE FLUID MOTION — pure pursuit, steered by the lidar+IMU pose.

    ~/m3-pursuit            plan + DRY-RUN (forward-simulate), publish nothing
    ~/m3-pursuit --go       drive it
    ~/m3-pursuit M1 --go    any surveyed zone

This is the chassis-specific controller (the one piece that is ours, not a
stock ROS package). It consumes /fpms/arena_pose (the FUSED lidar+IMU pose,
mm + yaw) and emits geometry_msgs/Twist on /cmd_vel for the GENUINE Yahboom
X1 driver, which maps it straight through set_car_motion(vx, 0, wz):

    linear.x  = v      m/s   (forward)
    angular.z = omega  rad/s (+ = left)

NO straight bursts, no in-place spins: a single continuous pursuit of a
look-ahead point travelling along a planned route, with the commanded
curvature hard-capped to the chassis's tightest drivable radius so it can
never ask for a turn the body cannot make.

The DRY-RUN forward-simulates this exact controller (unicycle model) from the
live pose and checks the SIMULATED trajectory with safety.py — stays on the
mat, clears the obstacles by the body half-width + air, tightest radius is
drivable, and it actually arrives. If no single fluid motion reaches M3
around the obstacle, the dry-run says so and nothing is driven.

Tuning (V_NOM, R_MIN, LOOKAHEAD) is conservative and MUST be re-measured on
the first real run with the new driver — set_car_motion's response is the
board firmware's X1 kinematics, not drive_node's per-wheel PWM.
"""
import json
import math
import os
import signal
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, Int32, Int32MultiArray, String

SCRIPTS = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, SCRIPTS)
import safety as sf                                     # noqa: E402

# 2026-12-02 WARM START (roadmap step 1, operator: Rover 1 starts like Rover 2, warm). m3_pursuit_warm.py imports this
# module, makes the Pursuit node and keeps it fed BEFORE the press; main() then reuses that node ('n') and the start
# survey replays the scans already received ('buffered', first survey only). Cold runs: both stay unset - no change.
_WARM = {'n': None, 'buffered': False}

Q = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
ZONES_F = os.environ.get("FPMS_ZONES") or os.path.expanduser("~/.fpms_zones.json")   # FPMS_ZONES: dry-run another site

LASER_YAW = 6.0848
SELF_LO, SELF_HI = 90.0, 150.0          # the scanner sees its own cable here
# ...but only CLOSE: the cable returned 47-121 mm (D500 study), and on the
# 2026-10-21 board nothing of the rover shows beyond 543 mm. Dropping the
# whole 60 deg sector at every range blinded the survey: from the M3 stop
# (facing 147) it pointed straight back at the box and HOME, the box vanished
# from the plan, and stage 3's first leg home ran through it (caught in a dry
# plan, 2026-10-22). Past SELF_MAX_MM the sector is real arena.
SELF_MAX_MM = 0.0   # NEW CHASSIS 2026-11-03: the D500 sees NONE of the new body (40 scans: nothing under
                    # 400 mm anywhere), so the old cable sector is off - was 250
CELL = 50.0
MAT_W, MAT_H = sf.MAT_W, sf.MAT_H
EDGE = sf.ROVER_HALF + sf.AIR           # 170 mm: body + 25mm air (safe margin)
# Obstacle clearance the route needs, measured to REAL LiDAR points (see
# Pursuit.obstacles), for the WHOLE body (see _traj_clear). OBS_AIR is far
# wider than the mat's sf.AIR because the chassis SLIDES LEFT while it yaws
# left: the 20:32 run 2026-10-22 travelled 12-17 deg left of its own heading
# through the left curve after the box, so its track bent faster than the
# sim's and its left side met the box although the plan had 78 mm of air.
# 50 -> 100 that day: offline, the same start and survey give a route past
# the box at x~586 with 117 mm planned air, tightest 705 mm.
OBS_AIR = 135.0        # 2026-11-17 operator after M3: "it should've taken a slightly wider first turn ... look at
                       # M1's approach" - M1's route keeps ~259 mm, M3's hugged the prop at 225; 135 -> NEED 255: M3's dry run
                       # starts at 54.7 deg (was 58.9) and swings out to x 501 (was 461). Was 100
NEED = sf.ROVER_HALF + OBS_AIR          # obstacle clearance the route needs
SCAN_TOPIC = os.environ.get('FPMS_SCAN_TOPIC', '/scan_fixed')   # 2026-11-21: '/scan_merged' = LiDAR + depth camera (fpms_depth_scan.py)
APPROACH_MAX_DEG = 25.0  # 2026-11-24 operator: turn less (was 40). a head-on zone is approached at most this far off the straight line
HUG_R_MIN = 350.0       # 2026-11-21: M1/M3 hug routes (and their HOME retrace) plan + steer at this radius (was R_MIN 600)
HUG_HEADON = True       # 2026-11-21 operator: "It should HUG obstacle" - M1/M3 plan at TIGHT_NEED from the start
TIGHT_NEED = sf.ROVER_HALF + 70.0       # 2026-11-21: M1/M3's S-curve retry before straight legs (~90 mm of air, legs had 42)
STANDOFF_MIN, STANDOFF_MAX = 200.0, 700.0
# The goal sweep starts here; per zone it may start closer (ZONE_TUNE). For M3
# the pinned goal is 100 mm from the marker, so a sweep that began at 200 put
# every detour's stop 100+ mm further away than the straight-line run's.
ZONE_TUNE = {'M3': {'standoff_min': 100.0},
             'GOTO': {'standoff_min': 60.0}}   # 2026-11-18 Community tab: "go to certain areas" - stop close to the spot
TUNE = {'standoff_min': STANDOFF_MIN}       # set by main() for the zone it drives
WANT_EDGE_MM = 40.0    # M3 is a CORNER marker; 150 forced the goal 560mm out.
#                        40 lets the smooth curve reach ~320mm and still clears
#                        the mat edge by 40mm of air beyond the body+air margin.
# 40 mm, NOT 120. The lane search takes the FIRST offset that clears, so a
# coarse step means one marginal obstacle cell moves the lane a whole quantum
# and reshapes the entire route. Measured 2026-10-18 from the same start and
# goal, minutes apart:
#     16 cells -> lane x~502, corners 30/34 deg -> sim ARRIVES
#     17 cells -> lane x~621, corners 40/45 deg -> sim FAILS (off the mat)
# With 40 mm the same cell moves the lane 40 mm instead of 120.
PASS_STEP = 40.0                        # lane-offset search step
# Round corners to this multiple of R_MIN when the room allows, so the path's
# own curvature does not consume the whole steering budget. 1.3 leaves roughly
# a quarter of the command authority for cross-track correction.
ROUND_MARGIN = 1.3

# --- pure-pursuit tuning (set_car_motion units). CONSERVATIVE. Tune on run 1.
V_NOM     = 0.18        # m/s cruise — above set_car_motion's low-speed deadband
V_SLOW    = 0.18        # m/s inside SLOW_AT. MEASURED 2026-10-18 on the X1 driver:
#                        0.10 moves 0 mm (below the chassis deadband), 0.18 moves.
#                        This chassis has NO usable slow speed (stick-slip), so the
#                        near-goal creep is REMOVED (=V_NOM): it holds a sustainable
#                        speed to the goal and stops at ARRIVE, rather than slowing
#                        into the deadband and STALLING short. Momentum carries the
#                        final mm; the standoff margin absorbs any stick-slip coast.
# ===================== WHY 780 WAS THE WRONG FLOOR =====================
# R = v / w. R_DRIVABLE 780 is not a chassis limit, it is 0.18 / 0.228 - the
# radius this rover can hold AT CRUISE SPEED. Measured chain, 2026-10-19:
#
#   the driver does NOT clamp: Mcnamu_driver_x1's cmd_vel_callback reads
#     angular_limit into self.angular_limit and NEVER APPLIES IT - w goes
#     straight through to set_car_motion
#   set_car_motion does NOT clamp: it packs v_x,v_y,v_z as int16 and writes
#     serial. No limit anywhere in software.
#   so the ceiling is traction and firmware: ~13 deg/s = 0.228 rad/s while
#     rolling, which is exactly the 790 mm crab radius of the PROVEN deep
#     curve (246 mm clearance, one fluid motion, 0 reversals).
#
# AND THE M3 ROUTE ONLY EVER NEEDS 738 mm. Measured from HOME against the live
# scan by sweeping the floor:
#
#     R_MIN 780 -> NO      R_MIN 700 -> NO
#     R_MIN 620 -> YES, clearance 200 mm, tightest actually needed 738 mm
#
# It was being refused by 42 mm. 738 mm needs v = 0.738 * 0.228 = 0.168 m/s, a
# 7% slowdown from V_NOM and far above the ~0.10 m/s stick-slip stall.
#
# So the follower now SLOWS INTO A TIGHT CURVE instead of refusing it. That
# keeps it ONE CONTINUOUS CURVING MOTION - no straight legs, no in-place
# pivots - which is what the operator has asked for repeatedly and what the
# chassis can actually do.
W_ROLL_MAX = 0.228      # rad/s, MEASURED roll-turn rate (13 deg/s)
V_MIN_CURVE = 0.14      # m/s floor. Above the ~0.10 stall; allows R >= 614 mm.
# 650 -> 600 on 2026-10-22. Run 2 drove a STRAIGHT route into the box at
# (116-322, 1021-1072): that survey missed the box. With the box seen, the
# straight route is correctly rejected (148 mm < 170), and at 650 no smooth
# route existed at all - the S-curve round the box's right side did not fit
# between the box and the goal. At 600 it does (sim tightest 600 mm). At the
# V_MIN_CURVE floor that asks 0.23 rad/s, just over the unassisted W_ROLL_MAX;
# 650 was set when the chassis delivered a third of every turn command, and
# the gyro yaw-rate loop now delivers 1.08x of it (run 2).
R_MIN     = 600.0       # planning floor. Was 650; before that
                        # sf.R_DRIVABLE (780) which is the CRUISE-SPEED radius:
#                        every commanded turn is >= 780. (safety.R_DRIVABLE was
#                        measured on the old drive_node; set_car_motion's real
#                        min radius is unproven - watch the final M3 turn run 1.)
R_MIN_TOL = 40.0       # the sim's 140mm-chord circumradius reads ~10-20mm under
#                        the clamped radius; tolerate that in the verdict only.
LOOKAHEAD = 350.0      # mm look-ahead distance (cruise)
LOOK_MIN  = 150.0      # mm: shrink the look-ahead near the goal so the pursuit
#                        TUCKS INTO the goal instead of sailing past it.
ARRIVE    = 45.0       # mm: close enough to the goal
FRONT_SPARE_MM = 100.0  # front guard near the goal: nose's end + this (coast ~50 + 50 spare), 2026-11-04
# STEER THE COURSE, NOT THE NOSE - 2026-10-22. While it yaws left this chassis
# travels 6-9 deg LEFT of where its nose points (20:47 run: nose 83, track 92
# at y 1085), so pursuit on the nose heading let the track drift 30-66 mm left
# of a correct plan and curve back ~1 s early. Pursuit now sees nose + measured
# slip: the course over the last COURSE_WIN_S against the nose heading at the
# MIDDLE of that window, so ordinary turning is not read as slip.
COURSE_WIN_S = 0.6     # s of track the course is measured over
COURSE_MIN_MM = 40.0   # below this much travel there is no course to measure
SLIP_MAX = 12.0        # deg: never correct by more than this
SLIP_EMA = 0.3         # smoothing per control cycle
SLOW_AT   = 300.0      # mm from goal -> ramp speed down
RATE      = 20.0       # Hz control loop
CMD_DT    = 1.0 / RATE
SIM_T_MAX = 60.0       # s dry-run simulation cap

# Run-in alignment (operator 2026-10-18): a STATIONARY turn to aim at the path
# before the fluid pursuit begins - set_car_motion(0,0,w). From HOME it is
# small (already pointing up the mat); it does a real turn whenever the start
# heading is off, and gives the pursuit a clean entry.
RUN_IN_LOOKAHEAD = 350.0   # mm: aim at the pursuit's first look-ahead point
RUN_IN_TOL   = 6.0         # deg: close enough, stop turning
# FPMS TURN (operator 2026-11-03): the run-in turn is FOUR EQUAL motor duties on /fpms/motor_pwm, never
# the board's per-wheel speed control (that let the stiff M3/M4 side stall: -17.5 deg in 9 s). Right
# turn: M1 M2 +, M3 M4 -; left: the reverse. ONE duty, raised/lowered to hold TURN_RATE_DPS on the gyro.
# STICK-SLIP (measured 2026-11-03, right turn from HOME, all four equal): 30% -> 0 deg, 50% -> a 9 deg
# jerk then stuck, a ramp to 85% -> 1.6 deg/s, 100% -> breaks free at 91 deg/s. It needs nearly full
# power to START sliding and much less to KEEP sliding. Research fixes (impulsive start + dither):
TURN_KICK_DUTY = 100.0    # breakaway: until the gyro sees the turn
TURN_MOVING_DPS = 6.0     # ...this fast, in the right sense -> hold
TURN_HOLD_START = 40.0    # operator 2026-11-03: ONE FLUID MOTION - all four start together at ~40%
TURN_HOLD_MIN = 50.0
TURN_HOLD_MAX = 100.0
TURN_RATE_DPS = 12.0      # 'slowly' - the yaw rate the one hold duty is closed on
TURN_PWM_KI = 4.0         # duty per (deg/s of rate error) per second
TURN_DITHER = 0.0  # operator: no jerks (was 15)
TURN_DITHER_OLD = 15.0        # +- duty square wave on the hold: keeps the tyres sliding (no re-stick)
TURN_DITHER_HZ = 5.0
TURN_STALL_DPS = 2.0      # slower than this for TURN_RESTICK_S in hold = it stuck again -> kick again
TURN_SPIN_SPEED = 40      # operator: in-place turn = the board's own spin at a constant ~40 (one fluid motion)
TURN_DUTY_START = 40.0    # operator: 'continuous motion at around 40%' - ONE duty on all four
TURN_DUTY_MIN, TURN_DUTY_MAX = 35.0, 100.0
TURN_RATE_MIN_DPS = 6.0   # turning slower than this -> the one duty creeps up
TURN_RATE_MAX_DPS = 20.0  # faster than this -> it eases off
TURN_RAMP_UP = 15.0       # %/s - slow, so it never jerks
TURN_RAMP_DOWN = 40.0     # %/s
TURN_RESTICK_S = 1e9       # operator: no re-kick jerks - a stuck wheel gets more duty smoothly instead
TURN_WHEEL_V0 = 250.0     # counts/s: the common wheel speed a hold starts at (4.968 counts/mm -> ~50 mm/s)
TURN_V_MIN, TURN_V_MAX = 60.0, 1500.0
TURN_V_KI = 8.0           # common wheel speed per (deg/s of yaw-rate error) per second
TURN_W_KI = 0.25          # one motor's duty per (counts/s of its speed error) per second
TURN_KICK_S = 0.0  # operator: no kick - one fluid motion (was 0.15)
TURN_KICK_S_OLD = 0.15        # the kick is a FIXED pulse: waiting for the gyro to see motion let it reach
                          # 77-91 deg/s before the hold began (20 deg of a 45 deg turn in the kick)
FUSED_RATE_WINDOW_S = 0.2 # yaw rate for the hold = change of the fused heading over this window
RUN_IN_W     = 1.0  # 2026-11-15: 0.8 asked each side for 0.08 m/s - the carpet's stick zone: M1's last HOME turn
                    # stalled a wheel (M1 encoder 0) and crept ~180 mm forward, NOT HOME. 1.0 = W_CMD_MAX (proven), as
                    # the refill's turns (GT_W) - they turned 81 for 80 in place today.
TURN_HOLD_K = 3.0       # STATIONARY TURNS (2026-11-15, operator: "it went forward WHILE turning ... recurring ... make it
TURN_HOLD_VMAX = 0.08   # never happen again"): in every RIGHT pivot today M3 ran FORWARD (+97, +56, +647) while M4 went
TURN_HOLD_DEADBAND_MM = 3.0   # back - the rover crabbed (M1's first turn at HOME moved it 125 mm, the refill's 244 mm). The
                        # four encoders' MEAN travel is that drift (a true pivot = 0): every turn pushes back against it.
RUN_IN_W_0811 = 0.8  # operator's simple test 2026-11-03 (w 0.8): right 45 -> -54.8, left 45 -> +49.5 real, ~3 s
RUN_IN_W_OLD = 1.0         # rad/s in-place turn rate. NEW CHASSIS 2026-11-03 (motion test): 0.4 -> 1.1 deg/s
                            # (stalls), 0.7 -> 5-6, 1.0 -> 8.3-9.6, 1.3 -> 12-14 deg/s. Was 0.4 (old chassis 8-11 deg/s).

# ===================== THE TURN OVERSHOOTS. THIS IS WHY. =====================
# Observed four times by the operator on 2026-10-18/19: "IT overshot again. by
# a lot." The loop below commanded until the pose said it had ARRIVED, then
# stopped. Two things then keep happening after the command stops:
#
#   1. THE BOARD LATCHES ITS LAST MOTOR COMMAND. Killing the sender does not
#      stop this chassis - that is why ~/estop exists and writes raw serial.
#      So "stop publishing" is not "stop turning".
#   2. THE CHASSIS COASTS. Rover 2 measured its own coast directly and found it
#      is NOT negligible and NOT symmetric: fwd_lead 54.9 mm, rev_lead 67.2 mm.
#
# ROVER 2'S FIX, and it is one line of arithmetic (fpms_missions.py:5525):
#
#       stop_at = abs(target_rad) * TURN_COAST_FACTOR      # 0.93
#
# It stops commanding at 93% of the target and lets the coast finish the turn.
# Its measurement discipline is what makes that honest: the recorder waits for
# SETTLE_S *and* for the wheel ticks to stop changing, so "coast is therefore
# INSIDE the measurement ... recorded, not the displacement at the moment the
# wire was cut."
#
# WHY A LEAD IN DEGREES AND NOT A FACTOR. A 0.93 factor leads a 40 deg turn by
# 2.8 deg and a 5 deg trim by 0.35 - but the coast is a property of the
# chassis stopping, not of how far it travelled, so it is very nearly CONSTANT.
# Scaling it by the target under-corrects exactly the small corrections that
# are most common (Rover 2 measured 51% of its turns under 12 deg).
#
# WHY IT IS SAFE TO BE WRONG HIGH. Undershooting the run-in heading is almost
# free: the pursuit controller corrects heading continuously, every cycle, for
# the whole leg. Overshooting starts the rover pointing ACROSS its own path,
# which is the condition the cross-track term then has to fight. So this biases
# toward stopping short, deliberately.
#
# AND IT IS MEASURED, NOT ASSUMED. run_in_turn now records the heading at the
# moment it stops commanding, waits STOP_SETTLE_S, records it again, and the
# difference IS the coast. That number is persisted - bounded, see
# turn_lead_deg() - so the second run uses what the first one measured.
# MEASURED 2026-10-19 21:12 on the first supervised run: the turn cut early,
# settled, and the coast was 0.24 DEGREES. This chassis does not coast on a
# turn in any meaningful way - it stops when the command stops, because the
# wheels are scrubbing sideways against the carpet rather than rolling.
#
# THE 6.0 DEFAULT WAS THEREFORE 24x TOO LARGE AND CAUSED AN UNDER-TURN. The
# operator's report was exact: "it ended in between M1 and M3, which means it
# didn't turn enough". The run-in stopped ~5.8 deg short of its target and
# m3_pursuit has NO cross-track adaptation to recover that, so the error
# persisted the whole leg and put the rover right of M3.
#
# I had reasoned that being wrong HIGH was the safe direction because an
# undershoot is corrected by the controller. That is true for live_m3, which
# adapts its gain. It is NOT true for m3_pursuit, whose gain is fixed - there
# the initial heading error is simply carried. The safe direction depends on
# which follower you are feeding, which I did not account for.
#
# 0.5 keeps a hair of lead for the latch, and the learned value (0.24) is what
# actually gets used now that the rover has measured itself.
TURN_LEAD_DEG_DEFAULT = 0.5     # measured coast is 0.24 deg; see above

# ============ WHY A CLOSED-LOOP TURN ON THE LIDAR POSE CANNOT WORK ============
#
# MEASURED 2026-10-19, the operator's supervised run, from the live trace:
#
#   290-305s   v 0.00, w -0.40 commanded CONTINUOUSLY for 16 seconds
#              heading moved 90.12 -> 91.01   = 0.9 deg in 16 s
#              score fell 0.98 -> 0.80
#   306.4s     pose JUMPED to (657.6, 414.9) hdg -37.12, "moved 447 mm"
#
# The rover cannot travel 435 mm in 1.1 s with v = 0. That jump is the
# LOCALISER CATCHING UP, not motion. The turn loop saw "0.9 deg turned, keep
# going", held w for 16 s, and the rover span roughly 127 deg. It ended at
# (983, 196) facing -13, lost, score 0.82.
#
# This is a trap already written down for this rover:
#   "slam LAGS then JUMPS while turning (said +1.7 deg for a +30 deg turn);
#    BURST WITH THE GYRO, READ SETTLED SLAM BETWEEN BURSTS;
#    A FROZEN POSE LOOKS PERFECT."
#
# A correlative scan matcher has nothing to lock onto mid-rotation: every
# bearing changes at once, so it holds its last fix - which reads as "not
# turning" to anything closing a loop on it. The coast fix earlier tonight
# addressed the wrong mechanism entirely: coast is 0.24 deg and irrelevant
# beside a 16-second runaway.
#
# SO: turn in SHORT BURSTS. Integrate the GYRO during a burst, because a gyro
# measures rate and does not care that the scene is moving. STOP between
# bursts, let the pose settle, and only then read the LiDAR heading to decide
# what is left. The gyro is the actuator's feedback; the LiDAR is the auditor.
#
# The gyro over-reads: "raw /imu/data_raw doubles every rotation", measured
# 2.12x against slam, so every integrated angle is divided by GYRO_OVERREAD.
# BURSTS WERE WRONG FOR THIS CHASSIS. Measured 2026-10-19: the gyro reached
# the node fine (-0.19..+0.14 deg/s at rest) so the turn did run - but it
# achieved almost nothing and the rover drove on without having turned.
#
# 0.45 s pulses separated by 0.5 s stops do not move Rover 1. Its own working
# spin tool is recorded as holding ONE CONTINUOUS COMMAND, and the old
# 'cannot turn in place' numbers turned out to be an artifact of timing a
# wrapper rather than the chassis. A pulse short enough to be safe is too
# short to break static friction here; Rover 2's MIN_PULSE_S 0.35 was measured
# on ITS chassis and does not transfer.
#
# So: ONE continuous command, closed on the GYRO. The gyro measures RATE, so
# unlike the scan matcher it does not go blind while every bearing changes at
# once - which was the real cause of the 16-second runaway. Continuous solves
# the response problem; gyro-closed solves the frozen-pose problem.
# WRONG-WAY DETECTION. My first continuous turn integrated abs(gyro), which
# accumulates rotation MAGNITUDE and is therefore blind to direction: if the
# rover turned the wrong way, `turned` still counted up and the loop stopped
# after 32 degrees of turning AWAY from the target. Observed 2026-10-19 - the
# operator's report was "it overshot the turn and you got it opposite", which
# is exactly what that bug produces.
#
# Now the integration is SIGNED and compared against a SIGNED target, and a
# turn that moves away from the goal is aborted rather than completed. Rover 2
# guards the same way with TURN_WRONG_WAY_DEG = 8.0, and its reason applies
# here: a wrong-way turn is not a tuning error, it is a sign error, and no
# amount of waiting makes it arrive.
TURN_WRONG_WAY_DEG = 8.0   # abort if the gyro says we went this far the wrong way
TURN_SETTLE_S = 0.50    # s of stillness before the pose is believed again
TURN_T_CAP = 12.0       # s hard cap: at ~9 deg/s that is ~108 deg, far more
TURN_MIN_DPS = 6.0      # slowest in-place turn rate measured (8-11 deg/s typical)
                        # than any run-in needs, and it bounds a dead gyro
# MEASURED 2026-10-19 against the RAW SCAN SHIFT, not against slam:
#
#     +0.9 for 4.0 s:   raw scan +48.24 deg   gyro +45.80   ratio 0.95
#     -0.9 for 4.0 s:   raw scan -76.32 deg   gyro -76.66   ratio 1.00
#       (67 and 106 beam shifts, so quantisation is under 1%)
#
# THE GYRO DOES NOT MEANINGFULLY OVER-READ. The stored 2.12 was wrong by a
# factor of two, and dividing by it made every turn believe it had rotated
# HALF as far as it really had - so it turned about TWICE as far as asked.
# That is the overshoot, in one constant.
#
# Why 2.12 was ever believed: it was calibrated AGAINST SLAM, and slam LAGS
# during rotation. In the same runs slam read 41.70 against a true 48.24 and
# 73.96 against 76.32 - it under-reports, which inflates the apparent
# over-read of anything compared to it. This is the second constant tonight
# that was wrong because it was measured against the wrong reference; R_MIN
# 780 was the other, being a cruise-speed radius recorded as a chassis limit.
#
# A small-angle check is not good enough either: a 1.2 s turn gave a 3-beam
# shift (2.16 deg, +-17% quantisation) and implied 1.43. Use large rotations.
GYRO_OVERREAD = 1.00    # measured; see above
GYRO_TOPIC = '/imu/data_raw'
FUSED_WAIT_S = 8.0           # 2026-12-04: odom_node segfaulted at boot -> no /odom -> every M1 refused its first turn.
                             # The launch now RESPAWNS odom_node (back ~2 s, data ~4-7 s): a turn waits for it only until
                             # FUSED_WAIT_S after its last sample (or this node's start), then turns on the RAW GYRO.
TURN_LEAD_MIN, TURN_LEAD_MAX = 0.0, 25.0
STOP_SETTLE_S = 0.45            # Rover 2's FPMS_MISSION_STOP_SETTLE_S
LEARNED_PATH = os.path.expanduser('~/.fpms_rover1_learned.json')

# 2.0, down from 3.5. MEASURED 2026-10-19: startup was 7.04 s before the
# first Twist - 3.03 s of DDS discovery (a fresh process finding the
# publishers, and not reducible from here) plus 3.51 s of survey. The operator's
# complaint was that it takes far too long to start driving, and the survey is
# the only part of that I control.
#
# 3.5 s was set when this survey read RAW /scan with a varying bin count and
# its own looser floor, so it needed the extra samples to be stable. It now
# reads /scan_fixed - 500 constant bins, 170 mm floor, self-returns already
# inf - and the scan measures steady at 3.3% spread. Note also that the loop
# samples at 20 Hz while scans arrive at 10, so it counts each scan about
# twice: "64 sweeps" is really ~32 distinct ones. 2.0 s still gives ~20
# distinct scans against a 30% solidity floor.
OBS_SECONDS = 2.0      # survey window - see above
OBS_FRAC    = 0.30     # solidity floor; see Pursuit.obstacles for why 0.18
OBS_EDGE_FRAC = 0.05   # a cell this often hit NEXT TO a solid one is its edge
                       # let the cell count swing 21..31 on an unchanged arena

# 2026-12-02 FAST HOME (operator, after the #69 collision with Rover 2 at the tree: "rover 1 needs to start getting home
# faster"). SWITCH: the file ~/.fpms_fast_home exists. ON: the HOME leg's planning surveys stack HOME_SURVEY_S (and at
# least HOME_SURVEY_MIN samples: ~12 instead of ~36 - 1 s less standing at the tree, 1 s less after the undock), and the
# reverse drive starts right after the tail-first turn instead of a 2-3 s settle (drive_path's own start check still
# waits for a trusted LiDAR lock). OFF (no file) = exactly the saved behaviour. The warm HOME start is
# m3_pursuit_warm.py --home (fpms-m3-warm-home.service).
FAST_HOME_F = os.path.expanduser('~/.fpms_fast_home')
HOME_SURVEY_S = 0.6
HOME_SURVEY_MIN = 12


def _fast_home():
    return os.path.exists(FAST_HOME_F)


# ---- THE POSE-LOCK GATE -------------------------------------------------
# The fused pose is only as good as its ABSOLUTE anchor, and that anchor is
# the correlative match against ~/arena_ref.npz. Measured 2026-10-18 with the
# rover parked in front of M1 - i.e. out where this very route goes:
#
#     score 0.447 / 0.459 / 0.453      (0.998 at HOME after re-recording)
#     /fpms/lidar_pose jumped y 1.32 m -> 0.363 m -> 0.36 m between samples
#     ONE SECOND apart, rover STATIONARY - a 960 mm jump
#
# AND /fpms/pose_ok STAYED TRUE THROUGHOUT. The watchdog only alerts when the
# fused and LiDAR poses disagree WHILE THE LIDAR IS CONFIDENT; at 0.45 it is
# not confident, so it says nothing and the run steers on a bad lock. That
# blind spot is why this gate watches the SCORE directly rather than trusting
# pose_ok alone.
#
# Tolerant of single bad scans (the match dips as the view changes), but it
# will not drive on a sustained bad lock.
# Set from M3 run 1, matched to fpms_pose_r1's MIN_SCORE: a confidently WRONG
# place scored 0.31, a verified-correct pose mid-arena 0.51-0.67, HOME 0.85.
# 0.60 sat above the correct mid-arena readings and stopped a good run.
LOCK_TURN_GRACE_S = 6.0   # the pose node makes no fixes while turning in place: allow the score to age this much
                          # longer while (and just after) the fused heading shows a turn (2026-11-03 HOME retrace)
SCORE_MIN   = 0.45     # below this the match is ambiguous, not a pose
# TIME, not cycles. This used to be SCORE_BAD_N = 10 consecutive cycles at
# 20 Hz, which is only "0.5 s" if the score arrives at 10 Hz. fpms_pose_r1
# publishes it at 2 Hz, so a SINGLE bad fix was held for all 10 cycles and
# stopped the rover. A duration means the same thing at any publish rate.
SCORE_BAD_S = 1.5      # s the lock must stay bad, continuously, before we stop
# LEGS AWAY FROM HOME. The reference map was recorded at HOME, so the match
# score falls with distance: stage 2's first run (21:34, 2026-10-22) drove
# leg 1 perfectly to (108,1264) and then REFUSED leg 2 at a steady 0.42.
# Below MIN_SCORE fpms_pose_r1 only stops CORRECTING - the pose holds on wheel
# and gyro odometry, good over a ~1 m straight leg - so a leg that starts away
# from HOME drives on this floor instead, with the same SCORE_BAD_S timer, and
# does not need a fix accepted in the last 3 s. At HOME it stays strict.
# 0.35 -> 0.25 and for the WHOLE drive (21:58 legs run stopped at (153,1590),
# score 0.30-0.33; 22:26 smooth run stopped mid-curve at (495,1622), 0.42). In
# both modes only the START at HOME is strict (SCORE_MIN); while driving the
# floor is this - fpms_pose_r1 holds the pose on odometry between fixes.
LEG_SCORE_MIN = 0.25
FOREST_START_MIN = 0.45   # the start-of-drive lock at HOME; a SITE's start_lock_min overrides it (forest: 0.33). FOREST 2026-11-06: the start-of-drive lock at HOME (was SCORE_MIN 0.45). Among the trees the
#   LiDAR match is weaker: 0.46 standing at HOME, 0.39 after the run-in turn -> M3 #73 refused 'lidar lock 0.39'.
#   ARENA value: SCORE_MIN (0.45).
START_WAIT_S = 3.0      # s the start check waits for a good lock before refusing
# NEW CHASSIS 2026-11-03: HOME is where the SCANNER stands in the start box. The new scanner sits
# 71 mm further back and 37 mm further left there (fit of the HOME scan against the Oct 25
# HOME scan, inlier median 9 mm), so HOME moves and M1/M3 stay where they are on the carpet.
HOME_XY = (186.0, 245.0)            # was (223, 316) on the old chassis
# THE WATER POINT (2026-10-25): midway between the two rovers' homes - the
# operator's definition, derived exactly as Cortex's panel_map.WATER does, so
# the two never disagree. Rover 2's home is measured off the same photograph.
ROVER2_HOME_XY = (1098.0, 346.0)
# the water point is a PLACE on the carpet (midway between the two start boxes, old frame):
# fixed, so moving Rover 1's scanner-HOME does not move the water station
WATER_XY = (660.5, 331.0)

# ---- INNER YAW-RATE LOOP --------------------------------------------------
# MEASURED, M3 run 1: pursuit commanded +58 deg of turning while rolling and
# the rover achieved +19 deg - a ratio of 0.33. Distance tracked at 0.99, so
# the pose was right; the CHASSIS simply turns a third as hard as it is told,
# because four skid-steer wheels scrub. Result: 125 mm wide of the route.
# So pursuit's omega is now treated as the yaw rate we WANT, and this loop,
# closed on the gyro, makes the rover achieve it:
#     w_cmd = w_want / YR_SLIP  +  YR_KP * err  +  YR_KI * integral(err)
# The gyro is the right sensor: measured 0.95-1.00 against the raw scan shift,
# and it already closes the run-in turn, which landed within ~2 deg.
# GAINS, tuned in simulation against a chassis model that reproduces run 1
# (no loop -> ratio 0.31 predicted vs 0.33 measured), then checked with the
# REAL 10 Hz gyro held between samples plus noise. Steady-state ratio:
#     slip  0.33   0.45   0.60   0.80        (the chassis' true turn efficiency)
#           0.96   0.99   1.00   1.01        zero oscillation at the MEASURED 0.33
# The first gains (FF 0.33, KP 1.0, KI 0.5, IMAX 0.30) were exact at 0.33 but
# OVER-turned 16-55% if the chassis is better than one run suggested, because
# the 0.30 integrator clamp could not claw back a too-strong feed-forward.
# Over-turning here cuts INSIDE the curve, toward the other obstacle.
# So the feed-forward is deliberately optimistic (assumes 0.50, not the
# measured 0.33) and the integrator supplies the rest: at the measured slip it
# lands slightly UNDER, which is the safe side on this route.
# Below slip ~0.25 nothing helps: 0.28 / 0.25 > W_CMD_MAX. That is physics.
YR_SLIP   = 0.85       # 2026-11-17 operator: "it over-curved a little" - M3 achieved 1.29x the yaw asked (M1 1.54x) with
                       # 0.70 (a 1.43x feed-forward boost); 0.85 = 1.18x. Was 0.70: # FORWARD feed-forward slip assumption. NEW RUBBER WHEELS (operator 2026-11-15 19:25: "it over-curved
                       # going there ... adjust to our new wheels"): at 0.50 the outbound drives over-turned 1.32-1.41x
                       # (19:13 M1, 19:18 M3; before the wheel change 0.58-0.93), 0.50 * 1.41 = 0.70. Old wheels run 1: 0.33
YR_SLIP_ZONE = {'M3': 0.90}   # 2026-11-17 18:25 operator: "M3 curved a couple degrees too much" (the arc swung to 112, settled
                             # 103) - M3 only, gentler; M1 stays 0.85 ("chef's kiss", ratio 0.88-1.01)
_YR_ZONE = [None]
YR_SLIP_REV = 0.50     # REVERSE: kept - the 19:19 HOME reverse read 0.90 at 0.50
YR_KP     = 2.0        # per rad/s of yaw-rate error
YR_KI     = 2.5        # integral gain
YR_I_MAX  = 2.0        # rad: integrator clamp, large enough to correct the FF
W_CMD_MAX = 1.0        # rad/s ceiling on what we send. Pivots are proven at
                       # w 1.0 (25 deg/2.5 s), so this is inside tested ground.


# ROVER 2's STRONGTURN ON ROVER 1 (2026-11-15; the operator: "IT OVER TURNED, AND IN ITS TURN IT WASN'T STATIONARY - ASK
# R2 HOW TO FIX THE CODE"; numbers from the Rover 2 session, method = rover2_pkg/motion.py StrongTurn). Raw PWM BURSTS on
# /fpms/motor_pwm, EQUAL duty on all four (left one way, right the other - no side ever stops), each burst sized to the
# remaining angle at the FASTEST rate anyone believes in (so it lands on the target or short, never past), then STOP,
# settle 0.9 s, MEASURE standing still, learn ONE speed factor, burst again until within 1.5. No board speed PID, no
# encoder-drift hold (the encoder mean is junk in a slipping pivot - feeding it back DROVE the creep: +373 mm).
ST_RATE_DPS = {65: 43.0, 60: 38.0, 55: 22.0, 70: 49.0, 62: 30.0}   # 16:28 measured x0.27-0.87 of 49 at duty 70; the static
                                                          # numbers stay ABOVE the real rate so a burst never passes
ST_DUTY_BIG, ST_DUTY_SMALL = 65, 55    # 17:16 at 60 the first 2 s burst turned only 22 deg (x0.29) and the turn slid
                                       # ~120 mm: too little power, the wheels scrub; 70 was "too fast" (16:30) -> 65
ST_SMALL_BELOW_DEG = 15.0
ST_TOL_DEG = 3.0         # 2026-11-15 19:20: Rover 1's SMALLEST correction is ~6 deg (asked +2.8 -> +7.6, -4.8 -> -10.1,
                         # -2.6 -> -6.5, +3.9 -> +7.8): correcting under 3 made it worse, and 8 starts/stops cost the
                         # gyro ~13 deg ("it overturned by 10-15 degrees"). Was 1.5.
ST_ACCEPT_DEG = 3.0
ST_SETTLE_S = 0.9
ST_MIN_S, ST_MAX_S = 0.12, 2.0
ST_MAX_BURSTS = 10
ST_M4_BOOST = 1.0                      # 16:4x the loose motor was REMOUNTED: lifted all four 3866-4431 (M4 was 1832); was x1.4. Rover 2
                                       # session's stopgap x1.4 (capped 100) until M4 is fixed in hardware
_ST_SPEED = {"speed": 1.0, "hist": []} # ONE learned factor (median of the last 3 measured/static ratios, 0.2-1.5)


# STATIONARY TURN = ROS ROTATE-IN-PLACE (operator 2026-11-15 17:45: "M2 and M3 are sleeping, M1 and M4 SUPER fast, the
# motors face the wrong direction while turning. At ALL stationary turns the motors are at the SAME exact medium speed.
# Turning RIGHT: top-left and bottom-left ALWAYS forward, top-right and bottom-right ALWAYS backward. Listen to the
# LiDAR and IMU."). The raw /fpms/motor_pwm bursts bypassed the motor board's wheel layout and its per-wheel speed loop.
# Now the ROS way (diff_drive_controller kinematics; Nav2 RotationShimController): a Twist with ONLY angular.z - the
# board's set_car_motion turns the two sides at EQUAL speed in opposite directions, every wheel closed on its own
# encoder - at a medium rate with Nav2's acceleration limit, stopped on the IMU, settled, measured, corrected to 1.5.
ST_W = 0.9               # rad/s: medium, all four wheels the same speed (17:50 operator: 1.2 "too harsh")
ST_W_MIN = 0.7           # never slower (the board turns each wheel ~1000 counts/s per rad/s: 0.7 = ~140 mm/s)
ST_ACC = 1.6             # rad/s^2: a softer start and stop than Nav2's 3.2 example (17:50 operator: "too harsh")
ST_LEAD_DEG = 2.0        # stop this early: the coast after the command stops
ST_TRIES = 3             # rotate, settle, measure, correct
MICRO_STEPS = 3          # competition prep 2026-11-18: a correction under ST_ONE_SHOT_DEG = up to 3 micro turns (cmd_vel
                         # 0.8 rad/s, closed on the fused yaw: it UNDER-turns ~50 %, never overshoots) - a StrongTurn
                         # rotation there kicked ~9 deg (asked -4.5 -> -14.7, +3.6 -> +6.9, -5.7 -> -10.9, +6.3 -> +12.0)
ST_MICRO_RETRY_DEG = 15.0  # 2026-12-02 #62: a RETRY (or a stuck rotation's rest) under this = micro turns
ST_ONE_SHOT_DEG = 8.0    # 2026-11-18 audit A: a turn under this gets ONE rotation - the smallest real rotation is ~6-9 deg,
                         # so retrying toward 3 deg rocked it (refill 18:59 -10.9/+9.4/-7.6, HOME -8/+6/-7); callers re-check
ST_WHEEL_SLEEP_CPS = 80.0
# EQUAL-POWER PIVOT (2026-11-15 18:2x ground test, operator "YESSS it works"): the board's speed loop (Twist angular
# 0.9-1.2) left M3 at 0 counts/s for whole turns - the same duty starvation as 2026-10-17. ALL FOUR at ONE raw duty
# turn all four wheels the right way: duty 70 M3 -161 (barely), 85 M3 -599, 100 M3 -1734; 48 / 132 / 242 deg per 1.2 s.
ST_PWM_DUTY = 75         # the one duty on all four motors (right: M1 M2 +, M3 M4 -). 19:20 operator: "slow down
                         # turns by 30%" - 80 ran 96-121 deg/s, 75 ~70-80 (40 at 70, ~110 at 80, measured)
ST_PWM_DUTY_BASE, ST_PWM_MIN, ST_PWM_MAX = 76, 70, 80   # 2026-11-17: 63-64 was under M3's backward
                          # breakaway (#106: M3 0 at 64 x 12.0 V); 11-15's 75 at ~11.2 V moved it -> 70 at 12.4 V, 76 at 11 V. Was 68, 63, 75   # 2026-11-16 (Rover 2 session, after the rollback to
                          # R1-M3-WORKS): operator "turns are too fast" - main duty = clamp(round(68 x 11 / battery V), 63, 75):
                          # 63 at 12.2 V (the slowest that still moves; below it NOT TURNING), 68 at 11 V, the tag's 75 at most
ST_SPIN_MODE, ST_SPIN_SPEED = True, 60   # (55 -> 60, Rover 2 review: 55 left M3 at -263, 60 drives it at -580; ~80 deg/s,
                         # stopped on the heading with the learned coast. Below 55 it stalls.)
_SPIN_NOTE = True   # 2026-11-17 STATIONARY TEST (operator: "M3 still doesn't move - run a stationary
                         # test"): M3 ALONE reverses (-1302 c/s) but in an equal-power pivot it stalls (-86) while M4 slips at
                         # -3383. The BOARD's own spin (/fpms/spin, its per-wheel speed control) drives M3 in a right turn:
                         # 55 -> M3 -263, 55 deg/s right / 48 left (50: M3 weak, 30 right; 60: 81 deg/s; 30-40: barely turns).
                         # Stopped on the heading as before; the driver's 0.6 s watchdog also stops a stale spin.
ST_SPEED_LOOP = False    # 2026-11-17 OFF (operator: "this is a software problem"): the per-wheel loop cut M4 to duty -5 while
                         # M3 got -94 - the right side had ONE motor dragging it backward, M3 stalled at 0 every right turn.
                         # Equal power on all four (operator's rule, 11-15 "YESSS it works"). Was True: 2026-11-16 PER-WHEEL SPEED LOOP (operator: "all four motors the SAME medium SPEED", "turns WAY too
                         # fast"; Rover 2 session's design): equal DUTY let the light M4 race (+596 +536 0 -4320 c/s at duty
                         # 64) while the loaded M3 stalled. Now each wheel is held to SPD_TARGET counts/s, signs by direction.
SPD_TARGET = 450.0       # counts/s per wheel (~90 mm/s at 4.968 c/mm, ~30-35 deg/s body - about half of before)
SPD_FF0, SPD_FF1 = 48.0, 0.010   # feed-forward duty: ~breakaway + per c/s
SPD_KP, SPD_KI, SPD_IMAX = 0.020, 0.050, 40.0   # PI per wheel, anti-windup (integrate only while |u| < 100), clamp
SPD_FLOOR = 200.0        # SATURATION RULE: a wheel at duty 100 > 0.5 s still under 70 % of the target -> ALL FOUR targets
                         # drop to 1.2 x its speed (never below this): the body pivots about its centre, not round M3
ST_PWM_DUTY_FINE = 70     # corrections under ST_PWM_FINE_DEG: slower (48 deg per 1.2 s at 70), so the coast is small
ST_PWM_FINE_DEG = 20.0
ST_PWM_START = 50        # soft start: ramps to ST_PWM_DUTY at ST_PWM_RAMP duty/s (0.2 s), no kick
ST_PWM_RAMP = 150.0
ST_STALL_S = 1.0         # NOT TURNING: past the soft start the heading must move >= ST_STALL_MIN_DEG per
ST_STALL_MIN_DEG = 4.0   # ST_STALL_S (19:02: jammed ~5 s at duty 80, then spun lifted) - stop, never retried
ST_PRE_SETTLE_S = 1.5    # before a turn: zero the board's motion command, wait for all four wheels to stop
ST_NOT_FOLLOW_S = 0.3    # 2+ wheels clearly AGAINST the turn this long = another command drives them
ST_COAST_S = 0.15        # first guess of the coast after zero (deg = rate * this); re-learned after every rotation


def _micro_ok(n):
    """micro_turn can measure: the fused heading, or (2026-12-04, no /odom) the integrated raw gyro."""
    if hasattr(n, 'fused_yaw') and n.fused_yaw() is not None:
        return True
    return hasattr(n, 'gyro_heading') and n.gyro_heading() is not None


class StrongTurnR1:
    """by(target deg, + = LEFT/CCW): rotate in place on the board's wheel-speed control; measure() = heading turned so
    far (deg, CCW +) or None. Logs all four wheels every second (SLEEPING / WRONG WAY / speed spread)."""

    def __init__(self, n, measure, log=print):
        self.n, self.measure, self.log = n, measure, log
        self.coast_s = ST_COAST_S
        # 2026-11-24 (operator: "make a version where it works every time"): the FIRST turn after a fresh boot drove the
        # WRONG WAY (M3 overcurved: asked -16, the board turned +9 - raw gyro AND LiDAR both agreed it physically went
        # left). self.drive_sign flips the board's turn direction (not the measurement); it is LEARNED per run on the
        # node, and by() re-checks and flips it on any wrong-way turn, so it self-corrects whether the inversion is one
        # cold-boot event or persistent. drive_sign +1 (the normal board) changes nothing.
        self.drive_sign = float(getattr(n, '_spin_drive_sign', 1.0))
        self._flipped = False

    def _main_duty(self):
        """The main rotation's equal duty, battery-compensated (no reading = the tag's 75)."""
        v, vt = getattr(self.n, 'volt', None), getattr(self.n, 'volt_t', 0.0)
        if v is None or time.time() - vt > 5.0 or v < 9.0:
            return float(ST_PWM_MAX)
        return float(max(ST_PWM_MIN, min(ST_PWM_MAX, round(ST_PWM_DUTY_BASE * 11.0 / v))))

    def wheel_check(self, ccw):
        ws = self.n.wheel_speeds() if hasattr(self.n, 'wheel_speeds') else None
        if not ws:
            return 'wheels: no encoder speeds'
        want = [-1.0, -1.0, 1.0, 1.0] if ccw else [1.0, 1.0, -1.0, -1.0]   # LEFT = M1,M2 forward on a RIGHT turn
        bad = []
        for k in range(4):
            if abs(ws[k]) < ST_WHEEL_SLEEP_CPS:
                bad.append('M%d SLEEPING' % (k + 1))
            elif ws[k] * want[k] < 0:
                bad.append('M%d WRONG WAY' % (k + 1))
        mags = [abs(v) for v in ws]
        spread = (max(mags) - min(mags)) / max(1.0, max(mags))
        return 'wheels M1..M4 %s counts/s | %s | speed spread %.0f%%' % (
            ' '.join('%+5.0f' % v for v in ws), ', '.join(bad) or 'all four the right way', 100.0 * spread)

    def rotate(self, rem):
        """ONE continuous equal-power rotation: all four motors the SAME duty (turn_pwm), soft start, stopped on the
        heading early by the measured coast, then settled and measured standing still."""
        # SETTLE FIRST (2026-11-15 19:19, M3 HOME): the undo turn started straight after a reverse drive and the board was
        # still running that drive's LAST velocity - its speed loop overrides raw duties while a motion command is live
        # (all four wheels backward ~550 counts/s under a LEFT turn -> "WRONG WAY", 26 deg off -> the wide curve into the
        # lake). Zero the motion command, then wait until all four wheels have stopped.
        ws0 = self.n.wheel_speeds() if hasattr(self.n, 'wheel_speeds') else None
        if ws0 is not None and max(abs(v) for v in ws0) < ST_WHEEL_SLEEP_CPS:
            # 2026-12-02 (operator: "the second there's an alert, it should start moving"): all four wheels already still
            # (the run-in from HOME) - one zero of each command, not stop()'s 0.32 s of repeats. A board still running a
            # previous drive's velocity shows TURNING wheels, so after a drive the full stop + settle below runs as before.
            try:
                self.n.spin_pub.publish(Int32(data=0))
                self.n.pwm_pub.publish(Int32MultiArray(data=[0, 0, 0, 0]))
                self.n.pub.publish(Twist())
            except Exception:                           # noqa: BLE001
                self.n.stop()
        else:
            self.n.stop()
        t_w = time.time()
        while time.time() - t_w < ST_PRE_SETTLE_S:
            ws = self.n.wheel_speeds() if hasattr(self.n, 'wheel_speeds') else None
            if ws is not None and max(abs(v) for v in ws) < ST_WHEEL_SLEEP_CPS:
                break
            time.sleep(0.05)
        m0 = self.measure()
        if m0 is None:
            return None
        sg = 1.0 if rem > 0 else -1.0
        pdir = sg * self.drive_sign          # the PHYSICAL turn direction (sg is the intended one, for prog/measure)
        duty, t0 = float(ST_PWM_START), time.time()
        last, hist, rate, at_stop = t0, [], 0.0, None
        hist_long, self.stalled, self.stall_why = [], False, None
        want = [-1.0, -1.0, 1.0, 1.0] if pdir > 0 else [1.0, 1.0, -1.0, -1.0]
        against_since = None
        mirrored_t = None          # 2026-12-02: when the heading first read wrong-way while the gyro said right
        spd_tgt, spd_I, sat_t, spd_last, spd_d, ws_none_t = SPD_TARGET, [0.0] * 4, [None] * 4, None, None, None
        m_prev, prog = m0, 0.0                    # UNWRAPPED progress (R2 review: a 175+8 deg turn wrapped to -177)
        cap = abs(rem) / 30.0 + 3.0
        while time.time() - t0 < cap:
            m = self.measure()
            if m is None:
                break
            now = time.time()
            prog += sg * wrap(m - m_prev)
            m_prev = m
            hist.append((now, prog))
            if now - t0 > ST_STALL_S + 0.4:           # NOT TURNING (jammed, or lifted): whatever the wheels say
                ref = next((q for (t_, q) in reversed(hist_long) if now - t_ >= ST_STALL_S), None)
                if ref is not None and prog - ref < ST_STALL_MIN_DEG:
                    self.log('    NOT TURNING: %.1f deg in the last %.1f s at duty %.0f (jammed, or lifted) - stopping'
                             % (prog - ref, ST_STALL_S, duty))
                    self.stalled = True
                    break
            hist_long.append((now, prog))
            ws = self.n.wheel_speeds() if (now - t0 > 0.6 and hasattr(self.n, 'wheel_speeds')) else None
            if ws is not None:                        # WHEELS NOT FOLLOWING: 2+ clearly against the turn
                if sum(1 for k in range(4) if ws[k] * want[k] < -ST_WHEEL_SLEEP_CPS) >= 2:
                    against_since = against_since or now
                    if now - against_since >= ST_NOT_FOLLOW_S:
                        self.log('    WHEELS NOT FOLLOWING THE TURN: %s - another command is driving them - stopping'
                                 % ' '.join('%+5.0f' % v for v in ws))
                        self.stalled, self.stall_why = True, "WHEELS NOT FOLLOWING THE TURN (another command is driving them)"
                        break
                else:
                    against_since = None
            while len(hist) > 2 and now - hist[1][0] >= 0.15:
                hist.pop(0)
            if now - hist[0][0] >= 0.08:
                rate = (prog - hist[0][1]) / (now - hist[0][0])
            left = abs(rem) - prog
            lead = min(ST_LEAD_DEG + max(0.0, rate) * self.coast_s, 0.6 * abs(rem))
            if left <= lead:
                at_stop = prog
                break
            if prog < -5.0:
                # 2026-12-02 14:11 (M1 turned LEFT for a RIGHT turn): the HEADING (/odom, the board's fused yaw x odom_node's
                # learned sign) reads MIRRORED until odom_node re-learns its sign - 3 turning samples, ~0.3 s - after every
                # power-up (and, before its 12-02 fix, every stack restart). The RAW gyro is independent of that sign: if it
                # says the rover IS turning the asked way, the heading is wrong, not the turn - keep turning and let odom_node
                # flip (prog then comes right by itself: the whole heading is mirrored back). Bounded: 1.0 s, then stop.
                g = self.n.gyro_dps() if hasattr(self.n, 'gyro_dps') else None
                if g is not None and g * sg > 3.0 and (mirrored_t is None or now - mirrored_t < 1.0):
                    if mirrored_t is None:
                        mirrored_t = now
                        self.log('    HEADING MIRRORED: it says %+.1f, but the raw gyro turns %+.0f deg/s the asked way '
                                 '- continuing (odom_node re-learns its sign)' % (sg * prog, g))
                else:
                    self.log('    WRONG WAY: asked %+.1f, the heading says %+.1f (raw gyro %s) - stopping'
                             % (rem, sg * prog, 'stale' if g is None else '%+.0f deg/s' % g))
                    break
            elif mirrored_t is not None and prog >= 0.0:
                self.log('    heading back the right way after %.2f s (odom_node flipped its sign) - turn continues'
                         % (now - mirrored_t))
                mirrored_t = None
            ws_now = self.n.wheel_speeds() if (ST_SPEED_LOOP and hasattr(self.n, 'wheel_speeds')) else None
            if ST_SPEED_LOOP and ws_now is None and ws_none_t is None:
                ws_none_t = now
            if ws_now is not None:
                ws_none_t = None
            if ws_now is not None and (spd_last is None or now - spd_last >= 0.09):
                # PER-WHEEL SPEED LOOP: u_i = s_i(FF0 + FF1 T) + KP e_i + I_i, e_i = s_i T - v_i (board order, signed)
                dts = 0.1 if spd_last is None else now - spd_last
                spd_last = now
                new_d = []
                for i in range(4):
                    e_i = want[i] * spd_tgt - ws_now[i]
                    u = want[i] * (SPD_FF0 + SPD_FF1 * spd_tgt) + SPD_KP * e_i + spd_I[i]
                    if abs(u) < 100.0:
                        spd_I[i] = max(-SPD_IMAX, min(SPD_IMAX, spd_I[i] + SPD_KI * e_i * dts))
                    u = max(-100.0, min(100.0, u))
                    new_d.append(u)
                    sat_t[i] = (sat_t[i] or now) if abs(u) >= 99.0 else None
                slow = [i for i in range(4) if sat_t[i] and now - sat_t[i] > 0.5 and abs(ws_now[i]) < 0.7 * spd_tgt]
                spd_tgt = (max(SPD_FLOOR, 1.2 * min(abs(ws_now[i]) for i in slow)) if slow
                           else min(SPD_TARGET, spd_tgt * 1.01))
                spd_d = new_d
            if spd_d is not None and (ws_none_t is None or now - ws_none_t < 0.5):
                duty = max(abs(x) for x in spd_d)
                self.n.pwm_pub.publish(Int32MultiArray(data=[int(round(x)) for x in spd_d]))
            elif ST_SPIN_MODE and hasattr(self.n, 'spin_pub') and abs(rem) > ST_PWM_FINE_DEG:   # big turns only (11-17: a
                # 19 deg correction on spin 60 went 36.6 - small ones use the soft-start equal duty below)
                duty = float(ST_SPIN_SPEED)               # THE BOARD'S SPIN: its own per-wheel speed control drives M3 too
                self.n.spin_pub.publish(Int32(data=int(round(pdir * ST_SPIN_SPEED))))   # + = left, as pdir
            else:                                     # no encoder speeds (yet): the equal duty, as before
                # 2026-12-02 M1 #59: at 11.0 V the FIXED fine duty 70 (its 12.4 V value) stalled a -19 deg turn twice
                # (M1-M3 SLEEPING, "NOT TURNING") and the straight line set off 9.8 deg off. Small turns get the same
                # battery-compensated duty as big ones (76 at 11 V, 70 at >= 12.1 V - unchanged there).
                duty = min(float(self._main_duty() if abs(rem) > ST_PWM_FINE_DEG
                                 else max(float(ST_PWM_DUTY_FINE), self._main_duty())), duty + ST_PWM_RAMP * CMD_DT)
                self.n.pwm_pub.publish(Int32MultiArray(data=turn_pwm(pdir, duty)))
            if now - last >= 0.5:
                last = now
                self.log('    turning %+.1f of %+.1f at %.0f deg/s, %s | %s' % (
                    sg * prog, rem, rate, ('SPEED LOOP target %.0f c/s, duties %s' % (spd_tgt, ' '.join('%+4.0f' % x for x in spd_d)))
                    if spd_d is not None else ('BOARD SPIN %.0f' % duty if (ST_SPIN_MODE and hasattr(self.n, 'spin_pub') and abs(rem) > ST_PWM_FINE_DEG) else
                                               'ALL FOUR duty %.0f' % duty), self.wheel_check(pdir > 0)))
            time.sleep(CMD_DT)
        self.n.stop()
        time.sleep(ST_SETTLE_S)                   # measure STANDING STILL
        m1 = self.measure()
        if m1 is None:
            return None
        got = sg * prog + wrap(m1 - m_prev)       # signed, unwrapped total of this rotation
        if at_stop is not None and rate > 20.0:   # learn the coast for the next rotation of this turn
            self.coast_s = max(0.03, min(0.4, (sg * got - at_stop) / rate))
        return got

    def by(self, target, label=""):
        done = 0.0
        tries = 1 if abs(target) < ST_ONE_SHOT_DEG else ST_TRIES   # audit A: no rocking on small turns
        for k in range(tries):
            rem = target - done
            if abs(rem) <= ST_TOL_DEG:
                return True, done, "%d rotation(s), %+.1f off" % (k, rem)
            # 2026-12-02 #62: the 2nd rotation for an 8.2 deg remainder STALLED at ALL FOUR duty 80 (all four wheels 0)
            # after the 1st turned 9.7 - a remainder under ST_MICRO_RETRY_DEG goes to micro turns (board speed loop)
            small = abs(rem) < ST_ONE_SHOT_DEG or (k > 0 and abs(rem) < ST_MICRO_RETRY_DEG)
            if small and _micro_ok(self.n):
                # SMALL: micro turns, not a ~9 deg StrongTurn kick (the HOME undo turn rocked -4.5 -> -14.7 -> +13.5)
                m_a = self.measure()
                for j in range(MICRO_STEPS):
                    r2 = target - done
                    if abs(r2) <= ST_TOL_DEG or m_a is None:
                        break
                    micro_turn(self.n, r2)
                    m_b = self.measure()
                    if m_b is None:
                        break
                    done += wrap(m_b - m_a)
                    m_a = m_b
                    self.log("    micro %d: %+.1f to go -> total %+.1f of %+.1f" % (j + 1, r2, done, target))
                rem = target - done
                return abs(rem) <= ST_ACCEPT_DEG, done, "%d rotation(s) + micro turns, %+.1f off" % (k, rem)
            got = self.rotate(rem)
            if getattr(self, "stalled", False) and getattr(self, "stall_why", None) is None and got is not None \
                    and got * rem > 0 and abs(got) >= 3.0 \
                    and abs(rem - got) < ST_MICRO_RETRY_DEG and _micro_ok(self.n):
                # 2026-12-02: it DID turn the right way, then stuck on the carpet short of the end (not jammed): finish
                # the rest with micro turns (#59 set off 9.8 deg off after such a stall)
                self.n.stop()
                self.stalled = False
                done += got
                self.log("    rotation %d stuck after %+.1f of %+.1f - finishing the %+.1f with micro turns"
                         % (k + 1, got, rem, target - done))
                time.sleep(0.4)
                m_a = self.measure()
                for j in range(MICRO_STEPS):
                    r2 = target - done
                    if abs(r2) <= ST_TOL_DEG or m_a is None:
                        break
                    micro_turn(self.n, r2)
                    m_b = self.measure()
                    if m_b is None:
                        break
                    done += wrap(m_b - m_a)
                    m_a = m_b
                    self.log("    micro %d: %+.1f to go -> total %+.1f of %+.1f" % (j + 1, r2, done, target))
                rem = target - done
                return abs(rem) <= ST_ACCEPT_DEG, done, "stuck, then micro turns, %+.1f off" % rem
            if getattr(self, "stalled", False):     # never retried: the operator has to look
                self.n.stop()
                return False, done + (got or 0.0), (getattr(self, "stall_why", None) or
                                                    "NOT TURNING (jammed, or lifted)") + " - stopped, not retried"
            if got is None:
                return False, done, "no heading measurement"
            if got * rem < 0 and abs(got) > 3.0:
                self.n.stop()
                if False and not self._flipped:    # 2026-12-02: DISABLED - see below
                    # the board turned the wrong way (cold-boot spin inversion): flip the drive sign, remember it on the
                    # node for the rest of this run, account for the excursion in `done`, and retry the SAME target.
                    self._flipped = True
                    self.drive_sign = -self.drive_sign
                    try:
                        self.n._spin_drive_sign = self.drive_sign
                    except Exception:
                        pass
                    self.log("    WRONG WAY: the board turned %+.1f for %+.1f - FLIPPING the spin sign and retrying"
                             % (got, rem))
                    done += got
                    continue
                # 2026-12-02 (operator: "it should NEVER take the left. EVER."): the 11-24 FLIP above turned a mirrored
                # HEADING (odom_node's sign not yet learned) into a REAL left turn. No flip, no retry the other way: stop.
                return False, done + got, "WRONG WAY: asked %+.1f, the heading moved %+.1f - stopped (no flip)" % (rem, got)
            if abs(done + got) > abs(target) + 30.0:
                self.n.stop()
                return False, done + got, "RUNAWAY: turned %+.1f for %+.1f - stopped" % (done + got, target)
            done += got
            self.log("    rotation %d: %+.1f to go -> turned %+.1f, total %+.1f of %+.1f" % (k + 1, rem, got, done, target))
        rem = target - done
        if abs(rem) <= ST_TOL_DEG:
            return True, done, "%d rotations, %+.1f off" % (tries, rem)
        if abs(rem) <= ST_ACCEPT_DEG:
            return True, done, "ACCEPTED %+.1f off after %d rotations" % (rem, tries)
        return False, done, "still %+.1f off after %d rotation(s)" % (rem, tries)


def turn_pwm(direction, duty):
    """Board-order duties [M1, M2, M3, M4] for an in-place turn, ALL THE SAME SIZE.
    direction > 0 = LEFT (CCW): M1 M2 back, M3 M4 forward; < 0 = RIGHT: M1 M2 forward, M3 M4 back."""
    d = int(round(duty))
    return [-d, -d, d, d] if direction > 0 else [d, d, -d, -d]


class FpmsTurn:
    """FLUID FPMS turn (operator 2026-11-03): one side's two motors forward, the other side's two backward,
    ALL FOUR THE SAME duty (right: M1 M2 +, M3 M4 -). Starts at TURN_DUTY_START; the one duty rises slowly
    (TURN_RAMP_UP %/s) only while the fused heading turns slower than TURN_RATE_MIN_DPS, and eases
    (TURN_RAMP_DOWN %/s) above TURN_RATE_MAX_DPS. No kick, no dither, no per-wheel differences.
    step() once per CMD_DT tick."""

    def __init__(self, direction):
        self.d = 1.0 if direction > 0 else -1.0
        self.phase, self.kicks = 'fluid', 0
        self.duty = TURN_DUTY_START
        self.out = [self.duty] * 4
        self.peak = self.duty

    def step(self, rate_dps, wheel_v=None):
        """rate_dps: fused yaw rate (deg/s, + = left) or None. wheel_v is ignored (all four get one duty).
        Returns the four board-order duties [M1, M2, M3, M4]."""
        r = None if rate_dps is None else rate_dps * self.d
        if r is not None:
            if r < TURN_RATE_MIN_DPS:
                self.duty += TURN_RAMP_UP * CMD_DT
            elif r > TURN_RATE_MAX_DPS:
                self.duty -= TURN_RAMP_DOWN * CMD_DT
        self.duty = max(TURN_DUTY_MIN, min(TURN_DUTY_MAX, self.duty))
        self.out = [self.duty] * 4
        self.peak = max(self.peak, self.duty)
        return turn_pwm(self.d, self.duty)


CAMERA_CFG_F = os.path.expanduser('~/.fpms_m1_camera.json')


def camera_locate(n, zone, zxy):
    """M1 CAMERA LOCATE (2026-11-03). From HOME (rover still), ask the depth-camera preview node for a frame, find
    the M1 marker (the dark cup) by template match in +-window_deg around where the stored coordinate says it is,
    and return (corrected (x, y), why). The cup stands at the far carpet edge, so y stays the stored y and the
    camera's bearing fixes x. Any failure returns (None, why) and the run uses the stored coordinate."""
    try:
        import numpy as _np
        import cv2 as _cv2
        cfg = json.load(open(CAMERA_CFG_F))
        if cfg.get('zone') != zone:
            return None, 'no camera template for %s' % zone
        done = []
        sub = n.create_subscription(String, '/camera/preview/capture_done', lambda m: done.append(m.data), 2)
        pub = n.create_publisher(String, '/camera/preview/capture', 2)
        t0 = time.time()
        while pub.get_subscription_count() == 0 and time.time() - t0 < 3.0:
            time.sleep(0.05)
        if pub.get_subscription_count() == 0:
            return None, 'the camera preview node is not running'
        time.sleep(0.3)
        path = '/tmp/m1_view.npz'
        pub.publish(String(data=path))
        while not done and time.time() - t0 < 6.0:
            time.sleep(0.05)
        n.destroy_subscription(sub)
        n.destroy_publisher(pub)
        if not done or done[-1] != path:
            return None, 'no camera frame (%s)' % (done[-1] if done else 'timeout')
        z = _np.load(path)
        if 'depth' not in z.files or 'depth_K' not in z.files:
            return None, 'the frame has no depth / calibration'
        K = z['depth_K']
        fx, cx = float(K[0]), float(K[2])
        D = z['depth'].astype(float)
        D[D == 0] = _np.nan
        with _np.errstate(all='ignore'):
            dm = _np.nanmedian(D, 0)
        p = n.ap
        hr = math.radians(p[2])
        cpx, cpy = p[0] + cfg['cam_fwd_mm'] * math.cos(hr), p[1] + cfg['cam_fwd_mm'] * math.sin(hr)
        axis = p[2] - cfg['depth_right_deg']                     # the depth camera's axis in the arena, deg CCW
        exp_right = -wrap(math.degrees(math.atan2(zxy[1] - cpy, zxy[0] - cpx)) - axis)
        rng0, rng1 = cfg['plant_range_mm']
        ok = _np.isfinite(dm) & (dm > rng0) & (dm < rng1)
        nb, lab, st, _c = _cv2.connectedComponentsWithStats(ok.astype(_np.uint8), 8)
        cands = []
        for i in range(1, nb):
            if st[i, _cv2.CC_STAT_AREA] < cfg['min_blob_px']:
                continue
            ys, xs = _np.nonzero(lab == i)
            zz = dm[ys, xs]
            bear = math.degrees(math.atan(_np.median((xs - cx) * zz / fx) / _np.median(zz)))
            if abs(bear - (exp_right - cfg['cup_offset_deg'])) <= cfg['window_deg']:
                cands.append((abs(bear - (exp_right - cfg['cup_offset_deg'])), bear, float(_np.median(zz)), int(st[i, _cv2.CC_STAT_AREA])))
        if not cands:
            return None, 'no depth object (the plant behind M1) within %.0f deg of %+.1f deg' % (cfg['window_deg'], exp_right - cfg['cup_offset_deg'])
        cands.sort()
        _d, plant_right, plant_mm, plant_px = cands[0]
        cup_right = plant_right + cfg['cup_offset_deg']
        score, sc = plant_px, plant_mm
        d = math.radians(axis - cup_right)                      # the ray to the cup, arena, CCW
        if abs(math.sin(d)) < 0.2:
            return None, 'cup ray almost parallel to the far edge - not trusted'
        x = cpx + (zxy[1] - cpy) / math.tan(d)
        shift = x - zxy[0]
        if abs(shift) > cfg['max_shift_mm']:
            return None, 'cup found %.0f mm from the stored %s - over the %.0f mm limit, not trusted' % (shift, zone, cfg['max_shift_mm'])
        return (x, zxy[1]), ('plant (behind the M1 cup) at %+.1f deg, %.0f mm, %d px in depth -> cup %+.1f deg (expected %+.1f) -> %s x %.0f -> %.0f (%+.0f mm)'
                             % (plant_right, sc, score, cup_right, exp_right, zone, zxy[0], x, shift))
    except Exception as e:                                      # never let the camera stop a run
        return None, 'camera locate failed: %s' % e


# CAMERA LOOK DURING DOCKING (operator 2026-11-04: "correct the target", "pause ~1 s", and the camera ONLY
# during docking - the M3 box looks like the obstacle box). SET M1/M3 LOOK saved what each marker looks like
# (~/.fpms_looks/<zone>/). The first time the scanner comes within LOOK_AT_MM of the target's coordinate the
# drive stops, the camera captures, look_dock.recognise() finds the learned marker, and when it stands
# LOOK_MIN..LOOK_MAX_SHIFT_MM from the stored coordinate the goal moves by the same amount (M3: only the
# sideways part - its LiDAR dock measures the distance) and the last stretch is re-planned and re-simulated.
# Not found / too far / not safe = drive on exactly as before. Offline 2026-11-04: M3 found again 417 mm
# 3.0 deg right (set_look said 415, 2.8); the obstacle box, M1-from-HOME and the other marker all rejected.
LOOK_DOCK = True            # ON 2026-11-04 (operator: "it helps as a verification") - sideways-only + stricter since the 15:37 ram
LOOK_ZONES = ('M1',)          # M3 OUT again 2026-11-04 19:07: the camera's arena point was 90 mm off the LiDAR's box; M3 centres with the LiDAR
LOOK_DEPTH_ZONES = ('M3',)    # the biggest solid object near the stored coordinate (look_dock.find_solid_near)
LOOK_DEPTH_RADIUS_MM = 450.0  # the obstacle box is ~900 mm from M3 - outside this
LOOK_DEPTH_MIN_PX = 4000      # the M3 box at docking range is ~25000 px; a far background blob was 1732
FACE_FOUND_TOL_DEG = 4.0      # on arrival, turn to face the marker if further off than this
LIDAR_CENTER_ZONES = ('M3',) # centre the nose on the box face the LiDAR sees (body frame, no pose)
HOME_NOSE_STEER = True        # 2026-11-16: while live homing, steer on the NOSE, not the course: the camera measures the
                              # maple from the nose, and the course "slip" (8.8 mean / 12 peak = pose lag on the gripping rubber
                              # wheels) leaves the nose 10-16 deg off it on arrival (sim with the real pursuit_cmd)
LIVE_HOME_ZONES = ('M3', 'M1')  # steer onto the box/tree live in the last stretch (LiDAR, else camera; M1 = camera tree 2026-11-27)
LIVE_HOME_START_MM = 700.0   # scanner this close to the marker's coordinate -> live homing on
TREE_STANDOFF_MM = 350.0     # M1 ORANGE TREE: the live goal this far short of the tree (2026-11-27 operator "100 mm too close": was 250; the maple's 520 is too far)
LIVE_HOME_STANDOFF_MM = 560.0  # 2026-11-27 operator "it went too close" (reached 462 vs ~511): +40 so the coast/pose-jump overshoot still leaves comfortable clearance. 2026-11-24: 520 (was 400). the live goal: this far short of the face middle. OPERATOR 2026-11-05 20:05 (M3 #58 stopped
                               # the scanner 252-262 mm from the box face, nose ~150 mm): "M3 went 150mm too close" - was 250
LIVE_HOME_FIRST_R_MM = 450.0  # the FIRST lock: a box-sized object this close to the stored point (#40 box: 220-230)
MAPLE_FIRST_R_MM = 275.0      # 275 (Rover 2 session review): the middle of 169 and 383 = ~107 mm margin both ways; the pick
                              # among several maples is already the one NEAREST the point. 2026-11-16 M3 #107 + #108: a maple lock only this close to M3's point. Both runs locked on a RED
                              # thing at ~(357, 2231)-(420, 2300), 383-470 mm from it (450 let it in): homing steered at it, the
                              # real maple was then an "obstacle" -> STOP, back off 450 mm (operator: "had to go backwards").
                              # The real maple has been 88-169 mm from the point (#106 HOMING, #108 CENTRE 2).
FIRST_LOCK_MAX_DPS = 10.0     # 2026-11-16 (Rover 2 session): an EARLY first maple lock only while turning slower than
FIRST_LOCK_AGREE_MM = 100.0   # this, and with 2 camera frames >= FIRST_LOCK_GAP_S apart within this of each other -
FIRST_LOCK_GAP_S = 0.3        # on a curve the pose heading lags and the maple lands hundreds of mm off (#107)
RELOCK_AGREE_MM = 150.0       # 2026-11-16: a re-lock needs the maple in 2 camera frames within this of each other
LIVE_HOME_GATE_MM = 120.0     # after the lock: only objects this close to it (#40 wall/stairs sat 400-420 from M3)
BOX_W_MM = (100.0, 260.0)     # the M3 box face seen whole: LiDAR 157-177, camera 150-160 (partial 21-55 are not)
LIVE_HOME_EARLY_MM = 1100.0   # 2026-11-05 #47 "curve earlier": homing may take over this far out ...
LIVE_HOME_EARLY_AIR_MM = 70.0 # ... once the straight line to the box clears everything by ROVER_HALF + this
OTHER_ZONE_SELF_MM = 150.0       # a stored zone this close to the target IS the target (2026-11-06 fix)
LIVE_HOME_OTHER_ZONE_MM = 250.0  # never lock onto anything this close to ANOTHER zone (the M1 plant, #47)
LIVE_HOME_RMAX_MM = 1500.0    # LiDAR candidates out to here
LIVE_HOME_SLOW_MM = 700.0     # the slow homing speed only this close to the box
LIVE_HOME_V = 0.14            # operator 2026-11-04: "go slow" - homing at the slowest speed that does not stall
HOME_BEARING_EMA = 0.5        # 2026-11-28 POSE-FREE LIVE homing: smooth the maple BEARING (camera centroid jitters +-17 deg) before steering the nose onto it
HOME_RANGE_EMA = 0.5          # 2026-11-28: smooth the maple RANGE the same way (the goal sits range-standoff ahead at the bearing)
LIVE_HOME_RADIUS_MM = 400.0  # (unused since the lock) (280 -> 400: the stored point moved ~220 mm between resets on #40) a face counts as the marker only this close to its coordinate (obstacle box ~900 away)
FACE_CENTER_TOL_DEG = 5.0      # 2026-11-16 (was 1.5): Rover 1's smallest turn moves 8-10 deg - centring to 1.5 HUNTED for ever
                               # (the operator: "at M3 it still tweaked at the zone"). Within 5 = centred.
CENTER_TURN_FRAC = 0.80        # 2026-11-20 (was 0.65: with small turns delivering 25-64 % it took 4+ turns, 67 s to dock)
M3_SPRAY_BACKOFF = False       # 2026-11-24 operator: it should NOT move backwards / went back and sprayed - spray where it stops, never back up
M3_SPRAY_RANGE_MM = 400.0      # 2026-11-20 19:14 operator: "went 150mm too close to M3" (it sprayed with the maple 250 mm
                               # from the scanner) -> after centring, back straight off until the maple is this far away
M3_BACKOFF_MAX_MM = 250.0      # never back off more than this
M3_BACKOFF_DEFAULT_MM = 150.0  # no maple range measured after centring = the operator's 150 mm
M3_BACKOFF_COAST_MM = 30.0     # _straight rolls on after the stop (0.12 m/s)
CENTER_MAX_TURNS = 3           # 2026-11-20: at most this many centring turns with the box in view, then spray
CENTER_CAM_CAPTURES = 3        # 2026-11-27 "use the coordinate and camera": at most this many deliberate stills when the live maple stream is empty (then the rover faces it and the live stream takes over)
MAPLE_MEDIAN_N = 5             # 2026-11-27 "overturned a little": median the maple bearing over this many frames (standing still) to kill the +-17 deg centroid jitter
                               # (+12.2 asked -> +17.2 real) and the maple left the view; short of it keeps it in view
CENTER_GATE_MM = 180.0         # the centring look's gate around the lock (LIVE_HOME_GATE_MM 120 rejected the maple while the
                               # pose was still catching up after a turn - "box NOT in view" with it straight ahead)
CENTER_SETTLE_MAX_S = 2.0      # 2026-11-20 (was 3.0) before each centring look: wait for the pose to settle AND a camera detection NEWER than the turn
FACE_CENTER_TARGET_DEG = 2.0   # the operator's "nose to the marker" = the box middle 2.0 deg LEFT in the LiDAR (SET M3 LOOK; #43)    # centred when the face middle is within this of the nose
HOME_MICRO_TOL = 3.5        # 2026-11-28 operator "it went forward and back again and again": the square-up oscillated 4x (-5.4,-2.1,-1.7,-3.5) chasing 1.5 while the micro-turn springs back ~2-3 deg. 3.5 settles (run-in turn absorbs it). Was 1.5 (2026-11-04)
HOME_MICRO_TRIES = 2
HOME_RESQUARE_TRIES = 2     # 2026-11-21: a micro turn that springs back past RUN_IN_TOL + 1 gets the IMU square-up again
MICRO_LEAD_DEG = 1.0         # a micro turn stops this early (coast)
STALE_LOCK_STEP_DEG = 12.0    # 2026-11-15: box not in view -> turn toward the stale lock at most this much, then look again
FACE_ZONES = ('M1', 'M3')     # the crab (slip 4-9 deg, grows as the battery drops) leaves the nose off the marker
LOOK_AT_MM = 600.0           # scanner this close to the marker's coordinate -> stop and look (look taken ~460)
LOOK_SETTLE_S = 0.5          # stop rocking + the pose catches up before the capture (~1 s of frames)
LOOK_MIN_SHIFT_MM = 25.0     # closer than this = the coordinate is right, drive on unchanged
LOOK_MAX_SHIFT_MM = 450.0    # further = not trusted (M1 was ~400 mm out on 2026-11-03)
LOOK_DROP_MM = 250.0         # re-plan: scan points this close to the FOUND marker are the marker itself


def _look_exists(zone):
    return os.path.exists(os.path.join(os.path.expanduser('~/.fpms_looks'), zone, 'look.json'))


def _camera_capture(n, path, wait_s=6.0):
    """10 depth frames + colour from the preview node (it owns the frames). (npz, None) or (None, why)."""
    import numpy as _np
    done = []
    sub = n.create_subscription(String, '/camera/preview/capture_done', lambda m: done.append(m.data), 2)
    pub = n.create_publisher(String, '/camera/preview/capture', 2)
    try:
        t0 = time.time()
        while ((pub.get_subscription_count() == 0 or n.count_publishers('/camera/preview/capture_done') == 0)
               and time.time() - t0 < 2.5):
            time.sleep(0.05)
        if pub.get_subscription_count() == 0:
            return None, 'the camera preview node is not running'
        time.sleep(0.2)
        t_req = time.time()
        pub.publish(String(data=path))
        while not done and time.time() - t0 < wait_s:
            time.sleep(0.05)
            # 2026-11-21: the reply can be lost while DDS is still matching (the start-up capture) - the file the
            # preview node saved for THIS request counts too (it is written before the reply is sent)
            try:
                if os.path.getmtime(path) >= t_req:
                    time.sleep(0.1)
                    z = _np.load(path)
                    if 'depth' in z.files:
                        return z, None
            except Exception:
                pass
        if not done or done[-1] != path:
            return None, 'no camera frames (%s)' % (done[-1] if done else 'timeout - is the camera streaming?')
        return _np.load(path), None
    finally:
        n.destroy_subscription(sub)
        n.destroy_publisher(pub)


def lidar_face_clusters(n, centre_deg, win_deg, rmin, rmax):
    """Connected clusters of the live scan in a window, BODY frame: [(bearing_left_deg of the MIDDLE between the two
    ends, points, width_mm, range_mm)], biggest first."""
    sc = n.sc
    if sc is None:
        return []
    pts = []
    for k, r in enumerate(sc.ranges):
        if not (math.isfinite(r) and 0.0 < r < sc.range_max):
            continue
        a = sc.angle_min + k * sc.angle_increment + math.radians(LASER_YAW)
        rm = r * 1000.0
        b = wrap(math.degrees(a))
        if rmin <= rm <= rmax and abs(wrap(b - centre_deg)) <= win_deg:
            pts.append((b, rm * math.cos(a), rm * math.sin(a)))
    pts.sort()
    clusters, cur = [], []
    for q in pts:
        if cur and math.hypot(q[1] - cur[-1][1], q[2] - cur[-1][2]) > 45.0:
            clusters.append(cur)
            cur = []
        cur.append(q)
    if cur:
        clusters.append(cur)
    out = []
    for c in clusters:
        if len(c) >= 6:
            mx, my = (c[0][1] + c[-1][1]) / 2.0, (c[0][2] + c[-1][2]) / 2.0
            out.append((math.degrees(math.atan2(my, mx)), len(c),
                        math.hypot(c[-1][1] - c[0][1], c[-1][2] - c[0][2]), math.hypot(mx, my)))
    out.sort(key=lambda o: -o[1])
    return out


MAPLE_ZONE = 'M3'               # 2026-11-12 operator: M3 is the RED MAPLE - "by its red color and SHAPE! There can be
MAPLE_REF_MM = 450.0            # 2026-11-21: was 300 - 11:05 the lock drifted to 340, maple-only switched off and the LiDAR fallback homed on the rock left of the maple
MAPLE_REF_MM_OLD = 300.0            # other red objects" (300: M1 is 545 mm from M3 and must NEVER use the maple). Homing/centring near M3 use ONLY the camera's maple (maple_detect).
_MAPLE_XY = []


def _maple_homing(ref):
    """True when `ref` (the stored marker point or the lock) is M3's: then only the recognised maple may be homed on."""
    if not _MAPLE_XY:
        try:
            z = json.load(open(ZONES_F)).get(MAPLE_ZONE)
            _MAPLE_XY.append((float(z[0]), float(z[1])) if z else None)
        except Exception:
            _MAPLE_XY.append(None)
    mz = _MAPLE_XY[0]
    return mz is not None and math.hypot(ref[0] - mz[0], ref[1] - mz[1]) <= MAPLE_REF_MM


TREE_REF_MM = 300.0             # ref within this of the M1 point -> home on the CAMERA depth object only
_TREE_XY = []


def _tree_homing(ref):
    """True when `ref` (the stored point or the lock) is M1's: the ORANGE TREE sits BELOW the LiDAR scan plane,
    so a LiDAR cluster near it is something else - home on the camera's live depth object ONLY (2026-11-27)."""
    if not _TREE_XY:
        try:
            z = json.load(open(ZONES_F)).get('M1')
            _TREE_XY.append((float(z[0]), float(z[1])) if z else None)
        except Exception:
            _TREE_XY.append(None)
    tz = _TREE_XY[0]
    return tz is not None and math.hypot(ref[0] - tz[0], ref[1] - tz[1]) <= TREE_REF_MM


def _home_candidates(n, ref, p):
    """BOX-SIZED objects the rover sees now: [(src, arena_x, arena_y, bearing_left_deg, range_mm, width_mm)] - LiDAR
    clusters in a +-60 deg window toward ref, then the camera's live objects. Measured in the rover's own frame; the
    pose only places them. Partial views (LiDAR under ~220 mm: 21-39 mm wide) are not box-sized and do not count."""
    if _maple_homing(ref):
        # M3 = the red maple: a box-sized LiDAR/camera object is NOT enough (20:15 it homed onto something 39 deg
        # left at 1.1 m and curved hard). Only the camera's colour + 3-D shape detection counts; none = keep the plan.
        mp, t = getattr(n, 'cam_maple', None), getattr(n, 'cam_objs_t', 0.0)
        if isinstance(mp, dict) and time.time() - t < 0.8:
            # EVERY maple in view (the OBSTACLE is a red maple too since 2026-11-13): _home_target keeps only the
            # one within LIVE_HOME_FIRST_R_MM of M3 (then within the gate of the lock), so the obstacle never locks
            ms = mp.get('all') or ([mp] if 'b' in mp else [])
            out = []
            for q in ms:
                h = math.radians(p[2] + q['b'])
                out.append(('maple', p[0] + q['r'] * math.cos(h), p[1] + q['r'] * math.sin(h), q['b'], q['r'], q['w']))
            return out
        return []
    if _tree_homing(ref):
        # M1 = the ORANGE TREE: GREEN foliage with orange fruit, in a tight cluster (blue mug, white water bowl, gravel,
        # a wooden house, a rock all touching it). A depth-only blob therefore MERGES into one over-wide mass (602 mm at
        # the dock on 2026-11-27 - fails the box gate, no lock, so M1 fell back to the off-centre face-turn) or grabs the
        # cup. The tree is defined by COLOUR + 3-D SHAPE, which the dock already measured into n.look_found. STEER on that:
        # emit it as the candidate so the LIVE arc centres on the colour-confirmed tree; accept a live depth blob ONLY
        # when it is box-sized AND within TREE_LOCK_MAX_MM of that measurement (a live range refine, never the cup).
        anchor = getattr(n, 'look_found', None)
        objs, t = getattr(n, 'cam_objs', None), getattr(n, 'cam_objs_t', 0.0)
        out = []
        if objs and time.time() - t < 0.8:
            for o in objs:
                if BOX_W_MM[0] <= o.get('w', 0) <= BOX_W_MM[1]:
                    h = math.radians(p[2] + o['b'])
                    ox, oy = p[0] + o['r'] * math.cos(h), p[1] + o['r'] * math.sin(h)
                    if anchor is None or math.hypot(ox - anchor[0], oy - anchor[1]) <= TREE_LOCK_MAX_MM:
                        out.append(('tree', ox, oy, o['b'], o['r'], o['w']))
        if not out and anchor is not None:
            # no clean tree blob (clutter merged it): steer straight onto the colour-measured tree
            dx, dy = anchor[0] - p[0], anchor[1] - p[1]
            out.append(('tree-colour', anchor[0], anchor[1], wrap(math.degrees(math.atan2(dy, dx)) - p[2]),
                        math.hypot(dx, dy), 0.0))
        return out
    exp = wrap(math.degrees(math.atan2(ref[1] - p[1], ref[0] - p[0])) - p[2])
    out = []
    for b, npts, wid, rng in lidar_face_clusters(n, exp, 60.0, 170.0, LIVE_HOME_RMAX_MM):
        if BOX_W_MM[0] <= wid <= BOX_W_MM[1]:
            h = math.radians(p[2] + b)
            out.append(('LiDAR', p[0] + rng * math.cos(h), p[1] + rng * math.sin(h), b, rng, wid))
    objs, t = getattr(n, 'cam_objs', None), getattr(n, 'cam_objs_t', 0.0)
    if objs and time.time() - t < 0.8:
        for o in objs:
            if BOX_W_MM[0] <= o.get('w', 0) <= BOX_W_MM[1]:
                h = math.radians(p[2] + o['b'])
                out.append(('camera', p[0] + o['r'] * math.cos(h), p[1] + o['r'] * math.sin(h), o['b'], o['r'], o['w']))
    return out


_OTHER_ZONES = {}


def _other_zones(home):
    """The stored coordinates of every OTHER zone, read once. Only the zone ITSELF is left out (within
    OTHER_ZONE_SELF_MM of `home`). 2026-11-06 07:00 M3 #63: this left out everything within 600 mm, and M1 (540, 1960)
    is only 545 mm from M3 (7, 2075) - so M1 was never an 'other zone', live homing locked onto the M1 box (354, 1973),
    186 mm from M1, and the rover drove to M1 instead of M3. The real M3 box sits 770+ mm from M1."""
    key = (round(home[0]), round(home[1]))
    if key not in _OTHER_ZONES:
        try:
            zs = json.load(open(ZONES_F))
            _OTHER_ZONES[key] = [(float(v[0]), float(v[1])) for k, v in zs.items() if not k.startswith('_')
                                 and isinstance(v, list)
                                 and math.hypot(v[0] - home[0], v[1] - home[1]) > OTHER_ZONE_SELF_MM]
        except Exception:
            _OTHER_ZONES[key] = []
    return _OTHER_ZONES[key]


def _scan_arena_pts(n, p, rmax):
    """The live scan as arena points (pose places them), every 2nd point, out to rmax."""
    sc = n.sc
    if sc is None:
        return []
    out = []
    for k in range(0, len(sc.ranges), 2):
        r = sc.ranges[k]
        if not (math.isfinite(r) and 0.0 < r < sc.range_max):
            continue
        rm = r * 1000.0
        if rm < 150.0 or rm > rmax:
            continue
        a = math.radians(p[2]) + sc.angle_min + k * sc.angle_increment + math.radians(LASER_YAW)
        out.append((p[0] + rm * math.cos(a), p[1] + rm * math.sin(a)))
    return out


def _home_target(n, home, p, settle=False):
    """The marker box NOW, LOCKED: the first lock is the box-sized object nearest the stored point (<= FIRST_R); after
    that only objects within GATE of the lock (LiDAR first), smoothed - the wall/stairs beyond the carpet (~400 mm from
    M3 on #40) can never take over. Sets n.home_lock. (lock_x, lock_y, src, mm_from_stored, bearing, range, width) or None."""
    lock = getattr(n, 'home_lock', None)
    ref = lock if lock is not None else home
    gate = LIVE_HOME_GATE_MM if lock is not None else (MAPLE_FIRST_R_MM if _maple_homing(home) else LIVE_HOME_FIRST_R_MM)
    others = _other_zones(home)
    ok = [c for c in _home_candidates(n, ref, p) if math.hypot(c[1] - ref[0], c[2] - ref[1]) <= gate
          and all(math.hypot(c[1] - z[0], c[2] - z[1]) > LIVE_HOME_OTHER_ZONE_MM for z in others)]
    if not ok and lock is not None and _maple_homing(home):
        # RE-LOCK (2026-11-16, M3 #107: "went to the zone perfectly, but didn't lock, didn't spray"): the FIRST lock was
        # taken 1.07 m out while curving left - the pose heading lags on a curve, so the maple was placed ~400 mm RIGHT
        # of where it is; the 120 mm gate then threw away every later (true) sighting, centring stepped toward the
        # wrong spot and REACHED was measured to it (651 mm). Only the recognised maple counts here, so a maple seen in
        # 2 camera frames, within FIRST_R of the stored point and NEARER to it than the lock, replaces the lock.
        cs = [c for c in _home_candidates(n, home, p) if math.hypot(c[1] - home[0], c[2] - home[1]) <= MAPLE_FIRST_R_MM
              and all(math.hypot(c[1] - z[0], c[2] - z[1]) > LIVE_HOME_OTHER_ZONE_MM for z in others)]
        dl = math.hypot(lock[0] - home[0], lock[1] - home[1])
        cs = [c for c in cs if math.hypot(c[1] - home[0], c[2] - home[1]) < dl - 50.0]
        if cs:
            c = min(cs, key=lambda c: math.hypot(c[1] - home[0], c[2] - home[1]))
            ct, prv = getattr(n, 'cam_objs_t', 0.0), getattr(n, 'relock_cand', None)
            if prv is not None and math.hypot(c[1] - prv[0], c[2] - prv[1]) <= RELOCK_AGREE_MM and ct > prv[2]:
                n.relock_cand = None
                print('    RE-LOCK (maple): the lock (%.0f, %.0f) is %.0f mm from the marker and no longer seen; the maple '
                      'is at (%.0f, %.0f), %.0f mm from it (%+.1f deg, %.0f mm) - locking onto it'
                      % (lock[0], lock[1], dl, c[1], c[2], math.hypot(c[1] - home[0], c[2] - home[1]), c[3], c[4]), flush=True)
                n.home_lock = (c[1], c[2])
                L = n.home_lock
                return (L[0], L[1], c[0], math.hypot(L[0] - home[0], L[1] - home[1]), c[3], c[4], c[5])
            if prv is None or math.hypot(c[1] - prv[0], c[2] - prv[1]) > RELOCK_AGREE_MM:
                n.relock_cand = (c[1], c[2], ct)
    if not ok:
        return None
    pick = min(ok, key=lambda c: (c[0] != 'LiDAR', math.hypot(c[1] - ref[0], c[2] - ref[1])))
    if lock is None and settle and _maple_homing(home):
        # SETTLED FIRST LOCK (EARLY branch only, > LIVE_HOME_START_MM out): wait for a steady heading + 2 agreeing frames
        g = n.gyro_dps() if hasattr(n, 'gyro_dps') else None
        ct, fc = getattr(n, 'cam_objs_t', 0.0), getattr(n, 'first_cand', None)
        if g is None or abs(g) >= FIRST_LOCK_MAX_DPS:
            n.first_cand = None
            return None
        if fc is None or math.hypot(pick[1] - fc[0], pick[2] - fc[1]) > FIRST_LOCK_AGREE_MM:
            n.first_cand = (pick[1], pick[2], ct)
            return None
        if ct - fc[2] < FIRST_LOCK_GAP_S:
            return None
        n.first_cand = None
    if lock is None:
        n.home_lock = (pick[1], pick[2])
        print('    LOCK (%s): first lock at (%.0f, %.0f), %.0f mm from the marker (%+.1f deg, %.0f mm, from (%.0f, %.0f) hdg %.0f)'
              % (pick[0], pick[1], pick[2], math.hypot(pick[1] - home[0], pick[2] - home[1]), pick[3], pick[4],
                 p[0], p[1], p[2]), flush=True)
    else:
        n.home_lock = (lock[0] + 0.5 * (pick[1] - lock[0]), lock[1] + 0.5 * (pick[2] - lock[1]))
    L = n.home_lock
    return (L[0], L[1], pick[0], math.hypot(L[0] - home[0], L[1] - home[1]), pick[3], pick[4], pick[5])


COLOUR_DEAD_S, COLOUR_HEAL_EVERY_S = 3.0, 20.0   # 2026-11-17 operator: "restart it in software" - the Orbbec's own


def _colour_heal(n, chz, dhz):
    """A DEAD colour stream (color_hz < 0.5) with LIVE depth for COLOUR_DEAD_S -> restart ONLY the colour stream with
    the driver's /camera/toggle_color (off, 1.5 s, on). Proven 2026-11-17 17:5x: 0.0 -> 9.4 Hz, no node restart (a
    restart of fpms-camera-rover1 crashed the kernel 11-16). Non-blocking; at most once every COLOUR_HEAL_EVERY_S."""
    now = time.time()
    if chz is None or chz >= 0.5 or not dhz or dhz < 1.0:
        n.cam_dead_t = None
        return
    if getattr(n, 'cam_dead_t', None) is None:
        n.cam_dead_t = now
    if now - n.cam_dead_t < COLOUR_DEAD_S or now - getattr(n, 'cam_heal_t', 0.0) < COLOUR_HEAL_EVERY_S:
        return
    n.cam_heal_t = now
    try:
        from std_srvs.srv import SetBool
        import threading
        if getattr(n, 'cam_heal_cli', None) is None:
            n.cam_heal_cli = n.create_client(SetBool, '/camera/toggle_color')
        print('  CAMERA: colour stream DEAD %.0f s (depth %.1f Hz) - restarting the colour stream (toggle_color off/on)'
              % (now - n.cam_dead_t, dhz), flush=True)
        n.cam_heal_cli.call_async(SetBool.Request(data=False))
        threading.Timer(1.5, lambda: n.cam_heal_cli.call_async(SetBool.Request(data=True))).start()
    except Exception as e:
        print('  CAMERA: colour restart failed: %s' % e, flush=True)


def _cam_objs_listen(n):
    if getattr(n, 'cam_sub', None) is None:
        def _cb(msg):
            try:
                d = json.loads(msg.data)
                n.cam_objs, n.cam_objs_t = d.get('obj') or [], time.time()
                n.cam_maple = d.get('maple')                   # 2026-11-12: the red maple (colour + 3-D shape)
                chz = d.get('color_hz')
                n.cam_color_ok = chz is None or chz >= 0.5     # 2026-11-17: colour DEAD = a stale picture on live depth
                if not n.cam_color_ok:                         # (phantom maples) -> no camera maple / objects at all
                    n.cam_objs, n.cam_maple = [], {'why': 'COLOUR STREAM DEAD (%.1f Hz)' % chz, 'n_red': 0}
                _colour_heal(n, chz, d.get('depth_hz'))        # 2026-11-17: restart the colour stream in software
            except Exception:
                pass
        n.cam_sub = n.create_subscription(String, '/camera/preview/stats', _cb, 5)


def lidar_face_center(n, zxy, win_deg=50.0, rmin=150.0, rmax=550.0):
    """The marker's face in the live scan, BODY frame: (bearing_left_deg of its MIDDLE - between the two ends of the
    biggest connected cluster - , points, width_mm, range_mm) or None. The window is centred on where the stored
    coordinate is expected (pose only picks the window; the answer is relative to the rover)."""
    sc = n.sc
    if sc is None:
        return None
    p = n.ap
    exp = wrap(math.degrees(math.atan2(zxy[1] - p[1], zxy[0] - p[0])) - p[2])
    pts = []
    for k, r in enumerate(sc.ranges):
        if not (math.isfinite(r) and 0.0 < r < sc.range_max):
            continue
        a = sc.angle_min + k * sc.angle_increment + math.radians(LASER_YAW)
        rm = r * 1000.0
        b = wrap(math.degrees(a))
        if rmin <= rm <= rmax and abs(wrap(b - exp)) <= win_deg:
            pts.append((b, rm * math.cos(a), rm * math.sin(a)))
    pts.sort()
    clusters, cur = [], []
    for q in pts:
        if cur and math.hypot(q[1] - cur[-1][1], q[2] - cur[-1][2]) > 45.0:
            clusters.append(cur)
            cur = []
        cur.append(q)
    if cur:
        clusters.append(cur)
    clusters = [c for c in clusters if len(c) >= 6]
    if not clusters:
        return None
    c = max(clusters, key=len)
    mx, my = (c[0][1] + c[-1][1]) / 2.0, (c[0][2] + c[-1][2]) / 2.0
    return (math.degrees(math.atan2(my, mx)), len(c),
            math.hypot(c[-1][1] - c[0][1], c[-1][2] - c[0][2]), math.hypot(mx, my))


def micro_turn(n, deg):
    """A small in-place turn closed on the board's fused heading (run_in_turn skips anything under RUN_IN_TOL); with no
    /odom (odom_node down, 2026-12-04) on the integrated raw gyro instead."""
    hd = n.fused_yaw
    if hd() is None and hasattr(n, 'gyro_heading'):
        hd = n.gyro_heading
    y0 = hd()
    if y0 is None or abs(deg) < 0.5:
        return 0.0
    tw = Twist()
    tw.angular.z = 0.8 if deg > 0 else -0.8
    t0 = time.time()
    while time.time() - t0 < 2.5:
        y = hd()
        if y is not None and abs(wrap(y - y0)) >= abs(deg) - MICRO_LEAD_DEG:
            break
        n.pub.publish(tw)
        time.sleep(CMD_DT)
    n.stop()
    time.sleep(0.6)
    y = hd()
    return wrap(y - y0) if y is not None else 0.0


def _retarget_to(n, zone, zxy, goal, obs, p, mx, my, rwhy):
    """The found target (mx, my) -> the sideways-corrected goal, re-planned and checked (camera_retarget's tail)."""
    # AUDIT 2026-11-15 (Rover 2 session #R2): n.look_found (the arrival FACE target, M3 by depth) is set only on the
    # TRUSTED returns below - it used to be set here, so a point called "NOT trusted" was still faced on arrival
    dx, dy = mx - zxy[0], my - zxy[1]
    seen = 'FOUND %s: %s -> (%.0f, %.0f), stored (%.0f, %.0f)' % (zone, rwhy, mx, my, zxy[0], zxy[1])
    if True:
        # SIDEWAYS ONLY, every zone (2026-11-04: M1 also took the shift ALONG the camera ray - the measured
        # point is the fern's middle, ~100 mm behind its front - and RAMMED M1). How far in the rover stops
        # stays the stored coordinate's; M3's LiDAR dock still measures its face.
        rx, ry = mx - p[0], my - p[1]
        L = math.hypot(rx, ry) or 1.0
        ux, uy = rx / L, ry / L
        along = dx * ux + dy * uy
        dx, dy = dx - along * ux, dy - along * uy
    sh = math.hypot(dx, dy)
    if sh > LOOK_MAX_SHIFT_MM:
        return None, '%s | %.0f mm off the stored coordinate - over %.0f, NOT trusted' % (seen, sh, LOOK_MAX_SHIFT_MM)
    if sh < LOOK_MIN_SHIFT_MM:
        n.look_found = (mx, my)              # trusted (only no shift needed)
        return None, '%s | within %.0f mm - the stored coordinate is right, driving on' % (seen, sh)
    ngoal = (goal[0] + dx, goal[1] + dy)
    if not on_mat(ngoal):
        return None, '%s | the corrected goal (%.0f, %.0f) is off the carpet - not used' % (seen, ngoal[0], ngoal[1])
    nz = (zxy[0] + dx, zxy[1] + dy)
    obs2 = [q for q in obs if math.hypot(q[0] - mx, q[1] - my) > LOOK_DROP_MM]
    path, pwhy = plan_route((p[0], p[1]), ngoal, obs2)
    if path is None:
        return None, '%s | no clear route to the corrected goal (%s) - not used' % (seen, pwhy)
    arrived, _traj, clear, tight = simulate(path, p, ngoal, obs2)
    ok = (arrived and (clear is None or clear >= sf.ROVER_HALF + 10.0)
          and (tight is None or tight >= R_MIN - R_MIN_TOL))
    if not ok:
        return None, '%s | the corrected approach is not a safe motion (arrives %s, clearance %s, radius %s) - not used' % (
            seen, arrived, None if clear is None else round(clear), None if tight is None else round(tight))
    n.look_found = (mx, my)                  # trusted: the goal moved onto it
    return (nz, ngoal, path), '%s | target moved %+.0f, %+.0f mm (%.0f)%s -> goal (%.0f, %.0f), %s' % (
        seen, dx, dy, sh, ' sideways only - the stop distance stays the stored one',
        ngoal[0], ngoal[1], pwhy)


def camera_retarget(n, zone, zxy, goal, obs):
    """Stopped near `zone`: find its learned look and correct the target. Returns ((zxy, goal, path) or None, why)."""
    try:
        import numpy as _np
        import cv2 as _cv2
        import look_dock as ld
        if zone in TREE_ZONES:
            # 2026-11-15 M1 #61 sprayed ~200 mm LEFT of the tree: the tree stands ~100 mm right of / 80 mm past the
            # stored M1 point, the photo look found 8 matches, and at 339 mm the camera sees only a slice of the tree.
            # From here (~600 mm) the WHOLE tree is in view: find it by colour + 3-D shape and dock on it.
            time.sleep(LOOK_SETTLE_S)
            z, why = _camera_capture(n, '/tmp/fpms_dock_%s.npz' % zone)
            if z is None:
                return None, why + ' - docking on the stored coordinate'
            p = n.ap
            hit = tree_from_capture(n, z, zxy)
            if hit is None:
                return None, ('the ORANGE TREE was not seen within %.0f mm of the stored %s - docking on the stored '
                              'coordinate' % (TREE_NEAR_MARKER_MM, zone))
            c, mx, my, dmk = hit
            if dmk > TREE_LOCK_MAX_MM:
                return None, ('the ORANGE TREE was seen %.0f mm from the stored %s - over %.0f, NOT locked - docking on the '
                              'stored coordinate' % (dmk, zone, TREE_LOCK_MAX_MM))
            n.look_found = (mx, my)            # LOCKED here (whole tree in view); arrival faces it from the live pose
            return _retarget_to(n, zone, zxy, goal, obs, p, mx, my,
                                'the ORANGE TREE (colour + 3-D: %.0f mm wide, a %d mm orange, %.0f mm from the stored '
                                'point)' % (c['w'], c.get('fruit_mm', 0), dmk))
        look = None if zone in LOOK_DEPTH_ZONES else ld.load_look(zone)
        if look is None and zone not in LOOK_DEPTH_ZONES:
            return None, 'no usable saved look for %s' % zone
        time.sleep(LOOK_SETTLE_S)
        z, why = _camera_capture(n, '/tmp/fpms_dock_%s.npz' % zone)
        if z is None:
            return None, why + ' - docking on the stored coordinate'
        p = n.ap
        D = z['depth'].astype(_np.float32)
        D[D == 0] = _np.nan
        import warnings as _w
        with _w.catch_warnings():
            _w.simplefilter('ignore')
            dmed = _np.nan_to_num(_np.nanmedian(D, 0))
        bgr = z['color'] if str(z['color_encoding']) != 'rgb8' else _cv2.cvtColor(z['color'], _cv2.COLOR_RGB2BGR)
        if zone in LOOK_DEPTH_ZONES:
            r = ld.find_solid_near(dmed, z['depth_K'], p, zxy, LOOK_DEPTH_RADIUS_MM, min_px=LOOK_DEPTH_MIN_PX)
        else:
            r = ld.recognise(look, bgr, dmed, z['depth_K'], z['color_K'])
        if not r['ok']:
            return None, '%s look NOT found (%s) - docking on the stored coordinate' % (zone, r['why'])
        mx, my = ld.body_to_arena(p, r['fwd_mm'], r['left_mm'])
        return _retarget_to(n, zone, zxy, goal, obs, p, mx, my, r['why'])
    except Exception as e:                                   # never let the camera stop a run
        return None, 'camera look failed: %s - docking on the stored coordinate' % e


STALL_STOPS = False      # 2026-11-04 M3 #35: a stalled weak side is not a stuck rover - warn; NO PROGRESS stops
STALL_S = 1.5            # a side this long under STALL_FRAC of what it was asked = stalled
# STALL RELIEF + UNWEDGE (2026-11-13 17:31 HOME retrace: the yaw-rate loop pinned w at W_CMD_MAX (wanted 105 deg, got 66),
# the RIGHT side was asked 240 mm/s against full scrub, turned 0, and NOPROG ended the leg 1 m from HOME. Same 240 on the
# right in the 11-12 M3 curve stalls.) Only acts once a stall has begun - normal driving is unchanged.
RELIEF_S = 1.2           # a side STALLED -> integrator reset + turn capped (feed-forward only) this long
RELIEF_W_MAX = 0.6       # rad/s turn cap during a relief (outer side <= |v| + 60 mm/s)
RELIEF_MAX = 6           # reliefs per drive
UNWEDGE_TRIES = 2        # NOT MOVING: straight bursts (corridor checked first) before giving up
UNWEDGE_S = 0.6          # s per burst (~85 mm at 0.14 m/s)
UNWEDGE_REACH_MM = 150.0 # the corridor that must be clear for a burst
STALL_MIN_MPS = 0.06     # only judged when a side is asked for at least this
STALL_FRAC = 0.10
INNER_MIN_MPS = 0.07     # 2026-11-13 M3 #91 HOME: reversing at 0.14 with the turn pinned at W_CMD_MAX asked the inner side
                         # for 0.04 m/s - below what it can drive on carpet - it stopped, the outer side alone could not
                         # drag the rover ("only the right side motors running"). Forward AND reverse: |w| keeps the inner side >= this.
# DEADZONE COMPENSATION + S-CURVE RAMP (2026-11-13, operator: "research how real rovers do it, ROS 2 solution, S-curve").
# Nav2 Regulated Pure Pursuit keeps a minimum speed and never crawls a curve; ros2_control's diff_drive_controller
# limits acceleration AND jerk (an S-curve); skid-steer/mecanum robots on carpet use deadzone compensation (no wheel is
# commanded between 0 and its stall speed) + stall detection with a kick. Rover 1: a side asked < ~0.10 m/s on carpet
# stops (0.04 and even 0.07 m/s stalled, M3 #91/#92 HOME) and the other side alone cannot drag the rover.
SIDE_FLOOR_MPS = 0.10    # the slower side never runs between 0 and this (stick-slip floor, memory: ~0.10)
SIDE_MAX_MPS = 0.32      # ...and the faster side never above this while it does so
SCURVE_A_LIN, SCURVE_J_LIN = 0.6, 4.0     # m/s^2, m/s^3
SCURVE_A_ANG, SCURVE_J_ANG = 8.0, 80.0    # rad/s^2, rad/s^3 - light: w is already shaped by the yaw-rate loop, a heavy
                                          # ramp would sit INSIDE that loop as lag (only clips spikes, 0 -> 1 in ~0.25 s)
HALF_TRACK_M = 0.10      # wheel centre line to the rover's centre line (230 mm across the outer edges)
WHEEL_COUNTS_PER_MM = 4.968
STALL_ONE_LO = 0.15      # one wheel under this fraction of its side's asked speed while
STALL_ONE_HI = 0.60      # its partner turns over this = LIFTED or WEDGED (2026-11-04, rode up onto M1)
STALL_ONE_MIN_V = 0.08   # only while DRIVING: in an in-place turn the weak left motor lags ~1.5 s normally
STALL_ONE_STOPS = False  # 2026-11-04 M1 #21: a weak LEFT motor stalls in reverse turns while the rover STILL MOVES - no-progress covers wedging
NOPROG_S = 3.0           # commanded |v| >= NOPROG_MIN_V this long but the pose moved < NOPROG_MM = wedged
NOPROG_MM = 40.0
NOPROG_MIN_V = 0.08


def side_floor(vx, wz):
    """DEADZONE COMPENSATION: (v, w) such that the slower side drives at >= SIDE_FLOOR_MPS. The SAME curve (v and w
    scaled together - the radius stays) driven faster, the faster side <= SIDE_MAX_MPS; if that is not enough the curve
    opens just enough. Straight-ish commands and pivots (both sides >= the floor already) pass unchanged."""
    av = abs(vx)
    if av < 0.02:
        return vx, wz
    b = HALF_TRACK_M
    inner = av - abs(wz) * b
    if inner >= SIDE_FLOOR_MPS or inner <= -SIDE_FLOOR_MPS:
        return vx, wz
    if inner > 0.0:
        outer = av + abs(wz) * b
        k = min(SIDE_FLOOR_MPS / inner, SIDE_MAX_MPS / outer)
        vx2, wz2 = vx * k, wz * k
        if abs(vx2) - abs(wz2) * b < SIDE_FLOOR_MPS - 1e-6:
            wz2 = math.copysign(max(0.0, (abs(vx2) - SIDE_FLOOR_MPS) / b), wz2)
        return vx2, wz2
    return vx, math.copysign(max(0.0, (av - SIDE_FLOOR_MPS) / b), wz)    # inner would creep backwards: open the curve


class SCurveRamp:
    """S-CURVE ramp of the commanded (v, w): acceleration AND jerk limited (ros2_control diff_drive_controller style).
    Only shapes the drive loop's own commands - every stop still zeroes /cmd_vel at once."""

    def __init__(self, v0=0.0, w0=0.0):
        self.v, self.w, self.av, self.aw, self.t = v0, w0, 0.0, 0.0, None

    @staticmethod
    def _step(x, a, target, amax, jmax, dt):
        a_new = max(a - jmax * dt, min(a + jmax * dt, (target - x) / dt))
        a_new = max(-amax, min(amax, a_new))
        x_new = x + a_new * dt
        if (target - x) * (target - x_new) <= 0.0:          # reached or passed: land on the target
            return target, 0.0
        return x_new, a_new

    def step(self, v, w):
        now = time.time()
        dt = CMD_DT if self.t is None else max(0.01, min(0.2, now - self.t))
        self.t = now
        self.v, self.av = self._step(self.v, self.av, v, SCURVE_A_LIN, SCURVE_J_LIN, dt)
        self.w, self.aw = self._step(self.w, self.aw, w, SCURVE_A_ANG, SCURVE_J_ANG, dt)
        return self.v, self.w


def wheel_stall(n, v, w):
    """Why a side's wheels are stalled for the command (v m/s, w rad/s), or None. Board order: LEFT = ports 3,4
    (operator's M1, M2), RIGHT = ports 1,2 (operator's M3, M4). Magnitudes only (BASE_REVERSED flips signs)."""
    ws = n.wheel_speeds()
    if ws is None:
        return None
    # SIDES FIXED 2026-11-13: since the 11-11 BASE_REVERSED=False flip the encoders arrive in BOARD order, M1,M2 = LEFT
    # (positive in a RIGHT pivot), M3,M4 = RIGHT. The old labels (written for the reversed order) called every LEFT
    # stall "RIGHT" - the operator saw "only the right side motors running, not the left".
    for name, want, (a, b) in (('LEFT', v - w * HALF_TRACK_M, (abs(ws[0]), abs(ws[1]))),
                               ('RIGHT', v + w * HALF_TRACK_M, (abs(ws[2]), abs(ws[3])))):
        want_c = abs(want) * 1000.0 * WHEEL_COUNTS_PER_MM
        if abs(want) >= STALL_MIN_MPS and max(a, b) < STALL_FRAC * want_c:
            return ('%s wheels STALLED (that side asked %.0f mm/s = %.0f counts/s, its wheels turn %.0f / %.0f counts/s)'
                    % (name, abs(want) * 1000.0, want_c, a, b))
        if (STALL_ONE_STOPS and abs(v) >= STALL_ONE_MIN_V and abs(want) >= STALL_MIN_MPS
                and min(a, b) < STALL_ONE_LO * want_c and max(a, b) > STALL_ONE_HI * want_c):
            return ('%s side: ONE WHEEL turns %.0f counts/s, its partner %.0f, of %.0f asked - a wheel is LIFTED or WEDGED'
                    % (name, max(a, b), min(a, b), want_c))
    return None


def turn_lead_deg():
    """How far short of the target to stop, in degrees. A HINT, NOT AN AUTHORITY.

    Ported from Rover 2's learned.py, including the properties that matter more
    than the value:
      * EVERY VALUE IS BOUNDED. "A stored file is not trusted an inch further
        than a fresh measurement would be: anything outside its band is
        discarded and the conservative default used instead. A corrupt or
        hand-edited file can make the rover cautious. It cannot make it
        reckless."
      * it is re-measured on the first turn of every run and overwritten.
    """
    try:
        with open(LEARNED_PATH) as f:
            v = float(json.load(f)['turn_lead_deg'])
        if TURN_LEAD_MIN <= v <= TURN_LEAD_MAX:
            return v
    except Exception:
        pass
    return TURN_LEAD_DEG_DEFAULT


def save_turn_lead(deg):
    """READ-MODIFY-WRITE, atomically, best effort.

    Rover 2 paid for both halves of this. Run 197: two learners each held their
    own copy of the whole store and "whichever saved last silently clobbered
    the other's learning" - so this merges rather than replaces. And os.replace
    so "a killed run cannot truncate it". Never let a read-only filesystem end
    a mission: failure here is silent on purpose.
    """
    deg = max(TURN_LEAD_MIN, min(TURN_LEAD_MAX, float(deg)))
    try:
        try:
            with open(LEARNED_PATH) as f:
                keep = json.load(f)
        except Exception:
            keep = {}
        keep['turn_lead_deg'] = round(deg, 2)
        tmp = LEARNED_PATH + '.tmp'
        with open(tmp, 'w') as f:
            json.dump(keep, f, indent=1, sort_keys=True)
        os.replace(tmp, LEARNED_PATH)
    except Exception:
        pass
    return deg


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def yaw_of(o):
    return math.degrees(math.atan2(2.0 * (o.w * o.z + o.x * o.y),
                                   1.0 - 2.0 * (o.y * o.y + o.z * o.z)))


# ---- SITES (2026-11-09, operator: "the rover can work in ANY setup, ANY environment ... I click a coordinate on the
# map and that's the coordinate. Not the LiDAR cluster, the actual coordinate.") ---------------------------------------
# ~/.fpms_zones.json may carry "_site": {"name", "mode": "coordinates", "bounds": "carpet"|null, "range_mm",
#   "start_lock_min", "approach": {"M1": {"standoff": mm, "face": deg|null=auto, "straight": mm}, ...}}
# and a "WATER": [x, y, half] target. No "_site" = the proven carpet behaviour, unchanged.
#   bounds null     -> OPEN: no carpet edges, only range_mm from HOME (obstacles come from the LiDAR as always)
#   mode coordinates-> the target IS the stored point: no LiDAR-box lock, no box centring, no camera snapping/docking;
#                      it stops `standoff` short of the point and faces it
#   face null       -> the approach direction is chosen at run time: the straight line from where it starts, else the
#                      first clear one within +-80 deg (the forest's fixed carpet approach ran into an object, #71)
OPEN_SITE = False
SITE_RANGE = 4000.0
COORD_MODE = False
SITE_NAME = 'carpet'


def apply_site(site, zones, zone):
    global OPEN_SITE, SITE_RANGE, COORD_MODE, SITE_NAME, WATER_XY, FOREST_START_MIN, DIRECT_NEAR_MM
    global LIVE_HOME_ZONES, LIDAR_CENTER_ZONES, LOOK_ZONES, LOOK_DEPTH_ZONES, DOCK_ZONES
    SITE_NAME = str(site.get('name') or 'site')
    if isinstance(zones.get('WATER'), list):
        WATER_XY = (float(zones['WATER'][0]), float(zones['WATER'][1]))
        PINNED_GOALS['WATER'] = WATER_XY
    if site.get('bounds') is None:
        global GRID_BOX
        OPEN_SITE = True
        SITE_RANGE = float(site.get('range_mm') or 4000.0)
        xs = [HOME_XY[0]] + [float(v[0]) for k, v in zones.items() if not k.startswith('_') and isinstance(v, list)]
        ys = [HOME_XY[1]] + [float(v[1]) for k, v in zones.items() if not k.startswith('_') and isinstance(v, list)]
        GRID_BOX = (max(min(xs) - 1000.0, HOME_XY[0] - SITE_RANGE), max(min(ys) - 1000.0, HOME_XY[1] - SITE_RANGE),
                    min(max(xs) + 1000.0, HOME_XY[0] + SITE_RANGE), min(max(ys) + 1000.0, HOME_XY[1] + SITE_RANGE))
    if site.get('start_lock_min') is not None:
        FOREST_START_MIN = max(0.25, min(0.6, float(site['start_lock_min'])))
    if site.get('mode') == 'coordinates':
        COORD_MODE = True
        LIVE_HOME_ZONES = ()
        LIDAR_CENTER_ZONES = ()
        LOOK_ZONES = ()
        LOOK_DEPTH_ZONES = ()
        DOCK_ZONES = ()
    for z, a in (site.get('approach') or {}).items():
        if not isinstance(a, dict):
            continue
        old = PINNED_HEADON.get(z, (None, 300.0, 300.0))
        face = a.get('face')
        PINNED_HEADON[z] = ('auto' if face is None else float(face), float(a.get('standoff', old[1])),
                            float(a.get('straight', old[2])))
    if COORD_MODE and zone in PINNED_HEADON:
        DIRECT_NEAR_MM = max(DIRECT_NEAR_MM, PINNED_HEADON[zone][1] + 150.0)
    print('  SITE "%s": %s, %s, start lock >= %.2f%s' % (
        SITE_NAME, 'OPEN (no carpet edges, %.1f m from HOME)' % (SITE_RANGE / 1000) if OPEN_SITE else 'carpet edges',
        'targets are the stored coordinates' if COORD_MODE else 'LiDAR box homing', FOREST_START_MIN,
        (' | %s approach %s' % (zone, 'auto' if PINNED_HEADON[zone][0] == 'auto' else '%.0f deg' % PINNED_HEADON[zone][0]))
        if zone in PINNED_HEADON else ''))


def pinned_goal_site(zone, zxy, start_pose, obs):
    """pinned_goal, with a run-time approach when the site leaves the face to 'auto'."""
    hd = PINNED_HEADON.get(zone)
    if hd is None or hd[0] != 'auto':
        return pinned_goal(zone, zxy, start_pose, obs)
    b = math.degrees(math.atan2(zxy[1] - start_pose[1], zxy[0] - start_pose[0]))
    last = 'no approach tried'
    # 2026-11-21: every approach is planned; the GENTLEST clear one wins (was: the first clear one in this order)
    # 2026-11-21 evening (operator after M3 18:03: "it went WAY too close to Zone 1 ... should've started curving
    # earlier"): the gentlest was +40 - straight on past the obstacle maple toward M1 (458 mm from it), one late turn
    # into M3. +20 turns right after the maple, 552 mm from M1. An approach that passes within ZONE_KEEPOFF_MM of
    # ANOTHER zone now loses to any that does not; only when every approach does is the gentlest of them used.
    best, best_far = None, None
    for d in (0.0, -20.0, 20.0, -40.0, 40.0, -60.0, 60.0, -80.0, 80.0):
        if abs(d) > APPROACH_MAX_DEG:                     # 2026-11-21: +60 came up the middle, under M1
            continue
        PINNED_HEADON[zone] = (wrap(b + d), hd[1], hd[2])
        pk, why = pinned_goal(zone, zxy, start_pose, obs)
        if pk is None:
            last = why
            continue
        cost, run_in, along = _route_turning(pk[3], start_pose)
        oz, gap = _route_zone_gap(pk[3], zone)
        print('  approach to %s facing %4.0f deg (%+3.0f): clear - first turn %+4.0f, turning along the route %3.0f deg'
              ' -> %.0f | %s' % (zone, wrap(b + d), d, run_in, along, cost,
                                 'nearest other zone %s %.0f mm' % (oz, gap) if oz else 'no other zone'), flush=True)
        if best is None or cost < best[0] - 1e-6:
            best = (cost, d, pk, why)
        if (zone not in KEEPOFF_ZONES or oz is None or gap >= ZONE_KEEPOFF_MM) and (best_far is None or cost < best_far[0] - 1e-6):
            best_far = (cost, d, pk, why)
    if best_far is not None and best is not None and best_far[1] != best[1]:
        print('  approach %+.0f passes within %.0f mm of another zone - %+.0f keeps clear of it' % (
            best[1], ZONE_KEEPOFF_MM, best_far[1]), flush=True)
    if best_far is not None:
        best = best_far
    elif best is not None and zone in KEEPOFF_ZONES:
        print('  every clear approach passes within %.0f mm of another zone - the gentlest is used' % ZONE_KEEPOFF_MM,
              flush=True)
    if best is not None:
        cost, d, pk, why = best
        PINNED_HEADON[zone] = (wrap(b + d), hd[1], hd[2])
        print('  approach to %s: facing %.0f deg (%+.0f from the straight line) - the GENTLEST clear one (%.0f deg of '
              'turning)' % (zone, wrap(b + d), d, cost), flush=True)
        return pk, why
    PINNED_HEADON[zone] = hd
    return None, 'no clear approach within +-%.0f deg of the straight line (last: %s)' % (APPROACH_MAX_DEG, last)


_HUG_EXTRA_MIN = [0]        # 2026-11-21 evening: pinned_goal widens a hug 20 mm at a time until the SIMULATED drive clears
HUG_WIDEN_MAX = 200.0       # mm: how far a hug may be widened for the simulated drive
KEEPOFF_ZONES = ('M3',)     # 2026-11-21: the keep-off + widening apply to M3 only (M1 was proven at the booth 11-20)
ZONE_KEEPOFF_MM = 500.0     # 2026-11-21 evening: a route this close to ANOTHER zone's point loses (M3 18:03: 458 mm from M1)
_ZONES_LIVE = {}            # main() records the zones it uses (after the site is applied)


def _route_zone_gap(path, zone):
    """(the nearest OTHER marker zone, its distance to the route in mm) - or (None, None) when there is none."""
    import numpy as _np
    Z = _ZONES_LIVE
    if not Z:
        try:
            Z = json.load(open(ZONES_F))
        except Exception:
            return None, None
    others = [(k, v) for k, v in Z.items() if k in ('M1', 'M2', 'M3') and k != zone
              and isinstance(v, (list, tuple)) and len(v) >= 2]
    P = _np.asarray(path, dtype=float).reshape(-1, 2)
    if not others or len(P) < 1:
        return None, None
    k = _np.linspace(0.0, 1.0, 20)
    Q = _np.vstack([P[i] + _np.outer(k, P[i + 1] - P[i]) for i in range(len(P) - 1)]) if len(P) > 1 else P
    best = (None, None)
    for name, v in others:
        dd = float(_np.min(_np.hypot(Q[:, 0] - float(v[0]), Q[:, 1] - float(v[1]))))
        if best[1] is None or dd < best[1]:
            best = (name, dd)
    return best


def _route_turning(path, start_pose):
    """(cost, run-in turn deg, turning along the route deg) - how much a route turns: the stationary run-in turn plus
    the absolute heading change between its segments (each segment >= 60 mm, so the A* staircase does not count)."""
    run_in = wrap(run_in_target(path, start_pose) - start_pose[2])
    pts = [path[0]]
    for q in path[1:]:
        if math.hypot(q[0] - pts[-1][0], q[1] - pts[-1][1]) >= 60.0:
            pts.append(q)
    along, prev = 0.0, None
    for a, c in zip(pts, pts[1:]):
        h = math.degrees(math.atan2(c[1] - a[1], c[0] - a[0]))
        if prev is not None:
            along += abs(wrap(h - prev))
        prev = h
    return abs(run_in) + along, run_in, along


def on_mat(p):
    if OPEN_SITE:
        return math.hypot(p[0] - HOME_XY[0], p[1] - HOME_XY[1]) <= SITE_RANGE
    sl, st = _slack_at(p)
    return (EDGE - sl <= p[0] <= MAT_W - EDGE
            and EDGE <= p[1] <= MAT_H - EDGE + st)


def seg_clearance(a, b, obs):
    """Nearest obstacle point to the segment a-b (mm). 2026-11-21: numpy (was a Python loop, 1.0 s per M3 plan)."""
    if not obs:
        return None
    import numpy as _np
    ck = _SEG_CACHE.get('obs')
    if ck is obs and _SEG_CACHE.get('n') == len(obs):
        O = _SEG_CACHE['arr']
    else:
        O = _np.asarray(obs, dtype=float).reshape(-1, 2)
        _SEG_CACHE.update(obs=obs, n=len(obs), arr=O)
    ax, ay = float(a[0]), float(a[1])
    dx, dy = float(b[0]) - ax, float(b[1]) - ay
    L2 = dx * dx + dy * dy
    if L2 < 1e-6:
        d = _np.hypot(O[:, 0] - ax, O[:, 1] - ay)
    else:
        t = _np.clip(((O[:, 0] - ax) * dx + (O[:, 1] - ay) * dy) / L2, 0.0, 1.0)
        d = _np.hypot(O[:, 0] - (ax + t * dx), O[:, 1] - (ay + t * dy))
    return float(d.min())


START_SURVEY_S = 1.2     # 2026-11-21: the start survey (with the camera); 8 dry runs: same approach, clearance 266-271
_SEG_CACHE = {}


def _seg_clearance_slow(a, b, obs):
    """The original loop (kept for the equivalence test)."""
    if not obs:
        return None
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    best = None
    for ox, oy in obs:
        if L2 < 1e-6:
            d = math.hypot(ox - ax, oy - ay)
        else:
            t = max(0.0, min(1.0, ((ox - ax) * dx + (oy - ay) * dy) / L2))
            d = math.hypot(ox - (ax + t * dx), oy - (ay + t * dy))
        if best is None or d < best:
            best = d
    return best


def pick_goal(zone_xy, obs):
    """Closest standoff to the zone that is on the mat and clear — the point
    of the mission is the marker, so nearest first (lifted from m3_legs)."""
    zx, zy = zone_xy
    best = None
    so = STANDOFF_MIN
    while so <= STANDOFF_MAX:
        for dd in range(-180, 180, 5):
            t = math.radians(dd)
            g = (zx + so * math.cos(t), zy + so * math.sin(t))
            if not on_mat(g):
                continue
            # THE GOAL MUST BELONG TO THE MARKER IT WAS ASKED FOR.
            #
            # This sweep walks the standoff OUTWARD until something is
            # reachable in one fluid motion, and nothing stopped it walking
            # into a neighbour's half of the gap. M1 and M3 are 547 mm apart,
            # so a goal is only unambiguously M3's within ~273 mm of it.
            # Measured 2026-10-18, the goal it chose for "M3":
            #
            #     goal (660,1696): 625 mm from M3, 275 mm from M1
            #
            # The pursuit drove there and stopped, correctly - and the
            # operator watched the rover park next to M1 on an M3 run.
            # Rejecting these turns a silent wrong-marker drive into a
            # refusal, which is the honest failure.
            if _nearer_other_marker(g, zone_xy):
                continue
            if obs:
                c = seg_clearance(g, g, obs)
                if c is not None and c < NEED:
                    continue
            edge = min(g[0] - EDGE + MAT_SLACK['left'], MAT_W - EDGE - g[0],
                       g[1] - EDGE, MAT_H - EDGE + MAT_SLACK['top'] - g[1])
            if edge < WANT_EDGE_MM and not OPEN_SITE:
                continue
            yaw = math.degrees(math.atan2(zy - g[1], zx - g[0]))
            if best is None or edge > best[0]:
                best = (edge, so, g, yaw)
        if best is not None:
            return best
        so += 20.0
    return None


def _nearer_other_marker(goal, zone_xy, tol_mm=1.0):
    """True if some OTHER surveyed zone is closer to `goal` than the one asked
    for. See the note in pick_reachable_goal: M1 and M3 are 547 mm apart, so a
    standoff pushed past ~273 mm toward M1 stops being an M3 goal at all."""
    try:
        zones = json.load(open(ZONES_F))
    except Exception:
        return False
    d_want = math.hypot(goal[0] - zone_xy[0], goal[1] - zone_xy[1])
    for v in zones.values():
        if not isinstance(v, (list, tuple)) or len(v) < 2:
            continue
        if math.hypot(v[0] - zone_xy[0], v[1] - zone_xy[1]) < tol_mm:
            continue                      # that's the target itself
        if math.hypot(goal[0] - v[0], goal[1] - v[1]) < d_want:
            return True
    return False


# A GOAL THAT IS KNOWN GOOD, so a noisy scan cannot change the answer.
#
# pick_reachable_goal re-derives the goal on every run, and the obstacle
# survey it depends on is not perfectly repeatable - which is how the same
# arena produced "315 mm reachable" and "nothing reachable" minutes apart,
# and how an earlier run settled on a goal 275 mm from M1. Probed
# 2026-10-18 across 264 candidates, three passed every test, and this is
# the honest one: clearance exactly at the 170 mm standard (not the 159 mm
# that only passed under the old laxer test), 87 mm of edge margin, 365 mm
# from M3.
#
# IT IS STILL VERIFIED EVERY RUN against the live pose and the live scan -
# pinning the number must never mean driving somewhere today's scan
# rejects. If it fails, the sweep runs as before and says so.
# HEAD-ON PINS (2026-11-04, operator: M1 #20 "too right"): zone -> (face deg, standoff mm, straight-in mm). The goal
# is `standoff` in front of the zone's CURRENT coordinate, facing `face`, and the route ends with a straight line of
# `straight-in` mm onto it - the nose (and the spray, and the camera's saved look) points at the marker.
PINNED_HEADON = {'M1': (95.0, 360.0, 300.0),   # 2026-11-28 operator "too close" (reached 284): standoff 280 -> 360 (the 'perfect' run was 364)
                 'M3': ('auto', 233.0, 300.0)}   # 2026-11-15 19:35 operator: "curved WAY too much ... TURNED at the zone, could not
                 # find it - it should curve WHILE camera, LiDAR and IMU are on": AUTO = the straight line from the start (was
                 # 134, head-on, which swung it out to x 548 and left the maple 36 deg off the nose). Carpet default (a SITE in ~/.fpms_zones.json overrides it). FOREST 2026-11-06 was (110, 400, 200): in from the lower LEFT, 400 mm short of the
# surveyed box (-181, 1991), 200 mm straight in - parks clear of the ~1 m object at (195..1230, 1770..1950) where the
# carpet's park spot was (M3 #71 stopped 'no way round'). Dry run from HOME: clearance 420 mm, tightest 600.
# ARENA (carpet) value was (134.0, 233.0, 300.0) with M3 (7, 2075) - tag FULL-MISSION-20261106.   # M3 2026-11-04: at the MEASURED box (7,2075) - goal = the proven (169,1907)   # 280: the cup is BELOW the LiDAR - nose stops ~60-110 mm from it. 95 not 90: the lane past the box cleared only 216 mm at 90 (needs 220), 249 at 95
PINNED_GOALS = {
    # (302, 1693) -> (268, 1733) on 2026-10-22: the operator saw it stop "a
    # little too far from M3" (352 mm). 300 mm is the goal the 19:52 run used
    # and the operator called perfect; offline it passes with the box both
    # where it was and where it is now (body air 123-138 mm, mat edge 47 mm).
    # (268, 1733) -> (168, 1906) the same evening: "PERFECT, but it should
    # drive 200 mm closer to M3". The operator measured ~250 mm from the nose
    # to M3 at the old stop, so this leaves ~50 mm; 200 mm further along the
    # final approach (toward M3, face 120 deg). Needs ZONE_MAT_SLACK below.
    'M3': (168.0, 1906.0),
    'HOME': HOME_XY,           # the start box itself - was (223, 316), the OLD chassis HOME (2026-11-04)
    'WATER': WATER_XY,          # the point itself; a station there is docked on
}

# THE ARENA FRAME RUNS SHORT IN THE M3 CORNER. Coordinates put the nose 155 mm
# from M3's face where the operator measured 250, and the operator confirmed
# the rover stays ON the carpet 200 mm further on, which the frame's top edge
# (MAT_H - EDGE = 1780) forbids. So for M3 only the mat checks give way this
# much at the top and the left; everywhere else they are unchanged.
# ONLY NEAR THE MARKER: stage 2's first leg run (21:34, 2026-10-22) used the
# left slack along the WHOLE left edge and drove a leg at x=90 - the body ~55 mm
# off the carpet - to squeeze past the box. The operator's evidence (the gap
# measured at M3) covers the M3 corner, not the edge 700 mm below it.
ZONE_MAT_SLACK = {'M3': {'left': 100.0, 'top': 200.0, 'within': 450.0}}   # carpet default; was FOREST 2026-11-06 {250, 200, 700} (no carpet; the goal
# sits at x -44). ARENA value: {'left': 100.0, 'top': 200.0, 'within': 450.0}
MAT_SLACK = {'left': 0.0, 'top': 0.0, 'within': 0.0, 'zone': None}   # set by main()


# THE CARPET'S LEFT EDGE IS AT x = -70, NOT 0 - operator, 2026-10-22 (stage 2):
# with the pose at x=108 the rover had "40 mm clearance on the sides" between
# the carpet edge and the box (whose face the LiDAR put at x~300). Body half
# 145: right side 253 + 40 = 293 (the LiDAR said 300 - it was right); left
# side -37 - 40 = -77. The arena frame's carpet outline came from a photo warp
# and runs short here as it does in the M3 corner.
MAT_X0 = -70.0


def _slack_at(p):
    z = MAT_SLACK.get('zone')
    base = -MAT_X0
    if z is None or math.hypot(p[0] - z[0], p[1] - z[1]) > MAT_SLACK.get('within', 0.0):
        return base, 0.0
    return max(base, MAT_SLACK['left']), MAT_SLACK['top']


def arena_bounds():
    """(xmin, ymin, xmax, ymax) mm: the arena rectangle passed to the simple planner so its route stays INSIDE it. The
    LiDAR can't see the boundary line, so in an OPEN site A* otherwise treats the floor beyond the edge as free and
    routes through it (2026-11-27: M3 planned a leg to x=-190, 235 mm left of the mat, and drove out of the arena)."""
    return (EDGE + MAT_X0, EDGE, MAT_W - EDGE, MAT_H - EDGE + MAT_SLACK.get('top', 0.0))


def _clamp_mat(x, y):
    """Clamp a DRIVE goal inside the arena (on_mat's bounds + the zone slack). The live-homing FACE/spray target is left
    alone, so the rover stops AT the boundary and still sprays toward a marker sitting at/over the edge instead of
    driving out after it (2026-11-27: the maple lock read x=-116 and the homing drove the goal to x=-96, outside)."""
    sl, st = _slack_at((x, y))
    return (min(max(x, EDGE - sl), MAT_W - EDGE), min(max(y, EDGE), MAT_H - EDGE + st))


def pinned_goal(zone, zone_xy, start_pose, obs):
    """The pinned goal for `zone`, re-verified against the live scan.
    Returns (standoff, goal, yaw, path, why) like pick_reachable_goal, or
    (None, reason)."""
    hd = PINNED_HEADON.get(zone)
    if hd is not None:
        _fr = math.radians(hd[0])
        g = (zone_xy[0] - hd[1] * math.cos(_fr), zone_xy[1] - hd[1] * math.sin(_fr))
    else:
        g = PINNED_GOALS.get(zone)
    if g is None:
        return None, 'no pinned goal for %s' % zone
    zx, zy = zone_xy
    start = (start_pose[0], start_pose[1])
    if not on_mat(g):
        return None, 'pinned goal is off the mat'
    if _nearer_other_marker(g, zone_xy):
        return None, 'pinned goal is nearer another marker'
    edge = min(g[0] - EDGE + MAT_SLACK['left'], MAT_W - EDGE - g[0],
               g[1] - EDGE, MAT_H - EDGE + MAT_SLACK['top'] - g[1])
    if edge < WANT_EDGE_MM and not OPEN_SITE:
        return None, 'pinned goal edge margin %.0f mm' % edge
    if obs:
        c0 = seg_clearance(g, g, obs)
        if c0 is not None and c0 < NEED:
            return None, 'pinned goal sits %.0f mm from an obstacle' % c0
    # 2026-11-21 evening: a HUG route is built just outside NEED, but the pursuit may cut a few mm inside it; then the
    # whole approach used to be dropped (and M3 18:03 fell to +40, toward M1). Now the hug is widened 20 mm at a time
    # and simulated again (up to HUG_WIDEN_MAX) before the approach is given up.
    try:
        for ex in range(0, int(HUG_WIDEN_MAX if zone in KEEPOFF_ZONES else 0) + 1, 20):
            _HUG_EXTRA_MIN[0] = ex
            if hd is not None and hd[2] > 0:
                # straight in: route to a point hd[2] mm short of the goal on the facing line, then the line itself
                ap = (g[0] - hd[2] * math.cos(_fr), g[1] - hd[2] * math.sin(_fr))
                if obs:
                    c1 = seg_clearance(ap, g, obs)
                    if c1 is not None and c1 < NEED:
                        return None, 'the straight-in line passes %.0f mm from an obstacle' % c1
                path, why = plan_route(start, ap, obs)
                if path is not None:
                    path = list(path) + [g]
                    why = '%s, then %.0f mm straight in, head-on' % (why, hd[2])
            else:
                path, why = plan_route(start, g, obs)
            if path is None:
                return None, 'no route to the pinned goal: %s' % why
            arrived, traj, clear, tight = simulate(path, start_pose, g, obs, max_t=13.0 if hd is None else 20.0)
            if ('HUG' in str(why) and arrived and on_mat(traj[-1]) and clear is not None and clear < NEED
                    and zone in KEEPOFF_ZONES and ex + 20 <= HUG_WIDEN_MAX):
                continue
            break
    finally:
        _HUG_EXTRA_MIN[0] = 0
    if not arrived:
        return None, 'the sim does not arrive at the pinned goal'
    if not on_mat(traj[-1]):
        return None, 'the sim ends off the mat'
    if clear is not None and clear < NEED:
        return None, 'pinned route clearance %.0f mm (needs %.0f)' % (clear, NEED)
    if tight is not None and tight < R_MIN - R_MIN_TOL:
        return None, 'pinned route tightest %.0f mm (needs %.0f)' % (
            tight, R_MIN - R_MIN_TOL)
    yaw = math.degrees(math.atan2(zy - g[1], zx - g[0]))
    so = math.hypot(g[0] - zx, g[1] - zy)
    return (so, g, yaw, path,
            'PINNED, re-verified: clearance %s, tightest %s'
            % (('%.0f mm' % clear) if clear else 'clear',
               ('%.0f mm' % tight) if tight else 'straight')), None


# STAGE 2 - THE OBSTACLE CAN BE ANYWHERE (operator, 2026-10-22).
#
# HIDDEN DEPTH. The survey sees only the faces turned toward the rover. The
# box is 220 x 60 mm; turned end-on to HOME the LiDAR sees its 60 mm end and
# none of the 220 behind it. Offline, a box at (197,1573) turned 90 deg got a
# route with 109 mm of "air" that ran into the 160 mm the scan could not see.
# Each cluster is extended AWAY from the viewer by what a box no larger than
# OBS_MAX_DIM could still be hiding: OBS_MAX_DIM - its visible extent +
# OBS_MIN_DEPTH, never less than OBS_MIN_DEPTH. Seen face-on (220 wide) the
# box gets 60 mm of depth; seen end-on (60 wide) it gets the full 230.
OBS_MAX_DIM = 230.0
OBS_MIN_DEPTH = 60.0
OBS_LINK_MM = 110.0     # points this close belong to the same object
SHADOW_STEP = 40.0


def add_hidden_depth(pts, viewer):
    """pts + their shadows: each object extended away from `viewer` (x, y)."""
    if not pts:
        return pts
    n = len(pts)
    lab = [-1] * n
    c = 0
    for i in range(n):
        if lab[i] >= 0:
            continue
        lab[i] = c
        stack = [i]
        while stack:
            j = stack.pop()
            for k in range(n):
                if lab[k] < 0 and math.hypot(pts[j][0] - pts[k][0],
                                             pts[j][1] - pts[k][1]) <= OBS_LINK_MM:
                    lab[k] = c
                    stack.append(k)
        c += 1
    out = list(pts)
    for ci in range(c):
        cp = [pts[i] for i in range(n) if lab[i] == ci]
        ext = max(math.hypot(a[0] - b[0], a[1] - b[1]) for a in cp for b in cp)
        depth = min(OBS_MAX_DIM, max(OBS_MIN_DEPTH, OBS_MAX_DIM - ext + OBS_MIN_DEPTH))
        # A BOX EXTENDS PERPENDICULAR TO ITS VISIBLE FACE, not only straight away
        # from the viewer (21:58 run: a box turned so its hidden length leaned
        # LEFT - toward the leg - was missed by the radial shadow alone). The
        # face's direction is the cluster's principal axis; its normal is
        # turned away from the viewer.
        if len(cp) >= 2:
            mx = sum(q[0] for q in cp) / len(cp)
            my = sum(q[1] for q in cp) / len(cp)
            sxx = sum((q[0] - mx) ** 2 for q in cp)
            syy = sum((q[1] - my) ** 2 for q in cp)
            sxy = sum((q[0] - mx) * (q[1] - my) for q in cp)
            ax = 0.5 * math.atan2(2.0 * sxy, sxx - syy)       # face direction
            nx_, ny_ = -math.sin(ax), math.cos(ax)
            if nx_ * (mx - viewer[0]) + ny_ * (my - viewer[1]) < 0:
                nx_, ny_ = -nx_, -ny_
            for q in cp:
                k = SHADOW_STEP
                while k < depth:
                    out.append((q[0] + nx_ * k, q[1] + ny_ * k))
                    k += SHADOW_STEP
                out.append((q[0] + nx_ * depth, q[1] + ny_ * depth))
        for q in cp:
            dx, dy = q[0] - viewer[0], q[1] - viewer[1]
            d = math.hypot(dx, dy)
            if d < 1.0:
                continue
            ux, uy = dx / d, dy / d
            k = SHADOW_STEP
            while k < depth:
                out.append((q[0] + ux * k, q[1] + uy * k))
                k += SHADOW_STEP
            out.append((q[0] + ux * depth, q[1] + uy * depth))
    return out


# M1 sits below the scan plane (the markers are invisible at range), so a
# detour could clip it unseen. Every surveyed marker except the target joins
# the obstacles as its footprint (zones file: centre x, y and half size).
# Markers keep MARKER_AIR, not OBS_AIR: their footprint is drawn MARKER_SHRINK
# smaller, so every `clear < NEED` test leaves them MARKER_AIR. They do not
# move, and the four perfect regular runs (2026-10-22, before markers were
# obstacles at all) passed M1 at ~97-120 mm with no contact; at 100 mm the
# regular layout's proven pinned route failed by 3 mm on M1's corner.
MARKER_AIR = 60.0
MARKER_SHRINK = OBS_AIR - MARKER_AIR


NOGO_F = os.environ.get('FPMS_NOGO_F', os.path.expanduser('~/.fpms_nogo.json'))


def nogo_areas():
    """The Community tab's NO-GO AREAS (2026-11-18, operator: "avoid certain areas"): [[x0, y0, x1, y1], ...] arena mm,
    written by Cortex (map.nogo_set). Missing / unreadable file = none."""
    try:
        with open(NOGO_F) as f:
            areas = json.load(f).get('areas') or []
        return [[float(a[0]), float(a[1]), float(a[2]), float(a[3])] for a in areas if len(a) >= 4]
    except Exception:
        return []


def nogo_points(step=40.0):
    """Every no-go rectangle's edges as obstacle points (the planners keep their clearance from points)."""
    out = []
    for x0, y0, x1, y1 in nogo_areas():
        xa, xb, ya, yb = min(x0, x1), max(x0, x1), min(y0, y1), max(y0, y1)
        x = xa
        while x <= xb + 1e-6:
            out += [(x, ya), (x, yb)]
            x += step
        y = ya
        while y <= yb + 1e-6:
            out += [(xa, y), (xb, y)]
            y += step
    return out


def marker_points(zones, target, step=40.0, shrink=0.0):
    """Marker footprints as obstacle points. shrink=MARKER_SHRINK for the
    smooth planner (OBS_AIR - shrink = MARKER_AIR); straight legs use the full
    footprint, because LEG_AIR is already only 40 mm.
    2026-11-18: also the Community tab's no-go areas (nogo_points), so every planner routes around them."""
    out = nogo_points(step)
    for z, v in zones.items():
        if z == target or not isinstance(v, list) or len(v) < 3:
            continue
        cx, cy, h = float(v[0]), float(v[1]), max(10.0, float(v[2]) - shrink)
        k = -h
        while k <= h + 1e-6:
            out += [(cx + k, cy - h), (cx + k, cy + h), (cx - h, cy + k), (cx + h, cy + k)]
            k += step
    return out


def pick_reachable_goal(zone_xy, start_pose, obs):
    """Closest standoff to the marker that the PURSUIT can reach in ONE smooth
    motion. pick_goal() optimises edge-margin, which parks the goal down-right of
    a corner marker and forces a left HOOK back around the obstacle - a turn too
    wide for the chassis, so the curve overshoots. Instead: sweep candidate goals
    nearest-first, plan + forward-simulate each, and keep the CLOSEST one where
    the sim arrives, stays on the mat, stays clear, and never curves tighter than
    the chassis can hold. That is a goal the curve tucks into - genuinely fluid.
    Returns (standoff, goal, yaw_deg, path, why) or None."""
    zx, zy = zone_xy
    start = (start_pose[0], start_pose[1])
    so = TUNE['standoff_min']
    while so <= STANDOFF_MAX:
        best = None   # best goal AT this standoff, by tightest-radius margin
        for dd in range(-180, 180, 15):
            t = math.radians(dd)
            g = (zx + so * math.cos(t), zy + so * math.sin(t))
            if not on_mat(g):
                continue
            # THE GOAL MUST BELONG TO THE MARKER IT WAS ASKED FOR.
            #
            # This sweep walks the standoff OUTWARD until something is
            # reachable in one fluid motion, and nothing stopped it walking
            # into a neighbour's half of the gap. M1 and M3 are 547 mm apart,
            # so a goal is only unambiguously M3's within ~273 mm of it.
            # Measured 2026-10-18, the goal it chose for "M3":
            #
            #     goal (660,1696): 625 mm from M3, 275 mm from M1
            #
            # The pursuit drove there and stopped, correctly - and the
            # operator watched the rover park next to M1 on an M3 run.
            # Rejecting these turns a silent wrong-marker drive into a
            # refusal, which is the honest failure.
            if _nearer_other_marker(g, zone_xy):
                continue
            edge = min(g[0] - EDGE + MAT_SLACK['left'], MAT_W - EDGE - g[0],
                       g[1] - EDGE, MAT_H - EDGE + MAT_SLACK['top'] - g[1])
            if edge < WANT_EDGE_MM and not OPEN_SITE:
                continue
            if obs:
                c = seg_clearance(g, g, obs)
                if c is not None and c < NEED:
                    continue
            path, why = plan_route(start, g, obs)
            if path is None:
                continue
            arrived, traj, clear, tight = simulate(path, start_pose, g, obs, max_t=13.0)
            if not arrived or not on_mat(traj[-1]):
                continue
            # THE SIM'S CLEARANCE TEST MUST MATCH THE ROUTE'S.
            #
            # This was ROVER_HALF + 10 = 155 mm while plan_route demands NEED =
            # 170. So a trajectory could be accepted that passes 159 mm from an
            # obstacle cell - FOURTEEN millimetres of air beside a 290 mm body -
            # on a route whose own planner would have refused it. Probed
            # 2026-10-18: the closest "reachable" M3 goal (276,1736) passed on
            # exactly that laxity. One standard, the wider one.
            if clear is not None and clear < NEED:
                continue
            if tight is not None and tight < R_MIN - R_MIN_TOL:
                continue
            yaw = math.degrees(math.atan2(zy - g[1], zx - g[0]))
            score = tight if tight is not None else 1e9   # straighter = better
            if best is None or score > best[0]:
                best = (score, so, g, yaw, path, why)
        if best is not None:
            _, so2, g, yaw, path, why = best
            return (so2, g, yaw, path, why)
        so += 25.0
    return None


def round_corners(pts, radius, step=40.0):
    """Replace each interior vertex with a circular arc of `radius`, so the
    PLANNED path never demands more curvature than the chassis can command.

    WHY. A waypoint route has corners, and a corner is infinite curvature. The
    pursuit clamps at R_MIN and therefore CUTS the corner - it does not follow
    the path at all there. Measured 2026-10-18 on the M3 route:

        corner (621, 687): turn +40.2 deg -> needs 498 mm over the lookahead
        corner (647,1324): turn +45.4 deg -> needs 441 mm
        clamp R_MIN 780 mm  ->  worst deviation 184 mm off the planned line
        and that cut put the body 4 mm OUTSIDE the drivable box, so the run
        was refused for leaving the mat

    Clearance was checked on the cut track, so it stayed honest - but the plan
    was describing a path the rover was never going to drive. Rounding the
    corners in the PLAN means the path and the track agree, the deviation
    collapses, and the mat-edge margin stops being eaten by a cut nobody
    planned.

    The arc is shrunk if a segment is too short to host it, so this never
    reaches past the neighbouring vertices.
    """
    if len(pts) < 3 or radius <= 0.0:
        return list(pts)
    out = [tuple(pts[0])]
    for i in range(1, len(pts) - 1):
        p0, p1, p2 = pts[i - 1], pts[i], pts[i + 1]
        v1 = (p0[0] - p1[0], p0[1] - p1[1])
        v2 = (p2[0] - p1[0], p2[1] - p1[1])
        l1 = math.hypot(v1[0], v1[1])
        l2 = math.hypot(v2[0], v2[1])
        if l1 < 1.0 or l2 < 1.0:
            continue
        u1 = (v1[0] / l1, v1[1] / l1)
        u2 = (v2[0] / l2, v2[1] / l2)
        cosang = max(-1.0, min(1.0, u1[0] * u2[0] + u1[1] * u2[1]))
        ang = math.acos(cosang)                 # interior angle at the vertex
        if ang < math.radians(2.0) or ang > math.radians(178.0):
            continue                            # degenerate or already straight
        half = ang / 2.0
        t = radius / math.tan(half)             # tangent length wanted
        t = min(t, 0.45 * l1, 0.45 * l2)        # never eat a whole segment
        r_eff = t * math.tan(half)
        if r_eff < 1.0:
            continue
        a = (p1[0] + u1[0] * t, p1[1] + u1[1] * t)
        b = (p1[0] + u2[0] * t, p1[1] + u2[1] * t)
        bis = (u1[0] + u2[0], u1[1] + u2[1])
        bl = math.hypot(bis[0], bis[1])
        if bl < 1e-6:
            continue
        bis = (bis[0] / bl, bis[1] / bl)
        d = r_eff / math.sin(half)
        c = (p1[0] + bis[0] * d, p1[1] + bis[1] * d)
        a0 = math.atan2(a[1] - c[1], a[0] - c[0])
        a1 = math.atan2(b[1] - c[1], b[0] - c[0])
        da = (a1 - a0 + math.pi) % (2.0 * math.pi) - math.pi
        nseg = max(2, int(abs(da) * r_eff / max(step, 1.0)))
        out.append(a)
        for k in range(1, nseg):
            th = a0 + da * k / nseg
            out.append((c[0] + r_eff * math.cos(th),
                        c[1] + r_eff * math.sin(th)))
        out.append(b)
    out.append(tuple(pts[-1]))
    return out


def _route_ok(pts, obs):
    """Clearance and mat check on a candidate route, as a whole.

    THE FIRST LEG USES THE FILTERED SET, for the same reason plan_route's own
    gate does - and this function is where forgetting it undid the fix.

    Measured 2026-10-19, with the filter applied to plan_route's gate but NOT
    here:

        R offset 80:  c1=449  c2=180  c3=249  worst=180   PASSES
        plan_route:   None ("no clear lane either side")

    The lane cleared the gate, then _route_ok re-checked the whole polyline
    against the UNFILTERED obstacles, failed on a cell 98 mm from the rover,
    and the loop moved on to the next offset - every one of which died the same
    way. The planner reported "no clear lane either side" while a lane with
    180 mm of clearance was sitting right there.

    One obstacle cell beside the rover made M3 unreachable, and the refusal
    named the wrong cause. Two call sites, one rule: the leg LEAVING the rover
    is not judged by a point the rover already occupies.
    """
    if not pts:
        return False
    first = _obs_for_first_leg(pts[0], obs)
    for i in range(len(pts) - 1):
        c = seg_clearance(pts[i], pts[i + 1], first if i == 0 else obs)
        if c is not None and c < NEED:
            return False
    return all(on_mat(p) for p in pts)


_FIRSTLEG_SAID = False


def _obs_for_first_leg(start, obs):
    """Obstacles that matter for the leg LEAVING the rover.

    THE BUG THIS FIXES, measured 2026-10-19. plan_route refused every lane
    with "no clear lane either side", and the instrumented search showed why:

        side  off   w1              w2              c1    c2    c3
        R      160  (  411,  708)  (  444, 1336)    96   160   233
        R      320  (  571,  699)  (  603, 1327)    87   320   350
        R      480  (  731,  691)  (  763, 1319)    76   382   419

    c2 - the lane itself - passes easily at 160, 320, 382. But c1, the leg
    LEAVING the rover, reads 96, 87, 76 at every offset and never clears the
    170 mm floor. One obstacle cell sat at (325, 275) with the rover at
    (230, 297): NINETY-EIGHT MILLIMETRES AWAY. Something was beside the rover,
    so every candidate route began already inside the clearance floor and the
    planner could not plan anything at all, however open the mat was.

    An obstacle BESIDE the rover is not an obstacle ON the route. The rover is
    demonstrably not colliding with it - it is sitting there - so the leg that
    leaves must not be judged by a point the rover has already occupied.

    Rover 2 reached the same conclusion: its grid planner's clearance helper
    takes `skip_first_leg` for exactly this case
    (polyline_obstacle_clearance(pts, obstacles, skip_first_leg=False)).

    So the first leg ignores anything already within NEED of the start. It
    still honours every obstacle further along that leg, and c2 and c3 are
    unchanged - so a thing genuinely in the way still blocks the route.
    """
    out = []
    for o in obs:
        if math.hypot(o[0] - start[0], o[1] - start[1]) <= NEED:
            continue        # already beside the rover; it is not in the path
        out.append(o)
    return out


_HUG_ROUTE = [False]   # 2026-11-21: set while a head-on zone plans with HUG_HEADON


def _hug_via(start, goal, obs, obs_first):
    """ONE bend beside the obstacle that blocks start->goal (2026-11-21 "hug it"): -> (route, why) or (None, why)."""
    import numpy as _np
    O = _np.asarray(obs, dtype=float).reshape(-1, 2)
    if not len(O):
        return None, 'no obstacles'
    dx, dy = goal[0] - start[0], goal[1] - start[1]
    L = math.hypot(dx, dy)
    if L < 1.0:
        return None, 'start == goal'
    ux, uy = dx / L, dy / L
    t = (O[:, 0] - start[0]) * ux + (O[:, 1] - start[1]) * uy
    q = -(O[:, 0] - start[0]) * uy + (O[:, 1] - start[1]) * ux          # + = left of the line
    blk = (t > 0.0) & (t < L) & (_np.abs(q) < NEED)
    if not blk.any():
        return None, 'nothing blocks the line'
    # THE OBSTACLE ITSELF: the blocking points + every point touching them (single link, 70 mm) - not the walls or
    # other props further out along the same stretch of the line
    cl = blk.copy()
    for _ in range(20):
        d2 = ((O[:, None, :] - O[cl][None, :, :]) ** 2).sum(-1).min(1)
        new = (d2 < 70.0 * 70.0) & ~cl
        if not new.any():
            break
        cl |= new
    best = None
    for side in (1.0, -1.0):                               # left, right
        k = int(_np.argmax(q[cl] * side))                   # the obstacle's furthest point on this side
        edge = float((q[cl] * side)[k])
        tt = float(t[cl][k])                                # ...and where along the line it is
        for extra in range(int(_HUG_EXTRA_MIN[0]), 400, 20):
            off = max(0.0, edge) + NEED + extra
            v = (start[0] + ux * tt - uy * off * side, start[1] + uy * tt + ux * off * side)
            if not on_mat(v):
                break
            raw = [start, v, goal]
            for r in (R_MIN * ROUND_MARGIN, R_MIN):
                cand = round_corners(raw, r)
                if _route_ok(cand, obs):
                    ln = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(cand, cand[1:]))
                    if best is None or ln < best[0]:
                        best = (ln, cand, '%s HUG: one bend %.0f mm off the line (the obstacle edge + %.0f mm clearance '
                                          '+ %.0f), corners %.0f mm' % ('left' if side > 0 else 'right', off, NEED, extra, r))
                    break
            else:
                continue
            break
    if best is None:
        return None, 'no single bend clears'
    return best[1], best[2]


def plan_route(start, goal, obs):
    """Waypoints start->...->goal that clear everything: a direct line, else a
    single lateral lane around the obstacle (from m3_legs.plan_legs)."""
    obs_first = _obs_for_first_leg(start, obs)
    global _FIRSTLEG_SAID
    if len(obs_first) != len(obs) and not _FIRSTLEG_SAID:
        _FIRSTLEG_SAID = True
        print('  note: %d obstacle cell(s) are within %.0f mm of the rover and '
              'are ignored for the leg that leaves it - the rover is sitting '
              'there, so they are beside it rather than in the way'
              % (len(obs) - len(obs_first), NEED))
    direct = seg_clearance(start, goal, obs)
    if direct is None or direct >= NEED:
        return [start, goal], 'direct'
    if _HUG_ROUTE[0]:                                     # 2026-11-21: hug - one bend beside the obstacle first
        hr, hwhy = _hug_via(start, goal, obs, obs_first)
        if hr is not None:
            return hr, hwhy
    # (a straight line needs no rounding; anything with a via point does, and
    # the rounded version is what gets verified and driven - see below)
    for sign in (1.0, -1.0):
        off = PASS_STEP
        while off <= 900.0:
            dx, dy = goal[0] - start[0], goal[1] - start[1]
            L = math.hypot(dx, dy)
            if L < 1.0:
                return None, 'start == goal'
            ux, uy = dx / L, dy / L
            nx, ny = -uy * sign, ux * sign
            w1 = (start[0] + nx * off + ux * L * 0.30,
                  start[1] + ny * off + uy * L * 0.30)
            w2 = (start[0] + nx * off + ux * L * 0.75,
                  start[1] + ny * off + uy * L * 0.75)
            if on_mat(w1) and on_mat(w2):
                # The leg LEAVING the rover ignores anything already beside
                # it - see _obs_for_first_leg. c2 and c3 see everything.
                cs = [c for c in (seg_clearance(start, w1, obs_first),
                                  seg_clearance(w1, w2, obs),
                                  seg_clearance(w2, goal, obs))
                      if c is not None]
                if not cs or min(cs) >= NEED:
                    side = 'left' if sign > 0 else 'right'
                    # ROUND THE CORNERS AND VERIFY THE ROUNDED ROUTE. The raw
                    # waypoint route has two corners the chassis cannot hold,
                    # so the pursuit would clamp and cut them - 184 mm off the
                    # planned line, measured, which is what put the body 4 mm
                    # outside the drivable box. Rounding at R_MIN makes the
                    # plan and the track the same thing. The rounded route is
                    # re-checked for clearance and mat, and only taken if it
                    # still passes; otherwise the lane search carries on.
                    raw = [start, w1, w2, goal]
                    # ROUND WITH MARGIN WHERE IT FITS. Rounding at exactly
                    # R_MIN makes the path's tightest radius equal the command
                    # clamp, so the pursuit is at full lock just to follow the
                    # nominal line and has nothing left to correct cross-track
                    # with. A gentler arc leaves authority; it is tried first
                    # and only falls back when the room is not there.
                    for r in (R_MIN * ROUND_MARGIN, R_MIN):
                        cand = round_corners(raw, r)
                        if _route_ok(cand, obs):
                            return cand, ('%s lane %.0f mm, corners rounded '
                                          'to %.0f mm' % (side, off, r))
                    if _route_ok(raw, obs):
                        return raw, ('%s lane %.0f mm, UNROUNDED (no rounded '
                                     'route cleared)' % (side, off))
            off += PASS_STEP
    return None, 'no clear lane either side'


# ----- pure pursuit over a polyline -------------------------------------

def _closest(path, p):
    """(segment index, t in [0,1], foot point) of the closest point on the
    polyline to p."""
    bi, bt, bp, bd = 0, 0.0, path[0], None
    for i in range(len(path) - 1):
        ax, ay = path[i]
        bx, by = path[i + 1]
        dx, dy = bx - ax, by - ay
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 < 1e-9 else max(0.0, min(
            1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
        fx, fy = ax + t * dx, ay + t * dy
        d = math.hypot(p[0] - fx, p[1] - fy)
        if bd is None or d < bd:
            bi, bt, bp, bd = i, t, (fx, fy), d
    return bi, bt, bp


def _ahead(path, i, t, s):
    """Point a path-distance s ahead of (segment i, t). Clamps to the end."""
    cx, cy = (path[i][0] + t * (path[i + 1][0] - path[i][0]),
              path[i][1] + t * (path[i + 1][1] - path[i][1]))
    left = s
    j = i
    px, py = cx, cy
    while j < len(path) - 1:
        nx, ny = path[j + 1]
        seg = math.hypot(nx - px, ny - py)
        if seg >= left:
            k = left / seg if seg > 1e-9 else 1.0
            return (px + k * (nx - px), py + k * (ny - py))
        left -= seg
        px, py = nx, ny
        j += 1
    return path[-1]


def run_in_target(path, pose):
    """Heading to aim at before the fluid drive: the bearing to the pursuit's
    first look-ahead point along the path."""
    i, t, _ = _closest(path, (pose[0], pose[1]))
    tgt = _ahead(path, i, t, RUN_IN_LOOKAHEAD)
    return math.degrees(math.atan2(tgt[1] - pose[1], tgt[0] - pose[0]))


def pursuit_cmd(path, pose, goal):
    """One control step. pose=(x,y,yaw_deg). Returns (v_mps, omega_rps, dist_to_goal)."""
    x, y, yawd = pose
    dg = math.hypot(goal[0] - x, goal[1] - y)
    i, t, _ = _closest(path, (x, y))
    Ld = max(LOOK_MIN, min(LOOKAHEAD, dg))   # shrink near the goal -> tuck in, don't sail past
    tgt = _ahead(path, i, t, Ld)
    th = math.radians(yawd)
    dx, dy = tgt[0] - x, tgt[1] - y
    xb = math.cos(th) * dx + math.sin(th) * dy          # forward, mm
    yb = -math.sin(th) * dx + math.cos(th) * dy         # left, mm
    Ld2 = xb * xb + yb * yb
    kappa = 0.0 if Ld2 < 1.0 else (2.0 * yb) / Ld2      # 1/mm
    kmax = 1.0 / R_MIN
    kappa = max(-kmax, min(kmax, kappa))
    v = V_SLOW if dg < SLOW_AT else V_NOM
    if xb < 0.0:                       # target has slipped behind -> ease off
        v = V_SLOW
    v_mmps = v * 1000.0
    omega = v_mmps * kappa             # rad/s  (mm/s * 1/mm)
    return v, omega, dg


# ----- ROS node ----------------------------------------------------------

class Pursuit(Node):
    def __init__(self):
        super().__init__('m3_pursuit')
        self.ap = self.sc = None
        import collections as _col
        self._sc_buf = _col.deque(maxlen=150)       # 2026-12-02 WARM START: (t, scan, pose) - ~15 s at 10 Hz
        # /fpms/arena_pose, NOT /rover/arena_pose. The latter is
        # odom_node's encoder-integrated pose: carrying the rover
        # produces no encoder motion, so after a hand-move it still
        # reports the OLD position. Measured 2026-10-18 with the rover
        # placed in HOME by hand: /rover/arena_pose said (668,1834) -
        # in front of M1 - while the fused LiDAR pose said (215,374).
        # Planning or driving from that is a 1.5 m error at the start.
        # /fpms/arena_pose is the fusion output (LiDAR-absolute, mm,
        # same PoseStamped) and is what the Cortex map already reads.
        self.create_subscription(PoseStamped, '/fpms/arena_pose',
                                 self._ap, Q)
        # AND THE HEADING FROM THE BOARD, not from the fusion.
        #
        # /fpms/arena_pose is the right source for POSITION: it is
        # LiDAR-anchored, so it survives the rover being carried, which
        # /rover/arena_pose does not. But its YAW is an EKF estimate that LAGS
        # AND SETTLES, and a turn closing on a trailing heading does not stop
        # where it was told to.
        #
        # MEASURED 2026-10-18 with the rover STATIONARY for 9 s:
        #     board yaw   100.34 -> 100.32   steady to 0.01 deg
        #     odom  yaw   -30.0  -> -30.0    steady
        #     FUSED yaw   -27.0  -> -29.9    moving 0.32 deg/s, still settling
        #
        # With the fused yaw driving run_in_turn, a commanded -32 deg turn
        # delivered about -120 and the rover spun most of the way round. The
        # same lag swings the obstacle clusters across the map, because they
        # are projected from the rover's heading - the operator saw both.
        #
        # The two agree in STEADY STATE (-30.2 vs -30.0), so mixing is safe:
        # position where the fusion is strong, heading where the board is.
        # /rover/arena_pose's yaw is the board's own fused attitude - low
        # latency, no estimator between it and the gyro.
        self.yaw_src = None
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 self._yaw, Q)
        # /scan_fixed, NOT /scan. THE ROOT OF THE PHANTOM OBSTACLE CELLS.
        #
        # This survey was reading the RAW scan and maintaining its OWN,
        # LOOSER copy of the cleaning pipeline:
        #
        #     survey    /scan        504 bins (varies), floor 35 mm,
        #                            its own SELF_LO/SELF_HI angles
        #     localiser /scan_fixed  500 bins (constant), floor 170 mm,
        #                            self-returns already inf
        #
        # Two pipelines, two floors, two self-return rules, on one rover - so
        # the planner and the localiser were not looking at the same world.
        # That is how a cell appeared 98 mm from the rover centre, INSIDE its
        # own 145 mm footprint, and made M3 unreachable while the refusal
        # blamed the lane (2026-10-19). ~/scan-quality reported the scan clean
        # the whole time because it checks /scan_fixed - which the planner was
        # never reading.
        #
        # Rover 2's rule, from estimator._clean: the self-return filter "is
        # applied HERE and only here, so every guard downstream is looking at
        # the same set of returns."
        #
        # scan_fixer already applies the 170 mm floor, excludes the
        # self-return sector and publishes a constant 500 bins spanning
        # exactly 360.0 deg. The duplicate filtering below is now belt and
        # braces on data that is already clean, rather than the only defence.
        self.create_subscription(LaserScan, SCAN_TOPIC, self._sc, Q)     # 2026-11-21: /scan_merged = LiDAR + depth camera
        # the absolute-lock quality, and the watchdog's verdict - see the
        # SCORE_MIN note above for why the score is watched directly
        self.score = None
        self.score_t = 0.0
        self.pose_ok = None
        self.create_subscription(Float32, '/fpms/lidar_pose_score',
                                 self._score, Q)
        self.create_subscription(Bool, '/fpms/pose_ok', self._ok, Q)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pwm_pub = self.create_publisher(Int32MultiArray, '/fpms/motor_pwm', 10)   # FPMS turn
        self.volt, self.volt_t = None, 0.0          # 2026-11-16: the battery, for the turn's voltage-compensated duty
        self.create_subscription(Float32, '/voltage', self._on_volt, 10)
        self.spin_pub = self.create_publisher(Int32, '/fpms/spin', 10)   # the board's own spin
        self.pub_rel = self.create_publisher(String, '/fpms/home_rel', 10)
        # THE FAST STOP (2026-10-25 code review): Cortex's STOP publishes /fpms/stop
        # (Bool) on its own rosbridge socket - and nothing that drives listened.
        # Zero the wheels and end this process now; robot-power off follows.
        self.create_subscription(Bool, '/fpms/stop', self._fast_stop, 10)
        # The gyro is the turn's feedback: it measures RATE, so unlike the scan
        # matcher it does not go blind while every bearing is changing at once.
        # FUSED heading (odom_node = the board's fused attitude yaw): what the FPMS turn closes on.
        self.fyaw, self.fyaw_t, self.fyaw_hist = None, 0.0, []
        self.turn_t = 0.0          # last time the fused heading turned faster than 3 deg/s
        self.enc_hist = []         # (t, [M1..M4]) raw board-order encoders, for per-wheel speed
        self.create_subscription(Int32MultiArray, '/rover/encoders_raw', self._on_enc_raw, Q)
        self.create_subscription(Odometry, '/odom', self._on_fodom, Q)
        self.gz = 0.0           # rad/s, latest raw yaw rate
        self.gz_t = 0.0
        self.gyaw = 0.0         # 2026-12-04: the raw gyro INTEGRATED (deg, + = left) - the turns' heading with no /odom
        self.node_t0 = time.time()
        try:
            from sensor_msgs.msg import Imu as _Imu
            self.create_subscription(_Imu, GYRO_TOPIC, self._on_imu, 20)
        except Exception:
            pass
        self.ev = threading.Event()
        threading.Thread(target=self._spin, daemon=True).start()

    def _fast_stop(self, m):
        if not m.data:
            return
        try:
            for _ in range(5):
                self.pub.publish(Twist())
                try:                                     # audit I: turns drive the board spin and the raw duties too
                    self.spin_pub.publish(Int32(data=0))
                    self.pwm_pub.publish(Int32MultiArray(data=[0, 0, 0, 0]))
                except Exception:
                    pass
                time.sleep(0.02)
            print('\n  STOP on /fpms/stop - wheels zeroed, ending the drive', flush=True)
        finally:
            os._exit(3)

    def _score(self, m):
        self.score = float(m.data)
        self.score_t = time.time()

    def _ok(self, m):
        self.pose_ok = bool(m.data)

    def lock_bad(self, min_score=SCORE_MIN, need_fix=True):
        """Why the pose lock is not good enough to drive on, or None."""
        age_max = 3.0
        if time.time() - self.turn_t < LOCK_TURN_GRACE_S:
            age_max += LOCK_TURN_GRACE_S   # turning in place: the pose node is holding on odometry, by design
        if self.score is None or time.time() - self.score_t > age_max:
            return 'no lidar_pose_score (is fpms_pose_r1 running?)'
        if self.score < min_score:
            return ('lidar lock %.2f, below %.2f' % (self.score, min_score))
        if need_fix and self.pose_ok is False:
            return 'fpms_pose_r1 says pose_ok false (no accepted fix for 3 s)'
        return None

    def _spin(self):
        while not self.ev.is_set() and rclpy.ok():
            try:
                rclpy.spin_once(self, timeout_sec=0.05)
            except Exception:
                break

    def _yaw(self, m):
        # kept only as a diagnostic: this is odom's heading, NOT a reference.
        self.yaw_src = yaw_of(m.pose.orientation)
        # ...and its POSITION for SHORT MOVES only (mm, 20 Hz, no scan lag): it
        # drifts over a run, but over a 50 mm close-in move it is exact, where
        # the fused pose trails ~0.3 s (M3 #21: asked 52 mm, lurched 212)
        self.op = (m.pose.position.x, m.pose.position.y)
        self.op_t = time.time()

    def _ap(self, m):
        # BOTH position and heading from the fused pose.
        #
        # This briefly took the HEADING from /rover/arena_pose instead, to dodge
        # a fused yaw that was free-running. That workaround became the bigger
        # hazard once the fusion was fixed, because odom re-zeroes POSITION to
        # HOME on every service restart while its HEADING carries over from
        # wherever the rover happened to be. Measured 2026-10-18 with the rover
        # back in the HOME box:
        #
        #     FUSED  (244,278)   84.0 deg   lidar-anchored, correct
        #     LIDAR  (246,269)   89.2 deg   absolute, correct
        #     ODOM   (221,317) -155.5 deg   position right, heading 240 deg out
        #
        # A run on that would have turned on a 240 deg error. The fused yaw is
        # now LiDAR-referenced and bounded (yaw_std 1.2 deg, agreeing with the
        # LiDAR to ~0.2 deg on a stationary rover), so it is both absolute and
        # trustworthy - which odom's heading is not, unless the stack happened
        # to be restarted with the rover exactly on HOME.
        self.ap = (m.pose.position.x, m.pose.position.y,
                   yaw_of(m.pose.orientation))

    def _sc(self, m):
        self.sc = m
        self._sc_buf.append((time.time(), m, self.ap))

    def wait(self, t=10.0):
        t0 = time.time()
        while time.time() - t0 < t:
            if self.ap is not None and self.sc is not None:
                return True
            time.sleep(0.05)
        return False

    def _buffered_frames(self, seconds):
        """2026-12-02 WARM START (roadmap step 1). The warm mission process has been subscribed for minutes, so the
        start survey's `seconds` of sweeps already exist: replay them on the live survey's own ~50 ms sampling grid
        (same sweep count, same solidity maths) instead of standing still another `seconds`. ONLY the warm start's FIRST
        survey, ONLY when the rover stood still the whole window (<= 15 mm / 1 deg) and the newest scan is < 0.4 s old.
        Anything else returns None = the live survey, exactly as before."""
        if not _WARM.get('buffered'):
            return None
        _WARM['buffered'] = False                        # one start survey; every later survey is live
        t_ask = time.time()
        # the start checks just before this hold the GIL and the spin thread lags (12-02: newest scan 0.47-0.49 s old on
        # 2 of 3 warm dry runs) - give it up to 0.6 s to deliver a fresh sweep before falling back to a live survey
        while time.time() - t_ask < 0.6 and (not self._sc_buf or time.time() - self._sc_buf[-1][0] > 0.25):
            time.sleep(0.02)
        buf = list(self._sc_buf)
        now, q = time.time(), self.ap
        why = ('no buffered scans' if not buf else 'no pose' if q is None
               else 'newest scan %.2f s old' % (now - buf[-1][0]) if now - buf[-1][0] > 0.4
               else 'only %.1f s of scans buffered' % (now - buf[0][0]) if buf[0][0] > now - seconds else None)
        if why:
            print('  WARM START: survey live (%s)' % why, flush=True)
            return None
        for t, _s, p in buf:
            if t >= now - seconds - 0.2 and (p is None or math.hypot(p[0] - q[0], p[1] - q[1]) > 15.0
                                             or abs(wrap(p[2] - q[2])) > 1.0):
                print('  WARM START: the rover moved in the last %.1f s - surveying live' % seconds, flush=True)
                return None
        frames, k, tt = [], 0, now - seconds
        while tt <= now:
            while k + 1 < len(buf) and buf[k + 1][0] <= tt:
                k += 1
            if buf[k][0] <= tt:
                frames.append((buf[k][1], buf[k][2]))
            tt += 0.0525                                 # the live loop: 50 ms sleep + ~2.5 ms of work per sweep
        print('  WARM START: survey = the last %.1f s of scans, taken standing still (%d sweeps) - no wait'
              % (seconds, len(frames)), flush=True)
        return frames

    def obstacles(self, seconds=OBS_SECONDS, frac=OBS_FRAC, min_n=0):
        """Solid cells on the mat, with the SOLIDITY RAISED for stability.

        Measured 2026-10-18: three surveys of the same stationary arena from
        the same pose returned 31, 23 and 21 cells, and that was enough to
        flip the M3 verdict between "reachable at 315 mm" and "no goal is
        reachable". The decision cannot depend on which scan you happened to
        get.

        A per-cell dump of the real object showed its cells at 480-490% of
        sweeps (several returns per sweep) while the flickering ones sat at
        21-85%. So the real structure is far above any sane threshold and the
        instability lives entirely in the marginal cells - raising the
        solidity floor from 18% to 30% drops those without touching the
        object. The window is also lengthened for more independent samples.
        self.obs_detail keeps the distribution so a caller can show it.
        """
        import collections
        acc = collections.Counter()
        cell_pts = collections.defaultdict(list)   # cell -> the points in it
        n = 0
        t0 = time.time()
        _fr = self._buffered_frames(seconds)            # 2026-12-02 WARM START: None = survey live, as before
        _fi = 0
        # min_n (FAST HOME): a short live survey keeps sampling until it has min_n sweeps (capped at OBS_SECONDS)
        while (_fi < len(_fr)) if _fr is not None else (time.time() - t0 < seconds
                                                        or (n < min_n and time.time() - t0 < OBS_SECONDS)):
            if _fr is not None:
                sc, p = _fr[_fi]
                _fi += 1
            else:
                sc, p = self.sc, self.ap
            if sc is not None and p is not None:
                n += 1
                for k, r in enumerate(sc.ranges):
                    mm = r * 1000.0
                    if not (math.isfinite(r) and mm > 35.0
                            and r < sc.range_max):
                        continue
                    a = (sc.angle_min + k * sc.angle_increment
                         + math.radians(LASER_YAW))
                    if mm < SELF_MAX_MM and SELF_LO <= wrap(math.degrees(a)) <= SELF_HI:
                        continue
                    th = math.radians(p[2]) + a
                    xx = p[0] + mm * math.cos(th)
                    yy = p[1] + mm * math.sin(th)
                    if ((math.hypot(xx - HOME_XY[0], yy - HOME_XY[1]) <= SITE_RANGE + 1000.0) if OPEN_SITE
                            else (0.0 <= xx <= MAT_W and 0.0 <= yy <= MAT_H)):
                        ck = (int(xx // CELL) * CELL, int(yy // CELL) * CELL)
                        acc[ck] += 1
                        cell_pts[ck].append((xx, yy))
            if _fr is None:
                time.sleep(0.05)
        if n < 8:
            self.obs_detail = []
            return None, n
        thr = max(2, int(frac * n))
        # REAL EDGES, NOT CELL CENTRES - 2026-10-22, the run that met the box.
        # The survey returned each solid 50 mm cell as its CENTRE, so a box
        # whose real edge was x=322 read as ending at x=275 when its edge
        # cell (300-350, hit on only part of its width) fell under the
        # solidity floor: the planner reported 192 mm of clearance for a
        # route that put the body 4 mm over the box. Two changes:
        #  1. a weakly-hit cell TOUCHING a solid one is the same object's edge
        #     (OBS_EDGE_FRAC), not flicker, so it is kept;
        #  2. each kept cell is returned as the extreme points actually seen
        #     in it, so clearance is measured to where the object really is.
        solid = {k for k, c in acc.items() if c >= thr}
        weak = max(2, int(OBS_EDGE_FRAC * n))
        kept = set(solid)
        for (cx, cy) in solid:
            for dx in (-CELL, 0.0, CELL):
                for dy in (-CELL, 0.0, CELL):
                    nb = (cx + dx, cy + dy)
                    if nb not in kept and acc.get(nb, 0) >= weak:
                        kept.add(nb)
        keep = []
        for ck in kept:
            ps = cell_pts[ck]
            for f in (lambda q: q[0], lambda q: q[1]):
                lo, hi = min(ps, key=f), max(ps, key=f)
                for q in (lo, hi):
                    if q not in keep:
                        keep.append(q)
        self.obs_cells = (len(solid), len(kept) - len(solid))
        self.obs_detail = sorted(
            ((c / float(n)) for (cx, cy), c in acc.items() if c >= thr),
            reverse=True)
        return (keep, n)

    def _on_imu(self, m):
        t, gz = time.time(), float(m.angular_velocity.z)
        if 0.0 < t - self.gz_t <= 0.5:          # trapezoid, only across a fresh gap (a stale gyro adds nothing)
            self.gyaw += math.degrees(0.5 * (gz + self.gz) * (t - self.gz_t)) / GYRO_OVERREAD
        self.gz = gz
        self.gz_t = t

    def _on_fodom(self, m):
        q = m.pose.pose.orientation
        y = math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))
        t = time.time()
        self.fyaw, self.fyaw_t = y, t
        self.fyaw_hist = [h for h in self.fyaw_hist if t - h[0] <= 0.6] + [(t, y)]
        r = self.fused_rate()
        if r is not None and abs(r) > 3.0:
            self.turn_t = t

    def _on_enc_raw(self, m):
        t = time.time()
        if len(m.data) == 4:
            self.enc_hist = [h for h in self.enc_hist if t - h[0] <= 0.8] + [(t, list(m.data))]

    def _on_volt(self, msg):
        self.volt, self.volt_t = float(msg.data), time.time()

    def wheel_speeds(self):
        """Board-order SIGNED wheel speeds (counts/s) over ~0.3 s, or None if the encoders are stale."""
        h = list(self.enc_hist)
        if len(h) < 2 or time.time() - h[-1][0] > 0.5:
            return None
        old = next((p for p in h if h[-1][0] - p[0] <= 0.3), h[0])
        if old is h[-1]:
            old = h[-2]
        dt = h[-1][0] - old[0]
        return [(h[-1][1][k] - old[1][k]) / dt for k in range(4)] if dt > 0.05 else None

    def fused_yaw(self):
        """The board's fused heading (deg), or None if /odom is stale."""
        return None if self.fyaw is None or time.time() - self.fyaw_t > 0.5 else self.fyaw

    def fused_rate(self):
        """Yaw rate (deg/s, + = left) from the fused heading over FUSED_RATE_WINDOW_S, or None."""
        h = list(self.fyaw_hist)
        if len(h) < 2 or time.time() - h[-1][0] > 0.5:
            return None
        old = next((p for p in h if h[-1][0] - p[0] <= FUSED_RATE_WINDOW_S), h[0])
        if old is h[-1]:
            old = h[-2]
        dt = h[-1][0] - old[0]
        return wrap(h[-1][1] - old[1]) / dt if dt > 0.02 else None

    def gyro_heading(self):
        """The raw gyro integrated (deg, + = left), or None if the gyro is stale. No absolute zero: only DIFFERENCES
        mean anything. The turns' measure when /odom (odom_node) is gone (2026-12-04)."""
        dt = time.time() - self.gz_t
        if dt > 0.5:
            return None
        # the gyro is 10 Hz: carry the last rate forward between samples (at 90 deg/s a sample is 9 deg of lag)
        return self.gyaw + math.degrees(self.gz) * min(dt, 0.12) / GYRO_OVERREAD

    def gyro_dps(self):
        """Yaw rate in deg/s. GYRO_OVERREAD is 1.00 - the gyro reads true."""
        if time.time() - self.gz_t > 0.5:
            return None                     # stale: do not integrate a guess
        return math.degrees(self.gz) / GYRO_OVERREAD

    def survey_stability(self, seconds=3.0, frac=0.30):
        """Is the obstacle set STABLE, or is the scene moving?

        MEASURED 2026-10-19: the scan itself is steady - 500 constant bins,
        usable returns spread 3.3%, zero bad ranges, "TRUSTWORTHY" per
        ~/scan-quality. But the SURVEY output read 16, then 21, 22 and 43
        solid cells across one evening, and each count produced a different
        verdict about whether M3 was reachable.

        Those are two different things and conflating them cost hours. A steady
        scanner looking at a CHANGING SCENE reports honestly; it is the
        planner acting on one sample that flips. Rover 2's scan_quality makes
        the same point - "this samples N whole scans and reports the SPREAD
        rather than trusting any single one" - and this extends it from scan
        content to the derived obstacle set.

        It surveys three times in a row and compares the cell SETS. A box gives
        the same cells every window. A person walking past does not.

        Returns (stable, detail) where detail names what moved. The caller can
        then refuse "the scene is moving" DISTINCTLY from "there is a box
        here" - which matters at a venue, because a judge walking past the mat
        must not change the route.
        """
        wins = []
        for _ in range(3):
            cells, nsc = self.obstacles(seconds=seconds / 3.0, frac=frac)
            wins.append(set() if not cells else set((round(c[0]), round(c[1]))
                                                    for c in cells))
        if not any(wins):
            return True, 'nothing seen in any window'
        common = set.intersection(*wins) if all(wins) else set()
        union = set.union(*wins)
        if not union:
            return True, 'nothing seen'
        churn = len(union - common)
        pct = 100.0 * churn / len(union)
        detail = ('%d cells seen in all 3 windows, %d in only some (%.0f%% churn)'
                  % (len(common), churn, pct))
        return (pct <= 25.0), detail

    def stop(self):
        # FPMS turn duties to zero FIRST (a PWM turn may be running), then the speed controller to zero
        zp = Int32MultiArray(data=[0, 0, 0, 0])
        for _ in range(4):
            self.spin_pub.publish(Int32(data=0))
            self.pwm_pub.publish(zp)
            time.sleep(0.02)
        z = Twist()
        for _ in range(8):
            self.pub.publish(z)
            time.sleep(0.03)

    def back_off(self, dist_mm):
        """Reverse STRAIGHT dist_mm along the current heading, slowly, closed on
        the pose; stops early for anything in the body's corridor just behind
        the tail. Returns the distance actually backed."""
        x0, y0 = self.ap[0], self.ap[1]
        t0 = time.time()
        run, last = 0, None
        moved = 0.0
        while time.time() - t0 < dist_mm / (BACKOFF_V * 1000.0) + 3.0:
            moved = math.hypot(self.ap[0] - x0, self.ap[1] - y0)
            if moved >= dist_mm:
                break
            sc = self.sc
            if sc is not None and sc.header.stamp != last:
                last = sc.header.stamp
                hits = 0
                for k, r in enumerate(sc.ranges):
                    if not (math.isfinite(r) and 0.0 < r < sc.range_max):
                        continue
                    a = sc.angle_min + k * sc.angle_increment + math.radians(LASER_YAW)
                    f, l = r * 1000.0 * math.cos(a), r * 1000.0 * math.sin(a)
                    if -(BODY_BACK + 150.0) <= f <= -BODY_BACK and abs(l) < sf.GUARD_HALF:
                        hits += 1
                run = run + 1 if hits >= sf.GUARD_PTS else 0
                if run >= sf.GUARD_SCANS:
                    print('    back-off STOP: something within 150 mm behind the tail')
                    break
            tw = Twist()
            tw.linear.x = -BACKOFF_V
            self.pub.publish(tw)
            time.sleep(CMD_DT)
        self.stop()
        time.sleep(TURN_SETTLE_S)
        return math.hypot(self.ap[0] - x0, self.ap[1] - y0)

    def turn_to(self, heading_deg):
        """In-place turn to an absolute heading (the run-in turn, aimed at a
        point 600 mm away along that heading)."""
        x, y = self.ap[0], self.ap[1]
        h = math.radians(heading_deg)
        return self.run_in_turn([(x, y), (x + 600.0 * math.cos(h), y + 600.0 * math.sin(h))])

    def run_in_turn(self, path):
        """STATIONARY turn to aim at the path's run-in heading, then stop.
        set_car_motion(0,0,w) via a pure-angular Twist; closed on the live
        arena-pose yaw. Returns (target_deg, residual_deg)."""
        want = run_in_target(path, self.ap)
        lead = turn_lead_deg()
        start_h = self.ap[2]
        err0 = wrap(want - start_h)
        print('  turn: %+.1f deg to heading %.0f - EQUAL POWER on all four motors (duty %d, soft start %d, tolerance %.1f)'
              % (err0, want, ST_PWM_DUTY, ST_PWM_START, ST_TOL_DEG))
        t_g = time.time()                           # 2026-11-16: the gyro is ~7.7 Hz; a fresh node's first sample lands
        while self.gyro_dps() is None and self.fused_yaw() is None and time.time() - t_g < 3.0:   # ~1.6 s in (RUN
            time.sleep(0.05)                                                                       # HOME's first turn)
        if self.gyro_dps() is None:
            # 2026-12-04 (never refuse): the turn closes on the fused heading (/odom) - the raw gyro only cross-checks a
            # mirrored heading. Without it a mirrored heading stops as WRONG WAY (safe). The turn refuses only when
            # NOTHING measures it (no /odom either, below) - never on the pose: the 16-second runaway of 2026-10-19.
            print('  turn: NO GYRO on %s - turning on the fused heading (/odom) alone' % GYRO_TOPIC, flush=True)
        if abs(err0) <= max(RUN_IN_TOL, lead):
            print('  turn: already within %.1f deg, nothing to do'
                  % max(RUN_IN_TOL, lead))
            return want, err0

        direction = 1.0 if err0 > 0 else -1.0
        # SIGNED target: positive means we must gain heading, negative lose it.
        target = err0 - math.copysign(lead, err0)
        turned = 0.0            # SIGNED degrees accumulated, same sense as err0
        ft = FpmsTurn(direction)   # FPMS turn: ONE duty for all four motors, kick + dither
        stall_t0 = None          # STALL DETECTION (2026-11-03)
        _eh = list(self.enc_hist)
        e0 = list(_eh[-1][1]) if _eh else None     # the four wheel counts at the start (STATIONARY HOLD)
        drift, drift_max = None, 0.0
        # 2026-12-04 (operator: "make sure it NEVER refuses again" + "build the raw gyro fallback too"): odom_node
        # segfaulted at boot, /odom was silent all day and every M1 refused right here. The launch now RESPAWNS it (data
        # back ~4-7 s): wait for it only while it can still be coming back (FUSED_WAIT_S after its last sample, or after
        # this node started - a long-dead /odom costs no wait), then close the turn on the RAW GYRO (/imu/data_raw from
        # the driver, independent of odom_node). The LiDAR re-aim below corrects what the raw gyro misses.
        dl = max(self.fyaw_t, self.node_t0) + FUSED_WAIT_S
        if self.fused_yaw() is None and time.time() < dl:
            print('  turn: no fused heading on /odom - waiting up to %.1f s for odom_node (it restarts itself)'
                  % (dl - time.time()), flush=True)
            while self.fused_yaw() is None and time.time() < dl:
                time.sleep(0.05)
        y0 = self.fused_yaw()      # the turn is measured on the board's FUSED heading
        if y0 is not None:
            meas = lambda: (None if self.fused_yaw() is None else wrap(self.fused_yaw() - y0))
        else:
            g0 = self.gyro_heading()
            if g0 is None:
                print('  turn: NO FUSED HEADING on /odom AND NO GYRO on %s - nothing can measure the turn, refusing'
                      % GYRO_TOPIC, flush=True)
                self.stop()
                return want, err0
            print('  turn: NO FUSED HEADING on /odom (odom_node down) - turning on the RAW GYRO instead (never refuse)',
                  flush=True)
            meas = lambda: (None if self.gyro_heading() is None else wrap(self.gyro_heading() - g0))
        # ROVER 2's STRONGTURN (2026-11-15): bursts on the fused heading, no board PID, no drift hold, no lead
        st = StrongTurnR1(self, meas, log=print)
        ok_t, turned, why_t = st.by(err0, "turn")
        print('  turn: %s (%s)' % ("within %.1f" % ST_TOL_DEG if ok_t else "NOT within %.1f" % ST_TOL_DEG, why_t))
        # SETTLE, then let the LiDAR audit what the gyro claimed.
        time.sleep(TURN_SETTLE_S)
        h = self.ap[2]
        resid = wrap(want - h)
        by_pose_signed = wrap(h - start_h)
        print('  turn: gyro integrated %+.1f deg, settled pose moved %+.1f deg '
              '(%.0f%% agreement, same sign: %s)'
              % (turned, by_pose_signed,
                 100.0 * abs(by_pose_signed) / abs(turned) if abs(turned) > 0.5 else 0.0,
                 'yes' if turned * by_pose_signed > 0 else 'NO - SIGN MISMATCH'))
        print('  turn: wanted %.0f, facing %.1f, residual %+.1f deg'
              % (want, h, resid))
        # The coast is what the pose gained AFTER the command stopped; learn it
        # only from a turn big enough to have reached a steady rate.
        if abs(err0) >= 10.0 and abs(turned) > 1.0:
            over = abs(by_pose_signed) - abs(turned)
            if over > 0.0:
                save_turn_lead(over)
                print('  turn: pose exceeded the gyro by %.2f deg - stored as '
                      'the lead' % over)
        return want, resid


def _pt_seg_dist(p, a, b):
    """Distance from point p to segment a-b (mm)."""
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    if L2 < 1e-9:
        return math.hypot(p[0] - ax, p[1] - ay)
    tt = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
    fx, fy = ax + tt * dx, ay + tt * dy
    return math.hypot(p[0] - fx, p[1] - fy)


def simulate(path, start_pose, goal, obs, max_t=None):
    """Forward-integrate the pursuit controller (unicycle). Returns
    (arrived, trajectory, min_clearance_mm, tightest_radius_mm). max_t caps the
    sim horizon - the goal search passes a short cap so FAILING candidates abort
    early instead of burning the full 60 s.

    The sim starts AFTER the stationary run-in turn, because the real run does
    that turn first (residual measured 0.3 deg). Until 2026-10-22 it started
    from the pre-turn heading, which was harmless when the run-in was ~5 deg.
    It is now 35-41 deg: from HOME at hdg 90 the sim just coped with starting
    35 deg off, and with the rover placed at hdg 95.6 it could not, so every
    M3 route was refused although the drive itself would have been the same."""
    x, y, yawd = start_pose
    yawd = run_in_target(path, start_pose)
    obs = _obs_past_start(start_pose, yawd, obs)    # BOOTH 2026-11-20: a wall behind the start is not in the way
    traj = [(x, y)]
    t = 0.0
    limit = max_t if max_t is not None else SIM_T_MAX
    while t < limit:
        v, omega, dg = pursuit_cmd(path, (x, y, yawd), goal)
        if dg < ARRIVE:
            return True, traj, _traj_clear(traj, obs), sf.tightest_radius(traj)
        v_mmps = v * 1000.0
        # Integrate this control cycle in FINE sub-steps (v, omega held). Coarse
        # ~9 mm steps at cruise speed chord the tight final arc and drift off the
        # true curve, so a fast approach wrongly misses a close goal. Sub-stepping
        # makes the trajectory speed-independent - curvature is, so reachability
        # must be too. Also catches arrival mid-cycle.
        NSUB = 6
        sub = CMD_DT / NSUB
        arrived_seg = False
        for _ in range(NSUB):
            px, py = x, y
            th = math.radians(yawd)
            x += v_mmps * math.cos(th) * sub
            y += v_mmps * math.sin(th) * sub
            yawd = (yawd + math.degrees(omega * sub) + 180.0) % 360.0 - 180.0
            if _pt_seg_dist(goal, (px, py), (x, y)) < ARRIVE:
                arrived_seg = True
                break
        traj.append((x, y))
        if arrived_seg:
            return True, traj, _traj_clear(traj, obs), sf.tightest_radius(traj)
        if not on_mat((x, y)):
            return False, traj, _traj_clear(traj, obs), sf.tightest_radius(traj)
        t += CMD_DT
    return False, traj, _traj_clear(traj, obs), sf.tightest_radius(traj)


# THE BODY IS A RECTANGLE, AND MOST OF IT TRAILS THE SCANNER - 2026-10-22.
# The pose is the scanner, and the scanner sits near the FRONT (operator:
# ~80 mm to the front edge, ~250 mm to the back). Clearance was a 145 mm
# circle round the scanner, so on the left curve after the box the trailing
# body cut inside, unseen, and the 20:32 run met the box with its LEFT side
# ~1 s after it began curving back. The two good runs held the lane ~180 mm
# longer by luck of the route shape.
BODY_FRONT = 110.0     # scanner centre -> front edge, mm (NEW CHASSIS 2026-11-03, operator; was 80)
BODY_BACK = 140.0      # scanner centre -> back edge, mm (NEW CHASSIS 2026-11-03, operator; was 250)


def _obs_past_start(start_pose, h0_deg, obs):
    """BOOTH 2026-11-20 (the WRO test booth: a wall ~230 mm behind the scanner on HOME, ~89 mm behind the body). Leave
    out of the sim's clearance every point BEHIND the body's rear face at the start - along h0, the heading the sim drives
    off on after the run-in turn - and within BODY_BACK + NEED of the start. A forward drive only moves away from them;
    the run-in turn's sweep is checked separately (step_before_turn). Points ahead or beside the rover still count."""
    if not obs:
        return obs
    c, s_ = math.cos(math.radians(h0_deg)), math.sin(math.radians(h0_deg))
    reach = BODY_BACK + NEED
    out = []
    for o in obs:
        dx, dy = o[0] - start_pose[0], o[1] - start_pose[1]
        if dx * c + dy * s_ < -BODY_BACK and math.hypot(dx, dy) <= reach:
            continue
        out.append(o)
    return out


def _traj_clear(traj, obs):
    """Body clearance along the trajectory - 2026-11-21: numpy, identical to _traj_clear_slow (was 1.7 s per call)."""
    if not obs:
        return None
    import numpy as _np
    T = _np.asarray([(q[0], q[1]) for q in traj], dtype=float).reshape(-1, 2)
    n = len(T)
    if n == 0:
        return None
    O = _np.asarray(obs, dtype=float).reshape(-1, 2)
    i = _np.arange(n)
    H = T[_np.minimum(i + 1, n - 1)] - T[_np.maximum(i - 1, 0)]
    ok = ~((H[:, 0] == 0.0) & (H[:, 1] == 0.0))
    if not ok.any():
        return None
    T, H = T[ok], H[ok]
    h = _np.arctan2(H[:, 1], H[:, 0])
    c, s_ = _np.cos(h)[:, None], _np.sin(h)[:, None]
    W = sf.ROVER_HALF
    worst = None
    for k0 in range(0, len(T), 64):                    # 64 steps at a time: ~64 x N floats in memory
        dx = O[None, :, 0] - T[k0:k0 + 64, 0][:, None]
        dy = O[None, :, 1] - T[k0:k0 + 64, 1][:, None]
        cc, ss = c[k0:k0 + 64], s_[k0:k0 + 64]
        f = dx * cc + dy * ss
        lat = -dx * ss + dy * cc
        ex = _np.maximum(_np.maximum(-BODY_BACK - f, 0.0), f - BODY_FRONT)
        ey = _np.maximum(_np.abs(lat) - W, 0.0)
        m = float((W + _np.hypot(ex, ey)).min())
        worst = m if worst is None or m < worst else worst
    return worst


def _traj_clear_slow(traj, obs):
    """Clearance of the WHOLE BODY along the trajectory.

    Returned as body half-width + the smallest air between the body rectangle
    and any obstacle point, so every existing `clear < NEED` test still reads
    'air < OBS_AIR'. Heading at each step is taken from the neighbouring
    trajectory points (the sim only ever drives forward)."""
    if not obs:
        return None
    worst = None
    W = sf.ROVER_HALF
    n = len(traj)
    for i, (x, y) in enumerate(traj):
        a, b = traj[max(i - 1, 0)], traj[min(i + 1, n - 1)]
        hx, hy = b[0] - a[0], b[1] - a[1]
        if hx == 0.0 and hy == 0.0:
            continue
        h = math.atan2(hy, hx)
        c, s_ = math.cos(h), math.sin(h)
        for (ox, oy) in obs:
            dx, dy = ox - x, oy - y
            f = dx * c + dy * s_
            lat = -dx * s_ + dy * c
            ex = max(-BODY_BACK - f, 0.0, f - BODY_FRONT)
            ey = max(abs(lat) - W, 0.0)
            d = W + math.hypot(ex, ey)
            if worst is None or d < worst:
                worst = d
    return worst


def plan_xy_route(zone):
    """Route from the Nav2 Smac planner on the keepout mask (plan_xy.py).
    Returns (path_points, goal_xy, goal_yaw_deg, why). path/goal in arena mm."""
    import subprocess
    try:
        r = subprocess.run(['python3', os.path.expanduser('~/plan_xy.py'), zone],
                           capture_output=True, text=True, timeout=240)
    except Exception as e:
        return None, None, None, 'plan_xy.py failed to run: %s' % e
    d = None
    for ln in reversed((r.stdout or '').splitlines()):
        s = ln.strip()
        if s.startswith('{'):
            try:
                d = json.loads(s); break
            except Exception:
                pass
    if not d:
        return None, None, None, 'planner produced no JSON'
    if not d.get('ok'):
        return None, None, None, d.get('why', 'planner returned not-ok')
    pts = [(p[0], p[1]) for p in d.get('path', [])]
    if len(pts) < 2:
        return None, None, None, 'planner path has < 2 points'
    g = d['goal_arena']
    return pts, (g[0], g[1]), g[2], 'ok'


class _Tee:
    """Copy everything printed to ~/m3_last_run.log as well as to stdout.

    Why: Cortex runs this over ssh and shows only the FINAL line, so on M3 run 1
    (2026-10-21) the actual reason it stopped - "STOP - lidar lock ... for 10
    cycles" - was never seen, and finding it took a whole replay of the run.
    Only --go runs are logged, so a dry run never overwrites the record of the
    last real drive."""
    def __init__(self, stream, path):
        self.stream = stream
        hdr = '# m3_pursuit %s  %s\n' % (' '.join(sys.argv[1:]), time.strftime('%F %T'))
        try:
            self.f = open(path, 'w', buffering=1)
            self.f.write(hdr)
        except Exception:
            self.f = None              # logging must never stop a drive
        # per-zone archive: the HOME return no longer clobbers the outbound leg (so a run can be read back after it)
        self.f2 = None
        try:
            zone = (sys.argv[1] if len(sys.argv) > 1 else 'run').replace('/', '_')
            self.f2 = open(os.path.expanduser('~/m3_last_%s.log' % zone), 'w', buffering=1)
            self.f2.write(hdr)
        except Exception:
            self.f2 = None

    def write(self, s):
        self.stream.write(s)
        for f in (self.f, self.f2):
            if f:
                try:
                    f.write(s)
                except Exception:
                    pass

    def flush(self):
        self.stream.flush()
        for f in (self.f, self.f2):
            if f:
                try:
                    f.flush()
                except Exception:
                    pass


STOP_PTS_MM = 700.0   # LIVE AVOID keeps the corridor returns this far ahead at a guard stop


def _guard_points(sc, p, yaw_deg, reach):
    """The corridor returns as (arena x, arena y, fwd, left) in mm."""
    h = math.radians(p[2] + (yaw_deg - LASER_YAW))
    pts = []
    for k, r in enumerate(sc.ranges):
        if not (math.isfinite(r) and 0.0 < r < sc.range_max):
            continue
        a = sc.angle_min + k * sc.angle_increment + math.radians(yaw_deg)
        f, l = r * 1000.0 * math.cos(a), r * 1000.0 * math.sin(a)
        if 0.0 < f <= reach and abs(l) < sf.GUARD_HALF:
            pts.append((p[0] + f * math.cos(h) - l * math.sin(h),
                        p[1] + f * math.sin(h) + l * math.cos(h), f, l))
    return pts


# DOCK ON THE MARKER (2026-10-23, operator: "fix the M3 position so it reaches
# M3"). All ten M3 proof checks stopped on the front guard with the nose ~200 mm
# from M3 (operator, by eye) - the guard stops for ANYTHING within GUARD_MM of
# the scanner, the target included - while the coordinates said 420 mm to go:
# M3's coordinate and the pinned goal were set in the 10-22 map's frame, which
# already ran ~95 mm short in this corner (see ZONE_MAT_SLACK), and the 10-23
# room map moved it again. So the last stretch is MEASURED, not coordinated:
# when the guard trips on returns near the marker's coordinate, the rover keeps
# following the route at DOCK_V and stops when the scan shows the marker
# DOCK_STOP_MM from the scanner. /scan_fixed drops every return under 170 mm
# (range_min 0.17), so: stop at 200 on ONE scan (~14 mm per scan at 0.14 m/s
# cannot skip 200 -> 170 unseen), stop at once if something seen under
# DOCK_SEEN_MM vanishes (it went under the floor), and a pose-distance backstop
# that leaves the nose >= 50 mm off even with the ~40 mm pose lag and no scan.
DOCK_ZONES = ('M3', 'WATER', 'M1')   # WATER: a station standing at the point is docked on; M1 (2026-11-04): its fern is seen at scan height
DOCK_NEAR_MM = 350.0     # the returns' centroid must be this close to the marker's coordinate
DOCK_V = 0.20            # 2026-11-28 operator "dock faster": 0.14 -> 0.20 (V_MIN_CURVE; slower stalls)
DOCK_STOP_MM = 230.0     # scanner -> marker face when it stops (nose 120, coasts in ~15-45)
TREE_DOCK_EXTRA_MM = 100.0  # 2026-11-27 operator "M1 100mm too close": the M1 tree sits BELOW the LiDAR plane, so the dock
                            # cluster is the pot/cup - stop this much further so the spray clears the foliage (278 -> ~378)
                         # NEW CHASSIS 2026-11-03: +30 = the nose is 110 ahead of the scanner, was 80
DOCK_SEEN_MM = 260.0     # seen this close, then gone = under the 170 mm floor: stop (+30, new nose)
DOCK_BACKSTOP_MM = 200.0  # pose travel cap = (range when docking began) - this (+30, new nose)


TARGET_DROP_MM = 300.0  # M3's own returns sit up to ~290 mm from its coordinate (carpet 10-23/24)


def _drop_target(pts, zone, zxy):
    """THE TARGET IS NOT AN OBSTACLE. For a docking marker, RAW returns within
    TARGET_DROP_MM of its coordinate are the marker itself; the dock makes the
    last stretch on its real face. M3 #16 (2026-10-24): with the box moved, M3
    was in view from HOME - "pinned goal sits 9 mm from an obstacle", refused.
    Raw, before add_hidden_depth, and 300 not 350: stage2_eval put the body
    0-6 mm from a box ~390 mm from M3 otherwise; this keeps 134/139."""
    if zone not in DOCK_ZONES:
        return pts
    return [q for q in pts if math.hypot(q[0] - zxy[0], q[1] - zxy[1]) > TARGET_DROP_MM]


class Dock:
    """The front guard's final approach onto the marker itself."""

    def __init__(self, zone_xy):
        self.xy = zone_xy
        self.on = False
        self.start = self.r0 = self.last_near = None

    def near_marker(self, pts):
        if not pts:
            return False, None
        cx = sum(q[0] for q in pts) / len(pts)
        cy = sum(q[1] for q in pts) / len(pts)
        d = math.hypot(cx - self.xy[0], cy - self.xy[1])
        return d <= DOCK_NEAR_MM, d

    def begin(self, p, near):
        self.on, self.start, self.r0, self.last_near = True, (p[0], p[1]), near, near

    def scan(self, nh_full, near_full, nh_stop, near_stop):
        """One distinct scan while docking -> None (keep going) or why it stops."""
        if nh_stop >= sf.GUARD_PTS:
            return ('%.0f mm ahead of the scanner = %.0f mm from the nose'
                    % (near_stop, near_stop - BODY_FRONT))
        if nh_full < sf.GUARD_PTS and self.last_near is not None and self.last_near <= DOCK_SEEN_MM:
            return ('it was %.0f mm ahead and is gone from the scan - under the %d mm floor'
                    % (self.last_near, 170))
        if nh_full >= sf.GUARD_PTS:
            self.last_near = near_full
        return None

    def travelled_out(self, p):
        moved = math.hypot(p[0] - self.start[0], p[1] - self.start[1])
        if moved >= self.r0 - DOCK_BACKSTOP_MM:
            return 'distance backstop: %.0f mm driven since docking began at %.0f mm' % (moved, self.r0)
        return None


def _log_guard_hits(sc, p, yaw_deg, reach):
    """WHAT stopped it, on the carpet: the corridor returns in arena mm.
    (M3 proof checks 1-3 stopped 430 mm short on something nobody placed.)"""
    try:
        pts = _guard_points(sc, p, yaw_deg, reach)
        if pts:
            xs, ys = [q[0] for q in pts], [q[1] for q in pts]
            print('    guard saw %d returns: %.0f..%.0f mm ahead, %+.0f..%+.0f mm left;'
                  ' on the carpet x %.0f..%.0f, y %.0f..%.0f'
                  % (len(pts), min(q[2] for q in pts), max(q[2] for q in pts),
                     min(q[3] for q in pts), max(q[3] for q in pts), min(xs), max(xs), min(ys), max(ys)))
            print('    guard returns (x, y): %s' % ' '.join('(%.0f,%.0f)' % q[:2] for q in pts[:40]))
            _guard_memory_add([(q[0], q[1]) for q in pts[:40]])
    except Exception as e:
        print('    (guard hits not logged: %s)' % e)


# GUARD MEMORY (2026-12-02 #60 + #62): the live guard stopped twice on the red maple's LEAF TIPS at (293-310, 863-877),
# 60-100 mm further out than any standing survey saw the maple. Every guard stop's returns are remembered for
# GUARD_MEMORY_H hours, and the M1 straight line keeps GUARD_MEMORY_AIR from them (it learns where things really are).
GUARD_MEMORY_FILE = os.path.expanduser('~/.fpms_guard_memory.json')
GUARD_MEMORY_H = 168.0            # a week: the booth stays put; a moved object only swings the line (still to the tree)
GUARD_MEMORY_AIR = 40.0           # body air from a remembered stop point: guard 10 (130 - 120) + 30 margin


def _guard_memory(max_h=None):
    """The remembered guard-stop points younger than max_h hours -> list of (x, y)."""
    try:
        with open(GUARD_MEMORY_FILE) as f:
            mem = json.load(f)
        lim = time.time() - 3600.0 * (GUARD_MEMORY_H if max_h is None else max_h)
        return [(float(q[0]), float(q[1])) for e in mem.get('stops', []) if e.get('t', 0) >= lim for q in e.get('pts', [])]
    except Exception:                               # noqa: BLE001 - no file = nothing remembered
        return []


def _guard_memory_add(pts):
    try:
        try:
            with open(GUARD_MEMORY_FILE) as f:
                mem = json.load(f)
        except Exception:                           # noqa: BLE001
            mem = {}
        lim = time.time() - 3600.0 * GUARD_MEMORY_H
        st = [e for e in mem.get('stops', []) if e.get('t', 0) >= lim][-19:]
        st.append({'t': time.time(), 'when': time.strftime('%Y-%m-%d %H:%M:%S'),
                   'pts': [[round(x, 1), round(y, 1)] for x, y in pts]})
        tmp = GUARD_MEMORY_FILE + '.tmp'
        with open(tmp, 'w') as f:
            json.dump({'stops': st}, f)
        os.replace(tmp, GUARD_MEMORY_FILE)
    except Exception as e:                          # noqa: BLE001
        print('    (guard stop not remembered: %s)' % e)


PASS_ARRIVE_MM = 150.0   # a reverse drive that has backed past its goal this close has arrived


# EDGE CURVE (2026-12-02, operator after M1 #57: "just go forward, and slight curve if it needs it"). #57 stopped for a
# thin object 225 mm ahead, 114-129 mm LEFT of the axis - the corridor's edge (half-width 130) - that the HOME survey
# never kept; the old stop -> back off -> wide detour swung it toward M3, docked short and HOME ended 52 mm off.
# Now (M1 outbound only): when EVERY corridor return of a scan is on ONE side, >= EDGE_LAT_MM off the axis and
# >= EDGE_MIN_FWD_MM ahead, and is not the marker, the rover curves slightly AWAY (EDGE_W, at V_MIN_CURVE) instead of
# stopping, and keeps curving until those points (kept in arena mm, read at the live pose) sit EDGE_AIR_MM outside the
# body's side. Then, until they are all behind the tail, pursuit may turn back toward them only as hard as keeps the
# body EDGE_KEEP_AIR_MM off them along the arc it is about to drive (EDGE_ARC_S ahead, re-checked every tick) - so the
# route's own corner is still taken, but the front corner never sweeps into the object.
# Anything in the middle, closer than EDGE_MIN_FWD_MM, or EDGE_MAX_S of edge = the guard STOPS as before.
EDGE_LAT_MM = 115.0        # first sighting closer than EDGE_FAR_FWD_MM: every return this far off the axis (offline: an
                           # object at 85-104 mm first seen ~300 mm out TOUCHED or passed within 15 mm - those still STOP)
EDGE_LAT_FAR_MM = 95.0     # first sighting >= EDGE_FAR_FWD_MM out: ~330 mm of travel to curve in, so a more central edge
EDGE_FAR_FWD_MM = 360.0    # object still clears (from R1's 12-02 15:00 spot #57's object reads 105..121 seen 440 out)
EDGE_LAT_HOLD_MM = 85.0    # once curving away from it: more of the object comes into view and its inner edge reads closer
EDGE_REACH_MM = 450.0      # edge objects are looked for this far ahead (the STOP guard still uses GUARD_MM): the curve
                           # starts earlier, sees the whole object, and stays gentle
EDGE_MIN_FWD_MM = 160.0     # 50 mm off the nose (BODY_FRONT 110)
EDGE_W = 0.5                # rad/s away from it, on top of pursuit (heading swings ~15 deg)
EDGE_AIR_MM = 50.0          # curve until the object is this far outside the body's side (ROVER_HALF 120)
EDGE_KEEP_AIR_MM = 30.0     # then turning back toward it must keep this much air along the arc
EDGE_ARC_S = 1.2            # s of the commanded arc checked
EDGE_CYCLE_S = 0.25         # each edge scan keeps the curve on at least this long (scans are 10 Hz)
EDGE_MAX_S = 2.5            # still at the edge after this long = it is not clearing: stop as before
EDGE_PTS_MAX = 120          # points of the object remembered (all sightings) for the turn-back check


def _edge_far_side(sc, p, side, reach=600.0, band=320.0):
    """Arena points of the live scan on the side the edge curve turns TOWARD (opposite `side`), beside or ahead of the
    body: the curve must not swap one close object for another (offline: #57's route curving left from a right-edge
    object passed the planner's left obstacle at 9 mm)."""
    if sc is None:
        return []
    h = math.radians(p[2])
    out = []
    for k, r in enumerate(sc.ranges):
        if not (math.isfinite(r) and 0.0 < r < sc.range_max):
            continue
        a = sc.angle_min + k * sc.angle_increment + math.radians(LASER_YAW)
        f, l = r * 1000.0 * math.cos(a), r * 1000.0 * math.sin(a)
        if -BODY_BACK < f <= reach and 0.0 < -side * l < band:
            out.append((p[0] + f * math.cos(h) - l * math.sin(h), p[1] + f * math.sin(h) + l * math.cos(h)))
    return out


def _edge_arc_air(p, v, w, pts, secs=EDGE_ARC_S, steps=12):
    """Least air (mm) between the body rectangle and `pts` (arena mm) along the arc (v m/s, w rad/s) from the scanner
    pose p over `secs`; -1 = overlapping."""
    x, y, h = p[0], p[1], math.radians(p[2])
    best, dt = 1e9, secs / steps
    for _ in range(steps + 1):
        ch, shh = math.cos(h), math.sin(h)
        for ox, oy in pts:
            dx, dy = ox - x, oy - y
            f, l = dx * ch + dy * shh, -dx * shh + dy * ch
            ddx, ddy = max(-BODY_BACK - f, 0.0, f - BODY_FRONT), max(abs(l) - sf.ROVER_HALF, 0.0)
            best = min(best, math.hypot(ddx, ddy) if (ddx or ddy) else -1.0)
        x, y, h = x + v * 1000.0 * dt * ch, y + v * 1000.0 * dt * shh, h + w * dt
    return best


def drive_path(n, path, goal, lock_min=SCORE_MIN, need_fix=True, start_min=None,
               reverse=False, record=None, dock=None, look_at=None, home=None, edge_curve=False):
    """Pure pursuit along `path` to `goal` with every live guard; the drive
    THE VERSION (M3-THE-VERSION, 83aac4b) did inline in main(), unchanged.
    Returns 'arrived', 'refused', 'timeout' or 'stop: <why>'."""
    print('\n  --- driving (pure pursuit) ---')
    best_d = None
    bad_since = None          # when the lock went bad, or None while good
    edge = {'t0': None, 'last': 0.0, 'until': 0.0, 'cap': 0.0, 'side': 0.0, 'n': 0, 'pts': []}   # EDGE CURVE state
    yr_i = 0.0                # yaw-rate loop integrator
    relief_until, relief_n, unwedge_n = 0.0, 0, 0   # 2026-11-13 stall relief / unwedge
    scurve = SCurveRamp()                         # 2026-11-13 S-curve ramp of the commands (starts from standstill)
    om_sign = 0                                   # 2026-11-13 the sign of the last real curve (integrator reset at an S)
    floor_n = 0
    yr_n = yr_got = 0.0       # running totals for the end-of-run report
    guard_stamp, guard_run = None, 0   # live front guard, see sf.GUARD_MM
    trail = []                # (t, x, y, hdg) for the course, COURSE_WIN_S
    slip = 0.0                # measured course - nose, deg
    slip_n = slip_abs = slip_peak = 0.0
    dk = Dock(dock) if (dock is not None and not reverse) else None
    _dstop = DOCK_STOP_MM + (TREE_DOCK_EXTRA_MM if (dk is not None and _tree_homing(dk.xy)) else 0.0)   # M1 tree: stop further
    # LIVE HOMING (2026-11-04): in the last LIVE_HOME_START_MM, re-aim the goal at the marker's face middle every cycle
    home_on, home_goal, home_log_t = False, None, 0.0
    home_bearing, home_range = None, None          # 2026-11-28 pose-free LIVE homing: smoothed maple bearing+range from the nose
    if home is not None and not reverse:
        n.home_lock = None
    if home is not None and not reverse:
        _cam_objs_listen(n)
    # CAMERA LOOK (2026-11-04): armed only when the drive STARTS further out than look_at's radius
    look_armed = (look_at is not None and not reverse
                  and math.hypot(n.ap[0] - look_at[0][0], n.ap[1] - look_at[0][1]) > look_at[1])
    smin = lock_min if start_min is None else start_min
    # a recent ACCEPTED fix is demanded only by the strict start (at HOME).
    # Away from HOME the score sits under MIN_SCORE, no fix is accepted, and
    # demanding one refused every retrace HOME from M3 (00:07, 2026-10-23).
    sfix = need_fix if start_min is None else (start_min >= SCORE_MIN)
    bad0 = n.lock_bad(smin, sfix)
    t_wait = time.time()
    while bad0 and time.time() - t_wait < START_WAIT_S:
        # the score flickers; one low reading at HOME must not cancel a run
        # (22:26 started at 0.526 against the strict 0.45)
        time.sleep(0.1)
        bad0 = n.lock_bad(smin, sfix)
    if bad0:
        print('  REFUSING to drive: %s' % bad0)
        print('  (the pose has no trustworthy absolute anchor - fix the'
              ' localiser before running)')
        return 'refused'
    print('    pose lock at start: score %.3f, pose_ok %s'
          % (n.score, n.pose_ok))
    outcome = 'timeout'
    t0 = time.time()
    t_rel = 0.0
    stall_since = None        # STALL DETECTION (2026-11-03)
    prog_ref = None           # NO PROGRESS (2026-11-04): (t, x, y) of the last 40 mm of real movement
    while time.time() - t0 < SIM_T_MAX + 10.0:
        p = n.ap
        _hg = _RETURN_HOME_GUARD[0]
        if _hg is not None and math.hypot(p[0] - _hg[0], p[1] - _hg[1]) > _hg[2] + _hg[3]:
            n.stop()
            print('    STOP: %.0f mm from HOME (grew past %.0f + %.0f) - this reverse is driving AWAY from HOME'
                  % (math.hypot(p[0] - _hg[0], p[1] - _hg[1]), _hg[2], _hg[3]), flush=True)
            return 'stop: driving away from HOME'
        now = time.time()
        if now - t_rel >= 1.0:
            t_rel = now
            report_home(n, p)
        # REVERSE: the pursuit drives a virtual rover facing the other way
        # (heading + 180) forward along the path, and the real one backs up
        # with the same turn rate - the rotation is the same physical turn.
        hv = wrap(p[2] + 180.0) if reverse else p[2]
        if record is not None:
            record.append((p[0], p[1], p[2]))
        if look_armed and math.hypot(p[0] - look_at[0][0], p[1] - look_at[0][1]) <= look_at[1]:
            print("    LOOK - %.0f mm from the marker's coordinate at (%.0f, %.0f): stopping ~1 s for the camera"
                  % (math.hypot(p[0] - look_at[0][0], p[1] - look_at[0][1]), p[0], p[1]))
            outcome = 'look'
            break
        trail.append((now, p[0], p[1], hv))
        while len(trail) > 1 and now - trail[0][0] > COURSE_WIN_S:
            trail.pop(0)
        _, xo, yo, ho = trail[0]
        if math.hypot(p[0] - xo, p[1] - yo) >= COURSE_MIN_MM:
            course = math.degrees(math.atan2(p[1] - yo, p[0] - xo))
            h_mid = ho + wrap(hv - ho) / 2.0
            s_new = max(-SLIP_MAX, min(SLIP_MAX, wrap(course - h_mid)))
            slip += SLIP_EMA * (s_new - slip)
            slip_n += 1
            slip_abs += abs(slip)
            slip_peak = max(slip_peak, abs(slip))
        if home is not None and not reverse:
            _stand = TREE_STANDOFF_MM if _tree_homing(home) else LIVE_HOME_STANDOFF_MM   # M1 tree stops closer than the maple
            dhm = math.hypot(p[0] - home[0], p[1] - home[1])
            if not home_on and dhm <= LIVE_HOME_START_MM:
                home_on, best_d = True, None
                print('    LIVE HOMING on at (%.0f, %.0f), %.0f mm from the marker: LiDAR + camera steer onto the box'
                      % (p[0], p[1], dhm))
            elif not home_on and dhm <= LIVE_HOME_EARLY_MM and not _tree_homing(home):
                # CURVE EARLIER (2026-11-05 #47): take over as soon as the straight line to the box is clear
                tg0 = _home_target(n, home, p, settle=True)
                if tg0 is not None:
                    ux0, uy0 = tg0[0] - p[0], tg0[1] - p[1]
                    L0 = math.hypot(ux0, uy0) or 1.0
                    g0 = (tg0[0] - _stand * ux0 / L0, tg0[1] - _stand * uy0 / L0)
                    obs0 = [q for q in _scan_arena_pts(n, p, L0 + 200.0) if math.hypot(q[0] - tg0[0], q[1] - tg0[1]) > 220.0]
                    clr0 = seg_clearance((p[0], p[1]), g0, obs0)
                    if clr0 is None or clr0 >= sf.ROVER_HALF + LIVE_HOME_EARLY_AIR_MM:
                        home_on, best_d = True, None
                        print('    LIVE HOMING on EARLY at (%.0f, %.0f), %.0f mm from the marker: the line to the box clears '
                              'everything by %s mm' % (p[0], p[1], dhm, 'all' if clr0 is None else '%.0f' % clr0))
            if home_on:
                tg = _home_target(n, home, p)
                if tg is not None:
                    if dk is not None:
                        dk.xy = (tg[0], tg[1])            # the dock accepts the LOCKED box, not the stored point
                    # POSE-FREE LIVE STEERING (2026-11-28 operator "live steering, not a preplanned curve; turn on the
                    # camera + IMU, pose-free"): tg[4]=bearing and tg[5]=range are RELATIVE to the nose. Only tg[0],tg[1]
                    # used the pose, and the ~130 mm SLAM jumps lurched that goal -> 80-89 deg overturn. Smooth the bearing
                    # + range (camera centroid jitters), then put the goal (range - standoff) ahead at that bearing from
                    # the CURRENT pose, recomputed every cycle so a pose jump moves the rover and the goal TOGETHER. The
                    # pursuit's omega then depends only on the bearing (hv cancels out) = a pose-free LIVE turn onto it.
                    if home_bearing is None:
                        home_bearing, home_range = tg[4], tg[5]
                    else:
                        home_bearing += HOME_BEARING_EMA * wrap(tg[4] - home_bearing)
                        home_range += HOME_RANGE_EMA * (tg[5] - home_range)
                    reach = max(0.0, home_range - _stand)
                    bdir = math.radians(hv + home_bearing)
                    goal = _clamp_mat(p[0] + reach * math.cos(bdir), p[1] + reach * math.sin(bdir))
                    path = [(p[0], p[1]), goal]
                    best_d = None                          # the goal rides `reach` ahead every cycle; don't false-trip the overshoot guard
                    if now - home_log_t >= 1.0:
                        home_log_t = now
                        print('    HOMING (%s): maple %+.1f deg, %.0f mm (pose-free bearing) -> goal %.0f mm ahead on the bearing'
                              % (tg[2], home_bearing, home_range, reach))
        _sl = 0.0 if (home_on and HOME_NOSE_STEER) else slip    # homing: steer on the nose (the camera's frame)
        v, omega, dg = pursuit_cmd(path, (p[0], p[1], hv + _sl), goal)
        _lk = getattr(n, 'home_lock', None)
        if home_on and v > LIVE_HOME_V and (_lk is None or math.hypot(_lk[0] - p[0], _lk[1] - p[1]) <= LIVE_HOME_SLOW_MM):
            omega *= LIVE_HOME_V / v                       # same curve, slower ("go slow")
            v = LIVE_HOME_V
        if reverse:
            v = min(v, REVERSE_V)
        if dk is not None and dk.on:
            v = min(v, DOCK_V)
            why = dk.travelled_out(p)
            if why:
                print('    DOCKED - %s, at (%.0f, %.0f)' % (why, p[0], p[1]))
                outcome = 'docked'
                break
        if dg < ARRIVE:
            print('    arrived: %.0f mm from goal' % dg)
            outcome = 'arrived'
            break
        if reverse and dg < PASS_ARRIVE_MM and len(path) > 1:
            # BACKING UP PAST IT: tail-first it can miss the goal sideways and
            # back on until the mat edge stops it (offline, after a detour). Past
            # the goal and this close is arrived - finish_home squares it up.
            a_, b_ = path[-2], path[-1]
            if (p[0] - b_[0]) * (b_[0] - a_[0]) + (p[1] - b_[1]) * (b_[1] - a_[1]) > 0.0:
                print('    arrived: backed past the goal, %.0f mm from it' % dg)
                outcome = 'arrived'
                break
        # SAFETY (uses the pursuit's close-corner on_mat margin): stop if the
        # body leaves the mat, or if it starts moving away from the goal.
        homing_lock = home_on and getattr(n, 'home_lock', None) is not None   # M3 #44: steering on the SENSED box
        if not reverse and not homing_lock and not on_mat((p[0], p[1])):
            # (2026-11-04 M3 #40: a REVERSE replay retraces where the rover has just physically been - the arena mat
            # limits carry the reset's placement error and stopped it "off the mat" while it was on the carpet)
            print('    STOP - off the mat at (%.0f, %.0f)' % (p[0], p[1]))
            outcome = 'stop: off the mat'
            break
        # THE POSE-LOCK GATE. Steering on a lost absolute lock is how a
        # rover drives accurately onto the wrong place; see SCORE_MIN.
        bad = n.lock_bad(lock_min, need_fix)
        if bad:
            if bad_since is None:
                bad_since = time.time()
                print('    lock warning: %s' % bad)
            if time.time() - bad_since >= SCORE_BAD_S:
                print('    STOP - %s for %.1f s at (%.0f, %.0f)'
                      % (bad, time.time() - bad_since, p[0], p[1]))
                outcome = 'stop: lock'
                break
        else:
            if bad_since is not None:
                print('    lock recovered after %.1f s'
                      % (time.time() - bad_since))
            bad_since = None
        # LIVE FRONT GUARD: the plan trusts one survey; this trusts the
        # scan in hand. Counted per distinct scan, not per control tick.
        sc = n.sc
        if sc is not None:
            st = (sc.header.stamp.sec, sc.header.stamp.nanosec)
            if st != guard_stamp:
                guard_stamp = st
                if reverse:
                    # the REAR guard: the tail leads, 250 mm behind the scanner;
                    # near the goal it looks only as far as the rover still goes
                    reach = min(REAR_REACH, BODY_BACK + max(0.0, dg - ARRIVE) + 60.0)
                    nh, near = sf.corridor_hits(sc.ranges, sc.angle_min,
                                                sc.angle_increment, sc.range_max,
                                                LASER_YAW + 180.0, reach=reach)
                else:
                    # the FRONT guard: near the goal it too looks only as far as the rover still goes
                    # (M1 #16 2026-11-04 stopped 50 mm short on the plant BEHIND M1, 269 mm ahead, off the
                    # carpet - no spray); a docking zone keeps the full view, its dock needs it
                    reach_f = sf.GUARD_MM if dk is not None else \
                        min(sf.GUARD_MM, BODY_FRONT + max(0.0, dg - ARRIVE) + FRONT_SPARE_MM)
                    nh, near = sf.corridor_hits(sc.ranges, sc.angle_min,
                                                sc.angle_increment,
                                                sc.range_max, LASER_YAW, reach=reach_f)
                if dk is not None and dk.on:
                    nd, nr = sf.corridor_hits(sc.ranges, sc.angle_min, sc.angle_increment,
                                              sc.range_max, LASER_YAW, reach=_dstop)
                    why = dk.scan(nh, near, nd, nr)
                    if why:
                        print('    DOCKED - %s, at (%.0f, %.0f), %.0f mm from goal'
                              % (why, p[0], p[1], dg))
                        _log_guard_hits(sc, p, LASER_YAW, sf.GUARD_MM)
                        outcome = 'docked'
                        break
                    guard_run = 0
                else:
                    guard_run = guard_run + 1 if nh >= sf.GUARD_PTS else 0
                _gp = _guard_points(sc, p, LASER_YAW, max(reach_f, EDGE_REACH_MM)) \
                    if (edge_curve and not reverse and not (dk is not None and dk.on)) else []
                if len(_gp) >= sf.GUARD_PTS:
                    _ls = [q[3] for q in _gp]
                    _side = (1.0 if all(l_ > 0 for l_ in _ls) else -1.0 if all(l_ < 0 for l_ in _ls) else 0.0) if _ls else 0.0
                    _mk = bool(dk is not None and _gp and dk.near_marker(_gp)[0])
                    _tn = time.time()
                    if edge['t0'] is not None and _tn - edge['last'] > 1.0:
                        edge['t0'] = None                     # a new object: a new edge episode
                    _lat_need = EDGE_LAT_HOLD_MM if (edge['t0'] is not None and _side == edge['side']) else \
                        (EDGE_LAT_FAR_MM if min(q[2] for q in _gp) >= EDGE_FAR_FWD_MM else EDGE_LAT_MM)
                    if edge['side'] and _side and _side != edge['side']:
                        _side = 0.0                           # objects on BOTH sides: no slalom - the guard decides
                    if _side and (edge.get('blocked') or (
                            _edge_arc_air(p, V_MIN_CURVE, omega - _side * EDGE_W * 0.6, _edge_far_side(sc, p, _side))
                            < EDGE_KEEP_AIR_MM)):
                        if not edge.get('no_room_said'):
                            edge['no_room_said'] = True
                            print('    EDGE: no room to curve away (something on the other side) - the guard decides',
                                  flush=True)
                        _side = 0.0
                    if (_side and not _mk and min(abs(l_) for l_ in _ls) >= _lat_need
                            and min(q[2] for q in _gp) >= EDGE_MIN_FWD_MM
                            and (edge['t0'] is None or _tn - edge['t0'] < EDGE_MAX_S)):
                        if edge['t0'] is None:
                            edge['t0'] = _tn
                            edge['cap'] = _tn + EDGE_MAX_S + 1.0
                            edge['n'] += 1
                            print('    EDGE CURVE %d: %d returns %.0f mm ahead, %.0f..%.0f mm %s of the axis at (%.0f, %.0f)'
                                  ' - curving slightly %s, not stopping'
                                  % (edge['n'], len(_gp), min(q[2] for q in _gp), min(abs(l_) for l_ in _ls),
                                     max(abs(l_) for l_ in _ls), 'LEFT' if _side > 0 else 'RIGHT', p[0], p[1],
                                     'RIGHT' if _side > 0 else 'LEFT'), flush=True)
                        _keep = edge['pts'] if edge['side'] == _side else []    # every point seen of it, not the last scan's
                        edge.update(side=_side, last=_tn, until=_tn + EDGE_CYCLE_S,
                                    pts=(_keep + [(q[0], q[1]) for q in _gp])[-EDGE_PTS_MAX:])
                        guard_run = 0
                if guard_run >= sf.GUARD_SCANS and not reverse:
                    # LIVE AVOID: what stopped it, while still in view - it coasts
                    # ~50 mm on and a close face drops under the 170 mm floor
                    n.stop_pts = [(q[0], q[1]) for q in _guard_points(sc, p, LASER_YAW, STOP_PTS_MM)]
                if guard_run >= sf.GUARD_SCANS and dk is not None and near <= _dstop:
                    # stopped ON the marker already: that is docked (offline, a
                    # route that ignores M3 drove at it from 150-195 mm until it touched)
                    ok_m, dm = dk.near_marker(_guard_points(sc, p, LASER_YAW, sf.GUARD_MM))
                    if ok_m:
                        print('    DOCKED - the marker is %.0f mm ahead of the scanner (%.0f mm from the nose),'
                              ' %.0f mm from its coordinate, at (%.0f, %.0f)'
                              % (near, near - BODY_FRONT, dm, p[0], p[1]))
                        _log_guard_hits(sc, p, LASER_YAW, sf.GUARD_MM)
                        outcome = 'docked'
                        break
                if guard_run >= sf.GUARD_SCANS and dk is not None and near > _dstop:
                    ok_m, dm = dk.near_marker(_guard_points(sc, p, LASER_YAW, sf.GUARD_MM))
                    if ok_m:
                        dk.begin(p, near)
                        guard_run = 0
                        print('    DOCKING - %d returns %.0f mm ahead, %.0f mm from the marker\'s'
                              ' coordinate: following the route in at %.2f m/s to %.0f mm'
                              ' from the scanner' % (nh, near, dm, DOCK_V, _dstop))
                        _log_guard_hits(sc, p, LASER_YAW, sf.GUARD_MM)
                if guard_run >= sf.GUARD_SCANS:
                    print('    STOP - obstacle %.0f mm %s the scanner'
                          ' (%d returns in the body corridor) at (%.0f,'
                          ' %.0f), %.0f mm from goal'
                          % (near, 'behind' if reverse else 'ahead of', nh, p[0], p[1], dg))
                    _log_guard_hits(sc, p, LASER_YAW + (180.0 if reverse else 0.0),
                                    reach if reverse else sf.GUARD_MM)
                    outcome = 'stop: front guard'
                    break
        if best_d is None or dg < best_d:
            best_d = dg
        elif dg > best_d + 140.0:
            print('    STOP - moving away from the goal (%.0f vs best %.0f)'
                  % (dg, best_d))
            outcome = 'stop: moving away'
            break
        if edge_curve and not reverse and edge['side']:
            _tn, _s, _hr = time.time(), edge['side'], math.radians(p[2])
            _fl = [((ox - p[0]) * math.cos(_hr) + (oy - p[1]) * math.sin(_hr),
                    _s * (-(ox - p[0]) * math.sin(_hr) + (oy - p[1]) * math.cos(_hr))) for ox, oy in edge['pts']]
            _ah = [sl for f_, sl in _fl if f_ > BODY_FRONT - 20.0]
            if _tn < edge['until'] or (_ah and min(_ah) < sf.ROVER_HALF + EDGE_AIR_MM and _tn < edge['cap']):
                v = min(v, V_MIN_CURVE)
                _fs = _edge_far_side(n.sc, p, _s)          # curve away only as hard as keeps the OTHER side clear too
                _w0 = omega
                for _k in (1.0, 0.6, 0.3, 0.0):
                    omega = _w0 - _s * EDGE_W * _k
                    if not _fs or _edge_arc_air(p, v, omega, _fs) >= EDGE_KEEP_AIR_MM:
                        break
                if _k == 0.0 and _edge_arc_air(p, v, _w0, edge['pts']) < EDGE_KEEP_AIR_MM:
                    # NO ROOM after all (the other side closed in): no squeezing past it - STOP as the guard did before
                    # (offline: carrying on passed it at 15 mm). LIVE AVOID gets its points, as for a guard stop.
                    edge['blocked'] = True
                    n.stop_pts = list(edge['pts'])
                    print('    EDGE CURVE %d: NO ROOM to curve away (the other side closed in) at (%.0f, %.0f) - STOP, as the '
                          'guard would' % (edge['n'], p[0], p[1]), flush=True)
                    outcome = 'stop: front guard'
                    break
                if _k < 1.0 and not edge.get('far_said'):
                    edge['far_said'] = True
                    print('    EDGE CURVE %d: something on the other side too - curving at %.0f%% only' % (edge['n'], _k * 100),
                          flush=True)
            elif any(f_ > -BODY_BACK - 30.0 for f_, _sl in _fl):
                if _s * omega > 0.0:                      # pursuit turns back toward it: only as hard as stays clear
                    _w0 = omega
                    for _k in (1.0, 0.6, 0.3, 0.0):
                        omega = _w0 * _k
                        if _edge_arc_air(p, v, omega, edge['pts']) >= EDGE_KEEP_AIR_MM:
                            break
            else:
                edge['side'] = 0.0
                edge['pts'] = []
                print('    EDGE CURVE %d: passed it, at (%.0f, %.0f) hdg %.0f - plain pursuit again'
                      % (edge['n'], p[0], p[1], p[2]), flush=True)
        tw = Twist()
        tw.linear.x = float(-v if reverse else v)
        # SPEED FOLLOWS THE CURVE. v = R * W_ROLL_MAX, so a tighter arc is
        # driven slower rather than clamped away. Straights keep V_NOM.
        if abs(omega) > 1e-6:
            r_cmd = abs(v * 1000.0 / omega)        # mm the command implies
            v_ok = max(V_MIN_CURVE,
                       min(v, r_cmd / 1000.0 * W_ROLL_MAX))
            if v_ok < v - 1e-6:
                v = v_ok
                tw.linear.x = float(-v if reverse else v)
        # omega is the yaw rate pursuit WANTS; make the rover achieve it.
        yr_slip = YR_SLIP_REV if reverse else YR_SLIP_ZONE.get(_YR_ZONE[0], YR_SLIP)     # the new wheels grip forward; reverse unchanged
        w_lim = W_CMD_MAX                             # (the 0.07 inner cap is replaced by side_floor() below)
        g = n.gyro_dps()
        if g is not None:
            w_got = math.radians(g)
            err = omega - w_got
            # S-PATH INFLECTION (M3 #89/#91/#92 HOME all stalled ~300 mm after the heading peaked at ~130 and the path
            # curved back): the integral built in the first curve pushed the WRONG way into the second -> overshoot ->
            # the hardest opposite turn -> the slow side stalled. A new curve direction starts from a clean integrator.
            if abs(omega) > 0.05:
                sg = 1 if omega > 0 else -1
                if om_sign and sg != om_sign and yr_i * sg < 0.0:
                    yr_i = 0.0
                om_sign = sg
            # anti-windup: only integrate while the output is not pinned
            if abs(omega / yr_slip + YR_KP * err + YR_KI * yr_i) < w_lim:
                yr_i = max(-YR_I_MAX, min(YR_I_MAX, yr_i + err * CMD_DT))
            w_cmd = omega / yr_slip + YR_KP * err + YR_KI * yr_i
            yr_n += abs(omega) * CMD_DT
            yr_got += abs(w_got) * CMD_DT
        else:
            # stale gyro: feed-forward only, never an integrated guess
            w_cmd = omega / yr_slip
        w_cmd = max(-w_lim, min(w_lim, w_cmd))
        if time.time() < relief_until:                # STALL RELIEF: let the stalled side spin up again
            yr_i = 0.0
            w_cmd = max(-RELIEF_W_MAX, min(RELIEF_W_MAX, omega / yr_slip))
        tw.angular.z = float(w_cmd)
        fv, fw = side_floor(tw.linear.x, tw.angular.z)    # no side in the dead zone
        if abs(fv - tw.linear.x) > 1e-4 or abs(fw - tw.angular.z) > 1e-4:
            floor_n += 1
            if floor_n in (1, 25, 100):
                print('    DEADZONE: slower side would run %.3f m/s - same curve faster: v %.2f->%.2f, w %.2f->%.2f'
                      % (abs(tw.linear.x) - abs(tw.angular.z) * HALF_TRACK_M, tw.linear.x, fv, tw.angular.z, fw), flush=True)
        sv, sw = scurve.step(fv, fw)                     # S-curve: acceleration + jerk limited
        tw.linear.x, tw.angular.z = float(sv), float(sw)
        if abs(tw.linear.x) >= NOPROG_MIN_V:
            if prog_ref is None or math.hypot(p[0] - prog_ref[1], p[1] - prog_ref[2]) >= NOPROG_MM:
                prog_ref = (time.time(), p[0], p[1])
            elif time.time() - prog_ref[0] >= NOPROG_S:
                if unwedge_n < UNWEDGE_TRIES:
                    clear, cwhy = _corridor_clear(n, not reverse, UNWEDGE_REACH_MM)
                else:
                    clear, cwhy = False, '%d unwedge tries used' % UNWEDGE_TRIES
                if clear:
                    unwedge_n += 1
                    print('    NOT MOVING for %.1f s at (%.0f, %.0f) - UNWEDGE %d/%d: straight %.2f m/s for %.1f s (corridor '
                          'clear), turn loop reset' % (time.time() - prog_ref[0], p[0], p[1], unwedge_n, UNWEDGE_TRIES,
                                                       tw.linear.x, UNWEDGE_S), flush=True)
                    t_u = time.time()
                    while time.time() - t_u < UNWEDGE_S:
                        tu = Twist()
                        tu.linear.x = tw.linear.x
                        n.pub.publish(tu)
                        time.sleep(CMD_DT)
                    yr_i, relief_until, prog_ref = 0.0, time.time() + RELIEF_S, None
                    continue
                print('    STOP - NOT MOVING: commanded %.2f m/s for %.1f s but the pose moved %.0f mm, at (%.0f, %.0f) - wedged? (%s)'
                      % (tw.linear.x, time.time() - prog_ref[0], math.hypot(p[0] - prog_ref[1], p[1] - prog_ref[2]), p[0], p[1],
                         cwhy))
                outcome = 'stop: not moving'
                break
        else:
            prog_ref = None
        stall = wheel_stall(n, tw.linear.x, tw.angular.z)
        if stall:
            if stall_since is None:
                stall_since = time.time()
            elif stall_since > 0 and time.time() - stall_since >= STALL_S:
                print('    %s %s for %.1f s at (%.0f, %.0f)' % ('STOP -' if STALL_STOPS else 'WARNING (driving on, no-progress guards) -',
                                                              stall, time.time() - stall_since, p[0], p[1]))
                if STALL_STOPS:
                    outcome = 'stop: wheels stalled'
                    break
                if relief_n < RELIEF_MAX:
                    relief_n += 1
                    relief_until, yr_i = time.time() + RELIEF_S, 0.0
                    print('    RELIEF %d/%d: turn loop reset, turn capped at %.1f rad/s for %.1f s so the stalled side spins up'
                          % (relief_n, RELIEF_MAX, RELIEF_W_MAX, RELIEF_S), flush=True)
                    stall_since = None
                else:
                    stall_since = -1.0           # warned (and relieved RELIEF_MAX times) in this drive
        elif stall_since is not None and stall_since > 0:
            stall_since = None
        n.pub.publish(tw)
        time.sleep(CMD_DT)
    n.stop()
    if record is not None:
        # the pose trails a moving rover (~50 mm): record where it really stopped,
        # or HOME makes the next undo turn short of where the turn was made
        time.sleep(STOP_SETTLE_S)
        record.append((n.ap[0], n.ap[1], n.ap[2]))
    print('    final pose (%.0f, %.0f) hdg %.1f'
          % (n.ap[0], n.ap[1], n.ap[2]))
    if yr_n > 0.05:
        # The number that matters for the next tune: did the rover now
        # achieve the yaw pursuit asked for? Run 1 without this loop: 0.33.
        print('    yaw-rate loop: wanted %.0f deg, achieved %.0f deg (ratio %.2f;'
              ' run 1 without the loop was 0.33)'
              % (math.degrees(yr_n), math.degrees(yr_got), yr_got / yr_n))
    if slip_n:
        print('    course vs nose: mean slip %.1f deg, peak %.1f deg (steering'
              ' used the course)' % (slip_abs / slip_n, slip_peak))
    return outcome


# ===================== STAGE 2: STRAIGHT LEGS + IN-PLACE TURNS =====================
# When one smooth motion cannot get within NEAR_OK of the marker - offline,
# 20 random box placements in 120 (mostly the box in the left corridor) only
# reached goals 250-740 mm out - the rover drives STRAIGHT legs and turns in
# place between them. It pivots to ~2 deg; a smooth curve cannot thread the
# corner. The route: A* on a grid of NEED clearance, straightened greedily
# into legs that keep OBS_AIR for the WHOLE body, with a pivot only where the
# turning body (its corner circle, PIVOT_R) keeps PIVOT_AIR; the last leg runs
# FINAL_RUN mm straight in along the pinned approach so it arrives facing M3.
NEAR_OK = 220.0          # one smooth motion is used if its goal is this close
GRID_MM = 20.0           # A* cell (a 15 mm wide channel by the left edge must be representable)
# The spin centre, MEASURED: every run-in turn moved the scanner ~40 mm for
# ~35 deg, so it turns about a point ~66 mm behind the scanner (not the 85 mm
# body centre). The corner circle is then 234 mm, set by the back corners.
# NEW CHASSIS 2026-11-03: the wheels did not move (operator: 'same as before') but the scanner
# sits 71 mm further back (HOME scan fit vs the Oct 25 HOME scan; body-centre geometry
# predicts 70). The spin centre was 66 behind the old scanner -> 5 mm AHEAD of this one.
PIVOT_BACK = 48.0                                  # scanner -> spin centre. MEASURED 2026-11-03: median of 8
                                                   # in-place turns' sideways scanner swing (24-66). -5 was derived, wrong.
PIVOT_R = max(math.hypot(BODY_BACK - PIVOT_BACK, sf.ROVER_HALF),
              math.hypot(BODY_FRONT + PIVOT_BACK, sf.ROVER_HALF))   # 234 mm
PIVOT_AIR = 60.0       # a leg may end ARRIVE (45 mm) from its turn point
RUN_IN_PIVOT_AIR = 35.0  # 2026-11-26: the start run-in turn gate (booth wall near HOME; the rover sits ~20 mm off after a return, so the first turn sweeps ~39 mm). 45 still refused it; 35 is non-colliding at a slow in-place turn.
# A NUDGE barely moves the body sideways: the -6 deg turn beside the box in the
# operator's stage-2 layout swept to 37 mm, the same side air the operator
# measured as safe on the straight (40). Turns up to NUDGE_DEG keep this.
NUDGE_DEG = 15.0
NUDGE_AIR = 35.0


def turn_air_needed(h_in, h_out):
    return NUDGE_AIR if abs(wrap(h_out - h_in)) <= NUDGE_DEG else PIVOT_AIR
# Straight legs keep LEG_AIR, not OBS_AIR. OBS_AIR is 100 because the chassis
# slides 8-9 deg left while it YAWS (20:47 run); a straight leg does not yaw,
# its turns are made standing still. 60 still covers the run-in turn residual
# (<=6 deg, pursuit corrects it) and the pose's +-20-40 mm.
LEG_AIR = 40.0         # operator: 40 mm each side on a straight leg is safe
LEG_NEED = sf.ROVER_HALF + LEG_AIR
FINAL_RUN = 150.0
MAX_LEGS = 7
GOAL_STANDOFFS = (100.0, 150.0, 200.0, 250.0, 300.0, 350.0, 400.0, 450.0)


def _obs_np(obs):
    import numpy as np
    return np.asarray(obs if obs else [], dtype=float).reshape(-1, 2)


def leg_air(a, b, o, step=20.0):
    """Smallest air between the body rectangle and obstacles along straight a->b."""
    import numpy as np
    L = math.hypot(b[0] - a[0], b[1] - a[1])
    if L < 1e-6 or len(o) == 0:
        return float('inf')
    c, s_ = (b[0] - a[0]) / L, (b[1] - a[1]) / L
    k = np.arange(0.0, L, step)
    k = np.append(k, L)
    sx, sy = a[0] + c * k, a[1] + s_ * k
    dx = o[None, :, 0] - sx[:, None]
    dy = o[None, :, 1] - sy[:, None]
    f = dx * c + dy * s_
    lat = -dx * s_ + dy * c
    ex = np.maximum(np.maximum(-BODY_BACK - f, 0.0), f - BODY_FRONT)
    ey = np.maximum(np.abs(lat) - sf.ROVER_HALF, 0.0)
    return float(np.hypot(ex, ey).min())


def leg_on_mat(a, b, step=40.0):
    k = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / step))
    return all(on_mat((a[0] + (b[0] - a[0]) * i / k, a[1] + (b[1] - a[1]) * i / k))
               for i in range(k + 1))


def _rect_air(sx, sy, h_deg, o):
    """Air between the body rectangle (scanner at sx, sy, heading h) and o."""
    import numpy as np
    c, s_ = math.cos(math.radians(h_deg)), math.sin(math.radians(h_deg))
    dx, dy = o[:, 0] - sx, o[:, 1] - sy
    f = dx * c + dy * s_
    lat = -dx * s_ + dy * c
    ex = np.maximum(np.maximum(-BODY_BACK - f, 0.0), f - BODY_FRONT)
    ey = np.maximum(np.abs(lat) - sf.ROVER_HALF, 0.0)
    return float(np.hypot(ex, ey).min())


def pivot_air(p, hdg_in, o, hdg_out=None):
    """Air left while the body turns in place at scanner point p, from hdg_in
    to hdg_out: the rectangle swept about the MEASURED spin centre, every 5 deg.
    A -3 deg nudge sweeps almost nothing; only a large turn needs the circle.
    hdg_out None = a full turn (the corner circle)."""
    import numpy as np
    cx = p[0] - PIVOT_BACK * math.cos(math.radians(hdg_in))
    cy = p[1] - PIVOT_BACK * math.sin(math.radians(hdg_in))
    if not on_mat((cx, cy)):
        return -1.0
    if len(o) == 0:
        return float('inf')
    if hdg_out is None:
        return float(np.hypot(o[:, 0] - cx, o[:, 1] - cy).min() - PIVOT_R)
    d = wrap(hdg_out - hdg_in)
    k = max(1, int(abs(d) / 5.0))
    worst = float('inf')
    for i in range(k + 1):
        h = hdg_in + d * i / k
        sx = cx + PIVOT_BACK * math.cos(math.radians(h))
        sy = cy + PIVOT_BACK * math.sin(math.radians(h))
        worst = min(worst, _rect_air(sx, sy, h, o))
    return worst


GRID_BOX = None            # (x0, y0, x1, y1) on an OPEN site (apply_site); None = the carpet, origin (0, 0)


def make_grid(o):
    """Clearance of every GRID_MM cell to the obstacles, computed once per plan."""
    import numpy as np
    if GRID_BOX is None:
        gx0, gy0 = 0.0, 0.0
        ytop = MAT_H + MAT_SLACK['top']
        nx, ny = int(MAT_W / GRID_MM) + 1, int(ytop / GRID_MM) + 1
    else:
        gx0, gy0 = GRID_BOX[0], GRID_BOX[1]
        nx, ny = int((GRID_BOX[2] - gx0) / GRID_MM) + 1, int((GRID_BOX[3] - gy0) / GRID_MM) + 1
    X, Y = np.meshgrid(gx0 + np.arange(nx) * GRID_MM, gy0 + np.arange(ny) * GRID_MM, indexing='ij')
    clr = np.full(X.shape, np.inf)
    for ch in range(0, len(o), 64):
        oo = o[ch:ch + 64]
        clr = np.minimum(clr, np.hypot(X[..., None] - oo[:, 0], Y[..., None] - oo[:, 1]).min(axis=2))
    z = MAT_SLACK.get('zone')
    near = (np.zeros(X.shape, bool) if z is None else
            np.hypot(X - z[0], Y - z[1]) <= MAT_SLACK.get('within', 0.0))
    sl = np.where(near, max(MAT_SLACK['left'], -MAT_X0), -MAT_X0)
    st = np.where(near, MAT_SLACK['top'], 0.0)
    if GRID_BOX is None:
        free = ((X >= EDGE - sl) & (X <= MAT_W - EDGE) &
                (Y >= EDGE) & (Y <= MAT_H - EDGE + st) & (clr >= LEG_NEED))
    else:
        free = (np.hypot(X - HOME_XY[0], Y - HOME_XY[1]) <= SITE_RANGE) & (clr >= LEG_NEED)
    pen = np.where(np.isfinite(clr), np.maximum(0.0, (NEED + 120.0 - clr) / 120.0), 0.0)
    return nx, ny, free, pen


def grid_route(start, goal, grid):
    """A* over cells with NEED clearance; the cheapest route keeps to the middle."""
    import heapq
    nx, ny, free0, pen = grid
    free = free0.copy()

    gx0, gy0 = (0.0, 0.0) if GRID_BOX is None else (GRID_BOX[0], GRID_BOX[1])

    def cell(q):
        return (min(nx - 1, max(0, int(round((q[0] - gx0) / GRID_MM)))),
                min(ny - 1, max(0, int(round((q[1] - gy0) / GRID_MM)))))
    s0, g0 = cell(start), cell(goal)
    if not free[g0]:
        return None
    free[s0] = True
    nbr = [(dx, dy, math.hypot(dx, dy)) for dx in (-1, 0, 1) for dy in (-1, 0, 1) if dx or dy]
    best = {s0: 0.0}
    came = {}
    pq = [(0.0, s0)]
    while pq:
        f, u = heapq.heappop(pq)
        if u == g0:
            break
        gu = best[u]
        for dx, dy, w in nbr:
            v = (u[0] + dx, u[1] + dy)
            if not (0 <= v[0] < nx and 0 <= v[1] < ny) or not free[v]:
                continue
            gv = gu + w * GRID_MM * (1.0 + 2.0 * pen[v])
            if gv < best.get(v, float('inf')):
                best[v] = gv
                came[v] = u
                h = math.hypot(v[0] - g0[0], v[1] - g0[1]) * GRID_MM
                heapq.heappush(pq, (gv + h, v))
    if g0 not in came and g0 != s0:
        return None
    cells = [g0]
    while cells[-1] != s0:
        cells.append(came[cells[-1]])
    cells.reverse()
    pts = [(gx0 + c[0] * GRID_MM, gy0 + c[1] * GRID_MM) for c in cells]
    pts[0], pts[-1] = (start[0], start[1]), (goal[0], goal[1])
    return pts


def _hdg(a, b):
    return math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))


def straight_legs(start, pts, o, budget=400, start_hdg=None):
    """Fewest straight legs along the grid route: from each vertex try the
    FARTHEST route points first; a leg must keep LEG_AIR for the whole body and
    stay on the mat, and the in-place turn INTO it (from the previous leg) must
    keep PIVOT_AIR over the swept body. Depth-first with a node budget, so a
    vertex that leaves no way on is backed out of instead of failing the plan."""
    s0 = (start[0], start[1])
    left = [budget]
    ok_leg = {}

    def leg_ok(i, j):
        if (i, j) not in ok_leg:
            a = s0 if i == 0 else pts[i]
            b = pts[j]
            ok_leg[(i, j)] = leg_on_mat(a, b) and leg_air(a, b, o) >= LEG_AIR
        return ok_leg[(i, j)]

    def dfs(chain):
        i = chain[-1]
        if i == len(pts) - 1:
            return chain
        if len(chain) > MAX_LEGS or left[0] <= 0:
            return None
        tried = 0
        for j in range(len(pts) - 1, i, -1):
            if left[0] <= 0 or tried >= 8:
                break
            if not leg_ok(i, j):
                continue
            if len(chain) == 1 and start_hdg is not None:
                # the first turn, where the rover stands now (stage 3: by M3)
                h_out = _hdg(s0, pts[j])
                if pivot_air(s0, start_hdg, o, h_out) < turn_air_needed(start_hdg, h_out):
                    continue
            if len(chain) >= 2:
                a = s0 if chain[-2] == 0 else pts[chain[-2]]
                v = s0 if i == 0 else pts[i]
                h_in, h_out = _hdg(a, v), _hdg(v, pts[j])
                if pivot_air(v, h_in, o, h_out) < turn_air_needed(h_in, h_out):
                    continue
            tried += 1
            left[0] -= 1
            r = dfs(chain + [j])
            if r is not None:
                return r
        return None

    chain = dfs([0])
    if chain is None:
        return None
    return [s0] + [pts[j] for j in chain[1:]]


def leg_goals(zone, zone_xy):
    """Goals to try, closest to the marker first: the pinned one, then a ring
    of standoffs around it, nearest the pinned approach direction first. The box
    between HOME and M3 casts its hidden depth TOWARD M3 and can close the
    pinned approach (offline: 13 of 16 failures), so other sides are tried."""
    if zone == 'HOME':
        return [(0.0, HOME_XY)]           # HOME is one place, not a ring
    zx, zy = zone_xy
    g = PINNED_GOALS.get(zone)
    t0 = math.atan2(g[1] - zy, g[0] - zx) if g else -math.pi / 3
    out = [(math.hypot(g[0] - zx, g[1] - zy), (g[0], g[1]))] if g else []
    for so in GOAL_STANDOFFS:
        for dd in range(0, 181, 15):
            for sgn in ((1,) if dd in (0, 180) else (1, -1)):
                t = t0 + sgn * math.radians(dd)
                c = (zx + so * math.cos(t), zy + so * math.sin(t))
                if on_mat(c) and not _nearer_other_marker(c, zone_xy):
                    out.append((so, c))
    if zone in PINNED_HEADON:
        # 2026-11-20: a head-on zone (M1 / M3) may use legs now, but never stops closer than its head-on stand-off
        so_min = float(PINNED_HEADON[zone][1])
        out = [e for e in out if e[0] >= so_min - 1.0]
    return out


def plan_legs(zone, zone_xy, start_pose, obs):
    """Straight legs from the pose to the closest workable goal by the marker,
    the last leg running FINAL_RUN mm straight in toward the marker.
    (legs, why) or (None, why)."""
    o = _obs_np(obs)
    grid = make_grid(o)
    start = (start_pose[0], start_pose[1])
    why = 'no goal near %s has a grid route' % zone
    face_deg = HOME_ARRIVE_FACE if zone == 'HOME' else None
    for so, g in leg_goals(zone, zone_xy):
        legs, w = _legs_to(start, start_pose, g, zone_xy, o, grid, face_deg)
        if legs is not None:
            return legs, 'straight legs to a goal %.0f mm from %s' % (so, zone)
        why = w
    return None, why


def _legs_to(start, start_pose, g, zone_xy, o, grid, face_deg=None):
    face = (math.radians(face_deg) if face_deg is not None
            else math.atan2(zone_xy[1] - g[1], zone_xy[0] - g[0]))
    pre = (g[0] - FINAL_RUN * math.cos(face), g[1] - FINAL_RUN * math.sin(face))
    why = 'no grid route'
    for target, tail in ((pre, True), (g, False)):
        if tail and (not leg_on_mat(pre, g) or leg_air(pre, g, o) < LEG_AIR):
            why = 'the straight run-in to the goal is blocked'
            continue
        pts = grid_route(start, target, grid)
        if pts is None:
            why = 'no grid route to (%.0f, %.0f)' % target
            continue
        legs = straight_legs(start, pts, o, start_hdg=start_pose[2])
        if legs is None:
            why = 'the grid route does not straighten into %d safe legs' % MAX_LEGS
            continue
        if tail:
            h_in = _hdg(legs[-2], legs[-1]) if len(legs) > 1 else start_pose[2]
            if pivot_air(pre, h_in, o, _hdg(pre, g)) < turn_air_needed(h_in, _hdg(pre, g)):
                why = 'no room to turn at the run-in point'
                continue
            legs = legs + [(g[0], g[1])]
        # every leg must also DRIVE: the pursuit sim, from where the in-place
        # turn leaves it, has to arrive without leaving the mat
        bad = None
        for i in range(len(legs) - 1):
            a, b = legs[i], legs[i + 1]
            arrived, traj, clear, tight = simulate([a, b], (a[0], a[1], _hdg(a, b)), b, list(map(tuple, o)))
            if not arrived:
                bad = i + 1
                break
        if bad is not None:
            why = 'leg %d does not arrive in the drive sim' % bad
            continue
        return legs, 'straight legs'
    return None, why


def run_legs(n, zone, zxy, legs, obs, go, h_start=None):
    """Dry-run, Cortex JSON, or drive: turn in place, straight leg, repeat."""
    print('  STRAIGHT LEGS + IN-PLACE TURNS: one smooth motion could not get within'
          ' %.0f mm of %s' % (NEAR_OK, zone))
    heads, turns = [], []
    h_prev = n.ap[2] if h_start is None else h_start
    for i in range(len(legs) - 1):
        a, b = legs[i], legs[i + 1]
        h = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
        heads.append(h)
        turns.append(wrap(h - h_prev))
        h_prev = h
    for i, w in enumerate(legs):
        extra = ('  then turn %+.0f deg' % turns[i]) if i < len(turns) else '  (goal)'
        print('      %d  (%4.0f, %4.0f)%s' % (i, w[0], w[1], extra))
    ok = True
    off_mat = False                      # 2026-12-02 step 6: a leg whose simulation leaves the carpet still stops
    worst_air = None
    for i in range(len(legs) - 1):
        a, b = legs[i], legs[i + 1]
        arrived, traj, clear, tight = simulate([a, b], (a[0], a[1], heads[i]), b, obs)
        if not arrived and traj and not on_mat((traj[-1][0], traj[-1][1])):
            off_mat = True
        air = None if clear is None else clear - sf.ROVER_HALF
        if air is not None and (worst_air is None or air < worst_air):
            worst_air = air
        if not arrived or (clear is not None and clear < LEG_NEED):
            ok = False
        print('    leg %d: %4.0f mm, sim %s, body air %s' % (
            i + 1, math.hypot(b[0] - a[0], b[1] - a[1]), 'arrives' if arrived else 'DOES NOT ARRIVE',
            ('%.0f mm' % air) if air is not None else 'nothing near'))
    goal = legs[-1]
    if '--json' in sys.argv:
        print(json.dumps({'ok': ok, 'target': zone, 'mode': 'legs',
            'goal_arena': [round(goal[0], 1), round(goal[1], 1),
                           round(math.degrees(math.atan2(zxy[1] - goal[1], zxy[0] - goal[0])), 1)],
            'zone_arena': [round(zxy[0], 1), round(zxy[1], 1)],
            'standoff_mm': round(math.hypot(zxy[0] - goal[0], zxy[1] - goal[1]), 1),
            'turn_deg': round(turns[0], 1), 'heading_now': round(n.ap[2] if h_start is None else h_start, 1),
            'heading_after': round(heads[0], 1), 'legs': len(legs) - 1,
            'path': [[round(w[0], 1), round(w[1], 1)] for w in legs]}))
        return 0 if ok else 2
    print('    VERDICT: %s' % ('%d straight legs reach %s safely' % (len(legs) - 1, zone)
                               if ok else 'NOT safe'))
    if not go:
        print('\n  (dry-run only - nothing published. pass --go to drive)')
        return 0 if ok else 2
    if not ok and off_mat:
        # the LiDAR cannot see the arena edge (2026-11-27: M3 drove out of the arena) - the one case that still stops
        print('\n  refusing to drive: a simulated leg runs OFF THE CARPET (the guard cannot see the arena edge)')
        return 2
    if not ok:
        # 2026-12-02 step 6 (operator: never refuse a run; the 11-28 M3 rule "find a way, moving forward"): the leg
        # simulation is a CONSERVATIVE pre-check. drive_path's live FRONT GUARD stops at anything real on every leg,
        # and a guard stop on a TREE zone's last leg hands over to the camera dock (below). Drive anyway.
        print('\n  a simulated leg is not a clean move - DRIVING ANYWAY: the live front guard stops at anything real '
              '(operator: never simply refuse)', flush=True)
    for i in range(1, len(legs)):
        b = legs[i]
        p = n.ap
        path = [(p[0], p[1]), b]
        print('\n  --- leg %d/%d: turn in place, then straight to (%.0f, %.0f) ---'
              % (i, len(legs) - 1, b[0], b[1]))
        h_before = n.ap[2]
        rw, rerr = n.run_in_turn(path)
        print('    aimed to %.0f deg, residual %+.1f deg' % (rw, rerr))
        record_turn(p[0], p[1], h_before, n.ap[2])
        at_home = math.hypot(p[0] - HOME_XY[0], p[1] - HOME_XY[1]) < 150.0
        print('    lock floor while driving this leg %.2f (score now %.2f%s)'
              % (LEG_SCORE_MIN, n.score or 0.0, ', strict start at HOME' if at_home else ''))
        pts = []
        dock = zxy if (zone in DOCK_ZONES and i == len(legs) - 1 and zone not in TREE_ZONES) else None   # last leg only; a TREE zone docks by camera below
        if at_home:
            res = drive_path(n, path, b, LEG_SCORE_MIN, False, start_min=SCORE_MIN, record=pts,
                             dock=dock)
        else:
            res = drive_path(n, path, b, LEG_SCORE_MIN, False, record=pts, dock=dock)
        record_drive(pts)
        if res == 'refused':
            save_route(zone, n)
            return 1
        if res not in ('arrived', 'docked'):
            # 2026-11-25 operator: M1 stopped on the FRONT GUARD on its last leg (the orange tree dead ahead) and quit
            # before the camera dock ran. If the LAST leg of a TREE zone stops on a guard, the thing ahead is the tree:
            # break to the camera dock below instead of giving up.
            if go and zone in TREE_ZONES and i == len(legs) - 1 and '--no-look' not in sys.argv and str(res).startswith('stop'):
                print('    leg %d stopped (%s) with %s ahead - the camera will find the tree from here' % (i, res, zone), flush=True)
                break
            print('    leg %d ended: %s - not starting the next leg' % (i, res))
            save_route(zone, n)
            return 1 if zone == 'HOME' else _marker_exit(zone, zxy, n, res)
    print('\n  legs done - %s' % zone)
    save_route(zone, n)
    if zone == 'HOME':
        finish_home(n, obs)
        return _home_exit(n)
    if go and zone in TREE_ZONES and '--no-look' not in sys.argv:
        # 2026-11-25 operator: "it is required to use the camera while steering FOR M1" - the straight-legs path had
        # LiDAR-docked on the wrong object (M1 landed between M3 and M1). Now, like the smooth path, find the ORANGE
        # TREE by colour + 3-D shape and dock onto IT. A camera miss leaves the legs result unchanged (no worse).
        got, lwhy = camera_retarget(n, zone, zxy, legs[-1], _obs_np(obs))
        print('  CAMERA dock (after the legs): %s' % lwhy, flush=True)
        if got is not None:
            zxy, goal2, path2 = got
            x0, y0, h0 = n.ap
            n.run_in_turn(path2)
            record_turn(x0, y0, h0, n.ap[2])
            pts = []
            res2 = drive_path(n, path2, goal2, LEG_SCORE_MIN, False, record=pts, dock=zxy if zone in DOCK_ZONES else None)
            record_drive(pts)
            save_route(zone, n)
            return _marker_exit(zone, zxy, n, res2)
    return _marker_exit(zone, zxy, n, 'all legs driven')


# ===================== STAGE 3: HOME =====================
# Operator, 2026-10-22: "Running it home. It must plan a path home, and follow
# it, knowing its relative position and absolute value to home."
# From the M3 stop the nose is a hand's width from M3, which the LiDAR cannot
# see: turning there would swing the body into it. So the rover first BACKS
# OFF straight along the way it came in, then plans HOME with the same
# planners as M3 (one smooth motion, or straight legs + in-place turns) with
# M1, M2 and M3 all as obstacles, arrives heading south (HOME is 316 mm from
# the bottom edge - nothing to approach from below) and turns in place to
# face the arena. Every turn is checked over the body it sweeps. The absolute
# pose and HOME relative to it are printed and published every second.
HOME_FACE = 90.0            # the start box faces the arena
HOME_ARRIVE_FACE = -90.0    # the last leg into HOME runs south
BACKOFF_MM = 250.0          # shortest back-off tried
# Offline (stage3_eval.py) a fixed 250 mm left the rover wedged between M3, M1
# and the top edge at every real M3 stop: no turn toward HOME cleared M1. The
# back-off is the SHORTEST of these from which a whole safe route HOME exists.
BACKOFF_STEPS = (250.0, 350.0, 450.0, 550.0, 650.0)
BACKOFF_V = 0.12            # m/s
BACKOFF_NEAR = 450.0        # a marker within this of the scanner: back off first


def backoff_air(p, dist, o):
    """Air left by the body reversing `dist` straight back from pose p. Only
    what is BEHIND the tail can be swept - the marker ahead of the nose is
    moved away from, not into."""
    import numpy as np
    if len(o) == 0:
        return float('inf')
    h = math.radians(p[2])
    c, s_ = math.cos(h), math.sin(h)
    f = (o[:, 0] - p[0]) * c + (o[:, 1] - p[1]) * s_
    behind = o[f < -BODY_BACK + 1.0]
    if len(behind) == 0:
        return float('inf')
    end = (p[0] - dist * c, p[1] - dist * s_)
    return leg_air(end, (p[0], p[1]), behind)


def home_plan(zone, zxy, s1, obs, obs_legs):
    """('smooth', pk) or ('legs', legs) or (None, why) - the same decision
    main() makes, for a start pose s1."""
    pk, why = pinned_goal_site(zone, zxy, s1, obs)
    if pk is not None:
        ri = run_in_target(pk[3], s1)
        if pivot_air((s1[0], s1[1]), s1[2], _obs_np(obs_legs), ri) >= turn_air_needed(s1[2], ri):
            return 'smooth', pk
        why = 'the smooth route\'s first turn is not clear'
    legs, lwhy = plan_legs(zone, zxy, s1, obs_legs)
    if legs is not None:
        return 'legs', legs
    return None, '%s / %s' % (why, lwhy)


CHAIN_BACK = (250.0, 400.0, 550.0)   # leaving the last marker on a chained run

# DIRECT (2026-10-25, operator, after the M3 -> M1 chain drew an S: "it should've
# just gone backwards a bit, face M1, gone forwards, stopped at M1 and go home").
# From where the back-off leaves it: ONE turn in place to face the marker, ONE
# straight leg that docks on it. The S was two turns and two legs, and the pose
# jumping during the first (a -150 deg) turn. Checked like any leg - the turn's
# sweep, the corridor, the carpet, the drive sim; the planners are the fallback.
DIRECT_STANDOFFS = (100.0, 150.0, 200.0, 250.0, 300.0)   # aimed this far from the marker's centre,
                             # the closest that stays on the carpet (M1 is near the top edge:
                             # 100 is off it). The dock stops it ~200 mm from the face either way.
DIRECT_NEAR_MM = 400.0       # ended further than this from the marker = it did not get there
# "Should've gone back more for more clearance" (operator, 19:13 run: it took
# 250, the first that passed). DIRECT tries 400 first; 250 only as a last resort.
DIRECT_BACK = (400.0, 550.0, 250.0)
DIRECT_REAIM_DEG = RUN_IN_TOL   # a smaller re-aim is a no-op: run_in_turn stops inside RUN_IN_TOL (review)
DIRECT_AIM_FAIL_DEG = 12.0      # still this far off the leg after turning = the turn did not happen
# (no gyro, WRONG WAY, a stall): the leg is NOT driven - it would curve the rover through
# ground nobody checked (2026-10-25 review: drove 64 deg off, stopped 179 mm from M3's face)
DIRECT_DROP_MM = {'M1': 160.0}  # the target's own returns, by marker; M1 is small and true to its
                                # coordinate (its returns sat 34 mm off it) - M3/WATER keep TARGET_DROP_MM
REAIM_SETTLE_DEG = 25.0      # a re-aim this small barely slides it (the 17 deg one at 19:24 moved
                             # the pose 30 mm): no second catch-up wait - "it took too long"
# A TURN IN PLACE IS NOT TRUSTED UNTIL THE POSE HAS CAUGHT UP (19:13 run): the
# pose moved 113 mm between the turn and the leg - the turn's slide, which the
# pose node (no fixes while spinning) only absorbs once fixes resume - so the
# line planned before the turn no longer pointed at M1, pursuit curved onto it
# and it ended facing 82 deg with M1 at 40. Wait for the pose node's catch-up
# (PIVOT_QUIET_S + fixes at full BLEND), then aim from where it really is.
TURN_CATCHUP_S = 2.0         # after the first fresh fix
TURN_CATCHUP_MAX_S = 5.0


def direct_plan(zone, zxy, p, o):
    """(goal, heading, why) for one turn + one straight leg from p, or (None, None, why)."""
    import numpy as np
    # The marker's OWN returns are what it docks on, not an obstacle - the rule
    # M3 and WATER have (_drop_target). M1 is not a DOCK_ZONE, so its face stayed
    # in the obstacles and left the line 7-20 mm of air at the end (offline test).
    # Dropped for the LEG only, and only the marker's own: the turn's sweep is
    # checked against everything (review: a box 212-300 mm from M1 sat inside the
    # turning body and the old 300 mm drop let it through).
    o_all = np.asarray(o, dtype=float).reshape(-1, 2)
    o = o_all
    if len(o):
        o = o[np.hypot(o[:, 0] - zxy[0], o[:, 1] - zxy[1]) > DIRECT_DROP_MM.get(zone, TARGET_DROP_MM)]
    a = (p[0], p[1])
    d = math.hypot(zxy[0] - a[0], zxy[1] - a[1])
    if d <= DIRECT_STANDOFFS[-1] + 50.0:
        return None, None, 'already at %s' % zone
    u = ((zxy[0] - a[0]) / d, (zxy[1] - a[1]) / d)
    h = math.degrees(math.atan2(u[1], u[0]))
    so = next((so for so in DIRECT_STANDOFFS
               if leg_on_mat(a, (zxy[0] - so * u[0], zxy[1] - so * u[1]))), None)
    if so is None:
        return None, None, 'the straight line to %s leaves the carpet' % zone
    g = (zxy[0] - so * u[0], zxy[1] - so * u[1])
    air = leg_air(a, g, o)
    if air < LEG_AIR:
        return None, None, 'something is %.0f mm from the body on the straight line (needs %.0f)' % (air, LEG_AIR)
    need, pa = turn_air_needed(p[2], h), pivot_air(a, p[2], o_all, h)
    if pa < need:
        return None, None, ('the %+.0f deg turn sweeps within %.0f mm of something (needs %.0f)'
                            % (wrap(h - p[2]), pa, need))
    arrived, traj, clear, tight = simulate([a, g], (a[0], a[1], h), g, list(map(tuple, o)))
    if not arrived:
        return None, None, 'the straight leg does not arrive in the drive sim'
    return g, h, ('turn %+.0f deg, straight %.0f mm to %.0f mm from %s (air %.0f mm)'
                  % (wrap(h - p[2]), math.hypot(g[0] - a[0], g[1] - a[1]), so, zone, air))


def _backoff_blocker(p, dist, o):
    """((x, y), air) of the point behind the tail that leaves the least air
    reversing dist straight back - so a refusal says WHAT it saw."""
    if len(o) == 0:
        return None
    h = math.radians(p[2])
    c, s_ = math.cos(h), math.sin(h)
    f = (o[:, 0] - p[0]) * c + (o[:, 1] - p[1]) * s_
    behind = o[f < -BODY_BACK + 1.0]
    if len(behind) == 0:
        return None
    end = (p[0] - dist * c, p[1] - dist * s_)
    airs = [leg_air(end, (p[0], p[1]), behind[i:i + 1]) for i in range(len(behind))]
    k = min(range(len(airs)), key=airs.__getitem__)
    return (float(behind[k][0]), float(behind[k][1])), airs[k]


def choose_chain_leave(p, zone, zxy, obs, obs_legs):
    """How a chained run leaves the marker it is docked at: (b, s1, mode,
    straight) - mode 'DIRECT ...' or a zone_plan mode - or (0, None, why, False).
    BOTH WAYS OUT (2026-10-25 19:02): M3 docked 30 mm deeper than before,
    backing STRAIGHT off read 'not clear', and that one check ended the search -
    no M1 at all. The track it drove in on is the other way out: driven seconds
    before, and the reverse along it has the rear guard."""
    o_l = _obs_np(obs_legs)
    hr = math.radians(p[2])
    memo = {}

    def ways_out(b):
        """[('straight', s1)?, ('track', s1)?] - the clear ways to back off b mm."""
        if b in memo:
            return memo[b]
        s_st = (p[0] - b * math.cos(hr), p[1] - b * math.sin(hr), p[2])
        st_ok = leg_on_mat((s_st[0], s_st[1]), (p[0], p[1])) and backoff_air(p, b, o_l) >= LEG_AIR
        if not st_ok:
            blk = _backoff_blocker(p, b, o_l)
            print('  backing STRAIGHT off %.0f mm is not clear - %s' % (b, (
                  '%.0f mm of air past (%.0f, %.0f)' % (blk[1], blk[0][0], blk[0][1])) if blk else 'it leaves the carpet'))
        tb = _track_back(b) if ROUTE.get('segments') else None
        s_tr = (tb[0][0], tb[0][1], tb[1]) if tb is not None else None
        memo[b] = ([('straight', s_st)] if st_ok else []) + ([('track', s_tr)] if s_tr is not None else [])
        return memo[b]
    if '--chain' in sys.argv:
        for b in DIRECT_BACK:
            for how, s1 in ways_out(b):
                dg, dh, dwhy = direct_plan(zone, zxy, s1, o_l)
                if dg is not None:
                    return b, s1, 'DIRECT (%s back, one turn, one straight leg)' % how, how == 'straight', False
                print('  back %.0f mm (%s) then DIRECT: %s' % (b, how, dwhy))
    cwhy, blocked = 'nothing tried', False
    for b in CHAIN_BACK:
        outs = ways_out(b)
        if not outs:
            cwhy, blocked = 'backing off %.0f mm is not clear and there is no recorded track' % b, True
            break
        how, s1 = outs[-1]            # the planners back along the track when there is one, as before
        mode, cwhy = zone_plan(zone, zxy, s1, obs, obs_legs)
        if mode is not None:
            return b, s1, mode, how == 'straight', False
    return 0.0, None, cwhy, False, blocked


def settle_after_turn(n, why=''):
    """Stand still until the pose has absorbed a turn in place. Returns the
    pose it moved by (mm), for the log."""
    n.stop()
    p0, t0 = n.ap, time.time()

    def accepted():
        # a score under SCORE_MIN is published but NOT applied by the pose node (review)
        return getattr(n, 'score_t', 0.0) > t0 + 0.5 and (getattr(n, 'score', None) or 0.0) >= SCORE_MIN
    while time.time() - t0 < TURN_CATCHUP_MAX_S and not accepted():
        time.sleep(0.1)                       # the first fix after the pivot quiet
    if not accepted():
        print('    NO ACCEPTED FIX in %.0f s (score %s) - the pose has NOT caught up the turn'
              % (TURN_CATCHUP_MAX_S, ('%.2f' % n.score) if getattr(n, 'score', None) is not None else 'none'))
        return 0.0
    t1 = time.time()
    while time.time() - t1 < TURN_CATCHUP_S and time.time() - t0 < TURN_CATCHUP_MAX_S:
        time.sleep(0.1)
    p1 = n.ap
    moved = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
    print('    pose caught up %.0f mm / %+.1f deg in %.1f s%s'
          % (moved, wrap(p1[2] - p0[2]), time.time() - t0, (' (' + why + ')') if why else ''))
    return moved


def run_direct(n, zone, zxy, p, g, h, go, o=None):
    """Turn to face the marker, drive straight at it, dock. Exit 0 = there."""
    print('  DIRECT: from (%.0f, %.0f) hdg %.0f - turn %+.0f deg to face %s, then straight %.0f mm and dock on it'
          % (p[0], p[1], p[2], wrap(h - p[2]), zone, math.hypot(g[0] - p[0], g[1] - p[1])))
    if '--json' in sys.argv:
        print(json.dumps({'ok': True, 'target': zone, 'mode': 'direct',
                          'goal_arena': [round(g[0], 1), round(g[1], 1), round(h, 1)],
                          'zone_arena': [round(zxy[0], 1), round(zxy[1], 1)],
                          'standoff_mm': round(math.hypot(zxy[0] - g[0], zxy[1] - g[1]), 1), 'turn_deg': round(wrap(h - p[2]), 1),
                          'heading_now': round(p[2], 1), 'heading_after': round(h, 1),
                          'path': [[round(p[0], 1), round(p[1], 1)], [round(g[0], 1), round(g[1], 1)]]}))
        return 0
    if not go:
        print('\n  (dry-run only - nothing published. pass --go to drive)')
        return 0
    q = n.ap
    _wheels_go_mark(zone)
    rw, rerr = n.run_in_turn([(q[0], q[1]), g])
    print('    aimed to %.0f deg, residual %+.1f deg' % (rw, rerr))
    record_turn(q[0], q[1], q[2], n.ap[2])
    settle_after_turn(n, 'before the straight leg')
    if o is not None:
        g2, h2, why2 = direct_plan(zone, zxy, n.ap, o)
        if g2 is None:
            print('    from where it really is, the straight leg is not clear: %s - not driving it' % why2)
            save_route(zone, n)
            return 1
        g, h = g2, h2
        err = wrap(h - n.ap[2])
        print('    from where it really is: %s' % why2)
        if abs(err) > DIRECT_REAIM_DEG:
            q = n.ap
            print('\n  --- re-aim %+.1f deg at %s ---' % (err, zone))
            rw, rerr = n.run_in_turn([(q[0], q[1]), g])
            print('    aimed to %.0f deg, residual %+.1f deg' % (rw, rerr))
            record_turn(q[0], q[1], q[2], n.ap[2])
            if abs(err) >= REAIM_SETTLE_DEG:
                settle_after_turn(n, 'after the re-aim')
    off = wrap(h - n.ap[2])
    if abs(off) > DIRECT_AIM_FAIL_DEG:
        print('    THE TURN DID NOT HAPPEN: still %+.0f deg off the leg (limit %.0f) - not driving it'
              % (off, DIRECT_AIM_FAIL_DEG))
        save_route(zone, n)
        return 1
    print('\n  --- straight at %s, docking on it ---' % zone)
    q, pts = n.ap, []
    res = drive_path(n, [(q[0], q[1]), g], g, LEG_SCORE_MIN, False, record=pts, dock=zxy)
    record_drive(pts)
    save_route(zone, n)
    left = math.hypot(zxy[0] - n.ap[0], zxy[1] - n.ap[1])
    print('    %s: %s - the scanner is %.0f mm from %s' % (zone, res, left, zone))
    _marker_line(zone, res, left)
    if res == 'refused' or left > DIRECT_NEAR_MM:
        return 1
    return 0


# M1 = ONE STRAIGHT LINE (2026-12-02 operator after #58: "it shouldn't have curved. no more curves for M1" -> chose "ONE
# straight line only: turn once to face the tree and drive one straight line to it. If anything is in the way, STOP").
# One turn IN PLACE to face the tree, one straight drive to M1_STRAIGHT_STANDOFF short of it, then in-place turns to face
# it and the spray. No planner route, no edge curve, no live homing, no LOOK stop, no docking swerve, no detour: the live
# front guard STOPs at anything in the corridor and the leg ends there. --no-straight = the old planned route.
# STEP 1 TIMING (2026-12-02, roadmap step 1 "<1 s from the alert to the wheels"): Cortex timed "wheels started" on the
# "--- run-in alignment turn" / "--- driving (pure pursuit)" lines. The straight M1 and DIRECT legs start with a turn in
# place whose header Cortex did not know, so it timed the END of the turn (#63: "3.13 s" = plan ~0.4 s + the whole turn).
# Their header now starts "--- run-in alignment turn", and the rover prints its own time from main() to the first wheel.
_T_MAIN = [None]


def _wheels_go_mark(zone):
    if _T_MAIN[0] is not None:
        print('  [TIMING: wheels start %.2f s after the mission started on Rover 1]' % (time.time() - _T_MAIN[0]),
              flush=True)
    print('\n  --- run-in alignment turn: in place to face %s ---' % zone, flush=True)


M1_STRAIGHT = True
M1_AIM_OK_DEG, M1_AIM_MAX_DEG, M1_AIM_TRIES = 3.0, 5.0, 2   # #59: aim within 3 deg (2 re-aims); > 5 deg off = STOP
M1_STRAIGHT_STANDOFF = 360.0      # = PINNED_HEADON M1 (operator 11-28: 284 "too close", 364 "perfect")
EDGE_CURVE_ON = False             # 2026-12-02: the M1 edge curve (v9) is OFF - the operator wants no curves at all
# THE LINE'S END ROUND THE TREE (2026-12-02 #60 + #62, operator: "underturned, went forward, stopped, went backwards - find the
# problem, permanent solution"): the line aimed at the tree's CENTRE passes the red maple with its axis only 107-112 mm from
# the maple's LEAF TIPS - inside the body (120), so the guard rightly STOPPED (#60, #62; #61 passed only because the leaves
# were not seen). The live guard saw the tips ~60 mm further out than the standing survey (both runs: survey 167-170 mm off
# the axis, tips 107-110). So the straight line ends on the standoff circle where the SURVEYED air beside the body is at
# least M1_LINE_AIR_WANT, with the smallest swing round the tree; the in-place face turn at the end then faces the tree.
M1_LINE_AIR_WANT = 60.0           # SURVEYED air: LEG_AIR 40 + 20 for soft things it reads short (the remembered guard
                                  # stops below carry the maple's real leaf tips; 90 left no line through the gap between
                                  # them and the hard object at (977, 1397) beside the end)
M1_LINE_SWING_MAX = 30            # deg round the tree (each side) the line's end may move to get that air
M1_FACE_AIR_MIN = 30.0            # the face turn at the end keeps this much air (survey, the tree included)
M1_START_AIR_MIN = 15.0           # the first in-place turn (as the refill's turn, REFILL_PIVOT_AIR)


def _m1_line_choice(a, h0, zxy, so, o_leg, o_all, o_mem=None):
    """ONE straight line from `a` to a point ON the standoff circle (radius so) round zxy: the smallest swing off the
    direct line that keeps M1_LINE_AIR_WANT of surveyed air beside the body while driving, with the first turn and the
    face turn keeping their air. None keeps it -> the clearest. -> dict(g, h, swing, air, start_air, face_air, ok)."""
    import numpy as np
    b0 = math.atan2(a[1] - zxy[1], a[0] - zxy[0])            # the direct line's end: on the tree->rover ray
    o_a = o_all[np.hypot(o_all[:, 0] - a[0], o_all[:, 1] - a[1]) < 500.0] if len(o_all) else o_all   # the turns' sweep
    o_mem = np.zeros((0, 2)) if o_mem is None or not len(o_mem) else np.asarray(o_mem, float).reshape(-1, 2)

    def drive_air(pts, a, g, L, c, s_):
        if not len(pts):
            return float('inf')
        f = (pts[:, 0] - a[0]) * c + (pts[:, 1] - a[1]) * s_
        lat = -(pts[:, 0] - a[0]) * s_ + (pts[:, 1] - a[1]) * c
        # what the drive passes: ahead of the body's front at the start (beside it at the start = the first turn's)
        k = (f > BODY_FRONT) & (f < L + BODY_FRONT + 300.0) & (np.abs(lat) < sf.ROVER_HALF + 400.0)
        return leg_air(a, g, pts[k]) if k.any() else float('inf')

    def cand(sw):
        b = b0 + math.radians(sw)
        g = (zxy[0] + so * math.cos(b), zxy[1] + so * math.sin(b))
        L = math.hypot(g[0] - a[0], g[1] - a[1])
        h = math.degrees(math.atan2(g[1] - a[1], g[0] - a[0]))
        c, s_ = (g[0] - a[0]) / L, (g[1] - a[1]) / L
        air = drive_air(o_leg, a, g, L, c, s_)
        mair = drive_air(o_mem, a, g, L, c, s_)
        hf = math.degrees(math.atan2(zxy[1] - g[1], zxy[0] - g[0]))
        o_g = o_all[np.hypot(o_all[:, 0] - g[0], o_all[:, 1] - g[1]) < 500.0] if len(o_all) else o_all
        st = pivot_air(a, h0, o_a, h) if len(o_a) else float('inf')
        fa = pivot_air(g, h, o_g, hf) if len(o_g) else float('inf')
        return {'g': g, 'h': h, 'swing': sw, 'air': air, 'mem_air': mair, 'start_air': st, 'face_air': fa,
                'face_turn': wrap(hf - h), 'margin': min(air - M1_LINE_AIR_WANT, mair - GUARD_MEMORY_AIR)}

    c0 = cand(0)
    st_min, fa_min = min(M1_START_AIR_MIN, c0['start_air']), min(M1_FACE_AIR_MIN, c0['face_air'])
    if c0['margin'] >= 0.0:
        c0['ok'] = True
        return c0
    seen = [c0]
    for k in range(1, M1_LINE_SWING_MAX + 1):
        two = [cand(k), cand(-k)]
        seen += two
        good = [c for c in two if c['margin'] >= 0.0 and c['start_air'] >= st_min and c['face_air'] >= fa_min]
        if good:
            best = max(good, key=lambda c: c['margin'])
            best['ok'] = True
            return best
    fine = [c for c in seen if c['start_air'] >= st_min and c['face_air'] >= fa_min] or [c0]
    best = max(fine, key=lambda c: (round(c['margin']), -abs(c['swing'])))
    best['ok'] = False
    return best


def run_m1_straight(n, zone, zxy, p, o, go):
    """Turn once in place to face `zxy`, drive ONE straight line to M1_STRAIGHT_STANDOFF short of it, face it, spray.
    Anything in the way = the guard STOPs and the leg ends there (no detour). Exit code like a marker drive."""
    import numpy as np
    a = (p[0], p[1])
    d = math.hypot(zxy[0] - a[0], zxy[1] - a[1])
    so = min(M1_STRAIGHT_STANDOFF, max(0.0, d - 50.0))
    u = ((zxy[0] - a[0]) / d, (zxy[1] - a[1]) / d) if d > 1.0 else (math.cos(math.radians(p[2])), math.sin(math.radians(p[2])))
    h = math.degrees(math.atan2(u[1], u[0]))
    g = (zxy[0] - so * u[0], zxy[1] - so * u[1])
    o = np.asarray(o, dtype=float).reshape(-1, 2)
    o_leg = o[np.hypot(o[:, 0] - zxy[0], o[:, 1] - zxy[1]) > max(DIRECT_DROP_MM.get(zone, TARGET_DROP_MM), 200.0)] \
        if len(o) else o
    _t_ch = time.time()
    mem = _guard_memory()
    mem = [q for q in mem if math.hypot(q[0] - zxy[0], q[1] - zxy[1]) > 200.0]     # stops AT the tree = docking on it
    ch = _m1_line_choice(a, p[2], zxy, so, o_leg, o, mem) if d > so + 300.0 else None
    if ch is not None:
        g, h, air = ch['g'], ch['h'], ch['air']
    else:
        air = leg_air(a, g, o_leg) if len(o_leg) else float('inf')
    print('=' * 70)
    print('  %s in ONE STRAIGHT LINE (operator 2026-12-02: no curves - anything in the way = STOP)' % zone)
    print('=' * 70)
    print('  rover at (%.0f, %.0f) hdg %.1f | %s at (%.0f, %.0f)' % (p[0], p[1], p[2], zone, zxy[0], zxy[1]))
    if ch is not None:
        print('  the line ends %s (%.2f s): surveyed air beside the body %s (wants %.0f) | first turn keeps %.0f mm | face turn %+.0f deg keeps %.0f mm'
              % ('straight at the tree' if ch['swing'] == 0 else '%d deg round the tree to the %s' % (
                  abs(ch['swing']), 'RIGHT' if wrap(h - math.degrees(math.atan2(zxy[1] - a[1], zxy[0] - a[0]))) < 0 else 'LEFT'),
                 time.time() - _t_ch, '%.0f mm' % air if air != float('inf') else 'nothing near', M1_LINE_AIR_WANT,
                 min(ch['start_air'], 9999.0), ch['face_turn'], min(ch['face_air'], 9999.0)))
        if mem:
            print('  remembered guard stops (last %.0f h): %d points - the line keeps %s from them (wants %.0f)'
                  % (GUARD_MEMORY_H, len(mem), '%.0f mm' % ch['mem_air'] if ch['mem_air'] != float('inf') else 'well clear',
                     GUARD_MEMORY_AIR))
        if not ch['ok']:
            print('  (no line keeps all the air wanted - this is the clearest balance; the guard still STOPS at anything really in the way)')
    print('  turn %+.0f deg in place (heading %.0f), then ONE straight line of %.0f mm to (%.0f, %.0f), %.0f mm from %s'
          % (wrap(h - p[2]), h, math.hypot(g[0] - a[0], g[1] - a[1]), g[0], g[1], so, zone))
    print('  surveyed air beside the body along the line: %s%s'
          % ('%.0f mm' % air if air != float('inf') else 'nothing near',
             '' if air >= LEG_AIR else ' - LESS than %.0f: if it is real, the live guard STOPS there (no detour)' % LEG_AIR))
    if '--json' in sys.argv:
        print(json.dumps({'ok': True, 'target': zone, 'mode': 'straight',
                          'goal_arena': [round(g[0], 1), round(g[1], 1), round(h, 1)],
                          'zone_arena': [round(zxy[0], 1), round(zxy[1], 1)],
                          'standoff_mm': round(so, 1), 'turn_deg': round(wrap(h - p[2]), 1),
                          'heading_now': round(p[2], 1), 'heading_after': round(h, 1), 'air_mm': round(min(air, 9999.0), 1),
                          'swing_deg': ch['swing'] if ch else 0, 'face_turn_deg': round(ch['face_turn'], 1) if ch else 0.0,
                          'path': [[round(a[0], 1), round(a[1], 1)], [round(g[0], 1), round(g[1], 1)]]}))
        return 0
    if not go:
        print('\n  (dry-run only - nothing published. pass --go to drive)')
        return 0
    q = n.ap
    _wheels_go_mark(zone)
    rw, rerr = n.run_in_turn([(q[0], q[1]), g])
    print('    aimed to %.0f deg, residual %+.1f deg' % (rw, rerr))
    record_turn(q[0], q[1], q[2], n.ap[2])
    # AIM BEFORE DRIVING (#59 2026-12-02: the turn stalled short, it set off 9.8 deg off the line and pursuit CURVED onto
    # it): re-aim IN PLACE from where it really stands until within M1_AIM_OK_DEG; never drive more than M1_AIM_MAX_DEG off
    for _k in range(M1_AIM_TRIES):
        q = n.ap
        off = wrap(math.degrees(math.atan2(g[1] - q[1], g[0] - q[0])) - q[2])
        if abs(off) <= M1_AIM_OK_DEG:
            break
        print('    re-aim %+.1f deg in place (%d of %d)' % (off, _k + 1, M1_AIM_TRIES))
        rw, rerr = n.run_in_turn([(q[0], q[1]), g])
        record_turn(q[0], q[1], q[2], n.ap[2])
    off = wrap(math.degrees(math.atan2(g[1] - n.ap[1], g[0] - n.ap[0])) - n.ap[2])
    print('    aimed: %+.1f deg off the line' % off)
    if abs(off) > M1_AIM_MAX_DEG:
        print('    THE TURN DID NOT FINISH: still %+.1f deg off the line (limit %.0f) - STOP, not driving a curve'
              % (off, M1_AIM_MAX_DEG))
        save_route(zone, n)
        _marker_line(zone, 'stop: turn failed', math.hypot(zxy[0] - n.ap[0], zxy[1] - n.ap[1]))
        return 1
    print('\n  --- ONE straight line to %s ---' % zone)
    q, pts = n.ap, []
    res = drive_path(n, [(q[0], q[1]), g], g, LEG_SCORE_MIN, False,
                     start_min=FOREST_START_MIN if _near_home(n.ap) else LEG_SCORE_MIN,
                     record=pts, dock=None, look_at=None, home=None, edge_curve=False)
    record_drive(pts)
    if res in ('arrived', 'docked'):
        # face the tree: in-place turns only (the coordinate, then the camera's tree if it sees one)
        q = n.ap
        want = math.degrees(math.atan2(zxy[1] - q[1], zxy[0] - q[0]))
        dh = wrap(want - q[2])
        print('  FACE THE MARKER: %s at (%.0f, %.0f), %.0f mm away, %+.1f deg from the nose'
              % (zone, zxy[0], zxy[1], math.hypot(zxy[0] - q[0], zxy[1] - q[1]), dh))
        if abs(dh) > FACE_FOUND_TOL_DEG:
            x0, y0, h0 = n.ap
            rw, rerr = n.turn_to(want)
            record_turn(x0, y0, h0, n.ap[2])
            print('    turned to %.0f deg, residual %+.1f' % (rw, rerr))
        if zone in CAM_FACE_ZONES:
            face_prop_with_camera(n, zone, (zxy[0], zxy[1]))
    else:
        print('  %s: %s - the straight line ends HERE (operator: anything in the way = STOP, no detour)' % (zone, res))
    save_route(zone, n)
    if res == 'refused':
        return 1
    rc_m = _marker_exit(zone, zxy, n, res)
    spray_ms = next((int(a_.split('=', 1)[1]) for a_ in sys.argv if a_.startswith('--spray=')), 0)
    if str(res).startswith('stop'):
        # #60 2026-12-02 operator: "it ... sprayed water right to obstacle" - the 11-30 spray-anyway fired at the maple the
        # guard had stopped for. A STOPPED straight line faces the obstacle, not the tree: never spray there.
        print('  %s: NOT spraying - the line was stopped by something in the way (%s); it would spray the obstacle'
              % (zone, res), flush=True)
    elif spray_ms > 0 and _spray_ok(n, zone):
        spray_here(n, min(spray_ms, 10000), zone)
    return rc_m


HOME_DONE_MM = 150.0   # = HOME_FIX_MAX_MM (defined further down): a HOME run ending further out did not get HOME


def _home_exit(n):
    """Exit code for a HOME run: 0 only if it ended within HOME_DONE_MM (review:
    a retrace of a run that started by a marker ended 929 mm out with exit 0)."""
    left = math.hypot(HOME_XY[0] - n.ap[0], HOME_XY[1] - n.ap[1])
    if left > HOME_DONE_MM:
        print('    NOT HOME: %.0f mm from it (limit %.0f)' % (left, HOME_DONE_MM))
        return 1
    return 0


def _marker_line(zone, res, left, limit=None):
    """THE line Cortex sprays on (2026-11-03). A FULL run that stopped short still
    exits 0 so Cortex retraces HOME - and Cortex then SPRAYED at HOME after a 'stop:
    lock' 1.7 m out. Reached = it arrived/docked AND ended within DIRECT_NEAR_MM."""
    if zone == 'HOME':
        return
    ok = res in ('arrived', 'docked', 'all legs driven') and left <= (DIRECT_NEAR_MM if limit is None else limit)
    print('MARKER %s %s %.0f mm (%s)' % (zone, 'REACHED' if ok else 'NOT-REACHED', left, res), flush=True)
    _MARKER_OK.append(bool(ok))


_MARKER_OK = []


CAM_FACE_ZONES = ('M1',)   # 2026-11-13 operator: "when it's docking at M1, I want it to turn to face the zone" - the
CAM_FACE_RMAX_MM = 650.0   # stored M1 point was only 2.7 deg off the nose, so it did not turn, but the real prop (palm +
CAM_FACE_BMAX_DEG = 35.0   # Puerto Rico flag) is not exactly there: face the prop the CAMERA sees in front instead
CAM_FACE_TOL_DEG = 1.0
CAM_FACE_BIAS_ZONE = {'M1': -3.0}   # 2026-11-17 18:37 operator: "M1 sprayed a couple degrees too much on M1's right side"
                                    # (aimed 84 incl. -5, faced 85.5 = ~4 right of the tree) - M1 back to -3
CAM_FACE_BIAS_DEG = -5.0   # 20:15 operator: "for Puerto Rico turn 2 degrees more right" (was -3). 2026-11-13 operator after M1 #55: "it should turn rightwards, 3 degrees more maybe, to face M1
                           # perfectly" (camera-to-body yaw is the LOOSE part of the mount calibration). - = more RIGHT


TREE_LOCK_MAX_MM = 150.0      # 2026-11-27: back to 150 - the M1 coord is pinned to the real tree (607,1818) so the dock detection is near it; 250 had let it chase the moved tree's stale reads
                              # the stored point - M1 #62 found it 83 mm off, the 23 mm sideways part was "under 25" and
                              # the arrival faced the stored point, 12 deg left of the tree, onto the red maple
TREE_ZONES = ('M1',)          # 2026-11-15 operator: "It didn't spray on the tree! the tree is a green orange tree, it
TREE_NEAR_MARKER_MM = 350.0   # sprayed on the rock!" - the biggest object within 650 mm was a ROCK. M1 = the ORANGE
                              # TREE (tree_detect: green leaves above the carpet holding a >= 25 mm orange fruit at the
                              # leaves' depth) within this of the stored M1 point. None = stay facing the M1 point.


def face_tree_with_camera(n, zone, zxy):
    """One capture at M1 -> tree_detect -> the orange tree nearest the stored M1 point -> its bearing, or None."""
    z, why = _camera_capture(n, '/tmp/fpms_m1_tree.npz', wait_s=4.0)
    if z is None:
        print('  FACE THE TREE (camera): %s - staying as faced (on the M1 point)' % why, flush=True)
        return None
    hit = tree_from_capture(n, z, zxy)
    if hit is None:
        print('  FACE THE TREE (camera): no orange tree within %.0f mm of the M1 point - staying as faced (on the '
              'M1 point)' % TREE_NEAR_MARKER_MM, flush=True)
        return None
    return hit[0]


def tree_from_capture(n, z, zxy):
    """(clump, arena x, arena y, mm from the stored point) of the orange tree nearest zxy (within TREE_NEAR_MARKER_MM),
    or None. Prints every green clump with its verdict."""
    import warnings
    import cv2 as _cv2
    import numpy as _np
    import tree_detect as _td
    bgr = z['color'] if str(z['color_encoding']) != 'rgb8' else _cv2.cvtColor(z['color'], _cv2.COLOR_RGB2BGR)
    D = z['depth'].astype(_np.float32)
    D[D == 0] = _np.nan
    with warnings.catch_warnings():
        warnings.simplefilter('ignore')
        dm = _np.nan_to_num(_np.nanmedian(D, 0) if D.ndim == 3 else D, nan=0).astype(_np.uint16)
    mount = json.load(open(os.path.expanduser('~/.fpms_camera_mount.json')))
    _, cs = _td.find(bgr, dm, z['color_K'], mount)
    x0, y0, h0 = n.ap
    near = []
    for c in cs:
        wx = x0 + c['r'] * math.cos(math.radians(h0 + c['b']))
        wy = y0 + c['r'] * math.sin(math.radians(h0 + c['b']))
        dm_ = math.hypot(wx - zxy[0], wy - zxy[1]) if zxy else 0.0
        print('    camera: %s %+.1f deg, %.0f mm, %.0f wide, fruit %d mm, %.0f mm from the M1 point - %s'
              % ('TREE' if c['tree'] else 'not a tree:', c['b'], c['r'], c['w'], c.get('fruit_mm', 0), dm_,
                 c['why']), flush=True)
        if c['tree'] and dm_ <= TREE_NEAR_MARKER_MM:
            near.append((dm_, c, wx, wy))
    if not near:
        return None
    dm_, c, wx, wy = min(near, key=lambda t: t[0])
    return c, wx, wy, dm_


MAPLE_CAPTURE_NEAR_MM = 500.0   # 2026-11-27: a camera-capture maple this far from the stored M3 point is ignored (the point is ~200 mm off the real maple, so generous)


def maple_from_capture(n, z, zxy):
    """('maple-cam', arena x, arena y, bearing from the nose, mm away, mm wide) of the RED MAPLE the camera finds in a
    deliberate still nearest the stored M3 point, or None. 2026-11-27 operator "use the coordinate and camera": with no
    homing lock the CENTRE faces the STORED point, which is ~200 mm off the real maple, so it under-curves. The nose is
    now roughly on the maple (in the camera's view) - this runs maple_detect on a fresh frame and refines onto the REAL
    maple (same mechanism as M1's FACE THE TREE)."""
    import warnings
    import cv2 as _cv2
    import numpy as _np
    import maple_detect as _md
    bgr = z['color'] if str(z['color_encoding']) != 'rgb8' else _cv2.cvtColor(z['color'], _cv2.COLOR_RGB2BGR)
    D = z['depth'].astype(_np.float32)
    D[D == 0] = _np.nan
    with warnings.catch_warnings():
        warnings.simplefilter('ignore')
        dm = _np.nan_to_num(_np.nanmedian(D, 0) if D.ndim == 3 else D, nan=0).astype(_np.uint16)
    mount = json.load(open(os.path.expanduser('~/.fpms_camera_mount.json')))
    best, cs = _md.find(bgr, dm, z['color_K'], mount)
    x0, y0, h0 = n.ap
    for c in cs:
        wx = x0 + c['r'] * math.cos(math.radians(h0 + c['b']))
        wy = y0 + c['r'] * math.sin(math.radians(h0 + c['b']))
        dm_ = math.hypot(wx - zxy[0], wy - zxy[1]) if zxy else 0.0
        print('    camera: %s %+.1f deg, %.0f mm, %.0f wide, %.0f mm from the M3 point - %s'
              % ('MAPLE' if c['maple'] else 'not a maple:', c['b'], c['r'], c['w'], dm_, c['why']), flush=True)
    if best is None:
        return None
    wx = x0 + best['r'] * math.cos(math.radians(h0 + best['b']))
    wy = y0 + best['r'] * math.sin(math.radians(h0 + best['b']))
    dm_ = math.hypot(wx - zxy[0], wy - zxy[1]) if zxy else 0.0
    if zxy and dm_ > MAPLE_CAPTURE_NEAR_MM:
        print('    camera: nearest maple %.0f mm from the M3 point (> %.0f) - ignoring' % (dm_, MAPLE_CAPTURE_NEAR_MM), flush=True)
        return None
    return ('maple-cam', wx, wy, best['b'], best['r'], best['w'])


def face_prop_with_camera(n, zone, zxy=None):
    """At M1: turn onto the ORANGE TREE the camera finds near the stored M1 point (face_tree_with_camera); other
    zones: the nearest prop-sized object the depth camera sees ahead (within CAM_FACE_RMAX_MM and
    +-CAM_FACE_BMAX_DEG). Recorded as a turn so the way home undoes it. Nothing seen = stay as faced."""
    if zone in TREE_ZONES:
        try:
            best = face_tree_with_camera(n, zone, zxy)
        except Exception as ex:                        # noqa: BLE001
            print('  FACE THE TREE (camera): error %s - staying as faced (on the M1 point)' % ex, flush=True)
            best = None
        if best is None:
            return
        e = float(best['b']) + CAM_FACE_BIAS_DEG
        print('  FACE THE TREE (camera): the orange tree %.0f mm away, %.0f wide, %+.1f deg from the nose -> turn %+.1f '
              '(incl. the operator\'s %+.0f)' % (best['r'], best['w'], best['b'], e, CAM_FACE_BIAS_DEG), flush=True)
        if abs(e) <= CAM_FACE_TOL_DEG:
            print('    facing it', flush=True)
            return
        x0, y0, h0 = n.ap
        if abs(e) > RUN_IN_TOL:
            rw, rerr = n.turn_to(wrap(n.ap[2] + e))
            print('    turned to %.0f deg, residual %+.1f' % (rw, rerr), flush=True)
        else:
            got = micro_turn(n, e)
            print('    micro turn %+.1f deg (asked %+.1f)' % (got, e), flush=True)
        record_turn(x0, y0, h0, n.ap[2])
        return
    _cam_objs_listen(n)
    best, t = None, time.time()
    while time.time() - t < 2.5 and best is None:
        objs, ts = getattr(n, 'cam_objs', None), getattr(n, 'cam_objs_t', 0.0)
        if objs and time.time() - ts < 0.8:
            c = [o for o in objs if o.get('r', 1e9) <= CAM_FACE_RMAX_MM and abs(o.get('b', 99.0)) <= CAM_FACE_BMAX_DEG]
            if c:
                best = max(c, key=lambda o: o.get('px', 0))
        time.sleep(0.1)
    if best is None:
        print('  FACE THE PROP (camera): nothing prop-sized within %.0f mm / +-%.0f deg - staying as faced'
              % (CAM_FACE_RMAX_MM, CAM_FACE_BMAX_DEG), flush=True)
        return
    e = float(best['b']) + CAM_FACE_BIAS_DEG
    print('  FACE THE PROP (camera): %s prop %.0f mm away, %.0f wide, %+.1f deg from the nose -> turn %+.1f (incl. the '
          'operator\'s %+.0f)' % (zone, best['r'], best.get('w', 0), best['b'], e, CAM_FACE_BIAS_DEG), flush=True)
    if abs(e) <= CAM_FACE_TOL_DEG:
        print('    facing it', flush=True)
        return
    x0, y0, h0 = n.ap
    if abs(e) > RUN_IN_TOL:
        rw, rerr = n.turn_to(wrap(n.ap[2] + e))
        print('    turned to %.0f deg, residual %+.1f' % (rw, rerr), flush=True)
    else:
        got = micro_turn(n, e)                         # a few degrees: the proven small turn, not skipped
        print('    micro turn %+.1f deg (asked %+.1f)' % (got, e), flush=True)
    record_turn(x0, y0, h0, n.ap[2])


def evac_announce(zone):
    """OPERATOR 2026-11-13: at each zone, once it arrives and is spraying, say "Residents of M3/M1, please evacuate
    the area" in both languages (clips evac_m1_en/es, evac_m3_en/es on the rover's speaker, UDP 8796)."""
    if zone not in ('M1', 'M3'):
        return
    try:
        import socket as _sk
        u = _sk.socket(_sk.AF_INET, _sk.SOCK_DGRAM)
        u.sendto(('evac_%s_en' % zone.lower()).encode(), ('127.0.0.1', 8796))
        u.sendto(('queue evac_%s_es' % zone.lower()).encode(), ('127.0.0.1', 8796))
        # 2026-11-16 operator: "Instead of saying residents please evacuate area, say: community members, there's a
        # potential wildfire threat, we are here to help" - the evac_m1/m3 clips were re-made with that line (EN + ES)
        print('  ANNOUNCE at %s: "Community members, there\'s a potential wildfire threat. We are here to help." (EN + ES)'
              % {'M3': 'Ontario, Agawa', 'M1': 'Puerto Rico, Ponce'}.get(zone, zone), flush=True)
    except Exception as e:                             # noqa: BLE001
        print('  announce failed: %s' % e, flush=True)


SPRAY_ALWAYS_ZONES = ('M1',)   # 2026-11-30 operator: "add to M1, even if its wrong" - M1 sprays at the end of its drive
                               # even when NOT-REACHED / WRONG BOX (the spray test sprayed; the zone runs skipped it)
SPRAY_ALWAYS_MIN_MM = 300.0    # ...but only once it has driven off HOME: a run that never left HOME does not spray there


def _spray_ok(n, zone):
    """Spray at the end of a marker drive? REACHED as before; SPRAY_ALWAYS_ZONES even when not; never after a STOP."""
    if getattr(n, 'stop_req', False):
        return False
    if _MARKER_OK and _MARKER_OK[-1]:
        return True
    if zone in SPRAY_ALWAYS_ZONES:
        p = n.ap
        off = math.hypot(p[0] - HOME_XY[0], p[1] - HOME_XY[1]) if p is not None else 0.0
        if off >= SPRAY_ALWAYS_MIN_MM:
            print('  %s NOT reached - SPRAYING ANYWAY (operator 2026-11-30: "add to M1, even if its wrong"), %.0f mm from HOME'
                  % (zone, off), flush=True)
            return True
        print('  %s NOT reached and only %.0f mm from HOME - not spraying at HOME' % (zone, off), flush=True)
    return False


SPRAY_SHAKE_MS, SPRAY_SHAKE_HZ = 1000, 50   # 2026-11-23: fw v10 SHAKE before the spray (0 = off)
SPRAY_SHAKE_ZONES = ('M3',)


def spray_here(n, ms, zone=None):
    """SPRAY AT THE MARKER FROM THIS PROCESS (2026-11-12, operator: "sat there 8 seconds, then sprayed ... it should be
    faster"): Cortex's own spray cold-started ssh + Python + ROS (~5 s parked). Same pump protocol as Cortex's
    _SPRAY_PY; prints the SPRAY_RESULT line Cortex reads."""
    seen = []
    n.create_subscription(String, '/fpms/pump/state', lambda m_: seen.append(m_.data), 10)
    pub = n.create_publisher(String, '/fpms/pump/cmd', 10)
    res = {'subs': 0, 'on': False, 'off': None, 'ran_ms': None, 'refused': None, 'in_leg': True}
    t0 = time.time()
    while pub.get_subscription_count() == 0 and time.time() - t0 < 3.0:
        time.sleep(0.05)
    res['subs'] = pub.get_subscription_count()
    time.sleep(0.3)
    evac_announce(zone)
    if SPRAY_SHAKE_MS > 0 and zone in SPRAY_SHAKE_ZONES:
        # 2026-11-23 (operator chose "Add SHAKE before the spray"): the 23:46 spray was silent with the board ON 7.56 s -
        # the pump had stuck while the rover was off. The board PWMs the pin first to shake the rotor loose.
        print('  SHAKE the spray pump %d ms at %d Hz before spraying' % (SPRAY_SHAKE_MS, SPRAY_SHAKE_HZ), flush=True)
        pub.publish(String(data='SHAKE SPRAY %d %d' % (SPRAY_SHAKE_MS, SPRAY_SHAKE_HZ)))
        time.sleep(SPRAY_SHAKE_MS / 1000.0 + 0.4)
    print('  SPRAY %d ms at the marker (in this run - no extra start-up)' % ms, flush=True)
    pub.publish(String(data='SPRAY %d' % ms))
    t2 = time.time()
    while time.time() - t2 < ms / 1000.0 + 4.0 and res['off'] is None and res['refused'] is None:
        time.sleep(0.05)
        while seen:
            try:
                d = json.loads(seen.pop(0))
            except Exception:
                continue
            if d.get('ok') is False:
                res['refused'] = d.get('why')
            elif d.get('pump') == 'SPRAY' and d.get('on'):
                res['on'] = True
            elif d.get('pump') == 'SPRAY' and res['on']:
                res['off'], res['ran_ms'] = d.get('why'), d.get('ms')
    res['secs'] = round(time.time() - t0, 1)
    print('SPRAY_RESULT ' + json.dumps(res), flush=True)
    return res


def _m3_spray_backoff(n, lock, zxy):
    """2026-11-20 (operator: "went 150mm too close to M3"): after centring, back straight off until the maple is
    M3_SPRAY_RANGE_MM from the scanner. REACHED stays judged where it docked (n.reach_ap)."""
    q = n.ap
    n.reach_ap = (q[0], q[1], q[2])
    if not M3_SPRAY_BACKOFF:
        print('  M3 STAND-OFF: NOT backing up (operator 2026-11-24: should NOT move backwards) - spraying where it stopped', flush=True)
        return
    ref = lock if lock is not None else (zxy[0], zxy[1])
    rng = None
    for _k in range(3):                               # a camera detection newer than the last turn
        time.sleep(0.6)
        try:
            cs = [c for c in _home_candidates(n, ref, n.ap) if math.hypot(c[1] - ref[0], c[2] - ref[1]) <= MAPLE_FIRST_R_MM]
        except Exception as e:
            print('  M3 STAND-OFF: no maple range (%s)' % e)
            cs = []
        if cs:
            rng = min(float(c[4]) for c in cs)
            break
    back = M3_BACKOFF_DEFAULT_MM if rng is None else max(0.0, min(M3_BACKOFF_MAX_MM, M3_SPRAY_RANGE_MM - rng))
    print('  M3 STAND-OFF (operator 2026-11-20: "150mm too close"): the maple is %s from the scanner - %s'
          % ('%.0f mm' % rng if rng is not None else 'not measured',
             'backing %.0f mm to spray from ~%.0f' % (back, M3_SPRAY_RANGE_MM if rng is not None else -1) if back >= 15.0
             else 'already far enough'), flush=True)
    if back < 15.0:
        return
    x0, y0 = n.ap[0], n.ap[1]
    got = _straight(n, max(20.0, back - M3_BACKOFF_COAST_MM), False)
    record_back(x0, y0, n.ap[0], n.ap[1])
    print('    backed %.0f mm (asked %.0f)' % (got, back), flush=True)


def _place_from_trees(n, apply, before_apply=None, early=None):
    """2026-11-21 (operator: "Make it placement proof ... it should use the objects on M3, M1"): where does the rover
    stand? From the TREES (place_trees.py: camera - the orange tree's bearing + range, the maple's bearing), not the
    room. apply: tell the pose node "at x y h" and wait until it has taken it. -> (ok, why)"""
    import place_trees as _pt
    from std_msgs.msg import String as _Str
    prior = tuple(n.ap)
    def _cap(pth):
        t = (early or {}).pop('t', None)
        if t is not None:                                # the frame captured at the start (2026-11-21)
            t.join(10.0)
            r = early.pop('z', None)
            if r is not None and r[0] is not None:
                return r
        return _camera_capture(n, pth, wait_s=6.0)
    res = _pt.place(n, prior, log=lambda s: print(s, flush=True), cap=_cap)
    if not res.get('ok'):
        return False, res.get('why')
    d = math.hypot(res['x'] - prior[0], res['y'] - prior[1])
    dh = wrap(res['h'] - prior[2])
    print('  PLACED from the trees: (%.0f, %.0f) hdg %.1f - %.0f mm / %+.1f deg from the pose it had | %s'
          % (res['x'], res['y'], res['h'], d, dh, res['why']), flush=True)
    if d < _pt.APPLY_MIN_MM and abs(dh) < _pt.APPLY_MIN_DEG:
        return True, 'the pose already agrees with the trees'
    n._dry_place = (res['x'], res['y'], res['h'])          # 2026-11-21 evening: a dry run plans from it (main)
    if not apply:
        return True, 'dry run - the pose is NOT changed (a --go run would place it at (%.0f, %.0f) %.1f)' % (
            res['x'], res['y'], res['h'])
    if before_apply is not None:
        before_apply()                                   # 2026-11-21: the parallel survey finishes before the pose jumps
    pub = n.create_publisher(_Str, '/fpms/pose/reset', 5)
    t0 = time.time()
    while pub.get_subscription_count() == 0 and time.time() - t0 < 3.0:
        time.sleep(0.05)
    pub.publish(_Str(data='at %.1f %.1f %.2f' % (res['x'], res['y'], res['h'])))
    ok = False
    while time.time() - t0 < 10.0:
        time.sleep(0.2)
        q = n.ap
        if q is not None and math.hypot(q[0] - res['x'], q[1] - res['y']) < 25.0 and abs(wrap(q[2] - res['h'])) < 1.5:
            ok = True
            break
    n.destroy_publisher(pub)
    return ok, ('the pose node took (%.0f, %.0f) %.1f' % (res['x'], res['y'], res['h']) if ok
                else 'the pose node did not take the placement')


def _marker_exit(zone, zxy, n, res):
    ap = getattr(n, 'reach_ap', None) or n.ap       # 2026-11-20: where it docked, before M3's spray stand-off
    lk = getattr(n, 'home_lock', None) if zone in LIVE_HOME_ZONES else None
    if lk is not None:
        # SECOND GUARD (2026-11-06, after M3 #63 drove to the M1 box and sprayed it): a locked box next to ANOTHER
        # zone is that zone's box - never REACHED, so Cortex does not spray; it still retraces HOME.
        near = min([math.hypot(lk[0] - z[0], lk[1] - z[1]) for z in _other_zones(zxy)] or [1e9])
        if near <= LIVE_HOME_OTHER_ZONE_MM:
            print('    WRONG BOX: the locked box (%.0f, %.0f) is %.0f mm from ANOTHER zone - it is not %s; no spray'
                  % (lk[0], lk[1], near, zone), flush=True)
            res = 'WRONG BOX - next to another zone'
        z0 = zxy
        zxy = lk                                  # REACHED is measured to the LOCKED box (2026-11-04)
        if res == 'docked' and math.hypot(z0[0] - ap[0], z0[1] - ap[1]) <= DIRECT_NEAR_MM \
                and math.hypot(z0[0] - ap[0], z0[1] - ap[1]) < math.hypot(lk[0] - ap[0], lk[1] - ap[1]):
            # 2026-11-16 M3 #107: DOCKED on the LiDAR 117 mm from the maple, 310 mm from M3's point - but measured to a
            # wrong lock (651 mm) it was NOT-REACHED: no spray, no announcement. Docked within DIRECT_NEAR of the stored
            # point is reached (the WRONG BOX guard above still applies to the lock).
            print('    REACHED by the dock: %.0f mm from %s\'s point (the lock is %.0f mm away)'
                  % (math.hypot(z0[0] - ap[0], z0[1] - ap[1]), zone, math.hypot(lk[0] - ap[0], lk[1] - ap[1])))
            zxy = z0
    """Exit code for a marker leg: a CHAINED leg that stopped further than
    DIRECT_NEAR_MM from its marker is not done (review: Cortex logged 'M1 done'
    800 mm out). Unchained FULL runs keep 0 so Cortex still retraces HOME."""
    left = math.hypot(zxy[0] - ap[0], zxy[1] - ap[1])
    if n.ap is not None:
        # REACHED at whichever is NEARER the marker - the dock point OR where it actually ended. With M3's spray
        # stand-off off (operator 2026-11-24: don't back up) the rover HOMES CLOSER than the dock, so judging only at the
        # (further) dock point false-failed a centred M3 by 35 mm (2026-11-27: dock 655, final 523, limit 620 -> no spray).
        left = min(left, math.hypot(zxy[0] - n.ap[0], zxy[1] - n.ap[1]))
    # the LOCKED box/tree is measured from its face: the stand-off + 100 still counts as reached (tree = 250, maple = 520)
    _reach = (TREE_STANDOFF_MM if _tree_homing(zxy) else LIVE_HOME_STANDOFF_MM) + 100.0
    _marker_line(zone, res, left, max(DIRECT_NEAR_MM, _reach) if lk is not None else None)
    if '--chain' in sys.argv and zone != 'HOME' and left > DIRECT_NEAR_MM:
        print('    %s NOT reached: %s, %.0f mm from it (limit %.0f)' % (zone, res, left, DIRECT_NEAR_MM))
        return 1
    return 0


def zone_plan(zone, zxy, s1, obs, obs_legs):
    """main()'s decision for a marker zone from start pose s1 - pinned goal, else
    the sweep, with its first turn checked, else straight legs. (mode, plan) or
    (None, why)."""
    pk, why = pinned_goal_site(zone, zxy, s1, obs)
    if pk is None:
        pk = pick_reachable_goal(zxy, s1, obs)
        if pk is None:
            legs, lwhy = plan_legs(zone, zxy, s1, obs_legs)      # the fallback main() uses
            return ('legs', legs) if legs is not None else (None, 'no smooth goal (%s); legs: %s' % (why, lwhy))
    ri = run_in_target(pk[3], s1)
    if pivot_air((s1[0], s1[1]), s1[2], _obs_np(obs_legs), ri) < turn_air_needed(s1[2], ri):
        legs, lwhy = plan_legs(zone, zxy, s1, obs_legs)
        return ('legs', legs) if legs is not None else (None, 'the first turn is not clear; legs: %s' % lwhy)
    return 'smooth', pk


DEPART_BACK1 = (150.0, 250.0, 350.0)
DEPART_TURN = (0.0, -15.0, 15.0, -30.0, 30.0, -45.0, 45.0, -60.0, 60.0)
DEPART_BACK2 = (0.0, 150.0, 300.0, 450.0)


def choose_departure(p, zone, zxy, obs, obs_legs):
    """Leave a marker before planning HOME: back off d1 straight, turn in place
    by t, back off d2 straight. A single straight back-off runs on ONE line -
    from the M3 stops it heads between M1 and M2 and gets boxed in (offline:
    30 of 61 trips). Each step is checked (strip behind clear and on the
    carpet, turn over its swept body) and the HOME route from the end must
    exist; the least total motion wins. (moves, end_pose, why)."""
    o = _obs_np(obs_legs)
    best = None
    why = 'no departure tried'
    for d1 in DEPART_BACK1:
        h0 = math.radians(p[2])
        e1 = (p[0] - d1 * math.cos(h0), p[1] - d1 * math.sin(h0), p[2])
        if not leg_on_mat((e1[0], e1[1]), (p[0], p[1])) or backoff_air(p, d1, o) < LEG_AIR:
            why = 'backing off %.0f mm is not clear' % d1
            break
        for t in DEPART_TURN:
            h1 = wrap(p[2] + t)
            if t and pivot_air((e1[0], e1[1]), p[2], o, h1) < turn_air_needed(p[2], h1):
                continue
            for d2 in DEPART_BACK2:
                if t == 0.0 and d2 > 0.0:
                    continue                  # same line as a longer d1
                cost = d1 + d2 + abs(t) * 3.0     # ~3 mm of travel per degree
                if best is not None and cost >= best[0]:
                    continue
                h1r = math.radians(h1)
                e2 = (e1[0] - d2 * math.cos(h1r), e1[1] - d2 * math.sin(h1r), h1)
                if d2 and (not leg_on_mat((e2[0], e2[1]), (e1[0], e1[1]))
                           or backoff_air(e1[:2] + (h1,), d2, o) < LEG_AIR):
                    continue
                mode, res = home_plan(zone, zxy, e2, obs, obs_legs)
                if mode is None:
                    why = 'from (%.0f, %.0f): %s' % (e2[0], e2[1], res)
                    continue
                moves = [('back', d1)] + ([('turn', h1)] if t else []) + ([('back', d2)] if d2 else [])
                best = (cost, moves, e2, mode)
    if best is None:
        return None, None, why
    return best[1], best[2], '%s, then a %s route' % (
        ', '.join(('back %.0f mm' % v) if k == 'back' else ('turn to %.0f deg' % v) for k, v in best[1]), best[3])


FALLBACK_BACK_MAX = 350.0      # 2026-12-02 step 6: the plain straight back-off when no checked departure exists
FALLBACK_BACK_STEP = 50.0


def _fallback_backoff(p, obs_legs):
    """2026-12-02 step 6: the longest straight back-off (FALLBACK_BACK_STEP steps, <= FALLBACK_BACK_MAX) whose end
    stays on the carpet and whose strip behind keeps LEG_AIR from every point. 0.0 if not even one step is clear."""
    o = _obs_np(obs_legs)
    h = math.radians(p[2])
    best, d = 0.0, FALLBACK_BACK_STEP
    while d <= FALLBACK_BACK_MAX + 1e-6:
        end = (p[0] - d * math.cos(h), p[1] - d * math.sin(h))
        if not leg_on_mat(end, (p[0], p[1])) or backoff_air(p, d, o) < LEG_AIR:
            break
        best, d = d, d + FALLBACK_BACK_STEP
    return best


def choose_backoff(p, zone, zxy, obs, obs_legs):
    """Shortest back-off (BACKOFF_STEPS) from which home_plan succeeds, with the
    reversing strip clear and on the carpet. (dist, start_pose, why)."""
    o = _obs_np(obs_legs)
    h = math.radians(p[2])
    why = 'no back-off tried'
    for d in BACKOFF_STEPS:
        end = (p[0] - d * math.cos(h), p[1] - d * math.sin(h))
        if not leg_on_mat(end, (p[0], p[1])):
            return None, None, 'backing off %.0f mm would leave the carpet (%s)' % (d, why)
        if backoff_air(p, d, o) < LEG_AIR:
            return None, None, 'something is behind: backing off %.0f mm is not clear (%s)' % (d, why)
        s1 = (end[0], end[1], p[2])
        mode, res = home_plan(zone, zxy, s1, obs, obs_legs)
        if mode is not None:
            return d, s1, 'from %.0f mm back: %s route' % (d, mode)
        why = 'from %.0f mm back: %s' % (d, res)
    return None, None, why


def report_home(n, p):
    """HOME relative to the rover (distance, bearing, angle off the nose) and
    the absolute pose: printed and published on /fpms/home_rel."""
    dx, dy = HOME_XY[0] - p[0], HOME_XY[1] - p[1]
    d = math.hypot(dx, dy)
    brg = math.degrees(math.atan2(dy, dx))
    off = wrap(brg - p[2])
    print('    pose (%.0f, %.0f) hdg %.0f | HOME %.0f mm away, bearing %.0f, %+.0f off the nose'
          % (p[0], p[1], p[2], d, brg, off))
    try:
        m = String()
        m.data = json.dumps({'x_mm': round(p[0], 1), 'y_mm': round(p[1], 1),
                             'h_deg': round(p[2], 1), 'home_mm': round(d, 1),
                             'home_bearing_deg': round(brg, 1), 'home_off_nose_deg': round(off, 1),
                             'home_dx_mm': round(dx, 1), 'home_dy_mm': round(dy, 1)})
        n.pub_rel.publish(m)
    except Exception:
        pass


IMU_SQUARE = True            # 2026-11-17 operator: "use IMU to straighten itself on home" - the HOME square-up turns
                             # are closed on the board's fused yaw (imu_turn_by), judged on the settled pose
HOMING_DEADBAND_MM = 35.0     # 2026-11-18 operator: "tweaking at the zone, too long to readjust" - the homing goal moved
HOMING_FREEZE_MM = 150.0      # every cycle with the noisy box estimate; now only for a real change, and never in the last 150 mm
SQUARE_TRIES = 3             # M3 #3: the undo turn got +25 of +39 deg and the
                             # square-up +10 of +16 - the turn stalls, so try again


def imu_turn_by(n, deg, label=''):
    """A turn CLOSED ON THE BOARD IMU (operator 2026-11-17: "use IMU to straighten itself on home"): StrongTurnR1 measured
    on the board's fused yaw (/odom ~20 Hz) - the raw gyro under-counts the fast board-spin turns. Falls back to turn_to's
    raw gyro without /odom. Returns the degrees turned by the IMU."""
    y0 = n.fused_yaw() if hasattr(n, 'fused_yaw') else None
    if y0 is None:
        if abs(deg) <= RUN_IN_TOL:                       # audit E: turn_to skips <= RUN_IN_TOL - the gentle micro turn
            return micro_turn(n, deg)
        rw, rerr = n.turn_to(wrap(n.ap[2] + deg))
        return deg - rerr
    n.stop()
    ok, got, why = StrongTurnR1(n, lambda: (None if n.fused_yaw() is None else wrap(n.fused_yaw() - y0)),
                                log=lambda t: print(t, flush=True)).by(deg, label)
    print('    board-IMU turn %+.1f: turned %+.1f (%s)' % (deg, got, why), flush=True)
    return got


def _square_up(n, o, why=''):
    """Turn in place to HOME_FACE until within RUN_IN_TOL, up to SQUARE_TRIES."""
    for k in range(SQUARE_TRIES):
        p = n.ap
        if k and abs(wrap(HOME_FACE - p[2])) <= RUN_IN_TOL:
            return
        need = turn_air_needed(p[2], HOME_FACE)
        air = pivot_air((p[0], p[1]), p[2], o, HOME_FACE)
        print('\n  --- square up at HOME%s: turn %+.0f deg to face %.0f (swept air %.0f, needs %.0f) ---'
              % (why if not k else ' (try %d)' % (k + 1), wrap(HOME_FACE - p[2]), HOME_FACE, air, need))
        if air < need:
            print('    NOT turning: the swept body would come within %.0f mm of something' % air)
            return
        if IMU_SQUARE:
            imu_turn_by(n, wrap(HOME_FACE - p[2]), 'square up at HOME')
            settle_after_turn(n, 'square-up')             # 2026-11-18: a FRESH pose before judging (1 s read the pre-turn
            rerr = wrap(HOME_FACE - n.ap[2])              # pose -> -8/+6/-7 rocking at HOME; Rover 2's 11-15 lesson)
            print('    on the board IMU: now %+.1f deg off %.0f' % (-rerr, HOME_FACE))
        else:
            rw, rerr = n.turn_to(HOME_FACE)
            print('    aimed to %.0f deg, residual %+.1f deg' % (rw, rerr))
        if abs(rerr) <= RUN_IN_TOL:
            return


def finish_home(n, obs):
    """At HOME: square up (retrying a stalled turn), close the along-heading
    error, square up again if that straight move turned it, then report the
    final absolute pose and its error to HOME."""
    if '--then-refill' in sys.argv:
        # 2026-12-03 operator "when rover 1 is near home after M1, it doesn't wait, it immediately goes to water refill"
        # -> "Skip the stop at HOME": Cortex passes --then-refill only when the water refill comes next. The refill
        # (--near-home) turns ABSOLUTELY to the bowl from whatever heading this leaves, and ends on HOME facing 90 - so
        # the square-up / close-on-HOME here would only be undone by the refill's first turn. Cortex squares up with a
        # plain HOME leg if that refill does not start.
        p = n.ap
        print('  HOME: near HOME - NOT squaring up (--then-refill, operator 2026-12-03): the water refill turns straight '
              'to the bowl from here and ends on HOME facing %.0f' % HOME_FACE, flush=True)
        print('  HOME: final pose (%.0f, %.0f) hdg %.1f = %+.0f mm x, %+.0f mm y, %+.1f deg from HOME (186, 245, 90)'
              % (p[0], p[1], p[2], p[0] - HOME_XY[0], p[1] - HOME_XY[1], wrap(p[2] - HOME_FACE)))
        report_home(n, p)
        return
    o = _obs_np(obs)
    _square_up(n, o)
    time.sleep(0.5)
    home_correct(n)
    if abs(wrap(n.ap[2] - HOME_FACE)) > RUN_IN_TOL:
        _square_up(n, o, ' again - the straight move turned it %+.1f deg' % wrap(n.ap[2] - HOME_FACE))
        time.sleep(0.5)
        home_correct(n)
    # LAST: the heading to within HOME_MICRO_TOL (the proven turn above skips anything under RUN_IN_TOL)
    # 2026-11-21 evening (M3 18:20 HOME, then the refill "overcurved by 10 degrees"): a micro turn RIGHT sat 0.9 s on the
    # carpet, then SPRANG BACK +9.5 deg LEFT when it stopped (raw gyro 22 deg/s, no motor command) - and this loop then
    # broke out (error over RUN_IN_TOL + 1) and left the rover 10.7 deg off; the refill turns to an absolute heading, so
    # it turned 91 instead of 80. Now an error that big gets the board-IMU square-up again (bounded).
    big = 0
    for k in range(HOME_MICRO_TRIES + HOME_RESQUARE_TRIES):
        time.sleep(1.0)                                  # the pose settles after the last move
        err = wrap(HOME_FACE - n.ap[2])
        if abs(err) <= HOME_MICRO_TOL:
            break
        if abs(err) > RUN_IN_TOL + 1.0:
            if big >= HOME_RESQUARE_TRIES:
                print('  HOME: still %+.1f deg off 90 after %d re-square(s) - left here' % (-err, big))
                break
            big += 1
            _square_up(n, o, ' again - %+.1f deg off 90 after a micro turn (it sprang back)' % -err)
            continue
        got = micro_turn(n, err)
        print('  --- square up at HOME (fine %d): %+.1f deg off 90 -> micro turn, gyro turned %+.1f ---' % (k + 1, -err, got))
    p = n.ap
    print('  HOME: final pose (%.0f, %.0f) hdg %.1f = %+.0f mm x, %+.0f mm y, %+.1f deg from HOME (186, 245, 90)'
          % (p[0], p[1], p[2], p[0] - HOME_XY[0], p[1] - HOME_XY[1], wrap(p[2] - HOME_FACE)))
    report_home(n, p)


# CLOSE ON HOME (2026-10-23 proof checks). The square-up and the undo turn
# leave the rover short of HOME along its heading: the reverse drive counts as
# arrived at ARRIVE (45 mm) and a left turn in place slides it ~2 mm/deg
# BACKWARDS (+36 deg moved it 80 mm, run M1 #2), so a sensor mission ended
# 85-96 mm out and the 60 mm start gate refused the next one. Facing the arena
# at HOME, the along-heading error is closed by a straight move measured on the
# pose. NOT pulses: creep.py's 0.22 m/s x 0.12 s pulses moved ~1 mm each here
# (M1 #3, stick-slip). back_off() at 0.12 m/s does move from rest and
# overshot by 27 and 35 mm (planned 150 and 300), so the move stops
# CORR_COAST_MM early and is measured again standing still. Sideways error is
# reported, not driven.
HOME_TOL_MM = 25.0          # along-heading error left on HOME
HOME_FIX_MAX_MM = 150.0     # further than this from HOME is not a correction ...
HOME_FIX_ALONG_MAX_MM = 300.0   # ... unless it is mostly FRONT-BACK (2026-11-15: M1 ended 173 mm short along the heading,
HOME_FIX_SIDE_MAX_MM = 120.0    # 29 sideways, and stayed there) - the refill's END AT HOME rule
HOME_MOVES_MAX = 3
CORR_V_BACK = BACKOFF_V     # 0.12, the back_off() speed behind those overshoots
CORR_V_FWD = V_MIN_CURVE    # 0.14, clear of the ~0.10 forward stall
CORR_COAST_MM = 25.0        # the rover keeps going this far after the command stops


def _corridor_clear(n, fwd, reach_mm):
    """No return in the body-wide corridor from the bumper (fwd) or the tail
    out to reach_mm beyond it - back_off()'s test, either way round."""
    sc = n.sc
    if sc is None:
        return False, 'no scan'
    hits, near = 0, None
    for k, r in enumerate(sc.ranges):
        if not (math.isfinite(r) and 0.0 < r < sc.range_max):
            continue
        a = sc.angle_min + k * sc.angle_increment + math.radians(LASER_YAW)
        f, l = r * 1000.0 * math.cos(a), r * 1000.0 * math.sin(a)
        lo, hi = (BODY_FRONT, BODY_FRONT + reach_mm) if fwd else (-(BODY_BACK + reach_mm), -BODY_BACK)
        if lo <= f <= hi and abs(l) < sf.GUARD_HALF:
            hits += 1
            near = abs(f) if near is None else min(near, abs(f))
    if hits >= sf.GUARD_PTS:
        return False, 'something %.0f mm %s the scanner' % (near, 'ahead of' if fwd else 'behind')
    return True, ''


def _straight(n, dist_mm, fwd):
    """Drive straight until the pose has moved dist_mm, stopping early for
    anything in the corridor ahead of the bumper / behind the tail."""
    x0, y0 = n.ap[0], n.ap[1]
    v = CORR_V_FWD if fwd else CORR_V_BACK

    def odo():
        op = getattr(n, 'op', None)
        return op if (op is not None and time.time() - getattr(n, 'op_t', 0.0) < 0.3) else None
    o0 = odo()

    def moved():
        o = odo()
        if o0 is not None and o is not None:      # the encoders: no lag
            return math.hypot(o[0] - o0[0], o[1] - o0[1])
        return math.hypot(n.ap[0] - x0, n.ap[1] - y0)
    t0, last, run = time.time(), None, 0
    # +1.5 s for the breakaway, no more: M3 #3 asked for 50 mm and lurched 169
    while time.time() - t0 < dist_mm / (v * 1000.0) + 1.5:
        if moved() >= dist_mm:
            break
        sc = n.sc
        st = getattr(getattr(sc, 'header', None), 'stamp', None)
        if sc is not None and st != last:
            last = st
            ok, why = _corridor_clear(n, fwd, 100.0)
            run = 0 if ok else run + 1
            if run >= sf.GUARD_SCANS:
                print('    STOP: %s' % why)
                break
        tw = Twist()
        tw.linear.x = v if fwd else -v
        n.pub.publish(tw)
        time.sleep(CMD_DT)
    n.stop()
    time.sleep(TURN_SETTLE_S)
    return math.hypot(n.ap[0] - x0, n.ap[1] - y0)


def home_correct(n):
    """Straight forward or back until HOME is within HOME_TOL_MM along the
    heading. Never more than HOME_FIX_MAX_MM, never on a bad lock, never into
    anything the scan sees, and it gives up if it starts hunting."""
    flips, last_sign = 0, None
    for k in range(HOME_MOVES_MAX + 1):
        p = n.ap
        h = math.radians(p[2])
        ex, ey = HOME_XY[0] - p[0], HOME_XY[1] - p[1]
        along = ex * math.cos(h) + ey * math.sin(h)
        side = -ex * math.sin(h) + ey * math.cos(h)
        if k == 0:
            print('\n  --- close on HOME: %+.0f mm along the heading, %+.0f mm sideways ---'
                  % (along, side))
            # the square-up just turned in place: no fix while spinning (the pose
            # node, 2026-10-25) left no score, and this refused "no lidar_pose_score"
            # with HOME 79 mm off (19:14). Catch up, then measure again.
            settle_after_turn(n, 'before closing on HOME')
            p = n.ap
            h = math.radians(p[2])
            ex, ey = HOME_XY[0] - p[0], HOME_XY[1] - p[1]
            along = ex * math.cos(h) + ey * math.sin(h)
            side = -ex * math.sin(h) + ey * math.cos(h)
            print('    now %+.0f mm along the heading, %+.0f mm sideways' % (along, side))
            if math.hypot(ex, ey) > HOME_FIX_MAX_MM and not (abs(along) <= HOME_FIX_ALONG_MAX_MM
                                                             and abs(side) <= HOME_FIX_SIDE_MAX_MM):
                print('    NOT correcting: %.0f mm from HOME is not a correction'
                      % math.hypot(ex, ey))
                return
        if abs(along) <= HOME_TOL_MM:
            print('    on HOME: %+.0f mm along the heading after %d move(s)' % (along, k))
            return
        sign = 1 if along > 0 else -1
        if last_sign is not None and sign != last_sign:
            flips += 1
            # IT OVERSHOT (stick-slip lurch): one move back only if it is well
            # off - M3 #21 went 212 forward, then back, then back: "tweaking"
            if flips >= 2 or abs(along) <= 2.0 * HOME_TOL_MM:
                print('    it overshot; %+.0f mm left - leaving it there rather than chasing' % along)
                return
        last_sign = sign
        if k == HOME_MOVES_MAX:
            print('    stopped after %d moves, %+.0f mm left' % (k, along))
            return
        bad, t_w = n.lock_bad(LEG_SCORE_MIN, False), time.time()
        while bad and time.time() - t_w < START_WAIT_S:
            time.sleep(0.1)
            bad = n.lock_bad(LEG_SCORE_MIN, False)
        if bad:
            print('    NOT correcting: %s' % bad)
            return
        ok, why = _corridor_clear(n, sign > 0, abs(along) + 60.0)
        if not ok:
            print('    NOT correcting: %s' % why)
            return
        want = max(10.0, abs(along) - CORR_COAST_MM)
        got = _straight(n, want, sign > 0)
        print('    move %d: %s %.0f mm (stop at %.0f), moved %.0f mm'
              % (k + 1, 'forward' if sign > 0 else 'back', abs(along), want, got))


# ===================== LIVE AVOID =====================
# Operator, 2026-10-24: "While it's in motion, I move the obstacle and it stops,
# and decides what to do in under 2 s and creates a new route and follows it."
# The front guard stops it; this decides what next. ONE move, built to be quick:
# a detour that REJOINS THE ROUTE IT WAS DRIVING past the obstacle, so the rest
# of the run - and the dock at M3 - is the proven one. Two kinds:
#   CURVE (operator, M3 #19: "it could easily have gone backwards and gone
#   forwards with curve steer"): back off if needed, then straight on a little,
#   swing into a lane beside it and back onto the route, all while driving -
#   no turn in place, this chassis' slowest move;
#   TURN + LEG: turn in place toward a side (20-60 deg), straight past it (body
#   air >= LEG_AIR: the operator's "40 mm each side"), straight on a little,
#   then curve back onto the route while driving (LIVE_AIR on curves).
# Both sides, ranked by TIME (in-place turns are this chassis' slowest move), so
# the inside wins whenever it fits. Only if nothing works from where it stopped
# does it back off (150, 300, then 450 mm) and look again.
# Why not v1 (branch live-avoid-v1-20261024): it planned whole new routes to the
# goal - 41-73 s out on the carpet, the outside route when the inside had room
# (100 mm air everywhere), and its big in-place turns let the pose jump ~200 mm,
# so HOME could not retrace what it drove.
LIVE_MAX = 3                  # detours per run
LIVE_SETTLE_S = 0.2           # let it stop rocking before the survey
LIVE_SURVEY_S = 0.5           # stacked scans standing still (the start survey: 2 s)
LIVE_BUDGET_S = 3.0           # 2026-11-27: detour SEARCH time (generation + simulation), measured AFTER the settle+survey.
                              # Was 1.8 counting from the stop (settle 0.2 + survey 0.5 included), so a busy scene (M3 got
                              # boxed at (358,601) with ~2000 candidates) spent the whole budget just GENERATING and
                              # simulated 0 ("out of time after 0 simulated") - it gave up though a right curve was clear.
LIVE_GEN_FRAC = 0.6           # generation may use at most this fraction of the budget; the rest is reserved for simulation
LIVE_TURNS = (20.0, 30.0, 40.0, 50.0, 60.0)   # deg off the heading, each side
LIVE_LEGS = (250.0, 350.0, 450.0, 550.0)     # mm straight past the obstacle
LIVE_RUNON_MM = 200.0         # straight on after the leg, then curve back
LIVE_PAST_MM = 300.0          # rejoin the route at least this far past the obstacle
LIVE_AIR = LEG_AIR             # the operator's 40 mm each side, curves too: the drive sim
                              # already tracks the curve, and at 60 the back-up-and-curve
                              # detours (41-59 mm in the sim) all lost to slow in-place turns
LIVE_MAT_MARGIN = 40.0        # inside the carpet limit, for the coast and tracking
STRAIGHT_BACK_PENALTY_S = 2.0   # straight back leaves it off a curved track: HOME is less exact
LIVE_BACKOFFS = (150.0, 300.0, 450.0)   # a box dropped ~220 mm ahead needs 450 (offline)
TURN_DPS = 10.0               # in-place turn rate (MAX_PWM 100: 25 deg / 2.5 s)
LIVE_CURVE_RUNIN_MM = 100.0   # a curve detour starts straight on, so it needs no turn in place
TURN_GLITCH_MM = 250.0        # a turn in place moving the scanner further than this is a bad pose
                              # (a 60 deg left turn really moves it ~190 mm: pivot + ~2 mm/deg slide)


def _inside(q, m):
    """q is on the mat with m mm to spare in every direction."""
    return all(on_mat((q[0] + dx, q[1] + dy)) for dx, dy in ((m, 0.0), (-m, 0.0), (0.0, m), (0.0, -m)))


def _strip_inside(a, b, m, step=80.0):
    k = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / step))
    return all(_inside((a[0] + (b[0] - a[0]) * i / k, a[1] + (b[1] - a[1]) * i / k), m)
               for i in range(k + 1))


def _seg_air(a, b, o):
    """Smallest centre-line distance from segment a-b to the points o (numpy)."""
    import numpy as np
    if len(o) == 0:
        return float('inf')
    dx, dy = b[0] - a[0], b[1] - a[1]
    L2 = dx * dx + dy * dy
    t = np.zeros(len(o)) if L2 < 1e-9 else np.clip(((o[:, 0] - a[0]) * dx + (o[:, 1] - a[1]) * dy) / L2, 0.0, 1.0)
    return float(np.hypot(o[:, 0] - (a[0] + t * dx), o[:, 1] - (a[1] + t * dy)).min())


def _dense(pts, step=40.0):
    out = [tuple(pts[0])]
    for a, b in zip(pts, pts[1:]):
        k = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / step))
        out += [(a[0] + (b[0] - a[0]) * i / k, a[1] + (b[1] - a[1]) * i / k) for i in range(1, k + 1)]
    return out


def _body_air_np(poly, o):
    """Smallest air between the body rectangle and the points o, the body
    following the polyline (heading from the neighbours) - _traj_clear's test
    as one numpy operation (the rover CPU spent 0.88 s in 8 simulations)."""
    import numpy as np
    if len(o) == 0 or len(poly) < 2:
        return float('inf')
    P = np.asarray(poly, dtype=float)
    nb = np.vstack([P[1:2], P[2:], P[-1:]]) - np.vstack([P[:1], P[:-2], P[-2:-1]])
    h = np.arctan2(nb[:, 1], nb[:, 0])
    c, s_ = np.cos(h)[:, None], np.sin(h)[:, None]
    dx = o[None, :, 0] - P[:, 0:1]
    dy = o[None, :, 1] - P[:, 1:2]
    f = dx * c + dy * s_
    lat = -dx * s_ + dy * c
    ex = np.maximum(np.maximum(-BODY_BACK - f, 0.0), f - BODY_FRONT)
    ey = np.maximum(np.abs(lat) - sf.ROVER_HALF, 0.0)
    return float(np.hypot(ex, ey).min())


def _plen(pts):
    return sum(math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]) for i in range(len(pts) - 1))


def _track_back(b):
    """(point, heading) b mm back along the drive just recorded - where a back-off
    along the way it came ends - or None if there is no recorded track."""
    segs = ROUTE.get('segments') or []
    d = next((sg['drive'] for sg in reversed(segs) if 'drive' in sg), None)
    if not d or len(d) < 2:
        return None
    left = b
    for i in range(len(d) - 1, 0, -1):
        L = math.hypot(d[i][0] - d[i - 1][0], d[i][1] - d[i - 1][1])
        if L >= left:
            f = left / L
            return ((d[i][0] + (d[i - 1][0] - d[i][0]) * f, d[i][1] + (d[i - 1][1] - d[i][1]) * f),
                    d[i][2] + wrap(d[i - 1][2] - d[i][2]) * f)
        left -= L
    return None


def _back_along_track(n, b):
    """Back off b mm ALONG THE TRACK it came in on (tail first, rear-guarded),
    so it stays on that track: HOME then skips the back-off exactly. Straight
    back (back_off) left it 60-190 mm off a curved track after 450 mm, and HOME
    could not get back onto it (offline). Falls back to back_off()."""
    segs = ROUTE.get('segments') or []
    d = next((sg['drive'] for sg in reversed(segs) if 'drive' in sg), None)
    tb = _track_back(b)
    if not d or tb is None:
        return n.back_off(b)
    p0 = (n.ap[0], n.ap[1])
    path, acc = [p0], 0.0
    for i in range(len(d) - 1, 0, -1):
        acc += math.hypot(d[i][0] - d[i - 1][0], d[i][1] - d[i - 1][1])
        if acc >= b:
            break
        path.append((d[i - 1][0], d[i - 1][1]))
    path.append(tb[0])
    drive_path(n, path, tb[0], LEG_SCORE_MIN, False, start_min=LEG_SCORE_MIN, reverse=True)
    return math.hypot(n.ap[0] - p0[0], n.ap[1] - p0[1])


def live_detour(n, zone, zxy, route, goal, zones, t0):
    """(plan, why) from where the guard stopped it, looking only at what it sees
    now. plan = ('curve', backoff, path) - back off, then curve round it while
    driving (the operator: "it could easily have gone backwards and gone forwards
    with curve steer") - or ('turnleg', backoff, heading, leg_end, cont, obs).
    Both families, every back-off, ranked by TIME; cheap numpy gates first, then
    a short simulation of each up to where it rejoins the route."""
    time.sleep(LIVE_SETTLE_S)
    obs, nsc = n.obstacles(seconds=LIVE_SURVEY_S)
    if obs is None:
        return None, 'only %d scan samples standing still' % nsc
    p = n.ap
    stop = _drop_target(list(getattr(n, 'stop_pts', None) or []), zone, zxy)
    pts = add_hidden_depth(_drop_target(list(obs), zone, zxy) + stop, (p[0], p[1]))
    pts = pts + marker_points(zones, zone)
    o = _obs_np(pts)
    sp = add_hidden_depth(stop, (p[0], p[1])) if stop else []
    far = max((math.hypot(q[0] - p[0], q[1] - p[1]) for q in sp), default=450.0)
    cum = [0.0]
    for i in range(1, len(route)):
        cum.append(cum[-1] + math.hypot(route[i][0] - route[i - 1][0], route[i][1] - route[i - 1][1]))
    i0 = min(range(len(route)), key=lambda i: math.hypot(route[i][0] - p[0], route[i][1] - p[1]))
    js = []
    for want in (far + LIVE_PAST_MM, far + LIVE_PAST_MM + 200.0, far + LIVE_PAST_MM + 400.0):
        j = next((j for j in range(i0, len(route)) if cum[j] - cum[i0] >= want), len(route) - 1)
        if j not in js:
            js.append(j)
    if len(route) - 1 not in js:
        js.append(len(route) - 1)             # or straight on to the goal itself
    NEED_C = sf.ROVER_HALF + LIVE_AIR
    gen_t0 = time.time()                       # the budget below covers generation + simulation only, NOT the settle+survey
    cands = []
    starts = [(0.0, 'none', (p[0], p[1]), p[2])]
    for b in LIVE_BACKOFFS:
        tb_ = _track_back(b)                  # back along the way it came: HOME-exact
        if tb_ is not None and _inside(tb_[0], LIVE_MAT_MARGIN):
            starts.append((b, 'track', tb_[0], tb_[1]))
        hb = p[2]                             # straight back: a fallback, less exact for HOME
        sb = (p[0] - b * math.cos(math.radians(hb)), p[1] - b * math.sin(math.radians(hb)))
        if _strip_inside(sb, (p[0], p[1]), LIVE_MAT_MARGIN):
            starts.append((b, 'straight', sb, hb))
    for b, style, st, h0 in starts:
        if cands and time.time() > gen_t0 + LIVE_GEN_FRAC * LIVE_BUDGET_S:
            break                              # generation is eating the budget - stop and simulate what we have (best-first)
        u0 = (math.cos(math.radians(h0)), math.sin(math.radians(h0)))
        tb = b / (REVERSE_V * 1000.0) + (STRAIGHT_BACK_PENALTY_S if style == 'straight' else 0.0)
        # --- CURVE: straight on a little, a lane beside it, back onto the route
        a0 = (st[0] + LIVE_CURVE_RUNIN_MM * u0[0], st[1] + LIVE_CURVE_RUNIN_MM * u0[1])
        if _strip_inside(st, a0, LIVE_MAT_MARGIN) and leg_air(st, a0, o) >= LEG_AIR:
            for j in js:
                q = tuple(route[j])
                L = math.hypot(q[0] - a0[0], q[1] - a0[1])
                if L < 300.0:
                    continue
                uu = ((q[0] - a0[0]) / L, (q[1] - a0[1]) / L)
                for off in [0.0] + [s_ * k for k in range(40, 641, 40) for s_ in (1.0, -1.0)]:
                    nx, ny = -uu[1], uu[0]
                    w1 = (a0[0] + nx * off + uu[0] * L * 0.30, a0[1] + ny * off + uu[1] * L * 0.30)
                    w2 = (a0[0] + nx * off + uu[0] * L * 0.75, a0[1] + ny * off + uu[1] * L * 0.75)
                    raw = [st, a0, q] if off == 0.0 else [st, a0, w1, w2, q]
                    if not all(_strip_inside(raw[i], raw[i + 1], LIVE_MAT_MARGIN) for i in range(len(raw) - 1)):
                        continue
                    if min(_seg_air(raw[i], raw[i + 1], o) for i in range(1, len(raw) - 1)) < NEED_C:
                        continue
                    path = round_corners(raw + [tuple(x) for x in route[j + 1:j + 3]], R_MIN * ROUND_MARGIN)
                    ri = abs(wrap(run_in_target(path, (st[0], st[1], h0)) - h0))
                    t = tb + 2.0 * ri / TURN_DPS + (_plen(raw) + cum[-1] - cum[j]) / (V_NOM * 1000.0)
                    side = 'straight' if off == 0.0 else ('left' if off > 0 else 'right')
                    cands.append((t, 'curve', (b, style), side, off, j, path, raw))
        # --- TURN + LEG: turn in place toward a side, straight past it, curve back
        for sgn in (1.0, -1.0):
            for a in LIVE_TURNS:
                h = wrap(h0 + sgn * a)
                if pivot_air(st, h0, o, h) < turn_air_needed(h0, h):
                    continue
                u = (math.cos(math.radians(h)), math.sin(math.radians(h)))
                for L in LIVE_LEGS:
                    e = (st[0] + L * u[0], st[1] + L * u[1])
                    r = (e[0] + LIVE_RUNON_MM * u[0], e[1] + LIVE_RUNON_MM * u[1])
                    if not _strip_inside(st, e, LIVE_MAT_MARGIN) or leg_air(st, e, o) < LEG_AIR:
                        break                 # a longer leg on this heading only adds to it
                    if not _strip_inside(e, r, LIVE_MAT_MARGIN) or leg_air(e, r, o) < LEG_AIR:
                        continue
                    for j in js:
                        q = tuple(route[j])
                        if not _strip_inside(r, q, LIVE_MAT_MARGIN) or _seg_air(r, q, o) < NEED_C:
                            continue
                        path = round_corners([e, r, q] + [tuple(x) for x in route[j + 1:j + 3]], R_MIN * ROUND_MARGIN)
                        # a turn in place is paid twice: out, and undone on the way home
                        t = tb + 2.0 * a / TURN_DPS + (L + LIVE_RUNON_MM + math.hypot(q[0] - r[0], q[1] - r[1])
                                                       + cum[-1] - cum[j]) / (V_NOM * 1000.0)
                        cands.append((t, 'turnleg', (b, style), 'left' if sgn > 0 else 'right', a, j, path, (h, e, L)))
    if not cands:
        return None, 'nothing clears it, even backed off %.0f mm' % LIVE_BACKOFFS[-1]
    cands.sort(key=lambda c: c[0])
    deadline = gen_t0 + LIVE_BUDGET_S
    why, tried = 'no candidate passed the drive simulation', 0
    for t, kind, (b, style), side, x, j, path, extra in cands:
        if time.time() > deadline:
            why = 'out of time after %d simulated (%s)' % (tried, why)
            break
        tried += 1
        if kind == 'curve':
            pose = (path[0][0], path[0][1], h0)
        else:
            pose = (extra[1][0], extra[1][1], extra[0])
        # simulate only to where it rejoins (the route after that is the proven
        # one) and only against what is near it: the body test is points x steps,
        # and the rover CPU ran out of time on the full set (offline, 230 mm drop)
        end = path[-1]
        xs, ys = [q[0] for q in path], [q[1] for q in path]
        lo_x, hi_x, lo_y, hi_y = min(xs) - 400.0, max(xs) + 400.0, min(ys) - 400.0, max(ys) + 400.0
        near = o[(o[:, 0] >= lo_x) & (o[:, 0] <= hi_x) & (o[:, 1] >= lo_y) & (o[:, 1] <= hi_y)]
        if _body_air_np(_dense(path), near) < LIVE_AIR:
            why = '%s %s: the planned path itself passes too close' % (kind, side)
            continue                          # no simulation needed to know that
        arrived, traj, _c, tight = simulate(path, pose, end, [], max_t=10.0)
        air = _body_air_np(traj, near)
        clear = None if air == float('inf') else sf.ROVER_HALF + air
        if not arrived:
            why = '%s %s: does not arrive' % (kind, side)
        elif clear is not None and clear < NEED_C:
            why = '%s %s: passes %.0f mm from something' % (kind, side, clear - sf.ROVER_HALF)
        elif tight is not None and tight < R_MIN - R_MIN_TOL:
            why = '%s %s: tighter (%.0f mm) than the chassis holds' % (kind, side, tight)
        elif not all(_inside(q, LIVE_MAT_MARGIN) for q in traj[::3]):
            why = '%s %s: runs to the carpet edge' % (kind, side)
        else:
            full = path + [tuple(q) for q in route[j + 3:]]
            back = 'back off %.0f mm (%s), then ' % (b, 'along the way it came' if style == 'track' else 'straight') if b else ''
            if kind == 'curve':
                return ('curve', (b, style), full), ('%scurve %s round it (lane %.0f mm), back onto the route %.0f mm on'
                                            ' (~%.0f s to the goal)' % (back, side, abs(x), cum[j] - cum[i0], t))
            h, e, L = extra
            return ('turnleg', (b, style), h, e, full, o), ('%sturn %s %.0f deg, %.0f mm straight, back onto the route'
                                                    ' %.0f mm on (~%.0f s to the goal)'
                                                    % (back, side, x, L, cum[j] - cum[i0], t))
    return None, why


def live_avoid(n, zone, zxy, route, goal, res, dock):
    """After the drive along `route` ended with `res`: while that was the front
    guard (the marker itself docks instead), detour round it and rejoin."""
    if zone == 'HOME':
        return res
    zones = json.load(open(ZONES_F))
    k = 0
    while res == 'stop: front guard' and k < LIVE_MAX:
        k += 1
        t0 = time.time()
        print('\n  --- LIVE AVOID %d/%d: stopped at (%.0f, %.0f) hdg %.0f ---'
              % (k, LIVE_MAX, n.ap[0], n.ap[1], n.ap[2]))
        plan, why = live_detour(n, zone, zxy, route, goal, zones, t0)
        if plan is None:
            print('    no way round after %.2f s (%s) - ending the run here' % (time.time() - t0, why))
            return 'stop: no way round'
        print('    DETOUR in %.2f s: %s' % (time.time() - t0, why))
        b, style = plan[1]
        if b > 0:
            x0, y0 = n.ap[0], n.ap[1]
            got = _back_along_track(n, b) if style == 'track' else n.back_off(b)
            record_back(x0, y0, n.ap[0], n.ap[1])
            print('    backed off %.0f mm %s' % (got, 'along the way it came' if style == 'track' else 'straight'))
        if plan[0] == 'turnleg':
            _, b, h, e, cont, o = plan
            x0, y0, h0 = n.ap
            rw, rerr = n.turn_to(h)
            print('    turned to %.0f deg, residual %+.1f deg' % (rw, rerr))
            record_turn(x0, y0, h0, n.ap[2])
            # A LEFT TURN IN PLACE SLIDES IT ~2 mm/deg BACK on top of the pivot
            # (measured 2026-10-23), so it is not where the plan turned it: check
            # the leg from where it IS (M3 #19 called that slide a pose jump and
            # gave up). Only an impossible move is treated as a bad pose.
            at = (n.ap[0], n.ap[1])
            moved = math.hypot(at[0] - x0, at[1] - y0)
            if moved > TURN_GLITCH_MM or leg_air(at, e, o) < LEG_AIR or not _strip_inside(at, e, LIVE_MAT_MARGIN):
                print('    after the turn (it moved %.0f mm) the leg is no longer clear - looking again' % moved)
                continue                      # res is still the guard stop
            pts = []
            res = drive_path(n, [at, e], e, LEG_SCORE_MIN, False, record=pts)
            record_drive(pts)
            if res != 'arrived':
                continue                      # the guard again -> another detour, else done
            path = cont
        else:
            path = plan[2]
        x0, y0, h0 = n.ap
        rw, rerr = n.run_in_turn(path)        # small: both start straight on
        record_turn(x0, y0, h0, n.ap[2])
        pts = []
        # 2026-11-27: re-engage the maple/tree LIVE HOMING on the detour continuation too. Without home=zxy the colour
        # lock never re-acquired after a detour ("no lock on the way in"), so M3 fell back to the LiDAR dock and drove in
        # to 227 mm (too close, spray missed) instead of standing off at 520 mm. The normal drive passes it; the detour did not.
        res = drive_path(n, path, goal, LEG_SCORE_MIN, False, record=pts, dock=dock,
                         home=zxy if zone in LIVE_HOME_ZONES else None)
        record_drive(pts)
        route = path                          # a further stop rejoins THIS path
    if res == 'stop: front guard':
        print('    the guard stopped it again after %d detour(s) - ending the run here' % k)
    return res


# ===================== STAGE 3 AS THE OPERATOR WANTS IT =====================
# "HOME failed. It's supposed to do what it did to get there, backwards."
# Every --go run to a marker records what it did - each in-place turn and
# every pose of each drive - in ROUTE_F. HOME replays it in reverse: each
# drive BACKWARDS along its recorded track (no turning round by the marker,
# where the body would hit it), each turn undone in place, last first. The
# first thing an M3 run does is the run-in turn from HOME's 90 deg, so undoing
# it leaves the rover in the start box facing the arena. With no usable
# recording (none, or the rover is not where it ended) HOME plans instead.
ROUTE_F = os.path.expanduser('~/.fpms_last_route.json')
# The retrace used to return to where the RUN STARTED, so a run started 37 mm
# off HOME ended there plus its own error, and the errors added up run on run.
# The last stretch of the track now bends onto HOME (the run's start offset is
# blended in over RETRACE_BLEND_MM, so the stretch near the marker is driven
# exactly as recorded) and the last undo turn goes straight to HOME_FACE.
RETRACE_BLEND_MM = 500.0
RETRACE_BEHIND_MAX_MM = 0.0   # 2026-11-04 M3 #36 hit the back boundary: never plan the retrace to end behind HOME
# THE LAST TURN SLIDES IT OFF HOME (19:25 and 19:44: 73 mm sideways both times).
# The undo turn at HOME (~52 -> 90 deg, left) moved the scanner (-90, -60) and
# (-78, -92) mm; the close-in only corrects along the heading. The retrace now
# ends where that turn will slide it ONTO HOME. Model: the spin centre PIVOT_BACK
# behind the scanner, plus a slide along the mean heading of TURN_SLIDE_L mm/deg
# turning left (fitted to those two turns; ~2 measured earlier) and
# TURN_SLIDE_R turning right (it predicted the 19:24 M1 turn as 113 mm, 118 seen).
# NEW CHASSIS 2026-11-03, measured (4 turns each side, w 0.7-1.6): left turns creep FORWARD 1.6-3.0
# mm/deg, right turns creep BACK (+0.4 to -2.2). Old chassis: -2.5 / +1.2.
TURN_SLIDE_L = 2.3
TURN_SLIDE_R = -1.1


def turn_slide(h0, h1):
    """(dx, dy) mm a turn in place from h0 to h1 moves the scanner - the model above."""
    d = wrap(h1 - h0)
    a0, a1, hm = math.radians(h0), math.radians(h1), math.radians(h0 + d / 2.0)
    sl = TURN_SLIDE_L * d if d > 0 else TURN_SLIDE_R * abs(d)
    return (PIVOT_BACK * (math.cos(a1) - math.cos(a0)) + sl * math.cos(hm),
            PIVOT_BACK * (math.sin(a1) - math.sin(a0)) + sl * math.sin(hm))
PLACE_FROM_TREES = True     # 2026-11-21 operator: "placement proof ... use the objects on M3, M1" (place_trees.py)
# SIMPLE PLANNER (2026-11-22 23:5x, operator: "quickly install a simple route planner ... a QUICK 3 second SHORTEST PATH
# obstacle planner. On ROS. Build it yourself, and IMMEDIATELY run m3 after. We need to trial and error"): while
# ~/.fpms_simple_planner exists (or with --simple), M3 is planned by simple_planner.py - A* shortest path on the survey,
# pulled tight into straight legs - instead of the approaches / hug / pinned goals. It starts from HOME on the pose it
# has (RESET POSE on the HOME square first): the trees' placement put tonight's 18:27 run 381 mm left of the truth.
# Undo: rm ~/.fpms_simple_planner (or --no-simple).
SIMPLE_F = os.path.expanduser('~/.fpms_simple_planner')
SIMPLE_GOAL_R = 240.0       # mm: the route ends within this of the target point (the pinned M3 goal was 233 mm off it)


def _simple_on(zone):
    if '--no-simple' in sys.argv:
        return False
    return zone in ('M3', 'M1') and ('--simple' in sys.argv or os.path.exists(SIMPLE_F))
START_ANYWHERE = True       # 2026-11-28 operator "its not home, code it to accept and find a route wherever it is":
                            # ON - no HOME-distance gate, plan from the current pose. The LiDAR lock (FOREST_START_MIN)
                            # must still CONFIRM the pose wherever it stands. (11-20 it OFF because the lock once
                            # 'confirmed' a WRONG pose 473 mm off HOME - so let the pose settle + sanity-check before a run.)
START_HEAD_GATE_DEG = 15.0  # 2026-11-25: the start heading gate (was 8). Refills/returns end ~8 deg off square; the run-in turn absorbs it.
START_GATE_MM = 130.0       # 2026-11-05: a mission may start this far from HOME (returns end 50-115 off) - no reset between runs
RETRACE_SHIFT_MAX = 150.0   # a run started further than this from HOME is retraced as recorded
RETRACE_TOL_MM = 200.0      # the rover must be this close to where the run ended
RETRACE_TOL_DEG = 30.0
REVERSE_V = 0.20            # 2026-11-28 operator "get back quicker": 0.14 -> 0.20 backing along the track
_RETURN_HOME_GUARD = [None]   # 2026-11-26 operator "make it smarter": (hx, hy, start_dist, max_grow) set during the one-motion return; drive_path aborts if the rover drives this far past its start distance to HOME (how it stranded before)
RETURN_HOME_MAX_GROW = 250.0
REAR_REACH = BODY_BACK + 150.0   # the rear guard looks this far behind the scanner
ROUTE = {'segments': None}  # main() turns recording on for a --go run to a marker


def record_turn(x, y, h_from, h_to):
    if ROUTE['segments'] is not None and abs(wrap(h_to - h_from)) > 1.0:
        ROUTE['segments'].append({'turn': [round(h_from, 2), round(h_to, 2)],
                                  'at': [round(x, 1), round(y, 1)]})


def record_back(x0, y0, x1, y1):
    """A straight back-off (LIVE AVOID): recorded, and skipped by HOME - it ran
    straight back along the heading, i.e. back along the track it came in on.
    (Replaying it forward drove back at the obstacle.)"""
    if ROUTE['segments'] is not None and math.hypot(x1 - x0, y1 - y0) > 10.0:
        ROUTE['segments'].append({'back': [[round(x0, 1), round(y0, 1)], [round(x1, 1), round(y1, 1)]]})


def record_drive(pts):
    if ROUTE['segments'] is None or len(pts) < 2:
        return
    out = [pts[0]]
    for q in pts[1:]:
        if math.hypot(q[0] - out[-1][0], q[1] - out[-1][1]) >= 30.0:
            out.append(q)
    if out[-1] is not pts[-1]:
        out.append(pts[-1])
    ROUTE['segments'].append({'drive': [[round(a, 1), round(b, 1), round(c, 2)] for a, b, c in out]})


def save_route(zone, n):
    if ROUTE['segments'] is None or not ROUTE['segments']:
        return
    ROUTE['saved'] = True
    d = {'target': zone, 'saved': time.strftime('%Y-%m-%d %H:%M:%S'),
         'end': [round(n.ap[0], 1), round(n.ap[1], 1), round(n.ap[2], 2)],
         'segments': ROUTE['segments']}
    try:
        with open(ROUTE_F, 'w') as f:
            json.dump(d, f)
        print('  route recorded for the way home: %d segment(s) -> %s'
              % (len(ROUTE['segments']), ROUTE_F))
    except Exception as e:
        print('  could not record the route: %s' % e)


def load_route(p):
    """(route, why): the last recorded run, if the rover is where it ended."""
    try:
        rt = json.load(open(ROUTE_F))
    except Exception:
        return None, 'no recorded route (%s)' % ROUTE_F
    if rt.get('target') not in ('M1', 'M2', 'M3', 'WATER', 'GOTO') or not rt.get('segments'):   # GOTO: 2026-11-18
        return None, 'the recorded route is not a run to a marker'
    e = rt['end']
    d = math.hypot(p[0] - e[0], p[1] - e[1])
    dh = abs(wrap(p[2] - e[2]))
    if d > RETRACE_TOL_MM or dh > RETRACE_TOL_DEG:
        return None, ('the rover is %.0f mm / %.0f deg from where the recorded %s run ended'
                      ' (%s) - moved since?' % (d, dh, rt['target'], rt.get('saved')))
    return rt, 'retrace the %s run of %s' % (rt['target'], rt.get('saved'))


def onto_home(segs):
    """(segs, shift): the recording with its FIRST drive bent onto HOME over
    its first RETRACE_BLEND_MM, and the first turn's start heading HOME_FACE -
    so retracing it ends on HOME, not where the run happened to start."""
    s0 = next((q for q in segs if 'back' not in q), None)
    if s0 is None:
        return segs, None
    a = s0['at'] if 'turn' in s0 else s0['drive'][0][:2]   # a 'back' first crashed: KeyError (review)
    off = (HOME_XY[0] - a[0], HOME_XY[1] - a[1])
    if math.hypot(*off) > RETRACE_SHIFT_MAX:
        return segs, None
    out, done = [], False
    for seg in segs:
        if 'turn' in seg and not out:
            seg = {'turn': [HOME_FACE, seg['turn'][1]], 'at': list(HOME_XY)}
        elif 'drive' in seg and not done:
            pts, d, bent = seg['drive'], 0.0, []
            if out and 'turn' in out[0] and len(pts[0]) > 2:
                # it arrives about as it left, then turns to HOME_FACE: end where that slides it home
                sl = turn_slide(pts[0][2], HOME_FACE)
                off = (off[0] - sl[0], off[1] - sl[1])
                print('      the last turn (%.0f -> %.0f deg) will slide it %+.0f, %+.0f mm: '
                      'the track ends that far short of HOME' % (pts[0][2], HOME_FACE, sl[0], sl[1]))
                # NEVER BEHIND HOME (M3 #36 2026-11-04: ended 74 mm behind, the tail hit the back boundary, which the
                # LiDAR cannot see). The turn's forward slide is then closed by close-on-HOME, which backs onto HOME only.
                _u = (math.cos(math.radians(HOME_FACE)), math.sin(math.radians(HOME_FACE)))
                _end = (pts[0][0] + off[0], pts[0][1] + off[1])   # where the reverse leg will END (its first recorded point, bent)
                _along = (_end[0] - HOME_XY[0]) * _u[0] + (_end[1] - HOME_XY[1]) * _u[1]
                if _along < -RETRACE_BEHIND_MAX_MM:
                    _fix = -RETRACE_BEHIND_MAX_MM - _along
                    off = (off[0] + _fix * _u[0], off[1] + _fix * _u[1])
                    print('      ...but not behind HOME (the back boundary): the track ends %.0f mm %s HOME instead of %.0f '
                          'behind; close-on-HOME backs the turn\'s slide' % (abs(RETRACE_BEHIND_MAX_MM), 'behind' if RETRACE_BEHIND_MAX_MM > 0 else 'at', -_along))
            for i, q in enumerate(pts):
                if i:
                    d += math.hypot(q[0] - pts[i - 1][0], q[1] - pts[i - 1][1])
                w = max(0.0, 1.0 - d / RETRACE_BLEND_MM)
                bent.append([round(q[0] + w * off[0], 1), round(q[1] + w * off[1], 1), q[2]])
            seg, done = {'drive': bent}, True
        out.append(seg)
    return out, off


# ONE SMOOTH REVERSE HOME (2026-11-13, operator: "apply all three" of WORKING R2's lessons; 17:31 the retrace of a
# wiggly recorded track - a 55 mm radius kink - pinned the yaw loop and stalled 1 m out). Before backing along the
# recorded track, try in order:
#   1. a STRAIGHT line to its end, if it clears every live-scan / marker point by REV_CLEAR_MM;
#   2. ONE rounded corner at the track's biggest bend (radius REV_FILLET_R_MM - Rover 1 drives R >= 600), same check;
#   3. the recorded track SMOOTHED (moving average, smoothest window first), only if it passes nothing closer than
#      the driven track did (- REV_TOL_MM): the reverse never gets LESS room than the way out (the tail swings wider);
#   4. otherwise the recorded track exactly as before.
# Clearance is measured without the first/last REV_END_MM: every option starts on the rover and ends on the same point.
REV_SMOOTH = True
REV_SHORTCUTS = False     # OPERATOR 2026-11-13 19:05: "it turned to face straight and went backwards - remove those two
                          # steps". The straight line (and one-corner) home were judged on the scan from M3, whose
                          # blind sectors behind the rover lost the rock: twice it backed at it (guard stopped it).
REV_REAIM = False         # ...and no extra turn in place before the reverse: the undo turn already faces the track
REV_CLEAR_MM = 280.0
REV_FILLET_R_MM = 700.0
REV_END_MM = 150.0
REV_SMOOTH_WINDOWS_MM = (240.0, 180.0, 120.0, 60.0)
REV_TOL_MM = 5.0         # the smoothed track may pass at most this much closer than the driven one (R2: the tail swings wider)
REV_REAIM_DEG = 12.0      # turn in place first if the new line starts this far off the tail-first heading

# REVERSE HOME v2 (2026-11-15, from WORKING R2 - what makes Rover 2's way home reliable). The 15:39 HOME leg was
# "clear by 11 mm (the driven track 16)" and the rear guard stopped it 900 mm out: the old rule accepted ANY smoothing
# that was no worse than the driven track, so a track that the LIVE scan already showed running into the object was
# driven anyway. The recorded track is in the pose frame of the way OUT; the live scan is the truth NOW.
#   1. UNDOCK: straight back REV_UNDOCK_MM (tail-first, no turn) before the first undo turn, if the rear is clear.
#   2. ABSOLUTE clearance: a reverse path must keep REV_MIN_CLEAR_MM (body half + 60) from every live-scan /
#      marker point, centre line to point. Candidates: the smoothed tracks, then the track NUDGED sideways away from
#      its nearest point (tapered to 0 at both ends: same start, same goal, no extra turn - the operator's ban on the
#      straight shortcut and the re-aim turn stays).
#   3. Checked on a FRESH scan with the pose locked, right before driving.
#   4. Nothing clears -> back straight out REV_BACKOFF_MM and re-plan, up to REV_TRIES. A guard stop -> wait,
#      re-plan from where it stands, same tries. Never drive a path the scan already says is blocked.
REV_V2 = True
REV_HALF_MM = float(getattr(sf, 'ROVER_HALF', 145.0))
REV_MIN_CLEAR_MM = REV_HALF_MM + 30.0   # 2026-11-26: was +40 (160); M1's return from the moved tree cleared only 157 and refused by 3 mm. The tail-first rear guard still stops on anything real.
REV_MIN_R_MM = 300.0                           # a nudged path tighter than this is not a way home (the +-120 smoothing gave 277-662)
REV_UNDOCK_MM = 150.0
REV_NUDGES_MM = (60.0, 120.0, 180.0, 240.0)
REV_NUDGE_SIGMA_MM = 350.0                     # how far along the track a nudge reaches either side of the pinch
REV_BACKOFF_MM = 100.0
REV_TRIES = 3
REV_GUARD_WAIT_S = 2.0
REV_POSE_WAIT_S = 3.0          # 2026-11-28 operator "get back quicker": 6.0 -> 3.0 - the return waited 6s x 4 retrace segments (~24s of nothing); the lock usually returns within a few s. AUDIT E1 raised it 3->6
REV_UNDOCK_M1_MM = 100.0       # AUDIT E3: M1 faces the tree at an angle - 150 put it 50-65 mm off the track


def _poly_clear(poly, obs, cut=None):
    """Nearest obs point to the polyline (centre line), the first/last `cut` mm ignored. None = nothing near."""
    q = _trim(poly, REV_END_MM if cut is None else cut)
    c = None
    for i in range(len(q) - 1):
        d = seg_clearance(q[i], q[i + 1], obs)
        if d is not None and (c is None or d < c):
            c = d
    return c


def _pinch(poly, obs):
    """(index into poly, obstacle point) of the closest approach, or None."""
    best = None
    for i, a in enumerate(poly):
        for o in obs:
            d = math.hypot(o[0] - a[0], o[1] - a[1])
            if best is None or d < best[0]:
                best = (d, i, o)
    return None if best is None else (best[1], best[2])


def _min_radius(poly):
    """Tightest turning radius along the polyline (mm), from 3 points ~60 mm apart."""
    r = _resample(poly, 60.0)
    best = 1e9
    for i in range(1, len(r) - 1):
        a, b, c = r[i - 1], r[i], r[i + 1]
        ab, bc, ca = math.dist(a, b), math.dist(b, c), math.dist(c, a)
        area2 = abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))
        if area2 > 1e-6:
            best = min(best, ab * bc * ca / (2.0 * area2))
    return best


def _smoothstep(x):
    x = max(0.0, min(1.0, x))
    return x * x * (3.0 - 2.0 * x)


def _nudge(poly, obs, mm, free_start=False):
    """The track pushed `mm` sideways AWAY from its nearest obstacle point around the pinch, tapered (Gaussian
    along the track, and to exactly 0 at the first and last point: the rover's start and the leg's goal)."""
    r = _resample(poly, 20.0)
    pk = _pinch(r, obs)
    if pk is None or len(r) < 4:
        return list(r)
    k, o = pk
    a, b = r[max(0, k - 1)], r[min(len(r) - 1, k + 1)]
    tx, ty = b[0] - a[0], b[1] - a[1]
    tl = math.hypot(tx, ty) or 1.0
    nx, ny = -ty / tl, tx / tl                       # a normal to the track at the pinch
    if (o[0] - r[k][0]) * nx + (o[1] - r[k][1]) * ny > 0:
        nx, ny = -nx, -ny                            # ...pointing AWAY from the obstacle
    s = [0.0]
    for i in range(1, len(r)):
        s.append(s[-1] + math.hypot(r[i][0] - r[i - 1][0], r[i][1] - r[i - 1][1]))
    L = s[-1] or 1.0
    out = []
    for i, q in enumerate(r):
        w = math.exp(-0.5 * ((s[i] - s[k]) / REV_NUDGE_SIGMA_MM) ** 2)
        # 0 at both ends with a SMOOTH ramp at least 4x the nudge long (a 150 mm ramp made a 180 mm nudge a
        # ~50 deg swerve at the start - offline test 2026-11-15); smoothstep keeps the curvature continuous
        ramp = max(300.0, 2.5 * mm)
        # free_start: the undo turn before this leg aims along the nudged path itself, so the path may LEAVE the
        # rover at an angle (linear ramp) instead of first running along the old heading (smoothstep = an S-bend)
        w0 = min(1.0, s[i] / ramp) if free_start else _smoothstep(s[i] / ramp)
        w *= w0 * _smoothstep((L - s[i]) / ramp)
        out.append((q[0] + nx * mm * w, q[1] + ny * mm * w))
    return out


def _live_obs(n, target):
    """Fresh live-scan + marker points, with the pose locked (waits up to REV_POSE_WAIT_S). ([], why) if not."""
    # AUDIT E1 (Rover 2 session): accept the lock the DRIVE accepts (LEG_SCORE_MIN) and never refuse on the lock alone -
    # requiring pose_ok made v2 refuse to come home where the old code drove (15:39: score 0.44, pose_ok False)
    t0 = time.time()
    while time.time() - t0 < REV_POSE_WAIT_S and n.pose_ok is False and (n.score or 0.0) < LEG_SCORE_MIN:
        time.sleep(0.1)
    weak = n.pose_ok is False and (n.score or 0.0) < LEG_SCORE_MIN
    try:
        zones = json.load(open(ZONES_F))
    except Exception:
        zones = {}
    pts = _scan_arena_pts(n, n.ap, 3000.0)
    t0 = time.time()
    while not pts and time.time() - t0 < 3.0:
        time.sleep(0.1)
        pts = _scan_arena_pts(n, n.ap, 3000.0)
    if not pts:
        return [], 'no live scan'
    return pts + marker_points(zones, target), ('weak pose lock (score %.2f)' % (n.score or 0.0)) if weak else ''


def start_heading(pp):
    """The heading the rover must face for its TAIL to lead along the first ~150 mm of pp."""
    q0 = next((q for q in pp[1:] if math.hypot(q[0] - pp[0][0], q[1] - pp[0][1]) >= 150.0), pp[-1])
    return math.degrees(math.atan2(pp[0][1] - q0[1], pp[0][0] - q0[0]))


def plan_reverse_v2(n, path, target, free_start=False):
    """(path or None, how). The first candidate that keeps REV_MIN_CLEAR_MM from everything the live scan sees.
    free_start=True: planned BEFORE the undo turn, which will then face start_heading(path)."""
    obs, why = _live_obs(n, target)
    if not obs:
        # AUDIT E1: no scan to check against = the OLD rule (the smoothed recorded track), never a refusal
        pp0, how0 = smooth_reverse_path(n, path, target)
        return pp0, 'no live scan (%s) - the OLD rule: %s' % (why, how0)
    cands = [('the recorded track SMOOTHED (+-%.0f mm)' % w, _movavg(path, w)) for w in REV_SMOOTH_WINDOWS_MM]
    cands.append(('the recorded track', list(path)))
    best = max(cands, key=lambda c: (_poly_clear(c[1], obs) or 1e9))
    for name, pp in cands:
        c = _poly_clear(pp, obs)
        if c is None or c >= REV_MIN_CLEAR_MM:
            return pp, '%s, clear by %s mm (need %.0f)' % (name, 'all' if c is None else '%.0f' % c, REV_MIN_CLEAR_MM)
    tried = []
    for mm in REV_NUDGES_MM:
        pp = _nudge(best[1], obs, mm, free_start)
        c = _poly_clear(pp, obs)
        rmin = _min_radius(pp)
        tried.append('%.0f->%s/R%.0f' % (mm, 'all' if c is None else '%.0f' % c, min(rmin, 9999)))
        if rmin < REV_MIN_R_MM:
            continue                                 # too sharp for Rover 1 to follow - not a way home
        if c is None or c >= REV_MIN_CLEAR_MM:
            return pp, '%s NUDGED %.0f mm away from the nearest object, clear by %s mm (need %.0f; the track was %.0f)' % (
                best[0], mm, 'all' if c is None else '%.0f' % c, REV_MIN_CLEAR_MM, _poly_clear(best[1], obs) or -1)
    try:                                             # 2026-11-16 M3 #113 HOME: say WHAT is that close (it backed straight at a prop)
        pin = _pinch(best[1], obs)
        at = '; the closest object (%.0f, %.0f) near track point %d of %d (%.0f, %.0f)' % (
            pin[1][0], pin[1][1], pin[0], len(best[1]), best[1][pin[0]][0], best[1][pin[0]][1]) if pin else ''
    except Exception as e:                           # noqa: BLE001
        at = ' (pinch not found: %s)' % e
    return None, 'nothing clears %.0f mm: best track %.0f mm, nudges %s%s' % (
        REV_MIN_CLEAR_MM, _poly_clear(best[1], obs) or -1, ', '.join(tried), at)


# THE M3 RETURN (operator 2026-11-22, after M3 10:06 went out PERFECT but the return swung wide toward the lake: "Instead
# of immediately going backwards, and forcing a wide curve, it should turn outwards, go backwards, curve inside. This lets
# it stay close to the obstacle, and NOT hit the lake"). The retrace reversed the whole recorded CURVE under pursuit, and
# the reverse yaw response is not what the controller assumes - it drove out to x 561 (the route never passed x 350).
# Now: turn in place so the TAIL points along a straight CHORD to the lowest point K of the recorded track whose chord
# still clears the obstacle by TIGHT_NEED (the hug gap), back STRAIGHT to K, turn in place onto the rest of the track,
# then the normal retrace (straight, bent onto HOME, squared up). No reverse curves. Offline on the 10:06 run + survey:
# turn +37 (102 -> 138), back 430 mm straight passing the obstacle at 198 mm, turn -55 at K (351, 1027).
RETURN_CHORD_ZONES = ('M3',)
CHORD_MIN_MM = 150.0            # a chord shorter than this is not worth a turn
CHORD_TURN_MAX_DEG = 75.0       # the turn at the marker ("turn outwards") - more than this is not this manoeuvre
CHORD_K_TURN_MAX_DEG = 90.0     # the turn at K onto the rest of the track


def plan_chord(p, h_now, pts, obs):
    """-> (i, K, length, clearance, h_chord, turn_at_start, h_rest, turn_at_K) for the LOWEST K, or None.
    p: where the rover stands; pts: the recorded track from here back toward HOME; obs: obstacle points."""
    p1 = (p[0], p[1])
    first = _obs_for_first_leg(p1, obs)
    O = _obs_np(obs)
    best = None
    for i, K in enumerate(pts):
        L = math.hypot(K[0] - p1[0], K[1] - p1[1])
        if L < CHORD_MIN_MM:
            continue
        c = seg_clearance(p1, K, first)
        if c is not None and c < TIGHT_NEED:
            continue
        h_ch = math.degrees(math.atan2(p1[1] - K[1], p1[0] - K[0]))        # the heading with the TAIL toward K
        turn = wrap(h_ch - h_now)
        if abs(turn) > CHORD_TURN_MAX_DEG or pivot_air(p1, h_now, O, h_ch) < turn_air_needed(h_now, h_ch):
            continue
        j = next((k for k in range(i + 1, len(pts)) if math.hypot(pts[k][0] - K[0], pts[k][1] - K[1]) > 150.0), None)
        if j is None:
            continue
        h_rest = math.degrees(math.atan2(K[1] - pts[j][1], K[0] - pts[j][0]))
        dK = wrap(h_rest - h_ch)
        if abs(dK) > CHORD_K_TURN_MAX_DEG or pivot_air(K, h_ch, O, h_rest) < turn_air_needed(h_ch, h_rest):
            continue
        best = (i, K, L, c, h_ch, turn, h_rest, dK)                        # keep going: the LOWEST K wins
    return best


ONE_MOTION_R_MM = (700.0, 500.0)    # the reverse path's bends, all weighed (a 500 bend costs ONE_MOTION_SMALL_R_COST_MM). MEASURED 2026-11-22: the 10:07 reverse began with a
                                    # 195 mm kink (85 at its sharpest) and swung out to x 561; the 10:28 one never bent tighter
                                    # than ~2000 mm and arrived 41 mm from its goal. REV_FILLET_R_MM (700) is the old limit.
ONE_MOTION_STRAIGHT_MM = (0.0,)    # an extra straight first (0 = the bend's own straight from the marker; 200 was never chosen)
ONE_MOTION_SMALL_R_COST_MM = 100.0  # a bend tighter than the widest costs this much (a 500 mm bend needs ~1/3 of the turn rate)
ONE_MOTION_NEED = TIGHT_NEED       # 190 = the way out's hug gap (~70 mm of air); NOT the reverse rule REV_MIN_CLEAR_MM (160 =
                                   # 40 mm of air) - a reverse tracks worse than a forward drive, so never closer than going out
ONE_MOTION_TURNS = (0.0, -15.0, 15.0, -30.0, 30.0)   # at most ONE turn in place first, like the way out's run-in turn
ONE_MOTION_TURN_COST_MM = 25.0     # 1 deg of turn in place costs as much as 25 mm of driving
ONE_MOTION_LEAVE_DEG = 8.0         # the path leaves tail-first within this of the tail (the 10:07 kink was ~90)
ONE_MOTION_SIMPLIFY_MM = 10.0      # the recorded track as a few long straights (within this of every recorded point), so a
                                   # wide bend fits where the path joins it (round_corners uses at most 45% of a segment)


def _tightest_r(pp, over=150.0):
    """The tightest radius anywhere on a polyline, measured as (distance / heading change) over `over` mm."""
    import numpy as _np
    P = _np.asarray(pp, dtype=float).reshape(-1, 2)
    if len(P) < 3:
        return 1e9
    seg = _np.hypot(*_np.diff(P, axis=0).T)
    P = P[_np.r_[True, seg > 1e-6]]
    seg = _np.hypot(*_np.diff(P, axis=0).T)
    cum = _np.r_[0.0, _np.cumsum(seg)]
    hd = _np.unwrap(_np.arctan2(_np.diff(P[:, 1]), _np.diff(P[:, 0])))
    worst = 1e9
    j = 0
    for i in range(len(hd)):
        j = max(j, i + 1)
        while j < len(hd) and cum[j] - cum[i] < over:
            j += 1
        if j >= len(hd):
            break
        dh = abs(hd[j] - hd[i])
        if dh > 1e-3:
            worst = min(worst, (cum[j] - cum[i]) / dh)
    return worst


def _simplify(pts, tol):
    """Douglas-Peucker: the fewest points that stay within tol of the polyline (ends kept)."""
    pts = [tuple(q) for q in pts]
    if len(pts) < 3:
        return pts
    a, b = pts[0], pts[-1]
    dx, dy = b[0] - a[0], b[1] - a[1]
    L = math.hypot(dx, dy) or 1e-9
    k, dmax = 0, -1.0
    for i in range(1, len(pts) - 1):
        d = abs((pts[i][0] - a[0]) * dy - (pts[i][1] - a[1]) * dx) / L
        if d > dmax:
            k, dmax = i, d
    if dmax <= tol:
        return [a, b]
    return _simplify(pts[:k + 1], tol)[:-1] + _simplify(pts[k:], tol)


def plan_one_motion(p0, h0, pts, obs, home_end=None):
    """ONE reverse drive from the marker to HOME (operator 2026-11-22: "If it can go there in one motion it should be able to
    reverse steps and go back in one motion"). Like the way out (a run-in turn, then one drive): at most ONE small turn in
    place (0 preferred), then tail-first: straight back, ONE wide bend at a free point K beside the obstacle, straight into
    HOME. The recorded track is NOT followed past the obstacle - it bends round it at the 350 mm hug radius, which Rover 1
    cannot hold in reverse (10:07: a 195 mm kink swung it out to x 561). Every bend >= ONE_MOTION_R_MM, every stretch
    >= REV_MIN_CLEAR_MM from obstacles, on the mat; the shortest wins. -> (plan dict, why) or (None, why)."""
    import numpy as _np
    P0 = (float(p0[0]), float(p0[1]))
    E = tuple(home_end) if home_end is not None else (float(pts[-1][0]), float(pts[-1][1]))
    O = _obs_np(obs)
    first = _obs_for_first_leg(P0, obs)
    need = ONE_MOTION_NEED
    xs, ys = (P0[0], E[0]), (P0[1], E[1])
    kxs = _np.arange(min(xs) - 400.0, max(xs) + 401.0, 40.0)
    kys = _np.arange(min(ys) + 250.0, max(ys) - 150.0, 50.0)
    tried, why_n, best = 0, {'turn not clear': 0, 'too close to an obstacle': 0, 'bend too tight': 0, 'off the mat': 0}, None
    for R in ONE_MOTION_R_MM:
        for turn in ONE_MOTION_TURNS:
            h = h0 + turn
            if turn and pivot_air(P0, h0, O, h) < turn_air_needed(h0, h):
                why_n['turn not clear'] += 1
                continue
            tx, ty = -math.cos(math.radians(h)), -math.sin(math.radians(h))          # the tail's direction
            for dA in ONE_MOTION_STRAIGHT_MM:
                A = (P0[0] + dA * tx, P0[1] + dA * ty)
                if dA and (not on_mat(A) or (seg_clearance(P0, A, first) or 1e9) < need):
                    continue
                for kx in kxs:
                    for ky in kys:
                        K = (float(kx), float(ky))
                        v1 = (K[0] - A[0], K[1] - A[1])
                        L1 = math.hypot(*v1)
                        if L1 < 150.0:
                            continue
                        # leave TAIL-FIRST: the first stretch within ONE_MOTION_LEAVE_DEG of the tail (no kink at the start)
                        if not dA and abs(wrap(math.degrees(math.atan2(v1[1], v1[0])) - math.degrees(math.atan2(ty, tx)))) > ONE_MOTION_LEAVE_DEG:
                            continue
                        tried += 1
                        c1 = seg_clearance(A, K, first if not dA else obs)
                        c2 = seg_clearance(K, E, obs)
                        if (c1 is not None and c1 < need) or (c2 is not None and c2 < need):
                            why_n['too close to an obstacle'] += 1
                            continue
                        raw = ([P0, A] if dA else [P0]) + [K, E]
                        pp = round_corners(raw, R)
                        if _tightest_r(pp) < 0.85 * R:
                            why_n['bend too tight'] += 1
                            continue
                        if not all(on_mat(q) for q in pp):
                            why_n['off the mat'] += 1
                            continue
                        cl = min((seg_clearance(a_, b_, first if math.hypot(a_[0] - P0[0], a_[1] - P0[1]) < 150.0 else obs)
                                  or 1e9) for a_, b_ in zip(pp, pp[1:]))
                        if cl < need:
                            why_n['too close to an obstacle'] += 1
                            continue
                        L = sum(math.hypot(b_[0] - a_[0], b_[1] - a_[1]) for a_, b_ in zip(pp, pp[1:]))
                        cost = L + ONE_MOTION_TURN_COST_MM * abs(turn) + (ONE_MOTION_SMALL_R_COST_MM if R < max(ONE_MOTION_R_MM) else 0.0)
                        if best is None or cost < best[0] - 1e-6:
                            best = (cost, pp, R, turn, dA, K, cl, L)
    if best is None:
        return None, 'no single reverse path with bends >= %.0f mm clears %.0f mm (%d tried: %s)' % (
            ONE_MOTION_R_MM[-1], need, tried, ', '.join('%s %d' % kv for kv in why_n.items()))
    cost, pp, R, turn, dA, K, cl, L = best
    return ({'path': pp, 'turn': turn, 'heading': h0 + turn, 'R': R, 'K': K, 'clear': cl, 'length': L},
            'ONE reverse motion%s: %s bend of %.0f mm at (%.0f, %.0f), %.0f mm in all, nearest obstacle %.0f mm, tightest '
            'bend %.0f mm' % (' after a %+.0f deg turn in place' % turn if turn else '',
                              '%.0f mm straight back, ' % dA if dA else 'straight back,', R, K[0], K[1], L, cl,
                              _tightest_r(pp)))


def one_motion_return(n, rsegs, target):
    """-> (segments still to drive, None) after the one reverse drive, (None, None) when not used (nothing moved),
    (None, why) when the drive was stopped."""
    kd = next((k for k, sg in enumerate(rsegs) if 'drive' in sg), None)
    if kd is None:
        return None, None
    pts = [(q[0], q[1]) for q in reversed(rsegs[kd]['drive'])]
    p = n.ap
    raw, nsc = n.obstacles(seconds=START_SURVEY_S)
    if raw is None:
        print('  ONE-MOTION RETURN not used: only %d scan sweeps' % nsc)
        return None, None
    obs = add_hidden_depth(raw, (p[0], p[1]))
    pl, why = plan_one_motion(p, p[2], pts, obs)
    if pl is None:
        print('  ONE-MOTION RETURN not used: %s - the step-by-step return' % why, flush=True)
        return None, None
    print('\n  --- %s ---' % why, flush=True)
    pp = pl['path']
    if pl['turn']:
        rw, rerr = n.turn_to(pl['heading'])
        print('    turned to %.0f deg (residual %+.1f) - the tail now leads along the path' % (rw, rerr))
        settle_after_turn(n, 'before the one-motion return')
        q = n.ap
        pp = [(q[0], q[1])] + list(pp[1:])
    res = drive_path(n, pp, pp[-1], LEG_SCORE_MIN, False, start_min=LEG_SCORE_MIN, reverse=True)
    print('    one-motion return: %s' % res, flush=True)
    if res != 'arrived':
        return None, str(res)
    return [sg for sg in rsegs[kd + 1:] if 'back' not in sg], None


def chord_return(n, rsegs, target):
    """At the marker, before the retrace: turn, back STRAIGHT along the chord, turn onto the rest of the track. -> the
    retrace segments still to drive (the marker's undo turns dropped), or None when not used (then nothing moved)."""
    kd = next((k for k, sg in enumerate(rsegs) if 'drive' in sg), None)
    if kd is None:
        return None
    pts = [(q[0], q[1]) for q in reversed(rsegs[kd]['drive'])]
    p = n.ap
    raw, nsc = n.obstacles(seconds=START_SURVEY_S)
    if raw is None:
        print('  CHORD RETURN not used: only %d scan sweeps' % nsc)
        return None
    obs = add_hidden_depth(raw, (p[0], p[1]))
    i0 = min(range(len(pts)), key=lambda i: math.hypot(pts[i][0] - p[0], pts[i][1] - p[1]))
    pl = plan_chord(p, p[2], pts[i0:], obs)
    if pl is None:
        print('  CHORD RETURN not used: no straight chord clears %.0f mm with turns this size - the normal retrace'
              % TIGHT_NEED)
        return None
    i, K, L, c, h_ch, turn, h_rest, dK = pl
    print('\n  --- CHORD RETURN (operator: "turn outwards, go backwards, curve inside"): turn %+.0f to %.0f, back STRAIGHT '
          '%.0f mm to (%.0f, %.0f) passing %.0f mm from the nearest obstacle, turn %+.0f onto the track home ---'
          % (turn, h_ch, L, K[0], K[1], c, dK), flush=True)
    rw, rerr = n.turn_to(h_ch)
    print('    aimed to %.0f deg, residual %+.1f deg' % (rw, rerr))
    settle_after_turn(n, 'before the chord')
    q = n.ap
    if not straight_back(n, math.hypot(K[0] - q[0], K[1] - q[1]), target, 'CHORD - back straight past the obstacle'):
        print('    the chord was refused - the normal retrace from here')
        return None
    q = n.ap
    j0 = min(range(len(pts)), key=lambda k: math.hypot(pts[k][0] - q[0], pts[k][1] - q[1]))
    j = next((k for k in range(j0 + 1, len(pts)) if math.hypot(pts[k][0] - q[0], pts[k][1] - q[1]) > 150.0), None)
    if j is not None:
        h_k = math.degrees(math.atan2(q[1] - pts[j][1], q[0] - pts[j][0]))
        print('\n  --- CHORD RETURN at K: turn %+.0f to %.0f so the tail leads down the track home ---'
              % (wrap(h_k - q[2]), h_k))
        rw, rerr = n.turn_to(h_k)
        print('    aimed to %.0f deg, residual %+.1f deg' % (rw, rerr))
        settle_after_turn(n, 'before the track home')
    return [sg for sg in rsegs[kd:] if 'back' not in sg]


def straight_back(n, mm, target, why):
    """Tail-first straight back `mm` (no turn) if the line behind keeps REV_MIN_CLEAR_MM. True if it moved."""
    p = n.ap
    h = math.radians(p[2])
    q = (p[0] - mm * math.cos(h), p[1] - mm * math.sin(h))
    obs, w = _live_obs(n, target)
    c = _poly_clear([(p[0], p[1]), q], obs, cut=0.0) if obs else None
    if not obs or (c is not None and c < REV_MIN_CLEAR_MM):
        print('    %s: NOT backing %.0f mm straight - %s' % (why, mm, w or 'only %.0f mm clear behind' % c))
        return False
    print('\n  --- %s: straight back %.0f mm, tail first (clear by %s) ---' % (why, mm, 'all' if c is None else '%.0f mm' % c))
    res = drive_path(n, [(p[0], p[1]), q], q, LEG_SCORE_MIN, False, start_min=LEG_SCORE_MIN, reverse=True)
    print('    %s: %s' % (why, res))
    return res == 'arrived'


def _fillet(A, C, B, R):
    """A -> rounded corner at C -> B as a polyline (quadratic Bezier between the tangent points)."""
    ax, ay = A[0] - C[0], A[1] - C[1]
    bx, by = B[0] - C[0], B[1] - C[1]
    la, lb = math.hypot(ax, ay), math.hypot(bx, by)
    if la < 1.0 or lb < 1.0:
        return [A, B]
    ua, ub = (ax / la, ay / la), (bx / lb, by / lb)
    phi = math.acos(max(-1.0, min(1.0, ua[0] * ub[0] + ua[1] * ub[1])))
    t = R / math.tan(max(phi, 1e-3) / 2.0) if phi < math.pi - 1e-3 else 0.0
    t = min(t, 0.45 * la, 0.45 * lb)
    T1 = (C[0] + ua[0] * t, C[1] + ua[1] * t)
    T2 = (C[0] + ub[0] * t, C[1] + ub[1] * t)
    bez = []
    for i in range(1, 12):
        u = i / 12.0
        bez.append(((1 - u) ** 2 * T1[0] + 2 * (1 - u) * u * C[0] + u * u * T2[0],
                    (1 - u) ** 2 * T1[1] + 2 * (1 - u) * u * C[1] + u * u * T2[1]))
    return [A, T1] + bez + [T2, B]


def _resample(pp, step):
    """The polyline as points every `step` mm (ends kept)."""
    out, carry = [pp[0]], 0.0
    for i in range(len(pp) - 1):
        a, b = pp[i], pp[i + 1]
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        d = step - carry
        while d <= L and L > 1e-9:
            u = d / L
            out.append((a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1])))
            d += step
        carry = L - (d - step)
    if math.hypot(out[-1][0] - pp[-1][0], out[-1][1] - pp[-1][1]) > 1.0:
        out.append(pp[-1])
    return out


def _movavg(pp, window_mm, step=30.0):
    """The track with its small wiggles averaged out over +-window_mm; both ends exactly where they were.
    11-13 test on the real M3 route: +-120 mm stays within 11 mm of the driven track, tightest radius 127 -> 277 mm."""
    r = _resample(pp, step)
    k = max(1, int(round(window_mm / step)))
    out = []
    for i in range(len(r)):
        w = r[max(0, i - k):min(len(r), i + k + 1)]
        out.append((sum(q[0] for q in w) / len(w), sum(q[1] for q in w) / len(w)))
    out[0], out[-1] = r[0], r[-1]
    return out


def _trim(poly, cut):
    """The polyline with `cut` mm removed from both ends (as it is, if shorter than 3 x cut)."""
    L = [math.hypot(poly[i + 1][0] - poly[i][0], poly[i + 1][1] - poly[i][1]) for i in range(len(poly) - 1)]
    if sum(L) < 3.0 * cut:
        return list(poly)

    def at(dist):
        acc = 0.0
        for i, l in enumerate(L):
            if acc + l >= dist:
                u = (dist - acc) / l if l > 1e-9 else 0.0
                return i, (poly[i][0] + u * (poly[i + 1][0] - poly[i][0]), poly[i][1] + u * (poly[i + 1][1] - poly[i][1]))
            acc += l
        return len(L) - 1, poly[-1]
    i0, p0 = at(cut)
    i1, p1 = at(sum(L) - cut)
    return [p0] + list(poly[i0 + 1:i1 + 1]) + [p1]


def smooth_reverse_path(n, path, target):
    """(path, how): the simplest clear way back along `path` (see REV_SMOOTH)."""
    if not REV_SMOOTH or len(path) < 3:
        return path, 'recorded track'
    p = n.ap
    try:
        zones = json.load(open(ZONES_F))
    except Exception:
        zones = {}
    # A LIVE SCAN OR NO SHORTCUT (2026-11-13 18:51: the HOME leg had no scan yet, the check saw only the marker
    # footprints, called the straight line "clear by 423 mm" and reversed it at the rock - the guard stopped it)
    scan_pts = _scan_arena_pts(n, p, 3000.0)
    t_w = time.time()
    while not scan_pts and time.time() - t_w < 3.0:
        time.sleep(0.1)
        scan_pts = _scan_arena_pts(n, n.ap, 3000.0)
    if not scan_pts:
        return path, 'recorded track (NO live scan to check a shortcut against)'
    obs = scan_pts + marker_points(zones, target)

    def clr(poly):
        cut = _trim(poly, REV_END_MM)
        c = None
        for i in range(len(cut) - 1):
            d = seg_clearance(cut[i], cut[i + 1], obs)
            if d is not None and (c is None or d < c):
                c = d
        return c
    A, B = path[0], path[-1]
    c0 = clr([A, B]) if REV_SHORTCUTS else 0.0
    if REV_SHORTCUTS and (c0 is None or c0 >= REV_CLEAR_MM):
        return [A, B], 'STRAIGHT line home, clear by %s mm' % ('all' if c0 is None else '%.0f' % c0)
    dx, dy = B[0] - A[0], B[1] - A[1]
    L = math.hypot(dx, dy) or 1.0
    k = max(range(1, len(path) - 1), key=lambda i: abs((path[i][0] - A[0]) * dy - (path[i][1] - A[1]) * dx) / L)
    poly = _fillet(A, path[k], B, REV_FILLET_R_MM)
    c1 = clr(poly) if REV_SHORTCUTS else 0.0
    if REV_SHORTCUTS and (c1 is None or c1 >= REV_CLEAR_MM):
        return poly, 'ONE rounded corner at (%.0f, %.0f), clear by %s mm (straight was %.0f)' % (
            path[k][0], path[k][1], 'all' if c1 is None else '%.0f' % c1, c0)
    c_raw = clr(path)
    need = None if c_raw is None else min(REV_CLEAR_MM, c_raw) - REV_TOL_MM
    c2 = None
    for wmm in REV_SMOOTH_WINDOWS_MM:
        sm = _movavg(path, wmm)
        c2 = clr(sm)
        if need is None or c2 is None or c2 >= need:
            return sm, 'the recorded track SMOOTHED (+-%.0f mm), clear by %s mm (the driven track %s)' % (
                wmm, 'all' if c2 is None else '%.0f' % c2, 'all' if c_raw is None else '%.0f' % c_raw)
    return path, 'recorded track (straight %.0f, one corner %.0f, smoothed %.0f mm < %.0f needed)' % (
        c0, c1, -1 if c2 is None else c2, -1 if need is None else need)


SIMPLE_HOME_R = 40.0        # mm: the simple return's path ends within this of HOME (then the square-up closes on it)
SIMPLE_TURN_MIN_DEG = 8.0   # a smaller misalignment is left to the reverse pursuit


def _simple_return(rt):
    # 2026-11-25 operator: "M1 was too slow - ONE fluid motion there and back". M1 now returns with the same one-motion
    # reverse return as M3 (undock, one turn, one reverse drive HOME), not the segmented retrace.
    return '--no-simple' not in sys.argv and os.path.exists(SIMPLE_F) and str(rt.get('target')) in ('M3', 'M1')


def _simple_home_plan(n, why):
    """The simple planner's shortest path from here to HOME on a fresh survey. -> (waypoints or None, planning points)"""
    import simple_planner as _sp
    if _fast_home():
        t_s = time.time()
        obs, nsc = n.obstacles(seconds=HOME_SURVEY_S, min_n=HOME_SURVEY_MIN)
        print('  FAST HOME survey: %d sweeps in %.2f s' % (nsc, time.time() - t_s), flush=True)
    else:
        obs, nsc = n.obstacles()
    if obs is None:
        print('  SIMPLE RETURN %s: only %d scan sweeps - not planning blind' % (why, nsc), flush=True)
        return None, None
    p = n.ap
    try:
        zz = _ZONES_LIVE or json.load(open(ZONES_F))
    except Exception:
        zz = {}
    o = add_hidden_depth(obs, (p[0], p[1])) + marker_points(zz, 'HOME')
    pts, swhy, dt = _sp.plan((p[0], p[1]), HOME_XY, o, goal_r=SIMPLE_HOME_R, relax_goal=True)
    print('  SIMPLE RETURN %s (%.2f s): %s' % (why, dt, swhy), flush=True)
    if pts is None:
        return None, o
    if math.hypot(pts[-1][0] - HOME_XY[0], pts[-1][1] - HOME_XY[1]) > 1.0:
        pts = list(pts) + [HOME_XY]
    for q in pts:
        print('      (%5.0f, %5.0f)' % (q[0], q[1]))
    return pts, o


def simple_return(n, rt):
    """SIMPLE RETURN (operator 2026-11-23 after the first simple-planner M3: "It worked, although return was too
    complicated"): the same shortest-path planner as the way out, driven TAIL FIRST - undock straight back, ONE turn so
    the tail leads along the first leg, ONE reverse drive HOME, then the usual square-up on HOME.
    -> exit code, or None when there is no simple return (nothing has moved: the normal retrace runs instead)."""
    pts, o = _simple_home_plan(n, 'from the marker')
    if pts is None:
        return None
    p0 = tuple(n.ap)
    if not straight_back(n, REV_UNDOCK_MM, rt.get('target'), 'UNDOCK'):
        if math.hypot(n.ap[0] - p0[0], n.ap[1] - p0[1]) < 20.0:
            print('  SIMPLE RETURN: no undock - planning from the marker itself', flush=True)
        else:
            print('    simple return stopped: the undock did not finish')
            report_home(n, n.ap)
            return 1
    res = 'not driven'
    for attempt in range(REV_TRIES + 1):
        pts, o = _simple_home_plan(n, 'from here' if attempt == 0 else 'again (%d)' % attempt)
        if pts is None:
            res = 'no simple route HOME from here'
            break
        p = n.ap
        path = [(p[0], p[1])] + list(pts[1:])
        q0 = next((q for q in path[1:] if math.hypot(q[0] - p[0], q[1] - p[1]) >= 150.0), path[-1])
        h_need = math.degrees(math.atan2(p[1] - q0[1], p[0] - q0[0]))          # the TAIL leads
        dh = wrap(h_need - p[2])
        if abs(dh) > SIMPLE_TURN_MIN_DEG:
            air, need = pivot_air((p[0], p[1]), p[2], _obs_np(o), h_need), turn_air_needed(p[2], h_need)
            print('\n  --- SIMPLE RETURN: turn %+.0f to %.0f so the tail leads (it sweeps %.0f mm clear, needs %.0f) ---'
                  % (dh, h_need, air, need), flush=True)
            if air < need:
                # 2026-11-24 operator: come home normally (it got STUCK here) - do NOT abort; drive the reverse path
                # without the pre-turn. The reverse pursuit steers and its rear guard stops on a real obstacle.
                print('    the pre-turn is not clear (%.0f < %.0f mm) - driving the reverse path without it' % (air, need), flush=True)
            else:
                rw, rerr = n.turn_to(h_need)
                print('    aimed to %.0f deg, residual %+.1f deg' % (rw, rerr))
                if _fast_home():
                    n.stop()
                    print('    FAST HOME: no settle wait - the reverse drive steers on the live pose', flush=True)
                else:
                    settle_after_turn(n, 'before the reverse drive')
                p = n.ap
                path = [(p[0], p[1])] + list(pts[1:])
        print('\n  --- SIMPLE RETURN: ONE reverse drive HOME, %d leg(s), tail first [try %d] ---'
              % (len(path) - 1, attempt + 1), flush=True)
        _RETURN_HOME_GUARD[0] = (HOME_XY[0], HOME_XY[1],
                                 math.hypot(p[0] - HOME_XY[0], p[1] - HOME_XY[1]), RETURN_HOME_MAX_GROW)
        res = drive_path(n, path, path[-1], LEG_SCORE_MIN, False, start_min=LEG_SCORE_MIN, reverse=True)
        _RETURN_HOME_GUARD[0] = None
        if res == 'stop: driving away from HOME':
            break                      # SMART: it went the wrong way - fall back to the step retrace below
        if res == 'arrived' or not str(res).startswith('stop') or attempt >= REV_TRIES:
            break
        print('    %s - waiting %.0f s, then re-planning from here (%d/%d)' % (res, REV_GUARD_WAIT_S, attempt + 1, REV_TRIES))
        time.sleep(REV_GUARD_WAIT_S)
    _RETURN_HOME_GUARD[0] = None
    if res != 'arrived':
        # 2026-11-26 operator "make it smarter, less time": the fast one-motion return did not reach HOME (or the guard
        # caught it driving away) - fall back to the reliable step-by-step retrace from here instead of stranding.
        print('    SIMPLE RETURN did not reach HOME (%s) - falling back to the step retrace' % res, flush=True)
        return None
    try:
        os.replace(ROUTE_F, ROUTE_F + '.done')     # returned: do not replay it again
    except Exception:
        pass
    finish_home(n, [])
    return _home_exit(n)


def retrace_home(n, rt, go):
    """HOME = the recorded run, backwards."""
    segs, off = onto_home(rt['segments'])
    print('  RETRACE: the %s run of %s, backwards - %d segment(s)'
          % (rt['target'], rt.get('saved'), len(segs)))
    if off is None:
        print('      the run did not start near HOME - retraced exactly as recorded')
    else:
        print('      the run started %.0f mm from HOME: its last %.0f mm are bent %+.0f, %+.0f mm onto HOME'
              % (math.hypot(*off), RETRACE_BLEND_MM, off[0], off[1]))
    track = []
    for seg in reversed(segs):
        if 'turn' in seg:
            hf, ht = seg['turn']
            print('      turn in place back from %.0f to %.0f deg (undo %+.0f)' % (ht, hf, wrap(hf - ht)))
        elif 'back' in seg:
            a, b = seg['back']
            print('      (a %.0f mm back-off: already on the track, nothing to undo)'
                  % math.hypot(a[0] - b[0], a[1] - b[1]))
        else:
            pts = seg['drive']
            L = sum(math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
                    for i in range(len(pts) - 1))
            print('      back up %.0f mm along the track, (%.0f, %.0f) -> (%.0f, %.0f)'
                  % (L, pts[-1][0], pts[-1][1], pts[0][0], pts[0][1]))
            track += [[q[0], q[1]] for q in reversed(pts)]
    if '--json' in sys.argv:
        first = next(iter(reversed(segs)))
        turn0 = wrap(first['turn'][0] - first['turn'][1]) if 'turn' in first else 0.0
        print(json.dumps({'ok': True, 'target': 'HOME', 'mode': 'retrace',
                          'goal_arena': [HOME_XY[0], HOME_XY[1], HOME_FACE],
                          'zone_arena': [HOME_XY[0], HOME_XY[1]], 'standoff_mm': 0.0,
                          'turn_deg': round(turn0, 1), 'heading_now': round(n.ap[2], 1),
                          'path': [[round(a, 1), round(b, 1)] for a, b in track]}))
        return 0
    if not go:
        if _simple_return(rt):
            _simple_home_plan(n, 'DRY RUN, from here (the --go run plans again after the undock)')
        print('\n  (dry-run only - nothing published. pass --go to drive)')
        return 0
    # SENSORS BEFORE THE FIRST MOVE (2026-11-13 18:51: the fresh HOME process turned within its first second - "NO
    # GYRO - refusing to turn" twice - so it never lined up and backed into the rock; the gyro arrived seconds later)
    t_w = time.time()
    while time.time() - t_w < 6.0 and (n.gyro_dps() is None or n.sc is None):
        time.sleep(0.1)
    print('  sensors before the first move: gyro %s, LiDAR %s (waited %.1f s)' % (
        'OK' if n.gyro_dps() is not None else 'MISSING', 'OK' if n.sc is not None else 'MISSING', time.time() - t_w))
    if _simple_return(rt):
        r = simple_return(n, rt)
        if r is not None:
            return r
        print('  SIMPLE RETURN not possible from here - the normal retrace', flush=True)
    rsegs = list(reversed(segs))
    one = None
    if REV_V2 and str(rt.get('target')) in RETURN_CHORD_ZONES:
        # 2026-11-22: ONE reverse drive (the undock is its first straight); the step-by-step return only if none exists
        one, stopped = one_motion_return(n, rsegs, rt.get('target'))
        if stopped is not None:
            print('    retrace stopped: %s' % stopped)
            report_home(n, n.ap)
            return 1
        if one is not None:
            rsegs = one
    if one is None and REV_V2 and REV_UNDOCK_MM > 0:
        straight_back(n, REV_UNDOCK_M1_MM if str(rt.get('target')) == 'M1' else REV_UNDOCK_MM, rt.get('target'),
                      'UNDOCK')    # off the prop before turning beside it
    if one is None and REV_V2 and str(rt.get('target')) in RETURN_CHORD_ZONES:
        new = chord_return(n, rsegs, rt.get('target'))
        if new is not None:
            rsegs = new
    for k, seg in enumerate(rsegs):
        if 'back' in seg:
            continue                      # see record_back
        if 'turn' in seg:
            hf, ht = seg['turn']
            # ONE TURN, NOT TWO (19:25, operator: "on the way back home it made a
            # mistake"): a DIRECT leg records its turn and its re-aim, and undoing
            # them one by one turned right 18 then straight back left 39. Only the
            # last of back-to-back turns sets the heading it backs along next.
            later = next((q for q in rsegs[k + 1:] if 'back' not in q), None)
            if later is not None and 'turn' in later:
                print('\n  (undo turn to %.0f deg skipped - the next one sets the heading)' % hf)
                continue
            # FACE THE TRACK IT BACKS ALONG NEXT: the heading it had at the
            # nearest recorded pose - the same as hf on an ordinary run; after a
            # skipped back-off hf is the back-off's heading, off the track
            nxt = next((q for q in rsegs[k + 1:] if 'back' not in q), None)
            if nxt is not None and 'drive' in nxt and len(nxt['drive'][0]) > 2:
                p = n.ap
                q = min(nxt['drive'], key=lambda q: math.hypot(q[0] - p[0], q[1] - p[1]))
                if abs(wrap(q[2] - hf)) > 3.0:
                    print('\n  (the track it backs along next faced %.0f deg here, not %.0f)' % (q[2], hf))
                hf = q[2]
            if REV_V2 and nxt is not None and 'drive' in nxt:
                # plan the NEXT leg now (a pivot does not move the rover): if its safe path leaves at an angle,
                # THIS undo turn faces along it - the same one turn, a different target (no extra re-aim turn)
                npts = [(q[0], q[1]) for q in reversed(nxt['drive'])]
                p = n.ap
                j0 = min(range(len(npts)), key=lambda i: math.hypot(npts[i][0] - p[0], npts[i][1] - p[1]))
                npath = [(p[0], p[1])] + npts[j0 + 1:]
                if len(npath) >= 2:
                    pp, how_n = plan_reverse_v2(n, npath, rt.get('target'), free_start=True)
                    if pp is not None and 'NUDGED' in how_n:
                        h_safe = start_heading(pp)
                        print('\n  (the next leg is %s - the undo turn faces %.0f deg, not %.0f, so the tail leads along it)'
                              % (how_n, h_safe, hf))
                        hf = h_safe
                        n._rev_plan = (id(nxt), pp, how_n)     # AUDIT E2: the leg drives THIS plan if it barely moved
            print('\n  --- undo turn: back to %.0f deg ---' % hf)
            h_was = n.ap[2]
            rw, rerr = n.turn_to(hf)
            print('    aimed to %.0f deg, residual %+.1f deg' % (rw, rerr))
            if abs(wrap(n.ap[2] - h_was)) >= REAIM_SETTLE_DEG:
                settle_after_turn(n, 'before backing along the track')   # review: it never did
            continue
        pts = [(q[0], q[1]) for q in reversed(seg['drive'])]
        p = n.ap
        i0 = min(range(len(pts)), key=lambda i: math.hypot(pts[i][0] - p[0], pts[i][1] - p[1]))
        path = [(p[0], p[1])] + pts[i0 + 1:]
        if len(path) < 2:
            continue
        goal = pts[-1]
        if REV_V2:
            res = None
            for attempt in range(REV_TRIES + 1):
                p = n.ap
                i0 = min(range(len(pts)), key=lambda i: math.hypot(pts[i][0] - p[0], pts[i][1] - p[1]))
                path = [(p[0], p[1])] + pts[i0 + 1:]
                if len(path) < 2:
                    res = 'arrived'; break
                rp = getattr(n, '_rev_plan', None)
                n._rev_plan = None
                if attempt == 0 and rp and rp[0] == id(seg) and math.hypot(p[0] - rp[1][0][0], p[1] - rp[1][0][1]) < 60.0:
                    path2, how = [(p[0], p[1])] + list(rp[1][1:]), rp[2] + ' (planned at the undo turn)'
                else:
                    path2, how = plan_reverse_v2(n, path, rt.get('target'), free_start=True)
                print('\n  --- back up to (%.0f, %.0f) [try %d]: %s ---' % (goal[0], goal[1], attempt + 1, how))
                if path2 is None:
                    if attempt < REV_TRIES and straight_back(n, REV_BACKOFF_MM, rt.get('target'), 'NO CLEAR WAY - BACK OFF'):
                        continue
                    res = 'refused: ' + how; break
                res = drive_path(n, path2, goal, LEG_SCORE_MIN, False, start_min=LEG_SCORE_MIN, reverse=True)
                if res == 'arrived' or not str(res).startswith('stop') or attempt >= REV_TRIES:
                    break
                print('    %s - waiting %.0f s, then re-planning from here (%d/%d)' % (res, REV_GUARD_WAIT_S, attempt + 1, REV_TRIES))
                time.sleep(REV_GUARD_WAIT_S)
            if res != 'arrived':
                if _turn_home_instead(n, rsegs[k + 1:], res):
                    break                                # -> finish_home: square up IN PLACE, then the guarded correction
                print('    retrace stopped: %s' % res)
                report_home(n, n.ap)
                return 1
            continue
        path, how = smooth_reverse_path(n, path, rt.get('target'))
        print('\n  --- back up to (%.0f, %.0f): %s ---' % (goal[0], goal[1], how))
        if REV_REAIM and len(path) >= 2 and not how.startswith('recorded'):
            # face so the TAIL leads along the new first stretch (the undo turn aimed along the old track)
            q0 = next((q for q in path[1:] if math.hypot(q[0] - path[0][0], q[1] - path[0][1]) >= 150.0), path[-1])
            h_need = math.degrees(math.atan2(path[0][1] - q0[1], path[0][0] - q0[0]))
            if abs(wrap(h_need - n.ap[2])) > REV_REAIM_DEG:
                print('    turn in place to %.0f deg so the tail leads along it (%+.0f)' % (h_need, wrap(h_need - n.ap[2])))
                rw, rerr = n.turn_to(h_need)
                print('    aimed to %.0f deg, residual %+.1f deg' % (rw, rerr))
                settle_after_turn(n, 'before the smooth reverse')
                path = [(n.ap[0], n.ap[1])] + path[1:]
        res = drive_path(n, path, goal, LEG_SCORE_MIN, False,
                         start_min=LEG_SCORE_MIN, reverse=True)
        if res != 'arrived':
            print('    retrace stopped: %s' % res)
            report_home(n, n.ap)
            # NOT HOME = exit 1. It returned 0 here, and Cortex logged "HOME: done"
            # with the rover 934 mm away (chain run 2026-10-25 18:37).
            return 1
    try:
        os.replace(ROUTE_F, ROUTE_F + '.done')     # retraced: do not replay it again
    except Exception:
        pass
    finish_home(n, [])
    return _home_exit(n)


# LAST REVERSE BLOCKED BESIDE HOME (2026-12-02 #65, operator: "yes do the turn in place fix"): the retrace's last reverse
# stopped 4x, 57 mm short, on the LEFT BOOTH WALL 200 mm behind and 124-129 mm to the side (1-6 mm inside GUARD_HALF 130,
# clear of the 120 body) and left Rover 1 56 mm / -28.5 deg off HOME - the refill and the next M1 then waited. Now, when
# a GUARD STOP ends the LAST reverse (only turns left in the record) within REV_HOME_TURN_MM of HOME and the turn in place
# to HOME_FACE keeps REV_HOME_TURN_AIR from every live LiDAR return, it finishes there: finish_home squares up IN PLACE
# and its straight correction checks its own corridor first. 25 mm: the normal last undo turn at HOME (62 -> 90 deg)
# keeps 34 mm from the same wall on every good return (#61-#66); the start gate is RUN_IN_PIVOT_AIR 35.
REV_HOME_TURN_MM = 80.0
REV_HOME_TURN_AIR = 25.0


def _turn_home_instead(n, rest, res):
    """True = stop reversing and finish on HOME by turning in place (see above). Prints why either way."""
    if not str(res).startswith('stop') or any('drive' in q for q in rest):
        return False
    p = n.ap
    off = math.hypot(p[0] - HOME_XY[0], p[1] - HOME_XY[1])
    if off > REV_HOME_TURN_MM:
        return False
    o = _obs_np(_scan_arena_pts(n, p, 1500.0))
    if len(o) == 0:
        print('    the last reverse is blocked %.0f mm from HOME, but there is no LiDAR scan to check a turn - stopping here'
              % off, flush=True)
        return False
    air = pivot_air((p[0], p[1]), p[2], o, HOME_FACE)
    if air < REV_HOME_TURN_AIR:
        print('    the last reverse is blocked %.0f mm from HOME (%s); turning in place to %.0f deg there keeps only %.0f mm'
              ' (needs %.0f) - stopping here' % (off, res, HOME_FACE, air, REV_HOME_TURN_AIR), flush=True)
        return False
    print('    the last reverse is blocked %.0f mm from HOME (%s) - TURNING IN PLACE onto HOME instead: %+.0f deg to %.0f,'
          ' it keeps %.0f mm from every LiDAR return (needs %.0f) (operator 2026-12-02)'
          % (off, res, wrap(HOME_FACE - p[2]), HOME_FACE, air, REV_HOME_TURN_AIR), flush=True)
    return True


def _near_home(p):
    return math.hypot(p[0] - HOME_XY[0], p[1] - HOME_XY[1]) < 150.0


STEP_FIRST_MM = (60.0, 100.0, 150.0)   # 2026-11-18 operator chose "step forward, then turn"
STEP_CLEAR_MM = 200.0                   # the straight step's corridor: half the body (145) + margin; _straight guards live too


def _pick_goal(zone, zxy, pose, obs):
    pk, _ = pinned_goal_site(zone, zxy, pose, obs)
    if pk is None and zone not in PINNED_HEADON and zone != 'HOME':
        pk = pick_reachable_goal(zxy, pose, obs)
    return pk


def step_before_turn(n, zone, zxy, start_pose, obs, obs_legs, go):
    """STEP FORWARD, THEN TURN (2026-11-18 16:43: Zone 3 from ~100 mm behind HOME refused - the first turn swept the
    tail past the mat edge, while the real scan had nothing within 393 mm). Drive straight ahead first (60/100/150 mm,
    only if that corridor is clear and the spot is on the mat), then make the turn there. The step is recorded, so
    HOME retraces it. -> (start pose for the plan, goal pick) or None."""
    o_legs = _obs_np(obs_legs)
    h = start_pose[2]
    for d in STEP_FIRST_MM:
        s = (start_pose[0] + d * math.cos(math.radians(h)), start_pose[1] + d * math.sin(math.radians(h)))
        if not on_mat(s):
            continue
        c = seg_clearance((start_pose[0], start_pose[1]), s, obs_legs)
        if c is not None and c < STEP_CLEAR_MM:
            continue
        sp = (s[0], s[1], h)
        pk = _pick_goal(zone, zxy, sp, obs)
        if pk is None:
            continue
        ri = run_in_target(pk[3], sp)
        need, air = turn_air_needed(h, ri), pivot_air(s, h, o_legs, ri)
        if air < need:
            continue
        print('  STEP FIRST: %.0f mm straight ahead (its corridor clears by %s mm), then the %+.0f deg turn sweeps '
              '%.0f mm clear (needs %.0f)' % (d, 'all' if c is None else '%.0f' % c, wrap(ri - h), air, need), flush=True)
        if not go:
            return sp, pk
        p0 = n.ap
        _straight(n, d, True)
        n.stop()
        settle_after_turn(n, 'after the step forward')
        p1 = n.ap
        record_drive([(p0[0], p0[1], p0[2]), (p1[0], p1[1], p1[2])])      # HOME retraces the step too
        print('  STEP FIRST: moved %.0f mm, now (%.0f, %.0f) hdg %.1f'
              % (math.hypot(p1[0] - p0[0], p1[1] - p0[1]), p1[0], p1[1], p1[2]), flush=True)
        pk = _pick_goal(zone, zxy, p1, obs)
        if pk is None:
            print('  STEP FIRST: no goal from where the step ended', flush=True)
            return None
        ri = run_in_target(pk[3], p1)
        if pivot_air((p1[0], p1[1]), p1[2], o_legs, ri) < turn_air_needed(p1[2], ri):
            print('  STEP FIRST: the turn still does not clear from where the step ended', flush=True)
            return None
        return p1, pk
    print('  STEP FIRST: no straight step of %s mm clears the turn'
          % '/'.join('%.0f' % d for d in STEP_FIRST_MM), flush=True)
    return None


def main():
    _T_MAIN[0] = time.time()
    go = '--go' in sys.argv
    if go:
        sys.stdout = _Tee(sys.stdout, os.path.expanduser('~/m3_last_run.log'))
    zone = 'M3'
    for a in sys.argv[1:]:
        if a in ('M1', 'M2', 'M3', 'HOME', 'WATER', 'GOTO'):
            zone = a
    zones = json.load(open(ZONES_F))
    if zone == 'GOTO':
        # 2026-11-18 Community tab: "go to certain areas" - an arena point, not a marker (no footprint, no docking)
        gx = next((float(a.split('=', 1)[1]) for a in sys.argv if a.startswith('--x=')), None)
        gy = next((float(a.split('=', 1)[1]) for a in sys.argv if a.startswith('--y=')), None)
        if gx is None or gy is None:
            print('  GOTO needs --x=<mm> --y=<mm>')
            if '--json' in sys.argv:
                print(json.dumps({'ok': False, 'target': zone, 'why': 'GOTO needs --x and --y'}))
            return 2
        zones['GOTO'] = [gx, gy]
        print('  GOTO (%.0f, %.0f) - the Community tab\'s "go to this area"' % (gx, gy))
    if isinstance(zones.get('_site'), dict):
        apply_site(zones['_site'], zones, zone)
    _ZONES_LIVE.update(zones)                                       # 2026-11-21: for the zone keep-off
    # the carpet runs further in the M3 corner whatever the target (stage 3
    # starts there): the slack follows M3, not the zone being driven to
    MAT_SLACK.update(ZONE_MAT_SLACK['M3'])
    MAT_SLACK['zone'] = (zones['M3'][0], zones['M3'][1])
    TUNE.update(ZONE_TUNE.get(zone, {}))
    zxy = HOME_XY if zone == 'HOME' else WATER_XY if zone == 'WATER' else (zones[zone][0], zones[zone][1])

    # 2026-11-21 (operator: "of course it can turn ... think practically"): an M1/M3 hug run, and the HOME run that
    # retraces one, plan and steer at HUG_R_MIN
    _hug_r = HUG_HEADON and zone in PINNED_HEADON
    if HUG_HEADON and zone == 'HOME':
        try:
            _hug_r = json.load(open(ROUTE_F)).get('target') in PINNED_HEADON
        except Exception:
            _hug_r = False
    if _hug_r and HUG_R_MIN < R_MIN:
        print('  HUG RADIUS: plans and steers at %.0f mm (not %.0f)%s' % (HUG_R_MIN, R_MIN,
              ' - retracing an M1/M3 route' if zone == 'HOME' else ''), flush=True)
        globals()['R_MIN'] = HUG_R_MIN
    if _WARM.get('n') is not None:
        n = _WARM['n']                  # 2026-12-02 WARM START: the node was made + fed before the press
    else:
        rclpy.init()
        n = Pursuit()
    backoff = 0.0
    _early = {}
    if '--from-home' in sys.argv and zone == 'M3' and PLACE_FROM_TREES and '--no-place' not in sys.argv \
            and not _simple_on(zone):
        # 2026-11-21 (operator: "Plan shouldnt be 10S! It should be 4S max"): the trees' camera frame is captured while
        # ROS is still finding the pose and scan topics
        def _early_cap():
            _early['z'] = _camera_capture(n, '/tmp/fpms_place_0.npz', wait_s=8.0)
        _early['t'] = threading.Thread(target=_early_cap, daemon=True)
        _early['t'].start()

    # STOP BY SIGNAL (2026-10-25): robot-power off sends SIGINT, but rclpy's own
    # handler swallowed it (dry-run test: still running after 1 s, -9 needed, so
    # nothing zeroed the wheels for ~2 s). Installed AFTER rclpy.init, these win.
    def _sig_stop(signum, frame):
        try:
            for _ in range(5):
                n.pwm_pub.publish(Int32MultiArray(data=[0, 0, 0, 0]))   # an FPMS turn may be running
                n.spin_pub.publish(Int32(data=0))
                n.pub.publish(Twist())
                time.sleep(0.02)
            print('\n  STOP (signal %d) - wheels zeroed, ending the drive' % signum, flush=True)
        finally:
            os._exit(3)
    for _sg in (signal.SIGINT, signal.SIGTERM):
        signal.signal(_sg, _sig_stop)
    try:
        if not n.wait():
            print('  no pose or scan feed')
            if '--json' in sys.argv:
                print(json.dumps({'ok': False, 'target': zone,
                                  'why': 'no pose or scan feed'}))
            return 1
        start_pose = n.ap
        _YR_ZONE[0] = zone                  # the per-zone curve slip (YR_SLIP_ZONE)
        backoff = 0.0
        # SENSOR DISPATCH (Cortex passes --from-home): a run nobody pressed must
        # start in the start box AND with the LiDAR agreeing it is there - the
        # pose node reads HOME after every boot even when the rover is not
        # (2026-10-23: booted at the M3 corner, lock 0.19, pose said HOME).
        placed = False
        _pre, _pre_t = {}, None
        if '--from-home' in sys.argv and zone == 'M3' and PLACE_FROM_TREES and '--no-place' not in sys.argv \
                and not _simple_on(zone):
            # 2026-11-21 (operator: "Plan shouldnt be 10S! It should be 4S max"): the LiDAR survey runs WHILE the
            # camera measures the trees - both need the rover still; the pose is changed only after the survey
            def _pre_survey():
                p0 = tuple(n.ap)
                r = n.obstacles(seconds=START_SURVEY_S)
                _pre.update(res=r, p0=p0, p1=tuple(n.ap))
            _pre_t = threading.Thread(target=_pre_survey, daemon=True)
            _pre_t.start()
            ok_pl, pwhy = _place_from_trees(n, go, before_apply=_pre_t.join, early=_early)
            if not ok_pl:
                # 2026-11-25 operator: "even if there is this issue, be smart enough to continue and find a way to M1".
                # The tree placement is an EXTRA fix; when it is not trusted, fall back to the LiDAR-locked pose and carry
                # on. The HOME-gate + LiDAR lock check below still refuses a start that is NOT on HOME / not confirmed,
                # and M1's own camera-locate then finds the cup. (M3 already skips this via the simple planner.)
                print('  placement from the trees not trusted (%s) - continuing on the LiDAR pose' % pwhy, flush=True)
                _pre_t.join()
                placed = False
            else:
                print('  START from the trees: %s' % pwhy, flush=True)
                placed = True
        if '--from-home' in sys.argv and zone != 'HOME':
            p = n.ap
            off = math.hypot(p[0] - HOME_XY[0], p[1] - HOME_XY[1])
            why = None
            # 2026-11-17 operator: "code it so it can run from wherever it is" - no HOME position gate any more;
            # the LiDAR must CONFIRM the pose wherever the rover stands (that check is what catches a rover that
            # booted elsewhere while its pose says HOME). The HOME leg plans its own way back when the run did not
            # start on HOME (load_route / "planning HOME instead").
            if START_ANYWHERE and not on_mat((p[0], p[1])):
                why = 'the pose (%.0f, %.0f) is off the mat' % (p[0], p[1])
            elif not (START_ANYWHERE or placed) and (off > START_GATE_MM or abs(wrap(p[2] - HOME_FACE)) > START_HEAD_GATE_DEG):
                why = 'the pose is (%.0f, %.0f) hdg %.0f, not HOME' % (p[0], p[1], p[2])
            else:
                if off > START_GATE_MM:
                    print('  START ANYWHERE: from (%.0f, %.0f) hdg %.0f, %.0f mm from HOME - the LiDAR must confirm it'
                          % (p[0], p[1], p[2], off), flush=True)
                t_w = time.time()
                why = n.lock_bad(FOREST_START_MIN, True)
                while why and time.time() - t_w < START_WAIT_S:
                    time.sleep(0.1)
                    why = n.lock_bad(FOREST_START_MIN, True)
                if why:
                    why = 'the LiDAR does not confirm HOME (%s)' % why
            if why:
                print('  REFUSING a sensor-dispatched %s run: %s - %s'
                      % (zone, 'the pose is not confirmed' if START_ANYWHERE else 'it starts only from HOME', why))
                if '--json' in sys.argv:
                    print(json.dumps({'ok': False, 'target': zone, 'why': why}))
                return 2
            if zone == 'M1':
                # M1 CAMERA LOCATE (2026-11-03): on HOME and confirmed - find the real M1 cup before planning.
                new_xy, cwhy = (None, 'coordinate site - the stored point IS the target') if COORD_MODE else camera_locate(n, zone, zxy)
                if new_xy is not None:
                    print('  CAMERA: %s' % cwhy)
                    zxy = new_xy
                    zones[zone] = [round(new_xy[0], 1), round(new_xy[1], 1)] + list(zones[zone][2:])
                else:
                    print('  CAMERA: %s - using the stored %s (%.0f, %.0f)' % (cwhy, zone, zxy[0], zxy[1]))
        if go and zone != 'HOME':
            ROUTE['segments'] = []          # record what this run does
            if zone == 'GOTO' and '--keep-route' in sys.argv:
                # FIRELINE (2026-11-18, operator: "create firelines by spraying water"): the next burst point carries
                # on the record of the GOTO it stands at the end of (no back-off - that is --chain's, for markers), so
                # HOME retraces the whole line. Strict, like --chain: a lost record would retrace only this leg.
                rt, kwhy = load_route(n.ap)
                if rt is not None and rt.get('target') != 'GOTO':
                    rt, kwhy = None, 'the recorded run is %s, not a fireline point' % rt.get('target')
                if rt is None:
                    print('  REFUSING the next fireline point: %s' % kwhy)
                    if '--json' in sys.argv:
                        print(json.dumps({'ok': False, 'target': zone, 'why': kwhy}))
                    return 2
                ROUTE['segments'] = list(rt['segments'])
                print('  FIRELINE: carrying on the record (%d segment(s)) - HOME retraces the whole line'
                      % len(rt['segments']))
            if '--chain' in sys.argv:
                # CHAINED (2026-10-25, M3 -> M1 with no HOME between): carry on
                # the record of the run it stands at the end of, so HOME
                # retraces BOTH, last first. Strict - an unusable record would
                # leave HOME retracing only this leg, ending by the last marker.
                rt, cwhy = load_route(n.ap)
                if rt is None:
                    print('  REFUSING a chained %s run: %s' % (zone, cwhy))
                    if '--json' in sys.argv:
                        print(json.dumps({'ok': False, 'target': zone, 'why': cwhy}))
                    return 2
                ROUTE['segments'] = list(rt['segments'])
                print('  CHAIN: carrying on from the %s run of %s (%d segments) - HOME retraces both'
                      % (rt['target'], rt.get('saved'), len(rt['segments'])))
        if zone == 'HOME':
            rt, rwhy = load_route(n.ap)
            if rt is not None:
                # a run that did not START on HOME (it began by a marker) retraces to
                # where it began, not HOME (review: ended 929 mm out) - plan instead
                s0 = next((q for q in rt['segments'] if 'back' not in q), None)
                a = None if s0 is None else (s0['at'] if 'turn' in s0 else s0['drive'][0][:2])
                if a is not None and math.hypot(HOME_XY[0] - a[0], HOME_XY[1] - a[1]) <= RETRACE_SHIFT_MAX:
                    return retrace_home(n, rt, go)
                rt, rwhy = None, 'the recorded %s run did not start on HOME' % rt['target']
            off = math.hypot(n.ap[0] - HOME_XY[0], n.ap[1] - HOME_XY[1])
            if off <= HOME_FIX_MAX_MM:
                # already AT home: nothing to plan, just square up and close in
                print('  %s - the rover is %.0f mm / %+.1f deg from HOME: settling on it'
                      % (rwhy, off, wrap(n.ap[2] - HOME_FACE)))
                if not go:
                    print('\n  (dry-run only - nothing published. pass --go to drive)')
                    return 0
                finish_home(n, [])
                return 0
            print('  %s - planning HOME instead' % rwhy)
        if _pre_t is not None:
            _pre_t.join()
            obs, nsc = _pre.get('res') or (None, 0)
            p0, p1, q = _pre.get('p0'), _pre.get('p1'), tuple(n.ap)
            if p0 is None or math.hypot(p1[0] - p0[0], p1[1] - p0[1]) > 15.0 or abs(wrap(p1[2] - p0[2])) > 1.0:
                print('  the pose moved during the parallel survey - surveying again', flush=True)
                obs, nsc = n.obstacles()
            elif obs and (math.hypot(q[0] - p0[0], q[1] - p0[1]) > 1.0 or abs(wrap(q[2] - p0[2])) > 0.05):
                # the trees moved the pose (standing still): carry the surveyed points into the corrected pose
                c0, s0 = math.cos(math.radians(p0[2])), math.sin(math.radians(p0[2]))
                c1, s1_ = math.cos(math.radians(q[2])), math.sin(math.radians(q[2]))
                moved_obs = []
                for ox, oy in obs:
                    bx, by = (ox - p0[0]) * c0 + (oy - p0[1]) * s0, -(ox - p0[0]) * s0 + (oy - p0[1]) * c0
                    moved_obs.append((q[0] + bx * c1 - by * s1_, q[1] + bx * s1_ + by * c1))
                obs = moved_obs
                print('  survey (taken while the camera measured) carried into the corrected pose: %.0f mm / %+.1f deg'
                      % (math.hypot(q[0] - p0[0], q[1] - p0[1]), wrap(q[2] - p0[2])), flush=True)
        else:
            obs, nsc = n.obstacles()
        if obs is None:
            print('  only %d scan sweeps - not planning blind' % nsc)
            if '--json' in sys.argv:
                print(json.dumps({'ok': False, 'target': zone,
                                  'why': 'only %d scan sweeps' % nsc}))
            return 1
        if placed:
            # 2026-11-21 evening, THE CAUSE of M3 18:03 + 18:20 (operator: "started curving 2 s too late, took a wrong wide
            # curve ... didn't face the zone"): start_pose was read BEFORE the trees moved the pose (18:20: route planned
            # from (240, 227), the rover stood at (412, 242); 18:03: (206, 270) vs (98, 258)), so the run-in turn, the
            # approach and the whole route were laid out from the wrong spot - and recorded from it, so HOME did not retrace.
            if go:
                start_pose = tuple(n.ap)
            elif getattr(n, '_dry_place', None) is not None:
                q_d, p_d = tuple(n._dry_place), tuple(n.ap)
                c0, s0 = math.cos(math.radians(p_d[2])), math.sin(math.radians(p_d[2]))
                c1, s1_ = math.cos(math.radians(q_d[2])), math.sin(math.radians(q_d[2]))
                moved_obs = []
                for ox, oy in obs:
                    bx, by = (ox - p_d[0]) * c0 + (oy - p_d[1]) * s0, -(ox - p_d[0]) * s0 + (oy - p_d[1]) * c0
                    moved_obs.append((q_d[0] + bx * c1 - by * s1_, q_d[1] + bx * s1_ + by * c1))
                obs = moved_obs
                start_pose = q_d
                print('  DRY RUN: planning from the trees\' placement (%.0f, %.0f) %.1f, as a --go run would' % q_d,
                      flush=True)
        n_seen = len(obs)
        obs_scan = add_hidden_depth(_drop_target(obs, zone, zxy), (start_pose[0], start_pose[1]))
        obs = obs_scan + marker_points(zones, zone, shrink=MARKER_SHRINK)   # smooth
        obs_legs = obs_scan + marker_points(zones, zone)                    # legs
        # STAGE 3: back off a marker before planning HOME (see BACKOFF_STEPS)
        if zone == 'HOME':
            near = min((math.hypot(v[0] - n.ap[0], v[1] - n.ap[1]) for v in zones.values()
                        if isinstance(v, list) and len(v) >= 2), default=1e9)
            if near < BACKOFF_NEAR:
                moves, s1, bwhy = choose_departure(n.ap, zone, zxy, obs, obs_legs)
                print('  a marker is %.0f mm away: leave it first - %s' % (near, bwhy))
                if moves is None:
                    # 2026-12-02 step 6 (operator: never refuse; this left R1 stranded by the marker): no CHECKED
                    # departure. Back straight out the way it came in, as far as the strip behind stays clear and on
                    # the carpet (back_off also has its own live rear guard), then plan HOME from there.
                    d_fb = _fallback_backoff(n.ap, obs_legs)
                    h_fb = math.radians(n.ap[2])
                    moves = [('back', d_fb)] if d_fb > 0.0 else []
                    s1 = (n.ap[0] - d_fb * math.cos(h_fb), n.ap[1] - d_fb * math.sin(h_fb), n.ap[2])
                    print('  no checked departure (%s) - %s, then planning HOME from there (operator: never refuse)'
                          % (bwhy, ('backing straight out %.0f mm' % d_fb) if d_fb > 0.0
                                   else 'nothing behind is clear, so planning from here'), flush=True)
                d = sum(v for k, v in moves if k == 'back')
                if go:
                    for k, v in moves:
                        if k == 'back':
                            got = n.back_off(v)
                            backoff += got
                            print('    backed off %.0f mm (planned %.0f)' % (got, v))
                        else:
                            rw, rerr = n.turn_to(v)
                            print('    turned in place to %.0f deg, residual %+.1f' % (rw, rerr))
                    print('  departure done - surveying again from (%.0f, %.0f)' % (n.ap[0], n.ap[1]))
                    start_pose = n.ap
                    obs, nsc = n.obstacles()
                    if obs is None:
                        print('  only %d scan sweeps after the back-off - not planning blind' % nsc)
                        return 1
                    n_seen = len(obs)
                    obs_scan = add_hidden_depth(obs, (n.ap[0], n.ap[1]))
                    obs = obs_scan + marker_points(zones, zone, shrink=MARKER_SHRINK)
                    obs_legs = obs_scan + marker_points(zones, zone)
                else:
                    backoff = d
                    start_pose = s1
        # LEAVE THE LAST MARKER FIRST (2026-10-25): a chained run starts docked at
        # the previous marker, its nose ~110 mm off it. Back off ALONG THE TRACK
        # it came in on - the shortest of CHAIN_BACK from which this zone plans -
        # so HOME skips the back-off exactly (see record_back).
        if zone != 'HOME':
            others = [math.hypot(v[0] - n.ap[0], v[1] - n.ap[1]) for k, v in zones.items()
                      if k != zone and isinstance(v, list) and len(v) >= 2]
            near = min(others, default=1e9)
            if near < BACKOFF_NEAR:
                b, s1, mode, straight, blocked = choose_chain_leave(n.ap, zone, zxy, obs, obs_legs)
                if s1 is None:
                    cwhy = mode
                    # the explicit flag: zone_plan's own reasons say 'not clear' too (review)
                    b = 0.0 if blocked else CHAIN_BACK[-1]
                    print('  a marker is %.0f mm away and no back-off gives a %s route (%s)%s'
                          % (near, zone, cwhy, ' - backing off %.0f mm and planning from there' % b if b else ''))
                    mode, straight = 'planned after', not ROUTE.get('segments')
                    if b > 0:              # so the dry run plans from where --go would be
                        hr = math.radians(n.ap[2])
                        s1 = (n.ap[0] - b * math.cos(hr), n.ap[1] - b * math.sin(hr), n.ap[2])
                if b > 0:
                    print('  a marker is %.0f mm away: leave it first - back %.0f mm %s, then a %s route'
                          % (near, b, 'straight' if straight else 'along the way it came', mode))
                    if go:
                        x0, y0 = n.ap[0], n.ap[1]
                        got = n.back_off(b) if straight else _back_along_track(n, b)
                        record_back(x0, y0, n.ap[0], n.ap[1])
                        backoff += got
                        print('    backed off %.0f mm - surveying again from (%.0f, %.0f)' % (got, n.ap[0], n.ap[1]))
                        start_pose = n.ap
                        obs, nsc = n.obstacles()
                        if obs is None:
                            print('  only %d scan sweeps after the back-off - not planning blind' % nsc)
                            return 1
                        n_seen = len(obs)
                        obs_scan = add_hidden_depth(_drop_target(obs, zone, zxy), (n.ap[0], n.ap[1]))
                        obs = obs_scan + marker_points(zones, zone, shrink=MARKER_SHRINK)
                        obs_legs = obs_scan + marker_points(zones, zone)
                    elif s1 is not None:
                        backoff = b
                        start_pose = s1
        if '--chain' in sys.argv and zone != 'HOME' and backoff > 0:
            dg, dh, dwhy = direct_plan(zone, zxy, start_pose, _obs_np(obs_legs))
            if dg is not None:
                print('  DIRECT to %s from here: %s' % (zone, dwhy))
                return run_direct(n, zone, zxy, start_pose, dg, dh, go, _obs_np(obs_legs))
            print('  DIRECT to %s is not clear from here (%s) - planning instead' % (zone, dwhy))
        print('=' * 70)
        print('  %s in ONE FLUID MOTION (pure pursuit)' % zone)
        print('=' * 70)
        print('  rover at (%.0f, %.0f) hdg %.1f | %s at (%.0f, %.0f)'
              % (start_pose[0], start_pose[1], start_pose[2], zone, zxy[0], zxy[1]))
        report_home(n, start_pose)
        # ROUTE: DETERMINISTIC, from the live scan (obstacles() now surveys
        # cleanly with the pose fixed - one object ~(300,1100)). The Nav2 Smac
        # planner proved UNRELIABLE here (its live-scan costmap clutters and the
        # goal goes unreachable), so M3 routes itself: pick_goal picks the
        # standoff, plan_route goes direct or via one lane around the obstacle.
        det = getattr(n, 'obs_detail', []) or []
        strong = len([f for f in det if f >= 0.60])
        nsol, nedge = getattr(n, 'obs_cells', (len(obs), 0))
        print('  %d solid obstacle cell(s) + %d edge cell(s) surveyed from %d sweeps '
              '(%d seen in >=60%% of them, solidity floor %.0f%%); %d real edge points,'
              ' clearance needed %.0f mm'
              % (nsol, nedge, nsc, strong, OBS_FRAC * 100, n_seen, NEED))
        print('  stage 2: + hidden depth (objects up to %.0f mm) + known markers -> %d planning points'
              % (OBS_MAX_DIM, len(obs)))
        start = (start_pose[0], start_pose[1])
        if zone in PINNED_HEADON and HUG_HEADON and TIGHT_NEED < NEED:
            # 2026-11-21 operator: "It should HUG obstacle" - plan close (TIGHT_NEED) from the start
            print('  HUG: %s plans at %.0f mm clearance (~%.0f mm of air beside the body), not %.0f'
                  % (zone, TIGHT_NEED, TIGHT_NEED - sf.ROVER_HALF, NEED), flush=True)
            globals()['NEED'] = TIGHT_NEED
            _HUG_ROUTE[0] = True                         # routes bend once, right beside the obstacle
        if zone == 'M1' and M1_STRAIGHT and '--no-straight' not in sys.argv:
            return run_m1_straight(n, zone, zxy, start_pose, obs_legs, go)
        if _simple_on(zone):
            import simple_planner as _sp
            _dump = os.environ.get('M3_DUMP_PLAN') or (os.path.expanduser('~/m3_last_plan_input.json') if go else None)
            if _dump:                                     # 2026-12-02: every real run keeps the planner's exact inputs
                try:
                    json.dump({'zone': zone, 'start': list(start_pose), 'goal': list(zxy), 'obs': [list(o) for o in obs_legs],
                               'obs_scan': [list(o) for o in obs_scan], 'goal_r': SIMPLE_GOAL_R,
                               'bounds': arena_bounds(), 'warm': _WARM.get('n') is not None, 't': time.time()},
                              open(_dump, 'w'))
                except Exception as e:
                    print('  (plan dump failed: %s)' % e)
            pts_s, s_why, s_dt = _sp.plan((start_pose[0], start_pose[1]), zxy, obs_legs, goal_r=SIMPLE_GOAL_R,
                                          bounds=arena_bounds())
            print('  SIMPLE PLANNER (%.2f s): %s' % (s_dt, s_why), flush=True)
            pk, pin_why = None, s_why
            if pts_s is not None:
                try:
                    from nav_msgs.msg import Path as _NavPath
                    _pp = n.create_publisher(_NavPath, '/fpms/simple_path', 5)
                    _pp.publish(_sp.to_ros_path(n, pts_s))
                except Exception as e:
                    print('  (could not publish /fpms/simple_path: %s)' % e)
                gl = pts_s[-1]
                pk = (math.hypot(zxy[0] - gl[0], zxy[1] - gl[1]), gl,
                      math.degrees(math.atan2(zxy[1] - gl[1], zxy[0] - gl[0])), pts_s, 'SIMPLE shortest path')
            else:
                print('  REFUSING: the simple planner found no route (%s)' % s_why, flush=True)
                if '--json' in sys.argv:
                    print(json.dumps({'ok': False, 'target': zone, 'why': 'simple planner: %s' % s_why}))
                return 1
        else:
            pk, pin_why = pinned_goal_site(zone, zxy, start_pose, obs)
        if pk is None and zone in PINNED_HEADON and TIGHT_NEED < NEED:
            # 2026-11-21 (operator 11-20: "M3 shouldnt be straight legs. Its S-curve"): one more try at TIGHT_NEED
            need_keep = NEED                       # the planners read the module's NEED at call time
            pk2, why2 = None, 'not tried'
            try:
                globals()['NEED'] = TIGHT_NEED
                pk2, why2 = pinned_goal_site(zone, zxy, start_pose, obs)
            finally:
                if pk2 is None:
                    globals()['NEED'] = need_keep
            if pk2 is not None:
                # the rest of THIS run plans at TIGHT_NEED too (the step-before-turn re-plan, the run-in) - else the
                # first-turn check's step re-plans at 255 and drops the curve again
                print('  TIGHT S-CURVE: no smooth route keeps %.0f mm (%s); one keeps %.0f - this run plans at %.0f, '
                      'before straight legs' % (need_keep, pin_why, TIGHT_NEED, TIGHT_NEED), flush=True)
                pk, pin_why = pk2, why2
        pinned_used = pk is not None
        if pk is not None:
            print('  using the PINNED goal for %s' % zone)
        else:
            if zone in PINNED_GOALS:
                print('  the pinned goal for %s was REJECTED by this scan: %s'
                      % (zone, pin_why))
            if zone in PINNED_HEADON:
                # HEAD-ON ONLY (2026-11-04): M1's cup is below the LiDAR - a sweep or legs goal can stop the nose on it
                print('  %s is head-on only - no sweep; straight legs only if no smooth route, to goals at least %.0f mm '
                      'from it (2026-11-20)' % (zone, PINNED_HEADON[zone][1]))
            elif zone != 'HOME':          # HOME is one place: no sweep around it
                print('  falling back to the sweep')
                pk = pick_reachable_goal(zxy, start_pose, obs)
        # the smooth route's first turn is made where the rover stands - by M3
        # in stage 3 - so it must clear the body it sweeps, like any leg turn
        if pk is not None:
            _ri = run_in_target(pk[3], start_pose)
            _need = min(turn_air_needed(start_pose[2], _ri), RUN_IN_PIVOT_AIR)
            _air = pivot_air(start, start_pose[2], _obs_np(obs_legs), _ri)
            if _air < _need:
                print('  the smooth route starts with a %+.0f deg turn that sweeps within %.0f mm'
                      ' of something (needs %.0f) - not from here'
                      % (wrap(_ri - start_pose[2]), _air, _need))
                stp = step_before_turn(n, zone, zxy, start_pose, obs, obs_legs, go)   # 2026-11-18
                if stp is not None:
                    start_pose, pk = stp
                    start = (start_pose[0], start_pose[1])
                else:
                    pk = None
        # every marker gets the straight-legs fallback (was the pinned zones only:
        # chain cycle 1, 2026-10-25, backed out of M3 facing 140 deg - the M1
        # sweep found nothing, while legs found 2 in 0.3 s from the same spot)
        # a PINNED goal keeps its own stand-off (2026-11-04: M3 moved onto its measured box made the proven pin 237 mm
        # away, over NEAR_OK 220, and the run fell to straight legs)
        if (pk is None or (pk[0] > NEAR_OK and not pinned_used)) and (zone not in PINNED_HEADON or pk is None):
            # 2026-11-20 (operator: "it needs to be smarter"): head-on zones (M1 / M3) fall back to straight legs too -
            # only when no smooth route exists, and leg_goals keeps them at their head-on stand-off or further
            print('  one smooth motion %s - trying straight legs + in-place turns'
                  % ('finds no goal' if pk is None else
                     'stops %.0f mm from %s (more than %.0f)' % (pk[0], zone, NEAR_OK)))
            legs, lwhy = plan_legs(zone, zxy, start_pose, obs_legs)
            if legs is not None:
                rc_l = run_legs(n, zone, zxy, legs, obs_legs, go, h_start=start_pose[2])
                sp_ms = next((int(a.split('=', 1)[1]) for a in sys.argv if a.startswith('--spray=')), 0)
                if go and sp_ms > 0 and zone != 'HOME' and _spray_ok(n, zone):
                    spray_here(n, min(sp_ms, 10000), zone)      # 2026-11-20: a legs drive that REACHED sprays too (M1: always)
                return rc_l
            print('  straight legs: %s' % lwhy)
        if pk is None:
            print('  no goal near %s is reachable in one smooth motion' % zone)
            if go and backoff:
                save_route(zone, n)           # it moved (left the last marker): let HOME retrace that
            # A REFUSAL IS STILL AN ANSWER. Without this, Cortex reported
            # "could not parse the rover's answer" and showed the banner -
            # which told the operator nothing about why it would not drive.
            if '--json' in sys.argv:
                print(json.dumps({'ok': False, 'target': zone,
                                  'why': 'no goal near %s is reachable in ONE '
                                         'SMOOTH MOTION - try m3-grid, which '
                                         'drives straight legs and in-place '
                                         'turns instead' % zone}))
            return 1
        so, goal, gyaw, path, why = pk
        print('  goal (%.0f, %.0f) face %.1f | %.0f mm from %s | route: %s, %d legs'
              % (goal[0], goal[1], gyaw, so, zone, why, len(path)))
        for i, w in enumerate(path):
            print('      %d  (%4.0f, %4.0f)' % (i, w[0], w[1]))

        # RUN-IN: a stationary turn to aim at the path before the fluid drive.
        ri_want = run_in_target(path, start_pose)
        ri_turn = wrap(ri_want - start_pose[2])
        print('  run-in: turn %+.0f deg in place to heading %.0f, THEN pursuit'
              % (ri_turn, ri_want))

        # clearance is the planner's job (keepout mask); dry-run checks that the
        # pursuit TRACKS the planned path, stays on the mat, and stays drivable.
        # Sim from the LIVE position, aimed where the run-in turn will leave it
        # (see simulate).
        arrived, traj, clear, tight = simulate(path, start_pose, goal, obs)
        if '--json' in sys.argv:
            # Cortex plan display: the SMOOTH simulated curve (downsampled) so the
            # map draws ONE FLUID MOTION, plus the run-in turn so the readout shows
            # 'turn N deg, then one smooth motion'.
            _step = max(1, len(traj) // 40)
            _pth = [[round(traj[0][0], 1), round(traj[0][1], 1)]]
            for _k in range(_step, len(traj), _step):
                _pth.append([round(traj[_k][0], 1), round(traj[_k][1], 1)])
            _pth.append([round(goal[0], 1), round(goal[1], 1)])
            print(json.dumps({'ok': arrived, 'target': zone,
                'goal_arena': [round(goal[0], 1), round(goal[1], 1), round(gyaw, 1)],
                'zone_arena': [round(zxy[0], 1), round(zxy[1], 1)],
                'standoff_mm': round(so, 1),
                'turn_deg': round(ri_turn, 1),          # the run-in in-place turn
                'heading_now': round(start_pose[2], 1),  # heading before the turn
                'backoff_mm': round(backoff, 1),
                'heading_after': round(ri_want, 1),     # heading the turn aims to
                'path': _pth}))
            return 0 if arrived else 2
        dist = sum(math.hypot(traj[i + 1][0] - traj[i][0],
                              traj[i + 1][1] - traj[i][1])
                   for i in range(len(traj) - 1))
        print('\n  --- dry-run (forward-simulated pursuit) ---')
        print('    sim end (%.0f,%.0f) on_mat=%s | goal on_mat=%s | mat x[%.0f,%.0f] y[%.0f,%.0f]'
              % (traj[-1][0], traj[-1][1], on_mat(traj[-1]), on_mat(goal),
                 EDGE - MAT_SLACK['left'], MAT_W - EDGE, EDGE,
                 MAT_H - EDGE + MAT_SLACK['top']))
        print('    arrives:        %s' % ('YES' if arrived else 'NO'))
        print('    path length:    %.0f mm over %d steps (~%.1f s)'
              % (dist, len(traj), len(traj) * CMD_DT))
        print('    tightest radius: %s (drivable >= %.0f mm)'
              % (('%.0f mm' % tight) if tight else 'straight', R_MIN))
        print('    min clearance:   %s (body half %.0f + air %.0f)'
              % (('%.0f mm' % clear) if clear is not None else 'nothing near',
                 sf.ROVER_HALF, OBS_AIR))
        ok = (arrived and (clear is None or clear >= sf.ROVER_HALF + 10.0)
              and (tight is None or tight >= R_MIN - R_MIN_TOL))
        print('    VERDICT: %s' % ('one fluid motion reaches %s safely' % zone
                                   if ok else 'NOT a safe single motion'))
        if not go:
            print('\n  (dry-run only — nothing published. pass --go to drive)')
            return 0 if ok else 2
        if not ok:
            # 2026-11-28 operator "M3 should NEVER simply refuse - it should find a way, moving forward": the dry-run is a
            # CONSERVATIVE pre-check. The live FRONT GUARD stops at anything real and the pose-free camera homing finds the
            # maple, so the DRIVE itself is safe. Move forward anyway instead of refusing - a refusal is not an answer.
            print('\n  the simulated motion is not a clean single move - DRIVING ANYWAY, forward: the live guard + camera '
                  'homing handle it (operator: never simply refuse)', flush=True)

        # ---- RUN-IN ALIGNMENT TURN (stationary), THEN pursuit ----
        print('\n  --- run-in alignment turn (stationary) ---')
        x0, y0, h0 = n.ap
        rw, rerr = n.run_in_turn(path)
        print('    aimed to %.0f deg, residual %+.1f deg' % (rw, rerr))
        record_turn(x0, y0, h0, n.ap[2])

        # ---- DRIVE: continuous pursuit at RATE Hz ----
        # strict lock to START (at HOME), the drive floor while moving - the
        # 22:26 run planned the perfect route and was stopped mid-curve at
        # (495,1622) by a steady 0.42 under the strict 0.45
        pts = []
        dock = zxy if zone in DOCK_ZONES else None
        look_at = None
        if LOOK_DOCK and zone in LOOK_ZONES and '--no-look' not in sys.argv and (zone in LOOK_DEPTH_ZONES or zone in TREE_ZONES
                                                                               or _look_exists(zone)):
            look_at = (zxy, LOOK_AT_MM)
        res = drive_path(n, path, goal, LEG_SCORE_MIN, False,
                         start_min=FOREST_START_MIN if _near_home(n.ap) else LEG_SCORE_MIN,
                         record=pts, dock=dock, look_at=look_at,
                         home=zxy if zone in LIVE_HOME_ZONES else None, edge_curve=(zone == 'M1' and EDGE_CURVE_ON))
        record_drive(pts)
        if res == 'look':
            n.look_found = None
            got, lwhy = camera_retarget(n, zone, zxy, goal, obs)
            print('  CAMERA (docking only): %s' % lwhy)
            if got is not None:
                zxy, goal, path = got
                dock = zxy if zone in DOCK_ZONES else None
            elif zone in PINNED_HEADON:
                # RE-PLAN FROM HERE (M1 #19 2026-11-04): standing still let the pose catch up ~50 mm, it restarted
                # 30-38 mm off the old route with ~420 mm to go and swerved right onto it. A fresh line from where it
                # stands has no offset to steer out; the old route stays the fallback.
                q = n.ap
                rp, rwhy = plan_route((q[0], q[1]), goal, obs)
                if rp is not None and rwhy == 'direct':
                    # a CLEAR STRAIGHT LINE only (plan_route: nothing within NEED of it). Not simulate(): M1 goals sit
                    # past the sim's carpet limit, so a short straight line can end a sim step "off the mat" 49 mm out
                    path = rp
                    print('  re-planned the last %.0f mm from where it stands (a clear straight line) - no offset to steer out'
                          % math.hypot(goal[0] - q[0], goal[1] - q[1]))
                elif rp is not None:
                    print('  the line from here is not clear (%s) - resuming the planned route' % rwhy)
                else:
                    print('  no re-plan from here (%s) - resuming the planned route' % rwhy)
            x0, y0, h0 = n.ap
            rw, rerr = n.run_in_turn(path)
            record_turn(x0, y0, h0, n.ap[2])
            pts = []
            # 2026-11-27: M1 ARCS onto the tree now - the dock confirmed it (colour+shape), live homing steers the
            # final stretch onto the camera depth object so it ends CENTRED, instead of a straight line + face turn
            res = drive_path(n, path, goal, LEG_SCORE_MIN, False, record=pts, dock=dock,
                             home=zxy if zone in LIVE_HOME_ZONES else None, edge_curve=(zone == 'M1' and EDGE_CURVE_ON))
            record_drive(pts)
        res = live_avoid(n, zone, zxy, path, goal, res, dock)
        if zone in TREE_ZONES and getattr(n, 'home_lock', None) is not None:
            n.look_found = n.home_lock     # 2026-11-27: the live-homed tree is the latest/closest estimate - face + spray on it
        fnd = getattr(n, 'look_found', None)
        centred = False
        lidar_seen = False                        # the LiDAR saw the box: never fall back to the coordinate after that
        lock = getattr(n, 'home_lock', None) if zone in LIVE_HOME_ZONES else None
        ctr_gate = CENTER_GATE_MM
        if lock is None and zone in LIVE_HOME_ZONES and res in ('arrived', 'docked') and _maple_homing(zxy):
            ctr_gate = MAPLE_FIRST_R_MM                # around the POINT (not a measured lock): the maple radius
            # 2026-11-16: no maple lock on the way in (the 250 mm rule can leave none) - still CENTRE: look for the maple
            # around M3's point (the camera's colour + shape maple only; nothing in view = step toward the point)
            print('  CENTRE: no lock on the way in - looking for the maple around %s\'s point' % zone)
            lock = (zxy[0], zxy[1])
        if zone in LIDAR_CENTER_ZONES and res in ('arrived', 'docked') and lock is not None:
            # CENTRE ON THE LOCKED BOX (2026-11-04, M3 #40 replay): a box-sized LiDAR face, else the CAMERA (under ~220 mm
            # the LiDAR sees only part of the box), else the lock's own bearing. Never the stored point.
            lidar_seen = True
            blind_step = None                        # the last blind step (box not in view), to undo a second miss
            ctr_turns = 0                            # 2026-11-20: centring turns made with the box in view
            cam_cap = 0                              # 2026-11-27: deliberate camera stills taken when the live maple stream is empty
            for k in range(1, 6):                    # 2026-11-15: 5, so a stale-lock search can step up to ~48 deg
                t_s, h_prev = time.time(), None
                while time.time() - t_s < (CENTER_SETTLE_MAX_S if k > 1 else 0.5):
                    time.sleep(0.3)                   # the pose lags 2-3 s after a turn; the camera must look AFTER the turn
                    h_now = n.ap[2]
                    fresh = getattr(n, 'cam_objs_t', 0.0) > t_s + 0.2
                    if k > 1 and h_prev is not None and abs(wrap(h_now - h_prev)) < 0.5 and fresh:
                        break
                    h_prev = h_now
                q = n.ap
                cs = [c for c in _home_candidates(n, lock, q) if math.hypot(c[1] - lock[0], c[2] - lock[1]) <= ctr_gate]
                if not cs and _maple_homing(zxy):
                    # 2026-11-16 M3 #107: the lock was the wrong spot (-41 deg = RIGHT, the maple was on the LEFT). The maple
                    # in view within FIRST_R of the stored point and nearer to it than the lock replaces the lock.
                    dl = math.hypot(lock[0] - zxy[0], lock[1] - zxy[1])
                    alt = [c for c in _home_candidates(n, zxy, q) if math.hypot(c[1] - zxy[0], c[2] - zxy[1])
                           <= min(MAPLE_FIRST_R_MM, dl - 50.0)]
                    if alt:
                        c = min(alt, key=lambda c: math.hypot(c[1] - zxy[0], c[2] - zxy[1]))
                        print('  CENTRE %d: RE-LOCK - the lock (%.0f, %.0f) is not in view; the maple is at (%.0f, %.0f), %.0f mm '
                              'from the marker' % (k, lock[0], lock[1], c[1], c[2], math.hypot(c[1] - zxy[0], c[2] - zxy[1])))
                        lock = n.home_lock = (c[1], c[2])
                        cs = [c]
                stale = not cs
                if cs:
                    c = min(cs, key=lambda c: (c[0] != 'LiDAR', math.hypot(c[1] - lock[0], c[2] - lock[1])))
                    b, why = c[3], '%s: %.0f mm away, %.0f wide' % (c[0], c[4], c[5])
                    if c[0] == 'maple':
                        # 2026-11-27 operator "overturned a little": the maple centroid bearing jitters +-17 deg frame to
                        # frame (leaves/edges shift the middle). MEDIAN several readings, standing still, so the aim is a
                        # stable value and the centring converges instead of chasing a bouncing single frame.
                        bs = [b]
                        for _ in range(MAPLE_MEDIAN_N - 1):
                            time.sleep(0.12)
                            mcs = [cc for cc in _home_candidates(n, lock, n.ap)
                                   if cc[0] == 'maple' and math.hypot(cc[1] - lock[0], cc[2] - lock[1]) <= ctr_gate]
                            if mcs:
                                bs.append(min(mcs, key=lambda cc: math.hypot(cc[1] - lock[0], cc[2] - lock[1]))[3])
                        bs.sort()
                        if len(bs) >= 3:
                            bmed = bs[len(bs) // 2]
                            print('    maple bearing: median %+.1f of %d samples [%s]'
                                  % (bmed, len(bs), ', '.join('%+.0f' % x for x in bs)), flush=True)
                            b = bmed
                else:
                    b, why = wrap(math.degrees(math.atan2(lock[1] - q[1], lock[0] - q[0])) - q[2]), 'the locked box (nothing box-sized in view)'
                e = b - FACE_CENTER_TARGET_DEG           # turn so the box middle sits at the operator's aim
                # 2026-11-28: the LiDAR-base aim was REMOVED. The maple foliage is BELOW the scan plane, so
                # lidar_face_center has no maple cluster - with the pose jumped its +-50 deg window swept onto a WALL and
                # it aimed -99 deg (turned -101). The LiDAR is for OBSTACLES only; the CAMERA is the only maple sensor.
                if stale and _maple_homing(zxy) and cam_cap < CENTER_CAM_CAPTURES:
                    # 2026-11-27 operator "use the coordinate and camera": no live maple -> the aim above is the STORED
                    # point, which is ~200 mm off the real maple, so facing it UNDER-CURVES. The nose is roughly on the
                    # maple now (in the camera's view) - take a deliberate still, find the REAL maple, and refine onto it.
                    cam_cap += 1
                    cap = None
                    try:
                        zc, _cwhy = _camera_capture(n, '/tmp/fpms_m3_centre.npz', wait_s=4.0)
                        cap = maple_from_capture(n, zc, zxy) if zc is not None else None
                    except Exception as _ex:              # noqa: BLE001
                        print('  CENTRE %d: CAMERA capture failed (%s) - keeping the coordinate aim' % (k, _ex), flush=True)
                    if cap is not None:
                        off = math.hypot(cap[1] - zxy[0], cap[2] - zxy[1])
                        lock = n.home_lock = (cap[1], cap[2])
                        b, why, stale, blind_step = cap[3], 'CAMERA still: %.0f mm, %.0f wide' % (cap[4], cap[5]), False, None
                        e = b - FACE_CENTER_TARGET_DEG
                        print('  CENTRE %d: CAMERA re-find - the REAL maple is %+.1f deg, %.0f mm away (%.0f mm from the stored point)'
                              % (k, b, cap[4], off), flush=True)
                if stale and blind_step is not None:
                    # NEVER STEP BLIND TWICE (Rover 2 session 2026-11-16): still not in view after one blind step = the step
                    # went the wrong way or too far - go BACK to where it was last seen, and stop searching.
                    print('  CENTRE %d: still not in view after a blind %+.0f - stepping back %+.0f and stopping the search'
                          % (k, blind_step, -blind_step))
                    x0, y0, h0 = n.ap
                    got = micro_turn(n, -blind_step) if abs(blind_step) <= RUN_IN_TOL else n.turn_to(wrap(n.ap[2] - blind_step))[1]
                    record_turn(x0, y0, h0, n.ap[2])
                    break
                if not stale:
                    blind_step = None
                if stale and abs(e) > STALE_LOCK_STEP_DEG:
                    # BOX NOT IN VIEW (2026-11-15 M3 19:32, operator: "it TURNED at the zone, couldn't find it"): a stale
                    # lock is a direction, not a target - CENTRE 1 swung +36.3 blind and overshot the maple (~+26) by ~10.
                    # Step toward it at most STALE_LOCK_STEP_DEG, then LOOK again; the box-face / camera centring above
                    # takes over the moment the box is in view.
                    step = math.copysign(STALE_LOCK_STEP_DEG, e)
                    print('  CENTRE %d: box NOT in view - the stale lock says %+.1f; stepping %+.0f and looking again'
                          % (k, e, step))
                    x0, y0, h0 = n.ap
                    got = micro_turn(n, step) if abs(step) <= RUN_IN_TOL else n.turn_to(wrap(n.ap[2] + step))[1]
                    record_turn(x0, y0, h0, n.ap[2])
                    blind_step = step
                    continue
                print('  CENTRE %d: the box middle is %+.1f deg from the nose (%s); aim %+.1f -> %+.1f to go'
                      % (k, b, why, FACE_CENTER_TARGET_DEG, e))
                if abs(e) <= FACE_CENTER_TOL_DEG:
                    print('    centred')
                    centred = True
                    break
                if ctr_turns >= CENTER_MAX_TURNS:
                    print('    %d centring turns made - %+.1f to go is close enough: spraying (2026-11-20, docking was too slow)'
                          % (ctr_turns, e))
                    centred = True
                    break
                ctr_turns += 1
                x0, y0, h0 = n.ap
                h_rec = None                             # audit F: the heading to record, when the IMU measured the turn
                if abs(e) > RUN_IN_TOL:
                    ask = e * CENTER_TURN_FRAC           # short of the box, never past it: it stays in the camera's view
                    if abs(ask) <= RUN_IN_TOL:
                        ask = e                          # 2026-11-20: small IMU turns deliver 25-64 % - ask the FULL error
                        # 2026-11-18 operator "it overcurved again": box -5.3 from the nose, ask -4.8 - turn_to SKIPS
                        # anything <= RUN_IN_TOL ("already within 6.0"), 5 times, and it sprayed ~7 deg off. Turn it
                        # on the board IMU instead (StrongTurnR1 handles a 5 deg turn)
                        got = imu_turn_by(n, ask, 'centre on the box')
                        h_rec = wrap(h0 + got)
                        print('    turned %+.1f of the %+.1f error on the board IMU (asked %+.1f, %.0f %%: short of the box)'
                              % (got, e, ask, 100 * CENTER_TURN_FRAC))
                    else:
                        rw, rerr = n.turn_to(wrap(n.ap[2] + ask))
                        print('    turned %+.1f of the %+.1f error (%.0f %%: short of the box, never past), residual %+.1f'
                              % (ask, e, 100 * CENTER_TURN_FRAC, rerr))
                else:
                    got = micro_turn(n, e)
                    print('    micro turn %+.1f deg (asked %+.1f)' % (got, e))
                record_turn(x0, y0, h0, n.ap[2] if h_rec is None else h_rec)
        elif zone in LIDAR_CENTER_ZONES and res in ('arrived', 'docked'):
            # CENTRE ON THE BOX THE LiDAR SEES (M3 #39 2026-11-04): relative to the rover, no pose, no map
            homed = getattr(n, 'home_target', None)
            if homed is not None:
                lidar_seen = True                     # homing found the box: never turn to the stored point after this
            for k in range(1, 4):
                time.sleep(0.4)                       # a fresh scan after the stop / last turn
                fc = lidar_face_center(n, homed if homed is not None else zxy)
                if fc is None:
                    print('  CENTRE: no box face in the LiDAR scan near %s - facing its coordinate instead' % zone)
                    break
                b, npts, wid, rng = fc
                lidar_seen = True
                print('  CENTRE %d: box face %d points, %.0f mm wide, %.0f mm away; its middle is %+.1f deg from the nose'
                      % (k, npts, wid, rng, b))
                if abs(b) <= FACE_CENTER_TOL_DEG:
                    print('    centred')
                    centred = True
                    break
                x0, y0, h0 = n.ap
                if abs(b) > RUN_IN_TOL:
                    rw, rerr = n.turn_to(wrap(n.ap[2] + b))
                    print('    turned %+.1f (proven turn), residual %+.1f' % (b, rerr))
                else:
                    got = micro_turn(n, b)
                    print('    micro turn %+.1f deg (asked %+.1f)' % (got, b))
                record_turn(x0, y0, h0, n.ap[2])
        if zone in FACE_ZONES and res in ('arrived', 'docked') and not centred and not lidar_seen:
            # FACE THE MARKER (2026-11-04 M3 #38 "severely undercurved, missed M3"): the nose heading at arrival depends on
            # the crab, not the plan - turn onto the camera-found box (M3) or the marker's coordinate
            tree_locked = zone in TREE_ZONES and fnd is not None
            if fnd is None or (zone not in LOOK_DEPTH_ZONES and not tree_locked):
                fnd = (zxy[0], zxy[1])
            q = n.ap
            want = math.degrees(math.atan2(fnd[1] - q[1], fnd[0] - q[0]))
            if tree_locked:
                _fb = CAM_FACE_BIAS_ZONE.get(zone, CAM_FACE_BIAS_DEG)
                want = wrap(want + _fb)                      # the operator's "a bit more right" for Puerto Rico (M1: -3 since 11-17)
                print('  FACE THE TREE: locked at the camera stop at (%.0f, %.0f) - facing it from the LIVE pose (%.0f, %.0f), '
                      'incl. the operator\'s %+.0f deg' % (fnd[0], fnd[1], q[0], q[1], _fb))
            dh = wrap(want - q[2])
            print('  FACE THE MARKER: %s at (%.0f, %.0f), %.0f mm away, %+.1f deg from the nose'
                  % ('the camera\'s box' if getattr(n, 'look_found', None) is not None and zone in LOOK_DEPTH_ZONES
                     else zone, fnd[0], fnd[1], math.hypot(fnd[0] - q[0], fnd[1] - q[1]), dh))
            if abs(dh) > FACE_FOUND_TOL_DEG:
                x0, y0, h0 = n.ap
                rw, rerr = n.turn_to(want)
                record_turn(x0, y0, h0, n.ap[2])
                print('    turned to %.0f deg, residual %+.1f' % (rw, rerr))
        if zone in CAM_FACE_ZONES and res in ('arrived', 'docked'):
            if zone in TREE_ZONES and getattr(n, 'look_found', None) is not None:
                print('  (the close look does not steer: the tree was locked at the camera stop, where it was all in view)')
            else:
                face_prop_with_camera(n, zone, (zxy[0], zxy[1]))
        if zone == 'M3' and go and res in ('arrived', 'docked'):
            _m3_spray_backoff(n, lock if lidar_seen else None, zxy)      # 2026-11-20: "150mm too close to M3"
        save_route(zone, n)
        if res == 'refused':
            return 1
        if zone == 'HOME':
            if res == 'arrived':
                finish_home(n, obs_legs)
            return _home_exit(n)
        rc_m = _marker_exit(zone, zxy, n, res)
        spray_ms = next((int(a.split('=', 1)[1]) for a in sys.argv if a.startswith('--spray=')), 0)
        if go and spray_ms > 0 and zone != 'HOME' and _spray_ok(n, zone):
            spray_here(n, min(spray_ms, 10000), zone)
        return rc_m
    finally:
        # SAFETY: zero /cmd_vel on ANY exit (arrival, guard, Ctrl-C, error) so
        # the driver never holds the last velocity. The driver watchdog is the
        # backstop if this process is hard-killed.
        try:
            n.stop()
        except Exception:
            pass
        # IT MOVED, SO HOME MUST BE ABLE TO RETRACE IT (review): a refusal after the
        # chain back-off returned without saving, and HOME then PLANNED from beside
        # M3 - the planner route that did the +123 deg turn and pose jump.
        try:
            if go and backoff and ROUTE.get('segments') and not ROUTE.get('saved'):
                save_route(zone, n)
        except Exception:
            pass
        n.ev.set()
        time.sleep(0.2)          # let the spin thread exit before shutdown
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    sys.exit(main())
