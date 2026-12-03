#!/usr/bin/env python3
"""FPMS mission executor — "go to a zone on command, and come back perfectly".

Owns exactly one MQTT verb, `mission`, and one job: drive to one or more named
arena targets in order, dock and hold at each, and return to the start pose
facing the start heading. It publishes /cmd_vel while a mission runs and nothing
at all when one does not.

TERMINOLOGY, because two things were both called a "leg"
========================================================
    LEG      one stage of a route: the drive from wherever the rover is to ONE
             target. A single-target mission is a one-leg route. `MAX_SEGMENTS`
             and the hold are per LEG.
    SEGMENT  one commanded motion — a turn, or one bounded straight run.
             `split_legs` cuts a leg's straight-line distance into these.

MULTI-LEG ROUTES
================
`ROUTES` chains single-target missions into one run: `patrol` visits the
top-RIGHT zone, then the top-LEFT zone, then the water station, and retraces the
WHOLE path home. Legs are named by their single-target mission id, so a route
and the missions it is built from can never disagree about where a target is.

The route is not three missions in a row. Three missions would each retrace home
and set off again — four crossings of the arena instead of two, and three
separate chances for the re-face to be wrong. One route accumulates every
measured motion into a single list and unwinds it once.

WHY dead reckoning IS THE DEFAULT BACKEND
=========================================
Two backends are implemented and selectable per command:

  deadreckon  turn-then-drive segments, closed loop on /odom pose and integrated
              gyro Z, with a RETRACE return. No ROS navigation stack, no map, no
              AMCL, no costmaps.   <-- THE DEFAULT
  nav2        NavigateToPose goals (the action `nav2_simple_commander` wraps),
              feedback monitored and republished as progress.

`deadreckon` is the default because it is the only one of the two that has ever
worked on this rover. The prior autonomy (`/home/ubuntu/fpms_phase6_LATEST.py`)
drove exactly this way — turn, drive, stop, measure, retrace — with dead
reckoning as its ONLY localisation, and it logged 0.6 % distance error and
+/-1-4 degrees per turn. Its tuned constants are carried over below by name.

Nav2 is not the default because it has never driven this rover. `backend:
"nav2"` refuses with a specific reason until its action server is actually up.
That refusal is a feature: it names the missing link instead of driving against
a pose nobody has verified. See NAV2_BRIEF.md section 7.

WHERE THE POSE COMES FROM, AND WHY IT IS NAMED IN EVERY PAYLOAD
===============================================================
"deadreckon" is the driving STRATEGY — turn, drive, stop, measure. It is not a
claim about where the rover thinks it is. Those are separate, and conflating
them is how a route ends up drawn confidently from a guessed origin.

    deadreckon      no absolute fix has ever been adopted; the anchor is the
                    ASSUMED start pose. R2_COORDINATES.md section 6a measures
                    this at +/-40-75 mm per 1 m leg and 50-150 mm absolute, with
                    the two largest terms — assumed start position and heading —
                    unobservable by odometry at any level of tuning.
    slam_anchored   the anchor was last re-established from a `map` -> `odom`
                    transform taken AT REST, and dead reckoning has carried it
                    forward for at most one bounded segment since.

There is no third state and the two are never averaged. Every telemetry payload,
every planned route and every leg of the mission report carries `pose_source`,
because "leg 3 ran on dead reckoning because localisation dropped" is the answer
to "why was this run 8 cm out", and it only exists if it was recorded as it
happened rather than reconstructed afterwards.

THE ARENA HAS NO WALLS — do not reach for the wall fit in fpms_odom_tf.py.
Measured on the live scan: 350 of 360 bins return, minimum 861 mm, median
1983 mm, maximum 6000 mm. There is no 1.2 m box to fit, and a fit with nothing
to fit either refuses or latches onto four unrelated surfaces and reports a
confident wrong pose. Localisation here is scan matching against the real room.

WHY THE RETRACE IS THE VALUABLE PART
====================================
The return does not re-plan — and this holds for a three-leg route exactly as it
does for a one-leg one. It replays the MEASURED outbound motions in reverse
order with their signs flipped:

    outbound   turn +44.7 deg (asked 45), drive +302 mm (asked 300), drive ...
    return     ... drive -302 mm, turn -44.7 deg

Every motion is undone by the number that was actually measured, not by the
number that was requested. So a turn that came out 2 degrees short is undone 2
degrees short, and the two errors cancel BY CONSTRUCTION rather than being
carried home and added to. That is why "come back perfectly" worked before, and
why it keeps working with no SLAM, no AMCL and no Nav2 running.

The return also drives BACKWARDS along the outbound path rather than turning
around. Two 180 degree turns are two more chances to be wrong, and undoing the
outbound turns in reverse leaves the rover already facing the start heading when
it arrives — the re-face is a small correction, not the plan. The LiDAR is 360
degrees, so the obstacle guard simply watches the rear cone instead of the front
one while reversing (see `front_clearance_mm(..., reverse=True)`).

Say the consequence out loud, because it is the one thing about a multi-leg
route that surprises people: a `patrol` reverses along ALL THREE legs on the way
back — roughly 2.2 m of reversing, past both zones, without stopping at them.
That is not a bug to be optimised away with a short fresh plan from the last
target. A fresh plan carries every millimetre of accumulated drift home with it;
the retrace cancels it. The retrace is the longer route and the accurate one,
and accuracy is what the operator asked for when they said "come back".

The one condition under which that argument stops holding is LOCALISATION. With
a live `map` -> `odom` fix, "where am I" is an observation rather than an
integral, so a fresh plan home carries no accumulated drift and `return:
"planned"` becomes the better choice. It is available and it is NOT the default:
it is refused at accept time when no fix has been adopted, and re-checked at the
moment of use, because localisation can drop during the outbound run. Falling
back to the retrace loses nothing but the shortcut — and it is never silent, the
report says which strategy actually drove.

THE SPEED CONSTRAINT — READ THIS BEFORE "FIXING" THE DOCK SPEED
===============================================================
The firmware's velocity loop regulates INTEGER encoder counts per 10 ms. One
count per period is 0.0145 m/s on the wire; below that the setpoint is under a
single count and the feedback is pure quantisation noise. Measured: wire 0.0041
stalls then lurches, wire 0.012 is noise, wire 0.100 is clean. The 200-of-400
PWM dead zone is a 50 % duty feed-forward, so commanded duty is either 0 or
50-100 %. There is no gentle duty and there is no slow setpoint.

CONSEQUENCE, AND THE SINGLE MOST COUNTER-INTUITIVE THING IN THIS FILE:

    SLOW DOCKING IS SHORT BOUNDED SEGMENTS WITH FULL STOPS BETWEEN THEM.
    IT IS NOT A LOW CONTINUOUS VELOCITY.

DOCK_MPS is therefore deliberately EQUAL to CRUISE_MPS. The dock is slow because
each burst covers DOCK_STEP_MM and then stops dead, not because the wheels turn
slower. Average approach speed lands near 0.05 m/s while every individual burst
runs at a speed the loop can actually hold.

If you are reading this because the dock looks jerky and you are about to lower
DOCK_MPS: lowering it produces stall-then-lurch, which is worse and less
controlled, not smoother. It is quantisation, not tuning; the real fix is the
firmware's encoder/wheel constants. Shorten DOCK_STEP_MM — but not below
MIN_MOVE_MM, and read the next section before you try.

...AND THERE IS A FLOOR ON HOW SHORT A BURST CAN BE
===================================================
"Slow is short bursts" has a limit that the first draft of this file walked
straight past. Measured on this rover (WHEELS OFF, free-spinning — see the
caveat below):

    pulse 0.25 s  ->  no motion at all
    pulse 0.35 s  ->  MOVES, about 0.18 per pulse

A velocity setpoint is not raw duty. The firmware's PID has to converge on it,
and below roughly a third of a second it never gets there — the burst ends while
the wheels are still deciding whether to turn. So MIN_PULSE_S is a real physical
floor, and every commanded motion has to be longer than it or it is not a slow
motion, it is no motion:

    MIN_MOVE_MM = CRUISE_MPS * MIN_PULSE_S * 1000   ~= 63 mm at 0.18 m/s
    MIN_TURN_DEG = degrees(TURN_RADPS * MIN_PULSE_S) ~= 9 deg at 0.45 rad/s

DOCK_STEP_MM, MIN_LEG_MM, BEARING_TOL_DEG and HEADING_TOL_DEG are all raised to
those floors at import, loudly, in CFG_NOTES. A 40 mm dock burst and a 4 degree
correction turn were both below the floor and would simply not have moved the
rover — and the stall detector would then have aborted the mission blaming the
firmware dead zone. A correction the chassis cannot express is REPORTED, never
commanded.

**EVERY PULSE NUMBER ABOVE WAS MEASURED WITH THE WHEELS OFF THE GROUND.** Under
load the floor can only be longer, never shorter, so treating these as the floor
is the safe direction to be wrong in — but MIN_PULSE_S must be re-measured on
the floor before any distance figure from this file is trusted.

THE MOTOR LAYOUT IS MIRRORED — EVERY TURN IS BACKWARDS FROM WHAT THIS CODE
ORIGINALLY ASSUMED
==========================================================================
Rewired 2026-08-01 while chasing a dead cable:

    M1 = FRONT-RIGHT (was front-left)    M3 = FRONT-LEFT (was front-right)
    M2 = REAR-RIGHT  (was rear-left)     M4 = REAR-LEFT  (was rear-right)

The firmware still treats M1/M2 as one side and M3/M4 as the other, so FORWARD
is unaffected and every distance constant survives. But the two sides have
swapped places physically, so a commanded +angular.z now rotates the chassis the
other way. That is `TURN_WIRE_SIGN`, and it is applied at exactly ONE place —
`MissionNode.publish`, the single point angular.z reaches the wire — so the turn
primitive and the heading hold inside a drive are corrected together. The prior
working code carried the identical constant for the identical reason
(`TURN_SIGN = -1  # PHASE5: flipped — new chassis turns opposite`, phase6_latest.py).

Two consequences worth stating out loud:

  * The HEADING HOLD is the dangerous half, not the turn. A turn is closed loop
    on the gyro and would at least notice; a heading-hold correction with the
    wrong sign is POSITIVE FEEDBACK, and the rover spirals while every number in
    the log looks reasonable.
  * `TURN_WIRE_SIGN = -1` is DERIVED FROM THE REWIRING, NOT MEASURED. So `_turn`
    carries a wrong-way detector: signed gyro progress that goes backwards past
    TURN_WRONG_WAY_DEG aborts the mission naming this constant. A wrong guess
    therefore costs one 10-degree twitch, not a driven-into-the-wall mission.
    Settle it with one teleop `turn` and set FPMS_MISSION_TURN_WIRE_SIGN.

The board's own odom YAW is mirrored by the same rewiring — which is one more
reason heading here is integrated from /imu (a physical sensor, unaffected) and
never read from an orientation quaternion.

WHICH YAW IS USED FOR WHAT, AND WHY THEY ARE NOT INTERCHANGEABLE
================================================================
There are two yaws and this file used to conflate them, which quietly corrupted
the one measurement the retrace depends on.

    BOARD YAW   pose.pose.orientation on /odom_raw. Same frame as that message's
                pose.position, arbitrary origin, mirrored by the rewiring.
    GYRO YAW    integrated /imu angular_velocity.z. True rotation, arbitrary
                origin, unaffected by wiring.

Projecting an odom-frame displacement (dx, dy) onto the GYRO yaw is a frame
error: the two agree only if the gyro integral happened to be zero at the same
instant and orientation the board's odom frame was zeroed, which nothing
arranges. NAV2_BRIEF.md section 3a prescribes the fix and `fpms_teleop.py`
`summarize_leg` and `fpms_odom_tf.py` `travel_sign()` both already do it:

    along = dx*cos(BOARD_yaw) + dy*sin(BOARD_yaw)      # same message, same frame

So: distance and its SIGN come from the board yaw; heading control, turn
measurement and the arena heading come from the gyro. If the board publishes an
identity orientation this degenerates to `dx`, which is exactly the signed
quantity NAV2_BRIEF's measured table was read from — the identity case is the
measured case, not a fallback.

THE ORIGIN MUST BE RE-ZEROED AFTER EVERY BOOT
=============================================
The origin file teleop writes survives reboots. The board's odometry does not —
it restarts at 0. A reference captured at odom (9.2, 11.9) therefore places a
freshly-booted rover at (-9182, -11926) mm inside a 1200 mm arena, and this node
will plan a confident route from there. That happened.

`origin_is_stale()` refuses the file when it predates the current boot, and the
arena-bounds preflight refuses any mission whose start pose is outside the arena
at all. Both are cheap, both are checked before anything moves, and either one
alone would have caught it.

ARM, AND WHY IT IS A PAYLOAD KEY AND NOT A VERB
===============================================
Motion is refused unless the operator has armed the rover, and any abort, stop,
completion or ARM_TIMEOUT_S of silence disarms it again. Arming lives in the
`mission` payload (`{"arm": true}`) rather than in a new MQTT verb because this
service owns exactly one verb: a second one would have to be mirrored into
fpms_rover_agent's SILENT_VERBS or it would race a bogus "unknown command" nack
onto the dashboard, and that is a change in a file this work does not own.
Previews and probes stay allowed while disarmed — they command nothing.

WHAT THE BOARD ACTUALLY PROVIDES — `{"probe": "encoders"}`
==========================================================
There is no per-wheel encoder topic on this rover. The board publishes an
INTEGRATED pose and a chassis twist on `/odom_raw` and nothing else: no tick
counts, no per-wheel velocities, no duty, no current, no stall flags. The prior
working code read four tick counters straight off a Rosmaster board over serial;
that protocol cannot address this ESP32 board at all, which is why Rosmaster_Lib
returns version -1 and four zeros here. Those zeros mean WRONG PROTOCOL, not
stopped wheels.

So the probe reports what exists and NAMES WHAT DOES NOT, and it refuses to
synthesise the rest. Dividing an integrated pose back into four wheel counts
would produce numbers that look like measurements, agree with each other by
construction, and could never show the one thing per-wheel counts are for — that
one wheel is doing something different from the others. The dead rear-left cable
was found by a yaw-drift symmetry test, not by reading counts, and a fabricated
count would have hidden it.

It also publishes `twist.linear.x` and the pose-derived displacement for the
SAME interval side by side. That pair is the single measurement that settles the
sign inversion, and it costs nothing to carry.

WHAT IN THIS FILE IS MEASURED, AND WHAT IS NOT
==============================================
Nothing below has been measured on the loaded rover, and none of it should be
quoted as if it had. They are advertised as `unverified` in events/online for
exactly that reason.

    TURN_WIRE_SIGN = -1     DERIVED from the rewiring, never observed. Backed by
                            a wrong-way abort so a wrong value costs one twitch.
    MIN_PULSE_S = 0.35      Measured WHEELS OFF. Under load it can only be
                            longer, so it is the safe direction to be wrong in —
                            but MIN_MOVE_MM, MIN_TURN_DEG, DOCK_STEP_MM,
                            BEARING_TOL_DEG and HEADING_TOL_DEG all derive from
                            it, so re-measuring it moves the whole envelope.
    # FPMS firmware takes /cmd_vel in real m/s. 6.1 described the stock
# firmware's saturated loop, not a gain; keeping it would command 6x speed.
CMD_SCALE = 1.0         Measured once, free-spinning, on the linear axis
                            only. Applying it to rotation is an assumption that
                            can only turn the rover slower than asked.
    LiDAR mount calibration UNVERIFIED (fpms_lidar_ros.py:164-168). A wrong
                            rotation sign mirrors every scan, so the map is built
                            mirrored, matches itself perfectly, and localises the
                            rover confidently into a reflected room.

COEXISTENCE WITH fpms-teleop — COMPANION CHANGES REQUIRED BEFORE THIS SHIPS
==========================================================================
1. fpms_teleop.py currently claims `mission` in TELEOP_ACTIONS and answers it
   with a stub ack ("logged only, no navigation implemented"). That entry and
   `_cmd_mission` MUST BE DELETED when this service is installed. Both processes
   would otherwise answer the same verb, and the dashboard resolves a command on
   the FIRST reply for a (thing, action) pair — so an operator could see "no
   navigation implemented" for a mission that is at that moment driving.
   rover/test_commands.py has a cross-file check for exactly this class of bug.

2. teleop's control tick publishes a ZERO Twist heartbeat every 0.5 s while it
   is idle. That is correct when teleop owns the wire and fatal when it does
   not: interleaving 2 Hz zeros into this node's 20 Hz setpoint is precisely the
   stall-then-lurch described above. teleop must suppress that idle heartbeat
   while a mission owns the wire (cheapest form: latch on the freshness of
   `fpms/<thing>/telemetry/mission`, which teleop's existing MQTT client can
   subscribe), or be stopped for the duration.

   Until that lands, this node REFUSES TO START A MISSION rather than fight for
   the wire: preflight listens on /cmd_vel while commanding nothing, and any
   traffic it hears is a foreign writer and a specific nack. A refusal that
   names the other writer is worth more than a mission that lurches.

3. `stop` / `estop` / `auto_off` stay teleop's verbs. This node SUBSCRIBES them
   and ACTS on them — instant abort, wire commanded to zero — but PUBLISHES NO
   REPLY, exactly as fpms_rover_agent stays silent on teleop's verbs. Acting
   without answering is the only way two processes can both honour a stop
   without racing each other's acknowledgement.

FRAMES
======
Arena geometry is mirrored from `frontend/src/lib/arena.ts`, which is the single
source of truth. It is mirrored as the same FRACTIONS of ARENA_MM (0.30 zone
side, 0.04 margin) that that file uses, not as pre-computed millimetres, so a
rescale there stays a one-number change here too. Zone centres are DERIVED.

    world/arena  origin BOTTOM-LEFT, +x right, +y up, millimetres.
                 heading in degrees CCW from +x; 90 = up the arena = FORWARD.
    odom         the board's own frame, metres, arbitrary origin and rotation.

`Anchor` maps one to the other. With no external localisation the anchor is the
ASSUMED start pose (ROVER_START, heading 90) — the same assumption the dashboard
renders behind its "POSE: SIMULATED" badge — and telemetry says so with
`pose_assumed: true`. Every consumer must treat a missing pose field as missing;
an unguarded read of one blanked the whole dashboard once already.

SAFETY POSTURE
==============
  * Commands arrive on paho's network thread and only set state. All motion runs
    on ONE worker thread, which is the only publisher of a non-zero Twist.
  * `stop` sets a halt latch that `DriveIO.publish` itself honours, so the worker
    cannot emit a non-zero Twist after a stop even if it is mid-segment.
  * Abort is by POLLING, never by sleeping: the worker checks the abort set at
    every 20 Hz tick and inside every settle, so a stop lands in <= ~50 ms.
  * Bounded by ceilings the payload cannot raise: per-segment timeout, total
    mission timeout, hard clamps in real m/s immediately before the wire.
  * Aborts on: stop command, micro-ROS link loss, low battery, an obstacle
    inside the stop distance in the cone the rover is moving towards, a stalled
    segment, and either timeout.

This module is importable WITHOUT rclpy or paho installed, so the geometry —
waypoint derivation, segment planning, retrace inversion, heading wrap — can be
tested off-robot.
"""

import heapq
import json
import math
import os
import signal
import threading
import time
from collections import deque
from dataclasses import dataclass

# ROS and MQTT are optional AT IMPORT TIME on purpose: everything above the
# "REQUIRES ROS" banner is pure arithmetic and is unit-tested on a laptop that
# has neither. Nothing below the banner is reachable without them, and main()
# refuses to start rather than pretending.
try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                           HistoryPolicy)
    from geometry_msgs.msg import Twist, PoseStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, BatteryState
    from std_msgs.msg import UInt16, Int32MultiArray, Float32, Bool
    HAVE_ROS = True
    ROS_IMPORT_ERROR = ""
except Exception as _e:                                     # pragma: no cover
    HAVE_ROS = False
    ROS_IMPORT_ERROR = str(_e)
    Node = object

try:
    import paho.mqtt.client as mqtt
    from paho.mqtt.client import CallbackAPIVersion
    HAVE_MQTT = True
    MQTT_IMPORT_ERROR = ""
except Exception as _e:                                     # pragma: no cover
    HAVE_MQTT = False
    MQTT_IMPORT_ERROR = str(_e)

# Nav2 is optional even on the robot — it is not installed yet, and the backend
# that needs it must nack with the reason rather than crash the service.
try:
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionClient
    HAVE_NAV2 = True
    NAV2_IMPORT_ERROR = ""
except Exception as _e:                                     # pragma: no cover
    HAVE_NAV2 = False
    NAV2_IMPORT_ERROR = str(_e)

# tf2 is optional for the same reason Nav2 is: the LOCALISATION FIX this node
# consumes (`map`->`odom`, the REP-105 edge an absolute correction is allowed to
# move) is published by whatever is localising — slam_toolbox or AMCL — and until
# that bringup lands, nothing publishes it. Missing tf2, or a missing transform,
# must degrade this node to dead reckoning with a stated reason, never prevent it
# starting.
#
# NOTE the landmine in NAV2_BRIEF.md section 6b: `tf_transformations` is
# installed and BROKEN (a user-local NumPy 2.x shadows the system one). It is
# deliberately not imported; quaternion->yaw is two lines of `yaw_from_quat`.
try:
    from tf2_ros import Buffer, TransformListener
    from rclpy.time import Time as RclTime
    HAVE_TF2 = True
    TF2_IMPORT_ERROR = ""
except Exception as _e:                                     # pragma: no cover
    HAVE_TF2 = False
    TF2_IMPORT_ERROR = str(_e)


# ===================================================================== CONFIG
def load_config(path="/etc/fpms/config.env"):
    cfg = {}
    try:
        with open(path) as fh:
            for line in fh:
                line = line.strip()
                if line and not line.startswith("#") and "=" in line:
                    k, v = line.split("=", 1)
                    cfg[k] = v
    except Exception:
        pass
    return cfg


CFG = load_config()
THING = CFG.get("FPMS_THING_NAME", "rover2")
BROKER = CFG.get("FPMS_MQTT_HOST", "192.168.137.1")
PORT = int(CFG.get("FPMS_MQTT_PORT", "1883"))
USER = CFG.get("FPMS_MQTT_USER", "")
PASS = CFG.get("FPMS_MQTT_PASS", "")

# Written by teleop's `set_coordinate`. Read-only here: if the operator has told
# teleop where the rover really is, that beats this file's assumed start pose.
TELEOP_ORIGIN_FILE = "/home/ubuntu/.fpms_teleop_origin.json"
STARTED = time.time()

CFG_NOTES = []


def _cfg_float(key, default, lo, hi):
    """config.env override, clamped. Out-of-range is noted, never silent."""
    raw = CFG.get(key)
    if raw is None:
        return default
    try:
        v = float(raw)
    except Exception:
        CFG_NOTES.append(f"{key}={raw!r} not numeric; using {default}")
        return default
    if not math.isfinite(v) or not (lo <= v <= hi):
        CFG_NOTES.append(f"{key}={v} outside [{lo}, {hi}]; using {default}")
        return default
    return v


def _cfg_sign(key, default):
    """config.env override for a +1/-1 chassis polarity constant.

    Its own reader rather than `_cfg_float` with a [-1, 1] range, because 0 and
    0.5 are both inside that range and neither is a direction. A polarity that
    silently became 0 would stop every turn dead and look like a dead motor.
    """
    raw = CFG.get(key)
    if raw is None:
        return default
    s = str(raw).strip().lower()
    if s in ("1", "+1", "ccw", "normal"):
        return 1
    if s in ("-1", "cw", "mirrored", "flipped"):
        return -1
    CFG_NOTES.append(f"{key}={raw!r} is not +1 or -1; using {default:+d}")
    return default


def _cfg_choice(key, default, allowed):
    """config.env override restricted to a named set of behaviours.

    Its own reader rather than a bare `CFG.get`, because the value it carries
    (FPMS_MISSION_TURN_REF) selects WHICH SENSOR A TURN CLOSES ON, and a typo
    that fell through to a truthy string would silently pick a code path nobody
    chose. A misspelling is noted and the default stands, exactly as
    `_cfg_sign` refuses a polarity that is not +1 or -1.
    """
    raw = CFG.get(key)
    if raw is None:
        return default
    s = str(raw).strip().strip('"').strip("'").lower()
    if s in allowed:
        return s
    CFG_NOTES.append(f"{key}={raw!r} is not one of {sorted(allowed)}; "
                     f"using {default!r}")
    return default


def _boot_time():
    """Wall-clock seconds at which this machine booted, or None off-Linux.

    Used only to decide whether a file written before the last boot can still
    be believed. `/proc/uptime` rather than psutil: no dependency, and it is the
    same number `uptime` prints.
    """
    try:
        with open("/proc/uptime") as fh:
            up = float(fh.read().split()[0])
        return time.time() - up
    except Exception:
        return None


# ====================================================== ARENA (mirrors arena.ts)
# frontend/src/lib/arena.ts is the SINGLE SOURCE OF TRUTH for arena geometry.
# What is mirrored here is its DERIVATION, not its output: the same ARENA_MM and
# the same two fractions it uses (`const Z = 0.3 * ARENA_MM`, `const M = 0.04 *
# ARENA_MM`), so rescaling the arena there is still a one-number change here.
# Zone centres and the start pose are computed, never typed in.
#
# rover/tests parse arena.ts and compare it against these values, so a drift
# between the two files fails a test instead of driving the rover to the wrong
# corner.
# OPERATOR-MEASURED 2026-08-13. The arena is RECTANGULAR, not square.
ARENA_W_MM = 1000.0     # x extent (left-right), operator-measured 2026-08-14
ARENA_H_MM = 1200.0     # y extent (near-far), operator-measured 2026-08-14
# The occupancy grid and the planner costmap are square and sized off this one
# number, so it must be the LARGER extent or the far side of the arena falls
# outside the grid and mark() silently discards every return there.
ARENA_MM = max(ARENA_W_MM, ARENA_H_MM)
ZONE_FRAC = 0.10        # was 0.30 -- zones 3x smaller, operator request
MARGIN_FRAC = 0.04      # arena.ts: const M
ZONE_MM = ZONE_FRAC * ARENA_W_MM
MARGIN_MM = MARGIN_FRAC * ARENA_W_MM

# THE START BOX IS THE ROVER, NOT A ZONE. Wheelbase (rear axle to front axle)
# measured at 170 mm; adding one 65 mm wheel diameter gives the footprint the
# chassis actually occupies. Overridable once the width is measured too.
ROVER_LEN_MM = _cfg_float("FPMS_ROVER_LEN_MM", 235.0, 80.0, 600.0)
START_BOX_MM = ROVER_LEN_MM

# arena.ts: FORWARD_HEADING_DEG. +y is up and psi is CCW from +x, so "up the
# arena" is 90 and nothing else.
FORWARD_HEADING_DEG = 90.0

# Rects anchored BOTTOM-LEFT, exactly as arena.ts ZONES.
ZONES = {
    "zone-a": {"label": "ZONE A", "x_mm": MARGIN_MM,
               "y_mm": ARENA_H_MM - MARGIN_MM - ZONE_MM,         # top-left
               "w_mm": ZONE_MM, "h_mm": ZONE_MM},
    "zone-b": {"label": "ZONE B", "x_mm": ARENA_W_MM - MARGIN_MM - ZONE_MM,
               "y_mm": ARENA_H_MM - MARGIN_MM - ZONE_MM,         # top-right
               "w_mm": ZONE_MM, "h_mm": ZONE_MM},
    "water-station": {"label": "WATER", "x_mm": MARGIN_MM,
                      "y_mm": MARGIN_MM,                         # bottom-left
                      "w_mm": ZONE_MM, "h_mm": ZONE_MM},
}

# arena.ts ROVER_START: the bottom-right start box, nose FORWARD.
ROVER_START = {
    "x_mm": ARENA_W_MM - MARGIN_MM - START_BOX_MM / 2.0,
    "y_mm": MARGIN_MM + START_BOX_MM / 2.0,
    "heading_deg": FORWARD_HEADING_DEG,
}


def zone_center(zone_id):
    """Centre of a zone rect, world mm. Derived, so a rescale follows for free."""
    z = ZONES[zone_id]
    return (z["x_mm"] + z["w_mm"] / 2.0, z["y_mm"] + z["h_mm"] / 2.0)


# The four single-target missions. `home` is the start pose, not a zone rect,
# and is the only one with a heading requirement of its own.
MISSIONS = ("m1", "m2", "water", "home")


def mission_target(name):
    """(x_mm, y_mm, final_heading_deg or None) for a single-target mission."""
    if name == "m1":
        x, y = zone_center("zone-a")
        return x, y, None
    if name == "m2":
        x, y = zone_center("zone-b")
        return x, y, None
    if name == "water":
        x, y = zone_center("water-station")
        return x, y, None
    if name == "home":
        return ROVER_START["x_mm"], ROVER_START["y_mm"], ROVER_START["heading_deg"]
    raise KeyError(name)


# WHICH PHYSICAL CORNER EACH NAME MEANS — READ BEFORE WRITING ANY LABEL
# =====================================================================
# The mission ids are historical and they do NOT line up with what an operator
# says out loud. Standing behind the rover at the start box:
#
#     the zone STRAIGHT AHEAD (top-right, `zone-b`) is mission `m2`
#     the FAR zone (top-left, `zone-a`)             is mission `m1`
#
# so the operator's spoken "Zone 1" — meaning the one in front of them — is the
# code's `m2`. Nothing is renumbered here: renaming ids to match one operator's
# vocabulary would silently change what every stored command, log line and
# dashboard button means. Instead every operator-facing string names the CORNER,
# because a corner is the one description that cannot be read two ways.
TARGET_LABEL = {
    "m1": "top-LEFT zone (zone-a, the far zone from the start box)",
    "m2": "top-RIGHT zone (zone-b, straight ahead of the start box)",
    "water": "bottom-LEFT water station",
    "home": "start box, bottom-RIGHT, facing up the arena",
}


# ====================================================================== ROUTES
# A ROUTE is an ordered list of single-target missions driven back to back
# without returning between them, finished by ONE retrace of the whole thing.
#
# Legs are named by their single-target mission id rather than by coordinates so
# there stays exactly one definition of where each target is (`mission_target`).
# A route therefore cannot drift away from the single-target mission it is built
# from — they are the same numbers by construction.
#
# WHY THIS ORDER (m2 -> m1 -> water) AND NOT ANOTHER
# --------------------------------------------------
# Two orders tie for shortest at 2232 mm of outbound travel: m2->m1->water and
# water->m1->m2. Both walk three sides of the arena perimeter with two 90 deg
# turns; every other permutation needs a diagonal and costs 300-600 mm more.
# The tie is broken by the FIRST leg: the rover starts at the bottom-right
# facing 90 deg, which points exactly at m2, so leg 1 needs NO turn at all. Each
# turn is worth +/-1-4 deg of heading error that every later leg inherits, so
# the order that spends zero turns before the first drive is the one to take.
# It also happens to match the order an operator reads out ("zone in front,
# then the far zone, then water"), which is a nice accident and not the reason.
ROUTES = {
    "patrol": {
        "label": "ALL TARGETS",
        "legs": ("m2", "m1", "water"),
        # Operator-facing, corner-named. Never "zone 1 then zone 2".
        "describe": ("top-RIGHT zone, then top-LEFT zone, then the bottom-LEFT "
                     "water station, then RETRACE the whole path back to the "
                     "start box"),
    },
}

# Everything the `mission` verb will accept. Single-target missions keep their
# own tuple because `mission_target` is defined for exactly those and several
# payloads iterate it.
COMMANDABLE = MISSIONS + tuple(ROUTES)


def is_route(name):
    return name in ROUTES


def route_legs(name):
    """Ordered [(leg_name, x_mm, y_mm, final_heading_deg or None), ...].

    A single-target mission is returned as a ONE-LEG route on purpose. The
    executor then has exactly one shape to run, so there is no second code path
    that could drift away from the one the single-target missions have already
    been proven on — the multi-leg case is the single case with the loop running
    more than once, and nothing else.
    """
    if name in ROUTES:
        return [(leg,) + tuple(mission_target(leg)) for leg in ROUTES[name]["legs"]]
    return [(name,) + tuple(mission_target(name))]


def route_description(name):
    """One operator-facing sentence naming the physical corners, never numbers."""
    if name in ROUTES:
        return ROUTES[name]["describe"]
    return TARGET_LABEL.get(name, name)


def in_arena(x_mm, y_mm, pad_mm=0.0):
    return (pad_mm <= x_mm <= ARENA_W_MM - pad_mm
            and pad_mm <= y_mm <= ARENA_H_MM - pad_mm)


# ================================================================ CALIBRATION
# UPDATED 2026-08-03 — THE IMAGE CHANGED, SO THESE HAD TO.
#
# The board now runs linorobot2_hardware (see rover/firmware_linorobot/), not
# Yahboom stock. Both workarounds below existed solely because of defects in the
# stock firmware, and both are now WRONG and dangerous if left in place:
#
#   CMD_SCALE 6.1 existed because stock passed linear.x to the wheels with no
#   gain, so commanding 0.10 produced ~0.61 m/s. The new firmware closes a
#   float-RPM PID on encoder feedback using the measured 1320 CPR and 70 mm
#   wheel, so commanded m/s tracks actual m/s. Leaving 6.1 here would divide
#   every command by 6.1 and, worse, let CRUISE clamps admit speeds 6x what
#   they claim.
#
#   WIRE_FLOOR_MPS 0.0145 was one encoder count per 10 ms PID period — the
#   quantisation floor of a loop that regulated INTEGER counts. The new loop
#   regulates floats and has no such floor.
#
# Measured on the new firmware, 13.4 V pack, wheels on hardwood, 2 s bursts:
#   0.010 / 0.020 m/s -> no motion   0.030 -> 9.3 mm   0.050 -> 53.6 mm
#   0.080 -> 118.8 mm                0.120 -> 202.3 mm
# The remaining floor is mechanical stiction, not firmware, and sits near
# 0.03 m/s. That is what WIRE_FLOOR_MPS now records.
# REVERTED 2026-08-04 -- the board is back on Yahboom FACTORY firmware
# (microROS_Robot v2.0.0), so both vendor workarounds apply again.
#
# CMD_SCALE 6.1: stock passes linear.x to the wheels with no gain. MEASURED
# again today on the restored firmware: a commanded 0.06 for 1.5 s travelled
# OVER 1 METRE (~0.7 m/s), because PWM_MOTOR_DEAD_ZONE (200 of 400) is added as
# feed-forward and ANY non-zero setpoint becomes ~50%% duty.
# Leaving this at 1.0 (the linorobot value) would command 6x too fast.
#
# WIRE_FLOOR_MPS 0.0145: one encoder count per 10 ms PID period, the
# quantisation floor of a loop regulating INTEGER counts.
#
# NOTE: the dead zone is on the VELOCITY path only. The golden B8B driver
# bypassed it by sending RAW DUTY through the Rosmaster framed protocol, where
# 26/100 really is 26%%. That is the path to move to.
CMD_SCALE = 1.0   # STM32 board takes TRUE m/s (was 6.1 for the ESP32 dead zone)
WIRE_FLOOR_MPS = 0.0145


def to_cmd(desired_mps):
    return desired_mps / CMD_SCALE


def to_cmd_ang(desired_radps):
    # With CMD_SCALE back to 1.0 this is now identity, kept as the single seam
    # in case rotation is ever measured to need its own factor. Turns are closed
    # loop on the gyro (verified 2026-08-03: -113.3 deg asked, -113.4 measured),
    # so they self-correct regardless.
    return desired_radps / CMD_SCALE


# ===================================================================== SPEEDS
# REWRITTEN 2026-08-03 with the new firmware. The old rationale here — that
# slowness could only be bought with short segments and full stops, because the
# firmware could not express a low speed — no longer holds. Speed is now a
# genuinely commandable quantity: 0.03 m/s moves the rover 9 mm in 2 s, where
# the old firmware's smallest possible move was ~230 mm.
#
# 0.08 is a real crawl with margin over the ~0.03 stiction floor. Slower is
# available (down to the clamp) but starts to depend on breaking stiction, which
# costs distance accuracy: at 0.05 m/s a 1.0 s burst moved 1 mm while a 2.0 s
# burst moved 53.6 mm, because the PID spends part of a short burst just getting
# moving. Prefer measuring what happened over trusting the command.
CRUISE_MPS = _cfg_float("FPMS_MISSION_CRUISE_MPS", 0.08, WIRE_FLOOR_MPS * CMD_SCALE, 0.25)

# EQUAL TO CRUISE BY DESIGN. See the docstring: the dock is slow because of
# DOCK_STEP_MM and the stop between steps, never because of this number.
DOCK_MPS = CRUISE_MPS

TURN_RADPS = _cfg_float("FPMS_MISSION_TURN_RADPS", 0.45, 0.10, 0.90)

# Last-line clamps, applied immediately before the wire, in real units. No
# command path — present or future, MQTT or internal — can get past them.
HARD_MAX_LIN_MPS = 0.25
HARD_MAX_ANG_RADPS = 0.90

# Heading hold during a drive leg. phase6 used a P gain of 10 clamped to +/-6 in
# its own power units; this is the same shape in rad/s. Corrections below the
# firmware's angular floor are silently ignored by the board, which is exactly
# why legs are SHORT rather than why the gain is high — a long leg cannot be
# steered straight by a correction the hardware cannot express.
HEADING_KP = 1.2                    # rad/s per rad of error
HEADING_CORR_MAX_RADPS = 0.25


# ============================================================ CHASSIS POLARITY
# THE MOTOR LAYOUT IS MIRRORED. See the docstring section of the same name.
# M1/M2 are now the RIGHT side and M3/M4 the LEFT, so the firmware's idea of
# "side A" is the opposite physical side to the one this code was written
# against, and a commanded +angular.z rotates the chassis clockwise where it used
# to rotate it counter-clockwise.
#
# Applied at ONE place — MissionNode.publish — so the turn primitive and the
# heading hold inside a drive can never disagree about which way is positive.
# The prior working code carried the same constant for the same reason:
# phase6_latest.py `TURN_SIGN = -1  # PHASE5: flipped — new chassis turns opposite`.
#
# -1 is DERIVED FROM THE REWIRING AND HAS NOT BEEN MEASURED. `_turn` therefore
# aborts on a wrong-way rotation instead of trusting it, so a wrong value costs
# one small twitch rather than a mission.
# +1 with FPMS firmware: it owns the differential mixing and the mirrored
# motor layout, so the host no longer flips turns on the way to the wire.
TURN_WIRE_SIGN = _cfg_sign("FPMS_MISSION_TURN_WIRE_SIGN", -1)
# GYRO SIGN, MEASURED BY THE OPERATOR'S EYES 2026-08-14. The m1 turn asked
# +38.6deg, the integrated /imu measured +33.1deg -- the SAME sign, so the
# wrong-way guard never fired -- and the operator watched the chassis rotate
# the OTHER WAY. `turned` is sign*(yaw()-yaw0), deliberately signed, so a gyro
# agreeing with the command while the rover disagrees leaves exactly one
# explanation: angular_velocity.z is inverted relative to the arena's CCW-positive
# convention. Applied at the single /imu read so yaw(), gyro_z, the heading
# hold, the turn loop and the pose integral all move together.
GYRO_SIGN = _cfg_sign("FPMS_MISSION_GYRO_SIGN", 1)
# ---------------------------------------------------------------------------
# THE ATTITUDE REFERENCE A TURN CLOSES ON, AND WHY IT IS NO LONGER THE GYRO.
#
# MEASURED BY THE OPERATOR 2026-08-14: a turn asked 38.7deg, this file recorded
# `measured` = 36.0deg AFTER the settle -- which reads like a near-perfect turn
# -- and the operator watched the chassis rotate approximately 145deg. The
# integrated /imu angular_velocity.z therefore UNDER-READS TRUE ROTATION BY
# ROUGHLY 4x. That single lie is not one bug, it is every turn guard at once,
# because all of them read the same number: the coast cut at
# TURN_COAST_FACTOR, the rotation-overrun budget ROTATION_BUDGET_DEG, the
# wrong-way guard TURN_WRONG_WAY_DEG and the dead-gyro guard. A rate that reads
# a quarter of the truth can never reach an overrun, can never reach a
# wrong-way threshold in the time available, and reports a completed turn to
# the retrace that is four times smaller than the rotation the rover actually
# performed -- so the retrace comes home pointing the wrong way with a log full
# of tidy numbers. GYRO_SIGN, added earlier the same day, was a guess at the
# POLARITY of a signal whose SCALE was the real fault; it fixed nothing.
#
# THE BOARD PUBLISHES A FUSED ABSOLUTE YAW, /board_yaw (std_msgs/Float32,
# DEGREES, the board's own convention, unwrapped, ~25Hz). An absolute attitude
# needs NO SCALE CALIBRATION AT ALL: a turn is the difference of two readings
# of the same quantity, so whatever the board's degrees-per-count happens to be
# it cancels exactly. That is the whole reason to prefer it over any rate
# integral, and it is why this is a fix rather than another fudge factor.
#
# BOARD_YAW_SIGN exists because the board's yaw CONVENTION (does yaw increase
# clockwise or counter-clockwise?) HAS NOT BEEN MEASURED. It is deliberately a
# constant rather than an assumption baked into the arithmetic below, so the
# first real turn that comes out mirrored is one line of /etc/fpms/config.env
# to correct, exactly as TURN_WIRE_SIGN and ODOM_POSE_SIGN are. +1 means the
# board already agrees with this file's arena convention (positive = CCW).
BOARD_YAW_SIGN = _cfg_sign("FPMS_MISSION_BOARD_YAW_SIGN", 1)
# WHICH REFERENCE IS LIVE. "board_yaw" is the default and the fix. "gyro" is
# the OLD PATH, kept byte-for-byte selectable rather than deleted, because
# BOARD_YAW_SIGN above is unmeasured and a bridge that stops publishing
# /board_yaw must leave the operator somewhere to fall back to -- deliberately,
# by setting this, never silently. See the mission preflight: a route
# containing a turn is REFUSED outright when /board_yaw has never arrived,
# because falling back to a sensor known to under-read 4x would be worse than
# not moving.
TURN_REF = _cfg_choice("FPMS_MISSION_TURN_REF", "board_yaw",
                       ("board_yaw", "gyro"))
# How long /board_yaw may go quiet before a turn that is COMMANDING DUTY calls
# its attitude reference dead. The topic runs at ~25Hz, so 1.0s is 25 missed
# messages -- far past jitter, far short of the segment timeout, which is the
# only other thing holding a duty wire that has no ramp.
def _shortest_deg(a, b):
    """Shortest signed a-b in degrees, wrap safe. The fused yaw wraps at +/-180
    and a turn across that seam must not read as a 360deg jump."""
    return ((float(a) - float(b) + 180.0) % 360.0) - 180.0


BOARD_YAW_STALE_S = _cfg_float("FPMS_MISSION_BOARD_YAW_STALE_S", 1.0, 0.2, 10.0)
# THE ATTITUDE GUARD MUST TEST RESPONSE, NOT LIVENESS. MEASURED 2026-08-14:
# /board_yaw_live is FALSE on a perfectly healthy board whenever the rover is
# PARKED, because the fused yaw only ticks one LSB (0.00573deg) about every 6s
# when nothing is moving -- 574 false vs 151 true samples over 30s stationary.
# A turn BEGINS parked, so gating the turn on that flag aborted m1 two seconds
# in, before the wheels had broken stiction, and reported a frozen source when
# the source was fine. What actually needs proving is that the yaw MOVES once
# duty is on the wire, so that is what is now checked: the value must change by
# at least MIN_STEP within DEAD_S of commanded duty, or the turn aborts. DEAD_S
# doubles as the stiction grace, because the timer starts at the top of the loop.
TURN_ATTITUDE_MIN_STEP_DEG = _cfg_float(
    "FPMS_MISSION_TURN_ATTITUDE_MIN_STEP_DEG", 0.05, 0.006, 5.0)
TURN_ATTITUDE_DEAD_S = _cfg_float(
    "FPMS_MISSION_TURN_ATTITUDE_DEAD_S", 1.5, 0.3, 10.0)
# RAW-DUTY TURN RATE, MEASURED 2026-08-14 from the aborted m1 turn: 33.1deg of
# rotation in the 7.69s the old timeout allowed = 0.075 rad/s at TURN_DUTY 40.
# TURN_RADPS (0.45) is a /cmd_vel setpoint and is ~6x too fast to size a duty
# turn's backstop from; that mismatch is what aborted the turn 5.5deg short.
TURN_DUTY_RADPS = _cfg_float("FPMS_MISSION_TURN_DUTY_RADPS", 0.075, 0.02, 0.90)
TURN_WIRE_SIGN_MEASURED = False     # flip this ONLY after a real turn confirms it

# How far a turn may rotate the WRONG way before it is called wrong rather than
# noisy. Comfortably above gyro noise over a couple of seconds and well below any
# turn the planner emits, so it can only fire on a genuine polarity error.
TURN_WRONG_WAY_DEG = _cfg_float("FPMS_MISSION_TURN_WRONG_WAY_DEG", 8.0, 3.0, 45.0)

# THE BOARD'S ODOMETRY POSITION RUNS BACKWARDS. Measured, operator-observed,
# five times out of five — never once inferred from odometry alone:
#
#   2026-08-05 12:47  operator watched the rover move FORWARD ~50mm.
#                     /odom_raw pose moved (-182.4, -30.7) mm in its own frame
#                     -> `along` measured -182mm on a +250mm command.
#   2026-08-05 12:45  +250mm commanded, measured   -3mm.
#   2026-08-05 11:43  +250mm commanded, measured -351mm.
#   2026-08-05 11:41  +250mm commanded, measured -120mm.
#   2026-08-04        +564mm commanded, -2080mm of "travel" (fpms_config.h:153).
#
# Every forward command has produced a NEGATIVE pose delta. This is the same
# fact `_take_odom` already recorded from the other side — "msg.twist.linear.x
# is SIGN-INVERTED relative to this very pose" — read the right way round:
# the twist was telling the truth and the integrated POSE is the liar. The
# encoder-inversion table in fpms_config.h:122-158 is the mechanism (all four
# encoders count negative when the wheel is driven forward), and because the
# board integrates x += d*cos(theta), y += d*sin(theta) from that same signed
# d, BOTH position components flip together — which is why the correction is a
# scalar on the displacement vector and not an axis flip.
#
# THIS IS A SIGN, NOT A SCALE. The magnitude is separately and independently
# wrong (182mm reported for ~50mm of real travel) and is NOT corrected here.
# See the ODOM SCALE note below. Nothing in this file scales odometry.
#
# Applied at exactly TWO places, both of which differentiate position against a
# reference so the reference itself cancels: `arena_from_odom` (the telemetry
# pose) and `_displacement` (the measured distance). Set
# FPMS_MISSION_ODOM_POSE_SIGN=+1 in /etc/fpms/config.env to revert to the raw
# board convention without editing this file.
ODOM_POSE_SIGN = _cfg_sign("FPMS_MISSION_ODOM_POSE_SIGN", -1)

# ODOM SCALE IS UNRESOLVED AND IS DELIBERATELY NOT CORRECTED HERE.
# Two independently derived numbers disagree by 2.47x:
#   6.00 counts/mm  = pi*70/1320, from 11 magnetic lines x 30:1 gear x 4
#                     quadrature (fpms_phase6_LATEST.py:1309 `_TKMM`, and the
#                     teach-in server). DERIVED from an assumed gearbox.
#  14.8 counts/mm  = operator tape measure over 800mm of real travel,
#                     2026-08-04 (fpms_config.h:96). MEASURED.
# 14.8/6.00 = 2.467, which is exactly 74/30: a 74:1 gearbox where 30:1 was
# assumed. 14.8 * pi * 70mm = 3255 counts/rev, and 44 counts/motor-rev x 74 =
# 3256. The MEASURED number is the one consistent with the observed
# over-reporting, and a board dividing counts by the SMALLER constant reports
# 2.47x too much distance — which is the direction and roughly the size of the
# error the operator saw. It is not corrected here because the scale lives in
# the BOARD firmware, not in this file, and because one eyeball estimate is not
# a calibration. See the deliverable note: a hand-push over a tape settles it
# without spending any battery.


# ================================================= THE MINIMUM COMMANDED MOTION
# Measured WHEELS OFF: a 0.25 s pulse produced no motion at all and a 0.35 s
# pulse moved. The firmware is converging a PID onto a velocity setpoint, so a
# burst shorter than this ends before the wheels have been persuaded to turn.
# Under load the floor can only be LONGER, so using the free-spinning number as
# the floor is the safe direction to be wrong in — but it is not a measurement of
# the loaded rover and must not be quoted as one.
MIN_PULSE_S = _cfg_float("FPMS_MISSION_MIN_PULSE_S", 0.35, 0.10, 1.50)
MIN_PULSE_MEASURED_UNDER_LOAD = False

# The shortest motion worth commanding, derived rather than typed so that
# re-measuring MIN_PULSE_S or changing the cruise speed moves both floors.
MIN_MOVE_MM = CRUISE_MPS * MIN_PULSE_S * 1000.0
MIN_TURN_DEG = math.degrees(TURN_RADPS * MIN_PULSE_S)


def _floor_note(name, value, floor, unit, why):
    """Raise a tolerance to a physical floor, and SAY SO. Never silently."""
    if value >= floor:
        return value
    CFG_NOTES.append(f"{name} {value:g}{unit} is below the {why} floor "
                     f"{floor:.1f}{unit}; raised to it — the chassis cannot "
                     f"express a smaller motion")
    return floor


# ======================================================== ARM / MOTION CONSENT
# Nothing moves until an operator arms it, and it disarms itself again on any
# abort, stop, completion, or after ARM_TIMEOUT_S of not being used. Set
# FPMS_MISSION_REQUIRE_ARM=0 only on a bench where the wheels are off the floor.
REQUIRE_ARM = CFG.get("FPMS_MISSION_REQUIRE_ARM", "1") not in ("0", "false", "no")
ARM_TIMEOUT_S = _cfg_float("FPMS_MISSION_ARM_TIMEOUT_S", 120.0, 10.0, 3600.0)


# ================================================== SEGMENTATION / TOLERANCES
# CEILING RAISED 600 -> 3000 ON 2026-08-13, so the operator's "one real time
# mathematical encoder movement" can actually be one. FPMS_MISSION_MAX_LEG_MM
# was set to 2000 in config.env and fell OUTSIDE this range -- and `_cfg_float`
# answers an out-of-range value with the DEFAULT (300), so the setting made the
# outbound MORE fragmented, not less. A long leg is not an unguarded leg:
# `burst_cap_s` (which reads no odometry at all), `segment_timeout_s`, the
# tick-staleness abort and the heading-runaway abort all scale with the segment
# and all still fire.
MAX_LEG_MM = _cfg_float("FPMS_MISSION_MAX_LEG_MM", 300.0, 50.0, 3000.0)
# Shorter than this is stop-settle noise, so it is folded into the previous
# segment instead of commanded — and it can never be shorter than the shortest
# burst the firmware will act on at all.
MIN_LEG_MM = _floor_note("MIN_LEG_MM", 30.0, MIN_MOVE_MM, "mm", "minimum-pulse")
DOCK_APPROACH_MM = _cfg_float("FPMS_MISSION_DOCK_APPROACH_MM", 150.0, 40.0, 400.0)
# 40 mm at 0.18 m/s is a 0.22 s burst — below the 0.35 s that moves anything, so
# the whole dock would have stood still and then aborted as a stall. The dock is
# slow because of the STOP between bursts, and a burst too short to move is not a
# slower dock, it is no dock.
DOCK_STEP_MM = _floor_note(
    "DOCK_STEP_MM", _cfg_float("FPMS_MISSION_DOCK_STEP_MM", 70.0, 15.0, 150.0),
    MIN_MOVE_MM, "mm", "minimum-pulse")

# THE ARRIVAL CHASE, measured 2026-08-14. This was 25.0 while MIN_MOVE_MM is
# 63 mm -- the smallest motion the chassis can express. A tolerance TIGHTER than
# the minimum move is unsatisfiable by construction: every correction the rover
# commands is at least 63 mm, so it lands on the far side of a 25 mm window,
# re-faces (and near the target a few mm of position error is a huge BEARING
# error), drives again, and oscillates until something aborts. The operator saw
# it as "went there perfectly, then randomly turned left 45 degrees and drove
# 300 mm"; the log shows it as an extra 6th segment and `asked +66mm,
# measured -21mm`.
#
# Floored at MIN_MOVE_MM for the same reason BEARING_TOL_DEG is floored at
# MIN_TURN_DEG. 75 mm is also inside the zone rect (150 mm wide), so arriving
# within tolerance means physically standing in the zone.
#
# DO NOT "OPTIMISE" THIS FLOOR AWAY. It looks like a slack tolerance and it is
# not: it is the thing that stops the arrival oscillation described above, and
# that oscillation is what the operator saw as a random 45 degree turn. Drop
# ARRIVE_TOL_MM below MIN_MOVE_MM and the rover can no longer make the move
# that would close the gap, so it re-plans from the same spot forever while the
# bearing to a target a few millimetres away swings through tens of degrees.
# ROTATION_BUDGET_DEG is the structural backstop under this floor; it turns
# that failure into an abort instead of a spin, but the FLOOR is what stops it
# happening at all.
ARRIVE_TOL_MM = _floor_note(
    "ARRIVE_TOL_MM", _cfg_float("FPMS_MISSION_ARRIVE_TOL_MM", 75.0, 10.0, 400.0),
    MIN_MOVE_MM, "mm", "minimum-pulse")
# A correction smaller than the chassis can express must be REPORTED, not
# commanded: commanding it produces a burst too short to move, which the stall
# detector then correctly aborts the mission over.
#
# SAY THE CONSEQUENCE OUT LOUD, because it bounds what this rover can do on dead
# reckoning alone: a 9 degree bearing tolerance over a 300 mm segment is up to
# 47 mm of lateral error that the follower will not try to correct, because it
# CANNOT. That is not a tuning choice — it is MIN_PULSE_S times TURN_RADPS. The
# two ways to shrink it are a shorter minimum pulse (measure it under load; it
# may be worse, not better) and localisation, which corrects position directly
# instead of trying to steer the error away.
BEARING_TOL_DEG = _floor_note("BEARING_TOL_DEG", 4.0, MIN_TURN_DEG, "deg",
                              "minimum-pulse")
HEADING_TOL_DEG = _floor_note("HEADING_TOL_DEG", 3.0, MIN_TURN_DEG, "deg",
                              "minimum-pulse")
MAX_REFACE_DEG = 30.0    # a bigger error means the retrace failed; report it,
                         # do not spin the rover round trying to hide it

# GOLDEN TECHNIQUE (phase6_latest.py `_p5_navdrive`, the HOME correction block):
# after the retrace has put the heading back, close any residual positional gap
# with straight nudges and NO turn. A turn here would spend the heading the
# retrace just recovered in order to fix a few millimetres of position, which is
# the wrong trade — so the trim drives forwards or backwards along the heading it
# already has, at most HOME_TRIM_TRIES times, and gives up quietly.
HOME_TRIM_TRIES = 3
HOME_TRIM_MAX_MM = 200.0
HOME_TRIM_TOL_MM = ARRIVE_TOL_MM

# THE SEGMENT BUDGET IS PER LEG, NOT PER ROUTE. This is a deliberate choice and
# it is worth the two constants.
#
# What the budget exists to catch is ADAPTIVE RE-PLANNING THAT WILL NOT
# CONVERGE: `_drive_to` loops "measure bearing -> turn or drive" until the
# target is inside ARRIVE_TOL_MM, and a rover that is oscillating instead of
# closing must be stopped rather than left to churn. Convergence is a property
# of ONE target. A route that converges perfectly on every leg would trip a
# per-route counter purely for having more legs, and — worse — the counter would
# mean something different on leg 3 than on leg 1, so the same misbehaviour
# would abort early in the route and be tolerated late in it. That is a guard
# whose meaning drifts, which is no guard at all.
#
# So MAX_SEGMENTS keeps its value and its meaning, applied per leg (a
# single-target mission is a one-leg route, so it is unchanged), and a separate
# absolute ceiling keeps the whole route bounded — because "every leg terminates"
# does not by itself prove "the route terminates" if legs could ever be added
# dynamically. Nominal `patrol` is ~20 outbound + ~20 retrace + 1 re-face; with
# a correction turn after most legs a real run lands near 60-70. 200 is room to
# be wrong without being unbounded, and MISSION_TIMEOUT_S bounds it in time too.
MAX_SEGMENTS = 40        # PER LEG: adaptive re-planning must terminate, always
MAX_ROUTE_SEGMENTS = 200  # PER ROUTE: absolute backstop across all legs + retrace

CONTROL_HZ = 20.0        # phase6's loop rate, carried over
CONTROL_DT = 1.0 / CONTROL_HZ

# phase6's turn-coast trick, and the reason it measured +/-1-4 deg: cut drive at
# 93 % of the target, let momentum carry the rest, then MEASURE what actually
# happened instead of assuming the request was honoured. The measurement is what
# the retrace replays, so this constant is load-bearing twice over.
TURN_COAST_FACTOR = 0.93
TURN_SETTLE_S = 1.2
DRIVE_COAST_FACTOR = 0.90
STOP_SETTLE_S = _cfg_float("FPMS_MISSION_STOP_SETTLE_S", 0.45, 0.20, 2.0)

HOLD_S = _cfg_float("FPMS_MISSION_HOLD_S", 2.0, 0.0, 30.0)

# Segment stall detection — commanded, but not moving. On this chassis that
# means the firmware dead zone swallowed the setpoint; continuing to command it
# just winds up integrator state for a lurch later.
# How far from the origin the rover must be before a jump TO the origin is read
# as the board having restarted its odometry rather than as real motion. Only
# used by that one test, which also requires landing within a millimetre of
# exactly (0,0) — a coincidence real travel does not produce.
ODOM_RESET_MM = _cfg_float("FPMS_MISSION_ODOM_RESET_MM", 200.0, 50.0, 2000.0)
STALL_CHECK_S = 2.0
STALL_MIN_MM = 5.0
TURN_STALL_CHECK_S = 2.5
TURN_STALL_MIN_DEG = 2.0

MISSION_TIMEOUT_S = _cfg_float("FPMS_MISSION_TIMEOUT_S", 240.0, 30.0, 900.0)


# ======================================================== SAFETY / HEALTH
FRONT_STOP_MM = _cfg_float("FPMS_MISSION_FRONT_STOP_MM", 120.0, 60.0, 600.0)
FRONT_CONE_DEG = 30.0     # +/- about the nose
ROTATE_CLEAR_MM = 80.0    # any bearing, while turning in place
LIDAR_STALE_S = 3.0       # older than this and the obstacle guard is blind
ROS_DEAD_S = 3.0          # no odometry for this long => micro-ROS link is down
BATT_LOW_V = 11.1


# ================================================ THE RAW-DUTY CRAWL
# Ported from /home/ubuntu/fpms_phase6_M1_M2_WORKING.py `_p5_navdrive._fwd`
# -- the program that actually completed M1 and M2 on this same Yahboom
# chassis. Its pipeline, verbatim:
#
#     pwr = -_DRV if rev else _DRV
#     dm  = mean(|e[i]-e0[i]|) * _TKMM          # distance from TICKS
#     if marker locked and marker.dist <= _stop_at: STOP  # LIDAR takes over
#     if dm >= mm: STOP
#     hd += gz*dt ; c = clamp(hd*_KPH, -6, +6)
#     set_motor(pwr-c, pwr-c, pwr+c, pwr+c)     # RAW DUTY + heading hold
#
# WHY IT EXISTS HERE. /cmd_vel is a velocity SETPOINT the board closes a PID
# around, and that path has an acceleration ramp: a 70 mm dock burst measured
# 37 mm in 1.88 s (~20 mm/s against a 180 mm/s setpoint) on 2026-08-14,
# because it spent its whole life accelerating and never reached speed. Raw
# duty has no ramp and no PID, so it is the ONLY path on this chassis that
# can genuinely crawl. `burst_cap_s` says as much in its own comment.
#
# DUTY POLARITY IS NOT ASSUMED ANYWHERE ELSE IN THIS FILE. The bridge passes
# /cmd_duty through UNCHANGED ("the caller owns polarity"), so the forward
# sign lives in exactly one constant below and every wire value is built from
# it. Golden used POSITIVE for forward (B6_FORWARD_POWER = 26  # PHASE5:
# flipped, and `pwr = -_DRV if rev else _DRV`), so that is the default -- but
# a note from the REMOVED ESP32 board claims positive drove BACKWARD, and
# nobody has measured it on the v3 board. It is UNVERIFIED. Check it with the
# wheels off the ground before the first real run; see the startup log.
DUTY_CRAWL = CFG.get("FPMS_MISSION_DUTY_CRAWL", "1") not in ("0", "false", "no")
DUTY_FORWARD_SIGN = _cfg_sign("FPMS_MISSION_DUTY_FORWARD_SIGN", 1)
DUTY_FORWARD_SIGN_MEASURED = False   # flip ONLY after wheels-up confirms it
# Does SUBTRACTING the correction from the LEFT pair steer the way golden
# assumed, given THIS board's gyro sign as /imu reports it? Golden read the
# board directly; this file integrates /imu. Same physical quantity, but the
# convention has never been checked end to end, and a heading hold with an
# inverted sign is POSITIVE FEEDBACK. Hence its own constant AND the runaway
# abort below, which turns a wrong guess into one aborted segment.
DUTY_TURN_SIGN = _cfg_sign("FPMS_MISSION_DUTY_TURN_SIGN", 1)
DUTY_TURN_SIGN_MEASURED = False
# The bridge REFUSES the whole message and zeroes the wire if any element
# exceeds its own FPMS_BRIDGE_MAX_DUTY (40). power + correction must stay
# inside it, so the clamp is applied per element in `publish_duty`.
DUTY_MAX = _cfg_float("FPMS_MISSION_DUTY_MAX", 40.0, 8.0, 40.0)
# --------------------------------------------- THE TURN ON THE SAME WIRE
# M1 NEEDS A ~50 DEGREE TURN AND THE M2 RUN THAT WORKED NEVER TURNED AT ALL.
# Turns still ran on /cmd_vel, whose dead zone and ramp are precisely what made
# short drive bursts fail until `_drive_crawl` moved them to raw duty -- and a
# 50 degree turn IS a short burst. Golden never had the problem because golden
# never used velocity: `_p5_navdrive._spin` writes set_motor(-pw,-pw,+pw,+pw)
# directly and closes on the integrated gyro. This is that, on this stack.
#
# ON BY DEFAULT WITH THE VELOCITY TURN KEPT BEHIND FPMS_MISSION_DUTY_TURN=0 --
# the same shape as DUTY_CRAWL and for the same reason: the velocity path is
# what has driven every mission so far and stays available unchanged.
DUTY_TURN = CFG.get("FPMS_MISSION_DUTY_TURN", "1") not in ("0", "false", "no")
# GOLDEN'S _TRN IS 50 AND THAT NUMBER CANNOT BE USED HERE. The bridge refuses
# the WHOLE Int32MultiArray and zeroes the wire if any element exceeds its own
# FPMS_BRIDGE_MAX_DUTY of 40, so a 50 would not be trimmed to 40 -- it would
# stop the rover mid-turn and log a refusal. Clamped to DUTY_MAX, and the
# startup log says the clamp happened rather than leaving it to be discovered.
# A spin is a pure differential with no forward term, so unlike the crawl there
# is no heading correction to leave headroom for and the full 40 is available.
GOLDEN_TRN_POWER = 50.0        # golden's _TRN, recorded because it is over cap
TURN_DUTY = min(_cfg_float("FPMS_MISSION_TURN_DUTY", 40.0, 8.0, 40.0), DUTY_MAX)
# ONE CONVENTION, TWO DUTY USERS, CHECKED RATHER THAN ASSUMED. The duty turn
# takes its direction from TURN_WIRE_SIGN (see `_turn`); the crawl's heading
# hold takes its from DUTY_TURN_SIGN * DUTY_FORWARD_SIGN and applies it to the
# same four motors in the same order. A positive correction slows the M1/M2
# pair and speeds the M3/M4 pair, which after the 2026-08-01 rewiring (M1/M2
# are now the RIGHT side) is a CW, negative-yaw rotation -- so the two agree
# exactly while TURN_WIRE_SIGN == -(DUTY_TURN_SIGN * DUTY_FORWARD_SIGN). At
# today's defaults they do: -1 == -(+1 * +1). That agreement was reached twice
# by different routes rather than assumed once, which is the only reason it is
# worth trusting. Flipping DUTY_FORWARD_SIGN after a wheels-up check without
# flipping TURN_WIRE_SIGN would break it, and this is where that gets said.
if TURN_WIRE_SIGN != -(DUTY_TURN_SIGN * DUTY_FORWARD_SIGN):
    CFG_NOTES.append(
        "TURN_WIRE_SIGN=%+d disagrees with the crawl's duty steering "
        "(-(DUTY_TURN_SIGN %+d * DUTY_FORWARD_SIGN %+d) = %+d): the duty TURN "
        "and the crawl's heading HOLD would rotate this chassis OPPOSITE ways. "
        "One of the three is wrong. The duty turn follows TURN_WIRE_SIGN"
        % (TURN_WIRE_SIGN, DUTY_TURN_SIGN, DUTY_FORWARD_SIGN,
           -(DUTY_TURN_SIGN * DUTY_FORWARD_SIGN)))
# Golden FINE_FORWARD_POWER = 18 for the fine approach, FORWARD_POWER = 24
# for travel. The dock crawls at the fine power; the one-motion return uses
# the travel power because it is metres long and 18 may not clear stiction
# over that distance.
CRAWL_POWER = _cfg_float("FPMS_MISSION_CRAWL_POWER", 18.0, 8.0, 40.0)
CRAWL_RETURN_POWER = _cfg_float("FPMS_MISSION_CRAWL_RETURN_POWER", 24.0, 8.0, 40.0)
CRAWL_HZ = _cfg_float("FPMS_MISSION_CRAWL_HZ", 20.0, 5.0, 50.0)   # golden _HZ
CRAWL_DT = 1.0 / CRAWL_HZ
CRAWL_KPH = _cfg_float("FPMS_MISSION_CRAWL_KPH", 10.0, 0.0, 60.0)  # golden _KPH
CRAWL_CORR_MAX = _cfg_float("FPMS_MISSION_CRAWL_CORR_MAX", 6.0, 0.0, 20.0)
# THE POSITIVE-FEEDBACK CATCH. A heading hold with the wrong sign does not
# fail loudly, it curves -- and every number in the log stays plausible while
# it does. Past this much drift the segment stops and names the constant,
# exactly as `_turn` does with TURN_WRONG_WAY_DEG.
CRAWL_RUNAWAY_DEG = _cfg_float("FPMS_MISSION_CRAWL_RUNAWAY_DEG", 15.0, 3.0, 90.0)
# GOLDEN'S OWN SCALE: pi * 70 mm wheel / 1320 ticks-per-rev = 0.16657 mm/tick
# = 6.00 ticks/mm, which independently matches the 6.12 ticks/mm measured on
# this board. Config-overridable because the 14.8 ticks/mm tape measurement
# has never been reconciled -- but the default is the one that drove M1/M2.
TICK_MM = _cfg_float("FPMS_MISSION_TICK_MM", math.pi * 70.0 / 1320.0, 0.02, 2.0)
# /wheel_ticks publishes at 2.0 Hz (measured). That is the resolution of the
# whole distance loop: the crawl cannot know it has arrived until the next
# frame lands, so it can overshoot by up to one frame of travel. At the crawl
# speeds this is for that is millimetres, and it is why the loop stops at
# CRAWL_COAST_FACTOR of the target rather than at the target.
TICKS_STALE_S = _cfg_float("FPMS_MISSION_TICKS_STALE_S", 2.0, 0.8, 6.0)
CRAWL_COAST_FACTOR = _cfg_float("FPMS_MISSION_CRAWL_COAST", 0.93, 0.50, 1.0)
# TIME BOUNDS FOR THE CRAWL, so the existing guards keep working instead of
# firing on a slow motion they were never sized for. Both are SLOW speeds,
# and that is not a mistake: burst_cap_s and segment_timeout_s both divide
# distance BY a speed, so a bigger number makes a TIGHTER bound. Sizing the
# cap off a fast speed capped a 150 mm crawl at 2.9 s -- tighter than the
# velocity path it replaces, and it would have aborted every dock.
#
# MEASURED 2026-08-14, ON THE M2 RUN THAT COMPLETED. Both were guesses until
# that run logged real numbers, one for each crawl power:
#
#     crawl FWD asked  +340mm at duty +18 -> ticks  +252mm ... 1.84s
#     crawl BWD asked -1001mm at duty -24 -> ticks -1026mm ... 4.68s
#
# Read naively those are 137 and 219 mm/s. But `seg.elapsed_s` is stamped
# AFTER the STOP_SETTLE_S poll, while the cap and the timeout are compared
# against `now - t0` INSIDE the loop -- so the speeds these two guards
# actually see are 252/(1.84-0.45) = 0.181 m/s at duty 18 and
# 1026/(4.68-0.45) = 0.243 m/s at duty 24. Either reading is an ORDER OF
# MAGNITUDE above the 0.020/0.012 guessed here before, which had made both
# guards ~10x looser than they were ever meant to be: a 1000mm return was
# capped at 82s of blind running, about 18m of travel in a 1.2m arena.
#
# WHICH WAY EACH ONE HAS TO BE WRONG, since both divide distance BY a speed
# and a LARGER value therefore gives a TIGHTER bound:
#
#   * CAP is the runaway bound, so it OVER-estimates the true speed
#     (0.25 > 0.243 > 0.181) and buys the tightest honest ceiling.
#   * MIN is the "making no progress" timeout, so it UNDER-estimates it
#     (0.08 < 0.181) and stays outside the cap.
#
# AND THE CAP STILL CANNOT FIRE ON HEALTHY TRAVEL, because burst_cap_s
# multiplies by BURST_CAP_SLACK (1.6) and adds STOP_SETTLE_S +
# CRAWL_START_ALLOWANCE_S (1.95s) on top. The cap beats a real crawl for as
# long as CAP < BURST_CAP_SLACK x the true speed -- 0.29 m/s at the dock
# power, 0.39 m/s at the return power -- and 0.25 sits under both with the
# whole additive term still spare. Worked, at the power each distance
# actually uses (outbound crawls are docks at CRAWL_POWER; only a retrace
# crawl is long, and it runs at CRAWL_RETURN_POWER):
#
#   150mm dock    @ duty 18 = 0.181 m/s -> 0.83s of travel
#       cap     = 0.150/0.25*1.6 + 0.45 + 1.5       =  2.91s   (3.5x)
#       timeout = max(6.0, 0.150/0.08 + 0.45 + 2.0) =  6.00s
#   1000mm return @ duty 24 = 0.243 m/s -> 4.12s of travel
#       cap     = 1.000/0.25*1.6 + 0.45 + 1.5       =  8.35s   (2.0x)
#       timeout = max(6.0, 1.000/0.08 + 0.45 + 2.0) = 14.95s
#
# cap < timeout in both -- and in fact at EVERY distance, because the cap
# grows at BURST_CAP_SLACK/CAP = 6.4 s/m while the timeout grows at
# 1/MIN = 12.5 s/m. That inequality IS the design ("the cap is what fires
# first"), so it is checked next to BURST_CAP_SLACK rather than left to
# whoever next overrides one of these in config.env.
#
# AND THE CRAWL HAS A GUARD THE VELOCITY PATH NEVER HAD. burst_cap_s exists
# because "garbage odometry silently DISABLES the distance limit". The crawl
# does not close on odometry at all -- it closes on /wheel_ticks, a second
# independent sensor, and aborts outright if those go stale. So the crawl
# cannot run blind in the way that incident described, and this cap is the
# backstop rather than the only line of defence.
CRAWL_CAP_MPS = _cfg_float("FPMS_MISSION_CRAWL_CAP_MPS", 0.25, 0.002, 1.00)
CRAWL_MIN_MPS = _cfg_float("FPMS_MISSION_CRAWL_MIN_MPS", 0.08, 0.002, 0.20)
CRAWL_NOMINAL_MPS = _cfg_float("FPMS_MISSION_CRAWL_NOMINAL_MPS", 0.05, 0.005, 0.50)
CRAWL_START_ALLOWANCE_S = _cfg_float("FPMS_MISSION_CRAWL_START_S", 1.5, 0.0, 5.0)
CRAWL_STALL_CHECK_S = _cfg_float("FPMS_MISSION_CRAWL_STALL_S", 3.0, 1.0, 10.0)
# ======================== THE ROTATION BUDGET: NEVER SPIN AT RANDOM =========
# A 45 DEGREE TURN NOBODY PLANNED. On an earlier run the rover reached its
# target and then "randomly turned left 45 degrees and drove 300mm". Nothing
# was broken. `_drive_to` re-measures the bearing every time round the loop and
# inserts a correction turn past BEARING_TOL_DEG -- and a few millimetres from
# the target, a few millimetres of position noise IS a bearing error of tens of
# degrees. Every one of those turns was legal on its own. Their SUM was the
# phantom spin, and no single guard could see it because no single guard was
# looking at the sum.
#
# ARRIVE_TOL_MM FLOORED AT MIN_MOVE_MM IS THE FIX FOR THE CAUSE -- see the long
# comment at its definition, and do not "optimise" that floor away. This is the
# structural backstop UNDER it, for the case where something else starts the
# same oscillation:
#
#   * every phase of a mission opens a rotation allowance sized to the rotation
#     its PLAN asked for, plus this tolerance;
#   * every turn is charged against that allowance in `_run_one`, the one
#     funnel every segment passes through, so there is no second path;
#   * when the allowance is gone the mission ABORTS. It does not correct again.
#
# A rover that cannot converge on a bearing must STOP, not keep turning. 12deg
# is three BEARING_TOL_DEG of honest correction and well under the 45 that was
# actually seen.
ROTATION_BUDGET_DEG = _cfg_float("FPMS_MISSION_ROTATION_BUDGET_DEG",
                                 12.0, 2.0, 90.0)
# A DRIVE'S ROTATION BUDGET IS ZERO, and that is not a tuning choice. A drive
# holds heading with a TRIM and nothing else -- the +/-CRAWL_CORR_MAX duty
# counts on the crawl, the clamped yaw rate on the velocity path -- and it may
# never issue a turn PRIMITIVE. If a drive ever wants a turn, that is a bug in
# whatever built the segment, and it is aborted and named rather than performed.
DRIVE_ROTATION_BUDGET_DEG = 0.0
# A DEAD GYRO SPINS FOREVER. The duty turn closes on the integrated /imu rate,
# so a gyro that has stopped reporting motion never reaches the coast point and
# the only thing left holding the wheels is the segment timeout -- seconds of
# unbounded rotation on a wire with no ramp. While turn duty is on the wire the
# rate must be REAL: below this for this long and the segment stops.
#
# THE THRESHOLD IS ABOVE THE DEADBAND ON PURPOSE. This gyro has a +/-0.01 rad/s
# deadband and a HEALTHY one reads exactly 0.0 while parked, so 0.02 rad/s
# (1.1 deg/s) is above the noise floor and orders of magnitude below any real
# spin. Only checked while duty is actually commanded, so a parked reading can
# never trip it.
TURN_GYRO_MIN_RADPS = _cfg_float("FPMS_MISSION_TURN_GYRO_MIN_RADPS",
                                 0.02, 0.005, 0.20)
TURN_GYRO_DEAD_S = _cfg_float("FPMS_MISSION_TURN_GYRO_DEAD_S", 1.0, 0.3, 5.0)
# ======================== THE DISTANCE BUDGET: NEVER OVERSHOOT ==============
# No burst may be COMMANDED past the point it is aimed at, so that even a burst
# which runs to its full time cap cannot travel beyond the target. Every drive
# segment built against a live target carries the distance the plan had
# REMAINING at the moment it was built, and `_run_one` refuses a command longer
# than that plus this allowance.
#
# SIZED AT ONE /wheel_ticks FRAME OF CRAWL TRAVEL. Those land at 2 Hz, and the
# crawl measured 0.243 m/s at return power, so ~120 mm is the finest the loop
# can actually stop on. An allowance tighter than the sensor's own resolution
# would abort on the quantisation rather than on an overshoot.
OVERSHOOT_ALLOW_MM = _cfg_float("FPMS_MISSION_OVERSHOOT_ALLOW_MM",
                                120.0, 10.0, 400.0)
# ------------------------------------------------- THE LIDAR TERMINATOR
# Golden stopped the fine approach on `marker.dist <= _stop_at`, not on the
# encoders. This rover has no marker system, so the terminator is the FRONT
# CLEARANCE from the same `front_clearance_mm` the obstacle guard uses -- one
# function, so the guard and the terminator can never disagree about what
# "in front" means.
#
# THIS IS SCANNER-TO-TARGET, NOT BUMPER-TO-TARGET. The LiDAR sits BEHIND the
# nose (config.env says so about FRONT_STOP_MM, and the operator's own prior
# working code stopped at 310-410 mm raw for the same reason). Subtract the
# scanner-to-bumper offset yourself when choosing this number.
#
# IT MUST SIT ABOVE FRONT_STOP_MM. Below it, `check_abort` would raise
# ABORT_OBSTACLE on the same reading that was supposed to mean "arrived", and
# every dock would end as an aborted mission instead of a dock. Floored, and
# the floor is announced, rather than left as a trap.
# THE HARD FLOOR THAT NEVER GOES AWAY. While the dock owns the front cone (see
# `MissionRunner.front_limit_mm`) the ABORT does not disappear -- it drops to
# this. Above it the LiDAR terminator is what stops the rover, at it the guard
# is what stops the rover, and there is no window in which nothing does. It is
# scanner-to-obstacle like every other number here, so it is deliberately well
# outside the nose: the operator's own prior working code stopped at 310-410 mm
# raw, so 200 mm is already closer than this rover has ever knowingly parked.
DOCK_MIN_CLEAR_MM = _cfg_float("FPMS_MISSION_DOCK_MIN_CLEAR_MM", 200.0, 80.0, 400.0)
# STAND-OFF LOWERED 450 -> 350 ON 2026-08-13, and the floor under it changed.
#
# It used to be floored at FRONT_STOP_MM + 20 because `check_abort` would
# otherwise raise ABORT_OBSTACLE on the very reading that meant "arrived". That
# floor is gone because the CAUSE is gone: a dock segment now owns the front
# cone down to DOCK_MIN_CLEAR_MM, so the terminator no longer has to hide above
# a guard it was fighting. Held above the collision floor instead, which is the
# constraint that is actually physical.
#
# 450 was never a dock, it was a stop 450 mm away: on the 2026-08-13 run the
# target read 390 mm with 136 mm of encoder travel still owed, so a 450 mm
# terminator would have parked the rover ~200 mm short of zone-b. 350 sits in
# the middle of the 310-410 mm raw band the operator's own working code used.
DOCK_LIDAR_STOP_MM = _floor_note(
    "DOCK_LIDAR_STOP_MM",
    _cfg_float("FPMS_MISSION_DOCK_LIDAR_STOP_MM", 350.0, 60.0, 2000.0),
    DOCK_MIN_CLEAR_MM + 50.0, "mm", "dock-collision-floor")
# The terminator is ARMED only once the encoders say this little is left, so
# a wall noticed early in a long run cannot be mistaken for the target. With
# no return inside the stand-off the encoders finish the segment as normal --
# an open arena is not an error.
DOCK_LIDAR_HANDOVER_MM = _cfg_float("FPMS_MISSION_DOCK_LIDAR_HANDOVER_MM",
                                    250.0, 0.0, 1000.0)
# ...OR ON THE LIDAR ITSELF, WHICHEVER COMES FIRST. Encoder-remaining was the
# only arming condition until 2026-08-13 and it is the wrong one to rely on
# alone: this rover's counts/mm is still unresolved (6.00 derived vs 14.8
# tape-measured), so "250 mm of encoder left" can be anywhere. Once the front
# range is inside this band the target is close enough to be the target, and
# the band is also where a CRUISE segment on the final approach hands over to
# the dock crawl -- see `_drive`.
DOCK_LIDAR_ARM_MM = DOCK_LIDAR_STOP_MM + DOCK_LIDAR_HANDOVER_MM
# ========= THE ONE PLACE THE SUPPRESSION AND THE STAND-OFF ARE DECIDED =========
# The stand-off (350 mm) sits INSIDE the front-cone guard (400 mm) on purpose,
# so the dock can only ever reach it if the guard really is lowered while the
# dock is running. Those two facts are decided HERE, in one expression, because
# separated they drift: the 2026-08-13 bug was exactly a terminator and a guard
# tuned in different places until the guard fired first, and lowering the
# stand-off to 350 without this would have moved that same bug 50 mm, not fixed
# it.
#
#   * This is the ONLY value ever handed to `MissionRunner.arm_front_floor`,
#     and the ONLY number `front_limit_mm` returns when the front cone has been
#     lowered for any reason. There is no second knob.
#   * It is FLOORED BELOW the terminator, so "the guard fires before the dock
#     can arrive at its stand-off" is not expressible in this configuration.
#   * It is never ABOVE FRONT_STOP_MM, so arming the dock can only ever loosen
#     the forward guard toward the target, never silently tighten it.
DOCK_FRONT_LIMIT_MM = min(FRONT_STOP_MM, DOCK_MIN_CLEAR_MM)
if DOCK_FRONT_LIMIT_MM >= DOCK_LIDAR_STOP_MM - 20.0:
    _dfl = max(60.0, DOCK_LIDAR_STOP_MM - 100.0)
    CFG_NOTES.append(
        "the dock's front-cone floor %.0fmm would fire before the dock could "
        "reach its %.0fmm stand-off; lowered to %.0fmm so the LiDAR "
        "terminator, not an abort, is what ends the dock"
        % (DOCK_FRONT_LIMIT_MM, DOCK_LIDAR_STOP_MM, _dfl))
    DOCK_FRONT_LIMIT_MM = _dfl
# ------------------------------------------- GOLDEN'S TARGET EXCLUSION
# `_p5.planning_obstacles` in fpms_phase6_M1_M2_WORKING.py:
#     P5_ROBOT_FOOTPRINT_MM = 140   # self-filter, these returns are the chassis
#     P5_TARGET_EXCLUDE_MM  = 220   # don't let inflation block the target itself
# Neither existed here, and the absence is visible in both 2026-08-13 aborts:
# the planner said "theta found no clear route to the target ... at any padding"
# (the target's own surface, folded into the grid, had blocked the goal) and
# then "the occupancy grid is empty ... the cone guard saw something the grid
# has not confirmed" (the same surface, seen by the cone). A thing you are
# driving AT is not a thing in your way.
TARGET_EXCLUDE_MM = _cfg_float("FPMS_MISSION_TARGET_EXCLUDE_MM", 220.0, 0.0, 800.0)
# ...AND THE WALL PAD MUST NOT BLOCK THE TARGET EITHER, for the same reason and
# by the same argument. BOTH ZONES SIT INSIDE THE WALL PAD: their centres are
# 135 mm from two arena edges each and WALL_PAD_MM is ROBOT_RADIUS_MM = 170, so
# `CostMap.clear_mm` scores every zone centre at -35 mm and A* answers "the
# target is inside an obstacle". That is not a planner fault, it is the arena:
# the zones ARE in the corners, and a rover 340 mm across cannot put its CENTRE
# on one. It does not have to -- it docks at the LiDAR stand-off, 350 mm short.
#
# So within this radius of the leg's own target the STATIC wall pad is dropped
# to zero, exactly as `set_exclusion` drops the target's own surface out of the
# obstacle layer. Two things are NOT dropped: the arena bounds themselves (the
# centre may approach a wall, never leave the field) and the entire obstacle
# layer (a real obstacle in front of the zone still blocks it). Sized at
# TARGET_EXCLUDE_MM so the two exemptions are one number, and verified by
# planning a route to each zone rather than by argument.
GOAL_WALL_EXEMPT_MM = _cfg_float("FPMS_MISSION_GOAL_WALL_EXEMPT_MM",
                                 TARGET_EXCLUDE_MM, 0.0, 800.0)
# ------------------------------------- THE CHASSIS IN ITS OWN BEAM
# MEASURED 2026-08-14, ROVER PARKED, SIX CONSECUTIVE SCANS. Bins 194-197 --
# FOUR bins, about four degrees -- return 130, 140 or 150 mm on every single
# scan. Filter above 150 mm and the nearest return behind the rover jumps to
# 1220 mm. That shape is the diagnosis: a WALL subtends a broad arc (a surface
# 140 mm behind would still be only 162 mm away at 30 degrees off, so it would
# paint returns across dozens of bins), while a fixed four-bin cluster at a
# fixed bearing with nothing else inside 1.2 m is a piece of the ROVER.
#
# 140 WAS TOO SMALL FOR THIS CHASSIS, and it was compared with a strict `<`, so
# the returns at exactly 140 and at 150 leaked through both here and in the
# grid. Raised to the CIRCUMSCRIBED RADIUS, which is the principled number
# rather than another measurement to re-take: anything inside ROBOT_RADIUS_MM
# of the scanner is inside the rover's own footprint, so it cannot be a
# free-standing obstacle the guard could still do something about -- the
# chassis would have hit it while it was still outside. The measured 130-150 mm
# band sits inside that with 20 mm to spare. Written as a literal because
# ROBOT_RADIUS_MM is defined with the planner constants, below this.
#
# WHAT THIS FIXES. `front_clearance_mm` had NO self-filter at all, so with
# FRONT_STOP_MM at 400 every `check_abort(reverse=True)` saw 130-150 mm and
# raised ABORT_OBSTACLE -- the one-motion reverse return could not run to
# completion. `min_clearance_mm` shares the same function, so the ROTATE guard
# saw it too, at 130 mm against ROTATE_CLEAR_MM of 80: 50 mm from aborting
# every turn M1 needs.
# FLOORED, because /etc/fpms/config.env still carries golden's 140 and 140 is
# BELOW the band this chassis actually returns (130-150 mm, six scans). A
# self-filter under the measured chassis return does not filter the chassis --
# it is the bug with a number attached. The floor is 10 mm above the highest
# measured return, and `_floor_note` announces the raise at startup so the
# config value is never silently ignored.
SELF_FILTER_MM = _floor_note(
    "SELF_FILTER_MM",
    _cfg_float("FPMS_MISSION_SELF_FILTER_MM", 170.0, 0.0, 400.0),
    160.0, "mm", "measured-chassis-return")
# ------------------------------------------------ THE ONE-MOTION RETURN
# "reverses, so encoders go back, slowly, one motion" -- the retrace merges
# ADJACENT drives into a single reverse instead of replaying every outbound
# burst as its own segment. The correctness argument is already written in
# `invert_segments`: two drives with no turn between them share a heading and
# genuinely sum. Capped so a merged run can never become an unbounded blind
# motion.
RETRACE_ONE_MOTION = CFG.get("FPMS_MISSION_RETRACE_ONE_MOTION", "1") not in ("0", "false", "no")
RETRACE_MAX_MOTION_MM = _cfg_float("FPMS_MISSION_RETRACE_MAX_MOTION_MM",
                                   2000.0, 100.0, 6000.0)
ABORT_TICKS = "wheel ticks stale: the crawl closes distance on /wheel_ticks and lost them"
ABORT_CRAWL_HEADING = "crawl heading runaway (FPMS_MISSION_DUTY_TURN_SIGN may be inverted)"


def ticks_distance_mm(t0, t1):
    """Distance from two /wheel_ticks frames, by golden `_fwd`'s own formula.

    The MEAN of the four per-wheel ABSOLUTE deltas, times TICK_MM. Absolute
    PER WHEEL is the load-bearing part: this chassis has its left encoders
    inverted relative to its right, so a signed mean would subtract one pair
    from the other and read ~0 mm on a rover that is genuinely moving. It also
    means this returns a MAGNITUDE and cannot tell forward from backward --
    which is exactly what golden did, and is safe here because the caller
    commands one direction for the whole segment and owns the sign.
    """
    return sum(abs(t1[i] - t0[i]) for i in range(4)) / 4.0 * TICK_MM


TELEM_HZ = 2.0
# POSE FRAME. teleop anchors from /odom_raw; if missions integrates the
# fused /odom instead, the anchor reference and the pose live in two
# different frames and set_coordinate silently leaves the difference as a
# constant offset. Measured 4.93 m on 2026-08-04.
ODOM_RAW_ONLY = CFG.get("FPMS_MISSION_ODOM_RAW_ONLY", "1") not in ("0", "false", "no")

IDLE_TELEM_S = _cfg_float("FPMS_MISSION_IDLE_TELEM_S", 0.5, 0.1, 10.0)  # pose heartbeat while idle

# Preflight listen window for a foreign /cmd_vel writer. teleop idles at 2 Hz,
# so a window over 0.5 s sees at least one of its zeros.
FOREIGN_LISTEN_S = 1.2
FOREIGN_ABORT_MARGIN = 3  # extra /cmd_vel messages over a 2 s window that this
                          # node did not send => somebody else took the wire

NAV2_ACTION = "navigate_to_pose"
NAV2_WAIT_S = 3.0
NAV2_FRAME = CFG.get("FPMS_MISSION_MAP_FRAME", "map")
# Where arena (0,0) sits in the map frame, metres. With no map built yet this is
# an assumption stated once, not scattered through the goal builder.
MAP_ORIGIN_X_M = _cfg_float("FPMS_MISSION_MAP_ORIGIN_X_M", 0.0, -100.0, 100.0)
MAP_ORIGIN_Y_M = _cfg_float("FPMS_MISSION_MAP_ORIGIN_Y_M", 0.0, -100.0, 100.0)

# ============================================ LOCALISATION (`map` -> `odom`)
# THE ROVER HAS NO ARENA WALLS. Measured on the live scan: 350 of 360 bins
# return, minimum 861 mm, median 1983 mm, maximum 6000 mm. There is no 1.2 m box
# out there. The wall-fit localiser in fpms_odom_tf.py (`arena_fix_from_scan`)
# is mathematically fine and physically inapplicable here, and MUST NOT be
# enabled — a fit that has no walls to fit will either refuse or, worse, latch
# onto four unrelated surfaces and report a confident wrong pose.
#
# The room itself is feature-rich, and slam_toolbox, nav2_amcl, nav2_map_server
# and robot_localization are all already installed. So localisation comes from
# SCAN MATCHING AGAINST THE REAL ROOM, built in rover/nav2 and rover/slam by
# another agent, and it reaches this node the only way an absolute correction is
# allowed to: as the `map` -> `odom` transform.
#
# THIS NODE CONSUMES THAT EDGE AND COMPUTES NOTHING. Under REP-105 `odom` ->
# `base_footprint` must stay continuous and keep drifting, and every absolute
# jump lands on `map` -> `odom` instead. Whether slam_toolbox, AMCL or anything
# else is publishing it is not this file's business — which is exactly why the
# consumer is four lines of arithmetic (`pose_from_map_to_odom`) and why it keeps
# working if the producer changes.
#
# WHAT THE POSE ACTUALLY IS, AT ANY MOMENT — AND IT IS NEVER A SILENT BLEND
# ------------------------------------------------------------------------
#     "deadreckon"      no fix has ever been adopted. Anchor is the ASSUMED start
#                       pose. R2_COORDINATES.md section 6a: +/-40-75 mm per 1 m
#                       leg, 50-150 mm absolute, and unbounded over a route.
#     "slam_anchored"   the anchor was last re-established from a `map` -> `odom`
#                       fix taken AT REST, and dead reckoning has carried it
#                       forward for at most one bounded segment since.
#
# Those are the only two, they are named in every telemetry payload and in every
# leg of the mission report, and they are never averaged together. When the
# operator asks why a run was 8 cm out, "leg 3 ran on dead reckoning because
# localisation dropped" is the answer that matters, and it is only available if
# the follower recorded it at the time.
#
# WHY THE FIX IS TAKEN AT REST, AND WHY THE ANCHOR MOVES RATHER THAN THE POSE
# ---------------------------------------------------------------------------
# Scans reach this Pi over MQTT at ~9.5 Hz, so at least 16 mm of travel separates
# one from the next and a match computed while moving is stale by more than the
# error it is meant to remove. The turn-then-drive rhythm already stops between
# segments, so stop-and-fix costs nothing — it is the same settle.
#
# The fix moves the ANCHOR, not the live pose. Blending a correction into the
# pose would leave this node with two sources of truth that disagree mid-leg, and
# a `_drive` measuring its own displacement would read the correction as motion it
# had performed. Re-anchoring keeps exactly one pipeline and puts the jump at a
# standstill where nothing is measuring against it.
ARENA_FIX_ENABLED = CFG.get("FPMS_MISSION_ARENA_FIX", "1") not in ("0", "false", "no")
# Whether the LiDAR mount calibration behind every fix has been measured.
# LIDAR_ZERO_OFFSET_DEG and LIDAR_ROTATION_SIGN (fpms_lidar_ros.py:164-168) are
# UNVERIFIED, and this matters MORE with SLAM than it did with a wall fit: a
# wrong rotation sign mirrors every scan, so the map is built mirrored, matches
# itself perfectly, and localises the rover confidently into a reflected room.
# Until it is measured, a fix buys precision without proving accuracy, and every
# payload that carries one carries this flag beside it.
ARENA_FIX_CALIBRATION_VERIFIED = False
ARENA_FIX_MAP_FRAME = CFG.get("FPMS_MISSION_MAP_FRAME", "map")
ARENA_FIX_ODOM_FRAME = CFG.get("FPMS_MISSION_ODOM_FRAME", "odom")
FIX_MAX_AGE_S = 3.0            # older than this and it is not "where I am now"
FIX_STILL_S = 0.5              # wheels must have been commanded zero this long
# Guards on ADOPTING a fix. A scan match that fails does not report failure — it
# reports a pose. At a standstill, a correction this large is far more likely to
# be a bad match or a loop closure landing mid-route than a real discovery, and
# adopting it would rotate or translate every remaining leg.
FIX_MAX_HEADING_DISAGREE_DEG = _cfg_float(
    "FPMS_MISSION_FIX_MAX_HEADING_DEG", 45.0, 5.0, 180.0)
FIX_MAX_JUMP_MM = _cfg_float("FPMS_MISSION_FIX_MAX_JUMP_MM", 400.0, 50.0, 2000.0)

POSE_DEADRECKON = "deadreckon"
POSE_SLAM = "slam_anchored"

# HOW THE ROVER COMES HOME.
#   retrace  replay the MEASURED outbound motions in reverse. Proven on this
#            rover, needs no map, and cancels drift by construction. THE DEFAULT,
#            and the only strategy that works with no localisation at all.
#   planned  plan a fresh route home from the localised pose. Shorter, and better
#            WHEN AND ONLY WHEN localisation is live — a fresh plan carries every
#            millimetre of accumulated dead-reckoning drift home with it, so
#            without a fix it is strictly worse than the retrace.
# Never silently chosen: `planned` is refused at accept time if localisation is
# not actually live, rather than falling back and quietly driving the other one.
RETURN_STRATEGIES = ("retrace", "planned")
DEFAULT_RETURN = CFG.get("FPMS_MISSION_RETURN", "retrace")
if DEFAULT_RETURN not in RETURN_STRATEGIES:
    CFG_NOTES.append(f"FPMS_MISSION_RETURN={DEFAULT_RETURN!r} unknown; using retrace")
    DEFAULT_RETURN = "retrace"

BACKENDS = ("deadreckon", "nav2")
DEFAULT_BACKEND = CFG.get("FPMS_MISSION_BACKEND", "deadreckon")
if DEFAULT_BACKEND not in BACKENDS:
    CFG_NOTES.append(f"FPMS_MISSION_BACKEND={DEFAULT_BACKEND!r} unknown; using deadreckon")
    DEFAULT_BACKEND = "deadreckon"

# Set FPMS_MISSION_REQUIRE_LIDAR=0 only for a bench run with the LiDAR unplugged.
REQUIRE_LIDAR = CFG.get("FPMS_MISSION_REQUIRE_LIDAR", "1") not in ("0", "false", "no")
# Set FPMS_MISSION_ALLOW_SHARED_CMDVEL=1 only once teleop's idle heartbeat is
# suppressed and you are deliberately accepting the risk.
ALLOW_SHARED_CMDVEL = CFG.get("FPMS_MISSION_ALLOW_SHARED_CMDVEL", "0") in ("1", "true", "yes")


# ==================================================================== HELPERS
def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def wrap180(deg):
    """Fold degrees into (-180, 180]."""
    d = (float(deg) + 180.0) % 360.0 - 180.0
    return 180.0 if d == -180.0 else d


def wrap_pi(rad):
    r = (float(rad) + math.pi) % (2.0 * math.pi) - math.pi
    return math.pi if r == -math.pi else r


def heading_error_deg(target_deg, actual_deg):
    """Signed shortest rotation from actual to target, degrees CCW."""
    return wrap180(target_deg - actual_deg)


def bearing_deg(dx_mm, dy_mm):
    """World bearing of a displacement, degrees CCW from +x."""
    return math.degrees(math.atan2(dy_mm, dx_mm))


def jnum(v, nd=None):
    try:
        f = float(v)
    except Exception:
        return None
    if not math.isfinite(f):
        return None
    return round(f, nd) if nd is not None else f


def _rate_hz(times, now, window=5.0):
    """Publish rate of a topic from its arrival times, or None.

    Over a window rather than from the last two samples: a single late message
    on a WiFi link that swings -47 to -78 dBm would otherwise report a topic as
    dead when it is merely jittering.
    """
    try:
        recent = [t for t in times if now - t <= window]
        if len(recent) < 2:
            return None
        span = recent[-1] - recent[0]
        if span <= 0:
            return None
        return (len(recent) - 1) / span
    except Exception:
        return None


def yaw_from_quat(q):
    s = 2.0 * (q.w * q.z + q.x * q.y)
    c = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(s, c)


def log(*a):
    print(time.strftime("[%H:%M:%S]"), *a, flush=True)


# ================================================================== SEGMENTS
@dataclass
class Segment:
    """One commanded motion, and what it actually did.

    `target` is signed: degrees CCW for a turn, millimetres along the current
    heading for a drive (negative = reverse). `measured` is filled in AFTER the
    segment settles and is the number the retrace inverts — never `target`.
    """
    kind: str                 # "turn" | "drive"
    target: float
    measured: float = 0.0
    dock: bool = False        # bounded dock burst rather than a cruise leg
    retrace: bool = False     # part of the replayed return
    crawl: bool = False       # runs on RAW DUTY (/cmd_duty), not /cmd_vel
    reason: str = ""
    elapsed_s: float = 0.0
    lateral_mm: float = 0.0   # drift across the leg, reported not corrected
    approach: bool = False    # aimed at the leg's REAL target, not a via point
    handover: bool = False    # ended early: the LiDAR says the dock takes over
    docked: bool = False      # ended AT the stand-off -- an arrival, not a stop
    # WHAT THE PLAN ASKED FOR, stamped by whatever built this Segment against a
    # live target. These are what the budget guards in `_run_one` measure the
    # COMMAND against, and a Segment that cannot say what it was planned to do
    # cannot be checked -- so the default means "unbudgeted" and is used only
    # by motions whose plan IS their target: a retrace replaying a measured
    # rotation, or the home trim closing a residual it has just measured.
    plan_remaining_mm: float = -1.0   # distance left to the target; <0 = unknown

    @property
    def executed(self):
        return bool(self.reason)


def split_legs(dist_mm, dock=True):
    """Break ONE LEG's straight run into bounded segments: cruise, then dock.

    `dock=False` chops the whole distance into cruise segments and appends no
    dock burst. That is for a PASS-THROUGH point -- an A* detour waypoint -- and
    for nothing else. The rover is not stopping there, so the slow bounded
    approach that exists to arrive accurately would only spend MIN_PULSE_S
    bursts and settles on a place nobody is measuring. Every real target still
    docks, because every real target is somewhere the rover holds.

    (Historical name. What comes out are SEGMENTS of a single leg — see the
    module docstring's terminology note — not legs of a route.)

    Two different bounds for two different reasons. The cruise legs are bounded
    at MAX_LEG_MM so heading is re-measured often enough that dead reckoning
    stays honest and the obstacle guard is re-evaluated from a standstill. The
    final DOCK_APPROACH_MM is broken into DOCK_STEP_MM bursts because that — NOT
    a lower speed — is the only way this firmware can dock slowly.

    Returns [(mm, is_dock), ...] summing to dist_mm — or an EMPTY LIST when the
    whole remaining distance is under MIN_MOVE_MM. Empty means "this chassis
    cannot express a motion that short", which is a real answer and the caller
    treats it as arrival with a reported residual. Emitting the segment anyway
    would command a burst too short to move, and the stall detector would then
    abort the mission over a firmware limit nobody violated.
    """
    out = []
    d = float(dist_mm)
    if not math.isfinite(d) or d < MIN_MOVE_MM:
        return out

    dock_total = min(DOCK_APPROACH_MM, d) if dock else 0.0
    cruise = d - dock_total
    # A cruise remainder too short to command belongs to the dock, not to a
    # segment that would stand still.
    if 0.0 < cruise < MIN_MOVE_MM:
        dock_total += cruise
        cruise = 0.0

    while cruise > 1e-6:
        leg = min(MAX_LEG_MM, cruise)
        # Never leave a stub behind: a leg under MIN_LEG_MM is shorter than the
        # settle noise it would be measured against, so absorb it here.
        if 0.0 < cruise - leg < MIN_LEG_MM:
            leg = cruise
        out.append((leg, False))
        cruise -= leg

    if dock_total > 1e-6 and DUTY_CRAWL:
        # ONE SEGMENT, NOT A CHAIN OF BURSTS. The chopping below exists for a
        # reason this file states plainly -- "that, NOT a lower speed, is the
        # only way this firmware can dock slowly" -- and that reason is a
        # property of the /cmd_vel path, not of the chassis. On raw duty a
        # lower speed DOES exist, so the dock is one slow crawl and the
        # stop-settle-stop staircase is no longer buying anything.
        out.append((dock_total, True))
    elif dock_total > 1e-6:
        # Two bounds, and the SMALLER wins: at most DOCK_STEP_MM per burst so the
        # approach is slow, but never so many bursts that each one drops under
        # MIN_MOVE_MM and stops moving. 150 mm of approach in 70 mm steps is 3
        # bursts of 50 mm by the first rule alone — every one of them too short
        # to move.
        by_step = int(math.ceil(dock_total / DOCK_STEP_MM))
        by_floor = int(math.floor(dock_total / MIN_MOVE_MM))
        n = max(1, min(by_step, max(1, by_floor)))
        step = dock_total / n
        out.extend([(step, True)] * n)
    return out


def plan_route(x_mm, y_mm, heading_deg, tx_mm, ty_mm, dock=True):
    """Nominal turn-then-drive plan from a pose to a point.

    Nominal because execution re-plans: after every leg the bearing is
    re-measured and a correction turn inserted if it has drifted past
    BEARING_TOL_DEG. This plan is what telemetry counts segments against and
    what the ETA is computed from.
    """
    dx, dy = tx_mm - x_mm, ty_mm - y_mm
    dist = math.hypot(dx, dy)
    segs = []
    if dist > ARRIVE_TOL_MM:
        turn = heading_error_deg(bearing_deg(dx, dy), heading_deg)
        if abs(turn) >= BEARING_TOL_DEG:
            segs.append(Segment("turn", turn))
        for mm, is_dock in split_legs(dist, dock=dock):
            segs.append(Segment("drive", mm, dock=is_dock,
                                crawl=bool(is_dock and DUTY_CRAWL)))
    return segs


def plan_multi_route(x_mm, y_mm, heading_deg, targets, grid=None, notes=None):
    """Chain `plan_route` across an ordered list of (x_mm, y_mm) waypoints.

    Returns [((tx_mm, ty_mm), [Segment, ...]), ...] — grouped by leg, because
    the segment budget, the telemetry phase and the hold at each target are all
    per-leg ideas and flattening them here would only mean regrouping later.
    `route_segments` flattens when a flat list is what is wanted.

    THERE IS NO SECOND GEOMETRY ROUTINE HERE, AND THERE MUST NEVER BE ONE.
    Each leg is `plan_route` called again, and the pose it is planned from is the
    pose the previous leg ENDS at, obtained by walking that leg's own segments
    through `apply_segment` — the same function the executor's forward
    kinematics and the preview both use. Anything else (chaining bearings
    analytically, say) would be a parallel implementation of the same geometry,
    and the two would eventually disagree. A drawn route that disagrees with the
    driven one is worse than no route at all.

    `measured=False` because nothing has executed: a plan is made of targets.
    The executor still re-measures after every leg and inserts corrections, so
    this is the nominal intent, never a promise.
    """
    pose = (float(x_mm), float(y_mm), float(heading_deg))
    legs = []
    for tx, ty in targets:
        # `grid=None` is EXACTLY the old call, so every existing caller and
        # every off-robot test keeps the straight-line behaviour it was written
        # against. With a grid, `plan_grid_route` still returns `plan_route`'s
        # own segments unless something is actually in the way -- see its
        # docstring; the detour is the exception, never the default.
        segs, note = plan_grid_route(pose[0], pose[1], pose[2], tx, ty, grid=grid)
        if note is not None and notes is not None:
            notes.append(note)
        pose = apply_segments(pose, segs, measured=False)
        legs.append(((tx, ty), segs))
    return legs


def route_segments(legs):
    """Flatten `plan_multi_route` output into one segment list, in drive order."""
    out = []
    for _target, segs in legs:
        out.extend(segs)
    return out


def invert_segments(segs):
    """THE RETRACE. Reverse the executed segments and negate what was MEASURED.

    This is the whole trick, and it is three lines because it has to be
    obviously correct:

      * reversed order, so the last thing done is the first thing undone;
      * sign flipped, so each motion is cancelled rather than repeated;
      * MEASURED magnitude, so the error in each outbound motion is undone by
        the same amount it was made by, and cancels instead of accumulating.

    Drives are replayed as reverse motion rather than as a turn-around, so the
    outbound turns are undone in place and the rover arrives already facing the
    start heading. Segments that never executed are skipped — an aborted segment
    moved by whatever it measured before it aborted, which is what is recorded.

    ONE THING THE THREE LINES CANNOT DO ON THEIR OWN: a motion that came out
    below MIN_MOVE_MM / MIN_TURN_DEG cannot be replayed as its own burst, because
    a burst that short does not move this chassis at all (see the docstring). It
    is not simply dropped — dropping it silently would leave exactly that much
    error uncancelled, which is the one thing a retrace exists to prevent.

    So it is carried into the NEXT ADJACENT motion of the same kind, and ONLY
    while nothing of the other kind intervenes. That restriction is the whole
    correctness argument and it is easy to get wrong: two drives with no turn
    between them share a heading and genuinely sum, but two drives SEPARATED BY A
    TURN point in different directions, and adding them would send the rover off
    along the wrong one. The moment a segment of the other kind appears, any
    pending carry becomes uncancellable and is handed to the residual instead.

    `retrace_residual` reports whatever could not be given back, rather than
    leaving a few millimetres of unexplained error looking like drift.
    """
    return _retrace_walk(segs)[0]


def retrace_residual(segs):
    """What `invert_segments` could not give back, per kind.

    Non-zero here means the rover will stop that far short of where it set off,
    for a reason that is physical rather than a fault: the chassis has no motion
    that small, or the small motion sat between two turns and could not be merged
    into either. Reported in events/mission_done so a millimetre of unexplained
    error never has to be guessed at.
    """
    return _retrace_walk(segs)[1]


def _retrace_walk(segs):
    """(retrace segments, residual per kind). One walk, so the replay and the
    report of what it could not replay can never disagree."""
    out = []
    residual = {"turn_deg": 0.0, "drive_mm": 0.0}
    key = {"turn": "turn_deg", "drive": "drive_mm"}
    carry_kind = None
    carry = 0.0

    def flush():
        nonlocal carry_kind, carry
        if carry_kind is not None and abs(carry) > 1e-9:
            # A MERGED DRIVE IS EMITTED, NOT DISCARDED. Under
            # RETRACE_ONE_MOTION the drives are deliberately carried until a
            # turn intervenes, so the carry arriving here is the whole run
            # home -- handing it to the residual would silently refuse to
            # drive back. Anything still under the minimum move becomes
            # residual exactly as it always did.
            if (carry_kind == "drive" and RETRACE_ONE_MOTION
                    and min_pulse_ok("drive", carry)):
                out.append(Segment("drive", carry, retrace=True,
                                   crawl=DUTY_CRAWL))
            else:
                residual[key[carry_kind]] += carry
        carry_kind, carry = None, 0.0

    for s in reversed(segs):
        if not s.executed or abs(s.measured) < 1e-9:
            continue
        if carry_kind is not None and carry_kind != s.kind:
            # A segment of the other kind has intervened, so the pending motion
            # can no longer be merged into anything: after a turn, the next drive
            # points somewhere else entirely.
            flush()
        carry_kind = s.kind
        carry -= s.measured
        if s.kind == "drive" and RETRACE_ONE_MOTION:
            # ONE MOTION, not one per outbound burst. Keep summing while the
            # kind does not change; `flush` emits it when a turn intervenes
            # or the walk ends. The cap is the only thing that can split it,
            # so a merged run can never become unbounded blind travel.
            if abs(carry) >= RETRACE_MAX_MOTION_MM:
                out.append(Segment("drive", carry, retrace=True,
                                   crawl=DUTY_CRAWL))
                carry_kind, carry = None, 0.0
            continue
        if min_pulse_ok(s.kind, carry):
            out.append(Segment(s.kind, carry, dock=s.dock, retrace=True))
            carry_kind, carry = None, 0.0
    flush()
    return out, residual


def apply_segment(pose, seg, measured=True):
    """Forward-kinematics one segment. pose = (x_mm, y_mm, heading_deg)."""
    x, y, h = pose
    val = seg.measured if (measured and seg.executed) else seg.target
    if seg.kind == "turn":
        return (x, y, wrap180(h + val))
    r = math.radians(h)
    return (x + val * math.cos(r), y + val * math.sin(r), h)


def apply_segments(pose, segs, measured=True):
    for s in segs:
        pose = apply_segment(pose, s, measured=measured)
    return pose


# THE HARD CEILING ON HOW LONG THE WHEELS MAY TURN, ON WALL CLOCK ALONE.
#
# 2026-08-02: a 300mm segment ran roughly a metre and struck an obstacle. The
# distance limit never fired, and the reason is worth stating exactly, because
# every other guard in this file shares the assumption it broke.
#
# `_displacement` projects the odometry delta onto the heading. During that run
# the reported pose jumped to (474, -1995) while the rover was heading +y, so
# the projection `along` went large and NEGATIVE. The test is
# `sign * along >= stop_at`; a negative value can never satisfy a positive
# threshold, so the segment could not terminate on distance. Only the LiDAR
# front guard stopped it.
#
# So: garbage odometry silently DISABLES the distance limit. Every guard that
# reads odometry has that failure mode. This one does not read odometry at all.
#
# The bound is deliberately crude — worst-case speed x time — because its whole
# job is to survive the sensors being wrong. FULL_DUTY_MPS is derived from that
# incident (~0.87m travelled in ~1.45s before the guard fired) and is a MEASURED
# LOWER BOUND on how fast this chassis moves when the firmware applies its
# ~50% duty floor. It is not a setpoint and cannot be tuned down: the firmware's
# PWM_MOTOR_DEAD_ZONE (200 of 400 ticks) is ADDED as feed-forward, so 50.25%
# duty is the smallest non-zero output that exists. See research/R4_FIRMWARE.md.
# Was a hard 0.65: the speed Yahboom FACTORY firmware forced on EVERY command,
# because its dead zone discarded amplitude. Under linorobot firmware cmd_vel
# amplitude is honoured, so the rover really travels at CRUISE_MPS and a cap
# derived from 0.65 fires roughly 3.6x too early — it aborted m2 in 1s with
# the wheels barely turning. Configurable so a firmware swap can move it back.
FULL_DUTY_MPS = _cfg_float("FPMS_MISSION_FULL_DUTY_MPS", 0.65, 0.05, 1.50)
BURST_CAP_SLACK = 1.6
# THE ORDERING OF THE TWO CRAWL BOUNDS IS THE DESIGN, SO IT IS CHECKED. The
# crawl's burst cap grows at BURST_CAP_SLACK/CRAWL_CAP_MPS seconds per metre
# and its segment timeout at 1/CRAWL_MIN_MPS, so "the cap always fires first"
# is exactly CRAWL_CAP_MPS > BURST_CAP_SLACK * CRAWL_MIN_MPS -- true at every
# distance when it holds and false at every distance when it does not. Both
# are config-overridable, and an override that inverts them would not fail, it
# would quietly demote the tight sensor-independent bound behind the loose
# slow-progress one. Announced instead.
if CRAWL_CAP_MPS <= BURST_CAP_SLACK * CRAWL_MIN_MPS:
    CFG_NOTES.append(
        "CRAWL_CAP_MPS %.3f m/s is not above BURST_CAP_SLACK x CRAWL_MIN_MPS "
        "(%.1f x %.3f = %.3f), so the segment TIMEOUT fires before the burst "
        "cap at every distance and the crawl's blind-running bound is inert"
        % (CRAWL_CAP_MPS, BURST_CAP_SLACK, CRAWL_MIN_MPS,
           BURST_CAP_SLACK * CRAWL_MIN_MPS))
# Fixed time a burst spends accelerating before it is at speed, measured on
# this chassis. Applies to every segment; it dominates the SHORT ones.
RAMP_ALLOWANCE_S = _cfg_float("FPMS_MISSION_RAMP_ALLOWANCE_S", 1.5, 0.0, 4.0)


def burst_cap_s(seg):
    """Longest the wheels may run for this segment, ignoring all sensors.

    Answers one question only: at the fastest this chassis can physically move,
    how long until it has covered the segment? Anything beyond that is the
    rover running blind, whatever the odometry claims.
    """
    if seg.kind != "drive":
        return None
    mm = abs(seg.target)
    # ADDITIVE RAMP ALLOWANCE. The multiplicative slack alone models a chassis
    # ALREADY AT SPEED. A short burst spends most of its life accelerating, so a
    # 92mm segment needed ~1.16s against a 0.67s cap and aborted 6mm short of
    # landing -- it had measured +86mm of the +92mm asked. The encoders were
    # never the problem; this formula was.
    #
    # Fixing it by tuning FULL_DUTY_MPS DOWN inverts the guard's own argument:
    # that constant must OVER-estimate chassis speed for the bound to mean
    # anything, and 0.10 had quietly granted a 425mm segment 6.8s of blind
    # running. The fixed ramp+settle term buys the headroom without the bound.
    # MEASURED RAMP, 2026-08-14. A 70 mm dock burst achieved 37 mm in 1.88 s
    # (~20 mm/s) against a 180 mm/s setpoint: on a burst this short the velocity
    # path spends its whole life accelerating and never reaches speed, so a cap
    # derived from cruise speed fires before the distance can land. It aborted
    # m2 in the DOCKING phase at 993 of 1088 mm. The additive term therefore has
    # to cover a full ramp, not just the pulse floor and the settle.
    #
    # This is a mitigation, not the fix. The golden program drove fine moves on
    # RAW DUTY (FINE_FORWARD_POWER = 18), which has no ramp at all; /cmd_duty
    # now exists on the bridge for exactly that. Once dock segments use it, this
    # term should come back down.
    # A RAW-DUTY CRAWL IS NOT A FULL-DUTY BURST, and the bound has to be sized
    # for the motion actually commanded or the guard fires on healthy travel.
    # FULL_DUTY_MPS is 0.18 here, so a 150 mm crawl would be capped at ~3.6 s
    # -- less than it legitimately takes. Same guard, same shape, same
    # sensor-independence: only the worst-case speed changes.
    if getattr(seg, "crawl", False) and DUTY_CRAWL:
        return max(MIN_PULSE_S + 0.2,
                   (mm / 1000.0) / CRAWL_CAP_MPS * BURST_CAP_SLACK
                   + STOP_SETTLE_S + CRAWL_START_ALLOWANCE_S)
    return max(MIN_PULSE_S + 0.2,
               (mm / 1000.0) / FULL_DUTY_MPS * BURST_CAP_SLACK
               + MIN_PULSE_S + STOP_SETTLE_S + RAMP_ALLOWANCE_S)


def segment_timeout_s(seg):
    """Per-segment ceiling: 3x the nominal duration, plus the settle, plus slack.

    Generous on purpose — this is the backstop for a segment that is making slow
    progress, while the stall detector is what catches one making none.

    NOTE this is derived from CRUISE_MPS, a SETPOINT the firmware ignores, so it
    is far too generous in wall-clock terms. burst_cap_s above is the real
    ceiling; this remains as the slow-progress backstop it was written to be.
    """
    if seg.kind == "drive":
        # The crawl backstop is derived from CRAWL_MIN_MPS, a LOWER bound on
        # crawl speed, for the mirror of burst_cap_s's reason: a timeout
        # derived from CRUISE_MPS is far too tight for a motion deliberately
        # slower than cruise, and would end every long return as a fault.
        if getattr(seg, "crawl", False) and DUTY_CRAWL:
            return max(6.0, abs(seg.target) / 1000.0 / max(CRAWL_MIN_MPS, 1e-6)
                       + STOP_SETTLE_S + 2.0)
        nominal = abs(seg.target) / 1000.0 / max(CRUISE_MPS, 1e-6)
        return max(3.0, nominal * 3.0 + STOP_SETTLE_S + 2.0)
    # A DUTY TURN IS NOT A VELOCITY TURN. TURN_RADPS is a /cmd_vel setpoint;
    # the duty turn spins open-loop at TURN_DUTY and was measured at 0.075
    # rad/s, so sizing this backstop from 0.45 gave a 38.6deg turn 7.7s for a
    # motion that physically needs ~9s -- it aborted short every time. The
    # wrong-way, rotation-overrun, stall and dead-gyro guards are what really
    # bound this loop; this is only the sensor-independent backstop.
    rate = TURN_DUTY_RADPS if (DUTY_TURN and seg.kind == "turn") else TURN_RADPS
    nominal = math.radians(abs(seg.target)) / max(rate, 1e-6)
    return max(4.0, nominal * 3.0 + TURN_SETTLE_S + 2.0)


def turn_settle_s(deg):
    """How long to let a turn coast before MEASURING it.

    GOLDEN TECHNIQUE (phase6_latest.py `_p5_navdrive._spin`): the coast after a
    big spin is longer than the coast after a small one, and that code waited an
    extra 0.6 s beyond its normal settle whenever a turn exceeded 45 degrees.
    Measuring during the coast is measuring a moving rover, and the number it
    produces is the number the retrace replays — so a settle that is too short
    does not make the mission quicker, it makes the way home wrong.
    """
    return TURN_SETTLE_S + (0.6 if abs(float(deg)) > 45.0 else 0.0)


def min_pulse_ok(kind, target):
    """Is this motion long enough for the firmware to act on it at all?

    See the docstring: a burst under MIN_PULSE_S ends before the velocity loop
    has converged, so it moves nothing. Planning is supposed to guarantee this,
    and this is the assertion that says so out loud at the one place a Segment
    becomes a command.
    """
    if kind == "turn":
        return abs(float(target)) >= MIN_TURN_DEG - 1e-9
    return abs(float(target)) >= MIN_MOVE_MM - 1e-9


def origin_is_stale(origin_mtime, boot_time, now=None):
    """Was teleop's origin file written BEFORE the machine last booted?

    The file survives a reboot; the board's odometry does not — it restarts at 0.
    So a reference captured at odom (9.2, 11.9) m puts a freshly-booted rover at
    (-9182, -11926) mm inside a 1200 mm arena, and this node will plan a
    confident route from there. That is not hypothetical; it happened.

    Pure arithmetic on two timestamps so it can be tested off-robot. `None` for
    either input means "cannot tell", and the honest answer to that is False —
    the arena-bounds preflight is the backstop that does not need a clock.
    """
    if origin_mtime is None or boot_time is None:
        return False
    return float(origin_mtime) < float(boot_time)


def eta_seconds(segs):
    """Nominal remaining time for a segment list, settles included."""
    total = 0.0
    for s in segs:
        if s.kind == "drive":
            mps = (CRAWL_NOMINAL_MPS
                   if (getattr(s, "crawl", False) and DUTY_CRAWL)
                   else CRUISE_MPS)
            total += abs(s.target) / 1000.0 / max(mps, 1e-6) + STOP_SETTLE_S
        else:
            total += math.radians(abs(s.target)) / max(TURN_RADPS, 1e-6) + TURN_SETTLE_S
    return total


def route_eta_seconds(legs, returns_home):
    """Nominal wall time for a whole route, from `plan_multi_route` output.

    The retrace is counted as a SECOND OUTBOUND rather than estimated on its
    own: it replays the same motions with the same magnitudes, so by
    construction it costs what the outbound cost. Every target gets a HOLD_S,
    including the last one — the worker settles at every target it reaches,
    which the old single-target estimate for `home` quietly left out.
    """
    outbound = eta_seconds(route_segments(legs))
    total = outbound + len(legs) * HOLD_S
    return total + outbound if returns_home else total


def remaining_distance_mm(segs):
    return sum(abs(s.target) for s in segs if s.kind == "drive")


# ============================================================ OBSTACLE GUARD
def front_clearance_mm(ranges_m, cone_deg=FRONT_CONE_DEG, reverse=False,
                       range_max_m=6.0, self_filter_mm=None):
    """Nearest return inside the cone the rover is moving towards, mm or None.

    Fed from fpms-rover-agent's `telemetry/lidar` payload, because that agent
    owns the only live LiDAR on this rover — the board's own /scan is dead (all
    ranges 0.0) and must never be used here.

    The scan is 360 degrees, so reversing is guarded exactly as well as driving
    forwards: `reverse=True` looks at the cone about 180 rather than about 0.
    That is what makes a reverse retrace safe enough to prefer over turning
    around twice.

    Zeros are "no return", not "obstacle at the sensor" — the same trap Nav2
    falls into with a zero-filled LaserScan. Saturated bins are the driver's max
    range, not a surface (arena.ts RANGE_SATURATION_FRAC).

    AND THE CHASSIS IS NOT AN OBSTACLE. This function had no self-filter while
    the grid path had one, so the two disagreed about what "in front" contains:
    the grid dropped the rover's own bodywork and this guard aborted on it. See
    SELF_FILTER_MM for the six-scan measurement and for why the comparison is
    `<=` in BOTH places -- the returns land on exactly 140 and exactly 150, so a
    strict `<` leaked the very samples the filter exists to remove.
    """
    if not ranges_m:
        return None
    selff = SELF_FILTER_MM if self_filter_mm is None else float(self_filter_mm)
    n = len(ranges_m)
    step = 360.0 / n
    centre = 180.0 if reverse else 0.0
    sat = range_max_m * 0.995
    best = None
    for i, r in enumerate(ranges_m):
        try:
            rv = float(r)
        except Exception:
            continue
        if not math.isfinite(rv) or rv <= 0.0 or rv >= sat:
            continue
        if abs(wrap180(i * step - centre)) > cone_deg:
            continue
        mm = rv * 1000.0
        if mm <= selff:
            continue
        if best is None or mm < best:
            best = mm
    return best


def min_clearance_mm(ranges_m, range_max_m=6.0, self_filter_mm=None):
    """Nearest return at any bearing — the guard used while turning in place.

    IT SHARES `front_clearance_mm`'S SELF-FILTER, and it is the caller that
    needed it most: a 360 degree minimum sees the chassis return at EVERY
    bearing, so before the filter existed this read 130 mm against a
    ROTATE_CLEAR_MM of 80 on a parked, unobstructed rover -- 50 mm away from
    aborting every turn, including the ~50 degree turn M1 is built around.
    """
    return front_clearance_mm(ranges_m, cone_deg=180.0, reverse=False,
                              range_max_m=range_max_m,
                              self_filter_mm=self_filter_mm)



# ======================================================= GRID PLANNER (A*)
# WHAT THIS IS, AND -- MORE IMPORTANTLY -- WHAT IT IS NOT
# ------------------------------------------------------
# Until now the only answer to an obstacle was ABORT_OBSTACLE: stop the wheels
# and end the mission. That is the right answer when nothing else is known, and
# IT STAYS REACHABLE. Everything in this section is a safety net stretched in
# front of that abort, never a replacement for it: an empty grid, a stale grid,
# a search that finds nothing, or a replan cap that has been reached all end in
# the same abort, with the same operator-facing string, as before.
#
# THE STRAIGHT LINE IS STILL THE PLAN.
# `plan_route` was calibrated against this chassis (70 mm legs, ~0.6 % distance
# error, +/-1-4 deg per turn) and a 50 mm grid cannot improve on it. Quantising
# an already-clear run onto cell centres can only ADD turns, and on this chassis
# a turn is the expensive motion -- each one costs more heading error than a
# tidier path saves. So `plan_grid_route` asks one question first: is the
# straight line clear in the grid as it stands? Only when the answer is no does
# it search. On a clean arena the output is `plan_route`'s output, segment for
# segment, which is what the m2 preview regression (744 mm, 10 segments, 11
# waypoints from (972, 228)) actually checks.
#
# WHAT WAS EVALUATED AND DELIBERATELY NOT BUILT
# ---------------------------------------------
# All four are the standard answers to "make the planner better", all four are
# in the literature, and all four are wrong for a 24 x 24 grid on this rover.
# Recorded with the numbers, because the next person to read this will be told
# to add them and deserves the measurement rather than an opinion.
#
#   D* LITE / incremental replanning. The usual answer for live rerouting, and
#     it optimises the wrong half. MEASURED ON THIS PI: a full worst-case A* over
#     this grid is 1.2 ms, and the costmap rebuild that must happen anyway when
#     the occupancy grid changes is 1.2 ms. D* Lite would save part of the first
#     number and none of the second, in exchange for ~200 lines of incremental
#     bookkeeping with three well-known silent-corruption traps (exact float
#     comparison on rhs values with sqrt(2) costs; priority-queue membership
#     semantics that the usual lazy-deletion idiom breaks; the underconsistent
#     Pred(u) + {u} branch). It pays off at a few hundred times this many cells.
#     A search that is re-derived from scratch every time also cannot carry a
#     stale belief across a replan, which on a rover whose pose is dead
#     reckoning is worth more than the millisecond.
#   LAZY THETA*. Defers the line-of-sight check to expansion. Its published
#     speed-up is 1.3-1.7x on 26-neighbour 3D grids; on 8-neighbour 2D at this
#     size the saving is noise, and it adds a repair path (SetVertex) that can
#     only be wrong. `theta_star` memoises line-of-sight instead, which gets most
#     of the same win with no new failure mode.
#   FIELD D* / interpolated costs. Solves a problem this rover does not have:
#     its legs are already any-angle, and the residual is far below the +/-1-4
#     degrees each real turn costs.
#   A FULL FOOTPRINT CHECK instead of a radius. Correct for a long chassis on a
#     grid with fixed headings. Here the path is any-angle and the heading
#     changes along it, so the circumscribed radius is both simpler and never
#     optimistic -- and being never optimistic is the only property that matters.
#
# WHY A GRID AND NOT A POLYGON WORLD. The only obstacle sensor on this rover is
# a 360-bin LiDAR arriving over MQTT, whose mount yaw and rotation sign are
# still UNVERIFIED (fpms_lidar_ros.py:164-168). Fitting shapes to returns of
# unknown orientation would dress a calibration error up as geometry. A grid
# says no more than the sensor does: "something was seen in this 50 mm square".

# The planner is switchable because a competition morning is not the time to
# discover a new code path. Three settings, in increasing order of how much they
# are allowed to do:
#
#   straight  the pre-A* behaviour, exactly: no grid consulted, no detour
#             possible, obstacle means abort. The bail-out switch.
#   astar     8-connected grid A* with the string-puller, as first shipped.
#   theta     ANY-ANGLE search (Theta*). The default, and the reason is on this
#             chassis rather than in the literature -- see `turn_cost_mm`: one
#             90 degree turn costs this rover about as much time as 375 mm of
#             driving, so a planner that can only turn in 45 degree steps is
#             paying the most expensive thing it owns for the privilege of
#             staying on the grid. `theta` lets a leg point anywhere.
#
# `astar` is kept as a first-class setting, not as dead code: it is the fallback
# if `theta` ever misbehaves on the field, and both are tested.
PLANNER = str(CFG.get("FPMS_MISSION_PLANNER", "theta")).strip().lower()
if PLANNER not in ("theta", "astar", "straight"):
    CFG_NOTES.append("FPMS_MISSION_PLANNER=%r is not 'theta', 'astar' or "
                     "'straight'; using 'theta'" % PLANNER)
    PLANNER = "theta"

# PER LEG, not per mission. A leg that has had to route around five things is
# not making progress towards its target any more, and the honest report is the
# abort the operator would have got anyway.
REPLAN_MAX = int(_cfg_float("FPMS_MISSION_REPLAN_MAX", 5, 0, 20))

# 50 mm: a quarter of the robot's width, and small enough that the gap between
# two obstacles either exists in the grid or is too narrow to drive anyway.
GRID_MM = _cfg_float("FPMS_MISSION_GRID_MM", 50.0, 20.0, 200.0)

# HALF-WIDTH INCLUDING THE OVERHANG, not the wheelbase. A* plans for a POINT;
# this is the number that turns a point path into one this rover can occupy.
ROBOT_RADIUS_MM = _cfg_float("FPMS_MISSION_ROBOT_RADIUS_MM", 170.0, 0.0, 400.0)

# The arena boundary is inflated separately so it can be relaxed on a field
# whose edge is a taped line rather than a wall, without also letting the rover
# graze real obstacles.
WALL_PAD_MM = _cfg_float("FPMS_MISSION_WALL_PAD_MM", ROBOT_RADIUS_MM, 0.0, 400.0)

# FORGETTING IS A FEATURE. A cell nobody has seen for this long stops blocking
# routes, so a path that has been cleared re-opens on its own. Long enough to
# survive the LiDAR dropping a few scans at 9.83 Hz; short enough that a person
# who steps out of the way is gone before the next leg.
OCC_TTL_S = _cfg_float("FPMS_MISSION_OCC_TTL_S", 6.0, 0.5, 120.0)

# One bin is noise; two bins in the same 50 mm square inside the TTL is a
# surface. This is the cheapest available defence against a single bad return
# walling off the only route to the target.
OCC_MIN_HITS = int(_cfg_float("FPMS_MISSION_OCC_MIN_HITS", 2, 1, 20))

# Beyond the arena diagonal (1697 mm) a return is somebody's furniture, not an
# obstacle on this route, and folding it in would only invent walls off-field.
# THE SCANNER MOUNT. Single source of truth is fpms_lidar_ros.py:164-168;
# these mirror it so the occupancy grid folds bearings the SAME way the
# ROS LaserScan does. -1 = scanner degrees increase clockwise (mirrored
# relative to ROS). STILL UNVERIFIED -- run the wall test before trusting
# the map's left/right; the FRONT cone is symmetric and unaffected either way.
LIDAR_ZERO_OFFSET_DEG = _cfg_float("FPMS_LIDAR_ZERO_OFFSET_DEG", 0.0, -180.0, 180.0)
LIDAR_ROTATION_SIGN = _cfg_float("FPMS_LIDAR_ROTATION_SIGN", -1.0, -1.0, 1.0)

OCC_MAX_RANGE_MM = _cfg_float("FPMS_MISSION_OCC_MAX_RANGE_MM", 1800.0,
                              200.0, 6000.0)

# HOW CLOSE COUNTS AS "PASSED THROUGH" for an A* detour waypoint. Deliberately
# far looser than ARRIVE_TOL_MM: a waypoint is a hint about which side of an
# obstacle to pass, not a place to be. Floored at MIN_MOVE_MM because a
# tolerance this chassis cannot close would loop forever trying to nail a point
# that does not matter, and at one grid cell because that is the resolution the
# waypoint was chosen at in the first place.
VIA_TOL_MM = max(GRID_MM, MIN_MOVE_MM)

DIAG_COST = math.sqrt(2.0)

# FIXED NEIGHBOUR ORDER. This is not tidiness, it is half of the determinism
# guarantee: two routes of equal cost must resolve the same way every time, or
# the same obstacle yields a different path on every replan and the rover
# oscillates between two equally good detours instead of driving either.
NEIGHBOURS = ((1, 0), (0, 1), (-1, 0), (0, -1),
              (1, 1), (1, -1), (-1, 1), (-1, -1))


# ------------------------------------------------- WHAT A TURN ACTUALLY COSTS
# THE ONE NUMBER THAT MAKES THIS ROVER DIFFERENT FROM A TEXTBOOK GRID.
#
# Every A* on a grid minimises DISTANCE, because on paper a turn is free. On a
# skid-steer with a minimum pulse it is the most expensive motion there is, and
# the constants to prove it are already in this file:
#
#     a 90 deg turn = (pi/2) / TURN_RADPS      = 3.49 s of rotation
#                   + TURN_SETTLE_S            = 1.20 s of standing still
#                                              = 4.69 s
#
# THE SPEED THAT CONVERTS THAT TIME INTO MILLIMETRES IS NOT CRUISE_MPS, AND
# GETTING THIS WRONG COSTS A FACTOR OF TWO. This rover never cruises: it drives
# one MAX_LEG_MM leg, STOPS, and settles for STOP_SETTLE_S before the next one
# (that stop is the speed control on this firmware -- see the SPEEDS section).
# At the live 70 mm legs that is 0.39 s of driving for every 0.45 s of standing
# still, so the rover covers ground at 83 mm/s, not the 180 mm/s CRUISE_MPS
# claims. Pricing a turn against CRUISE_MPS values it at 844 mm; against the
# speed the rover actually makes good it is 391 mm. The second number is the
# real trade, because the question the planner is asking is "how much EXTRA
# PATH is this turn worth", and extra path is bought at the effective rate.
#
# So: a planner that saves 100 mm by adding one right-angle turn has made the
# mission ~290 mm worse, and it would do that every time unless told. It is also
# worse than the time alone says -- the +/-1-4 deg measured on every real turn
# is heading error that every later leg inherits and the retrace must give back.
# That part is NOT in this number; TURN_COST_WEIGHT above 1.0 is where an
# operator says how much they care about it.
#
# DERIVED, NEVER TYPED. Re-measure TURN_RADPS, change CRUISE_MPS, or shorten the
# legs, and all of this follows -- the same discipline that makes MIN_MOVE_MM a
# function of MIN_PULSE_S. A magic "turn penalty = 200" would silently become
# wrong the next time the chassis is re-calibrated.
LEG_EFFECTIVE_MM_S = MAX_LEG_MM / (MAX_LEG_MM / 1000.0 / CRUISE_MPS
                                   + STOP_SETTLE_S)
TURN_COST_MM_PER_RAD = LEG_EFFECTIVE_MM_S / TURN_RADPS
TURN_COST_MM_FIXED = TURN_SETTLE_S * LEG_EFFECTIVE_MM_S

# A dial rather than a constant, because the derivation above prices a turn in
# TIME and the real objection to a turn on this rover is ACCURACY. 1.0 is the
# honest time-equivalent; above 1.0 says "I care about heading error more than
# the clock", which on dead reckoning is usually true. 0.0 restores a pure
# shortest-distance planner for comparison, which is what the `astar` setting
# was before this existed.
TURN_COST_WEIGHT = _cfg_float("FPMS_MISSION_TURN_COST_W", 1.0, 0.0, 5.0)

# Turns below this are noise the follower would not even command
# (BEARING_TOL_DEG), so charging for them would price a rounding error.
TURN_COST_DEADBAND_DEG = BEARING_TOL_DEG


def turn_cost_mm(delta_rad):
    """What changing heading by `delta_rad` costs, in millimetres of driving.

    Millimetres because that is the unit the rest of the search is in, and
    mixing units inside a cost function is how a planner ends up minimising
    something nobody chose. Both terms are real: the rotation itself, and the
    fixed settle that happens once per turn however small the turn is. The fixed
    term is what stops the planner preferring five 18 degree turns to one 90.
    """
    d = abs(float(delta_rad))
    if not math.isfinite(d) or d < math.radians(TURN_COST_DEADBAND_DEG):
        return 0.0
    return TURN_COST_WEIGHT * (d * TURN_COST_MM_PER_RAD + TURN_COST_MM_FIXED)


# --------------------------------------------- KEEPING OFF THE INFLATED EDGE
# Blocked/free is a cliff, and A* is happy to drive along the very lip of it: a
# path that is legal by one millimetre is exactly as good as one down the middle
# of the corridor, so the tie-break picks whichever the heap pops first. On a
# rover whose position is dead reckoning from an ASSUMED origin, that is the
# worst possible place to be -- the inflation radius is the entire budget for
# pose error, and a path that spends all of it before the rover has moved has no
# budget left.
#
# This is Nav2's inflation layer idea, and only that idea: a cost that DECAYS
# with distance from the nearest obstacle, added to the length of the path so
# the search prefers open space when open space is nearly free. Nav2 uses
#     cost = (LETHAL-1) * exp(-scale * (d - inscribed))
# in its own 0-254 units; here it is expressed directly in millimetres of
# equivalent detour so it can be added to a distance without a conversion
# nobody can check.
#
# WHY IT MUST STAY SMALL, AND HOW SMALL IS CHECKABLE. This weight is a bribe to
# leave the wall, and a bribe big enough to buy a whole extra turn would make
# the planner take a longer, turnier route to avoid a squeeze it could safely
# drive -- which is worse than the hugging it was trying to fix.
#
# DIMENSIONLESS, and charged per millimetre travelled: 0.25 means "a metre
# driven hard against an obstacle costs what 1.25 m in the open costs". So the
# arithmetic that bounds it is one line: buying a single 90 degree turn
# (375 mm, see turn_cost_mm) would take 1.5 m of continuous hugging, and this
# arena is 1.2 m across. It CANNOT justify a detour here. It can only choose
# between routes that were already about equally good, which is exactly the job.
CLEARANCE_COST_W = _cfg_float("FPMS_MISSION_CLEARANCE_COST_W", 0.25, 0.0, 3.0)

# How fast the bribe decays with distance from the obstacle. Expressed as the
# distance over which it falls by 1/e, in millimetres, rather than as Nav2's
# reciprocal `cost_scaling_factor`, because "influence dies off over 250 mm" is
# checkable against an arena and "scaling factor 4.0" is not.
CLEARANCE_DECAY_MM = _cfg_float("FPMS_MISSION_CLEARANCE_DECAY_MM", 250.0,
                                10.0, 2000.0)


# ------------------------------------------------ THE ARENA WALL IS NOT A BOX
# THE BUG THIS FIXES, MEASURED 2026-08-04 ON THE LIVE FILE.
#
# The m2 corridor runs up x = 972 with the right wall at x = 1200: 228 mm of
# clearance for a 170 mm radius, so 58 mm of real margin. The rover can drive
# it. The planner could barely agree, and with a real wall in front of a real
# LiDAR it stopped agreeing altogether:
#
#     wall measured perfectly       -> corridor clear by 28 mm
#     wall measured 60 mm too near  -> corridor BLOCKED, A* detours around the
#                                      corridor it is supposed to drive
#
# 60 mm is nothing. It is LiDAR range noise plus a little dead-reckoning pose
# error, and it turned the one leg that needs no turn at all into a detour.
#
# THE CAUSE IS THREE PESSIMISMS STACKED ON THE SAME 228 mm, two of which are the
# same pessimism counted twice:
#
#   1. the wall's true surface is thrown away and replaced by its CELL CENTRE,
#      up to 25 mm further inside the arena than the wall really is;
#   2. inflation then adds HALF A CELL (25 mm) on top -- a fudge that exists to
#      cover exactly the error introduced in (1);
#   3. the driven line is itself tested by which cell it falls in, so the rover
#      at x = 972 is judged as if it were at the cell centre 975.
#
# LOWERING THE NUMBER WOULD BE THE WRONG FIX. 170 mm is the rover's half-width;
# it is not negotiable and cutting it buys margin by lying about the chassis.
# The fix is to stop throwing the measurement away:
#
#   * `OccupancyGrid` now keeps the CENTROID of the returns folded into each
#     cell, so a wall at 1200 is remembered at 1200 and not at 1175. That
#     deletes (1), and with it the reason for (2);
#   * clearance is measured as a real distance from that centroid, so (3) goes
#     too -- the line at x = 972 is judged at x = 972.
#
# and, separately, the arena boundary is known A PRIORI. A return that is
# consistent with being the wall does not need to be re-derived from a noisy
# range at all: `WALL_PAD_MM` already models that boundary exactly, and
# inflating the measurement as well double-counts a thing we already know.
#
# WHY ABSORBING WALL RETURNS IS SAFE, which is the only part that could bite:
# a return within WALL_BAND_MM of the boundary is folded into the wall layer
# instead of the obstacle layer. If it was really a small obstacle pushed up
# against the wall, the strip it occupies is narrower than WALL_BAND_MM -- and
# the rover is 2 * ROBOT_RADIUS_MM = 340 mm wide, so no route ever ran through
# that strip in the first place. Absorbing it removes nothing the rover could
# have driven. That argument is why the band is CLAMPED at ROBOT_RADIUS_MM
# below: any wider and it could start swallowing a gap the rover really fits
# through, and the argument stops holding.
WALL_BAND_MM = _cfg_float("FPMS_MISSION_WALL_BAND_MM", 80.0, 0.0,
                          ROBOT_RADIUS_MM)

# The measurement error that survives keeping the centroid: LiDAR range noise
# and the pose the scan was folded through. This REPLACES the half-cell fudge,
# and it is smaller than it because it is a sensor spec rather than a
# quantisation artefact. Kept explicit so that "how much do we not trust a
# return" is one number an operator can raise on a bad-looking field.
OCC_POINT_PAD_MM = _cfg_float("FPMS_MISSION_OCC_POINT_PAD_MM", 25.0, 0.0, 200.0)

# THE FALLBACK LADDER. Aborting the instant the search fails at full padding
# throws away the difference between "there is no way through" and "there is no
# way through AT FULL MARGIN". Those are different answers and the operator
# deserves the second one: a route that exists with the wall pad relaxed is
# still a route, and the alternative on offer is stopping the mission.
#
# Each rung is REPORTED, never silent. A path that only exists because the
# margin was cut is not the same answer as one that exists at full margin, and
# the note and telemetry both say which rung produced the line that was drawn.
#
# The obstacle radius is relaxed LAST and LEAST. The wall pad is a policy about
# a boundary that is known and static; the obstacle radius is the rover's actual
# half-width and cutting it is the only rung that can put the chassis into
# something. It is floored at RELAX_RADIUS_FLOOR so it can never go far.
PLAN_RELAX = CFG.get("FPMS_MISSION_PLAN_RELAX", "1") not in ("0", "false", "no")
RELAX_RADIUS_FRAC = _cfg_float("FPMS_MISSION_RELAX_RADIUS_FRAC", 0.85, 0.5, 1.0)

# HYSTERESIS. The occupancy grid flickers -- OCC_MIN_HITS and OCC_TTL_S are a
# threshold and a timeout, and cells cross both in both directions as the LiDAR
# breathes. Two detours round opposite sides of the same obstacle can differ by
# a millimetre of cost, and a planner that re-decides from scratch every replan
# will take the left one, then the right one, then the left one, spending a
# 375 mm turn each time it changes its mind and making no progress at all.
#
# So the committed path is STICKY: it is kept unless it has become unsafe, or
# unless the new plan is better by a margin big enough to be worth the turns it
# costs to switch. Expressed as a fraction of the committed path's cost.
# Default 0.15 means "15 % better or I am not turning round", which at a typical
# 1000 mm detour is 150 mm -- less than one turn, so a genuinely better route
# still wins, and noise never does.
PLAN_HYSTERESIS_FRAC = _cfg_float("FPMS_MISSION_PLAN_HYSTERESIS_FRAC", 0.15,
                                  0.0, 1.0)


class OccupancyGrid:
    """What the LiDAR has seen, in ARENA millimetres, on a fixed square grid.

    THREE THINGS IT DELIBERATELY DOES NOT DO. Each one is a trap this file
    already documents somewhere else, and each would be worse here than there:

      * A ZERO RANGE IS NOT AN OBSTACLE AT THE SENSOR. It is "no return", and
        the distinction matters more in a grid than in the cone guard: a zero
        written in would place a wall underneath the rover, and A* would then
        refuse to move at all. Zeros, non-finite bins and saturated bins are
        UNKNOWN and mark nothing -- the same three `front_clearance_mm` skips,
        for the same reason.
      * IT DOES NOT CLEAR CELLS BY RAY-CASTING. Sweeping every cell along a ray
        back to "free" would let one badly-posed scan erase a real obstacle, and
        the pose feeding this is dead reckoning from an ASSUMED origin. Cells
        are forgotten by TIME instead (OCC_TTL_S), so the cost of being wrong is
        a stale cell that expires by itself rather than a deleted one that never
        comes back.
      * IT DOES NOT BELIEVE ONE RETURN. OCC_MIN_HITS scans must agree before a
        cell can block a route.

    THE BEARING CONVENTION IS INHERITED, NOT INVENTED. Bin i is i * 360/n
    degrees CCW of the nose, which is exactly how `front_clearance_mm` already
    measures its cone. If the mount yaw or rotation sign is wrong
    (fpms_lidar_ros.py:164-168, still UNVERIFIED) then this grid is wrong by the
    same angle, in the same direction, as the guard that has been stopping the
    rover all along: one calibration to fix, one failure mode to reason about.

    Its own lock, because it is written from paho's network thread and read from
    the mission worker. `self.lock` on MissionNode is not used for it: holding
    that one for a 360-bin transform would delay an odometry callback or a stop.
    """

    # How many returns the per-cell centroid averages before it stops getting
    # more stubborn. See `mark`: past this it is a fixed-gain filter, so a
    # surface that really moved is followed within a few scans instead of being
    # held at its old place by a hundred stale samples.
    MEAN_CAP = 16

    def __init__(self, cell_mm=None, arena_mm=None, ttl_s=None,
                 min_hits=None, max_range_mm=None,
                 arena_w_mm=None, arena_h_mm=None):
        self.cell_mm = float(GRID_MM if cell_mm is None else cell_mm)
        # ================= PER AXIS. THE ARENA IS 1500 x 1200, NOT SQUARE ====
        # `ARENA_MM = max(W, H)` was used as ONE scalar for BOTH axes, and every
        # boundary test in this file and in CostMap inherited it. Three wrong
        # answers came out of that one substitution:
        #
        #   * the arena clip in `in_grid` accepted y up to 1500, so 300 mm of
        #     room floor beyond the real top edge could be folded in as arena
        #     obstacles;
        #   * `points()` scored the real top wall at y=1200 as edge = 300 mm,
        #     far outside WALL_BAND_MM, so the wall was classified OBSTACLE
        #     instead of WALL and was padded as an unknown surface;
        #   * the static layer modelled the top boundary at y = 1330 instead of
        #     y = 1030, which is a planner that will happily route the rover
        #     130 mm OUTSIDE the arena.
        #
        # `arena_mm` still works and still means "square", for the tests and
        # for any caller that has not been updated; it is not used internally.
        if arena_mm is not None and arena_w_mm is None and arena_h_mm is None:
            arena_w_mm = arena_h_mm = float(arena_mm)
        self.arena_w_mm = float(ARENA_W_MM if arena_w_mm is None else arena_w_mm)
        self.arena_h_mm = float(ARENA_H_MM if arena_h_mm is None else arena_h_mm)
        self.nx = max(1, int(math.ceil(self.arena_w_mm / self.cell_mm)))
        self.ny = max(1, int(math.ceil(self.arena_h_mm / self.cell_mm)))
        # DEPRECATED SQUARE ALIASES. Kept so an un-updated caller gets the
        # LARGER extent and therefore still sees every real cell, rather than
        # silently cropping the arena; nothing in this file reads them.
        self.n = max(self.nx, self.ny)
        self.arena_mm = max(self.arena_w_mm, self.arena_h_mm)
        self.ttl_s = float(OCC_TTL_S if ttl_s is None else ttl_s)
        self.min_hits = int(OCC_MIN_HITS if min_hits is None else min_hits)
        self.max_range_mm = float(OCC_MAX_RANGE_MM if max_range_mm is None
                                  else max_range_mm)
        # (ix, iy) -> [hits, last_seen_monotonic, mean_x_mm, mean_y_mm, n_mean]
        #
        # THE LAST THREE ARE THE WHOLE WALL-PAD FIX (see WALL_BAND_MM). A cell
        # index answers "which 50 mm square", and that used to be all this grid
        # remembered -- so a wall at x = 1200 came back as x = 1175 and the
        # planner had to add half a cell of padding to cover the error it had
        # just introduced. Keeping the running MEAN of the returns folded into
        # the cell costs two floats and remembers the wall where it is.
        #
        # A MEAN, NOT THE LAST POINT: one bad range should move the answer by a
        # fraction of its error, not by all of it. `n_mean` is capped in `mark`
        # so a surface that has been stared at for a minute can still follow a
        # real move rather than being anchored to where it used to be.
        self._cells = {}
        self._lock = threading.Lock()
        self.scans = 0
        self.last_scan_t = 0.0
        # (x_mm, y_mm, r_mm) or None -- golden's P5_TARGET_EXCLUDE_MM. Returns
        # inside this circle are the THING BEING DOCKED AGAINST and are never
        # folded in, because a grid that marks the goal cell occupied makes the
        # goal unreachable and the planner then refuses to route anywhere.
        # A plain tuple, assigned whole, so no lock is needed to read it.
        self.exclude = None

    def set_exclusion(self, x_mm, y_mm, r_mm=None):
        """Stop folding in whatever sits within r_mm of this arena point."""
        r = TARGET_EXCLUDE_MM if r_mm is None else float(r_mm)
        if r <= 0.0:
            self.exclude = None
            return
        self.exclude = (float(x_mm), float(y_mm), r)

    def clear_exclusion(self):
        self.exclude = None

    # -- geometry ---------------------------------------------------------
    def cell_of(self, x_mm, y_mm):
        return (int(math.floor(float(x_mm) / self.cell_mm)),
                int(math.floor(float(y_mm) / self.cell_mm)))

    def centre_of(self, ix, iy):
        return ((ix + 0.5) * self.cell_mm, (iy + 0.5) * self.cell_mm)

    def in_grid(self, ix, iy):
        # PER AXIS -- this is the arena clip, and a square one accepted returns
        # 300 mm beyond the real top edge as though they were arena obstacles.
        return 0 <= ix < self.nx and 0 <= iy < self.ny

    # -- writing ----------------------------------------------------------
    def mark(self, x_mm, y_mm, now=None):
        """Record ONE observed surface point. Returns its cell, or None."""
        if not (math.isfinite(x_mm) and math.isfinite(y_mm)):
            return None
        c = self.cell_of(x_mm, y_mm)
        if not self.in_grid(c[0], c[1]):
            return None
        now = time.monotonic() if now is None else now
        x_mm, y_mm = float(x_mm), float(y_mm)
        with self._lock:
            e = self._cells.get(c)
            if e is None or (now - e[1]) > self.ttl_s:
                # An expired cell is a NEW observation, not a continuation. If
                # the count carried across the gap, a cell touched once an hour
                # would eventually cross min_hits and block a route for ever.
                # The centroid restarts with it, for the same reason: a mean
                # that survived the gap would describe a surface nobody has
                # seen since.
                self._cells[c] = [1, now, x_mm, y_mm, 1]
            else:
                # Capped, so a cell stared at for a minute does not need a
                # minute of absence to fall back under the threshold.
                e[0] = min(e[0] + 1, self.min_hits + 8)
                e[1] = now
                # Running mean, with its own capped count so the centroid stays
                # able to follow a surface that really moved. Once k is pinned
                # this is a first-order filter with a fixed gain of 1/k rather
                # than an average that gets more stubborn for ever.
                k = min(e[4] + 1, self.MEAN_CAP)
                e[2] += (x_mm - e[2]) / k
                e[3] += (y_mm - e[3]) / k
                e[4] = k
        return c

    def integrate(self, ranges_m, pose, range_max_m=6.0, now=None):
        """Fold one scan into the arena frame. Returns how many bins landed.

        `pose` is the arena pose from `MissionNode.pose()` -- the existing
        accessor, which is `arena_from_odom` with the gyro heading. There is no
        second pose derivation here on purpose: a grid built on different
        geometry from the one the follower drives on would put obstacles
        somewhere the rover never goes.
        """
        if not ranges_m or pose is None:
            return 0
        px, py, ph = pose[0], pose[1], pose[2]
        if not (math.isfinite(px) and math.isfinite(py) and math.isfinite(ph)):
            return 0
        n = len(ranges_m)
        step = 360.0 / n
        sat = float(range_max_m) * 0.995
        now = time.monotonic() if now is None else now
        marked = 0
        ex = self.exclude          # read ONCE: it is replaced, never mutated
        for i, r in enumerate(ranges_m):
            try:
                rv = float(r)
            except Exception:
                continue
            if not math.isfinite(rv) or rv <= 0.0 or rv >= sat:
                continue          # UNKNOWN -- see the class docstring
            mm = rv * 1000.0
            if mm > self.max_range_mm:
                continue
            # THE CHASSIS IS NOT AN OBSTACLE. Golden's P5_ROBOT_FOOTPRINT_MM:
            # anything this close is the rover's own bodywork in the beam, and
            # marking it puts a permanent blob under the robot that the planner
            # then has to route around.
            if mm <= SELF_FILTER_MM:
                continue
            # Mount sign applied HERE so the grid and the ROS scan agree.
            b = math.radians(ph + LIDAR_ROTATION_SIGN * (i * step)
                             + LIDAR_ZERO_OFFSET_DEG)
            hx = px + mm * math.cos(b)
            hy = py + mm * math.sin(b)
            # ...AND NEITHER IS THE TARGET. See `set_exclusion`. Returns outside
            # the arena are already dropped by `mark` (`in_grid`), which is this
            # file's version of golden's arena clip.
            if ex is not None and math.hypot(hx - ex[0], hy - ex[1]) <= ex[2]:
                continue
            if self.mark(hx, hy, now):
                marked += 1
        with self._lock:
            self.scans += 1
            self.last_scan_t = now
        return marked

    # -- reading ----------------------------------------------------------
    def occupied(self, now=None):
        """Cells seen often enough, recently enough, to be believed.

        A SNAPSHOT, taken under the lock and returned as a plain set, so a
        search running on the worker thread cannot see the grid change under it
        half way through -- an A* whose obstacles move mid-search can return a
        path through a cell it already rejected.
        """
        now = time.monotonic() if now is None else now
        with self._lock:
            items = list(self._cells.items())
        return set(c for c, e in items
                   if e[0] >= self.min_hits and (now - e[1]) <= self.ttl_s)

    def points(self, now=None, wall_band_mm=None):
        """Believed surfaces as MEASURED POINTS, not as cell indices.

        [(x_mm, y_mm, is_wall), ...], one per believed cell, sorted -- sorted
        because everything downstream of here has to be deterministic and a
        dict's iteration order is not something to bet a replan on.

        `is_wall` is the asymmetric-padding decision and it is made HERE, once,
        rather than in the two places that would otherwise each need it: a
        centroid within `wall_band_mm` of the arena boundary is the arena wall,
        which `WALL_PAD_MM` already models from a number we know exactly, so
        re-deriving it from a noisy range would double-count a boundary that was
        never in doubt. The safety argument for absorbing them -- that the strip
        involved is narrower than the rover and so was never a route -- is set
        out in full at WALL_BAND_MM, along with why the band is clamped.

        The point is the CENTROID, so this is also where the old half-cell fudge
        stops being needed: callers measure a real distance to a real
        measurement, and pad it by OCC_POINT_PAD_MM for what the sensor is
        actually worth.
        """
        band = WALL_BAND_MM if wall_band_mm is None else float(wall_band_mm)
        now = time.monotonic() if now is None else now
        with self._lock:
            items = list(self._cells.items())
        out = []
        for c, e in sorted(items):
            if e[0] < self.min_hits or (now - e[1]) > self.ttl_s:
                continue
            x, y = e[2], e[3]
            # PER AXIS. Square, the real top wall at y = 1200 scored
            # edge = 300 mm -- way outside WALL_BAND_MM -- so it was classified
            # OBSTACLE and padded as an unknown surface instead of being
            # absorbed into the static layer that already models it exactly.
            edge = min(x, y, self.arena_w_mm - x, self.arena_h_mm - y)
            out.append((x, y, edge <= band))
        return out

    def forget_stale(self, now=None):
        """Drop expired cells. Housekeeping only: `occupied` already ignores
        them, so this changes no decision, it only bounds the dict."""
        now = time.monotonic() if now is None else now
        with self._lock:
            for c in [c for c, e in self._cells.items()
                      if (now - e[1]) > self.ttl_s]:
                del self._cells[c]

    def stats(self, now=None):
        now = time.monotonic() if now is None else now
        with self._lock:
            total = len(self._cells)
            last = self.last_scan_t
            scans = self.scans
        pts = self.points(now=now)
        walls = sum(1 for p in pts if p[2])
        return {"cells": len(pts), "cells_tracked": total,
                "scans": scans,
                # ADDITIVE. The split is the single most useful thing to see on
                # a field: "40 cells" is unreadable, "36 of them are the arena
                # wall and 4 are actually in the way" is the whole picture.
                "wall_cells": walls, "obstacle_cells": len(pts) - walls,
                "age_s": None if not last else round(now - last, 1)}


def inflate_blocked(occupied, n, cell_mm, radius_mm=None, wall_pad_mm=None,
                    arena_mm=None, free=(), n_h=None,
                    arena_w_mm=None, arena_h_mm=None):
    """Cells the rover's CENTRE may not enter. Pure; no clock, no state.

    Two sources, one answer:

      * every observed cell, grown by the robot radius, because A* plans for a
        point and this rover is 340 mm across. Without this the path clips
        corners the chassis physically cannot;
      * the arena boundary, grown by `wall_pad_mm`. Leaving the field is not an
        escape route, and `in_arena` already refuses targets out there.

    THE HALF-CELL MATTERS. Distance is measured centre-to-centre against
    `radius + cell/2`, because a return anywhere in a cell could be anywhere in
    that cell; rounding the other way lets a path graze a surface that is really
    25 mm nearer than its cell centre claims.

    `free` is the escape hatch that keeps this usable on a real floor: the cell
    the rover is standing in is ALWAYS passable, whatever the grid believes. A
    rover parked inside the wall pad, or with one scan artefact under itself,
    would otherwise be unable to plan any route at all -- including the route
    out of the trouble it is in.
    """
    radius_mm = ROBOT_RADIUS_MM if radius_mm is None else float(radius_mm)
    wall_pad_mm = WALL_PAD_MM if wall_pad_mm is None else float(wall_pad_mm)
    # PER AXIS -- see OccupancyGrid.__init__. Square, the static top boundary
    # was modelled 300 mm too high and this function would hand the search
    # cells that are outside the real arena.
    if arena_mm is not None and arena_w_mm is None and arena_h_mm is None:
        arena_w_mm = arena_h_mm = float(arena_mm)
    arena_w_mm = float(ARENA_W_MM if arena_w_mm is None else arena_w_mm)
    arena_h_mm = float(ARENA_H_MM if arena_h_mm is None else arena_h_mm)
    n_h = int(n if n_h is None else n_h)
    reach = radius_mm + cell_mm / 2.0
    span = int(math.ceil(reach / cell_mm))
    blocked = set()
    for (ox, oy) in occupied:
        for dx in range(-span, span + 1):
            for dy in range(-span, span + 1):
                ix, iy = ox + dx, oy + dy
                if not (0 <= ix < n and 0 <= iy < n_h):
                    continue
                if math.hypot(dx * cell_mm, dy * cell_mm) <= reach:
                    blocked.add((ix, iy))
    if wall_pad_mm > 0.0:
        for ix in range(n):
            cx = (ix + 0.5) * cell_mm
            for iy in range(n_h):
                cy = (iy + 0.5) * cell_mm
                if (cx < wall_pad_mm or cy < wall_pad_mm
                        or cx > arena_w_mm - wall_pad_mm
                        or cy > arena_h_mm - wall_pad_mm):
                    blocked.add((ix, iy))
    for c in free:
        blocked.discard(tuple(c))
    return blocked


class CostMap:
    """The three layers the rover actually cares about, built once per replan.

    This is Nav2's LAYERED COSTMAP idea and nothing else from Nav2: a static
    layer (the arena boundary, known exactly), an obstacle layer (what the
    LiDAR believes), and an inflation layer (a soft cost that decays with
    distance so paths prefer the middle of free space). Borrowing the idea is
    worth it; borrowing the stack is not, for a 24 x 24 grid on a rover whose
    only sensor is a 360-bin scan.

    WHAT IS DIFFERENT FROM `inflate_blocked`, AND WHY IT HAD TO BE.
    `inflate_blocked` answers in CELLS: it grows observed cells by the robot
    radius and hands back a set. That is fine for a search, and it is still what
    the search uses -- but it is NOT fine for deciding whether the rover may
    drive a particular line, because a cell index is a 50 mm square and the
    rover is at a point. Measured on this arena, the round trip
    (wall -> cell centre -> inflate by radius + half a cell -> test the path by
    ITS cell) cost 30 mm of the m2 corridor's 58 mm of real margin and turned a
    60 mm measurement error into a total refusal. See WALL_BAND_MM.

    So safety here is CONTINUOUS: `clear_mm` measures a real distance from a
    real point to the nearest thing that is really in the way. The grid survives
    only as an index for finding candidate points quickly, which is all a grid
    was ever good for.

    Costs are in MILLIMETRES OF EQUIVALENT DRIVING throughout -- the same unit
    as `turn_cost_mm` and as the path itself. A search that adds up millimetres,
    degrees and dimensionless 0-254 costmap units is minimising something no
    human chose; keeping one unit is the only way the weights stay arguable.
    """

    def __init__(self, points, n, cell_mm, arena_mm=None, radius_mm=None,
                 wall_pad_mm=None, point_pad_mm=None, free=(),
                 absorb_walls=True, decay_mm=None, n_h=None,
                 arena_w_mm=None, arena_h_mm=None, goal=None,
                 goal_exempt_mm=None):
        self.n = int(n)
        self.cell_mm = float(cell_mm)
        # PER AXIS -- see OccupancyGrid.__init__ for the three wrong answers a
        # single square extent produced. `n` is the WIDTH in cells; `n_h` the
        # height, defaulting to a square so an un-updated caller behaves as it
        # always did.
        if arena_mm is not None and arena_w_mm is None and arena_h_mm is None:
            arena_w_mm = arena_h_mm = float(arena_mm)
        self.arena_w_mm = float(ARENA_W_MM if arena_w_mm is None else arena_w_mm)
        self.arena_h_mm = float(ARENA_H_MM if arena_h_mm is None else arena_h_mm)
        self.nx = int(n)
        self.ny = int(self.n if n_h is None else n_h)
        self.arena_mm = max(self.arena_w_mm, self.arena_h_mm)   # deprecated
        # THE GOAL IS EXEMPT FROM THE WALL PAD, NOT FROM THE OBSTACLES. See
        # GOAL_WALL_EXEMPT_MM: both zones sit inside the wall pad by 35 mm, so
        # without this every route to a zone is refused as "target inside an
        # obstacle" -- and it is refused on the X axis TODAY, before the arena
        # was even made rectangular.
        if goal is None:
            self.goal = None
        else:
            gr = (GOAL_WALL_EXEMPT_MM if goal_exempt_mm is None
                  else float(goal_exempt_mm))
            self.goal = (float(goal[0]), float(goal[1]), float(gr))
        self.radius_mm = ROBOT_RADIUS_MM if radius_mm is None else float(radius_mm)
        self.wall_pad_mm = WALL_PAD_MM if wall_pad_mm is None else float(wall_pad_mm)
        self.point_pad_mm = (OCC_POINT_PAD_MM if point_pad_mm is None
                             else float(point_pad_mm))
        self.decay_mm = (CLEARANCE_DECAY_MM if decay_mm is None
                         else float(decay_mm))
        # HOW FAR THE CENTRE MUST STAY FROM A MEASURED SURFACE. Radius because
        # the rover has width; point pad because a range has error. NOT plus
        # half a cell -- that term existed to cover the cell-centre
        # approximation this class does not make.
        self.reach = self.radius_mm + self.point_pad_mm
        self.free = set(tuple(c) for c in free)

        # The obstacle layer. Wall returns are dropped into the static layer
        # instead (WALL_BAND_MM sets out why that is safe), unless the caller
        # asks otherwise -- `absorb_walls=False` is what the tests use to prove
        # the old behaviour is still reachable.
        self.walls_absorbed = 0
        obs = []
        for p in points:
            x, y, is_wall = float(p[0]), float(p[1]), bool(p[2])
            if is_wall and absorb_walls:
                self.walls_absorbed += 1
                continue
            obs.append((x, y))
        self.obstacles = obs

        # SPATIAL INDEX, not a second copy of the map. Each cell keeps the
        # obstacle points that could possibly make a query inside it unsafe, so
        # `clear_mm` looks at a handful of points instead of all of them. The
        # stamp radius is `reach` plus one cell diagonal, because a query may sit
        # anywhere in the cell rather than at its centre -- getting that wrong
        # would make the index MISS a hazard, which is the one error direction
        # that is not allowed here.
        span = int(math.ceil((self.reach + self.cell_mm * DIAG_COST)
                             / self.cell_mm))
        self._near = {}
        for (ox, oy) in obs:
            cx0, cy0 = int(ox // self.cell_mm), int(oy // self.cell_mm)
            for dx in range(-span, span + 1):
                for dy in range(-span, span + 1):
                    ix, iy = cx0 + dx, cy0 + dy
                    if 0 <= ix < self.nx and 0 <= iy < self.ny:
                        self._near.setdefault((ix, iy), []).append((ox, oy))

        # The cell view, for the search and for `astar_cells`. A cell is blocked
        # when its CENTRE is unsafe. This is deliberately the coarse test: it is
        # what the search expands over, and every candidate it produces is then
        # re-checked continuously by `segment_ok` before it becomes a route.
        self.blocked = set()
        for ix in range(self.nx):
            for iy in range(self.ny):
                if (ix, iy) in self.free:
                    continue
                c = ((ix + 0.5) * self.cell_mm, (iy + 0.5) * self.cell_mm)
                if self.clear_mm(c[0], c[1]) < 0.0:
                    self.blocked.add((ix, iy))
        self._dist = self._distance_field()
        self._prox = dict((c, math.exp(-d / self.decay_mm))
                          for c, d in self._dist.items())

    # -- the safety question, asked continuously ---------------------------
    def clear_mm(self, x, y):
        """Margin in mm at an arena point: >= 0 means the centre may be here.

        Negative is how far INSIDE the forbidden region the point is, which is
        more useful than a bool when relaxing pads down a ladder.
        """
        if (int(x // self.cell_mm), int(y // self.cell_mm)) in self.free:
            # The cell the rover is standing in is always passable, whatever the
            # map believes. Same escape hatch, and the same reason, as
            # `inflate_blocked`'s `free`: a rover that has parked inside the pad
            # must still be able to plan the route out of it.
            return float(self.reach)
        # Static layer: the arena boundary, from numbers that are KNOWN and
        # not measured, so no padding for sensor error is owed on it. PER AXIS:
        # square, this modelled the top boundary at y = 1330 in a 1200 mm
        # arena, and a planner that believes that will route the rover 130 mm
        # outside the field.
        wp = self.wall_pad_mm
        if self.goal is not None:
            # WITHIN THE GOAL EXEMPTION THE WALL PAD IS DROPPED, and ONLY the
            # wall pad -- the arena bounds below still hold, so the centre may
            # approach a wall but can never leave the field, and the obstacle
            # layer further down is untouched. See GOAL_WALL_EXEMPT_MM.
            if math.hypot(x - self.goal[0], y - self.goal[1]) <= self.goal[2]:
                wp = 0.0
        m = min(x - wp, y - wp,
                (self.arena_w_mm - wp) - x,
                (self.arena_h_mm - wp) - y)
        # Obstacle layer: the true distance to the nearest believed surface.
        for (ox, oy) in self._near.get(
                (int(x // self.cell_mm), int(y // self.cell_mm)), ()):
            m = min(m, math.hypot(x - ox, y - oy) - self.reach)
            if m < 0.0:
                break
        return m

    def safe(self, x, y):
        return self.clear_mm(x, y) >= 0.0

    def segment_ok(self, x0, y0, x1, y1, step_mm=None):
        """Can the rover drive straight from one arena point to another?

        SAMPLED IN CONTINUOUS SPACE at half a cell, which cannot step over an
        obstacle whose forbidden disc is `reach` (>= 170 mm) across. This is the
        ONE predicate used for line-of-sight inside Theta*, for the "is the
        straight line already clear" short-circuit, and for the final check on
        the route that is published -- so the search, the shortcut and the
        published plan can never disagree about what "clear" means.
        """
        step = float(step_mm) if step_mm else self.cell_mm * 0.5
        d = math.hypot(x1 - x0, y1 - y0)
        k = max(1, int(math.ceil(d / step)))
        for i in range(k + 1):
            t = float(i) / k
            if not self.safe(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t):
                return False
        return True

    # -- the soft layer ----------------------------------------------------
    def _distance_field(self):
        """Per-cell distance to the nearest hazard, by two-pass chamfer.

        APPROXIMATE ON PURPOSE, and cell-resolution on purpose. It feeds only
        the soft preference for open space, where being 20 mm out changes a
        tie-break and nothing else; the SAFETY answer never comes from here, it
        comes from `clear_mm`. Chamfer is used rather than an exact transform
        because it is O(cells) whatever the influence radius, and the influence
        radius here (3 * decay, ~750 mm) is most of the arena.
        """
        nx, ny, cell = self.nx, self.ny, self.cell_mm
        INF = float(max(self.arena_w_mm, self.arena_h_mm) * 2.0)
        d = {}
        for ix in range(nx):
            for iy in range(ny):
                c = ((ix + 0.5) * cell, (iy + 0.5) * cell)
                m = self.clear_mm(c[0], c[1])
                d[(ix, iy)] = 0.0 if m <= 0.0 else min(m, INF)
        fwd = ((-1, 0, cell), (0, -1, cell),
               (-1, -1, cell * DIAG_COST), (1, -1, cell * DIAG_COST))
        bwd = ((1, 0, cell), (0, 1, cell),
               (1, 1, cell * DIAG_COST), (-1, 1, cell * DIAG_COST))
        for ix in range(nx):
            for iy in range(ny):
                for dx, dy, w in fwd:
                    o = d.get((ix + dx, iy + dy))
                    if o is not None and o + w < d[(ix, iy)]:
                        d[(ix, iy)] = o + w
        for ix in range(nx - 1, -1, -1):
            for iy in range(ny - 1, -1, -1):
                for dx, dy, w in bwd:
                    o = d.get((ix + dx, iy + dy))
                    if o is not None and o + w < d[(ix, iy)]:
                        d[(ix, iy)] = o + w
        return d

    def proximity(self, x, y):
        """How squeezed this point is: 1.0 against a surface, ->0 in the open.

        Nav2's inflation curve, kept dimensionless: exp(-clearance / decay), so
        it falls by 1/e every CLEARANCE_DECAY_MM. Dimensionless because the
        weight that turns it into a cost lives in ONE place
        (CLEARANCE_COST_W), and a curve that carried its own units would let
        the two drift apart.
        """
        # Table lookup, not a call to exp(). The curve depends only on the cell,
        # and `segment_cost_mm` asks for it once per sample per candidate edge --
        # tens of thousands of times per search. Computing it once per cell in
        # `_distance_field` and reading it here is the difference between the
        # transcendental being free and it being most of the planner.
        return self._prox.get((int(x // self.cell_mm), int(y // self.cell_mm)),
                              0.0)

    def segment_cost_mm(self, x0, y0, x1, y1):
        """Length of a straight run, plus what driving it that close costs.

        cost = d * (1 + w * mean_proximity). Per millimetre travelled, so a long
        run through open space is not penalised for being long and a long run
        through a squeeze is penalised in proportion to how much of it is
        squeezed.

        The proximity term is AVERAGED over the run rather than sampled at one
        end, because a leg that passes an obstacle half way along is exactly as
        squeezed as one that starts beside it -- and a planner that only looked
        at its endpoints would happily thread the gap in the middle for free,
        which is precisely the behaviour this exists to stop.
        """
        d = math.hypot(x1 - x0, y1 - y0)
        if d <= 0.0 or CLEARANCE_COST_W <= 0.0:
            return d
        k = max(1, int(math.ceil(d / self.cell_mm)))
        acc = 0.0
        for i in range(k + 1):
            t = float(i) / k
            acc += self.proximity(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t)
        return d * (1.0 + CLEARANCE_COST_W * acc / (k + 1))

    # -- geometry helpers --------------------------------------------------
    def cell_of(self, x, y):
        return (int(x // self.cell_mm), int(y // self.cell_mm))

    def centre_of(self, ix, iy):
        return ((ix + 0.5) * self.cell_mm, (iy + 0.5) * self.cell_mm)

    def in_grid(self, ix, iy):
        return 0 <= ix < self.nx and 0 <= iy < self.ny


def astar_cells(blocked, n, start, goal, n_h=None):
    """8-connected A* over an n x n grid. [cell, ...] or None. PURE.

    Deterministic by construction, in two places that both matter:

      * `NEIGHBOURS` is a fixed tuple, so equal-cost successors are always
        generated in the same order;
      * the heap key is (f, h, ix, iy) -- the tie-break depends only on WHICH
        cell, never on when it was pushed. A counter or an insertion order would
        make the answer depend on the search's own history, and the same arena
        would plan differently on the second replan than on the first.

    The heuristic is OCTILE distance: the exact cost of an unobstructed
    8-connected walk. Admissible and consistent, so the first time the goal is
    popped it is optimal and no closed cell is ever re-opened. Euclidean would
    also be admissible but is loose here and expands more; Manhattan is NOT
    admissible with sqrt(2) diagonals and would return short-looking paths that
    are not the shortest.
    """
    start = (int(start[0]), int(start[1]))
    goal = (int(goal[0]), int(goal[1]))
    # PER AXIS. `n` is the WIDTH in cells and `n_h` the height; it defaults to a
    # square so the pure-function tests keep working unchanged.
    n_h = int(n if n_h is None else n_h)
    if not (0 <= start[0] < n and 0 <= start[1] < n_h):
        return None
    if not (0 <= goal[0] < n and 0 <= goal[1] < n_h):
        return None
    if start == goal:
        return [start]
    # A blocked GOAL is answered here rather than by an exhaustive search that
    # can only fail: "the target is inside an obstacle (or its inflation)" is a
    # real answer, and the caller turns it into the abort it always had.
    if goal in blocked:
        return None

    def h(c):
        dx = abs(c[0] - goal[0])
        dy = abs(c[1] - goal[1])
        return (dx + dy) + (DIAG_COST - 2.0) * min(dx, dy)

    h0 = h(start)
    open_heap = [(h0, h0, start[0], start[1])]
    came = {}
    g = {start: 0.0}
    closed = set()
    while open_heap:
        _f, _h, cx, cy = heapq.heappop(open_heap)
        cur = (cx, cy)
        if cur in closed:
            continue
        closed.add(cur)
        if cur == goal:
            path = [cur]
            while cur in came:
                cur = came[cur]
                path.append(cur)
            path.reverse()
            return path
        for dx, dy in NEIGHBOURS:
            nx, ny = cx + dx, cy + dy
            if not (0 <= nx < n and 0 <= ny < n_h):
                continue
            nb = (nx, ny)
            if nb in blocked or nb in closed:
                continue
            if dx and dy:
                # NO CORNER CUTTING. Slipping diagonally between two blocked
                # cells costs nothing on a grid and is impossible for a rover
                # with width; both orthogonal neighbours must be open.
                if (cx + dx, cy) in blocked or (cx, cy + dy) in blocked:
                    continue
                step = DIAG_COST
            else:
                step = 1.0
            ng = g[cur] + step
            if ng < g.get(nb, float("inf")) - 1e-9:
                g[nb] = ng
                came[nb] = cur
                hb = h(nb)
                heapq.heappush(open_heap, (ng + hb, hb, nx, ny))
    return None


def path_cost_mm(pts, heading_deg, cmap=None):
    """WHAT A WHOLE ROUTE COSTS THIS ROVER. One scorer, used everywhere.

    `pts` is [(x, y), ...] starting at the CURRENT POSE and ending at the
    target. `heading_deg` is the heading the rover is facing right now, which is
    part of the cost and not a detail: the first turn is as real as any other,
    and a planner that ignored it would happily propose a route that starts by
    spinning 170 degrees to save 20 mm.

    Three terms, all in millimetres:
      * distance,
      * a turn charged at every vertex INCLUDING the first (`turn_cost_mm`),
      * the proximity bribe, if a costmap was supplied.

    This is the function the search minimises and the function hysteresis
    compares two candidate routes with. Deliberately the same one: a planner
    that searched on one cost and then chose between answers on another would
    reject its own best path, and the bug would look like flapping.
    """
    if not pts:
        return 0.0
    total = 0.0
    hdg = math.radians(float(heading_deg))
    px, py = pts[0]
    for (qx, qy) in pts[1:]:
        d = math.hypot(qx - px, qy - py)
        if d <= 1e-9:
            continue
        b = math.atan2(qy - py, qx - px)
        total += turn_cost_mm(wrap_pi(b - hdg))
        total += (cmap.segment_cost_mm(px, py, qx, qy) if cmap is not None
                  else d)
        hdg = b
        px, py = qx, qy
    return total


def theta_star(cmap, start_xy, goal_xy, heading_deg):
    """ANY-ANGLE search. [(x_mm, y_mm), ...] from start to goal, or None.

    WHY ANY-ANGLE, ON THIS ROVER, IS NOT A LUXURY
    ---------------------------------------------
    An 8-connected A* can only ever leave a cell in one of eight directions, so
    a route that really wants to run at 20 degrees comes back as a staircase of
    45 degree steps. The old planner then string-pulled that staircase straight
    again -- which works, but it is repairing damage the search did not have to
    do, and it can only remove turns the search already committed to, never
    choose a better angle in the first place. On a chassis where one right-angle
    turn costs 375 mm of driving (`turn_cost_mm`), that difference is the whole
    ball game.

    Theta* (Daniel, Nash, Koenig & Felner 2010) is A* with one extra question at
    every relaxation: can the successor see this node's PARENT directly? If it
    can, hang it off the parent instead and skip the intermediate vertex
    entirely. The result is a polyline whose vertices are only where the route
    genuinely has to bend, at whatever angle it likes.

    WHAT THIS IMPLEMENTATION ADDS TO THE PAPER, and why each one is needed here:

      * TURN COST. The paper minimises length. This minimises `path_cost_mm`,
        which prices the heading change at each vertex -- so the search prefers
        a slightly longer route with one bend to a shorter one with three. That
        is the correct trade for this chassis and it is the opposite of what
        plain Theta* would choose.
      * THE START HEADING IS A REAL STATE. `heading_deg` seeds the turn cost, so
        the route the rover is already pointing at is genuinely cheaper. This is
        why a clear m2 leg stays turn-free: it is not a special case, it falls
        out of the cost.
      * LINE OF SIGHT IS CONTINUOUS, not a Bresenham walk over cells. The paper
        rasterises because its obstacles are cells; here the obstacles are
        measured points with a real radius, so `CostMap.segment_ok` samples the
        actual line the rover would drive. That also disposes of the paper's
        awkward corner case about whether sight passes between two diagonally
        touching blocked cells -- there are no blocked cells in the test, only
        distances, and a gap either admits a 170 mm radius or it does not.

    THE HEURISTIC IS EUCLIDEAN, AND THAT IS NOT A STYLE CHOICE. `astar_cells`
    above uses OCTILE distance and is right to: octile is the exact cost of an
    unobstructed 8-connected walk. It is INADMISSIBLE here. Once a path may run
    at any angle, the true remaining cost is the straight line, and octile
    OVERESTIMATES it by up to ~8 %, which would let this search settle for a
    route it has already been told is worse than one it never looked at.
    Straight-line distance is the tightest admissible heuristic for any-angle
    search, and every added term (turns, proximity) is non-negative, so it stays
    a lower bound however the cost model is tuned.

    HONEST ABOUT OPTIMALITY. Basic Theta* is not guaranteed optimal even on
    length alone (re-parenting to a visible grandparent can miss a better
    ancestor further back), and the turn term makes the cost history-dependent
    on top of that, so a closed node is not provably final. Both are accepted:
    this is a 24 x 24 grid where the answer is re-derived at every leg boundary,
    and a near-optimal route now beats an optimal one that needed a state space
    eight times larger to prove it. The heuristic stays ADMISSIBLE regardless --
    straight-line distance, which turn and proximity costs can only add to --
    so the search is still directed and still terminates.

    Determinism is inherited unchanged: fixed neighbour order, and a heap key of
    (f, h, ix, iy) that depends only on WHICH cell, never on when it was pushed.
    """
    n, cell = cmap.n, cmap.cell_mm
    s_cell = cmap.cell_of(*start_xy)
    g_cell = cmap.cell_of(*goal_xy)
    if not (cmap.in_grid(*s_cell) and cmap.in_grid(*g_cell)):
        return None
    if not cmap.safe(*goal_xy):
        # A blocked GOAL is answered here rather than by an exhaustive search
        # that can only fail. "the target is inside an obstacle (or its
        # inflation)" is a real answer and the caller turns it into the abort it
        # always had.
        return None
    if cmap.segment_ok(start_xy[0], start_xy[1], goal_xy[0], goal_xy[1]):
        return [tuple(start_xy), tuple(goal_xy)]
    if s_cell == g_cell:
        return None

    def pos(c):
        # The ENDPOINTS ARE THE TRUE POSE AND THE TRUE TARGET, never cell
        # centres -- the same rule `simplify_cells` states: the grid is a search
        # space, not a coordinate system. Docking on a cell centre would leave
        # the rover up to 35 mm from the zone it was asked for, and that error
        # would read as odometry drift in every log.
        if c == s_cell:
            return (float(start_xy[0]), float(start_xy[1]))
        if c == g_cell:
            return (float(goal_xy[0]), float(goal_xy[1]))
        return ((c[0] + 0.5) * cell, (c[1] + 0.5) * cell)

    gx, gy = pos(g_cell)

    def h(c):
        px, py = pos(c)
        return math.hypot(gx - px, gy - py)

    # MEMOISED, BECAUSE THE SAME QUESTION IS ASKED THOUSANDS OF TIMES. Both
    # answers depend only on the PAIR OF CELLS (`pos` is a pure function of the
    # cell), and Theta* re-asks the same pair every time a node is relaxed from
    # a different direction. Measured on the m2 detour: 69 ms without this.
    # Symmetric key, since a line and its reverse are the same line -- which
    # roughly halves the table and is safe because both predicates sample the
    # same points either way round.
    _los, _cost = {}, {}

    def los(a, b):
        k = (a, b) if a <= b else (b, a)
        v = _los.get(k)
        if v is None:
            ax, ay = pos(a)
            bx, by = pos(b)
            v = _los[k] = cmap.segment_ok(ax, ay, bx, by)
        return v

    def seg_cost(a, b):
        k = (a, b) if a <= b else (b, a)
        v = _cost.get(k)
        if v is None:
            ax, ay = pos(a)
            bx, by = pos(b)
            v = _cost[k] = cmap.segment_cost_mm(ax, ay, bx, by)
        return v

    parent = {s_cell: None}
    g = {s_cell: 0.0}
    # Heading ARRIVING at a node, which is what the turn at that node is
    # measured against. The start's is the rover's real heading.
    hdg = {s_cell: math.radians(float(heading_deg))}
    closed = set()
    h0 = h(s_cell)
    heap = [(h0, h0, s_cell[0], s_cell[1])]

    def step_cost(frm, to):
        """Cost of going frm -> to, including the turn that entry demands."""
        ax, ay = pos(frm)
        bx, by = pos(to)
        d = math.hypot(bx - ax, by - ay)
        if d <= 1e-9:
            return 0.0, hdg[frm]
        b = math.atan2(by - ay, bx - ax)
        return seg_cost(frm, to) + turn_cost_mm(wrap_pi(b - hdg[frm])), b

    while heap:
        _f, _h, cx, cy = heapq.heappop(heap)
        cur = (cx, cy)
        if cur in closed:
            continue
        closed.add(cur)
        if cur == g_cell:
            out = []
            c = cur
            while c is not None:
                out.append(pos(c))
                c = parent[c]
            out.reverse()
            return out
        for dx, dy in NEIGHBOURS:
            nb = (cx + dx, cy + dy)
            if not cmap.in_grid(*nb) or nb in closed:
                continue
            if nb in cmap.blocked and nb != g_cell:
                continue
            # BOTH PATHS ARE COSTED, AND THE CHEAPER WINS. This is the one place
            # this implementation must NOT follow the published algorithm.
            #
            # Basic Theta* takes the parent shortcut (Path 2) unconditionally
            # whenever line of sight allows it, and it is entitled to: under
            # uniform cost the triangle inequality guarantees the shortcut is
            # never longer. THAT GUARANTEE IS GONE HERE. The cost this searches
            # on is not length -- it is length plus a turn charge plus a
            # proximity charge -- and a straight shortcut past an obstacle can
            # genuinely cost more than going via the bend, because it spends the
            # whole run hugging the thing. Taking Path 2 on sight alone would
            # let the search cut straight through the inflation gradient it was
            # given precisely to avoid, which is the documented failure mode of
            # combining any-angle search with a graded costmap.
            #
            # So both are evaluated and the cheaper is kept. Path 2 still wins
            # almost always, which is what makes this Theta* and not A*.
            gp = parent.get(cur)
            cands = []
            bx, by = pos(nb)
            if los(cur, nb):
                # PATH 1 -- the ordinary A* relaxation through this node.
                c1, b1 = step_cost(cur, nb)
                cands.append((g[cur] + c1, cur, b1))
            if gp is not None and los(gp, nb):
                # PATH 2 -- the Theta* shortcut. If the successor can see this
                # node's PARENT, the intermediate vertex need not be a bend the
                # rover makes at all, so charge from the parent and skip it.
                px, py = pos(gp)
                if math.hypot(bx - px, by - py) > 1e-9:
                    b2 = math.atan2(by - py, bx - px)
                    cands.append((g[gp] + seg_cost(gp, nb)
                                  + turn_cost_mm(wrap_pi(b2 - hdg[gp])),
                                  gp, b2))
            if not cands:
                continue
            best = min(cands, key=lambda t: t[0])
            if best[0] < g.get(nb, float("inf")) - 1e-9:
                g[nb] = best[0]
                parent[nb] = best[1]
                hdg[nb] = best[2]
                hb = h(nb)
                heapq.heappush(heap, (best[0] + hb, hb, nb[0], nb[1]))
    return None


def prune_via(route, cmap):
    """Drop waypoints this chassis cannot actually act on.

    A SEARCH ANSWERS IN GEOMETRY; A ROVER ANSWERS IN MOTIONS IT CAN PERFORM.
    Every other floor in this file comes from that gap -- MIN_MOVE_MM,
    MIN_TURN_DEG, MIN_LEG_MM -- and a planner is not exempt from it. Three kinds
    of vertex are geometrically real and physically fictional:

      * A BEND SMALLER THAN THE SMALLEST TURN THIS CHASSIS CAN MAKE. This is the
        one that actually bit, and the failure is silent, so it is worth the
        detail. `plan_route` only emits a correction turn once the bearing error
        reaches BEARING_TOL_DEG -- and BEARING_TOL_DEG is FLOORED AT
        MIN_TURN_DEG (9.0 deg here: TURN_RADPS 0.45 for a MIN_PULSE_S of 0.35)
        precisely because anything smaller cannot be commanded at all. So a
        waypoint whose bend is under that produces NO TURN, and the rover then
        drives the following leg along the OLD heading. Measured on the m2
        detour: an 8.1 deg bend was silently dropped by the follower, the final
        66 mm hop ran off-axis, and the drawn plan ended 9.4 mm from the zone
        centre -- an error that looks exactly like odometry drift in the log.
      * ONE CLOSER TO THE TARGET THAN THE FOLLOWER'S OWN RETIREMENT TOLERANCE
        (VIA_TOL_MM), which `_drive_to` discards on proximity anyway.
      * ONE CLOSER TO ITS PREDECESSOR THAN THE SHORTEST MOTION THE FIRMWARE WILL
        ACT ON (MIN_MOVE_MM), which `split_legs` refuses to emit.

    EVERY REMOVAL IS GUARDED. Dropping a vertex means driving the straight line
    that replaces it, and that line was never checked by the search -- so it is
    checked here, with the same `segment_ok` as everything else, and the vertex
    stays if the shortcut is not clear. Pruning must never be the thing that
    puts the chassis into an obstacle.
    """
    if len(route) <= 2:
        return list(route)
    out = [route[0]]
    for i in range(1, len(route) - 1):
        p, v, nxt = out[-1], route[i], route[i + 1]
        bend = abs(math.degrees(wrap_pi(
            math.atan2(nxt[1] - v[1], nxt[0] - v[0])
            - math.atan2(v[1] - p[1], v[0] - p[0]))))
        drop = (bend < BEARING_TOL_DEG
                or math.hypot(v[0] - route[-1][0],
                              v[1] - route[-1][1]) <= VIA_TOL_MM
                or math.hypot(v[0] - p[0], v[1] - p[1]) < MIN_MOVE_MM)
        if drop and cmap.segment_ok(p[0], p[1], nxt[0], nxt[1]):
            continue
        out.append(v)
    out.append(route[-1])
    return out


def shortcut_points(pts, cmap, heading_deg):
    """One more greedy pass: drop any vertex the route does not need.

    Basic Theta* only ever compares a node against its immediate parent, so it
    can leave a bend in that a longer look-back would have removed. This is the
    same string-pull the grid planner already used, kept for exactly that
    residue -- and it now has to JUSTIFY each removal against `path_cost_mm`
    rather than just against length, because on this chassis a shortcut that
    removes a bend but adds an awkward angle can genuinely be worse.
    """
    if len(pts) <= 2:
        return list(pts)
    out = [pts[0]]
    i = 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1:
            if cmap.segment_ok(pts[i][0], pts[i][1], pts[j][0], pts[j][1]):
                cand = out + [pts[j]] + list(pts[j + 1:])
                if path_cost_mm(cand, heading_deg, cmap) <= \
                        path_cost_mm(out + list(pts[i + 1:]), heading_deg, cmap) + 1e-6:
                    break
            j -= 1
        out.append(pts[j])
        i = j
    return out


def segment_is_clear(x0, y0, x1, y1, blocked, cell_mm, n, step_mm=None):
    """Can the rover drive straight between two arena points? PURE.

    SAMPLED, not rasterised. Bresenham answers "which cells does a line
    algorithm visit", and the question here is about the CONTINUOUS line the
    rover actually drives. Sampling at half a cell cannot step over a cell, and
    it is the same test used both to decide whether A* is needed at all and to
    shorten the path afterwards -- one predicate, so the two can never disagree
    about what "clear" means.
    """
    step = float(step_mm) if step_mm else cell_mm * 0.5
    d = math.hypot(x1 - x0, y1 - y0)
    k = max(1, int(math.ceil(d / step)))
    for i in range(k + 1):
        t = float(i) / k
        cx = int(math.floor((x0 + (x1 - x0) * t) / cell_mm))
        cy = int(math.floor((y0 + (y1 - y0) * t) / cell_mm))
        if not (0 <= cx < n and 0 <= cy < n):
            return False
        if (cx, cy) in blocked:
            return False
    return True


def simplify_cells(cells, cell_mm, start_xy, goal_xy, blocked=None, n=0):
    """An A* cell path -> the fewest arena points describing the same route.

    Two passes, in this order:

      1. COLLINEAR COLLAPSE. Consecutive cells continuing in the same grid
         direction are one straight run and only its end is a waypoint. This is
         what turns fifteen cells of "north" into one drive.
      2. STRING PULL. A point reachable directly from the one before it -- by
         `segment_is_clear`, the same predicate used above -- is not needed. A*
         on a grid can only turn in 45 degree steps, so a clean diagonal comes
         back as a staircase, and every step of that staircase would cost a REAL
         turn worth +/-1-4 deg of heading error that the retrace then carries.
         Removing turns is worth more on this chassis than shortening the path.

    THE ENDPOINTS ARE THE TRUE POSE AND THE TRUE TARGET, never cell centres. The
    grid is a search space, not a coordinate system: docking on a cell centre
    would leave the rover up to 35 mm from the zone centre it was asked for, and
    that error would look exactly like odometry drift in every log.

    Returns the points AFTER the start, ending at `goal_xy`.
    """
    if not cells:
        return [tuple(goal_xy)]
    # 1. collinear collapse, in cell space
    keep = [cells[0]]
    for i in range(1, len(cells) - 1):
        ax, ay = cells[i - 1]
        bx, by = cells[i]
        cx, cy = cells[i + 1]
        if (bx - ax, by - ay) != (cx - bx, cy - by):
            keep.append(cells[i])
    if len(cells) > 1:
        keep.append(cells[-1])

    pts = [tuple(start_xy)]
    for c in keep[1:-1]:
        pts.append((round((c[0] + 0.5) * cell_mm, 3),
                    round((c[1] + 0.5) * cell_mm, 3)))
    pts.append(tuple(goal_xy))

    # 2. string pull
    if blocked is not None and n:
        out = [pts[0]]
        i = 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1:
                if segment_is_clear(pts[i][0], pts[i][1], pts[j][0], pts[j][1],
                                    blocked, cell_mm, n):
                    break
                j -= 1
            out.append(pts[j])
            i = j
        pts = out
    return pts[1:]


@dataclass
class PlanOutcome:
    """What the planner decided, and enough about HOW to explain it.

    `points` follows the same three-answer contract `grid_detour_points` has
    always had -- [] clear, [...] detour, None no route -- because every caller
    of that contract still depends on it and the abort hangs off `None`.
    Everything else here is explanation, carried out to telemetry rather than
    only to the log.
    """
    points: list = None          # intermediate waypoints; None = no route
    relax: str = "none"          # which rung of the ladder produced this
    cost_mm: float = 0.0
    kept: bool = False           # hysteresis kept the previously committed path
    searched: bool = False       # a search actually ran (vs a clear straight line)
    note: str = None
    obstacles: int = 0
    walls: int = 0


# THE LADDER, top rung first. Each entry is (name, wall pad scale, radius
# scale). Read the reasoning at PLAN_RELAX: the wall pad is a policy about a
# boundary that is known and static, so it is relaxed FIRST; the obstacle radius
# is the rover's actual half-width and is relaxed LAST, LEAST, and never below
# RELAX_RADIUS_FRAC of itself.
#
# THE LADDER CANNOT REACH ZERO. There is no rung that removes padding, because
# "no route at any margin" and "a route only if the chassis is allowed to
# collide" are the same answer as far as the rover is concerned, and the honest
# report is the abort the operator would have got anyway.
RELAX_LADDER = (("none", 1.0, 1.0),
                ("wall", 0.5, 1.0),
                ("wall+radius", 0.5, RELAX_RADIUS_FRAC))


def _search(cmap, x_mm, y_mm, heading_deg, tx_mm, ty_mm, planner):
    """One search on one costmap. [(x, y), ...] including both ends, or None."""
    if planner == "astar":
        # The grid search, kept as a first-class option rather than as dead
        # code. It searches the CELL view of the same costmap, so it inherits
        # the measured-point inflation and the wall absorption; only the
        # any-angle part is given up.
        here = cmap.cell_of(x_mm, y_mm)
        goal = cmap.cell_of(tx_mm, ty_mm)
        cells = astar_cells(cmap.blocked - {here, goal}, cmap.nx, here, goal,
                            n_h=cmap.ny)
        if cells is None:
            return None
        pts = [(float(x_mm), float(y_mm))]
        for c in cells[1:-1]:
            pts.append(cmap.centre_of(*c))
        pts.append((float(tx_mm), float(ty_mm)))
        return pts
    return theta_star(cmap, (x_mm, y_mm), (tx_mm, ty_mm), heading_deg)


def plan_detour(x_mm, y_mm, tx_mm, ty_mm, grid, now=None, heading_deg=None,
                committed=None, planner=None):
    """The whole route decision for one leg, with its reasoning. PURE.

    The order of business, and every step is a refusal to do something clever:

      1. NO GRID, OR NOTHING BELIEVED -> the straight line, untouched. This is
         the short-circuit the m2 regression rests on and it comes first for
         that reason: on a clean arena this function must be a no-op.
      2. STRAIGHT LINE STILL CLEAR -> the straight line. Checked against the
         continuous costmap, so "clear" means the line the rover would really
         drive, not the cells it would pass through.
      3. SEARCH, down the relaxation ladder until something is found.
      4. HYSTERESIS -- keep what we already committed to unless the new answer
         is properly better.

    A path is only ever returned after `segment_ok` has confirmed every one of
    its legs on the costmap that produced it. A search that returns a route its
    own map calls undrivable is a bug, and this is where it would be caught
    rather than at the wheels.
    """
    use = (planner or PLANNER)
    out = PlanOutcome(points=[])
    if grid is None or use == "straight":
        return out
    pts = grid.points(now=now)
    if not pts:
        return out
    out.walls = sum(1 for p in pts if p[2])
    out.obstacles = len(pts) - out.walls
    # NOTHING TO ROUTE AROUND. Every believed cell is the ARENA WALL, which is
    # static, known exactly, and modelled by WALL_PAD_MM -- you cannot detour
    # around the edge of the field. Without this the planner detoured around
    # walls it could never avoid: in THIS arena the start box and both zones
    # sit ~135 mm from a wall while WALL_PAD_MM is ROBOT_RADIUS_MM = 170, so
    # the straight line up either side column is "unsafe" for its whole length
    # and `segment_ok` fails on the static layer alone. That turned the proven
    # straight M2 run (2 segments) into a detour with an extra 27 deg turn --
    # the exact "jerky, re-planned" behaviour the one-motion design exists to
    # avoid, bought for no safety at all.
    #
    # THE GUARD IS NOT WEAKENED. A real obstacle produces a non-wall point and
    # this returns immediately to searching; the LiDAR cone guard and the dock
    # terminator are untouched and remain the physical backstop. This only says
    # that the arena's own boundary is not an obstacle to be planned around.
    if out.obstacles == 0:
        # PlanOutcome.note is the field this reasoning belongs in -- `notes` is a
        # parameter of plan_multi_route, not of this function, and referencing it
        # here raised NameError on EVERY mission command (including previews).
        out.note = ("straight line kept: all %d believed cell(s) are the "
                    "arena wall, which the wall pad models and no detour "
                    "can avoid" % out.walls)
        return out
    here = grid.cell_of(x_mm, y_mm)
    if heading_deg is None:
        # No heading offered: assume the rover is already pointing at the
        # target, which makes the first turn free. That is the NEUTRAL
        # assumption -- it neither invents a turn cost nor hides one -- and it
        # keeps every existing caller's behaviour when it does not pass a pose.
        heading_deg = bearing_deg(tx_mm - x_mm, ty_mm - y_mm)

    base = None
    for (name, wall_s, rad_s) in (RELAX_LADDER if PLAN_RELAX
                                  else RELAX_LADDER[:1]):
        cmap = CostMap(pts, grid.nx, grid.cell_mm, n_h=grid.ny,
                       arena_w_mm=grid.arena_w_mm, arena_h_mm=grid.arena_h_mm,
                       radius_mm=ROBOT_RADIUS_MM * rad_s,
                       wall_pad_mm=WALL_PAD_MM * wall_s, free=(here,),
                       # THE LEG'S OWN TARGET IS EXEMPT FROM THE WALL PAD, the
                       # same target `set_exclusion` already exempts from the
                       # obstacle layer. Without it both zones -- which are 135
                       # mm from two walls each, inside a 170 mm pad -- are
                       # unreachable at every rung of the relaxation ladder.
                       goal=(tx_mm, ty_mm))
        if base is None:
            base = cmap
            if cmap.segment_ok(x_mm, y_mm, tx_mm, ty_mm):
                return out                       # (2) the line is still clear
        out.searched = True
        route = _search(cmap, x_mm, y_mm, heading_deg, tx_mm, ty_mm, use)
        if route is None:
            continue
        route = prune_via(shortcut_points(route, cmap, heading_deg), cmap)
        if not all(cmap.segment_ok(a[0], a[1], b[0], b[1])
                   for a, b in zip(route, route[1:])):
            continue                             # a route its own map refuses
        out.relax = name
        out.cost_mm = path_cost_mm(route, heading_deg, cmap)
        out.points = [(round(p[0], 3), round(p[1], 3)) for p in route[1:-1]]
        if name != "none":
            out.note = ("no route existed at full margin; this one needed the "
                        "%s padding relaxed and is drawn on that basis"
                        % name.replace("+", " and the "))
        break
    else:
        out.points = None                        # every rung failed: no route
        return out

    # (4) HYSTERESIS. See PLAN_HYSTERESIS_FRAC: the grid flickers, two detours
    # round opposite sides of one obstacle differ by a millimetre, and a planner
    # that re-decides from scratch every time spends a 375 mm turn changing its
    # mind and makes no progress.
    #
    # ELIGIBILITY IS THE SAFETY ARGUMENT, not the comparison. The committed path
    # is only allowed to win if it is STILL DRIVABLE on the map as it is right
    # now -- re-checked leg by leg against the same `segment_ok` everything else
    # uses. So the common case at a real obstacle event, where the committed
    # route now runs through the thing that just stopped the rover, cannot keep
    # itself alive: it fails the check and the fresh plan wins. What survives is
    # only the case this exists for, where nothing that matters has changed.
    #
    # BOUNDED BY CONSTRUCTION: REPLAN_MAX still counts every replan on the leg,
    # so even a committed path that keeps being re-kept ends in the same abort
    # after the same five attempts as before.
    if committed and out.points is not None:
        old = [tuple(p) for p in committed]
        chain = [(x_mm, y_mm)] + old + [(tx_mm, ty_mm)]
        if all(base.segment_ok(a[0], a[1], b[0], b[1])
               for a, b in zip(chain, chain[1:])):
            old_cost = path_cost_mm(chain, heading_deg, base)
            if old_cost <= out.cost_mm * (1.0 + PLAN_HYSTERESIS_FRAC):
                out.points = old
                out.cost_mm = old_cost
                out.kept = True
                out.note = ("kept the committed detour: the new route is not "
                            "%.0f%% better, and switching costs a turn"
                            % (PLAN_HYSTERESIS_FRAC * 100.0))
    return out


def grid_detour_points(x_mm, y_mm, tx_mm, ty_mm, grid, now=None,
                       heading_deg=None, committed=None, planner=None):
    """Intermediate waypoints that get round what the grid has seen.

    Three distinct answers, and the caller must treat them differently:

        []    the straight line is clear (or nothing has been seen). Drive it.
        [...] pass through these first, then the target.
        None  there is NO route. This is the cue to abort exactly as before --
              it is not an error and it is not an empty path.

    THE TARGET IS NOT IN THE LIST. The follower already knows where it is going
    and reaches it with its own adaptive loop; including it would give the
    target two different representations and eventually two different answers.

    Kept as the narrow front door onto `plan_detour` because this contract is
    what every caller and every test was written against; anything that wants
    the reasoning as well calls `plan_detour` directly.
    """
    return plan_detour(x_mm, y_mm, tx_mm, ty_mm, grid, now=now,
                       heading_deg=heading_deg, committed=committed,
                       planner=planner).points


def plan_via_route(x_mm, y_mm, heading_deg, via_pts, tx_mm, ty_mm):
    """A simplified A* polyline -> Segments, docking ONLY at the target.

    THERE IS NO SECOND GEOMETRY ROUTINE HERE EITHER, for the reason
    `plan_multi_route` states at length: each hop is `plan_route` called again
    from the pose the previous hop ENDS at, walked through `apply_segments` --
    the same forward kinematics the executor and the preview use. The only
    difference from `plan_multi_route` is `dock=False` on the intermediate hops,
    because a detour waypoint is a place to pass through, not a place to arrive.
    """
    pose = (float(x_mm), float(y_mm), float(heading_deg))
    segs = []
    for vx, vy in via_pts:
        s = plan_route(pose[0], pose[1], pose[2], vx, vy, dock=False)
        pose = apply_segments(pose, s, measured=False)
        segs.extend(s)
    segs.extend(plan_route(pose[0], pose[1], pose[2], tx_mm, ty_mm, dock=True))
    return segs


def plan_grid_route(x_mm, y_mm, heading_deg, tx_mm, ty_mm, grid=None, now=None,
                    planner=None, committed=None):
    """(segments, note). The straight line when it is clear; A* when it is not.

    `note` is None when nothing interesting happened, and a sentence otherwise.
    It is carried out to `telemetry/mission_plan` rather than only logged,
    because "why does the drawn route bend" is a question an operator will ask
    of the dashboard, not of journalctl.

    A SEARCH THAT FAILS STILL DRAWS THE STRAIGHT LINE. Refusing to publish a
    plan would leave the map blank at exactly the moment it matters, and
    pretending a blocked route is clear would be a lie. So the straight line is
    published with a note saying A* found nothing -- and the obstacle guard,
    which owned this outcome before any of this existed, owns it still.
    """
    use = (planner or PLANNER)
    if use == "straight" or grid is None:
        return plan_route(x_mm, y_mm, heading_deg, tx_mm, ty_mm), None
    r = plan_detour(x_mm, y_mm, tx_mm, ty_mm, grid, now=now,
                    heading_deg=heading_deg, committed=committed, planner=use)
    if r.points is None:
        return (plan_route(x_mm, y_mm, heading_deg, tx_mm, ty_mm),
                "%s found no clear route to (%.0f, %.0f) around what the LiDAR "
                "has seen%s; the straight line is drawn instead and the "
                "obstacle guard still owns the outcome"
                % (use, tx_mm, ty_mm,
                   "" if PLAN_RELAX else " (relaxation is switched off)"))
    if not r.points:
        # NO WAYPOINTS IS NOT ALWAYS "NOTHING HAPPENED". It normally means the
        # straight line was clear at full margin, which is the quiet case and
        # gets no note. But a RELAXED rung can also return a direct route -- the
        # line the full-margin planner refused, found drivable once a pad was
        # cut. Drawing that silently would tell the operator the route is
        # ordinary when it is the one case they most need to be told about.
        return (plan_route(x_mm, y_mm, heading_deg, tx_mm, ty_mm),
                r.note if r.relax != "none" else None)
    bits = ["%s detour via %d waypoint(s) around %d obstacle cell(s)"
            % (use, len(r.points), r.obstacles)]
    if r.walls:
        # Worth saying out loud: on a walled arena most of what the LiDAR sees
        # is the arena, and an operator watching "38 cells seen" needs to know
        # the planner did not treat 34 of them as things to drive round.
        bits.append("%d further cell(s) were the arena wall and are handled by "
                    "the wall pad, not routed around" % r.walls)
    if r.note:
        bits.append(r.note)
    return (plan_via_route(x_mm, y_mm, heading_deg, r.points, tx_mm, ty_mm),
            "; ".join(bits))


# ===================================================================== FRAME
@dataclass
class Anchor:
    """Maps the board's odom frame onto the arena frame.

    Established once from a pose that is BELIEVED to be a known arena pose. With
    nothing localising this rover that belief is the assumed start pose, and
    `assumed` says so all the way out to the dashboard — which already renders a
    "POSE: SIMULATED" badge for exactly this case.
    """
    odom_x: float = 0.0
    odom_y: float = 0.0
    # BOARD yaw at the moment the anchor was taken — the same frame as odom_x/y,
    # so it is the right angle to rotate an odom-frame displacement by. NOT the
    # gyro; see the docstring section on the two yaws.
    odom_yaw_deg: float = 0.0
    # GYRO integral at the moment the anchor was taken. Heading is measured as a
    # DELTA from this, so it never inherits the gyro's arbitrary zero.
    gyro_yaw_deg: float = 0.0
    arena_x_mm: float = ROVER_START["x_mm"]
    arena_y_mm: float = ROVER_START["y_mm"]
    arena_heading_deg: float = ROVER_START["heading_deg"]
    assumed: bool = True
    # False until odometry has actually been seen. An anchor taken before the
    # first /odom_raw message has both yaw references at 0 by default rather than
    # by measurement, and would silently offset every route by whatever the rover
    # had already turned through.
    established: bool = False
    source: str = "assumed start pose"


def arena_from_odom(anchor, odom_x, odom_y, odom_yaw_deg, gyro_yaw_deg=None,
                    pose_sign=None):
    """odom metres -> arena millimetres + heading degrees.

    POSITION is rotated by the BOARD yaw the anchor was taken at, because
    odom_x/odom_y live in the board's frame and only the board's own yaw
    describes that frame's orientation.

    HEADING comes from the GYRO delta when one is supplied — the gyro is a
    physical sensor and is unaffected by the mirrored motor layout, while the
    board's dead-reckoned yaw is mirrored by it. `gyro_yaw_deg=None` keeps the
    old board-yaw-only behaviour so the geometry stays testable on its own.
    """
    # POLARITY FIRST, on the DISPLACEMENT — see ODOM_POSE_SIGN. The anchor is
    # the raw board reading it was captured as, so it cancels out of the
    # difference and only the travel since the anchor is corrected.
    sgn = ODOM_POSE_SIGN if pose_sign is None else pose_sign
    rot = math.radians(anchor.arena_heading_deg - anchor.odom_yaw_deg)
    dx = sgn * (odom_x - anchor.odom_x) * 1000.0
    dy = sgn * (odom_y - anchor.odom_y) * 1000.0
    c, s = math.cos(rot), math.sin(rot)
    if gyro_yaw_deg is None:
        heading = wrap180(odom_yaw_deg + math.degrees(rot))
    else:
        heading = wrap180(anchor.arena_heading_deg
                          + (gyro_yaw_deg - anchor.gyro_yaw_deg))
    return (anchor.arena_x_mm + dx * c - dy * s,
            anchor.arena_y_mm + dx * s + dy * c,
            heading)


def arena_to_map_m(x_mm, y_mm):
    """Arena millimetres -> Nav2 map frame metres. One place, one assumption."""
    return (MAP_ORIGIN_X_M + x_mm / 1000.0, MAP_ORIGIN_Y_M + y_mm / 1000.0)


def map_m_to_arena_mm(x_m, y_m):
    """Nav2 map frame metres -> arena millimetres. The exact inverse, here so
    that the fix consumer and the Nav2 goal builder can never disagree about
    where the map frame's origin is."""
    return ((x_m - MAP_ORIGIN_X_M) * 1000.0, (y_m - MAP_ORIGIN_Y_M) * 1000.0)


def pose_from_map_to_odom(mx_m, my_m, myaw_rad, odom_x_m, odom_y_m, odom_yaw_rad):
    """Compose `map`->`odom` with the live odom pose into an arena pose.

    The exact inverse of `fpms_odom_tf.map_to_odom_from_fix`, which builds the
    transform as T_map_odom = T_map_base * inverse(T_odom_base). Composing it
    back the other way returns the fixed pose:

        T_map_base = T_map_odom * T_odom_base

    Pure arithmetic, deliberately: it is the one piece of the fix path that can
    be checked without a robot, a LiDAR or a running tf tree.
    Returns (x_mm, y_mm, heading_deg) in the ARENA frame.
    """
    c, s = math.cos(myaw_rad), math.sin(myaw_rad)
    bx = mx_m + c * odom_x_m - s * odom_y_m
    by = my_m + s * odom_x_m + c * odom_y_m
    x_mm, y_mm = map_m_to_arena_mm(bx, by)
    return (x_mm, y_mm, wrap180(math.degrees(odom_yaw_rad + myaw_rad)))


def fix_rejects(fix_pose, dr_pose, max_heading_deg=FIX_MAX_HEADING_DISAGREE_DEG,
                max_jump_mm=FIX_MAX_JUMP_MM):
    """Why an arena fix must NOT be adopted. A list of strings, empty to accept.

    A list rather than a bool, because a correction that quietly declines to fire
    leaves whoever is debugging it with nothing but silence. All three refusals
    are real failure modes of scan matching, not hypotheticals:

      * A FAILED SCAN MATCH DOES NOT REPORT FAILURE — it reports a pose. In a
        room with repeated structure the match can land on the wrong feature, and
        at a standstill a large heading disagreement is far more likely to be
        that than a genuine discovery. Adopting it would rotate every remaining
        leg of the route.
      * A fix outside the arena is not a better answer about where the rover is;
        it is evidence that something upstream is wrong. The likeliest cause is a
        mirrored scan from an unverified LIDAR_ROTATION_SIGN, which builds a
        mirrored map that then matches itself perfectly.
      * A large translation jump at rest is a loop closure landing mid-route.
        Legitimate for the map; not something to re-anchor a running mission on
        without saying so.

    All three limits are config-overridable, because "too large to believe"
    depends on the room and none of these numbers has been measured in it.
    """
    out = []
    fx, fy, fh = fix_pose
    dx_, dy_, dh = dr_pose
    if not (math.isfinite(fx) and math.isfinite(fy) and math.isfinite(fh)):
        out.append("fix contains a non-finite value")
        return out
    if not in_arena(fx, fy):
        out.append(f"fix ({fx:.0f}, {fy:.0f}) mm is outside the "
                   f"{ARENA_MM:.0f} mm arena")
    dh_err = abs(wrap180(fh - dh))
    if dh_err > max_heading_deg:
        out.append(f"fix heading {fh:+.1f}deg is {dh_err:.1f}deg from dead "
                   f"reckoning (max {max_heading_deg:.0f}) — at a standstill "
                   "that is a failed scan match reporting a pose, not a "
                   "discovery")
    jump = math.hypot(fx - dx_, fy - dy_)
    if jump > max_jump_mm:
        out.append(f"fix is {jump:.0f}mm from dead reckoning "
                   f"(max {max_jump_mm:.0f})")
    return out


def standoff_point(x_mm, y_mm, tx_mm, ty_mm, back_off_mm=DOCK_APPROACH_MM):
    """The point `back_off_mm` short of the target, along the approach line.

    Nav2 hands over here. Its controller cannot dock on this chassis — its
    velocity profile assumes a machine that can express slow motion — so the
    last DOCK_APPROACH_MM is always driven by the bounded-burst primitive
    regardless of backend.
    """
    dx, dy = tx_mm - x_mm, ty_mm - y_mm
    d = math.hypot(dx, dy)
    if d <= back_off_mm or d < 1e-6:
        return (x_mm, y_mm)
    k = (d - back_off_mm) / d
    return (x_mm + dx * k, y_mm + dy * k)


# =========================================================================
#                          EVERYTHING BELOW REQUIRES ROS
# =========================================================================

ABORT_STOP = "stop commanded"
ABORT_LINK = "micro-ROS link down"
ABORT_BATT = "battery low"
ABORT_OBSTACLE = "obstacle inside stop distance"
ABORT_TIMEOUT = "mission timeout"
ABORT_SEG_TIMEOUT = "segment timeout"
ABORT_BURST_CAP = ("burst cap: the wheels ran longer than the segment could possibly need at full duty — the odometry is not to be trusted")
ABORT_ODOM_FRAME = ("odom frame changed mid-segment: the board switched its orientation between the start of this leg and its measurement, so the distance cannot be projected onto the frame it was referenced to")
ABORT_STALL = "segment stalled"
ABORT_WIRE = "another /cmd_vel writer"
ABORT_SHUTDOWN = "service shutting down"
ABORT_TURN_SIGN = "turn went the WRONG WAY"
ABORT_ROT_BUDGET = "rotation budget exhausted"
ABORT_ROT_OVERRUN = "turn rotated past its own target"
ABORT_TURN_GYRO_DEAD = "gyro reads no rotation while turn duty is commanded"
ABORT_TURN_ATTITUDE_DEAD = ("the board yaw the turn closes on is dead or frozen while turn duty is commanded")
ABORT_DRIVE_TURN = "a DRIVE segment tried to issue a turn primitive"
ABORT_OVERSHOOT = "commanded distance exceeds the distance remaining"
ABORT_DISARMED = "rover is not armed"


class Bus:
    """MQTT wrapper that never raises into the caller and reconnects forever.

    Same shape as teleop's: connect_async + loop_start, so a broker that is down
    at boot delays telemetry rather than preventing the node from starting. A
    mission in flight is completely unaffected by the broker going away — except
    that `stop` can no longer arrive, which is why the ROS-side watchdogs abort
    on their own rather than waiting to be told.
    """

    def __init__(self):
        self.client = mqtt.Client(client_id=f"{THING}-missions",
                                  callback_api_version=CallbackAPIVersion.VERSION2)
        if USER:
            self.client.username_pw_set(USER, PASS or None)
        self.client.reconnect_delay_set(min_delay=1, max_delay=15)
        self.client.will_set(f"fpms/{THING}/events/offline",
                             json.dumps({"thing": THING, "status": "offline",
                                         "svc": "missions",
                                         "reason": "unexpected disconnect"}),
                             qos=1, retain=False)
        self.client.on_connect = self._on_connect
        self.client.on_disconnect = self._on_disconnect
        self.client.on_message = self._on_message
        self.connected = False
        self.on_command = None
        self.on_lidar = None

    def start(self):
        try:
            self.client.connect_async(BROKER, PORT, keepalive=30)
            self.client.loop_start()
            log(f"MQTT: connecting to {BROKER}:{PORT} (async, retries forever)")
        except Exception as e:
            log(f"MQTT: start failed ({e}); node continues without MQTT")

    def stop(self):
        try:
            self.client.loop_stop()
            self.client.disconnect()
        except Exception:
            pass

    def _on_connect(self, client, _u, _f, reason_code, _p=None):
        try:
            ok = (reason_code == 0 or getattr(reason_code, "value", 1) == 0)
            self.connected = bool(ok)
            log(f"MQTT: connected rc={reason_code}")
            if not ok:
                return
            # The one verb this service OWNS.
            client.subscribe(f"fpms/{THING}/commands/mission", qos=1)
            # Verbs it ACTS on and never ANSWERS — teleop owns the reply. See
            # the module docstring; this is the same discipline fpms_rover_agent
            # applies to teleop's verbs, for the same reason.
            for verb in ("stop", "estop", "auto_off", "set_coordinate"):
                client.subscribe(f"fpms/{THING}/commands/{verb}", qos=1)
            # The only live LiDAR on this rover. The board's /scan is dead.
            client.subscribe(f"fpms/{THING}/telemetry/lidar", qos=0)
            self.publish("events/online",
                         {"svc": "missions", "status": "online",
                          "actions": ["mission"],
                          "missions": list(COMMANDABLE),
                          "single_targets": list(MISSIONS),
                          "backends": list(BACKENDS),
                          "default_backend": DEFAULT_BACKEND,
                          "return_strategies": list(RETURN_STRATEGIES),
                          "default_return": DEFAULT_RETURN,
                          # PAYLOAD MODES, not extra verbs. This service owns
                          # exactly one verb; a second would have to be mirrored
                          # into fpms_rover_agent's SILENT_VERBS or it would race
                          # an "unknown command" nack over the real reply. A
                          # dashboard builds its buttons from these.
                          "payload_modes": {
                              "run": {"name": list(COMMANDABLE),
                                      "backend": list(BACKENDS),
                                      "return": list(RETURN_STRATEGIES)},
                              "preview": {"preview": True,
                                          "moves": False},
                              "arm": {"arm": True, "moves": False,
                                      "required_before_motion": REQUIRE_ARM,
                                      "timeout_s": ARM_TIMEOUT_S,
                                      "auto_disarms_on": ["stop", "estop",
                                                          "auto_off", "abort",
                                                          "mission end",
                                                          "timeout"]},
                              "probe": {"probe": ["encoders", "odom", "all"],
                                        "moves": False,
                                        "replies_on": "events/encoder_probe"},
                          },
                          "acts_silently_on": ["stop", "estop", "auto_off"],
                          "arena_mm": ARENA_MM,
                          "targets": {m: {"x_mm": jnum(mission_target(m)[0], 1),
                                          "y_mm": jnum(mission_target(m)[1], 1),
                                          "label": TARGET_LABEL.get(m)}
                                      for m in MISSIONS},
                          # Multi-leg routes, advertised with their leg order and
                          # a corner-naming description — a consumer that builds
                          # a button from `label` alone would otherwise have to
                          # guess which physical zone "zone 1" meant.
                          "routes": {r: {"legs": list(ROUTES[r]["legs"]),
                                         "label": ROUTES[r]["label"],
                                         "describe": ROUTES[r]["describe"],
                                         "leg_labels": [TARGET_LABEL.get(leg)
                                                        for leg in ROUTES[r]["legs"]]}
                                     for r in ROUTES},
                          "limits": {"cruise_mps": CRUISE_MPS,
                                     "dock_mps": DOCK_MPS,
                                     "turn_radps": TURN_RADPS,
                                     "max_leg_mm": MAX_LEG_MM,
                                     "dock_step_mm": DOCK_STEP_MM,
                                     "front_stop_mm": FRONT_STOP_MM,
                                     "mission_timeout_s": MISSION_TIMEOUT_S,
                                     "max_segments_per_leg": MAX_SEGMENTS,
                                     "max_segments_per_route": MAX_ROUTE_SEGMENTS,
                                     "batt_low_v": BATT_LOW_V,
                                     # The physical floors. A consumer that
                                     # offers a "nudge 20 mm" control needs to
                                     # know the chassis has no such motion.
                                     "min_pulse_s": MIN_PULSE_S,
                                     "min_move_mm": jnum(MIN_MOVE_MM, 1),
                                     "min_turn_deg": jnum(MIN_TURN_DEG, 1),
                                     "turn_wire_sign": TURN_WIRE_SIGN},
                          # UNMEASURED CONSTANTS, ADVERTISED AS SUCH. Every one
                          # of these is derived or measured free-spinning, and a
                          # consumer that quotes an accuracy figure without them
                          # is quoting a guess.
                          "unverified": {
                              "turn_wire_sign_measured": TURN_WIRE_SIGN_MEASURED,
                              "min_pulse_measured_under_load":
                                  MIN_PULSE_MEASURED_UNDER_LOAD,
                              "lidar_mount_calibration_verified":
                                  ARENA_FIX_CALIBRATION_VERIFIED,
                          },
                          "config_notes": list(CFG_NOTES)}, qos=1)
        except Exception as e:
            log(f"MQTT: on_connect error {e}")

    def _on_disconnect(self, _c, _u, *args):
        self.connected = False
        log("MQTT: disconnected; paho will retry")

    def _on_message(self, _c, _u, msg):
        # paho's network thread. Must return fast and must never raise: an
        # exception here kills the MQTT loop and with it the only channel a
        # `stop` can arrive on.
        try:
            topic = msg.topic
            try:
                payload = json.loads(msg.payload.decode() or "{}")
            except Exception:
                payload = {}
            if not isinstance(payload, dict):
                payload = {}
            if topic.endswith("/telemetry/lidar"):
                if self.on_lidar:
                    self.on_lidar(payload)
                return
            action = topic.rsplit("/", 1)[-1]
            if self.on_command:
                self.on_command(action, payload)
        except Exception as e:
            log(f"MQTT: message handler error {e}")

    def publish(self, suffix, payload, qos=0):
        try:
            payload.setdefault("ts", time.time())
            payload.setdefault("thing", THING)
        except Exception:
            pass
        if not self.connected:
            return False
        try:
            self.client.publish(f"fpms/{THING}/{suffix}",
                                json.dumps(payload), qos=qos)
            return True
        except Exception as e:
            log(f"MQTT publish failed {e}")
            return False


class MissionNode(Node):
    """Sensor state, the single /cmd_vel writer, and the mission worker.

    ROS callbacks only WRITE state under `self.lock`. The worker thread only
    READS it. The one exception is the halt latch, which is a threading.Event
    precisely so that any thread can set it and the publisher honours it without
    needing the lock.
    """

    def __init__(self, bus):
        super().__init__("fpms_missions")
        self.bus = bus
        self.lock = threading.RLock()

        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST, depth=10)

        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", qos)
        # THE RAW-DUTY WIRE, for the crawl and for nothing else. It goes
        # through the SAME bridge gates as /cmd_vel -- arm, /estop, link-dead
        # latch and the 0.7 s deadman -- so nothing here weakens consent; it
        # only changes which of the board's two inputs the command arrives on.
        self.pub_duty = self.create_publisher(Int32MultiArray, "/cmd_duty", qos)

        # Position from /odom when fpms-odom-tf is running (it fuses pose with a
        # bias-corrected gyro heading and stamps with the Pi's clock), falling
        # back to the board's /odom_raw when it is not — that node is authored
        # but not yet installed, and a mission must not depend on it.
        self.create_subscription(Odometry, "/odom", self._on_odom_fused, qos)
        self.create_subscription(Odometry, "/odom_raw", self._on_odom_raw, qos)
        # Heading is ALWAYS integrated here, from /imu, never taken from an
        # orientation quaternion: the board does not fuse orientation and
        # publishes identity on every message. Integrating locally also means
        # turns keep their +/-1-4 deg accuracy whether or not odom-tf is up.
        self.create_subscription(Imu, "/imu", self._on_imu, qos)
        # THE BOARD'S OWN FUSED ABSOLUTE YAW, in DEGREES, unwrapped, ~25Hz --
        # the reference `_turn` closes on. It is subscribed here beside /imu
        # rather than replacing it because the gyro rate is still what the
        # heading hold inside a drive and the pose integral read; only the TURN
        # primitive moves off it, and only that primitive was proven wrong (a
        # turn asked 38.7deg, measured 36.0deg on the gyro, and rotated ~145deg
        # in front of the operator).
        self.create_subscription(Float32, "/board_yaw", self._on_board_yaw, qos)
        # FALSE when the bridge has seen the yaw value stay bit-identical for
        # more than 3.0s, i.e. the source is frozen rather than merely still. A
        # frozen absolute yaw is indistinguishable from a parked rover by value
        # alone, which is exactly how a dead sensor spins a duty turn forever,
        # so the liveness has to arrive as its own fact.
        self.create_subscription(Bool, "/board_yaw_live",
                                 self._on_board_yaw_live, qos)
        self.create_subscription(BatteryState, "/battery", self._on_battery, qos)
        # RAW WHEEL COUNTS at 2.0 Hz (measured). The crawl closes distance on
        # these, differenced exactly as golden `_fwd` differenced the board's
        # encoders -- NOT on odometry, which is the sensor whose scale is
        # still unreconciled.
        self.create_subscription(Int32MultiArray, "/wheel_ticks",
                                 self._on_ticks, qos)
        # Listening to our own output topic is how a second writer is detected.
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, qos)

        self.odom_x = None
        self.odom_y = None
        # The BOARD's own yaw, from the same message as odom_x/odom_y. Distance
        # is projected onto THIS, never onto the gyro — they are different frames
        # with different zeros, and the file used to conflate them. See the
        # docstring section "WHICH YAW IS USED FOR WHAT".
        self.odom_yaw = 0.0
        self.odom_yaw_identity = None  # None until the first message answers it
        # Bumped whenever the board CHANGES the frame it reports orientation in.
        # `_displacement` projects onto the board yaw captured at the start of a
        # segment, so a change part-way through means the measurement and its
        # reference are in different frames. A segment that spans a bump is
        # refused rather than believed -- see ABORT_ODOM_FRAME.
        self.odom_frame_epoch = 0
        self.odom_last = 0.0
        self.odom_source = None       # "/odom" | "/odom_raw"
        self.odom_fused_last = 0.0
        # Arrival times and the last raw twist, kept ONLY so the encoder probe
        # can report what the board really publishes without commanding anything.
        # No guard, tolerance or progress check anywhere in this file reads
        # twist — it is sign-inverted relative to its own pose.
        self._odom_times = deque(maxlen=64)
        self._imu_times = deque(maxlen=128)
        self._probe_twist_x = None
        self._probe_pose_prev = None   # (t, x, y, board_yaw)
        self._probe_along_mm = None

        self.yaw_int = 0.0            # radians, continuous (NOT wrapped) — the
                                      # turn loop subtracts two samples of it,
                                      # so wrapping here would break a >180 turn
        self.gyro_z = 0.0
        self.gyro_bias = 0.0
        self.gyro_bias_n = 0
        # Counted rather than sampled, so "the gyro is dead" is a statement
        # about every message since boot and not about the instant somebody
        # happened to look.
        self._imu_n = 0
        self._imu_nonzero_n = 0
        self._imu_prev_t = None

        # THE FUSED ABSOLUTE BOARD YAW and its liveness. `board_yaw` stays None
        # until the first message ever arrives, and that None is load-bearing:
        # the mission preflight refuses a route containing a turn while it is
        # None rather than falling back to the gyro, which is known to
        # under-read true rotation by ~4x (38.7deg asked, 36.0deg measured,
        # ~145deg observed, 2026-08-14). `board_yaw_live` starts None -- not
        # True -- so an absent /board_yaw_live topic reads as "unknown" and is
        # judged on arrival age alone, rather than being flattered into "live".
        self.board_yaw = None          # degrees, board convention, unwrapped
        self.board_yaw_last = 0.0      # monotonic arrival time of the last one
        self.board_yaw_n = 0
        self.board_yaw_live = None     # True / False / None = never published
        self.board_yaw_live_last = 0.0

        self.battery_raw = None
        self.battery_last = 0.0

        self._ticks = None            # last 4 raw counts from /wheel_ticks
        self._ticks_last = 0.0
        self._ticks_n = 0

        self.lidar = None
        self.lidar_last = 0.0
        # THE OCCUPANCY GRID LIVES ON THE NODE, not on the runner, because the
        # scans that fill it arrive whether or not a mission is running. A grid
        # that only existed during a mission would be empty at exactly the
        # moment the first leg needed it.
        self.occ = OccupancyGrid()

        self.anchor = self._initial_anchor()

        # The arena fix, consumed as `map`->`odom` and nothing else. Absent
        # today (fpms_odom_tf.py's LIDAR_FIX_ENABLED is False), which is a
        # degradation to dead reckoning with a stated reason, not a failure.
        self.tf_buffer = None
        self.tf_listener = None
        self.fix_last = None          # the last ADOPTED fix, for telemetry
        self.fix_rejects_last = []
        self.fix_adopted_n = 0
        self.fix_at = None            # monotonic time of the last adopted fix
        self.still_since = time.monotonic()
        if ARENA_FIX_ENABLED and HAVE_TF2:
            try:
                self.tf_buffer = Buffer()
                self.tf_listener = TransformListener(self.tf_buffer, self)
                log(f"localisation: listening for {ARENA_FIX_MAP_FRAME} -> "
                    f"{ARENA_FIX_ODOM_FRAME} (slam_toolbox or AMCL); fixes are "
                    "taken AT REST only, and are UNVERIFIED until the LiDAR "
                    "mount yaw and rotation sign are measured "
                    "(fpms_lidar_ros.py:164-168) — a mirrored scan builds a "
                    "mirrored map that matches itself perfectly")
            except Exception as e:
                log(f"localisation: tf2 setup failed ({e}); dead reckoning only")
                self.tf_buffer = None
        elif ARENA_FIX_ENABLED:
            log(f"localisation: tf2_ros not importable ({TF2_IMPORT_ERROR}); "
                "dead reckoning only")

        # /cmd_vel traffic accounting for the foreign-writer detector.
        self._pub_times = deque(maxlen=200)
        self._rx_times = deque(maxlen=400)

        self.halt = threading.Event()     # set => publish() forces zero
        self.shutdown = threading.Event()
        self.state = MissionState()
        # Set by main() once the runner exists. Read only for telemetry, so a
        # None here degrades a status field rather than anything that moves.
        self.runner = None

        self.create_timer(1.0 / TELEM_HZ, self._telemetry_tick)
        log("missions node up: /cmd_vel publisher; /odom + /odom_raw + /imu + "
            "/battery subs")
        for note in CFG_NOTES:
            log(f"config: {note}")

    # ------------------------------------------------------------ ROS input
    def _on_odom_fused(self, msg):
        # Dropped by default: see ODOM_RAW_ONLY. Accepting this topic while
        # the anchor came from /odom_raw mixes two frames.
        if ODOM_RAW_ONLY:
            return
        self._take_odom(msg, "/odom")

    def _on_odom_raw(self, msg):
        # Only used while /odom is absent or stale. Both carry the same pose
        # information; /odom additionally has a heading this node can cross-check
        # against its own integration.
        with self.lock:
            fresh = (time.monotonic() - self.odom_fused_last) < 1.0
        if fresh:
            return
        self._take_odom(msg, "/odom_raw")

    def _take_odom(self, msg, source):
        try:
            x = float(msg.pose.pose.position.x)
            y = float(msg.pose.pose.position.y)
            if not (math.isfinite(x) and math.isfinite(y)):
                return
            q = msg.pose.pose.orientation
            byaw = yaw_from_quat(q)
            if not math.isfinite(byaw):
                byaw = 0.0
            # NAV2_BRIEF section 5 records an open contradiction between two files
            # about whether this orientation is a real encoder yaw or the identity
            # quaternion. Rather than pick a side, observe it — and note that the
            # identity case is not a degradation: it makes `along` collapse to dx,
            # which is exactly the signed quantity NAV2_BRIEF's measured table was
            # read from.
            identity = (abs(float(q.z)) < 1e-9 and abs(float(q.x)) < 1e-9
                        and abs(float(q.y)) < 1e-9)
            now = time.monotonic()
            with self.lock:
                self.odom_yaw = byaw
                if self.odom_yaw_identity is None:
                    self.odom_yaw_identity = identity
                    what = ("IDENTITY, so `along` collapses to dx — which is the "
                            "measured case, not a fallback"
                            if identity else "a real yaw")
                    log(f"odom orientation on {source} is {what}")
                elif self.odom_yaw_identity and not identity:
                    self.odom_yaw_identity = False
                    # NO LONGER A FRAME CHANGE FOR ANY MEASUREMENT. Distance is
                    # projected onto `forward_yaw_odom()`, which is built from
                    # the ANCHOR board yaw plus the gyro delta and never reads
                    # this live orientation — so the board deciding to start
                    # populating its quaternion changes nothing that is being
                    # measured, and must not abort a segment that is in flight.
                    # Before 2026-08-05 this bumped the epoch and ABORT_ODOM_FRAME
                    # was the NORMAL outcome of a mission rather than a backstop.
                    log(f"odom orientation on {source} started publishing a real "
                        "yaw. Distance is projected onto the anchor yaw plus the "
                        "gyro delta and never onto this, so nothing in flight is "
                        "affected and no segment aborts.")
                self._odom_times.append(now)
                prev = self._probe_pose_prev
                if prev is not None and now - prev[0] > 0.0:
                    # Same polarity and same basis as the real measurement, or
                    # the probe would report a different sign to the executor
                    # and whoever read it would trust the wrong one.
                    dx = ODOM_POSE_SIGN * (x - prev[1]) * 1000.0
                    dy = ODOM_POSE_SIGN * (y - prev[2]) * 1000.0
                    fwd = self._forward_yaw_odom_locked()
                    if fwd is None:
                        fwd = prev[3]
                    self._probe_along_mm = (dx * math.cos(fwd)
                                            + dy * math.sin(fwd))
                self._probe_pose_prev = (now, x, y, byaw)
                # THE ODOM FRAME BREAK THAT IS REAL: the board rebooted and
                # restarted its odometry at the origin. Every displacement
                # measured across that instant is the rover's whole distance
                # from the origin, with the wrong sign, and no projection can
                # rescue it. Deliberately the narrowest possible test — a jump
                # TO within a millimetre of exactly (0,0) from at least
                # ODOM_RESET_MM away — so it cannot fire on real motion however
                # fast, however badly scaled. This replaces the orientation flip
                # as what ABORT_ODOM_FRAME is for.
                if (self.odom_x is not None
                        and abs(x) < 1e-3 and abs(y) < 1e-3
                        and math.hypot(self.odom_x, self.odom_y) * 1000.0
                        > ODOM_RESET_MM):
                    self.odom_frame_epoch += 1
                    log(f"odom on {source} RESET to the origin from "
                        f"({self.odom_x:+.3f}, {self.odom_y:+.3f}) m — the board "
                        "restarted its odometry. Any segment in flight is "
                        "unmeasurable and will abort.")
                try:
                    self._probe_twist_x = float(msg.twist.twist.linear.x)
                except Exception:
                    self._probe_twist_x = None
                # POSE ONLY. msg.twist.linear.x is SIGN-INVERTED relative to this
                # very pose on this firmware, so no guard, tolerance or progress
                # check in this file reads it — every one of them differentiates
                # position instead. A guard built on twist reads a correct
                # forward move as a reversal and aborts it.
                self.odom_x = x
                self.odom_y = y
                self.odom_last = now
                self.odom_source = source
                if source == "/odom":
                    self.odom_fused_last = now
                # The anchor's two yaw references are only meaningful once there
                # is odometry to take them from. Establishing it at construction
                # would leave both at 0.0 by DEFAULT rather than by measurement,
                # and every route would then be silently rotated by whatever the
                # rover had already turned through since the board booted.
                if not self.anchor.established:
                    self._establish_anchor(x, y, byaw)
        except Exception as e:
            log(f"odom callback error {e}")

    def _establish_anchor(self, odom_x, odom_y, board_yaw_rad):
        """Fill in the anchor's yaw references from the first odometry sample.

        Position references are left ALONE when they came from teleop's origin
        file: that file records a (odom, arena) pair captured at a moment the
        operator vouched for, and replacing it with wherever the rover happens to
        be now would throw away the only external information this node has.
        """
        a = self.anchor
        if a.source == "assumed start pose":
            a.odom_x, a.odom_y = odom_x, odom_y
        a.odom_yaw_deg = math.degrees(board_yaw_rad)
        a.gyro_yaw_deg = math.degrees(self.yaw_int)
        a.established = True
        log(f"anchor established from {a.source}: arena "
            f"({a.arena_x_mm:.0f}, {a.arena_y_mm:.0f}) mm heading "
            f"{a.arena_heading_deg:.0f}deg <- odom ({a.odom_x:+.3f}, "
            f"{a.odom_y:+.3f}) m board_yaw {a.odom_yaw_deg:+.1f}deg "
            f"gyro {a.gyro_yaw_deg:+.1f}deg")

    def _on_imu(self, msg):
        try:
            now = time.monotonic()
            with self.lock:
                raw = GYRO_SIGN * float(msg.angular_velocity.z)
                if not math.isfinite(raw):
                    return
                self._imu_n += 1
                if raw != 0.0:
                    self._imu_nonzero_n += 1
                self._imu_times.append(now)
                # Zero-rate bias dominates an integrated heading, so estimate it
                # only while genuinely parked — commanded zero AND no measured
                # wheel motion — or a slow real rotation gets eaten as drift.
                if self.state.phase in ("idle", "hold") and not self.state.driving:
                    if self.gyro_bias_n < 2000:
                        self.gyro_bias_n += 1
                    a = 1.0 / min(max(self.gyro_bias_n, 1), 200)
                    self.gyro_bias = (1 - a) * self.gyro_bias + a * raw
                self.gyro_z = raw - self.gyro_bias
                dt = 0.0 if self._imu_prev_t is None else (now - self._imu_prev_t)
                self._imu_prev_t = now
                # A stalled link resuming must not inject a huge bogus angle into
                # a running turn.
                if 0.0 < dt < 0.5:
                    self.yaw_int += self.gyro_z * dt
        except Exception as e:
            log(f"imu callback error {e}")

    def _on_board_yaw(self, msg):
        """Latest fused absolute yaw, in the board's own degrees.

        Stored RAW and unwrapped exactly as published. Neither BOARD_YAW_SIGN
        nor any wrap normalisation is applied here, unlike GYRO_SIGN which is
        applied at the /imu read: a turn is a DIFFERENCE of two of these, and
        the difference is where the wrap must be resolved (shortest signed
        arc) and where the sign convention belongs. Folding either in at the
        read would make an absolute heading that is neither the board's number
        nor this file's, and nothing downstream could then be compared with
        what the bridge logs.
        """
        try:
            v = float(msg.data)
            if not math.isfinite(v):
                return
            first = False
            with self.lock:
                self.board_yaw = v
                self.board_yaw_last = time.monotonic()
                self.board_yaw_n += 1
                first = (self.board_yaw_n == 1)
            if first:
                # ONE LINE, ONCE. The startup banner is written before
                # rclpy.spin() runs, so it can only ever report that the topic
                # has not arrived; without this line the journal would never
                # contain positive evidence that the attitude reference every
                # turn now closes on is actually being received.
                log(f"/board_yaw FIRST MESSAGE: {v:+.4f}deg. Turns close on "
                    "this fused ABSOLUTE yaw from now on; the /imu gyro "
                    "integral under-reads true rotation by ~4x (38.7deg asked, "
                    "36.0deg measured, ~145deg observed 2026-08-14).")
        except Exception as e:
            log(f"board_yaw callback error {e}")

    def _on_board_yaw_live(self, msg):
        """FALSE when the bridge has seen the yaw value frozen for >3.0s."""
        try:
            with self.lock:
                self.board_yaw_live = bool(msg.data)
                self.board_yaw_live_last = time.monotonic()
        except Exception as e:
            log(f"board_yaw_live callback error {e}")

    def _on_battery(self, msg):
        try:
            with self.lock:
                # Two firmwares, two conventions: factory publishes UInt16
                # DECIVOLTS on .data; linorobot publishes BatteryState with
                # .voltage in VOLTS. Accept either so a firmware swap cannot
                # silently fail the 11.1V interlock OPEN.
                volts = getattr(msg, "voltage", None)
                self.battery_raw = (int(round(volts * 10.0))
                                    if volts is not None else int(msg.data))
                self.battery_last = time.monotonic()
        except Exception as e:
            log(f"battery callback error {e}")

    def _on_cmd_vel(self, _msg):
        # rclpy delivers this node's own publications back to it, so a raw count
        # proves nothing on its own — see `foreign_writer()` for the comparison
        # that does.
        self._rx_times.append(time.monotonic())

    def _on_ticks(self, msg):
        """Store the raw counts. NOTHING is interpreted here.

        No scale, no sign, no direction: this callback only records what the
        board said and when. `ticks_distance_mm` owns the interpretation, in
        one place, so the known left-encoder inversion is handled once.
        """
        try:
            d = [int(x) for x in msg.data]
        except (TypeError, ValueError):
            return
        if len(d) != 4:
            return
        with self.lock:
            self._ticks = d
            self._ticks_last = time.monotonic()
            self._ticks_n += 1

    def ticks(self):
        """(4 raw counts, age in seconds), or (None, inf) if none yet."""
        with self.lock:
            if self._ticks is None:
                return None, float("inf")
            return list(self._ticks), time.monotonic() - self._ticks_last

    def ticks_fresh(self):
        tk, age = self.ticks()
        return tk is not None and age <= TICKS_STALE_S

    def on_lidar(self, payload):
        try:
            # The pose is read BEFORE the scan is stored, so the two describe
            # the same instant as closely as this rover can manage. (self.lock
            # is an RLock, so `pose()` re-entering it below would be legal --
            # this is about time, not about locking.)
            pose = self.pose()
            with self.lock:
                self.lidar = payload
                self.lidar_last = time.monotonic()
            # Folded OUTSIDE self.lock, into the grid's own lock: this runs on
            # paho's network thread, and a 360-bin transform must never be able
            # to hold up an odometry callback or a `stop`.
            #
            # WITH NO POSE, NOTHING IS RECORDED. A scan can only be placed in
            # the arena if the rover knows where it was standing; folding it in
            # at an assumed origin would put obstacles somewhere the rover never
            # went, and they would then outlive the mistake by OCC_TTL_S.
            if pose is not None and self.occ is not None:
                self.occ.integrate(payload.get("ranges_m") or [], pose,
                                   range_max_m=float(payload.get("range_max_m")
                                                     or 6.0))
        except Exception:
            pass

    # --------------------------------------------------------------- state
    def _initial_anchor(self):
        """Assume the start pose unless the operator has told teleop otherwise.

        THE ORIGIN FILE OUTLIVES THE ODOMETRY IT REFERS TO. It records a pair —
        "odom was here, the arena was there" — and survives a reboot, while the
        board's odometry restarts at 0. A reference captured at odom (9.2, 11.9)
        therefore places a freshly-booted rover nine metres outside a 1.2 m
        arena, and this node will plan a confident route from there. It has
        happened. So the file is refused when it predates the current boot, and
        the operator is told to re-zero rather than left to discover it at speed.
        """
        a = Anchor()
        try:
            mtime = os.path.getmtime(TELEOP_ORIGIN_FILE)
            if origin_is_stale(mtime, _boot_time()):
                log(f"anchor: IGNORING {TELEOP_ORIGIN_FILE} — it was written "
                    f"{(time.time() - mtime) / 60.0:.0f} min ago, BEFORE this "
                    "boot. The board's odometry restarted at 0, so its reference "
                    "no longer means anything. Re-zero with set_coordinate. "
                    "Falling back to the assumed start pose.")
                raise ValueError("origin file predates boot")
            with open(TELEOP_ORIGIN_FILE) as fh:
                d = json.load(fh)
            a.odom_x = float(d["ref_x"])
            a.odom_y = float(d["ref_y"])
            a.arena_x_mm = float(d["x_mm"])
            a.arena_y_mm = float(d["y_mm"])
            a.source = TELEOP_ORIGIN_FILE
            # That file records POSITION only — teleop's set_coordinate has no
            # heading argument — so the heading half of the anchor stays assumed
            # whatever happens, and `assumed` stays true.
            log(f"anchor: position from {TELEOP_ORIGIN_FILE} "
                f"({a.arena_x_mm:.0f}, {a.arena_y_mm:.0f}) mm; heading assumed FORWARD")
        except Exception:
            log(f"anchor: assumed start pose ({a.arena_x_mm:.0f}, "
                f"{a.arena_y_mm:.0f}) mm heading {a.arena_heading_deg:.0f}deg "
                "— nothing localises this rover")
        return a

    def pose(self):
        """(x_mm, y_mm, heading_deg) in the arena frame, or None with no odom.

        Position is rotated by the BOARD yaw (same frame as the position it
        rotates); heading is the GYRO delta since the anchor (a physical sensor,
        unaffected by the mirrored motor layout, and free of the skid-steer
        effective-track factor an encoder-derived yaw would carry). The two are
        different frames with different zeros and this file used to use one for
        both — see the docstring, "WHICH YAW IS USED FOR WHAT".
        """
        with self.lock:
            if self.odom_x is None:
                return None
            return arena_from_odom(self.anchor, self.odom_x, self.odom_y,
                                   math.degrees(self.odom_yaw),
                                   gyro_yaw_deg=math.degrees(self.yaw_int))

    def odom_xy(self):
        with self.lock:
            return self.odom_x, self.odom_y

    def odom_epoch(self):
        """Which orientation frame the board is currently reporting in.

        Compared across a segment, never read for its value. See ABORT_ODOM_FRAME.
        """
        with self.lock:
            return self.odom_frame_epoch

    def board_yaw(self):
        """The BOARD's own yaw, radians, exactly as published.

        NOT the projection basis — see `forward_yaw_odom`. Kept for the arena
        fix composition, which needs the board's own frame, and for telemetry.
        """
        with self.lock:
            return self.odom_yaw

    def forward_yaw_odom(self):
        """Which way the rover FACES, expressed in the odom position frame.

        THIS IS THE ONLY THING A DISPLACEMENT MAY BE PROJECTED ONTO, and it is
        built so that it can never change underneath a segment:

            forward = anchor.odom_yaw + (gyro_now - anchor.gyro_yaw)

        Both terms are fixed references plus a physical sensor. The board's
        LIVE orientation is not read at all, so the identity-vs-real-yaw flip
        that used to abort every mission cannot reach this number.

        IT IS EXACTLY THE ARENA PROJECTION, not an approximation of it.
        `arena_from_odom` rotates a displacement by
        rot = arena_heading_anchor - odom_yaw_anchor and reports a heading of
        h = arena_heading_anchor + (gyro_now - gyro_anchor). Projecting the
        ARENA displacement onto the arena heading is

            (R(rot) . d) . u(h)  ==  d . u(h - rot)

        and h - rot = odom_yaw_anchor + (gyro_now - gyro_anchor), which is this
        function. So projecting the raw odom delta onto this angle and
        projecting the arena delta onto the arena heading are the SAME NUMBER —
        proved by `test_projection_equals_arena_projection`. Doing it here
        avoids rotating into the arena frame and back for every control tick.

        WHY NOT THE LIVE BOARD YAW, which is what this used to use: while the
        board publishes an identity quaternion its yaw is 0 forever, so the
        projection collapsed to the odom +x axis no matter which way the rover
        was pointing. On a leg driven after a 90 degree turn that measures the
        SIDEWAYS component of the motion and reports a real forward drive as
        roughly zero, or negative once drift crosses the axis. m2 leg 1 happens
        to start at the anchor heading, which is the only reason that bug was
        not also the m2 failure.

        Returns None until the anchor has been established, because before that
        both of its references are 0.0 by default rather than by measurement.
        """
        with self.lock:
            return self._forward_yaw_odom_locked()

    def _forward_yaw_odom_locked(self):
        """`forward_yaw_odom` for callers that already hold the lock.

        `_take_odom` runs inside `with self.lock`, and this lock is not
        reentrant, so it cannot call the public accessor.
        """
        if not self.anchor.established:
            return None
        return (math.radians(self.anchor.odom_yaw_deg)
                + (self.yaw_int - math.radians(self.anchor.gyro_yaw_deg)))

    def pose_source(self):
        """Which of the two localisation states the current pose came from.

        Never a blend and never a guess. `slam_anchored` means the anchor was
        last re-established from a `map`->`odom` fix and dead reckoning has
        carried it forward since; `deadreckon` means no fix has ever been
        adopted and the anchor is still the ASSUMED start pose. Recorded per leg
        so that "leg 3 ran on dead reckoning because localisation dropped" is an
        answer somebody can give afterwards instead of a theory.
        """
        with self.lock:
            return POSE_SLAM if self.fix_at is not None else POSE_DEADRECKON

    def fix_age_s(self):
        with self.lock:
            if self.fix_at is None:
                return None
            return time.monotonic() - self.fix_at

    # ------------------------------------------------------------- arena fix
    def at_rest(self):
        """Commanded stopped, and stopped for long enough to have settled.

        A fix taken in motion is worthless here: the scan crosses MQTT at
        9.83 Hz, so at least 16 mm of travel separates one scan from the next.
        `still_since` is reset by `publish()` on every non-zero setpoint, so this
        cannot be fooled by a worker that merely believes it has stopped.
        """
        return (time.monotonic() - self.still_since) >= FIX_STILL_S

    def read_arena_fix(self):
        """The arena pose implied by the live `map`->`odom`, or None with a why.

        Returns (pose_or_None, note). This node NEVER computes a fix — scan
        matching belongs to whatever owns `map`->`odom`. All that happens here is
        composing that transform with the live odom pose, which
        `pose_from_map_to_odom` does in four lines of arithmetic. Keeping the
        consumer that small is what lets the producer change from slam_toolbox to
        AMCL to anything else without touching this file.
        """
        if not ARENA_FIX_ENABLED:
            return None, "localisation disabled by config"
        if self.tf_buffer is None:
            return None, "no tf2 listener"
        x, y = self.odom_xy()
        if x is None:
            return None, "no odometry"
        try:
            tr = self.tf_buffer.lookup_transform(
                ARENA_FIX_MAP_FRAME, ARENA_FIX_ODOM_FRAME, RclTime())
        except Exception as e:
            # The normal case until the SLAM bringup lands: nothing is
            # broadcasting this edge, so the rover is dead reckoning and says so.
            return None, (f"no {ARENA_FIX_MAP_FRAME}->{ARENA_FIX_ODOM_FRAME} "
                          f"transform ({type(e).__name__}) — no localisation is "
                          "running, so this run is dead reckoning")
        try:
            t = tr.transform.translation
            myaw = yaw_from_quat(tr.transform.rotation)
            now = self.get_clock().now()
            stamp = tr.header.stamp
            age = (now.nanoseconds * 1e-9
                   - (float(stamp.sec) + float(stamp.nanosec) * 1e-9))
        except Exception as e:
            return None, f"malformed transform ({e})"
        if math.isfinite(age) and age > FIX_MAX_AGE_S:
            return None, (f"fix is {age:.1f}s old (max {FIX_MAX_AGE_S:.0f}) — "
                          "it does not describe where the rover is now")
        return (pose_from_map_to_odom(float(t.x), float(t.y), myaw,
                                      float(x), float(y), self.board_yaw()),
                "ok")

    def adopt_fix(self, fix_pose, when):
        """RE-ANCHOR onto an absolute fix. Returns (adopted, note).

        The fix moves the ANCHOR, not the pose: dead reckoning then carries on
        from a corrected origin using the same one pipeline it always used. The
        alternative — blending a fix into the live pose — would give this node
        two sources of truth that disagree mid-leg, and a `_drive` measuring its
        own displacement would see the correction as motion it had performed.

        Not called during a retrace. The retrace replays MEASURED motions and
        does not consult the arena frame, so a re-anchor there would change
        nothing except the numbers in the log.
        """
        dr = self.pose()
        if dr is None:
            return False, "no dead-reckoned pose to compare against"
        rejects = fix_rejects(fix_pose, dr)
        if rejects:
            with self.lock:
                self.fix_rejects_last = rejects
            log(f"arena fix REJECTED at {when}: " + "; ".join(rejects))
            return False, "; ".join(rejects)
        x, y = self.odom_xy()
        with self.lock:
            a = self.anchor
            a.odom_x, a.odom_y = x, y
            a.odom_yaw_deg = math.degrees(self.odom_yaw)
            a.gyro_yaw_deg = math.degrees(self.yaw_int)
            a.arena_x_mm, a.arena_y_mm, a.arena_heading_deg = fix_pose
            a.established = True
            a.source = f"arena LiDAR fix ({when})"
            # `assumed` stays TRUE while the LiDAR mount yaw and rotation sign are
            # unverified. A mirrored scan of a square arena fits perfectly and
            # returns a confidently reflected pose, so a fix taken through an
            # uncalibrated mount buys precision without proving accuracy — and
            # the dashboard's "POSE: SIMULATED" badge must not come off for that.
            a.assumed = not ARENA_FIX_CALIBRATION_VERIFIED
            self.fix_rejects_last = []
            self.fix_adopted_n += 1
            self.fix_at = time.monotonic()
            self.fix_last = {"when": when, "x_mm": jnum(fix_pose[0], 1),
                             "y_mm": jnum(fix_pose[1], 1),
                             "heading_deg": jnum(fix_pose[2], 1),
                             "moved_mm": jnum(math.hypot(fix_pose[0] - dr[0],
                                                         fix_pose[1] - dr[1]), 1),
                             "turned_deg": jnum(wrap180(fix_pose[2] - dr[2]), 1),
                             "calibration_verified": ARENA_FIX_CALIBRATION_VERIFIED,
                             "ts": time.time()}
        caveat = ("" if ARENA_FIX_CALIBRATION_VERIFIED
                  else " — mount yaw and rotation sign are UNVERIFIED, so this "
                       "is precision, not proven accuracy")
        log(f"arena fix ADOPTED at {when}: dead reckoning said "
            f"({dr[0]:.0f}, {dr[1]:.0f})mm h={dr[2]:.0f}deg, fix says "
            f"({fix_pose[0]:.0f}, {fix_pose[1]:.0f})mm h={fix_pose[2]:.0f}deg"
            + caveat)
        return True, "adopted"

    def gyro_alive(self):
        """(alive, note). Has the gyro EVER reported a non-zero rate?

        A MEMS gyro at rest is noisy, not silent: its zero-rate output
        wanders at the LSB. A rate that has been bit-for-bit 0.0 for every
        sample since boot is not a still rover, it is an absent sensor —
        measured 2026-08-05, all three axes zero across 251 samples while
        the accelerometer read gravity with normal noise.

        This is the sensor `pose()` takes its HEADING from and the one
        `_turn` measures against, so when it is dead every turn reports
        exactly 0 degrees and the heading in telemetry can never change.
        Reported, never enforced — see this patch's docstring.
        """
        with self.lock:
            n = self._imu_n
            nz = self._imu_nonzero_n
        if n < 20:
            return None, f"only {n} /imu samples so far — too few to judge"
        if nz == 0:
            return False, (f"angular_velocity.z has been EXACTLY 0.0 for all "
                           f"{n} /imu samples: the gyro is not being "
                           "populated. Heading cannot change, every turn will "
                           "measure 0deg and stall out after "
                           f"{TURN_STALL_CHECK_S:.1f}s with the heading "
                           "destroyed. A straight run with no turns is "
                           "unaffected. Power-cycle the board to re-init the "
                           "IMU, then re-check before arming.")
        return True, f"{nz}/{n} /imu samples carry a non-zero rate"

    def yaw(self):
        with self.lock:
            return self.yaw_int

    def board_yaw_deg(self):
        """The board's fused absolute yaw in degrees, or None if never seen.

        Returns the LAST value whatever its age. Age is a separate question
        from value, and the two callers want different answers: a turn already
        in flight wants the last known attitude so it can still measure and
        record the rotation it performed, while the dead-attitude guard wants
        the age and acts on it. Blending the two here -- returning None once
        stale -- would leave a segment that lost its sensor mid-turn recording
        `measured = 0` for real rotation, which is precisely the failure the
        retrace cannot survive.
        """
        with self.lock:
            return self.board_yaw

    def board_yaw_age_s(self):
        """Seconds since the last /board_yaw, or None if it has never come."""
        with self.lock:
            if self.board_yaw is None:
                return None
            return time.monotonic() - self.board_yaw_last

    def board_yaw_alive(self, max_age_s=None):
        """(ok, note) — is the fused yaw a reference a turn may still close on?

        Three separate ways for an absolute attitude source to be useless, and
        each is reported by name because they need different remedies: never
        published at all (the bridge is not publishing the topic), gone quiet
        (the serial link stalled), and frozen (the topic is alive and the
        NUMBER is dead, which is the one a value check can never catch and the
        one that would spin a duty turn until the segment timeout).
        """
        max_age = BOARD_YAW_STALE_S if max_age_s is None else max_age_s
        with self.lock:
            v, t, live = self.board_yaw, self.board_yaw_last, self.board_yaw_live
        if v is None:
            return False, ("/board_yaw has never arrived -- the board's fused "
                           "absolute yaw is not being published at all")
        age = time.monotonic() - t
        if age > max_age:
            return False, (f"/board_yaw last arrived {age:.1f}s ago "
                           f"(> {max_age:.1f}s); the fused yaw has stopped")
        if live is False:
            return False, ("/board_yaw_live is FALSE -- the bridge has seen the "
                           "yaw value bit-identical for over 3.0s, so the "
                           "source is frozen rather than the rover being still")
        return True, (f"/board_yaw {v:+.1f}deg, {age:.2f}s old"
                      + ("" if live else ", /board_yaw_live not published"))

    def link_ok(self):
        with self.lock:
            return (self.odom_x is not None
                    and (time.monotonic() - self.odom_last) < ROS_DEAD_S)

    def battery_v(self):
        with self.lock:
            return None if self.battery_raw is None else self.battery_raw / 10.0

    def lidar_fresh(self):
        with self.lock:
            return self.lidar is not None and (time.monotonic() - self.lidar_last) < LIDAR_STALE_S

    def clearance_mm(self, reverse=False, any_bearing=False):
        """Nearest obstacle in the direction of travel, or None if blind."""
        with self.lock:
            if self.lidar is None or (time.monotonic() - self.lidar_last) >= LIDAR_STALE_S:
                return None
            ranges = self.lidar.get("ranges_m") or []
            rmax = float(self.lidar.get("range_max_m") or 6.0)
        if any_bearing:
            return min_clearance_mm(ranges, range_max_m=rmax)
        return front_clearance_mm(ranges, reverse=reverse, range_max_m=rmax)

    def foreign_writer(self):
        """True when /cmd_vel carries more traffic than this node produced.

        Counted over a window rather than matched per-message: at 20 Hz our own
        publications are 50 ms apart, so any timestamp-matching scheme would
        happily adopt a stranger's message as one of ours. Counting cannot be
        fooled that way.
        """
        now = time.monotonic()
        win = 2.0
        rx = sum(1 for t in self._rx_times if now - t <= win)
        tx = sum(1 for t in self._pub_times if now - t <= win)
        return rx > tx + FOREIGN_ABORT_MARGIN

    # ------------------------------------------------------------- the wire
    def publish(self, vx_real, wz_real):
        """The ONLY place a non-zero Twist leaves this process.

        The halt latch is honoured HERE rather than at the call sites, so a
        `stop` that lands between a worker's abort check and its publish still
        cannot put motion on the wire. There is no ramp: ramping through speeds
        the firmware cannot express is fiction (see the docstring), so the
        setpoint is commanded directly and stopping means commanding exactly 0.

        THE MIRRORED MOTOR LAYOUT IS CORRECTED HERE AND NOWHERE ELSE. Every
        caller — the turn primitive, the heading hold inside a drive, any future
        one — passes a yaw rate in the ARENA's sense (positive = CCW), and
        TURN_WIRE_SIGN converts it to whatever the rewired chassis currently
        means by positive. One place, so the two can never disagree, and so
        re-measuring the polarity is one constant rather than an audit.
        """
        try:
            if self.halt.is_set() or self.shutdown.is_set():
                vx_real = wz_real = 0.0
            # Last-line clamps, in real units, after every decision above.
            vx = clamp(float(vx_real), -HARD_MAX_LIN_MPS, HARD_MAX_LIN_MPS)
            wz = clamp(float(wz_real), -HARD_MAX_ANG_RADPS, HARD_MAX_ANG_RADPS)
            t = Twist()
            t.linear.x = float(to_cmd(vx))
            t.linear.y = 0.0
            t.linear.z = 0.0
            t.angular.x = 0.0
            t.angular.y = 0.0
            t.angular.z = float(to_cmd_ang(wz) * TURN_WIRE_SIGN)
            self.pub_cmd.publish(t)
            self._pub_times.append(time.monotonic())
            # Anything non-zero means the rover is no longer at rest, and an
            # arena fix taken from here on describes where it WAS. Reset the
            # stillness clock at the point the command leaves, not at the point
            # a worker believes it has stopped.
            if vx != 0.0 or wz != 0.0:
                self.still_since = time.monotonic()
        except Exception as e:
            log(f"cmd_vel publish failed {e}")

    def publish_duty(self, m1, m2, m3, m4):
        """The ONLY place a non-zero RAW DUTY leaves this process.

        The halt latch is honoured HERE, for the same reason `publish` honours
        it here: a `stop` landing between a worker's abort check and its write
        must not be able to put motion on the wire.

        NO SIGN TRANSFORM IS APPLIED. Unlike `publish`, which converts an
        arena-sense yaw rate through TURN_WIRE_SIGN, the caller has already
        built these four numbers out of DUTY_FORWARD_SIGN and DUTY_TURN_SIGN.
        The bridge passes them through unchanged, so this is the wire.

        THE PER-ELEMENT CLAMP IS NOT COSMETIC. The bridge refuses the entire
        message and ZEROES the wire if any element exceeds its MAX_DUTY, so a
        power of 40 plus a correction of 6 would not merely be trimmed -- it
        would stop the rover mid-crawl and log a refusal.
        """
        try:
            if self.halt.is_set() or self.shutdown.is_set():
                m1 = m2 = m3 = m4 = 0
            d = [int(clamp(float(v), -DUTY_MAX, DUTY_MAX))
                 for v in (m1, m2, m3, m4)]
            msg = Int32MultiArray()
            msg.data = d
            self.pub_duty.publish(msg)
            if any(v != 0 for v in d):
                self.still_since = time.monotonic()
        except Exception as e:
            log(f"cmd_duty publish failed {e}")

    def stop_duty(self, n=3):
        """Zero the duty wire. Safe from any state, like `stop_wire`."""
        for _ in range(max(1, n)):
            try:
                msg = Int32MultiArray()
                msg.data = [0, 0, 0, 0]
                self.pub_duty.publish(msg)
            except Exception:
                pass
            time.sleep(0.02)

    def stop_wire(self, n=3):
        """Command a dead stop. A zero Twist is the one message that is always
        safe to send from any process in any state, so this never checks
        ownership of the wire and never gives up on an exception."""
        for _ in range(max(1, n)):
            try:
                t = Twist()
                self.pub_cmd.publish(t)
                self._pub_times.append(time.monotonic())
            except Exception:
                pass
            # BOTH WIRES. The board takes motion from /cmd_vel OR /cmd_duty,
            # last writer wins, so a stop that zeroed only one of them would
            # leave a crawl coasting until the bridge deadman caught it.
            try:
                z = Int32MultiArray()
                z.data = [0, 0, 0, 0]
                self.pub_duty.publish(z)
            except Exception:
                pass
            time.sleep(0.02)

    # ---------------------------------------------------------- telemetry
    def _telemetry_tick(self):
        try:
            st = self.state
            active = st.phase not in ("idle",)
            if not active and (time.monotonic() - st.last_idle_pub) < IDLE_TELEM_S:
                return
            if not active:
                st.last_idle_pub = time.monotonic()
            self.bus.publish("telemetry/mission", self.snapshot())
        except Exception as e:
            log(f"telemetry error {e}")

    def snapshot(self):
        st = self.state
        p = self.pose()
        with self.lock:
            src = self.odom_source
        out = {
            "mission": st.name,
            "backend": st.backend,
            "phase": st.phase,
            "segment_i": st.segment_i,
            "segments_n": st.segments_n,
            "segment_kind": st.segment_kind,
            # Route progress. `leg_label` names the CORNER rather than a number
            # so an operator reading the card cannot mistake which zone the
            # rover is at (see TARGET_LABEL).
            "leg_i": st.leg_i,
            "legs_n": st.legs_n,
            "leg": st.leg_name,
            "leg_label": TARGET_LABEL.get(st.leg_name) if st.leg_name else None,
            "distance_remaining_mm": jnum(st.distance_remaining_mm, 1),
            "distance_travelled_mm": jnum(st.distance_travelled_mm, 1),
            "eta_s": jnum(st.eta_s, 1),
            "elapsed_s": jnum(st.elapsed(), 2),
            "target": ({"x_mm": jnum(st.target[0], 1), "y_mm": jnum(st.target[1], 1)}
                       if st.target else None),
            "pose_assumed": bool(self.anchor.assumed),
            # WHICH LOCALISATION THIS POSE CAME FROM. Two named states, never a
            # blend: `deadreckon` (anchor is the assumed start pose) or
            # `slam_anchored` (anchor was re-established from a map->odom fix at
            # rest, dead reckoning since). `pose_fix_age_s` says how long since.
            "pose_source": self.pose_source(),
            "pose_fix_age_s": jnum(self.fix_age_s(), 1),
            "pose_anchor": self.anchor.source,
            "fix_note": st.fix_note,
            # The arm latch lives on the runner, but an operator watching the
            # dashboard needs to see it beside the mission state rather than
            # having to remember whether the last ack armed or disarmed.
            "armed": (self.runner.armed() if self.runner else None),
            "arm_required": REQUIRE_ARM,
            "odom_source": src,
            "link_ok": self.link_ok(),
            "batt_v": jnum(self.battery_v(), 1),
            "front_mm": jnum(self.clearance_mm(reverse=st.reversing), 0),
            "lidar_ok": self.lidar_fresh(),
            "gyro_ok": self.gyro_alive()[0],
            # Additive: what the planner can currently see. `cells` is what A*
            # would treat as obstacles right now, so an operator can tell an
            # empty grid apart from a blocked one without reading a log.
            "planner": PLANNER,
            "occupancy": (self.occ.stats() if self.occ is not None else None),
        }
        # Pose fields are OMITTED, not zero-filled, when there is no odometry.
        # A consumer that sees 0,0 cannot tell it apart from a real corner.
        if p:
            out["x_mm"] = jnum(p[0], 1)
            out["y_mm"] = jnum(p[1], 1)
            out["heading_deg"] = jnum(p[2], 1)
        return out


@dataclass
class MissionState:
    """Everything the telemetry tick needs, written only by the worker."""
    name: str = None
    backend: str = None
    phase: str = "idle"          # idle|planning|outbound|docking|hold|return|reface|aborting
    segment_i: int = 0
    segments_n: int = 0
    segment_kind: str = None
    # Which leg of a multi-leg route is being driven. A single-target mission is
    # leg 1 of 1, so these are always meaningful and never need a None check.
    leg_i: int = 0
    legs_n: int = 0
    leg_name: str = None
    leg_segment_i: int = 0       # reset per leg; the budget is measured on it
    leg_budget: int = MAX_SEGMENTS
    distance_remaining_mm: float = 0.0
    distance_travelled_mm: float = 0.0
    eta_s: float = 0.0
    target: tuple = None
    started: float = 0.0
    driving: bool = False        # commanded non-zero right now
    reversing: bool = False      # ...and in reverse, so the guard swaps cones
    fix_note: str = None         # what the last stop-and-fix attempt did, or why
                                 # it did nothing — surfaced so a correction that
                                 # silently stops firing still says so
    pose_source: str = POSE_DEADRECKON   # never a blend of the two; see
                                         # MissionNode.pose_source()
    last_idle_pub: float = 0.0

    def elapsed(self):
        return 0.0 if not self.started else (time.monotonic() - self.started)


class MissionAbort(Exception):
    """Raised out of any depth of the worker; carries the operator-facing reason."""

    def __init__(self, reason):
        super().__init__(reason)
        self.reason = reason


class ObstacleDetour(MissionAbort):
    """An obstacle that MIGHT be routed around instead of aborted on.

    A SUBCLASS OF MissionAbort, and that is the safety argument in one line:
    every `except MissionAbort` already in this file catches it, so anywhere
    that does not know about detours -- and any future code that forgets --
    degrades to exactly the abort this rover has always done, with the same
    ABORT_OBSTACLE string in front of the same reason. Rerouting is opt-in at
    the one place that opts in (`_drive_to`); aborting is what happens
    everywhere else, including if the planner is switched off mid-flight.

    It is raised ONLY while `MissionRunner.detour_armed()` is true, which is
    only around a segment `_drive_to` is prepared to replan after.
    """


# ================================================================ BACKENDS
class DeadReckonBackend:
    """Turn-then-drive segments with a retrace return. THE DEFAULT.

    Every primitive here follows the same three-beat rhythm, which is the whole
    reason the prior code measured 0.6 % and +/-1-4 deg:

        command at a speed the firmware can hold
        -> cut early and coast
        -> STOP, settle, and MEASURE what actually happened.

    The measurement is not decoration. It is what the retrace inverts, so an
    unmeasured segment is a segment whose error goes home with the rover.
    """

    name = "deadreckon"

    def __init__(self, node, runner):
        self.node = node
        self.runner = runner

    def available(self):
        return True, ""

    # -- primitives --------------------------------------------------------
    def run_segment(self, seg):
        if seg.kind == "turn":
            return self._turn(seg)
        return self._drive(seg)

    def _turn(self, seg):
        # THE ONLY PLACE A TURN PRIMITIVE EXISTS, AND ONLY A TURN REACHES IT.
        # A drive holds heading with a trim and nothing else; if a drive ever
        # arrives here, something built the wrong Segment and the rover must
        # not perform the rotation to find out.
        if seg.kind != "turn":
            raise MissionAbort(
                f"{ABORT_DRIVE_TURN}: _turn was handed a {seg.kind!r} segment. "
                f"A drive's rotation budget is {DRIVE_ROTATION_BUDGET_DEG:.0f} "
                "degrees -- it may trim its heading, never rotate on purpose.")
        node, runner = self.node, self.runner
        t0 = time.monotonic()
        yaw0 = node.yaw()
        # ------------------------------ WHICH ATTITUDE THIS TURN CLOSES ON
        # MEASURED 2026-08-14: a turn asked 38.7deg, the integrated /imu
        # angular_velocity.z recorded `measured` = 36.0deg AFTER the settle,
        # and the operator watched the chassis rotate approximately 145deg. The
        # gyro integral UNDER-READS TRUE ROTATION BY ROUGHLY 4x, and because
        # every guard in the loop below reads the SAME number, all of them fail
        # together: the coast never cuts in time, the rotation-overrun budget
        # can never be exceeded, the wrong-way threshold is four times harder
        # to reach, and `seg.measured` -- the number the RETRACE REPLAYS -- is
        # four times too small, so the rover comes home pointing wrong with a
        # log that looks clean.
        #
        # /board_yaw is the board's FUSED ABSOLUTE yaw in degrees. A turn is a
        # difference of two readings of it, so its scale cancels exactly and no
        # calibration is possible to get wrong. BOARD_YAW_SIGN carries the one
        # thing still unmeasured -- whether the board counts CCW positive as
        # this file's arena does -- as a constant rather than an assumption.
        use_board_yaw = (TURN_REF == "board_yaw")
        byaw0 = node.board_yaw_deg()
        if use_board_yaw and byaw0 is None:
            # Belt and braces: the mission preflight already refuses a route
            # containing a turn when /board_yaw has never arrived. Reaching
            # here means the topic died between acceptance and this segment,
            # and the answer is still to refuse rather than to quietly fall
            # back onto a sensor known to read a quarter of the truth.
            raise MissionAbort(
                f"{ABORT_TURN_ATTITUDE_DEAD}: FPMS_MISSION_TURN_REF is "
                "'board_yaw' but /board_yaw has never arrived, so this turn "
                "has no trustworthy attitude reference. The /imu gyro integral "
                "is NOT an acceptable substitute -- it under-reads true "
                "rotation by ~4x (38.7deg asked, 36.0deg measured, ~145deg "
                "observed 2026-08-14). Fix the bridge, or set "
                "FPMS_MISSION_TURN_REF=gyro deliberately.")

        def rotated_rad():
            """Signed rotation since this segment started, in RADIANS.

            WRAP-SAFE BY CONSTRUCTION on the board-yaw path: the board publishes
            an absolute heading, so 359 -> 1 is +2deg of real rotation and must
            never read as -358. `((d + 180) % 360) - 180` is the shortest signed
            arc and gives that. Python's `%` returns a non-negative result for a
            positive modulus, so this is correct for negative `d` too, which a
            C-style remainder would not be.

            The gyro branch is the OLD PATH, unchanged: `yaw_int` is deliberately
            continuous and NOT wrapped, so a turn past 180deg still differences
            correctly there. Selected only by FPMS_MISSION_TURN_REF=gyro.
            """
            if use_board_yaw:
                b = node.board_yaw_deg()
                if b is None:
                    return None
                d = ((b - byaw0 + 180.0) % 360.0) - 180.0
                return math.radians(BOARD_YAW_SIGN * d)
            return node.yaw() - yaw0

        target_rad = math.radians(seg.target)
        sign = 1.0 if seg.target >= 0 else -1.0
        # THE COAST TRICK: stop driving at 93 % of the requested angle and let
        # momentum carry the rest. Driving all the way to the target overshoots
        # by however much the chassis carries, every time, in the same direction
        # — which is a bias, and a bias is the one error a retrace cannot cancel
        # because it appears identically on the way back.
        stop_at = abs(target_rad) * TURN_COAST_FACTOR
        timeout = segment_timeout_s(seg)
        reason = "done"

        # A turn shorter than the chassis can express is a planning bug, not a
        # small turn: it would command a burst too short to move and the stall
        # detector would then abort the mission blaming the firmware.
        if not min_pulse_ok("turn", seg.target):
            raise MissionAbort(
                f"turn of {seg.target:+.1f}deg is below MIN_TURN_DEG "
                f"({MIN_TURN_DEG:.1f}) — shorter than the {MIN_PULSE_S:.2f}s "
                "pulse this firmware needs to move at all")

        # FIXED 2026-08-03: _turn referenced `cap` in its abort ladder but never
        # bound it — only _drive did. Any turn that survived long enough to reach
        # the burst-cap check died with `NameError: name 'cap' is not defined`,
        # aborting the mission from inside the worker. It killed an otherwise
        # complete M2 run during the final reface, after outbound, dock, hold and
        # return had all succeeded.
        cap = burst_cap_s(seg)

        # ------------------------------------------- WHICH WIRE THIS TURN USES
        # RAW DUTY, golden `_p5_navdrive._spin`, with the velocity turn kept
        # behind FPMS_MISSION_DUTY_TURN=0. EVERYTHING ELSE IN THIS METHOD IS
        # UNTOUCHED and shared by both wires -- the coast, the wrong-way guard,
        # the stall check, the settle and the measurement -- so changing wires
        # cannot change what a turn MEANS, only how it is commanded.
        #
        # THE SIGN GOES THROUGH TURN_WIRE_SIGN AND NOTHING ELSE. Golden is
        # `d = (1 if deg>0 else -1) * TURN_SIGN`, and TURN_SIGN is this file's
        # TURN_WIRE_SIGN -- the very constant `MissionNode.publish` applies to
        # angular.z on the velocity path. So both wires take seg.target in the
        # ARENA sense (positive = CCW), both are re-pointed by one flip of
        # FPMS_MISSION_TURN_WIRE_SIGN, and the wrong-way abort below can go on
        # naming that constant as the remedy without lying about which path
        # ran. Nothing here hard-codes a direction. The cross-check against the
        # crawl's own duty steering is done once at import; see TURN_DUTY.
        duty_turn = bool(DUTY_TURN)
        # Golden: if d>0: set_motor(-pw,-pw,+pw,+pw) else (+pw,+pw,-pw,-pw) --
        # which is exactly the p=0 case of the crawl's [p-c, p-c, p+c, p+c].
        turn_d = 1 if (sign * TURN_WIRE_SIGN) >= 0 else -1
        tpw = int(round(clamp(TURN_DUTY, 0.0, DUTY_MAX)))
        turn_duty_cmd = (-turn_d * tpw, -turn_d * tpw, turn_d * tpw, turn_d * tpw)
        # Last time the gyro reported REAL rotation. Starts at t0, so the dead
        # gyro guard below gives the spin TURN_GYRO_DEAD_S to get going before
        # it can fire.
        gyro_live_t = t0
        yaw_moved_t = t0
        b_last = node.board_yaw_deg() if use_board_yaw else None
        # Filled in by the dead-attitude guard so the abort can say WHICH of the
        # three ways an absolute yaw can be useless actually happened -- never
        # published, gone quiet, or frozen. Bound here rather than inside the
        # loop for the same reason `cap` now is: this method's abort ladder used
        # to reference a name only one branch created, and every turn that got
        # that far died with a NameError from inside the worker.
        attitude_note = None

        node.state.driving = True
        node.state.reversing = False
        detour_reason = None
        try:
            while True:
                try:
                    runner.check_abort(turning=True)
                except ObstacleDetour as det:
                    # THE ONE GUARD THIS SEGMENT DOES NOT DIE ON -- and only
                    # while `_drive_to` has armed a replan. BREAKING rather than
                    # unwinding is what keeps the detour honest: the segment
                    # still coasts, still settles and still MEASURES, so the
                    # rotation that really happened is recorded and the retrace
                    # can give it back. Letting the exception fly from here, as
                    # every other guard does, would leave real rotation with
                    # `measured = 0` and the rover would come home pointing that
                    # much wrong with nothing in the log to explain it.
                    detour_reason = det.reason
                    reason = det.reason
                    break
                now = time.monotonic()
                # SIGNED, not abs(). With `abs` a turn driven the WRONG WAY
                # reaches the target magnitude just as happily as a correct one,
                # stops, records the opposite angle and carries on — which is
                # exactly the failure the mirrored motor layout produces, and it
                # would look like a successful turn in every log.
                r_now = rotated_rad()
                if r_now is None:
                    # Only reachable if /board_yaw vanished entirely mid-turn.
                    reason = ABORT_TURN_ATTITUDE_DEAD
                    break
                turned = sign * r_now
                if turned >= stop_at:
                    break
                # NEVER ROTATE PAST WHAT WAS ASKED. The coast is supposed to cut
                # the drive at TURN_COAST_FACTOR of the target. Being past the
                # FULL target by more than the correction tolerance means the
                # stop condition is not working -- a latched wire, a target of
                # the wrong sign, a gyro that has stopped advancing -- and the
                # answer is to stop the wheels, not to keep turning and explain
                # it in the measurement afterwards.
                if (math.degrees(abs(turned))
                        > abs(float(seg.target)) + ROTATION_BUDGET_DEG):
                    reason = ABORT_ROT_OVERRUN
                    break
                # A DEAD ATTITUDE REFERENCE SPINS FOREVER. This loop closes
                # on an attitude signal, so a signal that has stopped advancing
                # never reaches the coast point and only the segment timeout is
                # left holding a duty wire that has no ramp. Checked ONLY while
                # duty is commanded, so a still rover parked between segments
                # can never trip it.
                #
                # ON THE BOARD-YAW PATH the test is liveness of the SOURCE, not
                # a magnitude: a fused absolute yaw that is not changing is
                # exactly what a stationary rover looks like, so no threshold on
                # the value can tell "parked" from "frozen". /board_yaw_live is
                # the bridge's own answer to that (FALSE once the value has been
                # bit-identical for >3.0s), and arrival age catches the other
                # failure, the topic going quiet altogether.
                if duty_turn:
                    if use_board_yaw:
                        # The topic going quiet altogether is a real fault at
                        # any time, parked or not, so it is still checked first.
                        b_age = node.board_yaw_age_s()
                        b_now = node.board_yaw_deg()
                        if b_now is None or b_age is None                                 or b_age > BOARD_YAW_STALE_S:
                            attitude_note = (
                                "/board_yaw has not arrived for %s (limit "
                                "%.1fs) -- the topic is quiet, not the rover"
                                % ("ever" if b_age is None
                                   else "%.1fs" % b_age, BOARD_YAW_STALE_S))
                            reason = ABORT_TURN_ATTITUDE_DEAD
                            break
                        # RESPONSE. Not /board_yaw_live -- see the constants.
                        if b_last is None or abs(_shortest_deg(b_now, b_last))                                 >= TURN_ATTITUDE_MIN_STEP_DEG:
                            b_last = b_now
                            yaw_moved_t = now
                        elif now - yaw_moved_t > TURN_ATTITUDE_DEAD_S:
                            attitude_note = (
                                "/board_yaw has not moved %.3fdeg in %.1fs of "
                                "commanded turn duty (it reads %+.3fdeg): the "
                                "fused yaw is frozen or the chassis is not "
                                "rotating at all"
                                % (TURN_ATTITUDE_MIN_STEP_DEG,
                                   now - yaw_moved_t, b_now))
                            reason = ABORT_TURN_ATTITUDE_DEAD
                            break
                    elif abs(float(getattr(node, "gyro_z", 0.0) or 0.0)) \
                            >= TURN_GYRO_MIN_RADPS:
                        gyro_live_t = now
                    elif now - gyro_live_t > TURN_GYRO_DEAD_S:
                        reason = ABORT_TURN_GYRO_DEAD
                        break
                if turned <= -math.radians(TURN_WRONG_WAY_DEG):
                    # See TURN_WIRE_SIGN. Its value is derived from the rewiring,
                    # not measured, so this is the check that makes a wrong guess
                    # cost one twitch instead of a mission.
                    reason = ABORT_TURN_SIGN
                    break
                if cap is not None and now - t0 > cap:
                    # Sensor-independent. If this fires, something upstream is
                    # lying — distance, heading or both — and the only safe
                    # action is to stop the wheels and say so.
                    reason = ABORT_BURST_CAP
                    break
                if now - t0 > timeout:
                    reason = ABORT_SEG_TIMEOUT
                    break
                if (now - t0 > TURN_STALL_CHECK_S
                        and abs(math.degrees(turned)) < TURN_STALL_MIN_DEG):
                    # Commanded but not rotating: the firmware dead zone ate the
                    # setpoint. Continuing to command it only stores up a lurch.
                    reason = ABORT_STALL
                    break
                if duty_turn:
                    # No ramp, no PID, no dead zone to fall into: these four
                    # numbers ARE the wire. Closed on the same integrated /imu
                    # gyro the velocity turn closes on (`node.yaw()` above, the
                    # /imu angular_velocity.z integral), so `turned`, the coast
                    # at TURN_COAST_FACTOR, the wrong-way guard and `measured`
                    # all keep meaning precisely what they meant. CONTROL_DT is
                    # 1/20 s, which is golden's own _HZ.
                    node.publish_duty(*turn_duty_cmd)
                else:
                    node.publish(0.0, sign * TURN_RADPS)
                time.sleep(CONTROL_DT)
        finally:
            # THE DUTY WIRE FIRST, and unconditionally. `_drive_crawl` gives
            # the reason -- the path that raised the duty is the path that must
            # zero it, not a zero Twist landing on a last-writer-wins bridge as
            # a side effect -- and a turn that ran on velocity loses nothing by
            # writing four zeros it had never raised.
            node.stop_duty(3)
            node.publish(0.0, 0.0)
            node.state.driving = False

        # Coast, then measure. The settle is polled rather than slept so a stop
        # still lands inside it, and it is LONGER after a big turn because a big
        # turn coasts further (phase6_latest.py waited an extra 0.6 s past 45 deg).
        # The obstacle guard is muted for this settle when a detour is
        # possible, and that is safe for one reason only: the wheels are
        # commanded EXACTLY zero throughout a settle (`settle` publishes 0,0
        # every tick), so a stop-distance guard has nothing left to prevent. It
        # buys the measurement below; the very next check re-arms it.
        runner.settle(turn_settle_s(seg.target),
                      ignore_obstacle=(detour_reason is not None
                                       or runner.detour_armed()))
        # THE MEASUREMENT THE RETRACE REPLAYS, and therefore the single most
        # consequential number this method produces. It is now the SAME
        # board-yaw delta the coast, the overrun abort and the wrong-way abort
        # closed on, so a turn cannot be judged by one quantity and recorded as
        # another. Under the gyro it was recorded ~4x small (38.7deg asked,
        # 36.0deg recorded, ~145deg actually performed), which the retrace then
        # dutifully gave back as ~36deg and left the rover facing nowhere near
        # its start heading.
        r_fin = rotated_rad()
        seg.measured = math.degrees(r_fin if r_fin is not None
                                    else (node.yaw() - yaw0))
        seg.elapsed_s = time.monotonic() - t0
        seg.reason = reason
        if reason == ABORT_TURN_SIGN:
            raise MissionAbort(
                f"{ABORT_TURN_SIGN}: asked {seg.target:+.1f}deg, the rover "
                f"rotated {seg.measured:+.1f}deg — the OPPOSITE way. The motor "
                "layout was mirrored on 2026-08-01 (M1/M2 are now the right "
                f"side), so TURN_WIRE_SIGN={TURN_WIRE_SIGN:+d} is wrong for this "
                "chassis. Set FPMS_MISSION_TURN_WIRE_SIGN="
                f"{-TURN_WIRE_SIGN:+d} in /etc/fpms/config.env and re-run.")
        if reason == ABORT_TURN_ATTITUDE_DEAD:
            # MEASURED FIRST, RAISED SECOND, as the ladder below does: the
            # rotation that really happened is already recorded above, so the
            # retrace can give it back even though the reference that measured
            # it has since died.
            raise MissionAbort(
                f"{ABORT_TURN_ATTITUDE_DEAD}: {attitude_note or 'no detail'} "
                f"(turn asked {seg.target:+.1f}deg, measured "
                f"{seg.measured:+.1f}deg). Turns close on /board_yaw because "
                "the /imu gyro integral under-reads true rotation by ~4x "
                "(38.7deg asked, 36.0deg measured, ~145deg observed "
                "2026-08-14), so a turn is stopped rather than continued on "
                "the sensor that lies.")
        if reason in (ABORT_SEG_TIMEOUT, ABORT_STALL, ABORT_ROT_OVERRUN,
                      ABORT_TURN_GYRO_DEAD):
            # MEASURED FIRST, RAISED SECOND -- every one of these stops the
            # wheels, settles and records the rotation that really happened, so
            # the retrace can still give it back.
            raise MissionAbort(f"{reason} (turn asked {seg.target:+.1f}deg, "
                               f"measured {seg.measured:+.1f}deg)")
        # LAST, deliberately: a wrong-way turn or a stall is a fault and wins
        # over a detour. The segment is fully recorded by this point, so
        # whichever way the caller goes, history is intact.
        if detour_reason:
            raise ObstacleDetour(detour_reason)
        return seg

    def _drive(self, seg):
        # A DRIVE'S ROTATION BUDGET IS ZERO. Both drive paths hold heading with
        # a TRIM -- the clamped yaw rate here, the +/-CRAWL_CORR_MAX duty counts
        # in `_drive_crawl` -- and neither can reach `_turn` from inside this
        # method. This assertion is the statement of that, checked rather than
        # documented, so "a drive never turns" is a property of the code.
        if seg.kind != "drive":
            raise MissionAbort(
                f"{ABORT_DRIVE_TURN}: _drive was handed a {seg.kind!r} segment")
        # A CRAWL SEGMENT TAKES THE OTHER WIRE ENTIRELY. Nothing below this
        # line changed: the velocity path is the one that drove every mission
        # so far and stays byte-for-byte what it was.
        if getattr(seg, "crawl", False) and DUTY_CRAWL:
            if self.node.ticks_fresh():
                return self._drive_crawl(seg)
            # SAY IT OUT LOUD. Falling back silently would leave the operator
            # watching the old ramp-limited burst and wondering why the crawl
            # did nothing.
            log("crawl requested but /wheel_ticks is stale -- falling back to "
                "the /cmd_vel path for this segment")
        node, runner = self.node, self.runner
        t0 = time.monotonic()
        x0, y0 = node.odom_xy()
        if x0 is None:
            raise MissionAbort(ABORT_LINK)
        # THE DIRECTION THIS SEGMENT IS COMMANDED IN, in the odom position
        # frame, captured ONCE at the start and held. Held rather than
        # re-read so that a heading change during the burst — drift, or the
        # heading hold working — cannot retroactively re-reference a
        # measurement that is already part way through. See
        # `forward_yaw_odom` for why this is the arena projection and why the
        # board's live orientation must not be used.
        fyaw0 = node.forward_yaw_odom()
        if fyaw0 is None:
            raise MissionAbort(ABORT_LINK)
        epoch0 = node.odom_epoch()          # the odom position frame, not yaw
        gyaw0 = node.yaw()                  # for heading hold only
        sign = 1.0 if seg.target >= 0 else -1.0
        reverse = sign < 0
        target_mm = abs(seg.target)
        stop_at = target_mm * DRIVE_COAST_FACTOR
        timeout = segment_timeout_s(seg)
        cap = burst_cap_s(seg)
        speed = DOCK_MPS if seg.dock else CRUISE_MPS
        # The velocity path is the CRUISE. Any forward segment reaching here is
        # not a dock (a dock only lands here if /wheel_ticks went stale and the
        # crawl fell back), so the front cone goes back to full strength.
        if not reverse and not seg.dock:
            runner.arm_front_floor(None)
        reason = "done"
        along = lateral = 0.0

        if not min_pulse_ok("drive", seg.target):
            raise MissionAbort(
                f"drive of {seg.target:+.0f}mm is below MIN_MOVE_MM "
                f"({MIN_MOVE_MM:.0f}) — shorter than the {MIN_PULSE_S:.2f}s "
                "pulse this firmware needs to move at all")

        node.state.driving = True
        node.state.reversing = reverse
        detour_reason = None
        try:
            while True:
                # HAND OVER TO THE DOCK ON THE LIDAR, NOT ONLY ON THE ENCODERS.
                # This is the last cruise of a final approach; once the front
                # range is inside the handover band the rest of the distance
                # belongs to the slow, LiDAR-terminated dock crawl, whatever the
                # encoders believe. Ending here is a NORMAL completion: the
                # segment measures itself as usual and `_drive_to` plans the
                # dock next. It also keeps the cruise clear of FRONT_STOP_MM,
                # which is what aborted the 2026-08-13 runs mid-cruise.
                if not reverse and seg.approach and not seg.dock:
                    front = node.clearance_mm(reverse=False)
                    if front is not None and front <= DOCK_LIDAR_ARM_MM:
                        seg.handover = True
                        reason = (f"handover to the dock at {front:.0f}mm "
                                  f"front (band {DOCK_LIDAR_ARM_MM:.0f}mm)")
                        break
                try:
                    runner.check_abort(reverse=reverse)
                except ObstacleDetour as det:
                    # See `_turn` for why this breaks instead of unwinding: the
                    # segment must MEASURE what it did before anyone reroutes,
                    # or up to MAX_LEG_MM of real travel goes unrecorded and the
                    # retrace cannot give it back.
                    detour_reason = det.reason
                    reason = det.reason
                    break
                now = time.monotonic()
                along, lateral = self._displacement(x0, y0, fyaw0)
                # THE MINIMUM PULSE IS A FLOOR ON TIME, NOT ONLY ON DISTANCE. The
                # firmware is converging a PID onto a velocity setpoint; cutting
                # the burst early because the coast target was met on a noisy
                # early sample leaves it having never converged, and the rover
                # does not move. Planning guarantees every segment is at least
                # this long, so holding for it can never overshoot a segment that
                # was legitimately shorter.
                if now - t0 >= MIN_PULSE_S and sign * along >= stop_at:
                    break
                # THE SENSOR-INDEPENDENT CEILING. `cap` has been bound here
                # since 2026-08-03 and never read, which left ABORT_BURST_CAP
                # unreachable from the whole file: this is the only caller
                # `burst_cap_s` returns a number to, and `_turn`, which does
                # have the check, only ever receives None from it. So the guard
                # written specifically to "survive the sensors being wrong" was
                # dead on the day the sensors were wrong.
                #
                # It reads NO odometry, which is the entire point: garbage
                # odometry silently disables every other distance limit. At
                # FULL_DUTY_MPS a 300 mm leg is capped at 0.74 s; the 2026-08-04
                # run had only `segment_timeout_s` (derived from CRUISE_MPS, a
                # setpoint this firmware discards) and ran ~3 s for ~2 m.
                if cap is not None and now - t0 > cap:
                    reason = ABORT_BURST_CAP
                    break
                # THE ODOM POSITION FRAME ITSELF BROKE — the board restarted its
                # odometry, so x0/y0 refer to an origin that no longer exists and
                # the displacement is the whole distance from it. Not a tolerance
                # and not recoverable. This is now a BACKSTOP: since 2026-08-05
                # the board merely starting to publish a real quaternion no longer
                # bumps the epoch, because nothing in the measurement reads it.
                if node.odom_epoch() != epoch0:
                    reason = ABORT_ODOM_FRAME
                    break
                if now - t0 > timeout:
                    reason = ABORT_SEG_TIMEOUT
                    break
                if now - t0 > STALL_CHECK_S and abs(along) < STALL_MIN_MM:
                    reason = ABORT_STALL
                    break
                # Heading hold, in the ARENA's sense of positive — publish()
                # applies TURN_WIRE_SIGN. Getting that sign wrong here is worse
                # than getting a turn wrong: a heading hold with inverted
                # polarity is POSITIVE FEEDBACK and the rover spirals while every
                # number in the log stays plausible.
                err = wrap_pi(gyaw0 - node.yaw())
                wz = clamp(HEADING_KP * err, -HEADING_CORR_MAX_RADPS,
                           HEADING_CORR_MAX_RADPS)
                node.publish(sign * speed, wz)
                time.sleep(CONTROL_DT)
        finally:
            node.publish(0.0, 0.0)
            node.state.driving = False
            node.state.reversing = False

        # FULL STOP between segments. On a chassis that cannot express slow
        # motion this stop is the speed control: it is what makes a sequence of
        # bursts a slow approach instead of a lurch. It is also the window in
        # which an arena fix can be taken, if one is ever published — a fix in
        # motion is worth nothing at 9.83 Hz over MQTT.
        # Muted only while a detour is possible, and only because the wheels
        # are commanded exactly zero for the whole settle -- see `_turn`.
        runner.settle(STOP_SETTLE_S,
                      ignore_obstacle=(detour_reason is not None
                                       or runner.detour_armed()))
        along, lateral = self._displacement(x0, y0, fyaw0)
        seg.measured = along
        seg.lateral_mm = lateral
        seg.elapsed_s = time.monotonic() - t0
        seg.reason = reason
        if reason in (ABORT_SEG_TIMEOUT, ABORT_STALL, ABORT_BURST_CAP,
                      ABORT_ODOM_FRAME):
            raise MissionAbort(f"{reason} (drive asked {seg.target:+.0f}mm, "
                               f"measured {seg.measured:+.0f}mm in "
                               f"{seg.elapsed_s:.2f}s)")
        # LAST: a timeout or a stall is a fault and wins over a detour. The
        # segment is fully measured by now either way.
        if detour_reason:
            raise ObstacleDetour(detour_reason)
        return seg

    def _drive_crawl(self, seg):
        """THE SLOW APPROACH: raw duty, closed on ticks, ended by the LiDAR.

        Golden `_p5_navdrive._fwd`, on this stack's topics:

          * RAW DUTY on /cmd_duty at CRAWL_HZ, so there is no PID and no
            acceleration ramp to hide inside -- the one path on this chassis
            that can actually go slowly;
          * distance from /wheel_ticks differenced and scaled by TICK_MM,
            never from odometry;
          * heading held by the gyro exactly as golden held it:
            c = clamp(drift * KPH, -6, +6) applied as [p-c, p-c, p+c, p+c];
          * FORWARD ONLY: once the encoders say the target is close, the front
            clearance takes over and stops the rover at the stand-off. That is
            golden's `marker.dist <= _stop_at` with the front cone standing in
            for the marker this rover does not have.

        WHAT IS MEASURED IS WHAT WAS CLOSED ON. seg.measured comes from the
        ticks, not from odometry, so the retrace inverts the same quantity the
        outbound leg controlled on and the two cannot disagree about scale.
        The odometry number is logged beside it -- that comparison, run once,
        is what finally settles 6.00 vs 14.8 ticks/mm.

        EVERY GUARD IS STILL HERE. check_abort is polled at the top of every
        tick with the same obstacle/link/battery/timeout/foreign-writer set,
        the burst cap and segment timeout are the same functions (sized for a
        crawl, see burst_cap_s), and the arm gate, /estop and deadman live on
        the bridge and apply to /cmd_duty identically.
        """
        node, runner = self.node, self.runner
        t0 = time.monotonic()
        x0, y0 = node.odom_xy()
        if x0 is None:
            raise MissionAbort(ABORT_LINK)
        fyaw0 = node.forward_yaw_odom()
        if fyaw0 is None:
            raise MissionAbort(ABORT_LINK)
        epoch0 = node.odom_epoch()
        gyaw0 = node.yaw()
        ticks0, _age0 = node.ticks()
        if ticks0 is None:
            raise MissionAbort(ABORT_TICKS + " -- none received at all")
        sign = 1.0 if seg.target >= 0 else -1.0
        reverse = sign < 0
        target_mm = abs(float(seg.target))
        if target_mm < 1.0:
            seg.measured = 0.0
            seg.reason = "skipped: under 1mm"
            return seg
        # Stop a touch early: /wheel_ticks lands at 2 Hz, so the loop learns it
        # has arrived up to half a second late. Golden used the same 0.93.
        stop_at = target_mm * CRAWL_COAST_FACTOR
        timeout = segment_timeout_s(seg)
        cap = burst_cap_s(seg)
        power = CRAWL_RETURN_POWER if seg.retrace else CRAWL_POWER
        dirsign = -1.0 if reverse else 1.0
        # THE ONE PLACE POLARITY IS DECIDED. wire_sign is the sign the duty
        # actually carries on the wire; the heading correction is multiplied by
        # it too, because "subtract from the left pair" steers the opposite way
        # when the pair is being driven the opposite way. Golden did the same
        # thing for reverse only (`c * (1 if not rev else -1)`) because its
        # forward sign was fixed at +1; this generalises it so flipping
        # DUTY_FORWARD_SIGN cannot silently invert the heading hold.
        wire_sign = float(DUTY_FORWARD_SIGN) * dirsign
        # THE DOCK OWNS THE FRONT CONE, AND ONLY THE DOCK. A forward dock
        # segment is driving AT the target: the terminator below is what stops
        # the rover, so the front-cone ABORT drops to DOCK_MIN_CLEAR_MM and
        # stays there as the collision backstop. Any other forward crawl hands
        # the guard straight back. A REVERSE crawl touches nothing -- it is
        # guarded on the rear cone, and the floor stays latched behind it
        # because the rover is still backing away from what it docked against.
        if not reverse:
            runner.arm_front_floor(DOCK_FRONT_LIMIT_MM if seg.dock else None)
        reason = "done"
        detour_reason = None
        dm = 0.0
        lidar_note = ""
        node.state.driving = True
        node.state.reversing = reverse
        try:
            while True:
                # THE TERMINATOR RUNS FIRST, BEFORE check_abort. It used to run
                # at the bottom of the loop, so on the tick where the front
                # range crossed the stand-off the guard had already turned the
                # DOCKING TARGET into ABORT_OBSTACLE and the dock never got a
                # vote. That is the 2026-08-13 failure, twice.
                #
                # ARMED BY WHICHEVER COMES FIRST: the encoders saying the target
                # is close, or the front range itself entering the handover
                # band. Encoder-only arming is the wrong thing to trust alone on
                # a rover whose counts/mm is unresolved.
                if not reverse and seg.dock:
                    front = node.clearance_mm(reverse=False)
                    armed = ((target_mm - dm) <= DOCK_LIDAR_HANDOVER_MM
                             or (front is not None
                                 and front <= DOCK_LIDAR_ARM_MM))
                    if armed and front is not None and front <= DOCK_LIDAR_STOP_MM:
                        lidar_note = (f"lidar stop at {front:.0f}mm "
                                      f"scanner-to-target (stand-off "
                                      f"{DOCK_LIDAR_STOP_MM:.0f}mm)")
                        seg.docked = True
                        reason = "arrived (lidar)"
                        break
                try:
                    runner.check_abort(reverse=reverse)
                except ObstacleDetour as det:
                    # Measured before anyone reroutes -- see `_drive`.
                    detour_reason = det.reason
                    reason = det.reason
                    break
                now = time.monotonic()
                tk, age = node.ticks()
                if tk is None or age > TICKS_STALE_S:
                    # The distance sensor for this loop is GONE. Not a
                    # tolerance: without ticks the crawl has no idea how far
                    # it has come and only the clock would ever stop it.
                    reason = (f"{ABORT_TICKS} ({age:.1f}s old, limit "
                              f"{TICKS_STALE_S:.1f}s)")
                    break
                dm = ticks_distance_mm(ticks0, tk)
                # (the LiDAR terminator now runs at the TOP of this loop, ahead
                # of check_abort -- see the comment there)
                if dm >= stop_at:
                    reason = "done"
                    break
                if cap is not None and now - t0 > cap:
                    reason = ABORT_BURST_CAP
                    break
                if node.odom_epoch() != epoch0:
                    reason = ABORT_ODOM_FRAME
                    break
                if now - t0 > timeout:
                    reason = ABORT_SEG_TIMEOUT
                    break
                if now - t0 > CRAWL_STALL_CHECK_S and dm < STALL_MIN_MM:
                    reason = ABORT_STALL
                    break
                hd = wrap_pi(node.yaw() - gyaw0)
                if abs(hd) > math.radians(CRAWL_RUNAWAY_DEG):
                    reason = (f"{ABORT_CRAWL_HEADING}: {math.degrees(hd):+.0f}"
                              f"deg off the segment heading, past "
                              f"{CRAWL_RUNAWAY_DEG:.0f}deg")
                    break
                # Golden verbatim: hd is the drift SINCE THE SEGMENT STARTED,
                # c is duty counts, and the left pair gets -c while the right
                # pair gets +c.
                c = clamp(hd * CRAWL_KPH, -CRAWL_CORR_MAX, CRAWL_CORR_MAX)
                c = c * float(DUTY_TURN_SIGN) * wire_sign
                p = int(round(wire_sign * power))
                ci = int(round(c))
                node.publish_duty(p - ci, p - ci, p + ci, p + ci)
                node.state.distance_remaining_mm = max(0.0, target_mm - dm)
                time.sleep(CRAWL_DT)
        finally:
            # THE DUTY WIRE FIRST. `settle` below writes zero Twists, and on a
            # last-writer-wins bridge that is also a stop -- but the duty must
            # be zeroed by the path that raised it, not by a side effect.
            node.stop_duty(3)
            node.state.driving = False
            node.state.reversing = False

        runner.settle(STOP_SETTLE_S,
                      ignore_obstacle=(detour_reason is not None
                                       or runner.detour_armed()))
        tk, age = node.ticks()
        if tk is not None and age <= TICKS_STALE_S:
            dm = ticks_distance_mm(ticks0, tk)
        try:
            along, lateral = self._displacement(x0, y0, fyaw0)
        except MissionAbort:
            along, lateral = sign * dm, 0.0
        seg.measured = sign * dm
        seg.lateral_mm = lateral
        seg.elapsed_s = time.monotonic() - t0
        seg.reason = reason
        log(f"crawl {'BWD' if reverse else 'FWD'} asked "
            f"{seg.target:+.0f}mm at duty {int(round(wire_sign * power)):+d} "
            f"-> ticks {seg.measured:+.0f}mm, odom {along:+.0f}mm, "
            f"drift {math.degrees(wrap_pi(node.yaw() - gyaw0)):+.1f}deg, "
            f"{seg.elapsed_s:.2f}s ({reason})"
            + (f" [{lidar_note}]" if lidar_note else ""))
        if (reason in (ABORT_SEG_TIMEOUT, ABORT_STALL, ABORT_BURST_CAP,
                       ABORT_ODOM_FRAME)
                or reason.startswith(ABORT_TICKS)
                or reason.startswith(ABORT_CRAWL_HEADING)):
            raise MissionAbort(f"{reason} (crawl asked {seg.target:+.0f}mm, "
                               f"measured {seg.measured:+.0f}mm in "
                               f"{seg.elapsed_s:.2f}s)")
        if detour_reason:
            raise ObstacleDetour(detour_reason)
        return seg

    def _displacement(self, x0, y0, fwd_yaw0):
        """Signed travel along the leg heading, and drift across it, in mm.

        `fwd_yaw0` is `MissionNode.forward_yaw_odom()` captured at the start of
        the segment: the direction the rover was FACING, expressed in the odom
        position frame. Projecting onto it gives the component of the
        displacement along the commanded direction, which is identically the
        arena-frame displacement projected onto the segment's arena heading —
        see `forward_yaw_odom` for the identity and the test that proves it.

        THERE IS NO SPECIAL CASE FOR dx. The previous version projected onto the
        board's live yaw, which is 0 for as long as the board publishes an
        identity quaternion, so `along` silently became "displacement along odom
        +x" regardless of heading — right only for a leg driven at the anchor
        heading and wrong for every leg after a turn.

        ODOM_POSE_SIGN is applied here, on the displacement, for the same reason
        it is applied in `arena_from_odom`: the board integrates its position
        backwards. x0/y0 are raw board readings and cancel out of the difference.
        """
        x, y = self.node.odom_xy()
        if x is None:
            raise MissionAbort(ABORT_LINK)
        dx = ODOM_POSE_SIGN * (x - x0) * 1000.0
        dy = ODOM_POSE_SIGN * (y - y0) * 1000.0
        c, s = math.cos(fwd_yaw0), math.sin(fwd_yaw0)
        return (dx * c + dy * s, -dx * s + dy * c)


class Nav2Backend:
    """NavigateToPose goals — the action `nav2_simple_commander` wraps.

    Deliberately NOT the default. Read NAV2_BRIEF.md section 7 before expecting
    this to work: Nav2 cannot localise without a LaserScan in ROS, the board's
    /scan is dead, and the real LiDAR publishes to MQTT only. Until that chain
    is built this backend's job is to refuse with the reason, which `available()`
    does before anything moves.

    Two things stay with the dead-reckoning primitives even when Nav2 drives:

      DOCKING. Nav2's controller assumes a machine that can express slow motion.
      This one cannot, so the goal is a standoff pose DOCK_APPROACH_MM short of
      the target and the last stretch is always bounded bursts.

      THE WIRE. While a goal is active, Nav2's controller_server is the writer,
      so this node's control loop publishes nothing and its obstacle guard steps
      aside (Nav2 has its own costmaps). Normal termination is therefore two
      steps in order: cancel the goal, THEN take the wire back and stop.

      A `stop` is the exception and stays unconditional — a zero Twist is safe
      from any process at any time, and a stop that waits politely for a goal to
      cancel is not a stop.
    """

    name = "nav2"

    def __init__(self, node, runner):
        self.node = node
        self.runner = runner
        self.client = None
        self.goal_handle = None
        self.feedback = None

    def available(self):
        if not HAVE_NAV2:
            return False, (f"nav2 packages not importable ({NAV2_IMPORT_ERROR}); "
                           "nav2_msgs/nav2_simple_commander are not installed")
        try:
            if self.client is None:
                self.client = ActionClient(self.node, NavigateToPose, NAV2_ACTION)
            if not self.client.wait_for_server(timeout_sec=NAV2_WAIT_S):
                return False, (f"nav2 action server '{NAV2_ACTION}' did not appear "
                               f"in {NAV2_WAIT_S:.0f}s — the LiDAR->ROS->TF->map->"
                               "AMCL chain is not up (see NAV2_BRIEF.md s7)")
        except Exception as e:
            return False, f"nav2 action client failed: {e}"
        return True, ""

    def goto(self, x_mm, y_mm, heading_deg):
        """Send one goal and block until it terminates, publishing progress."""
        ok, why = self.available()
        if not ok:
            raise MissionAbort(why)

        mx, my = arena_to_map_m(x_mm, y_mm)
        goal = NavigateToPose.Goal()
        ps = PoseStamped()
        ps.header.frame_id = NAV2_FRAME
        ps.header.stamp = self.node.get_clock().now().to_msg()
        ps.pose.position.x = float(mx)
        ps.pose.position.y = float(my)
        half = math.radians(heading_deg) / 2.0
        ps.pose.orientation.z = math.sin(half)
        ps.pose.orientation.w = math.cos(half)
        goal.pose = ps

        self.feedback = None
        send = self.client.send_goal_async(goal, feedback_callback=self._on_feedback)
        t0 = time.monotonic()
        while not send.done():
            self.runner.check_abort(nav2_active=True)
            if time.monotonic() - t0 > NAV2_WAIT_S * 2:
                raise MissionAbort("nav2 goal was never accepted")
            time.sleep(0.05)
        self.goal_handle = send.result()
        if self.goal_handle is None or not self.goal_handle.accepted:
            raise MissionAbort("nav2 rejected the goal")

        result_future = self.goal_handle.get_result_async()
        try:
            while not result_future.done():
                # Nav2 owns the wire here — check_abort must not put a Twist on
                # it, so the nav2_active flag suppresses the local stop and lets
                # the cancel below do the stopping.
                self.runner.check_abort(nav2_active=True)
                if self.runner.state.elapsed() > MISSION_TIMEOUT_S:
                    raise MissionAbort(ABORT_TIMEOUT)
                time.sleep(0.05)
        except MissionAbort:
            self.cancel()
            raise
        self.goal_handle = None
        return True

    def cancel(self):
        gh, self.goal_handle = self.goal_handle, None
        if gh is None:
            return
        try:
            fut = gh.cancel_goal_async()
            t0 = time.monotonic()
            while not fut.done() and time.monotonic() - t0 < 2.0:
                time.sleep(0.05)
        except Exception as e:
            log(f"nav2 cancel failed {e}")
        # Only now is the wire ours again.
        self.node.stop_wire()

    def _on_feedback(self, msg):
        try:
            fb = msg.feedback
            self.feedback = fb
            st = self.runner.state
            st.distance_remaining_mm = float(fb.distance_remaining) * 1000.0
            st.eta_s = float(fb.estimated_time_remaining.sec)
        except Exception:
            pass


# ================================================================== RUNNER
class MissionRunner:
    """Accepts commands, refuses them with reasons, and runs the one worker."""

    def __init__(self, node, bus):
        self.node = node
        self.bus = bus
        self.state = node.state
        self.thread = None
        self.abort_reason = None
        # Detour state. Both default OFF, so every path that has not opted in
        # behaves exactly as it did before any of this existed.
        self._detour_armed = False      # obstacle -> ObstacleDetour, not abort
        self._obstacle_muted = False    # ...and this suppresses it entirely,
                                        # only inside a settle at zero speed
        # THE DOCK OWNS THE FRONT CONE. None means FRONT_STOP_MM: the guard
        # exactly as it has always been. A number means "a dock is in charge
        # down to here". Set when a dock segment starts and LATCHED afterwards,
        # because a rover parked at its stand-off is legitimately closer to the
        # target than FRONT_STOP_MM, and every `settle` on the way home would
        # otherwise abort the return on the thing it just docked against. It is
        # cleared by the next forward NON-dock drive and by every new mission.
        self._front_floor_mm = None
        # Straight-line range to the CURRENT leg's own target, mm, while a leg
        # is being driven -- golden's P5_TARGET_EXCLUDE_MM applied to the cone
        # guard rather than to the grid.
        self._target_range_mm = None
        self.lock = threading.Lock()
        self.backends = {"deadreckon": DeadReckonBackend(node, self),
                         "nav2": Nav2Backend(node, self)}
        # ARM. Monotonic deadline rather than a bool, so "armed" cannot outlive
        # the operator's attention: an arm that is never used expires on its own.
        self._armed_until = 0.0
        self._armed_by = None

    # ----------------------------------------------------------------- arming
    def armed(self):
        return (not REQUIRE_ARM) or (time.monotonic() < self._armed_until)

    def arm_remaining_s(self):
        return max(0.0, self._armed_until - time.monotonic())

    def set_armed(self, on, why, by=None):
        """The ONE place the arm latch moves. Disarming is always allowed and
        never conditional — a disarm that could be refused is not a safety
        feature."""
        was = self.armed()
        if on:
            self._armed_until = time.monotonic() + ARM_TIMEOUT_S
            self._armed_by = by
        else:
            self._armed_until = 0.0
            self._armed_by = None
        if was != self.armed():
            log(f"{'ARMED' if on else 'DISARMED'}: {why}"
                + (f" (expires in {ARM_TIMEOUT_S:.0f}s)" if on else ""))
        return self.armed()

    # ------------------------------------------------------------ commands
    def handle_command(self, action, payload):
        """Runs on paho's network thread. Sets state; never blocks; never moves."""
        try:
            if action in ("stop", "estop", "auto_off"):
                # ACT, DO NOT ANSWER. teleop owns the reply for these verbs; two
                # processes racing an ack for the same stop is how an operator
                # ends up reading the wrong one.
                self.request_abort(ABORT_STOP)
                return
            if action == "set_coordinate":
                # ACT, DO NOT ANSWER — teleop owns this verb and its ack.
                #
                # Without this the anchor is read once at boot and never again,
                # so an operator who repositions the rover and re-zeros it via
                # teleop gets a correctly-updated origin file and a mission node
                # still planning from the OLD origin. Every route would be
                # silently offset by however far the rover had been moved, and
                # the preview would draw that wrong route confidently.
                self._reload_anchor(payload)
                return
            if action != "mission":
                return
            self._cmd_mission(payload)
        except Exception as e:
            log(f"command handler error {e}")

    def _nack(self, reason, **extra):
        p = {"action": "mission", "error": reason, "accepted": False}
        p.update(extra)
        log(f"mission NACK: {reason}")
        self.bus.publish("events/nack", p, qos=1)

    def _cmd_mission(self, payload):
        # ---- payload MODES that command nothing, handled before anything else.
        # They live in this verb's payload rather than in verbs of their own
        # because this service owns exactly one verb: a second one would have to
        # be mirrored into fpms_rover_agent's SILENT_VERBS or it would race an
        # "unknown command" nack onto the dashboard over the real reply, and
        # fpms_rover_agent.py is not a file this work owns.
        if "arm" in payload:
            self._cmd_arm(bool(payload.get("arm")))
            return
        if payload.get("probe"):
            self._cmd_probe(str(payload.get("probe")))
            return

        name = str(payload.get("name", "") or "")
        backend = str(payload.get("backend", "") or DEFAULT_BACKEND)
        ret = str(payload.get("return", "") or DEFAULT_RETURN)

        if name not in COMMANDABLE:
            self._nack(f"unknown mission {name!r}", valid=list(COMMANDABLE))
            return
        if backend not in BACKENDS:
            self._nack(f"unknown backend {backend!r}", valid=list(BACKENDS))
            return
        if ret not in RETURN_STRATEGIES:
            self._nack(f"unknown return strategy {ret!r}",
                       valid=list(RETURN_STRATEGIES))
            return

        # PLAN ONLY. Answers "where would you go?" without touching the wire.
        # Handled before every check below on purpose: a preview commands no
        # motion, so refusing it for a flat battery, a stale LiDAR or a busy
        # wire would withhold exactly the information an operator needs while
        # deciding whether to run the thing at all. It still refuses without a
        # pose, because a route drawn from a guessed start is a lie on a map.
        if payload.get("preview"):
            self._preview(name, backend)
            return

        with self.lock:
            if self.thread is not None and self.thread.is_alive():
                self._nack(f"mission {self.state.name!r} already running "
                           f"(phase {self.state.phase}); send stop first",
                           running=self.state.name)
                return

            # ---- refusals, each naming exactly what is wrong ----
            # ARM FIRST. It is the operator's own consent to motion, so refusing
            # for it before anything else means an unarmed rover never reports a
            # flat battery or a stale LiDAR as the reason it did not move.
            if not self.armed():
                self._nack(
                    f"{ABORT_DISARMED}. Nothing moves until the rover is armed: "
                    'send {"arm": true} on this same `mission` command, then the '
                    "mission. It disarms itself on any stop or abort, when a "
                    f"mission finishes, and after {ARM_TIMEOUT_S:.0f}s unused. "
                    "Set FPMS_MISSION_REQUIRE_ARM=0 only with the wheels off the "
                    "floor.",
                    armed=False, arm_timeout_s=ARM_TIMEOUT_S)
                return
            if not self.node.link_ok():
                self._nack(f"{ABORT_LINK}: no odometry for >{ROS_DEAD_S:.0f}s "
                           "(not restarting the agent — it self-reconnects in 90-225s)")
                return
            # NOT a refusal — see the gyro_alive docstring. A straight route
            # still runs; a route with a turn will lose its heading, and the
            # operator is told which they are about to spend the charge on.
            g_ok, g_note = self.node.gyro_alive()
            if g_ok is False:
                log("WARNING before mission: " + g_note)
            v = self.node.battery_v()
            if v is not None and v < BATT_LOW_V:
                self._nack(f"{ABORT_BATT}: {v:.1f}V < {BATT_LOW_V}V threshold")
                return
            if REQUIRE_LIDAR and not self.node.lidar_fresh():
                self._nack("no LiDAR telemetry: the front obstacle guard would be "
                           "blind (fpms-rover-agent owns the only live scanner; "
                           "the board's /scan is dead). "
                           "Set FPMS_MISSION_REQUIRE_LIDAR=0 to override.")
                return
            # THE HIGHEST-VALUE FIX IS THE ONE TAKEN BEFORE THE FIRST SEGMENT.
            # The two largest dead-reckoning error terms are the ASSUMED start
            # position and heading, and neither is observable by odometry — 3 deg
            # of start-heading error is 52 mm of lateral error after one metre,
            # and it is inherited by every leg that follows. The rover is
            # stationary right now, which is the only condition under which a fix
            # is worth taking at all.
            self.try_arena_fix("mission start")

            pose = self.node.pose()
            if pose is None:
                self._nack("no pose: odometry has not been seen yet")
                return
            # THE GUARD THAT WOULD HAVE CAUGHT THE 10 m START. A stale origin
            # file plus a rebooted board once put the rover at (-9182, -11926) mm
            # inside a 1200 mm arena, and it planned from there with complete
            # confidence. A start pose outside the arena is never a route worth
            # driving, whatever produced it.
            if not in_arena(pose[0], pose[1]):
                self._nack(
                    f"start pose ({pose[0]:.0f}, {pose[1]:.0f}) mm is OUTSIDE the "
                    f"{ARENA_MM:.0f} mm arena, so every target is somewhere the "
                    "rover cannot be. Almost always a stale origin: the board's "
                    "odometry restarts at 0 on every boot while the origin file "
                    "survives. Re-zero with set_coordinate and try again.",
                    x_mm=jnum(pose[0], 1), y_mm=jnum(pose[1], 1),
                    anchor_source=self.node.anchor.source)
                return
            legs = route_legs(name)
            for leg_name, tx, ty, _lh in legs:
                if not in_arena(tx, ty):
                    self._nack(f"leg {leg_name!r} target ({tx:.0f}, {ty:.0f}) mm "
                               "is outside the arena")
                    return

            b = self.backends[backend]
            ok, why = b.available()
            if not ok:
                self._nack(why, backend=backend, fallback="deadreckon")
                return

            # A PLANNED RETURN IS ONLY BETTER THAN A RETRACE IF LOCALISATION IS
            # REALLY LIVE. Without it, a fresh plan home is computed from a pose
            # that has accumulated every millimetre of the outbound drift and
            # carries all of it back with it, while the retrace cancels that
            # drift by construction. So this is refused rather than silently
            # downgraded: an operator who asked for `planned` and got `retrace`
            # anyway would have no way to know which one drove.
            if ret == "planned" and self.node.pose_source() != POSE_SLAM:
                self._nack(
                    "return strategy 'planned' needs live localisation, and no "
                    f"{ARENA_FIX_MAP_FRAME}->{ARENA_FIX_ODOM_FRAME} fix has been "
                    "adopted. A fresh plan home from a dead-reckoned pose carries "
                    "the whole outbound drift with it; the retrace cancels it. "
                    "Start the SLAM bringup, or send return='retrace'.",
                    requested_return=ret, pose_source=self.node.pose_source(),
                    fix=self._fix_status())
                return

            if not self._wire_is_ours():
                self._nack(
                    "another process is publishing /cmd_vel (fpms-teleop's idle "
                    "zero heartbeat, most likely). Interleaving its zeros with "
                    "this node's setpoint produces stall-then-lurch, so the "
                    "mission is refused rather than fought for. Stop fpms-teleop "
                    "or suppress its idle heartbeat while a mission is active; "
                    "see fpms_missions.py, COEXISTENCE.")
                return

            # The plan is built BEFORE acceptance so the ETA below is a real
            # number rather than a guess, and so a route that cannot fit inside
            # the mission timeout is refused now instead of aborting halfway
            # round with the rover parked at the far corner.
            notes = []
            plan_legs = plan_multi_route(pose[0], pose[1], pose[2],
                                         [(t[1], t[2]) for t in legs],
                                         grid=self.node.occ, notes=notes)
            plan = route_segments(plan_legs)
            # NO TURNS WITHOUT AN ATTITUDE REFERENCE, AND NO SILENT FALLBACK.
            # Turns close on /board_yaw, the board's fused absolute yaw,
            # because the /imu gyro integral was proven on 2026-08-14 to
            # under-read true rotation by ~4x: a turn asked 38.7deg, this file
            # recorded 36.0deg after the settle, and the operator watched the
            # chassis rotate ~145deg. Every turn guard reads that same number,
            # so on the gyro they all fail together and a mission drives itself
            # into the arena wall while reporting healthy angles. Falling back
            # to it when /board_yaw is missing would therefore be worse than
            # not moving, so a route containing a turn is REFUSED by name.
            # A straight route is unaffected and still runs.
            if TURN_REF == "board_yaw" and any(s.kind == "turn" for s in plan):
                if self.node.board_yaw_deg() is None:
                    self._nack(
                        "/board_yaw has never arrived, so there is no fused "
                        "absolute yaw for a turn to close on, and route "
                        f"{name!r} contains a turn. The /imu gyro integral is "
                        "NOT used as a fallback: it under-reads true rotation "
                        "by ~4x (38.7deg asked, 36.0deg measured, ~145deg "
                        "observed 2026-08-14), which defeats the coast cut, "
                        "the rotation-overrun budget, the wrong-way guard and "
                        "the measurement the retrace replays, all at once. "
                        "Start the bridge that publishes /board_yaw and "
                        "/board_yaw_live, or set FPMS_MISSION_TURN_REF=gyro "
                        "in /etc/fpms/config.env deliberately and accept it.",
                        topic="/board_yaw", turn_ref=TURN_REF,
                        turns=sum(1 for s in plan if s.kind == "turn"))
                    return
            returns_home = name != "home"
            eta = route_eta_seconds(plan_legs, returns_home)
            if eta > MISSION_TIMEOUT_S:
                self._nack(
                    f"route {name!r} needs ~{eta:.0f}s nominal but "
                    f"MISSION_TIMEOUT_S is {MISSION_TIMEOUT_S:.0f}s, so it would "
                    "abort part-way and leave the rover away from the start box. "
                    "Raise FPMS_MISSION_TIMEOUT_S in /etc/fpms/config.env, or "
                    "run the legs as separate missions.",
                    eta_s=jnum(eta, 1), timeout_s=MISSION_TIMEOUT_S)
                return

            # ---- accepted ----
            self.node.halt.clear()
            self.abort_reason = None
            st = self.state
            st.name = name
            st.backend = backend
            st.phase = "planning"
            st.segment_i = 0
            st.segments_n = 0
            st.segment_kind = None
            st.distance_travelled_mm = 0.0
            st.leg_i = 0
            st.legs_n = len(legs)
            st.leg_name = None
            st.leg_segment_i = 0
            # The FINAL target of the route, so a consumer that draws one marker
            # draws the last place the rover is going rather than the first.
            st.target = (legs[-1][1], legs[-1][2])
            st.started = time.monotonic()

            st.segments_n = len(plan)
            st.distance_remaining_mm = remaining_distance_mm(plan)
            st.eta_s = eta
            st.fix_note = None

            # PLAN, THEN FOLLOW — in that order, and visibly. The route goes out
            # on telemetry/mission_plan BEFORE the worker exists, produced by the
            # same `_publish_plan` the preview uses from the same `plan_legs`, so
            # the line the operator sees is the line the rover is about to drive
            # rather than a second drawing of the same intent. A drawn route the
            # rover does not follow is worse than no route at all.
            self._publish_plan(name, backend, pose, legs, plan_legs, plan,
                               committed=True, ret=ret, notes=notes)

            self.thread = threading.Thread(
                target=self._run, name="mission",
                args=(name, backend, legs, pose, ret), daemon=True)
            self.thread.start()

        route_str = " -> ".join(f"({t[1]:.0f},{t[2]:.0f})" for t in legs)
        log(f"mission {name!r} accepted on backend {backend!r}: "
            f"({pose[0]:.0f},{pose[1]:.0f})mm h={pose[2]:.0f}deg -> {route_str}mm, "
            f"{len(legs)} leg(s), {len(plan)} planned segments, "
            f"{'retrace home' if returns_home else 'one way'}")
        self.bus.publish("events/ack",
                         {"action": "mission", "name": name, "accepted": True,
                          "started": True, "backend": backend,
                          "route": route_description(name),
                          "legs": [{"name": t[0], "label": TARGET_LABEL.get(t[0]),
                                    "x_mm": jnum(t[1], 1), "y_mm": jnum(t[2], 1)}
                                   for t in legs],
                          "legs_n": len(legs),
                          # Kept for consumers written against the single-target
                          # payload: the route's LAST target, which for a
                          # one-leg mission is the same field it always was.
                          "target": {"x_mm": jnum(legs[-1][1], 1),
                                     "y_mm": jnum(legs[-1][2], 1)},
                          "from": {"x_mm": jnum(pose[0], 1), "y_mm": jnum(pose[1], 1),
                                   "heading_deg": jnum(pose[2], 1)},
                          "pose_assumed": bool(self.node.anchor.assumed),
                          "segments_planned": len(plan),
                          "eta_s": jnum(st.eta_s, 1),
                          "return_strategy": "retrace" if returns_home else "none",
                          "returns_home": returns_home}, qos=1)

    # ------------------------------------------------------------- arena fix
    def try_arena_fix(self, when):
        """Take an arena fix if one is available AND the rover is at rest.

        Returns a short note, always. Never raises, never moves anything, and
        never blocks for longer than a tf lookup — it is called from the command
        thread at mission start and from the worker between legs.

        The rover being stationary is not a nicety. Scans reach this Pi through
        MQTT at 9.83 Hz, so a fix taken while moving describes a pose at least
        16 mm stale, which is larger than the entire error budget the fix exists
        to buy. Stopping between segments is already the rhythm this file drives
        in, so stop-and-fix costs nothing extra.
        """
        try:
            if not ARENA_FIX_ENABLED:
                return "arena fix disabled"
            if not self.node.at_rest():
                return "not at rest; a fix in motion is worth nothing"
            fix, note = self.node.read_arena_fix()
            if fix is None:
                return note
            ok, why = self.node.adopt_fix(fix, when)
            return "adopted" if ok else f"rejected: {why}"
        except Exception as e:                                # pragma: no cover
            log(f"arena fix attempt failed at {when}: {e}")
            return f"error: {e}"

    # ----------------------------------------------------------- arm / probe
    def _cmd_arm(self, on):
        """Arm or disarm. Commands no motion either way."""
        if on and not REQUIRE_ARM:
            log("arm requested but FPMS_MISSION_REQUIRE_ARM=0 — motion is "
                "already ungated; arming is a no-op")
        if on:
            self.set_armed(True, "operator armed the rover", by="mqtt")
        else:
            # Disarming also drops any mission in flight. An operator who
            # withdraws consent to motion has not asked for the current motion to
            # finish first.
            if self.thread is not None and self.thread.is_alive():
                self.request_abort("disarmed by operator")
            self.set_armed(False, "operator disarmed the rover")
        self.bus.publish("events/ack",
                         {"action": "mission", "mode": "arm", "accepted": True,
                          "started": False, "armed": self.armed(),
                          "arm_required": REQUIRE_ARM,
                          "expires_in_s": jnum(self.arm_remaining_s(), 1),
                          "arm_timeout_s": ARM_TIMEOUT_S}, qos=1)

    def _cmd_probe(self, what):
        """Report what the drive board ACTUALLY provides. Commands no motion.

        WHY THIS IS NOT AN ENCODER READOUT, AND WILL NOT PRETEND TO BE ONE
        ------------------------------------------------------------------
        There is no per-wheel encoder topic on this rover. The board publishes
        an INTEGRATED pose and a twist on `/odom_raw` and nothing else — no tick
        counts, no per-wheel velocities, no duty or current. The prior working
        code read four tick counters directly off a Rosmaster board over serial
        (`sum(abs(e[i]-e0[i]) for i in range(4))/4.0 * MM_PER_TICK`); that
        protocol cannot address this ESP32 board at all, which is why
        `Rosmaster_Lib` returns version -1 and four zeros here. Those zeros mean
        WRONG PROTOCOL, not stopped wheels.

        So this reports what exists and NAMES WHAT DOES NOT. Synthesising
        per-wheel counts by dividing an integrated pose back down would produce
        four numbers that look like measurements, agree with each other by
        construction, and could never reveal the one thing per-wheel counts are
        for — that one wheel is doing something different from the others.

        It also puts the twist and the pose-derived displacement for the SAME
        interval side by side, because that pair is the single measurement that
        settles the sign inversion, and it costs nothing to publish it.
        """
        if what not in ("encoders", "odom", "all"):
            self._nack(f"unknown probe {what!r}",
                       valid=["encoders", "odom", "all"])
            return
        node = self.node
        with node.lock:
            now = time.monotonic()
            odom_hz = _rate_hz(node._odom_times, now)
            imu_hz = _rate_hz(node._imu_times, now)
            twist_x = node._probe_twist_x
            along = node._probe_along_mm
            payload = {
                "action": "mission", "mode": "probe", "probe": what,
                "commanded_motion": False,
                "source_topics": {
                    "/odom_raw": {"present": node.odom_x is not None,
                                  "hz": jnum(odom_hz, 2),
                                  "age_s": jnum(now - node.odom_last, 2)
                                  if node.odom_last else None,
                                  "provides": ["pose.position.x/y (integrated, m)",
                                               "pose.orientation (see identity note)",
                                               "twist.linear.x (SIGN-INVERTED)",
                                               "twist.angular.z"]},
                    "/imu": {"hz": jnum(imu_hz, 2),
                             "provides": ["angular_velocity.z (rad/s)"],
                             "orientation_fused": False},
                    "/battery": {"provides": ["decivolts"]},
                },
                "integrated_pose_m": {"x": jnum(node.odom_x, 4),
                                      "y": jnum(node.odom_y, 4)},
                "board_yaw_deg": jnum(math.degrees(node.odom_yaw), 2),
                "board_orientation_is_identity": node.odom_yaw_identity,
                "gyro": {"rate_radps": jnum(node.gyro_z, 4),
                         "bias_radps": jnum(node.gyro_bias, 5),
                         "bias_samples": node.gyro_bias_n,
                         "integrated_deg": jnum(math.degrees(node.yaw_int), 2)},
                # The discriminating pair. NAV2_BRIEF section 3a was written from
                # exactly this comparison, and nothing in this file reads the
                # twist for any other purpose.
                "sign_check": {
                    "twist_linear_x": jnum(twist_x, 4),
                    "pose_along_mm_last_sample": jnum(along, 3),
                    "note": ("twist.linear.x is SIGN-INVERTED relative to its own "
                             "pose on this firmware. If these two disagree in "
                             "sign, the pose is right. No guard in this file "
                             "reads twist."),
                },
                # The point of the verb: an explicit inventory of absences.
                "not_available": [
                    "per-wheel encoder TICK COUNTS — no topic publishes them",
                    "per-wheel velocities — the board publishes one chassis twist",
                    "motor duty / current / temperature — not published",
                    "wheel slip or stall flags — not published",
                    "a fused orientation — /imu carries an identity quaternion; "
                    "heading here is integrated from angular_velocity.z",
                ],
                "why_not_synthesised": (
                    "dividing the integrated pose back into four wheel counts "
                    "would produce numbers that agree by construction and could "
                    "never show one wheel behaving differently — which is the "
                    "only thing per-wheel counts are for. The dead rear-left "
                    "cable was found by a yaw-drift symmetry test, not by "
                    "reading counts."),
                "constants_in_use": {
                    "TURN_WIRE_SIGN": TURN_WIRE_SIGN,
                    "TURN_WIRE_SIGN_measured": TURN_WIRE_SIGN_MEASURED,
                    "CMD_SCALE": CMD_SCALE,
                    "MIN_PULSE_S": MIN_PULSE_S,
                    "MIN_PULSE_measured_under_load": MIN_PULSE_MEASURED_UNDER_LOAD,
                    "MIN_MOVE_MM": jnum(MIN_MOVE_MM, 1),
                    "MIN_TURN_DEG": jnum(MIN_TURN_DEG, 1),
                    "WIRE_FLOOR_MPS": WIRE_FLOOR_MPS,
                },
                "arena_fix": self._fix_status(),
                "config_notes": list(CFG_NOTES),
            }
        log(f"probe {what!r}: odom {payload['source_topics']['/odom_raw']['hz']}Hz, "
            f"imu {payload['source_topics']['/imu']['hz']}Hz, "
            "no per-wheel encoder topic exists — reported as missing")
        self.bus.publish("events/encoder_probe", payload, qos=1)

    def _fix_status(self):
        """One shape for "what does the arena fix know", used by probe, telemetry
        and the mission report so the three can never drift apart."""
        node = self.node
        _fix, note = (None, "not attempted")
        try:
            _fix, note = node.read_arena_fix()
        except Exception as e:                                # pragma: no cover
            note = f"error: {e}"
        return {
            "enabled": ARENA_FIX_ENABLED,
            "available": _fix is not None,
            "note": note,
            "at_rest": node.at_rest(),
            "pose_source": node.pose_source(),
            "age_s": jnum(node.fix_age_s(), 1),
            "adopted_n": node.fix_adopted_n,
            "last": node.fix_last,
            "last_rejects": list(node.fix_rejects_last),
            "map_frame": ARENA_FIX_MAP_FRAME,
            "odom_frame": ARENA_FIX_ODOM_FRAME,
            # SAY IT EVERY TIME. A wrong LiDAR rotation sign mirrors every scan,
            # so SLAM builds a mirrored map, matches it perfectly, and localises
            # the rover confidently into a reflected room. An unverified mount
            # calibration is not a footnote — it is the difference between a fix
            # that is precise and one that is right.
            "calibration_verified": ARENA_FIX_CALIBRATION_VERIFIED,
            "calibration_caveat": (
                "LIDAR_ZERO_OFFSET_DEG and LIDAR_ROTATION_SIGN "
                "(fpms_lidar_ros.py:164-168) are UNVERIFIED; 1 deg of mount yaw "
                "is 10.5 mm, and a wrong rotation sign mirrors every scan — the "
                "resulting map matches itself perfectly while being reflected"),
        }

    def _reload_anchor(self, payload=None):
        """Re-anchor after a set_coordinate — from the PAYLOAD, not the file.

        Refused while a mission is running. Moving the arena frame under a route
        that is being driven would leave the executor steering toward a target
        that has silently jumped, using distances measured against the old
        frame — the rover would keep driving and every number would be wrong.
        The operator can stop, re-zero, and start again.

        WHY THE FILE IS NO LONGER THE SOURCE. `set_coordinate` is delivered to
        every subscriber of the command topic, so teleop and this node receive
        it CONCURRENTLY. Teleop answers by WRITING the origin file; this method
        used to answer the same message by RE-READING it. Nothing orders those
        two. A single press therefore re-anchored from the file's PREVIOUS
        contents — or, when those predated the boot and were refused as stale,
        from the assumed start pose, which is the

            anchor established from assumed start pose: ... <- odom (+0.000, +0.000)

        in the log while the file already held a real ref_x. The pose came out
        ~500 mm wrong, and pressing RESET POSE a second time appeared to "fix"
        it only because by then the file held the first press's values. That is
        operator-visible and it bites every single run.

        The payload carries the arena coordinate the operator typed (x_mm,
        y_mm), which is the whole of what teleop is about to write that this
        node does not already have. The other half of the pair — "odom was
        here" — this node reads from its OWN /odom subscription, the same
        physical reading teleop pairs it with. So the anchor built here is the
        anchor the file is about to hold, without waiting for it to be written:
        no file, no round trip, no race, and one press is correct.

        `established` is left False on purpose. The two YAW references are
        filled by `_establish_anchor` off the next /odom sample exactly as they
        are for a file-sourced anchor, and because `source` is not "assumed
        start pose" that call keeps the odom pair set here instead of
        overwriting it. set_coordinate has no heading argument, so the heading
        half stays assumed either way.

        The file re-read survives as the fallback for a payload without usable
        coordinates, and is still the boot-time source in `_initial_anchor`.
        """
        with self.lock:
            if self.thread is not None and self.thread.is_alive():
                log("set_coordinate ignored: a mission is running and the arena "
                    "frame must not move under it. Stop the mission first.")
                return
        a = None
        try:
            if payload is not None:
                x_mm = float(payload["x_mm"])
                y_mm = float(payload["y_mm"])
                ox, oy = self.node.odom_xy()
                if math.isfinite(x_mm) and math.isfinite(y_mm) and ox is not None:
                    a = Anchor()
                    a.odom_x, a.odom_y = float(ox), float(oy)
                    a.arena_x_mm, a.arena_y_mm = x_mm, y_mm
                    a.source = "set_coordinate payload (in-process)"
                    a.established = False
        except Exception:
            # A payload this node cannot read is not a reason to refuse to
            # re-anchor at all — fall through to the file, race and all.
            a = None
        if a is None:
            log("set_coordinate: no usable x_mm/y_mm in the payload (or no "
                "odometry yet) — falling back to re-reading "
                f"{TELEOP_ORIGIN_FILE}, which can race teleop's write of it")
            a = self.node._initial_anchor()
        with self.node.lock:
            self.node.anchor = a
        log(f"anchor reloaded after set_coordinate: "
            f"({a.arena_x_mm:.0f}, {a.arena_y_mm:.0f}) mm <- odom "
            f"({a.odom_x:+.3f}, {a.odom_y:+.3f}) m, from {a.source}")

    def _preview(self, name, backend):
        """Publish the route this mission WOULD drive. Commands nothing.

        The waypoints are produced by walking `plan_multi_route` — which is
        `plan_route` called once per leg — through the same `apply_segment`
        forward kinematics the executor uses, rather than by a second geometry
        routine written for the map. That is the point: a preview computed a
        different way would eventually disagree with the drive, and a route
        drawn on a dashboard that the rover does not actually follow is worse
        than drawing nothing. A multi-leg route changes NOTHING about that rule;
        it just runs the same loop more than once.

        What it CANNOT show is re-planning. Execution re-measures the bearing
        after every leg and inserts corrections, so the real path deviates from
        this one — this is the nominal intent, not a promise. `nominal: true`
        says so to anyone rendering it.

        The RETURN is not drawn. It is a retrace, so its line is this line
        walked backwards: drawing it would put a second stroke exactly on top of
        the first and tell the operator nothing they cannot already see.
        `return_strategy: "retrace"` says what happens instead.
        """
        pose = self.node.pose()
        if pose is None:
            self._nack("no pose yet, so there is no route to preview "
                       "(odometry has not been seen)", preview=True)
            return

        legs = route_legs(name)
        for leg_name, tx, ty, _lh in legs:
            if not in_arena(tx, ty):
                self._nack(f"leg {leg_name!r} target ({tx:.0f}, {ty:.0f}) mm is "
                           "outside the arena", preview=True)
                return

        notes = []
        plan_legs = plan_multi_route(pose[0], pose[1], pose[2],
                                     [(t[1], t[2]) for t in legs],
                                     grid=self.node.occ, notes=notes)
        plan = route_segments(plan_legs)
        self._publish_plan(name, backend, pose, legs, plan_legs, plan,
                           committed=False, notes=notes)

        log(f"preview {name!r}: {len(legs)} leg(s), {len(plan)} segments, "
            f"{remaining_distance_mm(plan):.0f}mm outbound, no motion commanded")
        self.bus.publish("events/ack",
                         {"action": "mission", "name": name, "preview": True,
                          "accepted": True, "started": False,
                          "legs_n": len(legs),
                          "segments_planned": len(plan)}, qos=1)

    def _publish_plan(self, name, backend, pose, legs, plan_legs, plan,
                      committed, ret=DEFAULT_RETURN, notes=None):
        """Publish the route on telemetry/mission_plan. PLAN, THEN FOLLOW.

        The same payload, from the same code, whether it was asked for as a
        preview or is about to be driven — `committed` is the only difference,
        and it says which. That is the point: a route drawn on the dashboard that
        the rover does not then follow is worse than drawing nothing, and the
        only way to be sure they agree is for there to be one producer.

        Acceptance publishes this BEFORE the worker starts, so the drawn line
        always exists before the first wheel turns rather than being reconstructed
        afterwards from telemetry.
        """
        # Cumulative pose after each segment. measured=False because nothing has
        # executed — these are the TARGETS, which is what a plan means.
        #
        # One flat waypoint list, because that is what the arena map draws: a
        # polyline. Each point carries the leg it belongs to so a renderer that
        # wants to colour or label the legs can, without needing a second,
        # differently-shaped payload.
        pts = [{"x_mm": jnum(pose[0], 1), "y_mm": jnum(pose[1], 1),
                "heading_deg": jnum(pose[2], 1), "kind": "start",
                "leg_i": 0, "leg": None}]
        p = pose
        leg_meta = []
        for i, ((tx, ty), segs) in enumerate(plan_legs, 1):
            leg_name = legs[i - 1][0]
            for seg in segs:
                p = apply_segment(p, seg, measured=False)
                pts.append({"x_mm": jnum(p[0], 1), "y_mm": jnum(p[1], 1),
                            "heading_deg": jnum(p[2], 1),
                            "kind": seg.kind, "dock": bool(seg.dock),
                            "leg_i": i, "leg": leg_name})
            # The last point of a leg is a target the rover holds at. Marked so
            # the map can put a pin there rather than treating it as one more
            # anonymous vertex in a long polyline.
            if segs:
                pts[-1]["waypoint"] = leg_name
            leg_meta.append({"i": i, "name": leg_name,
                             "label": TARGET_LABEL.get(leg_name),
                             "x_mm": jnum(tx, 1), "y_mm": jnum(ty, 1),
                             "final_heading_deg": jnum(legs[i - 1][3], 1),
                             "segments": len(segs),
                             "distance_mm": jnum(remaining_distance_mm(segs), 1)})

        returns_home = name != "home"
        self.bus.publish("telemetry/mission_plan", {
            "mission": name,
            "backend": backend,
            "nominal": True,
            # False = "this is what I WOULD drive"; True = "this is what I AM
            # about to drive, published before the first wheel turns".
            "committed": bool(committed),
            "route": route_description(name),
            "pose_assumed": bool(self.node.anchor.assumed),
            "pose_source": self.node.anchor.source,
            "arena_fix": self._fix_status(),
            "from": {"x_mm": jnum(pose[0], 1), "y_mm": jnum(pose[1], 1),
                     "heading_deg": jnum(pose[2], 1)},
            # Unchanged meaning for a one-leg mission; for a route it is the
            # LAST target, which is where the outbound line ends.
            "target": {"x_mm": jnum(legs[-1][1], 1), "y_mm": jnum(legs[-1][2], 1),
                       "final_heading_deg": jnum(legs[-1][3], 1)},
            "legs": leg_meta,
            "legs_n": len(legs),
            "segments": [{"kind": s.kind, "target": jnum(s.target, 1),
                          "dock": bool(s.dock)} for s in plan],
            "waypoints": pts,
            "distance_mm": jnum(remaining_distance_mm(plan), 1),
            "eta_s": jnum(route_eta_seconds(plan_legs, returns_home), 1),
            "return_strategy": (ret or DEFAULT_RETURN) if returns_home else "none",
            "returns_home": returns_home,
            # ADDITIVE ONLY. Every key above keeps its meaning and its shape --
            # the dashboard already draws `waypoints`, `segments` and
            # `distance_mm` and must keep working untouched. These say WHICH
            # planner drew the line and, when it is not a straight one, why.
            "planner": PLANNER,
            "planner_note": ("; ".join(notes) if notes else None),
            "replan_max": REPLAN_MAX,
            "occupancy": (self.node.occ.stats()
                          if getattr(self.node, "occ", None) else None),
            # ADDITIVE, AND ALL OF IT ADDITIVE. Every key above keeps its
            # meaning and its shape -- the dashboard already draws `waypoints`,
            # `segments` and `distance_mm` and must keep working untouched.
            #
            # This block is what the planner was CONFIGURED to do, so a route
            # that looks wrong on the map can be explained without an ssh
            # session: the cost model that chose it, and the margins it was
            # allowed to use.
            "planner_cost": {
                # What one 90 degree turn is worth in millimetres of driving on
                # this chassis. The single number that explains why the route
                # bends where it does -- and why it often does not.
                "turn_cost_mm_per_90deg": jnum(turn_cost_mm(math.pi / 2.0), 1),
                "turn_cost_weight": jnum(TURN_COST_WEIGHT, 2),
                "clearance_weight": jnum(CLEARANCE_COST_W, 2),
                "clearance_decay_mm": jnum(CLEARANCE_DECAY_MM, 0),
                "hysteresis_frac": jnum(PLAN_HYSTERESIS_FRAC, 2),
            },
            "planner_margins": {
                "robot_radius_mm": jnum(ROBOT_RADIUS_MM, 0),
                "wall_pad_mm": jnum(WALL_PAD_MM, 0),
                "wall_band_mm": jnum(WALL_BAND_MM, 0),
                "point_pad_mm": jnum(OCC_POINT_PAD_MM, 0),
                "relax_enabled": bool(PLAN_RELAX),
            },
        }, qos=1)

    def _wire_is_ours(self):
        """Nobody else is publishing /cmd_vel.

        Checked by LOOKING BACK, never by sleeping: this runs on paho's network
        thread, and blocking there for a listen window would stall the keepalive
        and delay the `stop` that arrives on the same thread. Since this node
        publishes nothing at all while idle, every /cmd_vel message seen during a
        quiet spell is by definition somebody else's.
        """
        if ALLOW_SHARED_CMDVEL:
            return True
        now = time.monotonic()
        tx = [t for t in self.node._pub_times if now - t <= FOREIGN_LISTEN_S]
        rx = [t for t in self.node._rx_times if now - t <= FOREIGN_LISTEN_S]
        if tx:
            # We published recently (a stop, a previous mission winding down), so
            # a quiet-spell test is not available; fall back to the count test.
            return not self.node.foreign_writer()
        return not rx

    # ------------------------------------------------------------- aborting
    def request_abort(self, reason):
        """Instant, from any state, from any thread.

        The halt latch goes first so that `publish()` starts forcing zeros
        immediately — before the worker has even noticed — and the wire is
        commanded stopped right after. The worker then unwinds and reports.
        """
        first = self.abort_reason is None
        if first:
            self.abort_reason = reason
        self.node.halt.set()
        self.node.stop_wire(5)
        # AUTO-DISARM. Whatever went wrong, the operator's consent to motion was
        # given for the run that just ended, not for whatever anyone sends next.
        # Re-arming is one message and is the cheap half of this transaction.
        self.set_armed(False, f"aborted ({reason})")
        if first:
            log(f"ABORT: {reason}")
        # An abort with nothing running still leaves the rover commanded-stopped
        # and the latch clears on the next accepted mission.

    def arm_front_floor(self, mm):
        """Hand the front cone to the dock (a number), or take it back (None)."""
        self._front_floor_mm = None if mm is None else float(mm)

    def front_limit_mm(self, clear):
        """The FORWARD stop distance in force right now, in mm.

        FRONT_STOP_MM normally, and that is still the answer for the rear cone
        on a reverse and for ROTATE_CLEAR_MM while turning -- neither is touched
        by anything here. Two documented reductions, both to the single
        DOCK_FRONT_LIMIT_MM -- which is derived in the same expression as the
        stand-off it has to sit under -- and never to nothing:

          * A DOCK SEGMENT IS RUNNING (`_front_floor_mm`). The segment is
            driving AT the target, so the LiDAR terminator at
            DOCK_LIDAR_STOP_MM is what ends it; this guard stays underneath as
            the collision backstop. Without this the terminator could never
            fire, because `check_abort` saw the same reading first and turned
            "arrived" into ABORT_OBSTACLE -- twice, on 2026-08-13.

          * THE NEAREST THING AHEAD IS AT OR BEYOND THE TARGET
            (`_target_range_mm`, golden's P5_TARGET_EXCLUDE_MM). You cannot be
            blocked by the thing you are driving at. Note this is the NEAREST
            return: a genuine obstacle in front of the target is nearer than
            the target, fails this test, and gets the full FRONT_STOP_MM guard
            and the reroute exactly as before.
        """
        if self._front_floor_mm is not None:
            return self._front_floor_mm
        tr = self._target_range_mm
        if (tr is not None and clear is not None
                and clear >= tr - TARGET_EXCLUDE_MM):
            return DOCK_FRONT_LIMIT_MM
        return FRONT_STOP_MM

    def check_abort(self, reverse=False, turning=False, nav2_active=False):
        """Polled at every control tick and inside every settle."""
        if self.abort_reason:
            raise MissionAbort(self.abort_reason)
        if self.node.shutdown.is_set():
            raise MissionAbort(ABORT_SHUTDOWN)
        if self.state.elapsed() > MISSION_TIMEOUT_S:
            raise MissionAbort(ABORT_TIMEOUT)
        if not self.node.link_ok():
            raise MissionAbort(ABORT_LINK)
        v = self.node.battery_v()
        if v is not None and v < BATT_LOW_V:
            raise MissionAbort(f"{ABORT_BATT}: {v:.1f}V")
        if not nav2_active:
            clear = self.node.clearance_mm(reverse=reverse, any_bearing=turning)
            # THE REAR CONE AND THE ROTATE CONE ARE UNCHANGED. Only the FORWARD
            # limit can move, and only for the two reasons in `front_limit_mm`.
            limit = (ROTATE_CLEAR_MM if turning
                     else (FRONT_STOP_MM if reverse
                           else self.front_limit_mm(clear)))
            if clear is not None and clear < limit and not self._obstacle_muted:
                where = "any bearing" if turning else ("rear" if reverse else "front")
                why = (f"{ABORT_OBSTACLE}: {clear:.0f}mm {where} "
                       f"< {limit:.0f}mm")
                # SAME CONDITION, SAME MESSAGE, TWO EXCEPTIONS. When a replan is
                # armed the caller gets the subclass and may route around it;
                # otherwise -- planner off, cap reached, or any other caller in
                # this file -- it is the abort it has always been. The decision
                # is made here, once, so no guard can be accidentally softened
                # by code that never heard of detours.
                raise (ObstacleDetour(why) if self._detour_armed
                       else MissionAbort(why))
            if self.node.foreign_writer():
                raise MissionAbort(ABORT_WIRE + " appeared mid-mission")

    def settle(self, seconds, ignore_obstacle=False):
        """A stop is not a sleep. Polled so an abort lands inside it.

        `ignore_obstacle` suppresses ONE guard, and only for callers that are
        settling after a segment that has yet to be measured. It is safe for a
        single narrow reason: this loop commands exactly 0,0 every tick, so
        during it there is no motion for a stop-distance guard to prevent. Every
        other guard -- stop, link, battery, timeout, foreign writer -- stays
        live, and the obstacle is re-checked the moment the settle ends.
        """
        t0 = time.monotonic()
        while time.monotonic() - t0 < seconds:
            if ignore_obstacle:
                self._obstacle_muted = True
                try:
                    self.check_abort()
                finally:
                    self._obstacle_muted = False
            else:
                self.check_abort()
            self.node.publish(0.0, 0.0)
            time.sleep(0.05)

    # --------------------------------------------------------------- worker
    def _run(self, name, backend_name, legs, start_pose, ret=DEFAULT_RETURN):
        """Drive every leg in order, hold at each, then ONE retrace of the lot.

        THE RETRACE IS OF THE WHOLE ROUTE, NOT OF EACH LEG. That is the entire
        reason a multi-leg route is worth having rather than three missions run
        back to back: `executed` accumulates across every leg, so
        `invert_segments` unwinds the complete outbound path in one pass and
        each individual motion is still cancelled by the amount it was MEASURED
        at. Retracing leg by leg would send the rover home between targets and
        drive the arena four times over; re-planning a short hop home from the
        last target instead would be the one thing the module docstring says not
        to do, because a fresh plan carries the accumulated drift home with it
        rather than cancelling it.

        The consequence to be honest about: the return reverses along all three
        legs, so a `patrol` reverses for the full outbound distance. That is
        safe here only because the LiDAR is 360 deg and the guard watches the
        REAR cone while reversing (`front_clearance_mm(..., reverse=True)`), and
        it is why the arena being obstacle-free is a stated precondition and not
        an assumption buried in the geometry.
        """
        st = self.state
        # EVERY MISSION STARTS WITH THE GUARD AT FULL STRENGTH. The dock floor is
        # latched across the hold and the whole return on purpose; it must not
        # outlive the mission that docked.
        self._front_floor_mm = None
        self._target_range_mm = None
        backend = self.backends[backend_name]
        executed = []
        outcome = "completed"
        reason = "done"
        start_yaw = self.node.yaw()
        t0 = time.monotonic()
        final_heading = legs[-1][3]
        # WHICH LOCALISATION EACH LEG ACTUALLY RAN ON. Recorded as the leg
        # finishes, not inferred afterwards: "leg 3 ran on dead reckoning because
        # localisation dropped" is the answer to "why was this run 8 cm out", and
        # it only exists if somebody wrote it down at the time.
        leg_sources = []
        used_return = ret

        try:
            for leg_i, (leg_name, tx, ty, _leg_heading) in enumerate(legs, 1):
                # Fresh convergence budget per leg — see MAX_SEGMENTS.
                self._begin_leg(leg_name, leg_i)
                st.target = (tx, ty)
                st.phase = "outbound"
                if backend_name == "nav2":
                    # Standoff from the LIVE pose, not from start_pose: on leg 2
                    # and beyond the rover is nowhere near where the mission was
                    # accepted, and a standoff measured from the start box would
                    # aim at a point on the wrong side of the target.
                    here = self.node.pose()
                    if here is None:
                        raise MissionAbort(ABORT_LINK)
                    sx, sy = standoff_point(here[0], here[1], tx, ty)
                    approach = bearing_deg(tx - here[0], ty - here[1])
                    backend.goto(sx, sy, approach)
                    # Nav2 got us close; the dock is always ours.
                    st.phase = "docking"
                    self._drive_to(tx, ty, dock_only=True, out=executed)
                else:
                    self._drive_to(tx, ty, out=executed)

                # A full stop at every target. On this firmware a stop IS the
                # speed control (see the docstring), so the hold is doing triple
                # duty: it is the operator-visible dwell, the settle that makes
                # the next leg's first measurement trustworthy, AND the window in
                # which an arena fix can be taken. Stop-and-fix at waypoints is
                # the whole reason a fix is worth +/-5-9 mm instead of nothing —
                # a scan crossing MQTT at 9.83 Hz is at least 16 mm stale if the
                # rover is still moving when it arrives.
                st.phase = "hold"
                # The pose source the leg was DRIVEN on, captured before the fix
                # at the end of it — otherwise every leg would claim the
                # localisation that only arrived once it was already parked.
                driven_on = self.node.pose_source()
                self.settle(HOLD_S)
                st.fix_note = self.try_arena_fix(f"leg {leg_i} ({leg_name})")
                st.pose_source = self.node.pose_source()
                leg_sources.append({"i": leg_i, "leg": leg_name,
                                    "label": TARGET_LABEL.get(leg_name),
                                    "driven_on": driven_on,
                                    "fix_at_target": st.fix_note})

            if name == "home":
                # `home` IS the return. Retracing it would drive the rover back
                # to wherever it happened to be when the button was pressed,
                # which is the opposite of what the operator asked for.
                self._begin_leg("reface", len(legs) + 1)
                st.phase = "reface"
                self._reface(final_heading, out=executed)
            else:
                self._begin_leg("home", len(legs) + 1)
                st.phase = "return"
                st.target = (ROVER_START["x_mm"], ROVER_START["y_mm"])
                if backend_name == "nav2":
                    hx, hy, hh = mission_target("home")
                    here = self.node.pose()
                    if here is None:
                        raise MissionAbort(ABORT_LINK)
                    sx, sy = standoff_point(here[0], here[1], hx, hy)
                    backend.goto(sx, sy, hh)
                    self._drive_to(hx, hy, dock_only=True, out=executed)
                elif ret == "planned" and self.node.pose_source() == POSE_SLAM:
                    # A PLANNED RETURN, AND ONLY WHEN LOCALISATION IS STILL LIVE.
                    # This is not the default and never becomes it by accident:
                    # accept-time refused `planned` without a fix, and this
                    # re-checks at the moment of use, because localisation can
                    # drop during the outbound run. If it has, the retrace below
                    # is still available and still correct — falling back to it
                    # loses nothing except the shortcut.
                    #
                    # It is better than a retrace ONLY here: with a fix, "where
                    # am I" is an observation rather than an integral, so a fresh
                    # plan does not carry the outbound drift home with it. Without
                    # one it carries all of it, which is exactly what the retrace
                    # exists to prevent.
                    hx, hy, _hh = mission_target("home")
                    log(f"return: PLANNED from a localised pose "
                        f"(fix {self.node.fix_age_s():.1f}s old) rather than a "
                        "retrace")
                    self._drive_to(hx, hy, out=executed)
                    st.fix_note = self.try_arena_fix("home, after planned return")
                    self._begin_leg("home-trim", len(legs) + 1,
                                    budget=HOME_TRIM_TRIES + 1)
                    self._home_trim(start_pose, out=executed)
                else:
                    if ret == "planned":
                        used_return = "retrace"
                        log("return: 'planned' was requested but localisation is "
                            "no longer live, so the RETRACE is driving instead — "
                            "it needs no map and cancels drift by construction")
                    # THE RETRACE. Not a fresh plan: the measured outbound
                    # motions, reversed and negated, so their errors cancel.
                    # After a multi-leg route this unwinds EVERY leg in one
                    # pass — see this method's docstring for why that is the
                    # point rather than an accident.
                    retrace = invert_segments(executed)
                    st.segments_n = len(executed) + len(retrace)
                    st.distance_remaining_mm = remaining_distance_mm(retrace)
                    st.eta_s = eta_seconds(retrace)
                    # A retrace is a FIXED list, not an adaptive search, so the
                    # convergence budget is the wrong shape for it: on a long
                    # route the replay legitimately runs more segments than
                    # MAX_SEGMENTS while behaving perfectly. Its own length is
                    # the exact right bound — running one more segment than the
                    # list holds would be a bug, not slow progress.
                    self._begin_leg("home", len(legs) + 1, budget=len(retrace))
                    for seg in retrace:
                        # THE SAME RESCUE `_drive_to` MAKES, for the same
                        # reason. `_run_one` never returns when the segment
                        # raises, so the `append` never ran and a replay segment
                        # that HAD already measured itself vanished from
                        # history -- which is precisely the record a second
                        # recovery attempt needs to know what is still owed.
                        try:
                            executed.append(self._run_one(backend, seg))
                        except MissionAbort:
                            if seg.executed:
                                executed.append(seg)
                                if seg.kind == "drive":
                                    st.distance_travelled_mm += abs(seg.measured)
                            raise
                    # The rover is stopped at the start box and the retrace has
                    # already put the heading back, so this is the second most
                    # valuable moment in the whole run to take a fix — and the
                    # trim below is what turns it into millimetres.
                    st.fix_note = self.try_arena_fix("home, after retrace")
                    # A FRESH BUDGET. The retrace's budget was its own length —
                    # exactly right for a fixed replay and exactly zero left over
                    # — so the trim needs one of its own or its first nudge would
                    # abort the run for "not converging".
                    self._begin_leg("home-trim", len(legs) + 1,
                                    budget=HOME_TRIM_TRIES + 1)
                    self._home_trim(start_pose, out=executed)
                self._begin_leg("reface", len(legs) + 2)
                st.phase = "reface"
                self._reface(ROVER_START["heading_deg"], start_yaw=start_yaw,
                             out=executed)

            st.phase = "idle"
        except MissionAbort as e:
            outcome = "aborted"
            reason = e.reason
            st.phase = "aborting"
        except Exception as e:                                # pragma: no cover
            outcome = "aborted"
            reason = f"internal error: {e}"
            st.phase = "aborting"
            log(f"mission worker error {e}")
        finally:
            self.node.stop_wire(5)
            st.driving = False
            st.reversing = False
            # AUTO-DISARM ON COMPLETION TOO, not only on abort. The operator
            # armed the rover for this run; the next one is a new decision.
            self.set_armed(False, f"mission {name!r} finished ({outcome})")

        self._report(name, backend_name, legs, start_pose, executed,
                     outcome, reason, time.monotonic() - t0, start_yaw,
                     leg_sources=leg_sources, used_return=used_return,
                     requested_return=ret)
        st.phase = "idle"
        st.name = None
        st.segment_kind = None
        st.distance_remaining_mm = 0.0
        st.eta_s = 0.0
        st.leg_i = 0
        st.legs_n = 0
        st.leg_name = None

    def _begin_leg(self, leg_name, leg_i, budget=MAX_SEGMENTS):
        """Start a leg: name it, and give it a FRESH segment budget.

        The single place a leg's budget is reset, so a leg cannot be started
        without one. `budget` is per-leg by default (see MAX_SEGMENTS); the
        retrace overrides it because a fixed replay is bounded by its own
        length, not by a convergence allowance.
        """
        st = self.state
        st.leg_name = leg_name
        st.leg_i = leg_i
        st.leg_segment_i = 0
        st.leg_budget = int(budget)
        # AND A FRESH ROTATION ALLOWANCE, for the same reason and in the same
        # place: a leg cannot be started without one. `_drive_to` re-opens it
        # with the bearing its plan actually asks for the moment it knows the
        # pose; until then the allowance is correction-only, so a turn issued
        # before any plan exists is charged against nothing and aborts.
        self.open_rotation_budget(0.0, f"leg {leg_i} {leg_name!r}")
        # The target-exclusion range belongs to ONE leg. Cleared here so the
        # retrace, the reface and the home trim -- none of which is driving at a
        # target -- get the full-strength front cone back. The DOCK floor is NOT
        # cleared here: the rover is still parked at the thing it docked against
        # while the return is being set up.
        self._target_range_mm = None

    def _run_one(self, backend, seg):
        st = self.state
        st.segment_i += 1
        st.leg_segment_i += 1
        st.segment_kind = seg.kind
        # PER-LEG first, because it is the guard that carries meaning: it says
        # "this leg is not converging on its target". The route ceiling below is
        # the backstop that keeps the whole thing finite regardless.
        if st.leg_segment_i > st.leg_budget:
            raise MissionAbort(
                f"segment budget exhausted ({st.leg_budget} for leg "
                f"{st.leg_i}/{st.legs_n} {st.leg_name!r}); the rover is not "
                "converging on that target")
        if st.segment_i > MAX_ROUTE_SEGMENTS:
            raise MissionAbort(f"route segment ceiling exhausted "
                               f"({MAX_ROUTE_SEGMENTS} across all legs)")
        # ================= THE TWO BUDGETS, ENFORCED AT THE ONE FUNNEL =======
        # Every segment this mission runs passes through here, so a budget
        # enforced here cannot be bypassed by a caller that builds a Segment
        # some other way. That is the whole reason it lives in this method and
        # not in `_drive_to`, which is only one of four callers.
        if seg.kind == "turn":
            # A RETRACE TURN CARRIES ITS OWN PLAN. It replays a rotation that
            # was MEASURED on the way out, so that measurement IS its budget --
            # it opens a fresh allowance rather than spending the outbound
            # leg's, which by then is long closed.
            if seg.retrace:
                self.open_rotation_budget(abs(float(seg.target)),
                                          "retrace of a measured turn")
            self.spend_rotation(seg)
        elif seg.kind == "drive":
            # A DRIVE'S ROTATION BUDGET IS ZERO -- it spends nothing here, and
            # `DeadReckonBackend._drive`/`._drive_crawl` assert that they were
            # handed a drive so a drive can never reach the turn primitive.
            #
            # AND IT MAY NOT BE COMMANDED PAST ITS TARGET. `plan_remaining_mm`
            # is the distance the plan had left when this segment was built,
            # measured from the LAST MEASURED POSE -- see `_drive_to`, which
            # re-reads the pose every time round rather than banking what it
            # commanded. A command longer than that plus OVERSHOOT_ALLOW_MM
            # could travel past the target even if it ran to its full time cap,
            # so it is refused before the wheels turn.
            rem = float(getattr(seg, "plan_remaining_mm", -1.0))
            if rem >= 0.0 and abs(float(seg.target)) > rem + OVERSHOOT_ALLOW_MM:
                raise MissionAbort(
                    f"{ABORT_OVERSHOOT}: segment asks {abs(float(seg.target)):.0f}"
                    f"mm with only {rem:.0f}mm left to the target (allowance "
                    f"{OVERSHOOT_ALLOW_MM:.0f}mm). A burst that can outrun its "
                    "own target is refused before it is commanded, not "
                    "corrected afterwards.")
        else:
            raise MissionAbort(f"unknown segment kind {seg.kind!r}")
        out = backend.run_segment(seg)
        if out.kind == "drive":
            # NEVER BANK COMMANDED DISTANCE AS TRAVELLED. `measured` is filled
            # by the segment from /wheel_ticks or odometry and is never a copy
            # of `target` -- that was B8B's TIMEOUT bug, which reported the
            # distance REQUESTED, so a segment that timed out having moved
            # nothing still advanced the odometer and the retrace then tried to
            # give back travel that had never happened.
            over = abs(float(out.measured)) - abs(float(out.target))
            if over > OVERSHOOT_ALLOW_MM:
                # Already happened, so this is REPORTED, not aborted: the
                # measurement is honest history and the retrace needs it. It is
                # logged loudly because it means a terminator did not fire.
                log(f"OVERSHOOT: segment asked {out.target:+.0f}mm and MEASURED "
                    f"{out.measured:+.0f}mm -- {over:.0f}mm past the request, "
                    f"outside the {OVERSHOOT_ALLOW_MM:.0f}mm allowance. The "
                    f"encoder stop and the LiDAR terminator both let this run "
                    f"long ({out.reason}).")
            st.distance_travelled_mm += abs(out.measured)
        return out

    # -------------------------------------------------------- rotation budget
    def open_rotation_budget(self, planned_deg, why):
        """Start a fresh rotation allowance for one phase of the mission.

        `planned_deg` is the rotation the PLAN asks for; everything past it plus
        ROTATION_BUDGET_DEG is correction the rover has not earned. Opened at
        the top of every leg, again for a re-face, and again per retrace turn --
        each of those is a separate thing to have a plan about.
        """
        self._rot_planned_deg = abs(float(planned_deg))
        self._rot_budget_deg = self._rot_planned_deg + ROTATION_BUDGET_DEG
        self._rot_used_deg = 0.0
        self._rot_why = str(why)

    def spend_rotation(self, seg):
        """Charge one turn against the open allowance, or abort the mission."""
        budget = getattr(self, "_rot_budget_deg", None)
        if budget is None:
            # No phase opened one. Refuse to invent an allowance: a turn nobody
            # planned is exactly what this guard exists to stop.
            self.open_rotation_budget(0.0, "no phase opened a budget")
            budget = self._rot_budget_deg
        self._rot_used_deg = (getattr(self, "_rot_used_deg", 0.0)
                              + abs(float(seg.target)))
        if self._rot_used_deg > budget + 1e-6:
            raise MissionAbort(
                f"{ABORT_ROT_BUDGET}: {self._rot_why} planned "
                f"{self._rot_planned_deg:.0f}deg of rotation and this turn "
                f"would take the total to {self._rot_used_deg:.0f}deg, past the "
                f"{budget:.0f}deg allowance ({ROTATION_BUDGET_DEG:.0f}deg of "
                "correction). The rover is NOT converging on a bearing, and a "
                "rover that cannot converge must stop rather than keep turning "
                "-- this is the guard that makes the phantom 45deg spin "
                "structurally impossible instead of merely unlikely.")

    def detour_armed(self):
        """True while an obstacle should become a reroute rather than an abort.

        Set by `_drive_to` around exactly the work it is prepared to replan
        after, and cleared in a `finally` so it cannot leak into the retrace,
        the reface or the home trim -- none of which has a target to re-route
        towards, and all of which must keep aborting on an obstacle.
        """
        return bool(self._detour_armed)

    def _reroute(self, tx, ty, det, replans, committed=None):
        """A* around what the LiDAR has just seen -- or the abort that was
        always the answer here.

        Returns the new waypoint list. Raises the ORIGINAL obstacle reason, with
        the reason a reroute was not possible appended, in every case where it
        cannot help. That string matters: an operator reading "obstacle inside
        stop distance" must not have to guess whether the planner even tried.
        """
        grid = getattr(self.node, "occ", None)
        pose = self.node.pose()
        if pose is None:
            raise MissionAbort(ABORT_LINK)
        why = None
        pts = None
        res = None
        if PLANNER == "straight":
            why = f"planner is {PLANNER!r}, so no route search was attempted"
        elif grid is None:
            why = "there is no occupancy grid on this node"
        elif replans > REPLAN_MAX:
            why = f"replan cap reached ({REPLAN_MAX} per leg)"
        elif not grid.occupied():
            # The cone guard saw something the grid did not. Most likely the
            # LiDAR is fresh but the pose is not, or the return is inside
            # OCC_MIN_HITS. Inventing a detour around nothing would drive the
            # rover somewhere arbitrary, so this stays an abort.
            why = ("the occupancy grid is empty, so there is nothing to route "
                   "around -- the cone guard saw something the grid has not "
                   "confirmed")
        else:
            # THE HEADING IS PASSED, and it is not decoration: the first turn of
            # a detour is charged like any other (`turn_cost_mm`), so the route
            # chosen here is the one that is cheapest FROM WHERE THE ROVER IS
            # POINTING, not merely the shortest on paper.
            res = plan_detour(pose[0], pose[1], tx, ty, grid,
                              heading_deg=pose[2], committed=committed)
            pts = res.points
            if pts is None:
                why = (f"{PLANNER} found no clear route to the target around "
                       "what has been seen, at any padding on the relaxation "
                       "ladder" if PLAN_RELAX else
                       f"{PLANNER} found no clear route to the target around "
                       "what has been seen")
            elif not pts:
                why = (f"{PLANNER} says the straight line is clear, which "
                       "contradicts the guard -- driving on would go back into "
                       "the same obstacle")
        if why:
            raise MissionAbort(f"{det.reason} - no reroute: {why}")
        st = grid.stats()
        log(f"REROUTE {replans}/{REPLAN_MAX}: {det.reason}; {PLANNER} around "
            f"{st['obstacle_cells']} obstacle cell(s) "
            f"({st['wall_cells']} wall) via "
            + " -> ".join(f"({p[0]:.0f},{p[1]:.0f})" for p in pts)
            + f" -> ({tx:.0f},{ty:.0f})"
            + (f" [relaxed: {res.relax}]" if res.relax != "none" else "")
            + (" [kept committed]" if res.kept else ""))
        self.bus.publish("events/replan", {
            "leg": self.state.leg_name, "leg_i": self.state.leg_i,
            "replan_i": replans, "replan_max": REPLAN_MAX,
            "reason": det.reason,
            "from": {"x_mm": jnum(pose[0], 1), "y_mm": jnum(pose[1], 1),
                     "heading_deg": jnum(pose[2], 1)},
            "target": {"x_mm": jnum(tx, 1), "y_mm": jnum(ty, 1)},
            "waypoints": [{"x_mm": jnum(p[0], 1), "y_mm": jnum(p[1], 1),
                           "kind": "via"} for p in pts],
            "occupancy": st,
            # ADDITIVE. Which planner drew it, what it cost, whether any margin
            # had to be given up to find it, and whether this is a fresh
            # decision or the one we were already committed to.
            "planner": PLANNER,
            "plan_cost_mm": jnum(res.cost_mm, 1),
            "relaxed": res.relax,
            "kept_committed": bool(res.kept),
            "planner_note": res.note,
        }, qos=1)
        return list(pts)

    def _drive_to(self, tx, ty, dock_only=False, out=None):
        """Adaptive turn-and-drive: re-measure the bearing after every leg.

        The plan is recomputed from the CURRENT estimated pose each time round,
        so a leg that came out 3 % short or 2 degrees off is corrected by the
        next leg instead of being carried to the target. What is recorded in
        `executed` is the segments actually run, and that is what the retrace
        inverts.

        WHEN THE OBSTACLE GUARD TRIPS, AND ONLY WITH FPMS_MISSION_PLANNER=astar:
        the running segment stops, settles and is MEASURED as usual, then A* is
        run over the live occupancy grid from the current pose to the SAME
        target. What comes back is a list of intermediate points, and this loop
        simply drives to those first. That is the whole trick, and it is why
        nothing else has to change: the follower is not being replaced, it is
        being handed a different next point. The segments it produces are the
        same Segment objects in the same order, so the retrace unwinds the
        detour exactly as it unwinds anything else -- including back around the
        obstacle, which is the route that was known to be drivable.

        THE ABORT IS STILL THERE. Planner off, no grid, no route, or REPLAN_MAX
        detours spent on one leg, and this ends in the same ABORT_OBSTACLE it
        always did, carrying the reason the reroute was refused.
        """
        st = self.state
        backend = self.backends["deadreckon"]   # docking is always local
        # THE ACCUMULATOR IS THE CALLER'S, NOT OURS. A local list is only ever
        # handed back by `return`, and a MissionAbort raised anywhere in this
        # loop never reaches the caller's `+=` -- so the whole leg's MEASURED
        # history was garbage-collected exactly when it was needed most, and the
        # rover could not retrace a metre it had genuinely driven. Appending
        # into the caller's list makes the history survive the exception.
        executed = [] if out is None else out
        # GOLDEN'S TARGET EXCLUSION, ON THE GRID. The thing the rover docks
        # against stands AT the target, so folding its returns in marks the goal
        # cell occupied and the planner answers "no clear route to the target,
        # at any padding on the relaxation ladder" -- which is what the first of
        # the two 2026-08-13 aborts actually said. This leg's own target only.
        occ = getattr(self.node, "occ", None)
        if occ is not None:
            occ.set_exclusion(tx, ty, TARGET_EXCLUDE_MM)
        via = []          # A* waypoints still to be passed through, in order
        replans = 0
        dock_now = False  # the LiDAR has handed over; the rest is one crawl
        # THE LEG'S ROTATION ALLOWANCE, SIZED FROM THE PLAN, OPENED ONCE, HERE.
        # What the plan asks for is the bearing error from the pose this leg
        # STARTS at -- one turn, computed once. Every correction turn the loop
        # below inserts is then charged against that plus ROTATION_BUDGET_DEG,
        # and when it is gone the leg aborts instead of correcting again. See
        # ROTATION_BUDGET_DEG for the phantom 45deg spin this makes impossible.
        _p0 = self.node.pose()
        _planned_rot = 0.0
        if _p0 is not None:
            _planned_rot = abs(heading_error_deg(
                bearing_deg(tx - _p0[0], ty - _p0[1]), _p0[2]))
        self.open_rotation_budget(_planned_rot, f"leg to ({tx:.0f}, {ty:.0f})mm")
        while True:
            cur = None
            try:
                # ARMED FOR THE WHOLE LOOP BODY, because the guard can trip in
                # any of it -- the top-of-loop check, a bearing turn, or a drive
                # -- and a detour raised anywhere else would unwind past the
                # handler below and abort with an unmeasured segment.
                self._detour_armed = (replans < REPLAN_MAX)
                self.check_abort()
                pose = self.node.pose()
                if pose is None:
                    raise MissionAbort(ABORT_LINK)
                # The point being driven at RIGHT NOW: a detour waypoint while
                # any are pending, the target itself otherwise. Everything below
                # is the code that was already here, aimed at that point.
                gx, gy = via[0] if via else (tx, ty)
                final = not via
                dx, dy = gx - pose[0], gy - pose[1]
                dist = math.hypot(dx, dy)
                # REMAINING IS ALWAYS MEASURED TO THE REAL TARGET, never to the
                # waypoint. The operator asked to reach the zone; a number that
                # jumped every time a waypoint was retired would read as the
                # rover losing ground.
                st.distance_remaining_mm = math.hypot(tx - pose[0], ty - pose[1])
                # What the cone guard measures "is that return the target?"
                # against -- see `MissionRunner.front_limit_mm`.
                self._target_range_mm = st.distance_remaining_mm
                if dist <= (ARRIVE_TOL_MM if final else VIA_TOL_MM):
                    if final:
                        return executed
                    # A waypoint is somewhere to pass THROUGH. It is retired on
                    # proximity, never docked at, and never held at: arriving on
                    # it to the millimetre would spend dock bursts and settles
                    # on a point nobody is measuring.
                    via.pop(0)
                    continue
                if dock_only and final and dist > DOCK_APPROACH_MM * 1.5:
                    # Nav2 was supposed to leave us within the dock approach. It
                    # did not, so say so rather than silently driving the whole
                    # way on a backend the operator did not pick.
                    raise MissionAbort(
                        f"nav2 stopped {dist:.0f}mm short of the target, outside "
                        f"the {DOCK_APPROACH_MM:.0f}mm dock approach")

                turn = heading_error_deg(bearing_deg(dx, dy), pose[2])
                if abs(turn) >= BEARING_TOL_DEG:
                    cur = Segment("turn", turn)
                    executed.append(self._run_one(backend, cur))
                    continue

                legs = split_legs(dist, dock=final)
                if not legs:
                    if not final:
                        # Closer to the waypoint than this chassis can move.
                        # That IS passing through it.
                        via.pop(0)
                        continue
                    # `split_legs` returning nothing means the remaining distance
                    # is under MIN_MOVE_MM: real, but shorter than any motion
                    # this chassis can perform. That is arrival - as close as the
                    # hardware goes - and the residual is REPORTED rather than
                    # chased with a burst that would stand still and then abort
                    # as a stall.
                    log(f"arrived within {dist:.0f}mm of the target; closer than "
                        f"MIN_MOVE_MM ({MIN_MOVE_MM:.0f}), which is the shortest "
                        "motion this firmware will act on")
                    st.distance_remaining_mm = dist
                    return executed
                mm, dock = legs[0]
                if dock_now and final:
                    # THE LIDAR HANDED OVER ON THE LAST SEGMENT. Everything left
                    # of this approach is ONE slow crawl, whatever the encoders
                    # think the distance is, and the terminator ends it at the
                    # stand-off. Re-planning a cruise here is exactly what would
                    # put the "jerks and short movements" back.
                    mm, dock = min(dist, MAX_LEG_MM), True
                st.phase = "docking" if dock else st.phase
                st.segments_n = max(st.segments_n, st.segment_i + len(legs))
                st.eta_s = eta_seconds([Segment("drive", m, dock=d)
                                        for m, d in legs])
                # NEVER COMMAND PAST THE TARGET, AND NEVER BANK THE COMMAND.
                # `dist` is recomputed at the TOP of this loop from the pose the
                # node has just MEASURED -- not from what the last burst was
                # asked for -- so the segment below is sized against where the
                # rover actually is. Stamping it onto the Segment is what lets
                # `_run_one` refuse a command longer than the distance left.
                mm = min(mm, dist)
                cur = Segment("drive", mm, dock=dock, approach=final,
                              crawl=bool(dock and DUTY_CRAWL),
                              plan_remaining_mm=dist)
                executed.append(self._run_one(backend, cur))
                if cur.docked:
                    # ARRIVING IS SUCCESS, NOT AN ABORT, AND IT ENDS THE LEG.
                    # The dock stopped the rover at its stand-off, so there is
                    # nothing left to converge on: returning normally is what
                    # lets `_run` go on to the hold and then the one-motion
                    # reverse retrace home. Looping instead would re-plan a
                    # drive at a target the rover is already parked in front of,
                    # and every one of those would stop dead on the same
                    # reading until the leg budget ran out.
                    st.distance_remaining_mm = 0.0
                    log(f"DOCKED on the LiDAR at the stand-off "
                        f"({DOCK_LIDAR_STOP_MM:.0f}mm scanner-to-target, "
                        f"NOT bumper-to-target); the encoders still had "
                        f"{max(0.0, dist - abs(cur.measured)):.0f}mm to run. "
                        f"This is an ARRIVAL: the mission continues into the "
                        f"hold and the return.")
                    return executed
                if cur.handover:
                    dock_now = True
            except ObstacleDetour as det:
                # The segment measured itself BEFORE raising (see
                # DeadReckonBackend._drive / ._turn), so it is real history: it
                # goes into `executed` or the retrace will not give it back.
                # `_run_one` never got to return it, so its bookkeeping is done
                # here rather than left half applied.
                if cur is not None and cur.executed:
                    executed.append(cur)
                    if cur.kind == "drive":
                        st.distance_travelled_mm += abs(cur.measured)
                replans += 1
                # The waypoints still pending are what we were COMMITTED to.
                # Handing them to the planner is what lets it keep them when
                # nothing that matters has changed, instead of re-deciding which
                # side of an obstacle to pass on every flicker of the grid and
                # spending a turn each time (see PLAN_HYSTERESIS_FRAC).
                via = self._reroute(tx, ty, det, replans, committed=list(via))
            except MissionAbort:
                # SAME RESCUE, FOR THE CASE THAT ENDS THE MISSION. The detour
                # handler above already knew that a segment which raised had
                # still measured itself first; an abort is no different, and
                # losing it is worse -- it is the last thing the retrace would
                # have needed to unwind. ORDER MATTERS: ObstacleDetour subclasses
                # MissionAbort, so this clause must stay BELOW it or it would
                # swallow every detour and turn a reroute into an abort.
                if cur is not None and cur.executed:
                    executed.append(cur)
                    if cur.kind == "drive":
                        st.distance_travelled_mm += abs(cur.measured)
                raise
            finally:
                self._detour_armed = False

    def _reface(self, heading_deg, start_yaw=None, out=None):
        """Re-face the start heading — a correction, not the plan.

        After a retrace the rover should already be within a couple of degrees:
        every outbound turn has been undone by its own measurement. A large error
        here means the retrace did not do its job, so it is REPORTED rather than
        turned out — spinning the rover to hide a broken heading estimate would
        destroy the evidence and probably point it somewhere worse.
        """
        # THE ACCUMULATOR IS THE CALLER'S, NOT OURS -- see `_drive_to`. A local
        # list is only ever handed back by `return`, so a MissionAbort raised in
        # here never reached the caller's `+=` and the reface's measured
        # rotation was dropped exactly when a recovery would have needed it.
        executed = [] if out is None else out
        pose = self.node.pose()
        if pose is None:
            raise MissionAbort(ABORT_LINK)
        if start_yaw is not None:
            # Prefer the gyro delta over the arena heading: it is the same
            # quantity the turns were measured in, so no frame conversion sits
            # between the measurement and the correction.
            err = -wrap180(math.degrees(self.node.yaw() - start_yaw))
        else:
            err = heading_error_deg(heading_deg, pose[2])
        if abs(err) < HEADING_TOL_DEG or not min_pulse_ok("turn", err):
            # Below MIN_TURN_DEG the correction is not small, it is IMPOSSIBLE:
            # the burst would be shorter than the firmware's minimum pulse and
            # the rover would not move. Reporting a 5 degree residual is honest;
            # commanding a turn that stands still and then aborting the mission
            # as a stall is not.
            if abs(err) >= HEADING_TOL_DEG:
                log(f"re-face SKIPPED: {err:+.1f}deg is under MIN_TURN_DEG "
                    f"({MIN_TURN_DEG:.1f}) — the chassis has no turn that small")
            return executed
        if abs(err) > MAX_REFACE_DEG:
            log(f"re-face SKIPPED: heading error {err:+.1f}deg exceeds "
                f"{MAX_REFACE_DEG:.0f}deg — reporting instead of spinning")
            return executed
        # A RE-FACE IS ITS OWN PLAN, so it opens its own allowance: the error it
        # has just measured, plus the usual correction tolerance. It is bounded
        # by MAX_REFACE_DEG above as well, and this is the accounting under it.
        self.open_rotation_budget(abs(err), "re-face to the start heading")
        seg = Segment("turn", err)
        try:
            executed.append(self._run_one(self.backends["deadreckon"], seg))
        except MissionAbort:
            # It measured itself before raising; that rotation really happened.
            if seg.executed:
                executed.append(seg)
            raise
        return executed

    def _home_trim(self, start_pose, out=None):
        """Close the residual gap to the start pose WITHOUT turning.

        GOLDEN TECHNIQUE, from phase6_latest.py `_p5_navdrive`'s final HOME
        correction: after the retrace, measure the gap to home and nudge
        straight — forwards if home is ahead, backwards if it is behind — at most
        a few times, and give up quietly.

        THE NO-TURN RULE IS THE WHOLE POINT. The retrace has just undone every
        outbound turn by the amount it was measured at, which is the only reason
        the heading is right. Spending a turn here to fix a few millimetres of
        position would trade the good quantity for the bad one; each turn is
        worth +/-1-4 degrees, and at the start box a degree is worth far more
        than a millimetre. So the trim drives along the heading it already has
        and accepts whatever lateral error remains — which the report names.

        Every nudge is recorded in `executed`, so it appears in the measured log
        exactly like any other segment.
        """
        # THE ACCUMULATOR IS THE CALLER'S, NOT OURS -- see `_drive_to`. An abort
        # part way through the trim used to throw away every nudge already
        # driven, including the ones that had moved the rover.
        executed = [] if out is None else out
        for _ in range(HOME_TRIM_TRIES):
            self.check_abort()
            pose = self.node.pose()
            if pose is None:
                raise MissionAbort(ABORT_LINK)
            dx = start_pose[0] - pose[0]
            dy = start_pose[1] - pose[1]
            gap = math.hypot(dx, dy)
            if gap <= HOME_TRIM_TOL_MM:
                return executed
            # Signed component along the CURRENT heading. The cross component is
            # deliberately discarded rather than corrected — see the docstring.
            r = math.radians(pose[2])
            along = dx * math.cos(r) + dy * math.sin(r)
            step = clamp(along, -HOME_TRIM_MAX_MM, HOME_TRIM_MAX_MM)
            if not min_pulse_ok("drive", step):
                log(f"home trim done: {gap:.0f}mm off, of which {along:+.0f}mm "
                    f"is along the heading — under MIN_MOVE_MM "
                    f"({MIN_MOVE_MM:.0f}), so no motion can close it")
                return executed
            log(f"home trim: {gap:.0f}mm from the start box, nudging "
                f"{step:+.0f}mm along the current heading, no turn")
            seg = Segment("drive", step, dock=True)
            try:
                executed.append(self._run_one(self.backends["deadreckon"], seg))
            except MissionAbort:
                if seg.executed:
                    executed.append(seg)
                    self.state.distance_travelled_mm += abs(seg.measured)
                raise
        return executed

    # --------------------------------------------------------------- report
    def _report(self, name, backend_name, legs, start_pose, executed,
                outcome, reason, elapsed, start_yaw, leg_sources=None,
                used_return=None, requested_return=None):
        """events/mission_done — MEASURED outcome, never the requested one."""
        pose = self.node.pose()
        st = self.state
        drives = [s for s in executed if s.kind == "drive" and s.executed]
        turns = [s for s in executed if s.kind == "turn" and s.executed]
        travelled = sum(abs(s.measured) for s in drives)

        # WHAT THE FINAL ERROR IS MEASURED AGAINST. For `home` the promise was
        # "be at the start box", so the reference is ROVER_START. For every other
        # mission the promise was "come back to where you set off", so it is the
        # pose the mission started from — which is the number the retrace is
        # actually being judged on, and it stays meaningful for an aborted run.
        err = None
        if pose:
            ref = ((ROVER_START["x_mm"], ROVER_START["y_mm"]) if name == "home"
                   else (start_pose[0], start_pose[1]))
            err = {"dx_mm": jnum(pose[0] - ref[0], 1),
                   "dy_mm": jnum(pose[1] - ref[1], 1),
                   "dist_mm": jnum(math.hypot(pose[0] - ref[0], pose[1] - ref[1]), 1),
                   "heading_deg": jnum(
                       wrap180(math.degrees(self.node.yaw() - start_yaw)), 1)}

        payload = {
            "action": "mission", "name": name, "backend": backend_name,
            "outcome": outcome, "reason": reason,
            "elapsed_s": jnum(elapsed, 2),
            "distance_travelled_mm": jnum(travelled, 1),
            "segments_executed": len(executed),
            "turns": len(turns), "drives": len(drives),
            "retraced": len([s for s in executed if s.retrace]),
            # The route's FINAL target. Same field, same meaning, for a one-leg
            # mission; `legs` below carries the rest.
            "target": {"x_mm": jnum(legs[-1][1], 1), "y_mm": jnum(legs[-1][2], 1)},
            "route": route_description(name),
            "legs": [{"name": t[0], "label": TARGET_LABEL.get(t[0]),
                      "x_mm": jnum(t[1], 1), "y_mm": jnum(t[2], 1)} for t in legs],
            "legs_n": len(legs),
            # The leg it was WORKING ON when it finished or aborted — not a
            # count of legs completed, because a run that aborts halfway down
            # leg 2 was on leg 2 and had completed one. On an abort this is the
            # difference between "never left the start box" and "stopped at the
            # far corner", which is the first thing an operator needs to know.
            "leg_at_end": max(0, min(st.leg_i, len(legs))),
            "leg_at_end_label": TARGET_LABEL.get(st.leg_name),
            # WHICH LOCALISATION DROVE WHAT. The first question after an 8 cm
            # miss is which legs were localised and which were dead reckoning,
            # and it is unanswerable unless it was recorded as it happened.
            "pose_source": self.node.pose_source(),
            "leg_pose_sources": list(leg_sources or []),
            "return_strategy": used_return or requested_return,
            "return_strategy_requested": requested_return,
            "arena_fix": self._fix_status(),
            # What the retrace could NOT give back, because the chassis has no
            # motion that small. Non-zero here explains a residual error that
            # would otherwise look like drift. Meaningless for a planned return
            # — nothing was inverted — so it is omitted rather than reported as
            # a zero somebody could mistake for a perfect cancellation.
            "retrace_residual": ({
                k: jnum(v, 2) for k, v in retrace_residual(
                    [s for s in executed if not s.retrace]).items()}
                if (used_return or requested_return) == "retrace" else None),
            "start_pose": {"x_mm": jnum(start_pose[0], 1),
                           "y_mm": jnum(start_pose[1], 1),
                           "heading_deg": jnum(start_pose[2], 1)},
            "final_pose_error": err,
            "pose_assumed": bool(self.node.anchor.assumed),
            # The raw measurements, so an operator can see WHERE the error came
            # from rather than only that there was one. This is also the record
            # that would let someone re-derive the 0.6 % / +/-1-4 deg figures.
            "measured": [{"kind": s.kind,
                          "asked": jnum(s.target, 1),
                          "measured": jnum(s.measured, 1),
                          "retrace": s.retrace, "dock": s.dock,
                          "reason": s.reason,
                          "elapsed_s": jnum(s.elapsed_s, 2)} for s in executed],
        }
        if pose:
            payload["final_pose"] = {"x_mm": jnum(pose[0], 1),
                                     "y_mm": jnum(pose[1], 1),
                                     "heading_deg": jnum(pose[2], 1)}
        # AFTER AN ABORT, SAY HOW TO GET IT BACK -- AND DRIVE NOTHING.
        # An abort leaves the rover stopped wherever it stopped, and the return
        # legs live inside the same `try` the abort just unwound, so no return
        # happens. `home` is a first-class mission that plans a FRESH route from
        # the live pose, which is exactly the right tool here. It is NOT sent
        # automatically: an abort can mean an obstacle in the way or a wedged
        # sensor, and auto-driving a rover that has just failed is how a failure
        # becomes a collision. So the report carries the instruction, not the
        # motion. Two messages, because `request_abort` and the `finally` in
        # `_run` both disarm, and `arm` returns early in `_cmd_mission` rather
        # than falling through to the mission in the same payload.
        recovery = None
        if outcome == "aborted":
            recovery = (
                "the rover is stopped where it aborted and has DISARMED itself; "
                "no return was driven. Clear whatever stopped it, then send TWO "
                f"messages to fpms/{THING}/commands/mission: "
                '{"arm": true} and then {"name": "home"} '
                "to drive back to the start box (`home` plans a fresh route from "
                "the live pose). Nothing moves until you do.")
            payload["recovery"] = recovery
            payload["recovery_command"] = {
                "topic": f"fpms/{THING}/commands/mission",
                "send": [{"arm": True}, {"name": "home"}],
                "auto": False}
        log(f"mission {name!r} {outcome}: {reason}; {travelled:.0f}mm travelled, "
            f"{len(executed)} segments over {len(legs)} leg(s) "
            f"(last: {st.leg_name!r}), {elapsed:.1f}s")
        if recovery:
            log("RECOVERY: " + recovery)
        self.bus.publish("events/mission_done", payload, qos=1)
        self.bus.publish("telemetry/mission", self.node.snapshot())


# ======================================================================= MAIN
def main():
    if not HAVE_ROS:
        raise SystemExit(f"rclpy is required to run this service ({ROS_IMPORT_ERROR}). "
                         "Source /opt/ros/humble/setup.bash and set ROS_DOMAIN_ID=20.")
    if not HAVE_MQTT:
        raise SystemExit(f"paho-mqtt is required to run this service ({MQTT_IMPORT_ERROR}).")

    dom = os.environ.get("ROS_DOMAIN_ID")
    if dom != "20":
        # Not fatal — but on the wrong domain the node sees no topics at all and
        # every mission refuses with "link down", which is a confusing way to
        # discover an environment problem.
        log(f"WARNING: ROS_DOMAIN_ID={dom!r}, expected '20' — this rover's board "
            "publishes on domain 20 only")

    bus = Bus()
    bus.start()

    rclpy.init()
    node = MissionNode(bus)
    runner = MissionRunner(node, bus)
    node.runner = runner
    bus.on_command = runner.handle_command
    bus.on_lidar = node.on_lidar

    def _sig(_s, _f):
        log("signal: stopping any mission and zeroing the wire")
        node.shutdown.set()
        runner.request_abort(ABORT_SHUTDOWN)
        try:
            rclpy.shutdown()
        except Exception:
            pass

    signal.signal(signal.SIGTERM, _sig)
    signal.signal(signal.SIGINT, _sig)

    log(f"planner: {PLANNER} (grid {GRID_MM:.0f}mm, robot radius "
        f"{ROBOT_RADIUS_MM:.0f}mm, wall pad {WALL_PAD_MM:.0f}mm, wall band "
        f"{WALL_BAND_MM:.0f}mm, point pad {OCC_POINT_PAD_MM:.0f}mm, occupancy "
        f"TTL {OCC_TTL_S:.0f}s x{OCC_MIN_HITS} hits, <={REPLAN_MAX} "
        "replans/leg). "
        "A straight line is still planned whenever the straight line is clear; "
        "the search only runs when the grid says it is not, and an obstacle "
        f"with no route around it still ends the mission with {ABORT_OBSTACLE!r}.")
    log(f"planner cost model: one 90deg turn = "
        f"{turn_cost_mm(math.pi / 2.0):.0f}mm of driving (turn weight "
        f"{TURN_COST_WEIGHT:g}), clearance weight {CLEARANCE_COST_W:g} decaying "
        f"over {CLEARANCE_DECAY_MM:.0f}mm, hysteresis "
        f"{PLAN_HYSTERESIS_FRAC * 100:.0f}%, relaxation ladder "
        f"{'on' if PLAN_RELAX else 'OFF'}. Turns are priced because on this "
        "chassis they are the expensive motion, not the distance.")
    log(f"fpms_missions up: thing={THING} backend_default={DEFAULT_BACKEND} "
        f"cruise={CRUISE_MPS:.3f}m/s (wire {to_cmd(CRUISE_MPS):.4f}) "
        f"dock_step={DOCK_STEP_MM:.0f}mm")
    log(f"odom pose polarity ODOM_POSE_SIGN={ODOM_POSE_SIGN:+d} "
        + ("(the board integrates its position BACKWARDS: measured "
           "2026-08-05, a watched +50mm forward move reported -182mm). "
           "Distance is projected onto the anchor yaw plus the gyro delta, "
           "never onto the board's live orientation."
           if ODOM_POSE_SIGN < 0 else
           "(RAW board convention — every measured forward move so far has "
           "reported NEGATIVE with this setting)"))
    _tws_note = ("CONFIRMED by a real measured turn" if TURN_WIRE_SIGN_MEASURED
                 else "DERIVED from the 2026-08-01 rewiring, NOT measured; "
                      "_turn aborts on a wrong-way rotation past "
                      "%.0fdeg rather than trusting it" % TURN_WRONG_WAY_DEG)
    log(f"turn wire polarity TURN_WIRE_SIGN={TURN_WIRE_SIGN:+d} ({_tws_note}). "
        "Every commanded rotation is multiplied by this on the way to the wire, "
        "and the retrace replays MEASURED rotations through the very same sign, "
        "so outbound and return can never disagree about which way is positive.")
    log(f"gyro sign GYRO_SIGN={GYRO_SIGN:+d} applied to /imu "
        f"angular_velocity.z at the single read. {'MEASURED BY THE OPERATOR 2026-08-14: the m1 turn measured +33.1deg on a +38.6deg command -- same sign, so the wrong-way guard never fired -- while the chassis visibly rotated the OTHER way. Only an inverted gyro explains that.' if GYRO_SIGN < 0 else 'Board convention taken as-is; UNVERIFIED.'}")
    _byaw = node.board_yaw_deg()
    _byaw_age = node.board_yaw_age_s()
    log(f"TURN REFERENCE IS {TURN_REF!r} "
        + ("(FPMS_MISSION_TURN_REF). Every turn closes on /board_yaw, the "
           "board's FUSED ABSOLUTE yaw in degrees: the coast cut at "
           f"TURN_COAST_FACTOR={TURN_COAST_FACTOR:.2f}, the rotation-overrun "
           f"abort ({ROTATION_BUDGET_DEG:.0f}deg), the wrong-way abort "
           f"({TURN_WRONG_WAY_DEG:.0f}deg) and seg.measured -- the number the "
           "retrace replays -- ALL read the same wrap-safe shortest-arc delta "
           "((now-start+180)%360)-180, multiplied by "
           f"BOARD_YAW_SIGN={BOARD_YAW_SIGN:+d}. An absolute yaw needs no scale "
           "calibration, because a turn is a difference of two readings of it "
           "and the scale cancels exactly."
           if TURN_REF == "board_yaw" else
           "(FPMS_MISSION_TURN_REF=gyro). Turns close on the INTEGRATED /imu "
           "angular_velocity.z, WHICH IS KNOWN TO UNDER-READ TRUE ROTATION BY "
           "~4x -- see the next line. This path is selectable on purpose and "
           "is NOT trustworthy; it exists only as a fallback."))
    log("GYRO RATE PATH IS KNOWN BAD, MEASURED 2026-08-14: a turn asked "
        "38.7deg, the integrated /imu angular_velocity.z recorded measured="
        "36.0deg AFTER the settle, and the operator watched the chassis rotate "
        "~145deg -- the gyro integral UNDER-READS TRUE ROTATION BY ROUGHLY 4x. "
        "Because every turn guard read that one number, they failed together: "
        "the coast never cut in time, the overrun budget could never be "
        "exceeded, the wrong-way threshold was 4x harder to reach, and the "
        "rotation handed to the retrace was 4x too small. "
        + ("It is NOT what turns close on now." if TURN_REF == "board_yaw"
           else "IT IS WHAT TURNS ARE CLOSING ON RIGHT NOW."))
    log("board yaw source: "
        + (f"/board_yaw LIVE at {_byaw:+.1f}deg, {_byaw_age:.2f}s old, "
           f"/board_yaw_live={node.board_yaw_live}"
           if _byaw is not None else
           "/board_yaw has not arrived AT THIS INSTANT -- and this line is "
           "printed BEFORE rclpy.spin() starts, so on a healthy bridge that is "
           "expected and means nothing. The real test is re-run at every "
           "mission acceptance; watch for the '/board_yaw FIRST MESSAGE' line "
           "below. If it never appears, a route containing a turn will be "
           "REFUSED by name rather than falling back to the gyro, and a "
           "straight route still runs.")
        + f" Dead-attitude abort after {BOARD_YAW_STALE_S:.1f}s without a "
          "message, or immediately on /board_yaw_live=false, while turn duty "
          "is commanded. /board_yaw_live IS NEVER A PREFLIGHT GATE, and that "
          "is measured, not stylistic: the fused yaw ticks one LSB "
          "(0.00573deg) only about every 6s while the rover is PARKED, so over "
          "30s of a perfectly healthy stationary board it read false 574 times "
          "and true 151. Gating acceptance on it would refuse every turn "
          "before it started. It is meaningful ONLY while duty is commanded, "
          "when the yaw is moving fast; mission acceptance gates on TOPIC "
          "ARRIVAL alone. NOTE ALSO that nobody has yet rotated the rover "
          "since the fused yaw went live, so its RESPONSE to real rotation is "
          "unproven -- the in-loop dead-attitude guard is what makes finding "
          "that out cost one aborted segment instead of a mission.")
    if DUTY_TURN:
        log(f"RAW-DUTY TURNS are ON: _turn spins on /cmd_duty at "
            f"{CONTROL_HZ:.0f}Hz with "
            f"[-d,-d,+d,+d] x {TURN_DUTY:.0f} duty, d = sign(target) x "
            f"TURN_WIRE_SIGN({TURN_WIRE_SIGN:+d}) -- golden _spin. Golden's own "
            f"_TRN is {GOLDEN_TRN_POWER:.0f}, which EXCEEDS this bridge's "
            f"MAX_DUTY of {DUTY_MAX:.0f}; the bridge refuses the whole message "
            f"and zeroes the wire when any element is over, so it is CLAMPED to "
            f"{TURN_DUTY:.0f} rather than sent and refused. Rotation is closed "
            f"on {'/board_yaw, the board FUSED ABSOLUTE yaw' if TURN_REF == 'board_yaw' else 'the integrated /imu gyro, WHICH UNDER-READS ~4x'}, cut at TURN_COAST_FACTOR="
            f"{TURN_COAST_FACTOR:.2f}, then MEASURED after the settle and it is "
            f"the measurement the retrace replays.")
        log(f"raw-duty turn rate at {TURN_DUTY:.0f} duty is MEASURED at "
            f"{TURN_DUTY_RADPS:.3f}rad/s (2026-08-14: the aborted m1 turn made "
            f"33.1deg in the 7.69s the old backstop allowed). The segment "
            f"timeout is now derived from THAT, not from TURN_RADPS="
            f"{TURN_RADPS:.2f}rad/s, which is a /cmd_vel setpoint ~6x too fast "
            f"and gave a 38.6deg turn 7.7s for a motion needing ~9s -- it "
            f"aborted 5.5deg short every time. The wrong-way guard "
            f"(TURN_WRONG_WAY_DEG={TURN_WRONG_WAY_DEG:.0f}), rotation-overrun, "
            f"stall and dead-gyro guards are what bound this loop. If the first "
            f"measured turn OVERSHOOTS, the loop samples at "
            f"{CONTROL_HZ:.0f}Hz so a fast spin quantises coarsely: lower "
            f"FPMS_MISSION_TURN_DUTY rather than touching the coast factor.")
    else:
        log("RAW-DUTY TURNS are OFF (FPMS_MISSION_DUTY_TURN=0): turns run on "
            "/cmd_vel, through the dead zone and ramp that short bursts fail in.")
    log(f"arena {ARENA_W_MM:.0f} x {ARENA_H_MM:.0f}mm, grid "
        f"{node.occ.nx}x{node.occ.ny} cells of {node.occ.cell_mm:.0f}mm -- PER "
        f"AXIS. The wall pad {WALL_PAD_MM:.0f}mm is dropped within "
        f"{GOAL_WALL_EXEMPT_MM:.0f}mm of the leg's own target, because both "
        f"zones sit 135mm from two walls each and a rover {2*ROBOT_RADIUS_MM:.0f}"
        f"mm across cannot put its CENTRE there. Arena bounds and the whole "
        f"obstacle layer still apply inside that circle.")
    log(f"lidar self-filter {SELF_FILTER_MM:.0f}mm (<=), applied to the cone "
        f"guard AND the grid. The chassis returns 130-150mm at bins 194-197 on "
        f"every scan; the next real surface is 1220mm. NOTE this sits ABOVE "
        f"ROTATE_CLEAR_MM ({ROTATE_CLEAR_MM:.0f}mm), so the rotate guard can "
        f"now only fire on returns the filter has already removed -- it is "
        f"effectively inert and should be re-sized from the CHASSIS EDGE, not "
        f"the scanner, before it is relied on.")
    log(f"motion budgets: rotation {ROTATION_BUDGET_DEG:.0f}deg of correction "
        f"per phase on top of what the plan asked for (a drive's budget is "
        f"{DRIVE_ROTATION_BUDGET_DEG:.0f}), overshoot "
        f"{OVERSHOOT_ALLOW_MM:.0f}mm past the distance remaining, dead-gyro "
        f"spin abort below {TURN_GYRO_MIN_RADPS:.3f}rad/s for "
        f"{TURN_GYRO_DEAD_S:.1f}s of commanded turn duty.")
    log("odom SCALE is uncorrected and unresolved: 6.00 counts/mm (derived, "
        "30:1 gearbox assumed) vs 14.8 counts/mm (tape-measured over 800mm). "
        "Distances may read ~2.5x long. Settle it with a hand-push over a "
        "tape measure — it costs no battery.")
    if DUTY_CRAWL:
        log(f"RAW-DUTY CRAWL is ON: dock and return run on /cmd_duty at "
            f"{CRAWL_HZ:.0f}Hz, power {CRAWL_POWER:.0f} (dock) / "
            f"{CRAWL_RETURN_POWER:.0f} (return), distance from /wheel_ticks "
            f"x {TICK_MM:.5f}mm/tick ({1.0 / TICK_MM:.2f} ticks/mm), heading "
            f"held at KPH={CRAWL_KPH:.0f} clamped +/-{CRAWL_CORR_MAX:.0f} "
            f"duty. This is golden _fwd on this stack's topics.")
        _dfs = ("CONFIRMED by a wheels-up check" if DUTY_FORWARD_SIGN_MEASURED
                else "UNVERIFIED ON THIS BOARD -- golden's value, NOT measured")
        log(f"duty polarity DUTY_FORWARD_SIGN={DUTY_FORWARD_SIGN:+d} ({_dfs}). "
            "TEN-SECOND CHECK, WHEELS OFF THE GROUND: arm, then publish "
            "[18,18,18,18] on /cmd_duty for a second and watch the wheel "
            "tops. All four rolling FORWARD means +1 is right; all four "
            "rolling BACKWARD means set FPMS_MISSION_DUTY_FORWARD_SIGN=-1; "
            "the two sides opposing each other means the wiring, not this "
            "constant, and nothing should be driven until it is fixed.")
        _dts = ("CONFIRMED" if DUTY_TURN_SIGN_MEASURED
                else "UNVERIFIED -- a wrong value curves the crawl instead of "
                     "holding it, so a segment aborts past "
                     "%.0fdeg of drift rather than spiralling"
                     % CRAWL_RUNAWAY_DEG)
        log(f"duty steering polarity DUTY_TURN_SIGN={DUTY_TURN_SIGN:+d} "
            f"({_dts}).")
        log(f"lidar terminator: the dock stops when the FRONT clearance "
            f"reaches {DOCK_LIDAR_STOP_MM:.0f}mm, armed by whichever comes "
            f"FIRST -- the last {DOCK_LIDAR_HANDOVER_MM:.0f}mm of the encoder "
            f"target, or the front range entering the "
            f"{DOCK_LIDAR_ARM_MM:.0f}mm handover band. THIS IS "
            f"SCANNER-TO-TARGET, NOT BUMPER-TO-TARGET: the LiDAR sits behind "
            f"the nose. With nothing inside the stand-off the encoders finish "
            f"the segment.")
        log(f"dock owns the front cone: while a dock segment runs, and until "
            f"the rover next drives forward on a non-dock segment, the "
            f"front-cone abort drops from FRONT_STOP_MM ({FRONT_STOP_MM:.0f}mm) "
            f"to DOCK_FRONT_LIMIT_MM ({DOCK_FRONT_LIMIT_MM:.0f}mm) -- lowered, "
            f"never removed, and derived in the same expression as the "
            f"stand-off so the two cannot drift apart. The terminator stops "
            f"the rover at "
            f"{DOCK_LIDAR_STOP_MM:.0f}mm; the guard is the collision backstop "
            f"underneath it. Rear cone on reverse, rotate cone, estop, arm, "
            f"deadman, tick-staleness and heading-runaway are all untouched.")
        log(f"target exclusion (golden P5_TARGET_EXCLUDE_MM): returns within "
            f"{TARGET_EXCLUDE_MM:.0f}mm of the leg's own target are not folded "
            f"into the occupancy grid and cannot trip the front cone, so the "
            f"thing being docked against can no longer make its own goal "
            f"unreachable. Self-filter drops returns inside "
            f"{SELF_FILTER_MM:.0f}mm of the robot centre (golden "
            f"P5_ROBOT_FOOTPRINT_MM); returns outside the arena were already "
            f"dropped by the grid bounds.")
        log(f"crawl guards: burst cap from CRAWL_CAP_MPS={CRAWL_CAP_MPS:.3f} "
            f"m/s, timeout from CRAWL_MIN_MPS={CRAWL_MIN_MPS:.3f} m/s, "
            f"ticks stale at {TICKS_STALE_S:.1f}s (they arrive at 2Hz), "
            f"heading runaway at {CRAWL_RUNAWAY_DEG:.0f}deg. BOTH SPEED "
            "BOUNDS ARE NOW MEASURED, from the M2 run of 2026-08-14: 0.181 m/s "
            "at duty 18 and 0.243 m/s at duty 24, in-loop (elapsed_s includes "
            "the settle). CAP over-estimates them and MIN under-estimates them, "
            "so the cap is the tighter bound at every distance.")
        log(f"return: RETRACE_ONE_MOTION="
            f"{'on' if RETRACE_ONE_MOTION else 'OFF'} -- adjacent outbound "
            f"drives are merged into ONE reverse crawl (capped at "
            f"{RETRACE_MAX_MOTION_MM:.0f}mm), closed on encoder ticks, with "
            "the same gyro heading hold. It stops on the encoders and the "
            "arena fix plus home-trim is what recentres afterwards.")
    else:
        log("RAW-DUTY CRAWL is OFF (FPMS_MISSION_DUTY_CRAWL=0): docks run on "
            "the /cmd_vel burst staircase, which cannot crawl.")
    try:
        rclpy.spin(node)
    except Exception as e:
        log(f"spin ended: {e}")
    finally:
        # Ten zeros on the way out, for the same reason teleop sends them: the
        # last message the board received must be a stop.
        try:
            node.shutdown.set()
            node.stop_wire(10)
        except Exception:
            pass
        bus.stop()
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
