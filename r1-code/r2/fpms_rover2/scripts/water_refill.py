#!/usr/bin/env python3
"""Autonomous water refill, on the fpms_rover2 stack.

The operator's sequence, 2026-09-04:

    S4 up -> turn 90 LEFT -> forward 270mm -> S4 down (into the water)
    -> refill until the sensor says 70% OR 2 seconds, whichever is first
    -> back 315mm -> turn 90 RIGHT to face forward

    python3 scripts/water_refill.py           check everything, move NOTHING
    python3 scripts/water_refill.py --run     actually do it

This ADDS a script. It imports the proven modules and edits none of them, so
the M2 mission is byte-identical after installing this.

WHAT A 2 SECOND REFILL ACTUALLY DOES
-----------------------------------
waterd does not hold the pump on. It PULSES it: PULSE_ON_MS 1500 on,
PULSE_OFF_MS 900 off, and it only reads the level during the OFF window,
because running the pump depresses the reading by 35-50 counts - more than
the progress threshold, so a sample taken while pumping is worthless.

So REFILL_MAX_S = 2.0 buys exactly ONE 1500ms squirt and then trips
"maxtime" in the middle of the first cycle, before a single clean sample
exists. It puts water in. It cannot verify that it did.

And the 70% early stop CANNOT fire inside 2 seconds. waterd arms that test
only after REFILL_GRACE_MS (12s), deliberately: its own note records one
1.5s pulse splashing the probe to lvl 1945 / pct 99 from a genuinely EMPTY
tank (dry ref 373), the refill quitting as "full" 2.05s in, and the reading
then decaying ~1 count/s for minutes. Observed again here 2026-09-04: the
level read 1341 during the pulse and settled to 1165 within a minute.

The probe also drifts with its own temperature. From a cold boot it climbed
462 -> 1119 raw (5% -> 45%) in four minutes with the pump OFF while the
board warmed 27.7 -> 31.7 C: about +23 raw counts per degree C. It steadies
once warm.

Two consequences worth remembering:
  * A DRY TANK CAN READ FULL. Judge a refill by the raw counts before and
    after, once settled - never by the percentage during the pump.
  * A VERIFIED refill needs ~15s (--max-s 15), long enough for the grace to
    expire and for waterd's own stall and full tests to arm. The 2 second
    default is the operator's, and it is a squirt, not a measured fill.

PROVEN 2026-09-04 20:25: one 2s pulse took the tank 852 -> 1426 raw,
29% -> 64%, a rise of +574 counts. So the 2s squirt DOES deliver real
water once the refill pump is actually running. At that rate a second
pulse overshoots the 70% target, which is now reachable: with the probe
alive, --max-s 15 lets waterd's own "full" test stop it ON 70% instead of
on the clock.

TWO FAILURES THAT WASTED AN EVENING, BOTH LOOKING LIKE "THE REFILL FAILED"
-------------------------------------------------------------------------
1. THE PROBE LATCHES. It sat at 31-37 raw against a dry reference of 373
   for eight runs and every refill reported "+0 counts". It was not dead
   and the tank was not empty: the board had latched, eventually raising
   fault=STUCK_VALUE, and a single POST /clear brought it straight back to
   979 raw / 37%. If the level is pinned and implausible, CLEAR THE BOARD
   before concluding anything about the water.

2. THE PUMP CAN BE COMMANDED AND STILL NOT RUN. The board accepted
   REFILL:3000, answered "OK refill on 3000" - so refillStart() ran and
   PIN_REFILL went HIGH - and then answered "OK refill off maxtime" in the
   same breath while its ST line still read IDLE. waterd was healthy
   throughout and reported reason=maxtime, which reads exactly like a
   normal 2s bound expiring. The tell is the BOARD STATE: a working refill
   shows ST REFILL / refill=1, the way a working spray shows ST SPRAY /
   spray=1. Watch the state, not waterd's return value.

WHAT THIS REFUSES TO DO
-----------------------
* It will not run if nothing subscribes to /servo_s4 (was /servo_s1 until 2026-10-01). The tube then cannot
  deploy, and a refill that "worked" with the tube stowed is worse than one
  that refused, because it looks like a pass.
* It will not drive on a failed pre-flight, and it disarms in a finally
  block, so a crash or Ctrl-C still leaves the wheels gated.
* It faces forward by turning to an ABSOLUTE heading, never a relative -90.
  Two relative 90s do not cancel - they compound whatever the first one got
  wrong. The heading recorded before the first turn is the truth to come
  back to.
"""
import argparse
import json
import os
import sys
import time
import urllib.request

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import rclpy
from std_msgs.msg import Int32

from fpms_rover2 import geometry as G
from fpms_rover2 import safety as S
from fpms_rover2.estimator import PoseEstimator
from fpms_rover2.motion import StrongTurn, StraightDrive
from fpms_rover2 import ros_node as R

TURN_DEG = 90.0
TURN_TOL_DEG = 1.5         # the tube has to point AT the water. 9 deg over
                           # 270mm is 42mm of lateral miss, which is the
                           # difference between the tube in the tank and the
                           # tube on the floor beside it.
FORWARD_MM = 270.0         # OPERATOR 2026-09-04. Out and back are NOT the
BACK_MM = 315.0            # same: the return is 45mm longer, so the rover
                           # finishes that much further back than it started.
                           # Deliberate - do not "fix" it to match.

# 2026-10-01 (operator): the refill uses S4, not S1. On S4 a LOWER number is
# physically UP. Positions from the operator's calibration run that evening:
# 90 = half way up (carried while driving), 180 = all the way down (in the
# water). S1 is no longer moved by the refill.
SERVO_TOPIC = "/servo_s4"
SERVO_NAME = "S4"
SERVO_DEPLOY = 180         # down, into the water   CONFIRMED 2026-10-01
SERVO_STOW = 90            # up, for driving        CONFIRMED 2026-10-01
SERVO_SETTLE_S = 1.5       # let it travel before the pump runs
SERVO_REPEATS = 2          # the bridge already writes 3x per message

REFILL_MAX_S = 2.0         # OPERATOR: "full stop after 2 seconds". See the
                           # docstring: this is one pulse, unverifiable.
TARGET_PCT = 70            # ...or here, if the sensor gets there first
POLL_S = 0.1
SETTLE_S = 1.5             # let the wetted probe decay before reading "after"
WATERD = "http://127.0.0.1:8087"


def waterd(path, method="GET", timeout=8.0):
    req = urllib.request.Request(WATERD + path, method=method)
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read().decode())


def water_status(log=None):
    try:
        return waterd("/status")
    except Exception as e:
        if log:
            log("  waterd unreachable: %s" % e)
        return None


def read_sensor(log, samples=4, gap_s=0.5):
    """Report the ESP32, and say whether it is actually reporting.

    Returns the last status dict, or None. A sensor that never changes across
    samples is as suspicious as one that drifts - both mean the number is not
    the water.
    """
    seen = []
    last = None
    for i in range(samples):
        s = water_status(log)
        if s is None:
            break
        last = s
        seen.append(s.get("raw"))
        line = s.get("last_line") or ""
        tc = line.split("tC=")[-1].split()[0] if "tC=" in line else "?"
        log("  sample %d: raw=%-5s pct=%-3s state=%-8s tC=%s"
            % (i + 1, s.get("raw"), s.get("pct"), s.get("state"), tc))
        if i < samples - 1:
            time.sleep(gap_s)
    if last is None:
        log("  ESP32: NO READING - waterd did not answer.")
        return None
    if not last.get("connected"):
        log("  ESP32: waterd answers but the board is NOT connected.")
        return last
    span = (max(seen) - min(seen)) if seen else 0
    log("  ESP32 connected on %s" % (last.get("port") or "?").split("/")[-1])
    log("  dry=%s full=%s low=%s targ=%s fault=%s"
        % (last.get("dry"), last.get("full"), last.get("low"),
           last.get("targ"), last.get("fault")))
    log("  raw moved %d counts across %d samples" % (span, len(seen)))
    if span > 15:
        log("  NOTE: the level is drifting with nothing pumping. This probe")
        log("        tracks its own temperature. Judge the refill by the RAW")
        log("        counts below, never by the percentage.")
    return last


def servo_ready(node, log):
    n = node.count_subscribers(SERVO_TOPIC)
    log("  %s subscribers: %d" % (SERVO_TOPIC, n))
    return n > 0


def set_servo(chassis, pub, value, log):
    for _ in range(SERVO_REPEATS):
        pub.publish(Int32(data=int(value)))
        chassis.pump(0.15)
    log("  servo %s -> %d (sent %dx)" % (SERVO_NAME, value, SERVO_REPEATS))


def refill(log):
    """Pump. Ends at TARGET_PCT or REFILL_MAX_S, whichever comes first."""
    before = water_status(log)
    if before is None:
        log("  NOT PUMPING: no reading from waterd.")
        return False
    log("  before: raw %s  pct %s%%" % (before.get("raw"), before.get("pct")))
    try:
        r = waterd("/refill?max=%.1f" % REFILL_MAX_S, method="POST")
        log("  waterd: %s" % json.dumps(r)[:160])
    except Exception as e:
        log("  REFILL FAILED: %s" % e)
        return False

    # POLL refill_run.active, NOT the top-level "refill".
    #
    # There are two flags and they are not the same one. "refill" is the
    # BOARD's, parsed out of its periodic ST line, and it lags the command by
    # more than a poll interval. refill_run.active is waterd's own loop flag,
    # set before /refill even answers. Run 1 of this script polled the board's
    # flag, read the stale zero 0.4s in, called it "waterd ended it itself"
    # and then sent /refill/off - killing a pump that had just started. waterd
    # recorded the truth as reason "host": the host stopped it. That was this
    # script.
    t0 = time.time()
    peak = -1.0
    why = None
    ended_itself = False
    while time.time() - t0 < REFILL_MAX_S + 0.5:
        time.sleep(POLL_S)
        s = water_status()
        if s is None:
            continue
        pct = float(s.get("pct") or 0.0)
        peak = max(peak, pct)
        run = s.get("refill_run") or {}
        if not run.get("active"):
            ended_itself = True
            why = "waterd ended it: %s" % (run.get("reason") or "?")
            break
        if pct >= TARGET_PCT:
            why = "sensor reached %.0f%% (NOT trusted this early - see the " \
                  "module docstring)" % pct
            break
    if why is None:
        why = "time bound (%.1fs)" % REFILL_MAX_S

    # Only stop it if it is still going. Sending /refill/off to a finished run
    # overwrites waterd's real reason with "host" and loses why it stopped.
    if not ended_itself:
        try:
            waterd("/refill/off", method="POST")
        except Exception as e:
            log("  could not send refill/off: %s" % e)

    # The probe reads HIGH while wetted and decays for a while afterwards, so
    # an "after" taken immediately is the splash, not the tank.
    time.sleep(SETTLE_S)

    after = water_status(log) or {}
    run = (after.get("refill_run") or {})
    rose = (after.get("raw") or 0) - (before.get("raw") or 0)
    log("  stopped: %s" % why)
    log("  waterd verdict: reason=%s start_lvl=%s end_lvl=%s"
        % (run.get("reason"), run.get("start_lvl"), run.get("end_lvl")))
    log("  after:  raw %s  pct %s%%  (peak %.0f%%)"
        % (after.get("raw"), after.get("pct"), peak))
    log("  level moved %+d raw counts (settled %.1fs after the pump)"
        % (rose, SETTLE_S))
    if REFILL_MAX_S < 12.0:
        log("  NOTE: %.1fs is ~%d pump pulse(s) and is BELOW waterd's %.0fs"
            % (REFILL_MAX_S, max(1, int(REFILL_MAX_S / 2.4)), 12.0))
        log("        grace, so neither its full nor its stall test armed.")
        log("        This is a squirt, not a measured fill. --max-s 15 to")
        log("        get a refill waterd will actually judge.")
    if rose < 20:
        log("  WARNING: the level barely moved. Either the tube is not in the")
        log("  water or nothing pumped. Do NOT just re-run it - that is how a")
        log("  pump is destroyed dry.")
    return True


def main():
    global REFILL_MAX_S, TARGET_PCT, FORWARD_MM, BACK_MM
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", action="store_true", help="actually move")
    ap.add_argument("--sensor-only", action="store_true",
                    help="read the ESP32 and exit. Starts no ROS node.")
    ap.add_argument("--stay", action="store_true",
                    help="stop at the water: leave the tube deployed and do "
                         "not reverse or turn back")
    ap.add_argument("--force", action="store_true",
                    help="drive even if pre-flight raised a note")
    ap.add_argument("--max-s", type=float, default=REFILL_MAX_S,
                    metavar="S",
                    help="pump bound in seconds (default %.1f). Below 12 "
                         "waterd cannot judge the result - use 15 for a "
                         "refill that is actually measured." % REFILL_MAX_S)
    ap.add_argument("--target-pct", type=int, default=TARGET_PCT,
                    metavar="PCT", help="early stop (default %d)"
                                        % TARGET_PCT)
    ap.add_argument("--forward-mm", type=float, default=FORWARD_MM,
                    metavar="MM", help="approach leg (default %.0f)"
                                       % FORWARD_MM)
    ap.add_argument("--back-mm", type=float, default=BACK_MM,
                    metavar="MM", help="return leg (default %.0f)" % BACK_MM)
    a = ap.parse_args()

    REFILL_MAX_S = a.max_s
    TARGET_PCT = a.target_pct
    FORWARD_MM = a.forward_mm
    BACK_MM = a.back_mm

    t0 = time.time()

    def log(*args):
        msg = " ".join(str(x) for x in args)
        stamp = "%s %6.1fs " % (time.strftime("%H:%M:%S"), time.time() - t0)
        for line in msg.split("\n"):
            print(stamp + line, flush=True)

    log("ESP32 WATER SENSOR")
    w = read_sensor(log)
    if a.sensor_only:
        return 0 if w else 1

    rclpy.init()
    node = R.RoverNode()
    chassis = R.Chassis(node, log=log)
    pose = PoseEstimator()
    perc = R.Perception(node, pose, log=log)
    act = R.Actuators(node, log=log)
    pub = node.create_publisher(Int32, SERVO_TOPIC, 10)
    chassis.pump(1.0)

    try:
        log("")
        log("PRE-FLIGHT")
        ok, notes = R.preflight(node, chassis, perc, log=log)
        if notes:
            log("  notes: %s" % "; ".join(notes))
        ok_servo = servo_ready(node, log)
        if not ok_servo:
            log("")
            log("REFUSING: nothing subscribes to %s, so the tube CANNOT"
                % SERVO_TOPIC)
            log("deploy. Check fpms-stm32-bridge is running and owns it.")
            return 1
        if w is None:
            log("REFUSING: no water sensor, so no refill can be judged.")
            return 1
        if not ok:
            log("PRE-FLIGHT FAILED - not driving.")
            return 1
        if notes and a.run and not a.force:
            log("Pre-flight passed with notes. --force to drive anyway.")
            return 1

        # How much room is there to go forward 230mm? The forward guard
        # aborts a leg at FRONT_STOP_MM, so anything closer than
        # 230 + FRONT_STOP means this leg cannot finish. Say so BEFORE
        # arming rather than discovering it half way.
        s = chassis.fresh_scan(timeout=5.0)
        if s is not None:
            ahead = S.corridor_clear_mm(s.ranges, s.angle_min,
                                        s.angle_increment, s.range_max,
                                        0.0, S.CORRIDOR_HALF_MM, 2000.0)
            need = FORWARD_MM + S.FRONT_STOP_MM
            log("  ahead now: %s (this is BEFORE the left turn)"
                % ("%.0fmm" % ahead if ahead else "clear past 2000mm"))
            log("  a %.0fmm leg needs %.0fmm of it" % (FORWARD_MM, need))

        log("")
        log("PRE-FLIGHT OK")
        if not a.run:
            log("(check only - nothing moved. --run to do it.)")
            return 0

        if not act.arm(True):
            log("could not arm")
            return 1

        turn = StrongTurn(chassis, pose, log=log)
        drive = StraightDrive(chassis, pose, log=log)
        h0 = pose.heading
        log("")
        log("heading to come back to: %+.1f" % h0)

        log("")
        log("0. %s up before moving" % SERVO_NAME)
        set_servo(chassis, pub, SERVO_STOW, log)
        time.sleep(SERVO_SETTLE_S)

        log("")
        log("1. turn %.0f LEFT" % TURN_DEG)
        ok1, got, why = turn.by(+TURN_DEG, "turn left", tol=TURN_TOL_DEG)
        log("   %s (%s), heading %+.1f" % ("ok" if ok1 else "SHORT", why, got))
        if not ok1:
            log("   ABORTING before the water: a short turn puts the tube")
            log("   beside the tank, not in it.")
            return 1

        log("")
        log("2. forward %.0fmm" % FORWARD_MM)
        ok2, moved, why = drive.go(FORWARD_MM, label="approach the water")
        log("   moved %.0fmm (%s)" % (moved, why))
        if not ok2:
            log("   ABORTING: did not reach the water.")
            return 1

        log("")
        log("3. %s down - into the water" % SERVO_NAME)
        chassis.stop()
        set_servo(chassis, pub, SERVO_DEPLOY, log)
        time.sleep(SERVO_SETTLE_S)

        log("")
        log("4. refill (%d%% or %.1fs, whichever first)"
            % (TARGET_PCT, REFILL_MAX_S))
        refill(log)

        if a.stay:
            log("")
            log("STOPPING HERE as asked - tube left DEPLOYED, rover not moved")
            log("back. Stow it with:")
            log("    ros2 topic pub --once %s std_msgs/msg/Int32 '{data: %d}'"
                % (SERVO_TOPIC, SERVO_STOW))
            return 0

        log("")
        log("5. %s up - out of the water before backing off" % SERVO_NAME)
        set_servo(chassis, pub, SERVO_STOW, log)
        time.sleep(SERVO_SETTLE_S)

        log("")
        log("6. back %.0fmm" % BACK_MM)
        ok3, moved, why = drive.go(BACK_MM, reverse=True, label="back off")
        log("   moved %.0fmm back (%s)" % (moved, why))

        # 7. ABSOLUTE, not a relative -90. See the module docstring.
        log("")
        log("7. turn %.0f RIGHT to face forward (absolute %+.1f)"
            % (TURN_DEG, h0))
        for attempt in range(1, 4):
            off = G.diff_deg(h0, pose.heading)
            if abs(off) <= 2.0:
                log("   facing forward: %+.1f deg off - good" % off)
                break
            log("   attempt %d: %+.1f deg off" % (attempt, off))
            turn.to_bearing(h0, "face forward (%d)" % attempt,
                            tol=TURN_TOL_DEG)
        return 0
    finally:
        try:
            chassis.stop()
            if not a.stay:
                set_servo(chassis, pub, SERVO_STOW, log)
            act.arm(False)
        except Exception:
            pass
        log("")
        log("finished at %s" % pose.describe())
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    sys.exit(main())
