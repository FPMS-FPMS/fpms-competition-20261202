#!/usr/bin/env python3
"""FPMS autonomous water refill.

The operator's sequence, 2026-09-01:

    turn 90 LEFT -> forward 300mm slowly -> deploy the tube on S1
    -> refill until 70% or 3s -> back 300mm -> turn 90 RIGHT

    python3 water_refill.py            check everything, move NOTHING
    python3 water_refill.py --run      actually do it

WHAT THIS REFUSES TO DO, AND WHY
--------------------------------
* It will not run if NOTHING SUBSCRIBES TO /servo_s1. The bridge did not
  subscribe until patch_bridge_servo.py was deployed; before that every servo
  command from ROS went nowhere, silently. A refill that "worked" with the tube
  still stowed is worse than one that refused, so this checks the subscriber
  count and fails closed.
* It will not pump longer than REFILL_MAX_S. waterd bounds this on the BOARD
  (REFILL:<ms> arms a deadman) AND aborts on its own if the level does not
  rise by REFILL_MIN_RISE counts within REFILL_STALL_MS - real dry-run
  protection that does not depend on this script staying alive.
* "Until 70%" is an EARLY STOP, never the only stop. waterd's own notes explain
  why a level-targeted refill is not trusted: a stuck sensor makes it either
  refuse at once or run forever. The tank currently reads 33 against a dry
  reference of 373, which is that failure case, so expect the time bound to be
  what actually ends the pump.

The drive primitives are route_mission's, so the guards, the body-clearance
turn floor and the arena clamp all apply here too. route_mission has a
__main__ guard, so importing it runs nothing.
"""
import argparse
import json
import math
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Int32

import route_mission as RM

TURN_DEG = 90.0
TURN_TOL_DEG = 1.5         # the tube has to point AT the water: run-1 stopped
                           # 9 deg short of 180 on a 3 deg tolerance, and 9 deg
                           # over 300mm is 47mm of lateral miss
FORWARD_MM = 300.0
BACK_MM = 350.0            # operator, after the first good run

SERVO_TOPIC = "/servo_s1"
# MEASURED ON THE ROVER 2026-09-01, operator watching the tube: 90 deploys,
# 0 stows, and a SINGLE command is enough - the bridge's 3 writes per message
# are sufficient, so this does not need to spam it. An earlier "it only moved
# on the 3rd try" turned out to be the 3rd ANGLE in a sweep (0, 45, 90) rather
# than the 3rd write: 0 and 45 both sit near stow, so nothing visibly moved
# until 90. Retested with one isolated command and it deployed first time.
SERVO_DEPLOY = 90          # tube down   CONFIRMED
SERVO_STOW = 0             # tube up     CONFIRMED
SERVO_SETTLE_S = 1.5       # let it travel before pumping
SERVO_REPEATS = 2          # the bridge already writes 3x per message

REFILL_MAX_S = 3.0         # waterd takes SECONDS as ?max=, not milliseconds
TARGET_PCT = 70            # waterd targets STATE["targ"]; set it with CAL TARG
POLL_S = 0.2


def _log(m):
    print(m, flush=True)


def servo_ready(node):
    """Is anything actually listening on the servo topic?"""
    n = node.count_subscribers(SERVO_TOPIC)
    _log("  %s subscribers: %d" % (SERVO_TOPIC, n))
    return n > 0


def set_servo(node, pub, value):
    for _ in range(SERVO_REPEATS):
        pub.publish(Int32(data=int(value)))
        node.pump(0.15)
    _log("  servo S1 -> %d (sent %dx)" % (value, SERVO_REPEATS))


def water():
    try:
        return RM._waterd("/status")
    except Exception as e:
        _log("  waterd unreachable: %s" % e)
        return None


def refill(node):
    """Pump, stopping at TARGET_PCT or when waterd's own bound expires."""
    before = water()
    if before is None:
        return False
    _log("  before: raw %s pct %s%% state %s"
         % (before.get("raw"), before.get("pct"), before.get("state")))
    # waterd refills to STATE["targ"], so ask the board for the operator's
    # 70% rather than reimplementing the target here. CAL TARG is the board's
    # own command; waterd just relays it.
    try:
        RM._waterd("/cmd?c=CAL%%20TARG%%20%d" % TARGET_PCT, method="POST")
        _log("  target set to %d%%" % TARGET_PCT)
    except Exception as e:
        _log("  could not set the target (%s) - the time bound still applies"
             % e)
    try:
        r = RM._waterd("/refill?max=%.1f" % REFILL_MAX_S, method="POST")
        _log("  waterd: %s" % json.dumps(r)[:200])
    except Exception as e:
        _log("  REFILL FAILED: %s" % e)
        return False

    t0 = time.time()
    best = -1.0
    while time.time() - t0 < REFILL_MAX_S + 2.0:
        time.sleep(POLL_S)
        s = water()
        if s is None:
            continue
        pct = float(s.get("pct") or 0.0)
        if pct > best:
            best = pct
        if not s.get("refill"):
            _log("  waterd ended the refill itself (state %s)"
                 % s.get("state"))
            break
        if pct >= TARGET_PCT:
            _log("  reached %.0f%% - stopping early" % pct)
            try:
                RM._waterd("/refill/off", method="POST")
            except Exception:
                pass
            break
    after = water() or {}
    _log("  after:  raw %s pct %s%% (peak %.0f%%)"
         % (after.get("raw"), after.get("pct"), best))
    rose = (after.get("raw") or 0) - (before.get("raw") or 0)
    _log("  level moved %+d raw counts" % rose)
    if rose < 20:
        _log("  WARNING: the level barely moved. Either the tube is not in")
        _log("  the water, or the sensor is not reading - do NOT just re-run")
        _log("  it, that is how a pump gets destroyed dry.")
    return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", action="store_true", help="actually move")
    ap.add_argument("--stay", action="store_true",
                    help="stop at the water: skip the stow, reverse and turn "
                         "back, so the tube stays in and the position can be "
                         "judged or the refill repeated")
    a = ap.parse_args()

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n = RM.Route()
    n.pump(1.5)
    pub = n.create_publisher(Int32, SERVO_TOPIC, 10)
    n.pump(0.5)

    _log("PRE-FLIGHT")
    s = n.fresh_scan(timeout=10.0)
    _log("  LiDAR: %s" % ("%d returns" % len(s.ranges) if s else "SILENT"))
    pose = n.here()
    _log("  pose: %s" % ("arena (%.0f, %.0f) heading %+.1f" % pose if pose
                         else "unknown"))
    ok_servo = servo_ready(n)
    w = water()
    if w:
        _log("  water: raw %s pct %s%% (dry %s, full %s)"
             % (w.get("raw"), w.get("pct"), w.get("dry"), w.get("full")))
    if not ok_servo:
        _log("")
        _log("REFUSING: nothing subscribes to %s, so the tube CANNOT deploy."
             % SERVO_TOPIC)
        _log("Deploy the bridge servo patch first:")
        _log("    python3 /home/ubuntu/fpms_brain/patch_bridge_servo.py")
        _log("    sudo systemctl restart fpms-stm32-bridge")
        return 1
    if s is None or pose is None:
        _log("REFUSING: no LiDAR or no pose.")
        return 1
    _log("")
    _log("PRE-FLIGHT OK")
    if not a.run:
        _log("(check only - nothing moved. --run to do it.)")
        return 0

    rc = 1
    try:
        if not n.arm(True):
            _log("could not arm")
            return 1
        _log("")
        _log("1. turn 90 LEFT")
        p = n.here()
        n.turn_to(RM.R.ang_diff_deg(p[2] + TURN_DEG, 0.0), "turn left",
                  tol=TURN_TOL_DEG)

        _log("2. forward %.0fmm" % FORWARD_MM)
        # NO min_lead HERE. APPROACH_LEAD_MM is 230mm, tuned for the long
        # dock approach where cutting early keeps the rover out of the node.
        # On a 300mm move it sets the cut at 70mm, and run-1 of this script
        # drove 223mm of the 300 asked - the tube finished 77mm short, which
        # is a good way to dip it into the floor next to the water instead of
        # into it. The learned lead is the right one for a leg this short.
        n.drive(FORWARD_MM, "approach the water")

        _log("3. deploy the tube")
        n.stop()
        set_servo(n, pub, SERVO_DEPLOY)
        time.sleep(SERVO_SETTLE_S)

        _log("4. refill (<=%.1fs, target %d%%)" % (REFILL_MAX_S, TARGET_PCT))
        refill(n)

        if a.stay:
            _log("")
            _log("STOPPING HERE as asked - tube left DEPLOYED, rover not moved")
            _log("back. Re-run the pump alone with:")
            _log("    curl -X POST 'http://127.0.0.1:8087/refill?max=3'")
            _log("and stow the tube with:")
            _log("    ros2 topic pub --once /servo_s1 std_msgs/msg/Int32 "
                 "'{data: 0}'")
            rc = 0
            return rc

        _log("5. stow the tube")
        set_servo(n, pub, SERVO_STOW)
        time.sleep(SERVO_SETTLE_S)

        _log("6. back %.0fmm" % BACK_MM)
        n.back_out(BACK_MM)

        # 7. FACE FORWARD - an ABSOLUTE heading, not a relative -90.
        # turn_to scales its request by TURN_TRIM (0.93), so it converges on
        # 93% of whatever it is asked for: the outbound "90 left" landed at
        # +172.5 instead of +180. Two relative 90s therefore do NOT cancel,
        # they compound. Asking for the absolute home heading and retrying
        # removes the accumulated error instead of doubling it.
        _log("7. face forward")
        for attempt in range(1, 4):
            p = n.here()
            if p is None:
                break
            off = RM.R.ang_diff_deg(RM.HOME_HEADING_DEG, p[2])
            if abs(off) <= 2.0:
                _log("   facing forward: %+.1f deg off - good" % off)
                break
            _log("   attempt %d: %+.1f deg off forward" % (attempt, off))
            n.turn_to(RM.HOME_HEADING_DEG, "face forward (%d)" % attempt,
                      tol=TURN_TOL_DEG)
        rc = 0
    finally:
        try:
            n.stop()
            if not a.stay:
                set_servo(n, pub, SERVO_STOW)
            n.arm(False)
        except Exception:
            pass
        p = n.here()
        if p:
            _log("")
            _log("finished at arena (%.0f, %.0f) heading %+.1f" % p)
        try:
            rclpy.shutdown()
        except Exception:
            pass
    return rc


if __name__ == "__main__":
    sys.exit(main())
