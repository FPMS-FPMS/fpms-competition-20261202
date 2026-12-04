#!/usr/bin/env python3
"""Autonomous water refill, on the fpms_rover2 stack.

The operator's sequence, 2026-09-04:

    S4 up -> turn 90 LEFT -> forward 160mm -> S4 down (into the water)
    -> refill until the sensor says 70% OR 2 seconds, whichever is first
    -> back 205mm -> turn 90 RIGHT to face forward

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
import argparse, signal
import json
import math
import os
import sys
import time
import urllib.request

# 2026-11-21 audit (operator): use M2's package - board-spin + gyro-stop turns, the LiDAR sign fix, a silent LiDAR stops.
# FPMS_R2_OLD_PKG=1 = the old ~/fpms_rover2 package.
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))) if os.environ.get("FPMS_R2_OLD_PKG") == "1"
                else os.path.expanduser("~/m2-flawless/fpms_rover2"))

import rclpy
from std_msgs.msg import Int32

from fpms_rover2 import geometry as G
from fpms_rover2 import safety as S
from fpms_rover2.estimator import PoseEstimator
from fpms_rover2.motion import StrongTurn, StraightDrive
from fpms_rover2 import motion as _M
# 2026-11-20 operator: "it took too long to turn". At the booth the wall is <200 mm from the body during both
# 78 deg turns, so every burst was the close-mode 0.30 s + 0.9 s settle (~4 deg per 1.45 s: 30 s a turn). For the
# REFILL only: longer close bursts and a shorter settle (M2 runs on 0.6 s settle). The 60 mm floor is unchanged.
_M.TURN_CLOSE_BURST_S = float(os.environ.get("FPMS_REFILL_CLOSE_BURST_S", "0.6"))
_M.TURN_SETTLE_S = float(os.environ.get("FPMS_REFILL_TURN_SETTLE_S", "0.6"))
from fpms_rover2 import ros_node as R

TURN_DEG = 80.0  # 2026-11-22 operator: 90 put the tube past/beside the bowl - "I need a 85 degree turn" (78 underturned)          # 2026-11-20 WRO booth, operator after the failed refill: "Instead of turning 90 degrees, now it needs to turn 78 degrees." Was 90.0
TURN_TOL_DEG = 1.5         # the tube has to point AT the water. 9 deg over
                           # 270mm is 42mm of lateral miss, which is the
                           # difference between the tube in the tank and the
                           # tube on the floor beside it.
# 2026-10-25 operator: 270 too close -> 240; 240 drove 249 and was 80 mm too close -> 160, back 205 (same 45 mm extra).
# 2026-11-20 WRO test booth (operator chose "change the refill"): the wall is 11 cm behind HOME and the 90 deg turn
# on HOME stopped at +22 deg (back corner 53 mm from the wall, floor 60). Drive this far forward FIRST, turn there;
# step 7b's closed-loop "back onto HOME" brings it back. The bowl moves the same distance forward. 0 = old way.
PRE_FWD_MM = float(os.environ.get("FPMS_REFILL_PRE_FWD_MM", "100"))
PRE_GAP_MM = 180.0           # 2026-11-22: room-to-turn leaves this much behind the body (15:19 + 15:44 turned at ~180)
PRE_GAP_SLACK_MM = 15.0      # ...topped up once if it ends more than this short
PRE_FWD_MIN_MM = 60.0        # bounds on the room-to-turn move
PRE_FWD_MAX_MM = 160.0
BACKOFF_WAIT_S = 10.0       # 2026-11-22: back-off blocked (a person behind) -> wait this long for it to clear...
BACKOFF_RETRIES = 3         # ...this many times, then reverse the rest
STALL_AT_WATER_MM = 60.0    # 2026-11-22: a stall this close to the end of the approach = against the bowl's stand
STEP7_OK_DEG = 6.0          # 2026-11-22: turn 7 this close (last degrees refused beside the wall) still goes onto HOME
POST_PUMP_RECOVER_S = 6.0    # 2026-11-25: after the pump, wait up to this for a fresh scan (USB recovered) before driving
APPROACH_TOL_MM = 30.0     # 2026-11-21 audit: an approach this much short = the tube may miss the bowl -> no pump
FORWARD_MM = 140.0         # 2026-11-29b op "wayyy too far, ~50mm closer" (log: drove 198mm, barely got water) 190->140; 2026-11-29 op "wayy too close to zone" 40mm sooner 230->190; 2026-11-27 operator: "went 50mm too close to bowl" (280 -> 230). 2026-11-22 18:49: "70mm too close" (350 -> 280). Before:         # 2026-11-22: 393 -> 350 for the 85 deg turn (the stand stalled it at 349-363; 15:19 filled at 360). Was:         # 2026-11-20 operator after the auto-refill: "it should have gone 100 mm closer" (was 293)
_FORWARD_MM_1112 = 293.0         # operator 2026-11-12 20:30: exactly 23 mm closer than 270 (drove 269). 300 drove 310 = 30 mm too close
_OLD_FORWARD_MM = 160.0         # OPERATOR 2026-09-04. Out and back are NOT the
BACK_MM = 318.0            # FORWARD + 25 (the return stays 25 mm longer)
_OLD_BACK_MM = 185.0            # same: the return is 25mm longer, so the rover
                           # (2026-10-26 operator: 205 went back ~20 mm too far)
                           # finishes that much further back than it started.
                           # Deliberate - do not "fix" it to match.

# 2026-10-01 (operator): the refill uses S4, not S1. On S4 a LOWER number is
# physically UP. Positions from the operator's calibration run that evening:
# 90 = half way up (carried while driving), 180 = all the way down (in the
# water). S1 is no longer moved by the refill.
SERVO_TOPIC = "/servo_s4"
SERVO_NAME = "S4"
SERVO_DEPLOY = 0           # down, into the water. Operator 2026-10-26 21:45, looking at the arm:
                           # "as high as possible and as low as possible are mixed up" - on S4 0 is
                           # the LOWEST and 180 the HIGHEST (the 2026-10-01 note had it reversed;
                           # 21:37 and 21:41 dragged the tube low to the bowl and pumped with it UP)
SERVO_STOW = 90            # up, for driving        CONFIRMED 2026-10-01
SERVO_FULL_UP = 75          # 2026-11-27 operator: "arm should've gone up more by 10 degrees" (45 -> 55, earlier that day 75 -> 45)
_SERVO_FULL_UP_2355 = 75          # 2026-11-20 23:5x operator: "came up too much by 45 degrees" (was 120, before that 180)
_SERVO_FULL_UP_2328 = 120         # 2026-11-20 operator: "the arm went up too much by 60 degrees" (was 180)
_OLD_FULL_UP = 130        # operator 2026-10-27: after the turn lift to 130 (not the full 180); was 180. Operator 2026-10-26: "turn, then
                           # LIFT THE SERVO ALL THE WAY UP, then go forward, then servo down into
                           # the water" - 90 left the tube low enough to catch the bowl.
SERVO_FULL_SETTLE_S = 2.0  # the full 180 -> 0 sweep takes longer than half
SERVO_SETTLE_S = 1.5       # let it travel before the pump runs
SERVO_REPEATS = 2          # the bridge already writes 3x per message

PRIME_MS = 500             # the spray-line prime after a refill (see step 8)
MANUAL_REFILL_S = 1.5      # 2026-11-20 operator: "it refilled for 2.5 seconds too long" (pin was ON 3.9 s at 4.0) - was 4.0
REFILL_MAX_S = 2.0         # 2026-11-27 operator: the 2 s refill "refilled too much" - pump WORKS, strip just dead (2.0 -> 1.0).
                           # Earlier: "full stop after 2 seconds". One blind pulse, no level sensor - tune by eye.
TARGET_PCT = 70            # ...or here, if the sensor gets there first
POLL_S = 0.1
# 2026-11-15 operator: "the pump didn't trigger - at the competition that is a very bad thing". The auto
# refill sized itself to 0.6 s (19 ml by the level node) and fw v8.7's 0.4 s soft start ate most of it: the
# pump ran ~0.2 s, unheard, and the pin was never seen ON. Now: never less than MIN_PUMP_S at FULL power, the
# ramp is added on top, and a refill whose pin was never seen ON is tried ONCE more.
MIN_PUMP_S = 1.0
RAMP_S = 1.05                # fw v8.8 kickOn: 3 x (200 ms on + 150 ms off) before the pump runs continuously (v8.7 soft ramp was 0.4)
PUMP_TRIES = 2
# 2026-12-02 operator ("run water refill again, prime pump kickstart it"): the refill pump was silent twice that day with
# its pin HIGH. Kick-start it IN THE WATER before the measured refill: KICK_PULSES short starts, each opening with the
# board's 3 x 200 ms kicks (fw v8.8) + KICK_ON_S on, KICK_REST_S apart. FPMS_REFILL_KICKS=0 turns it off.
KICK_PULSES = int(os.environ.get("FPMS_REFILL_KICKS", "3"))
KICK_ON_S = 0.3
KICK_REST_S = 1.5
SETTLE_S = 1.5             # let the wetted probe decay before reading "after"
WATERD = "http://127.0.0.1:8087"



def _sigterm_to_interrupt(*_):
    # the FIRST STOP stops the run; later ones are ignored so the finally (motor
    # stop, disarm) completes - 2026-10-26 17:08 a repeated STOP interrupted it
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    raise KeyboardInterrupt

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


FULL_PCT = 98.0               # never pump past this, by the level node (100 ml tank)
LEVEL_URL = "http://127.0.0.1:8088/"


REFILL_ML_S = 29.0          # measured refill pump rate (26-29 ml/s, 2026-10-26 / 11-11)


def refill_seconds(log):
    """How long to pump. 2026-11-20 operator: "From now on, no sensor. Rover 2 only uses its 0/3 sprays thing +
    manual user refills" - by hand: MANUAL_REFILL_S; auto: the counted sprays' water at REFILL_ML_S; else
    REFILL_MAX_S. The level node is not read (FPMS_LEVEL_SENSOR=1 restores the old rule below)."""
    if os.environ.get("FPMS_LEVEL_SENSOR") != "1":
        if os.environ.get("FPMS_REFILL_MANUAL") == "1":
            log("  refill pressed by the operator - pumping %.1fs (no level sensor)" % MANUAL_REFILL_S)
            return MANUAL_REFILL_S
        want = os.environ.get("FPMS_REFILL_ML")
        if want:
            try:
                ml = float(want)
                s = min(REFILL_MAX_S, max(0.4, ml / REFILL_ML_S))
                log("  replacing what the counted sprays used: %.0f ml at %.0f ml/s -> pump %.1fs (no level sensor)"
                    % (ml, REFILL_ML_S, s))
                return s
            except ValueError:
                pass
        log("  pumping %.1fs (REFILL_MAX_S, no level sensor)" % REFILL_MAX_S)
        return REFILL_MAX_S
    try:
        with urllib.request.urlopen(LEVEL_URL, timeout=2) as r:
            lv = json.loads(r.read().decode())
        pct = float(lv["pct"]); cap = float(lv.get("capacity_ml") or 100.0)
        rate = float(lv.get("refill_ml_s") or 16.0)
    except Exception as e:
        log("  level node unreadable (%s) - pumping the full %.1fs" % (e, REFILL_MAX_S))
        return REFILL_MAX_S
    # 2026-11-12 operator: a refill pressed BY HAND always pumps the full REFILL_MAX_S - the level
    # node said 98 % with the tank EMPTY and the pump never ran. Cortex sets FPMS_REFILL_MANUAL=1.
    if os.environ.get("FPMS_REFILL_MANUAL") == "1":
        log("  refill pressed by the operator - pumping %.1fs (MANUAL_REFILL_S) (level node said %.0f %%, not used)"
            % (MANUAL_REFILL_S, pct))
        return MANUAL_REFILL_S   # 2026-11-13 operator: "refill pump for 2 s more" -> 4 s
    # 2026-11-11 operator: "every 3 runs it water refills" - the strip is stuck, so pump back exactly
    # what the sprays used (Cortex counts them and passes FPMS_REFILL_ML), not "room by the strip".
    want = os.environ.get("FPMS_REFILL_ML")
    if want:
        try:
            ml = float(want)
            s = min(REFILL_MAX_S, max(0.4, ml / max(rate, 1.0)))
            log("  replacing what the sprays used: %.0f ml at %.1f ml/s -> pump %.1fs" % (ml, rate, s))
            return s
        except ValueError:
            pass
    room_ml = max(0.0, (FULL_PCT - pct) / 100.0 * cap)
    s = min(REFILL_MAX_S, room_ml / max(rate, 1.0))
    log("  level node: %.0f %% (%.0f ml of room to %.0f %%, refill %.1f ml/s) -> pump %.1fs"
        % (pct, room_ml, FULL_PCT, rate, s))
    return s


def deep_restart(log, up_s=15.0):
    """Operator 2026-10-30: the ESP32 off/on must happen without unplugging it. The Orange Pi
    cannot cut that USB port's power (hub: "No power switching"), so the board puts itself in deep
    sleep for 1.5 s (firmware v8.4.1) - the closest software gets. NOT proven to clear the silent
    pump yet (16:17 test: the tank filled, but nobody could say which pulses ran). Never blocks."""
    try:
        waterd("/cmd?c=DEEPRST", method="POST")
    except Exception as e:
        log("  ESP32 deep restart not sent: %s - pumping anyway" % e)
        return False
    time.sleep(3.0)
    t0 = time.time()
    while time.time() - t0 < up_s:
        s = water_status()
        if s and s.get("connected") and time.time() - float(s.get("last_rx") or 0) < 1.0:
            time.sleep(1.0)
            log("  ESP32 deep restart: back in %.1f s" % (time.time() - t0 + 3.0))
            return True
        time.sleep(0.3)
    log("  ESP32 did not come back in %.0f s - trying the pump anyway" % up_s)
    return False


def pump_reset(log, sleep_s=60, up_s=40.0):
    """2026-11-15 operator: "Auto-reset before refills". The refill pump went SILENT after a refill
    (pin ON, no flow) and only a 60 s water-board deep sleep (fw v8.6 DEEPSLEEP, ~10 uA) brought it
    back - proven twice. Done at HOME before driving, so the pump is fresh at the bowl. ~70 s.
    Never blocks the refill: if it fails, the refill still runs. FPMS_PUMP_RESET=0 turns it off."""
    log("PUMP RESET: water board sleeps %d s so the refill pump is fresh at the bowl (~%d s)"
        % (sleep_s, sleep_s + 10))
    try:
        r = waterd("/cmd?c=DEEPSLEEP%%20%d" % sleep_s, method="POST")
    except Exception as e:
        log("  pump reset not sent (%s) - refilling anyway" % e)
        return False
    if r.get("ok") is False:
        log("  pump reset refused (%s) - refilling anyway (needs water fw v8.6+)" % r)
        return False
    t0 = time.time()
    time.sleep(sleep_s + 2.0)
    while time.time() - t0 < sleep_s + up_s:
        st = water_status()
        if st and st.get("connected") and time.time() - float(st.get("last_rx") or 0) < 1.0:
            time.sleep(1.0)
            log("  pump reset done: water board back after %.0f s" % (time.time() - t0))
            return True
        time.sleep(0.5)
    log("  water board NOT back after %.0f s - refilling anyway" % (time.time() - t0))
    return False


PUMP_TEST_FLAG = os.path.expanduser("~/.fpms_refill_pump_test")   # one-shot: present = run pump_test at the bowl


def pump_test(log):
    """2026-11-16 operator: "run a regular water refill, but at the bowl do your test". The tube is IN THE WATER here
    (never a dry run). Three listening tests, each named in the log; the operator says which ones ran."""
    def run(secs, label):
        log("PUMP TEST %s: refill pump %.1f s - LISTEN" % (label, secs))
        try:
            waterd("/refill?max=%.2f" % (secs + RAMP_S), method="POST")   # %.1f sent 2.05 as "2.0"
        except Exception as e:
            log("   not sent: %s" % e)
            return
        time.sleep(secs + RAMP_S + 0.5)
        try:
            waterd("/refill/off", method="POST")
        except Exception:
            pass
        st = water_status() or {}
        reps = [l for (t_, l) in (st.get("board_replies") or []) if t_ >= time.time() - secs - 5]
        log("   board said: %s" % ("; ".join(reps[-3:]) or "nothing"))
        time.sleep(3.0)
    log("")
    log("PUMP TEST at the bowl (tube in the water) - 3 tests, ~90 s, the rover does not move")
    run(2.0, "1/3 (kick-start, as every refill)")
    log("PUMP TEST 2/3: 60 s pump reset (water board deep sleep) first...")
    pump_reset(log)
    run(2.0, "2/3 (right after the 60 s reset)")
    run(4.0, "3/3 (one long run)")
    log("PUMP TEST done - back to the normal refill return")


def refill(log):
    """Pump. Ends at TARGET_PCT or REFILL_MAX_S, whichever comes first."""
    before = water_status(log)
    if before is None:
        log("  NOT PUMPING: no reading from waterd.")
        return False
    log("  before: raw %s  pct %s%%" % (before.get("raw"), before.get("pct")))
    pump_s = refill_seconds(log)
    if pump_s <= 0.05:
        log("  tank already full by the level node - not pumping")
        return True
    if pump_s < MIN_PUMP_S:
        log("  %.1fs is too short to trust - pumping %.1fs (MIN_PUMP_S)" % (pump_s, MIN_PUMP_S))
        pump_s = MIN_PUMP_S
    # 2026-10-30 16:12: straight after a run the pump gave nothing; 30 s later it ran. Rest it first.
    last = float(((water_status() or {}).get("refill_run") or {}).get("started") or 0)
    wait_s = 30.0 - (time.time() - last)
    if 0 < wait_s <= 30.0:
        log("  pump ran %.0f s ago - resting it %.0f s first" % (30.0 - wait_s, wait_s))
        time.sleep(wait_s)
    # 2026-11-12: the refill pump was SILENT straight after this deep restart (pin ON 1.6 s) and ran
    # fine from HOME 2 min later with no restart (operator heard it). Never proven to help (10-30);
    # firmware v8.5 (radio off) is the latch fix now. Off unless FPMS_DEEPRST=1.
    if os.environ.get("FPMS_DEEPRST") == "1":
        deep_restart(log)
    # 2026-12-02: kick-start (see KICK_PULSES). refill() runs only with the tube down at the bowl - never dry.
    for k in range(1, KICK_PULSES + 1):
        try:
            waterd("/refill?max=%.2f" % (RAMP_S + KICK_ON_S), method="POST")
        except Exception as e:                # noqa: BLE001
            log("  kick-start %d/%d failed: %s - on to the refill" % (k, KICK_PULSES, e))
            break
        t_k, seen = time.time(), False
        while time.time() - t_k < RAMP_S + KICK_ON_S + 1.0:
            time.sleep(POLL_S)
            s = water_status() or {}
            if s.get("refill") in (1, True, "1"):
                seen = True
            if time.time() - t_k > 0.3 and not (s.get("refill_run") or {}).get("active"):
                break
        log("  kick-start %d/%d: %.1f s (board kicks 3 x 0.2 s, then %.1f s on) - pin %s"
            % (k, KICK_PULSES, RAMP_S + KICK_ON_S, KICK_ON_S, "ON" if seen else "not seen ON"))
        time.sleep(KICK_REST_S)
    before_pump = water_status() or before
    # 2026-10-30 19:10: this used to re-zero the strip to the count whenever they disagreed. The board
    # said 100 % and was RIGHT, the count said 10 % and was wrong, and it overfilled the tank. The strip
    # can read high falsely, but a refused refill is safer than a spill: the board's full check decides.
    # If it refuses and the tank is NOT full, teach the real level by eye (/set?ml=N&rezero=1).
    for attempt in range(1, PUMP_TRIES + 1):
        try:
            r = waterd("/refill?max=%.2f" % (pump_s + RAMP_S), method="POST")   # %.1f sent 2.05 as "2.0"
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
        # 2026-10-29: "the pump is not running at the bowl" while the same sequence at HOME ran and
        # was heard. Record the BOARD's own pump pin (its ST line) so the log proves which side failed.
        pin_s, pin_seen, last_t = 0.0, False, time.time()
        pin_raw = []       # data to learn whether a running pump shows on the strip reading
        while time.time() - t0 < pump_s + RAMP_S + 0.5:
            time.sleep(POLL_S)
            s = water_status()
            now_ = time.time()
            if s is None:
                last_t = now_
                continue
            if s.get("refill") in (1, True, "1"):
                pin_s += now_ - last_t; pin_seen = True
                if isinstance(s.get("raw"), (int, float)):
                    pin_raw.append(s["raw"])
            last_t = now_
            pct = float(s.get("pct") or 0.0)
            peak = max(peak, pct)
            run = s.get("refill_run") or {}
            if not run.get("active"):
                ended_itself = True
                why = "waterd ended it: %s" % (run.get("reason") or "?")
                break
            # 2026-10-26 21:37: the RAW sensor read 77 % before the pump even started (the
            # level node: 57 %), this check stopped the refill ~0.1 s in and nothing went in.
            # The raw reading no longer stops it; the pump time comes from the level node.
            if time.time() - t0 >= pump_s + RAMP_S:
                break
        if why is None:
            why = "time bound (%.1fs)" % pump_s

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
        _a = water_status() or {}; after, run = _a, (_a.get("refill_run") or {})
        reps = [l for (t_, l) in (after.get("board_replies") or []) if t_ >= t0 - 1.0]
        log("  BOARD SAID: %s%s" % ("; ".join(reps) or "nothing", (" | waterd re-armed it %dx" % run.get("rearms")) if run.get("rearms") else ""))
        if pin_raw:
            log("  strip while the pin was on: %d..%d (before %s)" % (min(pin_raw), max(pin_raw), before.get("raw")))
        log("  BOARD PUMP PIN: %s" % ("ON for ~%.1f s (the board switched the refill pump on)" % pin_s if pin_seen
            else "NEVER ON - the board did not switch the refill pump on"))
        if pin_seen or attempt == PUMP_TRIES:
            break
        log("  PUMP DID NOT TRIGGER (pin never seen ON) - trying again (%d/%d)" % (attempt + 1, PUMP_TRIES))
        time.sleep(1.0)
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
        # 2026-10-29: the pump and board were fine (the same 2 s filled +106 at HOME); at the
        # bowl the rises fell +1321 -> +78 -> +44 -> -14 -> -10 over the day = the bowl drained.
        if not pin_seen:
            # 2026-10-29 17:51: this said BOWL TOO LOW while the board had never switched the pump on
            log("  NO WATER CAME IN (level %+d raw counts): PUMP NEVER SWITCHED ON - the water board did not run it"
                " (see BOARD SAID above). Tell Claude this line." % rose)
        else:
            # 2026-10-30: was "BOWL TOO LOW" - the strip cannot say that (raw 1400 here, 3311 two min
            # later with nothing pumped). Say only what is known.
            log("  LEVEL DID NOT RISE (%+d raw counts): the pump pin was ON - look at the tank; the level" % rose)
            log("  strip under-reads, and a silent pump = replug the water ESP32 (pin latch-up).")
    return bool(pin_seen)   # 2026-11-21 audit: was True even when the board never switched the pump on


HOME_POSE_MM = 80.0
HOME_POSE_DEG = 8.0


LIVE_H = None                # the live heading pose_at_home last read (chain mode starts from it)
LIVE_XY = None
LIVE_FIX_MAX_DEG = 20.0      # 2026-11-12: a live-pose heading fix bigger than this after the gyro turn is a bad pose
HOME_FIX_MIN_MM = 30.0       # step 7b: closer than this is on HOME
HOME_FIX_MAX_MM = 300.0      # ...further than this is not a refill's slide - do not guess (was 150; 11-12 ended 155 off)
BACK_EXTRA_MM = 0.0          # 2026-11-12: back out exactly the measured approach (+25 put it out of bounds right)
LEG_FIX_MIN_MM = 40.0        # 2026-11-13: 6b corrects only beyond this - a 34 mm forward move is under the drive cut floor (40) and coasted 88 mm (oscillated 32 L -> 34 R -> ~115 L)
LEG_FIX_AGREE_MM = 30.0     # 2026-11-22 18:49: was 50 (38 mm apart passed and drove it 45 mm out).      # 2026-11-22: 6b moves only if the live pose and the wheel/gyro estimate agree this well
LEG_FIX_TRIES = 2            # 6b: square the back-out leg on the live pose before the turn
HOME_FIX_TRIES = 3           # closed-loop: move, re-read the live pose, again (the carpet eats ~1/3 of a reverse)

# 2026-12-02 operator: "it stopped 200mm too far" - short of the bowl AND ~150 mm left of HOME. The fixed turn 80 +
# forward 140 was tuned for the 11-29 bowl; the bowl moves. Now the operator puts the rover AT the water once
# (water_refill.py --set-spot saves its live pose) and the refill STEERS there on the live pose, and back onto HOME
# on it. No spot saved / no live fix = the old fixed turn + forward.
SPOT_FILE = os.path.expanduser(os.environ.get("FPMS_REFILL_SPOT", "~/.fpms_refill_spot.json"))
SPOT_OK_MM = 40.0            # this close along the heading = at the water (the drive's cut floor is 40)
SPOT_TRIES = 2               # closed-loop corrections after the approach
SPOT_FACE_DEG = 4.0          # turn to the saved heading at the water only beyond this
SPOT_PUMP_MAX_MM = 80.0      # further than this from the spot = the tube may miss the bowl -> no pump (NEVER dry)
SPOT_MAX_MM = 900.0          # a spot further than this from the turn = a wrong file or pose -> the fixed turn + forward
# 2026-12-04 operator "make sure rover water refill for r2 is good and never fails". The 15:43 refill did not pump: after
# the +102 deg turn the live pose put the spot -20.3 deg off the nose, the 20 deg gate called the pose wrong, it drove
# 433 mm on that line and stopped 150 mm beside the spot (the pose WAS right - it agreed at the water and on the way home).
SPOT_AIM_MAX_DEG = 45.0      # after the turn: a miss up to this is corrected when TWO fresh scan fixes agree on it
SPOT_AIM_AGREE_DEG = 5.0     # ...to within this
SPOT_REAPPROACH_MM = 60.0    # at the water further than this from the spot: back out, re-aim on the live pose, drive in again
REAPPROACH_TRIES = 2
REAPPROACH_BACK_MM = 250.0   # how far it backs out before re-aiming (lever for the side error)
FIX_FRESH_S = 2.0            # a live fix older than this is not used to move (fpms_pose fix_age_s)
HOME_DONE_MM = 60.0          # 7c: on HOME = within this (m1_simple START_OK_MM) ...
HOME_DONE_DEG = 5.0          # ...and this (its square-up)


def load_spot():
    """The saved water spot (x_mm, y_mm, h_deg) in the live-pose frame, or None."""
    try:
        with open(SPOT_FILE) as f:
            d = json.load(f)
        return float(d["x_mm"]), float(d["y_mm"]), float(d["h_deg"])
    except Exception:                         # noqa: BLE001 - no file / bad file = the fixed approach
        return None


def pose_best(node, chassis, wait_s=3.0):
    """fpms_pose's best pose: a fresh scan fix if one comes within wait_s, else its wheels+gyro pose since the last
    fix. 2026-12-02 17:19: the refill fell back to the fixed approach when the node refused a fix (134 mm from its
    wheels+gyro, bound 129) right after the drive onto HOME. Returns (xy, h, fixed, text); xy None = never placed."""
    from std_msgs.msg import String
    got = {}
    sub = node.create_subscription(String, "/fpms/pose/status", lambda m: got.__setitem__("d", m.data), 10)
    t = time.time(); d = None
    try:
        while time.time() - t < wait_s:
            chassis.pump(0.1)
            if "d" not in got:
                continue
            try:
                d = json.loads(got.pop("d"))
            except Exception:                 # noqa: BLE001
                continue
            age = d.get("fix_age_s")
            if (d.get("fix") or {}).get("ok") and isinstance(age, (int, float)) and age <= FIX_FRESH_S:
                break
    finally:
        node.destroy_subscription(sub)
    if d is None:
        return None, None, False, "no pose message from fpms_pose"
    age = d.get("fix_age_s")
    if not isinstance(age, (int, float)):
        return None, None, False, "fpms_pose has never placed itself"
    xy, h = (float(d["x_mm"]), float(d["y_mm"])), float(d["h_deg"])
    fixed = bool((d.get("fix") or {}).get("ok")) and age <= FIX_FRESH_S
    return xy, h, fixed, "pose (%.0f, %.0f) h %+.1f - %s" % (
        xy[0], xy[1], h, "scan fix" if fixed else "NO fresh scan fix (%s, last fix %.0f s ago): its wheels+gyro"
        % ((d.get("fix") or {}).get("why"), age))


def _bearing(frm, to):
    return math.degrees(math.atan2(to[1] - frm[1], to[0] - frm[0]))


def _along_lat(frm, h_deg, to):
    """(along, left) mm of `to` from `frm` seen along heading h_deg: +along = ahead, +left = to my left."""
    dx, dy = to[0] - frm[0], to[1] - frm[1]
    c, s = math.cos(math.radians(h_deg)), math.sin(math.radians(h_deg))
    return dx * c + dy * s, -dx * s + dy * c


BACKOFF_FLOOR_HALF_MM = G.BODY_HALF_MM + 20.0   # 2026-11-22: the back-off retraces its own approach line - body + 20 mm
TURN_FRONT_SWING_MM = 39.0   # 2026-11-22: a front corner sweeps hypot(200,130)-200 beyond the nose in a turn in place
TURN_REAR_SWING_MM = 57.0    # ...and a rear corner hypot(120,130)-120 beyond the tail


def _front_rear_gaps(chassis):
    """(front, rear) smallest BODY gap (mm) to anything within 60 deg of the nose / of the tail, or None each."""
    sc = chassis.fresh_scan(timeout=2.0) if hasattr(chassis, "fresh_scan") else chassis.scan()
    if sc is None:
        return None, None
    fg = rg = None
    for i, r in enumerate(sc.ranges):
        if not (r == r) or r <= 0.05 or r >= sc.range_max:
            continue
        b = math.degrees(sc.angle_min + i * sc.angle_increment)
        b = (b + 180.0) % 360.0 - 180.0
        g = G.body_clearance_mm(b, r * 1000.0)
        if g < -S.SELF_INSIDE_MM:
            continue                                  # inside the outline = the rover itself
        if abs(b) <= 60.0 and (fg is None or g < fg):
            fg = g
        elif abs(b) >= 120.0 and (rg is None or g < rg):
            rg = g
    return fg, rg


ROOM_STEP_MM = 45.0          # 2026-11-22: one room-making move per direction (>= the 40 mm drive floor; small: tube vs bowl)


def _turn_with_room(turn, drive, target_bearing, label):
    """2026-11-22: a turn refused for clearance -> move ROOM_STEP_MM away from the blocker (once per direction) and turn
    again. Returns (ok, heading, why). Logs where the blocker is when it still cannot turn."""
    used = set()
    ok, got, why = False, turn.pose.heading, "not tried"
    for _ in range(2):
        near = turn._nearest_return()
        if near is None:
            break
        b, rng, gap = near
        if 60.0 < abs(b) < 120.0:
            # 2026-11-22 18:49: a blocker BESIDE me - moving along it gains nothing (it backed 78 mm out of the arena)
            turn.log("   the nearest thing is %.0f mm from my body BESIDE me (%+.0f deg) - moving forward/back cannot help"
                     % (gap, b))
            break
        side = "front" if abs(b) <= 60.0 else "back"
        if side in used:
            break
        used.add(side)
        turn.log("   MAKING ROOM: the nearest thing is %.0f mm from my body at %+.0f deg (%s) - %s %.0f mm, then turning again"
            % (gap, b, "in front of me" if side == "front" else "behind me",
               "backing up" if side == "front" else "forward", ROOM_STEP_MM))
        okm, mv, whym = drive.go(ROOM_STEP_MM, reverse=(side == "front"), label="make room to turn")
        turn.log("   moved %.0f mm (%s)" % (mv, whym))
        ok, got, why = turn.to_bearing(target_bearing, label + " (after making room)", tol=TURN_TOL_DEG, allow_arc=False)
        if ok:
            return ok, got, why
    near = turn._nearest_return()
    if near is not None:
        turn.log("   CANNOT TURN HERE: something is %.0f mm from my body at %+.0f deg (0 = ahead, + = left, 180 = behind) - "
            "move it, or place me on the HOME mark with more room on that side" % (near[2], near[0]))
    return ok, got, why


def pose_at_home(node, chassis, wait_s=4.0, any_heading=False):
    """(at_home, text) from fpms_pose's /fpms/pose/status (arena mm, HOME 842.5, 157.5, 90)."""
    global LIVE_XY
    LIVE_XY = None                           # never act on an older reading
    import json
    from std_msgs.msg import String
    # 2026-10-27: 'random' start refusals (19:13, 20:30, 15:30) - ONE message was read and a fix a moment stale refused the run. Now it keeps listening up to wait_s for a fix.
    got = {}
    sub = node.create_subscription(String, "/fpms/pose/status", lambda m: got.__setitem__("d", m.data), 10)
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
            age = d.get("fix_age_s")
            if (d.get("fix") or {}).get("ok") and not (isinstance(age, (int, float)) and age > FIX_FRESH_S):
                break
    finally:
        node.destroy_subscription(sub)
    if d is None:
        return False, "no pose message from fpms_pose"
    if not (d.get("fix") or {}).get("ok"):
        return False, "no scan fix (%s)" % (d.get("fix") or {}).get("why")
    age = d.get("fix_age_s")
    if isinstance(age, (int, float)) and age > FIX_FRESH_S:       # 2026-12-02: e.g. the LiDAR after a pump spike
        return False, "the scan fix is %.1f s old (over %.1f)" % (age, FIX_FRESH_S)
    x, y, h = float(d["x_mm"]), float(d["y_mm"]), float(d["h_deg"])
    global LIVE_H
    LIVE_H, LIVE_XY = h, (x, y)
    dist = math.hypot(x - G.HOME_XY[0], y - G.HOME_XY[1]); dh = G.diff_deg(h, 90.0)
    ok = dist <= HOME_POSE_MM and (any_heading or abs(dh) <= HOME_POSE_DEG)
    return ok, "(%.0f, %.0f) h %+.1f - %.0f mm / %+.1f deg from HOME%s" % (
        x, y, h, dist, dh, "" if ok else " - NOT at HOME")


def _set_spot(log):
    """Save the live pose (median of up to 6 fresh fixes) as the water spot. Never arms or moves anything."""
    rclpy.init()
    node = R.RoverNode()
    chassis = R.Chassis(node, log=log)
    try:
        chassis.pump(1.0)
        reads = []
        for _ in range(6):
            pose_at_home(node, chassis, wait_s=3.0, any_heading=True)
            if LIVE_XY is not None and LIVE_H is not None:
                reads.append((LIVE_XY[0], LIVE_XY[1], LIVE_H))
            chassis.pump(0.3)
        if len(reads) < 3:
            log("WATER SPOT NOT SAVED: only %d live pose fix(es) in 6 tries - is fpms_pose running?" % len(reads))
            return 1
        xs, ys = sorted(r[0] for r in reads), sorted(r[1] for r in reads)
        x, y = xs[len(xs) // 2], ys[len(ys) // 2]
        h = math.degrees(math.atan2(sum(math.sin(math.radians(r[2])) for r in reads),
                                    sum(math.cos(math.radians(r[2])) for r in reads)))
        old = load_spot()
        rec = {"x_mm": round(x, 1), "y_mm": round(y, 1), "h_deg": round(h, 1),
               "set": time.strftime("%Y-%m-%d %H:%M:%S") + " water_refill.py --set-spot, %d live reads, spread %.0f x %.0f mm"
                      % (len(reads), xs[-1] - xs[0], ys[-1] - ys[0])}
        if os.path.exists(SPOT_FILE):
            os.replace(SPOT_FILE, SPOT_FILE + ".prev")
        with open(SPOT_FILE + ".tmp", "w") as f:
            json.dump(rec, f)
        os.replace(SPOT_FILE + ".tmp", SPOT_FILE)
        log("WATER SPOT SAVED: (%.0f, %.0f) facing %+.1f - %d live reads, spread %.0f x %.0f mm  [%s]"
            % (x, y, h, len(reads), xs[-1] - xs[0], ys[-1] - ys[0], SPOT_FILE))
        if old is not None:
            log("  (was (%.0f, %.0f) facing %+.1f - kept as %s.prev)" % (old[0], old[1], old[2], SPOT_FILE))
        d, dh = G.dist_mm((x, y), G.HOME_XY), G.diff_deg(h, G.HOME_HEADING_DEG)
        log("  that is %.0f mm from HOME, turned %+.1f deg from HOME's heading" % (d, dh))
        return 0
    finally:
        try:
            node.destroy_node()
        except Exception:                     # noqa: BLE001
            pass
        try:
            rclpy.shutdown()
        except Exception:                     # noqa: BLE001
            pass


def main():
    global REFILL_MAX_S, TARGET_PCT, FORWARD_MM, BACK_MM
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", action="store_true", help="actually move")
    ap.add_argument("--sensor-only", action="store_true",
                    help="read the ESP32 and exit. Starts no ROS node.")
    ap.add_argument("--return-only", action="store_true",
                    help="2026-11-22: the rover is AT the water facing it (a refill stopped backing out): no arm move, "
                         "no pump - back out to HOME's x by the live pose, then turn and back onto HOME")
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
    ap.add_argument("--chain", action="store_true",
                    help="straight on from M1/M2 at HOME (operator 2026-10-26: no stop at the zone): "
                         "quick checks, turn from the heading it arrived with straight to the bowl")
    ap.add_argument("--back-mm", type=float, default=BACK_MM,
                    metavar="MM", help="return leg (default %.0f)" % BACK_MM)
    ap.add_argument("--set-spot", action="store_true",
                    help="2026-12-02: the rover is AT the water, where the tube drops into the bowl: save its live pose "
                         "as the water spot (%s). Moves nothing." % SPOT_FILE)
    ap.add_argument("--no-spot", action="store_true",
                    help="ignore the saved water spot: the fixed turn + forward")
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

    if a.set_spot:
        return _set_spot(log)

    log("ESP32 WATER SENSOR")
    w = water_status(log) if a.chain else read_sensor(log)   # chain: one read, no 2 s of samples
    if a.sensor_only:
        return 0 if w else 1
    # 2026-11-15 15:32 operator: the 60 s sleep "didn't run anyway" - OFF by default (FPMS_PUMP_RESET=1 = on)
    if a.run and os.environ.get("FPMS_PUMP_RESET", "0") == "1":
        pump_reset(log)

    rclpy.init()
    # SIGTERM (Cortex STOP) -> the same path as Ctrl-C, with ROS still up, so the
    # finally below sends the motor stop at once. rclpy's own SIGTERM handler shut
    # ROS down FIRST, the stop could not be published, and only the bridge's
    # 0.7 s deadman stopped the wheels (2026-10-26 audit, STOP test on m1_run).
    signal.signal(signal.SIGTERM, _sigterm_to_interrupt)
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
        import lidar_health
        blocked, lwhy = lidar_health.check(chassis)
        log("  LIDAR: %s" % lwhy)
        if blocked and a.run:
            # 2026-12-02 operator ("no errors that stop it from moving"): lidar_health already waited up to 20 s
            log("  the LiDAR view is still blocked after the wait - DRIVING ANYWAY (every leg is guarded live)")
        # 2026-10-26: the refill drives RELATIVE to HOME (turn 90, 160 mm to the bowl),
        # so it must start at HOME. Cortex now lets it start when the rover's live
        # pose says HOME (after a carry + Reset Pose) - check it here too.
        hp, hwhy = pose_at_home(node, chassis, wait_s=10.0, any_heading=a.chain)
        log("  POSE: %s" % hwhy)
        if not hp and a.run and not a.return_only and not a.force:   # 2026-11-22: return-only starts AT the water
            # 2026-12-02 ROADMAP STEP 6 (operator: never refuse on pose). Was "REFUSING: NOT moving - not fixed at HOME".
            # The refill drives relative to HOME, so get there first: M1 SIMPLE's A* in reverse + square up, then refill.
            log("  NOT on HOME - NOT refusing: driving onto HOME first, then the refill")
            rc_h = _run_home([sys.executable, "-u", "scripts/m1_simple.py", "--run", "--to-home"],
                             os.path.expanduser("~/m2-flawless/fpms_rover2"))
            log("  TO HOME first: finished (exit %s)" % rc_h)
            hp, hwhy = pose_at_home(node, chassis, wait_s=10.0, any_heading=a.chain)
            log("  POSE: %s" % hwhy)
            if not hp:
                log("  still not on HOME - refilling from here anyway (step 6: never refuse on pose)")
        if a.chain:                          # the mission that just ran checked all of this
            ok, notes = True, []
        else:
            ok, notes = R.preflight(node, chassis, perc, log=log)
        if notes:
            log("  notes: %s" % "; ".join(notes))
        ok_servo = servo_ready(node, log)
        if not ok_servo:
            # 2026-12-02: heal before refusing - fpms-stm32-bridge owns the tube servo (11-30 it dropped out of ROS)
            log("  nothing subscribes to %s - restarting fpms-stm32-bridge once (nothing is moving yet)" % SERVO_TOPIC)
            R._heal_restart("fpms-stm32-bridge", log)
            t_s = time.time()
            while not ok_servo and time.time() - t_s < 15.0:
                chassis.pump(0.5)
                ok_servo = node.count_subscribers(SERVO_TOPIC) > 0
            log("  %s: %s" % (SERVO_TOPIC, "back after the restart" if ok_servo else "STILL nobody subscribed"))
        if not ok_servo:
            # KEPT (operator rule: NEVER run a pump dry) - without the tube in the water the refill pump runs dry
            log("")
            log("REFUSING: nothing subscribes to %s, so the tube CANNOT"
                % SERVO_TOPIC)
            log("deploy. Check fpms-stm32-bridge is running and owns it.")
            return 1
        if w is None:
            # 2026-10-26 operator: no rule may block a job without a real reason - the
            # pump runs its fixed time either way; the sensor only judges the rise.
            log("  NOTE: no water sensor reading - refilling anyway (the rise cannot be judged)")
        if not ok:
            log("PRE-FLIGHT FAILED - not driving.")
            return 1
        notes = [n for n in notes if not n.startswith("camera")]   # the refill never needs the camera
        if notes and a.run and not a.force:
            log("Pre-flight passed with notes - DRIVING ANYWAY (operator 2026-11-29: a warning never blocks the run).")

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

        spot = None if a.no_spot else load_spot()
        if spot is not None:
            log("  WATER SPOT: (%.0f, %.0f) facing %+.1f - the refill steers there on the live pose" % spot)
            if LIVE_XY is not None:
                log("    from here: %.0f mm away, bearing %+.1f (a turn of %+.1f from my heading %+.1f)"
                    % (G.dist_mm(LIVE_XY, spot[:2]), _bearing(LIVE_XY, spot[:2]),
                       G.diff_deg(_bearing(LIVE_XY, spot[:2]), LIVE_H), LIVE_H))
        else:
            log("  WATER SPOT: %s - the fixed turn %.0f + forward %.0f (put me at the water, then --set-spot)"
                % ("ignored (--no-spot)" if a.no_spot else "none saved", TURN_DEG, FORWARD_MM))

        log("")
        log("PRE-FLIGHT OK")
        if not a.run:
            log("(check only - nothing moved. --run to do it.)")
            return 0

        global _ARMED_ONCE
        _ARMED_ONCE = True                   # 2026-12-02: from here on, an early stop drives home (see _never_strand)
        if not act.arm(True):
            log("could not arm")
            return 1

        if a.chain and LIVE_H is not None:
            pose.heading = LIVE_H            # arrived from a mission, not squared: start from the REAL heading
        turn = StrongTurn(chassis, pose, log=log)
        drive = StraightDrive(chassis, pose, log=log)
        h0 = 90.0 if a.chain else pose.heading      # finish facing HOME's forward either way
        log("")
        log("heading to come back to: %+.1f" % h0)

        # Operator 2026-10-26 21:50: "1. turn 2. lift as high as possible 3. forward 4. arm
        # down 5. backwards 6. home. NO OTHER MOVEMENTS FROM ARM, ONLY THOSE TWO." The arm
        # moves exactly twice - step 1b (all the way up) and step 3 (all the way down) -
        # never at the start, never after the refill, never at the end (not even on a stop).
        spot_mode, d_spot = False, None         # 2026-12-02: steering to the saved water spot on the live pose
        if a.return_only:
            # 2026-11-22 operator "it SHOULD autonomously drive home": start AT the water, facing it
            pose_at_home(node, chassis, any_heading=True)
            if LIVE_XY is None or LIVE_H is None or abs(G.diff_deg(180.0, LIVE_H)) > 25.0:
                log("RETURN ONLY: REFUSING - no usable live pose facing the water (%s)" % (
                    "no fix" if LIVE_XY is None else "heading %+.1f" % LIVE_H))
                return 1
            pose.xy, pose.heading = LIVE_XY, LIVE_H
            h0 = 90.0
            left = (G.HOME_XY[0] - LIVE_XY[0]) / max(0.5, abs(math.cos(math.radians(LIVE_H))))
            fwd_moved = max(0.0, min(450.0, left))
            no_reach, pumped = True, False
            log("RETURN ONLY: live pose (%.0f, %.0f) h %+.1f - %.0f mm short of HOME's line: backing out %.0f mm, "
                "then turning and backing onto HOME (no arm move, no pump)" % (LIVE_XY[0], LIVE_XY[1], LIVE_H, left, fwd_moved))
        else:
            if PRE_FWD_MM > 0:
                log("")
                log("0. forward %.0fmm first - room to turn (the booth wall is right behind HOME)" % PRE_FWD_MM)
                # 2026-11-22 (18:4x): BALANCE the room in front and behind - the object ~13 cm ahead of the nose at HOME
            # matters as much as the wall behind it (the old "leave 180 mm behind" drove the nose into it)
            fg, rg = _front_rear_gaps(chassis)
            if fg is not None and rg is not None:
                want0 = (fg - rg) / 2.0 + (TURN_REAR_SWING_MM - TURN_FRONT_SWING_MM) / 2.0
                want0 = max(0.0, min(PRE_FWD_MAX_MM, want0))
                if want0 < 40.0:
                    want0 = 40.0 if want0 >= 20.0 else 0.0
                log("   room: %.0f mm in front of my body, %.0f mm behind it - forward %.0f mm to balance them for the turn"
                    % (fg, rg, want0))
            else:
                want0 = PRE_FWD_MM
                log("   room: could not measure front/back (%s / %s) - the fixed %.0f mm" % (fg, rg, want0))
            if want0 > 0.0:
                ok0, moved0, why0 = drive.go(want0, label="room to turn")
            else:
                ok0, moved0, why0 = True, 0.0, "already balanced"
            log("   moved %.0fmm (%s)" % (moved0, why0))
            if not ok0:
                    log("   ABORTING: could not make room to turn.")
                    return 1
            log("")
            _ok_b, _txt_b = pose_at_home(node, chassis, any_heading=True)      # 2026-11-22: live heading BEFORE the turn
            h_live0 = LIVE_H if _ok_b or LIVE_XY is not None else None
            turn_rel = TURN_DEG
            if spot is not None:
                bxy, bh, _bfix, btxt = pose_best(node, chassis)
                if bxy is None:
                    log("   no pose at all (%s) - the fixed turn + forward instead of the water spot" % btxt)
                else:
                    d_sp = G.dist_mm(bxy, spot[:2])
                    if d_sp <= SPOT_MAX_MM:
                        spot_mode = True
                        turn_rel = G.diff_deg(_bearing(bxy, spot[:2]), bh)
                        log("1. turn %+.1f to face the water spot (%.0f, %.0f), %.0f mm away - %s"
                            % (turn_rel, spot[0], spot[1], d_sp, btxt))
                    else:
                        log("   the water spot is %.0f mm from here (over %.0f) - a wrong pose or spot file: the fixed"
                            " approach" % (d_sp, SPOT_MAX_MM))
            if not spot_mode:
                log("1. turn %.0f LEFT" % TURN_DEG)
            h_t0 = pose.heading
            if spot_mode:
                ok1, got, why = turn.by(turn_rel, "turn to the water spot", tol=TURN_TOL_DEG, allow_arc=False)
            elif a.chain:
                ok1, got, why = turn.to_bearing(h0 + TURN_DEG, "turn to the water", tol=TURN_TOL_DEG, allow_arc=False)
            else:
                ok1, got, why = turn.by(+TURN_DEG, "turn left", tol=TURN_TOL_DEG, allow_arc=False)
            log("   %s (%s), heading %+.1f" % ("ok" if ok1 else "SHORT", why, got))
            if not ok1:
                ok1, got, why = _turn_with_room(turn, drive, (h_t0 + turn_rel) if spot_mode else (h0 + TURN_DEG),
                                                "turn to the water")
            if not ok1:
                log("   ABORTING before the water: a short turn puts the tube")
                log("   beside the tank, not in it.")
                # 2026-11-22: never leave it rotated beside HOME - turn back to the start heading first
                okb, _, whyb = turn.to_bearing(h0, "back to the start heading", tol=TURN_TOL_DEG, allow_arc=False)
                if not okb:
                    okb, _, whyb = _turn_with_room(turn, drive, h0, "back to the start heading")
                log("   turned back to %+.1f: %s" % (h0, "ok" if okb else whyb))
                return 1
            # 2026-11-22 operator "it underturned by 5 degrees": check the turn on the LIVE pose (as the way back does)
            if spot_mode:
                bxy, bh, _bfix, btxt = pose_best(node, chassis)
                if bxy is not None:
                    miss = G.diff_deg(_bearing(bxy, spot[:2]), bh)
                    if LIVE_FIX_MAX_DEG < abs(miss) <= SPOT_AIM_MAX_DEG and _bfix:
                        # 2026-12-04: a big miss is real when a second fresh scan fix agrees (15:43: -20.3, not corrected,
                        # it arrived 150 mm beside the spot and could not pump)
                        chassis.stop(); chassis.pump(0.6)
                        bxy2, bh2, bfix2, btxt2 = pose_best(node, chassis)
                        miss2 = G.diff_deg(_bearing(bxy2, spot[:2]), bh2) if bxy2 is not None else None
                        if bfix2 and miss2 is not None and abs(miss2 - miss) <= SPOT_AIM_AGREE_DEG:
                            okc, _, whyc = turn.by(miss2, "finish the turn to the water spot (two fixes agree)",
                                                   tol=TURN_TOL_DEG, allow_arc=False)
                            if not okc:
                                okc, _, whyc = _turn_with_room(turn, drive, bh2 + miss2, "finish the turn to the water spot")
                            log("   %s: the spot is %+.1f deg off my nose (a second fresh fix says %+.1f) - turned it: %s"
                                % (btxt, miss, miss2, "ok" if okc else whyc))
                        else:
                            log("   %s: the spot is %+.1f deg off my nose, a second fix says %s - they disagree: NOT "
                                "correcting (the re-approach at the water catches it)"
                                % (btxt, miss, "nothing" if miss2 is None else "%+.1f" % miss2))
                    elif abs(miss) > LIVE_FIX_MAX_DEG:
                        log("   %s: the spot is %+.1f deg off my nose - over %.0f, the pose is wrong: NOT correcting"
                            % (btxt, miss, LIVE_FIX_MAX_DEG))
                    elif abs(miss) > TURN_TOL_DEG:
                        okc, _, whyc = turn.by(miss, "finish the turn to the water spot", tol=TURN_TOL_DEG,
                                               allow_arc=False)
                        log("   %s: the spot was %+.1f deg off my nose - turned it: %s" % (btxt, miss, "ok" if okc else whyc))
                    else:
                        log("   %s: the spot is %+.1f deg off my nose - good" % (btxt, miss))
                else:
                    log("   no pose after the turn (%s) - keeping the gyro turn" % btxt)
            elif h_live0 is not None:
                pose_at_home(node, chassis, any_heading=True)
                if LIVE_XY is not None and LIVE_H is not None:
                    real = G.diff_deg(LIVE_H, h_live0)
                    miss = TURN_DEG - real
                    if abs(miss) > LIVE_FIX_MAX_DEG:
                        log("   live pose: turned %+.1f (gyro said %+.1f) - over %.0f deg apart, the pose is wrong: NOT correcting"
                            % (real, TURN_DEG, LIVE_FIX_MAX_DEG))
                    elif abs(miss) > TURN_TOL_DEG:
                        okc, _, whyc = turn.by(miss, "finish the turn to the water (live pose)", tol=TURN_TOL_DEG, allow_arc=False)
                        log("   live pose: really turned %+.1f of %+.0f - turned %+.1f more: %s"
                            % (real, TURN_DEG, miss, "ok" if okc else whyc))
                    else:
                        log("   live pose: really turned %+.1f of %+.0f - good" % (real, TURN_DEG))
                else:
                    log("   live pose: no fix after the turn - keeping the gyro turn")
            else:
                log("   live pose: no fix before the turn - keeping the gyro turn")

            log("")
            log("1b. %s UP to %d before driving to the water" % (SERVO_NAME, SERVO_FULL_UP))
            set_servo(chassis, pub, SERVO_FULL_UP, log)
            time.sleep(SERVO_FULL_SETTLE_S)

            log("")
            approach_mm, t0_xy = FORWARD_MM, None
            if spot_mode:
                bxy, bh, _bfix, btxt = pose_best(node, chassis)
                if bxy is not None:
                    t0_xy = bxy
                    al, lt = _along_lat(bxy, bh, spot[:2])
                    approach_mm = max(0.0, al)
                    log("2. forward %.0fmm to the water spot (it is %.0f mm to my %s) - %s"
                        % (approach_mm, abs(lt), "left" if lt > 0 else "right", btxt))
                else:
                    log("2. forward %.0fmm (no pose after the turn: %s - the fixed approach)" % (FORWARD_MM, btxt))
            else:
                log("2. forward %.0fmm" % FORWARD_MM)
            if approach_mm < 20.0:
                ok2, moved, why = True, 0.0, "completed"
            else:
                ok2, moved, why = drive.go(approach_mm, label="approach the water", no_obstacle_guard=True)
            log("   moved %.0fmm (%s)" % (moved, why))
            fwd_moved = moved
            no_reach = False
            if not ok2:
                if "stalled" in str(why) and fwd_moved >= approach_mm - STALL_AT_WATER_MM:
                    # 2026-11-22: pressing on the bowl's stand at the end of the approach = AT the water
                    log("   stalled %.0f mm in (within %.0f of %.0f): against the bowl's stand - AT the water"
                        % (fwd_moved, STALL_AT_WATER_MM, approach_mm))
                    why = "completed"
                else:
                    # 2026-11-22: was "ABORTING" + exit right here - stranded beside the water with the arm up
                    log("   did not reach the water (%s) - NOT pumping; backing out %.0f mm and going HOME" % (why, fwd_moved))
                    no_reach = True

            if spot_mode and not no_reach:
                # 2026-12-02: face the saved heading, then square the distance to the spot on the live pose
                bxy, bh, _bfix, btxt = pose_best(node, chassis)
                if bxy is not None:
                    dh = G.diff_deg(spot[2], bh)
                    if abs(dh) > SPOT_FACE_DEG:
                        okf, _, whyf = turn.by(dh, "face the water (saved heading %+.1f)" % spot[2], tol=TURN_TOL_DEG,
                                               allow_arc=False)
                        log("   turned %+.1f to the saved heading: %s" % (dh, "ok" if okf else whyf))
                for s_try in range(1, SPOT_TRIES + 2):
                    bxy, bh, _bfix, btxt = pose_best(node, chassis)
                    if bxy is None:
                        log("   at the water (%d): no pose (%s) - keeping the drive" % (s_try, btxt))
                        break
                    al, lt = _along_lat(bxy, bh, spot[:2])
                    d_spot = G.dist_mm(bxy, spot[:2])
                    log("   at the water (%d): %s - the spot is %.0f mm %s, %.0f mm %s (%.0f mm away)"
                        % (s_try, btxt, abs(al), "ahead" if al > 0 else "behind",
                           abs(lt), "left" if lt > 0 else "right", d_spot))
                    if abs(al) < SPOT_OK_MM or s_try > SPOT_TRIES:
                        break
                    if al > 0:
                        _okc, mvc, whyc = drive.go(al, label="closer to the water", no_obstacle_guard=True)
                    else:
                        _okc, mvc, whyc = drive.go(-al, reverse=True, label="back to the water spot",
                                                   floor_half_mm=BACKOFF_FLOOR_HALF_MM)
                    log("   moved %.0f mm %s (%s)" % (mvc, "forward" if al > 0 else "back", whyc))
                    chassis.stop(); chassis.pump(0.5)
                if t0_xy is not None and bxy is not None:
                    fwd_moved = G.dist_mm(t0_xy, bxy)           # the back-off retraces THIS (live), not the wheel count
                    log("   from the turn to here: %.0f mm on the live pose (the wheels said %.0f)" % (fwd_moved, moved))
                # 2026-12-04 operator "never fails": off the spot = back out, re-aim on the live pose, drive in again
                for ra in range(1, REAPPROACH_TRIES + 1):
                    if bxy is None or d_spot is None or d_spot <= SPOT_REAPPROACH_MM:
                        break
                    al, lt = _along_lat(bxy, bh, spot[:2])
                    log("   RE-APPROACH %d of %d: %.0f mm from the water spot (%.0f mm %s of my line) - backing out "
                        "%.0f mm, re-aiming on the live pose, driving in again (the tube stays up)"
                        % (ra, REAPPROACH_TRIES, d_spot, abs(lt), "left" if lt > 0 else "right", REAPPROACH_BACK_MM))
                    _okr, mvr, whyr = drive.go(REAPPROACH_BACK_MM, reverse=True, label="re-approach: back out",
                                               floor_half_mm=BACKOFF_FLOOR_HALF_MM)
                    log("   backed out %.0f mm (%s)" % (mvr, whyr))
                    chassis.stop(); chassis.pump(0.5)
                    bxy, bh, _bfix, btxt = pose_best(node, chassis)
                    if bxy is None:
                        log("   re-approach: no pose (%s) - stopping the re-approach" % btxt)
                        d_spot = None
                        break
                    miss = G.diff_deg(_bearing(bxy, spot[:2]), bh)
                    if abs(miss) > TURN_TOL_DEG:
                        okr, _, whyr = turn.by(miss, "re-aim at the water spot", tol=TURN_TOL_DEG, allow_arc=False)
                        if not okr:
                            okr, _, whyr = _turn_with_room(turn, drive, bh + miss, "re-aim at the water spot")
                        log("   re-aimed %+.1f deg at the spot (%s): %s" % (miss, btxt, "ok" if okr else whyr))
                        chassis.stop(); chassis.pump(0.5)
                        bxy, bh, _bfix, btxt = pose_best(node, chassis)
                        if bxy is None:
                            d_spot = None
                            break
                    t0_xy = bxy
                    al, lt = _along_lat(bxy, bh, spot[:2])
                    log("   re-approach: forward %.0f mm (the spot is %.0f mm %s of my line) - %s"
                        % (max(0.0, al), abs(lt), "left" if lt > 0 else "right", btxt))
                    if al >= 20.0:
                        _okr, mvr, whyr = drive.go(al, label="re-approach the water", no_obstacle_guard=True)
                        log("   moved %.0f mm (%s)" % (mvr, whyr))
                    chassis.stop(); chassis.pump(0.5)
                    bxy, bh, _bfix, btxt = pose_best(node, chassis)
                    if bxy is not None and abs(G.diff_deg(spot[2], bh)) > SPOT_FACE_DEG:
                        dh = G.diff_deg(spot[2], bh)
                        okf, _, whyf = turn.by(dh, "face the water (saved heading %+.1f)" % spot[2], tol=TURN_TOL_DEG,
                                               allow_arc=False)
                        log("   turned %+.1f to the saved heading: %s" % (dh, "ok" if okf else whyf))
                        chassis.stop(); chassis.pump(0.5)
                    for s_try in range(1, SPOT_TRIES + 2):
                        bxy, bh, _bfix, btxt = pose_best(node, chassis)
                        if bxy is None:
                            break
                        al, lt = _along_lat(bxy, bh, spot[:2])
                        d_spot = G.dist_mm(bxy, spot[:2])
                        log("   at the water (re-approach %d, %d): %s - the spot is %.0f mm %s, %.0f mm %s (%.0f mm away)"
                            % (ra, s_try, btxt, abs(al), "ahead" if al > 0 else "behind",
                               abs(lt), "left" if lt > 0 else "right", d_spot))
                        if abs(al) < SPOT_OK_MM or s_try > SPOT_TRIES:
                            break
                        if al > 0:
                            _okc, mvc, whyc = drive.go(al, label="closer to the water", no_obstacle_guard=True)
                        else:
                            _okc, mvc, whyc = drive.go(-al, reverse=True, label="back to the water spot",
                                                       floor_half_mm=BACKOFF_FLOOR_HALF_MM)
                        log("   moved %.0f mm %s (%s)" % (mvc, "forward" if al > 0 else "back", whyc))
                        chassis.stop(); chassis.pump(0.5)
                    if t0_xy is not None and bxy is not None:
                        fwd_moved = G.dist_mm(t0_xy, bxy)
                        log("   from the re-aim to here: %.0f mm on the live pose" % fwd_moved)

            # 2026-11-21 audit: nothing senses the bowl (under the LiDAR plane). A SHORT approach may leave the tube beside
            # it: pumping then runs the refill pump dry, and Cortex would still reset the spray count to 0.
            short = approach_mm - moved
            clean = str(why).strip() == "completed"       # 2026-11-22: a COMPLETED approach is at the water (A)
            far = spot_mode and d_spot is not None and d_spot > SPOT_PUMP_MAX_MM
            if spot_mode and d_spot is not None:
                short_bad = far                           # 2026-12-02: the live pose decides, not the wheel count
                if not far and not no_reach:
                    log("   AT THE WATER: %.0f mm from the saved spot (%s) - pumping" % (d_spot, btxt))
            else:
                short_bad = short > APPROACH_TOL_MM and not clean
                if short > APPROACH_TOL_MM and clean:
                    log("   approach completed: measured %.0f of %.0f mm (the wheel scale re-learns; not blocked) - pumping"
                        % (moved, approach_mm))
            if no_reach or short_bad:
                if far:
                    log("   NOT PUMPING: the live pose puts me %.0f mm from the water spot (over %.0f) - the tube may miss"
                        " the bowl (never run the pump dry). Going home, spray count KEPT." % (d_spot, SPOT_PUMP_MAX_MM))
                else:
                    log("   NOT PUMPING: the approach stopped %.0f mm short of %.0f (tolerance %.0f) - the tube may be beside"
                        " the bowl. No pump, going home, spray count KEPT." % (short, approach_mm, APPROACH_TOL_MM))
                set_servo(chassis, pub, SERVO_DEPLOY, log)      # same end state as a normal refill (arm down)
                time.sleep(SERVO_FULL_SETTLE_S)
                pumped = False
            else:
                log("")
                log("3. %s ALL THE WAY DOWN - into the water (it stays down from here on)" % SERVO_NAME)
                chassis.stop()
                set_servo(chassis, pub, SERVO_DEPLOY, log)
                time.sleep(SERVO_FULL_SETTLE_S)          # from ALL the way up: the full 0 -> 180 sweep

                log("")
                log("4. refill (up to %.1fs, never past %.0f%% by the level node)"
                    % (REFILL_MAX_S, FULL_PCT))
                pumped = refill(log)
            if pumped and os.path.exists(PUMP_TEST_FLAG):
                try:
                    os.remove(PUMP_TEST_FLAG)                   # one-shot: the next refill is a normal one again
                except OSError:
                    pass
                pump_test(log)

            if a.stay:
                log("")
                log("STOPPING HERE as asked - tube left DEPLOYED, rover not moved")
                log("back. Stow it with:")
                log("    ros2 topic pub --once %s std_msgs/msg/Int32 '{data: %d}'"
                    % (SERVO_TOPIC, SERVO_STOW))
                return 0


            # 2026-11-12 20:52 operator: "ENTIRE body out of bounds on back and right" - in 296, back 337 (the
            # fixed BACK_MM = FORWARD + 25) left it ~40 mm right of HOME before the turn. Back out EXACTLY what
            # the approach measured, then square the leg on the live pose (6b) before turning.
        # 2026-11-25 operator "drove 800 mm out of arena after a refill": the pump spike resets the motor board + LiDAR
        # over USB. Never drive the back-off until a FRESH scan proves they recovered - driving blind overshot the arena.
        # 2026-11-26: back_mm MUST be computed BEFORE the recovery gate references it. It used to be assigned below this
        # block -> UnboundLocalError once pumped was True, so the entire back-off + return home never ran and the rover
        # was stranded out at the water after a successful pump.
        back_mm = fwd_moved + BACK_EXTRA_MM if (fwd_moved > 0.5 * FORWARD_MM or no_reach) else BACK_MM
        if pumped and back_mm >= 20.0:
            log("   letting the motor board + LiDAR recover from the pump spike...")
            t_rec = time.time(); ok_rec = False
            while time.time() - t_rec < POST_PUMP_RECOVER_S:
                if chassis.fresh_scan(timeout=1.0) is not None:
                    ok_rec = True; break
                chassis.pump(0.3)
            if not ok_rec and not a.force:
                log("   the LiDAR/board did NOT recover after the pump (USB spike) - NOT driving home blind.")
                log("   Carry me from the water onto HOME facing forward, then Reset Pose. (Permanent fix: flyback")
                log("   diode across the pump / a powered USB hub, so the spike stops resetting the boards.)")
                set_servo(chassis, pub, SERVO_DEPLOY, log)
                return 1
            log("   recovered (fresh scan) - backing off")
        log("")
        log("6. back %.0fmm (the approach measured %.0f)" % (back_mm, fwd_moved))
        if back_mm < 20.0:                       # 2026-11-22: failed right at the start - nothing to back out
            ok3, moved, why = True, 0.0, "nothing to back out"
        else:
            ok3, moved, why = drive.go(back_mm, reverse=True, label="back off", floor_half_mm=BACKOFF_FLOOR_HALF_MM)
        log("   moved %.0fmm back (%s)" % (moved, why))
        # 2026-11-22 operator: someone behind = WAIT for them, then finish the back-off (was: end beside the water)
        for b_try in range(1, BACKOFF_RETRIES + 1):
            if ok3 or back_mm - moved < 20.0:
                ok3 = True
                break
            import m2_run
            log("   something behind me - waiting up to %.0f s for it to move (%d of %d)"
                % (BACKOFF_WAIT_S, b_try, BACKOFF_RETRIES))
            if not m2_run.wait_clear(chassis, BACKOFF_WAIT_S):
                log("   still there after %.0f s" % BACKOFF_WAIT_S)
                continue
            ok3, mv3, why = drive.go(back_mm - moved, reverse=True, label="back off (rest)", floor_half_mm=BACKOFF_FLOOR_HALF_MM)
            moved += mv3
            log("   moved %.0fmm more back (%s) - %.0f of %.0f" % (mv3, why, moved, back_mm))
        if not ok3:
            # 2026-10-26 audit: this carried on and exited 0. A short back-off
            # leaves the rover beside the water, NOT at HOME; exit 1 tells Cortex
            # so (auto-refill then will not drive from here).
            log("   STOPPED: did not back off the full %.0fmm - not turning beside the tank." % back_mm)
            return 1
        # 6b. still facing the water (arena -x): put HOME's x under the rover on the LIVE pose before the turn,
        # so the turn and 7b only have the forward/back left to fix. +x is right; forward here goes to -x.
        for leg_try in range(1, LEG_FIX_TRIES + 1):
            hp6, hwhy6 = pose_at_home(node, chassis, any_heading=True)
            if LIVE_XY is None or LIVE_H is None:
                log("   6b: no live pose fix (%s) - not correcting here (7c squares it up on HOME)" % hwhy6)
                break
            c6 = math.cos(math.radians(LIVE_H))
            if abs(c6) < 0.5:
                log("   6b: heading %+.1f does not run along HOME's x line - not correcting here (7c does)" % LIVE_H)
                break
            dx = LIVE_XY[0] - G.HOME_XY[0]
            dx_est = pose.xy[0] - G.HOME_XY[0]
            log("   6b (%d): %.0f mm %s of HOME (my own estimate: %.0f mm %s)" % (leg_try, abs(dx), "RIGHT" if dx > 0 else "left",
                                                                         abs(dx_est), "RIGHT" if dx_est > 0 else "left"))
            # 2026-12-02 operator "200mm too far from home": 6b refused (live 141 mm vs wheels 25 mm) and the LIVE pose was
            # right - the back-off had slipped, and it ended ~150 mm left of HOME. The live pose (placed on the saved map
            # at boot, fresh fix only) now decides; the wheel estimate is only logged. (Was: both must agree, 11-22.)
            t6 = -dx / c6                       # along my heading, + = forward. Facing -x (c6 = -1): RIGHT of HOME = forward
            if abs(t6) < LEG_FIX_MIN_MM:
                break
            if abs(t6) > HOME_FIX_MAX_MM:
                log("   6b: %.0f mm is more than this leg can be off - not guessing here (7c drives onto HOME)" % abs(t6))
                break
            if t6 > 0:
                _, mv, why6 = drive.go(t6, label="onto HOME's line")
            else:
                import m2_run
                mv, why6 = m2_run.reverse_patient(chassis, -t6)
            log("   6b: moved %.0f mm %s (%s)" % (mv, "forward" if t6 > 0 else "back", why6))
            chassis.stop(); chassis.pump(0.5)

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
                            tol=TURN_TOL_DEG, allow_arc=False)
        off = G.diff_deg(h0, pose.heading)
        if abs(off) > STEP7_OK_DEG:
            # 2026-11-22 (return-only 23:39: refused by 1 mm, 59 vs 60): make room and turn again, as turn 1 does
            _turn_with_room(turn, drive, h0, "face forward")
            off = G.diff_deg(h0, pose.heading)
        skip_7b = False
        if abs(off) > STEP7_OK_DEG:
            # 2026-12-04 operator "never fails": was "return 1" here (15:43, 11-28: something beside the rover blocked the
            # last degrees). M1 SIMPLE's drive onto HOME (7c) makes room, reverses onto HOME and squares up + park fix.
            log("   NOT facing forward after 3 attempts (%+.1f deg off) - 7c: M1 SIMPLE drives onto HOME" % off)
            skip_7b = True
        if abs(off) > 2.0:
            # 2026-11-22 (B): the last few degrees refused beside the wall - go on onto HOME, never strand 10 cm out
            log("   %+.1f deg off after 3 attempts (the last degrees refused) - within %.0f: going on onto HOME"
                % (off, STEP7_OK_DEG))
        # 2026-10-26 21:37: the turn above steers on this script's own estimate and ended
        # 3.8 deg off the HOME mark (measured against the saved HOME view). Square up on
        # the LIVE pose (room scan-matched) before the straight move onto HOME.
        pose_at_home(node, chassis, any_heading=True)
        live_ok = not skip_7b
        if LIVE_H is not None and not skip_7b:
            d_live = G.diff_deg(90.0, LIVE_H)
            # 2026-11-12 operator "ending went out of bounds": the gyro had it +0.7 deg off, the
            # live pose (scan match had just aliased) said -23.2 and it turned 23 deg off HOME.
            # The gyro turn is good to a few deg; a bigger disagreement means the POSE is wrong.
            if abs(d_live) > LIVE_FIX_MAX_DEG:
                live_ok = False
                log("   live pose says %+.1f deg off forward but the gyro turn says %+.1f - the pose is "
                    "wrong (> %.0f deg apart): NOT turning, NOT moving on it" % (-d_live, off, LIVE_FIX_MAX_DEG))
            elif abs(d_live) > 1.5:
                okl, _, whyl = turn.by(d_live, "face forward (live pose)", allow_arc=False)
                log("   live pose said %+.1f deg off forward - turned %+.1f: %s"
                    % (-d_live, d_live, "ok" if okl else whyl))
        # 7b. back ONTO HOME: the two turns in place slide the rover forward on the carpet
        # (2026-10-26: both refills ended 68-72 mm forward of HOME, so the next mission
        # started off the mark). Facing HOME's forward now: a straight move fixes it.
        # 2026-11-12 operator "caught in carpet": it ended 155 mm forward (over the old 150 limit, so
        # it stayed there) and one reverse on this carpet delivers ~2/3 of what it asks. Now CLOSED-LOOP:
        # move, re-read the live pose, up to HOME_FIX_TRIES times, until within HOME_FIX_MIN_MM.
        for fix_try in range(1, HOME_FIX_TRIES + 1):
            hp, hwhy = pose_at_home(node, chassis, any_heading=True)
            lp = LIVE_XY if live_ok else None
            if lp is None:
                break
            fwd = lp[1] - G.HOME_XY[1]                  # facing +90: arena +y is forward
            log("")
            log("7b. back onto HOME (%d): %.0f mm %s of it" % (fix_try, abs(fwd), "forward" if fwd > 0 else "behind"))
            if abs(fwd) < HOME_FIX_MIN_MM or (fix_try > 1 and abs(fwd) < LEG_FIX_MIN_MM):   # 2026-11-13: no tiny re-corrections (23 fwd -> 24 back -> 53 fwd)
                log("   on HOME")
                break
            if abs(fwd) > HOME_FIX_MAX_MM:
                log("   %.0f mm is more than a refill can slide - not guessing, staying here" % abs(fwd))
                break
            if fwd > 0:
                # the slow learned reverse (M1's back-out: 181 of 183, 204 of 206 mm). The
                # drive's cut floor + coast made 21:37's 39 mm into 66 mm
                import m2_run
                moved, why = m2_run.reverse_patient(chassis, fwd)
            else:
                _, moved, why = drive.go(abs(fwd), label="onto HOME")
            log("   moved %.0f mm %s (%s)" % (moved, "back" if fwd > 0 else "forward", why))
            chassis.stop(); chassis.pump(0.5)
        # 7c. 2026-12-02 operator "too far from home": 7b only moves along HOME's forward line, so a sideways miss stayed.
        # The live pose has the last word: still off HOME -> M1 SIMPLE's drive onto HOME (A* in reverse + square up),
        # the same finish M1 and M2 use. The arm is not touched.
        hp7, hwhy7 = pose_at_home(node, chassis, any_heading=True)
        log("")
        if LIVE_XY is None or LIVE_H is None:
            log("7c. no live pose fix (%s) - ending on the wheel/gyro estimate" % hwhy7)
        else:
            d7, e7 = G.dist_mm(LIVE_XY, G.HOME_XY), G.diff_deg(90.0, LIVE_H)
            if d7 <= HOME_DONE_MM and abs(e7) <= HOME_DONE_DEG:
                log("7c. ON HOME by the live pose: %.0f mm / %+.1f deg" % (d7, e7))
            else:
                log("7c. %.0f mm / %+.1f deg from HOME on the live pose (%s) - M1 SIMPLE drives onto HOME "
                    "(A* in reverse + square up)" % (d7, e7, hwhy7))
                chassis.stop()
                act.arm(False)                   # m1_simple arms the wheels itself
                rc7 = _run_home([sys.executable, "-u", "scripts/m1_simple.py", "--run", "--to-home"],
                                os.path.expanduser("~/m2-flawless/fpms_rover2"))
                hp7, hwhy7 = pose_at_home(node, chassis, wait_s=6.0, any_heading=True)
                log("   drive onto HOME finished (exit %s) - now %s" % (rc7, hwhy7))
        if not pumped and not a.return_only:
            log("REFILL FAILED: waterd did not pump (see above) - back at HOME.")
            return 1
        # 2026-10-26 (operator approved): the first spray after a refill came out DRY
        # twice (M2 16:22, M1 19:14) while the board ran the pump - air in the spray
        # line. A short prime here, rover back on HOME, so the next mission's spray
        # starts with water in the line.
        log("")
        log("8. prime the spray line: %d ms at HOME" % PRIME_MS)
        try:
            r = waterd("/spray?ms=%d" % PRIME_MS, method="POST")
            log("   waterd: %s" % (r,))
        except Exception as e:
            log("   prime failed: %s (the refill itself is done)" % e)
        time.sleep(PRIME_MS / 1000.0 + 1.0)
        return 0
    finally:
        try:
            chassis.stop()
            act.arm(False)                       # the motors only - the arm is left where it is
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


_ARMED_ONCE = False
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


STOP_MARK = "/tmp/fpms-operator-stop"     # 2026-12-02: Cortex STOP / `rover2 stop` touch it BEFORE the SIGTERMs
STOP_MARK_S = 120.0                        # = Cortex STOP_HOLD_S


def operator_stop_age():
    """Seconds since the operator last pressed STOP (the marker's age), or None if not in the last STOP_MARK_S."""
    try:
        age = time.time() - os.stat(STOP_MARK).st_mtime
    except OSError:
        return None
    return age if age < STOP_MARK_S else None


def _never_strand(rc):
    """2026-12-02 operator ("check all code for any errors that stop it from moving - I don't want any"): a refill that
    stopped early after it started driving used to leave the rover beside the water. Now: M1 SIMPLE's A* drive onto
    HOME. The tube is NOT moved (operator 10-26: the arm moves exactly twice, never at the end, not even on a stop -
    the 12-02 first cut stowed it; removed the same day). NEVER after STOP: SIGTERM = KeyboardInterrupt, which
    does not reach here, and the STOP marker is checked here and again by the drive home as it starts. A latched
    e-stop makes the drive home's pre-flight refuse by itself."""
    if rc == 0 or not _ARMED_ONCE or "--run" not in sys.argv:
        return rc
    age = operator_stop_age()
    if age is not None:
        print("REFILL: the operator pressed STOP %.0f s ago - NOT driving home by myself" % age, flush=True)
        return rc
    print("\nREFILL stopped early (exit %s) - NOT staying beside the water: driving HOME (the tube stays where it is)"
          % rc, flush=True)
    rc_h = _run_home([sys.executable, "-u", "scripts/m1_simple.py", "--run", "--to-home"],
                     os.path.expanduser("~/m2-flawless/fpms_rover2"), env=dict(os.environ, FPMS_AUTO_HOME="1"))
    print("  drive home finished (exit %s)" % rc_h, flush=True)
    return rc


if __name__ == "__main__":
    sys.exit(_never_strand(main()))
