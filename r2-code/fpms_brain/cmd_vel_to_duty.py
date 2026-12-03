#!/usr/bin/env python3
"""cmd_vel -> cmd_duty. The piece that lets Nav2 drive this rover at all.

THE PROBLEM THIS SOLVES
-----------------------
Nav2, teleop and every standard ROS controller command a VELOCITY. This
chassis has a floor below which it simply does not move, and that floor is
FAST: duty 22, the lowest that turns the wheels at all, already does ~171
mm/s. So anything slower than that has to be made by switching the motors on
and off - the average is the speed. Above the floor it uses the measured
duty->speed line directly.

(An earlier version of this file described a "cliff" at duty 24, from a
two-point chord across a knee that does not exist. duty_probe.py measured the
real curve and it is roughly linear. See the constants below.)

SIGN -- READ THIS BEFORE CHANGING IT
------------------------------------
POSITIVE DUTY IS FORWARD on this chassis, after the MOTORn_INV flip in
firmware v3.00.01. Three current sources agree:

    fpms_stm32_bridge.py:48-57  the node that CONSUMES /cmd_duty: "in the
        golden file the paths that ran M1/M2 use POSITIVE duty for forward
        (B6_FORWARD_POWER = 26  # PHASE5: flipped -- new chassis is opposite
        sign)... The stale header comment at its line 14 ('set_motor negative
        values drive forward') predates that PHASE5 flip and is contradicted
        by the constants below it."
    fpms_jog_core.py:101        FORWARD_SIGN = +1
    fpms_missions.py:1143       DUTY_FORWARD_SIGN = 1

An earlier version of this file negated the duty, on the authority of that one
stale phase6 header. That would have driven the rover BACKWARD and, because
the negation hits both wheels, turned it the WRONG WAY too - a point
reflection of the commanded twist. Under Nav2 that is a runaway: it commands
forward, the error grows, it commands more forward.

fpms_missions.py:1144 records DUTY_FORWARD_SIGN_MEASURED = False, so nobody
has done the wheels-up check. FORWARD_SIGN below is the single place to flip
if that check ever contradicts these three.

SAFETY
------
 - The bridge boots DISARMED and ignores this node until armed.
 - This stops publishing the moment cmd_vel goes stale, so a dead planner
   stops the rover rather than latching its last command.
 - It does NOT spam zeros at full rate: the bridge is last-writer-wins on
   /cmd_duty, and a 50 Hz stream of idle zeros interleaves into every other
   publisher and blocks fpms_jog (which refuses to run with >1 publisher).
"""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray, String

# ---- MEASURED ON THIS ROVER, 2026-08-25, by duty_probe.py.
#
# Every duty from 22 to 40 moved the wheels. Two things this overturned:
#
#  * fpms_jog_core.py's "duty 38 stalls from rest; PWM dead zone around 36-38"
#    is NOT true of this firmware. Nothing stalled.
#  * THERE IS NO CLIFF. The old model took a two-point chord across an
#    imagined knee (21 mm/s at duty 22, 205 at 24) and got 92 mm/s per duty
#    count. Measured, duty 22 already gives 171 mm/s and the curve is roughly
#    linear at ~23 mm/s per count:
#
#      duty  22   24   26   28   32   36   40
#      mm/s 171  197  251  285  367  440  582
#
# These are averages over a 0.35 s pulse FROM REST, so they include
# acceleration and understate the steady-state speed. That is the right
# quantity for the pulsed regime, and a conservative one for continuous
# driving. Re-measure with longer pulses to refine the continuous end.
FORWARD_SIGN = +1         # positive duty drives forward (firmware v3.00.01)
DUTY_FLOOR = 22.0         # lowest duty measured to move; true stall is below
SPEED_AT_FLOOR = 171.0    # mm/s at DUTY_FLOOR
MM_PER_DUTY = 22.8        # (582-171)/(40-22), measured
DUTY_DEAD = DUTY_FLOOR    # nothing is commanded between 0 and the floor

MAX_DUTY = 38             # DRIVE cap. Turning has its own, higher one.

# ---- TURNING IS A DIFFERENT REGIME, MEASURED SEPARATELY (turn_probe.py).
#
# An earlier version fed the drive curve for both, and the rover simply did
# not turn: commanded 0.80 rad/s for 0.7s, measured 0.9 degrees. In a spin all
# four wheels scrub sideways, so the same duty buys far less rotation:
#
#   duty   22   30   38   42   46   50
#   deg/s 1.5  6.5 13.5 21.3 21.0 34.8
#
# Nothing turns usefully below duty 38, and duty 50 - exactly the TURN_POWER
# the golden build used - gives 34.8 deg/s = 0.61 rad/s. The bridge's cap was
# 40, which is why turning looked impossible; it is now 50 via
# FPMS_BRIDGE_MAX_DUTY, deliberately, to match the build that worked.
TURN_DUTY_FLOOR = 38.0
TURN_DEGPS_AT_FLOOR = 13.5
TURN_DUTY_MAX = 50.0
TURN_DEGPS_PER_DUTY = (34.8 - 13.5) / (50.0 - 38.0)
TURN_W_MIN = math.radians(TURN_DEGPS_AT_FLOOR)    # 0.24 rad/s
TURN_W_MAX = math.radians(34.8)                   # 0.61 rad/s

TRACK_MM = 170.0
CMD_TIMEOUT_S = 0.4
RATE_HZ = 50.0
MIN_ON_MS = 70.0          # a pulse shorter than this is eaten by inertia
MAX_PERIOD_MS = 700.0
IDLE_KEEPALIVE_S = 0.25   # while idle, publish zeros at 4 Hz, not 50


def turn_duty_for(w_rad_s):
    """Differential duty for a commanded yaw rate, from the MEASURED turn
    curve. Returns 0 below the floor - a rotation slower than the chassis can
    make is not something to fake with the drive curve."""
    dps = abs(math.degrees(w_rad_s))
    if dps < TURN_DEGPS_AT_FLOOR * 0.5:
        return 0.0
    d = TURN_DUTY_FLOOR + (dps - TURN_DEGPS_AT_FLOOR) / TURN_DEGPS_PER_DUTY
    return max(TURN_DUTY_FLOOR, min(TURN_DUTY_MAX, d))


def duty_for(speed_mm_s):
    """Signed duty for one wheel, POSITIVE = FORWARD.

    Returns (duty, pulse_fraction). fraction < 1 means the caller must switch
    this duty on and off to reach the average, because the chassis has no
    continuous control below the cliff.
    """
    s = abs(float(speed_mm_s))
    if s < 1.0:
        return 0.0, 0.0
    sgn = 1.0 if speed_mm_s > 0 else -1.0
    if s >= SPEED_AT_FLOOR:
        d = DUTY_FLOOR + (s - SPEED_AT_FLOOR) / MM_PER_DUTY
        return sgn * min(d, MAX_DUTY), 1.0
    return sgn * DUTY_FLOOR, max(0.0, min(1.0, s / SPEED_AT_FLOOR))


class CmdVelToDuty(Node):
    def __init__(self):
        super().__init__("fpms_cmd_vel_to_duty")
        self.pub = self.create_publisher(Int32MultiArray, "/cmd_duty", 10)
        self.info = self.create_publisher(String, "/fpms/brain/drive", 10)
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd, 10)
        self.v = 0.0
        self.w = 0.0
        self.t_cmd = 0.0
        self.t0 = time.monotonic()
        self._last = None
        self._last_pub = 0.0
        self._win_need = None
        self._win_end = 0.0
        self.create_timer(1.0 / RATE_HZ, self._tick)
        self.get_logger().info(
            "cmd_vel -> cmd_duty up. MEASURED curve: floor duty %.0f = %.0f "
            "mm/s, %.1f mm/s per duty count. Below the floor speed it PULSES "
            "per wheel. FORWARD_SIGN=%+d."
            % (DUTY_FLOOR, SPEED_AT_FLOOR, MM_PER_DUTY, FORWARD_SIGN))

    def _on_cmd(self, msg):
        self.v = float(msg.linear.x) * 1000.0
        self.w = float(msg.angular.z)
        self.t_cmd = time.monotonic()

    def _tick(self):
        now = time.monotonic()
        if (now - self.t_cmd) > CMD_TIMEOUT_S or (abs(self.v) < 1.0 and
                                                  abs(self.w) < 0.01):
            return self._idle(now)

        # DRIVE and TURN are separate regimes and are mixed as separate
        # terms. Treating a spin as "two wheel speeds" and looking both up in
        # the drive curve is what made the rover fail to turn at all.
        dl, fl = duty_for(self.v)
        dr, fr = duty_for(self.v)
        td = turn_duty_for(self.w)
        if td > 0.0:
            # +w is CCW/left: right wheel drives forward, left backward.
            sgn = 1.0 if self.w > 0 else -1.0
            dl -= sgn * td
            dr += sgn * td
            fl = fr = 1.0          # a turn is never pulsed; see TURN_W_MIN

        # ONE shared period so the wheels stay phase-locked, but each wheel
        # gated on ITS OWN fraction. Gating both on the smaller fraction (an
        # earlier version did) makes both averages equal, which drives the
        # commanded angular velocity to ZERO - the rover drove dead straight
        # through every curve it was asked to make.
        frac = min(f for f in (fl, fr) if f > 0.0) if (fl > 0 or fr > 0) else 0.0
        on_l = on_r = True
        if 0.0 < frac < 1.0:
            # The period is CLAMPED, not used to veto the whole command. The
            # previous version returned idle - zeroing BOTH wheels - whenever
            # the slower wheel needed a period over MAX_PERIOD_MS. That is the
            # whole v ~ 0.085*w family, the pivot-about-one-wheel twists DWB
            # emits constantly near a goal: measured dead at v=0 w=0.20,
            # v=0.05 w=0.5, v=0.10 w=1.0 and more. Nav2 commanded, nothing
            # moved, and it looked exactly like a dead bridge.
            #
            # A differential drive with ONE wheel stopped still turns. So the
            # sub-threshold wheel is dropped and the other keeps driving.
            need = min(MIN_ON_MS / max(frac, 1e-3), MAX_PERIOD_MS)
            # Latch the window: `need` is recomputed every tick, and letting a
            # shrinking period move the modulus under a running pulse can cut
            # that pulse below MIN_ON_MS.
            if self._win_need is None or now >= self._win_end:
                self._win_need = need
                self._win_end = now + need / 1000.0
            need = self._win_need
            phase = (need / 1000.0 - max(0.0, self._win_end - now)) * 1000.0
            on_l = (need * fl) >= MIN_ON_MS and phase < need * fl
            on_r = (need * fr) >= MIN_ON_MS and phase < need * fr
            if (need * fl) < MIN_ON_MS and (need * fr) < MIN_ON_MS:
                # Both wheels below the shortest pulse that moves this
                # chassis: the command is slower than the hardware can
                # express. Say so - going quiet here is indistinguishable
                # from a dead bridge, which cost real diagnosis time.
                self._unachievable(now)
                return
        else:
            self._win_need = None

        wl = int(round(FORWARD_SIGN * dl)) if on_l else 0
        wr = int(round(FORWARD_SIGN * dr)) if on_r else 0
        cap = TURN_DUTY_MAX if td > 0.0 else MAX_DUTY
        wl = max(-cap, min(cap, wl))
        wr = max(-cap, min(cap, wr))
        self._emit([wl, wl, wr, wr],
                   "v=%.0fmm/s w=%.2f -> L%d R%d%s"
                   % (self.v, self.w, wl, wr,
                      "" if frac >= 1.0
                      else " (pulsed L%.0f%% R%.0f%%)" % (fl * 100, fr * 100)))

    def _unachievable(self, now):
        """Report a command the chassis physically cannot make, then stop."""
        if self._last != [0, 0, 0, 0]:
            self._emit([0, 0, 0, 0],
                       "UNACHIEVABLE v=%.0fmm/s w=%.2f: slower than the "
                       "shortest pulse that moves this chassis (~%.2f rad/s "
                       "spin floor)" % (self.v, self.w,
                                        2.0 * SPEED_AT_FLOOR / TRACK_MM
                                        * (MIN_ON_MS / MAX_PERIOD_MS)))
        else:
            self._idle(now)

    def _idle(self, now):
        """Zeros on entry, then a slow keepalive - not 50 Hz of them."""
        if self._last == [0, 0, 0, 0] and (now - self._last_pub) < IDLE_KEEPALIVE_S:
            return
        self._emit([0, 0, 0, 0], "idle")

    def _emit(self, duty, why):
        m = Int32MultiArray()
        m.data = [int(x) for x in duty]
        self.pub.publish(m)
        self._last_pub = time.monotonic()
        if duty != self._last:
            self._last = list(duty)
            s = String()
            s.data = why
            self.info.publish(s)


def main():
    rclpy.init()
    n = CmdVelToDuty()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            m = Int32MultiArray()
            m.data = [0, 0, 0, 0]
            n.pub.publish(m)
        except Exception:
            pass
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
