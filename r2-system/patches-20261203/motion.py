"""Turning and driving. Discrete by design, closed on the LiDAR.

WHY EXECUTION IS DISCRETE AND NOT A CONTROLLER
----------------------------------------------
Nav2's MPPI and DWB were both tried. The operator's report was: "it did not
succeed, it failed, it's exactly 800mm left of the zone, and it was too
complex, and it spun too much."

All of that follows from ONE fact about the chassis: it does not pivot, it
ARCS, about a ~143mm radius. A sampling controller re-steers continuously, so
every heading correction is ALSO a 143mm translation. The rover walks itself
sideways while faithfully "following" the path. The controller was doing its
job; the job is wrong for this chassis.

So: turn, stop, measure. Drive straight, stop, measure. Between segments the
rover is stationary and its pose is re-read, so the arc error from a turn is
OBSERVED rather than accumulated. Nav2 keeps the half it is good at - A* over
a costmap - and loses the half that hurts.

THE CHASSIS INTERFACE
---------------------
Everything here talks to a `chassis` object, never to ROS directly, so all of
it is testable on a laptop with a fake. It must provide:

    duty(left, right)        signed motor duty, -100..100
    stop()
    pump(seconds)            spin callbacks, let scans arrive
    scan()                   latest LaserScan-like, or None
    fresh_scan(timeout)      a scan newer than now, or None
    travelled_mm()           wheel distance since the last reset
    reset_travel()
    gyro_integral_deg()      integrated gyro since reset, or None
    reset_gyro()
    ticks_ok()               are the wheel encoders still updating
"""
import json
import math
import os
import time

from . import geometry as G
from . import learned as L
from . import safety as S


# ---------------------------------------------------------------------------
# TURNING
# ---------------------------------------------------------------------------
# Measured on this chassis. Turn rate vs duty is 6.3x NON-LINEAR, and below
# about duty 30 the wheels do not reliably break stiction at all.
TURN_RATE_DPS = {53: 93.0, 50: 77.8, 42: 36.0, 36: 12.0}   # 53: 2026-11-18 "slightly faster turning" (50->53, rate by the 42-50 slope)
# 2026-11-18 operator: "M2 took too long - max 30 s ... slightly faster turning, and smarter IMU so docking takes less
# time". A turn was 4-5 TIMED bursts, each + a 0.9 s stand-still LiDAR match (6-7 s per turn). Now a burst STOPS ON THE
# GYRO: |gyro integral| x the gyro scale LEARNED from the LiDAR matches, minus the learned coast. The LiDAR match after it
# still measures the turn (and keeps teaching the scale), so the gyro only decides WHEN TO STOP, never what was turned.
TURN_GYRO_STOP = True
TURN_GYRO_SLACK = 1.8          # a gyro-stopped burst may run this much longer than the timed estimate (a slow pack)
TURN_GYRO_FILE = os.path.expanduser("~/.fpms_turn_gyro.json")   # scale + coast survive between runs
TURN_GYRO_SCALE0 = 4.0         # the gyro under-reads ~4x (ros_node._on_imu); replaced by the first measured burst
TURN_GYRO_GAIN = 0.4
# 2026-11-20 WRO booth (operator: "M2 takes WAY too much time. 1 degree turns isn't going to cut it. Fix turning with
# real IMU data"): within 200 mm of anything (always, at the booth) a turn used to be 0.30 s timed bursts at duty 42,
# 1-5 deg each (a 39 deg turn = 12 bursts, 14 s). Now a near turn is ONE gyro-stopped burst at duty 50, with the
# body gap watched LIVE on every scan during the swing instead of being budgeted in advance by short bursts.
TURN_IMU_CLOSE = True
# 2026-11-21 (operator: "Rover 1 had the same issue. Check how that agent solved it"): with the wheels in the air M3 runs
# ~20 % slower than the others at the same raw duty, so in a raw-duty pivot it stalls and is dragged. Rover 1's fix: turn
# with the BOARD'S OWN SPIN (set_car_run 5/6, speed 60, its per-wheel speed control drives the weak motor too), stopped
# on the gyro with a lead for the coast. Turns smaller than TURN_SPIN_MIN_DEG keep the short duty bursts.
TURN_SPIN = os.environ.get("FPMS_TURN_SPIN", "1") == "1"
TURN_SPIN_SPEED = int(os.environ.get("FPMS_TURN_SPIN_SPEED", "100"))  # Rover 1 uses 60; on Rover 2 60 = ~3 deg/s on the floor (11-21)
TURN_SPIN_MIN_DEG = 15.0
TURN_SPIN_LEAD_DEG = 1.0       # stop this early ... (11-21 test: the spin coasts < 1 deg after the stop)
TURN_SPIN_COAST_S = 0.02       # ... plus rate x this (0.10 stopped 7 deg short at 56 deg/s)
TURN_GYRO_MAX_S = 15.0        # hard ceiling of one continuous gyro turn (10 cut a 103 deg turn at 86: ~8.6 deg/s here)
TURN_GYRO_MIN_DPS = 7.0       # the slowest turn rate seen at duty 50 (booth carpet ~10-15 deg/s) - sizes that ceiling
# 2026-11-20 (operator: "if fails, scurve steering arc"): a turn in place that the clearance guard refuses because
# something is BEHIND the body (the wall ~11 cm behind HOME) finishes as a FORWARD ARC instead: inner wheels slow,
# outer fast, stopped on the gyro, front gap watched live. Driving forward while turning opens the gap behind.
TURN_ARC_FALLBACK = True
ARC_V_MPS = float(os.environ.get("FPMS_ARC_V", "0.12"))   # the smooth turn's forward speed - the normal drive speed
ARC_FRONT_STOP_MM = 100.0      # body gap ahead that stops the smooth turn (the forward legs stop at ~100 mm too)
TURN_ARC_INNER = 10           # duty, inner side (forward)
TURN_ARC_OUTER = 46           # duty, outer side (the bridge refuses > 50)
TURN_ARC_MAX_S = 4.0
TURN_ARC_FRONT_MIN_MM = 150.0 # body gap ahead needed to START an arc
TURN_ARC_FRONT_STOP_MM = 80.0 # ...and the arc stops if the gap ahead falls below this
TURN_ARC_MAX = 3              # arcs per turn
TURN_LIVE_FLOOR_MM = 60.0     # stop the swing if the body gap falls below this AND is closing

TURN_TOL_DEG = 2.5        # 2026-11-21: was 1.5 - a smaller target only adds a jerky 5-8 deg correction burst (Rover 1 accepts 3)
_TURN_TOL_DEG_OLD = 1.5        # The loop converges from BELOW, so this is a
                          # systematic UNDERSHOOT budget, not a symmetric
                          # error bar: at 2.5 every turn may legitimately stop
                          # 2.5 deg short, and two of them put the far end of
                          # a 900mm leg 78mm off. 1.5 is proven - run-188
                          # delivered +34.0 on +34.0 and -53.6 on -53.2.
TURN_MIN_BURST_S = 0.14
TURN_MAX_BURST_S = 2.0    # one duty-50 swing covers 155 deg. At 1.4 it
                          # covered only 109, which silently re-introduced a
                          # second burst on exactly the big turns that most
                          # wanted to be one movement.
TURN_STICTION_BURST_S = 0.55   # a burst FOLLOWING a dead one is sized to
                               # break stiction, not to be accurate. run-169
                               # prescribed 0.15s at duty 50 with 11.8 deg
                               # left and kept ordering pulses too short to
                               # move the wheels, exactly when they had
                               # stopped moving.
TURN_CLOSE_BURST_S = 0.30      # near something, cap the burst: a 1.4s burst
                               # arcs ~30 deg = ~75mm of body travel, and
                               # run-064 swept into an object at 180mm having
                               # decided it "was not closing".
TURN_SETTLE_S = 0.6       # stand still before measuring. The match is a
                          # STATIONARY match; measuring during motion smears.
TURN_MAX_BURSTS = 10      # a strong turn does not need fourteen tries. If it
                          # is still going at ten, something is wrong and the
                          # answer is to stop and say so.
TURN_MAX_BURSTS_CLOSE = 24  # ...UNLESS the proximity guard is deliberately
                          # shortening every burst, in which case ten is a
                          # budget sized for a turn that is not happening.
                          # TURN 2 always runs at the planned clearance -
                          # about 110mm of body gap, because that is what the
                          # route asked for - so every burst is capped at
                          # 0.30s and delivers ~6.5 deg at this pack's speed.
                          # A 55 degree turn then needs eight or nine, and
                          # run 198 ran out at -53.5 of -55.0: ONE POINT SIX
                          # DEGREES short of a 1.5 degree tolerance, after
                          # driving the leg perfectly.
                          # So a burst the guard shortened buys back a try,
                          # up to this ceiling. The stall detector is what
                          # stops a genuinely stuck turn, not the budget -
                          # `dead` already ends it after two bursts that
                          # deliver nothing.
# 2026-10-26 12:43, M2 TURN 1: "out of burst budget after 11, still +2.6 deg
# short" at 11.0 V. Every burst of that day, measured: duty 50 delivered 11-25
# deg/s, duty 42 only 2-5 - a 5-10x gap where TURN_RATE_DPS says 2.2x - and the
# ONE global speed factor (learned on the duty-50 bursts) sized every duty-42
# burst for ~12 deg/s. Each delivered ~2 deg; the last 15 deg ate the budget.
# Elsewhere the same 0.14 s duty-42 burst gave 4-5 deg and hunted +-2.4 for nine
# bursts (11:27). So:
TURN_RATE_KEEP = 3        # each duty's OWN measured rate (median of its last 3
                          # bursts in this mission) sizes its bursts; the global
                          # factor x calibration is only the bootstrap.
TURN_WEAK_RATIO = 0.35    # duty 42 measured below this fraction of duty 50 is
                          # STALLING (12:43: 0.13, 11:25: 0.19) - use duty 50
TURN_WEAK_ABOVE_DEG = 8.0 # ...while more than this is left (duty 50's smallest
                          # burst still swings ~6 deg: 0.30 s gave 5.8-6.6);
                          # below it, duty 42 sized on its OWN measured rate
                          # finishes the turn.
TURN_ACCEPT_DEG = 3.0     # DONE inside this, said loudly, when (a) the target
                          # was crossed 6 times by SHORTEST-possible bursts - the
                          # rover cannot move less than one burst here - or
                          # (b) the budget ran out while still converging.
                          # 2.6 deg on TURN 1 is 37 mm at the elbow of an
                          # 819 mm leg; the route had 124 mm of clearance.
TURN_PROGRESS_DEG = 0.3   # out of budget but the last burst still closed this
                          # much: keep going (up to TURN_MAX_BURSTS_CLOSE).
SPEED_MIN, SPEED_MAX = L.BOUNDS["speed"][1], L.BOUNDS["speed"][2]
SPEED_GAIN = 0.5
RATE_HEADROOM = 1.25      # how much faster than the MEASURED rate a burst is
                          # allowed to assume the rover might go.
                          # This is the number that decides whether a turn is
                          # a swing or a ladder. Run 192: the static
                          # calibration claims 77.8 deg/s at duty 50 and the
                          # rover actually delivered 26 - a third of it - so
                          # capping every burst at remaining/77.8 made every
                          # burst a third as long as it needed to be, and the
                          # turn ate all 8 tries converging. The cap was
                          # starving the turn it was meant to protect.
                          # So once the rate has been MEASURED at a duty, the
                          # cap uses the measurement plus this headroom, and
                          # the optimistic static number is demoted to what it
                          # always was: a bootstrap for the very first burst.
                          # Each burst then delivers ~80% of what remains and
                          # a turn lands in two or three.
RATE_TRUST_AFTER = 1      # bursts before the MEASURED factor is trusted over
                          # the static calibration.
                          # The first burst of every run is always capped by
                          # the optimistic static number, so it can never
                          # overshoot however stale the remembered factor is.
                          # From the second burst the cap uses what this run
                          # has actually measured. Waiting for two samples
                          # instead of one cost a whole extra burst on every
                          # turn for no safety - the second burst is already
                          # backed by a real measurement.


class StrongTurn:
    """One committed rotation per corner, closed on the LiDAR.

    THE OPERATOR'S REQUIREMENT IS "TWO MAJOR STRONG TURNS, NOT JERK OR PULSE
    TURNING". The old loop aimed at 60% of what remained each time, so it
    walked down a ladder - 0.6^n - through duty 50, 42, 36 and finally 30,
    which this chassis cannot reliably start on. The last pulse of every turn
    was the one least able to move the wheels.

    Now the aim is the WHOLE remaining angle at the strongest duty that suits
    it. A 47 deg turn is one 0.60s burst; a 79 deg turn is one 1.02s burst.

    AND IT STILL CANNOT OVERSHOOT. This is the load-bearing argument, and the
    aim and the cap must ship together:

        seconds = min(seconds, |remaining| / fastest_rate)

    where fastest_rate is the highest rate EITHER witness claims - the rate
    learned online, or the static calibration. The rover cannot turn faster
    than the fastest rate anyone believes in, so a full-angle aim lands on the
    target or short of it, never past. On a weak pack the learned rate is
    lower, the burst under-delivers, and a second strong burst finishes it:
    two committed movements, still never a ladder of pulses.
    """

    def __init__(self, chassis, pose, log=print):
        self.c = chassis
        self.pose = pose
        self.log = log
        # ONE GLOBAL SPEED FACTOR, NOT A RATE PER DUTY.
        # Measured over 14 bursts across runs 192 and the square-up, the
        # chassis delivered x0.22 to x0.47 of its static calibration, median
        # x0.30 - and the spread does not correlate with duty. The RATIOS
        # between duties (77.8 : 36 : 12) are a property of the chassis and
        # are right; the overall scale is a property of the battery and the
        # surface on the day. So learn ONE number, from every burst at any
        # duty, and let it inform all of them. Learning three independent
        # rates meant each step down the duty ladder threw away everything
        # the turn had just learned.
        self.store = L.load()
        self.speed = self.store["speed"]
        self.speed_samples = 0
        self.seen = {}          # duty -> measured deg/s of its recent bursts
        self.gscale, self.gcoast, self.gn = TURN_GYRO_SCALE0, 0.0, 0
        try:
            import json
            d = json.load(open(TURN_GYRO_FILE))
            self.gscale, self.gcoast, self.gn = float(d["scale"]), float(d["coast"]), int(d.get("n", 1))
        except Exception:                                    # noqa: BLE001
            d = {}
        # per DIRECTION (2026-11-20): the weak right-side motor (M3) makes left and right pivots read differently
        self.gscales = {"ccw": float(d.get("scale_ccw", self.gscale)), "cw": float(d.get("scale_cw", self.gscale))}
        self._dir = "ccw"

    def _use_dir(self, ccw):
        self._dir = "ccw" if ccw else "cw"
        self.gscale = self.gscales[self._dir]

    def _gyro_learn(self, measured, g_stop, g_end):
        """From one burst: the LiDAR-measured turn vs the gyro integral -> scale, and the gyro's run-on after the stop
        command (x scale) -> coast. Bounded, smoothed, saved."""
        import json
        # 2026-11-20: learn only from REAL turns - 4-7 deg corrections pushed 0.88 back up to 1.08 in one run
        if measured is None or abs(g_end) < 2.0 or abs(measured) < 10.0:
            return
        sc = abs(measured) / abs(g_end)
        # 2026-11-20: tonight the gyro OVER-reads (LiDAR + the absolute pose: 54 deg by gyro = 42 real, scale ~0.88). The
        # old 1.0 lower bound rejected every such measurement, kept 1.19, and every gyro stop came EARLY -> ladders.
        if not (0.5 <= sc <= 8.0):
            return
        co = max(0.0, min(15.0, (abs(g_end) - abs(g_stop)) * sc))
        self.gscale = self.gscales[self._dir]
        if self.gn == 0:
            self.gscale, self.gcoast = sc, co
        else:
            self.gscale += TURN_GYRO_GAIN * (sc - self.gscale)
            self.gcoast += TURN_GYRO_GAIN * (co - self.gcoast)
        self.gscales[self._dir] = self.gscale
        self.gn += 1
        try:
            json.dump({"scale": round(self.gscale, 3), "scale_ccw": round(self.gscales["ccw"], 3),
                       "scale_cw": round(self.gscales["cw"], 3), "coast": round(self.gcoast, 2), "n": self.gn},
                      open(TURN_GYRO_FILE, "w"))
        except OSError:
            pass

    def _save_speed(self):
        L.save({"speed": self.speed})       # only what this object learns

    def rate_dps(self, duty):
        mine = self.seen.get(duty)
        if mine:
            r = sorted(mine[-TURN_RATE_KEEP:])
            return r[len(r) // 2]
        return TURN_RATE_DPS.get(duty, 20.0) * self.speed

    def _duty_for(self, rem):
        """pick_duty, unless duty 42 is measured to be stalling."""
        duty = self.pick_duty(abs(rem))
        if (duty == 42 and abs(rem) > TURN_WEAK_ABOVE_DEG and self.seen.get(42) and self.seen.get(50)
                and self.rate_dps(42) < TURN_WEAK_RATIO * self.rate_dps(50)):
            self.log("    duty 42 is stalling here (%.1f deg/s vs %.1f at duty 50) - duty 50"
                     % (self.rate_dps(42), self.rate_dps(50)))
            duty = 50
        return duty

    @staticmethod
    def pick_duty(deg):
        """Two tiers, not four.

        The old ladder dropped to duty 36 below 8 degrees. At the speed
        factor this pack actually delivers (~0.30) that is 3.6 deg/s, so a
        5 degree residual took 1.4s and three tries. Worse, EVERY drop down
        the ladder used to reset the rate learning, which is most of why a
        26 degree turn took eight bursts.
        """
        return 50 if deg >= 15.0 else 42   # 53 was REFUSED by the bridge (FPMS_BRIDGE_MAX_DUTY=50): M2 18:07 never moved

    def to_bearing(self, target_bearing_deg, label="", tol=TURN_TOL_DEG, allow_arc=True):
        """Turn to an arena bearing. Returns (ok, achieved_bearing, why)."""
        want = G.diff_deg(target_bearing_deg, self.pose.heading)
        self.log("  %s: heading %+.1f -> %+.1f  (turn %+.1f deg)"
                 % (label or "turn", self.pose.heading, target_bearing_deg,
                    want))
        if abs(want) < tol:
            self.log("    already within %.1f deg, not turning" % tol)
            return True, self.pose.heading, "already there"
        return self.by(want, label=label, tol=tol, allow_arc=allow_arc)

    def by(self, degrees, label="", tol=TURN_TOL_DEG, force=False, allow_arc=True):
        """Turn by a relative angle. Returns (ok, achieved_bearing, why).
        force=True: the clearance guard only SHORTENS the bursts, never stops the turn (operator
        2026-11-12: at M2 "I rather it spray and end up proper than refuse to hit obstacle")."""
        self._arcs = 0      # 2026-11-21 audit: the arc-fallback budget is PER TURN (it was per run: 3, then every turn aborted)
        turned = 0.0
        dead = 0
        k = 0
        budget = TURN_MAX_BURSTS
        crossings = 0
        prev_rem = None
        last_s = TURN_MAX_BURST_S
        for k in range(TURN_MAX_BURSTS_CLOSE):
            rem = G.norm_deg(degrees - turned)
            if abs(rem) < tol:
                return True, self.pose.heading, "%d burst(s)" % k
            if prev_rem is not None and (rem > 0) != (prev_rem > 0):
                crossings += 1
            # 2026-11-20: the smallest burst swings 4-7 deg here, so inside TURN_ACCEPT_DEG after CROSSING the target
            # once there is nothing better to do - it hunted 5 bursts (+-4..7) around a 1.5 deg tolerance before.
            if crossings >= 1 and abs(rem) <= TURN_ACCEPT_DEG:
                self.c.stop()
                self.log("    ACCEPTED %+.1f deg off: crossed the target %d times - each burst moves more "
                         "than the %.1f deg tolerance here" % (rem, crossings, tol))
                return True, self.pose.heading, "%d burst(s), %+.1f off (burst resolution)" % (k, rem)
            if k >= budget:
                if prev_rem is not None and abs(prev_rem) - abs(rem) >= TURN_PROGRESS_DEG:
                    budget = min(TURN_MAX_BURSTS_CLOSE, budget + 1)
                    self.log("    burst %d is past the budget but the turn is still closing - one more" % (k + 1))
                else:
                    break
            prev_rem = rem

            near = self._nearest_return()
            gap = None if near is None else near[2]
            may, shorten, why = S.turn_is_safe(gap, rem, nearest=near)
            if not may and force:
                self.log("    %s - TURNING ANYWAY in short bursts (aim at the target beats the obstacle)" % why)
                may, shorten = True, True
            # 2026-11-22: allow_arc=False for the square-up AT HOME - the arc drove 201 mm out of HOME for -4.7 deg
            if not may and allow_arc and TURN_ARC_FALLBACK and near is not None and abs(near[0]) > 90.0 \
                    and getattr(self, "_arcs", 0) < TURN_ARC_MAX:
                fg = self._front_gap()
                if fg is None or fg >= TURN_ARC_FRONT_MIN_MM:
                    self._arcs = getattr(self, "_arcs", 0) + 1
                    self.log("    %s - it is BEHIND me and the front is clear (%s): the rest as a forward ARC"
                             % (why, "nothing ahead" if fg is None else "%.0fmm ahead" % fg))
                    got = self._arc(rem)
                    if got is not None and abs(got) >= 0.5:
                        turned += got
                        self.pose.apply_turn(got)
                        self.log("      arc delivered %+.1f, total %+.1f of %+.1f" % (got, turned, degrees))
                        continue
                    self.log("      the arc did not turn the rover")
            if not may:
                self.c.stop()
                self.log("    ABORT: %s" % why)
                return False, self.pose.heading, why
            if shorten:
                # a burst the guard shortens is not a burst the budget was
                # sized for, so it buys one back
                budget = min(TURN_MAX_BURSTS_CLOSE, budget + 1)
                self.log("    %s" % why)

            imu = TURN_GYRO_STOP and TURN_IMU_CLOSE and self.gn > 0 and not dead
            duty = 50 if imu else self._duty_for(rem)
            seconds = self._burst_seconds(rem, duty, dead, shorten and not imu)
            self.log("    burst %d: %+.1f deg to go -> duty %d for %.2fs%s"
                     % (k + 1, rem, duty, seconds, " (IMU-stopped, gap watched live)" if imu and shorten else ""))

            last_s = seconds
            got = self._burst(duty, seconds, ccw=(rem > 0.0),
                              target=None if (dead or (shorten and not imu)) else abs(rem),
                              guard=bool(imu), gap0=gap)
            if got is None:
                self.log("      no measurement - the LiDAR could not see the "
                         "rotation")
                dead += 1
                if dead >= 2:
                    self.c.stop()
                    return (False, self.pose.heading,
                            "two bursts running with no measurement")
                continue

            if abs(got) < 0.5:
                dead += 1
                self.log("      delivered %+.1f deg - the wheels did not "
                         "move. NOT friction until /estop is ruled out." % got)
            else:
                dead = 0
                before = self.speed
                self._learn(duty, seconds, got)
                self.seen.setdefault(duty, []).append(abs(got) / max(1e-3, seconds))
                if abs(self.speed - before) > 0.02:
                    self.log("      chassis is turning at x%.2f of "
                             "calibration (was x%.2f)" % (self.speed, before))

            turned += got
            self.pose.apply_turn(got)
            self.log("      delivered %+.1f, total %+.1f of %+.1f"
                     % (got, turned, degrees))

        self.c.stop()
        # CHECK BEFORE DECLARING FAILURE. The tolerance test sits at the TOP
        # of the loop, so a final burst that LANDS the turn is followed by no
        # iteration to notice. Run 192 turned +26.1 on +25.7 asked - inside
        # tolerance, 0.4 deg out - and reported "out of burst budget". The
        # turn had succeeded; only the bookkeeping failed.
        rem = G.norm_deg(degrees - turned)
        if abs(rem) < tol:
            return True, self.pose.heading, "%d burst(s), landed on the last" % (k + 1)
        if abs(rem) <= TURN_ACCEPT_DEG and dead == 0:
            self.log("    ACCEPTED %+.1f deg short after %d bursts (inside %.1f) - the turn was still "
                     "converging, not stuck" % (rem, k + 1, TURN_ACCEPT_DEG))
            return True, self.pose.heading, "%d burst(s), %+.1f short (accepted)" % (k + 1, rem)
        return (False, self.pose.heading,
                "out of burst budget after %d, still %+.1f deg short"
                % (k + 1, rem))

    # -- internals ----------------------------------------------------------
    def _front_gap(self):
        """Smallest BODY gap (mm) to anything within +-40 deg of the nose, or None."""
        s = self.c.scan()
        if s is None:
            return None
        best = None
        for i, r in enumerate(s.ranges):
            if not (r == r) or r <= 0.05 or r >= s.range_max:
                continue
            b = math.degrees(s.angle_min + i * s.angle_increment)
            b = (b + 180.0) % 360.0 - 180.0
            if abs(b) > 40.0:
                continue
            g = r * 1000.0 - G.body_extent_mm(b)
            if g < 0.0:
                continue      # INSIDE the body outline = the rover itself (the lowered arm / tube) - 2026-11-20 19:07
            if best is None or g < best:
                best = g
        return best

    def arc_board(self, rem, radius_mm):
        """ONE smooth forward turn of `rem` deg on the BOARD's speed control (v = ARC_V_MPS, w = v / radius), stopped on the
        gyro (per-direction scale) with a small lead, the front gap watched live. Returns the measured degrees."""
        import math as _m
        ccw = rem > 0.0
        self._use_dir(ccw)
        s0 = self.c.fresh_scan(timeout=2.0)
        w = (1.0 if ccw else -1.0) * ARC_V_MPS / max(0.08, radius_mm / 1000.0)
        target = abs(rem)
        max_s = 2.5 * _m.radians(target) / max(0.05, abs(w)) + 1.0
        self.c.reset_gyro()
        try:
            self.c.reset_travel()
        except Exception:                                    # noqa: BLE001
            pass
        why, t0 = "time", time.time()
        while time.time() - t0 < max_s:
            self.c.arc(ARC_V_MPS, w)
            self.c.pump(0.05)
            if abs(self.c.gyro_integral_deg()) * self.gscale >= max(0.5, target - TURN_SPIN_LEAD_DEG):
                why = "gyro"
                break
            fg = self._front_gap()
            if fg is not None and fg < ARC_FRONT_STOP_MM:
                why = "front gap %.0fmm" % fg
                break
        self.c.stop()
        self.c.pump(TURN_SETTLE_S)
        g_end = self.c.gyro_integral_deg()
        try:
            s_mm = abs(float(self.c.travelled_mm()))
        except Exception:                                    # noqa: BLE001
            s_mm = 0.0
        deg = None
        s1 = self.c.fresh_scan(timeout=2.0)
        if s0 is not None and s1 is not None:
            deg, mwhy = self.pose.heading_est.measure(
                list(s0.ranges), list(s1.ranges), s1.angle_increment, s1.range_max,
                gyro_integral_deg=self._prior_for(g_end, ccw), max_deg=max(30.0, target + 15.0))
        if deg is None and abs(g_end) >= 0.5:
            deg = (1.0 if ccw else -1.0) * abs(g_end) * self.gscale
        self.log("      board arc v %.2f w %+.2f: %.2fs (%s), gyro x%.2f said %.1f, %.0f mm of wheel travel -> %s"
                 % (ARC_V_MPS, w, time.time() - t0, why, self.gscale, abs(g_end) * self.gscale, s_mm,
                    "none" if deg is None else "%+.1f deg" % deg))
        return deg

    def _arc(self, rem, radius_mm=None):
        """Turn `rem` degrees as a FORWARD arc (inner side slow, outer fast), stopped on the gyro (learned scale and
        coast), the gap ahead watched live. Returns the measured degrees (LiDAR, else the gyro signed by the steer)
        and moves the pose along the chord."""
        ccw = rem > 0.0
        self._use_dir(ccw)
        s0 = self.c.fresh_scan(timeout=2.0)
        inner = TURN_ARC_INNER
        if radius_mm:          # 2026-11-21: the planned corner radius -> inner / outer = (R - b) / (R + b), b = half the track
            inner = int(round(TURN_ARC_OUTER * max(0.0, radius_mm - G.BODY_HALF_MM) / (radius_mm + G.BODY_HALF_MM)))
        left, right = (inner, TURN_ARC_OUTER) if ccw else (TURN_ARC_OUTER, inner)
        self.c.reset_gyro()
        try:
            self.c.reset_travel()
        except Exception:                                    # noqa: BLE001
            pass
        stop_at = max(0.5, abs(rem) - self.gcoast)
        why = "time"
        t0 = time.time()
        while time.time() - t0 < TURN_ARC_MAX_S:
            self.c.duty(left, right)
            self.c.pump(0.05)
            if abs(self.c.gyro_integral_deg()) * self.gscale >= stop_at:
                why = "gyro"
                break
            fg = self._front_gap()
            if fg is not None and fg < TURN_ARC_FRONT_STOP_MM:
                why = "front gap %.0fmm" % fg
                break
        self.c.stop()
        self.c.pump(TURN_SETTLE_S)
        g_end = self.c.gyro_integral_deg()
        try:
            s_mm = abs(float(self.c.travelled_mm()))
        except Exception:                                    # noqa: BLE001
            s_mm = 0.0
        deg = None
        s1 = self.c.fresh_scan(timeout=2.0)
        if s0 is not None and s1 is not None:
            deg, mwhy = self.pose.heading_est.measure(
                list(s0.ranges), list(s1.ranges), s1.angle_increment, s1.range_max,
                gyro_integral_deg=self._prior_for(g_end, ccw), max_deg=max(30.0, abs(rem) + 15.0))
            if deg is None:
                self.log("      %s" % mwhy)
        if deg is None and abs(g_end) >= 0.5:
            deg = (1.0 if ccw else -1.0) * abs(g_end) * self.gscale
        self.log("      arc %d/%d: %.2fs (%s), gyro x%.2f said %.1f, %.0fmm of wheel travel -> %s"
                 % (left, right, time.time() - t0, why, self.gscale, abs(g_end) * self.gscale, s_mm,
                    "none" if deg is None else "%+.1f deg" % deg))
        if deg is not None and s_mm > 5.0:
            half = deg / 2.0                      # the chord runs along the mid-arc heading
            self.pose.apply_turn(half)
            self.pose.apply_move(s_mm)
            self.pose.apply_turn(-half)           # by() applies the whole turn afterwards
        return deg

    def _burst_seconds(self, rem, duty, dead, close):
        learned = self.rate_dps(duty)
        static = TURN_RATE_DPS.get(duty, learned)
        aim = abs(rem)                       # THE WHOLE ANGLE
        seconds = aim / max(1.0, learned)
        seconds = max(TURN_MIN_BURST_S, min(TURN_MAX_BURST_S, seconds))

        if dead:
            # LENGTHEN it, do not merely leave it alone: aim/rate had already
            # collapsed run-173's recovery burst to 0.14s before the cap was
            # ever consulted.
            seconds = max(seconds, TURN_STICTION_BURST_S)
        else:
            # The cap that keeps a full-angle aim from overshooting.
            # Bounded by what the rover has been MEASURED to do plus
            # RATE_HEADROOM, once there is evidence; by the static
            # calibration before that. See RATE_HEADROOM for why the old
            # max(learned, static) starved every turn on this pack.
            if self.speed_samples >= RATE_TRUST_AFTER:
                fastest = learned * RATE_HEADROOM
            else:
                fastest = max(learned, static)
            if fastest > 0.0:
                seconds = max(TURN_MIN_BURST_S, min(seconds, aim / fastest))

        if close:
            seconds = min(seconds, TURN_CLOSE_BURST_S)
        return seconds

    def _prior_for(self, g_raw, ccw):
        """The gyro integral handed to the LiDAR match, SIGNED BY THE DIRECTION THE WHEELS WERE DRIVEN. 2026-11-21: a fresh
        process starts with the estimator's gyro scale uncalibrated (+1) while the raw gyro is CW-positive on this board,
        so the match searched on the WRONG side, found a -31.6 alias for a +32 turn, and the test turn went 104 deg."""
        if g_raw is None:
            return None
        sc = getattr(self.pose.heading_est, "gyro_scale", 1.0) or 1.0
        return (1.0 if ccw else -1.0) * abs(g_raw) / sc

    def _burst(self, duty, seconds, ccw, target=None, guard=False, gap0=None):
        """Turn, stop, then MEASURE STANDING STILL. Degrees, CCW positive.
        target (deg): stop ON THE GYRO when the learned-scale integral reaches target - coast (TURN_GYRO_STOP)."""
        s0 = self.c.fresh_scan(timeout=2.0)
        if s0 is None:
            return None
        before = list(s0.ranges)
        inc = s0.angle_increment
        sign = 1.0 if ccw else -1.0

        # Both left wheels one way, both right the other, ALL FOUR moving.
        # Never let a side reach zero: the chassis then pivots about that
        # wheel rather than about its centre, which is a much larger
        # translation than the arc it is supposed to make.
        self.c.reset_gyro()
        t0 = time.time()
        self._use_dir(ccw)
        use_gyro = TURN_GYRO_STOP and target is not None and self.gn > 0
        # ONE continuous turn to the target: the gyro (learned scale/coast) stops it; the time cap is only a ceiling sized
        # from the SLOWEST plausible rate. It was sized from the learned (optimistic) rate, so bursts timed out at 0.5 s.
        max_s = min(TURN_GYRO_MAX_S, max(abs(target) / TURN_GYRO_MIN_DPS, 0.4)) if use_gyro else seconds
        stop_at = max(0.5, target - self.gcoast) if use_gyro else None
        why_stop = "time"
        use_spin = bool(TURN_SPIN and use_gyro and abs(target) >= TURN_SPIN_MIN_DEG and hasattr(self.c, "spin"))
        g_prev, t_prev, rate = 0.0, t0, 0.0
        while time.time() - t0 < max_s:
            if use_spin:
                self.c.spin(int(sign * TURN_SPIN_SPEED))
            else:
                self.c.duty(int(-sign * duty), int(sign * duty))
            self.c.pump(0.05)
            if use_spin:
                g_now, t_now = abs(self.c.gyro_integral_deg()) * self.gscale, time.time()
                if t_now - t_prev >= 0.1:
                    rate, g_prev, t_prev = (g_now - g_prev) / (t_now - t_prev), g_now, t_now
                if g_now >= max(0.5, target - max(self.gcoast, TURN_SPIN_LEAD_DEG + max(0.0, rate) * TURN_SPIN_COAST_S)):
                    why_stop = "gyro (board spin %d, %.0f deg/s)" % (TURN_SPIN_SPEED, rate)
                    break
            if use_gyro and time.time() - t0 > 0.3 and getattr(getattr(self.c, "n", None), "imu_t", 0.0) is None:
                # AUDIT 11-18: NO GYRO since the reset -> the integral never reaches stop_at and the burst would run
                # the whole 1.8x slack past the timed cap that guarantees no overshoot. Back to the timed limit.
                use_gyro, max_s, why_stop = False, seconds, "time (no gyro)"
                self.log("      no gyro data - this burst falls back to its timed %.2fs" % seconds)
                continue
            if use_gyro and abs(self.c.gyro_integral_deg()) * self.gscale >= stop_at:
                why_stop = "gyro"
                break
            if guard:
                near = self._nearest_return()
                if near is not None and near[2] < TURN_LIVE_FLOOR_MM and (gap0 is None or near[2] < gap0 - 3.0):
                    why_stop = "body gap %.0fmm at %+.0f deg (live)" % (near[2], near[0])
                    break
        burst_s = time.time() - t0
        g_stop = self.c.gyro_integral_deg()
        self.c.stop()
        self.c.pump(TURN_SETTLE_S)
        g_end = self.c.gyro_integral_deg()
        if use_gyro:
            self.log("      gyro stop: %.2fs (%s), gyro x%.2f said %.1f at the stop, %.1f settled (coast %.1f)"
                     % (burst_s, why_stop, self.gscale, abs(g_stop) * self.gscale,
                        abs(g_end) * self.gscale, self.gcoast))

        s1 = self.c.fresh_scan(timeout=2.0)
        if s1 is None:
            return None
        deg, why = self.pose.heading_est.measure(
            before, list(s1.ranges), inc, s1.range_max,
            gyro_integral_deg=self._prior_for(self.c.gyro_integral_deg(), ccw),
            max_deg=max(30.0, burst_s * 90.0))   # AUDIT 11-18: the burst's REAL length (a gyro burst may outrun `seconds`)
        if deg is None:
            self.log("      %s" % why)
        self._gyro_learn(deg, g_stop, g_end)
        # 2026-11-20 WRO booth M2 TURN 2 (operator: "it over turned"): burst 1 turned ~55 deg (gyro), the scan match
        # aliased (+320 vs -48.7) and returned None, so the loop counted 0 and turned the full -58.5 AGAIN (~110 total).
        # The turn DID happen: when the LiDAR misses it, count the gyro (learned scale) instead of nothing.
        if deg is None and self.gn > 0 and abs(g_end) >= 2.0:
            # the raw gyro is CW-positive on this board (11-20 21:40 the first version added +43.8 for a RIGHT
            # turn and the rover spun ~190 deg) - the direction is the one the wheels were driven
            deg = (1.0 if ccw else -1.0) * abs(g_end) * self.gscale
            self.log("      the LiDAR missed this rotation - counting the gyro: %+.1f deg (x%.2f)" % (deg, self.gscale))
        return deg

    def _learn(self, duty, seconds, got):
        """One factor, from any burst at any duty."""
        if seconds <= 0.0:
            return
        static = TURN_RATE_DPS.get(duty)
        if not static:
            return
        # A weak battery genuinely turns at a quarter of its calibration, so
        # the band has to be wide; but a single corrupted match must not be
        # believed either.
        s = (abs(got) / seconds) / static
        if not (SPEED_MIN <= s <= SPEED_MAX):
            return
        if self.speed_samples == 0:
            self.speed = s          # take the first whole; see the gyro sign
        else:
            self.speed = (1.0 - SPEED_GAIN) * self.speed + SPEED_GAIN * s
        self.speed_samples += 1
        self._save_speed()

    def _nearest_return(self):
        s = self.c.scan()
        if s is None:
            return None
        return S.nearest_return(s.ranges, s.angle_min,
                                s.angle_increment, s.range_max)


# ---------------------------------------------------------------------------
# DRIVING STRAIGHT
# ---------------------------------------------------------------------------
DRIVE_DUTY = 26
DRIVE_HZ = 20.0
# 2026-11-21 audit: the hold compared pose.heading to itself (it is not updated during a leg) -> always 0, every straight
# leg ran OPEN LOOP (5.9 deg drift into M2). It now steers on the GYRO (raw integral, CW-positive on this board).
DRIVE_GYRO_HOLD = os.environ.get("FPMS_DRIVE_GYRO_HOLD", "1") == "1"
DRIVE_HEADING_KP = float(os.environ.get("FPMS_DRIVE_KP", "4.0"))   # duty counts per degree (was 10, never active)
DRIVE_CORR_MAX = 6.0
DRIVE_LEAD_MM = 50.0      # STARTING guess for the coast after the duty
                          # stops - the real one is learned on the first leg
                          # and remembered between runs (see learned.py).
                          # This was a hardcoded 150 and the measured coast
                          # is 53mm, so run 193's MOVE 1 asked 518mm, cut at
                          # 368, and stopped at 421 - 97mm SHORT. That left
                          # the rover beside the obstacle instead of past it
                          # and TURN 2 aborted at 57mm of body clearance.
                          # Cutting too early is not the safe direction: it
                          # ends the leg somewhere the route never planned
                          # for.
DRIVE_LEAD_MAX_MM = 300.0
XCHECK_MIN_MM = 150.0     # a leg shorter than this teaches nothing useful
XCHECK_MAX_RANGE_MM = 3000.0
XCHECK_AGREE = 0.15       # the LiDAR's answer must be within this fraction
                          # of the wheels' before it is believed to be the
                          # SAME OBJECT SEEN TWICE.
                          # This was 0.40, which is not a gate, it is a
                          # doorway. Run 197's reverse read "LiDAR 514,
                          # wheels 391" - 31% apart, comfortably inside 40% -
                          # and learned a reverse scale of x1.157 from it,
                          # while the forward check that same run agreed to
                          # 2% (388 vs 380). Two readings 31% apart are two
                          # different objects, and the scale it taught made
                          # every later reverse 14% short.
                          # A correction is only worth taking from a witness
                          # that already agrees with you.
DRIVE_STALL_S = 3.0
# 2026-12-03 operator ("nothing was holding it back / it should never refuse to move because of STALLING"): the refill's
# approach crawled 29 mm in 6 s at the fixed duty 26 (battery 11.4 V) and was given up as "stalled at 37mm". Like Rover 1
# ("a stuck wheel gets more duty smoothly"), a leg that is CRAWLING (slower than DRIVE_SLOW_MMPS; normal at duty 26 is
# 60-120 mm/s) now gets MORE DUTY, smoothly, and eases back once it is moving properly. A stall is only called when it
# does not move even at the top duty (a real block) - and the last DRIVE_NO_BOOST_LAST_MM of a leg never boosts:
# pressing on the bowl's stand there = arrived (water_refill STALL_AT_WATER_MM).
DRIVE_BOOST_AFTER_S = 0.6     # the leg's own acceleration first
DRIVE_SPEED_WIN_S = 0.5       # speed measured over this window of wheel travel
DRIVE_SLOW_MMPS = 35.0        # slower than this = crawling -> add duty
DRIVE_FAST_MMPS = 70.0        # faster than this = moving properly -> ease the extra duty off
DRIVE_BOOST_RATE = 10.0       # duty counts per second while crawling
DRIVE_BOOST_MAX = 20.0        # on top of DRIVE_DUTY: 26 -> 46 at most (the turns run at 50)
DRIVE_BOOST_EASE = 5.0        # duty counts per second back off while moving properly
DRIVE_NO_BOOST_LAST_MM = 60.0


def patient_go(drive, distance_mm, reverse=False, label="", stop_when=None, no_wait=False, floor_half_mm=None, no_obstacle_guard=False):
    """2026-10-30 operator: "as many people in the room". A leg stopped by something ahead waits and
    carries on (up to 3 x 3 s: people move, a box does not, and then it stops as before); wheels that
    did not turn at all get one more try after the bridge has reconnected the board."""
    total, waits, stalled_once = 0.0, 0, False
    while True:
        ok, moved, why = drive._go_once(distance_mm - total, reverse, label, stop_when, floor_half_mm=floor_half_mm, no_obstacle_guard=no_obstacle_guard)
        total += moved
        if ok or distance_mm - total < 40.0:
            return (True if not ok else ok), total, (why if ok else "completed (%s at the end)" % why)
        w = str(why)
        # no_wait: the final leg INTO the target - the thing ahead is the target itself (2026-11-20: 3 x 3 s wasted)
        if w.startswith("obstacle") and waits < 3 and not no_wait:
            waits += 1
            drive.log("    %s - waiting 3 s for it to move (%d/3), %.0f mm to go" % (w, waits, distance_mm - total))
            drive.c.stop(); drive.c.pump(3.0)
            continue
        if w.startswith("stalled") and moved < 20.0 and not stalled_once:
            stalled_once = True
            drive.log("    wheels did not turn (%s) - motor link glitch? waiting 5 s for the bridge to "
                      "reconnect the board, then trying once more" % w)
            drive.c.stop(); drive.c.pump(5.0)
            continue
        return ok, total, why


class StraightDrive:
    """One straight leg, corridor-monitored, distance closed on the wheels
    and cross-checked against the LiDAR.

    The leg is CUT EARLY by a learned coast distance, because the body keeps
    moving after the duty stops. Forward and reverse do not coast the same, so
    they keep separate leads AND separate odometry scales - applying a
    forward-measured number to a reverse is open loop and overshot by ~300mm.
    """

    def __init__(self, chassis, pose, log=print):
        self.c = chassis
        self.pose = pose
        self.log = log
        self.store = L.load()
        self.fwd_lead = self.store["fwd_lead"]
        self.rev_lead = self.store["rev_lead"]
        self.pose.fwd.scale = self.store["fwd_scale"]
        self.pose.rev.scale = self.store["rev_scale"]

    def _save(self):
        L.save({"fwd_lead": self.fwd_lead, "rev_lead": self.rev_lead,
                "fwd_scale": self.pose.fwd.scale,
                "rev_scale": self.pose.rev.scale})

    def _range_along(self, bearing_deg):
        """Distance to whatever is furthest-but-visible along the travel
        axis, or None. The LiDAR half of the odometry cross-check."""
        s = self.c.scan()
        if s is None:
            return None
        return S.corridor_clear_mm(s.ranges, s.angle_min, s.angle_increment,
                                   s.range_max, bearing_deg,
                                   S.CORRIDOR_HALF_MM, XCHECK_MAX_RANGE_MM)

    def go(self, distance_mm, reverse=False, label="", stop_when=None, no_wait=False, floor_half_mm=None, no_obstacle_guard=False):
        return patient_go(self, distance_mm, reverse, label, stop_when, no_wait=no_wait, floor_half_mm=floor_half_mm, no_obstacle_guard=no_obstacle_guard)

    def _go_once(self, distance_mm, reverse=False, label="", stop_when=None, floor_half_mm=None, no_obstacle_guard=False):
        """Returns (ok, moved_mm, why).

        `stop_when(moved_mm)` ends the leg SUCCESSFULLY the moment it returns
        true. It is checked every loop, so the resolution is a control cycle
        (~50mm at drive speed), and the coast still applies afterwards - a
        condition that must be met exactly is not what this is for.
        """
        scale = self.pose.rev if reverse else self.pose.fwd
        lead = self.rev_lead if reverse else self.fwd_lead
        commanded = scale.correct(distance_mm)
        cut = max(40.0, commanded - lead)
        bearing = 180.0 if reverse else 0.0

        self.log("  %s %s %.0fmm (wheel %.0f, cut at %.0f, scale x%.3f)"
                 % (label or ("reverse" if reverse else "drive"),
                    "back" if reverse else "forward",
                    distance_mm, commanded, cut, scale.scale))

        floor = S.FloorGuard()
        self.c.reset_travel()
        self.c.pump(0.3)
        self.c.reset_gyro()                       # 2026-11-21: the heading hold measures from here
        r0 = self._range_along(bearing)
        yaw0 = self.pose.heading
        start_xy = self.pose.xy
        t0 = time.time()
        last_mm, last_t = 0.0, t0
        ok, why = True, "completed"
        boost, boost_peak, t_rise, t_b, boost_said, hist = 0.0, 0.0, 0.0, t0, False, []   # 2026-12-03 no-stall boost

        while True:
            moved = self.c.travelled_mm()
            s = self.c.scan()
            if s is None:                 # 2026-11-21 audit: a silent LiDAR skipped the front + floor guards
                ok, why = False, "LiDAR silent (no fresh scan) - stopping"
                break

            if s is not None and not no_obstacle_guard:
                stamp = (s.header.stamp.sec, s.header.stamp.nanosec)
                near = S.corridor_clear_mm(
                    s.ranges, s.angle_min, s.angle_increment, s.range_max,
                    bearing, floor_half_mm or S.FLOOR_HALF_MM, 700.0)   # 2026-11-22: narrower for a retraced line
                if floor.update(stamp, near):
                    ok, why = False, floor.why()
                    break
                front = S.corridor_clear_mm(
                    s.ranges, s.angle_min, s.angle_increment, s.range_max,
                    bearing, S.CORRIDOR_HALF_MM, 1200.0)
                stop_mm = S.REAR_STOP_MM if reverse else S.FRONT_STOP_MM
                if front is not None and front <= stop_mm:
                    ok, why = False, ("obstacle at %.0fmm (%s stop is %.0f)"
                                      % (front, "reverse" if reverse
                                         else "forward", stop_mm))
                    break

            if stop_when is not None and stop_when(moved):
                ok, why = True, "stop condition met at %.0fmm" % moved
                break
            if moved >= cut:
                break
            if not self.c.ticks_ok():
                ok, why = False, "wheel ticks stale"
                break
            now = time.time()
            dt_b, t_b = now - t_b, now
            hist.append((now, moved))
            while len(hist) > 2 and now - hist[1][0] >= DRIVE_SPEED_WIN_S:
                hist.pop(0)
            v = (moved - hist[0][1]) / (now - hist[0][0]) if now - hist[0][0] >= 0.8 * DRIVE_SPEED_WIN_S else None
            if moved - last_mm > 8.0:
                last_mm, last_t = moved, now
            if (v is not None and v < DRIVE_SLOW_MMPS and now - t0 > DRIVE_BOOST_AFTER_S
                    and boost < DRIVE_BOOST_MAX and cut - moved > DRIVE_NO_BOOST_LAST_MM):
                if not boost_said:
                    boost_said = True
                    self.log("    crawling (%.0f mm/s, %.0f mm in) at duty %d - adding duty smoothly, up to %d "
                             "(it never gives up for a stall)" % (v, moved, DRIVE_DUTY + boost,
                                                                  DRIVE_DUTY + DRIVE_BOOST_MAX))
                boost = min(DRIVE_BOOST_MAX, boost + DRIVE_BOOST_RATE * dt_b)
                boost_peak, t_rise = max(boost_peak, boost), now
            elif v is not None and v > DRIVE_FAST_MMPS and boost > 0.0:
                boost = max(0.0, boost - DRIVE_BOOST_EASE * dt_b)
            if now - max(last_t, t_rise) > DRIVE_STALL_S:
                ok, why = False, "stalled at %.0fmm" % moved + (
                    " (not moving even at duty %d)" % (DRIVE_DUTY + boost) if boost_peak > 0.0 else "")
                break
            if now - t0 > distance_mm / 60.0 + 10.0:
                ok, why = False, "timeout at %.0fmm" % moved
                break

            # drifted RIGHT = raw gyro positive (CW) = e > 0 = right wheels faster = back LEFT (same formula reversing)
            e = (self.c.gyro_integral_deg() or 0.0) if DRIVE_GYRO_HOLD else G.diff_deg(yaw0, self.pose.heading)
            corr = max(-DRIVE_CORR_MAX,
                       min(DRIVE_CORR_MAX, e * DRIVE_HEADING_KP))
            d = -(DRIVE_DUTY + boost) if reverse else (DRIVE_DUTY + boost)
            self.c.duty(int(d - corr), int(d + corr))
            self.c.pump(1.0 / DRIVE_HZ)

        self.c.stop()
        self.c.pump(0.35)
        wheel_mm = self.c.travelled_mm()

        if boost_peak > 0.0:
            self.log("    extra duty: up to +%.0f (duty %d) to keep it moving, +%.0f at the end"
                     % (boost_peak, DRIVE_DUTY + boost_peak, boost))
        if ok:
            over = wheel_mm - cut
            if 0.0 <= over <= DRIVE_LEAD_MAX_MM and boost <= 0.0:   # 12-03: a boosted stop coasts further - not learned
                new = 0.5 * lead + 0.5 * over
                if reverse:
                    self.rev_lead = new
                else:
                    self.fwd_lead = new
                self.log("    coast was %.0fmm (lead now %.0f)" % (over, new))

        # THE ODOMETRY CROSS-CHECK. The wheels say how far they turned; the
        # LiDAR says how far the world moved. Ranging on one hard cluster
        # along the travel axis is the thing this scanner is genuinely good
        # at, and it is the only witness that can catch a wheel scale that
        # has drifted with the surface or the battery.
        #
        # Gated hard. The two readings must be the SAME object seen twice,
        # so the LiDAR's answer has to land within XCHECK_AGREE of the
        # wheels' before it is believed - otherwise the corridor found a
        # different thing and the "correction" would be nonsense. Forward
        # and reverse learn SEPARATELY and must never be merged.
        r1 = self._range_along(bearing)
        if (r0 is not None and r1 is not None and wheel_mm >= XCHECK_MIN_MM):
            lidar_mm = r0 - r1
            if abs(lidar_mm - wheel_mm) <= XCHECK_AGREE * wheel_mm:
                if scale.learn(wheel_mm, lidar_mm):
                    self.log("    LiDAR says %.0fmm, wheels said %.0f - "
                             "scale now x%.3f"
                             % (lidar_mm, wheel_mm, scale.scale))
            else:
                self.log("    LiDAR x-check discarded: it saw %.0fmm where "
                         "the wheels said %.0f - not the same object"
                         % (lidar_mm, wheel_mm))
        self._save()

        real_mm = wheel_mm * scale.scale
        self.pose.apply_move(-real_mm if reverse else real_mm)
        self.log("    moved %.0fmm (wheel %.0f x%.3f), %s"
                 % (real_mm, wheel_mm, scale.scale, why))
        return ok, real_mm, why
