#!/usr/bin/env python3
"""
FPMS NAV3 - continuous closed-loop motion. "Run UNTIL, not run FOR."

THE IDEA (operator's, and it is the right one)
---------------------------------------------
Every previous attempt commanded a DISTANCE and then tried to execute it:
  phase6 _fwd(mm)  - drive until the ENCODERS say mm have passed
  NAV2 pulse+fix   - drive a fixed pulse, stop, measure, repeat
Both are open loop within the move. The encoders under-read, the chassis
veers, and a skid-steer turn drags the body sideways - so "go 300mm" and
"turn 90 degrees" are requests the hardware cannot honour precisely, and the
error is only discovered afterwards.

NAV3 never commands a distance. It starts the motors, watches the LiDAR
measure the rover's actual position ten times a second, and stops when the
rover IS there. Nothing is integrated, nothing is predicted, nothing is
replayed. The motion model is not used to decide when to stop, so it cannot
be wrong in a way that matters.

WHY THIS ALSO FIXES TURNING
---------------------------
The chassis does not turn in place - it arcs about a point roughly 143mm to
one side, which dragged the rover 105mm sideways while squaring up and made a
turn-then-drive controller orbit its goal. Measuring continuously makes that
irrelevant: turn_until() stops the instant the MEASURED heading arrives, and
whatever sideways drag happened is simply the position drive_until() then
corrects. The arc stops being an error to model and becomes an effect to
observe.

WHY SLOW IS REQUIRED, NOT OPTIONAL
----------------------------------
A LiDAR frame is one mechanical revolution, ~10Hz. Move fast and the frame is
smeared across two poses and the fix is corrupted, which is why phase6 has to
stop and settle (TURN_V5_SETTLE_S) before it can trust a scan at all. At a
crawl the smear vanishes: at 21mm/s one revolution covers ~2mm, well under the
3mm frame-to-frame noise floor already measured on this sensor. So the crawl
is what buys continuous measurement.

golden.py:5046 records duty 24 -> ~205mm/s and duty 22 -> ~21mm/s, and treats
the latter as a failure ("crawled and timed out"). For this design that crawl
is the operating point. The real curve is re-measured by crawl_sweep() rather
than trusted, because it was recorded for a different purpose.
"""

import math
import time

import numpy as np

import fpms_localise as FL
import fpms_nav2 as N2          # Costmap, A*, resolve_goal - reused as-is

# --- motion -----------------------------------------------------------------
CRAWL_DUTY = 23           # re-measured by crawl_sweep(); this is only a seed
TURN_DUTY = 34            # just above HYB_DUTY_FLOOR (33), the documented
                          # lowest duty that keeps all four wheels turning
FIX_HZ = 10.0             # the LiDAR's own revolution rate; faster is pointless
POS_TOL_MM = 25.0
HEAD_TOL_DEG = 3.0
MAX_LEG_S = 45.0
MAX_TURN_S = 30.0

# --- safety -----------------------------------------------------------------
FRONT_STOP_MM = 230.0
REAR_STOP_MM = 230.0
CONE_DEG = 22
MIN_INLIER = 0.50         # below this a fix is discarded, not acted on
LOST_FIX_LIMIT = 12       # consecutive bad fixes before giving up (~1.2s)
REAIM_DEG = 25.0          # heading drift that interrupts a leg to re-aim


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class Driver:
    """Continuous closed-loop motion primitives.

    Callbacks keep this hardware-free and testable:
        get_scan()        -> 360-element mm array
        motors(l, r)      -> set left/right duty, signed; (0,0) stops
        log(msg, typ)
    """

    def __init__(self, field, get_scan, motors, log=None, should_stop=None):
        self.loc = FL.Localiser(field)
        self.get_scan = get_scan
        self.motors = motors
        self.log = log or (lambda m, t="i": None)
        self.should_stop = should_stop or (lambda: False)
        self.pose = None
        self.crawl_duty = CRAWL_DUTY
        self.turn_duty = TURN_DUTY
        self.last = {}

    # -- sensing -------------------------------------------------------------

    def fix(self, prior=None, win_mm=140.0, win_deg=18.0):
        """One pose fix. Windows are tight because the prior is only ~1/10s
        old during a move, which also makes the search cheap enough to run
        continuously."""
        rng = np.asarray(self.get_scan(), dtype=float)
        p = prior if prior is not None else (self.pose or (0.0, 0.0, 0.0))
        r = self.loc.localise(rng, p, win_mm=win_mm, win_deg=win_deg)
        r["ranges"] = rng
        r["good"] = bool(r.get("ok") and r.get("inlier", 0.0) >= MIN_INLIER)
        if r["good"]:
            self.pose = r["pose"]
        return r

    def gap(self, ranges, centre_deg):
        best = 9999.0
        for d in range(centre_deg - CONE_DEG, centre_deg + CONE_DEG + 1):
            v = ranges[d % 360]
            if v and v > FL.MIN_RANGE_MM:
                best = min(best, float(v))
        return best

    def stop(self):
        try:
            self.motors(0, 0)
        except Exception:
            pass

    # -- run UNTIL -----------------------------------------------------------

    def drive_until(self, target_xy, tol_mm=POS_TOL_MM, duty=None,
                    max_s=MAX_LEG_S, reverse=False, reaim=True):
        """Crawl until the MEASURED position reaches target_xy.

        No distance is commanded and none is integrated. The loop watches the
        measured distance to the target and stops when it is inside tol_mm, or
        when that distance starts growing again (which is the only honest
        definition of overshoot).
        """
        duty = int(duty if duty is not None else self.crawl_duty)
        d = -duty if reverse else duty
        cone = 180 if reverse else 0
        stop_mm = REAR_STOP_MM if reverse else FRONT_STOP_MM

        f0 = self.fix()
        if not f0["good"]:
            return False, "no usable pose before moving (inlier %.2f)" % f0.get("inlier", 0)
        best = math.hypot(target_xy[0] - f0["pose"][0], target_xy[1] - f0["pose"][1])
        if best <= tol_mm:
            return True, "already there (%.0fmm)" % best

        t0 = time.time()
        lost = 0
        growing = 0
        self.motors(d, d)
        try:
            while True:
                if self.should_stop():
                    return False, "stopped"
                if time.time() - t0 > max_s:
                    return False, "timed out after %.0fs, still %.0fmm away" % (max_s, best)
                time.sleep(1.0 / FIX_HZ)

                fx = self.fix()
                if not fx["good"]:
                    lost += 1
                    if lost >= LOST_FIX_LIMIT:
                        return False, "lost the pose for %d frames" % lost
                    continue
                lost = 0
                px, py, pt = fx["pose"]

                g = self.gap(fx["ranges"], cone)
                if g <= stop_mm:
                    return False, ("something %.0fmm %s - stopped"
                                   % (g, "behind" if reverse else "ahead"))

                dist = math.hypot(target_xy[0] - px, target_xy[1] - py)
                self.last = {"pose": (px, py, pt), "dist": dist,
                             "inlier": fx["inlier"], "gap": g}
                if dist <= tol_mm:
                    return True, "arrived, %.0fmm from target" % dist

                if dist < best - 1.0:
                    best = dist
                    growing = 0
                elif dist > best + 12.0:
                    # Getting further away. Either we drove past it or we are
                    # pointed wrong; either way keeping the motors on makes it
                    # worse. This is the ONLY overshoot test that does not
                    # depend on a motion model.
                    growing += 1
                    if growing >= 3:
                        return True, ("closest approach %.0fmm, now %.0fmm - "
                                      "stopping rather than driving away"
                                      % (best, dist))

                if reaim and not reverse:
                    brg = math.atan2(target_xy[0] - px, target_xy[1] - py)
                    if abs(math.degrees(_wrap(brg - pt))) > REAIM_DEG:
                        return False, ("heading drifted %.0fdeg off the target "
                                       "- re-aim needed"
                                       % math.degrees(_wrap(brg - pt)))
        finally:
            self.stop()

    def turn_until(self, target_deg, tol_deg=HEAD_TOL_DEG, duty=None,
                   max_s=MAX_TURN_S, turn_sign=1):
        """Turn until the MEASURED heading reaches target_deg.

        The chassis arcs while it turns; this does not care. It stops on the
        measured heading, and whatever sideways translation happened is left
        for drive_until() to correct. Stopping the instant the heading arrives
        also removes the pulse-quantisation overshoot that made a 135deg
        square-up take 17 pulses.
        """
        duty = int(duty if duty is not None else self.turn_duty)
        tgt = math.radians(target_deg)

        f0 = self.fix(win_deg=60.0)
        if not f0["good"]:
            return False, "no usable pose before turning (inlier %.2f)" % f0.get("inlier", 0)
        err0 = math.degrees(_wrap(tgt - f0["pose"][2]))
        if abs(err0) <= tol_deg:
            return True, "already facing %.0f (off %+.1f)" % (target_deg, err0)

        sgn = (1 if err0 > 0 else -1) * turn_sign
        pw = duty
        if sgn > 0:
            self.motors(-pw, pw)
        else:
            self.motors(pw, -pw)

        t0 = time.time()
        lost = 0
        try:
            while True:
                if self.should_stop():
                    return False, "stopped"
                if time.time() - t0 > max_s:
                    return False, "turn timed out after %.0fs" % max_s
                time.sleep(1.0 / FIX_HZ)

                fx = self.fix(win_deg=25.0)
                if not fx["good"]:
                    lost += 1
                    if lost >= LOST_FIX_LIMIT:
                        return False, "lost the pose for %d frames" % lost
                    continue
                lost = 0
                err = math.degrees(_wrap(tgt - fx["pose"][2]))
                self.last = {"pose": fx["pose"], "head_err": err,
                             "inlier": fx["inlier"]}
                if abs(err) <= tol_deg:
                    return True, "facing %.0f (off %+.1f)" % (target_deg, err)
                # sign flip = we went past it
                if (err > 0) != (err0 > 0) and abs(err) > tol_deg:
                    return True, ("overshot to %+.1fdeg - stopping" % err)
        finally:
            self.stop()

    # -- composed ------------------------------------------------------------

    def go_to(self, target_xy, face_deg=None, keepouts=(), max_rounds=8):
        """Aim, crawl, repeat until arrived. Optionally square up at the end.

        Each round is one aim and one crawl, both closed on measurement. The
        loop exists only because a leg can be interrupted by heading drift or
        by something appearing in front - not because a distance was mis-executed.
        """
        for i in range(max_rounds):
            if self.should_stop():
                return False, "stopped"
            fx = self.fix(win_mm=250.0, win_deg=40.0)
            if not fx["good"]:
                return False, "no usable pose"
            px, py, pt = fx["pose"]
            dist = math.hypot(target_xy[0] - px, target_xy[1] - py)
            if dist <= POS_TOL_MM:
                break
            brg = math.degrees(math.atan2(target_xy[0] - px, target_xy[1] - py))
            err = math.degrees(_wrap(math.radians(brg) - pt))
            if abs(err) > HEAD_TOL_DEG * 2.0:
                ok, note = self.turn_until(brg, tol_deg=HEAD_TOL_DEG * 2.0)
                self.log("NAV3 aim %.0fdeg: %s" % (brg, note), "i")
                if not ok and "stopped" in note:
                    return False, note
            ok, note = self.drive_until(target_xy)
            self.log("NAV3 leg -> (%.0f,%.0f): %s"
                     % (target_xy[0], target_xy[1], note), "i")
            if not ok and ("stopped" in note or "something" in note):
                return False, note
        fx = self.fix(win_mm=250.0, win_deg=40.0)
        dist = (math.hypot(target_xy[0] - fx["pose"][0], target_xy[1] - fx["pose"][1])
                if fx["good"] else -1)
        if face_deg is not None:
            ok, note = self.turn_until(face_deg)
            self.log("NAV3 square to %.0f: %s" % (face_deg, note), "i")
        if dist >= 0 and dist <= POS_TOL_MM * 2.0:
            return True, "at target, %.0fmm" % dist
        return False, "gave up %.0fmm from target" % dist

    # -- calibration ---------------------------------------------------------

    def crawl_sweep(self, duties=(22, 23, 24, 25, 26), ms=1500):
        """Measure what each duty ACTUALLY does, by LiDAR, not by encoders.

        golden.py:5046 records a 10x speed cliff between duty 22 and 24, but it
        was measured with encoders while the odom loop was contending for the
        same serial link, and for a different purpose. This re-measures it with
        the sensor that has no such problem, and tells us the slowest duty that
        still moves - which is the operating point for continuous measurement.
        """
        out = []
        for duty in duties:
            if self.should_stop():
                break
            f0 = self.fix(win_mm=200.0, win_deg=25.0)
            if not f0["good"]:
                out.append({"duty": duty, "error": "no pose before"})
                continue
            self.motors(duty, duty)
            time.sleep(ms / 1000.0)
            self.stop()
            time.sleep(0.6)                     # let the frame settle
            f1 = self.fix(win_mm=300.0, win_deg=25.0)
            if not f1["good"]:
                out.append({"duty": duty, "error": "no pose after"})
                continue
            dx = f1["pose"][0] - f0["pose"][0]
            dy = f1["pose"][1] - f0["pose"][1]
            d = math.hypot(dx, dy)
            dth = math.degrees(_wrap(f1["pose"][2] - f0["pose"][2]))
            out.append({"duty": duty, "moved_mm": round(d, 1),
                        "mm_per_s": round(d / (ms / 1000.0), 1),
                        "veer_deg": round(dth, 2),
                        "inlier": round(f1["inlier"], 3)})
            self.log("NAV3 crawl duty %d -> %.0fmm (%.0f mm/s), veer %+.1fdeg"
                     % (duty, d, d / (ms / 1000.0), dth), "k")
            time.sleep(0.3)
        return out

    def moving_fix_test(self, duty=None, ms=3000):
        """Does localisation survive WHILE the rover is moving?

        This is the assumption the whole design rests on, so it is measured
        rather than assumed. Crawl for ms while fixing continuously, and report
        the inlier distribution. If inlier collapses while moving, the crawl is
        too fast and the scan is being smeared across a revolution.
        """
        duty = int(duty if duty is not None else self.crawl_duty)
        f0 = self.fix(win_mm=200.0, win_deg=25.0)
        if not f0["good"]:
            return {"error": "no pose before moving"}
        samples = []
        self.motors(duty, duty)
        t0 = time.time()
        try:
            while (time.time() - t0) * 1000.0 < ms:
                if self.should_stop():
                    break
                time.sleep(1.0 / FIX_HZ)
                fx = self.fix()
                samples.append({"t": round(time.time() - t0, 2),
                                "inlier": round(fx.get("inlier", 0.0), 3),
                                "ok": bool(fx["good"]),
                                "pose": [round(v, 1) for v in fx["pose"]]
                                if fx.get("ok") else None})
        finally:
            self.stop()
        time.sleep(0.6)
        f1 = self.fix(win_mm=300.0, win_deg=25.0)
        inl = [s["inlier"] for s in samples if s["inlier"] > 0]
        good = sum(1 for s in samples if s["ok"])
        moved = (math.hypot(f1["pose"][0] - f0["pose"][0],
                            f1["pose"][1] - f0["pose"][1])
                 if f1["good"] else None)
        return {"duty": duty, "ms": ms, "samples": len(samples),
                "good_fixes": good,
                "good_pct": round(100.0 * good / max(1, len(samples))),
                "inlier_min": round(min(inl), 3) if inl else None,
                "inlier_mean": round(sum(inl) / len(inl), 3) if inl else None,
                "moved_mm": round(moved, 1) if moved is not None else None,
                "mm_per_s": round(moved / (ms / 1000.0), 1) if moved else None,
                "trace": samples}
