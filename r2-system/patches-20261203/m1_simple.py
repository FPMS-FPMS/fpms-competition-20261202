#!/usr/bin/env python3
"""M1 SIMPLE - Rover 2 (2026-12-02, roadmap steps 3 + 4). A NEW file: the proven M2 modules are not edited.

    python3 scripts/m1_simple.py                  plan only: prints both routes, moves nothing
    python3 scripts/m1_simple.py --run            drive it
    python3 scripts/m1_simple.py --run --firewall two sprays
    python3 scripts/m1_simple.py --run --no-spray drive test: everything except the pump (tank may be empty)
    python3 scripts/m1_simple.py --run --warm DIR WARM START (fpms-m1-warm.service via ~/run-m1 --warm-service):
                                                  everything loaded, waits for DIR/go from m1_warm_client.py
                                                  (~/run-m1 --go). Without --run = a plan-only warm (tests).
    python3 scripts/m1_simple.py --run --to-home  only drive back onto HOME (A* in reverse) and square up to +90
                                                  (M2 and the refill call this instead of refusing a start off HOME)

NEVER REFUSES ON POSE (roadmap step 6, operator 2026-11-29 / 12-02): no live fix -> wait up to START_FIX_WAIT_S for
fpms_pose (it places itself ~20 s after a boot), then carry on from HOME on its own wheel + gyro estimate.

1. START  = where fpms_pose says the rover is now (the live map, placed at boot). That is where it comes back to.
2. TO M1  = Rover 1's A* (simple_planner: 20 mm grid, clearance from every LiDAR point, pulled tight into straight
            legs), kept inside the carpet. A leg = turn in place + straight, watched while driving. Re-planned from
            the live pose after EVERY leg. Ends on a ring APPROACH_MM from M1's centre.
3. DOCK   = close-in at the plant: find the pot with the LiDAR near M1's coordinate, turn onto it, drive in by ITS
            measured range to STANDOFF_MM (nose ~200 mm off the pot), re-aim, full stop, spray.
            Pot not seen = aim by the pose and spray from there - it never drives in blind.
4. HOME   = back out the close-in, A* back to START driven in REVERSE (backwards, turn, backwards - the proven M2
            way home, no 180 deg turn beside the plant), then PARK: square up to the start heading, shortest way.
"""
import argparse
import math
import os
import signal
import sys
import time

STACK = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, STACK)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import numpy as np
import rclpy

from fpms_rover2 import geometry as G
from fpms_rover2 import ros_node as R
from fpms_rover2.estimator import PoseEstimator
from fpms_rover2.mission import Mission
import simple_planner as SP

# M1's pot, MEASURED 2026-12-02 by the close-in LiDAR (operator: "it sprayed the right pot"): 3 readings at 380-400 mm
# -> (291, 1588), (291, 1610), (299, 1602). geometry.ZONES["M1"] (432, 1815) was 253 mm off. The pot is LOW: from HOME
# (1.5 m) the scan passes over it and sees the wall behind; it shows up within ~0.6 m - so the route ends close to it.
# 2026-12-02 18:3x operator OK: the orange tree moved - pot centre re-measured (Rover 1 camera + LiDAR, mapped into
# Rover 2 frame by scan registration rot(-3.28 deg) + (-359, +24), statue 5 mm). Was (294, 1600): 17:59 sprayed 20-30 deg left.
M1 = (float(os.environ.get("M1S_X", "460")), float(os.environ.get("M1S_Y", "1740")))
APPROACH_MM = float(os.environ.get("M1S_APPROACH_MM", "500"))      # A* ends this far from M1's centre (pot face ~460)
STANDOFF_MM = float(os.environ.get("M1_FINAL_STANDOFF_MM", "400"))  # LiDAR to the pot's face at the spray (nose ~200)
# 2026-12-02 roadmap step 2 part 3: `--target M2` = the stripped M2 - find the tree live (m2_finder: coordinate +
# camera + IMU), then this same A* drive, close-in, spray and reverse back to the start. M1 below then holds the M2
# tree's position. TARGET / TARGET_KIND are only the names in the log; with the default "M1" every line is unchanged.
TARGET = "M1"
TARGET_KIND = "pot"
FAR_MM = 300.0                # stuck further than the ring + this from M1: do not spray (it cannot reach)
CLOSE_MAX_MM = 400.0          # the close-in never drives further than this
CLOSE_MIN_MM = 45.0           # shorter than this the drive cannot do it
AIM_MIN_DEG = 5.0             # nearer than this: leave the heading alone. 2026-12-02: was 2 - beside the pot the turn
                              # runs in short bursts of ~7-10 deg, so a 2.7 deg re-aim became 4 bursts back and forth
AIM_MAX_DEG = 60.0            # further than this the pose is wrong, not the rover: do not chase it
CLEARS = (240.0, 200.0, 170.0)  # A* clearance, scanner to any LiDAR point: 240 = turn anywhere (nose corner 238)
EDGE_MM = 140.0               # the scanner stays this far inside the carpet edge (body half-width 130)
START_OK_MM = 60.0            # back at the start = within this
# 2026-12-03 operator "fix the park turn shifting it off home": the turn in place pivots ahead of the scanner (the pose
# point is the scanner, 40 mm behind the body centre), so the 90 deg PARK turn moves the pose 17-113 mm (fpms_pose
# "TURN CLOSED ... pose moved", 12-03; the 20:41 refill ended 93-99 mm off HOME). After the park the LIVE pose decides:
PARK_OK_MM = 40.0             # parked = within this of HOME
PARK_ROUNDS = 2               # correction rounds after the park turn
PARK_SETTLE_S = 1.2           # the turn's own scan fix lands ~1 s after it closes
PARK_SIDE_MIN_MM = 45.0       # a side error >= this: turn - straight - turn back (the two turns' shifts CANCEL)
PARK_ALONG_MIN_MM = 30.0      # an error along the heading >= this: straight back / forward onto HOME
MIN_LEG_MM = 45.0
MAX_LEGS = 8
WATCH_EVERY_MM = 50.0
WATCH_GAP_MM = 150.0          # the rest of a leg passing closer than this to something new = end the leg, re-plan
WATCH_HITS = 2
TURN_RETRIES = 2
ROOM_MM = 60.0
NO_ROUTE_WAITS = 3            # no route (a person in the way?): wait, look again
NO_ROUTE_WAIT_S = 3.0
SPRAY_MS = int(os.environ.get("FPMS_SPRAY_MS", "3000"))
SPRAY_SETTLE_S = 1.0
SPRAY_HOLD_S = 2.0
WARM = {"out": None, "busy": None, "t_go": None, "ready": None}   # 2026-12-02 warm start (see warm_wait)
READY_PY = os.path.expanduser("~/fpms_rover2/scripts/ready.py")
START_FIX_WAIT_S = 20.0       # no live fix at the start: wait this long for fpms_pose, then dead-reckon from HOME
PUMP_RECOVER_S = 6.0          # the pump's spike can stall the USB LiDAR: wait for a fresh scan before driving
BODY = (-120.0 - 40.0, 200.0 + 40.0, -130.0 - 40.0, 130.0 + 40.0)   # the rover's own body in the scan (x0,x1,y0,y1)
RANGE_MAX_MM = 4000.0
BOUNDS = (G.ARENA_X0_MM + EDGE_MM, G.ARENA_Y0_MM + EDGE_MM,
          G.ARENA_X0_MM + G.ARENA_W_MM - EDGE_MM, G.ARENA_Y0_MM + G.ARENA_H_MM - EDGE_MM)


def _sigterm_to_interrupt(*_):
    raise KeyboardInterrupt


def scan_xy(scan, pose):
    """One LaserScan -> arena points (N x 2, mm) seen from pose (x, y, heading = the scanner), own body removed."""
    r = np.asarray(scan.ranges, dtype=np.float64) * 1000.0
    ang = scan.angle_min + np.arange(len(r)) * scan.angle_increment
    good = np.isfinite(r) & (r > 50.0) & (r < RANGE_MAX_MM)
    r, ang = r[good], ang[good]
    x, y = r * np.cos(ang), r * np.sin(ang)
    keep = ~((x > BODY[0]) & (x < BODY[1]) & (y > BODY[2]) & (y < BODY[3]))
    x, y = x[keep], y[keep]
    h = math.radians(pose[2])
    c, s = math.cos(h), math.sin(h)
    return np.column_stack((pose[0] + c * x - s * y, pose[1] + s * x + c * y))


def seg_gap(a, b, pts):
    """Smallest distance (mm) from any point to the segment a-b."""
    if pts is None or not len(pts):
        return float("inf")
    a, b = np.asarray(a, float), np.asarray(b, float)
    ab = b - a
    L2 = float(ab @ ab)
    t = np.zeros(len(pts)) if L2 < 1e-6 else np.clip(((pts - a) @ ab) / L2, 0.0, 1.0)
    d = pts - (a + t[:, None] * ab)
    return float(np.sqrt((d * d).sum(1)).min())


class M1Simple:
    def __init__(self, node, chassis, pose, perc, act, log, run, no_spray=False):
        self.n, self.c, self.pose, self.perc, self.act, self.log, self.run = node, chassis, pose, perc, act, log, run
        self.no_spray = no_spray
        self.dr = False             # True = no live fix: steering on the wheel + gyro estimate
        self.warm_buf = None        # 2026-12-02 warm start: scans held at the go, rover still since - first route uses them
        self.m = Mission(chassis, pose, perc, act, log=log)     # its proven turn, drive and LiDAR pot finder
        self.turn, self.drive = self.m.turn, self.m.drive

    # ---------------------------------------------------------------- senses
    def live(self, settle_s=0.4):
        """Stop, settle, estimator <- the live pose. (x, y, h). Never None: with no live fix it returns the wheel +
        gyro estimate (step 6: a missing fix never stops the run)."""
        self.c.stop()
        self.c.pump(settle_s)
        t0 = time.monotonic()
        lp = self.perc.live_pose()
        while lp is None and time.monotonic() - t0 < 3.0:
            self.c.pump(0.1)
            lp = self.perc.live_pose()
        if lp is not None:
            self.pose.xy, self.pose.heading = (lp[0], lp[1]), lp[2]
            if self.dr:
                self.log("  live pose is back: (%.0f, %.0f) h %+.1f" % lp)
                self.dr = False
            return lp
        if not self.dr:
            self.log("  NO LIVE POSE - carrying on from my own wheel + gyro estimate (%.0f, %.0f) h %+.1f "
                     "(never refuse on pose)" % (self.pose.xy[0], self.pose.xy[1], self.pose.heading))
            self.dr = True
        return (self.pose.xy[0], self.pose.xy[1], self.pose.heading)

    def wait_fix(self, wait_s=START_FIX_WAIT_S):
        """At the start: wait for fpms_pose's fix. None -> assume HOME facing forward and dead-reckon from there."""
        t0 = time.monotonic()
        lp = self.perc.live_pose()
        told = False
        while lp is None and time.monotonic() - t0 < wait_s:
            if not told:
                self.log("  waiting up to %.0f s for my live pose (fpms_pose places me ~20 s after a boot)" % wait_s)
                told = True
            self.c.pump(0.2)
            lp = self.perc.live_pose()
        if lp is None:
            self.pose.xy, self.pose.heading = tuple(G.HOME_XY), G.HOME_HEADING_DEG
            self.log("  NO LIVE POSE after %.0f s - NOT refusing: assuming I am on HOME facing forward and steering on "
                     "my own wheel + gyro estimate" % wait_s)
            self.dr = True
        return lp

    def points(self, p, n=3):
        """Arena points from n fresh scans seen from pose p."""
        if self.warm_buf:           # warm start: standing still since these arrived - no wait for new ones
            buf, self.warm_buf = self.warm_buf, None
            return np.vstack([scan_xy(x, p) for x in buf])
        out = []
        for _ in range(n):
            s = self.c.fresh_scan(1.0)
            if s is not None:
                out.append(scan_xy(s, p))
        return np.vstack(out) if out else np.zeros((0, 2))

    # ---------------------------------------------------------------- route
    def plan(self, p, goal, goal_r, relax_goal, obs):
        # the rover itself (and the start it returns to) may stand nearer the edge than EDGE_MM: widen to include it
        inside = [(p[0], p[1])] + ([goal] if relax_goal else [])
        b = (min([BOUNDS[0]] + [q[0] - 20.0 for q in inside]), min([BOUNDS[1]] + [q[1] - 20.0 for q in inside]),
             max([BOUNDS[2]] + [q[0] + 20.0 for q in inside]), max([BOUNDS[3]] + [q[1] + 20.0 for q in inside]))
        pts, why, dt = SP.plan((p[0], p[1]), goal, obs, goal_r=goal_r, clears=CLEARS,
                               relax_goal=relax_goal, bounds=b)
        return pts, why, dt

    def show(self, tag, pts, why, dt, reverse):
        self.log("  %s: %s (%.2f s)" % (tag, why, dt))
        if pts:
            for i, (a, b) in enumerate(zip(pts[:-1], pts[1:]), 1):
                bb = G.bearing_deg(a, b)
                self.log("    leg %d: (%.0f, %.0f) -> (%.0f, %.0f)  %.0f mm, %s %+.0f deg"
                         % (i, a[0], a[1], b[0], b[1], G.dist_mm(a, b), "rear toward" if reverse else "heading",
                            bb, ))

    def leg_watch(self, start_xy, travel_b, heading, dist, gap_plan):
        """stop_when(): ends a leg when the REST of it would now pass closer than the plan allowed to something."""
        end = G.project(start_xy, travel_b, dist)
        limit = min(WATCH_GAP_MM, gap_plan - 20.0)
        st = {"next": WATCH_EVERY_MM, "hits": 0, "why": None}

        def stop_when(moved):
            if moved < st["next"] or dist - moved < 80.0:
                return False
            st["next"] = moved + WATCH_EVERY_MM
            s = self.c.scan()
            if s is None:
                return False
            here = G.project(start_xy, travel_b, moved)
            g = seg_gap(here, end, scan_xy(s, (here[0], here[1], heading)))
            if g < limit:
                st["hits"] += 1
                if st["hits"] >= WATCH_HITS:
                    st["why"] = "the rest of the leg would pass %.0f mm from something (allowed %.0f)" % (g, limit)
                    return True
            else:
                st["hits"] = 0
            return False
        return stop_when, st

    def face(self, bearing, label):
        """Turn to an arena bearing; a refused turn makes room and tries again, last resort short forced bursts."""
        for k in range(TURN_RETRIES + 1):
            ok, _, why = self.turn.to_bearing(bearing, label)
            if ok:
                return True
            if k < TURN_RETRIES:
                near = self.turn._nearest_return()
                rev = near is None or abs(near[0]) <= 100.0
                self.log("  %s refused (%s) - making room: %s %.0f mm (%d of %d)"
                         % (label, why, "back" if rev else "forward", ROOM_MM, k + 1, TURN_RETRIES))
                self.drive.go(ROOM_MM, reverse=rev, label="make room", no_wait=True)
                if self.live() is None:
                    return False
        ok, _, why = self.turn.by(G.diff_deg(bearing, self.pose.heading), "%s (short bursts)" % label, force=True)
        self.log("  %s: forced short bursts -> %s" % (label, why))
        return ok

    def go_to(self, name, goal, goal_r, reverse, relax_goal, ok_mm):
        """A* legs to within goal_r (+ok_mm slack) of goal from the live pose. True = there."""
        blocked = waits = turn_fails = 0
        for k in range(1, MAX_LEGS + 1):
            p = self.live(0.0 if self.warm_buf else 0.4)
            if p is None:
                self.log("  %s: no live pose - stopping" % name)
                return False
            d = G.dist_mm(p[:2], goal)
            if d <= goal_r + ok_mm:
                self.log("  %s: there - (%.0f, %.0f) h %+.1f, %.0f mm from the goal" % (name, p[0], p[1], p[2], d))
                return True
            obs = self.points(p)
            pts, why, dt = self.plan(p, goal, goal_r, relax_goal, obs)
            self.show("%s ROUTE %d" % (name, k), pts, why, dt, reverse)
            if WARM["t_go"] is not None:
                self.log("  TIMING: go -> first route planned in %.2f s (warm start)" % (time.time() - WARM["t_go"]))
                WARM["t_go"] = None
            if pts is None or len(pts) < 2:
                waits += 1
                if waits <= NO_ROUTE_WAITS:
                    self.log("  %s: no route - waiting %.0f s and looking again (%d of %d)"
                             % (name, NO_ROUTE_WAIT_S, waits, NO_ROUTE_WAITS))
                    self.c.pump(NO_ROUTE_WAIT_S)
                    continue
                # 2026-12-02 operator ("no errors that stop it from moving"): was "no route - stopping". Take the straight
                # line instead, ending on the goal's ring (never into the plant); the leg watch still stops it at anything.
                f_ = max(0.0, (d - goal_r) / d) if d > 1.0 else 0.0
                end = (p[0] + (goal[0] - p[0]) * f_, p[1] + (goal[1] - p[1]) * f_)
                self.log("  %s: still no planned route - DRIVING THE STRAIGHT LINE to (%.0f, %.0f), watched live"
                         % (name, end[0], end[1]))
                pts = [(p[0], p[1]), end]
            a, b = pts[0], pts[1]
            travel = G.bearing_deg(a, b)
            dist = G.dist_mm(a, b)
            if dist < MIN_LEG_MM:
                self.log("  %s: the next leg is %.0f mm - too short to drive, this is as close as it gets" % (name, dist))
                return d <= goal_r + max(ok_mm, 3 * MIN_LEG_MM)
            heading = G.norm_deg(travel + 180.0) if reverse else travel
            if not self.face(heading, "%s TURN %d" % (name, k)):
                turn_fails += 1
                if turn_fails >= 3:
                    self.log("  %s: could not turn %d times - stopping here" % (name, turn_fails))
                    return False
                self.log("  %s: could not turn - re-planning from where I am (%d of 3)" % (name, turn_fails))
                continue
            p2 = self.live(0.2) or p
            dist = G.dist_mm(p2[:2], b)
            travel = G.bearing_deg(p2[:2], b)
            watch, st = self.leg_watch(p2[:2], travel, self.pose.heading, dist, seg_gap(a, b, obs))
            ok, moved, why = self.drive.go(dist, reverse=reverse, label="%s MOVE %d" % (name, k),
                                           stop_when=watch, no_wait=True)
            if st["why"] or not ok:
                blocked += 1
                self.log("  %s MOVE %d ended early after %.0f mm: %s" % (name, k, moved, st["why"] or why))
                # 2026-12-02: no "blocked N times - stopping" - it keeps re-planning until MAX_LEGS
                if moved < 20.0 and "stall" in str(why):
                    self.log("  wheels did not turn - motor link glitch? waiting 3 s and re-arming")
                    self.c.stop(); self.c.pump(3.0); self.act.arm(True)
        p = self.live()
        return p is not None and G.dist_mm(p[:2], goal) <= goal_r + ok_mm

    # ---------------------------------------------------------------- dock
    def close_in(self):
        """Close-in at the plant. Returns mm driven in (to back out again)."""
        p = self.live(0.6)
        seen = self.m._tree_at_target(M1, TARGET)
        if seen is None:
            if p is not None:
                e = G.diff_deg(G.bearing_deg(p[:2], M1), p[2])
                self.log("  DOCK: %s not seen by the LiDAR - aiming by the pose (%+.1f deg) and spraying from here" % (TARGET_KIND, e))
                if AIM_MIN_DEG <= abs(e) <= AIM_MAX_DEG:
                    self.turn.by(e, label="aim at %s (pose)" % TARGET, force=True)
            return 0.0
        tb, tr, td = seen
        self.log("  DOCK: %s %s at %+.1f deg, %.0f mm (its centre %.0f mm from the coordinate)" % (TARGET, TARGET_KIND, tb, tr, td))
        if abs(tb) > AIM_MAX_DEG:
            self.log("  DOCK: %+.1f deg is too far round to trust - spraying from here" % tb)
            return 0.0
        if abs(tb) >= AIM_MIN_DEG:
            self.turn.by(tb, label="onto the pot", force=True)
            self.c.stop(); self.c.pump(0.8)
            again = self.m._tree_at_target(M1, TARGET)
            if again is None:
                self.log("  DOCK: lost the pot after turning onto it - spraying from here")
                return 0.0
            tb, tr, td = again
            self.log("  DOCK: now %+.1f deg, %.0f mm" % (tb, tr))
        move = min(CLOSE_MAX_MM, tr - STANDOFF_MM)
        moved = 0.0
        if move >= CLOSE_MIN_MM:
            stall = {"m": 0.0, "t": time.monotonic(), "t0": time.monotonic()}

            def low_thing(mm):          # moss / a fence under the scan plane: no 5 mm of progress for 0.6 s = stop
                now = time.monotonic()
                if mm - stall["m"] > 5.0:
                    stall["m"], stall["t"] = mm, now
                    return False
                return now - stall["t0"] > 0.8 and now - stall["t"] > 0.6
            _, moved, why = self.drive._go_once(move, label="CLOSE-IN", stop_when=low_thing)
            moved = max(0.0, moved)
            self.log("  DOCK: closed in %.0f of %.0f mm (%s)" % (moved, move, why))
        else:
            self.log("  DOCK: the pot is %.0f mm away (stand-off %.0f) - no move" % (tr, STANDOFF_MM))
        self.c.stop(); self.c.pump(0.8)
        last = self.m._tree_at_target(M1, TARGET)
        if last is not None:
            if abs(last[0]) >= AIM_MIN_DEG and abs(last[0]) <= AIM_MAX_DEG:
                self.turn.by(last[0], label="re-aim at the pot", force=True)
            self.log("  AT SPRAY: %s %s at %+.1f deg, %.0f mm (nose %.0f mm off it)"
                     % (TARGET, TARGET_KIND, last[0], last[1], last[1] - G.LIDAR_TO_FRONT_MM))
        else:
            self.log("  AT SPRAY: pot not re-measured after the close-in")
        return moved

    def spray(self, times):
        """Full stop, then spray. Never refuses: a dead water board is logged and the rover still comes back."""
        self.c.stop()
        self.c.pump(SPRAY_SETTLE_S)
        t = 0.0
        while t < 3.0:
            b = self.c.travelled_mm()
            self.c.pump(0.3)
            if self.c.travelled_mm() - b <= 3.0:
                break
            self.c.stop(); t += 0.3
        self.log("  full stop, settled")
        if self.no_spray:
            self.log("  SPRAY SKIPPED - test run (--no-spray): the pump stays off")
            self.c.pump(1.0)
            return False
        out = []
        for i in range(times):
            self.log("  SPRAY %dms%s" % (SPRAY_MS, "" if times == 1 else " (%d of %d)" % (i + 1, times)))
            out.append(self.act.spray(SPRAY_MS))
            self.c.stop()
            self.c.pump(SPRAY_MS / 1000.0 + SPRAY_HOLD_S)
        self.log("  spray done")
        if self.c.fresh_scan(PUMP_RECOVER_S) is None:
            self.log("  no fresh LiDAR scan %.0f s after the pump - driving on anyway (the guards still need scans)"
                     % PUMP_RECOVER_S)
        return all(out)

    # ---------------------------------------------------------------- mission
    def to_home(self):
        """Drive back onto HOME (A* legs in reverse) and square up to the HOME heading. 0 = on HOME."""
        t0 = time.time()
        self.wait_fix()
        p = self.live()
        d, e = G.dist_mm(p[:2], G.HOME_XY), G.diff_deg(G.HOME_HEADING_DEG, p[2])
        self.log("TO HOME: at (%.0f, %.0f) h %+.1f - %.0f mm / %+.1f deg from HOME" % (p[0], p[1], p[2], d, e))
        if not self.run:
            obs = self.points(p, n=5)
            pts, why, dt = self.plan(p, G.HOME_XY, 30.0, True, obs)
            self.show("TO HOME (reversing)", pts, why, dt, True)
            return 0 if pts or d <= START_OK_MM else 1
        if d > START_OK_MM:
            self.go_to("HOME", G.HOME_XY, 30.0, reverse=True, relax_goal=True, ok_mm=START_OK_MM - 30.0)
        p = self.live()
        if G.dist_mm(p[:2], G.HOME_XY) <= 250.0:
            self.face(G.HOME_HEADING_DEG, "PARK on HOME")
            p = self.live(0.6)
            p = self.park_fix(p)                 # 2026-12-03: the park turn's own shift, corrected on the live pose
        d, e = G.dist_mm(p[:2], G.HOME_XY), G.diff_deg(G.HOME_HEADING_DEG, p[2])
        ok = d <= START_OK_MM and abs(e) <= 5.0
        self.log("TO HOME DONE: on HOME %s - (%.0f, %.0f) h %+.1f, %.0f mm / %+.1f deg from HOME (%s, %.0f s)"
                 % ("YES" if ok else "NO", p[0], p[1], p[2], d, e, "dead reckoning" if self.dr else "live pose",
                    time.time() - t0))
        return 0 if ok else 1

    def park_fix(self, p, goal=None, name="HOME", heading=None):
        """2026-12-03 operator "fix the park turn shifting it off home". The PARK turn pivots ahead of the scanner, so
        it lands the pose point off HOME. Measure on the settled LIVE pose: a side error by turn - straight - turn back
        (turning there and back about the same centre cancels the shift), the error along the heading by a straight move.
        Up to PARK_ROUNDS. Dead reckoning cannot see the shift - then nothing is done. Never refuses (a refused move just
        ends the fixing; the rover is on or near HOME either way). goal = HOME (to_home) or M1/M2's own start."""
        goal = tuple(G.HOME_XY) if goal is None else tuple(goal)
        if self.dr:
            return p
        for r in range(1, PARK_ROUNDS + 1):
            p = self.live(PARK_SETTLE_S)
            if self.dr:
                return p
            dx, dy = goal[0] - p[0], goal[1] - p[1]
            if math.hypot(dx, dy) <= PARK_OK_MM:
                if r > 1:
                    self.log("  PARK FIX: on %s - (%.0f, %.0f) h %+.1f, %.0f mm" % (name, p[0], p[1], p[2], math.hypot(dx, dy)))
                return p
            hr = math.radians(p[2])
            park_h = G.HOME_HEADING_DEG if heading is None else heading   # the park heading: turn back to it
            along = dx * math.cos(hr) + dy * math.sin(hr)            # + = HOME is ahead
            side = -dx * math.sin(hr) + dy * math.cos(hr)            # + = HOME is to the LEFT
            self.log("  PARK FIX %d: (%.0f, %.0f) h %+.1f is %.0f mm off %s - %.0f mm %s, %.0f mm %s"
                     % (r, p[0], p[1], p[2], math.hypot(dx, dy), name, abs(along), "ahead" if along > 0 else "behind",
                        abs(side), "left" if side > 0 else "right"))
            moved_any = False
            if abs(side) >= PARK_SIDE_MIN_MM:
                b = p[2] + (90.0 if side > 0 else -90.0)
                if not self.face(b, "park fix: face %s" % ("left" if side > 0 else "right")):
                    self.face(park_h, "park fix: face forward again")
                    return self.live(0.6)
                # the side error measured BEFORE this turn: this turn's shift and the turn back's cancel, so the
                # straight move is exactly the side error (measuring after the turn would leave the turn back's shift)
                _, mv, why = self.drive.go(abs(side), label="park fix: across onto HOME's line", no_wait=True)
                self.log("  park fix: moved %.0f of %.0f mm across (%s)" % (mv, abs(side), why))
                self.face(park_h, "park fix: face forward again")
                moved_any = True
                p = self.live(PARK_SETTLE_S)
                dx, dy = goal[0] - p[0], goal[1] - p[1]
                hr = math.radians(p[2])
                along = dx * math.cos(hr) + dy * math.sin(hr)
            if abs(along) >= PARK_ALONG_MIN_MM:
                _, mv, why = self.drive.go(abs(along), reverse=along < 0, label="park fix: onto %s" % name, no_wait=True)
                self.log("  park fix: moved %.0f of %.0f mm %s (%s)" % (mv, abs(along), "back" if along < 0 else "forward", why))
                moved_any = True
            if not moved_any:
                break                                # off HOME by less than one drivable move - leave it
        return self.live(PARK_SETTLE_S)

    def locate_m2(self):
        """Step 2 part 2: find M2 LIVE from the start (m2_finder: map coordinate + camera + IMU; nothing moves while it
        looks). Not confirmed = drive to its survey coordinate anyway - the close-in looks for the trunk there by LiDAR
        (never refuse, roadmap step 6)."""
        global M1
        import m2_finder
        self.log("FIND M2: looking %.0f s from here - LiDAR on the map + camera + IMU (nothing moves)" % m2_finder.LOOK_S)
        xy, _txt = m2_finder.look(self.n, self.c, self.log)
        if xy is None:
            M1 = m2_finder.M2_PRIOR
            self.log("  M2 not confirmed - driving to its coordinate (%.0f, %.0f); the close-in looks for the trunk there"
                     % M1)
        else:
            M1 = (float(xy[0]), float(xy[1]))

    def mission(self, sprays, label):
        t0 = time.time()
        self.wait_fix()
        start = self.live(0.0 if self.warm_buf else 0.4)
        if start is None:
            self.log("%s DONE: sprayed False, return stopped - no live pose at the start (fpms_pose has no fix)" % label)
            return 1
        sx, sy, sh = start
        if TARGET == "M2":
            self.locate_m2()
        self.log("%s SIMPLE: start (%.0f, %.0f) h %+.1f - %s at (%.0f, %.0f), %.0f mm away; I come back HERE"
                 % (TARGET, sx, sy, sh, TARGET, M1[0], M1[1], G.dist_mm((sx, sy), M1)))

        if not self.run:
            obs = self.points(start, n=5)
            self.log("PLAN ONLY (nothing moves): %d LiDAR points" % len(obs))
            pts, why, dt = self.plan(start, M1, APPROACH_MM, False, obs)
            self.show("TO " + TARGET, pts, why, dt, False)
            if WARM["t_go"] is not None:
                self.log("  TIMING: go -> first route planned in %.2f s (warm start)" % (time.time() - WARM["t_go"]))
                WARM["t_go"] = None
            if pts:
                end = pts[-1]
                back, why2, dt2 = self.plan((end[0], end[1], 0.0), (sx, sy), 30.0, True, obs)
                self.show("BACK TO START (reversing, from the ring point)", back, why2, dt2, True)
            return 0 if pts else 1

        sprayed = False
        there = self.go_to("TO " + TARGET, M1, APPROACH_MM, reverse=False, relax_goal=False, ok_mm=40.0)
        if not there:
            p = self.live()
            d = G.dist_mm(p[:2], M1) if p else -1
            self.log("  did not reach the ring round %s (%.0f mm from %s)" % (TARGET, d, TARGET))
        p = self.live()
        far = p is not None and G.dist_mm(p[:2], M1) > APPROACH_MM + FAR_MM
        if far:
            self.log("  NOT SPRAYING: %.0f mm from %s - too far for the water to reach it. Coming back."
                     % (G.dist_mm(p[:2], M1), TARGET))
            closer = 0.0
        else:
            closer = self.close_in()
            sprayed = self.spray(sprays)
        if closer > 0.0:
            ok, mv, why = self.drive.go(closer, reverse=True, label="BACK OUT")
            if mv < 20.0 and "stall" in str(why):
                self.log("  wheels did not turn after the pump - waiting 3 s, re-arming, trying again")
                self.c.stop(); self.c.pump(3.0); self.act.arm(True)
                ok, mv2, why = self.drive.go(closer, reverse=True, label="BACK OUT (again)")
                mv += mv2
            self.log("  backed out %.0f of %.0f mm (%s)" % (mv, closer, why))
        self.log("RETURN to the start (reversing)")
        home = self.go_to("BACK", (sx, sy), 30.0, reverse=True, relax_goal=True, ok_mm=START_OK_MM - 30.0)
        p = self.live()
        if p is not None and G.dist_mm(p[:2], (sx, sy)) <= 250.0:
            self.log("PARK: square up to the start heading %+.1f (shortest way)" % sh)
            self.face(sh, "PARK")
            p = self.live(0.6) or p
            p = self.park_fix(p, (sx, sy), "the start", sh)   # 2026-12-03: the park turn's own shift, on the live pose
        dt = time.time() - t0
        if p is None:
            self.log("%s DONE: sprayed %s, return stopped - no live pose at the end (%.0f s)" % (label, sprayed, dt))
            return 1
        d = G.dist_mm(p[:2], (sx, sy))
        e = G.diff_deg(sh, p[2])
        dh = G.dist_mm(p[:2], G.HOME_XY)
        at = d <= START_OK_MM
        self.log("%s DONE: sprayed %s, %s - finished (%.0f, %.0f) heading %+.1f, %.0f mm / %+.1f deg from the start, "
                 "%.0f mm from HOME (%s, %.0f s)"
                 % (label, sprayed, "back at the start YES" if at else "return stopped", p[0], p[1], p[2], d, e, dh,
                    "dead reckoning - no live fix" if self.dr else "live pose", dt))
        return 0 if at else 1


STOP_MARK = "/tmp/fpms-operator-stop"     # 2026-12-02: Cortex STOP / `rover2 stop` touch it BEFORE the SIGTERMs
STOP_MARK_S = 120.0                        # = Cortex STOP_HOLD_S


def operator_stop_age():
    """Seconds since the operator last pressed STOP (the marker's age), or None if not in the last STOP_MARK_S."""
    try:
        age = time.time() - os.stat(STOP_MARK).st_mtime
    except OSError:
        return None
    return age if age < STOP_MARK_S else None


def _pid_alive(pid):
    try:
        os.kill(pid, 0)
        return True
    except OSError:
        return False


def _ready_mod():
    """~/fpms_rover2/scripts/ready.py as a module (its pose verdict) - loaded once, while waiting."""
    if WARM["ready"] is None:
        import importlib.util
        sp = importlib.util.spec_from_file_location("fpms_ready_r2", READY_PY)
        m = importlib.util.module_from_spec(sp); sp.loader.exec_module(m)
        WARM["ready"] = m
    return WARM["ready"]


def warm_wait(a, chassis, log):
    """2026-12-02 WARM START for M1 (operator: "plans properly in 0.4 seconds"; the cold M1 SIMPLE armed 5.4 s after
    the button: a new process, rclpy, every subscription, Cortex's ready.py with two more ROS nodes). Everything is
    built and subscribed; heartbeat DIR/ready, keep the node fed, wait for DIR/go (m1_warm_client.py). Then send all
    output to the go's file and apply its env. Nothing moves before the go. Returns the go request."""
    import json, threading
    d = os.path.abspath(a.warm)
    os.makedirs(d, exist_ok=True)
    try:                                  # a busy marker left by a crashed run - drop it if its pid is gone
        if not any(_pid_alive(int(x)) for x in open(os.path.join(d, "busy")).read().split()):
            os.remove(os.path.join(d, "busy"))
    except (OSError, ValueError):
        pass
    ready, go = os.path.join(d, "ready"), os.path.join(d, "go")
    stop = threading.Event()

    def beat():
        while not stop.is_set():
            try:
                with open(ready + ".tmp", "w") as f:
                    f.write("%d %s\n" % (os.getpid(), "run" if a.run else "plan"))
                os.replace(ready + ".tmp", ready)
            except OSError:
                pass
            stop.wait(1.0)
    _ready_mod()
    chassis.pump(2.0)                     # DDS discovery + a scan buffer before saying "ready"
    th = threading.Thread(target=beat, daemon=True); th.start()
    log("WARM: M1 pre-loaded (pid %d), waiting for the go" % os.getpid())
    taken = go + ".taken.%d" % os.getpid()
    try:
        while True:
            try:
                os.rename(go, taken)      # atomic: only one warm process takes a go
                WARM["t_go"] = time.time()
                break
            except OSError:
                chassis.pump(0.05)        # the scan buffer, pose and /estop stay live while waiting
    finally:
        stop.set()
        try:
            os.remove(ready)
        except OSError:
            pass
    busy = os.path.join(d, "busy")        # fpms-mission-busy: a mission is running
    try:
        with open(busy + ".tmp", "w") as f:
            f.write("%d\n" % os.getpid())
        os.replace(busy + ".tmp", busy)
        WARM["busy"] = busy
    except OSError:
        pass
    try:
        req = json.load(open(taken))
    except Exception:                     # noqa: BLE001
        req = {}
    try:
        os.remove(taken)
    except OSError:
        pass
    for k, v in (req.get("env") or {}).items():
        os.environ[str(k)] = str(v)
    out = req.get("out")
    if out:
        sys.stdout.flush(); sys.stderr.flush()
        fd = os.open(out, os.O_WRONLY | os.O_APPEND | os.O_CREAT, 0o644)
        os.dup2(fd, 1); os.dup2(fd, 2); os.close(fd)
        WARM["out"] = out
    return req


def warm_release(node, chassis, reset_pub, log):
    """What Cortex's `ready.py --release --pose MM DEG --reset MODE` does (~4 s: two new ROS nodes), from what this
    pre-loaded process already holds - the same rules as the warm M2 (m2_run._warm_release). True = start now.
    False = hand the start back (exit 99): run-m1 then runs the real ready.py (it restarts fpms-cored for a latched
    e-stop, and holds an automatic start after an operator STOP) and the cold M1."""
    spec = os.environ.get("FPMS_RELEASE")
    if spec is None:                      # an older Cortex: it ran ready.py --release itself before the go
        return True
    a_ = spec.split()
    mode = a_[a_.index("--reset") + 1] if "--reset" in a_ else "never"
    if node.estop.blocking():
        log("RELEASE: the e-stop is latched (%s) - handing this start to the normal start-up" % node.estop.why())
        return False
    rm = _ready_mod()
    import json, urllib.request
    try:
        w = json.loads(urllib.request.urlopen(rm.W + "/status", timeout=1.0).read().decode())
    except Exception:                     # noqa: BLE001
        w = None
    if w is not None and (w.get("fault") or w.get("state") == "FAULT"):
        log("RELEASE: water board fault %s - handing this start to the normal start-up" % w.get("fault"))
        return False
    log("RELEASE: estop clear, water board %s (pre-loaded M1, no new ROS node)"
        % ("OK" if w is not None else "not answering - going anyway"))
    if "--pose" not in a_:
        return True
    i = a_.index("--pose")
    mm, deg = float(a_[i + 1]), float(a_[i + 2])

    def fresh(wait_s):
        t_ = time.time()
        while True:
            if node.live is not None and time.monotonic() - node.live_t <= 2.0:
                return node.live
            if time.time() - t_ >= wait_s:
                return None
            chassis.pump(0.05)
    d = fresh(3.0)
    v, txt = rm.pose_verdict(d, mm, deg)
    t = time.time()
    while v == "learning" and time.time() - t < 15.0:      # a Reset Pose just before the start
        chassis.pump(0.2); d = fresh(3.0); v, txt = rm.pose_verdict(d, mm, deg)
    if v == "ok":
        log("POSE: fixed, %s - kept" % txt)
    elif v == "silent":
        log("POSE: no answer from the pose node in 3 s - not resetting; the mission waits for it itself")
    elif mode == "never" or v == "off":   # step 2: a FIXED pose away from HOME is where the boot placed it - kept
        log("POSE: %s (%s) - kept, not reset" % (v, txt))
    elif reset_pub.get_subscription_count() == 0:
        log("POSE: %s (%s) - the pose node is not listening, could not reset" % (v, txt))
    else:
        from std_msgs.msg import String
        room0 = (d or {}).get("room")
        reset_pub.publish(String(data="home"))
        t = time.time()
        while time.time() - t < 20.0:
            chassis.pump(0.2)
            d2 = fresh(3.0)
            v2, _txt2 = rm.pose_verdict(d2, mm, deg)
            if v2 == "ok" and (d2 or {}).get("room") != room0:
                log("POSE: was %s (%s) - RESET to HOME here and learned the room (%s)" % (v, txt, (d2 or {}).get("room")))
                break
        else:
            log("POSE: was %s (%s) - reset to HOME, but the room was not learned in 20 s (keep the rover still)" % (v, txt))
    return True


def _warm_done(rc):
    """The warm client waits for OUT.rc; fpms-mission-busy reads DIR/busy."""
    if WARM["busy"]:
        try:
            os.remove(WARM["busy"])
        except OSError:
            pass
    if WARM["out"]:
        try:
            sys.stdout.flush()
            with open(WARM["out"] + ".rc.tmp", "w") as f:
                f.write("%s\n" % (rc if isinstance(rc, int) else 1))
            os.replace(WARM["out"] + ".rc.tmp", WARM["out"] + ".rc")
        except OSError:
            pass


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run", action="store_true", help="drive (default: plan only)")
    ap.add_argument("--firewall", action="store_true", help="two sprays (FIREWALL)")
    ap.add_argument("--no-spray", action="store_true", help="drive test: do everything except run the pump")
    ap.add_argument("--to-home", action="store_true", help="only drive back onto HOME and square up (no spray)")
    ap.add_argument("--warm", metavar="DIR", default=None, help="warm start: pre-load, wait for DIR/go")
    ap.add_argument("--target", choices=("M1", "M2"), default="M1",
                    help="M2 = the stripped M2 (step 2 part 3): find the tree live, then the same drive (default M1)")
    a, _unknown = ap.parse_known_args()
    if a.target == "M2":
        global TARGET, TARGET_KIND, M1, STANDOFF_MM
        STANDOFF_MM = float(os.environ.get("M2_FINAL_STANDOFF_MM", STANDOFF_MM))   # run-m2step: 390 (operator 11-28)
        if a.warm:
            print("--target M2 has no warm start (the warm service is M1's) - run it without --warm", flush=True)
            return 2
        import m2_finder
        TARGET, TARGET_KIND, M1 = "M2", "tree", m2_finder.M2_PRIOR

    T0 = [time.time()]                    # the log clock; a warm start restarts it at the go
    if a.run and os.environ.get("FPMS_AUTO_HOME") == "1":
        age = operator_stop_age()
        if age is not None:
            print("AUTO DRIVE HOME: the operator pressed STOP %.0f s ago - NOT moving" % age, flush=True)
            return 4

    def log(*args):
        msg = " ".join(str(x) for x in args)
        stamp = "%s %6.1fs " % (time.strftime("%H:%M:%S"), time.time() - T0[0])
        for line in msg.split("\n"):
            print(stamp + line, flush=True)

    rclpy.init()
    signal.signal(signal.SIGTERM, _sigterm_to_interrupt)
    node = R.RoverNode()
    chassis = R.Chassis(node, log=log)
    pose = PoseEstimator(heading_deg=G.HOME_HEADING_DEG)
    perc = R.Perception(node, pose, log=log)
    act = R.Actuators(node, log=log)
    armed = False
    went = not a.warm                     # a warm process that never took a go sends NOTHING on its way out
    try:
        if a.warm:
            from std_msgs.msg import String
            reset_pub = node.create_publisher(String, "/fpms/pose/reset", 5)
            req = warm_wait(a, chassis, log)
            went = True
            T0[0] = WARM["t_go"]
            args = [str(x) for x in (req.get("args") or [])]
            a.firewall, a.no_spray = "--firewall" in args, "--no-spray" in args
            node.warm_scans = True        # pre-flight + the first route use the scans held while standing still
            log("WARM START: go taken - pre-loaded M1%s, no start-up wait" % (" " + " ".join(args) if args else ""))
            if not warm_release(node, chassis, reset_pub, log):
                return 99
        log("PRE-FLIGHT")
        ok, notes = R.preflight(node, chassis, perc, log=log)
        if notes:
            log("  notes: %s" % "; ".join(notes))
        if not ok:
            log("PRE-FLIGHT FAILED - not driving.")
            return 1
        if notes and a.run:
            log("Pre-flight passed with notes - DRIVING ANYWAY (operator 2026-11-29: a warning never blocks the run).")
        if a.run and node.estop.blocking():
            log("E-STOP is latched (%s) - not driving" % node.estop.why())
            return 3
        m = M1Simple(node, chassis, pose, perc, act, log, a.run, no_spray=a.no_spray)
        if a.warm:
            m.warm_buf = chassis.buffered_scans(5)   # None if they went stale: then it waits for fresh ones
        if a.run:
            if not act.arm(True):
                return 1
            armed = True
        if a.to_home:
            return m.to_home()
        return m.mission(2 if a.firewall else 1, "FIREWALL" if a.firewall else TARGET)
    except KeyboardInterrupt:
        log("STOPPED (interrupted)")
        return 130
    finally:
        try:
            if went:
                chassis.stop()
            if armed:
                act.arm(False)
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    rc = 1
    try:
        rc = main()
    finally:
        _warm_done(rc)
    sys.exit(rc)
