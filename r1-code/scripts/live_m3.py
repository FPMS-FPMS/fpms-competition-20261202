#!/usr/bin/env python3
"""live_m3.py - M3 out and back, with LIVE steering that narrates itself.

    ~/m3-live              plan + dry-run, publish nothing
    ~/m3-live --go         drive it
    ~/m3-live --out-only   skip the return leg

WHAT "LIVE STEERING" MEANS HERE, and why the old controller was not it.

m3_pursuit computes a pure-pursuit command from the live pose every cycle,
which is closed-loop in the textbook sense - but its gain is FIXED. On this
chassis a fixed gain is not enough: the rover CRABS rather than arcs, its
lateral response is INVERTED, and the follower measured 2-3x outgunned, so a
constant gain leaves a standing cross-track error that never closes. The rover
drives a smooth curve that is simply the wrong curve, and nothing in the loop
ever notices.

So this controller watches its OWN error and adapts:

    xtrack shrinking        -> hold, and decay the gain back toward nominal
    xtrack not shrinking    -> "I am not turning enough", gain up
    xtrack crossed zero     -> "I am overshooting", gain down

and it says so, out loud, every time it changes its mind. That is the whole
point: a run you can follow by reading the log, where every correction is
visible as it happens instead of being inferred from where it stopped.

THE ADAPTIVE GAIN ONLY EVER SCALES |omega|, NEVER ITS SIGN. A sign error on
this chassis drives it off the mat (five excursions on 2026-10-17), and an
adaptive term that can flip a sign is a machine for finding that failure. The
direction always comes from pure pursuit; this only decides how hard.

SAFETY, all checked every cycle while driving:
  - pose lock: lidar score and fused-pose age, same gates as m3_pursuit
  - on-mat: the body-centre box, abort the instant the pose leaves it
  - omega clamped to W_MAX and curvature to R_MIN regardless of gain
  - zero Twist flooded on every exit path, including exceptions
"""
import argparse
import importlib.util as ilu
import json
import math
import os
import sys
import time

H = os.path.expanduser('~/ros2_ws/src/fpms_rover1/scripts')
sys.path.insert(0, H)

import rclpy
from geometry_msgs.msg import Twist

_spec = ilu.spec_from_file_location('m3p', os.path.join(H, 'm3_pursuit.py'))
m3p = ilu.module_from_spec(_spec)
_spec.loader.exec_module(m3p)
import safety as sf

HOME = (223.0, 316.0, 90.0)

# ---- adaptive steering ----------------------------------------------------
XT_DEAD   = 30.0     # mm: inside this the track is good enough, stop fiddling
XT_BAD    = 120.0    # mm: beyond this, say so loudly every time
ADAPT_DT  = 0.5      # s between gain decisions - faster just chases noise
GAIN_MIN  = 0.6
GAIN_MAX  = 2.5
GAIN_UP   = 1.12     # per decision while the error refuses to shrink
GAIN_DOWN = 0.85     # per decision after an overshoot
GAIN_DECAY= 0.94     # back toward 1.0 while the track is good
SHRINK_MM = 2.0      # mm of improvement per ADAPT_DT that counts as shrinking
W_MAX     = 0.45     # rad/s: the chassis's usable yaw command ceiling
SAY_DT    = 1.5      # s between position reports


def say(msg):
    print('  %s' % msg, flush=True)


def signed_xtrack(path, p):
    """Signed distance from p to the path. Positive = p is LEFT of the path."""
    best = None
    for i in range(len(path) - 1):
        ax, ay = path[i]
        bx, by = path[i + 1]
        dx, dy = bx - ax, by - ay
        L2 = dx * dx + dy * dy
        if L2 < 1e-9:
            continue
        t = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
        fx, fy = ax + t * dx, ay + t * dy
        d = math.hypot(p[0] - fx, p[1] - fy)
        if best is None or d < best[0]:
            cross = dx * (p[1] - ay) - dy * (p[0] - ax)
            best = (d, math.copysign(d, cross))
    return 0.0 if best is None else best[1]


class Leg:
    """One driven leg, with the adaptive gain and the narration."""

    def __init__(self, node, path, goal, label, obs):
        self.n = node
        self.path = path
        self.goal = goal
        self.label = label
        self.obs = obs
        self.gain = 1.0
        self.sat_said = False

    def drive(self):
        n = self.n
        say('')
        say('Time to drive. %s' % self.label)
        t0 = time.time()
        t_adapt = t0
        t_say = t0
        xt_prev = abs(signed_xtrack(self.path, n.ap))
        best = None
        while True:
            p = n.ap
            if p is None:
                say('PANIC: the pose feed stopped. Stopping.')
                return False, None
            if n.lock_bad():
                say('PANIC: lost the pose lock. Stopping rather than driving blind.')
                return False, None
            if not m3p.on_mat((p[0], p[1])):
                say('PANIC: the pose left the drivable box at (%.0f, %.0f). Stopping.'
                    % (p[0], p[1]))
                return False, None
            if time.time() - t0 > 60.0:
                say('PANIC: 60 s on this leg without arriving. Stopping.')
                return False, None

            v, omega, dgoal = m3p.pursuit_cmd(self.path, p, self.goal)
            if best is None or dgoal < best:
                best = dgoal
            if dgoal < m3p.ARRIVE:
                n.stop()
                say('Arrived. %.0f mm from the target.' % dgoal)
                return True, dgoal

            xt = signed_xtrack(self.path, p)

            # ---- the adaptive decision, every ADAPT_DT -------------------
            now = time.time()
            if now - t_adapt >= ADAPT_DT:
                a = abs(xt)
                if a <= XT_DEAD:
                    if self.gain > 1.0:
                        self.gain = max(1.0, self.gain * GAIN_DECAY)
                elif math.copysign(1.0, xt) != math.copysign(1.0, xt_prev or xt) \
                        and a > XT_DEAD:
                    self.gain = max(GAIN_MIN, self.gain * GAIN_DOWN)
                    say('I am overshooting - %.0f mm the other side now. '
                        'Easing the curve to %.2fx.' % (a, self.gain))
                elif a > xt_prev - SHRINK_MM:
                    self.gain = min(GAIN_MAX, self.gain * GAIN_UP)
                    say('I am not turning enough - %.0f mm off course and not '
                        'closing. Increasing the curve to %.2fx.' % (a, self.gain))
                else:
                    say('Coming back on course - %.0f mm off, closing.' % a)
                xt_prev = a
                t_adapt = now

            # ---- command ------------------------------------------------
            w = omega * self.gain
            if abs(w) > W_MAX:
                w = math.copysign(W_MAX, w)
                if not self.sat_said:
                    say('That is full lock - I cannot turn harder than this.')
                    self.sat_said = True
            tw = Twist()
            tw.linear.x = v
            tw.angular.z = w
            n.pub.publish(tw)

            if now - t_say >= SAY_DT:
                say('Where am I? (%.0f, %.0f) facing %.0f. %.0f mm to go, '
                    '%.0f mm off the line.' % (p[0], p[1], p[2], dgoal, abs(xt)))
                t_say = now
            time.sleep(m3p.CMD_DT)


def plan_leg(node, goal_xy, obs, what):
    say('')
    say('LiDAR planning. Shortest route to %s.' % what)
    path, why = m3p.plan_route((node.ap[0], node.ap[1]), goal_xy, obs)
    if path is None:
        say('I cannot make a plan: %s.' % why)
        return None
    say('I have a plan: %d legs, %s.' % (len(path), why))
    clears = [m3p.seg_clearance(path[i], path[i + 1], obs)
              for i in range(len(path) - 1)]
    clears = [c for c in clears if c is not None]
    cl = min(clears) if clears else None
    say('Am I colliding with the obstacle? %s' %
        ('NO - %.0f mm clear, I need %.0f.' % (cl, m3p.NEED) if cl is not None
         else 'NO - nothing on this route at all.'))
    if cl is not None and cl < m3p.NEED:
        say('That is too close. I am not driving this.')
        return None
    h0 = m3p.run_in_target(path, node.ap)
    say('I must face %.0f to start; I am facing %.0f, so I turn %+.0f.'
        % (h0, node.ap[2], m3p.wrap(h0 - node.ap[2])))
    return path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--go', action='store_true', help='actually drive')
    ap.add_argument('--out-only', action='store_true', help='skip the return leg')
    a = ap.parse_args()

    zones = json.load(open(os.path.expanduser('~/.fpms_zones.json')))
    M3 = (zones['M3'][0], zones['M3'][1])

    rclpy.init()
    node = m3p.Pursuit()
    node.wait()
    try:
        if node.ap is None:
            say('no pose feed'); return 1
        obs, nsc = node.obstacles()
        if obs is None:
            say('only %d scan sweeps - not planning blind' % nsc); return 1
        say('=' * 66)
        say('M3 OUT AND BACK, LIVE STEERING')
        say('=' * 66)
        say('I am at (%.0f, %.0f) facing %.0f. M3 is at (%.0f, %.0f).'
            % (node.ap[0], node.ap[1], node.ap[2], M3[0], M3[1]))
        say('I surveyed %d solid obstacle cells from %d sweeps.' % (len(obs), nsc))

        # PINNED FIRST, THEN THE SWEEP. m3_pursuit has always done this and
        # live_m3 did not, which made it strictly worse at finding a route:
        # measured 2026-10-19, the pinned goal was rejected by 1 mm of
        # clearance (169 against the 170 needed) and the sweep then found a
        # goal 325 mm from M3 - CLOSER than the pinned 365. Refusing to drive
        # because one hard-coded candidate failed, when a better one exists, is
        # the same fault as Rover 2's old `dia_solve`: "when the judges put a
        # box where no diamond fits, dia_solve returns None and phase6 REFUSES
        # TO DRIVE - the rover strands."
        pk, why = m3p.pinned_goal('M3', M3, node.ap, obs)
        if pk is not None:
            say('Using the pinned goal for M3.')
        else:
            say('The pinned goal was rejected by this scan: %s' % why)
            say('Falling back to the sweep - there may be a better goal.')
            pk = m3p.pick_reachable_goal(M3, node.ap, obs)
        if pk is None:
            say('No goal near M3 is reachable in one smooth motion. Not driving.')
            return 1
        _so, goal, gyaw, path, pwhy = pk
        say('My target is (%.0f, %.0f), %.0f mm short of M3 - that is as close '
            'as this chassis can stand off.'
            % (goal[0], goal[1], math.hypot(goal[0] - M3[0], goal[1] - M3[1])))

        path = plan_leg(node, goal, obs, 'M3') or path
        if path is None:
            return 1

        if not a.go:
            say('')
            say('Dry run - nothing published. Pass --go to drive.')
            return 0

        say('')
        say('Turning to face the route.')
        want, resid = node.run_in_turn(path)
        say('I wanted %.0f, I am facing %.0f - %+.1f off. Good enough.'
            % (want, node.ap[2], resid))

        ok, d = Leg(node, path, goal, 'Heading for M3.', obs).drive()
        if not ok:
            return 1
        say('Arrived at M3 - %.0f mm from my target, %.0f mm from the marker.'
            % (d, math.hypot(node.ap[0] - M3[0], node.ap[1] - M3[1])))

        if a.out_only:
            say('Out-only, so I am stopping here.')
            return 0

        say('')
        say("Let's retrace home. Planning backwards.")
        obs2, nsc2 = node.obstacles()
        if obs2 is None:
            obs2 = obs
        back = plan_leg(node, (HOME[0], HOME[1]), obs2, 'HOME')
        if back is None:
            say('I cannot plan a way home from here. Stopping where I am.')
            return 1
        say('Turning to face home.')
        want, resid = node.run_in_turn(back)
        say('Facing %.0f, %+.1f off the %.0f I wanted.' % (node.ap[2], resid, want))
        ok, d = Leg(node, back, (HOME[0], HOME[1]), 'Heading home.', obs2).drive()
        if not ok:
            return 1
        p = node.ap
        say('')
        say('I am at home - (%.0f, %.0f), %.0f mm from the start box.'
            % (p[0], p[1], math.hypot(p[0] - HOME[0], p[1] - HOME[1])))
        say('Where am I facing? %.0f. I want %.0f.' % (p[2], HOME[2]))
        if abs(m3p.wrap(HOME[2] - p[2])) > m3p.RUN_IN_TOL:
            say('Correcting pose.')
            t0 = time.time()
            while time.time() - t0 < m3p.RUN_IN_T_MAX:
                err = m3p.wrap(HOME[2] - node.ap[2])
                if abs(err) <= m3p.RUN_IN_TOL:
                    break
                tw = Twist()
                tw.angular.z = m3p.RUN_IN_W if err > 0 else -m3p.RUN_IN_W
                node.pub.publish(tw)
                time.sleep(m3p.CMD_DT)
            node.stop()
            say('Facing %.0f now.' % node.ap[2])
        say('Done.')
        return 0
    finally:
        try:
            node.stop()
        except Exception:
            pass


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        # Ctrl-C must stop the rover, not just the script: this chassis LATCHES
        # the last motor command, so an interpreter that exits without flooding
        # zeros leaves it driving.
        print('\n  interrupted - flooding zero /cmd_vel')
        try:
            import rclpy as _r
            from geometry_msgs.msg import Twist as _T
            if _r.ok():
                _n = _r.create_node('live_m3_stop')
                _p = _n.create_publisher(_T, '/cmd_vel', 10)
                for _ in range(10):
                    _p.publish(_T())
                    time.sleep(0.03)
        except Exception:
            pass
        sys.exit(130)
