#!/usr/bin/env python3
"""
Closed-loop simulation of fpms_nav2. NO HARDWARE, NO MOTION.

Purpose: prove the control logic is right before the rover moves. The
failure this is built to catch is a heading SIGN error. This codebase uses an
unusual frame (theta 0 = +Y, clockwise-positive) and golden.py:1004 carries a
comment that contradicts the code; a sign slip there inverts every turn and is
exactly the class of fault that has ended previous sessions on this rover.

Method: take the real captured point cloud as the world. Ray-cast it to
synthesise a 360-bin scan from any pose. Drive a simulated chassis with a
motion model that is deliberately WRONG - 35% slower than assumed, turns 25%
weaker, and veers 1.5 degrees per pulse - plus noise. Open-loop execution
cannot survive that. If the navigator still arrives, the loop is genuinely
closing on measurement.

The one thing this cannot test is map staleness: the world and the map are the
same cloud here, so shadowing and scene change are not exercised. Those need
the real rover.
"""
import math
import json
import sys
import time

import numpy as np

sys.path.insert(0, "/home/ubuntu/nav/tools")
import fpms_localise as FL
import fpms_nav2 as NAV

ANCHOR = (842.5, 157.5, 0.0)
rng_np = np.random.default_rng(7)


# ------------------------------------------------------------------ world ---

class SimWorld:
    """Ray-casts a point cloud into a 360-bin range scan."""

    def __init__(self, cloud, extra_obstacles=()):
        pts = list(map(tuple, np.asarray(cloud)))
        for (ox, oy, orad) in extra_obstacles:
            for k in range(36):
                a = math.radians(k * 10.0)
                pts.append((ox + orad * math.cos(a), oy + orad * math.sin(a)))
        self.cloud = np.asarray(pts, dtype=np.float64)

    def scan(self, pose, noise_mm=4.0):
        x, y, t = pose
        c, s = math.cos(t), math.sin(t)
        dx = self.cloud[:, 0] - x
        dy = self.cloud[:, 1] - y
        px = c * dx - s * dy          # sensor frame: x right
        py = s * dx + c * dy          # y forward
        r = np.hypot(px, py)
        b = (np.degrees(np.arctan2(px, py)) + 360.0) % 360.0
        out = np.zeros(360)
        bins = b.astype(int) % 360
        keep = (r >= FL.MIN_RANGE_MM) & (r <= FL.MAX_RANGE_MM)
        for i in np.nonzero(keep)[0]:
            k = bins[i]
            if out[k] == 0 or r[i] < out[k]:
                out[k] = r[i]
        nz = out > 0
        out[nz] += rng_np.normal(0.0, noise_mm, size=nz.sum())
        return out


class SimChassis:
    """A rover whose real behaviour differs from what the navigator assumes."""

    SPEED_MM_PER_MS = 0.205 * 0.65     # 35% slower than the seed value
    TURN_DEG_PER_MS = 0.065 * 0.75     # 25% weaker than the seed value
    VEER_DEG_PER_PULSE = 1.5           # steady drift to one side
    # The real rover does NOT turn in place: it arcs about a point ~143mm to
    # one side (measured - a 4.5deg calibration turn shifted the sensor
    # 11.2mm). Modelling that here is what makes this simulation able to
    # reproduce the orbit that 13 turns / 0 drives produced on the floor.
    TURN_PIVOT_OFFSET_MM = 143.0

    def __init__(self, pose):
        self.pose = list(pose)
        self.log = []

    def forward(self, ms):
        d = self.SPEED_MM_PER_MS * ms * (1.0 + rng_np.normal(0, 0.06))
        self.pose[2] += math.radians(self.VEER_DEG_PER_PULSE
                                     + rng_np.normal(0, 0.4))
        self.pose[0] += d * math.sin(self.pose[2])
        self.pose[1] += d * math.cos(self.pose[2])
        self.log.append(("fwd", ms, d))

    def backward(self, ms):
        d = self.SPEED_MM_PER_MS * ms * (1.0 + rng_np.normal(0, 0.06))
        self.pose[2] -= math.radians(self.VEER_DEG_PER_PULSE
                                     + rng_np.normal(0, 0.4))
        self.pose[0] -= d * math.sin(self.pose[2])
        self.pose[1] -= d * math.cos(self.pose[2])
        self.log.append(("bwd", ms, -d))

    def turn(self, sign, ms):
        d = self.TURN_DEG_PER_MS * ms * (1.0 + rng_np.normal(0, 0.10))
        dth = math.radians(sign * d)
        off = (self.TURN_PIVOT_OFFSET_MM, 0.0)      # body frame, x = right

        def body_to_world(px, py, t):
            return (py * math.sin(t) + px * math.cos(t),
                    py * math.cos(t) - px * math.sin(t))

        t0 = self.pose[2]
        ox, oy = body_to_world(off[0], off[1], t0)
        pivx, pivy = self.pose[0] + ox, self.pose[1] + oy
        nx, ny = body_to_world(off[0], off[1], t0 + dth)
        self.pose[0] = pivx - nx
        self.pose[1] = pivy - ny
        self.pose[2] = t0 + dth
        self.log.append(("turn", sign * ms, sign * d))


def load_cloud(path):
    frames = []
    with open(path) as fh:
        for line in fh:
            line = line.strip()
            if line:
                frames.append(json.loads(line))
    return FL.build_map([(frames, ANCHOR)])


# ------------------------------------------------------------------ tests ---

def run_case(name, cloud, start, goal, extra_obs=(), keepouts=()):
    print("\n--- %s" % name)
    print("    start (%.0f, %.0f, %+.0fdeg)  goal (%.0f, %.0f)"
          % (start[0], start[1], math.degrees(start[2]), goal[0], goal[1]))
    world = SimWorld(cloud, extra_obs)
    chassis = SimChassis(start)
    lm = NAV.LiveMap(cloud)

    def get_scan():
        return world.scan(tuple(chassis.pose))

    nav = NAV.Navigator(lm, get_scan, chassis.forward,
                        lambda s, ms: chassis.turn(s, ms),
                        log=lambda m, t="i": None,
                        pulse_back=chassis.backward)
    nav.grow_map = False          # world == map here; growth proves nothing
    nav.pose = start

    t0 = time.time()
    ok, note = nav.goto(goal, keepouts=keepouts, max_steps=90)
    dt = time.time() - t0

    tx, ty = chassis.pose[0], chassis.pose[1]
    err = math.hypot(tx - goal[0], ty - goal[1])
    est = nav.pose or (0, 0, 0)
    est_err = math.hypot(est[0] - tx, est[1] - ty)
    print("    result: %s (%s)" % ("ARRIVED" if ok else "FAILED", note))
    print("    true final  (%.0f, %.0f)   distance from goal %.0fmm" % (tx, ty, err))
    print("    estimate    (%.0f, %.0f)   estimator error    %.0fmm" % (est[0], est[1], est_err))
    print("    steps %d (turns %d, drives %d)  learned %.3f mm/ms, %.3f deg/ms"
          % (nav.stats["steps"], nav.stats["turns"], nav.stats["drives"],
             nav.mm_per_ms, nav.deg_per_ms))
    print("    sim wall time %.1fs" % dt)
    good = ok and err < 90.0 and est_err < 60.0
    print("    verdict: %s" % ("PASS" if good else "FAIL"))
    return good


def open_loop_control(cloud, start, goal):
    """What phase6 does: work out the move once, execute it blind."""
    chassis = SimChassis(start)
    brg = math.atan2(goal[0] - start[0], goal[1] - start[1])
    turn_deg = math.degrees(NAV.wrap(brg - start[2]))
    dist = math.hypot(goal[0] - start[0], goal[1] - start[1])
    # planned with the SEED model, exactly as an open-loop script would
    chassis.turn(1 if turn_deg > 0 else -1, abs(turn_deg) / 0.065)
    remaining = dist
    while remaining > 0:
        seg = min(remaining, 200.0)
        chassis.forward(seg / 0.205)
        remaining -= seg
    return math.hypot(chassis.pose[0] - goal[0], chassis.pose[1] - goal[1])


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "/home/ubuntu/nav/data/scan_pose0.jsonl"
    cloud = load_cloud(path)
    print("world cloud: %d points" % len(cloud))
    print("simulated chassis is deliberately mismodelled: %.0f%% speed, "
          "%.0f%% turn rate, %+.1fdeg veer per pulse"
          % (100 * SimChassis.SPEED_MM_PER_MS / 0.205,
             100 * SimChassis.TURN_DEG_PER_MS / 0.065,
             SimChassis.VEER_DEG_PER_PULSE))

    results = []

    # A short move, to check the sign of everything first.
    results.append(run_case(
        "A. short hop forward (sign check)", cloud,
        (842.5, 157.5, 0.0), (842.5, 500.0)))

    # A move that needs a real turn - a sign error shows up instantly here.
    results.append(run_case(
        "B. move left across the arena", cloud,
        (842.5, 157.5, 0.0), (300.0, 500.0)))

    # The actual mission leg: HOME -> M2 (golden.py:1588-1592).
    results.append(run_case(
        "C. HOME -> M2 (the real outbound leg)", cloud,
        (842.5, 157.5, 0.0), (880.0, 1075.0)))

    # And back, which is where phase6 fails today.
    results.append(run_case(
        "D. M2 -> HOME (the return that fails today)", cloud,
        (880.0, 1075.0, math.radians(10.0)), (842.5, 157.5)))

    # With something in the way that is NOT in the plan.
    results.append(run_case(
        "E. HOME -> M2 around an unplanned obstacle", cloud,
        (842.5, 157.5, 0.0), (880.0, 1075.0),
        extra_obs=[(830.0, 600.0, 90.0)]))

    # The goal directly BEHIND the rover. Before the fix this cost ~14 turn
    # pulses and dragged the chassis; it should now reverse instead.
    results.append(run_case(
        "F. goal directly behind (reverse, do not spin)", cloud,
        (842.5, 700.0, 0.0), (842.5, 300.0)))

    # Baseline: the same leg driven open loop, for comparison.
    print("\n--- BASELINE: leg C driven OPEN LOOP (phase6's method)")
    ol = open_loop_control(cloud, (842.5, 157.5, 0.0), (880.0, 1075.0))
    print("    open-loop final error: %.0fmm from the goal" % ol)
    print("    (this is what the same mismodelled chassis does with no feedback)")

    n_pass = sum(1 for r in results if r)
    print("\n==== %d/%d cases PASS ====" % (n_pass, len(results)))
    return 0 if n_pass == len(results) else 2


if __name__ == "__main__":
    sys.exit(main())
