#!/usr/bin/env python3
"""Offline test of Rover 2's StraightDrive (m2-flawless motion.py) on a fake chassis with a SIM CLOCK.
usage: test_nostall.py PKGDIR   (PKGDIR holds fpms_rover2/; prints one line per scenario)"""
import math, os, sys, tempfile, types
os.environ["HOME"] = tempfile.mkdtemp(prefix="r2nostall-")
sys.path.insert(0, sys.argv[1])
from fpms_rover2 import motion as M

class Clock:
    t = 1000.0
    def time(self): return self.t
    def sleep(self, s): self.t += s
CLK = Clock()
M.time = types.SimpleNamespace(time=CLK.time, sleep=CLK.sleep)

class Scan:
    def __init__(self, t):
        self.ranges = [float("inf")] * 360
        self.angle_min, self.angle_increment, self.range_max = -math.pi, 2 * math.pi / 360, 12.0
        self.header = types.SimpleNamespace(stamp=types.SimpleNamespace(sec=int(t), nanosec=int((t % 1) * 1e9)))

class Chassis:
    """speed mm/s = K * (|duty| - deadband) above the deadband; position capped at block_at (a wall); coast 0.15 s."""
    def __init__(self, deadband=15.0, K=9.0, block_at=None, dead_until=None):
        self.db, self.K, self.block, self.dead_until = deadband, K, block_at, dead_until
        self.pos, self.ref, self.cmd, self.duties = 0.0, 0.0, (0, 0), []
    def _speed(self):
        d = 0.5 * (abs(self.cmd[0]) + abs(self.cmd[1]))
        if self.dead_until is not None and CLK.t < self.dead_until:
            return 0.0
        return max(0.0, d - self.db) * self.K
    def pump(self, s):
        n = max(1, int(round(s / 0.01)))
        for _ in range(n):
            v = self._speed()
            if self.cmd == (0, 0):
                v = 0.0
            self.pos += v * 0.01
            if self.block is not None:
                self.pos = min(self.pos, self.block)
            CLK.t += 0.01
    def duty(self, l, r):
        self.cmd = (l, r); self.duties.append(0.5 * (abs(l) + abs(r)))
    def stop(self):
        if self.cmd != (0, 0):
            self.pos += self._speed() * 0.15            # coast
            if self.block is not None:
                self.pos = min(self.pos, self.block)
        self.cmd = (0, 0)
    def scan(self): return Scan(CLK.t)
    def reset_travel(self): self.ref = self.pos
    def travelled_mm(self): return self.pos - self.ref
    def reset_gyro(self): pass
    def gyro_integral_deg(self): return 0.0
    def ticks_ok(self): return True

class Scale:
    def __init__(self): self.scale = 1.0
    def correct(self, d): return d / self.scale
    def learn(self, w, l): return False
class Pose:
    def __init__(self): self.fwd, self.rev, self.heading, self.xy = Scale(), Scale(), 90.0, (0.0, 0.0)
    def apply_move(self, mm): pass

SC = {
    "normal_373":      dict(ch=dict(), mm=373),
    "crawl_373":       dict(ch=dict(deadband=25.5), mm=373),            # 20:24 tonight: ~5 mm/s at duty 26
    "very_crawl_373":  dict(ch=dict(deadband=27.0), mm=373),            # does not move at 26 at all
    "block_at_37":     dict(ch=dict(block_at=37.0), mm=373),            # a REAL block (wall) 37 mm in
    "bowl_stand_340":  dict(ch=dict(block_at=340.0), mm=373),           # the stand inside the last 60 mm = arrived
    "crawl_reverse":   dict(ch=dict(deadband=25.5), mm=150, rev=True),
    "dead_wheels_6s":  dict(ch=dict(dead_until=CLK.t + 6.0), mm=200),   # motor link glitch: no motion for 6 s
    "normal_short_45": dict(ch=dict(), mm=45),
}
for name, c in SC.items():
    CLK.t = 1000.0
    ch = Chassis(**c["ch"])
    if "dead_until" in c["ch"]:
        ch.dead_until = CLK.t + 6.0
    logs = []
    d = M.StraightDrive(ch, Pose(), log=logs.append)
    d.fwd_lead = d.rev_lead = 30.0
    t0 = CLK.t
    ok, moved, why = d.go(c["mm"], reverse=c.get("rev", False), label=name, no_obstacle_guard=True)
    print("%-16s ok=%-5s moved %5.0f of %3d  %5.1f s  max duty %4.1f  why: %s" % (
        name, ok, moved, c["mm"], CLK.t - t0, max(ch.duties or [0]), why))
    for l in logs:
        if "crawling" in l or "adding duty" in l or "extra duty" in l or "did not turn" in l:
            print("      " + l.strip())
