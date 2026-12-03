#!/usr/bin/env python3
"""Fix the orbit: drive when the goal is roughly ahead, not only when aligned.

WHAT THE ROVER DID
------------------
Asked to drive from (934,151) to HOME (842,157) it made 13 turns and ZERO
drives, drifting through (860,284), (777,287), (675,221) - a circle around the
goal - and gave up 143mm away.

WHY
---
Turning on this chassis is not in place. It arcs about a point roughly 143mm
from the sensor (the 4.5deg calibration turn shifted the centre 11.2mm, which
extrapolates to ~143mm radius). So a 27deg turn pulse drags the chassis 60-70mm
sideways - further than a whole drive step.

That creates a limit cycle. Turning changes the heading, but the drag moves the
rover around the goal, which changes the bearing TO the goal by about as much.
The heading error never falls inside the gate, so the drive branch never runs,
so the distance never closes.

THE FIX
-------
Stop requiring alignment before driving. Forward motion reduces the distance to
the goal for ANY heading error under 90 degrees, and the path is replanned every
step, so driving slightly off-axis is self-correcting - whereas turning to
perfection is self-defeating on a chassis that translates while it turns.

  - drive whenever the goal is within DRIVE_IF_WITHIN_DEG (35) of ahead
  - only turn when it is worse than that, and cap one pulse at 15 degrees so a
    single pulse cannot drag further than a drive step
  - after three turns with no drive, force a drive if the way is clear, which
    breaks any residual cycle by construction
"""
import io
import sys

P = sys.argv[1] if len(sys.argv) > 1 else "tools/fpms_nav2.py"
s = io.open(P, encoding="utf-8").read()
n = 0


def rep(a, b):
    global s, n
    if a not in s:
        raise SystemExit("PATTERN NOT FOUND:\n%s" % a[:160])
    s = s.replace(a, b, 1)
    n += 1


rep("MAX_TURN_DEG = 180.0       # never command more than half a turn, ever",
    "MAX_TURN_DEG = 180.0       # never command more than half a turn, ever\n"
    "MAX_TURN_PULSE_DEG = 15.0  # one pulse. The chassis arcs while it turns\n"
    "                           # (~143mm radius), so a big pulse drags further\n"
    "                           # sideways than a drive step moves forward.\n"
    "DRIVE_IF_WITHIN_DEG = 35.0 # drive when the goal is roughly ahead. Driving\n"
    "                           # closes distance for any error under 90deg and\n"
    "                           # the path is replanned every step; insisting on\n"
    "                           # alignment first is what made it orbit.\n"
    "FORCE_DRIVE_AFTER_TURNS = 3")

rep("        self._last_turn_sign = 0\n        self._turn_run = 0",
    "        self._last_turn_sign = 0\n"
    "        self._turn_run = 0\n"
    "        self._turns_since_drive = 0")

# the turn gate becomes a drive-first gate
rep("        # ---- turn, if pointed the wrong way\n"
    "        if abs(err_deg) > HEADING_TOL_DEG:",
    "        # ---- turn only if the goal is not even roughly ahead\n"
    "        forced = self._turns_since_drive >= FORCE_DRIVE_AFTER_TURNS\n"
    "        if abs(err_deg) > DRIVE_IF_WITHIN_DEG and not forced:")

rep("            want = max(-MAX_TURN_DEG, min(MAX_TURN_DEG, err_deg))\n"
    "            want = max(-45.0, min(45.0, want))     # and per pulse\n"
    "            sign = 1 if want > 0 else -1",
    "            want = max(-MAX_TURN_DEG, min(MAX_TURN_DEG, err_deg))\n"
    "            want = max(-MAX_TURN_PULSE_DEG, min(MAX_TURN_PULSE_DEG, want))\n"
    "            sign = 1 if want > 0 else -1")

rep('''                time.sleep(SETTLE_S)
                self.stats["turns"] += 1
                out["moved"] = True
                out["action"] = "turn %+.1fdeg (%dms)" % (want, ms)''',
    '''                time.sleep(SETTLE_S)
                self.stats["turns"] += 1
                self._turns_since_drive += 1
                out["moved"] = True
                out["action"] = "turn %+.1fdeg (%dms)" % (want, ms)''')

rep("        self._last_turn_sign = 0\n"
    "        self._turn_run = 0\n"
    "        self.pulse_forward(ms)",
    "        self._last_turn_sign = 0\n"
    "        self._turn_run = 0\n"
    "        self._turns_since_drive = 0\n"
    "        self.pulse_forward(ms)")

rep('''                    self._last_turn_sign = 0
                    self._turn_run = 0
                    self.pulse_back(ms)''',
    '''                    self._last_turn_sign = 0
                    self._turn_run = 0
                    self._turns_since_drive = 0
                    self.pulse_back(ms)''')

# face(): small pulses too, or it drags the rover across the arena
rep("            want = max(-45.0, min(45.0, err))\n"
    "            ms = int(min(MAX_TURN_MS, max(MIN_TURN_MS,\n"
    "                                          abs(want) / max(self.deg_per_ms, 1e-3))))",
    "            want = max(-MAX_TURN_PULSE_DEG, min(MAX_TURN_PULSE_DEG, err))\n"
    "            ms = int(min(MAX_TURN_MS, max(MIN_TURN_MS,\n"
    "                                          abs(want) / max(self.deg_per_ms, 1e-3))))")

io.open(P, "w", encoding="utf-8").write(s)
print("applied %d edits to %s" % (n, P))
import ast
ast.parse(s)
print("syntax OK")
