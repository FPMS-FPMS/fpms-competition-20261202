#!/usr/bin/env python3
"""Apply the navigation fixes found by the first live run.

Three faults the real rover exposed that neither the offline tests nor the
simulation could:

1. Squaring up dragged the chassis 105mm sideways. A skid-steer turn on this
   rover is not in place over large angles, so face() alone cannot converge -
   turning fixes the heading and spoils the position.
2. The return leg used 32 turns. Turning around costs ~7 verified pulses and
   drags on every one of them.
3. A 170mm lookahead let pose noise swing the commanded bearing, so the rover
   turned when it should have driven.
"""
import io
import sys

P = sys.argv[1] if len(sys.argv) > 1 else "tools/fpms_nav2.py"
s = io.open(P, encoding="utf-8").read()
n = 0


def rep(a, b):
    global s, n
    if a not in s:
        raise SystemExit("PATTERN NOT FOUND:\n%s" % a[:200])
    s = s.replace(a, b, 1)
    n += 1


rep("GOAL_TOL_MM = 45.0\nLOOKAHEAD_MM = 170.0",
    "GOAL_TOL_MM = 45.0\n"
    "LOOKAHEAD_MM = 240.0      # a near carrot makes the commanded bearing\n"
    "                          # swing on pose noise, so the rover turns when\n"
    "                          # it should just drive")

rep("HEADING_TOL_DEG = 7.0      # inside this, drive rather than turn",
    "HEADING_TOL_DEG = 12.0     # inside this, drive rather than turn. Wide on\n"
    "                           # purpose: the path is replanned every step, so\n"
    "                           # a small heading error is absorbed by the next\n"
    "                           # step instead of ground out by extra turns.\n"
    "MAX_TURN_DEG = 180.0       # never command more than half a turn, ever\n"
    "REVERSE_IF_BEHIND_DEG = 115.0  # goal this far behind -> reverse, do not spin\n"
    "REAR_STOP_MM = 230.0")

rep('''def front_gap_mm(ranges_mm, cone_deg=FRONT_CONE_DEG):
    """Nearest return in the forward cone, straight off the raw buffer.

    Deliberately raw: phase6 learned the hard way (golden.py:2121) that the
    arena-filtered point list can delete the very thing you are about to hit.
    """
    best = 9999.0
    for d in range(-cone_deg, cone_deg + 1):
        v = ranges_mm[d % 360]
        if v and v > FL.MIN_RANGE_MM:
            best = min(best, float(v))
    return best''',
    '''def gap_mm(ranges_mm, centre_deg=0, cone_deg=FRONT_CONE_DEG):
    """Nearest return in a cone, straight off the raw buffer.

    Deliberately raw: phase6 learned the hard way (golden.py:2121) that the
    arena-filtered point list can delete the very thing you are about to hit.
    """
    best = 9999.0
    for d in range(centre_deg - cone_deg, centre_deg + cone_deg + 1):
        v = ranges_mm[d % 360]
        if v and v > FL.MIN_RANGE_MM:
            best = min(best, float(v))
    return best


def front_gap_mm(ranges_mm, cone_deg=FRONT_CONE_DEG):
    return gap_mm(ranges_mm, 0, cone_deg)


def rear_gap_mm(ranges_mm, cone_deg=FRONT_CONE_DEG):
    """The LiDAR sees all 360 degrees, so reversing is only blind if nobody
    looks (golden.py:2140)."""
    return gap_mm(ranges_mm, 180, cone_deg)''')

rep("                 log=None, lidar_offset=(0.0, 0.0), on_pose=None):",
    "                 log=None, lidar_offset=(0.0, 0.0), on_pose=None,\n"
    "                 pulse_back=None):")

rep("        self.pulse_forward = pulse_forward\n        self.pulse_turn = pulse_turn",
    "        self.pulse_forward = pulse_forward\n"
    "        self.pulse_turn = pulse_turn\n"
    "        # Reversing is what stops the rover turning around. A 180deg turn\n"
    "        # costs ~7 verified pulses and drags the chassis sideways on every\n"
    "        # one; backing up costs nothing extra and the rear is just as\n"
    "        # visible to a 360deg sensor.\n"
    "        self.pulse_back = pulse_back")

rep("        # ---- turn, if pointed the wrong way\n"
    "        if abs(err_deg) > HEADING_TOL_DEG:",
    '''        # ---- if the goal is behind us, back towards it instead of spinning
        rev_err = math.degrees(wrap(err - math.pi))
        if (self.pulse_back is not None
                and abs(err_deg) > REVERSE_IF_BEHIND_DEG
                and abs(rev_err) < abs(err_deg)):
            rgap = rear_gap_mm(fx["ranges"])
            out["rear_gap_mm"] = rgap
            if abs(rev_err) <= HEADING_TOL_DEG and rgap > REAR_STOP_MM:
                room = min(dist, MAX_STEP_MM, max(0.0, rgap - REAR_STOP_MM))
                if room >= 12.0:
                    ms = int(min(500.0, max(70.0,
                                            room / max(self.mm_per_ms, 1e-3))))
                    self._last_turn_sign = 0
                    self._turn_run = 0
                    self.pulse_back(ms)
                    time.sleep(SETTLE_S)
                    self.stats["drives"] += 1
                    out["moved"] = True
                    out["action"] = "reverse %.0fmm (%dms)" % (room, ms)
                    self._learn_drive(fx, ms)
                    return out
            # Not lined up to reverse yet. Turn onto the REVERSED bearing,
            # which is the short way round - turning onto the forward bearing
            # would be the long way and is the spinning we are removing.
            err_deg = rev_err

        # ---- turn, if pointed the wrong way
        if abs(err_deg) > HEADING_TOL_DEG:''')

rep("            want = max(-35.0, min(35.0, err_deg))\n"
    "            sign = 1 if want > 0 else -1",
    "            want = max(-MAX_TURN_DEG, min(MAX_TURN_DEG, err_deg))\n"
    "            want = max(-45.0, min(45.0, want))     # and per pulse\n"
    "            sign = 1 if want > 0 else -1")

rep("    # -- full run -----------------------------------------------------------",
    '''    def settle_at(self, goal_xy, face_deg, pos_tol=GOAL_TOL_MM, deg_tol=5.0,
                  max_rounds=10, keepouts=(), should_stop=None):
        """Reach a point AND a heading, alternating between the two.

        face() on its own is not enough, and the rover proved it: squaring up
        135deg dragged the chassis 105mm sideways and left it against the wall
        with the match quality down from 1.00 to 0.70. Turning fixes the
        heading and spoils the position; driving fixes the position and spoils
        the heading. Alternating them, each verified against the map,
        converges - either one alone does not.
        """
        for i in range(max_rounds):
            if should_stop and should_stop():
                return False, "stopped"
            fx = self.fix(win_mm=250.0, win_deg=60.0)
            if not fx.get("confident"):
                return False, "pose not trustworthy"
            pose = fx["pose"]
            derr = math.hypot(goal_xy[0] - pose[0], goal_xy[1] - pose[1])
            herr = math.degrees(wrap(math.radians(face_deg) - pose[2]))
            if derr <= pos_tol and abs(herr) <= deg_tol:
                return True, ("settled at (%.0f, %.0f) facing %.0f "
                              "(off %.0fmm, %+.1fdeg, %d rounds)"
                              % (pose[0], pose[1], face_deg, derr, herr, i))
            if derr > pos_tol:
                ok, note = self.goto(goal_xy, keepouts=keepouts, max_steps=25,
                                     should_stop=should_stop)
                if not ok:
                    return False, "could not re-reach the point: %s" % note
            else:
                fok, fnote = self.face(face_deg, tol_deg=deg_tol, max_pulses=5,
                                       should_stop=should_stop)
                if not fok and "stopped" in fnote:
                    return False, fnote
        return False, "could not settle on both position and heading"

    # -- full run -----------------------------------------------------------''')

rep('''                if face_deg is not None:
                    fok, fnote = self.face(face_deg, should_stop=should_stop)
                    self.log("NAV2 square up: %s" % fnote, "k" if fok else "w")
                    return True, "%s; %s" % (r["note"], fnote)''',
    '''                if face_deg is not None:
                    fok, fnote = self.settle_at(goal, face_deg,
                                                keepouts=keepouts,
                                                should_stop=should_stop)
                    self.log("NAV2 settle: %s" % fnote, "k" if fok else "w")
                    return True, "%s; %s" % (r["note"], fnote)''')

io.open(P, "w", encoding="utf-8").write(s)
print("applied %d edits to %s" % (n, P))
import ast
ast.parse(s)
print("syntax OK")
