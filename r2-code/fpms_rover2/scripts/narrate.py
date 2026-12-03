#!/usr/bin/env python3
"""Pass a mission log through untouched, and add the rover's own voice.

    ~/run-m1 --go 2>&1 | python3 -u scripts/narrate.py

Every original line is printed exactly as it came, so nothing in the log is
lost or reworded. When a line matches a known moment, a first-person line is
added after it, prefixed with ROVER>. It reads the log from OUTSIDE, so the
proven M2 modules are not edited to get a voice. First match wins; the same
sentence is never repeated back to back.
"""
import re
import sys

P = "ROVER> "

RULES = [
    # --- starting up -------------------------------------------------------
    (r"ESTOP\s+LATCHED|/estop is latched", "My emergency stop is on. Someone needs to clear it before I can move."),
    (r"^.{0,24}PRE-FLIGHT$", "Running my pre-flight checks..."),
    (r"estop\s+clear", "Emergency stop is clear."),
    (r"lidar\s+(\d+) usable returns", "My LiDAR is awake - {0} points around me."),
    (r"camera live", "Camera is on."),
    (r"PRE-FLIGHT OK|^.{0,24}PLAN$", "All systems go. Working out my route..."),
    (r"PRE-FLIGHT FAILED", "Pre-flight failed. I'm staying put."),
    # --- M1 SIMPLE (scripts/m1_simple.py, 2026-12-02) ------------------------
    (r"M1 SIMPLE: start", "M1 mission starting - I'll find my way to M1, spray it, and come back to where I started."),
    (r"TO M1 ROUTE 1: SHORTEST PATH .*?(\d+) straight leg", "Route found - {0} straight legs to M1."),
    (r"DOCK: M1 pot at", "I can see M1's pot. Closing in."),
    (r"DOCK: pot not seen", "I can't see the pot clearly - spraying from here."),
    (r"NOT SPRAYING: (\d+) mm from M1", "I couldn't get close enough to M1 to spray. Coming back."),
    (r"RETURN to the start", "Spraying done. Backing my way to where I started."),
    (r"PARK: square up", "Parking - squaring up where I started."),
    (r"FIREWALL DONE: sprayed True, back at the start", "Firewall done! I'm back where I started."),
    # --- M1 (scripts/m1_run.py) --------------------------------------------
    (r"1\. BOX: M1 ([+-][\d.]+) deg (\d+) mm", "I'm in the box. I can see M1 {0} degrees to my left, about {1} mm away."),
    (r"2\. AIM: turn ([+-][\d.]+)", "Plan: turn {0} degrees toward M1, a little wide so I miss the box."),
    (r"^.{0,24}2\. AIM$", "Turning left toward M1..."),
    (r"M1 ([+-][\d.]+) deg (\d+) mm \| obstacle (\d+) mm off", "Locked on M1. The obstacle is {2} mm off my path - plenty of room."),
    (r"^.{0,24}3\. FORWARD$", "Rolling forward to M1..."),
    (r"body gap to M1: (\d+) mm", "Stopped {0} mm from M1. Close enough to spray."),
    (r"^.{0,24}4\. SPRAY$", "Spraying M1!"),
    (r"^.{0,24}5\. REVERSE$", "Backing out the way I came..."),
    (r"backed (\d+) mm \(completed\)", "Backed out {0} mm. Now let me face forward again."),
    (r"^.{0,24}6\. SQUARE on M1", "Correcting my heading, using M1 as my landmark..."),
    (r"\(plan only", "That's my plan. I haven't moved an inch."),
    (r"M1 DONE: sprayed True, back at the start", "Mission accomplished! I'm back in the box."),
    (r"FIREWALL DONE: sprayed True, back at the start", "Firewall laid - I'm back in the box."),
    (r"FIREWALL DONE: sprayed (True|False), return stopped", "I stopped on the way back - I am NOT home."),
    (r"FIREWALL DONE: sprayed False", "I came back, but the spray did not start."),
    (r"M1 DONE: sprayed (True|False), return stopped", "I stopped on the way back - I am NOT home."),
    (r"M1 DONE: sprayed False", "I didn't spray M1."),
    (r"LOST M1", "I've lost sight of M1 - stopping rather than guessing."),
    (r"RANGE FIX: (\d+) mm too far back", "I went {0} mm too far - creeping forward to my spot."),
    (r"RANGE FIX: (\d+) mm short", "I'm {0} mm short - backing a little more."),
    # --- water refill (scripts/water_refill.py), S4 since 2026-10-01 --------
    (r"^\S+\s+\S+\s+0\. S4 up before moving", "Water refill - raising my arm first."),
    (r"^\S+\s+\S+\s+1\. turn 90 LEFT", "Turning left toward the water..."),
    (r"^\S+\s+\S+\s+2\. forward (\d+)mm", "Driving {0} mm to the water..."),
    (r"^\S+\s+\S+\s+3\. S4 down", "Lowering my arm into the water."),
    (r"^\S+\s+\S+\s+4\. refill", "Refilling my tank..."),
    (r"^\S+\s+\S+\s+5\. S4 up", "Arm up. Backing away from the water."),
    (r"^\S+\s+\S+\s+7\. turn 90 RIGHT", "Turning to face forward again."),
    # --- M2 SMART (scripts/m2_smart.py) -------------------------------------
    (r"M2 SMART:", "M2 smart mission - I'll re-plan on the move, and pick my own way home."),
    (r"SENSES: battery ([\d.]+) V \((\w+)\)", "Battery {0} volts - {1}."),
    (r"DASHBOARD: pose reset to HOME", "Telling the dashboard I'm at home, so the map lines up."),
    (r"POWER: .*reverse top speed (\d+)%", "I'll reverse at up to {0} percent power when the way is clear."),
    (r"POSE FIX from dashboard: moved (\d+) mm", "Checked my position against the dashboard map - corrected by {0} mm."),
    (r"RETRACE to HOME", "Heading for home..."),
    (r"RETRACE to waypoint", "Retracing to my next waypoint..."),
    (r"REROUTE: the way to .* is blocked", "That way's blocked. Looking for another way home..."),
    (r"REROUTE: taking the clear line", "Found a clear line - taking it."),
    (r"ADAPT: attempt 2", "That didn't work - I'm back at the start. Trying again with a fresh look."),
    (r"re-planning BEFORE driving", "My position was off - re-planning before I go on."),
    (r"HOME CHECK \d+: dashboard says .* - (\d+) mm from HOME", "The dashboard map says I'm {0} mm from home."),
    (r"HOME FIX: backing (\d+) mm", "Backing {0} mm to get exactly home."),
    (r"HOME FIX: forward (\d+) mm", "Rolling {0} mm to get exactly home."),
    (r"NUDGE \d+: HOME is ([+-]\d+) mm ahead", "Final nudge - home is {0} mm ahead of me."),
    (r"FINAL \(dashboard\): .* (\d+) mm from HOME", "The dashboard map puts me {0} mm from home."),
    (r"POSE RESET: dashboard map set to HOME", "Mission over - resetting my map position to home."),
    (r"dashboard and my own tracking disagree", "The dashboard map has drifted - I'll trust where I am and reset the map."),
    (r"REROUTE FAILED", "No clear way home right now. Stopping safely."),
    (r"re-?plan", "The obstacle moved - re-planning my route."),
    # --- M2 step by step (scripts/m2_run.py): proven outbound + retrace ----
    (r"M2 STEP BY STEP", "M2 mission starting - I'll drive to M2, spray, and retrace my path home."),
    (r"OUTBOUND DONE: sprayed True", "Spraying done. Now retracing my path home."),
    (r"OUTBOUND DONE: sprayed False", "I couldn't spray M2. Heading home anyway."),
    (r"UNDOCK: straight back", "Backing straight out from M2 first, to get room to turn..."),
    (r"RETRACE leg (\d+): rear toward", "Turning my tail back along the way I came..."),
    (r"RETRACE leg (\d+): reversing (\d+) mm", "Retracing my path - backing up {1} mm..."),
    (r"PATH BEHIND BLOCKED", "Someone's behind me - I'll wait for them to move."),
    (r"path clear - carrying on", "Path's clear. Carrying on home."),
    (r"M2 DONE: sprayed True, back home YES .*?(\d+) mm from HOME", "@m2ok"),
    (r"M2 DONE: .*?(\d+) mm from HOME", "@m2bad"),
    # --- M2 (run_mission.py) -----------------------------------------------
    (r"TURN 1\s+([+-][\d.]+) deg", "My route: first turn {0} degrees."),
    (r"LiDAR SEES IT", "I see the target zone."),
    (r"landmark fix: moved (\d+)mm", "Correcting position - I was {0} mm off. Fixed."),
    (r"two-landmark fix", "Correcting position using two landmarks."),
    (r"camera .*SEES SOMETHING ELSE", "My camera isn't sure what that is. Trusting my LiDAR."),
    (r"DOCK: (\d+)mm from (\S+)", "Docked {0} mm from {1}."),
    (r"full stop, settled", "Holding perfectly still..."),
    (r"NOT SPRAYING", "Still moving - I won't spray until I'm steady."),
    (r"BACK OFF until the obstacle", "Backing away from the obstacle..."),
    (r"LOOK AT (\S+)", "Turning to look at {0}..."),
    (r"now swinging LEFT to point the rear at HOME", "Swinging round so my tail points home."),
    (r"BACK (\d+)mm", "Reversing {0} mm toward home..."),
    (r"SQUARE UP to", "Squaring up to face forward."),
    (r"finished at .* (\d+)mm from HOME", "@home"),
    (r"REACHED THE TARGET AND SPRAYED", "@verdict"),
    (r"SPRAYED, but did not get home", "I sprayed the target, but I couldn't make it all the way home."),
    # --- shared ------------------------------------------------------------
    (r"SPRAY (\d+)ms", "Spraying now!"),
    (r"waterd: .*'ok': True", "Water's going out."),
    (r"spray done|sprayed: True", "Done spraying."),
    (r"(\S[^:]*): heading ([+-][\d.]+) -> ([+-][\d.]+)\s+\(turn ([+-][\d.]+) deg\)", "@turn"),
    (r"(\S.*?) (forward|back) (\d+)mm \(wheel", "@drive"),
    (r"coast was (\d+)mm", None),
    (r"object (\d+)mm away - too close", "Tight squeeze here - taking it in small steps."),
    (r"ABORT|TURN STOPPED|STOPPED EARLY|stopping before contact", "Too close to something. Stopping to be safe."),
    (r"SAFETY FLOOR", "Something's right behind me. I'm stopping."),
]
RULES = [(re.compile(p), s) for p, s in RULES]


HOME_OK_MM = 60          # "home" only if it really is. 2026-09-30 the narrator
                         # said "I'm home" and "Mission accomplished" for a run
                         # that stopped 340 mm short - it believed any distance.
state = {"home_mm": None, "done": False}


def speak(line):
    for rx, say in RULES:
        m = rx.search(line)
        if not m:
            continue
        if say is None:
            return None
        g = m.groups()
        if say == "@turn":
            d = float(g[3])
            if abs(d) < 1.0:
                return None
            return "Turning %s %.0f degrees..." % ("left" if d > 0 else "right", abs(d))
        if say == "@home":
            mm = int(g[0]); state["home_mm"] = mm
            return ("I'm home - %d mm from the mark." % mm if mm <= HOME_OK_MM
                    else "I stopped %d mm short of home - something was in my way." % mm)
        if say == "@m2ok":
            state["done"] = True
            return "Mission accomplished! M2 sprayed and I'm home - %s mm from the mark." % g[0]
        if say == "@m2bad":
            state["done"] = True
            return "Mission incomplete - I stopped %s mm from home." % g[0]
        if say == "@verdict":
            state["done"] = True
            mm = state["home_mm"]
            if mm is not None and mm > HOME_OK_MM:
                return "Target sprayed - but I did NOT make it home (%d mm short). Mission incomplete." % mm
            return "Mission accomplished! Target sprayed and I'm home."
        if say == "@drive":
            return ("Rolling forward %s mm..." if g[1] == "forward" else "Backing up %s mm...") % g[2]
        try:
            return say.format(*g)
        except Exception:
            return say
    return None


# ---------------------------------------------------------------- PROBLEMS
# Operator 2026-09-30: "all these errors ... should display on screen, so we
# know what the issue is and suggestions how to solve it". Each known failure
# becomes one line  "PROBLEM> <what happened> || FIX> <what to do>"  which
# the Cortex map + Mission tabs show as a red banner. First match wins.
PROBLEMS = [
    # 2026-10-26: three runs ended "mission stopped: bridge DISARMED" - the refusal
    # that really stopped them had no rule here, so the banner showed the LAST line.
    (r"LIDAR BLOCKED: (.*?) - something",
     "Something is right in front of my LiDAR ({0}), so I can't see ahead.",
     "Look at the front of the scanner: the spray tube, its arm or a cable has moved in front of it. Move it clear (nothing within 15 cm of the scanner), then run again."),
    (r"line is not clear, even with \d+ deg more|after the turn: .*NOT driving",
     "My way to M1 is blocked - I couldn't find a clear line past the obstacle.",
     "Check nothing new is between me and M1 (the box, a bag, feet). Move it at least 30 cm off my line, put me on HOME and run again."),
    (r"CAMERA: a PERSON ahead",
     "Someone was right at M1, so I didn't spray.",
     "Stand back at least 1 m from M1 while I arrive, then run again."),
    (r"could not name M1 .* and the live pose",
     "I couldn't confirm I was at M1, so I didn't spray.",
     "Make sure I start on HOME facing forward and press 'Reset Pose (at HOME)', then run again."),
    (r"LIVE POSE LOST|no recent scan fix|NO VENUE FILE",
     "I lost track of where I am in the room.",
     "Put me on HOME facing forward, press 'Reset Pose (at HOME)', keep me still 5 s, then run again."),
    (r"M1 not found on the front-left",
     "I can't see the M1 plant from where I am.",
     "Put me in the HOME box facing forward. Make sure nobody is standing between me and the M1 plant or next to it - step back 1 m. Press 'M1 plan' to check I can see it, then Run M1."),
    (r"lost M1 (after the turn|after the approach|while squaring)",
     "I lost sight of the M1 plant while moving.",
     "Keep people and bags away from the plant and from my path. Put me back in HOME and run again."),
    (r"obstacle INSIDE the drive lane",
     "The cardboard box is in my path to M1.",
     "Slide the box about 10 cm to the right (away from M1's line), then run again."),
    # 2026-10-29: M1 "NOT spraying" after a close-object stop got the generic "press Robot
    # ready" - wrong advice. The drive now pauses up to 6 s first; this is a thing that STAYED.
    (r"(?:STOPPED after|way back stopped|backed out along the line:).*body \d+ mm from something at ([+-]\d+) deg",
     "Something stayed within 6 cm of my body for 6 s on the way, so I stopped and backed out (no spray).",
     "Look at the 'body ... mm from something at ... deg' line above: 0 deg = straight ahead, -90 = my right side. "
     "Many beams = the box or a wall - move it at least 25 cm away from my line. 1-3 beams = a foot, a bag or my own tube - "
     "keep it clear. Then put me on HOME facing forward and run again."),
    # 2026-10-29: TANK CHECK is information only - the level strip barely moves at mid levels
    # (14 s of strong sprays read -49), so it must not raise a PROBLEM banner.
    (r"SPRAY PUMP NEVER SWITCHED ON",
     "The spray pump never switched on - the water board did not run it (I tried twice).",
     "Tell Claude this exact message. The BOARD SPRAY PIN lines above show it."),
    (r"NO WATER CAME IN .*PUMP NEVER SWITCHED ON",
     "The refill pump never switched on - the water board did not run it.",
     "Tell Claude this exact message - the BOARD SAID line in the log shows the board's reason."),
    (r"LEVEL DID NOT RISE",
     "The refill pump was switched on but my level sensor did not rise.",
     "Look at the tank. If the pump was silent, unplug and replug the water ESP32 (the flyback diodes stop this). If water came in, the sensor missed it: teach the level on the R2 page."),
    # 2026-10-29 19:35: "the LiDAR could not see the rotation" - really the wheels did not move
    # (the spray spike stopped motor commands reaching the board; the bridge now reopens it itself)
    (r"SHORT \(two bursts running with no measurement\)|no measurement - the LiDAR could not see the rotation",
     "My turn did not happen - the wheels did not move (the motor board stopped taking commands after a pump spike).",
     "Run again: the motor bridge now reconnects the board by itself within ~1.5 s. If it repeats, tell Claude. Hardware fix: diode + 100 nF capacitor across each pump."),
    (r"ESTOP LATCHED|estop +LATCHED|/estop is latched TRUE",
     "My emergency stop is ON, so I won't move.",
     "Press 'Robot ready' - it clears a stale stop. The water board can set it (e.g. 'board silent'); if it comes back, tell Claude."),
    (r"PRE-FLIGHT FAILED",
     "My pre-flight checks failed, so I didn't move.",
     "Press 'Robot ready' - it checks the LiDAR, camera, motors and e-stop and restarts what it can. The log above says which check failed."),
    (r"not on the HOME mark",
     "I'm not sitting on my HOME mark, so my turns would come out different from last time.",
     "Nudge me the way the 'HOME MARK:' line says (Cortex's HOME tag says it too), press Reset Pose, then press the mission button again."),
    (r"live position is not fixed at HOME",
     "I don't know where I am - my position isn't fixed at HOME.",
     "Put me on HOME facing forward and press the mission button again - a button start resets my position to HOME and learns the room by itself (keep me still ~3 s). The 'POSE:' line above says what happened."),
    (r"lidar +(?:FAIL|NO |only \d+ usable|silent|SILENT|dead)|LIDAR +SILENT|no fresh scan(?! fix)|scan STALE|LiDAR .*(?:dead|silent|no data)",
     "My LiDAR isn't sending data.",
     "Check the LiDAR is spinning and its cable is in. Press 'Robot ready'. If it's still dead, restart the rover."),
    (r"not armed|could not arm|bridge .*\(0 subscriber",
     "My motor bridge isn't listening, so I can't drive.",
     "Press 'Robot ready' (it restarts the motor bridge), then run again."),
    (r"SAFETY FLOOR|PATH BEHIND BLOCKED .*did not clear|still blocked after|undock blocked",
     "Something is right behind me and it didn't move.",
     "Clear the space behind me (feet, bags, the box). If the box moved, put it back. Then carry me to HOME and run again."),
    (r"ABORT: only -?\d+mm of body clearance|TURN STOPPED",
     "I'm too close to something to turn safely.",
     "Move whatever is next to me (or carry me back to HOME) and run again."),
    (r"REVERSE STOPPED EARLY|APPROACH STOPPED",
     "I had to stop part-way through a move.",
     "Something got in my way. Clear the arena, put me back in HOME and run again."),
    (r"no route from here|REROUTE FAILED|no clear line home|still blocked after \d+ re-plans",
     "I couldn't find a safe route.",
     "The box is probably blocking every path. Move it back to its usual spot (right side, halfway up) and put me in HOME."),
    (r"FAILED AT: (.*)",
     "The mission stopped: {0}",
     "Clear the arena, put me back in HOME facing forward and run again. If it repeats, tell Claude the exact message."),
    (r"did not reach the water|ABORTING before the water|REFILL FAILED",
     "I couldn't refill from the bowl.",
     "Check the bowl has water and sits to my LEFT where it usually is, 27 cm from HOME. Put me in HOME and run the refill again."),
    (r"refill refused|sens=RAIL|NO READING - waterd",
     "My water-level sensor isn't reading properly.",
     "Check the level probe in the tank and its cable. Spraying still works; refill will be refused until the sensor reads."),
    (r"did NOT make it home|stopped \d+ mm short of home|back home NO|NOT home",
     "I finished the job but didn't get back to HOME.",
     "Carry me back into the HOME box facing forward and press 'Reset Pose (at HOME)' before the next run."),
    (r"Error: |Exception",
     "My software hit an error.",
     "Press STOP, then 'Robot ready', and try again. If it happens again, tell Claude - the full error is in the Mission tab log."),
]
PROBLEM_RX = [(re.compile(rx), what, fix) for rx, what, fix in PROBLEMS]


HEALTHY = re.compile(r"\s(estop +clear|lidar +\d+ usable|imu +live|odom +live|camera +live)\b")


def problem(line):
    if HEALTHY.search(line):
        return None                 # 2026-10-01: "(need 120)" on a healthy lidar line fired a banner
    for rx, what, fix in PROBLEM_RX:
        m = rx.search(line)
        if m:
            g = [x for x in m.groups() if x] if m.groups() else []
            return ("PROBLEM> " + what.format(*g)[:200] + " || FIX> " + fix)
    return None


TB_START = re.compile(r"^Traceback \(most recent call last\)")
TB_CHAIN = re.compile(r"^(During handling of the above exception|The above exception was the direct cause)")


def tb_end(final):
    """A traceback ended on `final` (its exception line). 2026-10-26: the banner
    fired on the word "Traceback" - before the last line - so the operator's own
    STOP (KeyboardInterrupt, from SIGTERM) read "My software hit an error"."""
    if final.strip().startswith("KeyboardInterrupt"):
        return None, "Stopped by the operator."
    if "estop" in final.lower():          # ros_node.duty() raises on a latched /estop mid-run
        return ("PROBLEM> My emergency stop came on while I was moving, so I stopped. || FIX> If you did not press "
                "STOP, the water board probably set it (USB blip / board silent). Put me on HOME and run again - "
                "a mission start clears a stale stop by itself."), "My emergency stop came on. Stopping."
    pr = ("PROBLEM> My software hit an error: %s || FIX> Press STOP, then 'Robot ready', and try again. If it "
          "happens again, tell Claude - the full error is in the Mission tab log." % final.strip()[:160])
    return pr, "Something went wrong in my code. Stopping."


def main():
    # 2026-12-02 competition check: the mission's output runs THROUGH this pipe - if narrate dies, the mission's next
    # print is a broken pipe and the run dies with it. Bad bytes are replaced; a line it cannot narrate is just passed.
    try:
        sys.stdin.reconfigure(errors="replace")
    except Exception:                        # noqa: BLE001
        pass
    st = {"last": None, "in_tb": False}
    shown = set()
    for raw in sys.stdin:
        line = raw.rstrip("\n")
        print(line, flush=True)
        try:
            _narrate(line, st, shown)
        except Exception:                    # noqa: BLE001
            st["in_tb"] = False


def _narrate(line, st, shown):
    last, in_tb = st["last"], st["in_tb"]
    if TB_START.search(line):
        st["in_tb"] = True
        return
    if in_tb:
        if not line.strip() or line.startswith((" ", "\t")) or TB_CHAIN.search(line):
            return                       # File ... / code / chained-exception headers
        st["in_tb"] = False
        pr, s = tb_end(line)
        if pr and pr not in shown:
            shown.add(pr)
            print(pr, flush=True)
        if s and s != last:
            print(P + s, flush=True)
            st["last"] = s
        return
    pr = problem(line)
    if pr and pr not in shown:
        shown.add(pr)
        print(pr, flush=True)
    if state["done"]:
        return               # the summary after the verdict repeats the run - stay quiet
    s = speak(line)
    if s and s != last:
        print(P + s, flush=True)
        st["last"] = s


if __name__ == "__main__":
    main()
