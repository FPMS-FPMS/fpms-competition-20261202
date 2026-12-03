#!/usr/bin/env python3
"""panel_mission - MISSION panel backend for the FPMS app.

The only place in this application that can change the rover's state. Runs
missions over ssh, streams their log, restarts rover services, and shuts the
rover down. panel_rover is read-only on purpose so there is exactly one file
to audit for "what can this app do to the robot".

THE LOG IS THE PRODUCT. Every line of ~/run-m2 is already timestamped and it
is how everything on this robot gets diagnosed, so lines are kept in a ring
buffer here rather than only forwarded: a panel that is switched away from and
back, or a page that is reloaded, still has the scrollback. The Cortex sampler
already sends only what changed between ticks, so republishing the tail costs
little.

WHAT IT REFUSES, AND WHY
------------------------
  * Two missions at once - a second start is refused while one is live.
  * Any mission not in MISSIONS - the name from the UI is a dict KEY, never
    interpolated into a command line.
  * Any unit not in SERVICES - same reason.
  * Shutdown without an explicit confirmation token, because there is NO
    remote power-on: undoing it needs someone to walk over and press a switch.
  * SIGKILL. There is no force-stop, deliberately. run_mission.py disarms the
    motor bridge in a `finally` block and SIGKILL skips it, which would leave
    the wheels armed.

It does NOT publish to /cmd_duty or /bridge_arm, and it does not widen the
rosbridge whitelist. Motion goes through the mission scripts only.
"""

import os
import re
import subprocess
import sys
import threading
import time

ROVER_HOST = "192.168.50.105"
ROVER_USER = "ubuntu"

# ssh that cannot prompt and cannot hang. BatchMode turns a missing key into
# an immediate failure instead of a password prompt onto a dead stdin.
SSH_OPTS = ["-o", "BatchMode=yes", "-o", "ConnectTimeout=5",
            "-o", "StrictHostKeyChecking=accept-new"]
TARGET = "%s@%s" % (ROVER_USER, ROVER_HOST)

# 2026-12-02 step 1 (operator: "under a second mission starts"): a fresh ssh to Rover 2 costs ~0.45 s (TCP + key
# exchange + auth, measured) and an M2 start made two (busy check + the mission). Cortex keeps ONE connection open
# (_R2Mux below: its own process, stdio on /dev/null, so it can never hold a mission's output pipe open) and the M2
# start's two ssh calls ride on it (~0.04 s each, measured). ControlMaster=no: a client never becomes the master; no
# socket = a normal connection, exactly as before. STOP and every other call keep their own fresh connection.
SSH_MUX_PATH = os.path.join(os.path.expanduser("~"), ".ssh", "fpms-cortex-r2.sock")   # one rover, one path
SSH_MUX = ["-o", "ControlMaster=no", "-o", "ControlPath=" + SSH_MUX_PATH]

MISSIONS = {
    # 2026-12-02 operator (step 5, "remove dead buttons"): only the missions a button, a zone alert or the
    # auto-refill can start are kept. Removed: plan, test, m2old, spray, live, m2smart, m2smartplan, m1plan,
    # m1route, preflight, close, squarecheck, square (only the retired Mission tab could start them; the rover
    # scripts are untouched - the old table is in panel_mission.py.bak-20261202-buttons).
    # Every command is piped through scripts/narrate.py (the rover's voice, log untouched); `exit ${PIPESTATUS[0]}`
    # keeps the MISSION's exit code.
    "go":    {"cmd": "~/run-m2step --go 2>&1 | python3 -u ~/fpms_rover2/scripts/narrate.py; exit ${PIPESTATUS[0]}", "moves": True, "secs": 400,
              "label": "M2 FULL RUN - proven outbound, spray, retrace home"},
    "m1":    {"cmd": "~/run-m1 --go 2>&1 | python3 -u ~/fpms_rover2/scripts/narrate.py; exit ${PIPESTATUS[0]}", "moves": True, "secs": 300,
              "label": "M1 FULL RUN - to M1, spray, home"},
    # 2026-10-30 operator "firewall": M1's drive, then spray 6 s while reversing home
    "firewall": {"cmd": "~/run-m1 --go --firewall 2>&1 | python3 -u ~/fpms_rover2/scripts/narrate.py; exit ${PIPESTATUS[0]}", "moves": True, "secs": 300,
              "label": "FIREWALL - to M1, then spray 6 s while reversing home"},
    # REFILL-WORKS-20260904. Turn 90 left, forward 270, deploy the S1 tube, refill, back, turn back to the START
    # heading. "+0 counts" usually means the level strip is stuck, not a dry tank.
    "refill": {"cmd": "~/run-refill --go", "moves": True, "secs": 300,
               "label": "WATER REFILL - turn, dip the tube, fill, come back"},
}

SERVICES = {
    "fpms-cored":        {"warn": False,
                          "desc": "STOP authority - restart THIS for a latched estop"},
    "fpms-lidar-ros":    {"warn": False, "desc": "MQTT -> /scan_lidar"},
    "fpms-stm32-bridge": {"warn": False, "desc": "motor wire; /odom /imu /battery"},
    "fpms-rosbridge":    {"warn": False, "desc": "ROS <-> WebSocket :9090"},
    "fpms-waterd":       {"warn": False, "desc": "pumps and level sensor :8087"},
    "fpms-dashboard":    {"warn": False, "desc": "the rover's own page :8095"},
    "fpms-rover-agent":  {"warn": True,
                          "desc": "owns the LiDAR tty AND /dev/video0 - restarting "
                                  "costs you BOTH sensors for several seconds"},
}

TAIL_LINES = 300      # what the UI is given each frame
MAX_LINES = 4000      # what is kept


def _ssh(cmd, secs=20, mux=False):
    argv = ["timeout", str(secs), "ssh"] + SSH_OPTS + (SSH_MUX if mux else []) + [TARGET, cmd]
    try:
        p = subprocess.run(argv, capture_output=True, text=True, timeout=secs + 5)
        rc, out, err = p.returncode, p.stdout, p.stderr
    except subprocess.TimeoutExpired:
        rc, out, err = 124, "", "timeout"
    except Exception as exc:               # noqa: BLE001
        rc, out, err = 255, "", str(exc)
    if mux and rc in (124, 255):
        # the kept-open connection may be dead (Rover 2 rebooted, Wi-Fi gone): drop it, ask again the old way
        R2MUX.drop()
        return _ssh(cmd, secs, mux=False)
    return rc, out, err


class _R2Mux:
    """2026-12-02 step 1: keeps the shared ssh connection to Rover 2 open while Rover 2 answers a ping.
    2026-12-02 step 5: dropped as soon as Rover 2 stops answering ping, checked by a real round trip every 5 s,
    ServerAlive 5 s x 3, and remade every 2 s once Rover 2 answers again."""

    def __init__(self):
        self.p = None
        self.lock = threading.Lock()

    def _check(self):
        try:
            return subprocess.run(["ssh", "-o", "ControlPath=" + SSH_MUX_PATH, "-O", "check", TARGET],
                                  stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                  timeout=5).returncode == 0
        except Exception:                  # noqa: BLE001
            return False

    def drop(self):
        with self.lock:
            try:
                subprocess.run(["ssh", "-o", "ControlPath=" + SSH_MUX_PATH, "-O", "exit", TARGET],
                               stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=5)
            except Exception:              # noqa: BLE001
                pass
            if self.p is not None and self.p.poll() is None:
                self.p.terminate()
            self.p = None

    def _live(self):
        """2026-12-02 step 5: a REAL round trip through the shared link (~40 ms). `-O check` only asks the local
        master process, which stays 'fine' for ~60 s after Rover 2 rebooted under it - every mux call then hung
        5 s (measured: Cortex saw the 10:05 reboot 49 s after Rover 2 answered ping)."""
        try:
            return subprocess.run(["ssh"] + SSH_OPTS + SSH_MUX + ["-o", "ConnectTimeout=3", TARGET, "true"],
                                  stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                  timeout=4).returncode == 0
        except Exception:                  # noqa: BLE001
            return False

    def loop(self):
        while True:
            up = None
            try:
                up = _r2_up()
                with self.lock:
                    alive = self.p is not None and self.p.poll() is None
                if alive and up is False:                # Rover 2 gone (reboot / off / Wi-Fi): never keep a dead link
                    self.drop(); alive = False
                elif alive and not self._live():         # not serving end to end - start over
                    self.drop(); alive = False
                if not alive and up:
                    try:                                         # a socket left by a killed master blocks a new one
                        if os.path.exists(SSH_MUX_PATH) and not self._check():
                            os.unlink(SSH_MUX_PATH)
                    except OSError:
                        pass
                    with self.lock:
                        self.p = subprocess.Popen(
                            ["ssh"] + SSH_OPTS + ["-o", "ControlMaster=yes", "-o", "ControlPath=" + SSH_MUX_PATH,
                                                  "-o", "ControlPersist=no", "-o", "ServerAliveInterval=5",
                                                  "-o", "ServerAliveCountMax=3", "-N", TARGET],
                            stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            except Exception:              # noqa: BLE001
                pass
            with self.lock:
                serving = self.p is not None and self.p.poll() is None
            time.sleep(5.0 if serving or up is False else 2.0)   # no link yet but Rover 2 answers: try again soon


R2MUX = _R2Mux()



# Every script a MISSIONS entry runs (bracketed so pkill cannot match the ssh
# command line that carries it). None of these names is a service's.
# 2026-12-02: + m1_simple.py (M1 SIMPLE) - STOP must SIGTERM it too
MISSION_PROCS = ("[r]un_mission\\.py|[m]1_run\\.py|[m]1_simple\\.py|[m]2_run\\.py|[m]2_smart\\.py"
                 "|[w]ater_refill\\.py|[s]quare_up\\.py|[w]hats_close\\.py|[r]eady\\.py")

# 2026-10-29 operator ("IT SHOULD WORK WHEREVER IT IS"): one STOP press latched /estop and
# the next refill refused "PRE-FLIGHT FAILED - not driving" with the rover fine at HOME,
# until someone pressed Robot ready. Every moving mission now first does what Robot ready
# does for the latch (water fault clear, then restart fpms-cored if /estop is latched).
# Moves nothing; ~4 s when clear, ~13 s when latched. `&&`: STOP during it (ready.py is
# in MISSION_PROCS) cancels the mission too. A sensor / auto start does NOT release a
# STOP the operator pressed in the last STOP_HOLD_S - that stop was meant.
RELEASE = ("(source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=20; "
           "python3 -u ~/fpms_rover2/scripts/ready.py --release%s) && ")
STOP_HOLD_S = 120
# 2026-10-29 operator ("IT CANT WORK IN DIFFERENT ROOMS ... fix it PROPERLY"): carried to
# another room / spot, the pose kept the old room and every run refused "not fixed at HOME -
# press Reset Pose". The release step now also checks the pose against THIS mission's own
# HOME limit (the same numbers m1_run / m2_run / water_refill refuse on) and, if it would
# refuse, resets the pose to HOME where the rover stands and learns the room. A fixed pose
# inside the limit is kept (accurate; a reset would move HOME). Button start = "reset any";
# a sensor / auto start resets only a LOST pose and only when the rover is parked at HOME
# (last run ended OK or never armed) - never re-homes a rover left out in the arena.
POSE_LIMIT = {"m1": (250, 20), "go": (150, 15), "refill": (80, 8), "firewall": (250, 20)}

class Runner:
    def __init__(self):
        self.lock = threading.Lock()
        self.proc = None
        self.mode = None
        self.started = 0.0
        self.ended = 0.0
        self.stop_t = 0.0                  # last Cortex STOP press (STOP_HOLD_S)
        self.rc = None
        self.lines = []
        self.seq = 0
        self.t_req = None                  # 2026-12-02 step 1: (when the trigger happened, what it was) for the TIMING line

    def running(self):
        with self.lock:
            return self.proc is not None and self.proc.poll() is None

    def _add(self, text):
        with self.lock:
            self.seq += 1
            self.lines.append({"n": self.seq, "t": time.time(), "s": text})
            if len(self.lines) > MAX_LINES:
                del self.lines[:len(self.lines) - MAX_LINES]
            path = getattr(self, "log_path", None)
        # 2026-10-26: M1's log vanished when M2 started (memory only), so why it
        # did not spray had to be rebuilt from a sensor recording. Every line is
        # also kept on disk, one file per run.
        if path:
            try:
                with open(path, "a") as f:
                    f.write("%s %s\n" % (time.strftime("%H:%M:%S"), text))
            except OSError:
                pass

    def start(self, mode, by="operator", t_trigger=None):
        t_req = (t_trigger, "zone alert arrived") if t_trigger else (time.time(), "start was pressed")
        spec = MISSIONS.get(mode)
        if spec is None:
            return {"ok": False, "error": "unknown mission %r" % mode,
                    "allowed": sorted(MISSIONS)}
        with self.lock:
            if self.proc is not None and self.proc.poll() is None:
                return {"ok": False,
                        "error": "a mission is already running (%s) - stop it first"
                                 % self.mode}
        # 2026-11-21 audit B: Cortex can lose a mission it started (Wi-Fi drop, its own time-out) while the rover
        # drives on. Never start a second one on top: ask Rover 2 first (unreachable = the start fails anyway).
        if spec["moves"]:
            # 2026-12-01: warm-aware - a waiting warm M2 (fpms-m2-warm.service) matches MISSION_PROCS forever,
            # so ask the rover's fpms-mission-busy (falls back to the old pgrep where it is not installed).
            brc, bout, _ = _ssh("if [ -x /usr/local/bin/fpms-mission-busy ]; then /usr/local/bin/fpms-mission-busy; "
                                "else pgrep -f '%s' >/dev/null && echo BUSY || echo FREE; fi" % MISSION_PROCS, secs=8,
                                mux=(mode in ("go", "m1", "firewall")))
            if "BUSY" in (bout or ""):
                return {"ok": False, "busy": True,
                        "error": "Rover 2 is STILL running a mission script (Cortex lost its link to it) - "
                                 "wait for it or press STOP"}
        # -tt forces a pty: without it the remote python block-buffers and the
        # whole log arrives in 4 KB lumps at the end, which defeats the point
        # of streaming it.
        cmd = spec["cmd"]
        # 2026-10-26 operator: M1 / M2 must not stop at HOME when the tank is low - they go
        # straight into the refill (m1_run / m2_run read this). Only with auto-refill ON.
        if mode in ("m1", "go") and globals().get("AUTO") is not None and AUTO.enabled and not AUTO.blocked:
            cmd = "FPMS_AUTO_REFILL=1 " + cmd
        # 2026-11-11 operator: "every 3 runs it water refills" with the strip stuck - the refill pumps
        # back what the counted sprays used (water_refill.py reads FPMS_REFILL_ML), not "room by the strip".
        # 2026-11-12 operator: a refill pressed BY HAND always pumps the full 2 s (the level node said
        # 98 % with the tank EMPTY and pumped 0 s). Only auto refills pump back the counted sprays.
        if mode == "refill" and by == "operator":
            cmd = "FPMS_REFILL_MANUAL=1 " + cmd
        elif mode == "refill" and globals().get("AUTO") is not None and AUTO.sprays > 0:
            cmd = "FPMS_REFILL_ML=%.1f " % AUTO.refill_ml() + cmd
        held = by != "operator" and time.time() - self.stop_t < STOP_HOLD_S
        if spec["moves"] and not held:
            extra = ""
            if mode in POSE_LIMIT:
                reset = "any" if by == "operator" else ("nofix" if self._parked() else "never")
                extra = " --pose %d %d --reset %s" % (POSE_LIMIT[mode] + (reset,))
            if mode in ("go", "m1", "firewall"):
                # 2026-12-02 competition check: M1 / FIREWALL now start warm too (fpms-m1-warm.service, run-m1 --go);
                # 2026-12-02 step 1: the warm M2 does this release itself, from what it already holds (0.01 s; ready.py
                # here made two new ROS nodes, ~4 s). Same rules; a latched e-stop / water fault hands the start to
                # run-m2step's cold path, which runs this same ready.py --release first.
                cmd = "FPMS_RELEASE='%s' " % extra.strip() + cmd
            else:
                cmd = (RELEASE % extra) + cmd
        argv = (["timeout", str(spec["secs"]), "ssh", "-tt"] + SSH_OPTS + (SSH_MUX if mode in ("go", "m1", "firewall") else [])
                + [TARGET, cmd])
        try:
            os.makedirs(MISSION_LOG_DIR, exist_ok=True)
            self.log_path = os.path.join(MISSION_LOG_DIR, "%s-%s.log" % (time.strftime("%Y%m%d-%H%M%S"), mode))
        except OSError:
            self.log_path = None
        with self.lock:
            self.lines, self.seq = [], 0
            self.mode, self.started, self.ended, self.rc = mode, time.time(), 0.0, None
            self.t_req = t_req
            self.proc = subprocess.Popen(argv, stdout=subprocess.PIPE,
                                         stderr=subprocess.STDOUT, text=True,
                                         bufsize=1)
            p = self.proc
        self._add("=== %s   [%s]" % (spec["label"], spec["cmd"]))
        if held:
            self._add("[STOP was pressed %.0f s ago - a %s start does not release it; press the mission button to go]"
                      % (time.time() - self.stop_t, by))
        threading.Thread(target=self._pump, args=(p,), daemon=True).start()
        return {"ok": True, "mode": mode, "label": spec["label"], "moves": spec["moves"]}

    def armed_this_run(self):
        """Did the current / last run ever arm the bridge (= the rover may have left HOME)?"""
        with self.lock:
            return any("bridge ARMED" in str(l["s"]) for l in self.lines)

    def _parked(self):
        """Did the last run leave the rover at HOME? (none yet / ended OK / never armed)"""
        with self.lock:
            if self.mode is None or self.rc == 0:
                return True
            return not any("bridge ARMED" in str(l["s"]) for l in self.lines)

    def _pump(self, p):
        try:
            for raw in iter(p.stdout.readline, ""):
                self._add(raw.rstrip("\r\n"))
                # 2026-12-02 step 1: trigger -> wheels, measured here (the operator's "under a second")
                if self.t_req is not None and "bridge ARMED" in raw:
                    t0_, what_ = self.t_req
                    self.t_req = None
                    self._add("[TIMING: wheels armed %.2f s after the %s]" % (time.time() - t0_, what_))
        except Exception as exc:           # noqa: BLE001
            self._add("[stream error: %s]" % exc)
        rc = p.wait()
        with self.lock:
            self.rc, self.ended = rc, time.time()
        self._add("=== %s" % {0: "finished OK", 124: "TIMED OUT",
                              130: "STOPPED by operator",
                              143: "STOPPED by operator"}.get(rc, "exit %d" % rc))

    def stop(self):
        """SIGTERM the remote mission. Never SIGKILL - see module docstring.

        The pattern is bracketed - '[r]un_mission\\.py' - so it cannot match
        the ssh command line carrying it. `pkill -f run_mission.py` run this
        way matches its own invocation and kills the session instead of the
        mission.
        """
        self.stop_t = time.time()
        if not self.running():
            return {"ok": False, "error": "no mission is running"}
        # 2026-10-26 audit: this used to signal ONLY run_mission.py, so STOP during
        # M1 (m1_run.py), a refill (water_refill.py) or the M2 return (m2_run.py)
        # signalled nothing - the rover drove on until _drop_local dropped ssh
        # 8 s later. Every mission script now, and waterd's pumps too (a refill
        # keeps pumping in waterd after its script dies). The bridge's 0.7 s
        # deadman zeroes the wheels once the script is gone.
        self._add("[operator pressed STOP - SIGTERM to every mission script + pumps off]")
        rc, out, err = _ssh("touch /tmp/fpms-operator-stop; pkill -TERM -f '%s'; echo rc=$?; "
                            "curl -s -m3 -X POST http://127.0.0.1:8087/stop >/dev/null; echo pumps=$?"
                            % MISSION_PROCS, secs=15)
        threading.Timer(8.0, self._drop_local).start()
        return {"ok": True, "detail": (out or err).strip()[:200]}

    def _drop_local(self):
        with self.lock:
            p = self.proc
        if p is not None and p.poll() is None:
            try:
                p.terminate()
            except Exception:              # noqa: BLE001
                pass

    def snapshot(self):
        with self.lock:
            live = self.proc is not None and self.proc.poll() is None
            return {
                "running": live,
                "mode": self.mode,
                "label": MISSIONS[self.mode]["label"] if self.mode in MISSIONS else None,
                "moves": MISSIONS[self.mode]["moves"] if self.mode in MISSIONS else None,
                "elapsed": (time.time() - self.started) if live
                           else ((self.ended - self.started) if self.started else 0.0),
                "rc": self.rc,
                "seq": self.seq,
                "total": len(self.lines),
                "lines": self.lines[-TAIL_LINES:],
            }


RUN = Runner()


# ---- AUTO-REFILL (2026-10-25, operator) ------------------------------------
# Whenever Rover 2's tank is under 25 %, refill is QUEUED - nobody has to press
# anything. If a mission is running, it finishes first (it ends at HOME), then
# refill runs straight after. If the rover is idle at HOME, refill runs now.
#
# Guards, because this drives the rover by itself:
#   - only on a trustworthy reading: waterd connected, no fault, pct >= 0, and
#     under 25 % for ~30 s (water sloshes while the rover drives);
#   - re-checked 4 s after a mission ends, once the water has settled;
#   - only if the rover is at HOME: the last moving mission ended OK (rc 0),
#     or nothing has moved since Cortex started;
#   - never twice within AUTO_GAP_S, and if an auto-refill did not raise the
#     level it stops itself (a pump running dry is destroyed) until the level
#     is seen above 25 % again or the operator runs refill by hand.
WATERD_URL = "http://%s:8087/status" % ROVER_HOST
LEVEL_URL = "http://%s:8088/status" % ROVER_HOST
AUTO_LOW_PCT = 25
AUTO_GAP_S = 300.0
AUTO_AFTER_MISSION_PCT = 31            # a mission just came home this low: refill NOW - the next
                                       # 2 s spray (~6 %) would take it under AUTO_LOW_PCT anyway.
                                       # 2026-10-26 18:51: M1 ended at ~25 %, the refill only started
                                       # 2 min later (operator: "it should not stop at the zone")
AUTO_POLL_S = 3.0
MISSION_LOG_DIR = os.path.expanduser("~/.local/state/fpms-missions")
AUTO_BOOT_HOLD_S = 120                 # 2026-10-30: see tick()
AUTO_OFF_AFTER_S = 60                  # no reading for this long = the rover was really off
REFILL_MIN_RISE_COUNTS = 20            # ~0.6 ml; water_refill.py warns below this too
AUTO_HOLD_POLLS = 10                   # ~30 s below AUTO_LOW_PCT before it queues



HOME_POSE = (842.5, 157.5, 90.0)     # fpms_pose's HOME (arena mm, deg)
HOME_POSE_MM, HOME_POSE_DEG = 80.0, 8.0
_LP = {"t": 0.0, "v": (False, "not checked")}


def _live_pose_home():
    """(at_home, text) from the rover's /fpms/pose/status, cached 20 s (one ros2 CLI
    call is ~2 s on the rover - never per tick)."""
    if time.time() - _LP["t"] < 20.0:
        return _LP["v"]
    import json as _j, math as _m
    rc, out, err = _ssh("source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=20 "
                        "FASTRTPS_DEFAULT_PROFILES_FILE=/etc/fpms/fastdds_udp_only.xml; "
                        "timeout 6 ros2 topic echo --once --full-length /fpms/pose/status", secs=12)
    v = (False, "no pose message (rc %s)" % rc)
    try:
        line = [l for l in (out or "").splitlines() if l.startswith("data:")][0]
        txt = line.split("data:", 1)[1].strip()
        if txt[:1] in "'\"":
            txt = txt[1:-1]
        d = _j.loads(txt)
        fix = (d.get("fix") or {}).get("ok")
        x, y, h = float(d["x_mm"]), float(d["y_mm"]), float(d["h_deg"])
        dist = _m.hypot(x - HOME_POSE[0], y - HOME_POSE[1])
        dh = (h - HOME_POSE[2] + 180.0) % 360.0 - 180.0
        ok = bool(fix) and dist <= HOME_POSE_MM and abs(dh) <= HOME_POSE_DEG
        v = (ok, "(%.0f, %.0f) h %.1f, %.0f mm / %+.1f deg from HOME%s" % (
            x, y, h, dist, dh, "" if fix else ", NO scan fix"))
    except Exception as e:           # noqa: BLE001
        v = (False, "could not read the pose: %s" % e)
    _LP["t"], _LP["v"] = time.time(), v
    return v


# THREE SPRAYS = REFILL (operator 2026-11-05: "after 3 sprays, it MUST go for water refill"). Counted
# from the mission logs ("... DONE: sprayed True"), Firewall counts 2 (6 s = two 3 s sprays, operator).
# A refill whose pump pin came ON resets it. Independent of the level, which has been wrong before;
# the level rules (< AUTO_LOW_PCT idle, < AUTO_AFTER_MISSION_PCT after a mission) still apply too.
SPRAYS_PER_TANK = 3
# 2026-11-20 operator: "From now on, no sensor. Rover 2 only uses its 0/3 sprays thing + manual user refills, because
# we calculated the exact calibrated flow rate for spray." With R2_LEVEL_SENSOR unset/0 the level strip and the level
# node decide NOTHING here: refills come from the spray count (3 per tank), a REFILL pressed by hand, or TANK FULL.
LEVEL_SENSOR = os.environ.get("R2_LEVEL_SENSOR", "0") == "1"


def _pct_txt(pct):
    return "level sensor not used" if pct is None else "water reads %d %%" % pct
SPRAY_WEIGHT = {"firewall": 2}
SPRAY_COUNT_F = os.path.expanduser("~/.local/state/fpms/r2_spray_count.json")
SPRAY_ML = 6.2             # one 3 s spray at the learned 2.08 ml/s (Firewall counts 2 = 12.4 ml)


AUTO_STATE_F = os.path.expanduser("~/.local/state/fpms/r2_auto_refill.json")


def _auto_save(on):
    try:
        import json as _j
        os.makedirs(os.path.dirname(AUTO_STATE_F), exist_ok=True)
        tmp = AUTO_STATE_F + ".tmp"
        with open(tmp, "w") as f:
            _j.dump({"enabled": bool(on), "saved": time.strftime("%Y-%m-%d %H:%M:%S")}, f)
        os.replace(tmp, AUTO_STATE_F)
    except OSError:
        pass


class AutoRefill:
    def __init__(self):
        # 2026-11-21 audit C: the operator's ON/OFF survives a Cortex restart (it always came back ON)
        self.enabled = True
        try:
            import json as _j
            self.enabled = bool(_j.load(open(AUTO_STATE_F)).get("enabled", True))
        except Exception:                             # noqa: BLE001 - no file yet = ON, as before
            pass
        self.sprays = 0
        self.seen_refill_end = None
        try:
            import json as _j
            self.sprays = int(_j.load(open(SPRAY_COUNT_F)).get("sprays", 0))
        except Exception:                             # noqa: BLE001
            pass
        self.pct = None
        self.low_polls = 0
        self.queued = False
        self.status = "starting"
        self.last_auto = 0.0
        self.before_pct = None
        self.blocked = None            # reason auto-refill stopped itself
        # 2026-11-06: a refill already due before the restart (count saved, the "did not raise" block
        # was not) made Rover 2 drive itself to the bowl 2 min after every restart. Start blocked
        # instead: one refill by hand (R2 page) that raises the level clears it.
        if self.sprays >= SPRAYS_PER_TANK:
            self.blocked = ("a refill was already due before Cortex restarted (%d of %d sprays used) - "
                            "run one refill by hand to confirm the pump" % (self.sprays, SPRAYS_PER_TANK))
        self.seen_running = False
        self.waiting_end = False

    def _read(self):
        import json, urllib.request
        try:
            with urllib.request.urlopen(WATERD_URL, timeout=2) as r:
                d = json.load(r)
        except Exception as e:                        # noqa: BLE001
            return None, "waterd unreachable"
        if not d.get("connected"):
            return None, "water ESP32 not connected"
        if d.get("fault"):
            return None, "water FAULT %s" % d["fault"]
        if not LEVEL_SENSOR:
            return None, None              # 2026-11-20: count only - the level is never read
        # 2026-10-26: the auto-calibrating LEVEL node (:8088), not the board's raw %:
        # the strip reads high for ~3 min after a mission; the node's volume comes
        # from the learned pump volumes, so it is right straight after the spray.
        try:
            with urllib.request.urlopen(LEVEL_URL, timeout=2) as r:
                lv = json.load(r)
        except Exception:
            return None, "level node unreachable"
        if not lv.get("calibrated") or lv.get("pct") is None:
            return None, "level not calibrated - set it on the R2 page"
        return int(round(lv["pct"])), None

    def _refill_rose(self):
        """waterd's verdict on its last refill: (raw counts risen, text) or
        (None, why) when there is no record."""
        import json, urllib.request
        try:
            with urllib.request.urlopen(WATERD_URL, timeout=2) as r:
                run = (json.load(r).get("refill_run") or {})
        except Exception:                             # noqa: BLE001
            return None, "waterd unreachable"
        a, b = run.get("start_lvl"), run.get("end_lvl")
        if not isinstance(a, (int, float)) or not isinstance(b, (int, float)):
            return None, "no refill record"
        if run.get("reason") == "STALL_NO_RISE":
            return 0, "waterd: no rise, pump stopped (raw %d -> %d)" % (a, b)
        return b - a, "raw %d -> %d, %s" % (a, b, run.get("reason"))

    def _at_home(self):
        snap = RUN.snapshot()
        if snap["mode"] is None:
            return True, "no mission since Cortex started (rover at HOME)"
        if MISSIONS.get(snap["mode"], {}).get("moves") and snap["rc"] != 0:
            # 2026-10-26: a run that never ARMED the motor bridge cannot have moved -
            # the bridge ignores every duty command until armed - so the rover is
            # still where it started. That covers a refusal (LiDAR blocked, estop,
            # pre-flight) AND a crash before driving (M2 12:29/12:30: a software
            # error in the pre-flight check; the old rule wanted a refusal word
            # and called the rover "may not be at HOME").
            with RUN.lock:
                text = [str(l["s"]) for l in RUN.lines]
            if not any("bridge ARMED" in t for t in text):
                return True, "last mission %s ended before the motors were armed - rover still where it started" % snap["mode"]
            # 2026-10-26 16:10: after a stopped M1 the operator carried the rover home
            # and the pose was reset there - but this kept saying "may not be at HOME"
            # and the refill never ran. The rover's LIVE pose decides (water_refill
            # checks it again before it moves).
            home, why = _live_pose_home()
            if home:
                return True, "last mission %s ended %s, but the rover is at HOME by its live pose %s" % (
                    snap["mode"], snap["rc"], why)
            return False, "last mission %s ended %s and the live pose does not say HOME (%s)" % (
                snap["mode"], snap["rc"], why)
        return True, "last mission ended OK"

    def refill_ml(self):
        """Water the counted sprays used since the last refill (ml)."""
        return self.sprays * SPRAY_ML

    def _strip_stuck(self):
        """The level strip is at a rail (sens RAIL): its reading cannot judge a refill.
        2026-11-11 20:05: it also read 3880 (= "100 %") on a tank that needed water - wrong without being at a
        rail. Until the stainless float switches replace it, R2_STRIP_TRUSTED=0 (default) = never trust it."""
        if os.environ.get("R2_STRIP_TRUSTED", "0") != "1":
            return True
        import json, urllib.request
        try:
            with urllib.request.urlopen(WATERD_URL, timeout=2) as r:
                d = json.load(r)
            # 2026-11-11 19:00: read 1 s after the board's deep restart, sens said OK (the board needs 3 s at
            # a rail to flag it) while raw sat at 4089 - the count was kept and a 2nd refill queued. A raw
            # reading pinned at either end is a stuck strip too.
            raw = d.get("raw")
            return d.get("sens") == "RAIL" or (isinstance(raw, (int, float)) and (raw >= 4080 or raw <= 10))
        except Exception:                             # noqa: BLE001
            return False

    def _set_sprays(self, n, why):
        self.sprays = n
        RUN._add("[WATER: %s - %d of %d sprays used]" % (why, n, SPRAYS_PER_TANK))
        try:
            import json as _j
            os.makedirs(os.path.dirname(SPRAY_COUNT_F), exist_ok=True)
            tmp = SPRAY_COUNT_F + ".tmp"
            with open(tmp, "w") as f:
                _j.dump({"sprays": n, "per_tank": SPRAYS_PER_TANK, "saved": time.strftime("%Y-%m-%d %H:%M:%S")}, f)
            os.replace(tmp, SPRAY_COUNT_F)
        except OSError:
            pass

    def _count_run(self, mode, text):
        """A spraying mission just ended: count it; a refill it chained on the way home resets it."""
        if any(re.search(r"\b(M1|M2|FIREWALL) DONE: sprayed True", t) for t in text):
            w = SPRAY_WEIGHT.get(mode, 1)
            self._set_sprays(self.sprays + w, "%s sprayed (+%d)" % (MISSIONS.get(mode, {}).get("label", mode)[:20], w))
        rises = [int(m.group(1)) for t in text for m in [re.search(r"level moved ([+-]\d+) raw counts", t)] if m]
        if (any("straight on from this mission" in t for t in text)
                and any("BOARD PUMP PIN: ON" in t for t in text)
                and (not LEVEL_SENSOR or not rises or rises[-1] >= REFILL_MIN_RISE_COUNTS)):
            self._set_sprays(0, "the mission refilled on its way home")

    def _start_refill(self, pct):
        home, why = self._at_home()
        if not home:
            self.status = "QUEUED but not driving: %s" % why
            return
        RUN.start("refill", by="auto-refill")
        RUN._add("[AUTO-REFILL: %s - started by itself (%s)]" % (_pct_txt(pct), why))
        self.queued, self.low_polls = False, 0
        self.last_auto, self.before_pct = time.time(), pct
        self.status = "refilling (auto) - %d of %d sprays used, %s" % (self.sprays, SPRAYS_PER_TANK, _pct_txt(pct))

    def tick(self):
        pct, err = self._read()
        # the rover (or Cortex) just came up: remember when the water board started answering
        # (one failed read is the Wi-Fi, not a reboot: at 50 % loss that restarted the hold for ever)
        now_ = time.time()
        if not err:
            if now_ - getattr(self, "last_ok_read", 0.0) > AUTO_OFF_AFTER_S:
                self.up_since = now_
            self.last_ok_read = now_
        running = RUN.running()
        snap = RUN.snapshot()
        if not running and snap["mode"] == "refill" and RUN.ended:
            self.last_auto = max(self.last_auto, RUN.ended)
            if RUN.ended != self.seen_refill_end:
                self.seen_refill_end = RUN.ended
                with RUN.lock:
                    rt = [str(l["s"]) for l in RUN.lines]
                if any("BOARD PUMP PIN: ON" in t for t in rt):
                    # 21:26: pin ON, pump SILENT (operator) - the level rose 4 counts and the count
                    # still went to 0. Water must have gone in: waterd's own rise, as auto-refill judges it.
                    rose, why_r = self._refill_rose()
                    if rose is not None and rose < REFILL_MIN_RISE_COUNTS and self._strip_stuck():
                        self._set_sprays(0, "refilled (pump pin ON; the strip is stuck so it cannot confirm the rise)")
                    elif rose is not None and rose < REFILL_MIN_RISE_COUNTS:
                        RUN._add("[WATER: the refill pump pin was ON but the level did not rise (%s) - keeping %d of %d "
                                 "sprays; replug the water ESP32 and refill]" % (why_r, self.sprays, SPRAYS_PER_TANK))
                    else:
                        self._set_sprays(0, "refilled")
        # judge the previous auto-refill once it has finished
        if (self.before_pct is not None and not running and snap["mode"] == "refill"):
            if snap["rc"] != 0:
                # it did not get as far as pumping (pre-flight refused, estop...) -
                # not a pump verdict. Stays queued; the AUTO_GAP_S wait applies.
                RUN._add("[AUTO-REFILL: refill exited %s before/while pumping - will retry in %d min "
                         "if still low]" % (snap["rc"], AUTO_GAP_S / 60))
            else:
                # 2026-10-26: judged on waterd's OWN record of the pump run (level
                # sampled in the pump-off gaps), not the level node's %. The node
                # moves its level after a refill only once the pump volume is
                # learned or the strip has settled (10+ min) - judging on it
                # blocked auto-refill after every GOOD refill.
                rose, why = self._refill_rose()
                if rose is not None and rose < REFILL_MIN_RISE_COUNTS and self._strip_stuck():
                    RUN._add("[AUTO-REFILL: the strip is stuck - cannot judge the rise, trusting the pump pin]")
                elif rose is not None and rose < REFILL_MIN_RISE_COUNTS:
                    self.blocked = ("last auto-refill did not raise the level (%s) - "
                                    "stopped to protect the pump; check the tube is in the "
                                    "water, then run refill by hand" % why)
                    RUN._add("[AUTO-REFILL STOPPED ITSELF: %s]" % self.blocked)
            self.before_pct = None
        if err:
            self.pct, self.low_polls = None, 0
            self.status = "paused: " + err
            return
        self.pct = pct
        # A moving mission (not refill) just ENDED: check right away, no 30 s hold.
        if running and MISSIONS.get(snap["mode"], {}).get("moves") and snap["mode"] != "refill":
            self.waiting_end = True
        if not running and self.waiting_end:
            self.waiting_end = False
            with RUN.lock:
                ran = [str(l["s"]) for l in RUN.lines]
            self._count_run(snap["mode"], ran)
            if not self.enabled or self.blocked:
                return
            # 2026-10-29 17:31: M2 ran its chained refill on the way home (level -20, pump not
            # moving water), then THIS started a second refill at once - the pump ran dry twice.
            # The mission's own refill is judged first, like an auto-refill.
            with RUN.lock:
                text = [str(l["s"]) for l in RUN.lines]
            if any("straight on from this mission" in t for t in text):
                rises = [int(m.group(1)) for t in text for m in [re.search(r"level moved ([+-]\d+) raw counts", t)] if m]
                if LEVEL_SENSOR and rises and rises[-1] < REFILL_MIN_RISE_COUNTS:
                    self.blocked = ("the mission's own refill did not raise the level (moved %+d raw counts) - "
                                    "stopped to protect the pump; check the pump and that the tube is in the "
                                    "water, then run refill by hand" % rises[-1])
                    RUN._add("[AUTO-REFILL STOPPED ITSELF: %s]" % self.blocked)
                    self.status = "BLOCKED: " + self.blocked
                    return
                if rises or not LEVEL_SENSOR:
                    self.status = "armed - the mission refilled on its way home"
                    return
            self.status = "mission ended - checking the count"
            if LEVEL_SENSOR:
                time.sleep(1.5)                  # the level node already counted the spray
            pct2, err2 = self._read()
            if err2 or (LEVEL_SENSOR and pct2 is None):
                self.status = "paused: " + (err2 or "no reading")
                return
            self.pct = pct2
            if self.sprays >= SPRAYS_PER_TANK:
                home, why = self._at_home()
                if not home:
                    RUN._add("[AUTO-REFILL: %d sprays used but NOT refilling: %s]" % (self.sprays, why))
                    self.status = "QUEUED but not driving: %s" % why
                    self.queued = True
                    return
                RUN._add("[AUTO-REFILL: %d sprays since the last refill - refilling now (%s)]"
                         % (self.sprays, _pct_txt(pct2)))
                self._start_refill(pct2)
                return
            if pct2 is None:
                self.status = "armed - %d of %d sprays used (refills after %d; level sensor not used)" % (
                    self.sprays, SPRAYS_PER_TANK, SPRAYS_PER_TANK)
                return
            if pct2 < AUTO_AFTER_MISSION_PCT:
                # 2026-10-26: said "refilling now" and then refused (the run had
                # failed) - only say it when it really starts
                home, why = self._at_home()
                if not home:
                    RUN._add("[AUTO-REFILL: water %d %% < %d %% but NOT refilling: %s]" % (pct2, AUTO_LOW_PCT, why))
                    self.status = "QUEUED but not driving: %s" % why
                    return
                RUN._add("[AUTO-REFILL: mission home, water %d %% < %d %% - refilling now]"
                         % (pct2, AUTO_AFTER_MISSION_PCT))
                self._start_refill(pct2)
                return
            self.status = "armed - water %d %% after the mission, no refill needed" % pct2
            return
        if self.sprays >= SPRAYS_PER_TANK and self.enabled and not self.blocked:
            self.queued = True
            if running:
                self.status = "QUEUED (%d sprays used) - after %s" % (self.sprays, snap["mode"])
                return
            if time.time() - (self.up_since or 0) < AUTO_BOOT_HOLD_S:
                self.status = "%d sprays used - rover just came on, refilling in %d s" % (
                    self.sprays, AUTO_BOOT_HOLD_S - (time.time() - self.up_since))
                return
            if time.time() - self.last_auto < AUTO_GAP_S:
                self.status = "QUEUED (%d sprays used) - waiting %d s (one auto-refill per %d min)" % (
                    self.sprays, AUTO_GAP_S - (time.time() - self.last_auto), AUTO_GAP_S / 60)
                return
            RUN._add("[AUTO-REFILL: %d sprays since the last refill - refilling (%s)]" % (self.sprays, _pct_txt(pct)))
            self._start_refill(pct)
            return
        if pct is None:                          # 2026-11-20: no level sensor - only the count above drives
            self.low_polls, self.queued = 0, False
            if self.blocked and self.sprays < SPRAYS_PER_TANK:
                self.blocked = None
            self.status = ("OFF - " if not self.enabled else "armed - ") + "%d of %d sprays used (refills after %d; level sensor not used)" % (
                self.sprays, SPRAYS_PER_TANK, SPRAYS_PER_TANK)
            return
        if pct >= AUTO_LOW_PCT:
            self.low_polls, self.queued = 0, False
            if self.blocked and self.sprays < SPRAYS_PER_TANK:   # a refill is still due: stays blocked till a person refills
                self.blocked = None
            self.status = "armed - refills by itself below %d %%" % AUTO_LOW_PCT
            return
        # 2026-10-30: power-on, the level node said 19 % (operator: really 30 %) and the rover drove
        # itself to the bowl a minute later. Give the operator time to teach the level first.
        if time.time() - (self.up_since or 0) < AUTO_BOOT_HOLD_S:
            self.low_polls = 0
            self.status = "rover just came on - holding %d s so you can set the level (water %d %%)" % (
                AUTO_BOOT_HOLD_S - (time.time() - self.up_since), pct)
            return
        self.low_polls += 1
        if not self.enabled:
            self.status = "OFF (water %d %%)" % pct
            return
        if self.blocked:
            self.status = "stopped: " + self.blocked
            return
        if self.low_polls < AUTO_HOLD_POLLS:     # must stay low ~30 s: sloshing / a dip is not "low"
            self.status = "watching: %d %% for %d s" % (pct, self.low_polls * AUTO_POLL_S)
            return
        if not self.queued:
            self.queued = True
            if running:
                RUN._add("[AUTO-REFILL QUEUED: water %d %% < %d %% - refill runs when this "
                         "mission is home]" % (pct, AUTO_LOW_PCT))
        if running:
            self.status = "QUEUED (water %d %%) - after %s" % (pct, snap["mode"])
            return
        if time.time() - self.last_auto < AUTO_GAP_S:
            self.status = "QUEUED - waiting %d s (one auto-refill per %d min)" % (
                AUTO_GAP_S - (time.time() - self.last_auto), AUTO_GAP_S / 60)
            return
        self._start_refill(pct)

    def loop(self):
        while True:
            try:
                self.tick()
            except Exception as e:                    # noqa: BLE001
                self.status = "error: %s" % e
            time.sleep(AUTO_POLL_S)

    def snapshot(self):
        return {"enabled": self.enabled, "pct": self.pct, "low_pct": AUTO_LOW_PCT,
                "queued": self.queued, "status": self.status, "blocked": self.blocked,
                "sprays": self.sprays, "sprays_per_tank": SPRAYS_PER_TANK}


AUTO = AutoRefill()
threading.Thread(target=AUTO.loop, name="auto-refill", daemon=True).start()


# ---- SENSOR DISPATCH (operator 2026-10-27: "go from sensors now. No more manual
# triggers"). The zone nodes report to the Zones panel over UDP (panel_zones); a
# node going INTO alert queues its mission here and Rover 2 runs it on the same
# Runner the buttons use - so every mission gate (estop, LiDAR, live pose at HOME)
# still applies, and STOP stops it. Zone 3 is Rover 1's M3 and is left alone.
#   * a RISING edge only (ok -> ALERT): a node that stays in alert does not re-run
#     the mission every heartbeat; it has to clear and alert again. A node already
#     in alert when Cortex starts does NOT drive (no surprise drive after a restart).
#   * one at a time, in order; a zone already queued is not queued twice.
#   * waits ZD_GAP_S after any run ends and while an auto-refill is pending, so the
#     after-mission refill check (AutoRefill, ~1.5 s) goes first.
#   * ON/OFF survives a Cortex restart (ZD_STATE).
ZONE_MISSION = {1: "m1", 2: "go"}
ZONE_LABEL = {"m1": "M1", "go": "M2"}
ZD_POLL_S = 1.0
ZD_GAP_S = 8.0
ZD_COOLDOWN_S = 30.0       # operator 2026-10-27: "make sure Rover 2 doesn't always keep going to
                           # M1 after it triggers once (30 second cooldown)": while a zone's mission
                           # runs, and for 30 s after it ends, that zone's alerts are ignored
ZD_STATE = os.path.expanduser("~/.local/state/fpms/r2_sensor_dispatch.json")
# 2026-12-02 operator: "hardcode it for every SENSOR alert, it can only go to zone 1 once every 5 minutes. so for
# sensor, 5 minute cooldown. But for regular button, no cooldown. same for M2". HARDCODED, no setting: a SENSOR start of
# M1 / M2 is allowed once per 5 min, counted from the START of the last SENSOR-started run of that mission (saved, so a
# Cortex restart keeps it). Button runs never wait and never count. Replaces the old 30 s-after-the-end cooldown.
ZD_SENSOR_EVERY_S = 300.0
# 2026-12-03 ~18:0x operator: "for m2, increase no run limit from 5 to 10 minutes" - a SENSOR start / repeat of M2
# (zone 2) waits 10 min; M1 (zone 1 hand-over) keeps ZD_SENSOR_EVERY_S. Buttons still never wait.
ZD_SENSOR_EVERY_MODE = {"go": 600.0}


def _zd_every(mode):
    """the sensor no-run window of this mission, in seconds"""
    return ZD_SENSOR_EVERY_MODE.get(mode, ZD_SENSOR_EVERY_S)
# 2026-12-02 18:05 operator: zone 1 is NEVER handed to Rover 2 until Rover 2's M1 is re-measured (the tree moved; at 17:59
# Rover 2 took a still-active zone 1 alert, drove to its OLD M1 and sprayed at nothing) and the operator OKs the number.
ZD_REPEAT_SETTLE_S = 15.0   # 2026-12-02: no M2 repeat until this long after ANY run ended (the spray count catches up)
R2_TAKES_ZONE1 = True        # 2026-12-02 18:3x operator OK: Rover 2 M1 re-measured = (460, 1740), tag R2-M1-TREE-20261202
ZD_SENSOR_LAST_F = os.path.expanduser("~/.local/state/fpms/r2_sensor_last_start.json")
# 2026-12-02 operator ("fix the dispatch auto-on now"): a 7 s Wi-Fi blip (router dropped the laptop, FPMS_Net moved
# ch6 -> ch11) looked like "Rover 2 came back online" and switched dispatch ON - M2 then ran by itself. Only a REAL
# reboot (Rover 2's boot_id changed; Cortex never saw the old one -> uptime under ZD_REBOOT_MAX_S) switches it ON now.
ZD_REBOOT_MAX_S = 180.0
# Maintenance hold: while this file exists NOTHING switches dispatch ON by itself (Cortex start, Rover 2 reboot).
# The operator's SENSORS button still works. Its text says who holds it and why.
ZD_HOLD_F = os.path.expanduser("~/.local/state/fpms/r2_dispatch_hold")


def _zd_hold():
    """The maintenance hold's reason, or None."""
    try:
        return (open(ZD_HOLD_F).read().strip() or "maintenance")[:120]
    except OSError:
        return None


ZD_STARTUP_S = 30.0        # 2026-11-05: a node first seen this long after Cortex started was switched on
                           # now: its first report counts as a fresh alert (its "ok" report can be lost
                           # before its Wi-Fi is up). Seen in the first 30 s = it was already in alert
                           # when Cortex started - still never drives (nodes report every <= 20 s).

# ZONE SCHEDULING (operator 2026-11-05): "Zone 2 is always Rover 2, Zone 1 priority is Rover 1, BUT if
# Rover 1 is refilling water, then Rover 2 does it. Zone 3 is always R1." And (asked the same day):
# Rover 1 off / its AUTO off / off FPMS_Net -> Rover 2 covers zone 1; Rover 1 busy on a mission -> it
# keeps priority and queues it.
# Both dispatchers hear a zone 1 alert (this one by UDP heartbeat, Rover 1's panel_map by ESP-NOW) and
# both ask zone1_owner(). The first ask decides; the other gets the same answer for Z1_DECIDE_S, so the
# rovers never both go, and never both stay because the state changed between the two asks.
# If the answer was Rover 1 but Rover 1's dispatcher never asks within Z1_CONFIRM_S (its ESP-NOW alert
# was lost), Rover 2 takes it: a zone 1 alert is never dropped between the two.
Z1_DECIDE_S = 20.0
# 2026-11-05 operator: "Rover 1 is water refilling after it gets home. You need to get Rover 2 to somehow
# recognise that, and then run M1". A zone 1 alert that is STILL ON while Rover 1 cannot take it
# (refilling, tank empty, AUTO off, off) -> Rover 2 runs M1, ONCE per alert (zone 1 has to clear and
# alert again before Rover 2 goes a second time). The edge rule above counts as that one run.
Z1_LEVEL_HOLD_S = 5.0      # Rover 1 must be unable this long (its refill really started, not a blip)
# 2026-12-02 ~20:20 operator: "It should start going to M1 the second Rover 1 is done spraying, and starting to go
# home" - Rover 1's dispatcher says "returning HOME from M1" right after its M1 leg (spray included) returned
R1_SPRAYED_HOME = "Rover 1 sprayed M1 and is driving HOME"
# 2026-12-02 20:3x v2 (after the 20:30 collision, operator: "start 3 seconds after its done spraying"): Rover 2 goes
# this long after Cortex first saw Rover 1 "returning HOME from M1" (1 s poll -> 3-4 s after the spray ended)
Z1_SPRAY_WAIT_S = 3.0
_R1HOME = {"since": None}


def _r1_home_since(pm):
    """When Cortex first saw Rover 1's current "returning HOME from M1" state, else None (and the clock is reset)."""
    try:
        st = str(pm._DISPATCH.get("state", ""))
    except Exception:                               # noqa: BLE001
        st = ""
    if st.startswith("returning HOME from M1"):
        if _R1HOME["since"] is None:
            _R1HOME["since"] = time.time()
        return _R1HOME["since"]
    _R1HOME["since"] = None
    return None
Z1_CONFIRM_S = 10.0
Z1_R2DOWN_GIVEBACK_S = 20.0   # 2026-12-02: a zone 1 M1 queued for a Rover 2 that went silent goes back to Rover 1
_Z1 = {"t": 0.0, "owner": None, "why": "", "asked": set()}
_z1_lock = threading.Lock()


def _ping(host, count=1):
    """Any reply from `host` in `count` pings, 1 s each."""
    try:
        return subprocess.run(["ping", "-c", str(count), "-i", "0.3", "-W", "2", host], stdout=subprocess.DEVNULL,
                              stderr=subprocess.DEVNULL, timeout=3 + count).returncode == 0
    except Exception:                                 # noqa: BLE001
        return False


def _r1_host(pm):
    """Rover 1's address from its panel_map (cached _resolve(), never blocks), else None."""
    if pm is None:
        return None
    host = None
    try:
        host = pm._resolve() if callable(getattr(pm, "_resolve", None)) else getattr(pm, "ROVER_FALLBACK_IP", None)
    except Exception:                                 # noqa: BLE001
        host = getattr(pm, "ROVER_FALLBACK_IP", None)
    return host or next((a.split("@", 1)[1] for a in getattr(pm, "SSH", []) if "@" in str(a)), None)


# 2026-12-02 (steps 1 + 9): Rover 1's reachability from a BACKGROUND pinger. The 4 + 4 blocking pings below made a
# zone 1 alert with Rover 1 OFF wait ~6 s before Rover 2 could go, and the zone 1 level rule repeated that wait inside
# the dispatcher loop (zone 2 waited behind it). Now one ping every R1_PING_EVERY_S in a thread; up = any reply in the
# last R1_UP_WINDOW_S - several pings, so one lost packet never hands zone 1 away (the 11-06 forest rule).
R1_PING_EVERY_S = 1.5
R1_UP_WINDOW_S = 8.0
_R1P = {"last_ok": 0.0, "since": None, "host": None}


def _r1_pinger():
    while True:
        try:
            host = _r1_host(sys.modules.get("cortex_panel_map"))
            if host != _R1P["host"]:
                _R1P.update(host=host, since=time.time(), last_ok=0.0)
            if host and _ping(host, 1):
                _R1P["last_ok"] = time.time()
        except Exception:                             # noqa: BLE001 - the pinger never dies
            pass
        time.sleep(R1_PING_EVERY_S)


def _r1_reachable(pm):
    """Rover 1 answers on FPMS_Net. By IP (panel_map's cached _resolve()), not fpms1.local: the Rover 1
    session saw mDNS fail while 192.168.137.60 still answered (2026-11-05). No host known = assume up.
    Instant while the background pinger is warm on this host; otherwise the old blocking check."""
    host = _r1_host(pm)
    if not host:
        return True
    now = time.time()
    if _R1P["host"] == host and _R1P["since"] is not None and now - _R1P["since"] >= R1_UP_WINDOW_S:
        return now - _R1P["last_ok"] < R1_UP_WINDOW_S
    # 2026-11-06 forest: Rover 1 was up but 2 quick pings both dropped (RTT 15-210 ms, 25 % loss there),
    # so zone 1 went to Rover 2. Now 4 pings, then 4 more: any single reply = up.
    return _ping(host, 4) or _ping(host, 4)


ZD_BOOT_WAIT_S = 60.0      # 2026-11-05: zone 2 alerted, M2 started, Rover 2 was off -> "No route to host"
                           # and the alert was used up. Now a queued mission waits while Rover 2 does not
                           # answer, and starts once it has answered for this long (its services boot).
ZD_HOLD_MAX_S = 600.0      # ...but an alert older than this is dropped, not driven to an hour later
ZD_PING_EVERY_S = 5.0
ZD_RETRY_S = 45.0          # 2026-11-21 audit A: a sensor start that failed before arming is retried this often...
ZD_RETRY_MAX = 4           # ...this many times, while the same alert is still on (and never past ZD_HOLD_MAX_S)
_R2 = {"at": 0.0, "up": None}


def _offline(n):
    """2026-12-02 operator "offline = no alert": the Zones panel marks a node silent for 65 s online=False - its alert
    sends no rover (its episode is kept: back online still in alert = the same alert)."""
    return n.get("online") is False


def _node_offline(nodes, name):
    return any(n.get("node") == name and _offline(n) for n in (nodes or []))


def _r2_up():
    """Rover 2 answers a ping (cached ZD_PING_EVERY_S)."""
    now = time.time()
    if _R2["up"] is None or now - _R2["at"] >= ZD_PING_EVERY_S:
        _R2.update(at=now, up=_ping(ROVER_HOST, 1))
    return _R2["up"]


_R2W = {"at": 0.0, "ok": False}


def _r2_warm_ready():
    """2026-12-01 operator step 1.5: a zone 2 alert sat 63 s in the queue because a short Wi-Fi blip made
    Rover 2 look "just booted" (ZD_BOOT_WAIT_S). Rover 2's warm M2 service rewrites ~/.m2warm/ready every
    second once its ROS stack, LiDAR, pose and bridge are up and a mission is pre-loaded - a fresh
    heartbeat means it can drive NOW, so the boot wait is skipped. Checked at most every 3 s."""
    now = time.time()
    if now - _R2W["at"] >= 3.0:
        rc, out, _ = _ssh('f=$HOME/.m2warm/ready; [ -f "$f" ] && echo $(( $(date +%s) - $(stat -c %Y "$f") ))', secs=5,
                          mux=True)
        try:
            ok = rc == 0 and int(out.strip().splitlines()[-1]) <= 10
        except (ValueError, IndexError):
            ok = False
        _R2W.update(at=now, ok=ok)
    return _R2W["ok"]


_R2S = {"at": 0.0, "state": None, "since": None, "detail": ""}
R2_SLEEP_POLL_S = 10.0


def _r2_sleep_poll(force=False):
    """2026-12-03 operator SLEEP buttons: Rover 2's sleep state = /run/fpms-sleep/state (absent = awake; a reboot is
    always awake). Polled by its own daemon thread every R2_SLEEP_POLL_S, never from state()."""
    now = time.time()
    if not force and now - _R2S["at"] < R2_SLEEP_POLL_S:
        return _R2S["state"]
    _R2S["at"] = now
    if not _r2_up():
        _R2S.update(state=None, since=None)
        return None
    rc, out, _ = _ssh("cat /run/fpms-sleep/state 2>/dev/null || echo awake", secs=5, mux=True)
    parts = ((out or "").strip().splitlines() or [""])[-1].split() if rc == 0 else []
    if parts:
        try:
            since = float(parts[1]) if len(parts) > 1 else None
        except ValueError:
            since = None
        _R2S.update(state=parts[0], since=since)
    return _R2S["state"]


def _r2_sleep_loop():
    while True:
        try:
            _r2_sleep_poll()
        except Exception:                     # noqa: BLE001
            pass
        time.sleep(R2_SLEEP_POLL_S)


threading.Thread(target=_r2_sleep_loop, daemon=True, name="r2-sleep-poll").start()


def _r1_cannot(pm=None):
    """(True, why) when Rover 1 cannot take zone 1 now, else (False, why). Reads Rover 1's panel_map."""
    pm = pm or sys.modules.get("cortex_panel_map")
    if pm is None or not hasattr(pm, "_DISPATCH"):
        return True, "Rover 1's panel is not loaded"
    if str(pm._DISPATCH.get("state", "")).startswith("refilling"):
        return True, "Rover 1 is refilling"
    since = _r1_home_since(pm)
    if since is not None and time.time() - since >= Z1_SPRAY_WAIT_S:
        return True, R1_SPRAYED_HOME              # 2026-12-02 operator: Rover 2 goes 3 s after Rover 1 is done spraying
    wc = getattr(pm, "_WC", None) or {}
    per = getattr(pm, "WATER_SPRAYS_PER_TANK", None)
    # 2026-11-15 (R1 session audit #1): Rover 1 also has a "refill due NOW" flag (M1 first after a refill/boot ->
    # refill at 1 of 2). Its panel's _wc_due() knows both rules; the spray count alone sent it out with an empty tank.
    try:
        due = bool(pm._wc_due()) if hasattr(pm, "_wc_due") else (per is not None and int(wc.get("sprays", 0)) >= per)
    except Exception:                                   # noqa: BLE001 - never let a water read decide "can go"
        due = per is not None and int(wc.get("sprays", 0)) >= per
    # 2026-12-02 operator ("it should never refuse if its pump is dry, because it can still go and spray"): a DUE refill
    # is no reason to hand zone 1 to Rover 2 - Rover 1 drives now (no spray if its tank is used up) and refills after.
    # Only a refill RUNNING now (above) counts.
    if not (getattr(pm, "_AUTO", None) or {}).get("on"):
        return True, "Rover 1's AUTO is off"
    # 2026-12-02: Rover 1's own sensor runs are switched off in its panel (DISPATCH_ENABLED = set() since 11-24) -
    # it logs a zone 1 alert and never drives, so Rover 2 takes zone 1 now, not after Z1_CONFIRM_S.
    en = getattr(pm, "DISPATCH_ENABLED", None)
    if en is not None and "M1" not in en:
        return True, "Rover 1's sensor runs are off (its Cortex DISPATCH_ENABLED has no M1)"
    if not _r1_reachable(pm):
        return True, "Rover 1 does not answer on FPMS_Net (off?)"
    return False, ("Rover 1 has priority (busy: it queues it)" if pm._DISPATCH.get("busy")
                   else "Rover 1 has priority")


def zone1_owner(asker=""):
    """("R1" | "R2", why) for a zone 1 alert, the same answer to both dispatchers."""
    with _z1_lock:
        now = time.time()
        if _Z1["owner"] and now - _Z1["t"] < Z1_DECIDE_S:
            _Z1["asked"].add(asker)
            return _Z1["owner"], "%s (decided %.0f s ago)" % (_Z1["why"], now - _Z1["t"])
        cannot, why = _r1_cannot()
        # 2026-12-02 (Rover 2 off 14:33-14:54, zone 1 parked on it for 20 min): Rover 2 takes zone 1 only if it
        # answers; otherwise the alert stays Rover 1's - it goes as soon as it can (e.g. after its refill).
        if cannot and not _r2_up():
            cannot, why = False, "%s, but Rover 2 does not answer on FPMS_Net - zone 1 stays Rover 1's" % why
        if cannot and not R2_TAKES_ZONE1:
            cannot, why = False, "%s, but Rover 2's M1 is not re-measured since the tree moved - zone 1 stays Rover 1's" % why
        _Z1.update(t=now, owner="R2" if cannot else "R1", why=why, asked={asker})
        RUN._add("[ZONE 1: %s -> %s, asked by %s]" % (why, "Rover 2" if cannot else "Rover 1", asker or "?"))
        return _Z1["owner"], why


def _z1_take_over(why):
    """Rover 1 was given zone 1 but never heard it: hand it to Rover 2 for the rest of the decision."""
    if not R2_TAKES_ZONE1:                       # 2026-12-02 18:05: not until Rover 2's M1 is re-measured
        return
    with _z1_lock:
        _Z1.update(owner="R2", why=why)


class ZoneDispatch:
    def __init__(self):
        # 2026-11-06 operator: "every boot, without me having to inform you agents, ... ready for the full
        # mission test". Sensor dispatch was OFF at boot because an OFF from the night before was saved
        # (ZD_STATE). It now starts ON on every Cortex start; OFF on the R2 page lasts until the next start.
        self.enabled = True
        if _zd_hold():                 # 2026-12-02: maintenance hold - start OFF
            self.enabled = False
        self.r2_boot_id = None         # 2026-12-02: Rover 2's boot_id while it was last seen up (reboot vs blip)
        self.r2_boot_chk = 0.0         # when it was last read
        self.prev = {}                 # node -> last alert flag seen
        self.queue = []                # modes waiting, oldest first
        self.status = "starting"
        self.events = []
        self.started = 0.0
        self.last_end = {}             # mode -> when its last run ended (cooldown)
        self.sensor_start = {}         # mode -> when the sensor last STARTED it (ZD_SENSOR_EVERY_S)
        try:
            import json as _j
            with open(ZD_SENSOR_LAST_F) as f_:
                self.sensor_start = {k: float(v) for k, v in (_j.load(f_) or {}).items()}
        except (OSError, ValueError, TypeError, AttributeError):
            self.sensor_start = {}
        self.z1_wait = None            # (when, node): zone 1 given to Rover 1, waiting for it to ask too
        self.t0 = time.time()          # when this dispatcher started (ZD_STARTUP_S)
        self.r2_since = None           # Rover 2 answering since (None = not answering / not checked yet)
        self.queued_at = {}            # mode -> when its alert was queued (ZD_HOLD_MAX_S)
        self.r2_was_down = False       # seen unreachable since this dispatcher started
        self.r2_seen_down = False      # _r2_boot_watch: Rover 2 was off, so its return is a boot
        self.alert_since = {}          # node -> when its current alert began (one alert = one episode)
        self.z1_served = None          # alert_since of the zone 1 episode Rover 2 already took
        self.z1_cannot_since = None    # level rule: Rover 1 unable since
        self.z1_last = None            # (when, episode) Rover 2 last queued M1 for zone 1 - read by panel_map
        self.q_src = {}                # mode -> (node, alert episode, first queued) - audit A
        self.tries = {}                # mode -> retries used for that episode
        self.retry_at = {}             # mode -> not before this time
        self.inflight = None           # (mode, RUN.started, src, tries) of the last sensor start

    def _ev(self, text):
        self.events.append(time.strftime("%H:%M:%S ") + text)
        del self.events[:-20]
        RUN._add("[SENSOR: %s]" % text)

    def set_enabled(self, on):
        self.enabled = bool(on)
        if not self.enabled:
            self.queue = []
        try:
            import json as _j
            os.makedirs(os.path.dirname(ZD_STATE), exist_ok=True)
            with open(ZD_STATE, "w") as f:
                _j.dump({"enabled": self.enabled}, f)
        except OSError:
            pass
        self._ev("sensor dispatch %s" % ("ON" if self.enabled else "OFF (queue cleared)"))

    def _z1_level(self, nodes):
        """A zone 1 alert still ON while Rover 1 cannot take it: Rover 2 runs M1, once per alert."""
        pm_ = sys.modules.get("cortex_panel_map")   # 2026-12-02 v2: keep the 3 s clock running every tick
        if pm_ is not None and hasattr(pm_, "_DISPATCH"):
            _r1_home_since(pm_)
        if not R2_TAKES_ZONE1:                   # 2026-12-02 18:05: not until Rover 2's M1 is re-measured
            self.z1_cannot_since = None
            return
        z1 = [n for n in nodes if str(n.get("zone")) == "1" and n.get("alert") and n.get("node") in self.alert_since
              and not _offline(n)]                # 2026-12-02: an offline node's alert counts as none
        if not z1 or not self.enabled:
            self.z1_cannot_since = None
            return
        name = z1[0]["node"]
        ep = self.alert_since[name]
        if self.z1_served == ep or "m1" in self.queue or (RUN.running() and RUN.snapshot()["mode"] == "m1"):
            self.z1_cannot_since = None
            return
        cannot, why = _r1_cannot()
        if not cannot:
            self.z1_cannot_since = None
            return
        if not _r2_up():                  # 2026-12-02: never park zone 1 on a Rover 2 that is off
            self.z1_cannot_since = None
            if getattr(self, "z1_r2down_ep", None) != ep:
                self.z1_r2down_ep = ep
                self._ev("%s still in ALERT - Rover 1 cannot now (%s) and Rover 2 does not answer on FPMS_Net - "
                         "zone 1 stays Rover 1's" % (name, why))
            return
        now = time.time()
        instant = why == R1_SPRAYED_HOME            # 2026-12-02: already waited Z1_SPRAY_WAIT_S - no 5 s hold
        if self.z1_cannot_since is None:
            self.z1_cannot_since = now
            if not instant:
                return
        if now - self.z1_cannot_since < Z1_LEVEL_HOLD_S and not instant:
            return
        if self._cooling("m1") > 0:
            return
        self.z1_cannot_since = None
        self.z1_served = ep
        self.z1_last = (now, ep)
        _z1_take_over(why)
        self.queue.append("m1")
        self.q_src["m1"] = (name, ep, now); self.tries["m1"] = 0
        self._ev("%s still in ALERT and %s - Rover 2 takes zone 1, M1 queued" % (name, why))

    def _level_repeat(self, nodes):
        """2026-12-02 18:05 operator "every 5 min, no limit": a zone of Rover 2's (zone 2 -> M2) that STAYS in alert gets
        another sensor run once ZD_SENSOR_EVERY_S passed since the last sensor START - also an alert that came while
        dispatch was OFF or inside the 5 min (the edge path drops those). At most one try per 5 min, started or not;
        only while Rover 2 answers. Zone 1 is never here (Rover 1's own every-5-min rule; _z1_level)."""
        if not self.enabled or time.time() - self.t0 < ZD_STARTUP_S:
            return
        # 2026-12-02: never queue a repeat during a run or right after it - the tank count is only current once
        # AUTO has counted that run's spray (a repeat queued at 2 of 3 during a run would start at 3 of 3)
        if RUN.running() or time.time() - (RUN.ended or 0.0) < ZD_REPEAT_SETTLE_S:
            return
        tried = self.__dict__.setdefault("level_try", {})
        reps = self.__dict__.setdefault("q_repeat", set())
        for n in nodes:
            name = n.get("node")
            try:
                zone = int(n.get("zone"))
            except (TypeError, ValueError):
                continue
            mode = ZONE_MISSION.get(zone)
            if mode is None or zone == 1 or not n.get("alert") or name not in self.alert_since or _offline(n):
                continue
            if mode in self.queue or self._cooling(mode) > 0:
                continue
            # 2026-12-02 ~18:12 the REPEAT stopped at SPRAYS_PER_TANK ("repeat only while it has water").
            # 2026-12-03 ~16:15 operator: "it should never refuse" - it repeats at ANY tank count and sprays.
            now = time.time()
            if now - tried.get(mode, 0.0) < _zd_every(mode):
                continue
            if not _r2_up():
                continue
            sdn = sys.modules.get("cortex_panel_sdn")
            if sdn is not None and hasattr(sdn, "admit"):
                ok_, why_ = sdn.admit(name, zone)
                if not ok_:
                    continue
            tried[mode] = now
            self.queue.append(mode)
            reps.add(mode)
            self.q_src[mode] = (name, self.alert_since.get(name), now); self.tries[mode] = 0
            self._ev("%s still in ALERT - %s again (every %d min while the alert stays on)"
                     % (name, ZONE_LABEL[mode], _zd_every(mode) // 60))

    def _nodes(self):
        import sys as _s
        zm = _s.modules.get("cortex_panel_zones")
        if zm is None or not hasattr(zm, "state"):
            return None
        return (zm.state() or {}).get("nodes") or []

    def _cooling(self, mode):
        """Seconds a SENSOR start of this mission must still wait (0 = free): it is running now, or the sensor
        started it less than ZD_SENSOR_EVERY_S (5 min) ago. Buttons never come through here."""
        snap = RUN.snapshot()
        if snap["mode"] == mode and RUN.running():
            return _zd_every(mode)
        return max(0.0, _zd_every(mode) - (time.time() - self.sensor_start.get(mode, 0.0)))

    def _cool_txt(self):
        """' | sensor cooldown: M1 3m12s' for the status line, or ''."""
        left = [(ZONE_LABEL[m], self._cooling(m)) for m in ("m1", "go")]
        left = ["%s %dm%02ds" % (n, int(c) // 60, int(c) % 60) for n, c in left if c > 0]
        return ((" | sensor cooldown (one sensor trip: M2 every %d min, M1 every %d min): "
                 % (_zd_every("go") // 60, _zd_every("m1") // 60)) + ", ".join(left)) if left else ""

    def _r2_boot_watch(self):
        """2026-11-06 operator: "next boot, it's ready to test full mission even without me telling it".
        Cortex kept running while Rover 2 was off, so an OFF set on the R2 page survived the rover's
        reboot. Rover 2 coming back online (it did not answer, now it does) switches dispatch ON."""
        up = _r2_up()
        if up is False:
            self.r2_seen_down = True
            return
        if not up:
            return
        now = time.time()
        if not self.r2_seen_down:
            # 2026-12-02: remember this boot's id while Rover 2 is up, so its return can tell reboot from Wi-Fi blip
            if self.r2_boot_id is None and now - self.r2_boot_chk >= 10.0:
                self.r2_boot_chk = now
                self.r2_boot_id = self._r2_boot()[0]
            return
        # it did not answer, now it does
        if self.enabled:
            self.r2_seen_down = False
            self.r2_boot_id = None
            return
        if now - self.r2_boot_chk < 5.0:
            return                     # could not read it a moment ago - try again shortly
        self.r2_boot_chk = now
        bid, up_s = self._r2_boot()
        if bid is None:
            return                     # ssh not through yet - keep r2_seen_down, retry
        old = self.r2_boot_id
        rebooted = (bid != old) if old else (up_s is not None and up_s < ZD_REBOOT_MAX_S)
        self.r2_seen_down = False
        self.r2_boot_id = bid
        up_txt = ("%d s" % up_s) if up_s is not None and up_s < 120 else ("%.0f min" % (up_s / 60.0) if up_s else "?")
        if not rebooted:
            self._ev("Rover 2 is back after a network drop (up %s, not a reboot) - sensor dispatch stays OFF" % up_txt)
            return
        hold = _zd_hold()
        if hold:
            self._ev("Rover 2 rebooted (up %s) - sensor dispatch HELD OFF (%s)" % (up_txt, hold))
            return
        self.set_enabled(True)
        self._ev("Rover 2 rebooted (up %s) - sensor dispatch switched ON for the next test" % up_txt)

    def _r2_boot(self):
        """(boot_id, uptime s) of Rover 2, or (None, None)."""
        rc, out, _ = _ssh("cat /proc/sys/kernel/random/boot_id /proc/uptime", secs=5, mux=True)
        lines = out.strip().splitlines() if rc == 0 else []
        if len(lines) < 2 or len(lines[-2].strip()) < 30:
            return None, None
        try:
            return lines[-2].strip(), float(lines[-1].split()[0])
        except (ValueError, IndexError):
            return lines[-2].strip(), None

    def tick(self):
        self._r2_boot_watch()
        nodes = self._nodes()
        if nodes is None:
            self.status = "Zones panel not loaded"
            return
        for n in nodes:
            name, alert = n.get("node"), bool(n.get("alert"))
            try:
                zone = int(n.get("zone"))
            except (TypeError, ValueError):
                continue
            if _offline(n):
                # 2026-12-02 operator "offline = no alert": nothing is sent for a silent node; prev / alert_since stay
                # as they were, so back online still in alert is the same alert (no new edge, no extra run)
                offl = self.__dict__.setdefault("off_logged", {})
                if alert and ZONE_MISSION.get(zone) and offl.get(name) != self.alert_since.get(name):
                    offl[name] = self.alert_since.get(name)
                    self._ev("%s is silent (offline %.0f s) - its ALERT counts as none: Rover 2 is not sent until it "
                             "reports again" % (name, float(n.get("age") or 0.0)))
                continue
            was = self.prev.get(name)
            if alert and not was:
                self.alert_since[name] = time.time()
            elif not alert:
                self.alert_since.pop(name, None)
            if was is None and time.time() - self.t0 > ZD_STARTUP_S:
                was = False            # a node switched on while Cortex runs: first report counts
                if alert:
                    self._ev("%s came online already in ALERT - counted as a new alert" % name)
            self.prev[name] = alert
            mode = ZONE_MISSION.get(zone)
            if mode is None or not alert or was is not False:
                continue                 # not ours / not in alert / not a fresh ok -> ALERT edge
            if zone == 1:
                owner, why = zone1_owner("Rover 2")
                if owner != "R2":
                    self._ev("%s ALERT (zone 1) -> Rover 1 has it (%s) - Rover 2 stays" % (name, why))
                    self.z1_wait = (time.time(), name)
                    continue
                self._ev("%s ALERT (zone 1) -> Rover 2 takes it: %s" % (name, why))
                self.z1_served = self.alert_since.get(name)
                self.z1_last = (time.time(), self.z1_served)
            if not self.enabled:
                self._ev("%s ALERT (zone %d) - dispatch is OFF, not driving" % (name, zone))
                continue
            # SDN VNF chain (panel_sdn): classify -> quarantine -> rate meter. Quarantine
            # and the meter start OFF (operator: no hidden rules); an SDN fault admits.
            sdn = sys.modules.get("cortex_panel_sdn")
            if sdn is not None and hasattr(sdn, "admit"):
                ok_, why_ = sdn.admit(name, zone)
                if not ok_:
                    self._ev("%s ALERT dropped by the SDN chain: %s" % (name, why_))
                    continue
            if mode in self.queue:
                self._ev("%s ALERT - %s already queued" % (name, ZONE_LABEL[mode]))
                continue
            cool = self._cooling(mode)
            if cool > 0:
                self._ev("%s ALERT ignored - %s sensor cooldown (%s)" % (name, ZONE_LABEL[mode],
                         "it is running" if RUN.running() and RUN.snapshot()["mode"] == mode
                         else "one sensor trip every %d min - %dm%02ds left; the button still works"
                         % (_zd_every(mode) // 60, int(cool) // 60, int(cool) % 60)))
                continue
            self.queue.append(mode)
            self.q_src[mode] = (name, self.alert_since.get(name), time.time()); self.tries[mode] = 0
            self._ev("%s ALERT (zone %d) -> %s queued" % (name, zone, ZONE_LABEL[mode]))
        self._retry_check()
        self._z1_level(nodes)
        self._level_repeat(nodes)
        if self.z1_wait and time.time() - self.z1_wait[0] >= Z1_CONFIRM_S:
            t0, name = self.z1_wait
            self.z1_wait = None
            if _node_offline(nodes, name):                            # 2026-12-02 offline = no alert
                self._ev("%s went silent before Rover 1 took the zone 1 alert - an offline sensor's alert counts as "
                         "none: no rover is sent" % name)
            elif "Rover 1" not in _Z1["asked"] and not _r2_up():     # 2026-12-02
                self._ev("%s: Rover 1 never heard the zone 1 alert in %.0f s, and Rover 2 does not answer on "
                         "FPMS_Net either - left with Rover 1" % (name, Z1_CONFIRM_S))
            elif "Rover 1" not in _Z1["asked"] and not R2_TAKES_ZONE1:
                self._ev("%s: Rover 1 never heard the zone 1 alert in %.0f s - left with Rover 1 (Rover 2's M1 is not "
                         "re-measured since the tree moved)" % (name, Z1_CONFIRM_S))
            elif "Rover 1" not in _Z1["asked"]:
                why = "Rover 1 never heard the zone 1 alert in %.0f s" % Z1_CONFIRM_S
                _z1_take_over(why)
                if not self.enabled:
                    self._ev("%s: %s - Rover 2's dispatch is OFF, not driving" % (name, why))
                elif "m1" in self.queue or self._cooling("m1") > 0:
                    self._ev("%s: %s - M1 already queued or cooling down" % (name, why))
                else:
                    self.queue.append("m1")
                    self.q_src["m1"] = (name, self.alert_since.get(name), time.time()); self.tries["m1"] = 0
                    self.z1_served = self.alert_since.get(name)
                    self.z1_last = (time.time(), self.z1_served)
                    self._ev("%s: %s - Rover 2 takes it, M1 queued" % (name, why))
        if not self.enabled:
            self.status = "OFF - zone alerts are logged, never driven"
            return
        if not self.queue:
            self.status = ("ON - waiting for a zone alert (zone 2 -> M2, again every %d min while it stays on; "
                           % (_zd_every("go") // 60)
                           + ("zone 1 -> M1 when Rover 1 cannot: refilling right now, AUTO off or off)" if R2_TAKES_ZONE1
                              else "zone 1 is Rover 1's only until Rover 2's M1 is re-measured)")
                           + self._cool_txt())
            return
        nxt = ZONE_LABEL[self.queue[0]]
        ra = self.retry_at.get(self.queue[0], 0.0)
        if time.time() < ra:
            self.status = "%s queued - retrying in %.0f s (the last start failed before it moved)" % (nxt, ra - time.time())
            return
        if RUN.running():
            self.status = "%s queued - after the running %s" % (nxt, RUN.snapshot()["mode"])
            return
        if RUN.ended and time.time() - RUN.ended < ZD_GAP_S:
            self.status = "%s queued - starting in %.0f s" % (nxt, ZD_GAP_S - (time.time() - RUN.ended))
            return
        if AUTO.queued or AUTO.status.startswith("mission ended"):
            self.status = "%s queued - after the water refill" % nxt
            return
        now = time.time()
        for m in self.queue:
            self.queued_at.setdefault(m, now)
        for m in list(self.queued_at):
            if m not in self.queue:
                del self.queued_at[m]
        if not _r2_up():
            self.r2_since = None
            self.r2_was_down = True
            # 2026-12-02: a zone 1 M1 Rover 2 took, then Rover 2 went silent -> give it back to Rover 1 (a short
            # Wi-Fi blip keeps it: only after Z1_R2DOWN_GIVEBACK_S of silence)
            if getattr(self, "r2_down_t", None) is None:
                self.r2_down_t = now
            src_ = self.q_src.get("m1")
            if ("m1" in self.queue and self.z1_last is not None and src_ is not None and src_[1] == self.z1_last[1]
                    and now - self.r2_down_t >= Z1_R2DOWN_GIVEBACK_S):
                self.queue.remove("m1")
                for d_ in (self.queued_at, self.q_src, self.tries, self.retry_at):
                    d_.pop("m1", None)
                self.z1_last = None
                with _z1_lock:
                    _Z1.update(owner=None, t=0.0)
                self._ev("M1 for zone 1 handed back to Rover 1: Rover 2 has not answered on FPMS_Net for %.0f s"
                         % (now - self.r2_down_t))
            old = [m for m in self.queue if now - self.queued_at[m] > ZD_HOLD_MAX_S]
            for m in old:
                self.queue.remove(m); del self.queued_at[m]
                self._ev("%s dropped: Rover 2 was unreachable for %.0f min" % (ZONE_LABEL[m], ZD_HOLD_MAX_S / 60))
            if self.queue:
                self.status = "%s queued - waiting for Rover 2 (it does not answer on FPMS_Net)" % ZONE_LABEL[self.queue[0]]
            return
        self.r2_down_t = None                 # 2026-12-02: answering again
        if self.r2_since is None:
            # first answer: if it was never seen down, it has been up all along
            self.r2_since = now - ZD_BOOT_WAIT_S if self.r2_was_down is False else now
        if now - self.r2_since < ZD_BOOT_WAIT_S:
            if _r2_warm_ready():
                self._ev("Rover 2 answers and its mission is pre-loaded - starting now, no %.0f s boot wait" % ZD_BOOT_WAIT_S)
                self.r2_since = now - ZD_BOOT_WAIT_S
            else:
                self.status = "%s queued - Rover 2 just came online, starting in %.0f s" % (nxt, ZD_BOOT_WAIT_S - (now - self.r2_since))
                return
        reps = self.__dict__.setdefault("q_repeat", set())
        if self.queue[0] in reps:
            # 2026-12-02: a REPEAT re-checks the tank count when it comes up to start (another run may have used the
            # last spray since it was queued); wait until that run's spray is counted
            if RUN.running() or time.time() - (RUN.ended or 0.0) < ZD_REPEAT_SETTLE_S:
                self.status = "%s repeat queued - waiting for the last run's spray to be counted" % nxt
                return
            # 2026-12-03 operator "it should never refuse": no tank-count drop here any more (the settle wait stays)
        mode = self.queue.pop(0)
        reps.discard(mode)
        self.queued_at.pop(mode, None)
        self.retry_at.pop(mode, None)
        src, tries = self.q_src.pop(mode, None), self.tries.pop(mode, 0)
        if src is not None and _node_offline(self._nodes(), src[0]):
            self._ev("%s dropped: %s went silent (offline) - an offline sensor's alert counts as none"
                     % (ZONE_LABEL[mode], src[0]))
            return
        if tries > 0 and src is not None and self.alert_since.get(src[0]) != src[1]:
            self._ev("%s retry dropped: %s is no longer in that alert" % (ZONE_LABEL[mode], src[0]))
            return
        # 2026-12-02 step 1: the zone node's alert packet time (panel_zones alert_since) -> the TIMING line
        t_pkt = None
        try:
            zm_ = sys.modules.get("cortex_panel_zones")
            for n_ in ((zm_.state() or {}).get("nodes") or []) if zm_ is not None else []:
                if src is not None and n_.get("node") == src[0] and n_.get("alert_since"):
                    t_pkt = float(n_["alert_since"])
        except Exception:                     # noqa: BLE001
            t_pkt = None
        r = RUN.start(mode, by="sensor", t_trigger=t_pkt)
        if r.get("ok") is False:
            self._ev("%s NOT started: %s" % (ZONE_LABEL[mode], r.get("error")))
            self._requeue(mode, src, tries, r.get("error") or "refused")
        else:
            self._ev("%s started by the sensor (next sensor start of %s in %d min at the earliest)"
                     % (ZONE_LABEL[mode], ZONE_LABEL[mode], _zd_every(mode) // 60))
            self.started = time.time()
            self.sensor_start[mode] = self.started
            try:
                import json as _j
                os.makedirs(os.path.dirname(ZD_SENSOR_LAST_F), exist_ok=True)
                with open(ZD_SENSOR_LAST_F, "w") as f_:
                    _j.dump(self.sensor_start, f_)
            except OSError:
                pass
            self.inflight = (mode, RUN.started, src, tries)

    def loop(self):
        while True:
            try:
                self.tick()
            except Exception as e:                    # noqa: BLE001
                self.status = "error: %s" % e
            # 2026-12-02 step 1: wake at once on a zone node's ok -> ALERT edge (panel_zones), else poll as before
            ev = getattr(sys.modules.get("cortex_panel_zones"), "ALERT_EDGE", None)
            if ev is not None:
                ev.wait(ZD_POLL_S); ev.clear()
            else:
                time.sleep(ZD_POLL_S)

    def _requeue(self, mode, src, tries, why):
        """Audit A: put a failed sensor start back while ITS alert is still on (same episode)."""
        if src is None or not self.enabled or mode in self.queue:
            return
        node, ep, first = src
        if ep is None or self.alert_since.get(node) != ep:
            self._ev("%s not retried: %s is no longer in that alert" % (ZONE_LABEL[mode], node))
            return
        if tries >= ZD_RETRY_MAX or time.time() - first > ZD_HOLD_MAX_S:
            self._ev("%s GAVE UP after %d retries (%s) - press the mission button" % (ZONE_LABEL[mode], tries, why))
            return
        self.queue.append(mode)
        self.q_src[mode], self.tries[mode] = src, tries + 1
        self.retry_at[mode] = time.time() + ZD_RETRY_S
        self._ev("%s did not start (%s) - %s still in ALERT, retry %d of %d in %.0f s"
                 % (ZONE_LABEL[mode], why, node, tries + 1, ZD_RETRY_MAX, ZD_RETRY_S))

    def _retry_check(self):
        """Audit A: the last sensor start ended - if it failed BEFORE the rover ever armed, retry it."""
        f = self.inflight
        if f is None or RUN.running():
            return
        mode, t_start, src, tries = f
        self.inflight = None
        if RUN.started != t_start or RUN.rc in (0, None):
            return
        if RUN.stop_t >= t_start:
            return                       # the operator pressed STOP: meant
        if RUN.armed_this_run():
            self._ev("%s ended exit %s after it armed - not retried (it may not be at HOME)" % (ZONE_LABEL[mode], RUN.rc))
            return
        self._requeue(mode, src, tries, "exit %s before it moved" % RUN.rc)

    def reset_timer(self, mode):
        """2026-12-02 operator: RESET M2 TIMER - forget the last SENSOR start of this mission (the 5-min cooldown and the
        every-5-min repeat's last try), so the next zone alert - or one still on - starts it at once. The tank count,
        dispatch ON/OFF, a running mission and an offline node still gate it as always."""
        was = self._cooling(mode)
        self.sensor_start.pop(mode, None)
        self.__dict__.setdefault("level_try", {}).pop(mode, None)
        try:
            import json as _j
            os.makedirs(os.path.dirname(ZD_SENSOR_LAST_F), exist_ok=True)
            with open(ZD_SENSOR_LAST_F, "w") as f_:
                _j.dump(self.sensor_start, f_)
        except Exception:                     # noqa: BLE001
            pass
        lab = ZONE_LABEL[mode]
        zone = [z for z, m in ZONE_MISSION.items() if m == mode]
        nodes = self._nodes() or []
        live = [n for n in nodes if zone and str(n.get("zone")) == str(zone[0]) and n.get("alert") and not _offline(n)]
        if RUN.running() and RUN.snapshot()["mode"] == mode:
            nxt = "%s is running now - the timer starts again from 0 once a sensor starts it" % lab
        elif not self.enabled:
            nxt = "sensors are OFF - turn them ON and a zone alert starts %s at once" % lab
        elif live:
            nxt = "zone %s is IN ALERT now - %s starts within a few seconds" % (zone[0], lab)
        else:
            nxt = "the next zone %s alert starts %s at once" % (zone[0] if zone else "?", lab)
        self._ev("%s sensor timer RESET by the operator (%s left) - %s" % (lab, "%dm%02ds" % (int(was) // 60, int(was) % 60)
                                                                         if was > 0 else "none", nxt))
        return was, nxt

    def snapshot(self):
        return {"enabled": self.enabled, "status": self.status, "hold": _zd_hold(),
                "queue": [ZONE_LABEL[m] for m in self.queue], "events": self.events[-8:],
                "map": {"zone %d" % z: ZONE_LABEL[m] for z, m in ZONE_MISSION.items()},
                # 2026-12-02: seconds left on each mission's 5-min SENSOR timer (the RESET M2 TIMER button)
                "cooldown": {ZONE_LABEL[m]: round(self._cooling(m)) for m in ("go", "m1")}}


ZD = ZoneDispatch()
threading.Thread(target=ZD.loop, name="sensor-dispatch", daemon=True).start()
threading.Thread(target=_r1_pinger, name="r1-ping", daemon=True).start()   # 2026-12-02: zone 1 owner is instant
threading.Thread(target=R2MUX.loop, name="r2-ssh-keep", daemon=True).start()   # 2026-12-02 step 1


def state() -> dict:
    return {
        "host": ROVER_HOST,
        "missions": {k: {"label": v["label"], "moves": v["moves"]}
                     for k, v in MISSIONS.items()},
        "services": SERVICES,
        "mission": RUN.snapshot(),
        "auto_refill": AUTO.snapshot(),
        "sensor_dispatch": ZD.snapshot(),
        "sleep": {"state": _R2S["state"], "since": _R2S["since"], "detail": _R2S["detail"]},   # 2026-12-03 SLEEP
        "preflight": dict(_PF),
        "power": {
            # Surfaced as data so the UI cannot quietly render a button that
            # does nothing. Confirmed on the rover, not assumed: eth0 is
            # DOWN/NO-CARRIER with wake-on-LAN 'd', wlan0 has no ethtool WoL
            # support at all, there is no relay/GPIO/smart-plug, and it is fed
            # from a USB-PD source with no software-controllable path.
            "remote_power_on": False,
            "why": "rover is WiFi-only; no WoL, no relay, no smart plug, "
                   "USB-PD supply with no software path",
            "how": "shutting down is easy; powering on needs the physical switch",
            "would_need": "external hardware - a WiFi smart plug or relay "
                          "upstream of the USB-PD supply",
        },
    }


def act_start(params):
    mode = str(params.get("mode", ""))
    if mode == "refill":
        AUTO.blocked = None            # operator ran refill by hand: auto may try again
    return RUN.start(mode)


def act_sensor_reset(params):
    """RESET M2 TIMER (2026-12-02 operator): {"mission": "M2"} (default) or "M1"."""
    m = str(params.get("mission", "M2")).strip().lower()
    mode = {"m2": "go", "go": "go", "m1": "m1"}.get(m)
    if mode is None:
        return {"ok": False, "error": "mission must be M2 or M1"}
    was, nxt = ZD.reset_timer(mode)
    return {"ok": True, "mission": ZONE_LABEL[mode], "was_s": round(was),
            "detail": "%s sensor timer reset (%s left) - %s" % (
                ZONE_LABEL[mode], ("%dm%02ds" % (int(was) // 60, int(was) % 60)) if was > 0 else "nothing", nxt)}


def act_tankfull(params):
    """TANK FULL - the operator filled Rover 2's tank by hand (2026-11-20: count + manual refills only)."""
    was = AUTO.sprays
    AUTO._set_sprays(0, "TANK FULL by the operator (was %d of %d)" % (was, SPRAYS_PER_TANK))
    AUTO.blocked, AUTO.queued = None, False
    return {"ok": True, "detail": "tank full: 0 of %d sprays used (was %d)" % (SPRAYS_PER_TANK, was)}


def act_autorefill(params):
    AUTO.enabled = bool(params.get("on", True))
    _auto_save(AUTO.enabled)
    if AUTO.enabled:
        AUTO.blocked = None
    return {"ok": True, "enabled": AUTO.enabled}


def act_stop(params):
    # STOP also empties the sensor queue: a stopped mission must not be followed by
    # the next queued one driving off by itself
    if ZD.queue:
        ZD._ev("STOP pressed - queue cleared (%s)" % ", ".join(ZONE_LABEL[m] for m in ZD.queue))
        ZD.queue = []
    ZD.inflight = None                 # audit A: never retry what the operator stopped
    ZD.retry_at.clear()
    return RUN.stop()


# ---- PRE-FLIGHT (operator 2026-10-27: "at competition nothing fails"): every check in
# one press - tools/r2_preflight.py (moves nothing, sprays nothing), ~30 s.
PREFLIGHT = os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))), "tools", "r2_preflight.py")
_PF = {"running": False, "t": 0.0, "result": None}


def _run_preflight():
    import json as _j
    try:
        p = subprocess.run(["python3", os.path.expanduser("~/.local/bin/r2-preflight")
                            if os.path.exists(os.path.expanduser("~/.local/bin/r2-preflight")) else PREFLIGHT,
                            "--json"], capture_output=True, text=True, timeout=240)
        line = [l for l in p.stdout.splitlines() if l.startswith("{")][-1]
        res = _j.loads(line)
    except Exception as e:                    # noqa: BLE001
        res = {"verdict": "NOT READY", "fails": 1, "warns": 0,
               "results": [{"level": "FAIL", "check": "pre-flight", "detail": "could not run: %s" % e, "fix": ""}]}
    _PF.update({"running": False, "t": time.time(), "result": res})
    RUN._add("[PRE-FLIGHT: %s - %d FAIL, %d WARN]" % (res.get("verdict"), res.get("fails", 0), res.get("warns", 0)))


def act_preflight(params):
    if _PF["running"]:
        return {"ok": False, "error": "pre-flight already running - one moment"}
    _PF["running"] = True
    threading.Thread(target=_run_preflight, daemon=True).start()
    return {"ok": True, "detail": "pre-flight running (~3 s) - moves nothing"}


def act_sensors(params):
    ZD.set_enabled(bool(params.get("on", not ZD.enabled)))
    return {"ok": True, "enabled": ZD.enabled}


def act_restart(params):
    unit = str(params.get("unit", ""))
    spec = SERVICES.get(unit)
    if spec is None:
        return {"ok": False, "error": "unit not in the whitelist",
                "allowed": sorted(SERVICES)}
    # `unit` is a validated KEY, so it never reaches the shell as free text.
    rc, out, err = _ssh("sudo systemctl restart {u}.service; "
                        "systemctl is-active {u}.service".format(u=unit), secs=30)
    active = out.strip().splitlines()[-1] if out.strip() else ""
    RUN._add("[%s: %s]" % (unit, "restarted, now " + active if rc == 0
                           else "FAILED rc=%d %s" % (rc, err.strip()[:120])))
    return {"ok": rc == 0, "unit": unit, "active": active, "rc": rc,
            "stderr": err.strip()[:300]}


def act_shutdown(params):
    """Power the rover down. Requires an explicit token.

    Not a nicety: there is no remote power-on, so an accidental shutdown costs
    someone a walk to the robot. The UI asks, and the token proves it asked.
    """
    if str(params.get("confirm", "")) != "SHUTDOWN":
        return {"ok": False, "error": "confirmation required",
                "detail": "there is NO remote power-on - this needs a physical "
                          "switch to undo"}
    rc, out, err = _ssh("sudo shutdown -h now", secs=20)
    RUN._add("[shutdown -h now sent to the rover]")
    # shutdown drops the link, so a non-zero rc here is expected and is not
    # evidence of failure; the panel polls reachability to decide.
    return {"ok": True, "rc": rc, "detail": (out or err).strip()[:200],
            "note": "polling reachability; there is no remote power-on"}


# ---- manual pumps + arm (operator 2026-10-27: "manually control pumps, spray and
# servo arm on the R2 page"). The same commands the missions send: waterd's HTTP
# (:8087) for the pumps, /servo_s4 for the arm (0 = LOWEST / in the water, 180 =
# HIGHEST - operator, 2026-10-26 21:45). While a mission runs it owns the pumps and
# the arm, so these refuse then - except "stop pumps", which always goes through.
WATER_BASE = "http://%s:8087" % ROVER_HOST
ARM_TOPIC = "/servo_s4"


def _water_post(path, secs=5):
    import json
    import urllib.request
    req = urllib.request.Request(WATER_BASE + path, data=b"", method="POST")
    try:
        with urllib.request.urlopen(req, timeout=secs) as r:
            return True, json.loads(r.read().decode() or "{}")
    except Exception as exc:               # noqa: BLE001
        return False, {"error": str(exc)[:200]}


def act_pump(params):
    which = str(params.get("which", ""))
    if which == "stop":
        ok, r = _water_post("/stop")
        RUN._add("[manual: pumps STOP -> %s]" % (r.get("sent") or r.get("error")))
        return {"ok": ok, "detail": "pumps stopped" if ok else r.get("error")}
    if RUN.running():
        return {"ok": False, "error": "a mission is running (%s) - it uses the pumps. Press STOP first." % RUN.mode}
    if which == "reset":
        # 2026-11-15 operator: a software fix for the SILENT pump, no replug. Water fw v8.6 DEEPSLEEP:
        # both gates off, the board sleeps 60 s at ~10 uA, the pump's power path recovers (proven: the
        # refill pump ran strong right after). The board is offline for ~70 s.
        ok, r = _water_post("/cmd?c=DEEPSLEEP%2060")
        RUN._add("[manual: RESET PUMPS - water board sleeping 60 s -> %s]" % ("ok" if ok else r.get("error") or r.get("err")))
        if not ok or r.get("ok") is False:
            return {"ok": False, "error": r.get("error") or r.get("err") or "waterd refused (needs water fw v8.6)"}

        def _back():
            import json, urllib.request
            t0 = time.time()
            time.sleep(62)
            while time.time() - t0 < 120:
                try:
                    with urllib.request.urlopen(WATERD_URL, timeout=2) as resp:
                        st = json.loads(resp.read().decode())
                except Exception:
                    st = None
                if st and st.get("connected") and time.time() - float(st.get("last_rx") or 0) < 3.0:
                    RUN._add("[manual: pumps reset - water board back after %.0f s]" % (time.time() - t0))
                    return
                time.sleep(3)
            RUN._add("[manual: pumps reset - water board NOT back after 120 s - check fpms-waterd]")
        threading.Thread(target=_back, daemon=True).start()
        return {"ok": True, "detail": "resetting pumps: the water board sleeps 60 s, back in about 70 s"}
    try:
        secs = max(0.1, min(float(params.get("secs", 2.0)), 10.0))
    except (TypeError, ValueError):
        return {"ok": False, "error": "seconds must be a number (0.1-10)"}
    if which == "spray":
        ok, r = _water_post("/spray?ms=%d" % int(secs * 1000))
    elif which == "refill":
        # waterd runs a refill for at least 1 s; a shorter one is switched off on time
        ok, r = _water_post("/refill?max=%.1f" % max(1.0, secs))
        if ok and secs < 1.0:
            threading.Timer(secs, lambda: _water_post("/refill/off")).start()
    else:
        return {"ok": False, "error": "which must be spray, refill, stop or reset"}
    RUN._add("[manual: %s pump %.1f s -> %s]" % (which, secs, "ok" if ok else r.get("error") or r.get("err")))
    if not ok or r.get("ok") is False:
        return {"ok": False, "error": r.get("error") or r.get("err") or "waterd refused"}
    return {"ok": True, "detail": "%s pump %.1f s" % (which, secs)}


def act_arm(params):
    if RUN.running():
        return {"ok": False, "error": "a mission is running (%s) - it moves the arm. Press STOP first." % RUN.mode}
    try:
        angle = int(round(float(params.get("angle"))))
    except (TypeError, ValueError):
        return {"ok": False, "error": "angle must be a number 0-180"}
    if not 0 <= angle <= 180:
        return {"ok": False, "error": "angle must be 0-180 (0 = lowest, 180 = highest)"}
    # --once -w 1: wait until the motor bridge is listening, publish once, exit
    rc, out, err = _ssh("source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=20 && "
                        "timeout 10 ros2 topic pub --once -w 1 %s std_msgs/msg/Int32 '{data: %d}' >/dev/null"
                        % (ARM_TOPIC, angle), secs=15)
    RUN._add("[manual: arm S4 -> %d %s]" % (angle, "ok" if rc == 0 else "FAILED rc=%d %s" % (rc, err.strip()[:100])))
    if rc != 0:
        return {"ok": False, "error": "arm command failed (rc %d): %s" % (rc, err.strip()[:160] or "rover not answering")}
    return {"ok": True, "detail": "arm -> %d" % angle, "angle": angle}


def act_sleep(params):
    """2026-12-03 operator ("Establish software sleep mode" - "Build both", "Only by a SLEEP button"): Rover 2 DOZE /
    DEEP SLEEP / WAKE -> fpms-sleep on the rover. DOZE stops what no mission uses + CPU power-saving (a start costs
    nothing extra); DEEP also cuts USB power to the LiDAR + camera (a start waits ~4 s for fresh scans). A mission start
    - button or sensor - wakes it by itself (run-m1 / run-m2step / run-refill call `fpms-sleep wake-mission`)."""
    mode = str(params.get("mode", "")).strip().lower()
    if mode not in ("doze", "deep", "wake"):
        return {"ok": False, "error": "mode must be doze, deep or wake"}
    if mode != "wake" and RUN.running():
        return {"ok": False, "error": "a mission is running - sleep after it ends"}
    rc, out, err = _ssh("sudo -n /usr/local/bin/fpms-sleep %s" % mode, secs=45)
    lines = (out or "").strip().splitlines()
    detail = lines[-1] if lines else (err or "").strip()[-200:]
    _R2S["detail"] = detail
    _r2_sleep_poll(force=True)
    if rc != 0:
        return {"ok": False, "error": "%s failed (rc %d): %s" % (mode.upper(), rc, detail or "Rover 2 not answering")}
    return {"ok": True, "detail": detail, "sleep": _R2S["state"]}


def actions() -> dict:
    return {
        "start": act_start,
        "pump": act_pump,
        "sensors": act_sensors,
        "preflight": act_preflight,
        "arm": act_arm,
        "stop": act_stop,
        "restart": act_restart,
        "shutdown": act_shutdown,
        "autorefill": act_autorefill,
        "tankfull": act_tankfull,
        "sensor_reset": act_sensor_reset,      # 2026-12-02 operator: RESET M2 TIMER
        "sleep": act_sleep,                    # 2026-12-03 operator: DOZE / DEEP SLEEP / WAKE
    }
