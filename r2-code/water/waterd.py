#!/usr/bin/env python3
"""
waterd.py -- FPMS water subsystem supervisor.

Owns the ESP32-S3 serial port exclusively and is the thing that turns a
sensor fault into an actual rover stop. The ESP32 can kill its own two
MOSFETs but has no way to reach the wheels; this daemon closes that gap.

ON FAULT (sensor stuck / pinned at zero for 33 s, reported by the board):
  1. STOP + PUMP_OFF written straight back to the board (belt and braces).
  2. POST /api/stop on phase6  -> sets stop_requested, drive loops halt.
  3. MQTT stop published to fpms-cored.
  4. A flag file is written so the state survives a restart of this daemon.

Why HTTP for the motor stop: phase6 holds the Yahboom motor serial port
open exclusively, so nothing else can command the motors directly. Its
POST /api/stop sets the cooperative stop_requested flag that every drive
loop polls. That is the only in-band motor stop available.

HTTP API (default :8087), so callers never fight for the serial port:
  GET  /status              current level, state, fault
  POST /spray?ms=3000       run the spray pump
  POST /refill              start a refill (board self-terminates)
  POST /refill/off          stop refilling
  POST /stop                everything off
  POST /clear               clear a latched fault
  POST /cmd?c=CAL%20SET%20d%20f   calibration from fpms_water_level (allow-list)
2026-10-26 audit: /drain (sprays the tank empty), /cal/dry, /cal/full and the
free-form /cmd were DELETED - unused, and each could wreck a run.
"""

import json
import re
import os
import sys
import threading
import time
import glob
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

import serial

BAUD = 115200
HTTP_PORT = int(os.environ.get("FPMS_WATERD_PORT", "8087"))
PHASE6_STOP = "http://127.0.0.1:8085/api/stop"
FLAG_DIR = "/home/ubuntu/water"
FAULT_FLAG = os.path.join(FLAG_DIR, "WATER_FAULT")
CONF_PATH = "/etc/fpms/config.env"

PREFERRED_PORT = ("/dev/serial/by-id/"
                  "usb-Espressif_Systems_Espressif_Device_123456-if00")

LOG_PATH = os.path.join(FLAG_DIR, "waterd.log")

# --------------------------------------------------------------------------
# pumped refill: the stall rule (the drain that shared it was deleted 2026-10-26)
# --------------------------------------------------------------------------
# Operator requirement: if the level does not change for 4 s, stop EVERYTHING.
#
# "Change" is measured against the LOWEST level seen so far, not the previous
# sample. Measuring against the previous sample would let sensor noise reset
# the timer forever and mask a pump that is not actually moving water.
# Pulsed pumping. ON long enough to move real water, OFF long enough for the
# level reading to recover from the pump's electrical offset before sampling.
PULSE_ON_MS      = 1500
PULSE_OFF_MS     = 900
SETTLE_MS        = 550      # into the OFF window before the sample is trusted
STALL_MS         = 4000     # operator requirement, judged on clean samples

# The mirror of the drain rule, for refilling. If the level is not RISING
# while the refill pump runs, no water is arriving -- the intake is out of
# the water, the tube is kinked, or the pump is not primed. Continuing would
# run an R385 diaphragm dry, which damages it.
#
# Deliberately this stops the PUMP but does not stop the MOTORS. A refill
# that fails at the lake is a mission failure, not a safety emergency. The
# 33 s sensor-stuck rule still applies on top of this and does stop the
# motors, because a lying sensor is a different class of problem.
REFILL_STALL_MS  = 4000
REFILL_MIN_RISE  = 10
# This probe LAGS. After a drain it stays wetted above the true waterline and
# reads high, then settles down over ~10 s. Start a refill in that window and
# the film draining down outruns the tank filling up, so the reading FALLS
# while water is genuinely arriving -- and a bare 4 s rule trips on the
# artifact. Measured: a refill stopped for "no rise" at lvl 1487 was reading
# 1703 ten seconds later. So do not arm the stall check until the reading has
# settled, or until this grace period has passed.
REFILL_GRACE_MS  = 12000
REFILL_SETTLE_MS = 8000     # max wait for the reading to stop trending
REFILL_REARM_MS  = 1000
REFILL_ON_MS     = 2500     # board-side deadman between re-arms

REFILL = {
    "active": False,
    "started": 0.0,
    "best": None,
    "last_progress": 0.0,
    "reason": None,
    "start_lvl": None,
    "end_lvl": None,
}


def log(msg):
    line = "%s %s" % (time.strftime("%Y-%m-%d %H:%M:%S"), msg)
    print(line, flush=True)
    try:
        with open(LOG_PATH, "a") as f:
            f.write(line + "\n")
    except OSError:
        pass


# --------------------------------------------------------------------------
# shared state
# --------------------------------------------------------------------------
STATE = {
    "port": None,
    "connected": False,
    "state": "?",
    "raw": None,
    "lvl": None,
    "pct": None,
    "low": None,
    "targ": None,
    "dry": None,
    "full": None,
    "spray": None,
    "refill": None,
    "fault": None,
    "last_line": "",
    "last_rx": 0.0,
    "last_rx_mono": 0.0,     # silence is judged on THIS - see BOARD_SILENT
    "stop_fired": 0.0,
    "stop_results": [],
}
LOCK = threading.Lock()
TXQ = []
TXLOCK = threading.Lock()

# While faulted the board repeats its FAULT line every 250 ms. After we send
# CLEAR there are still several of those in flight, and acting on them would
# instantly re-raise the fault we just cleared. Ignore FAULT lines briefly
# after a clear so the board has time to stop emitting them.
CLEAR_GRACE_S = 3.0
CLEARED_AT = [0.0]


def tx(cmd):
    with TXLOCK:
        TXQ.append(cmd)


# --------------------------------------------------------------------------
# motor stop
# --------------------------------------------------------------------------
def _mqtt_conf():
    conf = {}
    try:
        with open(CONF_PATH) as f:
            for ln in f:
                ln = ln.strip()
                if not ln or ln.startswith("#") or "=" not in ln:
                    continue
                k, v = ln.split("=", 1)
                conf[k.strip()] = v.strip().strip('"').strip("'")
    except OSError:
        pass
    return conf


def stop_motors(reason):
    """Every available route to halt the wheels. Never raises."""
    results = []

    # 1. phase6 cooperative stop -- the only in-band motor stop that exists
    try:
        req = urllib.request.Request(PHASE6_STOP, data=b"{}",
                                     headers={"Content-Type": "application/json"},
                                     method="POST")
        with urllib.request.urlopen(req, timeout=4) as r:
            results.append("phase6:%d" % r.status)
    except Exception as e:
        results.append("phase6:ERR %s" % e)

    # 2. fpms-cored MQTT stop
    try:
        import paho.mqtt.publish as publish
        c = _mqtt_conf()
        thing = c.get("FPMS_THING_NAME", "rover2")
        host = c.get("FPMS_MQTT_HOST", "127.0.0.1")
        port = int(c.get("FPMS_MQTT_PORT", "1883"))
        user = c.get("FPMS_MQTT_USER")
        pw = c.get("FPMS_MQTT_PASS")
        auth = {"username": user, "password": pw} if user else None
        publish.single("fpms/%s/commands/stop" % thing,
                       json.dumps({"src": "waterd", "reason": reason}),
                       hostname=host, port=port, auth=auth, qos=1)
        results.append("mqtt:ok")
    except Exception as e:
        results.append("mqtt:ERR %s" % e)

    log("STOP MOTORS (%s) -> %s" % (reason, ", ".join(results)))
    return results


def on_fault(reason):
    with LOCK:
        if time.time() - STATE["stop_fired"] < 10:
            return                      # already handled, do not spam
        STATE["stop_fired"] = time.time()

    log("FAULT DETECTED: %s -- killing pumps and motors" % reason)
    tx("STOP")
    tx("PUMP_OFF")

    try:
        os.makedirs(FLAG_DIR, exist_ok=True)
        with open(FAULT_FLAG, "w") as f:
            f.write("%s %s\n" % (time.strftime("%Y-%m-%d %H:%M:%S"), reason))
    except OSError:
        pass

    res = stop_motors(reason)
    with LOCK:
        STATE["stop_results"] = res


# --------------------------------------------------------------------------
# serial
# --------------------------------------------------------------------------
def candidate_ports():
    out = []
    if os.path.exists(PREFERRED_PORT):
        out.append(PREFERRED_PORT)
    for pat in ("/dev/serial/by-id/*Espressif*", "/dev/serial/by-id/*JTAG*",
                "/dev/ttyACM*"):
        for p in sorted(glob.glob(pat)):
            if p not in out:
                out.append(p)
    return out


def open_port(port):
    """Open the board's port the way its hardware USB-CDC needs.

    DTR must be asserted: HWCDC treats it as "a terminal is attached" and
    silently discards output while it is low, which looks exactly like a
    dead board. RTS is left low so that on a UART-bridge board it does not
    sit on EN holding the chip in reset.
    """
    s = serial.Serial()
    s.port = port
    s.baudrate = BAUD
    s.timeout = 0.4
    s.dtr = True
    s.rts = False
    s.open()
    try:
        s.dtr = True
        s.rts = False
    except Exception:
        pass
    return s


BOARD_REPLIES = []          # (time, line) of the board's refill replies, newest last
SELF_STOP_RETRIES = 3       # the board switched the pump off by itself ("full"/"sensor": slosh) -> re-arm
# 2026-10-29 23:45: "OK refill on 1900" then "OK refill off maxtime" in the same second. Firmware v8.3
# bug: loop() reads now=millis() BEFORE parsing the command, refillStart sets refillStartMs=millis()
# (can be > now), and the UNSIGNED now-refillStartMs wraps to ~4e9 >= REFILL_MAX_MS -> instant stop
# (same for hostsilent). Intermittent = whether millis() ticked in between. Re-arm those too.


def parse_line(ln):
    """Update STATE from one board line. Returns a fault reason or None."""
    with LOCK:
        STATE["last_line"] = ln
        STATE["last_rx"] = time.time()
        STATE["last_rx_mono"] = time.monotonic()

    # 2026-10-29: the refill pump stayed silent at the bowl and the board's reason was lost -
    # waterd only read ST / FAULT lines. Keep and log every refill reply / error.
    if ln.startswith(("OK refill", "OK spray", "ERR", "BOOT", "ID ", "LED pin", "OK led", "CAL ", "OK fullstop")):
        with LOCK:
            BOARD_REPLIES.append((time.time(), ln))
            del BOARD_REPLIES[:-20]
        log("board: %s" % ln)

    if ln.startswith("FAULT "):
        rest = ln[6:].split()
        reason = rest[0] if rest else "UNKNOWN"
        if time.time() - CLEARED_AT[0] < CLEAR_GRACE_S:
            return None                      # stale, from before the CLEAR
        with LOCK:
            STATE["fault"] = reason
            STATE["state"] = "FAULT"
        return reason

    if ln.startswith("ST "):
        parts = ln.split()
        d = {}
        for tok in parts[2:]:
            if "=" in tok:
                k, v = tok.split("=", 1)
                d[k] = v
        with LOCK:
            STATE["state"] = parts[1] if len(parts) > 1 else "?"
            for k in ("raw", "lvl", "pct", "low", "targ", "dry", "full", "sens",
                      "spray", "refill"):
                if k in d:
                    try:
                        STATE[k] = int(d[k])
                    except ValueError:
                        STATE[k] = d[k]
            f = d.get("fault", "-")
            STATE["fault"] = None if f == "-" else f
        if STATE["state"] == "FAULT":
            return STATE["fault"] or "UNKNOWN"
    return None


def serial_loop():
    ser = None
    read_errs = 0
    while True:
        if ser is None:
            for p in candidate_ports():
                try:
                    ser = open_port(p)
                    time.sleep(1.5)             # let a reset-on-open settle
                    try:
                        ser.reset_input_buffer()
                    except Exception:
                        pass
                    with LOCK:
                        STATE["port"] = p
                        STATE["connected"] = True
                    log("connected %s" % p)
                    tx("ID?")
                    # 2026-12-02 operator ("Remove it"): the level strip never stops a refill as "full" - the refill
                    # pumps what the counted sprays used. FULLSTOP is saved on the board (NVS); re-sent on every
                    # connect so a swapped / erased board cannot bring the guard back.
                    tx("FULLSTOP 0")
                    break
                except Exception as e:
                    log("open %s failed: %s" % (p, e))
                    ser = None
            if ser is None:
                with LOCK:
                    STATE["connected"] = False
                time.sleep(3)
                continue

        try:
            with TXLOCK:
                pending, TXQ[:] = list(TXQ), []
            for cmd in pending:
                ser.write((cmd + "\n").encode())
                ser.flush()

            try:
                raw = ser.readline()
                read_errs = 0
            except serial.SerialException:
                # The kernel can report a USB-CDC port readable while
                # returning nothing, right after enumeration. Transient,
                # not a reason to tear the connection down.
                # 2026-10-29 22:47:33: the spray pump's switch-on spike RESET the board (it
                # re-enumerated 4x in 2 s, kernel "disabled by hub (EMI?)"). This loop kept the
                # dead handle until a write failed 10 s later -> BOARD_SILENT -> /estop latched
                # mid-M2. ~1 s of continuous errors = the device is gone: reopen at once.
                read_errs += 1
                if read_errs >= 10:
                    read_errs = 0
                    raise serial.SerialException("port gone (board reset / re-enumerated)")
                time.sleep(0.1)
                continue

            if raw:
                ln = raw.decode("utf-8", "replace").strip()
                if ln:
                    reason = parse_line(ln)
                    if reason:
                        on_fault(reason)
        except Exception as e:
            log("serial error: %s -- reconnecting" % e)
            try:
                ser.close()
            except Exception:
                pass
            ser = None
            with LOCK:
                STATE["connected"] = False
            time.sleep(0.5)                  # was 2 s; the board is back on USB within ~2 s


def refill_stop(reason):
    REFILL["active"] = False
    REFILL["reason"] = reason
    with LOCK:
        REFILL["end_lvl"] = STATE.get("lvl")
    tx("REFILL OFF")
    tx("PUMP_OFF")
    log("REFILL stopped: %s (lvl %s -> %s)"
        % (reason, REFILL.get("start_lvl"), REFILL.get("end_lvl")))


def faulted_now():
    with LOCK:
        return bool(STATE.get("fault"))


def _clean_level():
    """Level as sampled with the pump off. See pumped_loop for why."""
    with LOCK:
        return STATE.get("lvl"), STATE.get("pct")


def pumped_loop(on_cmd, to_pct, max_s, min_delta):
    """Run a pump in pulses and judge progress only on valid samples.

    MEASURED: running either pump depresses the level reading by 35-50
    counts, instantly, and it recovers the moment the pump stops. That is
    larger than the progress threshold, so a reading taken while pumping is
    not usable -- it made a refill that was genuinely filling look stalled.

    So the pump is duty-cycled and the level is only read during the OFF
    window, after the reading has had time to recover. Every clean sample is
    ~PULSE_MS apart, which is why the operator's 4 s stall rule is evaluated
    across whole cycles rather than continuously: a valid measurement simply
    does not exist more often than that with this sensor.
    """
    d = REFILL
    lvl0, _ = _clean_level()
    now = time.time()
    d.update(active=True, started=now, best=lvl0, last_progress=now,
             reason=None, start_lvl=lvl0, end_lvl=None, rearms=0)
    log("%s started at lvl=%s (pulsed %dms on / %dms off; needs %d-count %s "
        "within %.0fs)"
        % ("REFILL", lvl0, PULSE_ON_MS, PULSE_OFF_MS, min_delta,
           "rise", STALL_MS / 1000.0))

    armed_at = now + REFILL_GRACE_MS / 1000.0

    while d["active"]:
        # ---- pump ON ----
        tx(on_cmd)
        t_on = time.time()
        while time.time() - t_on < PULSE_ON_MS / 1000.0:
            if not d["active"]:
                break
            if faulted_now():
                refill_stop("board fault")
                return
            with LOCK:
                self_off = [l for (t_, l) in BOARD_REPLIES if t_ >= t_on
                            and re.match(r"OK refill off (sensor|maxtime|hostsilent)|ERR sensor rail", l)]
            if self_off and d.get("rearms", 0) < SELF_STOP_RETRIES:
                d["rearms"] = d.get("rearms", 0) + 1
                log("REFILL: board stopped the pump itself (%s) - slosh? re-arming (%d/%d)"
                    % (self_off[-1], d["rearms"], SELF_STOP_RETRIES))
                time.sleep(0.3)
                tx(on_cmd)
                with LOCK:          # this reply is handled; the ON window keeps its original end
                    BOARD_REPLIES[:] = [(t_, l) for (t_, l) in BOARD_REPLIES if t_ < t_on]
                continue
            time.sleep(0.05)
        if not d["active"]:
            break

        # ---- pump OFF, let the reading recover, then sample ----
        tx("PUMP_OFF")
        time.sleep(SETTLE_MS / 1000.0)
        lvl, pct = _clean_level()
        now = time.time()

        if lvl is not None:
            if d["best"] is None:
                d["best"] = lvl
            elif lvl >= d["best"] + min_delta:
                d["best"] = lvl
                d["last_progress"] = now

        if pct is not None and pct >= 0:
            # The stall check below is armed only after REFILL_GRACE_MS
            # because this probe reads HIGH for ~10s after water touches it.
            # That same lag fools THIS check even harder: one 1.5s pulse
            # splashed the probe to lvl 1945 from a genuinely empty tank
            # (dry ref 373), pct read 99, and the refill quit as "full" 2.05s
            # in -- one pulse. The reading then decayed ~1 count/s for
            # minutes. A full tank does not do that. So do not believe
            # "full" until the reading has settled either.
            if pct >= to_pct and now >= armed_at:
                refill_stop("full")
                return

        if now >= armed_at and (now - d["last_progress"]) >= STALL_MS / 1000.0:
            refill_stop("STALL_NO_RISE")
            return

        if now - d["started"] >= max_s:
            refill_stop("maxtime")
            return

        rest = PULSE_OFF_MS / 1000.0 - SETTLE_MS / 1000.0
        if rest > 0:
            time.sleep(rest)

    tx("PUMP_OFF")


CONTINUOUS_MAX_S = 8.0   # v8.7: a refill this short runs as ONE burst (one soft start, one inrush)


def continuous_refill(max_s):
    """2026-11-15: the pulsed refill switched the pump on 2+ times per refill, and each hard start tripped
    the pump's power protection (silent pump on the NEXT refill). The level strip is untrusted, so the
    pulse-and-sample loop bought nothing: run ONE continuous, soft-started burst for max_s instead."""
    d = REFILL
    lvl0, _ = _clean_level()
    now = time.time()
    d.update(active=True, started=now, best=lvl0, last_progress=now,
             reason=None, start_lvl=lvl0, end_lvl=None, rearms=0)
    log("REFILL started at lvl=%s (ONE continuous %.1fs burst, soft start - fw v8.7)" % (lvl0, max_s))
    tx("REFILL:%d" % int(max_s * 1000))
    t0 = time.time()
    while d["active"] and time.time() - t0 < max_s:
        if faulted_now():
            refill_stop("board fault")
            return
        time.sleep(0.05)
    if d["active"]:
        refill_stop("maxtime")


def refill_loop(max_s=60):
    if max_s <= CONTINUOUS_MAX_S:
        continuous_refill(max_s)
        return
    with LOCK:
        targ = STATE.get("targ") or 90
    pumped_loop("REFILL:%d" % (PULSE_ON_MS + 400), targ, max_s, REFILL_MIN_RISE)


def watchdog_loop():
    """The board going silent is itself a fault once it has been talking."""
    while True:
        time.sleep(2)
        with LOCK:
            # MONOTONIC, not wall time (2026-10-01): the rover boots with a
            # stale clock; when NTP stepped it ~21 h forward, wall-time
            # "silence" jumped past 10 s, BOARD_SILENT fired and latched
            # /estop - M2 then stopped 0.2 s into its first turn.
            last = STATE["last_rx_mono"]
            conn = STATE["connected"]
        if conn and last and (time.monotonic() - last) > 10:
            log("board silent >10 s")
            on_fault("BOARD_SILENT")
            with LOCK:
                STATE["last_rx_mono"] = time.monotonic()   # avoid a tight repeat


# --------------------------------------------------------------------------
# HTTP
# --------------------------------------------------------------------------
BOARD_TALK_S = 10.0   # 2026-11-22: /spray needs a line from the board within this (BOARD_SILENT uses the same 10 s)


class H(BaseHTTPRequestHandler):
    def _send(self, code, obj):
        b = json.dumps(obj, indent=1).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(b)))
        self.end_headers()
        self.wfile.write(b)

    def log_message(self, *a):
        pass

    def do_GET(self):
        u = urlparse(self.path)
        if u.path in ("/status", "/", "/api/status"):
            with LOCK:
                d = dict(STATE)
            d["refill_run"] = dict(REFILL)
            with LOCK:
                d["board_replies"] = [[round(t_, 1), l] for (t_, l) in BOARD_REPLIES[-6:]]
            self._send(200, d)
        else:
            self._send(404, {"ok": False, "err": "no such path"})

    def do_POST(self):
        u = urlparse(self.path)
        q = parse_qs(u.query)
        p = u.path.rstrip("/")

        if p == "/spray":
            try:
                ms = max(0, min(int(q.get("ms", ["3000"])[0]), 10000))
            except ValueError:
                self._send(400, {"ok": False, "err": "ms=<integer> needed"}); return
            # 2026-11-22: a board that never talks (the wrong board on the lead) took SPRAY and we said ok -> the
            # mission logged "sprayed True" with nothing coming out. Only a board that is TALKING can spray.
            with LOCK:
                last, conn = STATE["last_rx_mono"], STATE["connected"]
            quiet = (time.monotonic() - last) if last else None
            if not conn or quiet is None or quiet > BOARD_TALK_S:
                self._send(503, {"ok": False, "err": "water board not talking (%s) - is the WATER ESP32 on the USB lead?"
                                 % ("not connected" if not conn else "never sent a line" if quiet is None
                                    else "silent %.0f s" % quiet)})
                return
            tx("SPRAY:%d" % ms)
            self._send(200, {"ok": True, "sent": "SPRAY:%d" % ms})
        elif p == "/refill":
            if REFILL["active"]:
                self._send(409, {"ok": False, "err": "refill already running"})
                return
            if faulted_now():
                self._send(409, {"ok": False, "err": "board is faulted, CLEAR first"})
                return
            try:
                secs = max(1.0, min(float(q.get("max", ["60"])[0]), 180.0))
            except ValueError:
                self._send(400, {"ok": False, "err": "max=<seconds> needed"}); return
            threading.Thread(target=refill_loop, args=(secs,),
                             daemon=True).start()
            self._send(200, {"ok": True, "started": True, "max_s": secs,
                             "stall_ms": REFILL_STALL_MS,
                             "min_rise": REFILL_MIN_RISE})
        elif p == "/refill/off":
            if REFILL["active"]:
                refill_stop("host")
            tx("REFILL OFF")
            self._send(200, {"ok": True, "sent": "REFILL OFF"})
        elif p == "/stop":
            if REFILL["active"]:
                refill_stop("host stop")
            tx("STOP")
            self._send(200, {"ok": True, "sent": "STOP"})
        elif p == "/clear":
            if REFILL["active"]:
                refill_stop("cleared")
            REFILL["reason"] = None
            CLEARED_AT[0] = time.time()
            tx("CLEAR")
            with LOCK:
                STATE["stop_fired"] = 0.0
                STATE["fault"] = None
            # Remove the flag after the grace window, so a stale in-flight
            # FAULT cannot recreate it a moment after we delete it.
            def _finish_clear():
                time.sleep(CLEAR_GRACE_S + 0.5)
                try:
                    os.remove(FAULT_FLAG)
                except OSError:
                    pass
                log("fault cleared")
            threading.Thread(target=_finish_clear, daemon=True).start()
            self._send(200, {"ok": True, "sent": "CLEAR",
                             "flag_cleared_in_s": CLEAR_GRACE_S + 0.5})
        elif p == "/cmd":
            c = q.get("c", [""])[0].strip()
            # read-only queries + the level node's calibration. Anything else
            # (DFU = board silent = BOARD_SILENT estop, TESTFAULT, CAL DRY...)
            # is refused: none of it belongs in a run.
            ok_cmd = c.upper() in ("CAL SHOW", "STAT", "ID?", "ZONES?", "TEMP", "DEEPRST", "FULLSTOP", "FULLSTOP 0", "FULLSTOP 1", "LED") or \
                re.fullmatch(r"CAL SET -?\d{1,5} -?\d{1,5}", c.upper()) is not None or \
                re.fullmatch(r"DEEPSLEEP[: =]?\d{1,3}", c.upper()) is not None   # v8.6 long sleep (silent-pump reset)
            if not ok_cmd:
                self._send(403, {"ok": False, "err": "command not allowed: %r" % c})
                return
            tx(c)
            self._send(200, {"ok": True, "sent": c})
        else:
            self._send(404, {"ok": False, "err": "no such path"})


def main():
    os.makedirs(FLAG_DIR, exist_ok=True)
    log("waterd starting, http :%d" % HTTP_PORT)
    threading.Thread(target=serial_loop, daemon=True).start()
    threading.Thread(target=watchdog_loop, daemon=True).start()
    srv = ThreadingHTTPServer(("0.0.0.0", HTTP_PORT), H)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    sys.exit(main() or 0)
