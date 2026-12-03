#!/usr/bin/env python3
"""panel_ai - the assistant, and the evidence behind what it says.

This is the panel the operator opens when something is wrong and they do not
yet know what. Three things live here:

  1. WHAT IS WRONG NOW. fpms-monitor already diagnoses this machine every few
     seconds and writes STRUCTURED findings - id, severity, title, explanation,
     fix, and the note that proves it - to /run/fpms-monitor/status.json. This
     panel reads that file. It deliberately does NOT shell out to `fpms why`:
     that would re-run the whole diagnosis on a 2-core machine, cost hundreds
     of milliseconds inside state(), and hand back ANSI-coloured text we would
     have to parse into the structure it started as.

  2. WHAT HAS BEEN WRONG. /var/lib/fpms-monitor/events.jsonl is append-only and
     grows without bound, so only the tail is ever read - seek from the end,
     never read the whole file into memory on a machine whose root is a USB
     stick.

  3. THE KNOWLEDGE BASE. The 91 team notes in /usr/share/fpms/knowledge AND
     the OS guides that sit beside them - GUARD.md, TROUBLESHOOTING.md,
     CLAUDE-OS.md, the hardware audit. `fpms know` searches only the notes, so
     it answers "zram" and "regdomain" with "nothing found" while the answer to
     both is one directory up. Searching them together is the whole reason this
     panel is better than shelling out to that command. All of it is searched
     in process: at a venue on an isolated hotspot this is the only knowledge on
     the machine, and it has to work with no network and no daemon.

A finding here is never shown without its citation. Every one of these was
written after a specific failure on this hardware, and the note is what makes
the fix trustworthy rather than a guess.

STALENESS IS REPORTED, NOT HIDDEN
---------------------------------
If fpms-monitor stops, status.json stops changing but keeps existing. Rendering
its contents as if they were live is how a panel tells you the machine is
healthy while it is on fire, so the age of the snapshot travels with it and the
UI says "the monitor is not running" rather than showing three stale findings.
"""

import collections
import json
import os
import re
import socket
import subprocess
import time

STATUS = "/run/fpms-monitor/status.json"
EVENTS = "/var/lib/fpms-monitor/events.jsonl"
KNOWLEDGE = "/usr/share/fpms/knowledge"
# The guides live one level up from the notes and are not in `fpms know`'s
# search path at all. Measured: 0.3 MB of notes plus ~30 kB of guides, so the
# whole corpus is held in memory and a search never touches the USB stick.
GUIDES = "/usr/share/fpms"

# fpms-monitor's cadence. Past twice this, the snapshot is not "current" any
# more and the panel says so instead of drawing it as live.
MONITOR_PERIOD_S = 30.0

EVENTS_TAIL_BYTES = 48 * 1024
SEVERITY_RANK = {"critical": 0, "warning": 1, "info": 2}

# The search box feeds this. A note name is never taken from the caller as a
# path - only as a basename that must match a file the index already found.
QUERY_OK = re.compile(r"^[A-Za-z0-9 ._:/+-]{1,80}$")

# The chat box is looser than the search box on purpose - a question has
# apostrophes, question marks and degree signs in it - but it is still an
# allowlist, and it is still only ever used to SEARCH or to build a prompt.
# Nothing from here reaches a shell, a path or a verb.
ASK_OK = re.compile(r"^[\w \t.,;:'\"?!/+()\[\]%\u00b0-]{2,400}$", re.UNICODE)


def _read(path, limit=None):
    try:
        with open(path, "r", errors="replace") as fh:
            return fh.read() if limit is None else fh.read(limit)
    except OSError:
        return ""


def _load_status():
    """-> (status dict, age in seconds, error string).

    A torn read is expected: fpms-monitor rewrites this file while we read it.
    A JSON error therefore means "try again next tick", not "the monitor is
    broken", and must not blank the panel.
    """
    try:
        st = os.stat(STATUS)
    except OSError as exc:
        return {}, None, "no snapshot at %s (%s)" % (STATUS, exc.strerror)
    raw = _read(STATUS)
    if not raw:
        return {}, None, "snapshot is unreadable"
    try:
        data = json.loads(raw)
    except ValueError:
        return {}, time.time() - st.st_mtime, "snapshot was mid-write"
    ts = data.get("ts")
    age = (time.time() - ts) if isinstance(ts, (int, float)) else (time.time() - st.st_mtime)
    return data, age, ""


def _tail_events(n=12):
    """The last n events, newest first. Reads only the end of the file."""
    try:
        size = os.path.getsize(EVENTS)
    except OSError:
        return []
    try:
        with open(EVENTS, "rb") as fh:
            if size > EVENTS_TAIL_BYTES:
                fh.seek(size - EVENTS_TAIL_BYTES)
                fh.readline()             # discard the half line we landed in
            chunk = fh.read().decode("utf-8", "replace")
    except OSError:
        return []
    out = []
    for line in chunk.splitlines()[-(n * 3):]:
        line = line.strip()
        if not line:
            continue
        try:
            out.append(json.loads(line))
        except ValueError:
            continue
    out.reverse()
    return out[:n]


# ------------------------------------------------------------- knowledge
# The index is built once and rebuilt only when the directory's mtime changes.
# Rebuilding it on every state() would read 91 files off the USB stick four
# times a second for a set of notes that changes when someone edits a note.
_index = {"mtime": None, "notes": []}


def _build_index():
    stamp = []
    for d in (KNOWLEDGE, GUIDES):
        try:
            stamp.append(os.stat(d).st_mtime)
        except OSError:
            stamp.append(None)
    dir_mtime = tuple(stamp)
    if all(v is None for v in stamp):
        _index["mtime"], _index["notes"] = None, []
        return _index["notes"]
    if _index["mtime"] == dir_mtime and _index["notes"]:
        return _index["notes"]
    notes = []
    sources = [(KNOWLEDGE, "note"), (GUIDES, "guide")]
    for directory, kind in sources:
        try:
            names = sorted(f for f in os.listdir(directory) if f.endswith(".md"))
        except OSError:
            continue
        for name in names:
            path = os.path.join(directory, name)
            if not os.path.isfile(path):
                continue
            text = _read(path)
            if not text:
                continue
            title = ""
            for line in text.splitlines():
                if line.startswith("# "):
                    title = line[2:].strip()
                    break
            notes.append({"name": name, "title": title or name, "source": kind,
                          "bytes": len(text), "text": text})
    _index["mtime"], _index["notes"] = dir_mtime, notes
    return notes


# ---------------------------------------------------------------- privileged
# cortex-helper is the ONLY root component in Cortex: a UNIX socket, one line
# of JSON per request, a fixed set of VERBS with allowlisted parameters. This
# panel never escalates and never builds a shell string. A fix that cannot be
# expressed as a verb is DISPLAYED, not run - see FIXES below.
HELPER_SOCK = "/run/fpms/cortex.sock"


def _helper_call(verb, params, timeout=70.0):
    """One JSON verb to cortex-helper. -> (reachable, result dict).

    reachable is False when the helper is simply not installed or running,
    which is not an error: it means the panel shows the exact command instead
    of a button that would do nothing. Copied from panel_leds.py, which is the
    reference client for this socket. The timeout is longer than the LED
    panel's 5 s because systemd.unit runs `systemctl restart` synchronously
    with its own 60 s timeout, and a client that gives up first would report a
    failure for a restart that actually succeeded.
    """
    if not os.path.exists(HELPER_SOCK):
        return False, {"ok": False, "error": "cortex-helper is not running"}
    # THE HELPER READS `params`, NOT THE TOP LEVEL.
    #
    # This was `req = dict(params); req["verb"] = verb`, which puts every
    # argument at the top level of the request - where `req.get("params")`
    # finds nothing. The helper then validated an EMPTY parameter set, and
    # since a missing value fails the same check as a bad one, the reply was a
    # plausible-looking validation error: `backlight.set` answered "percent
    # must be a number" for a percent that was a number.
    #
    # So every privileged control in this panel had never worked, and said so
    # in words that pointed at the caller's data instead of at the protocol.
    # panel_tasks.py had the shape right, which is why the cgroup governor was
    # the one privileged control in the app that did work.
    req = {"verb": verb, "params": dict(params or {})}
    try:
        s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        s.settimeout(timeout)
        s.connect(HELPER_SOCK)
        s.sendall((json.dumps(req) + "\n").encode())
        chunks = []
        while True:
            b = s.recv(4096)
            if not b:
                break
            chunks.append(b)
        s.close()
        raw = b"".join(chunks).decode("utf-8", "replace").strip()
        return True, (json.loads(raw) if raw else {"ok": False, "error": "empty reply"})
    except (OSError, socket.timeout, ValueError) as exc:
        return False, {"ok": False, "error": "cortex-helper: %s" % exc}


# --------------------------------------------------------------- cheap state
# systemd puts every running service in /sys/fs/cgroup/system.slice/<unit>, so
# one isdir() answers "does this unit have processes right now" without
# `systemctl is-active`, which is a subprocess and is banned in state().
#
# This is ONLY valid for long-running units. Measured on this machine:
# fpms-powercap is Type=oneshot, reports `active`, and has NO cgroup directory
# because it has no processes - so its absence would prove nothing and it is
# never probed this way.
CGROUP_SLICE = "/sys/fs/cgroup/system.slice"
LONG_RUNNING = ("fpms-monitor.service", "fpms-lights.service",
                "fpms-cortex-helper.service", "fpms-tier-pin.service")


def _unit_running(unit):
    return os.path.isdir(os.path.join(CGROUP_SLICE, unit))


def _vitals():
    """MemAvailable, memory PSI and the swap topology.

    These are the numbers the trend engine needs that fpms-monitor does not put
    in status.json. Measured here: opening and reading /proc/meminfo,
    /proc/pressure/memory and /proc/swaps costs 0.098 ms for the pair of the
    first two (200 iterations, this i7-7500U). That is three known files with a
    bounded read - it is NOT a walk of /proc, which means no per-pid scan
    happens in state(); a scan of /proc/<pid> is what would actually cost
    milliseconds on two cores and stretch this panel's refresh interval.
    """
    out = {"mem_avail_mb": None, "mem_total_mb": None, "psi_mem_avg60": None,
           "zram_swap": False, "root_swap": False, "other_swap": False,
           "zswap_on": None}
    for line in _read("/proc/meminfo", 2048).splitlines():
        key, _, rest = line.partition(":")
        fields = rest.split()
        if not fields:
            continue
        try:
            kb = int(fields[0])
        except ValueError:
            continue
        if key == "MemAvailable":
            out["mem_avail_mb"] = kb // 1024
        elif key == "MemTotal":
            out["mem_total_mb"] = kb // 1024
    for line in _read("/proc/pressure/memory", 512).splitlines():
        if not line.startswith("some"):
            continue
        for field in line.split()[1:]:
            if field.startswith("avg60="):
                try:
                    out["psi_mem_avg60"] = float(field[6:])
                except ValueError:
                    pass
    try:
        root_dev = os.stat("/").st_dev
    except OSError:
        root_dev = None
    for line in _read("/proc/swaps", 4096).splitlines()[1:]:
        fields = line.split()
        if len(fields) < 2:
            continue
        name, kind = fields[0], fields[1]
        if "zram" in name:
            out["zram_swap"] = True
            continue
        # "not zram" is not the same as "on the USB root": this machine can
        # legitimately carry swap on an external SSD (fpms-tier swap-add). Only
        # a swap FILE whose st_dev is root's is swap on the stick, and that one
        # is the multi-second-stall failure the house rules forbid.
        if kind == "file" and root_dev is not None:
            try:
                if os.stat(name).st_dev == root_dev:
                    out["root_swap"] = True
                    continue
            except OSError:
                pass
        out["other_swap"] = True
    z = _read("/sys/module/zswap/parameters/enabled", 8).strip()
    out["zswap_on"] = (z[:1] in ("Y", "1")) if z else None
    return out


# -------------------------------------------------------------------- trends
# WHY A RING AND NOT A LOG
# state() is called on a timer by the registry, so it is the only clock this
# panel has. The samples live in a bounded deque: an unbounded list in a
# process that runs for days is a leak, and writing a history file would put
# a periodic write on the USB root for data nobody reads after a reboot.
#
# WHY THE FIT IS FUSSY
# A prediction that is wrong is worse than no prediction: an operator who is
# told twice that the disk will be full in an hour and is twice wrong stops
# reading this panel. So a trend is shown only if it has enough samples over
# enough time, the straight line actually fits (R^2), the rate is above a floor
# that is bigger than the sensor's own noise, and the threshold is close enough
# to matter. Everything else is silence.
TREND_MAX_SAMPLES = 240
TREND_WINDOW_S = 900.0        # 15 min: long enough for a thermal ramp to show
TREND_MIN_SAMPLES = 6         # never, ever extrapolate from two points
TREND_MIN_SPAN_S = 90.0
TREND_MIN_R2 = 0.6
TREND_MAX_ETA_S = 6 * 3600.0  # past 6 h it is not a warning, it is a guess

_hist = collections.deque(maxlen=TREND_MAX_SAMPLES)


def _record(status, vitals, stale):
    """Append one sample of everything worth trending.

    A stale snapshot is recorded as None, not as its last value: fpms-monitor
    stopping freezes status.json, and feeding the frozen number in would draw a
    confident flat line through data that no longer exists.
    """
    now = time.monotonic()
    th = (status.get("thermal") or {}) if not stale else {}
    dk = (status.get("disk") or {}) if not stale else {}
    wf = (status.get("wifi") or {}) if not stale else {}
    bt = (status.get("battery") or {}) if not stale else {}
    rb = (status.get("robot") or {}) if not stale else {}
    _hist.append({
        "t": now,
        "pkg_c": th.get("max_c"),
        "disk_free_gb": dk.get("free_gb"),
        "mem_avail_mb": vitals.get("mem_avail_mb"),
        "psi_mem": vitals.get("psi_mem_avg60"),
        "batt_pct": bt.get("percent") if not bt.get("on_ac") else None,
        "wifi_dbm": wf.get("signal_dbm"),
        "robot_up": rb.get("reachable") if rb else None,
    })
    while len(_hist) > 2 and now - _hist[0]["t"] > TREND_WINDOW_S:
        _hist.popleft()


def _series(key):
    return [(s["t"], float(s[key])) for s in _hist
            if isinstance(s.get(key), (int, float)) and not isinstance(s[key], bool)]


def _fit(points):
    """Ordinary least squares. -> {slope per second, r2, n, span, now} or None.

    `now` is the FITTED value at the last sample, not the last reading: an
    extrapolation started from a single noisy sample inherits that noise, and
    on this machine the package temperature moves 3 C between two reads with
    nothing happening.
    """
    n = len(points)
    if n < TREND_MIN_SAMPLES:
        return None
    span = points[-1][0] - points[0][0]
    if span < TREND_MIN_SPAN_S:
        return None
    t0 = points[0][0]
    xs = [p[0] - t0 for p in points]
    ys = [p[1] for p in points]
    mx = sum(xs) / n
    my = sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    if sxx <= 0:
        return None
    sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    syy = sum((y - my) ** 2 for y in ys)
    slope = sxy / sxx
    r2 = 1.0 if syy <= 0 else (sxy * sxy) / (sxx * syy)
    return {"slope": slope, "r2": r2, "n": n, "span": span,
            "now": my + slope * (xs[-1] - mx)}


# key, human name, unit, threshold, direction (+1 rising is bad), the smallest
# per-minute rate worth believing, severity, and what happens AT the threshold.
TREND_SPECS = (
    ("pkg_c", "package temperature", "°C", 95.0, 1, 0.4, "critical",
     "the package throttles at 95 °C"),
    ("disk_free_gb", "root free space", "GB", 0.5, -1, 0.02, "critical",
     "the root filesystem is full"),
    ("mem_avail_mb", "MemAvailable", "MB", 400.0, -1, 5.0, "critical",
     "the OOM killer starts, and on this machine that means ROS"),
    ("batt_pct", "battery", "%", 10.0, -1, 0.15, "warning",
     "the machine shuts down"),
    ("wifi_dbm", "wifi signal", "dBm", -80.0, -1, 0.3, "warning",
     "the link starts dropping frames"),
)


def _dur(seconds):
    if seconds < 90:
        return "~%d s" % int(seconds)
    if seconds < 5400:
        return "~%.0f min" % (seconds / 60.0)
    return "~%.1f h" % (seconds / 3600.0)


def _trends():
    """Statements about what is ABOUT to happen. Empty is the normal answer."""
    out = []
    for key, name, unit, limit, direction, min_rate_min, sev, at in TREND_SPECS:
        fit = _fit(_series(key))
        if fit is None or fit["r2"] < TREND_MIN_R2:
            continue
        per_min = fit["slope"] * 60.0
        if abs(per_min) < min_rate_min:
            continue                     # flat enough to say nothing
        if direction * per_min <= 0:
            continue                     # moving away from the threshold
        gap = limit - fit["now"]
        if direction * gap <= 0:
            continue                     # already past it; that is a finding, not a forecast
        eta = gap / (fit["slope"] or 1e-9)
        if not (0 < eta <= TREND_MAX_ETA_S):
            continue
        rate = "%+.2f %s/min" % (per_min, unit) if abs(per_min) < 10 else \
               "%+.0f %s/min" % (per_min, unit)
        out.append({
            "id": "trend-" + key,
            "severity": sev,
            "metric": name,
            "text": "%s %s at %s - %s in %s" % (
                name, "rising" if per_min > 0 else "falling", rate,
                "reaches %g %s" % (limit, unit), _dur(eta)),
            "detail": "at the threshold, %s." % at,
            "eta_s": round(eta, 1),
            "rate_per_min": round(per_min, 3),
            "value": round(fit["now"], 2),
            "limit": limit,
            "unit": unit,
            "r2": round(fit["r2"], 3),
            "samples": fit["n"],
            "window_s": round(fit["span"], 1),
        })

    # Two statements that are real but are not a straight line, so they get no
    # eta and are never dressed up as one.
    flaps = 0
    prev = None
    for s in _hist:
        cur = s.get("robot_up")
        if isinstance(cur, bool):
            if prev is not None and cur != prev:
                flaps += 1
            prev = cur
    if flaps >= 3 and _hist:
        span = _hist[-1]["t"] - _hist[0]["t"]
        out.append({
            "id": "trend-robot-flap", "severity": "warning", "metric": "robot link",
            "text": "the robot link changed state %d times in the last %s"
                    % (flaps, _dur(span)),
            "detail": "an intermittent link is the WiFi power-save signature on "
                      "this card, not a dead robot.",
            "eta_s": None, "rate_per_min": None, "value": flaps, "limit": None,
            "unit": "", "r2": None, "samples": len(_hist), "window_s": round(span, 1),
        })
    psi_fit = _fit(_series("psi_mem"))
    if psi_fit and psi_fit["r2"] >= TREND_MIN_R2 and psi_fit["slope"] > 0 \
            and psi_fit["now"] > 5.0:
        out.append({
            "id": "trend-psi", "severity": "warning", "metric": "memory pressure",
            "text": "memory stall time is climbing - PSI some avg60 is %.1f%% and rising"
                    % psi_fit["now"],
            "detail": "PSI is already an average, so there is no honest time-to-"
                      "threshold here; it says the machine is spending real time "
                      "waiting for memory.",
            "eta_s": None, "rate_per_min": round(psi_fit["slope"] * 60.0, 3),
            "value": round(psi_fit["now"], 2), "limit": None, "unit": "%",
            "r2": round(psi_fit["r2"], 3), "samples": psi_fit["n"],
            "window_s": round(psi_fit["span"], 1),
        })
    out.sort(key=lambda t: (SEVERITY_RANK.get(t["severity"], 9),
                            t["eta_s"] if t["eta_s"] is not None else 1e9))
    return out


# --------------------------------------------------------------- the fixes
# Every entry here is a fix that can be expressed as ONE cortex-helper verb
# with parameters this module chose. The action takes a fix id and nothing
# else: the verb and its parameters are never supplied by the caller, so there
# is no path from the browser to an arbitrary verb, and there is no shell
# anywhere. A fix that is not in this table is displayed as a command.
FIXES = {
    "restart-powercap": {
        "label": "Restart fpms-powercap",
        "verb": "systemd.unit",
        "params": {"unit": "fpms-powercap.service", "act": "restart"},
        "why": "fpms-powercap re-clamps PL1 to 15 W. The firmware ships this "
               "Acer at 25 W on a 15 W part, so when the limit drifts back up "
               "the package parks on its 95 °C throttle point.",
        "confirm": False,
    },
    "restart-monitor": {
        "label": "Restart fpms-monitor",
        "verb": "systemd.unit",
        "params": {"unit": "fpms-monitor.service", "act": "restart"},
        "why": "Nothing on this panel is current while the monitor is stopped: "
               "status.json keeps existing and stops changing.",
        "confirm": False,
    },
    "start-tier-pin": {
        "label": "Start fpms-tier-pin",
        "verb": "systemd.unit",
        "params": {"unit": "fpms-tier-pin.service", "act": "start"},
        "why": "Warmed pages are evictable: measured on this machine, a warmed "
               "set lost 74% of its throughput under 4 GB of pressure while the "
               "pinned set lost none (42k vs 124k IOPS).",
        "confirm": False,
    },
    "restart-nm": {
        "label": "Restart NetworkManager",
        "verb": "systemd.unit",
        "params": {"unit": "NetworkManager.service", "act": "restart"},
        "why": "The documented recovery for an ath10k firmware crash. It BOUNCES "
               "EVERY LINK: at a venue that drops the hotspot the robot is on, "
               "so this one asks twice.",
        "confirm": True,
    },
    "restart-lights": {
        "label": "Restart fpms-lights",
        "verb": "systemd.unit",
        "params": {"unit": "fpms-lights.service", "act": "restart"},
        "why": "The indicator row is how the operator knows the robot link is "
               "alive; a dead lightsd makes it lie by staying still.",
        "confirm": False,
    },
}

# fpms-monitor's finding id -> the fix id that resolves it, or the reason no
# verb can. `manual` text is shown verbatim with the finding's own command.
FINDING_FIX = {
    "power-limit-drifted": {"fix": "restart-powercap"},
    "thermal-hot": {"fix": "restart-powercap"},
    "ath10k-crash": {"fix": "restart-nm"},
    "wifi-powersave-returned": {
        "manual": "No verb writes the radio's power-save flag. cortex-helper's "
                  "net.connection can only bring a connection up or down, and "
                  "bouncing the link would not change the setting - NetworkManager "
                  "re-applies it from /etc/NetworkManager/conf.d/99-fpms-wifi.conf, "
                  "which is the file to check."},
    "disk-low": {
        "manual": "Deleting files is not a verb and should not become one. The "
                  "command below is safe to run and shows where the space went "
                  "before anything is removed."},
    "flash-errors": {
        "manual": "An fsck on the live root is not something a panel starts. "
                  "Copy ~/FPMS off the stick first - that ordering is the whole "
                  "point of the command."},
    "robot-unreachable": {
        "manual": "Nothing here can reach the Pi for you. Run these in order; "
                  "the arp line is what proves the IP moved rather than the "
                  "robot dying."},
    "ros-domain-unset": {
        "manual": "This is an environment variable in YOUR shell. A privileged "
                  "helper cannot set it in a process it did not start."},
    "dds-profile-missing": {
        "manual": "Same: an environment variable, exported per shell."},
    "battery-low": {"manual": "Plug it in. There is no software fix for this one."},
}


def _annotate(finding):
    """Attach the one-click fix, or the reason there isn't one, to a finding."""
    out = dict(finding)
    spec = FINDING_FIX.get(finding.get("id") or "", {})
    fix_id = spec.get("fix")
    if fix_id and fix_id in FIXES:
        entry = FIXES[fix_id]
        out["act"] = {"kind": "verb", "fix_id": fix_id, "label": entry["label"],
                      "why": entry["why"], "confirm": entry["confirm"],
                      "verb": entry["verb"], "params": entry["params"]}
    else:
        out["act"] = {"kind": "command", "why_not": spec.get("manual") or
                      "This one has no verb in cortex-helper, so it is shown, "
                      "not run. Copy it into a terminal."}
    return out


# ------------------------------------------------------- what I would do next
def _plan(status, vitals, stale, findings):
    """At most three ranked things worth doing, derived from measured state.

    Present even when nothing is wrong, because "the pinned set is not resident"
    is not a fault - it is the difference between 124k and 42k IOPS the next
    time this machine is under pressure. Ranked 0 (do it now) upward; only the
    top three survive, because a list of nine is another wall of text.
    """
    items = []

    def add(rank, title, detail, fix_id=None, command=None, severity="info"):
        item = {"rank": rank, "title": title, "detail": detail,
                "severity": severity, "command": command}
        if fix_id and fix_id in FIXES:
            item["fix_id"] = fix_id
            item["label"] = FIXES[fix_id]["label"]
            item["confirm"] = FIXES[fix_id]["confirm"]
        items.append(item)

    if stale or not _unit_running("fpms-monitor.service"):
        add(0, "fpms-monitor is not updating this machine's diagnosis",
            "Every finding above is frozen at whatever it said last. "
            "Restarting it costs nothing and re-checks immediately.",
            fix_id="restart-monitor", severity="critical")
    if not os.path.exists(HELPER_SOCK):
        add(0, "cortex-helper is not running, so every fix here is read-only",
            "Without the socket this panel can still tell you what to do, but "
            "no button can do it.",
            command="sudo systemctl start fpms-cortex-helper", severity="warning")
    if vitals.get("root_swap"):
        add(0, "There is swap on the USB root",
            "Swapping to the stick means multi-second stalls that read as a "
            "hang. zram is already configured here; the file swap is the one "
            "to remove.",
            command="sudo fpms-tier swap-remove <the swapfile in /proc/swaps>",
            severity="critical")
    if vitals.get("zswap_on") and vitals.get("zram_swap"):
        add(1, "zswap is enabled while zram is active",
            "Compressing into RAM and then handing the result to a device that "
            "compresses again is pure overhead.",
            command="sudo sh -c 'echo N > /sys/module/zswap/parameters/enabled'",
            severity="warning")
    if not vitals.get("zram_swap"):
        add(1, "No zram swap is active",
            "Root is a USB stick, so the alternative to zram is swapping to the "
            "slowest device in the machine.",
            command="sudo fpms-tier status", severity="warning")
    if not _unit_running("fpms-tier-pin.service"):
        add(2, "The hot files are not pinned in RAM",
            "warm is free but evictable; measured here a warmed set lost 74% of "
            "its throughput under 4 GB of pressure and the pinned set lost none. "
            "The unit re-pins at boot; mlock dies with the process, so nothing "
            "survives without it.",
            fix_id="start-tier-pin", severity="info")
    if not _unit_running("fpms-lights.service"):
        add(2, "The indicator lights daemon is not running",
            "The LED row is how the operator sees the robot link from across a "
            "table. Stopped, it does not go dark - it freezes.",
            fix_id="restart-lights", severity="info")
    if not os.access("/var/log/journal", os.R_OK | os.X_OK):
        add(1, "The journal is not readable as this user",
            "Half of what the Services panel and `fpms why` can explain comes "
            "from the journal. Group membership needs a re-login to take effect.",
            command="sudo usermod -aG systemd-journal $USER   # then log out and in",
            severity="warning")
    for target, path in (("session", "/sys/fs/cgroup/user.slice/user-1000.slice"),
                         ("user-manager", "/sys/fs/cgroup/user.slice/"
                                          "user-1000.slice/user@1000.service")):
        val = _read(os.path.join(path, "memory.max"), 32).strip()
        if val and val != "max":
            add(1, "A memory limit is still set on the %s cgroup" % target,
                "Left from a Tasks-panel experiment: %s bytes. Anything that "
                "grows past it is killed, and nothing on screen says why."
                % val,
                command="# Tasks panel -> reset, or: cgroup.reset via cortex-helper",
                severity="warning")

    items.sort(key=lambda i: (i["rank"], SEVERITY_RANK.get(i["severity"], 9)))
    note = ""
    if not items:
        note = ("Nothing worth doing: the monitor is live, the helper is up, "
                "zram is carrying swap and the pinned set is resident.")
    return items[:3], note


# ----------------------------------------------------------------- chat
# TIER 1 is this: the notes, the guides and the live numbers, matched in
# process. It is the default because at a venue on an isolated hotspot it is
# the only thing that works, and it answers in single-digit milliseconds.
STOPWORDS = frozenset("""a an the is are was were be been being do does did i my
me we our you your it its this that these those to of in on at for from with
and or but if then than so as by about into over under not no can could should
would will shall may might must have has had what why how when where which who
whom whose there here get got make makes made use used using need needs please
tell show explain help me thing things something anything""".split())

# question topic -> which live numbers to put beside the note. A note without
# the current reading is a manual; the pairing is what makes it an answer.
TOPICS = (
    ("thermal", ("temp", "temperature", "hot", "heat", "throttle", "throttling",
                 "thermal", "fan", "cooling", "pl1", "powercap", "watts", "tdp")),
    ("wifi", ("wifi", "wlan", "wireless", "signal", "ssid", "hotspot", "ap",
              "5ghz", "regdomain", "powersave", "power_save", "ath10k", "qca6174",
              "ssh", "sshd", "packet", "loss")),
    ("disk", ("disk", "space", "full", "storage", "root", "usb", "stick", "iops",
              "fs", "filesystem", "df", "write")),
    ("memory", ("memory", "ram", "mem", "oom", "swap", "zram", "zswap", "psi",
                "pressure", "mlock", "pin", "pinned", "cache")),
    ("robot", ("robot", "pi", "rover", "ros", "rosbridge", "topic", "node",
               "humble", "dds", "domain", "stm32")),
    ("battery", ("battery", "charge", "charging", "ac", "unplugged", "power")),
)


# Every word in TOPICS is also this machine's own vocabulary. A question term
# that is one of them is worth more than a rare English word that happens to
# appear in one note: measured on this corpus, "what happens if I put swap on
# the root stick" was answered by the paragraph containing "happens", because
# rarity alone made a filler verb the strongest signal in the query.
DOMAIN_WORDS = frozenset(w for _, words in TOPICS for w in words)


def _stem(term):
    """Crude suffix stripping. Not linguistics - just enough that "throttling"
    finds "throttle" and "connections" finds "connection", which is the
    difference between an answer and "nothing on this disk mentions that"."""
    for suffix, keep in (("ing", 5), ("ed", 5), ("es", 5), ("s", 4)):
        if term.endswith(suffix) and len(term) > keep:
            return term[:-len(suffix)]
    return term


def _live_lines(topics, status, vitals):
    """The current readings relevant to the question. '--' when unmeasured."""
    lines = []
    th = status.get("thermal") or {}
    wf = status.get("wifi") or {}
    dk = status.get("disk") or {}
    bt = status.get("battery") or {}
    rb = status.get("robot") or {}
    ros = status.get("ros") or {}

    def num(v, fmt, unit=""):
        return "--" if v is None else (fmt % v) + unit

    if "thermal" in topics:
        lines.append("package %s, PL1 %s (throttle point is 95 °C)"
                     % (num(th.get("max_c"), "%.0f", " °C"),
                        num(th.get("pl1_w"), "%.0f", " W")))
    if "wifi" in topics:
        lines.append("%s on %s, %s, power save %s"
                     % (wf.get("device") or "--", wf.get("ssid") or "--",
                        num(wf.get("signal_dbm"), "%d", " dBm"),
                        "ON - this is the fault" if wf.get("power_save_on") else "off"))
    if "disk" in topics:
        lines.append("root %s free of %s (%s used)"
                     % (num(dk.get("free_gb"), "%.1f", " GB"),
                        num(dk.get("total_gb"), "%.0f", " GB"),
                        num(dk.get("pct_used"), "%.0f", "%")))
    if "memory" in topics:
        lines.append("MemAvailable %s of %s, memory PSI some avg60 %s, zram swap %s"
                     % (num(vitals.get("mem_avail_mb"), "%d", " MB"),
                        num(vitals.get("mem_total_mb"), "%d", " MB"),
                        num(vitals.get("psi_mem_avg60"), "%.2f", "%"),
                        "active" if vitals.get("zram_swap") else "NOT active"))
    if "robot" in topics:
        lines.append("%s is %s, ROS domain %s"
                     % (rb.get("host") or "--",
                        "reachable" if rb.get("reachable") else "not answering",
                        ros.get("domain_id") or "--"))
    if "battery" in topics:
        lines.append("battery %s, %s, %s"
                     % (num(bt.get("percent"), "%d", "%"), bt.get("status") or "--",
                        "on AC" if bt.get("on_ac") else "on battery"))
    return lines


def _passage(text, weights):
    """The paragraph that actually answers, not the first line that matched.

    A markdown heading is carried onto the paragraph below it. Measured on the
    real corpus: scoring bare paragraphs answered "why does the wifi drop and
    ssh refuse connections" with the line "## The WiFi is dropping / SSH to the
    robot keeps refusing" - every search term, none of the answer. The heading
    is the densest match in the note and is never the content.
    """
    blocks, heading = [], ""
    for para in re.split(r"\n\s*\n", text):
        body = " ".join(para.split())
        if not body:
            continue
        if body.startswith("#") or (len(body) < 40 and body.endswith(":")):
            heading = body.lstrip("# ").strip()
            continue
        blocks.append((heading, body))
        heading = ""
    best, best_score = "", 0.0
    for head, body in blocks:
        if len(body) < 40:
            continue
        low, hlow = body.lower(), head.lower()
        # The heading counts, but at a discount: it says what the paragraph is
        # about, and the paragraph is what gets read out to the operator. Terms
        # are weighted by rarity, same as the document scoring, so a paragraph
        # that happens to repeat "power" does not outrank one that says
        # "regdomain" once.
        present = [t for t in weights if t in low or t in hlow]
        if not present:
            continue
        score = sum(weights[t] * (min(low.count(t), 3) + 0.5 * hlow.count(t))
                    for t in present) * (len(present) ** 1.5)
        if score > best_score:
            best = (head + " - " + body) if head else body
            best_score = score
    return best[:700], best_score


def _ask(params):
    """TIER 1: answer offline, from the corpus plus the live numbers.

    No network, no subprocess, no daemon. This is the whole reason the notes
    ship on disk: at a venue the hotspot is isolated and this is the only
    knowledge on the machine.
    """
    q = (params.get("q") or "").strip()
    if not q:
        return {"ok": False, "error": "ask me something - the box is empty"}
    if len(q) > 400:
        return {"ok": False, "error": "that is %d characters; keep a question "
                                      "under 400" % len(q)}
    if not ASK_OK.match(q):
        return {"ok": False, "error": "that contains characters I will not "
                                      "search for. Letters, digits, spaces and "
                                      ". , ; : ' \" ? ! / + - ( ) % ° only"}
    words = [t for t in re.findall(r"[a-z0-9_.+-]{2,}", q.lower())
             if t not in STOPWORDS]
    terms = []
    for word in words:
        stem = _stem(word)
        if stem not in terms:
            terms.append(stem)
    if not terms:
        return {"ok": False,
                "error": "there is no word in that I can look up. Ask about a "
                         "thing on this machine: wifi, thermal, zram, mlock, "
                         "the robot, the root stick."}

    status, age, err = _load_status()
    vitals = _vitals()
    topics = [name for name, words in TOPICS if any(t in words for t in terms)]
    live = _live_lines(topics, status, vitals)

    corpus = _build_index()
    # Rarer words carry the match. Without this weighting, "wifi power save" is
    # answered by whichever note says "power" most often, which on this machine
    # is the power-profile note and not the one about the radio.
    docfreq = {}
    for note in corpus:
        low = note["text"].lower()
        for t in set(terms):
            if t in low:
                docfreq[t] = docfreq.get(t, 0) + 1
    weights = {t: (1.0 / (1 + docfreq.get(t, 1)))
                  * (2.5 if t in DOMAIN_WORDS or _stem(t) in DOMAIN_WORDS else 1.0)
               for t in set(terms)}
    scored = []
    for note in corpus:
        low = note["text"].lower()
        title = (note["title"] + " " + note["name"]).lower()
        score = 0.0
        hit = 0
        for t, weight in weights.items():
            count = low.count(t)
            if not count:
                continue
            hit += 1
            score += weight * (count ** 0.5) * 10.0
            if t in title:
                score += weight * 25.0        # the title is a strong signal
        if hit:
            # COVERAGE OVER FREQUENCY. A document that contains four of the
            # five words beats one that repeats a single word forty times -
            # which is what a 40 kB guide does to every query otherwise.
            scored.append((score * (hit ** 1.5), note))
    scored.sort(key=lambda p: -p[0])

    # RANK ON THE PARAGRAPH, NOT THE DOCUMENT. Measured on this corpus: asking
    # "should I use warm or pin for the hot files" scored GUARD.md top, because
    # a 40 kB guide mentions every one of those words somewhere. The note that
    # answers the question is the one with a single paragraph about it, so the
    # top documents are re-ranked by their best passage and the document score
    # is left in only as a tie-breaker.
    ranked = []
    for doc_score, note in scored[:10]:
        body, pass_score = _passage(note["text"], weights)
        if not body:
            continue
        ranked.append((pass_score * 3.0 + doc_score * 0.2, body, note))
    ranked.sort(key=lambda p: -p[0])

    findings = [f.get("title") for f in (status.get("findings") or [])
                if isinstance(f, dict)]
    if not ranked:
        return {"ok": True, "tier": "local", "answered": False, "query": q,
                "answer": "Nothing in the %d documents on this disk mentions %s."
                          % (len(corpus), ", ".join(terms[:4])),
                "live": live, "cite": None, "others": [],
                "findings": findings,
                "detail": "This is everything the machine knows offline. If the "
                          "question needs reasoning rather than recall, escalate "
                          "it to Claude - that needs the network."}
    score, body, note = ranked[0]

    # IS THIS ACTUALLY AN ANSWER, OR THE LEAST-BAD PARAGRAPH?
    # Every ranker returns a top row; on a 95-document corpus that row exists
    # for "banana bread recipe" too. Measured on this corpus, the separator is
    # not the score and not the coverage - both overlap - it is whether any
    # query term is a word this machine actually uses:
    #
    #   good queries, domain word present      score 0.7 - 35.0
    #   good queries, no domain word           score 11.9 - 22.0, coverage >= 0.67
    #   nonsense queries (weather, recipes)    score <= 2.5, coverage <= 0.50
    #
    # so a domain hit answers on its own, and without one it takes both a real
    # score and real coverage. The gap between 2.5 and 11.9 is where 8.0 sits.
    #
    # A low-confidence result is still RETURNED, marked `answered: False` and
    # labelled as the closest thing on the disk. Hiding it would throw away the
    # one case this is worst at judging - a real question phrased in words the
    # notes do not use - and the operator can see in one line that it missed.
    hay = (body + " " + note["title"] + " " + note["name"]).lower()
    covered = sum(1 for t in terms if t in hay)
    coverage = covered / len(terms) if terms else 0.0
    domain = sum(1 for t in terms
                 if t in DOMAIN_WORDS or _stem(t) in DOMAIN_WORDS)
    confident = bool(domain) or (score >= 8.0 and coverage >= 0.6)

    if not confident:
        return {
            "ok": True, "tier": "local", "answered": False, "query": q,
            "answer": "Nothing on this disk answers that. Nothing in the %d "
                      "documents uses %s the way you asked it."
                      % (len(corpus), ", ".join(terms[:4])),
            "guess": body, "live": live,
            "cite": {"name": note["name"], "title": note["title"],
                     "source": note.get("source", "note")},
            "others": [n["name"] for _, _, n in ranked[1:4]],
            "findings": findings, "terms": terms[:8],
            "searched": len(corpus), "score": round(score, 1),
            "coverage": round(coverage, 2), "domain_terms": domain,
            "detail": "The closest paragraph is shown, but it matched on "
                      "wording rather than meaning. If the question is real, "
                      "escalate it to Claude - that needs the network.",
        }

    return {
        "ok": True, "tier": "local", "answered": True, "query": q,
        "answer": body or note["title"],
        "coverage": round(coverage, 2), "domain_terms": domain,
        "cite": {"name": note["name"], "title": note["title"],
                 "source": note.get("source", "note")},
        "others": [n["name"] for _, _, n in ranked[1:4]],
        "live": live, "findings": findings, "terms": terms[:8],
        "searched": len(corpus), "score": round(score, 1),
        "detail": "answered offline from the notes on this disk - no network, "
                  "nothing spent.",
    }


# TIER 2. Deliberately its own action: `claude` needs the network, takes
# seconds to minutes, and spends the operator's Claude account. None of that
# belongs anywhere near state(), which the registry calls on a timer.
CLAUDE_TIMEOUT_S = 120.0
# The path is overridable so the subprocess plumbing - timeout, DEVNULL stdin,
# non-zero exit, empty output - can be exercised against a stub without
# spending a real call. The backend already runs as this user, so an env var
# grants nothing that user did not already have.
CLAUDE_BIN = os.environ.get("FPMS_CORTEX_CLAUDE") or "/usr/local/bin/claude"


def _brief(limit=1800):
    """The machine, in as few characters as will still diagnose it."""
    status, age, err = _load_status()
    vitals = _vitals()
    parts = ["This is FPMS OS on an Acer Aspire R5-571TG (i7-7500U, 11 GiB, "
             "root on a USB stick, Secure Boot on, kernel lockdown active)."]
    if err:
        parts.append("fpms-monitor snapshot: " + err)
    else:
        parts.append("Snapshot age %s s." % (round(age, 1) if age is not None else "--"))
    for key in ("thermal", "wifi", "battery", "disk", "robot", "ros"):
        val = status.get(key)
        if val:
            parts.append("%s: %s" % (key, json.dumps(val, separators=(",", ":"))))
    parts.append("vitals: " + json.dumps(vitals, separators=(",", ":")))
    for f in (status.get("findings") or []):
        if isinstance(f, dict):
            parts.append("FINDING [%s] %s -- fix: %s"
                         % (f.get("severity"), f.get("title"), f.get("fix")))
    for t in _trends():
        parts.append("TREND " + t["text"])
    return "\n".join(parts)[:limit]


def _ask_claude(params):
    """TIER 2: escalate ONE question to `claude -p`. Opt-in, per message.

    Never automatic, and never reached from state(). It costs the network and
    the operator's account, so the panel says both of those things before the
    button is pressed and this function only ever runs when it was.
    """
    q = (params.get("q") or "").strip()
    if not q:
        return {"ok": False, "error": "nothing to escalate"}
    if len(q) > 400:
        return {"ok": False, "error": "keep the question under 400 characters"}
    if not ASK_OK.match(q):
        return {"ok": False, "error": "that contains characters I will not send"}
    if not (os.path.isfile(CLAUDE_BIN) and os.access(CLAUDE_BIN, os.X_OK)):
        return {"ok": False, "error": "claude is not installed at %s" % CLAUDE_BIN}

    prompt = ("You are the FPMS ground station's assistant, answering one "
              "question from the operator at a robotics venue. Be short and "
              "concrete: what to do, in what order. Current state:\n\n%s\n\n"
              "Question: %s" % (_brief(), q))
    started = time.monotonic()
    try:
        # stdin=DEVNULL: with an inherited stdin a non-interactive claude can
        # sit waiting for input that never arrives and burn the whole timeout.
        proc = subprocess.run([CLAUDE_BIN, "-p", prompt],
                              stdin=subprocess.DEVNULL, capture_output=True,
                              text=True, timeout=CLAUDE_TIMEOUT_S)
    except subprocess.TimeoutExpired:
        return {"ok": False, "tier": "claude",
                "error": "claude did not answer within %d s and was killed. That "
                         "is almost always no network: this needs one, and at a "
                         "venue on an isolated hotspot there is none. The offline "
                         "answer above is what this machine can do by itself."
                         % CLAUDE_TIMEOUT_S,
                "seconds": round(time.monotonic() - started, 1)}
    except OSError as exc:
        return {"ok": False, "tier": "claude", "error": "could not run claude: %s" % exc}
    took = round(time.monotonic() - started, 1)
    out = (proc.stdout or "").strip()
    if proc.returncode != 0:
        return {"ok": False, "tier": "claude", "seconds": took,
                "error": "claude exited %d: %s" % (
                    proc.returncode,
                    ((proc.stderr or "").strip() or "no error output")[:300])}
    if not out:
        return {"ok": False, "tier": "claude", "seconds": took,
                "error": "claude exited 0 with no output"}
    return {"ok": True, "tier": "claude", "answer": out[:20000], "seconds": took,
            "query": q,
            "detail": "answered by claude -p in %.1f s - this used the network "
                      "and the operator's Claude account." % took}


def _fix(params):
    """Run ONE mapped fix through cortex-helper.

    The caller sends a fix id. It does not send a verb, a unit, a path or a
    command: those come from the FIXES table in this file, so there is no route
    from the browser to an arbitrary verb even if this action is called by
    something that is not the panel.
    """
    fix_id = params.get("fix_id") or ""
    entry = FIXES.get(fix_id)
    if entry is None:
        return {"ok": False, "error": "no such fix: %s" % (fix_id or "(empty)"),
                "available": sorted(FIXES)}
    if entry["confirm"] and not params.get("confirm"):
        return {"ok": False, "needs_confirm": True, "fix_id": fix_id,
                "error": "%s: %s Press again to confirm."
                         % (entry["label"], entry["why"])}
    if not os.path.exists(HELPER_SOCK):
        return {"ok": False, "error": "cortex-helper is not running, so nothing "
                                      "was attempted",
                "command": "sudo systemctl %s %s" % (entry["params"]["act"],
                                                     entry["params"]["unit"])}
    reachable, result = _helper_call(entry["verb"], entry["params"])
    if not reachable:
        return {"ok": False, "error": result.get("error", "helper unreachable")}
    if not result.get("ok"):
        return {"ok": False, "fix_id": fix_id,
                "error": "%s refused: %s" % (entry["verb"],
                                             result.get("error", "no reason given"))}
    return {"ok": True, "fix_id": fix_id, "label": entry["label"],
            "verb": entry["verb"], "params": entry["params"],
            "detail": result.get("detail") or "%s %s" % (entry["params"]["act"],
                                                         entry["params"]["unit"]),
            "note": "fpms-monitor re-checks every %ds, so the finding clears on "
                    "its own schedule, not instantly." % int(MONITOR_PERIOD_S)}


def state():
    status, age, err = _load_status()
    stale = bool(err) or (age is not None and age > MONITOR_PERIOD_S * 2)

    findings = status.get("findings") or []
    if isinstance(findings, list):
        findings = sorted(
            (f for f in findings if isinstance(f, dict)),
            key=lambda f: SEVERITY_RANK.get(f.get("severity", "info"), 9))
    else:
        findings = []

    counts = {"critical": 0, "warning": 0, "info": 0}
    for f in findings:
        sev = f.get("severity", "info")
        if sev in counts:
            counts[sev] += 1

    notes = _build_index()

    # The trend engine's only clock is this function: the registry calls it on
    # an interval derived from its own measured cost. Recording happens before
    # anything reads the ring so a fresh process still gets a first sample.
    vitals = _vitals()
    _record(status, vitals, stale)
    trends = _trends()
    plan, plan_note = _plan(status, vitals, stale, findings)

    return {
        # The snapshot, and how much it can be trusted.
        "snapshot_age_s": round(age, 1) if age is not None else None,
        "snapshot_stale": stale,
        "snapshot_error": err,
        "monitor_period_s": MONITOR_PERIOD_S,

        # Each finding carries its own one-click fix, or the reason there is
        # not one. Deciding that here rather than in the UI keeps the verb and
        # its parameters on this side of the socket.
        "findings": [_annotate(f) for f in findings],
        "counts": counts,
        "events": _tail_events(),

        # What is ABOUT to happen, and what to do next. Both are allowed to be
        # empty: a panel that always has something to say is one nobody reads.
        "trends": trends,
        "plan": plan,
        "plan_note": plan_note,
        "vitals": vitals,
        "helper": {"present": os.path.exists(HELPER_SOCK), "socket": HELPER_SOCK},
        "history_samples": len(_hist),

        # The subset of the snapshot worth showing beside the findings: this is
        # the context that makes a finding make sense.
        "health": {
            "thermal": status.get("thermal"),
            "wifi": status.get("wifi"),
            "battery": status.get("battery"),
            "disk": status.get("disk"),
            "journal": status.get("journal"),
            "robot": status.get("robot"),
            "ros": status.get("ros"),
        },

        "knowledge": {
            "path": KNOWLEDGE,
            "notes": sum(1 for n in notes if n.get("source") == "note"),
            "guides": sum(1 for n in notes if n.get("source") == "guide"),
            "offline": True,
        },
        "assistant": {
            # `ai` is Claude Code started with this machine's context already in
            # its environment. Report whether it can actually be launched from
            # here rather than offering a button that does nothing.
            "cli": os.path.exists("/usr/local/bin/ai"),
            "claude": bool(_which("claude")),
            "terminal": bool(_which("xfce4-terminal")),
            "display": os.environ.get("DISPLAY") or "",
        },
        "chat": {
            # Tier 1 always works. Tier 2 is opt-in per message and the panel
            # states its two costs - the network and the operator's account -
            # before the button exists, not after it is pressed.
            "local": True,
            "claude": os.path.isfile(CLAUDE_BIN) and os.access(CLAUDE_BIN, os.X_OK),
            "claude_bin": CLAUDE_BIN,
            "escalate_timeout_s": CLAUDE_TIMEOUT_S,
            "corpus": len(notes),
        },
    }


def _which(name):
    for d in (os.environ.get("PATH") or "").split(os.pathsep):
        p = os.path.join(d, name)
        if os.path.isfile(p) and os.access(p, os.X_OK):
            return p
    return None


# ---------------------------------------------------------------- actions
def _know(params):
    """Search the notes offline. Ranked, with the matching line as evidence."""
    q = (params.get("q") or "").strip()
    if not q:
        return {"ok": False, "error": "nothing to search for"}
    if not QUERY_OK.match(q):
        return {"ok": False, "error": "query may only contain letters, digits, "
                                      "spaces and . _ : / + -"}
    terms = [t.lower() for t in q.split() if t]
    corpus = _build_index()

    def _search(require_all):
        found = []
        for note in corpus:
            low = note["text"].lower()
            score = sum(low.count(t) for t in terms)
            if not score:
                continue
            if require_all and not all(t in low for t in terms):
                continue
            found.append((note, low, score))
        return found

    matched = _search(True)
    partial = False
    if not matched and len(terms) > 1:
        # Better than "nothing found": say which words carried the match rather
        # than making the operator guess which one was wrong.
        matched = _search(False)
        partial = bool(matched)

    hits = []
    for note, low, score in matched:
        # The first line containing the rarest term is the useful excerpt; the
        # first line containing ANY term is usually the title again.
        present = [t for t in terms if t in low] or terms
        rarest = min(present, key=lambda t: low.count(t))
        excerpt = ""
        for line in note["text"].splitlines():
            if rarest in line.lower() and len(line.strip()) > 20:
                excerpt = line.strip()[:300]
                break
        hits.append({"name": note["name"], "title": note["title"],
                     "source": note.get("source", "note"),
                     "matched": present, "score": score, "excerpt": excerpt})
    hits.sort(key=lambda h: -h["score"])
    return {"ok": True, "query": q, "hits": hits[:12], "searched": len(corpus),
            "partial": partial}


def _note(params):
    """Return one note's text so a finding's citation can be read in place.

    The name must be one the index already produced. There is no path here for
    the caller to influence - a basename that is not in the index is refused,
    so "../../etc/shadow" is not rejected by pattern matching but by simply not
    being a note.
    """
    name = params.get("name") or ""
    # A citation reads "fpms-m2-on-ros.md - 'The Pi's IP changes constantly'",
    # so accept the leading filename of a citation string too.
    name = name.split()[0].strip().rstrip(",;") if name.split() else ""
    index = {n["name"]: n for n in _build_index()}
    note = index.get(name)
    if note is None:
        return {"ok": False, "error": "no such note: %s" % (name or "(empty)"),
                "available": len(index)}
    return {"ok": True, "name": note["name"], "title": note["title"],
            "text": note["text"][:200_000]}


def _open_assistant(params):
    """Launch `ai` in a terminal window.

    Fixed argv, no shell, and nothing the caller supplies reaches it. The one
    parameter is a directory chosen from a fixed set, because the assistant
    behaves differently depending on where it starts.
    """
    where = params.get("where", "home")
    dirs = {"home": os.path.expanduser("~"),
            "project": os.path.expanduser("~/FPMS"),
            "cortex": os.path.dirname(os.path.abspath(__file__))}
    cwd = dirs.get(where)
    if cwd is None:
        return {"ok": False, "error": "where must be one of: %s" % ", ".join(sorted(dirs))}
    if not os.path.isdir(cwd):
        return {"ok": False, "error": "%s does not exist on this machine" % cwd}
    if not os.path.exists("/usr/local/bin/ai"):
        return {"ok": False, "error": "the `ai` command is not installed"}
    term = _which("xfce4-terminal")
    if not term:
        return {"ok": False, "error": "no terminal emulator found"}
    if not os.environ.get("DISPLAY"):
        # The Cortex backend can be started from a service or over SSH, where
        # there is no display to open a window on. Say what to type instead.
        return {"ok": False,
                "error": "no DISPLAY - the backend is not attached to the "
                         "desktop session. Open a terminal and run: ai"}
    try:
        subprocess.Popen(
            [term, "--title=FPMS Assistant", "--working-directory=" + cwd,
             "--command=/usr/local/bin/ai"],
            stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL, start_new_session=True)
    except OSError as exc:
        return {"ok": False, "error": str(exc)}
    return {"ok": True, "detail": "assistant opened in %s" % cwd}


def actions():
    return {"know": _know, "note": _note, "open_assistant": _open_assistant,
            # ask is instant and offline; ask_claude is neither, which is why
            # they are two actions and not one with a flag.
            "ask": _ask, "ask_claude": _ask_claude, "fix": _fix}


if __name__ == "__main__":
    t0 = time.perf_counter()
    s = state()
    cost = (time.perf_counter() - t0) * 1000
    print("state() cost: %.1f ms   (the registry turns each ms into ~2 s of "
          "refresh interval)" % cost)
    print("snapshot age: %s s   stale: %s   %s" %
          (s["snapshot_age_s"], s["snapshot_stale"], s["snapshot_error"]))
    print("findings: %(critical)d critical, %(warning)d warning, %(info)d info"
          % s["counts"])
    for f in s["findings"]:
        print("  [%-8s] %s" % (f.get("severity"), f.get("title")))
        print("             fix: %s" % (f.get("fix") or "")[:90])
        print("             via: %s" % (f.get("cite") or "")[:90])
        act = f.get("act") or {}
        print("             one-click: %s" % (
            "%s -> %s %s" % (act.get("label"), act.get("verb"),
                             json.dumps(act.get("params")))
            if act.get("kind") == "verb" else "no verb: " + (act.get("why_not") or "")[:70]))

    print()
    print("TRENDS (%d samples in the ring, %.0f s window)"
          % (s["history_samples"], TREND_WINDOW_S))
    if not s["trends"]:
        print("  nothing is moving fast enough to predict - and silence is the "
              "correct output here, not a flat line drawn confidently")
    for t in s["trends"]:
        print("  [%-8s] %s" % (t["severity"], t["text"]))
        print("             %s" % t["detail"])
        print("             R2=%s over %s samples / %ss"
              % (t["r2"], t["samples"], t["window_s"]))

    print()
    print("WHAT I WOULD DO NEXT")
    if s["plan_note"]:
        print("  " + s["plan_note"])
    for item in s["plan"]:
        print("  %d. [%-8s] %s" % (item["rank"], item["severity"], item["title"]))
        print("        %s" % item["detail"][:150])
        print("        %s" % ("button: " + item["label"] + "  (fix_id=%s)" % item["fix_id"]
                              if item.get("fix_id") else "run: " + (item.get("command") or "--")))

    print()
    print("vitals:", json.dumps(s["vitals"]))
    print("helper:", json.dumps(s["helper"]))
    print("chat:", json.dumps(s["chat"]))

    print()
    print("LOCAL CHAT - offline, no network, no subprocess")
    q = "why does the wifi drop and ssh refuse connections?"
    t0 = time.perf_counter()
    a = _ask({"q": q})
    print("  Q: %s   (%.1f ms)" % (q, (time.perf_counter() - t0) * 1000))
    print("  cite: %s" % (a.get("cite") or {}).get("name"))
    print("  A: %s" % a["answer"][:400])
    for line in a.get("live", []):
        print("  live: %s" % line)
    print("  also: %s" % ", ".join(a.get("others") or []))

    print()
    print("knowledge: %d notes in %s" % (s["knowledge"]["notes"], s["knowledge"]["path"]))
    r = _know({"q": "power save"})
    for h in r["hits"][:3]:
        print("  %-44s x%d  %s" % (h["name"], h["score"], h["excerpt"][:60]))
    print()
    print("assistant:", s["assistant"])
    print("recent events:")
    for e in s["events"][:4]:
        print("  %s  %-10s %s" % (time.strftime("%H:%M:%S", time.localtime(e.get("ts", 0))),
                                  e.get("severity"), e.get("title")))
