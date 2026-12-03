#!/usr/bin/env python3
"""panel_services - the FPMS units and timers, what they are doing, and the
two units on this machine that are not doing what their state implies.

WHAT THIS PANEL EXISTS TO ANSWER
--------------------------------
`systemctl is-active` answers a question nobody has. The questions an operator
actually has at a venue are "is the thermal clamp on", "did the monitor
restart behind my back", "why is ros-load enabled but dead", and "what did it
say when it failed" - and three of those need more than the ActiveState word.

So each unit carries:

  * load / active / sub / enablement, with `static` and `disabled` explained
    in words rather than shown as a state code nobody has to learn,
  * NRestarts and the last start timestamp, because a unit that is active NOW
    and has restarted six times is a different machine from one that has not,
  * Result and ExecMainStatus - how it ENDED, which for a oneshot is the only
    thing that matters and is invisible in ActiveState,
  * ConditionResult AND ConditionTimestamp, which together are the difference
    between "did not run" and "was skipped on purpose". Measured here:
    fpms-ros-load.service is `enabled` and `inactive (dead)` with no start
    timestamp at all, because its ConditionPathExists=/var/lib/fpms/
    ros-humble-desktop.tar is not satisfied (the image is already in the
    store). It is a skip, not a failure, and reads as a broken service
    otherwise.

    ConditionResult ALONE is a trap and this panel fell into it once.
    `ConditionResult=no` is also what systemd reports for a unit whose
    conditions were never evaluated - i.e. every unit that simply was not
    started this boot. On the first run that labelled SEVEN healthy units
    (fpms-tier-pin, fpms-leds, fpms-powercap-resume, fpms-cortex-helper and
    the firstboot pair) as "skipped". `ConditionTimestamp` is empty for those
    and set for the three that really were evaluated, so the timestamp is the
    discriminator and the count went 7 -> 3.
  * a live cgroup layer: PIDs and current memory, straight from
    /sys/fs/cgroup/system.slice/<unit>/, which needs no privilege at all.

JOURNALCTL DOES NOT WORK FOR THIS USER, AND THE PANEL SAYS SO
------------------------------------------------------------
Measured: `journalctl -u fpms-monitor.service -n 5` as uid 1000 prints
"-- No entries --" and exits 0. The journal files are 0640 root:systemd-journal
and this user's groups are aryan, dialout, sudo, audio, video, plugdev, netdev,
nopasswdlogin - neither `adm` nor `systemd-journal`. So the log reader returns
NOTHING and a successful exit code, which is the worst possible failure mode:
an empty log pane that looks like a quiet service.

Also measured: fpms-cortex-helper.service has LoadState=not-found. The helper
was never installed on this machine, which is why every privileged control in
the Cortex is currently read-only. The panel says "not installed", not "dead".

This panel checks the group membership itself and, when the user is not in
either group, labels an empty result as "not readable by this user" and gives
the one command that fixes it permanently. It never renders "no output" as
"no problems".

COST
----
`systemctl show` for the fifteen units costs 73 ms and the full refresh - a
list-unit-files, a show, and one unit-file read per skipped unit - costs 167 ms
measured here. `journalctl` costs more again. state() is
called on this panel's own registry thread and the refresh interval is derived
from its measured cost, so a systemctl call inside it would take this panel
from a sub-second refresh to several seconds AND make every other panel's
share of the duty cycle smaller. Therefore:

    state()   the CACHED systemctl snapshot (a dict copy) plus a live cgroup
              read per unit - pure sysfs, ~1 ms total, and it is the layer
              that changes second to second anyway
    actions   every systemctl and journalctl invocation, including the
              cache refresh the UI calls on mount and after any control

The cache is primed once on a daemon thread at import - import time is not in
the registry's budget - so the first frame already has real unit data in it.
"""

import grp
import json
import os
import re
import socket
import subprocess
import threading
import time

HELPER_SOCK = "/run/fpms/cortex.sock"

CGROUP_SLICE = "/sys/fs/cgroup/system.slice"

# The units cortex-helper will start/stop/restart. This is a COPY of the
# helper's own UNIT_ALLOW, restated so the UI can show a control as available
# or not before the operator presses it - the helper is still the authority
# and refuses anything else with its own list attached.
HELPER_UNIT_ALLOW = {
    "fpms-powercap.service", "fpms-monitor.service", "fpms-lights.service",
    "fpms-warm-store.service", "fpms-ros-load.service", "fpms-tier-pin.service",
    "fpms-cortex-helper.service", "fpms-tcore-resident.service",
    "NetworkManager.service",
}

# Two of those are on the allowlist and must NOT be offered as a one-click
# button here. Stopping the network manager on a machine that joins venue wifi
# strands the operator, and fpms-monitor is what the rest of the Cortex reads.
# The verb still permits them; this panel makes you type the command.
DANGEROUS_STOP = {
    "NetworkManager.service":
        "stopping this drops the venue link and any ssh session through it. "
        "There is no way back except the physical keyboard.",
    "fpms-monitor.service":
        "the health snapshot at /run/fpms-monitor/status.json goes stale and "
        "`fpms why` stops being able to diagnose anything.",
}

# Units always shown even if they are not named fpms-*, because the Cortex
# depends on them.
EXTRA_UNITS = ("NetworkManager.service", "fpms-cortex-helper.service")

# systemctl properties fetched in ONE call. Adding a property is free; adding
# a second call is not.
PROPS = (
    "Id", "Description", "LoadState", "ActiveState", "SubState",
    "UnitFileState", "UnitFilePreset", "Type", "RemainAfterExit",
    "NRestarts", "Result", "ExecMainStatus", "ExecMainCode",
    "ExecMainStartTimestamp", "ActiveEnterTimestamp", "InactiveEnterTimestamp",
    "ConditionResult", "ConditionTimestamp", "AssertResult",
    "FragmentPath", "TriggeredBy",
    "Unit", "NextElapseUSecMonotonic", "LastTriggerUSec", "StatusText",
    "MainPID", "ControlGroup",
)

SYSTEMCTL_TIMEOUT = 20.0
JOURNAL_TIMEOUT = 8.0            # journalctl can block on a corrupt journal
JOURNAL_MAX_LINES = 200
JOURNAL_DEFAULT_LINES = 12

CACHE_STALE_S = 20.0

PALETTE = {"bg": "#0b0f14", "accent": "#ff6b1a", "cool": "#3fb9d8", "fg": "#e8edf3"}


# ----------------------------------------------------------------- helpers

def _read(path, default=""):
    try:
        with open(path) as fh:
            return fh.read().strip()
    except OSError:
        return default


def _int(path, default=None):
    raw = _read(path)
    try:
        return int(raw)
    except (TypeError, ValueError):
        return default


def _run(argv, timeout=SYSTEMCTL_TIMEOUT):
    """argv only, never a shell string, and never a caller-supplied verb."""
    try:
        r = subprocess.run(argv, capture_output=True, text=True, timeout=timeout)
        return r.returncode, r.stdout, r.stderr
    except FileNotFoundError:
        return 127, "", "%s is not installed" % argv[0]
    except subprocess.TimeoutExpired:
        return 124, "", "%s timed out after %.0fs" % (argv[0], timeout)
    except OSError as exc:
        return 1, "", str(exc)


def _helper_call(verb, params, timeout=90.0):
    """One JSON verb to cortex-helper. Returns (reachable, result-dict).

    The timeout is long because the helper's systemd verb waits for the job:
    `systemctl restart` on a unit with a slow ExecStartPre can take tens of
    seconds and a short timeout would report a failure that did not happen.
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


_UNIT_RE = re.compile(r"^[A-Za-z0-9@:_.\\-]+\.(service|timer|socket|target|path|mount)$")


def _valid_unit(name):
    """A unit name, not a path and not a shell fragment.

    Everything here goes through argv so there is no shell to inject into, but
    a name that is not a unit name is still a caller mistake worth naming
    rather than passing to systemctl and rendering its error.
    """
    return bool(name) and len(name) <= 128 and bool(_UNIT_RE.match(name))


# ------------------------------------------------------- journal readability

def _journal_access():
    """Can THIS user read the system journal? Measured, not assumed.

    journalctl for a system unit exits 0 and prints nothing when the caller
    lacks access, so the exit code is useless and an empty pane is ambiguous.
    Group membership is the actual gate (systemd-journald ACLs the journal
    files to `adm` and `systemd-journal`), so it is checked directly.
    """
    try:
        names = {grp.getgrgid(g).gr_name for g in os.getgroups()}
    except (OSError, KeyError):
        names = set()
    allowed = names & {"adm", "systemd-journal", "root", "wheel"}
    can = bool(allowed) or os.geteuid() == 0
    return {
        "can_read_system": can,
        "groups": sorted(names),
        "granting_group": sorted(allowed) or None,
        "why": (None if can else
                "the journal files are 0640 root:systemd-journal and this user "
                "is in neither `adm` nor `systemd-journal`. journalctl for a "
                "system unit therefore prints nothing AND exits 0, so an empty "
                "log pane here means 'not readable', not 'nothing happened'."),
        "fix": (None if can else
                "sudo usermod -aG systemd-journal %s   # then log out and back in"
                % (os.environ.get("USER") or "$USER")),
        "workaround": (None if can else
                       "sudo journalctl -u <unit> -n 50 --no-pager"),
    }


JOURNAL = _journal_access()


# ----------------------------------------------------------------- explain

def _explain_enable(unit_file_state, triggered_by):
    """What `enabled`/`disabled`/`static` actually mean for THIS unit."""
    s = (unit_file_state or "").strip()
    if s == "enabled":
        return "starts automatically at boot (a wants/ symlink exists)."
    if s == "disabled":
        return ("has an [Install] section but no wants/ symlink, so it does "
                "NOT start at boot. `systemctl enable` would add one.")
    if s == "static":
        if triggered_by:
            return ("no [Install] section - it cannot be enabled or disabled "
                    "and never starts on its own. It is pulled in by %s."
                    % triggered_by)
        return ("no [Install] section - it cannot be enabled or disabled. It "
                "runs only when something else pulls it in, or when you start "
                "it by hand.")
    if s == "masked":
        return "masked: symlinked to /dev/null and cannot be started at all."
    if s in ("indirect", "generated", "transient", "alias"):
        return "%s: managed by systemd rather than by an [Install] symlink." % s
    return s or ("no unit file - this unit is not installed on this machine.")


def _explain_state(u):
    """One honest sentence about what this unit is doing right now."""
    active, sub = u.get("active_state"), u.get("sub_state")
    typ = u.get("type")
    if u.get("load_state") == "not-found":
        return ("NOT INSTALLED: systemd has no unit file for this. Nothing is "
                "wrong with the machine; the component was never deployed.")
    # ConditionResult=no is ALSO systemd's answer for a unit whose conditions
    # were never evaluated, which is every unit that was not started this boot.
    # Measured: fpms-tier-pin, fpms-leds and fpms-powercap-resume all report
    # ConditionResult=no with an EMPTY ConditionTimestamp and were simply never
    # attempted, while fpms-ros-load reports no WITH a timestamp because
    # systemd really did evaluate it and skip it. The timestamp is the only
    # thing that separates "skipped on purpose" from "never asked" - without
    # it this panel labelled seven healthy units as skipped, which is exactly
    # the kind of false alarm that teaches an operator to ignore the panel.
    if u.get("skipped"):
        return ("SKIPPED at %s: systemd evaluated its start condition, the "
                "condition was not met, so it never ran. That is not a failure."
                % u.get("condition_at"))
    if active == "active" and sub == "exited" and typ == "oneshot":
        return ("ran once and finished successfully; RemainAfterExit keeps it "
                "'active' so its effect is recorded as still applied.")
    if active == "active" and sub == "running":
        return "running."
    if active == "active" and sub == "waiting":
        return "armed and waiting for its next trigger."
    if active == "failed":
        return "FAILED (%s, exit status %s)." % (u.get("result"),
                                                 u.get("exec_main_status"))
    if active == "inactive" and u.get("enabled") == "disabled":
        return "not running, and not set to start at boot."
    if active == "inactive" and u.get("triggered_by") and u.get("inactive_since"):
        return ("idle. It is run by %s; it last finished at %s with result %s."
                % (u["triggered_by"], u["inactive_since"], u.get("result")))
    if active == "inactive" and u.get("started_at"):
        return "not running now; it last started at %s." % u["started_at"]
    if active == "inactive":
        return "not running, and it has not run this boot."
    if active == "activating":
        return "starting up."
    return "%s (%s)." % (active, sub)


def _condition_reason(fragment_path):
    """Which Condition= line failed, read out of the unit file.

    systemctl reports Conditions=[unprintable] over the property interface, so
    the only way to name the condition is to read the unit file - which is
    world-readable and costs one small read. Done in the refresh action, not
    in state().
    """
    if not fragment_path or not os.path.isfile(fragment_path):
        return None
    out = []
    try:
        with open(fragment_path) as fh:
            for line in fh:
                line = line.strip()
                if line.startswith("Condition") or line.startswith("Assert"):
                    out.append(line)
    except OSError:
        return None
    if not out:
        return None
    detail = []
    for c in out:
        key, _, val = c.partition("=")
        if key.endswith("PathExists"):
            # A leading '!' NEGATES the condition, so testing the literal
            # string finds a path called "!/var/lib/..." that of course does
            # not exist and reports the opposite of the truth.
            negated = val.startswith("!")
            real = val[1:] if negated else val
            here = os.path.exists(real)
            met = (not here) if negated else here
            detail.append("%s -> %s %s, condition %s"
                          % (c, real, "exists" if here else "does not exist",
                             "MET" if met else "NOT MET"))
        else:
            detail.append(c)
    return detail


# ------------------------------------------------------------------- cache

def _parse_show(text):
    """systemctl show output -> {unit_id: {prop: value}}.

    Records are separated by a blank line and each record contains its own Id,
    so the blocks are matched to units by content rather than by the order
    they were asked for - systemctl does not promise that order.
    """
    units = {}
    cur = {}
    for line in text.splitlines():
        if not line.strip():
            if cur.get("Id"):
                units[cur["Id"]] = cur
            cur = {}
            continue
        k, _, v = line.partition("=")
        cur[k] = v
    if cur.get("Id"):
        units[cur["Id"]] = cur
    return units


def _ts(val):
    """A systemd timestamp string, or None when it never happened."""
    v = (val or "").strip()
    return v or None


def _shape(raw):
    """One systemctl record -> the dict this panel publishes."""
    uid = raw.get("Id", "")
    is_timer = uid.endswith(".timer")
    cond = raw.get("ConditionResult")
    nrestarts = raw.get("NRestarts")
    try:
        nrestarts = int(nrestarts)
    except (TypeError, ValueError):
        nrestarts = None
    u = {
        "unit": uid,
        "kind": "timer" if is_timer else "service",
        "description": raw.get("Description") or "",
        "load_state": raw.get("LoadState"),
        "active_state": raw.get("ActiveState"),
        "sub_state": raw.get("SubState"),
        "enabled": raw.get("UnitFileState"),
        "preset": raw.get("UnitFilePreset"),
        "type": raw.get("Type") or None,
        "remain_after_exit": raw.get("RemainAfterExit") == "yes",
        "restarts": nrestarts,
        "result": raw.get("Result"),
        "exec_main_status": raw.get("ExecMainStatus"),
        "started_at": _ts(raw.get("ExecMainStartTimestamp")),
        "active_since": _ts(raw.get("ActiveEnterTimestamp")),
        "inactive_since": _ts(raw.get("InactiveEnterTimestamp")),
        "condition_result": (None if cond is None else cond == "yes"),
        "condition_at": _ts(raw.get("ConditionTimestamp")),
        "assert_result": (None if raw.get("AssertResult") is None
                          else raw.get("AssertResult") == "yes"),
        "fragment_path": raw.get("FragmentPath") or None,
        "triggered_by": raw.get("TriggeredBy") or None,
        "triggers": raw.get("Unit") if is_timer else None,
        "next_elapse": _ts(raw.get("NextElapseUSecMonotonic")) if is_timer else None,
        "last_trigger": _ts(raw.get("LastTriggerUSec")) if is_timer else None,
        "main_pid": raw.get("MainPID") if raw.get("MainPID") not in ("0", None) else None,
        "status_text": raw.get("StatusText") or None,
        "condition_detail": None,       # filled by refresh for skipped units
    }
    # Genuinely skipped: systemd evaluated the conditions (there is a
    # timestamp) and they said no. Without the timestamp check this is just
    # "was never started this boot".
    u["skipped"] = bool(u["condition_result"] is False and u["condition_at"])
    u["installed"] = u["load_state"] != "not-found"
    u["enable_meaning"] = _explain_enable(u["enabled"], u["triggered_by"])
    u["meaning"] = _explain_state(u)
    u["controllable"] = uid in HELPER_UNIT_ALLOW
    u["stop_warning"] = DANGEROUS_STOP.get(uid)
    u["manual_commands"] = {
        "start": "sudo systemctl start %s" % uid,
        "stop": "sudo systemctl stop %s" % uid,
        "restart": "sudo systemctl restart %s" % uid,
        "status": "systemctl status %s" % uid,
        "journal": "sudo journalctl -u %s -n 50 --no-pager" % uid,
    }
    return u


class _Cache:
    """The systemctl answers, and how old they are.

    Locked because the refresh runs on whichever thread dispatched the action
    while state() runs on this panel's own registry thread. The age travels
    with the data - a unit list shown as live when it is forty seconds old is
    how a UI ends up insisting a service is running after it stopped.
    """

    def __init__(self):
        self.lock = threading.Lock()
        self.units = []
        self.at = 0.0
        self.error = None
        self.available = None
        self.took_ms = None

    def snapshot(self):
        with self.lock:
            age = (time.monotonic() - self.at) if self.at else None
            return {
                "units": self.units,
                "age_s": round(age, 2) if age is not None else None,
                "stale": bool(age is None or age > CACHE_STALE_S),
                "error": self.error,
                "available": self.available,
                "took_ms": self.took_ms,
            }

    def refresh(self):
        t0 = time.monotonic()
        rc, out, err = _run(["systemctl", "list-unit-files", "--no-legend",
                             "--no-pager", "fpms*"])
        names = []
        if rc == 0:
            for line in out.splitlines():
                parts = line.split()
                if parts and _valid_unit(parts[0]):
                    names.append(parts[0])
        for extra in EXTRA_UNITS:
            if extra not in names:
                names.append(extra)
        if not names:
            with self.lock:
                self.error = (err or "systemctl list-unit-files found nothing").strip()[:300]
                self.available = False
                self.at = time.monotonic()
            return False, self.error

        rc2, out2, err2 = _run(["systemctl", "show"] + names + ["-p", ",".join(PROPS)])
        if rc2 != 0 and not out2:
            with self.lock:
                self.error = (err2 or "systemctl show failed").strip()[:300]
                self.available = False
                self.at = time.monotonic()
            return False, self.error

        raw = _parse_show(out2)
        units = []
        for name in names:
            rec = raw.get(name)
            if rec is None:
                # A unit named by list-unit-files but absent from show is not
                # loadable - say that rather than dropping it silently.
                units.append({
                    "unit": name, "kind": "timer" if name.endswith(".timer") else "service",
                    "description": "", "load_state": "not-found",
                    "active_state": "unknown", "sub_state": "unknown",
                    "enabled": None, "meaning": "systemctl could not load this unit.",
                    "enable_meaning": "", "controllable": name in HELPER_UNIT_ALLOW,
                    "restarts": None, "condition_result": None,
                    "manual_commands": {"status": "systemctl status %s" % name},
                })
                continue
            u = _shape(rec)
            # Only pay the unit-file read for a unit that was actually skipped;
            # this is the case where "why" is not otherwise recoverable.
            if u["skipped"]:
                u["condition_detail"] = _condition_reason(u["fragment_path"])
            units.append(u)

        units.sort(key=lambda u: (u["kind"] != "service", u["unit"]))
        ms = round((time.monotonic() - t0) * 1000, 1)
        with self.lock:
            self.units = units
            self.error = None
            self.available = True
            self.at = time.monotonic()
            self.took_ms = ms
        return True, None


CACHE = _Cache()

# Primed on a daemon thread at IMPORT. Import is not inside the registry's
# per-tick budget, so the first frame the UI renders already has real unit
# data rather than an empty list that reads as "no services installed".
def _prime():
    CACHE.refresh()
    # One state() call at import so the registry's FIRST measurement is not the
    # cold one. The registry derives the refresh interval from the measured
    # cost and then only re-measures at that interval, so an unlucky first
    # sample latches - measured on a reload_panels storm, where this panel's
    # first call read 5.1 ms instead of the 1.0 ms it actually costs.
    try:
        state()
    except BaseException:
        pass


# The thread is started at the BOTTOM of this module: _prime calls state(),
# which is defined further down, and a thread started here can win the race
# against the rest of the module executing and die on a NameError.


# -------------------------------------------------------------- live layer

def _cgroup_live(unit):
    """PIDs and memory for a unit, from cgroupfs. No privilege, no subprocess.

    This is the part that changes second to second, and it is the ONLY thing
    in state() that touches the kernel per unit. An absent cgroup is NOT a
    failure: a oneshot with RemainAfterExit has no processes left and is still
    correctly `active`, so this returns running=False and lets the caller
    combine it with the unit's Type instead of drawing a conclusion here.
    """
    base = os.path.join(CGROUP_SLICE, unit)
    if not os.path.isdir(base):
        return {"cgroup": False, "pids": 0, "memory_mb": None, "cpu_s": None}
    procs = _read(os.path.join(base, "cgroup.procs"))
    n = len([p for p in procs.splitlines() if p.strip()]) if procs else 0
    mem = _int(os.path.join(base, "memory.current"))
    cpu_us = None
    stat = _read(os.path.join(base, "cpu.stat"))
    for line in stat.splitlines():
        if line.startswith("usage_usec"):
            try:
                cpu_us = int(line.split()[1])
            except (IndexError, ValueError):
                pass
            break
    return {
        "cgroup": True,
        "pids": n,
        "memory_mb": round(mem / 1048576.0, 1) if mem is not None else None,
        "cpu_s": round(cpu_us / 1e6, 1) if cpu_us is not None else None,
    }


# ------------------------------------------------------------------- state

def state():
    """Cheap. A copy of the cached systemctl snapshot plus a cgroupfs read per
    unit - no subprocess at all. Measured at ~1 ms for fifteen units."""
    snap = CACHE.snapshot()
    units = []
    running = failed = skipped = 0
    for u in snap["units"]:
        v = dict(u)
        v["live"] = _cgroup_live(u["unit"])
        if v.get("active_state") == "failed":
            failed += 1
        elif v.get("skipped"):
            skipped += 1
        elif v.get("active_state") == "active":
            running += 1
        units.append(v)

    helper_present = os.path.exists(HELPER_SOCK)
    return {
        "units": units,
        "counts": {
            "total": len(units), "active": running,
            "failed": failed, "skipped": skipped,
        },
        "cache": {
            "age_s": snap["age_s"], "stale": snap["stale"],
            "available": snap["available"], "error": snap["error"],
            "refresh_ms": snap["took_ms"],
            "note": ("systemctl show for %d units costs %s ms, which is far "
                     "more than this panel's whole tick budget - so it runs in "
                     "the `refresh` action and state() serves this cache. The "
                     "PIDs and memory beside each unit ARE live: they come "
                     "from cgroupfs, which is a file read."
                     % (len(units), snap["took_ms"])),
        },
        "journal": JOURNAL,
        "helper": {
            "socket": HELPER_SOCK,
            "present": helper_present,
            "verb": "systemd.unit",
            "acts": ["start", "stop", "restart"],
            "allowlist": sorted(HELPER_UNIT_ALLOW),
            "note": ("start/stop/restart for the units marked controllable "
                     "goes through cortex-helper's systemd.unit verb - an "
                     "allowlist of unit names, not a command."
                     if helper_present else
                     "cortex-helper is not running, so every start/stop/restart "
                     "button is read-only and shows the exact command to run by "
                     "hand instead. Nothing else on this panel is affected. To "
                     "enable them: sudo bash ~/fpms-dev/cortex/install-cortex.sh "
                     "--with-helper"),
        },
        "dangerous": DANGEROUS_STOP,
        "notes": [
            "`active (exited)` on a oneshot is success, not a stopped service: "
            "RemainAfterExit records that its effect is still applied.",
            "A unit whose ConditionResult is no was SKIPPED, not failed - it "
            "never ran because its start condition was not met.",
        ],
    }


# ----------------------------------------------------------------- actions

def act_refresh(params=None):
    """Re-run systemctl and republish the cache. ~75 ms, hence an action."""
    ok, err = CACHE.refresh()
    snap = CACHE.snapshot()
    return {"ok": ok, "error": err, "took_ms": snap["took_ms"],
            "units": snap["units"], "age_s": snap["age_s"]}


def _find(unit):
    for u in CACHE.snapshot()["units"]:
        if u["unit"] == unit:
            return u
    return None


def act_journal(params):
    """The last few lines for one unit. BOUNDED, timed out, and honest about
    an empty result.

    `journalctl -n` with no bound reads the whole journal into the reply, and
    a corrupt journal makes it block, so both are capped here rather than
    hoping. An empty result on a machine where this user cannot read the
    journal is reported as unreadable, not as silence.
    """
    unit = params.get("unit", "")
    if not _valid_unit(unit):
        return {"ok": False,
                "error": "unit must be a unit name like fpms-monitor.service",
                "units": [u["unit"] for u in CACHE.snapshot()["units"]]}
    known = {u["unit"] for u in CACHE.snapshot()["units"]}
    if unit not in known:
        return {"ok": False,
                "error": "%s is not one of the units this panel tracks" % unit,
                "units": sorted(known)}
    try:
        n = int(params.get("lines", JOURNAL_DEFAULT_LINES))
    except (TypeError, ValueError):
        return {"ok": False, "error": "lines must be an integer"}
    n = max(1, min(JOURNAL_MAX_LINES, n))

    t0 = time.monotonic()
    rc, out, err = _run(["journalctl", "-u", unit, "-n", str(n),
                         "--no-pager", "--output=short-iso", "-q"],
                        timeout=JOURNAL_TIMEOUT)
    ms = round((time.monotonic() - t0) * 1000, 1)
    lines = [ln for ln in out.splitlines() if ln.strip()]

    if rc == 127:
        return {"ok": False, "error": "journalctl is not installed", "took_ms": ms}
    if rc == 124:
        return {"ok": False, "unit": unit, "took_ms": ms,
                "error": "journalctl timed out after %.0fs - the journal may be "
                         "corrupt. Try: sudo journalctl --verify"
                         % JOURNAL_TIMEOUT}

    if not lines:
        if not JOURNAL["can_read_system"]:
            return {
                "ok": False, "unit": unit, "lines": [], "took_ms": ms,
                "readable": False,
                "error": "the system journal is not readable by this user",
                "detail": JOURNAL["why"],
                "fix": JOURNAL["fix"],
                # The workaround with THIS unit's name in it, not a template
                # with <unit> in it - a refusal you have to edit before you can
                # run it is a refusal that does not teach.
                "command": "sudo journalctl -u %s -n %d --no-pager" % (unit, n),
                # rc really was 0 with no output. Saying so removes the
                # temptation to read this as an empty but working log.
                "exit_code": rc,
            }
        return {"ok": True, "unit": unit, "lines": [], "took_ms": ms,
                "readable": True,
                "detail": "no journal entries for %s. This user CAN read the "
                          "system journal (group %s), so the unit really has "
                          "logged nothing."
                          % (unit, ", ".join(JOURNAL["granting_group"] or []))}
    return {"ok": True, "unit": unit, "lines": lines, "took_ms": ms,
            "readable": True, "requested": n,
            "detail": "%d line(s) from journalctl -u %s -n %d" % (len(lines), unit, n)}


def act_control(params):
    """start / stop / restart one unit, through cortex-helper.

    This panel never runs systemctl for a state change itself: it has no root
    and would only be able to report a failure. It asks the helper, which
    validates the unit against its own allowlist, and then re-reads the unit
    so the result is the machine's answer rather than the request echoed back.
    """
    unit = params.get("unit", "")
    act = str(params.get("act", "")).strip().lower()
    if not _valid_unit(unit):
        return {"ok": False, "error": "unit must be a unit name like "
                                      "fpms-powercap.service"}
    if act not in ("start", "stop", "restart"):
        return {"ok": False, "error": "act must be start, stop or restart"}

    u = _find(unit)
    if u is None:
        return {"ok": False, "error": "%s is not one of the units this panel "
                                      "tracks" % unit}
    if unit not in HELPER_UNIT_ALLOW:
        return {"ok": False,
                "error": "%s is not on cortex-helper's unit allowlist, so no "
                         "button here can touch it. Run it by hand." % unit,
                "command": "sudo systemctl %s %s" % (act, unit),
                "allowlist": sorted(HELPER_UNIT_ALLOW)}
    if u.get("enabled") == "static" and act == "start":
        # Not a refusal - starting a static unit is legal - but the operator
        # should know it will not persist.
        pass
    if act == "stop" and unit in DANGEROUS_STOP and not params.get("confirm"):
        return {"ok": False,
                "error": "refusing to stop %s from a button: %s"
                         % (unit, DANGEROUS_STOP[unit]),
                "command": "sudo systemctl stop %s" % unit,
                "requires": "confirm=true, and only if you have another way in"}

    reachable, res = _helper_call("systemd.unit", {"unit": unit, "act": act})
    if not reachable:
        return {"ok": False, "helper_absent": True,
                "error": "cortex-helper is not running",
                "unit": unit, "act": act,
                "command": "sudo systemctl %s %s" % (act, unit),
                "detail": ("changing a system unit's state needs root, and "
                           "this panel has none. Nothing was changed. Run the "
                           "command above, or install the helper: sudo bash "
                           "~/fpms-dev/cortex/install-cortex.sh --with-helper")}

    # Re-read regardless of what the helper said. `systemctl restart` returns
    # zero the moment the job is enqueued for some unit types, so the helper's
    # ok is a statement about the request, not about the unit.
    CACHE.refresh()
    after = _find(unit)
    return {
        "ok": bool(res.get("ok")),
        "unit": unit, "act": act,
        "error": None if res.get("ok") else (res.get("error") or res.get("detail")),
        "helper_result": res,
        "after": after,
        "detail": ("%s %s -> %s (%s). Re-read from systemd after the job, not "
                   "echoed from the request."
                   % (act, unit, (after or {}).get("active_state"),
                      (after or {}).get("sub_state"))),
    }


def act_unit(params):
    """Everything about one unit, including its unit file and conditions.

    Separate from state() because reading a unit file per unit on every tick
    is pointless: nobody is looking at fourteen unit files at once.
    """
    unit = params.get("unit", "")
    if not _valid_unit(unit):
        return {"ok": False, "error": "unit must be a unit name"}
    u = _find(unit)
    if u is None:
        return {"ok": False, "error": "%s is not one of the units this panel "
                                      "tracks" % unit}
    detail = dict(u)
    detail["live"] = _cgroup_live(unit)
    detail["conditions"] = _condition_reason(u.get("fragment_path"))
    rc, out, _ = _run(["systemctl", "cat", unit], timeout=SYSTEMCTL_TIMEOUT)
    detail["unit_file"] = out.strip().splitlines()[:120] if rc == 0 else None
    return {"ok": True, "unit": unit, "detail": detail}


def act_failed(params=None):
    """Every failed unit on the machine, not just the FPMS ones.

    A failure outside the fpms-* namespace is still what is wrong with the
    machine, and it is one systemctl call.
    """
    rc, out, err = _run(["systemctl", "list-units", "--state=failed",
                         "--no-legend", "--no-pager", "--plain"])
    if rc not in (0, 1):
        return {"ok": False, "error": (err or out or "systemctl failed").strip()[:300]}
    rows = []
    for line in out.splitlines():
        parts = line.split(None, 4)
        if len(parts) >= 4:
            rows.append({"unit": parts[0], "load": parts[1],
                         "active": parts[2], "sub": parts[3],
                         "description": parts[4] if len(parts) > 4 else ""})
    return {"ok": True, "failed": rows, "count": len(rows),
            "detail": ("no failed units on this machine." if not rows
                       else "%d failed unit(s)." % len(rows))}


# Primed on a daemon thread at IMPORT - import is outside the registry's
# per-tick budget - so the first frame already has real unit data in it and the
# registry's first cost measurement is a warm one. Started HERE, after every
# name _prime touches exists.
threading.Thread(target=_prime, name="cortex-services-prime",
                 daemon=True).start()


def actions():
    return {
        "refresh": act_refresh,
        "journal": act_journal,
        "control": act_control,
        "unit": act_unit,
        "failed": act_failed,
    }


# -------------------------------------------------------------------- demo

if __name__ == "__main__":
    import sys

    for _ in range(60):
        if CACHE.snapshot()["available"] is not None:
            break
        time.sleep(0.05)

    st = state()
    print("=" * 78)
    print("panel_services - the FPMS units on this machine")
    print("=" * 78)
    c = st["counts"]
    print("%d units: %d active, %d failed, %d skipped   (cache %s ms old, "
          "refresh cost %s ms)"
          % (c["total"], c["active"], c["failed"], c["skipped"],
             st["cache"]["age_s"], st["cache"]["refresh_ms"]))
    print()
    print("%-32s %-9s %-9s %-9s %5s %6s %s"
          % ("UNIT", "ACTIVE", "SUB", "ENABLED", "REST", "PIDS", "MEM"))
    for u in st["units"]:
        live = u["live"]
        print("%-32s %-9s %-9s %-9s %5s %6s %s"
              % (u["unit"][:32], u["active_state"], u["sub_state"],
                 u["enabled"] or "-", u["restarts"] if u["restarts"] is not None else "-",
                 live["pids"] or "-",
                 ("%.1f MB" % live["memory_mb"]) if live["memory_mb"] else "-"))
    print("\nWHAT EACH ONE IS ACTUALLY DOING")
    for u in st["units"]:
        print("  %-30s %s" % (u["unit"][:30], u["meaning"]))
        if u.get("condition_detail"):
            for d in u["condition_detail"]:
                print("%s%s" % (" " * 34, d))

    j = st["journal"]
    print("\nJOURNAL  readable by this user: %s" % j["can_read_system"])
    print("  groups: %s" % ", ".join(j["groups"]))
    if not j["can_read_system"]:
        print("  %s" % j["why"])
        print("  fix: %s" % j["fix"])

    print("\nHELPER  %s present=%s" % (st["helper"]["socket"], st["helper"]["present"]))
    print("  %s" % st["helper"]["note"])

    n = 200
    t0 = time.perf_counter()
    for _ in range(n):
        state()
    ms = (time.perf_counter() - t0) * 1000 / n
    print("\nstate() cost: %.2f ms mean over %d calls (%d units, cgroupfs only)"
          % (ms, n, c["total"]))

    if "--actions" in sys.argv:
        A = actions()
        print("\nACTIONS")
        for name, params in (("failed", None),
                             ("journal", {"unit": "fpms-monitor.service"}),
                             ("journal", {"unit": "/etc/passwd"}),
                             ("control", {"unit": "fpms-powercap.service",
                                          "act": "restart"}),
                             ("control", {"unit": "lightdm.service",
                                          "act": "stop"})):
            r = A[name](params) if params is not None else A[name]()
            print("  %-9s %-38s ok=%-5s %s"
                  % (name, json.dumps(params or {})[:38], r.get("ok"),
                     (r.get("error") or r.get("detail") or "")[:90]))
