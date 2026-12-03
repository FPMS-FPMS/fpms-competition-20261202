#!/usr/bin/env python3
"""cortex-helper - the ONLY thing in Cortex that runs as root.

The Cortex UI is a web page. It runs as `aryan`, in Chrome, and it must be able
to change PL1, drive the LEDs, toggle the hotspot and set cgroup limits - all of
which need root. Handing a web page a way to run root commands is how you turn a
control panel into a rootkit, so the boundary is drawn here, deliberately narrow:

  * root runs ONLY this file, as a systemd service
  * it listens on a UNIX SOCKET at /run/fpms/cortex.sock, mode 0660, group aryan
    - not a TCP port. A socket cannot be reached from the network at all, which
      matters on a machine that joins untrusted venue wifi and ships a known
      default password.
  * it accepts a FIXED SET OF VERBS. Not commands - verbs. There is no path, no
    shell string and no filename anywhere in the protocol that the caller
    controls freely.
  * every parameter is validated against an explicit allowlist or a numeric
    range before it reaches the kernel.

If you are adding a capability, add a verb with its own validator. Do not add a
"run this" verb. The moment one exists, everything above is decoration.

    cortex-helper --serve          run the daemon (as root, from the unit)
    cortex-helper --selftest       validate every verb's guards, change nothing
"""

import errno
import grp
import json
import os
import re
import socket
import stat
import subprocess
import sys
import threading
import time

SOCK = "/run/fpms/cortex.sock"
GROUP = "aryan"

# ---------------------------------------------------------------- validators
LED_DIR = "/sys/class/leds"
RAPL = "/sys/class/powercap/intel-rapl:0"

# PL1 in microwatts. The i7-7500U is a 15 W part; firmware ships 25 W cTDP-up,
# which pins it on the 95 C throttle. Below 8 W the machine is unusable; above
# 25 W is beyond what firmware itself offers, so both ends are refused.
PL1_MIN_UW = 8_000_000
PL1_MAX_UW = 25_000_000

GOVERNORS = ("performance", "powersave", "schedutil", "conservative", "ondemand")
SAFE_NAME = re.compile(r"^[A-Za-z0-9_.:-]{1,64}$")


def _leds():
    try:
        return sorted(n for n in os.listdir(LED_DIR)
                      if os.path.isdir(os.path.join(LED_DIR, n)))
    except OSError:
        return []


def _write_verify(path, value):
    """Write to /sys and READ IT BACK.

    /sys writes fail silently on this machine - a documented rule of this
    project, and the reason fpms-powercap once logged "PL1 clamped" while
    nothing had been clamped. Nothing here reports success it has not seen.
    """
    try:
        with open(path, "w") as fh:
            fh.write(str(value))
    except OSError as exc:
        return False, "write failed: %s" % exc
    try:
        with open(path) as fh:
            got = fh.read().strip()
    except OSError as exc:
        return False, "readback failed: %s" % exc
    ok = got == str(value).strip()
    return ok, ("ok" if ok else "wrote %s but reads %s" % (value, got))


# -------------------------------------------------------------------- verbs
def v_led_set(p):
    """Set one LED's brightness. Name must be an LED that exists."""
    name = p.get("led", "")
    if name not in _leds():
        return {"ok": False, "error": "no such led"}
    try:
        val = int(p.get("brightness", 0))
    except (TypeError, ValueError):
        return {"ok": False, "error": "brightness must be an integer"}
    d = os.path.join(LED_DIR, name)
    try:
        with open(os.path.join(d, "max_brightness")) as fh:
            mx = int(fh.read().strip())
    except (OSError, ValueError):
        mx = 1
    if not 0 <= val <= mx:
        return {"ok": False, "error": "brightness out of range 0..%d" % mx}
    ok, why = _write_verify(os.path.join(d, "brightness"), val)
    return {"ok": ok, "detail": why}


def v_led_trigger(p):
    """Set an LED's trigger, but only to one this kernel actually offers."""
    name = p.get("led", "")
    trig = p.get("trigger", "")
    if name not in _leds():
        return {"ok": False, "error": "no such led"}
    if not SAFE_NAME.match(trig):
        return {"ok": False, "error": "bad trigger name"}
    d = os.path.join(LED_DIR, name)
    try:
        with open(os.path.join(d, "trigger")) as fh:
            available = fh.read().replace("[", "").replace("]", "").split()
    except OSError as exc:
        return {"ok": False, "error": str(exc)}
    if trig not in available:
        return {"ok": False, "error": "trigger not supported by this kernel"}
    try:
        with open(os.path.join(d, "trigger"), "w") as fh:
            fh.write(trig)
    except OSError as exc:
        return {"ok": False, "error": str(exc)}
    return {"ok": True, "detail": "trigger=%s" % trig}


def v_led_pattern(p):
    """Load a pattern into ledtrig_pattern.

    The pattern is a list of (brightness, milliseconds) pairs. It is rebuilt
    here from validated integers rather than passed through as a string, so a
    caller cannot inject anything into the sysfs write.
    """
    name = p.get("led", "")
    if name not in _leds():
        return {"ok": False, "error": "no such led"}
    pairs = p.get("pattern") or []
    if not isinstance(pairs, list) or not 1 <= len(pairs) <= 64:
        return {"ok": False, "error": "pattern must be 1..64 pairs"}
    d = os.path.join(LED_DIR, name)
    try:
        with open(os.path.join(d, "max_brightness")) as fh:
            mx = int(fh.read().strip())
    except (OSError, ValueError):
        mx = 1
    out = []
    for item in pairs:
        try:
            b, ms = int(item[0]), int(item[1])
        except (TypeError, ValueError, IndexError):
            return {"ok": False, "error": "pattern pairs must be [brightness, ms]"}
        if not 0 <= b <= mx or not 1 <= ms <= 60000:
            return {"ok": False, "error": "pattern value out of range"}
        out.append("%d %d" % (b, ms))
    body = " ".join(out)
    try:
        with open(os.path.join(d, "pattern"), "w") as fh:
            fh.write(body)
    except OSError as exc:
        return {"ok": False, "error": "pattern write failed: %s" % exc}
    return {"ok": True, "detail": "%d steps" % len(out)}


def v_pl1_set(p):
    """Set the sustained package power limit, within a sane band."""
    try:
        uw = int(p.get("uw", 0))
    except (TypeError, ValueError):
        return {"ok": False, "error": "uw must be an integer"}
    if not PL1_MIN_UW <= uw <= PL1_MAX_UW:
        return {"ok": False,
                "error": "PL1 must be between %d and %d uW" % (PL1_MIN_UW, PL1_MAX_UW)}
    ok, why = _write_verify(os.path.join(RAPL, "constraint_0_power_limit_uw"), uw)
    # Raising PL1 above nominal is undone by fpms-selfheal within 120 s unless
    # this marker exists. Without it the chosen mode silently does not stick,
    # which is a documented trap on this machine.
    try:
        os.makedirs("/run/fpms", exist_ok=True)
        if uw > 15_000_000:
            with open("/run/fpms/power-mode-override", "w") as fh:
                fh.write("%d\n" % uw)
        elif os.path.exists("/run/fpms/power-mode-override"):
            os.unlink("/run/fpms/power-mode-override")
    except OSError:
        pass
    return {"ok": ok, "detail": why}


def v_governor_set(p):
    gov = p.get("governor", "")
    if gov not in GOVERNORS:
        return {"ok": False, "error": "unknown governor"}
    n = 0
    base = "/sys/devices/system/cpu"
    for cpu in sorted(os.listdir(base)):
        if not re.match(r"^cpu\d+$", cpu):
            continue
        path = os.path.join(base, cpu, "cpufreq", "scaling_governor")
        if os.path.exists(path):
            ok, _ = _write_verify(path, gov)
            n += 1 if ok else 0
    return {"ok": n > 0, "detail": "set on %d cpu(s)" % n}


def v_sysctl_set(p):
    """A tiny allowlist of vm knobs. Not arbitrary sysctl."""
    ALLOWED = {"vm.swappiness": (0, 200),
               "vm.dirty_ratio": (1, 80),
               "vm.dirty_background_ratio": (1, 50),
               "vm.vfs_cache_pressure": (1, 500)}
    key = p.get("key", "")
    if key not in ALLOWED:
        return {"ok": False, "error": "not an allowed key"}
    lo, hi = ALLOWED[key]
    try:
        val = int(p.get("value"))
    except (TypeError, ValueError):
        return {"ok": False, "error": "value must be an integer"}
    if not lo <= val <= hi:
        return {"ok": False, "error": "value out of range %d..%d" % (lo, hi)}
    ok, why = _write_verify("/proc/sys/" + key.replace(".", "/"), val)
    return {"ok": ok, "detail": why}


def v_nm(p):
    """NetworkManager, via nmcli, with the ACTION chosen from a fixed set.

    The connection name is validated, never interpolated into a shell string,
    and nmcli is invoked as an argv list. There is no shell anywhere here.
    """
    act = p.get("act", "")
    name = p.get("name", "")
    if act not in ("up", "down"):
        return {"ok": False, "error": "act must be up or down"}
    if not SAFE_NAME.match(name):
        return {"ok": False, "error": "bad connection name"}
    try:
        r = subprocess.run(["nmcli", "connection", act, name],
                           capture_output=True, text=True, timeout=45)
    except (OSError, subprocess.TimeoutExpired) as exc:
        return {"ok": False, "error": str(exc)}
    return {"ok": r.returncode == 0,
            "detail": (r.stdout or r.stderr).strip()[:300]}


# ---------------------------------------------------------------- cgroup v2
# The governor's write path. The UI can already constrain anything inside the
# user manager's delegated tree WITHOUT root - those files are owned by uid
# 1000 - so the only thing that has to come through here is the handful of
# cgroups owned by root. They are named, not passed as paths: the caller picks
# a KEY from this table and never gets to say where the write lands.
CGROUP_TARGETS = {
    "session": "/sys/fs/cgroup/user.slice/user-1000.slice",
    "user-manager": "/sys/fs/cgroup/user.slice/user-1000.slice/user@1000.service",
}

# The floors exist because this machine has 11 GiB, two cores, and runs the
# ground station. A memory.max under half a gig on the slice that holds Xorg
# does not "limit" the desktop, it ends it.
CG_MEM_FLOOR = 512 * 1024 * 1024
CG_CPU_MIN_PCT = 5
CG_PERIOD_US = 100_000


def _cg_bytes(v):
    """Accept an int, a digit string, or 'max'. Nothing else, no suffixes."""
    if isinstance(v, str) and v.strip() == "max":
        return "max"
    try:
        n = int(v)
    except (TypeError, ValueError):
        return None
    if n <= 0:
        return None
    return n - (n % 4096)          # page-align so the readback compares equal


def v_cgroup_limit(p):
    """Set ONE cgroup v2 knob on ONE named root-owned cgroup.

    memory.high throttles and reclaims; memory.max kills. That difference is
    the whole safety story here, so max is refused when the target is already
    using more than the ceiling asked for - that write is an OOM kill of the
    desktop session dressed up as a setting.
    """
    target = p.get("target", "")
    base = CGROUP_TARGETS.get(target)
    if base is None:
        return {"ok": False, "error": "unknown target",
                "targets": sorted(CGROUP_TARGETS)}
    if not os.path.isdir(base):
        return {"ok": False, "error": "target cgroup does not exist: %s" % base}

    key = p.get("key", "")
    if key not in ("memory.high", "memory.max", "cpu.max", "cpu.weight"):
        return {"ok": False, "error": "key must be memory.high, memory.max, "
                                      "cpu.max or cpu.weight"}
    path = os.path.join(base, key)
    if not os.path.exists(path):
        return {"ok": False, "error": "%s has no %s (controller not enabled "
                                      "in the parent's subtree_control)" % (target, key)}

    raw = p.get("value")

    if key in ("memory.high", "memory.max"):
        val = _cg_bytes(raw)
        if val is None:
            return {"ok": False, "error": "value must be a positive integer of "
                                          "bytes, or 'max'"}
        if val != "max" and val < CG_MEM_FLOOR:
            return {"ok": False,
                    "error": "refusing below %d MiB - this slice holds the "
                             "desktop session" % (CG_MEM_FLOOR // 1048576)}
        if key == "memory.max" and val != "max":
            # A hard ceiling on the slice that holds Xorg, the window manager,
            # the terminal and every app is never a "limit" - it is a machine
            # that thrashes until someone reboots it. This is not theoretical:
            # a 512 MiB memory.max on this slice (the old CG_MEM_FLOOR, which
            # the floor check below ACCEPTS because it tests `<` not `<=`) was
            # measured here at 739329 throttle events, 24000 swap-in and 24700
            # swap-out pages/s and 26000 major faults/s, with 8 GiB of RAM
            # free and idle. Nothing was OOM-killed, nothing was logged: the
            # desktop just stopped working. memory.high reclaims instead, and
            # is the correct knob for this cgroup.
            if target == "session":
                return {"ok": False,
                        "error": "refusing memory.max on the desktop session "
                                 "slice - a hard ceiling here thrashes the "
                                 "machine instead of limiting it. Use "
                                 "memory.high, which reclaims rather than "
                                 "killing, or cgroup.reset to clear it."}
            try:
                with open(os.path.join(base, "memory.current")) as fh:
                    cur = int(fh.read().strip())
            except (OSError, ValueError):
                cur = 0
            if cur and val < cur:
                return {"ok": False,
                        "error": "refusing memory.max=%d MiB below the %d MiB "
                                 "already in use - the kernel would OOM-kill "
                                 "this slice immediately. Use memory.high, "
                                 "which reclaims instead of killing."
                                 % (val // 1048576, cur // 1048576)}
        ok, why = _write_verify(path, val)
        return {"ok": ok, "detail": why, "target": target, "key": key, "value": val}

    if key == "cpu.weight":
        try:
            n = int(raw)
        except (TypeError, ValueError):
            return {"ok": False, "error": "cpu.weight must be an integer"}
        if not 1 <= n <= 10_000:
            return {"ok": False, "error": "cpu.weight out of range 1..10000"}
        ok, why = _write_verify(path, n)
        return {"ok": ok, "detail": why, "target": target, "key": key, "value": n}

    # cpu.max: the caller sends a PERCENT OF THE MACHINE, not a quota pair, so
    # there is no free-form string to write into a kernel file.
    if isinstance(raw, str) and raw.strip() == "max":
        ok, why = _write_verify(path, "max")
        return {"ok": ok, "detail": why, "target": target, "key": key, "value": "max"}
    try:
        pct = float(raw)
    except (TypeError, ValueError):
        return {"ok": False, "error": "cpu.max value must be a percent, or 'max'"}
    ncpu = os.cpu_count() or 1
    if not CG_CPU_MIN_PCT <= pct <= 100 * ncpu:
        return {"ok": False,
                "error": "percent out of range %d..%d (100 per core, %d cores)"
                         % (CG_CPU_MIN_PCT, 100 * ncpu, ncpu)}
    quota = int(CG_PERIOD_US * pct / 100.0)
    ok, why = _write_verify(path, "%d %d" % (quota, CG_PERIOD_US))
    return {"ok": ok, "detail": why, "target": target, "key": key,
            "value": "%d %d" % (quota, CG_PERIOD_US), "pct": pct}


def v_cgroup_reset(p):
    """Lift every limit this helper can set on one named target."""
    target = p.get("target", "")
    base = CGROUP_TARGETS.get(target)
    if base is None:
        return {"ok": False, "error": "unknown target",
                "targets": sorted(CGROUP_TARGETS)}
    done, failed = [], []
    for key, default in (("memory.high", "max"), ("memory.max", "max"),
                         ("cpu.max", "max"), ("cpu.weight", "100")):
        path = os.path.join(base, key)
        if not os.path.exists(path):
            continue
        ok, why = _write_verify(path, default)
        (done if ok else failed).append(key if ok else "%s (%s)" % (key, why))
    return {"ok": not failed, "detail": "cleared: %s" % (", ".join(done) or "nothing"),
            "failed": failed}



# ------------------------------------------------------------- backlight
BACKLIGHT_DIR = "/sys/class/backlight"
# 5% of max. Zero is a black screen on a machine with no second display, and an
# operator who cannot see the Cortex cannot undo what they just did.
BACKLIGHT_FLOOR_PCT = 5


def _backlights():
    try:
        return sorted(os.listdir(BACKLIGHT_DIR))
    except OSError:
        return []


def v_backlight_set(p):
    """Screen brightness, as a percentage. The device is named, never a path."""
    dev = p.get("device") or (_backlights()[0] if _backlights() else "")
    if dev not in _backlights():
        return {"ok": False, "error": "no such backlight", "devices": _backlights()}
    base = os.path.join(BACKLIGHT_DIR, dev)
    try:
        with open(os.path.join(base, "max_brightness")) as fh:
            mx = int(fh.read().strip())
    except (OSError, ValueError) as exc:
        return {"ok": False, "error": "cannot read max_brightness: %s" % exc}
    try:
        pct = float(p.get("percent"))
    except (TypeError, ValueError):
        return {"ok": False, "error": "percent must be a number"}
    if not BACKLIGHT_FLOOR_PCT <= pct <= 100:
        return {"ok": False,
                "error": "percent out of range %d..100 - below %d%% the panel is "
                         "dark and there is no second display to undo it from"
                         % (BACKLIGHT_FLOOR_PCT, BACKLIGHT_FLOOR_PCT)}
    val = max(1, int(round(mx * pct / 100.0)))
    ok, why = _write_verify(os.path.join(base, "brightness"), val)
    return {"ok": ok, "detail": why, "device": dev, "raw": val, "max": mx}


# --------------------------------------------------------------- systemd
# An ALLOWLIST of units, not a pattern. `systemctl restart <caller's string>` is
# a root shell with extra steps, and a glob like "fpms-*" would also match a
# unit somebody drops in later. Nothing that would end the desktop session, or
# the operator's way back into the machine, is on this list.
UNIT_ALLOW = {
    "fpms-powercap.service", "fpms-monitor.service", "fpms-lights.service",
    "fpms-warm-store.service", "fpms-ros-load.service", "fpms-tier-pin.service",
    "fpms-cortex-helper.service", "fpms-tcore-resident.service",
    "NetworkManager.service",
}
UNIT_ACTS = ("start", "stop", "restart")


def v_systemd_unit(p):
    """start/stop/restart ONE unit from a fixed list. No shell, argv only."""
    unit = p.get("unit", "")
    act = p.get("act", "")
    if unit not in UNIT_ALLOW:
        return {"ok": False, "error": "unit is not on the allowlist",
                "units": sorted(UNIT_ALLOW)}
    if act not in UNIT_ACTS:
        return {"ok": False, "error": "act must be one of: %s" % ", ".join(UNIT_ACTS)}
    # Stopping the helper from inside the helper leaves the UI with nothing that
    # could start it again, so that one is a restart at most.
    if unit == "fpms-cortex-helper.service" and act == "stop":
        return {"ok": False,
                "error": "refusing to stop the helper from inside the helper - "
                         "nothing left could start it. Use: sudo systemctl stop "
                         "fpms-cortex-helper"}
    try:
        r = subprocess.run(["systemctl", act, unit],
                           capture_output=True, text=True, timeout=60)
    except (OSError, subprocess.TimeoutExpired) as exc:
        return {"ok": False, "error": str(exc)}
    return {"ok": r.returncode == 0, "unit": unit, "act": act,
            "detail": (r.stdout or r.stderr).strip()[:300] or "%s %s" % (act, unit)}


# ---------------------------------------------------------------- energy
# WHY THIS VERB IS SHAPED THE WAY IT IS
#
# /sys/class/powercap/intel-rapl:0/energy_uj is mode 0400 root:root on this
# kernel, and deliberately: PLATYPUS (CVE-2020-8694) showed that a local
# unprivileged reader sampling RAPL at high rate can recover secrets - AES keys
# and kernel ASLR offsets - from the energy signal, because the counter tracks
# instruction-level activity closely enough to be a side channel.
#
# So this does NOT hand the counter back. It returns an AVERAGE over a window
# of at least MIN_WINDOW_S, computed here, and refuses to be called more often
# than that. Coarse average power over a quarter-second is what an accelerator
# needs to prove it saved watts; it is not a signal you can extract a key from.
# If you are tempted to add a "raw counter" verb for convenience: that is the
# hardening this works around, and it exists for a reason.
RAPL_DOMAINS = {
    "package": "/sys/class/powercap/intel-rapl:0",
    "core": "/sys/class/powercap/intel-rapl:0:0",
    "uncore": "/sys/class/powercap/intel-rapl:0:1",
}
ENERGY_MIN_WINDOW_S = 0.25
_energy_last = {}          # domain -> (monotonic, uj, wrap_range)


def v_power_energy(p):
    """Average watts for one RAPL domain since the previous call.

    First call primes the counter and returns no reading - a rate needs two
    samples, and reporting 0 W for the first one would be a measurement of
    nothing dressed up as a number.
    """
    dom = p.get("domain", "package")
    base = RAPL_DOMAINS.get(dom)
    if base is None:
        return {"ok": False, "error": "unknown domain",
                "domains": sorted(RAPL_DOMAINS)}
    try:
        with open(os.path.join(base, "energy_uj")) as fh:
            uj = int(fh.read().strip())
        with open(os.path.join(base, "max_energy_range_uj")) as fh:
            wrap = int(fh.read().strip())
    except (OSError, ValueError) as exc:
        return {"ok": False, "error": "cannot read %s: %s" % (dom, exc)}

    now = time.monotonic()
    prev = _energy_last.get(dom)
    _energy_last[dom] = (now, uj, wrap)
    if prev is None:
        return {"ok": True, "domain": dom, "watts": None, "seconds": None,
                "detail": "counter primed - call again after at least %.2f s "
                          "for a reading" % ENERGY_MIN_WINDOW_S}
    dt = now - prev[0]
    if dt < ENERGY_MIN_WINDOW_S:
        # Restore the previous sample so a too-early call does not also destroy
        # the reference the caller was about to use.
        _energy_last[dom] = prev
        return {"ok": False,
                "error": "too soon: %.3f s since the last reading, minimum is "
                         "%.2f s. This window is a side-channel guard, not a "
                         "rate limit to work around." % (dt, ENERGY_MIN_WINDOW_S)}
    duj = uj - prev[1]
    if duj < 0:
        duj += wrap            # the counter wraps; it is not a negative energy
    return {"ok": True, "domain": dom, "watts": round(duj / 1e6 / dt, 3),
            "joules": round(duj / 1e6, 4), "seconds": round(dt, 3),
            "detail": "average over %.3f s" % dt}


VERBS = {
    "led.set": v_led_set,
    "led.trigger": v_led_trigger,
    "led.pattern": v_led_pattern,
    "power.pl1": v_pl1_set,
    "power.governor": v_governor_set,
    "vm.sysctl": v_sysctl_set,
    "net.connection": v_nm,
    "cgroup.limit": v_cgroup_limit,
    "cgroup.reset": v_cgroup_reset,
    "backlight.set": v_backlight_set,
    "systemd.unit": v_systemd_unit,
    "power.energy": v_power_energy,
}


# ------------------------------------------------------------------- server
def handle(conn):
    try:
        conn.settimeout(5)
        data = b""
        while len(data) < 65536:
            chunk = conn.recv(4096)
            if not chunk:
                break
            data += chunk
            if b"\n" in chunk:
                break
        req = json.loads(data.decode("utf-8", "replace").strip() or "{}")
        verb = req.get("verb", "")
        fn = VERBS.get(verb)
        if fn is None:
            resp = {"ok": False, "error": "unknown verb"}
        else:
            params = req.get("params") or {}
            if not isinstance(params, dict):
                resp = {"ok": False, "error": "params must be an object"}
            else:
                resp = fn(params)
                resp.setdefault("ok", False)
        resp["verb"] = verb
    except Exception as exc:                      # never die on a bad request
        resp = {"ok": False, "error": "%s: %s" % (type(exc).__name__, exc)}
    try:
        conn.sendall((json.dumps(resp) + "\n").encode())
    except OSError:
        pass
    finally:
        conn.close()


def serve():
    if os.geteuid() != 0:
        print("cortex-helper must run as root", file=sys.stderr)
        return 2
    os.makedirs(os.path.dirname(SOCK), exist_ok=True)
    if os.path.exists(SOCK):
        os.unlink(SOCK)
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.bind(SOCK)
    # 0660 root:aryan. The group is what lets the UI talk to it; the absence of
    # world permission is what stops anything else on the machine doing so.
    try:
        gid = grp.getgrnam(GROUP).gr_gid
        os.chown(SOCK, 0, gid)
    except KeyError:
        pass
    os.chmod(SOCK, stat.S_IRUSR | stat.S_IWUSR | stat.S_IRGRP | stat.S_IWGRP)
    s.listen(8)
    print("cortex-helper listening on %s (%d verbs)" % (SOCK, len(VERBS)))
    while True:
        try:
            conn, _ = s.accept()
        except OSError as exc:
            if exc.errno == errno.EINTR:
                continue
            raise
        threading.Thread(target=handle, args=(conn,), daemon=True).start()



def _cg_current(target):
    """memory.current for a named target, 0 if unreadable. Selftest support."""
    base = CGROUP_TARGETS.get(target, "")
    try:
        with open(os.path.join(base, "memory.current")) as fh:
            return int(fh.read().strip())
    except (OSError, ValueError):
        return 0


def _cg_read(target, key):
    """Read one cgroup knob as a string, or None. Never writes."""
    base = CGROUP_TARGETS.get(target)
    if not base:
        return None
    try:
        with open(os.path.join(base, key)) as fh:
            return fh.read().strip()
    except OSError:
        return None


def selftest():
    """Prove every guard rejects bad input. Changes nothing."""
    ok = True

    def check(name, cond):
        nonlocal ok
        print("  %-52s %s" % (name, "PASS" if cond else "FAIL"))
        ok = ok and bool(cond)

    check("no verb named anything like 'run' or 'exec'",
          not any(k for k in VERBS if "run" in k or "exec" in k or "shell" in k))
    check("unknown verb is rejected", VERBS.get("../../etc/shadow") is None)
    check("led.set rejects an unknown led",
          v_led_set({"led": "../../../etc/shadow"})["ok"] is False)
    check("led.set rejects a non-integer brightness",
          v_led_set({"led": _leds()[0] if _leds() else "x",
                     "brightness": "999; rm -rf /"})["ok"] is False)
    check("led.trigger rejects an injected name",
          v_led_trigger({"led": "x", "trigger": "a b; reboot"})["ok"] is False)
    check("led.pattern rejects a huge pattern",
          v_led_pattern({"led": _leds()[0] if _leds() else "x",
                         "pattern": [[1, 1]] * 999})["ok"] is False)
    check("pl1 rejects 0 W", v_pl1_set({"uw": 0})["ok"] is False)
    check("pl1 rejects 60 W", v_pl1_set({"uw": 60_000_000})["ok"] is False)
    check("governor rejects an unknown value",
          v_governor_set({"governor": "turbo"})["ok"] is False)
    check("sysctl rejects a key not on the allowlist",
          v_sysctl_set({"key": "kernel.core_pattern", "value": 1})["ok"] is False)
    check("sysctl rejects an out-of-range value",
          v_sysctl_set({"key": "vm.swappiness", "value": 9999})["ok"] is False)
    check("cgroup.limit rejects a path instead of a target name",
          v_cgroup_limit({"target": "/sys/fs/cgroup", "key": "memory.high",
                          "value": 1 << 30})["ok"] is False)
    check("cgroup.limit rejects a key outside the four",
          v_cgroup_limit({"target": "session", "key": "cgroup.procs",
                          "value": 1})["ok"] is False)
    check("cgroup.limit rejects a memory ceiling under the floor",
          v_cgroup_limit({"target": "session", "key": "memory.high",
                          "value": 1 << 20})["ok"] is False)
    # THIS CHECK MUST NEVER WRITE. It used to call v_cgroup_limit with
    # value=CG_MEM_FLOOR against the LIVE session slice, and the guard permits
    # that write whenever the slice is using less than the ceiling asked for -
    # which is precisely the state at boot, where this function runs as
    # ExecStartPre. So every boot it clamped the desktop to 512 MiB, and the
    # trailing `or _cg_current(...) < CG_MEM_FLOOR` then made the check report
    # PASS *because* the write had succeeded. A selftest documented as
    # "Changes nothing" was the thing breaking the machine.
    #
    # memory.max on "session" is now refused unconditionally, so this call
    # cannot write regardless of how much the session is using.
    check("cgroup.limit refuses any memory.max ceiling on the session slice",
          v_cgroup_limit({"target": "session", "key": "memory.max",
                          "value": 4 << 30})["ok"] is False)
    check("...and that refusal did not touch the live cgroup",
          _cg_read("session", "memory.max") == "max"
          or _cg_read("session", "memory.max") is None)
    check("cgroup.limit rejects a cpu percent under the floor",
          v_cgroup_limit({"target": "session", "key": "cpu.max",
                          "value": 1})["ok"] is False)
    check("cgroup.limit rejects a non-numeric cpu percent",
          v_cgroup_limit({"target": "session", "key": "cpu.max",
                          "value": "100000 100000; reboot"})["ok"] is False)
    check("cgroup.reset rejects an unknown target",
          v_cgroup_reset({"target": "../../.."})["ok"] is False)
    check("backlight rejects a device that is not a backlight",
          v_backlight_set({"device": "../../../etc", "percent": 50})["ok"] is False)
    check("backlight refuses 0% (a screen nobody could read to undo it)",
          v_backlight_set({"percent": 0})["ok"] is False)
    check("backlight refuses a non-numeric percent",
          v_backlight_set({"percent": "80; reboot"})["ok"] is False)
    check("systemd.unit refuses a unit off the allowlist",
          v_systemd_unit({"unit": "lightdm.service", "act": "stop"})["ok"] is False)
    check("systemd.unit refuses an injected unit name",
          v_systemd_unit({"unit": "fpms-monitor.service; reboot",
                          "act": "restart"})["ok"] is False)
    check("systemd.unit refuses an action outside start/stop/restart",
          v_systemd_unit({"unit": "fpms-monitor.service", "act": "mask"})["ok"] is False)
    check("systemd.unit refuses to stop the helper from inside itself",
          v_systemd_unit({"unit": "fpms-cortex-helper.service", "act": "stop"})["ok"] is False)
    check("power.energy rejects an unknown domain",
          v_power_energy({"domain": "../../../etc/shadow"})["ok"] is False)
    check("power.energy refuses a second reading inside the guard window",
          (v_power_energy({"domain": "package"}),
           v_power_energy({"domain": "package"}))[1].get("ok") is False
          or not os.path.exists(RAPL_DOMAINS["package"] + "/energy_uj"))
    check("nm rejects an injected connection name",
          v_nm({"act": "up", "name": "FPMS; reboot"})["ok"] is False)
    check("nm rejects an action outside up/down",
          v_nm({"act": "delete", "name": "FPMS-Hotspot"})["ok"] is False)
    print()
    print("  SELFTEST %s   (%d verbs)" % ("PASSED" if ok else "FAILED", len(VERBS)))
    return 0 if ok else 1


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        raise SystemExit(selftest())
    if "--serve" in sys.argv:
        raise SystemExit(serve())
    print(__doc__)
