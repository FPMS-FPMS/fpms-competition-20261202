#!/usr/bin/env python3
"""FPMS Cortex - PERFORMANCE PROFILES + RESOURCE GOVERNOR (backend).

Contract
--------
    state()   -> dict                     everything the UI renders
    actions() -> {name: callable(params) -> dict}

Python 3.13 stdlib only. This module NEVER calls sudo and never escalates.
Anything that needs root is *declared* (with the exact command) in
state()["privilege"]["needs_root"] and in each action's "needs_root" list, so
the operator runs it deliberately through the privileged helper.

Three hard rules this machine taught us, encoded here
-----------------------------------------------------
1. /sys and /proc/sys writes fail SILENTLY. Every write goes through
   verified_write(), which writes, reads back, and compares. A write with no
   read-back is not reported as success, ever.

2. systemd's own `show` output can be a lie. `systemctl --user set-property
   IOWeight=20` returns 0 and then reports `IOWeight=20` forever, while the
   kernel has no io.weight file at all because the `io` controller is not in
   the root cgroup's subtree_control. MEASURED on this machine. So every
   cgroup property is verified against the kernel file under /sys/fs/cgroup,
   never against systemd.

3. Raising PL1 above constraint_0_max_power_uw (15 W here) is undone by
   fpms-selfheal within 120 s unless /run/fpms/power-mode-override exists.
   The Speed profile therefore carries the override as a REQUIRED step, and
   leaving Speed must remove it again - while that file exists, self-heal has
   stopped guarding PL1 across resume-from-suspend.

Measured on this exact machine, 2026-08-31, before anything here was written:
   15 W PL1, turbo OFF, 4 threads busy for 50 s: a FLAT 2700 MHz the whole
   time, package settling at 69-71 C against a 100 C crit. Nothing throttled.
   Fixed-work: 1.09 M sha256/s single-thread, 2.19 M sha256/s all-threads
   (2.0x - hyperthreading buys nothing on this workload).
   => at 15 W this chip is NOT thermally limited. It is limited by
      no_turbo=1. See PROFILES[...]["evidence"].
"""

from __future__ import annotations

import errno
import json
import os
import re
import shutil
import subprocess
import time
from pathlib import Path

# --------------------------------------------------------------------------
# paths
# --------------------------------------------------------------------------
RAPL = Path("/sys/class/powercap/intel-rapl:0")
CPUDIR = Path("/sys/devices/system/cpu")
PSTATE = CPUDIR / "intel_pstate"
CGROOT = Path("/sys/fs/cgroup")
BACKLIGHT = Path("/sys/class/backlight/intel_backlight")
OVERRIDE = Path("/run/fpms/power-mode-override")
HELPER_DIR = Path("/home/aryan/fpms-dev/cortex")

UID = os.getuid()
EUID = os.geteuid()


# --------------------------------------------------------------------------
# reading: never swallow an error into a plausible-looking value
# --------------------------------------------------------------------------
def read_raw(path) -> tuple[str | None, str | None]:
    """Return (text, error). NEVER returns "" for a failed read - CLAUDE.md
    rule 1: an unreadable file and an empty file must not look the same."""
    p = Path(path)
    try:
        return p.read_text().strip(), None
    except FileNotFoundError:
        return None, "absent"
    except PermissionError:
        return None, "EACCES (root only)"
    except OSError as e:
        if e.errno == errno.ENODATA:
            return None, "ENODATA (no value)"
        return None, f"{errno.errorcode.get(e.errno, e.errno)}"
    except Exception as e:  # pragma: no cover
        return None, type(e).__name__


def read(path, cast=str, default=None):
    txt, err = read_raw(path)
    if txt is None:
        return default
    try:
        return cast(txt)
    except Exception:
        return default


def read_field(path, cast=str, unit=None) -> dict:
    """A value plus WHY it is missing, so the UI can say 'root only' instead
    of drawing a dash that reads as 'broken'."""
    txt, err = read_raw(path)
    out = {"path": str(path), "raw": txt, "value": None, "error": err}
    if unit:
        out["unit"] = unit
    if txt is not None:
        try:
            out["value"] = cast(txt)
        except Exception as e:
            out["error"] = f"unparsable: {e}"
    return out


def writable(path) -> bool:
    return os.access(str(path), os.W_OK)


# --------------------------------------------------------------------------
# writing: write, read back, compare. There is no other kind of write here.
# --------------------------------------------------------------------------
def verified_write(path, value, normalise=None) -> dict:
    """Write, then READ BACK and compare. /sys writes fail silently on this
    machine, so a write that is not read back proves nothing."""
    p = Path(path)
    want = str(value)
    res = {
        "path": str(p), "requested": want, "readback": None,
        "ok": False, "error": None, "attempted": True,
    }
    if not p.exists():
        res["error"] = "absent"
        res["attempted"] = False
        return res
    if not writable(p):
        res["error"] = "not writable by uid %d (declare it, do not attempt)" % EUID
        res["attempted"] = False
        return res
    try:
        with open(p, "w") as fh:
            fh.write(want)
    except OSError as e:
        res["error"] = f"write failed: {errno.errorcode.get(e.errno, e.errno)}"
        # fall through: still read back, the value may have partly applied
    got, err = read_raw(p)
    res["readback"] = got
    if got is None:
        res["error"] = res["error"] or f"read-back failed: {err}"
        return res
    a, b = (normalise(got), normalise(want)) if normalise else (got, want)
    res["ok"] = (a == b)
    if not res["ok"] and not res["error"]:
        res["error"] = f"write was accepted but did not take: still {got!r}"
    return res


# --------------------------------------------------------------------------
# subprocess helpers
# --------------------------------------------------------------------------
def _env():
    e = dict(os.environ)
    e.setdefault("XDG_RUNTIME_DIR", f"/run/user/{UID}")
    e.setdefault("DBUS_SESSION_BUS_ADDRESS", f"unix:path=/run/user/{UID}/bus")
    e.setdefault("DISPLAY", ":0")
    return e


def run(argv, timeout=8) -> dict:
    try:
        cp = subprocess.run(argv, capture_output=True, text=True,
                            timeout=timeout, env=_env())
        return {"argv": argv, "rc": cp.returncode,
                "out": cp.stdout.strip(), "err": cp.stderr.strip()}
    except FileNotFoundError:
        return {"argv": argv, "rc": 127, "out": "", "err": "not installed"}
    except subprocess.TimeoutExpired:
        return {"argv": argv, "rc": 124, "out": "", "err": "timeout"}
    except Exception as e:
        return {"argv": argv, "rc": 1, "out": "", "err": str(e)}


# ==========================================================================
# CPU / power / thermal collectors
# ==========================================================================
def cpu_list() -> list[int]:
    return sorted(int(p.name[3:]) for p in CPUDIR.glob("cpu[0-9]*")
                  if (p / "cpufreq").is_dir())


def cpu_state() -> dict:
    cpus = cpu_list()
    c0 = CPUDIR / "cpu0/cpufreq"
    per = []
    for i in cpus:
        d = CPUDIR / f"cpu{i}/cpufreq"
        per.append({
            "cpu": i,
            "khz": read(d / "scaling_cur_freq", int),
            "epp": read(d / "energy_performance_preference"),
            "gov": read(d / "scaling_governor"),
        })
    khz = [p["khz"] for p in per if p["khz"]]
    epps = {p["epp"] for p in per if p["epp"]}
    govs = {p["gov"] for p in per if p["gov"]}
    no_turbo = read(PSTATE / "no_turbo", int)
    return {
        "model": _model_name(),
        "cpus": cpus,
        "ncpu": len(cpus),
        "cores_physical": _physical_cores(),
        "driver": read(c0 / "scaling_driver"),
        "pstate_status": read(PSTATE / "status"),
        "governor": sorted(govs)[0] if len(govs) == 1 else ("mixed:" + ",".join(sorted(govs)) if govs else None),
        "governors_available": (read(c0 / "scaling_available_governors") or "").split(),
        "epp": sorted(epps)[0] if len(epps) == 1 else ("mixed:" + ",".join(sorted(epps)) if epps else None),
        "epp_available": (read(c0 / "energy_performance_available_preferences") or "").split(),
        "epp_uniform": len(epps) <= 1,
        "no_turbo": no_turbo,
        "turbo_on": (no_turbo == 0) if no_turbo is not None else None,
        "turbo_pct": read(PSTATE / "turbo_pct", int),
        "min_perf_pct": read(PSTATE / "min_perf_pct", int),
        "max_perf_pct": read(PSTATE / "max_perf_pct", int),
        "num_pstates": read(PSTATE / "num_pstates", int),
        "hwp_dynamic_boost": read(PSTATE / "hwp_dynamic_boost", int),
        "base_mhz": (read(c0 / "base_frequency", int) or 0) // 1000 or None,
        "min_mhz": (read(c0 / "cpuinfo_min_freq", int) or 0) // 1000 or None,
        "max_mhz": (read(c0 / "cpuinfo_max_freq", int) or 0) // 1000 or None,
        "cur_mhz": round(sum(khz) / len(khz) / 1000) if khz else None,
        "per_cpu": per,
        "loadavg": list(os.getloadavg()),
        # There is NO platform_profile and NO fan control on this machine.
        # Absent rather than faked - see fpms-armory's docstring.
        "platform_profile": None,
        "fan_control": None,
    }


def _model_name() -> str | None:
    txt, _ = read_raw("/proc/cpuinfo")
    if not txt:
        return None
    for line in txt.splitlines():
        if line.startswith("model name"):
            return line.split(":", 1)[1].strip()
    return None


def _physical_cores() -> int | None:
    txt, _ = read_raw("/proc/cpuinfo")
    if not txt:
        return None
    ids = set()
    phys = core = None
    for line in txt.splitlines():
        if line.startswith("physical id"):
            phys = line.split(":")[1].strip()
        elif line.startswith("core id"):
            core = line.split(":")[1].strip()
            ids.add((phys, core))
    return len(ids) or None


def _hwmon(name: str) -> Path | None:
    for h in sorted(Path("/sys/class/hwmon").glob("hwmon*")):
        if read(h / "name") == name:
            return h
    return None


def thermal_state() -> dict:
    ct = _hwmon("coretemp")
    pkg = cores = crit = None
    labelled = []
    if ct:
        for inp in sorted(ct.glob("temp*_input")):
            n = inp.name.split("_")[0]
            lab = read(ct / f"{n}_label") or n
            v = read(inp, int)
            c = read(ct / f"{n}_crit", int)
            if v is None:
                continue
            labelled.append({"label": lab, "c": v / 1000.0,
                             "crit_c": c / 1000.0 if c else None})
            if lab.lower().startswith("package"):
                pkg, crit = v / 1000.0, (c / 1000.0 if c else None)
        cores = [x["c"] for x in labelled if x["label"].lower().startswith("core")]
    zones = []
    for z in sorted(Path("/sys/class/thermal").glob("thermal_zone*")):
        t = read(z / "temp", int)
        if t and t > 1000:
            zones.append({"type": read(z / "type"), "c": t / 1000.0})
    if pkg is None and zones:
        pkg = max(z["c"] for z in zones)
    return {
        "package_c": pkg,
        "crit_c": crit or 100.0,
        "sensors": labelled,
        "cores_c": cores or [],
        "zones": zones,
        # Load-tested here on 2026-08-31: 50 s of 4-thread load at 15 W
        # settled at 69-71 C. Anything much above that is the 25 W state.
        "measured_15w_loaded_c": 70.0,
        "reported_ctdp_up_loaded_c": [89, 92],
    }


# --- live watts ------------------------------------------------------------
_ENERGY_PREV: dict[str, tuple[float, int]] = {}


def _energy_sample(domain: Path) -> dict:
    """Watts from the RAPL energy counter, if we are allowed to read it.

    We are NOT allowed on this machine: energy_uj is mode 0400 root:root
    (the CVE-2020-8694 side-channel mitigation), and
    kernel.perf_event_paranoid is 3, so the `power` PMU is closed too.
    Reported honestly rather than dashed out."""
    f = domain / "energy_uj"
    txt, err = read_raw(f)
    out = {"domain": read(domain / "name"), "path": str(f),
           "watts": None, "readable": txt is not None, "error": err,
           "wrap_uj": read(domain / "max_energy_range_uj", int)}
    if txt is None:
        return out
    now, uj = time.monotonic(), int(txt)
    prev = _ENERGY_PREV.get(str(f))
    _ENERGY_PREV[str(f)] = (now, uj)
    if prev:
        dt, duj = now - prev[0], uj - prev[1]
        if duj < 0 and out["wrap_uj"]:
            duj += out["wrap_uj"]
        if dt > 0.2:
            out["watts"] = round(duj / 1e6 / dt, 2)
            out["interval_s"] = round(dt, 2)
    return out


def battery_power() -> dict:
    """The only power number an unprivileged process can get here, and it is
    only meaningful while actually discharging."""
    for b in sorted(Path("/sys/class/power_supply").glob("BAT*")):
        status = read(b / "status")
        pw = read(b / "power_now", int)
        return {
            "present": True, "name": b.name, "status": status,
            "capacity_pct": read(b / "capacity", int),
            "watts": round(pw / 1e6, 2) if pw else (0.0 if pw == 0 else None),
            "meaningful": bool(pw) and status == "Discharging",
            "why": None if (pw and status == "Discharging")
                   else f"power_now is {pw} and status is {status!r}: on mains, "
                        f"so this is not system draw",
            "health_pct": _bat_health(b),
        }
    return {"present": False}


def _bat_health(b: Path):
    full = read(b / "energy_full", int) or read(b / "charge_full", int)
    des = read(b / "energy_full_design", int) or read(b / "charge_full_design", int)
    return round(100.0 * full / des, 1) if full and des else None


def power_state() -> dict:
    doms = []
    for d in sorted(Path("/sys/class/powercap").glob("intel-rapl:*")):
        if not d.is_dir() and not d.is_symlink():
            continue
        doms.append(_energy_sample(d))
    pl1 = read(RAPL / "constraint_0_power_limit_uw", int)
    pl2 = read(RAPL / "constraint_1_power_limit_uw", int)
    nominal = read(RAPL / "constraint_0_max_power_uw", int)
    return {
        "rapl_present": RAPL.exists(),
        "pl1_w": pl1 / 1e6 if pl1 else None,
        "pl1_uw": pl1,
        "pl1_window_s": round((read(RAPL / "constraint_0_time_window_us", int) or 0) / 1e6, 1) or None,
        "pl2_w": pl2 / 1e6 if pl2 else None,
        "pl2_window_ms": round((read(RAPL / "constraint_1_time_window_us", int) or 0) / 1e3, 2) or None,
        "nominal_w": nominal / 1e6 if nominal else None,
        "pl1_writable": writable(RAPL / "constraint_0_power_limit_uw"),
        "over_nominal": bool(pl1 and nominal and pl1 > nominal),
        "domains": doms,
        "energy_readable": any(d["readable"] for d in doms),
        "energy_blocked_reason":
            "energy_uj is mode 0400 root:root (CVE-2020-8694 RAPL side-channel "
            "mitigation) and kernel.perf_event_paranoid=3 closes the `power` PMU. "
            "Live package watts are ROOT-ONLY on this machine.",
        "perf_event_paranoid": read("/proc/sys/kernel/perf_event_paranoid", int),
        "battery": battery_power(),
        # The trap, spelled out for the UI.
        "selfheal_override_present": OVERRIDE.exists(),
        "selfheal_note":
            "fpms-selfheal re-clamps PL1 to constraint_0_max_power_uw every 120 s "
            "whenever the current limit is higher, UNLESS /run/fpms/power-mode-override "
            "exists. Any profile above nominal must create that file or it silently "
            "reverts. While it exists, self-heal is no longer guarding PL1.",
    }


# ==========================================================================
# memory / vm / storage
# ==========================================================================
def meminfo() -> dict:
    txt, _ = read_raw("/proc/meminfo")
    d = {}
    if txt:
        for line in txt.splitlines():
            k, _, v = line.partition(":")
            try:
                d[k] = int(v.split()[0]) * 1024
            except Exception:
                pass
    return d


VM_KEYS = ["swappiness", "dirty_ratio", "dirty_background_ratio",
           "dirty_expire_centisecs", "dirty_writeback_centisecs",
           "page-cluster", "watermark_scale_factor", "vfs_cache_pressure"]


def vm_state() -> dict:
    vm = {k: read_field(f"/proc/sys/vm/{k}", int) for k in VM_KEYS}
    m = meminfo()
    swaps = []
    txt, _ = read_raw("/proc/swaps")
    for line in (txt or "").splitlines()[1:]:
        f = line.split()
        if len(f) >= 5:
            swaps.append({"device": f[0], "type": f[1],
                          "size_bytes": int(f[2]) * 1024,
                          "used_bytes": int(f[3]) * 1024, "prio": int(f[4]),
                          "is_zram": "zram" in f[0]})
    zswap = read_field("/sys/module/zswap/parameters/enabled")
    try:
        du = shutil.disk_usage("/")
        disk = {"total": du.total, "used": du.used, "free": du.free}
    except Exception:
        disk = {}
    return {
        "sysctl": vm,
        "sysctl_writable": writable("/proc/sys/vm/swappiness"),
        "mem_total": m.get("MemTotal"),
        "mem_available": m.get("MemAvailable"),
        "mem_used": (m.get("MemTotal", 0) - m.get("MemAvailable", 0)) or None,
        "swaps": swaps,
        "zswap_enabled": zswap,
        "disk_root": disk,
        "root_note": "root is a USB3 stick: 2527 random 4K IOPS, 407 MB/s sequential",
    }


# ==========================================================================
# screen / idle  (the one part of a profile a plain user really can change)
# ==========================================================================
_XSET_RE_SS = re.compile(r"timeout:\s+(\d+)\s+cycle:\s+(\d+)")
_XSET_RE_DPMS = re.compile(r"Standby:\s+(\d+)\s+Suspend:\s+(\d+)\s+Off:\s+(\d+)")


def screen_state() -> dict:
    q = run(["xset", "q"])
    out = {"x11": q["rc"] == 0, "display": _env().get("DISPLAY"),
           "screensaver_timeout_s": None, "dpms_enabled": None,
           "dpms_standby_s": None, "dpms_suspend_s": None, "dpms_off_s": None,
           "error": None if q["rc"] == 0 else (q["err"] or "xset unavailable")}
    if q["rc"] == 0:
        m = _XSET_RE_SS.search(q["out"])
        if m:
            out["screensaver_timeout_s"] = int(m.group(1))
        m = _XSET_RE_DPMS.search(q["out"])
        if m:
            out["dpms_standby_s"] = int(m.group(1))
            out["dpms_suspend_s"] = int(m.group(2))
            out["dpms_off_s"] = int(m.group(3))
        if "DPMS (Display Power Management" in q["out"]:
            out["dpms_enabled"] = "DPMS is Enabled" in q["out"]
        else:
            out["error"] = "xset q returned no DPMS section - not parsed rather " \
                           "than reported as disabled"
        if out["screensaver_timeout_s"] is None and out["error"] is None:
            out["error"] = "xset q returned no Screen Saver section"
    mx = read(BACKLIGHT / "max_brightness", int)
    cur = read(BACKLIGHT / "brightness", int)
    out["backlight"] = {
        "present": BACKLIGHT.exists(), "raw": cur, "max": mx,
        "pct": round(100.0 * cur / mx) if (cur is not None and mx) else None,
        "writable": writable(BACKLIGHT / "brightness"),
        "path": str(BACKLIGHT / "brightness"),
    }
    return out


# ==========================================================================
# PROFILES
# ==========================================================================
# A "setting" is declarative so the UI can render want-vs-actual generically
# and so nothing is applied that was not first described.
def _S(key, label, kind, want, path=None, cast=str, root=True, note=None,
       locked=False, fmt=None):
    return {"key": key, "label": label, "kind": kind, "want": want,
            "path": str(path) if path else None, "needs_root": root,
            "note": note, "locked": locked, "_cast": cast, "_fmt": fmt}


def _epp_setting(want):
    return _S("epp", "Energy-performance preference", "sysfs_all_cpus", want,
              CPUDIR / "cpu*/cpufreq/energy_performance_preference")


def _profile(name, **kw):
    return dict(name=name, **kw)


PROFILES = {
    "speed": _profile(
        "speed",
        label="Speed",
        tagline="Turbo unlocked, PL1 raised. This is the one that costs heat.",
        risk="high",
        risk_text=(
            "This is a 15 W part whose firmware already ships it at 25 W (cTDP-up) "
            "and that pins the package on its throttle point when it does. "
            "Speed raises PL1 to 20 W - deliberately BELOW the firmware's 25 W - and "
            "turns turbo on. Expect the package to run in the high 80s C under sustained "
            "all-core load, against a 100 C crit. It also requires "
            "/run/fpms/power-mode-override, and while that file exists fpms-selfheal is "
            "NOT re-clamping PL1 after resume-from-suspend."
        ),
        confirm_required=True,
        pl1_w=20,
        pl1_w_max_allowed=25,
        settings=[
            _S("pl1", "Sustained package power (PL1)", "sysfs", 20_000_000,
               RAPL / "constraint_0_power_limit_uw", int,
               note="20 W, not the firmware's 25 W. Above the 15 W nominal, so it "
                    "needs the self-heal override to stick.", fmt="uw"),
            _S("pl1_window", "PL1 time window", "sysfs", 28_000_000,
               RAPL / "constraint_0_time_window_us", int, fmt="us"),
            _S("override", "fpms-selfheal override", "file_present", "1",
               OVERRIDE, note="REQUIRED whenever PL1 > nominal, or self-heal reverts "
                              "this profile within 120 s."),
            _S("no_turbo", "Turbo", "sysfs", 0, PSTATE / "no_turbo", int,
               note="0 = turbo enabled. This, not PL1, is what is capping the chip "
                    "at 2700 MHz today.", fmt="turbo"),
            _S("governor", "cpufreq governor", "sysfs_all_cpus", "performance",
               CPUDIR / "cpu*/cpufreq/scaling_governor"),
            _epp_setting("performance"),
            _S("min_perf_pct", "intel_pstate minimum", "sysfs", 20,
               PSTATE / "min_perf_pct", int,
               note="Keeps the floor off 400 MHz so short bursts do not start cold."),
            _S("swappiness", "vm.swappiness", "sysctl", 180,
               "/proc/sys/vm/swappiness", int, locked=True,
               note="LOCKED at 180 on purpose and identical in all three profiles. "
                    "The only swap device is zram (zstd, priority 100). Reclaiming "
                    "into compressed RAM always beats re-reading page cache from a "
                    "202-IOPS USB stick, at every power level. Varying this per "
                    "profile would be theatre."),
            _S("dirty_ratio", "vm.dirty_ratio", "sysctl", 20,
               "/proc/sys/vm/dirty_ratio", int),
            _S("dirty_background_ratio", "vm.dirty_background_ratio", "sysctl", 5,
               "/proc/sys/vm/dirty_background_ratio", int),
            _S("dirty_expire_centisecs", "vm.dirty_expire_centisecs", "sysctl", 1500,
               "/proc/sys/vm/dirty_expire_centisecs", int),
            _S("dpms_off", "Screen off after", "xset_dpms", 1800, root=False,
               note="Long, because Speed is for a bench session you are watching."),
            _S("screensaver", "Blank after", "xset_s", 1800, root=False),
            _S("backlight", "Backlight", "backlight_pct", 100,
               BACKLIGHT / "brightness"),
        ],
        evidence=[
            "MEASURED 2026-08-31 at 15 W with turbo OFF: 4 threads busy 50 s held a "
            "flat 2700 MHz and 69-71 C. Nothing throttled - so today's ceiling is "
            "no_turbo=1, not the power cap and not the cooler.",
            "Fixed-work baseline at that state: 1.09 M sha256/s 1T, 2.19 M sha256/s 4T. "
            "4T/1T = 2.0x on 2 physical cores, i.e. SMT contributes ~nothing here.",
            "i7-7500U turbo bins: 3.5 GHz 1-core, 3.1 GHz 2-core. Against a 2.7 GHz base "
            "that is +30% single-thread peak and +15% all-core PEAK - not sustained.",
            "Sustained all-core is set by the power budget, not the bin. Going 15 W -> 20 W "
            "is +33% power for, at best, the ~15% clock the 2-core bin allows - and only "
            "until the package reaches the high 80s C.",
        ],
    ),
    "balanced": _profile(
        "balanced",
        label="Balanced / Power",
        tagline="Nominal 15 W with turbo available. The correct default here.",
        risk="none",
        risk_text=(
            "PL1 stays at the part's nominal 15 W, which is what fpms-powercap already "
            "enforces, so fpms-selfheal is left armed and no override file is needed. "
            "Measured headroom at this cap: 70 C loaded against a 100 C crit."
        ),
        confirm_required=False,
        pl1_w=15,
        settings=[
            _S("pl1", "Sustained package power (PL1)", "sysfs", 15_000_000,
               RAPL / "constraint_0_power_limit_uw", int,
               note="The nominal TDP. Equal to constraint_0_max_power_uw, so self-heal "
                    "leaves it alone.", fmt="uw"),
            _S("pl1_window", "PL1 time window", "sysfs", 28_000_000,
               RAPL / "constraint_0_time_window_us", int, fmt="us"),
            _S("override", "fpms-selfheal override", "file_absent", "0", OVERRIDE,
               note="Must be ABSENT here: at nominal PL1 there is nothing to protect "
                    "from self-heal, and leaving it behind disarms the guard."),
            _S("no_turbo", "Turbo", "sysfs", 0, PSTATE / "no_turbo", int,
               note="Turbo on, but bounded by a 15 W budget - bursts are short and "
                    "the sustained clock lands near base.", fmt="turbo"),
            _S("governor", "cpufreq governor", "sysfs_all_cpus", "powersave",
               CPUDIR / "cpu*/cpufreq/scaling_governor",
               note="With intel_pstate in active+HWP mode 'powersave' is the "
                    "full-range governor; EPP does the actual biasing. Only "
                    "'performance' and 'powersave' exist on this driver."),
            _epp_setting("balance_performance"),
            _S("min_perf_pct", "intel_pstate minimum", "sysfs", 11,
               PSTATE / "min_perf_pct", int),
            _S("swappiness", "vm.swappiness", "sysctl", 180,
               "/proc/sys/vm/swappiness", int, locked=True,
               note="LOCKED - see Speed. Same value in every profile, on purpose."),
            _S("dirty_ratio", "vm.dirty_ratio", "sysctl", 20,
               "/proc/sys/vm/dirty_ratio", int),
            _S("dirty_background_ratio", "vm.dirty_background_ratio", "sysctl", 5,
               "/proc/sys/vm/dirty_background_ratio", int),
            _S("dirty_expire_centisecs", "vm.dirty_expire_centisecs", "sysctl", 1500,
               "/proc/sys/vm/dirty_expire_centisecs", int),
            _S("dpms_off", "Screen off after", "xset_dpms", 900, root=False),
            _S("screensaver", "Blank after", "xset_s", 600, root=False),
            _S("backlight", "Backlight", "backlight_pct", 71,
               BACKLIGHT / "brightness"),
        ],
        evidence=[
            "This is the state the machine is in right now and the state everything "
            "above was measured in.",
            "PL1 15 W == constraint_0_max_power_uw 15 W, so fpms-selfheal's "
            "'CUR > MAXP' test is false and it does not interfere.",
        ],
    ),
    "battery": _profile(
        "battery",
        label="Battery",
        tagline="10 W, turbo off, lazy writeback. For a long day at a venue.",
        risk="none",
        risk_text=(
            "Nothing here can overheat the machine. The cost is responsiveness: with "
            "turbo off and min_perf_pct at the floor, interactive latency gets visibly "
            "worse, and dirty_expire at 60 s means up to a minute of writes are in RAM "
            "only - fine on battery, bad if the stick is yanked."
        ),
        confirm_required=False,
        pl1_w=10,
        settings=[
            _S("pl1", "Sustained package power (PL1)", "sysfs", 10_000_000,
               RAPL / "constraint_0_power_limit_uw", int,
               note="Below nominal, so self-heal leaves it alone and no override "
                    "file is needed.", fmt="uw"),
            _S("pl1_window", "PL1 time window", "sysfs", 28_000_000,
               RAPL / "constraint_0_time_window_us", int, fmt="us"),
            _S("override", "fpms-selfheal override", "file_absent", "0", OVERRIDE),
            _S("no_turbo", "Turbo", "sysfs", 1, PSTATE / "no_turbo", int,
               note="1 = turbo disabled. Caps at the 2700 MHz base.", fmt="turbo"),
            _S("governor", "cpufreq governor", "sysfs_all_cpus", "powersave",
               CPUDIR / "cpu*/cpufreq/scaling_governor"),
            _epp_setting("power"),
            _S("min_perf_pct", "intel_pstate minimum", "sysfs", 11,
               PSTATE / "min_perf_pct", int),
            _S("swappiness", "vm.swappiness", "sysctl", 180,
               "/proc/sys/vm/swappiness", int, locked=True,
               note="LOCKED - see Speed. zram is cheaper than the stick at any "
                    "power level."),
            _S("dirty_ratio", "vm.dirty_ratio", "sysctl", 10,
               "/proc/sys/vm/dirty_ratio", int,
               note="Lower ceiling: a 2 GB writeback burst to a 407 MB/s stick is a "
                    "5 s stall that reads as a hang."),
            _S("dirty_background_ratio", "vm.dirty_background_ratio", "sysctl", 3,
               "/proc/sys/vm/dirty_background_ratio", int),
            _S("dirty_expire_centisecs", "vm.dirty_expire_centisecs", "sysctl", 6000,
               "/proc/sys/vm/dirty_expire_centisecs", int,
               note="60 s. Batches writes so the stick's controller can idle."),
            _S("dpms_off", "Screen off after", "xset_dpms", 300, root=False),
            _S("screensaver", "Blank after", "xset_s", 180, root=False),
            _S("backlight", "Backlight", "backlight_pct", 40,
               BACKLIGHT / "brightness"),
        ],
        evidence=[
            "The panel is the single biggest non-CPU draw on this chassis; the "
            "backlight step is worth more battery than the PL1 step.",
            "Battery health on this pack is degraded: energy_full 30.1 Wh against a "
            "48.3 Wh design (62%). See state()['power']['battery'].",
        ],
    ),
}


# --- reading a setting's ACTUAL value -------------------------------------
def _actual(s: dict, scr: dict) -> dict:
    kind, path = s["kind"], s["path"]
    out = {"actual": None, "error": None, "writable": None}
    if kind == "sysfs":
        out["actual"] = read(path, s["_cast"])
        out["error"] = read_raw(path)[1]
        out["writable"] = writable(path)
    elif kind == "sysctl":
        out["actual"] = read(path, s["_cast"])
        out["error"] = read_raw(path)[1]
        out["writable"] = writable(path)
    elif kind == "sysfs_all_cpus":
        vals, w = set(), True
        for i in cpu_list():
            p = Path(str(path).replace("cpu*", f"cpu{i}"))
            v = read(p, s["_cast"])
            if v is not None:
                vals.add(v)
            w = w and writable(p)
        out["actual"] = (list(vals)[0] if len(vals) == 1
                         else ("mixed:" + ",".join(map(str, sorted(vals)))
                               if vals else None))
        out["writable"] = w
        out["uniform"] = len(vals) <= 1
    elif kind in ("file_present", "file_absent"):
        out["actual"] = "1" if Path(path).exists() else "0"
        out["writable"] = writable(Path(path).parent)
    elif kind == "xset_dpms":
        out["actual"] = scr.get("dpms_off_s")
        out["writable"] = bool(scr.get("x11"))
    elif kind == "xset_s":
        out["actual"] = scr.get("screensaver_timeout_s")
        out["writable"] = bool(scr.get("x11"))
    elif kind == "backlight_pct":
        out["actual"] = scr.get("backlight", {}).get("pct")
        out["writable"] = scr.get("backlight", {}).get("writable")
    return out


def _matches(s_or_want, actual, kind=None) -> bool:
    """Tolerant only where the hardware genuinely quantises. Everything else is
    an exact string compare - 'close enough' is how a failed write gets
    reported as a success."""
    if isinstance(s_or_want, dict):
        want, kind, fmt = s_or_want["want"], s_or_want["kind"], s_or_want.get("_fmt") or s_or_want.get("fmt")
    else:
        want, fmt = s_or_want, None
    if actual is None:
        return False
    if kind in ("xset_dpms", "xset_s", "backlight_pct"):
        try:  # timers / percentages: close enough is fine
            return abs(int(actual) - int(want)) <= max(2, int(want) * 0.06)
        except Exception:
            return False
    if fmt == "us":
        # RAPL time windows are hardware-quantised (y * 2^x): asking for
        # 28000000 us gets you 27983872 us and that IS the write taking.
        try:
            return abs(int(actual) - int(want)) <= max(1, int(want) * 0.02)
        except Exception:
            return False
    return str(actual) == str(want)


def profiles_state() -> dict:
    scr = screen_state()
    out = {}
    for name, prof in PROFILES.items():
        rows, mism, unver = [], [], []
        for s in prof["settings"]:
            a = _actual(s, scr)
            ok = _matches(s, a["actual"])
            row = {k: v for k, v in s.items() if not k.startswith("_")}
            row.update(a)
            row["ok"] = ok
            row["applicable_as_user"] = bool(a["writable"]) or not s["needs_root"]
            rows.append(row)
            if not ok:
                mism.append(s["key"])
            if s["needs_root"] and not a["writable"]:
                unver.append(s["key"])
        out[name] = {
            **{k: v for k, v in prof.items() if k != "settings"},
            "settings": rows,
            "mismatches": mism,
            "match_count": len(rows) - len(mism),
            "total": len(rows),
            "active": not mism,
            "needs_root_keys": unver,
        }
    # If nothing matches fully, name the closest so the UI never says "unknown".
    best = max(out.values(), key=lambda p: p["match_count"])
    active = next((p["name"] for p in out.values() if p["active"]), None)
    return {"profiles": out, "active": active, "closest": best["name"],
            "closest_score": f"{best['match_count']}/{best['total']}"}


# ==========================================================================
# RESOURCE GOVERNOR - systemd + cgroup v2
# ==========================================================================
def cgroup_support() -> dict:
    ctrl, err = read_raw(CGROOT / "cgroup.controllers")
    mounted = ctrl is not None
    root_ctrl = ctrl.split() if ctrl else []
    root_sub = (read(CGROOT / "cgroup.subtree_control") or "").split()
    chain = []
    for p in [CGROOT,
              CGROOT / "user.slice",
              CGROOT / f"user.slice/user-{UID}.slice",
              CGROOT / f"user.slice/user-{UID}.slice/user@{UID}.service",
              CGROOT / f"user.slice/user-{UID}.slice/user@{UID}.service/app.slice",
              CGROOT / "system.slice"]:
        if p.exists():
            chain.append({"path": str(p),
                          "controllers": (read(p / "cgroup.controllers") or "").split(),
                          "subtree_control": (read(p / "cgroup.subtree_control") or "").split()})
    user_ctrl = (read(CGROOT / f"user.slice/user-{UID}.slice/cgroup.controllers") or "").split()
    notes = []
    if mounted and "io" in root_ctrl and "io" not in root_sub:
        notes.append(
            "The `io` controller EXISTS at the cgroup root but is NOT in the root's "
            "cgroup.subtree_control, so no io.weight / io.max file is created anywhere "
            "below it - not for user units and not for system units. "
            "IOWeight is therefore UNAVAILABLE on this machine. "
            "MEASURED: `systemctl --user set-property --runtime <unit> IOWeight=20` "
            "returns 0 and `systemctl show` then reports IOWeight=20 forever, while "
            "the kernel has no io.weight file at all. systemd's own output is a lie "
            "here; this panel verifies against /sys/fs/cgroup instead. "
            "Enabling it needs root: `echo +io > /sys/fs/cgroup/cgroup.subtree_control`.")
    for c in ("memory", "cpu"):
        if c not in user_ctrl:
            notes.append(f"`{c}` is not delegated to user-{UID}.slice - "
                         f"per-app {c} limits need root.")
    return {
        "v2_mounted": mounted, "error": err,
        "unified": _is_unified(),
        "root_controllers": root_ctrl,
        "root_subtree_control": root_sub,
        "user_slice_controllers": user_ctrl,
        "available_to_me": {
            "MemoryMax": "memory" in user_ctrl,
            "MemoryHigh": "memory" in user_ctrl,
            "CPUQuota": "cpu" in user_ctrl,
            "CPUWeight": "cpu" in user_ctrl,
            "IOWeight": False if "io" not in root_sub else ("io" in user_ctrl),
        },
        "chain": chain,
        "notes": notes,
        "self_cgroup": _self_cgroup(),
    }


def _is_unified() -> bool:
    txt, _ = read_raw("/proc/mounts")
    for line in (txt or "").splitlines():
        f = line.split()
        if len(f) > 2 and f[1] == "/sys/fs/cgroup" and f[2] == "cgroup2":
            return True
    return False


def _self_cgroup() -> str | None:
    txt, _ = read_raw("/proc/self/cgroup")
    for line in (txt or "").splitlines():
        if line.startswith("0::"):
            return line[3:]
    return None


def _cg_path(rel: str | None) -> Path | None:
    return (CGROOT / rel.lstrip("/")) if rel else None


def _parse_cpu_max(txt):
    if not txt:
        return None
    f = txt.split()
    if len(f) != 2 or f[0] == "max":
        return {"quota_pct": None, "period_us": int(f[1]) if len(f) > 1 else None,
                "unlimited": True}
    return {"quota_pct": round(int(f[0]) / int(f[1]) * 100, 1),
            "period_us": int(f[1]), "unlimited": False}


def _cg_values(cg: Path) -> dict:
    def n(name, cast=int):
        txt, err = read_raw(cg / name)
        if txt is None:
            return {"value": None, "raw": None, "error": err}
        if txt == "max":
            return {"value": None, "raw": "max", "error": None, "unlimited": True}
        try:
            return {"value": cast(txt), "raw": txt, "error": None}
        except Exception:
            return {"value": None, "raw": txt, "error": "unparsable"}
    cpu_max_raw = read(cg / "cpu.max")
    return {
        "controllers": (read(cg / "cgroup.controllers") or "").split(),
        "memory_current": n("memory.current"),
        "memory_peak": n("memory.peak"),
        "memory_high": n("memory.high"),
        "memory_max": n("memory.max"),
        "cpu_max_raw": cpu_max_raw,
        "cpu_max": _parse_cpu_max(cpu_max_raw),
        "cpu_weight": n("cpu.weight"),
        "io_weight": n("io.weight"),
        "pids_current": n("pids.current"),
        "cpu_stat_usage_usec": _cpu_usage(cg),
    }


def _cpu_usage(cg: Path):
    txt, _ = read_raw(cg / "cpu.stat")
    for line in (txt or "").splitlines():
        if line.startswith("usage_usec"):
            try:
                return int(line.split()[1])
            except Exception:
                return None
    return None


def _list_units(manager: str, patterns: list[str]) -> list[str]:
    flag = "--user" if manager == "user" else "--system"
    r = run(["systemctl", flag, "list-units", "--type=service,scope,slice",
             "--all", "--no-legend", "--plain", "--no-pager"] + patterns)
    names = []
    for line in r["out"].splitlines():
        f = line.split()
        if f and (f[0].endswith(".service") or f[0].endswith(".scope")
                  or f[0].endswith(".slice")):
            names.append(f[0])
    return names


def _unit_cgroup(manager: str, unit: str) -> str | None:
    flag = "--user" if manager == "user" else "--system"
    r = run(["systemctl", flag, "show", unit, "-p", "ControlGroup", "--value"])
    return r["out"] or None


# The three targets asked for, resolved dynamically because scope names carry
# the launching PID (app-com.google.Chrome-2302.scope).
TARGET_SPECS = [
    {"id": "chrome", "label": "Chrome",
     "why": "Biggest single consumer on this box: 46 processes and ~410 MB "
            "resident when idle, and it will happily eat both cores.",
     "manager": "user", "patterns": ["app-com.google.Chrome*.scope",
                                     "app-google-chrome*.scope",
                                     "app-chromium*.scope"],
     "safe_defaults": {"memory_high_mb": 2048, "cpu_quota_pct": 120},
     "allow_hard_max": True},
    {"id": "ros", "label": "ROS 2 container (podman, rootless)",
     "why": "Humble runs rootless under this user, so its scope is in the same "
            "user slice and can be governed the same way. Do not starve it "
            "while the robot is live.",
     "manager": "user", "patterns": ["libpod-*.scope", "podman-*.scope",
                                     "libpod-payload-*.scope",
                                     "user-libpod*.slice"],
     "safe_defaults": {"memory_high_mb": 3072, "cpu_quota_pct": 300},
     "allow_hard_max": False,
     "note": "Never put a hard MemoryMax on the ROS container: an OOM kill "
             "mid-mission looks exactly like a robot fault."},
    {"id": "desktop", "label": "Desktop session (XFCE)",
     "why": "session.slice holds the WM, panel, pipewire and notifier. "
            "Throttling it makes the whole UI feel broken.",
     "manager": "user", "patterns": ["session.slice"],
     "safe_defaults": {"memory_high_mb": 1536, "cpu_quota_pct": 200},
     "allow_hard_max": False,
     "note": "MemoryHigh only. A MemoryMax here can OOM-kill your own session."},
    {"id": "apps", "label": "All user apps (app.slice)",
     "why": "The blunt instrument: caps everything you launched, at once.",
     "manager": "user", "patterns": ["app.slice"],
     "safe_defaults": {"memory_high_mb": 4096, "cpu_quota_pct": 300},
     "allow_hard_max": False},
]


def governor_targets() -> list[dict]:
    self_cg = _self_cgroup() or ""
    out = []
    for spec in TARGET_SPECS:
        units = _list_units(spec["manager"], spec["patterns"])
        entry = {k: v for k, v in spec.items() if not k.startswith("_")}
        entry["units"] = []
        for u in units:
            rel = _unit_cgroup(spec["manager"], u)
            cg = _cg_path(rel)
            if not cg or not cg.exists():
                continue
            vals = _cg_values(cg)
            is_anc = bool(rel and self_cg.startswith(rel.rstrip("/") + "/"))
            entry["units"].append({
                "unit": u, "manager": spec["manager"],
                "cgroup": rel, "cgroup_path": str(cg),
                "is_ancestor_of_panel": is_anc,
                "kernel": vals,
                "systemd": _systemd_props(spec["manager"], u),
            })
        entry["present"] = bool(entry["units"])
        out.append(entry)
    return out


def _systemd_props(manager, unit) -> dict:
    flag = "--user" if manager == "user" else "--system"
    props = ["MemoryMax", "MemoryHigh", "MemoryCurrent", "CPUQuotaPerSecUSec",
             "CPUWeight", "IOWeight", "Delegate", "ManagedOOMSwap"]
    r = run(["systemctl", flag, "show", unit] + sum([["-p", p] for p in props], []))
    d = {}
    for line in r["out"].splitlines():
        k, _, v = line.partition("=")
        d[k] = v
    return d


# ==========================================================================
# state()
# ==========================================================================
def _needs_root_inventory(cpu, pwr, vm, scr, cg) -> list[dict]:
    items = []
    if not pwr["pl1_writable"]:
        items.append({"what": "PL1 / RAPL power limits",
                      "path": str(RAPL / "constraint_0_power_limit_uw"),
                      "why": "0644 root:root"})
    if not writable(PSTATE / "no_turbo"):
        items.append({"what": "Turbo (intel_pstate/no_turbo)",
                      "path": str(PSTATE / "no_turbo"), "why": "0644 root:root"})
    if not writable(CPUDIR / "cpu0/cpufreq/energy_performance_preference"):
        items.append({"what": "Governor + EPP (all CPUs)",
                      "path": str(CPUDIR / "cpu*/cpufreq/*"), "why": "0644 root:root"})
    if not vm["sysctl_writable"]:
        items.append({"what": "vm.* sysctls (dirty ratios)",
                      "path": "/proc/sys/vm/*", "why": "0644 root:root"})
    if not scr["backlight"]["writable"]:
        items.append({"what": "Backlight", "path": scr["backlight"]["path"],
                      "why": "0644 root:root"})
    if not writable(OVERRIDE.parent):
        items.append({"what": "fpms-selfheal power-mode override",
                      "path": str(OVERRIDE), "why": "/run/fpms is root-owned"})
    if not pwr["energy_readable"]:
        items.append({"what": "Live package watts (RAPL energy_uj)",
                      "path": str(RAPL / "energy_uj"),
                      "why": "0400 root:root - CVE-2020-8694 mitigation; "
                             "perf_event_paranoid=3 closes the PMU route too"})
    if not cg["available_to_me"]["IOWeight"]:
        items.append({"what": "IOWeight / io.max on any unit",
                      "path": "/sys/fs/cgroup/cgroup.subtree_control",
                      "why": "the io controller is not enabled in the root "
                             "subtree_control, so no io.* file exists below it"})
    return items


def state() -> dict:
    cpu = cpu_state()
    pwr = power_state()
    th = thermal_state()
    vm = vm_state()
    scr = screen_state()
    cg = cgroup_support()
    prof = profiles_state()
    return {
        "panel": "power",
        "title": "Performance Profiles + Resource Governor",
        "generated": time.time(),
        "host": os.uname().nodename,
        "cpu": cpu,
        "power": pwr,
        "thermal": th,
        "memory": vm,
        "screen": scr,
        "cgroup": cg,
        "governor_targets": governor_targets(),
        **prof,
        "privilege": {
            "euid": EUID, "uid": UID, "is_root": EUID == 0,
            "sudo_used": False,
            "policy": "This backend never calls sudo. Root work is declared as an "
                      "exact command list and emitted as a script for the operator "
                      "to run deliberately.",
            "needs_root": _needs_root_inventory(cpu, pwr, vm, scr, cg),
            "helper_script": str(HELPER_DIR / "apply-profile.sh"),
        },
        "interop": {
            "armory_modes": {"quiet": 10, "balanced": 15, "turbo": 25},
            "armory_equivalent": _armory_equivalent(pwr),
            "warning":
                "fpms-armory `mode turbo` writes PL1=25 W but does NOT create "
                "/run/fpms/power-mode-override, so fpms-selfheal re-clamps it to 15 W "
                "within 120 s and turbo mode silently does not stick. Armory's own "
                "docstring says the override is required; set_mode() does not do it. "
                "This panel writes the override as part of Speed, and reads the same "
                "sysfs files armory does, so the two agree rather than fight.",
        },
        "not_present": {
            "platform_profile": "no ACPI platform_profile on this machine",
            "fan_control": "no PWM/fan interface exists - not faked",
            "cpufreq_governors_beyond_two": "intel_pstate active mode exposes only "
                                            "performance and powersave",
        },
    }


def _armory_equivalent(pwr):
    w = pwr.get("pl1_w")
    if not w:
        return None
    best = min({"quiet": 10, "balanced": 15, "turbo": 25}.items(),
               key=lambda kv: abs(kv[1] - w))
    return best[0] if abs(best[1] - w) < 2 else f"custom {w:g} W"


# ==========================================================================
# ACTIONS
# ==========================================================================
def _root_cmds_for(prof: dict) -> list[str]:
    """The exact commands. Declared, never executed here.

    Every write is followed by a read-back that calls fail(), so the script's
    EXIT CODE means something. fpms-powercap's own comment is the reason: a
    previous version wrote, discarded the error, and logged success, and then
    everybody debugging the thermals looked somewhere else."""
    cmds = []

    def chk(path, want, key, tol=None):
        if tol:
            cmds.append(
                f'v=$(cat {path}) && awk -v a="$v" -v b={want} '
                f'\'BEGIN{{exit !(a > b*{1-tol:.4f} && a < b*{1+tol:.4f})}}\' '
                f'|| fail "{key}: wanted ~{want} (+/-{int(tol*100)}%), got $v"')
        else:
            cmds.append(f'[ "$(cat {path})" = "{want}" ] || '
                        f'fail "{key}: wanted {want}, got $(cat {path})"')

    for s in prof["settings"]:
        if not s["needs_root"]:
            continue
        k, want, path, fmt = s["key"], s["want"], s["path"], s.get("_fmt")
        if s["kind"] == "sysfs":
            cmds.append(f"# {s['label']}")
            cmds.append(f'printf "%s" {want} > {path} 2>/dev/null || '
                        f'fail "{k}: write rejected"')
            # RAPL time windows are hardware-quantised, so an exact compare
            # would report a successful write as a failure forever.
            chk(path, want, k, tol=0.02 if fmt == "us" else None)
        elif s["kind"] == "sysctl":
            name = Path(path).name.replace("-", ".")
            cmds.append(f'sysctl -qw vm.{name}={want} || fail "vm.{name}"')
            chk(path, want, f"vm.{name}")
        elif s["kind"] == "sysfs_all_cpus":
            g = str(path)
            cmds.append(f"# {s['label']} (every CPU)")
            cmds.append(f'for f in {g}; do printf "%s" {want} > "$f" 2>/dev/null || '
                        f'fail "{k}: $f rejected"; done')
            cmds.append(f'for f in {g}; do [ "$(cat "$f")" = "{want}" ] || '
                        f'fail "{k}: $f is $(cat "$f")"; done')
        elif s["kind"] == "file_present":
            cmds.append("# fpms-selfheal override FIRST: without it self-heal "
                        "re-clamps PL1 within 120 s")
            cmds.append(f'mkdir -p {Path(path).parent} && '
                        f"printf '%s\\n' '{prof['name']}' > {path} || "
                        f'fail "could not create {path}"')
            cmds.append(f'[ -f {path} ] || fail "{path} still absent"')
        elif s["kind"] == "file_absent":
            cmds.append(f"rm -f {path}   # re-arm fpms-selfheal's PL1 guard")
            cmds.append(f'if [ -e {path} ]; then fail "{path} still present"; fi')
        elif s["kind"] == "backlight_pct":
            mxp = BACKLIGHT / "max_brightness"
            cmds.append(f'mx=$(cat {mxp}) && [ -n "$mx" ] && '
                        f'printf "%s" $(( mx * {want} / 100 )) > {path} || '
                        f'fail "backlight"')
    # Order matters: create the override BEFORE raising PL1 above nominal.
    cmds.sort(key=lambda c: (0 if ("power-mode-override" in c and "printf" in c)
                             or c.startswith("# fpms-selfheal override FIRST")
                             else 1))
    return cmds


def act_apply_profile(params: dict) -> dict:
    """Apply everything this uid genuinely can, verify each write, and DECLARE
    the rest. Never escalates."""
    name = (params or {}).get("profile") or (params or {}).get("name")
    if name not in PROFILES:
        return {"ok": False, "error": f"unknown profile {name!r}; "
                                      f"choose one of {list(PROFILES)}"}
    prof = PROFILES[name]
    confirm = bool((params or {}).get("confirm_thermal"))
    if prof["confirm_required"] and not confirm:
        return {"ok": False, "blocked": "confirm_required",
                "risk": prof["risk"], "risk_text": prof["risk_text"],
                "evidence": prof["evidence"],
                "error": "Speed raises PL1 above the part's nominal TDP on a laptop "
                         "with no fan control. Re-send with confirm_thermal=true."}

    applied, declared = [], []
    scr = screen_state()
    for s in prof["settings"]:
        kind, want, path = s["kind"], s["want"], s["path"]
        if s["locked"]:
            a = _actual(s, scr)
            applied.append({"key": s["key"], "label": s["label"], "locked": True,
                            "requested": want, "readback": a["actual"],
                            "ok": _matches(s, a["actual"]),
                            "error": None,
                            "note": s["note"]})
            continue
        if kind == "xset_dpms":
            r = run(["xset", "dpms", str(max(0, int(want) - 600)),
                     "0", str(want)])
            back = screen_state()
            applied.append({"key": s["key"], "label": s["label"],
                            "requested": want, "readback": back.get("dpms_off_s"),
                            "ok": _matches(s, back.get("dpms_off_s")),
                            "error": r["err"] or None})
        elif kind == "xset_s":
            r = run(["xset", "s", str(want), str(want)])
            back = screen_state()
            applied.append({"key": s["key"], "label": s["label"],
                            "requested": want,
                            "readback": back.get("screensaver_timeout_s"),
                            "ok": _matches(s, back.get("screensaver_timeout_s")),
                            "error": r["err"] or None})
        elif kind == "sysfs_all_cpus":
            results = []
            for i in cpu_list():
                p = Path(str(path).replace("cpu*", f"cpu{i}"))
                results.append(verified_write(p, want))
            ok = all(r["ok"] for r in results)
            (applied if any(r["attempted"] for r in results) else declared).append({
                "key": s["key"], "label": s["label"], "requested": want,
                "ok": ok, "per_cpu": results,
                "error": None if ok else "; ".join(
                    sorted({r["error"] for r in results if r["error"]})),
            })
        elif kind in ("sysfs", "sysctl"):
            r = verified_write(path, want)
            (applied if r["attempted"] else declared).append(
                {"key": s["key"], "label": s["label"], **r})
        elif kind in ("file_present", "file_absent", "backlight_pct"):
            declared.append({"key": s["key"], "label": s["label"],
                             "requested": want, "ok": False,
                             "error": "needs root", "path": path})
        else:
            declared.append({"key": s["key"], "label": s["label"],
                             "requested": want, "ok": False,
                             "error": "unhandled kind"})

    cmds = _root_cmds_for(prof)
    script = _emit_script(name, prof, cmds)
    ok_n = sum(1 for a in applied if a.get("ok"))
    return {
        "ok": True,
        "profile": name,
        "applied": applied,
        "applied_ok": ok_n,
        "applied_total": len(applied),
        "declared_needs_root": declared,
        "root_commands": cmds,
        "root_script": script,
        "verified": "Every value above was written and then READ BACK. "
                    "Anything with ok=false did not take, whatever the write returned.",
        "next": f"Run: sudo {script}   then re-read state() - the panel re-verifies "
                f"from /sys, it does not trust the script's exit code.",
        "risk": prof["risk"], "risk_text": prof["risk_text"],
        "evidence": prof["evidence"],
        "state": state(),
    }


def _emit_script(name, prof, cmds) -> str:
    HELPER_DIR.mkdir(parents=True, exist_ok=True)
    p = HELPER_DIR / f"apply-{name}.sh"
    body = ["#!/bin/bash",
            f"# FPMS Cortex - privileged half of the '{prof['label']}' profile.",
            "# GENERATED by backend/panel_power.py. Read it before you run it.",
            f"# risk: {prof['risk']}",
            "#",
            *[f"# {ln}" for ln in _wrap(prof["risk_text"], 74)],
            "set -u",
            'if [ "$(id -u)" != 0 ]; then echo "run me with sudo" >&2; exit 1; fi',
            "rc=0",
            "fail() { echo \"FAILED: $*\" >&2; rc=1; }",
            ""]
    body += cmds
    body += ["",
             "# After changing anything on this machine, the gate is fpms-selftest.",
             "fpms-selftest || rc=$?",
             "exit $rc"]
    p.write_text("\n".join(body) + "\n")
    p.chmod(0o755)
    return str(p)


def _wrap(text, w):
    out, line = [], ""
    for word in text.split():
        if len(line) + len(word) + 1 > w:
            out.append(line)
            line = word
        else:
            line = (line + " " + word).strip()
    if line:
        out.append(line)
    return out


# --- resource governor actions --------------------------------------------
MIN_MEM_BYTES = 64 * 1024 * 1024
MIN_QUOTA_PCT = 5


def _find_unit(target_id: str, unit: str | None):
    for t in governor_targets():
        if t["id"] != target_id:
            continue
        if unit:
            for u in t["units"]:
                if u["unit"] == unit:
                    return t, u
            return t, None
        return t, (t["units"][0] if t["units"] else None)
    return None, None


def act_governor_apply(params: dict) -> dict:
    """Apply cgroup v2 limits through systemd, then VERIFY against the kernel
    files - not against `systemctl show`, which reports IOWeight it never set."""
    p = params or {}
    tid = p.get("target")
    spec, unit = _find_unit(tid, p.get("unit"))
    if not spec:
        return {"ok": False, "error": f"unknown target {tid!r}"}
    if not unit:
        return {"ok": False, "error": f"{spec['label']} is not running right now - "
                                      f"nothing to govern"}

    cg = Path(unit["cgroup_path"])
    props, refused, planned = [], [], {}

    # --- CPU quota
    q = p.get("cpu_quota_pct")
    if q is not None:
        q = float(q)
        ncpu = len(cpu_list())
        if q < MIN_QUOTA_PCT:
            refused.append(f"CPUQuota={q}% refused: below {MIN_QUOTA_PCT}%. On a "
                           f"2-core part that is a hang, not a throttle.")
        elif q > 100 * ncpu:
            refused.append(f"CPUQuota={q}% refused: only {ncpu} CPUs exist "
                           f"({100*ncpu}% is the ceiling).")
        elif not unit["kernel"]["controllers"] or "cpu" not in unit["kernel"]["controllers"]:
            # systemd enables the controller when the property is set; allow it,
            # but say so, and the read-back below is what decides.
            props.append(f"CPUQuota={q:g}%")
            planned["cpu.max"] = (q, None)
        else:
            props.append(f"CPUQuota={q:g}%")
            planned["cpu.max"] = (q, None)

    # --- memory
    mh = p.get("memory_high_mb")
    mm = p.get("memory_max_mb")
    cur = unit["kernel"]["memory_current"].get("value") or 0
    for label, val, key in (("MemoryHigh", mh, "memory.high"),
                            ("MemoryMax", mm, "memory.max")):
        if val is None:
            continue
        b = int(float(val) * 1024 * 1024)
        if b < MIN_MEM_BYTES:
            refused.append(f"{label}={val} MB refused: floor is "
                           f"{MIN_MEM_BYTES // 2**20} MB.")
            continue
        if label == "MemoryMax":
            if not spec.get("allow_hard_max"):
                refused.append(
                    f"MemoryMax refused on {spec['label']}: "
                    f"{spec.get('note', 'a hard cap here OOM-kills something you need.')} "
                    f"Use MemoryHigh, which throttles and reclaims instead of killing.")
                continue
            if unit["is_ancestor_of_panel"]:
                refused.append("MemoryMax refused: that cgroup is an ancestor of this "
                               "panel's own process. It would kill the panel.")
                continue
            if cur and b < cur * 1.1:
                refused.append(
                    f"MemoryMax={val} MB refused: the unit is already using "
                    f"{cur/2**20:.0f} MB. A cap at or below current usage is an "
                    f"immediate OOM kill, not a limit. Minimum sensible here is "
                    f"{cur*1.1/2**20:.0f} MB.")
                continue
        props.append(f"{label}={b}")
        planned[key] = (b, None)

    # --- io: refuse honestly rather than pretend
    iw = p.get("io_weight")
    if iw is not None:
        cgs = cgroup_support()
        if not cgs["available_to_me"]["IOWeight"]:
            refused.append(
                "IOWeight refused, and this is the important one: systemd would "
                "ACCEPT it and report it back to you forever, but the `io` "
                "controller is not in /sys/fs/cgroup/cgroup.subtree_control, so no "
                "io.weight file is ever created and the kernel does nothing. "
                "Verified on this machine. To make it real, root must run "
                "`echo +io > /sys/fs/cgroup/cgroup.subtree_control` first.")
        else:
            props.append(f"IOWeight={int(iw)}")
            planned["io.weight"] = (int(iw), None)

    if not props:
        return {"ok": False, "error": "nothing applicable was requested",
                "refused": refused}

    flag = "--user" if unit["manager"] == "user" else "--system"
    if unit["manager"] != "user":
        return {"ok": False, "needs_root": True,
                "error": f"{unit['unit']} belongs to the system manager.",
                "root_command": " ".join(["systemctl", "set-property", "--runtime",
                                          unit["unit"]] + props),
                "refused": refused}

    r = run(["systemctl", flag, "set-property", "--runtime", unit["unit"]] + props)

    # THE verification: read the kernel, not systemd.
    time.sleep(0.15)
    after = _cg_values(cg)
    checks = []
    for key, (want, _) in planned.items():
        if key == "cpu.max":
            got = after["cpu_max"]
            ok = bool(got) and got.get("quota_pct") is not None and \
                abs(got["quota_pct"] - want) < 0.6
            checks.append({"property": "CPUQuota", "kernel_file": f"{cg}/cpu.max",
                           "requested": f"{want:g}%",
                           "kernel_readback": after["cpu_max_raw"],
                           "ok": ok,
                           "error": None if ok else
                                    ("cpu.max does not exist - the cpu controller "
                                     "is not delegated here"
                                     if after["cpu_max_raw"] is None else
                                     "kernel value does not match the request")})
        else:
            fieldmap = {"memory.high": "memory_high", "memory.max": "memory_max",
                        "io.weight": "io_weight"}
            f = after[fieldmap[key]]
            ok = f.get("value") == want
            checks.append({"property": key, "kernel_file": f"{cg}/{key}",
                           "requested": want, "kernel_readback": f.get("raw"),
                           "ok": ok,
                           "error": None if ok else (f.get("error") or
                                                     "kernel value does not match")})
    sysd = _systemd_props(unit["manager"], unit["unit"])
    return {
        "ok": all(c["ok"] for c in checks) and r["rc"] == 0,
        "target": tid, "unit": unit["unit"], "cgroup": unit["cgroup"],
        "properties_sent": props,
        "systemctl_rc": r["rc"], "systemctl_err": r["err"] or None,
        "kernel_verified": checks,
        "systemd_claims": {k: sysd.get(k) for k in
                           ("MemoryHigh", "MemoryMax", "CPUQuotaPerSecUSec", "IOWeight")},
        "refused": refused,
        "note": "kernel_verified is the truth. systemd_claims is what systemd says, "
                "shown next to it precisely because the two can disagree - "
                "IOWeight is the case where they do.",
        # CPUQuota is cleared with an EMPTY value; 'infinity' is not accepted.
        "revert": f"systemctl --user set-property --runtime {unit['unit']} " +
                  " ".join(("CPUQuota=" if x.startswith("CPUQuota")
                            else f"{x.split('=')[0]}=infinity")
                           for x in props if not x.startswith("IOWeight")),
    }


def act_governor_clear(params: dict) -> dict:
    p = params or {}
    spec, unit = _find_unit(p.get("target"), p.get("unit"))
    if not unit:
        return {"ok": False, "error": "target not running"}
    props = ["MemoryHigh=infinity", "MemoryMax=infinity", "CPUQuota="]
    r = run(["systemctl", "--user", "set-property", "--runtime", unit["unit"]] + props)
    time.sleep(0.15)
    after = _cg_values(Path(unit["cgroup_path"]))
    ok = (after["memory_high"].get("raw") in (None, "max") and
          after["memory_max"].get("raw") in (None, "max") and
          (after["cpu_max_raw"] is None or after["cpu_max_raw"].startswith("max")))
    return {"ok": ok and r["rc"] == 0, "unit": unit["unit"],
            "systemctl_rc": r["rc"], "systemctl_err": r["err"] or None,
            "kernel_readback": {"memory.high": after["memory_high"].get("raw"),
                                "memory.max": after["memory_max"].get("raw"),
                                "cpu.max": after["cpu_max_raw"]}}


GOVERNOR_PRESETS = {
    "robot_first": {
        "label": "Robot first",
        "why": "ROS keeps everything; Chrome and the desktop get squeezed so a "
               "browser tab cannot starve a live mission.",
        "apply": [{"target": "chrome", "memory_high_mb": 1024, "cpu_quota_pct": 60},
                  {"target": "desktop", "memory_high_mb": 1024, "cpu_quota_pct": 100}],
    },
    "desk_work": {
        "label": "Desk work",
        "why": "Chrome gets room, ROS is idle anyway.",
        "apply": [{"target": "chrome", "memory_high_mb": 3072, "cpu_quota_pct": 250}],
    },
    "free_for_all": {
        "label": "No limits",
        "why": "Clear every cap this panel set.",
        "clear": ["chrome", "desktop", "apps"],
    },
}


def act_governor_preset(params: dict) -> dict:
    name = (params or {}).get("preset")
    pre = GOVERNOR_PRESETS.get(name)
    if not pre:
        return {"ok": False, "error": f"unknown preset {name!r}",
                "available": list(GOVERNOR_PRESETS)}
    results = []
    for spec in pre.get("apply", []):
        results.append(act_governor_apply(spec))
    for tid in pre.get("clear", []):
        results.append(act_governor_clear({"target": tid}))
    return {"ok": all(r.get("ok") for r in results) if results else False,
            "preset": name, "label": pre["label"], "why": pre["why"],
            "results": results}


# --- measured evidence -----------------------------------------------------
def _bench_worker(conn, deadline):
    import hashlib
    h, n = b"fpms", 0
    while time.monotonic() < deadline:
        for _ in range(2000):
            h = hashlib.sha256(h).digest()
        n += 2000
    conn.send(n)
    conn.close()


def act_benchmark(params: dict) -> dict:
    """Fixed-work CPU benchmark with a frequency/temperature trace, so a mode
    change can be SEEN to have worked instead of asserted.

    Both phases COUNT their own work - the all-thread figure is measured, not
    'single-thread x ncpu', which on this 2-core-4-thread part would overstate
    it by 2x (measured 4T/1T = 2.0, i.e. SMT contributes nothing here)."""
    import multiprocessing as mp

    secs = max(2.0, min(30.0, float((params or {}).get("seconds", 6))))
    ncpu = len(cpu_list()) or 1

    def phase(nproc):
        pipes = [mp.Pipe(False) for _ in range(nproc)]
        deadline = time.monotonic() + secs
        procs = [mp.Process(target=_bench_worker, args=(w, deadline))
                 for (_, w) in pipes]
        trace, t0 = [], time.monotonic()
        for pr in procs:
            pr.start()
        while any(pr.is_alive() for pr in procs):
            c, th = cpu_state(), thermal_state()
            trace.append({"t": round(time.monotonic() - t0, 1),
                          "mhz": c["cur_mhz"], "c": th["package_c"]})
            time.sleep(0.5)
        total = sum(r.recv() for (r, _) in pipes)
        for pr in procs:
            pr.join()
        dur = time.monotonic() - t0
        return total / dur, trace, dur

    load_before = os.getloadavg()[0]
    single, _, _ = phase(1)
    multi, trace, dur = phase(ncpu)
    load_after = os.getloadavg()[0]

    mhz = [t["mhz"] for t in trace if t["mhz"]]
    temps = [t["c"] for t in trace if t["c"]]
    return {
        "ok": True,
        # A benchmark taken on a contended machine is a measurement of the
        # contention. Report it rather than quietly folding it into the number.
        "loadavg_1m_before": round(load_before, 2),
        "loadavg_1m_after": round(load_after, 2),
        "contended": load_before > ncpu * 0.6,
        "contended_note": (
            f"loadavg was {load_before:.1f} on {ncpu} threads BEFORE this ran, so "
            f"these figures are depressed by whatever else is running (Chrome and "
            f"the agent processes, most likely). Compare two runs taken in the same "
            f"conditions, never a run here against the recorded baseline."
            if load_before > ncpu * 0.6 else None),
        "single_thread_hps": round(single),
        "all_thread_hps": round(multi),
        "scaling": round(multi / single, 2) if single else None,
        "threads": ncpu,
        "physical_cores": _physical_cores(),
        "duration_s": round(dur, 1),
        "trace": trace,
        "loaded_mhz_mean": round(sum(mhz) / len(mhz)) if mhz else None,
        "loaded_mhz_min": min(mhz) if mhz else None,
        "loaded_mhz_max": max(mhz) if mhz else None,
        "peak_c": max(temps) if temps else None,
        "crit_c": thermal_state()["crit_c"],
        "throttled": bool(mhz) and min(mhz) < 0.92 * max(mhz),
        "pl1_w_during": power_state()["pl1_w"],
        "turbo_during": cpu_state()["turbo_on"],
        "baseline_2026_08_31": {
            "state": "PL1 15 W, no_turbo=1, powersave / balance_performance, "
                     "desktop quiet (loadavg < 1 at the start of the run)",
            "single_thread_hps": 1_090_000,
            "all_thread_hps": 2_190_000,
            "scaling": 2.0,
            "loaded_mhz": 2700, "peak_c": 71, "throttled": False,
        },
        "caveat": "sha256 in CPython is a narrow, cache-resident integer workload. "
                  "It tracks clock closely, which is exactly what is wanted for "
                  "proving a mode change took - but it is NOT a proxy for ROS "
                  "throughput or for build times, both of which are memory- and "
                  "I/O-bound on this machine.",
    }


def act_power_sample(params: dict) -> dict:
    """Two RAPL reads a beat apart. Root-only on this machine; says so plainly."""
    a = power_state()
    if not a["energy_readable"]:
        b = a["battery"]
        return {"ok": False, "watts": None,
                "reason": a["energy_blocked_reason"],
                "fallback": "battery power_now",
                "battery_watts": b.get("watts"),
                "battery_meaningful": b.get("meaningful"),
                "battery_why": b.get("why"),
                "root_command": f"sudo cat {RAPL/'energy_uj'}  "
                                f"(or `sudo chmod 0444 {RAPL/'energy_uj'}` to expose "
                                f"it, which re-opens the CVE-2020-8694 side channel - "
                                f"a deliberate trade, not a fix)"}
    time.sleep(float((params or {}).get("interval", 1.0)))
    b = power_state()
    return {"ok": True, "domains": b["domains"],
            "package_watts": next((d["watts"] for d in b["domains"]
                                   if d["domain"] == "package-0"), None)}


def act_set_idle(params: dict) -> dict:
    """Screen blank / DPMS. Genuinely unprivileged - X11, not sysfs."""
    p = params or {}
    blank = p.get("blank_s")
    off = p.get("dpms_off_s")
    out = []
    if blank is not None:
        b = max(0, int(blank))
        run(["xset", "s", str(b), str(b)])
        got = screen_state().get("screensaver_timeout_s")
        out.append({"what": "screensaver", "requested": b, "readback": got,
                    "ok": got == b})
    if off is not None:
        o = max(0, int(off))
        run(["xset", "dpms", str(max(0, o - 600)), "0", str(o)])
        got = screen_state().get("dpms_off_s")
        out.append({"what": "dpms_off", "requested": o, "readback": got,
                    "ok": got == o})
    return {"ok": all(x["ok"] for x in out) if out else False, "results": out,
            "note": "Backlight level is NOT here: /sys/class/backlight is root-owned. "
                    "See privilege.needs_root."}


def act_emit_root_script(params: dict) -> dict:
    name = (params or {}).get("profile")
    if name not in PROFILES:
        return {"ok": False, "error": f"unknown profile {name!r}"}
    prof = PROFILES[name]
    cmds = _root_cmds_for(prof)
    path = _emit_script(name, prof, cmds)
    return {"ok": True, "path": path, "commands": cmds,
            "run": f"sudo {path}",
            "then": "fpms-selftest is the gate; the script runs it for you. "
                    "If you keep this profile, also re-take the integrity baseline: "
                    "sudo fpms-integrity baseline"}


def act_refresh(params: dict) -> dict:
    return {"ok": True, "state": state()}


def act_live(params: dict) -> dict:
    """The cheap poll. state() shells out to systemctl half a dozen times to
    resolve unit cgroups; on a 2-core machine you do not want that on a 1.5 s
    timer, so the live tiles read sysfs only."""
    c, t, p_, v = cpu_state(), thermal_state(), power_state(), vm_state()
    return {
        "ok": True, "t": time.time(),
        "mhz": c["cur_mhz"], "max_mhz": c["max_mhz"], "min_mhz": c["min_mhz"],
        "per_cpu_mhz": [x["khz"] // 1000 if x["khz"] else None for x in c["per_cpu"]],
        "governor": c["governor"], "epp": c["epp"], "turbo_on": c["turbo_on"],
        "package_c": t["package_c"], "crit_c": t["crit_c"],
        "cores_c": t["cores_c"],
        "pl1_w": p_["pl1_w"], "pl2_w": p_["pl2_w"], "nominal_w": p_["nominal_w"],
        "over_nominal": p_["over_nominal"],
        "watts": next((d["watts"] for d in p_["domains"]
                       if d["domain"] == "package-0"), None),
        "watts_readable": p_["energy_readable"],
        "watts_blocked": None if p_["energy_readable"] else p_["energy_blocked_reason"],
        "battery": p_["battery"],
        "override_present": p_["selfheal_override_present"],
        "loadavg": list(os.getloadavg()),
        "mem_total": v["mem_total"], "mem_available": v["mem_available"],
        "swap": v["swaps"][0] if v["swaps"] else None,
    }


def actions() -> dict:
    return {
        "refresh": act_refresh,
        "live": act_live,
        "apply_profile": act_apply_profile,
        "emit_root_script": act_emit_root_script,
        "governor_apply": act_governor_apply,
        "governor_clear": act_governor_clear,
        "governor_preset": act_governor_preset,
        "benchmark": act_benchmark,
        "power_sample": act_power_sample,
        "set_idle": act_set_idle,
    }


# --------------------------------------------------------------------------
if __name__ == "__main__":
    import sys
    args = sys.argv[1:]
    if not args or args[0] == "state":
        print(json.dumps(state(), indent=2, default=str))
    elif args[0] == "actions":
        print(json.dumps(sorted(actions()), indent=2))
    else:
        fn = actions().get(args[0])
        if not fn:
            print(f"no such action: {args[0]}", file=sys.stderr)
            sys.exit(2)
        params = json.loads(args[1]) if len(args) > 1 else {}
        print(json.dumps(fn(params), indent=2, default=str))
