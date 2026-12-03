#!/usr/bin/env python3
"""
FPMS Cortex - backend core.

A local control centre for the FPMS ground station: a fixed-cadence telemetry
sampler plus an HTTP/SSE server, Python 3.13 stdlib only.

Design constraints that shaped this file:

  * This runs alongside ROS on a 2-core/4-thread i7-7500U. Idle cost must be
    negligible, so telemetry is sampled on ONE background thread at a fixed
    cadence and HTTP handlers only ever serve the last snapshot. A request
    never touches /proc, so a burst of clients cannot turn into a burst of I/O.
  * Root is a slow USB stick, but everything read here is procfs/sysfs, which
    is generated in-kernel and never hits the device.
  * Collectors are individually fault-isolated. A missing or unreadable file
    becomes a missing key, never a traceback, because sysfs layout varies with
    kernel version, driver, and privilege.

Bind address is 127.0.0.1 by design: this machine joins untrusted venue wifi.
"""

from __future__ import annotations

import gc
import http.server
import importlib.util
import json
import os
import re
import socket
import socketserver
import struct
import sys
import threading
import time
import traceback
import urllib.parse

# ---------------------------------------------------------------------------
# Tunables
# ---------------------------------------------------------------------------

BIND_HOST = "127.0.0.1"
BIND_PORT = 8787

# 4.0 -> 1.0 on 2026-09-02. Measured: the SSE stream shipped the ENTIRE

# state blob at 4.27 Hz = 211,568 B/frame = 885.6 KB/s (23.7 MB per 30 s),

# and one attached viewer cost 0.633% -> 7.133% of a core (11.3x) on a

# 2-physical-core machine. The `panels` dict alone was 202,811 of those

# bytes -- 96% of every frame. Nothing on a ground station needs 4 Hz.

# NOTE: panels_meta cost_ms is WALL CLOCK (sleeps + subprocess waits),

# not CPU. It implies 16.9% of a core; real process CPU was 0.367%.

# The panels were never the cost. The broadcast rate was.

SAMPLE_HZ = 1.0
SAMPLE_INTERVAL = 1.0 / SAMPLE_HZ

# With no browser attached there is nobody to see 4 Hz, and this machine runs
# ROS. So the sampler drops to IDLE_HZ when no client has asked for data
# recently, and snaps back to full rate the moment one does. Rates stay correct
# across the change because every delta is divided by a measured dt, never by
# an assumed interval.
IDLE_HZ = 1.0
IDLE_AFTER_S = 10.0

# Slow collectors run every Nth tick. Process-table scanning opens one file per
# PID (~600 here), which is the single most expensive thing this daemon does;
# at 4 Hz it would dominate the CPU budget. Battery, thermal trip points and
# wifi association simply do not change faster than this.
# The slow tier is defined in SECONDS, not ticks, so it keeps its real-world
# cadence when the sample rate changes underneath it.
SLOW_INTERVAL = 2.0
# Scanning ~220 /proc/[pid]/stat files is by far the most expensive thing here
# (~10 ms). With nobody watching, doing it every 2 s is pure waste, so the slow
# tier stretches too. Panels back off by the same principle.
SLOW_INTERVAL_IDLE = 10.0
PANEL_IDLE_FACTOR = 4.0
TOP_N_PROCESSES = 12

# Panels are third-party and may be slow (one here spends 154 ms in nmcli per
# call, and eight are installed). The budget is therefore SHARED: all panels
# together may use PANEL_TOTAL_DUTY of one core, split between them, so
# installing more panels makes each refresh less often instead of linearly
# raising the machine's idle load. Staleness is published in panels_meta and
# any panel can be pulled forward on demand via the cortex.refresh_panel action.
PANEL_TOTAL_DUTY = 0.005       # 0.5% of one core for ALL panels combined
# ...but not split EQUALLY. Fourteen panels run, and thirteen of them are
# behind a panel nobody is looking at. Splitting the budget evenly gave the
# task manager - a panel whose whole job is to be current - a 25 s refresh,
# while thirteen invisible collectors spent the rest of the core on numbers
# no one would ever see.
#
# The panel in front gets most of the budget; the others keep collecting at a
# slow keep-warm cadence so that switching to one shows real data immediately
# instead of a blank card and a spinner. Focus is a HINT from the UI, so the
# fallback when nothing has claimed it is the old even split.
# The focused panel gets its OWN duty, not a slice of the shared one. Taking
# 60% of 0.5% of a core still left the task manager refreshing every 6.8 s,
# because the shared budget is sized for thirteen collectors running blind, not
# for the one table a person is reading. 2% of one core is what a task manager
# on screen is worth - htop costs considerably more - and it puts the measured
# 20 ms tasks panel at a 1 s refresh while an expensive panel stays honestly
# slow rather than being made current at the machine's expense.
PANEL_FOCUS_DUTY = 0.02        # 2% of one core, for the ONE panel on screen
PANEL_FOCUS_MIN_S = 1.0        # ...and never faster than this
PANEL_BG_MAX_S = 120.0         # a background panel is stale, not abandoned
# ...except for the panels that back the ALWAYS-VISIBLE controls. The quick
# strip in the title bar shows volume, brightness and the active power profile
# on every screen, so those three are never really in the background: a volume
# readout that can be two minutes stale is a volume readout you cannot trust,
# and the first thing anyone does with an untrusted control is stop using it.
# They are still rate-limited, just to a cap you would not notice.
PANEL_ALWAYS_VISIBLE = ("audio", "display", "power")
PANEL_VISIBLE_MAX_S = 10.0
PANEL_MIN_INTERVAL = 1.0
PANEL_MAX_INTERVAL = 300.0

CLK_TCK = os.sysconf("SC_CLK_TCK") if hasattr(os, "sysconf") else 100
PAGE_SIZE = os.sysconf("SC_PAGE_SIZE") if hasattr(os, "sysconf") else 4096

BASE_DIR = os.path.dirname(os.path.abspath(__file__))

# ---------------------------------------------------------------------------
# Safe primitives
#
# Every filesystem touch in this file goes through these. They return None on
# ANY failure (missing, EACCES, EIO, truncated) so that an unreadable file is
# indistinguishable from an absent one at the call site and both degrade to a
# missing key rather than a 500.
# ---------------------------------------------------------------------------


def read_text(path: str) -> str | None:
    try:
        with open(path, "r", errors="replace") as fh:
            return fh.read().strip()
    except (OSError, UnicodeDecodeError):
        return None


def read_int(path: str) -> int | None:
    raw = read_text(path)
    if raw is None:
        return None
    try:
        return int(raw.split()[0])
    except (ValueError, IndexError):
        return None


def read_lines(path: str) -> list[str] | None:
    raw = read_text(path)
    if raw is None:
        return None
    return raw.splitlines()


def rate(curr: int | None, prev: int | None, dt: float, wrap: int | None = None) -> float | None:
    """Per-second rate between two monotonic counter reads.

    Kernel counters are monotonic until they are not: RAPL energy wraps at a
    documented maximum, and a device that is removed and re-added restarts its
    diskstats at zero. A naive subtraction turns either into a huge negative
    spike, or - worse, once charted - a huge positive one.

    So: if the counter went backwards and we know the wrap point, fold it
    forward exactly once. If it went backwards with no known wrap point, treat
    it as a counter reset and report 0.0 rather than inventing a number.
    """
    if curr is None or prev is None or dt <= 0:
        return None
    delta = curr - prev
    if delta < 0:
        if wrap:
            delta += wrap
            # A single wrap should still yield a plausible delta. If it does
            # not, the counter was reset rather than wrapped.
            if delta < 0 or delta > wrap:
                return 0.0
        else:
            return 0.0
    return delta / dt


def clamp_pct(value: float | None) -> float | None:
    if value is None:
        return None
    return round(max(0.0, min(100.0, value)), 2)


# ---------------------------------------------------------------------------
# Static facts, read once
#
# Model names, core topology, rotational flags and battery design capacity do
# not change while the machine is up. Re-reading them at 4 Hz would be pure
# waste, so they are cached at construction.
# ---------------------------------------------------------------------------


class StaticFacts:
    def __init__(self) -> None:
        self.cpu_model = self._cpu_model()
        self.cpu_count = os.cpu_count() or 1
        self.thermal_zones = self._thermal_zones()
        self.rapl_zones = self._rapl_zones()
        self.boot_time = self._boot_time()

    @staticmethod
    def _cpu_model() -> str | None:
        for line in read_lines("/proc/cpuinfo") or []:
            if line.startswith("model name"):
                return line.split(":", 1)[1].strip()
        return None

    @staticmethod
    def _boot_time() -> int | None:
        for line in read_lines("/proc/stat") or []:
            if line.startswith("btime"):
                try:
                    return int(line.split()[1])
                except (ValueError, IndexError):
                    return None
        return None

    @staticmethod
    def _thermal_zones() -> list[dict]:
        zones = []
        base = "/sys/class/thermal"
        try:
            names = sorted(n for n in os.listdir(base) if n.startswith("thermal_zone"))
        except OSError:
            return zones
        for name in names:
            zones.append({"id": name, "type": read_text(f"{base}/{name}/type") or name})
        return zones

    @staticmethod
    def _rapl_zones() -> list[dict]:
        """Enumerate RAPL domains and record, once, whether energy is readable.

        On this machine it is not: since the CVE-2020-8694 (PLATYPUS) fix,
        energy_uj is mode 0400 root-only, because a high-resolution energy
        counter is a side channel. We record the exact errno reason here so the
        API can say why watts are absent instead of silently reporting null.
        """
        zones = []
        base = "/sys/class/powercap"
        try:
            names = sorted(
                n for n in os.listdir(base)
                if n.startswith("intel-rapl:") and os.path.isdir(f"{base}/{n}")
            )
        except OSError:
            return zones
        for name in names:
            path = f"{base}/{name}"
            energy_path = f"{path}/energy_uj"
            readable, reason = True, None
            try:
                with open(energy_path, "rb") as fh:
                    fh.read(1)
            except OSError as exc:
                readable = False
                reason = f"{type(exc).__name__}: {exc.strerror or exc}"
            zones.append({
                "id": name,
                "name": read_text(f"{path}/name") or name,
                "path": path,
                "energy_readable": readable,
                "energy_error": reason,
                "max_energy_range_uj": read_int(f"{path}/max_energy_range_uj"),
            })
        return zones


FACTS = StaticFacts()


# ---------------------------------------------------------------------------
# Collectors
#
# Each takes the previous raw snapshot and dt, and returns (public_dict, raw).
# "raw" is the counter state this collector needs next tick; it is kept out of
# the public payload so the API surface stays clean.
# ---------------------------------------------------------------------------


def collect_cpu(prev: dict | None, dt: float, slow: bool, cache: dict) -> tuple[dict, dict]:
    raw: dict = {}
    out: dict = {"count": FACTS.cpu_count}

    totals: dict[str, list[int]] = {}
    ctxt = None
    procs_running = procs_blocked = None
    for line in read_lines("/proc/stat") or []:
        parts = line.split()
        if not parts:
            continue
        if parts[0] == "cpu" or re.fullmatch(r"cpu\d+", parts[0]):
            try:
                totals[parts[0]] = [int(v) for v in parts[1:]]
            except ValueError:
                continue
        elif parts[0] == "ctxt":
            ctxt = int(parts[1]) if parts[1].isdigit() else None
        elif parts[0] == "procs_running":
            procs_running = int(parts[1]) if parts[1].isdigit() else None
        elif parts[0] == "procs_blocked":
            procs_blocked = int(parts[1]) if parts[1].isdigit() else None
    raw["cpu_times"] = totals
    raw["ctxt"] = ctxt

    prev_totals = (prev or {}).get("cpu_times", {})

    def busy_pct(key: str) -> float | None:
        """Busy fraction over the interval.

        Deliberately computed from the delta of total vs idle jiffies rather
        than from any single field: it is the only form that stays correct
        across a variable sampling interval and across steal/guest time.
        Idle here is idle + iowait (fields 3 and 4).
        """
        curr, before = totals.get(key), prev_totals.get(key)
        if not curr or not before:
            return None
        n = min(len(curr), len(before))
        if n < 5:
            return None
        d_total = sum(curr[:n]) - sum(before[:n])
        d_idle = (curr[3] - before[3]) + (curr[4] - before[4])
        if d_total <= 0:
            return None
        return clamp_pct(100.0 * (d_total - d_idle) / d_total)

    out["usage_pct"] = busy_pct("cpu")

    # The governor, driver and frequency limits are policy, not telemetry: they
    # change only when something deliberately changes them. Reading them per
    # core per tick was 4 extra opens every 250 ms for a value that is
    # effectively constant, so they refresh on the slow tier.
    if slow or not cache:
        cd0 = "/sys/devices/system/cpu/cpu0/cpufreq"
        cache["governors"] = [
            read_text(f"/sys/devices/system/cpu/cpu{i}/cpufreq/scaling_governor")
            for i in range(FACTS.cpu_count)
        ]
        cache["governor"] = cache["governors"][0] if cache["governors"] else None
        cache["driver"] = read_text(f"{cd0}/scaling_driver")
        cache["epp"] = read_text(f"{cd0}/energy_performance_preference")
        fmin = read_int(f"{cd0}/cpuinfo_min_freq")
        fmax = read_int(f"{cd0}/cpuinfo_max_freq")
        cache["freq_min_mhz"] = round(fmin / 1000.0, 1) if fmin else None
        cache["freq_max_mhz"] = round(fmax / 1000.0, 1) if fmax else None

    per_core = []
    govs = cache.get("governors") or []
    for i in range(FACTS.cpu_count):
        khz = read_int(f"/sys/devices/system/cpu/cpu{i}/cpufreq/scaling_cur_freq")
        per_core.append({
            "cpu": i,
            "usage_pct": busy_pct(f"cpu{i}"),
            "freq_mhz": round(khz / 1000.0, 1) if khz is not None else None,
            "governor": govs[i] if i < len(govs) else None,
        })
    out["per_core"] = per_core

    freqs = [c["freq_mhz"] for c in per_core if c["freq_mhz"] is not None]
    out["freq_mhz_avg"] = round(sum(freqs) / len(freqs), 1) if freqs else None
    for key in ("governor", "driver", "epp", "freq_min_mhz", "freq_max_mhz"):
        out[key] = cache.get(key)
    out["model"] = FACTS.cpu_model

    la = read_text("/proc/loadavg")
    if la:
        p = la.split()
        try:
            runnable, total = (p[3].split("/") + ["0"])[:2]
            out["loadavg"] = {
                "1m": float(p[0]), "5m": float(p[1]), "15m": float(p[2]),
                "runnable": int(runnable), "threads": int(total),
            }
        except (ValueError, IndexError):
            out["loadavg"] = None
    out["ctxt_per_s"] = round(rate(ctxt, (prev or {}).get("ctxt"), dt) or 0.0, 1) \
        if ctxt is not None else None
    out["procs_running"] = procs_running
    out["procs_blocked"] = procs_blocked
    return out, raw


def collect_thermal() -> dict:
    zones, package = [], None
    for z in FACTS.thermal_zones:
        milli = read_int(f"/sys/class/thermal/{z['id']}/temp")
        if milli is None:
            continue
        temp_c = round(milli / 1000.0, 1)
        zones.append({"id": z["id"], "type": z["type"], "temp_c": temp_c})
        # x86_pkg_temp is the CPU package sensor; acpitz is a chassis sensor and
        # is NOT the package, so it must not be substituted for it.
        if z["type"] == "x86_pkg_temp":
            package = temp_c
    temps = [z["temp_c"] for z in zones]
    return {
        "zones": zones,
        "package_c": package,
        "max_c": max(temps) if temps else None,
    }


def collect_power(prev: dict | None, dt: float, battery: dict | None,
                  slow: bool, cache: dict) -> tuple[dict, dict]:
    """RAPL power limits, and energy-derived watts where permitted.

    The energy path is implemented in full - including wrap folding at
    max_energy_range_uj - but on this machine energy_uj is root-only, so it
    yields nothing and we say so explicitly rather than reporting a fake 0 W.
    """
    raw: dict = {}
    domains, watts_total, source, reason = [], None, None, None

    for zone in FACTS.rapl_zones:
        entry = {"id": zone["id"], "name": zone["name"], "watts": None}
        if zone["id"].count(":") == 1:  # package-level zone carries the limits
            # Power limits are policy set by firmware or fpms-powercap; they are
            # 6 file reads that only change when something changes them, so they
            # refresh on the slow tier rather than every tick.
            limits = cache.get(zone["id"])
            if slow or limits is None:
                limits = {}
                for idx in (0, 1):
                    cname = read_text(f"{zone['path']}/constraint_{idx}_name")
                    uw = read_int(f"{zone['path']}/constraint_{idx}_power_limit_uw")
                    mx = read_int(f"{zone['path']}/constraint_{idx}_max_power_uw")
                    tw = read_int(f"{zone['path']}/constraint_{idx}_time_window_us")
                    key = "pl1" if (cname or "").startswith("long") else "pl2"
                    limits[f"{key}_w"] = round(uw / 1e6, 2) if uw else None
                    limits[f"{key}_max_w"] = round(mx / 1e6, 2) if mx else None
                    limits[f"{key}_window_us"] = tw
                cache[zone["id"]] = limits
            entry.update(limits)
        if zone["energy_readable"]:
            uj = read_int(f"{zone['path']}/energy_uj")
            raw[zone["id"]] = uj
            w = rate(uj, (prev or {}).get(zone["id"]), dt, wrap=zone["max_energy_range_uj"])
            if w is not None:
                entry["watts"] = round(w / 1e6, 3)
        else:
            reason = reason or zone["energy_error"]
        domains.append(entry)

    pkg = next((d for d in domains if d["name"] == "package-0"), None)
    if pkg and pkg.get("watts") is not None:
        watts_total, source = pkg["watts"], "rapl"

    out = {
        "domains": domains,
        "watts": watts_total,
        "watts_source": source,
        "watts_available": watts_total is not None,
    }
    if pkg:
        out["pl1_w"] = pkg.get("pl1_w")
        out["pl2_w"] = pkg.get("pl2_w")
        out["pl1_max_w"] = pkg.get("pl1_max_w")

    if watts_total is None:
        # Fallback: while discharging, the battery's own power meter is a real
        # measurement of whole-system draw. It is NOT package power, so it is
        # labelled distinctly and never silently swapped in as if it were RAPL.
        bw = (battery or {}).get("power_w")
        if bw:
            out["watts"] = bw
            out["watts_source"] = "battery_discharge"
            out["watts_available"] = True
            out["watts_note"] = "whole-system draw from the battery gauge, not CPU package power"
        else:
            out["unavailable_reason"] = (
                f"RAPL energy_uj is not readable ({reason}). Since the CVE-2020-8694 "
                "mitigation it is mode 0400 root-only, and perf_event_paranoid=3 blocks "
                "the perf route; the battery gauge reads 0 W on AC. Power limits below "
                "are still authoritative."
            )
    return out, raw


def collect_memory() -> dict:
    mem: dict[str, int] = {}
    for line in read_lines("/proc/meminfo") or []:
        key, _, rest = line.partition(":")
        try:
            mem[key] = int(rest.split()[0])  # kB
        except (ValueError, IndexError):
            continue
    if not mem:
        return {}

    def mb(key: str) -> float | None:
        v = mem.get(key)
        return round(v / 1024.0, 1) if v is not None else None

    total, avail = mem.get("MemTotal"), mem.get("MemAvailable")
    # "Used" is total minus AVAILABLE, not minus free: page cache and
    # reclaimable slab are free for the taking, and counting them as used is
    # the classic way to make a healthy machine look out of memory.
    used_kb = (total - avail) if (total is not None and avail is not None) else None

    out = {
        "total_mb": mb("MemTotal"), "free_mb": mb("MemFree"),
        "available_mb": mb("MemAvailable"),
        "used_mb": round(used_kb / 1024.0, 1) if used_kb is not None else None,
        "used_pct": clamp_pct(100.0 * used_kb / total) if used_kb is not None and total else None,
        "cached_mb": mb("Cached"), "buffers_mb": mb("Buffers"),
        "dirty_mb": mb("Dirty"), "writeback_mb": mb("Writeback"),
        "shmem_mb": mb("Shmem"), "slab_reclaimable_mb": mb("SReclaimable"),
        "swap_total_mb": mb("SwapTotal"), "swap_free_mb": mb("SwapFree"),
    }
    st, sf = mem.get("SwapTotal"), mem.get("SwapFree")
    if st is not None and sf is not None:
        out["swap_used_mb"] = round((st - sf) / 1024.0, 1)
        out["swap_used_pct"] = clamp_pct(100.0 * (st - sf) / st) if st else 0.0
    out["zram"] = collect_zram()
    return out


def collect_zram() -> dict | None:
    """zram compression stats from mm_stat.

    Fields: orig_data_size compr_data_size mem_used_total mem_limit
            mem_used_max same_pages pages_compacted huge_pages ...

    The honest ratio is orig/mem_used_total, because mem_used_total includes
    allocator overhead and per-page metadata that orig/compr pretends away.
    On a near-empty zram that ratio is legitimately BELOW 1.0 - fixed overhead
    dominates a tiny payload - and it is reported as measured, not clamped.
    """
    fields = (read_text("/sys/block/zram0/mm_stat") or "").split()
    if len(fields) < 3:
        return None
    try:
        vals = [int(v) for v in fields]
    except ValueError:
        return None
    orig, compr, used = vals[0], vals[1], vals[2]
    out = {
        "orig_mb": round(orig / 1048576.0, 2),
        "compressed_mb": round(compr / 1048576.0, 2),
        "mem_used_total_mb": round(used / 1048576.0, 2),
        "ratio": round(orig / used, 2) if used else None,
        "ratio_naive": round(orig / compr, 2) if compr else None,
        "same_pages": vals[5] if len(vals) > 5 else None,
        "huge_pages": vals[7] if len(vals) > 7 else None,
        "algorithm": None,
        "disksize_mb": None,
    }
    algo = read_text("/sys/block/zram0/comp_algorithm")
    if algo:
        m = re.search(r"\[(\w+)\]", algo)   # the bracketed entry is the active one
        out["algorithm"] = m.group(1) if m else algo
    ds = read_int("/sys/block/zram0/disksize")
    if ds:
        out["disksize_mb"] = round(ds / 1048576.0, 1)
    if out["ratio"] is not None and out["ratio"] < 1.0:
        out["note"] = "ratio < 1: zram holds too little data for compression to beat its fixed overhead"
    return out


# /proc/diskstats: major minor name then 17 counters (11 classic + discard + flush)
_DISK_SKIP = re.compile(r"^(loop|ram|dm-|sr)\d")


def collect_storage(prev: dict | None, dt: float, slow: bool, cache: dict) -> tuple[dict, dict]:
    raw: dict = {}
    devices = []
    prev_raw = prev or {}

    for line in read_lines("/proc/diskstats") or []:
        f = line.split()
        if len(f) < 14:
            continue
        name = f[2]
        if _DISK_SKIP.match(name):
            continue
        # Skip partitions: only whole devices have a queue/ directory.
        if not os.path.isdir(f"/sys/block/{name}"):
            continue
        try:
            nums = [int(v) for v in f[3:]]
        except ValueError:
            continue
        curr = {
            "reads": nums[0], "read_sectors": nums[2], "read_ms": nums[3],
            "writes": nums[4], "write_sectors": nums[6], "write_ms": nums[7],
            "in_flight": nums[8], "io_ms": nums[9],
        }
        raw[name] = curr
        before = prev_raw.get(name)

        # Sector size is fixed at 512 in the diskstats ABI regardless of the
        # device's real logical block size - it is not a hardware value.
        def r(key):
            return rate(curr[key], (before or {}).get(key), dt)

        rd_s, wr_s = r("read_sectors"), r("write_sectors")
        rd_io, wr_io = r("reads"), r("writes")
        util = r("io_ms")
        static = cache.setdefault(name, {})
        if slow or not static:
            static["rotational"] = read_int(f"/sys/block/{name}/queue/rotational")
            static["nr_requests"] = read_int(f"/sys/block/{name}/queue/nr_requests")
            sched = read_text(f"/sys/block/{name}/queue/scheduler")
            if sched:
                m = re.search(r"\[(\S+)\]", sched)
                static["scheduler"] = m.group(1) if m else sched
            static["model"] = read_text(f"/sys/block/{name}/device/model")
            size = read_int(f"/sys/block/{name}/size")
            static["size_gb"] = round(size * 512 / 1e9, 1) if size else None

        devices.append({
            "name": name,
            "read_iops": round(rd_io, 1) if rd_io is not None else None,
            "write_iops": round(wr_io, 1) if wr_io is not None else None,
            "read_mb_s": round(rd_s * 512 / 1048576.0, 3) if rd_s is not None else None,
            "write_mb_s": round(wr_s * 512 / 1048576.0, 3) if wr_s is not None else None,
            "in_flight": curr["in_flight"],
            # io_ms counts wall time with I/O outstanding, so its rate is
            # utilisation; >100% is impossible and indicates a counter reset.
            "util_pct": clamp_pct(util / 10.0) if util is not None else None,
            "rotational": bool(static.get("rotational")) if static.get("rotational") is not None else None,
            "queue_depth": static.get("nr_requests"),
            "scheduler": static.get("scheduler"),
            "model": static.get("model"),
            "size_gb": static.get("size_gb"),
        })

    out = {"devices": devices}
    try:
        st = os.statvfs("/")
        out["root_fs"] = {
            "total_gb": round(st.f_blocks * st.f_frsize / 1e9, 1),
            "free_gb": round(st.f_bavail * st.f_frsize / 1e9, 1),
            "used_pct": clamp_pct(100.0 * (st.f_blocks - st.f_bfree) / st.f_blocks) if st.f_blocks else None,
        }
    except OSError:
        pass
    return out, raw


# Wireless Extensions ioctls. cfg80211 still exposes the WEXT compat layer for
# these queries, which lets us read the SSID with a single ioctl instead of
# shelling out to `iw` - no subprocess anywhere in the sampling loop.
SIOCGIWESSID = 0x8B1B
_IFREQ_SIZE = 40      # sizeof(struct ifreq) on x86_64; the kernel copies the
                      # whole struct in, so a short buffer must not be passed.


def wifi_ssid(ifname: str) -> str | None:
    sock = None
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        buf = bytearray(32)
        addr = (ctypes_addressof(buf), 32)
        ifr = struct.pack("16sPHH", ifname.encode()[:15], addr[0], addr[1], 0)
        ifr = ifr.ljust(_IFREQ_SIZE, b"\0")
        res = __import__("fcntl").ioctl(sock.fileno(), SIOCGIWESSID, ifr)
        _, _, length, _ = struct.unpack("16sPHH", res[:28])
        ssid = bytes(buf[:length]).decode("utf-8", "replace").strip("\x00")
        return ssid or None
    except (OSError, ValueError, struct.error):
        return None
    finally:
        if sock is not None:
            sock.close()


_CTYPES_KEEPALIVE: list = []


def ctypes_addressof(buf: bytearray) -> int:
    """Stable address for a mutable buffer the kernel will write into.

    The ctypes object is retained because the ioctl stores a raw pointer to it;
    letting it be collected between pack and ioctl would be a use-after-free.
    """
    import ctypes
    arr = (ctypes.c_char * len(buf)).from_buffer(buf)
    _CTYPES_KEEPALIVE.append(arr)
    if len(_CTYPES_KEEPALIVE) > 4:
        _CTYPES_KEEPALIVE.pop(0)
    return ctypes.addressof(arr)


def collect_network(prev: dict | None, dt: float, slow: bool, cache: dict) -> tuple[dict, dict]:
    raw: dict = {}
    interfaces = []
    prev_raw = prev or {}

    for line in (read_lines("/proc/net/dev") or [])[2:]:
        name, _, rest = line.partition(":")
        name = name.strip()
        f = rest.split()
        if len(f) < 16:
            continue
        try:
            rx_b, rx_p, rx_e, rx_d = int(f[0]), int(f[1]), int(f[2]), int(f[3])
            tx_b, tx_p, tx_e, tx_d = int(f[8]), int(f[9]), int(f[10]), int(f[11])
        except ValueError:
            continue
        raw[name] = {"rx": rx_b, "tx": tx_b, "rxp": rx_p, "txp": tx_p}
        before = prev_raw.get(name)
        rx_r = rate(rx_b, (before or {}).get("rx"), dt)
        tx_r = rate(tx_b, (before or {}).get("tx"), dt)
        static = cache.setdefault(name, {})
        if slow or not static:
            static["operstate"] = read_text(f"/sys/class/net/{name}/operstate")
            static["mtu"] = read_int(f"/sys/class/net/{name}/mtu")
            static["wireless"] = os.path.isdir(f"/sys/class/net/{name}/wireless")
        interfaces.append({
            "name": name,
            "rx_bytes": rx_b, "tx_bytes": tx_b,
            "rx_mb_s": round(rx_r / 1048576.0, 4) if rx_r is not None else None,
            "tx_mb_s": round(tx_r / 1048576.0, 4) if tx_r is not None else None,
            "rx_pps": round(rate(rx_p, (before or {}).get("rxp"), dt) or 0.0, 1) if before else None,
            "tx_pps": round(rate(tx_p, (before or {}).get("txp"), dt) or 0.0, 1) if before else None,
            "rx_errors": rx_e, "tx_errors": tx_e, "rx_dropped": rx_d, "tx_dropped": tx_d,
            "operstate": static.get("operstate"),
            "mtu": static.get("mtu"),
            "wireless": static.get("wireless"),
        })

    out = {"interfaces": interfaces, "wifi": None}

    # /proc/net/wireless columns: status link level noise, then discards.
    # Values carry a trailing '.' which int() will not accept.
    for line in (read_lines("/proc/net/wireless") or [])[2:]:
        name, _, rest = line.partition(":")
        name, f = name.strip(), rest.split()
        if len(f) < 4:
            continue

        def num(tok: str) -> float | None:
            try:
                return float(tok.rstrip("."))
            except ValueError:
                return None

        wifi = {
            "interface": name,
            "link_quality": num(f[1]),
            "signal_dbm": num(f[2]),
            "noise_dbm": num(f[3]),
            "ssid": None,
            "connected": False,
        }
        nz = num(f[3])
        if nz is not None and nz <= -200:
            # ath10k reports a sentinel (-256) when it has no noise floor
            # estimate; passing that through would render as a real reading.
            wifi["noise_dbm"] = None
        cached = cache.setdefault("_wifi", {})
        if slow or "ssid" not in cached:
            cached["ssid"] = wifi_ssid(name)
        wifi["ssid"] = cached.get("ssid")
        wifi["connected"] = bool(wifi["ssid"])
        sig = wifi["signal_dbm"]
        if sig is not None:
            wifi["signal_pct"] = clamp_pct(2 * (sig + 100))  # common dBm->% mapping
        out["wifi"] = wifi
        break
    return out, raw


def collect_battery() -> dict | None:
    base = "/sys/class/power_supply"
    try:
        bats = sorted(n for n in os.listdir(base) if n.startswith("BAT"))
    except OSError:
        return None
    if not bats:
        return None
    name = bats[0]
    p = f"{base}/{name}"

    # uevent is one read for the whole device, instead of ~15 separate opens.
    props: dict[str, str] = {}
    for line in read_lines(f"{p}/uevent") or []:
        k, _, v = line.partition("=")
        props[k.replace("POWER_SUPPLY_", "")] = v

    def num(key: str) -> int | None:
        v = props.get(key)
        if v is None:
            return None
        try:
            return int(v)
        except ValueError:
            return None

    # Laptops report either energy_* (uWh) or charge_* (uAh); handle both.
    full = num("ENERGY_FULL") or num("CHARGE_FULL")
    design = num("ENERGY_FULL_DESIGN") or num("CHARGE_FULL_DESIGN")
    now = num("ENERGY_NOW") or num("CHARGE_NOW")
    power_uw = num("POWER_NOW")

    ac_online = None
    try:
        for n in os.listdir(base):
            if read_text(f"{base}/{n}/type") == "Mains":
                ac_online = bool(read_int(f"{base}/{n}/online"))
                break
    except OSError:
        pass

    out = {
        "name": name,
        "present": bool(num("PRESENT")),
        "status": props.get("STATUS"),
        "percent": num("CAPACITY"),
        "capacity_level": props.get("CAPACITY_LEVEL"),
        "cycle_count": num("CYCLE_COUNT"),
        "voltage_v": round(num("VOLTAGE_NOW") / 1e6, 2) if num("VOLTAGE_NOW") else None,
        "power_w": round(power_uw / 1e6, 2) if power_uw else None,
        "energy_now_wh": round(now / 1e6, 2) if now else None,
        "energy_full_wh": round(full / 1e6, 2) if full else None,
        "energy_design_wh": round(design / 1e6, 2) if design else None,
        # Health is full-vs-design capacity: how much of the original charge
        # the pack can still hold.
        "health_pct": clamp_pct(100.0 * full / design) if full and design else None,
        "on_ac": ac_online,
        "model": props.get("MODEL_NAME"),
        "technology": props.get("TECHNOLOGY"),
    }
    if power_uw and now and out["status"] == "Discharging":
        out["time_to_empty_h"] = round(now / power_uw, 2)
    return out


def collect_gpu(slow: bool, cache: dict) -> dict:
    """Integrated i915 frequencies, plus an honest account of the discrete GPU.

    The 940MX is physically present. On current boots nouveau IS bound (it was
    once blacklisted); lockdown still blocks the proprietary module. Either way
    there is no interface to read utilisation or VRAM from, and nothing it can
    offload. It is reported as
    present-but-disabled with the reason, never as 0% busy - a zero would read
    as "idle GPU" when the truth is "no GPU access at all".
    """
    out: dict = {"intel": None, "discrete": None}

    for card in ("card0", "card1"):
        base = f"/sys/class/drm/{card}"
        cur = read_int(f"{base}/gt_cur_freq_mhz")
        if cur is None:
            continue
        mx = read_int(f"{base}/gt_max_freq_mhz")
        out["intel"] = {
            "card": card,
            "driver": "i915",
            "freq_mhz": cur,
            "freq_act_mhz": read_int(f"{base}/gt_act_freq_mhz"),
            "freq_min_mhz": read_int(f"{base}/gt_min_freq_mhz"),
            "freq_max_mhz": mx,
            "freq_rp0_mhz": read_int(f"{base}/gt_RP0_freq_mhz"),
            "freq_pct_of_max": clamp_pct(100.0 * cur / mx) if mx else None,
        }
        break

    static = cache.setdefault("_discrete", {})
    if slow or not static:
        static.clear()
        try:
            for dev in sorted(os.listdir("/sys/bus/pci/devices")):
                p = f"/sys/bus/pci/devices/{dev}"
                cls = read_text(f"{p}/class") or ""
                if not cls.startswith("0x03"):     # PCI display controller class
                    continue
                vendor = read_text(f"{p}/vendor")
                if vendor != "0x10de":
                    continue
                bound = os.path.exists(f"{p}/driver")
                drv = os.path.basename(os.path.realpath(f"{p}/driver")) if bound else None
                static.update({
                    "pci": dev,
                    "vendor": "NVIDIA",
                    "device_id": read_text(f"{p}/device"),
                    "driver_bound": bound,
                    "enabled": bound,
                    "status": "bound" if bound else "present-but-disabled",
                    "driver": drv,
                    # "bound" is not "usable". nouveau binds to this GM108 but has no
                    # reclocking for it (it stays at boot performance level) and no
                    # compute API, and Chrome's VA-API fails on its render node.
                    # Reporting enabled=true with no reason read as a spare GPU.
                    "usable_for_offload": False,
                    "reason": ("bound to %s, but nouveau offers no reclocking or compute API "
                               "for this part, and VA-API video decode fails on it - there is "
                               "no workload it can take off the CPU" % drv) if bound else (
                        "no driver bound: nouveau is blacklisted and kernel lockdown "
                        "blocks the proprietary module, so no utilisation, temperature "
                        "or VRAM telemetry exists for this device"
                    ),
                })
                break
        except OSError:
            pass
    out["discrete"] = dict(static) if static else None
    return out


def collect_processes(prev: dict | None, dt: float) -> tuple[dict, dict]:
    """Top processes by RSS and by CPU, from /proc/[pid]/stat deltas.

    One read per PID gets both CPU jiffies and RSS pages, so this is a single
    pass. PIDs come and go between samples, so a process with no previous
    sample simply has no CPU figure rather than a bogus one computed against
    process start.
    """
    raw: dict = {}
    prev_raw = prev or {}
    procs = []

    try:
        entries = os.listdir("/proc")
    except OSError:
        return {}, raw

    for entry in entries:
        if not entry.isdigit():
            continue
        data = read_text(f"/proc/{entry}/stat")
        if not data:
            continue
        # comm is arbitrary bytes wrapped in parentheses and may itself contain
        # both spaces and ')', so the ONLY safe split is at the LAST ')'.
        lp, rp = data.find("("), data.rfind(")")
        if lp < 0 or rp < 0:
            continue
        comm = data[lp + 1:rp]
        rest = data[rp + 2:].split()
        if len(rest) < 22:
            continue
        try:
            pid = int(entry)
            state = rest[0]
            utime, stime = int(rest[11]), int(rest[12])
            num_threads = int(rest[17])
            rss_pages = int(rest[21])
        except (ValueError, IndexError):
            continue

        jiffies = utime + stime
        raw[pid] = jiffies
        before = prev_raw.get(pid)
        cpu_pct = None
        if before is not None and dt > 0:
            delta = jiffies - before
            if delta >= 0:
                # Percent of ONE core; can exceed 100 for a multithreaded
                # process, which is intentional and matches top's default.
                cpu_pct = round(100.0 * (delta / CLK_TCK) / dt, 1)
        procs.append({
            "pid": pid,
            "name": comm,
            "state": state,
            "threads": num_threads,
            "rss_mb": round(rss_pages * PAGE_SIZE / 1048576.0, 1),
            "cpu_pct": cpu_pct,
        })

    by_rss = sorted(procs, key=lambda p: p["rss_mb"], reverse=True)[:TOP_N_PROCESSES]
    by_cpu = sorted(procs, key=lambda p: p["cpu_pct"] or 0.0, reverse=True)[:TOP_N_PROCESSES]
    return {
        "count": len(procs),
        "by_rss": by_rss,
        "by_cpu": [p for p in by_cpu if (p["cpu_pct"] or 0) > 0.0],
    }, raw


# ---------------------------------------------------------------------------
# Panel plugins
#
# Contract (exact - other agents write against this):
#     def state()   -> dict                              # this panel's slice
#     def actions() -> dict[str, callable(params)->dict] # invocable actions
#
# Panels are third-party code in-process, so every crossing into them is
# guarded: a panel that raises on import, on state(), or on an action is
# recorded and skipped. It must never take the server down.
# ---------------------------------------------------------------------------


class PanelSlot:
    """One loaded panel plus the bookkeeping needed to keep it from hurting us."""

    __slots__ = ("name", "module", "result", "error", "cost_ms", "interval_s",
                 "last_run", "runs", "thread", "wake")

    def __init__(self, name: str, module: object) -> None:
        self.name = name
        self.module = module
        self.result: dict = {}
        self.error: str | None = None
        self.cost_ms: float | None = None
        self.interval_s: float = PANEL_MIN_INTERVAL
        self.last_run: float | None = None
        self.runs = 0
        self.thread: threading.Thread | None = None
        self.wake = threading.Event()


class PanelRegistry:
    """Discovers, isolates, and RATE-LIMITS panel modules.

    Panels are written by other agents and are free to be slow: one measured
    here spends 154 ms per call shelling out to nmcli. Calling that from the
    sampler tick would put panel work at ~72% of a core and destroy the 4 Hz
    cadence, so panels do NOT run on the sampler thread at all.

    Instead each panel gets its own daemon thread which refreshes its state on
    an interval derived from that panel's own measured cost, holding it to a
    fixed duty cycle of one core. A cheap panel refreshes near real time; an
    expensive one refreshes rarely. Consequences that matter:

      * the telemetry cadence is immune to panel latency,
      * a panel that hangs forever stalls only itself, because the threads are
        per-panel rather than a shared loop,
      * the sampler only ever copies an already-computed dict.

    Staleness is therefore real and is reported: every panel's age, cost and
    interval are published so the frontend can show it rather than guess.
    """

    # Set by main() to the sampler's is_idle, so panels can back off when
    # nobody is watching. Left None in --selftest, where nothing is idle.
    idle_hint = None

    def __init__(self, directory: str, threaded: bool = False) -> None:
        self.directory = directory
        self.slots: dict[str, PanelSlot] = {}
        self.errors: dict[str, str] = {}
        self.threaded = threaded
        self._stop = threading.Event()
        # Which panel the UI says is on screen, and a lock for it: set_focus
        # runs on an HTTP thread while every panel worker reads it.
        self.focus: str | None = None
        self._lock = threading.Lock()
        self.load()

    # -- discovery --------------------------------------------------------

    @property
    def panels(self) -> dict[str, object]:
        return {n: s.module for n, s in self.slots.items()}

    def load(self) -> None:
        for slot in self.slots.values():
            slot.wake.set()
        self.slots.clear()
        self.errors.clear()
        try:
            names = sorted(
                f for f in os.listdir(self.directory)
                if f.startswith("panel_") and f.endswith(".py")
            )
        except OSError as exc:
            self.errors["_discovery"] = str(exc)
            return

        for filename in names:
            panel_name = filename[len("panel_"):-len(".py")]
            path = os.path.join(self.directory, filename)
            try:
                spec = importlib.util.spec_from_file_location(f"cortex_panel_{panel_name}", path)
                if spec is None or spec.loader is None:
                    raise ImportError("no loader")
                module = importlib.util.module_from_spec(spec)
                # Registered before exec so a panel that inspects sys.modules
                # during import sees a consistent view.
                sys.modules[spec.name] = module
                spec.loader.exec_module(module)
            except BaseException as exc:
                # BaseException, not Exception: a panel raising SystemExit or
                # blowing the recursion limit at import time must still not
                # abort discovery of the panels after it.
                self.errors[panel_name] = f"import failed: {type(exc).__name__}: {exc}"
                log(f"panel {panel_name!r} failed to import: {type(exc).__name__}: {exc}")
                continue
            if not hasattr(module, "state") and not hasattr(module, "actions"):
                self.errors[panel_name] = "module exposes neither state() nor actions()"
                continue
            self.slots[panel_name] = PanelSlot(panel_name, module)
            log(f"panel {panel_name!r} loaded")

        if self.threaded:
            self.start_workers()

    # -- execution --------------------------------------------------------

    def set_focus(self, name: str | None) -> bool:
        """The UI says which panel is on screen. Unknown names are ignored
        rather than rejected: the shell may name a panel that has no backend
        (Overview, Machine), and that is a legitimate 'nothing is focused'."""
        with self._lock:
            new = name if name in self.slots else None
            if new == self.focus:
                return new is not None
            self.focus = new
            slots = list(self.slots.values())
        # Wake the newly focused panel so switching to it does not wait out the
        # slow cadence it was on a moment ago.
        for sl in slots:
            if sl.name == new:
                sl.wake.set()
        return new is not None

    def _share_for(self, slot: PanelSlot, n: int) -> float:
        """This panel's slice of the duty budget."""
        if self.focus is None or n <= 1:
            return PANEL_TOTAL_DUTY / max(1, n)
        if slot.name == self.focus:
            return PANEL_FOCUS_DUTY
        # The other thirteen share the original budget between them, so the
        # total this registry can spend is PANEL_FOCUS_DUTY + PANEL_TOTAL_DUTY:
        # 2.5% of one core with a panel open, 0.5% with none.
        return PANEL_TOTAL_DUTY / max(1, n - 1)

    def _run_once(self, slot: PanelSlot) -> None:
        """Call one panel's state(), timing it and absorbing anything it throws."""
        fn = getattr(slot.module, "state", None)
        if fn is None:
            return
        t0 = time.monotonic()
        try:
            value = fn()
            slot.result = value if isinstance(value, dict) else {"value": value}
            slot.error = None
        except BaseException as exc:
            slot.error = f"state() raised: {type(exc).__name__}: {exc}"
        cost = (time.monotonic() - t0) * 1000.0
        # THE FIRST CALL NEVER SETS THE INTERVAL.
        #
        # A panel's first call is its coldest: imports settle, sysfs trees are
        # walked for the first time, and nothing it reads is in page cache on a
        # machine whose root is a USB stick. Measured here, the tasks panel cost
        # 124 ms cold against 9 ms warm - and that one sample pinned it at the
        # 300 s maximum. Because its per-process CPU is a DELTA between two
        # samples, the second sample was then five minutes away and the process
        # table rendered empty the whole time. A cold sample is the least
        # representative number a panel will ever produce, so it seeds the
        # estimate and nothing else.
        if slot.cost_ms is None:
            slot.cost_ms = cost
            slot.last_run = time.monotonic()
            slot.runs += 1
            slot.interval_s = PANEL_MIN_INTERVAL
            return
        # Back off slowly, recover quickly. One unlucky call should not exile a
        # cheap panel, but a panel that got cheap again should not have to serve
        # a long sentence for it either - and with intervals up to 300 s, a
        # symmetric filter takes tens of minutes to climb back.
        w = 0.7 if cost > slot.cost_ms else 0.3
        slot.cost_ms = w * slot.cost_ms + (1.0 - w) * cost
        slot.last_run = time.monotonic()
        slot.runs += 1
        # Hold all panels together to PANEL_TOTAL_DUTY of one core: each gets an
        # equal share, so a call costing c seconds may repeat every c/share s.
        n = len(self.slots)
        share = self._share_for(slot, n)
        target = (slot.cost_ms / 1000.0) / share
        if slot.name == self.focus:
            # A watched panel is held to a ceiling as well as a floor. Its cost
            # is what it is; if a panel is too expensive to be current, that is
            # a fact about the panel and it should show as a slow refresh, not
            # be hidden by spending an unbounded share of the core.
            lo, hi = PANEL_FOCUS_MIN_S, PANEL_MAX_INTERVAL
        elif slot.name in PANEL_ALWAYS_VISIBLE:
            lo, hi = PANEL_MIN_INTERVAL, PANEL_VISIBLE_MAX_S
        else:
            lo, hi = PANEL_MIN_INTERVAL, PANEL_BG_MAX_S
        slot.interval_s = round(max(lo, min(hi, target)), 2)

    def _worker(self, slot: PanelSlot, stop: threading.Event) -> None:
        # stop is passed in, not read from self, so that reloading the registry
        # (which installs a new Event) reliably retires THIS generation of
        # threads instead of orphaning them against an event nobody will set.
        while not stop.is_set():
            self._run_once(slot)
            wait_s = slot.interval_s
            try:
                if self.idle_hint is not None and self.idle_hint():
                    wait_s *= PANEL_IDLE_FACTOR
            except BaseException:
                pass
            # wake is set by refresh(); it lets an operator-triggered refresh
            # jump the queue without shortening the duty cycle.
            slot.wake.wait(wait_s)
            slot.wake.clear()

    def start_workers(self) -> None:
        self.threaded = True
        for slot in self.slots.values():
            if getattr(slot.module, "state", None) is None:
                continue
            slot.thread = threading.Thread(
                target=self._worker, args=(slot, self._stop),
                name=f"cortex-panel-{slot.name}", daemon=True)
            slot.thread.start()

    def sync_refresh_all(self) -> None:
        """Refresh every panel inline. Used by --selftest and --once."""
        for slot in self.slots.values():
            self._run_once(slot)

    def refresh(self, name: str) -> bool:
        slot = self.slots.get(name)
        if slot is None:
            return False
        if self.threaded and slot.thread is not None:
            slot.wake.set()
        else:
            self._run_once(slot)
        return True

    def stop(self) -> None:
        self._stop.set()
        for slot in self.slots.values():
            slot.wake.set()

    # -- publication ------------------------------------------------------

    def states(self) -> tuple[dict, dict, dict]:
        """Cached panel state, its errors, and freshness metadata.

        This is called from the sampler tick and must stay O(panels) dict
        copies - no panel code runs here.
        """
        now = time.monotonic()
        out, errors, meta = {}, {}, {}
        for name, slot in self.slots.items():
            if getattr(slot.module, "state", None) is None:
                continue
            out[name] = slot.result
            if slot.error:
                errors[name] = slot.error
            meta[name] = {
                "age_s": round(now - slot.last_run, 2) if slot.last_run else None,
                "cost_ms": round(slot.cost_ms, 2) if slot.cost_ms is not None else None,
                "interval_s": slot.interval_s,
                "runs": slot.runs,
                "stale": bool(slot.last_run and (now - slot.last_run) > slot.interval_s * 2),
            }
        return out, errors, meta

    def dispatch(self, panel: str, action: str, params: dict) -> tuple[int, dict]:
        if panel == "cortex":
            return self._core_action(action, params)
        slot = self.slots.get(panel)
        if slot is None:
            return 404, {"ok": False, "error": f"no such panel: {panel}",
                         "available": sorted(self.slots) + ["cortex"]}
        fn = getattr(slot.module, "actions", None)
        if fn is None:
            return 404, {"ok": False, "error": f"panel {panel} exposes no actions()"}
        try:
            table = fn() or {}
        except BaseException as exc:
            return 500, {"ok": False, "error": f"actions() raised: {type(exc).__name__}: {exc}"}
        handler = table.get(action)
        if handler is None:
            return 404, {"ok": False, "error": f"no such action: {action}",
                         "available": sorted(table)}
        try:
            result = handler(params)
        except BaseException as exc:
            log(f"action {panel}.{action} raised:\n{traceback.format_exc()}")
            return 500, {"ok": False, "error": f"{type(exc).__name__}: {exc}"}
        # An action almost always changes what the panel would report, so pull
        # its state forward instead of leaving the UI stale until the next tick.
        self.refresh(panel)
        return 200, {"ok": True, "panel": panel, "action": action, "result": result}

    def _core_action(self, action: str, params: dict) -> tuple[int, dict]:
        """Built-in panel so the frontend can manage staleness and reloads."""
        if action == "refresh_panel":
            name = params.get("panel")
            if not isinstance(name, str) or not self.refresh(name):
                return 404, {"ok": False, "error": f"no such panel: {name}"}
            return 200, {"ok": True, "result": {"refreshed": name}}
        if action == "reload_panels":
            self.stop()                      # retire the current generation
            self._stop = threading.Event()   # load() starts the new one
            self.load()
            return 200, {"ok": True, "result": {"loaded": sorted(self.slots), "errors": self.errors}}
        if action == "list_panels":
            return 200, {"ok": True, "result": self.manifest()}
        return 404, {"ok": False, "error": f"no such action: {action}",
                     "available": ["refresh_panel", "reload_panels", "list_panels"]}

    def manifest(self) -> dict:
        out = {}
        for name, slot in self.slots.items():
            actions = []
            fn = getattr(slot.module, "actions", None)
            if fn is not None:
                try:
                    actions = sorted((fn() or {}).keys())
                except BaseException as exc:
                    self.errors[name] = f"actions() raised: {type(exc).__name__}: {exc}"
            doc = (slot.module.__doc__ or "").strip()
            out[name] = {
                "actions": actions,
                "has_state": hasattr(slot.module, "state"),
                "cost_ms": round(slot.cost_ms, 2) if slot.cost_ms is not None else None,
                "interval_s": slot.interval_s,
                "doc": doc.splitlines()[0] if doc else None,
            }
        out["cortex"] = {
            "actions": ["list_panels", "refresh_panel", "reload_panels"],
            "has_state": False, "cost_ms": None, "interval_s": None,
            "doc": "built-in: panel management",
        }
        return out


# ---------------------------------------------------------------------------
# Sampler
# ---------------------------------------------------------------------------


def log(msg: str) -> None:
    print(f"[cortex {time.strftime('%H:%M:%S')}] {msg}", file=sys.stderr, flush=True)


class Sampler(threading.Thread):
    """Fixed-cadence telemetry thread.

    Publishes an immutable snapshot; readers take a reference under a lock and
    never hold it while serialising. The cadence is corrected against a
    monotonic deadline so a slow tick does not make every later tick late.
    """

    daemon = True

    def __init__(self, panels: PanelRegistry, interval: float = SAMPLE_INTERVAL) -> None:
        super().__init__(name="cortex-sampler")
        self._active_interval = interval
        self.panels = panels
        self._lock = threading.Lock()
        self._snapshot: dict = {"ts": time.time(), "seq": 0, "warming_up": True}
        # The payload is serialised ONCE per sample here, not once per client.
        # SSE at 4 Hz with several subscribers would otherwise repeat a ~40 KB
        # json.dumps for every subscriber on every tick, which dominated this
        # process's CPU time in measurement.
        self._snapshot_json: bytes = b"{}"
        # Delta frames. MEASURED on this machine: the full snapshot is ~211 KB
        # across 16 panels, and 146.8 KB of it (70%) does not change between
        # ticks - one measured 2.5 s interval changed 1.8 KB, or 1%. Resending
        # all of it at the sample cadence is what made the dashboard's Chrome
        # processes the largest single CPU consumer on this machine (68% of one
        # core), because the browser must parse every byte to update the ONE
        # panel it is displaying.
        #
        # These blobs are shared across subscribers exactly like _snapshot_json,
        # so the "serialise once per tick, not once per client" property that
        # the comment above is about is preserved.
        self._panel_json: dict = {}          # panel name -> last serialised bytes
        self._delta_json: bytes = b""        # changed panels only, this tick
        self._delta_base: int = -1           # the seq this delta applies TO
        self._raw: dict = {}
        self._static_cache: dict = {"storage": {}, "network": {}, "gpu": {},
                                    "cpu": {}, "power": {}}
        self._stop = threading.Event()
        self._tick = 0
        self._last_mono: float | None = None
        # Processes are sampled on the slow tier, so their CPU% must be divided
        # by the real elapsed time since the LAST process sample, not by the
        # tick interval and not by an assumed multiple of it.
        self._last_proc_mono: float | None = None
        self._last_slow_mono: float | None = None
        # Adaptive cadence bookkeeping: subscribers are live SSE clients, and
        # active_until is bumped by any other API request.
        self._subscribers = 0
        self._active_until = 0.0
        self._json_dirty = True
        # Condition lets SSE clients wake on a new sample instead of polling.
        self._new_sample = threading.Condition()

    def stop(self) -> None:
        self._stop.set()

    @property
    def snapshot(self) -> dict:
        with self._lock:
            return self._snapshot

    @property
    def snapshot_json(self) -> bytes:
        """Serialise on demand if nobody was streaming when the sample landed."""
        with self._lock:
            if self._json_dirty:
                self._snapshot_json = json.dumps(
                    self._snapshot, allow_nan=False, default=str).encode()
                self._json_dirty = False
            return self._snapshot_json

    def is_idle(self) -> bool:
        """True when no SSE client is attached and no request arrived recently."""
        return self._subscribers == 0 and time.monotonic() >= self._active_until

    @property
    def interval(self) -> float:
        """Full rate while anyone is watching, slow rate when nobody is."""
        if not self.is_idle():
            return self._active_interval
        return max(self._active_interval, 1.0 / IDLE_HZ)

    @property
    def slow_interval(self) -> float:
        return SLOW_INTERVAL_IDLE if self.is_idle() else SLOW_INTERVAL

    def mark_active(self) -> None:
        self._active_until = time.monotonic() + IDLE_AFTER_S

    def subscribe(self) -> None:
        with self._lock:
            self._subscribers += 1

    def unsubscribe(self) -> None:
        with self._lock:
            self._subscribers = max(0, self._subscribers - 1)

    def publish(self, snap: dict) -> None:
        # Only pay for JSON when a stream is actually consuming it. At true idle
        # (no clients) this ~90 KB dump would otherwise burn ~0.4% of a core
        # rendering a payload nobody reads.
        blob = None
        delta_blob = None
        delta_base = -1
        if self._subscribers > 0:
            blob = json.dumps(snap, allow_nan=False, default=str).encode()
            # Serialise each panel once and keep it, so "did this change" is a
            # bytes comparison rather than a deep structural diff. The total
            # dump work is about the same as the single dump above; the win is
            # entirely on the client, which is where the cost actually was.
            panels = snap.get("panels") or {}
            fresh = {}
            changed = {}
            for name, val in panels.items():
                try:
                    enc = json.dumps(val, allow_nan=False, default=str,
                                     sort_keys=True).encode()
                except (TypeError, ValueError):
                    enc = None          # unserialisable: force it into the delta
                fresh[name] = enc
                if enc is None or self._panel_json.get(name) != enc:
                    changed[name] = val
            # A panel that disappeared must be named, or the client keeps
            # rendering a stale one forever.
            dropped = [n for n in self._panel_json if n not in fresh]
            with self._lock:
                delta_base = self._snapshot.get("seq", -1)
            frame = {k: v for k, v in snap.items() if k != "panels"}
            frame["panels"] = changed
            if dropped:
                frame["dropped"] = dropped
            frame["delta"] = True
            frame["base_seq"] = delta_base
            delta_blob = json.dumps(frame, allow_nan=False, default=str).encode()
            self._panel_json = fresh
        with self._lock:
            self._snapshot = snap
            if blob is None:
                self._json_dirty = True
                self._delta_json = b""
                self._delta_base = -1
            else:
                self._snapshot_json = blob
                self._json_dirty = False
                self._delta_json = delta_blob or b""
                self._delta_base = delta_base
        with self._new_sample:
            self._new_sample.notify_all()

    def wait_for_frame(self, timeout: float = 5.0):
        """(seq, full_blob, delta_blob, delta_base).

        delta_blob is only usable by a client whose last seq == delta_base;
        anyone else - a fresh connection, or one that missed a tick - takes the
        full blob. That check is the whole correctness argument for this: a
        client can never silently apply a delta to the wrong base.
        """
        with self._new_sample:
            self._new_sample.wait(timeout)
        with self._lock:
            seq = self._snapshot.get("seq", 0)
            if self._json_dirty:
                self._snapshot_json = json.dumps(
                    self._snapshot, allow_nan=False, default=str).encode()
                self._json_dirty = False
                # No delta was built for this tick (nobody was subscribed when
                # it was published), so force a full frame.
                self._delta_json = b""
                self._delta_base = -1
            return (seq, self._snapshot_json, self._delta_json, self._delta_base)

    def wait_for_json(self, timeout: float = 5.0) -> tuple[int, bytes]:
        with self._new_sample:
            self._new_sample.wait(timeout)
        with self._lock:
            seq = self._snapshot.get("seq", 0)
            if self._json_dirty:
                self._snapshot_json = json.dumps(
                    self._snapshot, allow_nan=False, default=str).encode()
                self._json_dirty = False
            return seq, self._snapshot_json

    def run(self) -> None:
        deadline = time.monotonic()
        while not self._stop.is_set():
            try:
                snap = self.sample_once()
            except BaseException:
                # The sampler thread dying would silently freeze all telemetry
                # while the server kept serving a stale snapshot, so nothing is
                # allowed to escape here.
                log(f"sampler tick failed:\n{traceback.format_exc()}")
                snap = None
            if snap is not None:
                self.publish(snap)

            deadline += self.interval
            sleep_for = deadline - time.monotonic()
            if sleep_for < 0:
                # Fell behind (heavy load); resync rather than spin trying to
                # catch up on ticks whose data is already stale.
                deadline = time.monotonic()
                sleep_for = 0
            self._stop.wait(sleep_for)

    def sample_once(self) -> dict:
        now_mono = time.monotonic()
        dt = (now_mono - self._last_mono) if self._last_mono is not None else 0.0
        self._last_mono = now_mono
        self._tick += 1
        slow = (self._last_slow_mono is None
                or (now_mono - self._last_slow_mono) >= self.slow_interval)
        if slow:
            self._last_slow_mono = now_mono

        raw, errors = {}, {}
        out: dict = {
            "ts": time.time(),
            "mono": round(now_mono, 3),
            "seq": self._tick,
            "interval_s": round(dt, 4),
            "cadence_hz": round(1.0 / self.interval, 2),
            "idle": self.is_idle(),
            "subscribers": self._subscribers,
        }

        def run_collector(key, fn, stateful=False):
            """Fault-isolate one collector: its failure is a key, not a 500."""
            try:
                if stateful:
                    value, rawval = fn()
                    raw[key] = rawval
                else:
                    value = fn()
                return value
            except BaseException as exc:
                errors[key] = f"{type(exc).__name__}: {exc}"
                log(f"collector {key} failed: {exc}")
                return None

        prev = self._raw
        out["cpu"] = run_collector(
            "cpu", lambda: collect_cpu(prev.get("cpu"), dt, slow, self._static_cache["cpu"]), True)
        out["thermal"] = run_collector("thermal", collect_thermal)
        out["memory"] = run_collector("memory", collect_memory)
        out["storage"] = run_collector(
            "storage",
            lambda: collect_storage(prev.get("storage"), dt, slow, self._static_cache["storage"]),
            True)
        out["network"] = run_collector(
            "network",
            lambda: collect_network(prev.get("network"), dt, slow, self._static_cache["network"]),
            True)

        # Slow-tier collectors keep their previous value between refreshes so
        # the payload shape never changes under the frontend.
        if slow or "battery" not in self._snapshot:
            out["battery"] = run_collector("battery", collect_battery)
            out["gpu"] = run_collector("gpu", lambda: collect_gpu(slow, self._static_cache["gpu"]))
        else:
            out["battery"] = self._snapshot.get("battery")
            out["gpu"] = self._snapshot.get("gpu")

        # Power needs the battery reading for its discharge fallback.
        out["power"] = run_collector(
            "power",
            lambda: collect_power(prev.get("power"), dt, out.get("battery"),
                                  slow, self._static_cache["power"]), True)

        if slow or "processes" not in self._snapshot:
            proc_dt = (now_mono - self._last_proc_mono) if self._last_proc_mono else 0.0
            self._last_proc_mono = now_mono
            out["processes"] = run_collector(
                "processes", lambda: collect_processes(prev.get("processes"), proc_dt), True)
        else:
            out["processes"] = self._snapshot.get("processes")
            raw["processes"] = prev.get("processes")

        panel_states, panel_errors, panel_meta = self.panels.states()
        out["panels"] = panel_states
        out["panels_meta"] = panel_meta
        if panel_errors:
            errors.update({f"panel:{k}": v for k, v in panel_errors.items()})
        if self.panels.errors:
            errors.update({f"panel:{k}": v for k, v in self.panels.errors.items()})

        out["errors"] = errors
        out["uptime_s"] = round(float((read_text("/proc/uptime") or "0").split()[0]), 1)
        self._raw = {**self._raw, **raw}
        out["sample_ms"] = round((time.monotonic() - now_mono) * 1000.0, 2)
        return out


# ---------------------------------------------------------------------------
# HTTP / SSE
# ---------------------------------------------------------------------------

SAMPLER: Sampler | None = None
PANELS: PanelRegistry | None = None


# ---------------------------------------------------------------------------
# Static files.
#
# The core answers /api/*; the UI has to be served from somewhere too, and a
# second server would mean a second origin, which the Origin check would then
# have to allow - defeating the point of it. So it serves ../web itself.
#
# The path guard is the whole of the security here: every request is resolved
# to a real path and checked to be INSIDE the web root, so "/../../etc/shadow"
# and a symlink out of the tree both fail. Only regular files are served.
# ---------------------------------------------------------------------------
WEB_ROOT = os.path.realpath(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                         "..", "web"))
_MIME = {
    ".html": "text/html; charset=utf-8",
    # text/javascript, NOT application/javascript: Chrome refuses an ES module
    # served with the wrong type and the error names no cause.
    ".js": "text/javascript; charset=utf-8",
    ".mjs": "text/javascript; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".json": "application/json; charset=utf-8",
    ".png": "image/png", ".jpg": "image/jpeg", ".jpeg": "image/jpeg",
    ".svg": "image/svg+xml", ".ico": "image/x-icon",
    ".woff2": "font/woff2", ".glsl": "text/plain; charset=utf-8",
}


def resolve_static(url_path):
    """-> (absolute path, mime) or (None, None). Never escapes WEB_ROOT."""
    rel = url_path.lstrip("/")
    if not rel or rel.endswith("/"):
        rel = (rel + "index.html") if rel else "index.html"
    candidate = os.path.realpath(os.path.join(WEB_ROOT, rel))
    try:
        # commonpath, not startswith: "/web-evil" starts with "/web".
        if os.path.commonpath([candidate, WEB_ROOT]) != WEB_ROOT:
            return None, None
    except ValueError:
        return None, None
    if not os.path.isfile(candidate):
        return None, None
    return candidate, _MIME.get(os.path.splitext(candidate)[1].lower(),
                                "application/octet-stream")



class CortexHandler(http.server.BaseHTTPRequestHandler):
    server_version = "FPMSCortex/1.0"
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt, *args):
        pass   # a per-request line at 4 Hz is noise, and writing it costs I/O

    # -- helpers ----------------------------------------------------------

    def _send_bytes(self, code: int, body: bytes) -> None:
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def _send_json(self, code: int, payload: dict) -> None:
        body = json.dumps(payload, allow_nan=False, default=str).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        # This server is localhost-only and unauthenticated, so it must not be
        # readable cross-origin by a page the browser happens to have open.
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def _origin_ok(self) -> bool:
        """Reject cross-origin requests.

        The bind is 127.0.0.1, but that alone does not stop a malicious page on
        venue wifi from having the BROWSER issue requests to localhost. Any
        request carrying a foreign Origin is refused, and Host is pinned to a
        loopback name to blunt DNS-rebinding.
        """
        host = (self.headers.get("Host") or "").split(":")[0]
        if host not in ("127.0.0.1", "localhost", "[::1]", "::1", ""):
            return False
        origin = self.headers.get("Origin")
        if origin is None:
            return True     # same-origin GET / curl
        return any(origin.startswith(f"http://{h}") for h in ("127.0.0.1:", "localhost:"))

    # -- routes -----------------------------------------------------------

    def do_GET(self):
        if not self._origin_ok():
            self._send_json(403, {"ok": False, "error": "cross-origin request refused"})
            return
        path = self.path.split("?")[0].rstrip("/") or "/"
        SAMPLER.mark_active()
        if path == "/api/state":
            self._send_bytes(200, SAMPLER.snapshot_json)
        elif path == "/api/stream":
            self._stream()
        elif path == "/api/tcore/frame":
            self._send_tcore_frame()
        elif path == "/api/file":
            self._send_wallpaper()
        elif path == "/api/focus":
            # The UI telling the backend which panel is on screen, so that one
            # gets the refresh budget and the other thirteen stop spending the
            # core on numbers nobody can see. A hint, not a command: an unknown
            # name means "nothing focused" and restores the even split, which
            # is exactly what should happen on Overview or the 3D model.
            q = urllib.parse.parse_qs(urllib.parse.urlparse(self.path).query)
            want = (q.get("panel") or [""])[0].strip() or None
            known = PANELS.set_focus(want)
            self._send_json(200, {"ok": True, "focus": PANELS.focus,
                                  "requested": want, "known": known})
        elif path == "/api/panels":
            self._send_json(200, {"panels": PANELS.manifest(), "errors": PANELS.errors})
        elif path in ("/api", "/api/health"):
            snap = SAMPLER.snapshot
            self._send_json(200, {
                "ok": True, "service": "fpms-cortex-core",
                "seq": snap.get("seq"), "ts": snap.get("ts"),
                "sample_ms": snap.get("sample_ms"),
                "cadence_hz": snap.get("cadence_hz"),
                "idle": snap.get("idle"),
                "endpoints": ["/api/state", "/api/stream", "/api/action",
                              "/api/panels", "/api/focus", "/api/file",
                              "/api/tcore/frame"],
                "panels": sorted(PANELS.panels),
            })
        else:
            fpath, mime = resolve_static(self.path.split("?")[0])
            if fpath:
                try:
                    with open(fpath, "rb") as fh:
                        body = fh.read()
                except OSError as exc:
                    self._send_json(500, {"ok": False, "error": str(exc)})
                    return
                self.send_response(200)
                self.send_header("Content-Type", mime)
                self.send_header("Content-Length", str(len(body)))
                # Edited in place during development; a cached module is a
                # change that appears not to have happened.
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    self.wfile.write(body)
                except (BrokenPipeError, ConnectionResetError):
                    pass
                return
            self._send_json(404, {"ok": False, "error": "not found", "path": path})

    # One plane of the storage-resident field, raw, for the browser to upload
    # as a WebGL texture.
    #
    # WHY THIS EXISTS. The background shader computes fbm noise per pixel per
    # frame on the GPU. The engine has already computed that field once and
    # holds it in locked RAM, so the shader can sample a texture instead of
    # doing the arithmetic - and the interpolation between phases, which costs
    # ~65 ms on the CPU, is free on the GPU.
    #
    # Raw bytes, not PNG: the browser wants a LUMINANCE texture and encoding a
    # PNG here only to decode it there would spend more time than the shader
    # saves. Content-Length is exact so the fetch can be a plain arrayBuffer.
    _TCORE = None
    _TCORE_ERR = ""

    def _tcore(self):
        cls = type(self)
        if cls._TCORE is None and not cls._TCORE_ERR:
            try:
                sys.path.insert(0, "/usr/local/lib/fpms")
                import fpms_tcore as tc
                cls._TCORE = (tc, tc.TCore())
            except BaseException as exc:
                cls._TCORE_ERR = "%s: %s" % (type(exc).__name__, exc)
        return cls._TCORE

    def _send_tcore_frame(self):
        got = self._tcore()
        if got is None:
            self._send_json(503, {"ok": False,
                                  "error": "storage engine unavailable: %s"
                                           % type(self)._TCORE_ERR})
            return
        tc, core = got
        q = urllib.parse.parse_qs(urllib.parse.urlparse(self.path).query)
        try:
            phase = int((q.get("phase") or ["0"])[0])
        except ValueError:
            self._send_json(400, {"ok": False, "error": "phase must be an integer"})
            return
        try:
            buf = core.frame_table(phase % core.phases)
        except BaseException as exc:
            self._send_json(500, {"ok": False, "error": str(exc)})
            return
        self.send_response(200)
        self.send_header("Content-Type", "application/octet-stream")
        self.send_header("Content-Length", str(len(buf)))
        self.send_header("X-FPMS-Width", str(tc.RENDER_W))
        self.send_header("X-FPMS-Height", str(tc.RENDER_H))
        self.send_header("X-FPMS-Phases", str(core.phases))
        # Planes never change for a given kernel, so they cache hard. Switching
        # kernels changes the data behind the same URL, hence the short max-age
        # rather than immutable.
        self.send_header("Cache-Control", "private, max-age=60")
        self.end_headers()
        try:
            self.wfile.write(buf)
        except (BrokenPipeError, ConnectionResetError):
            pass

    # Image bytes for the appearance panel's previews. Without this the panel
    # renders every wallpaper tile as a name and no picture, which is what
    # "some images aren't rendering" was.
    #
    # THE ALLOWLIST IS THE PANEL'S OWN STATE, MATCHED EXACTLY.
    # Not a directory prefix, and not a normalised path compared against a
    # root: this serves a file only if that exact string is one the appearance
    # collector is currently reporting as a wallpaper on this machine. Path
    # traversal has nothing to work with - "../../etc/shadow" is not in the
    # list, and neither is any spelling of it, because nothing is derived from
    # what the caller sent. It is used as a dictionary key and nothing else.
    IMG_TYPES = {".png": "image/png", ".jpg": "image/jpeg", ".jpeg": "image/jpeg",
                 ".webp": "image/webp", ".svg": "image/svg+xml", ".gif": "image/gif"}
    MAX_IMAGE_BYTES = 24 << 20

    def _send_wallpaper(self):
        q = urllib.parse.parse_qs(urllib.parse.urlparse(self.path).query)
        want = (q.get("path") or [""])[0]
        slot = PANELS.slots.get("appearance")
        state = (slot.result if slot else None) or {}
        allowed = {w.get("path"): w for w in (state.get("wallpapers") or [])
                   if isinstance(w, dict) and w.get("readable")}
        entry = allowed.get(want)
        if entry is None:
            self._send_json(404, {
                "ok": False, "error": "not a wallpaper this machine is offering",
                "count": len(allowed)})
            return
        mime = self.IMG_TYPES.get(os.path.splitext(want)[1].lower())
        if mime is None:
            self._send_json(415, {"ok": False, "error": "not an image type"})
            return
        try:
            size = os.path.getsize(want)
            if size > self.MAX_IMAGE_BYTES:
                self._send_json(413, {"ok": False,
                                      "error": "image is %d bytes, cap is %d"
                                               % (size, self.MAX_IMAGE_BYTES)})
                return
            with open(want, "rb") as fh:
                body = fh.read(self.MAX_IMAGE_BYTES + 1)
        except OSError as exc:
            self._send_json(404, {"ok": False, "error": str(exc)})
            return
        self.send_response(200)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(body)))
        # Wallpapers change when someone replaces the file under the same name,
        # so this is revalidated rather than held.
        self.send_header("Cache-Control", "no-cache")
        self.send_header("X-Content-Type-Options", "nosniff")
        # SVG is a document, not just a bitmap: it can carry <script>, and this
        # is served from the app's own origin. Inside an <img> it can never
        # run, but nothing stops someone opening the URL in a tab. A sandbox
        # with no allow-scripts, and a policy that permits no subresources at
        # all, makes that inert without having to drop SVG wallpapers.
        self.send_header("Content-Security-Policy",
                         "default-src 'none'; style-src 'unsafe-inline'; sandbox")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_POST(self):
        if not self._origin_ok():
            self._send_json(403, {"ok": False, "error": "cross-origin request refused"})
            return
        path = self.path.split("?")[0].rstrip("/")
        SAMPLER.mark_active()
        if path != "/api/action":
            self._send_json(404, {"ok": False, "error": "not found"})
            return
        try:
            length = int(self.headers.get("Content-Length") or 0)
        except ValueError:
            length = 0
        if length <= 0 or length > 1_048_576:
            self._send_json(400, {"ok": False, "error": "missing or oversized body"})
            return
        try:
            body = json.loads(self.rfile.read(length))
        except (json.JSONDecodeError, UnicodeDecodeError, OSError) as exc:
            self._send_json(400, {"ok": False, "error": f"bad JSON: {exc}"})
            return
        if not isinstance(body, dict):
            self._send_json(400, {"ok": False, "error": "body must be a JSON object"})
            return
        panel = body.get("panel")
        action = body.get("action")
        params = body.get("params") or {}
        if not isinstance(panel, str) or not isinstance(action, str):
            self._send_json(400, {"ok": False, "error": "panel and action must be strings"})
            return
        if not isinstance(params, dict):
            self._send_json(400, {"ok": False, "error": "params must be an object"})
            return
        code, result = PANELS.dispatch(panel, action, params)
        self._send_json(code, result)

    def _stream(self):
        """Server-Sent Events at the sampler cadence.

        Events are pushed off the sampler's condition variable, so this thread
        does no sampling of its own no matter how many clients connect.
        """
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Connection", "keep-alive")
        self.send_header("X-Accel-Buffering", "no")
        self.end_headers()
        last_seq = -1
        SAMPLER.subscribe()
        try:
            while True:
                seq, blob, delta, base = SAMPLER.wait_for_frame(timeout=5.0)
                if seq == last_seq:
                    # No new sample within the timeout: comment frame keeps the
                    # connection (and any intermediary) from timing it out.
                    self.wfile.write(b": keepalive\n\n")
                    self.wfile.flush()
                    continue
                # Send a delta only when this client is exactly one tick behind
                # and we actually have one. First frame, or any missed tick,
                # falls back to the full snapshot - so a client cannot apply a
                # delta to a base it does not have.
                if delta and base >= 0 and last_seq == base:
                    payload, ev = delta, b"delta"
                else:
                    payload, ev = blob, b"state"
                last_seq = seq
                # Assembled from the shared pre-rendered blob: no per-client
                # serialisation, so extra subscribers are nearly free.
                self.wfile.write(b"id: %d\nevent: " % seq + ev + b"\ndata: "
                                 + payload + b"\n\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass   # client navigated away; normal
        finally:
            SAMPLER.unsubscribe()


class CortexServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True
    # Each SSE client holds a thread for its lifetime; this is a single-user
    # control centre, so a small bound is plenty and caps the damage from a
    # page that reconnects in a loop.
    request_queue_size = 16


# ---------------------------------------------------------------------------
# Selftest
# ---------------------------------------------------------------------------


def selftest() -> int:
    """Verify every collector returns sane values, and print them.

    Two samples are taken with a real gap, because every rate in this file is a
    delta: a single sample cannot tell a working rate collector from a broken
    one. Exit code is the answer - 0 only if all required checks pass.
    """
    print("=" * 72)
    print("FPMS Cortex - collector selftest")
    print("=" * 72)
    print(f"python {sys.version.split()[0]}  cpus={FACTS.cpu_count}  "
          f"CLK_TCK={CLK_TCK}  PAGE={PAGE_SIZE}")
    print(f"cpu: {FACTS.cpu_model}")
    print()

    panels = PanelRegistry(BASE_DIR)
    panels.sync_refresh_all()
    sampler = Sampler(panels)
    sampler.sample_once()                 # prime the counter baselines
    time.sleep(1.0)
    snap = sampler.sample_once()

    failures: list[str] = []
    warnings: list[str] = []

    def check(name: str, ok: bool, detail: str, required: bool = True) -> None:
        if ok:
            mark = "PASS"
        elif required:
            mark = "FAIL"
            failures.append(name)
        else:
            mark = "WARN"
            warnings.append(name)
        print(f"  [{mark}] {name:<22} {detail}")

    cpu = snap.get("cpu") or {}
    print("CPU")
    check("usage_pct", isinstance(cpu.get("usage_pct"), (int, float)) and 0 <= cpu["usage_pct"] <= 100,
          f"{cpu.get('usage_pct')}%")
    check("per_core", len(cpu.get("per_core") or []) == FACTS.cpu_count,
          f"{len(cpu.get('per_core') or [])} cores: " +
          ", ".join(f"{c['usage_pct']}%@{c['freq_mhz']}MHz" for c in (cpu.get("per_core") or [])))
    check("governor", bool(cpu.get("governor")), f"{cpu.get('governor')} ({cpu.get('driver')})")
    check("loadavg", isinstance(cpu.get("loadavg"), dict), str(cpu.get("loadavg")))

    th = snap.get("thermal") or {}
    print("\nTHERMAL")
    check("zones", len(th.get("zones") or []) > 0,
          ", ".join(f"{z['type']}={z['temp_c']}C" for z in (th.get("zones") or [])))
    check("sane range", all(0 < z["temp_c"] < 120 for z in (th.get("zones") or [])),
          f"max={th.get('max_c')}C")
    check("package_c", th.get("package_c") is not None, f"{th.get('package_c')}C", required=False)

    pw = snap.get("power") or {}
    print("\nPOWER")
    check("rapl domains", len(pw.get("domains") or []) > 0,
          ", ".join(d["name"] for d in (pw.get("domains") or [])))
    check("pl1/pl2", pw.get("pl1_w") is not None, f"PL1={pw.get('pl1_w')}W PL2={pw.get('pl2_w')}W "
          f"max={pw.get('pl1_max_w')}W")
    check("live watts", pw.get("watts_available") is True,
          f"{pw.get('watts')}W via {pw.get('watts_source')}" if pw.get("watts_available")
          else pw.get("unavailable_reason", "unavailable"), required=False)

    mem = snap.get("memory") or {}
    print("\nMEMORY")
    check("total/used", bool(mem.get("total_mb")) and mem.get("used_mb") is not None,
          f"{mem.get('used_mb')}/{mem.get('total_mb')} MB used ({mem.get('used_pct')}%), "
          f"avail={mem.get('available_mb')} cached={mem.get('cached_mb')} dirty={mem.get('dirty_mb')}")
    zr = mem.get("zram")
    check("zram", isinstance(zr, dict) and zr.get("ratio") is not None,
          f"orig={zr.get('orig_mb')}MB used={zr.get('mem_used_total_mb')}MB "
          f"ratio={zr.get('ratio')} (naive={zr.get('ratio_naive')}) algo={zr.get('algorithm')}"
          if zr else "absent", required=False)

    st = snap.get("storage") or {}
    print("\nSTORAGE")
    devs = st.get("devices") or []
    check("devices", len(devs) > 0,
          ", ".join(f"{d['name']}({d['scheduler']},rot={d['rotational']},q={d['queue_depth']})" for d in devs))
    check("rates", all(d["read_iops"] is not None for d in devs),
          ", ".join(f"{d['name']}: r={d['read_iops']}iops/{d['read_mb_s']}MB/s "
                    f"w={d['write_iops']}iops/{d['write_mb_s']}MB/s util={d['util_pct']}%" for d in devs))
    check("root_fs", "root_fs" in st, str(st.get("root_fs")))

    net = snap.get("network") or {}
    print("\nNETWORK")
    ifs = net.get("interfaces") or []
    check("interfaces", len(ifs) > 0,
          ", ".join(f"{i['name']}({i['operstate']})" for i in ifs))
    check("rates", all(i["rx_mb_s"] is not None for i in ifs),
          ", ".join(f"{i['name']}: rx={i['rx_mb_s']}MB/s tx={i['tx_mb_s']}MB/s" for i in ifs))
    wifi = net.get("wifi")
    check("wifi", isinstance(wifi, dict),
          f"ssid={wifi.get('ssid')!r} signal={wifi.get('signal_dbm')}dBm "
          f"({wifi.get('signal_pct')}%) quality={wifi.get('link_quality')}" if wifi else "no wireless",
          required=False)

    bat = snap.get("battery")
    print("\nBATTERY")
    check("present", isinstance(bat, dict) and bat.get("percent") is not None,
          f"{bat.get('percent')}% {bat.get('status')} health={bat.get('health_pct')}% "
          f"({bat.get('energy_full_wh')}/{bat.get('energy_design_wh')}Wh) "
          f"cycles={bat.get('cycle_count')} draw={bat.get('power_w')}W" if bat else "absent",
          required=False)

    gpu = snap.get("gpu") or {}
    print("\nGPU")
    intel = gpu.get("intel")
    check("intel i915", isinstance(intel, dict) and intel.get("freq_mhz") is not None,
          f"{intel.get('freq_mhz')}MHz (act={intel.get('freq_act_mhz')}, "
          f"max={intel.get('freq_max_mhz')}, {intel.get('freq_pct_of_max')}% of max)" if intel else "absent")
    disc = gpu.get("discrete")
    check("discrete", isinstance(disc, dict),
          f"{disc.get('vendor')} {disc.get('device_id')} @{disc.get('pci')}: {disc.get('status')}"
          if disc else "none detected", required=False)

    procs = snap.get("processes") or {}
    print("\nPROCESSES")
    check("count", (procs.get("count") or 0) > 10, f"{procs.get('count')} processes")
    top_rss = procs.get("by_rss") or []
    check("by_rss", len(top_rss) > 0,
          ", ".join(f"{p['name']}={p['rss_mb']}MB" for p in top_rss[:5]))
    check("by_cpu", isinstance(procs.get("by_cpu"), list),
          ", ".join(f"{p['name']}={p['cpu_pct']}%" for p in (procs.get("by_cpu") or [])[:5]) or "all idle",
          required=False)

    print("\nPANELS")
    check("registry", isinstance(snap.get("panels"), dict),
          f"{len(panels.slots)} loaded: {sorted(panels.slots) or '(none)'}; "
          f"import errors: {panels.errors or 'none'}", required=False)
    for pname, pmeta in (snap.get("panels_meta") or {}).items():
        # A panel costing more than the tick budget is why panels run on their
        # own threads; surface the derived interval so the cost is visible.
        check(f"  panel {pname}", (snap.get("errors") or {}).get(f"panel:{pname}") is None,
              f"cost={pmeta['cost_ms']}ms -> refresh every {pmeta['interval_s']}s "
              f"({(snap.get('errors') or {}).get('panel:' + pname, 'ok')})",
              required=False)

    print("\nSAMPLER")
    check("sample cost", True, f"one full sample took {snap.get('sample_ms')} ms "
          f"(budget at {SAMPLE_HZ}Hz is {1000/SAMPLE_HZ:.0f} ms)")
    errs = snap.get("errors") or {}
    check("collector errors", not errs, str(errs) if errs else "none")

    print("\n" + "=" * 72)
    if failures:
        print(f"RESULT: FAIL - {len(failures)} required check(s) failed: {failures}")
    else:
        print(f"RESULT: PASS - all required checks passed"
              + (f", {len(warnings)} warning(s): {warnings}" if warnings else ""))
    print("=" * 72)
    return 1 if failures else 0


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------


def main() -> int:
    global SAMPLER, PANELS

    args = sys.argv[1:]
    if "--selftest" in args:
        return selftest()
    if "--help" in args or "-h" in args:
        print(__doc__)
        print(f"usage: {sys.argv[0]} [--selftest] [--port N] [--hz N] [--once]")
        return 0

    port = BIND_PORT
    if "--port" in args:
        try:
            port = int(args[args.index("--port") + 1])
        except (IndexError, ValueError):
            print("--port needs a number", file=sys.stderr)
            return 2
    interval = SAMPLE_INTERVAL
    if "--hz" in args:
        try:
            interval = 1.0 / float(args[args.index("--hz") + 1])
        except (IndexError, ValueError, ZeroDivisionError):
            print("--hz needs a positive number", file=sys.stderr)
            return 2

    # Every tick allocates a few hundred short-lived dicts. Python's generational
    # GC would keep rescanning the interpreter's permanent startup objects along
    # with them, so freeze those out of the collector and let gen0 fill further
    # before each pass. Measured as a small but free reduction in idle cost.
    gc.collect()
    gc.freeze()
    gc.set_threshold(20000, 50, 50)

    PANELS = PanelRegistry(BASE_DIR, threaded=True)
    SAMPLER = Sampler(PANELS, interval=interval)
    PANELS.idle_hint = SAMPLER.is_idle
    SAMPLER.publish(SAMPLER.sample_once())   # first HTTP request gets real data
    SAMPLER.start()

    if "--once" in args:
        PANELS.sync_refresh_all()
        time.sleep(interval * 2)
        print(json.dumps(SAMPLER.snapshot, indent=2, default=str))
        return 0

    try:
        server = CortexServer((BIND_HOST, port), CortexHandler)
    except OSError as exc:
        log(f"cannot bind {BIND_HOST}:{port}: {exc}")
        return 1

    log(f"listening on http://{BIND_HOST}:{port}  "
        f"(sampler {1/interval:.1f} Hz, panels: {sorted(PANELS.panels) or 'none'})")
    try:
        server.serve_forever(poll_interval=0.5)
    except KeyboardInterrupt:
        log("shutting down")
    finally:
        SAMPLER.stop()
        PANELS.stop()
        server.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
