#!/usr/bin/env python3
"""panel_accel - the accelerator units: what is armed, what it costs, what it
is actually worth. READ-ONLY on purpose.

THIS IS THE PANEL YOU OPEN TO SEE WHETHER THE UNITS ARE DOING ANYTHING.

THE STORAGE CPU
---------------
A normal CPU computes f(x). The storage CPU looks it up: the answers were
computed once, quantised to trits, and written to a volume, so evaluating f
becomes addressing rather than arithmetic. Three functions are registered,
3.73 MB of volume between them, and the panel shows which memory tier is
actually answering each one - measured with mincore(), not assumed.

The number that decides whether any of this was a good idea (medians over
20000 queries, measured on this machine):

    function   point query   batched, per answer
    ik2           5960 ns          0.4 ns
    lse64         4770 ns          0.7 ns
    sin1d         4786 ns          0.8 ns

Both columns are shown because the honest story needs both. A point query is
dominated by Python call overhead and is SLOWER than simply computing the
function. Only batched span queries - which amortise the addressing across a
run of adjacent answers - reach sub-nanosecond. The storage CPU is a
throughput device and this panel says so rather than quoting the good column.

WHY THE TIER MATTERS MORE THAN THE ALGORITHM
--------------------------------------------
Root is a USB stick: 202 IOPS cold. Measured on a stand-in device,
    cold 202 IOPS -> warmed 159k -> pinned 182k
and under 4 GB of memory pressure a warmed set lost 74% of its throughput
while a pinned one lost nothing. So "warm" here is not a synonym for "fine" -
it means the kernel is allowed to take it away, and the panel distinguishes
the two states instead of showing a single green light.

fpms-scpud holds the pins, because mlock dies with the process. If that daemon
is not running the tier will read `warm` and the first memory squeeze will
make these lookups cost milliseconds.

MEMORY: 32 GB OF ZRAM ON 11.56 GiB OF RAM
------------------------------------------
Both devices are zstd since 2026-09-14. The earlier lz4-hot / zstd-overflow
tiering was built on guessed ratios, and its zstd tier had never received a
page. Measured on 384 MiB of real pages copied out of the live device, read
back O_DIRECT and verified byte-identical:

    lz4   2.97x   3.5 us/page in        zstd  4.65x   8.4 us/page in

zstd fits 57% more per GiB; its extra 5 us is ~1000x smaller than one random
read from the root stick, which is what evicted file cache costs.

    zram0   8 GiB   zstd   priority 100   ceiling 2.00 GiB
    zram1  24 GiB   zstd   priority  50   ceiling 3.50 GiB

The ceilings are the point. zram stores compressed pages in real RAM, so
32 GB is ADDRESS SPACE, not storage - the panel shows the physical footprint
and the live compression ratio next to the declared size. Without the
mem_limit ceilings this configuration is an OOM machine, and on this box the
OOM killer takes ROS.

`stored` is uncompressed bytes; `physical` is what it really costs. A ratio
column of 0.20x on an empty device is not a compression failure - it is the
4 KiB of bookkeeping on a device holding one page, and it settles once
anything real is in there.

WHERE THE WORK RUNS - CPU, iGPU, RAM, SSD
-----------------------------------------
Added 2026-09-14, when the brief was "less load on the CPU, more on the GPU
and the accelerators". The panel now shows, live:

  gpu      the i915 frequency floor and how busy its render engine is. i915
           only up-clocks near saturation, so with Chrome active it sat at
           300 MHz while 73-75% busy. A 650 MHz floor (fpms-gpu-floor.service)
           halved render-busy time for +0.3-0.6 W; 1050 MHz cost +3.5 W and
           took the package to 14.9 W of its 15 W limit for nothing more.
           Busy % counts only i915 clients this user can read (Chrome's GPU
           process); Xorg runs as root and its share is not included.
  memory   page cache, and the THRASH SIGNALS: swap-in/out and file refaults
           per second. A 3 GiB session ceiling once drove file refaults to
           1,439/s and iowait to 14.9% - program files re-read from the stick
           - while 6.7 GiB sat free. Those rates are shown so that is visible.
  offload  what is actually off the CPU and off the stick right now: ~/.cache
           on the SSD, the APU volume on the SSD, the KV prefix cache, the LPU
           pin - each read from the system, not assumed - and the measured
           before/after of every change. It also lists what was TRIED AND DID
           NOT offload, because a dashboard that only shows wins lies.

COST
----
state() is pure file reads: two mm_stat, /proc/swaps, four cpufreq/thermal
nodes, and two status.json files that other daemons already publish. No
subprocess, no measurement, nothing that blocks. The storage CPU numbers are
NOT measured here - fpms-scpud publishes them and this panel copies the dict.
A panel that benchmarked on every tick would cost more than the units it is
reporting on.
"""
import json
import os
import time

SCPU_STATUS = "/run/fpms-scpu/status.json"
SMOOTH_STATUS = "/run/fpms-smooth/status.json"

# Measured, not computed here. See the docstring and scpu/README.md.
BATCHED_NS = {"ik2": 0.4, "lse64": 0.7, "sin1d": 0.8}
POINT_NS = {"ik2": 5960.6, "lse64": 4770.2, "sin1d": 4786.4}


def _read(path):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return None


def _int(path):
    v = _read(path)
    try:
        return int(v)
    except (TypeError, ValueError):
        return None


def _json(path, max_age=None):
    try:
        with open(path) as f:
            d = json.load(f)
    except (OSError, ValueError):
        return None
    if max_age is not None and time.time() - d.get("ts", 0) > max_age:
        d["stale"] = True
    return d


def _zram():
    """Both tiers, with the physical cost beside the advertised size."""
    used = {}
    txt = _read("/proc/swaps") or ""
    for line in txt.splitlines()[1:]:
        f = line.split()
        if len(f) >= 4:
            used[f[0]] = int(f[3]) * 1024

    out = []
    for d in (0, 1):
        base = "/sys/block/zram%d" % d
        stat = _read(base + "/mm_stat")
        if not stat:
            continue
        f = stat.split()
        if len(f) < 5:
            continue
        orig, compr, mem_used, mem_limit, mem_peak = (int(x) for x in f[:5])
        algo = None
        raw = _read(base + "/comp_algorithm") or ""
        for tok in raw.split():
            if tok.startswith("[") and tok.endswith("]"):
                algo = tok[1:-1]
        disksize = _int(base + "/disksize") or 0
        dev = "/dev/zram%d" % d
        out.append({
            "dev": dev,
            "algo": algo,
            "disksize": disksize,
            "swap_used": used.get(dev),
            "stored": orig,
            "physical": mem_used,
            "peak": mem_peak,
            "limit": mem_limit or None,
            # Guarded: an empty device has mem_used = one bookkeeping page and
            # orig = 4096, which makes a naive ratio read 0.20x and look like a
            # broken compressor.
            "ratio": (orig / mem_used) if mem_used > 0 and orig > mem_used else None,
            "limit_pct": (100.0 * mem_used / mem_limit) if mem_limit else None,
        })
    return out


def _cpu():
    no_turbo = _int("/sys/devices/system/cpu/intel_pstate/no_turbo")
    smax = _int("/sys/devices/system/cpu/cpu0/cpufreq/scaling_max_freq")
    cmax = _int("/sys/devices/system/cpu/cpu0/cpufreq/cpuinfo_max_freq")
    temp = _int("/sys/class/thermal/thermal_zone0/temp")
    return {
        "turbo": (no_turbo == 0) if no_turbo is not None else None,
        "ceiling_mhz": (smax // 1000) if smax else None,
        "silicon_max_mhz": (cmax // 1000) if cmax else None,
        # Both are needed to spot the trap that cost real time here: turbo can
        # be ENABLED while scaling_max_freq is still pinned to base clock, and
        # then nothing goes faster. Showing only "turbo: on" would hide it.
        "capped_below_silicon": (smax is not None and cmax is not None and smax < cmax),
        "temp_c": (temp / 1000.0) if temp else None,
        "throttles": _int("/sys/devices/system/cpu/cpu0/thermal_throttle/"
                          "package_throttle_count"),
        "governor": _read("/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor"),
        "epp": _read("/sys/devices/system/cpu/cpu0/cpufreq/"
                     "energy_performance_preference"),
    }


# Measured on this machine: random 4K O_DIRECT reads of the real 19 GB APU
# volume, alternated between devices with caches dropped before every run so
# ordering drift cancels. NOT computed here - measuring inside state() would
# make the panel the slowest thing on the machine.
MEASURED_IOPS = {
    "sda": {"qd1": 7153, "qd4": 28595, "qd16": 66468},
    "sdb": {"qd1": 2954, "qd4": 3046, "qd16": 3048},
}


def _storage(apu_device):
    """The two tiers, and the one number that explains the gap between them.

    sdb is a Samsung FIT on Bulk-Only Transport: it exposes no UAS interface at
    all (bInterfaceProtocol 50, not 62), so its SCSI queue_depth is 1 and it
    cannot overlap commands. That is a property of the stick, not a setting -
    which is why its IOPS are flat across every queue depth and no scheduler
    or readahead tuning recovers it.
    """
    rows = []
    for dev in ("sda", "sdb"):
        base = "/sys/block/%s" % dev
        if not os.path.isdir(base):
            continue
        rows.append({
            "dev": dev,
            "model": (_read(base + "/device/model") or "").strip() or None,
            "transport": "SATA" if dev == "sda" else "USB (BOT)",
            "queue_depth": _int(base + "/device/queue_depth"),
            "nr_requests": _int(base + "/queue/nr_requests"),
            "iops": MEASURED_IOPS.get(dev),
            "backs_apu": bool(apu_device and dev in apu_device),
        })
    return {
        "devices": rows,
        "apu_device": apu_device,
        # If this is False the APU volume is being served off the queue-depth-1
        # stick again, which is a 22x regression and worth shouting about.
        "apu_on_ssd": bool(apu_device and "sda" in apu_device),
    }


# Measured before/after for every offload made on 2026-09-13/14. Constants,
# not measurements taken here - see the docstring for why.
OFFLOADS_MEASURED = [
    {"what": "border glow colours", "moved_to": "lookup tables (APU principle)",
     "before": "11.0% of a core", "after": "4.6% of a core",
     "how": "8192-entry palette + lamp LUTs; per-frame terms hoisted out of the "
            "per-stop loop. Output within 0.81/255 of the original. A/B twice."},
    {"what": "Chrome rendering", "moved_to": "iGPU at a 650 MHz floor",
     "before": "73-75% render busy @300 MHz", "after": "33-43% @650 MHz",
     "how": "same work in half the GPU time for +0.3-0.6 W GPU power."},
    {"what": "LLM prefill (190 tok)", "moved_to": "KV prefix cache on storage",
     "before": "5.58 s, 10 throttle events", "after": "0.090 s, 0 events",
     "how": "bitllm_kv kvsave/kvrun; 61.9x. Only helps when bitllm runs."},
    {"what": "cold pages", "moved_to": "zram, zstd",
     "before": "lz4 2.97x", "after": "zstd 4.65x",
     "how": "57% more stored per GiB of RAM, so more file cache survives."},
    {"what": "Chrome disk cache (2.1 GB)", "moved_to": "SATA SSD (sda6)",
     "before": "USB stick, QD1, ~3k IOPS flat", "after": "SSD, 7k QD1 / 66k QD16",
     "how": "fpms-tier move ~/.cache (bind, nofail). Chrome had been started "
            "without the launcher's --disk-cache-dir flag."},
]
NOT_OFFLOADED = [
    "Chrome video decode: the iGPU decoder (H.264/VP9/HEVC) is real, and "
    "Chrome picks nouveau's render node for it. --render-node-override makes "
    "WebCodecs report hardware, but real <video> playback stayed software "
    "(~62% of a core, i915 video engine 0 ns) in every flag set tried.",
    "GeForce 940MX: nouveau is bound but offers no reclocking or compute API "
    "for this part - no usable offload exists.",
    "Chrome / Claude Code themselves: nothing in them calls the FPMS units, so "
    "the units cannot take their CPU load. The units accelerate FPMS work.",
]

_prev = {}


def _i915_card():
    for c in sorted(os.listdir("/sys/class/drm")):
        if not (c.startswith("card") and c[4:].isdigit()):
            continue
        try:
            if os.path.basename(os.path.realpath(
                    "/sys/class/drm/%s/device/driver" % c)) == "i915":
                return "/sys/class/drm/" + c
        except OSError:
            continue
    return None


def _render_ns():
    """i915 render-engine nanoseconds across readable clients.

    Scanning every fd of every process each tick would cost more than the GPU
    it measures, so the (pid, fd) list of i915 clients is rebuilt only every
    15 s and just those fdinfo files are read per tick. Clients are
    de-duplicated by drm-client-id: one context is often reachable from
    several fds.
    """
    now = time.monotonic()
    fds = _prev.get("gpu_fds")
    if fds is None or now - _prev.get("gpu_scan", 0) > 15:
        fds = []
        for pid in os.listdir("/proc"):
            if not pid.isdigit():
                continue
            if (_read("/proc/%s/comm" % pid) or "") not in ("chrome", "Xorg"):
                continue
            try:
                for fd in os.listdir("/proc/%s/fdinfo" % pid):
                    if "i915" in (_read("/proc/%s/fdinfo/%s" % (pid, fd)) or ""):
                        fds.append((pid, fd))
            except OSError:
                continue
        _prev["gpu_fds"], _prev["gpu_scan"] = fds, now
    total, seen = 0, set()
    for pid, fd in fds:
        txt = _read("/proc/%s/fdinfo/%s" % (pid, fd))
        if not txt or "i915" not in txt:
            continue
        cid = render = None
        for line in txt.splitlines():
            if line.startswith("drm-client-id:"):
                cid = line.split()[1]
            elif line.startswith("drm-engine-render:"):
                render = int(line.split()[1])
        if render is None or cid in seen:
            continue
        seen.add(cid)
        total += render
    return total, len(seen)


def _gpu():
    base = _i915_card()
    if not base:
        return None
    rpn = _int(base + "/gt_RPn_freq_mhz")
    mn = _int(base + "/gt_min_freq_mhz")
    ns, clients = _render_ns()
    now = time.monotonic()
    busy = None
    p = _prev.get("gpu")
    if p and now > p[0] and ns >= p[1]:
        busy = min(100.0, 100.0 * (ns - p[1]) / 1e9 / (now - p[0]))
    _prev["gpu"] = (now, ns)
    return {
        "card": os.path.basename(base),
        "act_mhz": _int(base + "/gt_act_freq_mhz"),
        "min_mhz": mn, "max_mhz": _int(base + "/gt_max_freq_mhz"), "rpn_mhz": rpn,
        "floor_on": bool(mn and rpn and mn > rpn),
        "render_busy_pct": busy,
        "clients": clients,
    }


def _memory():
    mi = {}
    for line in (_read("/proc/meminfo") or "").splitlines():
        k, _, v = line.partition(":")
        try:
            mi[k] = int(v.split()[0]) * 1024
        except (ValueError, IndexError):
            pass
    vm = {}
    for line in (_read("/proc/vmstat") or "").splitlines():
        k, _, v = line.partition(" ")
        if k in ("pswpin", "pswpout", "workingset_refault_file", "pgmajfault"):
            vm[k] = int(v)
    now = time.monotonic()
    rates = {}
    p = _prev.get("vm")
    if p and now > p[0]:
        dt = now - p[0]
        rates = {k: max(0.0, (vm[k] - p[1].get(k, vm[k])) / dt) for k in vm}
    _prev["vm"] = (now, vm)
    refault = rates.get("workingset_refault_file")
    swapout = rates.get("pswpout")
    # Thresholds from this machine: healthy after the fix read 1/s refaults and
    # 0/s swap-out; the ceiling thrash read 1,439/s and 1,996/s.
    verdict = None
    if refault is not None:
        verdict = ("thrashing" if refault > 300 or (swapout or 0) > 800
                   else "pressure" if refault > 50 or (swapout or 0) > 150 else "calm")
    return {
        "total": mi.get("MemTotal"), "available": mi.get("MemAvailable"),
        "page_cache": mi.get("Cached"), "anon": mi.get("AnonPages"),
        "mlocked": mi.get("Mlocked"),
        "swapin_s": rates.get("pswpin"), "swapout_s": swapout,
        "file_refault_s": refault, "majflt_s": rates.get("pgmajfault"),
        "verdict": verdict,
    }


def _mount_source(path):
    """Which block device a path really lives on - bind mounts included."""
    best = (None, None)
    for line in (_read("/proc/self/mountinfo") or "").splitlines():
        left, _, right = line.partition(" - ")
        f = left.split()
        r = right.split()
        if len(f) < 5 or len(r) < 2:
            continue
        mp = f[4].replace("\\040", " ")
        if (path == mp or path.startswith(mp.rstrip("/") + "/")) and \
                (best[0] is None or len(mp) > len(best[0])):
            best = (mp, r[1])
    return best[1]


def _offload():
    home = os.path.expanduser("~")
    cache_src = _mount_source(os.path.join(home, ".cache"))
    root_src = _mount_source("/")
    kvdir = os.path.join(home, ".cache", "fpms-kv")
    try:
        kv = len([n for n in os.listdir(kvdir) if n.endswith(".kv")])
    except OSError:
        kv = None
    return {
        "cache_device": cache_src,
        "cache_on_ssd": bool(cache_src and cache_src != root_src),
        "root_device": root_src,
        "kv_prefixes": kv,
        "lpu_pinned": os.path.isdir(
            "/sys/fs/cgroup/system.slice/fpms-tcore-resident.service"),
        "measured": OFFLOADS_MEASURED,
        "not_offloaded": NOT_OFFLOADED,
    }


def state() -> dict:
    scpu = _json(SCPU_STATUS, max_age=30)
    fns = []
    if scpu:
        for r in scpu.get("functions", []):
            n = r.get("name")
            fns.append({
                "name": n,
                "dim": r.get("dim"),
                "answers": r.get("answers"),
                "bytes": r.get("bytes"),
                "tier": r.get("tier"),
                "pinned": r.get("pinned_here"),
                "bytes_per_answer": r.get("bytes_per_answer"),
                "batched_ns": BATCHED_NS.get(n),
                "point_ns": POINT_NS.get(n),
            })

    smooth = _json(SMOOTH_STATUS, max_age=30)
    return {
        "scpu": {
            "running": bool(scpu) and not scpu.get("stale"),
            "functions": fns,
            "total_bytes": (scpu or {}).get("total_bytes"),
            "pinned_bytes": (scpu or {}).get("pinned_bytes"),
            "apu_bytes": (scpu or {}).get("apu_bytes"),
            "apu_answers": (scpu or {}).get("apu_answers"),
            "pin_ceiling": (scpu or {}).get("pin_ceiling"),
            "note": None if scpu else
                    "fpms-scpud is not publishing; volumes are unpinned and "
                    "the kernel may evict them",
        },
        "zram": _zram(),
        "gpu": _gpu(),
        "memory": _memory(),
        "offload": _offload(),
        "cpu": _cpu(),
        "storage": _storage((scpu or {}).get("apu_device")),
        "ceiling": None if not smooth else {
            "machine_pct": smooth.get("machine_pct"),
            "fpms_pct": smooth.get("fpms_pct"),
            "budget_pct": smooth.get("budget_pct"),
            "target_pct": smooth.get("target_pct"),
            "enforced": smooth.get("enforced"),
            "verdict": smooth.get("verdict"),
        },
    }


def actions() -> dict:
    """Deliberately empty.

    Every lever this panel reports on is either a boot-time systemd unit
    (fpms-turbo, fpms-zram-limit) or a bounded resource decision made in code
    (the pin ceiling, the zram mem_limits). Exposing a "pin more" or "raise
    the ceiling" button would let a click defeat a bound that exists to keep
    the OOM killer away from ROS. The CLIs - fpms-scpu, fpms-smooth - are the
    place to change these, where the refusals live.
    """
    return {}
