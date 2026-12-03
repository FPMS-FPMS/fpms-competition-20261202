#!/usr/bin/env python3
"""panel_experimental - the instrumentation nobody else ships.

Armoury Crate shows utilisation. Utilisation tells you a core is busy. It does
not tell you whether anything is WAITING, and on a 2-core machine running ROS,
a browser and a container runtime, waiting is the thing you actually feel.

Everything here was checked against this kernel (6.12.94) before being used.
What is real on this machine:

  PSI          /proc/pressure/{cpu,memory,io}   present and moving
  MGLRU        /sys/kernel/mm/lru_gen/enabled = 0x0007 (on, all features)
  GPU          /sys/class/drm/card0/gt_*_freq_mhz + RC6 residency
  C-states     9 idle states with per-state residency
  throttling   core_throttle_count / package_throttle_count
  zram         writeback available (backing_dev currently none)
  fragmentation /proc/buddyinfo

What is NOT available, and is therefore not offered:

  eBPF         lockdown=integrity permits it, but unprivileged_bpf_disabled=2
               and bpftrace is not installed. Offline at a venue there is no
               way to get it, so there is no eBPF feature here.
  zram recomp  /sys/block/zram0/recomp_algorithm absent on this kernel build.
  NVIDIA       the 940MX is blacklisted. No GPU load, ever, from that device.

T-CORE, the storage-resident compute engine
-------------------------------------------
The second half of this panel drives fpms_tcore, which trades disk and
build-time CPU for per-frame CPU: an expensive per-pixel visual field is
precomputed once into a uint8 volume on the root USB stick, memory-mapped,
kept resident, and then rendered by slicing and bytes.translate() instead of
by arithmetic. It is NOT a GPU and NOT VRAM - see the note above about the
940MX, which this engine never touches.

Everything expensive here is an ACTION. state() reads three small JSON files
and nothing else: the table manifest, the resident holder's status file, and
the saved bench baseline. It never imports the engine, never mmaps the 114 MB
volume and never measures anything, because the panel registry derives this
panel's refresh interval from how long state() takes, and a panel that
benchmarked itself in state() would punish itself for it. Measuring residency
costs ~10 ms (open + mmap + mincore over 27808 pages), which is why that is
its own action and its result is cached to a file for state() to read.
"""

import json
import os
import subprocess
import sys
import threading
import time

PSI_DIR = "/proc/pressure"
DRM = "/sys/class/drm/card0"
CPU0 = "/sys/devices/system/cpu/cpu0"


def _read(path, default=""):
    try:
        with open(path) as fh:
            return fh.read().strip()
    except OSError:
        return default


def _psi(kind):
    """-> {'some': {avg10, avg60, avg300, total}, 'full': {...}}

    'some' = at least one task stalled. 'full' = EVERY task stalled, which on a
    2-core machine is the number that predicts a visible freeze.
    """
    out = {}
    txt = _read(os.path.join(PSI_DIR, kind))
    for line in txt.splitlines():
        parts = line.split()
        if not parts:
            continue
        row = {}
        for kv in parts[1:]:
            k, _, v = kv.partition("=")
            try:
                row[k] = float(v)
            except ValueError:
                pass
        out[parts[0]] = row
    return out


def _cstates():
    """Where the cores actually spend their time.

    A core in a deep C-state is a core that is cold and cheap. This is the
    honest counterpart to a frequency readout: 1050 MHz means nothing if the
    part is in C7 99% of the time.
    """
    base = os.path.join(CPU0, "cpuidle")
    states = []
    try:
        names = sorted(n for n in os.listdir(base) if n.startswith("state"))
    except OSError:
        return states
    for n in names:
        d = os.path.join(base, n)
        try:
            states.append({
                "name": _read(os.path.join(d, "name")),
                "desc": _read(os.path.join(d, "desc"))[:40],
                "usage": int(_read(os.path.join(d, "usage"), "0") or 0),
                "time_us": int(_read(os.path.join(d, "time"), "0") or 0),
                "latency_us": int(_read(os.path.join(d, "latency"), "0") or 0),
            })
        except ValueError:
            continue
    return states


def _throttle():
    out = {}
    for cpu in ("cpu0", "cpu1", "cpu2", "cpu3"):
        d = "/sys/devices/system/cpu/%s/thermal_throttle" % cpu
        if not os.path.isdir(d):
            continue
        for k in ("core_throttle_count", "package_throttle_count"):
            v = _read(os.path.join(d, k))
            if v:
                try:
                    out[k] = max(out.get(k, 0), int(v))
                except ValueError:
                    pass
    return out


def _fragmentation():
    """A crude but real fragmentation signal from the buddy allocator.

    Each column is a power-of-two order. Lots of free pages at low orders and
    none at high orders means memory is fragmented: a big allocation will have
    to compact or reclaim first, which is felt as a stall rather than seen as
    'low memory'.
    """
    zones = []
    for line in _read("/proc/buddyinfo").splitlines():
        parts = line.split()
        if len(parts) < 5 or parts[0] != "Node":
            continue
        try:
            zone = parts[3]
            counts = [int(x) for x in parts[4:]]
        except (ValueError, IndexError):
            continue
        total_pages = sum(c * (1 << i) for i, c in enumerate(counts))
        high = sum(c * (1 << i) for i, c in enumerate(counts) if i >= 5)
        zones.append({
            "zone": zone,
            "orders": counts,
            "free_pages": total_pages,
            # fraction of free memory available in blocks of >=32 pages
            "high_order_frac": round(high / total_pages, 4) if total_pages else 0.0,
        })
    return zones


def _gpu():
    g = {}
    for k, f in (("cur_mhz", "gt_cur_freq_mhz"), ("act_mhz", "gt_act_freq_mhz"),
                 ("max_mhz", "gt_max_freq_mhz"), ("rp0_mhz", "gt_RP0_freq_mhz"),
                 ("min_mhz", "gt_RPn_freq_mhz")):
        v = _read(os.path.join(DRM, f))
        if v:
            try:
                g[k] = int(v)
            except ValueError:
                pass
    rc6 = _read(os.path.join(DRM, "power/rc6_residency_ms"))
    if rc6:
        try:
            g["rc6_ms"] = int(rc6)
        except ValueError:
            pass
    g["intel"] = {"name": "Intel HD Graphics 620", "enabled": os.path.isdir(DRM)}
    # Stated, not inferred: this device is blacklisted in /etc/modprobe.d and
    # kernel lockdown blocks the proprietary module. It cannot be used, and a
    # dashboard that showed it idling would be lying.
    g["nvidia"] = {"name": "NVIDIA GeForce 940MX (2048 MB)", "enabled": False,
                   "why": "blacklisted in /etc/modprobe.d; lockdown=integrity "
                          "blocks the proprietary module"}
    return g


def _zram():
    z = {}
    mm = _read("/sys/block/zram0/mm_stat").split()
    if len(mm) >= 3:
        try:
            orig, compr, used = int(mm[0]), int(mm[1]), int(mm[2])
            z["orig_bytes"] = orig
            z["compr_bytes"] = compr
            z["mem_used_bytes"] = used
            # The honest ratio is against RAM ACTUALLY HELD, which includes
            # zsmalloc's overhead - not against the compressed payload.
            z["ratio_honest"] = round(orig / used, 2) if used else None
            z["ratio_payload"] = round(orig / compr, 2) if compr else None
        except ValueError:
            pass
    z["algorithm"] = _read("/sys/block/zram0/comp_algorithm")
    z["disksize"] = int(_read("/sys/block/zram0/disksize", "0") or 0)
    z["backing_dev"] = _read("/sys/block/zram0/backing_dev", "none")
    return z


# ---------------------------------------------------------------------------
# T-CORE: the storage-resident compute engine
# ---------------------------------------------------------------------------

HOME = os.path.expanduser("~")
TCORE_DIR = os.path.join(HOME, ".local/share/fpms/tcore")
TCORE_MANIFEST = os.path.join(TCORE_DIR, "manifest.json")
TCORE_STATE_DIR = os.path.join(HOME, ".local/state/fpms")
TCORE_BENCH = os.path.join(TCORE_STATE_DIR, "tcore-bench.json")
TCORE_HOLDER = os.path.join(TCORE_STATE_DIR, "tcore-resident.json")
TCORE_RESCACHE = os.path.join(TCORE_STATE_DIR, "tcore-residency.json")

# Where the engine lives. Installed first, source tree second, so a developer
# running from ~/fpms-dev gets their own copy and an operator gets the
# installed one.
TCORE_LIB_CANDIDATES = (
    os.environ.get("FPMS_TCORE_LIB"),
    "/usr/local/lib/fpms/fpms_tcore.py",
    os.path.join(HOME, "fpms-dev/accel/fpms_tcore.py"),
)


def _tcore_lib():
    for c in TCORE_LIB_CANDIDATES:
        if c and os.path.isfile(c):
            return c
    return None


def _load_tcore():
    """Import the engine. ACTIONS ONLY - never from state().

    sys.dont_write_bytecode is set first: loading a module by path writes
    __pycache__ beside the source, the installed source lives in
    /usr/local/lib/fpms, and /usr/local is a guarded tree - the next
    `fpms-integrity` run would report the bytecode this panel created as
    unexplained drift.
    """
    import importlib.util
    path = _tcore_lib()
    if path is None:
        raise RuntimeError("fpms_tcore.py not found (looked in %s)"
                           % ", ".join(c for c in TCORE_LIB_CANDIDATES if c))
    mod = sys.modules.get("fpms_tcore")
    if mod is not None and getattr(mod, "__file__", None) == path:
        return mod
    old = sys.dont_write_bytecode
    sys.dont_write_bytecode = True
    try:
        spec = importlib.util.spec_from_file_location("fpms_tcore", path)
        mod = importlib.util.module_from_spec(spec)
        sys.modules["fpms_tcore"] = mod
        spec.loader.exec_module(mod)
    finally:
        sys.dont_write_bytecode = old
    return mod


# Parsed JSON, keyed by (mtime_ns, size). The bench baseline is a few tens of
# kilobytes and state() runs on a timer; re-parsing an unchanged file every
# tick cost 1.9 ms of the panel's budget, measured, for no new information.
# A stat(2) is ~2 us.
_JSON_CACHE = {}


def _read_json(path):
    try:
        st = os.stat(path)
    except OSError:
        _JSON_CACHE.pop(path, None)
        return None
    key = (st.st_mtime_ns, st.st_size)
    hit = _JSON_CACHE.get(path)
    if hit and hit[0] == key:
        return hit[1]
    try:
        with open(path) as fh:
            val = json.load(fh)
    except (OSError, ValueError):
        _JSON_CACHE.pop(path, None)
        return None
    _JSON_CACHE[path] = (key, val)
    return val


# -- one background job at a time -------------------------------------------
# build takes minutes and bench takes seconds. An HTTP action that blocks for
# four minutes is a hung UI, so the long verbs start a worker and return
# immediately; state() then reports the job. One at a time, because two builds
# writing the same tables would race, and because this machine has two cores.
_JOB = {"name": None, "running": False, "started": 0.0, "finished": 0.0,
        "ok": None, "error": None, "result": None, "progress": ""}
_JOB_LOCK = threading.Lock()


def _job_start(name, fn):
    with _JOB_LOCK:
        if _JOB["running"]:
            return {"ok": False, "error": "busy: %s has been running for %.0f s"
                                          % (_JOB["name"], time.time() - _JOB["started"])}
        _JOB.update({"name": name, "running": True, "started": time.time(),
                     "finished": 0.0, "ok": None, "error": None, "result": None,
                     "progress": "starting"})

    def run():
        try:
            res = fn()
            with _JOB_LOCK:
                _JOB.update({"ok": True, "result": res, "progress": "done"})
        except BaseException as exc:
            with _JOB_LOCK:
                _JOB.update({"ok": False, "error": "%s: %s" % (type(exc).__name__, exc),
                             "progress": "failed"})
        finally:
            with _JOB_LOCK:
                _JOB["running"] = False
                _JOB["finished"] = time.time()

    threading.Thread(target=run, name="tcore-" + name, daemon=True).start()
    return {"ok": True, "started": name}


def _job_state():
    with _JOB_LOCK:
        j = dict(_JOB)
    if j["running"]:
        j["elapsed_s"] = round(time.time() - j["started"], 1)
    elif j["finished"]:
        j["age_s"] = round(time.time() - j["finished"], 1)
    # the raw result can be a whole bench dict; keep the panel payload small
    r = j.pop("result", None)
    if isinstance(r, dict):
        j["result_keys"] = sorted(r)[:12]
    return j


def _tcore_state():
    """CHEAP. Three small JSON reads (~0.2 ms measured) and no engine import.

    Anything that is not in one of those files is reported as None, which the
    UI renders as "--". It is never reported as 0: "we did not measure it" and
    "we measured zero" are different claims and only one of them is true here.
    """
    man = _read_json(TCORE_MANIFEST)
    bench = _read_json(TCORE_BENCH)
    holder = _read_json(TCORE_HOLDER)
    # copy before touching it: the cache hands back the same object each tick
    holder = dict(holder) if isinstance(holder, dict) else None
    if holder and holder.get("pid"):
        holder["alive"] = os.path.isdir("/proc/%d" % holder["pid"])
    rescache = _read_json(TCORE_RESCACHE)

    out = {
        "lib": _tcore_lib(),
        "built": bool(man),
        "dir": TCORE_DIR,
        "job": _job_state(),
    }
    if man:
        g = man.get("geometry", {})
        out["geometry"] = g
        out["disk_bytes"] = man.get("total_bytes")
        out["build_s"] = man.get("built_s")
        out["volume_build_s"] = man.get("volume_build_s")
        out["numpy"] = man.get("numpy")
        out["tables"] = [
            {"name": k, "dims": v.get("dims"), "dtype": v.get("dtype"),
             "layout": v.get("layout"), "bytes": v.get("file_bytes")}
            for k, v in sorted((man.get("tables") or {}).items())
        ]

    # Residency: free and live when a holder process is running, otherwise the
    # cached reading from the last tcore_residency action with its age. mincore
    # over the volume costs ~10 ms, which is too much for every state() tick.
    res = None
    if holder and holder.get("alive"):
        res = {"resident_bytes": holder.get("resident_bytes"),
               "resident_pct": holder.get("resident_pct"),
               "locked_bytes": holder.get("locked_bytes"),
               "total_bytes": holder.get("total_bytes"),
               "source": "holder", "age_s": 0.0}
    elif rescache:
        res = dict(rescache)
        res["source"] = "cached"
        res["age_s"] = round(time.time() - rescache.get("when", 0), 1)
    out["residency"] = res
    out["holder"] = {"alive": bool(holder and holder.get("alive")),
                     "pid": (holder or {}).get("pid"),
                     "mode": (holder or {}).get("mode"),
                     "notes": (holder or {}).get("notes") or []} if holder else \
                    {"alive": False, "pid": None, "mode": None, "notes": []}

    if bench:
        c, t = bench.get("compute") or {}, bench.get("table") or {}
        en = bench.get("energy") or {}
        out["bench"] = {
            "when": bench.get("when"),
            "age_s": round(time.time() - (bench.get("when") or 0), 1),
            "megapixels": (bench.get("geometry") or {}).get("megapixels"),
            "compute_cpu_ms": c.get("cpu_ms_per_frame"),
            "table_cpu_ms": t.get("cpu_ms_per_frame"),
            "compute_fps": c.get("fps_wall"),
            "table_fps": t.get("fps_wall"),
            "speedup_cpu": bench.get("speedup_cpu"),
            "lookups_per_s": ((bench.get("geometry") or {}).get("megapixels", 0) * 1e6
                              / (t.get("wall_ms_per_frame") / 1000.0))
                             if t.get("wall_ms_per_frame") else None,
            "cpu_s_saved_per_frame": en.get("cpu_s_saved_per_frame"),
            "joules_saved_per_frame": en.get("joules_saved_per_frame"),
            "energy_available": en.get("available"),
            "energy_why": en.get("why_unavailable"),
            "accuracy": bench.get("accuracy"),
            "loadavg_before": (bench.get("loadavg_before") or [None])[0],
            "quiet_machine": bench.get("quiet_machine"),
            "cache_state": bench.get("cache_state"),
            "time_to_first_frame": bench.get("time_to_first_frame_s"),
            "micro": bench.get("micro"),
        }
    else:
        out["bench"] = None
    return out


_prev = {"t": 0.0, "rc6": 0}


def state():
    now = time.time()
    gpu = _gpu()

    # RC6 is a monotonic millisecond counter; the useful number is the fraction
    # of wall time the GPU spent asleep since the last sample.
    rc6_pct = None
    if "rc6_ms" in gpu and _prev["t"]:
        dt_ms = (now - _prev["t"]) * 1000.0
        d = gpu["rc6_ms"] - _prev["rc6"]
        if dt_ms > 0 and d >= 0:
            rc6_pct = round(min(100.0, 100.0 * d / dt_ms), 1)
    if "rc6_ms" in gpu:
        _prev["t"], _prev["rc6"] = now, gpu["rc6_ms"]
    gpu["rc6_idle_pct"] = rc6_pct

    return {
        "psi": {k: _psi(k) for k in ("cpu", "memory", "io")},
        "mglru": {
            "enabled": _read("/sys/kernel/mm/lru_gen/enabled", "absent"),
            "min_ttl_ms": _read("/sys/kernel/mm/lru_gen/min_ttl_ms", ""),
        },
        "gpu": gpu,
        "cstates": _cstates(),
        "throttle": _throttle(),
        "fragmentation": _fragmentation(),
        "zram": _zram(),
        "tcore": _tcore_state(),
        "unavailable": {
            "ebpf": "unprivileged_bpf_disabled=%s and bpftrace is not installed"
                    % _read("/proc/sys/kernel/unprivileged_bpf_disabled", "?"),
            "zram_recompression": "not present on this kernel build",
            "nvidia": "blacklisted; lockdown=integrity blocks the module",
            "vram_tier": "ublk_drv unavailable and both GPUs blacklisted",
        },
    }


# ---------------------------------------------------------------------------
# actions
# ---------------------------------------------------------------------------
# The PSI/GPU/C-state half of this panel is still deliberately read-only:
# changing zram's backing device or MGLRU tunables from a dashboard mid-mission
# is a good way to wedge a machine, and those belong in fpms-tier which already
# refuses the dangerous cases with reasons.
#
# The T-CORE half has actions because building, verifying, benchmarking and
# pinning tables are exactly the things that must NOT happen in state(). They
# write only inside ~/.local/share/fpms and ~/.local/state/fpms, they need no
# privilege, and none of them touches the guarded tree.


def _act_build(params):
    budget = params.get("budget_gb")
    tbudget = params.get("time_budget_s")
    phases = params.get("phases")
    try:
        budget = float(budget) if budget is not None else None
        tbudget = float(tbudget) if tbudget is not None else None
        phases = int(phases) if phases is not None else None
    except (TypeError, ValueError):
        return {"ok": False, "error": "budget_gb/time_budget_s/phases must be numbers"}
    # A dashboard must not be able to ask for a table set that fills the root
    # stick. The engine also checks free space; this is the cheap outer bound.
    if budget is not None and not (0.01 <= budget <= 4.0):
        return {"ok": False, "error": "budget_gb must be between 0.01 and 4.0"}
    if tbudget is not None and not (5.0 <= tbudget <= 3600.0):
        return {"ok": False, "error": "time_budget_s must be between 5 and 3600"}
    if phases is not None and not (8 <= phases <= 512):
        return {"ok": False, "error": "phases must be between 8 and 512"}

    def run():
        m = _load_tcore()
        return m.cmd_build(budget if budget is not None else m.DEFAULT_BUDGET_GB,
                           tbudget if tbudget is not None else m.DEFAULT_TIME_BUDGET_S,
                           phases, min(4, os.cpu_count() or 1), quiet=True)

    return _job_start("build", run)


def _act_verify(_params):
    def run():
        return _load_tcore().cmd_verify(quiet=True)
    return _job_start("verify", run)


def _act_bench(params):
    try:
        fc = int(params.get("frames_compute", 3))
        ft = int(params.get("frames_table", 150))
    except (TypeError, ValueError):
        return {"ok": False, "error": "frame counts must be integers"}
    if not (1 <= fc <= 20) or not (10 <= ft <= 2000):
        return {"ok": False, "error": "frames_compute 1..20, frames_table 10..2000"}

    def run():
        return _load_tcore().cmd_bench(fc, ft, 0, quiet=True, save=True)
    return _job_start("bench", run)


def _act_residency(_params):
    """Measure residency with mincore. ~10 ms, so it is an action and its
    result is cached to a file for state() to read for free."""
    try:
        m = _load_tcore()
        core = m.TCore()
        try:
            r = core.residency()
        finally:
            core.close()
    except BaseException as exc:
        return {"ok": False, "error": "%s: %s" % (type(exc).__name__, exc)}
    rec = {"when": time.time(), "resident_bytes": r["resident_bytes"],
           "resident_pct": r["resident_pct"], "locked_bytes": r["locked_bytes"],
           "total_bytes": r["bytes"]}
    try:
        os.makedirs(TCORE_STATE_DIR, exist_ok=True)
        tmp = TCORE_RESCACHE + ".part"
        with open(tmp, "w") as fh:
            json.dump(rec, fh)
        os.replace(tmp, TCORE_RESCACHE)
    except OSError as exc:
        return {"ok": True, "residency": rec, "warning": "could not cache: %s" % exc}
    return {"ok": True, "residency": rec}


def _act_frame(params):
    """Render the SAME field both ways and hand back both PNGs.

    This is the consumer, not a demo: the images the panel shows are produced
    by the two code paths the benchmark times, at the same size, from the same
    phase, so the picture and the numbers cannot disagree.
    """
    try:
        size = int(params.get("size", 160))
        phase = int(params.get("phase", 0))
        strip = int(params.get("strip", 8))
    except (TypeError, ValueError):
        return {"ok": False, "error": "size/phase/strip must be integers"}
    # Bounded: the compute path is ~5 us per pixel, so an unbounded size here
    # would be a way to hang the backend from the UI.
    if not (32 <= size <= 256):
        return {"ok": False, "error": "size must be between 32 and 256"}
    if not (1 <= strip <= 32):
        return {"ok": False, "error": "strip must be between 1 and 32"}
    if phase < 0:
        return {"ok": False, "error": "phase must be >= 0"}
    try:
        return _load_tcore().render_pair(size, phase, strip)
    except BaseException as exc:
        return {"ok": False, "error": "%s: %s" % (type(exc).__name__, exc)}


def _act_resident_on(_params):
    """Start a holder process. It BLOCKS by design - mlock dies with the
    process - so it is spawned detached rather than called."""
    holder = _read_json(TCORE_HOLDER)
    if holder and holder.get("pid") and os.path.isdir("/proc/%d" % holder["pid"]):
        return {"ok": True, "already": True, "pid": holder["pid"]}
    lib = _tcore_lib()
    if lib is None:
        return {"ok": False, "error": "fpms_tcore.py not found"}
    if not os.path.isfile(TCORE_MANIFEST):
        return {"ok": False, "error": "no tables built yet - build first"}
    try:
        # No shell, no caller-chosen path: argv is fixed and `lib` came from a
        # constant allowlist, not from the request.
        proc = subprocess.Popen(
            [sys.executable, lib, "resident", "on"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            stdin=subprocess.DEVNULL, start_new_session=True,
            env=dict(os.environ, PYTHONDONTWRITEBYTECODE="1"))
    except OSError as exc:
        return {"ok": False, "error": "could not start holder: %s" % exc}
    for _ in range(40):
        time.sleep(0.05)
        st = _read_json(TCORE_HOLDER)
        if st and st.get("pid"):
            return {"ok": True, "pid": st["pid"], "mode": st.get("mode"),
                    "locked_bytes": st.get("locked_bytes"),
                    "resident_bytes": st.get("resident_bytes"),
                    "notes": st.get("notes") or []}
    if proc.poll() is not None:
        return {"ok": False, "error": "holder exited immediately (rc=%s)" % proc.returncode}
    return {"ok": True, "pid": proc.pid, "mode": "starting", "notes": []}


def _act_resident_off(_params):
    holder = _read_json(TCORE_HOLDER)
    if not holder or not holder.get("pid"):
        return {"ok": True, "already": True, "note": "nothing held"}
    pid = holder["pid"]
    if not os.path.isdir("/proc/%d" % pid):
        return {"ok": True, "already": True, "note": "stale holder state for pid %d" % pid}
    try:
        os.kill(pid, 15)
    except OSError as exc:
        return {"ok": False, "error": "could not signal pid %d: %s" % (pid, exc)}
    for _ in range(50):
        time.sleep(0.1)
        if not os.path.isdir("/proc/%d" % pid):
            return {"ok": True, "released": pid}
    return {"ok": False, "error": "pid %d did not exit within 5 s" % pid}


def actions():
    return {
        "tcore_build": _act_build,
        "tcore_verify": _act_verify,
        "tcore_bench": _act_bench,
        "tcore_residency": _act_residency,
        "tcore_frame": _act_frame,
        "tcore_resident_on": _act_resident_on,
        "tcore_resident_off": _act_resident_off,
    }


if __name__ == "__main__":
    import json
    s = state()
    print(json.dumps(s, indent=1)[:2400])
    print()
    print("PSI cpu some avg10 :", s["psi"]["cpu"].get("some", {}).get("avg10"))
    print("PSI io  some avg10 :", s["psi"]["io"].get("some", {}).get("avg10"))
    print("MGLRU              :", s["mglru"]["enabled"])
    print("GPU                :", s["gpu"].get("cur_mhz"), "MHz of",
          s["gpu"].get("max_mhz"), "MHz")
    print("C-states           :", len(s["cstates"]))
    print("zram honest ratio  :", s["zram"].get("ratio_honest"))
