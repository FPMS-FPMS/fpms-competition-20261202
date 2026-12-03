#!/usr/bin/env python3
"""panel_tasks - the task manager, and the resource governor behind it.

Two jobs:

  1. Show what is actually consuming this machine. On 2 cores with ROS, Chrome
     and a container runtime, "what is eating it" is a question with a real
     answer that a bar chart of total CPU cannot give.

  2. Let the operator take resources AWAY from something without killing it -
     the user's ask: "slow down and give less ram and storage to some areas".
     That is done with cgroup v2, which is the mechanism the kernel actually
     provides for it, rather than by renicing and hoping.

WHY CGROUPS AND NOT nice
------------------------
`nice` only biases CPU scheduling, and only against equally-nice competitors.
It cannot cap memory at all, and a browser that wants 4 GB will still take
4 GB at nice 19. cgroup v2 gives MemoryHigh (throttle and reclaim), MemoryMax
(hard ceiling, OOM beyond it) and CPUQuota (a real ceiling in CPU-percent).
Those are the knobs that do what was asked.

Per-process CPU is computed from /proc/[pid]/stat deltas between samples. A
single reading of utime+stime is CUMULATIVE SINCE THE PROCESS STARTED, so
reporting it directly - which is a common mistake - tells you which process is
oldest, not which is busy now. The same is true of /proc/[pid]/io, so the I/O
column is a delta too.

THE TWO WRITE PATHS, AND WHY THERE ARE TWO
------------------------------------------
Measured on this machine, not assumed:

  * cgroup v2 unified. The root has `cpuset cpu io memory hugetlb pids rdma
    misc`, but root `cgroup.subtree_control` is only `cpu memory pids`. **io is
    not delegated**, so io.weight and io.max DO NOT EXIST anywhere below root.
    An IOWeight slider would write nothing and report success, so this panel
    does not offer one. io.pressure does exist everywhere - PSI is accounted
    independently of the controller - so we can still show whether I/O is what
    is hurting, we just cannot ration it.

  * /sys/fs/cgroup/user.slice/user-1000.slice and .../user@1000.service have
    root:root knobs. Writing there needs cortex-helper.

  * .../user@1000.service/app.slice and .../session.slice, and every unit
    cgroup under them, have memory.high / memory.max / cpu.max / cgroup.freeze
    owned by uid 1000. Those are writable WITH NO ROOT AT ALL, because systemd
    delegates the user manager's subtree to the user.

So every target is routed: `direct` when the file is ours and writable,
`helper` when it is root's and cortex-helper has a named verb for it,
`unavailable` otherwise - and the panel says which, per target, rather than
pretending the two are the same.

One measured wrinkle the UI has to explain: app.slice's OWN
`cgroup.subtree_control` is `memory pids`, so a per-app scope under it has
memory.high but NO cpu.max. Writing `+cpu` there is permitted for us (verified)
and makes per-app CPU caps appear. That is the `enable_cpu_subtree` action.

EVERY KERNEL WRITE IS READ BACK. cgroupfs and /sys writes on this machine fail
silently often enough that a success this panel has not re-read is a lie.
"""

import json
import os
import re
import socket
import time

HZ = os.sysconf("SC_CLK_TCK") if hasattr(os, "sysconf") else 100
PAGE = os.sysconf("SC_PAGE_SIZE") if hasattr(os, "sysconf") else 4096
NCPU = os.cpu_count() or 1
UID = os.getuid()

CG_ROOT = "/sys/fs/cgroup"
HELPER_SOCK = "/run/fpms/cortex.sock"

# The exact sentence to say when the socket is absent. It is not an error - a
# machine that has not deployed the helper still governs everything in the
# delegated tree - so it must not read like one.
HELPER_ABSENT = ("cortex-helper is not running - limits on the session slice "
                 "need it; per-app limits do not")

# Killing these does not "free resources", it takes the machine down. The task
# manager will refuse, and say why, rather than offering a button that bricks
# a running mission.
PROTECTED = {"systemd", "init", "systemd-journal", "systemd-udevd", "dbus-daemon",
             "systemd-logind", "lightdm", "Xorg", "kthreadd", "fpms-lightsd"}

# A DIFFERENT list, and deliberately so. PROTECTED is "do not let the operator
# signal this by hand". SESSION_CRITICAL is "do not let the KERNEL kill this as
# a side effect of a ceiling the operator set on something else". Killing a
# hung window manager on purpose is a legitimate repair; having memory.max
# OOM-kill it at 3am because a browser grew is not the same act, so the two
# lists are not the same list.
SESSION_CRITICAL = PROTECTED | {
    "xfce4-session", "xfwm4", "xfdesktop", "xfce4-panel", "lightdm-gtk-gre",
    "dbus-broker", "pipewire", "wireplumber", "pipewire-pulse", "xfsettingsd",
}

GOV_KEYS = ("memory.high", "memory.max", "cpu.max", "cpu.weight")

# Floors. A memory ceiling under half a gig on a slice that holds the whole
# desktop is not a limit, it is a reboot. An individual app unit is a different
# proposition - capping a notification daemon at 64 MiB is reasonable - so the
# floor is per-kind, not global.
CG_MEM_FLOOR_SLICE = 512 * 1024 * 1024
CG_MEM_FLOOR_UNIT = 64 * 1024 * 1024
CG_CPU_MIN_PCT = 5.0
CG_PERIOD_US = 100_000

# A discovered unit name goes into a path, so it is matched against this and
# nothing else. systemd escapes awkward characters as \x2d, hence the backslash.
UNIT_NAME = re.compile(r"^[A-Za-z0-9@_.\\:-]{1,128}\.(scope|service)$")


def _read(p, d=""):
    """One unbuffered read of a small procfs/sysfs file.

    open()/read() through a Python file object costs ~45 us per file here;
    os.open + one os.read costs ~15 us. state() does roughly 700 of these -
    three per process plus a dozen per cgroup target - so the difference is
    tens of milliseconds, and the registry multiplies every millisecond of
    state() by ~2.2 seconds of refresh interval. It is worth the ugliness.

    16 KiB is read in one call because every file read here is a seq_file that
    generates its whole content in one go and is far shorter than that; nothing
    in this panel reads a file that could be truncated by it.
    """
    try:
        fd = os.open(p, os.O_RDONLY)
    except OSError:
        return d
    try:
        return os.read(fd, 16384).decode("utf-8", "replace")
    except OSError:
        return d
    finally:
        os.close(fd)


def _read_int(p):
    """int or None. Never 0 - an unreadable counter is not a zero counter."""
    txt = _read(p, "").strip()
    try:
        return int(txt)
    except ValueError:
        return None


def _stat(pid):
    txt = _read("/proc/%d/stat" % pid)
    if not txt:
        return None
    # comm can contain spaces and parentheses, so split around the LAST ')'.
    lp, rp = txt.find("("), txt.rfind(")")
    if lp < 0 or rp < 0:
        return None
    comm = txt[lp + 1:rp]
    rest = txt[rp + 2:].split()
    if len(rest) < 22:
        return None
    try:
        return {
            "comm": comm,
            "state": rest[0],
            "ppid": int(rest[1]),
            "utime": int(rest[11]),
            "stime": int(rest[12]),
            "threads": int(rest[17]),
            "starttime": int(rest[19]),
            "rss_pages": int(rest[21]),
        }
    except ValueError:
        return None


def _cgroup(pid):
    txt = _read("/proc/%d/cgroup" % pid)
    for line in txt.splitlines():
        parts = line.split(":", 2)
        if len(parts) == 3 and parts[1] == "":        # cgroup v2 unified
            return parts[2]
    return ""


def _cmdline(pid):
    raw = _read("/proc/%d/cmdline" % pid)
    if not raw:
        return ""
    return raw.replace("\0", " ").strip()[:120]


def _proc_io(pid):
    """read_bytes/write_bytes from /proc/[pid]/io, or None.

    Readable for our own processes, EACCES for anyone else's - that is a
    permission fact, not a measurement of zero, so it returns None and the UI
    prints "--". Reporting 0 here would make root's busiest process look idle.
    """
    txt = _read("/proc/%d/io" % pid)
    if not txt:
        return None
    r = w = None
    for line in txt.splitlines():
        if line.startswith("read_bytes:"):
            try:
                r = int(line.split(":", 1)[1])
            except ValueError:
                pass
        elif line.startswith("write_bytes:"):
            try:
                w = int(line.split(":", 1)[1])
            except ValueError:
                pass
    if r is None and w is None:
        return None
    return (r or 0, w or 0)


_prev = {"t": 0.0, "cpu": {}, "io": {}}


# ------------------------------------------------------------------ targets
def _rel(path):
    """Absolute cgroupfs path -> the path as /proc/[pid]/cgroup spells it."""
    return path[len(CG_ROOT):] or "/"


def _writable_by_us(path):
    """Direct route test: the file must be ours AND writable.

    os.access alone is not enough. A 0666 file owned by root would pass
    os.access and still be the wrong thing to write behind the helper's back,
    and on a machine where the delegation boundary IS the ownership boundary,
    owner-check-plus-access is the check that matches the kernel's own rule.
    """
    try:
        return os.stat(path).st_uid == UID and os.access(path, os.W_OK)
    except OSError:
        return False


def _psi(path):
    """Compact PSI. 'some' is anyone stalled, 'full' is everyone stalled.

    Reported because a limit that is not biting and a limit that is strangling
    the machine look identical from the value alone. avg10 is the number an
    operator can act on; total is what proves it has ever happened.
    """
    txt = _read(path, "")
    if not txt:
        return None
    out = {}
    for line in txt.splitlines():
        parts = line.split()
        if not parts or parts[0] not in ("some", "full"):
            continue
        kv = {}
        for p in parts[1:]:
            if "=" in p:
                k, _, v = p.partition("=")
                try:
                    kv[k] = float(v) if "." in v else int(v)
                except ValueError:
                    pass
        out[parts[0]] = {"avg10": kv.get("avg10"), "avg60": kv.get("avg60"),
                         "total": kv.get("total")}
    return out or None


def _cpu_stat(path):
    out = {}
    for line in _read(path, "").splitlines():
        parts = line.split()
        if len(parts) == 2:
            try:
                out[parts[0]] = int(parts[1])
            except ValueError:
                pass
    if not out:
        return None
    return {"usage_usec": out.get("usage_usec"),
            "nr_periods": out.get("nr_periods"),
            "nr_throttled": out.get("nr_throttled"),
            "throttled_usec": out.get("throttled_usec")}


def _discover_app_units(base):
    """Unit cgroups directly under a slice, name-validated.

    Discovered, never hard-coded: the scope Chrome lands in is named after
    however it was launched (app-google\\x2dchrome-*.scope from the menu,
    nothing at all from a terminal), so a hard-coded name would be right on one
    machine and silently wrong here.
    """
    out = []
    try:
        for name in sorted(os.listdir(base)):
            if not UNIT_NAME.match(name):
                continue
            p = os.path.join(base, name)
            if os.path.isdir(p):
                out.append((name, p))
    except OSError:
        pass
    return out


def _targets_index():
    """id -> spec for everything the governor can act on.

    Rebuilt on every call, in both state() and the actions, so an action can
    never be handed a path by the caller: it sends an id, and the id is looked
    up here against the live tree.
    """
    user_slice = "%s/user.slice/user-%d.slice" % (CG_ROOT, UID)
    manager = "%s/user@%d.service" % (user_slice, UID)
    specs = {}
    # cortex-helper's CGROUP_TARGETS are literal paths under user-1000.slice.
    # If the Cortex ever runs as a different uid, "session" over there is a
    # DIFFERENT cgroup from the one this panel is showing, and routing a write
    # to it would silently limit somebody else's desktop. So the helper route
    # is offered only when the two agree about whose session this is.
    helper_ok = (UID == 1000)

    def add(tid, label, path, helper_target=None, kind="slice", note=None):
        if not os.path.isdir(path):
            return
        specs[tid] = {"id": tid, "label": label, "path": path, "rel": _rel(path),
                      "helper_target": helper_target, "kind": kind, "note": note}

    add("session", "Whole desktop session", user_slice,
        helper_target="session" if helper_ok else None,
        note="everything you run, the login scope and the user manager together")
    add("user-manager", "User service manager", manager,
        helper_target="user-manager" if helper_ok else None,
        note="systemd --user and everything it starts")
    add("app.slice", "User apps (app.slice)", os.path.join(manager, "app.slice"),
        note="apps launched through systemd - the desktop menu puts them here")
    add("session.slice", "Session services (session.slice)",
        os.path.join(manager, "session.slice"),
        note="dbus, pipewire, gvfs - the plumbing the desktop needs to work")

    # The login scope holds the shell, the window manager and anything started
    # from a terminal. It is by far the biggest consumer here and the operator
    # will look for it, so it is listed even though nothing can write to it.
    for name, path in _discover_app_units(user_slice):
        if name.startswith("session-") and name.endswith(".scope"):
            add(name, "Login session (%s)" % name, path, kind="login-scope",
                note="your shell, window manager and anything started from a terminal")

    for name, path in _discover_app_units(os.path.join(manager, "app.slice")):
        specs["app:" + name] = {
            "id": "app:" + name, "label": name, "path": path, "rel": _rel(path),
            "helper_target": None, "kind": "unit", "note": None}
    return specs


def _route(spec, have=None, mine=None):
    """(route, why) for one target. Decided per target, from the filesystem.

    `have` and `mine` let state() pass in facts it has already established (one
    listdir, one stat) instead of making this re-stat every knob. Ownership is
    uniform within a cgroup directory - it is the delegation boundary - so one
    probe answers for all four keys.
    """
    if have is None:
        have = set(os.listdir(spec["path"])) if os.path.isdir(spec["path"]) else set()
    probe = next((k for k in GOV_KEYS if k in have), None)
    if probe is None:
        return "unavailable", ("no memory or cpu knobs exist here - the parent's "
                               "cgroup.subtree_control does not delegate them")
    if mine is None:
        mine = _writable_by_us(os.path.join(spec["path"], probe))
    if mine:
        return "direct", "these files are owned by uid %d - no root needed" % UID
    if spec["helper_target"]:
        if not os.path.exists(HELPER_SOCK):
            return "helper", HELPER_ABSENT
        return "helper", "root-owned; cortex-helper writes it as target %r" % spec["helper_target"]
    if UID != 1000:
        return "unavailable", ("root-owned, and cortex-helper's named targets are "
                               "uid 1000's cgroups - this Cortex runs as uid %d, "
                               "so they are not the same cgroup" % UID)
    return "unavailable", ("root-owned, and cortex-helper has no named verb for "
                           "this cgroup - it only accepts 'session' and "
                           "'user-manager', never a path")


def _freeze_allowed(spec, members, have=None, mine=None):
    """cgroup.freeze is better than SIGTERM - it is reversible - but only on a
    leaf that is not load-bearing.

    Verified here: freezing a scope sets cgroup.events `frozen 1` and the tasks
    stop. The refusals below are the whole reason it is safe to expose:

      * an aggregate slice (app.slice, session.slice, the manager, the session)
        holds dbus and pipewire; freezing it hangs the desktop, and the thaw
        button would be inside the thing that is frozen.
      * a cgroup containing this process would freeze the Cortex, so nothing
        could ever thaw it.
    """
    p = os.path.join(spec["path"], "cgroup.freeze")
    if have is not None and "cgroup.freeze" not in have:
        return False, "no cgroup.freeze here"
    if have is None and not os.path.exists(p):
        return False, "no cgroup.freeze here"
    if not (mine if mine is not None else _writable_by_us(p)):
        return False, "cgroup.freeze is root-owned here and the helper has no freeze verb"
    if spec["kind"] != "unit":
        return False, ("freezing a whole slice stops dbus and pipewire with it - "
                       "freeze is offered on individual units only")
    if members["has_self"]:
        return False, "the Cortex is inside this cgroup - nothing could thaw it"
    if members["critical"]:
        return False, "contains %s" % ", ".join(sorted(members["critical"])[:3])
    return True, ""


def _members_from_rows(rel, rows):
    """Who is inside a cgroup, from the process table state() already built.

    Free - the rows carry their cgroup path already - which is why state() can
    report per-target process counts without a second walk of /proc.
    """
    n = 0
    crit = set()
    self_in = False
    me = os.getpid()
    for r in rows:
        g = r["cgroup"]
        if g == rel or g.startswith(rel.rstrip("/") + "/"):
            n += 1
            if r["name"] in SESSION_CRITICAL:
                crit.add(r["name"])
            if r["pid"] == me:
                self_in = True
    return {"procs": n, "critical": sorted(crit), "has_self": self_in}


def _members_live(rel):
    """The same question, asked fresh, for an action.

    An action must not decide "is Xorg in there" from a state snapshot that may
    be seconds old - the whole point of the check is that the answer changed.
    Reads comm and cgroup only, so it is far cheaper than a full state().
    """
    n = 0
    crit = set()
    prot = set()
    self_in = False
    me, parent = os.getpid(), os.getppid()
    try:
        pids = [int(d) for d in os.listdir("/proc") if d.isdigit()]
    except OSError:
        pids = []
    for pid in pids:
        g = _cgroup(pid)
        if not g:
            continue
        if g != rel and not g.startswith(rel.rstrip("/") + "/"):
            continue
        n += 1
        comm = _read("/proc/%d/comm" % pid, "").strip()
        if comm in SESSION_CRITICAL:
            crit.add(comm)
        if comm in PROTECTED:
            prot.add(comm)
        if pid in (me, parent):
            self_in = True
    return {"procs": n, "critical": sorted(crit), "protected": sorted(prot),
            "has_self": self_in}


def _target_view(spec, members):
    """The per-target block state() publishes.

    One listdir and one ownership stat per target, then reads only of files
    that are actually there. The naive shape - exists() + stat() + access() per
    knob - cost about 30 syscalls per target and showed up in state()'s
    measured cost, which the registry turns into a slower refresh for everyone.
    """
    try:
        have = set(os.listdir(spec["path"]))
    except OSError:
        have = set()
    probe = next((k for k in GOV_KEYS if k in have), None)
    mine = _writable_by_us(os.path.join(spec["path"], probe)) if probe else False
    route, why = _route(spec, have, mine)

    keys = {}
    for key in GOV_KEYS:
        if key not in have:
            keys[key] = {
                "present": False, "value": None, "writable": False,
                "why": ("this cgroup's parent does not enable %s in its "
                        "cgroup.subtree_control" % key.split(".")[0]),
            }
            continue
        keys[key] = {"present": True,
                     "value": _read(os.path.join(spec["path"], key), "").strip() or None,
                     "writable": mine}

    frz_ok, frz_why = _freeze_allowed(spec, members, have, mine)
    events = _read(os.path.join(spec["path"], "cgroup.events"), "")
    frozen = "frozen 1" in events

    return {
        "id": spec["id"],
        "label": spec["label"],
        "kind": spec["kind"],
        "path": spec["path"],
        "note": spec["note"],
        "route": route,
        "why": why,
        "helper_target": spec["helper_target"],
        "keys": keys,
        "memory_current": _read_int(os.path.join(spec["path"], "memory.current")),
        "cpu_stat": _cpu_stat(os.path.join(spec["path"], "cpu.stat")),
        "pressure": {
            "memory": _psi(os.path.join(spec["path"], "memory.pressure")),
            "cpu": _psi(os.path.join(spec["path"], "cpu.pressure")),
            # io.pressure exists even though the io CONTROLLER does not reach
            # here. PSI accounting is not gated on delegation, so I/O stall is
            # measurable on a cgroup whose I/O cannot be rationed.
            "io": _psi(os.path.join(spec["path"], "io.pressure")),
        },
        "procs": members["procs"],
        "critical": members["critical"],
        "mem_floor": (CG_MEM_FLOOR_UNIT if spec["kind"] == "unit"
                      else CG_MEM_FLOOR_SLICE),
        "freeze": {"present": "cgroup.freeze" in have, "frozen": frozen,
                   "allowed": frz_ok, "why": frz_why},
    }


def _governor(rows):
    specs = _targets_index()
    manager = "%s/user.slice/user-%d.slice/user@%d.service" % (CG_ROOT, UID, UID)
    app = os.path.join(manager, "app.slice")

    # Membership first, from the process table state() already built - it costs
    # nothing and it decides which unit cgroups are worth reading at all. An
    # empty unit cgroup is noise: systemd leaves socket units sitting around
    # with no processes in them, and reading twenty knobs off each one to
    # discover that is the expensive way to learn it.
    slices, units = [], []
    for spec in specs.values():
        members = _members_from_rows(spec["rel"], rows)
        if spec["kind"] == "unit":
            if members["procs"]:
                units.append((spec, members))
        else:
            slices.append((spec, members))
    units.sort(key=lambda sm: -(_read_int(os.path.join(sm[0]["path"], "memory.current")) or 0))
    views = [_target_view(spec, m) for spec, m in slices + units[:6]]

    app_sub = _read(os.path.join(app, "cgroup.subtree_control"), "").split()
    root_sub = _read(os.path.join(CG_ROOT, "cgroup.subtree_control"), "").split()

    # The memory sliders need a top end, and it has to come from the same
    # snapshot as memory.current or the bar and the handle disagree.
    mem_total = None
    for line in _read("/proc/meminfo", "").splitlines():
        if line.startswith("MemTotal:"):
            try:
                mem_total = int(line.split()[1]) * 1024
            except (IndexError, ValueError):
                mem_total = None
            break

    return {
        "ncpu": NCPU,
        "mem_total": mem_total,
        "period_us": CG_PERIOD_US,
        # cpu.max is a quota against a 100 ms period, so 100 means one whole
        # core and 100*ncpu means the whole machine. Calling that "percent of
        # the machine" would put the top of the slider at 100 and quietly cap
        # every app at a quarter of this box.
        "cpu_pct_max": 100 * NCPU,
        "cpu_pct_min": CG_CPU_MIN_PCT,
        "cpu_pct_note": "percent of ONE core: %d = one core, %d = all %d cores" % (
            100, 100 * NCPU, NCPU),
        "targets": views,
        "helper": {
            "socket": HELPER_SOCK,
            "present": os.path.exists(HELPER_SOCK),
            "absent_note": HELPER_ABSENT,
            "verbs": ["cgroup.limit", "cgroup.reset"],
        },
        "app_slice": {
            "path": app,
            "subtree_control": app_sub,
            "cpu_enabled": "cpu" in app_sub,
            "can_enable": _writable_by_us(os.path.join(app, "cgroup.subtree_control")),
            "note": ("app.slice delegates %s to its children, so a per-app "
                     "cgroup has memory.high but no cpu.max until +cpu is "
                     "written here. That write is ours to make - no root."
                     % (" and ".join(app_sub) or "nothing")),
        },
        "io": {
            # Stated once, plainly, because the read-only IOWeight row in the UI
            # is only defensible if the reason is visible next to it.
            "delegated": "io" in root_sub,
            "note": ("io is a controller at the cgroup root but is not in the "
                     "root's cgroup.subtree_control, so io.weight and io.max do "
                     "not exist anywhere below it. io.pressure still does, so "
                     "I/O stall is visible here even though it cannot be "
                     "rationed."),
        },
        "root_subtree_control": root_sub,
    }


# --------------------------------------------------------------------- state
def state(limit=24):
    now = time.time()
    dt = now - _prev["t"] if _prev["t"] else 0.0
    cur = {}
    rows = []

    try:
        pids = [int(d) for d in os.listdir("/proc") if d.isdigit()]
    except OSError:
        pids = []

    for pid in pids:
        st = _stat(pid)
        if st is None:
            continue
        ticks = st["utime"] + st["stime"]
        cur[pid] = ticks
        cpu_pct = None
        if dt > 0.2 and pid in _prev["cpu"]:
            d = ticks - _prev["cpu"][pid]
            if d >= 0:
                # Percent of ONE core. Divide by NCPU for percent-of-machine;
                # per-core is what people actually reason about.
                cpu_pct = round(100.0 * (d / HZ) / dt, 1)
        rows.append({
            "pid": pid,
            "name": st["comm"],
            "state": st["state"],
            "threads": st["threads"],
            "rss": st["rss_pages"] * PAGE,
            "cpu_pct": cpu_pct,
            "cmd": _cmdline(pid),
            "cgroup": _cgroup(pid),
            "protected": st["comm"] in PROTECTED,
            "io_read_bps": None,
            "io_write_bps": None,
            "io_readable": None,
        })

    _prev["t"], _prev["cpu"] = now, cur

    by_cpu = sorted((r for r in rows if r["cpu_pct"] is not None),
                    key=lambda r: -r["cpu_pct"])[:limit]
    by_rss = sorted(rows, key=lambda r: -r["rss"])[:limit]

    # Per-process I/O, for the TOP ROWS ONLY. /proc/[pid]/io for every pid on
    # the machine measured 3-4x the cost of the rest of state(); for the <=48
    # rows that are actually displayed it is under a millisecond, and nothing
    # off-screen needs it.
    io_now = {}
    for r in {id(x): x for x in by_cpu + by_rss}.values():
        pid = r["pid"]
        got = _proc_io(pid)
        if got is None:
            r["io_readable"] = False       # EACCES: someone else's process
            continue
        r["io_readable"] = True
        io_now[pid] = got
        prev = _prev["io"].get(pid)
        if prev and dt > 0.2:
            dr, dw = got[0] - prev[0], got[1] - prev[1]
            if dr >= 0 and dw >= 0:
                r["io_read_bps"] = round(dr / dt)
                r["io_write_bps"] = round(dw / dt)
    _prev["io"] = io_now

    # Roll up by cgroup: this is what the governor actually acts on, so it is
    # more useful than a per-process list when deciding what to constrain.
    groups = {}
    for r in rows:
        g = r["cgroup"] or "(none)"
        e = groups.setdefault(g, {"cgroup": g, "procs": 0, "rss": 0, "cpu_pct": 0.0})
        e["procs"] += 1
        e["rss"] += r["rss"]
        if r["cpu_pct"]:
            e["cpu_pct"] += r["cpu_pct"]
    top_groups = sorted(groups.values(), key=lambda g: -g["rss"])[:12]
    for g in top_groups:
        g["cpu_pct"] = round(g["cpu_pct"], 1)

    return {
        "total": len(rows),
        "ncpu": NCPU,
        "by_cpu": by_cpu,
        "by_rss": by_rss,
        "groups": top_groups,
        "cgroup_v2": os.path.exists(os.path.join(CG_ROOT, "cgroup.controllers")),
        "controllers": _read(os.path.join(CG_ROOT, "cgroup.controllers"), "").split(),
        "governor": _governor(rows),
    }


# ------------------------------------------------------- the write path
def _helper_call(verb, params, timeout=6.0):
    """One JSON verb to cortex-helper. Returns (reachable, result-dict).

    Not reachable is not the same as failed: on a machine that has not deployed
    the helper the delegated tree still governs perfectly well, and saying
    "failed" would send the operator looking for a fault that is not there.
    """
    if not os.path.exists(HELPER_SOCK):
        return False, {"ok": False, "error": HELPER_ABSENT}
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
        return True, (json.loads(raw) if raw else
                      {"ok": False, "error": "cortex-helper sent an empty reply"})
    except (OSError, socket.timeout, ValueError) as exc:
        return False, {"ok": False, "error": "cortex-helper: %s" % exc}


def _readback_matches(key, wrote, got):
    """Did the kernel take it?

    cpu.max is the reason this is not a string compare: writing "max" reads
    back as "max 100000", because the period survives even when the quota does
    not. Comparing the whole line would call every successful write a failure.
    """
    got = (got or "").strip()
    if key == "cpu.max":
        w, g = str(wrote).split(), got.split()
        if not g or not w:
            return False
        if w[0] == "max":
            return g[0] == "max"
        return len(g) >= 2 and g[0] == w[0] and g[1] == w[1]
    return got == str(wrote).strip()


def _write_verify(path, key, value):
    """Write a cgroup knob and READ IT BACK.

    cgroupfs accepts a write and ignores it in more cases than is comfortable -
    a controller not enabled in the parent, a value the kernel silently clamps,
    an EIO the buffered writer swallows until close. Nothing in this panel
    reports a limit is in force unless it has read that limit back out.
    """
    try:
        # Unbuffered single write: a cgroup knob must be written in one syscall,
        # and buffering would defer the kernel's EINVAL to close() where it is
        # easy to lose.
        fd = os.open(path, os.O_WRONLY)
        try:
            os.write(fd, str(value).encode())
        finally:
            os.close(fd)
    except OSError as exc:
        return False, "write failed: %s" % exc, None
    got = _read(path, "").strip()
    if _readback_matches(key, value, got):
        return True, "%s = %s (read back)" % (key, got), got
    return False, "wrote %s but %s reads %s" % (value, key, got or "(unreadable)"), got


def _bytes_value(raw):
    """int bytes, page-aligned, or 'max'. No suffixes, no floats, no strings."""
    if isinstance(raw, str) and raw.strip() == "max":
        return "max"
    if isinstance(raw, bool):
        return None
    try:
        n = int(raw)
    except (TypeError, ValueError):
        return None
    if n <= 0:
        return None
    return n - (n % PAGE)          # page-align so the readback compares equal


def _resolve(tid):
    specs = _targets_index()
    spec = specs.get(tid)
    if spec is None:
        return None, {"ok": False, "error": "unknown target %r" % tid,
                      "targets": sorted(specs)}
    return spec, None


def _limit(params):
    """Set one cgroup knob on one named target, direct or via the helper.

    The caller sends a target ID and a key from a fixed set. It never sends a
    path: the ID is looked up against the live tree here, exactly as the helper
    does for its own two targets.
    """
    tid = params.get("target")
    key = params.get("key")
    raw = params.get("value")

    spec, err = _resolve(tid)
    if err:
        return err
    if key not in GOV_KEYS:
        return {"ok": False, "error": "key must be one of %s" % ", ".join(GOV_KEYS)}

    route, why = _route(spec)
    if route == "unavailable":
        return {"ok": False, "error": "%s cannot be governed: %s" % (spec["label"], why)}

    members = _members_live(spec["rel"])
    warnings = []

    # memory.max is a hard ceiling and the kernel OOM-kills past it. On a
    # cgroup holding the window manager or the session bus that is not a
    # limit, it is a logout with extra steps.
    if key == "memory.max" and str(raw).strip() != "max":
        blockers = sorted(set(members["critical"]) | set(members["protected"]))
        if blockers:
            return {"ok": False,
                    "error": ("refusing memory.max on %s: it contains %s. "
                              "memory.max is a hard ceiling and the kernel "
                              "OOM-kills past it, which here means the session "
                              "dies. Use memory.high - it throttles and "
                              "reclaims instead of killing."
                              % (spec["label"], ", ".join(blockers[:4])))}

    if route == "helper":
        if not os.path.exists(HELPER_SOCK):
            return {"ok": False, "error": HELPER_ABSENT, "route": "helper"}
        reachable, res = _helper_call("cgroup.limit", {
            "target": spec["helper_target"], "key": key, "value": raw})
        res = dict(res)
        res["route"] = "helper"
        res["target"] = tid
        res.setdefault("ok", False)
        if not reachable and "error" not in res:
            res["error"] = HELPER_ABSENT
        # Read the kernel ourselves rather than trusting the reply. The helper
        # verifies its own writes; this is the second opinion, and it costs one
        # open().
        res["now"] = _read(os.path.join(spec["path"], key), "").strip() or None
        return res

    # ---- direct: our own uid, our own write, our own read-back.
    path = os.path.join(spec["path"], key)
    if not os.path.exists(path):
        return {"ok": False,
                "error": "%s has no %s - its parent does not delegate the %s "
                         "controller" % (spec["label"], key, key.split(".")[0])}

    if key in ("memory.high", "memory.max"):
        val = _bytes_value(raw)
        if val is None:
            return {"ok": False, "error": "value must be a positive integer of "
                                          "bytes, or 'max'"}
        floor = CG_MEM_FLOOR_UNIT if spec["kind"] == "unit" else CG_MEM_FLOOR_SLICE
        if val != "max" and val < floor:
            return {"ok": False,
                    "error": "refusing below %d MiB on %s" % (floor // 1048576,
                                                              spec["label"])}
        cur = _read_int(os.path.join(spec["path"], "memory.current"))
        if val != "max" and cur:
            if key == "memory.max" and val < cur:
                return {"ok": False,
                        "error": ("refusing memory.max=%d MiB below the %d MiB "
                                  "already in use - the kernel would OOM-kill "
                                  "this cgroup immediately. Use memory.high."
                                  % (val // 1048576, cur // 1048576))}
            if key == "memory.high" and val < cur:
                warnings.append(
                    "%d MiB is below the %d MiB in use: the kernel will reclaim "
                    "hard against this cgroup and it will feel slow. That is "
                    "memory.high working, not a fault."
                    % (val // 1048576, cur // 1048576))
        ok, detail, now = _write_verify(path, key, val)

    elif key == "cpu.weight":
        try:
            n = int(raw)
        except (TypeError, ValueError):
            return {"ok": False, "error": "cpu.weight must be an integer"}
        if not 1 <= n <= 10_000:
            return {"ok": False, "error": "cpu.weight out of range 1..10000"}
        ok, detail, now = _write_verify(path, key, n)

    else:      # cpu.max, expressed as a PERCENT OF THE MACHINE
        if isinstance(raw, str) and raw.strip() == "max":
            ok, detail, now = _write_verify(path, key, "max")
        else:
            try:
                pct = float(raw)
            except (TypeError, ValueError):
                return {"ok": False,
                        "error": "cpu.max value must be a percent of the "
                                 "machine, or 'max'"}
            if not CG_CPU_MIN_PCT <= pct <= 100 * NCPU:
                return {"ok": False,
                        "error": "percent out of range %g..%d (100 per core, "
                                 "%d cores)" % (CG_CPU_MIN_PCT, 100 * NCPU, NCPU)}
            quota = int(CG_PERIOD_US * pct / 100.0)
            ok, detail, now = _write_verify(path, key, "%d %d" % (quota, CG_PERIOD_US))

    out = {"ok": ok, "detail": detail, "route": "direct", "target": tid,
           "key": key, "now": now}
    if warnings:
        out["warnings"] = warnings
    if not ok:
        out["error"] = detail
    return out


def _reset(params):
    """Lift every limit on one target, whichever path owns it."""
    tid = params.get("target")
    spec, err = _resolve(tid)
    if err:
        return err
    route, why = _route(spec)
    if route == "unavailable":
        return {"ok": False, "error": "%s cannot be governed: %s" % (spec["label"], why)}
    if route == "helper":
        reachable, res = _helper_call("cgroup.reset", {"target": spec["helper_target"]})
        res = dict(res)
        res["route"] = "helper"
        res["target"] = tid
        res.setdefault("ok", False)
        if not reachable and "error" not in res:
            res["error"] = HELPER_ABSENT
        return res

    done, failed = [], []
    for key, default in (("memory.high", "max"), ("memory.max", "max"),
                         ("cpu.max", "max"), ("cpu.weight", 100)):
        path = os.path.join(spec["path"], key)
        if not os.path.exists(path):
            continue
        ok, detail, _ = _write_verify(path, key, default)
        (done if ok else failed).append(key if ok else "%s (%s)" % (key, detail))
    return {"ok": not failed, "route": "direct", "target": tid,
            "detail": "cleared: %s" % (", ".join(done) or "nothing"),
            "error": ("could not clear " + ", ".join(failed)) if failed else None,
            "failed": failed}


def _enable_cpu_subtree(params):
    """Write +cpu to app.slice/cgroup.subtree_control.

    Without this a per-app cgroup under app.slice has memory.high but NO
    cpu.max, because app.slice only delegates `memory pids` downward - which is
    why a per-app CPU cap looks impossible until you look at whose file
    subtree_control is. It is ours, and the write is permitted: verified on
    this machine, and verified again here by reading a child directory back to
    see whether cpu.max actually appeared.

    Reversible on purpose: `enable: false` writes -cpu. A knob this panel turned
    on that it cannot turn off is a change to the machine, not a setting.
    """
    manager = "%s/user.slice/user-%d.slice/user@%d.service" % (CG_ROOT, UID, UID)
    app = os.path.join(manager, "app.slice")
    path = os.path.join(app, "cgroup.subtree_control")
    enable = params.get("enable", True)
    if not isinstance(enable, bool):
        return {"ok": False, "error": "enable must be true or false"}
    if not os.path.isdir(app):
        return {"ok": False, "error": "app.slice does not exist at %s" % app}
    if not _writable_by_us(path):
        return {"ok": False,
                "error": "app.slice/cgroup.subtree_control is not writable by "
                         "uid %d - systemd has not delegated this subtree" % UID}
    if "cpu" not in _read(os.path.join(app, "cgroup.controllers"), "").split():
        return {"ok": False,
                "error": "the cpu controller is not available to app.slice at "
                         "all (its own parent does not delegate it), so +cpu "
                         "would be rejected"}

    before = _read(path, "").split()
    try:
        fd = os.open(path, os.O_WRONLY)
        try:
            os.write(fd, b"+cpu" if enable else b"-cpu")
        finally:
            os.close(fd)
    except OSError as exc:
        return {"ok": False, "error": "subtree_control write failed: %s" % exc,
                "subtree_control": before}
    after = _read(path, "").split()
    got = ("cpu" in after) == enable
    # subtree_control reading back correctly is necessary but not sufficient:
    # what the operator wants is cpu.max appearing in the children. Check one.
    child = None
    for name, p in _discover_app_units(app):
        child = os.path.exists(os.path.join(p, "cpu.max"))
        break
    return {
        "ok": got,
        "detail": ("app.slice now delegates %s" % (" ".join(after) or "nothing")),
        "error": None if got else ("wrote %scpu but subtree_control reads %s"
                                   % ("+" if enable else "-", " ".join(after))),
        "subtree_control": after,
        "child_has_cpu_max": child,
        "note": ("per-app cpu.max is available now" if got and enable else
                 "per-app cpu.max is gone again" if got else None),
    }


def _freeze_common(params, want):
    tid = params.get("target")
    spec, err = _resolve(tid)
    if err:
        return err
    members = _members_live(spec["rel"])
    allowed, why = _freeze_allowed(spec, members)
    if want and not allowed:
        return {"ok": False, "error": "will not freeze %s: %s" % (spec["label"], why)}
    path = os.path.join(spec["path"], "cgroup.freeze")
    if not os.path.exists(path) or not _writable_by_us(path):
        return {"ok": False, "error": "cgroup.freeze is not writable here"}
    ok, detail, _ = _write_verify(path, "cgroup.freeze", 1 if want else 0)
    # cgroup.freeze reads back the REQUEST the instant it is written.
    # cgroup.events is what says the kernel finished the job, and freezing is
    # ASYNCHRONOUS - a task in an uninterruptible sleep is only frozen when it
    # next returns to userspace. So poll cgroup.events briefly rather than
    # reading it once and calling a slow freeze a failed one.
    frozen = not want
    deadline = time.monotonic() + 1.0
    while True:
        frozen = "frozen 1" in _read(os.path.join(spec["path"], "cgroup.events"), "")
        if frozen == want or time.monotonic() > deadline:
            break
        time.sleep(0.02)
    return {"ok": ok and (frozen == want), "route": "direct", "target": tid,
            "detail": detail, "frozen": frozen, "procs": members["procs"],
                "error": None if ok and frozen == want else
                     "requested freeze=%d, but after 1 s cgroup.events still "
                     "says frozen=%d" % (int(want), int(frozen))}


def _freeze(params):
    """Stop a cgroup without killing it. Reversible, unlike SIGTERM."""
    return _freeze_common(params, True)


def _thaw(params):
    return _freeze_common(params, False)


def _renice(params):
    """Lower a process's priority. Raising it needs root, so is not offered."""
    try:
        pid = int(params.get("pid"))
        nice = int(params.get("nice"))
    except (TypeError, ValueError):
        return {"ok": False, "error": "pid and nice must be integers"}
    if not 0 <= nice <= 19:
        return {"ok": False, "error": "nice must be 0..19 (lowering only; "
                                      "raising priority needs root)"}
    st = _stat(pid)
    if st is None:
        return {"ok": False, "error": "no such process"}
    if st["comm"] in PROTECTED:
        return {"ok": False, "error": "%s is protected" % st["comm"]}
    try:
        cur = os.getpriority(os.PRIO_PROCESS, pid)
        if nice < cur:
            return {"ok": False,
                    "error": "cannot raise priority (%d -> %d) without root" % (cur, nice)}
        os.setpriority(os.PRIO_PROCESS, pid, nice)
    except (OSError, PermissionError) as exc:
        return {"ok": False, "error": str(exc)}
    return {"ok": True, "detail": "%s(%d) nice %d -> %d" % (st["comm"], pid, cur, nice)}


def _signal(params):
    """TERM or KILL, with the protections that make it safe to expose."""
    try:
        pid = int(params.get("pid"))
    except (TypeError, ValueError):
        return {"ok": False, "error": "pid must be an integer"}
    sig = params.get("signal", "TERM")
    if sig not in ("TERM", "KILL"):
        return {"ok": False, "error": "signal must be TERM or KILL"}
    if pid <= 1:
        return {"ok": False, "error": "refusing pid <= 1"}
    if pid == os.getpid() or pid == os.getppid():
        return {"ok": False, "error": "refusing to signal the Cortex itself"}
    st = _stat(pid)
    if st is None:
        return {"ok": False, "error": "no such process"}
    if st["comm"] in PROTECTED:
        return {"ok": False,
                "error": "%s is protected - killing it takes the machine down, "
                         "it does not free resources" % st["comm"]}
    import signal as S
    try:
        os.kill(pid, S.SIGTERM if sig == "TERM" else S.SIGKILL)
    except (OSError, PermissionError) as exc:
        return {"ok": False, "error": str(exc)}
    return {"ok": True, "detail": "sent SIG%s to %s(%d)" % (sig, st["comm"], pid)}


def actions():
    return {
        "renice": _renice,
        "signal": _signal,
        "limit": _limit,
        "reset": _reset,
        "enable_cpu_subtree": _enable_cpu_subtree,
        "freeze": _freeze,
        "thaw": _thaw,
    }


if __name__ == "__main__":
    state()
    time.sleep(1.2)
    t0 = time.perf_counter()
    s = state(limit=8)
    cost_ms = (time.perf_counter() - t0) * 1000.0
    print("processes: %d   cores: %d   cgroup v2: %s   state() %.1f ms" %
          (s["total"], s["ncpu"], s["cgroup_v2"], cost_ms))
    print("controllers:", " ".join(s["controllers"]))
    print()
    print("  TOP BY CPU")
    for r in s["by_cpu"][:8]:
        io = ("%6.0f/%-6.0f kB/s" % ((r["io_read_bps"] or 0) / 1000.0,
                                     (r["io_write_bps"] or 0) / 1000.0)
              if r["io_read_bps"] is not None else
              ("     -- no access" if r["io_readable"] is False else "     -- first sample"))
        print("    %6d %-18s %5.1f%%  %7.0f MB  %s  %s" %
              (r["pid"], r["name"][:18], r["cpu_pct"] or 0, r["rss"] / 1e6, io,
               "PROTECTED" if r["protected"] else ""))
    print()
    print("  TOP BY MEMORY")
    for r in s["by_rss"][:8]:
        print("    %6d %-18s %7.0f MB  %s" %
              (r["pid"], r["name"][:18], r["rss"] / 1e6, r["cmd"][:40]))
    print()
    print("  BY CGROUP")
    for g in s["groups"][:6]:
        print("    %7.0f MB  %5.1f%%  %d procs  %s" %
              (g["rss"] / 1e6, g["cpu_pct"], g["procs"], g["cgroup"][:52]))
    print()

    gov = s["governor"]
    print("  GOVERNOR   helper socket %s: %s" %
          (gov["helper"]["socket"], "present" if gov["helper"]["present"] else "ABSENT"))
    if not gov["helper"]["present"]:
        print("             %s" % gov["helper"]["absent_note"])
    print("             io delegated: %s" % gov["io"]["delegated"])
    print("             app.slice subtree_control: %s   (+cpu possible: %s)" %
          (" ".join(gov["app_slice"]["subtree_control"]) or "-",
           gov["app_slice"]["can_enable"]))
    print()
    print("    %-34s %-11s %5s %9s  %-22s %s" %
          ("TARGET", "ROUTE", "PROCS", "MEM NOW", "memory.high / cpu.max", "PSI mem/cpu/io avg10"))
    for t in gov["targets"]:
        mh = (t["keys"]["memory.high"]["value"] or "-") if t["keys"]["memory.high"]["present"] else "n/a"
        cm = (t["keys"]["cpu.max"]["value"] or "-") if t["keys"]["cpu.max"]["present"] else "n/a"
        psi = []
        for res in ("memory", "cpu", "io"):
            p = t["pressure"].get(res)
            psi.append("%.2f" % p["some"]["avg10"] if p and p.get("some") and
                       p["some"].get("avg10") is not None else "--")
        print("    %-34s %-11s %5d %9s  %-22s %s" %
              (t["label"][:34], t["route"], t["procs"],
               ("%.0f MB" % (t["memory_current"] / 1e6)) if t["memory_current"] is not None else "--",
               ("%s / %s" % (mh, cm))[:22], "/".join(psi)))
        if t["route"] != "direct":
            print("        why: %s" % t["why"])
        if t["freeze"]["allowed"]:
            print("        freeze: available (reversible; frozen=%s)" % t["freeze"]["frozen"])
    print()
    print("  ACTIONS:", " ".join(sorted(actions())))
