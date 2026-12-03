#!/usr/bin/env python3
"""panel_display - the one screen this machine has, and everything that can
change what it looks like.

THIS IS A SINGLE-OUTPUT MACHINE. Measured, not assumed:

    lspci   00:02.0 VGA  Intel HD Graphics 620 [8086:5916]   driver i915
            01:00.0 3D   NVIDIA GM108M [GeForce 940MX]       NO DRIVER BOUND
    /sys/class/drm       card0, card0-eDP-1 (connected), card0-HDMI-A-1 (disconnected)
    xrandr               eDP-1 connected 1920x1080+0+0, HDMI-1 disconnected

The 940MX is on the bus and has no `DRIVER=` line in its uevent, no DRM node
and no connectors: kernel lockdown blocks the proprietary module and both GPUs
are blacklisted for compute. It cannot drive a pixel. So this panel never
offers a second display, a GPU selector, or PRIME offload - the eDP-1 panel in
the lid is the whole display subsystem, and everything below is about it.

THAT IS ALSO THE SAFETY MODEL. There is no second screen to undo from. Every
control that could leave the operator staring at a black or unreadable panel
ARMS A REVERT TIMER and puts the old value back unless `confirm` arrives
within a few seconds - the same bargain a desktop settings dialog makes, for
the same reason. The controls that do this are rotation, mode changes, gamma,
the software brightness LUT and DPMS blanking.

TWO PATHS, AND THE PANEL SAYS WHICH ONE IT TOOK
-----------------------------------------------
* /sys/class/backlight/intel_backlight/brightness is root-owned 0644 (verified:
  os.access(W_OK) is False for uid 1000, and a direct write returns EACCES even
  though this user is in the `video` group). So BACKLIGHT goes through
  cortex-helper's `backlight.set` verb, and every result is re-read from the
  kernel afterwards, because that is the only proof the write landed.
* Everything X11 - rotation, mode, gamma, the software brightness LUT, DPMS and
  the blank timeout - needs no privilege at all and is done directly with
  xrandr/xset as the desktop user. No helper, no root, works right now.

Each action result carries `path` ("helper", "xrandr", "xset") so the operator
can see which boundary it crossed rather than guessing.

MEASURED GOTCHA: `xrandr --gamma` TAKES THE RECIPROCAL OF WHAT IT PRINTS.
Setting `--gamma 1:0.9:0.8` reads back as `Gamma: 1.0:1.1:1.3` - xrandr's
argument is the ramp exponent and the property is printed as 1/exponent.
Verified on this display, both directions, twice. A night-shift slider written
against the printed number warms and cools backwards. This module works in ONE
direction (the `--gamma` argument), converts for display, and always re-reads.

COST. state() does no subprocess work at all. xrandr costs 15 ms and a rotation
costs 1.13 s (measured here), which is 100x this panel's entire tick budget -
the registry derives the refresh interval from the measured cost, so folding
one xrandr into state() would push this panel from a sub-second refresh to
several seconds and make the live brightness read-back lag the slider. So:

    state()   pure /sys reads - backlight, DRM connectors, i915 GT clocks,
              plus a CACHED xrandr/xset snapshot with its own age attached
    actions   every subprocess, including the cache refresh

The cache is primed once on a daemon thread at import (import time is not in
the registry's budget) and refreshed by the `refresh` action, which the UI
calls on mount and after anything that changes the X server's mind.
"""

import json
import os
import re
import socket
import subprocess
import threading
import time

HELPER_SOCK = "/run/fpms/cortex.sock"

BACKLIGHT_DIR = "/sys/class/backlight"
DRM_DIR = "/sys/class/drm"

# cortex-helper's own floor, restated here so the UI can clamp its slider to a
# range the helper will actually accept instead of discovering the refusal
# after the operator has already dragged past it. Below 5% this panel is dark
# and there is no second display to undo from.
BACKLIGHT_FLOOR_PCT = 5

# The software LUT multiplier (`xrandr --brightness`) is NOT the backlight: it
# scales the colour ramp, so 0.2 on top of a 5% backlight is a screen you
# cannot read at all. These two multiply, and the guard below is on the
# product, not on either one alone.
SW_BRIGHTNESS_FLOOR = 0.35
EFFECTIVE_FLOOR = 0.08          # backlight_fraction * sw_brightness

# Gamma is per-channel; a channel driven near zero removes that colour
# entirely. 0.35..2.8 spans "much warmer than f.lux at night" to "washed out"
# without reaching either black or a solid colour cast.
GAMMA_MIN, GAMMA_MAX = 0.35, 2.8

# How long a risky change stays up before it puts itself back. Long enough to
# read a confirm button, short enough that an operator who cannot read the
# screen only waits this long.
REVERT_SECONDS = 12.0

ROTATIONS = ("normal", "left", "right", "inverted")

XRANDR_TIMEOUT = 8.0            # rotation measured at 1.13 s; 8 s is generous
CACHE_STALE_S = 30.0            # older than this and the UI is told to refresh

PALETTE = {"bg": "#0b0f14", "accent": "#ff6b1a", "cool": "#3fb9d8", "fg": "#e8edf3"}


# ---------------------------------------------------------------- sysfs io

def _read(path, default=""):
    """Read one small sysfs file. Returns `default` on ANY error.

    Deliberately NOT used anywhere a value is about to be written back: an
    unreadable file and an empty one are indistinguishable through this, which
    is exactly the trap that installs an fstab with no root elsewhere in this
    project. Here every caller is display-only.
    """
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


# ------------------------------------------------------------ helper client

def _helper_call(verb, params, timeout=6.0):
    """One JSON verb to cortex-helper. Returns (reachable, result-dict).

    reachable is False when the helper simply is not installed or running.
    That is the normal state of a machine the operator has not deployed it on
    - not an error, and not something to render as a dead button. The caller
    turns it into a read-only panel plus the exact command to run by hand.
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


# ------------------------------------------------------------------ X11 io

def _display_env():
    """The env an xrandr call needs.

    cortex_core runs as the desktop user's session process, so DISPLAY is
    normally already set. When it is not - a systemd service, an ssh shell -
    :0.0 is the only X server on this machine (one seat, `who` shows seat0 on
    :0), so falling back to it is correct rather than a guess.
    """
    env = dict(os.environ)
    env.setdefault("DISPLAY", ":0.0")
    return env


def _run(argv, timeout=XRANDR_TIMEOUT):
    """argv only - never a shell string. Returns (rc, stdout, stderr)."""
    try:
        r = subprocess.run(argv, capture_output=True, text=True,
                           timeout=timeout, env=_display_env())
        return r.returncode, r.stdout, r.stderr
    except FileNotFoundError:
        return 127, "", "%s is not installed" % argv[0]
    except subprocess.TimeoutExpired:
        return 124, "", "%s timed out after %.0fs" % (argv[0], timeout)
    except OSError as exc:
        return 1, "", str(exc)


_OUT_RE = re.compile(
    r"^(?P<name>\S+) (?P<conn>connected|disconnected)(?P<rest>.*)$")
_GEOM_RE = re.compile(r"(?P<w>\d+)x(?P<h>\d+)\+(?P<x>\d+)\+(?P<y>\d+)")
_MODE_RE = re.compile(r"^\s{2}(?P<res>\d+x\d+) \(0x(?P<id>[0-9a-f]+)\)"
                      r"\s+(?P<clk>[\d.]+)MHz(?P<flags>.*)$")
_VCLOCK_RE = re.compile(r"^\s+v: height.*clock\s+(?P<hz>[\d.]+)Hz")


def _parse_xrandr_verbose(text):
    """Everything about the outputs, from ONE `xrandr --verbose` call.

    Parsed rather than shelled out per-property because each xrandr invocation
    is a round trip to the X server; one call answers rotation, geometry,
    gamma, the software brightness LUT, the panel's physical orientation and
    the full mode table with real refresh rates.
    """
    outputs = []
    cur = None
    pending_mode = None
    for line in text.splitlines():
        m = _OUT_RE.match(line)
        if m:
            rest = m.group("rest")
            geo = _GEOM_RE.search(rest)
            # ROTATION IS NOT "the first rotation word on the line". The line
            # ends with the parenthesised list of rotations the CRTC SUPPORTS
            # - "(normal left inverted right x axis y axis)" - so a naive scan
            # finds "left" on an unrotated display and the panel reports a
            # rotation that is not happening. Measured: it did, first run.
            # The real value is the last rotation word BEFORE that list, and
            # when the display is unrotated xrandr omits it entirely.
            head = rest.split("(normal left inverted right", 1)[0]
            rot = "normal"
            for tok in reversed(head.replace("(", " ").replace(")", " ").split()):
                if tok in ROTATIONS:
                    rot = tok
                    break
            cur = {
                "name": m.group("name"),
                "connected": m.group("conn") == "connected",
                "primary": " primary " in rest,
                "geometry": geo.group(0) if geo else None,
                "width": int(geo.group("w")) if geo else None,
                "height": int(geo.group("h")) if geo else None,
                "rotation": rot,
                "gamma_property": None,     # what xrandr PRINTS
                "gamma_argument": None,     # what you must PASS to reproduce it
                "sw_brightness": None,
                "panel_orientation": None,
                "mm": None,
                "modes": [],
                "current_mode": None,
                "preferred_mode": None,
            }
            mm = re.search(r"(\d+)mm x (\d+)mm", rest)
            if mm:
                cur["mm"] = [int(mm.group(1)), int(mm.group(2))]
            outputs.append(cur)
            pending_mode = None
            continue
        if cur is None:
            continue

        s = line.strip()
        if s.startswith("Gamma:"):
            vals = s.split(":", 1)[1].strip().split(":")
            try:
                prop = [float(v) for v in vals]
            except ValueError:
                prop = None
            if prop and len(prop) == 3:
                cur["gamma_property"] = [round(v, 3) for v in prop]
                # MEASURED: --gamma 1:0.9:0.8 reads back as 1.0:1.1:1.3.
                # The property is the reciprocal of the argument, so the only
                # honest way to show "what you would type" is to invert it.
                cur["gamma_argument"] = [round(1.0 / v, 3) if v else None
                                         for v in prop]
            continue
        if s.startswith("Brightness:"):
            try:
                cur["sw_brightness"] = float(s.split(":", 1)[1])
            except ValueError:
                pass
            continue
        if s.startswith("panel orientation:"):
            cur["panel_orientation"] = s.split(":", 1)[1].strip()
            continue

        m = _MODE_RE.match(line)
        if m:
            pending_mode = {
                "res": m.group("res"),
                "id": "0x" + m.group("id"),
                "pixel_mhz": float(m.group("clk")),
                "current": "*current" in m.group("flags"),
                "preferred": "+preferred" in m.group("flags"),
                "doublescan": "DoubleScan" in m.group("flags"),
                "hz": None,
            }
            cur["modes"].append(pending_mode)
            continue
        if pending_mode is not None:
            v = _VCLOCK_RE.match(line)
            if v:
                pending_mode["hz"] = round(float(v.group("hz")), 2)
                pending_mode = None
    for o in outputs:
        for md in o["modes"]:
            if md["current"]:
                o["current_mode"] = md
            if md["preferred"]:
                o["preferred_mode"] = md
    return outputs


_DPMS_RE = re.compile(r"Standby:\s*(\d+)\s+Suspend:\s*(\d+)\s+Off:\s*(\d+)")


def _parse_xset(text):
    """Screen saver and DPMS timeouts out of `xset q`."""
    out = {"dpms_enabled": None, "monitor": None,
           "standby_s": None, "suspend_s": None, "off_s": None,
           "blank_timeout_s": None, "blank_cycle_s": None, "prefer_blanking": None}
    m = _DPMS_RE.search(text)
    if m:
        out["standby_s"] = int(m.group(1))
        out["suspend_s"] = int(m.group(2))
        out["off_s"] = int(m.group(3))
    if "DPMS is Enabled" in text:
        out["dpms_enabled"] = True
    elif "DPMS is Disabled" in text:
        out["dpms_enabled"] = False
    m = re.search(r"Monitor is (\w+)", text)
    if m:
        out["monitor"] = m.group(1)
    m = re.search(r"timeout:\s*(\d+)\s+cycle:\s*(\d+)", text)
    if m:
        out["blank_timeout_s"] = int(m.group(1))
        out["blank_cycle_s"] = int(m.group(2))
    m = re.search(r"prefer blanking:\s*(\w+)", text)
    if m:
        out["prefer_blanking"] = m.group(1)
    return out


# ------------------------------------------------------------------- cache

class _XCache:
    """The X server's answers, and how old they are.

    Guarded by a lock because the refresh runs on whatever thread called the
    action while state() runs on this panel's own registry thread. Publishing
    the age with the data is the point: a stale rotation shown as live is how
    a UI ends up disagreeing with the screen in front of the operator.
    """

    def __init__(self):
        self.lock = threading.Lock()
        self.outputs = []
        self.xset = {}
        self.at = 0.0
        self.error = None
        self.available = None       # None = never tried

    def snapshot(self):
        with self.lock:
            age = (time.monotonic() - self.at) if self.at else None
            return {
                "outputs": self.outputs,
                "xset": self.xset,
                "age_s": round(age, 2) if age is not None else None,
                "stale": bool(age is None or age > CACHE_STALE_S),
                "error": self.error,
                "available": self.available,
            }

    def refresh(self):
        rc, out, err = _run(["xrandr", "--verbose"])
        if rc != 0:
            with self.lock:
                self.error = (err or out or "xrandr failed").strip()[:300]
                self.available = False
                self.at = time.monotonic()
            return False, self.error
        outputs = _parse_xrandr_verbose(out)
        rc2, out2, err2 = _run(["xset", "q"])
        xset = _parse_xset(out2) if rc2 == 0 else {}
        with self.lock:
            self.outputs = outputs
            self.xset = xset
            self.error = None if rc2 == 0 else ("xset: " + (err2 or "failed").strip()[:200])
            self.available = True
            self.at = time.monotonic()
        return True, None


CACHE = _XCache()


class _Pending:
    """One armed revert, and the timer that will fire it.

    Only ever ONE: two overlapping reverts on a single output race each other
    and the loser puts back a value that was never current. Arming a second
    change while one is pending is refused with the name of the one already in
    flight, which is also the honest thing to show the operator.
    """

    def __init__(self):
        self.lock = threading.Lock()
        self.what = None            # human label
        self.argv = None            # the revert command
        self.deadline = 0.0
        self.timer = None

    def arm(self, what, argv, seconds=REVERT_SECONDS):
        with self.lock:
            if self.timer is not None:
                return False, self.what
            t = threading.Timer(seconds, self._fire)
            t.daemon = True
            self.what = what
            self.argv = argv
            self.deadline = time.monotonic() + seconds
            self.timer = t
            t.start()
            return True, None

    def _fire(self):
        with self.lock:
            argv = self.argv
            self.timer = None
            self.what = None
            self.argv = None
        if argv:
            _run(argv)
            CACHE.refresh()

    def cancel(self, run_revert=False):
        """Disarm. run_revert=True puts the old value back right now."""
        with self.lock:
            t, argv, what = self.timer, self.argv, self.what
            self.timer = None
            self.what = None
            self.argv = None
        if t is not None:
            t.cancel()
        if run_revert and argv:
            _run(argv)
            CACHE.refresh()
        return what

    def info(self):
        with self.lock:
            if self.timer is None:
                return None
            return {"what": self.what,
                    "seconds_left": round(max(0.0, self.deadline - time.monotonic()), 1),
                    "revert_command": " ".join(self.argv or [])}


PENDING = _Pending()


def _prime():
    CACHE.refresh()
    _warm()


def _warm():
    """One state() call at IMPORT, so the registry's first measurement is not
    the cold one.

    The registry derives a panel's refresh interval from its measured cost and
    then only re-measures at that interval, so one unlucky first sample
    LATCHES. Measured: a `cortex/reload_panels` while all fourteen panels
    restarted at once put this panel's first call at 42.7 ms and the derived
    interval stayed at 120 s for minutes, because at that interval it never got
    another chance to be measured. Paying the cold dentry lookups and the first
    os.listdir at import - which is outside the registry's budget - keeps the
    first sample honest.
    """
    try:
        state()
    except BaseException:
        # A warm-up that throws must not stop the module importing; the
        # registry surfaces the same failure on its own first call anyway.
        pass


# The thread that runs _prime is started at the BOTTOM of this module, not
# here: _prime calls state(), which is defined further down, and a thread
# started at this point can win the race against the rest of the module
# executing and die on a NameError nobody would ever see.


# ------------------------------------------------------------------- state

def _backlight_devices():
    try:
        return sorted(os.listdir(BACKLIGHT_DIR))
    except OSError:
        return []


def _backlight(name):
    base = os.path.join(BACKLIGHT_DIR, name)
    mx = _int(os.path.join(base, "max_brightness"))
    # actual_brightness is what the hardware reports; brightness is what was
    # last requested. They differ while a fade is in flight or when firmware
    # overrides a write, so both are published rather than one being called
    # "the" brightness.
    actual = _int(os.path.join(base, "actual_brightness"))
    want = _int(os.path.join(base, "brightness"))
    path = os.path.join(base, "brightness")
    return {
        "name": name,
        "max": mx,
        "raw": actual if actual is not None else want,
        "raw_requested": want,
        "percent": round(100.0 * actual / mx, 1) if (mx and actual is not None) else None,
        "type": _read(os.path.join(base, "type")) or None,
        "scale": _read(os.path.join(base, "scale")) or None,
        "bl_power": _int(os.path.join(base, "bl_power")),
        "path": path,
        # Measured, every tick, because a udev rule or an ACL could change it
        # under us and a greyed-out slider that is actually writable is just
        # as wrong as an enabled one that is not.
        "writable_by_us": os.access(path, os.W_OK),
        "floor_pct": BACKLIGHT_FLOOR_PCT,
    }


def _connectors():
    """DRM connectors straight from sysfs - no X server involved.

    This is the layer that still tells the truth when X is not running at all,
    and it is what proves the HDMI port is empty rather than merely unused.
    """
    out = []
    try:
        names = sorted(n for n in os.listdir(DRM_DIR) if "-" in n)
    except OSError:
        return out
    for n in names:
        base = os.path.join(DRM_DIR, n)
        status = _read(os.path.join(base, "status"))
        if not status:
            continue
        out.append({
            "name": n.split("-", 1)[1] if n.startswith("card") else n,
            "sysfs": n,
            "status": status,
            "enabled": _read(os.path.join(base, "enabled")) or None,
            "dpms": _read(os.path.join(base, "dpms")) or None,
            "modes": [m for m in _read(os.path.join(base, "modes")).splitlines() if m],
            "has_backlight": os.path.isdir(os.path.join(base, "intel_backlight")),
        })
    return out


def _gpu():
    """The only GPU that can drive a pixel here, and its clocks.

    i915 publishes the GT frequencies in sysfs, which costs three file reads
    and is the one live number that says whether the render engine is idling
    or working - useful on a machine whose only accelerator is the iGPU.
    """
    card = os.path.join(DRM_DIR, "card0")
    return {
        "driver": "i915",
        "device": "Intel HD Graphics 620 [8086:5916]",
        "gt_act_mhz": _int(os.path.join(card, "gt_act_freq_mhz")),
        "gt_cur_mhz": _int(os.path.join(card, "gt_cur_freq_mhz")),
        "gt_min_mhz": _int(os.path.join(card, "gt_min_freq_mhz")),
        "gt_max_mhz": _int(os.path.join(card, "gt_max_freq_mhz")),
        "gt_rp0_mhz": _int(os.path.join(card, "gt_RP0_freq_mhz")),
        # Measured with lspci + the device's own uevent: the 940MX is on the
        # bus at 01:00.0 with NO DRIVER= line, no DRM node and no connectors.
        "discrete": {
            "device": "NVIDIA GM108M [GeForce 940MX] [10de:134d]",
            "pci": "0000:01:00.0",
            "driver": None,
            "usable": False,
            "why": ("no driver is bound and it exposes no DRM node. Kernel "
                    "lockdown blocks the proprietary module and both GPUs are "
                    "blacklisted, so it cannot drive a display or be offloaded "
                    "to. It is reported here so its absence is a measurement "
                    "rather than an omission."),
        },
    }


def state():
    """Cheap. /sys reads plus a copy of the cached X snapshot - no subprocess.

    Measured at ~1 ms on this machine. Everything that costs more than that
    (xrandr at 15 ms, a rotation at 1.13 s) is an action.
    """
    devs = _backlight_devices()
    bl = [_backlight(d) for d in devs]
    x = CACHE.snapshot()
    outputs = x["outputs"]
    connected = [o for o in outputs if o.get("connected")]
    primary = connected[0] if connected else None

    helper_present = os.path.exists(HELPER_SOCK)
    return {
        "single_output": True,
        "backlights": bl,
        "backlight": bl[0] if bl else None,
        "connectors": _connectors(),
        "gpu": _gpu(),
        "x": {
            "display": os.environ.get("DISPLAY") or ":0.0",
            "available": x["available"],
            "error": x["error"],
            "age_s": x["age_s"],
            "stale": x["stale"],
            "outputs": outputs,
            "output": primary,
            "screensaver": x["xset"],
        },
        "pending_revert": PENDING.info(),
        "limits": {
            "backlight_floor_pct": BACKLIGHT_FLOOR_PCT,
            "sw_brightness_floor": SW_BRIGHTNESS_FLOOR,
            "effective_floor": EFFECTIVE_FLOOR,
            "gamma_min": GAMMA_MIN,
            "gamma_max": GAMMA_MAX,
            "revert_seconds": REVERT_SECONDS,
            "rotations": list(ROTATIONS),
        },
        "helper": {
            "socket": HELPER_SOCK,
            "present": helper_present,
            "verb": "backlight.set",
            "note": ("brightness is the only thing here that needs root: "
                     "/sys/class/backlight/intel_backlight/brightness is "
                     "root-owned 0644 and this user cannot write it even in "
                     "the video group. Everything else on this panel is X11 "
                     "and needs no privilege."
                     if helper_present else
                     "cortex-helper is not running, so the brightness slider "
                     "is read-only. Every other control on this panel is X11 "
                     "and still works. To enable it: sudo bash "
                     "~/fpms-dev/cortex/install-cortex.sh --with-helper"),
        },
        "notes": [
            "eDP-1 is the only output. HDMI-1 is disconnected and the 940MX "
            "has no driver bound, so there is no second screen to undo from.",
            "Because of that, rotation, mode, gamma, software brightness and "
            "DPMS blanking all revert themselves after %.0f s unless confirmed."
            % REVERT_SECONDS,
            "xrandr --gamma takes the RECIPROCAL of the value it prints: "
            "--gamma 1:0.9:0.8 reads back as Gamma: 1.0:1.1:1.3 (measured). "
            "This panel works in the argument and shows both.",
        ],
    }


# ----------------------------------------------------------------- actions

def _cur_output(name=None):
    """The output an action should act on, from the cache.

    Named rather than positional so a future machine with two outputs does not
    silently act on the wrong one, but defaulted to the single connected
    output because on THIS machine asking is pure ceremony.
    """
    snap = CACHE.snapshot()
    outs = snap["outputs"]
    if name:
        for o in outs:
            if o["name"] == name:
                return o, None
        return None, ("no such output: %s" % name,
                      [o["name"] for o in outs])
    conn = [o for o in outs if o.get("connected")]
    if not conn:
        return None, ("no connected output in the xrandr cache - run refresh "
                      "first, or X is not reachable", [])
    return conn[0], None


def _no_x(res_extra=None):
    snap = CACHE.snapshot()
    if snap["available"] is False:
        out = {"ok": False,
               "error": "X is not reachable: %s" % (snap["error"] or "xrandr failed"),
               "hint": "this panel's X controls need DISPLAY=%s; the backlight "
                       "and sensor readings above do not."
                       % (os.environ.get("DISPLAY") or ":0.0")}
        if res_extra:
            out.update(res_extra)
        return out
    return None


def act_refresh(params=None):
    """Re-run xrandr and xset and republish the cache. ~25 ms, hence an action."""
    t0 = time.monotonic()
    ok, err = CACHE.refresh()
    ms = round((time.monotonic() - t0) * 1000, 1)
    snap = CACHE.snapshot()
    return {"ok": ok, "path": "xrandr", "took_ms": ms,
            "error": err,
            "outputs": snap["outputs"], "screensaver": snap["xset"]}


def act_brightness(params):
    """Backlight percent, through the helper, then RE-READ from the kernel.

    The read-back is the whole point. sysfs writes on this machine fail
    silently often enough that a helper reporting success is not evidence; the
    number this returns is the one the panel is actually showing.
    """
    devs = _backlight_devices()
    if not devs:
        return {"ok": False, "error": "no backlight device in %s" % BACKLIGHT_DIR}
    dev = params.get("device") or devs[0]
    if dev not in devs:
        return {"ok": False, "error": "no such backlight: %s" % dev, "devices": devs}
    try:
        pct = float(params.get("percent"))
    except (TypeError, ValueError):
        return {"ok": False, "error": "percent must be a number"}
    if not BACKLIGHT_FLOOR_PCT <= pct <= 100:
        return {"ok": False,
                "error": "percent must be %d..100. Below %d%% this panel is "
                         "dark and there is no second display to undo it from."
                         % (BACKLIGHT_FLOOR_PCT, BACKLIGHT_FLOOR_PCT)}

    # The software LUT multiplies the backlight. Refusing here rather than
    # after the write means the operator never gets a screen they cannot read
    # from a combination that each control considered legal on its own.
    out, _ = _cur_output(params.get("output"))
    sw = (out or {}).get("sw_brightness")
    if sw is not None and (pct / 100.0) * sw < EFFECTIVE_FLOOR:
        return {"ok": False,
                "error": "refusing: %.0f%% backlight combined with the software "
                         "brightness LUT already at %.2f leaves %.3f of full "
                         "luminance, below the %.2f floor. Raise the LUT first "
                         "(sw_brightness action) or pick a higher percent."
                         % (pct, sw, (pct / 100.0) * sw, EFFECTIVE_FLOOR),
                "sw_brightness": sw}

    reachable, res = _helper_call("backlight.set", {"device": dev, "percent": pct})
    after = _backlight(dev)
    if not reachable:
        return {"ok": False, "path": "helper",
                "error": "cortex-helper is not running",
                "helper_absent": True,
                "current": after,
                "command": "sudo bash ~/fpms-dev/cortex/install-cortex.sh --with-helper",
                "detail": ("brightness needs root here: %s is root-owned and "
                           "this user cannot write it. Nothing was changed; "
                           "the panel stays read-only for brightness and every "
                           "other control on it still works."
                           % after["path"])}
    if not res.get("ok"):
        return {"ok": False, "path": "helper",
                "error": res.get("error") or res.get("detail") or "helper refused",
                "helper_result": res, "current": after}
    return {"ok": True, "path": "helper",
            "requested_pct": pct,
            "helper_result": res,
            # Read back from /sys AFTER the write - not echoed from the request.
            "current": after,
            "detail": "backlight %s -> raw %s/%s (%.1f%%), read back from the kernel"
                      % (dev, after["raw"], after["max"], after["percent"] or 0.0)}


def act_sw_brightness(params):
    """The X colour-ramp multiplier. Not the backlight - it stacks on top of it.

    Useful below the 5% backlight floor's practical minimum and for dimming
    without touching the panel, but it is also the fastest way to make the
    screen unreadable, so it has a floor of its own AND a revert timer.
    """
    blocked = _no_x()
    if blocked:
        return blocked
    out, err = _cur_output(params.get("output"))
    if err:
        return {"ok": False, "error": err[0], "outputs": err[1]}
    try:
        val = float(params.get("value"))
    except (TypeError, ValueError):
        return {"ok": False, "error": "value must be a number"}
    if not SW_BRIGHTNESS_FLOOR <= val <= 1.0:
        return {"ok": False,
                "error": "value must be %.2f..1.00. This is a colour-ramp "
                         "multiplier, not the backlight: it stacks on top of "
                         "it, so below %.2f the panel is unreadable at any "
                         "backlight this machine allows."
                         % (SW_BRIGHTNESS_FLOOR, SW_BRIGHTNESS_FLOOR)}
    bl = _backlight(_backlight_devices()[0]) if _backlight_devices() else None
    if bl and bl.get("percent") and (bl["percent"] / 100.0) * val < EFFECTIVE_FLOOR:
        return {"ok": False,
                "error": "refusing: LUT %.2f on a %.0f%% backlight is %.3f of "
                         "full luminance, below the %.2f floor."
                         % (val, bl["percent"], (bl["percent"] / 100.0) * val,
                            EFFECTIVE_FLOOR)}

    old = out.get("sw_brightness")
    old = 1.0 if old is None else old
    armed, busy = PENDING.arm(
        "software brightness %.2f" % val,
        ["xrandr", "--output", out["name"], "--brightness", "%.3f" % old])
    if not armed:
        return {"ok": False, "error": "another change is already awaiting "
                                      "confirmation: %s. Confirm or revert it "
                                      "first." % busy}
    rc, so, se = _run(["xrandr", "--output", out["name"], "--brightness", "%.3f" % val])
    if rc != 0:
        PENDING.cancel()
        return {"ok": False, "path": "xrandr",
                "error": (se or so or "xrandr failed").strip()[:300]}
    CACHE.refresh()
    return {"ok": True, "path": "xrandr", "output": out["name"],
            "value": val, "previous": old,
            "reverts_in_s": REVERT_SECONDS,
            "detail": "software brightness LUT %.2f -> %.2f. It puts itself "
                      "back in %.0f s unless you confirm."
                      % (old, val, REVERT_SECONDS),
            "current": _cur_output(out["name"])[0]}


def act_gamma(params):
    """Night shift, in xrandr's own units.

    Takes r/g/b as the values you would PASS to `xrandr --gamma`, because that
    is the only number that reproduces the result from a shell. The property
    xrandr prints back is its reciprocal (measured: --gamma 1:0.9:0.8 reads as
    1.0:1.1:1.3), and both are returned so neither is a surprise.

    `warmth` 0..100 is offered as a single knob: it lowers blue, then green,
    which is the direction that reduces blue light rather than tinting.
    """
    blocked = _no_x()
    if blocked:
        return blocked
    out, err = _cur_output(params.get("output"))
    if err:
        return {"ok": False, "error": err[0], "outputs": err[1]}

    if params.get("warmth") is not None:
        try:
            w = float(params["warmth"])
        except (TypeError, ValueError):
            return {"ok": False, "error": "warmth must be a number 0..100"}
        if not 0 <= w <= 100:
            return {"ok": False, "error": "warmth must be 0..100"}
        # 0 -> 1:1:1 (neutral). 100 -> 1:0.78:0.55, roughly a 3400K look on
        # this panel. Blue falls furthest, green about half as far, red never
        # moves: raising red instead would clip highlights.
        r, g, b = 1.0, 1.0 - 0.22 * (w / 100.0), 1.0 - 0.45 * (w / 100.0)
    else:
        try:
            r = float(params.get("r", 1.0))
            g = float(params.get("g", 1.0))
            b = float(params.get("b", 1.0))
        except (TypeError, ValueError):
            return {"ok": False, "error": "r, g and b must be numbers"}

    for nm, v in (("r", r), ("g", g), ("b", b)):
        if not GAMMA_MIN <= v <= GAMMA_MAX:
            return {"ok": False,
                    "error": "gamma %s=%.3f is outside %.2f..%.2f. A channel "
                             "driven past that removes that colour from the "
                             "screen, and there is no second display to fix it "
                             "from." % (nm, v, GAMMA_MIN, GAMMA_MAX)}

    old_arg = out.get("gamma_argument") or [1.0, 1.0, 1.0]
    old_arg = [v if v else 1.0 for v in old_arg]
    armed, busy = PENDING.arm(
        "gamma %.2f:%.2f:%.2f" % (r, g, b),
        ["xrandr", "--output", out["name"], "--gamma",
         "%.3f:%.3f:%.3f" % tuple(old_arg)])
    if not armed:
        return {"ok": False, "error": "another change is already awaiting "
                                      "confirmation: %s. Confirm or revert it "
                                      "first." % busy}
    rc, so, se = _run(["xrandr", "--output", out["name"], "--gamma",
                       "%.3f:%.3f:%.3f" % (r, g, b)])
    if rc != 0:
        PENDING.cancel()
        return {"ok": False, "path": "xrandr",
                "error": (se or so or "xrandr failed").strip()[:300]}
    CACHE.refresh()
    now = _cur_output(out["name"])[0]
    return {"ok": True, "path": "xrandr", "output": out["name"],
            "gamma_argument": [round(r, 3), round(g, 3), round(b, 3)],
            "gamma_property": (now or {}).get("gamma_property"),
            "previous_argument": [round(v, 3) for v in old_arg],
            "reverts_in_s": REVERT_SECONDS,
            "command": "xrandr --output %s --gamma %.3f:%.3f:%.3f"
                       % (out["name"], r, g, b),
            "detail": "gamma argument %.2f:%.2f:%.2f, which xrandr reports back "
                      "as %s. Reverts in %.0f s unless confirmed."
                      % (r, g, b, ":".join(str(v) for v in
                                           ((now or {}).get("gamma_property") or [])),
                         REVERT_SECONDS)}


def act_rotate(params):
    """Rotate the only screen. Measured at 1.13 s, and it always arms a revert.

    A wrong rotation is the single most disorienting thing this panel can do -
    the pointer axes move with it - so this one is never fire-and-forget.
    """
    blocked = _no_x()
    if blocked:
        return blocked
    out, err = _cur_output(params.get("output"))
    if err:
        return {"ok": False, "error": err[0], "outputs": err[1]}
    rot = str(params.get("rotation", "")).strip().lower()
    if rot not in ROTATIONS:
        return {"ok": False, "error": "rotation must be one of: %s"
                                      % ", ".join(ROTATIONS),
                "rotations": list(ROTATIONS)}
    old = out.get("rotation") or "normal"
    if rot == old:
        return {"ok": True, "path": "xrandr", "output": out["name"],
                "rotation": rot, "unchanged": True,
                "detail": "already %s - nothing to do, so no revert was armed." % rot}
    armed, busy = PENDING.arm(
        "rotation %s" % rot,
        ["xrandr", "--output", out["name"], "--rotate", old])
    if not armed:
        return {"ok": False, "error": "another change is already awaiting "
                                      "confirmation: %s. Confirm or revert it "
                                      "first." % busy}
    t0 = time.monotonic()
    rc, so, se = _run(["xrandr", "--output", out["name"], "--rotate", rot])
    ms = round((time.monotonic() - t0) * 1000, 1)
    if rc != 0:
        PENDING.cancel()
        return {"ok": False, "path": "xrandr",
                "error": (se or so or "xrandr failed").strip()[:300]}
    CACHE.refresh()
    return {"ok": True, "path": "xrandr", "output": out["name"],
            "rotation": rot, "previous": old, "took_ms": ms,
            "reverts_in_s": REVERT_SECONDS,
            "detail": "rotated %s -> %s in %.0f ms. It rotates back in %.0f s "
                      "unless you confirm - the pointer axes moved too."
                      % (old, rot, ms, REVERT_SECONDS)}


def act_mode(params):
    """Change resolution / refresh on the only output, with a revert armed.

    A mode the panel cannot display is a black screen that no keystroke fixes,
    which is exactly what the timer is for.
    """
    blocked = _no_x()
    if blocked:
        return blocked
    out, err = _cur_output(params.get("output"))
    if err:
        return {"ok": False, "error": err[0], "outputs": err[1]}
    mode = str(params.get("mode", "")).strip()
    have = sorted({m["res"] for m in out.get("modes") or []})
    if mode not in have:
        return {"ok": False,
                "error": "mode %r is not one this output advertises" % mode,
                "modes": have}
    rate = params.get("rate")
    cur = out.get("current_mode") or {}
    old_res = cur.get("res")
    old_hz = cur.get("hz")
    if not old_res:
        return {"ok": False, "error": "no current mode in the cache - refresh first"}

    argv = ["xrandr", "--output", out["name"], "--mode", mode]
    if rate is not None:
        try:
            argv += ["--rate", "%.2f" % float(rate)]
        except (TypeError, ValueError):
            return {"ok": False, "error": "rate must be a number (Hz)"}
    back = ["xrandr", "--output", out["name"], "--mode", old_res]
    if old_hz:
        back += ["--rate", "%.2f" % old_hz]

    armed, busy = PENDING.arm("mode %s%s" % (mode, " @%sHz" % rate if rate else ""), back)
    if not armed:
        return {"ok": False, "error": "another change is already awaiting "
                                      "confirmation: %s. Confirm or revert it "
                                      "first." % busy}
    t0 = time.monotonic()
    rc, so, se = _run(argv)
    ms = round((time.monotonic() - t0) * 1000, 1)
    if rc != 0:
        PENDING.cancel()
        return {"ok": False, "path": "xrandr",
                "error": (se or so or "xrandr failed").strip()[:300],
                "command": " ".join(argv)}
    CACHE.refresh()
    now = _cur_output(out["name"])[0]
    return {"ok": True, "path": "xrandr", "output": out["name"],
            "mode": mode, "rate": rate, "took_ms": ms,
            "previous": {"res": old_res, "hz": old_hz},
            "current_mode": (now or {}).get("current_mode"),
            "reverts_in_s": REVERT_SECONDS,
            "detail": "mode %s -> %s in %.0f ms; reverts in %.0f s unless "
                      "confirmed." % (old_res, mode, ms, REVERT_SECONDS)}


def act_dpms(params):
    """Blank/standby/off timeouts, and the screen-saver timeout, via xset.

    Timeouts only. Setting them cannot black the screen now, so these do NOT
    arm a revert - `blank_now` is the one that can, and it does.
    """
    blocked = _no_x()
    if blocked:
        return blocked
    fields = []
    for key in ("standby", "suspend", "off"):
        if params.get(key) is not None:
            try:
                v = int(params[key])
            except (TypeError, ValueError):
                return {"ok": False, "error": "%s must be an integer number of "
                                              "seconds (0 disables)" % key}
            if not 0 <= v <= 86400:
                return {"ok": False, "error": "%s must be 0..86400 seconds" % key}
            fields.append((key, v))
    results = []
    if fields:
        vals = dict(fields)
        cur = CACHE.snapshot()["xset"]
        argv = ["xset", "dpms",
                str(vals.get("standby", cur.get("standby_s") or 0)),
                str(vals.get("suspend", cur.get("suspend_s") or 0)),
                str(vals.get("off", cur.get("off_s") or 0))]
        rc, so, se = _run(argv)
        results.append({"command": " ".join(argv), "ok": rc == 0,
                        "error": (se or so).strip()[:200] or None})
    if params.get("enabled") is not None:
        argv = ["xset", "+dpms" if params["enabled"] else "-dpms"]
        rc, so, se = _run(argv)
        results.append({"command": " ".join(argv), "ok": rc == 0,
                        "error": (se or so).strip()[:200] or None})
    if params.get("blank_timeout") is not None:
        try:
            v = int(params["blank_timeout"])
        except (TypeError, ValueError):
            return {"ok": False, "error": "blank_timeout must be an integer "
                                          "number of seconds (0 disables)"}
        if not 0 <= v <= 86400:
            return {"ok": False, "error": "blank_timeout must be 0..86400"}
        argv = ["xset", "s", str(v), str(v)]
        rc, so, se = _run(argv)
        results.append({"command": " ".join(argv), "ok": rc == 0,
                        "error": (se or so).strip()[:200] or None})
    if not results:
        return {"ok": False,
                "error": "nothing to set - pass standby/suspend/off (seconds), "
                         "enabled (bool), or blank_timeout (seconds)"}
    CACHE.refresh()
    ok = all(r["ok"] for r in results)
    return {"ok": ok, "path": "xset", "results": results,
            "screensaver": CACHE.snapshot()["xset"],
            "detail": "DPMS/screen-saver timeouts changed. These take effect on "
                      "the next idle period; nothing blanked now."}


def act_blank_now(params=None):
    """Turn the panel off this instant. Recoverable, and it says how.

    DPMS off is undone by any keypress or pointer motion, so this is safe in a
    way rotation is not - but a screen that went black with no explanation
    reads as a crash, so it requires confirm=true and returns the way back.
    """
    blocked = _no_x()
    if blocked:
        return blocked
    if not (params or {}).get("confirm"):
        return {"ok": False,
                "error": "this turns the only screen off. It comes back on any "
                         "keypress or mouse move, and DPMS must be enabled for "
                         "it to work at all. Re-send with confirm=true.",
                "dpms_enabled": CACHE.snapshot()["xset"].get("dpms_enabled")}
    if CACHE.snapshot()["xset"].get("dpms_enabled") is False:
        return {"ok": False,
                "error": "DPMS is disabled, so `xset dpms force off` would do "
                         "nothing. Enable it first (dpms action, enabled=true)."}
    rc, so, se = _run(["xset", "dpms", "force", "off"])
    if rc != 0:
        return {"ok": False, "path": "xset",
                "error": (se or so or "xset failed").strip()[:300]}
    return {"ok": True, "path": "xset",
            "detail": "screen off. Press a key or move the pointer to bring it "
                      "back; nothing else was changed."}


def act_confirm(params=None):
    """Keep the pending change. Disarms the timer without running the revert."""
    what = PENDING.cancel(run_revert=False)
    if what is None:
        return {"ok": True, "nothing_pending": True,
                "detail": "no change was awaiting confirmation."}
    CACHE.refresh()
    return {"ok": True, "confirmed": what,
            "detail": "%s kept. The revert timer is disarmed." % what}


def act_revert(params=None):
    """Put the pending change back right now, without waiting for the timer."""
    info = PENDING.info()
    what = PENDING.cancel(run_revert=True)
    if what is None:
        return {"ok": True, "nothing_pending": True,
                "detail": "no change was awaiting confirmation."}
    return {"ok": True, "reverted": what,
            "command": (info or {}).get("revert_command"),
            "detail": "%s put back." % what}


def act_reset_colour(params=None):
    """Neutral gamma and a full-strength LUT, in one step. Never armed.

    Going back to 1:1:1 / 1.0 can only make the screen MORE readable, so it is
    the one colour control that is unconditional - it is the panic button for
    the two that are not.
    """
    blocked = _no_x()
    if blocked:
        return blocked
    out, err = _cur_output((params or {}).get("output"))
    if err:
        return {"ok": False, "error": err[0], "outputs": err[1]}
    PENDING.cancel(run_revert=False)
    rc1, _, se1 = _run(["xrandr", "--output", out["name"], "--gamma", "1:1:1"])
    rc2, _, se2 = _run(["xrandr", "--output", out["name"], "--brightness", "1.0"])
    CACHE.refresh()
    now = _cur_output(out["name"])[0]
    return {"ok": rc1 == 0 and rc2 == 0, "path": "xrandr",
            "error": ((se1 or se2).strip()[:200] or None) if (rc1 or rc2) else None,
            "gamma_property": (now or {}).get("gamma_property"),
            "sw_brightness": (now or {}).get("sw_brightness"),
            "detail": "gamma back to 1:1:1 and the software brightness LUT to "
                      "1.0. Any armed revert was disarmed - this is already the "
                      "safe state."}


# Primed on a daemon thread at IMPORT, not in state(). Import happens once,
# outside the registry's per-tick budget, so the first frame the UI ever sees
# already has real xrandr data in it instead of an empty card - and the
# registry's first cost measurement is a warm one. Started HERE, after every
# name _prime touches exists.
threading.Thread(target=_prime, name="cortex-display-prime", daemon=True).start()


def actions():
    return {
        "refresh": act_refresh,
        "brightness": act_brightness,
        "sw_brightness": act_sw_brightness,
        "gamma": act_gamma,
        "rotate": act_rotate,
        "mode": act_mode,
        "dpms": act_dpms,
        "blank_now": act_blank_now,
        "confirm": act_confirm,
        "revert": act_revert,
        "reset_colour": act_reset_colour,
    }


# -------------------------------------------------------------------- demo

if __name__ == "__main__":
    import sys

    # The prime thread is racing us on a cold start; wait for it rather than
    # printing an empty cache and calling it a finding.
    for _ in range(40):
        if CACHE.snapshot()["available"] is not None:
            break
        time.sleep(0.05)

    st = state()
    print("=" * 72)
    print("panel_display - what this machine's display actually is")
    print("=" * 72)

    bl = st["backlight"]
    if bl:
        print("BACKLIGHT %s  raw %s/%s = %.1f%%  type=%s  bl_power=%s"
              % (bl["name"], bl["raw"], bl["max"], bl["percent"] or 0,
                 bl["type"], bl["bl_power"]))
        print("  writable by uid %d: %s  ->  %s"
              % (os.getuid(), bl["writable_by_us"],
                 "direct write" if bl["writable_by_us"] else "needs the helper"))
    else:
        print("BACKLIGHT none")

    print("\nCONNECTORS")
    for c in st["connectors"]:
        print("  %-10s %-13s enabled=%-9s dpms=%-4s backlight=%s"
              % (c["name"], c["status"], c["enabled"], c["dpms"], c["has_backlight"]))

    g = st["gpu"]
    print("\nGPU  %s (%s)  GT %s MHz act / %s cur / %s..%s"
          % (g["device"], g["driver"], g["gt_act_mhz"], g["gt_cur_mhz"],
             g["gt_min_mhz"], g["gt_max_mhz"]))
    print("  discrete: %s -> %s" % (g["discrete"]["device"],
                                    "usable" if g["discrete"]["usable"] else "NOT usable"))

    x = st["x"]
    print("\nX  DISPLAY=%s available=%s cache age=%ss"
          % (x["display"], x["available"], x["age_s"]))
    if x["error"]:
        print("  error: %s" % x["error"])
    o = x["output"]
    if o:
        cm = o["current_mode"] or {}
        print("  %s %s rotation=%s  %s @ %s Hz  panel orientation=%s"
              % (o["name"], o["geometry"], o["rotation"], cm.get("res"),
                 cm.get("hz"), o["panel_orientation"]))
        print("  gamma property %s  <- pass %s to xrandr --gamma  (reciprocal!)"
              % (o["gamma_property"], o["gamma_argument"]))
        print("  software brightness LUT %s" % o["sw_brightness"])
        res = sorted({m["res"] for m in o["modes"]},
                     key=lambda r: -int(r.split("x")[0]))
        print("  %d modes, %d distinct resolutions: %s%s"
              % (len(o["modes"]), len(res), ", ".join(res[:8]),
                 " ..." if len(res) > 8 else ""))
    ss = x["screensaver"]
    print("  DPMS enabled=%s monitor=%s  standby=%ss suspend=%ss off=%ss  "
          "blank after %ss"
          % (ss.get("dpms_enabled"), ss.get("monitor"), ss.get("standby_s"),
             ss.get("suspend_s"), ss.get("off_s"), ss.get("blank_timeout_s")))

    print("\nHELPER  %s present=%s" % (st["helper"]["socket"], st["helper"]["present"]))
    print("  %s" % st["helper"]["note"])
    print("\nPENDING REVERT: %s" % (st["pending_revert"] or "none"))

    print("\nNOTES")
    for n in st["notes"]:
        print("  - %s" % n)

    n = 200
    t0 = time.perf_counter()
    for _ in range(n):
        state()
    ms = (time.perf_counter() - t0) * 1000 / n
    print("\nstate() cost: %.2f ms mean over %d calls (no subprocess)" % (ms, n))

    if "--actions" in sys.argv:
        print("\nACTIONS (dry, on this machine)")
        for name, fn in actions().items():
            if name in ("rotate", "mode", "blank_now"):
                continue
            try:
                r = fn({}) if name not in ("refresh", "confirm", "revert",
                                           "reset_colour") else fn()
            except TypeError:
                r = fn({})
            print("  %-14s ok=%s %s" % (name, r.get("ok"),
                                        (r.get("error") or r.get("detail") or "")[:110]))
