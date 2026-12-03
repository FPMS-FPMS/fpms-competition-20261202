#!/usr/bin/env python3
"""
FPMS Cortex - LED STUDIO panel backend.

WHAT THIS HARDWARE IS (measured on this machine, not assumed)
-------------------------------------------------------------
/sys/class/leds holds exactly four devices:

    input0::capslock     max_brightness = 1     binary
    input0::numlock      max_brightness = 1     binary
    input0::scrolllock   max_brightness = 1     binary
    mmc0::               max_brightness = 255   graded (card-reader LED)

There is no RGB, no addressable strip and no per-key backlight on this
laptop. COLOUR IS PHYSICALLY IMPOSSIBLE and this panel never pretends
otherwise - there is no colour field anywhere in this contract.

What the hardware does have is precise kernel-timed switching. The three
indicators support the `pattern` LED trigger, which is driven by an hrtimer
inside the kernel, so a chase or a morse message costs zero userspace CPU and
keeps accurate time. The expressive axes that are REAL here are:

    which LED      3 positions, so movement along a row
    when           kernel pattern trigger, 4 ms grain
    how long       per-step durations
    brightness     0-255, but ONLY on mmc0::

hr_pattern vs pattern
---------------------
Both exist. `pattern` is PATTERN_TYPE_SW, a jiffies-based timer_list; this
image is CONFIG_HZ=250 so every duration is rounded UP to 4 ms. `hr_pattern`
is PATTERN_TYPE_HR, an hrtimer, with no rounding. The jiffies path is what
let three LEDs that should share a period end up with different ones - a
documented finding on this project: a chase drifting a full slot out of step
in about nine seconds. This module PREFERS hr_pattern, and additionally snaps
every duration to the 4 ms quantum so the output is correct on either path.
Both attribute files only APPEAR once the pattern trigger is active, so their
presence is probed through the trigger list, not through os.path.exists.

WHO OWNS THE LEDS
-----------------
This machine already runs `fpms-lightsd` (see /usr/local/sbin/fpms-lightsd),
which owns the three indicators and re-applies its chosen effect every 30 s.
Two writers fighting over /sys/class/leds/*/trigger makes the indicator row
meaningless, and on a ground station that row is how the operator knows the
robot link is alive. So this panel does NOT write those three LEDs behind the
daemon's back. It has two clearly separated tiers:

  TIER 1  cooperative, works right now, NO ROOT.
          Effects are requested over the daemon's unix socket
          (/run/fpms/lights.sock, mode 0666). The daemon stays the single
          writer, so there is no race by construction.

  TIER 2  arbitrary patterns, the VU meter and mmc0:: brightness. These need
          root, because writing /sys/class/leds/*/ does. THIS MODULE NEVER
          ESCALATES. It takes two routes, in order:
            a) if cortex-helper is running (/run/fpms/cortex.sock, the one
               authorised root component in Cortex), it asks that - a fixed
               set of verbs with allowlisted parameters, no shell string
               anywhere. Asking a separately installed root service is not
               self-escalation;
            b) otherwise it generates the exact pattern text and the exact
               command, records a restore point, and hands them back for a
               human to run. Nothing is attempted.
          Every action that needs root says so in its result.

Tier 2 also requires QUIESCING the daemon first, and the clean way to do that
is verified in-tree: sending `off` puts fpms-lightsd in mode=manual with no
pinned effect, and its guard tick then returns without writing anything.
`guard` hands ownership back. Stopping the unit works too - it restores the
lock keys from its SIGTERM handler - but `off` is reversible without root.

SILENT WRITE FAILURES
---------------------
Writes to /sys on this machine can fail silently (documented house rule:
kernel lockdown, unsupported trigger, read-only sysfs). Every write this
module performs goes through _write_verified(), which reads the value back
and compares. A write whose read-back does not match is reported as a
failure, never as a working light.

NEVER STUCK
-----------
Before the first hardware change, _save_restore_point() atomically writes the
current trigger and brightness of every LED to

    ~/.local/state/fpms-cortex/leds-restore.json

plus a dependency-free shell script next to it. `restore` replays it. Because
the snapshot is on disk before anything is touched, recovery works after a
crash, a kill -9, or a reboot - it does not depend on this process living
long enough to run a finally block.

CONTRACT
--------
    state()   -> dict
    actions() -> {name: callable(params: dict) -> dict}

Python 3.13 standard library only.
"""

from __future__ import annotations

import json
import os
import re
import socket
import subprocess
import sys
import time

LED_DIR = "/sys/class/leds"
SOCK = "/run/fpms/lights.sock"

# cortex-helper is the ONLY root component in Cortex (see cortex_helper.py).
# It listens on a unix socket, mode 0660 group aryan, and accepts a fixed set
# of VERBS with allowlisted parameters - never a shell string. Using it is not
# self-escalation: it is a separately installed, separately authorised root
# service that this panel asks politely. When it is absent, every privileged
# action degrades to reporting the exact command, and nothing is attempted.
HELPER_SOCK = "/run/fpms/cortex.sock"

# Limits imposed by cortex-helper's own validators, not by the kernel:
#   v_led_pattern accepts 1..64 pairs, and writes `pattern` (the jiffies
#   path), not `hr_pattern`. That is the drifting timebase, so every duration
#   this module emits is snapped to QUANTUM_MS and chases are built from a
#   shared frame table - which makes them correct on that path anyway.
HELPER_MAX_PAIRS = 64
DAEMON_STATE = "/run/fpms/lights.state"
LIGHTS_CONF = "/etc/fpms/lights.conf"
FPMS_LIB = "/usr/local/lib/fpms"

STATE_DIR = os.path.join(
    os.environ.get("XDG_STATE_HOME") or os.path.expanduser("~/.local/state"),
    "fpms-cortex",
)
RESTORE_JSON = os.path.join(STATE_DIR, "leds-restore.json")
RESTORE_SH = os.path.join(STATE_DIR, "leds-restore.sh")

# The jiffy grain of the shipped kernel (CONFIG_HZ=250). Every duration this
# module emits is a multiple of this, so the software `pattern` path never
# rounds and the timing is identical on the hrtimer path.
QUANTUM_MS = 4

# The sysfs pattern write is bounded by one page. The in-tree engine caps
# morse at 100 steps; the same cap applies to everything generated here.
MAX_STEPS = 100

# The stock chase step used by fpms_lights, and therefore the centre detent of
# the speed slider. Keeping these identical means speed=50 through this panel
# and a plain `fpms-lights chase` produce the same timing.
STOCK_STEP_MS = 110

# Short names of the indicator row, in physical left-to-right order. This is
# overridable in /etc/fpms/lights.conf and is read from there when present, so
# a chase sweeps rather than jumps.
DEFAULT_ORDER = ["capslock", "numlock", "scrolllock"]

PALETTE = {"bg": "#0b0f14", "accent": "#ff6b1a", "cool": "#3fb9d8", "fg": "#e8edf3"}


# ---------------------------------------------------------------------------
# The canonical effect engine.
#
# /usr/local/lib/fpms/fpms_lights.py is what fpms-lightsd actually runs. When
# it is importable we use it, so the browser preview and the hardware are
# driven by ONE generator and cannot diverge. The vendored fallback below
# keeps the panel working on a machine where the library is absent.
# ---------------------------------------------------------------------------

_FL = None
_FL_ERR = None
if os.path.isdir(FPMS_LIB):
    if FPMS_LIB not in sys.path:
        sys.path.insert(0, FPMS_LIB)
    try:
        import fpms_lights as _FL  # type: ignore
    except Exception as exc:  # pragma: no cover - import guard
        _FL = None
        _FL_ERR = repr(exc)
else:
    _FL_ERR = "%s is not present" % FPMS_LIB


def snap(ms: int) -> int:
    """Round a duration up to the jiffy grain, so the kernel does not."""
    q = QUANTUM_MS
    return max(q, ((int(ms) + q - 1) // q) * q)


MORSE = {
    "A": ".-", "B": "-...", "C": "-.-.", "D": "-..", "E": ".", "F": "..-.",
    "G": "--.", "H": "....", "I": "..", "J": ".---", "K": "-.-", "L": ".-..",
    "M": "--", "N": "-.", "O": "---", "P": ".--.", "Q": "--.-", "R": ".-.",
    "S": "...", "T": "-", "U": "..-", "V": "...-", "W": ".--", "X": "-..-",
    "Y": "-.--", "Z": "--..", "0": "-----", "1": ".----", "2": "..---",
    "3": "...--", "4": "....-", "5": ".....", "6": "-....", "7": "--...",
    "8": "---..", "9": "----.",
}
UNIT_MS = 110


def morse_pattern(text, unit_ms: int = UNIT_MS):
    """International morse: dit=1, dah=3, symbol gap=1, letter gap=3, word=7.

    Returns None when `text` contains nothing encodable, so the caller can
    refuse rather than silently blink gibberish.
    """
    seq = []
    words = [w for w in str(text).upper().split() if w]
    encodable = False
    for word in words:
        letters = [c for c in word if c in MORSE]
        if not letters:
            continue
        encodable = True
        for li, ch in enumerate(letters):
            code = MORSE[ch]
            for si, sym in enumerate(code):
                seq.append((1, unit_ms * (3 if sym == "-" else 1)))
                if si != len(code) - 1:
                    seq.append((0, unit_ms))
            if li != len(letters) - 1:
                seq.append((0, unit_ms * 3))
        seq.append((0, unit_ms * 7))
    if not encodable:
        return None
    seq[-1] = (0, unit_ms * 10)
    return seq[:MAX_STEPS]


def _chase_patterns(order, step_ms, slots):
    """Phase-offset patterns so `order` sweeps through `slots`.

    THE TUPLES ARE DELIBERATELY NOT MERGED. Collapsing adjacent off-steps
    (so an LED lit only in slot 0 gets "1 T 0 2T" instead of "1 T 0 T 0 T")
    is what broke the chase historically: on a jiffies timebase every tuple
    rounds up independently, so patterns with different tuple counts
    accumulate different rounding and their periods diverge - 4 ms per cycle
    at step 110, which is a full slot of drift in about nine seconds.

    Emitting one shared frame table - identical tuple count, identical
    durations, only the brightness column differing - makes the quantisation
    identical BY CONSTRUCTION. There is no arithmetic left in which the three
    LEDs could differ.
    """
    step = snap(step_ms)
    return {name: [(1 if s == i else 0, step) for s in slots]
            for i, name in enumerate(order)}


def _effect_vendored(name, order, arg=None, step_ms=None):
    """Fallback generator, used only when fpms_lights is not importable."""
    n = len(order)
    if n == 0:
        return None
    t = step_ms or 110
    if name == "strobe":
        p = [(1, 35), (0, 60), (1, 35), (0, 450)]
        return {k: p for k in order}
    if name == "chase":
        return _chase_patterns(order, t, list(range(n)))
    if name == "chase-fast":
        return _chase_patterns(order, max(1, t // 2), list(range(n)))
    if name == "reverse":
        return _chase_patterns(order, t, list(range(n - 1, -1, -1)))
    if name == "pingpong":
        slots = list(range(n)) + list(range(n - 2, 0, -1)) or [0]
        return _chase_patterns(order, t, slots)
    if name == "pulse":
        # A blink, not a fade. The LEDs are binary and this will not claim
        # otherwise.
        return {k: [(1, 700), (0, 700)] for k in order}
    if name == "alert":
        return {k: ([(1, 120), (0, 120)] if i % 2 == 0 else [(0, 120), (1, 120)])
                for i, k in enumerate(order)}
    if name == "police":
        out = {}
        for i, k in enumerate(order):
            if i == 0:
                out[k] = [(1, 60), (0, 60), (1, 60), (0, 300)]
            elif i == n - 1:
                out[k] = [(0, 240), (1, 60), (0, 60), (1, 60), (0, 60)]
            else:
                out[k] = [(0, 480)]
        return out
    if name == "heartbeat":
        return {k: [(1, 90), (0, 130), (1, 90), (0, 900)] for k in order}
    if name == "flicker":
        seed = [70, 30, 140, 40, 55, 210, 95, 35, 180, 60]
        p = [(1 if i % 2 == 0 else 0, ms) for i, ms in enumerate(seed)]
        return {k: p for k in order}
    if name == "sos":
        pat = morse_pattern("SOS")
        return {k: pat for k in order} if pat else None
    if name == "morse":
        pat = morse_pattern(arg) if arg else None
        return {k: pat for k in order} if pat else None
    if name == "solid":
        return {k: [(1, 60000)] for k in order}
    return None


# Effects whose visual identity IS a speed (a sweep), so the speed slider
# genuinely re-times them. The others have a fixed rhythm that defines them -
# a heartbeat at 4x is not a heartbeat - and the slider leaves them alone.
SPEED_SCALED = {"chase", "chase-fast", "reverse", "pingpong", "vu"}

EFFECTS = ["chase", "chase-fast", "reverse", "pingpong", "strobe", "police",
           "alert", "pulse", "heartbeat", "flicker", "sos", "morse", "solid",
           "vu"]

# Modes that hand an LED to a kernel trigger instead of a pattern. These cost
# literally nothing - the kernel drives them from the event they name - and
# they are the reason the indicator row means something on a ground station.
REACTIVE = {
    "link": {"numlock": "phy0assoc", "scrolllock": "phy0tx"},
    "disk": {"scrolllock": "disk-activity"},
    "cpu": {"numlock": "cpu0", "scrolllock": "cpu1"},
}

# Effects the daemon accepts over the socket. `vu` is ours and is not in that
# list, so it is a tier-2 (root) effect and the UI must say so.
DAEMON_EFFECTS = ["strobe", "chase", "chase-fast", "reverse", "pingpong",
                  "pulse", "alert", "police", "heartbeat", "flicker", "sos",
                  "morse", "solid"]


def load_pct() -> float:
    """1-minute load as a percentage of available CPUs."""
    try:
        one = os.getloadavg()[0]
    except OSError:
        return 0.0
    return 100.0 * one / (os.cpu_count() or 1)


def vu_patterns(order, level=None, step_ms=110):
    """VU meter: a real bar driven by real load.

    With three binary LEDs a level meter is the NUMBER of LEDs lit, not a
    brightness ramp - so it is honest on this hardware. Each LED blinks at
    the same shared frame table (so no drift); LEDs below the level are lit
    solid, the LED at the level flickers as the "needle", and the rest stay
    dark.
    """
    n = len(order)
    if n == 0:
        return None
    if level is None:
        level = load_pct()
    level = max(0.0, min(100.0, float(level)))
    lit = int(round(level / 100.0 * n))
    step = snap(step_ms)
    out = {}
    for i, name in enumerate(order):
        if i < lit - 1:
            out[name] = [(1, step), (1, step)]      # solidly inside the bar
        elif i == lit - 1:
            out[name] = [(1, step), (0, step)]      # the needle
        else:
            out[name] = [(0, step), (0, step)]      # above the level
    return out


def build_effect(name, order, arg=None, speed=None):
    """The single entry point for pattern generation.

    speed is 0-100 from the UI slider; 50 is the stock timing. It re-times
    only the effects in SPEED_SCALED.
    """
    order = [o for o in order if o]
    if not order:
        return None, "no LEDs in the chase order"

    step_ms = None
    if speed is not None:
        try:
            s = max(0.0, min(100.0, float(speed)))
        except (TypeError, ValueError):
            return None, "speed must be a number 0-100"
        # Two linear segments, so the midpoint is EXACTLY the stock timing:
        #   0 -> 320 ms (slow sweep), 50 -> 110 ms (stock), 100 -> 20 ms.
        # A single linear ramp would have put 50 at 170 ms, which would mean
        # the slider's centre detent did not match what the daemon does.
        if s <= 50.0:
            step_ms = 320.0 + (STOCK_STEP_MS - 320.0) * (s / 50.0)
        else:
            step_ms = STOCK_STEP_MS + (20.0 - STOCK_STEP_MS) * ((s - 50.0) / 50.0)
        step_ms = max(QUANTUM_MS, int(round(step_ms)))

    if name == "vu":
        pats = vu_patterns(order, arg if isinstance(arg, (int, float)) else None,
                           step_ms or 110)
        return (pats, "ok") if pats else (None, "vu needs at least one LED")

    if name in SPEED_SCALED and step_ms is not None:
        n = len(order)
        if name == "chase":
            pats = _chase_patterns(order, step_ms, list(range(n)))
        elif name == "chase-fast":
            pats = _chase_patterns(order, max(QUANTUM_MS, step_ms // 2),
                                   list(range(n)))
        elif name == "reverse":
            pats = _chase_patterns(order, step_ms, list(range(n - 1, -1, -1)))
        else:  # pingpong
            slots = list(range(n)) + list(range(n - 2, 0, -1)) or [0]
            pats = _chase_patterns(order, step_ms, slots)
        return pats, "ok"

    if name == "morse":
        if not arg:
            return None, "morse needs a message"
        pat = morse_pattern(arg)
        if not pat:
            return None, "nothing encodable in %r" % (arg,)
        return {k: pat for k in order}, "ok"

    if _FL is not None:
        pats = _FL.effect(name, order, arg)
        if pats is not None:
            return pats, "ok"
    pats = _effect_vendored(name, order, arg)
    if pats is None:
        return None, "unknown effect %r" % (name,)
    return pats, "ok"


# ---------------------------------------------------------------------------
# Pattern text and validation
# ---------------------------------------------------------------------------

def pattern_text(pattern, max_brightness: int = 1) -> str:
    """Render (brightness, ms) pairs as kernel pattern-trigger input.

    THE KERNEL REJECTS A SINGLE-TUPLE PATTERN with EINVAL - ledtrig-pattern
    needs at least two steps to have something to move between. Splitting in
    half preserves the intent exactly (same brightness, same total duration)
    and gives the kernel the second step it insists on.
    """
    pattern = list(pattern)
    if len(pattern) == 1:
        b, ms = pattern[0]
        half = max(QUANTUM_MS, snap(ms) // 2)
        pattern = [(b, half), (b, half)]
    return " ".join("%d %d" % (min(int(b), max_brightness), snap(ms))
                    for b, ms in pattern)


def validate_pattern_text(text, max_brightness: int = 1) -> dict:
    """Check a pattern string against every rule the kernel enforces.

    This is the function the tests lean on: it is pure, needs no hardware and
    no root, and it is what proves the generator emits well-formed input.
    """
    errors, warnings = [], []
    raw = str(text).strip()
    if not raw:
        return {"ok": False, "errors": ["empty pattern"], "warnings": [],
                "steps": 0, "period_ms": 0}

    toks = raw.split()
    if len(toks) % 2 != 0:
        errors.append("odd token count (%d): pattern is brightness/duration "
                      "pairs" % len(toks))
    nums = []
    for t in toks:
        if not re.fullmatch(r"\d+", t):
            errors.append("non-integer token %r" % t)
            nums.append(0)
        else:
            nums.append(int(t))

    steps = len(nums) // 2
    if steps < 2:
        errors.append("kernel requires at least 2 steps (EINVAL on a single "
                      "tuple); got %d" % steps)
    if steps > MAX_STEPS:
        errors.append("%d steps exceeds the %d-step cap (the sysfs write is "
                      "bounded by one page)" % (steps, MAX_STEPS))

    period = 0
    for i in range(steps):
        b, ms = nums[2 * i], nums[2 * i + 1]
        if b > max_brightness:
            errors.append("step %d brightness %d exceeds max_brightness %d"
                          % (i, b, max_brightness))
        if ms <= 0:
            errors.append("step %d has a non-positive duration" % i)
        elif ms % QUANTUM_MS:
            warnings.append("step %d duration %d ms is not a multiple of the "
                            "%d ms jiffy grain; the software pattern path "
                            "will round it up and this is exactly how a chase "
                            "drifts" % (i, ms, QUANTUM_MS))
        period += ms

    return {"ok": not errors, "errors": errors, "warnings": warnings,
            "steps": steps, "period_ms": period}


# ---------------------------------------------------------------------------
# Hardware reading
# ---------------------------------------------------------------------------

def read_attr(path, default=""):
    try:
        with open(path) as fh:
            return fh.read().strip()
    except OSError:
        return default


def _write_verified(path, value, readback=None):
    """Write to sysfs and PROVE it landed by reading the value back.

    /sys writes fail silently on this machine, so a write that reports
    success without a read-back is worthless. Returns (ok, detail).
    """
    want = str(value).strip()
    try:
        with open(path, "w") as fh:
            fh.write(want)
    except PermissionError:
        return False, "permission denied (this needs the privileged helper)"
    except OSError as exc:
        return False, "write failed: %s" % exc
    got = read_attr(readback or path)
    if readback or path.endswith("trigger"):
        # The trigger file reads back the whole list with the active one in
        # [brackets], so compare against the bracketed name.
        active = active_trigger(got)
        if active == want:
            return True, "verified (trigger now %s)" % active
        return False, ("write appeared to succeed but read-back says %r, not "
                       "%r - treating as FAILED" % (active or got, want))
    if got == want:
        return True, "verified (%s)" % got
    return False, ("write appeared to succeed but read-back says %r, not %r - "
                   "treating as FAILED" % (got, want))


def active_trigger(trigger_text: str):
    m = re.search(r"\[([^\]]+)\]", trigger_text or "")
    return m.group(1) if m else None


def _supports(trigger_text: str, trigger: str) -> bool:
    """True if the kernel lists `trigger`, tolerating the [brackets] around
    whichever one is active."""
    return bool(re.search(r"(^|[ \[])%s($|[ \]])" % re.escape(trigger),
                          trigger_text or ""))


def _short_name(entry: str):
    for short in ("capslock", "numlock", "scrolllock"):
        if entry.endswith(short):
            return short
    if entry.startswith("mmc"):
        return "mmc0"
    return entry


def discover() -> dict:
    """Every LED on this machine, with what it can actually do."""
    out = {}
    if not os.path.isdir(LED_DIR):
        return out
    for entry in sorted(os.listdir(LED_DIR)):
        path = os.path.join(LED_DIR, entry)
        trig_path = os.path.join(path, "trigger")
        if not os.path.isfile(trig_path):
            continue
        trig_text = read_attr(trig_path)
        mb_raw = read_attr(os.path.join(path, "max_brightness"), "1")
        try:
            mb = int(mb_raw)
        except ValueError:
            mb = 1
        br_raw = read_attr(os.path.join(path, "brightness"), "0")
        try:
            br = int(br_raw)
        except ValueError:
            br = 0
        short = _short_name(entry)
        # hr_pattern / pattern attribute files only exist while the pattern
        # trigger is active, so probe the trigger LIST, not the filesystem.
        supports_pattern = _supports(trig_text, "pattern")
        out[short] = {
            "short": short,
            "sysfs": entry,
            "path": path,
            "brightness": br,
            "max_brightness": mb,
            "binary": mb <= 1,
            "levels": mb + 1,
            "active_trigger": active_trigger(trig_text),
            "supports_pattern": supports_pattern,
            # Present only while pattern is active; when it is, hr_pattern is
            # the file to write. Reported so the UI can show which timebase a
            # given LED is on right now.
            "hr_pattern_now": os.path.isfile(os.path.join(path, "hr_pattern")),
            "writable": os.access(os.path.join(path, "brightness"), os.W_OK),
            "role": ("indicator" if short in DEFAULT_ORDER else "graded"),
            "triggers": (trig_text or "").replace("[", "").replace("]", "").split(),
        }
    return out


def led_order():
    """Physical left-to-right order, honouring /etc/fpms/lights.conf so a
    chase sweeps along the row rather than jumping around it."""
    order = list(DEFAULT_ORDER)
    try:
        with open(LIGHTS_CONF) as fh:
            for line in fh:
                line = line.strip()
                if line.startswith("#") or "=" not in line:
                    continue
                k, _, v = line.partition("=")
                if k.strip() == "order":
                    names = [p.strip() for p in v.split(",") if p.strip()]
                    valid = [n for n in names if n in DEFAULT_ORDER]
                    if valid:
                        order = valid
    except OSError:
        pass
    return order


# ---------------------------------------------------------------------------
# The daemon: the cooperative control path
# ---------------------------------------------------------------------------

def _talk(msg, timeout=4.0):
    """One command to fpms-lightsd. Returns (ok, reply|error)."""
    try:
        s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        s.settimeout(timeout)
        s.connect(SOCK)
        s.sendall(msg.encode())
        chunks = []
        while True:
            b = s.recv(4096)
            if not b:
                break
            chunks.append(b)
        s.close()
        return True, b"".join(chunks).decode("utf-8", "replace").strip()
    except (OSError, socket.timeout) as exc:
        return False, str(exc)


def _helper_call(verb, params, timeout=5.0):
    """One JSON verb to cortex-helper. Returns (reachable, result-dict).

    reachable is False when the helper is simply not installed or running,
    which is the normal case on a machine that has not deployed it - it is
    not an error, it just means privileged actions report their command
    instead of happening.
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
        return True, (json.loads(raw) if raw else {"ok": False,
                                                   "error": "empty reply"})
    except (OSError, socket.timeout, ValueError) as exc:
        return False, {"ok": False, "error": "cortex-helper: %s" % exc}


def helper_info() -> dict:
    present = os.path.exists(HELPER_SOCK)
    return {
        "socket": HELPER_SOCK,
        "present": present,
        "verbs": ["led.set", "led.trigger", "led.pattern"],
        "max_pairs": HELPER_MAX_PAIRS,
        "writes": "pattern",
        "note": ("cortex-helper is the only root component in Cortex. This "
                 "panel never escalates; it asks the helper, and when the "
                 "helper is absent it reports the exact command instead. "
                 "Note the helper writes `pattern` (jiffies), not "
                 "`hr_pattern`, so every duration here is snapped to the "
                 "%d ms grain and chases use a shared frame table - which "
                 "keeps them in step on that timebase too." % QUANTUM_MS),
    }


def daemon_info() -> dict:
    """Is fpms-lightsd there, and what does it think it is doing?"""
    info = {
        "socket": SOCK,
        "socket_present": os.path.exists(SOCK),
        "reachable": False,
        "controllable_without_root": False,
        "mode": None, "effect": None, "reason": None,
        "temp": None, "batt": None,
        "pid": None,
        "owns": [],
        "note": "",
    }
    try:
        with open(DAEMON_STATE) as fh:
            for line in fh:
                k, _, v = line.strip().partition("=")
                if k in ("mode", "effect", "reason"):
                    info[k] = v
                elif k == "leds" and v:
                    info["owns"] = [x for x in v.split(",") if x]
    except OSError:
        pass

    try:
        out = subprocess.run(["pgrep", "-f", "fpms-lightsd"],
                             capture_output=True, text=True, timeout=3)
        pids = [p for p in out.stdout.split() if p.isdigit()]
        if pids:
            info["pid"] = int(pids[0])
    except (OSError, subprocess.SubprocessError):
        pass

    ok, reply = _talk("status")
    if ok and reply.startswith("OK"):
        info["reachable"] = True
        info["controllable_without_root"] = True
        body = reply[3:].strip()
        for tok in body.split():
            k, _, v = tok.partition("=")
            if k in ("mode", "effect", "temp", "batt"):
                info[k] = v
        if "reason=" in body:
            after = body.split("reason=", 1)[1]
            for stop in (" leds=", " temp=", " batt="):
                if stop in after:
                    after = after.split(stop, 1)[0]
            info["reason"] = after
        info["note"] = ("fpms-lightsd owns the indicator row and re-applies "
                        "its effect every 30 s. Effects are requested through "
                        "it, so there is no second writer and no race.")
    else:
        info["note"] = ("fpms-lightsd is not answering (%s). Without it the "
                        "indicator row can only be driven as root, and this "
                        "panel will not escalate." % reply)
    return info


# ---------------------------------------------------------------------------
# Restore points: never leave the LEDs stuck, including after a crash
# ---------------------------------------------------------------------------

def _atomic_write(path, body, mode=0o644):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w") as fh:
        fh.write(body)
        fh.flush()
        os.fsync(fh.fileno())
    os.replace(tmp, path)
    os.chmod(path, mode)


def _save_restore_point(leds=None, force=False) -> dict:
    """Snapshot every LED's trigger and brightness BEFORE anything changes.

    The snapshot goes to disk first, so recovery survives a crash, a kill -9
    or a reboot - it does not depend on this process reaching a finally
    block. A shell script is written alongside it so the LEDs can be
    recovered with nothing but bash and root.
    """
    if leds is None:
        leds = discover()
    if os.path.exists(RESTORE_JSON) and not force:
        # Keep the OLDEST restore point: it is the one that describes the
        # machine before this panel ever touched it.
        try:
            with open(RESTORE_JSON) as fh:
                return json.load(fh)
        except (OSError, ValueError):
            pass

    daemon = daemon_info()
    snap_ = {
        "saved_at": time.time(),
        "saved_at_iso": time.strftime("%Y-%m-%dT%H:%M:%S"),
        "daemon_mode": daemon.get("mode"),
        "daemon_effect": daemon.get("effect"),
        "leds": {n: {"path": d["path"],
                     "trigger": d["active_trigger"],
                     "brightness": d["brightness"],
                     "max_brightness": d["max_brightness"]}
                 for n, d in leds.items()},
    }
    _atomic_write(RESTORE_JSON, json.dumps(snap_, indent=2) + "\n")

    lines = ["#!/bin/bash",
             "# FPMS Cortex LED restore point, taken %s." % snap_["saved_at_iso"],
             "# Recovers the indicator row with nothing but bash and root.",
             "# Run:  sudo bash %s" % RESTORE_SH,
             "set -u"]
    for n, d in snap_["leds"].items():
        if d["trigger"]:
            lines.append('echo %s > %s/trigger' % (d["trigger"], d["path"]))
        if d["max_brightness"] > 1:
            lines.append('echo %d > %s/brightness' % (d["brightness"], d["path"]))
    if daemon.get("mode") == "guard":
        lines.append("# hand the indicator row back to the daemon:")
        lines.append("fpms-lights guard || true")
    _atomic_write(RESTORE_SH, "\n".join(lines) + "\n", mode=0o755)
    return snap_


# ---------------------------------------------------------------------------
# state()
# ---------------------------------------------------------------------------

def state() -> dict:
    leds = discover()
    order = [n for n in led_order() if n in leds]
    daemon = daemon_info()
    indicators = [d for d in leds.values() if d["role"] == "indicator"]
    graded = [d for d in leds.values() if d["role"] == "graded"]

    # Precompute every effect at stock speed so the browser preview animates
    # exactly what the kernel would be told to do.
    previews = {}
    for name in EFFECTS:
        arg = "FPMS OK" if name == "morse" else None
        pats, msg = build_effect(name, order, arg=arg, speed=50)
        if not pats:
            previews[name] = {"ok": False, "error": msg}
            continue
        rendered, valid = {}, True
        for led, pat in pats.items():
            txt = pattern_text(pat, leds.get(led, {}).get("max_brightness", 1))
            v = validate_pattern_text(txt, leds.get(led, {}).get("max_brightness", 1))
            valid = valid and v["ok"]
            rendered[led] = {"text": txt, "steps": v["steps"],
                             "period_ms": v["period_ms"]}
        periods = {r["period_ms"] for r in rendered.values()}
        previews[name] = {
            "ok": valid,
            "leds": rendered,
            "in_step": len(periods) <= 1,
            "period_ms": max(periods) if periods else 0,
            "daemon_effect": name in DAEMON_EFFECTS,
            "speed_scaled": name in SPEED_SCALED,
        }

    any_pattern = any(d["supports_pattern"] for d in indicators)
    hr_now = [d["short"] for d in leds.values() if d["hr_pattern_now"]]

    return {
        "panel": "leds",
        "title": "LED STUDIO",
        "palette": PALETTE,
        "generated_at": time.time(),

        # The honest headline. The UI renders this verbatim.
        "hardware_truth": {
            "headline": "3 binary indicator LEDs + 1 graded LED. No colour.",
            "detail": ("This laptop has %d on/off indicator LEDs (capslock, "
                       "numlock, scrolllock - max_brightness 1) and one "
                       "256-level LED on the card reader. There is no RGB, no "
                       "addressable strip and no per-key backlight, so colour "
                       "is not something this panel is missing - it is not "
                       "something this hardware has. What it does have is a "
                       "kernel hrtimer driving the pattern trigger, so the "
                       "expressive axes here are POSITION, SEQUENCE and TIME."
                       % len(indicators)),
            "colour_available": False,
            "colour_reason": ("no RGB hardware: every indicator reports "
                              "max_brightness=1, and mmc0:: is a single-colour "
                              "LED with 256 levels"),
            "dimming_available": bool(graded),
            "dimming_scope": ([g["short"] for g in graded] or []),
            "axes": ["which LED (3 positions)", "sequence / movement",
                     "timing and speed (4 ms grain)",
                     "brightness 0-255 on mmc0:: only"],
        },

        "leds": leds,
        "order": order,
        "indicator_count": len(indicators),
        "graded_count": len(graded),

        "timing": {
            "quantum_ms": QUANTUM_MS,
            "max_steps": MAX_STEPS,
            "pattern_supported": any_pattern,
            # hr_pattern is the file to prefer; it only exists while the
            # pattern trigger is attached, so this lists where it is live now.
            "hr_pattern_live_on": hr_now,
            "hr_pattern_preferred": True,
            "why": ("`pattern` is jiffies-based (CONFIG_HZ=250, so 4 ms "
                    "rounding) and `hr_pattern` is an hrtimer with none. The "
                    "rounding is what made three LEDs fall a full slot out of "
                    "step in about nine seconds. This panel writes hr_pattern "
                    "when present, falls back to pattern, and snaps every "
                    "duration to 4 ms so both paths agree."),
        },

        "engine": {
            "source": ("fpms_lights (/usr/local/lib/fpms) - the same generator "
                       "fpms-lightsd runs, so preview and hardware cannot "
                       "diverge" if _FL else "vendored fallback"),
            "shared_with_daemon": _FL is not None,
            "import_error": _FL_ERR,
        },

        "daemon": daemon,
        "helper": helper_info(),
        "effects": EFFECTS,
        "daemon_effects": DAEMON_EFFECTS,
        "speed_scaled": sorted(SPEED_SCALED),
        "reactive": REACTIVE,
        "previews": previews,

        "load_pct": round(load_pct(), 1),

        "control": {
            "tier1": {
                "what": "named effects on the 3 indicator LEDs",
                "needs_root": False,
                "available": daemon["reachable"],
                "how": ("requested over %s, so fpms-lightsd stays the single "
                        "writer and there is no race" % SOCK),
            },
            "tier2": {
                "what": ("arbitrary speed/custom patterns, the VU meter, and "
                         "mmc0:: brightness"),
                "needs_root": True,
                "available": os.path.exists(HELPER_SOCK),
                "how": ("writing /sys/class/leds/*/ needs root. This panel "
                        "generates the exact pattern text and the exact "
                        "command and NEVER escalates by itself. Quiesce the "
                        "daemon first with the `quiesce` action, or the guard "
                        "loop overwrites a direct write within 30 s."),
            },
        },

        "restore": {
            "point_file": RESTORE_JSON,
            "script": RESTORE_SH,
            "have_point": os.path.exists(RESTORE_JSON),
            "how": ("a snapshot of every trigger and brightness is written to "
                    "disk BEFORE any hardware change, so recovery survives a "
                    "crash or kill -9; `restore` replays it, and the shell "
                    "script recovers the row with nothing but bash and root"),
        },
    }


# ---------------------------------------------------------------------------
# actions()
# ---------------------------------------------------------------------------

def _need(params, key, default=None):
    return (params or {}).get(key, default)


def _act_preview(params):
    """Pure generation + validation. No hardware, no root, always available.

    This is what the browser animates, and what the tests assert on.
    """
    leds = discover()
    order = _need(params, "order") or [n for n in led_order() if n in leds]
    order = [o for o in order if o in leds] or [n for n in led_order() if n in leds]
    name = _need(params, "effect", "chase")
    speed = _need(params, "speed", 50)
    arg = _need(params, "arg")
    if name == "morse" and not arg:
        arg = _need(params, "message", "FPMS OK")

    pats, msg = build_effect(name, order, arg=arg, speed=speed)
    if not pats:
        return {"ok": False, "error": msg, "effect": name}

    rendered, all_ok, periods = {}, True, set()
    for led, pat in pats.items():
        mb = leds.get(led, {}).get("max_brightness", 1)
        txt = pattern_text(pat, mb)
        v = validate_pattern_text(txt, mb)
        all_ok = all_ok and v["ok"]
        periods.add(v["period_ms"])
        rendered[led] = {"text": txt, "pairs": [[int(b), snap(ms)] for b, ms in pat],
                         "valid": v}
    return {
        "ok": all_ok,
        "effect": name,
        "speed": speed,
        "order": order,
        "leds": rendered,
        # If the periods differ the chase WILL drift apart. Surfaced rather
        # than hidden, because this is the failure that has bitten before.
        "in_step": len(periods) <= 1,
        "period_ms": max(periods) if periods else 0,
        "needs_root": name not in DAEMON_EFFECTS or _speed_is_custom(name, speed),
        "note": ("pure computation - nothing was written to hardware"),
    }


def _speed_is_custom(name, speed):
    try:
        s = float(speed)
    except (TypeError, ValueError):
        return False
    return name in SPEED_SCALED and abs(s - 50.0) > 0.5


def _act_set_effect(params):
    """TIER 1: ask fpms-lightsd for an effect. No root."""
    name = _need(params, "effect", "chase")
    arg = _need(params, "arg") or _need(params, "message")
    speed = _need(params, "speed", 50)

    if name not in DAEMON_EFFECTS:
        plan = _act_preview(params)
        return {
            "ok": False, "needs_root": True, "applied": False,
            "error": ("%r is not one of the daemon's effects, so it can only "
                      "be applied by writing sysfs directly, which needs root"
                      % name),
            "hint": "use the `direct_plan` action to get the exact commands",
            "plan": plan,
        }

    # The daemon has fixed timings. If the operator moved the speed slider we
    # snap to the nearest stock effect and SAY SO rather than silently
    # ignoring the slider.
    snapped, snap_note = name, None
    if _speed_is_custom(name, speed):
        try:
            s = float(speed)
        except (TypeError, ValueError):
            s = 50.0
        if name in ("chase", "chase-fast"):
            snapped = "chase-fast" if s > 62 else "chase"
        if snapped != name:
            snap_note = ("the daemon only has stock timings, so speed %g "
                         "snapped %s -> %s" % (s, name, snapped))
        else:
            snap_note = ("the daemon only has stock timings, so the speed "
                         "slider had no effect here; a custom speed needs the "
                         "privileged helper (see the `direct_plan` action)")

    _save_restore_point()
    cmd = "set %s%s" % (snapped, (" " + str(arg)) if arg else "")
    ok, reply = _talk(cmd)
    if not ok:
        return {"ok": False, "applied": False,
                "error": "fpms-lightsd is not reachable: %s" % reply,
                "needs_root": True,
                "hint": ("start it with `sudo systemctl start fpms-lights`, or "
                         "use `direct_plan` for the root commands")}
    if not reply.startswith("OK"):
        return {"ok": False, "applied": False, "error": reply}
    return {"ok": True, "applied": True, "effect": snapped, "requested": name,
            "needs_root": False, "daemon_reply": reply[3:].strip(),
            "snap_note": snap_note,
            "restore_point": RESTORE_JSON,
            "undo": "call `guard` to hand the row back to the state watcher"}


def _act_reactive(params):
    """TIER 1: hand LEDs to a kernel trigger (link / disk / cpu). No root.

    These cost nothing at all - the kernel drives them from the event they
    name - and `link` is the one that matters on a ground station.
    """
    mode = _need(params, "mode", "link")
    if mode not in REACTIVE:
        return {"ok": False, "error": "unknown reactive mode %r (have: %s)"
                % (mode, ", ".join(REACTIVE))}
    _save_restore_point()
    ok, reply = _talk("set %s" % mode)
    if not ok:
        return {"ok": False, "error": "fpms-lightsd is not reachable: %s" % reply,
                "needs_root": True}
    return {"ok": reply.startswith("OK"), "applied": reply.startswith("OK"),
            "mode": mode, "mapping": REACTIVE[mode], "needs_root": False,
            "daemon_reply": reply}


def _act_guard(params=None):
    """Hand the indicator row back to the state watcher. Always the safe exit."""
    ok, reply = _talk("guard")
    if not ok:
        return {"ok": False, "error": "fpms-lightsd is not reachable: %s" % reply,
                "hint": "sudo bash %s recovers the LEDs without the daemon"
                        % RESTORE_SH}
    return {"ok": reply.startswith("OK"), "mode": "guard",
            "daemon_reply": reply, "needs_root": False,
            "note": "lights follow system state again"}


def _act_quiesce(params=None):
    """Stop the daemon writing, WITHOUT stopping the daemon.

    Verified in-tree: `off` sets mode=manual with no pinned effect, and
    fpms-lightsd's guard tick then returns without touching sysfs. That is
    what makes a root-side direct write safe - otherwise the guard loop
    overwrites it within 30 s. `guard` reverses it, no root needed.
    """
    _save_restore_point()
    ok, reply = _talk("off")
    if not ok:
        return {"ok": False, "error": "fpms-lightsd is not reachable: %s" % reply}
    return {"ok": reply.startswith("OK"), "quiesced": reply.startswith("OK"),
            "daemon_reply": reply, "needs_root": False,
            "note": ("the daemon is now in manual/none and writes nothing. "
                     "Direct sysfs writes are safe until you call `guard`."),
            "undo": "guard"}


def _act_set_brightness(params):
    """mmc0:: brightness, 0-255. The only real brightness axis on this machine.

    Attempts the write, then READS IT BACK, because /sys writes fail silently
    here. Unprivileged this will fail, and the result says exactly which
    privileged command would do it.
    """
    leds = discover()
    name = _need(params, "led", "mmc0")
    led = leds.get(name)
    if not led:
        return {"ok": False, "error": "no LED named %r (have: %s)"
                % (name, ", ".join(sorted(leds)))}
    try:
        value = int(_need(params, "value", 0))
    except (TypeError, ValueError):
        return {"ok": False, "error": "value must be an integer"}
    if led["max_brightness"] <= 1:
        return {"ok": False,
                "error": ("%s is a BINARY LED (max_brightness=1). It has no "
                          "brightness axis - use 0 or 1, or drive it with a "
                          "pattern instead." % name),
                "max_brightness": led["max_brightness"]}
    if not 0 <= value <= led["max_brightness"]:
        return {"ok": False, "error": "value %d out of range 0-%d"
                % (value, led["max_brightness"])}

    _save_restore_point(leds)
    bpath = os.path.join(led["path"], "brightness")
    tpath = os.path.join(led["path"], "trigger")
    cmds = []
    # A LED still attached to its own activity trigger will have any manual
    # brightness overwritten by the next card event, so detach first.
    detach = led["active_trigger"] not in (None, "none")
    if detach:
        cmds.append("echo none > %s" % tpath)
    cmds.append("echo %d > %s" % (value, bpath))

    # Preferred path: ask cortex-helper, the one authorised root component.
    if os.path.exists(HELPER_SOCK):
        steps = []
        if detach:
            reach, r = _helper_call("led.trigger",
                                    {"led": led["sysfs"], "trigger": "none"})
            steps.append({"verb": "led.trigger", "result": r})
            if not reach or not r.get("ok"):
                return {"ok": False, "applied": False, "needs_root": True,
                        "led": name, "value": value,
                        "error": r.get("error", "helper refused"),
                        "steps": steps,
                        "privileged_command": "sudo sh -c '%s'" % " ; ".join(cmds)}
        reach, r = _helper_call("led.set",
                                {"led": led["sysfs"], "brightness": value})
        steps.append({"verb": "led.set", "result": r})
        if reach and r.get("ok"):
            # Trust nothing the helper says without our own read-back.
            got = read_attr(bpath)
            return {"ok": got == str(value), "applied": got == str(value),
                    "led": name, "value": value, "needs_root": False,
                    "via": "cortex-helper", "steps": steps,
                    "verified": "read back %s" % got,
                    "restore_point": RESTORE_JSON, "undo": "call `restore`"}
        return {"ok": False, "applied": False, "needs_root": True,
                "led": name, "value": value, "via": "cortex-helper",
                "error": r.get("error", "helper refused"), "steps": steps,
                "privileged_command": "sudo sh -c '%s'" % " ; ".join(cmds)}

    # No helper: try directly (works only if this process is already root),
    # and otherwise report the command rather than escalating.
    if detach:
        _write_verified(tpath, "none")
    ok, detail = _write_verified(bpath, value)
    if ok:
        return {"ok": True, "applied": True, "led": name, "value": value,
                "needs_root": False, "verified": detail,
                "restore_point": RESTORE_JSON,
                "undo": "call `restore`"}
    return {
        "ok": False, "applied": False, "needs_root": True, "led": name,
        "value": value, "error": detail,
        "privileged_command": "sudo sh -c '%s'" % " ; ".join(cmds),
        "note": ("writing /sys/class/leds needs root. This panel does not "
                 "escalate; run the command above, or install a setuid-free "
                 "helper that validates led+value and does the same two "
                 "writes with a read-back check."),
        "restore_point": RESTORE_JSON,
    }


def _act_direct_plan(params):
    """TIER 2: everything a privileged helper needs to apply a custom pattern.

    Generates and VALIDATES the pattern, records a restore point, and returns
    the exact commands. It deliberately does not run them and does not
    escalate.
    """
    plan = _act_preview(params)
    if not plan.get("ok"):
        return plan
    leds = discover()
    _save_restore_point(leds)

    cmds = ["# 1. stop fpms-lightsd overwriting this (no root needed):",
            "fpms-lights off",
            "# 2. apply the pattern:"]
    per_led = {}
    for name, r in plan["leds"].items():
        led = leds.get(name)
        if not led:
            continue
        if not led["supports_pattern"]:
            per_led[name] = {"ok": False,
                             "error": "this LED does not list the pattern trigger"}
            continue
        p = led["path"]
        # hr_pattern first: it is the hrtimer path and does not round.
        cmds.append("echo pattern > %s/trigger" % p)
        cmds.append("echo -1 > %s/repeat" % p)
        cmds.append("echo '%s' > %s/hr_pattern || echo '%s' > %s/pattern"
                    % (r["text"], p, r["text"], p))
        per_led[name] = {"ok": True, "text": r["text"], "path": p,
                         "prefer": "hr_pattern"}
    cmds.append("# 3. when finished, hand the row back:")
    cmds.append("fpms-lights guard")

    return {
        "ok": True, "applied": False, "needs_root": True,
        "effect": plan["effect"], "speed": plan.get("speed"),
        "in_step": plan["in_step"], "period_ms": plan["period_ms"],
        "leds": per_led,
        "script": "\n".join(cmds),
        "privileged_command": "sudo sh -c %r" % ("\n".join(
            c for c in cmds if not c.startswith("#"))),
        "restore_point": RESTORE_JSON,
        "restore_script": RESTORE_SH,
        "note": ("generated and validated only. This panel does not escalate. "
                 "repeat=-1 is written BEFORE the pattern because writing the "
                 "pattern is what arms it."),
    }


def _act_apply_direct(params):
    """TIER 2 applied FOR REAL, but only through cortex-helper.

    This is what makes a custom speed, the VU meter and any non-daemon effect
    actually reach the hardware without this panel ever gaining privilege.
    The order matters and is not optional:

      1. quiesce fpms-lightsd, or its guard loop overwrites everything within
         30 s and the effect silently reverts;
      2. point each LED at the pattern trigger;
      3. load the pairs.

    Every step is checked, and the LED's trigger is read back afterwards.
    """
    helper = helper_info()
    plan = _act_direct_plan(params)
    if not plan.get("ok"):
        return plan
    if not helper["present"]:
        # The PLAN is fine, but the action asked for it to be applied and it
        # was not. Reporting ok=True here would be exactly the "reported a
        # light that is not lit" failure this module exists to avoid.
        plan["ok"] = False
        plan["applied"] = False
        plan["error"] = ("cortex-helper is not running, so nothing was "
                         "applied. Start it, or run the script below.")
        return plan

    quiesced = _act_quiesce()
    leds = discover()
    prev = _act_preview(params)
    results, applied, refused = {}, [], []
    for name, info in prev["leds"].items():
        led = leds.get(name)
        if not led or not led["supports_pattern"]:
            results[name] = {"ok": False, "error": "no pattern trigger here"}
            refused.append(name)
            continue
        pairs = [[int(b), int(ms)] for b, ms in info["pairs"]]
        if len(pairs) == 1:                     # kernel EINVAL guard
            b, ms = pairs[0]
            pairs = [[b, max(QUANTUM_MS, ms // 2)], [b, max(QUANTUM_MS, ms // 2)]]
        if len(pairs) > HELPER_MAX_PAIRS:
            results[name] = {"ok": False,
                             "error": ("%d pairs exceeds cortex-helper's %d-pair "
                                       "limit (a morse message this long cannot "
                                       "go through the helper)"
                                       % (len(pairs), HELPER_MAX_PAIRS))}
            refused.append(name)
            continue
        _, rt = _helper_call("led.trigger",
                             {"led": led["sysfs"], "trigger": "pattern"})
        _, rp = _helper_call("led.pattern",
                             {"led": led["sysfs"], "pattern": pairs})
        now = active_trigger(read_attr(os.path.join(led["path"], "trigger")))
        ok = bool(rt.get("ok")) and bool(rp.get("ok")) and now == "pattern"
        results[name] = {"ok": ok, "trigger": rt, "pattern": rp,
                         "trigger_readback": now, "steps": len(pairs)}
        (applied if ok else refused).append(name)

    return {
        "ok": bool(applied) and not refused,
        "applied": applied, "refused": refused,
        "via": "cortex-helper", "needs_root": False,
        "effect": prev["effect"], "speed": prev.get("speed"),
        "in_step": prev["in_step"], "period_ms": prev["period_ms"],
        "quiesced": quiesced.get("ok"),
        "results": results,
        "restore_point": RESTORE_JSON,
        "undo": "call `guard` to hand the row back to fpms-lightsd",
        "note": ("cortex-helper writes `pattern`, not `hr_pattern`, so this "
                 "runs on the jiffies timebase; durations are snapped to the "
                 "%d ms grain and chases share one frame table, which is what "
                 "keeps them in step there." % QUANTUM_MS),
    }


def _act_vu(params):
    """VU meter driven by REAL load.

    On three binary LEDs a level meter is the number of LEDs lit, not a
    brightness ramp - which is why it is honest here. Returns the pattern; it
    is a tier-2 effect because the daemon has no `vu` and the row would have
    to be written directly.
    """
    order = [n for n in led_order() if n in discover()]
    level = _need(params, "level")
    if level is None:
        level = load_pct()
    p = dict(params or {})
    p.update({"effect": "vu", "arg": float(level), "order": order})
    out = _act_preview(p)
    out["level_pct"] = round(float(level), 1)
    out["source"] = ("measured 1-minute load average across %d CPUs"
                     % (os.cpu_count() or 1))
    out["lit"] = int(round(min(100.0, max(0.0, float(level))) / 100.0 * len(order)))
    out["of"] = len(order)
    return out


def _act_validate(params):
    """Validate a raw pattern string against the kernel's rules. Pure."""
    text = _need(params, "pattern", "")
    mb = _need(params, "max_brightness", 1)
    try:
        mb = int(mb)
    except (TypeError, ValueError):
        mb = 1
    v = validate_pattern_text(text, mb)
    v["pattern"] = str(text).strip()
    v["needs_root"] = False
    return v


def _act_restore(params=None):
    """Put every LED back the way it was, from the on-disk restore point.

    Works after a crash because the snapshot was written before anything was
    touched. Every write is read back; anything that needs root is reported
    with the command rather than silently skipped.
    """
    if not os.path.exists(RESTORE_JSON):
        # Nothing was ever changed by this panel - the safe default is still
        # to hand the row to the daemon.
        r = _act_guard()
        r["note"] = "no restore point existed; asked the daemon to resume guard"
        return r
    try:
        with open(RESTORE_JSON) as fh:
            snap_ = json.load(fh)
    except (OSError, ValueError) as exc:
        return {"ok": False, "error": "restore point unreadable: %s" % exc,
                "hint": "sudo bash %s" % RESTORE_SH}

    # The daemon owns the indicator row. If it is alive, the correct restore
    # for those three is to hand them BACK to it - not to write their trigger
    # files ourselves, which would make us exactly the second writer this
    # panel exists to avoid. Direct writes are only for LEDs the daemon does
    # not own (mmc0::), or for a machine where the daemon is gone.
    daemon = daemon_info()
    guard = None
    if daemon["reachable"]:
        guard = _act_guard() if snap_.get("daemon_mode") == "guard" else _act_quiesce()
    delegated = set(daemon.get("owns") or []) if (guard and guard.get("ok")) else set()

    results, need_root = {}, []
    for name, d in (snap_.get("leds") or {}).items():
        path = d.get("path")
        if not path or not os.path.isdir(path):
            results[name] = {"ok": False, "error": "LED is gone"}
            continue
        if name in delegated:
            results[name] = {
                "ok": True, "via": "fpms-lightsd",
                "detail": ("handed back to the daemon (mode=%s); writing this "
                           "trigger directly would race it"
                           % snap_.get("daemon_mode")),
            }
            continue
        entry = {}
        if d.get("trigger"):
            ok, detail = _write_verified(os.path.join(path, "trigger"),
                                         d["trigger"])
            entry["trigger"] = {"ok": ok, "want": d["trigger"], "detail": detail}
            if not ok:
                need_root.append(name)
        if (d.get("max_brightness") or 1) > 1:
            ok, detail = _write_verified(os.path.join(path, "brightness"),
                                         d.get("brightness", 0))
            entry["brightness"] = {"ok": ok, "want": d.get("brightness", 0),
                                   "detail": detail}
            if not ok and name not in need_root:
                need_root.append(name)
        entry["ok"] = all(v.get("ok") for v in entry.values()
                          if isinstance(v, dict))
        entry["via"] = "direct sysfs write"
        results[name] = entry

    # mmc0:: only ever leaves its default trigger if a root helper moved it,
    # so an unprivileged failure to restore it means nothing was changed
    # either - it is not a stuck LED.
    untouched = [n for n in need_root
                 if (snap_["leds"].get(n) or {}).get("trigger")
                 == (discover().get(n) or {}).get("active_trigger")]
    real_need = [n for n in need_root if n not in untouched]

    return {
        "ok": not real_need,
        "restored": results,
        "guard": guard,
        "delegated_to_daemon": sorted(delegated),
        "needs_root": bool(real_need),
        "needs_root_for": real_need,
        "already_correct": untouched,
        "privileged_command": ("sudo bash %s" % RESTORE_SH) if real_need else None,
        "note": ("the indicator row is owned by fpms-lightsd, so `guard` is "
                 "the real fix there and needs no root; the shell script is "
                 "the fallback for mmc0:: and for a machine with no daemon."),
        "restore_script": RESTORE_SH,
    }


def _act_save_restore_point(params=None):
    """Force a fresh snapshot of the current LED state."""
    snap_ = _save_restore_point(force=bool(_need(params, "force", True)))
    return {"ok": True, "saved": RESTORE_JSON, "script": RESTORE_SH,
            "saved_at": snap_.get("saved_at_iso"), "leds": snap_.get("leds"),
            "needs_root": False}


def _act_off(params=None):
    """Lock keys back to normal. Same as quiesce, named for the operator."""
    return _act_quiesce(params)


def actions():
    """name -> callable(params: dict) -> dict.

    Everything that needs root says so in its result and returns the exact
    command instead of escalating.
    """
    return {
        # tier 1 - no root, cooperative with fpms-lightsd
        "set_effect": _act_set_effect,
        "reactive": _act_reactive,
        "guard": _act_guard,
        "off": _act_off,
        "quiesce": _act_quiesce,
        # pure - no hardware at all
        "preview": _act_preview,
        "validate": _act_validate,
        "vu": _act_vu,
        # tier 2 - needs root, never escalates
        "set_brightness": _act_set_brightness,
        "direct_plan": _act_direct_plan,
        "apply_direct": _act_apply_direct,
        # safety
        "save_restore_point": _act_save_restore_point,
        "restore": _act_restore,
    }


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] in actions():
        params = json.loads(sys.argv[2]) if len(sys.argv) > 2 else {}
        print(json.dumps(actions()[sys.argv[1]](params), indent=2))
    else:
        print(json.dumps(state(), indent=2, default=str))
