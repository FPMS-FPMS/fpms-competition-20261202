#!/usr/bin/env python3
"""
FPMS light engine - effects, hardware plumbing and the state->effect policy.

WHAT THIS HARDWARE ACTUALLY IS
------------------------------
This laptop has no RGB keyboard and no addressable LEDs. /sys/class/leds holds
exactly four devices, of which three are usable indicators:

    input5::capslock    input5::numlock    input5::scrolllock

Every one of them reports max_brightness = 1. They are BINARY. Fading, dimming
and colour are physically impossible and this program never pretends otherwise.

What they CAN do is switch fast and precisely, because the kernel's `pattern`
LED trigger drives them from an hrtimer. Verified on this exact machine:
writing `pattern` to the trigger file creates pattern/hr_pattern/repeat, and a
sequence like "1 40 0 70 1 40 0 500" with repeat=-1 runs forever in the kernel
at zero userspace cost.

So the honest, powerful version of "RGB lighting" on this machine is TIMING,
not colour: strobes, chases, ping-pongs, blink codes and morse, driven by the
kernel, costing nothing, and - the part that actually matters on a robotics
ground station - MEANING SOMETHING.

CHASES
------
The three LEDs are independent LED class devices with independent triggers, so
a chase is built by giving each the SAME total period with a different leading
off-delay:

    step T, three LEDs
    led0: 1 T 0 2T          on during slot 0
    led1: 0 T 1 T 0 T       on during slot 1
    led2: 0 2T 1 T          on during slot 2

Because the three hrtimers are started by three separate sysfs writes, they
begin a few hundred microseconds apart and drift slowly. The daemon re-writes
all three patterns every RESYNC_S seconds to pull them back into step. That is
a couple of dozen small writes a minute - unmeasurable.
"""

import os
import re

LED_DIR = "/sys/class/leds"

# Physical left-to-right order of the indicator row. Chases sweep along this.
# Overridable in /etc/fpms/lights.conf as: order=numlock,capslock,scrolllock
DEFAULT_ORDER = ["capslock", "numlock", "scrolllock"]


# --------------------------------------------------------------------------
# LED plumbing
# --------------------------------------------------------------------------

def discover():
    """Map short name -> sysfs directory, for the LEDs we can actually use."""
    found = {}
    if not os.path.isdir(LED_DIR):
        return found
    for entry in sorted(os.listdir(LED_DIR)):
        path = os.path.join(LED_DIR, entry)
        if not os.path.isfile(os.path.join(path, "trigger")):
            continue
        for short in ("capslock", "numlock", "scrolllock"):
            if entry.endswith(short) and short not in found:
                found[short] = path
    return found


def write_attr(path, value):
    """Write to sysfs, returning True only on real success.

    Silent failure is the enemy here: under Secure Boot lockdown, on a
    read-only sysfs, or when a trigger is unsupported, a failed write must
    never be reported back as a working light.
    """
    try:
        with open(path, "w") as fh:
            fh.write(str(value))
        return True
    except OSError:
        return False


def read_attr(path, default=""):
    try:
        with open(path) as fh:
            return fh.read().strip()
    except OSError:
        return default


def supports(led_path, trigger):
    """True if the kernel lists `trigger` for this LED.

    The trigger file lists every registered trigger, with the active one in
    [brackets], so the match has to tolerate the brackets.
    """
    listed = read_attr(os.path.join(led_path, "trigger"))
    return bool(re.search(r"(^|[ \[])%s($|[ \]])" % re.escape(trigger), listed))


def set_pattern(led_path, pattern, repeat=-1):
    """Attach the kernel pattern trigger and load a sequence.

    `pattern` is a list of (brightness, milliseconds) pairs. Returns True only
    if every step of the handshake succeeded.

    hr_pattern is preferred over pattern. They are two different timebases
    inside the same trigger:

        pattern      PATTERN_TYPE_SW - a jiffies-based timer_list. Every
                     duration is rounded UP to the jiffy. The image kernel is
                     CONFIG_HZ=250, so the grain is 4 ms.
        hr_pattern   PATTERN_TYPE_HR - an hrtimer, nanosecond resolution, no
                     rounding at all.

    This matters for chases. Rounding is what let three LEDs that should share
    a period end up with different ones, and a chase that drifts a full slot
    out of step in about nine seconds. hr_pattern removes the rounding;
    QUANTUM_MS below removes the sensitivity to it as well, so the effects are
    correct on either path.
    """
    if not supports(led_path, "pattern"):
        return False
    if not write_attr(os.path.join(led_path, "trigger"), "pattern"):
        return False
    # repeat is set before the pattern: writing the pattern is what arms it.
    write_attr(os.path.join(led_path, "repeat"), repeat)

    # THE KERNEL REJECTS A SINGLE-TUPLE PATTERN with EINVAL. Verified:
    #
    #     $ echo "1 60000" > .../hr_pattern
    #     Invalid argument (os error 22)
    #
    # ledtrig-pattern needs at least two steps to have something to move
    # between. This bit two effects that are otherwise perfectly reasonable:
    # `solid` was [(1, 60000)], and the centre LED of `police` was [(0, 480)].
    # Both were silently refused - `solid` did nothing at all, and police's
    # middle LED kept whatever the previous effect had left it doing.
    #
    # Splitting in half keeps the intent exactly (same brightness, same total
    # duration) and gives the kernel the second step it insists on.
    pattern = list(pattern)
    if len(pattern) == 1:
        b, ms = pattern[0]
        half = max(QUANTUM_MS, snap(ms) // 2)
        pattern = [(b, half), (b, half)]

    # Quantise centrally, so every effect and every morse message is safe from
    # jiffy rounding without each one having to remember to be.
    text = " ".join("%d %d" % (b, snap(ms)) for b, ms in pattern)
    if write_attr(os.path.join(led_path, "hr_pattern"), text):
        return True
    return write_attr(os.path.join(led_path, "pattern"), text)


def set_trigger(led_path, trigger):
    if not supports(led_path, trigger):
        return False
    return write_attr(os.path.join(led_path, "trigger"), trigger)


def led_off(led_path):
    write_attr(os.path.join(led_path, "trigger"), "none")
    write_attr(os.path.join(led_path, "brightness"), 0)


def restore_locks(leds):
    """Give the keys back their normal lock-indicator behaviour."""
    for short, path in leds.items():
        if not set_trigger(path, "kbd-%s" % short):
            led_off(path)


# --------------------------------------------------------------------------
# Effects. Each returns {short_name: [(brightness, ms), ...]}
# Every one of these is real on a binary LED.
# --------------------------------------------------------------------------

# The jiffy grain of the shipped kernel. The image runs CONFIG_HZ=250, so the
# software pattern path rounds every duration UP to a multiple of 4 ms. Every
# duration used here is a multiple of QUANTUM_MS, which means nothing is ever
# rounded and the timing is identical on a HZ=250 kernel, a HZ=1000 kernel and
# the hrtimer path.
QUANTUM_MS = 4


def snap(ms):
    """Round a duration up to the jiffy grain, so the kernel does not."""
    q = int(QUANTUM_MS)
    return max(q, ((int(ms) + q - 1) // q) * q)


def _chase_patterns(order, step_ms, slots):
    """Build phase-offset patterns so `order` sweeps through `slots`.

    slots is a list of indices into `order` - the sequence of which LED is lit.

    THE TUPLES ARE DELIBERATELY NOT MERGED, and this is the whole trick.

    The obvious optimisation is to collapse adjacent off-steps, so that an LED
    lit only in slot 0 gets "1 T 0 2T" instead of "1 T 0 T 0 T". Doing that is
    what broke the chase: on a jiffies timebase every tuple is rounded up
    independently, so a 2-tuple pattern and a 3-tuple pattern accumulate
    DIFFERENT amounts of rounding error and their periods diverge. With
    step 110 ms on a HZ=250 kernel that was 332 ms against 336 ms - 4 ms per
    cycle, which is a full slot of drift in about nine seconds. The chase
    visibly fell apart while looking perfectly correct on paper.

    Emitting one shared frame table - identical tuple count, identical
    durations, only the brightness column differing - makes the quantisation
    identical BY CONSTRUCTION. The three LEDs cannot drift apart because there
    is no arithmetic left in which they could differ.

    The cost is a few more timer ticks per cycle, which is nothing.
    """
    step = snap(step_ms)
    return {name: [(1 if s == i else 0, step) for s in slots]
            for i, name in enumerate(order)}


MORSE = {
    "A": ".-", "B": "-...", "C": "-.-.", "D": "-..", "E": ".", "F": "..-.",
    "G": "--.", "H": "....", "I": "..", "J": ".---", "K": "-.-", "L": ".-..",
    "M": "--", "N": "-.", "O": "---", "P": ".--.", "Q": "--.-", "R": ".-.",
    "S": "...", "T": "-", "U": "..-", "V": "...-", "W": ".--", "X": "-..-",
    "Y": "-.--", "Z": "--..", "0": "-----", "1": ".----", "2": "..---",
    "3": "...--", "4": "....-", "5": ".....", "6": "-....", "7": "--...",
    "8": "---..", "9": "----.",
}

UNIT_MS = 110      # one morse "dit"
MAX_STEPS = 100    # the sysfs pattern write is bounded by one page


def morse_pattern(text):
    """Proper international morse: dit=1, dah=3, symbol gap=1, letter gap=3,
    word gap=7. The kernel replays this from its own timer, so the timing is
    accurate enough to actually read off the keyboard.

    Returns None if `text` contains nothing encodable.
    """
    seq = []
    words = [w for w in str(text).upper().split() if w]
    encodable = False
    for wi, word in enumerate(words):
        letters = [c for c in word if c in MORSE]
        if not letters:
            continue
        encodable = True
        for li, ch in enumerate(letters):
            code = MORSE[ch]
            for si, sym in enumerate(code):
                seq.append((1, UNIT_MS * (3 if sym == "-" else 1)))
                if si != len(code) - 1:
                    seq.append((0, UNIT_MS))
            if li != len(letters) - 1:
                seq.append((0, UNIT_MS * 3))
        seq.append((0, UNIT_MS * 7))
    if not encodable:
        return None
    # Trailing gap before the message repeats, so it is readable.
    seq[-1] = (0, UNIT_MS * 10)
    return seq[:MAX_STEPS]


def effect(name, order, arg=None):
    """Return {led: pattern} for an effect, or None if the name is unknown."""
    n = len(order)
    if n == 0:
        return None

    if name == "strobe":
        # Aggressive double-flash, all LEDs together. The one you can see
        # across a room.
        p = [(1, 35), (0, 60), (1, 35), (0, 450)]
        return {k: p for k in order}

    if name == "chase":
        return _chase_patterns(order, 110, list(range(n)))

    if name == "chase-fast":
        return _chase_patterns(order, 55, list(range(n)))

    if name == "reverse":
        return _chase_patterns(order, 110, list(range(n - 1, -1, -1)))

    if name == "pingpong":
        slots = list(range(n)) + list(range(n - 2, 0, -1))
        if not slots:
            slots = [0]
        return _chase_patterns(order, 110, slots)

    if name == "pulse":
        # Slow, calm, symmetric. On binary LEDs this is a blink, not a fade -
        # the hardware cannot fade and this code will not claim it can.
        p = [(1, 700), (0, 700)]
        return {k: p for k in order}

    if name == "alert":
        # Alternating halves: unmistakably "something is wrong".
        return {k: ([(1, 120), (0, 120)] if i % 2 == 0 else [(0, 120), (1, 120)])
                for i, k in enumerate(order)}

    if name == "police":
        # The ends flash in opposition, the centre stays dark.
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
        p = [(1, 90), (0, 130), (1, 90), (0, 900)]
        return {k: p for k in order}

    if name == "flicker":
        # Deterministic pseudo-random: no RNG, so it is identical every boot
        # and therefore debuggable.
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


EFFECTS = ["strobe", "chase", "chase-fast", "reverse", "pingpong", "pulse",
           "alert", "police", "heartbeat", "flicker", "sos", "morse", "solid"]

# Modes that hand the LEDs to a kernel trigger instead of a pattern. These cost
# literally nothing - the kernel drives them from the event they name.
REACTIVE = {
    "link": {"numlock": "phy0assoc", "scrolllock": "phy0tx"},
    "disk": {"scrolllock": "disk-activity"},
    "cpu":  {"numlock": "cpu0", "scrolllock": "cpu1"},
}


def apply_effect(leds, order, name, arg=None):
    """Apply an effect or reactive mode. Returns (ok, message).

    ok is False when the hardware refused, so callers never report a light
    that is not actually lit.
    """
    if name == "off":
        restore_locks(leds)
        return True, "LEDs returned to normal lock behaviour"

    if name in REACTIVE:
        applied = []
        for short, trig in REACTIVE[name].items():
            path = leds.get(short)
            if path and set_trigger(path, trig):
                applied.append("%s=%s" % (short, trig))
        if not applied:
            return False, "no LED accepted the %s triggers" % name
        return True, "reactive mode %s: %s" % (name, ", ".join(applied))

    pats = effect(name, order, arg)
    if pats is None:
        return False, "unknown effect '%s'" % name

    applied, refused = [], []
    for short, pat in pats.items():
        path = leds.get(short)
        if not path:
            continue
        if set_pattern(path, pat):
            applied.append(short)
        else:
            refused.append(short)
    if not applied:
        return False, "the kernel refused the pattern trigger on every LED"
    msg = "effect %s on %s" % (name, "+".join(applied))
    if refused:
        msg += " (refused by: %s)" % ",".join(refused)
    return True, msg
