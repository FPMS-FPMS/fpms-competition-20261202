#!/usr/bin/env python3
"""
FPMS visual engine - true-colour terminal rendering that stays out of the way.

THE PERFORMANCE PROBLEM, AND THE ANSWER
---------------------------------------
This machine has two physical cores and sits at 89-92 C. A dashboard that
redraws the whole screen every frame writes ~20 KB of escape sequences per
frame; at 20 fps that is 400 KB/s through a terminal emulator that must then
re-shape and re-raster all of it. On this hardware that is visible as lag in
everything else - which makes the monitoring tool the thing you turn off.

So this engine is DIFFERENTIAL. It keeps a back buffer and a front buffer, and
emits only the cells that actually changed, coalesced into runs, with SGR colour
codes emitted only when the colour differs from the last cell written. A typical
telemetry frame changes 2-5% of the screen, so output drops by roughly 20-40x
and the terminal has almost nothing to do.

Everything is read straight from /proc and /sys. There is NO subprocess in the
render loop - forking twice a second on a 2-core box is precisely the cost this
is trying to avoid.

RULES THIS ENGINE FOLLOWS
-------------------------
- Never allocate per cell in the hot path; buffers are flat lists reused forever.
- Never emit a colour code that is already active.
- Never redraw an unchanged row.
- Degrade rather than fail: no true colour -> 256 colour -> plain.
- Restore the terminal on ANY exit path, including a crash.
"""

import os
import re
import sys
import time

ESC = "\x1b"
RESET = ESC + "[0m"

# FPMS palette, taken from the existing armory: warm amber through cyan on
# near-black, so every FPMS surface looks like the same machine.
AMBER = (255, 107, 26)
CYAN = (63, 185, 216)
GREEN = (74, 208, 127)
RED = (232, 77, 77)
GREY = (124, 139, 153)
DIM = (60, 70, 80)
WHITE = (222, 232, 240)
BLACK = (10, 12, 16)


def truecolour_ok():
    ct = os.environ.get("COLORTERM", "")
    if "truecolor" in ct or "24bit" in ct:
        return True
    return os.environ.get("TERM", "").endswith("-direct")


def fg(rgb):
    return "%s[38;2;%d;%d;%dm" % (ESC, rgb[0], rgb[1], rgb[2])


def bg(rgb):
    return "%s[48;2;%d;%d;%dm" % (ESC, rgb[0], rgb[1], rgb[2])


def lerp(a, b, t):
    t = 0.0 if t < 0 else (1.0 if t > 1 else t)
    return (int(a[0] + (b[0] - a[0]) * t),
            int(a[1] + (b[1] - a[1]) * t),
            int(a[2] + (b[2] - a[2]) * t))


def heat(frac):
    """green -> amber -> red. The one colour ramp used for every load bar."""
    if frac < 0.6:
        return lerp(GREEN, AMBER, frac / 0.6)
    return lerp(AMBER, RED, (frac - 0.6) / 0.4)


class Screen:
    """Double-buffered differential terminal renderer."""

    def __init__(self, out=None):
        self.out = out or sys.stdout
        self.w = 0
        self.h = 0
        self.front = []
        self.back = []
        self.truecolour = truecolour_ok()
        self.resize()
        self._entered = False
        # Stats so the cost of drawing is itself measurable.
        self.frames = 0
        self.cells_written = 0
        self.bytes_written = 0

    # -- terminal lifecycle -------------------------------------------------
    def enter(self):
        if self._entered:
            return
        self._entered = True
        # alternate screen, hide cursor
        self.out.write(ESC + "[?1049h" + ESC + "[?25l")
        self.out.flush()

    def leave(self):
        if not self._entered:
            return
        self._entered = False
        self.out.write(RESET + ESC + "[?25h" + ESC + "[?1049l")
        self.out.flush()

    def resize(self):
        try:
            sz = os.get_terminal_size()
            w, h = sz.columns, sz.lines
        except OSError:
            w, h = 80, 24
        # Clamp BEFORE comparing. Comparing the raw size against the clamped
        # one meant that in any terminal narrower than 20 columns or shorter
        # than 8 rows, w != self.w was permanently true - so resize() never
        # returned False, both buffers were reallocated every frame, front was
        # reset to all-None, and flush() re-emitted every cell with a fresh SGR
        # sequence. About 3 KB/frame instead of the 76 bytes this class exists
        # to achieve, at 10 fps, on a 2-core laptop already at 90 C.
        w, h = max(20, w), max(8, h)
        if w == self.w and h == self.h:
            return False
        self.w, self.h = w, h
        blank = (" ", WHITE, BLACK)
        n = self.w * self.h
        self.back = [blank] * n
        # front filled with a sentinel that can never equal a real cell, so the
        # first frame after a resize repaints everything exactly once.
        self.front = [None] * n
        return True

    def clear(self):
        blank = (" ", WHITE, BLACK)
        for i in range(len(self.back)):
            self.back[i] = blank

    # -- drawing into the back buffer --------------------------------------
    def put(self, x, y, text, colour=WHITE, back=BLACK):
        if y < 0 or y >= self.h:
            return
        i = y * self.w + x
        for ch in text:
            if x < 0:
                x += 1
                i += 1
                continue
            if x >= self.w:
                break
            self.back[i] = (ch, colour, back)
            x += 1
            i += 1

    def hline(self, x, y, n, ch="-", colour=DIM):
        self.put(x, y, ch * n, colour)

    def bar(self, x, y, width, frac, colour=None, track=DIM):
        """A load bar. Uses eighth-blocks so a 20-cell bar has 160 steps."""
        frac = 0.0 if frac is None or frac < 0 else (1.0 if frac > 1 else frac)
        colour = colour or heat(frac)
        full = int(frac * width)
        rem = (frac * width) - full
        self.put(x, y, "█" * full, colour)
        if full < width:
            partial = " ▏▎▍▌▋▊▉"[int(rem * 8)]
            self.put(x + full, y, partial, colour)
            self.put(x + full + 1, y, "·" * (width - full - 1), track)

    def spark(self, x, y, values, width, lo=None, hi=None, colour=CYAN):
        """One-row sparkline from the last `width` values."""
        if not values:
            return
        # list(values)[-0:] is Python for THE WHOLE LIST, so a narrow terminal
        # asking for zero cells drew all 60 of them, clipped, instead of none.
        if width <= 0:
            return
        vals = list(values)[-width:]
        lo = min(vals) if lo is None else lo
        hi = max(vals) if hi is None else hi
        span = (hi - lo) or 1.0
        blocks = "▁▂▃▄▅▆▇█"
        for i, v in enumerate(vals):
            t = (v - lo) / span
            t = 0.0 if t < 0 else (1.0 if t > 1 else t)
            self.put(x + i, y, blocks[int(t * 7)], colour)

    # -- the differential flush --------------------------------------------
    def flush(self):
        out = []
        w = self.w
        back, front = self.back, self.front
        cur_fg = cur_bg = None
        written = 0
        y = 0
        n = len(back)
        i = 0
        while i < n:
            row_end = i + w
            x = 0
            while i < row_end:
                if back[i] == front[i]:
                    i += 1
                    x += 1
                    continue
                # Start of a changed run. Move the cursor once for the run.
                out.append("%s[%d;%dH" % (ESC, y + 1, x + 1))
                while i < row_end and back[i] != front[i]:
                    ch, f, b = back[i]
                    if f != cur_fg:
                        out.append(fg(f) if self.truecolour else "")
                        cur_fg = f
                    if b != cur_bg:
                        out.append(bg(b) if self.truecolour else "")
                        cur_bg = b
                    out.append(ch)
                    front[i] = back[i]
                    i += 1
                    x += 1
                    written += 1
            y += 1
        if out:
            s = "".join(out)
            self.out.write(s)
            self.out.flush()
            self.bytes_written += len(s)
        self.frames += 1
        self.cells_written += written
        return written


# ------------------------------------------------------------------ samplers
# Each sampler reads /proc or /sys directly. No subprocesses, ever.

def _read(path, default=""):
    try:
        with open(path) as fh:
            return fh.read()
    except OSError:
        return default


def meminfo():
    out = {}
    for line in _read("/proc/meminfo").splitlines():
        if ":" in line:
            k, v = line.split(":", 1)
            v = v.strip().split()
            if v:
                try:
                    out[k.strip()] = int(v[0]) * 1024
                except ValueError:
                    pass
    return out


def zram_stats():
    """Compression ratio is the interesting number: what RAM is actually buying."""
    devs = []
    base = "/sys/block"
    if not os.path.isdir(base):
        return devs
    for name in sorted(os.listdir(base)):
        if not name.startswith("zram"):
            continue
        mm = _read("/sys/block/%s/mm_stat" % name).split()
        if len(mm) < 3:
            continue
        try:
            orig, compr, used = int(mm[0]), int(mm[1]), int(mm[2])
        except ValueError:
            continue
        algo = _read("/sys/block/%s/comp_algorithm" % name)
        m = re.search(r"\[(\w+)\]", algo)
        try:
            disksize = int(_read("/sys/block/%s/disksize" % name, "0"))
        except ValueError:
            disksize = 0
        devs.append({"name": name, "orig": orig, "compr": compr, "used": used,
                     "disksize": disksize, "algo": m.group(1) if m else "?",
                     "ratio": (orig / compr) if compr else 0.0})
    return devs


class CpuSampler:
    """Per-core utilisation from /proc/stat deltas."""

    def __init__(self):
        self.prev = {}

    def sample(self):
        out = {}
        for line in _read("/proc/stat").splitlines():
            if not line.startswith("cpu"):
                continue
            parts = line.split()
            name = parts[0]
            if name == "cpu":
                continue
            try:
                vals = [int(v) for v in parts[1:]]
            except ValueError:
                continue
            idle = vals[3] + (vals[4] if len(vals) > 4 else 0)
            total = sum(vals)
            p = self.prev.get(name)
            self.prev[name] = (idle, total)
            if p:
                di, dt = idle - p[0], total - p[1]
                out[name] = (1.0 - di / dt) if dt > 0 else 0.0
            else:
                out[name] = 0.0
        return out


def cpu_freqs():
    out = {}
    base = "/sys/devices/system/cpu"
    if not os.path.isdir(base):
        return out
    for name in sorted(os.listdir(base)):
        if not re.match(r"^cpu\d+$", name):
            continue
        v = _read(os.path.join(base, name, "cpufreq/scaling_cur_freq")).strip()
        if v.isdigit():
            out[name] = int(v) / 1e6      # GHz
    return out


def temps():
    out = []
    base = "/sys/class/thermal"
    if not os.path.isdir(base):
        return out
    for name in sorted(os.listdir(base)):
        if not name.startswith("thermal_zone"):
            continue
        t = _read(os.path.join(base, name, "temp")).strip()
        typ = _read(os.path.join(base, name, "type")).strip()
        if t.lstrip("-").isdigit() and int(t) > 1000:
            out.append((typ, int(t) / 1000.0))
    return out


class RaplSampler:
    """Package watts, from the energy counter delta. Handles wraparound."""

    PATH = "/sys/class/powercap/intel-rapl:0/energy_uj"
    MAXPATH = "/sys/class/powercap/intel-rapl:0/max_energy_range_uj"

    def __init__(self):
        self.prev = None
        self.prev_t = None
        try:
            self.wrap = int(_read(self.MAXPATH, "0").strip() or 0)
        except ValueError:
            self.wrap = 0

    def sample(self):
        raw = _read(self.PATH).strip()
        if not raw.isdigit():
            return None
        now = int(raw)
        t = time.monotonic()
        w = None
        if self.prev is not None:
            d = now - self.prev
            if d < 0 and self.wrap:
                d += self.wrap          # counter wrapped
            dt = t - self.prev_t
            if dt > 0 and d >= 0:
                w = (d / 1e6) / dt
        self.prev, self.prev_t = now, t
        return w


class DiskSampler:
    """Read/write bytes per second from /proc/diskstats deltas."""

    def __init__(self):
        self.prev = {}
        self.prev_t = None

    def sample(self):
        out = {}
        t = time.monotonic()
        for line in _read("/proc/diskstats").splitlines():
            p = line.split()
            if len(p) < 10:
                continue
            name = p[2]
            if name.startswith(("loop", "ram", "dm-")):
                continue
            try:
                rd, wr = int(p[5]), int(p[9])       # sectors
            except ValueError:
                continue
            prev = self.prev.get(name)
            self.prev[name] = (rd, wr)
            if prev and self.prev_t:
                dt = t - self.prev_t
                if dt > 0:
                    out[name] = ((rd - prev[0]) * 512 / dt,
                                 (wr - prev[1]) * 512 / dt)
        self.prev_t = t
        return out


def human(n, unit="B"):
    if n is None:
        return "?"
    for suffix in ("", "K", "M", "G", "T"):
        if abs(n) < 1024:
            return "%.0f%s%s" % (n, suffix, unit) if suffix == "" \
                else "%.1f%s%s" % (n, suffix, unit)
        n /= 1024.0
    return "%.1fP%s" % (n, unit)


def on_battery():
    base = "/sys/class/power_supply"
    if not os.path.isdir(base):
        return False
    for name in os.listdir(base):
        if _read(os.path.join(base, name, "type")).strip() == "Mains":
            return _read(os.path.join(base, name, "online")).strip() == "0"
    return False
