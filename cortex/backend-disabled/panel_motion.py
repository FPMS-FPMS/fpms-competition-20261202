#!/usr/bin/env python3
"""panel_motion - MOTION panel backend for FPMS Cortex.

Surfaces the accelerometer this machine has always had and never used
(iio:device0, `accel_3d` - it ships for screen auto-rotation on this
convertible). On a ground station it answers: is the machine level, and did
something just knock it.

This panel does NO sampling. fpms-motiond polls at 50 Hz and publishes a dict;
this copies it. A 2 s motion window cannot be gathered inside a state() call
that has to return in milliseconds, and sampling here would also fight the
daemon for the sensor.

THE ONE THING THIS PANEL MUST NEVER DO is show a plausible resting value when
the sensor has not woken. The HID sensor hub returns exactly raw (0, 0, 1000) -
"perfectly level, exactly 1 g" - for the first reads after idle. fpms-motiond
rejects that sentinel; if the daemon is not publishing, this panel says so
rather than reading the sysfs files itself and inheriting the lie.
"""

import json
import os
import time

STATUS = "/run/fpms-motion/status.json"
IIO = "/sys/bus/iio/devices/iio:device0"


def _json(path, max_age=None):
    try:
        with open(path) as f:
            d = json.load(f)
    except (OSError, ValueError):
        return None
    if max_age is not None:
        ts = d.get("ts")
        if not ts or (time.time() - ts) > max_age:
            d["stale"] = True
    return d


def _present():
    try:
        with open(os.path.join(IIO, "name")) as f:
            return f.read().strip() == "accel_3d"
    except OSError:
        return False


def state() -> dict:
    present = _present()
    st = _json(STATUS, max_age=15)
    running = bool(st) and not st.get("stale")
    return {
        "present": present,
        "running": running,
        "device": "iio:device0 accel_3d" if present else None,
        "hz": (st or {}).get("hz"),
        "window_s": (st or {}).get("window_s"),
        "x": (st or {}).get("x"),
        "y": (st or {}).get("y"),
        "z": (st or {}).get("z"),
        "magnitude": (st or {}).get("magnitude"),
        "pitch_deg": (st or {}).get("pitch_deg"),
        "roll_deg": (st or {}).get("roll_deg"),
        "rms_ms2": (st or {}).get("rms_ms2"),
        "peak_ms2": (st or {}).get("peak_ms2"),
        "moving": (st or {}).get("moving"),
        "bumps": (st or {}).get("bumps"),
        "last_bump": (st or {}).get("last_bump"),
        "threshold_ms2": (st or {}).get("bump_threshold_ms2"),
        "noise_floor_ms2": (st or {}).get("noise_floor_ms2"),
        "g_ref": (st or {}).get("g_ref"),
        "scale_error_pct": (st or {}).get("scale_error_pct"),
        "note": None if running else (
            "fpms-motiond is not publishing. Values are NOT shown from a direct "
            "read on purpose: a cold sensor returns a synthetic 'level and "
            "still' default. Start it with: systemctl --user start fpms-motiond"
            if present else "no accel_3d device on this machine"),
    }


def actions() -> dict:
    # Nothing here. A button that starts or stops the sampler would let the
    # panel disable the thing it exists to report, and a motion sensor that a
    # click can silence is worse than none.
    return {}
