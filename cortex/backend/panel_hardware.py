#!/usr/bin/env python3
"""panel_hardware - HARDWARE panel: every switch fpms-hw exposes, from the app.

Contract
--------
    state()   -> dict                     fpms-hw --json, plus sudo_ready
    actions() -> {name: callable(params) -> dict}

This module runs exactly ONE program: /usr/local/bin/fpms-hw. It never calls
sudo itself, never uses a shell, and never asks for a password. fpms-hw
reaches root through `sudo -n /usr/local/sbin/fpms-hwctl`, which the sudoers
rule allows without a password; if that rule is missing the change is refused
by fpms-hw, and the refusal is shown next to the control.

Every name the UI sends is checked against the registry fpms-hw itself just
reported (or a fixed list, for presets and session commands) BEFORE anything
runs, and values are checked against that control's own spec. fpms-hwctl
checks again as root - this is the first gate, not the only one.

WHY THE CACHE, AND WHY IT IS LONGER THAN IT LOOKS
-------------------------------------------------
`fpms-hw --json` walks sysfs, efibootmgr, iw, wpctl and xrandr: ~0.3 s of a
core. The registry derives a panel's refresh interval from its measured cost,
but a cached call costs ~0 ms, which would talk the registry into calling
every second and leave the cache TTL as the real rate - 6% of a core forever,
on a 2-core laptop that throttles. So the TTL itself holds the budget:
  * this panel on screen (or no registry to ask): max(5 s, cost / 2%)
    -> ~15 s at the measured cost, the same 2% the registry gives a focused panel
  * any other panel on screen, or none: 120 s, the registry's background cap
An action always refreshes the cache immediately, so a change the operator
makes shows at once; only changes made OUTSIDE the app wait for the TTL.
"""

import json
import os
import subprocess
import sys
import threading
import time

PANEL = "hardware"
FPMS_HW = "/usr/local/bin/fpms-hw"
HWCTL = "/usr/local/sbin/fpms-hwctl"

RUN_TIMEOUT_S = 8.0
CACHE_MIN_S = 5.0
FOCUS_DUTY = 0.02
BACKGROUND_TTL_S = 120.0
SUDO_TTL_S = 60.0

PRESETS = ("cool", "balanced", "performance", "battery")
SESSION_CMDS = ("volume", "mic", "mute", "unmute", "mic-mute", "mic-unmute")

_lock = threading.Lock()
_cache = {"data": None, "error": None, "at": 0.0, "cost_s": 0.3}
_sudo = {"ok": None, "at": 0.0}


def _run(args, timeout=RUN_TIMEOUT_S):
    """Run fpms-hw with an argv list. Returns (rc, stdout, stderr)."""
    argv = [FPMS_HW] + list(args)
    env = dict(os.environ)
    env.pop("PYTHONPATH", None)
    try:
        p = subprocess.run(argv, capture_output=True, text=True, timeout=timeout,
                           stdin=subprocess.DEVNULL, env=env)
        return p.returncode, p.stdout, p.stderr
    except subprocess.TimeoutExpired:
        return 124, "", "fpms-hw timed out after %.0f s" % timeout
    except OSError as exc:
        return 127, "", "could not run fpms-hw: %s" % exc


def _focus():
    """The panel the UI says is on screen, or '?' when there is no registry."""
    reg = getattr(sys.modules.get("__main__"), "PANELS", None)
    if reg is None or not hasattr(reg, "focus"):
        return "?"
    return reg.focus


def _ttl():
    f = _focus()
    if f == "?" or f == PANEL:
        return max(CACHE_MIN_S, _cache["cost_s"] / FOCUS_DUTY)
    return BACKGROUND_TTL_S


def _sudo_ready():
    now = time.monotonic()
    if _sudo["ok"] is not None and now - _sudo["at"] < SUDO_TTL_S:
        return _sudo["ok"]
    try:
        p = subprocess.run(["sudo", "-n", "-l", HWCTL], capture_output=True, text=True,
                           timeout=5, stdin=subprocess.DEVNULL)
        ok = p.returncode == 0
    except (OSError, subprocess.TimeoutExpired):
        ok = False
    _sudo.update(ok=ok, at=now)
    return ok


def _refresh():
    """Run fpms-hw --json now. Caller holds _lock."""
    t0 = time.monotonic()
    rc, out, err = _run(["--json"])
    cost = time.monotonic() - t0
    _cache["cost_s"] = 0.7 * _cache["cost_s"] + 0.3 * cost
    _cache["at"] = time.monotonic()
    if rc != 0:
        _cache["error"] = "fpms-hw --json exited %d: %s" % (rc, (err or out).strip()[:300])
        return
    try:
        data = json.loads(out)
        if not isinstance(data, dict) or not isinstance(data.get("controls"), list):
            raise ValueError("no controls list")
    except ValueError as exc:
        _cache["error"] = "fpms-hw --json output unreadable: %s" % exc
        return
    _cache["data"], _cache["error"] = data, None


def _snapshot(force=False):
    with _lock:
        if force or _cache["data"] is None or time.monotonic() - _cache["at"] >= _ttl():
            _refresh()
        return _cache["data"], _cache["error"]


def state() -> dict:
    data, err = _snapshot()
    out = dict(data) if data else {"controls": [], "session": {}, "saved": {},
                                   "presets": {}, "not_controllable": {}}
    out["sudo_ready"] = _sudo_ready()
    out["error"] = err
    out["age_s"] = round(time.monotonic() - _cache["at"], 1) if _cache["at"] else None
    out["refresh_s"] = round(_ttl(), 1)
    return out


# --------------------------------------------------------------------------
# actions
# --------------------------------------------------------------------------
def _result(rc, out, err, value=None):
    text_err = (err or "").strip()
    return {"ok": rc == 0, "output": (out or "").strip()[:600],
            "error": None if rc == 0 else (text_err or "fpms-hw exited %d" % rc)[:600],
            "value": value, "rc": rc}


def _refused(msg):
    return {"ok": False, "output": "", "error": msg, "value": None}


def _control(name):
    data, _ = _snapshot()
    for c in (data or {}).get("controls", []):
        if c.get("name") == name:
            return c
    return None


def _value_after(name, out):
    for line in (out or "").splitlines():
        if line.startswith(name + " = "):
            return line[len(name) + 3:].strip()
    return None


def act_set(params):
    name = str(params.get("name", ""))
    c = _control(name)
    if c is None:
        return _refused("unknown control %r" % name)
    spec = c.get("spec") or {}
    raw = params.get("value")
    if spec.get("type") == "choice":
        value = str(raw)
        if value not in spec.get("options", []):
            return _refused("%s must be one of: %s" % (name, ", ".join(spec.get("options", []))))
    elif spec.get("type") == "int":
        try:
            iv = int(str(raw).strip())
        except ValueError:
            return _refused("%s needs a whole number" % name)
        if not spec["min"] <= iv <= spec["max"]:
            return _refused("%s must be %d-%d %s" % (name, spec["min"], spec["max"],
                                                     spec.get("unit", "")))
        value = str(iv)
    else:
        return _refused("%s has an unknown spec type" % name)
    save = params.get("save") is True
    i_know = params.get("i_know") is True
    if save and c.get("risky"):
        return _refused("%s is risky and is never re-applied at boot, so it cannot be saved" % name)
    argv = [name, value] + (["--save"] if save else []) + (["--i-know"] if i_know else [])
    rc, out, err = _run(argv, timeout=20)
    with _lock:
        _refresh()
    fresh = _control(name)
    return _result(rc, out, err, _value_after(name, out) or (fresh or {}).get("value"))


def act_unsave(params):
    name = str(params.get("name", ""))
    if _control(name) is None:
        return _refused("unknown control %r" % name)
    rc, out, err = _run(["unsave", name])
    with _lock:
        _refresh()
    return _result(rc, out, err)


def act_preset(params):
    name = str(params.get("name", ""))
    if name not in PRESETS:
        return _refused("unknown preset %r (%s)" % (name, ", ".join(PRESETS)))
    argv = ["preset", name] + (["--save"] if params.get("save") is True else [])
    rc, out, err = _run(argv, timeout=40)
    with _lock:
        _refresh()
    return _result(rc, out, err, name)


def act_session(params):
    cmd = str(params.get("cmd", ""))
    if cmd not in SESSION_CMDS:
        return _refused("unknown session command %r" % cmd)
    argv = [cmd]
    if cmd in ("volume", "mic"):
        try:
            v = int(str(params.get("value", "")).strip())
        except ValueError:
            return _refused("%s needs a whole number 0-100" % cmd)
        if not 0 <= v <= 100:
            return _refused("%s must be 0-100" % cmd)
        argv.append(str(v))
    rc, out, err = _run(argv)
    with _lock:
        _refresh()
    sess = (_cache["data"] or {}).get("session", {})
    return _result(rc, out, err, sess.get("mic" if cmd.startswith("mic") else "volume"))


def act_refresh(params):
    _snapshot(force=True)
    return {"ok": True, "output": "", "error": _cache["error"], "value": None}


def actions() -> dict:
    return {
        "set": act_set,
        "unsave": act_unsave,
        "preset": act_preset,
        "session": act_session,
        "refresh": act_refresh,
    }
