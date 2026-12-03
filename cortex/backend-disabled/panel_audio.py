"""FPMS Cortex - Audio panel (PipeWire + WirePlumber).

Python 3.13 stdlib only. Every subprocess call has a timeout, none use
shell=True, and every return code is inspected.

Why pw-dump and not `wpctl status` scraping
-------------------------------------------
`pw-dump` emits the whole graph as JSON, which json.loads parses exactly.
`wpctl status` is a tree drawn with box characters for humans and changes
shape between releases. pw-dump is used for reading; wpctl is used only for
the small set of mutations it exposes cleanly (volume, mute, default,
profile, route).

The cubic volume curve - measured, and the trap in this panel
-------------------------------------------------------------
pw-dump reports raw linear gain. wpctl reports and accepts the CUBED-ROOT
of it, which is what every desktop volume slider shows. Verified here:
the sink read 0.063997 raw while `wpctl get-volume 54` printed 0.40, and
0.40 ** 3 == 0.064. Feeding a raw value to wpctl (or a wpctl value into a
gain calculation) is off by a factor of six at the low end. Both numbers are
carried explicitly below and named, so the two can never be confused.

Hardware truth on this machine (measured, not assumed)
------------------------------------------------------
  * One ALSA card only: 0 [PCH] HDA Intel PCH (Realtek ALC255).
  * HDMI exists in ALSA (pcm 00-03, 00-07, 00-08) but PipeWire exposes NO
    HDMI sink, because every hdmi-* card profile reports available=no with
    no cable attached. The panel therefore lists HDMI from the card's
    profile/route list and marks it unavailable rather than hiding it.
  * THERE IS NO WEBCAM MICROPHONE. "HD WebCam" is a Video/Source (V4L2)
    only; /proc/asound/cards has exactly one card and no USB audio device.
    The only capture route is analog-input-internal-mic. The panel reports
    that instead of inventing a device.

VU meters
---------
audioop was removed in Python 3.13, so peak/RMS is computed by hand over an
array('h') of s16 samples captured from `pw-record --target <id>`. Recording
a sink's node id captures its monitor, which is how a playback VU is read.
"""

from __future__ import annotations

import array
import json
import math
import os
import shutil
import subprocess
import threading
import time

WPCTL = shutil.which("wpctl") or "/usr/bin/wpctl"
PW_DUMP = shutil.which("pw-dump") or "/usr/bin/pw-dump"
PW_RECORD = shutil.which("pw-record") or "/usr/bin/pw-record"

_TIMEOUT = 5
_TIMEOUT_DUMP = 8

# VU capture format
_VU_RATE = 16000
_VU_CHANNELS = 1
_VU_CHUNK_FRAMES = 1024
_VU_BYTES = _VU_CHUNK_FRAMES * 2 * _VU_CHANNELS
_VU_IDLE_STOP = 12.0     # seconds without a poll before a monitor shuts down


class PanelError(Exception):
    pass


def _run(argv, timeout=_TIMEOUT, check=True):
    """Run argv. Returns (rc, stdout, stderr). Never shell=True, always
    timed, and the rc is never dropped on the floor."""
    if not isinstance(argv, (list, tuple)) or not argv:
        raise PanelError("internal: _run needs a non-empty argv list")
    try:
        p = subprocess.run(list(argv), capture_output=True, text=True,
                           timeout=timeout, shell=False, check=False)
    except FileNotFoundError:
        raise PanelError(f"{argv[0]}: not found") from None
    except subprocess.TimeoutExpired:
        raise PanelError(f"{os.path.basename(argv[0])}: timed out after {timeout}s")
    except OSError as exc:
        raise PanelError(f"{os.path.basename(argv[0])}: {exc}") from None
    if check and p.returncode != 0:
        lines = (p.stderr or p.stdout or "").strip().splitlines()
        raise PanelError(
            f"{os.path.basename(argv[0])} failed (rc={p.returncode}): "
            f"{lines[0] if lines else 'no output'}"
        )
    return p.returncode, p.stdout, p.stderr


# ---------------------------------------------------------------------------
# Volume curve
# ---------------------------------------------------------------------------

def raw_to_display(raw):
    """PipeWire linear gain -> the 0..1 value wpctl and sliders use."""
    try:
        raw = float(raw)
    except (TypeError, ValueError):
        return 0.0
    if raw <= 0.0:
        return 0.0
    return raw ** (1.0 / 3.0)


def display_to_raw(disp):
    """Slider 0..1 -> PipeWire linear gain."""
    try:
        disp = float(disp)
    except (TypeError, ValueError):
        return 0.0
    return max(0.0, disp) ** 3.0


# ---------------------------------------------------------------------------
# Graph
# ---------------------------------------------------------------------------

def _dump():
    rc, out, err = _run([PW_DUMP], timeout=_TIMEOUT_DUMP, check=True)
    try:
        return json.loads(out)
    except json.JSONDecodeError as exc:
        raise PanelError(f"pw-dump produced unparseable JSON: {exc}") from None


def _props(obj):
    return (obj.get("info") or {}).get("props") or {}


def _params(obj):
    return (obj.get("info") or {}).get("params") or {}


def _node_volume(obj):
    """Extract volume/mute from a node's Props param."""
    vol = {"raw": None, "display": None, "mute": None,
           "channels": [], "channel_map": []}
    for pr in _params(obj).get("Props", []):
        if "channelVolumes" in pr or "volume" in pr or "mute" in pr:
            chans = pr.get("channelVolumes") or []
            if chans:
                raw = sum(chans) / len(chans)
            else:
                raw = pr.get("volume")
            if raw is not None:
                vol["raw"] = raw
                vol["display"] = raw_to_display(raw)
                vol["percent"] = int(round(raw_to_display(raw) * 100))
            vol["channels"] = [raw_to_display(c) for c in chans]
            vol["channel_map"] = pr.get("channelMap") or []
            if "mute" in pr:
                vol["mute"] = bool(pr["mute"])
            break
    vol.setdefault("percent", 0)
    return vol


def _defaults(objs):
    """Read the default sink/source names from the metadata object.

    A Metadata object carries its props at the TOP level, not under "info"
    the way a Node or Device does. Using the node-shaped accessor here
    silently yields {} and every device then reports is_default=False - which
    is exactly the kind of quietly-wrong read this codebase keeps paying for.
    """
    out = {"sink": None, "source": None}
    for o in objs:
        if o.get("type") != "PipeWire:Interface:Metadata":
            continue
        meta_props = o.get("props") or _props(o)
        if meta_props.get("metadata.name") != "default":
            continue
        for m in o.get("metadata", []) or []:
            key = m.get("key", "")
            val = m.get("value")
            name = val.get("name") if isinstance(val, dict) else val
            if key == "default.audio.sink":
                out["sink"] = name
            elif key == "default.audio.source":
                out["source"] = name
        break
    return out


def _classify(objs):
    sinks, sources, streams, devices, video_sources = [], [], [], [], []
    by_id = {o.get("id"): o for o in objs}
    defaults = _defaults(objs)

    for o in objs:
        t = o.get("type")
        if t == "PipeWire:Interface:Device":
            p = _props(o)
            if p.get("media.class") != "Audio/Device":
                # v4l2 cameras land here too; keep only audio cards.
                if "alsa" not in (p.get("device.api") or ""):
                    continue
            devices.append(_device_entry(o))
            continue
        if t != "PipeWire:Interface:Node":
            continue

        p = _props(o)
        mc = p.get("media.class") or ""
        name = p.get("node.name") or ""
        entry = {
            "id": o.get("id"),
            "name": name,
            "description": p.get("node.description") or p.get("node.nick") or name,
            "media_class": mc,
            "device_id": p.get("device.id"),
            "card_name": p.get("alsa.card_name") or p.get("api.alsa.card.name"),
            "volume": _node_volume(o),
        }
        if mc == "Audio/Sink":
            entry["is_default"] = name == defaults["sink"]
            entry["kind"] = "sink"
            entry["monitor_of"] = None
            sinks.append(entry)
        elif mc == "Audio/Source":
            entry["is_default"] = name == defaults["source"]
            entry["kind"] = "source"
            entry["is_monitor"] = name.endswith(".monitor")
            sources.append(entry)
        elif mc.startswith("Stream/Output/Audio") or mc.startswith("Stream/Input/Audio"):
            cid = p.get("client.id")
            client = by_id.get(cid)
            app = (p.get("application.name")
                   or (_props(client).get("application.name") if client else None)
                   or p.get("node.name") or "application")
            entry.update({
                "kind": "stream",
                "direction": "playback" if "Output" in mc else "capture",
                "application": app,
                "binary": p.get("application.process.binary"),
                "pid": p.get("application.process.id"),
                "media_name": p.get("media.name"),
                "target": p.get("target.object") or p.get("node.target"),
            })
            streams.append(entry)
        elif mc == "Video/Source":
            video_sources.append({
                "id": o.get("id"), "name": name,
                "description": p.get("node.description") or name,
            })

    return {
        "sinks": sinks, "sources": sources, "streams": streams,
        "devices": devices, "video_sources": video_sources,
        "defaults": defaults,
    }


def _device_entry(o):
    p = _props(o)
    par = _params(o)
    profiles, routes = [], []
    active_profile = None
    for pr in par.get("Profile", []):
        active_profile = {"index": pr.get("index"), "name": pr.get("name"),
                          "description": pr.get("description")}
        break
    for pr in par.get("EnumProfile", []):
        avail = pr.get("available")
        profiles.append({
            "index": pr.get("index"),
            "name": pr.get("name"),
            "description": pr.get("description"),
            "available": avail,
            "usable": avail != "no",
            "is_hdmi": "hdmi" in (pr.get("name") or ""),
            "active": active_profile is not None and pr.get("index") == active_profile["index"],
        })
    active_routes = {}
    for r in par.get("Route", []):
        active_routes[(r.get("direction"), r.get("device"))] = r.get("index")
    for r in par.get("EnumRoute", []):
        avail = r.get("available")
        routes.append({
            "index": r.get("index"),
            "name": r.get("name"),
            "description": r.get("description"),
            "direction": r.get("direction"),
            "available": avail,
            "usable": avail != "no",
            "active": r.get("index") in active_routes.values(),
        })
    return {
        "id": o.get("id"),
        "name": p.get("device.name"),
        "description": p.get("device.description") or p.get("device.name"),
        "api": p.get("device.api"),
        "active_profile": active_profile,
        "profiles": profiles,
        "routes": routes,
    }


def _alsa_cards():
    """Ground truth for what hardware exists, independent of PipeWire."""
    cards, pcms = [], []
    try:
        with open("/proc/asound/cards", "r", encoding="utf-8", errors="replace") as fh:
            text = fh.read()
        for line in text.splitlines():
            line = line.strip()
            if not line or line.startswith("("):
                continue
            if line[0].isdigit():
                cards.append(line)
    except OSError:
        pass
    try:
        with open("/proc/asound/pcm", "r", encoding="utf-8", errors="replace") as fh:
            for line in fh:
                line = line.strip()
                if line:
                    pcms.append(line)
    except OSError:
        pass
    return {"cards": cards, "pcm": pcms}


# ---------------------------------------------------------------------------
# VU meters
# ---------------------------------------------------------------------------

class _Vu:
    """One pw-record capture reduced to peak/RMS.

    pw-record is spawned with an explicit --target so it follows the node the
    UI asked for. The reader thread is a daemon and the process is killed when
    nobody has polled for _VU_IDLE_STOP seconds, so a forgotten meter cannot
    keep a capture stream (and a wakelock on the card) open forever.
    """

    def __init__(self, target_id):
        self.target = str(target_id)
        self.peak = 0.0
        self.rms = 0.0
        self.db = -90.0
        self.error = None
        self.started = time.time()
        self.last_poll = time.time()
        self._proc = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    def _reader(self):
        try:
            self._proc = subprocess.Popen(
                [PW_RECORD, "--target", self.target,
                 "--format", "s16", "--rate", str(_VU_RATE),
                 "--channels", str(_VU_CHANNELS),
                 "--latency", f"{_VU_CHUNK_FRAMES}/{_VU_RATE}", "-"],
                stdout=subprocess.PIPE, stderr=subprocess.PIPE, shell=False,
            )
        except (OSError, ValueError) as exc:
            self.error = f"pw-record: {exc}"
            return

        buf = self._proc.stdout
        try:
            while not self._stop.is_set():
                chunk = buf.read(_VU_BYTES)
                if not chunk:
                    break
                if len(chunk) % 2:
                    chunk = chunk[:-1]
                if not chunk:
                    continue
                samples = array.array("h")
                samples.frombytes(chunk)
                if not samples:
                    continue
                peak = 0
                total = 0
                for s in samples:
                    a = -s if s < 0 else s
                    if a > peak:
                        peak = a
                    total += s * s
                n = len(samples)
                self.peak = peak / 32768.0
                self.rms = math.sqrt(total / n) / 32768.0
                self.db = 20.0 * math.log10(self.rms) if self.rms > 1e-6 else -90.0
                if time.time() - self.last_poll > _VU_IDLE_STOP:
                    break
        except (OSError, ValueError) as exc:
            self.error = str(exc)
        finally:
            self._terminate()

    def _terminate(self):
        p = self._proc
        if p is None:
            return
        if p.poll() is None:
            p.terminate()
            try:
                p.wait(timeout=2)
            except subprocess.TimeoutExpired:
                p.kill()
                try:
                    p.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    pass
        # pw-record exits non-zero when we terminate it; that is expected and
        # is NOT treated as an error. Any other non-zero rc is surfaced.
        rc = p.returncode
        if rc not in (0, None) and rc > 0 and self.error is None and not self._stop.is_set():
            err = ""
            try:
                err = (p.stderr.read() or b"").decode("utf-8", "replace").strip()
            except (OSError, ValueError):
                pass
            if err:
                self.error = f"pw-record rc={rc}: {err.splitlines()[0]}"
        for stream in (p.stdout, p.stderr):
            try:
                if stream:
                    stream.close()
            except OSError:
                pass

    def read(self):
        self.last_poll = time.time()
        return {
            "target": self.target,
            "peak": round(self.peak, 5),
            "rms": round(self.rms, 5),
            "db": round(self.db, 1),
            # A 0..1 bar with a -60 dB floor reads far better than raw RMS.
            "level": round(max(0.0, min(1.0, (self.db + 60.0) / 60.0)), 4),
            "alive": self._thread.is_alive(),
            "error": self.error,
            "uptime_s": round(time.time() - self.started, 1),
        }

    def stop(self):
        self._stop.set()
        self._terminate()


_vu_lock = threading.Lock()
_vu_meters = {}


def _vu_reap():
    dead = [k for k, v in _vu_meters.items()
            if not v._thread.is_alive() or time.time() - v.last_poll > _VU_IDLE_STOP]
    for k in dead:
        try:
            _vu_meters.pop(k).stop()
        except Exception:
            _vu_meters.pop(k, None)


# ---------------------------------------------------------------------------
# Public contract
# ---------------------------------------------------------------------------

def state():
    st = {"panel": "audio", "backend": "PipeWire + WirePlumber", "errors": [],
          "notes": []}
    started = time.time()

    try:
        objs = _dump()
    except PanelError as exc:
        st["errors"].append(str(exc))
        objs = []

    core = next((o for o in objs if o.get("type") == "PipeWire:Interface:Core"), None)
    if core:
        # version is a field of "info", not one of its props.
        st["version"] = (core.get("info") or {}).get("version")

    g = _classify(objs) if objs else {
        "sinks": [], "sources": [], "streams": [], "devices": [],
        "video_sources": [], "defaults": {"sink": None, "source": None},
    }
    st.update(g)
    st["alsa"] = _alsa_cards()

    # Surface outputs the hardware has but PipeWire is not exposing, instead of
    # pretending they do not exist.
    unavailable = []
    for dev in st["devices"]:
        for pr in dev["profiles"]:
            if pr["is_hdmi"] and not pr["usable"]:
                unavailable.append({
                    "device_id": dev["id"], "kind": "profile",
                    "index": pr["index"], "description": pr["description"],
                    "why": "available=no - no HDMI/DisplayPort sink is connected",
                })
        for r in dev["routes"]:
            if not r["usable"]:
                unavailable.append({
                    "device_id": dev["id"], "kind": "route",
                    "index": r["index"], "description": r["description"],
                    "direction": r["direction"],
                    "why": "available=no - nothing plugged into that jack",
                })
    st["unavailable_outputs"] = unavailable

    if not any(s.get("kind") == "source" and not s.get("is_monitor")
               and "usb" in (s.get("name") or "").lower() for s in st["sources"]):
        st["notes"].append(
            "No USB/webcam microphone exists on this machine. 'HD WebCam' is a "
            "V4L2 video source only and /proc/asound/cards lists exactly one "
            "card (HDA Intel PCH). The sole capture path is the internal "
            "analog microphone."
        )
    if any(u["kind"] == "profile" for u in unavailable):
        st["notes"].append(
            "HDMI audio is present in ALSA but every hdmi-* card profile is "
            "available=no with no cable attached. Plug HDMI in and the profile "
            "becomes selectable; it is listed disabled rather than hidden."
        )

    st["volume_curve"] = {
        "model": "wpctl/slider value = cbrt(pipewire raw gain)",
        "verified": "raw 0.063997 <-> wpctl 0.40, and 0.40**3 == 0.064",
    }

    with _vu_lock:
        _vu_reap()
        st["vu"] = {k: v.read() for k, v in _vu_meters.items()}

    st["elapsed_ms"] = int((time.time() - started) * 1000)
    return st


def _node_ids(kinds=("sink", "source", "stream")):
    st_objs = _dump()
    g = _classify(st_objs)
    ids = {}
    for k in ("sinks", "sources", "streams"):
        for e in g[k]:
            ids[e["id"]] = e
    return ids


def _require_id(params, key="id"):
    raw = (params or {}).get(key)
    try:
        return int(raw)
    except (TypeError, ValueError):
        raise PanelError(f"{key} must be an integer node id (got {raw!r})")


def _act_set_volume(params):
    """Set a node volume. `volume` is the SLIDER value (0..1.5), the same
    scale wpctl prints - not the raw PipeWire gain."""
    p = params or {}
    try:
        nid = _require_id(p)
    except PanelError as exc:
        return {"ok": False, "error": str(exc)}
    try:
        vol = float(p.get("volume"))
    except (TypeError, ValueError):
        return {"ok": False, "error": "volume must be a number in 0..1.5"}
    if not (0.0 <= vol <= 1.5):
        return {"ok": False, "error": "volume out of range 0..1.5"}
    try:
        _run([WPCTL, "set-volume", str(nid), f"{vol:.4f}"], check=True)
    except PanelError as exc:
        return {"ok": False, "error": str(exc)}
    return {"ok": True, "id": nid, "volume": vol, "raw_gain": display_to_raw(vol)}


def _act_step_volume(params):
    p = params or {}
    try:
        nid = _require_id(p)
    except PanelError as exc:
        return {"ok": False, "error": str(exc)}
    try:
        step = float(p.get("step", 0.05))
    except (TypeError, ValueError):
        return {"ok": False, "error": "step must be a number"}
    if abs(step) > 0.5:
        return {"ok": False, "error": "step is limited to +/-0.5"}
    arg = f"{abs(step) * 100:.0f}%{'+' if step >= 0 else '-'}"
    try:
        _run([WPCTL, "set-volume", str(nid), arg], check=True)
    except PanelError as exc:
        return {"ok": False, "error": str(exc)}
    return {"ok": True, "id": nid, "applied": arg}


def _act_set_mute(params):
    p = params or {}
    try:
        nid = _require_id(p)
    except PanelError as exc:
        return {"ok": False, "error": str(exc)}
    mode = p.get("mute", "toggle")
    if mode in (True, "true", 1, "1"):
        arg = "1"
    elif mode in (False, "false", 0, "0"):
        arg = "0"
    elif mode == "toggle":
        arg = "toggle"
    else:
        return {"ok": False, "error": "mute must be true, false, or 'toggle'"}
    try:
        _run([WPCTL, "set-mute", str(nid), arg], check=True)
    except PanelError as exc:
        return {"ok": False, "error": str(exc)}
    return {"ok": True, "id": nid, "mute": arg}


def _act_set_default(params):
    p = params or {}
    try:
        nid = _require_id(p)
    except PanelError as exc:
        return {"ok": False, "error": str(exc)}
    try:
        _run([WPCTL, "set-default", str(nid)], check=True)
    except PanelError as exc:
        return {"ok": False, "error": str(exc)}
    return {"ok": True, "id": nid}


def _act_set_profile(params):
    p = params or {}
    try:
        did = _require_id(p, "device_id")
        idx = int(p.get("index"))
    except (PanelError, TypeError, ValueError) as exc:
        return {"ok": False, "error": f"device_id and index are required: {exc}"}
    # Refuse a profile the card says is not available - selecting an
    # unavailable HDMI profile silently produces a sink that plays to nothing.
    try:
        for dev in _classify(_dump())["devices"]:
            if dev["id"] != did:
                continue
            for pr in dev["profiles"]:
                if pr["index"] == idx and not pr["usable"]:
                    return {
                        "ok": False,
                        "error": (
                            f"Profile {idx} ({pr['description']}) reports "
                            "available=no. Selecting it yields a sink that "
                            "plays to nothing. Connect the cable first."
                        ),
                    }
    except PanelError as exc:
        return {"ok": False, "error": str(exc)}
    try:
        _run([WPCTL, "set-profile", str(did), str(idx)], check=True)
    except PanelError as exc:
        return {"ok": False, "error": str(exc)}
    return {"ok": True, "device_id": did, "index": idx}


def _act_set_route(params):
    p = params or {}
    try:
        did = _require_id(p, "device_id")
        idx = int(p.get("index"))
    except (PanelError, TypeError, ValueError) as exc:
        return {"ok": False, "error": f"device_id and index are required: {exc}"}
    try:
        _run([WPCTL, "set-route", str(did), str(idx)], check=True)
    except PanelError as exc:
        return {"ok": False, "error": str(exc)}
    return {"ok": True, "device_id": did, "index": idx}


def _act_vu_start(params):
    p = params or {}
    try:
        nid = _require_id(p)
    except PanelError as exc:
        return {"ok": False, "error": str(exc)}
    with _vu_lock:
        _vu_reap()
        key = str(nid)
        if key in _vu_meters and _vu_meters[key]._thread.is_alive():
            return {"ok": True, "id": nid, "already": True,
                    "vu": _vu_meters[key].read()}
        if len(_vu_meters) >= 4:
            return {"ok": False,
                    "error": "at most 4 VU meters at once; stop one first"}
        _vu_meters[key] = _Vu(nid)
    time.sleep(0.35)   # let the first chunk land so the UI is not blank
    with _vu_lock:
        return {"ok": True, "id": nid, "vu": _vu_meters[key].read()}


def _act_vu_read(params):
    with _vu_lock:
        _vu_reap()
        return {"ok": True, "vu": {k: v.read() for k, v in _vu_meters.items()}}


def _act_vu_stop(params):
    p = params or {}
    key = str(p.get("id", "")) if p.get("id") is not None else ""
    with _vu_lock:
        if key:
            m = _vu_meters.pop(key, None)
            if m:
                m.stop()
            return {"ok": True, "stopped": [key] if m else []}
        stopped = list(_vu_meters)
        for k in stopped:
            _vu_meters.pop(k).stop()
        return {"ok": True, "stopped": stopped}


def actions():
    return {
        "set_volume": _act_set_volume,
        "step_volume": _act_step_volume,
        "set_mute": _act_set_mute,
        "set_default": _act_set_default,
        "set_profile": _act_set_profile,
        "set_route": _act_set_route,
        "vu_start": _act_vu_start,
        "vu_read": _act_vu_read,
        "vu_stop": _act_vu_stop,
    }


if __name__ == "__main__":
    print(json.dumps(state(), indent=2, default=str))
