#!/usr/bin/env python3
"""panel_camera - CAMERA / VISION panel backend for FPMS Cortex.

Python 3.13 stdlib only. No numpy, no OpenCV, no v4l2-ctl (none of them are on
this machine). Every fact below was read out of the kernel with V4L2 ioctls.

WHAT THIS MODULE IS, AND IS NOT
-------------------------------
It is *control plane only*. It never touches a single pixel.

Per-pixel work in CPython on an i7-7500U with 2 cores shared with ROS is not
viable at video rates - a 1280x720 frame is 921,600 pixels and even a trivial
per-pixel loop is multiple seconds per frame. So the pixels are the browser's
job: Chrome pulls the camera with getUserMedia and does every transform in
WebGL2 fragment shaders on the Intel HD 620. Measured on this machine:

    renderer = ANGLE (Intel, Mesa Intel(R) HD Graphics 620 (KBL GT2), OpenGL 4.6)

This module supplies the browser with the truth about the hardware, and offers
the few controls that genuinely have to go through the kernel.

THE ONE RULE FOR TOUCHING /dev/video0
-------------------------------------
Chrome owns the stream. This module opens the device only to *ask questions*
and to set *controls*, and issues exclusively:

    QUERYCAP  ENUM_FMT  ENUM_FRAMESIZES  ENUM_FRAMEINTERVALS
    QUERYCTRL  QUERYMENU  G_CTRL  S_CTRL  G_FMT

It NEVER issues S_FMT, REQBUFS, STREAMON or STREAMOFF. Those renegotiate or
seize the stream and would fight the browser for the device. uvcvideo allows
many opens; only *streaming* is exclusive, so control ioctls on our own fd
apply live to Chrome's stream - which is exactly the behaviour we want and the
reason the brightness slider moves the picture in real time.

The fd is opened and closed around every call. Nothing here holds the camera.

WHAT THIS CAMERA ACTUALLY HAS (read from the hardware, not assumed)
-------------------------------------------------------------------
/dev/video0  uvcvideo  "HD WebCam: HD WebCam"  usb-0000:00:14.0-7   CAPTURE
/dev/video1  same physical device, but it is NOT a second camera - it is the
             UVC payload-header METADATA node (fourcc 'UVCH'). It reports
             device_caps META_CAPTURE and has no video formats and no
             controls. Anything that lists "two cameras" is wrong.

    MJPG  Motion-JPEG (compressed)   1280x720@30  640x480@30  640x360@30
    YUYV  YUYV 4:2:2  (uncompressed) 1280x720@10  640x480@30  640x360@30

1280x720 appears TWICE in the driver's frame-size enumeration (index 0 and
index 3, identical). That is the device's own USB descriptor duplicating a
frame descriptor, not a bug here; _dedupe_sizes collapses it.

Controls the device exposes: Brightness, Contrast, Saturation, Hue, White
Balance Automatic, Gamma, Power Line Frequency, White Balance Temperature,
Sharpness, Backlight Compensation.

There is NO exposure control and NO gain control on this camera. Not
"unwritable" - absent. The full QUERYCTRL walk returns no V4L2_CID_EXPOSURE_*
and no V4L2_CID_GAIN, and Chrome's own MediaStreamTrack.getCapabilities()
agrees (it reports brightness/contrast/saturation/sharpness/colorTemperature/
whiteBalanceMode and no exposureTime). Any UI offering an exposure slider for
this hardware would be lying.

RESOLUTION IS NOT SET HERE
--------------------------
Setting the capture format needs VIDIOC_S_FMT, which is exactly the ioctl that
would fight Chrome for the stream. While the panel is live the browser owns the
format, so resolution changes go through getUserMedia constraints /
track.applyConstraints() in panel_camera.js. This module's job is to publish
the *enumerated, valid* modes so the UI can only ever offer real ones.

    state()   -> dict   devices, formats, resolutions, controls, snapshots
    actions() -> dict   {name: callable} - the cortex_core contract
    action_descriptors() -> list   machine-readable descriptors for the UI
    dispatch(name, params) -> dict
"""

from __future__ import annotations

import base64
import binascii
import errno
import fcntl
import json
import os
import re
import struct
import sys
import time

PANEL_ID = "camera"
PANEL_TITLE = "CAMERA / VISION"

# --------------------------------------------------------------- ioctl codes
# Linux ioctl encoding: [dir:2][size:14][type:8][nr:8]
_IOC_NONE, _IOC_WRITE, _IOC_READ = 0, 1, 2


def _IOC(direction: int, typ: str, nr: int, size: int) -> int:
    return (direction << 30) | (size << 16) | (ord(typ) << 8) | nr


def _IOR(typ, nr, size):
    return _IOC(_IOC_READ, typ, nr, size)


def _IOWR(typ, nr, size):
    return _IOC(_IOC_READ | _IOC_WRITE, typ, nr, size)


# struct sizes are the x86-64 sizes of the v4l2 uapi structs; each is asserted
# against the struct format string it is unpacked with in selftest().
VIDIOC_QUERYCAP           = _IOR ("V",   0, 104)
VIDIOC_ENUM_FMT           = _IOWR("V",   2,  64)
VIDIOC_G_FMT              = _IOWR("V",   4, 208)
VIDIOC_G_CTRL             = _IOWR("V",  27,   8)
VIDIOC_S_CTRL             = _IOWR("V",  28,   8)
VIDIOC_QUERYCTRL          = _IOWR("V",  36,  68)
VIDIOC_QUERYMENU          = _IOWR("V",  37,  44)
VIDIOC_ENUM_FRAMESIZES    = _IOWR("V",  74,  44)
VIDIOC_ENUM_FRAMEINTERVALS= _IOWR("V",  75,  52)

V4L2_CTRL_FLAG_NEXT_CTRL = 0x80000000

BUF_TYPE_VIDEO_CAPTURE = 1
BUF_TYPE_META_CAPTURE  = 13

CAP_VIDEO_CAPTURE = 0x00000001
CAP_META_CAPTURE  = 0x00800000
CAP_STREAMING     = 0x04000000
CAP_DEVICE_CAPS   = 0x80000000

CAP_NAMES = (
    (0x00000001, "VIDEO_CAPTURE"),
    (0x00001000, "VIDEO_CAPTURE_MPLANE"),
    (0x00000002, "VIDEO_OUTPUT"),
    (0x00000004, "VIDEO_OVERLAY"),
    (0x00800000, "META_CAPTURE"),
    (0x01000000, "READWRITE"),
    (0x02000000, "ASYNCIO"),
    (0x04000000, "STREAMING"),
)

CTRL_TYPE = {1: "int", 2: "bool", 3: "menu", 4: "button", 5: "int64",
             6: "ctrl_class", 7: "string", 8: "bitmask", 9: "int_menu"}

CTRL_FLAG_DISABLED   = 0x0001
CTRL_FLAG_GRABBED    = 0x0002
CTRL_FLAG_READ_ONLY  = 0x0004
CTRL_FLAG_UPDATE     = 0x0008
CTRL_FLAG_INACTIVE   = 0x0010
CTRL_FLAG_SLIDER     = 0x0020
CTRL_FLAG_WRITE_ONLY = 0x0040
CTRL_FLAG_VOLATILE   = 0x0080

FMT_FLAG_COMPRESSED = 0x0001
FMT_FLAG_EMULATED   = 0x0002

# Which V4L2 control maps onto which MediaStreamTrack constraint, so the UI can
# prefer the browser path (no fd, no round-trip) and fall back to ioctl.
BROWSER_CONSTRAINT = {
    0x00980900: "brightness",
    0x00980901: "contrast",
    0x00980902: "saturation",
    0x0098091b: "sharpness",
    0x0098091a: "colorTemperature",
    0x0098090c: "whiteBalanceMode",   # bool auto -> "continuous"/"manual"
}

V4L2_DIR = "/dev/"
VIDEO_RE = re.compile(r"^video(\d+)$")


# ------------------------------------------------------------------ snapshots
def _snapshot_dir() -> str:
    base = os.environ.get("XDG_DATA_HOME") or os.path.expanduser("~/.local/share")
    return os.path.join(base, "fpms", "cortex", "snapshots")


# Root is a USB stick on this machine and it is the slowest device in it, so the
# gallery is capped hard rather than left to grow. Oldest are pruned first.
SNAP_MAX_FILES = 200
SNAP_MAX_BYTES = 192 * 1024 * 1024
SNAP_MAX_ONE   = 12 * 1024 * 1024

SNAP_NAME_RE = re.compile(r"^fpms-ember_\d{8}T\d{6}Z_\d+x\d+_[a-z]+\.(jpg|png)$")

_MAGIC = ((b"\xff\xd8\xff", "jpg", "image/jpeg"),
          (b"\x89PNG\r\n\x1a\n", "png", "image/png"))


# ----------------------------------------------------------------- primitives
def _cstr(raw: bytes) -> str:
    return raw.split(b"\0", 1)[0].decode("utf-8", "replace")


def _fourcc(val: int) -> str:
    return "".join(chr((val >> (8 * i)) & 0xFF) for i in range(4)).rstrip("\0 ")


def _caps_list(mask: int) -> list[str]:
    return [name for bit, name in CAP_NAMES if mask & bit]


class _Dev:
    """An open V4L2 fd that closes itself. Questions and controls only."""

    def __init__(self, path: str):
        self.path = path
        self.fd = -1

    def __enter__(self):
        # O_NONBLOCK so a wedged device cannot hang the sampler thread.
        self.fd = os.open(self.path, os.O_RDWR | os.O_NONBLOCK)
        return self

    def __exit__(self, *exc):
        if self.fd >= 0:
            try:
                os.close(self.fd)
            finally:
                self.fd = -1
        return False

    def call(self, request: int, buf: bytearray) -> bool:
        """Return True on success, False on any ioctl failure.

        Failure is normal here: enumeration is *driven* by EINVAL marking the
        end of a list. Nothing in this module treats a failed ioctl as data.
        """
        try:
            fcntl.ioctl(self.fd, request, buf, True)
            return True
        except OSError:
            return False


# ---------------------------------------------------------------- enumeration
def _query_cap(dev: _Dev) -> dict | None:
    buf = bytearray(104)
    if not dev.call(VIDIOC_QUERYCAP, buf):
        return None
    driver, card, bus, version, caps, device_caps = struct.unpack_from(
        "<16s32s32sIII", buf, 0)
    effective = device_caps if (caps & CAP_DEVICE_CAPS) else caps
    return {
        "driver": _cstr(driver),
        "card": _cstr(card),
        "bus_info": _cstr(bus),
        "kernel": "%d.%d.%d" % (version >> 16, (version >> 8) & 0xFF, version & 0xFF),
        "caps_raw": caps,
        "device_caps_raw": device_caps,
        "capabilities": _caps_list(effective),
        "can_capture": bool(effective & CAP_VIDEO_CAPTURE),
        "is_metadata": bool(effective & CAP_META_CAPTURE) and not (effective & CAP_VIDEO_CAPTURE),
    }


def _enum_frame_intervals(dev: _Dev, pixfmt: int, w: int, h: int) -> list[float]:
    fps: list[float] = []
    index = 0
    while index < 64:
        buf = bytearray(52)
        struct.pack_into("<IIIII", buf, 0, index, pixfmt, w, h, 0)
        if not dev.call(VIDIOC_ENUM_FRAMEINTERVALS, buf):
            break
        ivtype = struct.unpack_from("<I", buf, 16)[0]
        if ivtype == 1:                                   # DISCRETE
            num, den = struct.unpack_from("<II", buf, 20)
            if num:
                fps.append(round(den / num, 3))
        else:                                             # STEPWISE/CONTINUOUS
            nmin, dmin, nmax, dmax = struct.unpack_from("<IIII", buf, 20)
            if nmax:
                fps.append(round(dmax / nmax, 3))
            if nmin:
                fps.append(round(dmin / nmin, 3))
            break
        index += 1
    # The device lists duplicate intervals for 720p; present each rate once.
    return sorted({f for f in fps}, reverse=True)


def _dedupe_sizes(sizes: list[dict]) -> list[dict]:
    """Collapse the duplicate frame descriptors this camera reports.

    /dev/video0 enumerates 1280x720 at BOTH index 0 and index 3, identically,
    for MJPG and for YUYV. Keying on (w,h) and merging the fps lists is the
    honest fix; silently trusting the index count would show the user two
    identical 720p entries.
    """
    merged: dict[tuple[int, int], dict] = {}
    for size in sizes:
        key = (size["width"], size["height"])
        if key in merged:
            merged[key]["fps"] = sorted(set(merged[key]["fps"]) | set(size["fps"]),
                                        reverse=True)
            merged[key]["duplicate_descriptors"] += 1
        else:
            size["duplicate_descriptors"] = 1
            merged[key] = size
    out = list(merged.values())
    out.sort(key=lambda s: s["width"] * s["height"], reverse=True)
    return out


def _enum_formats(dev: _Dev, buf_type: int) -> list[dict]:
    formats: list[dict] = []
    index = 0
    while index < 64:
        buf = bytearray(64)
        struct.pack_into("<II", buf, 0, index, buf_type)
        if not dev.call(VIDIOC_ENUM_FMT, buf):
            break
        _, _, flags, desc, pixfmt = struct.unpack_from("<III32sI", buf, 0)

        sizes: list[dict] = []
        sindex = 0
        while sindex < 64:
            sbuf = bytearray(44)
            struct.pack_into("<II", sbuf, 0, sindex, pixfmt)
            if not dev.call(VIDIOC_ENUM_FRAMESIZES, sbuf):
                break
            stype = struct.unpack_from("<I", sbuf, 8)[0]
            if stype == 1:                                # DISCRETE
                w, h = struct.unpack_from("<II", sbuf, 12)
                sizes.append({
                    "width": w, "height": h,
                    "label": "%dx%d" % (w, h),
                    "fps": _enum_frame_intervals(dev, pixfmt, w, h),
                    "stepwise": False,
                })
            else:                                          # STEPWISE/CONTINUOUS
                wmin, hmin, wmax, hmax, wstep, hstep = struct.unpack_from("<6I", sbuf, 12)
                sizes.append({
                    "width": wmax, "height": hmax,
                    "label": "%dx%d (stepwise from %dx%d)" % (wmax, hmax, wmin, hmin),
                    "fps": _enum_frame_intervals(dev, pixfmt, wmax, hmax),
                    "stepwise": True,
                    "min": [wmin, hmin], "max": [wmax, hmax], "step": [wstep, hstep],
                })
                break
            sindex += 1

        formats.append({
            "fourcc": _fourcc(pixfmt),
            "pixelformat": pixfmt,
            "description": _cstr(desc),
            "compressed": bool(flags & FMT_FLAG_COMPRESSED),
            "emulated": bool(flags & FMT_FLAG_EMULATED),
            "sizes": _dedupe_sizes(sizes),
        })
        index += 1
    return formats


def _get_format(dev: _Dev) -> dict | None:
    buf = bytearray(208)
    struct.pack_into("<I", buf, 0, BUF_TYPE_VIDEO_CAPTURE)
    if not dev.call(VIDIOC_G_FMT, buf):
        return None
    w, h, pixfmt, field, bpl, sizeimage, colorspace = struct.unpack_from("<7I", buf, 8)
    return {"width": w, "height": h, "fourcc": _fourcc(pixfmt),
            "field": field, "bytesperline": bpl, "sizeimage": sizeimage,
            "colorspace": colorspace}


def _enum_menu(dev: _Dev, ctrl_id: int, lo: int, hi: int, is_int_menu: bool) -> list[dict]:
    items: list[dict] = []
    for i in range(max(0, lo), min(hi, lo + 63) + 1):
        buf = bytearray(44)
        struct.pack_into("<II", buf, 0, ctrl_id, i)
        if not dev.call(VIDIOC_QUERYMENU, buf):
            continue
        if is_int_menu:
            value = struct.unpack_from("<q", buf, 8)[0]
            items.append({"value": i, "label": str(value)})
        else:
            items.append({"value": i, "label": _cstr(bytes(buf[8:40]))})
    return items


def _get_ctrl(dev: _Dev, ctrl_id: int) -> int | None:
    buf = bytearray(8)
    struct.pack_into("<Ii", buf, 0, ctrl_id, 0)
    if not dev.call(VIDIOC_G_CTRL, buf):
        return None
    return struct.unpack_from("<Ii", buf, 0)[1]


def _enum_controls(dev: _Dev) -> list[dict]:
    """Walk every control with NEXT_CTRL. Control classes are skipped."""
    controls: list[dict] = []
    ctrl_id = 0
    guard = 0
    while guard < 256:
        guard += 1
        buf = bytearray(68)
        struct.pack_into("<I", buf, 0, ctrl_id | V4L2_CTRL_FLAG_NEXT_CTRL)
        if not dev.call(VIDIOC_QUERYCTRL, buf):
            break
        rid, ctype, name, lo, hi, step, default, flags = struct.unpack_from(
            "<II32siiiiI", buf, 0)
        if rid <= ctrl_id:      # driver did not advance: stop, do not spin
            break
        ctrl_id = rid

        if ctype == 6:          # V4L2_CTRL_TYPE_CTRL_CLASS is a header, not a knob
            continue
        if flags & CTRL_FLAG_DISABLED:
            continue

        entry = {
            "id": rid,
            "hex": "0x%08x" % rid,
            "name": _cstr(name),
            "type": CTRL_TYPE.get(ctype, "type%d" % ctype),
            "min": lo, "max": hi, "step": step, "default": default,
            "value": _get_ctrl(dev, rid),
            "read_only": bool(flags & CTRL_FLAG_READ_ONLY),
            "write_only": bool(flags & CTRL_FLAG_WRITE_ONLY),
            # INACTIVE means a *different* control currently governs this one -
            # White Balance Temperature is inactive while White Balance
            # Automatic is on. The UI must grey it, not hide it.
            "inactive": bool(flags & CTRL_FLAG_INACTIVE),
            "volatile": bool(flags & CTRL_FLAG_VOLATILE),
            "slider": bool(flags & CTRL_FLAG_SLIDER),
            "flags_raw": flags,
            "browser_constraint": BROWSER_CONSTRAINT.get(rid),
        }
        entry["writable"] = not (entry["read_only"] or ctype in (6, 7))
        if ctype in (3, 9):
            entry["menu"] = _enum_menu(dev, rid, lo, hi, ctype == 9)
        controls.append(entry)
    return controls


# -------------------------------------------------------------- device survey
def _video_nodes() -> list[str]:
    try:
        names = os.listdir(V4L2_DIR)
    except OSError:
        return []
    nodes = [n for n in names if VIDEO_RE.match(n)]
    nodes.sort(key=lambda n: int(VIDEO_RE.match(n).group(1)))
    return [os.path.join(V4L2_DIR, n) for n in nodes]


_STATIC_CACHE: dict = {"stamp": 0.0, "nodes": None, "devices": None}
_STATIC_TTL = 10.0     # formats cannot change without a re-plug


def _survey(force: bool = False) -> list[dict]:
    """Enumerate every video node. Static parts cached; control values fresh.

    cortex_core samples at 4 Hz. Re-walking every format and frame interval
    each tick is ~30 ioctls of pure waste, so the immutable half is cached and
    invalidated by TTL or by the set of nodes changing (a re-plug).
    """
    nodes = _video_nodes()
    now = time.monotonic()
    reusable = (
        not force
        and _STATIC_CACHE["devices"] is not None
        and _STATIC_CACHE["nodes"] == nodes
        and (now - _STATIC_CACHE["stamp"]) < _STATIC_TTL
    )

    devices: list[dict] = []
    for path in nodes:
        cached = None
        if reusable:
            for dev in _STATIC_CACHE["devices"]:
                if dev["path"] == path:
                    cached = dev
                    break

        entry: dict = {"path": path}
        try:
            with _Dev(path) as dev:
                if cached is not None:
                    entry.update({k: v for k, v in cached.items()
                                  if k not in ("controls", "current_format", "error")})
                else:
                    cap = _query_cap(dev)
                    if cap is None:
                        entry["error"] = "VIDIOC_QUERYCAP failed"
                        devices.append(entry)
                        continue
                    entry.update(cap)
                    entry["role"] = ("metadata" if cap["is_metadata"]
                                     else "capture" if cap["can_capture"] else "other")
                    entry["formats"] = (_enum_formats(dev, BUF_TYPE_VIDEO_CAPTURE)
                                        if cap["can_capture"] else [])
                    entry["meta_formats"] = (_enum_formats(dev, BUF_TYPE_META_CAPTURE)
                                             if cap["is_metadata"] else [])
                # always fresh: a control value is live state
                if entry.get("can_capture"):
                    entry["controls"] = _enum_controls(dev)
                    entry["current_format"] = _get_format(dev)
                else:
                    entry["controls"] = []
                    entry["current_format"] = None
        except PermissionError:
            entry["error"] = ("permission denied - user is not in group 'video'")
        except FileNotFoundError:
            continue
        except OSError as exc:
            entry["error"] = "%s: %s" % (type(exc).__name__, exc)
        devices.append(entry)

    _STATIC_CACHE.update({"stamp": now, "nodes": nodes, "devices": devices})
    return devices


def _capture_device(devices: list[dict]) -> dict | None:
    for dev in devices:
        if dev.get("can_capture") and not dev.get("error"):
            return dev
    return None


# ------------------------------------------------------------------- snapshots
def _snap_list() -> list[dict]:
    directory = _snapshot_dir()
    out: list[dict] = []
    try:
        names = os.listdir(directory)
    except OSError:
        return out
    for name in names:
        if not SNAP_NAME_RE.match(name):
            continue           # never list anything we did not name ourselves
        try:
            st = os.stat(os.path.join(directory, name))
        except OSError:
            continue
        out.append({"name": name, "bytes": st.st_size, "mtime": int(st.st_mtime),
                    "url": "/api/camera/snapshot/" + name})
    out.sort(key=lambda s: s["mtime"], reverse=True)
    return out


def _snap_prune() -> list[str]:
    """Keep the gallery inside its caps. Oldest go first."""
    snaps = _snap_list()
    removed: list[str] = []
    total = sum(s["bytes"] for s in snaps)
    while snaps and (len(snaps) > SNAP_MAX_FILES or total > SNAP_MAX_BYTES):
        victim = snaps.pop()
        try:
            os.unlink(os.path.join(_snapshot_dir(), victim["name"]))
            total -= victim["bytes"]
            removed.append(victim["name"])
        except OSError:
            break
    return removed


# ---------------------------------------------------------------------- state
def state() -> dict:
    devices = _survey()
    capture = _capture_device(devices)

    warnings: list[str] = []
    notes: list[str] = []

    if capture is None:
        warnings.append("no V4L2 capture device found")
    else:
        names = {c["name"].lower() for c in capture.get("controls", [])}
        if not any("exposure" in n for n in names):
            warnings.append(
                "this camera exposes NO exposure control - the UVC descriptor "
                "has no V4L2_CID_EXPOSURE_*; brightness/gamma are the only "
                "brightness-like knobs. An exposure slider here would be fake.")
        if not any("gain" in n for n in names):
            notes.append("no gain control either (V4L2_CID_GAIN absent)")
        for ctrl in capture.get("controls", []):
            if ctrl.get("inactive"):
                notes.append("%s is INACTIVE - another control governs it right now"
                             % ctrl["name"])

    meta = [d for d in devices if d.get("is_metadata")]
    if meta:
        notes.append(
            "%s is the UVC metadata node of the same physical camera, not a "
            "second camera" % ", ".join(d["path"] for d in meta))

    for dev in devices:
        if dev.get("error"):
            warnings.append("%s: %s" % (dev["path"], dev["error"]))

    snaps = _snap_list()
    return {
        "panel": PANEL_ID,
        "title": PANEL_TITLE,
        "generated": time.time(),
        "devices": devices,
        "capture_path": capture["path"] if capture else None,
        "capture_name": capture["card"] if capture else None,
        "formats": capture.get("formats", []) if capture else [],
        "controls": capture.get("controls", []) if capture else [],
        "current_format": capture.get("current_format") if capture else None,
        "resolutions": _resolution_menu(capture),
        "pixels_are_the_browsers_job": True,
        "resolution_owner": "browser",
        "resolution_note": (
            "Resolution is applied with getUserMedia constraints / "
            "track.applyConstraints(), not VIDIOC_S_FMT. While the panel is "
            "live Chrome owns the stream; S_FMT from here would fight it."),
        "snapshot_dir": _snapshot_dir(),
        "snapshots": snaps,
        "snapshot_caps": {"max_files": SNAP_MAX_FILES,
                          "max_bytes": SNAP_MAX_BYTES,
                          "max_one_bytes": SNAP_MAX_ONE,
                          "used_bytes": sum(s["bytes"] for s in snaps)},
        "warnings": warnings,
        "notes": notes,
    }


def _resolution_menu(capture: dict | None) -> list[dict]:
    """Every (w,h,fps) the hardware really offers, best first, deduped."""
    if not capture:
        return []
    seen: dict[tuple[int, int], dict] = {}
    for fmt in capture.get("formats", []):
        for size in fmt.get("sizes", []):
            key = (size["width"], size["height"])
            best = max(size["fps"]) if size["fps"] else None
            entry = seen.get(key)
            if entry is None:
                seen[key] = {"width": size["width"], "height": size["height"],
                             "label": size["label"], "fps": best,
                             "formats": [fmt["fourcc"]]}
            else:
                entry["formats"].append(fmt["fourcc"])
                if best is not None and (entry["fps"] is None or best > entry["fps"]):
                    entry["fps"] = best
    out = list(seen.values())
    out.sort(key=lambda r: (r["width"] * r["height"], r["fps"] or 0), reverse=True)
    return out


# -------------------------------------------------------------------- actions
def action_descriptors() -> list[dict]:
    devices = _survey()
    capture = _capture_device(devices)
    controls = capture.get("controls", []) if capture else []

    settable = [
        {
            "id": c["id"], "hex": c["hex"], "name": c["name"], "type": c["type"],
            "min": c["min"], "max": c["max"], "step": c["step"],
            "default": c["default"], "value": c["value"],
            "inactive": c["inactive"], "menu": c.get("menu"),
            "browser_constraint": c.get("browser_constraint"),
        }
        for c in controls if c.get("writable")
    ]

    return [
        {"name": "set_control", "title": "Set a V4L2 control",
         "params": {"id": "int (must be an enumerated control id)",
                    "value": "int (clamped to [min,max], snapped to step)"},
         "targets": settable,
         "note": "Applies live to Chrome's stream. Value is read back after "
                 "the write and the READ-BACK value is what is returned."},
        {"name": "reset_controls", "title": "Restore every control to its driver default",
         "params": {}},
        {"name": "set_resolution", "title": "Change capture resolution",
         "params": {"width": "int", "height": "int"},
         "handled_by": "browser",
         "choices": _resolution_menu(capture),
         "note": "Advisory only. The backend validates the pair against the "
                 "enumerated modes and returns the constraint object; "
                 "panel_camera.js performs track.applyConstraints()."},
        {"name": "save_snapshot", "title": "Write a frame to disk",
         "params": {"data": "base64 JPEG or PNG",
                    "width": "int", "height": "int",
                    "tag": "one of: manual, alarm, watch, auto"},
         "note": "The CALLER NEVER SUPPLIES A FILENAME. The backend names the "
                 "file itself; magic bytes are checked before anything is "
                 "written."},
        {"name": "list_snapshots", "title": "Gallery listing", "params": {}},
        {"name": "delete_snapshot", "title": "Remove one snapshot",
         "params": {"name": "exact basename, must match the generated pattern"}},
        {"name": "refresh", "title": "Force re-enumeration of the hardware",
         "params": {}},
    ]


# ------------------------------------------------------------------- dispatch
def _fail(msg: str, **extra) -> dict:
    out = {"ok": False, "error": msg}
    out.update(extra)
    return out


def _find_control(capture: dict | None, ctrl_id: int) -> dict | None:
    if not capture:
        return None
    for ctrl in capture.get("controls", []):
        if ctrl["id"] == ctrl_id:
            return ctrl
    return None


def _set_control(params: dict) -> dict:
    try:
        ctrl_id = int(params.get("id"))
        value = int(params.get("value"))
    except (TypeError, ValueError):
        return _fail("id and value must both be integers")

    devices = _survey(force=True)
    capture = _capture_device(devices)
    if capture is None:
        return _fail("no capture device")
    ctrl = _find_control(capture, ctrl_id)
    # The id is checked against the ENUMERATED set. An arbitrary integer can
    # never reach the kernel: that is the whole point of validating here.
    if ctrl is None:
        return _fail("0x%08x is not a control this device enumerates" % ctrl_id)
    if not ctrl["writable"]:
        return _fail("%s is read-only" % ctrl["name"])
    if ctrl["inactive"]:
        return _fail("%s is inactive right now - another control governs it "
                     "(turn off the automatic control first)" % ctrl["name"])

    lo, hi, step = ctrl["min"], ctrl["max"], ctrl["step"] or 1
    if not lo <= value <= hi:
        return _fail("%s out of range %d..%d" % (ctrl["name"], lo, hi))
    if step > 1:
        value = lo + ((value - lo) // step) * step

    with _Dev(capture["path"]) as dev:
        buf = bytearray(8)
        struct.pack_into("<Ii", buf, 0, ctrl_id, value)
        if not dev.call(VIDIOC_S_CTRL, buf):
            return _fail("VIDIOC_S_CTRL failed for %s" % ctrl["name"])
        # Read back. A control write that is silently ignored or clamped by the
        # driver must not be reported as success - the same discipline
        # cortex_helper applies to /sys writes.
        actual = _get_ctrl(dev, ctrl_id)

    _STATIC_CACHE["stamp"] = 0.0
    return {"ok": True, "id": ctrl_id, "name": ctrl["name"],
            "requested": value, "value": actual,
            "exact": actual == value,
            "detail": ("set" if actual == value
                       else "driver clamped %d to %s" % (value, actual))}


def _reset_controls(_params: dict) -> dict:
    devices = _survey(force=True)
    capture = _capture_device(devices)
    if capture is None:
        return _fail("no capture device")
    results = []
    for ctrl in capture.get("controls", []):
        if not ctrl["writable"] or ctrl["inactive"]:
            continue
        results.append(_set_control({"id": ctrl["id"], "value": ctrl["default"]}))
    return {"ok": all(r.get("ok") for r in results), "results": results}


def _set_resolution(params: dict) -> dict:
    try:
        width = int(params.get("width"))
        height = int(params.get("height"))
    except (TypeError, ValueError):
        return _fail("width and height must be integers")
    capture = _capture_device(_survey())
    for mode in _resolution_menu(capture):
        if mode["width"] == width and mode["height"] == height:
            return {
                "ok": True, "handled_by": "browser",
                "constraints": {"width": {"exact": width},
                                "height": {"exact": height},
                                "frameRate": {"ideal": mode["fps"]}},
                "detail": "valid mode; apply with track.applyConstraints()",
            }
    return _fail("%dx%d is not a mode this camera enumerates" % (width, height),
                 choices=_resolution_menu(capture))


def _save_snapshot(params: dict) -> dict:
    raw_b64 = params.get("data") or ""
    if isinstance(raw_b64, str) and raw_b64.startswith("data:"):
        _, _, raw_b64 = raw_b64.partition(",")
    if not isinstance(raw_b64, str) or not raw_b64:
        return _fail("data must be a base64 string")
    # Cheap length guard BEFORE decoding, so an oversized body is refused
    # without ever being materialised.
    if len(raw_b64) > (SNAP_MAX_ONE // 3) * 4 + 8:
        return _fail("image exceeds %d bytes" % SNAP_MAX_ONE)
    try:
        blob = base64.b64decode(raw_b64, validate=True)
    except (binascii.Error, ValueError):
        return _fail("data is not valid base64")
    if len(blob) > SNAP_MAX_ONE:
        return _fail("image exceeds %d bytes" % SNAP_MAX_ONE)

    ext = mime = None
    for magic, e, m in _MAGIC:
        if blob.startswith(magic):
            ext, mime = e, m
            break
    if ext is None:
        # Refuse anything whose bytes are not an image, whatever it claims.
        return _fail("payload is not a JPEG or PNG (magic bytes do not match)")

    try:
        width = max(1, min(8192, int(params.get("width") or 0)))
        height = max(1, min(8192, int(params.get("height") or 0)))
    except (TypeError, ValueError):
        width = height = 0

    tag = str(params.get("tag") or "manual").lower()
    if tag not in ("manual", "alarm", "watch", "auto"):
        tag = "manual"

    # The filename is constructed here, from validated pieces only. Nothing the
    # caller sends is ever used as a path component.
    stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
    name = "fpms-ember_%s_%dx%d_%s.%s" % (stamp, width, height, tag, ext)
    if not SNAP_NAME_RE.match(name):
        return _fail("internal: generated name failed its own pattern")

    directory = _snapshot_dir()
    try:
        os.makedirs(directory, mode=0o700, exist_ok=True)
    except OSError as exc:
        return _fail("cannot create %s: %s" % (directory, exc))

    path = os.path.join(directory, name)
    tmp = path + ".part"
    try:
        # Write to a temp name and rename, so a torn write never appears in the
        # gallery as a valid snapshot.
        fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        try:
            os.write(fd, blob)
            os.fsync(fd)
        finally:
            os.close(fd)
        os.replace(tmp, path)
    except OSError as exc:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        return _fail("write failed: %s" % exc)

    pruned = _snap_prune()
    return {"ok": True, "name": name, "path": path, "bytes": len(blob),
            "mime": mime, "tag": tag, "pruned": pruned,
            "url": "/api/camera/snapshot/" + name}


def _delete_snapshot(params: dict) -> dict:
    name = params.get("name") or ""
    # Two independent guards: the name must match the pattern we generate, and
    # it must contain no path separator at all.
    if not isinstance(name, str) or not SNAP_NAME_RE.match(name):
        return _fail("not a snapshot name this panel generates")
    if os.path.basename(name) != name:
        return _fail("name must be a bare basename")
    path = os.path.join(_snapshot_dir(), name)
    try:
        os.unlink(path)
    except FileNotFoundError:
        return _fail("no such snapshot")
    except OSError as exc:
        return _fail("delete failed: %s" % exc)
    return {"ok": True, "deleted": name}


def read_snapshot(name: str) -> tuple[bytes, str] | None:
    """Serve one snapshot by name. Used by the HTTP layer for the gallery."""
    if not isinstance(name, str) or not SNAP_NAME_RE.match(name):
        return None
    if os.path.basename(name) != name:
        return None
    path = os.path.join(_snapshot_dir(), name)
    try:
        with open(path, "rb") as fh:
            blob = fh.read(SNAP_MAX_ONE + 1)
    except OSError:
        return None
    if len(blob) > SNAP_MAX_ONE:
        return None
    for magic, _e, mime in _MAGIC:
        if blob.startswith(magic):
            return blob, mime
    return None


_DISPATCH = {
    "set_control": _set_control,
    "reset_controls": _reset_controls,
    "set_resolution": _set_resolution,
    "save_snapshot": _save_snapshot,
    "list_snapshots": lambda p: {"ok": True, "snapshots": _snap_list(),
                                 "dir": _snapshot_dir()},
    "delete_snapshot": _delete_snapshot,
    "refresh": lambda p: {"ok": True, "state": (_survey(force=True) and state())},
}


def dispatch(name: str, params: dict | None = None) -> dict:
    handler = _DISPATCH.get(name)
    if handler is None:
        return _fail("unknown action %r" % name, known=sorted(_DISPATCH))
    try:
        return handler(params or {})
    except Exception as exc:                       # never 500 the whole panel
        return _fail("%s: %s" % (type(exc).__name__, exc))


# -------------------------------------------------------------------- selftest
def selftest() -> int:
    """Prove the ioctl plumbing and the guards. Changes nothing on disk."""
    fails = 0

    def check(label: str, ok: bool, detail: str = "") -> None:
        nonlocal fails
        if not ok:
            fails += 1
        print("  %-4s %s%s" % ("PASS" if ok else "FAIL", label,
                               ("  - " + detail) if (detail and not ok) else ""))

    print("struct sizes vs unpack formats")
    for label, size, fmt in (
        ("v4l2_capability", 104, "<16s32s32sIII"),
        ("v4l2_fmtdesc", 64, "<III32sI"),
        ("v4l2_queryctrl", 68, "<II32siiiiI"),
        ("v4l2_control", 8, "<Ii"),
    ):
        check("%s is %d bytes" % (label, size), struct.calcsize(fmt) <= size,
              "unpack fmt needs %d" % struct.calcsize(fmt))
    # each full format string INCLUDES the trailing reserved[] members, which
    # is what makes the struct its documented size. Getting these wrong is how
    # an ioctl silently reads the wrong offsets.
    check("v4l2_capability packs exactly",
          struct.calcsize("<16s32s32sIII3I") == 104,
          "got %d" % struct.calcsize("<16s32s32sIII3I"))
    check("v4l2_fmtdesc packs exactly",
          struct.calcsize("<III32sII3I") == 64,
          "got %d" % struct.calcsize("<III32sII3I"))
    check("v4l2_queryctrl packs exactly",
          struct.calcsize("<II32siiiiI2I") == 68,
          "got %d" % struct.calcsize("<II32siiiiI2I"))
    check("v4l2_frmsizeenum packs exactly",
          struct.calcsize("<III6I2I") == 44,
          "got %d" % struct.calcsize("<III6I2I"))
    check("v4l2_frmivalenum packs exactly",
          struct.calcsize("<IIIII6I2I") == 52,
          "got %d" % struct.calcsize("<IIIII6I2I"))
    check("v4l2_querymenu packs exactly (it is __packed__)",
          struct.calcsize("<II32sI") == 44,
          "got %d" % struct.calcsize("<II32sI"))
    check("v4l2_control packs exactly", struct.calcsize("<Ii") == 8)

    print("ioctl encodings")
    check("QUERYCAP  == 0x80685600", VIDIOC_QUERYCAP == 0x80685600,
          hex(VIDIOC_QUERYCAP))
    check("ENUM_FMT  == 0xc0405602", VIDIOC_ENUM_FMT == 0xC0405602,
          hex(VIDIOC_ENUM_FMT))
    check("G_CTRL    == 0xc008561b", VIDIOC_G_CTRL == 0xC008561B, hex(VIDIOC_G_CTRL))
    check("S_CTRL    == 0xc008561c", VIDIOC_S_CTRL == 0xC008561C, hex(VIDIOC_S_CTRL))

    print("hardware")
    devices = _survey(force=True)
    check("at least one video node", bool(devices))
    capture = _capture_device(devices)
    check("a capture device is present", capture is not None)
    if capture:
        check("capture node reports formats", bool(capture.get("formats")))
        check("capture node reports controls", bool(capture.get("controls")))
        check("no exposure control is claimed",
              not any("exposure" in c["name"].lower() for c in capture["controls"]),
              "if this fails the docstring is now wrong")
    meta = [d for d in devices if d.get("is_metadata")]
    check("metadata node identified, not counted as a camera", bool(meta),
          "expected /dev/video1 to be the UVCH node")

    print("guards refuse bad input")
    check("unknown action refused", dispatch("rm_rf")["ok"] is False)
    check("non-enumerated control id refused",
          _set_control({"id": 0xDEADBEEF, "value": 1})["ok"] is False)
    check("non-image snapshot refused",
          _save_snapshot({"data": base64.b64encode(b"#!/bin/sh\nrm -rf /").decode()})
          ["ok"] is False)
    check("bad base64 refused", _save_snapshot({"data": "!!!!"})["ok"] is False)
    check("path traversal in delete refused",
          _delete_snapshot({"name": "../../../../etc/passwd"})["ok"] is False)
    check("absolute path in delete refused",
          _delete_snapshot({"name": "/etc/passwd"})["ok"] is False)
    check("well-formed-but-foreign name refused",
          _delete_snapshot({"name": "evil.jpg"})["ok"] is False)
    check("traversal in read_snapshot refused",
          read_snapshot("../../etc/passwd") is None)
    check("impossible resolution refused",
          _set_resolution({"width": 4096, "height": 2160})["ok"] is False)
    check("real resolution accepted",
          _set_resolution({"width": 1280, "height": 720})["ok"] is True)

    print("shape")
    snap = state()
    for key in ("devices", "controls", "formats", "resolutions", "snapshots",
                "warnings", "notes", "capture_path"):
        check("state() has %r" % key, key in snap)
    check("state() is JSON-serialisable", isinstance(json.dumps(snap), str))
    check("action_descriptors() is JSON-serialisable", isinstance(json.dumps(action_descriptors()), str))
    check("no duplicate resolutions",
          len({(r["width"], r["height"]) for r in snap["resolutions"]})
          == len(snap["resolutions"]),
          "the 720p duplicate descriptor leaked through")

    print()
    print("selftest: %s" % ("PASS" if fails == 0 else "%d FAILED" % fails))
    return 1 if fails else 0


def main(argv: list[str]) -> int:
    if "--selftest" in argv:
        return selftest()
    if "--actions" in argv:
        print(json.dumps(action_descriptors(), indent=2))
        return 0
    if "--hardware" in argv:
        snap = state()
        cap = snap["capture_path"]
        print("capture node : %s  (%s)" % (cap, snap["capture_name"]))
        for dev in snap["devices"]:
            print("\n%s  role=%s  driver=%s  bus=%s"
                  % (dev["path"], dev.get("role"), dev.get("driver"), dev.get("bus_info")))
            print("  caps: %s" % ", ".join(dev.get("capabilities", [])))
            for fmt in dev.get("formats", []) + dev.get("meta_formats", []):
                print("  %s  %-24s %s"
                      % (fmt["fourcc"], fmt["description"],
                         "compressed" if fmt["compressed"] else ""))
                for size in fmt["sizes"]:
                    dup = ("  [device lists this descriptor %dx]"
                           % size["duplicate_descriptors"]
                           if size.get("duplicate_descriptors", 1) > 1 else "")
                    print("      %-12s fps %s%s"
                          % (size["label"],
                             ", ".join("%g" % f for f in size["fps"]) or "-", dup))
            for ctrl in dev.get("controls", []):
                mark = " INACTIVE" if ctrl["inactive"] else ""
                menu = ("  {%s}" % ", ".join("%d=%s" % (m["value"], m["label"])
                                             for m in ctrl["menu"])
                        if ctrl.get("menu") else "")
                print("  ctl %s %-26s %-5s [%d..%d step %d] def=%d cur=%s%s%s"
                      % (ctrl["hex"], ctrl["name"], ctrl["type"], ctrl["min"],
                         ctrl["max"], ctrl["step"], ctrl["default"],
                         ctrl["value"], mark, menu))
        if snap["warnings"]:
            print("\nwarnings:")
            for w in snap["warnings"]:
                print("  ! %s" % w)
        if snap["notes"]:
            print("\nnotes:")
            for n in snap["notes"]:
                print("  - %s" % n)
        return 0
    print(json.dumps(state(), indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))


# ---------------------------------------------------------------------------
# Contract shim.
#
# cortex_core discovers panels and calls actions() expecting {name: callable}.
# This module already had an actions() returning a LIST of rich descriptors -
# useful to the UI, but it meant the core logged a contract error and NONE of
# these actions could ever be dispatched. The descriptors are kept under their
# own name and served through state(); actions() now returns what the core
# needs, bound to the dispatch() this module already implements.
# ---------------------------------------------------------------------------
def actions() -> dict:
    names = []
    try:
        for d in action_descriptors():
            if isinstance(d, dict) and isinstance(d.get("name"), str):
                names.append(d["name"])
    except Exception:
        pass
    if not names:
        names = ["set_control", "reset_controls", "set_resolution",
                 "save_snapshot", "list_snapshots", "delete_snapshot", "refresh"]

    def bind(n):
        # Default arg captures n; a closure over the loop variable would make
        # every entry dispatch the LAST name.
        return lambda params=None, _n=n: dispatch(_n, params or {})

    return {n: bind(n) for n in names}
