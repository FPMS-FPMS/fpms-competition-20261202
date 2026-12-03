"""FPMS Cortex - ORANGE PI USB BRIDGE (backend).

Talk to, and flash, an Orange Pi (RK3588) over USB from the ground station.

Panel contract:
    state()   -> dict                          snapshot, cheap, safe to poll
    actions() -> {name: callable(params)->dict}

Python 3.13, standard library only. No third-party imports, pyserial included.

===========================================================================
VERIFIED FACTS THIS MODULE ENCODES - do not "correct" these from memory
===========================================================================

1. RK3588 maskrom is USB 2207:350b.  It is NOT 350a.
   350a is RK3566/RK3568.  Source: the udev rules shipped *inside* Debian's
   own rkdeveloptool package (1.32+pine64git20240226.17823e9-1,
   /usr/lib/udev/rules.d/60-rkdeveloptool.rules) which lists
       # RK3566  ... idProduct=="350a"
       # RK3588  ... idProduct=="350b"
   as two separate entries.  Cross-checked against rockchip-linux/rkdeveloptool
   99-rk-rockusb.rules (which knows 350a=RK3566 and predates RK3588).

   Corollary that bites: linux-usb.org's usb.ids stops at RK3399 (330c) and
   contains NO 35xx entry at all.  So `lsusb` and systemd-hwdb can name the
   *vendor* ("Fuzhou Rockchip Electronics Company") but never the product.
   A board in maskrom shows as a nameless 2207:350b.  That is why the table
   below is hardcoded rather than looked up.

2. Maskrom vs loader (rockusb) is NOT a different product ID.  Both are
   2207:350b.  rkdeveloptool distinguishes them by the low byte of bcdUSB:
   0x00 -> maskrom, 0x01 -> loader.  sysfs exposes bcdUSB as the "version"
   file, formatted " 2.00" / " 2.01".
   This heuristic is ONLY meaningful inside VID 2207.  Ordinary devices report
   bcdUSB 2.01 all the time - the Elan touchscreen in this very laptop does.

3. The RK3588 debug UART runs at 1500000 baud, not 115200.
   termios.B1500000 exists on Linux/CPython (0x100a), so a plain tcsetattr
   sets it; no TCSETS2/BOTHER ioctl is required.
   Not every bridge chip can reach 1.5 Mbaud - see ADAPTER_MAX_BAUD.  A CP2102
   tops out at 1 Mbaud and physically cannot run this console.

4. 230400 in the team's notes is the *Pi -> Yahboom micro-ROS* hop, a
   different link entirely.  Do not use it for the laptop -> Pi debug console.

5. Root on this ground station is /dev/sdb2, and /dev/sdb is a REMOVABLE USB
   stick.  "Refuse non-removable devices" therefore does NOT protect root
   here - the root disk passes a removable test.  The root-disk check is the
   one that actually saves you.  Both are enforced, independently.
"""

from __future__ import annotations

import errno
import os
import re
import select
import shutil
import socket
import stat
import subprocess
import threading
import time
from collections import deque

# --------------------------------------------------------------------------
# Constants
# --------------------------------------------------------------------------

SYSFS_USB = "/sys/bus/usb/devices"
PROC_MOUNTS = "/proc/mounts"

ROCKCHIP_VID = "2207"

# Rockchip bootrom product IDs.  Values <=330c come from linux-usb.org usb.ids;
# 350a/350b come from Debian's rkdeveloptool udev rules (see module docstring).
ROCKCHIP_PIDS = {
    "281a": "RK2818", "290a": "RK2918", "292a": "RK2928", "292c": "RK3026",
    "300a": "RK3066", "300b": "RK3168", "301a": "RK3036", "310a": "RK3066B",
    "310b": "RK3188", "310c": "RK3126/RK3128", "310d": "RK3126",
    "320a": "RK3288", "320b": "RK3228/RK3229", "320c": "RK3328",
    "330a": "RK3368", "330c": "RK3399",
    "350a": "RK3566/RK3568",
    "350b": "RK3588",          # <- Orange Pi 5 / 5B / 5 Max, Rock 5B
}

# Boards on this project that carry an RK3588.  Orange Pi 5 Max is RK3588,
# same family as the rover1/rover2 Orange Pi 5B boards.
RK3588_BOARDS = "Orange Pi 5 / 5B / 5 Max, Rock 5B (RK3588 family)"

# USB-serial bridges we expect to see on this project.
SERIAL_CHIPS = {
    ("10c4", "ea60"): "CP2102 USB-UART (D500 LiDAR on the rover)",
    ("1a86", "7523"): "CH340 USB-UART (Yahboom STM32 / spray ESP32)",
    ("0403", "6001"): "FTDI FT232R USB-UART",
    ("0403", "6014"): "FTDI FT232H USB-UART",
    ("1a86", "55d4"): "CH9102 USB-UART",
}
ESPRESSIF_VID = "303a"          # ESP32-S3 native USB CDC, any PID

# Advisory maximum baud per bridge chip, from vendor datasheets.  NOT measured
# on this machine.  Used only to warn before someone tries 1.5 Mbaud on a part
# that cannot do it.
ADAPTER_MAX_BAUD = {
    ("10c4", "ea60"): 1_000_000,    # CP2102 (CP2102N goes to 3M; ea60 is shared)
    ("1a86", "7523"): 2_000_000,    # CH340
    ("1a86", "55d4"): 4_000_000,    # CH9102
    ("0403", "6001"): 3_000_000,    # FT232R
    ("0403", "6014"): 12_000_000,   # FT232H
}

# Baud list offered by the UI.  RK3588 debug UART default first.
BAUD_CHOICES = [1500000, 115200, 230400, 460800, 921600, 57600, 9600,
                1000000, 2000000, 3000000]
DEFAULT_BAUD = 1500000

# Vendor names for offline decoding.  usb.ids is not installed on this machine
# (lsusb resolves names from systemd-hwdb), so we carry the few we need.
VENDOR_NAMES = {
    "2207": "Fuzhou Rockchip Electronics",
    "10c4": "Silicon Labs",
    "1a86": "QinHeng Electronics",
    "303a": "Espressif Systems",
    "0403": "FTDI",
    "0bda": "Realtek Semiconductor",
    "04f3": "Elan Microelectronics",
    "04ca": "Lite-On Technology",
    "04e8": "Samsung Electronics",
    "1d6b": "Linux Foundation (root hub)",
    "8087": "Intel",
    "0a5c": "Broadcom",
}

USB_CLASS_NAMES = {
    "00": "per-interface", "01": "audio", "02": "communications", "03": "HID",
    "05": "physical", "06": "image", "07": "printer", "08": "mass storage",
    "09": "hub", "0a": "CDC data", "0b": "smart card", "0d": "content security",
    "0e": "video", "0f": "personal healthcare", "10": "audio/video",
    "dc": "diagnostic", "e0": "wireless", "ef": "miscellaneous",
    "fe": "application specific", "ff": "vendor specific",
}

# The Pi's MAC, for ARP-based discovery when mDNS is unavailable.
PI_MAC = "40:fd:f3:4c:d2:92"
PI_MDNS_NAMES = ["fpms-pi.local", "rover1.local", "rover2.local"]

RKDEVELOPTOOL_CANDIDATES = [
    "rkdeveloptool",
    "/usr/bin/rkdeveloptool",
    "/usr/local/bin/rkdeveloptool",
    "/opt/rkdeveloptool/rkdeveloptool",
]

SUBPROCESS_TIMEOUT = 10.0


# --------------------------------------------------------------------------
# Small helpers
# --------------------------------------------------------------------------

def _sr(path: str):
    """Read a sysfs attribute.  Returns str, or None on ANY error.

    Deliberately distinguishes "unreadable" (None) from "empty" ("").  See
    CLAUDE.md rule 1: a helper that turns EIO into "" is how you end up
    treating a broken file as an empty one.
    """
    try:
        with open(path, "rb") as fh:
            return fh.read().decode("utf-8", "replace").strip()
    except OSError:
        return None


def _run(argv: list[str], timeout: float = SUBPROCESS_TIMEOUT,
         input_text: str | None = None) -> dict:
    """Run a command.  Never shell=True.  Always a timeout.  rc always returned."""
    try:
        proc = subprocess.run(
            argv,
            capture_output=True,
            text=True,
            timeout=timeout,
            input=input_text,
            check=False,
        )
    except FileNotFoundError:
        return {"ok": False, "rc": None, "stdout": "", "stderr": "",
                "error": f"not installed: {argv[0]}", "timed_out": False}
    except subprocess.TimeoutExpired:
        return {"ok": False, "rc": None, "stdout": "", "stderr": "",
                "error": f"timed out after {timeout}s: {' '.join(argv)}",
                "timed_out": True}
    except OSError as exc:
        return {"ok": False, "rc": None, "stdout": "", "stderr": "",
                "error": f"{type(exc).__name__}: {exc}", "timed_out": False}
    return {
        "ok": proc.returncode == 0,
        "rc": proc.returncode,
        "stdout": proc.stdout,
        "stderr": proc.stderr,
        "error": None if proc.returncode == 0 else
                 f"exit {proc.returncode}: {(proc.stderr or proc.stdout).strip()[:400]}",
        "timed_out": False,
    }


def _human(nbytes: int) -> str:
    """Format like lsblk: base-1024, one decimal, single-letter suffix."""
    if nbytes < 1024:
        return f"{nbytes}B"
    value = float(nbytes)
    for suffix in ("K", "M", "G", "T", "P"):
        value /= 1024.0
        if value < 1024.0:
            return f"{value:.1f}{suffix}"
    return f"{value:.1f}E"


# --------------------------------------------------------------------------
# USB enumeration + decoding
# --------------------------------------------------------------------------

def _class_devices(class_dir: str, predicate) -> list[tuple[str, str]]:
    """[(realpath, name)] for entries of /sys/class/<x> passing predicate."""
    found: list[tuple[str, str]] = []
    try:
        names = os.listdir(class_dir)
    except OSError:
        return found
    for name in names:
        try:
            if not predicate(name, class_dir):
                continue
            found.append((os.path.realpath(os.path.join(class_dir, name)), name))
        except OSError:
            continue
    return found


def _tty_nodes() -> list[tuple[str, str]]:
    return _class_devices(
        "/sys/class/tty",
        lambda n, d: n.startswith(("ttyUSB", "ttyACM")))


def _block_nodes() -> list[tuple[str, str]]:
    # Whole disks only: partitions carry a "partition" attribute.
    return _class_devices(
        "/sys/class/block",
        lambda n, d: not os.path.exists(f"{d}/{n}/partition"))


def _children_of(syspath: str, nodes: list[tuple[str, str]]) -> list[str]:
    """Names whose sysfs path lives underneath this USB device.

    This MUST be a prefix match on the class device's own realpath, not an
    equality test against its "device" symlink. /sys/class/block/sdb resolves
    to .../usb2/2-2/2-2:1.0/host3/target3:0:0/3:0:0:0/block/sdb - several
    levels below the USB device node. Matching the "device" link found
    nothing, and the root USB stick reported "no block device claimed".
    """
    prefix = syspath.rstrip("/") + "/"
    return sorted(name for path, name in nodes if path.startswith(prefix))


def _stable_serial_links() -> dict[str, dict]:
    """/dev/ttyUSBn -> {'by_id': .., 'by_path': ..}.

    Project rule (fpms-two-ch340s-break-by-id): two CH340s enumerate
    identically, so by-id collides for them.  Pin CH340 by-path, CP2102 by-id.
    """
    result: dict[str, dict] = {}
    for kind, directory in (("by_id", "/dev/serial/by-id"),
                            ("by_path", "/dev/serial/by-path")):
        try:
            entries = os.listdir(directory)
        except OSError:
            continue
        for entry in entries:
            full = os.path.join(directory, entry)
            try:
                target = os.path.realpath(full)
            except OSError:
                continue
            result.setdefault(target, {}).setdefault(kind, full)
    return result


def _interfaces(devname: str) -> list[dict]:
    ifaces = []
    prefix = devname + ":"
    try:
        entries = os.listdir(SYSFS_USB)
    except OSError:
        return ifaces
    for entry in sorted(entries):
        if not entry.startswith(prefix):
            continue
        base = os.path.join(SYSFS_USB, entry)
        driver = None
        try:
            driver = os.path.basename(os.path.realpath(os.path.join(base, "driver")))
        except OSError:
            pass
        if driver in ("driver", "", None):
            driver = None
        ifaces.append({
            "name": entry,
            "class": _sr(f"{base}/bInterfaceClass"),
            "subclass": _sr(f"{base}/bInterfaceSubClass"),
            "protocol": _sr(f"{base}/bInterfaceProtocol"),
            "driver": driver,
        })
    return ifaces


def enumerate_usb() -> list[dict]:
    """Enumerate /sys/bus/usb/devices.  Never raises."""
    devices: list[dict] = []
    try:
        entries = sorted(os.listdir(SYSFS_USB))
    except OSError:
        return devices

    ttys = _tty_nodes()
    blocks = _block_nodes()
    stable = _stable_serial_links()

    for entry in entries:
        if ":" in entry:                       # interface, not a device
            continue
        base = os.path.join(SYSFS_USB, entry)
        vid = _sr(f"{base}/idVendor")
        pid = _sr(f"{base}/idProduct")
        if not vid or not pid:
            continue
        real = os.path.realpath(base)

        dev = {
            "sysfs": entry,
            "syspath": real,
            "vid": vid.lower(),
            "pid": pid.lower(),
            "id": f"{vid.lower()}:{pid.lower()}",
            "busnum": _sr(f"{base}/busnum"),
            "devnum": _sr(f"{base}/devnum"),
            "manufacturer": _sr(f"{base}/manufacturer"),
            "product": _sr(f"{base}/product"),
            "serial": _sr(f"{base}/serial"),
            "device_class": (_sr(f"{base}/bDeviceClass") or "").lower(),
            "bcd_usb": (_sr(f"{base}/version") or "").strip(),
            "speed_mbps": _sr(f"{base}/speed"),
            "removable": _sr(f"{base}/removable"),
            "interfaces": _interfaces(entry),
        }
        dev["tty"] = [f"/dev/{n}" for n in _children_of(real, ttys)]
        dev["block"] = _children_of(real, blocks)
        dev["stable_links"] = {t: stable.get(t, {}) for t in dev["tty"]}
        dev.update(classify(dev))
        devices.append(dev)

    return devices


def _rockchip_mode(bcd_usb: str) -> str:
    """maskrom vs loader from the low byte of bcdUSB.  VID 2207 only."""
    try:
        low = int(bcd_usb.split(".")[1][:2], 16)
    except (ValueError, IndexError):
        return "unknown"
    if low == 0x00:
        return "maskrom"
    if low == 0x01:
        return "loader"
    return "unknown"


def classify(dev: dict) -> dict:
    """Decide what a device actually is.  Returns fields merged into the device."""
    vid, pid = dev["vid"], dev["pid"]
    iface_classes = {(i.get("class") or "").lower() for i in dev["interfaces"]}
    drivers = {i.get("driver") for i in dev["interfaces"] if i.get("driver")}
    vendor = VENDOR_NAMES.get(vid) or dev.get("manufacturer") or f"vendor {vid}"
    product = dev.get("product")

    # ---- Rockchip bootrom -------------------------------------------------
    if vid == ROCKCHIP_VID:
        soc = ROCKCHIP_PIDS.get(pid)
        mode = _rockchip_mode(dev["bcd_usb"])
        if soc:
            label = f"Rockchip {soc} in {mode} mode"
            detail = RK3588_BOARDS if pid == "350b" else f"Rockchip {soc}"
        else:
            label = f"Rockchip bootrom (unknown PID {pid}) in {mode} mode"
            detail = ("Unrecognised Rockchip product ID. usb.ids has no 35xx "
                      "entries, so this may still be a valid new SoC.")
        return {
            "role": "rockchip",
            "label": label,
            "detail": detail,
            "soc": soc,
            "rk_mode": mode,
            "flashable": True,
            "vendor_name": VENDOR_NAMES[ROCKCHIP_VID],
            "confidence": "high" if soc else "medium",
        }

    # ---- USB-serial bridges ----------------------------------------------
    chip = SERIAL_CHIPS.get((vid, pid))
    if chip or vid == ESPRESSIF_VID or "usbserial" in drivers or \
            {"ch341", "cp210x", "ftdi_sio", "cdc_acm"} & drivers:
        if chip:
            label = chip
        elif vid == ESPRESSIF_VID:
            label = "ESP32-S3 native USB CDC"
        else:
            label = product or "USB-serial adapter"
        return {
            "role": "serial",
            "label": label,
            "detail": (f"tty: {', '.join(dev['tty'])}" if dev["tty"]
                       else "no tty node - driver not bound?"),
            "max_baud": ADAPTER_MAX_BAUD.get((vid, pid)),
            "vendor_name": vendor,
            "confidence": "high" if chip or vid == ESPRESSIF_VID else "medium",
        }

    # ---- Mass storage -----------------------------------------------------
    if "08" in iface_classes or {"usb-storage", "uas"} & drivers:
        return {
            "role": "storage",
            "label": product or "USB mass storage",
            "detail": (f"block: {', '.join('/dev/' + b for b in dev['block'])}"
                       if dev["block"] else "no block device claimed"),
            "vendor_name": vendor,
            "confidence": "high",
        }

    # ---- Card reader (vendor class, but a storage bridge) -----------------
    if {"rtsx_usb", "ums_realtek"} & drivers:
        return {
            "role": "card-reader",
            "label": product or "USB card reader",
            "detail": ("vendor-class bridge (interface class ff) driven by "
                       f"{', '.join(sorted(drivers))}; presents cards as block "
                       "devices only when a card is inserted"),
            "vendor_name": vendor,
            "confidence": "high",
        }

    # ---- Biometric --------------------------------------------------------
    name_blob = f"{dev.get('product') or ''} {dev.get('manufacturer') or ''}".lower()
    if any(word in name_blob for word in ("fingerprint", "fpsensor", "biometric")):
        return {
            "role": "biometric",
            "label": product or "Fingerprint sensor",
            "detail": ("vendor-class (ff) biometric sensor; identified by its "
                       "product string because the class descriptor is "
                       "vendor-specific and carries no hint"),
            "vendor_name": vendor,
            "confidence": "high",
        }

    # ---- Bluetooth radio --------------------------------------------------
    for iface in dev["interfaces"]:
        if ((iface.get("class") or "").lower() == "e0"
                and (iface.get("subclass") or "") == "01"
                and (iface.get("protocol") or "") == "01"):
            return {
                "role": "bluetooth",
                "label": product or "Bluetooth radio",
                "detail": ("wireless class e0/01/01 = Bluetooth primary "
                           "controller"),
                "vendor_name": vendor,
                "confidence": "high",
            }

    # ---- Everything else --------------------------------------------------
    if dev["device_class"] == "09" or "09" in iface_classes:
        role, label = "hub", product or "USB hub"
    elif "0e" in iface_classes:
        role, label = "video", product or "USB video device"
    elif "03" in iface_classes:
        role, label = "hid", product or "USB HID device"
    elif "e0" in iface_classes:
        role, label = "wireless", product or "USB wireless radio (Bluetooth)"
    elif "01" in iface_classes:
        role, label = "audio", product or "USB audio device"
    else:
        role, label = "other", product or f"USB device {dev['id']}"

    classes = sorted(c for c in iface_classes if c)
    return {
        "role": role,
        "label": label,
        "detail": "interface class " + ", ".join(
            f"{c} ({USB_CLASS_NAMES.get(c, '?')})" for c in classes) if classes
            else f"device class {dev['device_class']}",
        "vendor_name": vendor,
        "confidence": "medium",
    }


# --------------------------------------------------------------------------
# Hot-plug: netlink uevent listener, with a polling fallback
# --------------------------------------------------------------------------

NETLINK_KOBJECT_UEVENT = 15


def _parse_uevent(data: bytes) -> dict[str, str]:
    """Parse a NETLINK_KOBJECT_UEVENT datagram.

    Kernel format is a summary line ("change@/devices/...") followed by
    NUL-separated KEY=VALUE pairs.
    """
    text = data.decode("utf-8", "replace")
    return dict(part.split("=", 1) for part in text.split("\0") if "=" in part)


class HotplugWatcher:
    """Bumps a generation counter whenever the USB tree changes.

    Uses AF_NETLINK/NETLINK_KOBJECT_UEVENT, which binds unprivileged on this
    machine (verified as uid 1000).  If the bind fails anywhere else, falls
    back to polling the device list.
    """

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._generation = 0
        self._last_event = None
        self._mode = "stopped"
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()

    @property
    def generation(self) -> int:
        with self._lock:
            return self._generation

    def info(self) -> dict:
        with self._lock:
            return {"mode": self._mode, "generation": self._generation,
                    "last_event": self._last_event}

    def _bump(self, what: str) -> None:
        with self._lock:
            self._generation += 1
            self._last_event = {"what": what, "at": time.time()}

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="fpms-hotplug",
                                        daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()

    def _run(self) -> None:
        sock = None
        try:
            sock = socket.socket(socket.AF_NETLINK,
                                 socket.SOCK_DGRAM | socket.SOCK_CLOEXEC,
                                 NETLINK_KOBJECT_UEVENT)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
            sock.bind((0, 1))
            with self._lock:
                self._mode = "netlink"
        except OSError:
            if sock is not None:
                sock.close()
            sock = None
            with self._lock:
                self._mode = "poll"

        if sock is None:
            self._poll_loop()
            return

        try:
            while not self._stop.is_set():
                ready, _, _ = select.select([sock], [], [], 1.0)
                if not ready:
                    continue
                try:
                    data = sock.recv(1 << 16)
                except OSError:
                    continue
                fields = _parse_uevent(data)
                if fields.get("SUBSYSTEM") in ("usb", "tty", "block"):
                    self._bump(f"{fields.get('ACTION', '?')} "
                               f"{fields.get('SUBSYSTEM')} "
                               f"{fields.get('DEVNAME', fields.get('DEVPATH', ''))}")
        finally:
            sock.close()

    def _poll_loop(self) -> None:
        previous = None
        while not self._stop.is_set():
            try:
                current = frozenset(
                    e for e in os.listdir(SYSFS_USB) if ":" not in e)
            except OSError:
                current = frozenset()
            if previous is not None and current != previous:
                self._bump("poll: usb device set changed")
            previous = current
            self._stop.wait(1.0)


_hotplug = HotplugWatcher()


# --------------------------------------------------------------------------
# Serial console
# --------------------------------------------------------------------------

class SerialConsole:
    """A line-buffered serial console over raw termios.  No pyserial."""

    MAX_LINES = 4000

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._fd: int | None = None
        self._port: str | None = None
        self._baud: int | None = None
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._lines: deque = deque(maxlen=self.MAX_LINES)
        self._seq = 0
        self._partial = ""
        self._partial_at = 0.0
        self._error: str | None = None
        self._opened_at: float | None = None
        self._rx_bytes = 0
        self._tx_bytes = 0

    # -- state ------------------------------------------------------------
    def state(self) -> dict:
        with self._lock:
            return {
                "connected": self._fd is not None,
                "port": self._port,
                "baud": self._baud,
                "error": self._error,
                "opened_at": self._opened_at,
                "rx_bytes": self._rx_bytes,
                "tx_bytes": self._tx_bytes,
                "buffered_lines": len(self._lines),
                "cursor": self._seq,
                "pending": self._partial,
            }

    def read_since(self, cursor: int, limit: int = 500) -> dict:
        with self._lock:
            selected = [ln for ln in self._lines if ln["seq"] > cursor]
            truncated = len(selected) > limit
            if truncated:
                selected = selected[-limit:]
            return {
                "ok": True,
                "lines": selected,
                "cursor": self._seq,
                "truncated": truncated,
                "pending": self._partial,
                "connected": self._fd is not None,
            }

    # -- open / close -----------------------------------------------------
    def open(self, port: str, baud: int) -> dict:
        import termios

        with self._lock:
            if self._fd is not None:
                return {"ok": False, "error": f"already open on {self._port}; "
                                              "close it first"}

            if not isinstance(port, str) or not port.startswith("/dev/"):
                return {"ok": False, "error": "port must be a /dev/... path"}
            const = f"B{int(baud)}"
            if not hasattr(termios, const):
                return {"ok": False,
                        "error": f"baud {baud} has no termios constant on this "
                                 "kernel/CPython; pick one from baud_choices"}

            try:
                mode = os.stat(port).st_mode
            except OSError as exc:
                return {"ok": False,
                        "error": f"{port} is not present ({exc.strerror}). "
                                 "Nothing is connected on that port."}
            if not stat.S_ISCHR(mode):
                return {"ok": False, "error": f"{port} is not a character device"}

            try:
                fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            except OSError as exc:
                hint = ""
                if exc.errno in (errno.EACCES, errno.EPERM):
                    hint = (" - you are in 'dialout', but the node may be owned "
                            "by another group; check `ls -l ` on it")
                elif exc.errno == errno.EBUSY:
                    hint = " - another process holds this port"
                return {"ok": False,
                        "error": f"cannot open {port}: {exc.strerror}{hint}"}

            try:
                self._configure(fd, baud)
            except OSError as exc:
                os.close(fd)
                return {"ok": False,
                        "error": f"cannot configure {port}: {exc.strerror}"}

            self._fd = fd
            self._port = port
            self._baud = int(baud)
            self._error = None
            self._opened_at = time.time()
            self._partial = ""
            self._stop.clear()
            self._thread = threading.Thread(target=self._reader,
                                            name="fpms-serial-rx", daemon=True)
            self._thread.start()

        warning = None
        return {"ok": True, "port": port, "baud": int(baud), "warning": warning,
                "state": self.state()}

    @staticmethod
    def _configure(fd: int, baud: int) -> None:
        import termios
        import tty

        speed = getattr(termios, f"B{int(baud)}")
        attrs = termios.tcgetattr(fd)
        iflag, oflag, cflag, lflag, ispeed, ospeed, cc = attrs

        # Raw 8N1, no flow control, local, receiver on.
        iflag &= ~(termios.IXON | termios.IXOFF | termios.IXANY |
                   termios.INLCR | termios.IGNCR | termios.ICRNL |
                   termios.ISTRIP | termios.INPCK | termios.BRKINT)
        iflag |= termios.IGNPAR
        oflag &= ~termios.OPOST
        lflag &= ~(termios.ECHO | termios.ECHOE | termios.ECHONL |
                   termios.ICANON | termios.ISIG | termios.IEXTEN)
        cflag &= ~(termios.PARENB | termios.CSTOPB | termios.CSIZE)
        cflag |= termios.CS8 | termios.CLOCAL | termios.CREAD
        if hasattr(termios, "CRTSCTS"):
            cflag &= ~termios.CRTSCTS
        cc[termios.VMIN] = 0
        cc[termios.VTIME] = 0

        termios.tcsetattr(
            fd, termios.TCSANOW,
            [iflag, oflag, cflag, lflag, speed, speed, cc])
        termios.tcflush(fd, termios.TCIOFLUSH)

    def close(self) -> dict:
        with self._lock:
            if self._fd is None:
                return {"ok": True, "note": "already closed"}
            self._stop.set()
            fd, self._fd = self._fd, None
            port, self._port = self._port, None
            self._baud = None
            self._opened_at = None
        thread = self._thread
        if thread is not None:
            thread.join(timeout=2.0)
        try:
            os.close(fd)
        except OSError:
            pass
        return {"ok": True, "closed": port, "state": self.state()}

    # -- io ---------------------------------------------------------------
    def write(self, data: str, newline: str = "\r") -> dict:
        with self._lock:
            fd = self._fd
            if fd is None:
                return {"ok": False,
                        "error": "nothing is connected - open a port first"}
            payload = (data + newline).encode("utf-8", "replace")
            written = 0
            try:
                while written < len(payload):
                    ready = select.select([], [fd], [], 2.0)[1]
                    if not ready:
                        return {"ok": False,
                                "error": "serial write timed out (flow control "
                                         "stalled?)", "written": written}
                    written += os.write(fd, payload[written:])
            except OSError as exc:
                return {"ok": False, "error": f"write failed: {exc.strerror}"}
            self._tx_bytes += written
            return {"ok": True, "written": written}

    def send_break(self, duration_ms: int = 250) -> dict:
        import termios
        with self._lock:
            fd = self._fd
            if fd is None:
                return {"ok": False, "error": "nothing is connected"}
            try:
                termios.tcsendbreak(fd, 0)
            except OSError as exc:
                return {"ok": False, "error": f"break failed: {exc.strerror}"}
        return {"ok": True, "note": f"break sent (~{duration_ms}ms)"}

    def _append(self, text: str) -> None:
        """Split into lines; keep a trailing partial so prompts still show."""
        with self._lock:
            self._partial += text
            self._partial_at = time.time()
            while True:
                idx = self._partial.find("\n")
                if idx < 0:
                    break
                line = self._partial[:idx].rstrip("\r")
                self._partial = self._partial[idx + 1:]
                self._seq += 1
                self._lines.append({"seq": self._seq, "t": time.time(),
                                    "text": line})

    def _reader(self) -> None:
        while not self._stop.is_set():
            with self._lock:
                fd = self._fd
            if fd is None:
                return
            try:
                ready, _, _ = select.select([fd], [], [], 0.4)
            except (OSError, ValueError):
                return
            if not ready:
                continue
            try:
                chunk = os.read(fd, 8192)
            except BlockingIOError:
                continue
            except OSError as exc:
                with self._lock:
                    self._error = (f"read failed: {exc.strerror} - the adapter "
                                   "was probably unplugged")
                    self._fd = None
                try:
                    os.close(fd)
                except OSError:
                    pass
                return
            if not chunk:
                continue
            with self._lock:
                self._rx_bytes += len(chunk)
            self._append(chunk.decode("utf-8", "replace"))


_console = SerialConsole()


def list_serial_ports() -> dict:
    """Serial ports with the by-id / by-path advice this project needs."""
    devices = [d for d in enumerate_usb() if d["role"] == "serial"]
    ports = []
    ch340_count = 0
    for dev in devices:
        if (dev["vid"], dev["pid"]) == ("1a86", "7523"):
            ch340_count += len(dev["tty"]) or 1
        for tty in dev["tty"]:
            links = dev["stable_links"].get(tty, {})
            is_ch340 = (dev["vid"], dev["pid"]) == ("1a86", "7523")
            preferred = links.get("by_path") if is_ch340 else links.get("by_id")
            ports.append({
                "device": tty,
                "stable": preferred,
                "pin_by": "by-path" if is_ch340 else "by-id",
                "by_id": links.get("by_id"),
                "by_path": links.get("by_path"),
                "chip": dev["label"],
                "id": dev["id"],
                "serial": dev["serial"],
                "max_baud": dev.get("max_baud"),
            })

    warnings = []
    if ch340_count > 1:
        warnings.append(
            f"{ch340_count} CH340 ports present. Two CH340s enumerate "
            "identically and by-id collides - use the by-path value.")
    for port in ports:
        limit = port.get("max_baud")
        if limit and DEFAULT_BAUD > limit:
            warnings.append(
                f"{port['device']} is a {port['chip'].split(' ')[0]} "
                f"(max ~{limit} baud from its datasheet). It cannot run the "
                f"RK3588 debug UART at {DEFAULT_BAUD}. Use a CH340 or FTDI.")
    return {"ok": True, "ports": ports, "warnings": warnings,
            "baud_choices": BAUD_CHOICES, "default_baud": DEFAULT_BAUD}


# --------------------------------------------------------------------------
# rkdeveloptool
# --------------------------------------------------------------------------

def find_rkdeveloptool() -> str | None:
    for candidate in RKDEVELOPTOOL_CANDIDATES:
        found = shutil.which(candidate) if "/" not in candidate else (
            candidate if os.access(candidate, os.X_OK) else None)
        if found:
            return found
    return None


def _apt_index_is_empty() -> bool:
    """True when apt has no remote package lists (only dpkg status)."""
    try:
        entries = [e for e in os.listdir("/var/lib/apt/lists")
                   if e.endswith("Packages") or e.endswith("Packages.lz4")
                   or "_Packages" in e]
    except OSError:
        return True
    return not entries


def flash_tool_status(params: dict | None = None) -> dict:
    """Honest report on whether we can flash at all."""
    path = find_rkdeveloptool()
    in_group = "rkdeveloptool" in _group_names()

    if path:
        probe = _run([path, "-v"], timeout=5)
        version = probe["stdout"].strip() if probe["ok"] else None
        return {
            "ok": True,
            "available": True,
            "path": path,
            "version": version,
            "in_rkdeveloptool_group": in_group,
            "note": None if in_group else (
                "rkdeveloptool is installed but you are not in the "
                "'rkdeveloptool' group. Debian's udev rule sets "
                "GROUP=\"rkdeveloptool\" on 2207:* devices, so flashing will "
                "need sudo until you run: "
                "sudo usermod -aG rkdeveloptool $USER  (then log out and back in). "
                "Being in 'dialout' does not help here."),
        }

    return {
        "ok": True,
        "available": False,
        "path": None,
        "reason": "rkdeveloptool is not installed on this ground station.",
        "installable": True,
        "apt_index_empty": _apt_index_is_empty(),
        "how_to_install": {
            "package": "rkdeveloptool",
            "suite": "Debian trixie (stable), main",
            "version": "1.32+pine64git20240226.17823e9-1",
            "arch": "amd64 - available",
            "deps_already_installed": ["libusb-1.0-0", "libstdc++6",
                                       "libgcc-s1", "adduser"],
            "steps": [
                "sudo apt update      # REQUIRED: /var/lib/apt/lists is empty "
                "on this machine, so apt currently knows only installed "
                "packages and will report rkdeveloptool as nonexistent",
                "sudo apt install rkdeveloptool",
                "sudo usermod -aG rkdeveloptool $USER",
                "log out and back in, then re-run detection",
                "fpms-selftest       # this machine's gate after any change",
            ],
            "offline_alternative": (
                "No network at the venue: fetch the .deb beforehand from "
                "http://deb.debian.org/debian/pool/main/r/rkdeveloptool/"
                "rkdeveloptool_1.32+pine64git20240226.17823e9-1_amd64.deb "
                "and `sudo apt install ./<file>.deb`. All of its runtime "
                "dependencies are already present here."),
        },
        "note": ("Detection below still works without the tool - it reads "
                 "sysfs. Only the flash actions need rkdeveloptool."),
    }


def _group_names() -> set[str]:
    import grp
    names = set()
    try:
        for gid in os.getgroups():
            try:
                names.add(grp.getgrgid(gid).gr_name)
            except KeyError:
                pass
    except OSError:
        pass
    return names


def _require_tool() -> tuple[str | None, dict | None]:
    path = find_rkdeveloptool()
    if path:
        return path, None
    status = flash_tool_status()
    return None, {
        "ok": False,
        "error": "rkdeveloptool is not available on this machine.",
        "install": status["how_to_install"],
        "note": status["note"],
    }


def rk_list(params: dict | None = None) -> dict:
    """`rkdeveloptool ld` - list devices in rockusb/maskrom mode."""
    path, missing = _require_tool()
    if missing:
        missing["sysfs_detection"] = rk_detect()
        return missing

    result = _run([path, "ld"], timeout=10)
    text = (result["stdout"] or "").strip()

    # rkdeveloptool exits 1 with this exact string when nothing is attached.
    if "No devices in rockusb mode found" in text or (
            result["rc"] == 1 and not text):
        return {"ok": True, "devices": [], "raw": text,
                "message": "No devices in rockusb mode found.",
                "hint": ("Hold the maskrom button while plugging the USB-C "
                         "cable in, and use a data cable on a USB port that is "
                         "wired for data.")}

    devices = []
    for line in text.splitlines():
        match = re.search(
            r"DevNo=(\d+)\s+Vid=0x([0-9a-fA-F]+),Pid=0x([0-9a-fA-F]+),"
            r"LocationID=(\S+)\s+(\w+)", line)
        if match:
            pid = match.group(3).lower()
            devices.append({
                "devno": int(match.group(1)),
                "vid": match.group(2).lower(),
                "pid": pid,
                "location": match.group(4),
                "mode": match.group(5).lower(),
                "soc": ROCKCHIP_PIDS.get(pid, "unknown"),
            })
    return {"ok": result["rc"] in (0, 1), "devices": devices, "raw": text,
            "rc": result["rc"]}


def rk_detect(params: dict | None = None) -> dict:
    """Maskrom/loader detection straight from sysfs - needs no tool at all."""
    found = [d for d in enumerate_usb() if d["role"] == "rockchip"]
    return {
        "ok": True,
        "count": len(found),
        "devices": found,
        "expected_id": f"{ROCKCHIP_VID}:350b",
        "expected_note": (
            "RK3588 (Orange Pi 5/5B/5 Max) enumerates as 2207:350b. "
            "2207:350a is RK3566/RK3568 - a different chip. Neither ID is in "
            "usb.ids, so lsusb shows the vendor only."),
        "message": None if found else (
            "No Rockchip board in maskrom or loader mode. To enter maskrom: "
            "power the Pi off, hold the MASKROM button, connect USB-C to this "
            "laptop, release the button."),
    }


def rk_read_info(params: dict | None = None) -> dict:
    """Read chip info / flash id.  Read-only: safe."""
    path, missing = _require_tool()
    if missing:
        return missing
    listing = rk_list()
    if not listing.get("devices"):
        return {"ok": False, "error": "no device in maskrom/loader mode",
                "detail": listing}
    out = {}
    for name, argv in (("chip_info", [path, "rci"]),
                       ("flash_id", [path, "rfi"]),
                       ("flash_info", [path, "rfl"])):
        res = _run(argv, timeout=15)
        out[name] = {"ok": res["ok"], "rc": res["rc"],
                     "text": (res["stdout"] or res["stderr"]).strip(),
                     "error": res["error"]}
    return {"ok": True, "device": listing["devices"][0], "info": out}


def rk_flash_bootloader(params: dict | None = None) -> dict:
    """`db <loader.bin>` then optional `wl` write.  Requires maskrom."""
    params = params or {}
    path, missing = _require_tool()
    if missing:
        return missing

    loader = params.get("loader")
    if not loader or not isinstance(loader, str):
        return {"ok": False, "error": "params.loader (path to the RK3588 "
                                      "loader .bin) is required"}
    loader = os.path.abspath(loader)
    if not os.path.isfile(loader):
        return {"ok": False, "error": f"loader not found: {loader}"}

    listing = rk_list()
    devices = listing.get("devices") or []
    if not devices:
        return {"ok": False,
                "error": "no Rockchip device in maskrom/loader mode",
                "detail": listing}
    device = devices[0]
    if device["mode"] != "maskrom":
        return {"ok": False,
                "error": f"device is in {device['mode']} mode; 'db' expects "
                         "maskrom. Run action rk_reboot_maskrom first."}

    confirm = params.get("confirm")
    expected = f"FLASH {device['soc']} loader"
    if confirm != expected:
        return {"ok": False, "needs_confirmation": True,
                "required_confirmation": expected,
                "error": "type the confirmation string exactly to proceed",
                "target": device, "loader": loader}

    res = _run([path, "db", loader], timeout=120)
    return {"ok": res["ok"], "rc": res["rc"], "target": device,
            "loader": loader,
            "output": (res["stdout"] or "").strip(),
            "error": res["error"]}


def rk_reboot_maskrom(params: dict | None = None) -> dict:
    path, missing = _require_tool()
    if missing:
        return missing
    res = _run([path, "reboot-maskrom"], timeout=20)
    return {"ok": res["ok"], "rc": res["rc"],
            "output": (res["stdout"] or "").strip(), "error": res["error"]}


# --------------------------------------------------------------------------
# Block device safety - the destructive path
# --------------------------------------------------------------------------

def _mounted_sources() -> dict[str, str]:
    """device path -> mountpoint, from /proc/mounts."""
    mounts: dict[str, str] = {}
    try:
        with open(PROC_MOUNTS, "r", encoding="utf-8", errors="replace") as fh:
            for line in fh:
                parts = line.split()
                if len(parts) >= 2 and parts[0].startswith("/dev/"):
                    mounts.setdefault(parts[0], parts[1])
    except OSError:
        # Fail closed: if we cannot read mounts we must not claim anything
        # is unmounted.
        return {"__unreadable__": "/proc/mounts unreadable"}
    return mounts


def _disk_of_partition(part: str) -> str | None:
    """'/dev/sdb2' -> 'sdb'."""
    name = os.path.basename(part)
    syspath = f"/sys/class/block/{name}"
    if not os.path.exists(syspath):
        return None
    if not os.path.exists(f"{syspath}/partition"):
        return name
    try:
        parent = os.path.basename(os.path.dirname(os.path.realpath(syspath)))
    except OSError:
        return None
    return parent or None


def _protected_disks() -> tuple[set[str], dict]:
    """Disks that must never be written.  Root first, then anything mounted."""
    protected: set[str] = set()
    reasons: dict[str, str] = {}
    mounts = _mounted_sources()

    if "__unreadable__" in mounts:
        return protected, {"__unreadable__": True}

    for source, mountpoint in mounts.items():
        disk = _disk_of_partition(source)
        if not disk:
            continue
        protected.add(disk)
        if mountpoint == "/":
            reasons[disk] = ("holds the root filesystem "
                             f"({source} mounted at /)")
        else:
            reasons.setdefault(
                disk, f"has a mounted partition ({source} at {mountpoint})")
    return protected, reasons


def block_list(params: dict | None = None) -> dict:
    """Every whole disk, with the guard verdict already computed."""
    protected, reasons = _protected_disks()
    mounts_unreadable = reasons.get("__unreadable__", False)

    disks = []
    try:
        names = sorted(os.listdir("/sys/block"))
    except OSError as exc:
        return {"ok": False, "error": f"cannot list /sys/block: {exc.strerror}"}

    for name in names:
        if name.startswith(("loop", "ram", "zram", "dm-", "md")):
            continue
        base = f"/sys/block/{name}"
        sectors = _sr(f"{base}/size")
        try:
            nbytes = int(sectors) * 512 if sectors is not None else 0
        except ValueError:
            nbytes = 0
        removable = _sr(f"{base}/removable") == "1"
        is_protected = name in protected or mounts_unreadable

        blockers = []
        if mounts_unreadable:
            blockers.append("/proc/mounts is unreadable - failing closed")
        if name in protected:
            blockers.append(reasons.get(name, "mounted"))
        if not removable:
            blockers.append("device is not removable (removable=0)")

        partitions = []
        try:
            for entry in sorted(os.listdir(base)):
                if entry.startswith(name) and os.path.exists(
                        f"{base}/{entry}/partition"):
                    psize = _sr(f"{base}/{entry}/size")
                    partitions.append({
                        "name": entry,
                        "size": _human(int(psize) * 512) if psize else "?",
                        "mountpoint": _mounted_sources().get(f"/dev/{entry}"),
                    })
        except OSError:
            pass

        human = _human(nbytes)
        disks.append({
            "name": name,
            "path": f"/dev/{name}",
            "size_bytes": nbytes,
            "size": human,
            "removable": removable,
            "model": _sr(f"{base}/device/model"),
            "vendor": _sr(f"{base}/device/vendor"),
            "partitions": partitions,
            "writable": not is_protected and removable and not blockers,
            "blockers": blockers,
            "required_confirmation": f"ERASE {name} {human}",
        })

    return {
        "ok": True,
        "disks": disks,
        "note": ("Root on this ground station is /dev/sdb2 and /dev/sdb is a "
                 "REMOVABLE USB stick. A 'removable only' rule would happily "
                 "let you erase root, so the root/mounted check is enforced "
                 "separately and takes priority."),
    }


def block_write_image(params: dict | None = None) -> dict:
    """Write an image to a block device.  Guarded, and refuses by default.

    Guard chain, all of which must pass:
      1. /proc/mounts must be readable          (else fail closed)
      2. target must be a whole disk that exists
      3. target must NOT hold root
      4. target must have NO mounted partition
      5. target must be removable
      6. caller must pass confirm == "ERASE <name> <size>", typed exactly
    """
    params = params or {}
    device = params.get("device")
    image = params.get("image")
    confirm = params.get("confirm")

    if not device or not isinstance(device, str):
        return {"ok": False, "error": "params.device is required (e.g. sdc)"}
    name = os.path.basename(device)

    listing = block_list()
    if not listing.get("ok"):
        return listing
    target = next((d for d in listing["disks"] if d["name"] == name), None)
    if target is None:
        return {"ok": False, "error": f"no such whole disk: {name}",
                "available": [d["name"] for d in listing["disks"]]}

    if target["blockers"]:
        return {
            "ok": False,
            "refused": True,
            "error": f"refusing to write to /dev/{name}",
            "blockers": target["blockers"],
            "target": target,
            "note": ("This refusal is the point. Do not work around it - "
                     "pick the right device instead."),
        }

    if not image or not isinstance(image, str):
        return {"ok": False, "error": "params.image is required"}
    image = os.path.abspath(image)
    if not os.path.isfile(image):
        return {"ok": False, "error": f"image not found: {image}"}
    image_size = os.path.getsize(image)
    if image_size > target["size_bytes"]:
        return {"ok": False,
                "error": f"image is {_human(image_size)} but /dev/{name} is "
                         f"{target['size']} - it will not fit"}

    required = target["required_confirmation"]
    if confirm != required:
        return {
            "ok": False,
            "needs_confirmation": True,
            "required_confirmation": required,
            "error": ("Type the confirmation string exactly. It names the "
                      "device and its size on purpose."),
            "target": target,
            "image": image,
            "image_size": _human(image_size),
            "will_destroy": (f"Everything on /dev/{name} ({target['size']}, "
                             f"{target.get('model') or 'unknown model'})"),
        }

    # Re-validate immediately before writing: the device set can change between
    # the confirmation and the write (that is exactly how the wrong disk gets
    # picked).
    recheck = block_list()
    fresh = next((d for d in recheck.get("disks", []) if d["name"] == name), None)
    if fresh is None or fresh["blockers"] or \
            fresh["size_bytes"] != target["size_bytes"]:
        return {"ok": False, "refused": True,
                "error": ("device changed between confirmation and write - "
                          "refusing. Re-run detection and confirm again."),
                "before": target, "now": fresh}

    try:
        written = _copy_to_device(image, f"/dev/{name}")
    except PermissionError:
        return {"ok": False,
                "error": f"permission denied writing /dev/{name}. Writing a "
                         "raw disk needs root; run Cortex with the privilege "
                         "or use sudo for this step."}
    except OSError as exc:
        return {"ok": False, "error": f"write failed: {exc.strerror}"}

    return {"ok": True, "device": f"/dev/{name}", "image": image,
            "bytes_written": written, "written": _human(written)}


def _copy_to_device(image: str, device: str, chunk: int = 4 << 20) -> int:
    total = 0
    with open(image, "rb") as src, open(device, "wb") as dst:
        while True:
            data = src.read(chunk)
            if not data:
                break
            dst.write(data)
            total += len(data)
        dst.flush()
        os.fsync(dst.fileno())
    return total


# --------------------------------------------------------------------------
# Network fallback - the Pi's IP moves constantly
# --------------------------------------------------------------------------

def net_resolve(params: dict | None = None) -> dict:
    """mDNS first: it is the only stable name this project has."""
    params = params or {}
    names = params.get("names") or PI_MDNS_NAMES
    results = []
    for name in names:
        res = _run(["getent", "ahosts", name], timeout=6)
        addresses = []
        for line in (res["stdout"] or "").splitlines():
            parts = line.split()
            if parts and parts[0] not in addresses:
                addresses.append(parts[0])
        results.append({
            "name": name,
            "resolved": bool(addresses),
            "addresses": addresses,
            "rc": res["rc"],
        })
    any_hit = any(r["resolved"] for r in results)
    return {
        "ok": True,
        "results": results,
        "resolved": any_hit,
        "method": "NSS mdns4_minimal/mdns6_minimal via avahi-daemon",
        "note": ("mDNS is the practical answer here: the Pi's DHCP address has "
                 "been .183, .203 and .158 in a single day. Resolve the name, "
                 "do not memorise the address."),
        "hint": None if any_hit else (
            "Nothing answered. Check that avahi-daemon is running on both "
            "ends and that you are on the same L2 segment - mDNS does not "
            "cross the hotspot/router boundary."),
    }


def _neighbour_table() -> list[dict]:
    entries = []
    res = _run(["ip", "-4", "neigh", "show"], timeout=6)
    if res["rc"] == 0:
        for line in (res["stdout"] or "").splitlines():
            match = re.match(r"(\S+)\s+dev\s+(\S+)\s+lladdr\s+(\S+)\s+(\w+)",
                             line.strip())
            if match:
                entries.append({"ip": match.group(1), "dev": match.group(2),
                                "mac": match.group(3).lower(),
                                "state": match.group(4)})
    return entries


def net_arp_scan(params: dict | None = None) -> dict:
    """Find the Pi by MAC.  Passive by default; active sweep is opt-in."""
    params = params or {}
    target_mac = (params.get("mac") or PI_MAC).lower()
    sweep = bool(params.get("sweep"))

    swept = None
    if sweep:
        swept = _sweep_subnets(timeout=float(params.get("sweep_timeout", 12.0)))

    entries = _neighbour_table()
    matches = [e for e in entries if e["mac"] == target_mac]

    return {
        "ok": True,
        "target_mac": target_mac,
        "matches": matches,
        "found": bool(matches),
        "neighbours": entries,
        "swept": swept,
        "note": ("Passive read of the kernel neighbour table. Pass "
                 "{\"sweep\": true} to ping the local /24 first and populate "
                 "it - that takes a few seconds and needs no root."),
        "hint": None if matches else (
            f"{target_mac} is not in the ARP cache. Try the sweep, or prefer "
            "net_resolve - mDNS is more reliable than ARP across the hotspot."),
    }


def _sweep_subnets(timeout: float = 12.0) -> dict:
    """Ping every host in each local IPv4 /24 to populate the ARP cache."""
    res = _run(["ip", "-4", "-o", "addr", "show", "scope", "global"], timeout=6)
    if res["rc"] != 0:
        return {"ok": False, "error": res["error"]}

    targets: list[str] = []
    subnets: list[str] = []
    for line in (res["stdout"] or "").splitlines():
        match = re.search(r"inet\s+(\d+\.\d+\.\d+)\.(\d+)/(\d+)", line)
        if not match:
            continue
        prefix, _, bits = match.group(1), match.group(2), int(match.group(3))
        if bits < 24:            # do not sweep anything larger than a /24
            continue
        subnets.append(f"{prefix}.0/{bits}")
        targets.extend(f"{prefix}.{host}" for host in range(1, 255))

    if not targets:
        return {"ok": False, "error": "no suitable IPv4 /24 found"}

    deadline = time.time() + timeout
    lock = threading.Lock()
    queue = list(targets)

    def worker() -> None:
        while True:
            with lock:
                if not queue or time.time() > deadline:
                    return
                addr = queue.pop()
            _run(["ping", "-c", "1", "-W", "1", "-n", "-q", addr], timeout=2.5)

    threads = [threading.Thread(target=worker, daemon=True) for _ in range(64)]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join(timeout=max(0.1, deadline - time.time()))

    return {"ok": True, "subnets": subnets, "hosts_probed": len(targets),
            "completed": not queue}


def net_status(params: dict | None = None) -> dict:
    """Cheap combined view for the panel header."""
    return {
        "ok": True,
        "mdns_names": PI_MDNS_NAMES,
        "pi_mac": PI_MAC,
        "interfaces": _interfaces_brief(),
    }


def _interfaces_brief() -> list[dict]:
    res = _run(["ip", "-o", "-4", "addr", "show"], timeout=5)
    out = []
    if res["rc"] == 0:
        for line in (res["stdout"] or "").splitlines():
            parts = line.split()
            if len(parts) >= 4:
                out.append({"dev": parts[1], "addr": parts[3]})
    return out


# --------------------------------------------------------------------------
# Panel contract
# --------------------------------------------------------------------------

PANEL_ID = "usb"
PANEL_TITLE = "ORANGE PI USB BRIDGE"


def state() -> dict:
    """Cheap snapshot.  No sweeps, no flashing, no subprocess storms."""
    _hotplug.start()

    devices = enumerate_usb()
    by_role: dict[str, list] = {}
    for dev in devices:
        by_role.setdefault(dev["role"], []).append(dev)

    rockchip = by_role.get("rockchip", [])
    serial_devices = by_role.get("serial", [])

    warnings: list[str] = []
    if not serial_devices:
        warnings.append(
            "No USB-serial adapter present. The debug console needs one "
            "(CH340 or FTDI - a CP2102 cannot reach 1.5 Mbaud).")
    for dev in rockchip:
        if dev.get("rk_mode") == "maskrom":
            warnings.append(
                f"{dev['label']} is attached. It will accept a flash write.")

    return {
        "panel": PANEL_ID,
        "title": PANEL_TITLE,
        "generated_at": time.time(),
        "hotplug": _hotplug.info(),
        "devices": devices,
        "counts": {role: len(items) for role, items in sorted(by_role.items())},
        "rockchip": rockchip,
        "serial_ports": list_serial_ports(),
        "console": _console.state(),
        "flash_tool": flash_tool_status(),
        "network": net_status(),
        "expected_ids": {
            "rk3588_maskrom": "2207:350b",
            "rk3566_maskrom": "2207:350a",
            "cp2102": "10c4:ea60",
            "ch340": "1a86:7523",
            "esp32s3": "303a:*",
        },
        "empty": not [d for d in devices if d["role"] != "hub"],
        "warnings": warnings,
    }


def actions() -> dict:
    """name -> callable(params: dict | None) -> dict."""
    return {
        # detection
        "refresh": lambda params=None: state(),
        "list_usb": lambda params=None: {"ok": True, "devices": enumerate_usb()},
        "rk_detect": rk_detect,
        "list_serial_ports": lambda params=None: list_serial_ports(),

        # serial console
        "serial_open": lambda params=None: _console.open(
            (params or {}).get("port", ""),
            int((params or {}).get("baud", DEFAULT_BAUD))),
        "serial_close": lambda params=None: _console.close(),
        "serial_read": lambda params=None: _console.read_since(
            int((params or {}).get("cursor", 0)),
            int((params or {}).get("limit", 500))),
        "serial_write": lambda params=None: _console.write(
            (params or {}).get("data", ""),
            (params or {}).get("newline", "\r")),
        "serial_break": lambda params=None: _console.send_break(),

        # flashing
        "flash_tool_status": flash_tool_status,
        "rk_list": rk_list,
        "rk_read_info": rk_read_info,
        "rk_flash_bootloader": rk_flash_bootloader,
        "rk_reboot_maskrom": rk_reboot_maskrom,

        # block devices (destructive - guarded)
        "block_list": block_list,
        "block_write_image": block_write_image,

        # network fallback
        "net_status": net_status,
        "net_resolve": net_resolve,
        "net_arp_scan": net_arp_scan,
    }


# --------------------------------------------------------------------------
# Self-test / detection proof:  python3 panel_usb.py
# --------------------------------------------------------------------------

if __name__ == "__main__":
    import json
    import sys

    if "--json" in sys.argv:
        print(json.dumps(state(), indent=2, default=str))
        raise SystemExit(0)

    snap = state()
    print(f"=== {snap['title']} ===")
    print(f"hotplug: {snap['hotplug']['mode']}  "
          f"generation={snap['hotplug']['generation']}")
    print(f"empty (nothing but hubs): {snap['empty']}")
    print()
    print(f"{'SYSFS':<7} {'ID':<10} {'ROLE':<12} {'CONF':<7} LABEL")
    print("-" * 96)
    for device in snap["devices"]:
        print(f"{device['sysfs']:<7} {device['id']:<10} {device['role']:<12} "
              f"{device['confidence']:<7} {device['label']}")
        if device.get("detail"):
            print(f"{'':<38}{device['detail']}")
    print()
    print("counts:", snap["counts"])
    print()
    tool = snap["flash_tool"]
    print(f"rkdeveloptool available: {tool['available']}")
    if not tool["available"]:
        print("  reason:", tool["reason"])
        print("  installable:", tool["installable"],
              "| apt index empty:", tool["apt_index_empty"])
    print()
    for warning in snap["warnings"]:
        print("WARN:", warning)
    for warning in snap["serial_ports"]["warnings"]:
        print("WARN:", warning)
