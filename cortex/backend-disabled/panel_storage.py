#!/usr/bin/env python3
"""panel_storage - what the disks are actually doing, and what they can do.

The root of this machine is a USB stick, so storage is the one subsystem where
a wrong number changes decisions. Everything in state() is read from /proc and
/sys at a fixed cadence; nothing shells out in the hot path and no measurement
runs there either - the registry derives this panel's refresh interval from its
own measured cost, so a benchmark inside state() would slow the live bars down
by exactly as much as it took.

MEASURED ON THIS MACHINE (2026-08-31), so the UI can show a scale that means
something rather than an abstract bar:

    random 4K read      2527 IOPS   0.40 ms   (O_DIRECT, page cache bypassed)
    sequential read     407 MB/s buffered, 359 MB/s O_DIRECT
    USB link            5000 Mbps (USB3), driver usb-storage (BOT, no queueing)

That last one is why nr_requests is 2 on this device and 64 on the internal
SSD: BOT has no command queueing. It is a property of the driver, not a
misconfiguration, and forcing UAS on a Samsung drive the kernel blacklisted
risks corruption. The panel states it rather than flagging it as a fault.

WHAT WAS ADDED, AND WHY EACH THING IS HERE
------------------------------------------
* zram / swap / zswap. zram0 is the only swap (4 GiB, prio 100, zstd). Two
  project rules ride on this - never put swap on the root device, and zswap
  must stay off while zram is active - and both are reported as measurements
  of the running kernel rather than as assumptions. The compression ratio is
  computed from mm_stat, and is explicitly marked meaningless when zram holds
  almost nothing (at rest it holds one page and the ratio reads as 64x).
* Page cache and writeback. On a machine whose root reads 202 IOPS cold, the
  difference between "in Cached" and "on the stick" is the difference between
  responsive and hung, and Dirty/Writeback is how you see a stall coming.
* PSI /proc/pressure/io. Utilisation says the device is busy; PSI says
  something is stalled WAITING, which is what actually feels bad. sdb sits at
  98% busy doing 1.85 MB/s, so busy_pct alone cannot tell those apart.
* Per-device link honesty. The negotiated `speed` is compared against the
  device's OWN declared capability, parsed out of its BOS descriptor
  (wSpeedsSupported, plus the SuperSpeedPlus capability if present), not
  guessed from the model name. Measured here: capable 5000, negotiated 5000,
  upstream root hub 5000 - the link is fine, and the panel says so rather than
  staying silent, because "no warning" and "checked and good" look identical
  otherwise.

TOP I/O BY PROCESS IS AN ACTION, NOT STATE. MEASURED: a full /proc scan for
`io` costs 1.75 ms median (179 pids, 39 readable, 140 EACCES). state() costs
1.19 ms, and the registry sets the refresh interval to cost x ~2.4 with twelve
panels loaded - so folding the scan in would nearly TRIPLE this panel's cost
and push the live busy/throughput bars from a 2.9 s refresh to about 7 s, to
show a table nobody is looking at most of the time. It is `top_io` instead, and
because a counter since boot answers a different question it samples twice and
reports a rate.

COST: state() went from 1.9 ms to 1.19 ms despite reporting five new blocks,
because the old code called os.path.realpath() on every block device on every
tick (58 us each) and re-walked sysfs for the USB link. Identity attributes and
the link are now cached against os.readlink() of /sys/block/<dev>, which is one
syscall (3 us) and changes on exactly the event that invalidates them - the
device being re-enumerated. The TUNABLES are deliberately not cached.
"""

import mmap
import os
import random
import re
import stat
import threading
import time

SECTOR = 512
DISKSTATS = "/proc/diskstats"

# The reference points the UI draws its scales against. Measured, not guessed.
BASELINE = {
    "random_4k_iops": 2527,
    "random_4k_ms": 0.40,
    "seq_read_mbs": 407,
    "link_mbps": 5000,
}

# Every path-taking action is confined to these trees. Kept module level so it
# is one list rather than three copies that drift apart, and so the UI can be
# told what it is allowed to offer instead of letting the operator type a path
# and then be refused.
ALLOWED_ROOTS = (
    os.path.expanduser("~"),
    "/usr/share/fpms",
    "/usr/local/lib/fpms",
)

# The paths that are actually worth warming on this machine, offered to the UI
# so nobody has to type one. The container store is the big one: warming it
# takes `ros topic list` from 5.73 s to 2.71 s.
SUGGESTED_PATHS = (
    (os.path.expanduser("~/.local/share/containers"),
     "ROS container store", "3.5 GB. `ros topic list` 5.73 s cold, 2.71 s warm."),
    (os.path.expanduser("~/FPMS"),
     "project files", "small; warming it costs nothing and is instant."),
    ("/usr/share/fpms",
     "knowledge base + guides", "what `fpms know` searches."),
)

# A random-read benchmark on a file smaller than this is measuring one erase
# block and the drive's own read-ahead, not the device. 32 MiB is small enough
# that ~/.fpms-bench.bin (100 MB) and any real image file qualify.
MEASURE_MIN_BYTES = 32 * 1024 * 1024
MEASURE_MAX_SECONDS = 3.0        # hard cap, whatever the caller asks for
MEASURE_BLOCK = 4096             # 4K random read: the case the stick is worst at


def _read(p, d=""):
    try:
        with open(p) as fh:
            return fh.read().strip()
    except OSError:
        return d


def _int(p, d=0):
    try:
        return int(_read(p, str(d)))
    except ValueError:
        return d


def _within(rp, root):
    """True if realpath `rp` is `root` or genuinely inside it.

    A plain startswith() is wrong and was: "/home/aryanevil".startswith(
    "/home/aryan") is True, so a sibling directory passed the allowlist and
    only failed later, by luck, on "no such path". Compare whole components.
    """
    root = os.path.realpath(root).rstrip(os.sep) or os.sep
    return rp == root or rp.startswith(root + os.sep if root != os.sep else os.sep)


def _check_path(path, want="any"):
    """(realpath, None) or (None, refusal dict). Refusals say what to do next."""
    if not path or not isinstance(path, str):
        return None, {"ok": False, "error": "no path given",
                      "allowed": list(ALLOWED_ROOTS)}
    rp = os.path.realpath(os.path.expanduser(path))
    if not any(_within(rp, a) for a in ALLOWED_ROOTS):
        return None, {
            "ok": False,
            "error": "%s is outside the allowed trees" % rp,
            "allowed": list(ALLOWED_ROOTS),
            "detail": "This panel only touches the operator's home and the FPMS "
                      "trees. Symlinks are resolved first, so pointing a link "
                      "at /etc does not get you there either.",
        }
    if not os.path.exists(rp):
        return None, {"ok": False, "error": "no such path: %s" % rp}
    if want == "file" and not os.path.isfile(rp):
        return None, {"ok": False, "error": "%s is not a regular file" % rp,
                      "detail": "measure reads an existing file and never creates "
                                "one - creating a file on an unmounted mountpoint "
                                "silently measures the root stick and labels it as "
                                "the other device."}
    return rp, None


# ---------------------------------------------------------------- diskstats

def _diskstats():
    """-> {name: dict of counters}. Only real disks, not partitions or loops."""
    out = {}
    for line in _read(DISKSTATS).splitlines():
        f = line.split()
        if len(f) < 14:
            continue
        name = f[2]
        if name.startswith(("loop", "ram", "dm-", "sr")):
            continue
        # Skip partitions: a partition has no queue directory of its own.
        if not os.path.isdir("/sys/block/%s/queue" % name):
            continue
        try:
            out[name] = {
                "reads": int(f[3]), "read_sectors": int(f[5]),
                "read_ms": int(f[6]),
                "writes": int(f[7]), "write_sectors": int(f[9]),
                "write_ms": int(f[10]),
                "in_flight": int(f[11]), "io_ms": int(f[12]),
            }
        except ValueError:
            continue
    return out


# ------------------------------------------------------------- the USB link

# bit -> Mbps, from the SuperSpeed USB Device Capability descriptor's
# wSpeedsSupported bitmap. This is the device telling us what IT can do, which
# is the only defensible thing to compare the negotiated speed against.
_SPEED_BITS = ((0, 1.5), (1, 12.0), (2, 480.0), (3, 5000.0))


def _bos_capability(usbdev):
    """Max Mbps this device declares it can run at, from its BOS descriptor.

    `maximum_speed` in sysfs is a UDC (gadget) attribute and does not exist for
    a host-side device - this machine has none - so the capability has to come
    from the descriptors the device itself published. bos_descriptors is a
    world-readable binary blob of a few dozen bytes; parsing it is cheaper than
    a subprocess and does not depend on lsusb being installed.

    Returns (mbps, source) or (None, None). A USB2-only device publishes no BOS
    at all, which is itself the answer, so the caller falls back to bcdUSB.
    """
    try:
        with open(os.path.join(usbdev, "bos_descriptors"), "rb") as fh:
            b = fh.read(512)
    except OSError:
        return None, None
    best, src = None, None
    i = 0
    while i + 2 <= len(b):
        ln = b[i]
        if ln < 3 or i + ln > len(b):
            break
        if b[i + 1] == 0x10:                       # DEVICE CAPABILITY
            cap = b[i + 2]
            if cap == 0x03 and ln >= 6:            # SuperSpeed
                bits = b[i + 4] | (b[i + 5] << 8)
                for bit, mbps in _SPEED_BITS:
                    if bits & (1 << bit) and (best is None or mbps > best):
                        best, src = mbps, "BOS SuperSpeed wSpeedsSupported"
            elif cap == 0x0A and ln >= 12:         # SuperSpeedPlus
                attrs = int.from_bytes(b[i + 4:i + 8], "little")
                count = (attrs & 0x1F) + 1
                for k in range(count):
                    o = i + 12 + 4 * k
                    if o + 4 > i + ln:
                        break
                    d = int.from_bytes(b[o:o + 4], "little")
                    lse = (d >> 4) & 0x3           # 0 bps 1 Kbps 2 Mbps 3 Gbps
                    lsm = (d >> 16) & 0xFFFF
                    mbps = lsm * (10 ** (3 * lse)) / 1e6
                    if mbps and (best is None or mbps > best):
                        best, src = mbps, "BOS SuperSpeedPlus sublink attributes"
        i += ln
    return best, src


def _bcd_capability(usbdev):
    """Fallback capability from bcdUSB, for a device with no BOS descriptor."""
    v = _read(os.path.join(usbdev, "version")).strip()
    try:
        n = float(v)
    except ValueError:
        return None, None
    if n >= 3.0:
        return 5000.0, "bcdUSB %s (no BOS descriptor)" % v
    if n >= 2.0:
        return 480.0, "bcdUSB %s" % v
    return 12.0, "bcdUSB %s" % v


def _link_for(disk):
    """Everything knowable about how `disk` is attached, from sysfs only.

    Walks up from the block device to the USB device node. Read from sysfs and
    not out of `lsusb -t`, whose trailing speed token is its least stable field
    and which lists the whole bus rather than the device we asked about.
    """
    out = {
        "bus": None, "negotiated_mbps": None, "capable_mbps": None,
        "capability_source": None, "upstream_mbps": None, "driver": None,
        "transfer_mode": None, "usb_version": None, "lanes": None,
        "vendor": None, "product": None, "at_capability": None, "verdict": "",
    }
    real = os.path.realpath("/sys/block/%s" % disk)
    if "/usb" not in real:
        # Not USB. Say what it is instead of leaving the whole block null and
        # letting the UI infer "unknown" from "not applicable".
        m = re.search(r"/(ata\d+|nvme\d+|mmc\d+)/", real + "/")
        out["bus"] = m.group(1) if m else "not USB"
        out["verdict"] = "not a USB device - no link negotiation to check"
        return out

    p = real
    usbdev = None
    while p and p != "/":
        if os.path.exists(os.path.join(p, "idVendor")) and \
           os.path.exists(os.path.join(p, "speed")):
            usbdev = p
            break
        p = os.path.dirname(p)
    if usbdev is None:
        out["bus"] = "usb"
        out["verdict"] = "attached over USB but the device node could not be found"
        return out

    out["bus"] = "usb"
    try:
        out["negotiated_mbps"] = float(_read(os.path.join(usbdev, "speed"), "0")) or None
    except ValueError:
        pass
    try:
        out["upstream_mbps"] = float(
            _read(os.path.join(os.path.dirname(usbdev), "speed"), "0")) or None
    except ValueError:
        pass
    out["usb_version"] = _read(os.path.join(usbdev, "version")).strip() or None
    out["vendor"] = _read(os.path.join(usbdev, "manufacturer")) or None
    out["product"] = _read(os.path.join(usbdev, "product")) or None
    rx = _int(os.path.join(usbdev, "rx_lanes"), 0)
    tx = _int(os.path.join(usbdev, "tx_lanes"), 0)
    out["lanes"] = max(rx, tx) or None

    cap, src = _bos_capability(usbdev)
    if cap is None:
        cap, src = _bcd_capability(usbdev)
    out["capable_mbps"], out["capability_source"] = cap, src

    # The mass-storage driver bound to the interface. uas gives real command
    # queueing; usb-storage is BOT and has none.
    try:
        for name in sorted(os.listdir(usbdev)):
            link = os.path.join(usbdev, name, "driver")
            if os.path.islink(link):
                cand = os.path.basename(os.path.realpath(link))
                if cand in ("uas", "usb-storage"):
                    out["driver"] = cand
                    break
    except OSError:
        pass
    out["transfer_mode"] = {"uas": "UAS (SCSI over USB, command queueing)",
                            "usb-storage": "BOT (bulk-only, one command at a time)"
                            }.get(out["driver"])

    neg, cap = out["negotiated_mbps"], out["capable_mbps"]
    if neg and cap:
        out["at_capability"] = neg >= cap - 0.5
        if out["at_capability"]:
            out["verdict"] = ("link is at the device's full capability: %d Mbps "
                              "negotiated, %d Mbps declared." % (neg, cap))
        else:
            out["verdict"] = (
                "NEGOTIATED BELOW CAPABILITY: %d Mbps on a device that declares "
                "%d Mbps. That is a %.1fx loss no caching recovers. Check the "
                "cable and the port - it is usually one of the two."
                % (neg, cap, cap / neg))
    elif neg:
        out["verdict"] = ("negotiated %d Mbps; the device declares no capability "
                          "this panel can read, so there is nothing to compare it "
                          "to." % neg)
    return out


# Identity attributes - what the device IS. They cannot change without the
# device being re-enumerated, which gives it a new sysfs realpath, so they are
# cached on that. The TUNABLES (scheduler, nr_requests, read_ahead_kb,
# write_cache) are deliberately NOT cached: they are exactly what an operator
# with root might change underneath us, and a panel that claims to show them
# has to actually re-read them.
_static_cache = {}


def _dev_key(name):
    """Cheap re-enumeration detector. /sys/block/<dev> is a symlink into the
    device tree, so its TARGET changes when the device is unplugged and comes
    back on a different port. os.readlink is one syscall (3 us); realpath walks
    and resolves the whole chain (58 us) for an answer we do not need."""
    try:
        return os.readlink("/sys/block/%s" % name)
    except OSError:
        return ""


def _dev_static(name):
    key = _dev_key(name)
    hit = _static_cache.get(name)
    if hit and hit[0] == key:
        return hit[1]
    q = "/sys/block/%s/queue" % name
    val = {
        "model": _read("/sys/block/%s/device/model" % name).strip(),
        "size": _int("/sys/block/%s/size" % name) * SECTOR,
        "rotational": _int(os.path.join(q, "rotational"), -1),
        # The SCSI device's own queue depth. 1 on BOT, 32 on the SATA SSD:
        # this is the number that explains the latency, not nr_requests.
        "queue_depth": _int("/sys/block/%s/device/queue_depth" % name, -1),
        "discard_max_bytes": _int(os.path.join(q, "discard_max_bytes"), -1),
    }
    _static_cache[name] = (key, val)
    return val


# _link_for walks sysfs and parses a descriptor; none of it changes unless the
# device is re-enumerated, and re-enumeration gives the block device a new
# sysfs realpath. Key the cache on that path and the work happens once.
_link_cache = {}


def _usb_link_cached(disk):
    key = _dev_key(disk)
    hit = _link_cache.get(disk)
    if hit and hit[0] == key:
        return hit[1]
    val = _link_for(disk)
    _link_cache[disk] = (key, val)
    return val


# ------------------------------------------------------- memory / swap / vm

def _meminfo():
    out = {}
    for line in _read("/proc/meminfo").splitlines():
        k, _, rest = line.partition(":")
        f = rest.split()
        if f:
            try:
                out[k] = int(f[0]) * 1024
            except ValueError:
                pass
    return out


_devnode_disk = {}


def _disk_of_devnode(dev):
    """'/dev/sdb2' or '/dev/zram0' -> parent disk name, or ''.

    Cached: a device node's parent disk cannot change without the node being
    destroyed and recreated, and this is called once per mount per tick on a
    machine where the mount table is stable.
    """
    hit = _devnode_disk.get(dev)
    if hit is not None:
        return hit
    base = os.path.basename(dev)
    if not base:
        return ""
    link = "/sys/class/block/%s" % base
    if not os.path.exists(link):
        return ""
    if os.path.exists(os.path.join(link, "partition")):
        out = os.path.basename(os.path.dirname(os.path.realpath(link)))
    else:
        out = base
    _devnode_disk[dev] = out
    return out


def _disk_of_path(path):
    """Which whole disk a path's filesystem lives on. '' if it cannot be told."""
    try:
        st = os.stat(path)
    except OSError:
        return ""
    link = "/sys/dev/block/%d:%d" % (os.major(st.st_dev), os.minor(st.st_dev))
    if not os.path.exists(link):
        return ""
    real = os.path.realpath(link)
    if os.path.exists(os.path.join(link, "partition")):
        return os.path.basename(os.path.dirname(real))
    return os.path.basename(real)


def _zram():
    """Real compression ratio and footprint, per zram device.

    mm_stat fields: orig_data_size compr_data_size mem_used_total mem_limit
    mem_used_max same_pages pages_compacted huge_pages ...

    The ratio is only meaningful once there is something in there. At rest this
    machine holds one 4 KiB page compressed to 64 bytes, which is a true 64x
    and a completely useless number, so it is flagged rather than displayed as
    an achievement.
    """
    out = []
    try:
        names = [n for n in os.listdir("/sys/block") if n.startswith("zram")]
    except OSError:
        return out
    for n in sorted(names):
        f = _read("/sys/block/%s/mm_stat" % n).split()
        if len(f) < 3:
            continue
        try:
            orig, comp, used = int(f[0]), int(f[1]), int(f[2])
        except ValueError:
            continue
        algo = ""
        raw = _read("/sys/block/%s/comp_algorithm" % n)
        m = re.search(r"\[(\w+)\]", raw)
        algo = m.group(1) if m else raw.split()[0] if raw else ""
        ratio = round(orig / comp, 2) if comp else None
        out.append({
            "name": n,
            "disksize": _int("/sys/block/%s/disksize" % n),
            "algorithm": algo,
            "orig_data_size": orig,
            "compr_data_size": comp,
            "mem_used_total": used,
            "ratio": ratio,
            # Below a megabyte the ratio is one or two lucky pages.
            "ratio_meaningful": orig >= 1048576,
            "same_pages": int(f[5]) if len(f) > 5 and f[5].isdigit() else None,
            "huge_pages": int(f[7]) if len(f) > 7 and f[7].isdigit() else None,
        })
    return out


def _swap(root_disk):
    """/proc/swaps, plus the one thing the project rule cares about.

    RULE: never put swap on the root device. Swap on this stick means
    multi-second stalls that read as a hang. So each entry is resolved to the
    disk it actually lives on and compared, rather than assumed to be fine
    because it was fine last time somebody looked.
    """
    entries = []
    lines = _read("/proc/swaps").splitlines()[1:]
    for line in lines:
        f = line.split()
        if len(f) < 5:
            continue
        name, kind = f[0], f[1]
        try:
            size, used, prio = int(f[2]) * 1024, int(f[3]) * 1024, int(f[4])
        except ValueError:
            continue
        disk = _disk_of_devnode(name) if kind == "partition" else _disk_of_path(name)
        entries.append({
            "name": name, "type": kind, "size": size, "used": used,
            "used_pct": round(100.0 * used / size, 1) if size else 0.0,
            "priority": prio, "disk": disk or None,
            "is_zram": disk.startswith("zram") if disk else name.startswith("/dev/zram"),
            "on_root_disk": bool(disk and root_disk and disk == root_disk),
        })
    on_root = [e["name"] for e in entries if e["on_root_disk"]]
    return {
        "entries": entries,
        "on_root_disk": on_root,
        "rule_ok": not on_root,
        "rule": "never put swap on the root device - it is a USB stick, and "
                "swapping to it means multi-second stalls that read as a hang.",
        "detail": ("swap is on %s only" % ", ".join(e["name"] for e in entries)
                   if entries and not on_root else
                   "SWAP IS ON THE ROOT STICK: %s" % ", ".join(on_root) if on_root
                   else "no swap is active"),
    }


def _zswap(zram_active):
    """zswap must stay off while zram is active, and this reads the kernel.

    Compressing into RAM and then handing the result to a device that
    compresses again is pure overhead. Reported as a measurement of
    /sys/module/zswap/parameters/enabled - 'N' here - not as an assumption.
    """
    p = "/sys/module/zswap/parameters/enabled"
    if not os.path.exists(p):
        return {"available": False, "enabled": None, "conflict": False,
                "detail": "this kernel has no zswap - nothing to conflict with."}
    v = _read(p).strip().upper()
    en = True if v in ("Y", "1") else False if v in ("N", "0") else None
    return {
        "available": True, "enabled": en, "raw": v,
        "conflict": bool(en and zram_active),
        "detail": ("zswap is ON while zram is active. Pages are compressed into "
                   "RAM and then handed to a device that compresses them again - "
                   "pure overhead. Turn zswap off."
                   if en and zram_active else
                   "zswap is off, which is what this machine wants while zram is "
                   "the swap device." if en is False else
                   "zswap state could not be read."),
    }


def _psi_io():
    """/proc/pressure/io. Busy is not the same as stalled, and this is stalled.

    'some' is the fraction of wall time at least one task was blocked on I/O;
    'full' is the fraction where every runnable task was. On this machine sdb
    reads 98% busy at 1.85 MB/s, so utilisation alone cannot distinguish
    "working" from "wedged" - PSI can.
    """
    txt = _read("/proc/pressure/io")
    if not txt:
        return {"available": False,
                "detail": "kernel built without PSI (CONFIG_PSI) - no stall "
                          "accounting is available."}
    out = {"available": True}
    for line in txt.splitlines():
        f = line.split()
        if not f:
            continue
        d = {}
        for kv in f[1:]:
            k, _, v = kv.partition("=")
            try:
                d[k] = float(v)
            except ValueError:
                pass
        out[f[0]] = d
    return out


def _vm_tunables():
    """The knobs that decide whether a USB-rooted machine feels alive.

    swappiness is 180 here, which looks absurd until you know the swap device
    is zram: preferring a compressed page in RAM over evicting page cache that
    would have to be re-read from a 202 IOPS stick is the correct trade, and
    values above 100 have been legal since 5.8 for exactly this case.
    """
    def g(n):
        v = _read("/proc/sys/vm/%s" % n)
        try:
            return int(v)
        except ValueError:
            return None
    return {
        "swappiness": g("swappiness"),
        "dirty_ratio": g("dirty_ratio"),
        "dirty_background_ratio": g("dirty_background_ratio"),
        "vfs_cache_pressure": g("vfs_cache_pressure"),
        "dirty_expire_centisecs": g("dirty_expire_centisecs"),
        "notes": {
            "swappiness": "180 is deliberate: the swap device is zram, so a "
                          "compressed page in RAM beats re-reading page cache "
                          "from the stick.",
            "vfs_cache_pressure": "100 is the default. Lowering it keeps dentry "
                                  "and inode caches longer, which is the single "
                                  "cheapest win on a slow root device.",
            "dirty_ratio": "the share of memory that may be dirty before writers "
                           "are throttled. On a slow device a high value buys a "
                           "burst and then pays for it all at once.",
        },
    }


def _mounts(root_disk):
    out = []
    seen = set()
    for line in _read("/proc/self/mounts").splitlines():
        f = line.split()
        if len(f) < 3:
            continue
        dev, mnt, fs = f[0], f[1].replace("\\040", " "), f[2]
        if not dev.startswith("/dev/") or fs in ("squashfs",):
            continue
        if mnt in seen:
            continue
        seen.add(mnt)
        try:
            st = os.statvfs(mnt)
        except OSError:
            continue
        total = st.f_blocks * st.f_frsize
        free = st.f_bavail * st.f_frsize
        if total == 0:
            continue
        disk = _disk_of_devnode(dev)
        out.append({
            "device": dev, "mount": mnt, "fs": fs,
            "total": total, "free": free, "used": total - free,
            "used_pct": round(100.0 * (total - free) / total, 1),
            "disk": disk or None,
            "on_root_disk": bool(disk and root_disk and disk == root_disk),
        })
    return out


def _privileged(devices):
    """Things that would help and cannot be done from here, with the reason.

    Shown as unavailable rather than offered and then failing. sudo needs a
    password on this machine and there is no helper verb for any of these, so
    a button would be a lie. Writability is TESTED, not assumed - if somebody
    loosens the permissions later this list should notice.
    """
    out = []
    root = next((d for d in devices if d["is_root"]), None)
    rd = root["name"] if root else (devices[0]["name"] if devices else None)
    if rd:
        for knob, why in (
            ("read_ahead_kb",
             "Raising readahead is the cheapest sequential win on a BOT link, "
             "because each command costs a full round trip."),
            ("nr_requests",
             "Only worth touching on a UAS device; BOT cannot queue anyway."),
        ):
            p = "/sys/block/%s/queue/%s" % (rd, knob)
            out.append({
                "name": "set %s on %s" % (knob, rd),
                "possible": os.access(p, os.W_OK),
                "reason": "%s is root-owned and sudo needs a password here." % p,
                "why_it_would_help": why,
                "instead": "sudo tee %s  - run it yourself at a terminal." % p,
            })
    out.append({
        "name": "drop page cache",
        "possible": os.access("/proc/sys/vm/drop_caches", os.W_OK),
        "reason": "/proc/sys/vm/drop_caches is root-only.",
        "why_it_would_help": "It is the only way to force a cold read for a "
                             "device measurement.",
        "instead": "measure uses O_DIRECT, which bypasses the page cache "
                   "without needing to drop it. If O_DIRECT is refused, the "
                   "result is labelled a page-cache measurement.",
    })
    trim_dev = next((d for d in devices if d["is_root"]), None)
    no_discard = trim_dev is not None and trim_dev.get("discard_max_bytes") == 0
    out.append({
        "name": "fstrim /",
        "possible": False,
        "reason": ("the root device reports discard_max_bytes=0 - it advertises "
                   "no TRIM support at all, so fstrim would fail with root as "
                   "well. This is the drive, not the permissions."
                   if no_discard else "fstrim needs root."),
        "why_it_would_help": "On a device that supports it, TRIM keeps write "
                             "latency from degrading as the drive fills.",
        "instead": "nothing to do - this one is not a permissions problem."
                   if no_discard else "sudo fstrim -v /",
    })
    return out


# -------------------------------------------------------------------- state

_prev = {"t": 0.0, "stats": {}}


def state():
    now = time.time()
    stats = _diskstats()
    dt = now - _prev["t"] if _prev["t"] else 0.0

    root_src = ""
    for line in _read("/proc/self/mounts").splitlines():
        f = line.split()
        if len(f) >= 2 and f[1] == "/":
            root_src = f[0]
            break
    root_disk = ""
    if root_src.startswith("/dev/"):
        base = os.path.basename(root_src)
        # sdb2 -> sdb, nvme0n1p2 -> nvme0n1
        m = re.match(r"^(nvme\d+n\d+|mmcblk\d+)p?\d*$", base)
        root_disk = m.group(1) if m else base.rstrip("0123456789")

    devices = []
    for name, s in sorted(stats.items()):
        q = "/sys/block/%s/queue" % name
        prev = _prev["stats"].get(name)
        rates = {}
        if prev and dt > 0.2:
            rates = {
                "read_mbs": round((s["read_sectors"] - prev["read_sectors"])
                                  * SECTOR / dt / 1e6, 2),
                "write_mbs": round((s["write_sectors"] - prev["write_sectors"])
                                   * SECTOR / dt / 1e6, 2),
                "read_iops": round((s["reads"] - prev["reads"]) / dt),
                "write_iops": round((s["writes"] - prev["writes"]) / dt),
                # io_ms is milliseconds spent with I/O in flight; over a real
                # interval that is the device's utilisation.
                "busy_pct": round(min(100.0, (s["io_ms"] - prev["io_ms"]) / (dt * 10.0)), 1),
            }
        # A counter that went backwards means the device was removed and
        # re-added; report nothing rather than a nonsense negative rate.
        if any(v < 0 for v in rates.values()):
            rates = {}

        link = _usb_link_cached(name)
        sched_raw = _read(os.path.join(q, "scheduler"))
        dev = dict(_dev_static(name))
        dev.update({
            "name": name,
            "is_root": name == root_disk,
            # zram is a real block device with real diskstats - swap traffic
            # shows up here - but it has no model, no queue depth and no link,
            # so the UI must not draw it as a disk with missing fields.
            "is_zram": name.startswith("zram"),
            "scheduler": (sched_raw.split("[")[-1].split("]")[0]
                          if "[" in sched_raw else ""),
            "nr_requests": _int(os.path.join(q, "nr_requests"), -1),
            "read_ahead_kb": _int(os.path.join(q, "read_ahead_kb"), -1),
            "write_cache": _read(os.path.join(q, "write_cache")),
            "in_flight": s["in_flight"],
            "usb_mbps": link.get("negotiated_mbps"),
            "usb_driver": link.get("driver"),
            "link": link,
            # Stated so the UI does not present an inherent property as a fault.
            "queue_note": ("usb-storage (BOT) has no command queueing, which is "
                           "why nr_requests is small. Not a misconfiguration."
                           if link.get("driver") == "usb-storage" else ""),
            "rates": rates,
        })
        devices.append(dev)

    _prev["t"], _prev["stats"] = now, stats

    mi = _meminfo()
    zram = _zram()
    return {
        "devices": devices,
        "mounts": _mounts(root_disk),
        "root_disk": root_disk,
        "baseline": BASELINE,
        "zram": zram,
        "swap": _swap(root_disk),
        "zswap": _zswap(bool(zram)),
        "cache": {
            "mem_total": mi.get("MemTotal"),
            "mem_free": mi.get("MemFree"),
            "mem_available": mi.get("MemAvailable"),
            "cached": mi.get("Cached"),
            "buffers": mi.get("Buffers"),
            "dirty": mi.get("Dirty"),
            "writeback": mi.get("Writeback"),
            "swap_cached": mi.get("SwapCached"),
        },
        "vm": _vm_tunables(),
        "psi_io": _psi_io(),
        "privileged": _privileged(devices),
        "allowed_roots": list(ALLOWED_ROOTS),
        "suggested_paths": [
            {"path": p, "label": lbl, "detail": d, "exists": os.path.exists(p)}
            for p, lbl, d in SUGGESTED_PATHS
        ],
        "measure_defaults": {
            "path": os.path.expanduser("~/.fpms-bench.bin"),
            "seconds": 1.5, "max_seconds": MEASURE_MAX_SECONDS,
            "block": MEASURE_BLOCK, "min_file_bytes": MEASURE_MIN_BYTES,
        },
    }


# ------------------------------------------------------------------ actions

# One measurement at a time. Two concurrent random-read benchmarks on a device
# with a queue depth of 1 measure each other, not the device.
_measure_lock = threading.Lock()


def _walk_tree(rp, budget_bytes, deadline, advice):
    """fadvise every regular file under rp, bounded by bytes AND wall clock.

    The budget has to be enforced across the WHOLE walk. The original code
    broke out of the inner file loop only, so os.walk simply carried on into
    the next directory and the budget was never actually applied: `break`
    stops one loop, and the outer one was the one that mattered. This keeps a
    single running total and stops the walk itself.

    O_NOFOLLOW because the allowlist was checked against one realpath; a
    symlink inside the tree pointing at /etc or /dev must not be followed
    afterwards. Symlinks are skipped, not resolved.
    """
    if os.path.isfile(rp):
        walker = [(os.path.dirname(rp), [], [os.path.basename(rp)])]
    else:
        walker = os.walk(rp)
    files = used = 0
    stopped = None
    for root, _dirs, names in walker:
        for name in names:
            if used >= budget_bytes:
                stopped = "budget"
                break
            if time.monotonic() > deadline:
                stopped = "deadline"
                break
            try:
                fd = os.open(os.path.join(root, name), os.O_RDONLY | os.O_NOFOLLOW)
            except OSError:
                continue
            try:
                st = os.fstat(fd)
                if not stat.S_ISREG(st.st_mode):
                    continue
                if used + st.st_size > budget_bytes:
                    stopped = "budget"
                    break
                os.posix_fadvise(fd, 0, 0, advice)
                files += 1
                used += st.st_size
            except OSError:
                pass
            finally:
                os.close(fd)
        if stopped:
            break
    return files, used, stopped


def _mem_available():
    for line in _read("/proc/meminfo").splitlines():
        if line.startswith("MemAvailable:"):
            try:
                return int(line.split()[1]) * 1024
            except (ValueError, IndexError):
                return 0
    return 0


def _fadvise_tree(params, advice, verb):
    """Shared body of warm and cool - same allowlist, same budget, same walk."""
    rp, refusal = _check_path(params.get("path", ""))
    if refusal:
        return refusal

    avail = _mem_available()
    warming = advice == os.POSIX_FADV_WILLNEED
    if warming and avail <= 0:
        # Half of nothing is nothing, and the old code would have silently
        # warmed zero files and reported success. Say what went wrong instead.
        return {"ok": False,
                "error": "MemAvailable could not be read from /proc/meminfo",
                "detail": "Without it there is no budget to hold the warm to, "
                          "and warming an unbounded set on an 11 GB machine "
                          "that also runs ROS is how you meet the OOM killer."}
    # Never try to pull in more than half of what the kernel says is available.
    # Warmed pages are ordinary page cache and the kernel may evict them, so
    # this is a politeness bound rather than a safety one - but an unbounded
    # readahead of the 3.5 GB container store on an 11 GB machine that also
    # runs Chrome still costs more than it buys. Releasing pages needs no
    # budget: it only ever frees memory.
    budget = int(avail * 0.5) if warming else (1 << 62)
    deadline = time.monotonic() + 20.0

    n, b, stopped = _walk_tree(rp, budget, deadline, advice)

    out = {
        "ok": True, "path": rp, "files": n, "bytes": b,
        "budget_bytes": budget if warming else None,
        "mem_available": avail, "stopped": stopped,
        "detail": "%s %d files, %.0f MB" % (verb, n, b / 1048576),
    }
    if stopped == "budget":
        out["detail"] += (" - stopped at the half-of-MemAvailable budget (%.2f GB). "
                          "Warm a subdirectory instead, or wait until more memory "
                          "is free." % (budget / 1e9))
    elif stopped == "deadline":
        out["detail"] += " - stopped at the 20 s cap; run it again to continue."
    return out


def _warm(params):
    """Fault a path into the page cache. No root needed, nothing destructive.

    MEASURED: warming the 3.5 GB ROS container store takes `ros topic list`
    from 5.73 s to 2.71 s. It only WARMS - these are ordinary page-cache pages
    the kernel may evict. It deliberately does not pin: locking 3.5 GB of an
    11 GB machine that also runs Chrome trades 3 seconds for an OOM risk, and
    on this machine the OOM killer means ROS.

    POSIX_FADV_WILLNEED and not mmap+MADV_WILLNEED, because touching a page
    past EOF in a file we did not create raises SIGBUS - a signal, not an
    exception - and the process dies at exit 135 with no message. fadvise
    gives the kernel the same hint and cannot do that.
    """
    return _fadvise_tree(params, os.POSIX_FADV_WILLNEED, "warmed")


def _cool(params):
    """Release a warmed tree from the page cache. The honest counterpart.

    Without this the only way to undo a warm is to wait for memory pressure or
    reboot. POSIX_FADV_DONTNEED drops CLEAN pages only; dirty pages stay until
    writeback has run, and this deliberately does not fsync to force that,
    because writing to the stick to make a cache statistic look tidier is a bad
    trade. Nothing is deleted and nothing is written.
    """
    r = _fadvise_tree(params, os.POSIX_FADV_DONTNEED, "released")
    if r.get("ok"):
        r["detail"] += (". Only clean pages are dropped - anything still dirty "
                        "stays cached until writeback runs. Nothing was written "
                        "or deleted.")
    return r


def _measure(params):
    """A short, honest random-read benchmark of an EXISTING file.

    The rules this obeys, each learned the hard way on this machine:

      * It only ever reads a file the caller did not create. os.makedirs on an
        unmounted mountpoint succeeds and silently measures the root stick
        while labelling the result as the other device, so this never creates
        anything - not the file, not a directory, not a temp file - and it
        resolves the device from the file's own st_dev afterwards rather than
        trusting the path.
      * It does not mmap. A page past EOF in a file we did not create is
        SIGBUS, which kills the process at exit 135 with no traceback.
        preadv into an anonymous page-aligned buffer instead.
      * It writes nothing. O_RDONLY, no O_CREAT, no fsync, no temp file.
      * It is bounded by wall clock AND by operation count.
      * It says whether the page cache was bypassed. It cannot drop caches
        without root, so O_DIRECT is the only honest route to a device number;
        if the filesystem refuses O_DIRECT the run still happens but the result
        is labelled a PAGE CACHE measurement and must not be read as device
        throughput.

    Fixed seed, so two runs are comparable the way fpms-accel's are.
    """
    default = os.path.expanduser("~/.fpms-bench.bin")
    rp, refusal = _check_path(params.get("path") or default, want="file")
    if refusal:
        return refusal

    try:
        seconds = float(params.get("seconds", 1.5))
    except (TypeError, ValueError):
        seconds = 1.5
    seconds = max(0.2, min(MEASURE_MAX_SECONDS, seconds))

    try:
        st = os.stat(rp)
    except OSError as exc:
        return {"ok": False, "error": "cannot stat %s: %s" % (rp, exc)}
    if st.st_size < MEASURE_MIN_BYTES:
        return {
            "ok": False,
            "error": "%s is %.1f MB; a random-read benchmark needs at least %d MB"
                     % (rp, st.st_size / 1048576, MEASURE_MIN_BYTES // 1048576),
            "detail": "A smaller file fits inside the drive's own read-ahead and "
                      "one erase block, so the result would describe the cache, "
                      "not the device. ~/.fpms-bench.bin (100 MB) already exists "
                      "for this.",
        }

    disk = _disk_of_path(rp) or "?"
    if not _measure_lock.acquire(blocking=False):
        return {"ok": False,
                "error": "a measurement is already running",
                "detail": "Two random-read benchmarks on a device with a queue "
                          "depth of 1 measure each other. Wait for the first."}
    try:
        fd, mode = None, None
        try:
            fd = os.open(rp, os.O_RDONLY | getattr(os, "O_DIRECT", 0))
            mode = "O_DIRECT"
        except OSError:
            fd = None
        buf = mmap.mmap(-1, MEASURE_BLOCK)       # anonymous => page aligned
        mv = memoryview(buf)
        blocks = st.st_size // MEASURE_BLOCK
        try:
            if fd is not None:
                # O_DIRECT can be accepted at open() and refused at read time.
                # Probe once before trusting the label.
                try:
                    os.preadv(fd, [mv], 0)
                except OSError:
                    os.close(fd)
                    fd = None
            if fd is None:
                fd = os.open(rp, os.O_RDONLY)
                mode = "buffered"
                # Best effort at a cold-ish read without root. It only drops
                # clean pages and the kernel is free to ignore it, which is
                # exactly why this run is still labelled page-cache.
                try:
                    os.posix_fadvise(fd, 0, 0, os.POSIX_FADV_DONTNEED)
                except OSError:
                    pass

            rnd = random.Random(20260831)        # fixed seed: runs compare
            lat = []
            t_end = time.monotonic() + seconds
            t0 = time.monotonic()
            errors = 0
            while time.monotonic() < t_end and len(lat) < 200000:
                off = rnd.randrange(blocks) * MEASURE_BLOCK
                a = time.perf_counter()
                try:
                    os.preadv(fd, [mv], off)
                except OSError:
                    errors += 1
                    if errors > 16:
                        break
                    continue
                lat.append((time.perf_counter() - a) * 1000.0)
            elapsed = time.monotonic() - t0
        finally:
            if fd is not None:
                os.close(fd)
            mv.release()
            buf.close()
    finally:
        _measure_lock.release()

    if not lat:
        return {"ok": False, "error": "no reads completed (%d errors)" % errors,
                "detail": "The file may have become unreadable mid-run."}

    lat.sort()
    ops = len(lat)
    iops = ops / elapsed if elapsed else 0.0
    direct = mode == "O_DIRECT"
    return {
        "ok": True,
        "path": rp, "disk": disk,
        "st_dev": "%d:%d" % (os.major(st.st_dev), os.minor(st.st_dev)),
        "is_root_disk": disk == (_disk_of_path("/") or ""),
        "mode": mode,
        "page_cache_bypassed": direct,
        "measures": "the device" if direct else "the page cache",
        "label": ("O_DIRECT - page cache bypassed, this is the device."
                  if direct else
                  "BUFFERED - THIS IS A PAGE-CACHE MEASUREMENT, NOT THE DEVICE. "
                  "The filesystem refused O_DIRECT and caches cannot be dropped "
                  "without root, so treat this as an upper bound on RAM, not as "
                  "disk throughput."),
        "block_bytes": MEASURE_BLOCK,
        "ops": ops, "errors": errors,
        "seconds": round(elapsed, 3),
        "iops": round(iops),
        "mbs": round(ops * MEASURE_BLOCK / elapsed / 1e6, 2) if elapsed else 0.0,
        "mean_ms": round(sum(lat) / ops, 3),
        "p50_ms": round(lat[ops // 2], 3),
        "p95_ms": round(lat[min(ops - 1, int(ops * 0.95))], 3),
        "max_ms": round(lat[-1], 3),
        "baseline_iops": BASELINE["random_4k_iops"],
        "baseline_ms": BASELINE["random_4k_ms"],
        "vs_baseline_pct": round(100.0 * iops / BASELINE["random_4k_iops"] - 100.0, 1),
        "comparable_to_baseline": direct,
    }


def _transport(params):
    """The link report fpms-tier tells you to run first, read-only.

    A USB3 stick that silently negotiated USB2, or fell back from UAS to BOT,
    is a 5-10x loss no caching recovers and is usually one cable away. Nothing
    here needs root: it is sysfs and the device's own descriptors.
    """
    want = params.get("disk") or ""
    root_disk = _disk_of_path("/") or ""
    disk = want or root_disk
    if not disk or not os.path.isdir("/sys/block/%s" % disk):
        return {"ok": False, "error": "no such block device: %s" % (disk or "(none)"),
                "detail": "Pass {\"disk\": \"sdb\"} or omit it for the root device."}

    link = _usb_link_cached(disk)
    q = "/sys/block/%s/queue" % disk
    qd = _int("/sys/block/%s/device/queue_depth" % disk, -1)
    out = {
        "ok": True,
        "disk": disk,
        "is_root": disk == root_disk,
        "model": _read("/sys/block/%s/device/model" % disk).strip(),
        "link": link,
        "queue_depth": qd,
        "nr_requests": _int(os.path.join(q, "nr_requests"), -1),
        "read_ahead_kb": _int(os.path.join(q, "read_ahead_kb"), -1),
        "scheduler": (_read(os.path.join(q, "scheduler")).split("[")[-1].split("]")[0]
                      if "[" in _read(os.path.join(q, "scheduler")) else ""),
        "verdict": link.get("verdict", ""),
    }
    notes = []
    if link.get("driver") == "usb-storage":
        notes.append(
            "Bound to usb-storage, so transfers are BOT: one command in flight "
            "at a time, hence queue_depth %s and nr_requests %s. That is the "
            "driver's design, not a misconfiguration. UAS would give real "
            "queueing, but the kernel blacklisted UAS for this Samsung "
            "controller and forcing it risks corruption."
            % (qd, out["nr_requests"]))
    elif link.get("driver") == "uas":
        notes.append("Bound to uas: SCSI command queueing is available, so "
                     "queue depth is worth looking at.")
    if link.get("at_capability") is False:
        notes.append("The link is below the device's own declared capability. "
                     "Try a different port and a different cable before "
                     "tuning anything - no cache setting recovers a 5-10x "
                     "transport loss.")
    elif link.get("at_capability") is True:
        notes.append("Nothing to fix at the transport layer. If this device "
                     "feels slow, it is latency, not link speed: at queue "
                     "depth %s each 4K read costs a full round trip." % qd)
    if link.get("upstream_mbps") and link.get("negotiated_mbps") and \
            link["upstream_mbps"] > link["negotiated_mbps"]:
        notes.append("The upstream port can do %d Mbps but the device only "
                     "negotiated %d - the port is not the limit here."
                     % (link["upstream_mbps"], link["negotiated_mbps"]))
    out["notes"] = notes
    return out


def _top_io(params):
    """Per-process I/O rates, sampled twice. An ACTION, on purpose.

    MEASURED: a full /proc scan for `io` costs 1.75 ms median here - 179 pids,
    39 readable, 140 EACCES. state() costs 1.9 ms and the registry sets the
    refresh interval to roughly cost x 2.2, so folding this in would take the
    panel from a 4.2 s refresh to 8.0 s and halve the update rate of the live
    bars. It runs on demand instead.

    /proc/<pid>/io is readable only for our own processes. For everything else
    the numbers are REPORTED AS null, never as 0 - a process we cannot see
    doing 40 MB/s is not a process doing nothing, and a zero there would send
    somebody hunting the wrong culprit.
    """
    try:
        gap = float(params.get("seconds", 0.6))
    except (TypeError, ValueError):
        gap = 0.6
    gap = max(0.2, min(2.0, gap))

    def snap():
        out, denied = {}, 0
        for pid in os.listdir("/proc"):
            if not pid.isdigit():
                continue
            try:
                with open("/proc/%s/io" % pid) as fh:
                    txt = fh.read()
            except OSError:
                denied += 1
                out[pid] = None
                continue
            d = {}
            for line in txt.splitlines():
                k, _, v = line.partition(":")
                try:
                    d[k] = int(v)
                except ValueError:
                    pass
            out[pid] = d
        return out, denied

    a, _ = snap()
    t0 = time.monotonic()
    time.sleep(gap)
    b, denied = snap()
    dt = time.monotonic() - t0 or gap

    rows = []
    for pid, cur in b.items():
        prev = a.get(pid)
        comm = _read("/proc/%s/comm" % pid) or "?"
        if cur is None:
            rows.append({"pid": int(pid), "comm": comm, "readable": False,
                         "read_bps": None, "write_bps": None,
                         "syscall_read_bps": None, "syscall_write_bps": None})
            continue
        if not isinstance(prev, dict):
            continue                       # appeared mid-window; no baseline
        def rate(k):
            if k not in cur or k not in prev:
                return None
            d = cur[k] - prev[k]
            return round(d / dt) if d >= 0 else None
        rows.append({
            "pid": int(pid), "comm": comm, "readable": True,
            "read_bps": rate("read_bytes"),      # actually fetched from a device
            "write_bps": rate("write_bytes"),
            "syscall_read_bps": rate("rchar"),   # includes page-cache hits
            "syscall_write_bps": rate("wchar"),
        })

    active = [r for r in rows if r["readable"] and
              ((r["read_bps"] or 0) + (r["write_bps"] or 0)) > 0]
    active.sort(key=lambda r: -((r["read_bps"] or 0) + (r["write_bps"] or 0)))
    return {
        "ok": True,
        "seconds": round(dt, 3),
        "processes": active[:15],
        "readable": sum(1 for r in rows if r["readable"]),
        "not_readable": denied,
        "detail": ("%d of %d processes belong to other users; /proc/<pid>/io is "
                   "EACCES for those and they are reported as null, not 0."
                   % (denied, len(rows))),
    }


def actions():
    return {
        "warm": _warm,
        "cool": _cool,
        "measure": _measure,
        "transport": _transport,
        "top_io": _top_io,
    }


# ---------------------------------------------------------------- demo/main

def _mb(v):
    return "--" if v is None else "%.1f MB" % (v / 1048576)


if __name__ == "__main__":
    s = state()
    time.sleep(1.0)
    t0 = time.perf_counter()
    s = state()
    cost = (time.perf_counter() - t0) * 1000

    print("root disk:", s["root_disk"], " (state() %.2f ms)" % cost)
    for d in s["devices"]:
        print("  %-6s %-22s %6.1f GB  rot=%s sched=%-12s nrq=%-4s qd=%-3s ra=%-5s %s" %
              (d["name"], d["model"][:22], d["size"] / 1e9, d["rotational"],
               d["scheduler"], d["nr_requests"], d["queue_depth"],
               d["read_ahead_kb"],
               ("USB %.0f Mbps %s" % (d["usb_mbps"], d["usb_driver"]))
               if d["usb_mbps"] else ""))
        if d["rates"]:
            print("         %s" % d["rates"])
        if d["queue_note"]:
            print("         note: %s" % d["queue_note"])
        lk = d["link"]
        print("         link: %s | capable %s (%s) | upstream %s | %s" % (
            lk.get("bus"), lk.get("capable_mbps"), lk.get("capability_source"),
            lk.get("upstream_mbps"), lk.get("transfer_mode")))
        print("         %s" % (lk.get("verdict") or "--"))

    print()
    for m in s["mounts"]:
        print("  %-12s %-10s %5.1f%% of %.1f GB  disk=%s%s" %
              (m["mount"], m["fs"], m["used_pct"], m["total"] / 1e9,
               m["disk"], "  [root stick]" if m["on_root_disk"] else ""))

    print("\nZRAM")
    for z in s["zram"]:
        print("  %s  %.1f GB %s  orig=%s compr=%s used=%s  ratio=%s%s" % (
            z["name"], z["disksize"] / 1e9, z["algorithm"],
            _mb(z["orig_data_size"]), _mb(z["compr_data_size"]),
            _mb(z["mem_used_total"]), z["ratio"],
            "" if z["ratio_meaningful"] else "  (not meaningful - almost empty)"))

    sw = s["swap"]
    print("SWAP  rule_ok=%s  %s" % (sw["rule_ok"], sw["detail"]))
    for e in sw["entries"]:
        print("  %-16s %-10s %6.2f GB  %4.1f%% used  prio=%d  disk=%s%s" % (
            e["name"], e["type"], e["size"] / 1e9, e["used_pct"], e["priority"],
            e["disk"], "  ON ROOT DISK" if e["on_root_disk"] else ""))
    zs = s["zswap"]
    print("ZSWAP available=%s enabled=%s conflict=%s\n  %s" % (
        zs["available"], zs.get("enabled"), zs["conflict"], zs["detail"]))

    c = s["cache"]
    print("\nPAGE CACHE / WRITEBACK")
    print("  Cached %s   Buffers %s   Dirty %s   Writeback %s   MemAvailable %s" % (
        _mb(c["cached"]), _mb(c["buffers"]), _mb(c["dirty"]),
        _mb(c["writeback"]), _mb(c["mem_available"])))
    v = s["vm"]
    print("  swappiness=%s dirty_ratio=%s dirty_background_ratio=%s "
          "vfs_cache_pressure=%s" % (v["swappiness"], v["dirty_ratio"],
                                     v["dirty_background_ratio"],
                                     v["vfs_cache_pressure"]))

    p = s["psi_io"]
    print("\nI/O PRESSURE (stalled, not merely busy)")
    if p.get("available"):
        for k in ("some", "full"):
            d = p.get(k, {})
            print("  %-5s avg10=%.2f avg60=%.2f avg300=%.2f total=%.0fs" % (
                k, d.get("avg10", 0), d.get("avg60", 0), d.get("avg300", 0),
                d.get("total", 0) / 1e6))
    else:
        print("  ", p.get("detail"))

    print("\nNEEDS ROOT (shown, never attempted)")
    for pr in s["privileged"]:
        print("  %-26s possible=%s  %s" % (pr["name"], pr["possible"], pr["reason"]))
