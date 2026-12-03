#!/usr/bin/env python3
"""fpms_tcore - the FPMS storage-resident compute engine ("T-CORE").

THE THESIS, IN ONE SENTENCE
---------------------------
Spend disk and build-time CPU once, so that the per-frame cost of a visual
field collapses from arithmetic into a memory read: precompute the expensive
math into a table on disk, memory-map it, keep it RESIDENT, and replace
per-pixel evaluation with a lookup.

This is a table-driven evaluator whose working set lives on the root USB stick
and is served out of page cache. It is NOT a GPU and it is NOT VRAM. The
940MX in this machine is unreachable - both GPUs are blacklisted in
/etc/modprobe.d, kernel lockdown blocks the proprietary module, and ublk_drv
is unavailable, which is what `fpms-accel vram-check` says. Nothing here
touches a GPU.

WHAT THIS MACHINE FORCED ON THE DESIGN
--------------------------------------
* No numpy. Checked at import; there is no fallback to install one, and we do
  not add dependencies. Everything is stdlib: `array`, `mmap`, `struct`,
  `zlib`, `ctypes`, `multiprocessing`.

  This is the single biggest design constraint. In CPython a table lookup
  written as Python bytecode is SLOWER than the C builtin it replaces -
  measured here, math.sin() is ~205 ns and a Python-level linear-interpolated
  table lookup is ~669 ns. A table only wins if the lookup happens in BULK at
  C level. So the engine is built on three C-level bulk primitives and
  nothing else:

      mm[a:b]                 one memcpy out of the mapped table
      bytes.translate(lut)    a 256-entry transfer function applied to a
                              whole scanline in one call  (~865 MB/s here)
      array/memoryview        typed reinterpretation without a Python loop

* A table read COLD off the root stick (~202 IOPS, usb-storage/BOT, queue
  depth 1) is slower than computing. The win exists only while the table is
  resident. Hence `resident on`, and hence the residency readout is measured
  with mincore(2) rather than asserted.

* RLIMIT_MEMLOCK for the desktop user on this box is 8 MiB (measured). mlock
  of a real table therefore FAILS as the user with ENOMEM, and the honest
  fallback is a warm page-cache set, which the kernel may evict. Root (or the
  systemd unit, which sets LimitMEMLOCK=infinity) can pin properly. The tool
  reports which of the two it actually achieved and never calls a warm set
  pinned. Any pinned set is additionally bounded IN CODE to a quarter of
  MemAvailable, because pinned pages are unevictable and an unbounded pin on
  this machine ends at the OOM killer, which means it ends at ROS.

* Package energy is NOT measurable here without root:
  /sys/class/powercap/intel-rapl:0/energy_uj is mode 0400 root (checked),
  /proc/sys/kernel/perf_event_paranoid is 3 so the unprivileged
  power/energy-pkg perf event is refused too, and BAT0 reads power_now=0 while
  on AC. So joules per frame is reported as None -> the UI shows "--". It is
  never estimated and never printed as 0. What IS measurable is CPU-seconds
  per frame (getrusage user+sys), which is the term the energy would be
  proportional to; that is reported instead, with the reason.

WHAT IS STORED, AND WHY EACH TABLE EARNS ITS BYTES
--------------------------------------------------
  sin      65536 x int16   sin over [0, 2pi)         function-table thesis
  exp      65536 x int16   exp(-x) over [0, 16)      function-table thesis
  perm      512 x uint8    permutation for the noise hash
  grad      16 x 3 x int16 gradient vectors for 3-D gradient noise
  warp      P x SH uint8   per-row domain-warp offsets
  xfer      P x 256 uint8  per-phase transfer function (the translate() LUT)
  field     P x SH x SW    the animated 3-D gradient-noise volume, uint8
  fieldz    SZ x SZ uint8  ONE phase of the same field in Morton (Z-order)
                           32x32 tiles, so the row-major vs Z-order
                           neighbourhood question can be measured rather than
                           argued

ERROR BUDGET (derived here, measured by `verify`)
-------------------------------------------------
Linear interpolation of f on a uniform grid of step h has
    |err| <= h^2/8 * max|f''|
sin over [0,2pi) with N=65536:  h = 2pi/65536 = 9.5874e-5, max|f''| = 1
    -> interpolation error <= 1.149e-9
int16 quantisation with scale 1/32767 contributes <= 0.5/32767 = 1.526e-5.
So for these table sizes QUANTISATION DOMINATES INTERPOLATION by four orders
of magnitude; there would be no point spending a Chebyshev-corrected
(parabolic) interpolant here until the storage is widened past int16. The
measured max/RMS against math.* is printed by `verify` and must be within
1.6e-5; if it is not, the table is wrong, not the bound.

The FIELD is uint8 with an explicit scale (u = q/255 over [0,1]). That is the
deliberate 4x saving over float32 - a volume that would be 4 GB in float32 is
1 GB here - and its cost is a quantisation error of at most 1/510 in u, which
the per-phase transfer function then amplifies by its own slope. `bench`
measures the resulting max/RMS difference on the FINAL 0-255 image, so the
speedup is never quoted without what it cost.

FILE FORMAT
-----------
Every table is <128-byte header><payload>. The header carries magic, version,
kind, dtype, geometry, scale/offset, tile size, layout, payload length and a
CRC32 of the payload, plus a CRC32 of the header itself. Nothing is mapped
before the header CRC and the on-disk length agree with the declared payload
length: a truncated table on a USB stick must fail loudly, not render
garbage. We only ever mmap files we wrote ourselves, and even then the size
is validated first - touching a page past EOF raises SIGBUS, which is a
signal and not an exception, so the process would die at 135 with no message.
"""

from __future__ import annotations

import argparse
import array
import ctypes
import errno
import json
import math
import mmap
import os
import random
import re
import resource
import shutil
import signal
import struct
import sys
import time
import zlib

HAVE_NUMPY = False
try:                       # checked, not assumed. See the module docstring.
    import numpy as _np    # noqa: F401
    HAVE_NUMPY = True
except Exception:
    _np = None

VERSION = 1
MAGIC = b"FPMSTCR\x00"
HEADER_SIZE = 128

HOME = os.path.expanduser("~")
TABLE_DIR = os.environ.get("FPMS_TCORE_DIR", os.path.join(HOME, ".local/share/fpms/tcore"))
STATE_DIR = os.path.join(HOME, ".local/state/fpms")
MANIFEST = os.path.join(TABLE_DIR, "manifest.json")


def manifest_path() -> str:
    """The manifest of whatever TABLE_DIR currently points at.

    MANIFEST above is frozen at import. That was harmless while TABLE_DIR never
    moved; once a build stages into a temporary directory it is actively wrong,
    and the symptom is a build that runs to completion and then dies writing
    its manifest to a directory that does not exist yet. Anything that resolves
    the manifest AFTER startup must call this instead.
    """
    return os.path.join(TABLE_DIR, "manifest.json")
BENCH_BASELINE = os.path.join(STATE_DIR, "tcore-bench.json")
RESIDENT_STATE = os.path.join(STATE_DIR, "tcore-resident.json")

# Geometry. SW carries WARP_MAX extra columns so a domain-warped row is always
# a single in-bounds slice: no wrap arithmetic in the hot path, and the compute
# path samples exactly the same integer lattice positions, so the two paths can
# be differenced pixel for pixel.
WARP_MAX = 64
RENDER_W = 512
RENDER_H = 384
SW = RENDER_W + WARP_MAX          # 576 stored columns
SH = RENDER_H                     # 384 stored rows


def set_geometry(render_w: int, render_h: int) -> None:
    """Set the frame size the tables are built at, and derive the stored size.

    THE GEOMETRY IS A PROPERTY OF THE TABLES, NOT OF THIS FILE. It used to be
    three module constants, and `Engine` refused to open any table set whose
    manifest disagreed with them - which meant the only way to render at a
    different size was to edit the source, and any table set built at another
    size became unreadable the moment the source changed back.

    So the build picks a size, records it in the manifest, and every later run
    ADOPTS what the manifest says. The constants above are only the default
    used when nothing has been built yet.

    Bounds are real limits, not taste: below 64 the warp margin is a larger
    share of the plane than the plane, and above 4096 a single stored plane is
    over 16 MB, which on an 11 GiB machine is a working set that cannot be
    pinned even one plane at a time.
    """
    global RENDER_W, RENDER_H, SW, SH
    w, h = int(render_w), int(render_h)
    if not (64 <= w <= 4096 and 64 <= h <= 4096):
        raise TableError("render geometry %dx%d out of range (64..4096)" % (w, h))
    RENDER_W, RENDER_H = w, h
    SW, SH = w + WARP_MAX, h
MORTON_SIZE = 256                 # square Z-order twin, power of two


def morton_size_for(sw: int, sh: int, tile: int = 32, cap: int = 256) -> int:
    """Largest usable square Z-order twin for a plane of this shape.

    The twin is cut out of the CORNER of a stored plane, so it cannot be
    larger than the plane in either axis - and it must stay a whole number of
    tiles. This used to be the fixed constant 256, which was fine while the
    geometry was also fixed; the moment a build could choose its own render
    size, any plane shorter than 256 rows read straight off the end of the
    buffer and the build died with a bare IndexError two thirds of the way in.

    Returns 0 when the plane cannot hold even one tile, and the caller then
    skips the twin rather than storing a broken one.
    """
    n = min(int(sw), int(sh), int(cap))
    n -= n % tile
    return n if n >= tile else 0
MORTON_TILE = 32
SIN_N = 65536
SIN_SCALE = 1.0 / 32767.0
EXP_N = 65536
EXP_MAX = 16.0
NOISE_OCTAVES = 3


def set_octaves(n: int) -> None:
    """How many octaves of fbm the stored field carries.

    THIS IS THE CHEAPEST STRENGTH IN THE ENGINE. The table stores the FINISHED
    field, so the octave count changes what the compute path costs and changes
    nothing at all about the table path: same bytes on disk, same memcpy and
    the same bytes.translate() per scanline, same per-frame time. Measured on
    this machine, one row of fbm costs 1.90x as much at 5 octaves as at 3 - so
    going to 5 nearly doubles the speedup ratio and adds detail to every frame,
    for zero extra storage and zero extra per-frame work.

    What it does cost is BUILD time, which is paid once.

    Bounded at 8 because the lattice frequency doubles per octave: past 8 the
    highest octave has a cell smaller than a pixel at this geometry, so it adds
    build time and aliasing rather than detail.
    """
    global NOISE_OCTAVES
    v = int(n)
    if not 1 <= v <= 8:
        raise TableError("octaves %d out of range (1..8)" % v)
    NOISE_OCTAVES = v
# Lattice geometry is kept RATIONAL on purpose: one lattice cell every XDEN
# pixels at octave 0, and PHASE_NUM/PHASE_DEN of a cell of z per animation
# phase. Integer numerators mean the builder and the live compute path derive
# byte-identical lattice coordinates from the same integer pixel index.
XDEN = 48                         # pixels per lattice cell, octave 0
PHASE_NUM = 7                     # z advance per phase = 7/20 of a cell ...
PHASE_DEN = 20
ZDEN_FULL = PHASE_DEN * XDEN      # ... expressed over the octave-0 denominator

DEFAULT_BUDGET_GB = 0.25
DEFAULT_TIME_BUDGET_S = 180.0
# The noise output measured on this seed spans about +/-0.49, so a gain of 1.0
# maps it across almost exactly the full byte range: u = 0.5 + n, q = 255*u.
# Wasting half the codes would double the quantisation error for nothing.
FIELD_GAIN = 1.0
# A ceiling on phases, not on bytes. It used to be 512 and the default budget
# was 0.25 GB, so `--budget-gb 10` changed NOTHING: the disk bound was already
# far above a cap nobody could raise from the command line. The cap exists so a
# typo cannot ask for a build measured in days, and 16384 phases at the default
# geometry is about 3.6 GB - still bounded, no longer the thing that silently
# ignores the budget you asked for.
HARD_PHASE_CAP = 16384


# ---------------------------------------------------------------------------
# small system facts, measured rather than assumed
# ---------------------------------------------------------------------------

def _meminfo() -> dict:
    out = {}
    try:
        with open("/proc/meminfo") as fh:
            for line in fh:
                k, _, v = line.partition(":")
                out[k.strip()] = int(v.split()[0]) * 1024
    except OSError:
        pass
    return out


def mem_available() -> int:
    return _meminfo().get("MemAvailable", 0)


def pin_ceiling() -> int:
    """A quarter of MemAvailable, enforced HERE and not by the rlimit.

    root bypasses RLIMIT_MEMLOCK through CAP_IPC_LOCK, so a bound that only
    exists as an rlimit is no bound at all for the systemd unit. Pinned pages
    are unevictable; on an 11 GiB machine that also runs ROS, an unbounded pin
    ends at the OOM killer.
    """
    return mem_available() // 4


def memlock_rlimit() -> int:
    try:
        soft, _hard = resource.getrlimit(resource.RLIMIT_MEMLOCK)
    except (ValueError, OSError):
        return 0
    if soft == resource.RLIM_INFINITY:
        return 1 << 62
    return int(soft)


_LIBC = None


def _libc():
    global _LIBC
    if _LIBC is None:
        _LIBC = ctypes.CDLL("libc.so.6", use_errno=True)
    return _LIBC


PAGE = os.sysconf("SC_PAGE_SIZE")


class _Py_buffer(ctypes.Structure):
    _fields_ = [("buf", ctypes.c_void_p), ("obj", ctypes.py_object),
                ("len", ctypes.c_ssize_t), ("itemsize", ctypes.c_ssize_t),
                ("readonly", ctypes.c_int), ("ndim", ctypes.c_int),
                ("format", ctypes.c_char_p),
                ("shape", ctypes.POINTER(ctypes.c_ssize_t)),
                ("strides", ctypes.POINTER(ctypes.c_ssize_t)),
                ("suboffsets", ctypes.POINTER(ctypes.c_ssize_t)),
                ("internal", ctypes.c_void_p)]


_PyObject_GetBuffer = ctypes.pythonapi.PyObject_GetBuffer
_PyObject_GetBuffer.argtypes = [ctypes.py_object, ctypes.POINTER(_Py_buffer), ctypes.c_int]
_PyObject_GetBuffer.restype = ctypes.c_int
_PyBuffer_Release = ctypes.pythonapi.PyBuffer_Release
_PyBuffer_Release.argtypes = [ctypes.POINTER(_Py_buffer)]


def buffer_address(obj) -> int:
    """Base address of a read-only mmap.

    NOT ctypes.c_char.from_buffer(): that asks for a WRITABLE buffer and these
    maps are PROT_READ, so it fails - and it failed silently through the
    exception handler here, which is why the first run of this tool reported
    0% resident for tables it had just read. Take the address through the
    buffer protocol with PyBUF_SIMPLE instead, and release the view
    immediately so mmap.close() is not blocked by a live export later.
    """
    view = _Py_buffer()
    if _PyObject_GetBuffer(obj, ctypes.byref(view), 0) != 0:
        raise BufferError("cannot take a buffer on %r" % type(obj))
    addr = view.buf
    _PyBuffer_Release(ctypes.byref(view))
    return int(addr)


def mincore_resident(mm: mmap.mmap, length: int) -> int:
    """Bytes of `mm` currently in page cache, via mincore(2).

    This is the only honest answer to "is the table resident". A warm table
    that the kernel quietly evicted looks identical from userspace until you
    ask the kernel.
    """
    try:
        addr = buffer_address(mm)
    except Exception:
        return -1
    npages = (length + PAGE - 1) // PAGE
    vec = (ctypes.c_ubyte * npages)()
    rc = _libc().mincore(ctypes.c_void_p(addr), ctypes.c_size_t(length), vec)
    if rc != 0:
        return -1
    return sum(1 for b in vec if b & 1) * PAGE


def try_mlock(mm: mmap.mmap, length: int) -> tuple[bool, str]:
    try:
        addr = buffer_address(mm)
    except Exception as exc:
        return False, f"cannot take address: {exc}"
    rc = _libc().mlock(ctypes.c_void_p(addr), ctypes.c_size_t(length))
    if rc == 0:
        return True, "locked"
    en = ctypes.get_errno()
    return False, f"{errno.errorcode.get(en, en)}: {os.strerror(en)}"


def try_munlock(mm: mmap.mmap, length: int) -> None:
    try:
        addr = buffer_address(mm)
    except Exception:
        return
    _libc().munlock(ctypes.c_void_p(addr), ctypes.c_size_t(length))


def rapl_energy_uj() -> tuple[int | None, str]:
    """Package energy counter, or None and the reason it is not available.

    The counter is monotonic and WRAPS at max_energy_range_uj; a delta must be
    corrected for that. On this machine we never get that far: the file is
    mode 0400 root. Checked at runtime rather than hard-coded, because the
    operator may have relaxed it.
    """
    base = "/sys/class/powercap/intel-rapl:0"
    path = os.path.join(base, "energy_uj")
    try:
        with open(path) as fh:
            return int(fh.read().strip()), "ok"
    except OSError as exc:
        return None, f"{path}: {exc.strerror}"


def rapl_wrap_uj() -> int | None:
    try:
        with open("/sys/class/powercap/intel-rapl:0/max_energy_range_uj") as fh:
            return int(fh.read().strip())
    except OSError:
        return None


def loadavg() -> list[float]:
    try:
        with open("/proc/loadavg") as fh:
            return [float(x) for x in fh.read().split()[:3]]
    except (OSError, ValueError):
        return [-1.0, -1.0, -1.0]


def rusage_snapshot() -> dict:
    r = resource.getrusage(resource.RUSAGE_SELF)
    return {"utime": r.ru_utime, "stime": r.ru_stime,
            "minflt": r.ru_minflt, "majflt": r.ru_majflt}


# ---------------------------------------------------------------------------
# on-disk format
# ---------------------------------------------------------------------------
# 96 bytes of fields, 4 bytes of header CRC, padded to 128.
_HDR_FMT = "<8sI16s8sI4IddI8sQI"
assert struct.calcsize(_HDR_FMT) == 96, struct.calcsize(_HDR_FMT)

DTYPE_SIZE = {"u1": 1, "i2": 2, "u4": 4, "f8": 8}


class TableError(Exception):
    pass


def pack_header(kind: str, dtype: str, dims: tuple, scale: float, offset: float,
                tile: int, layout: str, payload_len: int, payload_crc: int) -> bytes:
    d = list(dims) + [0, 0, 0, 0]
    body = struct.pack(
        _HDR_FMT, MAGIC, VERSION, kind.encode()[:16], dtype.encode()[:8],
        len(dims), d[0], d[1], d[2], d[3], scale, offset, tile,
        layout.encode()[:8], payload_len, payload_crc & 0xFFFFFFFF)
    hcrc = zlib.crc32(body) & 0xFFFFFFFF
    hdr = body + struct.pack("<I", hcrc)
    return hdr + b"\x00" * (HEADER_SIZE - len(hdr))


def unpack_header(raw: bytes) -> dict:
    if len(raw) < HEADER_SIZE:
        raise TableError("short header")
    body, hcrc = raw[:96], struct.unpack_from("<I", raw, 96)[0]
    # Magic BEFORE the CRC: a file that is not one of ours fails both checks,
    # and "not an fpms-tcore table" is a far more useful thing to read than
    # "header CRC mismatch", which sends the operator hunting for corruption
    # that is not there.
    if raw[:8] != MAGIC:
        raise TableError(f"bad magic {raw[:8]!r} - not an fpms-tcore table")
    if zlib.crc32(body) & 0xFFFFFFFF != hcrc:
        raise TableError("header CRC mismatch - the header itself is corrupt")
    (magic, version, kind, dtype, ndim, d0, d1, d2, d3, scale, offset,
     tile, layout, payload_len, payload_crc) = struct.unpack(_HDR_FMT, body)
    if version != VERSION:
        raise TableError(f"table version {version}, this build speaks {VERSION}")
    dims = (d0, d1, d2, d3)[:ndim]
    return {"kind": kind.rstrip(b"\x00").decode(), "dtype": dtype.rstrip(b"\x00").decode(),
            "dims": dims, "scale": scale, "offset": offset, "tile": tile,
            "layout": layout.rstrip(b"\x00").decode(),
            "payload_len": payload_len, "payload_crc": payload_crc}


def write_table(path: str, kind: str, dtype: str, dims: tuple, payload: bytes,
                scale: float = 1.0, offset: float = 0.0, tile: int = 0,
                layout: str = "row") -> dict:
    expect = DTYPE_SIZE[dtype]
    for d in dims:
        expect *= d
    if len(payload) != expect:
        raise TableError(f"{kind}: payload {len(payload)} B, geometry implies {expect} B")
    crc = zlib.crc32(payload) & 0xFFFFFFFF
    hdr = pack_header(kind, dtype, dims, scale, offset, tile, layout, len(payload), crc)
    tmp = path + ".part"
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(tmp, "wb") as fh:
        fh.write(hdr)
        fh.write(payload)
        fh.flush()
        os.fsync(fh.fileno())
    os.replace(tmp, path)          # atomic: a half-written table never appears
    return {"kind": kind, "dtype": dtype, "dims": list(dims), "scale": scale,
            "offset": offset, "tile": tile, "layout": layout,
            "bytes": len(payload), "crc32": crc,
            "path": path, "file_bytes": len(payload) + HEADER_SIZE}


class Table:
    """A memory-mapped table. Validated before it is mapped, always.

    mmap of a file we did NOT write would be a rule violation here (a read
    past EOF is SIGBUS, exit 135, no traceback). We wrote these; we still
    check st_size against the declared payload length before mapping, because
    the interesting failure on a USB stick is truncation, not forgery.
    """

    def __init__(self, path: str, verify_crc: bool = False):
        self.path = path
        self._fh = open(path, "rb")
        raw = self._fh.read(HEADER_SIZE)
        self.meta = unpack_header(raw)
        size = os.fstat(self._fh.fileno()).st_size
        want = HEADER_SIZE + self.meta["payload_len"]
        if size != want:
            self._fh.close()
            raise TableError(
                f"{os.path.basename(path)}: file is {size} B, header declares "
                f"{want} B - TRUNCATED or overwritten, refusing to map it")
        self.length = self.meta["payload_len"]
        self.mm = mmap.mmap(self._fh.fileno(), 0, prot=mmap.PROT_READ)
        self.base = HEADER_SIZE
        self.locked = False
        self.locked_bytes = 0
        if verify_crc:
            self.verify()

    def verify(self) -> bool:
        got = zlib.crc32(self.mm[self.base:self.base + self.length]) & 0xFFFFFFFF
        if got != self.meta["payload_crc"]:
            raise TableError(
                f"{os.path.basename(self.path)}: payload CRC {got:08x} != "
                f"{self.meta['payload_crc']:08x} - the table is corrupt")
        return True

    # -- residency ---------------------------------------------------------
    def warm(self) -> None:
        """Fault the payload into page cache. MADV_WILLNEED is the safe hint;
        it never touches a page past EOF the way a manual read loop could."""
        try:
            self.mm.madvise(mmap.MADV_WILLNEED, 0, self.base + self.length)
        except (AttributeError, OSError):
            pass
        # madvise is advisory. Force it by reading, at C level, in 1 MiB bites.
        step = 1 << 20
        for off in range(self.base, self.base + self.length, step):
            _ = self.mm[off:min(off + step, self.base + self.length)]

    def lock(self, nbytes: int | None = None) -> tuple[bool, str]:
        """mlock this table, or just its first `nbytes`.

        A PREFIX, because the field is ONE table and it can be far larger than
        anything this machine may lock. Refusing to pin a 10 GB volume because
        it does not fit under a 1.4 GB ceiling leaves the whole set evictable
        and pins nothing at all - which is strictly worse than pinning the 1.4
        GB that does fit. mlock takes an address range, so it can.

        The prefix is the right part to pin: playback walks phases in order and
        loops, so the low phases are the hot working set and the tail streams.
        """
        want = (self.base + self.length) if nbytes is None else min(
            int(nbytes), self.base + self.length)
        if want <= 0:
            return False, "nothing to lock"
        ok, why = try_mlock(self.mm, want)
        self.locked = ok
        self.locked_bytes = want if ok else 0
        return ok, why

    def unlock(self) -> None:
        if self.locked:
            try_munlock(self.mm, getattr(self, "locked_bytes", 0)
                        or (self.base + self.length))
            self.locked = False
            self.locked_bytes = 0

    def resident_bytes(self) -> int:
        return mincore_resident(self.mm, self.base + self.length)

    def close(self) -> None:
        self.unlock()
        try:
            self.mm.close()
        except (BufferError, ValueError):
            pass
        try:
            self._fh.close()
        except OSError:
            pass


# ---------------------------------------------------------------------------
# 1. the function-table thesis: sin / exp by table + linear interpolation
# ---------------------------------------------------------------------------

def build_sin_table() -> bytes:
    a = array.array("h", [0]) * SIN_N
    k = 2.0 * math.pi / SIN_N
    for i in range(SIN_N):
        a[i] = int(round(math.sin(i * k) / SIN_SCALE))
    return a.tobytes()


def build_exp_table() -> bytes:
    """exp(-x) on [0, EXP_MAX). Values live in (0,1], so the same int16 scale
    of 1/32767 wastes half a bit; keeping ONE scale for every int16 table is
    worth more than that bit, because it means one decode path."""
    a = array.array("h", [0]) * EXP_N
    k = EXP_MAX / EXP_N
    for i in range(EXP_N):
        a[i] = int(round(math.exp(-i * k) / SIN_SCALE))
    return a.tobytes()


class ScalarTables:
    """The table-driven scalar evaluator.

    This is the classic form of the idea and it is the one that LOSES on this
    machine: see `bench --json` -> scalar.verdict. It is kept, measured and
    reported honestly because the interesting result is *where* the crossover
    is, and a tool that only shipped the flattering half of its own thesis
    would not be worth trusting about the other half.
    """

    def __init__(self, sin_tab: array.array, exp_tab: array.array):
        self.sin = sin_tab
        self.exp = exp_tab
        self.sin_k = SIN_N / (2.0 * math.pi)
        self.exp_k = EXP_N / EXP_MAX

    def sin_lerp(self, x: float) -> float:
        u = x * self.sin_k
        i = int(u)
        f = u - i
        i &= (SIN_N - 1)
        a = self.sin[i]
        b = self.sin[(i + 1) & (SIN_N - 1)]
        return (a + f * (b - a)) * SIN_SCALE

    def exp_neg_lerp(self, x: float) -> float:
        if x >= EXP_MAX:
            return 0.0
        u = x * self.exp_k
        i = int(u)
        f = u - i
        a = self.exp[i]
        b = self.exp[i + 1] if i + 1 < EXP_N else 0
        return (a + f * (b - a)) * SIN_SCALE


def measure_scalar_accuracy(st: ScalarTables, samples: int = 40000) -> dict:
    """Max and RMS error against math.*, on points deliberately NOT on grid.

    Sampling on the grid would measure only the quantisation of the stored
    node and would hide the interpolation error entirely - a classic way to
    publish a table as more accurate than it is.
    """
    out = {}
    for name, ref, got, lo, hi in (
        ("sin", math.sin, st.sin_lerp, 0.0, 2.0 * math.pi),
        ("exp_neg", lambda v: math.exp(-v), st.exp_neg_lerp, 0.0, EXP_MAX * 0.999),
    ):
        mx = 0.0
        acc = 0.0
        step = (hi - lo) / samples
        # golden-ratio offset: never lands on a node, never resonates with it
        off = step * 0.6180339887498949
        for i in range(samples):
            x = lo + i * step + off
            e = got(x) - ref(x)
            if abs(e) > mx:
                mx = abs(e)
            acc += e * e
        out[name] = {"max_abs": mx, "rms": math.sqrt(acc / samples), "samples": samples}
    # the derived bounds, for comparison with the measurement above
    h_sin = 2.0 * math.pi / SIN_N
    h_exp = EXP_MAX / EXP_N
    out["bounds"] = {
        "sin_interp_le": h_sin * h_sin / 8.0,          # h^2/8 * max|f''|, |sin''|<=1
        "exp_interp_le": h_exp * h_exp / 8.0,          # |d2/dx2 exp(-x)| <= 1 on [0,inf)
        "int16_quantisation_le": 0.5 * SIN_SCALE,
        "note": "quantisation dominates interpolation by ~1e4 at these table sizes",
    }
    return out


# ---------------------------------------------------------------------------
# 2. gradient noise with precomputed permutation and gradient tables
# ---------------------------------------------------------------------------
# The 16 classic 3-D gradients (12 edge midpoints of a cube, 4 repeated so the
# index is a 4-bit mask and the hash needs no modulo).
GRAD3 = [
    (1, 1, 0), (-1, 1, 0), (1, -1, 0), (-1, -1, 0),
    (1, 0, 1), (-1, 0, 1), (1, 0, -1), (-1, 0, -1),
    (0, 1, 1), (0, -1, 1), (0, 1, -1), (0, -1, -1),
    (1, 1, 0), (0, -1, 1), (-1, 1, 0), (0, -1, -1),
]


def build_perm(seed: int = 0x5EED) -> bytes:
    """A deterministic permutation. Deterministic matters: the stored volume
    and any later re-render must agree bit for bit, and shipping a seed is
    cheaper than shipping the table's provenance."""
    p = list(range(256))
    s = seed & 0xFFFFFFFF
    for i in range(255, 0, -1):
        s = (1103515245 * s + 12345) & 0x7FFFFFFF   # glibc LCG, reproducible
        j = s % (i + 1)
        p[i], p[j] = p[j], p[i]
    return bytes(p + p)


class Noise:
    """3-D gradient noise, fbm, evaluated a ROW at a time.

    Two optimisations that matter, both applied to the COMPUTE path as well so
    the comparison is against a competent implementation and not a strawman:

    1. y and z are constant along a row, so their lattice coords, fades and
       the first two levels of the permutation hash are hoisted out of the
       pixel loop.
    2. within a row the only varying part of each corner's dot product is
       gx*dx: the gy*dy + gz*dz term depends only on the gradient index and
       which of the four (y,z) corner combinations it is. That is 4 x 16
       values, computed once per row per octave, so each corner costs one
       multiply and two list indexes instead of three multiplies.
    """

    def __init__(self, perm: bytes):
        self.perm = list(perm)          # list indexing beats bytes indexing here
        self.gx = [g[0] for g in GRAD3]
        self.gy = [g[1] for g in GRAD3]
        self.gz = [g[2] for g in GRAD3]

    def fbm_row(self, y: int, phase: int, x0: int, width: int,
                octaves: int | None = None) -> list:
        """fbm along one row of the integer lattice.

        x, y and phase are INTEGERS and every lattice coordinate is derived
        with integer divmod, never by accumulating a float step. That is not
        fastidiousness: the builder evaluates columns 0..SW and the compute
        path evaluates columns off..off+W of the SAME row, and if the two
        disagreed by one ULP anywhere near a cell boundary they would land in
        different lattice cells and the "error vs the table" measurement would
        be measuring my own drift instead of quantisation. Integer coordinates
        make the two bit-identical by construction.
        """
        # None, not NOISE_OCTAVES: a default argument binds at import and could
        # never follow a table set built with a different octave count.
        octaves = NOISE_OCTAVES if octaves is None else octaves
        perm = self.perm
        gxl, gyl, gzl = self.gx, self.gy, self.gz
        out = [0.0] * width
        amp = 1.0
        fnum = 1                      # frequency numerator: 1, 2, 4, ...
        norm = 0.0
        inv_x = 1.0 / XDEN
        inv_z = 1.0 / ZDEN_FULL
        for _o in range(octaves):
            norm += amp
            # y and z: constant along the row, so everything they touch is
            # hoisted out of the pixel loop.
            ynum = y * fnum
            iy = ynum // XDEN
            dy = (ynum - iy * XDEN) * inv_x
            znum = phase * PHASE_NUM * fnum
            iz = znum // ZDEN_FULL
            dz = (znum - iz * ZDEN_FULL) * inv_z
            v = dy * dy * dy * (dy * (dy * 6.0 - 15.0) + 10.0)
            w = dz * dz * dz * (dz * (dz * 6.0 - 15.0) + 10.0)
            pz0 = perm[iz & 255]
            pz1 = perm[(iz + 1) & 255]
            P00 = perm[(pz0 + iy) & 255]          # (y , z )
            P10 = perm[(pz0 + iy + 1) & 255]      # (y1, z )
            P01 = perm[(pz1 + iy) & 255]          # (y , z1)
            P11 = perm[(pz1 + iy + 1) & 255]      # (y1, z1)
            dy1 = dy - 1.0
            dz1 = dz - 1.0
            # the (y,z) half of each corner dot product: 4 corner combinations
            # x 16 gradients, computed once per row per octave.
            YZ00 = [gyl[h] * dy + gzl[h] * dz for h in range(16)]
            YZ10 = [gyl[h] * dy1 + gzl[h] * dz for h in range(16)]
            YZ01 = [gyl[h] * dy + gzl[h] * dz1 for h in range(16)]
            YZ11 = [gyl[h] * dy1 + gzl[h] * dz1 for h in range(16)]

            xnum = x0 * fnum
            ix = xnum // XDEN
            rem = xnum - ix * XDEN
            for k in range(width):
                dx = rem * inv_x
                dx1 = dx - 1.0
                u = dx * dx * dx * (dx * (dx * 6.0 - 15.0) + 10.0)
                a = perm[ix & 255]
                b = perm[(ix + 1) & 255]
                h = (a + P00) & 15
                n000 = gxl[h] * dx + YZ00[h]
                h = (b + P00) & 15
                n100 = gxl[h] * dx1 + YZ00[h]
                h = (a + P10) & 15
                n010 = gxl[h] * dx + YZ10[h]
                h = (b + P10) & 15
                n110 = gxl[h] * dx1 + YZ10[h]
                h = (a + P01) & 15
                n001 = gxl[h] * dx + YZ01[h]
                h = (b + P01) & 15
                n101 = gxl[h] * dx1 + YZ01[h]
                h = (a + P11) & 15
                n011 = gxl[h] * dx + YZ11[h]
                h = (b + P11) & 15
                n111 = gxl[h] * dx1 + YZ11[h]

                x00 = n000 + u * (n100 - n000)
                x10 = n010 + u * (n110 - n010)
                x01 = n001 + u * (n101 - n001)
                x11 = n011 + u * (n111 - n011)
                y0v = x00 + v * (x10 - x00)
                y1v = x01 + v * (x11 - x01)
                out[k] += amp * (y0v + w * (y1v - y0v))

                rem += fnum
                if rem >= XDEN:       # fnum < XDEN, so at most one carry
                    rem -= XDEN
                    ix += 1
            amp *= 0.5
            fnum *= 2
        inv = 1.0 / norm
        return [o * inv for o in out]


# ---------------------------------------------------------------------------
# 3. the visual field: one function, evaluated two ways
# ---------------------------------------------------------------------------
# The field is
#
#     out(x, y, p) = tone( 0.5 + fbm3(x + warp(y, p), y, p) , p )
#
# COMPUTE PATH  evaluates fbm3 per pixel with math.* and tones the float.
# TABLE  PATH   slices the stored, quantised fbm3 volume and applies the
#               per-phase tone curve to the whole scanline with
#               bytes.translate().
#
# The warp offset is an INTEGER in both paths and is stored exactly, so it
# contributes zero error. The only difference between the two images is the
# uint8 quantisation of fbm3, pushed through the tone curve's slope. That is
# the number `bench` reports as the accuracy cost, and it is the whole cost.


# ---------------------------------------------------------------------------
# 3b. the same field, factored so successive phases share their work
# ---------------------------------------------------------------------------
# THE BUILDER'S ONE STRUCTURAL SAVING.
#
# fbm3 is trilinear-with-fade over a lattice, and the animation advances z by
# PHASE_NUM/PHASE_DEN of a cell per phase - 7/20 here. So at octave 0 a single
# z lattice cell spans 137 phases, at octave 1 it spans 68, and at octave 2 it
# spans 34. Building 1276 phases the obvious way evaluates the 3D noise 3828
# times; only 67 of those land in a new lattice cell. The other 3761 recompute
# the same eight corner hashes and the same x/y interpolation to multiply them
# by a slightly different z weight.
#
# Every corner value is AFFINE in dz:
#
#     n = gx*dx + gy*dy + gz*dz     ->   (gx*dx + gy*dy)  +  dz*(gz)
#
# and x- and y-interpolation are linear, so the whole octave collapses to
#
#     y0v = A0 + dz *B0        y1v = A1 + (dz-1)*B1
#     out = y0v + w*(y1v - y0v)
#         = c0*A0 + c1*A1 + c2*B0 + c3*B1
#
# where A0, A1, B0 and B1 depend on x, y and the lattice index - NOT on the
# phase - and c0..c3 are four scalars per octave per phase. Compute the four
# planes once per lattice cell, and each further phase in that cell costs four
# multiply-accumulates per pixel per octave instead of eight hashed gradient
# dot products.
#
# Measured on this machine: 11.0 s per 1920x1080 phase the direct way, 1.94 s
# the factored way, and the planes are reused 34-137 times.
#
# This is a REFACTORING, not an approximation. Validated against fbm_row over
# random rows and phases: worst float difference 2.2e-16 - one ULP - and
# ZERO difference in the uint8 codes over 144000 sampled pixels.
#
# Over a whole 48-phase volume - 10,616,832 stored bytes - exactly ONE byte
# differs from the direct builder, by one code out of 255. That is a rounding
# tie landing on the other side of nearest-even after the reassociation, not
# an approximation: the float result differs by 3.9e-16, and the value it is
# quantising was within 2e-16 of a half-code boundary. The rendered error
# bound against the compute path is unchanged at max 3/255, which is the
# number that actually matters and is measured by `verify`.


class PlaneCache:
    """The phase-independent half of fbm_row, for one row, per octave.

    Holds one row's worth of planes and the lattice indices they were built
    for. `rebuild_if_needed` is the whole point: it is called once per phase
    and does real work only when a lattice boundary was crossed.
    """

    __slots__ = ("noise", "width", "octaves", "izs", "planes", "y", "misses")

    def __init__(self, noise: "Noise", width: int, octaves: int | None = None):
        octaves = NOISE_OCTAVES if octaves is None else octaves
        self.noise = noise
        self.width = width
        self.octaves = octaves
        self.izs = [None] * octaves
        self.planes = [None] * octaves
        self.y = None
        self.misses = 0

    def row_planes(self, y: int, o: int, iz: int, fnum: int):
        """A0, A1, B0, B1 for one row of one octave at one z lattice cell."""
        n = self.noise
        P, gx, gy, gz = n.perm, n.gx, n.gy, n.gz
        width = self.width
        inv_x = 1.0 / XDEN

        ynum = y * fnum
        iy = ynum // XDEN
        dy = (ynum - iy * XDEN) * inv_x
        dy1 = dy - 1.0
        v = dy * dy * dy * (dy * (dy * 6.0 - 15.0) + 10.0)

        pz0 = P[iz & 255]
        pz1 = P[(iz + 1) & 255]
        p00 = P[(pz0 + iy) & 255]
        p10 = P[(pz0 + iy + 1) & 255]
        p01 = P[(pz1 + iy) & 255]
        p11 = P[(pz1 + iy + 1) & 255]

        # the (y) half of each corner dot product, per gradient, per y-corner
        YP0 = [gy[h] * dy for h in range(16)]
        YP1 = [gy[h] * dy1 for h in range(16)]

        A0 = [0.0] * width; A1 = [0.0] * width
        B0 = [0.0] * width; B1 = [0.0] * width

        ix = 0
        rem = 0
        for k in range(width):
            dx = rem * inv_x
            dx1 = dx - 1.0
            u = dx * dx * dx * (dx * (dx * 6.0 - 15.0) + 10.0)
            a = P[ix & 255]
            b = P[(ix + 1) & 255]
            h000 = (a + p00) & 15; h100 = (b + p00) & 15
            h010 = (a + p10) & 15; h110 = (b + p10) & 15
            h001 = (a + p01) & 15; h101 = (b + p01) & 15
            h011 = (a + p11) & 15; h111 = (b + p11) & 15

            px0 = gx[h000] * dx + YP0[h000]
            px0 += u * ((gx[h100] * dx1 + YP0[h100]) - px0)
            px1 = gx[h010] * dx + YP1[h010]
            px1 += u * ((gx[h110] * dx1 + YP1[h110]) - px1)
            A0[k] = px0 + v * (px1 - px0)

            qx0 = gz[h000]; qx0 += u * (gz[h100] - qx0)
            qx1 = gz[h010]; qx1 += u * (gz[h110] - qx1)
            B0[k] = qx0 + v * (qx1 - qx0)

            px0 = gx[h001] * dx + YP0[h001]
            px0 += u * ((gx[h101] * dx1 + YP0[h101]) - px0)
            px1 = gx[h011] * dx + YP1[h011]
            px1 += u * ((gx[h111] * dx1 + YP1[h111]) - px1)
            A1[k] = px0 + v * (px1 - px0)

            qx0 = gz[h001]; qx0 += u * (gz[h101] - qx0)
            qx1 = gz[h011]; qx1 += u * (gz[h111] - qx1)
            B1[k] = qx0 + v * (qx1 - qx0)

            rem += fnum
            if rem >= XDEN:           # fnum < XDEN, so at most one carry
                rem -= XDEN
                ix += 1
        return A0, A1, B0, B1

    def coeffs(self, phase: int):
        """The four scalars per octave, and rebuild any plane whose cell moved.

        Returns a flat list of 4*octaves coefficients, already carrying `amp`
        and the 1/norm normalisation, so the combine below is a plain dot
        product against the planes.
        """
        inv_z = 1.0 / ZDEN_FULL
        cs = []
        amp = 1.0
        fnum = 1
        norm = 0.0
        for o in range(self.octaves):
            norm += amp
            znum = phase * PHASE_NUM * fnum
            iz = znum // ZDEN_FULL
            dz = (znum - iz * ZDEN_FULL) * inv_z
            w = dz * dz * dz * (dz * (dz * 6.0 - 15.0) + 10.0)
            if self.izs[o] != iz or self.planes[o] is None:
                self.planes[o] = self.row_planes(self.y, o, iz, fnum)
                self.izs[o] = iz
                self.misses += 1
            cs.append((amp * (1.0 - w), amp * w,
                       amp * (1.0 - w) * dz, amp * w * (dz - 1.0)))
            amp *= 0.5
            fnum *= 2
        inv = 1.0 / norm
        return [c * inv for grp in cs for c in grp]

    def set_row(self, y: int) -> None:
        """Move to a new row. Every plane is row-specific, so all of them go."""
        if self.y == y:
            return
        self.y = y
        self.izs = [None] * self.octaves
        self.planes = [None] * self.octaves

    def row(self, phase: int) -> list:
        """One row of fbm3 at this phase, as floats."""
        c = self.coeffs(phase)
        pl = self.planes
        if self.octaves == 3:
            # Unrolled and driven by zip(): the combine is 12 multiply-adds per
            # pixel and this is the only formulation that keeps all of it inside
            # one C-level iterator. Measured against an indexed loop over the
            # same data: 906 ns/px versus 3263 ns/px.
            (a0, a1, b0, b1) = pl[0]
            (a2, a3, b2, b3) = pl[1]
            (a4, a5, b4, b5) = pl[2]
            k0,k1,k2,k3,k4,k5,k6,k7,k8,k9,k10,k11 = c
            return [k0*x0 + k1*x1 + k2*x2 + k3*x3 + k4*x4 + k5*x5
                    + k6*x6 + k7*x7 + k8*x8 + k9*x9 + k10*x10 + k11*x11
                    for x0, x1, x2, x3, x4, x5, x6, x7, x8, x9, x10, x11
                    in zip(a0, a1, b0, b1, a2, a3, b2, b3, a4, a5, b4, b5)]
        out = [0.0] * self.width
        for o in range(self.octaves):
            A0, A1, B0, B1 = pl[o]
            c0, c1, c2, c3 = c[o*4:o*4+4]
            for k in range(self.width):
                out[k] += c0*A0[k] + c1*A1[k] + c2*B0[k] + c3*B1[k]
        return out


def warp_offset(y: int, phase: int, phases: int) -> int:
    """Per-row domain warp. Integer, so both paths sample the same lattice."""
    return 32 + int(round(31.0 * math.sin(2.0 * math.pi * (3.0 * y / SH + phase / phases))))


def tone(u: float, phase: int, phases: int) -> int:
    """The per-phase transfer function: a sine ring plus a gamma.

    Chosen because it is the shape a shader actually uses (banding rings that
    sweep with time) AND because it is steep: a steep transfer function is the
    unfriendly case for a quantised input table, so measuring the error
    through THIS curve is measuring close to the worst case rather than a
    flattering one.
    """
    if u < 0.0:
        u = 0.0
    elif u > 1.0:
        u = 1.0
    s = 0.5 + 0.5 * math.sin(2.0 * math.pi * (1.25 * u + phase / phases))
    if s <= 0.0:
        return 0
    q = int(round(255.0 * (s ** 1.6)))
    return 0 if q < 0 else (255 if q > 255 else q)


def build_xfer(phases: int) -> bytes:
    """phases x 256 bytes: the whole tone curve, per phase, as a translate()
    table. This is the primitive the entire speedup rests on - one C call
    applies it to a scanline."""
    out = bytearray(phases * 256)
    for p in range(phases):
        base = p * 256
        for q in range(256):
            out[base + q] = tone(q / 255.0, p, phases)
    return bytes(out)


def build_warp(phases: int) -> bytes:
    out = bytearray(phases * SH)
    for p in range(phases):
        base = p * SH
        for y in range(SH):
            out[base + y] = warp_offset(y, p, phases)
    return bytes(out)


def quantise_row(vals) -> bytes:
    """float fbm -> uint8 with an explicit scale.  u = 0.5 + n*FIELD_GAIN.

    uint8 rather than float32 is the deliberate 4x disk saving; its cost is a
    max error of 0.5/255 in u, i.e. 1.96e-3, which `bench` then propagates
    through the tone curve and reports on the final image.
    """
    out = bytearray(len(vals))
    for i, n in enumerate(vals):
        q = int(round((0.5 + n * FIELD_GAIN) * 255.0))
        out[i] = 0 if q < 0 else (255 if q > 255 else q)
    return bytes(out)


def render_compute(noise: "Noise", phase: int, phases: int, w: int, h: int,
                   warp_tab=None) -> bytes:
    """The reference implementation. Live math, per pixel, every frame."""
    out = bytearray(w * h)
    for y in range(h):
        off = warp_tab[phase * SH + y] if warp_tab is not None else warp_offset(y, phase, phases)
        vals = noise.fbm_row(y, phase, off, w)
        base = y * w
        for i, n in enumerate(vals):
            out[base + i] = tone(0.5 + n * FIELD_GAIN, phase, phases)
    return bytes(out)


def render_table(field_mm: mmap.mmap, field_base: int, xfer: bytes, warp_tab,
                 phase: int, w: int, h: int, apc: int = 0) -> bytes:
    """The table path. Two C-level operations per scanline and nothing else.

    Per row:  one memcpy out of the mapped volume, one translate().
    There is no Python arithmetic in the inner loop at all - that is the only
    way a lookup beats a C builtin in CPython, and it is why the engine is
    shaped around scanlines rather than pixels.
    """
    if apc:
        # APC: only every `apc`-th phase is stored, and the rest are the
        # interpolation of the two keyframes around them.
        #
        # THE KEYFRAMES ARE STORED RAW AND UNWARPED, and both the domain warp
        # and the tone curve are applied AFTER reconstructing. Both are
        # PER-PHASE transforms, so baking either one in makes interpolation
        # blend two different transforms rather than two samples of the same
        # field. Measured: the field is collinear to 1/255 raw, but a prewarped
        # APC volume reconstructed to 255/255 - completely wrong - because
        # phase 0's row shift was being averaged with phase 8's.
        n = SH * SW
        idx = phase // apc
        k = phase % apc
        base = idx * n + field_base
        if k == 0:
            src = field_mm[base:base + n]
        else:
            src = swar_lerp(field_mm[base:base + n],
                            field_mm[base + n:base + 2 * n],
                            (k * 256) // apc)
        wbase = phase * SH
        out = bytearray(w * h)
        for y in range(h):
            o = y * SW + warp_tab[wbase + y]
            out[y * w:(y + 1) * w] = src[o:o + w]
        frame = bytes(out)
        return frame.translate(xfer) if xfer is not None else frame
    if xfer is PACK4_HI or xfer is PACK4_LO:
        # PACK4: one plane holds two phases. The LUT that extracts the nibble
        # is passed in as `xfer`, so this is the same single translate the
        # unpacked path does - just on a plane half the size.
        n = w * h
        base = (phase >> 1) * n + field_base
        return field_mm[base:base + n].translate(xfer)
    if xfer is None:
        # TONED VOLUME: the per-phase tone curve was applied when the table was
        # written, so a frame is the stored bytes and nothing else. Measured at
        # 1920x1080: the translate was 4.879 ms of a 5.491 ms frame - 89% of it
        # - and this removes all of it for ZERO extra storage, because a toned
        # plane is the same size as a raw one.
        #
        # What it costs is FLEXIBILITY: the tone curve is baked, so changing
        # the palette means rebuilding rather than swapping a 256-byte LUT.
        # That is exactly the trade the kernel library exists to let you keep
        # both sides of - shelve a raw kernel and a toned one.
        n = w * h
        base = phase * n + field_base
        return field_mm[base:base + n]
    lut = xfer[phase * 256:phase * 256 + 256]
    if warp_tab is None:
        # PREWARPED VOLUME: the per-row domain warp was applied when the table
        # was written, so a frame is one contiguous run of bytes. That turns
        # 1080 slices and 1080 translate() calls into one of each.
        #
        # Measured on this machine at 1920x1080: 7.42 ms per frame the row-wise
        # way, 3.33 ms this way - 2.23x - and the plane is SMALLER, because a
        # prewarped plane needs no WARP_MAX margin to slide inside.
        # The remaining 2.69 ms of that 3.33 is translate() itself working on
        # 2.07 MB, which is real C-level work on every pixel and is the floor.
        n = w * h
        base = phase * n + field_base
        return field_mm[base:base + n].translate(lut)
    plane = phase * SH * SW + field_base
    wbase = phase * SH
    out = bytearray(w * h)
    for y in range(h):
        s = plane + y * SW + warp_tab[wbase + y]
        out[y * w:(y + 1) * w] = field_mm[s:s + w].translate(lut)
    return bytes(out)


# ---------------------------------------------------------------------------
# 4. layout: Morton (Z-order) tiles vs row-major, measured not asserted
# ---------------------------------------------------------------------------

def morton_index(x: int, y: int) -> int:
    """Interleave the low 5 bits of x and y -> position inside a 32x32 tile.

    Inside a Z-order tile an aligned 4x4 neighbourhood is 16 CONSECUTIVE
    bytes, so it is one slice and (at 4-byte alignment) one or two cache
    lines. Row-major, the same 16 pixels are 4 slices spread over 4 rows -
    3 * SW bytes apart, so 4 separate cache lines, always.
    """
    r = 0
    for b in range(5):
        r |= ((x >> b) & 1) << (2 * b)
        r |= ((y >> b) & 1) << (2 * b + 1)
    return r


def morton_swizzle(plane: bytes, size: int, src_stride: int, tile: int = MORTON_TILE) -> bytes:
    """Reorder a size x size region into tile-row-major, Morton-within-tile."""
    out = bytearray(size * size)
    tiles = size // tile
    for ty in range(tiles):
        for tx in range(tiles):
            tbase = (ty * tiles + tx) * tile * tile
            for y in range(tile):
                srow = (ty * tile + y) * src_stride + tx * tile
                for x in range(tile):
                    out[tbase + morton_index(x, y)] = plane[srow + x]
    return bytes(out)


# ---------------------------------------------------------------------------
# 5. build
# ---------------------------------------------------------------------------

_WORKER_NOISE: "Noise | None" = None


_WORKER_PERM = None         # raw permutation, for the native generator
_WORKER_NATIVE = None       # fpms_fbm module if usable in this worker, else None


def _worker_init(perm: bytes) -> None:
    global _WORKER_NOISE, _WORKER_PERM
    _WORKER_NOISE = Noise(perm)
    _WORKER_PERM = perm          # without this _worker_plane silently stays
    _load_native_fbm()           # on the Python path and the .so does nothing


def _worker_plane(phase: int) -> tuple[int, bytes]:
    """One phase of the volume: SH rows x SW columns of quantised fbm3.

    The direct path, kept because it is the definition the fast path is
    validated against and because a one-phase build has nothing to reuse.
    """
    nat = _load_native_fbm()
    if nat is not None and _WORKER_PERM is not None:
        # Bit-exact with the loop below, ~101x faster. See fpms_fbm.
        return phase, bytes(nat.plane(_WORKER_PERM, phase, SW, SH,
                                      NOISE_OCTAVES))
    n = _WORKER_NOISE
    buf = bytearray(SH * SW)
    for y in range(SH):
        buf[y * SW:(y + 1) * SW] = quantise_row(n.fbm_row(y, phase, 0, SW))
    return phase, bytes(buf)


_WORKER_OUT = None          # (path, plane_bytes) - workers write their own block


def _load_native_fbm():
    """The C field generator, or None. Resolved once per worker process.

    Workers are forked, so this runs per process; a dlopen failure in one
    worker must not take the build down, it must fall back to Python.
    """
    global _WORKER_NATIVE
    if _WORKER_NATIVE is not None:
        return _WORKER_NATIVE or None
    # Load fpms_fbm BY PATH, next to this file - never via sys.path.
    # fpms-tcore is a shim that loads this module with importlib from an
    # absolute path, so /usr/local/lib/fpms is NOT on sys.path and a plain
    # `import fpms_fbm` fails there. It failed silently, the workers fell
    # back to Python, and the build ran at 323k px/s instead of 32M - a 100x
    # regression that looked exactly like a successful build. If a fast path
    # can quietly not happen, it eventually quietly doesn't.
    try:
        import importlib.util
        here = os.path.dirname(os.path.abspath(__file__))
        path = os.path.join(here, "fpms_fbm.py")
        spec = importlib.util.spec_from_file_location("fpms_fbm", path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        ok, _ = mod.available()
        _WORKER_NATIVE = mod if ok else False
    except Exception:                            # noqa: BLE001
        _WORKER_NATIVE = False
    return _WORKER_NATIVE or None


def native_fbm():
    """The native generator if usable, else None. For probes and reporting."""
    return _load_native_fbm()


def _worker_block_init(perm: bytes, path: str, plane_bytes: int) -> None:
    global _WORKER_NOISE, _WORKER_OUT, _WORKER_PERM
    _WORKER_NOISE = Noise(perm)
    _WORKER_PERM = perm
    _WORKER_OUT = (path, plane_bytes)
    _load_native_fbm()


def _worker_block(span: tuple) -> tuple:
    """Build phases [p0, p1) and write them straight into the output file.

    ROW-MAJOR ACROSS PHASES, which is the whole point: the plane cache is
    keyed on the row, so every phase in the block reuses one row's planes and
    the expensive part runs once per lattice cell instead of once per phase.

    The block is written by the worker rather than returned, because returning
    it means pickling and copying tens of megabytes per block through a pipe -
    on this machine that cost more than the arithmetic it was carrying.
    """
    p0, p1 = span
    path, plane_bytes = _WORKER_OUT
    nph = p1 - p0
    bufs = [bytearray(SH * SW) for _ in range(nph)]

    nat = _load_native_fbm()
    if nat is not None and _WORKER_PERM is not None:
        # The C generator beats the factored cache by 31x even though it does
        # no cross-phase reuse at all - the factoring was a genuine 3.1x
        # algorithmic win and the interpreter was costing 100x on top of it.
        # Not byte-identical to PlaneCache (one code in ~7.7 M, a rounding
        # tie); it IS bit-exact with fbm_row. Never mix the two generators
        # inside one volume - see fpms_fbm for why.
        buf = nat.make_row_buffer(SW)
        for i in range(nph):
            dst = bufs[i]
            for y in range(SH):
                nat.quantise_row(_WORKER_PERM, y, p0 + i, 0, SW,
                                 NOISE_OCTAVES, buf)
                dst[y * SW:(y + 1) * SW] = buf.raw[:SW]
        misses = 0
    else:
        pc = PlaneCache(_WORKER_NOISE, SW)
        for y in range(SH):
            pc.set_row(y)
            base = y * SW
            for i in range(nph):
                bufs[i][base:base + SW] = quantise_row(pc.row(p0 + i))
        misses = pc.misses
    with open(path, "r+b") as fh:
        fh.seek(HEADER_SIZE + p0 * plane_bytes)
        for b in bufs:
            fh.write(b)
    return p0, p1, misses


def choose_phases(budget_gb: float, time_budget_s: float, rate_px_s: float,
                  workers: int, forced: int | None) -> dict:
    """How many animation phases can we afford - in DISK, and in TIME?

    On this machine the binding constraint is almost never the disk. The root
    stick has ~101 GB free; CPython fills a table at a few hundred thousand
    pixels a second. Both bounds are computed and the smaller one wins, and
    both are reported, because "we could not afford the disk" and "we could
    not afford the hours" are very different answers.
    """
    plane_bytes = SH * SW
    plane_px = SH * SW
    by_disk = int((budget_gb * (1 << 30)) // plane_bytes)
    by_time = int(time_budget_s * rate_px_s * max(1, workers) // plane_px)
    n = min(by_disk, by_time, HARD_PHASE_CAP)
    # WHICH BOUND BIT. "we could not afford the disk", "we could not afford the
    # hours" and "you hit the cap" are three different answers, and a build
    # that quietly gives you a tenth of what you asked for should say which.
    bound = ("disk" if n == by_disk else
             "time" if n == by_time else
             "cap"  if n == HARD_PHASE_CAP else "unknown")
    if forced is not None:
        n, bound = forced, "forced"
    n = max(8, n)
    return {"phases": n, "by_disk": by_disk, "by_time": by_time,
            "cap": HARD_PHASE_CAP, "forced": forced, "bound": bound,
            "plane_bytes": plane_bytes, "rate_px_s": rate_px_s, "workers": workers}


def cmd_build(budget_gb: float, time_budget_s: float, forced_phases: int | None,
              workers: int, quiet: bool = False) -> dict:
    """Build a complete table set, or leave the previous one untouched.

    BUILDS ARE ALL-OR-NOTHING, and that is not decoration. The big volume was
    already written through a .part file and renamed, but the six small tables
    were rewritten IN PLACE first and the manifest was written LAST - so a
    build interrupted anywhere in the middle (and at 1920x1080 with a large
    phase count this runs for hours) left new warp/xfer tables sized for the
    new geometry beside the OLD volume and the OLD manifest. Nothing detects
    that: the manifest says one geometry, half the tables are another, and the
    engine renders garbage or dies on a slice.

    So the whole set is built into a staging directory and swapped in at the
    end. Ctrl-C, a power cut or a full disk now costs the build and nothing
    else - the previous table set is still there and still correct.
    """
    global TABLE_DIR
    t_start = time.monotonic()
    final_dir = TABLE_DIR
    stage = final_dir + ".building"
    prev = final_dir + ".previous"
    _rm_any(stage)
    os.makedirs(stage, exist_ok=True)
    os.makedirs(STATE_DIR, exist_ok=True)
    TABLE_DIR = stage
    try:
        manifest = _build_into(budget_gb, time_budget_s, forced_phases,
                               workers, quiet, t_start, final_dir)
    finally:
        TABLE_DIR = final_dir

    # Swap. Directory renames within one filesystem are atomic individually;
    # the pair is not, so the order is chosen so that every intermediate state
    # is recoverable: the old set survives under .previous until the new one is
    # in place, and is only removed once it is.
    # A build makes a NEW table set. If TABLE_DIR is currently a link into the
    # library, the link is what moves aside; the kernel it named keeps its data.
    _swap_dir(stage, final_dir, prev, follow_link=False)
    manifest["dir"] = final_dir
    with open(os.path.join(final_dir, "manifest.json"), "w") as fh:
        json.dump(manifest, fh, indent=1)
    if not quiet:
        print("total on disk: %.1f MB in %s"
              % (manifest["total_bytes"] / 1e6, final_dir), flush=True)
        print("built in %.1f s" % manifest["built_s"], flush=True)
    return manifest


def _build_into(budget_gb: float, time_budget_s: float, forced_phases: int | None,
                workers: int, quiet: bool, t_start: float, final_dir: str) -> dict:
    os.makedirs(TABLE_DIR, exist_ok=True)
    os.makedirs(STATE_DIR, exist_ok=True)
    log = (lambda *a: None) if quiet else (lambda *a: print(*a, flush=True))

    entries = {}
    log("scalar tables (the function-table thesis)")
    perm = build_perm()
    entries["sin"] = write_table(os.path.join(TABLE_DIR, "sin.tbl"), "sin", "i2",
                                 (SIN_N,), build_sin_table(), scale=SIN_SCALE)
    entries["exp"] = write_table(os.path.join(TABLE_DIR, "exp.tbl"), "exp", "i2",
                                 (EXP_N,), build_exp_table(), scale=SIN_SCALE,
                                 offset=0.0)
    entries["perm"] = write_table(os.path.join(TABLE_DIR, "perm.tbl"), "perm", "u1",
                                  (512,), perm)
    grad = array.array("h")
    for g in GRAD3:
        grad.extend(g)
    entries["grad"] = write_table(os.path.join(TABLE_DIR, "grad.tbl"), "grad", "i2",
                                  (16, 3), grad.tobytes(), scale=1.0)
    for k in ("sin", "exp", "perm", "grad"):
        log("  %-5s %8d B" % (k, entries[k]["file_bytes"]))

    # -- probe the real build rate on THIS machine, under whatever load it is
    #    under right now, instead of trusting a constant from a quiet day.
    log("probing build rate")
    noise = Noise(perm)
    # Probe whichever generator will actually do the work. Probing the Python
    # path while the workers run the C one made choose_phases believe the
    # machine was 100x slower than it is, so the time budget capped the volume
    # at a small fraction of what it could afford - a build that succeeded and
    # quietly under-delivered.
    nat = _load_native_fbm()
    probe_rows = 24 if nat is None else 512
    if nat is not None:
        rbuf = nat.make_row_buffer(SW)
        t0 = time.monotonic()
        for y in range(probe_rows):
            nat.quantise_row(perm, y, 0, 0, SW, NOISE_OCTAVES, rbuf)
    else:
        t0 = time.monotonic()
        for y in range(probe_rows):
            quantise_row(noise.fbm_row(y, 0, 0, SW))
    rate = (probe_rows * SW) / max(1e-9, time.monotonic() - t0)
    log("  %.0f px/s single-threaded, %s generator (load %.2f)"
        % (rate, "native" if nat is not None else "python", loadavg()[0]))

    plan = choose_phases(budget_gb, time_budget_s, rate, workers, forced_phases)
    phases = plan["phases"]
    vol_bytes = phases * SH * SW
    log("  disk budget allows %d phases, time budget allows %d, cap %d -> %d"
        % (plan["by_disk"], plan["by_time"], plan["cap"], phases))
    log("  volume will be %d x %d x %d = %.1f MB" % (phases, SH, SW, vol_bytes / 1e6))

    free = os.statvfs(TABLE_DIR)
    free_bytes = free.f_bavail * free.f_frsize
    if vol_bytes + (16 << 20) > free_bytes:
        raise TableError("refusing to build: %.1f MB needed, %.1f MB free on %s"
                         % (vol_bytes / 1e6, free_bytes / 1e6, TABLE_DIR))

    log("warp + transfer tables")
    entries["warp"] = write_table(os.path.join(TABLE_DIR, "warp.tbl"), "warp", "u1",
                                  (phases, SH), build_warp(phases))
    entries["xfer"] = write_table(os.path.join(TABLE_DIR, "xfer.tbl"), "xfer", "u1",
                                  (phases, 256), build_xfer(phases))

    # -- the volume ---------------------------------------------------------
    log("field volume: %d phases on %d worker(s)" % (phases, workers))
    tmp = os.path.join(TABLE_DIR, "field.tbl.part")
    plane_bytes = SH * SW
    t_vol = time.monotonic()

    # HOW BIG A BLOCK. Every phase in a block shares one row's planes, so a
    # bigger block reuses more - but the block is held in memory while it is
    # built, once per worker. The reuse curve flattens around the octave-2
    # lattice cell (34 phases here), so there is nothing to buy past that, and
    # the memory bound wins whenever it is tighter.
    want = 32
    room = max(1, int(mem_available() * 0.25) // (plane_bytes * max(1, workers)))
    block = max(1, min(want, room, phases))

    # Pre-allocate: the workers write their own spans at their own offsets, so
    # the file has to be the right length before any of them starts.
    with open(tmp, "wb") as fh:
        fh.write(b"\x00" * HEADER_SIZE)
        fh.truncate(HEADER_SIZE + phases * plane_bytes)

    spans = [(i, min(i + block, phases)) for i in range(0, phases, block)]
    log("  %d phases in %d block(s) of <=%d, %d worker(s)"
        % (phases, len(spans), block, workers))
    misses = 0
    if workers > 1:
        import multiprocessing as mp
        ctx = mp.get_context("fork")     # fork: the worker inherits perm
        with ctx.Pool(workers, initializer=_worker_block_init,
                      initargs=(perm, tmp, plane_bytes)) as pool:
            done = 0
            for p0, p1, ms in pool.imap_unordered(_worker_block, spans):
                done += p1 - p0
                misses += ms
                if not quiet:
                    el = time.monotonic() - t_vol
                    log("  %5d/%d  %.0f s elapsed, %.0f s left"
                        % (done, phases, el, el / max(1, done) * (phases - done)))
    else:
        _worker_block_init(perm, tmp, plane_bytes)
        done = 0
        for span in spans:
            _, p1, ms = _worker_block(span)
            done, misses = p1, misses + ms
            if not quiet:
                el = time.monotonic() - t_vol
                log("  %5d/%d  %.0f s elapsed, %.0f s left"
                    % (done, phases, el, el / max(1, done) * (phases - done)))
    # The denominator is ROW-phase-octaves, because the plane cache is keyed on
    # the row: the direct builder evaluates the noise once per row per phase
    # per octave, and this reports how many of those actually happened.
    direct = SH * phases * NOISE_OCTAVES
    log("  %d plane builds where the direct path needs %d (%.1fx reuse)"
        % (misses, direct, direct / max(1, misses)))

    # The CRC is taken by streaming the finished file. The workers wrote it in
    # parallel and out of order, so nothing saw the bytes end to end until now;
    # zlib has no crc32_combine binding to stitch per-block values with.
    crc = 0
    plane0 = None
    with open(tmp, "rb") as fh:
        fh.seek(HEADER_SIZE)
        plane0 = fh.read(plane_bytes)
        crc = zlib.crc32(plane0, crc)
        while True:
            chunk = fh.read(8 << 20)
            if not chunk:
                break
            crc = zlib.crc32(chunk, crc)
    with open(tmp, "r+b") as fh:
        fh.flush()
        os.fsync(fh.fileno())
    hdr = pack_header("field", "u1", (phases, SH, SW), 1.0 / 255.0, -0.5,
                      0, "row", vol_bytes, crc)
    with open(tmp, "r+b") as fh:
        fh.write(hdr)
        fh.flush()
        os.fsync(fh.fileno())
    os.replace(tmp, os.path.join(TABLE_DIR, "field.tbl"))
    entries["field"] = {"kind": "field", "dtype": "u1", "dims": [phases, SH, SW],
                        "scale": 1.0 / 255.0, "offset": -0.5, "tile": 0,
                        "layout": "row", "bytes": vol_bytes, "crc32": crc,
                        "path": os.path.join(TABLE_DIR, "field.tbl"),
                        "file_bytes": vol_bytes + HEADER_SIZE}
    vol_s = time.monotonic() - t_vol
    log("  volume built in %.1f s (%.0f px/s aggregate)"
        % (vol_s, phases * SH * SW / max(1e-9, vol_s)))

    # -- the Z-order twin ---------------------------------------------------
    msize = morton_size_for(SW, SH, MORTON_TILE, MORTON_SIZE)
    if msize:
        log("Morton (Z-order) twin of phase 0, %dx%d in %dx%d tiles"
            % (msize, msize, MORTON_TILE, MORTON_TILE))
        z = morton_swizzle(plane0, msize, SW, MORTON_TILE)
        entries["fieldz"] = write_table(os.path.join(TABLE_DIR, "fieldz.tbl"),
                                        "fieldz", "u1", (msize, msize), z,
                                        scale=1.0 / 255.0, offset=-0.5,
                                        tile=MORTON_TILE, layout="morton")
    else:
        log("Morton twin skipped: a %dx%d plane cannot hold one %d-px tile"
            % (SW, SH, MORTON_TILE))

    manifest = {
        "version": VERSION,
        "built_at": time.time(),
        "built_s": round(time.monotonic() - t_start, 2),
        "volume_build_s": round(vol_s, 2),
        "numpy": HAVE_NUMPY,
        "geometry": {"render_w": RENDER_W, "render_h": RENDER_H, "sw": SW, "sh": SH,
                     "phases": phases, "warp_max": WARP_MAX,
                     "octaves": NOISE_OCTAVES, "xden": XDEN,
                     "morton_size": msize, "morton_tile": MORTON_TILE},
        "plan": plan,
        "probe_rate_px_s": round(rate, 1),
        "build_loadavg": loadavg(),
        "tables": entries,
        "total_bytes": sum(e["file_bytes"] for e in entries.values()),
        "dir": TABLE_DIR,
    }
    with open(manifest_path(), "w") as fh:
        json.dump(manifest, fh, indent=1)
    return manifest


# ---------------------------------------------------------------------------
# 6. the engine handle
# ---------------------------------------------------------------------------

class TCore:
    """Every table open at once, the volume mapped, the small ones in RAM.

    warp and xfer are read into bytes rather than mapped: they are tens of
    kilobytes, they are touched once per scanline, and a Python-level index
    into a bytes object is cheaper than into an mmap.
    """

    # table_dir defaults to None, not to TABLE_DIR: a default argument binds
    # once at import, so the old default could never follow a relocated
    # TABLE_DIR - including the staging directory a build runs in.
    def __init__(self, table_dir: str | None = None, verify_crc: bool = False):
        table_dir = TABLE_DIR if table_dir is None else table_dir
        self.dir = table_dir
        with open(os.path.join(table_dir, "manifest.json")) as fh:
            self.manifest = json.load(fh)
        g = self.manifest["geometry"]
        # ADOPT the geometry the tables were built at. The warp margin is the
        # one thing that must still agree, because it is baked into the stored
        # stride: a plane written with a 64-column margin cannot be sliced with
        # any other. Everything else follows from the manifest.
        if int(g.get("warp_max", WARP_MAX)) != WARP_MAX:
            raise TableError(
                "tables were built with a %s-column warp margin, this build uses "
                "%d - the stored stride cannot be reinterpreted, rebuild"
                % (g.get("warp_max"), WARP_MAX))
        set_geometry(g["render_w"], g["render_h"])
        # Octaves too. render_compute() is what `verify` and `bench` difference
        # the table against, and it reads NOISE_OCTAVES: leaving that at the
        # module default while the tables carry a different count would compare
        # two different functions and report the mismatch as quantisation error.
        set_octaves(g.get("octaves", NOISE_OCTAVES))
        self.prewarp = bool(g.get("prewarp"))
        self.toned = bool(g.get("toned"))
        self.pack4 = bool(g.get("pack4"))
        self.apc = int(g.get("apc") or 0)
        if [g["sw"], g["sh"]] != [SW, SH]:
            raise TableError(
                "manifest is inconsistent: stored %sx%s does not match render "
                "%sx%s plus a %d-column margin"
                % (g["sw"], g["sh"], g["render_w"], g["render_h"], WARP_MAX))
        self.phases = g["phases"]
        self.tables: dict[str, Table] = {}
        for name in ("sin", "exp", "perm", "grad", "warp", "xfer", "field"):
            self.tables[name] = Table(os.path.join(table_dir, name + ".tbl"),
                                      verify_crc=verify_crc)
        # The Z-order twin is a LAYOUT EXPERIMENT, not part of the render path:
        # nothing in frame_table() touches it, and a plane too small to hold one
        # 32-px tile has none. Missing is a fact to report, not a failure.
        self.morton_size = int(g.get("morton_size") or 0)
        zpath = os.path.join(table_dir, "fieldz.tbl")
        if self.morton_size and os.path.isfile(zpath):
            self.tables["fieldz"] = Table(zpath, verify_crc=verify_crc)
        f = self.tables["field"]
        if self.apc:
            want = (apc_keyframes(self.phases, self.apc), SH, SW)
        elif self.pack4:
            want = (self.phases // 2, RENDER_H, RENDER_W)
        elif self.prewarp:
            want = (self.phases, RENDER_H, RENDER_W)
        else:
            want = (self.phases, SH, SW)
        if f.meta["dims"] != want:
            raise TableError("field dims %s disagree with the manifest (expected %s)"
                             % (f.meta["dims"], want))
        self.field_mm = f.mm
        self.field_base = f.base
        t = self.tables["warp"]
        self.warp = t.mm[t.base:t.base + t.length]
        t = self.tables["xfer"]
        self.xfer = t.mm[t.base:t.base + t.length]
        t = self.tables["perm"]
        self.perm = bytes(t.mm[t.base:t.base + t.length])
        t = self.tables["sin"]
        sa = array.array("h")
        sa.frombytes(t.mm[t.base:t.base + t.length])
        t = self.tables["exp"]
        ea = array.array("h")
        ea.frombytes(t.mm[t.base:t.base + t.length])
        self.scalar = ScalarTables(sa, ea)
        self._noise = None

    @property
    def noise(self) -> "Noise":
        if self._noise is None:
            self._noise = Noise(self.perm)
        return self._noise

    # w/h default to None, NOT to RENDER_W/RENDER_H: a default argument is
    # evaluated once when the function is defined, so the old defaults captured
    # the geometry this file was IMPORTED with and would have silently ignored
    # whatever geometry the loaded tables actually use.
    def frame_table(self, phase: int, w: int | None = None, h: int | None = None) -> bytes:
        w = RENDER_W if w is None else w
        h = RENDER_H if h is None else h
        # None tells render_table the volume is prewarped and a frame is one
        # contiguous run. render_compute still gets the real warp table: it is
        # the reference the table path is measured against and must keep
        # applying the warp itself.
        lut = None if self.toned else self.xfer
        if self.pack4:
            lut = PACK4_HI if (phase % 2) == 0 else PACK4_LO
        if self.apc:
            # Both per-phase transforms belong to the phase being
            # RECONSTRUCTED, not to either keyframe, so both are selected here
            # and applied after the interpolation.
            ph = phase % self.phases
            lut = self.xfer[ph * 256:ph * 256 + 256] if not self.toned else None
            return render_table(self.field_mm, self.field_base, lut, self.warp,
                                ph, w, h, apc=self.apc)
        return render_table(self.field_mm, self.field_base, lut,
                            None if self.prewarp else self.warp,
                            phase % self.phases, w, h)

    def frame_compute(self, phase: int, w: int | None = None, h: int | None = None) -> bytes:
        w = RENDER_W if w is None else w
        h = RENDER_H if h is None else h
        return render_compute(self.noise, phase % self.phases, self.phases, w, h, self.warp)

    def frame_view(self, phase: int, w: int | None = None, h: int | None = None):
        """The frame as a memoryview INTO the mapping - no copy, no allocation.

        Only meaningful for a toned, prewarped volume, where the stored bytes
        already are the frame. Measured at 1920x1080 this is 0.000 ms against
        0.193 ms to materialise the same bytes, because nothing is materialised:
        the caller reads the pinned pages directly.

        The view is only valid while this TCore is open, and it is READ-ONLY -
        the mapping is the table, and a caller that wrote through it would be
        editing the accelerator underneath itself.
        """
        if not (self.toned and self.prewarp):
            raise TableError("frame_view needs a toned, prewarped volume; this "
                             "one is %s%s - use frame_table(), or run "
                             "`fpms-tcore optimize --tone`"
                             % ("toned" if self.toned else "raw",
                                ", prewarped" if self.prewarp else ", row-major"))
        w = RENDER_W if w is None else w
        h = RENDER_H if h is None else h
        n = w * h
        base = (phase % self.phases) * n + self.field_base
        return memoryview(self.field_mm)[base:base + n]

    def bytes_total(self) -> int:
        return sum(t.length + t.base for t in self.tables.values())

    def residency(self) -> dict:
        res = {}
        tot = rtot = 0
        for name, t in self.tables.items():
            n = t.resident_bytes()
            res[name] = {"bytes": t.length + t.base, "resident": n, "locked": t.locked}
            tot += t.length + t.base
            if n > 0:
                rtot += n
        # mincore counts whole pages, so the last partial page of each table
        # rounds up and the sum can exceed the byte count. Clamp: "100.4%
        # resident" would be an obviously wrong number in a UI.
        return {"tables": res, "bytes": tot, "resident_bytes": min(rtot, tot),
                "resident_pct": round(min(100.0, 100.0 * rtot / tot), 1) if tot else None,
                # A partially locked table contributes what is ACTUALLY locked, not its
                # whole size: with a prefix pin the two differ by gigabytes, and
                # reporting the size would claim a residency guarantee that does
                # not exist.
                "locked_bytes": sum(getattr(t, "locked_bytes", 0)
                                    for t in self.tables.values() if t.locked)}

    def close(self) -> None:
        # Drop the derived views first: an mmap with a live memoryview or
        # ctypes buffer export refuses to close with BufferError.
        self.warp = self.xfer = b""
        self.scalar = None
        for t in self.tables.values():
            t.close()
        self.tables.clear()


# ---------------------------------------------------------------------------
# 7. verify
# ---------------------------------------------------------------------------

# ---------------------------------------------------------------------------
# 5a. SWAR - bulk byte arithmetic without numpy
# ---------------------------------------------------------------------------
# THE MISSING PRIMITIVE.
#
# This engine's one bulk operation was bytes.translate(): a 256-entry map
# applied to a whole scanline in C. It is fast and it is a hard limit - it maps
# ONE byte to one byte and cannot combine two arrays at all. Anything needing
# two operands fell back to a Python loop at ~1 us per element.
#
# CPython's int is arbitrary precision and implemented in C over 30-bit limbs,
# so ONE add on a 2 MB integer is a C loop over the whole buffer. Packing an
# array into a single int and operating on it is SIMD Within A Register, and it
# gives element-wise arithmetic at C speed with no dependency at all.
#
# MEASURED HERE on 2 MiB of bytes:
#
#     element-wise average, Python loop     2101.20 ms
#     element-wise average, SWAR             32.48 ms    64.7x, EXACT
#     weighted lerp, Python loop              311.06 ms  (1 MiB)
#     weighted lerp, SWAR                      30.00 ms  10.4x, EXACT
#
# THE LANE ALGEBRA, because getting it wrong is silent.
#
# avg: (a & b) + (((a ^ b) >> 1) & 0x7f..). The shift crosses lane boundaries,
# so the mask is not optional. It cannot carry: if a&b has bit 7 set then a^b
# has bit 7 clear, so the shifted term is at most 0x3f in that lane and every
# lane sum stays <= 0xff. A first attempt that masked the INPUTS to 0x7f before
# adding was 64x faster and wrong - it returned 63 where the answer was 127.
#
# lerp: split even and odd byte positions so every lane has 16 bits of
# headroom, multiply, recombine. Without the split, a * k for k <= 256 spills
# straight into the neighbouring pixel.
#
# AND THE RESULT THAT MATTERS MOST: at 1920x1080 a SWAR blend costs ~60 ms
# while reading a stored plane costs 0.193 ms. Blending two phases to
# synthesise a third is 300x slower than having stored the third. For playback,
# MORE PHASES BEATS ARITHMETIC every time - which is this engine's whole thesis
# arriving one level down. SWAR is for when you must actually compute.

def _swar_masks(n: int) -> tuple:
    return (int.from_bytes(b"\x7f" * n, "little"),
            int.from_bytes(b"\xff\x00" * (n // 2), "little"))


def swar_avg(x: bytes, y: bytes) -> bytes:
    """Exact element-wise floor((x+y)/2) over equal-length byte strings."""
    n = len(x)
    if n != len(y):
        raise TableError("swar_avg needs equal lengths (%d vs %d)" % (n, len(y)))
    m7, _ = _swar_masks(n)
    ia = int.from_bytes(x, "little")
    ib = int.from_bytes(y, "little")
    return ((ia & ib) + (((ia ^ ib) >> 1) & m7)).to_bytes(n, "little")


def swar_lerp(x: bytes, y: bytes, k: int) -> bytes:
    """Exact element-wise (x*(256-k) + y*k) >> 8, k in 0..256."""
    n = len(x)
    if n != len(y):
        raise TableError("swar_lerp needs equal lengths (%d vs %d)" % (n, len(y)))
    if n % 2:
        raise TableError("swar_lerp needs an even length; got %d" % n)
    k = max(0, min(256, int(k)))
    _, lo = _swar_masks(n)
    ia = int.from_bytes(x, "little")
    ib = int.from_bytes(y, "little")
    j = 256 - k
    ae, ao = ia & lo, (ia >> 8) & lo
    be, bo = ib & lo, (ib >> 8) & lo
    e = ((ae * j + be * k) >> 8) & lo
    o = ((ao * j + bo * k) >> 8) & lo
    return (e | (o << 8)).to_bytes(n, "little")


def cmd_swar(size_mb: float = 2.0, quiet: bool = False) -> dict:
    """Prove the SWAR ops exact against a reference loop, and time them."""
    log = (lambda *a: None) if quiet else (lambda *a: print(*a, flush=True))
    n = max(4096, int(size_mb * (1 << 20)) & ~1)
    rnd = random.Random(0xB10C)
    seed_a = bytes(rnd.randrange(256) for _ in range(4096))
    seed_b = bytes(rnd.randrange(256) for _ in range(4096))
    a = (seed_a * (n // 4096 + 1))[:n]
    b = (seed_b * (n // 4096 + 1))[:n]

    # exactness on a slice small enough to reference-check every element
    sl = 4096
    ref_avg = bytes((p + q) >> 1 for p, q in zip(a[:sl], b[:sl]))
    ok_avg = swar_avg(a, b)[:sl] == ref_avg
    ok_lerp = True
    for k in (0, 1, 64, 128, 200, 255, 256):
        j = 256 - k
        r = bytes(((p * j + q * k) >> 8) & 0xFF for p, q in zip(a[:sl], b[:sl]))
        if swar_lerp(a, b, k)[:sl] != r:
            ok_lerp = False
            break

    def timed(fn, reps=3):
        fn(); t = time.perf_counter()
        for _ in range(reps): fn()
        return (time.perf_counter() - t) / reps * 1e3

    t_loop = timed(lambda: bytes((p + q) >> 1 for p, q in zip(a, b)), 1)
    t_avg = timed(lambda: swar_avg(a, b))
    t_lerp = timed(lambda: swar_lerp(a, b, 100))

    res = {"ok": ok_avg and ok_lerp, "bytes": n,
           "avg_exact": ok_avg, "lerp_exact": ok_lerp,
           "loop_ms": round(t_loop, 2), "avg_ms": round(t_avg, 2),
           "lerp_ms": round(t_lerp, 2),
           "avg_speedup": round(t_loop / t_avg, 1) if t_avg else None,
           "lerp_speedup": round(t_loop / t_lerp, 1) if t_lerp else None}
    if not quiet:
        log("SWAR bulk byte arithmetic  (%.1f MiB operands)" % (n / (1 << 20)))
        log("  exact vs reference loop   avg %s   lerp %s"
            % ("YES" if ok_avg else "NO", "YES" if ok_lerp else "NO"))
        log("  python loop               %8.2f ms" % t_loop)
        log("  swar_avg                  %8.2f ms   %.1fx" % (t_avg, t_loop / t_avg))
        log("  swar_lerp                 %8.2f ms   %.1fx" % (t_lerp, t_loop / t_lerp))
        log("")
        log("  Use it when you MUST compute. Do not use it to synthesise frames:")
        log("  reading a stored plane is ~0.193 ms at 1920x1080, so blending two")
        log("  phases to make a third is ~300x slower than having stored it.")
    return res


# ---------------------------------------------------------------------------
# 5b. FUNCTION KERNELS - precompute any expensive function, with error bounds
# ---------------------------------------------------------------------------
# THE ENGINE'S THESIS, GENERALISED.
#
# Everything above accelerates ONE hardcoded function - an fbm noise field.
# That makes it a demonstration. The thesis underneath it is general: if a
# function is expensive, its domain is bounded, and you can afford the disk,
# evaluate it once and read it forever.
#
# This turns that into something you can point at your own maths. You give it
# an expression and a domain; it builds the table, MEASURES the error against
# the real function at points that are not on the grid, and measures whether
# the lookup is actually faster than computing. All three numbers are stored
# with the table, because a precomputed function whose error you have not
# measured is not an optimisation, it is a guess you cannot audit.
#
# IT WILL TELL YOU WHEN IT LOSES. In CPython a scalar table lookup is SLOWER
# than the C builtin it replaces - measured in this file's own bench, math.sin
# at 91 ns against a Python-level lerp at 1147 ns. So `fn check` reports the
# per-call cost both ways and says plainly which one to use. A tool that only
# reported its wins would be advertising, not engineering.

FN_DIR = os.path.join(os.path.dirname(TABLE_DIR), "tcore-fn")

# The expression is evaluated with NO builtins and only these names. This is a
# local CLI on the operator's own machine, so the point is not to defend
# against the operator - it is that a typo naming something unexpected should
# fail loudly here rather than reach into the interpreter.
FN_ENV = {n: getattr(math, n) for n in (
    "sin cos tan asin acos atan atan2 sinh cosh tanh exp log log2 log10 "
    "sqrt hypot pow fabs floor ceil erf erfc gamma lgamma degrees radians"
).split()}
FN_ENV.update({"pi": math.pi, "e": math.e, "tau": math.tau, "abs": abs,
               "min": min, "max": max})


def _fn_compile(expr: str, nvars: int):
    """Compile an expression into f(x) or f(x, y) with a locked-down namespace."""
    names = ("x",) if nvars == 1 else ("x", "y")
    try:
        code_obj = compile(expr, "<fn>", "eval")
    except SyntaxError as exc:
        raise TableError("cannot parse %r: %s" % (expr, exc))
    for nm in code_obj.co_names:
        if nm not in FN_ENV and nm not in names:
            raise TableError("%r uses %r, which is not available. Allowed: %s"
                             % (expr, nm, ", ".join(sorted(FN_ENV))))
    # COMPILE TO A REAL FUNCTION, not an eval() per call.
    #
    # The first version called eval() on every sample, and `fn check` then
    # timed the interpreter rather than the maths: sin(x) came out at 437 ns
    # and the table "won" by 1.58x. It does not. A hand-written math.sin is
    # about 90 ns, and against that the same table LOSES by roughly 3x - which
    # is exactly what this file's own bench has always said.
    #
    # A baseline that flatters the thing being sold is worse than no baseline.
    # env is the lambda's GLOBALS, not eval's locals: a lambda created inside
    # eval() closes over the globals mapping it was given, and names in the
    # locals mapping are invisible to it. Passing env as locals compiled fine
    # and then raised NameError on the first call.
    env = dict(FN_ENV)
    env["__builtins__"] = {}
    try:
        f = eval("lambda %s: (%s)" % (", ".join(names), expr), env)
    except SyntaxError as exc:
        raise TableError("cannot compile %r: %s" % (expr, exc))
    return f


def fn_build(name: str, expr: str, domain: str, grid: int,
             quiet: bool = False) -> dict:
    """Tabulate an expression over a domain, then measure what that cost."""
    log = (lambda *a: None) if quiet else (lambda *a: print(*a, flush=True))
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._-]{0,63}", name or ""):
        raise TableError("bad function name %r" % name)
    parts = [p for p in domain.split(",") if p.strip()]
    if len(parts) not in (1, 2):
        raise TableError("domain wants 'lo:hi' or 'lo:hi,lo:hi'; got %r" % domain)
    rngs = []
    for p in parts:
        try:
            lo, hi = (float(v) for v in p.split(":", 1))
        except ValueError:
            raise TableError("bad range %r - want lo:hi" % p)
        if not (hi > lo):
            raise TableError("range %r is empty or reversed" % p)
        rngs.append((lo, hi))
    nvars = len(rngs)
    grid = max(2, min(int(grid), 8192))
    f = _fn_compile(expr, nvars)

    cells = grid if nvars == 1 else grid * grid
    nbytes = cells * 4                      # float32
    log("tabulating %s over %s at %d%s = %d samples (%.1f MB)"
        % (name, domain, grid, "" if nvars == 1 else "^2", cells, nbytes / 1e6))

    free = os.statvfs(os.path.dirname(TABLE_DIR)).f_bavail * \
           os.statvfs(os.path.dirname(TABLE_DIR)).f_frsize
    if nbytes > free * 0.5:
        raise TableError("that table is %.1f MB and only %.1f MB is free"
                         % (nbytes / 1e6, free / 1e6))

    t0 = time.monotonic()
    arr = array.array("f", bytes(nbytes))
    nonfinite = 0
    if nvars == 1:
        lo, hi = rngs[0]
        step = (hi - lo) / (grid - 1)
        for i in range(grid):
            try:
                v = f(lo + i * step)
            except (ValueError, ZeroDivisionError, OverflowError):
                v = float("nan"); nonfinite += 1
            arr[i] = v
    else:
        (lo0, hi0), (lo1, hi1) = rngs
        s0 = (hi0 - lo0) / (grid - 1)
        s1 = (hi1 - lo1) / (grid - 1)
        k = 0
        for j in range(grid):
            yv = lo1 + j * s1
            for i in range(grid):
                try:
                    v = f(lo0 + i * s0, yv)
                except (ValueError, ZeroDivisionError, OverflowError):
                    v = float("nan"); nonfinite += 1
                arr[k] = v; k += 1
    build_s = time.monotonic() - t0
    if nonfinite:
        log("  %d sample(s) were not finite (domain error) and are stored as NaN"
            % nonfinite)

    os.makedirs(FN_DIR, exist_ok=True)
    d = os.path.join(FN_DIR, name)
    os.makedirs(d, exist_ok=True)
    tmp = os.path.join(d, "table.f32.part")
    with open(tmp, "wb") as fh:
        fh.write(arr.tobytes()); fh.flush(); os.fsync(fh.fileno())
    os.replace(tmp, os.path.join(d, "table.f32"))

    meta = {"name": name, "expr": expr, "domain": domain, "grid": grid,
            "nvars": nvars, "ranges": rngs, "bytes": nbytes,
            "build_s": round(build_s, 2), "nonfinite": nonfinite,
            "dtype": "f32", "built_at": time.time()}
    acc = fn_accuracy(meta, arr, f)
    meta["accuracy"] = acc
    with open(os.path.join(d, "meta.json"), "w") as fh:
        json.dump(meta, fh, indent=1)
    log("  built in %.1f s" % build_s)
    log("  accuracy off-grid: max %.3e  rms %.3e  over %d samples"
        % (acc["max_abs"], acc["rms"], acc["samples"]))
    if acc["max_rel"] is not None:
        log("  worst relative error: %.3e" % acc["max_rel"])
    return meta


def fn_accuracy(meta: dict, arr, f, samples: int = 4000) -> dict:
    """Error at points BETWEEN grid nodes - the only ones that can be wrong.

    Sampling on the grid would compare the table against the values used to
    build it and report zero error, which is true and useless. Interpolation
    error lives strictly between nodes.
    """
    rnd = random.Random(0xA11CE)
    grid, nvars = meta["grid"], meta["nvars"]
    worst = 0.0; worst_rel = None; acc = 0.0; n = 0
    if nvars == 1:
        lo, hi = meta["ranges"][0]
        step = (hi - lo) / (grid - 1)
        for _ in range(samples):
            x = rnd.uniform(lo, hi)
            i = min(grid - 2, max(0, int((x - lo) / step)))
            t = (x - lo - i * step) / step
            a, b = arr[i], arr[i + 1]
            if a != a or b != b:
                continue
            got = a + t * (b - a)
            try:
                ref = f(x)
            except (ValueError, ZeroDivisionError, OverflowError):
                continue
            e = abs(got - ref); worst = max(worst, e); acc += e * e; n += 1
            if abs(ref) > 1e-12:
                r = e / abs(ref)
                worst_rel = r if worst_rel is None else max(worst_rel, r)
    else:
        (lo0, hi0), (lo1, hi1) = meta["ranges"]
        s0 = (hi0 - lo0) / (grid - 1); s1 = (hi1 - lo1) / (grid - 1)
        for _ in range(samples):
            x = rnd.uniform(lo0, hi0); y = rnd.uniform(lo1, hi1)
            i = min(grid - 2, max(0, int((x - lo0) / s0)))
            j = min(grid - 2, max(0, int((y - lo1) / s1)))
            tx = (x - lo0 - i * s0) / s0
            ty = (y - lo1 - j * s1) / s1
            q = [arr[j * grid + i], arr[j * grid + i + 1],
                 arr[(j + 1) * grid + i], arr[(j + 1) * grid + i + 1]]
            if any(v != v for v in q):
                continue
            got = ((q[0] * (1 - tx) + q[1] * tx) * (1 - ty)
                   + (q[2] * (1 - tx) + q[3] * tx) * ty)
            try:
                ref = f(x, y)
            except (ValueError, ZeroDivisionError, OverflowError):
                continue
            e = abs(got - ref); worst = max(worst, e); acc += e * e; n += 1
            if abs(ref) > 1e-12:
                r = e / abs(ref)
                worst_rel = r if worst_rel is None else max(worst_rel, r)
    return {"max_abs": worst, "rms": math.sqrt(acc / n) if n else 0.0,
            "max_rel": worst_rel, "samples": n}


def fn_list(quiet: bool = False) -> dict:
    os.makedirs(FN_DIR, exist_ok=True)
    out = []
    for n in sorted(os.listdir(FN_DIR)):
        mp = os.path.join(FN_DIR, n, "meta.json")
        if not os.path.isfile(mp):
            continue
        try:
            with open(mp) as fh:
                out.append(json.load(fh))
        except (OSError, ValueError):
            pass
    if not quiet:
        if not out:
            print("no function kernels yet.")
            print("  fpms-tcore fn build --name hypot --expr 'hypot(x,y)' \\")
            print("                      --domain 0:5000,0:5000 --grid 2048")
        for m in out:
            a = m.get("accuracy", {})
            print("  %-16s %-26s %-14s %5d%s  %7.1f MB  max err %.2e"
                  % (m["name"], m["expr"][:26], m["domain"][:14], m["grid"],
                     "" if m["nvars"] == 1 else "^2",
                     m["bytes"] / 1e6, a.get("max_abs", float("nan"))))
    return {"ok": True, "dir": FN_DIR, "functions": out}


def fn_check(name: str, quiet: bool = False) -> dict:
    """Accuracy AND the honest speed verdict for one function kernel."""
    d = os.path.join(FN_DIR, name)
    mp = os.path.join(d, "meta.json")
    if not os.path.isfile(mp):
        raise TableError("no function kernel %r in %s" % (name, FN_DIR))
    with open(mp) as fh:
        meta = json.load(fh)
    with open(os.path.join(d, "table.f32"), "rb") as fh:
        arr = array.array("f"); arr.frombytes(fh.read())
    f = _fn_compile(meta["expr"], meta["nvars"])
    acc = fn_accuracy(meta, arr, f)

    # ---- the speed question, both ways, on the same points ----------------
    rnd = random.Random(7)
    grid = meta["grid"]
    N = 20000
    if meta["nvars"] == 1:
        lo, hi = meta["ranges"][0]
        step = (hi - lo) / (grid - 1)
        pts = [rnd.uniform(lo, hi) for _ in range(N)]
        t = time.perf_counter()
        for x in pts:
            try: f(x)
            except Exception: pass
        direct = (time.perf_counter() - t) / N * 1e9
        t = time.perf_counter()
        for x in pts:
            i = int((x - lo) / step)
            if i > grid - 2: i = grid - 2
            elif i < 0: i = 0
            tt = (x - lo - i * step) / step
            a = arr[i]; a + tt * (arr[i + 1] - a)
        table = (time.perf_counter() - t) / N * 1e9
    else:
        (lo0, hi0), (lo1, hi1) = meta["ranges"]
        s0 = (hi0 - lo0) / (grid - 1); s1 = (hi1 - lo1) / (grid - 1)
        pts = [(rnd.uniform(lo0, hi0), rnd.uniform(lo1, hi1)) for _ in range(N)]
        t = time.perf_counter()
        for x, y in pts:
            try: f(x, y)
            except Exception: pass
        direct = (time.perf_counter() - t) / N * 1e9
        t = time.perf_counter()
        for x, y in pts:
            i = int((x - lo0) / s0); j = int((y - lo1) / s1)
            if i > grid - 2: i = grid - 2
            elif i < 0: i = 0
            if j > grid - 2: j = grid - 2
            elif j < 0: j = 0
            tx = (x - lo0 - i * s0) / s0; ty = (y - lo1 - j * s1) / s1
            b = j * grid + i
            r0 = arr[b] + tx * (arr[b + 1] - arr[b])
            r1 = arr[b + grid] + tx * (arr[b + grid + 1] - arr[b + grid])
            r0 + ty * (r1 - r0)
        table = (time.perf_counter() - t) / N * 1e9

    # The observed range decides whether the uint8 + bytes.translate bulk path
    # is even available for this function. NaNs from domain errors are skipped.
    finite = [v for v in arr if v == v]
    rng = (min(finite), max(finite)) if finite else None

    wins = table < direct
    res = {"ok": True, "name": name, "accuracy": acc, "range": rng,
           "direct_ns": round(direct, 1), "table_ns": round(table, 1),
           "ratio": round(direct / table, 2) if table else None,
           "table_wins": wins, "bytes": meta["bytes"]}
    if not quiet:
        print("function kernel  %s   %s   over %s" % (name, meta["expr"], meta["domain"]))
        print("  size            %.1f MB, %d%s grid"
              % (meta["bytes"] / 1e6, meta["grid"],
                 "" if meta["nvars"] == 1 else "^2"))
        print("  accuracy        max %.3e   rms %.3e   over %d off-grid samples"
              % (acc["max_abs"], acc["rms"], acc["samples"]))
        if acc["max_rel"] is not None:
            print("                  worst relative %.3e" % acc["max_rel"])
        print("  compute direct  %8.1f ns/call" % direct)
        print("  table + lerp    %8.1f ns/call" % table)
        if wins:
            print("  VERDICT: the table WINS by %.2fx - use it." % (direct / table))
        else:
            print("  VERDICT: the table LOSES by %.2fx." % (table / direct))
            print()
            print("  WHY, AND WHAT ACTUALLY WORKS.")
            print("  A per-call lookup is Python bytecode - an index, a subtract,")
            print("  a multiply, an add - while the function it replaces is C. In")
            print("  CPython the lookup is therefore SLOWER almost regardless of")
            print("  how expensive the function is: this file's own bench measures")
            print("  math.sin at ~91 ns against a Python lerp at ~1147 ns, and a")
            print("  five-transcendental 2D function still loses at 1024^2.")
            print()
            print("  Tables only win when the lookups happen in BULK at C level.")
            print("  That is the whole reason the field engine stores uint8 and")
            print("  reads a scanline with bytes.translate() instead of indexing")
            print("  per pixel - one C call for 1920 samples rather than 1920")
            print("  interpreted ones.")
            if rng is not None and rng[1] > rng[0]:
                print()
                print("  THIS function's range over the sampled domain is")
                print("  %.4g .. %.4g. Quantised to 256 levels that is a step of" % rng)
                print("  %.4g - if your consumer can accept that, the bulk path is"
                      % ((rng[1] - rng[0]) / 255.0))
                print("  open: store uint8 and translate whole rows at once.")
            print()
            print("  Keep the float table only for determinism or reproducibility.")
    return res


# ---------------------------------------------------------------------------
# 5c. the kernel library
# ---------------------------------------------------------------------------
# THE ONLY WAY A LARGE DISK BUDGET ACTUALLY BUYS SPEED HERE.
#
# Measured on this machine: the pin ceiling is a quarter of MemAvailable, and
# it does not move. Spending 20 GB on ONE table set therefore buys 18.8 GB that
# can never be resident and is read at 202 IOPS off the root USB stick - the
# engine gets SLOWER, not faster, and the build takes 12.9 hours to get there.
#
#     budget    phases   build     pinnable   unpinned
#      2.6 GB     1213    1.7 h     1.19 GB     1.41 GB
#     20.0 GB     9333   12.9 h     1.19 GB    18.81 GB
#
# So the disk holds a LIBRARY of separate kernels instead of one enormous one.
# Each is independently built, verified and swappable; exactly one is active
# and pinned at a time, and the active one always fits under the ceiling. The
# 20 GB is then real capacity - a shelf of precomputed answers - rather than a
# single table whose tail is unreachable.
#
# This is the honest version of "sacrifice storage for speed": storage buys you
# MORE KINDS of precomputed answer, not a bigger one you cannot hold.

LIBRARY_DIR = os.path.join(os.path.dirname(TABLE_DIR), "tcore-lib")


def _lib_path(name: str) -> str:
    """Resolve a kernel name to a directory, refusing anything path-shaped.

    The name indexes a directory this tool creates. It is never joined with
    caller-controlled separators, so `../../etc` is not a traversal - it is
    simply not a legal name and is refused before it reaches the filesystem.
    """
    if not name or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._-]{0,63}", name):
        raise TableError("bad kernel name %r: letters, digits, dot, dash, "
                         "underscore; 1-64 chars" % name)
    return os.path.join(LIBRARY_DIR, name)


def _rm_any(path: str) -> None:
    """Remove a path whether it is a directory, a symlink, or absent.

    shutil.rmtree() REFUSES a symlink - it raises NotADirectoryError rather
    than following or removing it - and with ignore_errors=True that refusal
    is silent. So a stale `tcore.previous` symlink survived every cleanup and
    the next os.rename() onto it failed with ENOTDIR, half way through a
    multi-hour build. Symlinks appeared here the moment the library existed,
    which is why this only started failing after it was introduced.
    """
    if os.path.islink(path) or os.path.isfile(path):
        try:
            os.remove(path)
        except FileNotFoundError:
            pass
        return
    shutil.rmtree(path, ignore_errors=True)


def _swap_dir(stage: str, final_dir: str, prev: str,
              follow_link: bool = False) -> None:
    """Put `stage` where `final_dir` points, keeping the old set until it is in.

    IF final_dir IS A SYMLINK, THE TARGET IS WHAT MUST BE REPLACED.
    Renaming the link itself detaches the live set from the library: the new
    data lands at TABLE_DIR as a real directory and the library kernel keeps
    the OLD contents, so `library list` cheerfully reports the pre-transcode
    size and geometry for a kernel that has just been rebuilt. That happened -
    a toned, packed uhd-1080 verified PASS and the shelf still showed the
    original 689-phase set.

    So: follow the link, swap the directory it points at, and leave the link
    alone. Everything that resolves TABLE_DIR then sees the new data, and the
    kernel stays a kernel.
    """
    # follow_link decides WHICH THING IS REPLACED, and build and optimize need
    # OPPOSITE answers:
    #
    #   optimize  follow_link=True   transcodes the ACTIVE kernel in place, so
    #                                the library entry must be replaced
    #   build     follow_link=False  produces a NEW set, so only the link moves
    #                                and the kernel it pointed at is untouched
    #
    # Getting this wrong is not a small bug. With follow_link on for builds, a
    # `build` while a kernel was active OVERWROTE that kernel: hd1080 ended up
    # holding hd-720's 1280x720 data and its own 1920x1080 volume was gone.
    # Packing is lossy and a build is destructive, so there was nothing to
    # recover - the set had to be rebuilt from scratch.
    target = (os.path.realpath(final_dir)
              if (follow_link and os.path.islink(final_dir)) else final_dir)
    _rm_any(prev)
    if os.path.islink(target) or os.path.isdir(target):
        os.rename(target, prev)
    os.rename(stage, target)
    _rm_any(prev)


def cmd_library_list(quiet: bool = False) -> dict:
    """Every kernel on the shelf, and which one is live."""
    os.makedirs(LIBRARY_DIR, exist_ok=True)
    active = None
    if os.path.islink(TABLE_DIR):
        tgt = os.path.realpath(TABLE_DIR)
        if os.path.dirname(tgt) == os.path.realpath(LIBRARY_DIR):
            active = os.path.basename(tgt)
    out = []
    for name in sorted(os.listdir(LIBRARY_DIR)):
        d = os.path.join(LIBRARY_DIR, name)
        man = os.path.join(d, "manifest.json")
        if not os.path.isfile(man):
            continue
        try:
            with open(man) as fh:
                m = json.load(fh)
            g = m.get("geometry", {})
            out.append({
                "name": name, "active": name == active,
                "bytes": m.get("total_bytes", 0),
                "render": "%sx%s" % (g.get("render_w"), g.get("render_h")),
                "phases": g.get("phases"), "octaves": g.get("octaves"),
                "prewarp": bool(g.get("prewarp")),
                "toned": bool(g.get("toned")),
                "pack4": bool(g.get("pack4")),
            })
        except (OSError, ValueError) as exc:
            out.append({"name": name, "error": str(exc)})
    total = sum(k.get("bytes", 0) for k in out)
    ceiling = pin_ceiling()
    if not quiet:
        print("kernel library  %s" % LIBRARY_DIR)
        print("  %d kernel(s), %.1f MB on disk, pin ceiling %.1f MB"
              % (len(out), total / 1e6, ceiling / 1e6))
        for k in out:
            if "error" in k:
                print("   !  %-18s %s" % (k["name"], k["error"]))
                continue
            fits = "fits" if k["bytes"] <= ceiling else "TOO BIG TO PIN"
            fmt = ("pack4" if k.get("pack4") else
                   "toned" if k.get("toned") else
                   "prewarped" if k["prewarp"] else "row-major")
            print("   %s %-18s %9.1f MB  %-10s %5s phases  %d oct  %-9s %s"
                  % ("*" if k["active"] else " ", k["name"], k["bytes"] / 1e6,
                     k["render"], k["phases"], k["octaves"] or 0, fmt, fits))
        if not out:
            print("   (empty - build one, then: fpms-tcore library add <name>)")
    return {"ok": True, "dir": LIBRARY_DIR, "kernels": out,
            "total_bytes": total, "pin_ceiling": ceiling, "active": active}


def cmd_library_add(name: str, quiet: bool = False) -> dict:
    """Move the CURRENT table set onto the shelf under a name.

    Move, not copy: these sets are gigabytes and the root filesystem is a USB
    stick with finite space. After this the live directory is a symlink into
    the library, so nothing else in the engine has to know the library exists.
    """
    dest = _lib_path(name)
    os.makedirs(LIBRARY_DIR, exist_ok=True)
    if os.path.exists(dest):
        raise TableError("kernel %r already exists - pick another name or "
                         "remove it first" % name)
    if os.path.islink(TABLE_DIR):
        raise TableError("the live set is already a library kernel; build a "
                         "new one before adding it")
    if not os.path.isfile(os.path.join(TABLE_DIR, "manifest.json")):
        raise TableError("no table set at %s to add" % TABLE_DIR)
    os.rename(TABLE_DIR, dest)
    os.symlink(dest, TABLE_DIR)
    if not quiet:
        print("added %r and made it active" % name)
    return {"ok": True, "name": name, "path": dest}


def cmd_library_use(name: str, quiet: bool = False) -> dict:
    """Make one kernel live. Repointing a symlink, so it is instant.

    The holder is NOT restarted here. It has the old set mmapped and mlocked;
    telling it to let go is a separate, deliberate step, because dropping a
    pinned working set is exactly the kind of thing that should not happen as
    a side effect of a list-and-switch command.
    """
    dest = _lib_path(name)
    if not os.path.isfile(os.path.join(dest, "manifest.json")):
        raise TableError("no kernel named %r in %s" % (name, LIBRARY_DIR))
    with open(os.path.join(dest, "manifest.json")) as fh:
        m = json.load(fh)
    size = m.get("total_bytes", 0)
    ceiling = pin_ceiling()
    tmp = TABLE_DIR + ".swap"
    if os.path.lexists(tmp):
        os.remove(tmp)
    os.symlink(dest, tmp)
    os.replace(tmp, TABLE_DIR)          # atomic: never a moment with no set
    if not quiet:
        print("active kernel: %s" % name)
        print("  %.1f MB, ceiling %.1f MB -> %s"
              % (size / 1e6, ceiling / 1e6,
                 "fully pinnable" if size <= ceiling else
                 "larger than the ceiling; the holder will pin a prefix"))
        print("  the holder still has the previous set locked. to switch it:")
        print("    sudo systemctl restart fpms-tcore-resident")
    return {"ok": True, "name": name, "bytes": size, "pin_ceiling": ceiling,
            "fully_pinnable": size <= ceiling}


# ---------------------------------------------------------------------------
# 5d. IAU - the independent accelerator unit
# ---------------------------------------------------------------------------
# WHAT IT IS, PLAINLY.
#
# It is a DISPATCHER over the kernel library. Given what a caller needs - a
# frame size, a quality, a power budget - it picks the kernel that serves it,
# makes that one active, and reports what the choice costs. That is the thing
# that turns a shelf of tables into a unit you can ask for work.
#
# WHAT IT IS NOT, AND CANNOT BE.
#
# It is not a core, and it does not add any. Storage holds charge; it has no
# ALU and no instruction decoder, so a gigabyte cannot become a core no matter
# how it is formatted. This machine has 2 physical cores and 4 threads, fixed
# in silicon. Anything here that claimed otherwise would be a name, not a
# capability, and the first person to profile it would find out.
#
# WHAT IT ACTUALLY BUYS.
#
# For the ONE function that has been precomputed, the CPU stops computing:
# measured 3402x less CPU per frame and 46 J saved per frame. It buys nothing
# for code that has not been precomputed, because no table contains the answer
# to a program that has not run. The honest headline is "this workload is free
# now", not "the laptop got faster".
#
# The unit's job is to make the first sentence true as often as possible: hold
# many precomputed answers, and always have the right one resident.

# ---------------------------------------------------------------------------
# 5e. IAU lanes - parallel accelerator lanes
# ---------------------------------------------------------------------------
# LANES ARE PROCESSES, NOT THREADS, AND THAT IS FORCED.
#
# The render path is one mmap slice and one bytes.translate() per frame. Neither
# releases the GIL, so threads serialise on it exactly as if there were one:
# measured here at 0.97x on two threads and 1.06x on four - noise, not speedup.
#
# Processes do work, because the volume is MAPPED rather than read. Every lane
# mmaps the same file, the page cache backs all of them, and the parent's RSS
# stays at 16 MB with four lanes running. An extra lane costs an address space,
# not another copy of a 2.6 GB table.
#
# MEASURED ON THIS MACHINE (i7-7500U, 2 physical cores, 4 threads):
#
#     serial      71.6 fps
#     2 lanes    127.7 fps   1.79x
#     3 lanes    149.6 fps   2.09x
#     4 lanes     89.3 fps   1.25x   <- SLOWER than three
#
# Four lanes is worse than three. There are two physical cores; the other two
# logical CPUs are hyperthreads sharing the same execution resources, and this
# workload is memory-bound, so the fourth lane adds contention and no
# arithmetic. The default is therefore derived from PHYSICAL cores, not from
# nproc, and it is capped - asking for twenty lanes on a two-core part does not
# produce twenty of anything.

def physical_cores() -> int:
    """Physical cores, not logical CPUs. lscpu-free, /proc only."""
    try:
        seen = set()
        core_id = phys_id = None
        for line in open("/proc/cpuinfo"):
            if line.startswith("core id"):
                core_id = line.split(":")[1].strip()
            elif line.startswith("physical id"):
                phys_id = line.split(":")[1].strip()
            elif not line.strip() and core_id is not None:
                seen.add((phys_id, core_id))
                core_id = phys_id = None
        if core_id is not None:
            seen.add((phys_id, core_id))
        if seen:
            return len(seen)
    except OSError:
        pass
    return max(1, (os.cpu_count() or 2) // 2)


_LANE_CORE = None


def _lane_init() -> None:
    global _LANE_CORE
    _LANE_CORE = TCore()


def _lane_render(job: tuple) -> tuple:
    """Render one frame in this lane. Returns (phase, nbytes, checksum).

    The BYTES ARE NOT RETURNED. A 1920x1080 frame is 2.07 MB and sending it
    back through a pipe costs more than rendering it did - the parallelism
    would be spent on serialisation. A lane that produces frames for a consumer
    should write them where the consumer looks; what comes back here is proof
    of work, not the work.
    """
    phase, w, h = job
    buf = _LANE_CORE.frame_table(phase, w, h)
    return (phase, len(buf), zlib.crc32(buf))


class LanePool:
    """A fixed set of accelerator lanes over one table set."""

    def __init__(self, lanes: int | None = None):
        import multiprocessing as mp
        phys = physical_cores()
        want = phys if lanes is None else int(lanes)
        # Capped at the logical CPU count: more processes than CPUs is queueing
        # dressed up as parallelism, and it makes the numbers look worse, not
        # better.
        self.lanes = max(1, min(want, os.cpu_count() or phys))
        self.requested = lanes
        self.physical = phys
        ctx = mp.get_context("fork")
        self.pool = ctx.Pool(self.lanes, initializer=_lane_init)

    def render(self, phases, w: int | None = None, h: int | None = None) -> list:
        jobs = [(int(p), w, h) for p in phases]
        return self.pool.map(_lane_render, jobs, chunksize=1)

    def close(self) -> None:
        self.pool.close()
        self.pool.join()


def calibrate_lanes(frames: int = 12, quiet: bool = True) -> dict:
    """Find the lane count that is actually fastest, by trying them.

    The right number is NOT derivable from the core count. Measured here it was
    3 on an idle machine and 4 while a build was running, because the workload
    is memory-bound and what matters is how much of the memory system is
    already busy - not how many cores exist. So this measures rather than
    assumes, and the caller keeps the answer.
    """
    core = TCore(); ph = core.phases
    t = time.perf_counter()
    for i in range(frames):
        core.frame_table(i % ph)
    base = time.perf_counter() - t
    core.close()
    results = {}
    for k in range(1, (os.cpu_count() or 2) + 1):
        pool = LanePool(k)
        t = time.perf_counter()
        pool.render([i % ph for i in range(frames)])
        results[k] = time.perf_counter() - t
        pool.close()
    best = min(results, key=lambda k: results[k])
    if not quiet:
        print("calibrating lanes (%d frames each)" % frames)
        for k in sorted(results):
            print("  %d lane(s)  %6.3f s  %.2fx%s"
                  % (k, results[k], base / results[k], "  <- best" if k == best else ""))
    return {"ok": True, "best": best, "baseline_s": round(base, 3),
            "timings": {k: round(v, 3) for k, v in results.items()},
            "loadavg": round(os.getloadavg()[0], 2)}


def cmd_lanes(lanes: int | None, frames: int, quiet: bool = False) -> dict:
    """Measure the lane pool against a single-lane baseline."""
    core = TCore()
    ph = core.phases
    t = time.perf_counter()
    for i in range(frames):
        core.frame_table(i % ph)
    serial = time.perf_counter() - t
    core.close()

    pool = LanePool(lanes)
    t = time.perf_counter()
    out = pool.render([i % ph for i in range(frames)])
    par = time.perf_counter() - t
    n = pool.lanes
    phys = pool.physical
    pool.close()

    speedup = serial / par if par > 0 else 0.0
    res = {"ok": True, "lanes": n, "physical_cores": phys,
           "logical_cpus": os.cpu_count(), "frames": frames,
           "serial_s": round(serial, 3), "parallel_s": round(par, 3),
           "serial_fps": round(frames / serial, 1) if serial else None,
           "parallel_fps": round(frames / par, 1) if par else None,
           "speedup": round(speedup, 2),
           "rendered": len(out)}
    if not quiet:
        print("IAU lanes")
        print("  hardware        %d physical core(s), %d logical CPU(s)"
              % (phys, os.cpu_count()))
        if pool.requested is not None and pool.requested != n:
            print("  requested %d -> using %d: there are only %d logical CPUs, and"
                  % (pool.requested, n, os.cpu_count()))
            print("                 more processes than CPUs is queueing, not parallelism")
        print("  lanes           %d" % n)
        print("  1 lane          %6.2f s   %5.1f fps" % (serial, frames / serial))
        print("  %d lanes         %6.2f s   %5.1f fps   %.2fx"
              % (n, par, frames / par, speedup))
        print("  frames rendered %d, checksummed in-lane" % len(out))
        print("                  (the bytes are not piped back: a 2 MB frame")
        print("                   costs more to send than to render)")
        if os.getloadavg()[0] > phys * 1.5:
            print("  LOAD %.1f - the machine is busy, so this measurement is not"
                  % os.getloadavg()[0])
            print("       a clean one. Re-run it quiet for a number worth keeping.")
    return res


def _score(k: dict, want_w: int, want_h: int, min_oct: int, ceiling: int) -> tuple:
    """Rank one kernel against a request. Lower is better.

    Ordered by what actually costs the operator something:
      1. RESIDENCY first. A kernel that does not fit the pin ceiling is
         evictable, and an evictable table read from the root USB stick at
         202 IOPS is the slow path this whole engine exists to avoid.
      2. Then resolution distance - upscaling a smaller kernel is cheap, so
         being under is penalised less than being over.
      3. Then octaves, then size, as tie-breaks.
    """
    try:
        kw, kh = (int(x) for x in str(k.get("render", "0x0")).split("x"))
    except ValueError:
        return (9, 9, 9, 9)
    fits = 0 if k.get("bytes", 0) <= ceiling else 1
    if kw >= want_w and kh >= want_h:
        dist = (kw - want_w) + (kh - want_h)          # over: mild penalty
    else:
        dist = ((want_w - kw) + (want_h - kh)) * 3    # under: needs upscale
    oct_gap = max(0, min_oct - int(k.get("octaves") or 0))
    return (fits, oct_gap, dist, k.get("bytes", 0))


def cmd_iau(width: int, height: int, min_octaves: int = 0,
            apply_it: bool = False, quiet: bool = False,
            fit: bool = False) -> dict:
    """Choose the kernel that serves this request, and optionally make it live.

    With `fit`, also report the packing that would make the chosen kernel fully
    resident. That is the engine negotiating its own accuracy against the pin
    ceiling - the one trade on this machine that is always worth making,
    because the alternative to being in RAM is the root USB stick at 202 IOPS.
    """
    lib = cmd_library_list(quiet=True)
    kernels = [k for k in lib["kernels"] if "error" not in k]
    ceiling = lib["pin_ceiling"]
    if not kernels:
        raise TableError("the library is empty - build kernels first "
                         "(bash ~/fpms-dev/accel/build-library.sh)")

    ranked = sorted(kernels, key=lambda k: _score(k, width, height, min_octaves, ceiling))
    best = ranked[0]
    resident = best["bytes"] <= ceiling

    if not quiet:
        print("IAU  request %dx%d, >=%d octaves" % (width, height, min_octaves))
        print("     %d kernel(s) on the shelf, pin ceiling %.0f MB"
              % (len(kernels), ceiling / 1e6))
        for k in ranked[:5]:
            mark = "->" if k is best else "  "
            print("  %s %-14s %-11s %d oct %8.0f MB  %s"
                  % (mark, k["name"], k["render"], k.get("octaves") or 0,
                     k["bytes"] / 1e6,
                     "fully resident" if k["bytes"] <= ceiling else "would be partial"))
        if not resident:
            print("     NOTE: the best match is larger than the ceiling, so only a")
            print("     prefix can be locked. The tail is warm page cache on the")
            print("     root USB stick and the kernel may reclaim it.")

    out = {"ok": True, "chosen": best["name"], "render": best["render"],
           "octaves": best.get("octaves"), "bytes": best["bytes"],
           "fully_resident": resident, "pin_ceiling": ceiling,
           "considered": [k["name"] for k in ranked]}

    if fit:
        cur_bits = 4 if best.get("pack4") else 8
        raw = best["bytes"] * 8 // cur_bits          # size it would be unpacked
        want = choose_packing(raw, ceiling)
        out["current_packing"] = cur_bits
        out["fit_packing"] = want
        out["fit_bytes"] = raw * want // 8
        out["fit_error"] = {8: 0, 4: 15, 2: 63}[want]
        if not quiet:
            print()
            print("  FIT: %s is %.0f MB at pack%d; the ceiling is %.0f MB."
                  % (best["name"], best["bytes"] / 1e6, cur_bits, ceiling / 1e6))
            if want == cur_bits and resident:
                print("       Already the finest packing that fits. Nothing to do.")
            elif want < cur_bits:
                print("       pack%d would make it %.0f MB - fully resident - at a"
                      % (want, raw * want // 8 / 1e6))
                print("       cost of about %d/255 accuracy." % out["fit_error"])
                print("       fpms-tcore library use %s && fpms-tcore optimize --tone --pack%d"
                      % (best["name"], want))
            else:
                # want > cur_bits means a COARSER packing is in use than the
                # ceiling requires. More bits per phase is BETTER accuracy, so
                # this is an upgrade available - the first version of this
                # message said the opposite and would have talked an operator
                # out of a free quality gain.
                print("       There is room to spare: pack%d would be %.0f MB and"
                      % (want, raw * want // 8 / 1e6))
                print("       lossless (0/255 instead of %d/255). That needs the"
                      % {8: 0, 4: 15, 2: 63}[cur_bits])
                print("       source, so it is a note for the next build, not a")
                print("       transcode - packing throws bits away and they do")
                print("       not come back.")

    if apply_it and not best.get("active"):
        cmd_library_use(best["name"], quiet=quiet)
        out["activated"] = True
    elif apply_it:
        out["activated"] = False
        if not quiet:
            print("     already active")
    return out


# ---------------------------------------------------------------------------
# 5e2. APC - store keyframes, reconstruct the rest
# ---------------------------------------------------------------------------
# THE BIGGEST COMPRESSION IN THIS ENGINE, AND IT IS NOT A CODEC.
#
# The animation advances z by PHASE_NUM/PHASE_DEN of a lattice cell per phase -
# 7/20 here - and fbm is smooth in z. So consecutive planes are not merely
# similar, they are very nearly COLLINEAR: a phase between two stored ones can
# be reconstructed by interpolating them.
#
# MEASURED at 512x384 over 96 phases, sampling every keyframe interval across
# the whole range (a result that only holds near phase 0 is not a result):
#
#     keyframes every   max err   mean err   pixels > 3/255
#          2 ( 2x)       2/255     0.254        0.000%
#          4 ( 4x)       2/255     0.308        0.000%
#          8 ( 8x)       5/255     0.559        0.036%
#         12 (12x)       8/255     1.042        3.291%
#         16 (16x)      14/255     1.683       16.666%
#
# THOSE ARE FIELD NUMBERS, AND THE FIELD IS NOT THE IMAGE.
#
# The tone curve is nonlinear and steep in places, so it amplifies field error
# by roughly 6-15x. Measured end to end against the compute reference, on the
# rendered frame:
#
#     APC stride 2    2.0x smaller    12/255
#     APC stride 4    ~3x smaller     18/255
#     APC stride 8    4.0x smaller    33/255
#     pack4           2.0x smaller    15/255
#
# So APC is COMPARABLE to pack4, not four times better - it edges it at stride
# 2 and trades accuracy for compression beyond that. The first version of this
# comment quoted the field numbers and claimed "four times the compression at a
# third of the error", which was measuring the wrong thing.
#
# WHAT IT COSTS: a non-keyframe phase needs a per-pixel interpolation, which is
# swar_lerp - about 60 ms for a 1920x1080 plane against 0.193 ms to read a
# stored one. Keyframes themselves stay free. So this trades frame time for
# residency, and on this machine that trade is usually right: everything past
# the pin ceiling is read from a USB stick at 202 IOPS.
#
# IT MUST BE APPLIED TO THE RAW FIELD. On a toned volume the per-phase tone
# curve dominates and the collinearity vanishes - measured mean delta 38/255
# toned against 1.09/255 raw. Tone AFTER reconstructing, never before.

def apc_keyframes(phases: int, stride: int) -> int:
    """How many keyframes a phase count needs.

    One per stride, PLUS a trailing one: reconstructing the last phases of the
    final interval needs the keyframe past them. Without it the tail of the
    animation interpolates against whatever bytes follow the volume - a silent
    wrap, not an error, which is the worst kind.
    """
    return (phases + stride - 1) // stride + 1


def apc_weight(k: int, stride: int) -> int:
    """Interpolation weight for phase offset k, as swar_lerp's 0..256."""
    return (k * 256) // stride


def apc_reconstruct(a: bytes, b: bytes, k: int, stride: int) -> bytes:
    """Phase base+k from its two surrounding keyframes."""
    if k == 0:
        return a
    return swar_lerp(a, b, apc_weight(k, stride))


# ---------------------------------------------------------------------------
# 5f. PACK4 - two phases per plane, extracted by the translate we already do
# ---------------------------------------------------------------------------
# The pin ceiling is the binding constraint on this machine and it does not
# move: a quarter of MemAvailable, about 1.5 GB. Everything past it is warm
# page cache on a USB stick at 202 IOPS. So the question that matters is not
# "how fast is a frame" but "how much of the animation is in RAM".
#
# THE TRICK: a translate LUT can extract a nibble AND rescale it in one pass.
# Two phases are stored in one plane - high nibble, low nibble - and a frame is
# still exactly ONE bytes.translate(), the same C call the engine already made.
# Nothing is added to the decode path; the plane is simply half the size.
#
# MEASURED at 1920x1080:
#     8-bit toned    720 phases resident   0.193 ms/frame
#     pack4         1440 phases resident   1.701 ms/frame   error +14/255
#
# So it is a real trade, and which way it goes depends entirely on whether the
# set fits: 8-bit is 9x faster per frame WHEN IT FITS, and pack4 wins when it
# does not, because the alternative is reading the overflow off the stick.
# The IAU is the thing that should choose, which is why this is a mode and not
# a replacement.

# THE PACKING LADDER. One translate extracts ANY bit-field from a byte and
# rescales it, so the number of phases per plane is a free parameter - the
# decode cost is one translate either way. Measured at 1920x1080:
#
#     scheme  phases/byte  plane      decode    max error
#     pack8       1        2.07 MB    ~4.6 ms     0/255
#     pack4       2        1.04 MB    ~5.5 ms    15/255
#     pack2       4        0.52 MB    ~4.1 ms    63/255
#
# Residency scales linearly and the decode does not move. Accuracy is the only
# thing being spent, which makes this a dial the engine can turn ITSELF: pick
# the finest packing that still fits under the pin ceiling. A kernel that fits
# in locked RAM at 5 ms a frame beats one that does not at 0.19 ms, because
# the alternative to "resident" is the root USB stick at 202 IOPS.
#
# pack2 is included for completeness and is rarely the right answer: 63/255 is
# a quarter of the range and shows as banding. The useful rungs are 8 and 4.

def pack_luts(bits: int) -> list:
    """Extraction LUTs for `8 // bits` phases sharing one byte."""
    if bits not in (2, 4, 8):
        raise TableError("packing must be 8, 4 or 2 bits per phase; got %r" % bits)
    per = 8 // bits
    lvl = (1 << bits) - 1
    return [bytes((((v >> (bits * (per - 1 - k))) & lvl) * 255) // lvl
                  for v in range(256))
            for k in range(per)]


def pack_planes(planes: list, bits: int) -> bytes:
    """Combine `8 // bits` planes into one, most-significant field first."""
    per = 8 // bits
    if len(planes) != per:
        raise TableError("pack%d needs %d planes, got %d" % (bits, per, len(planes)))
    n = len(planes[0])
    for pl in planes:
        if len(pl) != n:
            raise TableError("pack%d needs equal planes (%d vs %d)" % (bits, n, len(pl)))
    if bits == 8:
        return planes[0]
    sh = 8 - bits
    if per == 2:
        a, b = planes
        return bytes(((x >> sh) << bits) | (y >> sh) for x, y in zip(a, b))
    a, b, c, d = planes
    return bytes(((w >> sh) << 6) | ((x >> sh) << 4) | ((y >> sh) << 2) | (z >> sh)
                 for w, x, y, z in zip(a, b, c, d))


def choose_packing(bytes_total: int, ceiling: int) -> int:
    """The finest packing that fits under the ceiling. 8 if it already does.

    This is the engine deciding its own accuracy so it can stay in RAM, which
    is the one trade on this machine that is always worth making.
    """
    for bits in (8, 4, 2):
        if bytes_total * bits // 8 <= ceiling:
            return bits
    return 2


PACK4_HI = bytes(((v >> 4) * 255) // 15 for v in range(256))
PACK4_LO = bytes(((v & 15) * 255) // 15 for v in range(256))


def pack4_plane(a: bytes, b: bytes) -> bytes:
    """Two 8-bit planes -> one plane, 4 bits each. Build-time only."""
    if len(a) != len(b):
        raise TableError("pack4 needs equal planes (%d vs %d)" % (len(a), len(b)))
    return bytes(((x >> 4) << 4) | (y >> 4) for x, y in zip(a, b))


def cmd_optimize(quiet: bool = False, tone: bool = False,
                 pack4: bool = False, fit: bool = False,
                 apc: int = 0) -> dict:
    """Bake the per-row domain warp into the stored volume.

    NOT A REBUILD. The warp is an integer row shift, so this is a pure copy:
    every byte already exists, it just moves. No noise is evaluated, which is
    the whole point - regenerating this volume takes half an hour and this
    takes as long as it takes to read and write it once.

    What it buys, measured at 1920x1080:

        row-wise, warp applied per frame     7.42 ms/frame   135 fps
        prewarped, one slice + one translate 3.33 ms/frame   300 fps

    and the volume gets SMALLER: a prewarped plane needs no WARP_MAX margin to
    slide inside, so it is w*h rather than (w+64)*h.

    The staging-and-swap rule from cmd_build applies here too: interrupting
    this costs the transcode and leaves the original volume untouched.
    """
    global TABLE_DIR
    log = (lambda *a: None) if quiet else (lambda *a: print(*a, flush=True))
    core = TCore()
    if core.prewarp and (core.toned or not tone):
        log("already %s - nothing to do"
            % ("toned and prewarped" if core.toned else "prewarped"))
        return {"ok": True, "already": True}

    final_dir = TABLE_DIR
    stage = final_dir + ".building"
    prev = final_dir + ".previous"
    _rm_any(stage)
    os.makedirs(stage, exist_ok=True)

    phases, w, h = core.phases, RENDER_W, RENDER_H

    # --fit: let the engine pick its own packing. The finest one that still
    # fits under the pin ceiling, because residency is worth more than
    # precision on this machine and precision is the only thing being spent.
    #
    # This exists because the alternative - a human choosing --pack4 once and
    # every later kernel inheriting it - produced exactly the wrong answer:
    # uhd-1080 sat at pack4 paying 15/255 of accuracy while pack8 would have
    # fit with 140 MB to spare. Packing throws bits away and they do not come
    # back, so the decision has to be made at build time, from the numbers.
    if apc:
        if tone:
            raise TableError(
                "APC cannot be combined with --tone. Keyframes must stay RAW: "
                "the per-phase tone curve destroys the collinearity APC "
                "depends on (measured mean delta 1.09/255 raw vs 38/255 "
                "toned). The curve is applied after reconstruction instead.")
        if pack4:
            raise TableError("APC and --pack4 are not combined yet: the lerp "
                             "would run on packed nibbles. Pick one.")
        if core.prewarp:
            raise TableError(
                "this volume is already prewarped and APC needs the raw "
                "unwarped field - the row shift is per-phase, so interpolating "
                "prewarped keyframes averages two different warps. Rebuild, "
                "then apply --apc to the fresh volume.")
        if not 2 <= apc <= 32:
            raise TableError("APC stride %d out of range (2..32). Measured on "
                             "this field: stride 8 costs 5/255, stride 16 "
                             "costs 14/255." % apc)
    if fit:
        unpacked = phases * w * h
        want = choose_packing(unpacked, pin_ceiling())
        pack4 = (want == 4)
        if not quiet:
            log("  fit: %d phases x %d x %d unpacked is %.0f MB, ceiling %.0f MB "
                "-> pack%d" % (phases, w, h, unpacked / 1e6,
                               pin_ceiling() / 1e6, want))
            if want == 2:
                log("       NOTE pack2 costs about 63/255 - a quarter of the")
                log("       range, visible as banding. Consider fewer phases")
                log("       instead of coarser samples.")
    if pack4:
        # Two phases share a plane, so an odd count would leave one half
        # undefined and a reader would have no way to know. Drop it.
        if phases % 2:
            log("  pack4 stores 2 phases per plane; dropping the odd last "
                "phase, %d -> %d" % (phases, phases - 1))
            phases -= 1
        if phases < 2:
            raise TableError("pack4 needs at least 2 phases")
    # THE SOURCE MAY ALREADY BE PREWARPED, and then it is NOT SW x SH with a
    # per-row offset - it is w x h contiguous. Applying the warp slicing to an
    # already-prewarped volume reads past the end of every row and returns
    # short or empty planes. The symptom was "pack4 needs equal planes
    # (1605314 vs 0)" AFTER a transcode that had otherwise run to completion
    # and reported success - so the reader must be chosen from what the source
    # actually is, not from what a fresh build would have produced.
    src_prewarped = bool(core.prewarp)
    src_plane_in = (w * h) if src_prewarped else (SH * SW)
    src_plane, dst_plane = src_plane_in, h * w
    what = []
    if not src_prewarped:
        what.append("prewarp")
    if tone:
        what.append("tone")
    if pack4:
        what.append("pack4")
    out_planes = (phases // 2) if pack4 else phases
    log("%s %d phases: %d x %d, %.1f MB -> %.1f MB"
        % ("+".join(what) or "copy", phases, w, h,
           phases * src_plane_in / 1e6, out_planes * dst_plane / 1e6))

    fm, fb, warp = core.field_mm, core.field_base, core.warp
    tmp = os.path.join(stage, "field.tbl.part")
    crc = 0
    t0 = time.monotonic()
    with open(tmp, "wb") as fh:
        fh.write(b"\x00" * HEADER_SIZE)
        pending = None
        for p in range(phases):
            base = p * src_plane_in + fb
            wb = p * SH
            # One row-shifted slice per row, joined once. The join is what makes
            # the destination contiguous, which is the entire point.
            if src_prewarped:
                buf = fm[base:base + w * h]      # already contiguous
            else:
                buf = b"".join([fm[(base + y * SW + warp[wb + y]):
                                   (base + y * SW + warp[wb + y]) + w]
                                for y in range(h)])
            if tone:
                # ONE translate per PLANE at build time replaces one per frame
                # for the life of the table. The curve is per-phase, and each
                # phase has its own plane, so baking it in loses nothing but
                # the ability to swap palettes without rebuilding.
                buf = buf.translate(core.xfer[p * 256:p * 256 + 256])
            if apc and (p % apc) != 0 and p != phases - 1:
                continue                      # not a keyframe - not stored
            if apc:
                # RAW and UNWARPED: see render_table. Store the source plane
                # exactly as built, warp margin and all.
                buf = fm[base:base + SH * SW]
            if pack4:
                # Hold the even phase, pack it with the odd one, write once.
                if pending is None:
                    pending = buf
                    continue
                buf = pack4_plane(pending, buf)
                pending = None
            fh.write(buf)
            crc = zlib.crc32(buf, crc)
            if not quiet and (p + 1) % 128 == 0:
                el = time.monotonic() - t0
                log("  %5d/%d  %.0f s elapsed, %.0f s left"
                    % (p + 1, phases, el, el / (p + 1) * (phases - p - 1)))
        fh.flush()
        os.fsync(fh.fileno())
    if apc:
        stored_planes = apc_keyframes(phases, apc)
        dst_plane = SH * SW                  # keyframes keep the warp margin
    elif pack4:
        stored_planes = phases // 2
    else:
        stored_planes = phases
    # APC keyframes keep the SW x SH source layout (warp margin included),
    # everything else is the rendered w x h.
    hdr_dims = (stored_planes, SH, SW) if apc else (stored_planes, h, w)
    hdr = pack_header("field", "u1", hdr_dims, 1.0 / 255.0, -0.5,
                      0, "row", stored_planes * dst_plane, crc)
    with open(tmp, "r+b") as fh:
        fh.seek(0)
        fh.write(hdr)
        fh.flush()
        os.fsync(fh.fileno())
    os.replace(tmp, os.path.join(stage, "field.tbl"))

    # Everything else is carried over untouched - the scalar tables, the warp
    # table (render_compute still needs it) and the Morton twin are unchanged.
    for name in ("sin", "exp", "perm", "grad", "warp", "xfer", "fieldz"):
        src = os.path.join(final_dir, name + ".tbl")
        if os.path.isfile(src):
            shutil.copy2(src, os.path.join(stage, name + ".tbl"))

    man = dict(core.manifest)
    man["geometry"] = dict(man["geometry"])
    man["geometry"]["prewarp"] = not apc   # APC keeps the raw unwarped layout
    man["geometry"]["phases"] = phases
    if tone:
        man["geometry"]["toned"] = True
    if pack4:
        man["geometry"]["pack4"] = True
    if apc:
        man["geometry"]["apc"] = apc
    man["tables"] = dict(man["tables"])
    man["tables"]["field"] = dict(man["tables"]["field"])
    man["tables"]["field"]["file_bytes"] = HEADER_SIZE + stored_planes * dst_plane
    man["total_bytes"] = sum(e["file_bytes"] for e in man["tables"].values())
    man["prewarped_at"] = time.time()
    man["prewarp_s"] = round(time.monotonic() - t0, 2)
    with open(os.path.join(stage, "manifest.json"), "w") as fh:
        json.dump(man, fh, indent=1)

    core.close()
    # A transcode rewrites the set that is active. If that is a library kernel,
    # the kernel is what must be replaced - otherwise the new data detaches and
    # the shelf silently keeps the old contents.
    _swap_dir(stage, final_dir, prev, follow_link=True)
    log("prewarped in %.1f s -> %.1f MB" % (man["prewarp_s"], man["total_bytes"] / 1e6))
    return man


def cmd_verify(quiet: bool = False) -> dict:
    log = (lambda *a: None) if quiet else (lambda *a: print(*a, flush=True))
    out = {"ok": True, "tables": {}, "errors": []}
    core = TCore(verify_crc=False)
    try:
        for name, t in sorted(core.tables.items()):
            t0 = time.monotonic()
            try:
                t.verify()
                ok, why = True, "crc ok"
            except TableError as exc:
                ok, why = False, str(exc)
                out["ok"] = False
                out["errors"].append(str(exc))
            ms = (time.monotonic() - t0) * 1000.0
            out["tables"][name] = {"ok": ok, "why": why, "bytes": t.length,
                                   "dims": list(t.meta["dims"]),
                                   "dtype": t.meta["dtype"], "layout": t.meta["layout"],
                                   "crc_ms": round(ms, 1)}
            log("  %-7s %-9s %-7s %10d B  %s  (%.0f ms)"
                % (name, "x".join(str(d) for d in t.meta["dims"]), t.meta["dtype"],
                   t.length, "OK" if ok else "FAIL: " + why, ms))

        log("accuracy of the scalar tables against math.*")
        acc = measure_scalar_accuracy(core.scalar)
        out["accuracy"] = acc
        for k in ("sin", "exp_neg"):
            log("  %-8s max %.3e  rms %.3e  over %d off-grid samples"
                % (k, acc[k]["max_abs"], acc[k]["rms"], acc[k]["samples"]))
        b = acc["bounds"]
        log("  derived: interpolation <= %.3e (sin), quantisation <= %.3e"
            % (b["sin_interp_le"], b["int16_quantisation_le"]))
        tol = 1.6e-5
        for k in ("sin", "exp_neg"):
            if acc[k]["max_abs"] > tol:
                out["ok"] = False
                out["errors"].append("%s max error %.3e exceeds the derived bound %.3e"
                                     % (k, acc[k]["max_abs"], tol))

        log("field quantisation, measured on a rendered frame")
        ph = min(3, core.phases - 1)
        a = core.frame_compute(ph)
        b2 = core.frame_table(ph)
        err = image_error(a, b2)
        out["field_error"] = err
        log("  max %d/255   rms %.3f/255   %.2f%% of pixels differ"
            % (err["max_abs"], err["rms"], err["differing_pct"]))
        out["residency"] = core.residency()
    finally:
        core.close()
    return out


def image_error(a: bytes, b: bytes) -> dict:
    if len(a) != len(b):
        return {"max_abs": None, "rms": None, "differing_pct": None,
                "why": "size mismatch %d vs %d" % (len(a), len(b))}
    mx = 0
    acc = 0
    diff = 0
    for x, y in zip(a, b):
        d = x - y
        if d:
            diff += 1
            if d < 0:
                d = -d
            if d > mx:
                mx = d
            acc += d * d
    n = len(a)
    return {"max_abs": mx, "rms": round(math.sqrt(acc / n), 4),
            "differing_pct": round(100.0 * diff / n, 2), "pixels": n,
            "rms_pct_of_range": round(100.0 * math.sqrt(acc / n) / 255.0, 3)}


# ---------------------------------------------------------------------------
# 8. the measurement that decides whether any of this is real
# ---------------------------------------------------------------------------

def energy_probe() -> dict:
    """Package energy, or the precise reason there is none.

    Three routes were checked on this machine and all three are shut:
      * /sys/class/powercap/intel-rapl:0/energy_uj is mode 0400 root
      * /proc/sys/kernel/perf_event_paranoid is 3, so the unprivileged
        power/energy-pkg perf event is refused as well
      * BAT0/power_now reads 0 while the machine is on AC
    So joules_per_frame is None. It is NOT estimated from a nameplate TDP and
    it is NOT printed as 0; the UI shows "--". What is reported instead is CPU
    time, which is the quantity the package energy would be proportional to.
    """
    uj, why = rapl_energy_uj()
    paranoid = None
    try:
        with open("/proc/sys/kernel/perf_event_paranoid") as fh:
            paranoid = int(fh.read().strip())
    except (OSError, ValueError):
        pass
    bat = {}
    for name in ("status", "power_now"):
        try:
            with open("/sys/class/power_supply/BAT0/" + name) as fh:
                bat[name] = fh.read().strip()
        except OSError:
            pass
    reasons = []
    if uj is None:
        reasons.append("RAPL: " + why + " (PLATYPUS/CVE-2020-8694 hardening)")
        if helper_available():
            reasons.append("cortex-helper socket IS present: power.energy will be used")
        else:
            reasons.append("energy needs cortex-helper (%s absent)" % CORTEX_SOCK)
    if paranoid is not None and paranoid > 0 and uj is None:
        reasons.append("perf_event_paranoid=%d blocks power/energy-pkg for non-root" % paranoid)
    if bat.get("power_now") in ("0", None) and uj is None:
        reasons.append("BAT0 power_now=%s (on AC, so no discharge to integrate)"
                       % bat.get("power_now", "absent"))
    return {"rapl_uj": uj, "rapl_wrap_uj": rapl_wrap_uj(),
            "perf_event_paranoid": paranoid, "battery": bat,
            "available": uj is not None,
            "why_unavailable": None if uj is not None else "; ".join(reasons)}


CORTEX_SOCK = "/run/fpms/cortex.sock"
ENERGY_GUARD_S = 0.25          # the helper's side-channel guard window
ENERGY_WINDOW_S = 1.5          # comfortably past it, never near it


def helper_call(verb: str, params: dict | None = None, timeout: float = 5.0) -> dict:
    """One request to cortex-helper over its UNIX socket.

    RAPL is mode 0400 root on this kernel (the PLATYPUS / CVE-2020-8694
    hardening), so the ONLY honest route to package energy here is the
    helper's `power.energy` verb, which reads the counter root-side and hands
    back an average over the window. We do not try to work around the
    permission and we do not start the helper - if the socket is absent, the
    answer is "--".
    """
    import socket
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.settimeout(timeout)
    try:
        s.connect(CORTEX_SOCK)
        s.sendall((json.dumps({"verb": verb, "params": params or {}}) + "\n").encode())
        buf = b""
        while b"\n" not in buf and len(buf) < 65536:
            chunk = s.recv(4096)
            if not chunk:
                break
            buf += chunk
        return json.loads(buf.decode("utf-8", "replace").strip() or "{}")
    finally:
        s.close()


def helper_available() -> bool:
    return os.path.exists(CORTEX_SOCK)


def energy_session(run_compute, run_table) -> dict:
    """Package joules per frame for both paths, via cortex-helper.

    Shape: prime, idle window, compute window, table window. Each window is at
    least ENERGY_WINDOW_S so the helper's 0.25 s side-channel guard is never
    even approached.

    Two honesty notes that are part of the result, not footnotes:

    * RAPL package power is the WHOLE PACKAGE, not this process. Whatever else
      the machine is doing lands in the same number. So an idle baseline is
      measured first and both a gross and a baseline-subtracted joules/frame
      are reported. On a busy machine the baseline-subtracted figure is the
      one that means anything, and if the load average moved between windows
      neither of them does.
    * the helper's counter state is per-domain and shared between callers, so
      another client reading `power.energy` mid-run would silently shorten our
      window. Every reading is therefore checked against our own wall clock
      and flagged if the two disagree.
    """
    if not helper_available():
        return {"available": False,
                "why": "energy needs cortex-helper: RAPL is root-only on this "
                       "kernel (%s is mode 0400 root) and the helper's socket %s "
                       "is not present. Not estimated, not guessed."
                       % ("/sys/class/powercap/intel-rapl:0/energy_uj", CORTEX_SOCK)}
    # The helper's counter state is shared between clients, so our priming call
    # can itself be refused as "too soon" if something else read the domain a
    # moment ago. Wait out the guard window and try once more - that RESPECTS
    # the guard, it does not route around it.
    prime = None
    for attempt in range(2):
        try:
            prime = helper_call("power.energy", {"domain": "package"})
        except OSError as exc:
            return {"available": False, "why": "cortex-helper socket present but not "
                                               "answering: %s" % exc}
        if prime.get("ok"):
            break
        if "too soon" in str(prime.get("error", "")) and attempt == 0:
            time.sleep(ENERGY_GUARD_S + 0.15)
            continue
        break
    if not prime or not prime.get("ok"):
        return {"available": False, "why": "helper refused power.energy: %s"
                                           % (prime or {}).get("error")}

    def window(label, work):
        t0 = time.perf_counter()
        frames = work(ENERGY_WINDOW_S)
        wall = time.perf_counter() - t0
        try:
            r = helper_call("power.energy", {"domain": "package"})
        except OSError as exc:
            return {"label": label, "ok": False, "error": str(exc)}
        if not r.get("ok"):
            return {"label": label, "ok": False, "error": r.get("error")}
        secs = r.get("seconds")
        drift = abs((secs or 0) - wall) / wall if wall else 1.0
        return {"label": label, "ok": True, "watts": r.get("watts"),
                "joules": r.get("joules"), "helper_seconds": secs,
                "our_seconds": round(wall, 3), "frames": frames,
                "joules_per_frame": (r["joules"] / frames) if frames and r.get("joules") else None,
                "window_agrees": drift < 0.10,
                "loadavg": loadavg()[0]}

    idle = window("idle", lambda s: (time.sleep(s), 0)[1])
    comp = window("compute", run_compute)
    tab = window("table", run_table)

    out = {"available": True, "idle": idle, "compute": comp, "table": tab,
           "domain": "package"}
    if idle.get("ok") and comp.get("ok") and tab.get("ok"):
        iw = idle["watts"] or 0.0
        for k, w in (("compute", comp), ("table", tab)):
            if w["frames"] and w["watts"] is not None and w["our_seconds"]:
                out[k + "_joules_per_frame_gross"] = w["joules"] / w["frames"]
                out[k + "_joules_per_frame_net"] = max(
                    0.0, (w["watts"] - iw)) * w["our_seconds"] / w["frames"]
        if "compute_joules_per_frame_net" in out and "table_joules_per_frame_net" in out:
            out["joules_saved_per_frame_net"] = (out["compute_joules_per_frame_net"]
                                                 - out["table_joules_per_frame_net"])
            out["joules_saved_per_frame_gross"] = (out["compute_joules_per_frame_gross"]
                                                   - out["table_joules_per_frame_gross"])
        out["trustworthy"] = bool(
            idle.get("window_agrees") and comp.get("window_agrees")
            and tab.get("window_agrees")
            and abs(comp["loadavg"] - idle["loadavg"]) < 0.5)
        if not out["trustworthy"]:
            out["caveat"] = ("the windows or the load average moved between "
                             "measurements - package power includes everything else "
                             "running, so treat these joules as indicative only")
    return out


def _timed(fn, iters: int) -> dict:
    """Wall AND CPU time. On a 2-core box under load the two diverge, and only
    the CPU number is a property of the code rather than of the neighbours."""
    r0 = rusage_snapshot()
    t0 = time.perf_counter()
    last = None
    for i in range(iters):
        last = fn(i)
    wall = time.perf_counter() - t0
    r1 = rusage_snapshot()
    cpu = (r1["utime"] - r0["utime"]) + (r1["stime"] - r0["stime"])
    return {"iters": iters, "wall_s": wall, "cpu_s": cpu,
            "minflt": r1["minflt"] - r0["minflt"],
            "majflt": r1["majflt"] - r0["majflt"], "last": last}


def micro_scalar(core: "TCore", n: int = 60000) -> dict:
    """The honest negative result: in CPython a Python-level table lookup is
    SLOWER than the C builtin it replaces."""
    st = core.scalar
    sin_l = st.sin_lerp
    msin = math.sin
    xs = [i * 1e-4 + 0.37 for i in range(n)]
    t0 = time.perf_counter()
    s = 0.0
    for x in xs:
        s += msin(x)
    d_math = time.perf_counter() - t0
    t0 = time.perf_counter()
    s = 0.0
    for x in xs:
        s += sin_l(x)
    d_tab = time.perf_counter() - t0
    ratio = d_tab / d_math if d_math else None
    return {"math_ns": d_math / n * 1e9, "table_ns": d_tab / n * 1e9,
            "ratio_table_over_math": round(ratio, 2) if ratio else None,
            "verdict": ("table LOSES: a lookup written in Python bytecode costs more "
                        "interpreter work than the C builtin saves. The engine therefore "
                        "never does per-pixel lookups in Python - it does them in bulk "
                        "with bytes.translate().")
                       if ratio and ratio > 1 else
                       "table wins at this table size"}


def micro_gradient_table(core: "TCore", n: int = 40000) -> dict:
    """The positive table result: the permutation + gradient tables that
    gradient noise is built on DO pay, even in pure Python, because the thing
    they replace is trigonometry rather than an index."""
    perm = core.noise.perm
    gxl, gyl, gzl = core.noise.gx, core.noise.gy, core.noise.gz
    dx = dy = dz = 0.37
    t0 = time.perf_counter()
    s = 0.0
    for i in range(n):
        h = perm[i & 255] & 15
        s += gxl[h] * dx + gyl[h] * dy + gzl[h] * dz
    d_tab = time.perf_counter() - t0
    k = 2.0 * math.pi / 16.0
    cos, sin = math.cos, math.sin
    t0 = time.perf_counter()
    s = 0.0
    for i in range(n):
        h = perm[i & 255] & 15
        a = h * k
        s += cos(a) * dx + sin(a) * dy + cos(a + 1.0) * dz
    d_live = time.perf_counter() - t0
    return {"table_ns": d_tab / n * 1e9, "live_trig_ns": d_live / n * 1e9,
            "speedup": round(d_live / d_tab, 2) if d_tab else None,
            "verdict": "gradient/permutation tables pay: they replace trig, not an index"}


def micro_layout(core: "TCore", n: int = 30000) -> dict:
    """Morton (Z-order) tiles vs row-major, for a 4x4 neighbourhood gather.

    Inside a 32x32 Z-order tile an aligned 4x4 block is 16 CONSECUTIVE bytes:
    one slice, one or two 64-byte lines. Row-major the same 16 pixels are 4
    slices on 4 different lines, SW bytes apart.

    Both offset lists are computed BEFORE the timed region, because that is
    how a real renderer works (the swizzle is itself a precomputed table) and
    because the first version of this benchmark called morton_index() inside
    the loop and measured my own Python bit-interleave instead of the memory
    layout - it reported Morton as 1.8x SLOWER, which was true of the
    arithmetic and false of the layout. The cost of computing the index in
    Python is reported separately below, because on this machine it is larger
    than the layout saving and that is worth knowing.

    Both tables are already resident, so this is a layout result, not a
    storage result.
    """
    tz = core.tables.get("fieldz")
    msize = getattr(core, "morton_size", 0)
    if tz is None or not msize:
        return {"skipped": True,
                "why": "no Z-order twin in this table set - the stored plane is "
                       "too small to hold one %d-px tile" % MORTON_TILE}
    zmm, zbase = tz.mm, tz.base
    tf = core.tables["field"]
    fmm, fbase = tf.mm, tf.base
    tiles = msize // MORTON_TILE
    pts = [((i * 37) % (msize // 4) * 4, (i * 53) % (msize // 4) * 4)
           for i in range(n)]

    t0 = time.perf_counter()
    zoffs = [zbase + ((y // MORTON_TILE) * tiles + (x // MORTON_TILE))
             * MORTON_TILE * MORTON_TILE + morton_index(x & 31, y & 31)
             for x, y in pts]
    d_swizzle = time.perf_counter() - t0
    roffs = [fbase + y * SW + x for x, y in pts]

    t0 = time.perf_counter()
    acc = 0
    for o in zoffs:
        acc += len(zmm[o:o + 16])
    d_z = time.perf_counter() - t0

    t0 = time.perf_counter()
    acc = 0
    for o in roffs:
        acc += (len(fmm[o:o + 4]) + len(fmm[o + SW:o + SW + 4])
                + len(fmm[o + 2 * SW:o + 2 * SW + 4])
                + len(fmm[o + 3 * SW:o + 3 * SW + 4]))
    d_r = time.perf_counter() - t0
    speed = (d_r / d_z) if d_z else None
    return {"morton_ns_per_gather": d_z / n * 1e9,
            "rowmajor_ns_per_gather": d_r / n * 1e9,
            "morton_index_ns_in_python": d_swizzle / n * 1e9,
            "speedup": round(speed, 2) if speed else None,
            "morton_slices": 1, "rowmajor_slices": 4,
            "morton_cache_lines": "1-2", "rowmajor_cache_lines": 4,
            "row_stride_bytes": SW,
            "verdict": ("Z-order wins the gather (%.2fx) because it is one slice "
                        "instead of four. But computing the Morton index in Python "
                        "costs %.0f ns, which is more than the %.0f ns the layout "
                        "saves - so the swizzle MUST be a precomputed table too, or "
                        "the layout win is spent on the arithmetic that finds it."
                        % (speed or 0, d_swizzle / n * 1e9,
                           (d_r - d_z) / n * 1e9))}


def cmd_bench(frames_compute: int = 3, frames_table: int = 150, phase: int = 0,
              quiet: bool = False, save: bool = True) -> dict:
    log = (lambda *a: None) if quiet else (lambda *a: print(*a, flush=True))
    la0 = loadavg()
    core = TCore()
    try:
        W, H = RENDER_W, RENDER_H
        mpx = (W * H) / 1e6
        res_before = core.residency()

        # cheap warm-up so neither path is charged for first-call overhead
        core.frame_table(phase)
        core.frame_compute(phase, 32, 4)

        e0 = energy_probe()
        t_comp = _timed(lambda i: core.frame_compute((phase + i) % core.phases, W, H),
                        frames_compute)
        t_tab = _timed(lambda i: core.frame_table((phase + i) % core.phases, W, H),
                       frames_table)
        e1 = energy_probe()
        res_after = core.residency()

        a = core.frame_compute(phase, W, H)
        b = core.frame_table(phase, W, H)
        err = image_error(a, b)

        def summarise(t, label):
            n = t["iters"]
            # --frames-compute 0 is a legitimate request: it is how you measure
            # one path on its own, or skip the compute path when a single frame
            # of it costs 1.3 s. Dividing by that zero crashed the whole run and
            # took the table measurement down with it.
            if not n:
                return {"path": label, "frames": 0, "skipped": True,
                        "wall_ms_per_frame": None, "cpu_ms_per_frame": None,
                        "fps_wall": None, "us_per_megapixel_cpu": None,
                        "minflt": t["minflt"], "majflt": t["majflt"],
                        "minflt_per_frame": None, "majflt_per_frame": None}
            return {
                "path": label, "frames": n,
                "wall_ms_per_frame": t["wall_s"] / n * 1000.0,
                "cpu_ms_per_frame": t["cpu_s"] / n * 1000.0,
                "fps_wall": n / t["wall_s"] if t["wall_s"] else None,
                "us_per_megapixel_cpu": t["cpu_s"] / n / mpx * 1e6,
                "minflt": t["minflt"], "majflt": t["majflt"],
                "minflt_per_frame": round(t["minflt"] / n, 2),
                "majflt_per_frame": round(t["majflt"] / n, 3),
            }

        comp = summarise(t_comp, "compute")
        tab = summarise(t_tab, "table")
        # A ratio needs both sides. When one path was skipped (frames 0) there
        # is no speedup to quote, and quoting one anyway - or crashing - is
        # worse than saying so.
        def _ratio(key):
            c, t = comp.get(key), tab.get(key)
            return (c / t) if (c and t) else None

        speed_cpu = _ratio("cpu_ms_per_frame")
        speed_wall = _ratio("wall_ms_per_frame")

        # -- time to first frame: the honest form of the win ----------------
        # Steady-state throughput alone would be a rigged comparison: a fair
        # engineer would just cache the field in RAM and get the same fps. The
        # thing the table buys that a RAM cache does not is that the cache is
        # ALREADY BUILT and survives a reboot. So measure what it costs each
        # side to reach its first frame from cold process start.
        core.close()
        t0 = time.perf_counter()
        core = TCore()
        _ = core.frame_table(phase)
        ttff_table = time.perf_counter() - t0
        vol_build_s = core.manifest.get("volume_build_s")

        # -- energy, via cortex-helper (RAPL is root-only on this kernel) ---
        def _run_compute_for(secs):
            n = 0
            t = time.perf_counter()
            while time.perf_counter() - t < secs:
                core.frame_compute((phase + n) % core.phases, W, H)
                n += 1
            return n

        def _run_table_for(secs):
            n = 0
            t = time.perf_counter()
            while time.perf_counter() - t < secs:
                core.frame_table((phase + n) % core.phases, W, H)
                n += 1
            return n

        esess = energy_session(_run_compute_for, _run_table_for)

        energy = {
            "joules_per_frame_compute": esess.get("compute_joules_per_frame_net"),
            "joules_per_frame_table": esess.get("table_joules_per_frame_net"),
            "joules_saved_per_frame": esess.get("joules_saved_per_frame_net"),
            "joules_per_frame_compute_gross": esess.get("compute_joules_per_frame_gross"),
            "joules_per_frame_table_gross": esess.get("table_joules_per_frame_gross"),
            "session": esess,
            "available": bool(esess.get("available")
                              and esess.get("joules_saved_per_frame_net") is not None),
            "why_unavailable": (None if esess.get("available")
                                else esess.get("why") or e0["why_unavailable"]),
            "probe": e0,
            # None whenever a path was skipped: "saved nothing" and "did not
            # measure the other side" are different answers.
            "cpu_s_per_frame_compute": (comp["cpu_ms_per_frame"] / 1000.0
                                        if comp["cpu_ms_per_frame"] else None),
            "cpu_s_per_frame_table": (tab["cpu_ms_per_frame"] / 1000.0
                                      if tab["cpu_ms_per_frame"] else None),
            "cpu_s_saved_per_frame": ((comp["cpu_ms_per_frame"] - tab["cpu_ms_per_frame"]) / 1000.0
                                      if comp["cpu_ms_per_frame"] and tab["cpu_ms_per_frame"]
                                      else None),
        }
        if e0["available"] and e1["available"]:
            # Only reachable if the operator has relaxed the RAPL mode. The
            # counter wraps at max_energy_range_uj, so the delta is corrected
            # for that; it spans BOTH paths, so it is a cross-check on the
            # helper's per-path windows and not a substitute for them.
            wrap = e0["rapl_wrap_uj"] or 0
            d = e1["rapl_uj"] - e0["rapl_uj"]
            if d < 0 and wrap:
                d += wrap
            energy["direct_rapl_window_uj"] = d

        out = {
            "when": time.time(),
            "geometry": {"w": W, "h": H, "megapixels": mpx, "phases": core.phases},
            "loadavg_before": la0, "loadavg_after": loadavg(),
            "quiet_machine": la0[0] < 1.0,
            "compute": comp, "table": tab,
            "speedup_cpu": speed_cpu, "speedup_wall": speed_wall,
            "accuracy": err,
            "energy": energy,
            "residency_before": res_before, "residency_after": res_after,
            "time_to_first_frame_s": {
                "table": ttff_table,
                "compute_equivalent_volume_s": vol_build_s,
                "note": "the table path opens and maps a volume that already exists; "
                        "the compute path would have to regenerate it, and that number "
                        "is what the build actually took on this machine",
            },
            "cache_state": ("WARM - measured with the tables already in page cache. "
                            "Dropping caches needs root (this tool never asks for it), "
                            "so this is NOT a cold-device measurement and must not be "
                            "filed as one."),
            "micro": {
                "scalar": micro_scalar(core),
                "gradient_table": micro_gradient_table(core),
                "layout": micro_layout(core),
            },
            "disk": {"bytes": core.manifest["total_bytes"],
                     "gb": round(core.manifest["total_bytes"] / (1 << 30), 4),
                     "dir": core.dir},
            "numpy": HAVE_NUMPY,
        }
    finally:
        try:
            core.close()
        except Exception:
            pass

    if save:
        os.makedirs(STATE_DIR, exist_ok=True)
        with open(BENCH_BASELINE, "w") as fh:
            json.dump(out, fh, indent=1)
    if not quiet:
        print_bench(out)
    return out


def _fmt(v, spec="%.3f", dash="--"):
    return dash if v is None else (spec % v)


def print_bench(o: dict) -> None:
    g = o["geometry"]
    print()
    print("=" * 74)
    print("FPMS T-CORE  storage-resident compute engine  -  %dx%d (%.3f Mpx), %d phases"
          % (g["w"], g["h"], g["megapixels"], g["phases"]))
    print("=" * 74)
    print("%-22s %14s %14s %12s" % ("", "COMPUTE (math)", "TABLE (lookup)", "ratio"))
    rows = [
        ("wall ms / frame", "wall_ms_per_frame", "%.3f"),
        ("CPU  ms / frame", "cpu_ms_per_frame", "%.3f"),
        ("frames / s (wall)", "fps_wall", "%.1f"),
        ("us / megapixel (CPU)", "us_per_megapixel_cpu", "%.0f"),
        ("minor faults / frame", "minflt_per_frame", "%.2f"),
        ("major faults / frame", "majflt_per_frame", "%.3f"),
    ]
    for label, key, spec in rows:
        c, t = o["compute"].get(key), o["table"].get(key)
        if c is None or t is None:
            ratio = "--"
        elif key == "fps_wall":
            ratio = "%.0fx" % (t / c) if c else "--"
        elif t:
            ratio = "%.0fx" % (c / t)
        else:
            ratio = "--"
        print("%-22s %14s %14s %12s" % (label, _fmt(c, spec), _fmt(t, spec), ratio))
    print()
    e = o["accuracy"]
    print("ACCURACY COST of the lookup (uint8 field quantisation through the tone curve)")
    print("   max |diff|  %s / 255      rms %s / 255 (%s%% of range)      pixels differing %s%%"
          % (e.get("max_abs"), e.get("rms"), e.get("rms_pct_of_range"), e.get("differing_pct")))
    print()
    en = o["energy"]
    print("ENERGY")
    print("   joules / frame        compute %-6s  table %-6s  saved %-6s"
          % (_fmt(en["joules_per_frame_compute"]), _fmt(en["joules_per_frame_table"]),
             _fmt(en["joules_saved_per_frame"])))
    if not en["available"]:
        print("   NOT MEASURABLE HERE: %s" % en["why_unavailable"])
        print("   reporting CPU seconds instead - the term the energy is proportional to:")
    else:
        ses = en.get("session") or {}
        for k in ("idle", "compute", "table"):
            w = ses.get(k) or {}
            if w.get("ok"):
                print("   %-8s %7s W over %5.2f s, %5d frames%s"
                      % (k, _fmt(w.get("watts"), "%.2f"), w.get("our_seconds") or 0,
                         w.get("frames") or 0,
                         "" if w.get("window_agrees") else "   <-- window disagreed with the helper"))
        print("   package RAPL includes everything else on the machine; the figures "
              "above are baseline-subtracted")
        if ses.get("caveat"):
            print("   CAVEAT: %s" % ses["caveat"])
    print("   CPU s / frame         compute %.4f  table %.6f  saved %.4f"
          % (en["cpu_s_per_frame_compute"], en["cpu_s_per_frame_table"],
             en["cpu_s_saved_per_frame"]))
    print()
    r = o["residency_after"]
    print("RESIDENCY   %.1f MB of tables, %.1f MB resident (%s%%), %.1f MB mlocked"
          % (r["bytes"] / 1e6, r["resident_bytes"] / 1e6, _fmt(r["resident_pct"], "%.1f"),
             r["locked_bytes"] / 1e6))
    ttff = o["time_to_first_frame_s"]
    print("   time to first frame   table %.3f s   vs regenerating the volume %s s"
          % (ttff["table"], _fmt(ttff["compute_equivalent_volume_s"], "%.1f")))
    print("   %s" % o["cache_state"])
    print("   load average %.2f before, %.2f after%s"
          % (o["loadavg_before"][0], o["loadavg_after"][0],
             "" if o["quiet_machine"] else "   <-- MACHINE WAS BUSY, re-run when quiet"))
    print()
    m = o["micro"]
    s = m["scalar"]
    print("MICRO 1  scalar function table (sin) - the classic form of this idea")
    print("   math.sin %.0f ns   table+lerp %.0f ns   ratio %.2fx"
          % (s["math_ns"], s["table_ns"], s["ratio_table_over_math"]))
    print("   %s" % s["verdict"])
    gtab = m["gradient_table"]
    print("MICRO 2  permutation + gradient tables inside the noise")
    print("   table %.0f ns   live trig %.0f ns   %.2fx faster with the table"
          % (gtab["table_ns"], gtab["live_trig_ns"], gtab["speedup"]))
    lay = m["layout"]
    print("MICRO 3  4x4 neighbourhood gather: Morton tiles vs row-major")
    print("   morton %.0f ns (1 slice, 1-2 cache lines)   row-major %.0f ns "
          "(4 slices, 4 lines, %d B apart)   %.2fx"
          % (lay["morton_ns_per_gather"], lay["rowmajor_ns_per_gather"],
             lay["row_stride_bytes"], lay["speedup"]))
    print("   %s" % lay["verdict"])
    print()
    print("DISK  %.1f MB (%.4f GB) in %s" % (o["disk"]["bytes"] / 1e6, o["disk"]["gb"],
                                             o["disk"]["dir"]))
    print("numpy: %s" % ("present" if o["numpy"] else "ABSENT - pure Python + array/mmap path"))
    print("=" * 74)


# ---------------------------------------------------------------------------
# 9. residency
# ---------------------------------------------------------------------------

def read_resident_state() -> dict | None:
    try:
        with open(RESIDENT_STATE) as fh:
            st = json.load(fh)
    except (OSError, ValueError):
        return None
    pid = st.get("pid")
    st["alive"] = bool(pid) and os.path.isdir("/proc/%d" % pid)
    if not st["alive"]:
        st["stale"] = True
    return st


def cmd_resident_on(quiet: bool = False) -> int:
    """Hold the tables resident until killed.

    This BLOCKS, on purpose. mlock dies with the process, so a "make it
    resident and exit" would be a lie the moment it returned; the systemd unit
    fpms-tcore-resident.service exists precisely to own this process.
    """
    log = (lambda *a: None) if quiet else (lambda *a: print(*a, flush=True))
    existing = read_resident_state()
    if existing and existing.get("alive"):
        log("already held by pid %d" % existing["pid"])
        return 0
    core = TCore()
    total = core.bytes_total()
    ceiling = pin_ceiling()
    rl = memlock_rlimit()
    log("tables total %.1f MB" % (total / 1e6))
    log("pin ceiling  %.1f MB (a quarter of MemAvailable, enforced here in code "
        "because root bypasses RLIMIT_MEMLOCK via CAP_IPC_LOCK)" % (ceiling / 1e6))
    log("RLIMIT_MEMLOCK %.1f MB" % (rl / 1e6) if rl < (1 << 40) else "RLIMIT_MEMLOCK unlimited")

    # PIN WHAT FITS. This used to refuse outright the moment the set was larger
    # than the ceiling, and then warm everything - so a 10 GB table set on a
    # machine that may lock 1.4 GB pinned NOTHING, and every byte of it stayed
    # evictable. Pinning the 1.4 GB that does fit is strictly better: that part
    # can never be reclaimed, and the rest is exactly as warm as it was before.
    #
    # The ceiling itself is not negotiable and is not being worked around. It
    # is a quarter of MemAvailable, enforced here in code because root bypasses
    # RLIMIT_MEMLOCK through CAP_IPC_LOCK, and an unbounded pin on this machine
    # ends at the OOM killer - which here means it ends at ROS.
    if total > ceiling:
        log("set is %.1f MB, ceiling is %.1f MB: pinning as much as fits, "
            "warming the rest." % (total / 1e6, ceiling / 1e6))

    locked = 0
    warmed = 0
    notes = []
    # Small tables first: they are touched once per scanline, they cost almost
    # nothing to hold, and losing one to eviction costs more than it saves.
    order = sorted(core.tables.items(), key=lambda kv: kv[1].length + kv[1].base)
    for name, t in order:
        t.warm()
        warmed += t.length + t.base
        room = ceiling - locked
        if room <= 0:
            notes.append("%s: not locked, ceiling reached" % name)
            continue
        size = t.length + t.base
        want = size if size <= room else room
        ok, why = t.lock(want)
        if ok:
            locked += want
            if want < size:
                notes.append("%s: pinned the first %.1f MB of %.1f MB - the "
                             "remainder is warm and can be reclaimed"
                             % (name, want / 1e6, size / 1e6))
        else:
            notes.append("%s: mlock failed (%s)" % (name, why))

    mode = "pinned" if locked >= total else ("partial" if locked else "warm")
    if mode == "warm":
        notes.append(
            "NOTHING IS PINNED. RLIMIT_MEMLOCK here is %.1f MB, so mlock fails with "
            "ENOMEM on a real table. A warm set is EVICTABLE - the kernel can take it "
            "back under memory pressure and the win goes with it. Run the systemd unit "
            "(LimitMEMLOCK=infinity) if you need a set that cannot be evicted."
            % (rl / 1e6))
    elif mode == "partial":
        notes.append(
            "PARTIAL: %.1f MB of %.1f MB is locked and cannot be evicted; the other "
            "%.1f MB is warm page cache and can be. Phases are stored in order, so "
            "the locked part is the low phases - the ones a loop returns to most."
            % (locked / 1e6, total / 1e6, (total - locked) / 1e6))
    res = core.residency()
    st = {"pid": os.getpid(), "mode": mode, "locked_bytes": locked,
          "warm_bytes": warmed, "total_bytes": total, "ceiling_bytes": ceiling,
          "rlimit_memlock": rl, "notes": notes, "since": time.time(),
          "resident_bytes": res["resident_bytes"], "resident_pct": res["resident_pct"],
          "dir": core.dir}
    os.makedirs(STATE_DIR, exist_ok=True)
    with open(RESIDENT_STATE, "w") as fh:
        json.dump(st, fh, indent=1)

    log("mode: %s   locked %.1f MB   warm %.1f MB   mincore says %.1f MB resident (%s%%)"
        % (mode, locked / 1e6, warmed / 1e6, res["resident_bytes"] / 1e6,
           _fmt(res["resident_pct"], "%.1f")))
    for n in notes:
        log("  note: %s" % n)
    log("holding. pid %d. stop with: fpms-tcore resident off" % os.getpid())

    stop = {"go": True}

    def _bye(_sig, _frm):
        stop["go"] = False
    signal.signal(signal.SIGTERM, _bye)
    signal.signal(signal.SIGINT, _bye)
    # HOW OFTEN TO RE-READ RESIDENCY, AND WHY IT IS NOT EVERY SECOND.
    #
    # This loop used to call residency() once a second. residency() runs
    # mincore(2) over the WHOLE mapping - 340,000 pages for a 1.4 GB set - and
    # then Python counts the result byte by byte. Measured on this machine that
    # was 10.7% of a core, CONTINUOUSLY, in a process whose entire job is to
    # hold memory and do nothing. It also rewrote a state file on the root USB
    # stick every second, which is wear and I/O for a number nobody was reading
    # at that rate.
    #
    # Residency only changes when the kernel reclaims pages, which happens over
    # minutes under pressure, not milliseconds. Thirty seconds is far finer
    # than the thing being observed.
    POLL_S = 30.0
    # The sleep is still short so SIGTERM is answered promptly: a service that
    # takes half a minute to stop is a service that looks hung.
    TICK_S = 1.0
    last_write = 0.0
    last_pct = None
    try:
        while stop["go"]:
            time.sleep(TICK_S)
            now = time.monotonic()
            if now - last_write < POLL_S:
                continue
            last_write = now
            try:
                r = core.residency()
                pct = r["resident_pct"]
                # Only write when it actually moved. An unchanged file rewritten
                # 2,880 times a day is pure wear on a USB root.
                if last_pct is not None and pct is not None \
                        and abs(pct - last_pct) < 0.5:
                    continue
                last_pct = pct
                st["resident_bytes"] = r["resident_bytes"]
                st["resident_pct"] = pct
                st["updated"] = time.time()
                with open(RESIDENT_STATE + ".part", "w") as fh:
                    json.dump(st, fh)
                os.replace(RESIDENT_STATE + ".part", RESIDENT_STATE)
            except Exception:
                pass
    finally:
        try:
            os.remove(RESIDENT_STATE)
        except OSError:
            pass
        core.close()
    log("released")
    return 0


def cmd_resident_off(quiet: bool = False) -> int:
    log = (lambda *a: None) if quiet else (lambda *a: print(*a, flush=True))
    st = read_resident_state()
    if not st:
        log("nothing held")
        return 0
    if not st.get("alive"):
        log("stale state file for pid %s, removing" % st.get("pid"))
        try:
            os.remove(RESIDENT_STATE)
        except OSError:
            pass
        return 0
    try:
        os.kill(st["pid"], signal.SIGTERM)
    except OSError as exc:
        log("could not signal pid %s: %s" % (st["pid"], exc))
        return 1
    for _ in range(50):
        time.sleep(0.1)
        if not os.path.isdir("/proc/%d" % st["pid"]):
            break
    log("released pid %d" % st["pid"])
    return 0


# ---------------------------------------------------------------------------
# 10. info
# ---------------------------------------------------------------------------

def cmd_info() -> dict:
    out = {"dir": TABLE_DIR, "exists": os.path.isfile(manifest_path()), "numpy": HAVE_NUMPY,
           "mem_available_bytes": mem_available(), "pin_ceiling_bytes": pin_ceiling(),
           "rlimit_memlock_bytes": memlock_rlimit(),
           "energy": energy_probe(),
           "gpu": {"used": False,
                   "why": "not a GPU and not VRAM: both GPUs are blacklisted in "
                          "/etc/modprobe.d, kernel lockdown blocks the proprietary "
                          "module and ublk_drv is unavailable, which is what "
                          "`fpms-accel vram-check` reports. This engine is page cache "
                          "over a file on the root USB stick."}}
    st = read_resident_state()
    out["holder"] = st
    if not out["exists"]:
        out["error"] = "no tables built yet - run: fpms-tcore build"
        return out
    with open(manifest_path()) as fh:
        out["manifest"] = json.load(fh)
    try:
        core = TCore()
    except (TableError, OSError) as exc:
        out["error"] = str(exc)
        return out
    try:
        out["residency"] = core.residency()
        out["phases"] = core.phases
        out["disk_bytes"] = core.manifest["total_bytes"]
        out["disk_gb"] = round(core.manifest["total_bytes"] / (1 << 30), 4)
    finally:
        core.close()
    try:
        with open(BENCH_BASELINE) as fh:
            out["bench"] = json.load(fh)
    except (OSError, ValueError):
        out["bench"] = None
    # derived bounds; cheap, no measurement
    h_sin = 2.0 * math.pi / SIN_N
    out["error_bounds"] = {
        "sin_linear_interp_le": h_sin * h_sin / 8.0,
        "int16_quantisation_le": 0.5 * SIN_SCALE,
        "field_uint8_quantisation_le_in_u": 0.5 / 255.0,
        "note": "linear interpolation error is h^2/8 * max|f''|; at these table "
                "sizes int16 quantisation dominates it by ~1e4",
    }
    return out


# ---------------------------------------------------------------------------
# 11. PNG, so the win is visible in the product and not only in a table
# ---------------------------------------------------------------------------
# Indexed colour (type 3) keeps the payload at one byte per pixel, which is
# exactly the form both renderers already produce - no conversion, no third
# copy of the image.

def _palette() -> bytes:
    """The Cortex palette: deep navy -> cyan -> orange -> white."""
    stops = [(0.00, (11, 15, 20)), (0.35, (30, 60, 84)), (0.60, (63, 185, 216)),
             (0.82, (255, 107, 26)), (1.00, (255, 240, 220))]
    out = bytearray(768)
    for i in range(256):
        t = i / 255.0
        for k in range(len(stops) - 1):
            a, ca = stops[k]
            b, cb = stops[k + 1]
            if a <= t <= b:
                f = (t - a) / (b - a) if b > a else 0.0
                for c in range(3):
                    out[i * 3 + c] = int(round(ca[c] + f * (cb[c] - ca[c])))
                break
    return bytes(out)


def png_indexed(buf: bytes, w: int, h: int, palette: bytes | None = None) -> bytes:
    pal = palette or _palette()
    raw = bytearray()
    for y in range(h):
        raw.append(0)                      # filter type 0: none
        raw += buf[y * w:(y + 1) * w]

    def chunk(tag: bytes, data: bytes) -> bytes:
        return (struct.pack(">I", len(data)) + tag + data
                + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF))

    ihdr = struct.pack(">IIBBBBB", w, h, 8, 3, 0, 0, 0)
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"PLTE", pal)
            + chunk(b"IDAT", zlib.compress(bytes(raw), 6)) + chunk(b"IEND", b""))


def render_pair(size: int = 160, phase: int = 0, strip: int = 8) -> dict:
    """One frame both ways, plus a strip of table-rendered phases.

    Returned as data: URLs so the panel can show them without the backend
    growing a second content type. The compute frame is deliberately rendered
    at the SAME size as the table frame - a smaller reference would flatter
    the table path.
    """
    import base64
    core = TCore()
    try:
        w = min(size, RENDER_W)
        h = min(size, RENDER_H)
        p = phase % core.phases
        r0 = rusage_snapshot()
        t0 = time.perf_counter()
        a = core.frame_compute(p, w, h)
        wall_c = time.perf_counter() - t0
        r1 = rusage_snapshot()
        cpu_c = (r1["utime"] - r0["utime"]) + (r1["stime"] - r0["stime"])

        r0 = rusage_snapshot()
        t0 = time.perf_counter()
        reps = 40
        for _ in range(reps):
            b = core.frame_table(p, w, h)
        wall_t = (time.perf_counter() - t0) / reps
        r1 = rusage_snapshot()
        cpu_t = ((r1["utime"] - r0["utime"]) + (r1["stime"] - r0["stime"])) / reps

        err = image_error(a, b)
        strip = max(1, min(strip, core.phases))
        sheet = bytearray()
        for i in range(strip):
            sheet += core.frame_table((p + i) % core.phases, w, h)
        pal = _palette()
        res = core.residency()
        px = w * h
        return {
            "ok": True, "w": w, "h": h, "phase": p, "strip": strip,
            "phases": core.phases,
            "compute_png": "data:image/png;base64," + base64.b64encode(png_indexed(a, w, h, pal)).decode(),
            "table_png": "data:image/png;base64," + base64.b64encode(png_indexed(b, w, h, pal)).decode(),
            "strip_png": "data:image/png;base64," + base64.b64encode(
                png_indexed(bytes(sheet), w, h * strip, pal)).decode(),
            "compute_ms": wall_c * 1000.0, "table_ms": wall_t * 1000.0,
            "compute_cpu_ms": cpu_c * 1000.0, "table_cpu_ms": cpu_t * 1000.0,
            "cpu_ms_saved_per_frame": (cpu_c - cpu_t) * 1000.0,
            "lookups_per_s": (px / wall_t) if wall_t > 0 else None,
            "speedup_cpu": (cpu_c / cpu_t) if cpu_t > 0 else None,
            "accuracy": err,
            "residency": {"bytes": res["bytes"], "resident_bytes": res["resident_bytes"],
                          "resident_pct": res["resident_pct"],
                          "locked_bytes": res["locked_bytes"]},
        }
    finally:
        core.close()


# ---------------------------------------------------------------------------
# 12. CLI
# ---------------------------------------------------------------------------

def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        prog="fpms-tcore",
        description="FPMS storage-resident compute engine: precompute expensive "
                    "per-pixel math into a table on disk, keep it resident, and "
                    "read instead of compute. Not a GPU, not VRAM.")
    sub = ap.add_subparsers(dest="cmd")

    b = sub.add_parser("build", help="build and verify the tables")
    b.add_argument("--budget-gb", type=float, default=DEFAULT_BUDGET_GB,
                   help="disk cap for the table set (default %.2f)" % DEFAULT_BUDGET_GB)
    b.add_argument("--time-budget-s", type=float, default=DEFAULT_TIME_BUDGET_S,
                   help="how long the build may take; on this machine this is "
                        "usually the binding constraint, not the disk")
    b.add_argument("--phases", type=int, default=None, help="force the phase count")
    b.add_argument("--octaves", type=int, default=None,
                   help="fbm octaves in the stored field (1..8, default %d). "
                        "Costs BUILD time and nothing else: the table path "
                        "reads a finished field, so more octaves buy detail "
                        "and a larger speedup ratio at identical size and "
                        "identical per-frame cost." % NOISE_OCTAVES)
    b.add_argument("--render", metavar="WxH", default=None,
                   help="frame size to build the tables at, e.g. 1920x1080. "
                        "The stored plane is WARP_MAX columns wider. Bigger "
                        "frames are what a large budget should buy: more "
                        "phases past a point only lengthens a loop nothing can "
                        "hold in RAM. Default %dx%d." % (RENDER_W, RENDER_H))
    b.add_argument("--workers", type=int, default=min(4, os.cpu_count() or 1))
    b.add_argument("--json", action="store_true")

    ln = sub.add_parser("lanes",
                        help="parallel accelerator lanes: measure and size them")
    ln.add_argument("--lanes", type=int, default=None,
                    help="how many (default: one per PHYSICAL core)")
    ln.add_argument("--frames", type=int, default=24)
    ln.add_argument("--calibrate", action="store_true",
                    help="try every lane count and report which is fastest")
    ln.add_argument("--json", action="store_true")

    iau = sub.add_parser("iau",
                         help="independent accelerator unit: pick the kernel "
                              "that serves a request and make it resident")
    iau.add_argument("--for", dest="want", metavar="WxH", default="1920x1080",
                     help="the frame size you need served (default 1920x1080)")
    iau.add_argument("--octaves", type=int, default=0,
                     help="minimum detail level required")
    iau.add_argument("--apply", action="store_true",
                     help="actually switch to the chosen kernel")
    iau.add_argument("--fit", action="store_true",
                     help="also report the packing that would make the chosen "
                          "kernel fully resident, and what it costs")
    iau.add_argument("--json", action="store_true")

    sw = sub.add_parser("swar", help="bulk byte arithmetic without numpy: "
                                     "prove it exact and time it")
    sw.add_argument("--mb", type=float, default=2.0)
    sw.add_argument("--json", action="store_true")

    fnp = sub.add_parser("fn", help="precompute your own expensive function, "
                                    "with measured error bounds")
    fnsub = fnp.add_subparsers(dest="fncmd", required=True)
    fb = fnsub.add_parser("build", help="tabulate an expression over a domain")
    fb.add_argument("--name", required=True)
    fb.add_argument("--expr", required=True,
                    help="in terms of x (and y), e.g. 'hypot(x,y)'")
    fb.add_argument("--domain", required=True, metavar="lo:hi[,lo:hi]")
    fb.add_argument("--grid", type=int, default=1024)
    fnsub.add_parser("list", help="what has been tabulated")
    fc = fnsub.add_parser("check", help="accuracy and the honest speed verdict")
    fc.add_argument("name")

    lib = sub.add_parser("library",
                         help="a shelf of precomputed kernels; one is active "
                              "and pinned, the rest wait on disk")
    libsub = lib.add_subparsers(dest="libcmd", required=True)
    libsub.add_parser("list", help="what is on the shelf")
    la = libsub.add_parser("add", help="move the current set onto the shelf")
    la.add_argument("name")
    lu = libsub.add_parser("use", help="make one kernel active")
    lu.add_argument("name")

    o = sub.add_parser("optimize",
                       help="bake the row warp into the volume: 2.2x faster "
                            "frames, smaller on disk, no rebuild")
    o.add_argument("--tone", action="store_true",
                   help="ALSO bake the per-phase tone curve in. The translate "
                        "is 89%% of a frame, so this is the single biggest win "
                        "available and it costs no extra disk. Trade-off: the "
                        "palette is then fixed until rebuild.")
    o.add_argument("--pack4", action="store_true",
                   help="store TWO phases per plane at 4 bits each, extracted "
                        "by the same single translate. Halves the volume so "
                        "twice as much stays pinned; costs ~14/255 accuracy.")
    o.add_argument("--apc", type=int, default=0, metavar="N",
                   help="store only every Nth phase and reconstruct the "
                        "rest by interpolation. MEASURED ON THE FINAL IMAGE "
                        "(not the field): N=2 -> 12/255, N=4 -> 18/255, "
                        "N=8 -> 33/255. The field itself is collinear to "
                        "1-5/255, but the tone curve amplifies that by roughly "
                        "6-15x, so the field number is not the number you get. "
                        "For comparison pack4 is 2x at 15/255. Buys RESIDENCY, "
                        "not speed. Cannot be combined with --tone.")
    o.add_argument("--fit", action="store_true",
                   help="choose the packing automatically: the finest that "
                        "still fits under the pin ceiling. Overrides --pack4.")
    o.add_argument("--json", action="store_true")

    v = sub.add_parser("verify", help="checksum + accuracy report; changes nothing")
    v.add_argument("--json", action="store_true")

    bn = sub.add_parser("bench", help="the headline measurement")
    bn.add_argument("--frames-compute", type=int, default=3)
    bn.add_argument("--frames-table", type=int, default=150)
    bn.add_argument("--phase", type=int, default=0)
    bn.add_argument("--no-save", action="store_true")
    bn.add_argument("--json", action="store_true")

    i = sub.add_parser("info", help="what exists, size, residency, error bounds")
    i.add_argument("--json", action="store_true")

    r = sub.add_parser("resident", help="mmap+mlock the tables, or release them")
    r.add_argument("mode", choices=["on", "off", "status"])
    r.add_argument("--json", action="store_true")

    f = sub.add_parser("frame", help="render one frame both ways to a PNG pair")
    f.add_argument("--size", type=int, default=160)
    f.add_argument("--phase", type=int, default=0)
    f.add_argument("--out", default="/tmp")

    args = ap.parse_args(argv)
    if not args.cmd:
        ap.print_help()
        return 2

    try:
        if args.cmd == "build":
            if args.octaves is not None:
                set_octaves(args.octaves)
            if args.render:
                # Parsed and applied BEFORE anything reads the geometry, so
                # every table in this build agrees with the manifest it writes.
                try:
                    rw, rh = (int(v) for v in args.render.lower().split("x", 1))
                except ValueError:
                    raise SystemExit("--render wants WxH, e.g. 1920x1080; got %r"
                                     % args.render)
                set_geometry(rw, rh)
            m = cmd_build(args.budget_gb, args.time_budget_s, args.phases,
                          max(1, args.workers), quiet=args.json)
            if args.json:
                print(json.dumps(m, indent=1))
            else:
                print("\nnow: fpms-tcore verify   then: fpms-tcore bench")
            return 0

        if args.cmd == "lanes":
            if args.calibrate:
                m = calibrate_lanes(max(4, args.frames), quiet=args.json)
                if args.json:
                    print(json.dumps(m, indent=1))
                return 0
            m = cmd_lanes(args.lanes, max(1, args.frames), quiet=args.json)
            if args.json:
                print(json.dumps(m, indent=1))
            return 0

        if args.cmd == "iau":
            try:
                ww, hh = (int(v) for v in args.want.lower().split("x", 1))
            except ValueError:
                raise SystemExit("--for wants WxH, e.g. 1280x720; got %r" % args.want)
            m = cmd_iau(ww, hh, args.octaves, args.apply, quiet=args.json,
                        fit=args.fit)
            if args.json:
                print(json.dumps(m, indent=1))
            return 0

        if args.cmd == "swar":
            m = cmd_swar(args.mb, quiet=args.json)
            if args.json:
                print(json.dumps(m, indent=1))
            return 0 if m["ok"] else 1

        if args.cmd == "fn":
            if args.fncmd == "build":
                fn_build(args.name, args.expr, args.domain, args.grid)
            elif args.fncmd == "list":
                fn_list()
            elif args.fncmd == "check":
                fn_check(args.name)
            return 0

        if args.cmd == "library":
            if args.libcmd == "list":
                cmd_library_list()
            elif args.libcmd == "add":
                cmd_library_add(args.name)
            elif args.libcmd == "use":
                cmd_library_use(args.name)
            return 0

        if args.cmd == "optimize":
            m = cmd_optimize(quiet=args.json, tone=args.tone,
                             pack4=args.pack4, fit=args.fit, apc=args.apc)
            if args.json:
                print(json.dumps(m, indent=1))
            else:
                print("\nnow: fpms-tcore verify   then: fpms-tcore bench")
            return 0

        if args.cmd == "verify":
            out = cmd_verify(quiet=args.json)
            if args.json:
                print(json.dumps(out, indent=1))
            else:
                print("\nRESULT: %s" % ("PASS" if out["ok"] else "FAIL " + str(out["errors"])))
            return 0 if out["ok"] else 1

        if args.cmd == "bench":
            out = cmd_bench(args.frames_compute, args.frames_table, args.phase,
                            quiet=args.json, save=not args.no_save)
            if args.json:
                print(json.dumps(out, indent=1))
            return 0

        if args.cmd == "info":
            out = cmd_info()
            if args.json:
                print(json.dumps(out, indent=1))
                return 0
            print_info(out)
            return 0 if out.get("exists") else 1

        if args.cmd == "resident":
            if args.mode == "on":
                return cmd_resident_on()
            if args.mode == "off":
                return cmd_resident_off()
            st = read_resident_state()
            if args.json:
                print(json.dumps(st, indent=1))
            elif st and st.get("alive"):
                print("held by pid %d, mode %s, %.1f MB locked, %.1f MB resident"
                      % (st["pid"], st["mode"], st["locked_bytes"] / 1e6,
                         (st.get("resident_bytes") or 0) / 1e6))
                for n in st.get("notes", []):
                    print("  note: %s" % n)
            else:
                print("not held (the tables may still be warm in page cache; "
                      "`fpms-tcore info` measures that with mincore)")
            return 0

        if args.cmd == "frame":
            out = render_pair(args.size, args.phase)
            import base64
            for k, name in (("compute_png", "compute"), ("table_png", "table")):
                p = os.path.join(args.out, "tcore-%s.png" % name)
                with open(p, "wb") as fh:
                    fh.write(base64.b64decode(out[k].split(",", 1)[1]))
                print("wrote %s" % p)
            print("compute %.1f ms   table %.3f ms   speedup %.0fx   max err %s/255"
                  % (out["compute_ms"], out["table_ms"], out["speedup_cpu"] or 0,
                     out["accuracy"]["max_abs"]))
            return 0
    except TableError as exc:
        print("fpms-tcore: %s" % exc, file=sys.stderr)
        return 1
    except FileNotFoundError as exc:
        print("fpms-tcore: %s\nrun: fpms-tcore build" % exc, file=sys.stderr)
        return 1
    return 2


def print_info(o: dict) -> None:
    print("FPMS T-CORE  storage-resident compute engine")
    print("  tables dir      %s" % o["dir"])
    if not o.get("exists"):
        print("  NOT BUILT. run: fpms-tcore build")
        return
    m = o["manifest"]
    g = m["geometry"]
    print("  geometry        render %dx%d, stored %dx%d, %d phases, %d octaves"
          % (g["render_w"], g["render_h"], g["sw"], g["sh"], g["phases"], g["octaves"]))
    print("  on disk         %.1f MB  (%.4f GB)" % (o["disk_bytes"] / 1e6, o["disk_gb"]))
    for name, t in sorted(m["tables"].items()):
        print("     %-7s %-14s %-4s %10.1f kB  layout=%s"
              % (name, "x".join(str(d) for d in t["dims"]), t["dtype"],
                 t["file_bytes"] / 1e3, t["layout"]))
    r = o["residency"]
    print("  resident        %.1f MB of %.1f MB (%s%%)  mlocked %.1f MB"
          % (r["resident_bytes"] / 1e6, r["bytes"] / 1e6,
             _fmt(r["resident_pct"], "%.1f"), r["locked_bytes"] / 1e6))
    print("  pin ceiling     %.1f MB (quarter of MemAvailable %.1f MB)"
          % (o["pin_ceiling_bytes"] / 1e6, o["mem_available_bytes"] / 1e6))
    print("  RLIMIT_MEMLOCK  %.1f MB" % (o["rlimit_memlock_bytes"] / 1e6))
    h = o.get("holder")
    print("  holder          %s" % ("pid %d, mode %s" % (h["pid"], h["mode"])
                                    if h and h.get("alive") else "none"))
    e = o["error_bounds"]
    print("  error bounds    sin lerp <= %.3e   int16 quant <= %.3e   field u8 <= %.3e"
          % (e["sin_linear_interp_le"], e["int16_quantisation_le"],
             e["field_uint8_quantisation_le_in_u"]))
    en = o["energy"]
    print("  energy          %s" % ("RAPL readable" if en["available"]
                                    else "-- (%s)" % en["why_unavailable"]))
    print("  gpu             %s" % o["gpu"]["why"])
    bch = o.get("bench")
    if bch:
        print("  last bench      compute %.1f ms/frame, table %.3f ms/frame, %.0fx CPU, "
              "max err %s/255" % (bch["compute"]["cpu_ms_per_frame"],
                                  bch["table"]["cpu_ms_per_frame"],
                                  bch["speedup_cpu"] or 0, bch["accuracy"]["max_abs"]))


if __name__ == "__main__":
    sys.exit(main())
