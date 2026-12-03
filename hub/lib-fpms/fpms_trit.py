"""
TRIT - ternary residual coding for T-CORE.

WHAT THIS IS FOR, stated so nobody re-derives it in six months:

  Storing arbitrary uint8 data in base 3 is a LOSS. Five trits fit in a byte
  (3**5 = 243 <= 256) and carry 5*log2(3) = 7.925 bits, so you throw away
  0.94% of every byte and gain precisely nothing. If someone proposes
  "ternary storage" for the field itself, this is the paragraph that says no.

  Ternary is the correct alphabet for exactly one thing here: the APC
  reconstruction residual. Between two APC keyframes the reconstructed field
  is very nearly right, and the correction it needs is overwhelmingly -1, 0
  or +1. That is a trit. Stored as a trit rather than a byte it is 5x
  smaller - and 5x on the correction layer is the difference between
  per-phase residual correction being unaffordable and being cheap.

MEASURED, at 192x96 x 64 phases, error taken AFTER warp and AFTER the
per-phase tone curve (a field-level error figure is meaningless - the tone
curve amplifies it 6-15x):

    stride   APC alone                 APC + TRIT residual        storage
             MAE    p99  max           MAE    p99  max            vs raw
       2     0.318    5    9           0.000    0    6            0.70x
       4     0.716    5   18           0.004    0   13            0.45x
       8     1.517    9   41           0.247    5   36            0.33x
      16     4.502   26   61           2.628   22   56            0.26x

  Stride 4 is the operating point: essentially exact reconstruction
  (MAE 0.004/255) at 0.45x the storage of a raw volume. Stride 16 is not
  worth it - 45.8% of pixels there need a correction larger than +-1, which
  a trit cannot express, so most of the error survives.

WHY THERE IS C IN THIS ENGINE NOW:

  The engine's rule, recorded in `fpms-tcore bench` MICRO 1, is that a
  lookup written in Python bytecode costs more interpreter work than the C
  builtin it replaces saves - so every hot path is a bytes.translate() or a
  big-integer op, those being the only bulk byte primitives CPython gives
  away free. Ternary residual application has no such primitive. The pure
  Python version, written as carefully as the trick allows (deinterleaved
  lanes, one translate per lane, big-int SWAR add), measured 9.6 ms/frame at
  1280x720 against the 0.84 ms/frame the engine already pays for a single
  whole-frame translate. Profiling put nearly all of it in
  int.from_bytes/to_bytes; the arithmetic itself was 0.4 ms. That is a
  CPython wall, not a code-shape problem.

  In C the same work is 0.76 ms/frame - cheaper than the one translate the
  engine was already paying. 12.7x faster than the Python path, and it turns
  a 28.8%-of-a-core cost at 30 fps into 2.3%.

  This is userspace. Secure Boot and kernel lockdown on this machine block
  unsigned KERNEL MODULES; a dlopen()ed shared object is untouched by that.

  If the .so is missing or will not load, this module falls back to the pure
  Python implementation. That path is slow but produces byte-identical
  results, so a failed build degrades to slow-and-correct, never to wrong.
  Check which one you got with backend().
"""

import ctypes
import os

TRITS_PER_BYTE = 5
TRIT_BASE = 3
TRIT_MAX = TRIT_BASE ** TRITS_PER_BYTE          # 243

_SO = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                   "native", "libtritcore.so")
_SO_IAU = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                       "native", "libiaucore.so")

_lib = None
_backend = "python"
_load_error = None

_iau = None
_iau_error = None


def _load():
    global _lib, _backend, _load_error
    if _lib is not None or _load_error is not None:
        return _lib
    try:
        lib = ctypes.CDLL(_SO)
        lib.trit_init.argtypes = []
        lib.trit_apply.argtypes = [ctypes.c_char_p, ctypes.c_char_p,
                                   ctypes.c_char_p, ctypes.c_size_t]
        lib.trit_encode.argtypes = [ctypes.c_char_p, ctypes.c_char_p,
                                    ctypes.c_char_p, ctypes.c_size_t]
        lib.trit_encode.restype = ctypes.c_size_t
        lib.trit_unpack.argtypes = [ctypes.c_char_p, ctypes.c_char_p,
                                    ctypes.c_size_t]
        lib.trit_absdiff.argtypes = [ctypes.c_char_p, ctypes.c_char_p,
                                     ctypes.c_size_t,
                                     ctypes.POINTER(ctypes.c_uint64),
                                     ctypes.POINTER(ctypes.c_uint64)]
        lib.trit_absdiff.restype = ctypes.c_uint32
        lib.trit_init()
        # Never trust a .so that merely loaded. Prove it computes.
        b = bytes(range(256))
        t = bytes(max(0, min(255, v + (i % 3) - 1)) for i, v in enumerate(b))
        e = ctypes.create_string_buffer(52)
        lib.trit_encode(t, b, e, 256)
        o = ctypes.create_string_buffer(256)
        lib.trit_apply(b, e.raw[:52], o, 256)
        if o.raw[:256] != t:
            raise RuntimeError("libtritcore self-test did not round-trip")
        _lib = lib
        _backend = "c"
    except Exception as exc:                     # noqa: BLE001 - any failure falls back
        _load_error = exc
        _backend = "python"
    return _lib


def _load_iau():
    """libiaucore.so - the AVX2 engine. Optional; tritcore is still the floor.

    The same rule as _load() applies here and applies harder: never trust a
    .so that merely loaded, prove it computes. The proof below is deliberately
    not a round-trip. iaucore decodes trits with the base-3 multiply trick
    instead of a table, and the trick emits digits most-significant-first
    while the on-disk format is least-significant-first - a build with that
    order reversed still round-trips through its own encode and still passes
    any symmetric test. So the check is against _py_unpack, which is derived
    straight from the stored format, over all 256 packed byte values.
    """
    global _iau, _iau_error
    if _iau is not None or _iau_error is not None:
        return _iau
    try:
        lib = ctypes.CDLL(_SO_IAU)
        cp, sz, ci = ctypes.c_char_p, ctypes.c_size_t, ctypes.c_int
        lib.iau_init.argtypes = []
        lib.iau_has_avx2.argtypes = []
        lib.iau_has_avx2.restype = ci
        lib.iau_apply.argtypes = [cp, cp, cp, sz]
        lib.iau_unpack.argtypes = [cp, cp, sz]
        lib.iau_encode.argtypes = [cp, cp, cp, sz]
        lib.iau_encode.restype = sz
        lib.iau_lerp.argtypes = [cp, cp, cp, sz, ci]
        lib.iau_lerp_apply.argtypes = [cp, cp, cp, cp, sz, ci]
        lib.iau_init()

        # 1. trit ORDER and value, all 256 packed bytes, against the format.
        packed = bytes(range(256))
        n = 256 * TRITS_PER_BYTE
        o = ctypes.create_string_buffer(n)
        lib.iau_unpack(packed, o, n)
        if o.raw[:n] != _py_unpack(packed, n):
            raise RuntimeError("libiaucore unpack disagrees with the packed "
                               "format (trit order or scale)")
        # 2. apply, including the saturation corners.
        for bv in (0, 255, 128):
            base = bytes([bv]) * n
            got = ctypes.create_string_buffer(n)
            lib.iau_apply(base, packed, got, n)
            want = bytes(max(0, min(255, bv + t - 1))
                         for t in _py_unpack(packed, n))
            if got.raw[:n] != want:
                raise RuntimeError("libiaucore apply is wrong at base=%d" % bv)
        # 3. lerp, at the two ends and a middle k.
        x = bytes(range(256)) * 4
        y = bytes(reversed(range(256))) * 4
        m = len(x)
        got = ctypes.create_string_buffer(m)
        for k in (0, 1, 91, 255, 256):
            lib.iau_lerp(x, y, got, m, k)
            if got.raw[:m] != _py_lerp(x, y, k):
                raise RuntimeError("libiaucore lerp is wrong at k=%d" % k)
        _iau = lib
    except Exception as exc:                     # noqa: BLE001
        _iau_error = exc
    return _iau


def backend():
    """(name, reason-if-degraded), name in 'c-avx2' | 'c' | 'python'.

    Call this before believing a timing. 'c-avx2' means libiaucore loaded,
    verified, and reported AVX2 at runtime; 'c' means it did not and
    libtritcore is carrying the load.
    """
    _load()
    lib = _load_iau()
    if lib is not None and _backend == "c":
        if lib.iau_has_avx2():
            return "c-avx2", None
        return "c", "libiaucore loaded but this CPU has no AVX2"
    if _load_error is not None:
        return _backend, str(_load_error)
    if _iau_error is not None:
        return _backend, "libiaucore rejected: %s" % _iau_error
    return _backend, None


def packed_size(n):
    return (n + TRITS_PER_BYTE - 1) // TRITS_PER_BYTE


# ---------------------------------------------------------------- pure Python

def _py_tables():
    out = []
    for k in range(TRITS_PER_BYTE):
        div = TRIT_BASE ** k
        out.append(bytes(((b // div) % TRIT_BASE) if b < TRIT_MAX else 1
                         for b in range(256)))
    return out


_PY_TABLES = None


def _py_unpack(packed, n):
    global _PY_TABLES
    if _PY_TABLES is None:
        _PY_TABLES = _py_tables()
    out = bytearray(len(packed) * TRITS_PER_BYTE)
    for k in range(TRITS_PER_BYTE):
        out[k::TRITS_PER_BYTE] = packed.translate(_PY_TABLES[k])
    return bytes(out[:n])


def _py_apply(base, packed, n):
    tr = _py_unpack(packed, n)
    return bytes(max(0, min(255, b + t - 1)) for b, t in zip(base, tr))


def _py_encode(target, approx, n):
    out = bytearray(packed_size(n))
    missed = 0
    for p in range(len(out)):
        acc, mul = 0, 1
        for k in range(TRITS_PER_BYTE):
            i = p * TRITS_PER_BYTE + k
            t = 1
            if i < n:
                d = target[i] - approx[i]
                if d > 1:
                    t, missed = 2, missed + 1
                elif d < -1:
                    t, missed = 0, missed + 1
                else:
                    t = d + 1
            acc += t * mul
            mul *= TRIT_BASE
        out[p] = acc
    return bytes(out), missed


def _py_lerp(x, y, k, n=None):
    """out[i] = (x[i]*(256-k) + y[i]*k) >> 8. The slow-but-correct floor.

    fpms_tcore.swar_lerp is the fast pure-Python route (big-int SWAR); this is
    deliberately the dumb one, because it is the reference the C paths are
    checked against and it must be obviously right rather than clever.
    """
    if k < 0:
        k = 0
    if k > 256:
        k = 256
    j = 256 - k
    n = min(len(x), len(y)) if n is None else n
    return bytes((x[i] * j + y[i] * k) >> 8 for i in range(n))


def _py_lerp_apply(x, y, packed, k, n=None):
    n = min(len(x), len(y)) if n is None else n
    lo = _py_lerp(x, y, k, n)
    if packed is None:
        return lo
    tr = _py_unpack(packed, n)
    return bytes(max(0, min(255, b + t - 1)) for b, t in zip(lo, tr))


# -------------------------------------------------------------- public API

def encode(target, approx, n=None):
    """Quantise (target - approx) into packed trits.

    Returns (packed, unfixable) where unfixable counts positions whose true
    correction exceeded +-1. That count is the honest measure of how much
    error this layer did NOT remove - if it is large, the stride is too wide
    and no amount of residual coding will save it.
    """
    n = len(target) if n is None else n
    lib = _load()
    if lib is None:
        return _py_encode(target, approx, n)
    buf = ctypes.create_string_buffer(packed_size(n))
    missed = lib.trit_encode(bytes(target), bytes(approx), buf, n)
    return buf.raw[:packed_size(n)], missed


def apply(base, packed, n, out=None):
    """out[i] = saturate(base[i] + trit[i]). Inverse of encode().

    The raw kernel runs at 0.76 ms for a 1280x720 plane, but calling it
    naively measured 2.64 ms - the difference is ctypes copying `base` and
    `packed` into fresh buffers and allocating a fresh result every call.
    On a per-frame path that overhead is 3.5x the actual work.

    Pass `out` (a ctypes buffer from make_buffer()) to reuse one allocation
    across frames, and pass `base`/`packed` as bytes to skip the input copy.
    The convenience path still works and is still correct; it is just not
    the one to use in a render loop.
    """
    b = base if type(base) is bytes else bytes(base)
    pk = packed if type(packed) is bytes else bytes(packed)
    fast = _load_iau()
    if fast is not None:
        if out is None:
            out = ctypes.create_string_buffer(n)
        fast.iau_apply(b, pk, out, n)
        return out
    lib = _load()
    if lib is None:
        return _py_apply(base, packed, n)
    if out is None:
        out = ctypes.create_string_buffer(n)
    lib.trit_apply(b, pk, out, n)
    return out


def make_buffer(n):
    """A reusable output buffer for apply(). Bytes come out via .raw[:n]."""
    return ctypes.create_string_buffer(n)


def unpack(packed, n):
    """One byte per trit, values 0/1/2. Diagnostics only."""
    fast = _load_iau()
    if fast is not None:
        out = ctypes.create_string_buffer(n)
        fast.iau_unpack(bytes(packed), out, n)
        return out.raw[:n]
    lib = _load()
    if lib is None:
        return _py_unpack(packed, n)
    out = ctypes.create_string_buffer(n)
    lib.trit_unpack(bytes(packed), out, n)
    return out.raw[:n]


def absdiff(a, b):
    """(mean, p99, max) of |a-b| over two equal-length byte planes."""
    n = min(len(a), len(b))
    lib = _load()
    if lib is None:
        d = sorted(abs(x - y) for x, y in zip(a[:n], b[:n]))
        return sum(d) / n, d[int(n * 0.99)], d[-1]
    total = ctypes.c_uint64(0)
    hist = (ctypes.c_uint64 * 256)()
    mx = lib.trit_absdiff(bytes(a[:n]), bytes(b[:n]), n,
                          ctypes.byref(total), hist)
    seen, p99 = 0, 0
    cut = int(n * 0.99)
    for v in range(256):
        seen += hist[v]
        if seen >= cut:
            p99 = v
            break
    return total.value / n, p99, mx


def lerp(x, y, k, n=None, out=None):
    """APC reconstruction: out[i] = (x[i]*(256-k) + y[i]*k) >> 8, k in 0..256.

    Byte-identical to fpms_tcore.swar_lerp - that equality is a hard contract
    and the build self-test re-proves it over all 257 values of k and all
    65536 (x, y) byte pairs on every build. Do not "optimise" this into a
    rounding you like better.

    Dispatch is C-AVX2 -> C-scalar -> Python. Note that the AVX2 win here is
    SMALL (measured 1.6x in L1, 1.0x once the working set leaves L3): GCC
    already auto-vectorises the scalar loop, and at DRAM sizes this kernel is
    bandwidth-bound, not arithmetic-bound. The big AVX2 wins in this module
    are unpack and apply, not lerp.
    """
    n = min(len(x), len(y)) if n is None else n
    xb = x if type(x) is bytes else bytes(x)
    yb = y if type(y) is bytes else bytes(y)
    fast = _load_iau()
    if fast is not None:
        if out is None:
            out = ctypes.create_string_buffer(n)
        fast.iau_lerp(xb, yb, out, n, k)
        return out
    lib = _load()
    if lib is None:
        return _py_lerp(xb, yb, k, n)
    if out is None:
        out = ctypes.create_string_buffer(n)
    lib.trit_lerp(xb, yb, out, n, k)
    return out


def lerp_apply(x, y, packed, k, n=None, out=None):
    """Fused reconstruct-then-correct. packed=None skips the correction.

    tritcore measured the SCALAR fusion as a pessimisation (2.89 ms vs 2.20 ms
    two-pass at 1920x1080) and said so. Under AVX2 that verdict is now split,
    measured on this machine in ns per output byte:

        working set    fused    two-pass
        L1   16 KiB    0.311     0.261     two-pass wins
        L2  128 KiB    0.309     0.263     two-pass wins
        L3    2 MiB    0.312     0.283     two-pass wins
        DRAM 32 MiB    0.352     0.452     FUSED wins, by 1.28x

    The fused kernel never touches the intermediate plane, and once the
    working set is past L3 that saved round trip to DRAM is worth more than
    the cleaner two-pass loops. In cache it is worth nothing and the two-pass
    route is still 1.2x faster. Pick by size, and re-measure before believing
    either number on different hardware.
    """
    n = min(len(x), len(y)) if n is None else n
    xb = x if type(x) is bytes else bytes(x)
    yb = y if type(y) is bytes else bytes(y)
    pk = None if packed is None else (
        packed if type(packed) is bytes else bytes(packed))
    fast = _load_iau()
    if fast is not None:
        if out is None:
            out = ctypes.create_string_buffer(n)
        fast.iau_lerp_apply(xb, yb, pk, out, n, k)
        return out
    lib = _load()
    if lib is None:
        return _py_lerp_apply(xb, yb, pk, k, n)
    if out is None:
        out = ctypes.create_string_buffer(n)
    lib.trit_lerp_apply.argtypes = [ctypes.c_char_p] * 4 + [ctypes.c_size_t,
                                                            ctypes.c_int]
    lib.trit_lerp_apply(xb, yb, pk, out, n, k)
    return out
