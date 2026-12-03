"""
Native field generator loader.

The builder's cost is the reason kernels take an hour and peg both cores.
Measured on this machine, one 1344x720 plane:

    Noise.fbm_row + quantise_row (direct Python)   2953 ms
    PlaneCache factored builder (Python)            954 ms
    fbm_quantise_row (C)                             29 ms

So the C generator is 101x the direct path and 31x the factored one - the
factoring was a real 3.1x algorithmic win, and it is simply dwarfed by
removing the interpreter. A full hd-720 volume goes from 24.3 minutes to
0.79 minutes on one core, 0.20 across four lanes.

FIDELITY, which is the part that needs care:

  fbm_quantise_row is BIT-EXACT with Noise.fbm_row - verified over 92520
  doubles spanning several octave counts, phases, rows and x-offsets, zero
  differing. native/build.sh re-checks this on every build and fails if it
  ever stops being true, because -ffp-contract=off is what makes it hold and
  a future flags cleanup would silently break it.

  It is NOT byte-identical to the factored PlaneCache path, which carries its
  own documented float-reassociation drift of ~3e-16. Measured over 8 planes
  (7.7 M bytes), exactly ONE byte differs, by one code out of 255 - the same
  single-tie behaviour fpms_tcore.py already documents for PlaneCache against
  the direct builder. Neither is "wrong"; both sit far inside quantisation.
  The consequence to remember is only this: a volume rebuilt with the C
  generator will not hash-match one built by PlaneCache. Rebuild a kernel
  whole, do not mix generators within one volume.

If the .so is missing or unloadable this module reports unavailable and the
caller keeps its Python path - slower, still correct.
"""

import ctypes
import os

_SO = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                   "native", "libfbmcore.so")

_lib = None
_err = None


def _load():
    global _lib, _err
    if _lib is not None or _err is not None:
        return _lib
    try:
        lib = ctypes.CDLL(_SO)
        lib.fbm_row.argtypes = [ctypes.c_char_p] + [ctypes.c_int] * 5 + \
                               [ctypes.POINTER(ctypes.c_double)]
        lib.fbm_quantise_row.argtypes = [ctypes.c_char_p] + \
                                        [ctypes.c_int] * 5 + [ctypes.c_char_p]
        _lib = lib
    except Exception as exc:                     # noqa: BLE001
        _err = exc
    return _lib


def available():
    """(bool, reason). Check before timing anything or claiming a speedup."""
    _load()
    return _lib is not None, (None if _err is None else str(_err))


def quantise_row(perm, y, phase, x0, width, octaves, out=None):
    """One row of quantised fbm, straight to bytes. Returns a ctypes buffer.

    Pass `out` from make_row_buffer(width) to reuse one allocation across the
    SH rows of a plane rather than allocating per row.
    """
    lib = _load()
    if lib is None:
        raise RuntimeError("libfbmcore unavailable: %s" % _err)
    if out is None:
        out = ctypes.create_string_buffer(width)
    lib.fbm_quantise_row(perm, y, phase, x0, width, octaves, out)
    return out


def make_row_buffer(width):
    return ctypes.create_string_buffer(width)


def plane(perm, phase, sw, sh, octaves, out=None):
    """A whole quantised plane as bytes. `out` may be a bytearray to fill."""
    lib = _load()
    if lib is None:
        raise RuntimeError("libfbmcore unavailable: %s" % _err)
    buf = ctypes.create_string_buffer(sw)
    dst = bytearray(sh * sw) if out is None else out
    for y in range(sh):
        lib.fbm_quantise_row(perm, y, phase, 0, sw, octaves, buf)
        dst[y * sw:(y + 1) * sw] = buf.raw[:sw]
    return dst
