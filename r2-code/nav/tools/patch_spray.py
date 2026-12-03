#!/usr/bin/env python3
"""Make spray work in the golden build. TWO functions changed, nothing else.

THE BUG
-------
    ESP_PORT = ".../platform-xhci-hcd.11.auto-usb-0:1:1.0-port0"
The real symlink has no "-port0" suffix, so serial.Serial(ESP_PORT) raises
FileNotFoundError. Both spray paths catch it and carry on: spray_step logs
"SPRAY FAILED" and the mission continues, and fpms_spray (the dashboard's TEST
SPRAY button, via /api/test_spray) logs "[SPRAY] No ESP32 serial. Skipping."
Every mission on this build has sprayed nothing, silently.

WHY NOT JUST FIX THE STRING
---------------------------
That port is ttyACM0, the ESP32-S3, and fpms-waterd owns it. Opening it from
phase6 as well would put two processes on one serial link, which the hardware
notes say never to do. waterd exposes the pump over HTTP, and that path is
verified: a 6s spray moved the tank level 1691 -> 1563, ~21 counts/s, no fault.

Both functions are therefore pointed at waterd. Imports are local to each
function so the blast radius is those two bodies and nothing else - golden
imports neither json nor urllib at module level.

The generated file is checked by reconstructing golden from it: undoing exactly
the two edits must give back the original byte for byte.
"""
import difflib
import hashlib
import io
import os
import py_compile
import sys

GOLDEN_MD5 = "8dc5b4c3adcf43fe9f1849af80457cb9"
HOME = os.path.expanduser("~")
BASE = os.path.join(HOME, "INTERNATIONALS_ROVER2.py")
OUT = os.path.join(HOME, "fpms_phase6_spray.py")

S1_START = "def spray_step(bot):"
S2_START = "def fpms_spray(ms=None):"
GAP = "\n\n\n"          # both functions are followed by blank lines

S1_NEW = '''def spray_step(bot, ms=3000):
    """Spray via waterd, which owns the pump.

    This used to open ESP_PORT directly. That constant carries a stray
    "-port0" the real symlink does not have, so every spray raised
    FileNotFoundError, was caught, and the mission continued having sprayed
    nothing. Correcting the string is NOT the fix: that port is the ESP32-S3
    and fpms-waterd holds it open, so phase6 opening it too would put two
    processes on one serial link.

    waterd's HTTP API is the supported way in, and it is verified: a 6s spray
    moved the tank level 1691 -> 1563, ~21 counts/s, no fault.
    """
    if not SPRAY_ENABLED:
        event("Spray disabled", "w")
        return True
    import json as _js
    import urllib.request as _ur

    def _wd(path, method="GET", timeout=20):
        req = _ur.Request("http://127.0.0.1:8087" + path, method=method)
        with _ur.urlopen(req, timeout=timeout) as r:
            return _js.loads(r.read().decode())

    lvl0 = None
    try:
        st = _wd("/status")
        lvl0 = st.get("lvl")
        if st.get("fault"):
            event("SPRAY: water fault before spraying: %s" % st["fault"], "e")
            return False
    except Exception as e:
        event("SPRAY FAILED: waterd unreachable (%s)" % e, "e")
        return False
    try:
        _wd("/spray?ms=%d" % int(ms), method="POST")
        event("SENT SPRAY:%d VIA WATERD" % int(ms), "w")
    except Exception as e:
        event("SPRAY FAILED: %s" % e, "e")
        return False
    time.sleep(ms / 1000.0 + 3.0)
    try:
        st = _wd("/status")
        lvl1 = st.get("lvl")
        drop = (lvl0 - lvl1) if (lvl0 is not None and lvl1 is not None) else None
        if st.get("fault"):
            event("SPRAY: water fault after spraying: %s" % st["fault"], "e")
            return False
        event("SPRAY DONE: level %s -> %s (%s counts)" % (lvl0, lvl1, drop), "k")
    except Exception:
        event("SPRAY sent, but the level could not be read back", "w")
    return True'''

S2_NEW = '''def fpms_spray(ms=None):
    """Spray via waterd. This was opening the same wrong ESP_PORT as
    spray_step, so the dashboard TEST SPRAY button silently did nothing -
    worse than an error, because it looks like the pump was tested."""
    if ms is None:
        ms = ESP32_SPRAY_MS
    if not ESP32_SPRAY_ENABLED:
        return False
    import json as _js
    import urllib.request as _ur
    try:
        req = _ur.Request("http://127.0.0.1:8087/spray?ms=%d" % int(ms),
                          method="POST")
        with _ur.urlopen(req, timeout=20) as r:
            _js.loads(r.read().decode())
        event("[SPRAY] Sent SPRAY:%d via waterd" % int(ms), "w")
        return True
    except Exception as e:
        event("[SPRAY] waterd send failed: %s" % e, "e")
        return False'''


def cut(src, start_marker):
    """Exact text of a function, located by its boundaries.

    Located by boundary rather than by a quoted literal on purpose: the
    original bodies contain escaped newlines inside f-strings, and getting the
    escaping wrong in a patch script is a silent way to edit the wrong thing.
    """
    i = src.index(start_marker)
    j = src.index(GAP, i)
    return src[i:j]


def main():
    src = io.open(BASE, encoding="utf-8").read()
    md5 = hashlib.md5(src.encode("utf-8")).hexdigest()
    if md5 != GOLDEN_MD5:
        print("FAIL: base md5 %s != %s - refusing" % (md5, GOLDEN_MD5))
        return 1
    print("base verified: %s" % md5)

    for marker in (S1_START, S2_START):
        if src.count(marker) != 1:
            print("FAIL: %r appears %d times, expected 1"
                  % (marker, src.count(marker)))
            return 1

    old1 = cut(src, S1_START)
    old2 = cut(src, S2_START)
    print("located spray_step (%d lines), fpms_spray (%d lines)"
          % (old1.count("\n") + 1, old2.count("\n") + 1))

    out = src.replace(old1, S1_NEW, 1).replace(old2, S2_NEW, 1)
    io.open(OUT, "w", encoding="utf-8").write(out)

    try:
        py_compile.compile(OUT, doraise=True, cfile="/tmp/spraycheck.pyc")
        print("syntax check: OK")
    except py_compile.PyCompileError as e:
        print("FAIL: %s" % e)
        return 1

    # Reconstruct golden by undoing exactly the two edits. Byte-for-byte or bust.
    back = out.replace(S1_NEW, old1, 1).replace(S2_NEW, old2, 1)
    if back != src:
        print("FAIL: text outside the two spray functions changed")
        return 1
    print("every byte outside the two spray functions is identical: OK")

    diff = list(difflib.unified_diff(src.splitlines(), out.splitlines(),
                                     lineterm="", n=0))
    added = sum(1 for l in diff if l.startswith("+") and not l.startswith("+++"))
    removed = sum(1 for l in diff if l.startswith("-") and not l.startswith("---"))
    print("diff vs golden: +%d/-%d lines, all inside spray_step/fpms_spray"
          % (added, removed))
    print("wrote %s" % OUT)
    return 0


if __name__ == "__main__":
    sys.exit(main())
