#!/usr/bin/env python3
"""Generate fpms_phase6_nav3.py = the current INTERNATIONALS_ROVER2 + NAV3.

Base is the spray-working build (md5 96aa5b71), not the original 8dc5b4c3 -
so the generated file keeps the working spray path as well as gaining NAV3.

The block is inserted immediately BEFORE `if __name__ == '__main__':`.
app.run() never returns, so any name defined after it is never bound at
runtime. This file has been bitten by exactly that before: _mission_queue used
to live below app.run and every dashboard QUEUE button raised NameError.
"""
import hashlib
import io
import os
import py_compile
import sys

BASE_MD5 = "96aa5b7199075420680f121fd7fb2520"
PRESPRAY_MD5 = "8dc5b4c3adcf43fe9f1849af80457cb9"
HOME = os.path.expanduser("~")
BASE = os.path.join(HOME, "INTERNATIONALS_ROVER2.py")
BLOCK = os.path.join(HOME, "nav", "tools", "nav3_block.py")
OUT = os.path.join(HOME, "fpms_phase6_nav3.py")
GUARD = "if __name__ == '__main__':"


def main():
    if not os.path.exists(BASE):
        print("FAIL: %s not found" % BASE)
        return 1
    src = io.open(BASE, encoding="utf-8").read()
    md5 = hashlib.md5(src.encode("utf-8")).hexdigest()
    if md5 == PRESPRAY_MD5:
        print("FAIL: base is the PRE-SPRAY build (8dc5b4c3). Expected the "
              "spray-working one (96aa5b71) - spray would be dead in the "
              "result. Refusing.")
        return 1
    if md5 != BASE_MD5:
        print("FAIL: base md5 is %s, expected %s - refusing to patch"
              % (md5, BASE_MD5))
        return 1
    print("base verified: %s (%d lines)" % (md5, src.count("\n") + 1))

    block = io.open(BLOCK, encoding="utf-8").read()
    if src.count(GUARD) != 1:
        print("FAIL: %d __main__ guards found" % src.count(GUARD))
        return 1

    head, tail = src.split(GUARD, 1)
    out = head + block + "\n\n" + GUARD + tail
    io.open(OUT, "w", encoding="utf-8").write(out)
    print("wrote %s (+%d lines)" % (OUT, out.count("\n") - src.count("\n")))

    try:
        py_compile.compile(OUT, doraise=True, cfile="/tmp/nav3check.pyc")
        print("syntax check: OK")
    except py_compile.PyCompileError as e:
        print("FAIL: syntax error:\n%s" % e)
        return 1

    after = out.split(GUARD, 1)[1]
    stray = [ln for ln in after.splitlines()
             if ln.startswith("def ") or ln.startswith("class ")]
    if stray:
        print("FAIL: definitions stranded after app.run(): %s" % stray)
        return 1
    print("nothing stranded after app.run(): OK")

    # The spray fix must survive into the generated file.
    if "VIA WATERD" not in out:
        print("FAIL: the spray fix is missing from the output")
        return 1
    print("spray fix present in output: OK")

    print("nav3 endpoints: %d, page: %s"
          % (out.count('@app.route("/api/nav3/'),
             "yes" if '@app.route("/nav3")' in out else "NO"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
