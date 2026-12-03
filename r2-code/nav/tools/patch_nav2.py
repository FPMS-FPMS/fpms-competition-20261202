#!/usr/bin/env python3
"""Generate fpms_phase6_nav2.py = INTERNATIONALS_ROVER2 + the NAV2 block.

Refuses to run against anything but the operator-confirmed golden build, the
same guard ~/water/patch_phase6.py uses. The golden file is the way back; if
the base is not what we think it is, generating from it is worse than not
generating at all.

The block is inserted immediately BEFORE `if __name__ == '__main__':`. That
placement matters: app.run() never returns, so a name defined after it is
never bound at runtime. This file has been bitten by exactly that before -
_mission_queue used to live below app.run and every dashboard QUEUE button
raised NameError.
"""
import hashlib
import os
import py_compile
import sys

GOLDEN_MD5 = "8dc5b4c3adcf43fe9f1849af80457cb9"
HOME = os.path.expanduser("~")
BASE = os.path.join(HOME, "INTERNATIONALS_ROVER2.py")
BLOCK = os.path.join(HOME, "nav", "tools", "nav2_block.py")
OUT = os.path.join(HOME, "fpms_phase6_nav2.py")
GUARD = "if __name__ == '__main__':"


def main():
    if not os.path.exists(BASE):
        print("FAIL: golden build not found at %s" % BASE)
        return 1
    src = open(BASE, encoding="utf-8").read()
    md5 = hashlib.md5(src.encode("utf-8")).hexdigest()
    if md5 != GOLDEN_MD5:
        print("FAIL: base md5 is %s, expected %s - refusing to patch"
              % (md5, GOLDEN_MD5))
        return 1
    print("base verified: %s (%d lines)" % (md5, src.count("\n") + 1))

    block = open(BLOCK, encoding="utf-8").read()
    if GUARD not in src:
        print("FAIL: could not find the __main__ guard")
        return 1
    if src.count(GUARD) != 1:
        print("FAIL: %d __main__ guards found" % src.count(GUARD))
        return 1

    head, tail = src.split(GUARD, 1)
    out = head + block + "\n\n" + GUARD + tail
    open(OUT, "w", encoding="utf-8").write(out)
    print("wrote %s (%d lines, +%d)"
          % (OUT, out.count("\n") + 1, out.count("\n") - src.count("\n")))

    # Byte-compile: a syntax error here would otherwise only surface when the
    # service failed to start, with the rover already on the floor.
    try:
        py_compile.compile(OUT, doraise=True, cfile="/tmp/nav2check.pyc")
        print("syntax check: OK")
    except py_compile.PyCompileError as e:
        print("FAIL: syntax error in generated file:\n%s" % e)
        return 1

    # Every new name must be bound before app.run().
    after = out.split(GUARD, 1)[1]
    stray = [ln for ln in after.splitlines()
             if ln.startswith("def ") or ln.startswith("class ")]
    if stray:
        print("FAIL: definitions after the guard: %s" % stray)
        return 1
    print("no definitions stranded after app.run(): OK")

    nroutes = out.count('@app.route("/api/nav2/')
    print("nav2 endpoints added: %d" % nroutes)
    print("\nNOT deployed. To deploy:")
    print("  sudo systemctl stop fpms-phase6")
    print("  cp %s ~/fpms_phase6_run.py" % OUT)
    print("  sudo systemctl start fpms-phase6")
    return 0


if __name__ == "__main__":
    sys.exit(main())
