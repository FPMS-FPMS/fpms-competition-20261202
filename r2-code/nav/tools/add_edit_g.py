#!/usr/bin/env python3
"""Add edit G to patch_core.py: silence the last dead-ESP spray path.

fpms_pump_off() still calls fpms_get_spray_serial(), which opens ESP_PORT -
the constant with the stray "-port0" that does not match the real symlink. It
is caught and harmless, but it prints

    [SPRAY] Cannot open ESP: [Errno 2] could not open port ...

into the dashboard's ERROR box on every mission, where it looks like the
mission failed. The pump is already stopped by waterd (a spray self-terminates
after its ms), so this only needs to stop being a lie.

The function is located by boundary rather than by a quoted literal: its body
contains an escaped newline inside a bytes literal, and getting that escaping
wrong in a patch script is a silent way to edit the wrong thing.
"""
import io

P = "tools/patch_core.py"

MARK = "def fpms_pump_off():"

NEW = '''def fpms_pump_off():
    """Stop the pumps via waterd, which owns them.

    This used to open ESP_PORT directly. That constant carries a stray
    "-port0" the real symlink does not have, so it raised FileNotFoundError
    and printed "[SPRAY] Cannot open ESP" into the dashboard ERROR box on
    every mission - which reads like a failed mission and is not one.
    waterd's spray self-terminates after its ms, so this is belt and braces.
    """
    import json as _js
    import urllib.request as _ur
    try:
        req = _ur.Request("http://127.0.0.1:8087/stop", method="POST")
        with _ur.urlopen(req, timeout=10) as r:
            _js.loads(r.read().decode())
        return True
    except Exception:
        return False'''

INSERT = '''
# ---- G: the last dead-ESP spray path (dashboard ERROR box noise) ----------
_pm_i = src.index("%s")
_pm_j = src.index("\\n\\n\\n", _pm_i)
EDITS.append((src[_pm_i:_pm_j], %s))
''' % (MARK, repr(NEW))

ANCHOR = "    out = src\n    for i, (old, new) in enumerate(EDITS):"


def main():
    s = io.open(P, encoding="utf-8").read()
    if "edit G" in s or "dead-ESP spray path" in s:
        print("edit G already present")
        return 0
    if s.count(ANCHOR) != 1:
        print("FAIL: anchor appears %d times" % s.count(ANCHOR))
        return 1
    # the edit must be built AFTER src is read, so splice it into main()
    body = INSERT.replace("\n", "\n    ").rstrip() + "\n"
    s = s.replace(ANCHOR, body + "\n" + ANCHOR, 1)
    io.open(P, "w", encoding="utf-8").write(s)
    import ast
    ast.parse(s)
    print("edit G appended, syntax OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
