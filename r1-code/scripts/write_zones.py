#!/usr/bin/env python3
"""Write surveyed zone coordinates into ~/.fpms_zones.json."""
import json, os, shutil, time

# REFUSE A STALE CACHE. This script applies /tmp/surveyed_zones.json,
# and a failed survey leaves the PREVIOUS run's file in place. That
# silently re-applied zones measured in a frame 94 deg out, four
# re-anchors in a row. If the file was not written just now, it is not
# this run's measurement and must not be trusted.
MAX_AGE_S = 180.0

def _refuse_if_stale(path):
    import os, time
    try:
        age = time.time() - os.path.getmtime(path)
    except OSError:
        return
    if age > MAX_AGE_S:
        print("  REFUSING %s: it is %.0f s old, so it is not this run's"
              " survey. Zones left unchanged." % (path, age))
        raise SystemExit(3)

Z = os.path.expanduser('~/.fpms_zones.json')
_refuse_if_stale('/tmp/surveyed_zones.json')
new = json.load(open('/tmp/surveyed_zones.json'))
old = json.load(open(Z))
shutil.copy(Z, Z + '.bak')
out = {"_comment": ("Zone centres in ARENA MILLIMETRES on the 1300 x 1950 carpet. "
                    "SURVEYED with scripts/survey_zones.py on %s, using EXACTLY "
                    "the panel's definition of an object position (centroid of "
                    "the cluster's visible points on the carpet, LINK_MM 150, "
                    "MIN_PTS 3) so the zone markers and the live circles "
                    "coincide. RE-SURVEY if obstacles() is ever retuned."
                    % time.strftime('%Y-%m-%d %H:%M')) }
for k in ('M3', 'M1', 'M2'):
    out[k] = new.get(k, old.get(k))
json.dump(out, open(Z, 'w'), indent=2)
for k in ('M3', 'M1', 'M2'):
    print(f"    {k}  {out[k]}   (was {old.get(k)})")
