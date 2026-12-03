#!/usr/bin/env python3
"""Full mission: go to a zone, dwell, come home. Nav2 the whole way.

    full_mission.py M3 [--dwell 3]

Both legs are NavigateToPose goals, so each is planned, followed with
Regulated Pure Pursuit and re-planned at 1 Hz. That is what makes it work
from anywhere: the follower re-aims at the path every cycle, so neither leg
depends on where the previous one ended up.

HOME is recorded from the arena frame, not from where the rover happens to
be standing - "back home" has to mean the home corner even if the outbound
leg finished somewhere unexpected.

Reports each leg's error so a bad mission is obvious rather than silent.
"""
import json, math, os, subprocess, sys, time

TARGET = (sys.argv[1] if len(sys.argv) > 1 else 'M3').upper()
DWELL = 3.0
if '--dwell' in sys.argv:
    DWELL = float(sys.argv[sys.argv.index('--dwell') + 1])
GOTO = os.path.expanduser('~/goto.py')
TF = json.load(open(os.path.expanduser('~/.fpms_arena_tf.json')))
HOME = TF['home_arena']


def leg(arg, label):
    print('  --- %s ---' % label, flush=True)
    r = subprocess.run(['python3', GOTO] + arg.split(),
                       capture_output=True, text=True, timeout=320)
    out = [l for l in (r.stdout or '').splitlines() if l.strip()]
    for l in out:
        if any(k in l for k in ('from (', 'FINISHED', 'goal heading',
                                'REJECTED', 'not accepted', 'no ')):
            print('   ', l.strip(), flush=True)
    fin = [l for l in out if 'FINISHED' in l]
    if not fin:
        return None
    try:
        return float(fin[-1].split(',')[-1].strip().split()[0])
    except Exception:
        return None


print('  FULL MISSION %s  (out, dwell %.0fs, home)' % (TARGET, DWELL), flush=True)
e_out = leg(TARGET, 'outbound to %s' % TARGET)
if e_out is None:
    print('  outbound failed - NOT attempting the return leg'); sys.exit(1)
print('  --- dwell %.0f s ---' % DWELL, flush=True)
time.sleep(DWELL)
e_home = leg('HOME', 'return to home')
print()
print('  RESULT  outbound %s   return %s'
      % (('%.0f mm from %s' % (e_out, TARGET)) if e_out is not None else 'failed',
         ('%.0f mm from home' % e_home) if e_home is not None else 'failed'))
