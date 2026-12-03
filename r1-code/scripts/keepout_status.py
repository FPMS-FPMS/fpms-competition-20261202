#!/usr/bin/env python3
"""Report the keepout mask's geometry and whether Nav2 is actually using it.

Prints ONE line of JSON for the Cortex Map panel. Reports the mask as it was
GENERATED (from ~/.fpms_arena_tf.json) and whether the three parts that make a
keepout filter work are alive - a mask file on disk proves nothing on its own.
"""
import json, os, subprocess, time

TF = os.path.expanduser('~/.fpms_arena_tf.json')
PGM = os.path.expanduser('~/arena_keepout.pgm')
out = {'ok': False}
try:
    d = json.load(open(TF))
    out.update({
        'ok': True,
        'arena': d.get('arena_mm'),
        'margin_mm': d.get('margin_mm'),
        'theta_deg': d.get('theta_deg'),
        'home': d.get('home_arena'),
        'home_heading_deg': d.get('home_heading_deg'),
        'heading_measured': bool(d.get('heading_is_measured')),
        'free_m2': d.get('free_m2'),
        'at': d.get('at'),
        # the panel needs this to place returns correctly
        'laser_yaw_deg': d.get('laser_yaw_deg', 0.0),
    })
except Exception as e:
    out['why'] = f'no mask metadata: {e}'
    print(json.dumps(out)); raise SystemExit(0)

try:
    st = os.stat(PGM)
    out['mask_bytes'] = st.st_size
    out['mask_age_s'] = int(time.time() - st.st_mtime)
except Exception:
    out['ok'] = False
    out['why'] = 'the mask PGM is missing'

# all three parts must be alive, not just the mask file
alive = {}
for name, pat in (('mask_server', 'nav2_map_server/map_server'),
                  ('info_server', 'nav2_map_server/costmap_filter_info_server'),
                  ('planner', 'nav2_planner/planner_server')):
    try:
        r = subprocess.run(['pgrep', '-f', pat], capture_output=True, text=True,
                           timeout=8)
        alive[name] = bool(r.stdout.strip())
    except Exception:
        alive[name] = False
# The zones the planner actually targets. Reported here so the dashboard
# draws the SAME coordinates it plans to - two copies of a number drift.
try:
    z = json.load(open(os.path.expanduser('~/.fpms_zones.json')))
    out['zones'] = {k: v for k, v in z.items() if not k.startswith('_')}
except Exception as e:
    out['zones_why'] = str(e)

out['servers'] = alive
out['filter_live'] = all(alive.values())
print(json.dumps(out))
