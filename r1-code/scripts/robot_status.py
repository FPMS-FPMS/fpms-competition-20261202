#!/usr/bin/env python3
"""Report what is actually running, as JSON for the dashboard.

Counted with ps rather than shell interpolation: `pgrep -fc` prints 0 AND
exits non-zero, so `$(pgrep -fc x || echo 0)` yields "0\n0" and produces
invalid JSON - which is how the first version of this broke.
"""
import json, subprocess


def count(pattern):
    out = subprocess.run(['ps', '-eo', 'args'], capture_output=True, text=True).stdout
    return sum(1 for l in out.splitlines() if pattern in l and 'grep' not in l)


svc = subprocess.run(['systemctl', 'is-active', 'fpms-ros-rover1'],
                     capture_output=True, text=True).stdout.strip()
drv = count('Mcnamu_driver_x1')   # the genuine X1 driver (replaced drive_node)
nav = count('nav2_bt_navigator')
ctl = count('nav2_controller')
sob = count('scan_odom_bridge')
print(json.dumps({
    'ok': True,
    'service': svc,
    'drive_node': drv,
    'nav2_bt': nav,
    'nav2_controller': ctl,
    'scan_odom': sob,
    'ready': svc == 'active' and drv > 0,   # legs drive via the X1 driver; nav2/scan_odom not required
}))
