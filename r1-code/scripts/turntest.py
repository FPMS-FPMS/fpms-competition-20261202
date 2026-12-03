#!/usr/bin/env python3
"""Measure what this chassis's TURN actually costs, in two configurations.

The curve follower's facing pivot took three attempts, 26 s and still landed
7.5 deg off, every attempt timing out. The rate measured out at 1.94 deg/s
while the time caps were sized on 10 deg/s. drive_node turns out to drive a
"pivot" as an ARC at outer 26 / inner -10 duty with max_turn_pwm 60, against a
hard MAX_PWM of 100 - so there may simply be duty left on the table.

This turns +40 then -40 in each configuration and reports the rate and the
error. It is the measurement needed before changing a parameter that every
mission, M1 included, shares.
"""
import math
import os
import subprocess
import sys
import time

# realpath, because ~/turntest is a symlink and abspath would
# resolve to /home/ubuntu where these modules do not live
HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)
import rclpy                                   # noqa: E402
import route_follow as rf                      # noqa: E402
import importlib.util                          # noqa: E402

spec = importlib.util.spec_from_file_location(
    'rc', os.path.join(HERE,
                       'route_curve.py'))
rc = importlib.util.module_from_spec(spec)
spec.loader.exec_module(rc)

CONFIGS = [
    ('arc  26/-10 cap60', [('turn_mode', 'arc'), ('max_turn_pwm', '60'),
                           ('arc_outer_pwm', '26'), ('arc_inner_pwm', '-10')]),
    ('spin cap 100     ', [('turn_mode', 'spin'), ('max_turn_pwm', '100')]),
]


def setp(pairs):
    for k, v in pairs:
        subprocess.run(['ros2', 'param', 'set', '/drive_node', k, v],
                       capture_output=True, text=True, timeout=25)


def main():
    go = '--go' in sys.argv
    print('=' * 68)
    print('  TURN COST, measured.  +40 then -40 in each configuration')
    print('=' * 68)
    if not go:
        print('  (pass --go; this turns the rover in place, about 23 mm of '
              'drift per turn)')
        return 0
    rclpy.init()
    n = rc.Curver()
    n.start_spinning()
    try:
        q = n.pose()
        for _ in range(40):
            if q is not None:
                break
            n.spin(0.1)
            q = n.pose()
        if q is None:
            print('  no pose'); return 1
        print('  starting at (%.0f, %.0f) hdg %.1f' % q)
        room = min(q[0], 1300.0 - q[0], q[1], 1950.0 - q[1])
        print('  %.0f mm to the nearest edge (a corner sweeps ~200)' % room)
        if room < 240.0:
            print('  TOO CLOSE TO AN EDGE to turn safely - not turning.')
            return 1
        for name, pairs in CONFIGS:
            setp(pairs)
            time.sleep(1.0)
            for want_rel in (+40.0, -40.0):
                q0 = n.pose()
                t0 = time.time()
                ok, why = n.turn_to(rf.wrap(q0[2] + want_rel))
                dt = time.time() - t0
                q1 = n.pose() or q0
                did = rf.wrap(q1[2] - q0[2])
                drift = math.hypot(q1[0]-q0[0], q1[1]-q0[1])
                print('    %s  asked %+5.1f  did %+6.1f in %5.1f s '
                      '= %4.2f deg/s   off %4.1f   drift %3.0f mm'
                      % (name, want_rel, did, dt,
                         abs(did)/max(dt, 0.01), abs(rf.wrap(want_rel - did)),
                         drift))
                n.settle()
        print()
        print('  restoring the configuration M1 drives on')
        setp(CONFIGS[0][1])
        return 0
    finally:
        try:
            setp(CONFIGS[0][1])
            n.stop()
            n.stop_spinning()
            n.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    sys.exit(main())
