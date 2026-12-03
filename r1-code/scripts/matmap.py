#!/usr/bin/env python3
"""Print what the LiDAR sees of the mat, as a map. Read-only, no publisher.

50 mm cells. '#' is something the scanner returned, '.' is mat it has seen and
found empty, ' ' is mat it has no returns from (shadowed or out of view).
'R' the rover, 'H' home, '1' '2' '3' the surveyed markers.
"""
import json
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan

Q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
               history=HistoryPolicy.KEEP_LAST)
LZ = 6.0848
SELF_LO, SELF_HI = 90.0, 150.0
CELL = 50.0
W_ARENA, H_ARENA = 1300.0, 1950.0
ROVER_R = 145.0


def wrap(d):
    return (d + 180.0) % 360.0 - 180.0


class M(Node):
    def __init__(self):
        super().__init__('matmap')
        self.ap = None
        self.sc = None
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 lambda m: setattr(self, 'ap', m), Q)
        self.create_subscription(LaserScan, '/scan_fixed',
                                 lambda m: setattr(self, 'sc', m), Q)


def main():
    rclpy.init()
    n = M()
    t0 = time.time()
    while time.time()-t0 < 8.0 and (n.ap is None or n.sc is None):
        rclpy.spin_once(n, timeout_sec=0.1)
    if n.ap is None or n.sc is None:
        print('  no pose or no scan')
        return 1
    p, o = n.ap.pose.position, n.ap.pose.orientation
    hdg = math.degrees(math.atan2(2*(o.w*o.z+o.x*o.y),
                                  1-2*(o.y*o.y+o.z*o.z)))
    rx, ry = p.x, p.y

    nx = int(W_ARENA/CELL)
    ny = int(H_ARENA/CELL)
    hit = [[0]*nx for _ in range(ny)]
    seen = [[0]*nx for _ in range(ny)]

    got, last = 0, None
    t0 = time.time()
    while got < 25 and time.time()-t0 < 10.0:
        rclpy.spin_once(n, timeout_sec=0.02)
        if n.sc is None or n.sc is last:
            continue
        last = n.sc
        got += 1
        for k, r in enumerate(n.sc.ranges):
            mm = r*1000.0
            if not (math.isfinite(r) and mm > 35.0 and r < n.sc.range_max):
                continue
            a = n.sc.angle_min + k*n.sc.angle_increment + math.radians(LZ)
            if SELF_LO <= wrap(math.degrees(a)) <= SELF_HI:
                continue
            th = math.radians(hdg) + a
            # mark the ray as seen-empty up to the return, and the return itself
            steps = int(mm/CELL)
            for i in range(1, max(1, steps)):
                d = i*CELL
                x, y = rx + d*math.cos(th), ry + d*math.sin(th)
                cx, cy = int(x/CELL), int(y/CELL)
                if 0 <= cx < nx and 0 <= cy < ny:
                    seen[cy][cx] += 1
            x, y = rx + mm*math.cos(th), ry + mm*math.sin(th)
            cx, cy = int(x/CELL), int(y/CELL)
            if 0 <= cx < nx and 0 <= cy < ny:
                hit[cy][cx] += 1

    z = json.load(open(os.path.expanduser('~/.fpms_zones.json')))
    tf = json.load(open(os.path.expanduser('~/.fpms_arena_tf.json')))
    marks = {}
    for k in ('M1', 'M2', 'M3'):
        v = z.get(k)
        if isinstance(v, list) and len(v) >= 2:
            marks[(int(float(v[1])/CELL), int(float(v[0])/CELL))] = k[-1]
    hx, hy = tf['home_arena'][0], tf['home_arena'][1]
    marks[(int(hy/CELL), int(hx/CELL))] = 'H'
    marks[(int(ry/CELL), int(rx/CELL))] = 'R'

    print('  the mat as the scanner sees it, 50 mm cells, %d scans' % got)
    print('  R rover (%.0f,%.0f) hdg %.1f   H home   1 2 3 markers'
          % (rx, ry, hdg))
    print("  '#' returns   '.' seen empty   ' ' no returns (shadow)\n")
    print('        x=0' + ' '*(nx-8) + 'x=1300')
    for cy in range(ny-1, -1, -1):
        row = ''
        for cx in range(nx):
            if (cy, cx) in marks:
                row += marks[(cy, cx)]
            elif hit[cy][cx] >= 3:
                row += '#'
            elif seen[cy][cx] >= 3:
                row += '.'
            else:
                row += ' '
        print('  %4d |%s|' % (int(cy*CELL), row))
    print('       +' + '-'*nx + '+')
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    rc = main()
    sys.stdout.flush()
    os._exit(rc)
