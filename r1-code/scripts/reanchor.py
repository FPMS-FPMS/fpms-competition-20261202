#!/usr/bin/env python3
"""Re-anchor the arena frame on HOME, in one process, in about a second.

    ~/reanchor            show what it would correct
    ~/reanchor --go       apply it

WHY IT IS ONE PROCESS. The first version shelled out to ~/pose twice and to
~/pose-nudge, which calls ~/pose again - four Python+rclpy startups for three
numbers, and it took 9.1 s. rclpy startup is the whole cost here, so this does
the lot in one: subscribe, take one pose, write the transform, read it back.

WHY IT IS NOT ~/home-reset. home-reset restarts slam_toolbox, regenerates the
keepout mask PGM, restarts Nav2 so the mask server re-reads it, and re-runs the
selftest. That is right after the rover has been carried, and it takes minutes.
When the rover is simply standing on HOME with a centimetre or two of drift,
the only thing that has to change is the arena->map offset, which odom_node
re-reads by mtime.

THE LIMIT IS THE KEEPOUT MASK. It is a bitmap built from the transform as it
was, so shifting the transform slides the mat under it by the same amount. The
mask carries a 120 mm margin that absorbs a small correction; a large one
spends the margin that keeps the rover on the carpet, and then the honest
answer is a full home-reset.

THE ROTATION PIVOTS ABOUT THE ROVER, not the frame origin - the same maths as
pose_nudge, and for the same measured reason: computing the offset with the old
theta while also changing theta moved a +30/-12/+2 correction by only +19/-3.
"""
import json
import math
import os
import shutil
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped

HOME = (223.0, 316.0, 90.0)
SOFT_MM = 60.0
HARD_MM = 250.0
TF_F = os.path.expanduser('~/.fpms_arena_tf.json')
Q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)


def main():
    go = '--go' in sys.argv
    t0 = time.time()
    rclpy.init()
    n = Node('reanchor')
    box = {}

    def cb(m):
        q = m.pose.orientation
        box['p'] = (m.pose.position.x, m.pose.position.y,
                    math.degrees(math.atan2(2*(q.w*q.z), 1-2*q.z*q.z)))

    n.create_subscription(PoseStamped, '/rover/arena_pose', cb, Q)
    t = time.time()
    while 'p' not in box and time.time() - t < 6.0:
        rclpy.spin_once(n, timeout_sec=0.05)
    if 'p' not in box:
        print('  no pose on /rover/arena_pose - is slam up?')
        rclpy.shutdown()
        return 1
    p = box['p']
    ex, ey = HOME[0] - p[0], HOME[1] - p[1]
    eh = ((HOME[2] - p[2] + 180.0) % 360.0) - 180.0
    mag = math.hypot(ex, ey)
    print('  rover reads (%.0f, %.0f) hdg %.1f' % p)
    print('  correction  %+.0f mm x, %+.0f mm y, %+.1f deg  (%.0f mm)'
          % (ex, ey, eh, mag))
    if mag > HARD_MM:
        print('\n  REFUSED: %.0f mm is not drift, it is a different place.'
              ' Put it on HOME, or run ~/home-reset.' % mag)
        rclpy.shutdown()
        return 1
    if mag > SOFT_MM:
        print('\n  %.0f mm is past the %.0f mm this is for: the keepout mask'
              ' is built from the' % (mag, SOFT_MM))
        print('  old transform, so shifting this far spends its 120 mm margin.'
              ' Run ~/home-reset.')
        rclpy.shutdown()
        return 1
    if not go:
        print('\n  (nothing changed - pass --go)')
        rclpy.shutdown()
        return 0

    tf = json.load(open(TF_F))
    th_old = math.radians(tf['theta_deg'])
    th_new = math.radians(tf['theta_deg'] - eh)
    co, so = math.cos(th_old), math.sin(th_old)
    cn, sn = math.cos(th_new), math.sin(th_new)
    mx = co * p[0] - so * p[1] + tf['dx_mm']
    my = so * p[0] + co * p[1] + tf['dy_mm']
    ux, uy = mx - tf['dx_mm'], my - tf['dy_mm']
    ax = co * ux + so * uy
    ay = -so * ux + co * uy
    new = dict(tf)
    new['dx_mm'] = mx - (cn * ax - sn * ay) - (cn * ex - sn * ey)
    new['dy_mm'] = my - (sn * ax + cn * ay) - (sn * ex + cn * ey)
    new['theta_deg'] = tf['theta_deg'] - eh
    new['reanchored_at'] = time.time()
    shutil.copy2(TF_F, TF_F + '.before-reanchor')
    tmp = TF_F + '.tmp'
    with open(tmp, 'w') as f:
        json.dump(new, f, indent=1)
    os.replace(tmp, TF_F)        # atomic: odom_node must never read half a frame

    box.pop('p', None)
    t = time.time()
    while 'p' not in box and time.time() - t < 3.0:
        rclpy.spin_once(n, timeout_sec=0.05)
    a = box.get('p')
    if a:
        print('\n  now reads (%.0f, %.0f) hdg %.1f  -  %.0f mm from HOME'
              % (a[0], a[1], a[2], math.hypot(HOME[0]-a[0], HOME[1]-a[1])))
    print('  re-anchored in %.1f s   (mask NOT rebuilt - right for a drift'
          ' this small)' % (time.time() - t0))
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
