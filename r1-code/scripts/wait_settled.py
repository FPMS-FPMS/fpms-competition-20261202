#!/usr/bin/env python3
"""Wait until slam_toolbox's pose stops moving, then say so.

After a restart slam re-localises, and its map->base_link wanders for a while.
Anchoring the arena frame on an unsettled pose bakes that wander in: the anchor
was taken at 90 deg and the pose had moved 78 deg by the time anything used it.
Once settled this rover repeats to ~0.0 mm / 0.15 deg, so a quiet window is
unambiguous.
"""
import math, sys, threading, time
import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener

# QUIET_S 4.0, not 12.0. This is the window of NO pose change that proves
# slam has settled, and it was the second largest cost in the re-anchor
# (measured 14 s of 87). Once settled this pose repeats to 0.0 mm and
# 0.02 deg, so 4 s of stillness is as convincing as 12 and saves 8 s off
# every re-anchor. POS_TOL/ANG_TOL/MAX_WAIT unchanged.
QUIET_S, POS_TOL, ANG_TOL, MAX_WAIT = 4.0, 6.0, 0.4, 150.0
class T(Node):
    def __init__(self):
        super().__init__('settle')
        self.buf = Buffer(); self.l = TransformListener(self.buf, self)
    def pose(self):
        try:
            t = self.buf.lookup_transform('map', 'base_link', rclpy.time.Time())
            tr, r = t.transform.translation, t.transform.rotation
            return (tr.x*1000, tr.y*1000,
                    math.degrees(math.atan2(2*(r.w*r.z+r.x*r.y),
                                            1-2*(r.y*r.y+r.z*r.z))))
        except Exception:
            return None
rclpy.init(); n = T(); ev = threading.Event()
threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                 for _ in iter(lambda: not ev.is_set(), False)],
                 daemon=True).start()
t0 = time.time()
ref, ref_t = None, time.time()
while time.time() - t0 < MAX_WAIT:
    p = n.pose()
    if p is None:
        time.sleep(0.5); continue
    if ref is None:
        ref, ref_t = p, time.time()
    dp = math.hypot(p[0]-ref[0], p[1]-ref[1])
    da = abs((p[2]-ref[2]+180) % 360 - 180)
    if dp > POS_TOL or da > ANG_TOL:
        print('    moved %.0f mm / %.2f deg - restarting the quiet window' % (dp, da))
        ref, ref_t = p, time.time()
    elif time.time() - ref_t >= QUIET_S:
        print('    SETTLED: %.0f mm, %.2f deg over %.0f s at (%.0f, %.0f) %.2f deg'
              % (dp, da, QUIET_S, p[0], p[1], p[2]))
        ev.set(); sys.exit(0)
    time.sleep(1.0)
print('    NOT settled within %.0f s - do not anchor on this' % MAX_WAIT)
ev.set(); sys.exit(1)
