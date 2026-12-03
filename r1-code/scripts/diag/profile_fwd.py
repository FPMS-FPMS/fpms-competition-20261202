#!/usr/bin/env python3
"""Raw ranges across the forward arc. No clustering, no frame, no filters."""
import json, math, os, statistics, threading, time
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
TF = json.load(open(os.path.expanduser('~/.fpms_arena_tf.json')))
LY = math.radians(TF.get('laser_yaw_deg', 0.0))
q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
               history=HistoryPolicy.KEEP_LAST)
class S(Node):
    def __init__(self):
        super().__init__('pf'); self.fr = []
        self.create_subscription(LaserScan, '/scan', lambda m: self.fr.append(m), q)
rclpy.init(); n = S(); ev = threading.Event()
threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                 for _ in iter(lambda: not ev.is_set(), False)],
                 daemon=True).start()
t = time.time()+18
while time.time() < t and len(n.fr) < 10:
    time.sleep(0.1)
fr = n.fr[-8:]; base = fr[0]
k = min(len(f.ranges) for f in fr)
rows = []
for i in range(k):
    vs = [f.ranges[i] for f in fr if math.isfinite(f.ranges[i])
          and base.range_min < f.ranges[i] < base.range_max]
    if len(vs) < 3:
        continue
    b = math.degrees(LY + base.angle_min + i*base.angle_increment)
    b = (b + 180) % 360 - 180
    if -32 <= b <= 32:
        rows.append((b, statistics.median(vs)*1000.0))
rows.sort()
print('  bearing off the nose, and the range returned (M3 should be ~1530 mm near 0 deg)')
for b, r in rows:
    bar = '#' * max(1, int(r/120))
    mark = '   <-- M3 expected here' if abs(b) < 4 else ''
    print('    %+6.1f deg  %6.0f mm  %s%s' % (b, r, bar, mark))
ev.set()
