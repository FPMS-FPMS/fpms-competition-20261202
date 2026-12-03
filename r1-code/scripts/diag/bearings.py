#!/usr/bin/env python3
"""Where is each zone, as an angle off the rover's NOSE?

0 deg is straight ahead, + is to the LEFT, - is to the RIGHT. Two independent
answers printed side by side:
  * what the stored zone coordinate implies
  * what the LiDAR actually returns at that bearing
If they disagree, the zone is wrong. If they agree but do not match what you
see on the carpet, the rover's heading is wrong.
"""
import json, math, os, statistics, threading, time
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseStamped

ZONES = {k: v for k, v in json.load(
    open(os.path.expanduser('~/.fpms_zones.json'))).items() if not k.startswith('_')}
q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
               history=HistoryPolicy.KEEP_LAST)
class S(Node):
    def __init__(self):
        super().__init__('bear')
        self.fr = []; self.pose = None
        self.create_subscription(LaserScan, '/scan', lambda m: self.fr.append(m), q)
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 lambda m: setattr(self, 'pose', m), 10)
rclpy.init(); n = S(); ev = threading.Event()
threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                 for _ in iter(lambda: not ev.is_set(), False)],
                 daemon=True).start()
t = time.time()+22
while time.time() < t and (len(n.fr) < 12 or n.pose is None):
    time.sleep(0.1)
po = n.pose; pr = po.pose.position; o = po.pose.orientation
ph = math.atan2(2*(o.w*o.z+o.x*o.y), 1-2*(o.y*o.y+o.z*o.z))
print(f"  rover at ({pr.x:.0f}, {pr.y:.0f}) heading {math.degrees(ph)%360:.1f} deg "
      f"(90 = up the carpet)\n")

fr = n.fr[-12:]; base = fr[0]
k = min(len(f.ranges) for f in fr)
rng = {}
for i in range(k):
    vs = [f.ranges[i] for f in fr if math.isfinite(f.ranges[i])
          and base.range_min < f.ranges[i] < base.range_max]
    if len(vs) >= 4:
        # bearing relative to the NOSE, in degrees, + is left
        b = math.degrees(base.angle_min + i*base.angle_increment)
        b = (b + 180) % 360 - 180
        rng.setdefault(round(b), []).append(statistics.median(vs)*1000.0)

print(f"  {'zone':5s} {'at arena':>14s} {'range':>7s} {'off the nose':>13s}   "
      f"what the LiDAR returns there")
for nm in sorted(ZONES, key=lambda z: -math.degrees(math.atan2(
        ZONES[z][1]-pr.y, ZONES[z][0]-pr.x))):
    zx, zy = ZONES[nm]
    d = math.hypot(zx-pr.x, zy-pr.y)
    rel = math.degrees(math.atan2(zy-pr.y, zx-pr.x) - ph)
    rel = (rel + 180) % 360 - 180
    near = []
    for off in range(-4, 5):
        near += rng.get(round(rel)+off, [])
    seen = f"{min(near):.0f} mm" if near else "nothing"
    side = 'AHEAD' if abs(rel) < 8 else ('LEFT' if rel > 0 else 'RIGHT')
    print(f"  {nm:5s} ({zx:5.0f},{zy:5.0f}) {d:7.0f} {rel:+8.1f} {side:>5s}   "
          f"{seen}" + (f"  (zone says {d:.0f})" if near else ""))

print(f"\n  nearest return in each 10 deg band around the nose:")
for b0 in range(-40, 41, 10):
    v = []
    for off in range(-5, 6):
        v += rng.get(b0+off, [])
    tag = '  <-- straight ahead' if b0 == 0 else ''
    print(f"    {b0:+4d} deg  {min(v):6.0f} mm" % () if v else
          f"    {b0:+4d} deg  nothing", end='')
    print(tag)
ev.set(); n.destroy_node(); rclpy.shutdown()
