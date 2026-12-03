#!/usr/bin/env python3
import json, math, os, threading, time
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseStamped
TF = json.load(open(os.path.expanduser('~/.fpms_arena_tf.json')))
LY = math.radians(TF.get('laser_yaw_deg', 0.0))
W, H = TF['arena_mm']
q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
               history=HistoryPolicy.KEEP_LAST)
class S(Node):
    def __init__(self):
        super().__init__('where')
        self.s = None; self.p = None
        self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 's', m), q)
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 lambda m: setattr(self, 'p', m), 10)
rclpy.init(); n = S(); ev = threading.Event()
threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                 for _ in iter(lambda: not ev.is_set(), False)],
                 daemon=True).start()
t = time.time()+18
while time.time() < t and (n.s is None or n.p is None):
    time.sleep(0.1)
pp = n.p.pose.position; o = n.p.pose.orientation
hd = math.degrees(math.atan2(2*(o.w*o.z+o.x*o.y), 1-2*(o.y*o.y+o.z*o.z))) % 360
print('    rover at (%.0f, %.0f) heading %.1f deg   [home is 223,316 @ 90]'
      % (pp.x, pp.y, hd))
sc = n.s
best, bb = 1e9, 0.0
for i, r in enumerate(sc.ranges):
    if not (sc.range_min < r < sc.range_max):
        continue
    b = LY + sc.angle_min + i*sc.angle_increment
    b = (b + math.pi) % (2*math.pi) - math.pi
    if abs(b) <= math.radians(20) and r*1000 < best:
        best, bb = r*1000, math.degrees(b)
print('    nearest ahead: %.0f mm at %+.0f deg' % (best, bb))
print('    room to the far edge: %.0f mm' % (H - pp.y))
ev.set()
