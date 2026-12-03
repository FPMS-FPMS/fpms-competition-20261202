#!/usr/bin/env python3
"""Print the arena pose as "x y hdg". Read-only; nothing else, so a script can
read it without parsing a report."""
import math, os, sys, time, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped
Q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
               history=HistoryPolicy.KEEP_LAST)
rclpy.init()
n = Node('pose_print')
g = []
n.create_subscription(PoseStamped, '/rover/arena_pose', lambda m: g.append(m), Q)
t0 = time.time()
while time.time()-t0 < 6.0 and len(g) < 15:
    rclpy.spin_once(n, timeout_sec=0.1)
if not g:
    print('NOPOSE')
    sys.stdout.flush()
    os._exit(1)
m = g[-1]
o = m.pose.orientation
h = math.degrees(math.atan2(2*(o.w*o.z+o.x*o.y), 1-2*(o.y*o.y+o.z*o.z)))
print('%.1f %.1f %.1f' % (m.pose.position.x, m.pose.position.y, h))
sys.stdout.flush()
rclpy.shutdown()
os._exit(0)
