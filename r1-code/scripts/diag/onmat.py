#!/usr/bin/env python3
"""Every LiDAR object, converted to arena mm - on the mat or off it.

plan_to.py looks for three objects in a row with gaps of 300-700 mm. Nothing in
that rule says they have to be ON THE CARPET, so furniture in the room can form
a convincing row. This lists what is where.
"""
import json, math, os, statistics, threading, time
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

TF = json.load(open(os.path.expanduser('~/.fpms_arena_tf.json')))
dx, dy, th = TF['dx_mm'], TF['dy_mm'], math.radians(TF['theta_deg'])
W, H = TF['arena_mm']
ci, si = math.cos(-th), math.sin(-th)
def arena(mx, my):
    ux, uy = mx-dx, my-dy
    return ci*ux - si*uy, si*ux + ci*uy


class S(Node):
    def __init__(self):
        super().__init__('onmat')
        q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                       history=HistoryPolicy.KEEP_LAST)
        self.fr = []
        self.create_subscription(LaserScan, '/scan', lambda m: self.fr.append(m), q)
        self.buf = Buffer(); self.lis = TransformListener(self.buf, self)

    def tf(self, a, c, n=80):
        for _ in range(n):
            try:
                t = self.buf.lookup_transform(a, c, rclpy.time.Time())
                tr, r = t.transform.translation, t.transform.rotation
                return (tr.x*1000, tr.y*1000,
                        math.atan2(2*(r.w*r.z+r.x*r.y), 1-2*(r.y*r.y+r.z*r.z)))
            except Exception:
                time.sleep(0.05)
        return None


rclpy.init(); n = S(); ev = threading.Event()
threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                 for _ in iter(lambda: not ev.is_set(), False)],
                 daemon=True).start()
t = time.time()+22
while time.time() < t and len(n.fr) < 14:
    time.sleep(0.1)
p = n.tf('map', 'base_laser')
fr = n.fr[-12:]; base = fr[0]
k = min(len(f.ranges) for f in fr)
pol = []
for i in range(k):
    vs = [f.ranges[i] for f in fr if math.isfinite(f.ranges[i])
          and base.range_min < f.ranges[i] < base.range_max]
    if len(vs) >= 4:
        rr = statistics.median(vs)*1000.0
        if 150 < rr < 3200:
            pol.append((base.angle_min+i*base.angle_increment, rr))
pol.sort()
groups, cur = [], [pol[0]]
for ang, rr in pol[1:]:
    if abs(ang-cur[-1][0]) < math.radians(4) and abs(rr-cur[-1][1]) < 120:
        cur.append((ang, rr))
    else:
        groups.append(cur); cur = [(ang, rr)]
groups.append(cur)
px, py, ph = p
c, s = math.cos(ph), math.sin(ph)
on, off = [], []
for g in groups:
    if len(g) < 3:
        continue
    d = min(rr for _, rr in g)
    mid = (g[0][0]+g[-1][0])/2.0
    w = (g[-1][0]-g[0][0])*d
    if not (25 < w < 700):
        continue
    bx, by = d*math.cos(mid), d*math.sin(mid)
    ax, ay = arena(px+bx*c-by*s, py+bx*s+by*c)
    (on if (-60 <= ax <= W+60 and -60 <= ay <= H+60) else off).append((ax, ay, d, w))
print(f"  ON the mat ({len(on)}):")
for ax, ay, d, w in sorted(on, key=lambda t: t[2]):
    print(f"    arena ({ax:6.0f},{ay:6.0f})   {d:5.0f} mm away, ~{w:.0f} mm wide")
print(f"  OFF the mat ({len(off)}), nearest 6:")
for ax, ay, d, w in sorted(off, key=lambda t: t[2])[:6]:
    print(f"    arena ({ax:6.0f},{ay:6.0f})   {d:5.0f} mm away, ~{w:.0f} mm wide")
print(f"\n  plan_to.py needs THREE in a row on the mat; there are {len(on)} on it.")
ev.set(); n.destroy_node(); rclpy.shutdown()
