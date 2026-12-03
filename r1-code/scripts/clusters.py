"""Every object the scanner can see, in arena coordinates. Read-only."""
import json, math, os, time, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import LaserScan

Q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
               history=HistoryPolicy.KEEP_LAST)
LASER_YAW = 6.0848
GAP = 90.0
W_ARENA, H_ARENA = 1300.0, 1950.0


def wrap(d):
    return (d + 180.0) % 360.0 - 180.0


class C(Node):
    def __init__(self):
        super().__init__('clusters')
        self.ap = self.sc = None
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 lambda m: setattr(self, 'ap', m), Q)
        self.create_subscription(LaserScan, '/scan_fixed',
                                 lambda m: setattr(self, 'sc', m), Q)


rclpy.init()
n = C()
t0 = time.time()
while time.time()-t0 < 7.0 and (n.ap is None or n.sc is None):
    rclpy.spin_once(n, timeout_sec=0.1)
p = n.ap.pose.position
o = n.ap.pose.orientation
hdg = math.degrees(math.atan2(2*(o.w*o.z+o.x*o.y), 1-2*(o.y*o.y+o.z*o.z)))
rx, ry = p.x, p.y
print('  rover (%.0f, %.0f) hdg %.1f' % (rx, ry, hdg))

sc = n.sc
lo = max(sc.range_min, 0.17)
pts = []
for k, r in enumerate(sc.ranges):
    if not (math.isfinite(r) and lo < r < sc.range_max):
        continue
    rel = math.degrees(sc.angle_min + k*sc.angle_increment) + LASER_YAW
    mm = r*1000.0
    th = math.radians(hdg + rel)
    x, y = rx + mm*math.cos(th), ry + mm*math.sin(th)
    pts.append((x, y, wrap(rel), mm))

# only what is ON the mat - the room beyond it is not an obstacle here
on = [q for q in pts if 0 <= q[0] <= W_ARENA and 0 <= q[1] <= H_ARENA]
print('  %d returns, %d of them inside the arena rectangle' % (len(pts), len(on)))

used = [False]*len(on)
groups = []
for i in range(len(on)):
    if used[i]:
        continue
    g = [i]
    used[i] = True
    ch = True
    while ch:
        ch = False
        for j in range(len(on)):
            if used[j]:
                continue
            for m in g:
                if math.hypot(on[j][0]-on[m][0], on[j][1]-on[m][1]) < GAP:
                    g.append(j)
                    used[j] = True
                    ch = True
                    break
    if len(g) >= 4:
        groups.append(g)

zones = json.load(open(os.path.expanduser('~/.fpms_zones.json')))
print('\n  %-22s %-7s %-8s %-9s %s'
      % ('centre', 'points', 'width', 'bearing', 'nearest known zone'))
groups.sort(key=lambda g: min(on[i][3] for i in g))
for g in groups:
    xs = [on[i][0] for i in g]
    ys = [on[i][1] for i in g]
    cx, cy = sum(xs)/len(g), sum(ys)/len(g)
    wide = max(max(xs)-min(xs), max(ys)-min(ys))
    brg = wrap(math.degrees(math.atan2(cy-ry, cx-rx)) - hdg)
    best, bd = '-', 1e9
    for k, v in zones.items():
        if not (isinstance(v, list) and len(v) >= 2):
            continue   # _comment and friends are not zones
        d = math.hypot(cx-float(v[0]), cy-float(v[1]))
        if d < bd:
            best, bd = k, d
    print('  (%5.0f,%5.0f)         %4d    %4.0f mm  %+6.1f    %s, %.0f mm away'
          % (cx, cy, len(g), wide, brg, best, bd))

for k in ("M1", "M2", "M3"):
    v = zones[k]
    zx, zy = float(v[0]), float(v[1])
    near = [q for q in pts if math.hypot(q[0]-zx, q[1]-zy) < 300.0]
    d = math.hypot(zx-rx, zy-ry)
    brg = wrap(math.degrees(math.atan2(zy-ry, zx-rx)) - hdg)
    print('\n  %s at (%.0f,%.0f): %.0f mm away, bearing %+.1f, '
          '%d returns within 300 mm of it' % (k, zx, zy, d, brg, len(near)))
    # what is on the line of sight to it?
    blk = None
    for q in pts:
        along = ((q[0]-rx)*(zx-rx) + (q[1]-ry)*(zy-ry))/max(d, 1.0)
        across = abs((q[0]-rx)*(zy-ry) - (q[1]-ry)*(zx-rx))/max(d, 1.0)
        if 200.0 < along < d - 200.0 and across < 160.0:
            if blk is None or along < blk[0]:
                blk = (along, q[0], q[1])
    if blk:
        print('      LINE OF SIGHT BLOCKED at %.0f mm by something at '
              '(%.0f,%.0f)' % (blk[0], blk[1], blk[2]))
    else:
        print('      line of sight is CLEAR')
rclpy.shutdown()
