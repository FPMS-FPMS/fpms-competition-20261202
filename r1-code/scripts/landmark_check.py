"""Are the three landmark boxes physically present? Frame-free.

fit_pose needs the triangle 548/604/1094 mm. Whether that triangle EXISTS in
the room is a question about the raw scan alone - no pose, no arena frame, no
slam. Cluster the scan in the sensor frame and print every pair of box-sized
clusters whose separation matches a side of it.
"""
import itertools, json, math, os, threading, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

Z = {k: v for k, v in json.load(
    open(os.path.expanduser('~/.fpms_zones.json'))).items()
     if not k.startswith('_')}
names = sorted(Z)
SIDES = {}
for a, b in itertools.combinations(names, 2):
    SIDES[(a, b)] = math.hypot(Z[a][0]-Z[b][0], Z[a][1]-Z[b][1])


class S(Node):
    def __init__(self):
        super().__init__('boxes')
        self.m = None
        self.create_subscription(LaserScan, '/scan_fixed',
                                 lambda m: setattr(self, 'm', m),
                                 qos_profile_sensor_data)


rclpy.init()
n = S()
ev = threading.Event()
threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                 for _ in iter(lambda: not ev.is_set(), False)],
                 daemon=True).start()
t0 = time.time()
while time.time()-t0 < 10 and n.m is None:
    time.sleep(0.05)
if n.m is None:
    print('  no scan'); raise SystemExit(1)
sc = n.m

# polar segmentation: cut on a range jump, same idea survey_zones uses
pts = []
for k, r in enumerate(sc.ranges):
    if math.isfinite(r) and 0.17 < r < 4.0:
        a = sc.angle_min + k*sc.angle_increment
        pts.append((r*1000.0*math.cos(a), r*1000.0*math.sin(a), r*1000.0))
cl, cur, prev = [], [], None
for p in pts:
    if prev is not None and abs(p[2]-prev) > 120.0:
        if len(cur) >= 3:
            cl.append(cur)
        cur = []
    cur.append(p)
    prev = p[2]
if len(cur) >= 3:
    cl.append(cur)

boxes = []
for c in cl:
    xs = [q[0] for q in c]
    ys = [q[1] for q in c]
    w = max(max(xs)-min(xs), max(ys)-min(ys))
    if 60.0 <= w <= 420.0:
        boxes.append((sum(xs)/len(xs), sum(ys)/len(ys), w, len(c)))

print('  %d box-sized clusters within 4 m (sensor frame, no pose used):' % len(boxes))
for x, y, w, cnt in sorted(boxes, key=lambda b: math.hypot(b[0], b[1])):
    print('      (%7.0f,%7.0f)  width %3.0f mm  %2d pts   %4.0f mm away'
          % (x, y, w, cnt, math.hypot(x, y)))

print('')
print('  the landmark triangle needs these separations:')
for (a, b), d in sorted(SIDES.items(), key=lambda kv: kv[1]):
    print('      %s-%s  %4.0f mm' % (a, b, d))
print('')
print('  pairs of clusters that match a side (within 90 mm):')
hits = 0
for p, q in itertools.combinations(boxes, 2):
    d = math.hypot(p[0]-q[0], p[1]-q[1])
    for (a, b), want in SIDES.items():
        if abs(d-want) < 90.0:
            hits += 1
            print('      %4.0f mm  ~ %s-%s (%4.0f)' % (d, a, b, want))
if not hits:
    print('      NONE - the triangle is not in this scan')
ev.set(); time.sleep(0.2); rclpy.shutdown()
