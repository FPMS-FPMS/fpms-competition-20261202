#!/usr/bin/env python3
"""Re-identify M3/M1/M2 from scratch, by ORDER as the rover sees them.

After the scanner's mounting yaw was corrected, every previously surveyed zone
moved by ~350 mm, so matching new clusters to the OLD coordinates mis-assigned
them - M1 grabbed M2's object. Proximity to a stale number is not identity.

The operator's convention is the identity: M3 leftmost, then M1, then M2, as
the rover sees them facing the markers. That is a property of the arrangement,
not of any previous measurement, so it survives a change in sensor geometry.

Rover 2 is excluded by its known position - it is a rover, not a zone.
"""
import json, math, os, statistics, threading, time
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseStamped

LINK_MM, MIN_PTS, BODY = 150.0, 3, 170.0
# WIDTH is what separates a zone box from clutter. Measured on this mat:
# boxes 145, 208, 250 mm; clutter 69 and 45 mm. Without this filter the
# identifier took the wrong three objects and shifted every label by one,
# calling M1's position "M3" and a piece of clutter "M2".
ZONE_MIN_W, ZONE_MAX_W = 110.0, 400.0
ROVER2, R2_NEAR, BATCHES = (1098.0, 346.0), 400.0, 6
TF = json.load(open(os.path.expanduser('~/.fpms_arena_tf.json')))
# The scanner is mounted ~6 deg off the rover's forward axis. Recorded from the
# live TF tree by make_keepout.py; a scan converted without it is rotated.
LASER_YAW = math.radians(TF.get('laser_yaw_deg', 0.0))
W, H = TF['arena_mm']
q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
               history=HistoryPolicy.KEEP_LAST)
class S(Node):
    def __init__(self):
        super().__init__('ri')
        self.scan = None; self.pose = None
        self.create_subscription(LaserScan, '/scan_fixed',
                                 lambda m: setattr(self, 'scan', m), q)
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 lambda m: setattr(self, 'pose', m), 10)
rclpy.init(); n = S(); ev = threading.Event()
threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                 for _ in iter(lambda: not ev.is_set(), False)],
                 daemon=True).start()
t = time.time()+20
while time.time() < t and (n.scan is None or n.pose is None):
    time.sleep(0.1)
runs = []
for _ in range(BATCHES):
    time.sleep(1.4)
    sc, po = n.scan, n.pose
    pr = po.pose.position; o = po.pose.orientation
    ph = math.atan2(2*(o.w*o.z+o.x*o.y), 1-2*(o.y*o.y+o.z*o.z))
    pts = []
    for i, r in enumerate(sc.ranges):
        if not (sc.range_min < r < sc.range_max):
            continue
        th = ph + LASER_YAW + sc.angle_min + i*sc.angle_increment
        x = pr.x + r*1000.0*math.cos(th); y = pr.y + r*1000.0*math.sin(th)
        if x < 0 or x > W or y < 0 or y > H:
            continue
        if math.hypot(x-pr.x, y-pr.y) < BODY:
            continue
        pts.append((x, y))
    used = [False]*len(pts); found = []
    for i in range(len(pts)):
        if used[i]:
            continue
        used[i] = True; grp = [i]; st = [i]
        while st:
            j = st.pop()
            for k in range(len(pts)):
                if used[k]:
                    continue
                if math.hypot(pts[j][0]-pts[k][0], pts[j][1]-pts[k][1]) <= LINK_MM:
                    used[k] = True; grp.append(k); st.append(k)
        if len(grp) < MIN_PTS:
            continue
        cx = sum(pts[g][0] for g in grp)/len(grp)
        cy = sum(pts[g][1] for g in grp)/len(grp)
        if math.hypot(cx-ROVER2[0], cy-ROVER2[1]) < R2_NEAR:
            continue                              # that is Rover 2
        rel = math.degrees(math.atan2(cy-pr.y, cx-pr.x) - ph)
        rel = (rel + 180) % 360 - 180
        xs = [q[0] for q in grp]; ys = [q[1] for q in grp]
        wid = max(math.hypot(a[0]-b[0], a[1]-b[1])
                  for a in zip(xs, ys) for b in zip(xs, ys)) if len(grp) > 1 else 0.0
        if not (ZONE_MIN_W <= wid <= ZONE_MAX_W):
            continue          # clutter, not a zone box
        found.append((rel, cx, cy, wid))
    found.sort(reverse=True)                      # leftmost first
    runs.append(found)

counts = [len(f) for f in runs]
print(f"  objects seen per batch (Rover 2 excluded): {counts}")
good = [f for f in runs if len(f) == 3]
if len(good) < 3:
    print(f"  only {len(good)} of {BATCHES} batches saw at least three wide enough - "
          f"not re-identifying on that")
    ev.set(); raise SystemExit(1)
names = ['M3', 'M1', 'M2']                        # leftmost -> rightmost
out = {}
print(f"\n  {'zone':5s} {'bearing':>9s}  {'measured':>16s}  {'spread':>7s}")
for idx, nm in enumerate(names):
    xs = [g[idx][1] for g in good]; ys = [g[idx][2] for g in good]
    bs = [g[idx][0] for g in good]
    mx, my = statistics.median(xs), statistics.median(ys)
    sp = statistics.median([math.dist((x, y), (mx, my)) for x, y in zip(xs, ys)])
    print(f"  {nm:5s} {statistics.median(bs):+8.1f}  ({mx:6.0f},{my:6.0f})  "
          f"{sp:6.0f} mm")
    if sp < 140:
        out[nm] = [round(mx), round(my)]
print(f"\n  identified: {sorted(out)}")
json.dump(out, open('/tmp/surveyed_zones.json', 'w'))
ev.set(); n.destroy_node(); rclpy.shutdown()
