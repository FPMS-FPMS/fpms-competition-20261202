#!/usr/bin/env python3
"""Can M1 be run right now? One answer, with the reason for every NO.

Checks the things that have each, at some point, silently stopped this rover:
the board not being open, /cmd_vel having no subscriber, the gyro being silent
(it is what MEASURES the turn now), a stale TF, the keepout filter not being
live, and the marker not actually being on the mat.

Exit code is the answer: 0 = go, 1 = do not.
"""
import json, math, os, subprocess, sys, threading, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Imu, LaserScan
from tf2_ros import Buffer, TransformListener

TARGET = (sys.argv[1].upper() if len(sys.argv) > 1 and
          not sys.argv[1].startswith('-') else 'M1')
TF = json.load(open(os.path.expanduser('~/.fpms_arena_tf.json')))
HOME = TF['home_arena']
ZONES = {k: v for k, v in
         json.load(open(os.path.expanduser('~/.fpms_zones.json'))).items()
         if not k.startswith('_')}
ROVER_R = 145.0
rows = []


def row(ok, name, detail):
    rows.append((ok, name, detail))


class P(Node):
    def __init__(self):
        super().__init__('preflight')
        self.ap = None
        self.scan = 0
        self.last_scan = None
        self.imu = 0
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 lambda m: setattr(self, 'ap', m), 10)
        self.create_subscription(LaserScan, '/scan_fixed', self._scan,
                                 qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu/data_raw', self._imu,
                                 qos_profile_sensor_data)
        self.buf = Buffer()
        self.tl = TransformListener(self.buf, self)

    def _scan(self, m):
        self.scan += 1
        self.last_scan = m

    def _imu(self, m):
        self.imu += 1


rclpy.init()
n = P()
ev = threading.Event()
threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                 for _ in iter(lambda: not ev.is_set(), False)],
                 daemon=True).start()

# --- nodes, by the graph and not by pgrep (which matches its own command) ----
# ACCUMULATE over a real discovery window. A single early call reported
# slam_toolbox MISSING while map->base_link was 0.05 s fresh - which only slam
# publishes - because DDS discovery had not finished. Collect the union for 6 s
# and only then judge, or the check invents outages.
WANT = (('drive_node', 'drive_node (talks to the board)'),
        ('slam_toolbox', 'slam_toolbox (the pose)'),
        ('scan_fixer', 'scan_fixer (fixed 500-point scan)'),
        ('odom_node', 'odom_node (arena pose + slam prior)'))
seen_nodes = set()
t0 = time.time()
while time.time() - t0 < 6.0:
    try:
        for a, b in n.get_node_names_and_namespaces():
            seen_nodes.add(a)
    except Exception:
        pass
    if all(w in seen_nodes for w, _ in WANT):
        break
    time.sleep(0.25)
for want, label in WANT:
    row(want in seen_nodes, label,
        'in the graph' if want in seen_nodes else 'MISSING')

# --- can anything actually drive the wheels? --------------------------------
try:
    subs = n.count_subscribers('/cmd_vel')
except Exception:
    subs = -1
row(subs >= 1, '/cmd_vel has a listener',
    '%d subscriber(s)' % subs if subs >= 0 else 'could not count')

log = ''
try:
    log = open('/tmp/drive_node.log').read()
except Exception:
    pass
row('CAN MOVE THE ROBOT' in log, 'board open',
    'drive_node logged CAN MOVE THE ROBOT' if 'CAN MOVE THE ROBOT' in log
    else 'drive_node never logged that it opened the board')

# --- sensor rates: measured, not assumed ------------------------------------
n.scan = n.imu = 0
time.sleep(2.0)
shz, ihz = n.scan/2.0, n.imu/2.0
row(shz > 7.0, '/scan_fixed rate', '%.1f Hz' % shz)
row(n.last_scan is not None and len(n.last_scan.ranges) == 500,
    '/scan_fixed is 500 points',
    '%d points' % (len(n.last_scan.ranges) if n.last_scan else 0))
# The gyro is what MEASURES the turn now, so a silent IMU means no turn.
row(ihz > 10.0, '/imu/data_raw rate (MEASURES the turn)', '%.1f Hz' % ihz)

# --- is the pose live, and where ---------------------------------------------
age = None
try:
    tr = n.buf.lookup_transform('map', 'base_link', rclpy.time.Time())
    st = tr.header.stamp.sec + tr.header.stamp.nanosec*1e-9
    age = n.get_clock().now().nanoseconds*1e-9 - st
except Exception as e:
    pass
row(age is not None and age < 1.0, 'map->base_link is fresh',
    ('%.2f s old' % age) if age is not None else 'no transform')
# A fresh map->base_link is proof slam is alive whatever discovery says, so
# promote the earlier verdict rather than report an outage that is not real.
if age is not None and age < 1.0:
    for i, (ok, name, detail) in enumerate(rows):
        if name.startswith('slam_toolbox') and not ok:
            rows[i] = (True, name,
                       'publishing map->base_link (%.2f s old); not in the '
                       'node listing, which is a DDS discovery artefact' % age)

if n.ap is None:
    row(False, 'arena pose', 'no /rover/arena_pose')
    px = py = hdg = None
else:
    q = n.ap.pose
    px, py = q.position.x, q.position.y
    hdg = math.degrees(math.atan2(2.0*(q.orientation.w*q.orientation.z),
                                  1.0-2.0*(q.orientation.z**2)))
    d = math.hypot(px-HOME[0], py-HOME[1])
    row(True, 'arena pose', '(%.0f, %.0f) hdg %.1f' % (px, py, hdg))
    row(d < 120.0, 'standing at HOME (re-anchor point)',
        '%.0f mm from %s' % (d, HOME))

# --- keepout filter ----------------------------------------------------------
try:
    ks = json.loads(subprocess.run(
        ['python3', os.path.expanduser('~/keepout_status.py')],
        capture_output=True, text=True, timeout=25).stdout.strip().splitlines()[-1])
    row(bool(ks.get('filter_live')), 'keepout filter live',
        'servers %s, mask %s s old' % (ks.get('servers'), ks.get('mask_age_s')))
    row(abs(float(ks.get('laser_yaw_deg', 0)) - 6.085) < 0.5,
        'laser_yaw preserved', '%s deg' % ks.get('laser_yaw_deg'))
except Exception as e:
    row(False, 'keepout filter live', 'keepout_status failed: %s' % e)

# --- is the marker actually there -------------------------------------------
if px is not None and n.last_scan is not None and TARGET in ZONES:
    zx, zy, half = ZONES[TARGET]
    sc = n.last_scan
    c, s = math.cos(math.radians(hdg)), math.sin(math.radians(hdg))
    # Same range-scaled tolerance m1.py uses: a heading error rotates the whole
    # scan about the rover, so at 1.68 m a 4 deg frame error is 117 mm of
    # apparent displacement. A fixed tolerance called a present box missing.
    d = math.hypot(zx-px, zy-py)
    tol = half + 80.0 + d*math.sin(math.radians(4.0))
    hits = 0
    for k, r in enumerate(sc.ranges):
        if not (math.isfinite(r) and r > 0):
            continue
        a = sc.angle_min + k*sc.angle_increment
        lx, ly = r*1000.0*math.cos(a), r*1000.0*math.sin(a)
        ax, ay = px + c*lx - s*ly, py + s*lx + c*ly
        if math.hypot(ax-zx, ay-zy) <= tol:
            hits += 1
    row(hits >= 3, '%s is on the mat' % TARGET,
        '%d returns within %.0f mm of (%d, %d) at %.0f mm range'
        % (hits, tol, zx, zy, d))

print('')
bad = [r for r in rows if not r[0]]
for ok, name, detail in rows:
    print('  %s  %-38s %s' % ('PASS' if ok else 'FAIL', name, detail))
print('')
if bad:
    print('  DO NOT RUN M1 YET - %d check(s) failed:' % len(bad))
    for _, name, detail in bad:
        print('      %s: %s' % (name, detail))
else:
    print('  READY: every check passed. python3 ~/m1 %s --go' % TARGET)
print('  (~/estop stops it. Killing processes does NOT - the board latches.)')
ev.set()
time.sleep(0.2)
rclpy.shutdown()
sys.exit(1 if bad else 0)
