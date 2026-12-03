"""Which way does +angular.z actually turn this rover?

Settles it WITHOUT trusting slam, because a frozen slam pose is exactly what
produced the first wrong answer on 2026-10-11 (slam was rejecting 89% of
scans, so a stale transform read as perfect precision).

The ground truth here is the RAW LiDAR SCAN. For a static room, if the body
rotates CCW by d, a feature that sat at sensor angle t is now at t-d, so the
range profile shifts: B[i] = A[i+k] with d = k*angle_increment. ROS LaserScan
has index increasing with angle and CCW positive, so the sign of k IS the
sign of the physical rotation. No TF, no slam, no arena frame in that chain.

Reported beside it: raw gyro-z integral, slam's map yaw, the arena heading.
Anything that disagrees with the scan is the thing that is wrong.
"""
import math, sys, threading, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, PoseStamped
from sensor_msgs.msg import LaserScan, Imu
from tf2_ros import Buffer, TransformListener

W = float(sys.argv[1]) if len(sys.argv) > 1 else 0.9
SECS = float(sys.argv[2]) if len(sys.argv) > 2 else 1.2


def yaw_of(q):
    return math.atan2(2.0*(q.w*q.z + q.x*q.y), 1.0 - 2.0*(q.y*q.y + q.z*q.z))


def wrap(d):
    return (d + 180.0) % 360.0 - 180.0


class T(Node):
    def __init__(self):
        super().__init__('yaw_truth')
        self.scan = None
        self.arena = None
        self.gyro = 0.0
        self.gz_t = None
        self.gz_live = False
        self.acc = False
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(LaserScan, '/scan_fixed',
                                 lambda m: setattr(self, 'scan', m),
                                 qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 lambda m: setattr(self, 'arena', m), 10)
        self.create_subscription(Imu, '/imu/data_raw', self._imu,
                                 qos_profile_sensor_data)
        self.buf = Buffer()
        self.tl = TransformListener(self.buf, self)

    def _imu(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec*1e-9
        self.gz_live = True
        if self.gz_t is not None and self.acc:
            dt = t - self.gz_t
            if 0 < dt < 0.5:
                self.gyro += math.degrees(m.angular_velocity.z)*dt
        self.gz_t = t

    def hdg(self):
        return None if self.arena is None else math.degrees(
            yaw_of(self.arena.pose.orientation))

    def map_yaw(self):
        try:
            tr = self.buf.lookup_transform('map', 'base_link',
                                           rclpy.time.Time())
            return math.degrees(yaw_of(tr.transform.rotation))
        except Exception:
            return None

    def stop(self):
        z = Twist()
        for _ in range(12):
            self.pub.publish(z)
            time.sleep(0.02)


def rot_from_scans(a, b):
    """Index shift k with B[i] ~= A[i+k], returned in degrees CCW."""
    inc = math.degrees(a.angle_increment)
    n = min(len(a.ranges), len(b.ranges))
    A = [r if (0.17 < r < 12.0) else 0.0 for r in a.ranges[:n]]
    B = [r if (0.17 < r < 12.0) else 0.0 for r in b.ranges[:n]]
    best, bestk = None, 0
    span = int(90.0/abs(inc))                 # search +-90 deg of shift
    for k in range(-span, span+1):
        s = c = 0.0
        for i in range(0, n, 2):              # every other beam is plenty
            x, y = B[i], A[(i+k) % n]
            if x > 0.0 and y > 0.0:
                s += (x-y)*(x-y)
                c += 1
        if c < n/8:
            continue
        m = s/c
        if best is None or m < best:
            best, bestk = m, k
    return bestk*inc, best, bestk


rclpy.init()
n = T()
ev = threading.Event()
threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                 for _ in iter(lambda: not ev.is_set(), False)],
                 daemon=True).start()

t0 = time.time()
while time.time()-t0 < 10 and (n.scan is None or n.arena is None):
    time.sleep(0.05)
if n.scan is None:
    print('  no /scan_fixed'); raise SystemExit(1)
if n.arena is None:
    print('  no /rover/arena_pose'); raise SystemExit(1)

scanA = n.scan
h0, m0 = n.hdg(), n.map_yaw()
p0 = (n.arena.pose.position.x, n.arena.pose.position.y)
print('  BEFORE  arena heading %.1f deg   map yaw %s   at (%.0f, %.0f)'
      % (h0, '%.1f' % m0 if m0 is not None else 'n/a', p0[0], p0[1]))
print('  gyro /imu/data_raw: %s' % ('streaming' if n.gz_live else 'SILENT'))
print('  commanding angular.z %+.2f for %.1f s (linear.x 0)' % (W, SECS))

n.gyro = 0.0
n.acc = True
tw = Twist()
tw.angular.z = W
t0 = time.time()
while time.time()-t0 < SECS:
    n.pub.publish(tw)
    time.sleep(0.05)
n.acc = False
n.stop()
time.sleep(1.4)

scanB = n.scan
h1, m1_ = n.hdg(), n.map_yaw()
p1 = (n.arena.pose.position.x, n.arena.pose.position.y)
scan_deg, resid, k = rot_from_scans(scanA, scanB)

print('  AFTER   arena heading %.1f deg   map yaw %s   at (%.0f, %.0f)'
      % (h1, '%.1f' % m1_ if m1_ is not None else 'n/a', p1[0], p1[1]))
print('')
print('  ---- how far the body actually turned, four ways ----')
print('  RAW SCAN   %+7.2f deg   (shift %+d beams, residual %.4f) <-- ground truth'
      % (scan_deg, k, resid or 0.0))
print('  raw gyro-z %+7.2f deg   (integrated /imu/data_raw, no correction)'
      % n.gyro)
print('  slam map   %+7.2f deg' % (wrap(m1_-m0) if None not in (m0, m1_) else float('nan')))
print('  arena hdg  %+7.2f deg' % wrap(h1-h0))
print('  drift      %7.0f mm' % math.hypot(p1[0]-p0[0], p1[1]-p0[1]))
print('')
sgn = 'LEFT / CCW' if scan_deg > 0 else 'RIGHT / CW'
print('  VERDICT: angular.z %+.2f physically turns the body %s' % (W, sgn))
rep103 = (W > 0) == (scan_deg > 0)
print('  REP-103 (+w = CCW = left) is %s on this rover as configured'
      % ('SATISFIED' if rep103 else 'VIOLATED'))
if None not in (m0, m1_):
    agree = (wrap(m1_-m0) > 0) == (scan_deg > 0)
    print('  slam agrees with the raw scan on DIRECTION: %s' % ('yes' if agree else 'NO'))
print('  arena heading agrees with the raw scan on DIRECTION: %s'
      % ('yes' if (wrap(h1-h0) > 0) == (scan_deg > 0) else 'NO'))
n.stop()
ev.set()
time.sleep(0.2)
rclpy.shutdown()
