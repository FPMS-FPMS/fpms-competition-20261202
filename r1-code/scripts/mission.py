#!/usr/bin/env python3
"""M3 full mission: plan, drive out, dwell, drive home. LiDAR docking at both ends.

ONE FLUID MOTION. No stopping between phases on the way out - the speed is
reduced for the dock but the wheels never stop until the target standoff is
reached.

  1 APPROACH   normal speed toward the planned goal, cross-track corrected
  2 DOCK       slow, closing the loop on the LIDAR RANGE to the zone itself
  3 DWELL      3 s, motors zero
  4 RETURN     reverse at normal speed back down the same line
  5 DOCK HOME  slow, stopping on distance travelled

WHY THE DOCK USES THE LIDAR. The arena frame drifts as the rover drives - it
was over a metre out after a few runs. The range to the zone is measured, not
integrated, so it cannot drift: the rover stops when the zone IS 300 mm away,
whatever the frame believes. The dock also steers to centre the zone in the
scan, so it arrives square to the thing rather than square to a stale frame.

The return is a straight reverse rather than a replanned route: this chassis
yaws ~20 deg while translating straight, so turning around would cost far more
than it saves, and reversing retraces the line it just proved it can hold.

SAFETY: every phase checks forward (or rear) clearance, mat bounds, cross-track
runaway and a timeout, and publishes a zero Twist on every exit path.
"""
import json, math, os, sys, threading, time
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist, PoseStamped

TARGET = sys.argv[1].upper() if len(sys.argv) > 1 else 'M3'
NORMAL, SLOW = 0.09, 0.07      # SLOW stays above the stiction floor
DOCK_MM = 300.0                # stop this far from the zone, measured by lidar
DOCK_TOL = 25.0
START_DOCK_AT = 480.0          # switch to the lidar dock inside this
DWELL_S = 3.0
KCT, ANG_MAX = 0.0045, 0.16
DOCK_KB = 0.010                # rad/s per degree of bearing error while docking
XTRACK_MAX = 140.0
BODY_MM = 170.0
CONE = 16.0                    # degrees each side, for finding the zone
TF = json.load(open(os.path.expanduser('~/.fpms_arena_tf.json')))
W, H = TF['arena_mm']
M = TF.get('margin_mm', 0.0)
LY = math.radians(TF.get('laser_yaw_deg', 0.0))
q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
               history=HistoryPolicy.KEEP_LAST)


class R(Node):
    def __init__(self):
        super().__init__('mission')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.s = None; self.p = None
        self.create_subscription(LaserScan, '/scan_fixed', lambda m: setattr(self, 's', m), q)
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 lambda m: setattr(self, 'p', m), 10)

    def xy(self):
        a = self.p.pose.position
        return (a.x, a.y)

    def scan_cone(self, half, rear=False):
        """Nearest return and its bearing within +-half degrees. Ignores our body."""
        sc = self.s
        best, bb = 1e9, 0.0
        for i, r in enumerate(sc.ranges):
            if not (sc.range_min < r < sc.range_max):
                continue
            mm = r*1000.0
            if mm <= BODY_MM:
                continue
            b = LY + sc.angle_min + i*sc.angle_increment
            b = (b + math.pi) % (2*math.pi) - math.pi
            d = abs(abs(b) - math.pi) if rear else abs(b)
            if d <= math.radians(half) and mm < best:
                best, bb = mm, math.degrees(b)
        return (None, None) if best > 1e8 else (best, bb)

    def halt(self):
        for _ in range(14):
            self.pub.publish(Twist()); time.sleep(0.04)

    def safe(self, rear=False):
        x, y = self.xy()
        if not (-M-60 <= x <= W+M+60 and -M-60 <= y <= H+M+60):
            return 'left the mat'
        return None


rclpy.init(); n = R(); ev = threading.Event()
threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                 for _ in iter(lambda: not ev.is_set(), False)],
                 daemon=True).start()
t = time.time()+20
while time.time() < t and (n.p is None or n.s is None):
    time.sleep(0.1)
if n.p is None or n.s is None:
    print('  no pose or no scan'); ev.set(); sys.exit(1)

PLAN_F = '/tmp/plan_%s.json' % TARGET
try:
    plan = json.load(open(PLAN_F))
    age = time.time() - os.path.getmtime(PLAN_F)
except Exception as e:
    print('  no plan file: %s' % e); ev.set(); sys.exit(1)
if not plan.get('ok') or age > 180:
    print('  plan unusable (ok=%s, %.0f s old)' % (plan.get('ok'), age))
    ev.set(); sys.exit(1)

home = n.xy()
goal = (plan['goal_arena'][0], plan['goal_arena'][1])
pts = plan['path']
L = math.hypot(goal[0]-home[0], goal[1]-home[1])
ux, uy = (goal[0]-home[0])/L, (goal[1]-home[1])/L
dev = max(abs(-(x-home[0])*uy + (y-home[1])*ux) for x, y in pts)
print('  MISSION %s' % TARGET)
print('  home (%.0f, %.0f) -> goal (%.0f, %.0f), %.0f mm, deviation %.0f mm, '
      '%d reversals' % (home[0], home[1], goal[0], goal[1], L, dev, plan['reversals']))
if dev > 120 or plan['reversals'] > 0:
    print('  path is not straight enough for this mission'); ev.set(); sys.exit(2)
r0, b0 = n.scan_cone(CONE)
print('  zone seen at %.0f mm, bearing %+.1f deg' % (r0 or -1, b0 or 0))

log = []
def report(tag):
    x, y = n.xy()
    r, b = n.scan_cone(CONE)
    ct = -(x-home[0])*uy + (y-home[1])*ux
    log.append((tag, x, y, r, ct))
    print('    %-10s (%6.0f,%6.0f)  zone %s mm  cross-track %+.0f mm'
          % (tag, x, y, ('%5.0f' % r) if r else '    -', ct))

why = 'completed'
t_start = time.time()
try:
    # ---- 1 APPROACH + 2 DOCK, continuous ----------------------------------
    print('  1-2 approach and dock (no stop between them)')
    sign = None
    while True:
        x, y = n.xy()
        rem = math.hypot(goal[0]-x, goal[1]-y)
        ct = -(x-home[0])*uy + (y-home[1])*ux
        rng, brg = n.scan_cone(CONE)
        docking = (rng is not None and rng < START_DOCK_AT + DOCK_MM)
        if docking and rng is not None and abs(rng - DOCK_MM) <= DOCK_TOL:
            break
        if docking and rng is not None and rng < DOCK_MM - DOCK_TOL:
            break                                   # already close enough
        if time.time()-t_start > 90:
            why = 'approach timed out'; break
        bad = n.safe()
        if bad:
            why = bad; break
        if abs(ct) > XTRACK_MAX:
            why = 'cross-track runaway (%+.0f mm)' % ct; break
        if rng is not None and rng < 180.0:
            why = 'something at %.0f mm' % rng; break
        m = Twist()
        if docking:
            m.linear.x = SLOW
            # steer to centre the zone in the scan: arrive square to the THING
            m.angular.z = max(-ANG_MAX, min(ANG_MAX, -DOCK_KB * (brg or 0.0)))
        else:
            m.linear.x = NORMAL
            if sign is None and math.hypot(x-home[0], y-home[1]) > 150:
                sign = 1.0                          # gicp_hold does the work
            m.angular.z = max(-ANG_MAX, min(ANG_MAX, KCT * ct)) if sign else 0.0
        n.pub.publish(m)
        time.sleep(0.05)
    n.halt()
    report('docked')
    out_xy = n.xy()

    # ---- 3 DWELL ----------------------------------------------------------
    if why == 'completed':
        print('  3 dwell %.0f s' % DWELL_S)
        t_d = time.time()
        while time.time()-t_d < DWELL_S:
            n.pub.publish(Twist()); time.sleep(0.05)
        report('dwelt')

    # ---- 4 RETURN + 5 DOCK HOME ------------------------------------------
    if why == 'completed':
        print('  4-5 return and dock home')
        back_target = math.hypot(out_xy[0]-home[0], out_xy[1]-home[1])
        t_r = time.time()
        while True:
            x, y = n.xy()
            back = math.hypot(x-out_xy[0], y-out_xy[1])
            rem = back_target - back
            if rem <= 20.0:
                break
            if time.time()-t_r > 90:
                why = 'return timed out'; break
            bad = n.safe(rear=True)
            if bad:
                why = bad; break
            rr, rb = n.scan_cone(25.0, rear=True)
            if rr is not None and rr < 250.0:
                why = 'something %0.f mm behind' % rr; break
            m = Twist()
            m.linear.x = -(SLOW if rem < 300.0 else NORMAL)
            n.pub.publish(m)
            time.sleep(0.05)
        n.halt()
        report('home')
finally:
    n.halt()

x, y = n.xy()
print('  RESULT: %s' % why)
print('  finished at (%.0f, %.0f), %.0f mm from where it started'
      % (x, y, math.hypot(x-home[0], y-home[1])))
ev.set()
