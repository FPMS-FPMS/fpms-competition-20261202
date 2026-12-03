#!/usr/bin/env python3
"""Drive straight using the DriveDistance ACTION, not raw /cmd_vel.

THIS IS THE FIX FOR THE DRIFT.

drive_node's heading hold (gicp_hold) lives inside the DriveDistance action
handler. Publishing /cmd_vel goes straight to the motors and BYPASSES IT
ENTIRELY. Every drive attempted before this used /cmd_vel, so there was never
a heading hold in the path - which is why raising its gains changed nothing,
why probing for a correction sign kept failing, and why no value of side_trim
made it track straight. There was no loop to tune.

The action also brings guards I had been writing by hand and getting wrong:
it is closed loop on the encoders, it refuses to start if /scan_odom is
missing, it aborts if the heading source goes stale mid-leg, and it returns
heading_drift_deg so every run reports its own accuracy.

SAFETY HERE: the arena bounds and forward clearance are checked BEFORE the
goal is sent and continuously from the feedback, and the goal is cancelled if
either goes bad. A measurement script that drives is still a drive - the one
that walked the rover off the mat had none of this.
"""
import json, math, os, sys, threading, time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseStamped
from fpms_rover1_msgs.action import DriveDistance

DIST = float(sys.argv[1]) if len(sys.argv) > 1 else 300.0
SPEED = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0   # 0 = node default
MARGIN, CLEAR_MM, BODY_MM = 60.0, 300.0, 170.0
TF = json.load(open(os.path.expanduser('~/.fpms_arena_tf.json')))
W, H = TF['arena_mm']
LY = math.radians(TF.get('laser_yaw_deg', 0.0))
q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
               history=HistoryPolicy.KEEP_LAST)


class G(Node):
    def __init__(self):
        super().__init__('go_straight')
        self.ac = ActionClient(self, DriveDistance, 'drive_distance')
        self.s = None; self.p = None
        self.create_subscription(LaserScan, '/scan_fixed', lambda m: setattr(self, 's', m), q)
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 lambda m: setattr(self, 'p', m), 10)

    def pose(self):
        a = self.p.pose.position; o = self.p.pose.orientation
        return (a.x, a.y, math.degrees(math.atan2(
            2*(o.w*o.z+o.x*o.y), 1-2*(o.y*o.y+o.z*o.z))) % 360.0)

    def ahead(self, rear=False):
        """Nearest return in the direction of travel. Ignores our own body."""
        sc = self.s
        best = 1e9
        for i, r in enumerate(sc.ranges):
            if not (sc.range_min < r < sc.range_max):
                continue
            b = LY + sc.angle_min + i*sc.angle_increment
            b = (b + math.pi) % (2*math.pi) - math.pi
            d = abs(abs(b) - math.pi) if rear else abs(b)
            if d <= math.radians(18) and r*1000.0 > BODY_MM:
                best = min(best, r*1000.0)
        return None if best > 1e8 else best

    def unsafe(self, need, rear=False):
        """Reasons not to drive, or to stop. Checked before AND during.

        WATCHES THE END WE ARE DRIVING TOWARD. It used to check forward
        clearance even while reversing, which reports "clear" as the rover
        backs into something.
        """
        x, y, _ = self.pose()
        if not (-MARGIN <= x <= W+MARGIN and -MARGIN <= y <= H+MARGIN):
            return 'off the mat at (%.0f, %.0f)' % (x, y)
        a = self.ahead(rear=rear)
        if a is not None and a < need:
            return 'only %.0f mm clear %s' % (a, 'behind' if rear else 'ahead')
        return None


rclpy.init(); n = G(); ev = threading.Event()
threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                 for _ in iter(lambda: not ev.is_set(), False)],
                 daemon=True).start()
t = time.time()+20
while time.time() < t and (n.p is None or n.s is None):
    time.sleep(0.1)
if n.p is None or n.s is None:
    print('  no pose or no scan'); ev.set(); sys.exit(1)

x0, y0, h0 = n.pose()
REAR = DIST < 0
need = abs(DIST) + CLEAR_MM
bad = n.unsafe(need, rear=REAR)
print('  at (%.0f, %.0f) heading %.1f, %.0f mm clear that way, asking for %.0f mm'
      % (x0, y0, h0, n.ahead(rear=REAR) or -1, DIST))
if bad:
    print('  REFUSING: %s (need %.0f mm of room)' % (bad, need))
    ev.set(); sys.exit(2)
if not n.ac.wait_for_server(timeout_sec=12.0):
    print('  no drive_distance action server - is drive_node running?')
    ev.set(); sys.exit(1)

g = DriveDistance.Goal()
g.distance_mm = float(DIST)
g.speed_pwm = float(SPEED)
stop_reason = [None]

def on_fb(fb):
    b = n.unsafe(CLEAR_MM, rear=REAR)
    if b and stop_reason[0] is None:
        stop_reason[0] = b

fut = n.ac.send_goal_async(g, feedback_callback=on_fb)
t0 = time.time()
while not fut.done() and time.time()-t0 < 20:
    time.sleep(0.05)
if not fut.done():
    print('  goal not accepted in time'); ev.set(); sys.exit(1)
gh = fut.result()
if not gh.accepted:
    print('  goal REJECTED by drive_node'); ev.set(); sys.exit(1)
rf = gh.get_result_async()
t0 = time.time()
while not rf.done() and time.time()-t0 < 60:
    if stop_reason[0]:
        print('  CANCELLING: %s' % stop_reason[0])
        gh.cancel_goal_async()
        break
    time.sleep(0.05)
t0 = time.time()
while not rf.done() and time.time()-t0 < 20:
    time.sleep(0.05)
res = rf.result().result if rf.done() else None
time.sleep(0.8)
x, y, h = n.pose()
print('  travelled %.0f mm by pose, heading %.1f -> %.1f (%+.1f deg)'
      % (math.hypot(x-x0, y-y0), h0, h, (h-h0+180) % 360 - 180))
if res is not None:
    print('  action reports: travelled %.0f mm, heading_drift %+.2f deg, '
          'success=%s' % (res.travelled_mm, res.heading_drift_deg, res.success))
    if res.message:
        print('  message: %s' % res.message)
ev.set()
