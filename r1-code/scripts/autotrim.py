#!/usr/bin/env python3
"""Calibrate side_trim against MEASURED heading drift, out-and-back.

WHY THIS IS NEEDED. gicp_hold is proportional-only. Against a CONSTANT
disturbance a P controller always leaves a steady-state error: it settles
where correction balances disturbance, never at zero. The wheel/scrub bias is
constant, so a constant residual yaw is the expected outcome, not a bug - and
raising the gain shrinks it without ever removing it.

side_trim is the feed-forward that cancels the bias itself. It was being set
from ENCODER COUNTS, which measure wheel rotation; the yaw comes from ground
slip, and the two are not the same quantity. The DriveDistance action reports
heading_drift_deg, so this calibrates the trim against the thing that actually
matters, and learns the sign of the relationship rather than assuming it.

Each iteration drives OUT and straight BACK, so the rover stays where it
started and the mat is never consumed. Both legs are measured: a real bias
shows the same sign of yaw going out and coming back.
"""
import json, math, os, subprocess, sys, threading, time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseStamped
from fpms_rover1_msgs.action import DriveDistance

LEG = 300.0
TOL = 0.25            # degrees of drift we will accept over a leg
MAX_IT = 5
TRIM0 = float(sys.argv[1]) if len(sys.argv) > 1 else 0.978
STEP0 = 0.012         # first trim nudge; the sign is LEARNED from its effect
MARGIN, CLEAR_MM, BODY_MM = 60.0, 300.0, 170.0
TF = json.load(open(os.path.expanduser('~/.fpms_arena_tf.json')))
W, H = TF['arena_mm']
LY = math.radians(TF.get('laser_yaw_deg', 0.0))
q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
               history=HistoryPolicy.KEEP_LAST)


class A(Node):
    def __init__(self):
        super().__init__('autotrim')
        self.ac = ActionClient(self, DriveDistance, 'drive_distance')
        self.s = None; self.p = None
        self.create_subscription(LaserScan, '/scan_fixed', lambda m: setattr(self, 's', m), q)
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 lambda m: setattr(self, 'p', m), 10)

    def pose(self):
        a = self.p.pose.position; o = self.p.pose.orientation
        return (a.x, a.y, math.degrees(math.atan2(
            2*(o.w*o.z+o.x*o.y), 1-2*(o.y*o.y+o.z*o.z))) % 360.0)

    def clear(self, rear=False):
        sc = self.s; best = 1e9
        for i, r in enumerate(sc.ranges):
            if not (sc.range_min < r < sc.range_max):
                continue
            b = LY + sc.angle_min + i*sc.angle_increment
            b = (b + math.pi) % (2*math.pi) - math.pi
            d = abs(abs(b)-math.pi) if rear else abs(b)
            if d <= math.radians(18) and r*1000.0 > BODY_MM:
                best = min(best, r*1000.0)
        return None if best > 1e8 else best

    def unsafe(self, dist):
        x, y, _ = self.pose()
        if not (-MARGIN <= x <= W+MARGIN and -MARGIN <= y <= H+MARGIN):
            return 'off the mat at (%.0f, %.0f)' % (x, y)
        c = self.clear(rear=(dist < 0))
        if c is not None and c < abs(dist) + CLEAR_MM:
            return 'only %.0f mm clear %s' % (c, 'behind' if dist < 0 else 'ahead')
        return None

    def leg(self, dist):
        bad = self.unsafe(dist)
        if bad:
            return None, bad
        if not self.ac.wait_for_server(timeout_sec=15.0):
            return None, 'no action server'
        g = DriveDistance.Goal(); g.distance_mm = float(dist); g.speed_pwm = 0.0
        f = self.ac.send_goal_async(g)
        t0 = time.time()
        while not f.done() and time.time()-t0 < 30:
            time.sleep(0.05)
        if not f.done():
            return None, 'goal not accepted'
        gh = f.result()
        if not gh.accepted:
            return None, 'goal rejected'
        rf = gh.get_result_async()
        t0 = time.time()
        while not rf.done() and time.time()-t0 < 70:
            time.sleep(0.05)
        if not rf.done():
            return None, 'no result'
        r = rf.result().result
        time.sleep(0.7)
        return r.heading_drift_deg, None


def set_trim(v):
    subprocess.run(['ros2', 'param', 'set', '/drive_node', 'side_trim', str(v)],
                   capture_output=True, text=True, timeout=20)


rclpy.init(); n = A(); ev = threading.Event()
threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                 for _ in iter(lambda: not ev.is_set(), False)],
                 daemon=True).start()
t = time.time()+20
while time.time() < t and (n.p is None or n.s is None):
    time.sleep(0.1)

trim = TRIM0
hist = []
print('  calibrating side_trim against measured heading drift')
print('  %-5s %-8s %9s %9s %9s' % ('it', 'trim', 'out', 'back', 'bias'))
slope = None
for it in range(MAX_IT):
    set_trim(trim)
    time.sleep(0.4)
    d_out, err = n.leg(LEG)
    if err:
        print('  stopped: %s' % err); break
    d_back, err = n.leg(-LEG)
    if err:
        print('  stopped on the return: %s' % err); break
    # A real bias yaws the SAME way on both legs; anything that flips with
    # direction is not a bias and must not be trimmed out.
    bias = (d_out + d_back) / 2.0
    hist.append((trim, bias))
    print('  %-5d %-8.4f %+9.2f %+9.2f %+9.2f' % (it, trim, d_out, d_back, bias))
    if abs(bias) <= TOL:
        print('  CONVERGED: bias %.2f deg per %.0f mm, within %.2f' % (bias, LEG, TOL))
        break
    if len(hist) >= 2 and hist[-1][0] != hist[-2][0]:
        dt = hist[-1][0] - hist[-2][0]
        db = hist[-1][1] - hist[-2][1]
        if abs(db) > 1e-6:
            slope = db / dt          # LEARNED: deg of bias per unit of trim
    if slope and abs(slope) > 1e-6:
        step = -bias / slope
        step = max(-0.03, min(0.03, step))
    else:
        step = STEP0 if bias < 0 else -STEP0
    trim = max(0.90, min(1.10, trim + step))
print('  final side_trim %.4f' % trim)
if hist:
    print('  bias history: ' + ', '.join('%.4f:%+.2f' % h for h in hist))
ev.set()
