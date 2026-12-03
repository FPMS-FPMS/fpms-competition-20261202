#!/usr/bin/env python3
"""Calibrate side_trim SEPARATELY for forward and reverse.

The bias is not the same in both directions: at trim 0.990 a forward leg
yawed right and a reverse leg yawed LEFT, and harder. One trim can only
cancel the mean of the two, which leaves every leg crooked by half the
difference - that is what the single-value calibration produced.

So each direction gets its own number. The caller sets the right one before
each leg; drive_node still has a single side_trim, which is fine because only
one leg runs at a time.

Measures ONE direction per run (argv[1] = fwd|rev), returning to the start
between iterations so the mat is not consumed. The sign of the trim-to-yaw
relationship is LEARNED from consecutive measurements, never assumed - the
encoder-based guess pointed the wrong way.
"""
import json, math, os, subprocess, sys, threading, time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseStamped
from fpms_rover1_msgs.action import DriveDistance

DIRN = (sys.argv[1] if len(sys.argv) > 1 else 'fwd').lower()
TRIM = float(sys.argv[2]) if len(sys.argv) > 2 else 0.990
LEG = 400.0
TOL, MAX_IT, STEP0 = 0.30, 5, 0.012
MARGIN, CLEAR_MM, BODY_MM = 60.0, 280.0, 170.0
SGN = 1.0 if DIRN.startswith('f') else -1.0
TF = json.load(open(os.path.expanduser('~/.fpms_arena_tf.json')))
W, H = TF['arena_mm']
LY = math.radians(TF.get('laser_yaw_deg', 0.0))
q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
               history=HistoryPolicy.KEEP_LAST)


class A(Node):
    def __init__(self):
        super().__init__('autotrim_dir')
        self.ac = ActionClient(self, DriveDistance, 'drive_distance')
        self.s = None; self.p = None
        self.create_subscription(LaserScan, '/scan_fixed', lambda m: setattr(self, 's', m), q)
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 lambda m: setattr(self, 'p', m), 10)

    def pose(self):
        a = self.p.pose.position
        return (a.x, a.y)

    def clear(self, rear):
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

    def leg(self, dist):
        x, y = self.pose()
        if not (-MARGIN <= x <= W+MARGIN and -MARGIN <= y <= H+MARGIN):
            return None, 'off the mat'
        c = self.clear(dist < 0)
        if c is not None and c < abs(dist) + CLEAR_MM:
            return None, 'only %.0f mm clear %s' % (c, 'behind' if dist < 0 else 'ahead')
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
            return None, 'rejected'
        rf = gh.get_result_async()
        t0 = time.time()
        while not rf.done() and time.time()-t0 < 80:
            time.sleep(0.05)
        if not rf.done():
            return None, 'no result'
        time.sleep(0.7)
        return rf.result().result.heading_drift_deg, None


PARAM = 'side_trim' if SGN > 0 else 'side_trim_rev'


def set_trim(v):
    """Set the trim for THIS direction over the parameter service.

    `ros2 param set` spawns a CLI node per call and timed out mid-run,
    crashing the calibration while the rover was moving. This is the service
    the CLI would have called.
    """
    from rcl_interfaces.srv import SetParameters
    from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
    cli = n.create_client(SetParameters, '/drive_node/set_parameters')
    if not cli.wait_for_service(timeout_sec=8.0):
        raise SystemExit('  no /drive_node/set_parameters - is drive_node up?')
    req = SetParameters.Request()
    req.parameters = [Parameter(
        name=PARAM,
        value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE,
                             double_value=float(v)))]
    fut = cli.call_async(req)
    t0 = time.time()
    while not fut.done() and time.time() - t0 < 8.0:
        time.sleep(0.02)
    n.destroy_client(cli)
    if not fut.done():
        raise SystemExit('  setting %s timed out' % PARAM)


rclpy.init(); n = A(); ev = threading.Event()
threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                 for _ in iter(lambda: not ev.is_set(), False)],
                 daemon=True).start()
t = time.time()+20
while time.time() < t and (n.p is None or n.s is None):
    time.sleep(0.1)

trim, hist, slope = TRIM, [], None
print('  calibrating %s legs of %.0f mm, parameter %s'
      % (DIRN.upper(), LEG, PARAM))
print('  %-4s %-8s %9s' % ('it', 'trim', 'drift'))
for it in range(MAX_IT):
    set_trim(trim); time.sleep(0.4)
    d, err = n.leg(SGN*LEG)
    if err:
        print('  stopped: %s' % err); break
    hist.append((trim, d))
    print('  %-4d %-8.4f %+9.2f' % (it, trim, d))
    # return to the start so the next iteration measures from the same place
    set_trim(trim); time.sleep(0.2)
    _, err2 = n.leg(-SGN*LEG)
    if err2:
        print('  could not return: %s' % err2); break
    if abs(d) <= TOL:
        print('  CONVERGED: %+.2f deg per %.0f mm' % (d, LEG)); break
    if len(hist) >= 2 and hist[-1][0] != hist[-2][0]:
        dt = hist[-1][0]-hist[-2][0]; dd = hist[-1][1]-hist[-2][1]
        if abs(dd) > 1e-6:
            slope = dd/dt
    step = (-d/slope) if (slope and abs(slope) > 1e-6) else (STEP0 if d < 0 else -STEP0)
    trim = max(0.90, min(1.10, trim + max(-0.03, min(0.03, step))))
print('  FINAL %s %s = %.4f' % (DIRN.upper(), PARAM, trim))
print('  history: ' + ', '.join('%.4f:%+.2f' % h for h in hist))
ev.set()
