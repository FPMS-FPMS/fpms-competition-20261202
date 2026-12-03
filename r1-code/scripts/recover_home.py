#!/usr/bin/env python3
"""Bring Rover 1 back inside the drivable area when it has drifted OUT of it.

WHY THIS EXISTS. The mission's margin guard refuses to move the rover whenever
it is outside the keepout, which is right when it is about to leave the mat and
wrong when it has already left: the rover then cannot drive at all, including
the one direction that would help. Measured 2026-10-15: the rover sat at
x = 94 when the drivable area starts at x = 185 (body half 145 + 40 air), so
every leg was refused with "keepout breached" and the return made it worse.

So this does ONE thing: turn toward HOME and drive at it, with the forward scan
guard live and a hard cap on how far it may go. It deliberately has no keepout
check - it is the tool for when that check is the problem - and it therefore
refuses to run unless the rover really is outside, and refuses to drive a
direction that does not reduce the distance to HOME.

    python3 recover_home.py            measure and print the plan
    python3 recover_home.py --go       do it
"""
import json
import math
import threading
import os
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan

Q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
               history=HistoryPolicy.KEEP_LAST)
ROVER_R = 145.0
AIR = 40.0
LASER_YAW = 6.0848
FRONT_MM = 150.0
STOP_AHEAD = 280.0
V = 0.18
# 0.9, not 0.55. m1.py documents 0.9 as "the slowest that reliably rotates
# (breakaway 35-58 pwm)" - below it the wheels do not break away and the rover
# just sits there. Measured with 0.55: fourteen bursts moved the heading 1.7
# deg in total, 0.2 deg each, while the rover needed 52.
W = 0.9
TOL_DEG = 7.0
ARRIVE = 60.0
MAX_DRIVE_MM = 700.0     # hard cap: this is a nudge, not a mission


def wrap(d):
    return (d + 180.0) % 360.0 - 180.0


class R(Node):
    def __init__(self):
        super().__init__('recover_home')
        self.ap = None
        self.sc = None
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 lambda m: setattr(self, 'ap', m), Q)
        self.create_subscription(LaserScan, '/scan_fixed',
                                 lambda m: setattr(self, 'sc', m), Q)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def start_spinning(self):
        """Spin in a thread. THIS FILE HAD THE STARVATION BUG and it drove the
        rover 300 mm when it asked for 63.

        spin_once services ONE callback, and /imu/data_raw at ~24 Hz against
        the pose's 20 starves the pose when the loop is also doing work. With
        the pose stale, `gone` never reached the target distance, so the drive
        loop ran out its TIME allowance instead - and for a short move that
        allowance is generous: 63 mm at 0.18 m/s is 0.35 s, plus the 4 s of
        slack, which at 0.18 m/s is 780 mm of possible travel. It reported
        "moved 27 mm" from the stale pose while actually moving ~300 mm, and
        left the rover on the mat's bottom edge.
        """
        self._stop_spin = threading.Event()

        def _run():
            while not self._stop_spin.is_set():
                try:
                    rclpy.spin_once(self, timeout_sec=0.05)
                except Exception:
                    break
        threading.Thread(target=_run, daemon=True).start()

    def spin(self, t=0.05):
        """Just wait - the spin thread services the callbacks now."""
        time.sleep(t)

    def pose(self):
        if self.ap is None:
            return None
        p = self.ap.pose.position
        o = self.ap.pose.orientation
        return (p.x, p.y, math.degrees(math.atan2(
            2.0*(o.w*o.z + o.x*o.y), 1.0 - 2.0*(o.y*o.y + o.z*o.z))))

    def ahead(self, sign):
        """Nearest thing in the driving corridor, mm, or None."""
        sc = self.sc
        if sc is None:
            return None
        lo = max(sc.range_min, 0.17)
        lz = math.radians(LASER_YAW)
        best = None
        for k, r in enumerate(sc.ranges):
            if not (math.isfinite(r) and lo < r < sc.range_max):
                continue
            a = sc.angle_min + k*sc.angle_increment + lz
            mm = r*1000.0
            f = sign*mm*math.cos(a)
            lat = sign*mm*math.sin(a)
            if f <= FRONT_MM or abs(lat) > ROVER_R + 25.0:
                continue
            best = f if best is None else min(best, f)
        return best

    def stop(self):
        z = Twist()
        for _ in range(16):
            self.pub.publish(z)
            time.sleep(0.02)


def main():
    go = '--go' in sys.argv
    try:
        tf = json.load(open(os.path.expanduser('~/.fpms_arena_tf.json')))
        hx, hy = float(tf['home_arena'][0]), float(tf['home_arena'][1])
    except Exception:
        hx, hy = 223.0, 316.0

    rclpy.init()
    n = R()
    n.start_spinning()
    t0 = time.time()
    while time.time()-t0 < 8.0 and (n.ap is None or n.sc is None):
        n.spin(0.1)
    q = n.pose()
    if q is None or n.sc is None:
        print('  no pose or no scan - not moving')
        rclpy.shutdown()
        return 1

    dist = math.hypot(hx-q[0], hy-q[1])
    inx = ROVER_R + AIR <= q[0] <= 1300.0 - ROVER_R - AIR
    iny = ROVER_R + AIR <= q[1] <= 1950.0 - ROVER_R - AIR
    print('  rover (%.0f, %.0f) hdg %.1f   %.0f mm from HOME (%.0f, %.0f)'
          % (q[0], q[1], q[2], dist, hx, hy))
    print('  inside the drivable area?  x %s   y %s'
          % ('yes' if inx else 'NO', 'yes' if iny else 'NO'))
    if inx and iny:
        print('  it is already inside - use ~/go-home, not this')
        rclpy.shutdown()
        return 1
    if dist > MAX_DRIVE_MM:
        print('  %.0f mm from HOME, more than the %.0f mm cap this tool will '
              'drive - move it by hand' % (dist, MAX_DRIVE_MM))
        rclpy.shutdown()
        return 1

    # ---- OFF THE EDGE BEFORE TURNING ANYTHING. TRANSLATE, DO NOT ROTATE.
    #
    # THIS TOOL USED TO TURN FIRST AND DRIVE SECOND, which is exactly backwards
    # when the body is hanging off the carpet. Measured twice in one session,
    # both times at the left edge and nowhere else:
    #
    #   at (190,390), 20 mm of margin: a +27.2 deg pivot was commanded, slam
    #   reported it landing at 113.9, and the rover then TRAVELLED at -114.7
    #   instead of the -66 that heading implies - 49 deg out - with the gyro
    #   scale measuring 1.742 against a normal 1.0-1.15.
    #   at (110,286), 35 mm of the body off the mat: the turn to HOME needed
    #   -112.7 deg (RIGHT), copysign sent a NEGATIVE angular.z, which is right,
    #   and the rover turned LEFT - 127.6 to 162.1. The operator watched it
    #   happen.
    #
    # Inside the mat, every pivot all day landed 0.3-2.5 deg off. The
    # difference is traction: with 35 mm of a 290 mm body off the carpet, one
    # side's wheels are on the floor and the others on carpet, and a pivot is a
    # scrub across two surfaces with different grip. It is the same mechanical
    # yaw already measured at 30 deg per 400 mm with all four encoders reading
    # equal - a wheel turning without gripping, which no encoder can see.
    #
    # So the body gets back onto the carpet by STRAIGHT travel, with
    # angular.z pinned to 0.0, and only then is it allowed to turn.
    vx = vy = 0.0
    if q[0] < ROVER_R + AIR:
        vx = 1.0
    elif q[0] > 1300.0 - ROVER_R - AIR:
        vx = -1.0
    if q[1] < ROVER_R + AIR:
        vy = 1.0
    elif q[1] > 1950.0 - ROVER_R - AIR:
        vy = -1.0
    if vx or vy:
        inward = math.degrees(math.atan2(vy, vx))
        fwd_off = abs(wrap(inward - q[2]))
        esign = 1.0 if fwd_off <= 90.0 else -1.0
        travel = wrap(q[2] + (0.0 if esign > 0 else 180.0))
        eff = math.cos(math.radians(wrap(inward - travel)))
        short = 0.0
        if vx > 0:
            short = max(short, (ROVER_R + AIR + 30.0) - q[0])
        elif vx < 0:
            short = max(short, q[0] - (1300.0 - ROVER_R - AIR - 30.0))
        if vy > 0:
            short = max(short, (ROVER_R + AIR + 30.0) - q[1])
        elif vy < 0:
            short = max(short, q[1] - (1950.0 - ROVER_R - AIR - 30.0))
        need_mm = min(MAX_DRIVE_MM, short / max(0.25, abs(eff)))
        print('  THE BODY IS OVER THE EDGE - straightening out first, with NO '
              'turn')
        print('    inward is %.1f deg, the nose is at %.1f, so going %s'
              % (inward, q[2], 'FORWARD' if esign > 0 else 'REVERSE'))
        print('    %.0f mm of overhang, %.0f%% of travel goes inward -> %.0f mm'
              % (short, 100.0 * abs(eff), need_mm))
        if abs(eff) < 0.25:
            print('    NEARLY SIDEWAYS to the edge: straight travel barely '
                  'helps here. Driving the cap and re-checking, but if this '
                  'does not clear it, lift the rover on - do NOT let it pivot '
                  'with a wheel off the carpet.')
        if go and need_mm > 10.0:
            t0 = time.time()
            sx0, sy0 = q[0], q[1]
            while True:
                q2 = n.pose() or q
                moved = math.hypot(q2[0]-sx0, q2[1]-sy0)
                in_now = ((ROVER_R + AIR <= q2[0] <= 1300.0 - ROVER_R - AIR)
                          and (ROVER_R + AIR <= q2[1] <= 1950.0-ROVER_R-AIR))
                if in_now or moved >= need_mm or time.time() - t0 > 16.0:
                    break
                a = n.ahead(esign)
                if a is not None and a < STOP_AHEAD:
                    print('    corridor closed to %.0f mm - stopping' % a)
                    break
                tw = Twist()
                tw.linear.x = V * esign
                tw.angular.z = 0.0      # NEVER a turn while over the edge
                n.pub.publish(tw)
                n.spin(0.05)
            n.stop()
            for _ in range(14):
                n.spin(0.05)
            q = n.pose() or q
            print('    now (%.0f, %.0f) hdg %.1f - inside? x %s  y %s'
                  % (q[0], q[1], q[2],
                     'yes' if ROVER_R + AIR <= q[0] <= 1300.0-ROVER_R-AIR
                     else 'NO',
                     'yes' if ROVER_R + AIR <= q[1] <= 1950.0-ROVER_R-AIR
                     else 'NO'))
            dist = math.hypot(hx-q[0], hy-q[1])

    brg = math.degrees(math.atan2(hy-q[1], hx-q[0]))
    rel = wrap(brg - q[2])
    sign = 1.0 if abs(rel) <= 90.0 else -1.0
    want = wrap(brg if sign > 0 else brg + 180.0)
    print('  HOME is %.1f deg away; turning to %.1f then going %s %.0f mm'
          % (rel, want, 'forward' if sign > 0 else 'reverse', dist))
    if not go:
        print('  (plan only - pass --go)')
        rclpy.shutdown()
        return 0

    # ---- turn, converging from below so it cannot overshoot
    for burst in range(22):
        q = n.pose()
        if q is None:
            break
        err = wrap(want - q[2])
        if abs(err) <= TOL_DEG:
            break
        tw = Twist()
        tw.angular.z = math.copysign(W, err)
        t1 = time.time()
        # a short burst, then stop and let slam settle before reading again
        # A REAL BURST. The proven rate on this chassis is about 25 deg per
        # 2.5 s at this duty, so a 0.45 s burst is a twitch: it has to run
        # long enough to actually move the body. Still sized from what is
        # left, and still stopping short of it, so it converges from below.
        while time.time()-t1 < min(1.8, max(0.5, abs(err)/28.0)):
            n.pub.publish(tw)
            n.spin(0.02)
        n.stop()
        for _ in range(12):
            n.spin(0.05)
        q2 = n.pose() or q
        print('    burst %d: %+.1f -> %+.1f to go'
              % (burst+1, err, wrap(want - q2[2])))
    q = n.pose() or q
    print('  heading %.1f (wanted %.1f)' % (q[2], want))

    # ---- drive, with the scan guard and a hard cap
    q0 = n.pose() or q
    gone = 0.0
    t1 = time.time()
    # TIME IS A BACKSTOP, NOT THE LIMIT. The slack has to be small enough
    # that running it out cannot travel much further than asked: 1.5 s at
    # 0.18 m/s is 270 mm of overrun at worst, against the 780 mm the old 4 s
    # allowed. The distance check below is what should stop it.
    while time.time()-t1 < dist/1000.0/V + 1.5:
        q = n.pose()
        if q is None:
            print('    lost the pose - stopping')
            break
        gone = math.hypot(q[0]-q0[0], q[1]-q0[1])
        d = math.hypot(hx-q[0], hy-q[1])
        if d <= ARRIVE or gone >= min(dist, MAX_DRIVE_MM):
            break
        a = n.ahead(sign)
        if a is not None and a < STOP_AHEAD:
            print('    stopping: %.0f mm ahead' % a)
            break
        tw = Twist()
        tw.linear.x = V*sign
        tw.angular.z = 0.0
        n.pub.publish(tw)
        n.spin(0.02)
    n.stop()
    q = n.pose() or q0
    d = math.hypot(hx-q[0], hy-q[1])
    inx = ROVER_R + AIR <= q[0] <= 1300.0 - ROVER_R - AIR
    iny = ROVER_R + AIR <= q[1] <= 1950.0 - ROVER_R - AIR
    print('  now (%.0f, %.0f) hdg %.1f  -  %.0f mm from HOME, moved %.0f mm'
          % (q[0], q[1], q[2], d, gone))
    print('  inside the drivable area now?  x %s   y %s'
          % ('yes' if inx else 'NO', 'yes' if iny else 'NO'))
    sys.stdout.flush()
    rclpy.shutdown()
    return 0 if (inx and iny) else 1


if __name__ == '__main__':
    rc = main()
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(rc)
