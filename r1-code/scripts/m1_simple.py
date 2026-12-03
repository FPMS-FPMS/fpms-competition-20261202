#!/usr/bin/env python3
"""M1, the simple way: TURN, GO FORWARD, GO BACK, TURN TO FACE FORWARD.

Four moves. No chained legs, no shuffling, no planner, no gap search, no
repulsion field. Operator's instruction, 2026-10-15, and they are right: the
rover only has to go out in a straight line and come back along it.

WHY THE COMPLICATED VERSIONS FAILED, so this does not grow back into one:

  - CHAINED LEGS re-aim between every leg, and a pivot on this chassis DRAGS
    the rover as well as rotating it. So each correction created a new error,
    and the return spent six legs shuffling 70 mm at a time and ended further
    out than it started.
  - REACTIVE AVOIDANCE cannot work here. At 0.22 m/s with W 0.20 the turn
    radius is 1.1 m, so by the time the scan sees an obstacle the room to go
    round it is already behind the rover. Two attempts (a repulsion field and
    a bounded gap search) both failed for exactly this reason, and the gap
    search once chose a clear bearing 59 deg away, which on this mat points at
    M2 - it drove at the wrong marker.
  - STEERING AT THE TRACKED BOX walks. The tracker's search window follows its
    own last output, so a mis-association crawls it onto something else: it
    reported M1 at +73.9 deg while the rover drove away from the marker.

So the only thing steered on here is the STRAIGHT LINE from where the rover
started to where it is going. Cross-track error off that line is nulled
directly, which is self-correcting and needs no model of the crab, no tracked
object and no map beyond the marker's surveyed coordinate.

    python3 m1_simple.py            print the plan, move nothing
    python3 m1_simple.py --go       drive it
    python3 m1_simple.py --go M2    a different marker

~/estop stops it. The board latches motor commands, so killing this does not.
"""
import fcntl
import json
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, LaserScan

Q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
               history=HistoryPolicy.KEEP_LAST)

# ---------------------------------------------------------------- the rover
ROVER_R = 145.0          # half the 290 mm body width, measured
AIR = 40.0               # margin on top of the body
LASER_YAW = 6.0848       # the scanner is mounted this far off the forward axis
FRONT_MM = 150.0         # returns at the shoulder are the rover, not obstacles

# This rover travels CRAB_DEG to the RIGHT of its nose. Measured both ways:
# forwards -12.5, reverse -11.2, which separates into 11.8 deg of geometry
# (same sign both ways) and 0.7 of trim (flips). It is used ONLY to point the
# nose before setting off; holding the line afterwards is closed-loop and does
# not care what the number is.
CRAB_DEG = 11.8

V_FWD = 0.22             # 0.13 was a crawl and a crawl cannot steer: the curve
#                          comes from the duty SPLIT, a fraction of base duty
W_PIVOT = 0.9            # the slowest that reliably rotates (breakaway 35-58)
W_MAX = 0.20             # below the split saturation point 2*0.9*V_FWD = 0.40
PIVOT_TOL = 2.5          # degrees
BURST_CLOSE = 0.72       # each burst aims at this much of what is left, so the
#                          turn converges FROM BELOW and cannot overshoot
BURST_MAX_DEG = 8.0
GYRO_SCALE = 1.25
# DO NOT PIVOT FOR A SMALL ANGLE. Measured: asked to turn -6.0 deg, this
# chassis turned -12.5 - it coasts about twice a small request, because the
# wheels have to break away at 35-58 pwm and then do not stop when the command
# does. Chasing that produces an overshoot, then a correction that overshoots
# back. Anything under this is left to the line-holding control in run_line,
# which nulls a few degrees of aim error over the first half metre without
# drama.
MIN_PIVOT_DEG = 9.0
# How far off the wanted heading the turn may finish and still be accepted.
# Generous on purpose, for the same reason.
PIVOT_OK_DEG = 10.0

STOP_AHEAD = 280.0       # stop if something is this close in the corridor
STANDOFF = 238.0         # how far from the marker's centre to stop

KP_XTRACK = 0.0016       # rad/s per mm off the line
KP_COURSE = 0.70         # rad/s per rad of course error
HOLD_MM = 60.0           # ignore cross-track smaller than this

POSE_MAX_GAP = 0.6       # no pose for this long -> stop
FROZEN_S, FROZEN_MM = 2.0, 12.0   # driving but not moving -> stop

W_ARENA, H_ARENA = 1300.0, 1950.0
HOME_HDG = 90.0


def wrap(d):
    return (d + 180.0) % 360.0 - 180.0


class Rover(Node):
    def __init__(self):
        super().__init__('m1_simple')
        self.ap = None
        self.ap_t = None
        self.sc = None
        self.gyro = 0.0
        self.gz_t = None
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 self._pose, Q)
        self.create_subscription(LaserScan, '/scan_fixed',
                                 lambda m: setattr(self, 'sc', m), Q)
        self.create_subscription(Imu, '/imu/data_raw', self._imu, Q)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def _pose(self, m):
        self.ap = m
        self.ap_t = time.time()

    def _imu(self, m):
        """Integrate gyro-z, which is what sizes a pivot burst.

        dt IS BOUNDED. The gyro is what ends each burst, so one long gap would
        inject rate*gap degrees of pure fiction - enough to end a burst early
        and leave the turn short. /imu/data_raw runs at ~50 Hz, so anything
        over 0.25 s is a dropout, and a dropout is better skipped than
        integrated across.
        """
        now = time.time()
        if self.gz_t is not None:
            dt = now - self.gz_t
            if 0.0 < dt < 0.25:
                self.gyro += math.degrees(m.angular_velocity.z)*dt
        self.gz_t = now

    def spin(self, t=0.02):
        rclpy.spin_once(self, timeout_sec=t)

    def pose(self):
        if self.ap is None:
            return None
        p = self.ap.pose.position
        o = self.ap.pose.orientation
        return (p.x, p.y, math.degrees(math.atan2(
            2.0*(o.w*o.z + o.x*o.y), 1.0 - 2.0*(o.y*o.y + o.z*o.z))))

    def pose_dead(self):
        if self.ap_t is None:
            return 'no pose has ever arrived'
        gap = time.time() - self.ap_t
        if gap > POSE_MAX_GAP:
            return 'no pose for %.1f s' % gap
        return None

    def ahead(self, sign):
        """Nearest obstacle in the driving corridor, mm, or None.

        The corridor is the body's own width plus a little. Returns inside
        FRONT_MM are the rover's own shoulder and are skipped, and so is
        anything that is the TARGET - that is where we are going.
        """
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

    def on_mat(self, x, y):
        return (ROVER_R + AIR <= x <= W_ARENA - ROVER_R - AIR and
                ROVER_R + AIR <= y <= H_ARENA - ROVER_R - AIR)

    def stop(self):
        z = Twist()
        for _ in range(16):
            self.pub.publish(z)
            time.sleep(0.02)

    # ------------------------------------------------------------ the moves
    def pivot(self, want_hdg):
        """Turn to an absolute arena heading, and NEVER past it.

        Burst with the gyro, stop, let slam settle, read the heading, repeat.
        The gyro is excellent over one short burst and its SCALE is tens of
        percent out, so it runs the burst and is never asked to land the turn -
        that is what made a pivot asked for 72.5 deg deliver 107.7. Two
        independent guards stop it going over: each burst aims at only
        BURST_CLOSE of what is left, and the burst is cut the instant the
        cumulative turn reaches the angle asked for.
        """
        q0 = self.pose()
        if q0 is None:
            return False, 'no pose'
        want_turn = wrap(want_hdg - q0[2])
        if abs(want_turn) < MIN_PIVOT_DEG:
            print('    only %+.1f deg wanted, under the %.0f deg this chassis '
                  'can place - leaving it to the drive'
                  % (want_turn, MIN_PIVOT_DEG))
            return True, 'no pivot needed'
        print('    turn %+.1f deg, from %.1f to %.1f'
              % (want_turn, q0[2], want_hdg))
        turned = 0.0
        for burst in range(16):
            err = want_turn - turned
            if abs(err) <= PIVOT_TOL:
                break
            g0 = self.gyro
            aim = min(abs(err)*BURST_CLOSE, BURST_MAX_DEG)
            tw = Twist()
            tw.angular.z = math.copysign(W_PIVOT, err)
            t0 = time.time()
            # Cap the burst by what is left as well as by time: a long burst
            # for a small remaining angle is just a way to overshoot.
            cap = min(2.2, max(0.35, abs(err)/22.0))
            while time.time() - t0 < cap:
                dg = (self.gyro - g0)*GYRO_SCALE
                # NEVER PAST THE TARGET: stop the moment the REMAINING error
                # would cross zero. Written as the remaining error rather than
                # as a total, because the total form deadlocked - after an
                # overshoot `abs(turned) + abs(dg) >= abs(want_turn)` was
                # already true, so every burst that would have corrected BACK
                # aborted before it moved, and the turn sat 6 deg off for
                # fifteen bursts. This form is symmetric: it stops a turn that
                # is about to arrive, in whichever direction it is going.
                rem = err - math.copysign(abs(dg), err)
                if rem*err <= 0.0:
                    break
                if abs(dg) >= aim:
                    break
                a = self.ahead(1.0)
                if a is not None and a < STOP_AHEAD*0.7:
                    self.stop()
                    return False, 'something %.0f mm ahead while turning' % a
                self.pub.publish(tw)
                self.spin()
            self.stop()
            for _ in range(14):        # let slam settle: never read it moving
                self.spin(0.05)
            q = self.pose() or q0
            turned = wrap(q[2] - q0[2])
            print('      burst %d: at %.1f, %+.1f to go'
                  % (burst + 1, q[2], wrap(want_hdg - q[2])))
        q = self.pose() or q0
        off = wrap(want_hdg - q[2])
        print('    heading %.1f, %.1f off' % (q[2], abs(off)))
        return abs(off) <= PIVOT_OK_DEG, ('%.1f deg off' % abs(off))

    def run_line(self, sx, sy, gx, gy, sign, label):
        """Drive the straight line (sx,sy)->(gx,gy), holding it.

        sign +1 drives forward along it, -1 reverses along it. Nothing is
        steered at except the LINE: the cross-track error is nulled directly,
        which self-corrects whatever the crab does and needs no tracked object.
        """
        L = math.hypot(gx-sx, gy-sy)
        if L < 1.0:
            return True, 'nothing to drive'
        ux, uy = (gx-sx)/L, (gy-sy)/L
        nx, ny = -uy, ux                 # left normal of the line
        want_course = math.degrees(math.atan2(uy, ux))
        print('    %s %.0f mm along bearing %.1f' % (label, L, want_course))
        hist = []
        frz_q, frz_t = None, time.time()
        t0 = time.time()
        while time.time() - t0 < L/1000.0/V_FWD + 8.0:
            dead = self.pose_dead()
            q = self.pose()
            if q is None:
                self.stop()
                return False, 'lost the pose'
            if dead is None and time.time() - frz_t > FROZEN_S:
                if frz_q is not None and math.hypot(
                        q[0]-frz_q[0], q[1]-frz_q[1]) < FROZEN_MM:
                    dead = 'pose frozen at (%.0f,%.0f) while driving' % (
                        q[0], q[1])
                frz_q, frz_t = (q[0], q[1]), time.time()
            elif frz_q is None:
                frz_q, frz_t = (q[0], q[1]), time.time()
            if dead is not None:
                self.stop()
                return False, 'POSITION FEED DEAD: %s' % dead
            along = (q[0]-sx)*ux + (q[1]-sy)*uy
            xtrack = (q[0]-sx)*nx + (q[1]-sy)*ny
            left = L - along if sign > 0 else along
            if left <= 0.0:
                self.stop()
                return True, 'arrived'
            if not self.on_mat(q[0], q[1]):
                self.stop()
                return False, ('off the mat at (%.0f,%.0f)' % (q[0], q[1]))
            a = self.ahead(sign)
            if a is not None and a < STOP_AHEAD:
                self.stop()
                return False, 'blocked %.0f mm ahead' % a
            # course from the position history, which already contains the crab
            hist.append((q[0], q[1]))
            if len(hist) > 12:
                hist.pop(0)
            course = None
            if len(hist) >= 6:
                dx = hist[-1][0]-hist[0][0]
                dy = hist[-1][1]-hist[0][1]
                if math.hypot(dx, dy) > 25.0:
                    course = math.degrees(math.atan2(dy, dx))
                    if sign < 0:
                        course = wrap(course + 180.0)
            w = 0.0
            if course is not None:
                w += KP_COURSE*math.radians(wrap(want_course - course))
            if abs(xtrack) > HOLD_MM:
                w += -KP_XTRACK*xtrack      # left of the line -> steer right
            tw = Twist()
            tw.linear.x = V_FWD*sign
            tw.angular.z = max(-W_MAX, min(W_MAX, w*sign))
            self.pub.publish(tw)
            if int((time.time()-t0)*10) % 15 == 0:
                print('      (%5.0f,%5.0f) %4.0f mm left  off line %+5.0f  '
                      'w %+.2f' % (q[0], q[1], left, xtrack, tw.angular.z))
            self.spin()
        self.stop()
        return False, 'ran out of time'


def main():
    go = '--go' in sys.argv
    zone = 'M1'
    for a in sys.argv[1:]:
        if a in ('M1', 'M2', 'M3'):
            zone = a

    lock = open('/tmp/fpms_commander.lock', 'w')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        print('  another commander holds the wheels - not driving')
        return 1

    zones = json.load(open(os.path.expanduser('~/.fpms_zones.json')))
    if zone not in zones:
        print('  no such zone %s' % zone)
        return 2
    zx, zy = float(zones[zone][0]), float(zones[zone][1])

    rclpy.init()
    n = Rover()
    t0 = time.time()
    while time.time()-t0 < 8.0 and (n.ap is None or n.sc is None):
        n.spin(0.1)
    q = n.pose()
    if q is None or n.sc is None:
        print('  no pose or no scan - is slam up?')
        return 1

    print('==============================================================')
    print('  M1 SIMPLE  ->  %s      turn, forward, back, turn' % zone)
    print('==============================================================')
    print('  rover at (%.0f, %.0f) hdg %.1f' % q)
    d = math.hypot(zx-q[0], zy-q[1])
    gx = q[0] + (zx-q[0])/d*(d-STANDOFF)
    gy = q[1] + (zy-q[1])/d*(d-STANDOFF)
    brg = math.degrees(math.atan2(zy-q[1], zx-q[0]))
    nose = wrap(brg + CRAB_DEG)
    print('  %s at (%.0f, %.0f), %.0f mm away on bearing %.1f'
          % (zone, zx, zy, d, brg))
    print('  stop %.0f mm short, at (%.0f, %.0f), %.0f mm of driving'
          % (STANDOFF, gx, gy, d-STANDOFF))
    print('  point the nose at %.1f (%.1f + %.1f of crab)'
          % (nose, brg, CRAB_DEG))
    if not n.on_mat(gx, gy):
        print('  that goal is off the mat - refusing')
        return 1
    if not go:
        print('  (plan only - pass --go)')
        return 0

    sx, sy = q[0], q[1]
    print('\n--- 1/4  turn to face %s ---' % zone)
    ok, why = n.pivot(nose)
    if not ok:
        print('  turn failed: %s - not driving' % why)
        n.stop()
        return 1

    print('\n--- 2/4  forward to %s ---' % zone)
    ok, why = n.run_line(sx, sy, gx, gy, 1.0, 'forward')
    q = n.pose() or q
    reached = math.hypot(zx-q[0], zy-q[1])
    print('  %s: at (%.0f, %.0f), %.0f mm from %s centre'
          % (why, q[0], q[1], reached, zone))

    print('\n--- 3/4  back to where it started ---')
    ok2, why2 = n.run_line(sx, sy, q[0], q[1], -1.0, 'reverse')
    q = n.pose() or q
    print('  %s: at (%.0f, %.0f), %.0f mm from the start'
          % (why2, q[0], q[1], math.hypot(sx-q[0], sy-q[1])))

    print('\n--- 4/4  turn to face forward (%.0f deg) ---' % HOME_HDG)
    n.pivot(HOME_HDG)
    q = n.pose() or q
    print('\n==============================================================')
    print('  DONE. (%.0f, %.0f) hdg %.1f  -  %.0f mm from the start, '
          '%.1f off %.0f'
          % (q[0], q[1], q[2], math.hypot(sx-q[0], sy-q[1]),
             abs(wrap(HOME_HDG-q[2])), HOME_HDG))
    print('  closest approach to %s: %.0f mm (wanted %.0f)'
          % (zone, reached, STANDOFF))
    print('==============================================================')
    n.stop()
    sys.stdout.flush()
    return 0 if reached <= STANDOFF + 120.0 else 1


if __name__ == '__main__':
    try:
        rc = main()
    finally:
        sys.stdout.flush()
        sys.stderr.flush()
    os._exit(rc)
