#!/usr/bin/env python3
"""Drive a Nav2-planned route with the two motions this chassis can do well.

    python3 route_follow.py M1              plan, simplify, print. No movement.
    python3 route_follow.py M1 --go         drive it
    python3 route_follow.py M1 --go --tol 40    finer segmentation

THE SHAPE OF THIS, AND WHY

PLANNING is Nav2's, through ~/plan_xy.py, which asks SmacPlanner2D for the
shortest route around whatever the costmap currently holds. The planner is 2D
on purpose: measured 2026-10-15, this rover arcs RIGHT at 1334 mm radius and
LEFT at 2744 mm, and the left motion is not even a clean arc. Hybrid-A* and
State Lattice both need ONE symmetric minimum radius, so they would have to be
told 2.74 m - a 5.5 m turning circle inside a 1.3 x 1.95 m arena. No curve-based
planner can describe this chassis, and that is mechanical, not tuning.

FOLLOWING is done here, not by a Nav2 controller, because the thing Nav2 would
put in front of a controller - the Rotation Shim - exists for robots that can
rotate in place, and this one only barely can. Its own docs say so. Handing
long legs to Nav2 has failed the same way every time: the shim spins, produces
no translation, and SimpleProgressChecker aborts after 12 s having moved 0 mm.

So the route is reduced to STRAIGHT SEGMENTS and each corner is turned with a
PIVOT. Both were measured the same day and both are good:

  PIVOT IN PLACE  3 bursts, lands 1.1-2.1 deg off. The gyro sizes each burst
                  and settled slam lands it, and the gyro's SCALE is measured
                  against slam as it goes - it came out 0.849 against the 1.25
                  the code used to assume, which is a 47% error and exactly
                  why pivots used to overshoot by half the angle asked.
  DRIVE STRAIGHT  holding the line by nulling cross-track error, which
                  self-corrects whatever the crab does. A there-and-back run
                  came home to 10 mm of its start.

REAL-TIME, AGAINST THE LIVE SCAN AND ITS OWN POSE: inside a segment the rover
holds the planned line using its pose (cross-track + course), and the raw scan
watches the corridor. If something blocks it, the segment stops and the ROUTE
IS RE-PLANNED from where the rover actually stands - so a new obstacle changes
the route rather than just stopping the run.

NOTE ON DUPLICATION: the pivot here is the same algorithm as face_target.py's
pivot_imu, and the straight hold is m1_simple.py's. If one is corrected, correct
them together - two places silently fixing the same sign has cost this project
a day before now.
"""
import fcntl
import json
import math
import os
import subprocess
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, LaserScan

Q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
               history=HistoryPolicy.KEEP_LAST)

# ------------------------------------------------------------------ measured
ROVER_R = 145.0          # half of the 290 mm body
# 25 mm, TO MATCH THE PLANNER. This is the air the follower insists on when
# it tests whether a straight segment clears, and it has to be the SAME number
# the planner used when it decided the route existed - the planner's
# inflation_radius is 0.17, i.e. the 145 mm body plus 25 mm.
#
# At 40 they disagreed by 15 mm and that was enough to deadlock: measured, the
# planner returned a route whose closest obstacle was 173 mm away, which
# satisfies its own 170 mm inflation, and the follower rejected the same route
# four times over for wanting 185. It then fell back, drove, and stopped on the
# guard - four plans, no progress, over a 1 mm shortfall.
#
# One number, in one place conceptually: body + 25. The live scan guard
# (STOP_AHEAD) is what protects the rover from anything this margin does not.
AIR = 25.0
LASER_YAW = 6.0848       # the scanner's mount yaw off the forward axis
SELF_LO, SELF_HI = 90.0, 150.0   # the rover's own returns, excluded by ANGLE
RAW_FLOOR_MM = 35.0
CORRIDOR = ROVER_R + 25.0

V_FWD = 0.22             # below this the duty split cannot steer
W_PIVOT = 0.9            # the slowest duty that reliably rotates
W_MAX = 0.20
GYRO_SCALE = 1.25        # a starting guess only; it is measured per turn
PIVOT_TOL = 2.5
PIVOT_OK = 10.0
MIN_PIVOT = 9.0          # smaller than this, the coast exceeds the request
BURST_CLOSE = 0.72
BURST_MAX_DEG = 8.0

STOP_AHEAD = 300.0       # stop the segment when the corridor is this tight
# 0.0016 rad/s per mm gives 0.06 rad/s at 38 mm off, which is a third of
# W_MAX - firm enough to pull the line back over a few hundred mm without
# fighting the course term. Raised slightly now the deadband is narrower, so
# small errors are removed while they are still small.
KP_XTRACK = 0.0022       # rad/s per mm off the planned line
KP_COURSE = 0.70
# 25, not 60. A 60 mm deadband meant the rover NEVER corrected the drift it
# actually had: measured on the first full route, it ran at -38 mm off the line
# through leg 1 and +34 mm through leg 2, both inside the deadband, so the
# cross-track term contributed nothing at all and the only steering came from
# the course term (w +0.03 and +0.09). It arrived anyway, but it arrived having
# ignored the error rather than having removed it.
#
# The deadband exists so pose noise does not make the rover weave. The pose is
# now steady to 0.0 mm standing still, since loop closure stopped
# re-optimising the graph, so 25 mm is comfortably above the noise and well
# inside the clearance the planner leaves (+59 mm to the mat object).
HOLD_MM = 25.0           # ignore cross-track smaller than this
# THE TOLERANCE IS CHOSEN, NOT FIXED. A coarser simplification means fewer
# pivots - fewer "steps" - but a straight segment that replaces a curved stretch
# of plan deviates from it by up to the tolerance, and the planner only leaves
# about 60 mm of clearance past an obstacle. So a 140 mm tolerance does not
# produce a tidier route, it drives into things.
#
# Instead every tolerance in this list is tried from coarsest to finest, and the
# FIRST one whose straight segments all clear the live scan by the body plus air
# is used. That gives the fewest steps that are actually drivable, and it
# re-decides every time the route is re-planned, so a clear mat gets one
# segment and a cluttered one gets as many as it needs.
SEG_TOL_CHOICES = (260.0, 200.0, 150.0, 110.0, 70.0, 45.0)
SEG_TOL_MM = 70.0        # the last-resort tolerance if nothing even fits
# WHEN NOTHING CLEARS, THE FEWEST PIVOTS WINS - the old fallback jumped to
# SEG_TOL_MM and took 3 segments for the SAME clearance 1 segment would have
# given. Measured on the M3 run that prompted this: 260/200/150/110 mm all gave
# 1 segment at 157 mm clearance, 70/45 gave 3 at 157, and the fallback chose
# 70. The three pivots leaked 0.7, 2.5 and 2.2 deg of heading and it arrived
# 156 mm from the goal, where the same route as one segment had managed 57 mm.
#
# A pivot is the expensive move on this chassis: it cannot turn in place below
# MAX_PWM 100, it coasts past small requests, and every one of them hands its
# error to the segment that follows. Clearance it cannot use is worth less than
# a pivot it does not make, so below the preferred need the choice is the
# fewest segments among the routes the body actually FITS through.
FIT_AIR = 10.0           # air beyond the body that still counts as fitting
SEG_MIN_MM = 90.0        # drop segments shorter than this
SEG_KEEP_MM = 25.0       # ...but a WHOLE leg this long is still driven
ARRIVE_MM = 80.0
MAX_REPLANS = 4
POSE_MAX_GAP = 0.6
FROZEN_S, FROZEN_MM = 2.0, 12.0
W_ARENA, H_ARENA = 1300.0, 1950.0


def wrap(d):
    return (d + 180.0) % 360.0 - 180.0


def seg_point_dist(px, py, ax, ay, bx, by):
    """Point to SEGMENT distance - not to the infinite line, which would
    reject obstacles the rover never actually passes near."""
    vx, vy = bx-ax, by-ay
    L2 = vx*vx + vy*vy
    if L2 <= 1e-9:
        return math.hypot(px-ax, py-ay)
    t = max(0.0, min(1.0, ((px-ax)*vx + (py-ay)*vy)/L2))
    return math.hypot(px-(ax+t*vx), py-(ay+t*vy))


def segs_clear(segs, obs, need):
    """Do these straight segments all keep `need` mm from every obstacle?

    -> (ok, worst_mm). The first few hundred mm of the first segment is
    skipped, because the rover is standing there and its own near returns
    would veto every route.
    """
    worst = None
    for i in range(len(segs)-1):
        ax, ay = segs[i]
        bx, by = segs[i+1]
        for (ox, oy) in obs:
            if i == 0 and math.hypot(ox-ax, oy-ay) < 260.0:
                continue
            d = seg_point_dist(ox, oy, ax, ay, bx, by)
            if worst is None or d < worst:
                worst = d
    if worst is None:
        return True, None
    return worst >= need, worst


def simplify(pts, tol, min_mm):
    """RDP, then drop needle-short runs that would be a pivot and nothing."""
    segs = rdp(pts, tol)
    keep = [segs[0]]
    for p in segs[1:]:
        if math.hypot(p[0]-keep[-1][0], p[1]-keep[-1][1]) >= min_mm:
            keep.append(p)
    if keep[-1] != segs[-1]:
        # A SHORT LEG IS STILL A LEG. When the whole path is shorter than
        # min_mm nothing gets appended above, so `keep` holds only the START -
        # and overwriting keep[-1] then REPLACED the start with the goal,
        # leaving one point, ZERO segments, and a drive that printed "ARRIVED"
        # without turning a wheel.
        #
        # That is not theoretical. It is why the rover could not close the last
        # 75 mm onto HOME: "planner: 3 poses, 71 mm" -> "0 segment(s)" ->
        # "ARRIVED. 75 mm from the goal", twice, from two different tools. The
        # 71 mm path was under SEG_MIN_MM, so the whole leg evaporated and both
        # go-home and route reported success having done nothing.
        if len(keep) == 1:
            if math.hypot(segs[-1][0]-keep[0][0],
                          segs[-1][1]-keep[0][1]) >= SEG_KEEP_MM:
                keep.append(segs[-1])
        else:
            keep[-1] = segs[-1]
    return keep


def rdp(pts, tol):
    """Ramer-Douglas-Peucker. Turns a 25 mm-spaced planner polyline into the
    few straight runs the rover will actually drive."""
    if len(pts) < 3:
        return list(pts)
    ax, ay = pts[0]
    bx, by = pts[-1]
    dx, dy = bx-ax, by-ay
    L = math.hypot(dx, dy)
    worst, idx = -1.0, 0
    for i in range(1, len(pts)-1):
        px, py = pts[i]
        if L < 1e-6:
            d = math.hypot(px-ax, py-ay)
        else:
            d = abs(dx*(py-ay) - dy*(px-ax))/L
        if d > worst:
            worst, idx = d, i
    if worst <= tol:
        return [pts[0], pts[-1]]
    return rdp(pts[:idx+1], tol)[:-1] + rdp(pts[idx:], tol)


class Rover(Node):
    def __init__(self):
        super().__init__('route_follow')
        self.ap = None
        self.ap_t = None
        self.sc = None
        self.gyro = 0.0
        self.gz_t = None
        self._scan_seen = None      # the scan object ahead() last worked on
        self._ahead = {}            # cached result, per travel sign
        # counters, so a "feed dead" report can be checked against what this
        # process actually received rather than believed
        self.n_pose = 0
        self.n_scan = 0
        self.n_imu = 0
        self.n_spin = 0
        self.t_loop = 0.0
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 self._pose, Q)
        self.create_subscription(LaserScan, '/scan_fixed', self._scan, Q)
        self.create_subscription(Imu, '/imu/data_raw', self._imu, Q)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def _pose(self, m):
        self.ap = m
        self.ap_t = time.time()
        self.n_pose += 1

    def _scan(self, m):
        self.sc = m
        self.n_scan += 1

    def _imu(self, m):
        self.n_imu += 1
        now = time.time()
        if self.gz_t is not None:
            dt = now - self.gz_t
            if 0.0 < dt < 0.25:       # bound it; a gap would be fiction
                self.gyro += math.degrees(m.angular_velocity.z)*dt
        self.gz_t = now

    def start_spinning(self):
        """Spin the executor in its own thread. THIS IS WHY IT NOW WORKS.

        MEASURED: with the loop calling spin_once itself, this process took
        ONE POSE MESSAGE in 2.3 seconds - 1 pose, 5 scans and 67 imu across 71
        spins - and then declared "POSITION FEED DEAD" while an independent
        monitor measured the publisher at a steady 20 Hz with a worst gap of
        0.087 s. The feed was never the problem, in any of the three times
        that guard fired.
why:
        spin_once services exactly ONE callback. /imu/data_raw arrives at
        50 Hz against the pose's 20 and the scan's 10, so there is always imu
        work waiting and the executor almost never reaches the pose. The
        ten extra spin_once(timeout_sec=0.0) calls added to "drain" it did
        nothing measurable: only the blocking call did work, about 31 times a
        second against 80 messages arriving.

        A thread that does nothing but spin keeps every subscription drained,
        and the drive loop then just reads the latest value - which is all it
        ever wanted. This is the pattern m1.py already uses.
        """
        self._stop_spin = threading.Event()

        def _run():
            while not self._stop_spin.is_set():
                try:
                    rclpy.spin_once(self, timeout_sec=0.05)
                except Exception:
                    break
        self._spin_thread = threading.Thread(target=_run, daemon=True)
        self._spin_thread.start()

    def stop_spinning(self):
        ev = getattr(self, '_stop_spin', None)
        if ev is not None:
            ev.set()

    def spin(self, t=0.02):
        """Just wait. The spin thread is what services the callbacks."""
        self.n_spin += 1
        time.sleep(t)

    def _old_spin(self, t=0.02):
        """Superseded: draining from the loop could not keep up. Kept so the
        measurement above is not re-learned.

        spin_once handles a SINGLE callback. The IMU arrives at 50 Hz, the
        pose at 20 and the scan at 10, so one callback per loop iteration
        cannot keep up - and because the loop also re-walked 500 scan beams in
        Python every pass, it fell far enough behind that the pose callback
        went 2.1 s without running. The guard then reported "POSITION FEED
        DEAD" while the publisher was in fact healthy at 20.1 Hz with a worst
        gap of 0.062 s. The feed was fine; the reader was starving.
        """
        self.n_spin += 1
        for _ in range(10):
            rclpy.spin_once(self, timeout_sec=0.0)
        rclpy.spin_once(self, timeout_sec=t)

    def pose(self):
        if self.ap is None:
            return None
        p = self.ap.pose.position
        o = self.ap.pose.orientation
        return (p.x, p.y, math.degrees(math.atan2(
            2.0*(o.w*o.z + o.x*o.y), 1.0 - 2.0*(o.y*o.y + o.z*o.z))))

    def stale(self):
        if self.ap_t is None:
            return 'no pose yet'
        g = time.time() - self.ap_t
        if g <= POSE_MAX_GAP:
            return None
        # Report what this process RECEIVED, not just what it believes. The
        # pose publisher measured 20 Hz with a 0.087 s worst gap while this
        # same guard claimed the feed was dead for 2.3 s, so the numbers that
        # matter are the ones on this side of the subscription.
        return ('no pose for %.1f s  [this process got %d poses, %d scans, '
                '%d imu over %d spins; slowest loop pass %.2f s]'
                % (g, self.n_pose, self.n_scan, self.n_imu, self.n_spin,
                   self.t_loop))

    def ahead(self, sign=1.0):
        """Nearest real obstacle in the corridor, from the RAW scan.

        /scan_fixed floors at 170 mm; /scan declares 0.020 and really returns
        41 mm. The rover's own structure is excluded by ANGLE (measured: every
        close return sits between +100 and +140 deg), so no range floor is
        needed and the corridor stays readable right down to the sensor.
        """
        sc = self.sc
        if sc is None:
            return None
        # ONLY RE-WALK THE BEAMS WHEN THE SCAN IS NEW. It arrives at 10 Hz and
        # this loop runs several times faster, so recomputing every pass was
        # most of the work that starved the callbacks above.
        # Keyed on the message STAMP, not id(): a freed object's id can be
        # handed to a later one, which would serve a stale reading as fresh.
        st = (sc.header.stamp.sec, sc.header.stamp.nanosec)
        key = (st, sign)
        if self._scan_seen == st and key in self._ahead:
            return self._ahead[key]
        if self._scan_seen != st:
            self._ahead = {}
            self._scan_seen = st
        best = None
        lz = math.radians(LASER_YAW)
        for k, r in enumerate(sc.ranges):
            mm = r*1000.0
            if not (math.isfinite(r) and mm > RAW_FLOOR_MM
                    and r < sc.range_max):
                continue
            a = sc.angle_min + k*sc.angle_increment + lz
            # THE SELF-RETURN BAND IS SYMMETRIC. The rover's own structure
            # shows up on BOTH sides and the exclusion only covered the
            # positive one, so reversing counted the rover's own body as an
            # obstacle. Measured at (719,1639) with the return leg refusing to
            # move - "BLOCKED 26 mm behind" - the scan held a mirror pair:
            #
            #     bearing -105.0  range 118 mm   COUNTED as an obstacle
            #     bearing +106.4  range 121 mm   excluded as a self-return
            #
            # Same structure, same range, opposite sign. Driving forwards
            # never noticed because the rear corridor is only read when
            # reversing.
            _sd = abs(wrap(math.degrees(a)))
            if SELF_LO <= _sd <= SELF_HI:
                continue
            f = sign*mm*math.cos(a)
            lat = sign*mm*math.sin(a)
            if f <= 0.0 or abs(lat) > CORRIDOR:
                continue
            if best is None or f < best:
                best = f
        self._ahead[key] = best
        return best

    def obstacle_points(self):
        """Every scan return that is ON the mat, in arena coordinates.

        This is what a candidate segmentation is tested against: the rover's
        own structure is excluded by ANGLE (measured: all of it sits between
        +100 and +140 deg), and anything off the carpet is the room, not an
        obstacle.
        """
        sc = self.sc
        q = self.pose()
        if sc is None or q is None:
            return []
        out = []
        lz = math.radians(LASER_YAW)
        for k, r in enumerate(sc.ranges):
            mm = r*1000.0
            if not (math.isfinite(r) and mm > RAW_FLOOR_MM
                    and r < sc.range_max):
                continue
            a = sc.angle_min + k*sc.angle_increment + lz
            # THE SELF-RETURN BAND IS SYMMETRIC. The rover's own structure
            # shows up on BOTH sides and the exclusion only covered the
            # positive one, so reversing counted the rover's own body as an
            # obstacle. Measured at (719,1639) with the return leg refusing to
            # move - "BLOCKED 26 mm behind" - the scan held a mirror pair:
            #
            #     bearing -105.0  range 118 mm   COUNTED as an obstacle
            #     bearing +106.4  range 121 mm   excluded as a self-return
            #
            # Same structure, same range, opposite sign. Driving forwards
            # never noticed because the rear corridor is only read when
            # reversing.
            _sd = abs(wrap(math.degrees(a)))
            if SELF_LO <= _sd <= SELF_HI:
                continue
            th = math.radians(q[2]) + a
            x = q[0] + mm*math.cos(th)
            y = q[1] + mm*math.sin(th)
            if 0.0 <= x <= W_ARENA and 0.0 <= y <= H_ARENA:
                out.append((x, y))
        return out

    def on_mat(self, x, y):
        return (ROVER_R + AIR <= x <= W_ARENA - ROVER_R - AIR and
                ROVER_R + AIR <= y <= H_ARENA - ROVER_R - AIR)

    def stop(self):
        z = Twist()
        for _ in range(16):
            self.pub.publish(z)
            time.sleep(0.02)

    def settle(self, n=16):
        for _ in range(n):
            self.spin(0.05)

    # ------------------------------------------------------------ primitives
    def pivot(self, want_hdg):
        """Turn to an absolute heading, closing on the IMU, never overshooting.

        The gyro's scale is measured against settled slam between bursts, so a
        47% scale error corrects itself instead of becoming an overshoot. slam
        is read only at a standstill, because it lags and then jumps while the
        body is turning.
        """
        q0 = self.pose()
        if q0 is None:
            return False, 'no pose'
        want_turn = wrap(want_hdg - q0[2])
        if abs(want_turn) < MIN_PIVOT:
            print('      turn %+.1f deg is under the %.0f deg this chassis '
                  'can place - skipping' % (want_turn, MIN_PIVOT))
            return True, 'skipped'
        print('      pivot %+.1f deg (%s): %.1f -> %.1f'
              % (want_turn, 'LEFT' if want_turn > 0 else 'RIGHT',
                 q0[2], want_hdg))
        scale, cal = GYRO_SCALE, 'nominal'
        imu0 = self.gyro
        wrong = 0
        for burst in range(16):
            imu_hdg = wrap(q0[2] + (self.gyro - imu0)*scale)
            err = wrap(want_hdg - imu_hdg)
            if abs(err) <= PIVOT_TOL:
                break
            g_at = self.gyro
            aim = min(abs(err)*BURST_CLOSE, BURST_MAX_DEG)
            tw = Twist()
            tw.angular.z = math.copysign(W_PIVOT, err)
            tw.linear.x = 0.0
            t0 = time.time()
            cap = min(2.2, max(0.35, abs(err)/22.0))
            while time.time() - t0 < cap:
                dg = (self.gyro - g_at)*scale
                if (err - math.copysign(abs(dg), err))*err <= 0.0:
                    break                  # would reach or pass the target
                if abs(dg) >= aim:
                    break
                self.pub.publish(tw)
                self.spin()
            self.stop()
            self.settle()
            q = self.pose() or q0
            raw = self.gyro - imu0
            true_turn = wrap(q[2] - q0[2])
            # IS THE BODY GOING THE WAY IT WAS ASKED TO?
            #
            # A pivot asked for +57.2 deg once finished 107.8 deg off, having
            # turned -50.6: the rover had been stopped hard on the carpet edge
            # and, jammed against it, a commanded left rotation pivoted the
            # body about the contact point and swung it RIGHT. Both the gyro
            # and slam agreed it went right, so this is not a sign error -
            # +0.90 was separately proven to turn LEFT by raw scan, raw gyro
            # and slam together.
            #
            # Nothing can be achieved by continuing to command a direction the
            # body is not taking, so two consecutive wrong-way bursts stop it.
            # Half a second of wrong-way motion is cheap; 107 deg is not.
            if abs(true_turn) > 2.5 and (true_turn > 0) != (want_turn > 0):
                wrong += 1
                print('        burst %d went %+.1f deg, the WRONG WAY for a '
                      '%+.1f deg request' % (burst + 1, true_turn, want_turn))
                if wrong >= 2:
                    self.stop()
                    return False, ('the body turned %+.1f deg against a %+.1f '
                                   'request twice - it is jammed or blocked, '
                                   'not mis-signed' % (true_turn, want_turn))
            else:
                wrong = 0
            if abs(raw) > 4.0:
                ns = true_turn/raw
                if 0.25 < abs(ns) < 4.0 and (raw*true_turn > 0):
                    scale, cal = ns, 'measured %.3f' % ns
        q = self.pose() or q0
        off = wrap(want_hdg - q[2])
        print('        landed %.1f (%.1f off), gyro scale %s'
              % (q[2], abs(off), cal))
        return abs(off) <= PIVOT_OK, '%.1f off' % abs(off)

    def run_segment(self, ax, ay, bx, by, n_seg, sign=1.0):
        """Drive the straight line (ax,ay)->(bx,by), holding it.

        Nothing is steered at except the LINE: cross-track error off it is
        nulled directly, which self-corrects whatever the crab does and needs
        no tracked object and no model of the chassis.
        """
        L = math.hypot(bx-ax, by-ay)
        if L < 1.0:
            return True, 'zero length'
        ux, uy = (bx-ax)/L, (by-ay)/L
        nx, ny = -uy, ux
        want_course = math.degrees(math.atan2(uy, ux))
        print('      segment %d: %.0f mm along %.1f deg, %s'
              % (n_seg, L, want_course,
                 'forward' if sign > 0 else 'IN REVERSE'))
        hist = []
        frz_q, frz_t = None, time.time()
        t0 = time.time()
        last_say = 0.0
        t_pass = time.time()
        while time.time() - t0 < L/1000.0/V_FWD + 10.0:
            _now = time.time()
            self.t_loop = max(self.t_loop, _now - t_pass)
            t_pass = _now
            st = self.stale()
            q = self.pose()
            if q is None:
                self.stop()
                return False, 'lost the pose'
            if st is None and time.time() - frz_t > FROZEN_S:
                if frz_q is not None and math.hypot(
                        q[0]-frz_q[0], q[1]-frz_q[1]) < FROZEN_MM:
                    st = 'pose frozen at (%.0f,%.0f) while driving' % (q[0],
                                                                       q[1])
                frz_q, frz_t = (q[0], q[1]), time.time()
            elif frz_q is None:
                frz_q, frz_t = (q[0], q[1]), time.time()
            if st is not None:
                self.stop()
                return False, 'POSITION FEED DEAD: %s' % st
            along = (q[0]-ax)*ux + (q[1]-ay)*uy
            xtrack = (q[0]-ax)*nx + (q[1]-ay)*ny
            if L - along <= 0.0:
                self.stop()
                return True, 'segment done'
            if not self.on_mat(q[0], q[1]):
                self.stop()
                return False, 'off the mat at (%.0f,%.0f)' % (q[0], q[1])
            # watch the end that is actually leading
            a = self.ahead(sign)
            if a is not None and a < STOP_AHEAD:
                self.stop()
                return False, ('BLOCKED %.0f mm %s' % (a, 'ahead' if sign > 0
                                                       else 'behind'))
            hist.append((q[0], q[1]))
            if len(hist) > 12:
                hist.pop(0)
            course = None
            if len(hist) >= 6:
                dx = hist[-1][0]-hist[0][0]
                dy = hist[-1][1]-hist[0][1]
                if math.hypot(dx, dy) > 25.0:
                    course = math.degrees(math.atan2(dy, dx))
            w = 0.0
            if course is not None:
                w += KP_COURSE*math.radians(wrap(want_course - course))
            if abs(xtrack) > HOLD_MM:
                w += -KP_XTRACK*xtrack     # left of the line -> steer right
            tw = Twist()
            tw.linear.x = V_FWD*sign
            # NO SIGN FLIP WHEN REVERSING - and the flip that used to be here
            # drove the rover off the mat.
            #
            # For a differential drive the velocity is along -(cos th, sin th)
            # when reversing, so the TRAVEL direction is th+180 and its rate of
            # change is +w, exactly as it is going forwards. Steering the
            # course therefore needs the same sign either way. `course` below
            # is taken from the position history, so it IS the travel
            # direction and is directly comparable with want_course - there is
            # nothing left to invert.
            #
            # MEASURED with the flip in place, reversing home: the cross-track
            # error grew +0 -> +32 -> +133 -> +335 -> +521 mm with w pinned at
            # +0.20 the whole way, i.e. saturated in the wrong direction, and
            # the mat guard stopped it at (791,183). Worked through at the
            # 133 mm sample, the correct command was -0.20 and the flip made
            # it +0.20.
            tw.angular.z = max(-W_MAX, min(W_MAX, w))
            self.pub.publish(tw)
            # THROTTLE BY TIME, NOT BY A MODULO WINDOW.
            #
            # `int(elapsed*10) % 18 == 0` is true for an entire tenth of a
            # second, so it fired on EVERY loop iteration inside that window -
            # dozens of identical lines, visible in the logs as the same pose
            # repeated five times over. Piped through ssh those writes block
            # when the reader is slow, and a blocked print stalls the whole
            # loop including the callback spins. That is what reported
            # "POSITION FEED DEAD: no pose for 2.2 s" while the publisher was
            # measured healthy at 20.1 Hz with a worst gap of 0.062 s: the
            # feed was fine and the reader was stopped dead by its own stdout.
            now = time.time()
            if now - last_say > 1.5:
                last_say = now
                print('        (%5.0f,%5.0f) %4.0f mm left, off line %+4.0f, '
                      'w %+.2f' % (q[0], q[1], L-along, xtrack, tw.angular.z),
                      flush=True)
            self.spin()
        self.stop()
        return False, 'ran out of time'


def plan(target):
    """Ask Nav2, through plan_xy.py, for the route as it stands right now.

    HOME is not a marker, so it is passed as a raw arena coordinate with a
    standoff of 0: the rover arrives ON it rather than stopping short facing
    it. The coordinate comes from ~/.fpms_arena_tf.json, the same file the
    anchor is written to, so it cannot drift from where HOME actually is.
    """
    args = ['python3', os.path.expanduser('~/plan_xy.py'), target]
    # A RAW COORDINATE IS A VALID DESTINATION. Needed for mapping tours: to
    # see a marker whose line of sight is blocked, the rover has to go and
    # look from somewhere else, and "somewhere else" is a point on the mat
    # rather than one of the three named zones. plan_xy already takes two bare
    # numbers with --standoff 0, so this only has to pass them through.
    if ',' in target:
        _x, _y = target.split(',', 1)
        args = ['python3', os.path.expanduser('~/plan_xy.py'),
                _x.strip(), _y.strip(), '--standoff', '0']
    elif target == 'HOME':
        try:
            tf = json.load(open(os.path.expanduser('~/.fpms_arena_tf.json')))
            hx, hy = tf['home_arena'][0], tf['home_arena'][1]
        except Exception as e:
            return None, 'cannot read HOME from the arena transform: %s' % e
        # plan_xy takes a raw coordinate as its FIRST two bare arguments - the
        # name slot IS the x value. Passing "HOME 223 316" made it try
        # float('HOME') and report "unknown zone HOME".
        args = ['python3', os.path.expanduser('~/plan_xy.py'),
                '%.1f' % hx, '%.1f' % hy, '--standoff', '0']
    try:
        r = subprocess.run(
            args,
            capture_output=True, text=True, timeout=180)
    except subprocess.TimeoutExpired:
        return None, 'the planner took longer than 180 s'
    for line in reversed((r.stdout or '').splitlines()):
        line = line.strip()
        if line.startswith('{'):
            try:
                d = json.loads(line)
            except Exception:
                continue
            if not d.get('ok'):
                return None, d.get('why', 'the planner refused')
            return d, None
    err = (r.stderr or '').strip().splitlines()
    return None, (err[-1] if err else 'the planner returned nothing')


def main():
    go = '--go' in sys.argv
    target = 'M1'
    # --face: after arriving, pivot to the heading the PLAN asked for, which
    # for a marker outside the arena is "face the marker from the standoff".
    # OFF BY DEFAULT, so M1 and M2 finish exactly as they always have - their
    # approach already points at the marker, so a facing pivot would only add
    # a move and the drag that comes with it.
    face = '--face' in sys.argv
    tol_fixed = None
    for i, a in enumerate(sys.argv[1:]):
        if a in ('M1', 'M2', 'M3', 'HOME'):
            target = a
        elif ',' in a and a.replace(',', '').replace('.', '').replace(
                '-', '').isdigit():
            target = a          # "600,700" - a raw arena coordinate
        if a == '--tol' and i + 2 <= len(sys.argv) - 1:
            try:
                tol_fixed = float(sys.argv[i+2])
            except ValueError:
                pass

    lock = open('/tmp/fpms_commander.lock', 'w')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        print('  another commander holds the wheels - not driving')
        return 1

    rclpy.init()
    n = Rover()
    n.start_spinning()
    t0 = time.time()
    while time.time()-t0 < 8.0 and (n.ap is None or n.sc is None):
        time.sleep(0.05)
    if n.pose() is None or n.sc is None:
        print('  no pose or no scan - is slam up?')
        return 1

    print('=' * 66)
    print('  ROUTE TO %s   -   Nav2 plans, pivot+straight drives' % target)
    print('=' * 66)

    for attempt in range(MAX_REPLANS):
        q = n.pose()
        print('\n--- plan %d/%d, from (%.0f, %.0f) hdg %.1f ---'
              % (attempt + 1, MAX_REPLANS, q[0], q[1], q[2]))
        d, why = plan(target)
        if d is None:
            print('  planner said no: %s' % why)
            n.stop()
            return 1
        pts = [(p[0], p[1]) for p in d['path']]
        goal = d['goal_arena']
        print('  planner: %d poses, %.0f mm, %d reversals, %d off the mat'
              % (len(pts), d['length_mm'], d['reversals'],
                 d['poses_off_mat']))
        # FEWEST STEPS THAT STILL CLEAR. Coarsest first; the first one whose
        # straight segments keep body+air from every on-mat return wins.
        obs = n.obstacle_points()
        need = ROVER_R + AIR
        chosen, segs = None, None
        if tol_fixed is not None:
            chosen = tol_fixed
            segs = simplify(pts, tol_fixed, SEG_MIN_MM)
            ok, worst = segs_clear(segs, obs, need)
            print('  tolerance %.0f mm forced: %d segment(s), clearance %s'
                  % (tol_fixed, len(segs)-1,
                     ('%.0f mm' % worst) if worst else 'nothing in the way'))
        else:
            cands = []
            for t in SEG_TOL_CHOICES:
                cand = simplify(pts, t, SEG_MIN_MM)
                ok, worst = segs_clear(cand, obs, need)
                cands.append((t, len(cand)-1, worst, cand))
                print('    %3.0f mm tolerance -> %d segment(s), closest '
                      'obstacle %-9s %s'
                      % (t, len(cand)-1,
                         ('%.0f mm' % worst) if worst else 'none',
                         'CLEARS' if ok else 'too close (needs %.0f)' % need))
                if ok:
                    chosen, segs = t, cand
                    break
            if segs is None:
                # Nothing made the preferred need. Prefer the fewest pivots
                # among the candidates the body fits through, coarsest first
                # on a tie. The live ahead-guard still runs either way, so
                # this trades unusable clearance for real heading accuracy.
                fit = ROVER_R + FIT_AIR
                ok_fit = [c for c in cands if c[2] is None or c[2] >= fit]
                if ok_fit:
                    best = min(ok_fit, key=lambda c: (c[1], -c[0]))
                    chosen, segs = best[0], best[3]
                    print('    nothing made %.0f mm, so taking the FEWEST '
                          'PIVOTS that the body fits through:' % need)
                    print('      %.0f mm tolerance - %d segment(s) at %.0f mm '
                          '(body %.0f + %.0f air)'
                          % (chosen, best[1], best[2], ROVER_R,
                             best[2] - ROVER_R))
                    worse = [c for c in cands if c[1] > best[1]]
                    if worse:
                        print('      rather than %d segment(s) at %.0f mm - '
                              'the extra pivots cost more than %.0f mm buys'
                              % (max(c[1] for c in worse),
                                 max(c[2] for c in worse if c[2]),
                                 max(c[2] for c in worse if c[2]) - best[2]))
                    print('      the live ahead-guard still stops it if that '
                          'is wrong')
                else:
                    best = max(cands, key=lambda c: (c[2] or 1e9, -c[1]))
                    chosen, segs = best[0], best[3]
                    print('    NOTHING FITS - the roomiest is %.0f mm against '
                          'a %.0f mm body.' % (best[2], ROVER_R))
                    print('    Driving it at %.0f mm tolerance and letting the '
                          'drive guard stop it, which it will.' % chosen)
        print('  %d straight segment(s) at %.0f mm tolerance, from %d on-mat '
              'returns:' % (len(segs)-1, chosen, len(obs)))
        for i in range(len(segs)-1):
            ax, ay = segs[i]
            bx, by = segs[i+1]
            print('    %d: (%4.0f,%4.0f) -> (%4.0f,%4.0f)  %4.0f mm  '
                  'heading %6.1f'
                  % (i+1, ax, ay, bx, by, math.hypot(bx-ax, by-ay),
                     math.degrees(math.atan2(by-ay, bx-ax))))
        if not go:
            print('\n  (nothing moved - pass --go)')
            n.stop()
            return 0

        blocked = False
        for i in range(len(segs)-1):
            bx, by = segs[i+1]
            q = n.pose()
            hdg = math.degrees(math.atan2(by-q[1], bx-q[0]))
            print('\n    --- leg %d of %d ---' % (i+1, len(segs)-1))
            # FORWARD OR REVERSE, WHICHEVER TURNS LESS.
            #
            # The route home is one segment at -109 deg from a nose at +75 -
            # 175 deg away, which as a pivot is 22 bursts against a 16-burst
            # cap, and turning this chassis round is impractical anyway. But
            # 175 deg away means the segment runs almost exactly BEHIND the
            # rover, and it reverses perfectly well: the proven return leg has
            # always reversed. So aim the TAIL instead and drive backwards,
            # which turns 5 deg instead of 175.
            fwd_turn = abs(wrap(hdg - q[2]))
            rev_turn = abs(wrap(hdg + 180.0 - q[2]))
            if rev_turn < fwd_turn - 10.0:
                sign = -1.0
                aim = wrap(hdg + 180.0)
                print('      %.0f deg to aim the nose, %.0f to aim the tail '
                      '- REVERSING' % (fwd_turn, rev_turn))
            else:
                sign = 1.0
                aim = hdg
            ok, why = n.pivot(aim)
            if not ok:
                print('      pivot failed: %s - stopping' % why)
                n.stop()
                return 1
            q = n.pose()
            ok, why = n.run_segment(q[0], q[1], bx, by, i+1, sign)
            print('      %s' % why)
            if not ok:
                if why.startswith('BLOCKED'):
                    blocked = True
                    break
                n.stop()
                return 1
        q = n.pose()
        left = math.hypot(goal[0]-q[0], goal[1]-q[1])
        if not blocked and left <= ARRIVE_MM + 120.0:
            if face and len(goal) > 2:
                want = float(goal[2])
                print('\n    --- facing %s from the standoff ---' % target)
                print('      the plan wants heading %.1f; it is on %.1f'
                      % (want, q[2]))
                n.pivot(want)
                q = n.pose() or q
                left = math.hypot(goal[0]-q[0], goal[1]-q[1])
            print('\n' + '=' * 66)
            print('  ARRIVED. (%.0f, %.0f) hdg %.1f, %.0f mm from the goal'
                  % (q[0], q[1], q[2], left))
            if face and len(goal) > 2:
                print('  facing %.1f, wanted %.1f (%.1f off)'
                      % (q[2], float(goal[2]),
                         abs(wrap(float(goal[2]) - q[2]))))
            print('=' * 66)
            n.stop()
            return 0
        if blocked:
            print('\n  something new in the way - re-planning from here')
            continue
        print('\n  %.0f mm from the goal, re-planning' % left)

    q = n.pose()
    print('\n  gave up after %d plans, %.0f mm from the goal'
          % (MAX_REPLANS, math.hypot(goal[0]-q[0], goal[1]-q[1])))
    n.stop()
    return 1


if __name__ == '__main__':
    try:
        rc = main()
    finally:
        sys.stdout.flush()
        sys.stderr.flush()
    os._exit(rc)
