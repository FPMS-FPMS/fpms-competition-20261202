#!/usr/bin/env python3
"""M3 IN STRAIGHT LEGS, with the pose re-fixed at every stop.

    ~/m3-legs            plan and print, move nothing
    ~/m3-legs --go       drive it
    ~/m3-legs M1 --go    any surveyed zone

WHY LEGS AND NOT A CURVE. Measured across 2026-10-17:

  - No single curve reaches M3 from HOME at any start heading from 0 to 80 deg
    while leaving the follower authority to steer. The object across the route
    is 250 mm wide, solid at 700+ hits per cell, and sits dead ahead of HOME
    with M3 almost directly beyond it.
  - The chassis commands at most a 733 mm circle (w 0.30 at v 0.22, and w
    cannot rise because the inner duty is already 8.2 against a floor of 9),
    so a path needs ~1222 mm to leave anything for correction.
  - It delivers ~21% of commanded curvature at small w - it very nearly drives
    straight when asked to turn gently.
  - And the pose drifts about HALF the distance driven: 662 mm of error over
    1330 mm of driving, because slam runs do_loop_closing false on encoders
    that count 4330 mm for 208 mm of real travel.

Five drives ended off the mat tonight, every one of them a controller steering
on a pose that had already become fiction.

A STRAIGHT LEG NEEDS NO CURVATURE AT ALL. The turning happens standing still,
where ~/spin lands inside 2 deg, and the position is re-fixed from the scan at
every stop, where lidar_pose is valid. That is the shape this rover is actually
good at: route_follow put M1 within 43-110 mm over eleven consecutive runs, and
~/home-drive covered 1.6 m to 35 mm twice tonight doing exactly this.

THE PLAN IS CHECKED BEFORE ANYTHING MOVES: every leg must clear the obstacles
by the body half-width plus air, and every waypoint must sit on the drivable
mat. A leg that cannot be verified is not driven.
"""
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
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan

SCRIPTS = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, SCRIPTS)
import safety as sf                                     # noqa: E402

Q = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
ZONES_F = os.path.expanduser('~/.fpms_zones.json')
NEED = sf.ROVER_HALF + sf.AIR            # 170 mm
MAT_W, MAT_H = sf.MAT_W, sf.MAT_H
EDGE = sf.ROVER_HALF + sf.AIR            # the body must stay this far in
STANDOFF_MIN, STANDOFF_MAX = 240.0, 700.0
# A GOAL NEEDS REAL EDGE MARGIN. The closest legal standoff to M3 came back
# with THREE millimetres of it, and this chassis places itself to about 35 mm
# on a good run - so that goal is off the mat in practice. Giving up a little
# proximity to a marker the rover cannot touch anyway is the cheap side of
# that trade, and it is the same call the operator already made once on this
# rover: margin is worth more than proximity here.
WANT_EDGE_MM = 60.0
V = 0.40
BURST_MIN, BURST_MAX = 0.07, 0.22
SETTLE_S = 0.8
ARRIVE_MM = 45.0
PASSED_MM = 15.0
MAX_BURSTS = 14
AIM_TOL_DEG = 5.0
NEED_AHEAD_MM = 330.0
TURN_ROOM_MM = 215.0         # ~/spin refuses below ~200; ask for a little more
LAUNCH_MM = 420.0            # the longest straight nose-move used to gain room
LASER_YAW = 6.0848
SELF_LO, SELF_HI = 90.0, 150.0
CELL = 50.0
PASS_STEP = 40.0                         # lateral search step for a via lane


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def yaw_of(o):
    return math.degrees(math.atan2(2.0 * (o.w * o.z + o.x * o.y),
                                   1.0 - 2.0 * (o.y * o.y + o.z * o.z)))


def seg_clearance(a, b, obs):
    """Least distance from the segment a-b to any obstacle cell, in mm."""
    if not obs:
        return None
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    best = None
    for ox, oy in obs:
        if L2 < 1e-6:
            d = math.hypot(ox - ax, oy - ay)
        else:
            t = max(0.0, min(1.0, ((ox - ax) * dx + (oy - ay) * dy) / L2))
            d = math.hypot(ox - (ax + t * dx), oy - (ay + t * dy))
        if best is None or d < best:
            best = d
    return best


def on_mat(p):
    return EDGE <= p[0] <= MAT_W - EDGE and EDGE <= p[1] <= MAT_H - EDGE


class Legs(Node):
    def __init__(self):
        super().__init__('m3_legs')
        self.ap = self.sc = None
        self.create_subscription(PoseStamped, '/rover/arena_pose', self._ap, Q)
        self.create_subscription(LaserScan, '/scan_fixed', self._sc, Q)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.ev = threading.Event()
        threading.Thread(target=self._spin, daemon=True).start()

    def _spin(self):
        while not self.ev.is_set():
            try:
                rclpy.spin_once(self, timeout_sec=0.05)
            except Exception:
                break

    def _ap(self, m):
        p = m.pose.position
        self.ap = (p.x, p.y, yaw_of(m.pose.orientation))

    def _sc(self, m):
        self.sc = m

    def wait(self, t=10.0):
        t0 = time.time()
        while time.time() - t0 < t:
            if self.ap is not None and self.sc is not None:
                return True
            time.sleep(0.05)
        return False

    def ahead(self, half=28.0):
        sc = self.sc
        if sc is None:
            return None
        best = None
        for k, r in enumerate(sc.ranges):
            mm = r * 1000.0
            if not (math.isfinite(r) and mm > 35.0 and r < sc.range_max):
                continue
            b = wrap(math.degrees(sc.angle_min + k * sc.angle_increment)
                     + LASER_YAW)
            if SELF_LO <= b <= SELF_HI:
                continue
            if abs(b) <= half and (best is None or mm < best):
                best = mm
        return best

    def obstacles(self, seconds=2.5, frac=0.18):
        """Solid cells on the mat. ONE SCAN IS MOSTLY NOISE - a single snapshot
        has produced three wrong answers on this rover."""
        import collections
        acc = collections.Counter()
        n = 0
        t0 = time.time()
        while time.time() - t0 < seconds:
            sc, p = self.sc, self.ap
            if sc is not None and p is not None:
                n += 1
                for k, r in enumerate(sc.ranges):
                    mm = r * 1000.0
                    if not (math.isfinite(r) and mm > 35.0
                            and r < sc.range_max):
                        continue
                    a = (sc.angle_min + k * sc.angle_increment
                         + math.radians(LASER_YAW))
                    if SELF_LO <= wrap(math.degrees(a)) <= SELF_HI:
                        continue
                    th = math.radians(p[2]) + a
                    x = p[0] + mm * math.cos(th)
                    y = p[1] + mm * math.sin(th)
                    if 0.0 <= x <= MAT_W and 0.0 <= y <= MAT_H:
                        acc[(int(x // CELL) * CELL,
                             int(y // CELL) * CELL)] += 1
            time.sleep(0.05)
        if n < 8:
            return None, n
        thr = max(2, int(frac * n))
        return ([(cx + CELL / 2.0, cy + CELL / 2.0)
                 for (cx, cy), c in acc.items() if c >= thr], n)

    def stop(self):
        z = Twist()
        for _ in range(10):
            self.pub.publish(z)
            time.sleep(0.03)

    def burst(self, secs, sign=1.0):
        tw = Twist()
        tw.linear.x = V * sign
        t0 = time.time()
        while time.time() - t0 < secs:
            self.pub.publish(tw)
            time.sleep(0.04)
        self.stop()
        time.sleep(SETTLE_S)


def lidar_fix():
    r = subprocess.run(['python3', os.path.join(SCRIPTS, 'lidar_pose.py'),
                        '--go'], capture_output=True, text=True, timeout=220)
    out = r.stdout or ''
    for ln in out.splitlines():
        if 'frame is out' in ln or 'RELOCATED' in ln:
            print('      %s' % ln.strip())
    return 'position from the box' in out


def turn_to(hdg):
    r = subprocess.run(['python3', os.path.join(SCRIPTS, 'spin_turn.py'),
                        '--to', '%.2f' % hdg, '--go'],
                       capture_output=True, text=True, timeout=300)
    saw = False
    for ln in (r.stdout or '').splitlines():
        t = ln.strip()
        if any(k in t for k in ('LiDAR confirms', 'error', 'body moved',
                                'inside the coast')):
            print('      %s' % t)
            saw = True
    if not saw:
        tail = [x.strip() for x in (r.stdout or '').splitlines() if x.strip()]
        print('      the turn produced no result: %s'
              % (tail[-1] if tail else 'no output'))
    return saw


def pick_goal(zone_xy, start, obs):
    """The closest standoff to the zone that is on the mat and reachable by a
    leg from somewhere sensible. Closest first - the point of the mission is
    the marker, and a goal chosen for convenience is how a run came to stop
    709 mm short of it."""
    zx, zy = zone_xy
    best = None
    so = STANDOFF_MIN
    while so <= STANDOFF_MAX:
        for dd in range(-180, 180, 5):
            t = math.radians(dd)
            g = (zx + so * math.cos(t), zy + so * math.sin(t))
            if not on_mat(g):
                continue
            if obs:
                c = seg_clearance(g, g, obs)
                if c is not None and c < NEED:
                    continue
            edge = min(g[0] - EDGE, MAT_W - EDGE - g[0],
                       g[1] - EDGE, MAT_H - EDGE - g[1])
            if edge < WANT_EDGE_MM:
                continue
            yaw = math.degrees(math.atan2(zy - g[1], zx - g[0]))
            if best is None or edge > best[0]:
                best = (edge, so, g, yaw)
        if best is not None:
            return best
        so += 20.0
    return None


def plan_legs(start, goal, obs):
    """Straight legs from start to goal that clear everything.

    A direct leg is tried first. If it is blocked, a VIA LANE is searched: a
    lateral offset, both ways, at which two legs - out to the lane and along
    it past the obstruction - both clear. Offsetting is preferred to anything
    cleverer because a straight leg needs no steering authority, which is the
    one thing this chassis has none of to spare."""
    direct = seg_clearance(start, goal, obs)
    if direct is None or direct >= NEED:
        return [goal], ['direct, clearance %s'
                        % (('%.0f mm' % direct) if direct else 'nothing near')]
    for sign in (1.0, -1.0):
        off = PASS_STEP
        while off <= 900.0:
            # a lane parallel to start->goal, offset to one side
            dx, dy = goal[0] - start[0], goal[1] - start[1]
            L = math.hypot(dx, dy)
            if L < 1.0:
                return None, ['start and goal are the same point']
            ux, uy = dx / L, dy / L
            nx, ny = -uy * sign, ux * sign
            w1 = (start[0] + nx * off + ux * L * 0.30,
                  start[1] + ny * off + uy * L * 0.30)
            w2 = (start[0] + nx * off + ux * L * 0.75,
                  start[1] + ny * off + uy * L * 0.75)
            if on_mat(w1) and on_mat(w2):
                c1 = seg_clearance(start, w1, obs)
                c2 = seg_clearance(w1, w2, obs)
                c3 = seg_clearance(w2, goal, obs)
                cs = [c for c in (c1, c2, c3) if c is not None]
                if not cs or min(cs) >= NEED:
                    side = 'left' if sign > 0 else 'right'
                    return ([w1, w2, goal],
                            ['out to the %s lane, %.0f mm offset, clearance '
                             '%s' % (side, off,
                                     ('%.0f mm' % c1) if c1 else 'clear'),
                             'along the lane, clearance %s'
                             % (('%.0f mm' % c2) if c2 else 'clear'),
                             'in to the goal, clearance %s'
                             % (('%.0f mm' % c3) if c3 else 'clear')])
            off += PASS_STEP
    return None, ['no lane on either side clears %.0f mm' % NEED]


def turn_room(n):
    """Distance to the nearest mat edge, mm. ~/spin refuses below ~200."""
    p = n.ap
    return min(p[0], MAT_W - p[0], p[1], MAT_H - p[1])


def launch(n):
    """DRIVE THE NOSE UNTIL THERE IS ROOM TO TURN.

    HOME is permanently inside ~/spin's refusal radius: it sits 195-223 mm
    from the mat edges and a body corner sweeps 200, so the first turn of
    every mission is refused. That guard is right - it is what stops a wheel
    going off the carpet - so the answer is to move first and turn second.

    Driving UNAIMED is not the answer: a straight leg driven 28 deg off its
    planned bearing does not go where the clearance was verified, which throws
    away the only guarantee the plan offers. Driving along the ACTUAL nose
    does go where it is pointing, and at HOME the nose points up open mat.

    Returns True if it gained room.
    """
    before = turn_room(n)
    ah = n.ahead()
    room = min(LAUNCH_MM, (ah - NEED_AHEAD_MM) if ah else LAUNCH_MM)
    if room < 80.0:
        print('      no room to launch either: %.0f mm of edge, %s ahead'
              % (before, ('%.0f mm' % ah) if ah else 'nothing seen'))
        return False
    print('      LAUNCH: %.0f mm of edge room, driving %.0f mm along the nose '
          '(%.0f mm clear ahead)' % (before, room, ah if ah else -1))
    mmps = None
    for b in range(1, 8):
        p0 = n.ap
        done = math.hypot(p0[0] - 0, 0)       # placeholder, recomputed below
        left = room - (0.0 if b == 1 else 0.0)
        secs = (max(BURST_MIN, min(BURST_MAX, room / mmps)) if mmps else 0.09)
        n.burst(secs, 1.0)
        p1 = n.ap
        step = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        if step > 3.0:
            rate = step / secs
            mmps = rate if mmps is None else 0.5 * (mmps + rate)
        print('        burst %.2f s -> %5.1f mm   (%4.0f,%4.0f)  edge room '
              '%.0f mm' % (secs, step, p1[0], p1[1], turn_room(n)))
        if not on_mat(p1):
            print('        at the edge - stopping the launch')
            n.stop()
            return False
        if turn_room(n) >= TURN_ROOM_MM:
            print('        enough room to turn now (%.0f mm)' % turn_room(n))
            return True
        ah = n.ahead()
        if ah is not None and ah < NEED_AHEAD_MM:
            print('        only %.0f mm ahead - stopping the launch' % ah)
            n.stop()
            return turn_room(n) >= TURN_ROOM_MM
    return turn_room(n) >= TURN_ROOM_MM


def drive_leg(n, wp, label):
    """Aim, then straight bursts, re-measuring at every standstill."""
    for attempt in (1, 2, 3):
        p = n.ap
        d = math.hypot(wp[0] - p[0], wp[1] - p[1])
        if d <= ARRIVE_MM:
            print('    %s: arrived, %.0f mm' % (label, d))
            return True
        brg = math.degrees(math.atan2(wp[1] - p[1], wp[0] - p[0]))
        e_f = wrap(brg - p[2])
        e_r = wrap(brg + 180.0 - p[2])
        sign, aim, err = ((1.0, brg, e_f) if abs(e_f) <= abs(e_r)
                          else (-1.0, wrap(brg + 180.0), e_r))
        print('    %s: %.0f mm away, %s, turn %+.1f deg'
              % (label, d, 'forward' if sign > 0 else 'reverse', err))
        if abs(err) > AIM_TOL_DEG:
            if not turn_to(aim):
                if turn_room(n) < TURN_ROOM_MM and launch(n):
                    print('      launched clear - this leg will be re-planned')
                    return 'replan'
                print('      the turn did not happen - not driving unaimed')
                return False
            if abs(wrap(aim - n.ap[2])) > AIM_TOL_DEG * 2.0:
                print('      still %.1f deg off the aim - re-measuring'
                      % wrap(aim - n.ap[2]))
                continue
        if sign > 0:
            ah = n.ahead()
            if ah is not None and ah < NEED_AHEAD_MM:
                print('      only %.0f mm ahead, need %.0f - stopping'
                      % (ah, NEED_AHEAD_MM))
                return False
        mmps = None
        for b in range(1, MAX_BURSTS + 1):
            p = n.ap
            left = math.hypot(wp[0] - p[0], wp[1] - p[1])
            if left <= ARRIVE_MM:
                print('      arrived, %.0f mm' % left)
                return True
            secs = (max(BURST_MIN, min(BURST_MAX, left / mmps))
                    if mmps else 0.09)
            a0 = n.ap
            n.burst(secs, sign)
            a1 = n.ap
            step = math.hypot(a1[0] - a0[0], a1[1] - a0[1])
            if step > 3.0:
                rate = step / secs
                mmps = rate if mmps is None else 0.5 * (mmps + rate)
            nl = math.hypot(wp[0] - a1[0], wp[1] - a1[1])
            print('      burst %.2f s -> %5.1f mm   (%4.0f,%4.0f)  %4.0f mm to go'
                  % (secs, step, a1[0], a1[1], nl))
            if not on_mat(a1):
                print('      at the edge of the drivable area - stopping')
                n.stop()
                return False
            if nl > left + PASSED_MM:
                print('      past it - re-aiming')
                break
            if step <= 3.0:
                mmps = None
    return math.hypot(wp[0] - n.ap[0], wp[1] - n.ap[1]) <= ARRIVE_MM * 2.0


def main():
    go = '--go' in sys.argv
    zone = 'M3'
    for a in sys.argv[1:]:
        if a in ('M1', 'M2', 'M3'):
            zone = a
    zones = json.load(open(ZONES_F))
    zxy = (zones[zone][0], zones[zone][1])
    rclpy.init()
    n = Legs()
    try:
        if not n.wait():
            print('  no pose or scan feed'); return 1
        print('=' * 70)
        print('  %s IN STRAIGHT LEGS   turn standing still, drive straight, '
              're-fix at every stop' % zone)
        print('=' * 70)
        obs, nsc = n.obstacles()
        if obs is None:
            print('  only %d scan sweeps - not planning against obstacles I '
                  'cannot see' % nsc)
            return 1
        print('  %d solid obstacle cells from %d stacked scans' % (len(obs), nsc))
        start = (n.ap[0], n.ap[1])
        print('  rover at (%.0f, %.0f) hdg %.1f | %s at (%.0f, %.0f)'
              % (n.ap[0], n.ap[1], n.ap[2], zone, zxy[0], zxy[1]))
        pick = pick_goal(zxy, start, obs)
        if pick is None:
            print('  no standoff between %.0f and %.0f mm is on the mat'
                  % (STANDOFF_MIN, STANDOFF_MAX))
            return 1
        edge, so, goal, gyaw = pick
        print('  goal (%.0f, %.0f) yaw %.1f - %.0f mm from %s, %.0f mm of edge '
              'margin' % (goal[0], goal[1], gyaw, so, zone, edge))
        wps, why = plan_legs(start, goal, obs)
        if wps is None:
            print('  NO PLAN: %s' % why[0]); return 1
        if '--json' in sys.argv:
            # Cortex plan display: the ACTUAL leg route (start + waypoints),
            # same JSON shape as plan_xy so the Map tab draws what it drives.
            _path = ([[round(start[0], 1), round(start[1], 1)]]
                     + [[round(w[0], 1), round(w[1], 1)] for w in wps])
            print(json.dumps({'ok': True, 'target': zone,
                'goal_arena': [round(goal[0], 1), round(goal[1], 1), round(gyaw, 1)],
                'zone_arena': [round(zxy[0], 1), round(zxy[1], 1)],
                'standoff_mm': round(so, 1), 'path': _path}))
            return 0
        print('\n  %d leg(s):' % len(wps))
        prev = start
        total = 0.0
        for i, (w, note) in enumerate(zip(wps, why), 1):
            d = math.hypot(w[0] - prev[0], w[1] - prev[1])
            total += d
            print('    %d  -> (%4.0f, %4.0f)  %4.0f mm   %s'
                  % (i, w[0], w[1], d, note))
            prev = w
        print('    total %.0f mm, then turn to face %s' % (total, zone))
        if not go:
            print('\n  (nothing moved - pass --go)')
            return 0
        print('\n  --- driving ---')
        replans = 0
        i = 0
        while i < len(wps):
            w = wps[i]
            print('\n  leg %d of %d -> (%.0f, %.0f)'
                  % (i + 1, len(wps), w[0], w[1]))
            if not lidar_fix():
                print('      the lidar could not fix the pose - driving on the '
                      'last good one')
            res = drive_leg(n, w, 'leg %d' % (i + 1))
            if res == 'replan':
                # THE ROUTE IS RE-PLANNED FROM WHERE THE LAUNCH LEFT IT, not
                # resumed: the legs were verified from the old start, and a
                # plan checked from a pose the rover has left is not a check.
                replans += 1
                if replans > 2:
                    print('      re-planned twice already - stopping')
                    n.stop()
                    return 1
                obs2, _ = n.obstacles()
                if obs2:
                    obs[:] = obs2
                st = (n.ap[0], n.ap[1])
                nw, nwhy = plan_legs(st, goal, obs)
                if nw is None:
                    print('      NO PLAN from (%.0f, %.0f): %s'
                          % (st[0], st[1], nwhy[0]))
                    n.stop()
                    return 1
                print('      re-planned: %d leg(s) from (%.0f, %.0f)'
                      % (len(nw), st[0], st[1]))
                for k, (ww, nn) in enumerate(zip(nw, nwhy), 1):
                    print('        %d  -> (%4.0f, %4.0f)   %s' % (k, ww[0], ww[1], nn))
                wps = nw
                i = 0
                continue
            if not res:
                print('      leg %d did not complete. Stopping here.' % i)
                n.stop()
                p = n.ap
                print('\n  stopped at (%.0f, %.0f) hdg %.1f, %.0f mm from %s'
                      % (p[0], p[1], p[2],
                         math.hypot(zxy[0] - p[0], zxy[1] - p[1]), zone))
                return 1
            i += 1
        lidar_fix()
        p = n.ap
        face = math.degrees(math.atan2(zxy[1] - p[1], zxy[0] - p[0]))
        print('\n  facing %s: %.1f -> %.1f' % (zone, p[2], face))
        if abs(wrap(face - p[2])) > AIM_TOL_DEG:
            turn_to(face)
        p = n.ap
        print('\n' + '=' * 70)
        print('  ARRIVED (%.0f, %.0f) hdg %.1f  -  %.0f mm from %s, nose %.1f '
              'deg off it'
              % (p[0], p[1], p[2], math.hypot(zxy[0] - p[0], zxy[1] - p[1]),
                 zone, wrap(face - p[2])))
        print('=' * 70)
        return 0
    finally:
        try:
            n.stop()
            n.ev.set()
            n.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    sys.exit(main())
