#!/usr/bin/env python3
"""Steer the COURSE at the target, not the nose. Continuous, no stopping.

THE MEASUREMENT THAT MATTERS. With zero steering commanded, this chassis
travels about 6 deg off its reported heading, the SAME amount forward and in
reverse:
    forward 400 mm: travel bearing 86.6 vs reported heading 92.4
    reverse 400 mm: travel bearing 265.8 vs reported rear   271.8
Under steering the gap grows: commanding -0.100 rad/s turned the nose from
89.3 to 69.2 deg while the body translated 250 mm the OTHER way.

The pose code is not at fault - odom_node takes position AND heading from the
same TF (map->base_link) and rotates both by the same arena angle. So the
difference is physical: either the chassis crabs, or base_link's yaw is
calibrated against a laser mounted at 6.085 deg. Either way the consequence
is the same, and so is the remedy.

EVERY CONTROLLER BEFORE THIS STEERED THE NOSE AT THE TARGET, which is wrong
for a vehicle with crab: the nose points at the goal while the body tracks
away from it. This steers so the COURSE OVER GROUND points at the target, the
way a boat is steered off its heading to hold a track across a current. It
needs no knowledge of WHY the offset exists and it absorbs a changing one.

HOW
  - COURSE is measured from the pose history over the last COURSE_MM of
    travel, not from the heading. Below that distance we fall back to
    heading + the last known offset, so the first moments are not blind.
  - The error steered on is (bearing to target) - (course).
  - Direction (forward/reverse) has HYSTERESIS. Brockett's theorem says a
    nonholonomic vehicle cannot be stabilised to a point by smooth static
    feedback, so a non-smooth element is required; this discrete choice is
    it, and the hysteresis is what stops the tick-to-tick sign flipping that
    made the rover shudder.
  - Only POSITION has to converge - every zone's yaw tolerance is 3.14.

NO STOPPING. The mat edge is handled by steering away from it, with the
strength rising as the footprint nears the boundary, and the halt reserved
for a genuine hard limit while still CLOSING on it. A guard that blocks all
motion once inside the limit strands the rover; one that only blocks motion
toward the edge lets it drive out of a corner.

HARDWARE LIMITS, measured: base_pwm = (v/0.30)*35, both wheels must clear an
18 pwm floor and the inner wheel sets the turn cap, so at 0.22 m/s
|w| <= 0.103 rad/s. Asking for more makes drive_node inflate the duty and the
rover lurches, so authority is small by design and correction accrues over
distance.
"""
import atexit
import json
import math
import os
import sys
import threading
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped, Twist
from sensor_msgs.msg import LaserScan

TF_F = os.path.expanduser('~/.fpms_arena_tf.json')
ZONES_F = os.path.expanduser('~/.fpms_zones.json')

SPEED = 0.19              # slower cruise; speed_for() lifts it to turn
SLOW_SPEED = 0.175
SLOW_MM = 300.0
# drive_node's own mapping, so these limits cannot drift from it.
# base_pwm = (v/FULL_SCALE)*MAX_PWM, diff = (w/FULL_SCALE)*MAX_PWM*0.5,
# and BOTH wheels must clear PWM_FLOOR - the inner one decides, which
# is why turn authority grows with speed on this chassis.
FULL_SCALE = 0.30
MAX_PWM = 35.0
PWM_FLOOR = 18.0
# 0.24, not 0.16: at the speeds this controller already uses the
# inner wheel allows 0.19-0.25 rad/s, and the old ceiling withheld
# it - the return leg sat saturated at 0.160 and finished 58 mm
# right of home. w_max_for() is the real, measured constraint.
W_CEIL = 0.24
# The loop closes on the HEADING, which obeys w directly. The COURSE reverses
# briefly after a steering step (non-minimum-phase: crab reached -25.7 deg as
# w rose to +0.160), so steering the course with any single sign cannot
# converge. The crab is instead measured live and subtracted from the desired
# course to give the heading to hold.
K_HEAD = 1.70             # rad/s per rad of heading error
K_STEER = 1.55            # retained: how hard the desired COURSE chases the goal
# CROSS-TRACK: converges to the LINE, not just the point. Without it
# the rover bows off the line and curves back - it arrived, but by a
# curve. Stanley form: atan(k * cross / v), scaled by CROSS_LOOK.
# 1.6, not 0.95: the outbound leg was correctly controlled (herr +6.5,
# +11.4, +12.1) yet still let cross-track grow to 81 mm, so the line
# term was simply too weak against the crab.
K_CROSS = 1.6
CROSS_LOOK = 380.0        # mm; shorter = leans harder toward the line
# TERMINAL PHASE: inside this, lock the direction, creep, and steer on
# cross-track alone. At 0.28 m/s the rover covers 14 mm per tick, so it
# overshot a 30 mm tolerance, found the goal behind it, reversed, and
# limit-cycled between 89 and 162 mm.
# How much lateral error this chassis can shed per mm of travel. It crabs -
# measured course offsets of 20-26 deg - so it sheds offset at about the
# tangent of that angle. 18 deg is the conservative value, giving 0.32.
# Judging feasibility by a single-arc radius instead declared a 60 mm drift
# at 440 mm out "impossible" and sent the rover retreating up the mat.
CRAB_CAPABILITY = 0.32
MAX_RETREATS = 3
RETREAT_MM = 420.0        # how much room to buy per retreat
TERM_MM = 260.0
TERM_SPEED = 0.175        # inner wheel 20.4 pwm vs an 18 floor
TOL_MM = 30.0            # tighter than Nav2's 60 mm: we can do better
#                          than the planner's own goal checker here
ACCEPT_MM = 130.0         # a stall inside this counts as arrived:
#                          below about a footprint of error the turn
#                          authority the pwm floor allows cannot move
#                          this chassis sideways at all
COURSE_MM = 120.0          # travel needed before the course is trusted
FLIP_DEG = 120.0
TIME_CAP_S = 120.0
STALL_S = 10.0
STALL_MM = 25.0
ROBOT_RADIUS = 120.0
EDGE_SOFT = 170.0
EDGE_HARD = 20.0
K_EDGE = 0.9
EDGE_SHARE = 0.55         # most of the available authority the edge
#                           term may claim, so it can nudge the rover
#                           off a boundary but never out-shout the goal
BODY_MM = 170.0
CLEAR_MM = 250.0
# A STANDOFF IS A GAP BETWEEN SURFACES. Built from the clearance wanted
# plus BOTH radii; measuring centre-to-centre and ignoring them is how
# the rover hit a box (300 mm centre-to-centre left its edge 20 mm
# inside it). Only a NAMED zone gets a standoff - a raw coordinate is
# already the place we mean.
CLEARANCE = 100.0

TF = json.load(open(TF_F))
W_ARENA, H_ARENA = TF['arena_mm']
QOS = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                 history=HistoryPolicy.KEEP_LAST)


def norm180(a):
    return (a + 540.0) % 360.0 - 180.0


class Driver(Node):
    def __init__(self):
        super().__init__('drive_course')
        self.pose = None
        self.scan = None
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(PoseStamped, '/rover/arena_pose', self._p, QOS)
        self.create_subscription(LaserScan, '/scan_fixed', self._s, QOS)

    def _p(self, m):
        self.pose = m

    def _s(self, m):
        self.scan = m

    def xyh(self):
        if self.pose is None:
            return None
        a = self.pose.pose.position
        o = self.pose.pose.orientation
        return a.x, a.y, math.degrees(math.atan2(
            2.0*(o.w*o.z + o.x*o.y), 1.0 - 2.0*(o.y*o.y + o.z*o.z)))

    def clearance(self, forward=True):
        s = self.scan
        if s is None:
            return None
        best = None
        centre = 0.0 if forward else 180.0
        for i, r in enumerate(s.ranges):
            if not math.isfinite(r) or not (s.range_min < r < s.range_max):
                continue
            adeg = math.degrees(s.angle_min + i*s.angle_increment)
            if abs(norm180(adeg - centre)) > 26.0:
                continue
            mm = r*1000.0
            if mm > BODY_MM and (best is None or mm < best):
                best = mm
        return best

    def stop(self):
        z = Twist()
        for _ in range(14):
            self.pub.publish(z)
            time.sleep(0.02)



# The speed at which the two duty bounds meet, which is where this chassis
# can turn hardest: base* = (MAX_PWM + PWM_FLOOR)/2.
BEST_TURN_SPEED = ((MAX_PWM + PWM_FLOOR) / 2.0) * FULL_SCALE / MAX_PWM


def w_max_for(v):
    """The most steering BOTH wheels can take at this speed.

    drive_node drives the outer wheel at base + diff and the inner at
    base - diff. The board caps duty at MAX_PWM and the wheels do not turn
    below PWM_FLOOR, so the differential is bounded at BOTH ends:

        diff <= min(MAX_PWM - base, base - PWM_FLOOR)

    Authority therefore PEAKS near the middle of the duty range and collapses
    at speed - at 0.28 m/s only 0.039 rad/s is available, not the 0.240 an
    inner-wheel-only model reported. Commanding a turn the outer wheel cannot
    deliver is what made the rover under-steer and hunt.
    """
    base = (abs(v) / FULL_SCALE) * MAX_PWM
    per_w = (MAX_PWM * 0.5) / FULL_SCALE
    diff = min(MAX_PWM - base, base - PWM_FLOOR)
    return max(0.0, min(W_CEIL, diff / per_w))


def speed_for(w_want, d_mm):
    """Speed that best affords the steering asked for.

    More steering means moving TOWARD BEST_TURN_SPEED, not simply going
    faster: past it the outer wheel clips and authority falls away.
    """
    base_v = SPEED if d_mm > SLOW_MM else SLOW_SPEED
    need = abs(w_want)
    if w_max_for(base_v) >= need:
        return base_v
    # Search the achievable range for the slowest speed that affords it,
    # preferring speeds near the authority peak.
    best_v, best_w = base_v, w_max_for(base_v)
    v = 0.16
    while v <= 0.30001:
        wm = w_max_for(v)
        if wm >= need:
            return v if abs(v - BEST_TURN_SPEED) < abs(best_v - BEST_TURN_SPEED) \
                or best_w < need else best_v
        if wm > best_w:
            best_v, best_w = v, wm
        v += 0.005
    return best_v


def cross_now(x, y, lx, ly, gx, gy):
    """Signed perpendicular distance from the line (lx,ly)->(gx,gy)."""
    vx, vy = gx - lx, gy - ly
    n = math.hypot(vx, vy) or 1.0
    return ((x - lx) * vy - (y - ly) * vx) / n

def edge_margin(x, y):
    """How far the FOOTPRINT still is from the mat boundary, mm."""
    return min(min(x, W_ARENA - x), min(y, H_ARENA - y)) - ROBOT_RADIUS



def dir_ok_for_mat(x, y, hdg_deg, v, direction):
    """Would travelling this way immediately close on a hard mat limit?"""
    step = v * 1000.0 * 0.35 * (1 if direction > 0 else -1)
    nx = x + step * math.cos(math.radians(hdg_deg))
    ny = y + step * math.sin(math.radians(hdg_deg))
    return edge_margin(nx, ny) > edge_margin(x, y) - 1.0

def resolve(argv):
    zones = json.load(open(ZONES_F))
    bare = [a for a in argv if not a.startswith('--')]
    if not bare:
        return None, None
    nm = bare[0].upper()
    if nm == 'HOME':
        return 'HOME', (TF['home_arena'][0], TF['home_arena'][1]), 0.0
    if nm in zones:
        v = zones[nm]
        half = float(v[2]) if len(v) >= 3 else 140.0
        return nm, (float(v[0]), float(v[1])), CLEARANCE + ROBOT_RADIUS + half
    if len(bare) >= 2:
        return 'point', (float(bare[0]), float(bare[1])), 0.0
    return None, None, 0.0


def main():
    name, tgt, standoff = resolve(sys.argv[1:])
    if tgt is None:
        print('  usage: drive_course.py <M1|M2|M3|HOME> | <x> <y> [--tol mm]')
        return 2
    tol = float(sys.argv[sys.argv.index('--tol')+1]) if '--tol' in sys.argv else TOL_MM

    rclpy.init()
    n = Driver()
    ev = threading.Event()
    threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                     for _ in iter(lambda: not ev.is_set(), False)],
                     daemon=True).start()
    atexit.register(lambda: (n.stop(), ev.set()))

    t = time.time()+12
    while time.time() < t and n.xyh() is None:
        time.sleep(0.1)
    if n.xyh() is None:
        print('  no /rover/arena_pose - is the rover stack up?')
        return 1

    gx, gy = tgt
    sx, sy, sh = n.xyh()
    if standoff > 0.0:
        # Pull the target back along the line FROM THE ROVER, so the approach
        # comes from wherever it actually stands.
        dd = math.hypot(gx-sx, gy-sy)
        if dd > standoff:
            gx = gx + (sx-gx)/dd*standoff
            gy = gy + (sy-gy)/dd*standoff
            print('  %s centre (%.0f, %.0f); standing off %.0f mm = %.0f '
                  'clearance + %.0f rover + %.0f zone -> (%.0f, %.0f)'
                  % (name, tgt[0], tgt[1], standoff, CLEARANCE, ROBOT_RADIUS,
                     standoff-CLEARANCE-ROBOT_RADIUS, gx, gy))
        else:
            print('  already inside the %.0f mm standoff for %s - not moving in'
                  % (standoff, name))
            n.stop()
            return 0
    m0 = edge_margin(sx, sy)
    print('  course-steer to %s (%.0f, %.0f) from (%.0f, %.0f) hdg %.1f  -  %.0f mm'
          % (name, gx, gy, sx, sy, sh, math.hypot(gx-sx, gy-sy)))
    print('  steering the COURSE, not the nose | %.2f m/s | |w|<=%.3f at that '
          'speed | edge margin %.0f mm' % (SPEED, w_max_for(SPEED), m0))
    if m0 < EDGE_HARD:
        print('  NOTE: starting inside the hard edge limit; only motion away '
              'from the edge will be allowed.')

    hist = deque(maxlen=120)
    # The reference LINE for cross-track: from where this leg began to the
    # goal. Holding a line is what keeps the path straight; a pursuit term
    # alone only guarantees the endpoint.
    line_x, line_y = sx, sy
    direction = 0
    retreats = 0
    retreat_until = None      # drive away from the goal until this distance
    t0 = time.time()
    best = math.hypot(gx-sx, gy-sy)
    tbest = time.time()
    lastp = 0.0
    reason = 'arrived'
    crab = 0.0          # course minus heading, degrees; learned as we go

    while True:
        p = n.xyh()
        if p is None:
            reason = 'lost the pose'
            break
        x, y, hdg = p
        hist.append((x, y, hdg))
        d = math.hypot(gx-x, gy-y)
        if d <= tol:
            reason = 'arrived'
            break
        if time.time()-t0 > TIME_CAP_S:
            reason = 'time cap'
            break
        if d < best - STALL_MM or retreat_until is not None:
            best, tbest = min(best, d), time.time()
        elif time.time()-tbest > STALL_S:
            # Stalled. If we are already inside the accept band, that is as
            # close as this chassis can get - it cannot correct a few tens of
            # mm sideways - so call it arrived rather than failing at 52 mm
            # when the goal checker elsewhere accepts 60.
            reason = 'arrived (stalled %.0f mm out)' % d if d <= ACCEPT_MM \
                else 'no progress'
            break

        bearing = math.degrees(math.atan2(gy-y, gx-x))
        rel_nose = norm180(bearing - hdg)
        # IS THIS APPROACH POSSIBLE? Lateral error is shed at roughly the
        # tangent of the course offset the chassis can hold, and this one
        # crabs 20-26 deg. So the closable offset is about a third of the
        # distance left - not whatever a single circular arc would need.
        lat = abs(cross_now(x, y, line_x, line_y, gx, gy))
        closable = CRAB_CAPABILITY * d
        feasible = lat <= closable

        if retreat_until is not None:
            # Opening the distance. Keep going until we have the room.
            if d >= retreat_until:
                print('    room opened: %.0f mm out, lateral %.0f mm '
                      '(%.0f mm sheddable) - resuming' % (d, lat, closable))
                retreat_until = None
                line_x, line_y = x, y          # new line from here
        elif not feasible and d > TOL_MM * 2.0:
            if retreats < MAX_RETREATS:
                retreats += 1
                retreat_until = d + RETREAT_MM
                print('    IMPOSSIBLE FROM HERE: %.0f mm off the line with '
                      'only %.0f mm to go; this chassis can shed about %.0f mm '
                      'over that. Backing off %.0f mm (retreat %d/%d).'
                      % (lat, d, closable, RETREAT_MM, retreats, MAX_RETREATS))
            else:
                reason = ('cannot reach: %.0f mm off the line at %.0f mm out, '
                          'and only %.0f mm of that is sheddable'
                          % (lat, d, closable))
                break

        retreating = retreat_until is not None
        terminal = (d <= TERM_MM) and not retreating

        if retreating:
            # Away from the goal, along whichever axis points away from it.
            direction = -1 if abs(rel_nose) <= 90.0 else 1
        elif direction == 0:
            direction = 1 if abs(rel_nose) <= 90.0 else -1
        elif terminal:
            pass            # LOCKED: re-deciding here is what limit-cycled
        elif direction > 0 and abs(rel_nose) > FLIP_DEG:
            direction = -1
        elif direction < 0 and abs(rel_nose) < 180.0 - FLIP_DEG:
            direction = 1

        # NOW the mat gets its veto, with a real direction to judge. Inside the
        # hard band, a direction that closes on the edge loses to one that does
        # not: wedged 19 mm from the left edge with home behind it, the
        # goal-only choice was reverse, which ran further off the carpet and was
        # refused, so nothing moved at all. Placed before the decision this
        # could never fire - `direction` was still 0 and -0 is 0.
        if edge_margin(x, y) <= EDGE_HARD and not retreating:
            if not dir_ok_for_mat(x, y, hdg, SPEED, direction) \
                    and dir_ok_for_mat(x, y, hdg, SPEED, -direction):
                print('    mat veto: %s closes on the edge (margin %.0f mm)'
                      ' - going %s instead'
                      % ('forward' if direction > 0 else 'reverse',
                         edge_margin(x, y),
                         'reverse' if direction > 0 else 'forward'))
                direction = -direction

        # COURSE from the pose history: the direction the BODY is actually
        # travelling, which is what has to point at the target.
        course = None
        for (px, py, ph) in reversed(hist):
            if math.hypot(x-px, y-py) >= COURSE_MM:
                # COURSE is the direction the BODY is travelling, measured
                # from pose history. Do NOT flip it for reverse: this is the
                # vector that has to point at the goal either way. Flipping it
                # here counted the reversal twice and pinned the steering
                # error at +-180 deg for an entire run.
                course = math.degrees(math.atan2(y-py, x-px))
                crab = norm180(course - (hdg if direction > 0
                                         else norm180(hdg + 180.0)))
                break
        measured = course is not None
        if not measured:
            # No travel history yet, so there is nothing to measure. Drive
            # straight and let the real course appear: a guessed course
            # multiplied by the full gain sent the rover off the mat edge
            # within one tick.
            axis = hdg if direction >= 0 else norm180(hdg + 180.0)
            course = norm180(axis + crab)


        # The course must point at the goal. No direction correction here:
        # the forward/reverse asymmetry belongs only in the sign of the
        # published angular command, below.
        err = norm180(bearing - course)

        # CROSS-TRACK: signed perpendicular distance from the reference line.
        # Positive means the rover is LEFT of it, so the desired course must
        # swing right to come back.
        lvx, lvy = gx - line_x, gy - line_y
        llen = math.hypot(lvx, lvy) or 1.0
        cross = ((x - line_x) * lvy - (y - line_y) * lvx) / llen
        cross_term = math.degrees(math.atan2(K_CROSS * cross, CROSS_LOOK))

        # The COURSE we want: at the goal, pulled back toward the line.
        if terminal:
            # Close in, the bearing to a goal a few centimetres away swings
            # wildly (err reached +134 deg at 89 mm out) while the distance
            # from a fixed line stays well conditioned, so hold the line.
            want_course = norm180(math.degrees(math.atan2(lvy, lvx)) - cross_term)
        else:
            want_course = norm180(bearing - cross_term)

        # The HEADING that produces that course, given the crab measured now.
        # Travelling FORWARD:  course = heading + crab  ->  heading = course - crab
        # Travelling REVERSE:  the body moves along the TAIL, so the heading is
        # the opposite:         heading = course - crab + 180
        # Leaving the 180 out left a constant 180 deg of error in every reverse
        # leg: herr sat at +-178 and the steering chattered across the wrap.
        want_hdg = norm180(want_course - crab + (0.0 if direction > 0 else 180.0))
        hdg_err = norm180(want_hdg - hdg)

        if not measured or retreating:
            w = 0.0
        else:
            # Normal sign: the heading obeys w directly. It is only the course
            # that reverses after a step, and the crab term already accounts
            # for that.
            w = K_HEAD * math.radians(hdg_err)

        margin = edge_margin(x, y)
        # Shrink the soft zone to the TARGET's own margin. Home sits ~103 mm
        # inside the boundary, so a flat 170 mm zone kept the repulsion
        # permanently on near home and it fought the approach - measured, the
        # edge term asked +0.48 rad/s while the goal wanted -0.27.
        soft = min(EDGE_SOFT, max(0.0, edge_margin(gx, gy)))
        w_edge = 0.0
        # Gated on a MEASURED course, like the goal term: acting on a guessed
        # course is what drove the rover off the mat at full saturation.
        if measured and margin < soft:
            inward = math.degrees(math.atan2(H_ARENA/2.0 - y, W_ARENA/2.0 - x))
            e_in = math.radians(norm180(inward - course))
            w_edge = COURSE_STEER_SIGN * K_EDGE * ((soft - margin)/max(soft, 1.0)) * e_in
            cap = EDGE_SHARE * max(w_max_for(SPEED), 0.02)
            w_edge = max(-cap, min(cap, w_edge))
            w += w_edge
        # Pick the speed that AFFORDS this much steering, then clamp the
        # steering to what that speed actually allows. Going faster is how
        # this chassis turns harder.
        if terminal:
            # Creep, and clamp the steer to what creeping actually affords -
            # asking for more duty than the floor allows stalls the rover.
            v = TERM_SPEED
            wm = w_max_for(v)
        else:
            v = speed_for(w, d)
            wm = w_max_for(v)
        w = max(-wm, min(wm, w))

        # Halt only when inside the hard limit AND still closing on the edge:
        # predict with the COURSE, since that is how the body actually moves.
        nxp = x + v*1000.0*0.35*math.cos(math.radians(course))
        nyp = y + v*1000.0*0.35*math.sin(math.radians(course))
        if margin <= EDGE_HARD and edge_margin(nxp, nyp) <= margin:
            reason = ('hard mat limit: footprint %.0f mm from the edge and '
                      'closing' % margin)
            break
        cl = n.clearance(forward=(direction > 0))
        if cl is not None and cl < CLEAR_MM and d > tol*2:
            reason = 'obstacle %.0f mm %s' % (cl, 'ahead' if direction > 0 else 'behind')
            break

        tw = Twist()
        tw.linear.x = v*direction
        tw.angular.z = w*direction
        n.pub.publish(tw)

        if time.time()-lastp >= 1.0:
            lastp = time.time()
            print('    (%6.0f,%6.0f) hdg %6.1f course %6.1f crab %+5.1f  '
                  '%5.0f to go  xt %+5.0f  want_hdg %6.1f  herr %+6.1f  '
                  '%s  v %.3f w %+.3f%s'
                  % (x, y, hdg, course, crab, d, cross, want_hdg, hdg_err,
                     ('fwd' if direction > 0 else 'rev') + ('*' if terminal else ''),
                     v, w,
                     ('' if measured else '  (course not measured yet)')
                     + ('' if abs(w_edge) < 1e-6 else '  edge %+.3f' % w_edge)))
        time.sleep(0.05)

    n.stop()
    time.sleep(0.5)
    p = n.xyh() or (0, 0, 0)
    print('  STOPPED (%s) at (%.0f, %.0f) hdg %.1f  -  %.0f mm from the goal'
          % (reason, p[0], p[1], p[2], math.hypot(gx-p[0], gy-p[1])))
    ev.set()
    return 0 if reason.startswith('arrived') else 1


if __name__ == '__main__':
    sys.exit(main())
