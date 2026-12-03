#!/usr/bin/env python3
"""Get the rover HOME, using only the motions this chassis can actually make.

WHY THIS EXISTS. The return leg failed all day on 2026-10-14 while the outbound
run to M1 worked, and for three separate reasons:

  - goto.py hands any leg over ~500 mm to Nav2. Home is usually BEHIND the
    rover after a marker run, so Nav2's rotation shim tries to turn it round in
    place, and SimpleProgressChecker kills that after 10 s because rotating
    produces no translation. Measured: accepted, then aborted 12.1 s later,
    having moved 0 mm. Every time.
  - goto.py's short-leg bypass is fine but its back-off heuristic drove the
    rover 597 mm the WRONG WAY when the goal sat sideways.
  - nothing checked the corridor before setting off, so a leg would nose into
    an obstacle and stop 23 mm later with no explanation.

So this chains SHORT legs itself and never calls the planner. Each leg is a
straight push with angular.z exactly zero - the one motion that does not stall
the inner wheel - and turns are delegated to `m1 --turn-to`, the scan-confirmed
pivot that has landed inside two degrees on nine consecutive runs.

It also ROUTES ROUND things: if the way it wants to go is blocked it sweeps the
scan for an open bearing, turns there, takes one leg, and re-aims. That is what
the outbound mission does per-plan and what the return never had.

m1.py is NOT touched by any of this.
"""
import json
import math
import os
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped, Twist
from sensor_msgs.msg import LaserScan

TF = json.load(open(os.path.expanduser('~/.fpms_arena_tf.json')))
W_ARENA, H_ARENA = TF['arena_mm']
HOME = TF['home_arena']
HOME_HDG = float(TF.get('home_heading_deg', 90.0))
LASER_YAW = float(TF.get('laser_yaw_deg', 0.0))

# How far forward of the SCANNER the body's front edge is. A return closer
# than this is beside the rover, not in front of it.
FRONT_MM = 150.0
# THE ROVER DOES NOT GO WHERE IT POINTS. Measured 2026-10-14 with
# scripts/crab_test.py, driving straight with angular.z exactly zero, on a
# freshly anchored frame:
#     forward 477 mm: nose 90.0 -> 83.9, course 74.4, crab -12.5 deg
#     reverse 457 mm: nose 83.9 -> 88.3, course 74.9, crab -11.2 deg
#     same both ways -> GEOMETRY -11.8 deg;  flips with direction -> trim -0.7
# It travels 11.8 deg to the RIGHT of its nose, and that is a property of the
# chassis, not of the trim - the trim component is now almost nil.
#
# Nothing in the mission ever corrected for it: the pivot aimed the NOSE at the
# target, so every drive set off 11.8 deg right of where it needed to go and
# then spent its small steering authority clawing back. That is the "it didn't
# drift left enough" the operator reported on run after run.
#
# So aim the nose CRAB_DEG to the left of the course wanted. An earlier figure
# of -1.3 deg from this same tool is withdrawn: it was taken while the arena
# frame was 2.8 m out and slam's map had drifted, so the pose it measured
# against was meaningless.
CRAB_DEG = 11.8
ROVER_R = 145.0
MAT_KEEP = ROVER_R + 25.0
# SAME SPEED AS THE MISSION, and for the same reason: drive_node sets
# inner = b*(1-split), and at v 0.13 the base is only 15 pwm so any steering
# drops the inner wheels under the 9 pwm floor and they stall. At 0.22 there is
# duty to spare and the rover can actually turn while it drives.
V_FWD = 0.22
# CURVE INTO HOME, do not drive straight at it and pivot when you arrive.
# Straight legs put the rover beside HOME and then needed a 60-90 deg pivot to
# fix it - and a pivot MOVES the rover, so the correction threw away the
# approach. Steering all the way in means it arrives already pointing the right
# way. The gain is higher than the mission's 0.28 because the operator asked
# for more curve and the legs here are shorter, so the error has less distance
# to decay over; the cap is the same 0.28 that keeps the inner wheels alive.
# TURN IN HARDER. 0.50 left the rover arriving alongside HOME instead of on it.
# W_HOME_MAX is what protects the inner wheels, so raising the gain is safe -
# it only means the cap is reached sooner and the curve is held for longer.
KP_HOME = 0.85
# REAL-TIME AVOIDANCE. Until now a leg only ever STOPPED when something entered
# the corridor - open_bearing ran once before the leg and never again - so the
# rover could not steer around anything that appeared on the way. These shape a
# repulsion field instead: every return inside AVOID_LOOK and AVOID_WIDE pushes
# the steering away from the side it sits on, strongest when it is close and
# dead ahead, fading to nothing at the edges. Added to the pull toward HOME it
# produces a smooth swerve rather than a halt.
AVOID_LOOK = 850.0      # mm ahead that an obstacle begins to matter
# 260, was 360. The body is 290 mm wide, so 185 mm either side plus a little
# is what can really be struck; 360 made the rover swerve for things it would
# pass with room, and those pushes saturated and fought the pull toward HOME.
AVOID_WIDE = 260.0      # mm either side of the path it must be within
KP_AVOID = 0.55         # rad/s of steering at full push
# Inside this, an obstacle counts as DEAD AHEAD and the side to pass it is
# decided by free space rather than by the sign of its offset.
CENTRED_MM = 70.0
W_HOME_MAX = 0.28
# ONE PUSH, NOT A DOZEN HOPS. 380 mm was sized when the rover drifted about
# 9 deg per 400 mm and a long straight leg would arc away before it arrived.
# side_trim is now measured (0.9617) and that drift is gone, so the short hops
# were solving a problem that no longer exists - they just made the return look
# like a dozen stops. 1100 mm covers a typical return from a marker in one leg,
# and the re-aim still fires if the bearing really does slip past AIM_TOL.
LEG_MM = 1100.0
AIM_TOL = 7.0           # re-aim if the heading is off by more than this
# A PIVOT MOVES THE ROVER, so pivoting when nearly home does more harm than the
# aim it corrects. Measured 2026-10-14: the first leg brought it 1154 -> 214 mm
# from HOME in ONE push, then a 62 deg re-aim at that range threw it back out
# to 352 mm and it never recovered. Inside CLOSE_MM the re-aim is skipped and
# it simply drives the distance that is left.
# Keep steering closer in. At 330 mm it stopped correcting while still 100+ mm
# to one side, which is the "not perfectly in the middle" that was reported.
# 330, raised from 220. The endgame band was too narrow to catch the
# tweaking: measured, the rover took full legs at 257 mm and 231 mm from HOME
# - both OUTSIDE 220 - so the "stop fiddling" rule never fired and it spent
# six legs shuffling. At this range every pivot moves the rover as far as the
# error being corrected, so a full leg cannot win.
CLOSE_MM = 330.0
# Inside the endgame the obstacle field is TURNED OFF. The push was saturated
# at -0.28 for leg after leg, hard against something beside the rover, while
# the course error sat at +19: near HOME it is reacting to the furniture
# around the start square rather than to anything it could hit, and it was
# fighting the pull toward HOME and winning. The stop guard still protects the
# rover; only the steering nudge goes quiet.
ENDGAME_NO_PUSH = True
# 70 mm was tighter than the rover's own pivot drift. It is 290 mm wide; this
# near HOME is home, and RESET POSE re-anchors whatever is left over.
ARRIVE = 90.0
# How square is square, and how many attempts it gets. Three is plenty for a
# scale error, because each pass asks only for what is LEFT, so the error
# shrinks geometrically instead of repeating.
SQUARE_OK = 4.0
SQUARE_TRIES = 3
# STOP THIS MUCH SHORT. Measured by the operator 2026-10-14: the return drove
# PERFECTLY and then finished about 200 mm too far back - it carries past the
# point where the pose says to stop. Some of that is the rover coasting after
# the wheels are cut, some is the frame reading short of where the body really
# is; either way it is a repeatable 200 mm and the honest fix is to ask for
# 200 mm less rather than to argue with it.
OVERSHOOT_MM = 200.0
# GO THIS MUCH FURTHER BACK BEFORE TURNING. Operator's call, 2026-10-15. The
# squaring pivot at the end does not rotate in place - it drags the rover
# FORWARD along its own axis, so arriving exactly on HOME and then squaring
# leaves it short. Reversing past HOME by this much first means the pivot's
# own drag carries it onto the mark instead of off it.
EXTRA_BACK_MM = 100.0
STOP_AHEAD = ROVER_R + 95.0     # 240 mm, same as the mission
NEED_ROOM = 420.0       # a direction counts as open above this
MAX_LEGS = 16
# How much further over a keep-line the rover may go before a leg is abandoned.
# It is a planning cushion measured to the FOOTPRINT edge, not a cliff.
MAT_GIVE = 60.0
QBE = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                 history=HistoryPolicy.KEEP_LAST)
M1 = os.path.expanduser('~/m1')


def wrap(d):
    return (d + 540.0) % 360.0 - 180.0


class Nav(Node):
    def __init__(self):
        super().__init__('go_home')
        self.ap = None
        self.scan = None
        self.said = 0.0
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 lambda m: setattr(self, 'ap', m), QBE)
        self.create_subscription(LaserScan, '/scan_fixed',
                                 lambda m: setattr(self, 'scan', m), QBE)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def pose(self):
        if self.ap is None:
            return None
        p, o = self.ap.pose.position, self.ap.pose.orientation
        return (p.x, p.y, math.degrees(math.atan2(
            2.0*(o.w*o.z + o.x*o.y), 1.0 - 2.0*(o.y*o.y + o.z*o.z))))

    def scan_path(self, sign):
        """Look along the path: what blocks it, and which way to lean.

        -> (blocked_mm or None, push) where push is a steering term in rad/s,
        positive to steer left of travel.

        Lateral position is measured RELATIVE TO TRAVEL, not to the nose:
        reversing, an object on the body's left lies to the right of where the
        rover is going, so lat_t = sign*lat. Getting that wrong would make it
        swerve INTO things on the way home.

        Only something close AND within the body width counts as blocking; the
        rest is steered around. The old test called anything inside the
        corridor a blockage and stopped dead.
        """
        sc = self.scan
        if sc is None:
            return None, 0.0
        lo = max(sc.range_min, 0.17)
        blocked, worst, dom_lat = None, 0.0, 0.0
        # free space to each side, to settle a dead-centre obstacle
        room_l, room_r = AVOID_LOOK, AVOID_LOOK
        for k, r in enumerate(sc.ranges):
            if not (math.isfinite(r) and lo < r < sc.range_max):
                continue
            a = sc.angle_min + k*sc.angle_increment
            mm = r*1000.0
            f = sign*mm*math.cos(a)
            lat_t = sign*mm*math.sin(a)
            if f <= FRONT_MM or f > AVOID_LOOK*1.6:
                continue
            # how much room is there either side of the path, a little wider
            # than the avoidance band so the comparison means something
            if abs(lat_t) < AVOID_WIDE*2.0:
                if lat_t >= 0.0:
                    room_l = min(room_l, f) if abs(lat_t) > ROVER_R else room_l
                else:
                    room_r = min(room_r, f) if abs(lat_t) > ROVER_R else room_r
            if f > AVOID_LOOK or abs(lat_t) > AVOID_WIDE:
                continue
            if f < STOP_AHEAD and abs(lat_t) < ROVER_R:
                blocked = f if blocked is None else min(blocked, f)
            # closer and more central pushes harder
            push = ((AVOID_LOOK - f)/AVOID_LOOK) * (1.0 - abs(lat_t)/AVOID_WIDE)
            if push > worst:
                worst = push
                dom_lat = lat_t
        if worst <= 0.0:
            return blocked, 0.0
        # WHICH WAY ROUND. Normally: away from the side it sits on. But an
        # obstacle DEAD AHEAD has no side - the field has no gradient there and
        # the choice was being made by the sign of a rounding error. Measured
        # 2026-10-14, the dominant obstacle sat at lat +0 mm and the avoider
        # picked arbitrarily, which is precisely the case where picking wrong
        # drives into it. Inside CENTRED_MM the tie is settled by which side
        # actually has more room.
        if abs(dom_lat) < CENTRED_MM:
            side = 1.0 if room_l >= room_r else -1.0
        else:
            side = -1.0 if dom_lat > 0.0 else 1.0
        return blocked, side*worst*KP_AVOID

    def stop(self):
        z = Twist()
        for _ in range(16):
            self.pub.publish(z)
            time.sleep(0.02)

    def corridor(self, sign=1.0, turn=0.0):
        """Clear distance in the corridor the BODY would sweep.

        turn is a heading offset in degrees, so one scan can be asked "what if
        I turned 30 deg first". range_min is enforced: a sub-minimum return is
        not a real obstacle, and counting one would stop the rover dead.
        """
        sc = self.scan
        if sc is None:
            return None
        lo = max(sc.range_min, 0.17)
        off = math.radians(LASER_YAW) - math.radians(turn)
        best = 1e9
        for k, r in enumerate(sc.ranges):
            if not (math.isfinite(r) and lo < r < sc.range_max):
                continue
            a = sc.angle_min + k*sc.angle_increment + off
            mm = r*1000.0
            # A RETURN AT THE SHOULDER IS NOT IN THE PATH. The scanner sits
            # inboard of the front bumper, so a return only a few centimetres
            # FORWARD of it is level with the body rather than ahead of it -
            # the rover slides past such a thing, it cannot drive into it.
            # Measured 2026-10-14, the mission refused to move with this in
            # the corridor:
            #     fwd   93  lat -184  range  206 mm   <- stopping it
            #     fwd 1470  lat +175  range 1480 mm   <- the real view ahead
            # an object 39 mm clear of the 145 mm body and already level with
            # it, against 1.47 m of empty mat straight ahead. The corridor is
            # +-185 mm so it scraped in and halted everything.
            #
            # Anything genuinely in the way is caught long before it gets this
            # close: STOP_AHEAD is 240 mm, more than twice this distance.
            f, lat = sign*mm*math.cos(a), mm*math.sin(a)
            if f > FRONT_MM and abs(lat) < ROVER_R + 40.0:
                best = min(best, f)
        return None if best > 1e8 else best

    def inset(self, x, y):
        """How far INSIDE the mat keep-lines the rover is, in mm.

        Negative means over a line. A boolean on_mat() could only ever say
        "no" and stop, which strands the rover exactly when it most needs to
        move: parked 19 mm past the right-hand keep-line after a run, the
        return leg refused to start at all. A signed number lets the caller
        ask the question that matters - is this getting better or worse.
        """
        return min(x - MAT_KEEP, W_ARENA - MAT_KEEP - x,
                   y - MAT_KEEP, H_ARENA - MAT_KEEP - y)

    def turn_to(self, hdg):
        """Delegate to the mission's pivot - one implementation, proven."""
        print('      turning to %.0f deg' % hdg)
        env = dict(os.environ, FPMS_WHEELS_HELD='1')
        r = subprocess.run(
            ['bash', '-lc',
             'source /opt/ros/humble/setup.bash && '
             'source ~/ros2_ws/install/setup.bash && export ROS_DOMAIN_ID=21 && '
             'python3 %s --turn-to %.1f --go' % (M1, hdg)],
            capture_output=True, text=True, timeout=180, env=env)
        for line in (r.stdout or '').splitlines():
            if 'CHECK turn' in line or 'TURN NOT' in line:
                print('    ' + line.strip())
        return r.returncode == 0

    def leg(self, mm, sign, gx=None, gy=None):
        """One push, CURVING toward (gx, gy) as it goes.

        The error is measured against the COURSE - the direction the rover is
        really travelling, from its own position history - not against the
        nose, so the same sign works forwards and backwards: in reverse the
        course is simply the heading plus 180 and its angle still rises with
        +w. Only the fallback used before there is enough history needs to know
        which way round it is.
        """
        p0 = self.pose()
        in0 = self.inset(p0[0], p0[1])
        hist = []
        tw = Twist()
        tw.linear.x = sign*V_FWD
        tw.angular.z = 0.0
        t0 = time.time()
        while time.time() - t0 < mm/(V_FWD*1000.0) + 5.0:
            q = self.pose()
            if q is None:
                self.stop()
                return False, 'lost the pose'
            gone = math.hypot(q[0]-p0[0], q[1]-p0[1])
            if gone >= mm:
                break
            # LET IT DRIVE ITSELF BACK ON. Only refuse when it is going
            # FURTHER out than it started - otherwise the one move that
            # recovers a rover parked over the line is the move that is
            # blocked. MAT_GIVE of slack absorbs pose noise.
            ins = self.inset(q[0], q[1])
            if ins < 0 and ins < in0 - MAT_GIVE:
                self.stop()
                return False, ('leaving the mat: %+.0f mm inside, started %+.0f'
                               % (ins, in0))
            blocked, push = self.scan_path(sign)
            if ENDGAME_NO_PUSH and getattr(self, 'endgame', False):
                push = 0.0
            if blocked is not None:
                self.stop()
                return False, ('blocked %.0f mm %s'
                               % (blocked, 'behind' if sign < 0 else 'ahead'))
            if gx is not None:
                hist.append((q[0], q[1]))
                if len(hist) > 20:
                    hist.pop(0)
                course = None
                if len(hist) >= 6:
                    dx, dy = hist[-1][0]-hist[0][0], hist[-1][1]-hist[0][1]
                    if math.hypot(dx, dy) > 60:
                        course = math.degrees(math.atan2(dy, dx))
                        if sign < 0:
                            course = wrap(course + 180.0)
                nose = q[2]
                err = wrap(math.degrees(math.atan2(gy-q[1], gx-q[0]))
                           - (180.0 if sign < 0 else 0.0)
                           - (course if course is not None else nose))
                # pull toward HOME, plus the push away from obstacles
                w = KP_HOME*math.radians(err) + push
                tw.angular.z = max(-W_HOME_MAX, min(W_HOME_MAX, w))
                if push != 0.0 and time.time() - self.said > 1.5:
                    self.said = time.time()
                    print('        steering %s round something (push %+.2f, '
                          'course err %+.0f)'
                          % ('left' if push > 0 else 'right', push, err))
            self.pub.publish(tw)
            time.sleep(0.05)
        self.stop()
        time.sleep(0.4)
        q = self.pose() or p0
        moved = math.hypot(q[0]-p0[0], q[1]-p0[1])
        # A LEG THAT MOVED NOTHING IS NOT A LEG THAT SUCCEEDED. The loop above
        # also ends on its own timeout, and this used to report success either
        # way - so a rover that could not move span through twelve identical
        # legs, 365 mm from home, saying nothing was wrong. Measured
        # 2026-10-14: legs 5 to 16 all at (400, 635).
        if moved < 60.0:
            return False, 'no progress: moved %.0f mm of %.0f' % (moved, mm)
        return True, 'moved %.0f mm' % moved

    def open_bearing(self, sign):
        """Sweep for a direction with room, nearest to straight on."""
        best = None
        for off in (0, -20, 20, -35, 35, -50, 50, -65, 65, -80, 80):
            c = self.corridor(sign, turn=off)
            room = 1e9 if c is None else c
            if room >= NEED_ROOM and (best is None or abs(off) < abs(best[0])):
                best = (off, room)
        return best


# ONE COMMANDER AT A TIME. Two things publishing /cmd_vel do not take turns -
# they fight, and the rover twitches on the spot. Seen 2026-10-14: an
# interrupted run kept going on the rover (killing the ssh does NOT kill the
# remote process), a second mission was started on top of it, and /cmd_vel had
# FOUR publishers at 18.9 Hz while drive_node ratcheted the duty 20 -> 35
# "to break stiction". The rover was being told two different things 19 times a
# second.
#
# flock is held for the life of the process and released by the kernel however
# it dies - kill -9 included - so a crashed mission cannot leave the lock
# stuck. The holder's pid is written inside, so the refusal can name it.
def _claim_the_wheels():
    import fcntl
    # A CHILD INHERITS ITS PARENT'S CLAIM. go_home drives the legs itself and
    # delegates each turn to `m1 --turn-to`, so the two are one commander, not
    # two - and without this the parent's own lock would lock out its child.
    if os.environ.get('FPMS_WHEELS_HELD') == '1':
        return None
    path = '/tmp/fpms_commander.lock'
    f = open(path, 'a+')
    try:
        fcntl.flock(f.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        f.seek(0)
        who = f.read().strip() or 'unknown'
        print('  ANOTHER COMMANDER IS DRIVING (%s).' % who)
        print('  Two publishers on /cmd_vel fight and the rover twitches, so '
              'this one will not start.')
        print('  Stop it first:  ~/estop     then retry.')
        raise SystemExit(4)
    f.seek(0)
    f.truncate()
    f.write('pid %d: %s\n' % (os.getpid(), ' '.join(sys.argv)))
    f.flush()
    return f          # kept open deliberately: closing would free the lock


_WHEEL_LOCK = _claim_the_wheels()


def main():
    rclpy.init()
    n = Nav()
    ev = threading.Event()
    threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                     for _ in iter(lambda: not ev.is_set(), False)],
                     daemon=True).start()
    t = time.time()+20
    while time.time() < t and (n.pose() is None or n.scan is None):
        time.sleep(0.1)
    if n.pose() is None or n.scan is None:
        print('  need /rover/arena_pose and /scan_fixed')
        return 1

    go = '--go' in sys.argv
    q = n.pose()
    print('  GO HOME: from (%.0f, %.0f) hdg %.1f to HOME (%.0f, %.0f)'
          % (q[0], q[1], q[2], HOME[0], HOME[1]))
    print('    %.0f mm away, corridor ahead %s / behind %s'
          % (math.hypot(HOME[0]-q[0], HOME[1]-q[1]),
             '%.0f' % (n.corridor(1.0) or 0) if n.corridor(1.0) else 'clear',
             '%.0f' % (n.corridor(-1.0) or 0) if n.corridor(-1.0) else 'clear'))
    if not go:
        print('    (DRY RUN - nothing moved. add --go)')
        ev.set()
        return 0

    stuck = 0
    close_tries = 0
    n.endgame = False
    for i in range(MAX_LEGS):
        q = n.pose()
        if q is None:
            print('  lost the pose')
            break
        dist = math.hypot(HOME[0]-q[0], HOME[1]-q[1])
        if dist <= ARRIVE:
            break
        # ENDGAME: STOP FIDDLING. Once inside CLOSE_MM the rover is a
        # couple of body-lengths from HOME, every pivot moves it, and each
        # correction is as large as the error being corrected. Measured
        # 2026-10-14: after one good 1163 mm leg it sat 372 mm out, then spent
        # SEVEN more legs turning and shuffling 70 mm at a time and ended up
        # off the mat at x -109, 257 mm from HOME and worse than when it
        # started. Two quiet attempts, then stop and report the distance - a
        # RESET POSE absorbs what is left.
        if dist <= CLOSE_MM:
            close_tries += 1
            n.endgame = True
            if close_tries > 2:
                print('      close enough: %.0f mm from HOME after %d tries, '
                      'not shuffling further' % (dist, close_tries-1))
                break
        brg = math.degrees(math.atan2(HOME[1]-q[1], HOME[0]-q[0]))
        rel = wrap(brg - q[2])
        # Travel whichever way needs the smaller turn. Reversing is not a last
        # resort on this chassis - turning round is.
        sign = 1.0 if abs(rel) <= 90.0 else -1.0
        # Same crab correction as the mission: aim the nose off the course
        # by CRAB_DEG, forwards or in reverse.
        want = wrap((brg if sign > 0 else brg + 180.0) + CRAB_DEG)
        print('    leg %2d: (%6.0f,%6.0f) %5.0f mm to go, %s, %+.0f deg to turn'
              % (i+1, q[0], q[1], dist,
                 'forward' if sign > 0 else 'reverse', wrap(want - q[2])))
        if abs(wrap(want - q[2])) > AIM_TOL and dist > CLOSE_MM:
            n.turn_to(want)
            q = n.pose() or q
            dist = math.hypot(HOME[0]-q[0], HOME[1]-q[1])
            if dist <= ARRIVE:
                break
        room = n.corridor(sign)
        if room is not None and room < STOP_AHEAD + 120.0:
            # BLOCKED. Go round it rather than stop: this is the thing the
            # return never had, and it is why a single object 146 mm away
            # stranded the rover 963 mm from home.
            alt = n.open_bearing(sign)
            if alt is None:
                print('      boxed in - no direction with %.0f mm of room'
                      % NEED_ROOM)
                break
            print('      blocked at %.0f mm; going round via %+d deg (%.0f mm clear)'
                  % (room, alt[0], alt[1]))
            n.turn_to(wrap(q[2] + alt[0]))
            ok, why = n.leg(LEG_MM, sign, HOME[0], HOME[1])
            print('      %s' % why)
            continue
        # COASTING SCALES WITH THE RUN. A long leg builds speed and carries
        # ~200 mm past where the pose said to stop; a short nudge barely
        # coasts at all, so subtracting the full 200 from it would stop the
        # rover before it started. Scale the allowance with the distance.
        want_mm = dist - ARRIVE*0.5 - min(OVERSHOOT_MM, dist*0.25)
        # reversing home: go the extra distance, so the squaring drag lands it
        if sign < 0:
            want_mm += EXTRA_BACK_MM
        ok, why = n.leg(min(LEG_MM, max(80.0, want_mm)), sign,
                        HOME[0], HOME[1])
        print('      %s' % why)
        if not ok:
            stuck += 1
            # Twice in a row means it is not going to free itself by trying
            # again - say so rather than spin out the leg budget.
            if stuck >= 2:
                print('      STOPPING: two legs in a row made no progress')
                break
        else:
            stuck = 0

    q = n.pose() or (0, 0, 0)
    d = math.hypot(HOME[0]-q[0], HOME[1]-q[1])
    print('  at (%.0f, %.0f) hdg %.1f  -  %.0f mm from HOME' % (q[0], q[1], q[2], d))
    if d <= ARRIVE and abs(wrap(HOME_HDG - q[2])) > 4.0:
        print('  --- squaring up on %.0f deg ---' % HOME_HDG)
        # SQUARE UP UNTIL IT IS SQUARE, not once. One pivot overshoots badly
        # on a large angle - measured, asked for +72.5 deg and turned +107.7,
        # finishing 23 deg off 90 - because the gyro that closes each burst
        # has a scale error of tens of percent. Re-reading the SETTLED slam
        # heading between attempts and going again turns that scale error into
        # a couple of degrees, since each attempt asks only for what is left.
        for attempt in range(SQUARE_TRIES):
            q = n.pose() or q
            off = wrap(HOME_HDG - q[2])
            if abs(off) <= SQUARE_OK:
                print('    %.1f deg off - square enough' % abs(off))
                break
            if attempt:
                print('    still %+.1f off - going again (%d of %d)'
                      % (off, attempt + 1, SQUARE_TRIES))
            n.turn_to(HOME_HDG)
        q = n.pose() or q
        print('  now (%.0f, %.0f) hdg %.1f  (%+.1f off %.0f)'
              % (q[0], q[1], q[2], wrap(HOME_HDG - q[2]), HOME_HDG))
    n.stop()
    ev.set()
    time.sleep(0.2)
    return 0 if d <= ARRIVE else 1


if __name__ == '__main__':
    rc = main()
    # os._exit, not sys.exit. rclpy's executor thread tears down after the
    # interpreter starts exiting and the C++ side prints "terminate called
    # without an active exception", which turns a SUCCESSFUL run into exit 134
    # - and the full mission then reports a failure that did not happen.
    # Everything that matters is already flushed and the motors are stopped.
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(rc)
