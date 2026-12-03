#!/usr/bin/env python3
"""Go to any arena coordinate, or any named zone, from anywhere on the mat.

    goto.py M3              a named zone from ~/.fpms_zones.json
    goto.py HOME            the home corner
    goto.py 650 1200        an arbitrary arena coordinate, in millimetres
    goto.py M3 --standoff 0 drive to the zone itself, not 300 mm short

HOW THIS DIFFERS from everything driven before it. Earlier runs followed a
path OPEN LOOP: drive straight, measure once, hope. Heading error accumulated
with distance. This hands the goal to Nav2, which plans a path, FOLLOWS it
with Regulated Pure Pursuit re-aiming every cycle from the live pose, and
re-plans at 1 Hz. Drift is corrected continuously instead of accumulating,
and the rover can start from anywhere - it does not need to be at home.

The arena frame is millimetres with y away from the rovers; Nav2 works in
map-frame metres. The conversion is the same ~/.fpms_arena_tf.json the mask
and the planner use, so all three agree by construction.
"""
import json, math, os, sys, threading, time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from nav2_msgs.action import NavigateToPose, ComputePathToPose, FollowPath
from fpms_rover1_msgs.action import DriveDistance
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import LaserScan
import atexit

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


TF = json.load(open(os.path.expanduser('~/.fpms_arena_tf.json')))
ZONES = {k: v for k, v in json.load(
    open(os.path.expanduser('~/.fpms_zones.json'))).items() if not k.startswith('_')}
HOME = TF['home_arena']
dx, dy = TF['dx_mm'], TF['dy_mm']
th = math.radians(TF['theta_deg'])
W, H = TF['arena_mm']
M = TF.get('margin_mm', 0.0)
c, s = math.cos(th), math.sin(th)
ci, si = math.cos(-th), math.sin(-th)
# A STANDOFF IS A GAP BETWEEN SURFACES. Measuring it centre-to-centre and
# ignoring the two radii is how the rover drove into M3: it stopped 273 mm
# from the centre, its own footprint is 120 mm, so its edge sat 153 mm from
# the centre of a box whose half-width is 90-135 mm.
ROBOT_RADIUS = 145.0     # rover is 290 mm wide, MEASURED 2026-10-12.
#                          Was 120, i.e. 25 mm narrower than reality.
ZONE_RADIUS_DEFAULT = 140.0   # only for a zone with no measured width
# Which side of the zone to park on. The standoff point used to sit on the
# rover->zone line; from home that line runs up the LEFT of the mat, M3's
# side, so the rover set off inwards and reached M1 from the inside. 'right'
# puts it at +x of the zone so the path bows OUT instead of cutting in.
# M1 is approached STRAIGHT ON, not from its right. The right-hand point
# threads the M1/M2 gap: 604 mm centre-to-centre minus half-widths 73 and
# 114 leaves 417 mm of free space, and the rover is 290 mm wide - 63 mm per
# side. It stopped 420 mm short on the old, too-narrow 240 mm model and will
# refuse outright now the real width is in the costmap. Straight on plans
# with 0 reversals, exactly like M3. Restore 'right' only if M2 is moved to
# open that gap - the operator wanted the right-hand line for room to swing
# left around an obstacle, and that intent still stands.
APPROACH_SIDE = {}
CLEARANCE = 100.0        # the gap we want in FRONT of the rover
# 120 mm, down from 300. ZONE_RADIUS 140 is an UPPER bound on the box
# half-width (widest measured 268 mm), and xy_goal_tolerance is 60 mm,
# so the worst case still leaves ~60 mm of air. It hit the box once at
# an effective -20 mm; do not reduce this further without re-measuring
# the box, because the tolerance eats the margin.
# STANDOFF is per zone now: see zone_standoff().


def to_map(ax, ay):
    return (c*ax - s*ay + dx, s*ax + c*ay + dy)


def to_arena(mx, my):
    ux, uy = mx-dx, my-dy
    return ci*ux - si*uy, si*ux + ci*uy


def zone_half_width(name):
    """The zone's MEASURED half-width, or the worst-case default."""
    v = ZONES.get(name)
    if isinstance(v, (list, tuple)) and len(v) >= 3:
        try:
            return float(v[2])
        except (TypeError, ValueError):
            pass
    return ZONE_RADIUS_DEFAULT


def zone_standoff(name):
    """A standoff is a gap between SURFACES, so both radii count."""
    return CLEARANCE + ROBOT_RADIUS + zone_half_width(name)


def standoff_point(name, zx, zy, rx, ry, off):
    """Where to park: on the zone's chosen side, not just on the rover line."""
    side = APPROACH_SIDE.get(name, 'rover')
    if side == 'right':
        return zx + off, zy
    if side == 'left':
        return zx - off, zy
    d = math.hypot(rx - zx, ry - zy)
    if d < 1.0:
        return zx, zy
    return zx + (rx - zx) / d * off, zy + (ry - zy) / d * off

def stop_wheels(node):
    """Zero the wheels. A cancelled goal does NOT do this by itself."""
    from geometry_msgs.msg import Twist
    pub = node.create_publisher(Twist, '/cmd_vel', 10)
    z = Twist()
    for _ in range(12):
        pub.publish(z)
        time.sleep(0.03)


def cancel_and_stop(node, handle, why):
    """Cancel, WAIT for it to land, then stop the wheels."""
    print('  %s - cancelling' % why)
    try:
        fut = handle.cancel_goal_async()
        t = time.time()
        while not fut.done() and time.time() - t < 5.0:
            time.sleep(0.05)
        print('  cancel %s' % ('acknowledged' if fut.done() else 'NOT acknowledged in 5 s'))
    except Exception as e:
        print('  cancel raised: %s' % e)
    stop_wheels(node)
    print('  wheels zeroed')


# A SHORT LEG MUST NOT GO THROUGH THE CAR-LIKE PLANNER. Measured from 420 mm
# away from home, Smac Hybrid produced a 4562 mm path with ELEVEN reversals
# (and 6 even at a 0.90 m radius). RPP dithers at every cusp, which is the
# "tweaking": the rover drove north twice while home lay south of it. The
# planner assumes a car that can only turn by arcing, and this chassis needs
# a 1.67 m radius at its working speed - on a 1.3 m wide mat such a car
# cannot turn round, so it shuffles. The rover crabs; it should just reverse.
SHORT_LEG_MM = 700.0     # below this, do not ask the planner
MAT_MARGIN_MM = 60.0     # keep the FOOTPRINT this far inside the carpet
ALIGN_DEG = 35.0         # within this of ahead/behind, drive straight
BACKOFF_MM = 1000.0     # offset goal: open the gap to this, then decide again
MAX_SHORT_MOVES = 3     # decide/move/re-decide, rather than one shot


def rel_bearing(hdg_deg, fx, fy, tx, ty):
    """Bearing to the target relative to where the nose points, -180..180."""
    b = math.degrees(math.atan2(ty - fy, tx - fx))
    return (b - hdg_deg + 540.0) % 360.0 - 180.0


def short_leg_plan(hdg_deg, fx, fy, tx, ty):
    """(kind, mm) for a short leg: 'fwd', 'rev', 'backoff', or None."""
    d = math.hypot(tx - fx, ty - fy)
    if d > SHORT_LEG_MM:
        return None, 0.0
    rel = rel_bearing(hdg_deg, fx, fy, tx, ty)
    if abs(rel) <= ALIGN_DEG:
        return 'fwd', d * math.cos(math.radians(rel))
    if abs(abs(rel) - 180.0) <= ALIGN_DEG:
        return 'rev', -d * abs(math.cos(math.radians(rel)))
    # Off to the side. The rover cannot fix a short lateral error - its
    # tightest arc barely moves it sideways over a few hundred mm - so open
    # the distance first.
    #
    # Moving t mm along the nose does NOT change the gap by t: it changes
    # vectorially. Solve for the t that reaches BACKOFF_MM, which is why a
    # 707 mm back-off once left the goal 660 mm away instead of 850.
    #   |goal - (pos + t*nose)| = BACKOFF_MM
    #   t^2 - 2*t*d*cos(rel) + d^2 - BACKOFF^2 = 0
    c = d * math.cos(math.radians(rel))
    disc = c*c - (d*d - BACKOFF_MM*BACKOFF_MM)
    t = (c + math.sqrt(disc)) if disc > 0 else BACKOFF_MM
    # Go the way that points AWAY from the goal, so we gain room.
    return 'backoff', (-t if abs(rel) < 90.0 else t)


args = [a for a in sys.argv[1:] if not a.startswith('--')]
standoff = None            # per zone; resolved once the name is known
if '--standoff' in sys.argv:
    standoff = float(sys.argv[sys.argv.index('--standoff')+1])
if not args:
    print('  usage: goto.py <M1|M2|M3|HOME> | <x_mm> <y_mm>')
    sys.exit(1)

name = args[0].upper()
if name == 'HOME':
    tgt, standoff = (HOME[0], HOME[1]), 0.0
elif name in ZONES:
    tgt = (float(ZONES[name][0]), float(ZONES[name][1]))
    if standoff is None:
        standoff = zone_standoff(name)
elif len(args) >= 2:
    tgt, name = (float(args[0]), float(args[1])), 'point'
    standoff = 0.0
else:
    print('  unknown target %r; known zones: %s' % (name, sorted(ZONES)))
    sys.exit(1)

if standoff is None:
    standoff = 0.0

if not (-M-200 <= tgt[0] <= W+M+200 and -M-200 <= tgt[1] <= H+M+200):
    print('  %s at (%.0f, %.0f) is nowhere near the %.0f x %.0f mat'
          % (name, tgt[0], tgt[1], W, H))
    sys.exit(2)




class G(Node):
    def __init__(self):
        super().__init__('goto')
        self.ac = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        # Short legs go straight to drive_node, bypassing the car-like
        # planner that turns a 420 mm hop into an 11-cusp shuffle.
        self.dd = ActionClient(self, DriveDistance, 'drive_distance')
        self.p = None
        self.create_subscription(PoseStamped, '/rover/arena_pose',
                                 lambda m: setattr(self, 'p', m), 10)

    def xy(self):
        if self.p is None:
            return None
        a = self.p.pose.position
        return (a.x, a.y)

    def heading(self):
        """Arena heading in radians, or None."""
        if self.p is None:
            return None
        o = self.p.pose.orientation
        return math.atan2(2.0*(o.w*o.z + o.x*o.y), 1.0 - 2.0*(o.y*o.y + o.z*o.z))



def mat_limited_distance(hdg_deg, fx, fy, mm):
    """Clamp a straight move so the whole FOOTPRINT stays on the mat.

    drive_distance_leg originally had no arena check at all - only the LiDAR
    clearance inside the action - and drove the rover to (51, 143), wheels
    over the edge. The footprint radius, not the centre, is what has to fit.
    """
    keep = ROBOT_RADIUS + MAT_MARGIN_MM
    lo_x, hi_x = keep, W - keep
    lo_y, hi_y = keep, H - keep
    cx, cy = math.cos(math.radians(hdg_deg)), math.sin(math.radians(hdg_deg))
    sgn = 1.0 if mm >= 0 else -1.0

    def inside(t):
        return (lo_x <= fx + sgn * t * cx <= hi_x
                and lo_y <= fy + sgn * t * cy <= hi_y)

    # Walk the move out and keep the LONGEST prefix that ENDS inside the box.
    # Taking the longest safe prefix rather than stopping at the first step
    # outside is what lets a rover already off the mat drive back onto it -
    # it was stranded at (51, 143) otherwise - while a rover on the mat still
    # gets clamped before it leaves.
    step = 10.0
    best = 0.0
    t = 0.0
    while t <= abs(mm) + 1e-9:
        if inside(t):
            best = t
        t += step
    if best <= 0.0 and inside(abs(mm)):
        best = abs(mm)
    return sgn * best, (lo_x, hi_x, lo_y, hi_y)

def drive_distance_leg(node, mm, why):
    """One clean straight move via DriveDistance. Returns True on success."""
    if not node.dd.wait_for_server(timeout_sec=10.0):
        print('  no drive_distance action server - is drive_node running?')
        return False
    # MAT BOUNDS, enforced here so no caller can omit it. Without this the
    # rover was driven to (51, 143) - footprint over the edge of the carpet.
    hh = node.heading()
    pp = node.xy()
    if hh is None or pp is None:
        print('  no pose - refusing to drive blind')
        return False
    safe, box = mat_limited_distance(math.degrees(hh), pp[0], pp[1], mm)
    if abs(safe) < abs(mm) - 1.0:
        print('  MAT BOUNDS: %+.0f mm would leave the carpet; clamped to %+.0f mm'
              '  (footprint must stay within x %.0f..%.0f, y %.0f..%.0f)'
              % (mm, safe, box[0], box[1], box[2], box[3]))
        mm = safe
    if abs(mm) < 40.0:
        print('  REFUSING: only %+.0f mm of room on the mat in that direction.'
              ' Reposition the rover by hand.' % mm)
        return False
    print('  %s: driving %+.0f mm straight (no planner, no cusps)' % (why, mm))
    g = DriveDistance.Goal()
    g.distance_mm = float(mm)
    fut = node.dd.send_goal_async(g)
    t = time.time() + 20
    while not fut.done() and time.time() < t:
        time.sleep(0.05)
    if not fut.done():
        print('  drive_distance did not accept the goal'); return False
    gh = fut.result()
    if not gh.accepted:
        print('  drive_distance REJECTED the goal'); return False
    rf = gh.get_result_async()
    t = time.time() + 180
    while not rf.done() and time.time() < t:
        time.sleep(0.1)
    if not rf.done():
        cancel_and_stop(node, gh, 'drive_distance timeout'); return False
    r = rf.result().result
    print('  moved %.0f mm, heading drift %+.2f deg'
          % (getattr(r, 'travelled_mm', float('nan')),
             getattr(r, 'heading_drift_deg', float('nan'))))
    msg = getattr(r, 'message', '')
    if msg:
        print('  %s' % msg)
    return bool(getattr(r, 'success', False))


rclpy.init(); n = G(); ev = threading.Event()


def _stop_on_exit():
    """Zero the wheels on EVERY way out of this script.

    A run that ended with Nav2 ABORTING 121 mm short left the controller
    driving after the script exited; the rover travelled ~400 mm with no
    owner and put its footprint off the carpet. Cancelling only on timeout
    was not enough - abort, success-but-short, an exception and a normal
    fall-through all left the wheels live. A zero Twist is the only thing
    that stops this chassis, so it happens here where it cannot be skipped.
    """
    try:
        stop_wheels(n)
    except Exception:
        pass


atexit.register(_stop_on_exit)
threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                 for _ in iter(lambda: not ev.is_set(), False)],
                 daemon=True).start()
t = time.time()+15
while time.time() < t and n.xy() is None:
    time.sleep(0.1)
here = n.xy()
if here is None:
    print('  no /rover/arena_pose - is the rover stack up?'); ev.set(); sys.exit(1)

# Stand off along the line FROM THE ROVER, so the approach comes from
# wherever it actually is rather than a fixed compass direction.
gx, gy = tgt
d = math.hypot(gx-here[0], gy-here[1])
if standoff > 0 and d > standoff:
    gx, gy = standoff_point(name, tgt[0], tgt[1], here[0], here[1], standoff)
    # Never put the goal off the mat: fall back to the rover line if the
    # chosen side would park outside the carpet.
    if not (M <= gx <= W-M and M <= gy <= H-M):
        side = APPROACH_SIDE.get(name)
        print('  %s approach from the %s would sit at (%.0f, %.0f), off the '
              'mat - using the rover line instead' % (name, side, gx, gy))
        gx, gy = standoff_point('_rover', tgt[0], tgt[1], here[0], here[1], standoff)
print('  from (%.0f, %.0f) to %s (%.0f, %.0f)%s  -  %.0f mm away'
      % (here[0], here[1], name, gx, gy,
         ('' if standoff == 0 else
          ', standoff %.0f mm = %.0f clearance + %.0f rover + %.0f zone'
          ', approach from the %s'
          % (standoff, CLEARANCE, ROBOT_RADIUS, zone_half_width(name),
             APPROACH_SIDE.get(name, 'rover'))), d))

# SHORT LEG? Do not ask the planner. Measured from 420 mm away from home it
# returned a 4562 mm path with ELEVEN reversals, and RPP dithers at every cusp
# - the rover drove north twice while home lay south of it. Smac Hybrid
# assumes a car that turns only by arcing and this chassis needs a 1.67 m
# radius, which on a 1.3 m wide mat cannot turn round. The rover crabs, so a
# short hop is one straight move.
for _try in range(MAX_SHORT_MOVES):
    hdg = n.heading()
    if hdg is None or standoff != 0:
        break
    kind, mm = short_leg_plan(math.degrees(hdg), here[0], here[1], gx, gy)
    if kind is None:
        break                      # long leg: the planner is good at those
    rel = rel_bearing(math.degrees(hdg), here[0], here[1], gx, gy)
    if kind in ('fwd', 'rev'):
        ok = drive_distance_leg(n, mm, '%.0f mm away, %+.0f deg off the nose'
                                % (d, rel))
        for _ in range(25):
            time.sleep(0.04)
        fin = n.xy() or here
        print('  FINISHED at (%.0f, %.0f), %.0f mm from the goal'
              % (fin[0], fin[1], math.hypot(gx-fin[0], gy-fin[1])))
        ev.set(); sys.exit(0 if ok else 1)
    # 'backoff': too close to fix sideways. Open the gap, then DECIDE AGAIN -
    # after backing off along the nose the goal usually sits nearly straight
    # behind, which is one clean reverse rather than a planner shuffle.
    print('  %.0f mm away but %+.0f deg off the nose - too close to correct '
          'sideways; opening the gap to %.0f mm' % (d, rel, BACKOFF_MM))
    if not drive_distance_leg(n, mm, 'back-off'):
        break
    for _ in range(25):
        time.sleep(0.04)
    here = n.xy() or here
    d = math.hypot(gx-here[0], gy-here[1])
    print('  now at (%.0f, %.0f), %.0f mm from the goal' % (here[0], here[1], d))

mx, my = to_map(gx, gy)
goal = NavigateToPose.Goal()
ps = PoseStamped()
ps.header.frame_id = 'map'
ps.pose.position.x = mx/1000.0
ps.pose.position.y = my/1000.0
# ASK FOR THE HEADING IT ALREADY HAS. The goal checker ignores yaw, but the
# PLANNER plans to a full pose: requesting the bearing-to-goal made it demand
# a turn-around after the rover (correctly) reversed there, and a 900 mm
# minimum radius turns that into a loop across the whole mat. Asking for the
# current heading costs nothing and removes the pirouette.
hd = n.heading()
# `else yaw` used to sit here and `yaw` is defined NOWHERE in this file, so a
# missing heading raised NameError instead of saying what was wrong. It never
# fired only because the heading has always been there. Refusing is the right
# answer anyway: the goal is a full POSE, and inventing the yaw is how the
# pirouette described above got started.
if hd is None:
    print('  no heading from /rover/arena_pose - is slam up and settled?')
    ev.set(); sys.exit(1)
arena_yaw = hd
# --heading <deg> OVERRIDES that, and is how a turn-first mission works. The
# default above exists because asking for the bearing-to-goal caused a
# pirouette, but a caller that has DELIBERATELY chosen a heading - e.g.
# around.py, aiming the rover past an obstacle before it sets off - needs to
# ask for it. The turn is then paid once, in open mat where there is room,
# instead of being demanded in the half metre beside the obstacle where the
# 1.70 m minimum radius cannot deliver it.
if '--heading' in sys.argv:
    arena_yaw = math.radians(float(sys.argv[sys.argv.index('--heading')+1]))
    print('  goal heading %.0f deg REQUESTED by the caller (turn first, then drive)'
          % (math.degrees(arena_yaw) % 360))
gyaw = arena_yaw + th
ps.pose.orientation.z = math.sin(gyaw/2.0)
ps.pose.orientation.w = math.cos(gyaw/2.0)
goal.pose = ps
if '--heading' not in sys.argv:
    print('  goal heading %.0f deg (the rover current heading, so no turn-around '
          'is demanded)' % (math.degrees(arena_yaw) % 360))

if not n.ac.wait_for_server(timeout_sec=15.0):
    print('  no navigate_to_pose server - run ~/nav-up first')
    ev.set(); sys.exit(1)

# ALSO CHECK THE SERVERS *INSIDE* THE BEHAVIOUR TREE. navigate_to_pose being
# up proves only that bt_navigator is alive. The tree then calls the planner
# (compute_path_to_pose) and the controller (follow_path), and it waits
# default_server_timeout = 250 ms for each. If either is missing it aborts a
# quarter of a second after accepting the goal, and the ONLY record anywhere
# is one line in /tmp/nav_bt.log:
#     Timed out while waiting for action server to acknowledge goal request
# while this script prints a bare [ABORTED] at the start pose with the whole
# distance still to go. On 2026-10-14 that cost a debugging session: a RESET
# POSE had restarted the planner under the running stack, so the goal landed
# in a window with a live bt_navigator and no planner. Name the missing node
# rather than let it read as a navigation failure.
for _act, _type, _who in (
        ('compute_path_to_pose', ComputePathToPose, 'planner_server'),
        ('follow_path', FollowPath, 'controller_server')):
    if not ActionClient(n, _type, _act).wait_for_server(timeout_sec=10.0):
        print('  NOT DRIVING: no %s server, so %s is down.' % (_act, _who))
        print('  bt_navigator IS up, which is why navigate_to_pose accepted '
              'the goal - the')
        print('  behaviour tree would then abort in 250 ms without moving. '
              'Run ~/nav-up.')
        ev.set(); sys.exit(1)

fut = n.ac.send_goal_async(goal)
t0 = time.time()
# 60 s, not 25. With smooth_path enabled the first plan takes longer than
# 25 s, and bt_navigator then logs "Failed to send goal response
# (timeout): client will not receive" - the goal WAS accepted, the
# client had simply stopped listening. That reads as a nav failure and
# is not one.
while not fut.done() and time.time()-t0 < 60:
    time.sleep(0.05)
if not fut.done():
    print('  goal not accepted in time'); ev.set(); sys.exit(1)
gh = fut.result()
if not gh.accepted:
    print('  goal REJECTED'); ev.set(); sys.exit(1)
print('  accepted - navigating (live position below, ctrl-c to abort)')

rf = gh.get_result_async()
t0, last = time.time(), 0.0
try:
    while not rf.done():
        if time.time()-t0 > 180:
            cancel_and_stop(n, gh, 'timeout'); break
        if time.time()-last >= 2.0:
            last = time.time()
            p = n.xy()
            if p:
                print('    at (%6.0f, %6.0f)  %5.0f mm to go'
                      % (p[0], p[1], math.hypot(gx-p[0], gy-p[1])))
        time.sleep(0.1)
finally:
    pass
time.sleep(0.5)
p = n.xy()
err = math.hypot(gx-p[0], gy-p[1]) if p else -1
# Re-read: the cached pose can lag the drive by seconds, and a
# leg that covered 1.2 m once reported finishing at its start.
for _ in range(25):
    time.sleep(0.04)
p = n.xy() or p
# REPORT THE ACTION'S VERDICT, not just the position. This printed
# "FINISHED" for a leg that never moved and exited 0, so around.py
# drove straight on to leg 2 after the controller had ABORTED leg 1.
# A caller chaining legs has to be able to tell the difference.
st = None
try:
    st = rf.result().status
except Exception:
    pass
verdict = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}.get(st, 'status %s' % st)
print('  FINISHED at (%.0f, %.0f), %.0f mm from the goal  [%s]' % (p[0], p[1], err, verdict))
if st is not None and st != 4:
    print('  the controller did NOT reach this goal - the leg FAILED')
    ev.set()
    sys.exit(1)
ev.set()
