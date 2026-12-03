#!/usr/bin/env python3
"""Plan to a PREPROGRAMMED arena coordinate. No marker detection anywhere.

WHY THIS REPLACED THE DETECTOR
The old plan_to.py found its targets by looking for three objects in a row with
300-700 mm gaps. Nothing in that rule required them to be ON THE CARPET, so
with the mat cleared it locked onto room furniture and planned to a goal
2 metres off the field. Detection also moved the target every time anything in
the room moved. A zone is a FIXED PLACE in the arena, so it is stored as one.

THE ZONES LIVE IN ~/.fpms_zones.json, not in this file, so they can be
re-surveyed without editing code:
    {"M1": [x, y], "M2": [x, y], "M3": [x, y]}   arena millimetres

ARENA -> MAP comes from ~/.fpms_arena_tf.json, written by make_keepout.py. The
two MUST be regenerated together: that file is tied to the map frame, and the
map frame moves whenever slam_toolbox restarts or odom_node's start_* change.

PLAN ONLY. There is no /cmd_vel publisher anywhere in this file.
"""
import json, math, os, sys, threading, time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import ComputePathToPose
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener

ZONES_F = os.path.expanduser('~/.fpms_zones.json')
TF_F = os.path.expanduser('~/.fpms_arena_tf.json')
STANDOFF = 300.0          # stop this far short of the zone, facing it
# --standoff <mm> overrides it. Needed because HOME is not a marker to stop
# short of: the rover has to arrive ON it, so the return plans with 0.


def die(why, **extra):
    print(json.dumps({'ok': False, 'why': why, **extra}))
    sys.exit(0)


target = (sys.argv[1] if len(sys.argv) > 1 else 'M1').upper()
try:
    zones = json.load(open(ZONES_F))
except Exception as e:
    die(f'no zone file {ZONES_F}: {e}')
# two bare numbers = a raw arena coordinate, same form goto.py takes. Needed
# to check an approach point BESIDE a zone before driving to it.
bare = [a for a in sys.argv[1:] if not a.startswith('--')]
for _i, _a in enumerate(sys.argv):
    if _a == '--standoff' and _i + 1 < len(sys.argv):
        try:
            STANDOFF = float(sys.argv[_i + 1])
        except ValueError:
            die('--standoff needs a number in mm')
        bare = [b for b in bare if b != sys.argv[_i + 1]]
if target not in zones and len(bare) >= 2:
    try:
        zones = dict(zones)
        zones[target] = [float(bare[0]), float(bare[1])]
    except ValueError:
        die(f'unknown zone {target}', known=sorted(zones))
if target not in zones:
    die(f'unknown zone {target}', known=sorted(zones))
try:
    TF = json.load(open(TF_F))
except Exception as e:
    die(f'no arena transform {TF_F}: {e}')

PLANNER = 'GridBased'
for _i, _a in enumerate(sys.argv):
    if _a == '--planner' and _i + 1 < len(sys.argv):
        PLANNER = sys.argv[_i + 1]
        bare = [b for b in bare if b != sys.argv[_i + 1]]

dx, dy = TF['dx_mm'], TF['dy_mm']
th = math.radians(TF['theta_deg'])
W, H = TF['arena_mm']
M = TF.get('margin_mm', 0.0)
c, s = math.cos(th), math.sin(th)
ci, si = math.cos(-th), math.sin(-th)
to_map = lambda ax, ay: (c*ax - s*ay + dx, s*ax + c*ay + dy)
def to_arena(mx, my):
    ux, uy = mx-dx, my-dy
    return ci*ux - si*uy, si*ux + ci*uy

zx, zy = float(zones[target][0]), float(zones[target][1])
# A zone marker may sit ON the boundary - the goal is a standoff well inside,
# and the keepout mask is what actually enforces reachability. So this only
# catches a coordinate that is plainly wrong (typo, or a stale arena frame).
ZONE_SLACK = 250.0
if not (-ZONE_SLACK <= zx <= W+ZONE_SLACK and -ZONE_SLACK <= zy <= H+ZONE_SLACK):
    die(f'{target} at arena ({zx:.0f}, {zy:.0f}) is nowhere near the '
        f'{W:.0f} x {H:.0f} mat - fix ~/.fpms_zones.json', zone=[zx, zy])


class P(Node):
    def __init__(self):
        super().__init__('plan_xy')
        self.ac = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.buf = Buffer(); self.lis = TransformListener(self.buf, self)

    def pose(self, n=90):
        for _ in range(n):
            try:
                t = self.buf.lookup_transform('map', 'base_link', rclpy.time.Time())
                tr, r = t.transform.translation, t.transform.rotation
                return (tr.x*1000.0, tr.y*1000.0,
                        math.atan2(2*(r.w*r.z+r.x*r.y), 1-2*(r.y*r.y+r.z*r.z)))
            except Exception:
                time.sleep(0.05)
        return None


rclpy.init(); n = P(); ev = threading.Event()
threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                 for _ in iter(lambda: not ev.is_set(), False)],
                 daemon=True).start()
here = n.pose()
if here is None:
    ev.set(); die('no map->base_link transform - is slam_toolbox running?')
rax, ray = to_arena(here[0], here[1])

# Stand off along the line FROM THE ROVER to the zone, so the approach comes
# from wherever the rover already is rather than a fixed compass direction.
vx, vy = zx-rax, zy-ray
d = math.hypot(vx, vy)
if d < 1.0:
    ev.set(); die('already at the zone')
ux, uy = vx/d, vy/d
gx, gy = zx - ux*STANDOFF, zy - uy*STANDOFF
yaw = math.atan2(uy, ux)                     # face the zone

# FOR A MARKER OUTSIDE THE ARENA, THE GOAL IS CHOSEN ON THE ARC AROUND IT.
# THIS IS M3 AND ONLY M3 - the test is false for M1 and M2, so their goals,
# their standoffs and their approach bearings are untouched.
#
# Standing off along the line FROM THE ROVER is the right rule for a marker on
# the mat: the approach then comes from wherever the rover happens to be. It
# fails completely for M3, which sits at (193,1979) on a 1950-deep arena - 29 mm
# BEYOND the far edge, and hard against the left side. The scanner confirms the
# survey (17 returns put it at (188,1994), 16 mm away, bearing agreeing to
# 0.1 deg), so this is genuinely where the box is.
#
# Approached from HOME, a 250 mm standoff lands at (198,1679) with EIGHT
# millimetres of margin to the drivable edge, and the drive holds a line to
# 30-70 mm. Sliding the standoff further out along the same bearing only drags
# the goal down the mat and into whatever is parked there - tried, and it put
# the goal 142 mm from an obstacle.
#
# The reachable standoff points form an ARC to the marker's south-east, and
# they are not equal: measured across it, -90 deg gives 8 mm of margin, -75
# gives 76 mm, and -45 is off the drivable area altogether. So the goal is the
# point on the smallest workable arc with the MOST room to hold a line in, and
# the rover faces the marker from there rather than along its own approach.
_R, _AIR, _INFL = 145.0, 40.0, 170.0
_arc_why = None
if not (0.0 <= zx <= W and 0.0 <= zy <= H):
    _lo, _hi = _R + _AIR + _INFL, W - _R - _AIR - _INFL
    _blo, _bhi = _R + _AIR + _INFL, H - _R - _AIR - _INFL
    # MARGIN IS WORTH MORE THAN PROXIMITY HERE. Operator's call, and the
    # measurements back it: the first version took the best point at the
    # SMALLEST workable standoff, which came out 440 mm from -65 deg with
    # FIFTEEN mm of room to the drivable edge - and this drive holds a line to
    # 30-70 mm, so 15 mm is no room at all.
    #
    # So the rule is now: the SMALLEST standoff that buys at least
    # _WANT_MARGIN of room, and if nothing in the budget manages that, the one
    # with the most room. Giving up 40-80 mm of proximity to a marker the
    # rover cannot touch anyway is a cheap price for a goal it can actually
    # hold.
    # operator 2026-10-18: STOP AS CLOSE TO M3 AS THE MAT ALLOWS. M3 sits
    # beyond the top-left edge, so the closest the body-centre can be is the
    # marker CLAMPED into a drivable box, facing it. The old rule stood off
    # 355 mm (R+AIR+INFL) from the edge and parked 520-600 mm out; the pursuit
    # holds a tighter line, so we inset only a little past the body radius.
    # _GOAL_INSET is the knob: smaller = closer to M3 but nearer the edge.
    _GOAL_INSET = 180.0   # = pursuit on-mat margin (R+AIR); goal (170,1780)
    #                        is 235mm from M3 (365mm closer) with 25mm edge clearance
    _gx_lo, _gx_hi = _GOAL_INSET, W - _GOAL_INSET
    _gy_lo, _gy_hi = _GOAL_INSET, H - _GOAL_INSET
    gx = min(max(zx, _gx_lo), _gx_hi)
    gy = min(max(zy, _gy_lo), _gy_hi)
    STANDOFF = math.hypot(zx - gx, zy - gy)
    yaw = math.atan2(zy - gy, zx - gx)   # face the marker
    _arc_why = ('%s is beyond the mat edge; goal is the closest drivable point '
                '(%.0f, %.0f), %.0f mm from the marker, facing it'
                % (target, gx, gy, STANDOFF))
gmx, gmy = to_map(gx, gy)
gyaw = yaw + th                              # arena heading -> map heading

g = ComputePathToPose.Goal()
g.use_start = False
# WHICH PLANNER, so Hybrid-A* can be compared against the 2D grid planner
# on the real costmap instead of argued about. GridBased stays the default, so
# nothing that already calls this script changes behaviour.
g.planner_id = PLANNER
p = PoseStamped()
p.header.frame_id = 'map'
p.pose.position.x = gmx/1000.0
p.pose.position.y = gmy/1000.0
p.pose.orientation.z = math.sin(gyaw/2.0)
p.pose.orientation.w = math.cos(gyaw/2.0)
g.goal = p

base = {'ok': False, 'target': target,
        **({'approach_why': _arc_why} if _arc_why else {}),
        'zone_arena': [round(zx, 1), round(zy, 1)],
        'rover_arena': [round(rax, 1), round(ray, 1)],
        'rover_map': [round(here[0], 1), round(here[1], 1),
                      round(math.degrees(here[2]), 2)],
        'goal_arena': [round(gx, 1), round(gy, 1), round(math.degrees(yaw), 1)],
        'standoff_mm': STANDOFF,
        'direct_mm': round(d, 1)}
if not n.ac.wait_for_server(timeout_sec=15.0):
    ev.set(); print(json.dumps({**base, 'why': 'planner server not available'})); sys.exit(0)
# RETRY THE ACCEPTANCE, BUT NOT A REJECTION. These are different answers and
# only one of them is worth asking again.
#
# MEASURED: on the twelfth consecutive out-and-back mission the planner did not
# accept the goal inside 30 s and the run was recorded as a failure - then
# answered the identical request perfectly a minute later, with a full route.
# planner_server was alive the whole time, 43 MB, no leak; the board was simply
# at load 3.8-4.4 with slam, Nav2 and the mission all competing, and acceptance
# lost the race. That is a busy machine, not a navigation failure, and treating
# it as a hard no threw away eleven good cycles of evidence.
#
# A REJECTION is the planner saying no on purpose, so it is returned at once.
ACCEPT_TRIES = 3
ACCEPT_WAIT = 30.0
gh = None
for _try in range(ACCEPT_TRIES):
    fut = n.ac.send_goal_async(g)
    t = time.time() + ACCEPT_WAIT
    while not fut.done() and time.time() < t:
        time.sleep(0.05)
    if fut.done():
        gh = fut.result()
        if gh.accepted:
            break
        ev.set()
        print(json.dumps({**base, 'why': 'planner rejected the goal'}))
        sys.exit(0)
    gh = None
    if _try < ACCEPT_TRIES - 1:
        time.sleep(2.0)          # let whatever is loading the board finish
if gh is None:
    ev.set()
    print(json.dumps({**base, 'why': 'planner did not accept in time, after '
                                     '%d tries of %.0f s each'
                                     % (ACCEPT_TRIES, ACCEPT_WAIT)}))
    sys.exit(0)
rf = gh.get_result_async()
# 75 s, was 45. Not a retry: once accepted, the plan is being computed and
# re-sending would queue a second one. The planner's own max_planning_time is
# 25 s, so this only has to outlast a loaded board, not a slow search.
t = time.time()+75
while not rf.done() and time.time() < t:
    time.sleep(0.05)
if not rf.done():
    ev.set(); print(json.dumps({**base, 'why': 'planner timed out'})); sys.exit(0)
poses = rf.result().result.path.poses
if not poses:
    ev.set()
    print(json.dumps({**base, 'why': 'no path found - the goal may be unreachable '
                      'with this turning radius, or blocked by the keepout mask'}))
    sys.exit(0)

pts = [to_arena(q.pose.position.x*1000.0, q.pose.position.y*1000.0) for q in poses]
L = sum(math.dist(pts[i], pts[i+1]) for i in range(len(pts)-1))
off = sum(1 for x, y in pts if not (-M-60 <= x <= W+M+60 and -M-60 <= y <= H+M+60))
rev = 0
for i in range(1, len(pts)-1):
    a = (pts[i][0]-pts[i-1][0], pts[i][1]-pts[i-1][1])
    b = (pts[i+1][0]-pts[i][0], pts[i+1][1]-pts[i][1])
    if a[0]*b[0] + a[1]*b[1] < 0:
        rev += 1
_out = {**base, 'ok': True,
                  'length_mm': round(L, 1),
                  'ratio': round(L/max(d, 1.0), 2),
                  'reversals': rev,
                  'poses_off_mat': off,
        'path': [[round(x, 1), round(y, 1)] for x, y in pts]}
# Written as well as printed so a follower can read the plan without starting
# a second rclpy context of its own - nesting them made the action client fail.
try:
    json.dump(_out, open('/tmp/plan_%s.json' % target, 'w'))
except Exception:
    pass
print(json.dumps(_out))
ev.set(); n.destroy_node(); rclpy.shutdown()
