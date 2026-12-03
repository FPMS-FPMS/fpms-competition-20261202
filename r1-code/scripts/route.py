#!/usr/bin/env python3
"""Shortest route over all three zones, turned into turn-by-turn commands.

ROUTE. Nav2 has nothing that ORDERS a set of goals: FollowWaypoints and
NavigateThroughPoses both drive the order you hand them, and nav2_route is
Rolling-only. With three zones there are only 3! = 6 orderings and 9 distinct
legs, so brute force over real planned costs is EXACT and costs less than a
heuristic would. Leg costs come from the planner itself, not straight-line
distance, so the keepout mask and the turning radius are already priced in -
the cheapest ordering by crow-flies is routinely not the cheapest to drive.

COMMANDS. The path is a dense list of poses; a driver wants segments. Poses
are walked, accumulating heading, and a command is emitted whenever the
direction changes by more than TURN_TOL or the travel direction reverses.

A note on what this is NOT: this is a classical planner - A* over a costmap,
exact ordering, geometric directions. It is not what a Tesla runs. That is a
learned, vision-based policy trained on fleet data, and it is neither public
nor appropriate for a LiDAR rover on a 2 m mat. What IS Google-Maps-like is
here: pick the cheapest order, then say turn-by-turn what to do.
"""
import itertools, json, math, os, sys, threading, time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import ComputePathToPose
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener

STANDOFF = 300.0
TURN_TOL = 12.0           # degrees: below this, keep going straight
MIN_SEG = 40.0            # mm: shorter than this is not worth a command
TF = json.load(open(os.path.expanduser('~/.fpms_arena_tf.json')))
ZONES = {k: v for k, v in json.load(
    open(os.path.expanduser('~/.fpms_zones.json'))).items() if not k.startswith('_')}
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


class P(Node):
    def __init__(self):
        super().__init__('route')
        self.ac = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.buf = Buffer(); self.lis = TransformListener(self.buf, self)

    def here(self, n=90):
        for _ in range(n):
            try:
                t = self.buf.lookup_transform('map', 'base_link', rclpy.time.Time())
                tr, r = t.transform.translation, t.transform.rotation
                return (tr.x*1000.0, tr.y*1000.0,
                        math.atan2(2*(r.w*r.z+r.x*r.y), 1-2*(r.y*r.y+r.z*r.z)))
            except Exception:
                time.sleep(0.05)
        return None

    def plan(self, a_from, a_to_zone):
        """Plan from an arena pose to a standoff short of a zone."""
        fx, fy = a_from
        zx, zy = a_to_zone
        vx, vy = zx-fx, zy-fy
        d = math.hypot(vx, vy)
        if d < 1.0:
            return None
        ux, uy = vx/d, vy/d
        gx, gy = zx - ux*STANDOFF, zy - uy*STANDOFF
        yaw = math.atan2(uy, ux)
        g = ComputePathToPose.Goal()
        g.planner_id = 'GridBased'
        g.use_start = True
        st = PoseStamped(); st.header.frame_id = 'map'
        mfx, mfy = to_map(fx, fy)
        st.pose.position.x = mfx/1000.0; st.pose.position.y = mfy/1000.0
        st.pose.orientation.w = 1.0
        g.start = st
        gp = PoseStamped(); gp.header.frame_id = 'map'
        mgx, mgy = to_map(gx, gy)
        gp.pose.position.x = mgx/1000.0; gp.pose.position.y = mgy/1000.0
        gp.pose.orientation.z = math.sin((yaw+th)/2.0)
        gp.pose.orientation.w = math.cos((yaw+th)/2.0)
        g.goal = gp
        if not self.ac.wait_for_server(timeout_sec=12.0):
            return None
        fut = self.ac.send_goal_async(g)
        t0 = time.time()
        while not fut.done() and time.time()-t0 < 25:
            time.sleep(0.05)
        if not fut.done():
            return None
        gh = fut.result()
        if not gh.accepted:
            return None
        rf = gh.get_result_async()
        t0 = time.time()
        while not rf.done() and time.time()-t0 < 40:
            time.sleep(0.05)
        if not rf.done():
            return None
        poses = rf.result().result.path.poses
        if not poses:
            return None
        def _pa(q):
            x, y = to_arena(q.pose.position.x*1000.0, q.pose.position.y*1000.0)
            o = q.pose.orientation
            myaw = math.atan2(2*(o.w*o.z + o.x*o.y), 1 - 2*(o.y*o.y + o.z*o.z))
            return (x, y, myaw - th)          # arena yaw
        pts = [_pa(q) for q in poses]
        L = sum(math.dist(pts[i][:2], pts[i+1][:2]) for i in range(len(pts)-1))
        return {'pts': pts, 'len': L, 'end': (gx, gy)}


def commands(poses):
    """Poses are (x, y, yaw) in arena mm and radians, straight from the planner.

    Travel direction compared with the pose heading says whether a segment is
    driven forwards or backwards; the change in heading says what to turn. A
    reversing segment is BACKWARD, never a 180 deg turn - this rover cannot
    turn in place.
    """
    out = []
    if len(poses) < 2:
        return out
    run, cur_dir = 0.0, None
    yaw_ref = poses[0][2]

    def flush():
        nonlocal run
        if run >= MIN_SEG and cur_dir is not None:
            out.append(('FORWARD' if cur_dir > 0 else 'BACKWARD',
                        round(run), round(math.degrees(yaw_ref)) % 360))
        run = 0.0

    for a, b in zip(poses, poses[1:]):
        step = math.dist(a[:2], b[:2])
        if step < 1e-6:
            continue
        seg = math.atan2(b[1]-a[1], b[0]-a[0])
        d = 1 if math.cos(seg - a[2]) >= 0 else -1
        dyaw = math.degrees((b[2] - yaw_ref + math.pi) % (2*math.pi) - math.pi)
        if cur_dir is not None and d != cur_dir:
            flush()                      # direction changed: close the run
        if abs(dyaw) > TURN_TOL:
            flush()
            out.append(('LEFT' if dyaw > 0 else 'RIGHT',
                        round(abs(dyaw)), round(math.degrees(b[2])) % 360))
            yaw_ref = b[2]
        cur_dir = d
        run += step
    flush()
    return out


rclpy.init(); n = P(); ev = threading.Event()
threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                 for _ in iter(lambda: not ev.is_set(), False)],
                 daemon=True).start()
h = n.here()
if h is None:
    print(json.dumps({'ok': False, 'why': 'no map->base_link'})); ev.set(); sys.exit(0)
start = to_arena(h[0], h[1])
print(f"  start (rover) at arena ({start[0]:.0f}, {start[1]:.0f})")
print(f"  zones: " + ", ".join(f"{k} ({v[0]},{v[1]})" for k, v in sorted(ZONES.items())))

names = sorted(ZONES)
legs = {}
print(f"\n  planning the {len(names)*(len(names)-1) + len(names)} distinct legs "
      f"(cached, so each pair is planned once)")
def leg(a_name, a_pos, b_name):
    key = (a_name, b_name)
    if key not in legs:
        legs[key] = n.plan(a_pos, tuple(ZONES[b_name]))
    return legs[key]

best = None
for order in itertools.permutations(names):
    total = 0.0
    pos, pname = start, 'HOME'
    path = []
    ok = True
    for z in order:
        r = leg(pname, pos, z)
        if r is None:
            ok = False; break
        total += r['len']; path += r['pts']; pos, pname = r['end'], z
    if ok and (best is None or total < best[0]):
        best = (total, order, path)

if best is None:
    print(json.dumps({'ok': False, 'why': 'no route could be planned'}))
    ev.set(); sys.exit(0)
total, order, path = best
print(f"\n  all orderings, by planned cost:")
seen = {}
for o in itertools.permutations(names):
    t, pos, pname, ok = 0.0, start, 'HOME', True
    for z in o:
        r = legs.get((pname, z))
        if r is None:
            ok = False; break
        t += r['len']; pos, pname = r['end'], z
    if ok:
        seen[' -> '.join(o)] = t
for k, v in sorted(seen.items(), key=lambda kv: kv[1]):
    mark = '  <= shortest' if abs(v-total) < 1e-6 else ''
    print(f"    HOME -> {k:18s} {v:7.0f} mm{mark}")

cmds = commands(path)
print(f"\n  SHORTEST ROUTE: HOME -> {' -> '.join(order)}   {total:.0f} mm")
print(f"  {len(path)} poses -> {len(cmds)} commands\n")
print(f"  {'#':>3s}  {'command':9s} {'value':>7s}  heading")
drive = 0.0
for i, (what, val, hd) in enumerate(cmds, 1):
    unit = 'mm' if what in ('FORWARD', 'BACKWARD') else 'deg'
    if what in ('FORWARD', 'BACKWARD'):
        drive += val
    print(f"  {i:3d}  {what:9s} {val:5.0f} {unit:3s}  {hd:3d} deg")
print(f"\n  total travel {drive:.0f} mm: "
      f"{sum(1 for c in cmds if c[0]=='FORWARD')} forward runs, "
      f"{sum(1 for c in cmds if c[0]=='BACKWARD')} backward runs, "
      f"{sum(1 for c in cmds if c[0] in ('LEFT','RIGHT'))} turns")
off = sum(1 for x, y, _ in path
          if not (-M-60 <= x <= W+M+60 and -M-60 <= y <= H+M+60))
print(f"  {off} of {len(path)} poses off the mat")
json.dump({'ok': True, 'order': list(order), 'length_mm': round(total, 1),
           'commands': [{'op': a, 'value': b, 'heading_deg': c_} for a, b, c_ in cmds],
           'path': [[round(x, 1), round(y, 1), round(math.degrees(t), 1)]
                    for x, y, t in path]},
          open('/tmp/route.json', 'w'))
print(f"  wrote /tmp/route.json")
ev.set(); n.destroy_node(); rclpy.shutdown()
