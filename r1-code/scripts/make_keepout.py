#!/usr/bin/env python3
"""Generate the Nav2 keepout mask for the 1300 x 1950 carpet.

ANCHOR: the rover is at its home, which the photograph puts at arena
(1098, 346), facing forward - 90 degrees, straight up the carpet toward the
markers - as the operator states. It has not been moved since.

The heading is TAKEN FROM THE OPERATOR, not measured. Two attempts to measure
it failed and both are worth recording so nobody repeats them:
  * sweeping the heading and counting LiDAR detections that land on the mat -
    flat, 2 to 6 of 19 at every angle, because most of what the LiDAR sees at
    2.7 m is the room, not the mat.
  * the rovers' outlines in the photograph - the two disagreed by 91 degrees
    and both blob cores had elongation 1.00, i.e. round. No axis to measure.
A heading error of d degrees swings the far corner of the mat by 2344*sin(d)
mm, so this is the number to re-check if the mask ever looks rotated.
"""
import json, math, os, re, sys, threading, time
import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
import sys

ARENA_W, ARENA_H = 1300.0, 1950.0
def _home_from_odom_node():
    """The arena frame as odom_node defines it. One source, not two.

    ONE service call, not three `ros2 param get` subprocesses. Every ros2 CLI
    call pays ~1 s of DDS discovery, and each of these had a 20 s timeout. In
    the discovery churn right after a Nav2 restart one of them blew that
    budget, and because reset_pose.sh checks this script's output for "wrote"
    it then exited BEFORE re-anchoring or restarting Nav2:
        {"ok": false, "why": "re-anchor failed: subprocess.TimeoutExpired:
         Command [ros2, param, get, /odom_node, start_yaw_deg] timed out
         after 20 seconds"}
    The same parameters read in 1.9 s through the CLI once the graph was
    quiet, so this was never odom_node being unwell. rclpy asks
    /odom_node/get_parameters directly and gets all three in one round trip.

    This runs BEFORE line 74's rclpy.init(), so it brings up its own context
    and tears it down again.
    """
    from rcl_interfaces.srv import GetParameters
    keys = ['start_x_mm', 'start_y_mm', 'start_yaw_deg']
    own = not rclpy.ok()
    if own:
        rclpy.init()
    node = rclpy.create_node('make_keepout_params')
    try:
        cli = node.create_client(GetParameters, '/odom_node/get_parameters')
        if not cli.wait_for_service(timeout_sec=20.0):
            raise SystemExit('  no /odom_node/get_parameters service - '
                             'is odom_node running?')
        fut = cli.call_async(GetParameters.Request(names=keys))
        rclpy.spin_until_future_complete(node, fut, timeout_sec=20.0)
        res = fut.result()
        if res is None or len(res.values) != len(keys):
            raise SystemExit('  /odom_node did not answer the parameter '
                             'request - is it running?')
        vals = {}
        for key, v in zip(keys, res.values):
            # PARAMETER_NOT_SET is type 0 and would read as 0.0, which is a
            # real coordinate downstream. Refuse it rather than silently
            # anchoring the arena frame on the origin.
            if v.type == 0:
                raise SystemExit(f'  {key} is not set on /odom_node')
            vals[key] = float(v.double_value if v.type == 3
                              else v.integer_value)
    finally:
        node.destroy_node()
        if own:
            rclpy.shutdown()
    return ((vals['start_x_mm'], vals['start_y_mm']),
            math.radians(vals['start_yaw_deg']))


HOME_XY, HOME_TH = _home_from_odom_node()
# MARGIN is a POSITIVE OUTWARD tolerance. The test is
#     ok = (-MARGIN <= ax <= ARENA_W+MARGIN)
# so a positive value EXPANDS the free region beyond the mat and a negative
# one SHRINKS it. I set -90 believing it widened the usable area and it did
# the opposite: free x went from -30..1330 to 90..1210, and blocked samples
# on the rover footprint went from 5 of 72 to 13 of 72.
# 120 mm lets the 290 mm rover sit at home (footprint edge 78 mm from the
# mat edge) and drive the mat perimeter without its footprint touching
# keepout, which RPP would read as a collision. Driving off the mat is
# prevented by the explicit bounds guard in the driving scripts, not by this.
MARGIN = 120.0
RES, MASK_N, ORIG = 0.025, 280, (-3.5, -3.5)
PGM, YAML = os.path.expanduser('~/arena_keepout.pgm'), os.path.expanduser('~/arena_keepout.yaml')
TF = os.path.expanduser('~/.fpms_arena_tf.json')


class S(Node):
    def __init__(self):
        super().__init__('mask3')
        self.buf = Buffer(); self.lis = TransformListener(self.buf, self)

    def call(self, srv_type, name, req, timeout=8.0):
        """One service call on THIS node. A `ros2 service call` subprocess
        costs ~1.5 s of DDS discovery; from a node that is already up it is
        milliseconds, which is the whole reason the re-anchor used to take
        14 s across four processes."""
        cli = self.create_client(srv_type, name)
        if not cli.wait_for_service(timeout_sec=timeout):
            return None
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        return fut.result()

    def settle(self, quiet=0.8, pos_tol=6.0, ang_tol=0.4, max_wait=20.0):
        """Wait until map->base_link stops moving. NEVER anchor on a moving
        pose - the whole frame hangs off this one reading.

        quiet is 0.8 s, not the 4.0 s wait_settled.py uses. 4 s was sized for
        the case where slam has just RESTARTED and is re-localising; a plain
        re-anchor does not restart slam, the rover is standing still, and the
        pose is already converged. Costing 4 s to prove what 1.2 s proves was
        most of why this took 14 s.
        """
        t0 = time.time()
        quiet_since = None
        prev = None
        while time.time() - t0 < max_wait:
            q = self.tf('map', 'base_link', tries=1)
            if q is not None:
                if prev is not None and abs(q[0]-prev[0]) <= pos_tol \
                        and abs(q[1]-prev[1]) <= pos_tol \
                        and abs(math.degrees(q[2]-prev[2])) <= ang_tol:
                    if quiet_since is None:
                        quiet_since = time.time()
                    elif time.time() - quiet_since >= quiet:
                        print('  settled: %.0f mm, %.2f deg quiet for %.1f s'
                              % (abs(q[0]-prev[0]), abs(math.degrees(q[2]-prev[2])),
                                 quiet))
                        return True
                else:
                    quiet_since = None
                prev = q
            time.sleep(0.05)
        print('  WARNING: pose never went quiet in %.0f s - anchoring anyway'
              % max_wait)
        return False

    def tf(self, a, c, tries=80):
        for _ in range(tries):
            try:
                t = self.buf.lookup_transform(a, c, rclpy.time.Time())
                tr, r = t.transform.translation, t.transform.rotation
                return (tr.x*1000.0, tr.y*1000.0,
                        math.atan2(2*(r.w*r.z+r.x*r.y), 1-2*(r.y*r.y+r.z*r.z)))
            except Exception:
                time.sleep(0.05)
        return None


rclpy.init(); n = S(); ev = threading.Event()
threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.02)
                                 for _ in iter(lambda: not ev.is_set(), False)],
                 daemon=True).start()
# --reset-odom: map->base_link is map->odom composed with odom->base_link, so
# zeroing the odometry MOVES the map pose. It has to happen BEFORE the pose
# that the frame is anchored on is read, or the anchor is invalidated the
# moment it is written - that put the rover at 163.9 deg when the anchor said
# 90. Done here rather than as a `ros2 service call` because this node is
# already up and the subprocess cost 1.5 s.
if '--reset-odom' in sys.argv:
    from std_srvs.srv import Empty as _Empty
    print('  zeroing the odometry')
    if n.call(_Empty, '/reset_odom', _Empty.Request()) is None:
        print('  WARNING: /reset_odom did not answer')

if '--settle' in sys.argv:
    n.settle()

here = n.tf('map', 'base_link')
# The scanner's mounting yaw. The dashboard cannot read TF, so it is recorded
# here and passed on - otherwise the panel draws every return rotated by it.
_lz = n.tf('base_link', 'base_laser', 40)
if _lz:
    laser_yaw_deg = round(math.degrees(_lz[2]), 3)
else:
    # KEEP the last known value rather than writing a silent 0.0. The scanner
    # is mounted 6.085 deg off the forward axis; a failed TF lookup recording
    # 0.0 rotates every consumer of this file by 6 degrees with no error
    # anywhere. Seen 2026-10-13: laser_yaw_deg went 6.085 -> 0.0 on a re-anchor
    # where base_link_to_base_laser had not come up yet.
    _prev = None
    try:
        import json as _j
        _prev = _j.load(open(os.path.expanduser('~/.fpms_arena_tf.json'))).get('laser_yaw_deg')
    except Exception:
        pass
    laser_yaw_deg = _prev if isinstance(_prev, (int, float)) else 0.0
    print('  WARNING: base_link->base_laser lookup failed; KEEPING laser_yaw_deg=%s'
          % laser_yaw_deg)
if here is None:
    print("  no map->base_link - is slam_toolbox up?"); ev.set(); sys.exit(1)
print(f"  rover map pose ({here[0]:.0f}, {here[1]:.0f}) hdg "
      f"{math.degrees(here[2]):+.1f} deg")
print(f"  rover arena pose ({HOME_XY[0]:.0f}, {HOME_XY[1]:.0f}) hdg "
      f"{math.degrees(HOME_TH):.0f} deg  [home, from odom_node]")

th = here[2] - HOME_TH
c, s = math.cos(th), math.sin(th)
dx = here[0] - (c*HOME_XY[0] - s*HOME_XY[1])
dy = here[1] - (s*HOME_XY[0] + c*HOME_XY[1])
print(f"  arena -> map: translate ({dx:.0f}, {dy:.0f}) mm, rotate "
      f"{math.degrees(th):+.1f} deg")

# does the mat, placed this way, actually contain the rover and reach forward?
ci, si = math.cos(-th), math.sin(-th)
def to_arena(mx, my):
    ux, uy = mx-dx, my-dy
    return ci*ux - si*uy, si*ux + ci*uy
chk = to_arena(here[0], here[1])
print(f"  check: rover maps back to arena ({chk[0]:.0f}, {chk[1]:.0f}) "
      f"- should be ({HOME_XY[0]:.0f}, {HOME_XY[1]:.0f})")
if math.dist(chk, HOME_XY) > 5:
    print("  transform is not self-consistent - REFUSING"); ev.set(); sys.exit(2)

rows, free = [], 0
for ry in range(MASK_N):
    line = []
    for rx in range(MASK_N):
        ax, ay = to_arena((ORIG[0]+(rx+0.5)*RES)*1000.0,
                          (ORIG[1]+(ry+0.5)*RES)*1000.0)
        ok = (-MARGIN <= ax <= ARENA_W+MARGIN) and (-MARGIN <= ay <= ARENA_H+MARGIN)
        free += ok
        line.append(254 if ok else 0)      # 254 = white = ON the mat = free
    rows.append(line)
with open(PGM, 'wb') as f:
    f.write(b'P5\n# Nav2 keepout for the 1300x1950 carpet. 0 = on the mat (free),\n')
    f.write(b'# 254 = off the mat (keepout). Regenerate if slam_toolbox restarts.\n')
    f.write(f'{MASK_N} {MASK_N}\n255\n'.encode())
    for r_ in reversed(rows):
        f.write(bytes(r_))
with open(YAML, 'w') as f:
    f.write(f"image: arena_keepout.pgm\nmode: scale\nresolution: {RES}\n"
            f"origin: [{ORIG[0]}, {ORIG[1]}, 0.0]\nnegate: 0\n"
            f"occupied_thresh: 0.65\nfree_thresh: 0.196\n")
exp = (ARENA_W+2*MARGIN)*(ARENA_H+2*MARGIN)/1e6
got = free*RES*RES
print(f"\n  mask {MASK_N}x{MASK_N} @ {RES} m over {MASK_N*RES:.1f} m square")
print(f"  free (on the mat): {free} cells = {got:.2f} m2; carpet+margin is "
      f"{exp:.2f} m2  ({100*got/exp:.0f}%)")
if abs(got-exp) > 0.15:
    print("  free area does not match the carpet - REFUSING"); ev.set(); sys.exit(3)
# CARRY THE ZONES ACROSS THE RE-ANCHOR. See the note at the top of this
# function: arena coordinates are only meaningful relative to an anchor, so a
# new anchor must bring them with it or they stop meaning anything.
_zf = os.path.expanduser('~/.fpms_zones.json')
try:
    _old = json.load(open(TF))
    _odx, _ody = _old['dx_mm'], _old['dy_mm']
    _oth = math.radians(_old['theta_deg'])
    # --no-carry: the caller knows the MAP frame has been replaced (home_reset
    # re-anchors slam first), so transforming through it is meaningless. The
    # arena frame is defined by home and the boxes are fixed in the arena, so
    # their arena coordinates are unchanged across a re-anchor to the same
    # home. Carrying them regardless walked M3 to (511, 2218), off the mat.
    _no_carry = '--no-carry' in sys.argv
    if _no_carry:
        print('  zones left as they are (--no-carry: the map frame is new, so '
              'carrying through it would be meaningless)')
    if (not _no_carry) and (abs(_odx - dx) > 1.0 or abs(_ody - dy) > 1.0
                            or abs(math.degrees(_oth - th)) > 0.05):
        _z = json.load(open(_zf))
        _oc, _os_ = math.cos(_oth), math.sin(_oth)
        _nci, _nsi = math.cos(-th), math.sin(-th)
        _moved = {}
        for _k, _v in list(_z.items()):
            if _k.startswith('_'):
                continue
            # old arena -> map (the frame that does not move) -> new arena
            _mx = _oc*_v[0] - _os_*_v[1] + _odx
            _my = _os_*_v[0] + _oc*_v[1] + _ody
            _ux, _uy = _mx - dx, _my - dy
            _nx = _nci*_ux - _nsi*_uy
            _ny = _nsi*_ux + _nci*_uy
            # Keep the third element (measured half-width) and any
            # others: dropping it silently reverted M3 to the 140 mm
            # default and widened its standoff.
            _moved[_k] = [round(_nx), round(_ny)] + list(_v[2:])
            print(f"  zone {_k}: ({_v[0]:.0f},{_v[1]:.0f}) -> "
                  f"({_nx:.0f},{_ny:.0f}) to stay on the same object")
            _z[_k] = _moved[_k]
        if _moved:
            json.dump(_z, open(_zf, 'w'), indent=2)
except FileNotFoundError:
    pass
except Exception as _e:
    print(f"  WARNING: could not carry the zones across the re-anchor: {_e}")

# --keep-frame: rebuild the mask from the EXISTING frame and do not re-derive
# it. make_keepout normally anchors the frame by ASSUMING the rover stands on
# home; fit_pose_from_zones instead measures it against the three fixed
# landmarks. Whichever ran last used to win, and a mask rebuild silently threw
# away a landmark fit that agreed to 2 mm - the next plan then failed. When the
# frame has been measured, respect it.
if '--keep-frame' in sys.argv:
    print('  frame kept as it is (--keep-frame); only the mask was rebuilt')
else:
        json.dump({'source': 'rover_home_pose_operator_heading',
               'laser_yaw_deg': laser_yaw_deg,
               'home_arena': [round(HOME_XY[0], 1), round(HOME_XY[1], 1)], 'home_heading_deg': round(math.degrees(HOME_TH) % 360.0, 2),
               'heading_is_measured': False,
               'map_pose': [round(here[0], 1), round(here[1], 1),
                            round(math.degrees(here[2]), 2)],  # degrees
               'dx_mm': dx, 'dy_mm': dy,
               'theta_deg': math.degrees(th), 'arena_mm': [ARENA_W, ARENA_H],
               'margin_mm': MARGIN, 'free_m2': got,
               'at': time.strftime('%Y-%m-%d %H:%M:%S')}, open(TF, 'w'), indent=2)
print(f"  wrote {PGM}, {YAML}, {TF}")

# --load-map: the mask server reads its PGM once at startup, so a regenerated
# mask needs either a restart (8 s, and it disturbs the planner, the controller
# and the lifecycle manager) or this service call (milliseconds). The costmaps
# already handle a new mask arriving on /keepout_filter_mask.
if '--load-map' in sys.argv:
    from nav2_msgs.srv import LoadMap as _LoadMap
    rq = _LoadMap.Request()
    rq.map_url = YAML
    res = n.call(_LoadMap, '/filter_mask_server/load_map', rq)
    ok_load = res is not None and getattr(res, 'result', 1) == 0
    print('  mask reloaded into the live planner' if ok_load
          else '  WARNING: load_map failed - the planner still has the OLD mask')
    if not ok_load:
        print('  LOAD_MAP_FAILED')

ev.set(); n.destroy_node(); rclpy.shutdown()
