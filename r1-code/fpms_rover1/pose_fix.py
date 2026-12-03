#!/usr/bin/env python3
"""pose_fix - correct dead-reckoning drift against the mapped zones.

THE DRIFT PROBLEM IS NOT AN ODOMETRY PROBLEM.
Better encoders, a better gyro and a better filter all still integrate, and
anything that integrates walks. The cure is an ABSOLUTE reference, and this
arena has three: M3, M1 and M2 do not move. The team's own note says it
plainly - "THE LANDMARKS ARE THE ZONES".

HOW IT WORKS
zone_map reports where each zone appears to be, expressed THROUGH the rover's
believed pose. If the pose has drifted, every zone appears shifted and rotated
by the same amount. So the rigid transform that puts the measured zones back
onto their reference positions IS the pose error, inverted. Solved in closed
form (Kabsch/Umeyama in 2D) - no iteration, no tuning, no gain to get wrong.

WHAT EACH COUNT OF LANDMARKS BUYS
  3+  translation AND rotation, plus a residual that reports its own quality
  2   translation and rotation, but no redundancy - nothing cross-checks it
  1   translation only. A single landmark CANNOT observe rotation, and the
      Rover 2 anchor note says the same; claiming a heading from one point
      would be inventing information.

IT PUBLISHES, IT DOES NOT APPLY.
The correction goes out on /fpms/pose/fix for a human or a mission to act on.
Silently rewriting the pose from a sensor that might be looking at the wrong
object is how a rover ends up confidently lost - and this project has a note
recording exactly that happening.
"""
from __future__ import annotations

import json
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

# Reference positions: where the zones ARE. Parameters, because these are
# still my photo estimates and the team's tape numbers must be able to replace
# them without a rebuild.
DEFAULT_REF = {"M3": (170.0, 1190.0), "M1": (513.0, 1171.0), "M2": (868.0, 1196.0)}


def kabsch_2d(meas, ref):
    """Rigid transform taking `meas` onto `ref`. Returns (dx, dy, dtheta_deg).

    Closed form. Rotation first about the measured centroid, then translation.
    """
    n = len(meas)
    mcx = sum(p[0] for p in meas) / n
    mcy = sum(p[1] for p in meas) / n
    rcx = sum(p[0] for p in ref) / n
    rcy = sum(p[1] for p in ref) / n
    num = den = 0.0
    for (mx, my), (rx, ry) in zip(meas, ref):
        ax, ay = mx - mcx, my - mcy
        bx, by = rx - rcx, ry - rcy
        num += ax * by - ay * bx
        den += ax * bx + ay * by
    th = math.atan2(num, den) if n >= 2 else 0.0
    c, s = math.cos(th), math.sin(th)
    dx = rcx - (c * mcx - s * mcy)
    dy = rcy - (s * mcx + c * mcy)
    return dx, dy, math.degrees(th)


def apply(p, dx, dy, th_deg):
    c, s = math.cos(math.radians(th_deg)), math.sin(math.radians(th_deg))
    return (c * p[0] - s * p[1] + dx, s * p[0] + c * p[1] + dy)


class PoseFix(Node):
    def __init__(self):
        super().__init__('pose_fix')
        for k, (x, y) in DEFAULT_REF.items():
            self.declare_parameter(f'ref_{k}_x', x)
            self.declare_parameter(f'ref_{k}_y', y)
        self.declare_parameter('max_sd_mm', 40.0)
        self.declare_parameter('min_obs', 20)
        self.create_subscription(String, '/fpms/zones', self.on_zones, 10)
        self.pub = self.create_publisher(String, '/fpms/pose/fix', 10)
        self.last = None
        self.create_timer(10.0, self._log)
        self.get_logger().info('pose_fix up: /fpms/zones -> /fpms/pose/fix')

    def _ref(self, name):
        return (float(self.get_parameter(f'ref_{name}_x').value),
                float(self.get_parameter(f'ref_{name}_y').value))

    def on_zones(self, msg):
        try:
            d = json.loads(msg.data)
        except Exception:
            return
        if not d.get('ok'):
            return
        max_sd = float(self.get_parameter('max_sd_mm').value)
        min_obs = int(self.get_parameter('min_obs').value)

        meas, ref, used = [], [], []
        for z in d.get('zones', []):
            if not z.get('found'):
                continue
            # A landmark that has not settled must not steer the pose. An
            # unsettled number dragged into a correction is worse than no
            # correction, because the result still looks authoritative.
            if z.get('n', 0) < min_obs:
                continue
            sd = z.get('sd')
            if sd is None or sd > max_sd:
                continue
            name = z.get('name')
            if name not in DEFAULT_REF:
                continue
            meas.append((z['x'], z['y']))
            ref.append(self._ref(name))
            used.append(name)

        out = {'ok': False, 'used': used, 'n': len(used)}
        if len(used) == 0:
            out['why'] = 'no settled landmark'
        elif len(used) == 1:
            # translation only - one point cannot observe rotation
            dx = ref[0][0] - meas[0][0]
            dy = ref[0][1] - meas[0][1]
            out.update(ok=True, dx=round(dx, 1), dy=round(dy, 1), dtheta=0.0,
                       rotation_observable=False,
                       note='one landmark: translation only, rotation NOT observable')
        else:
            dx, dy, th = kabsch_2d(meas, ref)
            res = [math.dist(apply(m, dx, dy, th), r) for m, r in zip(meas, ref)]
            out.update(ok=True, dx=round(dx, 1), dy=round(dy, 1),
                       dtheta=round(th, 2), rotation_observable=True,
                       residual_mm=[round(v, 1) for v in res],
                       residual_max=round(max(res), 1),
                       redundant=len(used) >= 3,
                       note=('residual is the honest quality measure: large means '
                             'the landmarks disagree, so the fix is not trustworthy'))
        rov = d.get('rover')
        if out.get('ok') and rov:
            cx, cy = apply((rov['x'], rov['y']), out['dx'], out['dy'], out['dtheta'])
            out['rover_before'] = [rov['x'], rov['y'], rov['heading']]
            out['rover_after'] = [round(cx, 1), round(cy, 1),
                                  round(rov['heading'] + out['dtheta'], 1)]
            out['shift_mm'] = round(math.dist((rov['x'], rov['y']), (cx, cy)), 1)
        self.last = out
        self.pub.publish(String(data=json.dumps(out)))

    def _log(self):
        o = self.last
        if not o:
            self.get_logger().info('no zone report yet')
        elif not o.get('ok'):
            self.get_logger().info(f"no fix: {o.get('why')}")
        else:
            r = o.get('residual_max')
            self.get_logger().info(
                f"fix from {o['n']} ({','.join(o['used'])}): "
                f"dx {o['dx']:+.0f} dy {o['dy']:+.0f} dth {o['dtheta']:+.2f} deg"
                + (f" | residual max {r:.0f} mm" if r is not None else " | no residual (1 pt)")
                + (f" | rover would shift {o['shift_mm']:.0f} mm" if 'shift_mm' in o else ""))


def main(args=None):
    rclpy.init(args=args)
    n = PoseFix()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
