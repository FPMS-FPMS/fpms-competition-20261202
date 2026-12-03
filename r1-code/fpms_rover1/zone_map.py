#!/usr/bin/env python3
"""zone_map - measure the three zones USING THE MAP.

THE CHANGE THAT MATTERS
The first version clustered everything and hoped three markers fell out. They
did not: M1 and M2 sit inside a continuous 185-degree arc of returns and fuse
into one 730 mm blob, and no gate or link distance separates them - swept from
1200..1512 mm and 150..90 mm, every combination gave the same answer.

This version works the other way round, scan-TO-MAP: the map already says
roughly where each zone is, so for each one it gathers the returns near that
place and measures their centroid. Separating M1 from M2 is then never
required - they are looked up independently. This is the approach the team's
own notes settled on ("scan-to-map localisation"), and it is why it works
where clustering cannot.

LAYOUT, from the operator: M3 is the marker IN FRONT of Rover 1, M1 is to its
right, M2 right again.

Each zone reports:
  measured position, accumulated over scans, with its SPREAD
  the offset from where the map expected it
  how many returns support it
A zone with no returns near it reports MISSING rather than a fabricated point.
"""
from __future__ import annotations

import json
import math
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

# The map's expectation. M3 is the one in front of Rover 1, M1 to its right,
# M2 right again. These are starting points to search AROUND, not answers.
EXPECT = {"M3": (170.0, 1190.0), "M1": (513.0, 1171.0), "M2": (868.0, 1196.0)}

SEARCH_MM = 260.0     # how far from the expected point to accept returns
MIN_RETURNS = 3
SELF_MM = 170.0       # closer than this is our own body


def yaw_deg(q):
    return math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                   1.0 - 2.0 * (q.y * q.y + q.z * q.z)))


class Acc:
    """Running mean and spread. The spread is the point: a number without one
    is how this project previously trusted a constant that was 22% wrong."""

    def __init__(self):
        self.n = 0
        self.mx = self.my = 0.0
        self.sx = self.sy = 0.0
        self.misses = 0

    def add(self, x, y):
        self.n += 1
        dx, dy = x - self.mx, y - self.my
        self.mx += dx / self.n
        self.my += dy / self.n
        self.sx += dx * (x - self.mx)
        self.sy += dy * (y - self.my)

    @property
    def sd(self):
        if self.n < 2:
            return float('nan')
        return math.sqrt(max(0.0, (self.sx + self.sy) / (self.n - 1)))


class ZoneMap(Node):
    def __init__(self):
        super().__init__('zone_map')
        self.declare_parameter('search_mm', SEARCH_MM)
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.lock = threading.Lock()
        self.scan = None
        self.pose = None
        self.acc = {k: Acc() for k in EXPECT}
        self.scans = 0
        self.create_subscription(LaserScan, 'scan', self._scan, qos)
        self.create_subscription(PoseStamped, 'rover/arena_pose', self._pose, qos)
        self.pub = self.create_publisher(String, '/fpms/zones', 10)
        self.create_timer(0.5, self.tick)
        self.create_timer(10.0, self._log)
        self.get_logger().info('zone_map (scan-to-map) up -> /fpms/zones')

    def _scan(self, m):
        with self.lock:
            self.scan = m

    def _pose(self, m):
        with self.lock:
            self.pose = (m.pose.position.x, m.pose.position.y,
                         yaw_deg(m.pose.orientation))

    def _world(self, scan, pose):
        px, py, ph = pose
        out = []
        for i, r in enumerate(scan.ranges):
            if not (math.isfinite(r) and scan.range_min < r < scan.range_max):
                continue
            rmm = r * 1000.0
            if rmm < SELF_MM:
                continue
            th = math.radians(ph) + scan.angle_min + i * scan.angle_increment
            out.append((px + rmm * math.cos(th), py + rmm * math.sin(th)))
        return out

    def tick(self):
        with self.lock:
            scan, pose = self.scan, self.pose
        if scan is None or pose is None:
            self.pub.publish(String(data=json.dumps(
                {'ok': False, 'why': 'waiting for scan and pose'})))
            return
        pts = self._world(scan, pose)
        self.scans += 1
        rad = float(self.get_parameter('search_mm').value)

        zones = []
        for name, (ex, ey) in EXPECT.items():
            a = self.acc[name]
            # ANCHOR THE WINDOW ON THE MAP, NEVER ON THE RUNNING ESTIMATE.
            # Letting it follow the estimate is positive feedback: the window
            # creeps toward whatever clutter is at its edge, pulls the mean
            # with it, and the window moves again. Measured doing exactly
            # that - M3 walked (231,1242) -> (272,1256) over 80 scans, its
            # offset growing 80 -> 121 mm while its spread grew too. A fixed
            # anchor cannot run away; if the true marker is outside the
            # window the honest answer is MISSING, not a drifting point.
            cx, cy = ex, ey
            near = [(x, y) for x, y in pts if math.dist((x, y), (cx, cy)) <= rad]
            if len(near) >= MIN_RETURNS:
                mx = sum(p[0] for p in near) / len(near)
                my = sum(p[1] for p in near) / len(near)
                a.add(mx, my)
                zones.append({
                    'name': name, 'found': True,
                    'x': round(a.mx, 1), 'y': round(a.my, 1),
                    'sd': (None if math.isnan(a.sd) else round(a.sd, 1)),
                    'n': a.n, 'returns': len(near),
                    'expect_x': ex, 'expect_y': ey,
                    'off_x': round(a.mx - ex, 1), 'off_y': round(a.my - ey, 1),
                    'off': round(math.dist((a.mx, a.my), (ex, ey)), 1),
                    'spread_mm': round(
                        max(math.dist(p, (mx, my)) for p in near), 1),
                })
            else:
                a.misses += 1
                zones.append({'name': name, 'found': False,
                              'returns': len(near), 'misses': a.misses,
                              'expect_x': ex, 'expect_y': ey})
        px, py, ph = pose
        self.pub.publish(String(data=json.dumps({
            'ok': True, 'scans': self.scans, 'search_mm': rad,
            'rover': {'x': round(px, 1), 'y': round(py, 1), 'heading': round(ph, 1)},
            'zones': zones,
            'method': 'scan-to-map: each zone measured in its own window, so '
                      'M1 and M2 never have to be separated from each other',
        })))

    def _log(self):
        bits = []
        for name in ('M3', 'M1', 'M2'):
            a = self.acc[name]
            if a.n >= 2:
                ex, ey = EXPECT[name]
                bits.append(f'{name} ({a.mx:.0f},{a.my:.0f}) sd {a.sd:.0f} '
                            f'off {math.dist((a.mx, a.my), (ex, ey)):.0f} n{a.n}')
            else:
                bits.append(f'{name} MISSING')
        self.get_logger().info(f'{self.scans} scans | ' + ' | '.join(bits))


def main(args=None):
    rclpy.init(args=args)
    n = ZoneMap()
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
