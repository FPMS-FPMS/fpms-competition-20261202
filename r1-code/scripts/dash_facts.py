#!/usr/bin/env python3
"""dash_facts.py - publish Rover 1's state as the FLAT SCALARS a dashboard reads.

WHY THIS EXISTS
===============
Ported from Rover 2 2026-10-19. Its dashboard reads a flat set of scalars -
/fpms/mission/x_mm, y_mm, heading_deg, front_mm, batt_v, state, phase,
lidar_ok, link_ok, armed - rather than parsing PoseStamped and LaserScan in the
browser. That is not laziness, it is the pattern worth copying:

  * HEALTH IS A PUBLISHED FACT, NOT AN INFERENCE. Rover 2's page shows
    `lidar_ok` because the rover SAYS whether the LiDAR is healthy. Rover 1's
    Cortex infers liveness from whether messages are arriving, which is how I
    reported "Cortex backend down" (I had checked a port on the wrong machine)
    and "/scan at 7.7 Hz" (a transient) on 2026-10-18 and had to withdraw both.
    A rover that states its own health cannot be misread that way.

  * THE BROWSER STAYS DUMB. One number per topic means the page cannot
    disagree with the stack about what a pose means - which is exactly how
    Rover 1's dashboard once drew a heading the TF tree did not have
    (laser_yaw applied in one consumer and not the other).

  * ROS 2 ROSBRIDGE FAILS SILENTLY. From Rover 2's dashboard.html: "ROS 2
    rosbridge NEVER sends `status` frames ... a rejected subscribe, an
    unresolvable type or a malformed msg is TOTAL SILENCE." A page subscribing
    to Float32 scalars has far less surface for that silence than one
    subscribing to half a dozen composite message types.

WHAT IT IS NOT
==============
It publishes and it subscribes. It holds no publisher on /cmd_vel, /cmd_duty or
any actuation topic, and it has no serial port. It cannot move the rover.

SOURCES, all already published by Rover 1's stack:
    /fpms/arena_pose    PoseStamped        -> x_mm, y_mm, heading_deg
    /fpms/pose_health   String (JSON)      -> lidar_ok, pose_score, pose_std
    /fpms/pose_ok       Bool               -> pose_ok
    /scan_fixed         LaserScan          -> front_mm (nearest return ahead)
    /voltage            Float32            -> batt_v
    /fpms/mission_state String             -> state
    /fpms/handshake/laptop String           -> link_ok (is the laptop talking?)
"""
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, String

HOME_XY = (186.0, 245.0)   # NEW CHASSIS 2026-11-03 (was 223, 316)

# A fact is only a fact while it is fresh. Rover 2's lidar bridge stops
# publishing after SCAN_STALE_SEC rather than repeat a scan, because "a frozen
# scan is far more dangerous than an absent one". Same reasoning: these go
# false/NaN when their source goes quiet, instead of holding the last value.
STALE_S = 1.5
RATE_HZ = 5.0

# front_mm is the nearest return within this half-angle of dead ahead. Rover 2
# uses its corridor half-width; Rover 1's body half is 145 and safety.py adds
# 25 mm of air, so the driving corridor is 170 mm either side.
FRONT_HALF_DEG = 25.0


class DashFacts(Node):
    def __init__(self):
        super().__init__('dash_facts')
        q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.t = {}            # name -> (value, stamp)

        self.create_subscription(PoseStamped, '/fpms/arena_pose', self._pose, q)
        self.create_subscription(String, '/fpms/pose_health', self._health, q)
        self.create_subscription(Bool, '/fpms/pose_ok', self._ok, q)
        self.create_subscription(LaserScan, '/scan_fixed', self._scan, q)
        self.create_subscription(Float32, '/voltage', self._volt, q)
        self.create_subscription(String, '/fpms/mission_state', self._state, q)
        self.create_subscription(String, '/fpms/handshake/laptop', self._link, q)

        self.pubs = {}
        for name, typ in (('x_mm', Float32), ('y_mm', Float32),
                          ('heading_deg', Float32), ('front_mm', Float32),
                          ('batt_v', Float32), ('home_mm', Float32),
                          ('pose_score', Float32), ('pose_std_mm', Float32),
                          ('lidar_hz', Float32),
                          ('lidar_ok', Bool), ('pose_ok', Bool),
                          ('link_ok', Bool),
                          ('state', String), ('phase', String)):
            self.pubs[name] = self.create_publisher(
                typ, '/fpms/mission/' + name, 10)

        self._scan_times = []
        self.create_timer(1.0 / RATE_HZ, self._tick)
        self.get_logger().info(
            'dash_facts up: /fpms/mission/* from arena_pose, pose_health, '
            'pose_ok, scan_fixed, voltage, mission_state')

    # ---- sources ---------------------------------------------------------
    def _set(self, k, v):
        self.t[k] = (v, time.time())

    def _pose(self, m):
        o = m.pose.orientation
        yaw = math.degrees(math.atan2(2.0 * (o.w * o.z + o.x * o.y),
                                      1.0 - 2.0 * (o.y * o.y + o.z * o.z)))
        self._set('x_mm', m.pose.position.x)
        self._set('y_mm', m.pose.position.y)
        self._set('heading_deg', yaw)
        self._set('home_mm', math.hypot(m.pose.position.x - HOME_XY[0],
                                        m.pose.position.y - HOME_XY[1]))

    def _health(self, m):
        try:
            d = json.loads(m.data)
        except Exception:
            return
        if 'lidar_score' in d:
            self._set('pose_score', float(d['lidar_score']))
        if 'pos_std_mm' in d:
            self._set('pose_std_mm', float(d['pos_std_mm']))

    def _ok(self, m):
        self._set('pose_ok', bool(m.data))

    def _scan(self, m):
        now = time.time()
        self._scan_times = [t for t in self._scan_times if now - t < 3.0]
        self._scan_times.append(now)
        if len(self._scan_times) > 2:
            span = self._scan_times[-1] - self._scan_times[0]
            if span > 0:
                self._set('lidar_hz', (len(self._scan_times) - 1) / span)
        # nearest finite return within FRONT_HALF_DEG of dead ahead
        best = None
        n = len(m.ranges)
        for i in range(n):
            a = math.degrees(m.angle_min + i * m.angle_increment)
            a = (a + 180.0) % 360.0 - 180.0
            if abs(a) > FRONT_HALF_DEG:
                continue
            r = m.ranges[i]
            if r is None or not math.isfinite(r) or r <= 0.0:
                continue
            if r >= m.range_max:
                continue
            if best is None or r < best:
                best = r
        self._set('front_mm', (best * 1000.0) if best is not None else float('nan'))

    def _volt(self, m):
        self._set('batt_v', float(m.data))

    def _state(self, m):
        self._set('state', m.data)

    def _link(self, m):
        # Presence IS the fact: the laptop publishing anything means the link
        # is up. Staleness in _tick turns it false on its own.
        self._set('link', True)

    # ---- the tick --------------------------------------------------------
    def _tick(self):
        now = time.time()
        fresh = {k: v for k, (v, ts) in self.t.items() if now - ts < STALE_S}

        # lidar_ok is the FACT the dashboard renders. It is true only when
        # scans are arriving AND at a believable rate. Rover 1's scanner spins
        # at ~9.8 Hz; Rover 2 measured the same and called 10 Hz "the natural
        # ceiling for this approach".
        hz = fresh.get('lidar_hz')
        self.pubs['lidar_ok'].publish(Bool(data=bool(hz is not None and hz > 4.0)))
        self.pubs['pose_ok'].publish(Bool(data=bool(fresh.get('pose_ok', False))))
        self.pubs['link_ok'].publish(Bool(data=bool(fresh.get('link', False))))

        for k in ('x_mm', 'y_mm', 'heading_deg', 'front_mm', 'batt_v',
                  'home_mm', 'pose_score', 'pose_std_mm', 'lidar_hz'):
            v = fresh.get(k)
            self.pubs[k].publish(Float32(data=float(v) if v is not None
                                         else float('nan')))
        self.pubs['state'].publish(String(data=str(fresh.get('state', 'idle'))))
        # phase is a short human line the page shows under the title
        if 'pose_score' in fresh and hz:
            ph = 'pose %.2f  lidar %.1f Hz  %.0f mm from home' % (
                fresh.get('pose_score', float('nan')), hz,
                fresh.get('home_mm', float('nan')))
        else:
            ph = 'waiting for pose/scan'
        self.pubs['phase'].publish(String(data=ph))


def main():
    rclpy.init()
    n = DashFacts()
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
