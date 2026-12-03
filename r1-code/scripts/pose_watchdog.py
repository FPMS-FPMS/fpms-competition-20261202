#!/usr/bin/env python3
"""pose_watchdog.py - guarantee the map is never CONFIDENTLY WRONG.

    ros2 run fpms_rover1 pose_watchdog     # if installed
    python3 pose_watchdog.py

THE FAILURE THIS CATCHES
The fused pose is dead-reckoning-heavy and has, this session, INVERTED: the
board's fused yaw ran backwards, so the map said "forward" while the rover
drove backward (see odom_node.py att_yaw_sign). A pose that is confidently
wrong is worse than one that is obviously missing - it drives accurately onto
the wrong point. The LiDAR fix, when its confidence is adequate, is ground
truth. So this node continuously compares the two and, when a confident LiDAR
disagrees with the fused pose beyond threshold for longer than a debounce,
raises a loud alert and drops a "pose not OK" flag.

SUBSCRIBES  (QoS BEST_EFFORT depth 20, to match the sibling publishers)
    /fpms/pose              geometry_msgs/PoseWithCovarianceStamped  FUSED, metres, frame map
    /fpms/lidar_pose        geometry_msgs/PoseWithCovarianceStamped  LiDAR, metres, frame map
    /fpms/lidar_pose_score  std_msgs/Float32                         higher == more confident

PUBLISHES
    /fpms/pose_alert        std_msgs/String   JSON, only while an alert is active
                            {disagreement_mm, disagreement_deg,
                             lidar_pose:[x_mm,y_mm,yaw_deg],
                             fused_pose:[x_mm,y_mm,yaw_deg],
                             verdict:'TRUST_LIDAR'}
    /fpms/pose_ok           std_msgs/Bool     False whenever an alert is active,
                                              True otherwise (published steadily)

The decision itself lives in pose_compare.compare_poses so it can be unit
tested offline with no ROS (test_pose_compare.py). This file is only the
plumbing, the debounce and the staleness guard.
"""

import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import Bool, Float32, String

try:
    # when installed as part of the fpms_rover1 package
    from fpms_rover1.pose_compare import (compare_poses, wrap_deg,
                                          DISAGREE_MM, DISAGREE_DEG, SCORE_MIN)
except ImportError:
    # when run as a standalone script from this directory
    from pose_compare import (compare_poses, wrap_deg,
                              DISAGREE_MM, DISAGREE_DEG, SCORE_MIN)

# Debounce: the disagreement must persist this long before we shout. A single
# late/odd sample must not trip the alarm; real drift or an inversion stays.
HOLD_S = 0.5
# Inputs older than this cannot be compared - a stale pose is not a
# disagreement, it is missing data, so we go quiet rather than alert.
STALE_S = 1.0
# How often we evaluate and publish pose_ok.
TICK_HZ = 10.0


def yaw_deg_of(q):
    return math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                   1.0 - 2.0 * (q.y * q.y + q.z * q.z)))


class PoseWatchdog(Node):
    def __init__(self):
        super().__init__('pose_watchdog')
        self.declare_parameter('disagree_mm', DISAGREE_MM)
        self.declare_parameter('disagree_deg', DISAGREE_DEG)
        self.declare_parameter('score_min', SCORE_MIN)
        self.declare_parameter('hold_s', HOLD_S)
        self.declare_parameter('stale_s', STALE_S)

        self.disagree_mm = float(self.get_parameter('disagree_mm').value)
        self.disagree_deg = float(self.get_parameter('disagree_deg').value)
        self.score_min = float(self.get_parameter('score_min').value)
        self.hold_s = float(self.get_parameter('hold_s').value)
        self.stale_s = float(self.get_parameter('stale_s').value)

        q = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT,
                       history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(PoseWithCovarianceStamped, '/fpms/pose',
                                 self.on_fused, q)
        self.create_subscription(PoseWithCovarianceStamped, '/fpms/lidar_pose',
                                 self.on_lidar, q)
        self.create_subscription(Float32, '/fpms/lidar_pose_score',
                                 self.on_score, q)

        self.pub_alert = self.create_publisher(String, '/fpms/pose_alert', 10)
        self.pub_ok = self.create_publisher(Bool, '/fpms/pose_ok', 10)

        self.fused = None       # (x_m, y_m, yaw_deg)
        self.fused_t = 0.0
        self.lidar = None
        self.lidar_t = 0.0
        self.score = None
        self.score_t = 0.0

        self.bad_since = None   # when the disagreement first appeared
        self.alerting = False

        self.create_timer(1.0 / TICK_HZ, self.tick)
        self.create_timer(5.0, self.report)
        self.get_logger().info(
            'pose_watchdog up: /fpms/pose vs /fpms/lidar_pose | thresholds '
            '%.0f mm / %.1f deg, score>=%.2f, hold %.1fs'
            % (self.disagree_mm, self.disagree_deg, self.score_min,
               self.hold_s))

    # -- inputs ------------------------------------------------------------
    def on_fused(self, m):
        p = m.pose.pose
        self.fused = (p.position.x, p.position.y, yaw_deg_of(p.orientation))
        self.fused_t = time.time()

    def on_lidar(self, m):
        p = m.pose.pose
        self.lidar = (p.position.x, p.position.y, yaw_deg_of(p.orientation))
        self.lidar_t = time.time()

    def on_score(self, m):
        self.score = float(m.data)
        self.score_t = time.time()

    # -- evaluation --------------------------------------------------------
    def tick(self):
        now = time.time()
        have = (self.fused is not None and self.lidar is not None
                and self.score is not None)
        fresh = (have
                 and (now - self.fused_t) < self.stale_s
                 and (now - self.lidar_t) < self.stale_s
                 and (now - self.score_t) < self.stale_s)

        if not fresh:
            # Missing or stale data is not a disagreement. Hold fire, keep the
            # OK flag True (nothing proven wrong), and reset the debounce.
            self.bad_since = None
            if self.alerting:
                self.alerting = False
                self.get_logger().info(
                    'pose_watchdog: inputs went stale - alert cleared, '
                    'cannot compare')
            self.publish_ok(True)
            return

        mm, deg, alert = compare_poses(
            self.fused, self.lidar, self.score,
            disagree_mm=self.disagree_mm,
            disagree_deg=self.disagree_deg,
            score_min=self.score_min)

        if not alert:
            if self.alerting:
                self.get_logger().info(
                    'pose_watchdog: poses re-agree (%.0f mm / %.1f deg) - '
                    'alert cleared' % (mm, deg))
            self.bad_since = None
            self.alerting = False
            self.publish_ok(True)
            return

        # A disagreement is present. Debounce it.
        if self.bad_since is None:
            self.bad_since = now
        held = now - self.bad_since
        if held < self.hold_s:
            # suspected but not yet confirmed - stay OK until it persists
            self.publish_ok(not self.alerting and True)
            return

        # Confirmed: LiDAR is confident and the fused pose disagrees, for
        # longer than the debounce. Shout.
        self.fire_alert(mm, deg)

    def fire_alert(self, mm, deg):
        lx, ly, lyaw = self.lidar
        fx, fy, fyaw = self.fused
        payload = {
            'disagreement_mm': round(mm, 1),
            'disagreement_deg': round(deg, 2),
            'lidar_pose': [round(lx * 1000.0, 1), round(ly * 1000.0, 1),
                           round(wrap_deg(lyaw), 2)],
            'fused_pose': [round(fx * 1000.0, 1), round(fy * 1000.0, 1),
                           round(wrap_deg(fyaw), 2)],
            'verdict': 'TRUST_LIDAR',
            'score': round(float(self.score), 3),
            'stamp': time.strftime('%Y-%m-%d %H:%M:%S'),
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.pub_alert.publish(msg)
        self.publish_ok(False)
        # WARN loudly, but not 10x a second once already alerting.
        if not self.alerting:
            self.get_logger().warn(
                'POSE DISAGREEMENT: fused vs LiDAR %.0f mm / %.1f deg '
                '(LiDAR score %.2f). TRUST_LIDAR. fused=(%.0f,%.0f,%.1f) '
                'lidar=(%.0f,%.0f,%.1f) [mm,deg]'
                % (mm, deg, self.score,
                   fx * 1000, fy * 1000, wrap_deg(fyaw),
                   lx * 1000, ly * 1000, wrap_deg(lyaw)))
        self.alerting = True

    def publish_ok(self, ok):
        b = Bool()
        b.data = bool(ok)
        self.pub_ok.publish(b)

    def report(self):
        if self.fused is None or self.lidar is None:
            self.get_logger().info(
                'pose_watchdog idle: fused=%s lidar=%s score=%s'
                % (self.fused is not None, self.lidar is not None,
                   self.score))
            return
        mm, deg, _ = compare_poses(self.fused, self.lidar,
                                   self.score if self.score is not None else 0.0,
                                   disagree_mm=self.disagree_mm,
                                   disagree_deg=self.disagree_deg,
                                   score_min=self.score_min)
        self.get_logger().info(
            'pose_watchdog: %.0f mm / %.1f deg apart, score=%s, %s'
            % (mm, deg, self.score,
               'ALERTING' if self.alerting else 'ok'))


def main(args=None):
    rclpy.init(args=args)
    node = PoseWatchdog()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
