#!/usr/bin/env python3
"""record_ref_map.py - capture the FIXED reference point cloud the LiDAR
localiser matches against. Run ONCE, BY A HUMAN, with the rover STATIONARY at
the KNOWN HOME pose.

    ===================================================================
    HOW TO RUN (this is a human procedure, NOT something to automate):
      1. Place Rover 1 physically at HOME: arena (223, 316) mm, heading
         90 deg (nose pointing +y, toward the far side of the arena).
         Confirm it by eye - this pose is TAKEN AS TRUTH.
      2. Make sure /scan_fixed is publishing (scan_fixer running) and the
         rover is NOT MOVING. A moving rover smears the cloud.
      3. On the rover:
             ros2 run fpms_rover1 record_ref_map        # if installed
         or  python3 record_ref_map.py
      4. It accumulates 50 scans (~5 s), writes ~/arena_ref.npz, prints the
         point count and the arena bounds, and exits. Done once; the map is
         fixed thereafter.
    ===================================================================

WHY THIS AND NOT SLAM
slam_toolbox here runs in mapping mode with loop closure off - dead reckoning
with a map drawn on top - so its map drifts without bound (it reported "40 mm
from HOME" with the rover off the mat). The LiDAR localiser instead matches
the live scan against a cloud captured ONCE from a pose a human confirmed.
That is this file's output: the fixed truth, not a living SLAM map.

WHAT IT DOES
Every valid beam of every scan is lifted into the ARENA frame using the known
HOME pose and piled into one cloud:
  * add laser_yaw (the LD19 is mounted +6.0848 deg off the forward axis),
  * DROP self-returns - the rover sees its own cable/standoff in a fixed
    wedge at bearing ~+90..+150 deg (see scan_fixer.py SELF_MIN_MM),
  * DROP non-finite ranges and anything below the min range or above
    range_max,
  * rover-frame point (r*cos b, r*sin b), then rotate by HOME heading and
    translate by HOME position into arena millimetres.

OUTPUT  ~/arena_ref.npz
    pts  : (N, 2) float32, arena millimetres
    home : (3,)  float32, [223, 316, 90]  (x_mm, y_mm, yaw_deg)
"""

import math
import os

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan

# --- the knowns (all exposed as ROS params so no edit is needed to re-home) -
HOME_X_MM = 223.0
HOME_Y_MM = 316.0
HOME_YAW_DEG = 90.0

LASER_YAW_DEG = 6.0848          # added to every beam angle; matches lidar_pose.py
SELF_LO_DEG, SELF_HI_DEG = 90.0, 150.0   # self-return wedge, excluded
MIN_RANGE_MM = 41.0             # D500 reads to ~41 mm; anything nearer is bogus
NUM_SCANS = 50                  # ~5 s at 10 Hz


def yaw_rot(yaw_deg):
    h = math.radians(yaw_deg)
    return math.cos(h), math.sin(h)


class RecordRefMap(Node):
    def __init__(self):
        super().__init__('record_ref_map')
        self.declare_parameter('home_x_mm', HOME_X_MM)
        self.declare_parameter('home_y_mm', HOME_Y_MM)
        self.declare_parameter('home_yaw_deg', HOME_YAW_DEG)
        self.declare_parameter('laser_yaw_deg', LASER_YAW_DEG)
        self.declare_parameter('self_lo_deg', SELF_LO_DEG)
        self.declare_parameter('self_hi_deg', SELF_HI_DEG)
        self.declare_parameter('min_range_mm', MIN_RANGE_MM)
        self.declare_parameter('num_scans', NUM_SCANS)
        self.declare_parameter('scan_topic', '/scan_fixed')
        self.declare_parameter('out_path', os.path.expanduser('~/arena_ref.npz'))

        self.home = (float(self.get_parameter('home_x_mm').value),
                     float(self.get_parameter('home_y_mm').value),
                     float(self.get_parameter('home_yaw_deg').value))
        self.laser_yaw = float(self.get_parameter('laser_yaw_deg').value)
        self.self_lo = float(self.get_parameter('self_lo_deg').value)
        self.self_hi = float(self.get_parameter('self_hi_deg').value)
        self.min_mm = float(self.get_parameter('min_range_mm').value)
        self.want = int(self.get_parameter('num_scans').value)
        self.out_path = str(self.get_parameter('out_path').value)
        topic = str(self.get_parameter('scan_topic').value)

        # Match scan_fixer's QoS: BEST_EFFORT, KEEP_LAST.
        q = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT,
                       history=HistoryPolicy.KEEP_LAST)
        self.sub = self.create_subscription(LaserScan, topic, self.on_scan, q)

        self.chunks = []        # list of (k,2) arrays, arena mm
        self.n_scans = 0
        self.per_scan = []
        self.done = False
        self.get_logger().info(
            'record_ref_map: STATIONARY-AT-HOME capture. home=(%.0f, %.0f) '
            'hdg %.1f deg | %s | want %d scans'
            % (self.home[0], self.home[1], self.home[2], topic, self.want))

    def on_scan(self, m: LaserScan):
        if self.done:
            return
        n = len(m.ranges)
        if n == 0:
            return
        r = np.asarray(m.ranges, dtype=np.float64)          # metres
        idx = np.arange(n, dtype=np.float64)
        ang = m.angle_min + idx * m.angle_increment         # rad, rover
        beam_deg = (np.degrees(ang) + self.laser_yaw + 180.0) % 360.0 - 180.0

        mm = r * 1000.0
        floor_mm = max(self.min_mm, m.range_min * 1000.0)
        valid = (np.isfinite(r) & (mm >= floor_mm)
                 & (r <= m.range_max) & (r > 0.0))
        # DROP the self-return wedge (rover sees its own cable/standoff).
        self_wedge = (beam_deg >= self.self_lo) & (beam_deg <= self.self_hi)
        keep = valid & ~self_wedge
        if not np.any(keep):
            return

        bk = np.radians(beam_deg[keep])
        rk = mm[keep]
        # rover frame: x forward, y left
        xr = rk * np.cos(bk)
        yr = rk * np.sin(bk)
        # lift into the arena frame through the KNOWN HOME pose
        c, s = yaw_rot(self.home[2])
        ax = self.home[0] + c * xr - s * yr
        ay = self.home[1] + s * xr + c * yr

        self.chunks.append(np.column_stack((ax, ay)).astype(np.float32))
        self.per_scan.append(int(rk.size))
        self.n_scans += 1
        if self.n_scans % 10 == 0:
            self.get_logger().info('  %d/%d scans (%d pts last scan)'
                                   % (self.n_scans, self.want, rk.size))
        if self.n_scans >= self.want:
            self.finish()

    def finish(self):
        self.done = True
        pts = (np.vstack(self.chunks).astype(np.float32)
               if self.chunks else np.zeros((0, 2), np.float32))
        home = np.array(self.home, dtype=np.float32)
        np.savez(self.out_path, pts=pts, home=home)

        if pts.shape[0]:
            xmin, ymin = pts.min(axis=0)
            xmax, ymax = pts.max(axis=0)
            avg = sum(self.per_scan) / max(1, len(self.per_scan))
            self.get_logger().info(
                'SAVED %s: %d points from %d scans (avg %.0f pts/scan).'
                % (self.out_path, pts.shape[0], self.n_scans, avg))
            self.get_logger().info(
                'arena bounds covered: x [%.0f, %.0f] mm  y [%.0f, %.0f] mm'
                % (xmin, xmax, ymin, ymax))
            self.get_logger().info(
                'home recorded: (%.0f, %.0f) hdg %.1f deg'
                % (home[0], home[1], home[2]))
        else:
            self.get_logger().error(
                'SAVED %s with ZERO points - was /scan_fixed publishing and '
                'were all beams self-returns/invalid? Nothing to match.'
                % self.out_path)
        # tear down the spin loop in main()
        rclpy.try_shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = RecordRefMap()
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
