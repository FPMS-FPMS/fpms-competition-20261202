#!/usr/bin/env python3
"""fpms_depth_scan - DEPTH-CAMERA OBSTACLES AS A ROS 2 SCAN, merged with the LiDAR (Rover 1, 2026-11-21).

Operator 2026-11-21: "apply first-hand depth camera steering in ROS 2, then merge all the sensor modalities".
Rover 1's LiDAR passes OVER most props (the maple and the orange tree show as a few points, the moss rocks and Rover 2
not at all), so the planner and the guards plan around a fraction of each obstacle. The Orbbec Gemini 2 sees them whole.

  /camera/depth/image_raw (16UC1 mm, aligned to colour) + /camera/depth/camera_info
    -> 3-D points in the rover frame (calibrated mount: ~/.fpms_camera_mount.json - height, pitch, roll, lens offset
       and yaw from the scanner)
    -> keep what stands H_MIN..H_MAX above the floor (an obstacle the body can hit; the carpet and the ceiling are not)
    -> nearest point per bearing
  publishes  /scan_depth   LaserScan, in the LiDAR's own frame and angle grid (the depth camera's ~85 deg only)
             /scan_merged  LaserScan = per bearing, the NEARER of /scan_fixed and /scan_depth - one obstacle picture
  SHADOW: nothing drives on these yet; the planner / guards switch to /scan_merged behind a flag after they are checked.

LEAVES (operator 2026-11-21: "~150 mm, brush is OK" - the trunk and the pot keep the full gap): a point the camera sees
at canopy height (>= LEAF_MIN_H_MM) in a leaf colour (red / orange / yellow / green) is reported LEAF_ALLOW_MM closer
to its own plant's centre (the middle of its connected leaf cluster, seen from above). Every planner / guard clearance
then gives leaves LEAF_ALLOW_MM less room than solid things, with no change to the mission's clearance code. The
LiDAR's own returns (trunk, pot) and everything not leaf-coloured (Rover 2, rocks, walls) are never moved.
"""
import json
import math
import os
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, LaserScan

MOUNT_F = os.path.expanduser('~/.fpms_camera_mount.json')
LASER_YAW_DEG = 6.0848          # the LiDAR is mounted this far left of the body's forward axis (fpms LASER_YAW)
H_MIN_MM, H_MAX_MM = 35.0, 450.0
R_MIN_MM, R_MAX_MM = 120.0, 3000.0
SELF_X_MM, SELF_Y_MM = 260.0, 200.0   # the rover's own front (spray nozzle at ~160 mm, +17 deg) - the LiDAR covers it
LEAF_ALLOW_MM = 40.0            # 190 mm planned clearance -> 150 mm from leaves
LEAF_MIN_H_MM = 120.0           # canopy height: below it (moss rocks, pots, the carpet) nothing is a leaf
LEAF_HSV = (-10.0, 80.0, 70.0, 35.0)   # hue lo / hi (OpenCV 0-180, red wraps below 0), sat min, val min
LEAF_CELL_MM = 20.0             # top-down grid that groups leaf points into plants
MAX_HZ = 5.0                    # 2026-11-21: the board is the flight computer (load 3, 65 C) - 15 Hz cost 35% of a core
STEP = 4                        # every 4th pixel: 160 x 120 points per frame


class DepthScan(Node):
    def __init__(self):
        super().__init__('fpms_depth_scan')
        m = json.load(open(MOUNT_F))
        self.h = float(m.get('height_mm', 238.1))
        self.pitch = math.radians(float(m.get('pitch_down_deg', 3.58)))
        self.roll = math.radians(float(m.get('roll_deg', 0.0)))
        self.fwd = float(m.get('lens_fwd_mm', 21.0))
        self.left = float(m.get('lens_left_mm', 25.9))
        self.yaw = math.radians(float(m.get('yaw_left_deg', 2.27)))
        self.K = None
        self.lidar = None
        self.depth_bins = None         # (angles_laser_rad, ranges_m) of the last depth frame
        self.pub_d = self.create_publisher(LaserScan, '/scan_depth', 5)
        self.pub_m = self.create_publisher(LaserScan, '/scan_merged', 5)
        self.create_subscription(CameraInfo, '/camera/depth/camera_info', self.on_info, 5)
        self.create_subscription(Image, '/camera/depth/image_raw', self.on_depth, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/color/image_raw', self.on_color, qos_profile_sensor_data)
        self.color = None
        self.n_leaf = 0
        self.create_subscription(LaserScan, '/scan_fixed', self.on_scan, qos_profile_sensor_data)
        self.n_depth = 0
        self.t_last = 0.0
        self._rays = None              # (h, w, K) -> sampled pixel rays, computed once
        self.create_timer(5.0, self.status)

    def status(self):
        self.get_logger().info('depth frames %d | lidar %s | colour %s | leaf points last frame %d'
                               % (self.n_depth, 'yes' if self.lidar is not None else 'no',
                                  'yes' if self.color is not None else 'no', self.n_leaf))

    def on_color(self, m):
        self.color = m

    def leaf_mask(self, h, w):
        """Leaf-coloured pixels at the depth samples (rows/cols every STEP), or None without a matching colour frame."""
        c = self.color
        if c is None or c.height != h or c.width != w or c.encoding not in ('rgb8', 'bgr8'):
            return None
        img = np.frombuffer(c.data, dtype=np.uint8).reshape(c.height, c.step)[:, :c.width * 3].reshape(c.height, c.width, 3)
        hsv = cv2.cvtColor(np.ascontiguousarray(img[0:h:STEP, 0:w:STEP]),
                           cv2.COLOR_RGB2HSV if c.encoding == 'rgb8' else cv2.COLOR_BGR2HSV)
        hue = hsv[..., 0].astype(np.float32)
        hue = np.where(hue > 170.0, hue - 180.0, hue)
        lo, hi, smin, vmin = LEAF_HSV
        return (hue >= lo) & (hue <= hi) & (hsv[..., 1] >= smin) & (hsv[..., 2] >= vmin)

    def shrink_leaves(self, bx, by, leaf):
        """Move each leaf point LEAF_ALLOW_MM toward the centre of its plant (connected leaf cells seen from above)."""
        if not leaf.any():
            return bx, by
        lx, ly = bx[leaf], by[leaf]
        ix = np.clip((lx / LEAF_CELL_MM).astype(int), 0, 199)
        iy = np.clip(((ly + 2000.0) / LEAF_CELL_MM).astype(int), 0, 199)
        grid = np.zeros((200, 200), np.uint8)
        grid[ix, iy] = 1
        grid = cv2.dilate(grid, np.ones((3, 3), np.uint8))
        nlab, lab = cv2.connectedComponents(grid, connectivity=8)
        pl = lab[ix, iy]
        cxs = np.bincount(pl, weights=lx, minlength=nlab) / np.maximum(np.bincount(pl, minlength=nlab), 1)
        cys = np.bincount(pl, weights=ly, minlength=nlab) / np.maximum(np.bincount(pl, minlength=nlab), 1)
        dx, dy = cxs[pl] - lx, cys[pl] - ly
        dist = np.hypot(dx, dy)
        step = np.minimum(dist, LEAF_ALLOW_MM) / np.maximum(dist, 1e-6)
        bx, by = bx.copy(), by.copy()
        bx[leaf], by[leaf] = lx + dx * step, ly + dy * step
        return bx, by

    def on_info(self, m):
        self.K = (m.k[0], m.k[2], m.k[4], m.k[5])          # fx, cx, fy, cy

    def body_points(self, d_mm):
        fx, cx, fy, cy = self.K
        h, w = d_mm.shape
        key = (h, w, self.K)
        if self._rays is None or self._rays[0] != key:
            vs, us = np.mgrid[0:h:STEP, 0:w:STEP]
            self._rays = (key, (us - cx) / fx, (vs - cy) / fy)
        _, xr, yr = self._rays
        Z = d_mm[0:h:STEP, 0:w:STEP].astype(np.float32)
        ok = (Z > 0)
        self._ok = ok
        Z = Z[ok]
        X = xr[ok] * Z                  # optical: x right, y down, z forward
        Y = yr[ok] * Z
        # level the camera: roll about z, then pitch (camera tilted DOWN by `pitch`)
        cr, sr = math.cos(self.roll), math.sin(self.roll)
        X, Y = cr * X - sr * Y, sr * X + cr * Y
        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        fwd = cp * Z - sp * Y           # forward along the floor
        down = sp * Z + cp * Y          # downward from the lens
        up = self.h - down              # height above the floor
        left = -X
        # camera -> rover body (scanner origin): the lens yaw and offsets
        cy_, sy_ = math.cos(self.yaw), math.sin(self.yaw)
        bx = cy_ * fwd - sy_ * left + self.fwd
        by = sy_ * fwd + cy_ * left + self.left
        return bx, by, up

    def on_depth(self, m):
        if self.K is None or m.encoding not in ('16UC1', 'mono16'):
            return
        now = time.monotonic()
        if now - self.t_last < 1.0 / MAX_HZ:
            return
        self.t_last = now
        d = np.frombuffer(m.data, dtype=np.uint16).reshape(m.height, m.step // 2)[:, :m.width]
        bx, by, up = self.body_points(d)
        keep = (up > H_MIN_MM) & (up < H_MAX_MM) & ~((bx < SELF_X_MM) & (np.abs(by) < SELF_Y_MM))   # not the rover's own nozzle / tube
        lm = self.leaf_mask(m.height, m.width)
        if lm is not None:
            leaf = lm[self._ok] & keep & (up >= LEAF_MIN_H_MM)
            self.n_leaf = int(leaf.sum())
            bx, by = self.shrink_leaves(bx, by, leaf)
        r = np.hypot(bx[keep], by[keep])
        a = np.arctan2(by[keep], bx[keep]) - math.radians(LASER_YAW_DEG)     # into the LiDAR's frame
        sel = (r > R_MIN_MM) & (r < R_MAX_MM)
        self.depth_bins = (a[sel], r[sel] / 1000.0)
        self.n_depth += 1
        if self.lidar is not None:
            self.publish(self.lidar)

    def on_scan(self, m):
        self.lidar = m

    def publish(self, ref):
        """/scan_depth and /scan_merged on the LiDAR's own angle grid."""
        n = len(ref.ranges)
        if n == 0 or self.depth_bins is None:
            return
        a, r = self.depth_bins
        idx = np.round((a - ref.angle_min) / ref.angle_increment).astype(int) % n
        dep = np.full(n, np.inf)
        np.minimum.at(dep, idx, r)
        lid = np.array(ref.ranges, dtype=np.float64)
        lid[~np.isfinite(lid) | (lid <= 0)] = np.inf
        merged = np.minimum(lid, dep)
        for pub, arr in ((self.pub_d, dep), (self.pub_m, merged)):
            s = LaserScan()
            s.header = ref.header
            s.header.stamp = self.get_clock().now().to_msg()
            s.angle_min, s.angle_max, s.angle_increment = ref.angle_min, ref.angle_max, ref.angle_increment
            s.time_increment, s.scan_time = ref.time_increment, ref.scan_time
            s.range_min, s.range_max = ref.range_min, ref.range_max
            s.ranges = arr.astype(np.float32).tolist()
            pub.publish(s)


def main():
    rclpy.init()
    n = DepthScan()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
