#!/usr/bin/env python3
"""Build a map of the ROOM from a standing start. Drives NOTHING.

WHY THIS EXISTS
---------------
slam_toolbox only folds a scan into its map once the rover has TRAVELLED
(minimum_travel_distance). Standing in the start box it therefore holds almost
nothing: measured 2026-08-25, 32 occupied cells - 0.02 m2 of structure -
against 85582 unknown.

So for the first part of every run there is nothing to scan-match against, and
map->odom is whatever odometry says. This rover's odometry is the known-bad
part of it: theta has sat frozen through 139 degrees of turning, and an
end-of-mission pose was measured 460mm out. That is the mechanism behind "it
got lost" - not a sparse LiDAR (342 returns, 244 of them past 1.5m) and not a
starved scan.

The arena itself has no features a scanner can use: the boundary is floor tape
and the LiDAR looks straight over it. THE ROOM is the only thing with
structure, and from the start box the scanner already sees all of it - out to
5.4m. So the map can be built standing still, before the rover ever moves.

WHAT IT DOES
------------
Accumulates N stationary scans and votes per cell: a cell seen as an endpoint
often enough is occupied, a cell only ever passed through is free, anything
never touched stays unknown. Voting is what makes it robust - a single scan
carries speckle, and one bad ray would otherwise punch a permanent hole in a
wall.

It REFUSES to run if the rover is moving, because a map built while moving
smears, and a smeared map is worse than no map.

The map origin is the rover's CURRENT pose, so this must be run with the rover
in the START BOX. That is what ties the map frame to the arena frame - the same
anchor m2_mission's arena_to_map already assumes.
"""
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry

RES = 0.025                 # m/cell, matches the costmaps
HALF_M = 6.0                # map covers +-6m around the rover
N_SCANS = 60
SETTLE_S = 2.0
OCC_VOTES = 0.25            # fraction of scans that must call a cell occupied
MOVE_TOL_MM = 15.0          # refuse if the rover shifts more than this
OUT = os.path.expanduser('~/fpms_brain/room_map')


class Builder(Node):
    def __init__(self):
        super().__init__('build_room_map')
        self.scans = []
        self.odom = []
        self.create_subscription(LaserScan, '/scan_lidar', self.scan_cb, 20)
        self.create_subscription(Odometry, '/odom_raw', self.odom_cb, 20)

    def scan_cb(self, m):
        self.scans.append(m)

    def odom_cb(self, m):
        p = m.pose.pose.position
        self.odom.append((p.x, p.y))


def main():
    rclpy.init()
    n = Builder()

    print('settling...')
    t0 = time.time()
    while time.time() - t0 < SETTLE_S:
        rclpy.spin_once(n, timeout_sec=0.1)
    n.scans = []
    n.odom = []

    print('collecting %d stationary scans...' % N_SCANS)
    t0 = time.time()
    while len(n.scans) < N_SCANS and time.time() - t0 < 40.0:
        rclpy.spin_once(n, timeout_sec=0.2)
    if len(n.scans) < 10:
        print('ONLY %d SCANS - the scanner is not feeding. Not writing a map.'
              % len(n.scans))
        return 2

    # Refuse to map while moving. A smeared map is worse than no map.
    if len(n.odom) >= 2:
        xs = [p[0] for p in n.odom]
        ys = [p[1] for p in n.odom]
        drift = math.hypot(max(xs) - min(xs), max(ys) - min(ys)) * 1000.0
        print('  odom drift during collection: %.1fmm' % drift)
        if drift > MOVE_TOL_MM:
            print('  THE ROVER IS MOVING (>%.0fmm). A map built while moving '
                  'smears. Not writing.' % MOVE_TOL_MM)
            return 3
    else:
        print('  no odom seen - cannot prove the rover is still; continuing, '
              'but the map is only as good as that assumption')

    W = int(2 * HALF_M / RES)
    hits = [0] * (W * W)
    seen = [0] * (W * W)

    def idx(cx, cy):
        return cy * W + cx

    def to_cell(x, y):
        return (int((x + HALF_M) / RES), int((y + HALF_M) / RES))

    used = 0
    for sc in n.scans[:N_SCANS]:
        sat = sc.range_max * 0.995
        used += 1
        for i, r in enumerate(sc.ranges):
            if r is None or not math.isfinite(r):
                continue
            a = sc.angle_min + i * sc.angle_increment
            hit = (r > sc.range_min and r < sat)
            rr = r if hit else sat
            ca, sa = math.cos(a), math.sin(a)
            # free cells along the ray, one step per half cell
            steps = int(rr / (RES * 0.5))
            for s in range(steps):
                f = s * RES * 0.5
                cx, cy = to_cell(f * ca, f * sa)
                if 0 <= cx < W and 0 <= cy < W:
                    seen[idx(cx, cy)] += 1
            if hit:
                cx, cy = to_cell(rr * ca, rr * sa)
                if 0 <= cx < W and 0 <= cy < W:
                    hits[idx(cx, cy)] += 1

    need = max(2, int(used * OCC_VOTES))
    occ = free = unk = 0
    # PGM rows run top (max y) to bottom.
    rows = []
    for r in range(W - 1, -1, -1):
        row = bytearray(W)
        for c in range(W):
            k = idx(c, r)
            if hits[k] >= need:
                row[c] = 0            # occupied
                occ += 1
            elif seen[k] > 0:
                row[c] = 254          # free
                free += 1
            else:
                row[c] = 205          # unknown
                unk += 1
        rows.append(bytes(row))

    with open(OUT + '.pgm', 'wb') as f:
        f.write(b'P5\n# FPMS room map, built stationary from the start box.\n')
        f.write(('%d %d\n255\n' % (W, W)).encode())
        for row in rows:
            f.write(row)
    with open(OUT + '.yaml', 'w') as f:
        f.write('image: room_map.pgm\nmode: trinary\n'
                'resolution: %.4f\norigin: [%.4f, %.4f, 0.0]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n'
                % (RES, -HALF_M, -HALF_M))

    print()
    print('map %dx%d at %.3f m/cell, origin (%.2f, %.2f) = the rover'
          % (W, W, RES, -HALF_M, -HALF_M))
    print('  scans used   %d  (a cell needs %d votes to be called occupied)'
          % (used, need))
    print('  occupied     %6d cells = %.2f m2 of structure'
          % (occ, occ * RES * RES))
    print('  free         %6d cells = %.2f m2' % (free, free * RES * RES))
    print('  unknown      %6d cells' % unk)
    print('  wrote %s.pgm / .yaml' % OUT)
    print()
    if occ < 300:
        print('WARNING: only %d occupied cells. AMCL needs structure to match '
              'against; below a few hundred this map will not localise.' % occ)
        return 1
    print('That is %.0fx the structure slam_toolbox had standing still (32 '
          'cells).' % (occ / 32.0))
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    finally:
        try:
            rclpy.shutdown()
        except Exception:
            pass
