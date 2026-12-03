#!/usr/bin/env python3
"""Republish /scan with a FIXED number of range readings.

THE BUG THIS FIXES
The LD19 emits a variable point count per revolution - 502, 503, 504 - because
its rotation rate is not exactly locked to its sample rate. slam_toolbox
registers the sensor once, from the first scan, and then REJECTS every scan
whose count differs:

    LaserRangeScan contains 503 range readings, expected 502

So SLAM only ever integrated the occasional scan that happened to have exactly
502 points, and between those the published pose was frozen. That is why a
"rock solid 0.0 mm" pose was really a stale one, why control loops went blind
mid-run, and why measurements that depended on the pose scattered wildly.

THE FIX
Resample every scan onto one fixed angular grid, nearest-neighbour by angle, so
the count never changes. Nearest-neighbour rather than interpolation on
purpose: averaging two range readings across an object edge invents a surface
that is not there, and a scan matcher is very sensitive to that.
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan

N = 500          # fixed output count, just under the smallest observed (502)



# THE ROVER SEES ITSELF. Measured: a steady 20 deg wedge (209-229 deg,
# rear-left) returning 47-53 mm in essentially every scan - a cable or
# standoff about 17 mm across. The LD19 range_min is 0.020, so those returns
# were perfectly valid and nothing rejected them.
#
# slam_toolbox consumes /scan_fixed, so it mapped that wedge as occupied. The
# wedge sits at a FIXED BEARING, so the blob travels with the rover and gets
# painted into the map at every pose it visits. The costmap static layer loads
# those cells, the inscribed ring around them covers the rover own footprint,
# and RegulatedPurePursuitController then refused to move 0.8 ms after the
# goal arrived - "collision ahead", standing still on clear carpet.
#
# 100 mm is well past the 53 mm wedge and well inside the body, so no real
# obstacle is lost: the rover cannot be that close to anything without
# already touching it.
# 170 mm, not 100. The rover is 290 mm WIDE, so its own structure reaches
# 145 mm from the scanner. At 100 mm its own body between 100 and 145 mm
# passed the filter and was marked as an obstacle exactly where the
# footprint outline sits - measured as a LETHAL cell 133 mm to the left
# with the centre cell free, and RPP reporting "collision ahead" on clear
# carpet wherever it stood. 170 = 145 + 25 mm of margin.
SELF_MIN_MM = 170.0


class Fix(Node):
    def __init__(self):
        super().__init__('scan_fixer')
        q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                       history=HistoryPolicy.KEEP_LAST)
        self.pub = self.create_publisher(LaserScan, '/scan_fixed', q)
        self.create_subscription(LaserScan, '/scan', self.on_scan, q)
        self.seen = {}
        self.n = 0
        self.create_timer(10.0, self.report)
        self.get_logger().info(f'resampling /scan -> /scan_fixed at a fixed {N} points')

    def report(self):
        counts = ', '.join(f'{k}:{v}' for k, v in sorted(self.seen.items()))
        self.get_logger().info(
            f'{self.n} scans republished at {N} points; input counts seen -> {counts}')

    def on_scan(self, m):
        src = len(m.ranges)
        self.seen[src] = self.seen.get(src, 0) + 1
        self.n += 1
        out = LaserScan()
        out.header = m.header
        out.angle_min = m.angle_min
        out.angle_max = m.angle_max
        # Raise range_min past the rover own skin (see SELF_MIN_MM).
        out.range_min = max(m.range_min, SELF_MIN_MM / 1000.0)
        out.range_max = m.range_max
        out.time_increment = m.time_increment
        out.scan_time = m.scan_time
        span = m.angle_max - m.angle_min
        out.angle_increment = span / float(N)
        rr = []
        ii = []
        has_i = len(m.intensities) == src
        for k in range(N):
            a = out.angle_min + k * out.angle_increment
            # nearest input bin by angle
            j = int(round((a - m.angle_min) / m.angle_increment)) if m.angle_increment else 0
            j = max(0, min(src - 1, j))
            v = m.ranges[j]
            # Blank a self-return rather than pass it on: slam would
            # map it, and it follows the rover.
            rr.append(v if (v == v and v >= out.range_min)
                      else float("inf"))
            if has_i:
                ii.append(m.intensities[j])
        out.ranges = rr
        out.intensities = ii
        self.pub.publish(out)


def main():
    rclpy.init()
    n = Fix()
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
