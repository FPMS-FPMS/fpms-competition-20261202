#!/usr/bin/env python3
"""Publish /scan_odom from slam_toolbox's pose, so gicp_hold has a signal.

drive_node's heading hold closes on /scan_odom. NOTHING HAS EVER PUBLISHED IT
on this rover: rf2o_laser_odometry is not packaged for Humble on arm64, the
package does not provide it, and the launch file does not start it. So
gicp_hold has been switched on and completely inert - which is why the heading
drifted 20 deg over 600 mm while the hold was "enabled". Its documented A/B
result must have been measured against a node run by hand and long gone.

It does not need a new matcher. slam_toolbox is already scan-matching, and
unlike the 1-DOF correlation in lidar_hold its estimate is translation-aware -
which is the exact property the comments say is required. map->base_link is
that estimate; this republishes it as Odometry on /scan_odom.

Honest about what this is: the yaw is slam's, so it inherits slam's update
rate and any re-localisation jump. gicp_stale_s (1.0 s) already guards the
first. It is a better signal than nothing by a wide margin, and nothing is
what was there.
"""
import math, sys
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener


class Bridge(Node):
    def __init__(self):
        super().__init__('scan_odom_bridge')
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('parent', 'map')
        self.declare_parameter('child', 'base_link')
        self.pub = self.create_publisher(Odometry, '/scan_odom', 10)
        self.buf = Buffer()
        self.lis = TransformListener(self.buf, self)
        self.parent = self.get_parameter('parent').value
        self.child = self.get_parameter('child').value
        self.n, self.miss = 0, 0
        hz = float(self.get_parameter('rate_hz').value)
        self.create_timer(1.0/hz, self.tick)
        self.create_timer(5.0, self.status)

    def tick(self):
        try:
            t = self.buf.lookup_transform(self.parent, self.child, rclpy.time.Time())
        except Exception:
            self.miss += 1
            return
        m = Odometry()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.parent
        m.child_frame_id = self.child
        m.pose.pose.position.x = t.transform.translation.x
        m.pose.pose.position.y = t.transform.translation.y
        m.pose.pose.orientation = t.transform.rotation
        self.pub.publish(m)
        self.n += 1

    def status(self):
        if self.n == 0:
            self.get_logger().warn(
                'no %s->%s yet (%d lookups failed) - is slam_toolbox up?'
                % (self.parent, self.child, self.miss))


def main():
    rclpy.init()
    n = Bridge()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
