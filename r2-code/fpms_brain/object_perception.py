#!/usr/bin/env python3
"""Segment /scan_lidar into OBJECTS and say what each one is.

WHY THIS EXISTS
---------------
The last mission reported "ARRIVED at M2 - 56mm from the zone" from a pose of
(1004,1111) - through the arena wall. Docking on a coordinate derived from a
drifting scan-match can only ever be as good as that pose. Docking on THE
OBJECT ITSELF does not care where the rover thinks it is.

So this publishes what the LiDAR can actually see: discrete objects, each with
bearing, distance, width and how many returns built it, in the laser frame -
no pose required to detect them, only to label them.

CLASSIFICATION, HONESTLY
------------------------
Telling "the zone" from "an obstacle" needs SOME outside information, and the
only two candidates are position and shape. Position needs the pose we already
know drifts, so it is used as a hint and never as proof - and an object is only
called the zone if it is genuinely near the zone corner. If nothing is, this
says so rather than promoting the nearest obstacle, because silently calling an
obstacle the zone is how a rover sprays the wrong thing.

Shape is published for every object - width, depth, return count - but NOT
used as a rule yet, because nobody has measured what actually distinguishes
the node from the obstacle on this arena. Look at the numbers first, then
write the rule. That ordering is the whole lesson of this project.

Publishes:
    /fpms/brain/objects   std_msgs/String  JSON, every object and its label
    /fpms/brain/markers   MarkerArray      draw it in Foxglove
"""
import json
import math

import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

GAP_MM = 170.0            # a range jump this big starts a new object
MAX_GAP_DEG = 12.0        # ...as does a hole this wide in the returns
MIN_PTS = 3
MAX_RANGE_MM = 2600.0
MIN_RANGE_MM = 150.0

ARENA_W = 1000.0
ARENA_H = 1200.0
# THE ARENA HAS NO PHYSICAL WALLS. Measured: ranges 550-4880mm, the scanner
# looks straight over the floor-marked boundary into the room. So a "is it
# near the nominal boundary line" test has nothing real to suppress - and it
# actively destroyed the mission: the ONE object inside the arena sits ~50mm
# from the nominal x=1000 line and was labelled "wall" in 112 of 112 captured
# frames, which removed it from zone candidacy before the zone search even
# ran. Every frame then reported "nothing within 420mm of the zone corner".
#
# A wall is a LONG STRAIGHT RUN of returns, not a thing near a line on the
# floor. Measured in this room: real surfaces give chords of 449-1584mm from
# 11-101 points; the arena object gives a 73mm chord from 7 points. That gap
# is three-quarters of an order of magnitude, so the test is easy and it uses
# the shape of the thing rather than a coordinate we are not sure of.
WALL_MIN_CHORD_MM = 400.0
WALL_MIN_PTS = 11
ZONE_XY = (880.0, 1075.0)     # TARGET_COORDS["m2"]
HOME_XY = (842.5, 157.5)      # the boot pose the mission gate insists on
ZONE_ACCEPT_MM = 420.0


def robot_to_arena(px, py, pose):
    rx, ry, t = pose
    c, s = math.cos(t), math.sin(t)
    return (rx + px * c + py * s, ry - px * s + py * c)


class Perception(Node):
    def __init__(self):
        super().__init__("fpms_object_perception")
        self.pose = None
        self.create_subscription(LaserScan, "/scan_lidar", self._on_scan, 5)
        self.create_subscription(Odometry, "/odom_raw", self._on_odom, 5)
        self.pub = self.create_publisher(String, "/fpms/brain/objects", 5)
        self.mk = self.create_publisher(MarkerArray, "/fpms/brain/markers", 5)
        self.n = 0
        self.get_logger().info(
            "object perception up: /scan_lidar -> /fpms/brain/objects. "
            "Position is a HINT for labelling, never proof; if nothing is "
            "near the zone corner it says so rather than promoting an "
            "obstacle.")

    def _on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        # /odom_raw is metres from the BOOT pose, x forward / y LEFT, with a
        # ROS counter-clockwise yaw. robot_to_arena expects arena mm and an
        # arena theta that is CLOCKWISE from +Y. Feeding one to the other made
        # the transform collapse to the identity while parked, so every object
        # got a robot-relative "arena" coordinate: 10 of 13 returns inside a
        # closed rectangle were labelled "obstacle" and the zone was never
        # found. Same class of bug as the phase6 scan_points frame error.
        # Valid because the mission gates on the boot pose being HOME facing +Y:
        #   odom +x = arena +Y,  odom +y = arena -X,  arena theta = -yaw
        self.pose = (HOME_XY[0] - m.pose.pose.position.y * 1000.0,
                     HOME_XY[1] + m.pose.pose.position.x * 1000.0,
                     -yaw)

    def _segment(self, scan):
        """Break the ring of returns into objects at discontinuities."""
        n = len(scan.ranges)
        pts = []
        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r):
                continue
            mm = r * 1000.0
            if mm < MIN_RANGE_MM or mm > MAX_RANGE_MM:
                continue
            a = scan.angle_min + i * scan.angle_increment
            # laser frame: x forward, y left. Robot frame here: x right,
            # y forward - matching the rest of this codebase.
            pts.append((math.degrees(a), mm,
                        -mm * math.sin(a), mm * math.cos(a)))
        if len(pts) < MIN_PTS:
            return []
        runs, cur = [], [pts[0]]
        for p, prev in zip(pts[1:], pts[:-1]):
            dd = abs(p[0] - prev[0])
            dd = min(dd, 360.0 - dd)
            if dd > MAX_GAP_DEG or abs(p[1] - prev[1]) > GAP_MM:
                if len(cur) >= MIN_PTS:
                    runs.append(cur)
                cur = []
            cur.append(p)
        if len(cur) >= MIN_PTS:
            runs.append(cur)
        # The loop only compares consecutive indices, so the 359<->0 pair is
        # never tested and an object directly BEHIND the rover is split into
        # two halves - each of which may fall under MIN_PTS and vanish
        # entirely. Close the ring.
        if len(runs) > 1:
            a, b = runs[0], runs[-1]
            dd = abs(a[0][0] - b[-1][0])
            dd = min(dd, 360.0 - dd)
            if dd <= MAX_GAP_DEG and abs(a[0][1] - b[-1][1]) <= GAP_MM:
                runs[0] = b + a
                runs.pop()
        out = []
        for run in runs:
            xs = [q[2] for q in run]
            ys = [q[3] for q in run]
            cx, cy = sum(xs) / len(xs), sum(ys) / len(ys)
            width = math.hypot(xs[0] - xs[-1], ys[0] - ys[-1])
            near = min(math.hypot(x, y) for x, y in zip(xs, ys))
            out.append({"x": round(cx, 1), "y": round(cy, 1),
                        "dist": round(math.hypot(cx, cy), 1),
                        "near": round(near, 1),
                        "bearing": round(math.degrees(math.atan2(cx, cy)), 1),
                        "width": round(width, 1), "pts": len(run)})
        return out

    def _label(self, objs):
        """Label objects. Position is a hint; it never overrides 'unknown'."""
        note = "no pose yet - objects are unlabelled (detection needs no pose, labelling does)"
        if self.pose is None:
            for o in objs:
                o["kind"] = "unknown"
            return objs, note
        free = []
        for o in objs:
            ax, ay = robot_to_arena(o["x"], o["y"], self.pose)
            o["ax"], o["ay"] = round(ax, 1), round(ay, 1)
            # Judged by SHAPE, not by nearness to a line that is only painted
            # on the floor. See WALL_MIN_CHORD_MM.
            if o["width"] >= WALL_MIN_CHORD_MM and o["pts"] >= WALL_MIN_PTS:
                o["kind"] = "wall"
            elif not (-100.0 <= ax <= ARENA_W + 100.0
                      and -100.0 <= ay <= ARENA_H + 100.0):
                # Outside the arena footprint entirely: this is the room the
                # scanner sees over the boundary. Measured, only 10 of 338
                # returns land inside the arena at all, so without this the
                # "nearest to the zone" search is dominated by furniture.
                o["kind"] = "room"
            else:
                o["kind"] = "obstacle"
                o["zone_gap"] = round(
                    math.hypot(ax - ZONE_XY[0], ay - ZONE_XY[1]), 1)
                free.append(o)
        if free:
            best = min(free, key=lambda o: o["zone_gap"])
            if best["zone_gap"] <= ZONE_ACCEPT_MM:
                best["kind"] = "zone"
                note = ("zone = the object %.0fmm from the corner, bearing "
                        "%+.0f, %.0fmm away"
                        % (best["zone_gap"], best["bearing"], best["near"]))
            else:
                note = ("nothing within %.0fmm of the zone corner (nearest is "
                        "%.0fmm) - NOT promoting an obstacle to zone"
                        % (ZONE_ACCEPT_MM, best["zone_gap"]))
        else:
            note = "only walls visible"
        return objs, note

    def _on_scan(self, scan):
        objs = self._segment(scan)
        objs, note = self._label(objs)
        self.n += 1
        msg = String()
        msg.data = json.dumps({"n": len(objs), "note": note, "objects": objs,
                               "pose": None if self.pose is None else
                               [round(self.pose[0], 1), round(self.pose[1], 1),
                                round(math.degrees(self.pose[2]), 1)]})
        self.pub.publish(msg)
        if self.n % 20 == 1:
            kinds = {}
            for o in objs:
                kinds[o.get("kind", "?")] = kinds.get(o.get("kind", "?"), 0) + 1
            self.get_logger().info("%d objects %s | %s"
                                   % (len(objs), kinds, note))
        self._draw(objs, scan.header.frame_id)

    def _draw(self, objs, frame):
        arr = MarkerArray()
        for i, o in enumerate(objs):
            m = Marker()
            m.header.frame_id = frame
            m.ns = "fpms_objects"
            m.id = i
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            # laser frame is x forward, y left; our x is right
            m.pose.position = Point(x=float(o["y"]) / 1000.0,
                                    y=float(-o["x"]) / 1000.0, z=0.0)
            m.pose.orientation.w = 1.0
            s = max(0.06, min(0.5, o["width"] / 1000.0))
            m.scale.x = m.scale.y = m.scale.z = s
            k = o.get("kind", "unknown")
            c = {"zone": (0.1, 1.0, 0.3), "obstacle": (1.0, 0.3, 0.2),
                 "wall": (0.4, 0.5, 0.7)}.get(k, (0.8, 0.8, 0.2))
            m.color = ColorRGBA(r=c[0], g=c[1], b=c[2], a=0.85)
            m.lifetime.sec = 1
            arr.markers.append(m)
        self.mk.publish(arr)


def main():
    rclpy.init()
    n = Perception()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
