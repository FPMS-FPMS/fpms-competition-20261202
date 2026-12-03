#!/usr/bin/env python3
"""map -> odom, corrected against the one landmark this arena actually has.

WHY THIS NODE EXISTS
====================
Until now map->odom was a static_transform_publisher pinned to all zeros. That
makes "map" an alias for "odom": every map-frame consumer in the stack -
Route.here(), clamp_to_arena(), the global costmap, the keepout mask that
encodes the arena boundary, and ThetaStar - is really reading raw wheel
odometry wearing a map hat. It was pinned there for a good reason (slam_toolbox
and AMCL both INVENT ~800mm of error in a tape-bounded arena with nothing to
scan-match against), but the cost showed up on the return leg:

  run-027, the best outbound of the session (23mm from the zone):
    landmark says final position (666, 211), 185mm from HOME
    final: 317mm from HOME          <- odometry
    finished at arena (807, -158)   <- y is NEGATIVE. Outside the arena.

Two position estimates 250mm apart, and the stack believed the one that puts
the rover through the floor. Worse, it ACTED on it: clamp_to_arena saw a pose
near the boundary and truncated a 435mm retrace leg to 231mm to "stay inside
the arena" it had already left. The correction existed - the mission computed a
landmark fix and used it for one bearing, then threw it away.

So: keep odometry as the dead-reckoning backbone (it genuinely beats
scan-matching here), and correct it where the LiDAR has something real to
measure. That is exactly the job map->odom is FOR, and it is what AMCL would be
doing if AMCL worked in this arena.

WHAT IT CORRECTS, AND WHAT IT DELIBERATELY DOES NOT
===================================================
TRANSLATION ONLY. Heading is not corrected and must not be: the board's fused
yaw is already good to ~1.5 degrees (measured across every turn this session),
and a SINGLE landmark cannot observe rotation independently of position - one
range/bearing pair is two numbers and would be asked to solve three unknowns.
Correcting only x,y keeps the problem well-posed and means a bad fix can never
corrupt the one signal on this rover that has been reliable.

WHO DECIDES WHERE THE ROVER IS
==============================
Not this node. The mission owns perception: it already medians seven scans,
corrects the obstacle's near-face bias to its centre, and carries the LiDAR
heading bias - the code that got the outbound to 23mm. Duplicating that here
would mean two implementations drifting apart. Instead the mission publishes
the arena position it measured, and this node's job is the part the mission
cannot do: own the TF edge, convert to a map->odom correction, apply the sanity
guards, and keep broadcasting so nothing downstream ever goes stale.

THE CORRECTION IS ABSOLUTE, NOT INCREMENTAL
===========================================
    t = desired_map_xy - current_odom_xy

current_odom_xy is read from odom->base_footprint, which no correction of ours
can touch. So the answer does not depend on the correction already in force,
and repeated fixes cannot wind up or feed back on themselves. Publishing the
same fix twice is a no-op, which is what makes it safe to call often.
"""
import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy

from geometry_msgs.msg import Point, TransformStamped
from std_msgs.msg import String, Empty
from tf2_ros import TransformBroadcaster, Buffer, TransformListener

# The arena, and the map frame's relationship to it. These MUST match
# route_mission.py: map's origin is HOME, map +x runs along arena +y (towards
# the zones) and map +y along arena -x.
ARENA_W, ARENA_H = 1000.0, 1200.0
HOME = (842.5, 157.5)

# The furthest a single fix may move the believed pose. A bigger disagreement
# than this is not drift, it is a mis-identified cluster - the LiDAR locking
# onto a chair leg or the operator's foot instead of the obstacle - and acting
# on it is worse than not correcting at all. Odometry drift measured 71-110mm
# over a full outbound leg, so 600mm is far outside anything real.
MAX_FIX_MM = 600.0

# How far outside the arena a claimed position may be before it is refused
# outright. The rover cannot be through a wall; a fix that says so is wrong.
OUT_OF_ARENA_SLACK_MM = 250.0

PUBLISH_HZ = 20.0


def arena_to_map(ax, ay):
    """Arena mm -> map metres. Identical to route_mission.arena_to_map."""
    return (ay - HOME[1]) / 1000.0, -(ax - HOME[0]) / 1000.0


def map_to_arena(mx, my):
    """Map metres -> arena mm. Identical to route_mission.map_to_arena."""
    return HOME[0] - my * 1000.0, HOME[1] + mx * 1000.0


class Anchor(Node):
    def __init__(self):
        super().__init__("fpms_anchor")
        self.tf_buf = Buffer()
        self.tf_lis = TransformListener(self.tf_buf, self)
        self.br = TransformBroadcaster(self)

        # The live correction, in MAP metres. Identity until something
        # measures otherwise, so bringing this node up in place of the static
        # publisher changes nothing at all until a fix arrives.
        self.tx = 0.0
        self.ty = 0.0
        self.fixes = 0
        self.rejected = 0
        self.last = "no fix yet - map->odom is identity, pose is pure odometry"

        latched = QoSProfile(depth=1)
        latched.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
        latched.reliability = QoSReliabilityPolicy.RELIABLE

        # The mission publishes the arena position it MEASURED (mm).
        self.create_subscription(Point, "/fpms/anchor/fix_arena_mm",
                                 self._on_fix, 10)
        # Zero the correction - used when the odometry itself is re-anchored,
        # because after that odom is truth again and an old offset would be
        # applied to a pose that no longer needs it.
        self.create_subscription(Empty, "/fpms/anchor/reset",
                                 self._on_reset, 10)
        self.status = self.create_publisher(String, "/fpms/anchor/status",
                                            latched)

        self.create_timer(1.0 / PUBLISH_HZ, self._broadcast)
        self.create_timer(2.0, self._publish_status)
        self.get_logger().info(
            "fpms_anchor up: broadcasting map->odom (identity until a "
            "landmark fix arrives)")

    # ---- the TF edge ------------------------------------------------------
    def _broadcast(self):
        """Publish map->odom continuously, exactly as AMCL does.

        Continuously, not once: a consumer that looks up a transform older
        than the last broadcast gets an extrapolation error, and Nav2's
        costmaps drop out entirely when that happens. Cheap insurance at 20Hz.
        """
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "map"
        t.child_frame_id = "odom"
        t.transform.translation.x = self.tx
        t.transform.translation.y = self.ty
        t.transform.translation.z = 0.0
        t.transform.rotation.w = 1.0      # translation only, deliberately
        self.br.sendTransform(t)

    def _odom_xy(self):
        """The rover's position in the ODOM frame, metres. None if unknown.

        Read from odom->base_footprint, which this node does not publish and
        cannot influence - that independence is what makes the correction
        absolute rather than a feedback loop.
        """
        try:
            tr = self.tf_buf.lookup_transform("odom", "base_footprint",
                                              rclpy.time.Time())
        except Exception:
            return None
        return tr.transform.translation.x, tr.transform.translation.y

    # ---- fixes ------------------------------------------------------------
    def _on_fix(self, msg):
        ax, ay = float(msg.x), float(msg.y)

        s = OUT_OF_ARENA_SLACK_MM
        if not (-s <= ax <= ARENA_W + s and -s <= ay <= ARENA_H + s):
            self.rejected += 1
            self.last = ("REFUSED (%.0f, %.0f): outside the arena, so it is "
                         "not a pose error" % (ax, ay))
            self.get_logger().warn(self.last)
            self._publish_status()
            return

        odom = self._odom_xy()
        if odom is None:
            self.rejected += 1
            self.last = "REFUSED: no odom->base_footprint yet"
            self.get_logger().warn(self.last)
            return

        mx, my = arena_to_map(ax, ay)
        ntx, nty = mx - odom[0], my - odom[1]

        # How far this moves the believed pose - the size of the disagreement
        # between odometry and the LiDAR, which is the thing worth guarding.
        moved_mm = math.hypot(ntx - self.tx, nty - self.ty) * 1000.0
        if moved_mm > MAX_FIX_MM:
            self.rejected += 1
            self.last = ("REFUSED (%.0f, %.0f): would move the pose %.0fmm, "
                         "past the %.0fmm limit - a mis-identified object, "
                         "not drift" % (ax, ay, moved_mm, MAX_FIX_MM))
            self.get_logger().warn(self.last)
            self._publish_status()
            return

        was = map_to_arena(odom[0] + self.tx, odom[1] + self.ty)
        self.tx, self.ty = ntx, nty
        self.fixes += 1
        self.last = ("fix %d: odometry said (%.0f, %.0f), landmark says "
                     "(%.0f, %.0f) - moved the pose %.0fmm"
                     % (self.fixes, was[0], was[1], ax, ay, moved_mm))
        self.get_logger().info(self.last)
        self._publish_status()

    def _on_reset(self, _msg):
        self.tx, self.ty = 0.0, 0.0
        self.last = "correction reset to identity"
        self.get_logger().info(self.last)
        self._publish_status()

    def _publish_status(self):
        # Report the correction in ARENA mm, because that is the frame every
        # human reading this thinks in. map +x is arena +y, map +y is arena -x.
        m = String()
        m.data = json.dumps({
            "dx_mm": round(-self.ty * 1000.0, 1),
            "dy_mm": round(self.tx * 1000.0, 1),
            "correction_mm": round(math.hypot(self.tx, self.ty) * 1000.0, 1),
            "fixes": self.fixes,
            "rejected": self.rejected,
            "last": self.last,
        })
        self.status.publish(m)


def main():
    rclpy.init()
    n = Anchor()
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


if __name__ == "__main__":
    main()
