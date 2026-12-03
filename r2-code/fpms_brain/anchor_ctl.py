#!/usr/bin/env python3
"""Let the dashboard drive fpms_anchor, so RESET ODOM can actually work.

WHY THE ANCHOR AND NOT THE BOARD. Two other routes were tried and measured:

  restarting fpms-stm32-bridge   odom read 0.222,0.1797 before AND after -
                                 the odometry lives on the BOARD, the bridge
                                 only reports it, so a restart changes nothing
  /fpms/reset_pose               calls set_coordinate(843,158) on the board and
                                 left the pose reading (663,380) - 360mm wrong
                                 while the rover sat still

fpms_anchor owns the map->odom edge and is the one mechanism that demonstrably
works: told the rover was at HOME it applied a 285.6mm correction and the pose
read exactly (842.5, 157.5).

POSITION ONLY, AND THAT IS NOT A SHORTCUT. The anchor is translation-only by
design, and heading genuinely cannot be reset here: Rosmaster_Lib has no yaw
reset (only clear_auto_report_data, reset_car_state, reset_flash_value) and
the board's fused yaw is ABSOLUTE rather than integrated. So a heading that
reads 6 degrees off is most likely the rover actually sitting 6 degrees off,
which is a thing to straighten by hand, not a number to zero in software.
The endpoint reports the heading so the operator can judge that.
"""
import io
import sys

P = '/home/ubuntu/fpms_brain/fpms_arena_state.py'
s = io.open(P, encoding='utf-8').read()
if 'pub_anchor_fix' in s:
    print('already patched')
    sys.exit(0)

OLD = '''from std_msgs.msg import Bool, Float32, Int32MultiArray'''
NEW = '''from geometry_msgs.msg import Point
from std_msgs.msg import Bool, Empty, Float32, Int32MultiArray'''
assert OLD in s, 'imports'
s = s.replace(OLD, NEW, 1)

OLD = '''        self.pub_duty = self.create_publisher(Int32MultiArray, "/cmd_duty", 10)'''
NEW = '''        self.pub_duty = self.create_publisher(Int32MultiArray, "/cmd_duty", 10)
        self.pub_anchor_fix = self.create_publisher(
            Point, "/fpms/anchor/fix_arena_mm", 10)
        self.pub_anchor_reset = self.create_publisher(
            Empty, "/fpms/anchor/reset", 10)'''
assert OLD in s, 'pub_duty'
s = s.replace(OLD, NEW, 1)

OLD = '''    def duty(self, left, right, ms):'''
NEW = '''    def anchor(self, action, x=None, y=None):
        """Tell fpms_anchor where the rover is, or clear its offset."""
        if action == "reset":
            self.pub_anchor_reset.publish(Empty())
            return True, "anchor offset cleared - map is odom again"
        p = Point()
        p.x = float(RM.HOME[0] if x is None else x)
        p.y = float(RM.HOME[1] if y is None else y)
        p.z = 0.0
        self.pub_anchor_fix.publish(p)
        return True, "told the anchor the rover is at (%.0f, %.0f)" % (p.x,
                                                                      p.y)

    def duty(self, left, right, ms):'''
assert OLD in s, 'duty'
s = s.replace(OLD, NEW, 1)

OLD = '''        if route == "/duty":'''
NEW = '''        if route == "/anchor":
            ok, msg = NODE[0].anchor(body.get("action", "fix"),
                                     body.get("x"), body.get("y"))
            return self._json(200, {"ok": ok, "msg": msg})
        if route == "/duty":'''
assert OLD in s, 'duty route'
s = s.replace(OLD, NEW, 1)

io.open(P, 'w', encoding='utf-8').write(s)
print('arena state can now drive the anchor')
