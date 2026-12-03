"""Refill step 2 (operator 2026-11-22: "measure the bowl"): the refill's own measure_bowl() from where Rover 1 stands
(the perfect angle, arm up). Nothing drives. Also saves the capture for a look (/tmp/fpms_refill_view.npz)."""
import os, sys, atexit, time
sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/fpms_rover1/scripts'))
_argv = list(sys.argv); sys.argv = [sys.argv[0]]
import water_refill_r1 as W
sys.argv = _argv
import rclpy
from std_msgs.msg import Int32MultiArray, Int32
from geometry_msgs.msg import Twist
m = W.m
rclpy.init(); n = m.Pursuit(); W._N[0] = n
def zero():
    for _ in range(3):
        n.pwm_pub.publish(Int32MultiArray(data=[0, 0, 0, 0])); n.spin_pub.publish(Int32(data=0)); n.pub.publish(Twist()); time.sleep(0.03)
atexit.register(zero)
if not n.wait():
    print('no pose or scan feed'); sys.exit(1)
fwd, txt = W.measure_bowl(n)
print('MEASURE: %s' % txt)
print('FORWARD the refill would drive: %s' % ('%.0f mm' % fwd if fwd is not None else 'none (not believed)'))
print('BOWL_LAST %s | limits: near-ignore %s, find-max %s, tall %s, stop face %s' % (dict(W.BOWL_LAST), W.BOWL_NEAR_IGNORE_MM, W.BOWL_FIND_MAX_MM, W.BOWL_TALL_MM, W.SIMPLE_STOP_FACE_MM))
