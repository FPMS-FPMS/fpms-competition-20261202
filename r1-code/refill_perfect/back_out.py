"""Refill step (operator 2026-11-22: "No arm up, just go backwards"): back STRAIGHT out the way it came (100 mm by the
encoders), the refill's own approach(back=True) at SIMPLE_V with the gyro heading hold. Arm untouched. Zero at every exit."""
import atexit, os, signal, sys, time
sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/fpms_rover1/scripts'))
_argv = list(sys.argv); sys.argv = [sys.argv[0]]
import water_refill_r1 as W
sys.argv = _argv
import rclpy
from std_msgs.msg import Int32MultiArray, Int32, Float32
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu
m = W.m
MM = float(sys.argv[1]) if len(sys.argv) > 1 else 100.0
rclpy.init(); n = m.Pursuit(); W._N[0] = n
n.create_subscription(Imu, m.GYRO_TOPIC, W._on_gyro, 50)
n.create_subscription(Float32, '/voltage', W._on_volt, 10)
def zero(k=5):
    for _ in range(k):
        n.pwm_pub.publish(Int32MultiArray(data=[0, 0, 0, 0])); n.spin_pub.publish(Int32(data=0)); n.pub.publish(Twist()); time.sleep(0.03)
atexit.register(zero)
def _sig(s, f):
    zero(); print('STOP (signal %d) - wheels zeroed' % s, flush=True); os._exit(3)
for sg in (signal.SIGINT, signal.SIGTERM): signal.signal(sg, _sig)
if not n.wait():
    print('no pose or scan feed - NOT moving'); sys.exit(1)
W.gyro_live(1.0)
W.head_anchor(n.ap[2], True)
p = n.ap
cmd = max(5.0, MM - 0.5 * W.BACK_COAST_MM)
print('START: pose (%.0f, %.0f) hdg %.1f | back %.0f mm (asked %.0f; coast %.0f) at %.2f m/s, arm untouched' % (p[0], p[1], p[2], MM, cmd, W.BACK_COAST_MM, W.SIMPLE_V), flush=True)
try:
    got = W.approach(n, cmd, back=True, v=W.SIMPLE_V)
finally:
    zero()
time.sleep(1.0)
q = n.ap
print('BACKED: %.0f mm by the encoders | pose (%.0f, %.0f) hdg %.1f' % (got, q[0], q[1], q[2]), flush=True)
