"""Refill step 3 (operator 2026-11-22: "drive forward to the bowl"): the refill's own closed-loop approach (stereo stop,
encoder cap, board IMU heading hold, SIMPLE_V), exactly as r2_refill computes it. Zeroes the board at every exit."""
import atexit, json, os, signal, sys, time
sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/fpms_rover1/scripts'))
_argv = list(sys.argv); sys.argv = [sys.argv[0]]
import water_refill_r1 as W
sys.argv = _argv
import rclpy
from std_msgs.msg import Int32MultiArray, Int32, Float32
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu
m = W.m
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
    print('no pose or scan feed - NOT driving'); sys.exit(1)
W.gyro_live(1.0)
W.head_anchor(n.ap[2], True)
fwd, txt = W.measure_bowl(n)
print('BEFORE: %s' % txt, flush=True)
if fwd is None:
    print('NOT driving: no believable bowl'); sys.exit(2)
face = W.BOWL_LAST['face']
try:
    stop = float(json.load(open(W.CAL_F)).get('simple_stop_face_mm', W.SIMPLE_STOP_FACE_MM))
except Exception:
    stop = W.SIMPLE_STOP_FACE_MM
face0 = min(max(face, W.BOWL_FACE_OK[0]), W.BOWL_FACE_OK[1])
x0 = W.IMU_HOME.get('x') if W.IMU_HOME.get('x') is not None else n.ap[0]
enc_cap = max(W.R2_FWD_MIN_MM, W.R2_FWD_END_X_MAX - x0)
dist = max(0.0, min(face0 - stop - W.STEREO_COAST_MM, enc_cap - W.SIMPLE_COAST_MM))
print('PLAN: face %.0f (used %.0f), stop at %.0f + %.0f coast | encoder cap %.0f (x0 %.0f, END_X %.0f, MIN %.0f) | drive %.0f mm at %.2f m/s' % (
    face, face0, stop, W.STEREO_COAST_MM, enc_cap, x0, W.R2_FWD_END_X_MAX, W.R2_FWD_MIN_MM, dist, W.SIMPLE_V), flush=True)
if dist <= 5:
    print('nothing to drive (already within the stop)'); sys.exit(0)
try:
    moved, face_end, nfix = W.approach_stereo(n, face0, W.BOWL_LAST.get('side', 0.0), stop, cap_mm=enc_cap - W.SIMPLE_COAST_MM, v=W.SIMPLE_V)
finally:
    zero()
print('DROVE: %.0f mm (encoders) | bowl face ~%.0f mm | %d live stereo fixes | %s' % (moved, face_end, nfix, getattr(W.approach_stereo, 'last_why', '')), flush=True)
time.sleep(1.0)
fwd2, txt2 = W.measure_bowl(n)
print('AFTER: %s' % txt2, flush=True)
