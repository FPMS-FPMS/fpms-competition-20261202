"""CHECKED TURN for the refill calibration (operator 2026-11-22). After my calibration scripts let Rover 1's board keep a
latched command (it crept 78 -> 95 deg, then turned on into the back wall), EVERY exit path zeroes the board, and:
  - before: the turn's swept body must clear (pivot_air), the raw gyro must be live, 10 scans are saved
  - during: the four wheels are watched every 50 ms - both sides turning AGAINST the command = STOP at once
  - after:  zero the board 5x, then watch the gyro for 3 s - still turning = zero again and report it
  - the before/after scans go to /tmp/checked_turn_<stamp>.json for the TRUE signed rotation (scan match, on the laptop)
    python3 checked_turn.py <deg, + = LEFT>"""
import atexit, json, math, os, signal, sys, threading, time
sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/fpms_rover1/scripts'))
_argv = list(sys.argv); sys.argv = [sys.argv[0]]
import water_refill_r1 as W
sys.argv = _argv
import rclpy
from std_msgs.msg import Int32, Float32, Int32MultiArray
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu
m = W.m
TO_ZERO = sys.argv[1] == 'to0'           # turn to the board IMU's 0 (set square on HOME by /reset_odom)
DEG = 0.0 if TO_ZERO else float(sys.argv[1])
if len(sys.argv) > 2:                      # operator 2026-11-22: "slow it down a little" - the board's spin speed (60)
    m.ST_SPIN_SPEED = int(sys.argv[2])
rclpy.init()
n = m.Pursuit(); W._N[0] = n
n.create_subscription(Imu, m.GYRO_TOPIC, W._on_gyro, 50)
n.create_subscription(Float32, '/voltage', W._on_volt, 10)
servo = n.create_publisher(Int32, W.SERVO_TOPIC, 10)


def zero(times=5):
    for _ in range(times):
        try:
            n.pwm_pub.publish(Int32MultiArray(data=[0, 0, 0, 0]))
            n.spin_pub.publish(Int32(data=0))
            n.pub.publish(Twist())
        except Exception:
            pass
        time.sleep(0.03)


atexit.register(zero)


def _sig(signum, frame):
    zero()
    print('STOP (signal %d) - wheels zeroed' % signum, flush=True)
    os._exit(3)


for sg in (signal.SIGINT, signal.SIGTERM):
    signal.signal(sg, _sig)


def scans(k=10):
    out, seen, t0 = [], set(), time.time()
    while len(out) < k and time.time() - t0 < 4:
        sc = n.sc
        if sc is not None and id(sc) not in seen:
            seen.add(id(sc))
            out.append([sc.angle_min, sc.angle_increment, [float(r) if math.isfinite(r) else 0.0 for r in sc.ranges]])
        time.sleep(0.05)
    return out


# the wheel watchdog: LEFT turn = M1,M2 backward and M3,M4 forward (StrongTurnR1.wheel_check)
WATCH = {'on': False, 'bad': 0, 'worst': None}
want = [-1.0, -1.0, 1.0, 1.0] if DEG > 0 else [1.0, 1.0, -1.0, -1.0]


def watchdog():
    while True:
        time.sleep(0.05)
        if not WATCH['on']:
            continue
        ws = n.wheel_speeds()
        if not ws:
            continue
        left = (ws[0] + ws[1]) * want[0]
        right = (ws[2] + ws[3]) * want[2]
        if left < -150 and right < -150:          # both sides clearly AGAINST the command
            WATCH['bad'] += 1
            WATCH['worst'] = ws
            if WATCH['bad'] >= 2:
                zero()
                print('WRONG WAY: asked %+.0f, wheels M1..M4 %s - STOPPED' % (DEG, ' '.join('%+.0f' % v for v in ws)),
                      flush=True)
                os._exit(4)
        else:
            WATCH['bad'] = 0


threading.Thread(target=watchdog, daemon=True).start()

if not n.wait():
    print('no pose or scan feed - NOT turning')
    sys.exit(1)
if TO_ZERO:
    y, t_y = n.fused_yaw(), time.time()
    while y is None and time.time() - t_y < 3.0:       # the first /odom can take a moment
        time.sleep(0.1)
        y = n.fused_yaw()
    if y is None:
        print('no board IMU heading - NOT turning'); sys.exit(1)
    DEG = m.wrap(0.0 - y)
    want = [-1.0, -1.0, 1.0, 1.0] if DEG > 0 else [1.0, 1.0, -1.0, -1.0]
    print('board IMU heading %.1f -> turn %+.1f to face its 0' % (y, DEG), flush=True)
ok_g, g_txt = W.gyro_live(1.0)
t = time.time()
while not ok_g and time.time() - t < 5:
    time.sleep(0.5)
    ok_g, g_txt = W.gyro_live(1.0)
obs, nsc = n.obstacles(seconds=1.5)
if obs is None:                            # 2026-11-22: too few sweeps = NO obstacle data (it read '0 mm clear')
    obs, nsc = n.obstacles(seconds=2.5)
if obs is None:
    print('NOT turning: only %d LiDAR sweeps - no obstacle data to check the turn against' % nsc); sys.exit(2)
p = n.ap
air = m.pivot_air((p[0], p[1]), p[2], m._obs_np(obs or []), p[2] + DEG)
need = m.turn_air_needed(p[2], p[2] + DEG)
print('start: pose (%.0f, %.0f) hdg %.1f | gyro %s | battery %s V | the %+.0f turn sweeps %.0f mm clear (needs %.0f)' % (
    p[0], p[1], p[2], g_txt, W.VOLT.get('v'), DEG, air, need), flush=True)
if not ok_g or air < need:
    print('NOT turning: %s' % ('no raw gyro' if not ok_g else 'the turn is not clear'))
    sys.exit(2)
for _ in range(2):
    servo.publish(Int32(data=W.ARM_REST))
    time.sleep(0.1)
time.sleep(W.ARM_SETTLE_S)
before = scans()
f0, t0 = n.fused_yaw(), time.time()
WATCH['on'] = True
try:
    W.gyro_turn(n, DEG, 'checked turn %+.0f' % DEG)
finally:
    WATCH['on'] = False
    zero()
t1 = time.time()
f1 = n.fused_yaw()
gy = W.gyro_since(t0, t1)
# still? 3 s of gyro after the zero
creep = []
t2 = time.time()
while time.time() - t2 < 3.0:
    time.sleep(0.5)
    creep.append(W.gyro_since(time.time() - 0.5, time.time()) / 0.5)
if max(abs(c) for c in creep) > 2.0:
    zero(10)
    print('STILL TURNING after the zero (gyro %s deg/s) - zeroed again' % ' '.join('%+.1f' % c for c in creep), flush=True)
after = scans()
q = n.ap
stamp = time.strftime('%Y%m%d-%H%M%S')
path = '/tmp/checked_turn_%s.json' % stamp
json.dump({'asked': DEG, 'imu': m.wrap(f1 - f0) if None not in (f0, f1) else None, 'gyro': gy, 'creep_dps': creep,
           'pose_before': list(p), 'pose_after': list(q), 'before': before, 'after': after}, open(path, 'w'))
print('RESULT: asked %+.1f | IMU %+.1f | raw gyro %+.1f | after the zero: gyro %s deg/s | pose hdg %.1f -> %.1f | %s' % (
    DEG, m.wrap(f1 - f0) if None not in (f0, f1) else float('nan'), gy, ' '.join('%+.1f' % c for c in creep), p[2], q[2], path),
    flush=True)
