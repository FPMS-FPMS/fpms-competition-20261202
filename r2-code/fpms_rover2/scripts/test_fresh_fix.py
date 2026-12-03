"""2026-10-27 'random' start refusals: the pose's first message had a stale fix and the
run refused. Now M1 (live_pose) and the refill (pose_at_home) keep listening."""
import sys, json, types, importlib.util
for n in ("rclpy", "rclpy.node", "rclpy.executors", "rclpy.qos", "std_msgs", "std_msgs.msg", "geometry_msgs", "geometry_msgs.msg",
          "sensor_msgs", "sensor_msgs.msg", "nav_msgs", "nav_msgs.msg"):
    m = types.ModuleType(n); sys.modules[n] = m
    for a in ("Node", "String", "Bool", "Int32", "Int32MultiArray", "Twist", "PoseStamped", "LaserScan", "Imu", "Odometry",
              "qos_profile_sensor_data", "QoSProfile", "ReliabilityPolicy", "DurabilityPolicy", "HistoryPolicy",
              "SingleThreadedExecutor", "ExternalShutdownException"):
        setattr(m, a, type(a, (), {}))
sys.path.insert(0, "../e2e"); sys.path.insert(0, "../e2e/scripts")
def load(f, n):
    s = importlib.util.spec_from_file_location(n, f); m = importlib.util.module_from_spec(s); s.loader.exec_module(m); return m
M1 = load("m1_run.py", "m1"); W = load("water_refill.py", "wr")
def msg(ok, age, x=842.5, y=157.5, h=90.0):
    return json.dumps({"x_mm": x, "y_mm": y, "h_deg": h, "fix": {"ok": ok, "why": "scan fix" if ok else "lost"},
                       "fix_age_s": age, "score": 0.9})
class Node:
    def __init__(s, msgs): s.msgs = list(msgs); s.cb = None
    def create_subscription(s, t, topic, cb, q): s.cb = cb; return object()
    def destroy_subscription(s, sub): pass
class Chassis:
    def __init__(s, node): s.n = node; s.t = 0
    def pump(s, dt):
        if s.n.msgs and s.n.cb:
            s.n.cb(types.SimpleNamespace(data=s.n.msgs.pop(0)))
ok_all = True
def check(name, cond, d=""):
    global ok_all; ok_all &= bool(cond); print(("PASS " if cond else "FAIL ") + name, d)
n = Node([msg(True, 9.0), msg(False, 99), msg(True, 0.3)]); lp, why = M1.live_pose(n, Chassis(n), wait_s=5.0)
check("M1: stale, lost, then fresh fix -> uses the fresh one", lp is not None, why)
n = Node([msg(True, 9.0)] * 200); lp, why = M1.live_pose(n, Chassis(n), wait_s=1.0)
check("M1: only stale fixes -> still refuses (no fresh fix)", lp is None and "no recent" in why, why)
n = Node([msg(False, 99), msg(False, 99), msg(True, 0.2)]); ok, why = W.pose_at_home(n, Chassis(n), wait_s=5.0)
check("refill: no fix, then a fix at HOME -> at HOME", ok, why)
n = Node([msg(True, 0.2, x=842.5, y=400.0)]); ok, why = W.pose_at_home(n, Chassis(n), wait_s=1.0)
check("refill: a fix 240 mm off HOME -> still refuses", not ok and "NOT at HOME" in why, why)
print("ALL PASS" if ok_all else "SOME FAILED")
