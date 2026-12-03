"""Every combination of the M1 spray decision (2026-10-26 19:44: a harmless person
in view skipped the live-pose fallback and M1 neither crept nor sprayed)."""
import sys, types, importlib.util, itertools
for n in ("rclpy", "rclpy.node", "rclpy.executors", "rclpy.qos", "std_msgs", "std_msgs.msg", "geometry_msgs", "geometry_msgs.msg", "sensor_msgs", "sensor_msgs.msg", "nav_msgs", "nav_msgs.msg"):
    m = types.ModuleType(n); sys.modules[n] = m
    for a in ("Node", "String", "Bool", "Int32", "Int32MultiArray", "Twist", "PoseStamped", "LaserScan", "Imu", "Odometry", "qos_profile_sensor_data", "QoSProfile", "ReliabilityPolicy", "DurabilityPolicy", "HistoryPolicy", "SingleThreadedExecutor", "ExternalShutdownException"):
        setattr(m, a, type(a, (), {}))
sys.path.insert(0, "../e2e"); sys.path.insert(0, "../e2e/scripts")
spec = importlib.util.spec_from_file_location("m1", "m1_run.py"); M = importlib.util.module_from_spec(spec); spec.loader.exec_module(M)
bad = 0; n = 0
for people, cb in itertools.product((False, True), (None, 4.6)):
    spray, b, lines = M.spray_decision(people, cb, "live pose: M1 +1 deg", "saw cup@+15")
    want_b = cb if cb is not None else 0.0     # fallback defaults to 0 when not given
    ok = spray is True and b == want_b
    n += 1; bad += not ok
    print("%s person=%-5s camera_names_M1=%-5s -> spray=%-5s bearing=%s" % ("ok  " if ok else "FAIL", people, cb is not None, spray, b))
c1 = M.spray_decision(True, None, "", "saw cup@+15, Aryan@+25")      # 19:44
c2 = M.spray_decision(False, None, "no live pose (no recent landmark fix)", "saw cup@+17")   # 19:58
print("19:44 case: spray=%s | 19:58 case (no recent fix): spray=%s" % (c1[0], c2[0]))
print("ALL PASS (%d cases)" % n if bad == 0 and c1[0] and c2[0] else "FAILED %d" % bad)
# the camera re-aims onto M1 at the end of the curve (operator: "didn't reorient", "overturned")
for labels, want in (({"cup": [17.0, 18.0, 17.5]}, 17.5), ({"cup": [15.0], "person": [25.0]}, 15.0),
                     ({"cup": [-20.0]}, -20.0), ({"knife": [-5.0]}, None), ({"cup": [30.0]}, None),
                     ({"bottle": [-6.0]}, None), ({"cup": [11.8, 12.0]}, 11.9)):
    b, lab = M.pick_m1(labels)
    ok = (b is None and want is None) or (b is not None and want is not None and abs(b - want) < 0.05)
    print("%s pick_m1(%s) -> %s" % ("ok  " if ok else "FAIL", labels, None if b is None else round(b, 1)))
    if not ok:
        raise SystemExit("FAILED pick_m1")
# 2026-10-29: "cell phone" counts only next to the learned bearing; the fallback turns to it
for labels, learned, want in (({"cell phone": [24.0]}, 15.0, 24.0), ({"cell phone": [-20.0]}, 15.0, None),
                              ({"cell phone": [24.0]}, None, None), ({"cup": [17.0], "cell phone": [5.0]}, 15.0, 17.0)):
    b, lab = M.pick_m1(labels, learned=learned)
    ok = (b is None and want is None) or (b is not None and want is not None and abs(b - want) < 0.05)
    print("%s pick_m1(%s, learned=%s) -> %s" % ("ok  " if ok else "FAIL", labels, learned, None if b is None else round(b, 1)))
    if not ok:
        raise SystemExit("FAILED pick_m1 near-label")
s_, b_, l_ = M.spray_decision(False, None, "", "saw baseball bat@-11, cell phone@+40", fallback=15.0)
assert s_ and b_ == 15.0, (s_, b_)
print("ok   camera names nothing -> sprays after turning to the learned +15.0 (was straight ahead)")
M.M1_AIM_FILE = "/tmp/_m1_aim_test.json"
import os as _os
if _os.path.exists(M.M1_AIM_FILE): _os.remove(M.M1_AIM_FILE)
print("ok   seed median %.1f" % M.learned_aim()); M.remember_aim(24.0); M.remember_aim(0.0)
print("ok   after one +24 (0 ignored): %.1f" % M.learned_aim())
print("pick_m1 ALL PASS")
