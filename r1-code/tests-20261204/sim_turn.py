#!/usr/bin/env python3
"""Offline TURN harness (2026-12-04 raw-gyro fallback) on the harness for Rover 1's water_refill_r1.py (917104dd): the REAL script + the REAL m3_pursuit.Pursuit node on a
fake ROS bus, driving a simulated Rover 1 at HOME in the WRO booth. A scenario = which sensors are dead / what they say.
usage: sim_run.py SCENARIO        (nothing runs on any rover; subprocess / os.system are blocked and logged)"""
import json, math, os, shutil, subprocess, sys, tempfile, threading, time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, "fakeros"), HERE]
SC = {
    "baseline":      dict(),
    "lidar_dead":    dict(dead={"scan", "score"}),                         # no scans -> no fixes; pose node holds odometry
    "pose_dead":     dict(dead={"pose", "score"}),                         # fpms_pose_r1 silent: n.wait() fails, ap None
    "lidar_pose_dead": dict(dead={"scan", "pose", "score"}),
    "gyro_dead":     dict(dead={"gyro"}),                                  # raw /imu/data_raw silent, /odom alive
    "volt_dead":     dict(dead={"volt"}),
    "lock_bad_home": dict(score=0.20),                                     # lock bad, on HOME -> goes (WARN)
    "lock_bad_off":  dict(score=0.20, start=(186 + 140, 245 + 60, 90)),    # lock bad, 152 mm off -> not believed, goes
    "lock_ok_off":   dict(start=(186 + 140, 245 + 60, 90)),                # WORKING lock says off HOME -> must STOP
    "no_heading":    dict(dead={"gyro", "odom"}),                          # no heading sensor at all -> must STOP
    "low_batt":      dict(volt=9.8),                                       # must STOP
    "all_dead":      dict(dead={"scan", "pose", "score", "gyro", "volt"}), # only /odom + actuators -> goes
    "pose_biased":   dict(pose_bias=12.0),                                 # pose heading 12 deg off truth throughout
    "bias_after_turn": dict(late_bias=15.0),     # TODAY'S PATTERN: the LiDAR heading goes +15 only once it faces forward again after the water
}
name = sys.argv[1] if len(sys.argv) > 1 else "baseline"
cfg = SC[name]
DEAD = cfg.get("dead", set())

home = tempfile.mkdtemp(prefix="r1h-%s-" % name)
for f in os.listdir(os.path.join(HERE, "fixhome")):
    shutil.copy2(os.path.join(HERE, "fixhome", f), home)
os.environ["HOME"] = home
os.environ["FPMS_ANNOUNCED"] = "1"                      # no UDP announce to 127.0.0.1:8796


def _blocked(*a, **k):
    print("  [harness] BLOCKED subprocess/os call: %r" % (a[0] if a else k), flush=True)
    raise OSError("blocked in the harness")


for _f in ("run", "Popen", "call", "check_call", "check_output"):
    setattr(subprocess, _f, _blocked)
os.system = _blocked

import fakebus                                           # noqa: E402
from std_msgs.msg import Float32, Bool, String, Int32MultiArray   # noqa: E402
from geometry_msgs.msg import PoseStamped               # noqa: E402
from nav_msgs.msg import Odometry                       # noqa: E402
from sensor_msgs.msg import LaserScan, Imu              # noqa: E402

sys.argv = ["water_refill_r1.py", "--go"]
import water_refill_r1 as wr                            # noqa: E402
m = wr.m

# ---------------- the simulated Rover 1 ----------------
S = dict(x=0.0, y=0.0, h=0.0, v=0.0, w=0.0, vt=0.0, wt=0.0, enc=[0.0] * 4, mode="twist", spins=[], pwms=0,
         twists=0, pump=[], servo=[], path=0.0, yaw_total=0.0, min_clear=1e9, seen_water=False)
sx, sy, sh = [float(v) for v in os.environ.get("R1H_START", "%f,%f,91" % (m.HOME_XY[0] + 4.0, m.HOME_XY[1] - 3.0)).split(",")]
S.update(x=float(sx), y=float(sy), h=float(sh))
TRACK, CPM, ODOM_OFF = 210.0, 12.0, 37.0
WALLS = [("y", -121.0), ("x", -150.0), ("x", 2400.0), ("y", 2600.0)]   # behind HOME = home_rear_mm 366 (cal file)
BOWL = (600.0, 230.0, 110.0)                                            # the water bowl, right of HOME
LOCK = threading.Lock()
ON = {"odom": "odom" not in DEAD, "gyro": "gyro" not in DEAD}
GYRO_EVERY = int(os.environ.get("R1H_GYRO_EVERY", "5"))   # 50 Hz physics / 5 = 10 Hz, as measured on R1 12-04


def on_twist(t):
    with LOCK:
        S.update(mode="twist", vt=t.linear.x * 1000.0, wt=math.degrees(t.angular.z))
        S["twists"] += 1


def on_spin(s):
    with LOCK:
        S.update(mode="spin", vt=0.0, wt=1.6 * float(s.data))
        if s.data:
            S["spins"].append(int(s.data))


def _wheel(d):
    return 0.0 if abs(d) < 20 else math.copysign((abs(d) - 20) * 5.0, d)


def on_pwm(p):
    d = list(p.data) + [0] * 4
    l, r = (_wheel(d[0]) + _wheel(d[1])) / 2.0, (_wheel(d[2]) + _wheel(d[3])) / 2.0
    with LOCK:
        S.update(mode="pwm", vt=(l + r) / 2.0, wt=math.degrees((r - l) / TRACK))
        if any(d[:4]):
            S["pwms"] += 1


def on_pump(msg):
    cmd = str(msg.data).split()
    S["pump"].append(" ".join(cmd))

    def run():
        ms = int(cmd[1]) if len(cmd) > 1 else 1000
        time.sleep(0.4)
        fakebus.publish("/fpms/pump/state", String(data=json.dumps({"pump": cmd[0], "on": True, "ms": ms})))
        time.sleep(ms / 1000.0)
        fakebus.publish("/fpms/pump/state", String(data=json.dumps({"pump": cmd[0], "on": False, "why": "done", "ms": ms})))
    threading.Thread(target=run, daemon=True).start()


fakebus.listen("/cmd_vel", on_twist)
fakebus.listen("/fpms/spin", on_spin)
fakebus.listen("/fpms/motor_pwm", on_pwm)
if "pump" not in DEAD:
    fakebus.listen("/fpms/pump/cmd", on_pump)
if "servo" not in DEAD:
    fakebus.listen(wr.SERVO_TOPIC, lambda a: S["servo"].append(int(a.data)))


def quat(deg):
    from geometry_msgs.msg import Quaternion
    r = math.radians(deg) / 2.0
    return Quaternion(x=0.0, y=0.0, z=math.sin(r), w=math.cos(r))


def ray(x, y, a):
    c, s = math.cos(a), math.sin(a)
    best = 1e9
    for ax, v in WALLS:
        if ax == "x" and abs(c) > 1e-9:
            t = (v - x) / c
        elif ax == "y" and abs(s) > 1e-9:
            t = (v - y) / s
        else:
            continue
        if t > 0:
            best = min(best, t)
    bx, by, br = BOWL
    fx, fy = x - bx, y - by
    b = fx * c + fy * s
    q = fx * fx + fy * fy - br * br
    disc = b * b - q
    if disc >= 0:
        t = -b - math.sqrt(disc)
        if t > 0:
            best = min(best, t)
    return best


def clearance(x, y):
    d = min(abs(x - v) if ax == "x" else abs(y - v) for ax, v in WALLS)
    return min(d, math.hypot(x - BOWL[0], y - BOWL[1]) - BOWL[2])


def physics():
    dt, k = 0.02, 0
    tau = 0.15
    while True:
        time.sleep(dt)
        k += 1
        with LOCK:
            S["v"] += (S["vt"] - S["v"]) * dt / tau
            S["w"] += (S["wt"] - S["w"]) * dt / tau
            h = math.radians(S["h"])
            S["x"] += S["v"] * dt * math.cos(h)
            S["y"] += S["v"] * dt * math.sin(h)
            S["h"] = m.wrap(S["h"] + S["w"] * dt)
            S["path"] += abs(S["v"]) * dt
            S["yaw_total"] += S["w"] * dt
            vl = S["v"] - math.radians(S["w"]) * TRACK / 2.0
            vr = S["v"] + math.radians(S["w"]) * TRACK / 2.0
            for i, vv in enumerate((vl, vl, vr, vr)):
                S["enc"][i] += vv * dt * CPM
            x, y, hh, w = S["x"], S["y"], S["h"], S["w"]
            S["min_clear"] = min(S["min_clear"], clearance(x, y))
            if abs(m.wrap(S["h"] - 10.0)) < 25.0:
                S["seen_water"] = True
        if ON["odom"]:
            o = Odometry()
            o.pose.pose.orientation = quat(hh + ODOM_OFF)
            fakebus.publish("/odom", o)
        p = PoseStamped()
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation = quat(hh + ODOM_OFF)
        fakebus.publish("/rover/arena_pose", p)
        fakebus.publish("/rover/encoders_raw", Int32MultiArray(data=[int(e) for e in S["enc"]]))
        if ON["gyro"] and k % GYRO_EVERY == 0:
            g = Imu()
            import random
            g.angular_velocity.z = math.radians(w) * m.GYRO_OVERREAD + random.gauss(0.0, 0.004)   # real noise ~0.25 deg/s
            fakebus.publish(m.GYRO_TOPIC, g)
        if "pose" not in DEAD and k % 5 == 0:
            p = PoseStamped()
            p.pose.position.x, p.pose.position.y = x, y
            lb = cfg.get("late_bias", 0.0) if (S["seen_water"] and abs(m.wrap(hh - 90.0)) < 30.0) else 0.0
            p.pose.orientation = quat(hh + cfg.get("pose_bias", 0.0) + lb)
            fakebus.publish("/fpms/arena_pose", p)
        if "scan" not in DEAD and k % 5 == 0:
            sc = LaserScan(angle_min=-math.pi, angle_increment=2 * math.pi / 500, range_max=12.0, range_min=0.05)
            a0 = math.radians(hh + m.LASER_YAW)
            sc.ranges = [min(ray(x, y, a0 + sc.angle_min + i * sc.angle_increment) / 1000.0, float("inf"))
                         for i in range(500)]
            sc.ranges = [r if r < 12.0 else float("inf") for r in sc.ranges]
            fakebus.publish(m.SCAN_TOPIC, sc)
        if k % 25 == 0:
            if "score" not in DEAD:
                sc_v = cfg.get("score", 0.95)
                fakebus.publish("/fpms/lidar_pose_score", Float32(data=sc_v))
                fakebus.publish("/fpms/pose_ok", Bool(data=sc_v >= 0.45))
            if "volt" not in DEAD:
                fakebus.publish("/voltage", Float32(data=cfg.get("volt", 12.0)))
            fakebus.publish("/camera/preview/stats", String(data=json.dumps({"depth_hz": 0.0})))


threading.Thread(target=physics, daemon=True).start()


def watchdog():
    time.sleep(float(os.environ.get("R1H_TIMEOUT", "300")))
    print("\n[harness] TIMEOUT - the refill did not finish in time", flush=True)
    summary(None)
    os._exit(9)


def summary(rc):
    with LOCK:
        d = math.hypot(S["x"] - m.HOME_XY[0], S["y"] - m.HOME_XY[1])
        print("\n[harness] %s: rc %s | truth end (%.0f, %.0f) hdg %.1f = %.0f mm from HOME, %+.1f deg from forward | path %.0f mm,"
              " net yaw %+.1f | closest to a wall/bowl %.0f mm | pump %s | servo %s | spin cmds %d, pwm cmds %d, twists %d"
              % (name, rc, S["x"], S["y"], S["h"], d, m.wrap(S["h"] - 90.0), S["path"], S["yaw_total"], S["min_clear"],
                 S["pump"], sorted(set(S["servo"])), len(S["spins"]), S["pwms"], S["twists"]), flush=True)



threading.Thread(target=watchdog, daemon=True).start()
TURNS = [float(v) for v in os.environ.get("R1H_TURNS", "-31").split(",")]
ODOM_OFF_AT = os.environ.get("R1H_ODOM_OFF_AT")      # seconds before the turn: /odom goes silent then
ODOM_BACK_AFTER = os.environ.get("R1H_ODOM_BACK")    # seconds after it went silent: /odom comes back (a respawn)
LONG_AGO = os.environ.get("R1H_LONG_AGO") == "1"     # the warm process started long before (odom dead since boot)
REAIM = int(os.environ.get("R1H_REAIM", "2"))
MICRO = os.environ.get("R1H_MICRO")                  # imu_turn_by(n, MICRO) instead of turn_to
rc = 0
try:
    if os.environ.get("R1H_NO_ODOM") == "1":
        ON["odom"] = False
    sys.argv = ["m3-pursuit", "M1", "--go"]
    n = m.Pursuit()
    tw = time.time()
    while n.ap is None and time.time() - tw < 15:
        time.sleep(0.1)
    time.sleep(1.0)
    if LONG_AGO:
        n.node_t0 -= 600.0
    if ODOM_OFF_AT:
        ON["odom"] = True
        time.sleep(2.0)
        ON["odom"] = False
        t_off = time.time()
        if ODOM_BACK_AFTER:
            def back():
                time.sleep(float(ODOM_BACK_AFTER))
                ON["odom"] = True
                print("  [harness] /odom BACK (respawn) %.1f s after it went silent" % (time.time() - t_off), flush=True)
            threading.Thread(target=back, daemon=True).start()
        time.sleep(float(ODOM_OFF_AT))
    print("[harness] ON %s, node pose %s" % (ON, n.ap), flush=True)
    for ask in TURNS:
        with LOCK:
            h0, c0 = S["h"], (len(S["spins"]), S["pwms"], S["twists"])
        t0 = time.time()
        if MICRO:
            got = m.imu_turn_by(n, float(MICRO), "micro test")
            print("[harness] imu_turn_by returned %+.1f" % got, flush=True)
            ask = float(MICRO)
        else:
            target = m.wrap(n.ap[2] + ask)
            for k in range(1 + REAIM):
                want, resid = n.turn_to(target)
                print("[harness]   turn_to(%.1f) -> resid %+.1f" % (want, resid), flush=True)
                if abs(resid) <= 5.0:
                    break
        with LOCK:
            h1, c1 = S["h"], (len(S["spins"]), S["pwms"], S["twists"])
        moved = sum(b - a for a, b in zip(c0, c1))
        print("[harness] RESULT asked %+.1f: truth turned %+.1f (err %+.1f) in %.1f s, %d motion cmds"
              % (ask, m.wrap(h1 - h0), m.wrap(h1 - h0) - ask, time.time() - t0, moved), flush=True)
except SystemExit as e:
    rc = e.code
except Exception:
    import traceback
    traceback.print_exc()
    rc = "EXCEPTION"
summary(rc)
os._exit(0)
