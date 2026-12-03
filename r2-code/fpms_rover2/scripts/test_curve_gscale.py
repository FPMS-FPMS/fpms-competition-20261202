"""2026-10-26 operator: "it overturned on the curve to M1". The gyro under-reads ALL
rotation (pivot closures 1.24-1.36, the 18:50 drive 1.24). Learn the scale on a turn in
place, then drive the M1 curve with the gyro reading 80 % and NO scan fixes (near M1 the
room match drops out): the heading must stay right DURING the curve, not only at rest."""
import math, sys, numpy as np
sys.argv = sys.argv[:1]
import importlib.util
spec = importlib.util.spec_from_file_location("C", sys.argv[0].replace("test_curve_gscale.py", "fpms_pose_core.py")); C = importlib.util.module_from_spec(spec); spec.loader.exec_module(C)
exec(open("test_core.py").read().split("# 1-3: learning")[0].split("import fpms_pose_core as C")[1])
np.random.seed(5)
c = C.PoseCore(0.0); t = boot(c, 0.0, [0, 0, 0]); od = [0.0, 0.0, 0.0]; true = list(H)
for rep in range(3):                                  # three pivots of +28 deg and back: learns the scale
    for sgn in (1, -1):
        for k in range(10):
            t += 0.1; c.on_odom(t, *od); c.on_scan(t, scan(true))
        for k in range(28):
            t += 0.1; true[2] = C.norm(true[2] + sgn * 1.0); od[2] += sgn * 0.8
            c.on_odom(t, *od); c.on_scan(t, scan(true))
        for k in range(20):
            t += 0.1; c.on_odom(t, *od); c.on_scan(t, scan(true))
print("learned gyro scale %.3f from %d closures" % (c.gscale, len(c.gscale_samples)))
for k in range(10):
    t += 0.1; c.on_odom(t, *od); c.on_scan(t, scan(true))
worst = 0.0
# 500 mm straight, then a -26 deg bend over 750 mm, ~140 mm/s; gyro reads 80 %; no scans at all
for k in range(125):
    t += 0.1
    dth = -26.0 / 75.0 if k >= 50 else 0.0
    true[2] = C.norm(true[2] + dth); od[2] += 0.8 * dth
    h = math.radians(true[2]); true[0] += 10 * math.cos(h); true[1] += 10 * math.sin(h)
    ho = math.radians(od[2]); od[0] += 10 * math.cos(ho); od[1] += 10 * math.sin(ho)
    c.on_odom(t, *od)
    worst = max(worst, abs(C.norm(c.pose[2] - true[2])))
err = abs(C.norm(c.pose[2] - true[2]))
ok = err < 2.0 and worst < 2.0
print(("PASS" if ok else "FAIL") + " M1 curve -26 deg, gyro 80%%, no scans: heading off %.1f at the end (worst %.1f) deg" % (err, worst))
print("ALL PASS" if ok else "SOME FAILED")
