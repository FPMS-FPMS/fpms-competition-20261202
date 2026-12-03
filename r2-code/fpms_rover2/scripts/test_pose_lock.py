"""The still lock (2026-10-30): parked, nothing in the view may move the pose or make it lost;
any real motion unlocks it. Simulated room, ray-cast scans, no ROS."""
import math, numpy as np
import fpms_pose_core as C
ok_all = True
def check(n, c, d=""):
    global ok_all; ok_all &= bool(c); print(("PASS " if c else "FAIL ") + n, d)
SEG = [((-1000, -600), (2600, -600)), ((2600, -600), (2600, 3800)), ((2600, 3800), (-1000, 3800)), ((-1000, 3800), (-1000, -600)),
       ((700, 700), (950, 700)), ((950, 700), (950, 780)), ((300, 1900), (380, 1900)), ((1700, 1200), (1700, 1500))]
ROOM_B = [((-1600, -900), (3100, -900)), ((3100, -900), (3100, 2600)), ((3100, 2600), (-1600, 2600)), ((-1600, 2600), (-1600, -900)),
          ((200, 400), (520, 400)), ((520, 400), (520, 600)), ((1900, 1700), (2300, 1700))]
ANG = np.radians(np.arange(-180, 180, 1.0))
def scan(pose, segs=None):
    x, y, h = pose; r = np.full(len(ANG), np.inf)
    for i, a in enumerate(ANG):
        dx, dy = math.cos(math.radians(h) + a), math.sin(math.radians(h) + a)
        for (p, q) in (segs if segs is not None else SEG):
            ex, ey = q[0] - p[0], q[1] - p[1]; den = dx * ey - dy * ex
            if abs(den) < 1e-9: continue
            t = ((p[0] - x) * ey - (p[1] - y) * ex) / den; u = ((p[0] - x) * dy - (p[1] - y) * dx) / den
            if t > 0 and 0 <= u <= 1: r[i] = min(r[i], t / 1000.0)
    r += np.random.normal(0, 0.005, len(r))
    return C.scan_points(r, -math.pi, math.radians(1.0))
H = C.HOME; np.random.seed(3)
c = C.PoseCore(0.0); t = 0.0; od = [0.0, 0.0, 0.0]
for k in range(30):
    t += 0.1; c.on_odom(t, *od); c.on_scan(t, scan(H))
check("room learned", c.map is not None)
t += C.LOCK_AFTER_S + 1
for k in range(5):
    t += 0.1; c.on_odom(t, *od); c.on_scan(t, scan(H))
check("parked 12 s: locked, fix ok", c.locked(t) and c.pose_ok(t))
p0 = list(c.pose)
def crowd(k):          # 12 people walking around close, moving every scan
    segs = list(SEG)
    for n in range(12):
        a = n * 0.52 + k * 0.05; d = 450 + 150 * math.sin(k * 0.2 + n)
        cx, cy = H[0] + d * math.cos(a), H[1] + d * math.sin(a)
        segs.append(((cx - 90, cy), (cx + 90, cy)))
    return segs
for k in range(120):
    t += 0.2; c.on_odom(t, *od); c.on_scan(t, scan(H, crowd(k)))
moved = math.hypot(c.pose[0] - p0[0], c.pose[1] - p0[1])
check("24 s, 12 people walking round it: pose did not move, not lost", moved == 0.0 and c.pose[2] == p0[2] and c.pose_ok(t) and c.n_reloc == 0, "%.1f mm, relocs %d" % (moved, c.n_reloc))
for k in range(60):
    t += 0.2; c.on_odom(t, *od); c.on_scan(t, scan(H, [((H[0] - 400, H[1] + 180), (H[0] + 400, H[1] + 180))]))
check("view almost blocked by a crowd: still held, still ok", math.hypot(c.pose[0] - p0[0], c.pose[1] - p0[1]) == 0.0 and c.pose_ok(t))
for k in range(60):
    t += 0.2; c.on_odom(t, od[0], od[1], od[2] + 0.0); c.on_scan(t, scan((H[0] + 300, H[1] + 100, H[2] + 40)))
check("a view that says it is 316 mm away: parked, it does not jump", math.hypot(c.pose[0] - p0[0], c.pose[1] - p0[1]) == 0.0 and c.n_reloc == 0)
for k in range(100):
    t += 0.05; od[2] += 0.04; c.on_odom(t, *od)
check("sensor noise under the motion threshold: no heading creep", abs(C.norm(c.pose[2] - p0[2])) < 0.001, "%.3f deg" % C.norm(c.pose[2] - p0[2]))
for k in range(25):
    t += 0.1; c.on_odom(t, *od); c.on_scan(t, scan(ROOM_B and (H[0], H[1], H[2]), ROOM_B))
sc = c.last_score
check("another room, no motion: pose held, score shows it (a button start re-learns)", sc is not None and sc < 0.45 and c.locked(t), "score %.2f" % (sc or -1))
for k in range(25):
    t += 0.1; c.on_odom(t, *od); c.on_scan(t, scan(H))
od[0] += 0.0
pre = list(c.pose)
for k in range(10):
    t += 0.05; od[2] += 2.0; c.on_odom(t, *od)
check("real motion (picked up / turned): unlocks at once, pose follows", not c.locked(t) and abs(C.norm(c.pose[2] - pre[2])) > 15, "%.1f deg" % C.norm(c.pose[2] - pre[2]))
# a turn right after a long park must still close on the scans
np.random.seed(5)
c = C.PoseCore(0.0); t = 0.0; od = [0.0, 0.0, 0.0]
for k in range(30):
    t += 0.1; c.on_odom(t, *od); c.on_scan(t, scan(H))
for k in range(150):
    t += 0.1; c.on_odom(t, *od); c.on_scan(t, scan(H))
check("parked 15 s first", c.locked(t))
true = list(H); gyro = 0.75; c.gscale = 1.0; c.gscale_samples = []
for k in range(45):
    t += 0.1; true[2] = C.norm(true[2] + 2.0); od[2] += 2.0 * gyro; c.on_odom(t, *od)
for k in range(30):
    t += 0.1; c.on_odom(t, *od); c.on_scan(t, scan(true))
off = abs(C.norm(c.pose[2] - true[2]))
check("turn +90 right after the park, gyro at 75 %: closes on the scans", off < 2.0 and c.n_tc >= 1, "%.1f deg off, closed %d" % (off, c.n_tc))
# a pose corrupted in a drive must still recover in the seconds after stopping, before the lock
np.random.seed(6)
c = C.PoseCore(0.0); t = 0.0; od = [0.0, 0.0, 0.0]
for k in range(30):
    t += 0.1; c.on_odom(t, *od); c.on_scan(t, scan(H))
for k in range(8):
    t += 0.05; od[0] += 3.0; c.on_odom(t, *od)
true = (H[0], H[1] + 24.0, H[2])
c.pose[0] += 180.0; c.pose[1] -= 170.0
t_stop = t
for k in range(140):
    t += 0.1; c.on_odom(t, *od); c.on_scan(t, scan(true))
err = math.hypot(c.pose[0] - true[0], c.pose[1] - true[1])
check("pose corrupted, rover stops: corrects before the lock, then holds", err < 40 and c.locked(t), "%.0f mm off, relocs %d" % (err, c.n_reloc))
print("ALL PASS" if ok_all else "SOME FAILED")
