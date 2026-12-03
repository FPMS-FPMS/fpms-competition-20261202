"""fpms_pose_core unit tests on a simulated room (ray-cast scans)."""
import math, numpy as np
import fpms_pose_core as C
C.LOCK_AFTER_S = 1e12   # these test the UNLOCKED logic; the still lock is in test_pose_lock.py
ok_all = True
def check(name, cond, detail=""):
    global ok_all; ok_all &= bool(cond); print(("PASS " if cond else "FAIL ") + name, detail)
# a room: walls of a 3.6 x 4.4 m box + a few boxes/legs, as segments (arena mm)
SEG = [((-1000, -600), (2600, -600)), ((2600, -600), (2600, 3800)), ((2600, 3800), (-1000, 3800)), ((-1000, 3800), (-1000, -600)),
       ((700, 700), (950, 700)), ((950, 700), (950, 780)), ((300, 1900), (380, 1900)), ((1700, 1200), (1700, 1500))]
ANG = np.radians(np.arange(-180, 180, 1.0))
def scan(pose, extra=()):
    x, y, h = pose; r = np.full(len(ANG), np.inf)
    segs = list(SEG) + list(extra)
    for i, a in enumerate(ANG):
        dx, dy = math.cos(math.radians(h) + a), math.sin(math.radians(h) + a)
        for (p, q) in segs:
            ex, ey = q[0] - p[0], q[1] - p[1]; den = dx * ey - dy * ex
            if abs(den) < 1e-9: continue
            t = ((p[0] - x) * ey - (p[1] - y) * ex) / den; u = ((p[0] - x) * dy - (p[1] - y) * dx) / den
            if t > 0 and 0 <= u <= 1: r[i] = min(r[i], t / 1000.0)
    r += np.random.normal(0, 0.005, len(r))
    return C.scan_points(r, -math.pi, math.radians(1.0))
H = C.HOME
def boot(core, t, odom):
    for k in range(25):
        t += 0.1; core.on_odom(t, *odom); core.on_scan(t, scan(H))
    return t
# 1-3: learning
c = C.PoseCore(0.0); t = 0.0; odom = [0.0, 0.0, 0.0]
check("no pose_ok before the room is learned", not c.pose_ok(0.5))
for k in range(10):
    t += 0.1; c.on_odom(t, *odom); c.on_scan(t, scan(H))
odom[0] += 30; t += 0.1; c.on_odom(t, *odom); c.on_scan(t, scan(H))   # moved while learning
check("moving while learning restarts it", c.map is None and len(c.seeding) == 0)
t = boot(c, t + 1.0, odom)
check("room learned standing still at HOME", c.map is not None and c.pose_ok(t), c.map_info)
# 4-5: odometry glitches
p0 = list(c.pose); t += 0.05; c.on_odom(t, odom[0], odom[1], odom[2] + 45)
check("odom heading step of 45 deg ignored", abs(C.norm(c.pose[2] - p0[2])) < 0.01)
odom[2] += 45                                          # the new baseline after the step
t += 0.05; c.on_odom(t, odom[0] + 500, odom[1], odom[2])
check("odom 500 mm jump in one message ignored", math.hypot(c.pose[0] - p0[0], c.pose[1] - p0[1]) < 0.01)
odom[0] += 500
# 6: fast turn in place: odom shows travel, core drops it
p0 = list(c.pose)
for k in range(10):
    t += 0.05; odom[2] += 3.0; odom[0] += 2.0; c.on_odom(t, *odom)   # 60 deg/s with 2 mm/step "travel"
check("travel while turning fast in place dropped", math.hypot(c.pose[0] - p0[0], c.pose[1] - p0[1]) < 0.01,
      "%.1f mm" % math.hypot(c.pose[0] - p0[0], c.pose[1] - p0[1]))
# 7: a drive with SLIPPING odometry: wheels read 10% long + a 4 deg crab; the scan must hold the truth
np.random.seed(1)
c = C.PoseCore(0.0); t = boot(c, 0.0, [0, 0, 0])
true = list(H); od = [0.0, 0.0, 0.0]
def step_drive(dist_mm, dyaw_deg, n):
    global t
    for k in range(n):
        t += 0.05
        true[2] = C.norm(true[2] + dyaw_deg / n)
        hr = math.radians(true[2] + 4.0)                # crab: real motion 4 deg off the nose
        true[0] += dist_mm / n * math.cos(hr); true[1] += dist_mm / n * math.sin(hr)
        od[2] = C.norm(od[2] + dyaw_deg / n)
        ho = math.radians(od[2])
        od[0] += 1.10 * dist_mm / n * math.cos(ho); od[1] += 1.10 * dist_mm / n * math.sin(ho)
        c.on_odom(t, od[0], od[1], od[2] - 90 + 90)
        if k % 2 == 0: c.on_scan(t, scan(true))
step_drive(1200, 0, 120); step_drive(0, 0, 30)
step_drive(0, 60, 40); step_drive(0, 0, 80)             # turn in place + settle
step_drive(900, 0, 90); step_drive(0, 0, 40)
err = math.hypot(c.pose[0] - true[0], c.pose[1] - true[1]); errdr = math.hypot(c.dr[0] - true[0], c.dr[1] - true[1])
check("slipping odometry: scan holds the pose", err < 40 and errdr > 2 * err, "pose %.0f mm off, wheels+gyro %.0f mm off" % (err, errdr))
# 8: walking legs are not stamped into the map
np.random.seed(2)
c = C.PoseCore(0.0); t = boot(c, 0.0, [0, 0, 0]); n0 = c.map.n_pts
od = [0.0, 0.0, 0.0]; true = list(H)
for k in range(200):
    t += 0.05; true[1] += 6.0; od[0] += 6.0             # straight on, odom exact (heading 0 in odom = 90 arena)
    c.on_odom(t, *od)
    lx = 500 + 600 * (t % 3.0)                           # a person walking across at 600 mm/s
    legs = [((lx - 50 + dx, 1500), (lx + 50 + dx, 1500)) for dx in (-60, 60)]
    if k % 2 == 0: c.on_scan(t, scan(true, legs))
pts = np.array([[lx, 1500]])
check("walking legs not added to the room map", float(c.map._lookup(np.array([800.0, 1300.0, 1900.0]), np.array([1500.0, 1500.0, 1500.0])).max()) < 0.5,
      "map points %d -> %d, keyframes %d" % (n0, c.map.n_pts, c.n_kf))
# 9: bounded harm - a fix far from wheels+gyro is refused
c = C.PoseCore(0.0); t = boot(c, 0.0, [0, 0, 0])
c.dr[0] += 250                                           # wheels+gyro say 250 mm away, nothing driven:
c.pose[0] += 120                                         # the scan's HOME is 250 mm from wheels+gyro
t += 0.6; c.on_scan(t, scan(H)); c.on_scan(t + 0.6, scan(H))
check("fix further from wheels+gyro than the bound is refused", "wheels+gyro" in (c.fix_info.get("why") or ""), c.fix_info.get("why"))
# 10: reset relearns from HOME
c.on_odom(t + 1, 999, 999, 0); c.reset(t + 1.1)
check("reset: pose = HOME, room relearned", tuple(c.pose) == tuple(H) and c.map is None and not c.pose_ok(t + 1.2))
print("ALL PASS" if ok_all else "SOMETHING FAILED")

# 11: a SLOW pivot (9 deg/s, under PIVOT_DPS) with /odom inventing 2 mm/deg: travel dropped
ok_all_before = ok_all
c = C.PoseCore(0.0); t = boot(c, 0.0, [0, 0, 0]); od = [0.0, 0.0, 0.0]; p0 = list(c.pose)
for k in range(200):                                      # 90 deg at 9 deg/s, 20 Hz
    t += 0.05; od[2] += 0.45; od[0] += 0.9; c.on_odom(t, *od)
check("slow pivot (9 deg/s, 2 mm/deg phantom): travel dropped (was ~170 mm)", math.hypot(c.pose[0] - p0[0], c.pose[1] - p0[1]) < 10.0,
      "%.1f mm" % math.hypot(c.pose[0] - p0[0], c.pose[1] - p0[1]))
# 12: a curve of radius 1.3 m keeps its travel
c = C.PoseCore(0.0); t = boot(c, 0.0, [0, 0, 0]); od = [0.0, 0.0, 0.0]; p0 = list(c.pose)
for k in range(100):
    t += 0.05; a = math.radians(od[2]); od[0] += 7.5 * math.cos(a); od[1] += 7.5 * math.sin(a); od[2] += 7.5 / 1300.0 * 180 / math.pi
    c.on_odom(t, *od)
check("curve r=1.3 m keeps its travel", abs(c.driven - 750.0) < 5.0, "%.0f mm of 750" % c.driven)
# 13: RELOCALISE: pose AND wheels track corrupted by 250 mm (the refill), rover still at HOME
np.random.seed(5)
c = C.PoseCore(0.0); t = boot(c, 0.0, [0, 0, 0])
c.pose[0] += 236; c.pose[1] -= 99; c.dr = list(c.pose); c.driven = 700.0
for k in range(60):
    t += 0.5; c.on_scan(t, scan(H))
err = math.hypot(c.pose[0] - H[0], c.pose[1] - H[1])
check("relocalised after a 256 mm corruption, standing still", err < 15 and c.n_reloc == 1, "%.0f mm off, %d relocalisation(s), %s" % (err, c.n_reloc, c.fix_info.get("why")))
# 14: no false relocalisation in a featureless scene (only 1 wall visible): nothing certain -> stay lost, say so
c = C.PoseCore(0.0); t = boot(c, 0.0, [0, 0, 0])
c.pose[0] += 250; c.dr = list(c.pose); c.driven = 700.0
far = [((-1000, 3800), (2600, 3800))]
saved = SEG[:]; SEG[:] = far
for k in range(40):
    t += 0.5; c.on_scan(t, scan(H))
SEG[:] = saved
check("featureless view: no relocalisation on an uncertain match", c.n_reloc == 0, c.fix_info.get("why"))
print("ALL PASS" if ok_all else "SOMETHING FAILED")
# 16-17: TURN CLOSURE - the gyro under-reads a turn in place by 25 % (tonight: -90 read as -72.7);
# at rest the scan before vs the scan after gives the true turn, any room, no map needed
np.random.seed(3)
for turn_deg in (90.0, -90.0, 45.0, 180.0):
    c = C.PoseCore(0.0); t = boot(c, 0.0, [0, 0, 0]); od = [0.0, 0.0, 0.0]
    true = list(H)
    for k in range(10):                               # still a moment: the "before" reference scan
        t += 0.1; c.on_odom(t, *od); c.on_scan(t, scan(true))
    n = 40
    for k in range(n):                                # turn in place at ~22 deg/s; gyro reads 75 %
        t += 0.1; true[2] = C.norm(true[2] + turn_deg / n); od[2] += 0.75 * turn_deg / n
        c.on_odom(t, *od); c.on_scan(t, scan(true))
    for k in range(20):                               # at rest again
        t += 0.1; c.on_odom(t, *od); c.on_scan(t, scan(true))
    err = abs(C.norm(c.pose[2] - true[2]))
    check("turn %+.0f with the gyro reading 75%%: heading right at rest" % turn_deg, err < 1.5,
          "heading off %.1f deg, position off %.0f mm, turns closed %d" % (err, math.hypot(c.pose[0] - true[0], c.pose[1] - true[1]), c.n_tc))
print("ALL PASS" if ok_all else "SOME FAILED")

# 20-23: THE HOME MARK - a reset only learns the room ON the mark (18:55: reset 54 mm / 2.4 deg off)
ref = np.vstack([scan(H) for _ in range(5)])
def boot_at(pose, n=40):
    c = C.PoseCore(0.0, home_ref=ref); t = 0.0
    for k in range(n):
        t += 0.1; c.on_odom(t, 0, 0, 0); c.on_scan(t, scan(pose))
    return c, t
c, t = boot_at((H[0], H[1] + 54.0, H[2] - 2.4))
# 2026-10-29 operator: never refuse - learn the room wherever the reset is, report the offset
check("reset 54 mm forward / 2.4 deg off the mark: LEARNS HERE (no refusal), offset reported", c.map is not None and c.pose_ok(t) and c.home_check and abs(c.home_check["forward_mm"]) > 35, str(c.home_check))
c2, t2 = boot_at((H[0] + 8.0, H[1] - 6.0, H[2] + 0.8))
check("reset 10 mm / 0.8 deg off: learns the room", c2.map is not None, str(c2.home_check))
for k in range(30):                                   # the operator moves it onto the mark: learns by itself
    t += 0.1; c.on_odom(t, 0, 0, 0); c.on_scan(t, scan(H))
check("still fixed after standing on the mark", c.map is not None, str(c.home_check))
c3 = C.PoseCore(0.0); t3 = 0.0
for k in range(40):
    t3 += 0.1; c3.on_odom(t3, 0, 0, 0); c3.on_scan(t3, scan((H[0], H[1] + 54.0, H[2] - 2.4)))
check("no saved mark (a new room): learns wherever it is, as before", c3.map is not None)
print("ALL PASS" if ok_all else "SOME FAILED")

# 24-27: A DIFFERENT ROOM (operator 2026-10-27: "works in any room"). The saved HOME
# mark is the view of the LAST room; in a new one the reset must refuse with the way
# out (Set HOME here), and Set HOME here (fpms_pose "sethome": forget the mark, learn
# here, save the new view) must work in the new room and keep working after it.
ok_all = True
room_a = SEG[:]
room_b = [((-1600, -900), (3100, -900)), ((3100, -900), (3100, 2600)), ((3100, 2600), (-1600, 2600)),
          ((-1600, 2600), (-1600, -900)), ((200, 400), (520, 400)), ((520, 400), (520, 600)),
          ((1900, 1700), (2300, 1700)), ((-900, 1500), (-900, 1900))]
ref_a = np.vstack([scan(H) for _ in range(5)])
SEG[:] = room_b
cb = C.PoseCore(0.0, home_ref=ref_a); tb = 0.0
for k in range(40):
    tb += 0.1; cb.on_odom(tb, 0, 0, 0); cb.on_scan(tb, scan(H))
why_b = cb.fix_info.get("why", "")
check("new room, old HOME mark: LEARNS it (no Set HOME needed), flagged as a new room", cb.map is not None and cb.pose_ok(tb) and cb.home_check.get("new_room"), str(cb.home_check))
cb.set_home_ref(None); cb.reset(tb, why="Set HOME here")          # what fpms_pose does on "sethome"
for k in range(30):
    tb += 0.1; cb.on_odom(tb, 0, 0, 0); cb.on_scan(tb, scan(H))
check("Set HOME here in the new room: learns it", cb.map is not None and cb.pose_ok(tb), cb.map_info)
cb.set_home_ref(cb.seed_body)                                      # ...and saves the new mark
cb.reset(tb)
for k in range(30):
    tb += 0.1; cb.on_odom(tb, 0, 0, 0); cb.on_scan(tb, scan((H[0] + 6.0, H[1] - 5.0, H[2] + 0.6)))
check("next reset in the new room on its new mark: learns, no Set HOME needed", cb.map is not None, str(cb.home_check))
cb.reset(tb)
for k in range(30):
    tb += 0.1; cb.on_odom(tb, 0, 0, 0); cb.on_scan(tb, scan((H[0], H[1] + 60.0, H[2] - 3.0)))
check("a reset 60 mm / 3 deg off the NEW mark: learns there too (no refusal)", cb.map is not None and cb.pose_ok(tb), str(cb.home_check))
SEG[:] = room_a
print("ALL PASS" if ok_all else "SOME FAILED")
