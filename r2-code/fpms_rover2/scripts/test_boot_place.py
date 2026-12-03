"""2026-12-02 step 2: BOOT PLACEMENT from any position. Simulated rooms (same ray-caster as test_pose_lock), no ROS.
Learn at HOME (no saved map -> HOME), save the map, then 'reboot' elsewhere: must be placed there; another room: refused."""
import math, os, sys, time, tempfile
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fpms_pose_core as C
SRC = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "test_pose_lock.py")).read()
ns = {}
exec(SRC.split("H = C.HOME; np.random.seed(3)")[0], ns)        # SEG, ROOM_B, ANG, scan(), check()
scan, SEG, ROOM_B = ns["scan"], ns["SEG"], ns["ROOM_B"]
ok_all = True
def check(n, c, d=""):
    global ok_all; ok_all &= bool(c); print(("PASS " if c else "FAIL ") + n, d)
np.random.seed(7)
tmp = tempfile.mkdtemp(); path = os.path.join(tmp, "room.npz")

def boot(at, segs=None, room=None):
    """A fresh PoseCore (= a boot) standing still at `at` (true pose); returns the core after it learns."""
    c = C.PoseCore(0.0); c.room_ref = room; t = 0.0
    for k in range(30):
        t += 0.1; c.on_odom(t, 0.0, 0.0, 0.0); c.on_scan(t, scan(at, segs))
    return c

c0 = boot(C.HOME)
check("first boot, no saved map: learned, this spot is HOME", c0.map is not None and tuple(c0.pose) == tuple(C.HOME),
      str(c0.placement.get("how") if c0.placement else None))
C.save_room_map(c0.map.points(), (C.HOME[0], C.HOME[1], C.HOME[0], C.HOME[1]), path)
room = C.load_room_map(path)
check("saved + loaded the room map", room is not None and len(room["pts"]) > 200, "%d pts" % (len(room["pts"]) if room else 0))

for true in ((842.5, 157.5, 90.0), (1300.0, 900.0, 35.0), (400.0, 1400.0, -120.0), (1500.0, 300.0, 178.0)):
    t0 = time.time(); c = boot(true, room=room); dt = time.time() - t0
    e = math.hypot(c.pose[0] - true[0], c.pose[1] - true[1]); dh = abs(C.norm(c.pose[2] - true[2]))
    pl = c.placement or {}
    check("reboot at (%.0f, %.0f) h %+.0f: placed there" % true, pl.get("ok") and e < 30 and dh < 2.0,
          "err %.0f mm %.1f deg, score %s margin %s, %.1f s" % (e, dh, pl.get("score"), pl.get("margin"), dt))

c = boot((842.5, 157.5, 90.0), segs=ROOM_B, room=room)
pl = c.placement or {}
check("reboot in ANOTHER room: refused, this spot is the frame origin (HOME)", pl.get("ok") is False and tuple(c.pose) == tuple(C.HOME),
      "score %s margin %s" % (pl.get("score"), pl.get("margin")))
c = boot((842.5, 157.5, 90.0), room=None)
check("operator Reset Pose path unchanged: reset() -> HOME", tuple(c.pose) == tuple(C.HOME))
print("ALL PASS" if ok_all else "SOME FAILED")

# ---- 2026-12-02 b: last parked spot (quick) + previous room map fallback
ok_all2 = True
def check2(n, c, d=""):
    global ok_all2; ok_all2 &= bool(c); print(("PASS " if c else "FAIL ") + n, d)
true = (1300.0, 900.0, 35.0)
c = C.PoseCore(0.0); c.room_refs = [room, None]; c.boot_hint = (1290.0, 905.0, 33.0); t = 0.0
for k in range(30):
    t += 0.1; c.on_odom(t, 0.0, 0.0, 0.0); c.on_scan(t, scan(true))
pl = c.placement or {}
check2("reboot on its last parked spot: quick path, placed", pl.get("quick") and math.hypot(c.pose[0] - true[0], c.pose[1] - true[1]) < 30,
       "%s, score %s, %.2f s" % (pl.get("how"), pl.get("score"), pl.get("search_s", -1)))
c = C.PoseCore(0.0); c.room_refs = [room, None]; c.boot_hint = (842.5, 157.5, 90.0); t = 0.0   # moved ~900 mm while off
for k in range(30):
    t += 0.1; c.on_odom(t, 0.0, 0.0, 0.0); c.on_scan(t, scan(true))
pl = c.placement or {}
check2("moved while off: quick path refuses, wide search places it", pl.get("ok") and not pl.get("quick") and math.hypot(c.pose[0] - true[0], c.pose[1] - true[1]) < 30,
       "%s, score %s margin %s" % (pl.get("how"), pl.get("score"), pl.get("margin")))
cb = boot((842.5, 157.5, 90.0), segs=ROOM_B)
roomB = {"pts": cb.map.points(), "visit": (842.5, 157.5, 842.5, 157.5), "saved_at": time.time()}
c = C.PoseCore(0.0); c.room_refs = [roomB, room]; c.boot_hint = (842.5, 157.5, 90.0); t = 0.0
for k in range(30):
    t += 0.1; c.on_odom(t, 0.0, 0.0, 0.0); c.on_scan(t, scan(true))
pl = c.placement or {}
check2("back in the arena after one boot elsewhere: placed via the PREVIOUS map", pl.get("ok") and c.placed_ref == 1 and math.hypot(c.pose[0] - true[0], c.pose[1] - true[1]) < 30,
       "%s, score %s" % (pl.get("how"), pl.get("score")))
print("ALL PASS (b)" if ok_all2 else "SOME FAILED (b)")
