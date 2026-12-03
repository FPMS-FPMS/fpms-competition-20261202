import math, sys
sys.path.insert(0, sys.argv[1])
import m1_sense as M
fails = 0
def check(n, ok):
    global fails; print(("PASS " if ok else "FAIL ") + n); fails += 0 if ok else 1
def arc(b0, b1, r, step=0.5):
    out, b = [], b0
    while b <= b1: out.append((b, r)); b += step
    return out
# plant 360 mm away spanning -6..+2 deg, a wall far behind, the rover's own nothing
pts = arc(-40, -30, 1500) + arc(-6, 2, 360) + arc(10, 40, 1800)
L = M.lidar_pick(pts, 0.7, 390)
check("LiDAR finds the plant cluster at %s" % (L,), L is not None and abs(L[0] - (-2.0)) < 0.6)
check("LiDAR ignores a cluster outside the bearing window", M.lidar_pick(arc(20, 25, 380), 0.0, 390) is None)
check("LiDAR ignores a cluster far behind M1", M.lidar_pick(arc(-3, 3, 900), 0.0, 390) is None)
check("LiDAR ignores 2-point specks", M.lidar_pick([(0, 380), (0.5, 381)], 0.0, 390) is None)
check("col <-> bearing round trip", abs(M.col_to_bearing(M.bearing_to_col(7.3)) - 7.3) < 1e-6)
check("image centre is the camera axis -5.5", abs(M.col_to_bearing(320) + 5.5) < 1e-9)
check("image left = + bearing (left)", M.col_to_bearing(100) > 0 > M.col_to_bearing(600))
b, src = M.decide(0.5, (-2.0, 360, 12), (-1.0, 80))
check("decide: both agree -> LiDAR (%+.1f, %s)" % (b, src), b == -2.0 and "agrees" in src)
b, src = M.decide(0.5, (-2.0, 360, 12), (9.0, 80))
check("decide: disagree -> LiDAR decides", b == -2.0 and "LiDAR decides" in src)
b, src = M.decide(0.5, None, (-4.0, 80))
check("decide: camera alone NEVER aims (15:56 it found the moss balls)", b == 0.5 and src is None)
b, src = M.decide(0.5, (30.0, 360, 12), None)
check("decide: a LiDAR answer 30 deg off the coordinates is ignored", src is None and b == 0.5)
b, src = M.decide(0.5, None, None)
check("decide: nothing -> the coordinate bearing, unchanged", b == 0.5 and src is None)
import cv2, numpy as np
CARPET = (75, 81, 69)          # BGR with S~38 V81, as the measured carpet (H65 S37 V81)
MOSS = (60, 98, 40)            # saturated green, as the moss balls
img = np.zeros((480, 640, 3), np.uint8); img[:, :] = CARPET
c0 = int(M.bearing_to_col(3.0)); img[0:200, c0 - 35:c0 + 35] = (40, 172, 60)   # plant leaves at +3 deg, 70 px wide
C = M.camera_green(img, 0.0)
check("camera: tall green plant at %s (want ~+3)" % (C,), C is not None and abs(C[0] - 3.0) < 1.0)
img2 = np.zeros((480, 640, 3), np.uint8); img2[:, :] = CARPET
check("camera: the grey-green carpet alone is NOT the plant", M.camera_green(img2, 0.0) is None)
m0 = int(M.bearing_to_col(0.0)); img2[110:140, m0 - 30:m0 + 30] = MOSS; img2[30:45, m0 + 40:m0 + 80] = MOSS
check("camera: moss balls (small blobs) are NOT the plant", M.camera_green(img2, 0.0) is None)
home = cv2.imread(sys.argv[2])
if home is not None:
    r = M.camera_green(home, 0.0)
    check("real HOME frame (moss balls, tree 1.2 m away, tube): no plant found -> %s" % (r,), r is None)
print("ALL PASS" if not fails else "%d FAILED" % fails); sys.exit(1 if fails else 0)
