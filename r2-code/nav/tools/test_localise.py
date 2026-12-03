#!/usr/bin/env python3
"""Offline validation of fpms_localise against captured scans. No motion.

The rover does not move during any of this - it runs entirely on recorded
frames, so it can be run with the area unattended and the motors idle.

Checks, in order of how much they would embarrass us if they failed:
  1. SELF-CONSISTENCY  map from half the frames, localise the other half.
     The rover was stationary, so every estimate must land on the anchor pose.
  2. REPEATABILITY     spread of those estimates = the noise floor of the
     sensor+matcher. This is the number that bounds how tight any control
     loop can ever be.
  3. RECOVERY          displace the prior by a large offset and check the
     search still walks back to the truth. This is what makes the estimate
     robust to a bad odometry prior, which is the whole point.
  4. DISCRIMINATION    score the truth against deliberately wrong poses. If a
     wrong pose scores as well as the right one, the scene cannot localise
     and no amount of tuning will help.
  5. TIMING            must fit inside a control tick.
"""
import json
import math
import sys
import time

import numpy as np

sys.path.insert(0, "/home/ubuntu/nav/tools")
import fpms_localise as L

ANCHOR = (842.5, 157.5, 0.0)   # phase6 HOME, golden.py:1596


def load(path):
    out = []
    with open(path) as fh:
        for line in fh:
            line = line.strip()
            if line:
                out.append(json.loads(line))
    return out


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "/home/ubuntu/nav/data/scan_pose0.jsonl"
    frames = load(path)
    print("frames loaded: %d" % len(frames))
    if len(frames) < 8:
        print("FAIL: need >=8 frames")
        return 1

    half = len(frames) // 2
    map_frames, test_frames = frames[:half], frames[half:]

    cloud = L.build_map([(map_frames, ANCHOR)])
    print("map cloud points: %d" % len(cloud))
    t0 = time.time()
    field = L.LikelihoodField(cloud)
    print("field %dx%d cells (%.0fmm), built in %.2fs"
          % (field.w, field.h, field.cell, time.time() - t0))

    loc = L.Localiser(field)

    # ---- 1 & 2: self-consistency and repeatability -----------------------
    print("\n[1/2] SELF-CONSISTENCY  (map from frames 0..%d, test on %d..%d)"
          % (half - 1, half, len(frames) - 1))
    xs, ys, ts, scores, inl, marg, times = [], [], [], [], [], [], []
    for fr in test_frames:
        rng = L.frame_ranges_mm(fr)
        t0 = time.time()
        r = loc.localise(rng, ANCHOR)
        times.append(time.time() - t0)
        if not r["ok"]:
            print("   unusable frame: %s" % r["reason"])
            continue
        x, y, th = r["pose"]
        xs.append(x); ys.append(y); ts.append(math.degrees(th))
        scores.append(r["score"]); inl.append(r["inlier"]); marg.append(r["margin"])
    if not xs:
        print("FAIL: no frame localised")
        return 1
    ex = float(np.mean(xs)) - ANCHOR[0]
    ey = float(np.mean(ys)) - ANCHOR[1]
    et = float(np.mean(ts))
    print("   mean estimate offset from anchor: dx %+.1fmm  dy %+.1fmm  dth %+.2fdeg"
          % (ex, ey, et))
    sx, sy, st_ = float(np.std(xs)), float(np.std(ys)), float(np.std(ts))
    print("   REPEATABILITY (1 sigma): x %.1fmm  y %.1fmm  theta %.3fdeg" % (sx, sy, st_))
    print("   spread (max-min):        x %.1fmm  y %.1fmm  theta %.3fdeg"
          % (max(xs) - min(xs), max(ys) - min(ys), max(ts) - min(ts)))
    print("   score %.3f  inlier %.3f  margin %.3f"
          % (np.mean(scores), np.mean(inl), np.mean(marg)))

    ok_bias = abs(ex) < 25.0 and abs(ey) < 25.0 and abs(et) < 1.5
    ok_rep = sx < 15.0 and sy < 15.0 and st_ < 1.0
    print("   bias within 25mm/1.5deg : %s" % ("PASS" if ok_bias else "FAIL"))
    print("   1sigma within 15mm/1deg : %s" % ("PASS" if ok_rep else "FAIL"))

    # ---- 3: recovery from a displaced prior -------------------------------
    print("\n[3] RECOVERY FROM A BAD PRIOR")
    fr = test_frames[len(test_frames) // 2]
    rng = L.frame_ranges_mm(fr)
    ok_rec = True
    for dx, dy, dd in [(0, 0, 0), (120, 0, 0), (-120, 0, 0), (0, 150, 0),
                       (0, -150, 0), (150, 150, 8), (-200, 120, -12),
                       (250, -250, 18), (-280, -280, -20)]:
        prior = (ANCHOR[0] + dx, ANCHOR[1] + dy, math.radians(dd))
        r = loc.localise(rng, prior)
        if not r["ok"]:
            print("   prior(%+5d,%+5d,%+3ddeg) -> UNUSABLE" % (dx, dy, dd))
            ok_rec = False
            continue
        x, y, th = r["pose"]
        err = math.hypot(x - ANCHOR[0], y - ANCHOR[1])
        eth = abs(math.degrees(th))
        good = err < 30.0 and eth < 2.0
        ok_rec = ok_rec and good
        print("   prior(%+5d,%+5d,%+3ddeg) -> err %5.1fmm %5.2fdeg  "
              "score %.3f inlier %.2f  %s"
              % (dx, dy, dd, err, eth, r["score"], r["inlier"],
                 "ok" if good else "OFF"))
    print("   recovery: %s" % ("PASS" if ok_rec else "FAIL"))

    # ---- 4: discrimination -------------------------------------------------
    print("\n[4] DISCRIMINATION  (does a wrong pose score as well as the truth?)")
    local = L.ranges_to_local(rng)
    truth_s, truth_i = field._score_arena(L.local_to_arena(local, ANCHOR))
    print("   truth                        score %.3f  inlier %.2f" % (truth_s, truth_i))
    worst_ratio = 0.0
    for dx, dy, dd in [(100, 0, 0), (0, 100, 0), (200, 0, 0), (0, 200, 0),
                       (0, 0, 5), (0, 0, 10), (0, 0, 30), (0, 0, 90), (0, 0, 180)]:
        p = (ANCHOR[0] + dx, ANCHOR[1] + dy, math.radians(dd))
        s, i = field._score_arena(L.local_to_arena(local, p))
        ratio = s / truth_s if truth_s > 1e-6 else 1.0
        worst_ratio = max(worst_ratio, ratio)
        print("   offset(%+4d,%+4d,%+4ddeg)  score %.3f  inlier %.2f  ratio %.2f"
              % (dx, dy, dd, s, i, ratio))
    ok_disc = worst_ratio < 0.85
    print("   best wrong pose scores %.0f%% of truth : %s"
          % (100 * worst_ratio, "PASS" if ok_disc else "FAIL"))

    # ---- 5: timing ---------------------------------------------------------
    print("\n[5] TIMING")
    print("   localise(): mean %.1fms  max %.1fms  (n=%d)"
          % (1000 * np.mean(times), 1000 * max(times), len(times)))
    ok_time = np.mean(times) < 0.35
    print("   mean under 350ms : %s" % ("PASS" if ok_time else "FAIL"))

    allok = ok_bias and ok_rep and ok_rec and ok_disc and ok_time
    print("\n==== %s ====" % ("ALL CHECKS PASS" if allok else "SOME CHECKS FAILED"))
    return 0 if allok else 2


if __name__ == "__main__":
    sys.exit(main())
