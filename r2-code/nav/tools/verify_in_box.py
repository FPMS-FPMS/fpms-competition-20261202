#!/usr/bin/env python3
"""Check the rover really is back in the start box. READ ONLY - no motion.

Compares a scan taken now against the reference scan captured earlier while
the rover was standing in the start box, using the same scan-to-map matcher.
This is worth doing rather than trusting the assertion: phase6 resets odom to
HOME on every restart whether or not the rover is there, and a plan computed
from a false start is the failure mode the whole session has been chasing.

An honest caveat, stated up front: the reference was taken from ONE vantage
point, and the room has already changed once today (an object ~430mm away was
removed between 21:27 and 21:50). A low inlier here means the SCENE moved, not
necessarily the rover.
"""
import json
import math
import sys

sys.path.insert(0, "/home/ubuntu/nav/tools")
import fpms_localise as FL

HOME = (842.5, 157.5, 0.0)


def load(path):
    return [json.loads(l) for l in open(path) if l.strip()]


def main():
    ref_path = sys.argv[1]
    now_path = sys.argv[2]
    ref = load(ref_path)
    now = load(now_path)
    print("reference frames: %d   current frames: %d" % (len(ref), len(now)))

    cloud = FL.build_map([(ref, HOME)])
    field = FL.LikelihoodField(cloud)
    loc = FL.Localiser(field)
    med = FL.median_ranges_mm(now)

    # Wide search so a genuinely displaced rover is still found rather than
    # snapped to the prior.
    r = loc.localise(med, HOME, win_mm=800.0, win_deg=100.0)
    if not r["ok"]:
        print("UNUSABLE: %s" % r["reason"])
        return 1
    x, y, th = r["pose"]
    dx, dy = x - HOME[0], y - HOME[1]
    d = math.hypot(dx, dy)
    hd = (r["theta_deg"] + 180.0) % 360.0 - 180.0
    print("\nmeasured pose vs the start box:")
    print("  x %7.1f  (%+.0f mm)" % (x, dx))
    print("  y %7.1f  (%+.0f mm)" % (y, dy))
    print("  heading %+.2f deg" % hd)
    print("  distance from HOME: %.0f mm" % d)
    print("  match quality: inlier %.3f  margin %.3f  score %.3f  (%d returns)"
          % (r["inlier"], r["margin"], r["score"], r["n_points"]))

    if r["inlier"] < 0.55:
        print("\nINCONCLUSIVE - inlier %.2f is too low to trust. The scene has "
              "changed too much since the reference for this comparison to "
              "mean anything." % r["inlier"])
        return 2
    if d < 60.0 and abs(hd) < 10.0:
        print("\nIN THE BOX - within %.0fmm and %.1fdeg of HOME." % (d, abs(hd)))
        return 0
    print("\nNOT WHERE HOME SAYS - off by %.0fmm and %.1fdeg. phase6 will "
          "still reset odom to (842.5, 157.5, 0) on restart, so it would plan "
          "from a pose that is wrong by that much." % (d, abs(hd)))
    return 3


if __name__ == "__main__":
    sys.exit(main())
