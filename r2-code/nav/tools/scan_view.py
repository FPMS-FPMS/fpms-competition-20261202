#!/usr/bin/env python3
"""Render a captured LiDAR frame set as an ASCII map in the ROBOT frame,
plus a line-structure report. Read-only analysis.

Robot frame convention (handoff s5 / golden.py:5462):
  scanner degree i = bearing clockwise from straight ahead
  robot-relative: x = right, y = forward
  => x_rel = r*sin(i), y_rel = r*cos(i)
"""
import json, sys, math
import numpy as np


def load(path):
    frames = []
    with open(path) as fh:
        for line in fh:
            line = line.strip()
            if line:
                frames.append(json.loads(line))
    return frames


def median_frame(frames):
    """Per-bearing median range over frames -> one low-noise frame."""
    arr = np.zeros((len(frames), 360))
    for k, fr in enumerate(frames):
        r = fr.get("ranges_m", [])
        for i in range(min(360, len(r))):
            arr[k, i] = r[i]
    out = np.zeros(360)
    for i in range(360):
        col = arr[:, i]
        col = col[col > 0]
        if len(col) >= max(2, len(frames) // 3):
            out[i] = float(np.median(col))
    return out


def to_xy(ranges):
    """-> (N,2) robot-frame mm, plus the bearing of each point."""
    pts, bear = [], []
    for i in range(360):
        r = ranges[i]
        if r and r > 0:
            a = math.radians(i)
            pts.append((r * 1000.0 * math.sin(a), r * 1000.0 * math.cos(a)))
            bear.append(i)
    return np.array(pts), np.array(bear)


def ascii_map(pts, half=2800.0, cols=78):
    rows = cols // 2
    grid = [[" "] * cols for _ in range(rows)]
    for (x, y) in pts:
        c = int((x + half) / (2 * half) * (cols - 1))
        rr = int((half - y) / (2 * half) * (rows - 1))
        if 0 <= c < cols and 0 <= rr < rows:
            grid[rr][c] = "#"
    cc = int((0 + half) / (2 * half) * (cols - 1))
    rc = int((half - 0) / (2 * half) * (rows - 1))
    grid[rc][cc] = "R"
    if rc - 1 >= 0:
        grid[rc - 1][cc] = "^"
    return "\n".join("|" + "".join(r) + "|" for r in grid)


def wall_orientations(pts):
    """Histogram of local surface normals mod 90deg -> is this a rectangular
    room, and at what yaw?"""
    hist = np.zeros(90)
    n = len(pts)
    for i in range(n):
        for j in (i + 2, i + 3, i + 4):
            if j >= n:
                continue
            dx, dy = pts[j] - pts[i]
            seg = math.hypot(dx, dy)
            if seg < 40 or seg > 400:
                continue
            ang = math.degrees(math.atan2(dy, dx)) % 90.0
            hist[int(ang) % 90] += seg
    return hist


def main():
    path = sys.argv[1]
    frames = load(path)
    print("frames: %d" % len(frames))
    med = median_frame(frames)
    pts, bear = to_xy(med)
    print("median-filtered points: %d" % len(pts))
    d = np.hypot(pts[:, 0], pts[:, 1])
    print("range mm: min %.0f  max %.0f  mean %.0f" % (d.min(), d.max(), d.mean()))

    # coverage: which bearings are missing
    have = set(bear.tolist())
    gaps, run = [], None
    for i in range(360):
        if i not in have:
            if run is None:
                run = i
        else:
            if run is not None:
                gaps.append((run, i - 1))
                run = None
    if run is not None:
        gaps.append((run, 359))
    big = [g for g in gaps if g[1] - g[0] >= 4]
    print("bearing gaps >=5deg: %s" % (big if big else "none"))

    hist = wall_orientations(pts)
    top = int(np.argmax(hist))
    tot = hist.sum()
    print("dominant wall orientation (mod 90): %d deg, "
          "strength %.0f%% of segment mass" % (top, 100.0 * hist[top] / tot if tot else 0))
    order = np.argsort(hist)[::-1][:5]
    print("top orientation bins: %s" % [(int(o), round(float(hist[o]/tot*100),1)) for o in order])

    print("\nROBOT-FRAME MAP (R=rover, ^=forward, cell ~72mm, +-2.8m)")
    print(ascii_map(pts))


if __name__ == "__main__":
    main()
