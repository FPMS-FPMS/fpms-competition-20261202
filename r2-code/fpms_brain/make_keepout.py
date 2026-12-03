#!/usr/bin/env python3
"""Build a Nav2 keepout mask that makes OUTSIDE THE ARENA lethal.

THE PROBLEM THIS SOLVES
-----------------------
The arena boundary is floor tape. The LiDAR sits 110mm up and looks straight
over it into the room, so the boundary appears in NO costmap layer at all.
Nav2 therefore has no idea the arena exists: asked to get round an obstacle it
swung wide and drove to x = -53mm, outside the arena, because out there is
lovely open free space.

That is also why it keeps clipping the obstacle. With no boundary, the cheapest
route round an obstacle near the right-hand edge is "leave the arena", and the
path grazes the obstacle on the way past instead of committing to the wide
side.

THE FIX, WHICH IS THE STANDARD ROS ONE
--------------------------------------
nav2_costmap_2d::KeepoutFilter reads a filter mask - an OccupancyGrid served
like a map - and marks the masked cells as lethal in the costmap. So we paint
a mask that is FREE inside the arena and LETHAL outside it, and the boundary
becomes as real to the planner as a wall.

This writes three files:
    arena_keepout.pgm    the mask image
    arena_keepout.yaml   the map description
and the params for costmap_filter_info_server / filter_mask_server go into
nav2_params.yaml.

Mask geometry: the map covers the arena plus a margin so the lethal band has
somewhere to live. origin is the bottom-left corner in MAP frame, and the map
frame here is the rover's boot frame, so the arena corners must be converted
the same way m2_mission does:

    map_x = (arena_y - HOME_y)/1000      map_y = -(arena_x - HOME_x)/1000
"""
import os

ARENA_W, ARENA_H = 1000.0, 1200.0          # mm
HOME = (842.5, 157.5)                      # arena mm, = map origin
RES = 0.025                                # m/cell, matches the costmaps
MARGIN_M = 0.8                             # lethal band width around the arena

# HOW FAR OUTSIDE THE TAPE THE LETHAL BAND STARTS. 100mm, and the bounds are
# geometry, not taste. 77 < GROW < 168.
#
# LOWER BOUND - the body MUST be allowed to overhang. The footprint is 240x230,
# so its circumscribed radius is 197mm: that is how far a corner sweeps when
# the rover rotates. HOME sits 158mm from two tape edges and the M2 zone sits
# 120mm from two more, so rotating at HOME puts a corner 40mm outside the tape
# and rotating at the zone puts one 77mm outside. Neither is avoidable - the
# arena is 1000x1200 and the rover is 230mm wide.
#
# UPPER BOUND - the failure must stay blocked. Nav2 checks the WHOLE FOOTPRINT
# against the costmap, not the centre cell. A centre at arena x = -53mm (the
# excursion that clipped the obstacle) has its left side at -168mm, so any grow
# below 168 makes that pose a collision and the planner refuses it.
#
# GROW=0 WAS TESTED ON HARDWARE AND FAILED, 2026-08-25. With the mask exactly
# on the tape the rover could not rotate in the start box at all: the controller
# logged "Collision detected in the trajectory", every recovery reported
# "Collision Ahead", and the run aborted 204mm from HOME. The reasoning behind
# GROW=0 was that filters are never inflated, so the mask edge must bound the
# CENTRE. The first half is true and measured - the cost steps 0 -> 100 with no
# gradient - but the conclusion does not follow, because the footprint check
# already bounds the body. Inflation was never what kept the body in.
GROW_MM = 100.0
OUT_DIR = os.path.expanduser("~/fpms_brain")


def arena_to_map(ax, ay):
    return ((ay - HOME[1]) / 1000.0, -(ax - HOME[0]) / 1000.0)


def main():
    # arena corners in map metres
    corners = [arena_to_map(0, 0), arena_to_map(ARENA_W, 0),
               arena_to_map(ARENA_W, ARENA_H), arena_to_map(0, ARENA_H)]
    xs = [c[0] for c in corners]
    ys = [c[1] for c in corners]
    x0, x1 = min(xs) - MARGIN_M, max(xs) + MARGIN_M
    y0, y1 = min(ys) - MARGIN_M, max(ys) + MARGIN_M

    w = int(round((x1 - x0) / RES))
    h = int(round((y1 - y0) / RES))

    # PGM rows run TOP to BOTTOM; map row 0 is the TOP (max y).
    # 0 = occupied/lethal after thresholding, 254 = free.
    rows = []
    inside_cells = 0
    for r in range(h):
        my = y1 - (r + 0.5) * RES
        row = []
        for c in range(w):
            mx = x0 + (c + 0.5) * RES
            # convert back to arena mm to test membership
            ax = HOME[0] - my * 1000.0
            ay = HOME[1] + mx * 1000.0
            inside = (-GROW_MM <= ax <= ARENA_W + GROW_MM
                      and -GROW_MM <= ay <= ARENA_H + GROW_MM)
            if inside:
                inside_cells += 1
            row.append(254 if inside else 0)
        rows.append(row)

    pgm = os.path.join(OUT_DIR, "arena_keepout.pgm")
    with open(pgm, "wb") as f:
        f.write(b"P5\n")
        f.write(b"# FPMS arena keepout: free INSIDE the arena, lethal outside.\n")
        f.write(("%d %d\n255\n" % (w, h)).encode())
        for row in rows:
            f.write(bytes(row))

    yml = os.path.join(OUT_DIR, "arena_keepout.yaml")
    with open(yml, "w") as f:
        f.write(
            "image: arena_keepout.pgm\n"
            "mode: scale\n"
            "resolution: %.4f\n"
            "origin: [%.4f, %.4f, 0.0]\n"
            "negate: 0\n"
            "occupied_thresh: 0.65\n"
            "free_thresh: 0.196\n" % (RES, x0, y0))

    print("mask %dx%d cells at %.3f m/cell" % (w, h, RES))
    print("  covers map x %.2f..%.2f, y %.2f..%.2f m" % (x0, x1, y0, y1))
    print("  free (inside arena): %d cells = %.2f m^2"
          % (inside_cells, inside_cells * RES * RES))
    print("  expected (arena grown by %.0fmm): %.2f m^2"
          % (GROW_MM,
             (ARENA_W + 2 * GROW_MM) / 1000.0 * (ARENA_H + 2 * GROW_MM) / 1000.0))
    print("  wrote %s" % pgm)
    print("  wrote %s" % yml)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
