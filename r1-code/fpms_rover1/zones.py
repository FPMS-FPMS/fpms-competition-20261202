"""The arena landmarks. FIXED COORDINATES - the map does not move.

Operator, 2026-10-12: "Coordinates ok. Follow the coordinates. They don't move
on the map, the rover moves on the map. Google maps type."

Looking from HOME up the mat: M3 is leftmost, M1 in the middle, M2 to the
right and lower. Each entry is [x_mm, y_mm, half_width_mm]; the half-width
makes the standoff a gap between SURFACES rather than between centres.

DO NOT auto-detect, re-identify, re-survey or carry these. Four code paths
rewrote them during one session - identify_zones ordering, a stale
/tmp/surveyed_zones.json, make_keepout's carry-through-the-map-frame, and my
own survey - and after each one the rover drove confidently to the wrong box.
If the boxes are physically moved, edit this file by hand.
"""

ZONES = {
    'M3': [193, 1979, 85],      # leftmost, top. 170 mm wide, MEASURED by the
    #                             operator 2026-10-12. The LiDAR estimate had
    #                             swung 53-134 mm, a spread larger than the
    #                             standoff's margin, which is why the approach
    #                             landed at 57 mm one run and 394 the next.
    'M1': [737, 1914, 73],      # middle, top
    'M2': [1176, 1499, 114],    # right, lower
}
