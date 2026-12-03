#!/usr/bin/env python3
"""Turn a deep_map session into an object inventory. Offline, reads a file.

    python3 map_report.py ~/lidar-maps/map-M3-HOME-BOX-*.json

The marker tracker in deep_map answers "where is the thing I was told to look
for". This answers the question that does not assume an answer: WHAT IS ON THE
MAT, by clustering the occupancy grid and naming each object by its own
evidence - how many scans saw it, how big it is, and which surveyed zone it is
nearest to, if any.

A cell counts as SOLID when enough scans returned from it. That single test is
what separates a real object from a stray reflection, and it is why the grid is
worth keeping instead of only the marker fit: the grid does not care what it
was supposed to be looking at.
"""
import glob
import json
import math
import os
import sys

W_ARENA, H_ARENA = 1300.0, 1950.0


def main():
    pats = sys.argv[1:] or [os.path.expanduser('~/lidar-maps/*.json')]
    files = []
    for p in pats:
        files.extend(sorted(glob.glob(os.path.expanduser(p))))
    if not files:
        print('  no session files found')
        return 1
    fn = files[-1]
    d = json.load(open(fn))
    cell = float(d['grid_cell_mm'])
    scans = int(d['scans'])
    hits = {tuple(int(x) for x in k.split(',')): v
            for k, v in d['hits'].items()}
    free = {tuple(int(x) for x in k.split(',')): v
            for k, v in d['free'].items()}
    zones = {'M1': (737.0, 1914.0), 'M2': (1176.0, 1499.0),
             'M3': (193.0, 1979.0), 'HOME': (223.0, 316.0),
             'ROVER2': (1098.0, 346.0)}

    print('=' * 74)
    print('  MAP REPORT  -  %s' % os.path.basename(fn))
    print('=' * 74)
    print('  %d scans over %s s, vantage (%.0f, %.0f) hdg %.1f'
          % (scans, d['seconds'], d['vantage'][0], d['vantage'][1],
             d['vantage'][2]))
    print('  focused on %s, surveyed at (%.0f, %.0f) half %.0f'
          % (d['zone'], d['survey'][0], d['survey'][1], d['survey'][2]))

    # SOLID: returned in at least this fraction of scans
    for frac, label in ((0.50, 'very solid (>=50% of scans)'),
                        (0.10, 'solid (>=10%)'),
                        (0.01, 'faint (>=1%)')):
        thr = max(2, int(scans*frac))
        n = sum(1 for v in hits.values() if v >= thr)
        print('  %-28s %5d cells (threshold %d returns)' % (label, n, thr))

    thr = max(3, int(scans*0.10))
    solid = {c for c, v in hits.items() if v >= thr}
    print('\n  clustering the %d solid cells into objects' % len(solid))

    # 8-connected clustering
    seen_c, groups = set(), []
    for c in solid:
        if c in seen_c:
            continue
        stack, grp = [c], []
        seen_c.add(c)
        while stack:
            cur = stack.pop()
            grp.append(cur)
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    nb = (cur[0]+dx, cur[1]+dy)
                    if nb in solid and nb not in seen_c:
                        seen_c.add(nb)
                        stack.append(nb)
        if len(grp) >= 2:
            groups.append(grp)

    rows = []
    for g in groups:
        xs = [(c[0]+0.5)*cell for c in g]
        ys = [(c[1]+0.5)*cell for c in g]
        tot = sum(hits[c] for c in g)
        cx = sum(x*hits[c] for x, c in zip(xs, g))/tot
        cy = sum(y*hits[c] for y, c in zip(ys, g))/tot
        wx, wy = max(xs)-min(xs)+cell, max(ys)-min(ys)+cell
        best, bd = '-', 1e9
        for k, (zx, zy) in zones.items():
            dd = math.hypot(cx-zx, cy-zy)
            if dd < bd:
                best, bd = k, dd
        rows.append((tot, cx, cy, wx, wy, len(g), best, bd))
    rows.sort(reverse=True)

    print()
    print('  %-16s %-7s %-13s %-7s %s'
          % ('centre', 'cells', 'size mm', 'returns', 'nearest known point'))
    for tot, cx, cy, wx, wy, nc, best, bd in rows:
        print('  (%5.0f,%5.0f)   %5d   %4.0f x %-4.0f   %6d   %s, %.0f mm away'
              % (cx, cy, nc, wx, wy, tot, best, bd))

    print()
    print('  EVERY SURVEYED ZONE, against what the grid actually holds:')
    for k in ('M1', 'M2', 'M3'):
        zx, zy = zones[k]
        near = [(math.hypot((c[0]+0.5)*cell-zx, (c[1]+0.5)*cell-zy), c)
                for c in solid]
        near.sort()
        got = [n for n in near if n[0] <= 200.0]
        if got:
            tot = sum(hits[c] for _, c in got)
            print('    %s: %d solid cells within 200 mm, %d returns; '
                  'closest %.0f mm' % (k, len(got), tot, got[0][0]))
        else:
            print('    %s: NOTHING solid within 200 mm of it%s'
                  % (k, ('  (closest solid cell is %.0f mm away)' % near[0][0])
                     if near else ''))

    # coverage: what the session could and could not see
    cells_x, cells_y = int(W_ARENA/cell), int(H_ARENA/cell)
    total = cells_x*cells_y
    known = len(set(free) | set(hits))
    print()
    print('  COVERAGE: %d of %d arena cells were reached by a beam (%.0f%%);'
          % (known, total, 100.0*known/total))
    print('            %d cells were never reached at all - UNKNOWN, not empty'
          % (total-known))
    print('=' * 74)
    return 0


if __name__ == '__main__':
    sys.exit(main())
