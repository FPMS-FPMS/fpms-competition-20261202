#!/usr/bin/env python3
"""place_trees - WHERE IS ROVER 1? From the OBJECTS, not the room (2026-11-21, operator: "Make it placement proof. And
it SHOULD NOT use the room. OR walls. It should use the objects on M3, M1, and R2, and maybe M2" - "at the competition,
the judges can put it wherever").

Rover 1's LiDAR passes over the props (the maple and the orange tree show as a few points, Rover 2 not at all), so the
CAMERA finds them - the detectors the missions already use:
  M1 = the orange tree (tree_detect: green leaves holding orange fruit)  -> its bearing AND its range (depth)
  M3 = the red maple   (maple_detect: orange-red leaves, 3-D shape)       -> its BEARING (its depth is often the tall
       rock in front of it, 2026-11-21: 606 mm for a maple 1.7 m away - the range is used only when it agrees)
The rover's (x, y, heading) is then the least-squares fit of those measurements to where the two trees stand in the
zones file (~/.fpms_zones.json M1, M3), with a weak pull toward the pose it already has (so two bearings and one range
pick ONE answer). Nothing is learned from walls or the room.

  place_trees.py            measure and print the placement (nothing changes)       -> last line is JSON
  place_trees.py --apply    ... and when it differs, tell the pose node "at x y h" (it re-learns its tracking map
                            from that pose; the rover must stand still ~3 s)
Refuses (ok False) when a tree is not seen, the two do not agree, or the fit is poor - then nothing is changed.
"""
import json
import math
import os
import sys
import time
import warnings

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

ZONES_F = os.path.expanduser('~/.fpms_zones.json')
MOUNT_F = os.path.expanduser('~/.fpms_camera_mount.json')
CAPTURES = 2                    # 2026-11-21 evening: TWO captures must AGREE (was 1). Behind the obstacle maple the fit has 3
                                # measurements for 3 unknowns, so it fits ANY reading exactly - one bad frame (dry run: a 'tree'
                                # at 936 mm, the real one at 1630) placed the rover 1.1 m away with nothing to object
CAPTURES_MAX = 3                # when the first two disagree: a third, and two of three must agree
AGREE_B_DEG, AGREE_R_MM = 2.0, 120.0   # 8 captures from HOME agreed to 0.1 deg / 5 mm
DISAGREE_DIR = os.path.expanduser('~/fpms_place_disagree')   # captures that disagreed, kept to find out why
CAPTURES_OLD = 3                    # camera captures averaged (each is already a depth median over several frames)
SIG_TREE_B, SIG_TREE_R = 1.5, 90.0     # deg, mm: the orange tree
TREE_RANGE_OFFSET_MM = 80.0     # the camera measures the tree's NEAR side; the zone point is its middle (2026-11-21: 82 mm)
SIG_MAPLE_B, SIG_MAPLE_R = 2.0, 120.0  # the maple's bearing; its range only when it agrees with the prediction
MAPLE_R_AGREE_MM = 350.0        # a maple range further than this from the predicted one is the rock in front: bearing only
SIG_PRIOR_MM, SIG_PRIOR_DEG = 600.0, 25.0   # the pose it has now: a weak pull only (the judges can place it anywhere)
TREE_PAIR_TOL_MM = 250.0        # when both ranges are used: their distance apart must match the zones' within this
FIT_MAX_B_DEG, FIT_MAX_R_MM = 4.0, 220.0    # worst bearing / range residual allowed after the fit
TREE_ONLY_B_DEG, TREE_ONLY_R_MM = 4.0, 150.0   # 2026-11-21: M3's maple hidden - the tree alone must agree with the pose
APPLY_MIN_MM, APPLY_MIN_DEG = 60.0, 2.5     # 2026-11-21: was 30 / 2.0 (a 31 mm fix cost a 3 s re-learn)
APPLY_MIN_OLD = (30.0, 2.0)     # smaller differences are left alone


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def capture(n, path, wait_s=8.0):
    from std_msgs.msg import String
    import rclpy
    done = []
    sub = n.create_subscription(String, '/camera/preview/capture_done', lambda m: done.append(m.data), 2)
    pub = n.create_publisher(String, '/camera/preview/capture', 2)
    t0 = time.time()
    while pub.get_subscription_count() == 0 and time.time() - t0 < 4.0:
        rclpy.spin_once(n, timeout_sec=0.05)
    if pub.get_subscription_count() == 0:
        return None, 'the camera preview node is not running'
    time.sleep(0.3)
    pub.publish(String(data=path))
    while not done and time.time() - t0 < wait_s:
        rclpy.spin_once(n, timeout_sec=0.05)
    n.destroy_subscription(sub)
    n.destroy_publisher(pub)
    if not done or done[-1] != path:
        return None, 'no camera frame (%s)' % (done[-1] if done else 'timeout')
    return np.load(path), 'ok'


def depth_median(D):
    """Per-pixel median of the VALID (non-zero) depth over the frames, 0 where none is valid - the same numbers as
    nan_to_num(nanmedian(D with 0 -> nan, axis 0)) (tested equal on a real capture: 0 of 307200 pixels differ), 4.5x
    faster (2026-11-21)."""
    D = np.asarray(D)
    if D.ndim != 3:
        return D.astype(np.float64)
    S = np.sort(D, axis=0).astype(np.float64)            # zeros (no depth) sort first
    nz = (D > 0).sum(axis=0)
    zeros = D.shape[0] - nz
    lo = np.minimum(zeros + (np.maximum(nz, 1) - 1) // 2, D.shape[0] - 1)
    hi = np.minimum(zeros + np.maximum(nz, 1) // 2, D.shape[0] - 1)
    a = np.take_along_axis(S, lo[None], 0)[0]
    b = np.take_along_axis(S, hi[None], 0)[0]
    med = np.where(nz % 2 == 1, a, (a + b) / 2.0)
    return np.where(nz > 0, med, 0.0)


def detect(z):
    """-> (tree dict or None, maple dict or None, notes). b = deg LEFT of the nose, r = mm from the scanner frame."""
    import cv2
    import maple_detect as md
    import tree_detect as td
    bgr = z['color'] if str(z['color_encoding']) != 'rgb8' else cv2.cvtColor(z['color'], cv2.COLOR_RGB2BGR)
    dm = depth_median(z['depth']).astype(np.uint16)       # 2026-11-21: was nanmedian
    mount = json.load(open(MOUNT_F))
    _, ts = td.find(bgr, dm, z['color_K'], mount)
    trees = [c for c in ts if c['tree']]
    tree = max(trees, key=lambda c: c.get('fruit_mm', 0)) if trees else None
    _, ms = md.find(bgr, dm, z['color_K'], mount, md.load_sig())
    # the maple's colour + size, its hue allowed to drift with the light (11-21 morning: hue 2 vs learned 9)
    reds = [c for c in ms if c['maple'] or all(w.startswith('hue') for w in c['why'].split('; '))]
    reds.sort(key=lambda c: -c['px'])                    # 2026-11-21: EVERY maple - one may be an obstacle maple
    notes = ['tree: %s' % ('%+.1f deg, %d mm, fruit %s' % (tree['b'], tree['r'], tree.get('fruit_mm')) if tree
                           else 'none (%d green clumps)' % len(ts)),
             'maples: %s' % (', '.join('%+.1f deg %d mm' % (c['b'], c['r']) for c in reds) if reds
                             else 'none (%d red clumps)' % len(ms))]
    return tree, reds, notes


def fit(meas, L, prior):
    """Gauss-Newton on (x, y, h). meas: [(name, b_deg or None, r_mm or None, sig_b, sig_r)], L: {name: (x, y)}."""
    x = np.array(prior, float)

    def resid(p):
        out = []
        for name, b, r, sb, sr in meas:
            dx, dy = L[name][0] - p[0], L[name][1] - p[1]
            if b is not None:
                out.append(wrap(math.degrees(math.atan2(dy, dx)) - p[2] - b) / sb)
            if r is not None:
                out.append((math.hypot(dx, dy) - r) / sr)
        out += [(p[0] - prior[0]) / SIG_PRIOR_MM, (p[1] - prior[1]) / SIG_PRIOR_MM,
                wrap(p[2] - prior[2]) / SIG_PRIOR_DEG]
        return np.array(out)
    for _ in range(40):
        r0 = resid(x)
        J = np.zeros((len(r0), 3))
        for k, e in enumerate((1.0, 1.0, 0.05)):
            d = np.zeros(3)
            d[k] = e
            J[:, k] = (resid(x + d) - r0) / e
        step = np.linalg.lstsq(J, -r0, rcond=None)[0]
        x = x + step
        x[2] = wrap(x[2])
        if np.abs(step[:2]).max() < 0.5 and abs(step[2]) < 0.01:
            break
    return x


def place(n, prior, log=print, cap=None):
    """-> dict: ok, x, y, h, why, notes. n: an rclpy node; cap(path) -> (npz or None, why) when the caller's node is
    already being spun (m3_pursuit), else this module's own capture."""
    try:
        Z = json.load(open(ZONES_F))
        L = {'M1': tuple(Z['M1'][:2]), 'M3': tuple(Z['M3'][:2])}
    except Exception as e:
        return {'ok': False, 'why': 'no M1/M3 in the zones file (%s)' % e}
    trees, maples_by, notes = [], [], []
    for k in range(CAPTURES_MAX):
        if k >= CAPTURES and _agreeing(trees):
            break
        z, why = (cap or (lambda pth: capture(n, pth)))('/tmp/fpms_place_%d.npz' % k)
        if z is None:
            return {'ok': False, 'why': why}
        tr, mps, nt = detect(z)
        notes.append('capture %d: %s' % (k + 1, ' | '.join(nt)))
        trees.append(None if tr is None else (tr['b'], tr['r'] + TREE_RANGE_OFFSET_MM))
        maples_by.append([(c['b'], c['r']) for c in mps])
    for s in notes:
        log('  ' + s)
    grp = _agreeing(trees)
    if len(trees) > CAPTURES or not grp:
        _keep_disagreeing(len(trees), log)
    if not grp:
        seen = ', '.join('-' if t is None else '%+.1f deg %d mm' % (t[0], t[1] - TREE_RANGE_OFFSET_MM) for t in trees)
        return {'ok': False, 'why': 'the orange tree (M1) was not seen the same way in two captures (%s) - not trusted; '
                                    'point the rover so it sees M1 and M3' % seen, 'notes': notes}
    tb, tr_ = float(np.median([trees[i][0] for i in grp])), float(np.median([trees[i][1] for i in grp]))
    maples = [m for i in grp for m in maples_by[i]]
    best = None
    for mb, mr in maples:                                # 2026-11-21: each maple seen, tried as M3's
        r = _fit_with(tb, tr_, mb, mr, L, prior, notes)
        if r['ok'] and (best is None or r['worst_bearing_deg'] < best['worst_bearing_deg']):
            best = r
    if best is not None:
        if len(maples) > 1:
            best['why'] += ' (of %d maples in view, the one that fits M3)' % len(maples)
        return best
    # M3's maple not usable (hidden, e.g. behind an obstacle maple): the orange tree alone VERIFIES the pose it has
    dx, dy = L['M1'][0] - prior[0], L['M1'][1] - prior[1]
    eb = wrap(math.degrees(math.atan2(dy, dx)) - prior[2] - tb)
    er = math.hypot(dx, dy) - tr_
    out = {'tree': [round(tb, 1), round(tr_)], 'maples': [[round(m[0], 1), round(m[1])] for m in maples],
           'notes': notes, 'prior': [round(v, 1) for v in prior], 'tree_only': True,
           'tree_err': [round(eb, 1), round(er)]}
    if abs(eb) <= TREE_ONLY_B_DEG and abs(er) <= TREE_ONLY_R_MM:
        out.update(ok=True, x=round(prior[0], 1), y=round(prior[1], 1), h=round(prior[2], 2),
                   why='M3\'s maple not usable (%d maple(s) in view, none fits M3) - the orange tree alone agrees with '
                       'the pose (%+.1f deg, %+.0f mm): kept' % (len(maples), eb, er))
    else:
        out.update(ok=False, why='M3\'s maple not usable (%d maple(s) in view, none fits M3) and the orange tree '
                                 'disagrees with the pose (%+.1f deg, %+.0f mm) - not trusted' % (len(maples), eb, er))
    return out


def _agreeing(trees):
    """The largest group of captures whose orange tree agrees (bearing and range), or [] when no two agree."""
    idx = [i for i, t in enumerate(trees) if t is not None]
    best = []
    for i in idx:
        grp = [j for j in idx if abs(wrap(trees[j][0] - trees[i][0])) <= AGREE_B_DEG
               and abs(trees[j][1] - trees[i][1]) <= AGREE_R_MM]
        if len(grp) > len(best):
            best = grp
    return best if len(best) >= 2 else []


def _keep_disagreeing(count, log):
    """Copy the captures of a placement whose captures disagreed, so the cause can be found (never fails the run)."""
    try:
        import shutil
        os.makedirs(DISAGREE_DIR, exist_ok=True)
        stamp = time.strftime('%Y%m%d-%H%M%S')
        for k in range(count):
            src = '/tmp/fpms_place_%d.npz' % k
            if os.path.exists(src):
                shutil.copy(src, os.path.join(DISAGREE_DIR, '%s_%d.npz' % (stamp, k)))
        log('  the captures disagreed - kept in %s (%s_*)' % (DISAGREE_DIR, stamp))
    except Exception as e:
        log('  (could not keep the disagreeing captures: %s)' % e)


def _fit_with(tb, tr_, mb, mr, L, prior, notes):
    """The tree (bearing + range) and ONE maple candidate (bearing; range when it agrees) fitted to M1 / M3."""
    meas = [('M1', tb, tr_, SIG_TREE_B, SIG_TREE_R), ('M3', mb, None, SIG_MAPLE_B, SIG_MAPLE_R)]
    p = fit(meas, L, prior)
    # the maple's range joins only when it agrees with where the fit puts the maple (not the rock in front of it)
    m_pred = math.hypot(L['M3'][0] - p[0], L['M3'][1] - p[1])
    used_mr = abs(mr - m_pred) <= MAPLE_R_AGREE_MM
    if used_mr:
        meas[1] = ('M3', mb, mr, SIG_MAPLE_B, SIG_MAPLE_R)
        p = fit(meas, L, prior)
    worst_b, worst_r = 0.0, 0.0
    for name, b, r, sb, sr in meas:
        dx, dy = L[name][0] - p[0], L[name][1] - p[1]
        worst_b = max(worst_b, abs(wrap(math.degrees(math.atan2(dy, dx)) - p[2] - b)))
        if r is not None:
            worst_r = max(worst_r, abs(math.hypot(dx, dy) - r))
    out = {'x': round(float(p[0]), 1), 'y': round(float(p[1]), 1), 'h': round(float(p[2]), 2),
           'tree': [round(tb, 1), round(tr_)], 'maple': [round(mb, 1), round(mr)], 'maple_range_used': used_mr,
           'worst_bearing_deg': round(worst_b, 1), 'worst_range_mm': round(worst_r), 'notes': notes,
           'prior': [round(v, 1) for v in prior]}
    if worst_b > FIT_MAX_B_DEG or worst_r > FIT_MAX_R_MM:
        out.update(ok=False, why='the trees do not agree (worst %.1f deg / %.0f mm) - not trusted' % (worst_b, worst_r))
        return out
    out.update(ok=True, why='M1 %+.1f deg %d mm, M3 %+.1f deg%s' % (tb, tr_, mb, (' %d mm' % mr) if used_mr else
                                                                         ' (its range is the rock in front - not used)'))
    return out


def main():
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import String
    rclpy.init()
    n = rclpy.create_node('fpms_place_trees')
    got = []

    def yaw(o):
        return math.degrees(math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z)))
    n.create_subscription(PoseStamped, '/fpms/arena_pose',
                          lambda m: got.append((m.pose.position.x, m.pose.position.y, yaw(m.pose.orientation))), 5)
    t0 = time.time()
    while not got and time.time() - t0 < 5.0:
        rclpy.spin_once(n, timeout_sec=0.1)
    prior = got[-1] if got else (186.0, 245.0, 90.0)
    print('pose now (%.0f, %.0f) hdg %.1f%s' % (prior[0], prior[1], prior[2], '' if got else ' (no pose - HOME assumed)'))
    res = place(n, prior)
    if res.get('ok'):
        d = math.hypot(res['x'] - prior[0], res['y'] - prior[1])
        dh = wrap(res['h'] - prior[2])
        res['moved_mm'], res['turned_deg'] = round(d), round(dh, 1)
        print('PLACED from the trees: (%.0f, %.0f) hdg %.1f - %.0f mm / %+.1f deg from the pose it had | %s'
              % (res['x'], res['y'], res['h'], d, dh, res['why']))
        if '--apply' in sys.argv:
            if d < APPLY_MIN_MM and abs(dh) < APPLY_MIN_DEG:
                res['applied'] = False
                print('  within %.0f mm / %.0f deg - the pose is left as it is' % (APPLY_MIN_MM, APPLY_MIN_DEG))
            else:
                pub = n.create_publisher(String, '/fpms/pose/reset', 5)
                t1 = time.time()
                while pub.get_subscription_count() == 0 and time.time() - t1 < 3.0:
                    rclpy.spin_once(n, timeout_sec=0.05)
                pub.publish(String(data='at %.1f %.1f %.2f' % (res['x'], res['y'], res['h'])))
                time.sleep(0.5)
                res['applied'] = True
                print('  -> pose node: "at %.1f %.1f %.2f" (it re-learns its tracking map from there - keep still ~3 s)'
                      % (res['x'], res['y'], res['h']))
    else:
        print('NOT PLACED: %s' % res.get('why'))
    print(json.dumps(res))
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
