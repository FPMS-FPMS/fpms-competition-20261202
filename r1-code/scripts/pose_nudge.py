#!/usr/bin/env python3
"""Correct the arena frame by a small offset, without a full re-anchor.

    ~/pose-nudge                       show the frame and what a nudge means
    ~/pose-nudge --dx 30 --dy -12      the rover is really 30 mm +x, 12 mm -y
                                       of where the dashboard says    (dry run)
    ~/pose-nudge --dx 30 --go          apply it
    ~/pose-nudge --dh 2.5 --go         the rover really points 2.5 deg further
                                       anticlockwise than reported
    ~/pose-nudge --home --go           assert it is standing exactly on HOME

WHY THIS EXISTS, ALONGSIDE RESET POSE. Reset pose declares "the rover is on
HOME" and rebuilds the whole arena transform from that. It is the right tool
when the rover has been lifted and put back, and the wrong one when the frame
is merely a couple of centimetres out: it needs the rover to actually BE on
home, it restarts Nav2, and it throws away a good heading to re-measure it.

A nudge changes only the offset, keeps everything else, and needs no restart -
odom_node re-reads this file when its mtime changes, which is the same
mechanism reset_pose.sh relies on.

THE MATHS, because a sign error here silently moves the whole arena. The frame
stores dx_mm, dy_mm, theta_deg, and the planner uses:

    to_map(ax, ay)  = ( c*ax - s*ay + dx ,  s*ax + c*ay + dy )
    to_arena(mx,my) = R(-th) * ( [mx,my] - [dx,dy] )

The operator's correction `e` says "the arena pose SHOULD read e more than it
does" for the rover's unchanged physical position. Solving

    R(-th) * (m - d_new) = R(-th) * (m - d_old) + e

gives d_new = d_old - R(th) * e, i.e.

    dx_new = dx_old - (c*ex - s*ey)
    dy_new = dy_old - (s*ex + c*ey)

Heading is simpler: the arena heading is the map heading minus theta_deg, so to
make the reported heading larger by eh, theta_deg must DECREASE by eh.

Nothing here moves the rover. It only changes what the numbers mean - which is
why the limits below are small: a nudge is a correction, not a relocation.
"""
import json
import math
import os
import shutil
import sys
import time

TF_F = os.path.expanduser('~/.fpms_arena_tf.json')
MAX_MM = 250.0          # beyond this, re-anchor properly instead
MAX_DEG = 12.0
HOME_ARENA = (223.0, 316.0)


def read_tf():
    with open(TF_F) as f:
        return json.load(f)


def live_pose():
    """The arena pose the dashboard is showing right now, via ~/pose."""
    try:
        import subprocess
        r = subprocess.run(['python3', os.path.expanduser('~/pose')],
                           capture_output=True, text=True, timeout=30)
        line = (r.stdout or '').strip().splitlines()[-1].split()
        return float(line[0]), float(line[1]), float(line[2])
    except Exception:
        return None


def main():
    go = '--go' in sys.argv
    want_json = '--json' in sys.argv
    ex = ey = eh = 0.0
    for i, a in enumerate(sys.argv):
        if a == '--dx' and i + 1 < len(sys.argv):
            ex = float(sys.argv[i + 1])
        elif a == '--dy' and i + 1 < len(sys.argv):
            ey = float(sys.argv[i + 1])
        elif a == '--dh' and i + 1 < len(sys.argv):
            eh = float(sys.argv[i + 1])

    tf = read_tf()
    here = live_pose()

    # --home: work out the correction that makes the CURRENT pose read as HOME
    if '--home' in sys.argv:
        if here is None:
            print(json.dumps({'ok': False, 'why': 'no live pose to correct'})
                  if want_json else '  no live pose - is slam up?')
            return 1
        ex = HOME_ARENA[0] - here[0]
        ey = HOME_ARENA[1] - here[1]
        eh = 90.0 - here[2]
        eh = (eh + 180.0) % 360.0 - 180.0

    mag = math.hypot(ex, ey)
    if mag > MAX_MM or abs(eh) > MAX_DEG:
        why = ('a nudge is a correction, not a relocation: %.0f mm / %.1f deg '
               'exceeds the %.0f mm / %.0f deg limit. Re-anchor with reset '
               'pose instead.' % (mag, eh, MAX_MM, MAX_DEG))
        print(json.dumps({'ok': False, 'why': why}) if want_json
              else '  REFUSED: ' + why)
        return 1

    # THE ROTATION MUST PIVOT ABOUT THE ROVER, NOT THE FRAME ORIGIN.
    #
    # The first version computed the new offset with the OLD theta and then
    # changed theta as well. Rotating the frame pivots everything about the
    # frame's origin, which drags the rover's reported position with it -
    # measured: a +30 mm / -12 mm / +2 deg correction moved the reported pose
    # by only +19 mm / -3 mm. The round trip still cancelled out, which is
    # exactly why this needed testing rather than reasoning about.
    #
    # Done properly. We want the rover's unchanged map position m to read as
    # a_old + e in the new frame:
    #
    #     R(-th_new) * (m - d_new) = R(-th_old) * (m - d_old) + e
    #  => d_new = m - R(th_new)*R(-th_old)*(m - d_old) - R(th_new)*e
    #
    # which needs m, so the correction is anchored on where the rover actually
    # is. Without a live pose a heading nudge cannot be placed, and asking for
    # one is refused rather than silently applied about the wrong point.
    th_old = math.radians(tf['theta_deg'])
    th_new = math.radians(tf['theta_deg'] - eh)
    co, so = math.cos(th_old), math.sin(th_old)
    cn, sn = math.cos(th_new), math.sin(th_new)

    if here is None:
        if eh != 0.0:
            why = ('a heading correction needs a live pose to pivot about - '
                   'is slam up?')
            print(json.dumps({'ok': False, 'why': why}) if want_json
                  else '  REFUSED: ' + why)
            return 1
        mx = my = None
    else:
        # the rover's map position, through the OLD frame
        mx = co * here[0] - so * here[1] + tf['dx_mm']
        my = so * here[0] + co * here[1] + tf['dy_mm']

    new = dict(tf)
    if mx is None:
        # translation only, no rotation: the offset shifts directly
        new['dx_mm'] = tf['dx_mm'] - (co * ex - so * ey)
        new['dy_mm'] = tf['dy_mm'] - (so * ex + co * ey)
    else:
        ux, uy = mx - tf['dx_mm'], my - tf['dy_mm']
        # R(-th_old) applied to u
        ax = co * ux + so * uy
        ay = -so * ux + co * uy
        # then R(th_new), plus R(th_new)*e
        new['dx_mm'] = mx - (cn * ax - sn * ay) - (cn * ex - sn * ey)
        new['dy_mm'] = my - (sn * ax + cn * ay) - (sn * ex + cn * ey)
    new['theta_deg'] = tf['theta_deg'] - eh
    new['nudged_at'] = time.time()
    new['nudge_mm'] = [round(ex, 1), round(ey, 1)]
    new['nudge_deg'] = round(eh, 2)

    if not want_json:
        print('  arena frame: dx %.1f  dy %.1f  theta %.3f'
              % (tf['dx_mm'], tf['dy_mm'], tf['theta_deg']))
        if here:
            print('  pose now   : (%.0f, %.0f) hdg %.1f' % here)
            print('  pose after : (%.0f, %.0f) hdg %.1f'
                  % (here[0] + ex, here[1] + ey, here[2] + eh))
        print('  correction : %+.1f mm x, %+.1f mm y, %+.2f deg' % (ex, ey, eh))
        print('  frame after: dx %.1f  dy %.1f  theta %.3f'
              % (new['dx_mm'], new['dy_mm'], new['theta_deg']))
    if ex == 0.0 and ey == 0.0 and eh == 0.0:
        if want_json:
            print(json.dumps({'ok': True, 'applied': False,
                              'why': 'nothing to correct'}))
        else:
            print('  nothing to correct')
        return 0
    if not go:
        if want_json:
            print(json.dumps({'ok': True, 'applied': False,
                              'nudge_mm': [ex, ey], 'nudge_deg': eh,
                              'why': 'dry run - pass --go'}))
        else:
            print('\n  (dry run - pass --go to apply)')
        return 0

    shutil.copy2(TF_F, TF_F + '.before-nudge')
    tmp = TF_F + '.tmp'
    with open(tmp, 'w') as f:
        json.dump(new, f, indent=1)
    os.replace(tmp, TF_F)          # atomic: odom_node must never read a
    #                                half-written frame
    after = live_pose()
    if want_json:
        print(json.dumps({'ok': True, 'applied': True,
                          'nudge_mm': [ex, ey], 'nudge_deg': eh,
                          'pose': list(after) if after else None}))
    else:
        print('\n  applied. previous frame saved as %s.before-nudge' % TF_F)
        if after:
            print('  pose now reads (%.0f, %.0f) hdg %.1f' % after)
    return 0


if __name__ == '__main__':
    sys.exit(main())
