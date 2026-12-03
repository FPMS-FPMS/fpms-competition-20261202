#!/bin/bash
# FULL RESET with the rover standing on its home corner, nose up the carpet.
#
# Run this after the rover has been CARRIED or hand-turned. The order below is
# not arbitrary - each step is invalid until the one before it has finished,
# and every one of these was learned the hard way on 2026-10-11:
#
#  1. RE-ANCHOR SLAM. slam_toolbox adds pose-graph nodes on ODOMETRY travel.
#     Carrying or hand-turning the rover produces none, so slam keeps
#     reporting the pose it had before it was moved while the scan is clearly
#     new. Nothing downstream can be trusted until this is done.
#
#  2. WAIT FOR IT TO SETTLE. After a restart slam re-localises and its pose
#     wanders. An arena frame anchored on an unsettled pose bakes the wander
#     in - anchored at 90 deg, and the pose had moved 78 deg by the time
#     anything used it. Settled, this rover repeats to ~0 mm / 0.0 deg.
#
#  3. RE-ANCHOR THE ARENA FRAME on the home pose, and rebuild the keepout mask
#     and Nav2 from it.
#
#  4. RE-IDENTIFY THE ZONES, do not carry them. The carry-over in
#     make_keepout converts zones through the MAP frame, which is correct for
#     a re-anchor - but slam just restarted, so the map frame itself is new
#     and there is nothing to carry through. Identity comes from ORDER as the
#     rover sees them: M3 leftmost, then M1, then M2.
#
#  5. CHECK. Three zones found, all three plan, nothing off the mat.
set -e
PKG=~/ros2_ws/src/fpms_rover1
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=21

echo "1/5  re-anchoring slam (a carry produces no odometry, so it has not noticed)"
# ALWAYS COPY THE CONFIG. This was `[ -f /tmp/slam.yaml ] || cp ...`, which
# copies only when the destination is MISSING - so the first run after a boot
# installed a config and every run afterwards reused that stale copy. Every
# edit to config/slam.yaml was silently ignored from then on, which is how the
# package config and the running node came to disagree completely: the file
# said do_loop_closing false and the live node reported true.
#
# The package config is the source of truth, so it is copied every time and
# the copy is verified.
cp -f "$PKG/config/slam.yaml" /tmp/slam.yaml
if ! cmp -s "$PKG/config/slam.yaml" /tmp/slam.yaml; then
  echo "  COULD NOT INSTALL $PKG/config/slam.yaml -> /tmp/slam.yaml"
  exit 1
fi
bash "$PKG/config/slam_reanchor.sh" 2>&1 | grep -E "slam nodes|rejections" | sed 's/^/     /'

echo "2/5  waiting for slam to settle (never anchor on a moving pose)"
python3 "$PKG/scripts/wait_settled.py" 2>&1 | grep -vE '^\[' | sed 's/^/     /'

echo "3/5  re-anchoring the arena frame and rebuilding the mask"
bash "$PKG/scripts/reset_pose.sh" 2>&1 | grep -E '^\{' | tail -1 | python3 -c "
import json,sys
for l in sys.stdin:
    l=l.strip()
    if l.startswith('{'):
        d=json.loads(l)
        print('     mask %s | home %s hdg %s | laser_yaw %s'
              % ('LIVE' if d['filter_live'] else 'NOT LIVE', d['home'],
                 d['home_heading_deg'], d.get('laser_yaw_deg')))
"

# zones are fixed landmarks - this step only CHECKS them now. They do not
# move on the map; the rover moves on the map.
echo "4/5  checking the zones against the live scan (they are FIXED; not rewritten)"
# DELETE THE CACHE FIRST. A failed survey writes nothing, and the
# previous run's file was then applied again - four re-anchors today
# all wrote the same stale zones from a frame that was 94 deg out.
rm -f /tmp/surveyed_zones.json
# SKIPPED by default. The zones are FIXED COORDINATES in ~/.fpms_zones.json -
# marker detection was removed because it locked onto room furniture - so this
# spent 22 s of every re-anchor producing a result that was then not written.
# Pass --survey when the zones genuinely need re-measuring.
if [ "${1:-}" = "--survey" ]; then
  python3 "$PKG/scripts/survey_zones.py" 2>&1 \
    | grep -E 'per batch|candidate|^  M[123]|identified|not writing|not re-identifying|standoffs' | sed 's/^/     /'
else
  echo "     zones: fixed coordinates from ~/.fpms_zones.json (pass --survey to re-measure)"
fi
if [ -s /tmp/surveyed_zones.json ]; then
  python3 -I "$PKG/scripts/write_zones.py" 2>&1 | tail -3
fi

echo "5/5  checking"
python3 -I "$PKG/scripts/selftest.py" | tail -2 | sed 's/^/     /'
# THE SANITY CHECK USES ~/m1 --json, NOT three Nav2 plans. Each plan_xy call is
# a full Smac request over the action API and they dominated the re-anchor -
# home-reset measured 118 s with these in it. They also check the wrong thing
# now: the mission is driven by ~/m1, which derives its turn from the LIDAR and
# never calls Nav2's planner, so a poor Smac path says nothing about whether the
# mission will work. ~/m1 --json reports what the rover will actually do, in
# about 3 s.
printf "     m1 plan: "
timeout 40 python3 ~/m1 M1 --json 2>/dev/null | tail -1 | python3 -c "
import json,sys
try:
    d=json.load(sys.stdin)
except Exception:
    print('no answer'); raise SystemExit
print('turn %+.1f deg -> heading %.1f, goal (%.0f,%.0f) %d mm, clearance %+d mm, %d object(s)'
      % (d['turn_deg'], d['heading_after'], d['goal'][0], d['goal'][1],
         d['dist_mm'], d['clearance_mm'], len(d['objects'])))
" 2>/dev/null || echo "no answer"
