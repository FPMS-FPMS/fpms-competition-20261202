#!/bin/bash
# THE FULL M1 MISSION, IN ONE COMMAND.
#
#   ~/m1-mission            check everything, print the plan, move nothing
#   ~/m1-mission --go       fly it: out to M1, then back the exact distance
#   ~/m1-mission --go M2    a different marker
#   ~/m1-mission --go --no-anchor    keep the frame exactly as it is
#
# WHAT IT DOES, and why in this order:
#
#   1. BRINGS UP WHAT IS MISSING. Each piece is checked and started only if it
#      is absent, because starting a second copy of any of them is worse than
#      not starting it at all.
#
#      drive_node is checked FIRST and explicitly, because ~/estop KILLS IT -
#      and neither home-reset nor nav-up brings it back. That cost a whole run:
#      the mission planned correctly, commanded a pivot, and the rover sat
#      there while the log reported "landed 90.0 (18.0 off)". Nothing downstream
#      can tell a dead motor node from a jammed rover.
#
#   2. ANCHORS ON HOME only when the rover is actually standing there. A
#      re-anchor does not measure where the rover is, it ASSERTS it is on HOME
#      and rewrites the frame to say so, so doing it from 300 mm away writes
#      300 mm of error into every goal.
#
#   3. RECORDS THE START POSE, so the return knows the exact distance to
#      retrace. This is the number the whole second half depends on.
#
#   4. OUT: Nav2's SmacPlanner2D finds the shortest route around whatever the
#      scan currently shows; it is cut into the fewest straight segments that
#      still clear, and each corner is a pivot. ONE segment on a clear mat.
#
#   5. BACK: reverses the exact distance driven out, with no pivot first, so it
#      retraces the same line - then one pivot to face forward.
#
# MEASURED, this exact build, 2026-10-15:
#   out  101 mm from the goal, 1 pivot 1.1 deg off, 1352 mm straight, 0 reversals
#   back the full 1456 mm, finished 142 mm from the start, 1.5 deg off 90
#   and 11 consecutive out-and-back missions with no failures before that.
#
# ~/estop stops it. The board LATCHES motor commands, so killing this script
# does NOT stop the rover - and remember estop kills drive_node with it.
#
# NO `set -u`: ROS 2's own setup.bash references unbound variables.
GO=""
ZONE="M1"
ANCHOR="auto"
for a in "$@"; do
  case "$a" in
    --go) GO="--go" ;;
    --no-anchor) ANCHOR="never" ;;
    --anchor) ANCHOR="force" ;;
    M1|M2|M3) ZONE="$a" ;;
    *) echo "  usage: m1-mission [--go] [--anchor|--no-anchor] [M1|M2|M3]"
       exit 2 ;;
  esac
done
export ROS_DOMAIN_ID=21
source /opt/ros/humble/setup.bash
PKG=$HOME/ros2_ws/src/fpms_rover1

echo "=================================================================="
echo "  FULL $ZONE MISSION    $([ -n "$GO" ] && echo DRIVING || echo '(check only)')"
echo "=================================================================="

# ---------------------------------------------------------------- 1. bring-up
echo
echo "--- 1/5  what is running ---"
NODES=$(timeout 20 ros2 node list 2>/dev/null)
need_drive=0; need_slam=0; need_nav=0
echo "$NODES" | grep -q "/drive_node"     || need_drive=1
echo "$NODES" | grep -q "/slam_toolbox"   || need_slam=1
echo "$NODES" | grep -q "/planner_server" || need_nav=1
printf "  %-16s %s\n" "drive_node"     "$([ $need_drive = 0 ] && echo up || echo 'MISSING - estop kills it')"
printf "  %-16s %s\n" "slam_toolbox"   "$([ $need_slam  = 0 ] && echo up || echo MISSING)"
printf "  %-16s %s\n" "planner_server" "$([ $need_nav   = 0 ] && echo up || echo MISSING)"

if [ -z "$GO" ]; then
  [ $((need_drive+need_slam+need_nav)) -gt 0 ] \
    && echo "  (--go would start what is missing)"
else
  if [ $need_drive = 1 ]; then
    echo "  starting drive_node"
    nohup setsid bash "$PKG/scripts/drive_up.sh" > /tmp/drive_up.log 2>&1 &
    sleep 9
  fi
  if [ $need_slam = 1 ]; then
    echo "  starting slam (via home-reset, which also anchors)"
    timeout 340 bash ~/home-reset > /tmp/mission_anchor.log 2>&1
    tail -3 /tmp/mission_anchor.log | sed 's/^/    /'
    ANCHOR="done"
    need_nav=1      # the map frame moved, so Nav2 must be restarted
  fi
  if [ $need_nav = 1 ]; then
    echo "  starting Nav2"
    for b in planner_server controller_server bt_navigator lifecycle_manager \
             smoother_server velocity_smoother behavior_server \
             waypoint_follower map_server; do pkill -x "$b" 2>/dev/null; done
    sleep 2
    timeout 300 bash ~/nav-up > /tmp/mission_nav.log 2>&1
    grep -c "compute_path_to_pose" /tmp/mission_nav.log \
      | sed 's/^/    planner action present: /'
  fi
fi

# ----------------------------------------------------------------- 2. anchor
echo
echo "--- 2/5  where is it, and should the frame be re-anchored? ---"
P=$(timeout 30 python3 ~/pose 2>/dev/null | tail -1)
set -- $P
SX=$1; SY=$2; SH=$3
if [ "$SX" = "NOPOSE" ] || [ -z "$SX" ]; then
  echo "  NO POSE on /rover/arena_pose - is slam up? not driving."
  exit 1
fi
AWAY=$(python3 -c "import math;print(int(math.hypot($SX-223,$SY-316)))")
MARGIN=$(python3 -c "print(int(min($SX-185,1115-$SX,$SY-185,1765-$SY)))")
echo "  pose ($SX, $SY) hdg $SH"
echo "  $AWAY mm from HOME, $MARGIN mm of margin to the drivable edge"
if [ "$MARGIN" -lt 0 ]; then
  echo "  OUTSIDE the drivable area - run ~/recover-home --go first,"
  echo "  or lift it onto HOME. Not driving."
  exit 1
fi
if [ -n "$GO" ] && [ "$ANCHOR" != "done" ] && [ "$ANCHOR" != "never" ]; then
  if [ "$ANCHOR" = "force" ] || [ "$AWAY" -le 25 ]; then
    echo "  re-anchoring on HOME"
    timeout 340 bash ~/home-reset > /tmp/mission_anchor.log 2>&1
    tail -3 /tmp/mission_anchor.log | sed 's/^/    /'
    for b in planner_server controller_server bt_navigator lifecycle_manager \
             smoother_server velocity_smoother behavior_server \
             waypoint_follower map_server; do pkill -x "$b" 2>/dev/null; done
    sleep 2
    timeout 300 bash ~/nav-up > /tmp/mission_nav.log 2>&1
    P=$(timeout 30 python3 ~/pose 2>/dev/null | tail -1)
    set -- $P
    SX=$1; SY=$2; SH=$3
    echo "    now ($SX, $SY) hdg $SH"
  else
    echo "  $AWAY mm from HOME, so NOT re-anchoring - a re-anchor would assert"
    echo "  it is on HOME and bake that error into every goal. Driving from here."
  fi
fi

# ------------------------------------------------------- 3. record the start
echo
echo "--- 3/5  the start, which the return retraces to ---"
echo "  ($SX, $SY) hdg $SH"
echo "{\"start\":[$SX,$SY,$SH],\"zone\":\"$ZONE\",\"by\":\"m1-mission\"}" \
  > /tmp/fpms_journey.json

if [ -z "$GO" ]; then
  echo
  echo "--- 4/5  out (plan only) ---"
  timeout 260 python3 ~/route "$ZONE" 2>&1 | grep -vE "^\[" | tail -12
  echo
  echo "  (nothing moved - pass --go to fly it)"
  exit 0
fi

# -------------------------------------------------------------------- 4. out
echo
echo "--- 4/5  OUT to $ZONE ---"
timeout 600 python3 ~/route "$ZONE" --go > /tmp/mission_out.log 2>&1
RCO=$?
grep -vE "^\[" /tmp/mission_out.log | grep -E \
  "segment\(s\)|pivot|landed|ARRIVED|BLOCKED|planner said|off the mat|DEAD|mm left" \
  | tail -12 | sed 's/^/  /'
OUTMM=$(grep -oE "[0-9]+ mm from the goal" /tmp/mission_out.log \
        | grep -oE "^[0-9]+" | tail -1)
if [ -z "$OUTMM" ]; then
  echo "  OUTBOUND DID NOT ARRIVE - bringing it home anyway"
fi

# ------------------------------------------------------------------- 5. back
echo
echo "--- 5/5  BACK the exact distance, then face forward ---"
timeout 600 python3 ~/retrace --go "$SX" "$SY" > /tmp/mission_back.log 2>&1
RCB=$?
grep -vE "^\[" /tmp/mission_back.log | grep -E \
  "it drove|reversing|drove the full|now \(|pivot|landed|DONE|from the outbound|BLOCKED|DEAD|off the mat" \
  | tail -12 | sed 's/^/  /'
BACKMM=$(grep -oE "[0-9]+ mm from the outbound start" /tmp/mission_back.log \
         | grep -oE "^[0-9]+" | tail -1)
SQ=$(grep -oE "[0-9]+\.[0-9]+ deg off 90" /tmp/mission_back.log \
     | grep -oE "^[0-9]+\.[0-9]+" | tail -1)

echo
echo "=================================================================="
echo "  MISSION SUMMARY"
echo "    started at        ($SX, $SY) hdg $SH"
echo "    out to $ZONE        ${OUTMM:-did not arrive} mm from the goal"
echo "    back              ${BACKMM:-?} mm from the start, ${SQ:-?} deg off 90"
echo "    logs              /tmp/mission_out.log  /tmp/mission_back.log"
echo "=================================================================="
[ -n "$OUTMM" ] && [ -n "$BACKMM" ] && exit 0 || exit 1
