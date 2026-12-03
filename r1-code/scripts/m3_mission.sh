#!/bin/bash
# THE FULL M3 MISSION, IN ONE COMMAND.
#
#   ~/m3-mission            check everything, print the plan, move nothing
#   ~/m3-mission --go       fly it: out to M3's standoff, face it, come home
#   ~/m3-mission --go --no-anchor     keep the frame exactly as it is
#
# M3 IS NOT M1, AND THIS SCRIPT EXISTS BECAUSE OF THE DIFFERENCES. All four are
# measured, not assumed:
#
# 1. M3 SITS 29 MM BEYOND THE ARENA'S FAR EDGE, at (193,1979) on a 1950-deep
#    mat. Confirmed by the scanner when the line was clear: 17 returns put it
#    at (188,1994), 16 mm from the survey. So the rover's body can never get
#    close: its centre reaches about y 1600, measured against the planner,
#    which refused every goal at y 1689 and accepted y 1600.
#
# 2. ITS GOAL IS CHOSEN ON AN ARC, not slid along the rover's bearing. Standing
#    off along the line from HOME lands 8 mm from the drivable limit, and this
#    drive holds a line to 30-70 mm. plan_xy picks the point on the arc with
#    the most room: 540 mm out from -60 deg, with 84 mm of margin.
#
# 3. SO THE APPROACH DOES NOT POINT AT THE MARKER, and the run ends with a
#    facing pivot (--face). Measured: it arrived on heading 81.8 while M3 lay
#    at 120.0 from the standoff - 38 deg apart. Without the pivot the rover
#    would stop square to its approach, pointing nowhere near M3.
#
# 4. WHICH MEANS THE RETRACE MUST AIM FIRST (--aim). The facing pivot leaves
#    the nose ~38 deg off the line home, and reversing from there would travel
#    38 deg off course - the cross-track controller saturates long before it
#    can remove that. M1 needs none of this: its nose finishes pointing at its
#    marker, so the way home is already directly behind.
#
# AND IT DOES NOT GATE ON SEEING M3, deliberately. Mapped over 7711 scans from
# two vantage points: M3 is a low box and the scan plane descends past it with
# range - seen at 1829 mm, NOT ONE return in 1777 scans at 1351 mm, with solid
# returns 212-526 mm behind it. At the 540 mm standoff the beam sits ~100 mm up
# and the box is ~55-70 mm tall, so THE ROVER CANNOT SEE M3 FROM WHERE IT
# STOPS, and it gets worse as it approaches. The marker is a surveyed
# coordinate; the lidar's job on this mission is the obstacles.
#
# ~/estop stops it - and remember estop KILLS drive_node, which is why that is
# the first thing checked below.
#
# NO `set -u`: ROS 2's own setup.bash references unbound variables.
GO=""
ANCHOR="auto"
for a in "$@"; do
  case "$a" in
    --go) GO="--go" ;;
    --no-anchor) ANCHOR="never" ;;
    --anchor) ANCHOR="force" ;;
    *) echo "  usage: m3-mission [--go] [--anchor|--no-anchor]"; exit 2 ;;
  esac
done
export ROS_DOMAIN_ID=21
source /opt/ros/humble/setup.bash
PKG=$HOME/ros2_ws/src/fpms_rover1

echo "=================================================================="
echo "  FULL M3 MISSION    $([ -n "$GO" ] && echo DRIVING || echo '(check only)')"
echo "=================================================================="

echo
echo "--- 1/6  what is running ---"
NODES=$(timeout 20 ros2 node list 2>/dev/null)
nd=0; ns=0; nn=0
echo "$NODES" | grep -q "/drive_node"     || nd=1
echo "$NODES" | grep -q "/slam_toolbox"   || ns=1
echo "$NODES" | grep -q "/planner_server" || nn=1
printf "  %-16s %s\n" "drive_node"     "$([ $nd = 0 ] && echo up || echo 'MISSING - estop kills it')"
printf "  %-16s %s\n" "slam_toolbox"   "$([ $ns = 0 ] && echo up || echo MISSING)"
printf "  %-16s %s\n" "planner_server" "$([ $nn = 0 ] && echo up || echo MISSING)"
if [ -n "$GO" ]; then
  if [ $nd = 1 ]; then
    echo "  starting drive_node"
    nohup setsid bash "$PKG/scripts/drive_up.sh" > /tmp/drive_up.log 2>&1 &
    sleep 9
  fi
  if [ $ns = 1 ]; then
    echo "  starting slam (home-reset, which also anchors)"
    timeout 340 bash ~/home-reset > /tmp/m3_anchor.log 2>&1
    tail -3 /tmp/m3_anchor.log | sed 's/^/    /'
    ANCHOR="done"; nn=1
  fi
  if [ $nn = 1 ]; then
    echo "  starting Nav2 (the map frame moves when slam restarts)"
    for b in planner_server controller_server bt_navigator lifecycle_manager \
             smoother_server velocity_smoother behavior_server \
             waypoint_follower map_server; do pkill -x "$b" 2>/dev/null; done
    sleep 2
    timeout 300 bash ~/nav-up > /tmp/m3_nav.log 2>&1
    grep -c "compute_path_to_pose" /tmp/m3_nav.log | sed 's/^/    planner action present: /'
  fi
fi

echo
echo "--- 2/6  where is it? ---"
P=$(timeout 30 python3 ~/pose 2>/dev/null | tail -1)
set -- $P
SX=$1; SY=$2; SH=$3
if [ "$SX" = "NOPOSE" ] || [ -z "$SX" ]; then
  echo "  NO POSE on /rover/arena_pose - is slam up? not driving."; exit 1
fi
AWAY=$(python3 -c "import math;print(int(math.hypot($SX-223,$SY-316)))")
MARGIN=$(python3 -c "print(int(min($SX-170,1115-$SX,$SY-170,1765-$SY)))")
echo "  pose ($SX, $SY) hdg $SH"
echo "  $AWAY mm from HOME, $MARGIN mm of margin to the drivable edge"
if [ "$MARGIN" -lt 0 ]; then
  echo "  OUTSIDE the drivable area - run ~/recover-home --go first, or lift"
  echo "  it onto HOME. Not driving."; exit 1
fi
# A START WITH NO ROOM IS A REFUSED RUN WAITING TO HAPPEN, and it already
# happened: the first M3 attempt planned a perfectly good route and then
# stopped on its first segment with "off the mat at (460,169)" - the rover was
# ONE MILLIMETRE outside the bound. The drive is right to refuse, but finding
# out after the pivot wastes the run, so it is checked here instead.
#
# 40 mm, because the line hold runs at 30-70 mm of cross-track and the first
# thing a segment does is move.
if [ "$MARGIN" -lt 40 ]; then
  echo
  echo "  ONLY $MARGIN mm OF MARGIN TO THE DRIVABLE EDGE."
  echo "  The drive will refuse as soon as it moves, and it would do so AFTER"
  echo "  the pivot - so this is stopped here instead."
  echo
  echo "  Move it inward first, whichever suits:"
  echo "      python3 ~/recover-home --go      drives it back toward HOME"
  echo "      python3 ~/route HOME --go        plans a route home"
  echo "  or lift it onto the HOME square and re-run with --anchor."
  if [ -n "$GO" ]; then exit 1; fi
  echo "  (check-only run, so continuing to show the plan)"
fi
if [ -n "$GO" ] && [ "$ANCHOR" != "done" ] && [ "$ANCHOR" != "never" ]; then
  if [ "$ANCHOR" = "force" ] || [ "$AWAY" -le 25 ]; then
    echo "  re-anchoring on HOME"
    timeout 340 bash ~/home-reset > /tmp/m3_anchor.log 2>&1
    tail -3 /tmp/m3_anchor.log | sed 's/^/    /'
    for b in planner_server controller_server bt_navigator lifecycle_manager \
             smoother_server velocity_smoother behavior_server \
             waypoint_follower map_server; do pkill -x "$b" 2>/dev/null; done
    sleep 2
    timeout 300 bash ~/nav-up > /tmp/m3_nav.log 2>&1
    P=$(timeout 30 python3 ~/pose 2>/dev/null | tail -1); set -- $P
    SX=$1; SY=$2; SH=$3
    echo "    now ($SX, $SY) hdg $SH"
  else
    echo "  $AWAY mm from HOME, so NOT re-anchoring - a re-anchor asserts it is"
    echo "  ON home and would write that error into M3's goal, and M3 has the"
    echo "  least room of the three to absorb it. Driving from here."
  fi
fi

echo
echo "--- 3/6  the start, which the return retraces to ---"
echo "  ($SX, $SY) hdg $SH"
echo "{\"start\":[$SX,$SY,$SH],\"zone\":\"M3\",\"by\":\"m3-mission\"}" \
  > /tmp/fpms_journey.json

echo
echo "--- 4/6  clear the costmaps, THEN plan ---"
# A STALE COSTMAP REFUSES EVERY GOAL IN THE FAR HALF OF THE MAT, and it does it
# silently: "no path found - the goal may be unreachable with this turning
# radius, or blocked by the keepout mask", which points at the planner and the
# mask and away from the real cause.
#
# Measured right after an M3 run: planning to M3 from (190,383) was refused,
# and so was EVERY probe goal out there - (463,1511), (463,1400), (550,1500),
# (650,1500), (463,1300), (700,1600). Meanwhile HOME, 71 mm away, planned in 3
# poses. The same M3 goal had planned in 49 poses minutes earlier from HOME.
# Nothing physical had changed: the marks the rover laid down driving up the mat
# and back were still in the costmap, sealing the corridor behind it.
#
# So the two costmaps are cleared before every plan. It costs about a second and
# removes a failure that looks exactly like a planner or keepout fault.
for svc in "/global_costmap/clear_entirely_global_costmap" \
           "/local_costmap/clear_entirely_local_costmap"; do
  timeout 40 ros2 service call "$svc" nav2_msgs/srv/ClearEntireCostmap "{}" \
    > /dev/null 2>&1 \
    && echo "  cleared ${svc%%/clear*}" \
    || echo "  could NOT clear ${svc%%/clear*} - planning anyway"
done
sleep 3
echo
echo "  the plan:"
timeout 260 python3 ~/route M3 2>&1 | grep -vE "^\[" \
  | grep -E "planner:|tolerance|segment|approach_why|M3 lies" | tail -10 | sed 's/^/  /'
if [ -z "$GO" ]; then
  echo
  echo "  (nothing moved - pass --go to fly it)"
  exit 0
fi

echo
echo "--- 5/6  OUT to M3, ending facing it ---"
timeout 700 python3 ~/route M3 --go --face > /tmp/m3_out.log 2>&1
grep -vE "^\[" /tmp/m3_out.log | grep -E \
  "segment\(s\)|pivot|landed|facing|ARRIVED|BLOCKED|planner said|off the mat|DEAD" \
  | tail -14 | sed 's/^/  /'
OUTMM=$(grep -oE "[0-9]+ mm from the goal" /tmp/m3_out.log \
        | grep -oE "^[0-9]+" | tail -1)
FACE=$(grep -oE "wanted [0-9.]+ \([0-9.]+ off\)" /tmp/m3_out.log \
       | grep -oE "\([0-9.]+" | tr -d "(" | tail -1)
[ -z "$OUTMM" ] && echo "  OUTBOUND DID NOT ARRIVE - bringing it home anyway"

echo
echo "--- 6/6  HOME: aim down the line, reverse the exact distance, face forward ---"
timeout 700 python3 ~/retrace --go --aim "$SX" "$SY" > /tmp/m3_back.log 2>&1
grep -vE "^\[" /tmp/m3_back.log | grep -E \
  "the line back|aim down|leaving it|it drove|drove the full|now \(|landed|DONE|from the outbound|BLOCKED|DEAD" \
  | tail -14 | sed 's/^/  /'
BACKMM=$(grep -oE "[0-9]+ mm from the outbound start" /tmp/m3_back.log \
         | grep -oE "^[0-9]+" | tail -1)
SQ=$(grep -oE "[0-9]+\.[0-9]+ deg off 90" /tmp/m3_back.log \
     | grep -oE "^[0-9]+\.[0-9]+" | tail -1)

echo
echo "=================================================================="
echo "  M3 MISSION SUMMARY"
echo "    started at    ($SX, $SY) hdg $SH"
echo "    out to M3     ${OUTMM:-did not arrive} mm from the standoff, facing it to ${FACE:-?} deg"
echo "    back          ${BACKMM:-?} mm from the start, ${SQ:-?} deg off 90"
echo "    logs          /tmp/m3_out.log  /tmp/m3_back.log"
echo "    NOTE: M3 itself is not visible from the standoff - it is below the"
echo "          scan plane at that range. The marker is a surveyed coordinate."
echo "=================================================================="
[ -n "$OUTMM" ] && [ -n "$BACKMM" ] && exit 0 || exit 1
