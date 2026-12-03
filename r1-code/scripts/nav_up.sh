#!/bin/bash
# Bring up the FULL navigation stack: plan + follow + behaviour tree.
#
# This is what makes "go anywhere from anywhere" possible. nav2_up.sh starts
# only the planner, which produces a path that nothing follows.
#
# LIFECYCLE ORDER MATTERS and is not alphabetical:
#   filter_mask_server        serves the keepout PGM
#   costmap_filter_info_server tells the costmaps how to read it
#   planner_server            global path (Smac Hybrid)
#   controller_server         follows it (Regulated Pure Pursuit)
#   bt_navigator              exposes NavigateToPose and re-plans
# The mask must exist before any costmap configures its filter, and the
# planner and controller must be up before the BT that drives them.
#
# Kills by BINARY PATH: killing a `ros2 run` wrapper orphans the real node.
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=21
# ONE AT A TIME. Two overlapping invocations raced on 2026-10-14: each ran its
# kill loop before the other had launched bt_navigator, so BOTH survived and
# the graph carried two /navigate_to_pose action servers with identical command
# lines. A goal then reaches exactly one of them and which one is undefined.
# Now that reset_pose.sh calls this script too, a RESET POSE pressed during
# bring-up would hit that race, so the second caller waits here instead.
# NOT `exec 9>lock; flock 9`: fd 9 is inherited by every `setsid nohup` node
# launched below, so the lock stays held for as long as Nav2 runs and the next
# caller blocks forever. `flock --close` closes the descriptor in the child
# before exec, so the daemons never hold it, while flock itself keeps the lock
# until this script exits.
if [ -z "${NAV_UP_LOCK_HELD:-}" ]; then
  export NAV_UP_LOCK_HELD=1
  # bash + an absolute path: flock execs the command itself, so a bare
  # relative $0 (bash nav_up.sh) is not found and the exec bit and the
  # ~/nav-up symlink would both matter. readlink -f settles all three.
  exec flock --close /tmp/nav_up.lock bash "$(readlink -f "$0")" "$@"
fi

PKG=~/ros2_ws/src/fpms_rover1
PLAN=$PKG/config/nav2_planner.yaml
NAV=$PKG/config/nav2_nav.yaml
CM=$PKG/config/collision_monitor.yaml

# THE COLLISION MONITOR MUST BE IN THIS LIST. It was not, when it was first
# wired in, and every bring-up then stacked ANOTHER one: three live
# collision_monitor processes, all publishing /cmd_vel, all with the same node
# name. The chain assertion at the end of this script is what caught it -
# "/cmd_vel has 3 publishers" - which is precisely the "two things fighting
# over the wheels" case it exists to refuse.
for pat in 'nav2_planner/planner_server' 'nav2_controller/controller_server' 'nav2_velocity_smoother/velocity_smoother' \
           'nav2_collision_monitor/collision_monitor' 'nav2_smoother/smoother_server' \
           'nav2_bt_navigator/bt_navigator' 'nav2_lifecycle_manager/lifecycle_manager' \
           'nav2_map_server/map_server' 'nav2_map_server/costmap_filter_info_server'; do
  for p in $(pgrep -f "$pat"); do kill -9 "$p" 2>/dev/null; done
done
# poll until the old nav2 processes are gone, instead of a blind 4 s
for i in $(seq 1 100); do
  pgrep -f 'nav2_(planner|controller|bt_navigator|lifecycle_manager|map_server|velocity_smoother|collision_monitor|smoother)/' >/dev/null 2>&1 || break
  sleep 0.05
done

setsid nohup /opt/ros/humble/lib/nav2_map_server/map_server \
  --ros-args --params-file "$PLAN" -r __node:=filter_mask_server \
  > /tmp/nav_mask.log 2>&1 &
setsid nohup /opt/ros/humble/lib/nav2_map_server/costmap_filter_info_server \
  --ros-args --params-file "$PLAN" > /tmp/nav_filterinfo.log 2>&1 &
# the mask + filter-info servers only need to EXIST before the rest start
for i in $(seq 1 120); do
  pgrep -f nav2_map_server/map_server >/dev/null 2>&1 && break
  sleep 0.05
done
setsid nohup /opt/ros/humble/lib/nav2_planner/planner_server \
  --ros-args --params-file "$PLAN" > /tmp/nav_planner.log 2>&1 &
# The controller no longer talks to the wheels directly: its output goes to
# the velocity smoother, which interpolates it up to 40 Hz and rate-limits the
# turn before anything reaches drive_node.
setsid nohup /opt/ros/humble/lib/nav2_controller/controller_server \
  --ros-args --params-file "$NAV" -r /cmd_vel:=/cmd_vel_nav \
  > /tmp/nav_controller.log 2>&1 &
# The smoother must publish onto /cmd_vel, which is what drive_node reads.
# This remap went missing when the collision monitor owned /cmd_vel, and the
# restore landed in the divergent ~/nav-up copy rather than this file - the
# one robot-power runs. Symptom: the controller commanded v 0.150 for 165
# cycles, /cmd_vel had 0 publishers, the rover moved 0 mm, and the only
# error was "Failed to make progress".
setsid nohup /opt/ros/humble/lib/nav2_velocity_smoother/velocity_smoother \
  --ros-args --params-file "$NAV" -r __node:=velocity_smoother -r /cmd_vel:=/cmd_vel_nav \
  > /tmp/nav_smoother.log 2>&1 &
for i in $(seq 1 120); do
  pgrep -f nav2_controller/controller_server >/dev/null 2>&1 && break
  sleep 0.05
done
setsid nohup /opt/ros/humble/lib/nav2_bt_navigator/bt_navigator \
  --ros-args --params-file "$NAV" > /tmp/nav_bt.log 2>&1 &
for i in $(seq 1 120); do
  pgrep -f nav2_bt_navigator/bt_navigator >/dev/null 2>&1 && break
  sleep 0.05
done

# COLLISION MONITOR: the last thing between a command and the motors.
# chain: controller -> /cmd_vel_nav -> velocity_smoother -> /cmd_vel_smoothed
#        -> collision_monitor -> /cmd_vel -> drive_node
#
# THE SMOOTHER'S /cmd_vel REMAP WAS REMOVED ABOVE, so the monitor owns
# /cmd_vel. That is exactly the arrangement that once took this rover out of
# service: with the monitor absent, /cmd_vel had ZERO publishers, the
# controller ran happily, drive_node waited, and the rover moved 0 mm with
# nothing in any log explaining it. So the chain is ASSERTED at the end of
# this script and a missing monitor is a loud failure.
setsid nohup /opt/ros/humble/lib/nav2_smoother/smoother_server \
  --ros-args --params-file "$NAV" > /tmp/nav_smoother.log 2>&1 &
for i in $(seq 1 60); do
  pgrep -f nav2_smoother/smoother_server >/dev/null 2>&1 && break
  sleep 0.1
done

setsid nohup /opt/ros/humble/lib/nav2_collision_monitor/collision_monitor \
  --ros-args --params-file "$CM" > /tmp/nav_collision.log 2>&1 &
for i in $(seq 1 60); do
  pgrep -f nav2_collision_monitor/collision_monitor >/dev/null 2>&1 && break
  sleep 0.1
done

setsid nohup /opt/ros/humble/lib/nav2_lifecycle_manager/lifecycle_manager --ros-args \
  -p use_sim_time:=false -p autostart:=true \
  -p node_names:="[filter_mask_server, costmap_filter_info_server, planner_server, controller_server, smoother_server, velocity_smoother, collision_monitor, bt_navigator]" \
  > /tmp/nav_lifecycle.log 2>&1 &

# WAIT FOR THE ANNOUNCEMENT, NOT 29 s. The lifecycle manager logs
# "Managed nodes are active" the instant the chain is up, so poll for it. The
# planner's heuristic precompute dominates, and it varies - a fixed sleep is
# either too short (nothing is active yet) or mostly waste.
for i in $(seq 1 1200); do
  grep -q 'Managed nodes are active' /tmp/nav_lifecycle.log 2>/dev/null && break
  grep -qiE 'Failed to bring up|failed to change state' /tmp/nav_lifecycle.log 2>/dev/null && break
  sleep 0.05
done

# count the SEVEN expected nodes exactly - a grep -c over the whole list also
# matches bt_navigator_navigate_to_pose_rclcpp_node and the costmap nodes, and
# cheerfully reported "17/7"
UP=0
for n in filter_mask_server costmap_filter_info_server planner_server \
         controller_server smoother_server velocity_smoother \
         collision_monitor bt_navigator; do
  ros2 node list 2>/dev/null | grep -qx "/$n" && UP=$((UP+1))
done
echo "  nodes up: $UP/8"

# ---- ASSERT THEY ARE *ACTIVE*, NOT MERELY RUNNING -----------------------
# Counting processes is not enough and it hid a real failure: all eight nodes
# were up, and all eight were INACTIVE. An inactive costmap publishes nothing,
# so the planner was routing against an empty map while a stacked-scan check
# saw real obstacles 109 mm from the path - and the disagreement looked like a
# planner tuning problem for several rounds. A node that has not been
# activated is not a node that works.
sleep 2
INACTIVE=""
for n in planner_server controller_server smoother_server velocity_smoother \
         collision_monitor bt_navigator; do
  st=$(ros2 lifecycle get "/$n" 2>/dev/null | head -1)
  case "$st" in
    active*) : ;;
    *) INACTIVE="$INACTIVE $n($st)" ;;
  esac
done
if [ -n "$INACTIVE" ]; then
  echo ""
  echo "  *** THESE NODES ARE NOT ACTIVE:$INACTIVE"
  echo "  The lifecycle manager did not bring them up. An inactive costmap"
  echo "  publishes nothing and an inactive planner serves nothing, so"
  echo "  anything built on this would be planning against an empty map."
  echo "  Check /tmp/nav_lifecycle.log."
  exit 1
fi
echo "  all six managed nodes report ACTIVE"

# ---- ASSERT THE COMMAND CHAIN REACHES THE MOTORS ----------------------
# A nav stack that cannot command the wheels is worse than one that failed to
# start, because everything upstream looks healthy. /cmd_vel must have exactly
# one publisher: none means the monitor is missing and nothing will move; more
# than one means two things are fighting over the wheels.
# POLL, DO NOT SAMPLE ONCE. DDS discovery is not instant and a node that is
# shutting down still shows as a publisher for a moment. Sampled once,
# immediately after bring-up, this read 2 publishers while the OLD velocity
# smoother was still exiting - a false alarm on a chain that was in fact
# correct seconds later. (The same trap, read the other way round, reported 0
# subscribers on /cmd_vel while drive_node was alive and well.)
PUBS=0
for i in $(seq 1 16); do
  PUBS=$(ros2 topic info /cmd_vel 2>/dev/null | grep -i "publisher count" | grep -oE '[0-9]+' | head -1)
  PUBS=${PUBS:-0}
  [ "$PUBS" = "1" ] && break
  sleep 0.6
done
if [ "$PUBS" = "1" ]; then
  echo "  /cmd_vel: 1 publisher (the collision monitor) - chain intact"
else
  echo ""
  echo "  *** THE COMMAND CHAIN IS BROKEN: /cmd_vel has $PUBS publishers ***"
  if [ "$PUBS" = "0" ]; then
    echo "  Nothing publishes /cmd_vel, so the rover WILL NOT MOVE however"
    echo "  healthy the planner and controller look. The collision monitor is"
    echo "  meant to own that topic - check /tmp/nav_collision.log."
  else
    echo "  $PUBS publishers are fighting over the wheels. Expect the rover to"
    echo "  act on whichever arrives last."
  fi
  echo "  NOT declaring the stack ready."
  exit 1
fi
echo "  actions:"
ros2 action list 2>/dev/null | grep -E 'navigate_to_pose|follow_path|compute_path_to_pose' | sed 's/^/    /'
for f in /tmp/nav_controller.log /tmp/nav_bt.log /tmp/nav_planner.log; do
  grep -iE "error|failed|exception" "$f" 2>/dev/null | grep -viE "inflation radius" | tail -2 | cut -c1-130 | sed "s|^|    $(basename $f): |"
done
