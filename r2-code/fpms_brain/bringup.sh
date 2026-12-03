#!/bin/bash
# Bring up the FPMS ROS brain. Nothing here can move the rover on its own:
# the stm32 bridge boots DISARMED and ignores /cmd_duty until armed.
#
# TWO MODES, and they differ ONLY in what owns map->odom:
#
#   up        slam_toolbox mapping (the default, and what has been run so far)
#   up-amcl   AMCL against a PRE-BUILT room map from build_room_map.py
#
# Never both. One publisher per TF edge - running two put /tf at 39.8Hz once
# and the pose fought itself.
#
# Why up-amcl exists: slam_toolbox only folds a scan into its map after the
# rover has TRAVELLED, so standing in the start box it holds ~32 occupied cells
# - 0.02 m2 of structure. For the first part of every run there is nothing to
# scan-match against and the pose is pure dead reckoning, on a rover whose
# odometry has had theta frozen through 139 degrees of turning. Building the
# room map first (390 cells, 0.24 m2, standing still) gives AMCL something real
# to correct against from the first instant.
#
# NB: no 'set -u' - ROS setup.bash references unbound vars and dies under it.
# NB: LF line endings ONLY. Edited on Windows once and systemd reported
#     '/bin/bash^M: bad interpreter', which took the whole stack down.
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=20
export FASTRTPS_DEFAULT_PROFILES_FILE=/etc/fpms/fastdds_udp_only.xml
B=/home/ubuntu/fpms_brain
L=$B/logs
mkdir -p "$L"

pat_for() {
  case "$1" in
    slam)       echo 'async_slam_toolbox_node' ;;
    mapserver)  echo '__node:=map_server' ;;
    maptoodom)  echo 'fpms_brain/fpms_anchor.py' ;;
    amcl)       echo 'nav2_amcl/amcl' ;;
    amcllife)   echo '__node:=lifecycle_manager_localization' ;;
    shim)       echo 'fpms_brain/cmd_vel_to_duty.py' ;;
    water)      echo 'fpms_brain/water_service.py' ;;
    arena)      echo 'fpms_brain/fpms_arena_state.py' ;;
    camera)     echo 'fpms_brain/fpms_camera_awareness.py' ;;
    perception) echo 'fpms_brain/object_perception.py' ;;
    maskserver) echo '__node:=filter_mask_server' ;;
    filterinfo) echo 'costmap_filter_info_server' ;;
    filterlife) echo '__node:=lifecycle_manager_filters' ;;
    nav2)       echo 'navigation_launch.py' ;;
    *)          echo '' ;;
  esac
}

ALL="nav2 perception camera arena water shim filterlife filterinfo maskserver amcllife amcl mapserver maptoodom slam"

start() {
  local n="$1"; shift
  local pat; pat="$(pat_for "$n")"
  if [ -z "$pat" ]; then echo "  $n: no pattern, refusing to start blind"; return 1; fi
  if pgrep -f "$pat" >/dev/null 2>&1; then echo "  $n already running"; return 0; fi
  nohup "$@" >"$L/$n.log" 2>&1 &
  echo "  $n started (pid $!)"
}

# The arena boundary, then the drive chain. Shared by both modes.
common_up() {
  # THE ARENA BOUNDARY. It is floor tape, so it exists in no sensor layer -
  # without this Nav2 does not know the arena exists and will route outside it
  # to get round an obstacle, which is what clipped the obstacle. These must be
  # ACTIVE before the costmaps configure.
  echo '== keepout filter servers (arena boundary) =='
  start maskserver ros2 run nav2_map_server map_server --ros-args \
      -r __node:=filter_mask_server --params-file "$B/nav2_params.yaml"
  start filterinfo ros2 run nav2_map_server costmap_filter_info_server \
      --ros-args --params-file "$B/nav2_params.yaml"
  sleep 3
  start filterlife ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args \
      -r __node:=lifecycle_manager_filters \
      -p use_sim_time:=false -p autostart:=true \
      -p 'node_names:=[filter_mask_server, costmap_filter_info_server]'
  sleep 6
  echo '== cmd_vel -> cmd_duty shim =='
  start shim python3 "$B/cmd_vel_to_duty.py"
  sleep 2
  echo '== water services =='
  # Opens /fpms/water/{refill,spray,stop} and publishes the level. Starting it
  # commands no pumps; one moves when a service is called and not before.
  start water python3 "$B/water_service.py"
  # Arena-frame state for the birdeye dashboard: pose, scan, the lake marker
  # and the obstacle, all converted once in Python against route_mission own
  # constants so the view cannot disagree with the mission. JSON on :8096,
  # which the dashboard proxies. Commands nothing.
  start arena python3 "$B/fpms_arena_state.py"
  sleep 2
  echo '== camera awareness (YOLO detections -> ROS, with bearings) =='
  # The NPU has been running YOLOv8 all along and nothing subscribed to it.
  # Advisory: it reports, it does not stop the rover unless asked to.
  start camera python3 "$B/fpms_camera_awareness.py"
  sleep 2
  echo '== object perception =='
  start perception python3 "$B/object_perception.py"
  sleep 2
  echo '== nav2 =='
  start nav2 ros2 launch nav2_bringup navigation_launch.py \
      use_sim_time:=false params_file:="$B/nav2_params.yaml"
  echo "all started; logs in $L"
}

case "${1:-up}" in
  up)
    # TF is owned by fpms-odom-tf and fpms-tf for odom->base_footprint.
    echo '== slam_toolbox (owns map->odom) =='
    start slam ros2 run slam_toolbox async_slam_toolbox_node \
        --ros-args --params-file "$B/nav2_params.yaml" -r __node:=slam_toolbox
    sleep 8
    common_up
    ;;
  up-amcl)
    if [ ! -f "$B/room_map.yaml" ]; then
      echo "NO ROOM MAP at $B/room_map.yaml"
      echo "Put the rover in the START BOX and run:"
      echo "    python3 $B/build_room_map.py"
      echo "The map origin becomes the rover's pose, which is what ties the"
      echo "map frame to the arena frame. Building it anywhere else silently"
      echo "offsets every arena coordinate."
      exit 1
    fi
    if pgrep -f "$(pat_for slam)" >/dev/null 2>&1; then
      echo "slam_toolbox is running and also publishes map->odom. Stopping it."
      pkill -f "$(pat_for slam)"; sleep 3
    fi
    echo '== map_server + AMCL (owns map->odom) =='
    start mapserver ros2 run nav2_map_server map_server --ros-args \
        -r __node:=map_server --params-file "$B/nav2_params.yaml"
    start amcl ros2 run nav2_amcl amcl --ros-args \
        --params-file "$B/nav2_params.yaml"
    sleep 3
    start amcllife ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args \
        -r __node:=lifecycle_manager_localization \
        -p use_sim_time:=false -p autostart:=true \
        -p 'node_names:=[map_server, amcl]'
    sleep 8
    common_up
    ;;
  nav2-restart)
    # Reload Nav2 parameters without touching slam_toolbox, so the arena
    # anchor - which costs a trip to the start box to rebuild - survives.
    echo '== restarting nav2 only (slam and the anchor stay up) =='
    pkill -f "$(pat_for nav2)" 2>/dev/null && echo '  nav2 stopped'
    sleep 6
    start nav2 ros2 launch nav2_bringup navigation_launch.py \
        use_sim_time:=false params_file:="$B/nav2_params.yaml"
    echo '  waiting for nav2 to come up...'
    sleep 35
    "$0" status
    ;;
  up-odom)
    # POSE = PURE ODOMETRY. map is pinned to odom by a static identity, so
    # nothing corrects the pose and nothing can teleport it either.
    #
    # This is the mode to use. slam_toolbox scan-matches to correct map->odom,
    # but there is nothing in this arena to match against: the boundary is
    # floor tape the scanner looks over, and the room beyond is metres away and
    # changes appearance completely as the rover crosses 1.2m. Under those
    # conditions matching INVENTS error - the operator measured the rover
    # 800mm from where the stack believed it was, on a run the stack reported
    # as "arrived 39mm from M2". Wheel odometry over a 918mm leg is far better
    # than that, and the build that actually completed M2 on this rover used
    # odometry plus a LiDAR dock with no scan-matched localiser at all.
    #
    # The LiDAR still does the job it is good at here: seeing obstacles for the
    # costmap. It just no longer gets a vote on where the rover is.
    #
    # Requires odom to be ZERO at the start box - anchor_and_go.sh does that.
    for n in slam amcl mapserver amcllife; do
      if pgrep -f "$(pat_for "$n")" >/dev/null 2>&1; then
        echo "  stopping $n (it would also publish map->odom)"
        pkill -f "$(pat_for "$n")"; sleep 2
      fi
    done
    echo '== map -> odom owned by fpms_anchor (identity until a fix) =='
    # Was a static_transform_publisher pinned to zero. That was right to
    # refuse scan-matching here, but it also discarded the one correction this
    # arena supports: the mission measures its position against the obstacle,
    # and that measurement now reaches map->odom instead of a local variable.
    # Identity until a fix arrives, so the frame is unchanged until something
    # real is measured. Heading is never corrected - a single landmark cannot
    # observe rotation, and the fused yaw is already good to ~1.5 degrees.
    start maptoodom python3 "$B/fpms_anchor.py"
    sleep 4
    common_up
    ;;
  down)
    for n in $ALL; do
      pkill -f "$(pat_for "$n")" 2>/dev/null && echo "  $n stopped"
    done
    true
    ;;
  status)
    for n in slam mapserver amcl amcllife maptoodom maskserver filterinfo filterlife shim water camera perception nav2; do
      if pgrep -f "$(pat_for "$n")" >/dev/null 2>&1; then
        echo "  $n: running"
      else
        echo "  $n: -"
      fi
    done
    ;;
  *)
    echo "usage: $0 {up|up-amcl|down|status}"
    exit 1
    ;;
esac
