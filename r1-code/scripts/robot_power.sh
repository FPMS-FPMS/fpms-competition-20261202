#!/bin/bash
# ROBOT ON / OFF for the dashboard button.
#
# ON  brings up everything needed to drive: the ROS service (sensors, odom,
#     scan_fixer, rosbridge), the scan_odom bridge that gives the heading
#     hold its input, drive_node, and the Nav2 stack.
# OFF stops the motors FIRST, then the movers, then the stack. Order matters:
#     killing a controller before zeroing the wheels leaves them turning.
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=21
PKG=~/ros2_ws/src/fpms_rover1
case "${1:-status}" in
  on)
    systemctl is-active --quiet fpms-ros-rover1 || sudo systemctl start fpms-ros-rover1
    # WAIT FOR THE SENSORS, NOT THE CLOCK. This was `ping -c 8`, a blind 7 s.
    # What the next steps actually need is the laser publishing, so poll for the
    # driver and the resampler and carry on the moment both are up.
    for i in $(seq 1 200); do
      pgrep -f ldlidar_ros2_node >/dev/null 2>&1 && pgrep -f scan_fixer >/dev/null 2>&1 && break
      sleep 0.05
    done
    pgrep -f scan_odom_bridge >/dev/null || \
      true  # FPMS no-slam: scan_odom_bridge off (needs slam)
    pgrep -f "lib/fpms_rover1/drive_node" >/dev/null || true  # FPMS: the genuine X1 driver owns the serial (no drive_node)
    # ALWAYS copy, never "only if missing". This one runs at BOOT, so the
    # stale copy it left behind was what every later run inherited, and it
    # made every edit to config/slam.yaml a silent no-op. Same fix as
    # home_reset.sh.
    cp -f "$PKG/config/slam.yaml" /tmp/slam.yaml
    pgrep -f async_slam_toolbox_node >/dev/null || \
      true  # FPMS no-slam: slam zeroes map->odom; the static HOME frame owns it
    pgrep -f nav2_bt_navigator >/dev/null || bash "$PKG/scripts/nav_up.sh" >/dev/null 2>&1
    ;;
  off)
    # THE DRIVE ITSELF FIRST (2026-10-25 code review). Every FULL mission and chain
    # runs as `python3 ~/m3-pursuit ...` and it was in NO kill list: STOP zeroed the
    # wheels for 0.8 s and its next control cycle drove on. SIGINT, so its finally
    # zeroes /cmd_vel at once; whatever is still alive after 1 s gets -9.
    # comm == python3: the pattern is in this shell's own command line too.
    pp=""; for p in $(pgrep -f "m3[-_]pursuit"); do [ "$(cat /proc/$p/comm 2>/dev/null)" = python3 ] && pp="$pp $p"; done
    if [ -n "$pp" ]; then
      kill -INT $pp 2>/dev/null
      for i in 1 2 3 4 5; do
        sleep 0.2; alive=""
        for p in $pp; do [ -d /proc/$p ] && alive="$alive $p"; done
        [ -z "$alive" ] && break
      done
      [ -n "$alive" ] && kill -9 $alive 2>/dev/null
      echo "stopped the running drive (m3-pursuit$pp)" >&2
    fi
    python3 - <<"PY" 2>/dev/null
import rclpy, time
from rclpy.node import Node
from geometry_msgs.msg import Twist
rclpy.init(); n = Node("poweroff_stop"); p = n.create_publisher(Twist, "/cmd_vel", 10)
for _ in range(20):
    p.publish(Twist()); rclpy.spin_once(n, timeout_sec=0.02); time.sleep(0.04)
PY
    for pat in "lib/fpms_rover1/drive_node" "goto.py" "full_mission.py" "mission.py"; do
      for p in $(pgrep -f "$pat"); do kill -9 "$p" 2>/dev/null; done
    done
    # velocity_smoother PUBLISHES /cmd_vel, so it belongs in this list.
    # It was added to nav_up.sh and missed here, and "off" then reported
    # success with a node that can move the wheels still running.
    for pat in nav2_bt_navigator nav2_controller nav2_planner nav2_lifecycle_manager nav2_map_server nav2_velocity_smoother; do
      for p in $(pgrep -f "$pat"); do kill -9 "$p" 2>/dev/null; done
    done
    ;;
esac
python3 ~/ros2_ws/src/fpms_rover1/scripts/robot_status.py
