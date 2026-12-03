#!/bin/bash
# Re-anchor the arena frame on the rover's CURRENT physical position.
# DRIVES NOTHING. Run it with the rover standing in the start box, square.
#
# WHY THIS IS NEEDED AND WHAT IT ACTUALLY DOES
# --------------------------------------------
# In pure-odometry mode map -> odom is a static identity, so the map frame IS
# the odometry frame, and the odometry origin is wherever the rover was when
# fpms-odom-tf last started. Every arena coordinate - HOME, M2, the keepout
# mask - is measured from that origin. So "the start box" is not a place the
# rover recognises; it is DEFINED as wherever the rover was standing when the
# odometry was last zeroed.
#
# That means anything which restarts fpms-odom-tf silently re-anchors the
# arena. Applying the gyro sign fix did exactly that, with the rover ~30mm off
# and rotated, and the planner then spent its time threading gaps that were
# not where it thought they were.
#
# It also means there is NO RECOVERY FROM A WRONG START. Nothing downstream
# can detect it: a misplaced origin looks completely healthy on every gauge.
#
# ORDER MATTERS
#   fpms-stm32-bridge  first - it is what zeroes the board's own odometry
#   fpms-odom-tf       second - it re-integrates from the board and republishes
#                      odom -> base_footprint from zero
#   nav2               last - its costmaps and TF buffer hold the OLD frame,
#                      and a costmap anchored to a frame that just moved is
#                      full of obstacles that are not there
#
# NB: fpms-rover-agent is NOT touched. It owns the LiDAR serial port and feeds
# fpms-lidar-ros over MQTT; stopping it kills /scan_lidar outright.
set -e
cd /home/ubuntu/fpms_brain
export ROS_DOMAIN_ID=20
export FASTRTPS_DEFAULT_PROFILES_FILE=/etc/fpms/fastdds_udp_only.xml

echo "== zeroing the board odometry =="
sudo systemctl restart fpms-stm32-bridge
sleep 6

echo "== zeroing ROS odometry and re-publishing odom -> base_footprint =="
sudo systemctl restart fpms-odom-tf
sleep 10

echo "== restarting nav2 so its costmaps are not anchored to the old frame =="
./bringup.sh nav2-restart >/dev/null 2>&1 || true
sleep 40

# NAV2 SOMETIMES COMES UP INACTIVE. Restarting the whole stack at once spikes
# the Pi, and twice on 2026-08-26 the lifecycle manager gave up with "Failed to
# change state for node: controller_server ... async_send_request failed" - a
# startup race, not a real fault. Every node then sat in `inactive [2]`, the
# action servers existed but rejected every goal, and the mission failed with
# an unhelpful "plan REJECTED".
#
# Asking the lifecycle manager to STARTUP (command 0) is idempotent: if the
# nodes are already active it is a no-op, and if they are not it brings them
# up. Cheaper than diagnosing the race twice.
echo "== nav2 lifecycle: check first, nudge only if it needs it =="
# Do NOT call ManageLifecycleNodes unconditionally. It was added because the
# stack twice came up running-but-inactive, and it does fix that - but issuing
# STARTUP while the lifecycle manager's own autostart is still in flight WEDGES
# it: planner_server and controller_server stuck in `unconfigured [1]` through
# three attempts, and one call knocked bt_navigator back out of active. A clean
# restart with no manual call came up fully active in 55s. So look first.
source /opt/ros/humble/setup.bash
sleep 20
STATE=$(timeout 15 ros2 lifecycle get /planner_server 2>/dev/null | head -1)
echo "  planner_server: ${STATE:-no answer}"
case "$STATE" in
  *active*) echo "  nav2 came up on its own - not touching it" ;;
  *)        echo "  nav2 is not active; asking the lifecycle manager to start"
            timeout 90 ros2 service call \
              /lifecycle_manager_navigation/manage_nodes \
              nav2_msgs/srv/ManageLifecycleNodes "{command: 0}" 2>&1 | tail -1
            sleep 8
            timeout 15 ros2 lifecycle get /planner_server 2>/dev/null | head -1
            ;;
esac

echo "== checking =="
source /opt/ros/humble/setup.bash
timeout 20 python3 - <<'PY'
import math, time, rclpy, tf2_ros
from rclpy.node import Node
rclpy.init()
n = Node("fpms_reanchor_check")
buf = tf2_ros.Buffer(); tf2_ros.TransformListener(buf, n)
t0 = time.time(); tr = None
while time.time() - t0 < 12:
    try:
        tr = buf.lookup_transform("map", "base_footprint", rclpy.time.Time())
        break
    except Exception:
        rclpy.spin_once(n, timeout_sec=0.05)
if tr is None:
    print("  FAIL: map -> base_footprint never arrived")
else:
    x = tr.transform.translation.x * 1000.0
    y = tr.transform.translation.y * 1000.0
    q = tr.transform.rotation
    yaw = math.degrees(math.atan2(2*(q.w*q.z + q.x*q.y),
                                  1 - 2*(q.y*q.y + q.z*q.z)))
    off = math.hypot(x, y)
    print("  map -> base_footprint: %.1fmm, %.2f deg from the origin"
          % (off, yaw))
    if off < 25.0 and abs(yaw) < 3.0:
        print("  ANCHOR OK - the rover's current position is now arena "
              "HOME (842.5, 157.5) facing +Y")
    else:
        print("  ANCHOR SUSPECT - odometry did not come up at zero. Do NOT "
              "run the mission; investigate first.")
n.destroy_node(); rclpy.shutdown()
PY
echo
echo "Now:  python3 route_mission.py --plan     (checks the route, moves nothing)"
