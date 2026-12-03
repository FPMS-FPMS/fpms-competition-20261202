#!/bin/bash
# RESET POSE: declare that the rover is standing at its HOME, and re-anchor the
# arena frame on that. Everything downstream is tied to this anchor - the
# keepout mask, every planned goal, and the pose the dashboard draws.
#
# This does NOT just zero the odometry. The arena pose comes from slam_toolbox
# through the arena transform, so zeroing odometry would move nothing. What has
# to change is the arena->map transform itself.
#
# ONE ROS PROCESS, 14 s -> ~4 s. It used to be five: `ros2 service call
# /reset_odom`, wait_settled.py, make_keepout.py, `ros2 service call load_map`
# and keepout_status.py. Four of those paid ~1.5 s of DDS discovery each to do
# a few milliseconds of work, and wait_settled spent 4 s proving a stationary
# rover was stationary. make_keepout already had a node with a TF listener, so
# it now does the odometry reset, the settle wait and the mask reload itself.
# keepout_status.py uses no rclpy at all, so it stays as it is.
#
# Order matters and is not negotiable: the odometry reset MOVES the map pose,
# so it has to happen before the pose this frame is anchored on is read.
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=21

OUT=$(python3 ~/make_keepout.py --no-carry --reset-odom --settle --load-map 2>&1)
if ! echo "$OUT" | grep -q "wrote"; then
  python3 -c "import json;print(json.dumps({'ok':False,'why':'re-anchor failed: '+'''$(echo "$OUT" | tail -1 | tr -d "'")'''}))"
  exit 0
fi
# The mask is regenerated but the live planner still holds the old one. That is
# worse than slow, so fall back to the full restart rather than carry on.
if echo "$OUT" | grep -q "LOAD_MAP_FAILED"; then
  echo "  load_map did not take - restarting Nav2 instead" >&2
  bash ~/ros2_ws/src/fpms_rover1/scripts/nav_up.sh >/dev/null 2>&1
fi
python3 ~/keepout_status.py
