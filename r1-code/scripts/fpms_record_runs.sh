#!/bin/bash
# FPMS Rover 1: record the raw sensors + commands continuously (2026-11-21, fused driving core step 1), 5-minute
# files in ~/bags/live, files older than 2 days pruned. ~1 MB/min. Every run can be replayed offline.
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=21 FASTRTPS_DEFAULT_PROFILES_FILE=/etc/fpms/fastdds-udp-only.xml
mkdir -p ~/bags/live
find ~/bags/live -maxdepth 1 -mindepth 1 -mtime +2 -exec rm -rf {} + 2>/dev/null
exec ros2 bag record -o ~/bags/live/rec-$(date +%Y%m%d-%H%M%S) --max-bag-duration 300 \
  /imu/data_raw /odom /rover/encoders /scan_fixed /camera/preview/stats /cmd_vel \
  /fpms/arena_pose /fpms/arena_pose_math /fpms/pose_math/status /fpms/pose_r1/status /fpms/pose/reset /fpms/motor_pwm /fpms/spin
