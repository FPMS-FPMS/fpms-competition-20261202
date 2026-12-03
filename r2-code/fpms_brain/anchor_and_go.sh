#!/bin/bash
# Anchor the rover, then bring the stack up ready to run M2. DRIVES NOTHING.
#
# Run this with the rover PHYSICALLY IN THE START BOX. That is the whole point:
# build_room_map.py writes a map centred on wherever the rover is standing, and
# every arena coordinate in m2_mission is measured from that origin. Build the
# map somewhere else and the arena silently moves with it - which is exactly
# how a run ends up "lost" while every number on the dashboard looks healthy.
#
# It replaces the old anchoring story ("restart fpms-brain while the rover is
# in the box, and hope slam_toolbox anchors there"). slam_toolbox only folds a
# scan into its map once the rover has TRAVELLED, so standing in the box it
# held 32 occupied cells - 0.02 m2 of structure. There was nothing to
# scan-match against for the first part of every run, leaving the pose on dead
# reckoning, on a rover whose odometry has had theta frozen through 139 degrees
# of turning. A pre-built room map gives AMCL 390 cells of real structure to
# correct against from the first instant.
#
# NB: LF line endings ONLY.
# MODE: slam (default) or amcl.
#
# slam is the default because the room map AMCL needs is NOT good enough yet.
# Measured 2026-08-25: scoring the live scan against it gave a 5.2% match, with
# every neighbouring pose scoring 1-8% - i.e. no peak at all, pure noise. A
# localised robot scores 60-90%. The cause is that build_room_map.py marks only
# beam ENDPOINTS, so the map is ~386 isolated dots one per beam rather than
# continuous walls; from any pose other than the one it was built at, the beams
# land between the dots and match nothing. Fixing that needs either a proper
# mapping DRIVE or surface reconstruction between endpoints. Until then AMCL
# has nothing real to correct against and slam_toolbox, which at least stays
# self-consistent, is the better of the two.
MODE="${1:-odom}"
set -e
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=20
export FASTRTPS_DEFAULT_PROFILES_FILE=/etc/fpms/fastdds_udp_only.xml
B=/home/ubuntu/fpms_brain

echo "=============================================================="
echo " FPMS anchor + bringup.  Nothing here moves the rover."
echo " The rover must be IN THE START BOX before you run this."
echo "=============================================================="
echo

echo "1/4  stopping the stack, then ZEROING ODOM"
sudo systemctl stop fpms-brain 2>/dev/null || true
sleep 2
"$B/bringup.sh" down >/dev/null 2>&1 || true
sleep 3

# ZEROING ODOM IS THE ANCHOR. This is the step whose absence made every
# previous "put it in the box and restart" unreliable.
#
# slam_toolbox anchors its map at the ODOM ORIGIN, not at the rover. So map ->
# base_footprint starts equal to whatever odom currently reads, and the arena
# frame lands wherever odom had drifted to - NOT at the start box. Measured
# 2026-08-25: with odom 636mm out, the pre-flight reported a rover physically
# sitting in the start box at arena (1129, -341), outside the arena entirely.
#
# /fpms/reset_pose only sets the BOARD's internal coordinate; it does not touch
# the ROS odometry. Restarting the stm32 bridge restarts its integration from
# zero, which does. The bridge boots DISARMED, so this cannot move anything.
echo "     restarting the stm32 bridge (boots DISARMED) to zero the odometry"
sudo systemctl restart fpms-stm32-bridge
sleep 12
sudo systemctl restart fpms-odom-tf
sleep 8
python3 - <<'ODOMCHK'
import math, time, rclpy
from nav_msgs.msg import Odometry
rclpy.init(); n = rclpy.create_node('odomchk'); got = []
n.create_subscription(Odometry, '/odom_raw',
                      lambda m: got.append((m.pose.pose.position.x,
                                            m.pose.pose.position.y)), 10)
t0 = time.time()
while not got and time.time() - t0 < 15:
    rclpy.spin_once(n, timeout_sec=0.3)
if not got:
    print('     odom NOT PUBLISHING - the anchor cannot be trusted')
    raise SystemExit(1)
d = math.hypot(*got[-1]) * 1000.0
print('     odom now %.1fmm from origin' % d)
if d > 20.0:
    print('     ODOM DID NOT ZERO. The arena frame would land %.0fmm off.' % d)
    raise SystemExit(1)
ODOMCHK
if [ $? -ne 0 ]; then
  echo
  echo "ODOM DID NOT ZERO - refusing to anchor on it. Anchoring on a non-zero"
  echo "odom is exactly how a run ends up lost while every number looks fine."
  exit 1
fi

if [ "$MODE" = "amcl" ]; then
  echo "2/4  building the room map from where the rover is standing"
  echo "     (it refuses if the rover is moving - a smeared map is worse than"
  echo "      none, and it would bake the smear into every later fix)"
  if ! python3 "$B/build_room_map.py"; then
    echo
    echo "MAP BUILD FAILED - see above. Not bringing the stack up on a bad map."
    exit 1
  fi
  echo
  echo "3/4  bringing up map_server + AMCL + keepout + Nav2"
  "$B/bringup.sh" up-amcl
elif [ "$MODE" = "slam" ]; then
  echo "2/4  (slam mode - slam_toolbox scan-matches map->odom)"
  echo
  echo "3/4  bringing up slam_toolbox + keepout + Nav2"
  "$B/bringup.sh" up
else
  echo "2/4  (odom mode - map pinned to odom, nothing corrects the pose)"
  echo "      The arena has nothing to scan-match against, so a matcher"
  echo "      invents error: the operator measured 800mm on a run the stack"
  echo "      reported as arriving 39mm from M2."
  echo
  echo "3/4  bringing up map->odom identity + keepout + Nav2"
  "$B/bringup.sh" up-odom
fi
echo "     settling..."
sleep 40
"$B/bringup.sh" status

echo
echo "4/4  pre-flight (reads sensors, drives nothing)"
python3 "$B/m2_mission.py" || true

echo
echo "=============================================================="
echo " If the pre-flight says READY and the AREA IS CLEAR, drive it:"
echo
echo "     python3 $B/m2_mission.py --run"
echo
echo " Watch it on the arena view:  http://<pi>:8095/arena"
echo "=============================================================="
