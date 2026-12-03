#!/bin/bash
# Fresh SLAM map anchored where the rover is NOW.
#
# Being carried produces no odometry, and slam_toolbox only adds pose-graph
# nodes on odometry travel - so after a lift it keeps reporting the OLD pose
# while the scan is clearly new. Everything transformed through that pose lands
# in the wrong place. A fresh map is the fix and it moves nothing.
#
# scan_fixer is started by the systemd service now, so only slam_toolbox is
# restarted here. Killing by binary path: the `ros2 run` wrapper orphans the
# real node.
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=21

for p in $(pgrep -f 'slam_toolbox/async_slam_toolbox_node'); do kill -9 "$p" 2>/dev/null; done
# poll until the old slam is actually gone, instead of sleeping 4 s blind
for i in $(seq 1 60); do
  pgrep -f 'slam_toolbox/async_slam_toolbox_node' >/dev/null 2>&1 || break
  sleep 0.05
done
echo "  survivors: $(pgrep -cf 'slam_toolbox/async_slam_toolbox_node' || echo 0)"
echo "  scan_fixer running: $(pgrep -cf scan_fixer)"

echo "  FPMS NO-SLAM: slam_toolbox is NOT started (the static map->odom HOME frame owns the arena pose). This script now only kills any stray slam."
exit 0

setsid nohup /opt/ros/humble/lib/slam_toolbox/async_slam_toolbox_node \
  --ros-args --params-file /tmp/slam.yaml -r __node:=slam_toolbox \
  > /tmp/slam.log 2>&1 &
# WAIT FOR READINESS, NOT A FIXED 17 s. This was `ping -c 18`, a blind sleep,
# and it is where home-reset spent most of its 20 seconds. slam is ready when it
# publishes map->odom; poll for that and continue the instant it appears, with a
# 25 s ceiling so a genuine failure still gives up rather than hanging.
# WAIT FOR map->odom, polled at 20 Hz in one python process. The previous
# version shelled out to `ros2 run tf2_ros tf2_echo` once per attempt, and each
# of those costs about a second of node startup whatever the answer is - so a
# 2 s readiness looked like 13 s of re-anchor.
python3 - <<'PYWAIT'
import time
import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
rclpy.init()
n = Node('slam_wait')
buf = Buffer(); TransformListener(buf, n)
t0 = time.time()
ok = False
while time.time() - t0 < 20.0:
    rclpy.spin_once(n, timeout_sec=0.05)
    try:
        buf.lookup_transform('map', 'odom', rclpy.time.Time())
        ok = True
        break
    except Exception:
        pass
print('  slam ready after %.1f s' % (time.time() - t0) if ok
      else '  slam NOT ready after 20 s')
PYWAIT
echo "  slam nodes: $(pgrep -cf 'slam_toolbox/async_slam_toolbox_node')"
echo "  rejections: $(grep -c 'range readings, expected' /tmp/slam.log 2>/dev/null || echo 0)"
