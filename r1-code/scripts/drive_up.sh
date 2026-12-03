#!/bin/bash
# RETIRED 2026-10-18. drive_node is gone: actuation is the genuine Yahboom
# Mcnamu_driver_x1 (Rosmaster_Lib), which OWNS /dev/ttyUSB0. Starting
# drive_node here would fight the driver for that serial port and kill the
# operator's live telemetry stream. robot_power.sh already had its drive_node
# launch replaced with `true`; this script was the remaining way in.
echo "drive_up.sh is RETIRED - actuation is Mcnamu_driver_x1 (owns ttyUSB0)." >&2
echo "Starting drive_node would fight it for the serial port. Refusing." >&2
exit 1
# Start ONE drive_node with every calibrated value, explicitly.
#   side_trim      0.9617 forward feed-forward, MEASURED 2026-10-14 by driving
#                  straight and reading the yaw: 0.990 gave +8.9 deg per 410 mm
#                  and 0.9449 gave -5.3 per 400, so the sensitivity is about
#                  315 deg per unit and zero sits at 0.9617. WAS 0.990 - the pre-reseat
#                  value - which drive_node itself documents as leaving the
#                  rover yawing badly. Passing it here overrode the corrected
#                  default on every boot. Measured 2026-10-14 at 0.990:
#                  +8.9 deg of yaw over 410 mm of straight driving.
#   side_trim_rev  1.000  reverse needs none once the hold is correctly signed
#   gicp_kp / gicp_max_boost  passed in, so saturation can be tested
#   lidar_hold off: its 1-DOF signal reads displacement as rotation
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=21
KP="${1:-1.5}"; BOOST="${2:-6.0}"
for p in $(pgrep -f "fpms_rover1/lib/fpms_rover1/drive_node"); do kill -9 "$p" 2>/dev/null; done
# poll until the old drive_node is gone, instead of a blind 5 s
for i in $(seq 1 100); do
  pgrep -f "fpms_rover1/lib/fpms_rover1/drive_node" >/dev/null 2>&1 || break
  sleep 0.05
done
setsid nohup /home/ubuntu/ros2_ws/install/fpms_rover1/lib/fpms_rover1/drive_node \
  --ros-args -p yaw_hold:=false -p lidar_hold:=false \
  -p side_trim:=0.9795 -p side_trim_rev:=1.0 \
  -p gicp_kp:="$KP" -p gicp_max_boost:="$BOOST" \
  > /tmp/drive_node.log 2>&1 &
# WAIT FOR THE NODE TO SAY IT IS READY, not a blind 13 s. drive_node logs
# "CAN MOVE THE ROBOT" as soon as it has the board open, which takes about a
# second - this wait was the single largest cost in bringing the robot up.
for i in $(seq 1 400); do
  grep -q 'CAN MOVE THE ROBOT' /tmp/drive_node.log 2>/dev/null && break
  grep -qi 'cannot open board' /tmp/drive_node.log 2>/dev/null && break
  sleep 0.05
done
echo "  drive_node=$(ps -eo args | grep 'lib/fpms_rover1/drive_node' | grep -vc grep) kp=$KP boost=$BOOST"
# ONE process for every parameter. Each `ros2 param get` pays about a second
# of DDS discovery and node startup, so a loop of them cost more than the node
# took to start.
python3 - <<'PYP' 2>/dev/null
import threading, time
import rclpy
from rclpy.node import Node
from rcl_interfaces.srv import GetParameters
NAMES = ['side_trim', 'side_trim_rev', 'gicp_kp', 'gicp_max_boost']
rclpy.init(); n = Node('param_dump')
cli = n.create_client(GetParameters, '/drive_node/get_parameters')
ev = threading.Event()
threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=0.05)
                                 for _ in iter(lambda: not ev.is_set(), False)],
                 daemon=True).start()
if cli.wait_for_service(timeout_sec=6.0):
    req = GetParameters.Request(); req.names = NAMES
    fut = cli.call_async(req)
    t0 = time.time()
    while not fut.done() and time.time()-t0 < 6.0:
        time.sleep(0.02)
    if fut.done() and fut.result():
        for nm, v in zip(NAMES, fut.result().values):
            val = (v.double_value if v.type == 3 else
                   v.integer_value if v.type == 2 else
                   v.bool_value if v.type == 1 else
                   v.string_value if v.type == 4 else '?')
            print('    %-16s %s' % (nm, val))
ev.set()
PYP
