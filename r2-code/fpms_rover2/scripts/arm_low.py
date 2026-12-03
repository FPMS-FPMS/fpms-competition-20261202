#!/usr/bin/env python3
"""Put the refill tube (servo S4) at its LOWEST setting (0). Operator 2026-11-11: "every boot, ... put tube at
lowest setting". Run at boot by fpms-arm-low.service and by the pre-flight. Waits up to 90 s for the motor bridge
to subscribe to /servo_s4, sends 0 a few times (the board cannot confirm a servo), exits 0 on success."""
import sys, time
import rclpy
from std_msgs.msg import Int32
LOWEST = 0
rclpy.init(); n = rclpy.create_node("fpms_arm_low")
pub = n.create_publisher(Int32, "/servo_s4", 10)
t0 = time.time()
while pub.get_subscription_count() == 0 and time.time() - t0 < 90:
    rclpy.spin_once(n, timeout_sec=0.5)
if pub.get_subscription_count() == 0:
    print("arm_low: the motor bridge never subscribed to /servo_s4 - tube NOT moved"); sys.exit(1)
for _ in range(4):
    pub.publish(Int32(data=LOWEST)); rclpy.spin_once(n, timeout_sec=0.3)
print("arm_low: tube (S4) -> %d, its lowest, after %.0f s" % (LOWEST, time.time() - t0))
n.destroy_node(); rclpy.shutdown()
