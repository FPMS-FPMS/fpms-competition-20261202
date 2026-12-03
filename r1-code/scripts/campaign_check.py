#!/usr/bin/env python3
"""Campaign pre-step check (2026-11-05 audit): pose, battery, and whether the motor-board feedback is LIVE (distinct
gyro values - at 17:35 it read exactly 0.0 and the rover spun). Prints one JSON line. Never moves anything."""
import json, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String, Float32
from sensor_msgs.msg import Imu
rclpy.init()
n = Node("campaign_check")
st, v, g = [], [], []
n.create_subscription(String, "/fpms/pose_r1/status", lambda m: st.append(json.loads(m.data)), 10)
n.create_subscription(Float32, "/voltage", lambda m: v.append(m.data), 10)
n.create_subscription(Imu, "/imu/data_raw", lambda m: g.append(round(m.angular_velocity.z, 4)), qos_profile_sensor_data)
t = time.time()
while (not st or not v or len(g) < 25) and time.time() - t < 8:
    rclpy.spin_once(n, timeout_sec=0.1)
b = st[-1] if st else {}
print(json.dumps({"x": b.get("x_mm"), "y": b.get("y_mm"), "h": b.get("h_deg"), "score": b.get("score"),
                  "home": b.get("from_home_mm"), "v": v[-1] if v else None, "gyro_msgs": len(g), "gyro_distinct": len(set(g))}))
