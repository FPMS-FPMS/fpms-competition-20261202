#!/usr/bin/env python3
"""2026-12-03 Wi-Fi cut test recorder (Rover 2, runs ON the rover): per-second message counts of the topics a mission
lives on + whether wlan0 holds its address. usage: wifi_rec.py SECONDS OUT.csv"""
import subprocess, sys, time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message
TOPICS = ["/scan_lidar", "/odom", "/imu", "/fpms/pose/status", "/fpms/camera/detections"]
DUR, OUT = float(sys.argv[1]), sys.argv[2]
rclpy.init(); node = rclpy.create_node("fpms_wifi_cut_rec")
t_end = time.time() + 8
while time.time() < t_end:
    rclpy.spin_once(node, timeout_sec=0.2)
types = dict(node.get_topic_names_and_types())
cnt = {t: 0 for t in TOPICS}
for t in TOPICS:
    if t in types:
        node.create_subscription(get_message(types[t][0]), t, lambda m, t=t: cnt.__setitem__(t, cnt[t] + 1),
                                 qos_profile_sensor_data)
def has_ip():
    return "192.168.50." in subprocess.run(["ip", "-4", "-o", "addr", "show", "wlan0"], capture_output=True, text=True).stdout
f = open(OUT, "w"); f.write("time,wlan0_ip," + ",".join(TOPICS) + "\n"); f.flush()
t0 = time.time(); nxt = t0 + 1
while time.time() - t0 < DUR:
    rclpy.spin_once(node, timeout_sec=0.05)
    if time.time() >= nxt:
        f.write("%s,%d,%s\n" % (time.strftime("%H:%M:%S"), has_ip(), ",".join(str(cnt[t]) for t in TOPICS))); f.flush()
        for t in TOPICS:
            cnt[t] = 0
        nxt += 1
