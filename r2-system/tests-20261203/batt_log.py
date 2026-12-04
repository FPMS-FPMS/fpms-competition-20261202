#!/usr/bin/env python3
"""2026-12-03 operator item 7 ("Just tell me the runtime"): MEASUREMENT ONLY, Rover 2. Once a minute: median batt_v of
the last minute, min (load sag), mission busy?, sleep state, CPU load. usage: batt_log.py OUT.csv"""
import os, statistics, subprocess, sys, time
import rclpy
from std_msgs.msg import Float32
OUT = sys.argv[1]
rclpy.init(); node = rclpy.create_node("fpms_batt_log")
vals = []
node.create_subscription(Float32, "/fpms/mission/batt_v", lambda m: vals.append(m.data), 10)
new = not os.path.exists(OUT)
f = open(OUT, "a")
if new:
    f.write("time,v_median,v_min,n,busy,sleep,load1\n"); f.flush()
nxt = time.time() + 60
while True:
    rclpy.spin_once(node, timeout_sec=0.5)
    if time.time() < nxt:
        continue
    nxt += 60
    v = [x for x in vals if 5.0 < x < 20.0]; vals.clear()
    busy = subprocess.run(["/usr/local/bin/fpms-mission-busy"], capture_output=True, text=True).stdout.strip()[:4]
    try:
        sl = open("/run/fpms-sleep/state").read().split()[0]
    except (OSError, IndexError):
        sl = "awake"
    f.write("%s,%s,%s,%d,%s,%s,%s\n" % (time.strftime("%H:%M:%S"), "%.2f" % statistics.median(v) if v else "",
                                      "%.2f" % min(v) if v else "", len(v), busy, sl, open("/proc/loadavg").read().split()[0]))
    f.flush()
