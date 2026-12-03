#!/usr/bin/env python3
"""Rover 1 LiDAR watchdog (2026-11-06).

The D500 driver (ldlidar_ros2, node d500_vendor) never recovers by itself: after a USB dip (2026-11-05 22:26, pump +
arm during a refill) it kept running with no serial port and /scan stopped for good - the refill's return and the next
M1 then refused ("no pose or scan feed"). The launch respawns the driver 5 s after it exits, so the cure is to end it.

Judged ONLY by /scan arriving - never by the driver's open files (2026-11-05 22:49 a guard that read /proc/PID/fd saw no
tty on a HEALTHY driver and restarted it twice mid-M1). It acts when ALL hold:
  * no /scan for SILENT_S, * the driver has been up GRACE_S (a fresh respawn gets time to open the port),
  * the last restart was COOLDOWN_S ago.  SIGTERM, then SIGKILL after 3 s. It never touches anything else.
Status on /fpms/lidar_watchdog (String) and in the journal (journalctl -u fpms-lidar-watchdog).
"""
import os
import signal
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

SILENT_S = 6.0
GRACE_S = 20.0
COOLDOWN_S = 30.0
DRIVER_TAG = b"__node:=d500_vendor"
HZ = os.sysconf("SC_CLK_TCK")


def driver_pid():
    me = os.getpid()
    for d in os.listdir("/proc"):
        if not d.isdigit() or int(d) == me:
            continue
        try:
            with open("/proc/%s/cmdline" % d, "rb") as f:
                c = f.read()
        except OSError:
            continue
        if DRIVER_TAG in c and b"ldlidar" in c and b"lidar_watchdog" not in c:
            return int(d)
    return None


def age_s(pid):
    try:
        with open("/proc/%d/stat" % pid) as f:
            start = int(f.read().rsplit(")", 1)[1].split()[19]) / HZ
        with open("/proc/uptime") as f:
            up = float(f.read().split()[0])
        return up - start
    except (OSError, ValueError, IndexError):
        return 0.0


class Watchdog(Node):
    def __init__(self):
        super().__init__("lidar_watchdog")
        self.last = time.monotonic()
        self.n = 0
        self.restart_t = -1e9
        self.restarts = 0
        self.ok_said = False
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.pub = self.create_publisher(String, "/fpms/lidar_watchdog", 10)
        self.create_timer(1.0, self.tick)
        self.say("started: restarts the LiDAR driver if /scan is silent %.0f s (driver up >= %.0f s)" % (SILENT_S, GRACE_S))

    def say(self, s):
        print(time.strftime("%H:%M:%S ") + s, flush=True)
        self.pub.publish(String(data=s))

    def on_scan(self, _m):
        self.last = time.monotonic()
        self.n += 1
        if not self.ok_said and self.n >= 20:
            self.ok_said = True
            self.say("/scan OK (%d scans)" % self.n)

    def tick(self):
        now = time.monotonic()
        silent = now - self.last
        if silent < SILENT_S:
            return
        pid = driver_pid()
        if pid is None:
            return                                   # stack down or respawning: the launch owns that
        a = age_s(pid)
        if a < GRACE_S or now - self.restart_t < COOLDOWN_S:
            return
        self.restarts += 1
        self.restart_t = now
        self.ok_said, self.n = False, 0
        self.say("NO /scan for %.0f s - restarting the LiDAR driver (pid %d, up %.0f s, restart #%d)"
                 % (silent, pid, a, self.restarts))
        try:
            os.kill(pid, signal.SIGTERM)
            for _ in range(30):
                time.sleep(0.1)
                if not os.path.exists("/proc/%d" % pid):
                    break
            else:
                os.kill(pid, signal.SIGKILL)
                self.say("driver ignored SIGTERM - SIGKILL")
        except ProcessLookupError:
            pass
        except PermissionError as e:
            self.say("cannot restart the driver: %s" % e)


def main():
    from rclpy.executors import ExternalShutdownException
    rclpy.init()
    n = Watchdog()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):   # systemctl stop / timeout: a clean exit
        pass


if __name__ == "__main__":
    main()
