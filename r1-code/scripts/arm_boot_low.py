#!/usr/bin/env python3
"""ARM DOWN AT EVERY BOOT (operator 2026-11-15: "Every boot, rover should move arm to its lower place. As low as
possible. But slowly.")  Waits until the driver listens on /servo_s4, starts from the arm's LAST commanded angle (this
boot's or the previous boot's journal - so the first command does not jump it), then lowers S4 1 deg every RAMP_DT s
to ARM_LOWEST. Run once per boot by fpms-arm-boot.service."""
import re
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32

ARM_LOWEST = 0          # S4: 0 = as low as it goes (refill "down in the water")
ARM_BOOT = 0            # 2026-11-20 operator: "it should go as low as possible at boot" (11-17 had the 15 rest height)
ARM_DEFAULT_START = 15  # unknown last angle: the arm's rest height (operator 11-05)
STEP_DEG = 1
RAMP_DT = 0.06          # 1 deg / 60 ms = 75 deg in ~4.5 s
WAIT_DRIVER_S = 180.0


def last_angle():
    for boot in ("0", "-1"):
        try:
            out = subprocess.run(["journalctl", "-u", "fpms-ros-rover1", "-b", boot, "--no-pager", "-o", "cat"],
                                 capture_output=True, text=True, timeout=20).stdout
        except Exception:
            continue
        hits = re.findall(r"servo S4 -> (\d+)", out)
        if hits:
            return int(hits[-1]), "boot %s" % boot
    return ARM_DEFAULT_START, "unknown - assumed the rest height"


def main():
    # 2026-11-20: the motor driver itself sends all four servo ports to 0 the moment it has the board (the board's own
    # start-up is what threw the arm up). So the arm IS at 0 here: start from 0 - never re-send an older, higher angle.
    start, where = ARM_LOWEST, "the driver holds every servo port at 0 from its start"
    print("arm boot: S4 at %d (%s) -> holding %d" % (start, where, ARM_BOOT), flush=True)
    rclpy.init()
    n = Node("fpms_arm_boot")
    pub = n.create_publisher(Int32, "/servo_s4", 10)
    t0 = time.time()
    while pub.get_subscription_count() == 0 and time.time() - t0 < WAIT_DRIVER_S:
        rclpy.spin_once(n, timeout_sec=0.2)
    if pub.get_subscription_count() == 0:
        print("arm boot: the driver never listened on /servo_s4 in %.0f s - arm NOT moved" % WAIT_DRIVER_S, flush=True)
        return 1
    time.sleep(2.0)                                  # the board is up a moment after the driver subscribes
    a = max(0, min(180, start))
    pub.publish(Int32(data=a))                       # hold where it is (no jump)
    time.sleep(0.3)
    while a != ARM_BOOT:                             # step toward the boot height, up or down
        a = a - STEP_DEG if a > ARM_BOOT else a + STEP_DEG
        pub.publish(Int32(data=a))
        time.sleep(RAMP_DT)
    for _ in range(2):
        pub.publish(Int32(data=ARM_BOOT))
        time.sleep(0.1)
    print("arm boot: S4 at %d (as low as it goes - operator 2026-11-20)" % ARM_BOOT, flush=True)
    n.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
