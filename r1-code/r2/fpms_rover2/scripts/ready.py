#!/usr/bin/env python3
"""Make Rover 2 ready to drive, and say what was done. Moves nothing.

    python3 scripts/ready.py        prints one JSON line

  * /estop latched   -> restart fpms-cored (the STOP authority; the latch is
                        almost never a real stop - trap 1)
  * water board FAULT -> POST /clear to waterd. A STUCK_VALUE fault re-latches
                        the estop every ~10 s (trap 12), so this goes FIRST
  * services          -> report any of the core ones that are not active
  * fpms_pose         -> start the arena-pose node if it is not running
It never arms the motors.
"""
import json, os, subprocess, sys, time, urllib.request
import rclpy
from std_msgs.msg import Bool

SERVICES = ["fpms-rover-agent", "fpms-stm32-bridge", "fpms-waterd", "fpms-cored",
            "fpms-rosbridge", "fpms-lidar-ros", "fpms-odom-tf"]
W = "http://127.0.0.1:8087"
POSE = os.path.expanduser("~/fpms_rover2/scripts/fpms_pose.py")


def sh(cmd, t=30):
    p = subprocess.run(["bash", "-c", cmd], capture_output=True, text=True, timeout=t)
    return p.returncode, (p.stdout + p.stderr).strip()


def estop_latched(wait=3.0):
    rclpy.init(); n = rclpy.create_node("ready_probe"); got = []
    n.create_subscription(Bool, "/estop", lambda m: got.append(bool(m.data)), 10)
    t = time.time()
    while time.time() - t < wait and not got:
        rclpy.spin_once(n, timeout_sec=0.1)
    n.destroy_node(); rclpy.shutdown()
    return got[-1] if got else None


def water():
    try:
        return json.loads(urllib.request.urlopen(W + "/status", timeout=4).read().decode())
    except Exception:
        return None


def main():
    did, warn = [], []
    w = water()
    if w is None:
        warn.append("waterd not answering")
    elif w.get("fault") or w.get("state") == "FAULT":
        try:
            urllib.request.urlopen(urllib.request.Request(W + "/clear", method="POST"), timeout=6).read()
            time.sleep(3.5)
            w2 = water() or {}
            did.append("cleared water fault %s (probe now raw %s)" % (w.get("fault"), w2.get("raw")))
            if w2.get("raw") in (0, 4095) and not str(w2.get("fault") or "").startswith("STUCK"):
                did.append("water probe reads %s (dry or unplugged) - refill disabled, driving and spraying OK (firmware v6)" % w2.get("raw"))
        except Exception as e:
            warn.append("could not clear the water fault: %s" % e)
    lat = estop_latched()
    if lat:
        sh("sudo systemctl restart fpms-cored.service"); time.sleep(6)
        lat2 = estop_latched()
        did.append("estop was latched - restarted fpms-cored (%s)" % ("now clear" if lat2 is False else "STILL latched"))
        if lat2:
            warn.append("estop is still latched")
    elif lat is None:
        did.append("estop: no message (clear - cored publishes on change)")
    down = [s for s in SERVICES if sh("systemctl is-active " + s)[1] != "active"]
    if down:
        warn.append("services not active: " + ", ".join(down))
    rc, out = sh("pgrep -f '[f]pms_pose.py' | head -1")
    if not out:
        sh("cd ~ && (setsid nohup python3 -u %s > /tmp/fpms_pose.log 2>&1 &)" % POSE); time.sleep(3)
        rc, out = sh("pgrep -f '[f]pms_pose.py' | head -1")
        did.append("started the arena-pose node" if out else "")
        if not out:
            warn.append("arena-pose node did not start - see /tmp/fpms_pose.log")
    w3 = water() or {}
    if str(w3.get("sens") or "") == "RAIL" and not any("dry or unplugged" in d for d in did):
        did.append("water probe at a rail (dry or unplugged) - refill disabled, driving and spraying OK")
    if w3.get("fault"):
        warn.append("water board FAULT %s - the pumps are off and the motors will be stopped" % w3.get("fault"))
    ready = not warn
    print(json.dumps({"ready": ready, "did": [d for d in did if d], "warn": warn,
                      "water_pct": (water() or {}).get("pct")}))
    return 0 if ready else 1


if __name__ == "__main__":
    sys.exit(main())
