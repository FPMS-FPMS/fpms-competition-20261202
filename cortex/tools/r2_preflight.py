#!/usr/bin/env python3
"""Rover 2 PRE-FLIGHT - the Cortex Rover 2 page's PRE-FLIGHT button (rewritten 2026-12-02: the old tool lived in
/home/aryan/fpms-dev/cortex-rover, which is not on this hub, so the button died with "list index out of range").

READ-ONLY. It only LISTENS (rosbridge) and READS (HTTP status pages, `systemctl is-active` over one ssh). It never
starts a ROS node on the rover, never sends a stop, never arms, never restarts a service - so it is safe to press at
any moment, even while a mission runs. About 3 s.

    r2_preflight.py           a table for people
    r2_preflight.py --json    one JSON line for Cortex:
                              {"verdict": "READY"|"NOT READY", "fails": n, "warns": n,
                               "results": [{"level": "PASS"|"WARN"|"FAIL", "check", "detail", "fix"}]}

FAIL = Rover 2 cannot drive: no link, the e-stop is latched, the motor bridge is down, the pack is below 11.4 V.
WARN = it drives anyway (operator: a warning never blocks a run), but something is off.
"""
import json
import math
import os
import re
import subprocess
import sys
import threading
import time
import urllib.request

BACKEND = "/usr/local/lib/fpms/cortex/backend"
CORTEX = "http://127.0.0.1:8770/api/state"


def _rover_host():
    try:
        s = open(os.path.join(BACKEND, "panel_mission.py")).read()
        m = re.search(r'^ROVER_HOST\s*=\s*"([^"]+)"', s, re.M)
        if m:
            return m.group(1)
    except OSError:
        pass
    return "192.168.50.105"


HOST = _rover_host()
SSH = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5", "-o", "StrictHostKeyChecking=no",
       "-o", "UserKnownHostsFile=/dev/null", "-o", "LogLevel=ERROR", "ubuntu@" + HOST]
# FAIL if down: Rover 2 cannot move without it. WARN: it drives anyway, something is missing.
CORE_FAIL = {"fpms-stm32-bridge": "the motor board link - without it nothing moves",
             "fpms-cored": "the STOP authority - missions wait for its e-stop state"}
CORE_WARN = {"fpms-rover-agent": "owns the LiDAR + camera", "fpms-lidar-ros": "the LiDAR scans",
             "fpms-odom-tf": "odometry frames", "fpms-pose": "the live arena pose",
             "fpms-waterd": "the water board (spray)", "fpms-rosbridge": "Cortex's live link (map, these checks)",
             "fpms-m1-warm": "warm M1 (instant start; otherwise a cold start, ~2 s slower)",
             "fpms-m2-warm": "warm M2 (instant start; otherwise a cold start)",
             "fpms-fusion": "LiDAR + camera fusion", "fpms-selfheal": "boot self-heal"}
BATT = {"marginal": 11.6, "floor": 11.4}          # panel_rover.BATT, measured on this rover
BODY = {"front": 200.0, "back": -120.0, "half_width": 130.0}   # panel_rover.BODY_MM, scanner frame
LIDAR_NEED = 120                                   # the mission's own threshold (ros_node.preflight)

results = []


def add(level, check, detail, fix=""):
    results.append({"level": level, "check": check, "detail": detail, "fix": fix})


def http_json(url, secs=4.0):
    try:
        return json.loads(urllib.request.urlopen(url, timeout=secs).read().decode()), None
    except Exception as e:                                   # noqa: BLE001
        return None, str(e)[:120]


# ---------------------------------------------------------------- the three readers (run in parallel)
def read_services(out):
    # the remote script goes in on stdin: a mission-name scan (fpms-mission-busy) must never see itself on our
    # command line (2026-12-02: "scripts/m1_simple.py" in an ssh command made it answer BUSY)
    units = list(CORE_FAIL) + list(CORE_WARN)
    script = ("for u in %s; do echo \"SVC $u $(systemctl is-active $u 2>/dev/null)\"; done\n"
              "echo \"BUSY $(fpms-mission-busy 2>/dev/null || echo unknown)\"\n" % " ".join(units))
    try:
        p = subprocess.run(SSH + ["bash -s"], input=script, capture_output=True, text=True, timeout=12)
        out["ssh_rc"], out["ssh_out"] = p.returncode, p.stdout
    except Exception as e:                                   # noqa: BLE001
        out["ssh_rc"], out["ssh_out"] = -1, str(e)


def read_ros(out, listen_s=2.5):
    """Listen only: subscribe, read, unsubscribe. Nothing is published."""
    got = {"estop": [], "scan": [], "imu": [], "odom": [], "pose": [], "pose_status": []}
    try:
        import websocket
        ws = websocket.create_connection("ws://%s:9090" % HOST, timeout=4)
    except Exception as e:                                   # noqa: BLE001
        out["ros_err"] = str(e)[:120]
        return
    subs = [("/estop", "std_msgs/msg/Bool", 0), ("/scan_lidar", "sensor_msgs/msg/LaserScan", 200),
            ("/imu", "sensor_msgs/msg/Imu", 100), ("/odom", "nav_msgs/msg/Odometry", 100),
            ("/fpms/pose/arena", "geometry_msgs/msg/PoseStamped", 200), ("/fpms/pose/status", "std_msgs/msg/String", 0)]
    key = {"/estop": "estop", "/scan_lidar": "scan", "/imu": "imu", "/odom": "odom", "/fpms/pose/arena": "pose",
           "/fpms/pose/status": "pose_status"}
    try:
        for t, ty, thr in subs:
            ws.send(json.dumps({"op": "subscribe", "topic": t, "type": ty, "throttle_rate": thr, "queue_length": 1}))
        ws.settimeout(0.5)
        t0 = time.time()
        while time.time() - t0 < listen_s:
            try:
                m = json.loads(ws.recv())
            except Exception:                                # noqa: BLE001  (a 0.5 s gap - keep listening)
                continue
            k = key.get(m.get("topic"))
            if k:
                got[k].append(m.get("msg") or {})
        for t, _, _ in subs:
            ws.send(json.dumps({"op": "unsubscribe", "topic": t}))
    finally:
        try:
            ws.close()
        except Exception:                                    # noqa: BLE001
            pass
    out["ros"] = got


def read_http(out):
    out["dash"], out["dash_err"] = http_json("http://%s:8095/api/state" % HOST)
    out["cam"], out["cam_err"] = http_json("http://%s:8095/api/camera" % HOST)
    out["water"], out["water_err"] = http_json("http://%s:8087/status" % HOST)
    out["cortex"], out["cortex_err"] = http_json(CORTEX, secs=6.0)


# ---------------------------------------------------------------- judging
def body_gap(x, y):
    dx = max(BODY["back"] - x, 0.0, x - BODY["front"])
    dy = max(-BODY["half_width"] - y, 0.0, y - BODY["half_width"])
    return math.hypot(dx, dy)


def judge(o):
    dash = o.get("dash")
    ssh_ok = o.get("ssh_rc") == 0
    if dash is None and not ssh_ok:
        add("FAIL", "link", "Rover 2 does not answer on FPMS_Net (%s)" % (o.get("dash_err") or "no reply"),
            "is it switched on and on FPMS_Net? `rover2 fix` lists the steps")
        return
    add("PASS", "link", "Rover 2 answers (%s)" % HOST)

    # busy - read-only, so this is only a note
    cortex = o.get("cortex") or {}
    ms = ((cortex.get("panels") or {}).get("mission") or {})
    run = ms.get("mission") or {}
    busy_r2 = re.search(r"^BUSY (\S+)", o.get("ssh_out") or "", re.M)
    busy = bool(run.get("running")) or (busy_r2 and busy_r2.group(1) == "BUSY") or bool((dash or {}).get("mission_active"))
    if busy:
        add("WARN", "busy", "a mission is running right now - these are live readings, 'space' means little while it "
            "moves (this check only reads, it never touches the run)")

    # services
    if ssh_ok:
        state = dict(re.findall(r"^SVC (\S+) (\S+)", o.get("ssh_out") or "", re.M))
        down_fail = [u for u in CORE_FAIL if state.get(u) != "active"]
        down_warn = [u for u in CORE_WARN if state.get(u) != "active"]
        for u in down_fail:
            add("FAIL", "service", "%s is %s - %s" % (u, state.get(u) or "unknown", CORE_FAIL[u]),
                "on Rover 2: sudo systemctl restart %s (or reboot Rover 2)" % u)
        for u in down_warn:
            add("WARN", "service", "%s is %s - %s" % (u, state.get(u) or "unknown", CORE_WARN[u]),
                "on Rover 2: sudo systemctl restart %s" % u)
        if not down_fail and not down_warn:
            add("PASS", "services", "all %d active (motor bridge, STOP, LiDAR, pose, water, warm M1 + M2 ...)"
                % (len(CORE_FAIL) + len(CORE_WARN)))
    else:
        add("WARN", "services", "could not read them over ssh (%s)" % (o.get("ssh_out") or "").strip()[:100],
            "check the hub's ssh key for ubuntu@%s" % HOST)

    ros = o.get("ros")
    if ros is None:
        add("WARN", "rosbridge", "no live link (%s) - e-stop, LiDAR, IMU, odometry and pose not checked"
            % o.get("ros_err"), "on Rover 2: sudo systemctl restart fpms-rosbridge")
    else:
        # e-stop: cored publishes on change (latched); nothing heard = no latched stop
        e = [bool(m.get("data")) for m in ros["estop"]]
        if e and e[-1]:
            add("FAIL", "estop", "LATCHED - every mission waits for it", "press RESET on this page, or on Rover 2: "
                "sudo systemctl restart fpms-cored (the latch is almost never a real stop)")
        else:
            add("PASS", "estop", "clear" if e else "clear (no latched stop)")
        # LiDAR
        if not ros["scan"]:
            add("WARN", "lidar", "SILENT for %.1f s - a mission would restart fpms-lidar-ros and drive on wheels + gyro"
                % 2.5, "on Rover 2: sudo systemctl restart fpms-rover-agent fpms-lidar-ros")
        else:
            usable, gaps = [], []
            for sc in ros["scan"]:
                rmax = float(sc.get("range_max") or 12.0)
                n = 0
                for i, r in enumerate(sc.get("ranges") or []):
                    if not isinstance(r, (int, float)) or not math.isfinite(r) or r < 0.12 or r > rmax:
                        continue
                    n += 1
                    a = float(sc["angle_min"]) + i * float(sc["angle_increment"])
                    g = body_gap(r * 1000 * math.cos(a), r * 1000 * math.sin(a))
                    if g > 0:
                        gaps.append(g)
                usable.append(n)
            usable.sort()
            med = usable[len(usable) // 2]
            if med >= LIDAR_NEED:
                add("PASS", "lidar", "%d usable returns (median of %d scans, need %d)" % (med, len(usable), LIDAR_NEED))
            else:
                add("WARN", "lidar", "only %d usable returns (need %d) - it drives anyway" % (med, LIDAR_NEED),
                    "dust on the LiDAR window, or the scanner degrading (raw byte rate ~20 KB/s)")
            if gaps:
                g = min(gaps)
                add("PASS" if g >= 60 else "WARN", "space", "nearest object is %.0f mm from the BODY" % g,
                    "" if g >= 60 else "very close - its first turn will use short bursts")
        # IMU
        if not ros["imu"]:
            add("WARN", "imu", "SILENT - turns would run on the wheels alone", "on Rover 2: sudo systemctl restart "
                "fpms-stm32-bridge")
        else:
            rate = abs(math.degrees(float(((ros["imu"][-1].get("angular_velocity") or {}).get("z")) or 0.0)))
            add("PASS" if rate < 2.0 else "WARN", "imu", "live, %.1f deg/s %s" % (rate, "at rest" if rate < 2.0 else
                "- NOT at rest (is it moving or being touched?)"))
        # odometry
        if not ros["odom"]:
            add("WARN", "odom", "SILENT - wheel distance cannot be measured", "on Rover 2: sudo systemctl restart "
                "fpms-stm32-bridge")
        else:
            add("PASS", "odom", "live")
        # pose
        if not ros["pose"]:
            add("WARN", "pose", "no live arena pose - a mission would assume it starts on HOME facing forward",
                "on Rover 2: sudo systemctl restart fpms-pose (it places itself ~20 s after a start)")
        else:
            p = ros["pose"][-1].get("pose") or {}
            q = p.get("orientation") or {}
            h = math.degrees(math.atan2(2 * (q.get("w", 1) * q.get("z", 0) + q.get("x", 0) * q.get("y", 0)),
                                        1 - 2 * (q.get("y", 0) ** 2 + q.get("z", 0) ** 2)))
            pos = p.get("position") or {}
            st = (ros["pose_status"][-1].get("data") if ros["pose_status"] else "") or ""
            try:
                age = json.loads(st).get("fix_age_s")
                note = (", LiDAR fix %.0f s old" % float(age)) if isinstance(age, (int, float)) else ""
            except (ValueError, AttributeError):
                note = ("  [" + st[:60] + "]") if st else ""
            add("PASS", "pose", "(%.0f, %.0f) h %+.1f%s - missions start where it stands and come back there"
                % (pos.get("x", 0) * 1000, pos.get("y", 0) * 1000, h, note))

    # battery (dashboard)
    v = (dash or {}).get("battery_v")
    if not isinstance(v, (int, float)) or v <= 0:
        add("WARN", "battery", "no voltage reading", "")
    elif v < BATT["floor"]:
        add("FAIL", "battery", "%.1f V - below %.1f V the turns stop delivering" % (v, BATT["floor"]), "charge it first")
    elif v < BATT["marginal"]:
        add("WARN", "battery", "%.1f V - marginal (turns fail below %.1f V)" % (v, BATT["floor"]), "charge soon")
    else:
        add("PASS", "battery", "%.1f V" % v)

    # water board + tank count
    w = o.get("water")
    if w is None:
        add("WARN", "water", "water board service not answering (%s) - it drives but cannot spray" % o.get("water_err"),
            "on Rover 2: sudo systemctl restart fpms-waterd")
    elif not w.get("connected"):
        add("WARN", "water", "WATER BOARD NOT TALKING - it drives but cannot spray", "check its USB; restart fpms-waterd")
    elif w.get("fault"):
        add("WARN", "water", "board fault: %s" % w.get("fault"), "press REFILL/clear on this page (or run ready.py on R2)")
    else:
        add("PASS", "water", "board talking (%s)" % (w.get("state") or "?"))
    a = ms.get("auto_refill") or {}
    if isinstance(a.get("sprays"), int) and isinstance(a.get("sprays_per_tank"), int):
        if a["sprays"] >= a["sprays_per_tank"]:
            add("WARN", "tank", "count used up (%d of %d) - the next spray may run the pump dry"
                % (a["sprays"], a["sprays_per_tank"]), "refill it, then press TANK FULL")
        else:
            add("PASS", "tank", "%d of %d sprays used" % (a["sprays"], a["sprays_per_tank"]))

    # camera
    c = o.get("cam")
    if c is None or not c.get("have_frame") or c.get("stale"):
        add("WARN", "camera", "stale or silent - the spray confirmation will veto (%s)"
            % ((c or {}).get("err") or o.get("cam_err") or "stale"), "the camera button on this page restarts it")
    else:
        add("PASS", "camera", "live (frame %.1f s old)" % float(c.get("age_s") or 0.0))

    # sensor dispatch
    sd = ms.get("sensor_dispatch") or {}
    if sd:
        if sd.get("enabled"):
            add("PASS", "sensors", "zone dispatch ON")
        else:
            add("WARN", "sensors", "zone dispatch OFF - zone alerts are logged, never driven", "press SENSORS on this page")
    elif o.get("cortex_err"):
        add("WARN", "cortex", "could not read Cortex's own state (%s) - tank count and dispatch not checked"
            % o.get("cortex_err"))


def main():
    t0 = time.time()
    o = {}
    th = [threading.Thread(target=f, args=(o,), daemon=True) for f in (read_services, read_ros, read_http)]
    for t in th:
        t.start()
    for t in th:
        t.join(15)
    judge(o)
    fails = sum(1 for r in results if r["level"] == "FAIL")
    warns = sum(1 for r in results if r["level"] == "WARN")
    res = {"verdict": "NOT READY" if fails else "READY", "fails": fails, "warns": warns, "results": results,
           "took_s": round(time.time() - t0, 1), "host": HOST}
    if "--json" in sys.argv:
        print(json.dumps(res))
    else:
        for r in results:
            print("%-4s %-9s %s%s" % (r["level"], r["check"], r["detail"], ("  -> " + r["fix"]) if r["fix"] else ""))
        print("%s - %d FAIL, %d WARN (%.1f s, read-only: nothing was moved or restarted)"
              % (res["verdict"], fails, warns, res["took_s"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
