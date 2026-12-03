#!/usr/bin/env python3
"""Rover 2 self-heal (operator 2026-11-11: "make sure it doesn't need you to fix, and can fix and debug errors on its
own"; roadmap step 9 2026-12-02: "rovers analyse + fix THEMSELVES AT BOOT"). Every CHECK_S it checks that DATA flows,
not only that units are 'active':
  /scan_lidar      silent  > 20 s  -> restart fpms-lidar-ros   (boot trap: bridge up during a Wi-Fi flap, no scans)
  /fpms/pose/status silent > 20 s  -> restart fpms-pose
  /odom, /imu      silent  > 20 s  -> restart fpms-stm32-bridge (motor board / odometry / gyro)
  waterd :8087 not connected 60 s  -> restart fpms-waterd
  any enabled fpms-* unit 'failed' -> reset-failed + restart
Added 2026-12-02 (step 9) - the 11-27..30 failures, fixed the way they were fixed by hand (only while NO mission runs):
  LiDAR scans arrive but < BEAMS_MIN usable beams for 30 s -> restart fpms-rover-agent (owns the LiDAR port) once;
      still bad -> "LIDAR SCANNER DEGRADED - hardware, swap the scanner" (11-27: the scanner/CP2102 itself had died)
  water board connected but SILENT (no line for 30 s) for 60 s -> restart fpms-waterd; after 2 restarts still silent:
      not on USB -> "reseat the water board's USB cable"; on USB -> pump EMI corrupted the firmware (11-27) ->
      REFLASH water_uart once per boot (stop waterd, pio upload, start waterd)
  rosbridge :9090 not answering 60 s -> restart fpms-rosbridge (Cortex's live view)
  no pose fix for 3 min with a healthy LiDAR -> restart fpms-pose (it places itself in the saved map from any spot)
  /estop latched -> REPORTED only (ready.py clears a stale latch at every mission start)
BOOT CHECK: ~BOOT_CHECK_S after start one line says what works and what it fixed -> log + /run/fpms-boot-check.json.
  fpms_selfheal.py --once   the same check right now, printed (report only, fixes nothing) - `rover2 check` runs this
Each unit is restarted at most once per GAP_S, and at most MAX_TRIES times per hour; every action and its reason goes
to the journal and /var/log/fpms-selfheal.log. Never drives, never runs a pump. FPMS_SELFHEAL_DRY=1 = report only."""
import glob, json, math, os, socket, subprocess, sys, time, urllib.request
import rclpy
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String, Bool
from sensor_msgs.msg import LaserScan, Imu
from nav_msgs.msg import Odometry

ONCE = "--once" in sys.argv
DRY = os.environ.get("FPMS_SELFHEAL_DRY") == "1" or ONCE
K = 0.1 if os.environ.get("FPMS_SELFHEAL_FAST") == "1" else 1.0          # tests only: every time limit x0.1
CHECK_S, SILENT_S, WATER_S, WARMUP_S, GAP_S, MAX_TRIES = 10.0 * K, 20.0 * K, 60.0 * K, 90.0 * K, 180.0 * K, 4
BOOT_CHECK_S = 120.0 * K
BEAMS_MIN = 60                 # healthy R2 LiDAR: 338-355 usable of 360 (11-27); the dead scanner gave ~0
LIDAR_BAD_S, RX_SILENT_S, BRIDGE_S, POSE_LOST_S = 30.0 * K, 30.0, 60.0 * K, 180.0 * K
WATER_PORT_ID = os.environ.get("FPMS_WATER_PORT_ID", "/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_AC:27:6E:A4:E3:1C-if00")
PIO = "/home/ubuntu/.local/bin/pio"
PIO_DIR = "/home/ubuntu/water/pio_water"
BUSY_CMD = os.environ.get("FPMS_BUSY_CMD", "/usr/local/bin/fpms-mission-busy")
WATERD = os.environ.get("FPMS_WATERD", "http://127.0.0.1:8087")
ROSBRIDGE = ("127.0.0.1", int(os.environ.get("FPMS_ROSBRIDGE_PORT", "9090")))
# 2026-11-13: MONOTONIC clock - the Pi has no RTC; it boots on yesterday's time and jumps ~19 h at sync, which made every
# topic look "silent for 69188 s" and skipped the warm-up (restarted the bridge + LiDAR at every boot).
LOG = os.environ.get("FPMS_SELFHEAL_LOG", "/var/log/fpms-selfheal.log")
VERDICT_F = os.environ.get("FPMS_BOOT_CHECK_F", "/run/fpms-boot-check.json")
TOPICS = {"/scan_lidar": ("fpms-lidar-ros", LaserScan, qos_profile_sensor_data),
          "/fpms/pose/status": ("fpms-pose", String, 10),
          "/odom": ("fpms-stm32-bridge", Odometry, qos_profile_sensor_data),
          "/imu": ("fpms-stm32-bridge", Imu, qos_profile_sensor_data)}


def say(msg):
    line = time.strftime("%Y-%m-%d %H:%M:%S ") + ("[DRY] " if DRY and not ONCE else "") + msg
    print(line, flush=True)
    if ONCE:
        return
    try:
        with open(LOG, "a") as f:
            f.write(line + "\n")
    except OSError:
        pass


hist = {}                                         # unit -> [restart times]
fixed = []                                        # what was fixed since start (for the BOOT CHECK line)


def restart(unit, why):
    now = time.monotonic(); h = [t for t in hist.get(unit, []) if now - t < 3600]; hist[unit] = h
    if h and now - h[-1] < GAP_S:
        return False
    if len(h) >= MAX_TRIES:
        if len(h) == MAX_TRIES:
            say("GIVING UP on %s after %d restarts this hour (%s) - needs a person: journalctl -u %s" % (unit, MAX_TRIES, why, unit))
            h.append(now)
        return False
    say("FIX %s: %s -> systemctl restart %s" % (unit, why, unit))
    fixed.append("%s (%s)" % (unit, why))
    if not DRY:
        subprocess.run(["systemctl", "reset-failed", unit], capture_output=True)
        r = subprocess.run(["systemctl", "restart", unit], capture_output=True, text=True, timeout=240)
        say("   %s restart rc=%d %s" % (unit, r.returncode, (r.stderr or "").strip()[:120]))
    h.append(now)
    return True


def mission_busy():
    """True while a mission script runs (fpms-mission-busy knows a WAITING warm M2 is free). Unknown = busy (safe)."""
    try:
        out = subprocess.run([BUSY_CMD], capture_output=True, text=True, timeout=5).stdout
        return "FREE" not in out
    except (OSError, subprocess.TimeoutExpired):
        return True


def water_status():
    """(connected, seconds since the board's last line or None, raw) from waterd; None if waterd does not answer."""
    try:
        d = json.load(urllib.request.urlopen(WATERD + "/status", timeout=3))
    except Exception:
        return None
    last = d.get("last_rx") or 0
    age = (time.time() - float(last)) if last else None
    return bool(d.get("connected")), age, d.get("raw")


def water_port():
    if os.path.exists(WATER_PORT_ID):
        return os.path.realpath(WATER_PORT_ID)
    esp = glob.glob("/dev/serial/by-id/usb-Espressif*")
    return os.path.realpath(esp[0]) if len(esp) == 1 else None


def bridge_up():
    try:
        with socket.create_connection(ROSBRIDGE, timeout=2):
            return True
    except OSError:
        return False


def failed_units():
    out = subprocess.run(["systemctl", "list-units", "fpms-*", "--state=failed", "--no-legend", "--plain"],
                         capture_output=True, text=True).stdout
    res = []
    for line in out.splitlines():
        unit = line.split()[0] if line.split() else ""
        if unit.endswith(".service") and subprocess.run(["systemctl", "is-enabled", unit], capture_output=True,
                                                         text=True).stdout.strip() == "enabled":
            res.append(unit.replace(".service", ""))
    return res


# ------------------------------------------------------------------ live data
rclpy.init(); n = rclpy.create_node("fpms_selfheal_once" if ONCE else "fpms_selfheal")
last = {t: time.monotonic() for t in TOPICS}
seen = {t: [] for t in TOPICS}                   # arrival times, last 10 s (for the Hz in the report)
data = {"beams": None, "beams_of": None, "pose": None, "estop": None}


def on_msg(topic):
    def cb(m):
        now = time.monotonic()
        last[topic] = now
        s = seen[topic]; s.append(now)
        while s and now - s[0] > 10.0:
            s.pop(0)
        if topic == "/scan_lidar":
            lo, hi = m.range_min, m.range_max
            data["beams"] = sum(1 for r in m.ranges if math.isfinite(r) and lo < r < hi)
            data["beams_of"] = len(m.ranges)
        elif topic == "/fpms/pose/status":
            try:
                data["pose"] = json.loads(m.data)
            except ValueError:
                pass
    return cb


for topic, (unit, typ, qos) in TOPICS.items():
    n.create_subscription(typ, topic, on_msg(topic), qos)
n.create_subscription(Bool, "/estop", lambda m: data.__setitem__("estop", bool(m.data)),
                      QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL))


def hz(topic):
    s = seen[topic]
    if len(s) < 2:
        return 0.0
    span = max(time.monotonic() - s[0], 1e-3)
    return len(s) / min(span, 10.0)


def lidar_ok():
    return hz("/scan_lidar") >= 3.0 and (data["beams"] or 0) >= BEAMS_MIN


def pose_ok():
    p = data["pose"] or {}
    return bool((p.get("fix") or {}).get("ok"))


def verdict():
    """[(ok, text)] - what works right now. ok None = information."""
    v = []
    b = data["beams"]
    v.append((lidar_ok(), "LiDAR %.1f Hz, %s usable beams%s" % (
        hz("/scan_lidar"), "?" if b is None else "%d of %d" % (b, data["beams_of"]),
        "" if lidar_ok() or b is None else " (healthy ~340 of 360 - under %d = scanner hardware?)" % BEAMS_MIN)))
    v.append((hz("/imu") >= 5.0, "IMU %.0f Hz" % hz("/imu")))
    v.append((hz("/odom") >= 5.0, "wheels/odometry %.0f Hz" % hz("/odom")))
    p = data["pose"]
    if p is None:
        v.append((False, "pose: no status from fpms-pose"))
    else:
        f = p.get("fix") or {}
        v.append((bool(f.get("ok")), "pose %s (%.0f, %.0f) h %+.0f - %s" % (
            "fixed" if f.get("ok") else "NOT fixed", p.get("x_mm") or 0, p.get("y_mm") or 0, p.get("h_deg") or 0,
            str(f.get("why") or "")[:60])))
    w = water_status()
    if w is None:
        v.append((False, "water board: waterd not answering"))
    else:
        conn, age, raw = w
        talking = conn and age is not None and age < RX_SILENT_S
        v.append((talking, "water board %s" % ("talking (raw %s)" % raw if talking else
                                               "connected but SILENT %s" % ("(never)" if age is None else "%.0f s" % age)
                                               if conn else "NOT connected")))
    v.append((bridge_up(), "rosbridge :%d %s" % (ROSBRIDGE[1], "up" if bridge_up() else "NOT answering")))
    if data["estop"]:
        v.append((None, "STOP is latched (cleared at the next mission start)"))
    fu = failed_units()
    v.append((not fu, "failed units: %s" % (", ".join(fu) if fu else "none")))
    return v


def report(prefix):
    v = verdict()
    bad = [t for ok, t in v if ok is False]
    head = "%s: %s" % (prefix, "ALL OK" if not bad else "%d PROBLEM%s" % (len(bad), "" if len(bad) == 1 else "S"))
    return head, v, bad


if ONCE:                                          # `rover2 check`: watch 6 s, print, exit (fixes nothing)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 6.0:
        rclpy.spin_once(n, timeout_sec=0.2)
    head, v, bad = report("ROVER 2 CHECK")
    print(head)
    for ok, t in v:
        print("  %s %s" % ({True: "ok ", False: "BAD", None: "-- "}[ok], t))
    try:
        b = json.load(open(VERDICT_F))
        print("  boot check at %s: %s%s" % (b.get("at"), b.get("head"),
                                           ("; fixed: " + "; ".join(b["fixed"])) if b.get("fixed") else ""))
    except (OSError, ValueError):
        pass
    sys.exit(0 if not bad else 1)

# ------------------------------------------------------------------ the loop
t0 = time.monotonic(); water_bad = None; nxt = 0.0
lidar_bad = None; lidar_agent_tries = 0; lidar_told = False
silent_since = None; waterd_restarts = 0; water_told = False; reflash = None; reflashed = False
rb_bad = None; pose_bad = None; boot_done = False
say("self-heal started: watching %s, waterd, rosbridge, failed fpms units%s" % (", ".join(TOPICS), " (DRY)" if DRY else ""))
while rclpy.ok():
    rclpy.spin_once(n, timeout_sec=0.5)
    now = time.monotonic()
    if reflash is not None and reflash.poll() is not None:            # the water reflash finished
        rc = reflash.returncode; reflash = None
        say("WATER REFLASH finished rc=%d -> starting fpms-waterd" % rc)
        subprocess.run(["systemctl", "start", "fpms-waterd"], capture_output=True, timeout=60)
        silent_since = None; water_bad = None
    if now < nxt:
        continue
    nxt = now + CHECK_S
    if now - t0 < WARMUP_S:
        continue
    busy = mission_busy()
    for topic, (unit, _, _) in TOPICS.items():
        if now - last[topic] > SILENT_S:
            restart(unit, "%s silent for %.0f s" % (topic, now - last[topic]))
    # --- LiDAR quality (scans arrive but almost no usable beams)
    if now - last["/scan_lidar"] <= SILENT_S and data["beams"] is not None and data["beams"] < BEAMS_MIN:
        lidar_bad = lidar_bad or now
        if now - lidar_bad > LIDAR_BAD_S and not busy:
            if lidar_agent_tries < 1:
                if restart("fpms-rover-agent", "LiDAR gives only %d usable beams of %d" % (data["beams"], data["beams_of"])):
                    lidar_agent_tries += 1; lidar_bad = now
            elif not lidar_told:
                say("LIDAR SCANNER DEGRADED: only %d usable beams after restarting its agent - HARDWARE: swap the scanner "
                    "(11-27: the scanner/CP2102 died). Test: rover2 fix guide, 'LiDAR'." % data["beams"])
                fixed.append("LiDAR scanner degraded - needs a person"); lidar_told = True
    else:
        lidar_bad = None
    # --- water board
    w = water_status()
    ok = bool(w and w[0])
    water_bad = None if ok else (water_bad or now)
    if water_bad and now - water_bad > WATER_S and reflash is None:
        if restart("fpms-waterd", "water board not connected for %.0f s" % (now - water_bad)):
            waterd_restarts += 1
        water_bad = now
    talking = bool(w and w[0] and w[1] is not None and w[1] < RX_SILENT_S)
    silent_since = None if (talking or not ok) else (silent_since or now)
    if silent_since and now - silent_since > WATER_S and reflash is None and not busy:
        if waterd_restarts < 2:
            if restart("fpms-waterd", "water board connected but silent (stale handle?)"):
                waterd_restarts += 1
            silent_since = now
        elif not water_port():
            if not water_told:
                say("WATER BOARD NOT ON USB - reseat the water ESP32's USB cable (no software fix)")
                fixed.append("water board missing from USB - reseat it"); water_told = True
        elif not reflashed:
            port = water_port()
            say("FIX water firmware: board on USB (%s) but silent after %d waterd restarts = pump EMI corrupted the "
                "firmware (11-27) -> REFLASH water_uart" % (port, waterd_restarts))
            fixed.append("water firmware reflashed")
            reflashed = True
            if not DRY:
                subprocess.run(["systemctl", "stop", "fpms-waterd"], capture_output=True, timeout=60)
                reflash = subprocess.Popen(
                    ["sudo", "-u", "ubuntu", "-H", "bash", "-c",
                     "cd %s && timeout 600 %s run -e water_uart -t upload --upload-port %s >> /tmp/fpms-water-reflash.log 2>&1"
                     % (PIO_DIR, PIO, port)])
        elif not water_told:
            say("WATER BOARD still silent after a reflash - needs a person (power-cycle the rover, then rover2 fix guide)")
            fixed.append("water board still silent after reflash - needs a person"); water_told = True
    # --- rosbridge (Cortex's live view)
    rb_bad = None if bridge_up() else (rb_bad or now)
    if rb_bad and now - rb_bad > BRIDGE_S:
        restart("fpms-rosbridge", "rosbridge :%d not answering for %.0f s" % (ROSBRIDGE[1], now - rb_bad)); rb_bad = now
    # --- pose: no fix for minutes while the LiDAR is healthy and nothing runs -> let it place itself again
    pose_bad = None if (pose_ok() or busy or not lidar_ok() or data["pose"] is None) else (pose_bad or now)
    if pose_bad and now - pose_bad > POSE_LOST_S:
        restart("fpms-pose", "no pose fix for %.0f s with a healthy LiDAR - placing itself again" % (now - pose_bad))
        pose_bad = now
    # --- failed units
    for unit in failed_units():
        restart(unit, "unit is in 'failed' state")
    # --- the BOOT CHECK line, once
    if not boot_done and now - t0 >= BOOT_CHECK_S:
        boot_done = True
        head, v, bad = report("BOOT CHECK")
        say(head + " - " + "; ".join(t for _, t in v) + ("; fixed: " + "; ".join(fixed) if fixed else ""))
        try:
            with open(VERDICT_F + ".tmp", "w") as f:
                json.dump({"at": time.strftime("%H:%M:%S"), "head": head, "items": [[ok, t] for ok, t in v],
                           "problems": bad, "fixed": fixed}, f)
            os.replace(VERDICT_F + ".tmp", VERDICT_F)
        except OSError:
            pass
