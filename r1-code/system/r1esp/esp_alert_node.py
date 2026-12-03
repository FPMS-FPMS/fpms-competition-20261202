#!/usr/bin/env python3
"""Read R1ESP's ESP-NOW alerts off USB serial and publish them.

R1ESP (the ESP32-S3 on Rover 1) receives ESP-NOW frames from the zone sensor
nodes and prints one line per event. This node turns those lines into ROS
topics and a small state file, so both Cortex and anything else can see them.

    /fpms/alert        std_msgs/String   JSON, one message per alert
    /fpms/alert_link   std_msgs/String   JSON link health (beats, MAC, channel)
    ~/.fpms_alert.json                   latest alert + a monotonic counter,
                                         readable over plain ssh without ROS

WATER AND PUMPS (v3, 2026-11-02). R1ESP v3 also drives the two pumps and reads
the tank sensor:

    /fpms/water/raw    std_msgs/String   JSON {t, raw, lo, hi} every 1 s, GPIO 14 (0-65535)
    /fpms/pump/state   std_msgs/String   JSON {pump, on, ms, why} per PUMP line, and refusals
    /fpms/pump/cmd     std_msgs/String   IN: "REFILL <ms>", "SPRAY <ms>" (1-10000), "STOP"
    ~/.fpms_water.json                   the latest reading, for ssh without ROS

GPIO 4 = REFILL, GPIO 5 = SPRAY (measured with the operator watching; Rover 2 is
the other way round). The board caps every run at 10 s and switches it off
itself; this node only validates and forwards, and sends STOP when it exits.

THIS NODE DOES NOT DRIVE. It has no publisher that can move the rover, by
design: the AUTO MODE interlock lives server-side in Cortex
(panel_map.py `_AUTO`), and Cortex is what dispatches a mission. Its own
comment is the reason -- "a button that only greys out its own control is
theatre: anything else calling the backend would still drive." Putting the
dispatch here as well would create a second path that the interlock does not
cover.

Zone mapping is deliberately forgiving: the JSON payload is used when it
parses, and otherwise a regex finds "zone <n>" anywhere in the raw text, so
both {"zone":3,...} and a bare "ZONE 3 ALERT" work.
"""
import json
import os
import re
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

# Stable by-id path: ttyACM numbering can move when devices are replugged.
PORT_GLOB = "/dev/serial/by-id/usb-Espressif*-if00"
FALLBACK = "/dev/ttyACM0"
STATE = os.path.expanduser("~/.fpms_alert.json")

ZONE_TO_MISSION = {1: "M1", 2: "M2", 3: "M3"}
WATER_STATE = os.path.expanduser("~/.fpms_water.json")
PUMPS = ("REFILL", "SPRAY")
PUMP_MAX_MS = 10000          # the board enforces the same cap
BEAT_DEAD_S = 15.0          # 3 missed 5 s beats


def find_port():
    import glob
    hits = sorted(glob.glob(PORT_GLOB))
    return hits[0] if hits else (FALLBACK if os.path.exists(FALLBACK) else None)


def parse_zone(text):
    """Zone number from a payload, JSON first then a plain-text fallback."""
    try:
        d = json.loads(text)
        if isinstance(d, dict) and "zone" in d:
            return int(d["zone"]), d
    except Exception:
        pass
    m = re.search(r"zone\s*([0-9]+)", text, re.I)
    return (int(m.group(1)) if m else None), None


class EspAlert(Node):
    def __init__(self):
        super().__init__("esp_alert_node")
        self.pub = self.create_publisher(String, "/fpms/alert", 10)
        self.pub_link = self.create_publisher(String, "/fpms/alert_link", 10)
        self.pub_water = self.create_publisher(String, "/fpms/water/raw", 10)
        self.pub_pump = self.create_publisher(String, "/fpms/pump/state", 10)
        self.create_subscription(String, "/fpms/pump/cmd", self.on_pump_cmd, 10)
        self.water = None
        self.water_written = 0.0
        self.esp_version = None
        self.ser = None
        self.buf = b""
        self.count = 0
        self.last_beat = 0.0
        self.esp_mac = None
        self.esp_channel = None
        self.create_timer(0.1, self.tick)
        self.create_timer(5.0, self.publish_link)
        self.get_logger().info("esp_alert_node: watching for R1ESP")

    # -- serial ------------------------------------------------------------
    def ensure_open(self):
        if self.ser is not None:
            return True
        port = find_port()
        if not port:
            return False
        try:
            import serial
            self.ser = serial.Serial(port, 115200, timeout=0)
            self.get_logger().info("opened %s" % port)
            return True
        except Exception as e:
            self.get_logger().warning("open %s failed: %s" % (port, e))
            self.ser = None
            return False

    def tick(self):
        if not self.ensure_open():
            return
        try:
            chunk = self.ser.read(4096)
        except Exception as e:
            self.get_logger().warning("read failed, will reopen: %s" % e)
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
            return
        if not chunk:
            return
        self.buf += chunk
        while b"\n" in self.buf:
            line, self.buf = self.buf.split(b"\n", 1)
            self.on_line(line.decode("utf-8", "replace").strip())

    # -- one line from R1ESP ----------------------------------------------
    # NOT named `handle`: rclpy's Node.handle is a property that Node.__init__
    # uses as a context manager, so a method of that name shadows it and the
    # node dies with a bare "AttributeError: __enter__" inside rclpy, which
    # points nowhere near the real cause. Cost a service-install cycle.
    def on_line(self, line):
        if not line:
            return
        if line.startswith("BEAT|"):
            self.last_beat = time.time()
            parts = line.split("|")
            if len(parts) > 2:
                self.esp_mac = parts[2]
            return
        if line.startswith("WATER|"):
            self.on_water(line)
            return
        if line.startswith("PUMP|"):
            self.on_pump(line)
            return
        if line.startswith("OK|"):
            self.get_logger().info("R1ESP: %s" % line)
            return
        if line.startswith("READY|"):
            self.last_beat = time.time()
            for kv in line.split("|"):
                if kv.startswith("mac="):
                    self.esp_mac = kv[4:]
                elif kv.startswith("channel="):
                    self.esp_channel = kv[8:]
                elif kv.startswith("v="):
                    self.esp_version = kv[2:]
            self.get_logger().info("R1ESP up: %s" % line)
            return
        if line.startswith("ERR|"):
            self.get_logger().warning("R1ESP: %s" % line)
            return
        if not line.startswith("ALERT|"):
            self.get_logger().info("R1ESP says: %s" % line)
            return

        parts = line.split("|", 2)
        sender = parts[1] if len(parts) > 2 else "?"
        payload = parts[2] if len(parts) > 2 else ""
        zone, obj = parse_zone(payload)
        self.count += 1
        rec = {
            "n": self.count,
            "at": time.time(),
            "sender": sender,
            "raw": payload,
            "zone": zone,
            "mission": ZONE_TO_MISSION.get(zone),
            "node": (obj or {}).get("node"),
            "temp_c": (obj or {}).get("t"),
        }
        msg = String()
        msg.data = json.dumps(rec)
        self.pub.publish(msg)
        self.get_logger().warning(
            "ALERT #%d from %s zone=%s -> %s | %s"
            % (self.count, sender, zone, rec["mission"], payload[:80]))
        # Written atomically: Cortex reads this over ssh and a half-written
        # file would read as a malformed alert.
        try:
            tmp = STATE + ".tmp"
            with open(tmp, "w") as f:
                json.dump(rec, f)
            os.replace(tmp, STATE)
        except Exception as e:
            self.get_logger().warning("state write failed: %s" % e)

    # -- water + pumps -----------------------------------------------------
    def on_water(self, line):
        rec = {"t": time.time()}
        for kv in line.split("|")[1:]:
            k, _, v = kv.partition("=")
            try:
                rec[k] = int(v)
            except ValueError:
                pass
        if "raw" not in rec:
            return
        self.water = rec
        self.last_beat = time.time()          # a WATER line is a live board too
        m = String()
        m.data = json.dumps(rec)
        self.pub_water.publish(m)
        if time.time() - self.water_written >= 5.0:
            self.water_written = time.time()
            try:
                tmp = WATER_STATE + ".tmp"
                with open(tmp, "w") as f:
                    json.dump(rec, f)
                os.replace(tmp, WATER_STATE)
            except Exception as e:
                self.get_logger().warning("water state write failed: %s" % e)

    def on_pump(self, line):
        p = line.split("|")
        rec = {"t": time.time(), "pump": p[1] if len(p) > 1 else "?",
               "on": len(p) > 2 and p[2] == "ON",
               "ms": int(p[3]) if len(p) > 3 and p[3].isdigit() else None,
               "why": p[4] if len(p) > 4 else None}
        m = String()
        m.data = json.dumps(rec)
        self.pub_pump.publish(m)
        self.get_logger().warning("PUMP %s %s %s ms%s" % (
            rec["pump"], "ON" if rec["on"] else "OFF", rec["ms"],
            (" (%s)" % rec["why"]) if rec["why"] else ""))

    def refuse(self, why):
        self.get_logger().warning("pump command refused: %s" % why)
        m = String()
        m.data = json.dumps({"t": time.time(), "ok": False, "why": why})
        self.pub_pump.publish(m)

    def on_pump_cmd(self, msg):
        p = (msg.data or "").strip().upper().split()
        if p == ["STOP"]:
            out = "STOP"
        elif len(p) == 2 and p[0] in PUMPS and p[1].isdigit() and 1 <= int(p[1]) <= PUMP_MAX_MS:
            out = "PUMP %s %d" % (p[0], int(p[1]))
        elif (len(p) == 4 and p[0] == "SHAKE" and p[1] in PUMPS and p[2].isdigit() and p[3].isdigit()
              and 1 <= int(p[2]) <= 3000 and 5 <= int(p[3]) <= 1000):
            # 2026-11-23 (operator chose "Add SHAKE before the spray"): fw v10's SHAKE - PWM the pump pin, 50 % duty,
            # to shake a stuck rotor loose; M3 sends it right before its spray
            out = "SHAKE %s %d %d" % (p[1], int(p[2]), int(p[3]))
        else:
            return self.refuse("not a pump command: %r (REFILL|SPRAY <1-%d ms> or STOP)"
                               % (msg.data, PUMP_MAX_MS))
        if not self.ensure_open():
            return self.refuse("R1ESP is not connected")
        try:
            # leading newline: ends any half-line left in the ESP's input (its own boot line, echoed back
            # by the tty before the port went raw, swallowed M1's first spray 2026-11-04); blank lines are skipped
            self.ser.write(("\n" + out + "\n").encode())
            self.get_logger().info("-> R1ESP: %s" % out)
        except Exception as e:
            self.refuse("write failed: %s" % e)

    def send_stop(self):
        try:
            if self.ser is not None:
                self.ser.write(b"\nSTOP\n")
        except Exception:
            pass

    # -- link health -------------------------------------------------------
    def publish_link(self):
        age = time.time() - self.last_beat if self.last_beat else None
        rec = {
            "port": find_port(),
            "open": self.ser is not None,
            "mac": self.esp_mac,
            "channel": self.esp_channel,
            "beat_age_s": round(age, 1) if age is not None else None,
            "alive": bool(age is not None and age < BEAT_DEAD_S),
            "alerts": self.count,
            "version": self.esp_version,
            "water_raw": (self.water or {}).get("raw"),
        }
        m = String()
        m.data = json.dumps(rec)
        self.pub_link.publish(m)


def main():
    rclpy.init()
    n = EspAlert()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.send_stop()                 # never leave a pump running behind us
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
