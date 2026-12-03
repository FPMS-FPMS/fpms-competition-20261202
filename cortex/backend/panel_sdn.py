"""panel_sdn - the FPMS field network as a software-defined network, on the REAL hardware.

Operator 2026-10-27: "Please work on SDN. For sensors and rovers. VNF." The full
controller has lived only in the SkyWatch browser simulation; this is the first
part of it that runs against the real zone sensors and rovers (roadmap phase 2 +
4, see SkyWatch /sdn/):

  DISCOVERY   every node and link, measured, every 2 s: zone sensors (their UDP
              heartbeats via panel_zones), Rover 2 and Rover 1 (rosbridge TCP
              probe + round trip), Rover 2's water board (the ESP-NOW receiver),
              the Cloudflare edge (internet).
  CONTROLLER  one flow per (source, traffic class) with a PRIMARY and a BACKUP
              path and their live state, e.g. ZONE1 alarm: UDP to HQ -> dispatch
              -> Rover 2 (primary), ESP-NOW straight to the rover (backup).
  VNF CHAIN   every zone alert passes classify -> quarantine -> rate meter ->
              dispatch -> notify before a rover moves (panel_mission's
              ZoneDispatch calls admit()). Each function has a switch and
              counters. Quarantine and the rate meter START OFF: nothing new can
              block a mission until the operator turns it on (operator
              2026-10-26: no hidden rules).
  SOUTHBOUND  to the sensors: UDP control to the node (port 8791: set report
              period / ping / mute ESP-NOW) - the node firmware answers once the
              control listener is flashed (fpms-sensors); until then every
              command shows "no answer (firmware not flashed)", never "done".

Moves nothing by itself. Never raises into Cortex.
"""
import json
import os
import socket
import subprocess
import sys
import threading
import time
import urllib.request

R2 = ("Rover 2", "192.168.50.105")
R1 = ("Rover 1", "192.168.137.60")
EDGE = "https://fpms-skywatch.aryan0419wadhawan.workers.dev/healthz"
CTRL_PORT = 8791                # node firmware control listener (southbound)
STATE_FILE = os.path.expanduser("~/.local/state/fpms/sdn.json")
CLASSES = ["control", "alarm", "telemetry", "bulk"]      # strict priority, as in the simulation
ZONE_ROVER = {1: "Rover 2", 2: "Rover 2", 3: "Rover 1"}  # who acts on each zone (panel_mission / panel_map)
ZONE_MISSION = {1: "M1", 2: "M2", 3: "M3"}

_lock = threading.Lock()
_topo = {"nodes": [], "links": [], "flows": [], "at": 0.0}
_log = []                      # newest last
_south = {}                    # node -> {"op", "sent", "acked", "reply"}


def _ev(text):
    with _lock:
        _log.append({"t": time.time(), "s": text})
        del _log[:-120]


# ---------------------------------------------------------------- VNF chain
class Chain:
    """classify -> quarantine -> rate meter -> (dispatch) -> (notify). Config persists."""

    def __init__(self):
        self.cfg = {"quarantine_on": False, "quarantine": [], "meter_on": False,
                    "meter_max": 3, "meter_window_s": 600}
        try:
            self.cfg.update(json.load(open(STATE_FILE)))
        except Exception:                           # noqa: BLE001
            pass
        self.counts = {v: {"in": 0, "pass": 0, "drop": 0} for v in
                       ("classify", "quarantine", "meter", "dispatch", "notify")}
        self.hits = {}                              # node -> [times]

    def save(self):
        try:
            os.makedirs(os.path.dirname(STATE_FILE), exist_ok=True)
            with open(STATE_FILE, "w") as f:
                json.dump(self.cfg, f)
        except OSError:
            pass

    def admit(self, node, zone, now=None):
        """Called by panel_mission's ZoneDispatch for every fresh zone alert, before it
        queues a mission. Returns (admit, verdict text). Never raises."""
        now = now or time.time()
        c = self.counts
        c["classify"]["in"] += 1; c["classify"]["pass"] += 1          # zone alert = class "alarm"
        c["quarantine"]["in"] += 1
        if self.cfg["quarantine_on"] and node in self.cfg["quarantine"]:
            c["quarantine"]["drop"] += 1
            _ev("VNF quarantine: %s alert DROPPED (node is quarantined)" % node)
            return False, "%s is quarantined (SDN tab)" % node
        c["quarantine"]["pass"] += 1
        c["meter"]["in"] += 1
        hits = [t for t in self.hits.get(node, []) if now - t < self.cfg["meter_window_s"]]
        if self.cfg["meter_on"] and len(hits) >= self.cfg["meter_max"]:
            self.hits[node] = hits
            c["meter"]["drop"] += 1
            _ev("VNF rate meter: %s alert DROPPED (%d in %d min)" % (node, len(hits), self.cfg["meter_window_s"] // 60))
            return False, "%s over its rate limit (%d per %d min, SDN tab)" % (
                node, self.cfg["meter_max"], self.cfg["meter_window_s"] // 60)
        hits.append(now); self.hits[node] = hits
        c["meter"]["pass"] += 1
        c["dispatch"]["in"] += 1; c["dispatch"]["pass"] += 1
        c["notify"]["in"] += 1; c["notify"]["pass"] += 1
        _ev("VNF chain: %s alert (zone %s, class alarm) admitted -> %s" % (node, zone, ZONE_MISSION.get(zone, "?")))
        return True, "admitted"

    def view(self):
        q = self.cfg
        return [
            {"id": "classify", "name": "Classify", "on": True, "what": "zone alert -> class 'alarm' (above telemetry and bulk)", **self.counts["classify"]},
            {"id": "quarantine", "name": "Quarantine", "on": q["quarantine_on"],
             "what": ("drops alerts from: " + ", ".join(q["quarantine"])) if q["quarantine"] else "no node quarantined", **self.counts["quarantine"]},
            {"id": "meter", "name": "Rate meter", "on": q["meter_on"],
             "what": "max %d alerts per node per %d min" % (q["meter_max"], q["meter_window_s"] // 60), **self.counts["meter"]},
            {"id": "dispatch", "name": "Dispatch", "on": True, "what": "zone 1 -> M1, zone 2 -> M2 (Rover 2); 30 s cooldown", **self.counts["dispatch"]},
            {"id": "notify", "name": "Report + notify", "on": True, "what": "dashboard + email EN/ES (laptop uplink)", **self.counts["notify"]},
        ]


CHAIN = Chain()


def admit(node, zone):
    try:
        return CHAIN.admit(node, zone)
    except Exception as e:                          # noqa: BLE001 - never block dispatch on an SDN bug
        _ev("VNF chain error (admitted anyway): %s" % e)
        return True, "chain error - admitted"


# ---------------------------------------------------------------- discovery
def _tcp_rtt(host, port, timeout=0.8):
    t = time.time()
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return round((time.time() - t) * 1000, 1)
    except OSError:
        return None


def _ping(ip):
    try:
        p = subprocess.run(["ping", "-c", "1", "-W", "1", ip], capture_output=True, text=True, timeout=3)
        if p.returncode == 0:
            m = [w for w in p.stdout.split() if w.startswith("time=")]
            return float(m[0][5:]) if m else 0.0
    except Exception:                               # noqa: BLE001
        pass
    return None


_edge = {"t": 0.0, "ok": None}


def _edge_ok():
    if time.time() - _edge["t"] > 30:
        _edge["t"] = time.time()
        try:
            # Cloudflare answers Python's default user agent with 403 (bot rule) - name ourselves
            req = urllib.request.Request(EDGE, headers={"User-Agent": "fpms-cortex-sdn/1.0"})
            with urllib.request.urlopen(req, timeout=4) as r:
                _edge["ok"] = json.load(r).get("ok") is True
        except Exception:                           # noqa: BLE001
            _edge["ok"] = False
    return _edge["ok"]


def _panel(name):
    m = sys.modules.get("cortex_panel_" + name)
    try:
        return m.state() if m is not None and hasattr(m, "state") else {}
    except Exception:                               # noqa: BLE001
        return {}


def discover():
    now = time.time()
    zones = (_panel("zones").get("nodes") or [])
    lidar = _panel("lidar")
    water = (lidar.get("water") or {})
    nodes = [{"id": "HQ", "kind": "hq", "plane": "control", "up": True, "label": "HQ (Cortex)",
              "detail": "controller + VNF chain"}]
    links = []
    r2_rtt = _tcp_rtt(R2[1], 9090)
    r1_rtt = _tcp_rtt(R1[1], 9090)
    edge = _edge_ok()
    nodes.append({"id": "Rover 2", "kind": "rover", "plane": "data", "up": r2_rtt is not None,
                  "label": "Rover 2", "detail": ("%.0f ms" % r2_rtt) if r2_rtt is not None else "off"})
    nodes.append({"id": "Rover 1", "kind": "rover", "plane": "data", "up": r1_rtt is not None,
                  "label": "Rover 1", "detail": ("%.0f ms" % r1_rtt) if r1_rtt is not None else "off"})
    wb_up = bool(water.get("connected")) and r2_rtt is not None
    nodes.append({"id": "R2 radio", "kind": "radio", "plane": "data", "up": wb_up, "label": "R2 ESP-NOW rx",
                  "detail": "water board (ESP-NOW receiver)"})
    nodes.append({"id": "Edge", "kind": "edge", "plane": "app", "up": bool(edge), "label": "Cloudflare edge",
                  "detail": "dashboard + email" if edge else "unreachable"})
    links.append({"a": "HQ", "b": "Rover 2", "medium": "Wi-Fi FPMS_Net", "up": r2_rtt is not None, "rtt_ms": r2_rtt})
    links.append({"a": "HQ", "b": "Rover 1", "medium": "Wi-Fi FPMS_Net", "up": r1_rtt is not None, "rtt_ms": r1_rtt})
    links.append({"a": "Rover 2", "b": "R2 radio", "medium": "USB serial", "up": wb_up, "rtt_ms": None})
    links.append({"a": "HQ", "b": "Edge", "medium": "internet", "up": bool(edge), "rtt_ms": None})
    for z in zones:
        name = z.get("node")
        up = bool(z.get("online"))
        nodes.append({"id": name, "kind": "sensor", "plane": "data", "up": up, "label": name,
                      "zone": z.get("zone"), "alert": bool(z.get("alert")),
                      "detail": "%s · %s s ago%s" % (z.get("ip"), z.get("age"), " · ALERT" if z.get("alert") else ""),
                      "quarantined": name in CHAIN.cfg["quarantine"] and CHAIN.cfg["quarantine_on"]})
        links.append({"a": name, "b": "HQ", "medium": "UDP 8790 over FPMS_Net", "up": up,
                      "age_s": z.get("age")})
        rover = ZONE_ROVER.get(z.get("zone"))
        if rover:
            tgt = "R2 radio" if rover == "Rover 2" else "Rover 1"
            acked = z.get("rover_sent")
            links.append({"a": name, "b": tgt, "medium": "ESP-NOW (backup)", "up": bool(acked) if acked is not None else None,
                          "note": "last alert acked" if acked else ("not acked" if acked is False else "no alert yet")})
    # ---- controller: one flow per (source, class), primary + backup path
    flows = []
    by = {n["id"]: n for n in nodes}
    for z in zones:
        name, zone = z.get("node"), z.get("zone")
        rover = ZONE_ROVER.get(zone)
        if not rover:
            continue
        prim = bool(z.get("online")) and by.get(rover, {}).get("up")
        tgt = "R2 radio" if rover == "Rover 2" else "Rover 1"
        bk = z.get("rover_sent")
        flows.append({"src": name, "cls": "alarm", "dst": rover,
                      "primary": [name, "HQ", rover], "primary_up": bool(prim),
                      "backup": [name, tgt] + ([rover] if tgt != rover else []),
                      "backup_up": bool(bk) if bk is not None else None,
                      "action": "%s -> %s on %s" % (ZONE_MISSION.get(zone), rover, "VNF chain"),
                      "quarantined": name in CHAIN.cfg["quarantine"] and CHAIN.cfg["quarantine_on"]})
    flows.append({"src": "Rover 2", "cls": "telemetry", "dst": "Edge", "primary": ["Rover 2", "HQ", "Edge"],
                  "primary_up": bool(by["Rover 2"]["up"] and edge), "backup": ["spool on HQ disk"],
                  "backup_up": True, "action": "camera + LiDAR + state 1/s; reports durable"})
    flows.append({"src": "HQ", "cls": "control", "dst": "Rover 2", "primary": ["HQ", "Rover 2"],
                  "primary_up": bool(by["Rover 2"]["up"]), "backup": [], "backup_up": None,
                  "action": "missions, STOP, arm, pumps"})
    with _lock:
        prev = {n["id"]: n["up"] for n in _topo["nodes"]}
        _topo.update({"nodes": nodes, "links": links, "flows": flows, "at": now})
    for n in nodes:                                 # topology changes go in the log (PORT_STATUS)
        if n["id"] in prev and prev[n["id"]] != n["up"]:
            _ev("PORT_STATUS %s %s" % (n["id"], "UP" if n["up"] else "DOWN"))


def _loop():
    while True:
        try:
            discover()
        except Exception as e:                      # noqa: BLE001
            _ev("discovery error: %s" % e)
        time.sleep(2.0)


threading.Thread(target=_loop, name="sdn-discovery", daemon=True).start()
_ev("SDN controller up (VNF chain: quarantine %s, rate meter %s)" % (
    "ON" if CHAIN.cfg["quarantine_on"] else "OFF", "ON" if CHAIN.cfg["meter_on"] else "OFF"))


# ---------------------------------------------------------------- southbound (sensors)
def _southbound(node, op, args):
    nodes = {n["id"]: n for n in _topo["nodes"]}
    z = [x for x in (_panel("zones").get("nodes") or []) if x.get("node") == node]
    if not z or not z[0].get("ip"):
        return {"ok": False, "error": "%s has no known address (not reporting)" % node}
    ip = z[0]["ip"]
    msg = json.dumps({"op": op, **args, "from": "HQ", "id": int(time.time() * 1000) % 100000}).encode()
    reply = None
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.settimeout(1.5)
        try:
            s.bind(("192.168.137.1", 0))            # FPMS_Net only, like the Zones listener
        except OSError:
            pass
        s.sendto(msg, (ip, CTRL_PORT))
        reply = s.recvfrom(512)[0].decode("utf-8", "replace")
    except socket.timeout:
        reply = None
    except OSError as e:
        return {"ok": False, "error": "send failed: %s" % e}
    finally:
        try:
            s.close()
        except Exception:                           # noqa: BLE001
            pass
    _south[node] = {"op": op, "sent": time.time(), "acked": reply is not None, "reply": (reply or "")[:200]}
    _ev("SOUTHBOUND %s -> %s: %s" % (op, node, ("ack " + reply[:80]) if reply else "no answer (node firmware without the control listener - flash it)"))
    del nodes
    return {"ok": reply is not None, "detail": reply or "sent; no answer - the node's firmware does not have the control listener yet (flash it)"}


# ---------------------------------------------------------------- Cortex API
def state():
    with _lock:
        topo = {k: (list(v) if isinstance(v, list) else v) for k, v in _topo.items()}
        log = list(_log[-40:])
    return {**topo, "chain": CHAIN.view(), "cfg": dict(CHAIN.cfg), "log": log,
            "southbound": dict(_south), "classes": CLASSES, "ctrl_port": CTRL_PORT}


def act_vnf(params):
    vid = str(params.get("id", ""))
    on = bool(params.get("on"))
    if vid == "quarantine":
        CHAIN.cfg["quarantine_on"] = on
    elif vid == "meter":
        CHAIN.cfg["meter_on"] = on
        if params.get("max"):
            CHAIN.cfg["meter_max"] = max(1, min(int(params["max"]), 20))
    else:
        return {"ok": False, "error": "only quarantine and the rate meter can be switched"}
    CHAIN.save()
    _ev("VNF %s switched %s by the operator" % (vid, "ON" if on else "OFF"))
    return {"ok": True, "cfg": CHAIN.cfg}


def act_quarantine(params):
    node = str(params.get("node", ""))[:24]
    if not node:
        return {"ok": False, "error": "node required"}
    q = set(CHAIN.cfg["quarantine"])
    if params.get("on", True):
        q.add(node)
    else:
        q.discard(node)
    CHAIN.cfg["quarantine"] = sorted(q)
    CHAIN.save()
    _ev("quarantine list: %s" % (", ".join(CHAIN.cfg["quarantine"]) or "empty"))
    return {"ok": True, "cfg": CHAIN.cfg}


def act_south(params):
    node = str(params.get("node", ""))[:24]
    op = str(params.get("op", "ping"))
    if op not in ("ping", "set_report", "mute_espnow"):
        return {"ok": False, "error": "op must be ping, set_report or mute_espnow"}
    args = {}
    if op == "set_report":
        args["report_s"] = max(3, min(int(params.get("report_s", 20)), 120))
    if op == "mute_espnow":
        args["mute"] = bool(params.get("mute", False))
    return _southbound(node, op, args)


def actions():
    return {"vnf": act_vnf, "quarantine": act_quarantine, "south": act_south}
