"""panel_zones - the zone sensor nodes (ESP32-S3 + BME690) reporting to HQ.

Each node joins FPMS_Net and sends one small JSON datagram to this machine,
UDP 192.168.137.1:8790:
    {"node":"ZONE3","mac":"28:84:85:48:1a:9c","zone":3,"alert":true,
     "msg":"ALERT ZONE 3","t":51.3,"rh":8.2,"p":1003.5,"seq":17}
every 3 s while the node is in alert, every 20 s when it is not. The same node
tells Rover 1 (R1ESP) ONCE per alert over ESP-NOW; that path does not come
through here.

The listener binds the FPMS_Net address only, never 0.0.0.0, because this
laptop joins untrusted venue wifi (same reason cortex_core binds 127.0.0.1).
If the hotspot is down at import it keeps retrying in the background.
"""
import json
import os
import socket
import threading
import time

BIND = ("192.168.137.1", 8790)
OFFLINE_S = 65.0            # 3 missed 20 s heartbeats
LOG = os.path.expanduser("~/.local/state/fpms/zones.jsonl")
NAMES = {"28:84:85:48:1a:9c": "ZONE3", "28:84:85:87:01:e8": "ZONE1", "a4:f0:0f:82:97:78": "ZONE2"}      # MAC -> node name, for display

_lock = threading.Lock()
_nodes = {}                 # node -> dict
_events = []                # newest last, capped
_listen = {"ok": False, "error": "starting", "packets": 0, "bad": 0}


def _log(rec):
    try:
        os.makedirs(os.path.dirname(LOG), exist_ok=True)
        with open(LOG, "a") as f:
            f.write(json.dumps(rec) + "\n")
    except OSError:
        pass


def _event(kind, node, text, now):
    ev = {"t": now, "kind": kind, "node": node, "text": text}
    _events.append(ev)
    del _events[:-200]
    _log(ev)


def _handle(data, addr, now):
    try:
        m = json.loads(data.decode("utf-8", "replace"))
        if not isinstance(m, dict):
            raise ValueError("not an object")
    except Exception:
        _listen["bad"] += 1
        return
    node = str(m.get("node") or NAMES.get(str(m.get("mac", "")).lower()) or addr[0])[:24]
    alert = bool(m.get("alert"))
    prev = _nodes.get(node)
    n = {"node": node, "ip": addr[0], "mac": m.get("mac"), "zone": m.get("zone"),
         "alert": alert, "msg": str(m.get("msg", ""))[:80],
         "t": m.get("t"), "rh": m.get("rh"), "p": m.get("p"),
         "trigger": m.get("trigger"), "clear": m.get("clear"),
         "kind": m.get("kind"), "wet": m.get("wet"),
         "dry_pct": m.get("dry_pct"), "clear_pct": m.get("clear_pct"),
         "sensor_err": m.get("sensor_err"), "ao": m.get("ao"), "do": m.get("do"),
         "rover_sent": m.get("rover_sent"), "seq": m.get("seq"),
         "seen": now, "first": prev["first"] if prev else now,
         "packets": (prev["packets"] if prev else 0) + 1,
         "alert_since": (prev.get("alert_since") if prev and prev["alert"] else now) if alert else None}
    _nodes[node] = n
    if prev is None:
        _event("online", node, "%s online from %s" % (node, addr[0]), now)
    if alert and not (prev and prev["alert"]):
        ALERT_EDGE.set()
        what = (("soil %s %%" if n["kind"] == "soil" else "rain plate %s %% wet") % n["wet"]) \
            if n["kind"] in ("soil", "rain") else ("%.1f C" % (n["t"] or 0))
        _event("alert", node, "%s  (%s)" % (n["msg"] or "ALERT", what), now)
    if prev and prev["alert"] and not alert:
        what = (("soil %s %%" if n["kind"] == "soil" else "rain plate %s %% wet") % n["wet"]) \
            if n["kind"] in ("soil", "rain") else ("%.1f C" % (n["t"] or 0))
        _event("clear", node, "%s cleared (%s)" % (node, what), now)


# 2026-12-02 step 1 (operator: "under a second mission starts"): set on every ok -> ALERT edge, so the sensor
# dispatcher (panel_mission ZoneDispatch) wakes at once instead of at its next 1 s poll.
ALERT_EDGE = threading.Event()


def _serve():
    while True:
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            s.bind(BIND)
        except OSError as e:
            with _lock:
                _listen.update(ok=False, error="cannot listen on %s:%d - %s (is FPMS_Net up?)"
                               % (BIND[0], BIND[1], e.strerror or e))
            time.sleep(5)
            continue
        with _lock:
            _listen.update(ok=True, error=None)
        try:
            while True:
                data, addr = s.recvfrom(1024)
                with _lock:
                    _listen["packets"] += 1
                    _handle(data, addr, time.time())
        except OSError as e:
            with _lock:
                _listen.update(ok=False, error=str(e))
            s.close()
            time.sleep(2)


threading.Thread(target=_serve, name="zones-udp", daemon=True).start()


def state():
    now = time.time()
    with _lock:
        nodes = []
        for n in _nodes.values():
            d = dict(n)
            d["age"] = round(now - n["seen"], 1)
            d["online"] = d["age"] < OFFLINE_S
            nodes.append(d)
        for d in nodes:
            if not d["online"] and _nodes[d["node"]].get("_offline_logged") is None:
                _nodes[d["node"]]["_offline_logged"] = now
                _event("offline", d["node"], "%s silent for %.0f s%s" % (
                    d["node"], d["age"], " - its ALERT no longer counts: no rover is sent until it reports again"
                    if d["alert"] else ""), now)            # 2026-12-02 operator "offline = no alert"
            elif d["online"]:
                _nodes[d["node"]].pop("_offline_logged", None)
            d.pop("_offline_logged", None)
        nodes.sort(key=lambda d: (not d["alert"], str(d["zone"] or d["node"])))
        return {"listen": dict(_listen), "bind": "%s:%d" % BIND, "offline_s": OFFLINE_S,
                "now": now, "nodes": nodes, "events": list(_events[-60:])}


def act_clear_log(params):
    with _lock:
        _events.clear()
    return {"ok": True}


def actions():
    return {"clear_log": act_clear_log}
