#!/usr/bin/env python3
"""
Rebuilt Rover 2 -> SkyWatch uplink (runs on the fpms-pi ground station).

The original fpms-skywatch/agent/r2_uplink.py lived only on the Acer, which we
could not reach. This reconstructs it from (a) the live /r2/state schema the
worker returns and (b) the dashboard's own SSE handler (r2Live) which documents
exactly what a type:"r2" message must contain.

Data sources (all reachable from fpms-pi over FPMS_Net):
  pose     ws://ROVER:9090   topic /fpms/pose/status   (std_msgs/String JSON)
  battery  ws://ROVER:9090   topic /battery            (sensor_msgs/BatteryState)
  scan     ws://ROVER:9090   topic /scan_lidar         (sensor_msgs/LaserScan)
  camera   http://ROVER:8095/api/camera/frame.jpg      (jpeg)
  water    http://ROVER:8088/status                    ({"pct": ...})

It POSTs one type:"r2" message per tick to EDGE/ingest. The worker stores it as
/r2/state and relays it to the live /stream hub. The INGEST_TOKEN envelope the
worker expects is auto-detected on the first successful POST.
"""
import base64, json, os, sys, threading, time, urllib.request, urllib.error

EDGE   = os.environ.get("SKYWATCH_EDGE", "https://fpms-skywatch.aryan0419wadhawan.workers.dev").rstrip("/")
ROVER  = os.environ.get("ROVER2_IP", "192.168.50.105")
TOKEN  = os.environ.get("INGEST_TOKEN", "")
UA     = "fpms-run-recorder/1.0"            # Cloudflare 403s urllib's default UA (error 1010)
TICK   = float(os.environ.get("UPLINK_TICK_S", "1.0"))
CAM_URL   = f"http://{ROVER}:8095/api/camera/frame.jpg"
WATER_URL = f"http://{ROVER}:8088/status"
WS_URL    = f"ws://{ROVER}:9090"

if not TOKEN:
    sys.exit("INGEST_TOKEN not set (export it or use the env file / systemd unit)")

# ---------------------------------------------------------------------------
# rosbridge subscriber: keep only the latest message per topic, in a thread.
# ---------------------------------------------------------------------------
_latest = {"pose": None, "battery": None, "scan": None}
_last_ros = [0.0]            # 2026-12-04: when rosbridge last gave us anything (= Rover 2 is up)
_lock = threading.Lock()

def _ros_loop():
    from websocket import create_connection
    topics = ["/fpms/pose/status", "/battery", "/scan_lidar"]
    while True:
        try:
            ws = create_connection(WS_URL, timeout=8)
            for t in topics:
                # throttle scan a bit; it is the biggest message
                extra = {"throttle_rate": 200} if t != "/scan_lidar" else {"throttle_rate": 500}
                ws.send(json.dumps({"op": "subscribe", "topic": t, "id": "u" + t, **extra}))
            ws.settimeout(10)
            while True:
                m = json.loads(ws.recv())
                if m.get("op") != "publish":
                    continue
                topic, msg = m.get("topic"), m.get("msg")
                with _lock:
                    _last_ros[0] = time.time()
                    if topic == "/fpms/pose/status":
                        _latest["pose"] = msg
                    elif topic == "/battery":
                        _latest["battery"] = msg
                    elif topic == "/scan_lidar":
                        _latest["scan"] = msg
        except Exception as e:
            print(f"[ros] reconnect after: {e!r}", flush=True)
            try: ws.close()
            except Exception: pass
            time.sleep(2)

# ---------------------------------------------------------------------------
# small HTTP helpers (stdlib; UA set so Cloudflare does not 1010 us)
# ---------------------------------------------------------------------------
def _get(url, timeout=4):
    req = urllib.request.Request(url, headers={"User-Agent": UA})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return r.read()

def _get_camera():
    try:
        return base64.b64encode(_get(CAM_URL, 4)).decode()
    except Exception as e:
        print(f"[cam] {e!r}", flush=True); return None

def _get_water():
    try:
        d = json.loads(_get(WATER_URL, 4).decode())
        pct = d.get("pct")
        return round(pct, 1) if isinstance(pct, (int, float)) else None
    except Exception as e:
        print(f"[water] {e!r}", flush=True); return None

# ---------------------------------------------------------------------------
# build the type:"r2" message from the latest data
# ---------------------------------------------------------------------------
def _r2_up():
    return time.time() - _last_ros[0] < 10.0

def build_message():
    now = time.time()
    with _lock:
        pose_raw = _latest["pose"]; batt = _latest["battery"]; scan = _latest["scan"]

    pose = position = None
    if pose_raw:
        try:
            p = json.loads(pose_raw.get("data", "{}"))
            fix = (p.get("fix") or {}).get("ok")
            pose = {"x": p.get("x_mm"), "y": p.get("y_mm"), "h": p.get("h_deg"),
                    "fix": bool(fix), "mode": p.get("mode")}
            position = f"{p.get('x_mm',0):.0f}, {p.get('y_mm',0):.0f} mm  h={p.get('h_deg',0):.0f}°"
        except Exception:
            pass

    battery_v = None
    if batt and isinstance(batt.get("voltage"), (int, float)):
        battery_v = round(batt["voltage"], 1)

    scan_out = None
    if scan and scan.get("ranges"):
        scan_out = {"ranges": scan.get("ranges"),
                    "range_max": scan.get("range_max"),
                    "angle_min": scan.get("angle_min"),
                    "angle_increment": scan.get("angle_increment")}

    msg = {
        "type": "r2",
        "at": now,
        "online": _r2_up(),
        "jpeg": _get_camera() if _r2_up() else None,
        "scan": scan_out,
        "water_pct": _get_water(),
        "battery_v": battery_v,
        "pose": pose,
        "position": position,
        "mission": {"running": False},
        "sensors": {},
    }
    return msg

# ---------------------------------------------------------------------------
# ingest POST with auto-detected token envelope
# ---------------------------------------------------------------------------
def _envelopes(msg):
    """Candidate (body_dict, headers) pairs to try until one is accepted."""
    yield (msg, {"x-skywatch-token": TOKEN})      # 2026-12-04: what the deployed worker checks (index.ts /ingest)
    yield ({**msg, "token": TOKEN}, {})
    yield (msg, {"X-Ingest-Token": TOKEN})
    yield (msg, {"Authorization": "Bearer " + TOKEN})
    yield ({"token": TOKEN, "msg": msg}, {})
    yield ({"token": TOKEN, "data": msg}, {})

_env_idx = [None]   # locked-in envelope index once we find one that works

def _post_once(body, headers):
    data = json.dumps(body).encode()
    h = {"User-Agent": UA, "Content-Type": "application/json", **headers}
    req = urllib.request.Request(EDGE + "/ingest", data=data, headers=h, method="POST")
    with urllib.request.urlopen(req, timeout=8) as r:
        return r.status, r.read(200).decode("utf-8", "replace")

def ingest(msg):
    envs = list(_envelopes(msg))
    order = [_env_idx[0]] if _env_idx[0] is not None else range(len(envs))
    for i in order:
        body, headers = envs[i]
        try:
            status, _ = _post_once(body, headers)
            if 200 <= status < 300:
                if _env_idx[0] is None:
                    _env_idx[0] = i
                    print(f"[ingest] envelope #{i} accepted ({status})", flush=True)
                return True
        except urllib.error.HTTPError as e:
            if _env_idx[0] is not None:   # locked envelope now failing: report and stop early
                print(f"[ingest] locked envelope #{i} -> {e.code}", flush=True)
                return False
        except Exception as e:
            print(f"[ingest] {e!r}", flush=True); return False
    print("[ingest] no envelope accepted (all rejected) — check INGEST_TOKEN", flush=True)
    return False

# ---------------------------------------------------------------------------
def main():
    print(f"[uplink] edge={EDGE} rover={ROVER} tick={TICK}s", flush=True)
    threading.Thread(target=_ros_loop, daemon=True).start()
    ok = fail = 0
    pres = {"next": 0.0, "up": None, "since": time.time()}
    while True:
        t0 = time.time()
        # 2026-12-04: the page's "rover on/off" banner comes from a type:"rover" presence message every 20 s
        # (the old Acer uplink sent it; the rebuilt one did not, so the page said rover off)
        if t0 >= pres["next"]:
            up = _r2_up()
            if up != pres["up"]:
                pres["up"], pres["since"] = up, t0
            ingest({"type": "rover", "rover": "r2", "at": t0, "online": up, "since": pres["since"],
                    "last_seen": _last_ros[0] or None, "ip": ROVER, "every_s": 20})
            pres["next"] = t0 + 20.0
        if ingest(build_message()):
            ok += 1
        else:
            fail += 1
        if (ok + fail) % 15 == 0:
            print(f"[uplink] posted ok={ok} fail={fail}", flush=True)
        dt = TICK - (time.time() - t0)
        if dt > 0:
            time.sleep(dt)

if __name__ == "__main__":
    main()
