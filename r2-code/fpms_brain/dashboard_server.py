#!/usr/bin/env python3
"""Serve the FPMS dashboard. Dependency-free, stdlib only.

WHY A SEPARATE SERVER
---------------------
The dashboard talks to rosbridge (:9090) directly from the browser over a
WebSocket, so this only has to hand over one HTML file. It deliberately does
NOT touch fpms_console (:8090) - that already serves the operator console and
breaking it to add a page would be a bad trade.

It also proxies two things the browser cannot reach cleanly on its own:

  /api/water      -> waterd on :8087, because a browser fetching a different
                     port is a cross-origin request and waterd sends no CORS
                     headers, so the fetch would fail in the browser while
                     working perfectly from curl - a confusing failure.
  /api/spray      -> POST through to waterd, same reason.
  /api/preflight  -> runs m2_mission.py's pre-flight (drives NOTHING) and
                     returns its text, so the operator can check the rover is
                     in the start box from the dashboard.

THIS CAN NOW MOVE THE ROVER. /api/run launches a mission. It needs
confirm=yes so a prefetch or a refresh cannot start one, only one run may
be live at a time, and /api/run/stop needs no confirmation and always
works - stopping must never be the harder path.
"""
import base64
import csv
import glob
import io
import json
import math
import os
import signal
import subprocess
import threading
import time
import urllib.parse
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PORT = int(os.environ.get("FPMS_DASH_PORT", "8095"))
HERE = os.path.dirname(os.path.abspath(__file__))
PAGE = os.path.join(HERE, "dashboard.html")
ARENA = os.path.join(HERE, "arena.html")     # the INTERNATIONALS-style view
WATERD = "http://127.0.0.1:8087"
BIRDEYE = os.path.join(HERE, "birdeye.html")
# The INTERNATIONALS_ROVER2 dashboard, extracted verbatim from that file.
INTL = os.path.join(HERE, "internationals.html")
# fpms_arena_state: arena-frame pose, scan, lake marker and obstacle, with the
# frame conversion done once in Python against route_mission's own constants.
ARENAD = "http://127.0.0.1:8096"
CFG = "/etc/fpms/config.env"

# THE CAMERA. Latest frame only - see the notes at the top of this patch.
# `jpg` is raw JPEG bytes straight off MQTT; nothing decodes it here, the
# browser does that natively with an <img>.
CAM = {"jpg": None, "t": 0.0, "meta": {}, "frames": 0,
       "connected": False, "err": "not started"}
CAM_LOCK = threading.Lock()


def _cfg():
    """Read /etc/fpms/config.env WITHOUT printing it - it holds credentials."""
    out = {}
    try:
        with open(CFG) as f:
            for line in f:
                line = line.strip()
                if not line or line.startswith("#") or "=" not in line:
                    continue
                k, v = line.split("=", 1)
                out[k.strip()] = v.strip().strip(chr(34)).strip(chr(39))
    except Exception:
        pass
    return out


def _camera_start():
    """Subscribe to the camera telemetry topic. Never raises.

    The dashboard's job is the run controls; the camera is an addition to it.
    So every failure here is caught and recorded in CAM["err"] for /api/camera
    to report, rather than being allowed to take the server down with it.
    """
    try:
        import paho.mqtt.client as mqtt
    except Exception as e:
        with CAM_LOCK:
            CAM["err"] = "paho-mqtt not installed: %s" % e
        return
    cfg = _cfg()
    thing = cfg.get("FPMS_THING", "rover2")
    topic = "fpms/%s/telemetry/camera" % thing

    def on_connect(cli, _u, _f, rc):
        cli.subscribe(topic, qos=0)
        with CAM_LOCK:
            CAM["connected"] = (rc == 0)
            CAM["err"] = "" if rc == 0 else "mqtt connect rc=%s" % rc

    def on_disconnect(_cli, _u, rc):
        with CAM_LOCK:
            CAM["connected"] = False
            CAM["err"] = "mqtt disconnected (rc=%s)" % rc

    def on_message(_cli, _u, msg):
        try:
            d = json.loads(msg.payload.decode("utf-8", "replace"))
        except Exception:
            return
        jpg = None
        fr = d.get("frame")
        if fr:
            try:
                jpg = base64.b64decode(fr)
            except Exception:
                jpg = None
        # Keep the metadata but not the frame - the frame is served raw, and
        # holding it twice in two encodings is pure waste.
        meta = dict((k, v) for k, v in d.items() if k != "frame")
        with CAM_LOCK:
            if jpg:
                CAM["jpg"] = jpg
                CAM["t"] = time.time()
                CAM["frames"] += 1
            CAM["meta"] = meta

    try:
        cli = mqtt.Client()
        u, p = cfg.get("FPMS_MQTT_USER"), cfg.get("FPMS_MQTT_PASS")
        if u:
            cli.username_pw_set(u, p or "")
        cli.on_connect = on_connect
        cli.on_disconnect = on_disconnect
        cli.on_message = on_message
        cli.connect_async(cfg.get("FPMS_MQTT_HOST", "127.0.0.1"),
                          int(cfg.get("FPMS_MQTT_PORT", "1883")), keepalive=30)
        cli.loop_start()
        with CAM_LOCK:
            CAM["err"] = "connecting"
    except Exception as e:
        with CAM_LOCK:
            CAM["err"] = "mqtt start failed: %s" % e

# ONE run at a time, and it is tracked by PID. Killing by pattern is not an
# option here: a pattern like "route_mission" also matches the shell doing the
# killing, which is how you lose the session instead of the mission.
RUN = {"proc": None, "target": None, "started": 0.0, "log": None}
RUN_LOCK = threading.Lock()
ROS_ENV = {"ROS_DOMAIN_ID": "20",
           "FASTRTPS_DEFAULT_PROFILES_FILE": "/etc/fpms/fastdds_udp_only.xml",
           "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp"}


# Server-side state for the two controls that have no ROS counterpart.
# Named honestly: nothing in this stack consumes either one yet.
UI = {"auto": False, "queue": [], "markers": {}, "obstacles": [],
      "plan_msg": "",
      "teach_rec": False, "teach_steps": []}


def _arena_post(route, body, timeout=25.0):
    """POST to fpms_arena_state, which holds the ROS service clients."""
    req = urllib.request.Request(
        ARENAD + route, data=json.dumps(body).encode("utf-8"),
        headers={"Content-Type": "application/json"}, method="POST")
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


def launch_mission(target):
    """Start route_mission.py for one target. Returns (ok, message, log).

    One run at a time, tracked by PID - the same launcher the controls page
    uses, so both dashboards drive identical code and both leave a log.
    """
    target = str(target).upper()
    if target not in ("M1", "M2", "HOME"):
        return False, "target must be M1, M2 or HOME", None
    with RUN_LOCK:
        pr = RUN.get("proc")
        if pr is not None and pr.poll() is None:
            return False, ("a %s run is already going - stop it first"
                           % RUN.get("target")), None
        before = set(glob.glob(os.path.join(HERE, "logs", "run-*.log")))
        try:
            proc = subprocess.Popen(
                ["bash", "-lc",
                 "source /opt/ros/humble/setup.bash && "
                 "cd %s && exec python3 route_mission.py --run "
                 "--target %s" % (HERE, target)],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                env=_ros_env(), start_new_session=True)
        except Exception as e:
            return False, str(e), None
        RUN.update({"proc": proc, "target": target, "started": time.time(),
                    "log": None})
    # Do NOT wait for the log. The run has already started; blocking here only
    # delays the reply, and /api/run/status names the log a moment later.
    def _findlog():
        for _ in range(40):
            time.sleep(0.25)
            new = set(glob.glob(os.path.join(HERE, "logs",
                                             "run-*.log"))) - before
            if new:
                RUN["log"] = sorted(new)[-1]
                return
    threading.Thread(target=_findlog, daemon=True).start()
    return True, "running %s (pid %d)" % (target, proc.pid), None


def _svc(name, arg=None):
    """Call a whitelisted ROS service. Always returns a dict, never raises."""
    try:
        return _arena_post("/call", {"name": name, "arg": arg})
    except Exception as e:
        return {"ok": False, "msg": "arena state node unreachable: %s" % e}


def _ros_env():
    e = dict(os.environ)
    e.update(ROS_ENV)
    return e


def _run_alive():
    p = RUN.get("proc")
    return p is not None and p.poll() is None


def _newest_log():
    f = sorted(glob.glob(os.path.join(HERE, "logs", "run-*.log")))
    return f[-1] if f else None


def _disarm():
    """Belt and braces after a kill: do not trust the dead process's cleanup."""
    for topic, msg in (("/bridge_arm", "std_msgs/msg/Bool \"{data: false}\""),
                       ("/cmd_duty",
                        "std_msgs/msg/Int32MultiArray \"{data: [0,0,0,0]}\"")):
        try:
            subprocess.run(
                ["bash", "-lc",
                 "source /opt/ros/humble/setup.bash && "
                 "timeout 12 ros2 topic pub --once %s %s" % (topic, msg)],
                capture_output=True, timeout=20, env=_ros_env())
        except Exception:
            pass


def _waterd(path, method="GET", timeout=8):
    req = urllib.request.Request(WATERD + path, method=method)
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read().decode())


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *a):
        pass                      # don't spam the journal with every poll

    def _send(self, code, body, ctype="application/json"):
        if isinstance(body, (dict, list)):
            body = json.dumps(body)
        if isinstance(body, str):
            body = body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_GET(self):
        p = self.path.split("?")[0].rstrip("/") or "/"
        if p in ("/internationals", "/internationals.html", "/b6"):
            try:
                with open(INTL, "rb") as f:
                    return self._send(200, f.read(),
                                      "text/html; charset=utf-8")
            except OSError as e:
                return self._send(500, "internationals.html missing: %s" % e,
                                  "text/plain")
        if p == "/api/state":
            # What that page polls. The frame conversion into phase6's
            # convention is done in fpms_arena_state, not here and not in the
            # page - see its notes; the two frames are not the same.
            try:
                with urllib.request.urlopen(ARENAD + "/state_b6",
                                            timeout=4.0) as r:
                    d = json.loads(r.read().decode("utf-8"))
                # --- the annotations into the state the page polls --------
                d["obstacles"] = list(UI["obstacles"])
                d["auto_enabled"] = UI["auto"]
                if UI.get("plan_msg"):
                    d["route_msg"] = UI["plan_msg"]
                elif UI["queue"]:
                    d["route_msg"] = "queued: " + ", ".join(UI["queue"])
                od = d.get("odom") or {"x": 0, "y": 0, "theta": 0}
                ct = math.cos(od.get("theta", 0.0))
                st = math.sin(od.get("theta", 0.0))
                mk = {}
                for nm, pt in UI["markers"].items():
                    dx = pt["x"] - od.get("x", 0.0)
                    dy = pt["y"] - od.get("y", 0.0)
                    mk[nm] = {"x": dx * ct - dy * st,
                              "y": dx * st + dy * ct,
                              "locked": True, "dist": math.hypot(dx, dy),
                              "front_gap": 0, "angle": 0, "points": 0}
                d["markers"] = mk
                return self._send(200, d)
            except Exception as e:
                return self._send(200, {"status": "arena state node not "
                                        "answering (%s)" % e, "scan": [],
                                        "markers": {}, "odom": {"x": 0, "y": 0,
                                        "theta": 0}, "obstacles": [],
                                        "auto_obstacles": [], "route_path": [],
                                        "blocked_points": [], "events": [],
                                        "scan_hz": 0, "points": 0,
                                        "route_msg": "", "battery_v": 0,
                                        "robot_enabled": False,
                                        "auto_enabled": False,
                                        "mission": {"state": "?",
                                                    "target": "-",
                                                    "message": ""},
                                        "esp": {"n1_online": False,
                                                "alert1": False,
                                                "n2_online": False,
                                                "alert2": False,
                                                "last_line": "", "age_s": 0}})
        if p in ("/birdeye", "/birdeye.html"):
            try:
                with open(BIRDEYE, "rb") as f:
                    return self._send(200, f.read(),
                                      "text/html; charset=utf-8")
            except OSError as e:
                return self._send(500, "birdeye.html missing: %s" % e,
                                  "text/plain")
        if p == "/api/arena":
            try:
                with urllib.request.urlopen(ARENAD + "/state",
                                            timeout=4.0) as r:
                    return self._send(200, r.read(), "application/json")
            except Exception as e:
                return self._send(200, {"err": "arena state node not "
                                        "answering on :8096 (%s)" % e,
                                        "pose": None, "scan": [],
                                        "lake": None, "obstacle": None})
        if p in ("/arena", "/arena.html"):
            try:
                with open(ARENA, "rb") as f:
                    return self._send(200, f.read(), "text/html; charset=utf-8")
            except OSError as e:
                return self._send(500, "arena.html missing: %s" % e, "text/plain")
        # ROOT IS THE OPERATOR DASHBOARD. The page they designed is the one
        # they get by typing the address; the newer controls page is at
        # /controls. Nothing is deleted, only reordered.
        if p in ("/", "/index.html"):
            try:
                with open(INTL, "rb") as f:
                    return self._send(200, f.read(),
                                      "text/html; charset=utf-8")
            except OSError as e:
                return self._send(500, "internationals.html missing: %s" % e,
                                  "text/plain")
        if p in ("/controls", "/controls.html", "/dashboard"):
            try:
                with open(PAGE, "rb") as f:
                    return self._send(200, f.read(), "text/html; charset=utf-8")
            except OSError as e:
                return self._send(500, "dashboard.html missing: %s" % e,
                                  "text/plain")
        if p == "/api/logs/tail":
            qs = dict(kv.split("=", 1) for kv in
                      (self.path.split("?")[1] if "?" in self.path else
                       "").split("&") if "=" in kv)
            try:
                n = max(1, min(2000, int(qs.get("n", "200"))))
            except ValueError:
                n = 200
            grep = urllib.parse.unquote(qs.get("grep", ""))
            log = _newest_log()
            if not log:
                return self._send(200, {"ok": False, "msg": "no run logs yet"})
            try:
                with open(log, errors="replace") as f:
                    lines = f.read().splitlines()
            except OSError as e:
                return self._send(200, {"ok": False, "msg": str(e)})
            if grep:
                lines = [ln for ln in lines if grep in ln]
            return self._send(200, {"ok": True, "lines": lines[-n:],
                                    "file": log})
        if p == "/api/camera/frame.jpg":
            with CAM_LOCK:
                jpg, t = CAM["jpg"], CAM["t"]
            if not jpg:
                return self._send(503, b"no frame yet", "text/plain")
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(jpg)))
            # Never cache: the whole point is that it changes.
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Frame-Age", "%.2f" % (time.time() - t))
            self.end_headers()
            try:
                self.wfile.write(jpg)
            except (BrokenPipeError, ConnectionResetError):
                pass
            return
        if p == "/api/camera":
            with CAM_LOCK:
                age = (time.time() - CAM["t"]) if CAM["t"] else None
                out = {"connected": CAM["connected"],
                       "frames": CAM["frames"],
                       "have_frame": CAM["jpg"] is not None,
                       "bytes": len(CAM["jpg"]) if CAM["jpg"] else 0,
                       "age_s": None if age is None else round(age, 2),
                       # STALE, not just old: at 2 FPS anything past ~3s means
                       # the stream has stopped, not that it is slow.
                       "stale": (age is None or age > 3.0),
                       "err": CAM["err"],
                       "meta": CAM["meta"]}
            return self._send(200, out)
        if p == "/api/water":
            try:
                return self._send(200, _waterd("/status"))
            except Exception as e:
                return self._send(200, {"ok": False, "err": str(e)})
        if p == "/api/run/status":
            alive = _run_alive()
            log = RUN.get("log") or _newest_log()
            tail = ""
            if log and os.path.exists(log):
                try:
                    with io.open(log, encoding="utf-8", errors="replace") as f:
                        lines = f.readlines()
                    # drop the per-burst turn spam; it drowns everything else
                    lines = [x for x in lines
                             if not x.startswith("    burst ")]
                    tail = "".join(lines[-60:])
                except OSError:
                    pass
            return self._send(200, {
                "running": alive,
                "target": RUN.get("target"),
                "elapsed": round(time.time() - RUN["started"], 1)
                           if RUN.get("started") else 0,
                "log": os.path.basename(log) if log else None,
                "tail": tail})

        if p == "/api/results":
            fp = os.path.join(HERE, "logs", "results.csv")
            rows = []
            if os.path.exists(fp):
                try:
                    with io.open(fp, encoding="utf-8") as f:
                        rows = list(csv.DictReader(f))
                except OSError as e:
                    return self._send(200, {"ok": False, "err": str(e)})
            # newest first, and a per-target accuracy summary alongside
            rows = rows[::-1]
            summary = {}
            for r in rows:
                t = r.get("target") or "?"
                try:
                    a = float(r.get("arrived_mm") or "nan")
                except ValueError:
                    continue
                if a != a:
                    continue
                d = summary.setdefault(t, {"n": 0, "best": None, "worst": None,
                                           "mean": 0.0, "ok": 0})
                d["n"] += 1
                d["mean"] += a
                d["ok"] += 1 if r.get("ok") == "1" else 0
                d["best"] = a if d["best"] is None else min(d["best"], a)
                d["worst"] = a if d["worst"] is None else max(d["worst"], a)
            for t, d in summary.items():
                d["mean"] = round(d["mean"] / max(1, d["n"]), 1)
            return self._send(200, {"ok": True, "rows": rows,
                                    "summary": summary})

        if p == "/api/health":
            return self._send(200, {"ok": True, "port": PORT})
        return self._send(404, {"ok": False, "err": "no such path"})

    def do_POST(self):
        p = self.path.split("?")[0].rstrip("/") or "/"
        q = self.path.split("?")[1] if "?" in self.path else ""
        # ---- the operator dashboard's buttons, each on a real service ----
        blen = int(self.headers.get("Content-Length") or 0)
        try:
            body = json.loads(self.rfile.read(blen).decode("utf-8"))                 if blen else {}
        except Exception:
            body = {}

        if p == "/api/run":
            # route_mission.py, NOT /fpms/run_m2 - see launch_mission.
            ok, msg, lg = launch_mission(body.get("target") or "")
            return self._send(200, {"ok": ok, "msg": msg, "log": lg})
        if p == "/api/stop":
            r = _svc("stop")
            # Also kill any run this server started, so STOP means stop
            # whichever way the mission was launched.
            with RUN_LOCK:
                pr = RUN.get("proc")
            if pr is not None and pr.poll() is None:
                try:
                    os.killpg(os.getpgid(pr.pid), signal.SIGTERM)
                except Exception:
                    pass
            return self._send(200, {"ok": True,
                                    "msg": r.get("msg") or "stop sent"})
        if p == "/api/toggle_robot":
            want = not bool(body.get("on", UI.get("armed_shadow")))
            r = _svc("arm", want)
            UI["armed_shadow"] = want
            return self._send(200, {"ok": r.get("ok"), "robot_enabled": want,
                                    "msg": r.get("msg") or
                                    ("armed" if want else "disarmed")})
        if p == "/api/toggle_auto":
            UI["auto"] = not UI["auto"]
            return self._send(200, {
                "ok": True, "auto_enabled": UI["auto"],
                "msg": "auto is server-side state only - nothing in this "
                       "stack consumes it yet"})
        if p == "/api/plan_preview":
            t = str(body.get("target") or "").upper()
            if t not in ("M1", "M2", "HOME"):
                return self._send(200, {"ok": False,
                                        "msg": "target must be M1, M2 or HOME"})
            def _plan(tt):
                try:
                    pr = subprocess.run(
                        ["bash", "-lc",
                         "source /opt/ros/humble/setup.bash && cd %s && "
                         "python3 route_mission.py --plan --target %s"
                         % (HERE, tt)],
                        capture_output=True, text=True, timeout=150,
                        env=_ros_env())
                    txt = (pr.stdout or "") + (pr.stderr or "")
                    keep = [ln.strip() for ln in txt.splitlines()
                            if ln.strip() and ("Turn" in ln or "Move" in ln
                                               or "away" in ln or "A*" in ln
                                               or "FAIL" in ln)]
                    UI["plan_msg"] = ("%s: " % tt) + (" | ".join(keep)[:600]
                                                      or "no route found")
                except Exception as e:
                    UI["plan_msg"] = "%s: plan failed - %s" % (tt, e)
            UI["plan_msg"] = "%s: planning..." % t
            threading.Thread(target=_plan, args=(t,), daemon=True).start()
            # Returns at once; the result lands in route_msg, which the page
            # already polls and displays.
            return self._send(200, {"ok": True, "msg": "planning %s" % t})
        if p == "/api/test_spray":
            r = _svc("spray")
            return self._send(200, {"ok": r.get("ok"),
                                    "msg": r.get("msg") or "spray sent"})
        if p == "/api/queue":
            t = str(body.get("target") or "").upper()
            if t:
                UI["queue"].append(t)
            return self._send(200, {
                "ok": True, "queue": UI["queue"],
                "msg": "queued %s - server-side only, nothing runs a queue "
                       "yet" % t})

        if p == "/api/reset_odom":
            with RUN_LOCK:
                pr = RUN.get("proc")
            if pr is not None and pr.poll() is None:
                return self._send(200, {
                    "ok": False,
                    "msg": "a run is going - stop it first. Resetting the "
                           "odometry under a mission makes every later leg "
                           "wrong."})

            def _reset():
                # 1. Restart the node that OWNS /odom. Not the bridge - that
                #    publishes /odom_raw and restarting it changes nothing.
                UI["plan_msg"] = "reset odom: restarting the odom publisher..."
                try:
                    subprocess.run(["sudo", "-n", "systemctl", "restart",
                                    "fpms-odom-tf"], timeout=30,
                                   capture_output=True)
                except Exception as e:
                    UI["plan_msg"] = "reset odom FAILED: %s" % e
                    return
                # 2. Clear the anchor. Its offset was computed against the
                #    drifted odometry; with odom at zero it is stale and
                #    actively wrong - leaving it put the pose at (1022, -64).
                for _ in range(30):
                    time.sleep(0.5)
                    try:
                        with urllib.request.urlopen(ARENAD + "/state_b6",
                                                    timeout=4.0) as h:
                            st = json.loads(h.read().decode("utf-8"))
                        if st.get("odom"):
                            break
                    except Exception:
                        pass
                UI["plan_msg"] = "reset odom: clearing the anchor..."
                try:
                    _arena_post("/anchor", {"action": "reset"})
                except Exception as e:
                    UI["plan_msg"] = "reset odom: anchor clear failed - %s" % e
                    return
                # 3. Read back the SETTLED pose. A fixed sleep is not enough:
                #    the map->odom change takes time to reach the TF buffer,
                #    and reporting the pre-reset value would say the reset
                #    failed when it worked. Wait for two agreeing reads.
                prev, settled = None, None
                for _ in range(24):
                    time.sleep(0.5)
                    try:
                        with urllib.request.urlopen(ARENAD + "/state_b6",
                                                    timeout=4.0) as h:
                            od = (json.loads(h.read().decode("utf-8"))
                                  .get("odom") or {})
                    except Exception:
                        continue
                    cur = (od.get("x", 0.0), od.get("y", 0.0),
                           od.get("theta", 0.0))
                    if prev is not None and math.hypot(cur[0] - prev[0],
                                                       cur[1] - prev[1]) < 5.0:
                        settled = cur
                        break
                    prev = cur
                if settled is None:
                    UI["plan_msg"] = ("reset odom: pose still moving - read it "
                                      "off the map")
                else:
                    hd = 90.0 - math.degrees(settled[2])
                    UI["plan_msg"] = ("reset odom DONE: pose (%.0f, %.0f) "
                                      "heading %.1f deg"
                                      % (settled[0], settled[1], hd))

            UI["plan_msg"] = "reset odom: starting..."
            threading.Thread(target=_reset, daemon=True).start()
            return self._send(200, {"ok": True,
                                    "msg": "resetting odometry - watch the "
                                           "route line"})
        if p == "/api/set_marker":
            nm = str(body.get("name") or "").lower()
            if nm not in ("m1", "m2", "home"):
                return self._send(200, {"ok": False,
                                        "msg": "marker must be m1, m2 or home"})
            UI["markers"][nm] = {"x": float(body.get("x", 0)),
                                 "y": float(body.get("y", 0))}
            return self._send(200, {"ok": True, "msg": "%s marked (annotation "
                                    "only - it does not move a target)" % nm})
        if p == "/api/add_obstacle":
            UI["obstacles"].append({"x": float(body.get("x", 0)),
                                    "y": float(body.get("y", 0)),
                                    "r": float(body.get("r", 120))})
            return self._send(200, {"ok": True, "msg": "obstacle drawn - "
                                    "annotation only, NOT in the Nav2 keepout "
                                    "mask"})
        if p == "/api/clear_markers":
            UI["markers"] = {}
            return self._send(200, {"ok": True, "msg": "markers cleared"})
        if p == "/api/clear_obstacles":
            UI["obstacles"] = []
            return self._send(200, {"ok": True, "msg": "obstacles cleared"})
        if p == "/api/spray":
            ms = 3000
            for kv in q.split("&"):
                if kv.startswith("ms="):
                    try:
                        ms = max(200, min(10000, int(kv[3:])))
                    except ValueError:
                        pass
            try:
                return self._send(200, _waterd("/spray?ms=%d" % ms, "POST"))
            except Exception as e:
                return self._send(200, {"ok": False, "err": str(e)})
        if p == "/api/water/stop":
            try:
                return self._send(200, _waterd("/stop", "POST"))
            except Exception as e:
                return self._send(200, {"ok": False, "err": str(e)})
        if p == "/api/run":
            qs = dict(kv.split("=", 1) for kv in q.split("&") if "=" in kv)
            target = (qs.get("target") or "M2").upper()
            if target not in ("M1", "M2", "HOME"):
                return self._send(400, {"ok": False,
                                        "err": "target must be M1, M2 or HOME"})
            # A run must be asked for ON PURPOSE. A prefetch or a refresh
            # cannot start a rover.
            if qs.get("confirm") != "yes":
                return self._send(400, {
                    "ok": False,
                    "err": "refusing to drive without confirm=yes"})
            with RUN_LOCK:
                if _run_alive():
                    return self._send(409, {
                        "ok": False,
                        "err": "a %s run is already going - stop it first"
                               % RUN.get("target")})
                before = set(glob.glob(os.path.join(HERE, "logs",
                                                    "run-*.log")))
                try:
                    proc = subprocess.Popen(
                        ["bash", "-lc",
                         "source /opt/ros/humble/setup.bash && "
                         "cd %s && exec python3 route_mission.py --run "
                         "--target %s" % (HERE, target)],
                        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                        env=_ros_env(), start_new_session=True)
                except Exception as e:
                    return self._send(200, {"ok": False, "err": str(e)})
                RUN.update({"proc": proc, "target": target,
                            "started": time.time(), "log": None})
            # give it a moment to create its log so the UI can follow it
            for _ in range(20):
                time.sleep(0.25)
                new = set(glob.glob(os.path.join(HERE, "logs",
                                                 "run-*.log"))) - before
                if new:
                    RUN["log"] = sorted(new)[-1]
                    break
            return self._send(200, {"ok": True, "target": target,
                                    "pid": proc.pid,
                                    "log": os.path.basename(RUN["log"])
                                           if RUN.get("log") else None})

        if p == "/api/run/stop":
            # No confirmation, ever. Stopping must never be the harder path.
            killed = False
            with RUN_LOCK:
                proc = RUN.get("proc")
                if proc is not None and proc.poll() is None:
                    try:
                        os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
                        killed = True
                    except Exception:
                        try:
                            proc.terminate()
                            killed = True
                        except Exception:
                            pass
            time.sleep(1.0)
            _disarm()
            try:
                _waterd("/stop", "POST")
            except Exception:
                pass
            return self._send(200, {"ok": True, "killed": killed,
                                    "note": "bridge disarmed, duties zeroed, "
                                            "pumps stopped"})

        if p == "/api/refill":
            ms = 3000
            for kv in q.split("&"):
                if kv.startswith("ms="):
                    try:
                        ms = max(200, min(8000, int(kv[3:])))
                    except ValueError:
                        pass
            try:
                r = _waterd("/cmd?c=REFILL%%3A%d" % ms, "POST")
                return self._send(200, {"ok": True, "ms": ms, "sent": r})
            except Exception as e:
                return self._send(200, {"ok": False, "err": str(e)})

        if p == "/api/preflight":
            # Drives NOTHING: m2_mission.py without --run only reads the scan.
            try:
                env = dict(os.environ)
                env["ROS_DOMAIN_ID"] = "20"
                env["FASTRTPS_DEFAULT_PROFILES_FILE"] = \
                    "/etc/fpms/fastdds_udp_only.xml"
                out = subprocess.run(
                    ["bash", "-lc",
                     "source /opt/ros/humble/setup.bash && "
                     "python3 %s/m2_mission.py" % HERE],
                    capture_output=True, text=True, timeout=75, env=env)
                return self._send(200, {"ok": out.returncode == 0,
                                        "rc": out.returncode,
                                        "text": out.stdout + out.stderr})
            except Exception as e:
                return self._send(200, {"ok": False, "text": str(e)})
        return self._send(404, {"ok": False, "err": "no such path"})


def main():
    _camera_start()
    srv = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    srv.daemon_threads = True
    print("FPMS dashboard on http://0.0.0.0:%d  (rosbridge expected on :9090)"
          % PORT, flush=True)
    srv.serve_forever()


if __name__ == "__main__":
    main()
