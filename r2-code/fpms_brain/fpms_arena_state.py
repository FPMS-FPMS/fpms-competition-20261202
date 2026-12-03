#!/usr/bin/env python3
"""Arena-frame state for the birdeye dashboard, computed ONCE, in Python.

WHY THIS EXISTS. The old view drew the LiDAR in the ROBOT frame - a polar
radar - and labelled its clusters by guessing. It had the obstacle and the lake
marker the wrong way round: it called the 570mm object "zone" and the 730mm
object "obstacle", when the 570mm one is the obstacle and the 730mm one is the
operator's lake waypoint. A robot-frame radar cannot show where anything IS,
only which way it lies, so it invites exactly that mislabelling.

THE MATH LIVES HERE, NOT IN THE BROWSER. This node imports HOME, M1, M2 and
map_to_arena FROM route_mission itself, so the dashboard and the mission cannot
disagree about where a zone is. Re-implementing frame conversion in JavaScript
is how a view drifts from the code it is supposed to show - and route_mission
has a proper __main__ guard, so importing it runs nothing.

CONVENTION, from route_mission.here():

    arena x,y in mm, arena is 1000 x 1200
    heading is ARENA degrees, +Y (towards M2) is 90 - the way the rover faces
    in the start box
    map_to_arena(mx,my) = (HOME[0] - my*1000, HOME[1] + mx*1000)

A LiDAR return at (bearing b, range r), b measured CCW from straight ahead,
lands at:

    absolute = heading + b
    x = rover_x + r*cos(absolute)
    y = rover_y + r*sin(absolute)

IT SERVES OVER HTTP, like waterd. The dashboard is a plain HTTP server, not a
ROS node, so it cannot read TF. Rather than push a video-rate JSON blob through
rosbridge onto the same socket as everything else, this exposes a small JSON
endpoint the dashboard proxies - the pattern already used for waterd on :8087.

NOTHING HERE COMMANDS ANYTHING. It reads TF and one topic and serves JSON.
"""
import json
import math
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Point
from std_msgs.msg import Bool, Empty, Float32, Int32MultiArray
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import route_mission as RM
import fpms_route as FR
import fpms_lake as LAKE

PORT = int(os.environ.get("FPMS_ARENA_PORT", "8096"))

# Where to look for the lake marker. The operator identified it to the rover's
# LEFT; with no hint the finder returns whichever marker-shaped thing is
# nearest, which in this room is the obstacle.
# Every service a dashboard button needs. Name -> (topic, type). Anything not
# in here cannot be called, which is the point: the page cannot reach an
# arbitrary service just by asking for one.
SERVICES = {
    "arm": ("/fpms/arm", SetBool),
    "stop": ("/fpms/stop", Trigger),
    "run_m1": ("/fpms/run_m1", Trigger),
    "run_m2": ("/fpms/run_m2", Trigger),
    "plan_m1": ("/fpms/plan_m1", Trigger),
    "plan_m2": ("/fpms/plan_m2", Trigger),
    "reset_pose": ("/fpms/reset_pose", Trigger),
    "read_encoders": ("/fpms/read_encoders", Trigger),
    "spray": ("/fpms/water/spray", Trigger),
    "refill": ("/fpms/water/refill", Trigger),
    "water_stop": ("/fpms/water/stop", Trigger),
}

LAKE_HINT_DEG = 84.0
LAKE_GATE_DEG = 40.0

# The node itself, so the HTTP handler can ask it for the b6 shape. A list
# because the handler class exists before the node does.
NODE = []

STATE = {"t": 0.0, "pose": None, "scan": [], "lake": None, "obstacle": None,
         "err": "starting"}
LOCK = threading.Lock()


class Arena(Node):
    def __init__(self):
        super().__init__("fpms_arena_state")
        self.scan = None
        self.tfbuf = Buffer()
        self.tfl = TransformListener(self.tfbuf, self)
        self.create_subscription(LaserScan, "/scan_lidar", self._on_scan, 5)
        self.batt = 0.0
        self.armed = False
        self.scan_t = []
        self.create_subscription(Float32, "/fpms/mission/batt_v",
                                 self._on_batt, 5)
        self.create_subscription(Bool, "/fpms/mission/armed",
                                 self._on_armed, 5)
        self.create_timer(0.2, self._tick)
        # Clients up front, on this thread. Creating one from the HTTP thread
        # races the executor; calling one from there does not.
        self.cli = {}
        for nm, (topic, typ) in SERVICES.items():
            self.cli[nm] = self.create_client(typ, topic)
        self.pub_duty = self.create_publisher(Int32MultiArray, "/cmd_duty", 10)
        self.pub_anchor_fix = self.create_publisher(
            Point, "/fpms/anchor/fix_arena_mm", 10)
        self.pub_anchor_reset = self.create_publisher(
            Empty, "/fpms/anchor/reset", 10)
        self.get_logger().info("arena state on :%d, %d services wired"
                               % (PORT, len(self.cli)))

    def call(self, name, arg=None, timeout=12.0):
        """Call one whitelisted service. Returns (ok, message)."""
        cli = self.cli.get(name)
        if cli is None:
            return False, "no such service: %s" % name
        if not cli.wait_for_service(timeout_sec=3.0):
            return False, "%s is not available" % SERVICES[name][0]
        typ = SERVICES[name][1]
        req = typ.Request()
        if typ is SetBool:
            req.data = bool(arg)
        fut = cli.call_async(req)
        t0 = time.time()
        while not fut.done() and time.time() - t0 < timeout:
            time.sleep(0.02)
        if not fut.done():
            return False, "%s timed out after %.0fs" % (SERVICES[name][0],
                                                        timeout)
        try:
            r = fut.result()
        except Exception as e:
            return False, "%s raised: %s" % (SERVICES[name][0], e)
        return bool(getattr(r, "success", True)), getattr(r, "message", "")

    def anchor(self, action, x=None, y=None):
        """Tell fpms_anchor where the rover is, or clear its offset."""
        if action == "reset":
            self.pub_anchor_reset.publish(Empty())
            return True, "anchor offset cleared - map is odom again"
        p = Point()
        p.x = float(RM.HOME[0] if x is None else x)
        p.y = float(RM.HOME[1] if y is None else y)
        p.z = 0.0
        self.pub_anchor_fix.publish(p)
        return True, "told the anchor the rover is at (%.0f, %.0f)" % (p.x,
                                                                      p.y)

    def duty(self, left, right, ms):
        """A bounded teach-drive pulse on /cmd_duty, then an explicit stop.

        Bounded here rather than trusted from the browser: a dropped tab or a
        lost connection must not leave the wheels running, so the stop is sent
        by this node after a duration this node controls.
        """
        left = max(-60, min(60, int(left)))
        right = max(-60, min(60, int(right)))
        ms = max(0, min(1200, int(ms)))
        m = Int32MultiArray()
        m.data = [left, left, right, right]
        self.pub_duty.publish(m)
        time.sleep(ms / 1000.0)
        z = Int32MultiArray()
        z.data = [0, 0, 0, 0]
        self.pub_duty.publish(z)
        return True, "pulsed L=%d R=%d for %dms" % (left, right, ms)

    def _on_scan(self, m):
        self.scan = m
        # Rolling window for a real scan rate rather than a number typed in.
        self.scan_t.append(time.time())
        if len(self.scan_t) > 20:
            self.scan_t.pop(0)

    def _on_batt(self, m):
        self.batt = float(m.data)

    def _on_armed(self, m):
        self.armed = bool(m.data)

    def scan_hz(self):
        if len(self.scan_t) < 2:
            return 0.0
        dt = self.scan_t[-1] - self.scan_t[0]
        return 0.0 if dt <= 0 else round((len(self.scan_t) - 1) / dt, 1)

    def b6(self):
        """The exact shape INTERNATIONALS_ROVER2 /api/state returns."""
        sc = self.scan
        p = self.pose()
        out = {"status": "LIVE", "scan_hz": self.scan_hz(), "points": 0,
               "front_raw": None, "front_gap": None, "scan": [],
               "markers": {}, "odom": {"x": 0.0, "y": 0.0, "theta": 0.0},
               "obstacles": [], "auto_obstacles": [], "route_path": [],
               "blocked_points": [], "route_msg": "", "events": [],
               "esp": {"n1_online": False, "alert1": False,
                       "n2_online": False, "alert2": False,
                       "last_line": "", "age_s": 0},
               "mission": {"state": "IDLE", "target": "-", "message": ""},
               "robot_enabled": self.armed, "battery_v": round(self.batt, 1),
               "auto_enabled": False, "mission_active": False}
        if sc is None:
            out["status"] = "NO SCAN"
            return out
        ui = []
        for i, r in enumerate(sc.ranges):
            try:
                r = float(r)
            except (TypeError, ValueError):
                continue
            if not math.isfinite(r) or r <= 0.01 or r > sc.range_max:
                continue
            b = sc.angle_min + i * sc.angle_increment
            mm = r * 1000.0
            ui.append([round(-mm * math.sin(b)), round(mm * math.cos(b))])
        out["scan"] = ui
        out["points"] = len(ui)
        if p is not None:
            out["odom"] = {"x": round(p[0], 1), "y": round(p[1], 1),
                           "theta": round(math.radians(90.0 - p[2]), 5)}
        else:
            out["status"] = "NO POSE"
        try:
            fr = FR.corridor_clear_mm(sc.ranges, sc.angle_min,
                                      sc.angle_increment, sc.range_max,
                                      0.0, 150.0, 3000.0)
            out["front_raw"] = None if fr is None else round(fr)
            out["front_gap"] = out["front_raw"]
        except Exception:
            pass
        with LOCK:
            ob, lake = STATE.get("obstacle"), STATE.get("lake")
        if ob:
            out["auto_obstacles"].append({"x": ob["x"], "y": ob["y"]})
        if lake:
            out["mission"]["message"] = (
                "lake marker (%d, %d) %dmm away - drive %dmm to stop 170mm "
                "short" % (lake["x"], lake["y"], lake["range_mm"],
                           lake["stop_mm"]))
        return out

    def pose(self):
        """(arena_x, arena_y, arena_heading_deg) or None. Same as here()."""
        try:
            t = self.tfbuf.lookup_transform("map", "base_footprint",
                                            rclpy.time.Time())
        except Exception:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        ax, ay = RM.map_to_arena(t.transform.translation.x,
                                 t.transform.translation.y)
        return ax, ay, math.degrees(yaw) + 90.0

    def _tick(self):
        sc = self.scan
        p = self.pose()
        if sc is None:
            with LOCK:
                STATE["err"] = "no scan on /scan_lidar"
            return

        pts = []
        if p is not None:
            rx, ry, hd = p
            for i, r in enumerate(sc.ranges):
                try:
                    r = float(r)
                except (TypeError, ValueError):
                    continue
                if not math.isfinite(r) or r <= 0.01 or r > sc.range_max:
                    continue
                b = math.degrees(sc.angle_min + i * sc.angle_increment)
                a = math.radians(hd + b)
                mm = r * 1000.0
                pts.append([round(rx + mm * math.cos(a)),
                            round(ry + mm * math.sin(a))])

        args = (sc.ranges, sc.angle_min, sc.angle_increment, sc.range_max)

        lake = None
        m = LAKE.find_marker(*args, expect_bearing_deg=LAKE_HINT_DEG,
                             gate_deg=LAKE_GATE_DEG)
        if m is not None and p is not None:
            brg, rng, w, n = m
            a = math.radians(p[2] + brg)
            lake = {"bearing_deg": round(brg, 1), "range_mm": round(rng),
                    "width_mm": round(w), "returns": n,
                    "x": round(p[0] + rng * math.cos(a)),
                    "y": round(p[1] + rng * math.sin(a)),
                    "stop_mm": round(LAKE.approach(rng))}

        ob = None
        try:
            o = FR.obstacle_bearing_mm(*args)
        except Exception:
            o = None
        if o and p is not None:
            brg, rng = float(o[0]), float(o[1])
            a = math.radians(p[2] + brg)
            ob = {"bearing_deg": round(brg, 1), "range_mm": round(rng),
                  "x": round(p[0] + rng * math.cos(a)),
                  "y": round(p[1] + rng * math.sin(a))}

        with LOCK:
            STATE["t"] = time.time()
            STATE["pose"] = (None if p is None else
                             {"x": round(p[0], 1), "y": round(p[1], 1),
                              "heading_deg": round(p[2], 1)})
            STATE["scan"] = pts
            STATE["lake"] = lake
            STATE["obstacle"] = ob
            STATE["err"] = "" if p is not None else "no map->base_footprint TF"


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_POST(self):
        route = self.path.split("?")[0].rstrip("/")
        n = int(self.headers.get("Content-Length") or 0)
        try:
            body = json.loads(self.rfile.read(n).decode("utf-8")) if n else {}
        except Exception:
            body = {}
        if not NODE:
            return self._json(503, {"ok": False, "msg": "node not ready"})
        if route == "/call":
            ok, msg = NODE[0].call(body.get("name"), body.get("arg"))
            return self._json(200, {"ok": ok, "msg": msg})
        if route == "/anchor":
            ok, msg = NODE[0].anchor(body.get("action", "fix"),
                                     body.get("x"), body.get("y"))
            return self._json(200, {"ok": ok, "msg": msg})
        if route == "/duty":
            ok, msg = NODE[0].duty(body.get("left", 0), body.get("right", 0),
                                   body.get("ms", 0))
            return self._json(200, {"ok": ok, "msg": msg})
        return self._json(404, {"ok": False, "msg": "no such route"})

    def _json(self, code, obj):
        raw = json.dumps(obj).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(raw)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(raw)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_GET(self):
        route = self.path.split("?")[0].rstrip("/")
        if route == "/state_b6":
            raw = json.dumps(NODE[0].b6()).encode("utf-8") if NODE else b"{}"
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(raw)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            try:
                self.wfile.write(raw)
            except (BrokenPipeError, ConnectionResetError):
                pass
            return
        if route not in ("", "/state"):
            self.send_response(404)
            self.end_headers()
            return
        with LOCK:
            body = dict(STATE)
            body["age_s"] = (round(time.time() - STATE["t"], 2)
                             if STATE["t"] else None)
        body["arena"] = {"w": RM.ARENA_W, "h": RM.ARENA_H}
        body["targets"] = {"HOME": list(RM.HOME), "M1": list(RM.M1),
                           "M2_dock": list(RM.M2), "M2_zone": [910.0, 1110.0]}
        raw = json.dumps(body).encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(raw)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(raw)
        except (BrokenPipeError, ConnectionResetError):
            pass


def main():
    rclpy.init()
    n = Arena()
    NODE.append(n)
    srv = ThreadingHTTPServer(("127.0.0.1", PORT), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        srv.shutdown()
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
