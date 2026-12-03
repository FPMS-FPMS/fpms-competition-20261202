#!/usr/bin/env python3
"""Serve the Rover 1 dashboard. Dependency-free, stdlib only.

WHY A SEPARATE SERVER, AND WHY IT PROXIES
=========================================
Ported from Rover 2's fpms_brain/dashboard_server.py 2026-10-19.

The page talks to rosbridge (:9090) directly from the browser over a
WebSocket, so this only has to hand over one HTML file. It proxies the one
thing the browser cannot do cleanly on its own, and Rover 2's reason for
proxying is worth repeating because it is the canonical
"dashboard-doesn't-work-but-the-backend-is-fine" bug:

    a browser fetching a different port is a CROSS-ORIGIN request, and a
    plain HTTP server sends no CORS headers, so the fetch fails IN THE BROWSER
    while working perfectly from curl - a confusing failure.

So anything the page needs over HTTP is served from THIS origin. Rover 1 also
has fpms-rover-bridge on :8781; if the page ever needs it, proxy it here
rather than fetching it cross-port.

WHAT CAN MOVE THE ROVER - AND WHAT CANNOT
=========================================
NOTHING HERE CAN. This server has exactly one POST route, /api/plan, and it
runs `~/m3-pursuit M3` WITHOUT --go, which forward-simulates and publishes no
Twist at all.

Starting a mission deliberately does NOT have an HTTP route. It goes through
the ROS service /fpms/svc/run_m3 over rosbridge. That is not stylistic:
Rover 2's own server carries the warning

    "/api/run ... needs confirm=yes so A PREFETCH OR A REFRESH CANNOT START
     ONE, only one run may be live at a time, and /api/run/stop needs no
     confirmation and always works - STOPPING MUST NEVER BE THE HARDER PATH."

A WebSocket service call cannot be triggered by a browser prefetching a link
or by the operator hitting reload, so routing RUN through the service removes
that hazard structurally instead of guarding against it. And STOP is a
published topic, so it stays the easiest path of all.
"""
import json
import os
import subprocess
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PORT = int(os.environ.get("FPMS_DASH_PORT", "8095"))
# realpath, NOT abspath: this is invoked through the ~/dash-server SYMLINK,
# and abspath does not resolve symlinks - it returned /home/ubuntu, so the
# page was looked for next to the LINK instead of next to the file. Third
# symlink trap of 2026-10-19 (pose_fusion.py and lidar_localizer.py are both
# symlinks into the repo too).
HERE = os.path.dirname(os.path.realpath(__file__))
PAGE = os.path.join(HERE, "dashboard.html")
PURSUIT = os.path.expanduser("~/m3-pursuit")

# One dry run at a time. It takes several seconds of scan accumulation, and two
# at once would fight over the same survey.
_plan_lock = threading.Lock()


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt, *a):          # quiet; journald has enough
        pass

    def _send(self, code, body, ctype="application/json"):
        if not isinstance(body, (bytes, bytearray)):
            body = (json.dumps(body) if ctype == "application/json"
                    else str(body)).encode("utf-8")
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
        if p in ("/", "/index.html", "/dashboard", "/dashboard.html"):
            try:
                with open(PAGE, "rb") as f:
                    return self._send(200, f.read(), "text/html; charset=utf-8")
            except OSError as e:
                return self._send(500, "dashboard.html missing: %s" % e,
                                  "text/plain")
        if p == "/api/health":
            return self._send(200, {"ok": True, "port": PORT,
                                    "page": os.path.exists(PAGE)})
        return self._send(404, {"ok": False, "error": "no such route"})

    def do_POST(self):
        p = self.path.split("?")[0].rstrip("/") or "/"
        if p == "/api/plan":
            # DRIVES NOTHING: m3-pursuit without --go forward-simulates and
            # publishes no Twist. See its own banner: "dry-run only - nothing
            # published. pass --go to drive".
            if not _plan_lock.acquire(blocking=False):
                return self._send(409, {"ok": False,
                                        "text": "a dry run is already in progress"})
            try:
                # THE CHILD NEEDS ROS; THIS SERVER DELIBERATELY DOES NOT.
                # Measured 2026-10-19: running `python3 ~/m3-pursuit` straight
                # from this process died with "No module named 'rclpy'",
                # because the unit starts /usr/bin/python3 with no ROS
                # environment at all. Sourcing ROS into the SERVICE would work
                # and would also make a stdlib-only server depend on a ROS
                # install; sourcing it for the CHILD keeps the server
                # dependency-free, which is the property that lets it run when
                # the ROS stack is broken - exactly when an operator most
                # wants a dashboard.
                #
                # -l so the login profile is read the same way every other
                # fpms unit on both rovers does it.
                cmd = ('source /opt/ros/humble/setup.bash; '
                       'source "$HOME/ros2_ws/install/setup.bash" 2>/dev/null; '
                       'exec python3 "%s" M3' % PURSUIT)
                env = dict(os.environ)
                env.setdefault("ROS_DOMAIN_ID", "21")   # Rover 1 = 21, Rover 2 = 20 (2026-10-25)
                env.setdefault("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp")
                env.setdefault("HOME", os.path.expanduser("~"))
                r = subprocess.run(["/bin/bash", "-lc", cmd],
                                   capture_output=True, text=True, timeout=120,
                                   env=env)
                out = (r.stdout or "") + (r.stderr or "")
                # The verdict line is the contract, not the exit code: the
                # dry run exits 0 whether or not a route was found.
                ok = "one fluid motion reaches M3 safely" in out
                return self._send(200, {"ok": ok, "text": out})
            except subprocess.TimeoutExpired:
                return self._send(200, {"ok": False,
                                        "text": "dry run timed out after 120 s"})
            except Exception as e:
                return self._send(200, {"ok": False, "text": "dry run failed: %s" % e})
            finally:
                _plan_lock.release()
        return self._send(404, {"ok": False, "error": "no such route"})


def main():
    srv = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    print("FPMS Rover 1 dashboard on http://0.0.0.0:%d  "
          "(rosbridge expected on :9090)" % PORT, flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
