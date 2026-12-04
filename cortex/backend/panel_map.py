"""panel_map - THE arena map. The real photograph, fitted to real dimensions.

The picture is the actual arena, photographed from above and
perspective-corrected onto a 1000 x 1200 mm rectangle at 1 px = 1 mm. Nothing
is drawn or invented: the carpet, the three markers, the obstacles and both
rovers are the real ones, and everything beyond the carpet edge is cropped.

WHAT IS FIXED AND WHAT IS NOT
  FIXED   M3, M1, M2 and the water point. These do not move between runs, so
          they are coordinates.
  LIVE    the rover, from /rover/arena_pose.
  LIVE    the obstacles. They can be put ANYWHERE, so they are never stored as
          coordinates - they are whatever the scanner reports this instant.

MARKER COORDINATES ARE MEASURED OFF THE PHOTOGRAPH, not taken from
geometry.py, and the two disagree:

    marker   measured   geometry.py   diff
    M3       x 170        242.5       -72 mm
    M1       x 513        542.5       -30 mm
    M2       x 868        842.5       +26 mm

The real pitch is ~349 mm, not the designed 300. Two independent signals back
the M3 number: this photograph, and the fact that Rover 1's scanner cannot see
M3 from home because the left obstacle occludes it - which is only possible if
M3 sits left of 242.5.
[[TEAM: is the physical placement wrong, or is geometry.py's pitch wrong?]]
"""

import json
import math
import os
import re
import subprocess
import socket
import threading
import time

ROVER_HOST = "fpms1.local"
ROVER_FALLBACK_IP = "192.168.50.99"   # the new board since 2026-10-21 (.58 was the old one)
ROSBRIDGE_PORT = 9090
SSH_PORT = 22                         # probed to confirm an address is live before a command leaves

# THE NEW CARPET, 2026-10-11: 130 x 195 cm, operator-supplied.
# The previous carpet was 1000 x 1200 mm and everything derived from it -
# the photographed background, the marker coordinates, the Nav2 keepout mask -
# described that one.
ARENA = {"w": 1300.0, "h": 1950.0}

# THE PICTURE IS WIDER THAN THE MAT, ON PURPOSE.
# Cropping to the carpet edge removed M3, M1 and M2 from view: they physically
# sit AT or BEYOND the far edge - a plant centre measures arena y = 1437, well
# past the 1200 mm boundary - so a mat-tight crop hides the very things the map
# exists to show.
#
# The window is the largest one the photograph can actually supply. Measured
# by mapping the photo's own corners into arena space, the available margins
# are left 21, right 117, near 137, FAR 323 mm; this sits just inside that.
# Off-mat pixels are fully TRANSPARENT - the operator does not want the room
# on the dashboard. The markers are drawn from their COORDINATES instead, so
# they remain visible without the wooden floor coming along with them.
# A margin past every edge, so anything sitting at or just beyond the carpet
# boundary is still drawn rather than cropped away.
# THE TOP MARGIN IS 170 mm, NOT 60, SO THE FAR MARKERS HAVE ROOM.
#
# M1 sits at y=1914 and M3 at y=1979 on a 1950-deep mat, so with the old
# y1=2010 they were 96 mm and 31 mm below the top edge of the drawn image.
# Their stars were jammed against the border and the "M1"/"M3" labels, drawn
# 20 px ABOVE each star, fell off the canvas entirely - which is why M1 could
# not be found on the map. The markers were being drawn correctly; there was
# simply nowhere for them to be drawn.
VIEW = {"x0": -60.0, "x1": 1360.0, "y0": -60.0, "y1": 2120.0}

# Measured off the corrected photograph.
# FROM THE PHOTOGRAPH of the 1300 x 1950 carpet, 2026-10-11.
#
# The image was warped onto the carpet at 1 px = 1 mm, so a blob's centroid in
# it IS its arena coordinate. Arena y is measured from the ROVERS' edge.
#
# Cross-checked against the rover's own LiDAR, which measures the row
# independently and found the three spaced 594 and 599 mm (span 1178). The
# photograph gives 570 and 633 (span 1148) - agreeing to within the centroid
# error of a box photographed at an angle.
#
# M3 IS THE LEAST RELIABLE of the three: it sits on the carpet edge and is
# partly cut off in the photograph, so only a sliver of it was measured and its
# centroid is pulled inward. The LiDAR is the better source for that one.
# [[TEAM: M3 overhangs the mat edge - is that intended?]]
# These photograph values are now only the FALLBACK, used when the rover
# cannot be reached. See _zones() below for why.
MARKERS_PHOTO = {"M3": {"x": 74.0, "y": 1896.0},
                 "M1": {"x": 643.0, "y": 1865.0},
                 "M2": {"x": 1142.0, "y": 1476.0}}
MARKERS = dict(MARKERS_PHOTO)

# Both rovers, measured from the same photograph.
# MEASURED FROM THE PHOTOGRAPH - both rovers are visible on the carpet.
# ROVER 1 IS THE BOTTOM-LEFT ONE. These were swapped until 2026-10-11, which
# put the whole arena frame ~875 mm out and made every heading check
# disagree with itself. Rover 1 at (223, 316), Rover 2 at (1098, 346).
# NEW CHASSIS 2026-11-03: a rover's HOME is where its SCANNER stands in its start
# box. Rover 1's new scanner sits 71 mm further back and 37 mm further left in the
# same box (HOME scan fitted to the Oct 25 HOME scan), so (223, 316) -> (186, 245).
# Same numbers as m3_pursuit.py HOME_XY and fpms_pose_r1.py HOME on the rover.
HOMES = {"rover1": {"x": 186.0, "y": 245.0},
         "rover2": {"x": 1098.0, "y": 346.0}}

# WATER sits midway between the two rovers' START BOXES - the operator's own
# definition. The boxes did not move when Rover 1's scanner moved inside its box,
# so the point is fixed at the midpoint of the original homes (223,316)/(1098,346)
# - the same (660.5, 331.0) as WATER_XY in m3_pursuit.py.
WATER = {"x": 660.5, "y": 331.0}

_lock = threading.Lock()
_ip = {"addr": None, "at": 0.0, "ok": False}

# THE MARKERS COME FROM THE ROVER, NOT FROM THE PHOTOGRAPH.
#
# The panel drew M1 at the photo centroid (643, 1865) while every plan it asked
# for was computed against the rover's surveyed zone at (737, 1914) - 105 mm
# apart, M3 144 mm apart. So the dot on screen and the end of the planned path
# were two different places, and a plan to M1 looked like it was going
# somewhere other than the marker drawn on the map.
#
# The photograph was never the better source. Its own notes say M3 "sits on the
# carpet edge and is partly cut off... the LiDAR is the better source for that
# one", and a box photographed at an angle gives a centroid pulled toward the
# camera. ~/.fpms_zones.json is what the rover SURVEYED with its own scanner,
# to 2-4 mm, and - decisively - it is the file the planner and the drive both
# read. Drawing from anything else guarantees the picture disagrees with the
# behaviour.
#
# Cached, because this is called on every state poll and an ssh round trip is
# ~1 s. The zones do not change during a run; the file is only rewritten by a
# deliberate re-survey on the rover.
ZONES_TTL_S = 60.0
_zones = {"at": 0.0, "markers": None, "half": {}, "why": "not read yet"}


def _zones_from_rover(force: bool = False) -> dict:
    """Markers as the ROVER has them, with a photo fallback.

    -> {"markers": {...}, "half": {...}, "source": str, "why": str}
    """
    now = time.time()
    with _lock:
        fresh = (_zones["markers"] is not None
                 and now - _zones["at"] < ZONES_TTL_S)
    if fresh and not force:
        with _lock:
            return {"markers": dict(_zones["markers"]),
                    "half": dict(_zones["half"]),
                    "source": "rover", "why": _zones["why"]}
    try:
        r = subprocess.run(SSH + ["cat ~/.fpms_zones.json"],
                           capture_output=True, text=True, timeout=12)
        raw = (r.stdout or "").strip()
        if not raw:
            raise RuntimeError((r.stderr or "no output").strip()[:120])
        z = json.loads(raw)
        mk, half = {}, {}
        for k in ("M1", "M2", "M3", "WATER"):          # SITES 2026-11-09: a new site may not have every target yet
            v = z.get(k)
            # the file also holds a "_comment" string, so validate shape
            if not (isinstance(v, list) and len(v) >= 2):
                continue
            mk[k] = {"x": float(v[0]), "y": float(v[1])}
            if len(v) >= 3:
                half[k] = float(v[2])
        if not mk:
            raise RuntimeError("no targets in the rover's zones file")
        site = z.get("_site") if isinstance(z.get("_site"), dict) else None
        with _lock:
            _zones.update({"at": now, "markers": mk, "half": half, "site": site,
                           "why": "surveyed zones read from the rover"})
        return {"markers": mk, "half": half, "source": "rover",
                "why": "surveyed zones read from the rover"}
    except Exception as e:
        with _lock:
            stale = _zones["markers"]
            staleh = dict(_zones["half"])
        if stale is not None:
            return {"markers": dict(stale), "half": staleh,
                    "source": "rover-cached",
                    "why": "rover unreachable (%s); using the last zones read"
                           % e}
        return {"markers": dict(MARKERS_PHOTO), "half": {},
                "source": "photo",
                "why": "rover unreachable (%s); falling back to the "
                       "photograph, which is up to 144 mm out" % e}


def _probe(ip, port, timeout=0.6):
    """True if a TCP connection to ip:port completes within timeout."""
    try:
        s = socket.create_connection((ip, port), timeout=timeout)
        s.close()
        return True
    except Exception:
        return False


def _lookup():
    """Find a VERIFIED-reachable rover address and cache it.

    The rover's address is NOT static: fpms1.local comes and goes with mDNS, and
    the board's DHCP lease can hand out a new IP (today it did). Resolving the
    name is not enough - a name can resolve to a stale IP, and a dropped name
    resolves to nothing. So build the candidates in priority order - the mDNS
    result, the last address that actually worked, the fallback - and pick the
    first whose SSH port ANSWERS. That is the stronger handshake: every command
    below leaves through an address we just confirmed is alive, and a changed IP
    self-heals on the next lookup instead of ssh-failing silently.
    """
    cands = []
    try:
        for inf in socket.getaddrinfo(ROVER_HOST, SSH_PORT,
                                      socket.AF_INET, socket.SOCK_STREAM):
            ip = inf[4][0]
            if ip not in cands:
                cands.append(ip)
    except Exception:
        pass
    with _lock:
        last = _ip.get("addr")
    if last and last not in cands:
        cands.append(last)
    if ROVER_FALLBACK_IP not in cands:
        cands.append(ROVER_FALLBACK_IP)
    chosen = next((ip for ip in cands if _probe(ip, SSH_PORT)), None)
    with _lock:
        if chosen:
            _ip.update(addr=chosen, ok=True, at=time.time())
        elif _ip.get("ok") and _ip.get("addr"):
            # KEEP THE LAST GOOD ADDRESS (2026-10-25): one failed lookup while the
            # rover's Wi-Fi was stuck repointed the map at the fallback - then the
            # OLD board's .58 - and the stream stayed dead after the rover was back.
            _ip.update(at=time.time())
        else:
            _ip.update(addr=(cands[0] if cands else ROVER_FALLBACK_IP),
                       ok=False, at=time.time())


def _resolve() -> str:
    """Cached and INSTANT - state() must never block.

    cortex_core times each panel and backs the slow ones off. A blocking DNS
    lookup here measured 13.65 ms and stretched this panel's refresh to
    24.6 seconds against 1.0 for its neighbours, which reads as a dead panel.
    """
    with _lock:
        addr, age = _ip["addr"], time.time() - _ip["at"]
    if addr is None:
        threading.Thread(target=_lookup_bg, daemon=True).start()
        return ROVER_FALLBACK_IP
    if age > 60.0:
        threading.Thread(target=_lookup_bg, daemon=True).start()
    return addr


_LOOKUP_BG = threading.Lock()


def _lookup_bg():
    """_lookup() in the background, one at a time (2026-12-02: with mDNS hanging 5 s per lookup, every state() call
    past the 60 s age started another one)."""
    if not _LOOKUP_BG.acquire(blocking=False):
        return
    try:
        _lookup()
    finally:
        _LOOKUP_BG.release()


def _resolve_now():
    """A BLOCKING, verified resolve - for the instant before a command that MUST
    land (a refill, a mission). _resolve() stays instant for the map panel and
    can hand back a stale cached address; this probes NOW (mDNS -> last good ->
    fallback, on the SSH port) so the command leaves through a confirmed-live
    address instead of ssh-failing on a dropped name or a changed IP. Bounded by
    the probe timeout x a few candidates - ~5 ms when the first one answers.

    2026-12-02 FAST PATH (roadmap step 1, Rover 1 start time): measured on the hub, fpms1.local no longer resolves -
    the mDNS lookup inside _lookup() timed out after 5.0 s EVERY time, so every leg, HOME leg and refill waited 5 s
    here. The last good address that answers the SSH port NOW (the same probe _lookup uses) is used at once; the
    name is refreshed in the background (an IP change still self-heals on that lookup)."""
    with _lock:
        addr, ok = _ip.get("addr"), _ip.get("ok")
    if addr and ok and _probe(addr, SSH_PORT):
        threading.Thread(target=_lookup_bg, daemon=True).start()
        return addr
    _lookup()
    return _resolve()


# PLANNING. The plan is computed ON THE ROVER, by ~/plan_xy.py, over SSH.
#
# PREPROGRAMMED COORDINATES, not marker detection. The zones are fixed
# places in the arena, stored in ~/.fpms_zones.json on the rover. The old
# detector looked for three objects in a row with 300-700 mm gaps, and
# nothing in that rule required them to be ON THE CARPET - with the mat
# cleared it locked onto room furniture and planned 2 m off the field.
#
# plan_xy.py returns its path in ARENA mm, so the panel draws it directly.
#
# Why SSH and not rclpy here: this backend runs on the ground station, outside
# the rover's DDS domain and without its UDP-only FastDDS profile. The browser
# already reaches the rover through rosbridge, but ComputePathToPose is an
# ACTION, and the panels here only ever subscribe to topics. One SSH call per
# button press costs a second or two and keeps the planning where the planner,
# the costmap and the TF tree already live.
#
# PLAN ONLY: plan_to.py has no /cmd_vel publisher anywhere in it.
# Rover 1 is on ROS domain 21 since 2026-10-25 (Rover 2 keeps 20 - sharing one domain
# meant shared /cmd_vel and a DDS flood through the hotspot). Every command below exports 21.
_SSH_KEY = os.path.expanduser("~/.ssh/id_ed25519")


class _SshArgv:
    """ssh argv that RESOLVES THE ROVER LIVE at the moment it is used.

    The call sites all build their command as `SSH + [remote]` (two slice it,
    SSH[:-1] + extra + SSH[-1:]); as a frozen list this baked ubuntu@fpms1.local
    in at import, so the day mDNS dropped the name every button silently
    ssh-failed while Cortex still reported 'started' - the refill that 'said it
    but didn't go'. Rebuilding the argv per use means each command resolves the
    CURRENT address (mDNS -> last good -> fallback, probed live by _lookup) with
    no change to any call site. ConnectTimeout is short so a wrong address fails
    over fast; the host-key checks are relaxed because the IP legitimately
    changes (new DHCP lease, a reflashed board) and a stale known_hosts entry
    must never block the connection on a trusted private AP. ServerAlive is
    deliberately forgiving (~60 s) so a latency blip cannot kill a running refill
    or drive mid-mission."""

    def _argv(self):
        host = _resolve() or ROVER_FALLBACK_IP
        return ["ssh", "-i", _SSH_KEY,
                "-o", "BatchMode=yes",
                "-o", "ConnectTimeout=4",
                "-o", "ServerAliveInterval=10",
                "-o", "ServerAliveCountMax=6",
                "-o", "StrictHostKeyChecking=no",
                "-o", "UserKnownHostsFile=/dev/null",
                "-o", "LogLevel=ERROR",
                "ubuntu@" + host]

    def __add__(self, extra):
        return self._argv() + list(extra)

    def __radd__(self, extra):
        return list(extra) + self._argv()

    def __getitem__(self, i):
        return self._argv()[i]

    def __iter__(self):
        return iter(self._argv())

    def __len__(self):
        return len(self._argv())


SSH = _SshArgv()

# 2026-12-02 ROVER 1 LEG CONNECTION (WORKING R1 request, roadmap step 1 "start in under 1 s"). Every leg opened a fresh
# ssh to Rover 1: measured on the hub 0.43-0.50 s per leg. Through ONE kept-open connection the same command takes
# 0.04-0.05 s. ONLY the legs use it (_run_leg: the mission legs + the refill). STOP, the log/alert tails and every
# other command keep their own fresh ssh, so a broken shared connection can never hold up a STOP.
# Safety: the kept connection has the SAME forgiving keepalive as a direct leg (~60 s of silence before it gives up),
# so a leg on it is no easier to drop than before; it pings every 5 s, so a rebooted Rover 1 is noticed in ~5 s.
# It is never closed while a leg is on it. No connection / a dead one / no socket file -> a plain fresh ssh (as before).
# A leg that fails AT ONCE on it (exit 255, nothing printed, under 3 s) is sent again on a fresh ssh. That is safe: a
# second --go is refused on the rover while one runs (REMOTE_ONE_DRIVE + the warm busy guard).
# OFF SWITCH (no restart): `touch ~/.fpms-r1mux-off` on the hub - read before every leg; the keeper then closes it.
_MUX_DIR = os.environ.get("XDG_RUNTIME_DIR") or "/tmp"
_MUX_OFF = os.path.expanduser("~/.fpms-r1mux-off")
_MUX = {"proc": None, "host": None, "path": None, "users": 0, "bad": False, "t_try": 0.0, "t_start": 0.0, "fails": 0}
_MUX_LOCK = threading.Lock()
MUX_EVERY_S = 2.0


def _mux_path(host):
    return os.path.join(_MUX_DIR, "fpms-r1mux-%s" % host)


def _mux_live_locked():
    """(path, host) of a usable kept connection, else None. Caller holds _MUX_LOCK."""
    p = _MUX["proc"]
    if p is None or p.poll() is not None or _MUX["bad"] or not _MUX["path"] or not os.path.exists(_MUX["path"]):
        return None
    return _MUX["path"], _MUX["host"]


def _leg_ssh_argv():
    """(argv without the remote command, through_the_kept_connection). Counts the leg as a user of it."""
    argv = SSH._argv()
    host = argv[-1].split("@", 1)[-1]
    if os.path.exists(_MUX_OFF):
        return argv, False
    with _MUX_LOCK:
        up = _mux_live_locked()
        if up and up[1] == host:
            _MUX["users"] += 1
            return argv[:-1] + ["-o", "ControlMaster=no", "-o", "ControlPath=" + up[0]] + argv[-1:], True
    return argv, False


def _run_leg(remote, timeout):
    """The drop-in for subprocess.run(SSH + [remote], capture_output=True, text=True, timeout=timeout) for a LEG."""
    argv, muxed = _leg_ssh_argv()
    t = time.time()
    try:
        r = subprocess.run(argv + [remote], capture_output=True, text=True, timeout=timeout)
    finally:
        if muxed:
            with _MUX_LOCK:
                _MUX["users"] -= 1
    if muxed and r.returncode == 255 and not (r.stdout or "").strip() and time.time() - t < 3.0:
        err = ((r.stderr or "").strip().splitlines() or ["no reason given"])[-1]
        _dlog("  (the kept connection to Rover 1 failed at once: %s - sending the leg again on a fresh ssh)" % err[:160])
        with _MUX_LOCK:
            _MUX["bad"] = True                      # no new legs on it; the keeper closes it once it is free
        r = subprocess.run(SSH + [remote], capture_output=True, text=True,
                           timeout=max(5.0, timeout - (time.time() - t)))
    return r


def _mux_kill_locked():
    p = _MUX["proc"]
    if p is not None and p.poll() is None:
        try:
            p.terminate()
            p.wait(timeout=3)
        except Exception:
            try:
                p.kill()
            except Exception:
                pass
    _MUX.update(proc=None, host=None, bad=False)


def _mux_tick(now=None):
    """One keeper step: retire a connection that is bad / for the wrong address / switched off (only when no leg is
    on it), and open one to Rover 1's live address when there is none."""
    now = time.time() if now is None else now
    with _lock:
        addr, ok = _ip.get("addr"), _ip.get("ok")
    want = bool(ok and addr) and not os.path.exists(_MUX_OFF)
    with _MUX_LOCK:
        p = _MUX["proc"]
        alive = p is not None and p.poll() is None
        if p is not None and not alive:              # it ended by itself (Rover 1 rebooted / off / Wi-Fi gone)
            _MUX["fails"] = _MUX["fails"] + 1 if now - _MUX["t_start"] < 10.0 else 0
            _MUX["t_try"] = now + min(60.0, 5.0 * _MUX["fails"])
            _MUX.update(proc=None, host=None, bad=False)
        elif alive and (_MUX["bad"] or not want or _MUX["host"] != addr):
            if _MUX["users"] > 0:
                return "busy"                        # a leg is on it - never cut a running leg
            _mux_kill_locked()
            _MUX["t_try"] = now
            return "retired"
        elif alive:
            return "up"
        if not want or now < _MUX["t_try"]:
            return "wait"
        path = _mux_path(addr)
        try:
            os.unlink(path)                          # a stale socket file would disable the new one
        except FileNotFoundError:
            pass
        except OSError:
            pass
        argv = ["ssh", "-i", _SSH_KEY, "-o", "BatchMode=yes", "-o", "ConnectTimeout=4",
                "-o", "ServerAliveInterval=5", "-o", "ServerAliveCountMax=12",
                "-o", "StrictHostKeyChecking=no", "-o", "UserKnownHostsFile=/dev/null", "-o", "LogLevel=ERROR",
                "-o", "ControlMaster=yes", "-o", "ControlPath=" + path, "-o", "ControlPersist=no",
                "-N", "ubuntu@" + addr]
        try:
            proc = subprocess.Popen(argv, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                                    stderr=subprocess.DEVNULL, close_fds=True, start_new_session=True)
        except Exception:
            _MUX["t_try"] = now + 30.0
            return "failed"
        _MUX.update(proc=proc, host=addr, path=path, bad=False, t_start=now)
        return "opened"


def _mux_keeper():
    """Keeps ONE connection to Rover 1 open for the legs. Started with the alert tap (one Cortex owns it)."""
    last = None
    while True:
        time.sleep(MUX_EVERY_S)
        try:
            st = _mux_tick()
            if st in ("opened", "retired") and st != last:
                _dlog("  (Rover 1 leg connection: %s %s)" % (st, _MUX.get("host") or ""))
            last = st
        except Exception:
            pass
# ~/m1 --json, NOT plan_xy.py. plan_xy asks Nav2 for a full Smac path - an
# ssh round trip with a 120 s timeout, which is why planning felt slow - and
# it returns a planner POLYLINE, which is not the shape the rover drives.
# ~/m1 --json returns the mission's own plan: the lidar-derived turn, then
# one curve into the marker, with the corridor width and the blocker it
# found. Measured at 3.3 s against the planner's 120 s ceiling.
PLAN_CMD = ("source /opt/ros/humble/setup.bash && "
            "source ~/ros2_ws/install/setup.bash && "
            "export ROS_DOMAIN_ID=21 && python3 ~/m1 ")

# M3 IS PLANNED BY THE REAL PLANNER, AND M3 ONLY.
#
# The note above is now out of date for one marker. It says plan_xy returns "a
# planner POLYLINE, which is not the shape the rover drives" - true when it was
# written, and no longer true: ~/route follows that polyline, cut into straight
# segments with a pivot at each corner, and that is how the mission drives.
#
# It matters for M3 because the two planners disagree about whether the route
# is drivable. Measured with an obstacle on the mat, ~/m1's curve to M3 came
# back ok with "clearance -1" and a path_check of "HITS the object at
# (402,858): the path comes 142 mm from its centre and the two bodies need
# 256 mm" - it drew a route through the obstacle. The Nav2 route for the same
# goal goes round it: 57 poses, 1492 mm, 0 reversals, 0 poses off the mat.
#
# M3 is also the marker that needs its goal CHOSEN rather than derived: it sits
# 29 mm beyond the arena's far edge, so standing off along the rover's bearing
# lands 8 mm from the drivable limit. plan_xy picks a point on the arc around
# it instead. ~/m1 knows nothing about that.
#
# M1 and M2 keep ~/m1 --json, which is measured at 3.3 s against this one's
# longer round trip, and their behaviour is deliberately unchanged.
PLAN_XY_CMD = ("source /opt/ros/humble/setup.bash && "
               "source ~/ros2_ws/install/setup.bash && "
               "export ROS_DOMAIN_ID=21 && python3 ~/plan_xy.py ")
PLAN_XY_ZONES = ()   # M3 now plans via the leg route (~/m3-legs --json), not Nav2


def _plan_via_nav2(target):
    """Ask Nav2 for the route, and reshape it into what the panel draws.

    The panel wants `path`, `goal`, `rover` and a few readouts; plan_xy names
    them differently and knows some things ~/m1 does not (why this approach
    bearing was chosen) and not others (what the scanner sees of the marker).
    Only what it genuinely knows is passed on - a missing key draws nothing,
    which is honest, whereas a fabricated one would draw a lie.
    """
    try:
        r = subprocess.run(SSH + [PLAN_XY_CMD + target],
                           capture_output=True, text=True, timeout=200)
    except subprocess.TimeoutExpired:
        return {"ok": False, "target": target,
                "why": "the planner took longer than 200 s"}
    except Exception as e:
        return {"ok": False, "target": target, "why": f"ssh failed: {e}"}
    line = None
    for ln in reversed((r.stdout or "").splitlines()):
        if ln.strip().startswith("{"):
            line = ln.strip()
            break
    if line is None:
        err = (r.stderr or "").strip().splitlines()
        return {"ok": False, "target": target,
                "why": err[-1] if err else "the planner returned nothing"}
    try:
        d = json.loads(line)
    except Exception:
        return {"ok": False, "target": target,
                "why": "could not parse the planner's answer: " + line[:160]}
    if not d.get("ok"):
        return {"ok": False, "target": target,
                "why": d.get("why", "the planner refused"),
                "approach_why": d.get("approach_why")}
    rv = d.get("rover_arena") or [0.0, 0.0]
    gl = d.get("goal_arena") or [0.0, 0.0, 0.0]
    out = {"ok": True, "target": target,
           "rover": [round(rv[0], 1), round(rv[1], 1)],
           "goal": [round(gl[0], 1), round(gl[1], 1)],
           "standoff_mm": round(d.get("standoff_mm", 0)),
           "dist_mm": round(d.get("length_mm", 0)),
           "width_mm": 290,
           "reversals": d.get("reversals", 0),
           "poses_off_mat": d.get("poses_off_mat", 0),
           "path": d.get("path", []),
           "planner": "nav2 SmacPlanner2D"}
    if d.get("approach_why"):
        out["approach_why"] = d["approach_why"]
    if len(gl) > 2:
        out["heading_after"] = round(gl[2], 1)
    return out


def act_plan(params):
    """Ask the rover to plan to a marker. Returns plan_to.py's JSON verbatim."""
    target = str((params or {}).get("target", "M1")).upper()
    if target not in ("M1", "M2", "M3", "HOME"):
        return {"ok": False, "why": f"unknown target {target!r}"}
    if target in PLAN_XY_ZONES:
        return _plan_via_nav2(target)
    try:
        r = subprocess.run(SSH + [(PURSUIT_CMD if target in ("M1", "M3", "HOME") else PLAN_CMD) + target + " --json"],
                           capture_output=True, text=True, timeout=45)
    except subprocess.TimeoutExpired:
        return {"ok": False, "target": target,
                "why": "the rover took longer than 45 s to answer"}
    except Exception as e:
        return {"ok": False, "target": target, "why": f"ssh failed: {e}"}
    out = (r.stdout or "").strip()
    if not out:
        err = (r.stderr or "").strip().splitlines()
        return {"ok": False, "target": target,
                "why": err[-1] if err else "the rover returned nothing"}
    try:
        return json.loads(out.splitlines()[-1])
    except Exception:
        return {"ok": False, "target": target,
                "why": "could not parse the rover's answer: " + out[:160]}


# THE KEEPOUT MASK. Reported by ~/keepout_status.py on the rover, same SSH
# route and same reason as planning: the mask lives where Nav2 lives.
#
# This reports the mask AS GENERATED, together with whether the three parts
# that make a keepout filter work are actually alive. A mask file on disk
# proves nothing - the filter is the mask server, the filter-info server and
# the KeepoutFilter plugin in global_costmap, and any one of them missing
# leaves the planner free to drive off the carpet with no error anywhere.
KEEPOUT_CMD = "python3 ~/keepout_status.py"


def act_keepout(params):
    """Ask the rover about its keepout mask. Returns keepout_status.py's JSON."""
    try:
        r = subprocess.run(SSH + [KEEPOUT_CMD],
                           capture_output=True, text=True, timeout=45)
    except subprocess.TimeoutExpired:
        return {"ok": False, "why": "the rover took longer than 45 s to answer"}
    except Exception as e:
        return {"ok": False, "why": f"ssh failed: {e}"}
    out = (r.stdout or "").strip()
    if not out:
        err = (r.stderr or "").strip().splitlines()
        return {"ok": False, "why": err[-1] if err else "the rover returned nothing"}
    try:
        return json.loads(out.splitlines()[-1])
    except Exception:
        return {"ok": False, "why": "could not parse the rover's answer: " + out[:160]}


# RESET POSE. Declares that the rover is standing at its HOME and re-anchors
# the arena frame on that. Everything downstream hangs off this anchor: the
# keepout mask, every planned goal, and the pose the dashboard draws.
#
# It is NOT just zeroing the odometry. The arena pose comes from slam_toolbox
# through the arena transform, so zeroing odometry would move nothing at all -
# what has to change is the arena->map transform itself. ~/reset_pose.sh
# rebuilds it, restarts Nav2 (the mask server reads its PGM once at startup),
# and odom_node notices the new file by its mtime.
# 2026-11-18: ~/reset_pose.sh is the Nav2/slam_toolbox-era script (old HOME 223,316) - it never reached fpms_pose_r1, the
# pose every mission uses (16:43: a pose learned off HOME at boot refused M3). RESET POSE = "home" to fpms_pose_r1,
# which re-learns the room from where the rover stands. Only when the operator says the rover is ON HOME.
RESET_CMD = ("source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=21 "
             "FASTRTPS_DEFAULT_PROFILES_FILE=/etc/fpms/fastdds-udp-only.xml && "
             "timeout 20 ros2 topic pub -w 1 --once /fpms/pose/reset std_msgs/msg/String '{data: home}' >/dev/null 2>&1 "
             "&& echo '{\"ok\": true, \"detail\": \"pose reset to HOME - fpms_pose_r1 re-learns the room from here\"}' "
             "|| echo '{\"ok\": false, \"why\": \"fpms_pose_r1 did not take the reset (not running?)\"}'")


def act_reset_pose(params):
    """Re-anchor the arena frame on the rover's current position."""
    try:
        r = subprocess.run(SSH + [RESET_CMD],
                           capture_output=True, text=True, timeout=180)
    except subprocess.TimeoutExpired:
        return {"ok": False, "why": "the rover took longer than 180 s"}
    except Exception as e:
        return {"ok": False, "why": f"ssh failed: {e}"}
    out = (r.stdout or "").strip()
    if not out:
        err = (r.stderr or "").strip().splitlines()
        return {"ok": False, "why": err[-1] if err else "the rover returned nothing"}
    try:
        return json.loads(out.splitlines()[-1])
    except Exception:
        return {"ok": False, "why": "could not parse: " + out[:160]}


# SET LOOK (operator 2026-11-04): the operator CARRIES Rover 1 to where it should stop at M1 or M3, nose
# to the marker, and presses SET M1 LOOK / SET M3 LOOK. The depth camera learns what that marker LOOKS
# like from there and the ROVER saves it in ~/.fpms_looks/<zone>/ (scripts/set_look.py, previous look
# kept as <zone>.prev-<stamp>). NOTHING MOVES, so AUTO does not gate it - a running mission does.
# The look is for DOCKING ONLY: the M3 box looks like the obstacle box, so it is never searched for on
# the route. Carried by hand = the pose is wrong afterwards: back to HOME + RESET POSE.
LOOK_CMD = ("source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=21 && "
            "python3 ~/ros2_ws/src/fpms_rover1/scripts/set_look.py ")


# ARM (2026-11-21, operator: "I should be able to control servo arm from Community tab"): Rover 1's water-tube arm on
# S4. Nothing drives, so AUTO does not gate it - a running mission / refill does (they own the arm). Sent over
# rosbridge (instant); ssh + ros2 topic pub if rosbridge is not reachable.
ARM_TOPIC = "/servo_s4"
ARM_MAX_DEG = 110                       # never above 110 (the refill's limit)
ARM_PRESETS = {"down": 0, "rest": 15, "up": 60}   # 0 = lowest (boot / in the water), 15 = turning height, 60 = camera height
_ARM = {"deg": None, "t": 0.0}


def act_arm(params):
    p = params or {}
    if p.get("preset") is not None:
        angle = ARM_PRESETS.get(str(p["preset"]).lower())
        if angle is None:
            return {"ok": False, "why": "preset is down, rest or up"}
    else:
        try:
            angle = int(round(float(p.get("angle"))))
        except Exception:
            return {"ok": False, "why": "give an angle 0-%d or a preset (down / rest / up)" % ARM_MAX_DEG}
    if not 0 <= angle <= ARM_MAX_DEG:
        return {"ok": False, "why": "the arm goes 0-%d (asked %d)" % (ARM_MAX_DEG, angle)}
    st = _DISPATCH.get("state") or "idle"
    if _DISPATCH.get("busy") or not st.startswith("idle"):
        return {"ok": False, "why": "a mission or refill is using the arm (%s) - press STOP first" % st}
    how = "rosbridge"
    try:
        from websockets.sync.client import connect as _ws_connect
        with _ws_connect("ws://%s:%d" % (_resolve(), ROSBRIDGE_PORT), open_timeout=4, close_timeout=1) as ws:
            ws.send(json.dumps({"op": "advertise", "topic": ARM_TOPIC, "type": "std_msgs/msg/Int32"}))
            for _k in range(6):                 # repeated over ~1 s: the first may beat the subscription match
                ws.send(json.dumps({"op": "publish", "topic": ARM_TOPIC, "msg": {"data": angle}}))
                time.sleep(0.18)
            ws.send(json.dumps({"op": "unadvertise", "topic": ARM_TOPIC}))
    except Exception as e:
        how = "ssh (rosbridge: %s)" % str(e)[:60]
        try:
            r = subprocess.run(SSH + ["source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=21 "
                                      "FASTRTPS_DEFAULT_PROFILES_FILE=/etc/fpms/fastdds-udp-only.xml && timeout 10 "
                                      "ros2 topic pub -t 3 -r 3 %s std_msgs/msg/Int32 '{data: %d}' >/dev/null"
                                      % (ARM_TOPIC, angle)], capture_output=True, text=True, timeout=25)
            if r.returncode not in (0, 124):
                return {"ok": False, "why": "could not reach the arm: %s" % ((r.stderr or "").strip()[-120:] or r.returncode)}
        except Exception as e2:
            return {"ok": False, "why": "could not reach the arm: %s" % e2}
    _ARM["deg"], _ARM["t"] = angle, time.time()
    _dlog("ARM: S4 -> %d (%s)" % (angle, how))
    return {"ok": True, "detail": "arm -> %d" % angle, "arm": angle}


def act_set_look(params):
    target = str((params or {}).get("target", "")).upper()
    if target not in ("M1", "M3"):
        return {"ok": False, "why": "SET LOOK is for M1 or M3 only"}
    st = _DISPATCH.get("state") or "idle"
    if _DISPATCH.get("busy") or not st.startswith("idle"):
        return {"ok": False, "why": "a mission is running (%s) - press STOP first" % st}
    dry = bool((params or {}).get("dry"))
    try:
        r = subprocess.run(SSH + [LOOK_CMD + target + (" --dry" if dry else "")],
                           capture_output=True, text=True, timeout=90)
    except subprocess.TimeoutExpired:
        return {"ok": False, "why": "the rover took longer than 90 s"}
    except Exception as e:
        return {"ok": False, "why": f"ssh failed: {e}"}
    lines = [ln for ln in (r.stdout or "").splitlines() if ln.startswith("{")]
    if not lines:
        err = (r.stderr or "").strip().splitlines()
        return {"ok": False, "why": err[-1][:200] if err else "the rover returned nothing"}
    try:
        res = json.loads(lines[-1])
    except Exception:
        return {"ok": False, "why": "could not parse: " + lines[-1][:160]}
    _dlog("SET LOOK %s%s: %s" % (target, " (dry)" if dry else "", res.get("final") or res.get("why")))
    return res


# WATER REFILL (operator 2026-11-04: "must be exactly like water refill on Rover 2"). scripts/water_refill_r1.py
# --go on the rover: Rover 2's sequence mirrored - turn 90 RIGHT, arm S1 all the way up, forward measured by the
# depth camera (nose 100 mm from the bowl), arm down, refill 2 s, back forward+25, face forward, onto HOME, prime
# the spray line 500 ms. AUTO interlock, one mission at a time, the rover's one-drive guard; Cortex STOP reaches it
# (/fpms/stop on the planner's node, which the refill runs on).
REFILL_CMD = ("source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=21 FPMS_ANNOUNCED=1 && "
              "python3 -u ~/ros2_ws/src/fpms_rover1/scripts/water_refill_r1.py --go 2>&1 | tee ~/refill_last_run.log")


# WATER COUNT + AUTO-REFILL (operator 2026-11-05 20:10: "When its full, after 2 sprays it needs to refill"). Rover 1's
# tank sensor reads raw 0 (no signal), so the water is COUNTED: every CONFIRMED spray adds 1; a refill that pumped
# sets it back to 0 (full). At WATER_SPRAYS_PER_TANK - AUTO on, nothing running, nothing queued - Cortex runs the same
# refill as the REFILL button by itself. A refused / failed one waits WATER_RETRY_S, and after WATER_TRIES_MAX in a row
# it stops trying (a person looks; REFILL or the "water_full" action resets it). Kept on disk across restarts.
WATER_SPRAYS_PER_TANK = 2
WATER_RETRY_S = 180.0
WATER_TRIES_MAX = 3
_WCOUNT_F = os.path.expanduser("~/Rover1-Build-20261019/water_count.json")
_WC = {"sprays": 0, "fails": 0, "last_try": 0.0, "status": "counting sprays", "loaded": False, "fresh": False,
       "due_now": False}
# M1 FIRST = REFILL AT ONCE (operator 2026-11-15: "every time after refill and at boot, if it goes to Puerto Rico Ponce
# first, it IMMEDIATELY goes to water refill after (1/2); but if it goes to another zone, like M3, then it waits for
# 2/2"). "fresh" = no spray yet since the last refill / Rover 1 boot; the first spray at M1 makes the refill due now.


def _wc_load():
    if _WC["loaded"]:
        return
    _WC["loaded"] = True
    try:
        d = json.load(open(_WCOUNT_F))
        _WC["sprays"], _WC["fails"] = int(d.get("sprays", 0)), int(d.get("fails", 0))
        _WC["fresh"], _WC["due_now"] = bool(d.get("fresh", False)), bool(d.get("due_now", False))
    except Exception:
        pass


def _wc_save():
    try:
        tmp = _WCOUNT_F + ".tmp"
        with open(tmp, "w") as f:
            json.dump({"sprays": _WC["sprays"], "fails": _WC["fails"], "per_tank": WATER_SPRAYS_PER_TANK,
                       "fresh": bool(_WC.get("fresh")), "due_now": bool(_WC.get("due_now")),
                       "saved": time.strftime("%Y-%m-%d %H:%M:%S")}, f)
        os.replace(tmp, _WCOUNT_F)
    except Exception:
        pass


def _wc_due():
    return _WC["sprays"] >= WATER_SPRAYS_PER_TANK or bool(_WC.get("due_now"))


# 2026-12-02 ~18:12 operator (Rover 1): "it did refill, and it shoudl always spray, even when empty hardcode that".
# HARDCODED: the spray count never holds Rover 1's spray back - every guard below that asks _tank_empty() gets False.
# The count still drives the auto-refill (refill due at 2 of 2 / M1-first). False = the 11-29 dry-tank guard again.
R1_ALWAYS_SPRAY = True


def _tank_empty():
    """The tank is used up - every allotted spray has fired since the last refill. A mission may still DRIVE (operator
    2026-11-29 "run without spray when empty, don't refuse - nothing should deadlock the runs"); it just must not fire
    the pump, which would run dry. REFILL or TANK FULL clears it. 2026-12-02: never True while R1_ALWAYS_SPRAY."""
    if R1_ALWAYS_SPRAY:
        return False
    return _WC.get("sprays", 0) >= WATER_SPRAYS_PER_TANK


def _wc_spray(where):
    _wc_load()
    first = bool(_WC.get("fresh"))
    _WC["sprays"] += 1
    _WC["fresh"] = False
    if first and str(where).upper().startswith("M1"):
        _WC["due_now"] = True
    _wc_save()
    _dlog("  WATER: %d spray(s) since the last refill%s" % (
        _WC["sprays"], " - M1 went FIRST after the refill/boot: REFILL due now (operator rule)" if _WC.get("due_now")
        and _WC["sprays"] < WATER_SPRAYS_PER_TANK else " - REFILL due" if _wc_due() else
        " (refill after %d)" % WATER_SPRAYS_PER_TANK))


# HONEST REFILL VERDICT (2026-11-15, WORKING R2 for CURRENT R1): R1ESP's "pump ON then OFF - confirmed" is the PIN,
# not water (Rover 2 lesson: pin ON + silent pump). The tank sensor (R1ESP WATER line -> ~/.fpms_water.json) decides
# when it works: empty ~714, 70 % ~1446 (gpio21_pulsed cal). Dead sensor (0/0/0 or stale) = the count is reset (the
# operator's rule: a pumped refill = full) but LOUDLY "pump not verified". Working sensor + no rise = NOT full.
REFILL_MIN_RISE_RAW = 150      # ~15 % of the tank on the gpio21_pulsed scale (714 empty -> 1446 at 70 %)
WATER_STALE_S = 30.0           # R1ESP reports every 10 s
_WATER_F = "~/.fpms_water.json"


def _r1_water():
    """Rover 1's last tank reading: (raw, lo, hi, age_s) or None. One quick ssh, read-only."""
    try:
        r = subprocess.run(SSH + ["cat %s" % _WATER_F], capture_output=True, text=True, timeout=8)
        d = json.loads(r.stdout or "{}")
        return int(d.get("raw", -1)), int(d.get("lo", -1)), int(d.get("hi", -1)), time.time() - float(d.get("t", 0))
    except Exception:                                           # noqa: BLE001
        return None


def _water_alive(w):
    return w is not None and w[3] <= WATER_STALE_S and not (w[0] == 0 and w[2] == 0)


def _wc_refill_result(res, before=None, after=None):
    """A refill that PUMPED = the tank is full again - unless a WORKING tank sensor says it did not rise."""
    _wc_load()
    txt = str(res.get("detail") or res.get("why") or "")
    pumped = bool(res.get("ok")) or bool(res.get("pump_confirmed")) or (txt.startswith("refilled") and "NOT confirmed" not in txt)
    _WC["verified"], _WC["unverified"] = None, None
    # OPERATOR 2026-11-15 "Count-only, but warn": a pumped refill ALWAYS resets the count (the 11-13 rule); the tank
    # sensor only decides whether it is VERIFIED - no rise or no reading = a loud "pump not verified", never a block.
    if pumped and _water_alive(before) and _water_alive(after):
        rise = after[0] - before[0]
        if rise < REFILL_MIN_RISE_RAW:
            _WC["verified"] = False
            _WC["unverified"] = "the tank did NOT rise (%d -> %d, %+d raw) - is the refill pump running?" % (
                before[0], after[0], rise)
        else:
            _WC["verified"] = True
            _dlog("WATER: tank rose %d -> %d (%+d raw) - refill VERIFIED" % (before[0], after[0], rise))
    elif pumped:
        _WC["unverified"] = ("no tank reading" if after is None else
                             "the tank sensor reads %d/%d/%d" % (after[0], after[1], after[2]) if after[3] <= WATER_STALE_S
                             else "the tank reading is %.0f s old" % after[3])
    if pumped:
        _WC["sprays"], _WC["fails"], _WC["fresh"], _WC["due_now"] = 0, 0, True, False
        if _WC["unverified"]:
            _WC["status"] = "refilled - PUMP NOT VERIFIED: %s - check the tank" % _WC["unverified"]
            _dlog("WATER: refilled - the count is back to 0 (the count-only rule), but PUMP NOT VERIFIED: %s - "
                  "LOOK at the tank" % _WC["unverified"])
            _say_refill_unverified()
        else:
            _dlog("WATER: refilled - the count is back to 0 (full); M1 first = refill straight after it")
    else:
        _WC["fails"] += 1
    _wc_save()


def _say_refill_unverified():
    """Speaker: "refill done, but I could not verify the water - please check the tank" (clips refill_unverified_en/_es;
    record them like the zone lines - a missing clip is skipped silently by the speaker)."""
    # 2026-11-17 OPERATOR: "remove the message Rover says at the end of water refilling" - NOT spoken any more; the
    # "PUMP NOT VERIFIED" warning stays in the log / dashboard only
    return


READY_CHECK_S = 5.0            # 2026-11-13 operator: "It needs to water refill. It should auto run it when ready."
                               # 2026-11-15 operator: AUTO on -> "it took too much time to run": a person in the turn
                               # failed the check twice and 30 s between checks made it ~80 s. 5 s gap + ~6 s check.
REFILL_PRE_CMD = (
    # JUST BOOTED = NOT READY (2026-11-13 17:02: the auto-refill started 30 s after boot, the rover's clock jumped 19 h
    # mid-refill and the camera capture timed out). Up >= 120 s AND the clock synced (or up >= 300 s without NTP).
    'u=$(cut -d. -f1 /proc/uptime); c=$(timedatectl show -p NTPSynchronized --value 2>/dev/null); '
    'if [ "$u" -lt 120 ] || { [ "$c" != yes ] && [ "$u" -lt 300 ]; }; then '
    'echo "  FAIL Rover 1 just booted ($u s up, clock synced: ${c:-?}) - letting it settle"; exit 0; fi; '
    "source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=21 && "
    "timeout 60 python3 -u ~/ros2_ws/src/fpms_rover1/scripts/water_refill_r1.py 2>&1")


def _refill_ready():
    """(ready?, why): the refill's OWN pre-flight on the rover (nothing moves) - on HOME, pose lock, arm servo, pump
    bridge, depth camera, turn clear, gyro, battery. Rover off / booting / Wi-Fi down = not ready (not a failure)."""
    try:
        r = subprocess.run(SSH + [REFILL_PRE_CMD], capture_output=True, text=True, timeout=75)
    except subprocess.TimeoutExpired:
        return False, "the rover's pre-flight took more than 75 s"
    except Exception as e:                                     # noqa: BLE001
        return False, "ssh failed: %s" % e
    out = (r.stdout or "").splitlines()
    res = next((ln for ln in reversed(out) if ln.startswith("{")), None)
    try:
        if res and json.loads(res).get("ok"):
            return True, "pre-flight passed"
    except Exception:                                          # noqa: BLE001
        pass
    fails = [ln.strip()[5:] for ln in out if ln.strip().startswith("FAIL ")]
    if fails:
        return False, "; ".join(fails)[:160]
    if r.returncode == 255:
        return False, "Rover 1 not reachable (off, booting, or not on FPMS_Net)"
    return False, ((r.stderr or "") + " ".join(out[-2:])).strip()[-160:] or "no answer"


# 2026-12-02 operator "the refill runs AFTER the mission": the zone watch marks a Rover 1 alert that is due to drive
# (_zone_level_watch); while the mark is fresh the AUTO-refill waits, so the mission goes first.
_ZPEND = {"t": 0.0, "zone": None}
ZONE_PEND_S = 8.0                      # 4 zone-watch ticks (ZONE_POLL_S 2 s)


def _zone_first():
    """(True, zone) while a Rover 1 zone alert is due to drive - the auto-refill then waits for it."""
    z = _ZPEND.get("zone")
    return (time.time() - _ZPEND.get("t", 0.0) < ZONE_PEND_S), z


_WATER_KICK = threading.Event()        # 2026-11-17: set when a mission frees the dispatcher -> the refill check runs NOW
REFILL_GRACE_S = 1.0                   # 2026-11-27 operator "refill took too long to start" -> 1.0 (was 3.0); still a brief TANK FULL window
HOME_FRESH_S = 60.0                    # a mission that ended OK on HOME this recently skips the separate readiness check
# 2026-12-03 operator "when rover 1 is near home after M1, it doesn't wait, it immediately goes to water refill" -> "Skip
# the stop at HOME": when the refill comes next, the HOME leg gets --then-refill (no square-up / close-on-HOME) and the
# refill gets --near-home (any heading on HOME; its first turn is ABSOLUTE to the bowl; it ends on HOME facing 90).
SKIP_HOME_STOP = True                  # False = the old way (HOME squares up, then the refill)
NEAR_HOME_FRESH_S = 60.0               # --near-home only for a refill started this soon after such a HOME leg


def _record_trial_later(trial):
    """2026-11-17 operator: "seconds after it's home after M1, it should start water refill". Recording the trial asks the
    rover for its voltage over ssh (~3 s) - it now waits until the refill / next mission is done, off the critical path."""
    time.sleep(1.5)
    t0 = time.time()
    while _DISPATCH["busy"] and time.time() - t0 < 600:
        time.sleep(1.0)
    _record_trial(trial)


def _water_auto():
    """Every 5 s: the 2nd spray since the last refill -> refill by itself (AUTO on, idle, nothing queued)."""
    _wc_load()
    while True:
        _WATER_KICK.wait(5.0)                            # 2026-11-17: woken at once when a mission ends (was a 5 s sleep)
        _WATER_KICK.clear()
        try:
            if _WC.get("manual_pending"):                # 2026-11-17: a manual REFILL queued behind a mission
                with _dlock:
                    go = not _DISPATCH["busy"]
                    if go:
                        _DISPATCH["busy"] = True
                if go:
                    _WC["manual_pending"] = False
                    _dlog("REFILL (queued manual) - the mission is done: refilling now")
                    threading.Thread(target=_refill_run, kwargs={"manual": True}, daemon=True).start()
                continue
            if not _wc_due() or _WC.get("hold"):
                if _WC.get("hold") and _wc_due():
                    _WC["status"] = "refill due - HELD after a voice STOP (a mission, REFILL or TANK FULL clears it)"
                    continue
                _WC["status"] = "%d of %d sprays used%s%s" % (_WC["sprays"], WATER_SPRAYS_PER_TANK,
                                                           " (fresh: M1 first = refill after it)" if _WC.get("fresh") else "",
                                                           " - LAST REFILL NOT VERIFIED: check the tank" if _WC.get("unverified") else "")
                continue
            if _WC["fails"] >= WATER_TRIES_MAX:
                if not _WC["status"].startswith("GAVE UP"):
                    _dlog("AUTO-REFILL: %d tries failed in a row - not trying again (press REFILL, or put it on HOME)"
                          % _WC["fails"])
                _WC["status"] = "GAVE UP after %d failed tries - press REFILL" % _WC["fails"]
                continue
            if not _AUTO["on"]:
                _WC["status"] = "refill due - waiting for AUTO"
                _WC["ready_tries"], _WC["last_check"] = 0, 0.0     # AUTO on -> the first check runs at once
                continue
            if time.time() - _WC["last_try"] < WATER_RETRY_S:
                _WC["status"] = "refill due - last try %.0f s ago" % (time.time() - _WC["last_try"])
                continue
            gap = (READY_CHECK_S, READY_CHECK_S, 15.0, 30.0)[min(_WC.get("ready_tries", 0), 3)]   # not ready: back off
            if time.time() - _WC.get("last_check", 0.0) < gap:
                continue
            zf, zz = _zone_first()
            if zf:                                             # 2026-12-02: the mission first, the refill after it
                _WC["status"] = "refill due - zone %s's alert goes first (the refill runs after the mission)" % zz
                if _WC.get("last_wait_why") != "zone_first":
                    _WC["last_wait_why"] = "zone_first"
                    _dlog("AUTO-REFILL: due, but zone %s is in alert - the mission goes first, the refill after it" % zz)
                continue
            with _dlock:
                if _DISPATCH["busy"]:                          # 2026-11-15: a QUEUED mission waits for a due refill
                    _WC["status"] = "refill due - waiting: %s" % _DISPATCH["state"]
                    continue
                _DISPATCH["busy"] = True                       # no mission starts while the rover is checked
            # WHEN READY (2026-11-13): run the refill's own pre-flight first; not ready = wait and check again in
            # READY_CHECK_S - never counted as a failed refill. The state stays "idle..." (the run recorder and the
            # voice treat anything else as a running mission).
            prev = _DISPATCH["state"]
            _DISPATCH["state"] = "idle - checking Rover 1 is ready for the refill"
            _WC["last_check"] = time.time()
            if time.time() - _WC.get("home_ok_t", 0.0) < HOME_FRESH_S:
                # 2026-11-17: it JUST finished a mission on HOME - the separate readiness run (~5 s) is skipped; the
                # refill runs the same pre-flight itself (4.5 s) before it moves, and refuses to move if anything fails
                _WC["home_ok_t"] = 0.0
                ready, rwhy = True, "just back on HOME from a mission"
            else:
                ready, rwhy = _refill_ready()
            _WC["ready_tries"] = 0 if ready else _WC.get("ready_tries", 0) + 1
            if not ready or not _AUTO["on"]:
                _WC["status"] = "refill due - waiting until Rover 1 is ready: %s" % (rwhy if ready is False else "AUTO off")
                with _dlock:
                    _DISPATCH["state"] = prev if prev.startswith("idle") else "idle"
                    _DISPATCH["busy"] = False
                if _WC.get("last_wait_why") != rwhy:
                    _WC["last_wait_why"] = rwhy
                    _dlog("AUTO-REFILL: due, waiting until Rover 1 is ready - %s" % rwhy)
                continue
            _WC["last_wait_why"] = None
            _dlog("AUTO-REFILL: Rover 1 is READY (refill pre-flight passed)")
            _WC["last_try"] = time.time()
            _dlog("AUTO-REFILL: %d sprays since the last refill (a full tank is %d) - refilling in %.0f s (TANK FULL skips it)"
                  % (_WC["sprays"], WATER_SPRAYS_PER_TANK, REFILL_GRACE_S))
            # D (audit 2026-11-18, operator chose it): announce, then REFILL_GRACE_S in which TANK FULL (button or
            # "rover tank full") / AUTO off / a voice STOP cancels it - 17:25 the refill started the second it was HOME
            try:
                _spk_send("refill_go_en", wait=0.2)
                _spk_send("queue refill_go_es", wait=0.2)
            except Exception:                                  # noqa: BLE001
                pass
            t_g = time.time()
            while time.time() - t_g < REFILL_GRACE_S and _wc_due() and _AUTO["on"] and not _WC.get("hold"):
                _DISPATCH["state"] = "refill in %.0f s - TANK FULL skips it" % max(0.0, REFILL_GRACE_S - (time.time() - t_g))
                time.sleep(0.25)
            if not _wc_due() or not _AUTO["on"] or _WC.get("hold"):
                why = "TANK FULL" if not _wc_due() else ("AUTO off" if not _AUTO["on"] else "a voice STOP")
                _dlog("AUTO-REFILL: cancelled in the %.0f s grace (%s)" % (REFILL_GRACE_S, why))
                _WC["status"] = "auto-refill cancelled (%s)" % why
                if why == "TANK FULL" and time.time() - _WC.get("near_home_t", 0.0) < NEAR_HOME_FRESH_S:
                    # 2026-12-03: the HOME leg skipped its square-up for this refill - square up on HOME now (a voice
                    # STOP / AUTO off moves nothing)
                    _WC["near_home_t"] = 0.0
                    _dlog("AUTO-REFILL: the M1 return skipped the HOME square-up for this refill - squaring up on HOME now")
                    rh = act_drive({"target": "HOME", "_gen": _CANCEL["gen"]})
                    _dlog("  HOME: %s - %s" % ("done" if rh.get("ok") else "NOT done", rh.get("final") or rh.get("why")))
                with _dlock:
                    _DISPATCH["state"] = "idle"
                    _DISPATCH["busy"] = False
                continue
            _WC["status"] = "AUTO-REFILL running"
            threading.Thread(target=_refill_run, kwargs={"announced": True}, daemon=True).start()
        except Exception as e:                                 # noqa: BLE001
            _WC["status"] = "auto-refill error: %s" % e


def act_water_fresh(params):
    """Rover 1 booted (boot-ready calls this, and only it): the count starts at 0 of 2 (OPERATOR 2026-11-16: "it should
    always start 0/2 sprays at boot" - the tank is filled before power-on), and the next mission is the first since
    boot - M1 first = refill after it. (The 11-13 rule still holds everywhere else: a 'tank full' request is ignored.)"""
    _wc_load()
    was = _WC["sprays"]
    _WC["sprays"], _WC["fails"], _WC["last_try"], _WC["last_check"], _WC["due_now"] = 0, 0, 0.0, 0.0, False
    _WC["fresh"], _WC["hold"] = True, False                 # audit C: a boot never keeps a voice-STOP hold
    _wc_save()
    _dlog("WATER: Rover 1 booted - the count starts at 0 of %d (was %d); fresh: if M1 goes first, the refill runs "
          "straight after it" % (WATER_SPRAYS_PER_TANK, was))
    return {"ok": True, "fresh": True, "sprays": 0, "was": was}


def act_water_due(params):
    """The operator says the tank needs water: the refill is due now (it runs by itself when Rover 1 is ready)."""
    _wc_load()
    _WC["sprays"], _WC["fails"], _WC["last_try"], _WC["last_check"] = WATER_SPRAYS_PER_TANK, 0, 0.0, 0.0
    _wc_save()
    _dlog("WATER: operator says it needs water - refill DUE (runs by itself when Rover 1 is ready)")
    return {"ok": True, "sprays": _WC["sprays"], "detail": "refill due - it runs by itself once Rover 1 is ready"}


def act_water_full(params):
    """TANK FULL - THE OPERATOR filled the tank by hand (button / voice "rover tank full"; chosen 2026-11-16, needed
    2026-11-18 17:26: "make sure it doesn't water refill, I refilled it" while an auto-refill was due). The count goes to
    0 of 2 and no boot "M1 first" refill is pending. (The 11-13 rule still holds for the tank SENSOR: a reading of 'full'
    never resets the count - only this explicit operator action or a refill that pumped does.)"""
    _wc_load()
    was = _WC["sprays"]
    _WC["sprays"], _WC["fails"], _WC["last_try"], _WC["last_check"], _WC["due_now"] = 0, 0, 0.0, 0.0, False
    _WC["fresh"], _WC["unverified"], _WC["manual_pending"], _WC["hold"] = False, False, False, False
    _wc_save()
    _dlog("WATER: TANK FULL by the operator - the count is 0 of %d (was %d); no refill until %d more sprays"
          % (WATER_SPRAYS_PER_TANK, was, WATER_SPRAYS_PER_TANK))
    return {"ok": True, "detail": "tank full - 0 of %d sprays used (was %d)" % (WATER_SPRAYS_PER_TANK, was), "was": was}


def _refill_run(manual=False, announced=False):
    try:
        _DISPATCH["state"] = "refilling (Rover 2's sequence)"
        _resolve_now()   # confirm the rover's address is LIVE before we commit to the refill
        # OPERATOR 2026-11-12: "My pumps are empty, I'm going to water refill" - said the MOMENT it starts (it was 6 s
        # late, after the rover's pre-flight); it keeps talking while it moves. Button, voice and auto-refill all come here.
        try:
            if not announced:                              # an auto-refill said it at the start of its grace (audit D)
                _spk_send("refill_go_en", wait=0.2)
                _spk_send("queue refill_go_es", wait=0.2)
        except Exception:
            pass
        # Rover 2's rule (operator 2026-11-15 "Rover 2's: 4 s / 2 s"): a refill started by hand / voice pumps 4 s,
        # the auto-refill 2 s - the rover reads FPMS_REFILL_MANUAL as Rover 2's water_refill.py does
        near = (not manual) and time.time() - _WC.get("near_home_t", 0.0) < NEAR_HOME_FRESH_S
        _WC["near_home_t"] = 0.0                      # 2026-12-03: one refill per no-square-up HOME leg
        cmd = "export FPMS_REFILL_MANUAL=%d; " % (1 if manual else 0) + (
            REFILL_CMD.replace("water_refill_r1.py --go", "water_refill_r1.py --go --near-home") if near else REFILL_CMD)
        if near:
            _dlog("REFILL: straight from the M1 return (--near-home): no stop at HOME, the first turn goes to the bowl")
        w_before = _r1_water()                          # the tank before (honest verdict)
        r = _run_leg(REMOTE_ONE_DRIVE + cmd, 300)   # 2026-12-02: the kept connection (fresh ssh if none)
        _save_leg("REFILL", cmd, r)
        lines = [ln for ln in (r.stdout or "").splitlines() if ln.startswith("{")]
        if lines:
            res = json.loads(lines[-1])
        else:
            tail = ((r.stdout or "") + (r.stderr or "")).strip().splitlines()
            res = {"ok": False, "why": tail[-1][:200] if tail else "the rover returned nothing"}
        # THE PUMP RAN = THE TANK IS FULL (2026-11-13 19:55: a wheel came off while backing out, the operator said
        # stop - the refill had pumped, but the count stayed "empty"). Only the spray count decides, and a confirmed
        # refill pump resets it whatever happens after.
        res["pump_confirmed"] = "refill: pump ON then OFF - confirmed" in (r.stdout or "")
        _dlog("REFILL: %s - %s%s" % ("DONE" if res.get("ok") else "FAILED", res.get("detail") or res.get("why"),
                                     " (but the refill PUMPED - the tank counts as full)" if res["pump_confirmed"] and not res.get("ok") else ""))
        w_after = None
        if res["pump_confirmed"] or res.get("ok"):
            time.sleep(12.0)                            # one fresh WATER line (every 10 s) after the pump settled
            w_after = _r1_water()
        _wc_refill_result(res, w_before, w_after)
        _DISPATCH["state"] = "idle" if res.get("ok") else "idle - refill failed: %s" % str(res.get("why"))[:120]
        if _WC.get("unverified"):
            _DISPATCH["state"] = "idle - refill done but PUMP NOT VERIFIED: check the tank"
    except subprocess.TimeoutExpired:
        _wc_refill_result({"ok": False, "why": "timeout"})
        _dlog("REFILL: no answer from the rover in 300 s")
        _DISPATCH["state"] = "idle - refill timed out"
    except Exception as e:
        _dlog("REFILL: error %s" % e)
        _DISPATCH["state"] = "idle - refill error"
    finally:
        with _dlock:
            _DISPATCH["busy"] = False
        # QUEUE AFTER THE REFILL (2026-11-15 operator: "M3, HOME, then M1"): a mission queued while the refill was due
        # starts now, from HOME, with water
        nxt = None
        with _dlock:
            if _DISPATCH["queue"] and _AUTO["on"] and not _DISPATCH["busy"]:     # 2026-12-02: even if it failed
                nxt = _DISPATCH["queue"].pop(0)
                _DISPATCH["busy"] = True
        if nxt:
            _dlog("next queued, after the refill: " + nxt)
            threading.Thread(target=_mission, args=(nxt,), daemon=True).start()


def act_refill(params):
    """A MANUAL refill (button / voice). OPERATOR 2026-11-17: "Whenever I manually trigger water refill, at any time, even
    if it's full, the pump triggers and refills" - no AUTO gate, no water-count gate. A mission running = QUEUED: it
    starts the moment the dispatcher is idle again (the rover is back on HOME; its own pre-flight still checks that)."""
    with _dlock:
        if _DISPATCH["busy"]:
            _WC["manual_pending"] = True
            _dlog("BUTTON: REFILL queued - a mission is running (%s); it refills as soon as that is done" % _DISPATCH["state"])
            return {"ok": True, "detail": "REFILL queued - it runs as soon as the current mission is back on HOME"}
        _DISPATCH["busy"] = True
    _WC["manual_pending"], _WC["hold"] = False, False
    _dlog("BUTTON: REFILL (manual - any time, full or not, AUTO on or off: turn 90 right, arm up, camera, forward, arm "
          "down, refill ~1 s, back, HOME, prime)")
    threading.Thread(target=_refill_run, kwargs={"manual": True}, daemon=True).start()
    return {"ok": True, "detail": "REFILL started: turn right, arm up, forward to the bowl, arm down, refill ~1 s, "
                                  "back, face forward, onto HOME, prime the spray line"}


# GO TO A POSE. Hands the goal to Nav2 on the rover: plan, follow with
# Regulated Pure Pursuit, re-plan at 1 Hz. Unlike the straight-line drivers
# this works from ANY position - the follower re-aims at the path every cycle
# from the live pose, so heading drift is corrected rather than accumulated.
#
# THIS MOVES THE ROVER. The panel asks twice: a click only marks a target,
# and a second, explicit press sends it.
# FLUSHED 2026-10-25 (operator: "whatever can cause the code to malfunction"):
# act_goto (Nav2 goto.py), act_full_mission (Nav2 full_mission.py) and the
# old ~/m1 segmented drive (M2) could all move the rover with retired code -
# alongside a mission if pressed during one. Every drive is ~/m3-pursuit now.
# 2026-12-02 step 1 (operator: "Install now"): ~/m3-go runs M1/M3 --go legs on the WARM mission (fpms-m3-warm on R1,
# WORKING R1 commit d51d0aa); anything else, or warm not ready, exec's the exact old cold command:
#   source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash && export ROS_DOMAIN_ID=21 && python3 ~/m3-pursuit
# Disable warm without touching Cortex: on R1 `touch ~/.m3warm/off`. Backup panel_map.py.bak-20261202-r1warm
PURSUIT_CMD = "bash ~/m3-go "


# STOP MEANS STOP (2026-10-25 code review). Every leg a mission/chain thread
# starts carries the cancel generation it began with; STOP and AUTO off bump it
# (and clear the queue), so a thread that wakes after STOP cannot start its next
# leg. ONE drive at a time: a lock here, and the rover refuses a second
# m3-pursuit - RUN HOME pressed mid-mission ran two at once (review harness).
_CANCEL = {"gen": 0}
_DRIVE_LOCK = threading.Lock()
# only a DRIVE counts (--go): a planning dry run (the Map tab plans on load,
# PLAN buttons, the dashboard) blocked M3 FULL at 21:04 - "a drive is already running"
REMOTE_ONE_DRIVE = ('for p in $(pgrep -f "m3[-_]pursuit"); do '
                    '[ "$(cat /proc/$p/comm 2>/dev/null)" = python3 ] && '
                    'tr "\\0" " " < /proc/$p/cmdline 2>/dev/null | grep -q -- " --go" && '
                    '{ echo "REFUSED: a drive is already running on the rover (pid $p)"; exit 9; }; done; ')


def _cancel_all(why):
    with _dlock:
        _CANCEL["gen"] += 1
        q = list(_DISPATCH["queue"])
        _DISPATCH["queue"].clear()
    _dlog("CANCELLED by %s - no further legs%s" % (why, (", queue %s cleared" % q) if q else ""))


def act_drive(params):
    """Drive to a marker with the mission's turn-first motion, or go home."""
    bad = _blocked()
    if bad:
        return bad
    p = params or {}
    if "_gen" in p and p["_gen"] != _CANCEL["gen"]:
        return {"ok": False, "target": str(p.get("target", "")).upper(),
                "why": "cancelled by STOP / AUTO off - not starting it"}
    if "_gen" not in p and _DISPATCH.get("busy"):
        return {"ok": False, "why": "a mission is running (%s) - press STOP first" % _DISPATCH.get("state")}
    if not _DRIVE_LOCK.acquire(blocking=False):
        return {"ok": False, "why": "a drive is already running - one at a time"}
    try:
        _resolve_now()   # confirm the rover's address is LIVE before the leg leaves
        return _drive(p)
    finally:
        _DRIVE_LOCK.release()


def _drive(params):
    target = str((params or {}).get("target", "")).upper()
    if params and (params.get("spray") or params.get("spray_ms")) and _tank_empty():
        # NEVER SPRAY A DRY TANK, STILL DRIVE (2026-11-29): drop the pump from this leg when the tank is used up, so the
        # mission runs the full drive - there, dwell, HOME - without firing the pump dry. REFILL / TANK FULL re-enables it.
        params = dict(params)
        params["spray"], params["spray_ms"] = False, 0
        _dlog("  %s: tank used up (%d/%d) - driving this leg WITHOUT spray" % (target, _WC.get("sprays", 0), WATER_SPRAYS_PER_TANK))
    if target == "HOME":
        # STAGE 3 (2026-10-22): HOME is driven by the same one file as M3 -
        # ~/m3-pursuit HOME backs off the marker, plans, drives, squares up.
        cmd = PURSUIT_CMD + "HOME --go" + (" --then-refill" if (params or {}).get("then_refill") else "")
    elif target == "M3":
        cmd = PURSUIT_CMD + "M3 --go" + (" --from-home" if (params or {}).get("from_home") else "") + (
            " --spray=%d" % SPRAY_MS if (params or {}).get("spray") else "")
    elif target == "M1":
        # 2026-10-23: M1 is driven by the same one file as M3 (records its
        # route, so HOME can retrace it); ~/m1 was the old segmented drive.
        cmd = PURSUIT_CMD + "M1 --go" + (" --from-home" if (params or {}).get("from_home") else "") + (
            " --spray=%d" % SPRAY_MS_M1 if (params or {}).get("spray") else "")
    elif target == "WATER":
        # 2026-10-25: the water point, midway between the homes (movement only)
        cmd = PURSUIT_CMD + "WATER --go" + (" --from-home" if (params or {}).get("from_home") else "")
    elif target == "GOTO":
        # 2026-11-18 Community tab: "go to certain areas" - any arena point (m3_pursuit GOTO, routes round no-go areas)
        # --from-home = the LiDAR must CONFIRM the pose before it drives (a community-triggered drive); a fireline's
        # later points carry on the route instead (--keep-route: it just drove there, the pose is the tracked one)
        gp = params or {}
        cmd = PURSUIT_CMD + "GOTO --go --x=%.0f --y=%.0f" % (float(gp["x"]), float(gp["y"])) + (
            " --keep-route" if gp.get("keep") else " --from-home") + (
            " --spray=%d" % int(gp["spray_ms"]) if gp.get("spray_ms") else "")
    elif target == "M2":
        return {"ok": False, "target": "M2",
                "why": "M2 is not on the one file yet - the old ~/m1 drive it used is retired"}
    else:
        return {"ok": False, "why": f"unknown target {target!r}"}
    if (params or {}).get("chain") and target != "HOME":
        cmd += " --chain"                 # carry on the last run's record (no HOME between)
    t0 = time.time()
    if (params or {}).get("_t0"):         # 2026-12-02 step 1: Rover 1's start time, measured every run
        _dlog("  [TIMING: %s leg command sent to Rover 1 %.2f s after the %s]"
              % (target, t0 - float(params["_t0"]), params.get("_t0_what") or "start"))
    try:
        r = _run_leg(REMOTE_ONE_DRIVE + cmd, 300)   # 2026-12-02: the kept connection (fresh ssh if none)
    except subprocess.TimeoutExpired:
        # The board LATCHES the last motor command, so a timeout here does not
        # mean the rover has stopped. ~/estop is the only thing that stops it.
        return {"ok": False, "target": target,
                "why": "no answer after 300 s - run ~/estop on the rover"}
    except Exception as e:
        return {"ok": False, "target": target, "why": f"ssh failed: {e}"}
    out = [l.rstrip() for l in (r.stdout or "").strip().splitlines()]
    if not out:
        err = (r.stderr or "").strip().splitlines()
        return {"ok": False, "target": target,
                "why": err[-1] if err else "the rover returned nothing"}
    # Both scripts exit non-zero when they refuse or abort, and both print a
    # closing line with the distance left. Trust the exit code, show the line.
    fin = [l.strip() for l in out
           if "mm from the goal" in l or l.strip().startswith(("DONE", "STOPPED"))]
    # 2026-11-03: exit 0 does NOT mean "at the marker" (a FULL run that stops short
    # exits 0 so it can retrace HOME). m3-pursuit prints one MARKER line; the spray
    # runs only on REACHED. No line = not reached.
    mk = [l.strip() for l in out if l.strip().startswith("MARKER ")]
    return {"ok": r.returncode == 0, "target": target,
            "marker": mk[-1] if mk else None,
            "reached": bool(mk) and mk[-1].split()[2:3] == ["REACHED"],
            "spray": _leg_spray(out),
            "log": out[-8:], "final": fin[-1] if fin else out[-1].strip(),
            "secs": round(time.time() - t0, 1), "leg_log": _save_leg(target, cmd, r)}


# TRIALS (2026-10-23): every leg's whole output, and one row per mission, so a
# run of repeated missions is recorded without anyone copying numbers by hand.
TRIALS_DIR = os.path.expanduser("~/Rover1-Build-20261019/trials")


def _save_leg(target, cmd, r):
    try:
        os.makedirs(os.path.join(TRIALS_DIR, "legs"), exist_ok=True)
        path = os.path.join(TRIALS_DIR, "legs", time.strftime("%Y%m%d-%H%M%S_") + target + ".log")
        with open(path, "w") as f:
            f.write("# %s\n# exit %s\n%s\n# --- stderr ---\n%s" % (
                cmd.split("&& ")[-1], r.returncode, r.stdout or "", r.stderr or ""))
        return path
    except Exception:
        return None


# AUTO MODE is a real interlock, not a UI state. It lives here, server side,
# and every action that can move the rover checks it. A button that only
# greys out its own control is theatre: anything else calling the backend
# would still drive.
_AUTO = {"on": False}
# AUTO SURVIVES A CORTEX RESTART (operator 2026-11-05 20:55, after three backend restarts silently switched it off while
# the page still showed ON). STOP / AUTO off / power off still switch it off - and that is kept too.
_AUTO_F = os.path.expanduser("~/Rover1-Build-20261019/auto_state.json")
try:
    _AUTO["on"] = bool(json.load(open(_AUTO_F)).get("on", False))
except Exception:
    pass


def _auto_save():
    try:
        tmp = _AUTO_F + ".tmp"
        with open(tmp, "w") as f:
            json.dump({"on": _AUTO["on"], "saved": time.strftime("%Y-%m-%d %H:%M:%S")}, f)
        os.replace(tmp, _AUTO_F)
    except Exception:
        pass

POWER_CMD = "bash ~/robot-power "


def _blocked():
    if not _AUTO["on"]:
        return {"ok": False, "why": "AUTO MODE is OFF - turn it on to allow "
                                    "the rover to move"}
    return None


def act_auto(params):
    """Read or set the auto-mode interlock."""
    p = params or {}
    if "on" in p:
        _AUTO["on"] = bool(p["on"])
        _auto_save()
        if not _AUTO["on"]:
            _cancel_all("AUTO off")
    return {"ok": True, "auto": _AUTO["on"]}


def act_power(params):
    """Robot ON/OFF: the whole driving stack, or a hard stop."""
    want = str((params or {}).get("state", "status")).lower()
    if want not in ("on", "off", "status"):
        return {"ok": False, "why": f"unknown state {want!r}"}
    keep = bool((params or {}).get("keep_auto"))
    if want == "off":
        if keep:                     # 2026-11-18 audit C (operator's 11-16 choice): voice "rover stop" keeps AUTO
            _WC["hold"] = True       # ... and the auto-refill waits for the next mission, REFILL or TANK FULL
            _dlog("STOP (AUTO kept): the mission is cancelled; AUTO stays on; the auto-refill is HELD until the next "
                  "mission, REFILL or TANK FULL")
        else:
            _AUTO["on"] = False      # powering down also disarms
            _auto_save()
        _cancel_all("STOP" + (" (AUTO kept)" if keep else ""))
    try:
        r = subprocess.run(SSH + [POWER_CMD + want],
                           capture_output=True, text=True, timeout=180)
    except Exception as e:
        return {"ok": False, "why": f"ssh failed: {e}"}
    for line in reversed((r.stdout or "").strip().splitlines()):
        line = line.strip()
        if line.startswith("{"):
            try:
                d = json.loads(line)
                d["auto"] = _AUTO["on"]
                return d
            except Exception:
                pass
    return {"ok": False, "why": (r.stderr or r.stdout or "no answer")[-160:]}


# SAFETY CHECK. Runs the rover's own pre-flight checks and hands the panel
# the individual verdicts, so the operator sees WHICH check objected rather
# than a bare refusal. Nothing here drives: it is a read of the plan.
# ~/m3-nav --json, NOT ~/safety. The two gave different answers to the same
# question: ~/safety checks the planner's RAW path with no obstacle data and
# reported "371 mm tightest, nothing near the path in 0 returns", while the
# runner - on the smoothed and shaped path, against stacked scan returns -
# reported 712 mm and 163 mm. The dashboard must show what would actually be
# driven, so it asks the thing that drives. It takes ~60-90 s because it
# stacks scans and really plans; that is the cost of an honest answer.
SAFETY_CMD = ("source /opt/ros/humble/setup.bash && "
              "source ~/ros2_ws/install/setup.bash && "
              "export ROS_DOMAIN_ID=21 && python3 ~/m3-nav ")


def act_safety(params):
    """Run the pre-flight safety checks for a zone and return each verdict."""
    target = str((params or {}).get("target", "M3")).upper()
    if target not in ("M1", "M2", "M3"):
        return {"ok": False, "why": f"unknown target {target!r}"}
    try:
        r = subprocess.run(SSH + [SAFETY_CMD + target + " --json"],
                           capture_output=True, text=True, timeout=420)
    except subprocess.TimeoutExpired:
        return {"ok": False, "why": "the rover took longer than 300 s"}
    except Exception as e:
        return {"ok": False, "why": f"ssh failed: {e}"}
    out = (r.stdout or "").strip()
    for line in reversed(out.splitlines()):
        if line.strip().startswith("{"):
            try:
                return json.loads(line.strip())
            except Exception:
                break
    err = (r.stderr or "").strip().splitlines()
    return {"ok": False, "target": target,
            "why": err[-1] if err else "the rover returned nothing"}


# POSE CORRECTION. Not the same thing as RESET POSE, and the difference
# matters: reset pose declares "the rover is standing on HOME" and rebuilds
# the whole arena transform from that, restarting Nav2 with it. A nudge only
# shifts the offset, keeps the rest, and needs no restart - it is for when the
# frame is a couple of centimetres out and the rover is in the middle of
# something.
#
# The rover refuses anything over 250 mm or 12 deg: past that the frame is not
# slightly wrong, it is wrong, and re-anchoring is the honest fix.
NUDGE_CMD = ("source /opt/ros/humble/setup.bash && "
             "source ~/ros2_ws/install/setup.bash && "
             "export ROS_DOMAIN_ID=21 && python3 ~/pose-nudge ")


def act_pose_nudge(params):
    """Correct the arena frame by a small offset, or snap it onto HOME."""
    p = params or {}
    args = []
    if p.get("home"):
        args.append("--home")
    else:
        for key, flag in (("dx", "--dx"), ("dy", "--dy"), ("dh", "--dh")):
            try:
                v = float(p.get(key, 0) or 0)
            except (TypeError, ValueError):
                return {"ok": False, "why": f"{key} must be a number"}
            if v:
                args += [flag, f"{v:.2f}"]
        if not args:
            return {"ok": False, "why": "nothing to correct"}
    if p.get("apply"):
        args.append("--go")
    args.append("--json")
    try:
        r = subprocess.run(SSH + [NUDGE_CMD + " ".join(args)],
                           capture_output=True, text=True, timeout=120)
    except subprocess.TimeoutExpired:
        return {"ok": False, "why": "the rover took longer than 120 s"}
    except Exception as e:
        return {"ok": False, "why": f"ssh failed: {e}"}
    out = (r.stdout or "").strip()
    for line in reversed(out.splitlines()):
        if line.strip().startswith("{"):
            try:
                return json.loads(line.strip())
            except Exception:
                break
    err = (r.stderr or "").strip().splitlines()
    return {"ok": False, "why": err[-1] if err else "the rover returned nothing"}


# ===================== SENSOR DISPATCH (2026-10-23) =====================
# Operator: "From today, no more me manually pressing, no more you triggering.
# It will be the sensors triggering. Each time it should go there, wait 3
# seconds, and go back." esp_alert_node is built unable to drive and names
# THIS file as the dispatcher, so the AUTO interlock covers it: every drive
# below goes through act_drive, which _blocked() gates. Flow per alert:
#   alert -> (AUTO on? enabled mission? idle?) -> drive there (from HOME only)
#   -> wait DWELL_S -> drive HOME (the recorded route, backwards).
# An alert while a mission runs is queued; STOP / AUTO off ends the chain.
DISPATCH_ENABLED = {"M3", "M1"}   # 2026-10-25: M1 too (the queue) - M2 alerts are logged. 2026-12-02 operator (AskUserQuestion): "M1 + M3 on" - was set() since 11-24 (a surprise zone-3 M3 during testing); zone 1 = Rover 1 first, Rover 2 when it cannot
DWELL_S = 3.0

# SPRAY AT THE MARKER (operator 2026-11-03: "Run M3 with water spray, and M1 with
# spray", 2 seconds). One "SPRAY <ms>" on /fpms/pump/cmd; esp_alert_node passes it
# to the R1ESP, whose firmware runs the pump for exactly that long and switches it
# off ITSELF (hard cap 10 s) - so a dropped link, a crash here or a STOP can never
# leave the pump running. The result is read back from /fpms/pump/state.
QUEUE_VIA_HOME = True        # 2026-11-15 20:05 operator chose "M3, HOME, then M1": a queued mission starts from HOME after
                             # this one is back (the straight M3->M1 chain backed out and swung its back at the obstacle,
                             # 90 mm of air). False = the 2026-10-25 straight chain.
SPRAY_MS = 7000              # 2026-11-27 operator "M3 spray 2 s longer" (was 5000) - M3's spray duration
SPRAY_MS_M1 = 8000           # 2026-11-27 operator "spray 3 s longer, only for M1" - PINNED (decoupled from SPRAY_MS so M3's change doesn't move it)
SPRAY_AT = {"M1", "M2", "M3"}
_SPRAY_PY = """
import json, time, rclpy
from rclpy.node import Node
from std_msgs.msg import String
rclpy.init(); n = Node('cortex_spray'); seen = []
n.create_subscription(String, '/fpms/pump/state', lambda m: seen.append(m.data), 10)
p = n.create_publisher(String, '/fpms/pump/cmd', 10)
t0 = time.time()
while p.get_subscription_count() == 0 and time.time() - t0 < 6: rclpy.spin_once(n, timeout_sec=0.1)
subs = p.get_subscription_count()
t1 = time.time()
while time.time() - t1 < 0.5: rclpy.spin_once(n, timeout_sec=0.05)
p.publish(String(data='SPRAY %d'))
res = {'subs': subs, 'on': False, 'off': None, 'ran_ms': None, 'refused': None}
t2 = time.time()
while time.time() - t2 < %.1f and res['off'] is None and res['refused'] is None:
    rclpy.spin_once(n, timeout_sec=0.1)
    while seen:
        d = json.loads(seen.pop(0))
        if d.get('ok') is False: res['refused'] = d.get('why')
        elif d.get('pump') == 'SPRAY' and d.get('on'): res['on'] = True
        elif d.get('pump') == 'SPRAY' and res['on']: res['off'], res['ran_ms'] = d.get('why'), d.get('ms')
print('SPRAY_RESULT ' + json.dumps(res), flush=True)
"""


def _leg_spray(out):
    """The SPRAY_RESULT a mission leg printed when it sprayed itself (--spray=MS, 2026-11-12), else None."""
    for l in reversed(out or []):
        if l.strip().startswith("SPRAY_RESULT "):
            try:
                return json.loads(l.strip()[13:])
            except Exception:                                  # noqa: BLE001
                return None
    return None


def _spray(where, gen0):
    """Spray SPRAY_MS at a marker. Never raises; returns what the R1ESP reported."""
    if _CANCEL["gen"] != gen0 or not _AUTO["on"]:
        _dlog("  %s: NOT spraying - STOP / AUTO off" % where)
        return {"ok": False, "why": "stopped before the spray"}
    if _tank_empty():
        # DRY-TANK GUARD (2026-11-29): the mission still drives when the tank is used up, but the pump must never fire
        # dry. This is the catch-all - whatever path reaches a spray (the _at_marker fallback included) stops here.
        _dlog("  %s: NOT spraying - tank used up (%d/%d); REFILL / TANK FULL to spray again" % (where, _WC.get("sprays", 0), WATER_SPRAYS_PER_TANK))
        return {"ok": False, "why": "tank used up - not spraying dry"}
    code = _SPRAY_PY % (SPRAY_MS, SPRAY_MS / 1000.0 + 4.0)
    cmd = ("source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=21 && "
           "timeout -s KILL %d python3 - <<'PY'\n%s\nPY" % (int(SPRAY_MS / 1000.0 + 16), code))
    t0 = time.time()
    try:
        r = subprocess.run(SSH + [cmd], capture_output=True, text=True, timeout=SPRAY_MS / 1000.0 + 25)
        line = next((l for l in (r.stdout or "").splitlines() if l.startswith("SPRAY_RESULT ")), None)
        res = json.loads(line[13:]) if line else {"no_result": ((r.stdout or "") + (r.stderr or ""))[-160:]}
    except Exception as e:                                     # noqa: BLE001
        res = {"error": str(e)}
    res["ok"] = bool(res.get("on") and res.get("off") == "done")
    res["secs"] = round(time.time() - t0, 1)
    _dlog("  %s: SPRAY %d ms -> %s" % (where, SPRAY_MS, "sprayed (pump ON, off after %s ms)" % res.get("ran_ms")
                                         if res["ok"] else "NOT confirmed: %s" % json.dumps(res)[:160]))
    if res["ok"]:
        _wc_spray(where)
    return res


def _at_marker(where, gen0, record, leg):
    """At a marker: spray (M1/M2/M3) - ONLY if the leg says it reached it - then the
    rest of DWELL_S. 20:55 2026-11-03: a 'stop: lock' at HOME exited 0 and it sprayed there."""
    t_at = time.time()
    if where in SPRAY_AT and not (leg or {}).get("reached"):
        _dlog("  %s: NOT spraying - the rover did not reach it (%s)"
              % (where, (leg or {}).get("marker") or "no MARKER line"))
        record.setdefault("spray", []).append({"ok": False, "at": where, "why": "marker not reached"})
    elif where in SPRAY_AT and isinstance((leg or {}).get("spray"), dict):
        # SPRAYED IN THE LEG (2026-11-12, operator: "sat there for 8 seconds, then sprayed, then sat there for 12
        # seconds ... it should be faster"): the leg sprayed the moment it reached the marker - no ssh/ROS cold start,
        # and no extra dwell (the spray + the HOME leg's start-up keep it parked longer than DWELL_S anyway).
        res = dict(leg["spray"])
        res["ok"] = bool(res.get("on") and res.get("off") == "done")
        _dlog("  %s: SPRAY %d ms IN THE LEG -> %s" % (where, SPRAY_MS, "sprayed (pump ON, off after %s ms)" % res.get("ran_ms")
                                                     if res["ok"] else "NOT confirmed: %s" % json.dumps(res)[:160]))
        if res["ok"]:
            _wc_spray(where)
        record.setdefault("spray", []).append(dict(res, at=where))
        return
    elif where in SPRAY_AT:
        _DISPATCH["state"] = "at %s - spraying %.1f s" % (where, SPRAY_MS / 1000.0)
        record.setdefault("spray", []).append(dict(_spray(where, gen0), at=where))
    left = DWELL_S - (time.time() - t_at)
    if left > 0:
        _DISPATCH["state"] = "at %s - waiting %.0f s" % (where, left)
        time.sleep(left)
_ALERT_TAP = ("pkill -f '^python3 -u -c .*cortex_alert_tap' ; "   # 2026-10-25: 6 were left over - ssh with
              # no tty never kills them. Anchored on python3: this shell's own command line holds the name too.
              "source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=21 && "
              "exec python3 -u -c \"import rclpy; from rclpy.node import Node; "
              "from std_msgs.msg import String; rclpy.init(); n = Node('cortex_alert_tap'); "
              "n.create_subscription(String, '/fpms/alert', lambda m: print(m.data, flush=True), 10); "
              "rclpy.spin(n)\"")
_DISPATCH = {"state": "idle", "busy": False, "queue": [], "events": [], "started": False}
_dlock = threading.Lock()
_DLOG = os.path.expanduser("~/Rover1-Build-20261019/dispatch.log")


def _dlog(msg):
    line = time.strftime("%H:%M:%S ") + msg
    _DISPATCH["events"] = (_DISPATCH["events"] + [line])[-30:]
    try:
        with open(_DLOG, "a") as f:
            f.write(time.strftime("%Y-%m-%d ") + line + "\n")
    except Exception:
        pass


def _mission(mission, source="SENSOR"):
    trial = {"mission": mission, "source": source, "started": time.strftime("%Y-%m-%d %H:%M:%S")}
    gen0 = _CANCEL["gen"]
    try:
        _DISPATCH["state"] = "driving to " + mission
        _dlog("DISPATCH %s: driving there (from HOME only)" % mission)
        # OPERATOR 2026-11-12: "it should announce and then go" - said the moment the mission starts (button, voice or
        # sensor), EN then ES; the leg starts at once, as the refill's announcement (it talks while it gets going)
        if mission in ("M1", "M3"):
            t_press = time.time()

            def _announce_on_move():                     # 2026-11-21: said when the wheels start, not at the press
                t_end = t_press + 30.0
                while time.time() < t_end:
                    if _MOVE_EVT["refused"] > t_press or _CANCEL["gen"] != gen0:
                        return
                    if _MOVE_EVT["t"] > t_press:
                        _dlog("  [TIMING: wheels started %.2f s after the %s (Rover 1's own log)]"
                              % (_MOVE_EVT["t"] - t_press, "zone alert" if source == "SENSOR" else "start press"))
                        break
                    time.sleep(0.1)
                try:
                    _mission_announce(mission, source)
                except Exception:                              # noqa: BLE001
                    pass
            threading.Thread(target=_announce_on_move, daemon=True).start()
        r = act_drive({"target": mission, "from_home": True, "_gen": gen0, "spray": mission in SPRAY_AT,
                       "_t0": t_press if mission in ("M1", "M3") else None,
                       "_t0_what": "zone alert" if source == "SENSOR" else "start press"})
        trial["out"] = r
        _dlog("  %s: %s - %s" % (mission, ("REACHED" if r.get("reached") else "leg ended, marker NOT reached")
                                  if r.get("ok") else "NOT done", r.get("marker") or r.get("final") or r.get("why")))
        if not r.get("ok"):
            _DISPATCH["state"] = "idle - %s did not run (%s)" % (mission, r.get("final") or r.get("why"))
            return
        _at_marker(mission, gen0, trial, r)
        if not _AUTO["on"]:
            trial["note"] = "AUTO went off during the wait"
            _dlog("  AUTO went off during the wait - staying at %s" % mission)
            _DISPATCH["state"] = "idle - stayed at " + mission
            return
        # THE QUEUE (2026-10-25, operator): an alert that came in during this
        # mission is driven to STRAIGHT FROM HERE once this marker is done - no
        # HOME in between (--chain: leave this marker along its own track) - and
        # HOME then retraces the whole chain. A repeat of the marker it is at is
        # dropped; a chained leg that fails goes HOME.
        here = mission
        while not QUEUE_VIA_HOME:                    # VIA HOME: the queue is started from HOME in `finally` below
            with _dlock:
                q = [x for x in _DISPATCH["queue"] if x != here]
                nxt = q[0] if q else None
                _DISPATCH["queue"] = q[1:]
            if nxt is None or not _AUTO["on"]:
                break
            _DISPATCH["state"] = "%s -> %s (queued alert, no HOME between)" % (here, nxt)
            _dlog("  queued %s: going there straight from %s - no HOME between" % (nxt, here))
            rc = act_drive({"target": nxt, "chain": True, "_gen": gen0, "spray": nxt in SPRAY_AT})
            trial.setdefault("chained", []).append({"target": nxt, "ok": bool(rc.get("ok")), "secs": rc.get("secs"),
                                                    "final": rc.get("final") or rc.get("why"),
                                                    "leg_log": rc.get("leg_log")})
            _dlog("  %s: %s - %s" % (nxt, "done" if rc.get("ok") else "NOT done", rc.get("final") or rc.get("why")))
            if not rc.get("ok"):
                break
            here = nxt
            _at_marker(here, gen0, trial, rc)
            if not _AUTO["on"]:
                trial["note"] = "AUTO went off during the wait at %s" % here
                _dlog("  AUTO went off during the wait - staying at %s" % here)
                _DISPATCH["state"] = "idle - stayed at " + here
                return
        _DISPATCH["state"] = "returning HOME from " + here
        with _dlock:
            q_next = bool(_DISPATCH["queue"])
        then_refill = bool(SKIP_HOME_STOP and here == "M1" and _AUTO["on"] and _wc_due() and not q_next)   # 2026-12-03 "after M1"
        _dlog("  %s: going HOME (the recorded route, backwards)%s" % (
            here, " - straight into the water refill near HOME, no square-up (operator 2026-12-03)" if then_refill else ""))
        r2 = act_drive({"target": "HOME", "_gen": gen0, "then_refill": then_refill})
        trial["home"] = r2
        if r2.get("ok"):
            _WC["home_ok_t"] = time.time()               # 2026-11-17: a due refill starts at once (no readiness re-check)
            _WC["near_home_t"] = time.time() if then_refill else 0.0
        _dlog("  HOME: %s - %s" % ("done" if r2.get("ok") else "NOT done",
                                    r2.get("final") or r2.get("why")))
        _DISPATCH["state"] = "idle" if r2.get("ok") else "idle - HOME did not finish: %s" % (r2.get("final") or r2.get("why"))
    except Exception as e:
        trial["note"] = "error: %s" % e
        _dlog("  dispatch error: %s" % e)
        _DISPATCH["state"] = "idle - error: %s" % e
    finally:
        nxt = None
        with _dlock:
            _DISPATCH["busy"] = False
            # 2026-12-02 operator "never wait for a refill": the next queued run goes first, the refill after it
            if _DISPATCH["queue"] and _AUTO["on"] and _CANCEL["gen"] == gen0:
                nxt = _DISPATCH["queue"].pop(0)
                _DISPATCH["busy"] = True
        if trial.get("home", {}).get("ok"):
            _WC["hold"] = False                          # audit C: a finished mission ends a voice-STOP refill hold
            if _wc_due():
                # 2026-12-02 operator "it didnt run water refill ... It ran it after 20 seconds. pls fix that": back on
                # HOME after a mission = the refill starts AT ONCE. The 180 s retry gap counted from the LAST refill try
                # (even a good one) and held #59's refill 35 s; the give-up count is a new start too.
                if _WC.get("fails", 0):
                    _dlog("AUTO-REFILL: back on HOME after the mission - trying the refill again (was: %d failed tries)"
                          % _WC["fails"])
                _WC["fails"], _WC["last_try"], _WC["last_check"], _WC["ready_tries"] = 0, 0.0, 0.0, 0
        _WATER_KICK.set()                                # 2026-11-17: a due refill starts NOW, not on the next 5 s tick
        threading.Thread(target=_record_trial_later, args=(trial,), daemon=True).start()
        if nxt:
            _dlog("next queued alert: " + nxt)
            threading.Thread(target=_mission, args=(nxt,), daemon=True).start()


_NUM = r"([+-]?\d+(?:\.\d+)?)"   # "+9 mm x" broke M1 #3's row


def _leg_lines(r):
    try:
        with open(r.get("leg_log") or "") as f:
            return f.read().splitlines()
    except Exception:
        return [str(x) for x in (r.get("log") or [])]


def _grab(lines, pattern, last=True):
    import re
    hits = [m for m in (re.search(pattern, l) for l in lines) if m]
    return (hits[-1] if last else hits[0]) if hits else None


def _record_trial(t):
    """One row per mission in trials.jsonl + trials.csv. Never raises: a
    recording fault must not touch the mission chain."""
    import csv, math
    try:
        row = {"mission": t["mission"], "source": t["source"], "started": t["started"]}
        reached = t["mission"]
        if t.get("chained"):
            row["chained"] = [dict(c, leg_log=c.get("leg_log") or "") for c in t["chained"]]
            # filed under the whole route (review): a queued M3>M1 run counted as an M3 FULL
            row["mission"] = ">".join([t["mission"]] + [c["target"] for c in t["chained"]])
            for c in t["chained"]:
                if c["ok"]:
                    reached = c["target"]
        out, home = t.get("out") or {}, t.get("home") or {}
        ol = _leg_lines(out) if out else []
        refused = any("REFUSING" in l for l in ol)
        row["result"] = ("COMPLETE" if out.get("ok") and home.get("ok")
                                     and all(c["ok"] for c in t.get("chained", [])) else
                         "CHAINED LEG FAILED" if out.get("ok") and home.get("ok") else
                         "REFUSED AT START" if refused else
                         "OUT FAILED" if out and not out.get("ok") else
                         "STAYED AT " + reached if out.get("ok") and not home else
                         "HOME FAILED" if home else "NOT RUN")
        row["note"] = t.get("note") or ("" if row["result"] == "COMPLETE" else
                                        str(out.get("final") or out.get("why") or "")[:160]
                                        if not out.get("ok") else str(home.get("final") or home.get("why") or "")[:160])
        m = _grab(ol, r"rover at \(" + _NUM + r", " + _NUM + r"\) hdg " + _NUM, last=False)
        if m:
            row["start_x"], row["start_y"], row["start_h"] = (float(v) for v in m.groups())
        mk = _grab(ol, t["mission"] + r" at \(" + _NUM + r", " + _NUM + r"\)", last=False)
        m = _grab(ol, r"final pose \(" + _NUM + r", " + _NUM + r"\) hdg " + _NUM)
        if out:
            row["out_s"] = out.get("secs")
        if m:
            row["stop_x"], row["stop_y"], row["stop_h"] = (float(v) for v in m.groups())
            if mk:
                row["stop_to_marker_mm"] = round(math.hypot(row["stop_x"] - float(mk.group(1)),
                                                            row["stop_y"] - float(mk.group(2))))
        st = _grab(ol, r"(STOP - .*|arrived: .*|\d+ mm from (?:the )?goal.*)")
        row["stop_reason"] = st.group(1).strip()[:120] if st else ""
        if home:
            hl = _leg_lines(home)
            row["home_s"] = home.get("secs")
            m = _grab(hl, r"HOME: final pose \(" + _NUM + r", " + _NUM + r"\) hdg " + _NUM +
                      r" = " + _NUM + r" mm x, " + _NUM + r" mm y, " + _NUM + r" deg")
            if m:
                g = [float(v) for v in m.groups()]
                row["home_x"], row["home_y"], row["home_h"] = g[:3]
                row["home_err_mm"] = round(math.hypot(g[3], g[4]))
                row["home_err_deg"] = g[5]
        try:
            v = subprocess.run(SSH + ["source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=21 && "
                                      "timeout 8 ros2 topic echo --once /voltage"],
                               capture_output=True, text=True, timeout=20).stdout
            row["volts"] = round(float(v.split("data:")[1].split()[0]), 2)
        except Exception:
            row["volts"] = None
        row["out_log"] = out.get("leg_log") or ""
        row["home_log"] = home.get("leg_log") or ""
        os.makedirs(TRIALS_DIR, exist_ok=True)
        jl = os.path.join(TRIALS_DIR, "trials.jsonl")
        prev = []
        if os.path.exists(jl):
            with open(jl) as f:
                prev = [json.loads(l) for l in f if l.strip()]
        row["n"] = 1 + sum(1 for p in prev if p.get("mission") == row["mission"])
        with open(jl, "a") as f:
            f.write(json.dumps(row) + "\n")
        cols = ["n", "mission", "source", "started", "result", "out_s", "start_x", "start_y", "start_h",
                "stop_x", "stop_y", "stop_h", "stop_to_marker_mm", "stop_reason", "home_s", "home_x",
                "home_y", "home_h", "home_err_mm", "home_err_deg", "volts", "note", "out_log", "home_log"]
        cp = os.path.join(TRIALS_DIR, "trials.csv")
        new = not os.path.exists(cp)
        with open(cp, "a", newline="") as f:
            w = csv.DictWriter(f, fieldnames=cols, extrasaction="ignore")
            if new:
                w.writeheader()
            w.writerow(row)
        _dlog("TRIAL %s #%d %s: out %ss, stop %s mm from %s | HOME %ss, %s mm / %s deg | %s V" % (
            row["mission"], row["n"], row["result"], row.get("out_s", "-"),
            row.get("stop_to_marker_mm", "-"), row["mission"], row.get("home_s", "-"),
            row.get("home_err_mm", "-"), row.get("home_err_deg", "-"), row.get("volts", "-")))
    except Exception as e:
        _dlog("  trial NOT recorded: %s" % e)


_TC = {"mtime": None, "v": None}


def _trial_counts():
    """Per-mission counts for the panel, re-read only when the file changes."""
    jl = os.path.join(TRIALS_DIR, "trials.jsonl")
    try:
        mt = os.path.getmtime(jl)
    except OSError:
        return {}
    if mt != _TC["mtime"]:
        try:
            with open(jl) as f:
                rows = [json.loads(l) for l in f if l.strip()]
            v = {}
            for r in rows:
                c = v.setdefault(r.get("mission"), {"tries": 0, "complete": 0})
                c["tries"] += 1
                c["complete"] += r.get("result") == "COMPLETE"
            last = ""
            if rows:   # from the file, not the event list: the file is written first
                r = rows[-1]
                last = "%s #%s %s %s, stop %s mm from it, HOME %s mm / %s deg" % (
                    r.get("mission"), r.get("n"), r.get("result"), r.get("started", "")[11:16],
                    r.get("stop_to_marker_mm", "-"), r.get("home_err_mm", "-"), r.get("home_err_deg", "-"))
            _TC["v"] = {"counts": v, "last": last}
            _TC["mtime"] = mt
        except Exception:
            return {}
    return _TC["v"]


def act_mission(params):
    """FULL mission button: there, wait DWELL_S, HOME - the chain a sensor
    alert runs, behind the same AUTO interlock (act_drive is still the only
    thing that moves the rover)."""
    target = str((params or {}).get("target", "")).upper()
    if target not in ("M1", "M3"):
        return {"ok": False, "why": "full missions exist for M1 and M3 only"}
    bad = _blocked()
    if bad:
        return bad
    if not _DISPATCH["busy"] and _tank_empty():
        # 2026-11-29 (operator "run without spray when empty, don't refuse - nothing should deadlock the runs"): a used-up
        # tank used to REFUSE the whole mission, which deadlocked M1/M3 whenever a refill was flaky (empty -> refuse ->
        # need refill -> refill failed -> still empty). Now the mission RUNS: _drive drops the --spray and _spray() will
        # not fire, so it drives there, dwells and comes HOME with NO pump (never dry). REFILL / TANK FULL restores spray.
        _dlog("BUTTON: %s FULL - tank used up (%d/%d): running WITHOUT spray (never run the pump dry; REFILL/TANK FULL to spray again)"
              % (target, _WC.get("sprays", 0), WATER_SPRAYS_PER_TANK))
    with _dlock:
        if _DISPATCH["busy"]:
            # A FULL button pressed mid-mission QUEUES (2026-10-25, operator: "trigger
            # M3 FULL, then while it's in the middle of running I'll click M1 FULL") -
            # the same queue a sensor alert joins: driven to straight from the marker
            # the rover is at, no HOME between, then HOME along the whole chain.
            if target not in _DISPATCH["queue"]:
                _DISPATCH["queue"].append(target)
            state = _DISPATCH["state"]
            if QUEUE_VIA_HOME:
                _dlog("BUTTON: %s FULL while %s - queued (it starts from HOME once this mission is back)" % (target, state))
                return {"ok": True, "detail": "%s FULL queued - it starts from HOME once this mission is back HOME "
                                              "(now: %s)" % (target, state)}
            _dlog("BUTTON: %s FULL while %s - queued (straight on from the current marker, then HOME)"
                  % (target, state))
            return {"ok": True, "detail": "%s FULL queued - after the current marker it drives straight there, "
                                          "waits %.0f s, then HOME (now: %s)" % (target, DWELL_S, state)}
        _DISPATCH["busy"] = True
    _dlog("BUTTON: %s FULL (there, %.0f s, HOME)" % (target, DWELL_S))
    threading.Thread(target=_mission, args=(target, "BUTTON"), daemon=True).start()
    return {"ok": True, "detail": "%s FULL started: there, wait %.0f s, then HOME along the same route"
                                  % (target, DWELL_S)}


# CHAINS (2026-10-25, operator): M3 -> M1 -> HOME with no HOME between the
# markers, and the M3 -> M1 -> water cycle (movement only) - the water point
# reached FROM HOME for now ("let's start with from home"). Each step is
# act_drive, so the AUTO interlock, the rover's own guards and the per-leg logs
# are the FULL missions'; M1 runs --chain so the final HOME retraces both legs.
REFILL_S = 2.0                         # Rover 2's proven refill pulse
CHAINS = {
    "M3M1HOME": ("M3 > M1 > HOME", [("M3", {"from_home": True}), ("wait", DWELL_S),
                                     ("M1", {"chain": True}), ("wait", DWELL_S), ("HOME", {})]),
    "M3M1WATER": ("M3 > M1 > HOME > WATER > HOME",
                  [("M3", {"from_home": True}), ("wait", DWELL_S),
                   ("M1", {"chain": True}), ("wait", DWELL_S), ("HOME", {}),
                   ("WATER", {}), ("wait", REFILL_S), ("HOME", {})]),
}


def _chain(key):
    name, steps = CHAINS[key]
    row = {"mission": name, "source": "BUTTON", "started": time.strftime("%Y-%m-%d %H:%M:%S"), "steps": []}
    gen0 = _CANCEL["gen"]
    last, last_leg = None, None
    try:
        for target, arg in steps:
            if target == "wait":
                if last in SPRAY_AT:                 # a wait at a marker is the spray stop
                    _at_marker(last, gen0, row, last_leg)
                else:
                    _DISPATCH["state"] = "%s: waiting %.0f s" % (name, arg)
                    time.sleep(arg)
                continue
            last = target
            if not _AUTO["on"]:
                row["result"] = "STOPPED: AUTO went off before %s" % target
                _dlog("  %s: AUTO went off - not starting %s" % (name, target))
                return
            _DISPATCH["state"] = "%s: driving to %s" % (name, target)
            _dlog("  %s: driving to %s" % (name, target))
            r = act_drive(dict(arg, target=target, _gen=gen0))
            last_leg = r
            row["steps"].append({"target": target, "ok": bool(r.get("ok")), "secs": r.get("secs"),
                                 "final": r.get("final") or r.get("why"), "leg_log": r.get("leg_log")})
            _dlog("  %s: %s %s - %s" % (name, target, "done" if r.get("ok") else "NOT done",
                                        r.get("final") or r.get("why")))
            if not r.get("ok"):
                row["result"] = "FAILED at %s" % target
                if target != "HOME" and _AUTO["on"]:
                    # don't strand it by a marker: the next cycle starts from HOME
                    _DISPATCH["state"] = "%s: %s failed - driving HOME" % (name, target)
                    _dlog("  %s: %s failed - driving HOME" % (name, target))
                    h = act_drive({"target": "HOME", "_gen": gen0})
                    row["steps"].append({"target": "HOME (recovery)", "ok": bool(h.get("ok")), "secs": h.get("secs"),
                                         "final": h.get("final") or h.get("why"), "leg_log": h.get("leg_log")})
                    _dlog("  %s: recovery HOME %s - %s" % (name, "done" if h.get("ok") else "NOT done",
                                                          h.get("final") or h.get("why")))
                return
        row["result"] = "COMPLETE"
    except Exception as e:
        row["result"] = "ERROR: %s" % e
        _dlog("  %s: error %s" % (name, e))
    finally:
        _DISPATCH["state"] = "idle" if row.get("result") == "COMPLETE" else "idle - %s %s" % (name, row.get("result"))
        _dlog("CHAIN %s: %s" % (name, row.get("result")))
        try:
            os.makedirs(TRIALS_DIR, exist_ok=True)
            jl = os.path.join(TRIALS_DIR, "trials.jsonl")
            prev = []
            if os.path.exists(jl):
                with open(jl) as f:
                    prev = [json.loads(l) for l in f if l.strip()]
            row["n"] = 1 + sum(1 for q in prev if q.get("mission") == name)
            with open(jl, "a") as f:
                f.write(json.dumps(row) + "\n")
        except Exception as e:
            _dlog("  chain not recorded: %s" % e)
        # A FULL press or an alert that queued during the chain runs now, from HOME
        # (the chain ends there) - left in the queue it would fire after some later run.
        nxt = None
        with _dlock:
            _DISPATCH["busy"] = False
            if _DISPATCH["queue"] and _AUTO["on"] and _CANCEL["gen"] == gen0:   # 2026-12-02: never wait for a refill
                nxt = _DISPATCH["queue"].pop(0)
                _DISPATCH["busy"] = True
        if nxt:
            _dlog("next queued: " + nxt)
            threading.Thread(target=_mission, args=(nxt,), daemon=True).start()


def act_chain(params):
    key = str((params or {}).get("chain", "")).upper()
    if key not in CHAINS:
        return {"ok": False, "why": "unknown chain %r (have %s)" % (key, ", ".join(CHAINS))}
    bad = _blocked()
    if bad:
        return bad
    with _dlock:
        if _DISPATCH["busy"]:
            return {"ok": False, "why": "a mission is already running: " + _DISPATCH["state"]}
        _DISPATCH["busy"] = True
    _dlog("BUTTON: %s" % CHAINS[key][0])
    threading.Thread(target=_chain, args=(key,), daemon=True).start()
    return {"ok": True, "detail": "%s started" % CHAINS[key][0]}


def _dispatch_alert(rec):
    m = rec.get("mission")
    who = "alert #%s from %s (zone %s)" % (rec.get("n"), rec.get("node") or rec.get("sender"), rec.get("zone"))
    if m not in DISPATCH_ENABLED:
        _dlog("%s -> %s: not enabled for automatic runs (enabled: %s) - logged only"
              % (who, m, ", ".join(sorted(DISPATCH_ENABLED))))
        return "not_enabled"
    # ZONE SCHEDULING (operator 2026-11-05): zone 1 is Rover 1's first, but Rover 2 takes it while Rover 1
    # refills, has an empty tank, has AUTO off or is off the network. ONE decision for both rovers, made in
    # Rover 2's panel_mission.zone1_owner(); asking also tells Rover 2 that Rover 1 heard this alert.
    if m == "M1":
        import sys as _sys
        _ms = _sys.modules.get("cortex_panel_mission")
        if _ms is not None and hasattr(_ms, "zone1_owner"):
            try:
                owner, why = _ms.zone1_owner("Rover 1")
            except Exception as e:
                owner, why = "R1", "zone scheduler error: %s" % e
            if owner != "R1":
                _dlog("%s -> M1: Rover 2 takes zone 1 (%s) - Rover 1 stays" % (who, why))
                return "R2"
            _dlog("%s -> M1: zone 1 is Rover 1's (%s)" % (who, why))
    if not _AUTO["on"]:
        _dlog("%s -> %s: AUTO is OFF - not driving (the alert is kept: it goes when AUTO is on)" % (who, m))
        return "auto_off"
    # AUDIT 2026-11-15: the radio path never looked at the water - after an M1-first run (refill due at 1 of 2) or at
    # 2 of 2, an alert started a mission with an empty tank. The refill goes first; the Wi-Fi level watch serves the
    # still-active alert after it.
    _wc_load()
    # 2026-12-02 operator: "it should never refuse if its pump is dry, because it can still go and spray" - a DUE refill
    # never holds a sensor run back: it drives now and sprays what the tank has (all sprays used -> it drives, no pump);
    # the auto-refill runs after the mission. Only a refill RUNNING now makes it wait: queued, straight after it.
    if str(_DISPATCH.get("state", "")).startswith("refilling"):
        with _dlock:
            if m not in _DISPATCH["queue"]:
                _DISPATCH["queue"].append(m)
        _dlog("%s -> %s: a refill is running - queued, it drives straight after the refill" % (who, m))
        return "queued"
    if _wc_due():
        _dlog("%s -> %s: refill due (%d of %d sprays%s) - driving NOW anyway, the refill runs after the mission"
              "%s (operator: never wait for a refill)"
              % (who, m, _WC["sprays"], WATER_SPRAYS_PER_TANK, ", M1 went first" if _WC.get("due_now") else "",
                 "; the tank is used up, so NO spray this run (never a dry pump)" if _tank_empty() else ""))
    with _dlock:
        if _DISPATCH["busy"]:
            if m not in _DISPATCH["queue"]:
                _DISPATCH["queue"].append(m)
            _dlog("%s -> %s: a mission is running - queued (driven to straight after the current marker)" % (who, m))
            return "queued"
        _DISPATCH["busy"] = True
    _dlog("%s -> %s" % (who, m))
    threading.Thread(target=_mission, args=(m,), daemon=True).start()
    return "started"


# ZONE ALERTS OVER WI-FI TOO (operator 2026-11-05 20:45: "make sure this never happens again ... it should
# auto-adapt, and auto-retry"). The radio path (zone node --ESP-NOW--> R1ESP --serial--> /fpms/alert) only works
# while FPMS_Net is on R1ESP's channel: at 19:02 the laptop joined a phone hotspot, FPMS_Net followed it to channel
# 6, every node showed rover_sent=false and Rover 1 heard nothing. The nodes ALSO report every 3 s over Wi-Fi to the
# Zones panel, on whatever channel FPMS_Net uses - so Rover 1 takes an alert from EITHER path: a node going OK ->
# ALERT there is dispatched exactly like a radio alert (zone 1 still asks Rover 2's zone1_owner). ONE alert = ONE
# dispatch: a zone is not dispatched again within ALERT_DEDUP_S, whichever path hears it second. A node already in
# alert when Cortex starts does not drive (no surprise drive after a restart) - Rover 2's dispatcher does the same.
ZONE_TO_R1 = {1: "M1", 3: "M3"}
ALERT_DEDUP_S = 45.0         # the same alert from the other path within this = not again
ZONE_POLL_S = 2.0
ZONE_STARTUP_S = 15.0        # after a Cortex start: let the Zones panel fill first
ZONE_RESERVE_S = 60.0        # LEVEL (operator 20:55 "there's an alert, it should go - no re-trigger"): still in alert
                             # this long after Rover 1 came back from serving it = serve it again ...
ZONE_MAX_SERVES = 0          # 0 = NO limit (operator 2026-12-02 18:05 "every 5 min, no limit"; 15:58-18:05 it was 1)
ZONE_REPEAT_S = 300.0        # operator 2026-12-02 18:05: while the alert STAYS on, Rover 1 goes again 5 min after its
                             # last START, until the sensor clears (replaces ZONE_RESERVE_S = 60 s after it came back)
ZONE_R2_HOLD_S = 150.0       # zone 1 handed to Rover 2 on a FRESH alert: Rover 2 acts on it (edge) - wait for its run
ZONE_FRESH_S = 15.0          # an alert younger than this is "fresh" (Rover 2's dispatcher saw the same edge)
_ZS = {}                     # zone -> {"since", "serves", "t", "who", "hold", "logged"}
_ZOFF = {}                   # zone -> when "silent - its alert counts as none" was last logged (2026-12-02 offline rule)
# The serve COUNT survives a Cortex restart (21:08: a restart reset "served 3 times" and a stuck sensor would have
# got 3 more runs): Rover 1's run times per zone are on disk; a zone still in alert after a restart that Rover 1
# served within ZONE_MEMORY_S counts as the SAME alert. Seeing the zone clear wipes its history.
ZONE_MEMORY_S = 6 * 3600.0       # 2026-12-02 one alert = one run: a restart is not a new alert (was 1200 s)
_ZSERVES_F = os.path.expanduser("~/Rover1-Build-20261019/zone_serves.json")


def _zserves_load():
    try:
        return {int(k): [float(t) for t in v] for k, v in json.load(open(_ZSERVES_F)).items()}
    except Exception:
        return {}


def _zserves_save(d):
    try:
        tmp = _ZSERVES_F + ".tmp"
        with open(tmp, "w") as f:
            json.dump({str(k): v for k, v in d.items()}, f)
        os.replace(tmp, _ZSERVES_F)
    except Exception:
        pass
_zlock = threading.Lock()


def _zone_rec(zone):
    return _ZS.setdefault(zone, {"since": None, "serves": 0, "t": 0.0, "who": None, "hold": 0.0, "logged": 0.0})


def _zone_mark(zone, res, fresh=True):
    if zone is None:
        return
    with _zlock:
        z = _zone_rec(zone)
        if res in ("started", "queued"):
            z.update(t=time.time(), who="R1")
            z["serves"] += 1
            d = _zserves_load()
            d[zone] = [t for t in d.get(zone, []) if time.time() - t < ZONE_MEMORY_S] + [time.time()]
            _zserves_save(d)
        elif res == "R2":
            z.update(t=time.time(), who="R2", hold=ZONE_R2_HOLD_S if fresh else ZONE_POLL_S * 2)


def _dispatch_alert_once(rec, via):
    """The RADIO path (R1ESP): one alert = one dispatch, whichever path hears it second."""
    try:
        zone = int(rec.get("zone"))
    except (TypeError, ValueError):
        zone = None
    if zone is not None:
        with _zlock:
            z = _ZS.get(zone)
            if z and z["t"] and time.time() - z["t"] < ALERT_DEDUP_S:
                _dlog("zone %s alert via %s - the same alert was handled %.0f s ago - not again"
                      % (zone, via, time.time() - z["t"]))
                return "dup"
    rec = dict(rec)
    rec["via"] = via
    res = _dispatch_alert(rec)
    _zone_mark(zone, res, fresh=True)
    return res


def _zone_level_watch():
    """Serve every zone 1 / 3 alert that is ACTIVE in the Zones panel (Wi-Fi - any FPMS_Net channel), not only the
    moment it starts: blocked (AUTO off, a run, a refill) = it waits and tries again; still in alert ZONE_REPEAT_S
    (5 min) after Rover 1's last START = again, no limit (operator 2026-12-02 18:05), until the sensor clears."""
    import sys as _sys
    t0, idle_since, was_busy, last_err = time.time(), time.time(), False, 0.0
    while True:
        time.sleep(ZONE_POLL_S)
        try:
            now = time.time()
            busy = bool(_DISPATCH["busy"])
            if was_busy and not busy:
                idle_since = now
            was_busy = busy
            if now - t0 < ZONE_STARTUP_S:
                continue
            zm = _sys.modules.get("cortex_panel_zones")
            nodes = (zm.state() or {}).get("nodes") if (zm is not None and hasattr(zm, "state")) else None
            if nodes is None:
                continue
            for n in nodes:
                try:
                    zone = int(n.get("zone"))
                except (TypeError, ValueError):
                    continue
                m = ZONE_TO_R1.get(zone)
                if m is None:
                    continue
                if n.get("online") is False:
                    # 2026-12-02 operator "offline = no alert": a node silent for the Zones panel's 65 s sends no
                    # rover. Its zone memory (the 5-min timer) is KEPT: back online still in alert = the same alert.
                    if n.get("alert") and now - _ZOFF.get(zone, 0.0) >= 300.0:
                        _ZOFF[zone] = now
                        _dlog("zone %d (%s) silent for %.0f s (offline) - its alert counts as NONE: Rover 1 is not "
                              "sent until the sensor reports again" % (zone, n.get("node"), float(n.get("age") or 0.0)))
                    continue
                _ZOFF.pop(zone, None)
                if not n.get("alert"):
                    with _zlock:
                        _ZS.pop(zone, None)                      # the alert is over
                        d = _zserves_load()
                        if d.pop(zone, None) is not None:
                            _zserves_save(d)
                    continue
                since = n.get("alert_since")
                with _zlock:
                    z = _zone_rec(zone)
                    if z["since"] != since:                      # a NEW alert (a radio dispatch of it may have come first)
                        recent = z["t"] and now - z["t"] < ALERT_DEDUP_S
                        z.update(since=since, serves=1 if (recent and z["who"] == "R1") else 0)
                        if not recent:
                            z.update(t=0.0, who=None)            # 2026-12-02: BEFORE the restore (it wiped its time)
                        if z["since"] is not None and not recent:
                            # after a restart the Zones panel restarts alert_since: if Rover 1 served this zone
                            # lately and it never showed clear, it is the same alert - count those runs
                            past = [t for t in _zserves_load().get(zone, []) if now - t < ZONE_MEMORY_S]
                            if past:
                                z.update(serves=len(past), t=max(past), who="R1")   # a restart keeps the 5 min
                    who, t_last, hold, serves = z["who"], z["t"], z["hold"], z["serves"]

                def wait(why):
                    with _zlock:
                        if now - _ZS.get(zone, {}).get("logged", 0.0) >= 60.0:
                            _ZS[zone]["logged"] = now
                            _dlog("zone %d (%s) still in alert - %s" % (zone, n.get("node"), why))
                if busy:
                    continue
                if zone == 1:
                    # Rover 2 TOOK this alert (its rule since 2026-11-05 21:07: zone 1 still on while Rover 1 refills /
                    # is blocked -> Rover 2 runs M1 once per alert): never send both rovers to one alert.
                    _zd = getattr(_sys.modules.get("cortex_panel_mission"), "ZD", None)
                    _zl = getattr(_zd, "z1_last", None)
                    try:
                        if _zl and since and float(_zl[0]) >= float(since) - 1.0 and now - float(_zl[0]) < ZONE_REPEAT_S:
                            wait("Rover 2 has this alert (it queued M1 %.0f s ago) - Rover 1 stays" % (now - float(_zl[0])))
                            continue
                    except (TypeError, ValueError, IndexError):
                        pass
                if who == "R1" and t_last and now - t_last < ZONE_REPEAT_S:
                    wait("Rover 1 started a run for it %.0f s ago - again at 5 min (every 5 min while the alert stays on)"
                         % (now - t_last))
                    continue
                if who == "R2" and t_last and now - t_last < hold:
                    continue
                if ZONE_MAX_SERVES and serves >= ZONE_MAX_SERVES:         # 0 = no limit
                    wait("Rover 1 already ran for this alert (one alert = one run) - a NEW alert sends it again")
                    continue
                if m in DISPATCH_ENABLED:                        # 2026-12-02: due to drive -> the auto-refill waits
                    _ZPEND.update(t=now, zone=zone)
                if not _AUTO["on"]:
                    wait("waiting for AUTO (it goes as soon as AUTO is on)")
                    continue
                if _DISPATCH["state"].startswith("refilling"):          # 2026-12-02: only a RUNNING refill
                    wait("a refill is running - it goes straight after it")
                    continue
                fresh = bool(since) and now - since < ZONE_FRESH_S
                res = _dispatch_alert({"zone": zone, "mission": m, "node": n.get("node"), "n": "zone",
                                       "via": "Zones panel" if fresh else "alert still active"})
                _zone_mark(zone, res, fresh=fresh)
        except Exception as e:                                 # noqa: BLE001
            if time.time() - last_err > 60.0:
                last_err = time.time()
                _dlog("zone alert watch error: %s" % e)


# ROVER 1 THINKING, FROM ITS OWN LOGS (operator 2026-11-05 21:15: "real logs of the rover thinking. Not numbers -
# where am I, what do I see? like Rover 2 has but better"). m3_pursuit writes every --go run to ~/m3_last_run.log
# line by line (_Tee, line-buffered); the refill does the same now (REFILL_CMD | tee ~/refill_last_run.log). ONE
# ssh `tail -F` reads both live; a line that matches a known moment becomes a first-person sentence (Rover 2's
# narrate.py idea, here live in Cortex for every run). The Map tab merges them into "Rover 1 thinking". Read-only:
# nothing on the rover changes, a missed line costs one sentence.
_MIND = {"lines": [], "n": 0, "last": "", "at": {}}
# 2026-12-02: -s 0.1 = insurance only. tail -F on R1 uses inotify (checked: the live tail holds an inotify fd) and
# m3_pursuit writes its log line-buffered, so lines already arrive at once; -s matters only if tail ever falls
# back to polling (default 1 s).
_MIND_TAIL = "tail -s 0.1 -n0 -F ~/m3_last_run.log ~/refill_last_run.log 2>/dev/null"


def _mcm(mm):
    mm = abs(float(mm))
    return ("about %d cm" % max(10, int(round(mm / 100.0)) * 10)) if mm < 1000 else ("about %.1f m" % (round(mm / 100.0) / 10.0))


def _mdir(deg):
    d = float(deg)
    a = abs(d)
    if a <= 3:
        return "dead ahead"
    if a <= 20:
        return "slightly to my %s" % ("left" if d > 0 else "right")
    if a <= 65:
        return "ahead to my %s" % ("left" if d > 0 else "right")
    return "on my %s" % ("left" if d > 0 else "right")


def _mturn(deg):
    d = float(deg)
    return "%d° to the %s" % (round(abs(d)), "left" if d > 0 else "right")


def _mstart(m):
    t = m.group(1)
    return "Heading home." if t == "HOME" else "Starting %s - planning my way there." % t


MIND_RULES = [
    # (regex, sentence-maker, throttle seconds or 0)
    (r"^# m3_pursuit (M\d|HOME)\b", _mstart, 0),
    (r"using the PINNED goal for (M\d)", lambda m: "I know a proven route to %s - checking it against what my LiDAR sees now." % m.group(1), 0),
    (r"route: PINNED, re-verified: clearance (\d+) mm", lambda m: "The route is clear - I'll pass %s from everything." % _mcm(m.group(1)), 0),
    (r"VERDICT: one fluid motion reaches (M\d) safely", lambda m: "My simulation says one smooth curve gets me to %s. Going." % m.group(1), 0),
    (r"the pinned goal for (M\d) was REJECTED by this scan: (.*)", lambda m: "My usual spot at %s looks blocked (%s)." % (m.group(1), m.group(2)[:60]), 0),
    (r"no goal near (M\d) is reachable", lambda m: "I can't find a safe way to %s right now - something is in the way, so I'm not moving." % m.group(1), 0),
    (r"run-in: turn ([+-]?\d+) deg in place", lambda m: "First I turn %s to line up with my route." % _mturn(m.group(1)), 0),
    (r"LIVE HOMING on EARLY .*?(\d+) mm from the marker", lambda m: "I can see the M3 box with my LiDAR, %s away - curving straight onto it." % _mcm(m.group(1)), 0),
    (r"LIVE HOMING on at .*?(\d+) mm from the marker", lambda m: "Close to the marker - steering onto the box itself now.", 0),
    (r"HOMING \((LiDAR|camera)\): box middle ([+-][\d.]+) deg, (\d+) mm", lambda m: "The box is %s, %s to go (my %s sees it)." % (_mdir(m.group(2)), _mcm(m.group(3)), m.group(1)), 4),
    (r"^\s+arrived: (\d+) mm from goal", lambda m: "Arrived at my stopping point.", 0),
    (r"DOCKING - .*?(\d+) mm ahead", lambda m: "Something is just ahead, %s - slowing right down to dock." % _mcm(m.group(1)), 3),
    (r"DOCKED - (\d+) mm ahead of the scanner = (\d+) mm from the nose", lambda m: "Docked - my nose is %s from it." % _mcm(m.group(2)), 0),
    (r"CENTRE \d: the box middle is ([+-][\d.]+) deg", lambda m: ("Lining my nose up with the box (%s)." % _mturn(m.group(1))) if abs(float(m.group(1))) > 2.5 else "My nose is lined up with the box.", 0),
    (r"^\s+centred\s*$", lambda m: "Centred on the box.", 0),
    (r"keeping this heading", lambda m: "I can't see the box clearly after turning - keeping my heading rather than guessing.", 0),
    (r"backing off (\d+) mm before turning", lambda m: "Too close to turn - backing off a little first.", 0),
    (r"turn: WRONG WAY", lambda m: "I'm turning the wrong way - stopping that turn.", 0),
    (r"STALLED", lambda m: "One side of my wheels is stuck - pushing harder.", 10),
    (r"STOP - all four wheels read 0", lambda m: "My wheels aren't reporting - stopping to be safe.", 0),
    (r"back-off STOP: something within (\d+) mm behind", lambda m: "Something is behind me - I stopped backing up.", 5),
    (r"STOP: something (\d+) mm (ahead of|behind) the scanner", lambda m: "Stopped - something is %s %s." % (_mcm(m.group(1)), "ahead" if m.group(2).startswith("ahead") else "behind me"), 5),
    (r"REFUSING to drive: (.*)", lambda m: "I won't drive: %s." % m.group(1)[:80], 0),
    (r"RETRACE: the (M\d) run", lambda m: "Going home along the exact track I came in on.", 0),
    (r"--- close on HOME", lambda m: "Nearly home - lining up on my spot.", 20),
    (r"HOME: final pose .*?= ([+-]\d+) mm x, ([+-]\d+) mm y", lambda m: "Parked %s from my exact HOME spot." % _mcm((float(m.group(1)) ** 2 + float(m.group(2)) ** 2) ** 0.5), 0),
    (r"believing the GYRO", lambda m: "My LiDAR lost the room after that turn - steering by my gyro until it finds it again.", 10),
    (r"NO ACCEPTED (LiDAR )?FIX", lambda m: "My LiDAR can't match the room for a moment - trusting my gyro.", 10),
    (r"lock warning: (.*)", lambda m: "My position is shaky: %s." % m.group(1)[:60], 15),
    (r"guard saw \d+ returns: (\d+)\.\.\d+ mm ahead", lambda m: "I see something %s ahead of me." % _mcm(m.group(1)), 5),
    # --- the water refill
    (r"^\s+FAIL (.*)", lambda m: "Pre-flight check failed: %s." % m.group(1)[:80], 0),
    (r"^0\. arm to rest", lambda m: "Water refill - arm to rest first.", 0),
    (r"^1\. turn 90 RIGHT to the water", lambda m: "Turning right toward the water bowl.", 0),
    (r"bowl face \d+ mm ahead of the scanner .*?nose (\d+) mm from it -> forward (\d+) mm", lambda m: "I can see the water bowl, %s from my nose - driving %s to it." % (_mcm(m.group(1)), _mcm(m.group(2))), 0),
    (r"AIM \d: the bowl centre is [+-]?\d+ mm (left|right)", lambda m: "The bowl is a little to my %s - aiming at its middle." % m.group(1), 0),
    (r"waiting for the camera", lambda m: "My camera dropped out - waiting for it to come back.", 0),
    (r"^3\. arm ALL THE WAY DOWN", lambda m: "Lowering my arm into the water.", 0),
    (r"^4\. refill", lambda m: "Pumping water into my tank...", 0),
    (r"refill: pump ON then OFF - confirmed", lambda m: "Tank filled.", 0),
    (r"^5\. arm UP", lambda m: "Arm up, out of the water.", 0),
    (r"^6\. back \d+ mm", lambda m: "Backing away from the bowl.", 0),
    (r"^7\. turn 90 LEFT", lambda m: "Turning back to face the arena.", 0),
    (r"RETURN: straight back onto HOME", lambda m: "Reversing straight back onto HOME.", 0),
    (r"^8\. prime the spray line", lambda m: "Priming my spray line.", 0),
    (r"NOT driving the return: (.*?)(?: - stopped here.*)?$", lambda m: "I'm not driving home: %s - I need a hand." % m.group(1)[:70], 0),
    (r"ABORTING", lambda m: "Something's not right - stopping the refill.", 0),
    (r"gyro turn [+-][\d.]+ deg \(([^)]*)\): turned [+-][\d.]+ \((WRONG WAY|NOT TURNING)", lambda m: "My turn (%s) didn't happen as planned - %s." % (m.group(1), m.group(2).lower()), 0),
]
_MIND_RX = [(re.compile(rx), fn, thr) for rx, fn, thr in MIND_RULES]


def _mind_say(text, key=None, thr=0.0):
    now = time.time()
    if text == _MIND["last"]:
        return
    if thr and key is not None and now - _MIND["at"].get(key, 0.0) < thr:
        return
    _MIND["at"][key] = now
    _MIND["last"] = text
    _MIND["n"] += 1
    _MIND["lines"] = (_MIND["lines"] + [[_MIND["n"], time.strftime("%H:%M:%S"), text]])[-60:]


# 2026-11-21 operator: "It announced it was going then just stayed there for 12 seconds. Immediately after it announces,
# it should go." - the rover plans for ~8-10 s after the button (survey + route + the start fix). The going-to line is
# now said when the mission log shows the WHEELS starting (or the refusal: then nothing is said).
_MOVE_MARKS = ("--- run-in alignment turn", "--- driving (pure pursuit)", "STEP FIRST:", "--- leg 1/")
_MOVE_EVT = {"t": 0.0, "refused": 0.0}


def _mind_line(line):
    if any(k in line for k in _MOVE_MARKS):
        _MOVE_EVT["t"] = time.time()
    elif "REFUSING" in line:
        _MOVE_EVT["refused"] = time.time()
    for i, (rx, fn, thr) in enumerate(_MIND_RX):
        m = rx.search(line)
        if m:
            try:
                t = fn(m)
            except Exception:
                t = None
            if t:
                _mind_say(t, i, thr)
            return


def _mind_reader():
    ssh = SSH[:-1] + ["-o", "ServerAliveInterval=5", "-o", "ServerAliveCountMax=3"] + SSH[-1:]
    while True:
        try:
            p = subprocess.Popen(ssh + [_MIND_TAIL], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
            for line in p.stdout:
                if line.startswith("==> "):
                    continue
                _mind_line(line.rstrip("\n"))
            p.wait()
        except Exception:
            pass
        time.sleep(5)


def _alert_reader():
    ssh = SSH[:-1] + ["-o", "ServerAliveInterval=5", "-o", "ServerAliveCountMax=3"] + SSH[-1:]
    while True:
        try:
            p = subprocess.Popen(ssh + [_ALERT_TAP], stdout=subprocess.PIPE,
                                 stderr=subprocess.DEVNULL, text=True)
            _dlog("listening for sensor alerts on the rover")
            for line in p.stdout:
                line = line.strip()
                if not line.startswith("{"):
                    continue
                try:
                    rec = json.loads(line)
                except Exception:
                    continue
                _dispatch_alert_once(rec, "radio (R1ESP)")
            p.wait()
            _dlog("alert stream ended - reconnecting")
        except Exception as e:
            _dlog("alert stream error: %s" % e)
        time.sleep(5)


_TAP_LOCK = None


def _dispatch_start():
    global _TAP_LOCK
    with _dlock:
        if _DISPATCH["started"]:
            return
        _DISPATCH["started"] = True
    # ONE LISTENER PER LAPTOP (2026-10-25 review): a second panel_map (cortex_core
    # --selftest / --once, reload_panels) started its own tap, whose remote pkill
    # killed the live one - alerts were lost. The first process to take this lock
    # owns the tap. subprocess closes inherited fds, so the ssh never holds it.
    import fcntl
    try:
        f = open("/tmp/fpms-cortex-alert-tap.lock", "w")
        fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        _TAP_LOCK = f
    except OSError:
        # 2026-11-15 (WORKING R2 review): giving up ONCE left a restarted Cortex without the listener, the
        # auto-refill, the zone watch and the mind reader for good whenever the OLD process still held the lock for
        # a moment (a restart overlap). Keep trying in the background; the first to get it owns the tap.
        _dlog("another Cortex process owns the sensor-alert listener - waiting for it (retry every 5 s)")
        threading.Thread(target=_tap_lock_retry, daemon=True).start()
        return
    _tap_start_threads()


def _tap_lock_retry():
    global _TAP_LOCK
    import fcntl
    while _TAP_LOCK is None:
        time.sleep(5.0)
        try:
            f = open("/tmp/fpms-cortex-alert-tap.lock", "w")
            fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            continue
        _TAP_LOCK = f
        _dlog("the sensor-alert listener lock is free now - this Cortex owns it")
        _tap_start_threads()
        return


def _tap_start_threads():
    threading.Thread(target=_alert_reader, daemon=True).start()
    threading.Thread(target=_water_auto, daemon=True).start()     # same owner as the listener: ONE auto-refill
    threading.Thread(target=_zone_level_watch, daemon=True).start()   # zone alerts over Wi-Fi, served while active
    threading.Thread(target=_mind_reader, daemon=True).start()        # Rover 1 thinking, from its own live logs
    threading.Thread(target=_announce_watch, daemon=True).start()     # zone alerts -> recorded announcements
    threading.Thread(target=_mux_keeper, name="r1-mux", daemon=True).start()   # 2026-12-02 Rover 1 leg connection



# ---- SPEAKER + ZONE ANNOUNCEMENTS (2026-11-09, operator) -----------------------------------------------------------
# Rover 1 carries a Jabra SPEAK 410 (USB). It plays PRERECORDED clips only ("NOT AI, just simple prerecorded"):
# fpms-speaker.service on the rover takes commands on UDP 8796 ("<clip>", "queue <clip>", "stop", "volume N",
# "estop"). Clips live in ~/rover1-sounds on the laptop (the master copy) and ~/sounds on the rover.
# - the dashboard records a line with the browser microphone -> act_speak_upload -> click-free 48 kHz WAV -> rover
#   -> played at once ("record stuff, and it says it");
# - a NEW alert from zone N announces zoneN_en then zoneN_es, if they are recorded (operator: EN + ES);
# - the offline voice commands (fpms-voice on the laptop) report what they heard through act_voice_event.
SPK_PORT = 8796
SOUNDS_DIR = os.path.expanduser("~/rover1-sounds")
_SPK_F = os.path.expanduser("~/Rover1-Build-20261019/speaker_state.json")
_SPK = {"announce": True, "volume": 70, "voice_on": True, "heard": [], "last_announce": {}, "muted": False}
try:
    _SPK.update({k: v for k, v in json.load(open(_SPK_F)).items() if k in ("announce", "volume", "voice_on")})
except Exception:
    pass
_CLIP_RX = re.compile(r"^[A-Za-z0-9_\-]{1,40}$")
ANNOUNCE_GAP_S = 30.0
_ANN_LOCK = threading.Lock()   # one zone announcement per alert, whichever of the watcher / the mission gets there first


def _zone_alerting(zone):
    """True if a node for `zone` is IN ALERT in the Zones panel right now."""
    import sys as _sys
    zm = _sys.modules.get("cortex_panel_zones")
    try:
        nodes = ((zm.state() or {}).get("nodes") or []) if (zm is not None and hasattr(zm, "state")) else []
        return any(str(n.get("zone")) == str(zone) and n.get("alert") and n.get("online") is not False
                   for n in nodes)                     # 2026-12-02: an offline node's alert counts as none
    except Exception:                                          # noqa: BLE001
        return False


def _mission_announce(mission, source):
    """OPERATOR 2026-11-15 "alert line, then go": a mission a ZONE ALERT started (or one that starts while its zone is
    in alert) first lets the zone's alert line play in full (EN + ES) - the watcher's, or here if it has not played -
    and QUEUES the going-to lines after it (they used to cut it off: a plain clip clears the speaker's queue). Every
    other mission: the 11-13 behaviour, said at once."""
    m = mission.lower()
    if mission not in ("M1", "M3"):     # 2026-11-28 operator "it shouldn't announce M2": Rover 1 runs M1/M3 only
        return "not a Rover 1 mission - no announce"
    zone = {"M1": 1, "M3": 3}.get(mission)
    if zone is not None and _SPK.get("announce") and (source == "SENSOR" or _zone_alerting(zone)):
        with _ANN_LOCK:
            if time.time() - _SPK["last_announce"].get(str(zone), 0) > ANNOUNCE_GAP_S:
                _announce(zone, "alert -> Rover 1 goes to %s" % mission)
        _spk_send("queue go_%s_en" % m, wait=0.2)
        _spk_send("queue go_%s_es" % m, wait=0.2)
        return "after the alert line"
    _spk_send("go_%s_en" % m, wait=0.2)
    _spk_send("queue go_%s_es" % m, wait=0.2)
    return "at once"


def _spk_save():
    try:
        json.dump({k: _SPK[k] for k in ("announce", "volume", "voice_on")}, open(_SPK_F, "w"))
    except Exception:
        pass


def _spk_send(cmd, wait=0.8, force=False):
    """One command to the rover's speaker (UDP). The reply (its state) or None when it does not answer.

    SILENCE (2026-11-29, operator "a button to silence the rover during missions and water refill"): while muted, drop
    every ANNOUNCEMENT (a clip / a queued clip) so the rover stays quiet through a mission or a refill. Control still
    passes (stop, volume), and force=True lets explicit speech (the slogan, a typed message) through regardless."""
    if _SPK.get("muted") and not force and not (cmd == "stop" or cmd.startswith("volume")):
        return {"muted": True}
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(wait)
    try:
        s.sendto(cmd.encode(), (_resolve() or ROVER_FALLBACK_IP, SPK_PORT))
        return json.loads(s.recvfrom(2048)[0].decode())
    except Exception:
        return None
    finally:
        s.close()


def _clip_names():
    try:
        return sorted({os.path.splitext(f)[0] for f in os.listdir(SOUNDS_DIR) if f.lower().endswith((".wav", ".mp3"))})
    except Exception:
        return []


# ---- SITES (2026-11-09, operator: "the rover can work in ANY setup, ANY environment ... I click a coordinate on the
# map and that's the coordinate"). The rover's scripts/site_tool.py owns ~/.fpms_zones.json and ~/.fpms_sites/.
SITE_TOOL = ("source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=21 "
             "FASTRTPS_DEFAULT_PROFILES_FILE=/etc/fpms/fastdds-udp-only.xml; "
             "python3 ~/ros2_ws/src/fpms_rover1/scripts/site_tool.py ")
SITE_HOME = (186.0, 245.0)      # Rover 1's HOME in arena mm, facing +y: "forward" = +y, "right" = +x


def _site_call(args):
    import shlex
    st = _DISPATCH.get("state") or "idle"
    if args and args[0] != "get" and (_DISPATCH.get("busy") or not st.startswith("idle")):
        return {"ok": False, "why": "a mission is running (%s) - change the site when Rover 1 is idle" % st}
    try:
        r = subprocess.run(SSH + [SITE_TOOL + " ".join(shlex.quote(str(a)) for a in args)],
                           capture_output=True, text=True, timeout=20)
        line = [l for l in (r.stdout or "").splitlines() if l.startswith("{")]
        res = json.loads(line[-1]) if line else {"ok": False, "why": (r.stderr or "no answer")[-160:]}
    except Exception as e:
        res = {"ok": False, "why": "Rover 1 did not answer: %s" % e}
    if args and args[0] != "get":
        _zones_from_rover(force=True)
        if res.get("ok"):
            _dlog("SITE: %s" % (res.get("detail") or " ".join(map(str, args))))
    return res


def act_site_get(params):
    return _site_call(["get"])


def act_site_set(params):
    """{name, x, y} arena mm (a click), or {name, forward, right} mm from HOME as the rover faces (the tape)."""
    p = params or {}
    try:
        if "forward" in p:
            x = SITE_HOME[0] + float(p.get("right") or 0)
            y = SITE_HOME[1] + float(p["forward"])
            p["how"] = "tape %.0f fwd %.0f right" % (float(p["forward"]), float(p.get("right") or 0))
        else:
            x, y = float(p["x"]), float(p["y"])
    except (KeyError, TypeError, ValueError):
        return {"ok": False, "why": "numbers in mm, please"}
    return _site_call(["set", str(p.get("name", "")).upper(), "%.1f" % x, "%.1f" % y, str(p.get("how", "click"))])


def act_site_here(params):
    return _site_call(["here", str((params or {}).get("name", "")).upper()])


def act_site_carry(params):
    return _site_call(["carry", "on" if (params or {}).get("on") else "off"])


def act_site_clear(params):
    return _site_call(["clear", str((params or {}).get("name", "")).upper()])


def act_site_new(params):
    p = params or {}
    return _site_call(["new", str(p.get("name", "")), "open" if p.get("open", True) else "carpet"])


def act_site_save(params):
    return _site_call(["save", str((params or {}).get("name", ""))])


def act_site_load(params):
    return _site_call(["load", str((params or {}).get("name", ""))])


def act_site_settings(params):
    p = {k: v for k, v in (params or {}).items() if k in ("start_lock_min", "bounds", "range_mm")}
    return _site_call(["settings", json.dumps(p)])


def act_speak(params):
    clip = str((params or {}).get("clip", "")).strip()
    if not _CLIP_RX.match(clip) or clip not in _clip_names():
        return {"ok": False, "why": "no clip named %r - record it first" % clip}
    r = _spk_send(("queue " if (params or {}).get("queue") else "") + clip)
    if r is None:
        return {"ok": False, "why": "Rover 1's speaker does not answer (is Rover 1 on?)"}
    return {"ok": True, "detail": "playing %s" % clip}


def act_speak_stop(params):
    r = _spk_send("stop")
    return {"ok": r is not None, "detail": "speaker stopped" if r is not None else "", "why": "no answer from the speaker"}


def act_mute(params):
    """SILENCE TOGGLE (operator 2026-11-29: "a button to silence the rover during missions and water refill"). Muted =
    the rover plays NO announcements (mission / refill / zone chatter) and whatever is mid-sentence is cut off now;
    explicit speech (the slogan, a typed message) still goes through. No param toggles; {"on": true/false} sets it."""
    p = params or {}
    want = bool(p["on"]) if "on" in p else not _SPK.get("muted")
    _SPK["muted"] = want
    if want:
        _spk_send("stop", force=True)   # cut off anything playing right now
    _dlog("SPEAKER: %s by the operator" % ("SILENCED - no mission/refill announcements until unsilenced" if want else "voice back on"))
    return {"ok": True, "muted": want,
            "detail": "Rover 1 silenced - no speaking during missions or refill (the slogan still works)" if want
                      else "Rover 1 voice back on"}


def act_speak_volume(params):
    v = max(0, min(100, int(float((params or {}).get("volume", 70)))))
    _SPK["volume"] = v
    _spk_save()
    r = _spk_send("volume %d" % v)
    return {"ok": r is not None, "detail": "volume %d %%" % v, "why": "no answer from the speaker"}


COMMUNITY_VOICES = {"en": "en_US-ryan-high.onnx", "es": "es_MX-ald-medium.onnx"}   # clear male voices (en 'ryan', es 'ald')
PIPER_PY = os.path.expanduser("~/fpms-voice/tts-venv/bin/python")
PIPER_VOICES = os.path.expanduser("~/fpms-voice/tts-voices")
PIPER_BIN = [PIPER_PY, "-m", "piper"]

# THE FPMS SLOGAN VOICE (2026-11-29, operator: espeak was "a weird voice" -> wanted "a masculine clear deep
# voice"). The slogan is a FIXED line, so it is rendered ONCE with Piper's DEEP male 'alan' (median ~95 Hz vs
# ryan's ~134) and cached - high quality, zero render cost, and distinct branded delivery for the slogan button.
SLOGAN_VOICE = "en_GB-alan-medium.onnx"
SLOGAN_TEXT = "think globally act locally protect communities and culture"
SLOGAN_WAV = os.path.expanduser("~/fpms-voice/cache/slogan_en.wav")


def _norm_say(s):
    return re.sub(r"[^a-z0-9 ]", "", str(s).lower()).strip()


def _is_slogan(text):
    return _norm_say(text) == SLOGAN_TEXT


def _piper_wav(text, onnx, wav, length_scale=1.05):
    """Render text -> WAV with neural Piper. True on success; False if Piper or the model is missing / errors,
    so the caller can fall back to espeak-ng and a message is never silently dropped. length_scale > 1 slows the
    delivery slightly for a measured, clearer read."""
    if not (os.path.exists(PIPER_PY) and os.path.exists(onnx)):
        return False
    try:
        r = subprocess.run(PIPER_BIN + ["-m", onnx, "--length-scale", str(length_scale), "-f", wav],
                           input=text, capture_output=True, text=True, timeout=60)
        return r.returncode == 0 and os.path.exists(wav) and os.path.getsize(wav) > 2000
    except Exception:                                        # noqa: BLE001
        return False
TRANSLATE_PY = os.path.expanduser("~/fpms-translate/venv/bin/python")   # offline NLLB-200 (2026-11-18)
TO_EN = os.path.expanduser("~/fpms-translate/to_en.py")


NOGO_LOCAL = os.path.expanduser("~/Rover1-Build-20261019/nogo.json")
_NOGO = {"areas": None}


def _nogo_load():
    if _NOGO["areas"] is None:
        try:
            _NOGO["areas"] = json.load(open(NOGO_LOCAL)).get("areas") or []
        except Exception:
            _NOGO["areas"] = []
    return _NOGO["areas"]


def act_nogo_set(params):
    """COMMUNITY TAB (2026-11-18, operator: "avoid certain areas"): the no-go rectangles [[x0, y0, x1, y1], ...] (arena mm).
    Kept on the laptop and written to Rover 1's ~/.fpms_nogo.json, which every planner routes around (m3_pursuit
    nogo_points). An empty list clears them."""
    areas = []
    for a in (params or {}).get("areas") or []:
        try:
            x0, y0, x1, y1 = [float(v) for v in a[:4]]
        except Exception:
            return {"ok": False, "why": "an area is 4 numbers: x0, y0, x1, y1 (mm)"}
        if abs(x1 - x0) < 40 or abs(y1 - y0) < 40:
            continue                                         # a click, not a rectangle
        if not all(-300 <= v <= 2300 for v in (x0, y0, x1, y1)):
            return {"ok": False, "why": "that area is off the arena"}
        areas.append([round(min(x0, x1)), round(min(y0, y1)), round(max(x0, x1)), round(max(y0, y1))])
    areas = areas[:12]
    body = json.dumps({"areas": areas, "saved": time.strftime("%Y-%m-%d %H:%M:%S")})
    try:
        r = subprocess.run(SSH + ["cat > ~/.fpms_nogo.json.tmp && mv ~/.fpms_nogo.json.tmp ~/.fpms_nogo.json && echo saved"],
                           input=body, capture_output=True, text=True, timeout=20)
    except Exception as e:                                   # noqa: BLE001
        return {"ok": False, "why": "Rover 1 not reachable: %s" % e}
    if "saved" not in (r.stdout or ""):
        return {"ok": False, "why": "Rover 1 did not take it: %s" % (r.stderr or r.stdout or "")[-120:]}
    try:
        with open(NOGO_LOCAL, "w") as f:
            f.write(body)
    except OSError:
        pass
    _NOGO["areas"] = areas
    _dlog("NO-GO AREAS: %d set (%s)" % (len(areas), areas))
    return {"ok": True, "detail": "%d no-go area(s) - every route now goes around them" % len(areas), "areas": areas}


FIRE_STEP_MM = 250.0          # burst spacing along a drawn fireline
FIRE_BURST_MS = 1000          # one burst; a tank is WATER_SPRAYS_PER_TANK x SPRAY_MS (2 x 4 s)
FIRE_MAX_BURSTS = 8


def _fire_points(pts):
    """Burst points every FIRE_STEP_MM along the polyline, its start and end included."""
    out, carry = [tuple(pts[0])], 0.0
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        seg = math.hypot(x1 - x0, y1 - y0)
        if seg < 1.0:
            continue
        d = FIRE_STEP_MM - carry
        while d <= seg:
            out.append((x0 + (x1 - x0) * d / seg, y0 + (y1 - y0) * d / seg))
            d += FIRE_STEP_MM
        carry = seg - (d - FIRE_STEP_MM)
    if math.hypot(out[-1][0] - pts[-1][0], out[-1][1] - pts[-1][1]) > 0.4 * FIRE_STEP_MM:
        out.append(tuple(pts[-1]))
    return out


def act_fireline(params):
    """COMMUNITY TAB FIRELINE (see FIRE_*): drive along the drawn line spraying a burst at each point, then HOME."""
    raw = (params or {}).get("points") or []
    try:
        pts = [(float(q[0]), float(q[1])) for q in raw][:20]
    except Exception:
        return {"ok": False, "why": "points are [x, y] pairs in mm"}
    if len(pts) < 2:
        return {"ok": False, "why": "draw at least two points"}
    if not all(-100 <= x <= 1400 and -100 <= y <= 2050 for x, y in pts):
        return {"ok": False, "why": "the line leaves the arena"}
    bad = _blocked()
    if bad:
        return bad
    _wc_load()
    left_ms = max(0, WATER_SPRAYS_PER_TANK - int(_WC["sprays"])) * SPRAY_MS
    if R1_ALWAYS_SPRAY:                                  # 2026-12-02 operator: always spray, even when the count is empty
        left_ms = max(left_ms, FIRE_MAX_BURSTS * FIRE_BURST_MS)
    can = min(FIRE_MAX_BURSTS, left_ms // FIRE_BURST_MS)
    if can < 1:
        return {"ok": False, "why": "the tank is used up - refill first (never spray a dry tank)"}
    bursts = _fire_points(pts)
    cut = len(bursts) > can
    bursts = bursts[:can]
    with _dlock:
        if _DISPATCH["busy"]:
            return {"ok": False, "why": "a mission is running (%s)" % _DISPATCH["state"]}
        _DISPATCH["busy"] = True
        _DISPATCH["state"] = "fireline: %d bursts" % len(bursts)
        gen0 = _CANCEL["gen"]
    _dlog("FIRELINE (Community tab): %d burst(s) of %d ms, %.0f mm apart%s: %s" % (
        len(bursts), FIRE_BURST_MS, FIRE_STEP_MM, " - CUT to the water left" if cut else "",
        [(round(x), round(y)) for x, y in bursts]))

    def run():
        used_ms, done, why = 0, 0, None
        try:
            for i, (x, y) in enumerate(bursts):
                if _CANCEL["gen"] != gen0 or not _AUTO["on"]:
                    why = "STOP / AUTO off"
                    break
                _DISPATCH["state"] = "fireline: point %d of %d" % (i + 1, len(bursts))
                r = act_drive({"target": "GOTO", "x": x, "y": y, "spray_ms": FIRE_BURST_MS, "keep": i > 0, "_gen": gen0})
                sp = r.get("spray") or {}
                if sp.get("on"):
                    used_ms += int(sp.get("ran_ms") or FIRE_BURST_MS)
                    done += 1
                _dlog("  fireline point %d/%d (%.0f, %.0f): %s, %s" % (
                    i + 1, len(bursts), x, y, "REACHED" if r.get("reached") else "NOT reached",
                    "sprayed" if sp.get("on") else "no spray (%s)" % (sp.get("refused") or "not reached")))
                if not (r.get("ok") and r.get("reached")):
                    why = "point %d not reached: %s" % (i + 1, str(r.get("final") or r.get("why"))[:100])
                    break
            for _ in range(int(math.ceil(used_ms / float(SPRAY_MS))) if used_ms else 0):
                _wc_spray("FIRELINE")
            if _CANCEL["gen"] == gen0 and _AUTO["on"]:
                _DISPATCH["state"] = "fireline: %d burst(s) sprayed - driving HOME" % done
                h = act_drive({"target": "HOME", "_gen": gen0})
                home = "HOME" if h.get("ok") else "HOME NOT reached: %s" % str(h.get("final") or h.get("why"))[:90]
            else:
                home = "stopped - not driving HOME"
            _dlog("FIRELINE done: %d of %d burst(s) sprayed%s; %s" % (done, len(bursts), " (%s)" % why if why else "", home))
            _DISPATCH["state"] = "idle - fireline: %d of %d bursts; %s" % (done, len(bursts), home)
        except Exception as e:                               # noqa: BLE001
            _DISPATCH["state"] = "idle - fireline error: %s" % e
        finally:
            with _dlock:
                _DISPATCH["busy"] = False
            _WATER_KICK.set()
    threading.Thread(target=run, daemon=True).start()
    return {"ok": True, "bursts": len(bursts), "points": [[round(x), round(y)] for x, y in bursts],
            "detail": "Rover 1 will spray %d burst(s) along the line%s" % (
                len(bursts), " - only the first %d: that is the water left" % len(bursts) if cut else "")}


def act_goto(params):
    """COMMUNITY TAB (2026-11-18, operator: "tell it to go to certain areas"): drive Rover 1 to an arena point and leave
    it there ("Back home" brings it back). The AUTO interlock and the one-drive rule apply, as for any drive."""
    p = params or {}
    try:
        x, y = float(p["x"]), float(p["y"])
    except Exception:
        return {"ok": False, "why": "give x and y in mm"}
    if not (-100 <= x <= 1400 and -100 <= y <= 2050):
        return {"ok": False, "why": "that point is off the arena"}
    bad = _blocked()
    if bad:
        return bad
    with _dlock:
        if _DISPATCH["busy"]:
            return {"ok": False, "why": "a mission is running (%s)" % _DISPATCH["state"]}
        _DISPATCH["busy"] = True
        _DISPATCH["state"] = "driving to the area (%.0f, %.0f)" % (x, y)
        gen0 = _CANCEL["gen"]
    _dlog("GOTO (Community tab): driving to (%.0f, %.0f)" % (x, y))

    def run():
        try:
            r = act_drive({"target": "GOTO", "x": x, "y": y, "_gen": gen0})
            _dlog("GOTO: %s - %s" % ("arrived" if r.get("ok") else "NOT done", r.get("final") or r.get("why")))
            _DISPATCH["state"] = "idle" if r.get("ok") else "idle - did not reach the area: %s" % str(r.get("why") or r.get("final"))[:100]
        except Exception as e:                               # noqa: BLE001
            _DISPATCH["state"] = "idle - goto error: %s" % e
        finally:
            with _dlock:
                _DISPATCH["busy"] = False
    threading.Thread(target=run, daemon=True).start()
    return {"ok": True, "detail": "Rover 1 is driving to (%.0f, %.0f)" % (x, y)}


def act_say_text(params):
    """COMMUNITY TAB (2026-11-18, operator: "send messages to rovers" -> "Rover speaks it"): typed text -> Piper on the
    laptop -> Rover 1's speaker, via the same path as a recorded clip. lang picks the voice (en / es; others use en)."""
    import base64, tempfile
    p = params or {}
    text = " ".join(str(p.get("text", "")).split())[:300]
    if not text:
        return {"ok": False, "why": "type a message first"}
    lang = str(p.get("lang", "en")).lower()[:2]
    nllb, said_en = str(p.get("nllb", "")), None
    if lang not in COMMUNITY_VOICES and re.match(r"^[a-z]{3}_[A-Z][a-z]{3}$", nllb) and nllb != "eng_Latn":
        # 2026-11-18: Rover 1 has English + Spanish voices only - a message typed in any other Community-tab language is
        # translated into English OFFLINE (NLLB-200, ~5 s) and spoken in English
        try:
            r = subprocess.run([TRANSLATE_PY, TO_EN, nllb], input=text, capture_output=True, text=True, timeout=60,
                               env=dict(os.environ, HF_HUB_OFFLINE="1"))
            said_en = " ".join((r.stdout or "").split())[:300]
        except Exception:                                    # noqa: BLE001
            said_en = ""
        if not said_en:
            return {"ok": False, "why": "Rover 1 speaks English and Spanish - this message could not be translated"}
        _dlog("COMMUNITY MESSAGE translated %s -> English: %s" % (nllb, said_en[:120]))
        text, lang = said_en, "en"
    voice = COMMUNITY_VOICES.get(lang, COMMUNITY_VOICES["en"])
    with tempfile.NamedTemporaryFile(suffix=".wav", delete=False) as f:
        wav = f.name
    try:
        # NEURAL VOICE (2026-11-29): the SLOGAN speaks with the deep male 'alan' from a clip cached once (zero
        # render cost for the fixed line); every other message uses the clear male voice for its language. espeak-ng
        # is only the never-silent fallback if Piper is missing - and even then deepened a touch (-p 25).
        ok_wav = False
        if _is_slogan(text) and lang == "en" and os.path.exists(SLOGAN_WAV):
            import shutil as _sh
            _sh.copy(SLOGAN_WAV, wav)
            ok_wav = True
        if not ok_wav:
            onnx = os.path.join(PIPER_VOICES, SLOGAN_VOICE if (_is_slogan(text) and lang == "en") else voice)
            ok_wav = _piper_wav(text, onnx, wav)
        if not ok_wav:
            subprocess.run(["espeak-ng", "-v", (lang if lang in ("en", "es") else "en"), "-p", "25", "-s", "150",
                            "-w", wav, text], capture_output=True, text=True, timeout=60)
        if not os.path.exists(wav) or os.path.getsize(wav) < 2000:
            return {"ok": False, "why": "the voice could not say it"}
        data = base64.b64encode(open(wav, "rb").read()).decode()
    finally:
        try:
            os.unlink(wav)
        except OSError:
            pass
    _fullv, _prevv = bool(p.get("full_volume")), _SPK.get("volume", 70)
    if _fullv:
        _spk_send("volume 100")   # 2026-11-28 operator: the Community slogan plays at FULL volume regardless of the set level
    res = act_speak_upload({"name": "community_msg", "data": data, "play": True})
    if _fullv:
        import threading, base64 as _b64
        _dur = max(1.0, (len(_b64.b64decode(data)) - 44) / 44100.0 + 0.6)
        threading.Timer(_dur, lambda: _spk_send("volume %d" % _prevv)).start()
    _dlog("COMMUNITY MESSAGE (%s voice): %s -> %s" % (voice.split("-")[0], text[:120], res.get("ok")))
    if res.get("ok"):
        if said_en:
            return {"ok": True, "detail": "Rover 1 is saying it in English: \"%s\"" % said_en, "said": said_en}
        return {"ok": True, "detail": "Rover 1 is saying it (%s voice)" % voice.split("_")[0]}
    return res


def act_speak_upload(params):
    """A line recorded in the browser (base64 webm/ogg/wav) -> click-free WAV -> Rover 1 -> played."""
    import base64, tempfile
    p = params or {}
    name = str(p.get("name", "")).strip()
    if not _CLIP_RX.match(name):
        return {"ok": False, "why": "name: letters, digits, _ and - only (e.g. zone3_en)"}
    try:
        raw = base64.b64decode(p.get("data", ""), validate=False)
    except Exception:
        return {"ok": False, "why": "the recording did not arrive"}
    if len(raw) < 1000:
        return {"ok": False, "why": "the recording is empty - allow the microphone and record again"}
    os.makedirs(SOUNDS_DIR, exist_ok=True)
    out = os.path.join(SOUNDS_DIR, name + ".wav")
    with tempfile.NamedTemporaryFile(suffix=".rec", delete=False) as f:
        f.write(raw)
        src = f.name
    try:
        r = subprocess.run(["ffmpeg", "-v", "error", "-y", "-i", src, "-af",
                            "loudnorm=I=-18:TP=-3:LRA=11,silenceremove=start_periods=1:start_threshold=-50dB,"
                            "afade=t=in:d=0.05,areverse,silenceremove=start_periods=1:start_threshold=-50dB,"
                            "afade=t=in:d=0.12,areverse,adelay=300|300,apad=pad_dur=0.3",
                            "-ar", "48000", "-ac", "2", "-c:a", "pcm_s16le", out], capture_output=True, text=True, timeout=60)
        if r.returncode != 0 or not os.path.exists(out):
            return {"ok": False, "why": "could not convert the recording: %s" % (r.stderr or "")[-120:]}
    finally:
        os.unlink(src)
    # SPEED (2026-11-09): the 1.2 MB WAV took 4-10 s over FPMS_Net (the AP time-shares its radio with the 5 GHz
    # home link); a 96k MP3 of it is ~16x smaller (0.9 s). The laptop keeps the WAV master in SOUNDS_DIR; the rover
    # gets NAME.mp3 and any older NAME.wav goes (speaker_node looks for .wav before .mp3). One ssh round trip.
    # UNIQUE send-file (2026-11-29): a fixed name raced - two quick presses of the SLOGAN button (the deep clip is
    # longer, so the two overlap) ran act_speak_upload concurrently on the SAME community_msg.send.mp3; one call's
    # os.unlink() deleted the file the other was still shipping -> FileNotFoundError, "the slogan doesn't work". A
    # per-call temp name can never collide. The rover-side name stays `name` (same content, last write wins, harmless).
    with tempfile.NamedTemporaryFile(suffix=".send.mp3", delete=False) as _mf:
        mp3 = _mf.name
    r = subprocess.run(["ffmpeg", "-v", "error", "-y", "-i", out, "-c:a", "libmp3lame", "-b:a", "96k", mp3],
                       capture_output=True, text=True, timeout=60)
    if r.returncode != 0:
        return {"ok": False, "why": "could not make the MP3: %s" % (r.stderr or "")[-120:]}
    host = _resolve() or ROVER_FALLBACK_IP
    key = os.path.expanduser("~/.ssh/id_ed25519")
    try:
        with open(mp3, "rb") as fh:
            r = subprocess.run(["ssh", "-i", key, "-o", "BatchMode=yes", "-o", "ConnectTimeout=6", "ubuntu@%s" % host,
                                "cat > sounds/%s.mp3.part && mv -f sounds/%s.mp3.part sounds/%s.mp3 && rm -f sounds/%s.wav"
                                % (name, name, name, name)], stdin=fh, capture_output=True, text=True, timeout=60)
    finally:
        os.unlink(mp3)
    if r.returncode != 0:
        return {"ok": False, "why": "saved on the laptop, but Rover 1 did not take it: %s" % (r.stderr or "")[-100:]}
    dur = os.path.getsize(out) / (48000 * 4.0)
    _dlog("SPEAKER: recorded '%s' (%.1f s) on the dashboard" % (name, dur))
    if p.get("play", True):
        _spk_send(name, force=True)   # explicit speech (slogan / typed message) plays even when muted
    return {"ok": True, "detail": "saved '%s' (%.1f s) on Rover 1%s" % (name, dur, " - saying it now" if p.get("play", True) else "")}


def _announce(zone, why):
    clips = [c for c in ("zone%d_en" % zone, "zone%d_es" % zone) if c in _clip_names()]
    if not clips:
        _dlog("ANNOUNCE zone %d (%s): no zone%d_en / zone%d_es recorded yet - silent" % (zone, why, zone, zone))
        return False
    # a Rover 1 mission is running: QUEUE behind its speech (go / evacuate), never cut it (2026-11-15)
    _spk_send(("queue " if _DISPATCH.get("busy") else "") + clips[0])
    for c in clips[1:]:
        _spk_send("queue " + c)
    _SPK["last_announce"][str(zone)] = time.time()
    _dlog("ANNOUNCE zone %d (%s): %s" % (zone, why, " + ".join(clips)))
    return True


def act_speak_zone(params):
    try:
        zone = int((params or {}).get("zone"))
    except (TypeError, ValueError):
        return {"ok": False, "why": "which zone?"}
    ok = _announce(zone, "button")
    return {"ok": ok, "detail": "announcing zone %d" % zone, "why": "zone%d_en / zone%d_es are not recorded yet" % (zone, zone)}


def act_speak_announce(params):
    _SPK["announce"] = bool((params or {}).get("on", True))
    _spk_save()
    return {"ok": True, "detail": "zone announcements %s" % ("ON" if _SPK["announce"] else "OFF")}


def act_voice_event(params):
    """fpms-voice reports what it heard / did (shown on the dashboard), and reads voice_on."""
    p = params or {}
    if "on" in p:
        _SPK["voice_on"] = bool(p["on"])
        _spk_save()
    if p.get("heard"):
        _SPK["heard"] = (_SPK["heard"] + [[time.strftime("%H:%M:%S"), str(p["heard"])[:80], str(p.get("did", ""))[:80]]])[-6:]
        _dlog("VOICE: heard '%s' -> %s" % (str(p["heard"])[:60], str(p.get("did", ""))[:60]))
    return {"ok": True, "voice_on": _SPK["voice_on"], "state": _DISPATCH["state"], "auto": _AUTO["on"],
            "tank": _WC["sprays"], "per_tank": WATER_SPRAYS_PER_TANK, "muted": _SPK.get("muted", False)}


def _announce_watch():
    """Every NEW zone alert (any zone) -> its recorded announcement, once per alert, at most every 30 s."""
    import sys as _sys
    seen = {}
    t0 = time.time()
    while True:
        time.sleep(1.0)
        try:
            zm = _sys.modules.get("cortex_panel_zones")
            nodes = (zm.state() or {}).get("nodes") if (zm is not None and hasattr(zm, "state")) else None
            if not nodes:
                continue
            for n in nodes:
                try:
                    zone = int(n.get("zone"))
                except (TypeError, ValueError):
                    continue
                since = n.get("alert_since") if n.get("alert") else None
                if since is None:
                    seen[zone] = None
                    continue
                if seen.get(zone) == since:
                    continue
                first = zone not in seen
                seen[zone] = since
                if first and time.time() - t0 < 10:        # alerts already active when Cortex started: not new
                    continue
                with _ANN_LOCK:
                    if _SPK["announce"] and time.time() - _SPK["last_announce"].get(str(zone), 0) > ANNOUNCE_GAP_S:
                        _announce(zone, "%s alert" % n.get("node", "zone"))
        except Exception:
            pass

def actions() -> dict:
    _dispatch_start()
    return {"plan": act_plan, "drive": act_drive, "mission": act_mission,
            "keepout": act_keepout,
            "reset_pose": act_reset_pose,
            "set_look": act_set_look, "arm": act_arm,
            "refill": act_refill, "water_full": act_water_full, "water_due": act_water_due, "water_fresh": act_water_fresh,
            "auto": act_auto, "power": act_power,
            "safety": act_safety, "pose_nudge": act_pose_nudge,
            "chain": act_chain,
            "speak": act_speak, "speak_stop": act_speak_stop, "speak_volume": act_speak_volume, "mute": act_mute,
            "speak_upload": act_speak_upload, "say_text": act_say_text, "goto": act_goto, "nogo_set": act_nogo_set, "fireline": act_fireline, "speak_zone": act_speak_zone, "speak_announce": act_speak_announce,
            "voice_event": act_voice_event,
            "site_get": act_site_get, "site_set": act_site_set, "site_clear": act_site_clear,
            "site_new": act_site_new, "site_save": act_site_save, "site_load": act_site_load,
            "site_settings": act_site_settings, "site_here": act_site_here, "site_carry": act_site_carry}


def state() -> dict:
    _dispatch_start()            # the sensor dispatcher runs with the backend
    z = _zones_from_rover()
    return {
        "rosbridge": f"ws://{_resolve()}:{ROSBRIDGE_PORT}",
        "dns_ok": bool(_ip.get("ok")),
        "arena": ARENA,
        "view": VIEW,
        "markers": z["markers"],
        "marker_half": z["half"],
        "marker_source": z["source"],
        "marker_why": z["why"],
        "homes": HOMES,
        "water": z["markers"].get("WATER") or WATER,
        "site": _zones.get("site"),
        # no backdrop image: the map is drawn from coordinates
        "scan_topic": "/scan_fixed",   # FIXED scan: self-returns cut (170mm floor), 500-pt grid - no phantom points
        "pose_topic": "/fpms/arena_pose",   # FUSED+watchdogd pose (LiDAR-anchored), not raw odom
        # Read straight from rosbridge by the browser, same as the scan and the
        # pose. Nothing is cached here: a stale battery reading is worse than a
        # blank one.
        # The AUTO MODE interlock, so any panel can SHOW it. It is still only
        # SETTABLE through act_auto here, and _blocked() is still the only
        # thing that gates movement - exposing the value does not add a second
        # authority, it stops other panels having to guess at it.
        "auto": {"on": _AUTO["on"]},
        # sensor dispatch: what it is doing and the last few decisions
        "mind": {"n": _MIND["n"], "lines": _MIND["lines"][-40:]},
        "tank": {"sprays_since_refill": _WC["sprays"], "per_tank": WATER_SPRAYS_PER_TANK, "fails": _WC["fails"],
                  "auto": _WC["status"]},
        "nogo": _nogo_load(),                               # Community tab no-go areas (arena mm)
        "dispatch": {"state": _DISPATCH["state"], "queue": list(_DISPATCH["queue"]),
                     "enabled": sorted(DISPATCH_ENABLED), "dwell_s": DWELL_S,
                     "events": _DISPATCH["events"][-8:], "trials": _trial_counts()},
        # The latest zone alert, straight off the rover. The RUN panel reads
        # /fpms/alert live over rosbridge; this is for a panel that has no
        # socket open yet, and for the record after a reload.
        "speaker": {"clips": _clip_names(), "announce": _SPK["announce"], "volume": _SPK["volume"],
                    "voice_on": _SPK["voice_on"], "heard": _SPK["heard"], "muted": _SPK.get("muted", False)},
        "battery_topic": "/rover/battery",
        "imu_topic": "/imu/data_raw",
        "attitude_topic": "/rover/attitude",
    }
