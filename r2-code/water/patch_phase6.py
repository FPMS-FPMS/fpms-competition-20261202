#!/usr/bin/env python3
"""
patch_phase6.py -- produce a water-aware copy of phase6.

Reads  /home/ubuntu/INTERNATIONALS_ROVER2.py  (golden, md5 8dc5b4c3)
Writes /home/ubuntu/fpms_phase6_water.py (the copy you actually run)

What it changes, and why:

  1. Spray is rerouted through waterd over HTTP. waterd owns the ESP32-S3
     serial port exclusively -- two readers on one tty steal each other's
     bytes -- so phase6 must stop opening that port.

         fpms_spray()    -> POST :8087/spray?ms=N
         fpms_pump_off() -> POST :8087/stop
         spray_step()    -> POST :8087/spray?ms=3000, wait, stop

  2. A "lake" waypoint is added at the water refill point, 400 mm to the
     rover's LEFT of HOME.

  3. The refill tube servo on the Rosmaster S1 header gets deploy/stow
     control and an HTTP route.

  esp_loop() is left exactly as-is. ESP_PORT does not exist on disk (the
  constant carries a stray "-port0" suffix), so esp_loop already takes its
  os.path.exists() early-out and never opens anything. Leaving it broken is
  deliberate: it is what keeps the port free for waterd.

Every replacement is verified by exact-match before it is applied. If the
source has drifted, the script refuses rather than producing a half-patched
file.
"""

import os
import shutil
import sys

# Derive from the GOLDEN build, never from whatever is currently deployed.
# fpms_phase6_run.py is the file that actually runs, so once a patched copy
# has been deployed over it, using it as the source would mean patching an
# already-patched file -- the exact-match anchors vanish and the patch
# refuses (which is how this was caught). INTERNATIONALS_ROVER2.py is the
# operator-confirmed build, md5 8dc5b4c3, and never changes.
SRC = "/home/ubuntu/INTERNATIONALS_ROVER2.py"
GOLDEN_MD5 = "8dc5b4c3adcf43fe9f1849af80457cb9"
DST = "/home/ubuntu/fpms_phase6_water.py"

HELPER = '''
# === FPMS water subsystem bridge (added by patch_phase6.py) ==================
# The ESP32-S3 that drives the spray MOSFET, the refill MOSFET and the water
# level sensor is owned exclusively by waterd (/home/ubuntu/water/waterd.py).
# phase6 must NOT open that serial port -- it would fight waterd for bytes.
WATERD_URL = "http://127.0.0.1:8087"

def _waterd(path, timeout=4.0):
    """POST to waterd. Returns the decoded reply dict, or None on failure."""
    import json as _j
    import urllib.request as _u
    try:
        req = _u.Request(WATERD_URL + path, data=b"{}",
                         headers={"Content-Type": "application/json"},
                         method="POST")
        with _u.urlopen(req, timeout=timeout) as r:
            return _j.loads(r.read().decode("utf-8", "replace"))
    except Exception as e:
        try:
            event(f"[WATER] waterd {path} failed: {e}", "e")
        except Exception:
            pass
        return None

def water_status(timeout=3.0):
    """Current tank level from waterd, or None if it is not reachable."""
    import json as _j
    import urllib.request as _u
    try:
        with _u.urlopen(WATERD_URL + "/status", timeout=timeout) as r:
            return _j.loads(r.read().decode("utf-8", "replace"))
    except Exception:
        return None

def water_is_low():
    """True only when waterd positively reports a level under its threshold.

    Unknown is NOT low -- a missing waterd must not trigger a refill run.
    """
    st = water_status()
    if not st:
        return False
    pct, low = st.get("pct"), st.get("low")
    if pct is None or low is None:
        return False
    return pct < low

# --- refill tube servo, on the Rosmaster S1 header --------------------------
# The tube points FORWARD, so the rover must be square-on to the water before
# deploying. The lake waypoint sits 400 mm to the LEFT of HOME, which is a
# 90 degree left turn and then straight ahead.
# Two states only, per the operator: the tube is DEPLOYED at the lake and
# simply HANGS the rest of the time. There is no travelling/stowed pose to
# calibrate -- hanging IS the default, so the exact rest angle barely
# matters and is one constant to change if the geometry says otherwise.
TUBE_SERVO_ID     = 1      # S1 header
TUBE_HANG_ANGLE   = 0      # resting: the tube just hangs
TUBE_DEPLOY_ANGLE = 90     # lowered into the water at the lake
TUBE_MOVE_S       = 0.8    # time to let the horn actually get there

_tube_pos = "unknown"      # what we last commanded; the board latches it

def tube_set(angle, why=""):
    """Drive the refill tube servo.

    Two things make this more delicate than it looks. The servo shares the
    Rosmaster serial link with motor commands and encoder reads, and that
    link is known to scramble encoder reads when polled concurrently -- so
    only ever call this at a FULL STOP, never mid-drive. And the STM board
    LATCHES its last command, so if we die with the tube down it stays down;
    that is why stow is in the mission finally block next to pump_off.
    """
    global _tube_pos
    try:
        angle = int(max(0, min(180, int(angle))))
    except Exception:
        return False
    bot = None
    try:
        bot = _odom_get_bot()
    except Exception:
        pass
    if bot is None:
        try:
            event("[TUBE] no Rosmaster, cannot move servo", "e")
        except Exception:
            pass
        return False
    # Send it more than once, unconditionally, and do NOT break on "success".
    # set_pwm_servo cannot report failure -- its body is wrapped in a bare
    # `except:` that only prints, and an out-of-range servo_id returns
    # silently -- so there is no success to detect. What repetition DOES buy
    # is protection against a corrupted frame: nothing here locks the
    # Rosmaster serial link, and a 20 Hz odom loop plus the library's own
    # receive thread are on it continuously, so a single write can be
    # mangled in transit. Re-sending the same angle is idempotent for a
    # servo, so it costs nothing and recovers a lost frame.
    for _ in range(3):
        try:
            bot.set_pwm_servo(TUBE_SERVO_ID, angle)
        except Exception:
            pass
        time.sleep(0.06)
    time.sleep(TUBE_MOVE_S)
    _tube_pos = ("deploy" if angle == TUBE_DEPLOY_ANGLE
                 else "hang" if angle == TUBE_HANG_ANGLE else str(angle))
    try:
        event(f"[TUBE] {_tube_pos} ({angle} deg){(' ' + why) if why else ''}", "w")
    except Exception:
        pass
    return True

def tube_deploy():
    return tube_set(TUBE_DEPLOY_ANGLE, "at lake")

def tube_hang():
    return tube_set(TUBE_HANG_ANGLE, "hanging")

# Kept as the name the mission-end path calls, so "put it back" reads the
# same whatever the rest pose is called.
def tube_stow():
    return tube_hang()

def refill_step(bot):
    """At the lake: tube in, refill, tube back to hanging.

    The tube points FORWARD, so this assumes the rover has already stopped
    square-on to the water. The lake waypoint is a 90 degree left turn from
    HOME and then straight ahead, which arranges exactly that.

    waterd owns the pumping and the stall rule: if the level is not RISING
    while the pump runs then no water is arriving -- intake out of the
    water, kinked tube, lost prime -- and it stops rather than running the
    R385 diaphragm dry. It also samples the level only while the pump is
    off, because running either pump depresses the reading by 35-50 counts.
    """
    tube_deploy()
    try:
        if _waterd("/refill?max=60", timeout=8.0) is None:
            event("[REFILL] waterd unreachable -- no refill", "e")
            return False
        event("[REFILL] pumping", "w")
        deadline = time.time() + 80.0
        last = None
        while time.time() < deadline:
            if stop_requested:
                _waterd("/refill/off")
                event("[REFILL] stopped on operator STOP", "w")
                return False
            st = water_status()
            if st:
                last = st
                run = st.get("refill_run") or {}
                if not run.get("active"):
                    event("[REFILL] done: %s (level %s%%)"
                          % (run.get("reason") or "?", st.get("pct")), "k")
                    return True
            time.sleep(0.5)
        _waterd("/refill/off")
        event("[REFILL] timed out waiting for waterd (level %s%%)"
              % (last.get("pct") if last else "?"), "e")
        return False
    finally:
        # Whatever happened, the tube comes back out of the water. The board
        # latches its last servo command, so skipping this leaves it down.
        tube_hang()
# --- direct mode for the lake leg -------------------------------------------
# The lake sits 400 mm straight off one side of HOME. Planning a diamond for
# that means a 45 degree dogleg out to an apex and back, and every extra
# joint is one more turn to accumulate heading error over -- on a leg where
# the straight line is trivially clear.
#
# dia_plan ALREADY has a "straight" mode, and the driver already executes it
# (one leg, zero turn, through the same _dia_verify/_fwd front guard and
# retrace recording as the diamond legs). It was simply relegated to a
# fallback that only fires when the diamond solver fails. This makes the
# lake prefer it, with the diamond still there if the direct line is blocked.
DIA_DIRECT_TARGETS = ("lake",)

# How far short of the target to stop. There is NO dock step on the way out
# in this build -- the legs run and the rover halts -- so this standoff is
# simply where it ends up. For a spray node the gap is deliberate: you spray
# it, you do not touch it. For the lake the forward-hanging tube has to reach
# the water, so it gets its own number. THIS is the knob to turn once you see
# how far the tube actually reaches; 180 mm just reproduces the old
# DIA_DOCK_MIN * 2 behaviour so nothing changed silently.
LAKE_STANDOFF_MM = 180.0

def _dia_standoff(target):
    return (LAKE_STANDOFF_MM if target in DIA_DIRECT_TARGETS
            else DIA_DOCK_MIN * 2.0)

def _dia_direct_ok(sx, sy, gx, gy, obs, target="lake"):
    """True if the straight line to the goal is clear and long enough.

    Deliberately the SAME test the existing straight-mode fallback applies,
    so preferring it cannot be more permissive than reaching it the old way.
    """
    dtot = math.hypot(gx - sx, gy - sy)
    reach = dtot - _dia_standoff(target)
    if not (reach > 100.0 and dtot > 1.0):
        return False
    ex = sx + (gx - sx) * (reach / dtot)
    ey = sy + (gy - sy) * (reach / dtot)
    for (ox, oy, orad) in obs:
        if dia_seg_clear(sx, sy, ex, ey, ox, oy) < (DIA_ROBOT_R + orad + DIA_ODOM_ERR):
            return False
    return True
# === end water subsystem bridge =============================================

'''

# ---------------------------------------------------------------- rewrites --
OLD_SPRAY = '''    ser = fpms_get_spray_serial()
    if ser is None:
        event("[SPRAY] No ESP32 serial. Skipping.", "e")
        return False
    try:
        ser.reset_input_buffer()
        ser.reset_output_buffer()
        time.sleep(0.05)
        cmd = f"SPRAY:{int(ms)}\\n"
        ser.write(cmd.encode("utf-8"))
        ser.flush()
        event(f"[SPRAY] Sent {cmd.strip()} to ESP32", "w")
        return True
    except Exception as e:
        event(f"[SPRAY] Send failed: {e}", "e")
        return False'''

NEW_SPRAY = '''    r = _waterd(f"/spray?ms={int(ms)}")
    if r is None:
        event("[SPRAY] waterd unreachable. Skipping.", "e")
        return False
    event(f"[SPRAY] waterd SPRAY:{int(ms)}", "w")
    return True'''

OLD_PUMP_OFF = '''    ser = fpms_get_spray_serial()
    if ser is None:
        return False
    try:
        ser.write(b"PUMP_OFF\\n")
        ser.flush()
        event("[SPRAY] Sent PUMP_OFF", "k")
        return True
    except:
        return False'''

NEW_PUMP_OFF = '''    r = _waterd("/stop")
    if r is None:
        return False
    event("[SPRAY] waterd STOP", "k")
    return True'''

OLD_SPRAY_STEP = '''    try:
        import serial as _ss
        ser = _ss.Serial(ESP_PORT, ESP_BAUD, timeout=0.25)
        ser.reset_input_buffer()
        ser.reset_output_buffer()
        import time as _st
        _st.sleep(0.1)
        ser.write(b"SPRAY:3000\\n")
        ser.flush()
        event("SENT SPRAY:3000 TO ESP32", "w")
        _st.sleep(3.5)
        ser.write(b"PUMP_OFF\\n")
        ser.flush()
        event("SENT PUMP_OFF TO ESP32", "k")
        ser.close()
        return True
    except Exception as e:
        event(f"SPRAY FAILED: {e}", "e")
        return False'''

NEW_SPRAY_STEP = '''    try:
        import time as _st
        if _waterd("/spray?ms=3000") is None:
            event("SPRAY FAILED: waterd unreachable", "e")
            return False
        event("SENT SPRAY:3000 VIA WATERD", "w")
        # The board self-terminates at 3000 ms; this wait just keeps the
        # mission's timing identical to the old inline-serial version.
        _st.sleep(3.5)
        _waterd("/stop")
        event("SENT STOP VIA WATERD", "k")
        return True
    except Exception as e:
        event(f"SPRAY FAILED: {e}", "e")
        return False'''

# ---- the lake waypoint ----
OLD_COORDS = '''    "home": {"x": 842.5, "y": 157.5},
}'''

NEW_COORDS = '''    "home": {"x": 842.5, "y": 157.5},
    # Water refill point: exactly 400 mm to the rover's LEFT when it is
    # parked at HOME. At HOME theta is 0, which in this frame means facing
    # +Y, and robot-relative +x is RIGHT -- so left is -x, and the point is
    # 842.5 - 400 = 442.5 with y unchanged. Bearing from home is 270 deg,
    # i.e. a 90 degree LEFT turn and then 400 mm straight ahead, which puts
    # the forward-facing refill tube over the water.
    # It sits 442 mm off the left wall, comfortably inside the arena, so
    # unlike a genuinely off-map lake it needs no exemption from the
    # sr_pick_mid() bounds clamp.
    "lake": {"x": 442.5, "y": 157.5},
}'''

# ---- draw it on the dashboard map ----
OLD_WAYPOINTS = ("let waypoints=[{n:'HOME',x:842.5,y:157.5,c:'#3af07a'},"
                 "{n:'M1',x:90,y:1110,c:'#ff4b70'},"
                 "{n:'M2',x:910,y:1110,c:'#ffbf00'}]")
NEW_WAYPOINTS = ("let waypoints=[{n:'HOME',x:842.5,y:157.5,c:'#3af07a'},"
                 "{n:'M1',x:90,y:1110,c:'#ff4b70'},"
                 "{n:'M2',x:910,y:1110,c:'#ffbf00'},"
                 "{n:'LAKE',x:442.5,y:157.5,c:'#00b7ff'}]")

# ---- let "lake" be a legal mission target ----
OLD_VALID_1 = '''    if target not in ["m1", "m2", "home", "teach"]:'''
NEW_VALID_1 = '''    if target not in ["m1", "m2", "home", "teach", "lake"]:'''

OLD_VALID_2 = '''    if target not in ['m1', 'm2', 'home', 'teach']:'''
NEW_VALID_2 = '''    if target not in ['m1', 'm2', 'home', 'teach', 'lake']:'''

OLD_TUBEFN = "async function stopMission(){await fetch('/api/stop',{method:'POST'})}"
NEW_TUBEFN = ("let wTick=0;"
 "async function tube(p){let js=await(await fetch('/api/tube',{method:'POST',"
 "headers:{'Content-Type':'application/json'},body:JSON.stringify({pos:p})})).json();"
 "$('wmsg').textContent='tube: '+(js.msg||'')+((js.pos)?(' -> '+js.pos):'')}"
 "async function stopMission(){await fetch('/api/stop',{method:'POST'})}")


# ---- dashboard: kill the dead ESP-NOW panel, show WATER instead ----
# esp_loop takes its os.path.exists early-out, so NODE1/ALERT1/NODE2/ALERT2
# can never populate -- they sit at "--" forever. The panel is real estate
# spent on a subsystem that does not exist any more. Replace it with the
# water status that does, and add the lake controls that had no UI at all.
OLD_ESP = '<div class="h" style="margin-top:10px">ESP-NOW</div><div class="grid2"><div class="card"><div class="small">NODE1</div><div id="n1" class="big">--</div></div><div class="card"><div class="small">ALERT1</div><div id="a1" class="big">--</div></div><div class="card"><div class="small">NODE2</div><div id="n2" class="big">--</div></div><div class="card"><div class="small">ALERT2</div><div id="a2" class="big">--</div></div></div><div id="lastEsp" class="card small">--</div>'

NEW_ESP = '<div class="h" style="margin-top:10px">WATER</div><div class="grid2"><div class="card"><div class="small">TANK</div><div id="wpct" class="big">--</div></div><div class="card"><div class="small">STATE</div><div id="wstate" class="big">--</div></div><div class="card"><div class="small">TUBE</div><div id="wtube" class="big">--</div></div><div class="card"><div class="small">FAULT</div><div id="wfault" class="big">--</div></div></div><div class="grid2"><button style="border-color:#00b7ff;color:#00b7ff" onclick="tube(\'deploy\')">TUBE DEPLOY</button><button style="border-color:#00b7ff;color:#00b7ff" onclick="tube(\'stow\')">TUBE HANG</button></div><div id="wmsg" class="card small">--</div>'

OLD_BTNS = '<button class="green" onclick="queueTarget(\'m2\')" id="queueM2Btn">QUEUE M2</button><button class="green" onclick="queueTarget(\'m1\')" id="queueM1Btn">QUEUE M1</button></div>'

NEW_BTNS = '<button class="green" onclick="queueTarget(\'m2\')" id="queueM2Btn">QUEUE M2</button><button class="green" onclick="queueTarget(\'m1\')" id="queueM1Btn">QUEUE M1</button></div><div class="grid2"><button style="border-color:#00b7ff;color:#00b7ff" onclick="runMission(\'lake\')">RUN LAKE (refill)</button><button style="border-color:#ffd93d;color:#ffd93d" onclick="planMission(\'lake\')">PLAN LAKE</button></div>'

OLD_JS = "$('n1').textContent=s.esp.n1_online?'ONLINE':'OFFLINE';$('a1').textContent=s.esp.alert1?'ALERT':'CLEAR';$('n2').textContent=s.esp.n2_online?'ONLINE':'OFFLINE';$('a2').textContent=s.esp.alert2?'ALERT':'CLEAR';$('lastEsp').textContent='Last ESP: '+(s.esp.last_line||'none')+' | age '+s.esp.age_s+'s';"

NEW_JS = "if(++wTick%3===0){fetch('/api/water').then(r=>r.json()).then(w=>{if(w.ok){$('wpct').textContent=(w.pct==null?'--':w.pct+'%');$('wpct').style.color=(w.pct!=null&&w.low!=null&&w.pct<w.low)?'#ff4b70':'#3af07a';$('wstate').textContent=w.state||'--';$('wtube').textContent=w.tube||'--';$('wfault').textContent=w.fault||'none';$('wfault').style.color=w.fault?'#ff4b70':'#3af07a';}else{$('wstate').textContent='no waterd';$('wpct').textContent='--';}}).catch(e=>{$('wstate').textContent='no waterd';});}"


# ---- per-target standoff (the lake tube must REACH the water) ----
OLD_REACH = """    dtot = math.hypot(gx - sx, gy - sy)
    reach = dtot - DIA_DOCK_MIN * 2.0
    ok = reach > 100.0 and dtot > 1.0"""

NEW_REACH = """    dtot = math.hypot(gx - sx, gy - sy)
    reach = dtot - _dia_standoff(target)
    ok = reach > 100.0 and dtot > 1.0"""


# ---- direct (straight) route for the lake leg ----
OLD_DIRECT = """    sol = dia_solve(sx, sy, gx, gy, obs)
    ct = math.cos(sth); st = math.sin(sth)"""

NEW_DIRECT = """    # DIRECT MODE: for targets in DIA_DIRECT_TARGETS take the straight line
    # when it is clear, rather than doglegging. Setting sol to None drops
    # through to the existing straight-mode block below, which is a real,
    # already-driven code path -- not a new one.
    if target in DIA_DIRECT_TARGETS and _dia_direct_ok(sx, sy, gx, gy, obs, target):
        sol = None
    else:
        sol = dia_solve(sx, sy, gx, gy, obs)
    ct = math.cos(sth); st = math.sin(sth)"""


# ---- at the lake, refill instead of spraying ----
OLD_ARRIVE = """            spray_step(bot)
            plan_route("home")"""

NEW_ARRIVE = """            if target == "lake":
                refill_step(bot)
            else:
                spray_step(bot)
            plan_route("home")"""


# ---- put the tube away when a mission ends, however it ends ----
OLD_FINALLY = '''    finally:
        try:
            if bot:
                pump_off(bot)
        except Exception:
            pass
        stop_bot(bot)
        mission_active = False'''

NEW_FINALLY = '''    finally:
        try:
            if bot:
                pump_off(bot)
        except Exception:
            pass
        # The STM board LATCHES its last servo command, and the Rosmaster
        # library has no get_pwm_servo to read the position back -- so if a
        # mission ends with the tube down, it STAYS down and gets dragged,
        # and nothing can detect that on restart. Stowing belongs here next
        # to pump_off, for exactly the same reason: this block runs however
        # the mission ends, including on a crash.
        try:
            tube_stow()
        except Exception:
            pass
        stop_bot(bot)
        mission_active = False'''

# ---- the tube HTTP routes ----
# These must be spliced in at MODULE level, above the __main__ guard. Putting
# them immediately before app.run() would not work: app.run() is indented
# inside `if __name__ == '__main__':`, so unindented defs above it would end
# the block and leave app.run() orphaned as an IndentationError.
MAIN_GUARD = "if __name__ == '__main__':"

TUBE_ROUTE = '''

@app.route('/api/tube', methods=['POST'])
def api_tube():
    """Deploy or stow the refill tube servo on the Rosmaster S1 header.

    POST /api/tube  {"pos": "deploy"}  or  {"pos": "stow"}  or  {"angle": 45}

    Refused while a mission is running: the servo shares the motor board's
    serial link, and moving it mid-drive can scramble encoder reads.
    """
    try:
        data = request.get_json(force=True, silent=True) or {}
    except Exception:
        data = {}
    if mission_active:
        return jsonify(ok=False, msg="mission running -- stop first"), 409
    if 'angle' in data:
        ok = tube_set(data.get('angle'), "manual")
    else:
        pos = str(data.get('pos', 'stow')).lower()
        if pos in ('deploy', 'down', 'out'):
            ok = tube_deploy()
        elif pos in ('stow', 'up', 'in', 'retract'):
            ok = tube_stow()
        else:
            return jsonify(ok=False, msg="pos must be deploy or stow"), 400
    return jsonify(ok=ok, pos=_tube_pos,
                   msg=("ok" if ok else "servo write failed"))


@app.route('/api/water', methods=['GET'])
def api_water():
    """Tank level as waterd reports it, for the dashboard."""
    st = water_status()
    if not st:
        return jsonify(ok=False, msg="waterd unreachable")
    return jsonify(ok=True, pct=st.get("pct"), lvl=st.get("lvl"),
                   state=st.get("state"), fault=st.get("fault"),
                   low=st.get("low"), tube=_tube_pos)

'''

ANCHOR = "def fpms_get_spray_serial():"

EDITS = [
    ("fpms_spray body",       OLD_SPRAY,      NEW_SPRAY),
    ("fpms_pump_off body",    OLD_PUMP_OFF,   NEW_PUMP_OFF),
    ("spray_step body",       OLD_SPRAY_STEP, NEW_SPRAY_STEP),
    ("lake waypoint",         OLD_COORDS,     NEW_COORDS),
    ("lake on the map",       OLD_WAYPOINTS,  NEW_WAYPOINTS),
    ("lake target valid (1)", OLD_VALID_1,    NEW_VALID_1),
    ("lake target valid (2)", OLD_VALID_2,    NEW_VALID_2),
    ("direct route for lake",  OLD_DIRECT,   NEW_DIRECT),
    ("per-target standoff",    OLD_REACH,    NEW_REACH),
    ("dashboard water panel",  OLD_ESP,      NEW_ESP),
    ("dashboard lake buttons", OLD_BTNS,     NEW_BTNS),
    ("dashboard water poll",   OLD_JS,       NEW_JS),
    ("dashboard tube helper",  OLD_TUBEFN,   NEW_TUBEFN),
    ("refill at the lake",     OLD_ARRIVE,   NEW_ARRIVE),
    ("tube stow on mission end", OLD_FINALLY, NEW_FINALLY),
]


def main():
    if not os.path.exists(SRC):
        print("ERROR: %s missing" % SRC)
        return 1

    src = open(SRC, encoding="utf-8").read()
    original_len = len(src)

    import hashlib
    got = hashlib.md5(src.encode("utf-8")).hexdigest()
    if got != GOLDEN_MD5:
        print("REFUSING TO PATCH -- %s is not the golden build" % SRC)
        print("  expected md5 %s" % GOLDEN_MD5)
        print("  got      md5 %s" % got)
        return 4

    # verify every anchor before touching anything
    problems = []
    if ANCHOR not in src:
        problems.append("anchor %r not found" % ANCHOR)
    for name, old, _ in EDITS:
        n = src.count(old)
        if n != 1:
            problems.append("%s: expected 1 exact match, found %d" % (name, n))
    if src.count(MAIN_GUARD) != 1:
        problems.append("__main__ guard: expected 1 match, found %d"
                        % src.count(MAIN_GUARD))
    if problems:
        print("REFUSING TO PATCH -- source has drifted:")
        for p in problems:
            print("  - " + p)
        return 2

    out = src.replace(ANCHOR, HELPER + ANCHOR, 1)
    for name, old, new in EDITS:
        out = out.replace(old, new, 1)
        print("patched: %s" % name)

    # Splice the routes in at module level, above the __main__ guard, so they
    # are registered before app.run() is reached.
    idx = out.rindex(MAIN_GUARD)
    out = out[:idx] + TUBE_ROUTE.strip("\n") + "\n\n\n" + out[idx:]
    print("patched: /api/tube and /api/water routes")

    if os.path.exists(DST):
        shutil.copy2(DST, DST + ".bak")
        print("previous copy backed up -> %s.bak" % DST)

    with open(DST, "w", encoding="utf-8") as f:
        f.write(out)

    import py_compile
    try:
        py_compile.compile(DST, doraise=True)
    except py_compile.PyCompileError as e:
        print("ERROR: patched file does not compile: %s" % e)
        return 3

    print("\nwrote %s  (%d -> %d bytes)" % (DST, original_len, len(out)))
    print("source %s is UNCHANGED" % SRC)
    return 0


if __name__ == "__main__":
    sys.exit(main())
