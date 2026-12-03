
# ============================================================================
# NAV3 - continuous closed-loop motion. "Run UNTIL, not run FOR."
#
# Added on top of INTERNATIONALS_ROVER2 (the spray-working build). Nothing
# above this line is modified: every existing route, turn and mission path is
# still present and still reachable. NAV3 is a parallel path with its own page
# at /nav3, so the normal dashboard is untouched.
#
# The motors are commanded ON, the LiDAR measures the real pose ~10x a second,
# and the motors are commanded OFF when the rover IS at the target. No distance
# is ever commanded and none is integrated, so the motion model cannot be wrong
# in a way that matters.
#
# SAFETY
# ------
# Every endpoint that moves the rover needs confirm="area-clear" in the body.
# All motion is bounded by a wall-clock timeout inside the driver, because
# stop_bot() returns before the code that zeroes the motors (~line 1291) and
# there is no hardware motor stop on this build - so a move must end on its
# own even if nothing tells it to.
# ============================================================================

import sys as _sys3
import json as _json3

_NAV3_TOOLS = "/home/ubuntu/nav/tools"
if _NAV3_TOOLS not in _sys3.path:
    _sys3.path.insert(0, _NAV3_TOOLS)

NAV3_OK = False
NAV3_ERR = ""
try:
    import numpy as _np3
    import fpms_localise as _FL3
    import fpms_nav3 as _N3
    NAV3_OK = True
except Exception as _e3:                      # pragma: no cover
    NAV3_ERR = "%s: %s" % (type(_e3).__name__, _e3)

NAV3 = {"field": None, "drv": None, "anchor": None, "pose": None,
        "busy": False, "abort": False, "last": {}, "log": [], "map_points": 0}
_NAV3_LOCK = threading.Lock()


def _nav3_log(msg, typ="i"):
    event(msg if msg.startswith("NAV3") else "NAV3 " + msg, typ)
    with _NAV3_LOCK:
        NAV3["log"].append({"t": time.strftime("%H:%M:%S"), "msg": msg})
        NAV3["log"] = NAV3["log"][-50:]


def _nav3_scan():
    return _np3.asarray(_scan_vec(), dtype=float)


def _nav3_bot():
    b = open_bot()
    if b is None:
        raise RuntimeError("cannot open the Rosmaster board")
    return b


def _nav3_motors(left, right):
    """M1,M2 = left; M3,M4 = right (per the duty-bias docstring, ~line 1250).

    Forward is positive duty on all four - confirmed by measurement, not by
    the stale 'raw negative = forward' comment in b6_tank_turn.
    """
    b = _nav3_bot()
    l, r = int(left), int(right)
    b.set_motor(l, l, r, r)


def _nav3_should_stop():
    return bool(stop_requested or NAV3["abort"])


def _nav3_publish(pose):
    with _odom_lock:
        _p5_odom["x"] = float(pose[0])
        _p5_odom["y"] = float(pose[1])
        _p5_odom["theta"] = float(pose[2])
    with _NAV3_LOCK:
        NAV3["pose"] = [round(float(pose[0]), 1), round(float(pose[1]), 1),
                        round(math.degrees(float(pose[2])) % 360.0, 1)]


def _nav3_build_map(anchor):
    """Seed the reference map from where the rover is standing NOW.

    This asserts "the rover is HERE, facing THIS way". phase6 makes the same
    assertion implicitly on every restart by resetting odom to HOME, but never
    checks it and never says so - which is how a mission ends up planned from
    a pose that is wrong by half a metre.
    """
    frames = []
    for _ in range(12):
        frames.append(_scan_vec())
        time.sleep(0.11)
    med = _FL3.median_of_mm_arrays(frames)
    local = _FL3.ranges_to_local(med)
    if len(local) < 60:
        raise RuntimeError("only %d usable returns - not enough of the room "
                           "is visible to localise against" % len(local))
    cloud = _FL3.local_to_arena(local, anchor)
    field = _FL3.LikelihoodField(cloud)
    drv = _N3.Driver(field, _nav3_scan, _nav3_motors, log=_nav3_log,
                     should_stop=_nav3_should_stop)
    drv.pose = tuple(anchor)
    with _NAV3_LOCK:
        NAV3["field"] = field
        NAV3["drv"] = drv
        NAV3["anchor"] = [round(anchor[0], 1), round(anchor[1], 1),
                          round(math.degrees(anchor[2]), 1)]
        NAV3["map_points"] = int(len(cloud))
    _nav3_publish(anchor)
    _nav3_log("map built at (%.0f, %.0f, %+.0fdeg) from %d returns"
              % (anchor[0], anchor[1], math.degrees(anchor[2]), len(local)), "k")
    return len(cloud)


def _nav3_require(confirm):
    if not NAV3_OK:
        return "NAV3 unavailable: %s" % NAV3_ERR
    if confirm != "area-clear":
        return "refused: needs confirm=\"area-clear\" (tick the box)"
    if not robot_enabled:
        return "refused: ROBOT is OFF - turn it on first"
    if mission_active:
        return "refused: a phase6 mission is running"
    if NAV3["busy"]:
        return "refused: NAV3 is already moving"
    if NAV3["drv"] is None:
        return "refused: no map yet - press BUILD MAP first"
    return None


def _nav3_run(name, fn):
    """Run a motion job on a thread, with the motors guaranteed off after."""
    def _job():
        NAV3["busy"] = True
        NAV3["abort"] = False
        try:
            res = fn(NAV3["drv"])
            with _NAV3_LOCK:
                NAV3["last"] = {"job": name, "result": res}
            _nav3_log("%s: %s" % (name, res if isinstance(res, str) else "done"), "k")
        except Exception as e:
            with _NAV3_LOCK:
                NAV3["last"] = {"job": name, "error": str(e)}
            _nav3_log("%s FAILED: %s" % (name, e), "e")
        finally:
            NAV3["busy"] = False
            try:
                _nav3_motors(0, 0)
            except Exception:
                pass
            d = NAV3.get("drv")
            if d is not None and d.pose:
                _nav3_publish(d.pose)
    threading.Thread(target=_job, daemon=True).start()


# ------------------------------------------------------------------ routes --

@app.route("/api/nav3/status")
def api_nav3_status():
    with _NAV3_LOCK:
        d = NAV3["drv"]
        return jsonify(available=NAV3_OK, error=NAV3_ERR,
                       mapped=d is not None, map_points=NAV3["map_points"],
                       anchor=NAV3["anchor"], pose=NAV3["pose"],
                       busy=NAV3["busy"], last=NAV3["last"],
                       live=(d.last if d else {}),
                       crawl_duty=(d.crawl_duty if d else _N3.CRAWL_DUTY),
                       turn_duty=(d.turn_duty if d else _N3.TURN_DUTY),
                       robot_enabled=robot_enabled,
                       log=NAV3["log"][-14:])


@app.route("/api/nav3/map", methods=["POST"])
def api_nav3_map():
    """Build the reference map. NO MOTION."""
    if not NAV3_OK:
        return jsonify(ok=False, error=NAV3_ERR), 500
    if NAV3["busy"] or mission_active:
        return jsonify(ok=False, error="busy"), 409
    d = request.get_json(force=True, silent=True) or {}
    hx = TARGET_COORDS["home"]["x"]
    hy = TARGET_COORDS["home"]["y"]
    anchor = (float(d.get("x", hx)), float(d.get("y", hy)),
              math.radians(float(d.get("theta_deg", 0.0))))
    try:
        n = _nav3_build_map(anchor)
    except Exception as e:
        return jsonify(ok=False, error=str(e)), 500
    return jsonify(ok=True, map_points=n, anchor=NAV3["anchor"])


@app.route("/api/nav3/pose")
def api_nav3_pose():
    """Measure the pose now. NO MOTION."""
    if NAV3["drv"] is None:
        return jsonify(ok=False, error="no map - press BUILD MAP"), 409
    wide = request.args.get("wide") == "1"
    r = NAV3["drv"].fix(win_mm=(800.0 if wide else 250.0),
                        win_deg=(100.0 if wide else 40.0))
    if not r.get("ok"):
        return jsonify(ok=False, error=r.get("reason")), 200
    if r["good"]:
        _nav3_publish(r["pose"])
    return jsonify(ok=True, good=bool(r["good"]),
                   x=round(r["pose"][0], 1), y=round(r["pose"][1], 1),
                   theta_deg=round(r["theta_deg"], 2),
                   inlier=round(r["inlier"], 3), margin=round(r["margin"], 3),
                   points=r["n_points"])


@app.route("/api/nav3/sweep", methods=["POST"])
def api_nav3_sweep():
    """Measure what each duty actually does, by LiDAR. MOVES THE ROVER."""
    d = request.get_json(force=True, silent=True) or {}
    err = _nav3_require(d.get("confirm"))
    if err:
        return jsonify(ok=False, error=err), 403
    duties = d.get("duties") or [22, 23, 24, 25, 26]
    ms = int(max(500, min(3000, d.get("ms", 1500))))
    _nav3_run("crawl sweep",
              lambda drv: drv.crawl_sweep(duties=[int(x) for x in duties], ms=ms))
    return jsonify(ok=True, started=True)


@app.route("/api/nav3/movingfix", methods=["POST"])
def api_nav3_movingfix():
    """Does localisation survive while moving? MOVES THE ROVER."""
    d = request.get_json(force=True, silent=True) or {}
    err = _nav3_require(d.get("confirm"))
    if err:
        return jsonify(ok=False, error=err), 403
    duty = int(d.get("duty", NAV3["drv"].crawl_duty))
    ms = int(max(1000, min(8000, d.get("ms", 3000))))
    _nav3_run("moving-fix test", lambda drv: drv.moving_fix_test(duty=duty, ms=ms))
    return jsonify(ok=True, started=True)


@app.route("/api/nav3/goto", methods=["POST"])
def api_nav3_goto():
    """Crawl until the measured position is the target. MOVES THE ROVER."""
    d = request.get_json(force=True, silent=True) or {}
    err = _nav3_require(d.get("confirm"))
    if err:
        return jsonify(ok=False, error=err), 403
    tgt = d.get("target")
    if tgt in TARGET_COORDS:
        gx, gy = TARGET_COORDS[tgt]["x"], TARGET_COORDS[tgt]["y"]
    else:
        gx, gy = float(d.get("x", 0)), float(d.get("y", 0))
    face = d.get("face_deg")
    face = None if face is None or face == "" else float(face)
    duty = d.get("duty")
    if duty:
        NAV3["drv"].crawl_duty = int(duty)
    _nav3_run("goto (%.0f,%.0f)" % (gx, gy),
              lambda drv: drv.go_to((gx, gy), face_deg=face)[1])
    return jsonify(ok=True, started=True, goal=[gx, gy])


@app.route("/api/nav3/turn", methods=["POST"])
def api_nav3_turn():
    """Turn until the measured heading is the target. MOVES THE ROVER."""
    d = request.get_json(force=True, silent=True) or {}
    err = _nav3_require(d.get("confirm"))
    if err:
        return jsonify(ok=False, error=err), 403
    deg = float(d.get("deg", 0.0))
    duty = d.get("duty")
    if duty:
        NAV3["drv"].turn_duty = int(duty)
    _nav3_run("turn to %.0fdeg" % deg,
              lambda drv: drv.turn_until(deg, turn_sign=TURN_SIGN)[1])
    return jsonify(ok=True, started=True, deg=deg)


@app.route("/api/nav3/nudge", methods=["POST"])
def api_nav3_nudge():
    """Crawl a short way straight ahead or back, closed on measurement.

    Useful as the very first motion test: it has a target derived from the
    CURRENT pose, so it exercises the whole run-until loop over a distance
    small enough to watch.
    """
    d = request.get_json(force=True, silent=True) or {}
    err = _nav3_require(d.get("confirm"))
    if err:
        return jsonify(ok=False, error=err), 403
    mm = float(max(-400.0, min(400.0, d.get("mm", 150.0))))
    duty = d.get("duty")
    if duty:
        NAV3["drv"].crawl_duty = int(duty)

    def _job(drv):
        f = drv.fix(win_mm=250.0, win_deg=40.0)
        if not f["good"]:
            return "no usable pose before moving"
        x, y, t = f["pose"]
        tx = x + mm * math.sin(t)
        ty = y + mm * math.cos(t)
        ok, note = drv.drive_until((tx, ty), reverse=(mm < 0), reaim=False)
        return note

    _nav3_run("nudge %.0fmm" % mm, _job)
    return jsonify(ok=True, started=True, mm=mm)


@app.route("/api/nav3/stop", methods=["POST"])
def api_nav3_stop():
    global stop_requested
    NAV3["abort"] = True
    stop_requested = True
    try:
        _nav3_motors(0, 0)
    except Exception:
        pass
    _nav3_log("STOP", "w")
    return jsonify(ok=True)


@app.route("/api/nav3/resume", methods=["POST"])
def api_nav3_resume():
    """Clear the stop latch. stop_requested is sticky and would otherwise
    refuse every subsequent move with no obvious reason."""
    global stop_requested
    stop_requested = False
    NAV3["abort"] = False
    _nav3_log("stop latch cleared", "k")
    return jsonify(ok=True)


NAV3_PAGE = """<!doctype html><html><head><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1">
<title>FPMS NAV3</title><style>
body{background:#061018;color:#cfe8ff;font:13px/1.45 Consolas,monospace;margin:0;padding:14px}
h1{font-size:15px;margin:0 0 4px;color:#3af07a} h2{font-size:12px;color:#7fd4ff;margin:14px 0 6px;
 border-bottom:1px solid #123;padding-bottom:3px}
.row{display:flex;gap:6px;flex-wrap:wrap;margin:6px 0;align-items:center}
button{background:#0b1c2a;color:#7fd4ff;border:1px solid #26506e;padding:7px 11px;
 border-radius:4px;cursor:pointer;font:12px Consolas,monospace}
button:hover{background:#12304a} button.go{border-color:#3af07a;color:#3af07a}
button.stop{border-color:#ff4b70;color:#ff4b70;font-weight:bold}
input{background:#04121a;color:#cfe8ff;border:1px solid #26506e;border-radius:4px;
 padding:5px;width:66px;font:12px Consolas,monospace}
.card{background:#04121a;border:1px solid #123;border-radius:5px;padding:9px;margin:6px 0}
.big{font-size:17px;color:#3af07a} .warn{color:#ffd93d} .err{color:#ff4b70}
pre{white-space:pre-wrap;margin:0;font-size:11px;max-height:280px;overflow:auto}
label{color:#9ab}
</style></head><body>
<h1>FPMS NAV3 &mdash; run UNTIL, not run FOR</h1>
<div class=card>Motors run continuously at a crawl while the LiDAR measures the
real pose ~10x/sec. Motion stops when the rover <b>is</b> there &mdash; no
distance is commanded and none is integrated.</div>

<div class=card>
<label><input type=checkbox id=ok style="width:auto"> <b>Area is clear &mdash; motion allowed</b></label>
<button class=stop onclick="post('/api/nav3/stop',{})">STOP</button>
<button onclick="post('/api/nav3/resume',{})">clear stop latch</button>
</div>

<h2>1. Reference map (no motion)</h2>
<div class=row>
 <label>at x</label><input id=mx value=842.5><label>y</label><input id=my value=157.5>
 <label>hdg</label><input id=mt value=0>
 <button class=go onclick="post('/api/nav3/map',{x:+v('mx'),y:+v('my'),theta_deg:+v('mt')})">BUILD MAP</button>
 <button onclick="get('/api/nav3/pose')">WHERE AM I</button>
 <button onclick="get('/api/nav3/pose?wide=1')">WHERE AM I (wide)</button>
</div>

<h2>2. Measure the hardware (moves a little)</h2>
<div class=row>
 <button onclick="post('/api/nav3/sweep',{duties:[22,23,24,25,26],ms:1500})">CRAWL SWEEP 22..26</button>
 <label>duty</label><input id=mfd value=23>
 <button onclick="post('/api/nav3/movingfix',{duty:+v('mfd'),ms:3000})">MOVING-FIX TEST</button>
</div>

<h2>3. Run until</h2>
<div class=row>
 <label>nudge mm</label><input id=nmm value=150><label>duty</label><input id=nd value=23>
 <button class=go onclick="post('/api/nav3/nudge',{mm:+v('nmm'),duty:+v('nd')})">NUDGE</button>
</div>
<div class=row>
 <label>turn to</label><input id=td value=0><label>duty</label><input id=tdu value=34>
 <button class=go onclick="post('/api/nav3/turn',{deg:+v('td'),duty:+v('tdu')})">TURN UNTIL</button>
</div>
<div class=row>
 <label>go to x</label><input id=gx value=842.5><label>y</label><input id=gy value=600>
 <label>face</label><input id=gf value="">
 <button class=go onclick="post('/api/nav3/goto',{x:+v('gx'),y:+v('gy'),face_deg:v('gf')})">GO TO</button>
</div>
<div class=row>
 <button onclick="post('/api/nav3/goto',{target:'m2'})">GO TO M2</button>
 <button onclick="post('/api/nav3/goto',{target:'home',face_deg:0})">GO HOME</button>
</div>

<h2>Status</h2>
<div class=card><div id=pose class=big>--</div><div id=meta></div></div>
<div class=card><pre id=log>--</pre></div>
<script>
function v(i){return document.getElementById(i).value}
function armed(){return document.getElementById('ok').checked}
async function post(u,b){
 if(u.indexOf('stop')<0&&u.indexOf('resume')<0&&u.indexOf('map')<0&&!armed()){
   alert('Tick "Area is clear" first.');return}
 b.confirm='area-clear';
 let r=await fetch(u,{method:'POST',headers:{'Content-Type':'application/json'},
   body:JSON.stringify(b)});let j=await r.json();
 if(!j.ok)alert(j.error||'failed');tick()}
async function get(u){let j=await(await fetch(u)).json();
 alert(JSON.stringify(j,null,1));tick()}
async function tick(){
 try{let s=await(await fetch('/api/nav3/status')).json();
  document.getElementById('pose').textContent = s.pose
    ? 'x '+s.pose[0]+'   y '+s.pose[1]+'   hdg '+s.pose[2]+'\\u00b0'
    : (s.mapped?'--':'no map yet');
  let m='map '+s.map_points+' pts | anchor '+JSON.stringify(s.anchor)+
        ' | crawl duty '+s.crawl_duty+' | turn duty '+s.turn_duty+
        ' | robot '+(s.robot_enabled?'ON':'<span class=err>OFF</span>')+
        ' | '+(s.busy?'<span class=warn>MOVING</span>':'idle');
  if(s.live&&s.live.dist!==undefined)m+=' | '+Math.round(s.live.dist)+'mm to go';
  if(s.live&&s.live.inlier!==undefined)m+=' | inlier '+s.live.inlier;
  document.getElementById('meta').innerHTML=m;
  let t=(s.log||[]).map(e=>'['+e.t+'] '+e.msg).join('\\n');
  if(s.last&&Object.keys(s.last).length)t+='\\n\\nLAST RESULT:\\n'+JSON.stringify(s.last,null,1);
  document.getElementById('log').textContent=t;
 }catch(e){}}
setInterval(tick,900);tick();
</script></body></html>"""


@app.route("/nav3")
def nav3_page():
    return NAV3_PAGE
