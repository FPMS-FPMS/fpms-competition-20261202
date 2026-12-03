"""Live view of what the mission is thinking, on http://<rover>:8099

    from fpms_rover2 import live
    live.start()                      # background thread, never blocks
    live.set(step="MOVE 1", pose=..., route=..., obstacles=...)
    live.event("re-planned: obstacle moved 240mm")

WHY THIS IS A SEPARATE MODULE WITH NO DEPENDENCIES
--------------------------------------------------
It is watched while the rover is driving, so it must never be able to stop
the rover. Everything here is wrapped: a browser that disconnects mid-write,
a port already taken, a client asking for a path that does not exist - none
of them may raise into the mission thread. `set()` and `event()` swallow
their own errors on purpose.

It also holds no lock the mission waits on. The state is swapped by
rebinding a dict, which is atomic in CPython, so a reader either gets the
old dict or the new one and never a half-built one.
"""
import json
import os
import tempfile
import threading
import time
try:
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
except ImportError:                       # pragma: no cover
    ThreadingHTTPServer = None

PORT = 8099
STATE_FILE = "/tmp/fpms_live.json"
_state = {"t": 0.0, "step": "idle", "events": []}
_started = False


def _write(s):
    """Publish to a file so a STANDALONE viewer can serve it.

    The in-process server dies with the mission - a run lasts about seventy
    seconds, which is no use as a dashboard you leave open. Writing the state
    out means `scripts/live_view.py` can hold the page up permanently and the
    mission just drops its picture into a file.

    Atomic, so a reader never sees half a write.
    """
    try:
        d = os.path.dirname(STATE_FILE) or "."
        fd, tmp = tempfile.mkstemp(dir=d, prefix=".fpms_live")
        with os.fdopen(fd, "w") as f:
            json.dump(s, f)
        os.replace(tmp, STATE_FILE)
        try:
            os.chmod(STATE_FILE, 0o666)   # so any user can serve it
        except Exception:
            pass
    except Exception:
        pass


def set(**kw):
    """Merge fields into the published state. Never raises."""
    global _state
    try:
        s = dict(_state)
        s.update(kw)
        s["t"] = time.time()
        _state = s
        _write(s)
    except Exception:
        pass


def event(text):
    """Add a timestamped line to the event feed. Never raises."""
    global _state
    try:
        s = dict(_state)
        evs = list(s.get("events", []))
        evs.append({"t": time.strftime("%H:%M:%S"), "text": str(text)})
        s["events"] = evs[-40:]
        s["t"] = time.time()
        _state = s
        _write(s)
    except Exception:
        pass


def snapshot():
    return _state


class _H(BaseHTTPRequestHandler if ThreadingHTTPServer else object):
    def log_message(self, *a):
        pass                              # never spam the mission's stdout

    def do_GET(self):
        try:
            if self.path.startswith("/state"):
                # prefer the file, so a standalone viewer shows whatever the
                # last run published even after that run has ended
                body = None
                try:
                    with open(STATE_FILE) as f:
                        body = f.read().encode()
                except Exception:
                    pass
                if not body:
                    body = json.dumps(_state).encode()
                ctype = "application/json"
            else:
                body = PAGE.encode()
                ctype = "text/html; charset=utf-8"
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)
        except Exception:
            pass                          # a browser that went away is not
                                          # the mission's problem


def start(port=PORT):
    """Start the server in a daemon thread. Returns True if it is listening."""
    global _started
    if _started or ThreadingHTTPServer is None:
        return _started
    try:
        srv = ThreadingHTTPServer(("0.0.0.0", port), _H)
    except Exception:
        return False                      # port taken: carry on without it
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    _started = True
    return True


PAGE = """<!doctype html><meta charset=utf-8>
<title>FPMS Rover 2 - live</title>
<style>
 :root{--bg:#0d1412;--ink:#e6efec;--dim:#8fa39e;--line:#233a34;
       --route:#5ac8bc;--rover:#e8a34a;--haz:#e8756a;--zone:#7fcb92}
 *{box-sizing:border-box} body{margin:0;background:var(--bg);color:var(--ink);
   font:13px/1.5 ui-monospace,Menlo,Consolas,monospace}
 .wrap{display:flex;gap:14px;padding:14px;flex-wrap:wrap}
 canvas{background:#101a18;border:1px solid var(--line);border-radius:4px}
 .side{flex:1;min-width:280px;max-width:520px}
 h1{font-size:15px;margin:0 0 10px;letter-spacing:.06em;color:var(--dim);
    text-transform:uppercase}
 .k{color:var(--dim)} .v{color:var(--ink)}
 table{border-collapse:collapse;width:100%;margin-bottom:12px}
 td{padding:2px 8px 2px 0;vertical-align:top}
 td.n{text-align:right;font-variant-numeric:tabular-nums}
 #ev{border-top:1px solid var(--line);padding-top:8px;max-height:46vh;
     overflow:auto}
 #ev div{padding:1px 0} #ev .t{color:var(--dim);margin-right:8px}
 .stale{color:var(--haz)}
</style>
<div class=wrap>
 <canvas id=c width=520 height=640></canvas>
 <div class=side>
  <h1>FPMS Rover 2 &mdash; live</h1>
  <table id=t></table>
  <div id=ev></div>
 </div>
</div>
<script>
// arena is 1000 x 1200mm; zones sit above it at y=1357.5
const MX=40, MY=40, S=0.42, H=640;
const px=(x,y)=>[MX+x*S, H-MY-y*S];
function draw(s){
 const c=document.getElementById('c'), g=c.getContext('2d');
 g.clearRect(0,0,c.width,c.height);
 const cs=getComputedStyle(document.documentElement);
 const col=n=>cs.getPropertyValue(n).trim();
 // arena
 g.strokeStyle=col('--line'); g.lineWidth=1.5;
 let a=px(0,0), b=px(1000,1200);
 g.strokeRect(a[0],b[1],b[0]-a[0],a[1]-b[1]);
 // zones
 for(const [name,z] of Object.entries(s.zones||{})){
  const p=px(z[0],z[1]);
  g.fillStyle=col('--zone'); g.beginPath();
  g.arc(p[0],p[1],6,0,7); g.fill();
  g.fillText(name,p[0]+9,p[1]+4);
 }
 // what the LiDAR sees right now
 g.fillStyle='#2f4a44';
 for(const q of (s.clusters||[])){const p=px(q[0],q[1]);
  g.beginPath(); g.arc(p[0],p[1],2,0,7); g.fill();}
 // mapped obstacles
 for(const o of (s.obstacles||[])){
  const p=px(o[0],o[1]);
  g.strokeStyle=col('--haz'); g.lineWidth=2; g.beginPath();
  g.arc(p[0],p[1],Math.max(3,o[2]*S),0,7); g.stroke();
 }
 // planned route
 const r=s.route;
 if(r&&r.length){g.strokeStyle=col('--route'); g.lineWidth=2.5;
  g.beginPath(); let p0=px(r[0][0],r[0][1]); g.moveTo(p0[0],p0[1]);
  for(const q of r.slice(1)){const p=px(q[0],q[1]); g.lineTo(p[0],p[1]);}
  g.stroke();
  for(const q of r){const p=px(q[0],q[1]);
   g.fillStyle=col('--route'); g.beginPath(); g.arc(p[0],p[1],3,0,7); g.fill();}
 }
 // the rover, as its real 320x260 footprint
 if(s.pose){
  const [x,y,h]=s.pose, p=px(x,y);
  g.save(); g.translate(p[0],p[1]); g.rotate(-h*Math.PI/180);
  g.strokeStyle=col('--rover'); g.lineWidth=2;
  g.strokeRect(-120*S,-130*S,320*S,260*S);
  g.beginPath(); g.moveTo(0,0); g.lineTo(200*S,0); g.stroke();
  g.restore();
 }
}
function row(k,v,cls){return '<tr><td class=k>'+k+'</td><td class="v n '+
 (cls||'')+'">'+v+'</td></tr>';}
async function tick(){
 try{
  const s=await (await fetch('/state',{cache:'no-store'})).json();
  draw(s);
  const age=(Date.now()/1000 - (s.t||0));
  let h='';
  h+=row('step', s.step||'-');
  if(s.pose) h+=row('pose', s.pose[0].toFixed(0)+', '+s.pose[1].toFixed(0)+
     '  '+(s.pose[2]>=0?'+':'')+s.pose[2].toFixed(1)+'&deg;');
  if(s.target!=null) h+=row('target', s.target);
  if(s.clearance!=null) h+=row('planned clearance', s.clearance.toFixed(0)+' mm');
  if(s.nearest!=null) h+=row('nearest to body', s.nearest.toFixed(0)+' mm',
     s.nearest<85?'stale':'');
  if(s.replans!=null) h+=row('re-plans', s.replans);
  if(s.sprayed!=null) h+=row('sprayed', s.sprayed?'yes':'no');
  h+=row('feed age', age.toFixed(1)+' s', age>5?'stale':'');
  document.getElementById('t').innerHTML=h;
  document.getElementById('ev').innerHTML=(s.events||[]).slice().reverse()
   .map(e=>'<div><span class=t>'+e.t+'</span>'+e.text+'</div>').join('');
 }catch(e){}
 setTimeout(tick,300);
}
tick();
</script>
"""
