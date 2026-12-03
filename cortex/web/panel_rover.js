/* panel_rover - ROVER panel for the FPMS app.
 *
 * The live picture of Rover 2, merged in from the standalone ground-station
 * dashboard so this machine runs ONE application.
 *
 * TWO TRANSPORTS, ON PURPOSE
 * --------------------------
 *   LiDAR   this panel opens its own WebSocket straight to the rover's
 *           rosbridge (ws://<rover>:9090). rosbridge already speaks the
 *           protocol a browser wants; routing it through the Cortex backend
 *           would add a hop and a copy for no gain.
 *   camera  a plain <img> pointed at the rover's JPEG endpoint. There is no
 *           MJPEG multipart stream, so it is a timed refresh with a
 *           cache-buster. The source is ~2 fps; polling faster only wastes
 *           the link.
 *   the rest arrives in panel state from panel_rover.py, which answers only
 *           what a browser cannot: ICMP reachability, and the rover's own
 *           HTTP telemetry.
 *
 * IT WORKS WITHIN THE ROSBRIDGE WHITELIST, NOT AROUND IT. topics_glob admits
 * [/estop, /fpms/*, /clicked_point, /scan_lidar, /odom_raw, /odom, /imu,
 *  /battery, /wheel_ticks, /wheel_duty, /fpms_health, /diagnostics, /rosout].
 * /cmd_vel and /cmd_duty are deliberately absent so no browser tab can drive
 * this robot, and this panel does not ask for them.
 *
 * A subscribe OUTSIDE that glob is accepted with no error and then delivers
 * nothing forever, and ROS 2 rosbridge never sends `status` frames at all - a
 * bad subscribe is total silence. So every feed here carries its own
 * staleness watchdog rather than waiting for an error that cannot arrive.
 *
 * mount(root, api) -> { update(state), destroy() }
 */
const PANEL = 'rover';

/* Every one of these is inside topics_glob. */
const TOPICS = [
  ['/scan_lidar',               'sensor_msgs/msg/LaserScan', 120],
  ['/estop',                    'std_msgs/msg/Bool',         500],
  ['/fpms/mission/batt_v',      'std_msgs/msg/Float32',     1000],
  ['/fpms/mission/state',       'std_msgs/msg/String',       500],
  ['/fpms/mission/armed',       'std_msgs/msg/Bool',         500],
  ['/fpms/mission/heading_deg', 'std_msgs/msg/Float32',      500],
  ['/fpms/mission/front_mm',    'std_msgs/msg/Float32',      500],
  ['/fpms/camera/hazard',       'std_msgs/msg/Bool',         800],
  ['/fpms/camera/ceiling_deg',  'std_msgs/msg/Float32',      800],
  ['/fpms/camera/detections',   'std_msgs/msg/String',       500],
];

const CSS = `
.frov{display:grid;gap:12px;grid-template-columns:minmax(300px,1.1fr) minmax(260px,1fr)}
@media(max-width:900px){.frov{grid-template-columns:1fr}}
.frov .card{background:var(--card,#151821);border:1px solid var(--line,#232838);
  border-radius:10px;padding:12px 14px}
.frov .wide{grid-column:1/-1}
.frov h3{font:600 12px/1.4 system-ui;letter-spacing:.08em;text-transform:uppercase;
  color:var(--dim,#8b93a7);margin:0 0 8px;display:flex;gap:8px;align-items:center}
.frov canvas{width:100%;display:block;background:#080b12;border-radius:8px;
  border:1px solid var(--line,#232838)}
.frov img.cam{width:100%;display:block;border-radius:8px;
  border:1px solid var(--line,#232838);background:#080b12}
.frov .camoff{padding:24px 10px;text-align:center;color:var(--dim,#8b93a7);
  background:#080b12;border:1px dashed var(--line,#232838);border-radius:8px}
.frov .kv{display:grid;grid-template-columns:auto 1fr;gap:3px 10px;font:400 12px/1.5 system-ui}
.frov .kv b{font-weight:500;color:var(--dim,#8b93a7)}
.frov .kv span{text-align:right;font-family:ui-monospace,monospace}
.frov .big{font:600 26px/1.1 ui-monospace,monospace}
.frov .tag{display:inline-block;font:500 10px/1.6 system-ui;padding:1px 7px;
  border-radius:999px;border:1px solid var(--line,#232838);color:var(--dim,#8b93a7)}
.frov .ok{color:var(--ok,#4ade80)} .frov .warn{color:var(--warn,#fbbf24)}
.frov .bad{color:var(--bad,#f87171)} .frov .dim{color:var(--dim,#8b93a7)}
.frov .tag.ok{border-color:rgba(74,222,128,.4)}
.frov .tag.warn{border-color:rgba(251,191,36,.4)}
.frov .tag.bad{border-color:rgba(248,113,113,.4)}
.frov .alert{font:500 12px/1.5 system-ui;border-radius:8px;padding:9px 11px;margin-bottom:10px}
.frov .alert.bad{color:var(--bad,#f87171);background:rgba(248,113,113,.08);
  border:1px solid rgba(248,113,113,.28)}
.frov .alert.warn{color:var(--warn,#fbbf24);background:rgba(251,191,36,.08);
  border:1px solid rgba(251,191,36,.28)}
.frov .alert.dim{color:var(--dim,#8b93a7);background:rgba(139,147,167,.06);
  border:1px solid var(--line,#232838)}
.frov .note{font:400 11px/1.5 system-ui;color:var(--dim,#8b93a7);margin-top:8px}
.frov .legend{display:flex;gap:12px;flex-wrap:wrap;font:400 11px/1.5 system-ui;
  color:var(--dim,#8b93a7);margin-top:6px}
.frov .sw{display:inline-block;width:9px;height:9px;border-radius:2px;margin-right:4px}
`;

function h(tag, attrs = {}, kids = []) {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (k === 'text') e.textContent = v;
    else if (k === 'class') e.className = v;
    else e.setAttribute(k, v);
  }
  for (const c of [].concat(kids)) if (c) e.append(c);
  return e;
}
const f = (v, d = 1) => (v == null || Number.isNaN(Number(v)) ? '-' : Number(v).toFixed(d));

export function mount(root, api = {}) {
  const style = h('style', { text: CSS });
  const el = h('div', { class: 'frov' });
  root.replaceChildren(style, el);

  /* ---- persistent DOM, so a 4 Hz update() does not rebuild the canvas ---- */
  const cv = h('canvas', { width: 600, height: 600 });
  const camImg = h('img', { class: 'cam', alt: 'rover camera' });
  const camOff = h('div', { class: 'camoff', text: 'no camera - rover not answering' });
  const alerts = h('div');
  const kvRover = h('div', { class: 'kv' });
  const kvCam = h('div', { class: 'kv' });
  const battBig = h('div', { class: 'big', text: '-' });
  const waterBig = h('div', { class: 'big', text: '-' });
  const waterNote = h('div', { class: 'note' });
  const pills = h('div', { style: 'display:flex;gap:6px;flex-wrap:wrap;margin-bottom:8px' });

  const pScan = h('span', { class: 'tag', text: 'scan --' });
  const pWs = h('span', { class: 'tag', text: 'rosbridge --' });
  const pLink = h('span', { class: 'tag', text: 'link --' });
  const pEstop = h('span', { class: 'tag', text: 'estop --' });
  pills.append(pLink, pWs, pScan, pEstop);

  el.append(
    h('div', { class: 'card wide' }, [alerts, pills]),
    // The LiDAR top-down view moved to the LiDAR tab (2026-09-28), where it is
    // drawn on the fixed arena map at the rover's live pose.
    h('div', { class: 'card' }, [
      h('h3', { text: 'Camera - what the rover can see' }),
      camImg, camOff, kvCam,
      h('div', { class: 'note', text:
        'The camera points UP at the room, not down at the arena. Boxes are drawn '
        + 'by the rover. Detection is intermittent BY DESIGN - the target appears in '
        + 'roughly a fifth of frames at 0.23-0.34 confidence, but its bearing is good '
        + 'to 0.1 degrees when it does. A missing detection is not a fault.' }),
    ]),
    h('div', { class: 'card' }, [
      h('h3', { text: 'Pack' }), battBig,
      h('div', { class: 'note', text:
        '12.2 V healthy - 11.6 V marginal - 11.4 V is the floor. Below about '
        + '11.4 V the turns stop delivering: it drives straight, then fails to '
        + 'complete a turn, which reads as a navigation bug rather than a flat pack.' }),
    ]),
    h('div', { class: 'card' }, [
      h('h3', { text: 'Water' }), waterBig, waterNote,
    ]),
    h('div', { class: 'card wide' }, [h('h3', { text: 'Rover' }), kvRover]),
  );
  camOff.style.display = 'none';

  /* ------------------------------------------------------------ rosbridge */
  let ws = null, wsOpen = false, backoff = 800, dead = false, retryTimer = null;
  let scan = null, scanAt = 0;
  const ros = {};                    // topic -> last msg
  let estop = null, battV = null;
  const detHist = [];                // rolling "seen in N of last M"

  function connect(url) {
    if (dead || !url) return;
    try { ws = new WebSocket(url); } catch (e) { return retry(url); }
    ws.onopen = () => {
      wsOpen = true; backoff = 800;
      tag(pWs, 'rosbridge up', 'ok');
      for (const [t, ty, r] of TOPICS) {
        try {
          ws.send(JSON.stringify({ op: 'subscribe', topic: t, type: ty,
                                   throttle_rate: r, queue_length: 1 }));
        } catch (e) { /* socket died mid-subscribe; onclose will retry */ }
      }
    };
    ws.onclose = () => { wsOpen = false; tag(pWs, 'rosbridge lost', 'bad'); retry(url); };
    ws.onerror = () => {};
    ws.onmessage = (ev) => {
      let m; try { m = JSON.parse(ev.data); } catch (e) { return; }
      if (m.op !== 'publish') return;
      ros[m.topic] = m.msg;
      if (m.topic === '/scan_lidar') { scan = m.msg; scanAt = Date.now(); draw(); }
      else if (m.topic === '/estop') { estop = !!m.msg.data; }
      else if (m.topic === '/fpms/mission/batt_v') { battV = Number(m.msg.data); }
      else if (m.topic === '/fpms/camera/detections') {
        let d = null; try { d = JSON.parse(m.msg.data); } catch (e) { return; }
        const n = ((d && d.detections) || []).length;
        detHist.push(n > 0);
        if (detHist.length > 40) detHist.shift();
      }
    };
  }
  function retry(url) {
    if (dead) return;
    clearTimeout(retryTimer);
    retryTimer = setTimeout(() => connect(url), backoff);
    backoff = Math.min(backoff * 1.7, 8000);
  }
  function tag(el, text, cls) { el.textContent = text; el.className = 'tag' + (cls ? ' ' + cls : ''); }

  /* --------------------------------------------------------------- canvas */
  let BODY = { front: 200, back: -120, half_width: 130 };

  function draw() {
    return;            // LiDAR view lives on the LiDAR tab now
    const g = cv.getContext('2d');
    const W = cv.width, H = cv.height, cx = W / 2, cy = H / 2;
    g.fillStyle = '#080b12'; g.fillRect(0, 0, W, H);

    const maxM = 4.0;                              // range_max is 6 m; 4 fills the frame
    const s = (Math.min(W, H) / 2 - 14) / maxM;    // px per metre

    g.strokeStyle = '#1b2333'; g.lineWidth = 1;
    for (let r = 1; r <= maxM; r++) {
      g.beginPath(); g.arc(cx, cy, r * s, 0, Math.PI * 2); g.stroke();
    }
    g.beginPath(); g.moveTo(cx, 0); g.lineTo(cx, H); g.moveTo(0, cy); g.lineTo(W, cy); g.stroke();

    if (scan && scan.ranges && scan.ranges.length) {
      const n = scan.ranges.length;                // never hardcoded
      const rmin = scan.range_min || 0.12, rmax = scan.range_max || 6.0;
      g.fillStyle = '#4aa8ff';
      for (let i = 0; i < n; i++) {
        const d = scan.ranges[i];
        if (d == null || !isFinite(d) || d < rmin || d > rmax) continue;
        const a = scan.angle_min + i * scan.angle_increment;
        // ROS: x forward, y left. Screen: nose up.
        const sx = cx - (d * Math.sin(a)) * s;
        const sy = cy - (d * Math.cos(a)) * s;
        g.fillRect(sx - 1.2, sy - 1.2, 2.4, 2.4);
      }
    }

    const fr = BODY.front / 1000, bk = BODY.back / 1000, hw = BODY.half_width / 1000;
    g.strokeStyle = '#4ade80'; g.lineWidth = 1.6;
    g.beginPath();
    g.moveTo(cx - hw * s, cy - fr * s); g.lineTo(cx + hw * s, cy - fr * s);
    g.lineTo(cx + hw * s, cy - bk * s); g.lineTo(cx - hw * s, cy - bk * s);
    g.closePath(); g.stroke();
    g.fillStyle = '#4ade80';
    g.beginPath();
    g.moveTo(cx, cy - (fr + 0.05) * s);
    g.lineTo(cx - 0.045 * s, cy - fr * s);
    g.lineTo(cx + 0.045 * s, cy - fr * s);
    g.closePath(); g.fill();
    g.fillStyle = '#fbbf24';
    g.beginPath(); g.arc(cx, cy, 3, 0, Math.PI * 2); g.fill();
  }

  /* --------------------------------------------------------------- camera */
  let camUrl = null, camBusy = false, camOk = false;
  const camTimer = setInterval(() => {
    if (!camUrl || camBusy) return;
    camBusy = true;
    const probe = new Image();
    probe.onload = () => {
      camImg.src = probe.src; camImg.style.display = 'block';
      camOff.style.display = 'none'; camOk = true; camBusy = false;
    };
    probe.onerror = () => {
      camImg.style.display = 'none'; camOff.style.display = 'block';
      camOk = false; camBusy = false;
    };
    probe.src = camUrl + '?t=' + Date.now();
  }, 500);

  /* staleness watchdog - rosbridge cannot tell us a feed died */
  const watch = setInterval(() => {
    const age = scanAt ? (Date.now() - scanAt) / 1000 : null;
    if (age == null) tag(pScan, 'scan none', 'bad');
    else if (age > 3) tag(pScan, 'scan STALE ' + age.toFixed(0) + 's', 'bad');
    else tag(pScan, 'scan ' + (scan ? scan.ranges.length : 0) + ' pts', 'ok');

    if (estop === null) tag(pEstop, 'estop --');
    else tag(pEstop, estop ? 'ESTOP ASSERTED' : 'estop clear', estop ? 'bad' : 'ok');
    renderAlerts();
    renderBatt();
  }, 1000);

  function renderBatt() {
    if (battV == null) { battBig.textContent = '-'; battBig.className = 'big dim'; return; }
    battBig.textContent = f(battV, 2) + ' V';
    battBig.className = 'big ' + (battV > 12.0 ? 'ok' : (battV >= 11.4 ? 'warn' : 'bad'));
  }

  function renderAlerts() {
    const out = [];
    if (estop) {
      out.push(h('div', { class: 'alert bad', text:
        'ESTOP IS LATCHED. /estop is published TRANSIENT_LOCAL and only ever set '
        + 'true - there is no clear path in the code, so it stays asserted for the '
        + 'life of the process and every later subscriber receives it. The rover '
        + 'turns normally for 10-15 s and then dies mid-turn, which looks exactly '
        + 'like a flat battery. Fix: restart fpms-cored from the Mission panel.' }));
    }
    if (battV != null && battV < 11.4) {
      out.push(h('div', { class: 'alert bad', text:
        'PACK AT ' + f(battV, 2) + ' V - BELOW THE 11.4 V FLOOR. Turns stop '
        + 'delivering below about 11.4 V. A run started now will probably not finish.' }));
    } else if (battV != null && battV < 11.6) {
      out.push(h('div', { class: 'alert warn', text:
        'Pack at ' + f(battV, 2) + ' V - marginal. 11.4 V is the floor.' }));
    }
    if (lastUp === false) {
      out.push(h('div', { class: 'alert dim', text:
        'Rover unreachable. This is a normal state, not an error - the panel keeps '
        + 'working. There is NO remote power-on: use the physical switch.' }));
    }
    alerts.replaceChildren(...out);
  }

  /* ------------------------------------------------------------ from core */
  let lastUp = null, wired = false;

  function update(full) {
    const st = ((full || {}).panels || {})[PANEL];
    if (!st) return;

    if (st.body_mm) BODY = st.body_mm;
    camUrl = st.camera_url || camUrl;
    if (!wired && st.rosbridge) { wired = true; connect(st.rosbridge); }

    lastUp = st.up;
    tag(pLink, st.up ? ('link up ' + (st.rtt_ms != null ? f(st.rtt_ms, 0) + ' ms' : ''))
                     : 'link DOWN', st.up ? 'ok' : 'bad');

    const c = st.camera || {};
    const seen = detHist.reduce((a, b) => a + (b ? 1 : 0), 0);
    kvCam.replaceChildren(
      ...pair('frame age', c.age_s != null ? f(c.age_s, 2) + ' s' : '-'),
      ...pair('frames', c.frames != null ? String(c.frames) : '-'),
      ...pair('resolution', c.width ? c.width + 'x' + c.height : '-'),
      ...pair('seen in', detHist.length ? (seen + ' of last ' + detHist.length + ' frames') : '-'),
      ...pair('best conf', c.best ? f(c.best.conf, 2) + '  ' + (c.best.label || '?') : 'not in this frame'),
      ...pair('bearing', c.best && c.best.bearing_deg != null ? f(c.best.bearing_deg, 1) + ' deg' : '-'),
      ...pair('ceiling', ros['/fpms/camera/ceiling_deg']
        ? f(ros['/fpms/camera/ceiling_deg'].data, 1) + ' deg' : '-'),
      ...pair('hazard ahead', ros['/fpms/camera/hazard']
        ? (ros['/fpms/camera/hazard'].data ? 'YES' : 'no') : '-'),
    );

    const w = st.water || {};
    // 2026-12-02 roadmap step 6: ONE water number everywhere = the spray count (the LiDAR page shows the same). Rover 2
    // has no level sensor it can trust; the strip / learned level is shown small, information only - nothing refuses on it.
    const ar = (((full || {}).panels || {}).mission || {}).auto_refill || {};
    if (typeof ar.sprays === 'number') {
      const per = ar.per_tank || 3, left = Math.max(0, per - ar.sprays);
      waterBig.textContent = ar.sprays + ' of ' + per + ' sprays used';
      waterBig.className = 'big ' + (left === 0 ? 'bad' : left === 1 ? 'warn' : '');
    } else {
      waterBig.textContent = 'count unknown';
      waterBig.className = 'big warn';
    }
    waterNote.textContent = 'The spray count is the gauge. Level sensor (information only, not trusted): '
      + (w.known ? ((w.from_level ? 'learned ' + w.pct + ' %, strip ' + w.strip_pct + ' %' : 'strip ' + w.pct + ' %')
                    + ', raw ' + w.raw + (w.fault ? '  FAULT ' + w.fault : ''))
                 : (w.note || 'no reading'));

    kvRover.replaceChildren(
      ...pair('host', st.host || '-'),
      ...pair('rosbridge', st.rosbridge || '-'),
      ...pair('mission state', ros['/fpms/mission/state'] ? ros['/fpms/mission/state'].data : '-'),
      ...pair('armed', ros['/fpms/mission/armed']
        ? (ros['/fpms/mission/armed'].data ? 'ARMED' : 'disarmed') : '-'),
      ...pair('heading', ros['/fpms/mission/heading_deg']
        ? f(ros['/fpms/mission/heading_deg'].data, 1) + ' deg' : '-'),
      ...pair('front', ros['/fpms/mission/front_mm']
        ? f(ros['/fpms/mission/front_mm'].data, 0) + ' mm' : '-'),
      ...pair('camera source', camOk ? 'live' : 'not answering'),
    );
    renderAlerts();
  }

  function pair(k, v) { return [h('b', { text: k }), h('span', { text: String(v) })]; }

  draw();
  if (api && api.state) update(api.state);

  return {
    update,
    destroy() {
      dead = true;
      clearInterval(camTimer); clearInterval(watch); clearTimeout(retryTimer);
      try { if (ws) ws.close(); } catch (e) { /* already gone */ }
      ws = null;
    },
  };
}
