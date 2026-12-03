/*
 * FPMS Cortex - RUN panel: the surface the operator actually uses during a
 * competition run. One screen, nothing to hunt for.
 *
 * DESIGN DECISION THAT MATTERS: this panel has NO BACKEND OF ITS OWN. It calls
 * the existing map.* actions and reads the existing panel state.
 *
 * Why: Cortex loads each backend with spec_from_file_location under a unique
 * module name, so a `panel_run.py` that imported panel_map would get its OWN
 * SECOND COPY of panel_map, including a second _AUTO dict - two competing
 * interlocks, one of which no button could see. panel_map.py says it plainly:
 * "a button that only greys out its own control is theatre: anything else
 * calling the backend would still drive." So AUTO MODE, drive, power and plan
 * all stay in panel_map, and this panel is a view onto them.
 *
 * Live numbers come straight off the rover's rosbridge, the same way the Map
 * panel reads the scan and the pose: nothing is cached here, because a stale
 * readiness light is worse than a blank one.
 *
 * mount(root, api) -> { update(state), destroy() }
 */
const PANEL = 'run';
const READ_FROM = 'map';          // whose backend state and actions we use

// Thresholds. These are the gate between "it looks fine" and "it is fine".
const SCORE_GOOD = 0.90;          // LiDAR match below this is not a pose
const SCORE_OK = 0.75;
const HOME = { x: 223, y: 316 };
const HOME_NEAR_MM = 60;          // the localiser only locks near HOME
const SCAN_HZ_MIN = 8.0;
const STALE_MS = 3000;
const LINK_DEAD_S = 15;           // 3 missed R1ESP beats

const CSS = `
.frun{display:grid;gap:12px;grid-template-columns:minmax(0,1fr)}
.frun .card{background:var(--card,#151821);border:1px solid var(--line,#232838);
  border-radius:10px;padding:12px 14px}
.frun h3{font:600 12px/1.4 system-ui;letter-spacing:.08em;text-transform:uppercase;
  color:var(--dim,#8b93a7);margin:0 0 10px}
.frun .gate{display:flex;align-items:center;gap:14px;flex-wrap:wrap}
.frun .verdict{font:800 30px/1 system-ui;letter-spacing:.04em;padding:6px 16px;
  border-radius:10px;border:2px solid}
.frun .verdict.go{color:#34d399;border-color:#34d399;background:rgba(52,211,153,.10)}
.frun .verdict.no{color:#f87171;border-color:#f87171;background:rgba(248,113,113,.10)}
.frun .verdict.wait{color:#fbbf24;border-color:#fbbf24;background:rgba(251,191,36,.10)}
.frun .checks{display:grid;gap:6px;grid-template-columns:repeat(auto-fill,minmax(230px,1fr));
  margin-top:10px}
.frun .chk{display:flex;align-items:baseline;gap:8px;font:500 12px/1.5 system-ui;
  padding:6px 10px;border-radius:8px;background:#10131b;border:1px solid var(--line,#232838)}
.frun .chk b{font:700 11px/1.5 system-ui;letter-spacing:.06em;text-transform:uppercase;
  color:var(--dim,#8b93a7);min-width:84px}
.frun .chk .v{margin-left:auto;font:600 12px/1.5 ui-monospace,monospace}
.frun .chk.ok{border-color:rgba(52,211,153,.45)} .frun .chk.ok .v{color:#34d399}
.frun .chk.bad{border-color:rgba(248,113,113,.55)} .frun .chk.bad .v{color:#f87171}
.frun .chk.warn{border-color:rgba(251,191,36,.45)} .frun .chk.warn .v{color:#fbbf24}
.frun .alert{display:none;border-radius:10px;padding:14px 18px;
  background:rgba(248,113,113,.14);border:1px solid rgba(248,113,113,.6);
  color:#f87171;font:800 22px/1.3 system-ui;letter-spacing:.05em}
.frun .alert.on{display:block;animation:frpulse 1s ease-in-out infinite alternate}
.frun .alert small{display:block;font:500 12px/1.6 system-ui;letter-spacing:0;
  color:var(--ink,#e6e9f0);opacity:.85;margin-top:4px}
@keyframes frpulse{from{background:rgba(248,113,113,.10)}to{background:rgba(248,113,113,.26)}}
@media (prefers-reduced-motion: reduce){.frun .alert.on{animation:none}}
.frun .row{display:flex;gap:10px;flex-wrap:wrap;align-items:center}
.frun button{font:700 13px/1 system-ui;letter-spacing:.04em;padding:11px 16px;
  border-radius:9px;border:1px solid var(--line,#232838);background:#1b2030;
  color:var(--ink,#e6e9f0);cursor:pointer}
.frun button:hover:not(:disabled){border-color:#3b4b6a;background:#222840}
.frun button:disabled{opacity:.45;cursor:not-allowed}
.frun button.go{background:rgba(52,211,153,.16);border-color:rgba(52,211,153,.6);color:#34d399}
.frun button.stop{background:rgba(248,113,113,.18);border-color:rgba(248,113,113,.7);
  color:#fca5a5;font:800 16px/1 system-ui;padding:16px 28px}
.frun button.auto-on{background:rgba(251,191,36,.18);border-color:rgba(251,191,36,.7);color:#fbbf24}
.frun .nums{display:grid;gap:8px;grid-template-columns:repeat(auto-fill,minmax(150px,1fr))}
.frun .num{background:#10131b;border:1px solid var(--line,#232838);border-radius:8px;padding:8px 11px}
.frun .num span{display:block;font:600 10px/1.5 system-ui;letter-spacing:.07em;
  text-transform:uppercase;color:var(--dim,#8b93a7)}
.frun .num strong{font:700 19px/1.25 ui-monospace,monospace}
.frun .log{max-height:150px;overflow:auto;font:500 11px/1.6 ui-monospace,monospace;
  color:var(--dim,#8b93a7)}
.frun .log div{padding:1px 0}
.frun .note{font:500 11px/1.6 system-ui;color:var(--dim,#8b93a7);margin-top:8px}
`;

function h(tag, opt, kids) {
  const e = document.createElement(tag);
  const o = opt || {};
  if (o.cls) e.className = o.cls;
  if (o.text !== undefined) e.textContent = o.text;
  if (o.html !== undefined) e.innerHTML = o.html;
  for (const k in (o.attr || {})) e.setAttribute(k, o.attr[k]);
  (kids || []).forEach((c) => c && e.appendChild(c));
  return e;
}

export function mount(root, api) {
  const style = h('style', { text: CSS });
  const wrap = h('div', { cls: 'frun' });
  root.appendChild(style);
  root.appendChild(wrap);

  // ---- state we keep ----------------------------------------------------
  let cfg = null;              // map panel's state (rosbridge url, topics)
  let ws = null, wsUrl = null, wsOk = false;
  let pose = null, poseAt = 0;
  let score = null, scoreAt = 0;
  let scanAt = 0, scanTimes = [];
  let link = null, linkAt = 0;
  let alert = null;
  let busy = false;
  const logLines = [];

  const verdict = h('div', { cls: 'verdict wait', text: 'WAIT' });
  const gateWhy = h('div', { cls: 'note', text: 'connecting to the rover...' });
  const checks = h('div', { cls: 'checks' });
  const alertBox = h('div', { cls: 'alert' });
  const nums = h('div', { cls: 'nums' });
  const logBox = h('div', { cls: 'log' });

  const bAuto = h('button', { text: 'AUTO MODE: OFF' });
  // RUN M3 / RUN M1 / RUN M2 REMOVED (2026-10-25, operator): one-way drives only via the
  // FULL buttons on the Map tab (there, 3 s, HOME - and they queue mid-mission).
  const bHome = h('button', { text: 'GO HOME' });
  const bPlan = h('button', { text: 'PLAN M3 (no drive)' });
  const bStop = h('button', { cls: 'stop', text: '■ STOP' });

  wrap.appendChild(h('div', { cls: 'card' }, [
    h('h3', { text: 'go / no-go' }),
    h('div', { cls: 'gate' }, [verdict, gateWhy]),
    checks,
  ]));
  wrap.appendChild(alertBox);
  wrap.appendChild(h('div', { cls: 'card' }, [
    h('h3', { text: 'run' }),
    h('div', { cls: 'row' }, [bStop, bAuto]),
    h('div', { cls: 'row', attr: { style: 'margin-top:10px' } },
      [bHome, bPlan]),
    h('div', { cls: 'note', text:
      'AUTO MODE is the interlock, enforced server-side: with it OFF nothing '
      + 'can move the rover, including an alert. With it ON a zone alert can '
      + 'start the matching mission. Every drive here is operator-triggered.' }),
  ]));
  wrap.appendChild(h('div', { cls: 'card' }, [
    h('h3', { text: 'live' }), nums,
  ]));
  wrap.appendChild(h('div', { cls: 'card' }, [
    h('h3', { text: 'run log' }), logBox,
  ]));

  function say(msg) {
    const t = new Date().toLocaleTimeString();
    logLines.unshift(t + '  ' + msg);
    if (logLines.length > 60) logLines.pop();
    logBox.replaceChildren(...logLines.map((l) => h('div', { text: l })));
  }

  // ---- rosbridge: raw JSON, no roslibjs ---------------------------------
  // ALWAYS CONNECTING (2026-10-25 review): this tab still had the connect()
  // that returned early while the URL was unchanged, so one drop left it NO-GO
  // until a reload. Same rule as the Map tab: the tick reopens a socket that is
  // closed, stuck connecting 15 s, or silent 10 s.
  let wantUrl = null, wsTry = 0, wsMsgAt = 0, wsOpenAt = 0;
  function connect(url) { if (url) wantUrl = url; ensure(); }
  function ensure() {
    if (!wantUrl) return;
    const t = Date.now();
    const st = ws ? ws.readyState : 3;
    const stuck = st === 0 && t - wsTry > 15000;
    const silent = st === 1 && t - Math.max(wsMsgAt, wsOpenAt) > 10000;
    if (wantUrl === wsUrl && st <= 1 && !stuck && !silent) return;
    if (t - wsTry < 2000) return;
    wsTry = t;
    if (wsOk) { wsOk = false; draw(); }
    wsUrl = wantUrl;
    try { if (ws) ws.close(); } catch (e) { /* already gone */ }
    let s;
    try { s = new WebSocket(wsUrl); } catch (e) { say('rosbridge: ' + e.message); return; }
    ws = s;
    s.onopen = () => {
      if (s !== ws) return;
      wsOk = true; wsOpenAt = Date.now();
      say('rosbridge connected');
      // STOP is published as std_msgs/Bool - advertised now, not with the stop
      s.send(JSON.stringify({ op: 'advertise', topic: '/fpms/stop', type: 'std_msgs/msg/Bool' }));
      const sub = (topic, type) => s.send(JSON.stringify(
        { op: 'subscribe', topic, type, throttle_rate: 100 }));
      sub((cfg && cfg.pose_topic) || '/fpms/arena_pose', 'geometry_msgs/msg/PoseStamped');
      sub('/fpms/lidar_pose_score', 'std_msgs/msg/Float32');
      sub((cfg && cfg.scan_topic) || '/scan_fixed', 'sensor_msgs/msg/LaserScan');
      sub('/fpms/alert', 'std_msgs/msg/String');
      sub('/fpms/alert_link', 'std_msgs/msg/String');
      draw();
    };
    s.onclose = () => { if (s === ws) { wsOk = false; draw(); } };
    s.onerror = () => { if (s === ws) { wsOk = false; draw(); } };
    s.onmessage = (ev) => {
      if (s !== ws) return;
      wsMsgAt = Date.now();
      let m; try { m = JSON.parse(ev.data); } catch (e) { return; }
      if (m.op !== 'publish') return;
      const now = Date.now();
      if (m.topic === '/fpms/lidar_pose_score') { score = m.msg.data; scoreAt = now; }
      else if (m.topic === '/scan_fixed') {
        scanAt = now; scanTimes.push(now);
        if (scanTimes.length > 20) scanTimes.shift();
      } else if (m.topic === '/fpms/alert') {
        try {
          const a = JSON.parse(m.msg.data);
          alert = a;
          say('ALERT zone ' + a.zone + ' -> ' + (a.mission || '?')
              + (a.temp_c != null ? '  ' + a.temp_c + ' C' : '')
              + (a.node ? '  from ' + a.node : ''));
        } catch (e) { /* malformed; the next one will do */ }
      } else if (m.topic === '/fpms/alert_link') {
        try { link = JSON.parse(m.msg.data); linkAt = now; } catch (e) { /* ignore */ }
      } else {
        const p = m.msg && m.msg.pose;
        if (p) {
          const q = p.orientation;
          pose = {
            x: p.position.x, y: p.position.y,
            h: Math.atan2(2 * (q.w * q.z + q.x * q.y),
                          1 - 2 * (q.y * q.y + q.z * q.z)) * 180 / Math.PI,
          };
          poseAt = now;
        }
      }
      draw();
    };
  }

  // ---- the gate ---------------------------------------------------------
  function scanHz() {
    if (scanTimes.length < 4) return null;
    const dt = (scanTimes[scanTimes.length - 1] - scanTimes[0]) / 1000;
    return dt > 0 ? (scanTimes.length - 1) / dt : null;
  }

  function assess() {
    const now = Date.now();
    const out = [];
    const fresh = (t) => t && (now - t) < STALE_MS;

    out.push(wsOk
      ? { k: 'link', v: 'rosbridge up', s: 'ok' }
      : { k: 'link', v: 'NO rosbridge', s: 'bad' });

    if (!fresh(poseAt) || !pose) {
      out.push({ k: 'pose', v: 'no pose', s: 'bad' });
    } else {
      const d = Math.hypot(pose.x - HOME.x, pose.y - HOME.y);
      out.push({ k: 'pose', v: d.toFixed(0) + ' mm from HOME',
                 s: d <= HOME_NEAR_MM ? 'ok' : 'warn' });
    }

    if (!fresh(scoreAt) || score == null) {
      out.push({ k: 'match', v: 'no score', s: 'bad' });
    } else {
      out.push({ k: 'match', v: score.toFixed(3),
                 s: score >= SCORE_GOOD ? 'ok' : (score >= SCORE_OK ? 'warn' : 'bad') });
    }

    const hz = scanHz();
    out.push(hz == null
      ? { k: 'scan', v: 'no scan', s: 'bad' }
      : { k: 'scan', v: hz.toFixed(1) + ' Hz', s: hz >= SCAN_HZ_MIN ? 'ok' : 'bad' });

    if (!link) {
      out.push({ k: 'r1esp', v: 'no bridge', s: 'warn' });
    } else {
      const age = link.beat_age_s;
      out.push({ k: 'r1esp', v: link.alive
                   ? 'alive ' + (age != null ? age + ' s' : '')
                   : 'DEAD',
                 s: link.alive ? 'ok' : 'bad' });
    }

    const autoOn = !!(cfg && cfg.auto && cfg.auto.on);
    out.push({ k: 'auto mode', v: autoOn ? 'ON - alerts can drive' : 'OFF - cannot drive',
               s: autoOn ? 'warn' : 'ok' });
    return out;
  }

  function draw() {
    const rows = assess();
    checks.replaceChildren(...rows.map((r) => h('div', { cls: 'chk ' + r.s }, [
      h('b', { text: r.k }), h('span', { cls: 'v', text: r.v }),
    ])));

    const bad = rows.filter((r) => r.s === 'bad');
    // A WARN never blocks: an operator may deliberately start off-HOME, and
    // AUTO MODE being on is a warning, not a fault. Only a missing or
    // untrustworthy input is NO-GO.
    if (bad.length === 0) {
      verdict.className = 'verdict go'; verdict.textContent = 'GO';
      gateWhy.textContent = 'every input present and trustworthy';
    } else {
      verdict.className = 'verdict no'; verdict.textContent = 'NO-GO';
      gateWhy.textContent = bad.map((b) => b.k + ': ' + b.v).join('   |   ');
    }

    if (alert) {
      alertBox.className = 'alert on';
      alertBox.replaceChildren(
        h('span', { text: 'ZONE ' + alert.zone + ' ALERT  ->  ' + (alert.mission || '?') }),
        h('small', { text: (alert.node || 'node') + '   '
          + (alert.temp_c != null ? alert.temp_c + ' C   ' : '')
          + (alert.sender || '') + '   '
          + (alert.at ? new Date(alert.at * 1000).toLocaleTimeString() : '')
          + (JSON.parse(alert.raw || '{}').test ? '   (TEST frame)' : '') }),
      );
    } else {
      alertBox.className = 'alert';
    }

    const n = (lbl, val) => h('div', { cls: 'num' },
      [h('span', { text: lbl }), h('strong', { text: val })]);
    nums.replaceChildren(
      n('x mm', pose ? pose.x.toFixed(0) : '--'),
      n('y mm', pose ? pose.y.toFixed(0) : '--'),
      n('heading', pose ? pose.h.toFixed(1) + '°' : '--'),
      n('match', score != null ? score.toFixed(3) : '--'),
      n('scan hz', scanHz() != null ? scanHz().toFixed(1) : '--'),
      n('alerts', link && link.alerts != null ? String(link.alerts) : '--'),
    );

    const autoOn = !!(cfg && cfg.auto && cfg.auto.on);
    bAuto.textContent = 'AUTO MODE: ' + (autoOn ? 'ON' : 'OFF');
    bAuto.className = autoOn ? 'auto-on' : '';
    [bHome, bPlan].forEach((b) => { b.disabled = busy; });
  }

  // ---- actions: all of them go through panel_map ------------------------
  async function call(action, params, label) {
    if (!api.call) { say('no api.call in this Cortex build'); return; }
    busy = true; draw();
    say(label + ': sent');
    try {
      const r = await api.call(READ_FROM, action, params || {});
      say(label + ': ' + (r && (r.final || r.detail || JSON.stringify(r).slice(0, 140))));
    } catch (e) {
      // api.call throws on ok:false and attaches the payload as err.result.
      const why = (e && e.result && (e.result.why || e.result.error)) || (e && e.message) || 'failed';
      say(label + ': REFUSED - ' + why);
    } finally {
      busy = false; draw();
    }
  }

  bAuto.onclick = () => {
    const want = !(cfg && cfg.auto && cfg.auto.on);
    call('auto', { on: want }, 'AUTO MODE ' + (want ? 'ON' : 'OFF'));
  };
  bHome.onclick = () => call('drive', { target: 'HOME' }, 'GO HOME');
  bPlan.onclick = () => call('plan', { target: 'M3' }, 'PLAN M3');
  bStop.onclick = () => {
    // Belt and braces, in this order. The STM32 LATCHES its last motor
    // command, so cutting the stack is not by itself a stop: a zero Twist is.
    if (ws && wsOk) {
      try {
        ws.send(JSON.stringify({ op: 'publish', topic: '/fpms/stop',
                                 msg: { data: true } }));
        say('STOP: /fpms/stop published');
      } catch (e) { say('STOP: publish failed - ' + e.message); }
    }
    call('power', { state: 'off' }, 'STOP (power off + disarm)');
  };

  // ---- lifecycle --------------------------------------------------------
  function apply(full) {
    const m = ((full || {}).panels || {})[READ_FROM];
    if (m) { cfg = m; connect(m.rosbridge); }
    draw();
  }
  apply(api.state);
  const tick = setInterval(() => { ensure(); draw(); }, 1000);

  return {
    update(full) { apply(full); },
    destroy() {
      clearInterval(tick);
      wantUrl = null;
      try { if (ws) ws.close(); } catch (e) { /* already gone */ }
      root.replaceChildren();
    },
  };
}
