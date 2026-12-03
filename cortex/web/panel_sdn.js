/*
 * FPMS Cortex - SDN panel: the real field network (zone sensors + rovers) as a
 * software-defined network, in 3D, with the VNF chain every sensor alert passes.
 *
 * Backend panel_sdn.py: discovery every 2 s (zone heartbeats, rover probes, the
 * ESP-NOW receiver, the Cloudflare edge), one flow per (source, class) with a
 * primary and a backup path, the VNF chain (classify -> quarantine -> rate meter
 * -> dispatch -> notify) that panel_mission's sensor dispatch calls, and the
 * southbound control to the sensors (UDP 8791).
 *
 * 3D: three planes stacked in space - data (sensors, rovers), control (HQ),
 * functions (the VNF chain + the edge). Positions are LOGICAL, not physical:
 * nobody has measured where the sensors stand, so the picture does not pretend.
 * Drag to turn it. Plain canvas, no library, works offline.
 *
 * mount(root, api) -> { update(state), destroy() }
 */
const PANEL = 'sdn';

const CSS = `
.fsdn{display:grid;gap:12px;grid-template-columns:minmax(0,1.5fr) minmax(300px,1fr)}
@media(max-width:1100px){.fsdn{grid-template-columns:minmax(0,1fr)}}
.fsdn .card{background:var(--card,#151821);border:1px solid var(--line,#232838);border-radius:10px;padding:12px 14px}
.fsdn h3{font:600 12px/1.4 system-ui;letter-spacing:.08em;text-transform:uppercase;color:var(--dim,#8b93a7);margin:0 0 8px;display:flex;gap:8px;align-items:center}
.fsdn h3 .grow{flex:1}
.fsdn canvas{display:block;width:100%;aspect-ratio:16/11;background:#0b0e15;border-radius:8px;cursor:grab;touch-action:none}
.fsdn canvas:active{cursor:grabbing}
.fsdn .legend{display:flex;gap:12px;flex-wrap:wrap;font:400 11.5px/1.6 system-ui;color:var(--dim,#8b93a7);margin-top:8px}
.fsdn .legend i{display:inline-block;width:18px;height:3px;border-radius:2px;vertical-align:middle;margin-right:5px}
.fsdn .tag{display:inline-block;font:600 10px/1.6 system-ui;padding:1px 8px;border-radius:999px;border:1px solid var(--line,#232838);color:var(--dim,#8b93a7);letter-spacing:.05em;text-transform:uppercase;white-space:nowrap}
.fsdn .tag.ok{color:var(--ok,#4ade80);border-color:rgba(74,222,128,.45)}
.fsdn .tag.bad{color:var(--bad,#f87171);border-color:rgba(248,113,113,.6)}
.fsdn .tag.warn{color:var(--warn,#fbbf24);border-color:rgba(251,191,36,.45)}
.fsdn table{width:100%;border-collapse:collapse;font:400 12px/1.45 system-ui}
.fsdn th,.fsdn td{text-align:left;padding:6px 6px;border-bottom:1px solid #1b2030;vertical-align:top}
.fsdn th{color:var(--dim,#8b93a7);font-weight:600;font-size:10.5px;letter-spacing:.06em;text-transform:uppercase}
.fsdn td.path{font-family:ui-monospace,monospace;font-size:11.5px}
.fsdn .chain{display:grid;gap:8px}
.fsdn .vnf{display:grid;grid-template-columns:22px 1fr auto;gap:10px;align-items:center;padding:8px 10px;border:1px solid var(--line,#232838);border-radius:8px;background:#10131b}
.fsdn .vnf .n{font:700 12px ui-monospace,monospace;color:var(--dim,#8b93a7)}
.fsdn .vnf b{font:600 13px system-ui}
.fsdn .vnf small{display:block;color:var(--dim,#8b93a7);font-size:11.5px;margin-top:1px}
.fsdn .vnf .ct{font:400 11px ui-monospace,monospace;color:var(--dim,#8b93a7);text-align:right;white-space:nowrap}
.fsdn button{font:500 11.5px/1.3 system-ui;padding:5px 10px;border-radius:7px;cursor:pointer;background:#1a1f2b;border:1px solid var(--line,#2a3142);color:inherit}
.fsdn button:hover:not(:disabled){border-color:var(--acc,#60a5fa)}
.fsdn button.on{border-color:var(--ok,#4ade80);color:var(--ok,#4ade80)}
.fsdn button:focus-visible{outline:2px solid var(--acc,#60a5fa);outline-offset:1px}
.fsdn .nodes{display:grid;gap:8px}
.fsdn .node{display:grid;grid-template-columns:1fr auto;gap:6px 10px;padding:8px 10px;border:1px solid var(--line,#232838);border-radius:8px;background:#10131b;align-items:center}
.fsdn .node .btns{grid-column:1 / -1;display:flex;gap:6px;flex-wrap:wrap}
.fsdn .node .res{grid-column:1 / -1;font:400 11px ui-monospace,monospace;color:var(--dim,#8b93a7)}
.fsdn .log{max-height:220px;overflow:auto;font:400 11.5px/1.6 ui-monospace,monospace}
.fsdn .log div{display:flex;gap:10px;border-bottom:1px solid #1b2030;padding:2px 0}
.fsdn .log time{color:var(--dim,#8b93a7);flex:none}
.fsdn .empty{font:400 12.5px/1.6 system-ui;color:var(--dim,#8b93a7)}
.fsdn .note{font:400 11.5px/1.5 system-ui;color:var(--dim,#8b93a7);margin-top:6px}
`;

function h(tag, attrs = {}, kids = []) {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (k === 'text') e.textContent = v; else if (k === 'class') e.className = v;
    else if (k.startsWith('on')) e[k] = v; else e.setAttribute(k, v);
  }
  for (const c of [].concat(kids)) if (c != null) e.append(c);
  return e;
}

const COL = { up: '#4ade80', down: '#f87171', unknown: '#6b7280', alarm: '#f87171', telemetry: '#60a5fa', control: '#a78bfa',
              sensor: '#fbbf24', rover: '#4ade80', radio: '#38bdf8', hq: '#e6e9f0', edge: '#a78bfa', vnf: '#a78bfa' };
const PLANE_Y = { app: 200, control: 0, data: -200 };

export function mount(root, api = {}) {
  const style = h('style', { text: CSS });
  const el = h('div', { class: 'fsdn' });
  root.replaceChildren(style, el);

  const cv = h('canvas', { width: 1100, height: 760, 'aria-label': 'The FPMS network in 3D: data plane (sensors, rovers), control plane (HQ), functions plane (VNF chain, edge)', role: 'img' });
  const tNodes = h('span', { class: 'tag' , text: '-' });
  const flowsBox = h('div');
  const chainBox = h('div', { class: 'chain' });
  const nodesBox = h('div', { class: 'nodes' });
  const logBox = h('div', { class: 'log' });
  const msg = h('div', { class: 'note' });

  el.append(
    h('div', { style: 'display:grid;gap:12px' }, [
      h('div', { class: 'card' }, [
        h('h3', {}, ['Live network · 3D', h('span', { class: 'grow' }), tNodes]),
        cv,
        h('div', { class: 'legend' }, [
          h('span', {}, [h('i', { style: 'background:' + COL.up }), 'link up']),
          h('span', {}, [h('i', { style: 'background:' + COL.down }), 'link down']),
          h('span', {}, [h('i', { style: 'background:' + COL.unknown }), 'not known yet']),
          h('span', {}, [h('i', { style: 'background:' + COL.alarm }), 'alarm flow']),
          h('span', {}, [h('i', { style: 'background:' + COL.telemetry }), 'telemetry']),
          h('span', {}, [h('i', { style: 'background:' + COL.control }), 'control']),
          h('span', {}, ['dashed = ESP-NOW backup path']),
        ]),
        h('div', { class: 'note', text: 'Positions are logical, not where the sensors stand. Drag to turn the view.' }),
      ]),
      h('div', { class: 'card' }, [h('h3', { text: 'Flows (controller)' }), flowsBox]),
    ]),
    h('div', { style: 'display:grid;gap:12px;align-content:start' }, [
      h('div', { class: 'card' }, [h('h3', { text: 'VNF chain · every zone alert' }), chainBox,
        h('div', { class: 'note', text: 'Quarantine and the rate meter start OFF: nothing new blocks a mission until you switch it on.' })]),
      h('div', { class: 'card' }, [h('h3', { text: 'Sensors · southbound control (UDP 8791)' }), nodesBox, msg]),
      h('div', { class: 'card' }, [h('h3', { text: 'Controller log' }), logBox]),
    ]),
  );

  async function call(action, params) {
    if (!api.call) { msg.textContent = 'needs the Cortex action API'; return null; }
    try { const r = await api.call(PANEL, action, params || {}); msg.textContent = (r && r.detail) || ''; return r; }
    catch (e) { msg.textContent = e.message; return null; }
  }

  /* ------------------------------------------------------------- 3D scene */
  let S = null, yaw = -0.35, pitch = 0.5, dragging = null, dead = false, raf = null, lastDraw = 0, packets = [];
  const reduce = window.matchMedia && window.matchMedia('(prefers-reduced-motion: reduce)').matches;

  function layout(st) {
    const P = {};
    const sensors = st.nodes.filter((n) => n.kind === 'sensor');
    sensors.forEach((n, i) => { P[n.id] = [-330 + i * 120, PLANE_Y.data, 150]; });
    P['Rover 2'] = [250, PLANE_Y.data, 120];
    P['R2 radio'] = [80, PLANE_Y.data, -150];
    P['Rover 1'] = [330, PLANE_Y.data, -150];
    P['HQ'] = [0, PLANE_Y.control, 0];
    P['Edge'] = [320, PLANE_Y.app, -150];
    (st.chain || []).forEach((v, i) => { P['vnf:' + v.id] = [-380 + i * 150, PLANE_Y.app, 140]; });
    return P;
  }
  function project(p, W, H) {
    const [x, y, z] = p;
    const cy = Math.cos(yaw), sy = Math.sin(yaw), cp = Math.cos(pitch), sp = Math.sin(pitch);
    const x1 = x * cy - z * sy, z1 = x * sy + z * cy;
    const y2 = y * cp - z1 * sp, z2 = y * sp + z1 * cp;
    const f = 900 / (900 + z2 + 500);
    return [W / 2 + x1 * f * 1.55, H / 2 - y2 * f * 1.55, f, z2];
  }
  function linkColor(up) { return up === true ? COL.up : up === false ? COL.down : COL.unknown; }

  function draw(t) {
    if (dead) return;
    raf = requestAnimationFrame(draw);
    if (t - lastDraw < 33) return;                     // ~30 fps at most
    lastDraw = t;
    if (document.hidden || !S) return;
    const g = cv.getContext('2d'), W = cv.width, H = cv.height;
    g.clearRect(0, 0, W, H);
    const P = layout(S);
    // planes
    for (const [name, y] of [['functions', PLANE_Y.app], ['control', PLANE_Y.control], ['data', PLANE_Y.data]]) {
      const c = [[-460, y, -230], [460, y, -230], [460, y, 230], [-460, y, 230]].map((p) => project(p, W, H));
      g.beginPath(); c.forEach((q, i) => (i ? g.lineTo(q[0], q[1]) : g.moveTo(q[0], q[1]))); g.closePath();
      g.fillStyle = 'rgba(96,165,250,0.045)'; g.fill(); g.strokeStyle = 'rgba(96,165,250,0.22)'; g.lineWidth = 1; g.stroke();
      g.fillStyle = 'rgba(139,147,167,0.85)'; g.font = '600 15px system-ui'; g.textAlign = 'right'; g.fillText(name.toUpperCase() + ' PLANE', c[3][0] - 10, c[3][1] + 5); g.textAlign = 'left';
    }
    // links
    const links = (S.links || []).slice();
    (S.chain || []).forEach((v, i, a) => { if (i) links.push({ a: 'vnf:' + a[i - 1].id, b: 'vnf:' + v.id, up: v.on, vnf: true }); });
    if (S.chain && S.chain.length) links.push({ a: 'HQ', b: 'vnf:' + S.chain[0].id, up: true, vnf: true });
    for (const l of links) {
      const a = P[l.a], b = P[l.b]; if (!a || !b) continue;
      const pa = project(a, W, H), pb = project(b, W, H);
      g.strokeStyle = l.vnf ? (l.up ? 'rgba(167,139,250,0.75)' : 'rgba(107,114,128,0.6)') : linkColor(l.up);
      g.lineWidth = l.vnf ? 2 : 2.2;
      g.setLineDash(/ESP-NOW/.test(l.medium || '') ? [7, 6] : []);
      g.beginPath(); g.moveTo(pa[0], pa[1]); g.lineTo(pb[0], pb[1]); g.stroke();
    }
    g.setLineDash([]);
    // flow packets along live primary paths
    if (!reduce) {
      for (const f of S.flows || []) {
        if (!f.primary_up || !f.primary || f.primary.length < 2) continue;
        const col = COL[f.cls] || COL.telemetry;
        const segs = f.primary.length - 1;
        const phase = ((t / 1000) * (f.cls === 'alarm' ? 0.55 : 0.35) + (f.src.length * 0.13)) % 1;
        const k = phase * segs, i = Math.floor(k), u = k - i;
        const a = P[f.primary[i]], b = P[f.primary[i + 1]]; if (!a || !b) continue;
        const p = project([a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u, a[2] + (b[2] - a[2]) * u], W, H);
        g.fillStyle = col; g.beginPath(); g.arc(p[0], p[1], 5 * p[2] + 2, 0, Math.PI * 2); g.fill();
      }
    }
    // nodes, far first
    const items = [];
    for (const n of S.nodes || []) if (P[n.id]) items.push({ n, p: project(P[n.id], W, H) });
    for (const v of S.chain || []) items.push({ v, p: project(P['vnf:' + v.id], W, H) });
    items.sort((a, b) => b.p[3] - a.p[3]);
    for (const it of items) {
      const [x, y, f] = it.p;
      if (it.v) {
        const w = 104 * f, hh = 34 * f;
        g.fillStyle = it.v.on ? 'rgba(167,139,250,0.16)' : 'rgba(107,114,128,0.14)';
        g.strokeStyle = it.v.on ? COL.vnf : COL.unknown; g.lineWidth = 1.5;
        g.beginPath(); g.roundRect ? g.roundRect(x - w / 2, y - hh / 2, w, hh, 7) : g.rect(x - w / 2, y - hh / 2, w, hh); g.fill(); g.stroke();
        g.fillStyle = '#e6e9f0'; g.font = `600 ${Math.round(12.5 * f + 3)}px system-ui`; g.textAlign = 'center';
        g.fillText(it.v.name, x, y + 4); g.textAlign = 'left';
        if (it.v.drop) { g.fillStyle = COL.down; g.font = '600 11px ui-monospace,monospace'; g.fillText(it.v.drop + ' dropped', x - w / 2, y + hh / 2 + 13); }
        continue;
      }
      const n = it.n, r = (n.kind === 'hq' ? 15 : n.kind === 'rover' ? 13 : 10) * f + 3;
      g.fillStyle = n.up ? (COL[n.kind] || COL.up) : '#3b3f4a';
      g.beginPath(); g.arc(x, y, r, 0, Math.PI * 2); g.fill();
      if (n.alert) { g.strokeStyle = COL.down; g.lineWidth = 3; g.beginPath(); g.arc(x, y, r + 5, 0, Math.PI * 2); g.stroke(); }
      if (n.quarantined) { g.strokeStyle = COL.warn || '#fbbf24'; g.setLineDash([3, 3]); g.lineWidth = 2; g.beginPath(); g.arc(x, y, r + 9, 0, Math.PI * 2); g.stroke(); g.setLineDash([]); }
      g.fillStyle = n.up ? '#e6e9f0' : '#8b93a7'; g.font = `600 ${Math.round(13 * f + 3)}px system-ui`;
      g.fillText(n.label + (n.up ? '' : ' (off)'), x + r + 6, y - 2);
      g.fillStyle = '#8b93a7'; g.font = `400 ${Math.round(11 * f + 2)}px system-ui`;
      g.fillText(n.detail || '', x + r + 6, y + 13);
    }
  }
  cv.onpointerdown = (e) => { dragging = [e.clientX, e.clientY, yaw, pitch]; cv.setPointerCapture(e.pointerId); };
  cv.onpointermove = (e) => {
    if (!dragging) return;
    yaw = dragging[2] + (e.clientX - dragging[0]) * 0.008;
    pitch = Math.max(0.05, Math.min(1.25, dragging[3] + (e.clientY - dragging[1]) * 0.006));
  };
  cv.onpointerup = () => { dragging = null; };
  raf = requestAnimationFrame(draw);

  /* ---------------------------------------------------------- side panels */
  const south = {};
  function renderSide(st) {
    const up = (st.nodes || []).filter((n) => n.up).length;
    tNodes.textContent = up + ' of ' + (st.nodes || []).length + ' nodes up';
    tNodes.className = 'tag ' + (up === (st.nodes || []).length ? 'ok' : 'warn');
    // flows
    const tag = (v, yes, no) => h('span', { class: 'tag ' + (v === true ? 'ok' : v === false ? 'bad' : ''), text: v === true ? yes : v === false ? no : 'unknown' });
    const rows = (st.flows || []).map((f) => h('tr', {}, [
      h('td', {}, [h('b', { text: f.src }), h('div', { class: 'tag', style: 'margin-top:3px;color:' + (COL[f.cls] || '#8b93a7'), text: f.cls })]),
      h('td', { class: 'path' }, [h('div', { text: (f.primary || []).join(' → ') }), tag(f.primary_up, 'primary up', 'primary down')]),
      h('td', { class: 'path' }, f.backup && f.backup.length ? [h('div', { text: f.backup.join(' → ') }), tag(f.backup_up, 'backup ok', 'backup down')] : [h('span', { class: 'empty', text: '-' })]),
      h('td', { text: f.action + (f.quarantined ? ' · QUARANTINED' : '') }),
    ]));
    flowsBox.replaceChildren(rows.length ? h('table', {}, [h('tr', {}, ['Flow', 'Primary path', 'Backup path', 'Action'].map((t) => h('th', { text: t }))), ...rows])
      : h('div', { class: 'empty', text: 'No flows yet: the zone sensors are not reporting.' }));
    // chain
    chainBox.replaceChildren(...(st.chain || []).map((v, i) => {
      const sw = v.id === 'quarantine' || v.id === 'meter';
      const b = sw ? h('button', { class: v.on ? 'on' : '', text: v.on ? 'ON' : 'OFF',
        onclick: () => call('vnf', { id: v.id, on: !v.on }) }) : h('span', { class: 'tag ok', text: 'always on' });
      return h('div', { class: 'vnf' }, [h('div', { class: 'n', text: String(i + 1) }),
        h('div', {}, [h('b', { text: v.name }), h('small', { text: v.what })]),
        h('div', { style: 'display:grid;gap:4px;justify-items:end' }, [b, h('div', { class: 'ct', text: `in ${v.in} · pass ${v.pass} · drop ${v.drop}` })])]);
    }));
    // sensors + southbound
    const sensors = (st.nodes || []).filter((n) => n.kind === 'sensor');
    const q = new Set((st.cfg || {}).quarantine || []);
    nodesBox.replaceChildren(...(sensors.length ? sensors.map((n) => {
      const sb = (st.southbound || {})[n.id];
      const res = south[n.id] || (sb ? `${sb.op}: ${sb.acked ? 'ack ' + sb.reply : 'no answer (firmware not flashed?)'}` : '');
      const btn = (text, action, params) => h('button', { text, disabled: n.up ? null : '',
        onclick: async () => { south[n.id] = text + '...'; renderSide(S); const r = await call(action, params); south[n.id] = text + ': ' + (r ? (r.detail || 'ok') : msg.textContent); renderSide(S); } });
      return h('div', { class: 'node' }, [
        h('div', {}, [h('b', { text: n.id }), h('div', { class: 'note', style: 'margin:0', text: n.detail })]),
        h('span', { class: 'tag ' + (!n.up ? 'bad' : n.alert ? 'bad' : 'ok'), text: !n.up ? 'offline' : n.alert ? 'ALERT' : 'ok' }),
        h('div', { class: 'btns' }, [
          btn('Ping', 'south', { node: n.id, op: 'ping' }),
          btn('Report 5 s', 'south', { node: n.id, op: 'set_report', report_s: 5 }),
          btn('Report 20 s', 'south', { node: n.id, op: 'set_report', report_s: 20 }),
          h('button', { class: q.has(n.id) ? 'on' : '', text: q.has(n.id) ? 'In quarantine list' : 'Add to quarantine',
            onclick: () => call('quarantine', { node: n.id, on: !q.has(n.id) }) }),
        ]),
        res ? h('div', { class: 'res', text: res }) : null,
      ]);
    }) : [h('div', { class: 'empty', text: 'No zone sensor is reporting. Power them on: they appear here within 20 s.' })]));
    // log
    logBox.replaceChildren(...(st.log || []).slice().reverse().map((l) =>
      h('div', {}, [h('time', { text: new Date(l.t * 1000).toLocaleTimeString() }), h('span', { text: l.s })])));
  }

  function update(full) {
    const st = ((full || {}).panels || {})[PANEL];
    if (!st) return;
    S = st;
    renderSide(st);
  }
  if (api && api.state) update(api.state);

  return {
    update,
    destroy() { dead = true; if (raf) cancelAnimationFrame(raf); },
  };
}
