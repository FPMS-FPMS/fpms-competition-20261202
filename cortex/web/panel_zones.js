/*
 * FPMS Cortex - ZONES panel: the zone sensor nodes reporting to HQ.
 *
 * Each node (ESP32-S3 + BME690) sends a heartbeat to this laptop over
 * FPMS_Net: every 3 s while it is in ALERT, every 20 s when it is not. The
 * backend (panel_zones.py) listens on 192.168.137.1:8790 and keeps the last
 * reading per node plus an event log. A node silent for 65 s (three missed
 * heartbeats) is shown OFFLINE - an offline node is NOT an all-clear.
 *
 * The node also tells Rover 1 (R1ESP) once per alert over ESP-NOW; the card
 * shows whether that send was acknowledged.
 *
 * mount(root, api) -> { update(state), destroy() }
 */
const PANEL = 'zones';

const CSS = `
.fzon{display:grid;gap:12px;grid-template-columns:minmax(0,1fr)}
.fzon .card{background:var(--card,#151821);border:1px solid var(--line,#232838);
  border-radius:10px;padding:12px 14px}
.fzon h3{font:600 12px/1.4 system-ui;letter-spacing:.08em;text-transform:uppercase;
  color:var(--dim,#8b93a7);margin:0 0 8px}
.fzon .banner{display:none;border-radius:10px;padding:14px 18px;
  background:rgba(248,113,113,.14);border:1px solid rgba(248,113,113,.6);
  color:var(--bad,#f87171);font:700 22px/1.3 system-ui;letter-spacing:.06em}
.fzon .banner.on{display:block;animation:fzpulse 1s ease-in-out infinite alternate}
.fzon .banner small{display:block;font:500 12px/1.5 system-ui;letter-spacing:0;
  color:var(--ink,#e6e9f0);opacity:.8}
@keyframes fzpulse{from{background:rgba(248,113,113,.10)}to{background:rgba(248,113,113,.26)}}
@media (prefers-reduced-motion: reduce){.fzon .banner.on{animation:none}}
.fzon .nodes{display:grid;gap:12px;grid-template-columns:repeat(auto-fill,minmax(280px,1fr))}
.fzon .node{border-radius:10px;padding:14px;border:1px solid var(--line,#232838);
  background:#10131b;display:flex;flex-direction:column;gap:10px}
.fzon .node.alert{border-color:rgba(248,113,113,.75);background:rgba(248,113,113,.08)}
.fzon .node.offline{opacity:.6;border-style:dashed}
.fzon .top{display:flex;align-items:baseline;gap:10px}
.fzon .name{font:700 18px/1.2 system-ui;letter-spacing:.04em}
.fzon .tag{display:inline-block;font:600 10px/1.6 system-ui;padding:1px 9px;
  border-radius:999px;border:1px solid var(--line,#232838);color:var(--dim,#8b93a7);
  letter-spacing:.06em;text-transform:uppercase;margin-left:auto}
.fzon .tag.ok{color:var(--ok,#4ade80);border-color:rgba(74,222,128,.45)}
.fzon .tag.bad{color:var(--bad,#f87171);border-color:rgba(248,113,113,.6)}
.fzon .tag.warn{color:var(--warn,#fbbf24);border-color:rgba(251,191,36,.45)}
.fzon .big{font:650 34px/1 system-ui;font-variant-numeric:tabular-nums}
.fzon .big small{font-size:13px;color:var(--dim,#8b93a7);font-weight:400;margin-left:4px}
.fzon .bar{height:6px;border-radius:3px;background:#1d2230;position:relative;overflow:hidden}
.fzon .bar i{position:absolute;left:0;top:0;bottom:0;background:var(--ok,#4ade80)}
.fzon .node.alert .bar i{background:var(--bad,#f87171)}
.fzon .bar b{position:absolute;top:-2px;bottom:-2px;width:2px;background:var(--warn,#fbbf24)}
.fzon .kv{display:grid;grid-template-columns:auto 1fr;gap:3px 12px;
  font:400 12px/1.5 system-ui;color:var(--dim,#8b93a7)}
.fzon .kv span:nth-child(even){color:var(--ink,#e6e9f0);text-align:right;
  font-family:ui-monospace,monospace;font-variant-numeric:tabular-nums}
.fzon .empty{font:400 13px/1.6 system-ui;color:var(--dim,#8b93a7)}
.fzon .log{max-height:260px;overflow:auto;font:400 11.5px/1.6 ui-monospace,monospace}
.fzon .log div{display:flex;gap:10px;border-bottom:1px solid #1b2030;padding:2px 0}
.fzon .log time{color:var(--dim,#8b93a7);flex:none}
.fzon .log .alert{color:var(--bad,#f87171)}
.fzon .log .clear{color:var(--ok,#4ade80)}
.fzon .log .offline{color:var(--warn,#fbbf24)}
.fzon .note{font:400 11px/1.55 system-ui;color:var(--dim,#8b93a7);margin-top:8px}
`;

function h(tag, attrs = {}, kids = []) {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (k === 'text') e.textContent = v;
    else if (k === 'class') e.className = v;
    else e.setAttribute(k, v);
  }
  for (const c of [].concat(kids)) if (c != null) e.append(c);
  return e;
}

const fmt = (v, d = 1) => (typeof v === 'number' ? v.toFixed(d) : '-');
const clock = (t) => new Date(t * 1000).toLocaleTimeString([], { hour12: false });
function ago(s) {
  if (s == null) return '-';
  if (s < 60) return s.toFixed(0) + ' s ago';
  return Math.floor(s / 60) + ' min ' + Math.round(s % 60) + ' s ago';
}

function nodeCard(n) {
  const state = !n.online ? 'offline' : n.alert ? 'alert' : 'ok';
  const tag = !n.online ? h('span', { class: 'tag warn', text: 'offline' })
    : n.alert ? h('span', { class: 'tag bad', text: 'ALERT' })
    : h('span', { class: 'tag ok', text: 'normal' });
  // soil nodes: moisture bar 0..100 % with the dry line marked;
  // temperature nodes: temperature bar 0..60 C with the trigger marked
  const soil = n.kind === 'soil' || n.kind === 'rain';
  const rain = n.kind === 'rain';
  const lo = 0, hi = soil ? 100 : 60;
  const val = soil ? n.wet : n.t, mark = soil ? n.dry_pct : n.trigger;
  const pct = (v) => Math.max(0, Math.min(100, ((v - lo) / (hi - lo)) * 100));
  const bar = h('div', { class: 'bar' }, [h('i'), h('b')]);
  if (typeof val === 'number') bar.firstChild.style.width = pct(val) + '%';
  if (typeof mark === 'number') bar.lastChild.style.left = pct(mark) + '%';
  else bar.lastChild.remove();
  const rover = n.rover_sent == null ? '-'
    : n.rover_sent === true ? 'sent, acknowledged'
    : n.rover_sent === 'broadcast' ? 'sent (broadcast)'
    : n.rover_sent === false ? 'NOT acknowledged' : String(n.rover_sent);
  return h('div', { class: 'node ' + state }, [
    h('div', { class: 'top' }, [h('span', { class: 'name', text: n.node }),
      h('span', { class: 'note', text: n.zone != null ? 'zone ' + n.zone : '' }), tag]),
    n.alert && n.online ? h('div', { class: 'name', style: 'color:var(--bad,#f87171)', text: n.msg || 'ALERT' }) : null,
    n.sensor_err ? h('div', { class: 'note', style: 'color:var(--warn,#fbbf24)', text: n.sensor_err }) : null,
    soil ? h('div', { class: 'big' }, [fmt(n.wet, 0), h('small', { text: rain ? '% rain plate wet' : '% soil moisture' })])
         : h('div', { class: 'big' }, [fmt(n.t), h('small', { text: '°C' })]),
    bar,
    h('div', { class: 'kv' }, soil ? [
      h('span', { text: 'dry alert / clear' }),
      h('span', { text: 'below ' + fmt(n.dry_pct, 0) + ' / above ' + fmt(n.clear_pct, 0) + ' %' }),
      ...(rain ? [h('span', { text: 'raw AO / DO' }), h('span', { text: (n.ao ?? '-') + ' / ' + (n.do ?? '-') })]
               : [h('span', { text: 'temperature' }), h('span', { text: fmt(n.t) + ' °C' })]),
    ] : [
      h('span', { text: 'trigger / clear' }),
      h('span', { text: fmt(n.trigger, 0) + ' / ' + fmt(n.clear, 0) + ' °C' }),
      h('span', { text: 'pressure' }), h('span', { text: fmt(n.p) + ' hPa' }),
    ]),
    h('div', { class: 'kv' }, [
      ...(rain ? [] : [h('span', { text: 'humidity' }), h('span', { text: fmt(n.rh) + ' %' })]),
      h('span', { text: 'last heard' }), h('span', { text: ago(n.age) }),
      h('span', { text: 'heartbeat' }), h('span', { text: n.alert ? 'every 3 s (alert)' : 'every 20 s' }),
      h('span', { text: 'Rover 1 told' }), h('span', { text: n.alert ? rover : '-' }),
      h('span', { text: 'MAC / IP' }), h('span', { text: (n.mac || '?') + ' / ' + n.ip }),
    ]),
  ]);
}

export function mount(root, api = {}) {
  const style = h('style', { text: CSS });
  const el = h('div', { class: 'fzon' });
  root.replaceChildren(style, el);

  const banner = h('div', { class: 'banner' });
  const listen = h('div', { class: 'note' });
  const nodes = h('div', { class: 'nodes' });
  const log = h('div', { class: 'log' });
  el.append(
    banner,
    h('div', { class: 'card' }, [h('h3', { text: 'Zone sensors' }), nodes, listen]),
    h('div', { class: 'card' }, [h('h3', { text: 'Events' }), log]),
  );

  let lastKey = '';
  function update(full) {
    const st = ((full || {}).panels || {})[PANEL];
    if (!st) return;
    const list = st.nodes || [];
    const key = JSON.stringify([list.map((n) => [n.node, n.seq, n.online, n.alert, Math.round(n.age)]),
      (st.events || []).length, st.listen]);
    if (key === lastKey) return;
    lastKey = key;

    const alerts = list.filter((n) => n.alert && n.online);
    banner.className = 'banner' + (alerts.length ? ' on' : '');
    banner.replaceChildren(...(alerts.length ? [
      alerts.map((n) => n.msg || ('ALERT ' + n.node)).join('   ·   '),
      h('small', { text: alerts.map((n) => n.node + ' ' + (n.kind === 'soil' ? fmt(n.wet, 0) + ' % soil' : n.kind === 'rain' ? fmt(n.wet, 0) + ' % rain plate' : fmt(n.t) + ' °C') + ' since '
        + (n.alert_since ? clock(n.alert_since) : '?')).join('   ·   ') }),
    ] : []));

    nodes.replaceChildren(...(list.length ? list.map(nodeCard)
      : [h('div', { class: 'empty', text: 'No zone node has reported yet. Nodes join FPMS_Net and send a heartbeat every 20 s.' })]));

    const l = st.listen || {};
    listen.textContent = l.ok
      ? 'Listening on ' + st.bind + ' (FPMS_Net only) · ' + (l.packets || 0) + ' packets'
        + (l.bad ? ' · ' + l.bad + ' unreadable' : '') + ' · offline after ' + st.offline_s + ' s of silence'
      : 'NOT LISTENING: ' + (l.error || 'unknown');
    listen.style.color = l.ok ? '' : 'var(--bad,#f87171)';

    const ev = (st.events || []).slice().reverse();
    log.replaceChildren(...(ev.length ? ev.map((e) => h('div', {}, [
      h('time', { text: clock(e.t) }), h('span', { class: e.kind, text: e.text })]))
      : [h('div', { class: 'empty', text: 'No events yet.' })]));
  }

  if (api && api.state) update(api.state);
  return { update, destroy() {} };
}
