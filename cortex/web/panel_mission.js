import { problemFrom, problemBanner } from './problem.js';
/* panel_mission - MISSION panel for the FPMS app.
 *
 * The only screen in this application that can change the rover's state.
 * Everything here goes through panel_mission.py, which holds the whitelists;
 * this file is the operator's side of them.
 *
 * THE LOG IS THE PRODUCT. Every line of ~/run-m2 is already timestamped and
 * it is how everything on this robot gets diagnosed, so the log is the
 * largest thing on the panel, it keeps its scrollback across a panel switch,
 * and it only auto-scrolls when the operator is already at the bottom -
 * yanking the view while someone is reading back is how you lose the line
 * that mattered.
 *
 * There is no force-stop button. STOP sends SIGTERM, because run_mission.py
 * disarms the motor bridge in a `finally` block and SIGKILL would skip it,
 * leaving the wheels armed. That is a deliberate omission, not a gap.
 *
 * mount(root, api) -> { update(state), destroy() }
 */
const PANEL = 'mission';

const CSS = `
.fmis{display:grid;gap:12px;grid-template-columns:minmax(320px,1.4fr) minmax(260px,1fr)}
@media(max-width:900px){.fmis{grid-template-columns:1fr}}
.fmis .card{background:var(--card,#151821);border:1px solid var(--line,#232838);
  border-radius:10px;padding:12px 14px}
.fmis .wide{grid-column:1/-1}
.fmis h3{font:600 12px/1.4 system-ui;letter-spacing:.08em;text-transform:uppercase;
  color:var(--dim,#8b93a7);margin:0 0 8px}
.fmis .row{display:flex;gap:6px;flex-wrap:wrap;align-items:center}
.fmis button{font:500 12px/1.4 system-ui;padding:7px 12px;border-radius:7px;
  cursor:pointer;background:#1a1f2b;color:var(--ink,#e6e9f0);
  border:1px solid var(--line,#232838)}
.fmis button:hover:not(:disabled){border-color:var(--acc,#60a5fa)}
.fmis button:disabled{opacity:.4;cursor:not-allowed}
.fmis button.safe{background:rgba(74,222,128,.10);border-color:rgba(74,222,128,.35);
  color:var(--ok,#4ade80)}
.fmis button.moves{background:rgba(248,113,113,.10);border-color:rgba(248,113,113,.38);
  color:var(--bad,#f87171)}
.fmis button.stop{background:rgba(251,191,36,.10);border-color:rgba(251,191,36,.38);
  color:var(--warn,#fbbf24)}
.fmis pre.log{height:360px;overflow:auto;margin:10px 0 0;padding:9px 11px;
  background:#080b12;border:1px solid var(--line,#232838);border-radius:8px;
  font:400 11.5px/1.5 ui-monospace,monospace;white-space:pre-wrap;word-break:break-word;
  color:#c7d6e8}
.fmis .tag{display:inline-block;font:500 10px/1.6 system-ui;padding:1px 8px;
  border-radius:999px;border:1px solid var(--line,#232838);color:var(--dim,#8b93a7)}
.fmis .tag.ok{color:var(--ok,#4ade80);border-color:rgba(74,222,128,.4)}
.fmis .tag.warn{color:var(--warn,#fbbf24);border-color:rgba(251,191,36,.4)}
.fmis .tag.bad{color:var(--bad,#f87171);border-color:rgba(248,113,113,.4)}
.fmis .svc{display:flex;justify-content:space-between;gap:10px;align-items:center;
  padding:6px 0;border-bottom:1px solid var(--line,#232838)}
.fmis .svc:last-child{border-bottom:0}
.fmis .svc div{min-width:0}
.fmis .svc b{font:600 11.5px/1.4 ui-monospace,monospace;display:block}
.fmis .svc small{font:400 10.5px/1.45 system-ui;color:var(--dim,#8b93a7)}
.fmis .note{font:400 11px/1.55 system-ui;color:var(--dim,#8b93a7);margin-top:8px}
.fmis .err{font:500 11.5px/1.5 system-ui;color:var(--bad,#f87171);margin-top:8px}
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

export function mount(root, api = {}) {
  const style = h('style', { text: CSS });
  const el = h('div', { class: 'fmis' });
  root.replaceChildren(style, el);

  const btnRow = h('div', { class: 'row' });
  const statusTag = h('span', { class: 'tag', text: 'idle' });
  const elapsedTag = h('span', { class: 'tag', text: '-' });
  const log = h('pre', { class: 'log' });
  const errBox = h('div', { class: 'err' });
  const prob = problemBanner();
  const svcBox = h('div');
  const powerBox = h('div');

  el.append(
    h('div', { class: 'card wide' }, [
      h('h3', { text: 'Missions' }),
      btnRow,
      h('div', { class: 'row', style: 'margin-top:8px' }, [statusTag, elapsedTag]),
      h('div', { class: 'note', text:
        'Green runs drive nothing. Red runs MOVE THE ROVER and ask first. STOP sends '
        + 'SIGTERM so run_mission.py disarms the motor bridge in its finally block - '
        + 'there is deliberately no force-kill, because SIGKILL skips the disarm and '
        + 'leaves the wheels armed. Only one mission may run at a time.' }),
      prob.el,
      errBox,
      log,
      h('div', { class: 'note', text:
        'Scrollback is kept by the backend, so switching panels or reloading the app '
        + 'does not lose it. Auto-scroll only follows when you are already at the bottom.' }),
    ]),
    h('div', { class: 'card' }, [h('h3', { text: 'Rover services' }), svcBox]),
    h('div', { class: 'card' }, [h('h3', { text: 'Rover power' }), powerBox]),
  );

  let builtButtons = false, builtSvc = false, builtPower = false;
  let lastSeq = -1, running = false;

  function say(msg, bad) {
    errBox.textContent = msg || '';
    errBox.style.color = bad ? 'var(--bad,#f87171)' : 'var(--dim,#8b93a7)';
  }

  async function call(action, params) {
    if (!api.call) { say('this panel needs the Cortex action API', true); return null; }
    try {
      const r = await api.call(PANEL, action, params || {});
      say('');
      return r;
    } catch (e) {
      // api.call already unwraps the envelope and throws with the backend's
      // own message, refusals included - so this is the real reason, not
      // "dispatch failed".
      say(e.message, true);
      return null;
    }
  }

  function buildButtons(missions) {
    btnRow.replaceChildren();
    // Non-driving checks first, then the two full missions, then the
    // narrower runs. Anything the backend adds later lands after these.
    const order = ['preflight', 'close', 'squarecheck', 'm1plan', 'plan', 'm2smartplan', 'test',
                   'm1', 'go', 'm2smart', 'refill', 'square', 'spray', 'live', 'm1route'];
    const keys = order.filter((k) => missions[k]).concat(
      Object.keys(missions).filter((k) => !order.includes(k)));
    for (const k of keys) {
      const m = missions[k];
      const b = h('button', { class: m.moves ? 'moves' : 'safe', text: m.label });
      b.dataset.mode = k;
      b.onclick = () => {
        if (m.moves && !window.confirm(
          'This MOVES THE ROVER.\n\n' + m.label
          + '\n\nMake sure the arena is clear and you can reach the rover.\n\nStart it?')) return;
        call('start', { mode: k });
      };
      btnRow.append(b);
    }
    const stop = h('button', { class: 'stop', text: 'STOP mission' });
    stop.dataset.stop = '1';
    stop.onclick = () => call('stop', {});
    btnRow.append(stop);
    builtButtons = true;
  }

  function buildServices(svcs) {
    svcBox.replaceChildren(...Object.keys(svcs).map((name) => {
      const s = svcs[name];
      const b = h('button', { class: s.warn ? 'stop' : '', text: 'restart' });
      b.onclick = () => {
        if (s.warn && !window.confirm('Restart ' + name + '?\n\n' + s.desc + '\n\nContinue?')) return;
        call('restart', { unit: name });
      };
      return h('div', { class: 'svc' }, [
        h('div', {}, [h('b', { text: name }), h('small', { text: s.desc })]), b,
      ]);
    }));
    builtSvc = true;
  }

  function buildPower(p) {
    const off = h('button', { class: 'moves', text: 'Rover Off  (shutdown -h now)' });
    off.onclick = () => {
      if (!window.confirm('Shut the rover down?\n\nThere is NO remote power-on. Someone '
        + 'will have to walk over and press the physical switch to bring it back.\n\nContinue?')) return;
      call('shutdown', { confirm: 'SHUTDOWN' });
    };
    powerBox.replaceChildren(
      h('div', { class: 'row' }, [off]),
      h('div', { class: 'note', text:
        'There is no remote power-on, and that is confirmed rather than assumed: the '
        + 'rover is WiFi-only (eth0 is DOWN/NO-CARRIER with wake-on-LAN disabled, and '
        + 'wlan0 has no ethtool WoL support at all), there is no relay, GPIO or smart '
        + 'plug, and it is fed from a USB-PD source with no software-controllable path. '
        + (p && p.how ? p.how.charAt(0).toUpperCase() + p.how.slice(1) + '. ' : '')
        + 'Making it remote would need ' + ((p && p.would_need)
          || 'external hardware upstream of the supply') + '.' }),
    );
    builtPower = true;
  }

  function update(full) {
    const st = ((full || {}).panels || {})[PANEL];
    if (!st) return;

    if (!builtButtons && st.missions) buildButtons(st.missions);
    if (!builtSvc && st.services) buildServices(st.services);
    if (!builtPower && st.power) buildPower(st.power);

    const m = st.mission || {};
    running = !!m.running;
    prob.show(problemFrom(m, null));
    for (const b of btnRow.querySelectorAll('button')) {
      if (b.dataset.stop) b.disabled = !running;
      else b.disabled = running;
    }
    statusTag.textContent = running ? ('running: ' + (m.label || m.mode)) : 'idle';
    statusTag.className = 'tag' + (running ? ' warn' : '');
    elapsedTag.textContent = running
      ? (m.elapsed || 0).toFixed(0) + ' s'
      : (m.rc == null ? '-' : 'last exit ' + m.rc);
    elapsedTag.className = 'tag' + (!running && m.rc === 0 ? ' ok'
      : (!running && m.rc != null && m.rc !== 0 ? ' bad' : ''));

    // Only touch the DOM when there is genuinely something new.
    const lines = m.lines || [];
    const newest = lines.length ? lines[lines.length - 1].n : -1;
    if (newest !== lastSeq) {
      const atBottom = (log.scrollHeight - log.scrollTop - log.clientHeight) < 40;
      if (newest < lastSeq) log.textContent = '';        // a new run reset the buffer
      log.textContent = lines.map((l) => l.s).join('\n');
      lastSeq = newest;
      if (atBottom) log.scrollTop = log.scrollHeight;
    }
  }

  if (api && api.state) update(api.state);
  return { update, destroy() {} };
}
