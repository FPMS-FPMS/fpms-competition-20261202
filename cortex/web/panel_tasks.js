/*
 * Tasks panel - the task manager, and the resource governor.
 *
 * Honest constraints that shape this UI, all of them measured rather than
 * assumed (see backend/panel_tasks.py for where each was verified):
 *
 * 1. cgroup v2 has EIGHT controllers at the root here but only THREE in the
 *    root's subtree_control (cpu, memory, pids). `io` is not delegated, so
 *    io.weight and io.max do not exist below root. A slider that wrote
 *    IOWeight would get rc=0 and change nothing, so it is shown disabled with
 *    the reason. io.pressure DOES exist - PSI is accounted independently of
 *    the controller - so the row still carries a live I/O stall number. We
 *    can see the problem; we just cannot ration the device.
 *
 * 2. There are two write paths and they are not interchangeable. Cgroups
 *    inside the user manager's delegated subtree are owned by uid 1000 and we
 *    write them ourselves with NO ROOT AT ALL. The session slice above it is
 *    root's, and needs cortex-helper. Every target carries its route and the
 *    UI shows it, because "this worked" and "this needs a daemon you have not
 *    started" must not look the same.
 *
 * 3. cpu.max is a quota against a 100 ms period, so its percent is PERCENT OF
 *    ONE CORE: 100 is one core and ncpu*100 is the whole machine. Labelling
 *    that slider "percent of the machine" and topping it out at 100 would
 *    silently cap everything at a quarter of this box.
 *
 * 4. CPU and I/O rates come from deltas the backend computes between samples.
 *    The first sample after mount has cpu_pct == null for everything, because
 *    a rate needs two readings. That renders as "--", never as 0%. Per-process
 *    I/O is null again for processes we do not own (/proc/[pid]/io is EACCES
 *    for another uid) - also "--", because a permission boundary is not a
 *    measurement of zero.
 */

export const PALETTE = {
  bg: '#090a16', line: '#2c2a52', orange: '#a97bff', cyan: '#62a8ff',
  text: '#eaeaf8', muted: '#8d8cba', ok: '#4fe8b4', warn: '#ffcf5c', bad: '#ff5c8a',
};

const el = (tag, cls, txt) => {
  const n = document.createElement(tag);
  if (cls) n.className = cls;
  if (txt != null) n.textContent = txt;
  return n;
};
/* replaceChildren() stringifies arrays and nulls instead of rejecting them, so
 * one stray null renders the word "null" into the panel. Everything goes
 * through here. */
const setKids = (node, kids) => {
  const list = (Array.isArray(kids) ? kids : [kids]).filter(Boolean);
  node.replaceChildren(...list);
};

const MIB = 1048576;
const fmtMB = (b) => (b == null ? '--' : (b / MIB).toFixed(0) + ' MB');
const fmtBytes = (b) => {
  if (b == null) return '--';
  if (b >= 1073741824) return (b / 1073741824).toFixed(b >= 10737418240 ? 0 : 1) + ' GB';
  return (b / MIB).toFixed(0) + ' MB';
};
const fmtRate = (bps) => {
  if (bps == null) return null;
  if (bps >= 1e6) return (bps / 1e6).toFixed(1) + ' MB/s';
  if (bps >= 1e3) return (bps / 1e3).toFixed(0) + ' kB/s';
  return bps > 0 ? '<1 kB/s' : '0';
};

/* "max" / "max 100000" / "134217728" -> a number of bytes, or null for
 * unlimited. cpu.max keeps its period in the same line, which is why this
 * takes the first token and nothing else. */
const cgNum = (v) => {
  if (v == null) return null;
  const first = String(v).trim().split(/\s+/)[0];
  if (first === 'max' || first === '') return null;
  const n = Number(first);
  return Number.isFinite(n) ? n : null;
};
/* cpu.max "25000 100000" -> 25 (percent of one core). */
const cpuPct = (v) => {
  if (v == null) return null;
  const [q, p] = String(v).trim().split(/\s+/);
  if (q === 'max' || !p) return null;
  const quota = Number(q); const period = Number(p);
  if (!Number.isFinite(quota) || !Number.isFinite(period) || period <= 0) return null;
  return (100 * quota) / period;
};
const psiOf = (t, res) => {
  const p = t && t.pressure && t.pressure[res];
  const v = p && p.some && p.some.avg10;
  return typeof v === 'number' ? v : null;
};

export function mount(root, api) {
  const style = el('style');
  style.textContent = `
    .tabs{display:flex;gap:6px;margin-bottom:12px}
    .tab{appearance:none;border:1px solid ${PALETTE.line};background:transparent;
         color:${PALETTE.muted};border-radius:6px;padding:5px 12px;font:inherit;
         font-size:11px;cursor:pointer}
    .tab.on{border-color:${PALETTE.orange};color:${PALETTE.orange}}
    .plist td:first-child{color:${PALETTE.muted};font-size:11px}
    .plist td.num{font-variant-numeric:tabular-nums;text-align:right;font-size:11px}
    .plist th.num{text-align:right}
    .pname{font-weight:600}
    .prot{font-size:9px;letter-spacing:.08em;color:${PALETTE.warn};
          border:1px solid ${PALETTE.warn};border-radius:3px;padding:0 4px;margin-left:6px}
    .act{display:flex;gap:5px;justify-content:flex-end}
    .mini{font-size:10px;padding:3px 8px}
    .chip{display:inline-block;font-size:9px;letter-spacing:.08em;text-transform:uppercase;
          border:1px solid ${PALETTE.line};border-radius:4px;padding:1px 6px;margin:0 4px 4px 0;
          color:${PALETTE.muted}}
    .chip.on{border-color:${PALETTE.ok};color:${PALETTE.ok}}

    .gmsg{margin:8px 0 12px;padding:7px 10px;border-radius:6px;font-size:11.5px;
          border:1px solid ${PALETTE.line};line-height:1.45}
    .gmsg.ok{border-color:${PALETTE.ok};color:${PALETTE.ok}}
    .gmsg.err{border-color:${PALETTE.bad};color:${PALETTE.bad}}
    .gmsg.warn{border-color:${PALETTE.warn};color:${PALETTE.warn}}
    .gmsg.info{color:${PALETTE.muted}}

    .glayout{display:grid;grid-template-columns:290px 1fr;gap:16px;align-items:start}
    @media (max-width:980px){.glayout{grid-template-columns:1fr}}
    .tlist{display:flex;flex-direction:column;gap:4px}
    .titem{appearance:none;text-align:left;font:inherit;cursor:pointer;
           background:transparent;border:1px solid ${PALETTE.line};border-radius:7px;
           padding:7px 9px;color:${PALETTE.text};display:block;width:100%}
    .titem.on{border-color:${PALETTE.orange};background:#141b23}
    .titem:disabled{cursor:not-allowed}
    .titem .tl{font-size:12px;font-weight:600;overflow:hidden;text-overflow:ellipsis;
               white-space:nowrap}
    .titem .ts{font-size:10px;color:${PALETTE.muted};margin-top:2px;
               display:flex;gap:8px;flex-wrap:wrap}
    .route{font-size:8.5px;letter-spacing:.09em;text-transform:uppercase;
           border:1px solid currentColor;border-radius:3px;padding:0 4px}
    .route.direct{color:${PALETTE.ok}}
    .route.helper{color:${PALETTE.warn}}
    .route.unavailable{color:${PALETTE.muted}}

    .gdetail{border:1px solid ${PALETTE.line};border-radius:8px;padding:12px 14px}
    .gpath{font-size:10px;color:${PALETTE.muted};word-break:break-all;margin:2px 0 10px}
    .bar{height:7px;border-radius:4px;background:#182028;overflow:hidden;margin:5px 0 3px}
    .bar > i{display:block;height:100%;background:${PALETTE.cyan}}
    .bar > i.hot{background:${PALETTE.warn}}
    .bar > i.over{background:${PALETTE.bad}}
    .psi{display:flex;gap:14px;font-size:10.5px;color:${PALETTE.muted};margin:8px 0 2px;
         flex-wrap:wrap}
    .psi b{color:${PALETTE.text};font-weight:600;font-variant-numeric:tabular-nums}
    .psi b.hurt{color:${PALETTE.warn}}

    .ctl{display:grid;grid-template-columns:112px 1fr 128px 62px;gap:9px;align-items:center;
         margin:10px 0;font-size:12px}
    .ctl.off{opacity:.45}
    .ctl label{color:${PALETTE.text}}
    .ctl input[type=range]{width:100%;accent-color:${PALETTE.orange};margin:0}
    .ctl .val{font-size:11px;font-variant-numeric:tabular-nums;text-align:right}
    .ctl .kern{font-size:10px;color:${PALETTE.muted};text-align:right}
    .ctlhelp{grid-column:1/-1;font-size:10px;color:${PALETTE.muted};margin:-6px 0 0 121px;
             line-height:1.4}
    .presets{display:flex;gap:6px;flex-wrap:wrap;margin:14px 0 4px}
    .note{border:1px solid ${PALETTE.line};border-radius:6px;padding:8px 10px;
          font-size:11px;color:${PALETTE.muted};line-height:1.5;margin-top:12px}
    .note b{color:${PALETTE.text}}
  `;
  root.appendChild(style);

  let sort = 'cpu';
  let last = null;          // last full shell state
  let selected = null;      // target id
  let msg = null;           // {kind, text}
  let busy = false;
  /* Pending slider positions, per target and key. Kept OUTSIDE the render so a
   * state frame arriving mid-drag does not yank the handle back to the kernel
   * value the operator is in the middle of changing. */
  const draft = new Map();

  const card = el('div', 'card');
  card.append(el('h2', null, 'Processes'));
  const tabs = el('div', 'tabs');
  for (const [k, label] of [['cpu', 'By CPU'], ['rss', 'By memory'], ['groups', 'By cgroup']]) {
    const b = el('button', 'tab' + (k === sort ? ' on' : ''), label);
    b.addEventListener('click', () => {
      sort = k;
      tabs.querySelectorAll('.tab').forEach((t, i) =>
        t.classList.toggle('on', ['cpu', 'rss', 'groups'][i] === k));
      if (last) update(last);
    });
    tabs.appendChild(b);
  }
  card.appendChild(tabs);
  const table = el('table', 'plist');
  card.appendChild(table);
  root.appendChild(card);

  const gov = el('div', 'card');
  gov.append(el('h2', null, 'Resource governor'));
  const govBody = el('div');
  gov.appendChild(govBody);
  root.appendChild(gov);

  const say = (kind, text) => { msg = { kind, text }; renderGovernor(); };

  /* ------------------------------------------------------------- transport
   * cortex_core wraps a panel result: the HTTP body is
   *   {ok: true, panel, action, result: {ok: false, error: "..."}}
   * so `body.ok` is only ever "the dispatch worked". Checking it alone - which
   * this panel used to do - reported every single backend refusal as a
   * success. Unwrap first, then believe the INNER ok. */
  async function act(action, params) {
    const body = await api.call('tasks', action, params || {});
    if (!body) throw new Error('no reply from the backend');
    if (body.ok === false) throw new Error(body.error || 'dispatch failed');
    const res = body.result === undefined ? body : body.result;
    if (res && res.ok === false) throw new Error(res.error || res.detail || 'action refused');
    return res || {};
  }

  async function run(action, params, label) {
    if (busy) return null;
    busy = true;
    say('info', label + '...');
    try {
      const res = await act(action, params);
      busy = false;
      const warns = (res && res.warnings) || [];
      say(warns.length ? 'warn' : 'ok',
          (res.detail ? label + ': ' + res.detail : label + ': done')
          + (warns.length ? ' - ' + warns.join(' ') : ''));
      /* Reflect the value the backend READ BACK OUT OF THE KERNEL, straight
       * away. The registry derives this panel's refresh interval from its
       * measured cost and lands well over a minute apart, so waiting for the
       * next state frame would leave the row showing the old value long enough
       * to look like the write did nothing. */
      if (res.now !== undefined && params && params.target && params.key) {
        const t = targetById(params.target);
        if (t && t.keys[params.key]) t.keys[params.key].value = res.now;
      }
      draft.delete(params && params.target);
      renderGovernor();
      return res;
    } catch (e) {
      busy = false;
      say('err', label + ': ' + (e.message || e));
      return null;
    }
  }

  /* --------------------------------------------------------- process table */
  function ioCell(r) {
    const rd = fmtRate(r.io_read_bps); const wr = fmtRate(r.io_write_bps);
    const td = el('td', 'num');
    if (rd == null || wr == null) {
      td.textContent = '--';
      td.title = r.io_readable === false
        ? '/proc/' + r.pid + '/io is not readable by us - this process belongs to '
          + 'another user. Not zero: unknown.'
        : 'an I/O rate needs two samples; this is the first';
      return td;
    }
    td.textContent = rd + ' / ' + wr;
    td.title = 'block-device read / write since the last sample';
    return td;
  }

  function procRows(rows, showCpu) {
    const head = el('tr');
    for (const [h, cls] of [['PID', null], ['Process', null],
                            [showCpu ? 'CPU' : 'Memory', 'num'], ['Disk r/w', 'num'],
                            ['', null]]) {
      head.appendChild(el('th', cls, h));
    }
    const body = [head];
    for (const r of rows) {
      const tr = el('tr');
      tr.appendChild(el('td', null, String(r.pid)));
      const nameTd = el('td');
      nameTd.appendChild(el('span', 'pname', r.name));
      if (r.protected) nameTd.appendChild(el('span', 'prot', 'protected'));
      tr.appendChild(nameTd);
      tr.appendChild(el('td', 'num',
        showCpu ? (r.cpu_pct == null ? '--' : r.cpu_pct.toFixed(1) + '%') : fmtMB(r.rss)));
      tr.appendChild(ioCell(r));
      const a = el('td');
      const box = el('div', 'act');
      if (!r.protected) {
        const slow = el('button', 'btn mini', 'slow');
        slow.title = 'renice to 19 - lowers CPU priority, does not cap memory. '
          + 'To actually take resources away, use the governor below.';
        slow.addEventListener('click', () =>
          run('renice', { pid: r.pid, nice: 19 }, 'renice ' + r.name));
        const stop = el('button', 'btn mini danger', 'stop');
        stop.title = 'send SIGTERM';
        stop.addEventListener('click', () => {
          if (window.confirm('Send SIGTERM to ' + r.name + ' (' + r.pid + ')?')) {
            run('signal', { pid: r.pid, signal: 'TERM' }, 'SIGTERM ' + r.name);
          }
        });
        box.append(slow, stop);
      } else {
        /* Protected processes get an explanation, not a disabled button with
         * no reason. Killing Xorg does not free resources, it ends the session. */
        box.appendChild(el('span', 'small muted', 'ends the session'));
      }
      a.appendChild(box);
      tr.appendChild(a);
      body.push(tr);
    }
    return body;
  }

  function groupRows(groups) {
    const head = el('tr');
    for (const h of ['Memory', 'CPU', 'Procs', 'cgroup']) head.appendChild(el('th', null, h));
    const body = [head];
    for (const g of groups) {
      const tr = el('tr');
      tr.appendChild(el('td', 'num', fmtMB(g.rss)));
      tr.appendChild(el('td', 'num', (g.cpu_pct ?? 0).toFixed(1) + '%'));
      tr.appendChild(el('td', 'num', String(g.procs)));
      const c = el('td');
      c.appendChild(el('span', 'small', g.cgroup));
      tr.appendChild(c);
      body.push(tr);
    }
    return body;
  }

  /* -------------------------------------------------------------- governor */
  function panel() {
    const p = (last && (last.panels ? last.panels.tasks : last.tasks)) || last;
    return p || null;
  }
  function governor() {
    const p = panel();
    const g = (p && p.governor) || null;
    /* A torn SSE frame can deliver a governor with no helper block. Everything
     * below asks whether the helper is present, so give that question an answer
     * here rather than letting it throw halfway through a render and leave the
     * operator looking at a half-drawn card. */
    if (g && !g.helper) {
      g.helper = { present: false, socket: 'unknown',
                   absent_note: 'cortex-helper status is unknown in this frame' };
    }
    return g;
  }
  function targets() {
    const g = governor();
    return (g && g.targets) || [];
  }
  function targetById(id) { return targets().find((t) => t.id === id) || null; }

  function currentTarget() {
    const list = targets();
    if (!list.length) return null;
    let t = list.find((x) => x.id === selected);
    if (!t) {
      /* Default to something the operator can actually act on rather than to
       * list[0], which is the whole session and usually needs the helper. */
      t = list.find((x) => x.route === 'direct' && x.kind === 'slice') || list[0];
      selected = t.id;
    }
    return t;
  }

  function draftFor(tid) {
    let d = draft.get(tid);
    if (!d) { d = {}; draft.set(tid, d); }
    return d;
  }

  function targetList(g) {
    const box = el('div', 'tlist');
    for (const t of targets()) {
      const b = el('button', 'titem' + (t.id === selected ? ' on' : ''));
      b.appendChild(el('div', 'tl', t.label));
      const sub = el('div', 'ts');
      /* "needs helper" only while the helper is missing. Once the socket is
       * there the route is not a warning, it is just how the write travels. */
      sub.appendChild(el('span', 'route ' + t.route,
        t.route === 'direct' ? 'no root'
          : t.route === 'helper' ? (g.helper.present ? 'via helper' : 'needs helper')
          : 'read only'));
      sub.appendChild(el('span', null, fmtBytes(t.memory_current)));
      sub.appendChild(el('span', null, t.procs + (t.procs === 1 ? ' proc' : ' procs')));
      if (t.freeze && t.freeze.frozen) sub.appendChild(el('span', null, 'FROZEN'));
      b.appendChild(sub);
      b.title = t.path;
      b.addEventListener('click', () => { selected = t.id; renderGovernor(); });
      box.appendChild(b);
    }
    return box;
  }

  /* One control row. `spec` decides whether it is live, and when it is not the
   * row is rendered disabled WITH THE REASON rather than hidden - a control
   * that quietly vanishes teaches the operator nothing. */
  function ctlRow(spec) {
    const row = el('div', 'ctl' + (spec.live ? '' : ' off'));
    row.appendChild(el('label', null, spec.label));

    const slider = el('input');
    slider.type = 'range';
    slider.min = String(spec.min);
    slider.max = String(spec.max);
    slider.step = String(spec.step);
    slider.value = String(spec.value);
    slider.disabled = !spec.live;
    slider.setAttribute('aria-label', spec.label);
    row.appendChild(slider);

    const val = el('div', 'val', spec.format(spec.value));
    row.appendChild(val);

    const apply = el('button', 'btn mini', 'set');
    apply.disabled = !spec.live || busy;
    row.appendChild(apply);

    const help = el('div', 'ctlhelp');
    help.appendChild(el('span', null, spec.live ? spec.help : spec.why));
    if (spec.live) {
      const k = el('b', null, '  kernel: ' + spec.kernel);
      k.style.color = PALETTE.text;
      help.appendChild(k);
    }
    row.appendChild(help);

    slider.addEventListener('input', () => {
      const v = Number(slider.value);
      spec.onDraft(v);
      val.textContent = spec.format(v);
    });
    apply.addEventListener('click', () => spec.onApply(Number(slider.value)));
    return row;
  }

  function memoryRow(t, g, key, label, help) {
    const d = draftFor(t.id);
    const info = t.keys[key] || { present: false };
    const total = g.mem_total || 8 * 1073741824;
    const floor = t.mem_floor || 64 * MIB;
    const kernelBytes = cgNum(info.value);
    /* The slider tops out at "no limit". Anything at or above the top rail
     * sends the literal string "max", because a ceiling equal to all of RAM is
     * not the same object as no ceiling and the kernel spells them
     * differently.
     *
     * The top rail is snapped ONTO the step grid rather than set to raw RAM.
     * <input type=range> quantises to min + n*step and clamps to max, so a max
     * that is not on the grid can never be selected - the handle sits one step
     * short and "no limit" becomes unreachable by dragging. */
    const STEP = 64;
    const minMiB = Math.ceil(floor / MIB / STEP) * STEP;
    const maxMiB = minMiB + Math.ceil((total / MIB - minMiB) / STEP) * STEP;
    const start = kernelBytes != null ? Math.round(kernelBytes / MIB) : maxMiB;
    const cur = d[key] != null ? d[key] : start;

    let live = info.present && t.route !== 'unavailable';
    let why = info.why || (t.route === 'unavailable' ? t.why : '');
    /* memory.max on a cgroup holding the session bus or the window manager is
     * an OOM kill with a nicer name. The backend refuses it; the UI must not
     * offer the button and then explain afterwards. */
    if (live && key === 'memory.max' && t.critical && t.critical.length) {
      live = false;
      why = 'refused here: this cgroup holds ' + t.critical.slice(0, 3).join(', ')
        + ' - a hard ceiling OOM-kills them. Use MemoryHigh, which reclaims instead.';
    }
    if (live && t.route === 'helper' && !g.helper.present) {
      live = false;
      why = g.helper.absent_note;
    }

    return ctlRow({
      label,
      live,
      why,
      help,
      min: minMiB,
      max: maxMiB,
      step: STEP,
      value: Math.min(Math.max(cur, minMiB), maxMiB),
      kernel: kernelBytes == null ? 'no limit' : fmtBytes(kernelBytes),
      format: (v) => (v >= maxMiB ? 'no limit' : fmtBytes(v * MIB)),
      onDraft: (v) => { d[key] = v; },
      onApply: (v) => run('limit',
        { target: t.id, key, value: v >= maxMiB ? 'max' : v * MIB },
        label + ' on ' + t.label),
    });
  }

  function cpuMaxRow(t, g) {
    const d = draftFor(t.id);
    const info = t.keys['cpu.max'] || { present: false };
    const lo = g.cpu_pct_min || 5;
    const STEP = 5;
    const raw = g.cpu_pct_max || 100;
    const top = lo + Math.ceil((raw - lo) / STEP) * STEP;   // on the step grid
    const kernelPct = cpuPct(info.value);
    const cur = d['cpu.max'] != null ? d['cpu.max'] : (kernelPct != null ? Math.round(kernelPct) : top);

    let live = info.present && t.route !== 'unavailable';
    let why = info.why || (t.route === 'unavailable' ? t.why : '');
    if (live && t.route === 'helper' && !g.helper.present) { live = false; why = g.helper.absent_note; }
    if (!info.present && t.kind === 'unit' && g.app_slice && !g.app_slice.cpu_enabled) {
      why = 'app.slice delegates ' + (g.app_slice.subtree_control || []).join(' ')
        + ' to its children, so this cgroup has no cpu.max yet. '
        + 'Enable per-app CPU caps below - it needs no root.';
    }

    return ctlRow({
      label: 'CPUQuota',
      live,
      why,
      help: 'a real ceiling, unlike nice. ' + (g.cpu_pct_note || ''),
      min: lo,
      max: top,
      step: STEP,
      value: Math.min(Math.max(cur, lo), top),
      kernel: kernelPct == null ? 'no limit' : kernelPct.toFixed(0) + '%',
      format: (v) => (v >= top ? 'no limit'
        : v + '%  (' + (v / 100).toFixed(2) + ' of ' + g.ncpu + ' cores)'),
      onDraft: (v) => { d['cpu.max'] = v; },
      onApply: (v) => run('limit',
        { target: t.id, key: 'cpu.max', value: v >= top ? 'max' : v },
        'CPUQuota on ' + t.label),
    });
  }

  function cpuWeightRow(t, g) {
    const d = draftFor(t.id);
    const info = t.keys['cpu.weight'] || { present: false };
    const kernel = cgNum(info.value);
    const cur = d['cpu.weight'] != null ? d['cpu.weight'] : (kernel != null ? kernel : 100);
    let live = info.present && t.route !== 'unavailable';
    let why = info.why || (t.route === 'unavailable' ? t.why : '');
    if (live && t.route === 'helper' && !g.helper.present) { live = false; why = g.helper.absent_note; }
    return ctlRow({
      label: 'CPUWeight',
      live,
      why,
      help: 'a share, not a ceiling: it only decides who wins when the cores are '
        + 'full. 100 is the default.',
      min: 1,
      max: 1000,
      step: 1,
      value: Math.min(Math.max(cur, 1), 1000),
      kernel: kernel == null ? '--' : String(kernel),
      format: (v) => String(v),
      onDraft: (v) => { d['cpu.weight'] = v; },
      onApply: (v) => run('limit', { target: t.id, key: 'cpu.weight', value: v },
        'CPUWeight on ' + t.label),
    });
  }

  function ioRow(t, g) {
    /* Kept, disabled, forever - with the live PSI beside it. The controller is
     * genuinely absent below the cgroup root on this machine; that is a fact
     * about the delegation, not a fault of this panel or of the hardware. */
    const row = el('div', 'ctl off');
    row.appendChild(el('label', null, 'IOWeight'));
    const slider = el('input');
    slider.type = 'range'; slider.min = '1'; slider.max = '1000'; slider.value = '100';
    slider.disabled = true;
    row.appendChild(slider);
    const io = psiOf(t, 'io');
    row.appendChild(el('div', 'val', 'unavailable'));
    row.appendChild(el('div', 'kern', io == null ? '' : io.toFixed(2) + '%'));
    const help = el('div', 'ctlhelp',
      (g.io && g.io.note) || 'the io controller is not delegated below the cgroup root, '
      + 'so io.weight does not exist here.'
      + (io == null ? '' : ' Stall right now: ' + io.toFixed(2) + '% of the last 10 s.'));
    row.appendChild(help);
    return row;
  }

  function memoryBar(t, g) {
    const cur = t.memory_current;
    const high = cgNum(t.keys['memory.high'] && t.keys['memory.high'].value);
    const hard = cgNum(t.keys['memory.max'] && t.keys['memory.max'].value);
    const ceiling = [high, hard].filter((x) => x != null).sort((a, b) => a - b)[0]
      ?? g.mem_total ?? null;
    const box = el('div');
    const line = el('div', 'small');
    line.textContent = fmtBytes(cur) + ' in use'
      + (ceiling != null
        ? ' of ' + fmtBytes(ceiling) + (high == null && hard == null ? ' (machine, no limit set)' : ' ceiling')
        : '');
    box.appendChild(line);
    const bar = el('div', 'bar');
    const fill = el('i');
    const frac = cur != null && ceiling ? Math.min(1, cur / ceiling) : 0;
    fill.style.width = (frac * 100).toFixed(1) + '%';
    if (frac > 0.98) fill.className = 'over';
    else if (frac > 0.85) fill.className = 'hot';
    bar.appendChild(fill);
    box.appendChild(bar);
    return box;
  }

  function psiLine(t) {
    const box = el('div', 'psi');
    box.appendChild(el('span', null, 'stalled in the last 10 s:'));
    for (const [res, label] of [['memory', 'memory'], ['cpu', 'cpu'], ['io', 'io']]) {
      const v = psiOf(t, res);
      const s = el('span');
      s.appendChild(document.createTextNode(label + ' '));
      const b = el('b', v != null && v >= 5 ? 'hurt' : null, v == null ? '--' : v.toFixed(2) + '%');
      s.appendChild(b);
      box.appendChild(s);
    }
    const cs = t.cpu_stat;
    if (cs && cs.nr_throttled) {
      box.appendChild(el('span', null,
        'throttled ' + cs.nr_throttled + 'x (' + (cs.throttled_usec / 1e6).toFixed(1) + ' s)'));
    }
    box.title = 'PSI: the share of the last 10 seconds in which at least one task '
      + 'in this cgroup was stalled waiting for the resource. It is how you tell a '
      + 'limit that is biting from one that is not.';
    return box;
  }

  function presets(t, g) {
    const box = el('div', 'presets');
    const total = g.mem_total || 0;
    const top = g.cpu_pct_max || 100;

    const half = el('button', 'btn mini', 'Give it half the machine');
    half.title = 'CPUQuota to half the cores and MemoryHigh to half of RAM. '
      + 'MemoryHigh throttles and reclaims; it never kills.';
    half.addEventListener('click', async () => {
      await run('limit', { target: t.id, key: 'cpu.max', value: Math.round(top / 2) },
        'half the cores');
      if (total) {
        await run('limit', { target: t.id, key: 'memory.high', value: Math.round(total / 2 / 4096) * 4096 },
          'half of RAM');
      }
    });

    const bg = el('button', 'btn mini', 'Throttle to background');
    bg.title = 'a quarter of one core and the lowest CPU share. Nothing is killed - '
      + 'it just stops winning the machine.';
    bg.addEventListener('click', async () => {
      await run('limit', { target: t.id, key: 'cpu.max', value: 25 }, 'quarter core');
      if (t.keys['cpu.weight'] && t.keys['cpu.weight'].present) {
        await run('limit', { target: t.id, key: 'cpu.weight', value: 10 }, 'low CPU share');
      }
    });

    const reset = el('button', 'btn mini', 'Lift all limits');
    reset.addEventListener('click', () => run('reset', { target: t.id }, 'reset ' + t.label));

    const canWrite = t.route !== 'unavailable'
      && !(t.route === 'helper' && !g.helper.present);
    for (const b of [half, bg, reset]) { b.disabled = !canWrite || busy; box.appendChild(b); }

    if (t.freeze && t.freeze.present) {
      const frozen = !!t.freeze.frozen;
      const f = el('button', 'btn mini' + (frozen ? '' : ' danger'), frozen ? 'Thaw' : 'Freeze');
      f.disabled = (!t.freeze.allowed && !frozen) || busy;
      f.title = frozen
        ? 'let it run again'
        : t.freeze.allowed
          ? 'stop every task in this cgroup without killing it. Reversible, which '
            + 'is what makes it better than SIGTERM.'
          : 'freeze is refused here: ' + t.freeze.why;
      f.addEventListener('click', () =>
        run(frozen ? 'thaw' : 'freeze', { target: t.id },
          (frozen ? 'thaw ' : 'freeze ') + t.label));
      box.appendChild(f);
    }
    return box;
  }

  function subtreeNote(g) {
    const a = g.app_slice;
    if (!a) return null;
    const n = el('div', 'note');
    n.append(el('b', null, 'Per-app CPU caps: '), document.createTextNode(a.note + ' '));
    if (a.can_enable) {
      const b = el('button', 'btn mini', a.cpu_enabled ? 'Disable per-app CPU caps'
                                                       : 'Enable per-app CPU caps');
      b.disabled = busy;
      b.addEventListener('click', () => run('enable_cpu_subtree',
        { enable: !a.cpu_enabled },
        a.cpu_enabled ? 'disable per-app CPU caps' : 'enable per-app CPU caps'));
      n.appendChild(b);
    } else {
      n.appendChild(document.createTextNode(
        'This cgroup’s cgroup.subtree_control is not writable by us, so it '
        + 'cannot be changed from here.'));
    }
    return n;
  }

  function detail(t, g) {
    const box = el('div', 'gdetail');
    const head = el('div');
    head.appendChild(el('span', 'pname', t.label));
    head.appendChild(el('span', 'route ' + t.route,
      t.route === 'direct' ? 'writes with no root'
        : t.route === 'helper'
          ? (g.helper.present ? 'writes through cortex-helper' : 'needs cortex-helper')
        : 'read only'));
    box.appendChild(head);
    box.appendChild(el('div', 'gpath', t.path));
    if (t.note) box.appendChild(el('div', 'small muted', t.note));
    if (t.route !== 'direct') box.appendChild(el('div', 'small muted', t.why));

    box.appendChild(memoryBar(t, g));
    box.appendChild(psiLine(t));

    box.appendChild(memoryRow(t, g, 'memory.high', 'MemoryHigh',
      'throttles and reclaims above this. It never kills, so it is the one to reach for.'));
    box.appendChild(memoryRow(t, g, 'memory.max', 'MemoryMax',
      'a hard ceiling: the kernel OOM-kills whatever crosses it.'));
    box.appendChild(cpuMaxRow(t, g));
    box.appendChild(cpuWeightRow(t, g));
    box.appendChild(ioRow(t, g));
    box.appendChild(presets(t, g));
    return box;
  }

  function renderGovernor() {
    const p = panel();
    const g = governor();
    const kids = [];

    if (msg) kids.push(el('div', 'gmsg ' + msg.kind, msg.text));

    const ctrls = (p && p.controllers) || [];
    const sub = (g && g.root_subtree_control) || [];
    const chips = el('div');
    /* Show what EXISTS and what is DELEGATED separately. Only the delegated
     * ones produce knobs below root, and conflating them is exactly what makes
     * an IOWeight slider look reasonable. */
    for (const c of ['cpu', 'memory', 'io', 'pids', 'cpuset', 'hugetlb', 'rdma', 'misc']) {
      const on = sub.includes(c);
      const chip = el('span', 'chip' + (on ? ' on' : ''), c);
      chip.title = on ? 'delegated below the root - real knobs exist'
        : ctrls.includes(c) ? 'present at the cgroup root but NOT in its '
          + 'subtree_control, so it has no files below root'
        : 'not compiled in / not present';
      chips.appendChild(chip);
    }
    kids.push(el('div', 'small muted',
      'cgroup v2 controllers - lit means delegated below the root, which is the '
      + 'only kind you can actually set:'), chips);

    if (!g || !g.targets || !g.targets.length) {
      kids.push(el('div', 'gmsg info', 'no governable cgroups found'));
      setKids(govBody, kids);
      return;
    }

    if (!g.helper.present) {
      kids.push(el('div', 'gmsg info', g.helper.absent_note
        + '  (socket: ' + g.helper.socket + ')'));
    }

    const t = currentTarget();
    const layout = el('div', 'glayout');
    layout.appendChild(targetList(g));
    layout.appendChild(t ? detail(t, g) : el('div'));
    kids.push(layout);

    const st = subtreeNote(g);
    if (st) kids.push(st);

    const n2 = el('div', 'note');
    n2.append(el('b', null, 'Why cgroups and not nice: '),
      document.createTextNode('nice only biases CPU against equally-nice '
        + 'competitors and cannot cap memory at all - a browser that wants 4 GB '
        + 'still takes it at nice 19. MemoryHigh and CPUQuota are ceilings the '
        + 'kernel enforces.'));
    kids.push(n2);
    setKids(govBody, kids);
  }

  function update(state) {
    const p = (state && (state.panels ? state.panels.tasks : state.tasks)) || state;
    if (!p || !p.by_cpu) return;
    last = state;
    if (sort === 'groups') setKids(table, groupRows(p.groups || []));
    else if (sort === 'rss') setKids(table, procRows(p.by_rss || [], false));
    else setKids(table, procRows(p.by_cpu || [], true));
    renderGovernor();
  }

  return { update, destroy() { root.replaceChildren(); } };
}

export default { mount, PALETTE };
