/*
 * Storage panel.
 *
 * The root of this machine is a USB stick, so the thing worth showing is not
 * "how full" but "how hard is it working, and is it keeping up". Those are
 * different questions and this machine answers them very differently:
 *
 *   MEASURED 2026-08-31 - sdb is 98% BUSY while doing 1.85 MB/s.
 *
 * That is not a fast disk near its limit. It is a LATENCY-bound disk with a
 * queue depth of 1, because usb-storage (BOT) has no command queueing. So the
 * busy bar and the throughput bar are drawn separately and never combined into
 * one "disk usage" number, which would hide exactly the interesting part. And
 * busy is not the same as stalled, which is why PSI gets a card of its own:
 * utilisation says the device is working, PSI says something is waiting.
 *
 * WHAT THIS PANEL WILL NOT DO
 * ---------------------------
 * There is no free-text path box. Every path-taking action is confined to the
 * operator's home and the FPMS trees, the backend refuses anything else, and a
 * text field whose contents are usually rejected is a worse control than a
 * list of the four paths that matter. The list comes from the backend's own
 * suggested_paths, so the UI cannot drift from the allowlist.
 *
 * There are no buttons for read_ahead_kb, nr_requests, drop_caches or fstrim.
 * They need root, sudo needs a password on this machine, and there is no
 * helper verb for them. They are listed with the reason and the command to run
 * by hand. A disabled button that never becomes enabled teaches nothing.
 *
 * The small queue depth is stated as a property of BOT, never flagged as a
 * fault, and a link that negotiated its full capability says so out loud -
 * "no warning" and "checked, it is fine" look identical otherwise.
 */

const PANEL = 'storage';

/* Named export as well as a property of the default object: panel_net.js
 * exports PALETTE the same way, and `import { PALETTE }` against a module
 * that only hangs it off the default is a SyntaxError that takes the whole
 * module down at load. The test harness caught exactly that. */
export const PALETTE = {
  bg: '#090a16', line: '#2c2a52', orange: '#a97bff', cyan: '#62a8ff',
  text: '#eaeaf8', muted: '#8d8cba', ok: '#4fe8b4', warn: '#ffcf5c', bad: '#ff5c8a',
};

const el = (tag, cls, txt) => {
  const n = document.createElement(tag);
  if (cls) n.className = cls;
  if (txt != null) n.textContent = txt;     // textContent, never innerHTML
  return n;
};

/* replaceChildren() takes Nodes and strings, NOT arrays and NOT null. Passing
 * a .map() result stringifies it to "[object HTMLDivElement]" and passing null
 * renders the literal text "null" - both silently. This bit three other panels
 * in this project, so every panel here goes through one helper. */
const setKids = (node, kids) => {
  const list = (Array.isArray(kids) ? kids : [kids]).filter(Boolean);
  node.replaceChildren(...list);
};

const fmtBytes = (b) => {
  if (b == null || !isFinite(b)) return '--';
  const u = ['B', 'KB', 'MB', 'GB', 'TB'];
  let i = 0, v = b;
  while (Math.abs(v) >= 1024 && i < u.length - 1) { v /= 1024; i++; }
  return v.toFixed(v < 10 && i > 0 ? 1 : 0) + ' ' + u[i];
};

/* null and 0 are different answers and must look different. /proc/<pid>/io is
 * EACCES for other users' processes, and printing 0 there would send somebody
 * hunting a process that is in fact invisible. */
const fmtRate = (b) => (b == null ? 'not readable' : fmtBytes(b) + '/s');

function bar(frac, colour, label) {
  const wrap = el('div', 'sbar');
  const track = el('div', 'bar');
  const fill = el('i');
  fill.style.width = Math.max(0, Math.min(100, (frac || 0) * 100)) + '%';
  if (colour) fill.style.background = colour;
  track.appendChild(fill);
  wrap.append(track);
  if (label) wrap.appendChild(el('span', 'small muted', label));
  return wrap;
}

function kv(pairs) {
  const dl = el('dl', 'kv');
  for (const [k, v] of pairs) {
    if (v == null) continue;
    dl.append(el('dt', null, k), el('dd', null, String(v)));
  }
  return dl;
}

function note(kind, boldText, rest) {
  const n = el('div', 'note' + (kind ? ' ' + kind : ''));
  if (boldText) n.append(el('b', null, boldText));
  if (rest) n.append(document.createTextNode(rest));
  return n;
}

function rowLabel(left, right) {
  const d = el('div', 'rowlbl');
  d.append(el('span', null, left), el('span', null, right));
  return d;
}

/* --------------------------------------------------------------- transport */

/* cortex_core wraps every action result: {ok, panel, action, result}. The
 * OUTER ok is true whenever the handler RAN - a refusal is ok:true with the
 * panel's own {ok:false,error} inside `result`. A panel that checks only the
 * outer ok therefore swallows every refusal and reports success. Unwrap both
 * layers, the way panel_net.js's bridge does, and carry `detail` across so the
 * message that explains the refusal is not lost on the way to the screen. */
function makeCall(api) {
  const post = async (action, params) => {
    const r = await fetch('/api/action', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ panel: PANEL, action, params: params || {} }),
    });
    const body = await r.json().catch(() => ({ ok: false, error: 'HTTP ' + r.status }));
    if (!r.ok && body.ok !== false) throw new Error('HTTP ' + r.status);
    return body;
  };
  return async (action, params) => {
    const body = (api && typeof api.call === 'function')
      ? await api.call(PANEL, action, params || {})
      : await post(action, params);
    if (!body || body.ok === false) {
      const e = new Error((body && body.error) || 'action failed');
      e.detail = body && body.detail;
      throw e;
    }
    const res = body.result === undefined ? body : body.result;
    if (res && res.ok === false) {
      const e = new Error(res.error || 'action failed');
      e.detail = res.detail || (res.allowed ? 'allowed: ' + res.allowed.join(', ') : '');
      throw e;
    }
    return res;
  };
}

/* ------------------------------------------------------------------- mount */

export function mount(root, api) {
  const call = makeCall(api);
  const style = el('style');
  style.textContent = `
    .sgrid{display:grid;grid-template-columns:repeat(auto-fill,minmax(320px,1fr));gap:14px}
    .dev{display:flex;flex-direction:column;gap:9px}
    .dev-head{display:flex;align-items:baseline;gap:9px;flex-wrap:wrap}
    .dev-name{font-size:16px;font-weight:600}
    .tag{font-size:9px;letter-spacing:.1em;text-transform:uppercase;
         border:1px solid ${PALETTE.line};border-radius:4px;padding:1px 6px;color:${PALETTE.muted}}
    .tag.root{border-color:${PALETTE.orange};color:${PALETTE.orange}}
    .tag.good{border-color:${PALETTE.ok};color:${PALETTE.ok}}
    .tag.bad{border-color:${PALETTE.bad};color:${PALETTE.bad}}
    .kv{display:grid;grid-template-columns:auto 1fr;gap:3px 12px;font-size:11.5px;margin:0}
    .kv dt{color:${PALETTE.muted}} .kv dd{margin:0;font-variant-numeric:tabular-nums}
    .sbar{display:flex;align-items:center;gap:8px}
    .sbar .bar{flex:1}
    .rowlbl{display:flex;justify-content:space-between;gap:10px;font-size:11px;color:${PALETTE.muted}}
    .srow{display:flex;gap:9px;align-items:center;flex-wrap:wrap;margin:2px 0}
    .ssel{font:inherit;font-size:12px;background:${PALETTE.bg};color:${PALETTE.text};
          border:1px solid ${PALETTE.line};border-radius:7px;padding:7px 10px;max-width:100%}
    .ssel:focus{outline:none;border-color:${PALETTE.orange}}
    .slab{font-size:10px;letter-spacing:.12em;text-transform:uppercase;color:${PALETTE.muted}}
    .smsg{font-size:12px;padding:9px 12px;border-radius:7px;margin-top:10px;
          display:flex;flex-direction:column;gap:3px}
    .smsg.ok{background:rgba(79,232,180,.11);color:${PALETTE.ok}}
    .smsg.err{background:rgba(255,92,138,.13);color:${PALETTE.bad}}
    .smsg.info{background:rgba(98,168,255,.09);color:${PALETTE.cyan}}
    .smsg .d{color:${PALETTE.muted};font-size:11px}
    .note.good{border-left-color:${PALETTE.ok};background:rgba(79,232,180,.05)}
    .note.good b{color:${PALETTE.ok}}
    .note.bad{border-left-color:${PALETTE.bad};background:rgba(255,92,138,.07)}
    .note.bad b{color:${PALETTE.bad}}
    .big{font-size:26px;font-weight:600;font-variant-numeric:tabular-nums;line-height:1.1}
    .stats{display:grid;grid-template-columns:repeat(auto-fit,minmax(110px,1fr));gap:12px}
    .stat .k{font-size:9px;letter-spacing:.13em;text-transform:uppercase;color:${PALETTE.muted}}
    .stat .v{font-size:17px;font-weight:600;font-variant-numeric:tabular-nums}
    .stat .v.cool{color:${PALETTE.cyan}} .stat .v.hot{color:${PALETTE.orange}}
    .cachebar{display:flex;height:16px;border-radius:4px;overflow:hidden;background:${PALETTE.line}}
    .cachebar i{display:block;height:100%}
    .legend{display:flex;gap:14px;flex-wrap:wrap;font-size:10.5px;color:${PALETTE.muted}}
    .legend i{display:inline-block;width:9px;height:9px;border-radius:2px;margin-right:5px}
    .priv{display:flex;flex-direction:column;gap:9px}
    .priv .p{border-left:2px solid ${PALETTE.line};padding-left:10px}
    .priv .p .n{font-size:12.5px;font-weight:600}
    .priv .p .r{font-size:11px;color:${PALETTE.muted}}
    .priv .p .i{font-size:11px;color:${PALETTE.cyan};font-family:ui-monospace,monospace}
    .ptab{width:100%;font-size:11.5px}
    .ptab td{padding:3px 6px}
  `;
  root.appendChild(style);

  /* ---- local (non-telemetry) results. These come from actions, so they are
   * kept here and re-rendered on demand rather than folded into state. */
  let last = null;                      // latest panel state
  let msg = null;                       // {kind,text,detail}
  let measured = null;                  // result of `measure`
  let transport = null;                 // result of `transport`
  let topio = null;                     // result of `top_io`
  const busy = new Set();

  const say = (kind, text, detail) => { msg = { kind, text, detail }; paintMsg(); };

  async function act(name, params, label, store) {
    if (busy.has(name)) return null;
    busy.add(name);
    say('info', (label || name) + '...');
    paintControls();
    try {
      const res = await call(name, params);
      busy.delete(name);
      if (store) store(res);
      say('ok', res.detail || res.verdict || ((label || name) + ': done'));
      paintControls();
      paintResults();
      return res;
    } catch (err) {
      busy.delete(name);
      say('err', String(err.message || err), err.detail || '');
      paintControls();
      return null;
    }
  }

  /* ----------------------------------------------------------- skeleton */

  const head = el('div', 'card');
  head.append(el('h2', null, 'Storage'));
  const headNote = el('p', 'small muted');
  headNote.textContent =
    'Busy and throughput are shown separately on purpose. The root stick runs '
    + 'near 100% busy at a couple of MB/s: it is latency-bound, not '
    + 'bandwidth-bound, because usb-storage (BOT) has no command queueing. '
    + 'Busy is also not the same as stalled - that is what the pressure card is for.';
  head.appendChild(headNote);
  const msgBox = el('div');
  head.appendChild(msgBox);
  root.appendChild(head);

  const ctrlCard = el('div', 'card');
  ctrlCard.append(el('h2', null, 'Page cache controls'));
  const ctrlBody = el('div');
  ctrlCard.appendChild(ctrlBody);
  root.appendChild(ctrlCard);

  const measCard = el('div', 'card');
  measCard.append(el('h2', null, 'Measure - random 4K read'));
  const measBody = el('div');
  measCard.appendChild(measBody);
  root.appendChild(measCard);

  const grid2 = el('div', 'sgrid');
  root.appendChild(grid2);
  const zramCard = el('div', 'card'); zramCard.append(el('h2', null, 'zram / swap'));
  const zramBody = el('div'); zramCard.appendChild(zramBody);
  const cacheCard = el('div', 'card'); cacheCard.append(el('h2', null, 'Page cache & writeback'));
  const cacheBody = el('div'); cacheCard.appendChild(cacheBody);
  const psiCard = el('div', 'card'); psiCard.append(el('h2', null, 'I/O pressure (stalled, not busy)'));
  const psiBody = el('div'); psiCard.appendChild(psiBody);
  grid2.append(zramCard, cacheCard, psiCard);

  const transCard = el('div', 'card');
  transCard.append(el('h2', null, 'Transport - is the link what it could be'));
  const transBody = el('div');
  transCard.appendChild(transBody);
  root.appendChild(transCard);

  const devWrap = el('div', 'sgrid');
  root.appendChild(devWrap);

  const fsCard = el('div', 'card');
  fsCard.append(el('h2', null, 'Filesystems'));
  const fsBody = el('div');
  fsCard.appendChild(fsBody);
  root.appendChild(fsCard);

  const ioCard = el('div', 'card');
  ioCard.append(el('h2', null, 'I/O by process'));
  const ioBody = el('div');
  ioCard.appendChild(ioBody);
  root.appendChild(ioCard);

  const privCard = el('div', 'card');
  privCard.append(el('h2', null, 'Needs root - shown, never attempted'));
  const privBody = el('div', 'priv');
  privCard.appendChild(privBody);
  root.appendChild(privCard);

  /* ------------------------------------------------------------- pieces */

  function paintMsg() {
    if (!msg) { setKids(msgBox, []); return; }
    const box = el('div', 'smsg ' + msg.kind);
    box.appendChild(el('div', null, msg.text));
    if (msg.detail) box.appendChild(el('div', 'd', msg.detail));
    setKids(msgBox, box);
  }

  let pathSel = null, secSel = null, fileSel = null, diskSel = null;

  function paintControls() {
    const p = last;
    if (!p) { setKids(ctrlBody, el('p', 'muted small', 'waiting for the backend...')); return; }

    /* The chooser is a select, not a text box: the backend confines every
     * path-taking action to allowed_roots, so a field whose contents are
     * usually refused would be a worse control than a short list. The options
     * come from the backend so this cannot drift from the allowlist. */
    const opts = [];
    for (const s of (p.suggested_paths || [])) {
      if (!s.exists) continue;
      opts.push([s.path, s.label + '  -  ' + s.path, s.detail]);
    }
    for (const r of (p.allowed_roots || [])) {
      if (!opts.some((o) => o[0] === r)) opts.push([r, 'whole tree  -  ' + r, '']);
    }
    const keep = pathSel && pathSel.value;
    pathSel = el('select', 'ssel');
    for (const [v, label] of opts) {
      const o = el('option', null, label); o.value = v; pathSel.appendChild(o);
    }
    if (keep && opts.some((o) => o[0] === keep)) pathSel.value = keep;

    const row = el('div', 'srow');
    row.append(el('span', 'slab', 'path'), pathSel);
    const warmBtn = el('button', 'btn primary', busy.has('warm') ? 'warming...' : 'Warm');
    warmBtn.disabled = busy.has('warm') || busy.has('cool');
    warmBtn.addEventListener('click', () => act('warm', { path: pathSel.value }, 'warm'));
    const coolBtn = el('button', 'btn', busy.has('cool') ? 'releasing...' : 'Cool');
    coolBtn.disabled = busy.has('warm') || busy.has('cool');
    coolBtn.addEventListener('click', () => act('cool', { path: pathSel.value }, 'cool'));
    row.append(warmBtn, coolBtn);

    const chosen = opts.find((o) => o[0] === pathSel.value);
    const bits = [row];
    if (chosen && chosen[2]) bits.push(el('p', 'small muted', chosen[2]));
    bits.push(note(null, 'Warm faults pages in; cool drops them again. ',
      'Both are POSIX_FADV hints and need no privilege. Warm is bounded to half '
      + 'of MemAvailable and stops the walk when it gets there - pinning 3.5 GB '
      + 'of an 11 GB machine that also runs ROS trades 3 seconds for an OOM '
      + 'risk, so this panel never pins. Cool drops clean pages only and writes '
      + 'nothing.'));
    setKids(ctrlBody, bits);

    /* -- measure controls -- */
    const md = p.measure_defaults || {};
    const files = [];
    if (md.path) files.push([md.path, md.path + '  (the existing 100 MB bench file)']);
    const keepF = fileSel && fileSel.value;
    fileSel = el('select', 'ssel');
    for (const [v, label] of files) {
      const o = el('option', null, label); o.value = v; fileSel.appendChild(o);
    }
    if (keepF && files.some((f) => f[0] === keepF)) fileSel.value = keepF;

    const keepS = secSel && secSel.value;
    secSel = el('select', 'ssel');
    for (const s of [0.5, 1, 1.5, 2, 3]) {
      if (md.max_seconds && s > md.max_seconds) continue;
      const o = el('option', null, s + ' s'); o.value = String(s); secSel.appendChild(o);
    }
    secSel.value = keepS || String(md.seconds || 1.5);

    const mrow = el('div', 'srow');
    mrow.append(el('span', 'slab', 'file'), fileSel,
      el('span', 'slab', 'for'), secSel);
    const mBtn = el('button', 'btn primary', busy.has('measure') ? 'measuring...' : 'Measure');
    mBtn.disabled = busy.has('measure') || !files.length;
    mBtn.addEventListener('click', () => act('measure',
      { path: fileSel.value, seconds: parseFloat(secSel.value) }, 'measure',
      (r) => { measured = r; }));
    mrow.append(mBtn);

    setKids(measBody, [
      mrow,
      note(null, 'It reads an existing file and never creates one. ',
        'Creating a file on an unmounted mountpoint succeeds and silently '
        + 'measures the root stick while labelling it as the other device. It '
        + 'does not mmap either: a page past EOF in a file we did not create is '
        + 'SIGBUS, which kills the process at exit 135 with no message. '
        + 'O_DIRECT + preadv, fixed seed, hard time cap, nothing written.'),
      measured ? measureResult(measured, p.baseline) : el('p', 'muted small',
        'No measurement yet. Caches cannot be dropped without root, so the run '
        + 'uses O_DIRECT to bypass them - and if the filesystem refuses '
        + 'O_DIRECT the result is labelled a page-cache number, not a device one.'),
    ]);

    /* -- transport controls -- */
    const disks = (p.devices || []).filter((d) => !d.is_zram).map((d) => d.name);
    const keepD = diskSel && diskSel.value;
    diskSel = el('select', 'ssel');
    for (const d of disks) {
      const o = el('option', null, d + (d === p.root_disk ? '  (root)' : ''));
      o.value = d; diskSel.appendChild(o);
    }
    diskSel.value = (keepD && disks.includes(keepD)) ? keepD : (p.root_disk || disks[0] || '');

    const trow = el('div', 'srow');
    trow.append(el('span', 'slab', 'device'), diskSel);
    const tBtn = el('button', 'btn', busy.has('transport') ? 'reading...' : 'Re-read link');
    tBtn.disabled = busy.has('transport');
    tBtn.addEventListener('click', () => act('transport', { disk: diskSel.value },
      'transport', (r) => { transport = r; }));
    trow.append(tBtn);

    const tbits = [trow];
    for (const d of (p.devices || [])) {
      if (d.is_zram) continue;
      tbits.push(linkBlock(d));
    }
    if (transport) tbits.push(transportReport(transport));
    setKids(transBody, tbits);

    /* -- per-process I/O -- */
    const iorow = el('div', 'srow');
    const ioBtn = el('button', 'btn', busy.has('top_io') ? 'sampling...' : 'Sample 0.6 s');
    ioBtn.disabled = busy.has('top_io');
    ioBtn.addEventListener('click', () => act('top_io', { seconds: 0.6 }, 'top_io',
      (r) => { topio = r; }));
    iorow.append(ioBtn);
    setKids(ioBody, [
      iorow,
      el('p', 'small muted',
        'An action, not part of the live state: a full /proc scan for io costs '
        + '1.75 ms here against a 1.19 ms state(), so folding it in would '
        + 'nearly triple this panel’s cost and push the bars below from a 2.9 s '
        + 'refresh to about 7 s. It samples twice and reports a rate, because a '
        + 'counter since boot answers a different question.'),
      topio ? topioTable(topio) : el('p', 'muted small', 'not sampled yet'),
    ]);
  }

  function measureResult(m, baseline) {
    const box = el('div');
    const bad = !m.page_cache_bypassed;
    box.appendChild(note(bad ? 'bad' : 'good',
      bad ? 'Page-cache measurement. ' : 'Device measurement. ', m.label));

    const stats = el('div', 'stats');
    const stat = (k, v, cls) => {
      const s = el('div', 'stat');
      s.append(el('div', 'k', k), el('div', 'v' + (cls ? ' ' + cls : ''), v));
      return s;
    };
    stats.append(
      stat('IOPS', String(m.iops), bad ? 'hot' : 'cool'),
      stat('median', m.p50_ms + ' ms'),
      stat('p95', m.p95_ms + ' ms'),
      stat('max', m.max_ms + ' ms'),
      stat('throughput', m.mbs + ' MB/s'),
      stat('reads', String(m.ops)));
    box.appendChild(stats);

    /* Draw against the measured baseline, on one shared scale, so the two bars
     * are actually comparable rather than each self-normalised. */
    const base = (baseline && baseline.random_4k_iops) || m.baseline_iops || 1;
    const scale = Math.max(base, m.iops) * 1.1;
    box.appendChild(rowLabel('this run  ' + m.mode, m.iops + ' IOPS'));
    box.appendChild(bar(m.iops / scale, bad ? PALETTE.warn : PALETTE.cyan));
    box.appendChild(rowLabel('baseline  O_DIRECT, cold', base + ' IOPS'));
    box.appendChild(bar(base / scale, PALETTE.orange));

    if (m.comparable_to_baseline) {
      const d = m.vs_baseline_pct;
      box.appendChild(el('p', 'small muted',
        (d >= 0 ? '+' : '') + d + '% against the 2026-08-31 baseline on '
        + m.disk + (m.is_root_disk ? ' (the root stick)' : '')
        + '. Same method, so the comparison holds.'));
    } else {
      box.appendChild(el('p', 'small muted',
        'Not comparable to the baseline: the baseline was taken with O_DIRECT '
        + 'and this run was buffered.'));
    }
    return box;
  }

  function linkBlock(d) {
    const lk = d.link || {};
    const box = el('div', 'dev');
    const h = el('div', 'dev-head');
    h.append(el('span', 'dev-name', d.name));
    if (d.is_root) h.append(el('span', 'tag root', 'root'));
    if (lk.bus) h.append(el('span', 'tag', lk.bus));
    if (lk.at_capability === true) h.append(el('span', 'tag good', 'link at capability'));
    if (lk.at_capability === false) h.append(el('span', 'tag bad', 'link below capability'));
    box.appendChild(h);
    box.appendChild(kv([
      ['negotiated', lk.negotiated_mbps ? lk.negotiated_mbps + ' Mbps' : null],
      ['device can do', lk.capable_mbps ? lk.capable_mbps + ' Mbps' : null],
      ['read from', lk.capability_source],
      ['upstream port', lk.upstream_mbps ? lk.upstream_mbps + ' Mbps' : null],
      ['driver', lk.driver],
      ['transfer mode', lk.transfer_mode],
      ['lanes', lk.lanes],
      ['queue depth', d.queue_depth === -1 ? null : d.queue_depth],
    ]));
    if (lk.verdict) {
      box.appendChild(note(
        lk.at_capability === false ? 'bad' : lk.at_capability === true ? 'good' : null,
        lk.at_capability === false ? 'Below capability. '
          : lk.at_capability === true ? 'Checked, and fine. ' : '',
        lk.verdict));
    }
    return box;
  }

  function transportReport(t) {
    const box = el('div');
    box.appendChild(el('div', 'slab', 're-read ' + t.disk));
    box.appendChild(kv([
      ['model', t.model || null],
      ['scheduler', t.scheduler || null],
      ['nr_requests', t.nr_requests === -1 ? null : t.nr_requests],
      ['queue depth', t.queue_depth === -1 ? null : t.queue_depth],
      ['readahead', t.read_ahead_kb === -1 ? null : t.read_ahead_kb + ' kB'],
    ]));
    for (const n of (t.notes || [])) box.appendChild(el('p', 'small muted', n));
    return box;
  }

  function topioTable(t) {
    const box = el('div');
    if (!t.processes.length) {
      box.appendChild(el('p', 'muted small', 'No readable process moved a block '
        + 'to or from a device during the sample.'));
    } else {
      const table = el('table', 'ptab');
      const thead = el('tr');
      for (const c of ['pid', 'process', 'device read', 'device write', 'syscall read'])
        thead.appendChild(el('th', null, c));
      table.appendChild(thead);
      for (const r of t.processes) {
        const tr = el('tr');
        tr.append(el('td', null, String(r.pid)), el('td', null, r.comm),
          el('td', null, fmtRate(r.read_bps)), el('td', null, fmtRate(r.write_bps)),
          el('td', null, fmtRate(r.syscall_read_bps)));
        table.appendChild(tr);
      }
      box.appendChild(table);
    }
    box.appendChild(el('p', 'small muted', t.detail));
    box.appendChild(el('p', 'small muted',
      'Device read/write is what actually reached a block device. Syscall read '
      + 'includes page-cache hits, so a large gap between the two is the cache '
      + 'doing its job.'));
    return box;
  }

  /* ----------------------------------------------------------- telemetry */

  function paintZram(p) {
    const bits = [];
    const sw = p.swap || {};
    for (const z of (p.zram || [])) {
      const h = el('div', 'dev-head');
      h.append(el('span', 'dev-name', z.name), el('span', 'tag', z.algorithm || '?'),
        el('span', 'tag', fmtBytes(z.disksize)));
      bits.push(h);
      /* The ratio is real arithmetic on mm_stat, but at rest zram holds one
       * 4 KiB page compressed to 64 bytes and reports a true, useless 64x.
       * Say which of those two this is rather than printing a trophy. */
      if (z.ratio_meaningful) {
        bits.push(el('div', 'big', z.ratio + '×'));
        bits.push(el('p', 'small muted', 'measured compression: ' + fmtBytes(z.orig_data_size)
          + ' of pages held in ' + fmtBytes(z.compr_data_size) + ' ('
          + fmtBytes(z.mem_used_total) + ' of RAM including zram’s own overhead)'));
      } else {
        bits.push(el('div', 'big muted', 'idle'));
        bits.push(el('p', 'small muted',
          'zram holds ' + fmtBytes(z.orig_data_size) + '. The arithmetic gives '
          + z.ratio + '×, which is one or two lucky pages, not a compression '
          + 'ratio. It becomes meaningful once something is actually swapped.'));
      }
      bits.push(kv([
        ['stored (uncompressed)', fmtBytes(z.orig_data_size)],
        ['compressed to', fmtBytes(z.compr_data_size)],
        ['RAM used total', fmtBytes(z.mem_used_total)],
        ['same-page dedup', z.same_pages == null ? null : z.same_pages],
      ]));
    }
    for (const e of (sw.entries || [])) {
      bits.push(rowLabel(e.name + '  prio ' + e.priority + '  ' + (e.disk || '?'),
        fmtBytes(e.used) + ' of ' + fmtBytes(e.size)));
      bits.push(bar(e.used_pct / 100,
        e.on_root_disk ? PALETTE.bad : e.used_pct > 60 ? PALETTE.warn : PALETTE.cyan));
    }
    if (sw.rule) {
      bits.push(note(sw.rule_ok ? 'good' : 'bad',
        sw.rule_ok ? 'Rule holds. ' : 'RULE BROKEN. ',
        sw.detail + ' — ' + sw.rule));
    }
    const zs = p.zswap || {};
    if (zs.available !== undefined) {
      bits.push(note(zs.conflict ? 'bad' : zs.enabled === false ? 'good' : null,
        zs.conflict ? 'zswap and zram are both on. '
          : zs.enabled === false ? 'zswap off, as intended. ' : 'zswap: ',
        zs.detail));
    }
    setKids(zramBody, bits);
  }

  function paintCache(p) {
    const c = p.cache || {}, v = p.vm || {};
    const total = c.mem_total || 1;
    const bits = [];
    const stats = el('div', 'stats');
    const stat = (k, val, cls) => {
      const s = el('div', 'stat');
      s.append(el('div', 'k', k), el('div', 'v' + (cls ? ' ' + cls : ''), val));
      return s;
    };
    stats.append(
      stat('cached', fmtBytes(c.cached), 'cool'),
      stat('buffers', fmtBytes(c.buffers)),
      stat('dirty', fmtBytes(c.dirty), (c.dirty || 0) > 200e6 ? 'hot' : ''),
      stat('writeback', fmtBytes(c.writeback), (c.writeback || 0) > 0 ? 'hot' : ''),
      stat('available', fmtBytes(c.mem_available)));
    bits.push(stats);

    const cb = el('div', 'cachebar');
    const seg = (frac, colour) => {
      const i = el('i');
      i.style.width = Math.max(0, Math.min(100, frac * 100)) + '%';
      i.style.background = colour;
      return i;
    };
    cb.append(seg((c.cached || 0) / total, PALETTE.cyan),
      seg((c.buffers || 0) / total, '#2a7f95'),
      seg((c.dirty || 0) / total, PALETTE.warn),
      seg((c.writeback || 0) / total, PALETTE.bad));
    bits.push(cb);
    const lg = el('div', 'legend');
    for (const [col, name] of [[PALETTE.cyan, 'cached'], ['#2a7f95', 'buffers'],
      [PALETTE.warn, 'dirty'], [PALETTE.bad, 'writeback']]) {
      const s = el('span', null);
      const i = el('i'); i.style.background = col;
      s.append(i, document.createTextNode(name));
      lg.appendChild(s);
    }
    lg.appendChild(el('span', null, 'of ' + fmtBytes(total)));
    bits.push(lg);

    bits.push(kv([
      ['vm.swappiness', v.swappiness],
      ['vm.dirty_ratio', v.dirty_ratio == null ? null : v.dirty_ratio + ' %'],
      ['vm.dirty_background_ratio', v.dirty_background_ratio == null ? null
        : v.dirty_background_ratio + ' %'],
      ['vm.vfs_cache_pressure', v.vfs_cache_pressure],
    ]));
    const n = (v.notes || {});
    if (n.swappiness) bits.push(note(null, 'swappiness ' + v.swappiness + '. ', n.swappiness));
    if (n.vfs_cache_pressure) bits.push(el('p', 'small muted', n.vfs_cache_pressure));
    setKids(cacheBody, bits);
  }

  function paintPsi(p) {
    const psi = p.psi_io || {};
    if (!psi.available) {
      setKids(psiBody, el('p', 'muted small', psi.detail || 'PSI unavailable'));
      return;
    }
    const bits = [];
    for (const [k, label, why] of [
      ['some', 'some', 'at least one task blocked on I/O'],
      ['full', 'full', 'every runnable task blocked - the machine is waiting, not working'],
    ]) {
      const d = psi[k] || {};
      bits.push(rowLabel(label + '  ·  ' + why, (d.avg10 ?? 0).toFixed(2) + '%'));
      /* 20% is where this machine starts feeling like it has stopped, which is
       * a long way below 100 - so the bar is scaled to 20, not to 100, or a
       * genuinely painful stall would draw as a sliver. */
      const f = (d.avg10 ?? 0) / 20;
      bits.push(bar(f, f > 0.5 ? PALETTE.bad : f > 0.15 ? PALETTE.warn : PALETTE.cyan,
        'avg60 ' + (d.avg60 ?? 0).toFixed(2) + '  avg300 ' + (d.avg300 ?? 0).toFixed(2)));
    }
    bits.push(el('p', 'small muted',
      'Percentage of wall time spent waiting on I/O, not percentage of a device. '
      + 'The root stick can sit at 98% busy doing 1.85 MB/s and still feel fine; '
      + 'it is this number going up that you feel.'));
    setKids(psiBody, bits);
  }

  function renderDevice(d, baseline) {
    const c = el('div', 'card dev');
    const h = el('div', 'dev-head');
    h.append(el('span', 'dev-name', d.name));
    if (d.is_root) h.append(el('span', 'tag root', 'root'));
    if (d.is_zram) h.append(el('span', 'tag', 'compressed RAM'));
    if (d.usb_mbps) h.append(el('span', 'tag', 'USB ' + Math.round(d.usb_mbps) + ' Mbps'));
    if (d.usb_driver) h.append(el('span', 'tag', d.usb_driver));
    c.appendChild(h);
    if (d.model) c.appendChild(el('div', 'small muted', d.model + '  ·  ' + fmtBytes(d.size)));
    else if (d.is_zram) c.appendChild(el('div', 'small muted',
      'the swap device, backed by RAM — its traffic is real I/O but never touches a disk'));

    const r = d.rates || {};
    const busyPct = (r.busy_pct ?? null);
    c.appendChild(rowLabel('busy', busyPct == null ? '--' : busyPct.toFixed(0) + '%'));
    c.appendChild(bar(busyPct == null ? 0 : busyPct / 100,
      busyPct > 90 ? PALETTE.bad : busyPct > 50 ? PALETTE.warn : PALETTE.cyan));

    /* Scale throughput against what this device was MEASURED to do, not
     * against an arbitrary maximum - otherwise the bar means nothing. */
    const seqMax = (baseline && baseline.seq_read_mbs) || 400;
    const rd = r.read_mbs ?? 0, wr = r.write_mbs ?? 0;
    c.appendChild(rowLabel('read / write', rd.toFixed(1) + ' / ' + wr.toFixed(1) + ' MB/s'));
    c.appendChild(bar((rd + wr) / seqMax, PALETTE.orange, 'of ' + seqMax + ' MB/s measured'));

    const iops = (r.read_iops ?? 0) + (r.write_iops ?? 0);
    const iopsMax = (baseline && baseline.random_4k_iops) || 2500;
    c.appendChild(rowLabel('IOPS', String(iops)));
    c.appendChild(bar(iops / iopsMax, PALETTE.cyan, 'of ' + iopsMax + ' measured'));

    c.appendChild(kv([
      ['scheduler', d.scheduler || '--'],
      ['queue depth (device)', d.queue_depth === -1 ? null : d.queue_depth],
      ['nr_requests', d.nr_requests === -1 ? null : d.nr_requests],
      ['readahead', d.read_ahead_kb === -1 ? null : d.read_ahead_kb + ' kB'],
      ['write cache', d.write_cache || null],
      ['discard', d.discard_max_bytes === 0 ? 'not supported by the device'
        : d.discard_max_bytes > 0 ? fmtBytes(d.discard_max_bytes) : null],
      ['rotational', d.rotational === 1 ? 'yes (reported)' : d.rotational === 0 ? 'no' : null],
      ['in flight', d.in_flight],
    ]));

    if (d.queue_note) c.appendChild(note(null, 'Why the queue is small: ', d.queue_note));
    /* The kernel calls this flash drive rotational. Say so rather than
     * quietly correcting it - it is why the machine's own I/O tuning rule,
     * which matches rotational==0, skipped this disk. */
    if (d.rotational === 1 && d.usb_mbps) {
      c.appendChild(note(null, 'Reported as rotational. ',
        'It is flash. The udev tuning rule matches rotational==0, so it applied '
        + 'to the internal SSD and skipped this one.'));
    }
    return c;
  }

  function paintPriv(p) {
    const rows = (p.privileged || []).map((x) => {
      const d = el('div', 'p');
      d.appendChild(el('div', 'n', x.name + (x.possible ? '' : '  — unavailable')));
      d.appendChild(el('div', 'r', x.reason));
      if (x.why_it_would_help) d.appendChild(el('div', 'r', x.why_it_would_help));
      if (x.instead) d.appendChild(el('div', 'i', x.instead));
      return d;
    });
    setKids(privBody, rows.length ? rows
      : el('p', 'muted small', 'nothing reported'));
  }

  function paintResults() {
    if (last) paintControls();
  }

  function update(state) {
    const p = (state && (state.panels ? state.panels.storage : state.storage)) || state;
    if (!p || !p.devices) return;
    last = p;

    setKids(devWrap, p.devices.map((d) => renderDevice(d, p.baseline)));

    const rows = (p.mounts || []).map((m) => {
      const row = el('div');
      row.append(rowLabel(m.mount + '  ' + m.fs + (m.on_root_disk ? '  · root stick' : ''),
        fmtBytes(m.free) + ' free of ' + fmtBytes(m.total)),
      bar(m.used_pct / 100,
        m.used_pct > 92 ? PALETTE.bad : m.used_pct > 80 ? PALETTE.warn : PALETTE.cyan));
      return row;
    });
    setKids(fsBody, rows.length ? rows : el('p', 'muted small', 'no filesystems reported'));

    paintZram(p);
    paintCache(p);
    paintPsi(p);
    paintPriv(p);
    paintControls();
  }

  paintControls();
  return { update, destroy() { root.replaceChildren(); } };
}

export default { mount, PALETTE };
