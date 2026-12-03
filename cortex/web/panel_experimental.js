/*
 * Deep panel - the instrumentation nobody else ships.
 *
 * PSI is the headline. Utilisation tells you a core is BUSY. PSI tells you
 * tasks are STALLED WAITING, which is the thing you actually feel. On a
 * 2-core machine running ROS, a browser and a container runtime, those two
 * numbers diverge constantly, and only the second one predicts a freeze.
 *
 *   some = at least one task stalled
 *   full = EVERY runnable task stalled  <- this is the one that hurts
 *
 * The PSI/GPU/C-state half is read-only by design. Changing zram's backing
 * device or MGLRU tunables from a dashboard mid-mission is a good way to wedge
 * a machine; those live in fpms-tier, which refuses the dangerous cases and
 * says why.
 *
 * T-CORE, the storage-resident compute engine
 * -------------------------------------------
 * The second half drives fpms_tcore: an expensive per-pixel visual field is
 * precomputed once into a uint8 volume on the root USB stick, memory-mapped,
 * held resident, and then rendered by slicing and bytes.translate() instead of
 * by arithmetic. Disk and build-time CPU are spent so that per-frame CPU is
 * not. It is NOT a GPU and NOT VRAM - the 940MX above is blacklisted and
 * lockdown blocks its module; this engine never touches it.
 *
 * Two house rules this panel is careful about:
 *
 *  - api.call resolves to the ENVELOPE {ok, panel, action, result}. The
 *    transport succeeding says nothing about the action succeeding, so every
 *    call here goes through callAction(), which reports result.ok separately
 *    and renders a refusal as a refusal.
 *  - a number the backend could not measure is drawn as "--", never as 0.
 *    Package energy is the live example: RAPL is root-only on this kernel, so
 *    joules/frame is "--" with the reason next to it until cortex-helper is
 *    running.
 */

const PALETTE = {
  bg: '#090a16', line: '#2c2a52', orange: '#a97bff', cyan: '#62a8ff',
  text: '#eaeaf8', muted: '#8d8cba', ok: '#4fe8b4', warn: '#ffcf5c', bad: '#ff5c8a',
};

const el = (tag, cls, txt) => {
  const n = document.createElement(tag);
  if (cls) n.className = cls;
  if (txt != null) n.textContent = txt;
  return n;
};
const setKids = (node, kids) => {
  const list = (Array.isArray(kids) ? kids : [kids]).filter(Boolean);
  node.replaceChildren(...list);
};

/* "--" is not the same claim as "0". Everything numeric in the T-CORE section
 * goes through these, so a value the backend reported as null can never be
 * rendered as a zero the operator would read as a measurement. */
const DASH = '--';
const num = (v, d = 2, unit = '') =>
  (v === null || v === undefined || Number.isNaN(v) ? DASH : v.toFixed(d) + unit);
const big = (v, unit = '') => {
  if (v === null || v === undefined || Number.isNaN(v)) return DASH;
  const a = Math.abs(v);
  if (a >= 1e9) return (v / 1e9).toFixed(2) + ' G' + unit;
  if (a >= 1e6) return (v / 1e6).toFixed(2) + ' M' + unit;
  if (a >= 1e3) return (v / 1e3).toFixed(1) + ' k' + unit;
  return v.toFixed(0) + ' ' + unit;
};
const mb = (v) => (v === null || v === undefined ? DASH : (v / 1e6).toFixed(1) + ' MB');
/* A real 2 ms measurement must not render as "0.0 s" - that reads as a zero,
 * and a zero is a claim this panel is not allowed to make loosely. */
const secs = (v) => {
  if (v === null || v === undefined || Number.isNaN(v)) return DASH;
  if (v < 1) return (v * 1000).toFixed(v < 0.01 ? 1 : 0) + ' ms';
  if (v < 90) return v.toFixed(1) + ' s';
  return (v / 60).toFixed(1) + ' min';
};

/* Stacked row for the narrow cards in the 4-up grid: label and value on one
 * line, the explanation underneath. The three-column .xrow leaves ~68 px for
 * the middle column in a 300 px card, which wraps an explanation to one word
 * per line - measured in the fixture, which is where it was visible. */
const nrow = (label, desc, value, colour) => {
  const r = el('div', 'nrow');
  const top = el('div', 'ntop');
  top.append(el('span', 'xlbl', label));
  const v = el('span', 'xval', value == null ? DASH : String(value));
  if (colour) v.style.color = colour;
  top.append(v);
  r.append(top);
  if (desc) r.append(el('div', 'small muted', desc));
  return r;
};

/* A rolling history per series, drawn as a sparkline. Fixed-length arrays,
 * written in place - no allocation per frame. */
class Trace {
  constructor(n = 120) { this.buf = new Float32Array(n); this.i = 0; this.n = n; this.filled = 0; }
  push(v) {
    this.buf[this.i] = isFinite(v) ? v : 0;
    this.i = (this.i + 1) % this.n;
    if (this.filled < this.n) this.filled++;
  }
  draw(ctx, w, h, colour, max) {
    ctx.clearRect(0, 0, w, h);
    if (this.filled < 2) return;
    const m = max || Math.max(1, ...this.buf);
    ctx.beginPath();
    for (let k = 0; k < this.filled; k++) {
      const idx = (this.i - this.filled + k + this.n * 2) % this.n;
      const x = (k / (this.filled - 1)) * w;
      const y = h - (this.buf[idx] / m) * h;
      k ? ctx.lineTo(x, y) : ctx.moveTo(x, y);
    }
    ctx.strokeStyle = colour;
    ctx.lineWidth = 1.5;
    ctx.stroke();
    ctx.lineTo(w, h); ctx.lineTo(0, h); ctx.closePath();
    ctx.globalAlpha = 0.13; ctx.fillStyle = colour; ctx.fill(); ctx.globalAlpha = 1;
  }
}

export function mount(root, api) {
  const style = el('style');
  style.textContent = `
    .xrow{display:grid;grid-template-columns:minmax(64px,92px) 1fr minmax(74px,120px);
        gap:10px;align-items:center;margin:10px 0}
    .xlbl{font-size:11px;color:${PALETTE.muted};text-transform:uppercase;letter-spacing:.1em}
    .xval{font-variant-numeric:tabular-nums;font-size:13px;text-align:right}
    canvas.spark{width:100%;height:34px;display:block}
    .cs{display:grid;grid-template-columns:64px 1fr 90px;gap:8px;align-items:center;
        font-size:11.5px;margin:5px 0}
    .gone{opacity:.5}
    .nrow{margin:9px 0}
    .ntop{display:flex;justify-content:space-between;align-items:baseline;gap:8px}
    .ntop .xval{font-size:13px}
    .tgrid{display:grid;grid-template-columns:repeat(auto-fit,minmax(230px,1fr));gap:10px;margin:10px 0}
    .tstat{background:rgba(44,42,82,.30);border:1px solid ${PALETTE.line};
           border-radius:8px;padding:9px 11px}
    .tstat .k{font-size:9.5px;letter-spacing:.13em;text-transform:uppercase;
              color:${PALETTE.muted};font-weight:600}
    .tstat .v{font-size:19px;font-variant-numeric:tabular-nums;margin-top:3px;
              color:${PALETTE.text}}
    .tstat .s{font-size:10.5px;color:${PALETTE.muted};margin-top:2px}
    .tbtns{display:flex;gap:8px;flex-wrap:wrap;margin:10px 0 4px}
    .tmsg{font-size:11.5px;margin:6px 0 0;min-height:15px}
    .tframes{display:flex;gap:14px;flex-wrap:wrap;align-items:flex-start}
    .tframe{text-align:center}
    .tframe canvas,.tframe img{width:176px;height:176px;display:block;
      border:1px solid ${PALETTE.line};border-radius:6px;image-rendering:pixelated;
      background:#070b0f}
    .tframe .cap{font-size:10px;color:${PALETTE.muted};margin-top:5px;
      font-variant-numeric:tabular-nums}
    .ttab{width:100%;border-collapse:collapse;font-variant-numeric:tabular-nums}
    .ttab th{text-align:left;font-size:9px;letter-spacing:.13em;text-transform:uppercase;
      color:${PALETTE.muted};font-weight:600;padding:4px 6px;
      border-bottom:1px solid ${PALETTE.line}}
    .ttab td{padding:4px 6px;border-bottom:1px solid rgba(44,42,82,.35);font-size:11.5px}
    .ttab td.n{text-align:right}
  `;
  root.appendChild(style);
  const tCardSlot = el('div');
  root.appendChild(tCardSlot);

  /* ORDER.
   *
   * This panel used to open with PSI, then GPU, memory internals and C-state
   * residency, and put the compute engine below all of it. That is the order
   * the panel was BUILT in, not the order anyone reads it in: the engine is
   * the thing this panel exists for and the only thing on it with controls,
   * and it was three screens down under four cards of kernel counters.
   *
   * The engine goes first, with its buttons. The counters are still here,
   * underneath, and the prose that explains each of them folds away in simple
   * mode - they are context for the engine, not the point of the page. */
  const psiCard = el('div', 'card');
  psiCard.setAttribute('data-detail', 'full');
  psiCard.append(el('h2', null, 'Stall pressure (PSI)'));
  const psiNote = el('p', 'small muted');
  psiNote.textContent = 'Percentage of the last 10 s that tasks spent stalled '
    + 'waiting for a resource. "full" means every runnable task was blocked - '
    + 'that is a freeze you can feel.';
  psiNote.setAttribute('data-detail', 'full');
  psiCard.appendChild(psiNote);
  const psiBody = el('div');
  psiCard.appendChild(psiBody);
  root.appendChild(psiCard);

  const grid = el('div', 'grid');
  root.appendChild(grid);
  grid.setAttribute('data-detail', 'full');

  const gpuCard = el('div', 'card'); gpuCard.append(el('h2', null, 'GPU'));
  const gpuBody = el('div'); gpuCard.appendChild(gpuBody); grid.appendChild(gpuCard);

  const memCard = el('div', 'card'); memCard.append(el('h2', null, 'Memory internals'));
  const memBody = el('div'); memCard.appendChild(memBody); grid.appendChild(memCard);

  const csCard = el('div', 'card'); csCard.append(el('h2', null, 'CPU idle residency'));
  const csBody = el('div'); csCard.appendChild(csBody); grid.appendChild(csCard);

  const naCard = el('div', 'card'); naCard.append(el('h2', null, 'Not available here'));
  const naBody = el('div'); naCard.appendChild(naBody); grid.appendChild(naCard);

  /* --------------------------------------------------------------------
   * T-CORE: the storage-resident compute engine
   * ------------------------------------------------------------------ */
  const tCard = el('div', 'card');
  tCard.append(el('h2', null, 'Storage-resident compute (T-CORE)'));
  const tIntro = el('p', 'small muted');
  tIntro.textContent =
    'An expensive per-pixel field is evaluated ONCE into a quantised volume on '
    + 'the root USB stick, memory-mapped, and held resident. A frame then costs '
    + 'one memcpy and one bytes.translate() per scanline instead of ~5 us of '
    + 'arithmetic per pixel. Disk and build time are spent so that per-frame CPU '
    + 'is not. Not a GPU and not VRAM - the 940MX above is blacklisted and '
    + 'lockdown blocks its module; nothing here touches it.';
  tIntro.setAttribute('data-detail', 'full');
  tCard.appendChild(tIntro);
  const tStats = el('div', 'tgrid');
  tCard.appendChild(tStats);
  const tTables = el('div');
  tCard.appendChild(tTables);
  const tBtns = el('div', 'tbtns');
  tCard.appendChild(tBtns);
  const tMsg = el('div', 'tmsg');
  tCard.appendChild(tMsg);
  const tJob = el('div', 'small muted');
  tCard.appendChild(tJob);
  tCardSlot.appendChild(tCard);

  const fCard = el('div', 'card');
  fCard.append(el('h2', null, 'The same field, rendered both ways'));
  const fNote = el('p', 'small muted');
  fNote.textContent =
    'Both images come from the two code paths the benchmark times, at the same '
    + 'size and the same phase, so the picture and the numbers cannot disagree. '
    + 'The right-hand one animates because the volume stores every phase; the '
    + 'left-hand one is a single frame because computing it took the time shown.';
  fCard.appendChild(fNote);
  const fBody = el('div', 'tframes');
  fCard.appendChild(fBody);
  root.appendChild(fCard);

  const mCard = el('div', 'card');
  mCard.append(el('h2', null, 'What measured out - including where the table loses'));
  const mBody = el('div');
  mCard.appendChild(mBody);
  root.appendChild(mCard);

  /* -- the frame viewer ------------------------------------------------- */
  const computeImg = el('img');
  computeImg.alt = 'field rendered by the compute path';
  const computeCap = el('div', 'cap', 'compute path');
  const cWrap = el('div', 'tframe');
  cWrap.append(computeImg, el('div', 'cap', 'COMPUTE - live math'), computeCap);

  const tableCanvas = el('canvas');
  tableCanvas.width = 160; tableCanvas.height = 160;
  const tableCap = el('div', 'cap', 'table path');
  const tWrap = el('div', 'tframe');
  tWrap.append(tableCanvas, el('div', 'cap', 'TABLE - mapped volume'), tableCap);

  const diffWrap = el('div', 'tframe');
  const diffText = el('div', 'small muted');
  diffText.style.maxWidth = '260px';
  diffText.style.textAlign = 'left';
  diffWrap.appendChild(diffText);

  setKids(fBody, [cWrap, tWrap, diffWrap]);
  diffText.textContent = 'Press "Render both" to produce a frame from each path.';

  let stripImg = null, stripN = 0, stripW = 0, stripH = 0, animTimer = 0, animI = 0;
  function stopAnim() {
    if (animTimer) clearInterval(animTimer);
    animTimer = 0;
  }
  function animTick() {
    if (!stripImg || !stripN) return;
    const ctx = tableCanvas.getContext('2d');
    if (!ctx) return;
    ctx.drawImage(stripImg, 0, animI * stripH, stripW, stripH, 0, 0, stripW, stripH);
    animI = (animI + 1) % stripN;
  }
  function startAnim(url, w, h, n) {
    stopAnim();
    const im = new Image();
    im.onload = () => {
      stripImg = im; stripW = w; stripH = h; stripN = n; animI = 0;
      tableCanvas.width = w; tableCanvas.height = h;
      animTick();
      /* 12 fps is a deliberate throttle, not the engine's limit: the backend
       * measured ~1750 table frames/s. Redrawing a 176 px canvas faster than
       * this would spend more of the operator's CPU on the demo than the
       * engine saves, on a machine with two cores. */
      animTimer = setInterval(animTick, 83);
    };
    im.src = url;
  }

  /* -- actions ---------------------------------------------------------- */
  let inFlight = false;
  const buttons = [];
  function setMsg(text, colour) {
    tMsg.textContent = text || '';
    tMsg.style.color = colour || PALETTE.muted;
  }
  function mkBtn(label, cls, fn) {
    const b = el('button', 'btn' + (cls ? ' ' + cls : ''), label);
    b.onclick = () => { if (!inFlight) fn(b); };
    buttons.push(b);
    tBtns.appendChild(b);
    return b;
  }

  /* api.call resolves to the ENVELOPE. The transport succeeding says nothing
   * about the action succeeding, so result.ok is checked separately and a
   * refusal is rendered as a refusal - inline, never as a window.alert. */
  async function callAction(action, params, label) {
    inFlight = true;
    buttons.forEach((b) => { b.disabled = true; });
    setMsg(label + ' ...', PALETTE.cyan);
    let env = null;
    try {
      env = await api.call('experimental', action, params || {});
    } catch (err) {
      setMsg(label + ' - transport failed: ' + err, PALETTE.bad);
      inFlight = false; buttons.forEach((b) => { b.disabled = false; });
      return null;
    }
    inFlight = false;
    buttons.forEach((b) => { b.disabled = false; });
    if (!env || env.ok !== true) {
      setMsg(label + ' - transport failed: '
             + ((env && env.error) || 'no envelope returned'), PALETTE.bad);
      return null;
    }
    const r = env.result;
    if (!r || r.ok === false) {
      setMsg(label + ' refused: ' + ((r && r.error) || 'no reason given'), PALETTE.bad);
      return null;
    }
    setMsg(label + ' ok' + (r.started ? ' - running in the background' : ''), PALETTE.ok);
    return r;
  }

  mkBtn('Build tables', 'primary', async () => {
    const r = await callAction('tcore_build', {}, 'build');
    if (r) setMsg('build started - this takes minutes and writes ~114 MB to '
                  + '~/.local/share/fpms/tcore', PALETTE.warn);
  });
  mkBtn('Verify', '', () => callAction('tcore_verify', {}, 'verify'));
  mkBtn('Benchmark', '', () => callAction('tcore_bench', {}, 'bench'));
  mkBtn('Measure residency', '', () => callAction('tcore_residency', {}, 'residency'));
  mkBtn('Resident ON', '', async () => {
    const r = await callAction('tcore_resident_on', {}, 'resident on');
    if (r && r.notes && r.notes.length) {
      setMsg('resident: ' + r.mode + ' - ' + r.notes.join(' | '),
             r.mode === 'pinned' ? PALETTE.ok : PALETTE.warn);
    }
    await callAction('tcore_residency', {}, 'residency');
  });
  mkBtn('Resident OFF', '', async () => {
    await callAction('tcore_resident_off', {}, 'resident off');
    await callAction('tcore_residency', {}, 'residency');
  });
  mkBtn('Render both', '', async () => {
    const r = await callAction('tcore_frame', { size: 160, strip: 12 }, 'render');
    if (!r) return;
    computeImg.src = r.compute_png;
    startAnim(r.strip_png, r.w, r.h, r.strip);
    computeCap.textContent = num(r.compute_ms, 1, ' ms') + '  ('
      + num(r.compute_cpu_ms, 1, ' ms CPU') + ')';
    tableCap.textContent = num(r.table_ms, 3, ' ms') + '  ('
      + num(r.table_cpu_ms, 3, ' ms CPU') + ')';
    const a = r.accuracy || {};
    setKids(diffText, [
      el('div', null, 'speedup ' + num(r.speedup_cpu, 0, 'x') + ' on CPU time'),
      el('div', 'muted', big(r.lookups_per_s, 'px/s') + ' served from the mapped volume'),
      el('div', 'muted', 'accuracy cost: max ' + (a.max_abs == null ? DASH : a.max_abs)
        + '/255, rms ' + num(a.rms, 2) + '/255 ('
        + num(a.rms_pct_of_range, 2, '%') + ' of range)'),
      el('div', 'muted', 'phase ' + r.phase + ' of ' + r.phases
        + '; the animation is ' + r.strip + ' stored phases, no arithmetic'),
    ]);
  });

  /* -- drawing ---------------------------------------------------------- */
  function stat(k, v, sub, colour) {
    const d = el('div', 'tstat');
    d.append(el('div', 'k', k));
    const vv = el('div', 'v', v == null ? DASH : String(v));
    if (colour) vv.style.color = colour;
    d.append(vv);
    if (sub) d.append(el('div', 's', sub));
    return d;
  }

  function drawTcore(t) {
    if (!t) {
      setKids(tStats, el('p', 'muted small', 'no T-CORE data in this state frame'));
      return;
    }
    if (!t.built) {
      setKids(tStats, [
        stat('TABLE SET', 'not built', t.lib ? 'engine found at ' + t.lib
                                             : 'engine not found - install it first',
             PALETTE.warn),
      ]);
      setKids(tTables, el('p', 'small muted',
        'Press "Build tables". The build evaluates the field once per phase and '
        + 'writes it to ' + t.dir + '. On this machine it is CPU-bound, not '
        + 'disk-bound: the stick has ~101 GB free and CPython fills a table at a '
        + 'few hundred thousand pixels a second.'));
      setKids(mBody, el('p', 'small muted', 'Build, then benchmark.'));
      return;
    }
    const g = t.geometry || {};
    const b = t.bench;
    const res = t.residency;
    const kids = [];

    kids.push(stat('TABLE SET',
      g.phases + ' x ' + g.sh + ' x ' + g.sw,
      'phases x rows x stored columns, uint8, ' + g.octaves + ' octaves'));
    kids.push(stat('ON DISK', mb(t.disk_bytes),
      t.dir + (t.numpy === false ? '  -  pure Python (no numpy here)' : '')));

    if (res && res.resident_bytes != null) {
      const pct = res.resident_pct;
      kids.push(stat('RESIDENT', mb(res.resident_bytes) + '  ' + num(pct, 0, '%'),
        (res.locked_bytes ? mb(res.locked_bytes) + ' mlocked, rest is ' : 'nothing mlocked - all ')
        + 'warm page cache (evictable)'
        + (res.source === 'cached' ? '  -  measured ' + secs(res.age_s) + ' ago'
                                   : '  -  live from the holder'),
        pct >= 99 ? PALETTE.ok : pct >= 50 ? PALETTE.warn : PALETTE.bad));
    } else {
      kids.push(stat('RESIDENT', DASH,
        'not measured yet - press "Measure residency" (mincore over 27k pages '
        + 'costs ~10 ms, too much for a state() tick)'));
    }

    kids.push(stat('HOLDER',
      t.holder && t.holder.alive ? t.holder.mode + '  (pid ' + t.holder.pid + ')' : 'none',
      t.holder && t.holder.alive
        ? 'mlock dies with the process, so residency has to BE a process'
        : 'without a holder the page cache can be reclaimed at any time',
      t.holder && t.holder.alive
        ? (t.holder.mode === 'pinned' ? PALETTE.ok : PALETTE.warn)
        : PALETTE.muted));

    if (b) {
      kids.push(stat('LOOKUPS / S', big(b.lookups_per_s, 'px/s'),
        'pixels served per second from the mapped volume, '
        + num(b.megapixels, 3) + ' Mpx per frame'));
      const savedMs = b.cpu_s_saved_per_frame == null ? null : b.cpu_s_saved_per_frame * 1000;
      kids.push(stat('CPU SAVED / FRAME', num(savedMs, 1, ' ms'),
        'compute ' + num(b.compute_cpu_ms, 1, ' ms') + '  ->  table '
        + num(b.table_cpu_ms, 3, ' ms') + '   ('
        + num(b.speedup_cpu, 0, 'x') + ')', PALETTE.ok));
      kids.push(stat('JOULES SAVED / FRAME',
        b.joules_saved_per_frame == null ? DASH : num(b.joules_saved_per_frame, 3, ' J'),
        b.energy_available ? 'package RAPL via cortex-helper, baseline-subtracted'
                           : (b.energy_why || 'not measurable here'),
        b.energy_available ? PALETTE.ok : PALETTE.muted));
      const a = b.accuracy || {};
      kids.push(stat('ACCURACY COST',
        (a.max_abs == null ? DASH : 'max ' + a.max_abs + '/255'),
        'rms ' + num(a.rms, 2) + '/255 (' + num(a.rms_pct_of_range, 2, '%')
        + ' of range), ' + num(a.differing_pct, 0, '%') + ' of pixels differ '
        + '- this is what the uint8 field costs', PALETTE.warn));
      const ttff = b.time_to_first_frame || {};
      kids.push(stat('TIME TO FIRST FRAME', secs(ttff.table),
        'vs ' + secs(ttff.compute_equivalent_volume_s)
        + ' to regenerate the volume - this, not raw fps, is what the disk buys'));
    } else {
      kids.push(stat('BENCHMARK', DASH, 'not run yet - press "Benchmark"'));
    }
    setKids(tStats, kids);

    /* the table inventory */
    const tbl = el('table', 'ttab');
    const thead = el('tr');
    ['table', 'geometry', 'type', 'layout', 'size'].forEach((h, i) => {
      const th = el('th', null, h);
      if (i === 4) th.style.textAlign = 'right';
      thead.appendChild(th);
    });
    tbl.appendChild(thead);
    for (const e of (Array.isArray(t.tables) ? t.tables : [])) {
      const tr = el('tr');
      tr.append(el('td', null, e.name),
                el('td', null, (e.dims || []).join(' x ')),
                el('td', null, e.dtype),
                el('td', null, e.layout));
      const sz = el('td', 'n', mb(e.bytes));
      tr.appendChild(sz);
      tbl.appendChild(tr);
    }
    const inv = [tbl];
    if (b && b.cache_state) {
      const n = el('div', 'note');
      n.append(el('b', null, 'warm, not cold: '), document.createTextNode(b.cache_state));
      inv.push(n);
    }
    if (b && b.quiet_machine === false) {
      const n = el('div', 'note');
      n.append(el('b', null, 'machine was busy: '),
        document.createTextNode('load average was ' + num(b.loadavg_before, 2)
          + ' when this was measured. Re-run the benchmark when the machine is '
          + 'quiet before quoting these numbers.'));
      inv.push(n);
    }
    setKids(tTables, inv);

    /* the job line */
    const j = t.job || {};
    if (j.running) {
      tJob.textContent = 'job "' + j.name + '" running for ' + secs(j.elapsed_s) + ' ...';
      tJob.style.color = PALETTE.cyan;
    } else if (j.name && j.ok === false) {
      tJob.textContent = 'last job "' + j.name + '" FAILED: ' + j.error;
      tJob.style.color = PALETTE.bad;
    } else if (j.name) {
      tJob.textContent = 'last job "' + j.name + '" finished ' + secs(j.age_s) + ' ago';
      tJob.style.color = PALETTE.muted;
    } else {
      tJob.textContent = '';
    }
    buttons.forEach((btn) => { btn.disabled = inFlight || !!j.running; });

    drawMicro(b);
  }

  function drawMicro(b) {
    if (!b || !b.micro) {
      setKids(mBody, el('p', 'small muted', 'run the benchmark to fill this in'));
      return;
    }
    const m = b.micro;
    const kids = [];
    const tbl = el('table', 'ttab');
    const hd = el('tr');
    ['measurement', 'live math', 'table', 'ratio'].forEach((h, i) => {
      const th = el('th', null, h);
      if (i) th.style.textAlign = 'right';
      hd.appendChild(th);
    });
    tbl.appendChild(hd);
    const mkrow = (label, live, tab, ratio, good) => {
      const tr = el('tr');
      tr.append(el('td', null, label), el('td', 'n', live), el('td', 'n', tab));
      const r = el('td', 'n', ratio);
      r.style.color = good ? PALETTE.ok : PALETTE.bad;
      tr.appendChild(r);
      tbl.appendChild(tr);
    };
    const s1 = m.scalar || {};
    mkrow('sin(), one value at a time', num(s1.math_ns, 0, ' ns'),
          num(s1.table_ns, 0, ' ns'),
          num(s1.ratio_table_over_math, 2, 'x slower'), false);
    const s2 = m.gradient_table || {};
    mkrow('noise gradient, per corner', num(s2.live_trig_ns, 0, ' ns'),
          num(s2.table_ns, 0, ' ns'), num(s2.speedup, 2, 'x faster'), true);
    const s3 = m.layout || {};
    mkrow('4x4 gather: row-major vs Z-order', num(s3.rowmajor_ns_per_gather, 0, ' ns'),
          num(s3.morton_ns_per_gather, 0, ' ns'), num(s3.speedup, 2, 'x faster'), true);
    const s4 = el('tr');
    s4.append(el('td', null, 'whole frame, ' + num(b.megapixels, 3) + ' Mpx'),
              el('td', 'n', num(b.compute_cpu_ms, 1, ' ms')),
              el('td', 'n', num(b.table_cpu_ms, 3, ' ms')));
    const r4 = el('td', 'n', num(b.speedup_cpu, 0, 'x faster'));
    r4.style.color = PALETTE.ok;
    s4.appendChild(r4);
    tbl.appendChild(s4);
    kids.push(tbl);

    if (s1.verdict) {
      const n = el('div', 'note');
      n.append(el('b', null, 'the classic form of this idea loses here: '),
               document.createTextNode(s1.verdict));
      kids.push(n);
    }
    if (s3.verdict) {
      const n = el('div', 'note');
      n.append(el('b', null, 'Z-order: '), document.createTextNode(s3.verdict));
      kids.push(n);
    }
    const weak = el('div', 'note');
    weak.append(el('b', null, 'where live computation is still better: '),
      document.createTextNode(
        'the table only answers at the sample positions it stored. Zooming, '
        + 'rotating or changing the noise parameters needs a rebuild - minutes, '
        + 'not milliseconds. It holds real RAM to stay resident, and a COLD '
        + 'read off the USB stick (~202 IOPS, queue depth 1) is slower than '
        + 'computing - the win exists only while the set is resident. And the '
        + 'win over a plain in-RAM cache is not speed at all: it is that this '
        + 'cache already exists, is larger than RAM would allow, and survives '
        + 'a reboot.'));
    kids.push(weak);
    setKids(mBody, kids);
  }

  const traces = {};
  const canvases = {};
  for (const k of ['cpu', 'memory', 'io']) {
    const row = el('div', 'xrow');
    row.appendChild(el('div', 'xlbl', k));
    const c = el('canvas', 'spark');
    row.appendChild(c);
    const v = el('div', 'xval', '--');
    row.appendChild(v);
    psiBody.appendChild(row);
    traces[k] = new Trace();
    canvases[k] = { c, v };
  }

  function drawPsi(psi) {
    for (const k of ['cpu', 'memory', 'io']) {
      const d = psi && psi[k];
      const some = d && d.some ? d.some.avg10 : null;
      const full = d && d.full ? d.full.avg10 : null;
      const { c, v } = canvases[k];
      if (some != null) traces[k].push(some);
      const w = c.clientWidth || 300, h = 34;
      if (c.width !== w) { c.width = w; c.height = h; }
      const ctx = c.getContext('2d');
      /* Scale to 25%, not 100%: real PSI values live in single digits, and a
       * 0-100 axis would make every trace a flat line on the floor. */
      traces[k].draw(ctx, w, h,
        some > 20 ? PALETTE.bad : some > 5 ? PALETTE.warn : PALETTE.cyan, 25);
      v.textContent = some == null ? '--'
        : some.toFixed(1) + '%' + (full ? '  full ' + full.toFixed(1) + '%' : '');
      v.style.color = some > 20 ? PALETTE.bad : some > 5 ? PALETTE.warn : PALETTE.text;
    }
  }

  function drawGpu(g) {
    const kids = [];
    if (!g) { setKids(gpuBody, el('p', 'muted small', 'no GPU data')); return; }
    const cur = g.cur_mhz, max = g.max_mhz;
    if (cur != null && max) {
      const row = el('div', 'xrow');
      row.append(el('div', 'xlbl', 'Intel'));
      const track = el('div', 'bar'); const fill = el('i');
      fill.style.width = (100 * cur / max) + '%'; track.appendChild(fill);
      row.append(track, el('div', 'xval', cur + ' / ' + max + ' MHz'));
      kids.push(row);
    }
    if (g.rc6_idle_pct != null) {
      const row = el('div', 'xrow');
      row.append(el('div', 'xlbl', 'RC6 idle'));
      const track = el('div', 'bar'); const fill = el('i');
      fill.style.width = g.rc6_idle_pct + '%';
      fill.style.background = PALETTE.cyan;
      track.appendChild(fill);
      row.append(track, el('div', 'xval', g.rc6_idle_pct.toFixed(0) + '%'));
      kids.push(row);
      kids.push(el('div', 'small muted',
        'time the GPU spent asleep - the honest counterpart to a clock speed'));
    }
    if (g.nvidia) {
      const d = el('div', 'note gone');
      d.append(el('b', null, g.nvidia.name + ' — disabled. '),
        document.createTextNode(g.nvidia.why || ''));
      kids.push(d);
    }
    setKids(gpuBody, kids);
  }

  function drawMem(p) {
    const kids = [];
    const z = p.zram || {};
    if (z.ratio_honest != null) {
      kids.push(el('div', 'small', 'zram ' + (z.algorithm || '')));
      kids.push(nrow('ratio',
        (z.orig_bytes / 1048576).toFixed(1) + ' MB stored in '
        + (z.mem_used_bytes / 1048576).toFixed(1) + ' MB of RAM',
        z.ratio_honest.toFixed(2) + '\u00d7'));
      /* Say which ratio this is. The flattering one divides by the compressed
       * payload and ignores zsmalloc's overhead; when zram is near-empty that
       * overhead dominates and the honest number is legitimately below 1. */
      kids.push(el('div', 'small muted',
        'against RAM actually held, not against the compressed payload'
        + (z.ratio_payload ? ' (that would read ' + z.ratio_payload.toFixed(2) + '×)' : '')));
    }
    /* Array.prototype.push returns the new LENGTH, not the element. The
     * original form here was kids.push(el(...)).append(...), which threw
     * "kids.push(...).append is not a function" on every state frame that had
     * zram data - blanking this card and, because update() aborted there, the
     * two cards after it as well. Found by the fixture harness, which is the
     * only place a thrown update() is visible at all. */
    const m = p.mglru || {};
    kids.push(nrow('MGLRU', 'multi-generational page reclaim', m.enabled || DASH));
    const frag = (p.fragmentation || [])[1] || (p.fragmentation || [])[0];
    if (frag && typeof frag.high_order_frac === 'number') {
      kids.push(nrow('high-order', 'free memory available in blocks of 32+ pages',
        (frag.high_order_frac * 100).toFixed(0) + '%'));
    }
    const th = p.throttle || {};
    if (th.core_throttle_count != null) {
      const n = th.core_throttle_count;
      kids.push(nrow('throttled', 'times a core hit its thermal limit since boot',
        String(n), n > 0 ? PALETTE.warn : PALETTE.ok));
    }
    setKids(memBody, kids);
  }

  function drawCstates(list) {
    /* Array.isArray, not truthy-and-has-length: a STRING has .length, so a
     * malformed state frame carrying a string here passed that test and then
     * threw "list.reduce is not a function" inside update(), taking every
     * card after this one down with it. Caught by the fixture's ?cycle=1
     * mode, which is the only place a thrown update() is visible. */
    if (!Array.isArray(list) || !list.length) {
      setKids(csBody, el('p', 'muted small', 'no cpuidle data'));
      return;
    }
    const total = list.reduce((a, s) => a + (s.time_us || 0), 0) || 1;
    const kids = [el('div', 'small muted',
      'a core in a deep state is cold and cheap - this is what a clock speed does not tell you')];
    for (const s of list) {
      const frac = (s.time_us || 0) / total;
      const row = el('div', 'cs');
      row.appendChild(el('div', null, s.name || '?'));
      const track = el('div', 'bar'); const fill = el('i');
      fill.style.width = (frac * 100) + '%';
      track.appendChild(fill);
      row.appendChild(track);
      row.appendChild(el('div', 'xval', (frac * 100).toFixed(1) + '%'));
      kids.push(row);
    }
    setKids(csBody, kids);
  }

  function drawUnavailable(u) {
    const kids = [];
    for (const [k, why] of Object.entries(u && typeof u === 'object' ? u : {})) {
      const d = el('div', 'note');
      d.append(el('b', null, k + ': '), document.createTextNode(why));
      kids.push(d);
    }
    setKids(naBody, kids.length ? kids : el('p', 'muted small', 'everything is available'));
  }

  function update(state) {
    const p = (state && (state.panels ? state.panels.experimental : state.experimental)) || state;
    if (!p) return;
    drawPsi(p.psi);
    drawGpu(p.gpu);
    drawMem(p);
    drawCstates(p.cstates);
    drawTcore(p.tcore);
    drawUnavailable(p.unavailable);
  }

  return {
    update,
    destroy() {
      /* The strip animation is the only thing here that outlives a state
       * frame. A panel that leaves an interval running keeps redrawing a
       * canvas nobody can see, on a machine with two cores. */
      stopAnim();
      stripImg = null;
      root.replaceChildren();
    },
  };
}

export default { mount, PALETTE };
