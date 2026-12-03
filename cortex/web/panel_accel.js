/*
 * FPMS Cortex - ACCELERATORS panel UI.
 *
 * The units, and what they are actually worth. READ-ONLY, deliberately: every
 * lever here is either a boot-time systemd unit or a bound enforced in code to
 * keep the OOM killer away from ROS, and a button that could defeat one of
 * those bounds does not belong on a dashboard.
 *
 * THREE THINGS THIS PANEL REFUSES TO FLATTER
 * ------------------------------------------
 * 1. The storage CPU is shown with BOTH its latencies. A point query costs
 *    thousands of nanoseconds and is slower than just computing the function;
 *    only batched span queries reach sub-nanosecond. Showing only the good
 *    column would misrepresent the entire architecture, so both are here and
 *    the point column is the muted one.
 *
 * 2. zram is shown by PHYSICAL footprint, not by declared size. The device
 *    advertises 32 GB; it stores compressed pages in real RAM, so what matters
 *    is the bar against mem_limit. A "32 GB" readout next to 11.56 GiB of
 *    installed RAM would be a lie of omission.
 *
 * 3. Turbo shows the clock CEILING, not just an on/off pill. On this machine
 *    turbo read "enabled" for a while with scaling_max_freq still pinned at
 *    base clock, and nothing went faster. `capped_below_silicon` from the
 *    backend is surfaced as an explicit warning row for exactly that trap.
 *
 * A `warm` tier is drawn as a WARNING, not as success. Warm means the kernel
 * is permitted to evict it; measured on this project, a warmed set lost 74% of
 * its throughput under 4 GB of memory pressure while a pinned one lost nothing.
 *
 * CONTRACT
 *   export function mount(root, opts) -> { update(state), destroy() }
 */

const PANEL = 'accel';

const P = {
  bg: '#090a16', panel: '#15132b', line: '#2c2a52',
  accent: '#a97bff', cyan: '#62a8ff', text: '#eaeaf8', muted: '#8d8cba',
  ok: '#4fe8b4', warn: '#ffcf5c', bad: '#ff5c8a',
};

const CSS = `
.facc { --bg:${P.bg}; --panel:${P.panel}; --line:${P.line}; --accent:${P.accent};
        --cyan:${P.cyan}; --fg:${P.text}; --muted:${P.muted}; --ok:${P.ok};
        --warn:${P.warn}; --bad:${P.bad};
        color:var(--fg); font:13px/1.45 ui-monospace,SFMono-Regular,Menlo,monospace;
        display:flex; flex-direction:column; gap:14px; padding:4px 2px 18px; }
.facc h3 { margin:0 0 6px; font-size:11px; letter-spacing:.14em; text-transform:uppercase;
           color:var(--muted); font-weight:600; }
.facc .card { background:var(--panel); border:1px solid var(--line); border-radius:10px;
              padding:12px 14px; }
.facc table { width:100%; border-collapse:collapse; }
.facc th { text-align:left; font-size:10px; letter-spacing:.1em; text-transform:uppercase;
           color:var(--muted); font-weight:600; padding:0 8px 6px 0; }
.facc td { padding:3px 8px 3px 0; vertical-align:baseline; }
.facc td.n { text-align:right; font-variant-numeric:tabular-nums; }
.facc .dim { color:var(--muted); }
.facc .ok { color:var(--ok); } .facc .warn { color:var(--warn); } .facc .bad { color:var(--bad); }
.facc .pill { display:inline-block; padding:1px 7px; border-radius:999px; font-size:11px;
              border:1px solid currentColor; }
.facc .bar { position:relative; height:7px; border-radius:4px; background:#0c0b1c;
             border:1px solid var(--line); overflow:hidden; }
.facc .bar > i { position:absolute; inset:0 auto 0 0; background:var(--accent);
                 border-radius:4px; transition:width .35s ease; }
.facc .bar > i.hot { background:var(--bad); }
.facc .note { margin-top:8px; font-size:11.5px; color:var(--muted); }
.facc .miss { color:var(--bad); }
`;

function h(tag, attrs = {}, kids = []) {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (v === undefined || v === null) continue;
    if (k === 'text') e.textContent = v;
    else if (k === 'html') e.innerHTML = v;
    else e.setAttribute(k, v);
  }
  for (const c of [].concat(kids)) if (c) e.append(c);
  return e;
}

const GiB = 1073741824, MiB = 1048576;
const fmtB = (b) => b == null ? '-' :
  b >= GiB ? (b / GiB).toFixed(2) + ' GiB' : (b / MiB).toFixed(2) + ' MiB';
const fmtN = (n) => n == null ? '-' : n.toLocaleString();

function tierCell(tier) {
  // warm is amber on purpose: it means "the kernel may take this away".
  const cls = tier === 'pinned' ? 'ok' : tier === 'warm' ? 'warn' : 'bad';
  return h('td', {}, [h('span', { class: 'pill ' + cls, text: tier || 'unknown' })]);
}

export function mount(root, opts = {}) {
  if (!document.getElementById('facc-css')) {
    document.head.append(h('style', { id: 'facc-css', text: CSS }));
  }
  const el = h('div', { class: 'facc' });
  root.replaceChildren(el);

  function scpuCard(s) {
    if (!s) return null;
    const rows = (s.functions || []).map((f) => h('tr', {}, [
      h('td', { text: f.name }),
      h('td', { class: 'n dim', text: String(f.dim ?? '-') + 'D' }),
      h('td', { class: 'n', text: fmtN(f.answers) }),
      h('td', { class: 'n dim', text: fmtB(f.bytes) }),
      h('td', { class: 'n dim', text: f.bytes_per_answer != null ? f.bytes_per_answer.toFixed(3) + ' B' : '-' }),
      tierCell(f.tier),
      h('td', { class: 'n dim', text: f.point_ns != null ? f.point_ns.toFixed(0) + ' ns' : '-' }),
      h('td', { class: 'n ok', text: f.batched_ns != null ? f.batched_ns.toFixed(1) + ' ns' : '-' }),
    ]));
    const head = h('tr', {}, ['fn', 'dim', 'answers', 'volume', 'density', 'tier', 'point', 'batched']
      .map((t) => h('th', { text: t })));
    const card = h('div', { class: 'card' }, [
      h('table', {}, [head, ...rows]),
      h('div', {
        class: 'note',
        text: s.apu_bytes
          ? `APU answer volume ${fmtB(s.apu_bytes)} holding ${fmtN(s.apu_answers)} answers. `
            + `${fmtB(s.pinned_bytes)} of memo volume pinned unevictable; `
            + `pin ceiling ${fmtB(s.pin_ceiling)} (a quarter of MemAvailable, enforced in code).`
          : 'APU answer volume not present.',
      }),
      s.running ? null : h('div', { class: 'note miss',
        text: s.note || 'fpms-scpud is not publishing - volumes are unpinned.' }),
      h('div', { class: 'note',
        text: 'point = one query at a time, dominated by call overhead and SLOWER than '
            + 'computing the function. batched = span query, amortised. This is a '
            + 'throughput device; used one answer at a time it loses.' }),
    ]);
    return h('section', {}, [h('h3', { text: 'Storage CPU - answers by addressing, not arithmetic' }), card]);
  }

  function zramCard(z) {
    if (!z || !z.length) return null;
    const rows = z.map((d) => {
      const pct = d.limit ? Math.min(100, 100 * d.physical / d.limit) : 0;
      return h('tr', {}, [
        h('td', { text: d.dev.replace('/dev/', '') }),
        h('td', {}, [h('span', { class: 'pill', text: d.algo || '?' })]),
        h('td', { class: 'n dim', text: fmtB(d.disksize) }),
        h('td', { class: 'n', text: fmtB(d.stored) }),
        h('td', { class: 'n', text: fmtB(d.physical) }),
        h('td', { class: 'n dim', text: fmtB(d.limit) }),
        h('td', { class: 'n', text: d.ratio ? d.ratio.toFixed(2) + 'x' : '-' }),
        h('td', { style: 'width:26%' }, [
          h('div', { class: 'bar' }, [
            h('i', { class: pct > 85 ? 'hot' : '', style: `width:${pct.toFixed(1)}%` }),
          ]),
        ]),
      ]);
    });
    const head = h('tr', {}, ['dev', 'algo', 'declared', 'stored', 'physical', 'ceiling', 'ratio', 'of ceiling']
      .map((t) => h('th', { text: t })));
    return h('section', {}, [
      h('h3', { text: 'Compressed memory - 32 GB declared, bounded in physical RAM' }),
      h('div', { class: 'card' }, [
        h('table', {}, [head, ...rows]),
        h('div', { class: 'note',
          text: 'declared is address space. stored is uncompressed bytes; physical is what it '
              + 'actually costs in RAM. The bar is physical against mem_limit - without those '
              + 'ceilings a 32 GB device on 11.56 GiB of RAM is an OOM machine. Both devices are '
              + 'zstd: measured on real pages 4.65x vs lz4 2.97x, and its extra ~5 us per page-in '
              + 'is ~1000x cheaper than re-reading an evicted file from the root stick.' }),
      ]),
    ]);
  }

  function cpuCard(c, ceil) {
    if (!c) return null;
    const rows = [];
    const turboCls = c.turbo ? 'ok' : 'warn';
    rows.push(h('tr', {}, [h('td', { text: 'turbo' }),
      h('td', {}, [h('span', { class: 'pill ' + turboCls, text: c.turbo ? 'on' : 'off' })]),
      h('td', { class: 'dim', text: `ceiling ${c.ceiling_mhz ?? '-'} MHz of ${c.silicon_max_mhz ?? '-'} MHz silicon` })]));
    if (c.capped_below_silicon) {
      rows.push(h('tr', {}, [h('td', { text: '' }),
        h('td', { colspan: '2', class: 'bad',
          text: 'scaling_max_freq is pinned BELOW the silicon maximum - turbo is enabled but capped.' })]));
    }
    rows.push(h('tr', {}, [h('td', { text: 'thermal' }),
      h('td', { class: (c.temp_c ?? 0) > 88 ? 'bad' : 'ok', text: (c.temp_c ?? '-') + ' C' }),
      h('td', { class: c.throttles ? 'warn' : 'dim', text: `${c.throttles ?? '-'} package throttle events` })]));
    rows.push(h('tr', {}, [h('td', { text: 'policy' }),
      h('td', { class: 'dim', text: c.governor || '-' }),
      h('td', { class: 'dim', text: 'EPP ' + (c.epp || '-') })]));
    if (ceil) {
      const over = ceil.machine_pct > ceil.target_pct;
      rows.push(h('tr', {}, [h('td', { text: 'ceiling' }),
        h('td', { class: ceil.enforced ? 'ok' : 'warn',
                  text: (ceil.fpms_pct ?? '-') + '% fpms' }),
        h('td', { class: over ? 'warn' : 'dim',
                  text: `machine ${ceil.machine_pct ?? '-'}% against a ${ceil.target_pct ?? '-'}% target`
                        + (ceil.verdict ? ` - ${ceil.verdict}` : '') })]));
    }
    return h('section', {}, [
      h('h3', { text: 'CPU' }),
      h('div', { class: 'card' }, [h('table', {}, rows)]),
    ]);
  }

  function storageCard(st) {
    if (!st || !st.devices || !st.devices.length) return null;
    const rows = st.devices.map((d) => {
      const io = d.iops || {};
      // Flat IOPS across queue depth is the signature of a device that cannot
      // overlap commands. Showing all three columns is the point of the table:
      // one number alone would hide it.
      const flat = io.qd1 && io.qd16 && (io.qd16 / io.qd1) < 1.5;
      return h('tr', {}, [
        h('td', {}, [
          h('span', { text: d.dev }),
          d.backs_apu ? h('span', { class: 'pill ok', text: 'APU' }) : null,
        ]),
        h('td', { class: 'dim', text: d.model || '-' }),
        h('td', {}, [h('span', { class: 'pill', text: d.transport })]),
        h('td', { class: d.queue_depth === 1 ? 'n bad' : 'n', text: d.queue_depth ?? '-' }),
        h('td', { class: 'n dim', text: fmtN(io.qd1) }),
        h('td', { class: 'n dim', text: fmtN(io.qd4) }),
        h('td', { class: flat ? 'n bad' : 'n ok', text: fmtN(io.qd16) }),
        h('td', { class: flat ? 'bad' : 'ok',
                  text: flat ? 'does not queue' : (io.qd16 / io.qd1).toFixed(1) + 'x scaling' }),
      ]);
    });
    const head = h('tr', {}, ['dev', 'model', 'transport', 'qdepth', 'QD1', 'QD4', 'QD16', 'scales?']
      .map((t) => h('th', { text: t })));
    return h('section', {}, [
      h('h3', { text: 'Storage tiers - random 4K IOPS, measured' }),
      h('div', { class: 'card' }, [
        !st.apu_on_ssd ? h('div', { class: 'miss',
          text: 'APU volume is NOT on the SSD (' + (st.apu_device || 'unknown')
              + '). That is a ~22x regression - check that /mnt/fpms-fast is mounted.' }) : null,
        h('table', {}, [head, ...rows]),
        h('div', { class: 'note',
          text: 'Measured with random 4K O_DIRECT reads of the real 19 GB APU volume, '
              + 'alternated between devices with caches dropped before every run. The root '
              + 'stick is a Samsung FIT on Bulk-Only Transport - it exposes no UAS interface '
              + 'at all, so its SCSI queue depth is 1 and it can never overlap commands. That '
              + 'is why its IOPS are flat at every depth, and why no scheduler or readahead '
              + 'tuning recovers it. The fix was to move the volume, not to tune the stick.' }),
      ].filter(Boolean)),
    ]);
  }

  function pct(v) { return v == null ? '-' : v.toFixed(1) + '%'; }
  function rate(v) { return v == null ? '-' : (v < 10 ? v.toFixed(1) : Math.round(v).toLocaleString()) + '/s'; }

  function offloadCard(o) {
    if (!o) return null;
    const live = [
      ['~/.cache (Chrome cache, KV cache)', o.cache_on_ssd, o.cache_on_ssd
        ? 'on the SSD (' + (o.cache_device || '?') + ')'
        : 'on the ROOT STICK (' + (o.cache_device || '?') + ') - bind mount not active'],
      ['KV prefix cache', (o.kv_prefixes || 0) > 0,
        o.kv_prefixes == null ? 'no cache dir' : o.kv_prefixes + ' saved prefix(es) - prefill becomes a read'],
      ['LPU resident tables', o.lpu_pinned, o.lpu_pinned
        ? '1.35 GiB pinned, unevictable'
        : 'on demand - 1.35 GiB pin would take RAM from page cache; start fpms-tcore-resident before heavy tcore work'],
    ].map(([k, good, txt]) => h('tr', {}, [
      h('td', { text: k }),
      h('td', {}, [h('span', { class: 'pill ' + (good ? 'ok' : 'warn'), text: good ? 'active' : 'off' })]),
      h('td', { class: 'dim', text: txt }),
    ]));
    const head = h('tr', {}, ['work', 'moved to', 'before', 'after'].map((t) => h('th', { text: t })));
    const rows = (o.measured || []).map((m) => h('tr', { title: m.how }, [
      h('td', { text: m.what }),
      h('td', { class: 'dim', text: m.moved_to }),
      h('td', { class: 'n dim', text: m.before }),
      h('td', { class: 'n ok', text: m.after }),
    ]));
    return h('section', {}, [
      h('h3', { text: 'Where the work runs - off the CPU, off the stick' }),
      h('div', { class: 'card' }, [
        h('table', {}, live),
        h('table', { style: 'margin-top:10px' }, [head, ...rows]),
        h('div', { class: 'note', text: 'Every before/after was measured on this machine (hover a row for how). '
            + 'Nothing here is recomputed live - benchmarking inside a dashboard tick would cost more than it reports.' }),
        // data-keep: these are WARNINGS, not teaching, so they survive the
        // simple-density stylesheet that hides every other .note. A panel that
        // showed only the offloads that worked would flatter the machine.
        h('div', { class: 'note warn', 'data-keep': '', text: 'Tried and NOT offloaded:' }),
        ...(o.not_offloaded || []).map((t) => h('div', { class: 'note', 'data-keep': '', text: '- ' + t })),
      ]),
    ]);
  }

  function gpuCard(g) {
    if (!g) return null;
    const busy = g.render_busy_pct;
    const rows = [
      h('tr', {}, [h('td', { text: 'iGPU ' + g.card }),
        // Below the floor means the GPU is power-gated (RC6) between frames and
        // reports its parked frequency - not that the floor failed.
        h('td', { class: 'n', text: (g.act_mhz != null && g.min_mhz != null && g.act_mhz < g.min_mhz)
          ? 'parked (idle)' : (g.act_mhz ?? '-') + ' MHz' }),
        h('td', { class: 'dim', text: `floor ${g.min_mhz ?? '-'} / max ${g.max_mhz ?? '-'} MHz (hardware min ${g.rpn_mhz ?? '-'})` })]),
      h('tr', {}, [h('td', { text: 'floor' }),
        h('td', {}, [h('span', { class: 'pill ' + (g.floor_on ? 'ok' : 'warn'), text: g.floor_on ? 'raised' : 'off' })]),
        h('td', { class: 'dim', text: g.floor_on
          ? 'fpms-gpu-floor: 650 MHz halved render-busy time for +0.3-0.6 W'
          : 'at hardware minimum - i915 will not up-clock until nearly saturated' })]),
      h('tr', {}, [h('td', { text: 'render busy' }),
        h('td', { class: 'n', text: pct(busy) }),
        h('td', { style: 'width:45%' }, [h('div', { class: 'bar' }, [
          h('i', { class: (busy || 0) > 85 ? 'hot' : '', style: `width:${Math.min(100, busy || 0).toFixed(1)}%` })])])]),
    ];
    return h('section', {}, [
      h('h3', { text: 'GPU - Intel HD 620' }),
      h('div', { class: 'card' }, [
        h('table', {}, rows),
        h('div', { class: 'note', text: `Busy counts ${g.clients ?? 0} readable i915 client(s) - Chrome's GPU process. `
            + 'Xorg runs as root and is not included. 1050 MHz was tested and rejected: +3.5 W, package at 14.9 W '
            + 'of a shared 15 W limit, no further gain - that power comes out of the CPU.' }),
      ]),
    ]);
  }

  function memoryCard(m) {
    if (!m) return null;
    const vcls = m.verdict === 'thrashing' ? 'bad' : m.verdict === 'pressure' ? 'warn' : 'ok';
    const rows = [
      h('tr', {}, [h('td', { text: 'RAM' }),
        h('td', { class: 'n', text: fmtB(m.available) + ' available' }),
        h('td', { class: 'dim', text: `${fmtB(m.page_cache)} page cache - the layer between every app and the stick` })]),
      h('tr', {}, [h('td', { text: 'thrash' }),
        h('td', {}, [h('span', { class: 'pill ' + vcls, text: m.verdict || 'sampling' })]),
        h('td', { class: 'dim', text: `file refaults ${rate(m.file_refault_s)}  swap in ${rate(m.swapin_s)} / out ${rate(m.swapout_s)}` })]),
    ];
    return h('section', {}, [
      h('h3', { text: 'Memory pressure' }),
      h('div', { class: 'card' }, [
        h('table', {}, rows),
        h('div', { class: 'note', text: 'File refaults are program files the kernel dropped and had to read back from the '
            + 'USB stick. A 3 GiB session ceiling drove them to 1,439/s with 6.7 GiB free; healthy here is under ~10/s. '
            + 'Free RAM on this machine is page cache doing a job.' }),
      ]),
    ]);
  }

  function render(st) {
    if (!st) {
      el.replaceChildren(h('div', { class: 'card miss', text: 'accel panel has no data yet' }));
      return;
    }
    el.replaceChildren(...[
      offloadCard(st.offload),
      gpuCard(st.gpu),
      memoryCard(st.memory),
      scpuCard(st.scpu),
      storageCard(st.storage),
      zramCard(st.zram),
      cpuCard(st.cpu, st.ceiling),
    ].filter(Boolean));
  }

  render(((opts.state || {}).panels || {})[PANEL]);

  return {
    update(full) { render(((full || {}).panels || {})[PANEL]); },
    destroy() { root.replaceChildren(); },
  };
}
