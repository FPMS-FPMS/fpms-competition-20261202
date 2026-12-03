/* panel_motion - MOTION panel for FPMS Cortex.
 *
 * The accelerometer this machine always had and never used. Two things this
 * panel is careful about:
 *
 * 1. It never renders numbers when fpms-motiond is not publishing. A cold
 *    accel_3d returns exactly (0, 0, 1 g) - "level and still" - which is the
 *    most dangerous wrong answer a motion sensor can give. Absent data is
 *    shown as absent.
 *
 * 2. Thresholds are drawn against the MEASURED noise floor (0.047 m/s^2,
 *    3 sd of 251 samples at rest), not against zero. A bar that fills up from
 *    zero would look alarming while the machine sits still on a desk.
 *
 * mount(root, opts) -> { update(state), destroy() }
 */
const PANEL = 'motion';

const CSS = `
.fmot .card{background:var(--card,#151821);border:1px solid var(--line,#232838);
  border-radius:10px;padding:12px 14px;margin:0 0 12px}
.fmot h3{font:600 12px/1.4 system-ui;letter-spacing:.08em;text-transform:uppercase;
  color:var(--dim,#8b93a7);margin:0 0 8px}
.fmot .big{font:600 26px/1.1 ui-monospace,monospace;margin:2px 0}
.fmot .grid{display:grid;grid-template-columns:repeat(3,1fr);gap:10px}
.fmot .k{font:500 11px/1.4 system-ui;color:var(--dim,#8b93a7);text-transform:uppercase;
  letter-spacing:.06em}
.fmot .n{font:500 14px/1.4 ui-monospace,monospace}
.fmot .ok{color:var(--ok,#4ade80)} .fmot .warn{color:var(--warn,#fbbf24)}
.fmot .bad{color:var(--bad,#f87171)} .fmot .dim{color:var(--dim,#8b93a7)}
.fmot .bar{position:relative;height:9px;border-radius:5px;background:var(--line,#232838);
  overflow:hidden;margin-top:6px}
.fmot .bar i{position:absolute;inset:0 auto 0 0;background:var(--ok,#4ade80)}
.fmot .bar i.hot{background:var(--bad,#f87171)}
.fmot .bar u{position:absolute;top:-2px;bottom:-2px;width:2px;background:var(--dim,#8b93a7)}
.fmot .note{font:400 11px/1.5 system-ui;color:var(--dim,#8b93a7);margin-top:8px}
.fmot .miss{font:500 12px/1.5 system-ui;color:var(--warn,#fbbf24);
  background:rgba(251,191,36,.08);border:1px solid rgba(251,191,36,.25);
  border-radius:8px;padding:9px 11px}
.fmot .lvl{display:flex;align-items:center;gap:10px}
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
const f = (v, d = 4) => (v == null ? '-' : Number(v).toFixed(d));

export function mount(root, opts = {}) {
  const style = h('style', { text: CSS });
  const el = h('div', { class: 'fmot' });
  root.replaceChildren(style, el);

  function render(st) {
    if (!st) {
      el.replaceChildren(h('div', { class: 'card miss', text: 'motion panel has no data yet' }));
      return;
    }
    if (!st.present) {
      el.replaceChildren(h('div', { class: 'card miss',
        text: 'No accel_3d device on this machine.' }));
      return;
    }
    if (!st.running) {
      el.replaceChildren(h('div', { class: 'card' }, [
        h('h3', { text: 'Motion' }),
        h('div', { class: 'miss', text: st.note || 'fpms-motiond is not publishing.' }),
      ]));
      return;
    }

    // Scale the bar so the measured noise floor is a visible tick, not zero.
    const thr = st.threshold_ms2 || 0.15;
    const nf = st.noise_floor_ms2 || 0.047;
    const span = Math.max(thr * 2, (st.peak_ms2 || 0) * 1.2, 0.2);
    const pk = Math.min(100, 100 * (st.peak_ms2 || 0) / span);
    const nfPos = Math.min(100, 100 * nf / span);
    const thrPos = Math.min(100, 100 * thr / span);

    const orient = h('div', { class: 'card' }, [
      h('h3', { text: 'Orientation' }),
      h('div', { class: 'grid' }, [
        h('div', {}, [h('div', { class: 'k', text: 'pitch' }),
          h('div', { class: 'big', text: (st.pitch_deg >= 0 ? '+' : '') + f(st.pitch_deg, 1) + '°' })]),
        h('div', {}, [h('div', { class: 'k', text: 'roll' }),
          h('div', { class: 'big', text: (st.roll_deg >= 0 ? '+' : '') + f(st.roll_deg, 1) + '°' })]),
        h('div', {}, [h('div', { class: 'k', text: '|a|' }),
          h('div', { class: 'big', text: f(st.magnitude, 3) }),
          h('div', { class: 'k', text: 'm/s²' })]),
      ]),
      h('div', { class: 'note',
        text: `x ${f(st.x, 3)}   y ${f(st.y, 3)}   z ${f(st.z, 3)}  m/s² · `
            + `1 g reference ${f(st.g_ref, 3)} measured from this device `
            + `(${st.scale_error_pct >= 0 ? '+' : ''}${f(st.scale_error_pct, 2)}% off `
            + `textbook 9.80665, corrected so resting does not read as motion)` }),
    ]);

    const motion = h('div', { class: 'card' }, [
      h('h3', { text: `Motion · ${st.window_s}s window @ ${st.hz} Hz` }),
      h('div', { class: 'lvl' }, [
        h('div', { class: st.moving ? 'big bad' : 'big ok',
                   text: st.moving ? 'MOVING' : 'still' }),
        h('div', { class: 'dim n', text: `peak ${f(st.peak_ms2)}  rms ${f(st.rms_ms2)} m/s²` }),
      ]),
      h('div', { class: 'bar' }, [
        h('i', { class: (st.peak_ms2 || 0) > thr ? 'hot' : '', style: `width:${pk.toFixed(1)}%` }),
        h('u', { style: `left:${nfPos.toFixed(1)}%`, title: 'measured noise floor' }),
        h('u', { style: `left:${thrPos.toFixed(1)}%`, title: 'bump threshold' }),
      ]),
      h('div', { class: 'note',
        text: `Ticks are the measured noise floor (${f(nf, 3)} m/s², 3 sd of 251 `
            + `samples at rest) and the bump threshold (${f(thr, 2)}, about 10 sd). `
            + `The threshold was picked from that measurement, not by eye.` }),
      h('div', { class: 'note',
        text: `bumps since daemon start: ${st.bumps ?? 0}`
            + (st.last_bump ? ` · last ${Math.round(Date.now() / 1000 - st.last_bump)}s ago` : '') }),
    ]);

    el.replaceChildren(orient, motion);
  }

  render(((opts.state || {}).panels || {})[PANEL]);
  return {
    update(full) { render(((full || {}).panels || {})[PANEL]); },
    destroy() { root.replaceChildren(); },
  };
}
