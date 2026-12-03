/* panel_hardware - HARDWARE panel: every switch fpms-hw exposes.
 *
 * The backend (panel_hardware.py) runs /usr/local/bin/fpms-hw and nothing
 * else; this file is the operator's side of that one program. The registry
 * comes from fpms-hw itself, so a control added there appears here without
 * an edit, grouped under its `part`.
 *
 * Light on purpose: this is a 2-core laptop that throttles. No animation
 * loops and no timers - the panel repaints only when the SSE frame carries a
 * changed hardware state, and a slider applies on release, not per tick.
 *
 * A control the operator is touching (dragging, awaiting a reply, or holding
 * an open risky-confirm) is never overwritten by an incoming frame; the reply
 * to their own change is what updates it.
 *
 * mount(root, api) -> { update(state), destroy() }
 */
const PANEL = 'hardware';

const PART_ORDER = ['CPU', 'Intel GPU', 'NVIDIA GPU', 'Display', 'Wireless', 'Audio',
  'Power', 'Firmware', 'USB devices', 'Input and sensors'];
const PRESETS = [['cool', 'Cool'], ['balanced', 'Balanced'],
  ['performance', 'Performance'], ['battery', 'Battery']];

const CSS = `
.fhw{display:grid;gap:12px;grid-template-columns:repeat(auto-fill,minmax(380px,1fr));align-items:start}
.fhw .wide{grid-column:1/-1}
/* .tag sets display, which beats the UA's [hidden] rule - so say it explicitly */
.fhw [hidden]{display:none!important}
.fhw .card h2{display:flex;align-items:center;gap:8px}
.fhw .row{display:flex;gap:8px;flex-wrap:wrap;align-items:center}
.fhw .tag{display:inline-block;font-size:9.5px;letter-spacing:.06em;line-height:1.6;
  padding:0 7px;border-radius:999px;border:1px solid var(--line);color:var(--muted);
  text-transform:none;font-weight:500}
.fhw .tag.ok{color:var(--ok);border-color:rgba(79,232,180,.45)}
.fhw .tag.warn{color:var(--warn);border-color:rgba(255,207,92,.45)}
.fhw .tag.bad{color:var(--bad);border-color:rgba(255,92,138,.45)}
.fhw .tag.acc{color:var(--accent2);border-color:rgba(98,168,255,.45)}
.fhw .ctl{padding:9px 0;border-bottom:1px solid rgba(44,42,82,.55)}
.fhw .ctl:last-child{border-bottom:0;padding-bottom:2px}
.fhw .top{display:flex;justify-content:space-between;gap:12px;align-items:center}
.fhw .lbl{min-width:0}
.fhw .lbl b{font-size:12.5px;font-weight:500;display:block}
.fhw .lbl code{font:10.5px ui-monospace,monospace;color:var(--muted)}
.fhw .wid{display:flex;align-items:center;gap:8px;flex-shrink:0}
.fhw .hwnote{font-size:10.5px;line-height:1.45;color:var(--muted);margin-top:3px}
.fhw .msg{font-size:11px;line-height:1.45;margin-top:4px;word-break:break-word}
.fhw .msg.bad{color:var(--bad)} .fhw .msg.ok{color:var(--ok)} .fhw .msg.dim{color:var(--muted)}
.fhw .keep{display:flex;align-items:center;gap:4px;font-size:10px;color:var(--muted);
  white-space:nowrap;cursor:pointer;margin-top:4px}
.fhw .keep input{margin:0;accent-color:var(--accent)}
.fhw .keep.dis{opacity:.5;cursor:not-allowed}
.fhw .sw{appearance:none;position:relative;width:38px;height:20px;border-radius:10px;
  border:1px solid var(--line);background:rgba(44,42,82,.6);cursor:pointer;padding:0;flex-shrink:0}
.fhw .sw::after{content:"";position:absolute;top:2px;left:2px;width:14px;height:14px;
  border-radius:50%;background:var(--muted);transition:transform var(--t-fast,150ms) ease}
.fhw .sw[aria-checked="true"]{background:rgba(169,123,255,.35);border-color:var(--accent)}
.fhw .sw[aria-checked="true"]::after{transform:translateX(18px);background:var(--text)}
.fhw .swv{font-size:11px;color:var(--muted);min-width:22px;font-variant-numeric:tabular-nums}
.fhw .seg{display:inline-flex;border:1px solid var(--line);border-radius:7px;overflow:hidden}
.fhw .seg button{appearance:none;border:0;border-right:1px solid var(--line);background:transparent;
  color:var(--muted);font:inherit;font-size:11px;padding:4px 9px;cursor:pointer}
.fhw .seg button:last-child{border-right:0}
.fhw .seg button:hover:not(:disabled){color:var(--text)}
.fhw .seg button.on{background:rgba(169,123,255,.16);color:var(--accent)}
.fhw select{font:inherit;font-size:11.5px;color:var(--text);background:#110f24;
  border:1px solid var(--line);border-radius:6px;padding:4px 6px}
.fhw .sl{display:flex;align-items:center;gap:8px;margin-top:6px}
.fhw .sl input{flex:1}
.fhw .slv{font-size:12px;min-width:74px;text-align:right;font-variant-numeric:tabular-nums}
.fhw .confirm{margin-top:6px;border-left:2px solid var(--warn);background:rgba(255,207,92,.07);
  padding:6px 10px;border-radius:0 6px 6px 0;font-size:11.5px}
.fhw .confirm b{color:var(--warn)}
.fhw .confirm .row{margin-top:6px}
.fhw .btn.sm{padding:4px 10px;font-size:11px}
.fhw .btn.on{border-color:var(--accent);color:var(--accent);background:rgba(169,123,255,.12)}
.fhw .kv{display:grid;grid-template-columns:minmax(160px,auto) 1fr;gap:4px 14px;font-size:11.5px}
.fhw .kv b{font-weight:500}
.fhw .kv span{color:var(--muted)}
.fhw .sess{display:grid;grid-template-columns:repeat(auto-fit,minmax(260px,1fr));gap:10px 22px}
`;

function h(tag, attrs = {}, kids = []) {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (v == null) continue;
    if (k === 'text') e.textContent = v;
    else if (k === 'class') e.className = v;
    else e.setAttribute(k, v);
  }
  for (const c of [].concat(kids)) if (c != null && c !== false) e.append(c);
  return e;
}

function isToggle(spec) {
  const o = (spec && spec.options) || [];
  return o.length === 2 && o.includes('on') && o.includes('off');
}
function useSegments(spec) {
  const o = spec.options || [];
  return o.length <= 3 || o.join('').length <= 26;
}
function pct(s) {
  const m = /(\d+)\s*%/.exec(String(s || ''));
  return m ? Number(m[1]) : null;
}

export function mount(root, api = {}) {
  const style = h('style', { text: CSS });
  const el = h('div', { class: 'fhw' });
  root.replaceChildren(style, el);

  let structSig = null;     // control names + parts: rebuild when this changes
  let valueSig = null;      // everything else: patch when this changes
  let last = null;          // last hardware state
  const ctls = new Map();   // name -> row controller

  /* ---------------------------------------------------------- header card */
  const sudoTag = h('span', { class: 'tag' });
  const ageTag = h('span', { class: 'tag' });
  const headErr = h('div', { class: 'msg bad' });
  const presetBtns = new Map();
  const presetKeep = h('input', { type: 'checkbox' });
  const presetMsg = h('div', { class: 'msg dim' });
  const presetRow = h('div', { class: 'row' });
  for (const [key, label] of PRESETS) {
    const b = h('button', { class: 'btn sm', type: 'button', text: label });
    b.onclick = () => runPreset(key, label);
    presetBtns.set(key, b);
    presetRow.append(b);
  }
  presetRow.append(h('label', { class: 'keep', style: 'margin:0 0 0 6px' },
    [presetKeep, 'keep after reboot']));
  const headCard = h('div', { class: 'card wide' }, [
    h('h2', {}, ['Hardware', sudoTag, ageTag]),
    presetRow, presetMsg, headErr,
    h('div', { class: 'note', style: 'margin-top:8px', text:
      'Everything here runs fpms-hw, the same command as in a terminal. Root changes go '
      + 'through its passwordless sudo rule for fpms-hwctl only, which re-checks every name '
      + 'and value. "keep after reboot" writes /etc/fpms/hw.conf, applied at boot by '
      + 'fpms-hw-restore; risky controls are never re-applied at boot, so they cannot be kept. '
      + 'A preset changes several controls at once - hover a button to see which.' }),
  ]);

  /* --------------------------------------------------------- session card */
  function sessSlider(label, cmd, muteCmd, unmuteCmd) {
    const input = h('input', { type: 'range', min: '0', max: '100', step: '1', value: '0',
      'aria-label': label });
    const val = h('span', { class: 'slv', text: '--' });
    const mute = h('button', { class: 'btn sm', type: 'button', text: 'mute' });
    const msg = h('div', { class: 'msg' });
    const s = { key: cmd, input, val, mute, msg, dragging: false, busy: false, muted: false };
    input.addEventListener('pointerdown', () => { s.dragging = true; });
    input.addEventListener('input', () => { val.textContent = input.value + '%'; });
    input.addEventListener('change', async () => {
      s.dragging = false;
      await sessionCall(s, { cmd, value: Number(input.value) });
    });
    mute.onclick = () => sessionCall(s, { cmd: s.muted ? unmuteCmd : muteCmd });
    s.node = h('div', {}, [
      h('div', { class: 'top' }, [h('div', { class: 'lbl' }, [h('b', { text: label })])]),
      h('div', { class: 'sl' }, [input, val, mute]), msg]);
    return s;
  }
  async function sessionCall(s, params) {
    s.busy = true; s.input.disabled = true; s.mute.disabled = true;
    s.msg.className = 'msg dim'; s.msg.textContent = 'applying…';
    try {
      const r = await api.call(PANEL, 'session', params);
      s.msg.className = 'msg ok';
      s.msg.textContent = (r && r.output) || 'done';
      if (r && r.value != null && last) {
        last = { ...last, session: { ...(last.session || {}), [s.key]: r.value } };
      }
    } catch (e) {
      s.msg.className = 'msg bad';
      s.msg.textContent = e.message;
    }
    s.busy = false; s.input.disabled = false; s.mute.disabled = false;
    if (last) patchSession(last.session || {}, true);
    valueSig = null;
  }
  const vol = sessSlider('Speaker volume', 'volume', 'mute', 'unmute');
  const mic = sessSlider('Microphone', 'mic', 'mic-mute', 'mic-unmute');
  const dispVal = h('div', { class: 'slv', style: 'text-align:left;margin-top:8px', text: '--' });
  const sessCard = h('div', { class: 'card wide' }, [
    h('h2', { text: 'Your session' }),
    h('div', { class: 'sess' }, [vol.node, mic.node,
      h('div', {}, [h('div', { class: 'lbl' }, [h('b', { text: 'Display' })]), dispVal])]),
  ]);

  function patchSession(sess, force) {
    for (const [s, key] of [[vol, 'volume'], [mic, 'mic']]) {
      if (s.dragging || (s.busy && !force)) continue;
      const raw = sess[key];
      const p = pct(raw);
      s.muted = /muted/i.test(String(raw || ''));
      if (p != null) s.input.value = String(Math.min(100, p));
      s.val.textContent = raw == null ? '--' : (p != null ? p + '%' : String(raw));
      s.mute.textContent = s.muted ? 'unmute' : 'mute';
      s.mute.classList.toggle('on', s.muted);
    }
    dispVal.textContent = sess.display || '--';
  }

  /* ----------------------------------------------------------- not-ctl card */
  const ncBody = h('div', { class: 'kv' });
  const ncCard = h('div', { class: 'card wide' }, [
    h('h2', { text: 'Not controllable on this hardware' }), ncBody]);

  /* ------------------------------------------------------------ controls */
  function buildControl(c) {
    const spec = c.spec || {};
    const risky = !!c.risky;
    const msg = h('div', { class: 'msg' });
    const confirmBox = h('div', { class: 'confirm', hidden: '' });
    const keepBox = h('input', { type: 'checkbox' });
    const keep = h('label', { class: 'keep' + (risky ? ' dis' : ''),
      title: risky ? 'risky controls are never re-applied at boot' : 'write it to /etc/fpms/hw.conf' },
      [keepBox, 'keep after reboot']);
    if (risky) keepBox.disabled = true;
    const savedTag = h('span', { class: 'tag acc', text: 'saved', hidden: '' });
    const valTag = h('span', { class: 'tag', hidden: '' });
    const row = {
      c, busy: false, dragging: false, confirming: false,
      set: null, // (value) -> reflect a value in the widget
    };
    const wid = h('div', { class: 'wid' });
    let below = null;

    async function send(value, iKnow) {
      row.busy = true; setDisabled(true);
      msg.className = 'msg dim'; msg.textContent = 'applying ' + value + '…';
      try {
        const r = await api.call(PANEL, 'set', { name: c.name, value: String(value),
          save: keepBox.checked && !risky, i_know: !!iKnow });
        row.current = r && r.value != null ? r.value : String(value);
        msg.className = 'msg ok';
        msg.textContent = 'applied: ' + row.current
          + (keepBox.checked && !risky ? ' (kept after reboot)' : '');
      } catch (e) {
        msg.className = 'msg bad';
        msg.textContent = e.message;
        if (e.result && e.result.value != null) row.current = e.result.value;
      }
      row.busy = false; setDisabled(false);
      row.set(row.current);
      valueSig = null;           // the next frame re-patches from the fresh state
    }

    function change(value) {
      if (String(value) === String(row.current)) return;
      if (!risky) { send(value, false); return; }
      row.confirming = true;
      confirmBox.replaceChildren(
        h('div', {}, [h('b', { text: 'Risky: ' }), c.risky]),
        h('div', { class: 'row' }, [
          (() => { const b = h('button', { class: 'btn sm danger', type: 'button',
            text: 'Set ' + c.name + ' to ' + value + ' anyway' });
          b.onclick = () => { row.confirming = false; confirmBox.hidden = true; send(value, true); };
          return b; })(),
          (() => { const b = h('button', { class: 'btn sm', type: 'button', text: 'Cancel' });
          b.onclick = () => { row.confirming = false; confirmBox.hidden = true;
            row.set(row.current); msg.textContent = ''; };
          return b; })(),
        ]));
      confirmBox.hidden = false;
    }

    let inputs = [];
    function setDisabled(d) { for (const i of inputs) i.disabled = d; keepBox.disabled = d || risky; }

    if (spec.type === 'choice' && isToggle(spec)) {
      const sw = h('button', { class: 'sw', type: 'button', role: 'switch',
        'aria-checked': 'false', 'aria-label': c.desc });
      const swv = h('span', { class: 'swv', text: '--' });
      sw.onclick = () => {
        const next = sw.getAttribute('aria-checked') === 'true' ? 'off' : 'on';
        row.set(next); change(next);
      };
      row.set = (v) => { sw.setAttribute('aria-checked', String(v === 'on'));
        swv.textContent = v == null ? '?' : v; };
      inputs = [sw];
      wid.append(swv, sw);
    } else if (spec.type === 'choice' && useSegments(spec)) {
      const seg = h('div', { class: 'seg', role: 'group', 'aria-label': c.desc });
      const btns = spec.options.map((o) => {
        const b = h('button', { type: 'button', text: o });
        b.onclick = () => { row.set(o); change(o); };
        seg.append(b);
        return b;
      });
      row.set = (v) => { btns.forEach((b, i) => b.classList.toggle('on', spec.options[i] === v)); };
      inputs = btns;
      wid.append(seg);
    } else if (spec.type === 'choice') {
      const sel = h('select', { 'aria-label': c.desc });
      for (const o of spec.options) sel.append(h('option', { value: o, text: o }));
      const unknown = h('option', { value: '', text: '?', disabled: '' });
      sel.append(unknown);
      sel.onchange = () => change(sel.value);
      row.set = (v) => { sel.value = spec.options.includes(v) ? v : ''; };
      inputs = [sel];
      wid.append(sel);
    } else if (spec.type === 'int') {
      const unit = spec.unit ? ' ' + spec.unit : '';
      const input = h('input', { type: 'range', min: String(spec.min), max: String(spec.max),
        step: '1', value: String(spec.min), 'aria-label': c.desc });
      const val = h('span', { class: 'slv', text: '--' });
      input.addEventListener('pointerdown', () => { row.dragging = true; });
      input.addEventListener('input', () => { val.textContent = input.value + unit; });
      input.addEventListener('change', () => { row.dragging = false; change(input.value); });
      row.set = (v) => {
        const n = Number(v);
        if (v == null || !Number.isFinite(n)) { val.textContent = '?'; return; }
        input.value = String(Math.max(spec.min, Math.min(spec.max, Math.round(n))));
        val.textContent = v + unit;
      };
      inputs = [input];
      below = h('div', { class: 'sl' }, [input, val]);
    }

    row.patchTags = (value, saved) => {
      const out = spec.type === 'int' && value != null && Number.isFinite(Number(value))
        && (Number(value) < spec.min || Number(value) > spec.max);
      valTag.hidden = !(value == null || out);
      valTag.className = 'tag warn';
      valTag.textContent = value == null ? 'unavailable'
        : 'reads ' + value + ', outside ' + spec.min + '-' + spec.max;
      const isSaved = Object.prototype.hasOwnProperty.call(saved, c.name);
      savedTag.hidden = !isSaved;
      if (isSaved) savedTag.title = 'applied at boot: ' + saved[c.name];
      if (!row.busy) keepBox.checked = isSaved;
    };

    keepBox.addEventListener('change', async () => {
      if (risky) return;
      if (keepBox.checked) {
        if (row.current == null) { keepBox.checked = false; return; }
        send(row.current, false);
      } else {
        row.busy = true; setDisabled(true);
        msg.className = 'msg dim'; msg.textContent = 'un-saving…';
        try {
          const r = await api.call(PANEL, 'unsave', { name: c.name });
          msg.className = 'msg ok'; msg.textContent = (r && r.output) || 'no longer kept';
        } catch (e) { msg.className = 'msg bad'; msg.textContent = e.message; keepBox.checked = true; }
        row.busy = false; setDisabled(false);
        valueSig = null;
      }
    });

    const badges = [savedTag, valTag];
    if (risky) badges.push(h('span', { class: 'tag warn', text: 'risky', title: c.risky }));
    row.node = h('div', { class: 'ctl' }, [
      h('div', { class: 'top' }, [
        h('div', { class: 'lbl' }, [h('b', { text: c.desc }),
          h('div', { class: 'row', style: 'gap:6px' }, [h('code', { text: c.name }), ...badges])]),
        wid,
      ]),
      below,
      c.note ? h('div', { class: 'hwnote', text: c.note }) : null,
      keep, confirmBox, msg,
    ]);
    return row;
  }

  function findCtl(st, name) {
    return (st.controls || []).find((x) => x.name === name) || null;
  }

  function patchControl(row, c, saved, force) {
    if (!c) return;
    if (!force && (row.busy || row.dragging || row.confirming)) return;
    row.current = c.value;
    row.set(c.value);
    row.patchTags(c.value, saved);
  }

  function build(st) {
    ctls.clear();
    const groups = new Map();
    for (const c of st.controls || []) {
      if (!groups.has(c.part)) groups.set(c.part, []);
      groups.get(c.part).push(c);
    }
    const parts = PART_ORDER.filter((p) => groups.has(p))
      .concat([...groups.keys()].filter((p) => !PART_ORDER.includes(p)));
    const cards = parts.map((part) => {
      const rows = groups.get(part).map((c) => { const r = buildControl(c); ctls.set(c.name, r); return r.node; });
      return h('div', { class: 'card', 'data-part': part }, [h('h2', { text: part }), ...rows]);
    });
    el.replaceChildren(headCard, sessCard, ...cards, ncCard);
  }

  function presetMatches(st, key) {
    const p = (st.presets || {})[key];
    if (!p) return false;
    return Object.entries(p).every(([n, v]) => {
      const c = findCtl(st, n);
      return c && String(c.value) === String(v);
    });
  }

  async function runPreset(key, label) {
    for (const b of presetBtns.values()) b.disabled = true;
    presetMsg.className = 'msg dim'; presetMsg.textContent = 'applying ' + label + '…';
    try {
      const r = await api.call(PANEL, 'preset', { name: key, save: presetKeep.checked });
      presetMsg.className = 'msg ok';
      presetMsg.textContent = label + ' applied' + (presetKeep.checked ? ' and kept after reboot' : '')
        + (r && r.output ? ': ' + r.output.replace(/\n/g, ', ') : '');
    } catch (e) {
      presetMsg.className = 'msg bad';
      presetMsg.textContent = label + ': ' + e.message;
    }
    for (const b of presetBtns.values()) b.disabled = false;
  }

  function update(full) {
    const st = ((full || {}).panels || {})[PANEL];
    if (!st) return;
    const sSig = (st.controls || []).map((c) => c.part + '/' + c.name + '/' + JSON.stringify(c.spec)).join('|');
    const { age_s: _a, ...rest } = st;
    const vSig = JSON.stringify(rest);
    if (sSig === structSig && vSig === valueSig) return;
    last = st;
    if (sSig !== structSig) { build(st); structSig = sSig; }
    valueSig = vSig;

    sudoTag.className = 'tag ' + (st.sudo_ready ? 'ok' : 'bad');
    sudoTag.textContent = st.sudo_ready ? 'root helper ready' : 'sudo rule missing - root changes will be refused';
    ageTag.textContent = 'refreshes every ' + (st.refresh_s != null ? st.refresh_s + ' s' : '?');
    headErr.textContent = st.error || '';
    if (!(st.controls || []).length && !st.error) headErr.textContent = 'waiting for fpms-hw…';

    for (const [key, b] of presetBtns) {
      const p = (st.presets || {})[key] || {};
      b.title = Object.entries(p).map(([n, v]) => n + ' = ' + v).join('\n') || 'unknown preset';
      b.classList.toggle('on', presetMatches(st, key));
    }

    const saved = st.saved || {};
    for (const [name, row] of ctls) patchControl(row, findCtl(st, name), saved, false);
    patchSession(st.session || {}, false);

    const nc = st.not_controllable || {};
    ncBody.replaceChildren(...Object.entries(nc).flatMap(([k, v]) => [h('b', { text: k }), h('span', { text: v })]));
    ncCard.hidden = !Object.keys(nc).length;
  }

  el.replaceChildren(headCard, h('div', { class: 'card wide' }, [h('div', { class: 'muted', text: 'waiting for fpms-hw…' })]));
  if (api && api.state) update(api.state);
  return { update, destroy() { ctls.clear(); } };
}
