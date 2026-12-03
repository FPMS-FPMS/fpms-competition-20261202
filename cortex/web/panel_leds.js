/*
 * FPMS Cortex - LED STUDIO panel UI.
 *
 * WHAT THIS PANEL IS HONEST ABOUT
 * -------------------------------
 * This laptop has three BINARY indicator LEDs (capslock, numlock, scrolllock,
 * max_brightness = 1) and one 256-level LED on the card reader (mmc0::).
 * There is no RGB and no per-key backlight, so there is no colour picker in
 * this UI - not as a disabled control, not as a "coming soon", not at all.
 * Shipping a colour wheel that does nothing would be a lie about the machine.
 *
 * The axes that ARE real here get the real controls: which LED, in what
 * sequence, and at what speed - plus genuine 0-255 brightness on the one LED
 * that has it. The live preview animates the ACTUAL pattern text the backend
 * would hand the kernel, replayed on the same timeline, so what you see in
 * the browser is what the hardware is being told to do.
 *
 * CONTRACT
 * --------
 *   mount(rootEl, opts) -> controller
 *
 *   opts.getState()          -> Promise<state dict from panel_leds.state()>
 *   opts.call(action, params)-> Promise<result dict from panel_leds.actions()>
 *
 * Both default to a plain fetch bridge (GET /api/panel/leds and
 * POST /api/panel/leds/<action>), so the panel works against any host that
 * exposes the backend contract over HTTP. Nothing else is assumed and there
 * are no dependencies.
 */

export const PALETTE = {
  bg: "#090a16",
  accent: "#a97bff",
  cool: "#62a8ff",
  fg: "#eaeaf8",
};

const CSS = `
.ledstudio {
  --bg: ${PALETTE.bg};
  --accent: ${PALETTE.accent};
  --cool: ${PALETTE.cool};
  --fg: ${PALETTE.fg};
  --dim: color-mix(in srgb, var(--fg) 52%, transparent);
  --faint: color-mix(in srgb, var(--fg) 12%, transparent);
  --panel: color-mix(in srgb, var(--fg) 4%, var(--bg));
  background: var(--bg);
  color: var(--fg);
  font: 14px/1.5 ui-sans-serif, system-ui, -apple-system, "Segoe UI", sans-serif;
  padding: 22px;
  display: flex;
  flex-direction: column;
  gap: 18px;
  box-sizing: border-box;
}
.ledstudio * { box-sizing: border-box; }
/* An author-level display rule beats the UA [hidden] rule regardless of
 * specificity, so .ls-field{display:flex} would leave hidden fields visible.
 * This puts [hidden] back in charge. */
.ledstudio [hidden] { display: none !important; }
.ledstudio h1 {
  font-size: 15px; letter-spacing: .18em; text-transform: uppercase;
  margin: 0; font-weight: 650; color: var(--fg);
}
.ledstudio h1 span { color: var(--accent); }
.ls-head { display: flex; align-items: baseline; gap: 14px; flex-wrap: wrap; }
.ls-head .ls-sub { color: var(--dim); font-size: 12px; }

/* the honesty line - never hidden, never apologetic */
.ls-truth {
  border-left: 3px solid var(--accent);
  background: color-mix(in srgb, var(--accent) 7%, transparent);
  padding: 11px 14px; border-radius: 0 7px 7px 0;
  font-size: 12.5px; color: var(--fg);
}
.ls-truth b { color: var(--accent); font-weight: 620; }
.ls-truth .ls-why { display: block; margin-top: 5px; color: var(--dim); }

.ls-grid { display: grid; grid-template-columns: minmax(0,1.05fr) minmax(0,1fr);
           gap: 18px; align-items: start; }
@media (max-width: 860px) { .ls-grid { grid-template-columns: 1fr; } }

.ls-card {
  background: var(--panel); border: 1px solid var(--faint);
  border-radius: 10px; padding: 15px 16px;
  display: flex; flex-direction: column; gap: 13px; min-width: 0;
}
.ls-card > h2 {
  font-size: 11px; letter-spacing: .15em; text-transform: uppercase;
  color: var(--dim); margin: 0; font-weight: 600;
}

/* ---- live preview -------------------------------------------------- */
.ls-stage {
  background: #05080b; border: 1px solid var(--faint); border-radius: 9px;
  padding: 20px 16px 15px; display: flex; flex-direction: column; gap: 15px;
}
.ls-row { display: flex; justify-content: center; gap: 34px; }
.ls-led { display: flex; flex-direction: column; align-items: center; gap: 8px; }
.ls-bulb {
  width: 40px; height: 40px; border-radius: 50%;
  border: 1px solid color-mix(in srgb, var(--fg) 22%, transparent);
  background: #0a0e12;
  transition: background 40ms linear, box-shadow 40ms linear;
}
.ls-bulb.on {
  background: var(--accent);
  box-shadow: 0 0 16px 3px color-mix(in srgb, var(--accent) 62%, transparent),
              0 0 40px 8px color-mix(in srgb, var(--accent) 22%, transparent);
}
.ls-led.muted .ls-bulb { opacity: .2; }
.ls-tag { font-size: 10.5px; letter-spacing: .08em; text-transform: uppercase;
          color: var(--dim); }
.ls-led.muted .ls-tag { text-decoration: line-through; }

/* the graded LED gets a bar, because it genuinely has 256 levels */
.ls-graded { display: flex; flex-direction: column; gap: 6px;
             border-top: 1px dashed var(--faint); padding-top: 13px; }
.ls-graded .ls-glabel { display: flex; justify-content: space-between;
                        font-size: 10.5px; letter-spacing: .08em;
                        text-transform: uppercase; color: var(--dim); }
.ls-gbar { height: 12px; border-radius: 6px; background: #0a0e12;
           border: 1px solid var(--faint); overflow: hidden; }
.ls-gfill { height: 100%; width: 0%;
            background: linear-gradient(90deg,
              color-mix(in srgb, var(--cool) 45%, transparent), var(--cool));
            transition: width 90ms linear; }

.ls-timeline { display: flex; flex-direction: column; gap: 4px; }
.ls-tlrow { display: flex; align-items: center; gap: 8px; }
.ls-tlname { font-size: 10px; color: var(--dim); width: 66px; flex: none;
             text-transform: uppercase; letter-spacing: .06em; }
.ls-tlbar { flex: 1; height: 9px; border-radius: 3px; overflow: hidden;
            display: flex; background: #0a0e12; border: 1px solid var(--faint); }
.ls-tlseg { height: 100%; }
.ls-playhead { position: relative; height: 0; }

/* ---- controls ------------------------------------------------------ */
.ls-field { display: flex; flex-direction: column; gap: 7px; }
.ls-flabel { display: flex; justify-content: space-between; align-items: baseline;
             font-size: 11px; letter-spacing: .1em; text-transform: uppercase;
             color: var(--dim); }
.ls-flabel .ls-val { color: var(--cool); letter-spacing: 0; font-size: 12px;
                     font-variant-numeric: tabular-nums; text-transform: none; }

.ls-slider { -webkit-appearance: none; appearance: none; width: 100%;
             height: 22px; background: transparent; cursor: pointer; }
.ls-slider::-webkit-slider-runnable-track {
  height: 4px; border-radius: 2px;
  background: linear-gradient(90deg, var(--accent) var(--pct,50%),
              color-mix(in srgb, var(--fg) 14%, transparent) var(--pct,50%)); }
.ls-slider::-moz-range-track { height: 4px; border-radius: 2px;
  background: color-mix(in srgb, var(--fg) 14%, transparent); }
.ls-slider::-moz-range-progress { height: 4px; border-radius: 2px;
  background: var(--accent); }
.ls-slider::-webkit-slider-thumb {
  -webkit-appearance: none; width: 16px; height: 16px; margin-top: -6px;
  border-radius: 50%; background: var(--fg); border: 3px solid var(--accent);
  cursor: grab; }
.ls-slider::-moz-range-thumb { width: 16px; height: 16px; border: 3px solid var(--accent);
  border-radius: 50%; background: var(--fg); cursor: grab; }
.ls-slider:disabled { cursor: not-allowed; opacity: .4; }
.ls-ticks { display: flex; justify-content: space-between; font-size: 10px;
            color: var(--dim); margin-top: -4px; }

.ls-patterns { display: grid; grid-template-columns: repeat(auto-fill, minmax(88px,1fr));
               gap: 7px; }
.ls-pat {
  background: transparent; color: var(--fg);
  border: 1px solid var(--faint); border-radius: 7px;
  padding: 8px 6px; font-size: 11.5px; cursor: pointer;
  font-family: inherit; letter-spacing: .02em;
  display: flex; flex-direction: column; align-items: center; gap: 3px;
  transition: border-color 120ms, background 120ms; }
.ls-pat:hover { border-color: color-mix(in srgb, var(--accent) 55%, transparent); }
.ls-pat[aria-pressed="true"] {
  border-color: var(--accent);
  background: color-mix(in srgb, var(--accent) 15%, transparent); }
.ls-pat .ls-lock { font-size: 9px; color: var(--accent); letter-spacing: .06em; }

.ls-toggles { display: flex; gap: 8px; flex-wrap: wrap; }
.ls-tog {
  display: flex; align-items: center; gap: 7px; cursor: pointer;
  border: 1px solid var(--faint); border-radius: 7px; padding: 7px 11px;
  font-size: 12px; user-select: none; transition: border-color 120ms; }
.ls-tog:hover { border-color: color-mix(in srgb, var(--cool) 55%, transparent); }
.ls-tog input { appearance: none; width: 15px; height: 15px; margin: 0;
  border: 1px solid color-mix(in srgb, var(--fg) 32%, transparent);
  border-radius: 4px; cursor: pointer; flex: none; }
.ls-tog input:checked { background: var(--cool); border-color: var(--cool); }
.ls-tog input:disabled { opacity: .35; cursor: not-allowed; }

.ls-btns { display: flex; gap: 8px; flex-wrap: wrap; }
.ls-btn {
  font: inherit; font-size: 12px; cursor: pointer; border-radius: 7px;
  padding: 9px 15px; border: 1px solid var(--faint);
  background: transparent; color: var(--fg);
  transition: border-color 120ms, background 120ms; }
.ls-btn:hover:not(:disabled) { border-color: var(--cool); }
.ls-btn:disabled { opacity: .4; cursor: not-allowed; }
.ls-btn.primary { background: var(--accent); border-color: var(--accent);
                  color: #090a16; font-weight: 620; }
.ls-btn.primary:hover:not(:disabled) { filter: brightness(1.1); }
.ls-btn.safe { border-color: color-mix(in srgb, var(--cool) 55%, transparent);
               color: var(--cool); }

.ls-note { font-size: 11.5px; color: var(--dim); }
.ls-note code, .ls-mono { font-family: ui-monospace, "SF Mono", Menlo, monospace; }
.ls-cmd {
  font-family: ui-monospace, "SF Mono", Menlo, monospace; font-size: 11px;
  background: #05080b; border: 1px solid var(--faint); border-radius: 7px;
  padding: 10px 11px; color: var(--cool); white-space: pre-wrap;
  word-break: break-all; max-height: 190px; overflow: auto; }

.ls-badge { display: inline-flex; align-items: center; gap: 5px;
  font-size: 9.5px; letter-spacing: .1em; text-transform: uppercase;
  padding: 3px 7px; border-radius: 20px; border: 1px solid currentColor; }
.ls-badge.ok   { color: var(--cool); }
.ls-badge.root { color: var(--accent); }
.ls-badge.bad  { color: #ff5f56; }

.ls-status { display: flex; align-items: center; gap: 9px; flex-wrap: wrap;
             font-size: 12px; min-height: 20px; }
.ls-status .ls-msg { color: var(--dim); }
.ls-status .ls-msg.err { color: #ff5f56; }
.ls-status .ls-msg.good { color: var(--cool); }

.ls-kv { display: grid; grid-template-columns: auto 1fr; gap: 4px 14px;
         font-size: 11.5px; }
.ls-kv dt { color: var(--dim); }
.ls-kv dd { margin: 0; font-family: ui-monospace, Menlo, monospace;
            word-break: break-all; }
`;

/* ------------------------------------------------------------------ */
/* default transport                                                    */
/* ------------------------------------------------------------------ */

/* THE SERVER HAS ONE ACTION ENDPOINT AND IT IS /api/action.
 *
 * This bridge used to POST to /api/panel/leds/<action> with the params as the
 * whole body. No such route exists - the server answers 404 - so every control
 * on this panel failed the moment it was used outside the shell.
 *
 * Inside the shell it failed differently and more confusingly. The shell hands
 * each panel the Cortex object, whose method is call(panel, action, params) -
 * THREE arguments. This panel calls bridge.call(action, params), so `panel`
 * arrived as "set_effect" and `action` as the params object, and the server
 * answered:
 *
 *     HTTP 400  {"ok": false, "error": "panel and action must be strings"}
 *
 * which is a truthful message about a request nobody meant to send. Both ends
 * now speak the same shape. */
const PANEL_NAME = "leds";

const defaultBridge = {
  async getState() {
    const r = await fetch("/api/state", { headers: { Accept: "application/json" } });
    if (!r.ok) throw new Error("state failed: HTTP " + r.status);
    const snap = await r.json();
    return (snap.panels || {})[PANEL_NAME] || snap;
  },
  async call(action, params) {
    const r = await fetch("/api/action", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ panel: PANEL_NAME, action, params: params || {} }),
    });
    const body = await r.json().catch(() => ({ ok: false, error: "HTTP " + r.status }));
    if (!r.ok || body.ok === false) {
      throw new Error(body.error || (action + " failed: HTTP " + r.status));
    }
    /* api/action resolves to the ENVELOPE {ok, panel, action, result}. The
     * transport succeeding says nothing about the action succeeding. */
    const res = body.result === undefined ? body : body.result;
    if (res && res.ok === false) throw new Error(res.error || action + " refused");
    return res;
  },
};

const el = (tag, cls, txt) => {
  const n = document.createElement(tag);
  if (cls) n.className = cls;
  if (txt != null) n.textContent = txt;
  return n;
};

/* ------------------------------------------------------------------ */
/* pattern player                                                       */
/*                                                                      */
/* Replays the exact (brightness, ms) pairs the backend generated, on   */
/* the same timeline the kernel's pattern trigger would use. This is    */
/* why the preview is trustworthy: it is not a hand-drawn animation of  */
/* what a chase "looks like", it is the real pattern being stepped      */
/* through in real time.                                                */
/* ------------------------------------------------------------------ */

export class PatternPlayer {
  constructor(onFrame) {
    this.onFrame = onFrame;
    this.tracks = {};      // name -> {pairs, period, edges}
    this.raf = null;
    this.t0 = 0;
    this.running = false;
  }

  load(perLed) {
    this.tracks = {};
    for (const [name, info] of Object.entries(perLed || {})) {
      const pairs = (info.pairs || []).map(([b, ms]) => [Number(b), Number(ms)]);
      if (!pairs.length) continue;
      let acc = 0;
      const edges = pairs.map(([b, ms]) => { acc += ms; return { at: acc, b }; });
      this.tracks[name] = { pairs, period: acc, edges };
    }
    this.t0 = performance.now();
    return this;
  }

  valueAt(name, tMs) {
    const tr = this.tracks[name];
    if (!tr || !tr.period) return 0;
    const t = ((tMs % tr.period) + tr.period) % tr.period;
    for (const e of tr.edges) if (t < e.at) return e.b;
    return tr.edges[tr.edges.length - 1].b;
  }

  start() {
    if (this.running) return this;
    this.running = true;
    if (!this.t0) this.t0 = performance.now();
    const tick = (now) => {
      if (!this.running) return;
      const t = now - this.t0;
      const out = {};
      for (const name of Object.keys(this.tracks)) out[name] = this.valueAt(name, t);
      this.onFrame(out, t);
      this.raf = requestAnimationFrame(tick);
    };
    this.raf = requestAnimationFrame(tick);
    return this;
  }

  stop() {
    this.running = false;
    if (this.raf) cancelAnimationFrame(this.raf);
    this.raf = null;
    return this;
  }

  restart() { this.t0 = performance.now(); return this; }

  get period() {
    return Math.max(0, ...Object.values(this.tracks).map((t) => t.period));
  }
}

/* ------------------------------------------------------------------ */
/* mount                                                                */
/* ------------------------------------------------------------------ */

export function mount(root, opts = {}) {
  /* opts is either a plain host implementing THIS panel's contract, or the
   * Cortex shell, whose call() takes the panel name first. Detect the shell by
   * the shape it uniquely has - a call(), an on() and a `state` - and adapt,
   * rather than trusting argument count, which is not decisive for a bound
   * method. Getting this wrong is what produced the 400 above. */
  const isShell = opts && typeof opts.call === "function"
                  && typeof opts.on === "function" && "state" in opts;
  const bridge = {
    getState: opts.getState || (isShell
      ? async () => ((opts.state && opts.state.panels) || {})[PANEL_NAME] || null
      : defaultBridge.getState),
    call: isShell
      ? async (action, params) => {
          const body = await opts.call(PANEL_NAME, action, params || {});
          if (!body || body.ok === false) {
            throw new Error((body && body.error) || action + " failed");
          }
          const res = body.result === undefined ? body : body.result;
          if (res && res.ok === false) throw new Error(res.error || action + " refused");
          return res;
        }
      : (opts.call || defaultBridge.call),
  };

  if (!document.getElementById("ls-style")) {
    const st = el("style");
    st.id = "ls-style";
    st.textContent = CSS + `
    .edge-rows{display:flex;flex-direction:column;gap:9px;margin:10px 0}
    .edge-row{display:grid;grid-template-columns:78px 1fr 74px;gap:11px;align-items:center}
    .edge-row label{font-size:11px;color:#8d8cba;letter-spacing:.04em}
    .edge-row input[type=range]{-webkit-appearance:none;appearance:none;height:3px;
      border-radius:2px;background:#2c2a52;outline:none;cursor:pointer}
    .edge-row input[type=range]::-webkit-slider-thumb{-webkit-appearance:none;
      width:13px;height:13px;border-radius:50%;background:#a97bff;cursor:pointer;
      transition:transform .12s,box-shadow .12s}
    .edge-row input[type=range]::-webkit-slider-thumb:hover{transform:scale(1.25);
      box-shadow:0 0 0 5px rgba(169,123,255,.18)}
    .edge-val{font-size:11px;color:#eaeaf8;font-variant-numeric:tabular-nums;text-align:right}
    .edge-btns{display:flex;gap:8px;margin-top:4px}
    .edge-modes{display:flex;gap:5px;flex-wrap:wrap}
    .el-mode{text-transform:capitalize;font-size:10px;padding:4px 9px}
    .el-mode.on{color:#a97bff;border-color:#a97bff;background:rgba(169,123,255,.14)}
  `;
    document.head.appendChild(st);
  }

  root.classList.add("ledstudio");
  root.innerHTML = "";


  const ui = {};
  const model = {
    state: null,
    effect: "chase",
    speed: 50,
    brightness: 0,
    message: "FPMS OK",
    enabled: {},        // short name -> bool (per-LED toggles)
    preview: null,
    busy: false,
  };

  /* ---- header + the honest line ---- */
  const head = el("div", "ls-head");
  const h1 = el("h1");
  h1.innerHTML = 'LED <span>STUDIO</span>';
  head.append(h1, (ui.sub = el("div", "ls-sub", "reading hardware...")));
  root.append(head);

  ui.truth = el("div", "ls-truth");
  root.append(ui.truth);

  const grid = el("div", "ls-grid");
  root.append(grid);

  /* ================= LEFT: preview ================= */
  const left = el("div", "ls-card");
  left.append(el("h2", null, "Live preview"));

  ui.stage = el("div", "ls-stage");
  ui.row = el("div", "ls-row");
  ui.stage.append(ui.row);

  ui.graded = el("div", "ls-graded");
  const glabel = el("div", "ls-glabel");
  glabel.append((ui.gname = el("span", null, "mmc0::")),
                (ui.gval = el("span", null, "0 / 255")));
  ui.gbar = el("div", "ls-gbar");
  ui.gfill = el("div", "ls-gfill");
  ui.gbar.append(ui.gfill);
  ui.graded.append(glabel, ui.gbar);
  ui.stage.append(ui.graded);

  ui.timeline = el("div", "ls-timeline");
  ui.stage.append(ui.timeline);
  left.append(ui.stage);

  ui.meta = el("dl", "ls-kv");
  left.append(ui.meta);

  /* pattern text actually handed to the kernel */
  left.append(el("h2", null, "Pattern the kernel would receive"));
  ui.patText = el("div", "ls-cmd");
  left.append(ui.patText);

  grid.append(left);

  /* ================= RIGHT: controls ================= */
  const right = el("div", "ls-card");
  right.append(el("h2", null, "Pattern"));

  ui.patterns = el("div", "ls-patterns");
  right.append(ui.patterns);

  /* speed slider */
  const spField = el("div", "ls-field");
  const spLabel = el("div", "ls-flabel");
  spLabel.append(el("span", null, "Speed"), (ui.speedVal = el("span", "ls-val", "--")));
  ui.speed = el("input", "ls-slider");
  Object.assign(ui.speed, { type: "range", min: 0, max: 100, step: 1, value: 50 });
  const spTicks = el("div", "ls-ticks");
  spTicks.append(el("span", null, "slow"), el("span", null, "stock"), el("span", null, "fast"));
  spField.append(spLabel, ui.speed, spTicks, (ui.speedNote = el("div", "ls-note")));
  right.append(spField);

  /* morse message, only shown for morse */
  ui.msgField = el("div", "ls-field");
  const msgLabel = el("div", "ls-flabel");
  msgLabel.append(el("span", null, "Morse message"));
  ui.msg = el("input", "ls-cmd");
  Object.assign(ui.msg, { type: "text", value: model.message });
  ui.msg.style.width = "100%";
  ui.msgField.append(msgLabel, ui.msg);
  ui.msgField.hidden = true;
  right.append(ui.msgField);

  /* brightness slider - real, but only on the graded LED */
  const brField = el("div", "ls-field");
  const brLabel = el("div", "ls-flabel");
  brLabel.append(el("span", null, "Brightness · mmc0::"),
                 (ui.brVal = el("span", "ls-val", "0 / 255")));
  ui.bright = el("input", "ls-slider");
  Object.assign(ui.bright, { type: "range", min: 0, max: 255, step: 1, value: 0 });
  brField.append(brLabel, ui.bright, (ui.brNote = el("div", "ls-note")));
  right.append(brField);

  /* per-LED toggles */
  right.append(el("h2", null, "LEDs in the sequence"));
  ui.toggles = el("div", "ls-toggles");
  right.append(ui.toggles);

  /* actions */
  right.append(el("h2", null, "Apply"));
  ui.btns = el("div", "ls-btns");
  ui.apply = el("button", "ls-btn primary", "Apply to hardware");
  ui.guard = el("button", "ls-btn safe", "Hand back to guard");
  ui.off = el("button", "ls-btn", "Lock keys back to normal");
  ui.restore = el("button", "ls-btn", "Restore");
  ui.btns.append(ui.apply, ui.guard, ui.off, ui.restore);
  right.append(ui.btns);

  ui.status = el("div", "ls-status");
  right.append(ui.status);

  ui.cmd = el("div", "ls-cmd");
  ui.cmd.hidden = true;
  right.append(ui.cmd);

  grid.append(right);

  /* ---- player ---- */
  const player = new PatternPlayer((vals) => {
    for (const [name, node] of Object.entries(ui.bulbs || {})) {
      const on = (vals[name] || 0) > 0 && model.enabled[name] !== false;
      node.classList.toggle("on", on);
    }
  });

  /* ------------------------------------------------------------------ */
  /* rendering                                                           */
  /* ------------------------------------------------------------------ */

  function setStatus(msg, kind) {
    ui.status.innerHTML = "";
    if (!msg) return;
    const m = el("span", "ls-msg" + (kind ? " " + kind : ""), msg);
    ui.status.append(m);
  }

  function renderTruth(s) {
    const t = s.hardware_truth;
    const graded = (t.dimming_scope || []).join(", ") || "none";
    ui.truth.innerHTML = "";
    const line = el("div");
    line.innerHTML =
      `This machine has <b>${s.indicator_count} binary on/off LEDs</b> ` +
      `(capslock, numlock, scrolllock) and <b>one 256-level LED</b> (${graded}). ` +
      `<b>Colour is not available on this hardware</b> — there is no RGB and ` +
      `no per-key backlight, so this panel has no colour control rather than a ` +
      `fake one.`;
    const why = el("span", "ls-why",
      "So the instrument here is time, not colour: which LED, in what order, " +
      "and how fast — driven by the kernel's hrtimer pattern trigger at a " +
      `${s.timing.quantum_ms} ms grain, at no CPU cost.`);
    ui.truth.append(line, why);
  }

  function renderLeds(s) {
    ui.row.innerHTML = "";
    ui.bulbs = {};
    for (const name of s.order) {
      const d = s.leds[name];
      if (!d) continue;
      const wrap = el("div", "ls-led");
      wrap.dataset.led = name;
      const bulb = el("div", "ls-bulb");
      wrap.append(bulb, el("div", "ls-tag", name));
      ui.bulbs[name] = bulb;
      ui.row.append(wrap);
    }
    const g = Object.values(s.leds).find((d) => d.role === "graded");
    if (g) {
      ui.graded.hidden = false;
      ui.gname.textContent = g.sysfs + "  ·  " + g.levels + " levels";
      ui.bright.max = g.max_brightness;
      model.brightness = g.brightness;
      ui.bright.value = g.brightness;
      updateBrightnessUI();
    } else {
      ui.graded.hidden = true;
      ui.bright.disabled = true;
      ui.brNote.textContent = "no graded LED on this machine";
    }
  }

  function renderToggles(s) {
    ui.toggles.innerHTML = "";
    for (const name of s.order) {
      const lab = el("label", "ls-tog");
      const cb = el("input");
      cb.type = "checkbox";
      cb.checked = model.enabled[name] !== false;
      cb.addEventListener("change", () => {
        model.enabled[name] = cb.checked;
        lab.classList.toggle("muted", !cb.checked);
        const w = ui.row.querySelector(`[data-led="${name}"]`);
        if (w) w.classList.toggle("muted", !cb.checked);
        refreshPreview();
      });
      lab.append(cb, el("span", null, name));
      ui.toggles.append(lab);
    }
    const g = Object.values(s.leds).find((d) => d.role === "graded");
    if (g) {
      const lab = el("label", "ls-tog");
      const cb = el("input");
      cb.type = "checkbox";
      cb.disabled = true;
      lab.title = "mmc0:: is driven by the brightness slider, not the sequence";
      lab.append(cb, el("span", null, g.short + " (brightness only)"));
      ui.toggles.append(lab);
    }
  }

  function renderPatterns(s) {
    ui.patterns.innerHTML = "";
    for (const name of s.effects) {
      const b = el("button", "ls-pat");
      b.type = "button";
      b.setAttribute("aria-pressed", String(name === model.effect));
      b.append(el("span", null, name));
      if (!s.daemon_effects.includes(name)) {
        b.append(el("span", "ls-lock", "needs root"));
      }
      b.addEventListener("click", () => {
        model.effect = name;
        for (const o of ui.patterns.children) o.setAttribute("aria-pressed", "false");
        b.setAttribute("aria-pressed", "true");
        ui.msgField.hidden = name !== "morse";
        refreshPreview();
      });
      ui.patterns.append(b);
    }
  }

  function updateSpeedUI() {
    const v = Number(ui.speed.value);
    ui.speed.style.setProperty("--pct", v + "%");
    const scaled = (model.state?.speed_scaled || []).includes(model.effect);
    ui.speed.disabled = !scaled;
    if (!scaled) {
      ui.speedVal.textContent = "fixed rhythm";
      ui.speedNote.textContent =
        `"${model.effect}" is defined by its rhythm — a heartbeat at 4× is ` +
        "not a heartbeat — so the speed slider does not re-time it.";
    } else {
      ui.speedVal.textContent = v === 50 ? "50 · stock" : String(v);
      ui.speedNote.textContent = "";
    }
  }

  function updateBrightnessUI() {
    const v = Number(ui.bright.value);
    const max = Number(ui.bright.max) || 255;
    ui.bright.style.setProperty("--pct", (v / max) * 100 + "%");
    ui.brVal.textContent = v + " / " + max;
    ui.gval.textContent = v + " / " + max;
    ui.gfill.style.width = (v / max) * 100 + "%";
  }

  function renderTimeline(prev) {
    ui.timeline.innerHTML = "";
    const period = prev.period_ms || 1;
    for (const [name, info] of Object.entries(prev.leds || {})) {
      const row = el("div", "ls-tlrow");
      row.append(el("div", "ls-tlname", name));
      const bar = el("div", "ls-tlbar");
      for (const [b, ms] of info.pairs) {
        const seg = el("div", "ls-tlseg");
        seg.style.flex = String(ms);
        seg.style.background = b > 0 ? PALETTE.accent : "transparent";
        seg.title = `${b ? "on" : "off"} ${ms} ms`;
        bar.append(seg);
      }
      row.append(bar);
      ui.timeline.append(row);
    }
    const dt = el("dt", null, "period");
    const dd = el("dd", null, period + " ms");
    const dt2 = el("dt", null, "in step");
    const dd2 = el("dd");
    dd2.append(el("span", "ls-badge " + (prev.in_step ? "ok" : "bad"),
                  prev.in_step ? "all LEDs share a period" : "WILL DRIFT"));
    const dt3 = el("dt", null, "valid");
    const dd3 = el("dd");
    dd3.append(el("span", "ls-badge " + (prev.ok ? "ok" : "bad"),
                  prev.ok ? "kernel-legal" : "rejected"));
    const dt4 = el("dt", null, "applies via");
    const dd4 = el("dd");
    const helperUp = !!model.state?.helper?.present;
    dd4.append(el("span", "ls-badge " + (prev.needs_root && !helperUp ? "root" : "ok"),
                  !prev.needs_root ? "fpms-lightsd · no root"
                    : helperUp ? "cortex-helper" : "needs the privileged helper"));
    ui.meta.innerHTML = "";
    ui.meta.append(dt, dd, dt2, dd2, dt3, dd3, dt4, dd4);

    ui.patText.textContent = Object.entries(prev.leds || {})
      .map(([n, i]) => n.padEnd(11) + i.text).join("\n");
  }

  /* ------------------------------------------------------------------ */
  /* data flow                                                           */
  /* ------------------------------------------------------------------ */

  let previewSeq = 0;
  async function refreshPreview() {
    const seq = ++previewSeq;
    const order = (model.state?.order || []).filter((n) => model.enabled[n] !== false);
    if (!order.length) {
      player.stop();
      for (const b of Object.values(ui.bulbs || {})) b.classList.remove("on");
      ui.patText.textContent = "no LEDs selected";
      ui.meta.innerHTML = "";
      return;
    }
    try {
      const params = { effect: model.effect, speed: Number(ui.speed.value), order };
      if (model.effect === "morse") params.arg = ui.msg.value || "FPMS OK";
      const prev = await bridge.call("preview", params);
      if (seq !== previewSeq) return;          // a newer preview won
      model.preview = prev;
      if (!prev.ok) {
        setStatus(prev.error || "pattern rejected", "err");
        player.stop();
        return;
      }
      setStatus("");
      renderTimeline(prev);
      player.load(prev.leds).restart().start();
      updateSpeedUI();
    } catch (e) {
      if (seq === previewSeq) setStatus(String(e.message || e), "err");
    }
  }

  async function act(name, params, label) {
    if (model.busy) return;
    model.busy = true;
    ui.apply.disabled = ui.guard.disabled = ui.off.disabled = ui.restore.disabled = true;
    ui.cmd.hidden = true;
    setStatus((label || name) + "…");
    try {
      const r = await bridge.call(name, params || {});
      if (r.ok) {
        setStatus(r.daemon_reply || r.note || (label || name) + " — done", "good");
      } else if (r.needs_root) {
        setStatus(r.error || "this needs the privileged helper", "err");
        if (r.privileged_command || r.script) {
          ui.cmd.hidden = false;
          ui.cmd.textContent =
            "# this panel does not escalate. Run this yourself:\n" +
            (r.script || r.privileged_command);
        }
      } else {
        setStatus(r.error || "refused", "err");
      }
      if (r.snap_note) {
        ui.status.append(el("span", "ls-badge root", "snapped"));
        ui.status.append(el("span", "ls-msg", r.snap_note));
      }
      await load(true);
    } catch (e) {
      setStatus(String(e.message || e), "err");
    } finally {
      model.busy = false;
      ui.apply.disabled = ui.guard.disabled = ui.off.disabled = ui.restore.disabled = false;
    }
  }

  async function load(quiet) {
    try {
      const s = await bridge.getState();
      model.state = s;
      for (const n of s.order) if (!(n in model.enabled)) model.enabled[n] = true;
      renderTruth(s);
      renderLeds(s);
      renderToggles(s);
      if (!quiet) renderPatterns(s);
      const d = s.daemon;
      ui.sub.textContent =
        `${s.indicator_count} binary + ${s.graded_count} graded · ` +
        (d.reachable
          ? `fpms-lightsd ${d.mode}/${d.effect} (${d.reason}) · no root needed`
          : "fpms-lightsd not reachable · hardware changes need root");
      ui.brNote.innerHTML = "";
      const gradedName = (s.hardware_truth.dimming_scope || [])[0];
      const gw = gradedName && s.leds[gradedName] && s.leds[gradedName].writable;
      ui.brNote.append(
        el("span", "ls-badge " + (gw ? "ok" : "root"), gw ? "writable" : "needs root"),
        el("span", null,
           "  the only real brightness axis on this machine; the three " +
           "indicators are binary and cannot dim."));
      await refreshPreview();
    } catch (e) {
      setStatus("cannot read panel state: " + (e.message || e), "err");
    }
  }

  /* ---- wiring ---- */
  ui.speed.addEventListener("input", () => { updateSpeedUI(); });
  ui.speed.addEventListener("change", () => { refreshPreview(); });
  ui.bright.addEventListener("input", updateBrightnessUI);
  ui.bright.addEventListener("change", () =>
    act("set_brightness", { led: "mmc0", value: Number(ui.bright.value) },
        "setting mmc0 brightness"));
  ui.msg.addEventListener("change", refreshPreview);

  ui.apply.addEventListener("click", () => {
    const order = (model.state?.order || []).filter((n) => model.enabled[n] !== false);
    const p = { effect: model.effect, speed: Number(ui.speed.value), order };
    if (model.effect === "morse") p.arg = ui.msg.value || "FPMS OK";
    const daemonOk = (model.state?.daemon_effects || []).includes(model.effect);
    const helper = !!model.state?.helper?.present;
    // Three routes, in descending order of "needs nothing special":
    //   the daemon        - a stock effect, no root, no race;
    //   cortex-helper     - anything custom, applied by the one root service;
    //   the plan          - no helper, so we hand back the exact commands
    //                       rather than pretending we could run them.
    if (daemonOk) {
      act("set_effect", p, "applying via fpms-lightsd");
    } else if (helper) {
      act("apply_direct", p, "applying via cortex-helper");
    } else {
      act("direct_plan", p, "building the privileged plan");
    }
  });
  ui.guard.addEventListener("click", () => act("guard", {}, "handing back to guard"));
  ui.off.addEventListener("click", () => act("off", {}, "restoring lock keys"));
  ui.restore.addEventListener("click", () => act("restore", {}, "restoring"));

  document.addEventListener("visibilitychange", () => {
    if (document.hidden) player.stop();
    else if (model.preview && model.preview.ok) player.restart().start();
  });

  load();

  return {
    reload: load,
    destroy() { player.stop(); root.innerHTML = ""; root.classList.remove("ledstudio"); },
    get model() { return model; },
    PatternPlayer,
  };
}

export default { mount, PatternPlayer, PALETTE };

/* Auto-mount when a host page just drops the file in. */
if (typeof document !== "undefined") {
  const auto = document.getElementById("panel-leds");
  if (auto && auto.dataset.autoMount !== "false") {
    if (document.readyState === "loading") {
      document.addEventListener("DOMContentLoaded", () => mount(auto));
    } else {
      mount(auto);
    }
  }
}
