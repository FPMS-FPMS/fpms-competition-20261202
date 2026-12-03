/*
 * FPMS Cortex - AUDIO panel UI (PipeWire + WirePlumber).
 *
 * WHAT THIS PANEL IS HONEST ABOUT
 * -------------------------------
 * 1. THERE IS NO WEBCAM MICROPHONE ON THIS MACHINE. "HD WebCam" is a V4L2
 *    video source; /proc/asound/cards lists exactly one card (HDA Intel PCH)
 *    and there is no USB audio device. The only capture path is the internal
 *    analog mic. This panel says that instead of drawing a mic strip that
 *    would never move.
 *
 * 2. HDMI EXISTS BUT IS NOT CONNECTED. ALSA has three HDMI PCMs (00-03,
 *    00-07, 00-08) and the card offers hdmi-* profiles, but every one of them
 *    reports available=no with no cable in. They are listed, visibly
 *    disabled, with the reason - not hidden, and not offered as if they work.
 *    Selecting an unavailable profile yields a sink that plays to nothing,
 *    so the backend refuses it and so does this UI.
 *
 * 3. THE VOLUME CURVE IS CUBIC. PipeWire stores linear gain; every slider in
 *    every desktop shows its cube root. Measured here: raw 0.063997 is what
 *    wpctl calls 0.40, and 0.40**3 == 0.064. The sliders below are in the
 *    wpctl/display domain, and the raw gain is printed next to them so the
 *    two can never be silently confused.
 *
 * VU meters are real: the backend captures s16 from pw-record on the node
 * (a sink's own id captures its monitor) and reduces it to peak/RMS. The
 * bars below are that measurement, polled - not an animation.
 *
 * CONTRACT
 * --------
 *   mount(rootEl, opts) -> controller
 *   opts.getState() / opts.call(action, params) / opts.subscribe(cb)
 * Defaults bridge to cortex_core: GET /api/state (.panels.audio) and
 * POST /api/action {panel:"audio", action, params}. No dependencies.
 */

export const PALETTE = { bg: "#090a16", accent: "#a97bff", cool: "#62a8ff", fg: "#eaeaf8" };

const PANEL = "audio";
const VU_POLL_MS = 120;

const CSS = `
.faud {
  --bg: ${PALETTE.bg}; --accent: ${PALETTE.accent}; --cool: ${PALETTE.cool};
  --fg: ${PALETTE.fg};
  --dim: color-mix(in srgb, var(--fg) 54%, transparent);
  --faint: color-mix(in srgb, var(--fg) 12%, transparent);
  --panel: color-mix(in srgb, var(--fg) 4%, var(--bg));
  --panel2: color-mix(in srgb, var(--fg) 7%, var(--bg));
  --warn: #ffb020; --bad: #ff4d4d; --good: #3fd88a;
  background: var(--bg); color: var(--fg);
  font: 14px/1.5 ui-sans-serif, system-ui, -apple-system, "Segoe UI", sans-serif;
  padding: 22px; display: flex; flex-direction: column; gap: 18px; box-sizing: border-box;
}
.faud * { box-sizing: border-box; }
.faud h1 { font-size: 15px; letter-spacing: .18em; text-transform: uppercase;
           margin: 0; font-weight: 650; }
.faud h1 span { color: var(--accent); }
.fa-head { display: flex; align-items: baseline; gap: 14px; flex-wrap: wrap; }
.fa-sub { color: var(--dim); font-size: 12px; }

.fa-card { background: var(--panel); border: 1px solid var(--faint); border-radius: 10px;
           padding: 16px; display: flex; flex-direction: column; gap: 14px; }
.fa-card > h2 { margin: 0; font-size: 11px; letter-spacing: .16em; text-transform: uppercase;
                color: var(--dim); font-weight: 620; }

.fa-truth { border-left: 3px solid var(--accent);
  background: color-mix(in srgb, var(--accent) 7%, transparent);
  padding: 11px 14px; border-radius: 0 7px 7px 0; font-size: 12.5px; }
.fa-truth b { color: var(--accent); font-weight: 640; }
.fa-truth .why { display: block; margin-top: 5px; color: var(--dim); }

/* one mixer strip */
.fa-strip { display: flex; flex-direction: column; gap: 9px; padding: 13px;
  border-radius: 9px; background: var(--panel2);
  border: 1px solid transparent; }
.fa-strip.def { border-color: color-mix(in srgb, var(--accent) 42%, transparent); }
.fa-strip.muted { opacity: .62; }
.fa-strip .top { display: flex; align-items: center; gap: 10px; }
.fa-strip .nm { font-weight: 600; flex: 1; min-width: 0; overflow: hidden;
                text-overflow: ellipsis; white-space: nowrap; }
.fa-strip .app { font-weight: 600; color: var(--cool); }
.fa-strip .pct { font-variant-numeric: tabular-nums; font-size: 16px; font-weight: 640;
                 min-width: 46px; text-align: right; }
.fa-strip .raw { font-size: 10.5px; color: var(--dim); font-variant-numeric: tabular-nums; }

.fa-badge { font-size: 10px; letter-spacing: .11em; text-transform: uppercase;
  padding: 2px 7px; border-radius: 999px; border: 1px solid var(--faint); color: var(--dim); }
.fa-badge.on { background: var(--accent); color: #16100a; border-color: transparent;
               font-weight: 660; }
.fa-badge.mute { background: var(--bad); color: #fff; border-color: transparent; }

/* the slider - a real range input, restyled */
.fa-slide { -webkit-appearance: none; appearance: none; width: 100%; height: 22px;
            background: none; cursor: pointer; margin: 0; }
.fa-slide::-webkit-slider-runnable-track { height: 6px; border-radius: 3px;
  background: linear-gradient(to right, var(--accent) var(--p,40%), var(--faint) var(--p,40%)); }
.fa-slide::-moz-range-track { height: 6px; border-radius: 3px; background: var(--faint); }
.fa-slide::-moz-range-progress { height: 6px; border-radius: 3px; background: var(--accent); }
.fa-slide::-webkit-slider-thumb { -webkit-appearance: none; appearance: none;
  width: 16px; height: 16px; border-radius: 50%; background: var(--fg);
  border: 3px solid var(--accent); margin-top: -5px; transition: transform .12s; }
.fa-slide::-moz-range-thumb { width: 16px; height: 16px; border-radius: 50%;
  background: var(--fg); border: 3px solid var(--accent); }
.fa-slide:active::-webkit-slider-thumb { transform: scale(1.18); }
.fa-slide:disabled { opacity: .4; cursor: not-allowed; }

/* VU meter */
.fa-vu { display: flex; align-items: center; gap: 8px; }
.fa-vu .track { flex: 1; height: 7px; border-radius: 4px; background: var(--faint);
                overflow: hidden; position: relative; }
.fa-vu .fill { height: 100%; width: 0%; border-radius: 4px;
  background: linear-gradient(to right, var(--good), var(--cool) 62%, var(--warn) 84%, var(--bad));
  transition: width .07s linear; }
.fa-vu .peak { position: absolute; top: 0; bottom: 0; width: 2px; background: var(--fg);
               opacity: .85; transition: left .12s linear; }
.fa-vu .db { font-size: 10.5px; color: var(--dim); font-variant-numeric: tabular-nums;
             min-width: 54px; text-align: right; }
.fa-vu.off .fill { background: var(--faint); }

.fa-btn { font: inherit; font-size: 12.5px; font-weight: 560; cursor: pointer;
  padding: 7px 13px; border-radius: 7px; border: 1px solid var(--faint);
  background: var(--panel2); color: var(--fg); transition: .15s; }
.fa-btn:hover:not(:disabled) { border-color: color-mix(in srgb, var(--fg) 34%, transparent); }
.fa-btn:disabled { opacity: .4; cursor: not-allowed; }
.fa-btn.pri { background: var(--accent); border-color: var(--accent); color: #16100a;
              font-weight: 660; }
.fa-btn.sm { padding: 5px 10px; font-size: 11.5px; }
.fa-btn.on { background: var(--cool); border-color: var(--cool); color: #06181e;
             font-weight: 640; }

.fa-row { display: flex; gap: 9px; align-items: center; flex-wrap: wrap; }
.fa-grid { display: grid; grid-template-columns: minmax(0,1fr) minmax(0,1fr); gap: 18px;
           align-items: start; }
@media (max-width: 900px) { .fa-grid { grid-template-columns: 1fr; } }

.fa-opt { display: flex; align-items: center; gap: 10px; padding: 8px 11px;
  border-radius: 7px; background: var(--panel2); font-size: 12.5px; }
.fa-opt.dis { opacity: .5; }
.fa-opt .nm { flex: 1; min-width: 0; }
.fa-opt .why { font-size: 11px; color: var(--dim); }
.fa-empty { color: var(--dim); font-size: 12.5px; font-style: italic; }
.fa-msg { font-size: 12.5px; padding: 9px 12px; border-radius: 7px; }
.fa-msg.ok { background: color-mix(in srgb, var(--good) 13%, transparent); color: var(--good); }
.fa-msg.err { background: color-mix(in srgb, var(--bad) 13%, transparent); color: var(--bad); }
.fa-msg.info { background: var(--panel2); color: var(--dim); }
`;

const h = (tag, attrs = {}, ...kids) => {
  const el = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (v === null || v === undefined || v === false) continue;
    if (k === "class") el.className = v;
    else if (k === "text") el.textContent = v;
    else if (k === "style") el.style.cssText = v;
    else if (k.startsWith("on") && typeof v === "function") el.addEventListener(k.slice(2), v);
    else el.setAttribute(k, v === true ? "" : String(v));
  }
  for (const kid of kids.flat()) {
    if (kid === null || kid === undefined || kid === false) continue;
    el.append(kid.nodeType ? kid : document.createTextNode(String(kid)));
  }
  return el;
};

/* Element.replaceChildren() takes Nodes and strings - NOT arrays and NOT null.
 * A .map() result handed to it straight stringifies to "[object HTMLDivElement]"
 * and a null renders the literal text "null". Both are silent: the page looks
 * broken but nothing throws. setKids flattens and drops the empties the same
 * way h() does, so render() can pass conditionals and lists directly. */
function setKids(el, ...kids) {
  const flat = [];
  for (const k of kids.flat(Infinity)) {
    if (k === null || k === undefined || k === false || k === "") continue;
    flat.push(k.nodeType ? k : document.createTextNode(String(k)));
  }
  el.replaceChildren(...flat);
  return el;
}

function defaultBridge() {
  return {
    async getState() {
      const r = await fetch("/api/state", { headers: { Accept: "application/json" } });
      if (!r.ok) throw new Error(`GET /api/state -> ${r.status}`);
      const snap = await r.json();
      const st = (snap.panels || {})[PANEL];
      if (!st) throw new Error(`snapshot has no "${PANEL}" panel`);
      return st;
    },
    async call(action, params) {
      const r = await fetch("/api/action", {
        method: "POST", headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ panel: PANEL, action, params: params || {} }),
      });
      const body = await r.json().catch(() => ({ ok: false, error: `HTTP ${r.status}` }));
      if (!r.ok || body.ok === false) throw new Error(body.error || `HTTP ${r.status}`);
      const res = body.result === undefined ? body : body.result;
      if (res && res.ok === false) throw new Error(res.error || "action failed");
      return res;
    },
    subscribe(cb) {
      if (typeof EventSource === "undefined") return () => {};
      const es = new EventSource("/api/stream");
      es.addEventListener("state", (ev) => {
        try {
          const snap = JSON.parse(ev.data);
          const st = (snap.panels || {})[PANEL];
          if (st) cb(st);
        } catch {}
      });
      return () => es.close();
    },
  };
}

export function mount(root, opts = {}) {
  const bridge = defaultBridge();
  /* opts is either a host implementing THIS panel's contract - getState(),
   * call(action, params), subscribe(cb) - or the Cortex shell, whose method is
   * call(panel, action, params). Handing the shell straight through sends the
   * ACTION where the server expects the PANEL, and the server answers
   *
   *     HTTP 400  {"ok": false, "error": "panel and action must be strings"}
   *
   * which is a correct message about a request nobody meant to send. Detect
   * the shell by the shape only it has (call + on + state); arity is not
   * decisive, because app.js declares call(panel, action, params = {}) whose
   * .length is 2. */
  const isShell = opts && typeof opts.call === "function"
                  && typeof opts.on === "function" && "state" in opts;

  const getState = opts.getState || (isShell
    ? async () => ((opts.state && opts.state.panels) || {})[PANEL] || null
    : bridge.getState);

  const call = isShell
    ? async (action, params) => {
        const body = await opts.call(PANEL, action, params || {});
        if (!body || body.ok === false) {
          throw new Error((body && body.error) || action + " failed");
        }
        /* api.call resolves to the ENVELOPE; the transport succeeding says
         * nothing about the action succeeding. */
        const res = body.result === undefined ? body : body.result;
        if (res && res.ok === false) throw new Error(res.error || action + " refused");
        return res;
      }
    : (opts.call || bridge.call);

  const subscribe = opts.subscribe || (isShell
    ? (cb) => {
        const fn = (st) => {
          const p = st && st.panels && st.panels[PANEL];
          if (p) cb(p);
        };
        opts.on("state", fn);
        return () => {
          const list = opts.listeners && opts.listeners.state;
          if (!list) return;
          const i = list.indexOf(fn);
          if (i >= 0) list.splice(i, 1);
        };
      }
    : bridge.subscribe);

  if (!document.getElementById("faud-css")) {
    document.head.append(h("style", { id: "faud-css", text: CSS }));
  }
  const el = h("div", { class: "faud" });
  root.replaceChildren(el);

  let state = null;
  let msg = null;
  let unsub = null;
  let vuTimer = null;
  const vuOn = new Set();          // node ids with a live meter
  const vuLevels = new Map();      // id -> {level, db, peak}
  const dragging = new Set();      // ids whose slider the user is holding
  const localVol = new Map();      // optimistic slider values while dragging

  const say = (kind, text) => { msg = { kind, text }; render(); };

  async function act(name, params, label) {
    try {
      const res = await call(name, params || {});
      if (label) say("ok", `${label}: done`);
      return res;
    } catch (err) {
      say("err", String(err.message || err));
      return null;
    }
  }

  async function refresh() {
    try { state = await getState(); render(); }
    catch (err) { say("err", `state: ${err.message || err}`); }
  }

  /* ------------------------------------------------------------ VU loop */

  async function vuTick() {
    if (!vuOn.size) return;
    try {
      const res = await call("vu_read", {});
      const vu = (res && res.vu) || {};
      for (const [id, v] of Object.entries(vu)) {
        vuLevels.set(String(id), v);
        // A meter whose capture died must stop claiming to be live.
        if (v && v.alive === false) vuOn.delete(String(id));
      }
      paintVu();
    } catch { /* one dropped poll is not worth a visible error */ }
  }

  function paintVu() {
    for (const id of vuOn) {
      const v = vuLevels.get(String(id));
      const fill = el.querySelector(`[data-vufill="${id}"]`);
      const peak = el.querySelector(`[data-vupeak="${id}"]`);
      const db = el.querySelector(`[data-vudb="${id}"]`);
      if (!fill) continue;
      const lvl = v ? v.level : 0;
      fill.style.width = `${Math.round(lvl * 100)}%`;
      if (peak) peak.style.left = `${Math.round(Math.min(1, (v ? v.peak : 0)) * 100)}%`;
      if (db) db.textContent = v ? `${v.db.toFixed(1)} dB` : "-- dB";
    }
  }

  function startVuLoop() {
    if (vuTimer) return;
    vuTimer = setInterval(vuTick, VU_POLL_MS);
  }
  function stopVuLoopIfIdle() {
    if (!vuOn.size && vuTimer) { clearInterval(vuTimer); vuTimer = null; }
  }

  async function toggleVu(id) {
    const key = String(id);
    if (vuOn.has(key)) {
      vuOn.delete(key); vuLevels.delete(key);
      await act("vu_stop", { id: Number(id) });
      stopVuLoopIfIdle(); render(); return;
    }
    const res = await act("vu_start", { id: Number(id) });
    if (!res) return;
    vuOn.add(key);
    if (res.vu) vuLevels.set(key, res.vu);
    startVuLoop(); render();
  }

  /* -------------------------------------------------------------- render */

  function render() {
    if (!state) {
      setKids(el, h("div", { class: "fa-msg info" }, "reading the audio graph..."));
      return;
    }
    const sinks = state.sinks || [];
    const sources = (state.sources || []).filter((s) => !s.is_monitor);
    const streams = state.streams || [];
    const dev = (state.devices || [])[0] || null;

    setKids(el, 
      h("div", { class: "fa-head" },
        h("h1", {}, "Audio ", h("span", {}, "//"), " PipeWire"),
        h("span", { class: "fa-sub" },
          `${state.backend || ""} ${state.version || ""}`)),

      msg ? h("div", { class: `fa-msg ${msg.kind}` }, msg.text) : null,

      h("div", { class: "fa-truth" },
        h("b", {}, "Sliders are the wpctl value; PipeWire stores its cube. "),
        (state.volume_curve || {}).verified || "",
        h("span", { class: "why" },
          "Both numbers are shown on every strip so a raw gain can never be "
          + "mistaken for a slider position.")),

      (state.notes || []).map((n) =>
        h("div", { class: "fa-truth" }, h("b", {}, "Note. "), n)),

      h("div", { class: "fa-grid" },
        h("div", { style: "display:flex;flex-direction:column;gap:18px;min-width:0" },
          h("div", { class: "fa-card" },
            h("h2", {}, `Outputs (${sinks.length})`),
            sinks.length ? sinks.map((s) => strip(s, "sink"))
              : h("div", { class: "fa-empty" }, "no sinks")),
          h("div", { class: "fa-card" },
            h("h2", {}, `Applications (${streams.length})`),
            streams.length ? streams.map((s) => strip(s, "stream"))
              : h("div", { class: "fa-empty" },
                  "nothing is playing. Per-application strips appear here as "
                  + "soon as a program opens a stream."))),

        h("div", { style: "display:flex;flex-direction:column;gap:18px;min-width:0" },
          h("div", { class: "fa-card" },
            h("h2", {}, `Inputs (${sources.length})`),
            sources.length ? sources.map((s) => strip(s, "source"))
              : h("div", { class: "fa-empty" }, "no capture devices")),
          dev ? deviceCard(dev) : null,
          unavailableCard())),
    );
    paintVu();
  }

  function strip(node, kind) {
    const v = node.volume || {};
    const id = node.id;
    const key = String(id);
    const shown = dragging.has(key) && localVol.has(key)
      ? localVol.get(key) : (v.display ?? 0);
    const pct = Math.round(shown * 100);
    const muted = v.mute === true;

    const slider = h("input", {
      class: "fa-slide", type: "range", min: "0", max: "1.5", step: "0.01",
      value: String(shown), disabled: muted,
    });
    slider.style.setProperty("--p", `${Math.min(100, (shown / 1.5) * 100)}%`);

    const pctEl = h("span", { class: "pct" }, `${pct}%`);
    const rawEl = h("span", { class: "raw" }, `raw ${(shown ** 3).toFixed(5)}`);

    // Paint locally while dragging so the slider never fights the poller,
    // and only commit on release.
    slider.addEventListener("input", () => {
      const val = Number(slider.value);
      dragging.add(key); localVol.set(key, val);
      slider.style.setProperty("--p", `${Math.min(100, (val / 1.5) * 100)}%`);
      pctEl.textContent = `${Math.round(val * 100)}%`;
      rawEl.textContent = `raw ${(val ** 3).toFixed(5)}`;
    });
    const commit = async () => {
      if (!dragging.has(key)) return;
      const val = Number(slider.value);
      dragging.delete(key);
      await act("set_volume", { id: Number(id), volume: val });
      localVol.delete(key);
      await refresh();
    };
    slider.addEventListener("change", commit);
    slider.addEventListener("pointerup", commit);

    const meterOn = vuOn.has(key);
    return h("div", {
      class: "fa-strip" + (node.is_default ? " def" : "") + (muted ? " muted" : ""),
    },
      h("div", { class: "top" },
        h("span", { class: "nm" + (kind === "stream" ? " app" : "") },
          kind === "stream" ? (node.application || node.description) : node.description),
        node.is_default ? h("span", { class: "fa-badge on" }, "default") : null,
        muted ? h("span", { class: "fa-badge mute" }, "muted") : null,
        kind === "stream" ? h("span", { class: "fa-badge" }, node.direction) : null,
        pctEl),
      slider,
      h("div", { class: "fa-row", style: "gap:7px" },
        h("button", {
          class: "fa-btn sm", onclick: () =>
            act("set_mute", { id: Number(id), mute: "toggle" }).then(refresh),
        }, muted ? "Unmute" : "Mute"),
        h("button", {
          class: "fa-btn sm" + (meterOn ? " on" : ""),
          onclick: () => toggleVu(id),
        }, meterOn ? "VU on" : "VU"),
        kind !== "stream" && !node.is_default
          ? h("button", {
              class: "fa-btn sm",
              onclick: () => act("set_default", { id: Number(id) }, "Default").then(refresh),
            }, "Make default")
          : null,
        h("span", { style: "flex:1" }),
        rawEl,
        h("span", { class: "raw" }, `id ${id}`)),
      meterOn
        ? h("div", { class: "fa-vu" },
            h("div", { class: "track" },
              h("div", { class: "fill", "data-vufill": id }),
              h("div", { class: "peak", "data-vupeak": id })),
            h("span", { class: "db", "data-vudb": id }, "-- dB"))
        : null);
  }

  function deviceCard(dev) {
    const profs = (dev.profiles || []).filter((p) => p.usable);
    const routes = (dev.routes || []);
    return h("div", { class: "fa-card" },
      h("h2", {}, dev.description || "Card"),
      h("div", { class: "fa-sub" },
        `active profile: ${(dev.active_profile || {}).description || "-"}`),
      h("div", { class: "fa-row" }, profs.map((p) =>
        h("button", {
          class: "fa-btn sm" + (p.active ? " on" : ""),
          onclick: () => act("set_profile", { device_id: dev.id, index: p.index },
                             "Profile").then(refresh),
        }, p.description))),
      h("div", { class: "fa-sub", style: "margin-top:4px" }, "Routes"),
      routes.map((r) => h("div", { class: "fa-opt" + (r.usable ? "" : " dis") },
        h("span", { class: "nm" }, `${r.description}`),
        h("span", { class: "fa-badge" }, r.direction),
        r.active ? h("span", { class: "fa-badge on" }, "active") : null,
        r.usable
          ? h("button", {
              class: "fa-btn sm", disabled: r.active,
              onclick: () => act("set_route", { device_id: dev.id, index: r.index },
                                 "Route").then(refresh),
            }, "Select")
          : h("span", { class: "why" }, "unavailable - nothing plugged in"))));
  }

  function unavailableCard() {
    const un = (state.unavailable_outputs || []).filter((u) => u.kind === "profile");
    if (!un.length) return null;
    return h("div", { class: "fa-card" },
      h("h2", {}, `HDMI and other unavailable outputs (${un.length})`),
      h("div", { class: "fa-truth" },
        h("b", {}, "Present in hardware, not connected. "),
        "These are listed disabled rather than hidden, so you can tell "
        + "'this machine has no HDMI audio' apart from 'nothing is plugged in'."),
      un.slice(0, 8).map((u) => h("div", { class: "fa-opt dis" },
        h("span", { class: "nm" }, u.description),
        h("span", { class: "why" }, "available=no"))),
      un.length > 8 ? h("div", { class: "fa-sub" }, `+ ${un.length - 8} more`) : null,
      h("div", { class: "fa-sub" },
        "ALSA PCMs present: " + ((state.alsa || {}).pcm || []).length));
  }

  /* --------------------------------------------------------- lifecycle */

  refresh();
  try {
    unsub = subscribe((st) => {
      // Never re-render out from under a slider the user is holding.
      if (dragging.size) { state = st; return; }
      state = st; render();
    });
  } catch { unsub = null; }

  return {
    refresh,
    get state() { return state; },
    destroy() {
      if (vuTimer) clearInterval(vuTimer);
      vuTimer = null;
      // Leaving a pw-record running would hold a capture stream open forever.
      if (vuOn.size) { try { call("vu_stop", {}); } catch {} vuOn.clear(); }
      if (typeof unsub === "function") { try { unsub(); } catch {} }
      root.replaceChildren();
    },
  };
}

export default { mount, PALETTE };
