/*
 * FPMS Cortex - SENSORS panel UI.
 *
 * THE PANEL YOU OPEN WHEN THE MACHINE FEELS HOT. It is READ-ONLY and says so:
 * there is no fan on this chassis, no PWM channel on any hwmon and no
 * /sys/firmware/acpi/platform_profile, so a fan slider here would be a control
 * wired to nothing. The only lever against heat on this machine is the power
 * limit, and that already lives on the Power panel - a second slider for the
 * same register would let two panels disagree about one number.
 *
 * WHAT IT IS HONEST ABOUT
 * -----------------------
 * * TWO limits, not one. 95 C is the FPMS working limit; the kernel's own
 *   trips are 98 C (acpitz critical) and 100 C (coretemp Tjmax). Headroom is
 *   shown against both because by Tjmax the clocks have already collapsed and
 *   the decision needed making earlier. The trips are listed underneath so the
 *   disagreement is visible rather than resolved silently.
 * * x86_pkg_temp's trip points read -274 C. That is below absolute zero: the
 *   interface exists and carries no thresholds. Shown as UNSET, not as a
 *   temperature and not hidden.
 * * The battery reads 0 W. AC is online and the pack is Full, so nothing is
 *   flowing - the panel prints that sentence rather than leaving a zero that
 *   is indistinguishable from a dead sensor, and it refuses to compute a
 *   runtime estimate from it.
 * * Live watts are not readable. energy_uj is 0400 root:root (the CVE-2020-8694
 *   mitigation), so the RAPL card shows the LIMITS - which are readable and
 *   real - and states why the draw is missing instead of drawing a zero bar.
 *
 * SPARKLINES COST THE BACKEND NOTHING. They are a ring buffer in this module,
 * filled from the state frames the shell already streams. The backend keeps no
 * history, so a panel nobody is looking at costs nothing to keep warm, and
 * opening this panel does not add a per-tick allocation to state().
 *
 * CONTRACT
 *   mount(rootEl, opts) -> { update(fullState), refresh(), destroy() }
 */

export const PALETTE = {
  bg: "#090a16",
  accent: "#a97bff",
  cool: "#62a8ff",
  fg: "#eaeaf8",
};

const PANEL = "sensors";

/* Ring buffer depth. At the ~5 s refresh this panel's cost earns it, 240
 * samples is about twenty minutes - long enough to see a thermal ramp, short
 * enough that the arrays never matter. */
const HISTORY = 240;
const MIN_SAMPLE_MS = 900;      // the SSE stream is 4 Hz; the data is not

const CSS = `
.fsen {
  --bg: ${PALETTE.bg};
  --accent: ${PALETTE.accent};
  --cool: ${PALETTE.cool};
  --fg: ${PALETTE.fg};
  --dim: color-mix(in srgb, var(--fg) 54%, transparent);
  --faint: color-mix(in srgb, var(--fg) 12%, transparent);
  --panel: color-mix(in srgb, var(--fg) 4%, var(--bg));
  --panel2: color-mix(in srgb, var(--fg) 7%, var(--bg));
  --warn: #ffb020;
  --bad: #ff4d4d;
  --good: #3fd88a;
  background: var(--bg); color: var(--fg);
  font: 14px/1.5 ui-sans-serif, system-ui, -apple-system, "Segoe UI", sans-serif;
  padding: 22px; display: flex; flex-direction: column; gap: 18px;
  box-sizing: border-box;
}
.fsen * { box-sizing: border-box; }
.fsen h1 { font-size: 15px; letter-spacing: .18em; text-transform: uppercase;
           margin: 0; font-weight: 650; }
.fsen h1 span { color: var(--accent); }
.fn-head { display: flex; align-items: baseline; gap: 14px; flex-wrap: wrap; }
.fn-sub { color: var(--dim); font-size: 12px; }

.fs-grid { display: grid; grid-template-columns: minmax(0,1fr) minmax(0,1fr);
  gap: 18px; align-items: start; }
@media (max-width: 940px) { .fs-grid { grid-template-columns: 1fr; } }

.fs-card { background: var(--panel); border: 1px solid var(--faint);
  border-radius: 10px; padding: 16px; display: flex; flex-direction: column;
  gap: 12px; }
.fs-card > header { display: flex; align-items: center; gap: 10px; }
.fs-card > header h2 { margin: 0; flex: 1; font-size: 11px; letter-spacing: .16em;
  text-transform: uppercase; color: var(--dim); font-weight: 620; }
.fs-tag { font-size: 9.5px; letter-spacing: .12em; text-transform: uppercase;
  padding: 3px 7px; border-radius: 4px; font-weight: 650;
  border: 1px solid var(--faint); color: var(--dim); white-space: nowrap; }

/* the hero: package temperature and the distance to the working limit */
.fs-hero { display: flex; gap: 22px; align-items: flex-end; flex-wrap: wrap; }
.fs-hero .big { font: 650 54px/1 ui-sans-serif, system-ui, sans-serif;
  font-variant-numeric: tabular-nums; }
.fs-hero .big.warm { color: var(--warn); }
.fs-hero .big.hot { color: var(--bad); }
.fs-hero .side { display: flex; flex-direction: column; gap: 3px; }
.fs-hero .l { font-size: 10px; letter-spacing: .13em; text-transform: uppercase;
  color: var(--dim); font-weight: 620; }
.fs-hero .v { font: 600 17px/1.2 ui-sans-serif, system-ui, sans-serif;
  font-variant-numeric: tabular-nums; }

.fs-gauge { height: 9px; border-radius: 5px; background: var(--faint);
  overflow: hidden; position: relative; }
.fs-gauge > i { display: block; height: 100%;
  background: linear-gradient(90deg, var(--cool), var(--accent) 72%, var(--bad)); }
.fs-gauge > b { position: absolute; top: -3px; width: 2px; height: 15px;
  background: var(--fg); opacity: .55; }
.fs-scale { display: flex; justify-content: space-between; font-size: 10px;
  color: var(--dim); font-variant-numeric: tabular-nums; }

.fs-tab { width: 100%; border-collapse: collapse; font-size: 12px; }
.fs-tab th { text-align: left; font-size: 9px; letter-spacing: .13em;
  text-transform: uppercase; color: var(--dim); font-weight: 650;
  padding: 4px 8px 6px; border-bottom: 1px solid var(--faint); }
.fs-tab td { padding: 5px 8px; border-bottom: 1px solid var(--faint);
  font-variant-numeric: tabular-nums; }
.fs-tab tr:last-child td { border-bottom: none; }
.fs-tab td.num { text-align: right; font-family: ui-monospace,
  "DejaVu Sans Mono", monospace; }
.fs-tab td.dim, .fs-tab td .dim { color: var(--dim); }
.fs-tab td.warm { color: var(--warn); }
.fs-tab td.hot { color: var(--bad); font-weight: 650; }
.fs-tab .chip { color: var(--dim); font-size: 11px; }
.fs-tab tr.spark td { padding: 0 8px 7px; border-bottom: 1px solid var(--faint); }

.fs-row { display: flex; align-items: baseline; gap: 12px; }
.fs-row .k { color: var(--dim); font-size: 12px; }
.fs-row .v { margin-left: auto; font-variant-numeric: tabular-nums;
  font-family: ui-monospace, "DejaVu Sans Mono", monospace; font-size: 12.5px; }

.fs-note { font-size: 11.5px; color: var(--dim); line-height: 1.55; }
.fs-note b { color: var(--fg); }
.fs-note code { font-family: ui-monospace, "DejaVu Sans Mono", monospace;
  font-size: 11px; color: var(--cool); }
.fs-warnbox { border-left: 3px solid var(--warn);
  background: color-mix(in srgb, var(--warn) 8%, transparent);
  padding: 10px 13px; border-radius: 0 7px 7px 0; font-size: 12px; }
.fs-warnbox b { color: var(--warn); }
.fs-truth { border-left: 3px solid var(--accent);
  background: color-mix(in srgb, var(--accent) 7%, transparent);
  padding: 11px 14px; border-radius: 0 7px 7px 0; font-size: 12.5px; }
.fs-truth b { color: var(--accent); }

/* width:100% with preserveAspectRatio="none" on the viewBox lets one series
   fill whatever column it lands in while the y-domain stays fixed, so the
   lines remain comparable across cards of different widths. */
.fs-spark { display: block; width: 100%; }
.fs-legend { display: flex; gap: 14px; flex-wrap: wrap; font-size: 11px;
  color: var(--dim); }
.fs-legend i { display: inline-block; width: 10px; height: 3px;
  border-radius: 2px; margin-right: 5px; vertical-align: middle; }
.fs-spin { display: inline-block; width: 9px; height: 9px; margin-right: 7px;
  border: 2px solid var(--faint); border-top-color: var(--accent);
  border-radius: 50%; animation: fs-spin .8s linear infinite; }
@keyframes fs-spin { to { transform: rotate(360deg); } }
`;

/* ------------------------------------------------------------------ utils */

const SVG_NS = "http://www.w3.org/2000/svg";

const h = (tag, attrs = {}, ...kids) => {
  const el = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (v === null || v === undefined || v === false) continue;
    if (k === "class") el.className = v;
    else if (k === "text") el.textContent = v;
    else if (k.startsWith("on") && typeof v === "function") el.addEventListener(k.slice(2), v);
    else el.setAttribute(k, v === true ? "" : String(v));
  }
  for (const kid of kids.flat(Infinity)) {
    if (kid === null || kid === undefined || kid === false || kid === "") continue;
    el.append(kid.nodeType ? kid : document.createTextNode(String(kid)));
  }
  return el;
};

/* SVG elements need createElementNS. document.createElement("svg") makes an
 * HTMLUnknownElement that lays out as an inline box and renders NOTHING -
 * silently, which is the worst way for a sparkline to fail. */
const s = (tag, attrs = {}, ...kids) => {
  const el = document.createElementNS(SVG_NS, tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (v === null || v === undefined || v === false) continue;
    el.setAttribute(k, String(v));
  }
  for (const kid of kids.flat(Infinity)) {
    if (kid === null || kid === undefined || kid === false || kid === "") continue;
    el.append(kid);
  }
  return el;
};

function setKids(el, ...kids) {
  const flat = [];
  for (const k of kids.flat(Infinity)) {
    if (k === null || k === undefined || k === false || k === "") continue;
    flat.push(k.nodeType ? k : document.createTextNode(String(k)));
  }
  el.replaceChildren(...flat);
  return el;
}

const fmt = (v, unit = "", dp = 1) =>
  (v === null || v === undefined || Number.isNaN(Number(v)))
    ? "-" : `${Number(v).toFixed(dp)}${unit}`;

/* One sparkline. Fixed y-domain so two lines drawn side by side are
 * comparable - an auto-scaled sparkline makes a 2 C wobble look like a
 * thermal event, which is exactly the wrong lesson on this panel. */
function spark(series, { w = 260, hgt = 30, lo = 30, hi = 100, colour = PALETTE.cool } = {}) {
  const pts = (series || []).filter((v) => typeof v === "number" && !Number.isNaN(v));
  if (pts.length < 2) {
    return s("svg", { class: "fs-spark", width: w, height: hgt,
      viewBox: `0 0 ${w} ${hgt}`, preserveAspectRatio: "none" },
      s("text", { x: 2, y: hgt / 2 + 4, fill: "currentColor",
        "font-size": "10", opacity: ".55" }, "collecting..."));
  }
  const span = Math.max(1e-6, hi - lo);
  const step = w / Math.max(1, pts.length - 1);
  const y = (v) => hgt - 1 - ((Math.min(hi, Math.max(lo, v)) - lo) / span) * (hgt - 2);
  const d = pts.map((v, i) => `${i ? "L" : "M"}${(i * step).toFixed(2)},${y(v).toFixed(2)}`).join("");
  const area = `${d}L${w},${hgt}L0,${hgt}Z`;
  return s("svg", { class: "fs-spark", width: w, height: hgt,
    viewBox: `0 0 ${w} ${hgt}`, preserveAspectRatio: "none" },
    s("path", { d: area, fill: colour, "fill-opacity": ".13" }),
    s("path", { d, fill: "none", stroke: colour, "stroke-width": "1.5",
      "stroke-linejoin": "round", "stroke-linecap": "round" }));
}

/* ---------------------------------------------------------------- bridge */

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
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ panel: PANEL, action, params: params || {} }),
      });
      const body = await r.json().catch(() => ({ ok: false, error: `HTTP ${r.status}` }));
      // Unwrap both: the outer ok belongs to the dispatch, the refusal is
      // inside result. This panel exposes no actions, but the bridge stays
      // correct so it never becomes the reason a future one looks like it
      // succeeded.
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
        } catch { /* a torn frame is not worth tearing the UI down for */ }
      });
      return () => es.close();
    },
  };
}

/* ------------------------------------------------------------------ mount */

export function mount(root, opts = {}) {
  const bridge = defaultBridge();
  const isShell = typeof opts.call === "function"
    && typeof opts.on === "function" && "state" in opts;
  const getState = opts.getState
    || (isShell ? async () => (((opts.state || {}).panels) || {})[PANEL] : bridge.getState);
  const subscribe = opts.subscribe || (isShell ? null : bridge.subscribe);

  if (!document.getElementById("fsen-css")) {
    document.head.append(h("style", { id: "fsen-css", text: CSS }));
  }

  const el = h("div", { class: "fsen" });
  root.replaceChildren(el);

  let state = null;
  let unsub = null;

  /* THE HISTORY LIVES HERE, NOT IN THE BACKEND. Keyed by "chip/label" so a
   * driver appearing or disappearing adds or drops a line instead of shifting
   * every other series along by one. */
  const hist = new Map();
  let lastSample = 0;

  function push(key, value) {
    if (typeof value !== "number" || Number.isNaN(value)) return;
    let a = hist.get(key);
    if (!a) { a = []; hist.set(key, a); }
    a.push(value);
    if (a.length > HISTORY) a.splice(0, a.length - HISTORY);
  }

  function sample(st) {
    const now = Date.now();
    // The shell streams at 4 Hz but this panel's data only changes every few
    // seconds. Rate-limiting the buffer keeps the sparkline a time series
    // rather than a picture of the SSE cadence.
    if (now - lastSample < MIN_SAMPLE_MS) return;
    lastSample = now;
    for (const c of st.chips || []) {
      for (const t of c.temps || []) {
        push(`${c.name}/${t.label || t.key}`, t.temp_c);
      }
    }
    const b = st.battery;
    if (b && typeof b.power_w === "number") push("battery/watts", b.power_w);
  }

  async function refresh() {
    try {
      const st = await getState();
      if (st) { state = st; sample(st); render(); }
    } catch { /* the panel keeps its last good frame rather than blanking */ }
  }

  /* -------------------------------------------------------------- render */

  function render() {
    if (!state) {
      setKids(el, h("div", { class: "fs-note" },
        h("span", { class: "fs-spin" }), "reading every hwmon..."));
      return;
    }
    const lim = state.limits || {};
    const pkg = state.package || null;
    const hot = state.hottest || null;
    const chips = state.chips || [];

    setKids(el,
      h("div", { class: "fn-head" },
        h("h1", {}, "Sensors ", h("span", {}, "//"), " thermal"),
        h("span", { class: "fn-sub" },
          `${chips.length} hwmon chips, `
          + `${chips.reduce((n, c) => n + (c.temps || []).length, 0)} temperature `
          + "channels - read-only")),

      heroCard(pkg, hot, lim),

      h("div", { class: "fs-grid" },
        h("div", { style: "display:flex;flex-direction:column;gap:18px;min-width:0" },
          chipsCard(chips),
          zonesCard(state.zones || [], lim)),
        h("div", { style: "display:flex;flex-direction:column;gap:18px;min-width:0" },
          radioCard(state.radio),
          batteryCard(state.battery, state.ac),
          raplCard(state.rapl || {}),
          coolingCard(state.cooling || {}))),

      h("div", { class: "fs-note" },
        (state.notes || []).map((n) => h("div", {}, "- ", n)),
        h("div", {}, "- ",
          (state.history || {}).note
          || "history is kept in the browser, not the backend.")));
  }

  function heroCard(pkg, hot, lim) {
    const t = pkg && pkg.temp_c;
    const band = pkg && pkg.band;
    const working = lim.working_c || 95;
    const tj = lim.tjmax_c || 100;
    const lo = 30;
    const pct = t === null || t === undefined ? 0
      : Math.max(0, Math.min(100, ((t - lo) / (tj - lo)) * 100));
    const key = pkg ? `coretemp/${pkg.label}` : null;

    return h("div", { class: "fs-card" },
      h("header", {}, h("h2", {}, "Package"),
        h("span", { class: "fs-tag" }, "sysfs, live")),
      h("div", { class: "fs-hero" },
        h("div", { class: `big ${band === "hot" ? "hot" : band === "warm" ? "warm" : ""}` },
          fmt(t, " °C", 1)),
        h("div", { class: "side" },
          h("div", { class: "l" }, `headroom to the ${working} °C working limit`),
          h("div", { class: "v" }, fmt(lim.headroom_c, " °C", 1))),
        h("div", { class: "side" },
          h("div", { class: "l" }, `headroom to Tjmax ${tj} °C`),
          h("div", { class: "v" }, fmt(lim.headroom_tjmax_c, " °C", 1))),
        hot ? h("div", { class: "side" },
          h("div", { class: "l" }, "hottest die"),
          h("div", { class: "v" }, `${hot.label} ${fmt(hot.temp_c, " °C", 1)}`)) : null),

      h("div", { class: "fs-gauge" },
        h("i", { style: `width:${pct.toFixed(1)}%` }),
        h("b", { style: `left:${(((working - lo) / (tj - lo)) * 100).toFixed(1)}%`,
          title: `${working} °C working limit` })),
      h("div", { class: "fs-scale" },
        h("span", {}, `${lo} °C`),
        h("span", {}, `${working} °C working`),
        h("span", {}, `${tj} °C Tjmax`)),

      key ? spark(hist.get(key), { w: 900, hgt: 46, lo: 30, hi: tj,
        colour: PALETTE.accent }) : null,

      h("div", { class: "fs-truth" }, h("b", {}, "Two limits, deliberately. "),
        lim.explain || ""));
  }

  function chipsCard(chips) {
    const rows = [];
    for (const c of chips) {
      for (const t of c.temps || []) {
        const key = `${c.name}/${t.label || t.key}`;
        rows.push(h("tr", {},
          h("td", {}, t.label || t.key,
            h("span", { class: "chip" }, ` ${c.name}`)),
          h("td", { class: `num ${t.band === "hot" ? "hot" : t.band === "warm" ? "warm" : ""}` },
            fmt(t.temp_c, " °C", 1)),
          h("td", { class: "num dim" }, fmt(t.headroom_working_c, "", 1)),
          h("td", { class: "num dim" },
            t.crit_c ? fmt(t.crit_c, " °C", 0) : "-")));
        rows.push(h("tr", { class: "spark" },
          h("td", { colspan: 4, style: "color:var(--dim)" },
            spark(hist.get(key), { w: 460, hgt: 22, lo: 30, hi: 100,
              colour: t.band === "hot" ? "#ff4d4d"
                : t.band === "warm" ? "#ffb020" : PALETTE.cool }))));
      }
      // A chip that registers but exposes no channel is worth a row: it is
      // why "AC0" appears in the hwmon list and reports nothing.
      if (!(c.temps || []).length && !(c.voltages || []).length
        && !(c.powers || []).length) {
        rows.push(h("tr", {},
          h("td", { class: "dim" }, c.name,
            h("span", { class: "chip" }, ` ${c.hwmon}`)),
          h("td", { colspan: 3, class: "dim" },
            "registers as a device but exposes no channels")));
      }
    }
    return h("div", { class: "fs-card" },
      h("header", {}, h("h2", {}, "Every hwmon on this machine"),
        h("span", { class: "fs-tag" }, "read-only")),
      h("table", { class: "fs-tab" },
        h("tr", {}, h("th", {}, "sensor"), h("th", {}, "now"),
          h("th", {}, "to 95 °C"), h("th", {}, "crit")),
        rows),
      h("div", { class: "fs-note" },
        "Every line is drawn on the same 30-100 °C scale, so two of them "
        + "side by side are comparable. An auto-scaled sparkline makes a 2 "
        + "°C wobble look like a thermal event."));
  }

  function radioCard(r) {
    if (!r) return null;
    return h("div", { class: "fs-card" },
      h("header", {}, h("h2", {}, "WiFi radio"),
        h("span", { class: "fs-tag" }, "ath10k_hwmon")),
      h("div", { class: "fs-hero" },
        h("div", { class: `big ${r.band === "hot" ? "hot" : r.band === "warm" ? "warm" : ""}`,
          style: "font-size:38px" }, fmt(r.temp_c, " °C", 1)),
        h("div", { class: "side" },
          h("div", { class: "l" }, "die"),
          h("div", { class: "v" }, r.label || "radio"))),
      spark(hist.get("ath10k_hwmon/ath10k_hwmon"),
        { w: 420, hgt: 28, lo: 30, hi: 100, colour: PALETTE.cool }),
      h("div", { class: "fs-note" }, r.note || ""));
  }

  function batteryCard(b, ac) {
    if (!b) {
      return h("div", { class: "fs-card" },
        h("header", {}, h("h2", {}, "Battery")),
        h("div", { class: "fs-note" }, "no BAT0 under /sys/class/power_supply."));
    }
    const row = (k, v, title) => h("div", { class: "fs-row", title: title || "" },
      h("span", { class: "k" }, k), h("span", { class: "v" }, v));
    return h("div", { class: "fs-card" },
      h("header", {}, h("h2", {}, "Battery and adapter"),
        h("span", { class: "fs-tag" }, ac && ac.online ? "on mains" : "on battery")),
      h("div", { class: "fs-hero" },
        h("div", { class: "big", style: "font-size:38px" },
          fmt(b.capacity_pct, "%", 0)),
        h("div", { class: "side" },
          h("div", { class: "l" }, "status"),
          h("div", { class: "v" }, b.status || "-")),
        h("div", { class: "side" },
          h("div", { class: "l" }, "health"),
          h("div", { class: "v" }, fmt(b.health_pct, "%", 1)))),
      row("Voltage", fmt(b.voltage_v, " V", 3),
        `design minimum ${fmt(b.voltage_min_design_v, " V", 2)}`),
      row("Current", fmt(b.current_a, " A", 3)),
      row("Power", fmt(b.power_w, " W", 2)),
      row("Energy", `${fmt(b.energy_now_wh, "", 2)} / ${fmt(b.energy_full_wh, " Wh", 2)}`),
      row("Design capacity", fmt(b.energy_design_wh, " Wh", 2)),
      row("Cycles", b.cycle_count === null || b.cycle_count === undefined
        ? "-" : String(b.cycle_count)),
      row("Runtime estimate",
        b.runtime_h ? `${fmt(b.runtime_h, " h", 2)}`
          : (b.time_to_full_h ? `${fmt(b.time_to_full_h, " h to full", 2)}`
            : "not offered")),
      b.power_note ? h("div", { class: "fs-warnbox" }, b.power_note) : null,
      b.health_note ? h("div", { class: "fs-note" }, b.health_note) : null,
      h("div", { class: "fs-note" },
        "A runtime estimate divided out of a 0 W draw is a division by zero "
        + "wearing a unit, so it is withheld rather than shown as infinity or "
        + "as a plausible-looking number."));
  }

  function raplCard(rp) {
    const doms = rp.domains || [];
    return h("div", { class: "fs-card" },
      h("header", {}, h("h2", {}, "Power limits (RAPL)"),
        h("span", { class: "fs-tag" }, rp.energy_readable ? "live" : "limits only")),
      h("table", { class: "fs-tab" },
        h("tr", {}, h("th", {}, "domain"), h("th", {}, "constraint"),
          h("th", {}, "limit"), h("th", {}, "window")),
        doms.map((d) => (d.constraints || []).map((c) => h("tr", {},
          h("td", {}, d.name, h("span", { class: "chip" }, ` ${d.domain}`)),
          h("td", { class: "dim" }, c.name),
          h("td", { class: "num" }, fmt(c.limit_w, " W", 1)),
          h("td", { class: "num dim" }, fmt(c.window_s, " s", 3)))))),
      rp.why
        ? h("div", { class: "fs-warnbox" }, h("b", {}, "No live watts. "), rp.why)
        : null,
      h("div", { class: "fs-note" }, rp.note || ""));
  }

  function zonesCard(zones, lim) {
    return h("div", { class: "fs-card" },
      h("header", {}, h("h2", {}, "Kernel thermal zones and trips"),
        h("span", { class: "fs-tag" }, "/sys/class/thermal")),
      h("table", { class: "fs-tab" },
        h("tr", {}, h("th", {}, "zone"), h("th", {}, "now"), h("th", {}, "trips")),
        zones.map((z) => h("tr", {},
          h("td", {}, z.type, h("span", { class: "chip" }, ` ${z.zone}`)),
          h("td", { class: "num" }, fmt(z.temp_c, " °C", 1)),
          h("td", { class: "dim" },
            (z.trips || []).length
              ? (z.trips || []).map((t, i) => h("span", {},
                i ? ", " : "", t.type || "trip", " ",
                t.unset
                  ? h("span", { title: "the kernel reports -274 °C: below "
                    + "absolute zero, i.e. no threshold is set" }, "UNSET")
                  : fmt(t.temp_c, " °C", 0)))
              : "no trips")))),
      h("div", { class: "fs-note" },
        "These are the kernel's own thresholds and they do not agree with the "
        + `${lim.working_c || 95} °C working limit above - that is the `
        + "point. The working limit is lower on purpose."));
  }

  function coolingCard(c) {
    return h("div", { class: "fs-card" },
      h("header", {}, h("h2", {}, "Cooling"),
        h("span", { class: "fs-tag" }, "nothing to control")),
      h("div", { class: "fs-row" }, h("span", { class: "k" }, "Fan / PWM channels"),
        h("span", { class: "v" }, c.fans_detected ? "present" : "none")),
      h("div", { class: "fs-row" }, h("span", { class: "k" }, "ACPI platform_profile"),
        h("span", { class: "v" }, c.has_platform_profile ? "present" : "absent")),
      h("div", { class: "fs-truth" }, h("b", {}, "No fan slider, on purpose. "),
        c.note || ""));
  }

  /* --------------------------------------------------------- lifecycle */

  refresh();
  if (isShell && typeof opts.on === "function") {
    opts.on("state", (snap) => {
      const st = ((snap || {}).panels || {})[PANEL];
      if (st) { state = st; sample(st); render(); }
    });
  } else if (subscribe) {
    try {
      unsub = subscribe((st) => { state = st; sample(st); render(); });
    } catch { unsub = null; }
  }

  return {
    update(snap) {
      const st = ((snap || {}).panels || {})[PANEL]
        || (snap && Array.isArray(snap.chips) ? snap : null);
      if (st) { state = st; sample(st); render(); }
    },
    refresh,
    get state() { return state; },
    /* Exposed so the fixture can prove the ring buffer is bounded and that
     * this is where history lives. */
    get history() { return hist; },
    destroy() {
      if (typeof unsub === "function") { try { unsub(); } catch {} }
      hist.clear();
      root.replaceChildren();
    },
  };
}

export default { mount, PALETTE };
