/*
 * FPMS Cortex - POWER / PERFORMANCE PROFILES + RESOURCE GOVERNOR panel UI.
 *
 * WHAT THIS PANEL IS HONEST ABOUT
 * -------------------------------
 * 1. This is a 15 W i7-7500U. The firmware ships PL1 at 25 W (cTDP-up) on a
 *    cooler sized for 15 W, and when it does, the package sits on its throttle
 *    point. It is currently clamped back to 15 W. So "Speed" is not free
 *    performance - it is a deliberate heat trade, and the button says so
 *    before you press it, not after.
 *
 * 2. Raising PL1 above nominal ALSO needs /run/fpms/power-mode-override, or
 *    fpms-selfheal silently re-clamps it within 120 s. The Speed card renders
 *    that file as a first-class setting with its own read-back, because a
 *    profile that reverts 2 minutes later while the UI still says "applied"
 *    is worse than one that never applied.
 *
 * 3. There is NO fan control and NO ACPI platform_profile on this machine.
 *    There is no fan curve in here. Not a greyed-out one, not a fake one.
 *
 * 4. /sys writes fail silently for a non-root uid: the write returns success
 *    and the value does not change. EVERY setting in here is rendered as
 *    requested-vs-READ-BACK, and anything that did not take is marked NOT
 *    TAKEN in red. The backend re-reads /sys; this panel never assumes.
 *
 * 5. Live package watts are ROOT-ONLY here. energy_uj is 0400 root:root
 *    (CVE-2020-8694 RAPL side-channel mitigation) and perf_event_paranoid=3
 *    closes the PMU route too. When the backend cannot read it, this panel
 *    shows the tile BLOCKED with the reason and the exact root command. It
 *    does not substitute battery power_now and call it package power - on
 *    mains with a full battery that number is 0.0 W, which would read as a
 *    working meter showing an impossible value.
 *
 * 6. IOWeight is UNAVAILABLE on this machine and the slider is disabled with
 *    the reason on screen. The `io` controller exists at the cgroup root but
 *    is not in the root's cgroup.subtree_control, so no io.weight file is
 *    created anywhere below it. `systemctl set-property IOWeight=20` returns
 *    0 and `systemctl show` then reports IOWeight=20 forever. That is a lie,
 *    measured. The panel shows systemd's claim next to the kernel's files
 *    precisely so you can see the two disagree.
 *
 * CONTRACT
 * --------
 *   mount(rootElement, api) -> { update(state), destroy(), refresh() }
 *
 *   api.call(panel, action, params) -> Promise<result>
 *   api.state                       -> latest telemetry (may be the whole
 *                                      cortex state or just this panel's)
 *
 * A 2-argument api.call(action, params) - the older panel convention - is
 * detected and adapted, so this mounts under either host.
 */

export const PALETTE = {
  bg: "#090a16",
  accent: "#a97bff",
  cool: "#62a8ff",
  fg: "#eaeaf8",
};

const PANEL = "power";

/* Live poll cadence. The backend's `live` action reads sysfs only and
 * deliberately does NOT shell out to systemctl, which is what makes 1.5 s
 * safe on a 2-core part. Do not point this at `refresh`. */
const LIVE_MS = 1500;
const TRACE_N = 90; /* ~2 min of history at 1.5 s */

/* ------------------------------------------------------------------ style */

const CSS = `
.fpwr {
  --bg: ${PALETTE.bg};
  --accent: ${PALETTE.accent};
  --cool: ${PALETTE.cool};
  --fg: ${PALETTE.fg};
  --dim: color-mix(in srgb, var(--fg) 55%, transparent);
  --faint: color-mix(in srgb, var(--fg) 11%, transparent);
  --hair: color-mix(in srgb, var(--fg) 16%, transparent);
  --panel: color-mix(in srgb, var(--fg) 4%, var(--bg));
  --panel2: color-mix(in srgb, var(--fg) 7%, var(--bg));
  --warn: #ffb020;
  --bad: #ff4d4d;
  --good: #3fd88a;
  background: var(--bg); color: var(--fg);
  font: 14px/1.5 ui-sans-serif, system-ui, -apple-system, "Segoe UI", sans-serif;
  padding: 22px; display: flex; flex-direction: column; gap: 20px;
  box-sizing: border-box; min-height: 100%;
  -webkit-font-smoothing: antialiased;
}
.fpwr *, .fpwr *::before, .fpwr *::after { box-sizing: border-box; }
.fpwr h2, .fpwr h3, .fpwr h4 { margin: 0; font-weight: 600; letter-spacing: .01em; }
.fpwr h2 { font-size: 19px; }
.fpwr h3 { font-size: 15px; }
.fpwr h4 { font-size: 13px; }
.fpwr .mono { font-family: ui-monospace, "JetBrains Mono", "SF Mono", Menlo, monospace; }

.fpwr-head { display: flex; align-items: flex-start; gap: 16px; flex-wrap: wrap; }
.fpwr-head .grow { flex: 1 1 320px; min-width: 260px; }
.fpwr-sub { color: var(--dim); font-size: 12.5px; margin-top: 3px; }

.fpwr-chips { display: flex; gap: 7px; flex-wrap: wrap; }
.fpwr-chip {
  border: 1px solid var(--hair); border-radius: 999px;
  padding: 3px 11px; font-size: 11.5px; color: var(--dim);
  background: var(--panel); white-space: nowrap;
}
.fpwr-chip b { color: var(--fg); font-weight: 600; }
.fpwr-chip.on  { border-color: color-mix(in srgb, var(--good) 55%, transparent); color: var(--good); }
.fpwr-chip.hot { border-color: color-mix(in srgb, var(--accent) 60%, transparent); color: var(--accent); }
.fpwr-chip.bad { border-color: color-mix(in srgb, var(--bad) 60%, transparent); color: var(--bad); }

/* ---- section shell */
.fpwr-sec { border: 1px solid var(--hair); border-radius: 12px; background: var(--panel);
            padding: 16px 17px; display: flex; flex-direction: column; gap: 13px; }
.fpwr-sec > header { display: flex; align-items: baseline; gap: 10px; flex-wrap: wrap; }
.fpwr-sec > header .note { color: var(--dim); font-size: 12px; flex: 1 1 240px; }

/* ---- truth banner */
.fpwr-truth {
  border: 1px solid color-mix(in srgb, var(--accent) 45%, transparent);
  border-left: 3px solid var(--accent);
  border-radius: 10px; background: color-mix(in srgb, var(--accent) 8%, var(--bg));
  padding: 13px 15px; display: flex; flex-direction: column; gap: 7px;
}
.fpwr-truth .t { font-weight: 600; color: var(--accent); font-size: 13px;
                 letter-spacing: .06em; text-transform: uppercase; }
.fpwr-truth p { margin: 0; font-size: 13px; color: var(--fg); }
.fpwr-truth p.d { color: var(--dim); }
.fpwr-truth b { color: var(--accent); }

.fpwr-warn {
  border: 1px solid color-mix(in srgb, var(--warn) 40%, transparent);
  border-left: 3px solid var(--warn); border-radius: 8px;
  background: color-mix(in srgb, var(--warn) 7%, var(--bg));
  padding: 10px 13px; font-size: 12.5px; color: var(--fg);
}
.fpwr-warn b { color: var(--warn); }
.fpwr-bad {
  border: 1px solid color-mix(in srgb, var(--bad) 40%, transparent);
  border-left: 3px solid var(--bad); border-radius: 8px;
  background: color-mix(in srgb, var(--bad) 8%, var(--bg));
  padding: 10px 13px; font-size: 12.5px;
}
.fpwr-bad b { color: var(--bad); }

/* ---- profile buttons */
.fpwr-profiles { display: grid; grid-template-columns: repeat(auto-fit, minmax(258px, 1fr)); gap: 14px; }
.fpwr-prof {
  position: relative; text-align: left; cursor: pointer; color: inherit; font: inherit;
  border: 1px solid var(--hair); border-radius: 12px; background: var(--panel2);
  padding: 16px 16px 14px; display: flex; flex-direction: column; gap: 9px;
  transition: border-color .12s, background .12s, transform .08s;
}
.fpwr-prof:hover { border-color: color-mix(in srgb, var(--cool) 55%, transparent); }
.fpwr-prof:active { transform: translateY(1px); }
.fpwr-prof.sel { border-color: var(--cool); background: color-mix(in srgb, var(--cool) 9%, var(--bg));
                 box-shadow: 0 0 0 1px color-mix(in srgb, var(--cool) 45%, transparent) inset; }
.fpwr-prof.risk.sel { border-color: var(--accent); background: color-mix(in srgb, var(--accent) 10%, var(--bg));
                      box-shadow: 0 0 0 1px color-mix(in srgb, var(--accent) 45%, transparent) inset; }
.fpwr-prof .pname { font-size: 22px; font-weight: 650; letter-spacing: .01em; }
.fpwr-prof .ptag { font-size: 12.5px; color: var(--dim); min-height: 34px; }
.fpwr-prof .pwatt { font-size: 12px; color: var(--cool); }
.fpwr-prof.risk .pwatt { color: var(--accent); }
.fpwr-prof .prow { display: flex; align-items: center; gap: 8px; justify-content: space-between; }
.fpwr-badge { font-size: 10.5px; letter-spacing: .07em; text-transform: uppercase;
              border-radius: 4px; padding: 2px 7px; font-weight: 600; }
.fpwr-badge.risk { background: color-mix(in srgb, var(--accent) 22%, var(--bg)); color: var(--accent);
                   border: 1px solid color-mix(in srgb, var(--accent) 50%, transparent); }
.fpwr-badge.now  { background: color-mix(in srgb, var(--cool) 20%, var(--bg)); color: var(--cool);
                   border: 1px solid color-mix(in srgb, var(--cool) 50%, transparent); }
.fpwr-match { font-size: 11.5px; color: var(--dim); }
.fpwr-matchbar { height: 4px; border-radius: 2px; background: var(--faint); overflow: hidden; }
.fpwr-matchbar > i { display: block; height: 100%; background: var(--cool); }
.fpwr-prof.risk .fpwr-matchbar > i { background: var(--accent); }

/* ---- buttons */
.fpwr-btn {
  font: inherit; font-size: 13px; font-weight: 550; cursor: pointer;
  border: 1px solid var(--hair); border-radius: 8px; padding: 8px 15px;
  background: var(--panel2); color: var(--fg); transition: border-color .12s, background .12s;
}
.fpwr-btn:hover:not(:disabled) { border-color: var(--cool); color: var(--cool); }
.fpwr-btn:disabled { opacity: .38; cursor: not-allowed; }
.fpwr-btn.pri { background: color-mix(in srgb, var(--cool) 18%, var(--bg));
                border-color: color-mix(in srgb, var(--cool) 60%, transparent); color: var(--cool); }
.fpwr-btn.danger { background: color-mix(in srgb, var(--accent) 18%, var(--bg));
                   border-color: color-mix(in srgb, var(--accent) 60%, transparent); color: var(--accent); }
.fpwr-btn.danger:hover:not(:disabled) { border-color: var(--accent); color: var(--accent); }
.fpwr-btnrow { display: flex; gap: 9px; flex-wrap: wrap; align-items: center; }

/* ---- live tiles */
.fpwr-tiles { display: grid; grid-template-columns: repeat(auto-fit, minmax(190px, 1fr)); gap: 12px; }
.fpwr-tile { border: 1px solid var(--hair); border-radius: 10px; background: var(--panel2);
             padding: 12px 13px; display: flex; flex-direction: column; gap: 6px; min-height: 104px; }
.fpwr-tile .k { font-size: 10.5px; letter-spacing: .08em; text-transform: uppercase; color: var(--dim); }
.fpwr-tile .v { font-size: 27px; font-weight: 600; line-height: 1.05;
                font-family: ui-monospace, "JetBrains Mono", Menlo, monospace; }
.fpwr-tile .v small { font-size: 13px; font-weight: 400; color: var(--dim); margin-left: 3px; }
.fpwr-tile .s { font-size: 11.5px; color: var(--dim); }
.fpwr-tile.blocked { border-color: color-mix(in srgb, var(--bad) 40%, transparent);
                     background: color-mix(in srgb, var(--bad) 6%, var(--bg)); }
.fpwr-tile.wide { grid-column: span 2; }
.fpwr-tile.blocked .v { font-size: 15px; color: var(--bad); font-weight: 600; }
.fpwr-tile.cool  .v { color: var(--cool); }
.fpwr-tile.hot   .v { color: var(--accent); }
.fpwr-tile.crit  .v { color: var(--bad); }
.fpwr-tile.good  .v { color: var(--good); }
.fpwr-spark { width: 100%; height: 26px; display: block; }

/* ---- thermal scale */
.fpwr-therm { display: flex; flex-direction: column; gap: 5px; }
.fpwr-thermbar { position: relative; height: 16px; border-radius: 8px; overflow: hidden;
  background: linear-gradient(90deg, #1d4a63 0%, #2f7f96 32%, ${PALETTE.accent} 68%, #ff4d4d 100%);
  opacity: .30; }
.fpwr-thermwrap { position: relative; }
.fpwr-needle { position: absolute; top: -3px; width: 2px; height: 22px; background: var(--fg);
               box-shadow: 0 0 6px var(--fg); }
.fpwr-mark { position: absolute; top: -3px; width: 1px; height: 22px; background: var(--dim); }
.fpwr-mark.band { background: color-mix(in srgb, var(--bad) 70%, transparent); width: 2px; }
.fpwr-thermlab { position: relative; height: 14px; font-size: 10.5px; color: var(--dim); }
.fpwr-thermlab > span { position: absolute; transform: translateX(-50%); white-space: nowrap; }

/* ---- per-cpu bars */
.fpwr-cpus { display: flex; gap: 8px; }
.fpwr-cpu { flex: 1; display: flex; flex-direction: column; gap: 3px; align-items: center; }
.fpwr-cpu .bar { width: 100%; height: 42px; background: var(--faint); border-radius: 3px;
                 display: flex; align-items: flex-end; overflow: hidden; }
.fpwr-cpu .bar > i { display: block; width: 100%; background: var(--cool); }
.fpwr-cpu .lab { font-size: 10px; color: var(--dim); font-family: ui-monospace, Menlo, monospace; }

/* ---- settings verification table */
.fpwr-table { width: 100%; border-collapse: collapse; font-size: 12.5px; }
.fpwr-table th { text-align: left; font-weight: 600; color: var(--dim); font-size: 10.5px;
                 letter-spacing: .07em; text-transform: uppercase; padding: 5px 9px 5px 0;
                 border-bottom: 1px solid var(--hair); white-space: nowrap; }
.fpwr-table td { padding: 6px 9px 6px 0; border-bottom: 1px solid var(--faint); vertical-align: top; }
.fpwr-table td.m { font-family: ui-monospace, Menlo, monospace; font-size: 12px; }
.fpwr-table tr.no td { background: color-mix(in srgb, var(--bad) 7%, transparent); }
.fpwr-st { font-size: 10.5px; font-weight: 600; letter-spacing: .05em; white-space: nowrap; }
.fpwr-st.ok { color: var(--good); }
.fpwr-st.no { color: var(--bad); }
.fpwr-st.root { color: var(--warn); }
.fpwr-scroll { overflow-x: auto; }

/* ---- governor */
.fpwr-targets { display: grid; grid-template-columns: repeat(auto-fit, minmax(340px, 1fr)); gap: 14px; }
.fpwr-target { border: 1px solid var(--hair); border-radius: 11px; background: var(--panel2);
               padding: 14px 15px; display: flex; flex-direction: column; gap: 11px; }
.fpwr-target.off { opacity: .55; }
.fpwr-target > header { display: flex; align-items: baseline; gap: 9px; flex-wrap: wrap; }
.fpwr-target .why { font-size: 12px; color: var(--dim); }
.fpwr-target .unit { font-size: 11px; color: var(--dim); font-family: ui-monospace, Menlo, monospace;
                     word-break: break-all; }

.fpwr-slider { display: flex; flex-direction: column; gap: 4px; }
.fpwr-slider .lrow { display: flex; justify-content: space-between; align-items: baseline; gap: 10px; }
.fpwr-slider .lname { font-size: 12px; color: var(--fg); }
.fpwr-slider .lval { font-size: 12.5px; font-weight: 600; color: var(--cool);
                     font-family: ui-monospace, Menlo, monospace; }
.fpwr-slider.dis .lval { color: var(--dim); }
.fpwr-slider .lhint { font-size: 11px; color: var(--dim); }
.fpwr-slider.dis { opacity: .55; }

.fpwr-range { -webkit-appearance: none; appearance: none; width: 100%; height: 20px;
              background: transparent; cursor: pointer; margin: 0; display: block; }
.fpwr-range:disabled { cursor: not-allowed; }
.fpwr-range::-webkit-slider-runnable-track { height: 6px; border-radius: 3px; background: var(--faint); }
.fpwr-range::-webkit-slider-thumb { -webkit-appearance: none; appearance: none;
  width: 16px; height: 16px; border-radius: 50%; background: var(--cool); margin-top: -5px;
  border: 2px solid var(--bg); box-shadow: 0 0 0 1px var(--cool); }
.fpwr-range:disabled::-webkit-slider-thumb { background: var(--dim); box-shadow: 0 0 0 1px var(--dim); }
.fpwr-range::-moz-range-track { height: 6px; border-radius: 3px; background: var(--faint); }
.fpwr-range::-moz-range-thumb { width: 14px; height: 14px; border-radius: 50%; background: var(--cool);
  border: 2px solid var(--bg); box-shadow: 0 0 0 1px var(--cool); }

.fpwr-meter { height: 6px; border-radius: 3px; background: var(--faint); overflow: hidden; display: flex; }
.fpwr-meter > i { display: block; height: 100%; background: var(--cool); }
.fpwr-meter > i.pk { background: color-mix(in srgb, var(--cool) 35%, transparent); }

/* ---- PSI */
.fpwr-psi { display: flex; flex-direction: column; gap: 6px; }
.fpwr-psirow { display: grid; grid-template-columns: 62px 1fr 96px; gap: 9px; align-items: center; }
.fpwr-psirow .n { font-size: 11.5px; color: var(--dim); }
.fpwr-psirow .t { height: 8px; border-radius: 4px; background: var(--faint); overflow: hidden; position: relative; }
.fpwr-psirow .t > i { display: block; height: 100%; background: var(--cool); }
.fpwr-psirow .t > i.full { background: var(--accent); }
.fpwr-psirow .q { font-size: 11px; color: var(--dim); text-align: right;
                  font-family: ui-monospace, Menlo, monospace; }

/* ---- results / log */
.fpwr-res { border: 1px solid var(--hair); border-radius: 9px; background: var(--bg);
            padding: 11px 13px; display: flex; flex-direction: column; gap: 8px; font-size: 12.5px; }
.fpwr-res.ok  { border-left: 3px solid var(--good); }
.fpwr-res.no  { border-left: 3px solid var(--bad); }
.fpwr-res.busy{ border-left: 3px solid var(--cool); }
.fpwr-pre { font-family: ui-monospace, Menlo, monospace; font-size: 11.5px; color: var(--cool);
            background: color-mix(in srgb, var(--cool) 7%, var(--bg)); border-radius: 6px;
            padding: 8px 10px; white-space: pre-wrap; word-break: break-all;
            border: 1px solid color-mix(in srgb, var(--cool) 25%, transparent); }
.fpwr-kv { display: grid; grid-template-columns: auto 1fr; gap: 3px 12px; font-size: 12px; }
.fpwr-kv .k { color: var(--dim); }
.fpwr-kv .v { font-family: ui-monospace, Menlo, monospace; }
.fpwr-none { color: var(--dim); font-size: 12.5px; font-style: italic; }
.fpwr-confirm { display: flex; align-items: flex-start; gap: 9px; font-size: 12.5px;
                color: var(--fg); cursor: pointer; }
.fpwr-confirm input { margin-top: 3px; accent-color: ${PALETTE.accent}; width: 15px; height: 15px;
                      flex: 0 0 auto; cursor: pointer; }
.fpwr-ul { margin: 0; padding-left: 18px; font-size: 12.5px; color: var(--dim);
           display: flex; flex-direction: column; gap: 4px; }
.fpwr-ul li::marker { color: var(--accent); }
.fpwr-ul li b { color: var(--fg); font-weight: 550; }
`;

/* ---------------------------------------------------------------- helpers */

function el(tag, props, ...kids) {
  const n = document.createElement(tag);
  if (props) {
    for (const [k, v] of Object.entries(props)) {
      if (v == null || v === false) continue;
      if (k === "class") n.className = v;
      else if (k === "text") n.textContent = String(v);
      else if (k === "html") n.innerHTML = v;
      else if (k === "style") n.setAttribute("style", v);
      else if (k.startsWith("on") && typeof v === "function") n.addEventListener(k.slice(2), v);
      else if (k in n) { try { n[k] = v; } catch { n.setAttribute(k, String(v)); } }
      else n.setAttribute(k, v === true ? "" : String(v));
    }
  }
  for (const c of kids.flat(3)) {
    if (c == null || c === false) continue;
    n.append(c instanceof Node ? c : document.createTextNode(String(c)));
  }
  return n;
}

const svgEl = (tag, props) => {
  const n = document.createElementNS("http://www.w3.org/2000/svg", tag);
  for (const [k, v] of Object.entries(props || {})) {
    if (v != null && v !== false) n.setAttribute(k, String(v));
  }
  return n;
};

const num = (v) => (typeof v === "number" && Number.isFinite(v) ? v : null);
const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
const pct = (v, lo, hi) => clamp(((v - lo) / (hi - lo)) * 100, 0, 100);

function bytes(b) {
  const n = num(b);
  if (n == null) return "-";
  if (n >= 1 << 30) return (n / (1 << 30)).toFixed(n >= 10 << 30 ? 0 : 1) + " GiB";
  if (n >= 1 << 20) return Math.round(n / (1 << 20)) + " MiB";
  if (n >= 1024) return Math.round(n / 1024) + " KiB";
  return n + " B";
}
const mbLabel = (mb) => (mb >= 1024 ? (mb / 1024).toFixed(mb % 1024 === 0 ? 0 : 1) + " GiB" : mb + " MiB");
const toMB = (b) => (num(b) == null ? null : Math.round(b / (1024 * 1024)));

/* Accepts the whole cortex state, {panels:{power}}, or the panel dict itself. */
function pickPower(s) {
  if (!s || typeof s !== "object") return null;
  if (s.panel === PANEL && s.profiles) return s;
  if (s.panels && s.panels[PANEL]) return s.panels[PANEL];
  if (s.power && s.power.panel === PANEL) return s.power;
  if (s.profiles && s.cpu) return s;
  return null;
}

/* ------------------------------------------------------------------ mount */

export function mount(rootElement, api) {
  const root = rootElement;
  const A = api || {};

  /* api.call(panel, action, params) per contract; adapt the older
   * api.call(action, params) form so this mounts under either host. */
  const call = (action, params) => {
    const fn = A.call;
    if (typeof fn !== "function") return Promise.reject(new Error("api.call is not available"));
    try {
      const r = fn.length === 2 ? fn.call(A, action, params || {})
                                : fn.call(A, PANEL, action, params || {});
      return Promise.resolve(r);
    } catch (e) { return Promise.reject(e); }
  };

  /* ---- local UI state */
  let st = pickPower(A.state) || null;
  let live = null;                 /* last `live` payload */
  let liveErr = null;
  let dead = false;
  let timer = null;
  let inflight = false;
  const hist = { mhz: [], c: [], w: [] };
  const edits = new Map();         /* targetId -> {memory_high_mb, memory_max_mb, cpu_quota_pct} */
  const dragging = new Set();      /* slider ids being dragged - never clobber */
  let armedSpeed = false;          /* thermal-risk confirmation for Speed */
  let profBusy = null;
  let profResult = null;
  let benchBusy = false;
  let benchResult = null;
  const govResult = new Map();     /* targetId -> result dict */
  let presetResult = null;

  /* ---- skeleton (built once; sections re-render into their slots) */
  root.replaceChildren();
  root.classList.add("fpwr");
  const style = el("style", { text: CSS });

  const slot = (cls) => el("div", { class: cls });
  const S = {
    head: slot("fpwr-head"),
    truth: slot(""),
    profiles: slot("fpwr-sec"),
    livesec: slot("fpwr-sec"),
    verify: slot("fpwr-sec"),
    gov: slot("fpwr-sec"),
    facts: slot("fpwr-sec"),
  };
  root.append(style, S.head, S.truth, S.profiles, S.livesec, S.verify, S.gov, S.facts);

  /* =============================================================== header */

  function renderHead() {
    const cpu = st?.cpu || {};
    const pwr = st?.power || {};
    const priv = st?.privilege || {};
    const chips = [];
    const chip = (label, val, cls) =>
      el("span", { class: "fpwr-chip" + (cls ? " " + cls : "") }, label + " ", el("b", { text: val }));

    if (cpu.model) chips.push(chip("", cpu.model.replace(/\(R\)|\(TM\)|CPU /g, "").trim()));
    if (cpu.ncpu) chips.push(chip("threads", `${cpu.ncpu} / ${cpu.cores_physical ?? "?"} cores`));
    if (cpu.driver) chips.push(chip("driver", `${cpu.driver} ${cpu.pstate_status || ""}`.trim()));
    if (num(pwr.pl1_w) != null) {
      chips.push(chip("PL1", `${pwr.pl1_w} W`, pwr.over_nominal ? "hot" : null));
    }
    if (num(pwr.nominal_w) != null) chips.push(chip("nominal", `${pwr.nominal_w} W`));
    chips.push(chip("uid", priv.is_root ? "root" : `${priv.euid ?? "?"} (not root)`,
      priv.is_root ? "on" : "bad"));
    if (st?.closest) {
      chips.push(chip("closest profile", `${st.closest} ${st.closest_score || ""}`.trim(), "on"));
    }

    S.head.replaceChildren(
      el("div", { class: "grow" },
        el("h2", { text: st?.title || "Performance Profiles + Resource Governor" }),
        el("div", { class: "fpwr-sub" },
          "Three profiles, a live meter that proves whether one took, and cgroup v2 limits "
          + "per application. Every value here is read back from the kernel after it is written.")),
      el("div", { class: "fpwr-chips" }, chips),
    );
  }

  /* ================================================== the thermal truth */

  function renderTruth() {
    const pwr = st?.power || {};
    const th = st?.thermal || {};
    const nominal = num(pwr.nominal_w) ?? 15;
    const pl1 = num(pwr.pl1_w);
    const idle = num(th.package_c);
    const loaded = num(th.measured_15w_loaded_c);
    const ctdp = th.reported_ctdp_up_loaded_c;
    const crit = num(th.crit_c) ?? 100;

    const kids = [
      el("div", { class: "t", text: "read this before you press Speed" }),
      el("p", {},
        `This is a ${nominal} W i7-7500U. The firmware ships PL1 at 25 W (cTDP-up) on a `,
        el("b", { text: `${nominal} W` }),
        " part, and at 25 W it pins the package on its throttle point"
        + (Array.isArray(ctdp) && ctdp.length ? ` (reported ${ctdp[0]}-${ctdp[ctdp.length - 1]} C loaded)` : "")
        + `, against a ${crit} C critical. It is currently clamped to `,
        el("b", { text: pl1 != null ? `${pl1} W` : "?" }),
        idle != null ? ` and idling at ${idle.toFixed(0)} C.` : "."),
      el("p", { class: "d" },
        "So “Speed” is a heat trade, not free performance. "
        + (loaded != null ? `Measured at ${nominal} W with turbo off, four busy threads held a flat clock at ${loaded} C. ` : "")
        + "Raising the ceiling spends that headroom."),
    ];

    if (pwr.selfheal_note) {
      kids.push(el("div", { class: "fpwr-warn" },
        el("b", { text: "Self-heal will undo it: " }), pwr.selfheal_note));
    }
    if (st?.interop?.warning) {
      kids.push(el("div", { class: "fpwr-warn" },
        el("b", { text: "fpms-armory disagreement: " }), st.interop.warning));
    }
    S.truth.replaceChildren(el("div", { class: "fpwr-truth" }, kids));
  }

  /* ============================================================= profiles */

  const PROF_ORDER = ["speed", "balanced", "battery"];

  function profileScore(p) {
    const set = p.settings || [];
    const ok = set.filter((s) => s.ok).length;
    return { ok, total: set.length };
  }

  function renderProfiles() {
    const profiles = st?.profiles || {};
    const names = PROF_ORDER.filter((n) => profiles[n])
      .concat(Object.keys(profiles).filter((n) => !PROF_ORDER.includes(n)));

    const cards = names.map((name) => {
      const p = profiles[name];
      const risky = p.risk && p.risk !== "none";
      const sel = st?.active === name || (!st?.active && st?.closest === name);
      const sc = profileScore(p);
      const card = el("button", {
        class: "fpwr-prof" + (risky ? " risk" : "") + (sel ? " sel" : ""),
        type: "button",
        disabled: profBusy != null,
        onclick: () => onProfileClick(name, p),
      },
        el("div", { class: "prow" },
          el("div", { class: "pname", text: p.label || name }),
          risky ? el("span", { class: "fpwr-badge risk", text: "thermal risk" })
                : (sel ? el("span", { class: "fpwr-badge now", text: st?.active === name ? "active" : "closest" }) : null)),
        el("div", { class: "ptag", text: p.tagline || "" }),
        el("div", { class: "pwatt", text: `PL1 ${p.pl1_w ?? "?"} W` + (risky ? "  •  turbo unlocked" : "") }),
        el("div", { class: "fpwr-matchbar" },
          el("i", { style: `width:${sc.total ? (sc.ok / sc.total) * 100 : 0}%` })),
        el("div", { class: "fpwr-match", text: `${sc.ok}/${sc.total} settings currently match this profile` }),
      );
      return card;
    });

    const kids = [
      el("header", {},
        el("h3", { text: "Profiles" }),
        el("div", { class: "note", text: "One press applies everything this uid can, verifies each write against /sys, and emits an exact root script for the rest. Nothing here escalates on its own." })),
      el("div", { class: "fpwr-profiles" }, cards),
    ];

    /* Speed's arming gate - a risky profile should cost a deliberate second act. */
    const speed = profiles.speed;
    if (speed && speed.confirm_required) {
      kids.push(el("label", { class: "fpwr-confirm" },
        el("input", {
          type: "checkbox", checked: armedSpeed,
          onchange: (e) => { armedSpeed = e.target.checked; renderProfiles(); },
        }),
        el("span", {},
          el("b", { text: "I accept the thermal trade for Speed. " }),
          speed.risk_text || "")));
    }

    if (profBusy) {
      kids.push(el("div", { class: "fpwr-res busy" },
        el("div", { text: `Applying ${profBusy}… writing, then reading every value back.` })));
    }
    if (profResult) kids.push(renderProfileResult(profResult));

    S.profiles.replaceChildren(...kids.filter(Boolean));
  }

  function onProfileClick(name, p) {
    if (p.confirm_required && !armedSpeed) {
      profResult = {
        _local: true, ok: false,
        error: `${p.label || name} raises PL1 above this part's nominal TDP on a laptop with no fan control. Tick the box below to confirm you want the heat, then press again.`,
        risk_text: p.risk_text, evidence: p.evidence,
      };
      renderProfiles();
      return;
    }
    profBusy = p.label || name;
    profResult = null;
    renderProfiles();
    call("apply_profile", { profile: name, confirm_thermal: !!p.confirm_required && armedSpeed })
      .then((r) => {
        profResult = r || { ok: false, error: "empty response" };
        if (r && r.state) { st = pickPower(r.state) || st; }
      })
      .catch((e) => { profResult = { ok: false, error: String(e && e.message || e) }; })
      .finally(() => { profBusy = null; renderAll(); });
  }

  function renderProfileResult(r) {
    const kids = [];
    const good = !!r.ok && !r.blocked;
    kids.push(el("h4", {
      text: r.blocked === "confirm_required" || r._local
        ? "Not applied - confirmation required"
        : good ? `Applied ${r.profile || ""} - here is what actually took`
               : "Apply failed",
    }));
    if (r.error) kids.push(el("div", { class: "fpwr-bad" }, el("b", { text: "" }), r.error));

    if (Array.isArray(r.applied) && r.applied.length) {
      const bad = r.applied.filter((a) => !a.ok).length;
      kids.push(el("div", { class: bad ? "fpwr-bad" : "fpwr-res ok" },
        bad
          ? el("span", {}, el("b", { text: `${bad} of ${r.applied.length} writes did not take. ` }),
              "The write returned success and the kernel value did not change - that is what a "
              + "silent /sys failure looks like for a non-root uid.")
          : `All ${r.applied.length} attempted writes were read back and matched.`));
      kids.push(verifyTable(r.applied.map((a) => ({
        label: a.label, requested: a.requested, readback: a.readback ?? a.actual,
        ok: a.ok, error: a.error, note: a.note,
      })), "requested", "read back"));
    }

    if (Array.isArray(r.declared_needs_root) && r.declared_needs_root.length) {
      kids.push(el("div", { class: "fpwr-warn" },
        el("b", { text: `${r.declared_needs_root.length} settings need root ` }),
        "and were NOT attempted. They are declared, not silently skipped:"));
      kids.push(verifyTable(r.declared_needs_root.map((d) => ({
        label: d.label, requested: d.requested, readback: d.actual ?? null,
        ok: false, error: d.error || "needs root", note: d.path, root: true,
      })), "wanted", "now"));
    }

    if (r.root_script) {
      kids.push(el("div", {}, el("div", { class: "fpwr-sub", text: "Run the rest deliberately, as root:" }),
        el("div", { class: "fpwr-pre", text: `sudo ${r.root_script}` })));
    }
    if (Array.isArray(r.root_commands) && r.root_commands.length) {
      kids.push(el("details", {},
        el("summary", { class: "fpwr-sub", style: "cursor:pointer",
          text: `the ${r.root_commands.length} exact commands that script runs` }),
        el("div", { class: "fpwr-pre", text: r.root_commands.join("\n") })));
    }
    if (r.next) kids.push(el("div", { class: "fpwr-sub", text: r.next }));
    if (Array.isArray(r.evidence) && r.evidence.length) {
      kids.push(el("details", {},
        el("summary", { class: "fpwr-sub", style: "cursor:pointer", text: "measured evidence for this profile" }),
        el("ul", { class: "fpwr-ul" }, r.evidence.map((x) => el("li", { text: x })))));
    }
    return el("div", { class: "fpwr-res " + (good ? "ok" : "no") }, kids);
  }

  function verifyTable(rows, wantHdr, gotHdr) {
    const t = el("table", { class: "fpwr-table" },
      el("thead", {}, el("tr", {},
        el("th", { text: "setting" }),
        el("th", { text: wantHdr || "requested" }),
        el("th", { text: gotHdr || "read back" }),
        el("th", { text: "" }))),
      el("tbody", {}, rows.map((r) => {
        const okv = !!r.ok;
        return el("tr", { class: okv ? "" : "no" },
          el("td", {}, r.label || "", r.note ? el("div", { class: "fpwr-sub", text: r.note }) : null),
          el("td", { class: "m", text: fmtVal(r.requested) }),
          el("td", { class: "m", text: fmtVal(r.readback) }),
          el("td", {},
            el("span", {
              class: "fpwr-st " + (okv ? "ok" : r.root ? "root" : "no"),
              text: okv ? "OK" : r.root ? "NEEDS ROOT" : "NOT TAKEN",
            }),
            !okv && r.error && !r.root ? el("div", { class: "fpwr-sub", text: r.error }) : null));
      })));
    return el("div", { class: "fpwr-scroll" }, t);
  }

  function fmtVal(v) {
    if (v == null) return "-";
    if (typeof v === "number") {
      if (v >= 1000000) return (v / 1000000).toFixed(v % 1000000 ? 2 : 0) + "e6";
      return String(v);
    }
    return String(v);
  }

  /* ========================================================= live evidence */

  function renderLive() {
    const L = live || {};
    const th = st?.thermal || {};
    const pwr = st?.power || {};
    const crit = num(L.crit_c) ?? num(th.crit_c) ?? 100;
    const tiles = [];

    /* --- WATTS. The headline evidence, and the one that is blocked here. */
    const wReadable = L.watts_readable ?? pwr.energy_readable ?? false;
    const w = num(L.watts);
    if (wReadable && w != null) {
      tiles.push(el("div", { class: "fpwr-tile cool" },
        el("div", { class: "k", text: "package watts (RAPL)" }),
        el("div", { class: "v" }, w.toFixed(1), el("small", { text: "W" })),
        spark(hist.w, PALETTE.cool),
        el("div", { class: "s", text: `derived from energy_uj deltas • PL1 ${L.pl1_w ?? pwr.pl1_w ?? "?"} W` })));
    } else {
      tiles.push(el("div", { class: "fpwr-tile blocked wide" },
        el("div", { class: "k", text: "package watts (RAPL)" }),
        el("div", { class: "v", text: "ROOT ONLY" }),
        el("div", { class: "s", text: L.watts_blocked || pwr.energy_blocked_reason
          || "energy_uj is not readable by this uid." }),
        el("div", { class: "s", style: `color:${PALETTE.cool}`,
          text: "Not substituted with battery power_now: on mains that reads 0.0 W, "
              + "which would look like a working meter showing an impossible number." })));
    }

    /* --- package temperature */
    const c = num(L.package_c) ?? num(th.package_c);
    const tcls = c == null ? "" : c >= 90 ? "crit" : c >= 75 ? "hot" : "cool";
    tiles.push(el("div", { class: "fpwr-tile " + tcls },
      el("div", { class: "k", text: "package temperature" }),
      el("div", { class: "v" }, c == null ? "-" : c.toFixed(0), el("small", { text: "°C" })),
      spark(hist.c, c != null && c >= 90 ? "#ff4d4d" : PALETTE.accent),
      el("div", { class: "s", text: `crit ${crit} °C` + (Array.isArray(L.cores_c) && L.cores_c.length
        ? `  •  cores ${L.cores_c.map((x) => (x == null ? "?" : x.toFixed(0))).join(" / ")}` : "") })));

    /* --- current frequency */
    const mhz = num(L.mhz) ?? num(st?.cpu?.cur_mhz);
    const maxm = num(L.max_mhz) ?? num(st?.cpu?.max_mhz) ?? 2700;
    tiles.push(el("div", { class: "fpwr-tile cool" },
      el("div", { class: "k", text: "current frequency" }),
      el("div", { class: "v" }, mhz == null ? "-" : mhz, el("small", { text: "MHz" })),
      spark(hist.mhz, PALETTE.cool),
      el("div", { class: "s", text: `${L.min_mhz ?? st?.cpu?.min_mhz ?? "?"} - ${maxm} MHz`
        + (L.turbo_on ? "  •  turbo ON" : "  •  turbo off (no_turbo=1)") })));

    /* --- governor / EPP */
    const gov = L.governor || st?.cpu?.governor;
    tiles.push(el("div", { class: "fpwr-tile " + (gov === "performance" ? "hot" : "") },
      el("div", { class: "k", text: "cpufreq governor" }),
      el("div", { class: "v", style: "font-size:20px", text: gov || "-" }),
      el("div", { class: "s", text: `EPP ${L.epp || st?.cpu?.epp || "-"}` }),
      el("div", { class: "s", text: `min_perf ${st?.cpu?.min_perf_pct ?? "?"}%  •  max_perf ${st?.cpu?.max_perf_pct ?? "?"}%` })));

    /* --- PL1 + the self-heal override, together. They only mean anything together. */
    const pl1 = num(L.pl1_w) ?? num(pwr.pl1_w);
    const nom = num(L.nominal_w) ?? num(pwr.nominal_w) ?? 15;
    const over = L.over_nominal ?? pwr.over_nominal;
    const ovr = L.override_present ?? pwr.selfheal_override_present;
    tiles.push(el("div", { class: "fpwr-tile " + (over ? "hot" : "") },
      el("div", { class: "k", text: "sustained limit PL1" }),
      el("div", { class: "v" }, pl1 == null ? "-" : pl1.toFixed(0), el("small", { text: "W" })),
      el("div", { class: "s", text: `nominal ${nom} W • PL2 ${L.pl2_w ?? pwr.pl2_w ?? "?"} W` }),
      over
        ? el("div", { class: "s", style: `color:${ovr ? PALETTE.cool : "#ff4d4d"}` , text:
            ovr ? "above nominal, override present - it will hold"
                : "ABOVE NOMINAL WITHOUT OVERRIDE - self-heal reverts this within 120 s" })
        : el("div", { class: "s", text: ovr ? "override file present (self-heal not guarding PL1)"
                                            : "at or below nominal - no override needed" })));

    /* --- memory */
    const mt = num(L.mem_total) ?? num(st?.memory?.mem_total);
    const ma = num(L.mem_available) ?? num(st?.memory?.mem_available);
    const swap = L.swap || (st?.memory?.swaps || [])[0];
    tiles.push(el("div", { class: "fpwr-tile" },
      el("div", { class: "k", text: "memory available" }),
      el("div", { class: "v" }, ma == null ? "-" : (ma / (1 << 30)).toFixed(1), el("small", { text: "GiB" })),
      el("div", { class: "fpwr-meter" },
        el("i", { style: `width:${mt && ma ? ((mt - ma) / mt) * 100 : 0}%` })),
      el("div", { class: "s", text: `${bytes(mt && ma ? mt - ma : null)} used of ${bytes(mt)}`
        + (swap ? `  •  ${swap.is_zram ? "zram" : "swap"} ${bytes(swap.used_bytes)}/${bytes(swap.size_bytes)}` : "") })));

    /* --- load */
    const la = Array.isArray(L.loadavg) ? L.loadavg : st?.cpu?.loadavg;
    const ncpu = st?.cpu?.ncpu || 4;
    const l1 = Array.isArray(la) ? num(la[0]) : null;
    tiles.push(el("div", { class: "fpwr-tile " + (l1 != null && l1 > ncpu ? "hot" : "") },
      el("div", { class: "k", text: "load average" }),
      el("div", { class: "v", text: l1 == null ? "-" : l1.toFixed(2) }),
      el("div", { class: "s", text: Array.isArray(la) ? la.map((x) => Number(x).toFixed(2)).join("  ") : "-" }),
      el("div", { class: "s", text: `${ncpu} threads • ${l1 != null && l1 > ncpu ? "over-subscribed" : "within capacity"}` })));

    /* --- battery, clearly labelled as NOT package power */
    const bat = L.battery || pwr.battery;
    if (bat && bat.present) {
      tiles.push(el("div", { class: "fpwr-tile" },
        el("div", { class: "k", text: `battery ${bat.name || ""}`.trim() }),
        el("div", { class: "v" }, bat.capacity_pct ?? "-", el("small", { text: "%" })),
        el("div", { class: "s", text: `${bat.status || "?"} • health ${bat.health_pct != null ? bat.health_pct.toFixed(0) + "%" : "?"}` }),
        el("div", { class: "s", text: bat.meaningful
          ? `discharging at ${num(bat.watts)?.toFixed(1) ?? "?"} W`
          : (bat.why || "not system draw right now") })));
    }

    const kids = [
      el("header", {},
        el("h3", { text: "Live evidence" }),
        el("div", { class: "note", text:
          `Polled every ${(LIVE_MS / 1000).toFixed(1)} s from sysfs. A mode button you cannot see work is useless - `
          + "this is where you see it: frequency, package temperature, the governor, and the limit itself." }),
        el("button", { class: "fpwr-btn", type: "button", onclick: () => refresh(true), text: "re-read everything" })),
      liveErr ? el("div", { class: "fpwr-bad" }, el("b", { text: "live poll failed: " }), liveErr) : null,
      el("div", { class: "fpwr-tiles" }, tiles),
      thermalScale(c, crit, th),
      perCpu(L),
      benchBlock(),
    ];
    S.livesec.replaceChildren(...kids.filter(Boolean));
  }

  function spark(series, color) {
    const W = 160, H = 26;
    const s = svgEl("svg", { class: "fpwr-spark", viewBox: `0 0 ${W} ${H}`, preserveAspectRatio: "none" });
    const vals = series.filter((v) => v != null);
    if (vals.length < 2) {
      s.append(svgEl("line", { x1: 0, y1: H - 1, x2: W, y2: H - 1,
        stroke: color, "stroke-opacity": ".28", "stroke-width": "1" }));
      return s;
    }
    let lo = Math.min(...vals), hi = Math.max(...vals);
    if (hi - lo < 1e-6) { hi = lo + 1; }
    const pad = (hi - lo) * 0.12;
    lo -= pad; hi += pad;
    const n = series.length;
    const pts = series.map((v, i) => {
      if (v == null) return null;
      const x = (i / Math.max(1, n - 1)) * W;
      const y = H - ((v - lo) / (hi - lo)) * (H - 2) - 1;
      return `${x.toFixed(1)},${y.toFixed(1)}`;
    }).filter(Boolean).join(" ");
    s.append(svgEl("polyline", { points: pts, fill: "none", stroke: color,
      "stroke-width": "1.5", "stroke-linejoin": "round", "stroke-linecap": "round" }));
    return s;
  }

  function thermalScale(c, crit, th) {
    const LO = 30, HI = Math.max(crit, 100);
    const marks = [];
    const mk = (v, label, cls) => {
      if (v == null) return;
      marks.push(el("i", { class: "fpwr-mark" + (cls ? " " + cls : ""), style: `left:${pct(v, LO, HI)}%` }));
    };
    const loaded = num(th?.measured_15w_loaded_c);
    const ctdp = th?.reported_ctdp_up_loaded_c;
    mk(loaded, "", null);
    if (Array.isArray(ctdp)) ctdp.forEach((v) => mk(num(v), "", "band"));
    mk(crit, "", "band");

    const labels = [];
    const lab = (v, text) => {
      if (v == null) return;
      labels.push(el("span", { style: `left:${pct(v, LO, HI)}%`, text }));
    };
    lab(LO + 2, `${LO} C`);
    if (loaded != null) lab(loaded, `${loaded} measured @15 W loaded`);
    if (Array.isArray(ctdp) && ctdp.length) lab(ctdp[0], `${ctdp[0]}-${ctdp[ctdp.length - 1]} at 25 W cTDP-up`);
    lab(crit - 1, `${crit} crit`);

    return el("div", { class: "fpwr-therm" },
      el("div", { class: "fpwr-thermwrap" },
        el("div", { class: "fpwr-thermbar" }),
        marks,
        c != null ? el("i", { class: "fpwr-needle", style: `left:${pct(c, LO, HI)}%` }) : null),
      el("div", { class: "fpwr-thermlab" }, labels),
      el("div", { class: "fpwr-sub", text:
        "Where the package sits now against the two numbers that matter: what it measured at 15 W under "
        + "full load, and where the firmware's own 25 W setting puts it." }));
  }

  function perCpu(L) {
    const per = Array.isArray(L.per_cpu_mhz) ? L.per_cpu_mhz
      : (st?.cpu?.per_cpu || []).map((x) => (x.khz ? Math.round(x.khz / 1000) : null));
    if (!per.length) return null;
    const maxm = num(L.max_mhz) ?? num(st?.cpu?.max_mhz) ?? 2700;
    const minm = num(L.min_mhz) ?? num(st?.cpu?.min_mhz) ?? 400;
    return el("div", {},
      el("div", { class: "fpwr-sub", style: "margin-bottom:6px",
        text: `per-thread frequency (${minm}-${maxm} MHz)` }),
      el("div", { class: "fpwr-cpus" }, per.map((v, i) =>
        el("div", { class: "fpwr-cpu" },
          el("div", { class: "bar" },
            el("i", { style: `height:${v == null ? 0 : pct(v, minm, maxm)}%` })),
          el("div", { class: "lab", text: v == null ? `cpu${i} -` : `${(v / 1000).toFixed(2)}G` })))));
  }

  /* --- benchmark: the fixed-work proof that a profile changed anything */

  function benchBlock() {
    const kids = [
      el("div", { class: "fpwr-btnrow" },
        el("button", {
          class: "fpwr-btn pri", type: "button", disabled: benchBusy,
          text: benchBusy ? "running … both phases, ~12 s" : "prove it: fixed-work benchmark",
          onclick: runBench,
        }),
        el("span", { class: "fpwr-sub", text:
          "Runs 1-thread then all-thread sha256 and traces clock and temperature through both. "
          + "Compare two runs across a profile change - that is the evidence." })),
    ];
    if (benchResult) kids.push(renderBench(benchResult));
    return el("div", { style: "display:flex;flex-direction:column;gap:10px" }, kids);
  }

  function runBench() {
    benchBusy = true; benchResult = null; renderLive();
    call("benchmark", { seconds: 6 })
      .then((r) => { benchResult = r || { ok: false, error: "empty response" }; })
      .catch((e) => { benchResult = { ok: false, error: String(e && e.message || e) }; })
      .finally(() => { benchBusy = false; renderLive(); });
  }

  function renderBench(r) {
    if (!r.ok) return el("div", { class: "fpwr-res no" }, el("b", { text: "benchmark failed: " }), r.error || "?");
    const base = r.baseline_2026_08_31 || {};
    const d = (a, b) => (num(a) != null && num(b) ? ((a / b - 1) * 100) : null);
    const dST = d(r.single_thread_hps, base.single_thread_hps);
    const dMT = d(r.all_thread_hps, base.all_thread_hps);
    const fmtd = (x) => (x == null ? "" : ` (${x >= 0 ? "+" : ""}${x.toFixed(0)}% vs baseline)`);
    const kids = [
      el("h4", { text: "Benchmark result" }),
      r.contended ? el("div", { class: "fpwr-warn" }, el("b", { text: "Contended run. " }), r.contended_note) : null,
      el("div", { class: "fpwr-kv" },
        el("div", { class: "k", text: "1 thread" }),
        el("div", { class: "v", text: `${(r.single_thread_hps / 1e6).toFixed(2)} M sha256/s${fmtd(dST)}` }),
        el("div", { class: "k", text: `${r.threads} threads` }),
        el("div", { class: "v", text: `${(r.all_thread_hps / 1e6).toFixed(2)} M sha256/s${fmtd(dMT)}` }),
        el("div", { class: "k", text: "scaling" }),
        el("div", { class: "v", text: `${r.scaling}x on ${r.physical_cores ?? "?"} physical cores` }),
        el("div", { class: "k", text: "clock under load" }),
        el("div", { class: "v", text: `${r.loaded_mhz_mean ?? "?"} MHz mean (${r.loaded_mhz_min ?? "?"}-${r.loaded_mhz_max ?? "?"})` }),
        el("div", { class: "k", text: "peak temperature" }),
        el("div", { class: "v", text: `${r.peak_c ?? "?"} C of ${r.crit_c ?? "?"} C crit` }),
        el("div", { class: "k", text: "throttled" }),
        el("div", { class: "v", style: r.throttled ? `color:${PALETTE.accent}` : "",
          text: r.throttled ? "YES - clock fell more than 8% during the run" : "no" }),
        el("div", { class: "k", text: "state during run" }),
        el("div", { class: "v", text: `PL1 ${r.pl1_w_during ?? "?"} W, turbo ${r.turbo_during ? "on" : "off"}` })),
    ];
    if (Array.isArray(r.trace) && r.trace.length > 1) kids.push(traceChart(r.trace, r.crit_c));
    if (r.caveat) kids.push(el("div", { class: "fpwr-sub", text: r.caveat }));
    return el("div", { class: "fpwr-res ok" }, kids.filter(Boolean));
  }

  function traceChart(trace, crit) {
    const W = 560, H = 90;
    const s = svgEl("svg", { viewBox: `0 0 ${W} ${H}`, style: "width:100%;height:90px;display:block" });
    const mhz = trace.map((t) => num(t.mhz));
    const cs = trace.map((t) => num(t.c));
    const line = (vals, lo, hi, color) => {
      const pts = vals.map((v, i) => {
        if (v == null) return null;
        const x = (i / Math.max(1, vals.length - 1)) * W;
        const y = H - ((v - lo) / (hi - lo)) * (H - 8) - 4;
        return `${x.toFixed(1)},${y.toFixed(1)}`;
      }).filter(Boolean).join(" ");
      return svgEl("polyline", { points: pts, fill: "none", stroke: color, "stroke-width": "1.6" });
    };
    const mv = mhz.filter((v) => v != null);
    const cv = cs.filter((v) => v != null);
    if (mv.length > 1) s.append(line(mhz, Math.min(...mv) * 0.95, Math.max(...mv) * 1.05, PALETTE.cool));
    if (cv.length > 1) s.append(line(cs, 30, Math.max(crit || 100, ...cv), PALETTE.accent));
    return el("div", {}, s,
      el("div", { class: "fpwr-sub" },
        el("span", { style: `color:${PALETTE.cool}`, text: "▬ clock" }), "   ",
        el("span", { style: `color:${PALETTE.accent}`, text: "▬ package temperature" }),
        "   through the loaded phase"));
  }

  /* ================================================== settings verification */

  function renderVerify() {
    const profiles = st?.profiles || {};
    const name = st?.active || st?.closest || "balanced";
    const p = profiles[name];
    const kids = [
      el("header", {},
        el("h3", { text: "What the machine is actually set to" }),
        el("div", { class: "note", text:
          "Every row is read back from /sys, /proc or xset right now, and compared against "
          + `the ${p?.label || name} profile. /sys writes fail silently for a non-root uid, so a `
          + "write that “succeeded” and a value that changed are two different claims." })),
    ];
    if (!p) {
      kids.push(el("div", { class: "fpwr-none", text: "no profile definition in state" }));
      S.verify.replaceChildren(...kids.filter(Boolean));
      return;
    }
    const rows = (p.settings || []).map((s) => ({
      label: s.label, requested: s.want, readback: s.actual,
      ok: !!s.ok, error: s.error || (s.writable === false ? "not writable by this uid" : null),
      note: s.note, root: !s.ok && s.needs_root && s.applicable_as_user === false,
    }));
    const notOK = rows.filter((r) => !r.ok);
    kids.push(el("div", { class: notOK.length ? "fpwr-warn" : "fpwr-res ok" },
      notOK.length
        ? el("span", {}, el("b", { text: `${rows.length - notOK.length}/${rows.length} match ${p.label}. ` }),
            `${notOK.filter((r) => r.root).length} of the differences need root; the machine is `
            + "not in this profile until they are applied.")
        : `All ${rows.length} settings match ${p.label}.`));
    kids.push(verifyTable(rows, "profile wants", "kernel says"));
    S.verify.replaceChildren(...kids.filter(Boolean));
  }

  /* ============================================================== governor */

  const SLIDERS = [
    { key: "memory_high_mb", label: "MemoryHigh", file: "memory.high", min: 128, max: 8192, step: 128,
      hint: "soft cap: over this the kernel throttles the cgroup and reclaims hard. It does not kill." },
    { key: "memory_max_mb", label: "MemoryMax", file: "memory.max", min: 256, max: 8192, step: 128,
      hint: "hard cap: over this the cgroup OOM-kills. Only offered where a kill is survivable." },
    { key: "cpu_quota_pct", label: "CPUQuota", file: "cpu.max", min: 10, max: 400, step: 5,
      hint: "share of ALL threads. 100% is one full thread; 400% is the whole machine." },
    { key: "io_weight", label: "IOWeight", file: "io.weight", min: 1, max: 1000, step: 10,
      hint: "relative disk bandwidth share." },
  ];

  function editsFor(tid) {
    if (!edits.has(tid)) edits.set(tid, {});
    return edits.get(tid);
  }

  function currentVal(t, unit, key) {
    const e = editsFor(t.id);
    if (e[key] != null) return e[key];
    const k = unit?.kernel || {};
    if (key === "memory_high_mb") return toMB(k.memory_high?.value) ?? t.safe_defaults?.memory_high_mb ?? 2048;
    if (key === "memory_max_mb") return toMB(k.memory_max?.value) ?? t.safe_defaults?.memory_max_mb
      ?? Math.max(1024, (t.safe_defaults?.memory_high_mb ?? 2048) + 1024);
    if (key === "cpu_quota_pct") {
      const q = k.cpu_max && !k.cpu_max.unlimited ? num(k.cpu_max.quota_pct) : null;
      return q ?? t.safe_defaults?.cpu_quota_pct ?? 100;
    }
    if (key === "io_weight") return num(k.io_weight?.value) ?? 100;
    return 0;
  }

  function renderGov() {
    const cg = st?.cgroup || {};
    const targets = st?.governor_targets || [];
    const avail = cg.available_to_me || {};
    const ncpu = st?.cpu?.ncpu || 4;

    const kids = [
      el("header", {},
        el("h3", { text: "Resource governor" }),
        el("div", { class: "note", text:
          "Slow something down and give it less RAM and less disk, per application, with cgroup v2. "
          + "Limits are applied through systemd and then verified against the kernel's own files - "
          + "not against what systemctl says it did." })),
    ];

    /* cgroup capability truth, up front. */
    const ctrls = cg.root_controllers || [];
    const sub = cg.root_subtree_control || [];
    kids.push(el("div", { class: "fpwr-chips" },
      el("span", { class: "fpwr-chip" + (cg.v2_mounted ? " on" : " bad") },
        "cgroup v2 ", el("b", { text: cg.v2_mounted ? "unified" : "NOT MOUNTED" })),
      ...ctrls.map((c) => {
        const enabled = sub.includes(c);
        return el("span", { class: "fpwr-chip" + (enabled ? " on" : "") },
          el("b", { text: c }), enabled ? " delegated" : " root-only");
      })));
    kids.push(el("div", { class: "fpwr-sub", text:
      `${ctrls.length} controllers exist at the cgroup root; ${sub.length} (${sub.join(", ")}) are `
      + "actually enabled in its subtree_control, which is what decides whether a knob exists below it." }));

    if (avail.IOWeight === false) {
      const ionote = (cg.notes || []).find((n) => /io/i.test(n));
      kids.push(el("div", { class: "fpwr-bad" },
        el("b", { text: "IOWeight is unavailable on this machine, and systemd will not tell you. " }),
        ionote || "The io controller is not in the root's cgroup.subtree_control, so no io.weight file "
        + "exists below it. systemctl set-property IOWeight=N returns 0 and systemctl show then reports "
        + "it forever, while the kernel has no such file. The slider below is disabled rather than lying."));
    }

    /* PSI: state the gap once, not once per target. */
    const anyPsi = targets.some((t) => (t.units || []).some((u) => u.kernel?.psi || u.psi));
    if (!anyPsi) {
      kids.push(el("div", { class: "fpwr-warn" },
        el("b", { text: "Per-slice pressure (PSI) is not in the backend's state yet. " }),
        "PSI is enabled in this kernel - /proc/pressure exists and every cgroup below has "
        + "cpu.pressure, memory.pressure and io.pressure - so the data is there, but "
        + "panel_power.state() does not read those files and this panel will not draw a gauge "
        + "from numbers it does not have. Each target below shows the exact file to read. "
        + "As soon as state() carries unit.kernel.psi.{cpu,memory,io}.some.avg10, the bars "
        + "appear here with no change to this panel."));
    }

    /* presets */
    kids.push(el("div", { class: "fpwr-btnrow" },
      el("span", { class: "fpwr-sub", text: "presets:" }),
      el("button", { class: "fpwr-btn", type: "button", text: "Robot first",
        onclick: () => runPreset("robot_first") }),
      el("button", { class: "fpwr-btn", type: "button", text: "Desk work",
        onclick: () => runPreset("desk_work") }),
      el("button", { class: "fpwr-btn", type: "button", text: "Clear every cap",
        onclick: () => runPreset("free_for_all") })));
    if (presetResult) kids.push(renderPresetResult(presetResult));

    kids.push(el("div", { class: "fpwr-targets" }, targets.map((t) => targetCard(t, avail, ncpu))));
    S.gov.replaceChildren(...kids.filter(Boolean));
  }

  function targetCard(t, avail, ncpu) {
    const unit = (t.units || [])[0];
    const k = unit?.kernel || {};
    const present = !!t.present && !!unit;
    const kids = [
      el("header", {},
        el("h3", { text: t.label }),
        present
          ? el("span", { class: "fpwr-chip on" }, el("b", { text: "running" }))
          : el("span", { class: "fpwr-chip bad" }, el("b", { text: "not running" }))),
      el("div", { class: "why", text: t.why }),
    ];
    if (unit) kids.push(el("div", { class: "unit", text: unit.unit }));

    if (unit?.is_ancestor_of_panel) {
      kids.push(el("div", { class: "fpwr-warn" },
        el("b", { text: "This cgroup contains this panel. " }),
        "A limit you set here applies to the UI you are setting it from."));
    }

    /* live facts about the cgroup */
    if (present) {
      const cur = num(k.memory_current?.value);
      const peak = num(k.memory_peak?.value);
      const hi = k.memory_high?.unlimited ? null : num(k.memory_high?.value);
      const scale = Math.max(peak || 0, hi || 0, cur || 0, 1);
      kids.push(el("div", {},
        el("div", { class: "fpwr-meter" },
          el("i", { style: `width:${((cur || 0) / scale) * 100}%` }),
          el("i", { class: "pk", style: `width:${Math.max(0, ((peak || 0) - (cur || 0)) / scale) * 100}%` })),
        el("div", { class: "fpwr-sub", text:
          `${bytes(cur)} now • ${bytes(peak)} peak • ${k.pids_current?.value ?? "?"} tasks`
          + `  •  limits: memory.high ${k.memory_high?.raw ?? "-"}, memory.max ${k.memory_max?.raw ?? "-"}`
          + `, cpu.max ${k.cpu_max_raw ?? "absent"}` }),
        el("div", { class: "fpwr-sub", text: `controllers here: ${(k.controllers || []).join(" ") || "none"}` })));
    }

    /* sliders */
    for (const sl of SLIDERS) {
      const isMax = sl.key === "memory_max_mb";
      const isIO = sl.key === "io_weight";
      let disabled = !present;
      let reason = present ? null : "unit is not running";
      if (isIO) {
        disabled = true;
        reason = "no io.weight file exists anywhere on this machine - see above";
      } else if (isMax && !t.allow_hard_max) {
        disabled = true;
        reason = "hard cap not offered for this target: exceeding memory.max is an OOM kill, "
               + "and killing this one is not a throttle, it is an outage";
      } else if (sl.key === "cpu_quota_pct" && avail.CPUQuota === false) {
        disabled = true; reason = "cpu controller not delegated to this uid";
      } else if (sl.key === "memory_high_mb" && avail.MemoryHigh === false) {
        disabled = true; reason = "memory controller not delegated to this uid";
      }
      kids.push(slider(t, unit, sl, disabled, reason, ncpu));
    }

    kids.push(el("div", { class: "fpwr-btnrow" },
      el("button", { class: "fpwr-btn pri", type: "button", disabled: !present,
        text: "Apply limits", onclick: () => applyGov(t) }),
      el("button", { class: "fpwr-btn", type: "button", disabled: !present,
        text: "Remove all limits", onclick: () => clearGov(t) }),
      el("button", { class: "fpwr-btn", type: "button", disabled: !present || !t.safe_defaults,
        text: "safe defaults", onclick: () => {
          const e = editsFor(t.id);
          Object.assign(e, t.safe_defaults || {});
          renderGov();
        } })));

    kids.push(psiBlock(t, unit));

    const res = govResult.get(t.id);
    if (res) kids.push(renderGovResult(res));

    return el("div", { class: "fpwr-target" + (present ? "" : " off") }, kids);
  }

  function slider(t, unit, sl, disabled, reason, ncpu) {
    const id = `${t.id}:${sl.key}`;
    const val = currentVal(t, unit, sl.key);
    const max = sl.key === "cpu_quota_pct" ? ncpu * 100 : sl.max;
    const valTxt = sl.key === "cpu_quota_pct"
      ? `${val}%  (${(val / 100).toFixed(2)} threads)`
      : sl.key === "io_weight" ? String(val) : mbLabel(val);

    const k = unit?.kernel || {};
    let now = "unset";
    if (sl.key === "memory_high_mb") now = k.memory_high?.raw ?? "absent";
    else if (sl.key === "memory_max_mb") now = k.memory_max?.raw ?? "absent";
    else if (sl.key === "cpu_quota_pct") now = k.cpu_max_raw ?? "absent";
    else if (sl.key === "io_weight") now = k.io_weight?.raw ?? "absent";

    const out = el("span", { class: "lval", text: disabled ? "—" : valTxt });
    const input = el("input", {
      class: "fpwr-range", type: "range", min: sl.min, max, step: sl.step,
      value: clamp(val, sl.min, max), disabled,
      oninput: (e) => {
        dragging.add(id);
        const v = Number(e.target.value);
        editsFor(t.id)[sl.key] = v;
        out.textContent = sl.key === "cpu_quota_pct"
          ? `${v}%  (${(v / 100).toFixed(2)} threads)`
          : sl.key === "io_weight" ? String(v) : mbLabel(v);
      },
      onchange: () => { dragging.delete(id); },
    });

    return el("div", { class: "fpwr-slider" + (disabled ? " dis" : "") },
      el("div", { class: "lrow" },
        el("span", { class: "lname" }, sl.label, " ", el("span", { class: "fpwr-sub", text: sl.file })),
        out),
      input,
      el("div", { class: "lhint", text: disabled ? `disabled: ${reason}` : `${sl.hint}  •  kernel now: ${now}` }));
  }

  function applyGov(t) {
    const e = editsFor(t.id);
    const unit = (t.units || [])[0];
    const params = { target: t.id, unit: unit?.unit };
    /* Only send what the operator can actually set here. IOWeight is never
     * sent: systemd would accept it and report it back forever. */
    params.memory_high_mb = currentVal(t, unit, "memory_high_mb");
    params.cpu_quota_pct = currentVal(t, unit, "cpu_quota_pct");
    if (t.allow_hard_max) params.memory_max_mb = currentVal(t, unit, "memory_max_mb");

    govResult.set(t.id, { _busy: true });
    renderGov();
    call("governor_apply", params)
      .then((r) => { govResult.set(t.id, r || { ok: false, error: "empty response" }); })
      .catch((err) => { govResult.set(t.id, { ok: false, error: String(err && err.message || err) }); })
      .finally(() => { edits.delete(t.id); refresh(true); });
  }

  function clearGov(t) {
    const unit = (t.units || [])[0];
    govResult.set(t.id, { _busy: true });
    renderGov();
    call("governor_clear", { target: t.id, unit: unit?.unit })
      .then((r) => { govResult.set(t.id, r || { ok: false, error: "empty response" }); })
      .catch((err) => { govResult.set(t.id, { ok: false, error: String(err && err.message || err) }); })
      .finally(() => { edits.delete(t.id); refresh(true); });
  }

  function runPreset(name) {
    presetResult = { _busy: true, preset: name };
    renderGov();
    call("governor_preset", { preset: name })
      .then((r) => { presetResult = r || { ok: false, error: "empty response" }; })
      .catch((e) => { presetResult = { ok: false, error: String(e && e.message || e) }; })
      .finally(() => { refresh(true); });
  }

  function renderPresetResult(r) {
    if (r._busy) return el("div", { class: "fpwr-res busy", text: `applying preset ${r.preset}…` });
    if (r.error && !r.results) return el("div", { class: "fpwr-res no" }, el("b", { text: "preset failed: " }), r.error);
    return el("div", { class: "fpwr-res " + (r.ok ? "ok" : "no") },
      el("h4", { text: `${r.label || r.preset}` }),
      r.why ? el("div", { class: "fpwr-sub", text: r.why }) : null,
      el("div", { class: "fpwr-sub", text:
        `${(r.results || []).filter((x) => x.ok).length}/${(r.results || []).length} steps verified against the kernel.` }));
  }

  function renderGovResult(r) {
    if (r._busy) return el("div", { class: "fpwr-res busy", text: "applying, then reading the kernel files back…" });
    if (r.error && !r.kernel_verified) {
      return el("div", { class: "fpwr-res no" }, el("b", { text: "failed: " }), r.error);
    }
    const kids = [el("h4", { text: r.ok ? "Applied and verified" : "Applied - but the kernel disagrees" })];

    if (Array.isArray(r.refused) && r.refused.length) {
      kids.push(el("div", { class: "fpwr-warn" },
        el("b", { text: "Refused: " }),
        el("ul", { class: "fpwr-ul" }, r.refused.map((x) => el("li", { text: x })))));
    }
    if (Array.isArray(r.kernel_verified) && r.kernel_verified.length) {
      kids.push(el("div", { class: "fpwr-scroll" },
        el("table", { class: "fpwr-table" },
          el("thead", {}, el("tr", {},
            el("th", { text: "cgroup file" }), el("th", { text: "requested" }),
            el("th", { text: "kernel now" }), el("th", { text: "" }))),
          el("tbody", {}, r.kernel_verified.map((c) => el("tr", { class: c.ok ? "" : "no" },
            el("td", { class: "m", text: c.file || c.key || "?" }),
            el("td", { class: "m", text: fmtVal(c.requested ?? c.want) }),
            el("td", { class: "m", text: fmtVal(c.raw ?? c.actual ?? c.readback) }),
            el("td", {}, el("span", { class: "fpwr-st " + (c.ok ? "ok" : "no"),
              text: c.ok ? "OK" : "NOT TAKEN" }),
              !c.ok && c.error ? el("div", { class: "fpwr-sub", text: c.error }) : null)))))));
    }
    if (r.systemd_claims) {
      const claims = Object.entries(r.systemd_claims).filter(([, v]) => v != null);
      if (claims.length) {
        kids.push(el("details", {},
          el("summary", { class: "fpwr-sub", style: "cursor:pointer",
            text: "what systemd claims it did (shown because it can disagree with the kernel)" }),
          el("div", { class: "fpwr-kv" }, claims.flatMap(([k2, v]) =>
            [el("div", { class: "k", text: k2 }), el("div", { class: "v", text: String(v) })]))));
      }
    }
    if (r.note) kids.push(el("div", { class: "fpwr-sub", text: r.note }));
    if (r.kernel_readback) {
      kids.push(el("div", { class: "fpwr-kv" }, Object.entries(r.kernel_readback).flatMap(([k2, v]) =>
        [el("div", { class: "k", text: k2 }), el("div", { class: "v", text: String(v) })])));
    }
    if (r.revert) {
      kids.push(el("div", {}, el("div", { class: "fpwr-sub", text: "undo exactly this:" }),
        el("div", { class: "fpwr-pre", text: r.revert })));
    }
    return el("div", { class: "fpwr-res " + (r.ok ? "ok" : "no") }, kids);
  }

  /* ---- PSI: per-slice pressure, so a limit that hurts is visible */

  const PSI_KINDS = [
    { key: "cpu", label: "CPU" },
    { key: "memory", label: "memory" },
    { key: "io", label: "I/O" },
  ];

  function psiBlock(t, unit) {
    const psi = unit?.kernel?.psi || unit?.psi || null;
    const head = el("div", { class: "fpwr-sub", style: "margin-top:2px",
      text: "Pressure (PSI) - share of the last 10 s this cgroup spent stalled. "
          + "This is how you see whether a limit you set is actually hurting." });

    /* When the backend does not carry PSI, the explanation belongs once at the
     * section level, not four times over. Here we only mark the gap. */
    if (!psi) {
      if (!unit) return null;
      return el("div", { class: "fpwr-psi" },
        el("div", { class: "fpwr-sub" },
          el("b", { style: `color:${PALETTE.warn || "#ffb020"}`, text: "PSI: not exposed by the backend. " }),
          "Read it directly:"),
        el("div", { class: "fpwr-pre", text: `cat ${unit.cgroup_path}/{cpu,memory,io}.pressure` }));
    }

    const rows = PSI_KINDS.map(({ key, label }) => {
      const d = psi[key] || {};
      const some = num(d.some?.avg10) ?? num(d.some_avg10) ?? null;
      const full = num(d.full?.avg10) ?? num(d.full_avg10) ?? null;
      return el("div", { class: "fpwr-psirow" },
        el("span", { class: "n", text: label }),
        el("span", { class: "t" },
          el("i", { class: full != null && full > 0 ? "full" : "", style: `width:${clamp(some ?? 0, 0, 100)}%` })),
        el("span", { class: "q", text: some == null ? "-" :
          `${some.toFixed(1)}%` + (full ? ` / ${full.toFixed(1)} full` : "") }));
    });
    return el("div", { class: "fpwr-psi" }, head, rows,
      el("div", { class: "fpwr-sub", text:
        "some = at least one task stalled; full = every task stalled, which on memory means the "
        + "limit is costing you real time, not just trimming cache." }));
  }

  /* ================================================== facts / not present */

  function renderFacts() {
    const np = st?.not_present || {};
    const priv = st?.privilege || {};
    const mem = st?.memory || {};
    const kids = [
      el("header", {},
        el("h3", { text: "What this machine does not have" }),
        el("div", { class: "note", text: "Absent hardware is stated, never drawn as a disabled control." })),
      el("ul", { class: "fpwr-ul" },
        el("li", {}, el("b", { text: "No fan control. " }),
          np.fan_control || "no PWM/fan interface exists",
          " - so there is no fan curve in this panel, and Speed's heat has nowhere to go but the chassis."),
        el("li", {}, el("b", { text: "No platform_profile. " }),
          np.platform_profile || "no ACPI platform_profile on this machine",
          " - the profiles here are RAPL, cpufreq and cgroup settings only."),
        np.cpufreq_governors_beyond_two
          ? el("li", {}, el("b", { text: "Two governors only. " }), np.cpufreq_governors_beyond_two)
          : null,
        el("li", {}, el("b", { text: "No live watts without root. " }),
          st?.power?.energy_blocked_reason || "RAPL energy_uj is root-only here.")),
    ];

    if (Array.isArray(priv.needs_root) && priv.needs_root.length) {
      kids.push(el("h4", { text: "Needs root - declared, never escalated" }));
      kids.push(el("div", { class: "fpwr-sub", text: priv.policy || "" }));
      kids.push(el("div", { class: "fpwr-scroll" },
        el("table", { class: "fpwr-table" },
          el("thead", {}, el("tr", {},
            el("th", { text: "what" }), el("th", { text: "path" }), el("th", { text: "why" }))),
          el("tbody", {}, priv.needs_root.map((n) => el("tr", {},
            el("td", { text: n.what }),
            el("td", { class: "m", text: n.path }),
            el("td", { class: "fpwr-sub", text: n.why })))))));
    }
    if (mem.root_note) {
      kids.push(el("div", { class: "fpwr-sub" }, el("b", { text: "root device: " }), mem.root_note));
    }
    S.facts.replaceChildren(...kids.filter(Boolean));
  }

  /* ================================================================ loops */

  function renderAll() {
    if (dead || !st) return;
    renderHead(); renderTruth(); renderProfiles(); renderLive(); renderVerify();
    renderGov(); renderFacts();
  }

  function pushHist(L) {
    const push = (arr, v) => { arr.push(v); while (arr.length > TRACE_N) arr.shift(); };
    push(hist.mhz, num(L.mhz));
    push(hist.c, num(L.package_c));
    push(hist.w, num(L.watts));
  }

  function pollLive() {
    if (dead || inflight) return;
    inflight = true;
    call("live", {})
      .then((r) => {
        if (dead) return;
        if (r && r.ok !== false) { live = r; liveErr = null; pushHist(r); renderLive(); }
        else { liveErr = (r && r.error) || "live returned not-ok"; renderLive(); }
      })
      .catch((e) => { if (!dead) { liveErr = String(e && e.message || e); renderLive(); } })
      .finally(() => { inflight = false; });
  }

  /* Full re-read. The `live` poll is cheap; this one shells out to systemctl,
   * so it is only ever on demand or after an action. */
  function refresh(quiet) {
    return call("refresh", {})
      .then((r) => {
        const s = pickPower(r && r.state ? r.state : r);
        if (s) { st = s; renderAll(); }
        return s;
      })
      .catch((e) => { if (!quiet) { liveErr = String(e && e.message || e); renderLive(); } });
  }

  function update(nextState) {
    const s = pickPower(nextState);
    if (!s) return;
    /* Never clobber a slider mid-drag. */
    st = s;
    if (dragging.size === 0) renderAll();
    else { renderHead(); renderTruth(); renderLive(); renderVerify(); renderFacts(); }
  }

  /* ---- boot */
  if (st) renderAll();
  else {
    S.head.replaceChildren(el("h2", { text: "Performance Profiles + Resource Governor" }),
      el("div", { class: "fpwr-sub", text: "reading the machine…" }));
    refresh();
  }
  pollLive();
  timer = setInterval(pollLive, LIVE_MS);

  return {
    update,
    refresh,
    get state() { return st; },
    destroy() {
      dead = true;
      if (timer) { clearInterval(timer); timer = null; }
      root.replaceChildren();
      root.classList.remove("fpwr");
    },
  };
}

export default { mount, PALETTE };
