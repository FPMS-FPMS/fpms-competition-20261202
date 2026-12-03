/*
 * FPMS Cortex - DISPLAY panel UI.
 *
 * WHAT THIS PANEL IS HONEST ABOUT
 * -------------------------------
 * There is ONE output on this machine. eDP-1 in the lid, driven by the Intel
 * iGPU; HDMI-1 is disconnected and the GeForce 940MX has no driver bound and
 * no DRM node at all. So there is no display picker, no "extend/mirror" row
 * and no GPU selector - not greyed out, not "coming soon". The connector list
 * is shown as a measurement so the absence is visible rather than implied.
 *
 * That single output is also the safety model. Every control here that could
 * leave the operator staring at something they cannot read - rotation, mode,
 * gamma, the software brightness LUT - ARMS A REVERT. The banner that appears
 * while one is armed is the loudest thing on the page and counts down in
 * seconds, because a screen that has gone sideways is not a screen you want
 * to hunt for a button on.
 *
 * TWO PATHS, LABELLED. Brightness is the only control that needs root
 * (/sys/class/backlight/intel_backlight/brightness is root-owned and this
 * user cannot write it even in the `video` group), so it goes through
 * cortex-helper. Everything else is X11 and needs no privilege. Each card
 * carries a badge saying which, and each result says which path it took, so
 * "why did that one not work" never needs guessing.
 *
 * WHEN THE HELPER IS ABSENT the brightness card becomes a READ-ONLY gauge
 * with the exact install command underneath. It does not become a slider that
 * silently does nothing, and the rest of the panel keeps working, because the
 * rest of the panel never needed root.
 *
 * xrandr --gamma TAKES THE RECIPROCAL OF WHAT IT PRINTS (measured on this
 * display: --gamma 1:0.9:0.8 reads back as Gamma: 1.0:1.1:1.3). The warmth
 * slider works in the argument and the card shows both numbers plus the exact
 * command, so nobody rebuilds this backwards from `xrandr --verbose`.
 *
 * CONTRACT
 *   mount(rootEl, opts) -> { update(fullState), refresh(), destroy() }
 *
 *   Under the app shell, opts is the Cortex instance: call(panel, action,
 *   params), on(event, fn), state. Standalone (the -test.html fixture) it is
 *   { getState, call(action, params), subscribe }.
 */

export const PALETTE = {
  bg: "#090a16",
  accent: "#a97bff",
  cool: "#62a8ff",
  fg: "#eaeaf8",
};

const PANEL = "display";

const CSS = `
.fdsp {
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
.fdsp * { box-sizing: border-box; }
.fdsp h1 { font-size: 15px; letter-spacing: .18em; text-transform: uppercase;
           margin: 0; font-weight: 650; }
.fdsp h1 span { color: var(--accent); }
.fd-head { display: flex; align-items: baseline; gap: 14px; flex-wrap: wrap; }
.fd-sub { color: var(--dim); font-size: 12px; }
.fd-grid { display: grid; grid-template-columns: minmax(0,1fr) minmax(0,1fr);
           gap: 18px; align-items: start; }
@media (max-width: 940px) { .fd-grid { grid-template-columns: 1fr; } }

.fd-card { background: var(--panel); border: 1px solid var(--faint);
           border-radius: 10px; padding: 16px; display: flex;
           flex-direction: column; gap: 13px; }
.fd-card > header { display: flex; align-items: center; gap: 10px; }
.fd-card > header h2 { margin: 0; flex: 1; font-size: 11px; letter-spacing: .16em;
                text-transform: uppercase; color: var(--dim); font-weight: 620; }

/* the badge that says which boundary a control crosses */
.fd-path { font-size: 9.5px; letter-spacing: .12em; text-transform: uppercase;
  padding: 3px 7px; border-radius: 4px; font-weight: 650;
  border: 1px solid var(--faint); color: var(--dim); white-space: nowrap; }
.fd-path.root { border-color: color-mix(in srgb, var(--accent) 55%, transparent);
  color: var(--accent); }
.fd-path.user { border-color: color-mix(in srgb, var(--good) 45%, transparent);
  color: var(--good); }

.fd-truth { border-left: 3px solid var(--accent);
  background: color-mix(in srgb, var(--accent) 7%, transparent);
  padding: 11px 14px; border-radius: 0 7px 7px 0; font-size: 12.5px; }
.fd-truth b { color: var(--accent); }

/* the armed-revert banner. Deliberately the loudest element on the page. */
.fd-armed { border: 1px solid var(--warn);
  background: color-mix(in srgb, var(--warn) 12%, transparent);
  border-radius: 9px; padding: 14px 16px; display: flex; gap: 14px;
  align-items: center; flex-wrap: wrap; }
.fd-armed .t { flex: 1; min-width: 220px; font-size: 13px; }
.fd-armed b { color: var(--warn); }
.fd-count { font: 600 22px/1 ui-monospace, "DejaVu Sans Mono", monospace;
  color: var(--warn); font-variant-numeric: tabular-nums; }

.fd-msg { border-radius: 7px; padding: 10px 13px; font-size: 12.5px;
  border: 1px solid var(--faint); background: var(--panel2); }
.fd-msg.ok { border-color: color-mix(in srgb, var(--good) 45%, transparent); }
.fd-msg.err { border-color: color-mix(in srgb, var(--bad) 55%, transparent);
  color: color-mix(in srgb, var(--bad) 82%, var(--fg)); }
.fd-msg.warn { border-color: color-mix(in srgb, var(--warn) 50%, transparent); }
.fd-msg code { font-family: ui-monospace, "DejaVu Sans Mono", monospace;
  font-size: 11.5px; color: var(--cool); display: block; margin-top: 6px;
  word-break: break-all; }

.fd-row { display: flex; align-items: center; gap: 12px; }
.fd-row .k { color: var(--dim); font-size: 12px; }
.fd-row .v { margin-left: auto; font-variant-numeric: tabular-nums;
  font-family: ui-monospace, "DejaVu Sans Mono", monospace; font-size: 12.5px; }

.fd-big { font: 650 30px/1 ui-sans-serif, system-ui, sans-serif;
  font-variant-numeric: tabular-nums; }
.fd-big small { font-size: 13px; color: var(--dim); font-weight: 400;
  margin-left: 6px; }

input[type=range].fd-slider { -webkit-appearance: none; appearance: none;
  width: 100%; height: 6px; border-radius: 3px; background: var(--faint);
  outline: none; margin: 4px 0; }
input[type=range].fd-slider::-webkit-slider-thumb { -webkit-appearance: none;
  width: 17px; height: 17px; border-radius: 50%; background: var(--accent);
  cursor: pointer; border: 2px solid var(--bg); }
input[type=range].fd-slider::-moz-range-thumb { width: 15px; height: 15px;
  border-radius: 50%; background: var(--accent); cursor: pointer;
  border: 2px solid var(--bg); }
input[type=range].fd-slider:disabled { opacity: .4; cursor: not-allowed; }
input[type=range].fd-slider:disabled::-webkit-slider-thumb {
  background: var(--dim); cursor: not-allowed; }

.fd-btn { appearance: none; border: 1px solid var(--faint);
  background: var(--panel2); color: var(--fg); border-radius: 7px;
  padding: 8px 14px; font: inherit; font-size: 12px; cursor: pointer; }
.fd-btn:hover:not(:disabled) { border-color: var(--accent); }
.fd-btn:disabled { opacity: .42; cursor: not-allowed; }
.fd-btn.primary { border-color: var(--accent); color: var(--accent); }
.fd-btn.good { border-color: color-mix(in srgb, var(--good) 55%, transparent);
  color: var(--good); }
.fd-btn.danger { border-color: color-mix(in srgb, var(--bad) 55%, transparent);
  color: color-mix(in srgb, var(--bad) 85%, var(--fg)); }
.fd-btn.on { background: color-mix(in srgb, var(--accent) 18%, transparent);
  border-color: var(--accent); color: var(--accent); }
.fd-btns { display: flex; gap: 8px; flex-wrap: wrap; }

.fd-note { font-size: 11.5px; color: var(--dim); line-height: 1.55; }
.fd-note code, .fd-cmd { font-family: ui-monospace, "DejaVu Sans Mono", monospace;
  font-size: 11px; color: var(--cool); }
.fd-cmd { display: block; background: var(--panel2); border: 1px solid var(--faint);
  border-radius: 6px; padding: 8px 10px; margin-top: 6px; word-break: break-all; }

.fd-tab { width: 100%; border-collapse: collapse; font-size: 12px; }
.fd-tab th { text-align: left; font-size: 9px; letter-spacing: .13em;
  text-transform: uppercase; color: var(--dim); font-weight: 650;
  padding: 4px 8px 6px; border-bottom: 1px solid var(--faint); }
.fd-tab td { padding: 5px 8px; border-bottom: 1px solid var(--faint);
  font-variant-numeric: tabular-nums; }
.fd-tab tr:last-child td { border-bottom: none; }
.fd-tab .off { color: var(--dim); }

.fd-modes { display: flex; gap: 6px; flex-wrap: wrap; max-height: 108px;
  overflow-y: auto; }
.fd-modes .fd-btn { padding: 5px 9px; font-size: 11px; }

.fd-swatch { height: 26px; border-radius: 6px; border: 1px solid var(--faint); }
.fd-spin { display: inline-block; width: 9px; height: 9px; margin-right: 7px;
  border: 2px solid var(--faint); border-top-color: var(--accent);
  border-radius: 50%; animation: fd-spin .8s linear infinite; }
@keyframes fd-spin { to { transform: rotate(360deg); } }
`;

/* ------------------------------------------------------------------ utils */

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

/* Element.replaceChildren() takes Nodes and strings - NOT arrays and NOT null.
 * A .map() result handed to it straight stringifies to "[object HTMLDivElement]"
 * and a null renders the literal word "null". Both are silent. setKids flattens
 * and drops the empties so render() can pass conditionals and lists directly. */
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
  (v === null || v === undefined || Number.isNaN(v)) ? "-" : `${Number(v).toFixed(dp)}${unit}`;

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
      // The transport succeeding says nothing about the action succeeding.
      // cortex_core wraps the panel's own result; unwrap BOTH or every refusal
      // renders as a success.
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

  /* TWO DIFFERENT `call` SHAPES. The app shell mounts panels as
   * mount(root, cortex) and the Cortex's method is call(panel, action,
   * params); this panel's own bridge is call(action, params). Binding the
   * wrong one dispatches every action to a panel named after the action, and
   * the backend answers "no such panel" identically every time - which reads
   * as a backend fault rather than a wiring one. Arity cannot tell them
   * apart (both declare 2+); the shell is identified by what only the shell
   * has: an on() fan-out and a state snapshot. */
  const isShell = typeof opts.call === "function"
    && typeof opts.on === "function" && "state" in opts;

  const call = isShell
    ? async (action, params) => {
      const body = await opts.call(PANEL, action, params || {});
      if (!body || body.ok === false) throw new Error((body && body.error) || "action failed");
      const res = body.result === undefined ? body : body.result;
      if (res && res.ok === false) throw new Error(res.error || "action failed");
      return res;
    }
    : (opts.call || bridge.call);

  const getState = opts.getState
    || (isShell ? async () => (((opts.state || {}).panels) || {})[PANEL] : bridge.getState);
  /* Under the shell the SSE stream already arrives via update(); opening a
   * second EventSource here would double the server's fan-out for no new
   * data. Standalone, the fixture supplies its own or we open one. */
  const subscribe = opts.subscribe || (isShell ? null : bridge.subscribe);

  if (!document.getElementById("fdsp-css")) {
    document.head.append(h("style", { id: "fdsp-css", text: CSS }));
  }

  const el = h("div", { class: "fdsp" });
  root.replaceChildren(el);

  let state = null;
  let msg = null;              // {kind, text, cmd}
  let busy = null;             // name of the action in flight
  let unsub = null;
  let offShell = null;
  let ticker = null;

  // Slider positions are held locally while the operator drags, otherwise the
  // next state frame yanks the thumb back to the kernel's value mid-gesture.
  let pendingBright = null;
  let pendingWarmth = null;
  let pendingLut = null;

  const say = (kind, text, cmd) => { msg = { kind, text, cmd }; render(); };

  async function act(name, params, label) {
    busy = label || name;
    render();
    try {
      const res = await call(name, params || {});
      busy = null;
      say("ok", res.detail || `${label || name}: done`,
        res.command || null);
      await refresh();
      return res;
    } catch (err) {
      busy = null;
      const m = String((err && err.message) || err);
      say("err", m, /sudo |xrandr |xset |journalctl /.test(m) ? null : null);
      render();
      return null;
    }
  }

  async function refresh() {
    try {
      const st = await getState();
      if (st) { state = st; render(); }
    } catch (err) {
      say("err", `state: ${(err && err.message) || err}`);
    }
  }

  /* A countdown that ticks only while something is armed AND still has time on
   * it. No armed change => no timer at all, so an idle panel costs nothing.
   *
   * The `> 0` half is not cosmetic: an interval that keeps firing at zero and
   * calls refresh() each time is a 1 Hz request storm against the backend for
   * as long as the state says armed. Stopping at zero and refreshing ONCE
   * lets syncTicker re-arm only if the next frame really has time left. */
  function syncTicker() {
    const armed = state && state.pending_revert && state.pending_revert.seconds_left > 0;
    if (armed && ticker === null) {
      ticker = setInterval(() => {
        if (!state || !state.pending_revert) { syncTicker(); return; }
        state.pending_revert.seconds_left =
          Math.max(0, Math.round((state.pending_revert.seconds_left - 1) * 10) / 10);
        if (state.pending_revert.seconds_left <= 0) {
          clearInterval(ticker);
          ticker = null;
          refresh();
          return;
        }
        render();
      }, 1000);
    } else if (!armed && ticker !== null) {
      clearInterval(ticker);
      ticker = null;
    }
  }

  /* -------------------------------------------------------------- render */

  function render() {
    if (!state) {
      setKids(el, h("div", { class: "fd-msg" },
        h("span", { class: "fd-spin" }), "reading the display subsystem..."));
      return;
    }
    syncTicker();

    const x = state.x || {};
    const out = x.output || null;
    const bl = state.backlight || null;
    const lim = state.limits || {};
    const helper = state.helper || {};

    setKids(el,
      h("div", { class: "fd-head" },
        h("h1", {}, "Display ", h("span", {}, "//"), " ",
          out ? out.name : "eDP-1"),
        h("span", { class: "fd-sub" },
          out && out.current_mode
            ? `${out.current_mode.res} @ ${fmt(out.current_mode.hz, " Hz", 2)} - ${out.rotation}`
            : "no X output in the cache")),

      truthBanner(state),
      armedBanner(state),
      msg ? h("div", { class: `fd-msg ${msg.kind}` }, msg.text,
        msg.cmd ? h("code", {}, msg.cmd) : null) : null,
      x.available === false
        ? h("div", { class: "fd-msg err" },
          `X is not reachable (${x.error || "xrandr failed"}). Rotation, mode, `
          + "gamma and blanking are unavailable; the backlight and connector "
          + "readings below still come straight from sysfs.")
        : null,

      h("div", { class: "fd-grid" },
        h("div", { style: "display:flex;flex-direction:column;gap:18px;min-width:0" },
          brightnessCard(bl, helper, lim),
          colourCard(out, lim)),
        h("div", { style: "display:flex;flex-direction:column;gap:18px;min-width:0" },
          geometryCard(out, lim),
          blankingCard(x.screensaver || {}),
          hardwareCard(state))),

      h("div", { class: "fd-note" },
        `xrandr cache ${x.age_s === null || x.age_s === undefined ? "never refreshed"
          : `${fmt(x.age_s, " s", 1)} old`}`,
        x.stale ? " - stale. " : ". ",
        "xrandr costs ~15 ms and a rotation 1.13 s, so it runs in an action and "
        + "state() serves the cache. The backlight reading beside it is live: it "
        + "is a sysfs read.",
        " ",
        h("button", {
          class: "fd-btn", disabled: !!busy,
          onclick: () => act("refresh", {}, "Refresh"),
        }, busy === "Refresh" ? "refreshing..." : "Refresh now")));
  }

  function truthBanner(st) {
    const conns = st.connectors || [];
    const disc = (st.gpu || {}).discrete || {};
    return h("div", { class: "fd-truth" },
      h("b", {}, "One output. "),
      "This machine drives exactly one display: ",
      conns.filter((c) => c.status === "connected").map((c) => c.name).join(", ") || "none",
      ". ",
      conns.filter((c) => c.status !== "connected")
        .map((c) => `${c.name} is ${c.status}`).join(", "),
      conns.some((c) => c.status !== "connected") ? ". " : "",
      disc.device ? `The ${disc.device.split("[")[0].trim()} is on the bus with `
        + "no driver bound and no DRM node, so it cannot drive a screen or be "
        + "offloaded to. " : "",
      "There is nothing to undo a bad change from, which is why rotation, mode, "
      + "gamma and the brightness LUT below all put themselves back after "
      + `${fmt(st.limits && st.limits.revert_seconds, " s", 0)} unless you confirm.`);
  }

  function armedBanner(st) {
    const p = st.pending_revert;
    if (!p) return null;
    return h("div", { class: "fd-armed" },
      h("div", { class: "fd-count" }, `${Math.ceil(p.seconds_left)}s`),
      h("div", { class: "t" },
        h("b", {}, `${p.what} is armed. `),
        "It reverts by itself unless you confirm that you can read this. ",
        h("code", { class: "fd-cmd" }, p.revert_command)),
      h("div", { class: "fd-btns" },
        h("button", {
          class: "fd-btn good", disabled: !!busy,
          onclick: () => act("confirm", {}, "Confirm"),
        }, "Keep it"),
        h("button", {
          class: "fd-btn danger", disabled: !!busy,
          onclick: () => act("revert", {}, "Revert"),
        }, "Put it back now")));
  }

  /* ---------------------------------------------------------- brightness */

  function brightnessCard(bl, helper, lim) {
    const present = !!helper.present;
    const floor = lim.backlight_floor_pct || 5;
    const live = bl && bl.percent !== null && bl.percent !== undefined ? bl.percent : null;
    const shown = pendingBright === null ? (live === null ? floor : live) : pendingBright;

    return h("div", { class: "fd-card" },
      h("header", {},
        h("h2", {}, "Backlight"),
        h("span", { class: "fd-path root" }, present ? "via helper" : "needs helper")),

      !bl
        ? h("div", { class: "fd-note" }, "no backlight device under /sys/class/backlight.")
        : [
          h("div", { class: "fd-row" },
            h("div", { class: "fd-big" }, fmt(live, "%", 0),
              h("small", {}, `raw ${bl.raw} / ${bl.max}`))),

          h("input", {
            type: "range", class: "fd-slider",
            min: floor, max: 100, step: 1, value: Math.round(shown),
            disabled: !present || !!busy,
            oninput: (e) => { pendingBright = Number(e.target.value); render(); },
          }),
          h("div", { class: "fd-row" },
            h("span", { class: "k" }, `${floor}% floor`),
            h("span", { class: "v" }, `${Math.round(shown)}%`)),

          present
            ? h("div", { class: "fd-btns" },
              h("button", {
                class: "fd-btn primary",
                disabled: !!busy || Math.round(shown) === Math.round(live === null ? -1 : live),
                onclick: async () => {
                  const v = Math.round(shown);
                  pendingBright = null;
                  await act("brightness", { percent: v }, "Brightness");
                },
              }, busy === "Brightness" ? "applying..." : `Set ${Math.round(shown)}%`),
              h("button", {
                class: "fd-btn", disabled: !!busy || pendingBright === null,
                onclick: () => { pendingBright = null; render(); },
              }, "Cancel"))
            /* THE HELPER IS ABSENT. This is a read-only gauge with the reason
             * and the command - never a slider that quietly does nothing. */
            : h("div", { class: "fd-msg warn" },
              "cortex-helper is not running, so brightness is read-only here. ",
              bl.path, " is root-owned and this user cannot write it even in "
              + "the video group. Every other control on this panel is X11 and "
              + "still works.",
              h("code", {}, "sudo bash ~/fpms-dev/cortex/install-cortex.sh --with-helper")),

          h("div", { class: "fd-note" },
            `The floor is ${floor}%, not 0: below it the panel is dark and `
            + "there is no second display to undo from. The number above is "
            + "re-read from the kernel after every write, because a sysfs "
            + "write that reports success and did nothing looks identical "
            + "otherwise.",
            bl.writable_by_us
              ? " (This user CAN write the file directly - unusual here.)" : ""),
        ]);
  }

  /* -------------------------------------------------------------- colour */

  function colourCard(out, lim) {
    const gArg = (out && out.gamma_argument) || [1, 1, 1];
    const gProp = (out && out.gamma_property) || [1, 1, 1];
    const lut = out && out.sw_brightness !== null && out.sw_brightness !== undefined
      ? out.sw_brightness : 1;
    // Invert the backend's warmth curve so the slider lands where the display
    // actually is, rather than snapping to 0 every time state arrives.
    const warmthNow = Math.round(Math.min(100, Math.max(0,
      (1 - (gArg[2] === null || gArg[2] === undefined ? 1 : gArg[2])) / 0.45 * 100)));
    const warmth = pendingWarmth === null ? warmthNow : pendingWarmth;
    const lutShown = pendingLut === null ? lut : pendingLut;
    const lutFloor = lim.sw_brightness_floor || 0.35;
    const disabled = !out || !!busy;

    return h("div", { class: "fd-card" },
      h("header", {},
        h("h2", {}, "Colour and night shift"),
        h("span", { class: "fd-path user" }, "xrandr, no root")),

      h("div", { class: "fd-swatch", style:
        `background:linear-gradient(90deg,`
        + `rgb(255,${Math.round(255 * (1 - warmth / 100 * 0.10))},${Math.round(255 * (1 - warmth / 100 * 0.24))}) 0%,`
        + `rgb(240,${Math.round(240 * (1 - warmth / 100 * 0.10))},${Math.round(240 * (1 - warmth / 100 * 0.24))}) 100%)` }),

      h("div", { class: "fd-row" }, h("span", { class: "k" }, "Warmth"),
        h("span", { class: "v" }, `${warmth}%`)),
      h("input", {
        type: "range", class: "fd-slider", min: 0, max: 100, step: 1,
        value: warmth, disabled,
        oninput: (e) => { pendingWarmth = Number(e.target.value); render(); },
      }),
      h("div", { class: "fd-btns" },
        h("button", {
          class: "fd-btn primary", disabled: disabled || pendingWarmth === null,
          onclick: async () => {
            const w = warmth; pendingWarmth = null;
            await act("gamma", { warmth: w }, "Gamma");
          },
        }, busy === "Gamma" ? "applying..." : "Apply warmth"),
        h("button", {
          class: "fd-btn good", disabled,
          onclick: async () => {
            pendingWarmth = null; pendingLut = null;
            await act("reset_colour", {}, "Reset colour");
          },
        }, "Reset to neutral")),

      h("div", { class: "fd-row" },
        h("span", { class: "k" }, "Software brightness (colour ramp, not the backlight)"),
        h("span", { class: "v" }, fmt(lutShown, "", 2))),
      h("input", {
        type: "range", class: "fd-slider",
        min: lutFloor, max: 1, step: 0.01, value: lutShown, disabled,
        oninput: (e) => { pendingLut = Number(e.target.value); render(); },
      }),
      h("div", { class: "fd-btns" },
        h("button", {
          class: "fd-btn", disabled: disabled || pendingLut === null,
          onclick: async () => {
            const v = lutShown; pendingLut = null;
            await act("sw_brightness", { value: v }, "LUT");
          },
        }, busy === "LUT" ? "applying..." : "Apply ramp")),

      h("div", { class: "fd-note" },
        h("b", { style: "color:var(--accent)" }, "xrandr --gamma is the reciprocal "
          + "of what it prints. "),
        `This display is at Gamma ${gProp.join(":")}, which you reproduce with `,
        h("code", {}, `xrandr --gamma ${gArg.map((v) => Number(v).toFixed(3)).join(":")}`),
        ". Measured both directions on this panel. The warmth slider works in "
        + "the argument, which is why it moves blue DOWN.",
        h("br", {}),
        `The ramp multiplier stacks on the backlight, so it is floored at ${lutFloor} `
        + "and a combination that would leave the screen unreadable is refused "
        + "before it is applied, not after. Both revert themselves after "
        + `${fmt(lim.revert_seconds, " s", 0)}.`));
  }

  /* ------------------------------------------------------------ geometry */

  function geometryCard(out, lim) {
    if (!out) {
      return h("div", { class: "fd-card" },
        h("header", {}, h("h2", {}, "Geometry")),
        h("div", { class: "fd-note" }, "no X output in the cache. Refresh, or X "
          + "is not reachable from the backend."));
    }
    const cur = out.current_mode || {};
    const resList = [];
    const seen = new Set();
    for (const m of out.modes || []) {
      if (seen.has(m.res)) continue;
      seen.add(m.res);
      resList.push(m);
    }
    resList.sort((a, b) => (parseInt(b.res, 10) - parseInt(a.res, 10)));
    const rates = (out.modes || []).filter((m) => m.res === cur.res);
    const disabled = !!busy;

    return h("div", { class: "fd-card" },
      h("header", {},
        h("h2", {}, "Geometry"),
        h("span", { class: "fd-path user" }, "xrandr, no root")),

      h("div", { class: "fd-row" }, h("span", { class: "k" }, "Mode"),
        h("span", { class: "v" }, `${cur.res || "-"} @ ${fmt(cur.hz, " Hz", 2)}`)),
      h("div", { class: "fd-row" }, h("span", { class: "k" }, "Rotation"),
        h("span", { class: "v" }, out.rotation)),
      h("div", { class: "fd-row" }, h("span", { class: "k" }, "Panel orientation (EDID)"),
        h("span", { class: "v" }, out.panel_orientation || "-")),
      h("div", { class: "fd-row" }, h("span", { class: "k" }, "Physical size"),
        h("span", { class: "v" }, out.mm ? `${out.mm[0]} x ${out.mm[1]} mm` : "-")),

      h("div", { class: "fd-btns" },
        (lim.rotations || ["normal", "left", "right", "inverted"]).map((r) =>
          h("button", {
            class: "fd-btn" + (r === out.rotation ? " on" : ""),
            disabled: disabled || r === out.rotation,
            onclick: () => act("rotate", { rotation: r }, "Rotate"),
          }, r))),

      rates.length > 1
        ? h("div", {},
          h("div", { class: "fd-row" }, h("span", { class: "k" },
            `Refresh rates for ${cur.res}`)),
          h("div", { class: "fd-modes" },
            rates.map((m) => h("button", {
              class: "fd-btn" + (m.current ? " on" : ""),
              disabled: disabled || m.current,
              onclick: () => act("mode", { mode: m.res, rate: m.hz }, "Mode"),
            }, `${fmt(m.hz, " Hz", 2)}${m.doublescan ? " (2x)" : ""}`))))
        : null,

      h("div", { class: "fd-row" },
        h("span", { class: "k" }, `${resList.length} resolutions this panel advertises`)),
      h("div", { class: "fd-modes" },
        resList.map((m) => h("button", {
          class: "fd-btn" + (m.res === cur.res ? " on" : ""),
          disabled: disabled || m.res === cur.res,
          title: m.preferred ? "preferred mode" : "",
          onclick: () => act("mode", { mode: m.res }, "Mode"),
        }, m.res + (m.preferred ? " *" : "")))),

      h("div", { class: "fd-note" },
        "A rotation costs 1.13 s here and moves the pointer axes with it; a mode "
        + "the panel cannot show is a black screen no keystroke fixes. Both arm "
        + `a ${fmt(lim.revert_seconds, "-second", 0)} revert, and only one change `
        + "can be armed at a time - a second would race the first and put back a "
        + "value that was never current."));
  }

  /* ------------------------------------------------------------ blanking */

  function blankingCard(ss) {
    const disabled = !!busy;
    const mins = (s) => (s === null || s === undefined) ? "-"
      : (s === 0 ? "off" : `${Math.round(s / 60)} min`);
    return h("div", { class: "fd-card" },
      h("header", {},
        h("h2", {}, "Blanking and DPMS"),
        h("span", { class: "fd-path user" }, "xset, no root")),

      h("table", { class: "fd-tab" },
        h("tr", {}, h("th", {}, "signal"), h("th", {}, "after"), h("th", {}, "raw")),
        h("tr", {}, h("td", {}, "standby"), h("td", {}, mins(ss.standby_s)),
          h("td", { class: "off" }, `${ss.standby_s ?? "-"} s`)),
        h("tr", {}, h("td", {}, "suspend"), h("td", {}, mins(ss.suspend_s)),
          h("td", { class: "off" }, `${ss.suspend_s ?? "-"} s`)),
        h("tr", {}, h("td", {}, "off"), h("td", {}, mins(ss.off_s)),
          h("td", { class: "off" }, `${ss.off_s ?? "-"} s`)),
        h("tr", {}, h("td", {}, "screen saver"), h("td", {}, mins(ss.blank_timeout_s)),
          h("td", { class: "off" }, `${ss.blank_timeout_s ?? "-"} s`))),

      h("div", { class: "fd-row" }, h("span", { class: "k" }, "DPMS"),
        h("span", { class: "v" },
          ss.dpms_enabled === null || ss.dpms_enabled === undefined ? "-"
            : (ss.dpms_enabled ? "enabled" : "disabled"),
          ss.monitor ? ` - monitor ${ss.monitor}` : "")),

      h("div", { class: "fd-btns" },
        [5, 10, 20, 0].map((m) => h("button", {
          class: "fd-btn" + (ss.standby_s === m * 60 ? " on" : ""),
          disabled, onclick: () => act("dpms",
            { standby: m * 60, off: m ? (m + 5) * 60 : 0, blank_timeout: m * 60 },
            "Blanking"),
        }, m ? `${m} min` : "never"))),

      h("div", { class: "fd-btns" },
        h("button", {
          class: "fd-btn", disabled,
          onclick: () => act("dpms", { enabled: !ss.dpms_enabled }, "DPMS"),
        }, ss.dpms_enabled ? "Disable DPMS" : "Enable DPMS"),
        h("button", {
          class: "fd-btn danger", disabled: disabled || ss.dpms_enabled === false,
          onclick: () => act("blank_now", { confirm: true }, "Blank"),
        }, "Blank the screen now")),

      h("div", { class: "fd-note" },
        "Blanking now is the one risky-looking control that is actually safe: "
        + "DPMS off comes back on any keypress or pointer move, so it arms no "
        + "revert. It is refused outright when DPMS is disabled, because then "
        + "it would silently do nothing. \"never\" disables both DPMS and the "
        + "screen saver - useful for a robot demo, and it means the panel stays "
        + "lit on battery."));
  }

  /* ------------------------------------------------------------ hardware */

  function hardwareCard(st) {
    const g = st.gpu || {};
    const d = g.discrete || {};
    const conns = st.connectors || [];
    return h("div", { class: "fd-card" },
      h("header", {}, h("h2", {}, "Hardware"),
        h("span", { class: "fd-path user" }, "sysfs, live")),

      h("table", { class: "fd-tab" },
        h("tr", {}, h("th", {}, "connector"), h("th", {}, "status"),
          h("th", {}, "crtc"), h("th", {}, "dpms")),
        conns.map((c) => h("tr", {},
          h("td", {}, c.name),
          h("td", { class: c.status === "connected" ? "" : "off" }, c.status),
          h("td", { class: "off" }, c.enabled || "-"),
          h("td", { class: "off" }, c.dpms || "-")))),

      h("div", { class: "fd-row" }, h("span", { class: "k" }, g.device || "iGPU"),
        h("span", { class: "v" },
          `${g.gt_act_mhz ?? "-"} MHz act / ${g.gt_max_mhz ?? "-"} max`)),

      h("div", { class: "fd-msg" },
        h("b", {}, d.device || "discrete GPU"), " - ",
        d.usable ? "usable." : d.why || "not usable."),

      h("div", { class: "fd-note" },
        "The GT clock is live from i915 sysfs and is the one number that says "
        + "whether the only accelerator in this machine is idling or working."));
  }

  /* --------------------------------------------------------- lifecycle */

  refresh();
  // Ask the backend to re-read xrandr on mount: the cache may have been primed
  // at import and be minutes old by the time anyone opens this panel.
  call("refresh", {}).then(() => refresh()).catch(() => {});

  if (isShell && typeof opts.on === "function") {
    const fn = (snap) => {
      const st = ((snap || {}).panels || {})[PANEL];
      if (st) { state = st; render(); }
    };
    opts.on("state", fn);
    offShell = () => { /* the shell has no off(); update() stops being called */ };
  } else if (subscribe) {
    try { unsub = subscribe((st) => { state = st; render(); }); } catch { unsub = null; }
  }

  return {
    /* The shell hands panels the WHOLE telemetry snapshot, not this panel's
     * slice - reading snap.panels.display here is what keeps the panel from
     * rendering the machine's CPU load into a brightness gauge. */
    update(snap) {
      const st = ((snap || {}).panels || {})[PANEL] || (snap && snap.backlights ? snap : null);
      if (st) { state = st; render(); }
    },
    refresh,
    get state() { return state; },
    destroy() {
      if (ticker !== null) { clearInterval(ticker); ticker = null; }
      if (typeof unsub === "function") { try { unsub(); } catch {} }
      if (typeof offShell === "function") { try { offShell(); } catch {} }
      root.replaceChildren();
    },
  };
}

export default { mount, PALETTE };
