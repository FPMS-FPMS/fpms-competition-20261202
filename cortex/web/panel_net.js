/*
 * FPMS Cortex - NETWORK + HOTSPOT panel UI.
 *
 * WHAT THIS PANEL IS HONEST ABOUT
 * -------------------------------
 * The QCA6174 in this laptop CANNOT run a 5 GHz access point. Its EEPROM
 * regulatory domain marks all 27 of its 5 GHz channels "no IR" (no initiating
 * radiation), and 2.4 GHz channels 12-13 are "no IR" too, with 14 disabled.
 * So there is no band selector in the hotspot controls - not a disabled one,
 * not a "5 GHz (unsupported)" option. The channel picker offers 1-11 and the
 * constraint is stated in plain words next to it. Offering a band the radio
 * can never beacon on would be a lie about the machine.
 *
 * "no IR" blocks TRANSMITTING first, not listening. That is why this machine
 * can be associated to a 5 GHz network right now (it found it by passive
 * scan) while still being unable to host one. The UI says so, because the two
 * facts look contradictory until you know that.
 *
 * AP+STA: MEASURED, NOT ASSUMED. `iw phy` advertises a combination allowing
 * one AP plus two managed interfaces across two channels, which reads like
 * "hotspot while online works". It does not. Bringing FPMS-Hotspot up while
 * associated to a 5 GHz network reconfigured the single wlp2s0 netdev from
 * type managed to type AP on 2.4 GHz ch 6 and dropped the association -
 * NetworkManager adds no second vif, so the advertised combination is never
 * exercised. This panel shows the measurement, states the advertisement
 * underneath it so the disagreement is visible, and makes the toggle confirm
 * before it costs you the venue link.
 *
 * 192.168.137.1 is rendered as a fact, not a field. The robot and the
 * dashboards hardcode it; the backend refuses to change it and so does this.
 *
 * CONTRACT
 * --------
 *   mount(rootEl, opts) -> controller
 *
 *   opts.getState()           -> Promise<state dict from panel_net.state()>
 *   opts.call(action, params) -> Promise<result dict>
 *   opts.subscribe(cb)        -> optional; unsubscribe fn
 *
 * Defaults bridge to cortex_core: GET /api/state (reading .panels.net) and
 * POST /api/action with {panel:"net", action, params}. No dependencies.
 */

export const PALETTE = {
  bg: "#090a16",
  accent: "#a97bff",
  cool: "#62a8ff",
  fg: "#eaeaf8",
};

const PANEL = "net";

const CSS = `
.fnet {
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
.fnet * { box-sizing: border-box; }
.fnet h1 { font-size: 15px; letter-spacing: .18em; text-transform: uppercase;
           margin: 0; font-weight: 650; }
.fnet h1 span { color: var(--accent); }
.fn-head { display: flex; align-items: baseline; gap: 14px; flex-wrap: wrap; }
.fn-sub { color: var(--dim); font-size: 12px; }
.fn-grid { display: grid; grid-template-columns: minmax(0,1fr) minmax(0,1fr);
           gap: 18px; align-items: start; }
@media (max-width: 900px) { .fn-grid { grid-template-columns: 1fr; } }

.fn-card { background: var(--panel); border: 1px solid var(--faint);
           border-radius: 10px; padding: 16px; display: flex;
           flex-direction: column; gap: 13px; }
.fn-card > h2 { margin: 0; font-size: 11px; letter-spacing: .16em;
                text-transform: uppercase; color: var(--dim); font-weight: 620; }

/* the constraint banner - never hidden, never apologetic */
.fn-truth { border-left: 3px solid var(--accent);
  background: color-mix(in srgb, var(--accent) 7%, transparent);
  padding: 11px 14px; border-radius: 0 7px 7px 0; font-size: 12.5px; }
.fn-truth b { color: var(--accent); font-weight: 640; }
.fn-truth .fn-why { display: block; margin-top: 5px; color: var(--dim); }

.fn-alarm { border-left: 3px solid var(--bad);
  background: color-mix(in srgb, var(--bad) 12%, transparent);
  padding: 12px 14px; border-radius: 0 7px 7px 0; font-size: 13px; }
.fn-alarm b { color: var(--bad); }

/* link readout */
.fn-link { display: flex; align-items: center; gap: 16px; flex-wrap: wrap; }
.fn-ssid { font-size: 21px; font-weight: 640; letter-spacing: .01em; }
.fn-badge { font-size: 10.5px; letter-spacing: .12em; text-transform: uppercase;
  padding: 3px 8px; border-radius: 999px; border: 1px solid var(--faint);
  color: var(--dim); white-space: nowrap; }
.fn-badge.on { color: var(--bg); background: var(--good); border-color: transparent;
               font-weight: 660; }
.fn-badge.off { color: var(--bg); background: var(--dim); border-color: transparent; }
.fn-badge.warn { color: var(--bg); background: var(--warn); border-color: transparent;
                 font-weight: 660; }
.fn-badge.cool { color: var(--cool); border-color: color-mix(in srgb, var(--cool) 45%, transparent); }

.fn-stats { display: grid; grid-template-columns: repeat(auto-fit, minmax(96px,1fr));
            gap: 12px; }
.fn-stat { display: flex; flex-direction: column; gap: 2px; }
.fn-stat .k { font-size: 10px; letter-spacing: .13em; text-transform: uppercase;
              color: var(--dim); }
.fn-stat .v { font-size: 16px; font-weight: 600; font-variant-numeric: tabular-nums; }
.fn-stat .v.cool { color: var(--cool); }

/* signal bars */
.fn-bars { display: inline-flex; align-items: flex-end; gap: 2px; height: 15px; }
.fn-bars i { width: 3.5px; background: var(--faint); border-radius: 1px;
             display: block; transition: background .18s; }
.fn-bars i:nth-child(1) { height: 30%; }
.fn-bars i:nth-child(2) { height: 52%; }
.fn-bars i:nth-child(3) { height: 76%; }
.fn-bars i:nth-child(4) { height: 100%; }
.fn-bars i.lit { background: var(--cool); }
.fn-bars.strong i.lit { background: var(--good); }
.fn-bars.weak i.lit { background: var(--warn); }

/* network list */
.fn-list { display: flex; flex-direction: column; gap: 2px; max-height: 330px;
           overflow-y: auto; margin: 0 -6px; padding: 0 6px; }
.fn-net { display: flex; align-items: center; gap: 11px; padding: 8px 9px;
  border-radius: 7px; cursor: pointer; border: 1px solid transparent;
  background: none; color: inherit; font: inherit; text-align: left; width: 100%; }
.fn-net:hover { background: var(--panel2); }
.fn-net.sel { border-color: color-mix(in srgb, var(--accent) 55%, transparent);
              background: color-mix(in srgb, var(--accent) 9%, transparent); }
.fn-net.cur { border-color: color-mix(in srgb, var(--good) 45%, transparent); }
.fn-net .nm { flex: 1; min-width: 0; overflow: hidden; text-overflow: ellipsis;
              white-space: nowrap; }
.fn-net .nm.hidden { color: var(--dim); font-style: italic; }
.fn-net .meta { font-size: 11px; color: var(--dim); font-variant-numeric: tabular-nums;
                white-space: nowrap; }
.fn-net .lock { font-size: 11px; color: var(--dim); width: 12px; text-align: center; }

/* controls */
.fn-row { display: flex; gap: 9px; align-items: center; flex-wrap: wrap; }
.fn-btn { font: inherit; font-size: 12.5px; font-weight: 560; cursor: pointer;
  padding: 8px 15px; border-radius: 7px; border: 1px solid var(--faint);
  background: var(--panel2); color: var(--fg); transition: .15s; }
.fn-btn:hover:not(:disabled) { border-color: color-mix(in srgb, var(--fg) 34%, transparent); }
.fn-btn:disabled { opacity: .4; cursor: not-allowed; }
.fn-btn.pri { background: var(--accent); border-color: var(--accent); color: #16100a;
              font-weight: 660; }
.fn-btn.pri:hover:not(:disabled) { filter: brightness(1.1); }
.fn-btn.danger { color: var(--bad); border-color: color-mix(in srgb, var(--bad) 40%, transparent); }
.fn-in { font: inherit; font-size: 13px; padding: 8px 11px; border-radius: 7px;
  border: 1px solid var(--faint); background: var(--bg); color: var(--fg);
  min-width: 0; flex: 1; }
.fn-in:focus { outline: none; border-color: var(--accent); }
.fn-lab { font-size: 11px; letter-spacing: .1em; text-transform: uppercase;
          color: var(--dim); }

/* hotspot toggle */
.fn-toggle { display: flex; align-items: center; gap: 13px; cursor: pointer;
             user-select: none; }
.fn-sw { width: 52px; height: 28px; border-radius: 999px; background: var(--panel2);
  border: 1px solid var(--faint); position: relative; transition: .22s; flex: none; }
.fn-sw::after { content: ""; position: absolute; top: 3px; left: 3px; width: 20px;
  height: 20px; border-radius: 50%; background: var(--dim); transition: .22s; }
.fn-sw.on { background: color-mix(in srgb, var(--accent) 32%, transparent);
            border-color: var(--accent); }
.fn-sw.on::after { left: 27px; background: var(--accent); }
.fn-sw.busy { opacity: .55; }
.fn-toggle .tl { font-size: 14px; font-weight: 600; }
.fn-toggle .ts { font-size: 11.5px; color: var(--dim); }

/* channel picker */
.fn-chans { display: flex; gap: 5px; flex-wrap: wrap; }
.fn-chan { font: inherit; font-size: 12px; font-variant-numeric: tabular-nums;
  width: 34px; height: 30px; border-radius: 6px; cursor: pointer;
  border: 1px solid var(--faint); background: var(--panel2); color: var(--dim); }
.fn-chan:hover { color: var(--fg); }
.fn-chan.on { background: var(--accent); border-color: var(--accent);
              color: #16100a; font-weight: 660; }

/* clients */
.fn-cli { display: flex; align-items: center; gap: 11px; padding: 7px 9px;
  border-radius: 6px; background: var(--panel2); font-size: 12.5px; }
.fn-cli .ip { font-variant-numeric: tabular-nums; font-weight: 600; }
.fn-cli .mac { color: var(--dim); font-family: ui-monospace, monospace; font-size: 11.5px; }
.fn-cli .st { margin-left: auto; font-size: 10px; letter-spacing: .1em;
              text-transform: uppercase; color: var(--dim); }
.fn-empty { color: var(--dim); font-size: 12.5px; font-style: italic; }

.fn-kv { display: flex; justify-content: space-between; gap: 12px; font-size: 12.5px;
         padding: 3px 0; border-bottom: 1px solid color-mix(in srgb, var(--fg) 6%, transparent); }
.fn-kv:last-child { border-bottom: none; }
.fn-kv .k { color: var(--dim); }
.fn-kv .v { font-variant-numeric: tabular-nums; text-align: right; }
.fn-kv .v.lock { color: var(--cool); }

.fn-msg { font-size: 12.5px; padding: 9px 12px; border-radius: 7px; }
.fn-msg.ok { background: color-mix(in srgb, var(--good) 13%, transparent); color: var(--good); }
.fn-msg.err { background: color-mix(in srgb, var(--bad) 13%, transparent); color: var(--bad); }
.fn-msg.info { background: var(--panel2); color: var(--dim); }
.fn-spin { display: inline-block; width: 11px; height: 11px; border-radius: 50%;
  border: 2px solid var(--faint); border-top-color: var(--accent);
  animation: fn-spin .7s linear infinite; }
@keyframes fn-spin { to { transform: rotate(360deg); } }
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

function bars(signal) {
  const n = signal >= 75 ? 4 : signal >= 55 ? 3 : signal >= 35 ? 2 : signal >= 5 ? 1 : 0;
  const cls = "fn-bars" + (n >= 4 ? " strong" : n <= 1 ? " weak" : "");
  return h("span", { class: cls, title: `${signal}%` },
    [0, 1, 2, 3].map((i) => h("i", { class: i < n ? "lit" : "" })));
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
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ panel: PANEL, action, params: params || {} }),
      });
      const body = await r.json().catch(() => ({ ok: false, error: `HTTP ${r.status}` }));
      // The transport succeeding says nothing about the action succeeding:
      // cortex_core wraps the panel result, and the panel reports its own
      // ok/error inside it. Unwrap and surface the inner failure.
      if (!r.ok || body.ok === false) {
        throw new Error(body.error || `HTTP ${r.status}`);
      }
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
  const getState = opts.getState || bridge.getState;
  const subscribe = opts.subscribe || bridge.subscribe;

  /* TWO DIFFERENT `call` SHAPES, AND TAKING THE WRONG ONE BREAKS EVERY ACTION.
   *
   * This panel's own bridge is call(action, params). The shell in app.js mounts
   * panels as mount(root, cortex) and the Cortex's method is
   * call(panel, action, params) - so `opts.call || bridge.call` silently bound
   * the three-argument form and then invoked it with two: every hotspot and
   * connect dispatched to panel "connect" with an object as its action, and the
   * backend answered "no such panel". It failed the same way every time, which
   * is why it read as a backend problem rather than a wiring one.
   *
   * Arity is not the test - app.js declares call(panel, action, params = {}),
   * so Function.length is 2 there as well. The shell is identified by what only
   * the shell has: an `on()` fan-out and a `state` snapshot. */
  const isShell = typeof opts.call === "function"
    && typeof opts.on === "function" && "state" in opts;
  const call = isShell
    ? async (action, params) => {
      const body = await opts.call(PANEL, action, params || {});
      // The shell hands back the raw envelope {ok, panel, action, result}; the
      // panel's own bridge already unwraps. Match the bridge's contract so the
      // rest of this file sees one shape and a refusal still throws.
      if (!body || body.ok === false) throw new Error((body && body.error) || "action failed");
      const res = body.result === undefined ? body : body.result;
      if (res && res.ok === false) throw new Error(res.error || "action failed");
      return res;
    }
    : (opts.call || bridge.call);

  if (!document.getElementById("fnet-css")) {
    document.head.append(h("style", { id: "fnet-css", text: CSS }));
  }

  const el = h("div", { class: "fnet" });
  root.replaceChildren(el);

  let state = null;
  let selected = null;      // ssid awaiting connect
  let busy = new Set();
  let msg = null;           // {kind, text}
  let hotspotChan = null;   // pending channel choice
  let unsub = null;

  const say = (kind, text) => { msg = { kind, text }; render(); };

  async function act(name, params, label) {
    busy.add(label || name);
    say("info", `${label || name}...`);
    render();
    try {
      const res = await call(name, params || {});
      busy.delete(label || name);
      const warns = (res && res.warnings) || [];
      say(warns.length ? "info" : "ok",
          warns.length ? warns.join(" ") : `${label || name}: done`);
      await refresh();
      return res;
    } catch (err) {
      busy.delete(label || name);
      say("err", String(err.message || err));
      render();
      return null;
    }
  }

  async function refresh() {
    try {
      state = await getState();
      render();
    } catch (err) {
      say("err", `state: ${err.message || err}`);
    }
  }

  /* -------------------------------------------------------------- render */

  function render() {
    if (!state) {
      setKids(el, h("div", { class: "fn-msg info" },
        h("span", { class: "fn-spin" }), " reading radio..."));
      return;
    }
    const link = state.link || {};
    const ps = state.power_save || {};
    const hs = state.hotspot || {};
    const lim = state.ap_limits || {};
    const combo = state.combinations || {};

    setKids(el, 
      h("div", { class: "fn-head" },
        h("h1", {}, "Network ", h("span", {}, "//"), " ", state.device || "wlan"),
        h("span", { class: "fn-sub" }, state.chipset || "")),

      // Power save is a safety property here, so it is never buried.
      psBanner(ps),
      msg ? h("div", { class: `fn-msg ${msg.kind}` }, msg.text) : null,

      h("div", { class: "fn-grid" },
        h("div", { style: "display:flex;flex-direction:column;gap:18px;min-width:0" },
          linkCard(link, ps),
          scanCard()),
        h("div", { style: "display:flex;flex-direction:column;gap:18px;min-width:0" },
          hotspotCard(hs, lim, combo, link),
          clientsCard(hs))),
    );
  }

  function psBanner(ps) {
    if (ps.runtime === "on") {
      return h("div", { class: "fn-alarm" },
        h("b", {}, "WI-FI POWER SAVE IS ON. "),
        ps.warning || "",
        h("span", { class: "fn-why" },
          "Fixing it needs root and is not done from here: see the ",
          h("code", {}, "powersave_check"), " action for the exact commands."));
    }
    if (ps.runtime === "unknown") {
      return h("div", { class: "fn-truth" },
        h("b", {}, "Power save state unknown. "),
        ps.warning || "iw could not be read.");
    }
    if (!ps.conf_sets_disable) {
      return h("div", { class: "fn-truth" },
        h("b", {}, "Power save is off, but not pinned. "),
        ps.warning || "");
    }
    return null;
  }

  function linkCard(link, ps) {
    const kids = [h("h2", {}, "Association")];
    if (!link.connected) {
      kids.push(h("div", { class: "fn-link" },
        h("span", { class: "fn-ssid", style: "color:var(--dim)" }, "Not connected"),
        h("span", { class: "fn-badge off" }, "down")));
    } else {
      kids.push(
        h("div", { class: "fn-link" },
          bars(link.signal_pct || 0),
          h("span", { class: "fn-ssid" }, link.ssid || "(hidden)"),
          h("span", { class: "fn-badge on" }, "linked"),
          h("span", { class: "fn-badge cool" }, link.band || ""),
          h("span", { class: "fn-badge" }, `ch ${link.channel ?? "?"}`),
          ps.runtime === "off"
            ? h("span", { class: "fn-badge on" }, "powersave off")
            : h("span", { class: "fn-badge warn" }, "powersave " + (ps.runtime || "?"))),
        h("div", { class: "fn-stats" },
          stat("Signal", `${link.signal_dbm} dBm`, true),
          stat("RX", link.rx_bitrate_short || "-"),
          stat("TX", link.tx_bitrate_short || "-"),
          stat("Freq", link.freq_mhz ? `${link.freq_mhz} MHz` : "-")),
        h("div", { class: "fn-kv" },
          h("span", { class: "k" }, "BSSID"),
          h("span", { class: "v" }, link.bssid || "-")));
    }
    kids.push(h("div", { class: "fn-row" },
      h("button", {
        class: "fn-btn", disabled: !link.connected || busy.size > 0,
        onclick: () => act("disconnect", {}, "Disconnect"),
      }, "Disconnect"),
      h("button", {
        class: "fn-btn", disabled: busy.size > 0,
        onclick: () => act("radio", { on: false }, "Wi-Fi off"),
      }, "Radio off")));
    return h("div", { class: "fn-card" }, kids);
  }

  function stat(k, v, cool) {
    return h("div", { class: "fn-stat" },
      h("span", { class: "k" }, k),
      h("span", { class: "v" + (cool ? " cool" : "") }, v));
  }

  function scanCard() {
    const nets = state.networks || [];
    const scanning = busy.has("Scan");
    return h("div", { class: "fn-card" },
      h("div", { style: "display:flex;align-items:center;gap:10px" },
        h("h2", { style: "flex:1" }, `Networks (${nets.length})`),
        h("button", {
          class: "fn-btn", disabled: scanning,
          onclick: () => act("scan", {}, "Scan"),
        }, scanning ? "Scanning..." : "Scan")),
      h("div", { class: "fn-list" },
        nets.length ? nets.map(netRow)
          : h("div", { class: "fn-empty" }, "no networks in the last scan")),
      selected ? connectRow() : null);
  }

  function netRow(n) {
    const cls = "fn-net" + (n.in_use ? " cur" : "") +
                (selected && selected.ssid === n.ssid && !n.in_use ? " sel" : "");
    return h("button", {
      class: cls,
      onclick: () => {
        if (n.in_use) return;
        if (n.hidden) { say("info", "This BSS broadcasts no SSID; connect by typing it above."); return; }
        selected = (selected && selected.ssid === n.ssid) ? null : n;
        render();
      },
    },
      bars(n.signal),
      h("span", { class: "nm" + (n.hidden ? " hidden" : "") }, n.label),
      h("span", { class: "lock" }, n.open ? "" : "●"),
      h("span", { class: "meta" }, `${n.band} · ch ${n.channel} · ${n.signal}%`),
      n.in_use ? h("span", { class: "fn-badge on" }, "current") : null);
  }

  function connectRow() {
    const pw = h("input", {
      class: "fn-in", type: "password", placeholder:
        selected.open ? "open network - no passphrase" : "passphrase",
      disabled: selected.open,
    });
    const go = () => act("connect",
      { ssid: selected.ssid, password: pw.value }, `Connect ${selected.ssid}`)
      .then((r) => { if (r) { selected = null; render(); } });
    pw.addEventListener("keydown", (e) => { if (e.key === "Enter") go(); });
    return h("div", { class: "fn-row", style: "margin-top:4px" },
      h("span", { class: "fn-lab" }, selected.ssid), pw,
      h("button", { class: "fn-btn pri", disabled: busy.size > 0, onclick: go }, "Connect"));
  }

  /* ------------------------------------------------------------ hotspot */

  function hotspotCard(hs, lim, combo, link) {
    const on = !!hs.active;
    const toggling = busy.has("Hotspot");
    const chans = hs.channels_allowed || lim.ap_channels_2ghz || [];
    const cur = hotspotChan ?? Number(hs.channel || 6);

    const sw = h("div", { class: "fn-sw" + (on ? " on" : "") + (toggling ? " busy" : "") });
    const toggle = h("div", {
      class: "fn-toggle",
      onclick: () => {
        if (toggling) return;
        if (on) { act("hotspot_off", {}, "Hotspot"); return; }
        // Turning the hotspot on takes the client link down - measured, not
        // predicted. The operator confirms that once, explicitly, instead of
        // finding out at a venue.
        if (link.connected) {
          const ok = window.confirm(
            `Starting the hotspot will DISCONNECT ${link.ssid}.\n\n`
            + "Measured on this machine: NetworkManager reconfigures the one "
            + "wlp2s0 netdev from client to access point rather than adding a "
            + "second interface, so the association is lost. There is no "
            + "hotspot-while-online on this path.\n\nContinue?");
          if (!ok) return;
        }
        act("hotspot_on", { confirm_drop_link: true }, "Hotspot");
      },
    }, sw, h("div", {},
      h("div", { class: "tl" }, hs.ssid || "FPMS-GROUND"),
      h("div", { class: "ts" }, on ? "broadcasting" : "off")));

    // The AP+STA answer, measured on this machine and stated as a fact.
    // combo.advertised is what `iw phy` claims; combo.concurrent is what
    // actually happens. When they disagree, the measurement is what is shown
    // and the claim is shown underneath it, because an operator who has read
    // the phy's combination list deserves to know why it does not apply.
    const meas = combo.measured || {};
    const coexist = h("div", { class: "fn-alarm" },
      h("b", {}, "The hotspot REPLACES the client link. "),
      meas.detail
        || "Starting the hotspot drops the current association.",
      combo.advertised
        ? h("span", { class: "fn-why" },
            `The radio itself advertises AP+STA across up to `
            + `${combo.max_channels} channels, so this is a NetworkManager `
            + "limitation rather than a hardware one. "
            + (meas.caveat || ""))
        : null,
      link.connected
        ? h("span", { class: "fn-why" },
            `Right now that means losing ${link.ssid} `
            + `(${link.band} ch ${link.channel}).`)
        : null);

    return h("div", { class: "fn-card" },
      h("h2", {}, "Hotspot"),
      hs.exists ? null : h("div", { class: "fn-alarm" },
        h("b", {}, "Profile missing. "),
        `nmcli connection "${hs.profile}" does not exist.`),
      toggle,

      h("div", { class: "fn-truth" },
        h("b", {}, "2.4 GHz, channels 1-11. That is the whole range."),
        h("span", { class: "fn-why" }, lim.reason || "")),

      coexist,

      h("div", {},
        h("div", { class: "fn-lab", style: "margin-bottom:7px" }, "Channel"),
        h("div", { class: "fn-chans" }, chans.map((c) =>
          h("button", {
            class: "fn-chan" + (c === cur ? " on" : ""),
            onclick: () => { hotspotChan = c; render(); },
          }, c)))),
      hotspotChan !== null && hotspotChan !== Number(hs.channel)
        ? h("div", { class: "fn-row" },
            h("button", {
              class: "fn-btn pri", disabled: busy.size > 0,
              onclick: () => act("set_hotspot", { channel: hotspotChan },
                                 `Channel ${hotspotChan}`)
                .then((r) => { if (r) hotspotChan = null; }),
            }, `Apply channel ${hotspotChan}`),
            h("span", { class: "fn-sub" }, "takes effect on the next hotspot restart"))
        : null,

      h("div", {},
        h("div", { class: "fn-kv" },
          h("span", { class: "k" }, "Gateway"),
          h("span", { class: "v lock" }, `${hs.gateway} · fixed`)),
        h("div", { class: "fn-kv" },
          h("span", { class: "k" }, "IPv4"), h("span", { class: "v" }, hs.ipv4_method || "-")),
        h("div", { class: "fn-kv" },
          h("span", { class: "k" }, "Band"), h("span", { class: "v" }, hs.band_locked || "-"))),
      h("div", { class: "fn-sub" }, hs.gateway_reason || ""));
  }

  function clientsCard(hs) {
    const cl = hs.clients || [];
    return h("div", { class: "fn-card" },
      h("div", { style: "display:flex;align-items:center;gap:10px" },
        h("h2", { style: "flex:1" }, `Clients (${cl.length})`),
        h("button", {
          class: "fn-btn", disabled: !hs.active || busy.size > 0,
          onclick: () => act("hotspot_clients", {}, "Refresh clients"),
        }, "Refresh")),
      !hs.active
        ? h("div", { class: "fn-empty" }, "hotspot is off")
        : cl.length
          ? cl.map((c) => h("div", { class: "fn-cli" },
              h("span", { class: "ip" }, c.ip),
              h("span", { class: "mac" }, c.mac),
              h("span", { class: "st" }, c.state)))
          : h("div", { class: "fn-empty" },
              "no peers in the neighbour table yet. A client that has not sent "
              + "traffic since associating will not appear here."));
  }

  /* --------------------------------------------------------- lifecycle */

  refresh();
  try { unsub = subscribe((st) => { state = st; render(); }); } catch { unsub = null; }

  return {
    refresh,
    get state() { return state; },
    destroy() {
      if (typeof unsub === "function") { try { unsub(); } catch {} }
      root.replaceChildren();
    },
  };
}

export default { mount, PALETTE };
