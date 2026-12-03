/*
 * FPMS Cortex - ORANGE PI USB BRIDGE panel UI.
 *
 * Front end for backend/panel_usb.py.  Five views over one bus:
 *
 *   BUS      live device list, hot-plug aware, honest about confidence
 *   CONSOLE  serial terminal (RK3588 debug UART defaults to 1500000 baud)
 *   FLASH    Rockchip maskrom/loader detection + rkdeveloptool state
 *   IMAGE    the destructive path: writing a raw image to a block device
 *   FIND PI  mDNS first, ARP second, because the Pi's DHCP lease moves
 *
 * SECURITY: EVERY DEVICE-DERIVED STRING IS TEXT, NEVER MARKUP.
 * -----------------------------------------------------------
 * USB descriptors (manufacturer, product, serial) are supplied by whatever is
 * plugged in.  A hostile device can call itself
 * `<img src=x onerror=...>` for the price of a config descriptor.  So this
 * file contains no innerHTML, no outerHTML, no insertAdjacentHTML, no
 * document.write and no template-string HTML.  Every node is built with
 * createElement and every device string reaches the DOM through textContent
 * or createTextNode (see h() below).  Attribute values go through
 * setAttribute, which never parses markup - but class names are still taken
 * from a fixed whitelist (roleClass()) rather than from the device, so a
 * device cannot even pick its own CSS.
 *
 * SAFETY: block_write_image can end a disk.  The backend refuses non-removable
 * devices, the root disk and anything mounted, and demands a confirmation
 * string that names the device AND its size.  This UI does not paper over any
 * of that: it shows the refusal reasons in full, disables paste in the
 * confirmation box (a confirmation you can paste is a click-through with extra
 * steps), and makes the final control a press-and-HOLD, not a click.  A
 * partition table was lost on this machine this week; that is the design brief.
 *
 * CONTRACT
 * --------
 *   mount(rootElement, api) -> { update(state), destroy() }
 *
 *   api.call(panel, action, params) -> Promise<result>
 *   api.state                       -> latest telemetry (snapshot or panel)
 *
 * Also accepts the older house shape used by the sibling panels
 * (api.call(action, params) + api.getState() + api.subscribe(cb)); see
 * makeBridge().  With neither, it falls back to /api/state + /api/action.
 */

export const PALETTE = {
  bg: "#090a16",
  accent: "#a97bff",
  cool: "#62a8ff",
  fg: "#eaeaf8",
};

const PANEL = "usb";

/* The RK3588 debug UART on the Orange Pi 5 runs at 1500000, not 115200.
 * Everyone gets this wrong once; the UI says it out loud instead. */
const DEFAULT_BAUD = 1500000;

const BAUD_NOTES = {
  1500000: "RK3588 / Orange Pi 5 debug UART - the one you want",
  115200:  "the wrong guess for RK3588 - garbage or silence",
  1000000: "some RK3566 boards",
  9600:    "ancient peripherals only",
};

const CSS = `
.fusb {
  --bg: ${PALETTE.bg};
  --accent: ${PALETTE.accent};
  --cool: ${PALETTE.cool};
  --fg: ${PALETTE.fg};
  --dim: color-mix(in srgb, var(--fg) 55%, transparent);
  --faint: color-mix(in srgb, var(--fg) 13%, transparent);
  --hair: color-mix(in srgb, var(--fg) 8%, transparent);
  --panel: color-mix(in srgb, var(--fg) 4%, var(--bg));
  --panel2: color-mix(in srgb, var(--fg) 7%, var(--bg));
  --warn: #ffb020;
  --bad: #ff4d4d;
  --good: #3fd88a;
  background: var(--bg); color: var(--fg);
  font: 14px/1.5 ui-sans-serif, system-ui, -apple-system, "Segoe UI", sans-serif;
  padding: 20px 22px 26px; display: flex; flex-direction: column; gap: 16px;
  box-sizing: border-box; min-height: 100%;
}
.fusb *, .fusb *::before, .fusb *::after { box-sizing: border-box; }
.fusb ::selection { background: color-mix(in srgb, var(--accent) 45%, transparent); }

/* ---------------------------------------------------------------- header */
.fu-head { display: flex; align-items: center; gap: 16px; flex-wrap: wrap; }
.fu-head h1 { margin: 0; font-size: 15px; font-weight: 650;
  letter-spacing: .18em; text-transform: uppercase; }
.fu-head h1 b { color: var(--accent); font-weight: 650; }
.fu-live { display: inline-flex; align-items: center; gap: 7px;
  font-size: 11px; letter-spacing: .12em; text-transform: uppercase;
  color: var(--dim); }
.fu-dot { width: 7px; height: 7px; border-radius: 50%; background: var(--good);
  box-shadow: 0 0 0 0 color-mix(in srgb, var(--good) 70%, transparent);
  animation: fu-pulse 2.4s ease-out infinite; }
.fu-dot.cold { background: var(--dim); animation: none; box-shadow: none; }
@keyframes fu-pulse {
  0% { box-shadow: 0 0 0 0 color-mix(in srgb, var(--good) 60%, transparent); }
  70% { box-shadow: 0 0 0 7px transparent; }
  100% { box-shadow: 0 0 0 0 transparent; } }
.fu-spacer { flex: 1 1 auto; }

/* ------------------------------------------------------------------ tabs */
.fu-tabs { display: flex; gap: 3px; background: var(--panel);
  border: 1px solid var(--hair); border-radius: 11px; padding: 4px;
  align-self: flex-start; flex-wrap: wrap; }
.fu-tab { appearance: none; border: 0; background: transparent; color: var(--dim);
  font: inherit; font-size: 12px; letter-spacing: .1em; text-transform: uppercase;
  padding: 8px 15px; border-radius: 8px; cursor: pointer; display: flex;
  align-items: center; gap: 8px; transition: color .14s, background .14s; }
.fu-tab:hover { color: var(--fg); background: var(--panel2); }
.fu-tab[aria-selected="true"] { color: var(--bg); background: var(--accent);
  font-weight: 640; }
.fu-tab[aria-selected="true"] .fu-pill { background: rgba(0,0,0,.28); color: inherit; }
.fu-tab.danger[aria-selected="true"] { background: var(--bad); }
.fu-pill { font-size: 10.5px; line-height: 1; padding: 3px 6px; border-radius: 20px;
  background: var(--panel2); color: var(--dim); letter-spacing: .04em; }
.fu-tab svg { width: 14px; height: 14px; flex: none; }

/* ----------------------------------------------------------------- cards */
.fu-card { background: var(--panel); border: 1px solid var(--hair);
  border-radius: 12px; padding: 15px 16px; display: flex; flex-direction: column;
  gap: 12px; min-width: 0; }
.fu-card > h2 { margin: 0; font-size: 11px; letter-spacing: .16em;
  text-transform: uppercase; color: var(--dim); font-weight: 620;
  display: flex; align-items: center; gap: 9px; }
.fu-card > h2 .fu-spacer { min-width: 12px; }
.fu-card > h2 { flex-wrap: wrap; }
.fu-nw { white-space: nowrap; }
.fu-grid { display: grid; gap: 14px; align-items: start;
  grid-template-columns: minmax(0, 1.35fr) minmax(0, 1fr); }
@media (max-width: 1000px) { .fu-grid { grid-template-columns: 1fr; } }
.fu-col { display: flex; flex-direction: column; gap: 14px; min-width: 0; }

.fu-note { border-left: 3px solid var(--cool);
  background: color-mix(in srgb, var(--cool) 7%, transparent);
  padding: 10px 13px; border-radius: 0 8px 8px 0; font-size: 12.5px;
  color: var(--fg); }
.fu-note b { color: var(--cool); font-weight: 640; }
.fu-note, .fu-out, .fu-steps { overflow-wrap: anywhere; }
.fu-note.accent { border-left-color: var(--accent);
  background: color-mix(in srgb, var(--accent) 8%, transparent); }
.fu-note.accent b { color: var(--accent); }
.fu-note.warn { border-left-color: var(--warn);
  background: color-mix(in srgb, var(--warn) 9%, transparent); }
.fu-note.warn b { color: var(--warn); }
.fu-note.bad { border-left-color: var(--bad);
  background: color-mix(in srgb, var(--bad) 11%, transparent); }
.fu-note.bad b { color: var(--bad); }
.fu-note .fu-why { display: block; margin-top: 5px; color: var(--dim);
  font-size: 12px; }
.fu-empty { color: var(--dim); font-size: 12.5px; font-style: italic;
  padding: 10px 2px; }

/* --------------------------------------------------------------- buttons */
.fu-btn { appearance: none; font: inherit; font-size: 12.5px; cursor: pointer;
  border: 1px solid var(--faint); background: var(--panel2); color: var(--fg);
  padding: 8px 14px; border-radius: 8px; display: inline-flex; gap: 8px;
  align-items: center; transition: border-color .14s, background .14s, color .14s; }
.fu-btn:hover:not(:disabled) { border-color: var(--accent); color: var(--accent); }
.fu-btn:disabled { opacity: .42; cursor: not-allowed; }
.fu-btn.primary { background: var(--accent); border-color: var(--accent);
  color: #100804; font-weight: 620; }
.fu-btn.primary:hover:not(:disabled) { filter: brightness(1.12); color: #100804; }
.fu-btn.cool { border-color: color-mix(in srgb, var(--cool) 55%, transparent);
  color: var(--cool); }
.fu-btn.cool:hover:not(:disabled) { background: color-mix(in srgb, var(--cool) 14%, transparent);
  color: var(--cool); }
.fu-btn.ghost { background: transparent; }
.fu-btn svg { width: 13px; height: 13px; flex: none; }
.fu-row { display: flex; gap: 9px; align-items: center; flex-wrap: wrap; }
.fu-row.tight { gap: 6px; }

.fu-inp, .fu-sel { appearance: none; font: inherit; font-size: 12.5px;
  background: var(--bg); color: var(--fg); border: 1px solid var(--faint);
  border-radius: 8px; padding: 8px 11px; min-width: 0; }
.fu-inp:focus, .fu-sel:focus { outline: none; border-color: var(--cool);
  box-shadow: 0 0 0 3px color-mix(in srgb, var(--cool) 18%, transparent); }
.fu-inp::placeholder { color: color-mix(in srgb, var(--fg) 30%, transparent); }
.fu-sel { padding-right: 26px; background-image:
  linear-gradient(45deg, transparent 50%, ${PALETTE.fg} 50%),
  linear-gradient(135deg, ${PALETTE.fg} 50%, transparent 50%);
  background-position: calc(100% - 14px) 51%, calc(100% - 9px) 51%;
  background-size: 5px 5px, 5px 5px; background-repeat: no-repeat; }
.fu-lbl { font-size: 10.5px; letter-spacing: .14em; text-transform: uppercase;
  color: var(--dim); display: block; margin-bottom: 5px; }
.fu-mono { font-family: ui-monospace, "JetBrains Mono", "DejaVu Sans Mono", monospace; }

/* ------------------------------------------------------------ device list */
.fu-devs { display: flex; flex-direction: column; gap: 8px; }
.fu-dev { display: grid; grid-template-columns: 34px minmax(0,1fr) auto;
  gap: 12px; align-items: start; padding: 11px 12px; border-radius: 10px;
  background: var(--panel2); border: 1px solid transparent;
  transition: border-color .15s, background .15s; }
.fu-dev:hover { border-color: var(--faint); }
.fu-dev.sel { border-color: var(--accent);
  background: color-mix(in srgb, var(--accent) 9%, var(--panel2)); }
.fu-dev.hot { animation: fu-arrive 1.6s ease-out; }
@keyframes fu-arrive {
  0% { background: color-mix(in srgb, var(--good) 34%, var(--panel2));
       border-color: var(--good); }
  100% { background: var(--panel2); border-color: transparent; } }
.fu-ico { width: 34px; height: 34px; border-radius: 9px; display: grid;
  place-items: center; background: var(--bg); border: 1px solid var(--hair); }
.fu-ico svg { width: 17px; height: 17px; }
.fu-ico.r-storage, .fu-ico.r-rockchip { border-color: color-mix(in srgb, var(--accent) 50%, transparent); }
.fu-ico.r-serial { border-color: color-mix(in srgb, var(--cool) 55%, transparent); }
.fu-ico.r-hub { opacity: .55; }
.fu-dev .nm { font-size: 13.5px; font-weight: 600; word-break: break-word; }
.fu-dev .ln2 { font-size: 11.5px; color: var(--dim); margin-top: 2px;
  display: flex; gap: 8px; flex-wrap: wrap; align-items: center; }
.fu-dev .det { font-size: 11.5px; color: var(--dim); margin-top: 5px;
  line-height: 1.45; }
.fu-dev .right { display: flex; flex-direction: column; align-items: flex-end;
  gap: 6px; }
.fu-tag { font-size: 10px; letter-spacing: .1em; text-transform: uppercase;
  padding: 3px 7px; border-radius: 5px; background: var(--bg);
  border: 1px solid var(--hair); color: var(--dim); white-space: nowrap; }
.fu-tag.role { color: var(--fg); }
.fu-tag.rm { color: var(--accent); border-color: color-mix(in srgb, var(--accent) 45%, transparent); }
.fu-tag.hi { color: var(--good); border-color: color-mix(in srgb, var(--good) 40%, transparent); }
.fu-tag.med { color: var(--warn); border-color: color-mix(in srgb, var(--warn) 38%, transparent); }
.fu-tag.lo { color: var(--bad); border-color: color-mix(in srgb, var(--bad) 40%, transparent); }
.fu-tag.cool { color: var(--cool); border-color: color-mix(in srgb, var(--cool) 40%, transparent); }
.fu-roles { display: flex; gap: 6px; flex-wrap: wrap; }
.fu-roles .fu-tag { cursor: default; }

/* -------------------------------------------------------------- terminal */
.fu-term { background: #060a0e; border: 1px solid var(--hair); border-radius: 10px;
  font-family: ui-monospace, "JetBrains Mono", "DejaVu Sans Mono", monospace;
  font-size: 12.5px; line-height: 1.5; padding: 11px 13px; overflow: auto;
  height: clamp(240px, 42vh, 460px); white-space: pre-wrap; word-break: break-all;
  color: color-mix(in srgb, var(--fg) 88%, transparent); scrollbar-width: thin; }
.fu-term .l { display: block; }
.fu-term .l.tx { color: var(--accent); }
.fu-term .l.sys { color: var(--cool); font-style: italic; }
.fu-term .l.err { color: var(--bad); }
.fu-term .l.pend { color: var(--fg); background: color-mix(in srgb, var(--cool) 10%, transparent); }
.fu-term .l .ts { color: color-mix(in srgb, var(--fg) 28%, transparent); }
.fu-termbar { display: flex; gap: 9px; align-items: center; flex-wrap: wrap;
  font-size: 11.5px; color: var(--dim); }
.fu-sendrow { display: flex; gap: 8px; align-items: stretch; }
.fu-sendrow .fu-inp { flex: 1 1 auto; font-family: ui-monospace, monospace; }
.fu-baud { display: flex; flex-direction: column; gap: 5px; }
.fu-baudnote { font-size: 11.5px; color: var(--dim); }
.fu-baudnote.hot { color: var(--warn); }

/* --------------------------------------------------------------- disks */
.fu-disk { border: 1px solid var(--hair); border-radius: 11px; padding: 13px;
  display: flex; flex-direction: column; gap: 9px; background: var(--panel2); }
.fu-disk.blocked { opacity: .92; border-style: dashed; }
.fu-disk.armed { border-color: var(--bad);
  box-shadow: 0 0 0 3px color-mix(in srgb, var(--bad) 16%, transparent); }
.fu-disk .dh { display: flex; align-items: baseline; gap: 10px; flex-wrap: wrap; }
.fu-disk .dh .p { font-size: 14px; font-weight: 640; }
.fu-disk .dh .sz { color: var(--accent); font-size: 13px; }
.fu-disk .dh .md { color: var(--dim); font-size: 12px; }
.fu-parts { display: flex; gap: 6px; flex-wrap: wrap; }
.fu-part { font-size: 11px; padding: 3px 8px; border-radius: 5px;
  background: var(--bg); border: 1px solid var(--hair); color: var(--dim); }
.fu-part.mnt { color: var(--warn); border-color: color-mix(in srgb, var(--warn) 35%, transparent); }
.fu-block { font-size: 12px; color: var(--bad); display: flex; gap: 8px;
  align-items: flex-start; }
.fu-block .x { color: var(--bad); font-weight: 700; flex: none; }
.fu-verdict { font-size: 10.5px; letter-spacing: .12em; text-transform: uppercase;
  padding: 4px 9px; border-radius: 6px; font-weight: 640; }
.fu-verdict.no { color: var(--bad); background: color-mix(in srgb, var(--bad) 14%, transparent); }
.fu-verdict.yes { color: var(--warn); background: color-mix(in srgb, var(--warn) 15%, transparent); }
.fu-confirm { border: 1px solid var(--bad); border-radius: 10px; padding: 14px;
  background: color-mix(in srgb, var(--bad) 7%, var(--bg));
  display: flex; flex-direction: column; gap: 11px; }
.fu-req { font-family: ui-monospace, monospace; font-size: 14px; letter-spacing: .04em;
  color: var(--bad); background: var(--bg); border: 1px dashed color-mix(in srgb, var(--bad) 50%, transparent);
  padding: 8px 11px; border-radius: 7px; user-select: none; }
.fu-match { font-size: 11.5px; color: var(--dim); }
.fu-match.ok { color: var(--good); }
.fu-hold { position: relative; overflow: hidden; appearance: none; font: inherit;
  font-size: 13px; font-weight: 650; letter-spacing: .1em; text-transform: uppercase;
  border: 1px solid var(--bad); background: transparent; color: var(--bad);
  padding: 12px 18px; border-radius: 9px; cursor: pointer; }
.fu-hold:disabled { opacity: .38; cursor: not-allowed; }
.fu-hold .fill { position: absolute; inset: 0 auto 0 0; width: 0%;
  background: var(--bad); opacity: .9; }
.fu-hold .cap { position: relative; mix-blend-mode: difference; color: #fff; }

/* --------------------------------------------------------------- misc */
.fu-kv { display: grid; grid-template-columns: auto minmax(0,1fr); gap: 5px 14px;
  font-size: 12.5px; }
.fu-kv dt { color: var(--dim); }
.fu-kv dd { margin: 0; word-break: break-word; }
.fu-steps { margin: 0; padding-left: 20px; font-size: 12.5px; color: var(--fg);
  display: flex; flex-direction: column; gap: 6px; }
.fu-steps code { font-family: ui-monospace, monospace; font-size: 12px;
  background: var(--bg); padding: 1px 5px; border-radius: 4px; color: var(--cool); }
.fu-out { background: #060a0e; border: 1px solid var(--hair); border-radius: 8px;
  padding: 10px 12px; font-family: ui-monospace, monospace; font-size: 12px;
  white-space: pre-wrap; word-break: break-word; max-height: 220px; overflow: auto;
  color: var(--dim); }
.fu-msg { font-size: 12.5px; padding: 9px 13px; border-radius: 8px;
  display: flex; gap: 9px; align-items: center; }
.fu-msg.info { background: var(--panel2); color: var(--dim); }
.fu-msg.ok { background: color-mix(in srgb, var(--good) 12%, transparent); color: var(--good); }
.fu-msg.err { background: color-mix(in srgb, var(--bad) 12%, transparent); color: var(--bad); }
.fu-spin { display: inline-block; width: 11px; height: 11px; border-radius: 50%;
  border: 2px solid var(--faint); border-top-color: var(--accent); flex: none;
  animation: fu-spin .7s linear infinite; }
@keyframes fu-spin { to { transform: rotate(360deg); } }
.fu-hits { display: flex; flex-direction: column; gap: 7px; }
.fu-hit { display: flex; gap: 10px; align-items: center; padding: 9px 11px;
  border-radius: 9px; background: var(--panel2); font-size: 12.5px; }
.fu-hit .ip { font-family: ui-monospace, monospace; color: var(--cool); font-size: 13.5px; }
.fu-hit.found { border: 1px solid color-mix(in srgb, var(--good) 45%, transparent); }
.fu-hit.found .ip { color: var(--good); }
`;

/* ==========================================================================
 * DOM helpers.  This is the only place nodes are created, and it is the
 * reason no device string can become markup: `text` and children go through
 * textContent / createTextNode, attributes through setAttribute.
 * ======================================================================== */

const h = (tag, attrs = {}, ...kids) => {
  const el = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (v === null || v === undefined || v === false) continue;
    if (k === "class") el.className = v;
    else if (k === "text") el.textContent = v;               // never innerHTML
    else if (k === "value") el.value = v;
    else if (k.startsWith("on") && typeof v === "function") {
      el.addEventListener(k.slice(2), v);
    } else el.setAttribute(k, v === true ? "" : String(v));
  }
  for (const kid of kids.flat(4)) {
    if (kid === null || kid === undefined || kid === false || kid === true) continue;
    el.append(kid.nodeType ? kid : document.createTextNode(String(kid)));
  }
  return el;
};

/* Coerce anything the backend hands us into a display string.  Objects and
 * numbers included - a device that reports {} for its product must not print
 * "[object Object]" into a list. */
const txt = (v, fallback = "") => {
  if (v === null || v === undefined) return fallback;
  if (typeof v === "string") return v || fallback;
  if (typeof v === "number" || typeof v === "boolean") return String(v);
  try { return JSON.stringify(v); } catch { return fallback; }
};

/* Device strings are attacker-controlled, and not only for markup: control
 * characters and bidi overrides make a device list lie about what is plugged
 * in (an RLO override renders "gnp.exe" as "exe.png").  Strip C0/C1 and the
 * bidi controls by code point - no literal control bytes in this source - and
 * cap the length so a 4 kB product string cannot push the layout apart. */
function stripUnsafe(s) {
  let out = "";
  for (const ch of s) {
    const c = ch.codePointAt(0);
    if (c < 0x20) continue;                       // C0
    if (c >= 0x7f && c <= 0x9f) continue;         // DEL + C1
    if (c === 0x200e || c === 0x200f) continue;   // LRM / RLM
    if (c >= 0x202a && c <= 0x202e) continue;     // LRE..RLO
    if (c >= 0x2066 && c <= 0x2069) continue;     // LRI..PDI
    out += ch;
  }
  return out;
}

const clean = (v, max = 160) => {
  const s = stripUnsafe(txt(v));
  return s.length > max ? `${s.slice(0, max - 1)}...` : s;
};

const SVG_NS = "http://www.w3.org/2000/svg";
const icon = (paths) => {
  const s = document.createElementNS(SVG_NS, "svg");
  s.setAttribute("viewBox", "0 0 24 24");
  s.setAttribute("fill", "none");
  s.setAttribute("stroke", "currentColor");
  s.setAttribute("stroke-width", "1.7");
  s.setAttribute("stroke-linecap", "round");
  s.setAttribute("stroke-linejoin", "round");
  s.setAttribute("aria-hidden", "true");
  for (const d of paths) {
    const p = document.createElementNS(SVG_NS, "path");
    p.setAttribute("d", d);
    s.append(p);
  }
  return s;
};

/* Static path data, keyed by the backend's role vocabulary. */
const ICONS = {
  storage:      ["M4 5h16v14H4z", "M8 5v14", "M16 9h1"],
  "card-reader":["M3 6h18v12H3z", "M3 10h18", "M7 15h4"],
  video:        ["M3 7h11v10H3z", "M14 11l7-4v10l-7-4"],
  hid:          ["M3 5h18v11H3z", "M8 20h8", "M12 16v4"],
  biometric:    ["M12 3a9 9 0 0 1 9 9", "M12 7a5 5 0 0 1 5 5v4",
                 "M12 11v6", "M7 12a5 5 0 0 1 2-4", "M4 15a8 8 0 0 1 .6-6"],
  bluetooth:    ["M8 7l8 6-4 3V5l4 3-8 6"],
  wireless:     ["M8 7l8 6-4 3V5l4 3-8 6"],
  hub:          ["M12 4v6", "M6 20v-4", "M18 20v-4", "M6 16h12v-2H6z", "M12 10v4"],
  serial:       ["M4 8h16v8H4z", "M8 8V6h8v2", "M8 12h.01", "M12 12h.01", "M16 12h.01"],
  rockchip:     ["M7 7h10v10H7z", "M4 10h3", "M4 14h3", "M17 10h3", "M17 14h3",
                 "M10 4v3", "M14 4v3", "M10 17v3", "M14 17v3"],
  audio:        ["M5 10v4h3l4 3V7l-4 3H5z", "M16 9a4 4 0 0 1 0 6"],
  net:          ["M3 12h18", "M12 3a15 15 0 0 1 0 18", "M12 3a15 15 0 0 0 0 18",
                 "M12 3a9 9 0 0 1 0 18 9 9 0 0 1 0-18z"],
  other:        ["M12 3l8 4.5v9L12 21l-8-4.5v-9z"],
  warn:         ["M12 4l9 16H3z", "M12 10v4", "M12 17h.01"],
  refresh:      ["M20 12a8 8 0 1 1-2.6-5.9", "M20 4v5h-5"],
  power:        ["M12 4v8", "M7.5 7a7 7 0 1 0 9 0"],
  send:         ["M4 12l16-8-6 8 6 8z"],
  flash:        ["M13 3L5 14h6l-1 7 8-11h-6z"],
  disk:         ["M4 5h16v14H4z", "M12 9a3 3 0 1 0 0 6 3 3 0 0 0 0-6z", "M17 17h.01"],
};
const iconFor = (role) => icon(ICONS[role] || ICONS.other);

/* A device never picks its own CSS class: role comes from a fixed list. */
const KNOWN_ROLES = new Set(Object.keys(ICONS));
const roleClass = (role) => (KNOWN_ROLES.has(role) ? role : "other");

const CONF_CLASS = { high: "hi", medium: "med", low: "lo" };

const hhmmss = (t) => {
  const d = new Date((Number(t) || 0) * 1000);
  const p = (n) => String(n).padStart(2, "0");
  return `${p(d.getHours())}:${p(d.getMinutes())}:${p(d.getSeconds())}`;
};

const bytesHuman = (n) => {
  const v = Number(n) || 0;
  const u = ["B", "KiB", "MiB", "GiB", "TiB"];
  let i = 0; let x = v;
  while (x >= 1024 && i < u.length - 1) { x /= 1024; i += 1; }
  return `${x >= 100 || i === 0 ? Math.round(x) : x.toFixed(1)} ${u[i]}`;
};

/* Terminal text.  u-boot and the kernel emit ANSI colour; printing the raw
 * escapes is mojibake and interpreting them is a parser I do not want in the
 * console.  Drop OSC and CSI sequences, keep tab, drop the other C0. */
const ESC = 0x1b;
function deansi(input) {
  const s = txt(input);
  let out = "";
  let i = 0;
  while (i < s.length) {
    const c = s.charCodeAt(i);
    if (c === ESC) {
      const next = s[i + 1];
      if (next === "[" || next === "(") {            // CSI / charset select
        i += 2;
        while (i < s.length) {
          const k = s.charCodeAt(i);
          i += 1;
          if (k >= 0x40 && k <= 0x7e) break;         // final byte
        }
        continue;
      }
      if (next === "]") {                            // OSC ... BEL | ESC \
        i += 2;
        while (i < s.length) {
          const k = s.charCodeAt(i);
          if (k === 0x07) { i += 1; break; }
          if (k === ESC && s[i + 1] === "\\") { i += 2; break; }
          i += 1;
        }
        continue;
      }
      i += 2;                                        // lone two-char escape
      continue;
    }
    if (c === 0x09) { out += "    "; i += 1; continue; }
    if (c < 0x20 || (c >= 0x7f && c <= 0x9f)) { i += 1; continue; }
    out += s[i];
    i += 1;
  }
  return out;
}

/* ==========================================================================
 * Bridge: adapt whichever host contract we were handed.
 * ======================================================================== */

function pickPanel(snapshot) {
  if (!snapshot || typeof snapshot !== "object") return null;
  const nested = snapshot.panels && snapshot.panels[PANEL];
  if (nested) return nested;
  // The shell starts with api.state === {} before the first SSE frame.  An
  // empty object is not a panel state, and treating it as one paints an empty
  // bus and never asks again.
  if (snapshot.panel === PANEL || Array.isArray(snapshot.devices)) return snapshot;
  return null;
}

function makeBridge(api = {}) {
  const httpCall = async (action, params) => {
    const r = await fetch("/api/action", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ panel: PANEL, action, params: params || {} }),
    });
    if (!r.ok) throw new Error(`POST /api/action -> ${r.status}`);
    return r.json();
  };
  const httpState = async () => {
    const r = await fetch("/api/state", { headers: { Accept: "application/json" } });
    if (!r.ok) throw new Error(`GET /api/state -> ${r.status}`);
    return pickPanel(await r.json());
  };

  let call = httpCall;
  if (typeof api.call === "function") {
    // The documented shape is call(panel, action, params); the sibling panels
    // were written against an older call(action, params).  Arity cannot decide
    // it - the shell's `async call(panel, action, params = {})` reports
    // length 2, because a default argument ends the count.  getState() is the
    // older shape's tell, so that, and only that, selects two-argument mode.
    const houseShape = typeof api.getState === "function" && api.call.length <= 2;
    call = houseShape
      ? (action, params) => api.call(action, params || {})
      : (action, params) => api.call(PANEL, action, params || {});
  }

  const getState = typeof api.getState === "function"
    ? async () => pickPanel(await api.getState())
    : (typeof api.call === "function"
        ? async () => pickPanel(await call("refresh", {}))
        : httpState);

  const subscribe = typeof api.subscribe === "function"
    ? (cb) => api.subscribe((s) => cb(pickPanel(s)))
    : null;

  return { call, getState, subscribe, api };
}

/* ==========================================================================
 * mount
 * ======================================================================== */

const TABS = [
  { id: "bus",     label: "Bus",      ico: "hub" },
  { id: "console", label: "Console",  ico: "serial" },
  { id: "flash",   label: "Flash",    ico: "rockchip" },
  { id: "image",   label: "Image",    ico: "disk", danger: true },
  { id: "net",     label: "Find Pi",  ico: "net" },
];

export function mount(rootElement, api = {}) {
  const bridge = makeBridge(api);
  const { call, getState } = bridge;

  if (!document.getElementById("fusb-css")) {
    document.head.append(h("style", { id: "fusb-css", text: CSS }));
  }

  const el = h("div", { class: "fusb" });
  rootElement.replaceChildren(el);

  let state = pickPanel(api.state) || null;
  let view = "bus";
  let msg = null;               // { kind, text }
  let destroyed = false;
  let lastHostUpdate = 0;       // when the host last pushed telemetry
  let unsub = null;

  /* Hot-plug bookkeeping: first time we saw a device key, so an arrival can
   * be highlighted for a moment.  Keyed by syspath+id, because a re-plug into
   * a different port is a genuinely different thing to show. */
  const seen = new Map();
  const events = [];            // [{ t, kind, text }]

  const scratch = {
    port: "",                   // chosen serial port (may come from the bus view)
    baud: DEFAULT_BAUD,
    newline: "\r",
    term: [],                   // local terminal buffer [{ kind, text, t }]
    cursor: 0,
    pending: "",
    follow: true,
    armed: null,                // { name, required, size, model }
    imagePath: "",
    confirmText: "",
    blocks: null,               // last block_list result
    rk: null,                   // last rk_detect / rk_list result
    rkOut: null,                // last rkdeveloptool output blob
    flashConfirm: null,         // { required, loader }
    netResolve: null,
    netArp: null,
    busy: new Set(),
  };

  /* ------------------------------------------------------------ plumbing */

  const say = (kind, text) => { msg = { kind, text: txt(text) }; paint(); };

  function note(kind, text) {
    events.unshift({ t: Date.now() / 1000, kind, text: txt(text) });
    if (events.length > 40) events.length = 40;
  }

  async function act(action, params, label) {
    const tag = label || action;
    scratch.busy.add(tag);
    say("info", `${tag}...`);
    try {
      const res = await call(action, params || {});
      scratch.busy.delete(tag);
      if (res && res.ok === false) {
        // A refusal is a result, not a crash: show it and let the view render
        // the blockers.  needs_confirmation is not an error at all.
        if (!res.needs_confirmation) say("err", txt(res.error, `${tag} failed`));
        else say("info", txt(res.error, "confirmation required"));
      } else {
        say("ok", `${tag}: ok`);
      }
      return res;
    } catch (err) {
      scratch.busy.delete(tag);
      say("err", `${tag}: ${txt(err && err.message, String(err))}`);
      return { ok: false, error: String((err && err.message) || err) };
    }
  }

  async function refresh() {
    try {
      const next = await getState();
      if (destroyed || !next) return;
      state = next;
      paint();
    } catch (err) {
      say("err", `state: ${txt(err && err.message, String(err))}`);
    }
  }

  /* ------------------------------------------------------------ chrome */

  const headTitle = h("h1", {}, "ORANGE PI ", h("b", { text: "USB BRIDGE" }));
  const headLive = h("span", { class: "fu-live" });
  const msgSlot = h("div", {});
  const tabBar = h("div", { class: "fu-tabs", role: "tablist" });
  const viewSlot = h("div", { class: "fu-col" });

  const tabButtons = new Map();
  for (const t of TABS) {
    const pill = h("span", { class: "fu-pill", text: "" });
    const btn = h("button", {
      class: `fu-tab${t.danger ? " danger" : ""}`,
      type: "button",
      role: "tab",
      "aria-selected": String(view === t.id),
      onclick: () => goto(t.id),
    }, iconFor(t.ico), h("span", { text: t.label }), pill);
    tabButtons.set(t.id, { btn, pill });
    tabBar.append(btn);
  }

  el.append(
    h("div", { class: "fu-head" },
      headTitle,
      headLive,
      h("span", { class: "fu-spacer" }),
      h("button", {
        class: "fu-btn ghost", type: "button",
        onclick: () => { note("info", "manual rescan"); refresh(); },
      }, iconFor("refresh"), "Rescan bus")),
    tabBar,
    msgSlot,
    viewSlot);

  /* ------------------------------------------------------------- views */

  const builders = {
    bus: buildBus,
    console: buildConsole,
    flash: buildFlash,
    image: buildImage,
    net: buildNet,
  };
  const built = new Map();

  function goto(id) {
    if (!builders[id] || view === id) return;
    view = id;
    paint();
  }

  function currentView() {
    if (!built.has(view)) built.set(view, builders[view](ctx));
    return built.get(view);
  }

  function paint() {
    if (destroyed) return;
    diffDevices();

    // header liveness
    const hot = state && state.hotplug ? state.hotplug : {};
    const live = txt(hot.mode) === "netlink";
    headLive.replaceChildren(
      h("span", { class: `fu-dot${live ? "" : " cold"}` }),
      h("span", {
        text: live
          ? `hot-plug live - gen ${txt(hot.generation, "0")}`
          : `hot-plug: ${txt(hot.mode, "unknown")}`,
      }));

    // tab counters
    const devs = (state && state.devices) || [];
    const real = devs.filter((d) => d && d.role !== "hub").length;
    const ports = ((state && state.serial_ports) || {}).ports || [];
    const rk = (state && state.rockchip) || [];
    const conn = ((state && state.console) || {}).connected;
    const counts = {
      bus: real ? String(real) : "0",
      console: conn ? "live" : (ports.length ? String(ports.length) : "0"),
      flash: rk.length ? String(rk.length) : "0",
      image: scratch.armed ? "armed" : "",
      net: "",
    };
    for (const [id, { btn, pill }] of tabButtons) {
      btn.setAttribute("aria-selected", String(id === view));
      const c = counts[id];
      pill.textContent = c || "";
      pill.style.display = c ? "" : "none";
    }

    // message strip
    if (!msg) msgSlot.replaceChildren();
    else {
      msgSlot.replaceChildren(h("div", { class: `fu-msg ${msg.kind}` },
        msg.kind === "info" ? h("span", { class: "fu-spin" }) : null,
        h("span", { text: msg.text })));
    }

    const v = currentView();
    if (viewSlot.firstChild !== v.el) viewSlot.replaceChildren(v.el);
    v.sync();
  }

  const ctx = {
    get state() { return state; },
    get scratch() { return scratch; },
    seen,
    events,
    call, act, say, note, refresh, goto,
    paint,
    isBusy: (tag) => scratch.busy.has(tag),
  };

  /* --------------------------------------------------------- telemetry */

  // Track arrivals/removals for the event strip and the arrival flash.
  let firstDiff = true;
  function diffDevices() {
    const devs = (state && state.devices) || [];
    const now = Date.now() / 1000;
    const live = new Set();
    for (const d of devs) {
      const key = `${txt(d.syspath, d.sysfs)}|${txt(d.id)}`;
      live.add(key);
      if (!seen.has(key)) {
        seen.set(key, now);
        if (!firstDiff) {
          note("plug", `${clean(d.label, 48)} (${clean(d.id, 12)}) attached`);
        }
      }
    }
    for (const key of [...seen.keys()]) {
      if (!live.has(key)) {
        seen.delete(key);
        if (!firstDiff) note("unplug", `${clean(key.split("|")[1], 12)} detached`);
      }
    }
    if (devs.length) firstDiff = false;
  }

  /* Poll only when the host is not pushing.  If update() has been called in
   * the last 6 s the host owns the cadence and we stay quiet. */
  const pollTimer = setInterval(() => {
    if (destroyed) return;
    if (Date.now() - lastHostUpdate < 6000) return;
    refresh();
  }, 2000);

  if (bridge.subscribe) {
    try {
      unsub = bridge.subscribe((s) => {
        if (destroyed || !s) return;
        state = s;
        lastHostUpdate = Date.now();
        paint();
      });
    } catch { unsub = null; }
  }

  /* Serial pump: only runs while a port is open. */
  let serialTimer = null;
  function pumpOn() {
    if (serialTimer) return;
    serialTimer = setInterval(async () => {
      if (destroyed) return;
      const res = await call("serial_read", { cursor: scratch.cursor, limit: 400 })
        .catch((e) => ({ ok: false, error: String((e && e.message) || e) }));
      if (!res || res.ok === false) return;
      for (const line of res.lines || []) {
        scratch.term.push({ kind: "rx", t: line.t, text: deansi(line.text) });
      }
      if (scratch.term.length > 4000) scratch.term.splice(0, scratch.term.length - 4000);
      scratch.cursor = Number(res.cursor) || scratch.cursor;
      scratch.pending = deansi(res.pending);
      if (res.connected === false) { pumpOff(); refresh(); }
      const v = built.get("console");
      if (v && view === "console") v.sync();
    }, 250);
  }
  function pumpOff() {
    if (serialTimer) { clearInterval(serialTimer); serialTimer = null; }
  }
  ctx.pumpOn = pumpOn;
  ctx.pumpOff = pumpOff;

  /* --------------------------------------------------------- lifecycle */

  paint();
  if (!state) refresh();
  else if (state.console && state.console.connected) {
    scratch.cursor = 0;
    scratch.port = txt(state.console.port);
    scratch.baud = Number(state.console.baud) || DEFAULT_BAUD;
    pumpOn();
  }

  return {
    /* The documented host hook: new telemetry, no re-mount. */
    update(next) {
      if (destroyed) return;
      const s = pickPanel(next);
      if (!s) return;
      state = s;
      lastHostUpdate = Date.now();
      if (s.console && s.console.connected) pumpOn();
      paint();
    },
    destroy() {
      destroyed = true;
      clearInterval(pollTimer);
      pumpOff();
      if (typeof unsub === "function") { try { unsub(); } catch { /* gone */ } }
      // Deliberately NOT closing the serial port: unmounting a panel must not
      // drop somebody's console session.  serial_close is an explicit button.
      try { rootElement.replaceChildren(); } catch { /* detached already */ }
    },
    refresh,
    get state() { return state; },
  };
}

/* ==========================================================================
 * VIEW: BUS - what is actually plugged in
 * ======================================================================== */

function buildBus(ctx) {
  const list = h("div", { class: "fu-devs" });
  const roles = h("div", { class: "fu-roles" });
  const warnBox = h("div", { class: "fu-col" });
  const evBox = h("div", { class: "fu-col" });

  const el = h("div", { class: "fu-grid" },
    h("div", { class: "fu-col" },
      h("section", { class: "fu-card" },
        h("h2", {}, h("span", { class: "fu-nw", text: "Devices on the bus" }),
          h("span", { class: "fu-spacer" }), roles),
        list)),
    h("div", { class: "fu-col" },
      h("section", { class: "fu-card" },
        h("h2", {}, "What the bus is telling us"),
        warnBox,
        h("div", { class: "fu-note" },
          h("b", { text: "Strings here come from the device." }),
          " Manufacturer, product and serial are whatever the descriptor says,",
          " so they are rendered as text, never as markup, and control and",
          " bidi characters are stripped before display.",
          h("span", { class: "fu-why", text:
            "Classification uses interface class codes first and the product "
            + "string only as a last resort - that is what the confidence tag "
            + "means." }))),
      h("section", { class: "fu-card" },
        h("h2", {}, "Hot-plug log"),
        evBox)));

  function deviceRow(d) {
    const role = roleClass(txt(d.role, "other"));
    const conf = CONF_CLASS[txt(d.confidence)] || "";
    const key = `${txt(d.syspath, d.sysfs)}|${txt(d.id)}`;
    const first = ctx.seen.get(key) || 0;
    const fresh = Date.now() / 1000 - first < 2;

    const meta = [];
    if (d.vendor_name) meta.push(clean(d.vendor_name, 40));
    meta.push(clean(d.id, 12));
    meta.push(`bus ${clean(d.busnum, 3)} dev ${clean(d.devnum, 4)} - ${clean(d.sysfs, 16)}`);
    if (d.speed_mbps) meta.push(`${clean(d.speed_mbps, 8)} Mb/s`);
    if (d.bcd_usb) meta.push(`USB ${clean(d.bcd_usb, 6)}`);
    if (d.serial) meta.push(`sn ${clean(d.serial, 28)}`);

    const nodes = [];
    for (const t of d.tty || []) nodes.push(h("span", { class: "fu-tag cool", text: `/dev/${clean(t, 20)}` }));
    for (const b of d.block || []) nodes.push(h("span", { class: "fu-tag rm", text: `/dev/${clean(b, 20)}` }));

    const actions = [];
    if (role === "serial" && (d.tty || []).length) {
      actions.push(h("button", {
        class: "fu-btn cool", type: "button",
        onclick: () => {
          ctx.scratch.port = `/dev/${txt(d.tty[0])}`;
          ctx.goto("console");
        },
      }, "Open console"));
    }
    if (role === "rockchip") {
      actions.push(h("button", {
        class: "fu-btn primary", type: "button",
        onclick: () => ctx.goto("flash"),
      }, iconFor("flash"), "Flash"));
    }
    if ((d.block || []).length) {
      actions.push(h("button", {
        class: "fu-btn ghost", type: "button",
        onclick: () => ctx.goto("image"),
      }, "Write image"));
    }

    return h("div", { class: `fu-dev${fresh ? " hot" : ""}` },
      h("div", { class: `fu-ico r-${role}` }, iconFor(role)),
      h("div", {},
        h("div", { class: "nm", text: clean(d.label, 64) || clean(d.product, 64) || clean(d.id, 12) }),
        h("div", { class: "ln2" }, meta.map((m) => h("span", { text: m }))),
        d.detail ? h("div", { class: "det", text: clean(d.detail, 260) }) : null,
        nodes.length ? h("div", { class: "ln2" }, nodes) : null,
        actions.length ? h("div", { class: "ln2" }, actions) : null),
      h("div", { class: "right" },
        h("span", { class: "fu-tag role", text: clean(d.role, 18) }),
        txt(d.removable) === "removable" ? h("span", { class: "fu-tag rm", text: "removable" }) : null,
        conf ? h("span", { class: `fu-tag ${conf}`, text: `${clean(d.confidence, 10)} conf` }) : null));
  }

  function sync() {
    const st = ctx.state || {};
    const devs = (st.devices || []).slice();
    // Real devices first, root hubs last: the hubs are scaffolding.
    devs.sort((a, b) => (a.role === "hub" ? 1 : 0) - (b.role === "hub" ? 1 : 0));

    list.replaceChildren(...(devs.length
      ? devs.map(deviceRow)
      : [h("div", { class: "fu-empty", text: "nothing enumerated - not even a root hub. That is a backend problem, not an empty bus." })]));

    const counts = st.counts || {};
    roles.replaceChildren(...Object.keys(counts).sort().map((r) =>
      h("span", { class: "fu-tag", text: `${clean(r, 18)} ${txt(counts[r])}` })));

    const warns = [
      ...((st.warnings) || []),
      ...(((st.serial_ports) || {}).warnings || []),
    ];
    warnBox.replaceChildren(...(warns.length
      ? warns.map((w) => h("div", { class: "fu-note warn" },
          h("b", { text: "note " }), h("span", { text: clean(w, 400) })))
      : [h("div", { class: "fu-note" }, h("b", { text: "Bus is quiet. " }),
          "No warnings from detection.")]));

    evBox.replaceChildren(...(ctx.events.length
      ? ctx.events.slice(0, 8).map((e) => h("div", { class: "fu-hit" },
          h("span", { class: "fu-tag", text: hhmmss(e.t) }),
          h("span", { text: clean(e.text, 120) })))
      : [h("div", { class: "fu-empty", text: "no arrivals or removals since this panel opened" })]));
  }

  return { el, sync };
}

/* ==========================================================================
 * VIEW: CONSOLE - serial terminal
 * ======================================================================== */

function buildConsole(ctx) {
  const sel = h("select", { class: "fu-sel", onchange: (e) => { ctx.scratch.port = e.target.value; sync(); } });
  const manual = h("input", {
    class: "fu-inp fu-mono", type: "text", placeholder: "/dev/ttyUSB0",
    oninput: (e) => { ctx.scratch.port = e.target.value.trim(); syncButtons(); },
  });
  const baudSel = h("select", { class: "fu-sel fu-mono", onchange: (e) => {
    ctx.scratch.baud = Number(e.target.value) || DEFAULT_BAUD; sync();
  } });
  const baudNote = h("div", { class: "fu-baudnote" });
  const openBtn = h("button", { class: "fu-btn primary", type: "button", onclick: doOpen },
    iconFor("power"), "Open port");
  const closeBtn = h("button", { class: "fu-btn", type: "button", onclick: doClose }, "Close");
  const breakBtn = h("button", { class: "fu-btn", type: "button", onclick: doBreak }, "Send break");
  const status = h("div", { class: "fu-termbar" });
  const warnBox = h("div", { class: "fu-col" });
  const portInfo = h("div", { class: "fu-col" });

  const term = h("div", { class: "fu-term fu-mono", role: "log", tabindex: "0" });
  const pend = h("span", { class: "l pend" });
  term.append(pend);
  let rendered = 0;
  let showTime = true;

  term.addEventListener("scroll", () => {
    const atBottom = term.scrollTop + term.clientHeight >= term.scrollHeight - 24;
    ctx.scratch.follow = atBottom;
    followBtn.style.display = atBottom ? "none" : "";
  });

  const followBtn = h("button", {
    class: "fu-btn cool", type: "button",
    onclick: () => { ctx.scratch.follow = true; term.scrollTop = term.scrollHeight; followBtn.style.display = "none"; },
  }, "Jump to newest");
  followBtn.style.display = "none";

  const history = [];
  let histIdx = -1;
  const send = h("input", {
    class: "fu-inp fu-mono", type: "text", placeholder: "type a command, Enter to send",
    onkeydown: (e) => {
      if (e.key === "Enter") { doSend(); return; }
      if (e.key === "ArrowUp" && history.length) {
        histIdx = histIdx < 0 ? history.length - 1 : Math.max(0, histIdx - 1);
        send.value = history[histIdx]; e.preventDefault();
      } else if (e.key === "ArrowDown" && history.length) {
        histIdx = histIdx < 0 ? -1 : Math.min(history.length - 1, histIdx + 1);
        send.value = histIdx < 0 ? "" : history[histIdx]; e.preventDefault();
      }
    },
  });
  const nlSel = h("select", { class: "fu-sel", onchange: (e) => { ctx.scratch.newline = e.target.value; } },
    h("option", { value: "\r", text: "CR" }),
    h("option", { value: "\n", text: "LF" }),
    h("option", { value: "\r\n", text: "CRLF" }),
    h("option", { value: "", text: "none" }));

  const el = h("div", { class: "fu-col" },
    h("div", { class: "fu-grid" },
      h("section", { class: "fu-card" },
        h("h2", {}, "Port"),
        h("div", {}, h("label", { class: "fu-lbl", text: "detected adapter" }), sel),
        h("div", {}, h("label", { class: "fu-lbl", text: "or a path, typed" }), manual),
        portInfo,
        h("div", { class: "fu-row" }, openBtn, closeBtn, breakBtn),
        status),
      h("section", { class: "fu-card" },
        h("h2", {}, "Baud"),
        h("div", { class: "fu-baud" }, baudSel, baudNote),
        h("div", { class: "fu-note accent" },
          h("b", { text: "1500000, not 115200." }),
          " The RK3588 debug UART on the Orange Pi 5 boots at 1.5 Mbaud.",
          h("span", { class: "fu-why", text:
            "At 115200 you get silence or garbage and conclude the board is "
            + "dead. A CP2102 cannot reach 1.5 Mbaud at all - use a CH340 or "
            + "an FTDI." })),
        warnBox)),
    h("section", { class: "fu-card" },
      h("h2", {}, "Console",
        h("span", { class: "fu-spacer" }),
        followBtn,
        h("button", { class: "fu-btn ghost", type: "button",
          onclick: () => { showTime = !showTime; rendered = 0; term.replaceChildren(pend); syncTerm(); } }, "Timestamps"),
        h("button", { class: "fu-btn ghost", type: "button",
          onclick: () => { ctx.scratch.term.length = 0; rendered = 0; term.replaceChildren(pend); syncTerm(); } }, "Clear")),
      term,
      h("div", { class: "fu-sendrow" }, send, nlSel,
        h("button", { class: "fu-btn primary", type: "button", onclick: doSend },
          iconFor("send"), "Send"))));

  /* ------------------------------------------------------------ actions */

  function local(kind, text) {
    ctx.scratch.term.push({ kind, t: Date.now() / 1000, text });
    syncTerm();
  }

  async function doOpen() {
    const port = ctx.scratch.port || sel.value || manual.value.trim();
    if (!port) { ctx.say("err", "pick a port, or type one"); return; }
    const baud = Number(ctx.scratch.baud) || DEFAULT_BAUD;
    local("sys", `opening ${port} at ${baud} baud`);
    const res = await ctx.act("serial_open", { port, baud }, "serial_open");
    if (res && res.ok !== false) {
      ctx.scratch.cursor = 0;
      ctx.pumpOn();
      local("sys", `open. ${baud === DEFAULT_BAUD ? "" : "note: this is not the RK3588 default of 1500000."}`);
    } else {
      local("err", txt(res && res.error, "open failed"));
    }
    await ctx.refresh();
  }

  async function doClose() {
    ctx.pumpOff();
    await ctx.act("serial_close", {}, "serial_close");
    local("sys", "closed");
    await ctx.refresh();
  }

  async function doBreak() {
    const res = await ctx.act("serial_break", {}, "serial_break");
    local("sys", txt(res && (res.note || res.error), "break"));
  }

  async function doSend() {
    const data = send.value;
    if (!data) return;
    history.push(data);
    if (history.length > 100) history.shift();
    histIdx = -1;
    send.value = "";
    local("tx", data);
    const res = await ctx.call("serial_write", { data, newline: ctx.scratch.newline })
      .catch((e) => ({ ok: false, error: String((e && e.message) || e) }));
    if (!res || res.ok === false) local("err", txt(res && res.error, "write failed"));
  }

  /* -------------------------------------------------------------- sync */

  function lineEl(l) {
    const kind = l.kind === "tx" ? "tx" : l.kind === "sys" ? "sys" : l.kind === "err" ? "err" : "";
    return h("span", { class: `l ${kind}` },
      showTime ? h("span", { class: "ts", text: `${hhmmss(l.t)} ` }) : null,
      l.kind === "tx" ? h("span", { class: "ts", text: "> " }) : null,
      // Device output is text.  Always.
      document.createTextNode(txt(l.text)));
  }

  function syncTerm() {
    const buf = ctx.scratch.term;
    if (rendered > buf.length) { rendered = 0; term.replaceChildren(pend); }
    for (; rendered < buf.length; rendered += 1) {
      term.insertBefore(lineEl(buf[rendered]), pend);
    }
    const p = txt(ctx.scratch.pending);
    pend.textContent = p;
    pend.style.display = p ? "" : "none";
    if (ctx.scratch.follow) term.scrollTop = term.scrollHeight;
  }

  let portSig = null;
  let baudSig = null;

  function syncButtons() {
    const con = ((ctx.state || {}).console) || {};
    const connected = !!con.connected;
    const havePort = !!(ctx.scratch.port || sel.value || manual.value.trim());
    openBtn.disabled = connected || !havePort;
    closeBtn.disabled = !connected;
    breakBtn.disabled = !connected;
    send.disabled = !connected;
    nlSel.disabled = !connected;
    sel.disabled = connected;
    manual.disabled = connected;
    baudSel.disabled = connected;
  }

  function sync() {
    const st = ctx.state || {};
    const sp = st.serial_ports || {};
    const ports = sp.ports || [];
    const con = st.console || {};

    const sig = ports.map((p) => txt(p.device)).join("|");
    if (sig !== portSig) {
      portSig = sig;
      sel.replaceChildren(...(ports.length
        ? ports.map((p) => h("option", {
            value: `/dev/${txt(p.device)}`,
            text: `/dev/${clean(p.device, 24)} - ${clean(p.chip, 40)}`,
          }))
        : [h("option", { value: "", text: "no USB-serial adapter detected" })]));
      if (ctx.scratch.port) sel.value = ctx.scratch.port;
      else if (ports.length) ctx.scratch.port = sel.value;
    }
    if (ctx.scratch.port && sel.value !== ctx.scratch.port) {
      const match = [...sel.options].some((o) => o.value === ctx.scratch.port);
      if (match) sel.value = ctx.scratch.port;
      else if (manual.value !== ctx.scratch.port) manual.value = ctx.scratch.port;
    }

    const chosen = ports.find((p) => `/dev/${txt(p.device)}` === ctx.scratch.port);
    portInfo.replaceChildren(...(chosen
      ? [h("div", { class: "fu-note" },
          h("b", { text: "Pin it by " }), h("b", { text: clean(chosen.pin_by, 12) }),
          h("span", { class: "fu-why", text: clean(chosen.stable || chosen.by_id || chosen.by_path
            || "no stable link for this adapter", 160) }))]
      : []));

    const choices = sp.baud_choices && sp.baud_choices.length
      ? sp.baud_choices : [DEFAULT_BAUD, 115200];
    const bsig = choices.join(",");
    if (bsig !== baudSig) {
      baudSig = bsig;
      baudSel.replaceChildren(...choices.map((b) => {
        const n = BAUD_NOTES[b];
        return h("option", { value: String(b), text: n ? `${b}  -  ${n}` : String(b) });
      }));
      const want = Number(sp.default_baud) || DEFAULT_BAUD;
      ctx.scratch.baud = Number(ctx.scratch.baud) || want;
      baudSel.value = String(ctx.scratch.baud);
    }
    const b = Number(ctx.scratch.baud);
    baudNote.className = `fu-baudnote${b !== DEFAULT_BAUD ? " hot" : ""}`;
    baudNote.textContent = b === DEFAULT_BAUD
      ? "1500000 - the Orange Pi 5 / RK3588 debug UART default."
      : `${b} - not the RK3588 default. If the board prints nothing, this is why.`;

    warnBox.replaceChildren(...(sp.warnings || []).map((w) =>
      h("div", { class: "fu-note warn" }, h("b", { text: "adapter " }),
        h("span", { text: clean(w, 300) }))));

    // NB: replaceChildren() stringifies a null argument into the text "null".
    // Build the row through h(), which drops empties, then hand over one node.
    status.replaceChildren(h("div", { class: "fu-termbar" },
      h("span", { class: `fu-dot${con.connected ? "" : " cold"}` }),
      h("span", { text: con.connected
        ? `open on ${clean(con.port, 40)} @ ${txt(con.baud)}`
        : "closed" }),
      h("span", { class: "fu-tag", text: `rx ${bytesHuman(con.rx_bytes)}` }),
      h("span", { class: "fu-tag", text: `tx ${bytesHuman(con.tx_bytes)}` }),
      con.error ? h("span", { class: "fu-tag lo", text: clean(con.error, 120) }) : null));

    syncButtons();
    syncTerm();
  }

  return { el, sync };
}

/* ==========================================================================
 * Press-and-hold control.
 *
 * A destructive action behind a click is one slipped finger away from
 * happening.  This one needs the pointer held down for `ms` and fires on
 * release-at-full only; letting go early cancels and resets.
 * ======================================================================== */

function holdButton(caption, ms, onFire) {
  const fill = h("span", { class: "fill" });
  const cap = h("span", { class: "cap", text: caption });
  const btn = h("button", { class: "fu-hold", type: "button", disabled: true }, fill, cap);
  let raf = null;
  let t0 = 0;

  const stop = () => {
    if (raf) cancelAnimationFrame(raf);
    raf = null;
    fill.style.width = "0%";
    cap.textContent = caption;
  };
  const step = () => {
    const p = Math.min(1, (performance.now() - t0) / ms);
    fill.style.width = `${p * 100}%`;
    cap.textContent = p < 1 ? `hold... ${(ms * (1 - p) / 1000).toFixed(1)}s` : "release to commit";
    if (p < 1) raf = requestAnimationFrame(step);
    else raf = null;
  };
  btn.addEventListener("pointerdown", (e) => {
    if (btn.disabled) return;
    btn.setPointerCapture(e.pointerId);
    t0 = performance.now();
    raf = requestAnimationFrame(step);
  });
  const release = () => {
    const done = raf === null && fill.style.width === "100%";
    stop();
    if (done) onFire();
  };
  btn.addEventListener("pointerup", release);
  btn.addEventListener("pointercancel", stop);
  btn.addEventListener("pointerleave", stop);
  return { btn, reset: stop };
}

/* A confirmation you can paste is a click-through with extra steps. */
function typedConfirm(onInput) {
  const inp = h("input", {
    class: "fu-inp fu-mono", type: "text", spellcheck: "false",
    autocomplete: "off", autocapitalize: "off",
    placeholder: "type the line above, exactly",
    oninput: (e) => onInput(e.target.value),
    onpaste: (e) => { e.preventDefault(); onInput(inp.value); },
    ondrop: (e) => e.preventDefault(),
  });
  return inp;
}

/* ==========================================================================
 * VIEW: FLASH - Rockchip maskrom / loader
 * ======================================================================== */

function buildFlash(ctx) {
  const detBox = h("div", { class: "fu-col" });
  const toolBox = h("div", { class: "fu-col" });
  const actBox = h("div", { class: "fu-col" });
  const outBox = h("div", { class: "fu-col" });

  const loader = h("input", {
    class: "fu-inp fu-mono", type: "text",
    placeholder: "/home/aryan/FPMS/loader/rk3588_spl_loader.bin",
    oninput: (e) => { ctx.scratch.loader = e.target.value.trim(); },
  });

  const confirmSlot = h("div", { class: "fu-col" });

  const el = h("div", { class: "fu-grid" },
    h("div", { class: "fu-col" },
      h("section", { class: "fu-card" },
        h("h2", {}, "Maskrom / loader detection",
          h("span", { class: "fu-spacer" }),
          h("button", { class: "fu-btn ghost", type: "button", onclick: doDetect },
            iconFor("refresh"), "Re-detect")),
        detBox),
      h("section", { class: "fu-card" },
        h("h2", {}, "Write a bootloader"),
        h("div", {}, h("label", { class: "fu-lbl", text: "loader .bin on this machine" }), loader),
        actBox,
        confirmSlot),
      h("section", { class: "fu-card" },
        h("h2", {}, "rkdeveloptool output"),
        outBox)),
    h("div", { class: "fu-col" },
      h("section", { class: "fu-card" },
        h("h2", {}, "Tool status"),
        toolBox)));

  async function doDetect() {
    const res = await ctx.act("rk_detect", {}, "rk_detect");
    ctx.scratch.rk = res;
    ctx.paint();
  }

  async function run(action, params, label) {
    const res = await ctx.act(action, params, label || action);
    ctx.scratch.rkOut = { action: label || action, res };
    ctx.paint();
    return res;
  }

  async function beginFlash() {
    const path = ctx.scratch.loader || loader.value.trim();
    if (!path) { ctx.say("err", "give the path to the loader .bin first"); return; }
    // No confirm: the backend answers with the exact string it will demand.
    const res = await ctx.call("rk_flash_bootloader", { loader: path })
      .catch((e) => ({ ok: false, error: String((e && e.message) || e) }));
    if (res && res.needs_confirmation) {
      ctx.scratch.flashConfirm = {
        required: txt(res.required_confirmation),
        loader: txt(res.loader, path),
        target: res.target || {},
        typed: "",
      };
      ctx.say("info", "confirm below to write the loader");
    } else {
      ctx.scratch.flashConfirm = null;
      ctx.scratch.rkOut = { action: "rk_flash_bootloader", res };
      ctx.say(res && res.ok ? "ok" : "err", txt(res && (res.error || "loader written"), "no answer"));
    }
    ctx.paint();
  }

  function toolCard(tool) {
    if (tool.available) {
      return [h("div", { class: "fu-note" },
        h("b", { text: "rkdeveloptool present. " }),
        h("span", { text: clean(tool.path, 120) }))];
    }
    const how = tool.how_to_install || {};
    const out = [
      h("div", { class: "fu-note bad" },
        h("b", { text: "Tool not available. " }),
        h("span", { text: clean(tool.reason, 240) }),
        h("span", { class: "fu-why", text:
          "Detection below still works - it reads sysfs. Only the actions that "
          + "talk to the chip need the tool, and those are disabled rather "
          + "than left to fail with a shell error." })),
    ];
    if (tool.apt_index_empty) {
      out.push(h("div", { class: "fu-note warn" },
        h("b", { text: "apt index is empty here. " }),
        "Without `sudo apt update` first, apt will claim the package does not exist."));
    }
    if (how.package) {
      out.push(h("dl", { class: "fu-kv" },
        h("dt", { text: "package" }), h("dd", { text: clean(how.package, 60) }),
        h("dt", { text: "suite" }), h("dd", { text: clean(how.suite, 80) }),
        h("dt", { text: "version" }), h("dd", { class: "fu-mono", text: clean(how.version, 80) }),
        h("dt", { text: "arch" }), h("dd", { text: clean(how.arch, 60) }),
        h("dt", { text: "deps" }), h("dd", { text: (how.deps_already_installed || []).map((d) => clean(d, 40)).join(", ") })));
    }
    if ((how.steps || []).length) {
      out.push(h("ol", { class: "fu-steps" },
        (how.steps || []).map((s) => h("li", {}, h("code", { text: clean(s, 300) })))));
    }
    if (how.offline_alternative) {
      out.push(h("div", { class: "fu-note" }, h("b", { text: "Offline: " }),
        h("span", { text: clean(how.offline_alternative, 500) })));
    }
    return out;
  }

  function sync() {
    const st = ctx.state || {};
    const tool = st.flash_tool || {};
    const det = ctx.scratch.rk;
    const found = (det && det.devices) || st.rockchip || [];
    const ids = st.expected_ids || {};

    toolBox.replaceChildren(...toolCard(tool));

    const detChildren = [];
    if (found.length) {
      for (const d of found) {
        detChildren.push(h("div", { class: "fu-dev" },
          h("div", { class: "fu-ico r-rockchip" }, iconFor("rockchip")),
          h("div", {},
            h("div", { class: "nm", text: clean(d.label, 64) || "Rockchip device" }),
            h("div", { class: "ln2" },
              h("span", { text: clean(d.id, 12) }),
              h("span", { text: `bus ${clean(d.busnum, 3)} dev ${clean(d.devnum, 4)}` }),
              h("span", { text: `${clean(d.speed_mbps, 8)} Mb/s` })),
            d.detail ? h("div", { class: "det", text: clean(d.detail, 240) }) : null),
          h("div", { class: "right" },
            h("span", { class: "fu-tag hi", text: clean(d.rk_mode || d.role, 16) }))));
      }
    } else {
      detChildren.push(h("div", { class: "fu-note warn" },
        h("b", { text: "No Rockchip board in maskrom or loader mode. " }),
        h("span", { text: clean((det && det.message)
          || "Power the Pi off, hold MASKROM, connect USB-C to this laptop, release.", 300) })));
    }
    detChildren.push(h("dl", { class: "fu-kv" },
      ...Object.keys(ids).flatMap((k) => [
        h("dt", { text: clean(k, 24) }),
        h("dd", { class: "fu-mono", text: clean(ids[k], 24) })])));
    if (det && det.expected_note) {
      detChildren.push(h("div", { class: "fu-note", text: clean(det.expected_note, 400) }));
    }
    detBox.replaceChildren(...detChildren);

    const disabled = !tool.available;
    const why = disabled ? "rkdeveloptool is not installed - see Tool status" : "";
    const mk = (label, fn, cls) => {
      const b = h("button", { class: `fu-btn ${cls || ""}`, type: "button", onclick: fn }, label);
      b.disabled = disabled;
      if (why) b.setAttribute("title", why);
      return b;
    };
    actBox.replaceChildren(
      h("div", { class: "fu-row" },
        mk("List (ld)", () => run("rk_list", {}, "rk_list")),
        mk("Read chip info", () => run("rk_read_info", {}, "rk_read_info"), "cool"),
        mk("Reboot to maskrom", () => run("rk_reboot_maskrom", {}, "rk_reboot_maskrom")),
        mk("Write loader...", beginFlash, "primary")),
      disabled
        ? h("div", { class: "fu-note bad" }, h("b", { text: "Disabled on purpose. " }),
            "These four talk to the chip through rkdeveloptool, which is not "
            + "installed. A button that shells out to a missing binary and "
            + "prints ENOENT is worse than a button that says why.")
        : null);

    const fc = ctx.scratch.flashConfirm;
    if (!fc) { confirmSlot.replaceChildren(); confirmSlot.dataset.req = ""; }
    else if (confirmSlot.dataset.req !== fc.required) {
      confirmSlot.dataset.req = fc.required;
      const match = h("div", { class: "fu-match" });
      const hold = holdButton("Hold to write loader", 1500, async () => {
        const res = await ctx.act("rk_flash_bootloader", {
          loader: fc.loader, confirm: fc.typed,
        }, "rk_flash_bootloader");
        ctx.scratch.rkOut = { action: "rk_flash_bootloader", res };
        ctx.scratch.flashConfirm = null;
        confirmSlot.dataset.req = "";
        ctx.paint();
      });
      const inp = typedConfirm((v) => {
        fc.typed = v;
        const ok = v === fc.required;
        match.className = `fu-match${ok ? " ok" : ""}`;
        match.textContent = ok ? "matches - hold the button to commit"
          : `${v.length}/${fc.required.length} characters, not yet exact`;
        hold.btn.disabled = !ok;
        if (!ok) hold.reset();
      });
      confirmSlot.replaceChildren(h("div", { class: "fu-confirm" },
        h("div", { text: `This writes ${clean(fc.loader, 160)} to ${clean(fc.target.soc, 24)} in maskrom.` }),
        h("div", { class: "fu-req", text: fc.required }),
        inp, match, hold.btn));
    }

    const out = ctx.scratch.rkOut;
    outBox.replaceChildren(out
      ? h("pre", { class: "fu-out", text:
          `${clean(out.action, 40)}\n${deansi(txt(out.res && (out.res.raw || out.res.output
            || out.res.message || out.res.error), "(no output)"))}` })
      : h("div", { class: "fu-empty", text: "nothing run yet" }));
  }

  return { el, sync };
}

/* ==========================================================================
 * VIEW: IMAGE - the destructive path
 *
 * The backend enforces the guard chain; this view's whole job is to make the
 * chain visible and to make committing deliberate:
 *
 *   1. /proc/mounts unreadable -> fail closed
 *   2. whole disk must exist
 *   3. must not hold root
 *   4. must have no mounted partition
 *   5. must be removable
 *   6. confirmation naming the device AND its size, typed exactly
 *
 * Rule 5 alone would let you erase root on this machine: root lives on
 * /dev/sdb2 and /dev/sdb IS a removable USB stick.  That is why the mounted /
 * root check is separate and wins, and why this view prints it.
 * ======================================================================== */

function buildImage(ctx) {
  const disks = h("div", { class: "fu-col" });
  const armSlot = h("div", { class: "fu-col" });
  const noteSlot = h("div", { class: "fu-col" });
  const resultSlot = h("div", { class: "fu-col" });

  const imagePath = h("input", {
    class: "fu-inp fu-mono", type: "text",
    placeholder: "/home/aryan/FPMS/images/orangepi5.img",
    oninput: (e) => { ctx.scratch.imagePath = e.target.value.trim(); },
  });

  const el = h("div", { class: "fu-grid" },
    h("div", { class: "fu-col" },
      h("section", { class: "fu-card" },
        h("h2", {}, "Block devices",
          h("span", { class: "fu-spacer" }),
          h("button", { class: "fu-btn ghost", type: "button", onclick: loadDisks },
            iconFor("refresh"), "Re-read")),
        disks)),
    h("div", { class: "fu-col" },
      h("section", { class: "fu-card" },
        h("h2", {}, "Image"),
        h("div", {}, h("label", { class: "fu-lbl", text: "image file on this machine" }), imagePath),
        armSlot),
      h("section", { class: "fu-card" },
        h("h2", {}, "Why writes get refused"),
        h("div", { class: "fu-note bad" },
          h("b", { text: "Removable is not enough. " }),
          "Root on this ground station is /dev/sdb2 and /dev/sdb is a removable "
          + "USB stick. A 'removable only' rule would happily erase it, so the "
          + "root and mounted checks are separate and take priority.",
          h("span", { class: "fu-why", text:
            "If /proc/mounts cannot be read the backend fails closed and every "
            + "device is refused. That is the correct answer, not a bug." })),
        noteSlot),
      h("section", { class: "fu-card" },
        h("h2", {}, "Last write"),
        resultSlot)));

  async function loadDisks() {
    const res = await ctx.act("block_list", {}, "block_list");
    ctx.scratch.blocks = res;
    // A device set that changed under an armed target invalidates the arming:
    // that is exactly how the wrong disk gets picked.
    const armed = ctx.scratch.armed;
    if (armed) {
      const now = ((res && res.disks) || []).find((d) => d.name === armed.name);
      if (!now || now.required_confirmation !== armed.required || now.blockers.length) {
        ctx.scratch.armed = null;
        ctx.say("err", `${armed.name} changed since it was armed - disarmed. Check it again.`);
      }
    }
    ctx.paint();
  }

  async function armFor(disk) {
    const image = ctx.scratch.imagePath || imagePath.value.trim();
    if (!image) { ctx.say("err", "give the path to the image first"); return; }
    // Dry run: no confirm.  The backend re-runs its whole guard chain and
    // hands back the exact confirmation string it will demand.
    const res = await ctx.call("block_write_image", { device: disk.name, image })
      .catch((e) => ({ ok: false, error: String((e && e.message) || e) }));
    if (res && res.needs_confirmation) {
      ctx.scratch.armed = {
        name: disk.name,
        required: txt(res.required_confirmation, disk.required_confirmation),
        image: txt(res.image, image),
        imageSize: txt(res.image_size),
        willDestroy: txt(res.will_destroy),
        size: txt(disk.size),
        typed: "",
      };
      ctx.say("info", `armed for /dev/${disk.name} - type the confirmation`);
    } else {
      ctx.scratch.armed = null;
      ctx.scratch.lastWrite = res;
      ctx.say("err", txt(res && res.error, "the backend refused this target"));
    }
    ctx.paint();
  }

  function diskCard(d) {
    const armed = ctx.scratch.armed && ctx.scratch.armed.name === d.name;
    const blockers = d.blockers || [];
    const kids = [
      h("div", { class: "dh" },
        h("span", { class: "p fu-mono", text: clean(d.path, 32) }),
        h("span", { class: "sz", text: clean(d.size, 20) }),
        h("span", { class: "md", text: `${clean(d.vendor, 24)} ${clean(d.model, 40)}`.trim() || "no model string" }),
        h("span", { class: "fu-spacer" }),
        h("span", { class: `fu-verdict ${d.writable ? "yes" : "no"}`,
          text: d.writable ? "writable - destructive" : "refused" })),
    ];
    if ((d.partitions || []).length) {
      kids.push(h("div", { class: "fu-parts" }, (d.partitions || []).map((p) =>
        h("span", { class: `fu-part${p.mountpoint ? " mnt" : ""}`,
          text: p.mountpoint
            ? `${clean(p.name, 20)} ${clean(p.size, 12)} -> ${clean(p.mountpoint, 40)}`
            : `${clean(p.name, 20)} ${clean(p.size, 12)}` }))));
    }
    for (const b of blockers) {
      kids.push(h("div", { class: "fu-block" }, h("span", { class: "x", text: "x" }),
        h("span", { text: clean(b, 220) })));
    }
    kids.push(h("div", { class: "fu-row" },
      h("span", { class: "fu-tag", text: d.removable ? "removable" : "fixed" }),
      d.writable
        ? h("button", { class: "fu-btn primary", type: "button", onclick: () => armFor(d) },
            iconFor("warn"), armed ? "Re-check target" : "Arm this disk")
        : h("span", { class: "fu-tag lo", text: "no control offered" })));
    return h("div", { class: `fu-disk${blockers.length ? " blocked" : ""}${armed ? " armed" : ""}` }, kids);
  }

  let armKey = "";

  function syncArm() {
    const a = ctx.scratch.armed;
    if (!a) { armSlot.replaceChildren(); armKey = ""; return; }
    const key = `${a.name}|${a.required}|${a.image}`;
    if (key === armKey) return;
    armKey = key;

    const match = h("div", { class: "fu-match", text: `0/${a.required.length} characters` });
    const hold = holdButton("Hold 2s to erase and write", 2000, async () => {
      const res = await ctx.act("block_write_image", {
        device: a.name, image: a.image, confirm: a.typed,
      }, "block_write_image");
      ctx.scratch.lastWrite = res;
      ctx.scratch.armed = null;
      armKey = "";
      await loadDisks();
    });
    const inp = typedConfirm((v) => {
      a.typed = v;
      const ok = v === a.required;
      match.className = `fu-match${ok ? " ok" : ""}`;
      match.textContent = ok
        ? "exact match - hold the button to commit"
        : `${v.length}/${a.required.length} characters, not yet exact`;
      hold.btn.disabled = !ok;
      if (!ok) hold.reset();
    });

    armSlot.replaceChildren(h("div", { class: "fu-confirm" },
      h("div", {}, h("b", { text: "This destroys " }),
        h("b", { text: clean(a.willDestroy || `everything on /dev/${a.name} (${a.size})`, 240) })),
      h("dl", { class: "fu-kv" },
        h("dt", { text: "image" }), h("dd", { class: "fu-mono", text: clean(a.image, 200) }),
        h("dt", { text: "image size" }), h("dd", { text: clean(a.imageSize, 24) }),
        h("dt", { text: "target" }), h("dd", { class: "fu-mono", text: `/dev/${clean(a.name, 24)} (${clean(a.size, 20)})` })),
      h("div", { class: "fu-lbl", text: "type this exactly - paste is disabled here" }),
      h("div", { class: "fu-req", text: a.required }),
      inp, match,
      h("div", { class: "fu-row" },
        hold.btn,
        h("button", { class: "fu-btn ghost", type: "button",
          onclick: () => { ctx.scratch.armed = null; armKey = ""; ctx.paint(); } }, "Cancel"))));
  }

  function sync() {
    if (ctx.scratch.blocks === null) { ctx.scratch.blocks = undefined; loadDisks(); }
    const res = ctx.scratch.blocks;
    const list = (res && res.disks) || [];

    disks.replaceChildren(...(list.length
      ? list.map(diskCard)
      : [h("div", { class: "fu-empty", text: res && res.ok === false
          ? clean(res.error, 240) : "reading /sys/block..." })]));

    noteSlot.replaceChildren(res && res.note
      ? h("div", { class: "fu-note", text: clean(res.note, 400) })
      : h("div", { class: "fu-empty", text: "" }));

    const w = ctx.scratch.lastWrite;
    resultSlot.replaceChildren(w
      ? h("pre", { class: "fu-out", text: w.ok
          ? `wrote ${txt(w.written)} to ${txt(w.device)}\nfrom ${txt(w.image)}`
          : `refused / failed:\n${txt(w.error)}${(w.blockers || []).length ? `\n- ${(w.blockers || []).map((b) => txt(b)).join("\n- ")}` : ""}` })
      : h("div", { class: "fu-empty", text: "nothing written from this panel" }));

    syncArm();
  }

  return { el, sync };
}

/* ==========================================================================
 * VIEW: FIND PI - mDNS first, ARP second
 * ======================================================================== */

function buildNet(ctx) {
  const mdnsBox = h("div", { class: "fu-col" });
  const arpBox = h("div", { class: "fu-col" });
  const ifBox = h("div", { class: "fu-col" });

  const nameInp = h("input", {
    class: "fu-inp fu-mono", type: "text", placeholder: "fpms-pi.local",
    oninput: (e) => { ctx.scratch.mdnsName = e.target.value.trim(); },
  });
  const macInp = h("input", {
    class: "fu-inp fu-mono", type: "text", placeholder: "40:fd:f3:4c:d2:92",
    oninput: (e) => { ctx.scratch.mac = e.target.value.trim(); },
  });

  const el = h("div", { class: "fu-grid" },
    h("div", { class: "fu-col" },
      h("section", { class: "fu-card" },
        h("h2", {}, "mDNS - ask for the name, not the address"),
        h("div", { class: "fu-note accent" },
          h("b", { text: "The lease moves." }),
          " This Pi has been .183, .203 and .158 in a single day. Resolve the"
          + " name; do not memorise the address.",
          h("span", { class: "fu-why", text:
            "mDNS does not cross the hotspot/router boundary - both ends need "
            + "avahi-daemon and the same L2 segment." })),
        h("div", { class: "fu-row" }, nameInp,
          h("button", { class: "fu-btn primary", type: "button", onclick: doResolve },
            "Resolve")),
        mdnsBox),
      h("section", { class: "fu-card" },
        h("h2", {}, "ARP - find it by MAC"),
        h("div", { class: "fu-row" }, macInp,
          h("button", { class: "fu-btn cool", type: "button",
            onclick: () => doArp(false) }, "Read neighbours"),
          h("button", { class: "fu-btn", type: "button",
            onclick: () => doArp(true) }, "Sweep the /24")),
        h("div", { class: "fu-note", text:
          "Reading the neighbour table is instant and passive. The sweep pings "
          + "every host in each local /24 to populate it - a few seconds, no "
          + "root needed." }),
        arpBox)),
    h("div", { class: "fu-col" },
      h("section", { class: "fu-card" },
        h("h2", {}, "This machine"),
        ifBox)));

  async function doResolve() {
    const custom = ctx.scratch.mdnsName || nameInp.value.trim();
    const names = custom ? [custom] : undefined;
    const res = await ctx.act("net_resolve", names ? { names } : {}, "net_resolve");
    ctx.scratch.netResolve = res;
    ctx.paint();
  }

  async function doArp(sweep) {
    const mac = ctx.scratch.mac || macInp.value.trim();
    const res = await ctx.act("net_arp_scan",
      { ...(mac ? { mac } : {}), ...(sweep ? { sweep: true } : {}) },
      sweep ? "net_arp_scan (sweep)" : "net_arp_scan");
    ctx.scratch.netArp = res;
    ctx.paint();
  }

  function sync() {
    const st = ctx.state || {};
    const net = st.network || {};
    if (!nameInp.value && (net.mdns_names || []).length) {
      nameInp.setAttribute("placeholder", txt(net.mdns_names[0]));
    }
    if (!macInp.value && net.pi_mac) macInp.setAttribute("placeholder", txt(net.pi_mac));

    const r = ctx.scratch.netResolve;
    const rows = [];
    if (r && r.results) {
      for (const one of r.results) {
        rows.push(h("div", { class: `fu-hit${one.resolved ? " found" : ""}` },
          h("span", { class: "fu-tag", text: one.resolved ? "up" : "no answer" }),
          h("span", { class: "fu-mono", text: clean(one.name, 64) }),
          h("span", { class: "fu-spacer" }),
          h("span", { class: "ip", text: (one.addresses || []).map((a) => clean(a, 46)).join("  ") })));
      }
      if (r.hint) rows.push(h("div", { class: "fu-note warn", text: clean(r.hint, 300) }));
      if (r.note) rows.push(h("div", { class: "fu-note", text: clean(r.note, 300) }));
    } else {
      rows.push(h("div", { class: "fu-empty" },
        "not resolved yet. Known names: ",
        (net.mdns_names || []).map((n) => clean(n, 40)).join(", ") || "none configured"));
    }
    mdnsBox.replaceChildren(...rows);

    const a = ctx.scratch.netArp;
    const arows = [];
    if (a) {
      arows.push(h("div", { class: "fu-row" },
        h("span", { class: "fu-tag", text: `target ${clean(a.target_mac, 24)}` }),
        h("span", { class: `fu-tag ${a.found ? "hi" : "lo"}`,
          text: a.found ? "found" : "not in cache" }),
        a.swept ? h("span", { class: "fu-tag cool", text: "swept" }) : null));
      for (const m of a.matches || []) {
        arows.push(h("div", { class: "fu-hit found" },
          h("span", { class: "ip", text: clean(m.ip, 46) }),
          h("span", { class: "fu-mono", text: clean(m.mac, 24) }),
          h("span", { class: "fu-tag", text: clean(m.dev, 20) }),
          h("span", { class: "fu-tag", text: clean(m.state, 20) })));
      }
      if (!a.found) {
        for (const n of (a.neighbours || []).slice(0, 12)) {
          arows.push(h("div", { class: "fu-hit" },
            h("span", { class: "ip", text: clean(n.ip, 46) }),
            h("span", { class: "fu-mono", text: clean(n.mac, 24) }),
            h("span", { class: "fu-tag", text: clean(n.dev, 20) })));
        }
        if (a.hint) arows.push(h("div", { class: "fu-note warn", text: clean(a.hint, 300) }));
      }
    } else {
      arows.push(h("div", { class: "fu-empty", text: "neighbour table not read yet" }));
    }
    arpBox.replaceChildren(...arows);

    ifBox.replaceChildren(
      h("dl", { class: "fu-kv" },
        ...(net.interfaces || []).flatMap((i) => [
          h("dt", { text: clean(i.dev, 24) }),
          h("dd", { class: "fu-mono", text: clean(i.addr, 60) })])),
      h("div", { class: "fu-note" }, h("b", { text: "Hotspot: " }),
        "the robot network is 192.168.137.1 when `fpms hotspot on` is up. "
        + "2.4 GHz only - this card cannot beacon on 5 GHz."));
  }

  return { el, sync };
}

export default { mount, PALETTE };
