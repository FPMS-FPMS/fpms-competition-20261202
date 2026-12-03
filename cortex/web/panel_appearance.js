/*
 * FPMS Cortex - APPEARANCE panel UI (XFCE / xfconf).
 *
 * WHAT THIS PANEL IS HONEST ABOUT
 * -------------------------------
 * 1. THE BACKDROP KEYS LIE ABOUT HOW MANY MONITORS EXIST. xfconf on this
 *    machine lists last-image keys for monitor0, monitor1, monitoreDP-1,
 *    monitorHDMI-1, monitorLVDS-1 and monitorVirtual-1, while xrandr reports
 *    exactly one connected output: eDP-1. Five of those are stale leftovers
 *    and seeded defaults. This UI marks which key belongs to a live output
 *    instead of drawing six monitors that are not there - and still writes
 *    all of them by default, because that is what makes the wallpaper
 *    actually stick regardless of which key xfdesktop is really reading.
 *    /usr/local/bin/fpms-wallpaper works the same way and for the same reason.
 *
 * 2. GTK THEMES AND WINDOW-MANAGER THEMES ARE DIFFERENT LISTS. A GTK theme
 *    needs a gtk-3.0/ directory; an xfwm4 theme needs an xfwm4/ one, and they
 *    legitimately differ here (GTK "Breeze-Dark" with xfwm4 "Breeze", because
 *    Breeze-Dark ships no window decorations). Merging them into one picker
 *    offers themes that silently do nothing.
 *
 * 3. THE ACCENT COLOUR IS CORTEX'S OWN, NOT THE DESKTOP'S. It is written to
 *    ~/.config/fpms-cortex/appearance.json, not to xfconf, and it restyles
 *    this UI live. It does not change GTK, and the UI does not imply it does.
 *
 * CONTRACT
 * --------
 *   mount(rootEl, opts) -> controller
 *   opts.getState() / opts.call(action, params) / opts.subscribe(cb)
 * Defaults bridge to cortex_core: GET /api/state (.panels.appearance) and
 * POST /api/action {panel:"appearance", action, params}. No dependencies.
 */

export const PALETTE = { bg: "#090a16", accent: "#a97bff", cool: "#62a8ff", fg: "#eaeaf8" };

const PANEL = "appearance";

const CSS = `
.fapp {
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
.fapp * { box-sizing: border-box; }
.fapp h1 { font-size: 15px; letter-spacing: .18em; text-transform: uppercase; margin: 0;
           font-weight: 650; }
.fapp h1 span { color: var(--accent); }
.fp-head { display: flex; align-items: baseline; gap: 14px; flex-wrap: wrap; }
.fp-sub { color: var(--dim); font-size: 12px; }

.fp-card { background: var(--panel); border: 1px solid var(--faint); border-radius: 10px;
  padding: 16px; display: flex; flex-direction: column; gap: 13px; }
.fp-card > h2 { margin: 0; font-size: 11px; letter-spacing: .16em; text-transform: uppercase;
  color: var(--dim); font-weight: 620; }

.fp-truth { border-left: 3px solid var(--accent);
  background: color-mix(in srgb, var(--accent) 7%, transparent);
  padding: 11px 14px; border-radius: 0 7px 7px 0; font-size: 12.5px; }
.fp-truth b { color: var(--accent); font-weight: 640; }
.fp-truth .why { display: block; margin-top: 5px; color: var(--dim); }

/* wallpaper grid */
.fp-walls { display: grid; grid-template-columns: repeat(auto-fill, minmax(146px, 1fr));
            gap: 11px; }
.fp-wall { position: relative; border-radius: 9px; overflow: hidden; cursor: pointer;
  border: 2px solid transparent; background: var(--panel2); padding: 0;
  aspect-ratio: 16 / 10; transition: .16s; }
.fp-wall img { width: 100%; height: 100%; object-fit: cover; display: block;
               transition: transform .2s; }
.fp-wall:hover img { transform: scale(1.045); }
.fp-wall.on { border-color: var(--accent); }
.fp-wall .cap { position: absolute; left: 0; right: 0; bottom: 0; padding: 6px 8px;
  font-size: 10.5px; color: var(--fg); text-align: left;
  background: linear-gradient(transparent, rgba(0,0,0,.82)); white-space: nowrap;
  overflow: hidden; text-overflow: ellipsis; }
.fp-wall .now { position: absolute; top: 6px; right: 6px; font-size: 9.5px;
  letter-spacing: .1em; text-transform: uppercase; padding: 2px 6px; border-radius: 999px;
  background: var(--accent); color: #16100a; font-weight: 660; }

.fp-tabs { display: flex; gap: 6px; flex-wrap: wrap; }
.fp-tab { font: inherit; font-size: 11.5px; letter-spacing: .08em; text-transform: uppercase;
  padding: 5px 11px; border-radius: 999px; cursor: pointer; border: 1px solid var(--faint);
  background: var(--panel2); color: var(--dim); }
.fp-tab.on { background: var(--accent); border-color: var(--accent); color: #16100a;
             font-weight: 640; }

/* monitor keys */
.fp-mon { display: flex; align-items: center; gap: 10px; padding: 7px 10px;
  border-radius: 7px; background: var(--panel2); font-size: 12px; }
.fp-mon.stale { opacity: .55; }
.fp-mon .nm { font-weight: 600; min-width: 92px; }
.fp-mon .pv { color: var(--dim); font-family: ui-monospace, monospace; font-size: 11px;
  flex: 1; min-width: 0; overflow: hidden; text-overflow: ellipsis; white-space: nowrap; }

.fp-badge { font-size: 10px; letter-spacing: .11em; text-transform: uppercase;
  padding: 2px 7px; border-radius: 999px; border: 1px solid var(--faint); color: var(--dim); }
.fp-badge.on { background: var(--good); color: #04140b; border-color: transparent;
               font-weight: 660; }
.fp-badge.off { border-color: color-mix(in srgb, var(--warn) 40%, transparent);
                color: var(--warn); }

/* theme pickers */
.fp-opts { display: flex; gap: 7px; flex-wrap: wrap; }
.fp-opt { font: inherit; font-size: 12.5px; padding: 7px 13px; border-radius: 7px;
  cursor: pointer; border: 1px solid var(--faint); background: var(--panel2);
  color: var(--fg); transition: .15s; }
.fp-opt:hover { border-color: color-mix(in srgb, var(--fg) 34%, transparent); }
.fp-opt.on { background: var(--accent); border-color: var(--accent); color: #16100a;
             font-weight: 640; }

.fp-sel { font: inherit; font-size: 13px; padding: 8px 11px; border-radius: 7px;
  border: 1px solid var(--faint); background: var(--bg); color: var(--fg); flex: 1;
  min-width: 0; }
.fp-sel:focus { outline: none; border-color: var(--accent); }
.fp-row { display: flex; gap: 9px; align-items: center; flex-wrap: wrap; }
.fp-lab { font-size: 11px; letter-spacing: .1em; text-transform: uppercase;
  color: var(--dim); min-width: 108px; }

/* accent swatches */
.fp-acc { display: flex; gap: 9px; flex-wrap: wrap; align-items: center; }
.fp-sw { width: 40px; height: 40px; border-radius: 10px; cursor: pointer; padding: 0;
  border: 2px solid transparent; transition: .16s; position: relative; }
.fp-sw:hover { transform: translateY(-2px); }
.fp-sw.on { border-color: var(--fg); }
.fp-sw.on::after { content: "✓"; position: absolute; inset: 0; display: grid;
  place-items: center; color: #090a16; font-weight: 800; font-size: 15px; }
.fp-hex { font: inherit; font-family: ui-monospace, monospace; font-size: 12.5px;
  width: 104px; padding: 8px 10px; border-radius: 7px; border: 1px solid var(--faint);
  background: var(--bg); color: var(--fg); }

.fp-btn { font: inherit; font-size: 12.5px; font-weight: 560; cursor: pointer;
  padding: 8px 15px; border-radius: 7px; border: 1px solid var(--faint);
  background: var(--panel2); color: var(--fg); transition: .15s; }
.fp-btn:hover:not(:disabled) { border-color: color-mix(in srgb, var(--fg) 34%, transparent); }
.fp-btn:disabled { opacity: .4; cursor: not-allowed; }
.fp-btn.pri { background: var(--accent); border-color: var(--accent); color: #16100a;
              font-weight: 660; }

.fp-grid { display: grid; grid-template-columns: minmax(0,1.25fr) minmax(0,1fr); gap: 18px;
           align-items: start; }
@media (max-width: 960px) { .fp-grid { grid-template-columns: 1fr; } }
.fp-empty { color: var(--dim); font-size: 12.5px; font-style: italic; }
.fp-msg { font-size: 12.5px; padding: 9px 12px; border-radius: 7px; }
.fp-msg.ok { background: color-mix(in srgb, var(--good) 13%, transparent); color: var(--good); }
.fp-msg.err { background: color-mix(in srgb, var(--bad) 13%, transparent); color: var(--bad); }
.fp-msg.info { background: var(--panel2); color: var(--dim); }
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

/* Wallpapers are read off disk, so they need a URL the browser can fetch.
 * opts.imageUrl lets the host map an absolute path to whatever route it
 * serves files on; without one, no preview is attempted rather than emitting
 * a broken <img> for every tile. */
const defaultImageUrl = (p) => `/api/file?path=${encodeURIComponent(p)}`;

export function mount(root, opts = {}) {
  const bridge = defaultBridge();
  const getState = opts.getState || bridge.getState;
  const call = opts.call || bridge.call;
  const subscribe = opts.subscribe || bridge.subscribe;
  const imageUrl = opts.imageUrl || defaultImageUrl;
  const canPreview = opts.imageUrl !== undefined || opts.previews === true;

  if (!document.getElementById("fapp-css")) {
    document.head.append(h("style", { id: "fapp-css", text: CSS }));
  }
  const el = h("div", { class: "fapp" });
  root.replaceChildren(el);

  let state = null;
  let msg = null;
  let unsub = null;
  let kindFilter = "wallpaper";
  let onlyLive = false;

  const say = (kind, text) => { msg = { kind, text }; render(); };

  async function act(name, params, label) {
    try {
      const res = await call(name, params || {});
      say("ok", label ? `${label}: done` : "done");
      await refresh();
      return res;
    } catch (err) { say("err", String(err.message || err)); return null; }
  }

  async function refresh() {
    try { state = await getState(); applyAccent(); render(); }
    catch (err) { say("err", `state: ${err.message || err}`); }
  }

  function applyAccent() {
    const hex = ((state || {}).cortex || {}).accent_hex;
    if (hex) el.style.setProperty("--accent", hex);
  }

  function currentWall() {
    const live = (state.backdrops || []).filter((b) => b.live);
    return (live[0] || (state.backdrops || [])[0] || {}).current || null;
  }

  /* -------------------------------------------------------------- render */

  function render() {
    if (!state) {
      setKids(el, h("div", { class: "fp-msg info" }, "reading xfconf..."));
      return;
    }
    setKids(el, 
      h("div", { class: "fp-head" },
        h("h1", {}, "Appearance ", h("span", {}, "//"), " XFCE"),
        h("span", { class: "fp-sub" },
          `${(state.monitors || []).join(", ") || "no X outputs"} · xfconf`)),
      msg ? h("div", { class: `fp-msg ${msg.kind}` }, msg.text) : null,
      (state.notes || []).map((n) => h("div", { class: "fp-truth" }, h("b", {}, "Note. "), n)),
      h("div", { class: "fp-grid" },
        h("div", { style: "display:flex;flex-direction:column;gap:18px;min-width:0" },
          wallpaperCard(), backdropCard()),
        h("div", { style: "display:flex;flex-direction:column;gap:18px;min-width:0" },
          accentCard(), themeCard(), fontCard())));
  }

  function wallpaperCard() {
    const all = state.wallpapers || [];
    const kinds = ["wallpaper", "greeter", "logo"];
    const list = all.filter((w) => w.kind === kindFilter);
    const cur = currentWall();
    return h("div", { class: "fp-card" },
      h("div", { style: "display:flex;align-items:center;gap:10px;flex-wrap:wrap" },
        h("h2", { style: "flex:1" }, `Wallpaper (${list.length})`),
        h("div", { class: "fp-tabs" }, kinds.map((k) =>
          h("button", {
            class: "fp-tab" + (k === kindFilter ? " on" : ""),
            onclick: () => { kindFilter = k; render(); },
          }, `${k} (${all.filter((w) => w.kind === k).length})`)))),
      h("label", { class: "fp-row", style: "font-size:12.5px;color:var(--dim);cursor:pointer" },
        (() => {
          const cb = h("input", { type: "checkbox" });
          cb.checked = onlyLive;
          cb.addEventListener("change", () => { onlyLive = cb.checked; render(); });
          return cb;
        })(),
        onlyLive
          ? "writing the connected output only (eDP-1)"
          : "writing every backdrop key, like fpms-wallpaper does"),
      list.length
        ? h("div", { class: "fp-walls" }, list.map((w) => h("button", {
            class: "fp-wall" + (w.path === cur ? " on" : ""),
            title: w.path,
            onclick: () => act("set_wallpaper",
              { path: w.path, style: 5, only_live: onlyLive }, w.name),
          },
            canPreview
              ? h("img", { src: imageUrl(w.path), alt: w.name, loading: "lazy" })
              : h("div", { style: "width:100%;height:100%;background:var(--panel2)" }),
            w.path === cur ? h("span", { class: "now" }, "current") : null,
            h("span", { class: "cap" }, w.name))))
        : h("div", { class: "fp-empty" }, "no images of this kind found"),
      canPreview ? null : h("div", { class: "fp-sub" },
        "Previews are off: the host passed no imageUrl() mapping, so tiles are "
        + "blank rather than 404ing. Names and paths are still exact."));
  }

  function backdropCard() {
    const bs = state.backdrops || [];
    const sum = state.backdrop_summary || {};
    return h("div", { class: "fp-card" },
      h("h2", {}, `Backdrop keys (${sum.live || 0} live / ${sum.total || 0})`),
      h("div", { class: "fp-truth" },
        h("b", {}, "Most of these monitors do not exist. "),
        `xrandr sees ${(state.monitors || []).join(", ") || "nothing"}; xfconf `
        + `still holds keys for ${(sum.stale_monitors || []).join(", ") || "none"}.`,
        h("span", { class: "why" },
          "They are written anyway, because that is what makes the wallpaper "
          + "stick whichever key xfdesktop is really reading.")),
      bs.map((b) => h("div", { class: "fp-mon" + (b.live ? "" : " stale") },
        h("span", { class: "nm" }, b.monitor),
        h("span", { class: "fp-badge " + (b.live ? "on" : "off") },
          b.live ? "connected" : "stale"),
        h("span", { class: "pv" }, (b.current || "unset").split("/").pop()),
        h("span", { class: "fp-badge" }, `ws${b.workspace}`))),
      h("div", { class: "fp-row" },
        h("button", { class: "fp-btn", onclick: () => act("refresh_desktop", {}, "Reload") },
          "Reload xfdesktop")));
  }

  function accentCard() {
    const cur = (state.cortex || {}).accent_hex;
    const hexIn = h("input", { class: "fp-hex", type: "text", value: cur || "#a97bff",
                               spellcheck: "false" });
    return h("div", { class: "fp-card" },
      h("h2", {}, "Cortex accent"),
      h("div", { class: "fp-truth" },
        h("b", {}, "This restyles Cortex, not the desktop. "),
        "It is stored in ~/.config/fpms-cortex/appearance.json. GTK, xfwm4 and "
        + "the greeter are unaffected - use the theme controls for those."),
      h("div", { class: "fp-acc" },
        (state.accents || []).map((a) => {
          const b = h("button", {
            class: "fp-sw" + (a.hex === cur ? " on" : ""),
            title: `${a.name} ${a.hex}`,
            onclick: () => {
              el.style.setProperty("--accent", a.hex);   // instant, then persist
              act("set_accent", { accent: a.id }, a.name);
            },
          });
          b.style.background = a.hex;
          return b;
        })),
      h("div", { class: "fp-row" },
        hexIn,
        h("button", {
          class: "fp-btn pri",
          onclick: () => act("set_accent", { hex: hexIn.value.trim() }, "Custom accent"),
        }, "Apply hex"),
        h("button", {
          class: "fp-btn", onclick: () => act("reset_accent", {}, "Reset"),
        }, "Reset")));
  }

  function themeCard() {
    const cur = state.current || {};
    const val = (k) => (cur[k] || {}).value;
    const pick = (key, list, nameOf) => h("div", {},
      h("div", { class: "fp-lab", style: "margin-bottom:6px" },
        key.replace(/_/g, " ")),
      h("div", { class: "fp-opts" }, list.map((t) => {
        const n = nameOf(t);
        return h("button", {
          class: "fp-opt" + (n === val(key) ? " on" : ""),
          onclick: () => act("set_theme", { key, value: n }, n),
        }, n);
      })),
      h("div", { class: "fp-sub", style: "margin-top:4px" },
        `${(cur[key] || {}).channel} ${(cur[key] || {}).prop}`));

    return h("div", { class: "fp-card" },
      h("h2", {}, "Theme"),
      pick("gtk_theme", state.gtk_themes || [], (t) => t.name),
      pick("wm_theme", state.wm_themes || [], (t) => t.name),
      pick("icon_theme", state.icon_themes || [], (t) => t.name),
      pick("cursor_theme", state.cursor_themes || [], (t) => t.name));
  }

  function fontCard() {
    const cur = state.current || {};
    const fonts = state.fonts || [];
    const row = (key, label) => {
      const v = (cur[key] || {}).value || "";
      // A font setting is "Family Size"; the family must come from the list
      // and the size is a free number, so they are edited separately.
      const m = /^(.*?)(\s+(\d+(?:\.\d+)?))?$/.exec(v) || [];
      const fam = (m[1] || "").trim();
      const size = m[3] || "10";
      const sel = h("select", { class: "fp-sel" },
        fonts.includes(fam) ? null : h("option", { value: fam, selected: true }, fam || "(unset)"),
        fonts.map((f) => {
          const o = h("option", { value: f }, f);
          if (f === fam) o.selected = true;
          return o;
        }));
      const sz = h("input", { class: "fp-hex", type: "number", min: "6", max: "32",
                              step: "1", value: size });
      const apply = () => act("set_theme",
        { key, value: `${sel.value} ${sz.value}` }, label);
      sel.addEventListener("change", apply);
      sz.addEventListener("change", apply);
      return h("div", { class: "fp-row" },
        h("span", { class: "fp-lab" }, label), sel, sz);
    };
    return h("div", { class: "fp-card" },
      h("h2", {}, `Fonts (${fonts.length} families)`),
      row("font", "Interface"),
      row("mono_font", "Monospace"),
      h("div", { class: "fp-row" },
        h("span", { class: "fp-lab" }, "DPI"),
        h("span", { class: "fp-sub" }, (cur.dpi || {}).value || "-"),
        h("span", { class: "fp-lab" }, "Hinting"),
        h("span", { class: "fp-sub" }, (cur.hinting || {}).value || "-")));
  }

  /* --------------------------------------------------------- lifecycle */

  refresh();
  try { unsub = subscribe((st) => { state = st; applyAccent(); render(); }); }
  catch { unsub = null; }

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
