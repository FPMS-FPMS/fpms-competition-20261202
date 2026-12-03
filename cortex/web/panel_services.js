/*
 * FPMS Cortex - SERVICES panel UI.
 *
 * WHAT THIS PANEL IS HONEST ABOUT
 * -------------------------------
 * 1. THE JOURNAL IS NOT READABLE BY THIS USER. Measured: `journalctl -u
 *    fpms-monitor.service -n 5` as uid 1000 prints nothing and EXITS ZERO,
 *    because the journal files are 0640 root:systemd-journal and this user is
 *    in neither `adm` nor `systemd-journal`. An empty log pane is therefore
 *    ambiguous in the worst direction - it looks like a quiet, healthy
 *    service. This panel puts the fact in a banner at the top, labels the
 *    empty result "not readable" rather than "no entries", and gives the one
 *    command that fixes it. It never renders silence as good news.
 *
 * 2. `active (exited)` IS SUCCESS. Four FPMS units are Type=oneshot with
 *    RemainAfterExit, so they have no processes and are still correctly
 *    active. The state pill says "done" for those, not "stopped", and the row
 *    explains why in words.
 *
 * 3. SKIPPED IS NOT FAILED. fpms-ros-load is enabled, dead, and never ran this
 *    boot because its ConditionPathExists is not satisfied. The row says so
 *    and names the path. (The backend distinguishes a real skip from a unit
 *    that was simply never started, using ConditionTimestamp - without that
 *    the count here read 7 instead of 3.)
 *
 * 4. CONTROLS THAT CANNOT WORK ARE NOT BUTTONS. With cortex-helper absent
 *    every start/stop/restart is a read-only row showing the exact command.
 *    Units off the helper's allowlist never get a button at all, whatever the
 *    helper's state, and the two units on the allowlist that would strand the
 *    operator (NetworkManager, fpms-monitor) require an explicit confirm.
 *
 * COST. state() serves a cached systemctl snapshot plus a live cgroupfs read;
 * the journal and the systemctl refresh are actions, because `systemctl show`
 * for these units costs 73 ms and the whole refresh 167 ms - far more than the
 * panel's tick budget. The PIDs and memory beside each unit ARE live.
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

const PANEL = "services";

const CSS = `
.fsvc {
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
  padding: 22px; display: flex; flex-direction: column; gap: 16px;
  box-sizing: border-box;
}
.fsvc * { box-sizing: border-box; }
.fsvc h1 { font-size: 15px; letter-spacing: .18em; text-transform: uppercase;
           margin: 0; font-weight: 650; }
.fsvc h1 span { color: var(--accent); }
.fs-head { display: flex; align-items: baseline; gap: 14px; flex-wrap: wrap; }
.fs-sub { color: var(--dim); font-size: 12px; }

.fs-tiles { display: flex; gap: 10px; flex-wrap: wrap; }
.fs-tile { background: var(--panel); border: 1px solid var(--faint);
  border-radius: 9px; padding: 10px 15px; min-width: 108px; }
.fs-tile .n { font: 650 24px/1.15 ui-sans-serif, system-ui, sans-serif;
  font-variant-numeric: tabular-nums; }
.fs-tile .l { font-size: 10px; letter-spacing: .13em; text-transform: uppercase;
  color: var(--dim); font-weight: 620; }
.fs-tile.bad .n { color: var(--bad); }
.fs-tile.good .n { color: var(--good); }
.fs-tile.warn .n { color: var(--warn); }

.fs-banner { border-left: 3px solid var(--warn);
  background: color-mix(in srgb, var(--warn) 9%, transparent);
  padding: 12px 15px; border-radius: 0 8px 8px 0; font-size: 12.5px; }
.fs-banner.accent { border-left-color: var(--accent);
  background: color-mix(in srgb, var(--accent) 8%, transparent); }
.fs-banner b { color: var(--warn); }
.fs-banner.accent b { color: var(--accent); }
.fs-cmd { display: block; font-family: ui-monospace, "DejaVu Sans Mono", monospace;
  font-size: 11px; color: var(--cool); background: var(--panel2);
  border: 1px solid var(--faint); border-radius: 6px; padding: 7px 10px;
  margin-top: 7px; word-break: break-all; }

.fs-msg { border-radius: 7px; padding: 10px 13px; font-size: 12.5px;
  border: 1px solid var(--faint); background: var(--panel2); }
.fs-msg.ok { border-color: color-mix(in srgb, var(--good) 45%, transparent); }
.fs-msg.err { border-color: color-mix(in srgb, var(--bad) 55%, transparent);
  color: color-mix(in srgb, var(--bad) 82%, var(--fg)); }

.fs-unit { background: var(--panel); border: 1px solid var(--faint);
  border-radius: 10px; padding: 13px 15px; display: flex;
  flex-direction: column; gap: 9px; }
.fs-unit.failed { border-color: color-mix(in srgb, var(--bad) 55%, transparent); }
.fs-unit.timer { border-style: dashed; }
.fs-top { display: flex; align-items: center; gap: 10px; flex-wrap: wrap; }
.fs-name { font-family: ui-monospace, "DejaVu Sans Mono", monospace;
  font-size: 13px; font-weight: 600; }
.fs-desc { color: var(--dim); font-size: 12px; flex: 1; min-width: 140px; }

.fs-pill { font-size: 9.5px; letter-spacing: .1em; text-transform: uppercase;
  padding: 3px 8px; border-radius: 20px; font-weight: 660; white-space: nowrap;
  border: 1px solid var(--faint); color: var(--dim); }
.fs-pill.run { border-color: color-mix(in srgb, var(--good) 55%, transparent);
  color: var(--good); }
.fs-pill.done { border-color: color-mix(in srgb, var(--cool) 55%, transparent);
  color: var(--cool); }
.fs-pill.fail { border-color: var(--bad); color: var(--bad); }
.fs-pill.skip { border-color: color-mix(in srgb, var(--warn) 55%, transparent);
  color: var(--warn); }
.fs-pill.gone { border-style: dashed; }

.fs-meta { display: flex; gap: 16px; flex-wrap: wrap; font-size: 11.5px;
  color: var(--dim); font-variant-numeric: tabular-nums; }
.fs-meta b { color: var(--fg); font-weight: 600; }
.fs-why { font-size: 12px; color: var(--dim); }
.fs-why em { color: var(--fg); font-style: normal; }

.fs-btns { display: flex; gap: 7px; flex-wrap: wrap; align-items: center; }
.fs-btn { appearance: none; border: 1px solid var(--faint);
  background: var(--panel2); color: var(--fg); border-radius: 7px;
  padding: 6px 12px; font: inherit; font-size: 11.5px; cursor: pointer; }
.fs-btn:hover:not(:disabled) { border-color: var(--accent); }
.fs-btn:disabled { opacity: .42; cursor: not-allowed; }
.fs-btn.primary { border-color: var(--accent); color: var(--accent); }
.fs-btn.danger { border-color: color-mix(in srgb, var(--bad) 55%, transparent);
  color: color-mix(in srgb, var(--bad) 85%, var(--fg)); }
.fs-btn.tiny { padding: 4px 9px; font-size: 11px; }

.fs-log { background: #05080b; border: 1px solid var(--faint);
  border-radius: 7px; padding: 10px 12px; font: 11px/1.55 ui-monospace,
  "DejaVu Sans Mono", monospace; color: color-mix(in srgb, var(--fg) 80%, transparent);
  max-height: 210px; overflow: auto; white-space: pre-wrap; word-break: break-word; }
.fs-log .none { color: var(--warn); }

.fs-note { font-size: 11.5px; color: var(--dim); line-height: 1.55; }
.fs-note code { font-family: ui-monospace, "DejaVu Sans Mono", monospace;
  font-size: 11px; color: var(--cool); }
.fs-sec { font-size: 10px; letter-spacing: .16em; text-transform: uppercase;
  color: var(--dim); font-weight: 650; margin-top: 4px; }
.fs-list { display: flex; flex-direction: column; gap: 10px; }
.fs-spin { display: inline-block; width: 9px; height: 9px; margin-right: 7px;
  border: 2px solid var(--faint); border-top-color: var(--accent);
  border-radius: 50%; animation: fs-spin .8s linear infinite; }
@keyframes fs-spin { to { transform: rotate(360deg); } }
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

/* replaceChildren() takes Nodes and strings - NOT arrays and NOT null. A
 * .map() result stringifies to "[object HTMLDivElement]" and null renders as
 * the word "null", both silently. Everything goes through here. */
function setKids(el, ...kids) {
  const flat = [];
  for (const k of kids.flat(Infinity)) {
    if (k === null || k === undefined || k === false || k === "") continue;
    flat.push(k.nodeType ? k : document.createTextNode(String(k)));
  }
  el.replaceChildren(...flat);
  return el;
}

/* systemd timestamps are "Mon 2026-08-31 16:40:34 EDT". Shortened for a row,
 * kept verbatim in the title so the full value is one hover away. */
function shortTime(ts) {
  if (!ts) return null;
  const m = /(\d{4}-\d{2}-\d{2}) (\d{2}:\d{2}:\d{2})/.exec(ts);
  return m ? `${m[1]} ${m[2]}` : ts;
}

function statePill(u) {
  if (u.load_state === "not-found") return { cls: "gone", text: "not installed" };
  if (u.active_state === "failed") return { cls: "fail", text: "failed" };
  if (u.skipped) return { cls: "skip", text: "skipped" };
  if (u.active_state === "active" && u.sub_state === "exited") {
    return { cls: "done", text: "done" };
  }
  if (u.active_state === "active" && u.sub_state === "waiting") {
    return { cls: "done", text: "waiting" };
  }
  if (u.active_state === "active") return { cls: "run", text: "running" };
  if (u.active_state === "activating") return { cls: "run", text: "starting" };
  return { cls: "", text: u.active_state || "unknown" };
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
      // Unwrap BOTH: the outer ok belongs to the dispatch, the refusal is
      // inside result. A panel that checks only the outer one renders every
      // refusal as a success.
      if (!r.ok || body.ok === false) throw new Error(body.error || `HTTP ${r.status}`);
      const res = body.result === undefined ? body : body.result;
      if (res && res.ok === false) {
        const e = new Error(res.error || "action failed");
        e.result = res;                 // refusals carry the fix; keep it
        throw e;
      }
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

  /* The shell mounts panels as mount(root, cortex) whose call is
   * call(panel, action, params); this panel's own bridge is call(action,
   * params). Arity cannot distinguish them - both declare 2+ - so the shell
   * is identified by what only the shell has: an on() fan-out and a state
   * snapshot. Binding the wrong one dispatches every action to a panel named
   * after the action and fails identically every time. */
  const isShell = typeof opts.call === "function"
    && typeof opts.on === "function" && "state" in opts;

  const call = isShell
    ? async (action, params) => {
      const body = await opts.call(PANEL, action, params || {});
      if (!body || body.ok === false) throw new Error((body && body.error) || "action failed");
      const res = body.result === undefined ? body : body.result;
      if (res && res.ok === false) {
        const e = new Error(res.error || "action failed");
        e.result = res;
        throw e;
      }
      return res;
    }
    : (opts.call || bridge.call);

  const getState = opts.getState
    || (isShell ? async () => (((opts.state || {}).panels) || {})[PANEL] : bridge.getState);
  const subscribe = opts.subscribe || (isShell ? null : bridge.subscribe);

  if (!document.getElementById("fsvc-css")) {
    document.head.append(h("style", { id: "fsvc-css", text: CSS }));
  }

  const el = h("div", { class: "fsvc" });
  root.replaceChildren(el);

  let state = null;
  let msg = null;                 // {kind, text, cmd}
  let busy = null;                // unit currently being acted on
  let open = new Set();           // units whose detail is expanded
  const logs = new Map();         // unit -> journal action result
  let unsub = null;
  let poll = null;

  const say = (kind, text, cmd) => { msg = { kind, text, cmd }; render(); };

  async function refresh() {
    try {
      const st = await getState();
      if (st) { state = st; render(); }
    } catch (err) {
      say("err", `state: ${(err && err.message) || err}`);
    }
  }

  /* The backend's unit snapshot is a cache refreshed only by this action, so
   * the panel drives it. Every 6 s while mounted: 167 ms of systemctl on a
   * page nobody else is looking at is a fair trade for a unit list that is
   * not four minutes stale, and it stops the moment destroy() runs. */
  async function pullUnits(loud) {
    try {
      await call("refresh", {});
      await refresh();
      if (loud) say("ok", "unit states re-read from systemd.");
    } catch (err) {
      if (loud) say("err", String((err && err.message) || err));
    }
  }

  async function act(unit, actName) {
    busy = unit;
    render();
    try {
      const res = await call("control", { unit, act: actName });
      busy = null;
      say("ok", res.detail || `${actName} ${unit}: done`);
      await refresh();
    } catch (err) {
      busy = null;
      const r = (err && err.result) || {};
      say("err", String((err && err.message) || err),
        r.command || null);
      render();
    }
  }

  async function loadJournal(unit, lines) {
    busy = unit;
    render();
    try {
      const res = await call("journal", { unit, lines: lines || 12 });
      logs.set(unit, res);
    } catch (err) {
      // A refusal carries the reason and the fix; keeping the whole result is
      // what lets the log pane say "not readable" instead of showing nothing.
      logs.set(unit, (err && err.result) || {
        ok: false, error: String((err && err.message) || err), lines: [],
      });
    }
    busy = null;
    render();
  }

  /* -------------------------------------------------------------- render */

  function render() {
    if (!state) {
      setKids(el, h("div", { class: "fs-msg" },
        h("span", { class: "fs-spin" }), "reading systemd..."));
      return;
    }
    const units = Array.isArray(state.units) ? state.units : [];
    const counts = state.counts || {};
    const j = state.journal || {};
    const helper = state.helper || {};
    const cache = state.cache || {};

    const services = units.filter((u) => u.kind !== "timer");
    const timers = units.filter((u) => u.kind === "timer");

    setKids(el,
      h("div", { class: "fs-head" },
        h("h1", {}, "Services ", h("span", {}, "//"), " systemd"),
        h("span", { class: "fs-sub" },
          cache.age_s === null || cache.age_s === undefined
            ? "never read"
            : `read ${Number(cache.age_s).toFixed(1)} s ago in ${cache.refresh_ms ?? "?"} ms`,
          cache.stale ? " - stale" : "")),

      h("div", { class: "fs-tiles" },
        tile(counts.total, "units", ""),
        tile(counts.active, "active", "good"),
        tile(counts.failed, "failed", counts.failed ? "bad" : ""),
        tile(counts.skipped, "skipped", counts.skipped ? "warn" : "")),

      journalBanner(j),
      helper.present ? null : helperBanner(helper),
      cache.error ? h("div", { class: "fs-msg err" }, `systemctl: ${cache.error}`) : null,
      msg ? h("div", { class: `fs-msg ${msg.kind}` }, msg.text,
        msg.cmd ? h("code", { class: "fs-cmd" }, msg.cmd) : null) : null,

      h("div", { class: "fs-btns" },
        h("button", {
          class: "fs-btn primary", disabled: !!busy,
          onclick: () => pullUnits(true),
        }, "Re-read from systemd"),
        h("button", {
          class: "fs-btn", disabled: !!busy,
          onclick: async () => {
            try {
              const r = await call("failed", {});
              say(r.count ? "err" : "ok", r.detail
                + (r.count ? " " + r.failed.map((f) => f.unit).join(", ") : ""));
            } catch (e) { say("err", String(e.message || e)); }
          },
        }, "Scan the whole machine for failed units")),

      h("div", { class: "fs-sec" }, `Services (${services.length})`),
      h("div", { class: "fs-list" }, services.map((u) => unitCard(u, helper))),

      timers.length ? h("div", { class: "fs-sec" }, `Timers (${timers.length})`) : null,
      timers.length
        ? h("div", { class: "fs-list" }, timers.map((u) => unitCard(u, helper)))
        : null,

      h("div", { class: "fs-note" }, cache.note || "",
        (state.notes || []).map((n) => h("div", {}, "- ", n))));
  }

  function tile(n, label, cls) {
    return h("div", { class: `fs-tile ${cls || ""}` },
      h("div", { class: "n" }, n === null || n === undefined ? "-" : String(n)),
      h("div", { class: "l" }, label));
  }

  function journalBanner(j) {
    if (j.can_read_system) {
      return h("div", { class: "fs-banner accent" },
        h("b", {}, "Journal readable. "),
        `This user is in ${(j.granting_group || []).join(", ")}, so the log `
        + "panes below show real entries and an empty one really means the "
        + "unit logged nothing.");
    }
    return h("div", { class: "fs-banner" },
      h("b", {}, "The system journal is not readable by this user. "),
      j.why || "",
      h("br", {}),
      `Groups: ${(j.groups || []).join(", ") || "unknown"}. `
      + "Until that changes, every log pane below will be empty and will say "
      + "so explicitly rather than looking like a quiet service.",
      j.fix ? h("code", { class: "fs-cmd" }, j.fix) : null,
      j.workaround ? h("code", { class: "fs-cmd" }, j.workaround) : null);
  }

  function helperBanner(helper) {
    return h("div", { class: "fs-banner" },
      h("b", {}, "cortex-helper is not running. "),
      helper.note || "",
      h("code", { class: "fs-cmd" },
        "sudo bash ~/fpms-dev/cortex/install-cortex.sh --with-helper"));
  }

  /* ------------------------------------------------------------ one unit */

  function unitCard(u, helper) {
    const pill = statePill(u);
    const live = u.live || {};
    const isOpen = open.has(u.unit);
    const cls = "fs-unit"
      + (u.active_state === "failed" ? " failed" : "")
      + (u.kind === "timer" ? " timer" : "");

    return h("div", { class: cls },
      h("div", { class: "fs-top" },
        h("span", { class: "fs-name" }, u.unit),
        h("span", { class: `fs-pill ${pill.cls}` }, pill.text),
        u.enabled ? h("span", { class: "fs-pill", title: u.enable_meaning || "" },
          u.enabled) : null,
        h("span", { class: "fs-desc" }, u.description || "")),

      h("div", { class: "fs-meta" },
        u.type ? h("span", {}, "type ", h("b", {}, u.type)) : null,
        // A restart count for a unit that does not exist is noise, not data.
        u.load_state !== "not-found"
          && u.restarts !== null && u.restarts !== undefined
          ? h("span", { title: "systemd restart count for this unit" },
            "restarts ", h("b", { style: u.restarts ? "color:var(--warn)" : "" },
              String(u.restarts))) : null,
        u.started_at ? h("span", { title: u.started_at }, "started ",
          h("b", {}, shortTime(u.started_at))) : null,
        u.last_trigger ? h("span", { title: u.last_trigger }, "last fired ",
          h("b", {}, shortTime(u.last_trigger))) : null,
        u.next_elapse ? h("span", {}, "next in ", h("b", {}, u.next_elapse)) : null,
        live.cgroup ? h("span", {}, h("b", {}, String(live.pids)), " pid",
          live.pids === 1 ? "" : "s") : null,
        live.memory_mb !== null && live.memory_mb !== undefined
          ? h("span", {}, h("b", {}, `${live.memory_mb} MB`)) : null,
        live.cpu_s !== null && live.cpu_s !== undefined
          ? h("span", {}, h("b", {}, `${live.cpu_s} s`), " cpu") : null),

      h("div", { class: "fs-why" }, h("em", {}, u.meaning || ""),
        u.enable_meaning ? ` ${u.enabled}: ${u.enable_meaning}` : ""),

      Array.isArray(u.condition_detail) && u.condition_detail.length
        ? h("div", { class: "fs-note" },
          u.condition_detail.map((c) => h("code", { class: "fs-cmd" }, c)))
        : null,

      controls(u, helper),

      isOpen ? logPane(u) : null);
  }

  function controls(u, helper) {
    const acts = ["start", "restart", "stop"];
    const present = !!helper.present;
    /* A unit systemd has no file for cannot be started by anyone, helper or
     * not - offering start/stop/restart for it is a control that can never
     * work. fpms-cortex-helper.service is exactly that here: it is on the
     * helper's allowlist AND LoadState=not-found, because the helper was
     * never installed. */
    const installed = u.load_state !== "not-found";
    const allowed = !!u.controllable && installed;
    const cmds = u.manual_commands || {};

    if (!installed) {
      return h("div", { class: "fs-note" },
        "systemd has no unit file for this, so there is nothing to start. ",
        u.unit === "fpms-cortex-helper.service"
          ? "Installing it is what turns every privileged control in the Cortex "
            + "from read-only into live." : "",
        h("code", { class: "fs-cmd" },
          u.unit === "fpms-cortex-helper.service"
            ? "sudo bash ~/fpms-dev/cortex/install-cortex.sh --with-helper"
            : `systemctl status ${u.unit}`));
    }

    return h("div", { class: "fs-btns" },
      allowed
        ? acts.map((a) => h("button", {
          class: "fs-btn" + (a === "stop" ? " danger" : ""),
          disabled: !present || busy === u.unit,
          title: present
            ? (u.stop_warning && a === "stop" ? u.stop_warning
              : `cortex-helper systemd.unit ${a} ${u.unit}`)
            : "cortex-helper is not running - use the command below",
          onclick: () => act(u.unit, a),
        }, busy === u.unit ? "..." : a))
        /* NOT a disabled button: a unit off the allowlist can never be driven
         * from here whatever the helper does, so it gets the command instead
         * of a control that implies it might one day work. */
        : h("span", { class: "fs-note" },
          "not on the helper's allowlist - run it by hand: ",
          h("code", {}, cmds.restart || `sudo systemctl restart ${u.unit}`)),

      h("button", {
        class: "fs-btn tiny", disabled: busy === u.unit,
        onclick: () => {
          if (open.has(u.unit)) { open.delete(u.unit); render(); return; }
          open.add(u.unit);
          if (!logs.has(u.unit)) loadJournal(u.unit, 12); else render();
        },
      }, open.has(u.unit) ? "hide log" : "log"),

      !present && allowed
        ? h("span", { class: "fs-note" }, h("code", {}, cmds.restart || "")) : null,
      u.stop_warning
        ? h("span", { class: "fs-note", title: u.stop_warning }, "stop is guarded")
        : null);
  }

  function logPane(u) {
    const r = logs.get(u.unit);
    if (!r) {
      return h("div", { class: "fs-log" },
        h("span", { class: "fs-spin" }), "reading journal...");
    }
    const lines = Array.isArray(r.lines) ? r.lines : [];
    if (lines.length) {
      return h("div", {},
        h("div", { class: "fs-log" }, lines.join("\n")),
        h("div", { class: "fs-btns" },
          [12, 50, 200].map((n) => h("button", {
            class: "fs-btn tiny", disabled: busy === u.unit,
            onclick: () => loadJournal(u.unit, n),
          }, `${n} lines`)),
          h("span", { class: "fs-note" }, r.detail || "")));
    }
    /* EMPTY IS NOT SILENCE. The backend distinguishes "the journal is not
     * readable by this user" from "this unit really logged nothing", and this
     * pane must never collapse the two - an unreadable journal that looks
     * empty is how a broken service reads as a healthy one. */
    return h("div", {},
      h("div", { class: "fs-log" },
        h("span", { class: "none" },
          r.readable === false
            ? `no lines, and NOT because the unit was quiet: ${r.error || ""}`
            : (r.detail || r.error || "no entries."))),
      r.fix ? h("code", { class: "fs-cmd" }, r.fix) : null,
      r.command ? h("code", { class: "fs-cmd" }, r.command) : null);
  }

  /* --------------------------------------------------------- lifecycle */

  refresh();
  pullUnits(false);
  poll = setInterval(() => pullUnits(false), 6000);

  if (isShell && typeof opts.on === "function") {
    opts.on("state", (snap) => {
      const st = ((snap || {}).panels || {})[PANEL];
      if (st) { state = st; render(); }
    });
  } else if (subscribe) {
    try { unsub = subscribe((st) => { state = st; render(); }); } catch { unsub = null; }
  }

  return {
    update(snap) {
      const st = ((snap || {}).panels || {})[PANEL]
        || (snap && Array.isArray(snap.units) ? snap : null);
      if (st) { state = st; render(); }
    },
    refresh,
    get state() { return state; },
    destroy() {
      if (poll !== null) { clearInterval(poll); poll = null; }
      if (typeof unsub === "function") { try { unsub(); } catch {} }
      root.replaceChildren();
    },
  };
}

export default { mount, PALETTE };
