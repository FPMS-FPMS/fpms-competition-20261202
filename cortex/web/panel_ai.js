/*
 * Assistant panel - what is wrong, why we know, and the way to ask.
 *
 * This is the panel for the moment when something is broken and the operator
 * does not yet know what. It shows fpms-monitor's structured findings, the
 * evidence behind each one, the offline knowledge base, and a way to start the
 * assistant already pointed at this machine.
 *
 * THE RULE THAT SHAPES THIS WHOLE PANEL
 * -------------------------------------
 * A finding is never shown without its citation. Every one of them was written
 * after a specific failure on this hardware, and the note is what makes the fix
 * worth following instead of guessing. "why we know" opens the note itself,
 * from disk, with no network - which is the only way it works at a venue on an
 * isolated hotspot.
 *
 * AND THE SECOND RULE: STALE IS NOT HEALTHY
 * -----------------------------------------
 * If fpms-monitor stops, status.json stops changing but keeps existing. Drawing
 * it as live is how a panel reports a healthy machine that is on fire, so the
 * age of the snapshot is on screen and a stale one is called stale.
 */

const PALETTE = {
  bg: '#090a16', line: '#2c2a52', orange: '#a97bff', cyan: '#62a8ff',
  text: '#eaeaf8', muted: '#8d8cba', ok: '#4fe8b4', warn: '#ffcf5c', bad: '#ff5c8a',
};

const SEV = { critical: PALETTE.bad, warning: PALETTE.warn, info: PALETTE.cyan };

const el = (tag, cls, txt) => {
  const n = document.createElement(tag);
  if (cls) n.className = cls;
  if (txt != null) n.textContent = txt;      // textContent, never innerHTML
  return n;
};

/* replaceChildren() takes Nodes and strings, NOT arrays and NOT null: a .map()
 * result stringifies to "[object HTMLDivElement]" and null renders as the word
 * "null", both silently. Every panel in this project goes through one helper. */
const setKids = (node, kids) => {
  const list = (Array.isArray(kids) ? kids : [kids]).filter(Boolean);
  node.replaceChildren(...list);
};

const ago = (s) => {
  if (s == null) return '--';
  if (s < 90) return Math.round(s) + ' s ago';
  if (s < 5400) return Math.round(s / 60) + ' min ago';
  return Math.round(s / 3600) + ' h ago';
};

export function mount(root, api) {
  const style = el('style');
  style.textContent = `
    .ai-head{display:flex;align-items:baseline;gap:10px;flex-wrap:wrap}
    .sev{font-size:9px;letter-spacing:.1em;text-transform:uppercase;
         border-radius:4px;padding:1px 7px;border:1px solid currentColor}
    .find{display:flex;flex-direction:column;gap:6px;padding:11px 0;
          border-top:1px solid ${PALETTE.line}}
    .find:first-of-type{border-top:0}
    .find h3{margin:0;font-size:14px;font-weight:600}
    .fix{font-family:ui-monospace,monospace;font-size:11.5px;color:${PALETTE.ok};
         background:#110f24;border:1px solid ${PALETTE.line};border-radius:5px;
         padding:6px 9px;overflow-x:auto;white-space:pre-wrap;word-break:break-word}
    .cite{display:flex;align-items:center;gap:8px;font-size:11px;color:${PALETTE.muted}}
    .hstrip{display:grid;grid-template-columns:repeat(auto-fill,minmax(150px,1fr));gap:10px}
    .hcell{border:1px solid ${PALETTE.line};border-radius:6px;padding:8px 10px}
    .hcell b{display:block;font-size:9px;letter-spacing:.1em;text-transform:uppercase;
             color:${PALETTE.muted};font-weight:600;margin-bottom:3px}
    .hval{font-size:15px;font-variant-numeric:tabular-nums}
    .srch{display:flex;gap:8px;margin:8px 0}
    .srch input{flex:1;background:#110f24;border:1px solid ${PALETTE.line};border-radius:6px;
                color:${PALETTE.text};font:inherit;font-size:12px;padding:6px 10px}
    .hit{display:flex;gap:9px;align-items:baseline;padding:5px 0;cursor:pointer;
         border-bottom:1px solid ${PALETTE.line}}
    .hit:hover .hitname{color:${PALETTE.orange}}
    .hitname{font-size:12px}
    .notebox{white-space:pre-wrap;font-family:ui-monospace,monospace;font-size:11px;
             line-height:1.5;max-height:420px;overflow:auto;background:#110f24;
             border:1px solid ${PALETTE.line};border-radius:6px;padding:10px;margin-top:8px}
    .ev{display:grid;grid-template-columns:64px 74px 1fr;gap:9px;font-size:11.5px;
        padding:4px 0;border-top:1px solid ${PALETTE.line}}
    .msg{font-size:11.5px;margin-top:8px}
    .msg.err{color:${PALETTE.bad}} .msg.ok{color:${PALETTE.ok}}
    .msg.info{color:${PALETTE.muted}}
    .row{display:flex;gap:8px;flex-wrap:wrap;align-items:center}

    /* ---- the plan: what to do, ranked, with the button that does it ---- */
    .plan{display:flex;flex-direction:column;gap:9px}
    .step{display:grid;grid-template-columns:26px 1fr auto;gap:11px;align-items:start;
          border:1px solid ${PALETTE.line};border-left-width:2px;border-radius:0 7px 7px 0;
          padding:10px 12px;background:rgba(98,168,255,.03)}
    .step.critical{border-left-color:${PALETTE.bad};background:rgba(255,92,138,.05)}
    .step.warning {border-left-color:${PALETTE.warn};background:rgba(255,207,92,.05)}
    .step.info    {border-left-color:${PALETTE.cyan}}
    .step .rank{font-variant-numeric:tabular-nums;font-size:17px;color:${PALETTE.muted};
                text-align:right;line-height:1.25}
    .step h3{margin:0 0 3px;font-size:13.5px;font-weight:600}
    .step p{margin:0;font-size:11.5px;color:${PALETTE.muted};line-height:1.5}
    .step .act{display:flex;flex-direction:column;gap:5px;align-items:stretch}
    .allgood{display:flex;gap:10px;align-items:center;font-size:12.5px;color:${PALETTE.ok}}
    .allgood b{font-size:16px}

    /* ---- trends: the number is fine NOW ------------------------------- */
    .trend{display:grid;grid-template-columns:1fr auto;gap:10px;align-items:baseline;
           font-size:12px;padding:6px 0;border-top:1px solid ${PALETTE.line}}
    .trend:first-child{border-top:0}
    .trend .eta{font-variant-numeric:tabular-nums;color:${PALETTE.warn}}
    .trend .eta.far{color:${PALETTE.muted}}

    /* ---- chat --------------------------------------------------------- */
    .chat{display:flex;flex-direction:column;gap:9px}
    .log{display:flex;flex-direction:column;gap:9px;max-height:380px;overflow:auto}
    .turn{display:flex;flex-direction:column;gap:4px}
    .turn .q{font-size:12.5px;color:${PALETTE.text}}
    .turn .q::before{content:'> ';color:${PALETTE.orange}}
    .turn .a{font-size:12px;line-height:1.55;white-space:pre-wrap;color:${PALETTE.muted};
             border-left:2px solid ${PALETTE.line};padding-left:10px}
    .turn.miss .a{border-left-color:${PALETTE.warn}}
    .turn .meta{display:flex;gap:8px;align-items:center;flex-wrap:wrap;font-size:10px;
                color:${PALETTE.muted};padding-left:12px}
    .turn .meta .src{color:${PALETTE.cyan};cursor:pointer}
    .turn .meta .src:hover{color:${PALETTE.orange}}
    .tier{font-size:9px;letter-spacing:.08em;text-transform:uppercase;
          border:1px solid currentColor;border-radius:3px;padding:0 5px}
    .thinking{color:${PALETTE.cyan};font-size:11.5px}
    .thinking::after{content:'';animation:aidots 1.1s steps(4,end) infinite}
    @keyframes aidots{0%{content:''}25%{content:'.'}50%{content:'..'}75%{content:'...'}}
    @media (prefers-reduced-motion:reduce){.thinking::after{content:'...';animation:none}}
  `;
  root.appendChild(style);

  let msg = null;                 // {kind, text} - shown inline, never alert()

  /* api.call resolves to the ENVELOPE {ok, panel, action, result}. The
   * transport succeeding says nothing about the action succeeding: the panel
   * reports its own ok/error inside `result`, and a panel that checks only the
   * outer ok silently renders every refusal as a success. */
  async function call(action, params) {
    const body = await api.call('ai', action, params || {});
    if (!body || body.ok === false) throw new Error((body && body.error) || 'action failed');
    const res = body.result === undefined ? body : body.result;
    if (res && res.ok === false) throw new Error(res.error || 'action failed');
    return res;
  }

  const say = (kind, text) => {
    msg = { kind, text };
    setKids(msgBox, el('div', 'msg ' + kind, text));
  };

  // ---------------------------------------------------------------- layout
  /* ORDER IS THE POINT OF THIS PANEL.
   *
   * It used to open with "what is wrong now" - fpms-monitor's findings - and
   * that is a REACTIVE panel: it has nothing to say until something has
   * already broken, and when nothing is broken it is a page of green labels.
   *
   * It now opens with the PLAN: the ranked list of things worth doing on this
   * machine right now, each with the button that does it, whether or not
   * anything has failed yet. Under it, the trends - the numbers that are fine
   * at this instant and will not be, with how long that takes. Then the chat,
   * which answers from the notes on this disk in about 20 ms.
   *
   * Findings, machine vitals, the note search and the event history are all
   * still here, below, marked data-detail="full" so simple mode folds them
   * away. They are the evidence. The plan is the answer, and the answer goes
   * first. */
  const head = el('div', 'card');
  const headRow = el('div', 'ai-head');
  headRow.append(el('h2', null, 'Assistant'));
  const freshness = el('span', 'small muted');
  headRow.appendChild(freshness);
  head.appendChild(headRow);
  const counts = el('div', 'row');
  head.appendChild(counts);
  const msgBox = el('div');
  head.appendChild(msgBox);
  root.appendChild(head);

  const planCard = el('div', 'card');
  planCard.append(el('h2', null, 'Do this next'));
  const planBody = el('div', 'plan');
  planCard.appendChild(planBody);
  const planNote = el('p', 'small muted');
  planCard.appendChild(planNote);
  root.appendChild(planCard);

  const trendCard = el('div', 'card');
  trendCard.append(el('h2', null, 'Heading that way'));
  const trendBody = el('div');
  trendCard.appendChild(trendBody);
  const trendNote = el('div', 'note');
  trendNote.textContent = 'Each line is a straight-line fit over the samples '
    + 'this panel has kept, extrapolated to the threshold. It is an estimate '
    + 'from a trend, not a prediction: a machine that stops doing what it was '
    + 'doing invalidates every one of them.';
  trendCard.appendChild(trendNote);
  root.appendChild(trendCard);

  const chatCard = el('div', 'card');
  chatCard.append(el('h2', null, 'Ask this machine'));
  const chatWrap = el('div', 'chat');
  const chatLog = el('div', 'log');
  const chatRow = el('div', 'srch');
  const chatIn = el('input');
  chatIn.type = 'text';
  chatIn.placeholder = 'ask in plain words - answered offline from 95 documents';
  const chatGo = el('button', 'btn primary', 'Ask');
  chatRow.append(chatIn, chatGo);
  chatWrap.append(chatLog, chatRow);
  const chatFoot = el('div', 'row small muted');
  chatWrap.appendChild(chatFoot);
  chatCard.appendChild(chatWrap);
  const chatNote = el('div', 'note');
  chatNote.textContent = 'Two tiers, and the panel never crosses between them '
    + 'on its own. The local tier reads the notes and guides on this disk, '
    + 'costs nothing and works on an isolated venue hotspot. Escalating runs '
    + '`claude -p`, which needs the network and spends your account, so it is '
    + 'a button you press rather than a fallback that happens.';
  chatCard.appendChild(chatNote);
  root.appendChild(chatCard);

  const findCard = el('div', 'card');
  findCard.append(el('h2', null, 'What is wrong now'));
  const findBody = el('div');
  findCard.appendChild(findBody);
  findCard.setAttribute('data-detail', 'full');
  root.appendChild(findCard);

  const healthCard = el('div', 'card');
  healthCard.append(el('h2', null, 'Machine'));
  const healthBody = el('div', 'hstrip');
  healthCard.appendChild(healthBody);
  healthCard.setAttribute('data-detail', 'full');
  root.appendChild(healthCard);

  const knowCard = el('div', 'card');
  knowCard.append(el('h2', null, 'Engineering notes and OS guides'));
  const knowNote = el('p', 'small muted');
  knowCard.appendChild(knowNote);
  const srch = el('div', 'srch');
  const input = el('input');
  input.type = 'search';
  input.placeholder = 'search offline - e.g. power save, mlock, zram, odometry';
  const go = el('button', 'btn', 'Search');
  srch.append(input, go);
  knowCard.appendChild(srch);
  const hits = el('div');
  knowCard.appendChild(hits);
  const noteBox = el('div');
  knowCard.appendChild(noteBox);
  knowCard.setAttribute('data-detail', 'full');
  root.appendChild(knowCard);

  const askCard = el('div', 'card');
  askCard.append(el('h2', null, 'Ask'));
  const askBody = el('div');
  askCard.appendChild(askBody);
  root.appendChild(askCard);

  const evCard = el('div', 'card');
  evCard.append(el('h2', null, 'History'));
  const evBody = el('div');
  evCard.appendChild(evBody);
  evCard.setAttribute('data-detail', 'full');
  root.appendChild(evCard);

  // --------------------------------------------------------------- actions
  async function openNote(name, label) {
    try {
      const r = await call('note', { name });
      const box = el('div', 'notebox', r.text);
      const h = el('div', 'small muted', r.name + (r.title ? '  ·  ' + r.title : ''));
      const close = el('button', 'btn mini', 'close');
      close.addEventListener('click', () => setKids(noteBox, []));
      const bar = el('div', 'row');
      bar.append(h, close);
      setKids(noteBox, [bar, box]);
      knowCard.scrollIntoView({ behavior: 'smooth', block: 'nearest' });
      say('ok', 'opened ' + r.name);
    } catch (e) {
      say('err', (label || 'note') + ': ' + e.message);
    }
  }

  async function search() {
    const q = input.value.trim();
    if (!q) return;
    say('info', 'searching ' + q + '...');
    try {
      const r = await call('know', { q });
      if (!r.hits.length) {
        setKids(hits, el('p', 'small muted',
          'nothing in the ' + r.searched + ' documents on this disk mentions that.'));
        say('info', 'no match');
        return;
      }
      setKids(hits, r.hits.map((h) => {
        const row = el('div', 'hit');
        /* A guide and a team note carry different weight - the guides are the
         * OS's own rules, the notes are what the team learned breaking it - so
         * the row says which one it is rather than blurring them together. */
        const src = el('span', 'sev', h.source === 'guide' ? 'guide' : 'note');
        src.style.color = h.source === 'guide' ? PALETTE.orange : PALETTE.muted;
        row.append(src, el('span', 'hitname', h.name),
          el('span', 'small muted', h.excerpt || h.title));
        row.addEventListener('click', () => openNote(h.name));
        return row;
      }));
      say(r.partial ? 'info' : 'ok', r.partial
        ? 'no document has every word - showing ' + r.hits.length
          + ' that match some of them'
        : r.hits.length + ' of ' + r.searched + ' documents matched');
    } catch (e) {
      say('err', 'search: ' + e.message);
    }
  }
  go.addEventListener('click', search);
  input.addEventListener('keydown', (ev) => { if (ev.key === 'Enter') search(); });

  // ------------------------------------------------------------ the plan
  /* One-click fixes are NOT free-form commands. `fix` takes an id from a fixed
   * table in the backend and nothing else; the button carries that id, and a
   * step the backend did not offer a fix_id for renders with no button at all
   * rather than with a guess about what would help. */
  let busyFix = null;

  async function runFix(step, btn) {
    if (busyFix) return;
    if (step.confirm && !window.confirm(
          step.title + '\n\n' + step.detail + '\n\nRun "' + step.label + '" now?')) return;
    busyFix = step.fix_id;
    const was = btn.textContent;
    btn.disabled = true;
    btn.textContent = 'working';
    try {
      const r = await call('fix', { fix_id: step.fix_id });
      say('ok', (r.detail || r.message || step.label) + ' - done.');
    } catch (e) {
      /* A refusal is information. It is shown as written, because the helper's
       * refusals say what to do next and paraphrasing them loses that. */
      say('err', String(e.message || e));
    } finally {
      busyFix = null;
      btn.disabled = false;
      btn.textContent = was;
    }
  }

  function renderPlan(p) {
    const plan = Array.isArray(p.plan) ? p.plan : [];
    planNote.textContent = p.plan_note || '';
    planNote.style.display = p.plan_note ? '' : 'none';

    if (!plan.length) {
      const good = el('div', 'allgood');
      good.append(el('b', null, '\u2713'),
        el('span', null, 'Nothing to do. Every check this panel runs is clear, '
          + 'and no measured trend reaches a threshold from here.'));
      setKids(planBody, good);
      return;
    }

    setKids(planBody, plan.map((step) => {
      const row = el('div', 'step ' + (step.severity || 'info'));
      row.appendChild(el('div', 'rank', String(step.rank ?? '\u00b7')));

      const mid = el('div');
      mid.append(el('h3', null, step.title || 'unnamed step'));
      if (step.detail) {
        const d = el('p', null, step.detail);
        /* The reasoning is the part simple mode folds away - the title and the
         * button are what you act on. */
        d.setAttribute('data-detail', 'full');
        mid.appendChild(d);
      }
      if (step.command) {
        const c = el('div', 'fix', step.command);
        c.setAttribute('data-detail', 'full');
        mid.appendChild(c);
      }
      row.appendChild(mid);

      const act = el('div', 'act');
      if (step.fix_id) {
        const b = el('button', 'btn' + (step.severity === 'critical' ? ' primary' : ''),
                     step.label || 'Fix');
        b.addEventListener('click', () => runFix(step, b));
        act.appendChild(b);
      } else if (step.command) {
        const b = el('button', 'btn', 'Copy');
        b.addEventListener('click', async () => {
          try {
            await navigator.clipboard.writeText(step.command);
            say('ok', 'command copied');
          } catch (_) {
            /* Clipboard is refused in plenty of contexts. Say so instead of
             * leaving a button that appears to do nothing. */
            say('info', 'clipboard unavailable - the command is shown above');
          }
        });
        act.appendChild(b);
      }
      if (step.cite) {
        const w = el('button', 'btn', 'why');
        w.addEventListener('click', () => openNote(step.cite, step.cite));
        act.appendChild(w);
      }
      row.appendChild(act);
      return row;
    }));
  }

  function renderTrends(list) {
    const t = Array.isArray(list) ? list : [];
    if (!t.length) {
      trendCard.style.display = 'none';
      return;
    }
    trendCard.style.display = '';
    setKids(trendBody, t.map((x) => {
      const row = el('div', 'trend');
      row.appendChild(el('div', null, x.text || x.metric || 'trend'));
      const eta = el('div', 'eta' + ((x.eta_s == null || x.eta_s > 3600) ? ' far' : ''),
                     x.eta_text || (x.eta_s == null ? '\u2014' : ago(x.eta_s).replace(' ago', '')));
      row.appendChild(eta);
      return row;
    }));
  }

  // ---------------------------------------------------------------- chat
  const turns = [];               // {q, res, tier, pending}
  let asking = false;

  function drawChat() {
    if (!turns.length) {
      setKids(chatLog, el('div', 'msg info',
        'Ask anything about this machine. Answers come from the notes and OS '
        + 'guides on this disk - no network.'));
      return;
    }
    setKids(chatLog, turns.map((t) => {
      const w = el('div', 'turn' + (t.res && t.res.answered === false ? ' miss' : ''));
      w.appendChild(el('div', 'q', t.q));
      if (t.pending) {
        w.appendChild(el('div', 'thinking', t.tier === 'claude'
          ? 'asking claude - this needs the network' : 'searching this disk'));
        return w;
      }
      if (t.error) {
        w.appendChild(el('div', 'a', t.error));
        return w;
      }
      const r = t.res || {};
      /* A low-confidence local answer shows BOTH lines: the honest "nothing
       * here answers that", and the closest paragraph underneath, labelled.
       * Showing only the guess is how a search engine becomes a liar. */
      w.appendChild(el('div', 'a', r.answer || ''));
      if (r.answered === false && r.guess) {
        const g = el('div', 'a');
        g.style.opacity = '.75';
        g.textContent = 'Closest paragraph on the disk:\n' + r.guess;
        g.setAttribute('data-detail', 'full');
        w.appendChild(g);
      }

      const meta = el('div', 'meta');
      const tier = el('span', 'tier', r.tier === 'claude' ? 'claude' : 'offline');
      tier.style.color = r.tier === 'claude' ? PALETTE.orange : PALETTE.cyan;
      meta.appendChild(tier);
      if (r.cite && r.cite.name) {
        const c = el('span', 'src', r.cite.name);
        c.addEventListener('click', () => openNote(r.cite.name, r.cite.title || r.cite.name));
        meta.append(el('span', null, 'from'), c);
      }
      if (r.took_s != null) meta.append(el('span', null, r.took_s.toFixed(1) + ' s'));
      /* Escalation is offered exactly where it is useful - under an answer the
       * local tier could not give - and never taken automatically. */
      if (r.tier !== 'claude' && chatState.claude) {
        const esc = el('button', 'btn', r.answered === false ? 'Ask Claude instead' : 'Ask Claude too');
        esc.addEventListener('click', () => ask(t.q, true));
        meta.appendChild(esc);
      }
      w.appendChild(meta);
      return w;
    }));
    chatLog.scrollTop = chatLog.scrollHeight;
  }

  let chatState = {};

  async function ask(q, escalate) {
    const query = (q || '').trim();
    if (!query || asking) return;
    asking = true;
    chatGo.disabled = true;
    const turn = { q: query, pending: true, tier: escalate ? 'claude' : 'local' };
    turns.push(turn);
    drawChat();
    try {
      turn.res = await call(escalate ? 'ask_claude' : 'ask', { q: query });
    } catch (e) {
      turn.error = String(e.message || e);
    } finally {
      turn.pending = false;
      asking = false;
      chatGo.disabled = false;
      drawChat();
      chatIn.focus();
    }
  }

  chatGo.addEventListener('click', () => { const v = chatIn.value; chatIn.value = ''; ask(v, false); });
  chatIn.addEventListener('keydown', (e) => {
    if (e.key !== 'Enter') return;
    e.preventDefault();
    const v = chatIn.value; chatIn.value = ''; ask(v, false);
  });
  drawChat();

  // ----------------------------------------------------------------- draw
  function renderFindings(p) {
    if (p.snapshot_error) {
      setKids(findBody, el('div', 'note', p.snapshot_error
        + ' - fpms-monitor writes this file; if it is not running, nothing here is current.'));
      return;
    }
    if (!p.findings.length) {
      setKids(findBody, el('p', 'small muted',
        'No findings. fpms-monitor checked this machine ' + ago(p.snapshot_age_s) + '.'));
      return;
    }
    setKids(findBody, p.findings.map((f) => {
      const box = el('div', 'find');
      const top = el('div', 'ai-head');
      const chip = el('span', 'sev', f.severity || 'info');
      chip.style.color = SEV[f.severity] || PALETTE.muted;
      top.append(chip, el('h3', null, f.title || f.id || 'finding'));
      box.appendChild(top);
      if (f.explain) box.appendChild(el('p', 'small', f.explain));
      if (f.fix) {
        const fix = el('div', 'fix', f.fix);
        box.appendChild(fix);
      }
      if (f.cite) {
        const cite = el('div', 'cite');
        cite.append(el('span', null, 'why we know: ' + f.cite));
        /* The citation names a note that ships on this disk, so it is worth
         * opening rather than merely quoting. */
        const name = String(f.cite).split(/[\s,]/)[0];
        if (name.endsWith('.md')) {
          const b = el('button', 'btn mini', 'read the note');
          b.addEventListener('click', () => openNote(name, 'citation'));
          cite.appendChild(b);
        }
        box.appendChild(cite);
      }
      return box;
    }));
  }

  function renderHealth(h) {
    const cells = [];
    const cell = (label, value, colour, sub) => {
      const c = el('div', 'hcell');
      c.append(el('b', null, label));
      const v = el('div', 'hval', value);
      if (colour) v.style.color = colour;
      c.appendChild(v);
      if (sub) c.appendChild(el('div', 'small muted', sub));
      cells.push(c);
    };
    const t = h.thermal || {};
    if (t.max_c != null) {
      cell('Package', Math.round(t.max_c) + ' °C',
        t.max_c > 85 ? PALETTE.bad : t.max_c > 70 ? PALETTE.warn : PALETTE.cyan,
        t.pl1_w != null ? 'PL1 ' + t.pl1_w + ' W' : '');
    }
    const w = h.wifi || {};
    if (w.device) {
      cell('WiFi', w.connected ? (w.ssid || 'connected') : 'down',
        w.connected ? PALETTE.ok : PALETTE.bad,
        /* Power save on this card is the single most expensive recurring fault
         * on this machine, so it is stated here rather than buried. */
        (w.signal_dbm != null ? w.signal_dbm + ' dBm  ' : '')
        + (w.power_save_on ? 'POWER SAVE ON' : 'power save off'));
    }
    const b = h.battery || {};
    if (b.percent != null) {
      cell('Battery', b.percent + '%',
        b.percent < 20 && !b.on_ac ? PALETTE.warn : PALETTE.text,
        b.status || '');
    }
    const d = h.disk || {};
    if (d.free_gb != null) {
      cell('Root free', d.free_gb.toFixed(1) + ' GB',
        d.free_gb < 3 ? PALETTE.bad : d.free_gb < 8 ? PALETTE.warn : PALETTE.text,
        (d.pct_used != null ? d.pct_used + '% used' : ''));
    }
    const r = h.robot || {};
    if (r.host) {
      cell('Robot', r.reachable ? 'reachable' : 'no answer',
        r.reachable ? PALETTE.ok : PALETTE.muted,
        r.host + (r.resolves ? '' : ' (does not resolve)'));
    }
    const ros = h.ros || {};
    if (ros.domain_id) {
      cell('ROS', 'domain ' + ros.domain_id, PALETTE.text,
        ros.dds_profile_exists ? 'DDS profile present' : 'DDS profile MISSING');
    }
    const j = h.journal || {};
    const faults = Object.entries(j).filter(([, v]) => v && v !== 0);
    cell('Journal', faults.length ? faults.map(([k]) => k).join(', ') : 'clean',
      faults.length ? PALETTE.warn : PALETTE.ok,
      'firmware crashes, USB resets, fs errors');
    setKids(healthBody, cells);
  }

  function renderAsk(a) {
    const kids = [];
    const row = el('div', 'row');
    const targets = [['project', 'in ~/FPMS'], ['home', 'in home'], ['cortex', 'in the Cortex source']];
    /* A button that cannot work is shown disabled WITH THE REASON. The backend
     * can be started from a service or over SSH, where there is no display to
     * open a window on. */
    const why = !a.cli ? 'the `ai` command is not installed'
      : !a.terminal ? 'no terminal emulator found'
        : !a.display ? 'the backend has no DISPLAY - open a terminal and run: ai'
          : '';
    for (const [where, label] of targets) {
      const b = el('button', 'btn', 'Open assistant ' + label);
      if (why) { b.disabled = true; b.title = why; } else {
        b.addEventListener('click', async () => {
          try { const r = await call('open_assistant', { where }); say('ok', r.detail); }
          catch (e) { say('err', 'assistant: ' + e.message); }
        });
      }
      row.appendChild(b);
    }
    kids.push(row);
    if (why) kids.push(el('div', 'note', why));
    kids.push(el('p', 'small muted',
      'The assistant starts as Claude Code with this machine\'s context already '
      + 'in its environment: the knowledge base, the live health snapshot and '
      + 'the project tree, so it can diagnose without being briefed first.'));
    setKids(askBody, kids);
  }

  function renderEvents(events) {
    if (!events.length) {
      setKids(evBody, el('p', 'small muted', 'no events recorded yet'));
      return;
    }
    setKids(evBody, events.map((e) => {
      const row = el('div', 'ev');
      const when = e.ts ? new Date(e.ts * 1000) : null;
      row.append(el('span', 'muted', when
        ? when.toLocaleTimeString([], { hour: '2-digit', minute: '2-digit' }) : '--'));
      const sev = el('span', null, e.severity || 'info');
      sev.style.color = SEV[e.severity] || PALETTE.muted;
      row.append(sev, el('span', null, e.title || e.id || ''));
      return row;
    }));
  }

  function update(state) {
    const p = (state && (state.panels ? state.panels.ai : state.ai)) || state;
    if (!p || !p.counts) return;

    freshness.textContent = p.snapshot_stale
      ? 'snapshot ' + ago(p.snapshot_age_s) + ' - fpms-monitor is not updating'
      : 'checked ' + ago(p.snapshot_age_s);
    freshness.style.color = p.snapshot_stale ? PALETTE.warn : PALETTE.muted;

    const c = p.counts;
    setKids(counts, ['critical', 'warning', 'info'].map((k) => {
      const chip = el('span', 'sev', c[k] + ' ' + k);
      chip.style.color = c[k] ? SEV[k] : PALETTE.muted;
      return chip;
    }));

    renderPlan(p);
    renderTrends(p.trends);
    chatState = p.chat || {};
    /* The footer states what the two tiers ARE on this machine right now -
     * how many documents the offline tier can see, and whether `claude` is
     * even installed. An escalate button that cannot work is not offered. */
    setKids(chatFoot, [
      el('span', null, (chatState.corpus ?? 0) + ' documents offline'),
      el('span', null, chatState.claude
        ? 'claude available for escalation (' + Math.round(chatState.escalate_timeout_s || 0) + ' s cap)'
        : 'claude not installed - offline tier only'),
    ]);
    renderFindings(p);
    renderHealth(p.health || {});
    renderAsk(p.assistant || {});
    renderEvents(p.events || []);
    knowNote.textContent = p.knowledge.notes + ' team notes and '
      + (p.knowledge.guides ?? 0) + ' OS guides, searched together and in process '
      + 'with no network - `fpms know` reads only the notes, so it answers '
      + '"zram" with "nothing found" while the answer is one directory up.';
    if (msg) setKids(msgBox, el('div', 'msg ' + msg.kind, msg.text));
  }

  return { update, destroy() { root.replaceChildren(); } };
}

export default { mount, PALETTE };
