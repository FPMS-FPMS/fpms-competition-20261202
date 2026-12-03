/* problem.js - the red "what went wrong + how to fix it" banner.
 *
 * Operator 2026-09-30: "all these errors, like not finding the LiDAR plant,
 * or not running M1, should display on screen! so we know what the issue is
 * and suggestions how to solve it."
 *
 * The rover's narrator (fpms_rover2/scripts/narrate.py) turns every known
 * failure into one log line:  "PROBLEM> <what> || FIX> <what to do>".
 * A run that fails WITHOUT a known message still gets a banner: its exit code
 * and last real log line. Used by the map (LiDAR) and Mission tabs.
 */
const CSS = `
.probl{display:none;margin:0 0 10px;padding:12px 14px;border-radius:10px;
  background:rgba(127,29,29,.35);border:1px solid #f87171;color:#fee2e2}
.probl.on{display:block}
.probl .t{font:800 12px system-ui;letter-spacing:.08em;color:#fca5a5;margin-bottom:4px}
.probl .w{font:700 15px system-ui;margin-bottom:6px}
.probl .f{font:500 13px/1.45 system-ui;color:#fecaca}
.probl .f b{color:#fff}`;

export function problemFrom(ms, extra) {
  if (extra) return extra;
  // A run that ENDED WELL has no problem to show (2026-10-01: a false line
  // in an otherwise perfect M2 kept the banner up).
  if (ms && !ms.running && ms.rc === 0) return null;
  const lines = (ms && ms.lines) || [];
  for (let i = lines.length - 1; i >= 0; i--) {
    const s = String(lines[i].s);
    if (s.startsWith('PROBLEM> ')) {
      const [w, f] = s.slice(9).split(' || FIX> ');
      return { what: w, fix: f || '' };
    }
  }
  if (ms && !ms.running && ms.rc != null && ms.rc !== 0) {
    // 2026-10-26: the LAST line after a refusal is cleanup ("bridge DISARMED",
    // "turned back to face forward") - three different failures all showed it.
    // Take the most recent line that says WHY, else the last non-cleanup line.
    const CLEANUP = /bridge (DIS)?ARMED|to face forward|^POSE KEPT|^LIDAR: LiDAR view clear|^Connection to|^ROVER>|^===/;
    const REASON = /NOT (driving|spraying|moving)|not clear|STOPPED|FAILED|REFUS|BLOCKED|LOST|cannot|too far|no live pose|did not|could not/i;
    let last = '', why = '';
    for (let i = lines.length - 1; i >= 0 && i >= lines.length - 80; i--) {
      const s = String(lines[i].s).trim().replace(/^\d\d:\d\d:\d\d\s+[\d.]+s\s+/, '');
      if (!s || CLEANUP.test(s)) continue;
      if (!last) last = s;
      if (REASON.test(s)) { why = s; break; }
    }
    last = why || last;
    return { what: 'The mission stopped (exit ' + ms.rc + ')' + (last ? ': ' + last : '.'),
             fix: 'Put the rover back in the HOME box facing forward, press Robot ready, and run again. '
               + 'If it happens again, tell Claude this exact message.' };
  }
  return null;
}

export function problemBanner() {
  const el = document.createElement('div'); el.className = 'probl';
  const st = document.createElement('style'); st.textContent = CSS;
  const t = document.createElement('div'); t.className = 't'; t.textContent = '⚠ PROBLEM';
  const w = document.createElement('div'); w.className = 'w';
  const f = document.createElement('div'); f.className = 'f';
  el.append(st, t, w, f);
  let key = '';
  return {
    el,
    show(p) {
      const k = p ? p.what + '|' + p.fix : '';
      if (k === key) return;
      key = k;
      el.classList.toggle('on', !!p);
      if (!p) return;
      w.textContent = p.what;
      f.replaceChildren();
      const b = document.createElement('b'); b.textContent = 'How to fix: ';
      f.append(b, p.fix);
    },
  };
}
