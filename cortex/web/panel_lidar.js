/* panel_lidar - ROVER 2 page ("R2" tab). Rebuilt 2026-11-22 (operator: "use the EXACT same geometry and layout" as the
 * Map page - with Rover 2's own position - "a better understanding and less conflicts").
 *
 * GEOMETRY = the Map page's, exactly: the CARPET frame (mm), the same view box (computed from the same site config the
 * Map page uses), the same 100 mm grid / 1 m bright lines / range ring / zone rings with crosshairs + coordinates.
 * Rover 2's own frame is the carpet shifted by the arena origin the backend sends (fixed.arena.x0/y0 = -255.5/-188.5),
 * so every Rover 2 number (pose, zones, route, LiDAR) is drawn and PRINTED in carpet mm - the same numbers the Map
 * page prints for Rover 1. Rover 2's HOME lands on the Map page's own "rover2" HOME (1098, 346).
 *
 * LAYOUT = the Map page's: arena hard left | what it SEES + what it THINKS | RUN column.
 *
 * LESS CONFLICT (2026-11-22):
 *  - one water truth: the SPRAY COUNT (operator 11-20: no level sensor on Rover 2) - the level node's ml / % is gone
 *  - M1 / M2 drawn where Rover 2 DRIVES (its geometry.py), not the backend's stale copy (M2 was 12 cm off)
 *  - the HOME line reports the last HOME-mark check as information (operator 11-21: flag only, never a nag)
 *  - no "undefined" in the position line: the pose node reports a scan-match score, not landmarks
 *
 * mount(root, api) -> { update(state), destroy() }
 */
import { connect, release, subscribe } from './ros.js';
import { problemFrom, problemBanner } from './problem.js';
const PANEL = 'lidar';

// Where Rover 2 DRIVES (R2 frame, mm) = ~/m2-flawless/fpms_rover2/fpms_rover2/geometry.py ZONES (2026-11-22).
// The backend's fixed.zones still carries M2 at (911, 1292) - 12 cm from where the rover goes.
const R2_ZONES = { M1: { x: 432.0, y: 1815.0 }, M2: { x: 1027.0, y: 1247.0 } };
const PAD = 140;                      // view margin, mm (Map page)
const STALE_MS = 3000;
const SCAN_FLOOR_M = 0.17;

const CSS = `
.r2map{display:grid;gap:10px;grid-template-columns:auto minmax(260px,1fr) 300px;
  height:calc(100vh - 150px);min-height:460px}
@media(max-width:980px){.r2map{grid-template-columns:minmax(0,1fr);height:auto}
  .r2map .box{aspect-ratio:auto;height:62vh}}
.r2map .box{position:relative;background:#020711;border:1px solid var(--line,#28506f);
  border-radius:6px;min-height:360px;overflow:hidden;height:100%;aspect-ratio:1580/2230}
.r2map .senses{display:flex;flex-direction:column;gap:10px;min-width:0;min-height:0;overflow:hidden}
.r2map .senses .card{flex:0 0 auto}
.r2map .cam{position:relative}
.r2map .cam img{display:block;width:100%;border-radius:4px;background:#020711;max-height:min(30vh,320px);object-fit:contain}
.r2map .cam canvas{position:absolute;inset:0;width:100%;height:100%;pointer-events:none}
.r2map .sline{font:500 13px/1.5 system-ui;color:#cfeaff;margin-top:6px}
.r2map .senses .think{flex:1 1 0;min-height:130px;display:flex;flex-direction:column}
.r2map .feed{flex:1;overflow:auto;font:500 14px/1.45 system-ui;color:#e8f7ff;min-height:0}
.r2map .feed div{padding:4px 0;border-bottom:1px solid rgba(40,80,111,.35)}
.r2map .feed .t{color:#7d8fa0;font:500 10px ui-monospace,monospace;margin-right:7px}
.r2map .feed .where{color:#9be7ff}.r2map .feed .see{color:#d6f5c8}.r2map .feed .mind{color:#ffffff;font-weight:600}
.r2map .feed .do{color:#ffd27a}.r2map .feed .alert{color:#ff9db1}.r2map .feed .water{color:#7fd4ff}
.r2map .box canvas{position:absolute;inset:0;width:100%;height:100%}
.r2map .side{display:flex;flex-direction:column;gap:10px;min-width:0;overflow:auto}
.r2map .card{background:var(--card,#071629);border:1px solid var(--line,#28506f);border-radius:6px;padding:10px 12px}
.r2map h3{font:700 11px/1.4 system-ui;letter-spacing:.12em;text-transform:uppercase;color:var(--head,#00b7ff);
  margin:0 0 8px;border-bottom:1px solid var(--line,#28506f);padding-bottom:4px}
.r2map .bad{color:#ff4b70}.r2map .ok{color:#3af07a}.r2map .warn{color:#ffbf00}
.r2map .badge{position:absolute;left:8px;top:8px;z-index:5;background:rgba(4,14,26,.88);border:1px solid var(--line,#28506f);
  border-radius:4px;padding:5px 8px;font:600 11px/1.5 ui-monospace,monospace;color:#e8f7ff;white-space:pre}
.r2map .absent{position:absolute;inset:0;display:none;pointer-events:none;align-items:center;justify-content:center;z-index:4;
  background:rgba(2,7,17,.72);color:#ff4b70;font:800 15px/1.4 system-ui;letter-spacing:.08em;text-align:center;padding:20px}
.r2map .absent.on{display:flex}
.r2map .runrow{display:grid;grid-template-columns:1fr 1fr;gap:6px}
.r2map button{font:700 12px/1 system-ui;letter-spacing:.05em;padding:10px 8px;border-radius:5px;
  border:1px solid var(--line,#28506f);background:#0e2942;color:#e8f7ff;cursor:pointer}
.r2map button:hover:not(:disabled){border-color:#00b7ff}
.r2map button:disabled{opacity:.4;cursor:not-allowed}
.r2map button.go{background:#0d3a22;border-color:#1c5c3a;color:#3af07a;grid-column:1/-1;font-size:15px;padding:14px}
.r2map button.stop{background:#3a1220;border-color:#ff4b70;color:#ff9db1;grid-column:1/-1;font:800 16px/1 system-ui;padding:15px}
.r2map button.on{background:rgba(255,191,0,.18);border-color:#ffbf00;color:#ffbf00}
.r2map button.small{padding:6px 7px;font-size:11px}
.r2map .runmsg{font:500 11px/1.5 ui-monospace,monospace;color:#98d4ff;margin-top:6px;min-height:16px;word-break:break-word}
.r2map .tags{display:flex;flex-wrap:wrap;gap:5px}
.r2map .tag{font:600 10.5px/1.6 ui-monospace,monospace;padding:1px 7px;border-radius:4px;border:1px solid #28506f;color:#98d4ff}
.r2map .tag.ok{color:#3af07a;border-color:#1c5c3a}.r2map .tag.warn{color:#ffbf00;border-color:#6b5310}
.r2map .tag.bad{color:#ff4b70;border-color:#7a2238}
.r2map .big{font:800 26px/1.1 system-ui;font-variant-numeric:tabular-nums;color:#e8f7ff}
.r2map .note{font:500 11px/1.5 ui-monospace,monospace;color:#98d4ff}
.r2map input{background:#071526;color:#d8ecff;border:1px solid #28506f;border-radius:4px;padding:5px 6px;
  font:500 12px ui-monospace,monospace;min-width:0;box-sizing:border-box}
`;

function h(tag, attrs = {}, kids = []) {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (k === 'text') e.textContent = v; else if (k === 'class') e.className = v; else e.setAttribute(k, v);
  }
  for (const c of [].concat(kids)) if (c) e.append(c);
  return e;
}
const R = (deg) => deg * Math.PI / 180;
function rot(x, y, deg) { const c = Math.cos(R(deg)), s = Math.sin(R(deg)); return [c * x - s * y, s * x + c * y]; }

export function mount(root, api = {}) {
  const style = h('style', { text: CSS });
  const el = h('div', { class: 'r2map' });
  root.replaceChildren(style, el);

  // ------------------------------------------------------------ the map box
  const cg = h('canvas');            // static: grid, zones, HOME
  const cd = h('canvas');            // live: LiDAR, route, rover
  const badge = h('div', { class: 'badge', text: 'Rover 2 - waiting for its position...' });
  const absent = h('div', { class: 'absent' });
  const box = h('div', { class: 'box' }, [cg, cd, badge, absent]);
  const gc = cg.getContext('2d'), dc = cd.getContext('2d');

  // ------------------------------------------------------------ senses (camera + thinking)
  const CAM_URL = 'http://192.168.50.105:8095/api/camera/frame.jpg';
  const withCam = !(api && api.noCamera);
  const camImg = h('img', { alt: 'Rover 2 camera' });
  const camOv = h('canvas');
  const camLine = h('div', { class: 'sline', text: 'connecting to the Rover 2 camera...' });
  const feed = h('div', { class: 'feed' });

  // ------------------------------------------------------------ RUN column
  const pHs = h('span', { class: 'tag', text: 'link --' });
  const pBatt = h('span', { class: 'tag', text: 'battery --' });
  const pPose = h('span', { class: 'tag', text: 'position --' });
  const pScan = h('span', { class: 'tag', text: 'LiDAR --' });
  const pCam = h('span', { class: 'tag', text: 'camera --' });
  const pHome = h('span', { class: 'tag', text: 'HOME --' });
  const pRun = h('span', { class: 'tag', text: 'idle' });
  const bStop = h('button', { class: 'stop', text: '■ STOP' });
  const bM2 = h('button', { class: 'go', text: '▶ M2 FULL' });
  const bM1 = h('button', { class: 'go', text: '▶ M1 FULL' });
  const bFirewall = h('button', { class: 'go', text: '▶ FIREWALL' });
  const bRefill = h('button', { class: 'go', text: '▶ REFILL' });
  const bPre = h('button', { text: 'PRE-FLIGHT' });
  const bReady = h('button', { text: 'ROBOT READY' });
  const bReset = h('button', { text: 'RESET POSE' });
  const bSetHome = h('button', { text: 'SET HOME HERE' });
  const bAuto = h('button', { text: 'SENSORS: --' });
  // 2026-12-02 operator: "add a button where I can reset the M2 5 minute timer for sensor"
  const bTimer = h('button', { text: 'RESET M2 TIMER', title: 'Clear the 10-min sensor timer for M2: the next zone 2 alert (or one still on) starts M2 at once. The tank count still applies.' });
  // 2026-12-03 operator: sleep mode, "Build both", "Only by a SLEEP button". A mission start wakes it by itself.
  const bDoze = h('button', { text: 'DOZE', title: 'Rover 2 dozes: stops navigation/mapping/recorders/viewers and slows the CPU. LiDAR, wheels, pose and the ready M1/M2 stay on - a zone alert or a mission button still drives at once.' });
  const bDeep = h('button', { text: 'DEEP SLEEP', title: 'DOZE + LiDAR and camera power OFF (the LiDAR stops spinning). A zone alert or a mission button wakes it: ~4 s before it drives.' });
  const bWake = h('button', { text: 'WAKE', title: 'Everything back on now.' });
  const bCam = h('button', { text: 'REFRESH CAMERA' });
  bCam.style.display = 'none';
  const msg = h('div', { class: 'runmsg' });
  const preBox = h('div', { class: 'runmsg' });
  const autoWhy = h('div', { class: 'runmsg' });
  const prob = problemBanner();
  let startErr = null;

  // WATER: one truth - the spray count (no level sensor on Rover 2, operator 2026-11-20)
  const waterBig = h('div', { class: 'big', text: '--' });
  const waterLine = h('div', { class: 'note' });
  const bTankFull = h('button', { text: 'TANK FULL', title: 'You filled the tank by hand: the count goes back to 0 of 3.' });
  // MANUAL: pumps + arm (operator 2026-10-27), same backend actions as before
  const inStyle = 'width:58px';
  const pumpSecs = h('input', { type: 'number', min: '0.1', max: '10', step: '0.5', value: '2', style: inStyle });
  const bSpray = h('button', { class: 'small', text: 'Spray' });
  const bFill = h('button', { class: 'small', text: 'Refill pump' });
  const bPumpStop = h('button', { class: 'small', text: 'Stop pumps' });
  const bPumpReset = h('button', { class: 'small', text: 'Reset pumps (60 s)', title: 'A pump went silent: the water board sleeps 60 s. No replug.' });
  const armVal = h('b', { text: '90', style: 'font-variant-numeric:tabular-nums;min-width:28px;display:inline-block;color:#e8f7ff' });
  const armSlider = h('input', { type: 'range', min: '0', max: '180', step: '5', value: '90', style: 'flex:1' });
  const bArmSend = h('button', { class: 'small', text: 'Move arm' });
  const armPresets = [[180, 'Up 180'], [90, 'Mid 90'], [45, '45'], [0, 'Down 0']]
    .map(([a, t]) => { const b = h('button', { class: 'small', text: t }); b.onclick = () => arm(a); return b; });
  const manualMsg = h('div', { class: 'runmsg' });

  el.append(
    box,
    h('div', { class: 'senses' }, [
      withCam ? h('div', { class: 'card' }, [h('h3', { text: 'What I see - camera + LiDAR' }), h('div', { class: 'cam' }, [camImg, camOv]), camLine]) : null,
      h('div', { class: 'card think' }, [h('h3', { text: 'Rover 2 thinking' }), feed]),
    ]),
    h('div', { class: 'side' }, [
      h('div', { class: 'card' }, [h('h3', { text: 'Run' }),
        h('div', { class: 'runrow' }, [bStop, bM2, bM1, bFirewall, bRefill, bReset, bSetHome, bAuto, bTimer, bDoze, bDeep, bWake, bPre, bCam]   /* 2026-12-02: ROBOT READY removed; PRE-FLIGHT back 19:2x (works since 18:49, read-only ~3 s); RESET M2 TIMER added */),
        prob.el, msg, preBox, autoWhy]),
      h('div', { class: 'card' }, [h('h3', { text: 'Status' }), h('div', { class: 'tags' }, [pRun, pHs, pBatt, pPose, pScan, pCam, pHome])]),
      h('div', { class: 'card' }, [h('h3', { text: 'Water' }), waterBig, waterLine, h('div', { style: 'margin-top:6px' }, [bTankFull])]),
      h('div', { class: 'card' }, [h('h3', { text: 'Manual: pumps + arm' }),
        h('div', { style: 'display:flex;gap:5px;align-items:center;flex-wrap:wrap' }, [pumpSecs, h('span', { class: 'note', text: 's' }), bSpray, bFill, bPumpStop, bPumpReset]),
        h('div', { style: 'display:flex;gap:6px;align-items:center;margin-top:8px' }, [h('span', { class: 'note', text: 'Arm' }), armSlider, armVal, bArmSend]),
        h('div', { style: 'display:flex;gap:5px;flex-wrap:wrap;margin-top:6px' }, armPresets),
        h('div', { class: 'note', text: '0 = lowest (in the water), 180 = highest. ~2-4 s to arrive.' }),
        manualMsg]),
    ]),
  );

  // ------------------------------------------------------------ state
  let fixed = null, mapCfg = null, ros = null, ROSLIB = null, rbUrl = null, dead = false;
  let OFF = [255.5, 188.5];                    // R2 frame -> carpet frame (from fixed.arena)
  let pose = null, poseAt = 0, status = null, scan = null, scanAt = 0;
  let camFrames = null, camFramesAt = 0, camAt = 0, fused = null, fusedAt = 0;
  let batt = null, battAt = 0;
  let route = { plans: [], legs: [], ret: [] }, routeSeq = -2, lastSeq = -1, running = false;
  let water = { sprays: null, per: 3, auto: null };
  let linkState = 'connecting', linkErr = '', sensorsOn = null;
  const unsubs = [];
  const C = (x, y) => [x + OFF[0], y + OFF[1]];         // R2 -> carpet
  const homeR2 = () => (fixed && fixed.home) || { x: 842.5, y: 157.5, h: 90 };
  const body = () => (fixed && fixed.body) || { front: 200, back: 120, half: 130 };

  function say_(t, bad) {
    msg.textContent = t || ''; msg.style.color = bad ? '#ff4b70' : '#98d4ff';
    if (bad && t) startErr = { what: t, fix: 'Press ROBOT READY, wait for the tick, then try again. If a mission is still running, press STOP first.' };
  }
  async function call(panel, action, params) {
    if (!api.call) { say_('this panel needs the Cortex action API', true); return null; }
    try { const r = await api.call(panel, action, params || {}); say_(''); return r; }
    catch (e) { say_(e.message, true); return null; }
  }

  // ------------------------------------------------------------ buttons (unchanged actions)
  function run(mode, label) {
    if (!window.confirm('This MOVES THE ROVER.\n\n' + label + '\n\nArena clear? You can reach the rover?\n\nStart it?')) return;
    call('mission', 'start', { mode });
  }
  bM2.onclick = () => run('go', 'M2 - the full proven mission');
  bM1.onclick = () => run('m1', 'M1 - to M1, spray, home');
  bFirewall.onclick = () => run('firewall', 'FIREWALL - drive to M1, then spray 6 s while reversing home. It sprays while moving: keep people behind the rover clear.');
  bRefill.onclick = () => run('refill', 'Water refill - turn, dip the tube, fill, come back');
  bStop.onclick = () => call('mission', 'stop', {});
  bReady.onclick = async () => { const r = await call(PANEL, 'ready', {}); if (r) say_('checking...'); };
  bAuto.onclick = () => call('mission', 'sensors', { on: !sensorsOn });
  bPre.onclick = async () => { const r = await call('mission', 'preflight', {}); if (r) preBox.textContent = 'checking everything (~3 s, moves nothing)...'; };
  bTimer.onclick = async () => {
    if (!window.confirm('Reset the M2 sensor timer?\n\nThe next zone 2 alert starts M2 at once.\nIf zone 2 is IN ALERT right now and the tank has water, Rover 2 starts M2 within a few seconds.\n\nReset it?')) return;
    const r = await call('mission', 'sensor_reset', { mission: 'M2' });
    if (r) say_(r.detail || 'M2 timer reset');
  };
  const sleepCall = async (mode, text) => { say_(text); const r = await call('mission', 'sleep', { mode }); if (r) say_(r.detail || mode); };
  bDoze.onclick = () => sleepCall('doze', 'Rover 2 dozing...');
  bDeep.onclick = () => {
    if (!window.confirm('DEEP SLEEP Rover 2?\n\nLiDAR and camera power go OFF (the LiDAR stops spinning).\nA zone alert or a mission button still wakes it - about 4 s before it drives.')) return;
    sleepCall('deep', 'Rover 2 going to deep sleep...');
  };
  bWake.onclick = () => sleepCall('wake', 'waking Rover 2...');
  bCam.onclick = () => {
    if (!window.confirm('The camera looks frozen.\n\nRefresh it by restarting the rover agent? That also drops the LiDAR for a few seconds.')) return;
    call('mission', 'restart', { unit: 'fpms-rover-agent' });
  };
  bReset.onclick = () => {
    if (!ros || !ROSLIB) { say_('not connected to the rover', true); return; }
    if (!window.confirm('Reset Pose\n\nIs Rover 2 sitting on its HOME mark, facing forward?\n\nIt re-learns the room here - keep it still ~20 s.')) return;
    new ROSLIB.Topic({ ros, name: '/fpms/pose/reset', messageType: 'std_msgs/msg/String' }).publish({ data: 'home' });
    say_('Reset Pose sent - keep the rover still while it learns the room');
  };
  bSetHome.onclick = () => {
    if (!ros || !ROSLIB) { say_('not connected to the rover', true); return; }
    if (!window.confirm('Set HOME here\n\nThis saves the rover\'s CURRENT spot as the HOME mark.\n\nOnly in a new room, or with the rover EXACTLY on HOME, facing forward. Continue?')) return;
    new ROSLIB.Topic({ ros, name: '/fpms/pose/reset', messageType: 'std_msgs/msg/String' }).publish({ data: 'sethome' });
    say_('HOME mark being saved here - keep the rover still for 3 s');
  };
  async function pump(which) {
    const secs = parseFloat(pumpSecs.value);
    if (which !== 'stop' && which !== 'reset' && !(secs >= 0.1 && secs <= 10)) { manualMsg.textContent = 'seconds: 0.1 to 10'; return; }
    manualMsg.textContent = which === 'stop' ? 'stopping pumps...' : which === 'reset' ? 'resetting pumps (water board sleeps 60 s)...' : which + ' pump ' + secs + ' s...';
    const r = await call('mission', 'pump', { which, secs });
    manualMsg.textContent = r ? (r.detail || 'done') : 'refused - see the message above';
  }
  async function arm(angle) {
    armSlider.value = String(angle); armVal.textContent = String(angle);
    manualMsg.textContent = 'arm -> ' + angle + '...';
    for (const b of [bArmSend, ...armPresets]) b.disabled = true;
    const r = await call('mission', 'arm', { angle });
    for (const b of [bArmSend, ...armPresets]) b.disabled = running;
    manualMsg.textContent = r ? ('arm at ' + r.angle) : 'refused - see the message above';
  }
  armSlider.oninput = () => { armVal.textContent = armSlider.value; };
  bSpray.onclick = () => pump('spray');
  bFill.onclick = () => pump('refill');
  bPumpStop.onclick = () => pump('stop');
  bPumpReset.onclick = () => pump('reset');
  bArmSend.onclick = () => arm(parseInt(armSlider.value, 10));
  bTankFull.onclick = async () => {
    const r = await call('mission', 'tankfull', {});
    if (r) think('water', 'Tank filled by hand - 0 of ' + water.per + ' sprays used.', 'tankfull', 0);
  };

  // ------------------------------------------------------------ geometry (the Map page's, exactly)
  let scale = 1, ox = 0, oy = 0;
  const now = () => Date.now();
  const fresh = (t) => t && (now() - t) < STALE_MS;
  const mmToPix = (x, y) => [ox + x * scale, oy - y * scale];
  function isOpenSite() { const st = mapCfg && mapCfg.site; return !!st && st.bounds === null; }
  function arenaWH() { const a = (mapCfg && mapCfg.arena) || { w: 1300, h: 1950 }; return [a.w, a.h]; }
  function viewBox() {
    const [AW, AH] = arenaWH();
    if (!isOpenSite()) return [-PAD, -PAD, AW + PAD, AH + PAD];
    // the Map page's open-site view, from ITS HOME (Rover 1's) and ITS markers - so both pages show the same window
    const H1 = ((mapCfg && mapCfg.homes) || {}).rover1 || { x: 186, y: 245 };
    let x0 = H1.x - 1500, x1 = H1.x + 1500, y0 = H1.y - 800, y1 = H1.y + 2400;
    const mk = (mapCfg && mapCfg.markers) || {};
    Object.keys(mk).forEach((n) => {
      const z = mk[n];
      if (!z || z.x == null || n === 'M2') return;
      x0 = Math.min(x0, z.x - 500); x1 = Math.max(x1, z.x + 500);
      y0 = Math.min(y0, z.y - 500); y1 = Math.max(y1, z.y + 500);
    });
    // ...and never cut off anything of Rover 2's
    const own = [C(homeR2().x, homeR2().y), ...Object.values(R2_ZONES).map((z) => C(z.x, z.y))];
    own.forEach(([x, y]) => { x0 = Math.min(x0, x - 300); x1 = Math.max(x1, x + 300); y0 = Math.min(y0, y - 300); y1 = Math.max(y1, y + 300); });
    return [x0, y0, x1, y1];
  }
  function layout() {
    const b = box.getBoundingClientRect();
    const w = Math.max(60, Math.floor(b.width)), hh = Math.max(60, Math.floor(b.height));
    [cg, cd].forEach((c) => { c.width = w; c.height = hh; });
    const vb = viewBox(), vw = vb[2] - vb[0], vh = vb[3] - vb[1];
    scale = Math.min(w / vw, hh / vh) * 0.96;
    ox = w / 2 - ((vb[0] + vb[2]) / 2) * scale;
    oy = hh / 2 + ((vb[1] + vb[3]) / 2) * scale;
    drawStatic(); drawLive();
  }
  function labelAt(ctx, text, p) {       // keep labels inside the box: flip to the left near the right edge
    const w = ctx.measureText(text).width;
    const x = p[0] + 8 + w > ctx.canvas.width - 4 ? p[0] - 8 - w : p[0] + 8;
    ctx.fillText(text, x, p[1] - 8);
  }
  function ring(ctx, p, rmm, col, lw) {
    ctx.strokeStyle = col; ctx.lineWidth = lw || 2;
    ctx.beginPath(); ctx.arc(p[0], p[1], Math.max(5, rmm * scale), 0, 6.2832); ctx.stroke();
  }
  function drawStatic() {
    gc.clearRect(0, 0, cg.width, cg.height);
    const [AW, AH] = arenaWH();
    const vb = viewBox();
    if (isOpenSite()) {
      const g0 = mmToPix(vb[0], vb[3]), g1 = mmToPix(vb[2], vb[1]);
      gc.fillStyle = 'rgba(0,40,30,.14)'; gc.fillRect(g0[0], g0[1], g1[0] - g0[0], g1[1] - g0[1]);
      for (let x = Math.ceil(vb[0] / 100) * 100; x <= vb[2]; x += 100) {
        const p = mmToPix(x, 0);
        gc.strokeStyle = (x % 1000) ? 'rgba(80,190,255,.10)' : 'rgba(80,190,255,.38)';
        gc.beginPath(); gc.moveTo(p[0], g0[1]); gc.lineTo(p[0], g1[1]); gc.stroke();
      }
      for (let y = Math.ceil(vb[1] / 100) * 100; y <= vb[3]; y += 100) {
        const q = mmToPix(0, y);
        gc.strokeStyle = (y % 1000) ? 'rgba(80,190,255,.10)' : 'rgba(80,190,255,.38)';
        gc.beginPath(); gc.moveTo(g0[0], q[1]); gc.lineTo(g1[0], q[1]); gc.stroke();
      }
      const rr = Number(((mapCfg || {}).site || {}).range_mm) || 4000;
      const hc = mmToPix(...C(homeR2().x, homeR2().y));
      gc.strokeStyle = 'rgba(255,190,0,.45)'; gc.lineWidth = 1; gc.setLineDash([8, 6]);
      gc.beginPath(); gc.arc(hc[0], hc[1], rr * scale, 0, 6.2832); gc.stroke(); gc.setLineDash([]);
      gc.fillStyle = '#00ff88'; gc.font = 'bold 10px ui-monospace,monospace'; gc.textAlign = 'center';
      gc.fillText('OPEN SITE "' + (((mapCfg || {}).site || {}).name || '?') + '" - no carpet edges', (g0[0] + g1[0]) / 2, g1[1] - 20);
      gc.fillText('grid 100 mm, bright = 1 m   range ' + (rr / 1000).toFixed(1) + ' m from Rover 2 HOME', (g0[0] + g1[0]) / 2, g1[1] - 6);
      gc.textAlign = 'left';
    } else {
      const a = mmToPix(0, AH), b = mmToPix(AW, 0);
      gc.fillStyle = 'rgba(0,55,28,.18)'; gc.fillRect(a[0], a[1], b[0] - a[0], b[1] - a[1]);
      for (let x = 0; x <= AW; x += 100) {
        const p = mmToPix(x, 0);
        gc.strokeStyle = (x % 500) ? 'rgba(80,190,255,.14)' : 'rgba(80,190,255,.34)';
        gc.beginPath(); gc.moveTo(p[0], a[1]); gc.lineTo(p[0], b[1]); gc.stroke();
      }
      for (let y = 0; y <= AH; y += 100) {
        const q = mmToPix(0, y);
        gc.strokeStyle = (y % 500) ? 'rgba(80,190,255,.14)' : 'rgba(80,190,255,.34)';
        gc.beginPath(); gc.moveTo(a[0], q[1]); gc.lineTo(b[0], q[1]); gc.stroke();
      }
      gc.strokeStyle = '#00ff88'; gc.lineWidth = 3; gc.strokeRect(a[0], a[1], b[0] - a[0], b[1] - a[1]);
      gc.fillStyle = '#00ff88'; gc.font = 'bold 10px ui-monospace,monospace'; gc.textAlign = 'center';
      gc.fillText(AW + ' x ' + AH + ' mm', (a[0] + b[0]) / 2, b[1] + 14); gc.textAlign = 'left';
    }
    gc.font = 'bold 10px ui-monospace,monospace';
    // Rover 1's HOME, dim - the same spot the Map page draws, so the two pages line up by eye
    const h1 = ((mapCfg && mapCfg.homes) || {}).rover1;
    if (h1) { const p = mmToPix(h1.x, h1.y); ring(gc, p, 90, 'rgba(0,183,255,.35)', 1); gc.fillStyle = 'rgba(0,183,255,.45)';
      gc.textAlign = 'center'; gc.fillText('R1 HOME', p[0], p[1] + Math.max(5, 90 * scale) + 12); gc.textAlign = 'left'; }
    // Rover 2's HOME (its rover-sized box, dashed, like the old page - plus the Map page's ring)
    const hm = homeR2(), bd = body(), hp = mmToPix(...C(hm.x, hm.y));
    const pts = [[bd.front, bd.half], [bd.front, -bd.half], [-bd.back, -bd.half], [-bd.back, bd.half]]
      .map(([x, y]) => { const [rx, ry] = rot(x, y, hm.h); return mmToPix(...C(rx + hm.x, ry + hm.y)); });
    gc.setLineDash([6, 4]); gc.strokeStyle = '#00b7ff'; gc.lineWidth = 2; gc.beginPath();
    pts.forEach(([x, y], i) => (i ? gc.lineTo(x, y) : gc.moveTo(x, y))); gc.closePath(); gc.stroke(); gc.setLineDash([]);
    gc.fillStyle = '#00b7ff';
    const hc2 = C(hm.x, hm.y);
    gc.textAlign = 'center';                       // under its box: never on top of the bowl's label
    gc.fillText('HOME (' + Math.round(hc2[0]) + ', ' + Math.round(hc2[1]) + ')', hp[0], hp[1] + bd.back * scale + 14);
    gc.textAlign = 'left';
    // zones Rover 2 drives to - amber ring + crosshair + carpet coordinates, the Map page's style
    Object.keys(R2_ZONES).forEach((name) => {
      const [zx, zy] = C(R2_ZONES[name].x, R2_ZONES[name].y), p = mmToPix(zx, zy);
      ring(gc, p, (fixed && fixed.zone_r) || 85, '#ffbf00', 2);
      gc.beginPath(); gc.moveTo(p[0] - 5, p[1]); gc.lineTo(p[0] + 5, p[1]); gc.moveTo(p[0], p[1] - 5); gc.lineTo(p[0], p[1] + 5); gc.stroke();
      gc.fillStyle = '#ffbf00'; labelAt(gc, name + ' (' + Math.round(zx) + ', ' + Math.round(zy) + ')', p);
    });
    // the water bowl (approx.)
    if (fixed && fixed.water) {
      const [wx, wy] = C(fixed.water.x, fixed.water.y), p = mmToPix(wx, wy);
      ring(gc, p, 95, '#7fd4ff', 2); gc.fillStyle = '#7fd4ff';
      const bt = 'BOWL (' + Math.round(wx) + ', ' + Math.round(wy) + ')';   // on its LEFT: HOME + the parked rover are on its right
      gc.fillText(bt, p[0] - 95 * scale - 6 - gc.measureText(bt).width, p[1] + 4);
    }
  }
  function drawLive() {
    dc.clearRect(0, 0, cd.width, cd.height);
    const havePose = fresh(poseAt) && pose;
    // LiDAR, in the same frame (on the landmarks = the position is true)
    if (havePose && scan && fresh(scanAt)) {
      dc.fillStyle = 'rgb(240,210,255)';
      for (let i = 0; i < scan.ranges.length; i++) {
        const r = scan.ranges[i];
        if (r === null || !isFinite(r) || r < SCAN_FLOOR_M || r > scan.range_max) continue;
        const ang = scan.angle_min + i * scan.angle_increment, mm = r * 1000;
        const [wx, wy] = rot(mm * Math.cos(ang), mm * Math.sin(ang), pose.h);
        const p = mmToPix(...C(pose.x + wx, pose.y + wy));
        dc.fillRect(p[0] - 1.5, p[1] - 1.5, 3, 3);
      }
    }
    // THE PLAN (current) - a band the rover's width, like the Map page; older plans thin and grey
    const line = (pts, col, wdt, dash) => {
      if (pts.length < 2) return;
      dc.strokeStyle = col; dc.lineWidth = wdt; dc.setLineDash(dash || []); dc.lineJoin = 'round'; dc.lineCap = 'round';
      dc.beginPath(); pts.forEach(([x, y], i) => { const p = mmToPix(...C(x, y)); i ? dc.lineTo(p[0], p[1]) : dc.moveTo(p[0], p[1]); });
      dc.stroke(); dc.setLineDash([]);
    };
    route.plans.slice(0, -1).forEach((p) => line(p, 'rgba(255,255,255,.25)', 1.5, [4, 6]));
    const cur = route.plans[route.plans.length - 1];
    if (cur) {
      line(cur, 'rgba(58,240,122,.16)', 2 * body().half * scale);
      line(cur, '#3af07a', 2);
      cur.slice(1).forEach(([x, y], i) => {
        const p = mmToPix(...C(x, y)); dc.fillStyle = '#3af07a';
        dc.beginPath(); dc.arc(p[0], p[1], 5, 0, 6.2832); dc.fill();
        dc.font = 'bold 10px ui-monospace,monospace'; dc.fillText(String(i + 1), p[0] + 7, p[1] + 12);
      });
    }
    if (route.ret.length) line([pose ? [pose.x, pose.y] : route.ret[0], ...route.ret], '#7fd4ff', 2, [2, 6]);
    route.legs.forEach(([x, y], i) => {
      const p = mmToPix(...C(x, y)); dc.strokeStyle = '#d6f5c8'; dc.lineWidth = 1.5;
      dc.beginPath(); dc.arc(p[0], p[1], 6, 0, 6.2832); dc.stroke();
      dc.fillStyle = '#d6f5c8'; dc.font = 'bold 9px ui-monospace,monospace'; dc.fillText('W' + (i + 1), p[0] + 7, p[1] - 6);
    });
    // THE ROVER - its real footprint (front 200 / back 120 / half 130 around the scanner), nose mark
    if (havePose) {
      const bd = body(), p = mmToPix(...C(pose.x, pose.y));
      const ok = status && status.fix && status.fix.ok;
      dc.save(); dc.translate(p[0], p[1]); dc.rotate(-pose.h * Math.PI / 180);
      dc.fillStyle = ok ? 'rgba(58,240,122,.30)' : 'rgba(255,191,0,.25)';
      dc.strokeStyle = ok ? '#3af07a' : '#ffbf00'; dc.lineWidth = 2;
      dc.beginPath(); dc.rect(-bd.back * scale, -bd.half * scale, (bd.front + bd.back) * scale, 2 * bd.half * scale); dc.fill(); dc.stroke();
      dc.beginPath(); dc.moveTo(bd.front * scale, 0); dc.lineTo(bd.front * scale + Math.max(6, 70 * scale), 0);
      dc.strokeStyle = ok ? '#00ff88' : '#ffbf00'; dc.lineWidth = 3; dc.stroke();
      dc.restore();
    }
    absent.className = 'absent' + ((!havePose || !fresh(scanAt)) ? ' on' : '');
    if (!havePose) absent.textContent = linkErr ? ('NO POSITION - ' + linkErr)
      : linkState === 'connected' ? 'NO POSITION - connected to Rover 2, waiting for its pose (press ROBOT READY)'
      : 'NO POSITION - connecting to Rover 2 (' + linkState + ')';
    else if (!fresh(scanAt)) absent.textContent = 'LiDAR STALE - not drawn rather than frozen';
  }
  let pending = false;
  function schedule() {
    if (pending) return; pending = true;
    setTimeout(() => { pending = false; if (!dead) drawLive(); }, 85);
  }

  // ------------------------------------------------------------ camera + fusion overlay
  const FCOL = { plant: '#3af07a', obstacle: '#ffbf00', person: '#ff4b70', water: '#7fd4ff', object: '#cbd5e1' };
  function drawFused() {
    const r = camImg.getBoundingClientRect(), dpr = devicePixelRatio || 1;
    camOv.width = Math.round(r.width * dpr); camOv.height = Math.round(r.height * dpr);
    const g = camOv.getContext('2d'); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, r.width, r.height);
    if (!fused || now() - fusedAt > 2500) return;
    const sx = r.width / (fused.w || 640), sy = r.height / (fused.h || 480);
    g.font = '700 11px system-ui'; g.textBaseline = 'top';
    for (const o of fused.objects || []) {
      const [x1, y1, x2, y2] = o.box, c = FCOL[o.kind] || '#fff';
      g.strokeStyle = c; g.lineWidth = 2; g.strokeRect(x1 * sx, y1 * sy, (x2 - x1) * sx, (y2 - y1) * sy);
      const t = o.label + (o.range_mm ? ' ' + (o.range_mm / 1000).toFixed(2) + ' m' : '');
      const tw = g.measureText(t).width + 8, tx = Math.min(Math.max(0, x1 * sx), r.width - tw), ty = Math.max(0, y1 * sy - 16);
      g.fillStyle = 'rgba(5,8,14,.75)'; g.fillRect(tx, ty, tw, 16); g.fillStyle = c; g.fillText(t, tx + 4, ty + 2);
    }
  }
  let camTimer = null, camOk = 0, camFails = 0;
  function camNext(delay) {
    clearTimeout(camTimer);
    camTimer = setTimeout(() => { if (dead) return; if (document.hidden) { camNext(1000); return; } camImg.src = CAM_URL + '?t=' + now(); }, delay);
  }
  camImg.onload = () => { camOk = now(); camFails = 0; drawFused(); camNext(150); };
  camImg.onerror = () => {
    camFails += 1;
    const off = camFails >= 3 && now() - camOk > 6000;
    if (off) camLine.textContent = 'Camera offline - is Rover 2 on FPMS_Net? retrying...';
    camNext(off ? 2000 : 400);
  };
  if (withCam) camNext(0);

  // ------------------------------------------------------------ THINKING feed (plain English, the Map page's)
  const said = {};
  function think(cls, text, key, minGapS) {
    const k = key || text, t = now();
    const gap = (minGapS == null ? 30 : minGapS) * 1000;
    // the same subject inside its gap is skipped even when a number moved a little (19 -> 20 cm)
    if (said[k] && t - said[k].t < gap && (minGapS !== 0 || said[k].text === text)) return;
    said[k] = { text, t };
    const d = h('div', { class: cls }, [h('span', { class: 't', text: new Date().toLocaleTimeString([], { hour12: false }) }), text]);
    feed.append(d); while (feed.childNodes.length > 80) feed.firstChild.remove();
    feed.scrollTop = feed.scrollHeight;
  }
  function dirTxt(b) { const a = Math.abs(b); return a < 15 ? 'straight ahead' : (a > 150 ? 'behind me' : (b > 0 ? 'on my left' : 'on my right')); }
  function nearestSeen() {
    if (!scan || !fresh(scanAt)) return null;
    let best = null;
    for (let i = 0; i < scan.ranges.length; i++) {
      const r = scan.ranges[i];
      if (r === null || !isFinite(r) || r < SCAN_FLOOR_M) continue;
      if (!best || r < best[0]) best = [r, (scan.angle_min + i * scan.angle_increment) * 180 / Math.PI];
    }
    return best;
  }
  function thinkTick() {
    if (pose && fresh(poseAt)) {
      const [cx, cy] = C(pose.x, pose.y), hm = homeR2(), dh = Math.hypot(pose.x - hm.x, pose.y - hm.y);
      think('where', dh < 60 ? 'I\'m on HOME (' + Math.round(cx) + ', ' + Math.round(cy) + '), facing ' + Math.round(pose.h) + '°.'
        : 'I\'m at (' + Math.round(cx) + ', ' + Math.round(cy) + '), ' + Math.round(dh) + ' mm from HOME, facing ' + Math.round(pose.h) + '°.', 'where', 20);
    }
    const n = nearestSeen();
    if (n) think('see', 'The nearest thing my LiDAR sees is ' + Math.round(n[0] * 100) + ' cm away, ' + dirTxt(n[1]) + '.', 'near', 25);
    if (fused && now() - fusedAt < 3000) {
      const names = (fused.objects || []).filter((o) => o.kind !== 'object').map((o) => o.label + (o.range_mm ? ' ' + (o.range_mm / 1000).toFixed(1) + ' m' : ''));
      if (names.length) think('see', 'My camera sees: ' + names.join(', ') + '.', 'cam', 40);
    }
    if (status && status.lidar_blocked) think('alert', 'Something is right in front of my LiDAR - ' + status.lidar_blocked, 'lblk', 30);
    if (status && status.fix && status.fix.ok === false) think('alert', 'I can\'t match my LiDAR to the room right now (' + (status.fix.why || '?') + ').', 'nofix', 30);
    if (water.sprays != null) think('water', 'Water: ' + water.sprays + ' of ' + water.per + ' sprays used'
      + (water.sprays >= water.per ? ' - the tank is EMPTY, refill it and press TANK FULL.' : '.'), 'water', 120);
  }

  // ------------------------------------------------------------ ROS feed
  async function start(url) {
    rbUrl = url;
    try { ({ ROSLIB, ros } = await connect(url, onStatus)); }
    catch (e) { linkErr = 'rosbridge: ' + e.message; return; }
    if (dead) { release(url, onStatus); return; }
    unsubs.push(subscribe(ROSLIB, ros, '/fpms/pose/arena', 'geometry_msgs/msg/PoseStamped', (m) => {
      const q = m.pose.orientation;
      const yaw = Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)) * 180 / Math.PI;
      pose = { x: m.pose.position.x * 1000, y: m.pose.position.y * 1000, h: yaw }; poseAt = now(); schedule();
    }));
    unsubs.push(subscribe(ROSLIB, ros, '/fpms/pose/status', 'std_msgs/msg/String', (m) => {
      try { status = JSON.parse(m.data); } catch (e) { /* ignore */ }
    }));
    unsubs.push(subscribe(ROSLIB, ros, '/fpms/mission/batt_v', 'std_msgs/msg/Float32', (m) => {
      if (m.data > 3) { batt = m.data; battAt = now(); }
    }));
    if (withCam) unsubs.push(subscribe(ROSLIB, ros, '/fpms/camera/fused', 'std_msgs/msg/String', (m) => {
      try { fused = JSON.parse(m.data); fusedAt = now(); } catch (e) { /* ignore */ }
    }));
    // Rover 2's scan is /scan_lidar (Rover 1's is /scan_fixed); rosbridge drops the one that does not exist
    unsubs.push(subscribe(ROSLIB, ros, '/scan_lidar', 'sensor_msgs/msg/LaserScan', (m) => { scan = m; scanAt = now(); schedule(); }));
    unsubs.push(subscribe(ROSLIB, ros, '/scan_fixed', 'sensor_msgs/msg/LaserScan', (m) => { scan = m; scanAt = now(); schedule(); }));
    unsubs.push(subscribe(ROSLIB, ros, '/fpms/camera/detections', 'std_msgs/msg/String', (m) => {
      camAt = now();
      try { const f = JSON.parse(m.data).frames; if (f !== camFrames) { camFrames = f; camFramesAt = now(); } } catch (e) { /* ignore */ }
    }));
  }
  function onStatus(ok, detail) { linkState = ok ? 'connected' : (detail || 'connecting'); }

  const tick = setInterval(() => {                 // badge + status, 2 Hz
    const t = now();
    const ps = pose && t - poseAt < 2000;
    const fx = status && status.fix;
    const fixOk = fx && fx.ok && status.fix_age_s != null && status.fix_age_s < 3;
    pPose.textContent = !ps ? 'position --' : fixOk ? 'position: LiDAR-matched' : 'position: wheels only';
    pPose.className = 'tag ' + (!ps ? 'bad' : fixOk ? 'ok' : 'warn');
    if (batt && t - battAt < 5000) {
      const pct = Math.max(0, Math.min(100, Math.round((batt - 10.5) / 2.1 * 100)));
      pBatt.textContent = 'battery ' + batt.toFixed(1) + ' V · ' + pct + '%';
      pBatt.className = 'tag ' + (batt >= 11.4 ? 'ok' : batt >= 10.6 ? 'warn' : 'bad');
    } else { pBatt.textContent = 'battery --'; pBatt.className = 'tag'; }
    // HOME: the last HOME-mark check, as INFORMATION (operator 2026-11-21: flag only, it still runs)
    const hc = status && status.home_check;
    if (!hc) { pHome.textContent = 'HOME check --'; pHome.className = 'tag'; }
    else if (hc.lm_fail || hc.forward_mm == null) { pHome.textContent = 'HOME check: landmarks not seen'; pHome.className = 'tag'; }
    else {
      const off = Math.round(Math.hypot(hc.forward_mm, hc.left_mm));
      const age = status.home_check_age_s != null ? ' · ' + Math.round(status.home_check_age_s / 60) + ' min ago' : '';
      pHome.textContent = (hc.on_mark ? 'HOME mark: on it' : 'HOME mark: ' + off + ' mm off') + ' (at last reset' + age + ')';
      pHome.className = 'tag ' + (hc.on_mark ? 'ok' : 'warn');
      pHome.title = hc.nudge || '';
    }
    const ss = scan && t - scanAt < 4000, blk = status && status.lidar_blocked;
    pScan.textContent = blk ? 'LiDAR BLOCKED' : ss ? 'LiDAR ' + scan.ranges.length + ' beams' : 'LiDAR STALE';
    pScan.className = 'tag ' + (ss && !blk ? 'ok' : 'bad'); pScan.title = blk || '';
    const camFrozen = camAt && (t - camAt > 8000 || t - camFramesAt > 8000);
    pCam.textContent = !camAt ? 'camera --' : camFrozen ? 'camera FROZEN' : 'camera live';
    pCam.className = 'tag ' + (!camAt ? '' : camFrozen ? 'bad' : 'ok');
    bCam.style.display = camFrozen ? '' : 'none';
    camLine.textContent = !fused || t - fusedAt > 2500 ? (camOk && t - camOk < 4000 ? 'Camera live - LiDAR labels waiting...' : camLine.textContent)
      : 'Sees: ' + ((fused.objects || []).map((o) => o.label + (o.range_mm ? ' ' + (o.range_mm / 1000).toFixed(2) + ' m' : '')).join(' · ') || 'nothing it knows');
    if (ps) {
      const [cx, cy] = C(pose.x, pose.y);
      badge.textContent = 'ROVER 2  (' + Math.round(cx) + ', ' + Math.round(cy) + ')  ' + pose.h.toFixed(1) + '°'
        + (batt && t - battAt < 5000 ? '  |  battery ' + Math.max(0, Math.min(100, Math.round((batt - 10.5) / 2.1 * 100))) + '% (' + batt.toFixed(1) + ' V)' : '')
        + '\n' + (fixOk ? 'LiDAR-matched to the room' + (typeof status.score === 'number' ? ' (match ' + Math.round(status.score * 100) + '%)' : '')
          : 'wheels only - ' + ((fx && fx.why) || 'no LiDAR match'))
        + (status && status.fix_age_s != null ? '  ' + status.fix_age_s + ' s ago' : '');
    } else badge.textContent = 'ROVER 2 - ' + (linkErr || ('rosbridge ' + (rbUrl || '?') + ': ' + linkState));
    drawFused();
  }, 500);
  const thinkT = setInterval(thinkTick, 5000);

  // ------------------------------------------------------------ panel state from Cortex
  function update(full) {
    const P = (full || {}).panels || {};
    const st = P[PANEL];
    const newMap = P.map ? { site: P.map.site, homes: P.map.homes, markers: P.map.markers, arena: P.map.arena } : mapCfg;
    const relayout = JSON.stringify(newMap) !== JSON.stringify(mapCfg);
    mapCfg = newMap;
    if (st) {
      if (!fixed && st.fixed) {
        fixed = st.fixed;
        if (fixed.arena && typeof fixed.arena.x0 === 'number') OFF = [-fixed.arena.x0, -fixed.arena.y0];
        layout();
      }
      if (!rbUrl && st.rosbridge) start(st.rosbridge);
      const hs = st.handshake || {};
      const hsOk = hs.state === 'CONNECTED' && !hs.stale;
      const hsBlip = hs.state === 'LOST' && !hs.stale && (hs.state_age_s == null || hs.state_age_s < 10);
      pHs.textContent = hsOk ? 'link ' + (hs.rtt_ms != null ? hs.rtt_ms + ' ms' : 'OK') : hsBlip ? 'link reconnecting...' : 'link ' + ((hs.state || 'off').toLowerCase());
      pHs.className = 'tag ' + (hsOk ? 'ok' : hsBlip ? 'warn' : 'bad');
      const rd = st.ready || {};
      if (rd.running) { bReady.textContent = 'READY: checking...'; bReady.disabled = true; }
      else {
        bReady.disabled = false;
        const res = rd.result;
        bReady.textContent = !res ? 'ROBOT READY' : res.ready ? 'READY ✓' : 'READY ✗';
        if (res && rd.t && now() / 1000 - rd.t < 60)
          say_([...(res.did || []), ...(res.warn || []).map((w) => '⚠ ' + w)].join(' · ') || 'ready', !res.ready);
      }
    }
    if (relayout && fixed) layout();
    const M = P.mission || {};
    // WATER: the spray count, nothing else
    const a = M.auto_refill || {};
    if (typeof a.sprays === 'number') {
      water = { sprays: a.sprays, per: a.per_tank || 3, auto: a.enabled };
      const left = Math.max(0, water.per - water.sprays);
      waterBig.textContent = water.sprays + ' of ' + water.per + ' sprays used';
      waterBig.style.color = left === 0 ? '#ff4b70' : left === 1 ? '#ffbf00' : '#e8f7ff';
      waterLine.textContent = (left === 0 ? 'Tank EMPTY - refill it, then press TANK FULL. ' : left + ' spray' + (left === 1 ? '' : 's') + ' left. ')
        + 'Auto-refill ' + (a.enabled ? 'ON' : 'OFF') + '. No level sensor - the count is the gauge.';
    }
    const pf = M.preflight;
    if (pf) {
      if (pf.running) { bPre.textContent = 'PRE-FLIGHT: checking...'; bPre.disabled = true; }
      else {
        bPre.disabled = false;
        const r = pf.result;
        bPre.textContent = !r ? 'PRE-FLIGHT' : r.verdict === 'READY' ? 'PRE-FLIGHT ✓' : 'PRE-FLIGHT ✗';
        if (r) {
          const bad = (r.results || []).filter((x) => x.level !== 'PASS');
          preBox.replaceChildren(...(bad.length ? bad : [{ level: 'PASS', check: 'all', detail: (r.results || []).length + ' checks passed', fix: '' }])
            .map((x) => h('div', { style: 'color:' + (x.level === 'FAIL' ? '#ff4b70' : x.level === 'WARN' ? '#ffbf00' : '#3af07a'),
              text: x.level + ' ' + x.check + ': ' + x.detail + (x.fix ? '  → ' + x.fix : '') })));
        }
      }
    }
    const sd = M.sensor_dispatch;
    if (sd) {
      sensorsOn = !!sd.enabled;
      bAuto.textContent = 'SENSORS: ' + (sd.enabled ? 'ON' : 'OFF'); bAuto.className = sd.enabled ? 'on' : '';
      const cdM2 = (sd.cooldown && sd.cooldown.M2) || 0;
      bTimer.textContent = 'RESET M2 TIMER' + (cdM2 > 0 ? ' (' + Math.floor(cdM2 / 60) + ':' + String(Math.floor(cdM2 % 60)).padStart(2, '0') + ')' : '');
      autoWhy.textContent = sd.status + ((sd.events || []).length ? '  ·  last: ' + sd.events[sd.events.length - 1] : '');
    }
    const sl = M.sleep;
    if (sl) {
      const st = sl.state || '?';
      bDoze.className = st === 'doze' ? 'on' : ''; bDeep.className = st === 'deep' ? 'on' : '';
      const mins = sl.since ? Math.max(0, Math.floor((Date.now() / 1000 - sl.since) / 60)) : null;
      bWake.textContent = (st === 'awake' || st === '?') ? 'WAKE' : 'WAKE (' + (st === 'waking' ? 'waking after the run' : st + (mins !== null ? ' ' + mins + ' min' : '')) + ')';
    }
    const ms = M.mission || {};
    running = !!ms.running;
    if (running) startErr = null;
    prob.show(problemFrom(ms, startErr));
    for (const b of [bM1, bM2, bFirewall, bRefill, bSpray, bFill, bArmSend, ...armPresets]) b.disabled = running;
    bStop.disabled = !running;
    pRun.textContent = running ? ('running: ' + (ms.label || ms.mode) + ' ' + (ms.elapsed || 0).toFixed(0) + ' s') : 'idle';
    pRun.className = 'tag ' + (running ? 'warn' : '');
    const lines = ms.lines || [];
    const newest = lines.length ? lines[lines.length - 1].n : -1;
    if (newest !== routeSeq) { routeSeq = newest; parseRoute(lines); schedule(); }
    if (newest !== lastSeq) {
      // the rover's own voice (ROVER> / PROBLEM> lines) goes into the THINKING feed once each
      for (const l of lines) {
        if (l.n <= lastSeq) continue;
        const s = String(l.s);
        if (s.startsWith('ROVER> ')) think('do', s.slice(7), 'r' + l.n, 0);
        else if (s.startsWith('PROBLEM> ')) think('alert', s.slice(9).replace(' || FIX> ', ' - '), 'p' + l.n, 0);
        else if (/^=== (finished OK|exit|TIMED OUT|STOPPED)/.test(s)) think('mind', 'Mission ' + s.slice(4) + '.', 'e' + l.n, 0);
      }
      lastSeq = newest;
    }
  }

  // Waypoints from the mission log (R2 frame; drawn through C())
  function parseRoute(lines) {
    const Pt = (m) => [Number(m[1]), Number(m[2])];
    const hm = [homeR2().x, homeR2().y];
    const r = { plans: [], legs: [], ret: [] };
    let cur = null;
    for (const l of lines) {
      const s = String(l.s); let m;
      if ((m = s.match(/RE-PLAN \d+ of \d+, from \((-?\d+), (-?\d+)\)/))) { cur = [Pt(m)]; r.plans.push(cur); continue; }
      if ((m = s.match(/MOVE 1 +\d+ mm +to \w+ \((-?\d+), (-?\d+)\)/))) {
        if (!(cur && cur.length === 1)) { cur = [hm]; r.plans.push(cur); }
        cur.push(Pt(m)); continue;
      }
      if ((m = s.match(/MOVE 2 +\d+ mm +to \w+ \((-?\d+), (-?\d+)\)/)) && cur) { cur.push(Pt(m)); continue; }
      if ((m = s.match(/leg \d+:? .*from \((-?\d+), (-?\d+)\)/))) { r.legs.push(Pt(m)); continue; }
      if ((m = s.match(/(?:RETRACE to [\w ]+|rear toward|TO [\w ]+) \((-?\d+), (-?\d+)\)/))) {
        const q = Pt(m); if (!r.ret.some(([x, y]) => x === q[0] && y === q[1])) r.ret.push(q); }
    }
    const seen = new Set();
    r.plans = r.plans.filter((p) => { const k = JSON.stringify(p); if (seen.has(k)) return false; seen.add(k); return p.length > 1; });
    route = r;
  }

  const ro = new ResizeObserver(() => { if (fixed) layout(); }); ro.observe(box);
  think('mind', 'Rover 2 page open - everything here is in carpet mm, the same numbers as the Map page.', 'open', 0);
  if (api && api.state) update(api.state);
  return {
    update,
    destroy() {
      dead = true; clearInterval(tick); clearInterval(thinkT); clearTimeout(camTimer); ro.disconnect();
      for (const u of unsubs) { try { u(); } catch (e) { /* gone */ } }
      if (rbUrl) release(rbUrl, onStatus);
    },
  };
}
