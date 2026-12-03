/*
 * FPMS Cortex - MAP page, rebuilt 2026-10-21 from Rover 2's arena view.
 *
 * The previous page (1153 lines) was deleted outright because the rover drew
 * wrongly on it. Its root fault is worth recording:
 *
 *     const lz = ((keepout && keepout.ok && keepout.laser_yaw_deg) || 0) ...
 *
 * The scanner is mounted ASKEW by +6.0848 deg, and that line sourced the
 * correction from the keepout mask's metadata. Whenever the mask was absent or
 * not ok - which is most of the time - `lz` silently became 0 and every scan
 * point was rotated 6 deg about the rover. At 2 m that is 212 mm of error, so
 * the world appeared to swing as the rover turned. A geometric constant must
 * never arrive through an optional payload.
 *
 * WHAT IS PORTED FROM ROVER 2 (home/fpms_brain/arena.html), whose contracts
 * are the reason that page is trusted:
 *
 *  * THE ARENA IS FIXED, THE ROVER MOVES. The world is never rotated. The grid
 *    is drawn ONCE onto its own canvas on resize; only the rover, the scan and
 *    the route are redrawn.
 *
 *  * A STALENESS CONTRACT. Every value is aged in the browser from the moment
 *    it ARRIVES. No payload timestamp is trusted, because a dead publisher
 *    echoing an old stamp and a Pi/laptop clock disagreement both defeat that.
 *    Past STALE_MS a reading is greyed; a stale SCAN IS NOT DRAWN AT ALL.
 *    Rover 2's note says why: a frozen-but-plausible map "is how you trust a
 *    rover that is not there".
 *
 *  * STOP IS A TOPIC ON ITS OWN SOCKET. The main socket carries 10 Hz LiDAR and
 *    a send() queues behind whatever is already buffered. "A panic button that
 *    can be busy is not a panic button."
 *
 *  * ROSOUT AT >= WARN. ROS 2 rosbridge never sends status frames, so a
 *    rejected subscription is TOTAL SILENCE; a topics_glob rejection is logged
 *    at WARN and this is the only place it becomes visible.
 *
 * WHAT IS NOT PORTED, deliberately: Rover 2's coordinate convention
 * ("theta 0 = +Y, CLOCKWISE positive"). Rover 1's arena frame is x-right,
 * y-up, heading measured counter-clockwise with 90 deg pointing up the arena,
 * and its scan needs LASER_YAW added. Applying Rover 2's convention to Rover
 * 1's topics would rotate the world - the very fault being fixed. The geometry
 * below is Rover 1's own, as used by m3_pursuit.py and lidar_localizer.py.
 *
 * mount(root, api) -> { update(state), destroy() }
 */
const PANEL = 'map';

// -- Rover 1 geometry. Every one of these is measured, not assumed. ---------
const LASER_YAW_DEG = 6.0848;   // scanner mount offset; NEVER sourced optionally
const ARENA_W = 1300, ARENA_H = 1950;
const MAT = { x0: 170, x1: 1130, y0: 170, y1: 1780 };   // drivable box
const HOME = { x: 186, y: 245, h: 90 };   // NEW CHASSIS 2026-11-03 (was 223, 316)
const ROVER_W = 290, ROVER_L = 300;   // 290 mm wide measured (half 145)
const PAD = 140;                      // view margin, mm
const STALE_MS = 3000;
const SCAN_FLOOR_M = 0.17;            // scan_fixer's 170 mm floor

const CSS = `
.fmap{display:grid;gap:10px;grid-template-columns:auto minmax(260px,1fr) 300px;
  height:calc(100vh - 150px);min-height:460px}
@media(max-width:980px){.fmap{grid-template-columns:minmax(0,1fr);height:auto}
  .fmap .box{aspect-ratio:auto;height:62vh}}
/* 2026-11-05 operator: no black band between the arena and the buttons - the box is the carpet's own shape
   (1300 x 1950 mm + the 140 mm view margin each side), so the arena sits hard left and the space beside it
   holds what the rover SEES and THINKS */
.fmap .box{position:relative;background:#020711;border:1px solid var(--line,#28506f);
  border-radius:6px;min-height:360px;overflow:hidden;height:100%;aspect-ratio:1580/2230}
.fmap .senses{display:flex;flex-direction:column;gap:10px;min-width:0;min-height:0;overflow:hidden}
.fmap .senses .card{flex:0 0 auto}
.fmap .senses img{display:block;width:100%;border-radius:4px;background:#020711}
.fmap .views{display:grid;grid-template-columns:minmax(0,2fr) minmax(0,1fr);gap:10px;flex:0 0 auto}
.fmap .cam img{max-height:min(24vh,260px);object-fit:contain}
.fmap .therm img{width:100%;aspect-ratio:4/3;max-height:min(24vh,260px);image-rendering:pixelated;object-fit:contain}
.fmap .sline{font:500 13px/1.5 system-ui;color:#cfeaff;margin-top:6px}
.fmap .senses .think{flex:1 1 0;min-height:130px;display:flex;flex-direction:column}
.fmap .feed{flex:1;overflow:auto;font:500 14px/1.45 system-ui;color:#e8f7ff;min-height:0}
.fmap .feed div{padding:4px 0;border-bottom:1px solid rgba(40,80,111,.35)}
.fmap .feed .t{color:#7d8fa0;font:500 10px ui-monospace,monospace;margin-right:7px}
.fmap .feed .where{color:#9be7ff}.fmap .feed .see{color:#d6f5c8}.fmap .feed .heat{color:#ffb38a}
.fmap .feed .mind{color:#ffffff;font-weight:600}.fmap .feed .do{color:#ffd27a}.fmap .feed .alert{color:#ff9db1}.fmap .feed .water{color:#7fd4ff}
.fmap canvas{position:absolute;inset:0;width:100%;height:100%}
.fmap .side{display:flex;flex-direction:column;gap:10px;min-width:0;overflow:auto}
.fmap .card{background:var(--card,#071629);border:1px solid var(--line,#28506f);
  border-radius:6px;padding:10px 12px}
.fmap h3{font:700 11px/1.4 system-ui;letter-spacing:.12em;text-transform:uppercase;
  color:var(--head,#00b7ff);margin:0 0 8px;border-bottom:1px solid var(--line,#28506f);
  padding-bottom:4px}
.fmap table{width:100%;border-collapse:collapse;font:500 12px/1.7 ui-monospace,monospace}
.fmap td:first-child{color:var(--dim,#98d4ff);white-space:nowrap;padding-right:8px}
.fmap td:last-child{text-align:right;font-variant-numeric:tabular-nums}
.fmap .stale{color:#7d8fa0;text-decoration:line-through}
.fmap .bad{color:#ff4b70}.fmap .ok{color:#3af07a}.fmap .warn{color:#ffbf00}
.fmap .badge{position:absolute;left:8px;top:8px;z-index:5;
  background:rgba(4,14,26,.88);border:1px solid var(--line,#28506f);
  border-radius:4px;padding:5px 8px;font:600 11px/1.5 ui-monospace,monospace}
.fmap .absent{position:absolute;inset:0;display:none;pointer-events:none;align-items:center;
  justify-content:center;z-index:4;background:rgba(2,7,17,.72);
  color:#ff4b70;font:800 15px/1.4 system-ui;letter-spacing:.08em;text-align:center}
.fmap .absent.on{display:flex}
.fmap .runrow{display:grid;grid-template-columns:1fr 1fr;gap:6px}
/* SPEAKER card (2026-11-09) */
.fmap .spk input,.fmap .spk select{background:#071526;color:#d8ecff;border:1px solid #28506f;border-radius:4px;
  padding:5px 6px;font:500 12px ui-monospace,monospace;min-width:0;width:100%;box-sizing:border-box}
.fmap .spk input[type=range]{padding:0}
.fmap .spk .spr3{display:grid;grid-template-columns:1fr 1fr 1fr;gap:6px}
.fmap .spk button.rec{background:#3a0d18;border-color:#7a2238;color:#ff7a95}
.fmap .spk button.rec.on{background:#d0203f;color:#fff;animation:spkblink 1s infinite}
@keyframes spkblink{50%{opacity:.6}}
.fmap .site button.armed{background:#0b5d2a;border-color:#2fd47a;color:#fff}
.fmap .site .sinfo{font:600 11px/1.4 ui-monospace,monospace;color:#bfe9ff}
.fmap .spk .heard{font:500 11px/1.4 ui-monospace,monospace;color:#9fe6b0}
.fmap button{font:700 12px/1 system-ui;letter-spacing:.05em;padding:10px 8px;
  border-radius:5px;border:1px solid var(--line,#28506f);background:#0e2942;
  color:#e8f7ff;cursor:pointer}
.fmap button:hover:not(:disabled){border-color:#00b7ff}
.fmap button:disabled{opacity:.4;cursor:not-allowed}
.fmap button.go{background:#0d3a22;border-color:#1c5c3a;color:#3af07a;
  grid-column:1/-1;font-size:15px;padding:14px}
.fmap button.stop{background:#3a1220;border-color:#ff4b70;color:#ff9db1;
  grid-column:1/-1;font:800 16px/1 system-ui;padding:15px}
.fmap button.armed{background:rgba(255,191,0,.18);border-color:#ffbf00;color:#ffbf00}
.fmap .runmsg{font:500 11px/1.5 ui-monospace,monospace;color:#98d4ff;
  margin-top:6px;min-height:16px;word-break:break-word}
.fmap pre{margin:0;white-space:pre-wrap;word-break:break-word;max-height:120px;
  overflow:auto;background:#020711;border:1px solid var(--line,#28506f);
  border-radius:4px;padding:6px;font:500 10px/1.5 ui-monospace,monospace;color:#98d4ff}
`;

function h(tag, opt, kids) {
  const e = document.createElement(tag);
  const o = opt || {};
  if (o.cls) e.className = o.cls;
  if (o.text !== undefined) e.textContent = o.text;
  for (const k in (o.attr || {})) e.setAttribute(k, o.attr[k]);
  (kids || []).forEach((c) => c && e.appendChild(c));
  return e;
}

export function mount(root, api) {
  root.appendChild(h('style', { text: CSS }));
  const wrap = h('div', { cls: 'fmap' });
  root.appendChild(wrap);

  const box = h('div', { cls: 'box' });
  const cg = h('canvas');          // static: arena, grid, zones, HOME
  const cd = h('canvas');          // live: scan, rover, route
  const badge = h('div', { cls: 'badge', text: 'connecting' });
  const absent = h('div', { cls: 'absent' });
  box.append(cg, cd, badge, absent);

  const tPose = h('tbody'); const tHealth = h('tbody');
  const rosout = h('pre', { text: '' });
  // RUN controls. Every one of these goes through panel_map's backend
  // actions, so the AUTO MODE interlock (_blocked, server side) still gates
  // every drive - this page cannot move the rover on its own authority.
  const bStop = h('button', { cls: 'stop', text: '\u25a0 STOP' });
  const bAuto = h('button', { text: 'AUTO: OFF' });
  const bPlan = h('button', { text: 'PLAN M3' });
  // RUN M3 REMOVED (2026-10-25, operator): one-way drives only via the FULL
  // buttons and the chains, which always come back HOME.
  const bReset = h('button', { text: 'RESET POSE' });
  // STAGE 3: drive back to the start box from wherever M3 left the rover.
  const bPlanHome = h('button', { text: 'PLAN HOME' });
  // FULL MISSIONS (2026-10-23): there, wait 3 s, back HOME along the same route -
  // the chain a sensor alert runs, from a button. AUTO still gates it.
  const bFullM3 = h('button', { cls: 'go', text: '\u25b6 M3 FULL' });
  const bFullM1 = h('button', { cls: 'go', text: '\u25b6 M1 FULL' });
  const bPlanM1 = h('button', { text: 'PLAN M1' });
  // SET LOOK (2026-11-04, operator): carry the rover BY HAND to where it should stop at the marker,
  // press SET - the camera learns what the marker looks like from there, the rover saves it (used
  // for DOCKING ONLY). Nothing moves; afterwards carry it back to HOME and RESET POSE.
  const bLookM1 = h('button', { text: 'SET M1 LOOK' });
  const bLookM3 = h('button', { text: 'SET M3 LOOK' });
  // WATER REFILL (2026-11-04, operator: exactly like Rover 2's) - AUTO gates it, like every drive
  const bRefill = h('button', { cls: 'go', text: '\u25b6 REFILL' });
  const bTankFull = h('button', { text: 'TANK FULL' });   // 2026-11-18: the operator filled the tank by hand -> 0 of 2
  const lookImg = h('img', { style: 'display:none;width:100%;margin-top:6px;border-radius:4px' });
  // CHAINS (2026-10-25): no HOME between the markers; the water point from HOME.
  const bChainHome = h('button', { cls: 'go', text: '\u25b6 M3\u2192M1\u2192HOME' });
  const bChainWater = h('button', { cls: 'go', text: '\u25b6 M3\u2192M1\u2192WATER' });
  const bRunHome = h('button', { cls: 'go', text: '\u25b6 RUN HOME' });
  const planInfo = h('div', { cls: 'runmsg', text: 'no route yet - press PLAN M3' });
  const runMsg = h('div', { cls: 'runmsg', text: 'operator-triggered only' });
  // TRIALS (2026-10-23): every FULL mission is recorded server side; show the tally.
  const trialInfo = h('div', { cls: 'runmsg', text: '' });
  // SPEAKER (2026-11-09, operator): "on the dashboard, I can record stuff, and it says it" - the laptop microphone
  // records a line, Cortex turns it into a click-free clip, copies it to Rover 1 and the Jabra says it. Prerecorded
  // only. Zone announcements: zoneN_en + zoneN_es play by themselves on each new zone alert.
  const spName = h('input', { attr: { list: 'fmap-spk-presets', placeholder: 'name, e.g. zone3_en', maxlength: '40' } });
  const spPresets = h('datalist', { attr: { id: 'fmap-spk-presets' } },
    ['zone1_en', 'zone1_es', 'zone2_en', 'zone2_es', 'zone3_en', 'zone3_es', 'heard_en', 'heard_es', 'status_ready',
      'status_busy', 'status_refilling', 'status_low_water', 'not_now',
      // conversation (2026-11-11): hello / how are you / where are you, English + Spanish
      'hello_en', 'hello_es', 'how_en', 'how_es',
      'where_home_en', 'where_home_es', 'where_m1_en', 'where_m1_es', 'where_m3_en', 'where_m3_es',
      'where_bowl_en', 'where_bowl_es', 'where_out_en', 'where_out_es', 'where_lost_en', 'where_lost_es',
      'status_ready_es'].map(v => h('option', { attr: { value: v } })));
  const bRec = h('button', { cls: 'rec', text: '\u25cf REC' });
  const spClips = h('select');
  const bSay = h('button', { cls: 'go', text: '\u25b6 SAY IT' });
  const bHush = h('button', { text: '\u25a0 SILENCE' });
  const spVol = h('input', { attr: { type: 'range', min: '0', max: '100', step: '5', value: '70' } });
  const spVolTxt = h('div', { cls: 'runmsg', text: 'volume 70 %' });
  const bAnn = h('button', { text: 'ANNOUNCE: ON' });
  const bVoice = h('button', { text: 'VOICE: ON' });
  const bZ = [1, 2, 3].map(z => h('button', { text: 'WARN Z' + z }));
  const spMsg = h('div', { cls: 'runmsg', text: 'press REC and speak - Rover 1 repeats it. Type a name first to keep it (e.g. zone1_en)' });
  const spHeard = h('div', { cls: 'heard', text: '' });
  const spkCard = h('div', { cls: 'card spk' }, [h('h3', { text: 'speaker - record & say' }),
    h('div', { cls: 'runrow' }, [spName, bRec]), spPresets,
    h('div', { cls: 'runrow' }, [spClips, bSay]),
    h('div', { cls: 'runrow' }, [bHush, spVol]), spVolTxt,
    h('div', { cls: 'spr3' }, bZ),
    h('div', { cls: 'runrow' }, [bAnn, bVoice]), spMsg, spHeard]);
  // SITE SETUP (2026-11-09, operator: "the rover can work in ANY setup, ANY environment ... I click a coordinate on
  // the map and that's the coordinate. Not the LiDAR cluster, the actual coordinate."). SET M1/M3/BOWL arms a target;
  // the next click on the map IS that target, exactly (arena mm). HERE = where Rover 1 stands (CARRY MODE while it is
  // carried), TAPE = forward / right of HOME as it faces. The rover's site_tool.py writes ~/.fpms_zones.json.
  const siteInfo = h('div', { cls: 'sinfo', text: 'site: reading...' });
  const bSetT = { M1: h('button', { text: 'SET M1' }), M3: h('button', { text: 'SET M3' }),
                  WATER: h('button', { text: 'SET BOWL' }) };
  const bHere = h('button', { text: 'HERE (where it stands)' });
  const bCarry = h('button', { text: 'CARRY MODE: OFF' });
  const inFwd = h('input', { attr: { type: 'number', placeholder: 'forward mm', step: '1' } });
  const inRight = h('input', { attr: { type: 'number', placeholder: 'right mm (left -)', step: '1' } });
  const bTape = h('button', { text: 'TAPE SET' });
  const inSite = h('input', { attr: { type: 'text', placeholder: 'site name, e.g. forest', maxlength: '32' } });
  const bSave = h('button', { text: 'SAVE SITE' });
  const bNewOpen = h('button', { text: 'NEW OPEN SITE' });
  const bNewCarpet = h('button', { text: 'NEW CARPET SITE' });
  const selSite = h('select');
  const bLoad = h('button', { text: 'LOAD SITE' });
  const siteMsg = h('div', { cls: 'runmsg', text: 'SET M1 / SET M3 / SET BOWL, then click the exact spot on the map' });
  const siteCard = h('div', { cls: 'card spk site' }, [h('h3', { text: 'site - set the targets' }), siteInfo,
    h('div', { cls: 'spr3' }, [bSetT.M1, bSetT.M3, bSetT.WATER]),
    h('div', { cls: 'runrow' }, [bHere, bCarry]),
    h('div', { cls: 'spr3' }, [inFwd, inRight, bTape]),
    h('div', { cls: 'runrow' }, [inSite, bSave]),
    h('div', { cls: 'runrow' }, [bNewOpen, bNewCarpet]),
    h('div', { cls: 'runrow' }, [selSite, bLoad]), siteMsg]);
  const side = h('div', { cls: 'side' }, [
    h('div', { cls: 'card' }, [h('h3', { text: 'run' }),
      h('div', { cls: 'runrow' }, [bStop, bAuto, bPlan, bReset, bPlanHome, bRunHome]),
      h('div', { cls: 'runrow' }, [bFullM3, bFullM1, bPlanM1]),
      h('div', { cls: 'runrow' }, [bLookM1, bLookM3, bRefill, bTankFull]),
      h('div', { cls: 'runrow' }, [bChainHome, bChainWater]), trialInfo, runMsg, planInfo, lookImg]),
    siteCard,
    spkCard,
    h('div', { cls: 'card' }, [h('h3', { text: 'pose' }),
      h('table', {}, [tPose])]),
    h('div', { cls: 'card' }, [h('h3', { text: 'health' }),
      h('table', {}, [tHealth])]),
    h('div', { cls: 'card' }, [h('h3', { text: 'rosout (warn+)' }), rosout]),
  ]);
  // SENSES (2026-11-05 operator: "1 stereo depth image + camera 2. thermal data 3. real logs of the rover
  // thinking. Not numbers - where am I, what do I see? like Rover 2 has but better")
  const camImg = h('img', { attr: { alt: 'colour | stereo depth' } });
  const camLine = h('div', { cls: 'sline', text: 'waiting for my camera...' });
  const thermImg = h('img', { attr: { alt: 'thermal' } });
  const thermLine = h('div', { cls: 'sline', text: 'waiting for my thermal camera...' });
  const feed = h('div', { cls: 'feed' });
  const senses = h('div', { cls: 'senses' }, [
    h('div', { cls: 'views' }, [
      h('div', { cls: 'card cam' }, [h('h3', { text: 'what I see - colour | stereo depth' }), camImg, camLine]),
      h('div', { cls: 'card therm' }, [h('h3', { text: 'thermal' }), thermImg, thermLine]),
    ]),
    h('div', { cls: 'card think' }, [h('h3', { text: 'rover 1 thinking' }), feed]),
  ]);
  wrap.append(box, senses, side);

  // ---- state -------------------------------------------------------------
  let cfg = null;
  let armed = null, hoverMM = null, carryOn = false, siteSaved = '';   // site setup
  let ws = null, wsStop = null, wsUrl = null, wsOk = false;
  let pose = null, poseAt = 0;
  let camStats = null, camAt = 0, thermStats = null, thermAt = 0, cmd = null, cmdAt = 0;
  // LIVE BATTERY (operator 2026-11-13: "it should show live battery life on the dashboard") - /voltage, 3S pack
  let battV = null, battAt = 0;
  const BATT_CURVE = [[10.8, 0], [11.1, 10], [11.4, 20], [11.7, 35], [12.0, 55], [12.3, 80], [12.6, 100]];
  const battPct = (v) => {
    if (v <= BATT_CURVE[0][0]) return 0;
    for (let i = 1; i < BATT_CURVE.length; i++) {
      const [v1, p1] = BATT_CURVE[i], [v0, p0] = BATT_CURVE[i - 1];
      if (v <= v1) return Math.round(p0 + (p1 - p0) * (v - v0) / (v1 - v0));
    }
    return 100;
  };
  let score = null, scoreAt = 0;
  let scan = null, scanAt = 0, scanTimes = [];
  let zones = null;
  let plan = null, planAt = 0, planning = false;
  const warns = [];
  const gc = cg.getContext('2d');
  const dc = cd.getContext('2d');
  let scale = 1, ox = 0, oy = 0;

  const now = () => Date.now();
  const fresh = (t) => t && (now() - t) < STALE_MS;
  const mmToPix = (x, y) => [ox + x * scale, oy - y * scale];

  // ---- static layer: drawn once per resize -------------------------------
  function layout() {
    const b = box.getBoundingClientRect();
    const w = Math.max(60, Math.floor(b.width));
    const hh = Math.max(60, Math.floor(b.height));
    [cg, cd].forEach((c) => { c.width = w; c.height = hh; });
    const vb = viewBox();
    const vw = vb[2] - vb[0], vh = vb[3] - vb[1];
    scale = Math.min(w / vw, hh / vh) * 0.96;
    ox = w / 2 - ((vb[0] + vb[2]) / 2) * scale;
    oy = hh / 2 + ((vb[1] + vb[3]) / 2) * scale;
    drawStatic();
  }

  function isOpenSite() { const st = cfg && cfg.site; return !!st && st.bounds === null; }
  function viewBox() {
    if (!isOpenSite()) return [-PAD, -PAD, ARENA_W + PAD, ARENA_H + PAD];   // the carpet, exactly as before
    let x0 = HOME.x - 1500, x1 = HOME.x + 1500, y0 = HOME.y - 800, y1 = HOME.y + 2400;
    const mk = (zones && zones.markers) || {};
    Object.keys(mk).forEach((n) => {
      const z = mk[n];
      if (!z || z.x == null || n === 'M2') return;          // M2 is Rover 2's
      x0 = Math.min(x0, z.x - 500); x1 = Math.max(x1, z.x + 500);
      y0 = Math.min(y0, z.y - 500); y1 = Math.max(y1, z.y + 500);
    });
    return [x0, y0, x1, y1];
  }

  function drawStatic() {
    gc.clearRect(0, 0, cg.width, cg.height);
    if (isOpenSite()) {
      // OPEN SITE: no carpet, no edges - a 100 mm grid, 1 m lines bright, and the range limit around HOME
      const vb = viewBox();
      const g0 = mmToPix(vb[0], vb[3]), g1 = mmToPix(vb[2], vb[1]);
      gc.fillStyle = 'rgba(0,40,30,.14)';
      gc.fillRect(g0[0], g0[1], g1[0] - g0[0], g1[1] - g0[1]);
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
      const rr = Number((cfg.site || {}).range_mm) || 4000;
      const hc = mmToPix(HOME.x, HOME.y);
      gc.strokeStyle = 'rgba(255,190,0,.45)'; gc.lineWidth = 1; gc.setLineDash([8, 6]);
      gc.beginPath(); gc.arc(hc[0], hc[1], rr * scale, 0, 6.2832); gc.stroke(); gc.setLineDash([]);
      gc.fillStyle = '#00ff88'; gc.font = 'bold 10px ui-monospace,monospace'; gc.textAlign = 'center';
      gc.fillText('OPEN SITE "' + ((cfg.site || {}).name || '?') + '" - no carpet edges',
                  (g0[0] + g1[0]) / 2, g1[1] - 20);
      gc.fillText('grid 100 mm, bright = 1 m   range ' + (rr / 1000).toFixed(1) + ' m from HOME',
                  (g0[0] + g1[0]) / 2, g1[1] - 6);
      gc.textAlign = 'left';
    } else {
    const a = mmToPix(0, ARENA_H), b = mmToPix(ARENA_W, 0);
    // arena
    gc.fillStyle = 'rgba(0,55,28,.18)';
    gc.fillRect(a[0], a[1], b[0] - a[0], b[1] - a[1]);
    // 100 mm grid, every 500 brighter
    for (let x = 0; x <= ARENA_W; x += 100) {
      const p = mmToPix(x, 0);
      gc.strokeStyle = (x % 500) ? 'rgba(80,190,255,.14)' : 'rgba(80,190,255,.34)';
      gc.beginPath(); gc.moveTo(p[0], a[1]); gc.lineTo(p[0], b[1]); gc.stroke();
    }
    for (let y = 0; y <= ARENA_H; y += 100) {
      const q = mmToPix(0, y);
      gc.strokeStyle = (y % 500) ? 'rgba(80,190,255,.14)' : 'rgba(80,190,255,.34)';
      gc.beginPath(); gc.moveTo(a[0], q[1]); gc.lineTo(b[0], q[1]); gc.stroke();
    }
    // arena border + the drivable box inside it
    gc.strokeStyle = '#00ff88'; gc.lineWidth = 3;
    gc.strokeRect(a[0], a[1], b[0] - a[0], b[1] - a[1]);
    const m0 = mmToPix(MAT.x0, MAT.y1), m1 = mmToPix(MAT.x1, MAT.y0);
    gc.strokeStyle = 'rgba(0,255,136,.45)'; gc.lineWidth = 1;
    gc.setLineDash([6, 5]);
    gc.strokeRect(m0[0], m0[1], m1[0] - m0[0], m1[1] - m0[1]);
    gc.setLineDash([]);
    gc.fillStyle = '#00ff88'; gc.font = 'bold 10px ui-monospace,monospace';
    gc.textAlign = 'center';
    gc.fillText(ARENA_W + ' x ' + ARENA_H + ' mm   dashed = drivable box',
                (a[0] + b[0]) / 2, b[1] + 14);
    gc.textAlign = 'left';
    }
    // HOME
    const hp = mmToPix(HOME.x, HOME.y);
    gc.strokeStyle = '#00b7ff'; gc.lineWidth = 2;
    gc.beginPath(); gc.arc(hp[0], hp[1], Math.max(5, 90 * scale), 0, 6.2832); gc.stroke();
    gc.fillStyle = '#00b7ff'; gc.font = 'bold 10px ui-monospace,monospace';
    gc.fillText('HOME', hp[0] + 8, hp[1] - 8);
    // zones, from the rover's own survey when it has sent one
    const mk = (zones && zones.markers) || {};
    Object.keys(mk).forEach((name) => {
      const z = mk[name];
      if (!z || z.x == null) return;
      const p = mmToPix(z.x, z.y);
      const isW = name === 'WATER';
      gc.strokeStyle = isW ? '#7fd4ff' : '#ffbf00'; gc.lineWidth = 2;
      gc.beginPath(); gc.arc(p[0], p[1], Math.max(5, 85 * scale), 0, 6.2832); gc.stroke();
      gc.beginPath(); gc.moveTo(p[0] - 5, p[1]); gc.lineTo(p[0] + 5, p[1]);   // the exact point
      gc.moveTo(p[0], p[1] - 5); gc.lineTo(p[0], p[1] + 5); gc.stroke();
      gc.fillStyle = isW ? '#7fd4ff' : '#ffbf00';
      gc.fillText((isW ? 'BOWL' : name) + ' (' + Math.round(z.x) + ', ' + Math.round(z.y) + ')', p[0] + 8, p[1] - 8);
    });
  }

  // ---- live layer --------------------------------------------------------
  function drawLive() {
    dc.clearRect(0, 0, cd.width, cd.height);
    const havePose = fresh(poseAt) && pose;

    // THE SCAN. Rover 1's own projection: heading + LASER_YAW + beam angle,
    // standard convention, exactly as m3_pursuit.py and lidar_localizer.py do
    // it. A stale scan is NOT DRAWN - see the staleness contract above.
    if (havePose && scan && fresh(scanAt)) {
      const th0 = (pose.h + LASER_YAW_DEG) * Math.PI / 180;
      dc.fillStyle = 'rgb(240,210,255)';
      for (let i = 0; i < scan.ranges.length; i++) {
        const r = scan.ranges[i];
        // null / inf / 0 all mean "no return", and anything under the
        // scan_fixer floor is the rover seeing its own body.
        if (r === null || !isFinite(r) || r < SCAN_FLOOR_M || r > scan.range_max) continue;
        const ang = th0 + scan.angle_min + i * scan.angle_increment;
        const mm = r * 1000;
        const p = mmToPix(pose.x + mm * Math.cos(ang), pose.y + mm * Math.sin(ang));
        dc.fillRect(p[0] - 1.5, p[1] - 1.5, 3, 3);
      }
    }

    // THE PLAN - the exact route m3_pursuit will drive (plan.path, already in
    // arena mm, so there is nothing to re-derive). Drawn as a band the
    // rover's MEASURED width (290 mm), not a line: a line says nothing about
    // whether the rover FITS, and on this mat the gaps are a few cm wide.
    if (plan && plan.ok && plan.path && plan.path.length > 1) {
      const pts = plan.path.map((q) => mmToPix(q[0], q[1]));
      dc.lineJoin = 'round'; dc.lineCap = 'round';
      dc.beginPath();
      pts.forEach((q, i) => (i ? dc.lineTo(q[0], q[1]) : dc.moveTo(q[0], q[1])));
      dc.strokeStyle = 'rgba(58,240,122,.16)';
      dc.lineWidth = ROVER_W * scale;
      dc.stroke();
      dc.strokeStyle = '#3af07a'; dc.lineWidth = 2;
      dc.stroke();
      // the goal pose: where it stops and which way it faces
      const g = plan.goal_arena;
      if (g) {
        const gp = mmToPix(g[0], g[1]);
        dc.fillStyle = '#3af07a';
        dc.beginPath(); dc.arc(gp[0], gp[1], 5, 0, 6.2832); dc.fill();
        const gh = (g[2] || 0) * Math.PI / 180, L = Math.max(14, 120 * scale);
        dc.beginPath(); dc.moveTo(gp[0], gp[1]);
        dc.lineTo(gp[0] + L * Math.cos(gh), gp[1] - L * Math.sin(gh));
        dc.lineWidth = 3; dc.stroke();
        dc.font = 'bold 10px ui-monospace,monospace';
        dc.fillText('GOAL', gp[0] + 8, gp[1] + 14);
      }
      // the zone it is going to
      const z = plan.zone_arena;
      if (z) {
        const zp = mmToPix(z[0], z[1]);
        dc.strokeStyle = '#ffbf00'; dc.lineWidth = 2;
        dc.beginPath(); dc.arc(zp[0], zp[1], Math.max(6, 85 * scale), 0, 6.2832); dc.stroke();
      }
    }

    // THE ROVER. Only this moves. Canvas y runs down while the arena's runs
    // up, so the glyph rotates by -heading.
    if (havePose) {
      const p = mmToPix(pose.x, pose.y);
      dc.save();
      dc.translate(p[0], p[1]);
      dc.rotate(-pose.h * Math.PI / 180);
      const w = ROVER_W * scale, l = ROVER_L * scale;
      dc.fillStyle = 'rgba(58,240,122,.30)';
      dc.strokeStyle = '#3af07a'; dc.lineWidth = 2;
      // drawn in body axes: +x is forward, so the box is l along x, w across
      dc.beginPath(); dc.rect(-l / 2, -w / 2, l, w); dc.fill(); dc.stroke();
      // a nose mark, so heading is readable at a glance
      dc.beginPath(); dc.moveTo(l / 2, 0); dc.lineTo(l / 2 + Math.max(6, 70 * scale), 0);
      dc.strokeStyle = '#00ff88'; dc.lineWidth = 3; dc.stroke();
      dc.restore();
    }

    absent.className = 'absent' + ((!havePose || !fresh(scanAt)) ? ' on' : '');
    if (!havePose) absent.textContent = wsOk
      ? 'NO POSE — connected to the rover, waiting for its pose'
      : 'NO POSE — connecting to the rover (try ' + Math.max(1, wsTries) + ', retrying every 2 s)';
    else if (!fresh(scanAt)) absent.textContent = 'SCAN STALE — not drawn rather than frozen';
  }

  // ---- side tables -------------------------------------------------------
  function row(tb, k, v, cls) {
    tb.appendChild(h('tr', {}, [
      h('td', { text: k }), h('td', { cls: cls || '', text: v }),
    ]));
  }

  function hz() {
    if (scanTimes.length < 4) return null;
    const dt = (scanTimes[scanTimes.length - 1] - scanTimes[0]) / 1000;
    return dt > 0 ? (scanTimes.length - 1) / dt : null;
  }

  function drawSide() {
    tPose.replaceChildren();
    const st = fresh(poseAt) ? '' : 'stale';
    if (pose) {
      row(tPose, 'x mm', pose.x.toFixed(0), st);
      row(tPose, 'y mm', pose.y.toFixed(0), st);
      row(tPose, 'heading', pose.h.toFixed(1) + '°', st);
      const d = Math.hypot(pose.x - HOME.x, pose.y - HOME.y);
      row(tPose, 'from HOME', d.toFixed(0) + ' mm', d < 60 ? 'ok' : 'warn');
    } else {
      row(tPose, 'pose', 'none', 'bad');
    }
    row(tPose, 'match', score == null ? 'none'
      : score.toFixed(3), score == null ? 'bad'
      : (score >= 0.9 ? 'ok' : (score >= 0.75 ? 'warn' : 'bad')));

    tHealth.replaceChildren();
    row(tHealth, 'rosbridge', wsOk ? 'up' : 'connecting (try ' + Math.max(1, wsTries) + ')', wsOk ? 'ok' : 'bad');
    const f = hz();
    row(tHealth, 'scan', f == null ? 'none' : f.toFixed(1) + ' Hz',
        f == null ? 'bad' : (f >= 8 ? 'ok' : 'warn'));
    row(tHealth, 'scan age',
        scanAt ? ((now() - scanAt) / 1000).toFixed(1) + ' s' : '--',
        fresh(scanAt) ? 'ok' : 'bad');
    const battFresh = battAt && (now() - battAt) < 6000;
    row(tHealth, 'battery', battV == null ? 'no reading yet'
      : battPct(battV) + '%  (' + battV.toFixed(2) + ' V)' + (battFresh ? '' : ' - stale'),
      battV == null || !battFresh ? 'bad' : (battV >= 11.8 ? 'ok' : (battV >= 11.3 ? 'warn' : 'bad')));
    row(tHealth, 'laser yaw', LASER_YAW_DEG.toFixed(4) + '° (constant)', 'ok');
    row(tHealth, 'auto mode',
        (cfg && cfg.auto && cfg.auto.on) ? 'ON' : 'OFF',
        (cfg && cfg.auto && cfg.auto.on) ? 'warn' : 'ok');
    badge.textContent = (pose
      ? '(' + pose.x.toFixed(0) + ', ' + pose.y.toFixed(0) + ')  '
        + pose.h.toFixed(1) + '°'
      : 'no pose')
      + (battV == null ? '' : '   |   battery ' + battPct(battV) + '% (' + battV.toFixed(1) + ' V)');
    rosout.textContent = warns.slice(0, 8).join('\n') || '(nothing at warn or above)';
  }

  function drawArmed() {
    if (!armed || !hoverMM) return;
    const p = mmToPix(hoverMM[0], hoverMM[1]);
    dc.strokeStyle = '#2fd47a'; dc.lineWidth = 1.5;
    dc.beginPath(); dc.moveTo(p[0] - 14, p[1]); dc.lineTo(p[0] + 14, p[1]);
    dc.moveTo(p[0], p[1] - 14); dc.lineTo(p[0], p[1] + 14); dc.stroke();
    dc.beginPath(); dc.arc(p[0], p[1], Math.max(5, 85 * scale), 0, 6.2832); dc.stroke();
    dc.fillStyle = '#2fd47a'; dc.font = 'bold 11px ui-monospace,monospace';
    dc.fillText((armed === 'WATER' ? 'BOWL' : armed) + ' (' + Math.round(hoverMM[0]) + ', ' + Math.round(hoverMM[1]) + ')',
                p[0] + 12, p[1] - 12);
  }
  function draw() { drawLive(); drawArmed(); drawSide(); syncButtons(); }

  // ---- rosbridge: main socket + a dedicated STOP socket ------------------
  // ALWAYS CONNECTING (2026-10-25, operator: "it should ALWAYS attempt to
  // connect"). The 500 ms tick calls ensure(), which reopens a socket that is
  // closed, stuck connecting for 15 s, or open but silent for 10 s (a link that
  // died without a close frame never fires onclose). Not shorter: over the
  // lossy hotspot a handshake measured 3.2 s, and a 6 s limit killed every
  // handshake that would have succeeded - it never connected at all. It never gives up and
  // never needs a page reload. The old connect() returned early while the URL
  // was unchanged, so one dead socket froze the live view until a reload.
  let wantUrl = null, wsTry = 0, wsTries = 0, wsMsgAt = 0, wsOpenAt = 0, stopTry = 0;
  function connect(url) { if (url) wantUrl = url; ensure(); }
  function ensure() {
    if (!wantUrl) return;
    const t = now();
    const st = ws ? ws.readyState : 3;
    const stuck = st === 0 && t - wsTry > 15000;
    const silent = st === 1 && t - Math.max(wsMsgAt, wsOpenAt) > 10000;
    if (wantUrl === wsUrl && st <= 1 && !stuck && !silent) {
      // Main socket healthy: keep the STOP socket alive too.
      if ((!wsStop || wsStop.readyState > 1) && t - stopTry > 2000) openStop();
      return;
    }
    if (t - wsTry < 2000) return;
    wsTry = t; wsTries += 1;
    if (wsOk) { wsOk = false; draw(); }
    // The STOP socket is KEPT while only the main one is replaced (review: both
    // went down together, and a STOP pressed during the handshake went nowhere).
    const urlChanged = wsUrl !== wantUrl;
    wsUrl = wantUrl;
    try { if (ws) ws.close(); } catch (e) { /* gone */ }
    ws = null;
    if (urlChanged || !wsStop || wsStop.readyState > 1) {
      try { if (wsStop) wsStop.close(); } catch (e) { /* gone */ }
      wsStop = null;
    }
    let s;
    try { s = new WebSocket(wsUrl); } catch (e) { warns.unshift('socket: ' + e.message); return; }
    ws = s;
    s.onopen = () => {
      if (s !== ws) { try { s.close(); } catch (e) { /* gone */ } return; }
      wsOk = true; wsOpenAt = now(); wsTries = 0;
      const sub = (topic, type, throttle) => s.send(JSON.stringify(
        { op: 'subscribe', topic, type, throttle_rate: throttle || 100 }));
      sub((cfg && cfg.pose_topic) || '/fpms/arena_pose', 'geometry_msgs/msg/PoseStamped');
      sub('/fpms/lidar_pose_score', 'std_msgs/msg/Float32');
      sub((cfg && cfg.scan_topic) || '/scan_fixed', 'sensor_msgs/msg/LaserScan', 150);
      // The ONLY way a rejected subscription ever becomes visible here.
      sub('/rosout', 'rcl_interfaces/msg/Log', 500);
      // SENSES: throttled - pictures for a person, not a control loop
      sub('/camera/preview/compressed', 'sensor_msgs/msg/CompressedImage', 400);
      sub('/camera/preview/stats', 'std_msgs/msg/String', 1000);
      sub('/thermal/image/compressed', 'sensor_msgs/msg/CompressedImage', 500);
      sub('/thermal/stats', 'std_msgs/msg/Float32MultiArray', 1000);
      sub('/cmd_vel', 'geometry_msgs/msg/Twist', 200);
      sub('/voltage', 'std_msgs/msg/Float32', 1000);
      draw();
    };
    // A replaced socket's late close must not mark the new one down.
    s.onclose = () => { if (s === ws) { wsOk = false; draw(); } };
    s.onerror = () => { if (s === ws) { wsOk = false; draw(); } };
    s.onmessage = (ev) => {
      if (s !== ws) return;
      wsMsgAt = now();
      let m; try { m = JSON.parse(ev.data); } catch (e) { return; }
      if (m.op !== 'publish') return;
      const t = now();
      if (m.topic === '/camera/preview/compressed') {
        if (m.msg && m.msg.data) {
          camImg.src = 'data:image/' + (String(m.msg.format || '').indexOf('png') >= 0 ? 'png' : 'jpeg') + ';base64,' + m.msg.data;
          camAt = t;
        }
        return;
      }
      if (m.topic === '/camera/preview/stats') { try { camStats = JSON.parse(m.msg.data); } catch (e) { /* keep */ } return; }
      if (m.topic === '/thermal/image/compressed') {
        if (m.msg && m.msg.data) { thermImg.src = 'data:image/png;base64,' + m.msg.data; thermAt = t; }
        return;
      }
      if (m.topic === '/thermal/stats') { thermStats = m.msg.data; return; }
      if (m.topic === '/cmd_vel') { cmd = m.msg; cmdAt = t; return; }
      if (m.topic === '/voltage') { battV = Number(m.msg.data); battAt = t; return; }
      if (m.topic === '/fpms/lidar_pose_score') { score = m.msg.data; scoreAt = t; }
      else if (m.topic === '/rosout') {
        if ((m.msg.level || 0) >= 30) {
          warns.unshift((m.msg.name || '?') + ': ' + (m.msg.msg || ''));
          if (warns.length > 40) warns.pop();
        }
      } else if (m.topic === ((cfg && cfg.scan_topic) || '/scan_fixed')) {
        scan = m.msg; scanAt = t;
        scanTimes.push(t); if (scanTimes.length > 20) scanTimes.shift();
      } else if (m.msg && m.msg.pose) {
        const p = m.msg.pose, q = p.orientation;
        pose = { x: p.position.x, y: p.position.y,
                 h: Math.atan2(2 * (q.w * q.z + q.x * q.y),
                               1 - 2 * (q.y * q.y + q.z * q.z)) * 180 / Math.PI };
        poseAt = t;
      }
      draw();
    };
    // Second socket, used for nothing but stopping. See the contract above.
    if (!wsStop) openStop();
  }
  function openStop() {
    stopTry = now();
    let s;
    try { s = new WebSocket(wsUrl); } catch (e) { return; }
    wsStop = s;
    // ADVERTISE ON OPEN (review): on a fresh socket an advertise sent together
    // with the first publish can lose that publish before the topic is matched.
    s.onopen = () => {
      if (s !== wsStop) return;
      rosAdvertise(s, '/fpms/stop', 'std_msgs/msg/Bool');
      rosAdvertise(s, '/fpms/pose/reset', 'std_msgs/msg/String');
    };
  }

  // ---- run controls ------------------------------------------------------
  let busy = false;
  function syncButtons() {
    const on = !!(cfg && cfg.auto && cfg.auto.on);
    bAuto.textContent = 'AUTO: ' + (on ? 'ON' : 'OFF');
    bAuto.className = on ? 'armed' : '';
    // RUN is greyed while AUTO is off so the reason is visible on the button;
    // the backend refuses it anyway, which is the real interlock.
    // NOT disabled when AUTO is off. A greyed button swallows the click with
    // no message, and on 2026-10-21 that made the operator believe M3 was
    // running when nothing had been sent at all. It stays clickable and says
    // why instead; the backend interlock still refuses the drive regardless.
    bPlan.disabled = busy;
    bRunHome.disabled = busy;
    bRunHome.style.opacity = on ? '' : '.55';
    bPlanHome.disabled = busy;
    bLookM1.disabled = busy;
    bLookM3.disabled = busy;
    bRefill.disabled = busy;
    bRunHome.title = on ? 'back off the marker and drive HOME now' : 'turn AUTO on first - the interlock blocks drives';
    for (const b of [bFullM3, bFullM1, bChainHome, bChainWater]) {
      b.disabled = busy;
      b.style.opacity = on ? '' : '.55';
      b.title = on ? 'there, wait 3 s, back HOME' : 'turn AUTO on first - the interlock blocks drives';
    }
    bPlanM1.disabled = busy;
  }
  async function act(action, params, label) {
    if (!api.call) { runMsg.textContent = 'this Cortex build has no api.call'; return; }
    busy = true; syncButtons();
    runMsg.textContent = label + ': sent ' + new Date().toLocaleTimeString();
    try {
      const r = await api.call(PANEL, action, params || {});
      runMsg.textContent = label + ': ' + ((r && (r.final || r.detail || r.why))
        || (r && r.auto !== undefined ? 'auto ' + (r.auto ? 'ON' : 'OFF') : 'done'));
      if (r && r.auto !== undefined) cfg = Object.assign({}, cfg, { auto: { on: !!r.auto } });
    } catch (e) {
      // api.call throws on ok:false and hangs the payload on err.result.
      const why = (e && e.result && (e.result.why || e.result.error)) || (e && e.message) || 'failed';
      runMsg.textContent = label + ': REFUSED - ' + why;
    } finally {
      busy = false; syncButtons();
    }
  }
  bAuto.onclick = () => act('auto', { on: !(cfg && cfg.auto && cfg.auto.on) }, 'AUTO');
  // rosbridge needs a topic ADVERTISED before it will accept a publish;
  // an unadvertised publish can be dropped silently. The first STOP button
  // did exactly that, so the fast half of STOP may never have arrived.
  // Remembered PER SOCKET (2026-10-25): sockets are now replaced on every
  // reconnect, and a fresh socket that skipped the advertise would drop STOP.
  const advertised = new WeakMap();
  function rosAdvertise(sock, topic, type) {
    if (!sock || sock.readyState !== 1) return false;
    if (!advertised.has(sock)) advertised.set(sock, new Set());
    if (!advertised.get(sock).has(topic)) {
      sock.send(JSON.stringify({ op: 'advertise', topic, type }));
      advertised.get(sock).add(topic);
    }
    return true;
  }
  function rosPublish(sock, topic, type, msg) {
    if (!rosAdvertise(sock, topic, type)) return false;
    sock.send(JSON.stringify({ op: 'publish', topic, msg }));
    return true;
  }

  async function doPlan(target) {
    target = (typeof target === 'string') ? target : 'M3';
    if (planning || !api.call) return;
    planning = true; bPlan.disabled = true; bPlanHome.disabled = true;
    planInfo.textContent = 'planning ' + target + '... (surveys the arena, ~15 s)';
    try {
      const r = await api.call(PANEL, 'plan', { target: target });
      plan = r; planAt = Date.now();
      const pth = (r && r.path) || [];
      let L = 0;
      for (let i = 1; i < pth.length; i++)
        L += Math.hypot(pth[i][0] - pth[i - 1][0], pth[i][1] - pth[i - 1][1]);
      const s0 = pth[0], g0 = pth[pth.length - 1];
      const straight = (s0 && g0) ? Math.hypot(g0[0] - s0[0], g0[1] - s0[1]) : 0;
      planInfo.textContent = 'ROUTE ' + L.toFixed(0) + ' mm  (straight line '
        + straight.toFixed(0) + ', +' + (straight ? (100 * (L - straight) / straight).toFixed(1) : '?')
        + '%)   turn ' + (r.turn_deg != null ? r.turn_deg.toFixed(1) : '?') + '\u00b0 first'
        + (r.backoff_mm ? '   after backing off ' + r.backoff_mm.toFixed(0) + ' mm' : '')
        + (r.mode === 'legs' ? '   (' + r.legs + ' straight legs)' : '')
        + '   -> ' + target;
      planInfo.style.color = '#3af07a';
    } catch (e) {
      plan = (e && e.result) || null;
      const why = (e && e.result && (e.result.why || e.result.error)) || (e && e.message) || 'failed';
      planInfo.textContent = 'NO ROUTE - ' + why;
      planInfo.style.color = '#ff4b70';
    } finally {
      planning = false; bPlan.disabled = false; bPlanHome.disabled = false; draw();
    }
  }
  bPlan.onclick = () => doPlan('M3');
  bPlanHome.onclick = () => doPlan('HOME');
  bPlanM1.onclick = () => doPlan('M1');
  function fullMission(target) {
    if (!(cfg && cfg.auto && cfg.auto.on)) {
      runMsg.textContent = target + ' FULL NOT SENT - press AUTO first (it must turn amber)';
      runMsg.style.color = '#ffbf00';
      return;
    }
    runMsg.style.color = '';
    act('mission', { target: target }, target + ' FULL').then(() => { plan = null; draw(); });
  }
  bFullM3.onclick = () => fullMission('M3');
  function chain(key, label) {
    if (!(cfg && cfg.auto && cfg.auto.on)) {
      runMsg.textContent = label + ' NOT SENT - press AUTO first (it must turn amber)';
      runMsg.style.color = '#ffbf00';
      return;
    }
    runMsg.style.color = '';
    act('chain', { chain: key }, label).then(() => { plan = null; draw(); });
  }
  bChainHome.onclick = () => chain('M3M1HOME', 'M3>M1>HOME');
  bChainWater.onclick = () => chain('M3M1WATER', 'M3>M1>WATER');
  bFullM1.onclick = () => fullMission('M1');
  async function setLook(target) {
    const label = 'SET ' + target + ' LOOK';
    const st = ((cfg && cfg.dispatch) || {}).state || 'idle';
    if (st.indexOf('idle') !== 0) {
      runMsg.textContent = label + ' refused - a mission is running (' + st + '). STOP first.';
      runMsg.style.color = '#ff4b70';
      return;
    }
    if (!window.confirm(label + ': is Rover 1 placed BY HAND where it should stop at ' + target +
        ', nose to the marker, and still? Nothing will move. Afterwards carry it back to HOME and press RESET POSE.')) {
      return;
    }
    if (!api.call) { runMsg.textContent = 'this Cortex build has no api.call'; return; }
    busy = true; syncButtons();
    runMsg.style.color = '';
    runMsg.textContent = label + ': the camera is looking (~10 s) - keep it still';
    try {
      const r = await api.call(PANEL, 'set_look', { target: target });
      runMsg.textContent = (r && (r.final || r.why)) || (label + ': done');
      runMsg.style.color = (r && r.warn) ? '#ffb020' : '#5be37d';
      if (r && r.thumb) { lookImg.src = r.thumb; lookImg.style.display = ''; }
    } catch (e) {
      const why = (e && e.result && (e.result.why || e.result.error)) || (e && e.message) || 'failed';
      runMsg.textContent = label + ': NOT SAVED - ' + why;
      runMsg.style.color = '#ff4b70';
    } finally {
      busy = false; syncButtons();
    }
  }
  bLookM1.onclick = () => setLook('M1');
  bLookM3.onclick = () => setLook('M3');
  bTankFull.onclick = () => {
    if (!window.confirm('TANK FULL: did you fill Rover 1\'s tank by hand? The spray count goes to 0 of 2 - no refill until 2 more sprays.')) return;
    runMsg.style.color = '';
    act('water_full', {}, 'TANK FULL');
  };
  bRefill.onclick = () => {
    // 2026-11-17 operator: a manual refill runs AT ANY TIME - full or not, AUTO on or off (queued behind a mission)
    if (!window.confirm('REFILL: is Rover 1 square on HOME with the water bowl to its RIGHT? It turns right, drives to the bowl, refills ~1 s and comes back. (A running mission finishes first.)')) {
      return;
    }
    runMsg.style.color = '';
    act('refill', {}, 'REFILL');
  };
  bRunHome.onclick = () => {
    if (!(cfg && cfg.auto && cfg.auto.on)) {
      runMsg.textContent = 'RUN HOME NOT SENT - press AUTO first (it must turn amber)';
      runMsg.style.color = '#ffbf00';
      return;
    }
    runMsg.style.color = '';
    act('drive', { target: 'HOME' }, 'RUN HOME').then(() => { plan = null; draw(); });
  };
  bReset.onclick = () => {
    // fpms_pose_r1 listens on /fpms/pose/reset: "home" means the rover IS on
    // HOME right now - the pose snaps there and the room is learned again from
    // where it stands. INTERLOCK (2026-10-25 review): pressed mid-mission it put
    // the pose ~1.6 m off and HOME then retraced from a false pose - refused
    // while a mission runs, and it asks first.
    const st = ((cfg && cfg.dispatch) || {}).state || 'idle';
    if (st.indexOf('idle') !== 0) {
      runMsg.textContent = 'RESET POSE refused - a mission is running (' + st + '). STOP first.';
      runMsg.style.color = '#ff4b70';
      return;
    }
    if (!window.confirm('RESET POSE: is Rover 1 ON HOME, squared up, and will it stay STILL for ~3 s while it learns the room?')) {
      return;
    }
    carryOn = false; bCarry.textContent = 'CARRY MODE: OFF'; bCarry.classList.remove('armed');   // reset ends carry
    const s2 = (wsStop && wsStop.readyState === 1) ? wsStop : ws;
    const ok = rosPublish(s2, '/fpms/pose/reset', 'std_msgs/msg/String', { data: 'home' });
    runMsg.textContent = ok ? 'RESET POSE: sent - on HOME, learning the room: keep it STILL ~3 s'
                            : 'RESET POSE: not sent - no rosbridge connection';
    runMsg.style.color = ok ? '' : '#ff4b70';
    plan = null; planInfo.textContent = 'pose reset - press PLAN M3 again';
    planInfo.style.color = '';
  };
  bStop.onclick = () => {
    // Rover 2's contract: STOP rides its OWN socket, because the main one is
    // carrying 10 Hz LiDAR and a send queued behind it is a stop that waits.
    // Then the backend cuts the stack. Both, in that order: the STM32 LATCHES
    // its last motor command, so cutting the stack alone is not a stop.
    const s2 = (wsStop && wsStop.readyState === 1) ? wsStop : ws;
    let fast = false;
    try { fast = rosPublish(s2, '/fpms/stop', 'std_msgs/msg/Bool', { data: true }); }
    catch (e) { /* fall through to the backend stop */ }
    // said out loud (review): during a reconnect there is no socket and the fast
    // half silently did not go - the backend stop alone is ~1 s slower
    act('power', { state: 'off' }, fast ? 'STOP' : 'STOP (fast stop NOT sent - no rover link; backend stop only)');
  };

  // ---- SPEAKER --------------------------------------------------------------
  async function spk(action, params, label) {
    if (!api.call) { spMsg.textContent = 'this Cortex build has no api.call'; return null; }
    try {
      const r = await api.call(PANEL, action, params || {});
      spMsg.textContent = label + ': ' + ((r && (r.detail || r.why)) || 'done');
      return r;
    } catch (e) {
      spMsg.textContent = label + ': NOT done - ' + ((e && e.result && (e.result.why || e.result.error)) || (e && e.message) || 'failed');
      return null;
    }
  }
  let rec = null, recStream = null, recChunks = [], recTimer = null;
  bRec.onclick = async () => {
    if (rec && rec.state === 'recording') { rec.stop(); return; }
    // 2026-11-09 operator: "I want to record, say something, and it repeats" - no name needed (my_recording,
    // overwritten each time); a typed name keeps the clip (zone1_en ...)
    const name = (spName.value || '').trim() || 'my_recording';
    if (!/^[A-Za-z0-9_-]{1,40}$/.test(name)) {
      spMsg.textContent = 'names: letters, digits, _ and - only (e.g. zone3_en) - or leave it empty for a quick test';
      return;
    }
    if (!(navigator.mediaDevices && window.MediaRecorder)) { spMsg.textContent = 'this browser cannot record'; return; }
    try {
      recStream = await navigator.mediaDevices.getUserMedia({ audio: { echoCancellation: true, noiseSuppression: true } });
    } catch (e) {
      spMsg.textContent = 'no microphone: ' + ((e && e.message) || e);
      return;
    }
    recChunks = [];
    rec = new MediaRecorder(recStream);
    rec.ondataavailable = (ev) => { if (ev.data && ev.data.size) recChunks.push(ev.data); };
    // AUTO-STOP: it stops by itself ~1.2 s after you stop talking (level relative to the room's own noise floor,
    // so the laptop mic's low gain does not matter); nothing heard in 10 s = stop and say so
    let ac = null, vadTimer = null, heardMs = 0;
    try {
      ac = new (window.AudioContext || window.webkitAudioContext)();
      const an = ac.createAnalyser();
      an.fftSize = 1024;
      ac.createMediaStreamSource(recStream).connect(an);
      const buf = new Float32Array(an.fftSize);
      let floor = null, quietMs = 0, last = Date.now();
      const t0 = last;
      vadTimer = setInterval(() => {          // REAL elapsed time: a background tab runs timers at 1 Hz
        if (!rec || rec.state !== 'recording') return;
        const now = Date.now(), dt = Math.min(1000, now - last);
        last = now;
        an.getFloatTimeDomainData(buf);
        let e = 0;
        for (let i = 0; i < buf.length; i++) e += buf[i] * buf[i];
        const rms = Math.sqrt(e / buf.length);
        floor = floor === null ? rms : (rms < floor ? rms : floor + (rms - floor) * 0.005);
        const talking = rms > Math.max(floor * 4, 0.004);
        if (talking) { heardMs += dt; quietMs = 0; } else if (heardMs >= 300) { quietMs += dt; }
        if (heardMs >= 300 && quietMs >= 1200) rec.stop();
        else if (heardMs < 300 && now - t0 > 10000) rec.stop();
      }, 50);
    } catch (e) { /* no WebAudio: STOP REC / the 60 s limit still end it */ }
    rec.onstop = async () => {
      clearTimeout(recTimer);
      clearInterval(vadTimer);
      try { if (ac) ac.close(); } catch (e) { /* gone */ }
      recStream.getTracks().forEach(t => t.stop());
      bRec.textContent = '\u25cf REC'; bRec.classList.remove('on');
      const blob = new Blob(recChunks, { type: rec.mimeType || 'audio/webm' });
      const b64 = await new Promise((res) => {
        const fr = new FileReader();
        fr.onload = () => res(String(fr.result).split(',')[1] || '');
        fr.readAsDataURL(blob);
      });
      if (heardMs < 300) {
        spMsg.textContent = 'heard nothing - is the microphone on? Press REC and speak again';
        return;
      }
      spMsg.textContent = 'sending "' + name + '" to Rover 1...';
      await spk('speak_upload', { name, data: b64, play: true }, 'REC ' + name);
    };
    rec.start();
    bRec.textContent = '\u25a0 STOP REC'; bRec.classList.add('on');
    spMsg.textContent = 'recording "' + name + '" - speak now; it stops by itself when you stop talking (or press STOP REC)';
    recTimer = setTimeout(() => { if (rec && rec.state === 'recording') rec.stop(); }, 60000);
  };
  bSay.onclick = () => { if (spClips.value) spk('speak', { clip: spClips.value }, 'SAY ' + spClips.value); };
  bHush.onclick = () => spk('speak_stop', {}, 'SILENCE');
  let volDrag = false;
  spVol.oninput = () => { volDrag = true; spVolTxt.textContent = 'volume ' + spVol.value + ' %'; };
  spVol.onchange = async () => { await spk('speak_volume', { volume: Number(spVol.value) }, 'VOLUME'); volDrag = false; };
  bAnn.onclick = () => spk('speak_announce', { on: !(cfg && cfg.speaker && cfg.speaker.announce) }, 'ANNOUNCE');
  bVoice.onclick = () => spk('voice_event', { on: !(cfg && cfg.speaker && cfg.speaker.voice_on) }, 'VOICE');
  bZ.forEach((b, i) => { b.onclick = () => spk('speak_zone', { zone: i + 1 }, 'WARN ZONE ' + (i + 1)); });
  function syncSpeaker(sp) {
    if (!sp) return;
    const clips = sp.clips || [];
    const cur = spClips.value;
    const have = Array.from(spClips.options).map(o => o.value).join('|');
    if (have !== clips.join('|')) {
      spClips.replaceChildren(...clips.map(c => h('option', { text: c, attr: { value: c } })));
      if (clips.includes(cur)) spClips.value = cur;
    }
    if (!volDrag && sp.volume !== undefined) { spVol.value = String(sp.volume); spVolTxt.textContent = 'volume ' + sp.volume + ' %'; }
    bAnn.textContent = 'ANNOUNCE: ' + (sp.announce ? 'ON' : 'OFF');
    bVoice.textContent = 'LISTENING: ' + (sp.voice_on ? 'ON' : 'OFF');
    const hd = (sp.heard || []).slice(-3).reverse();
    spHeard.textContent = hd.length ? hd.map(x => x[0] + '  heard "' + x[1] + '"' + (x[2] ? ' -> ' + x[2] : '')).join('\n') : '';
    spHeard.style.whiteSpace = 'pre-line';
  }

  // ---- ROVER 1 THINKING (2026-11-05) -------------------------------------
  // First-person, in words: WHERE am I, WHAT do I see (LiDAR, stereo camera, thermal), WHAT am I doing and WHY
  // (the dispatcher's own decisions, translated). A line is added only when it changes, so the feed reads like
  // a mind, not a meter. Distances are rounded to 10 cm / 0.1 m, temperatures to whole degrees.
  const lastSaid = {}, saidAt = {};
  function say(cls, text, key, minGap) {
    const k = key || cls;
    if (lastSaid[k] === text) return;
    if (minGap && saidAt[k] && now() - saidAt[k] < minGap) return;
    lastSaid[k] = text; saidAt[k] = now();
    const d = new Date();
    const row = h('div', {}, [h('span', { cls: 't', text: d.toTimeString().slice(0, 8) }), h('span', { cls, text })]);
    feed.prepend(row);
    while (feed.childNodes.length > 120) feed.removeChild(feed.lastChild);
  }
  const cmTxt = (mm) => (mm < 1000 ? 'about ' + Math.max(10, Math.round(mm / 100) * 10) + ' cm'
                                  : 'about ' + (Math.round(mm / 100) / 10).toFixed(1) + ' m');
  function dirTxt(b) {            // bearing from the nose, degrees, + = left
    const a = Math.abs(b);
    if (a <= 20) return 'straight ahead';
    if (a <= 65) return b > 0 ? 'ahead to my left' : 'ahead to my right';
    if (a <= 115) return b > 0 ? 'on my left' : 'on my right';
    if (a <= 160) return b > 0 ? 'behind me on the left' : 'behind me on the right';
    return 'right behind me';
  }
  function whereNow() {
    if (!pose || !fresh(poseAt)) return 'I can\u2019t tell where I am - no position from my LiDAR right now.';
    if (score != null && fresh(scoreAt) && score < 0.45) {
      return 'I\u2019m not sure where I am - the room doesn\u2019t match my map well right now.';
    }
    const hm = ((cfg && cfg.homes) || {}).rover1 || { x: 186, y: 245 };
    const dh = Math.hypot(pose.x - hm.x, pose.y - hm.y);
    let hd = ((pose.h - 90 + 540) % 360) - 180;
    if (dh < 140) {
      return 'I\u2019m on HOME' + (Math.abs(hd) <= 10 ? ', facing the arena.' : ', turned ' + (hd > 0 ? 'left' : 'right')
        + ' of the arena.');
    }
    const mk = (cfg && cfg.markers) || {};
    let best = null;
    for (const n of ['M1', 'M2', 'M3']) {
      const z = mk[n];
      if (!z) continue;
      const d = Math.hypot(pose.x - z.x, pose.y - z.y);
      if (!best || d < best.d) best = { n, d, z };
    }
    if (best && best.d < 480) return 'I\u2019m at ' + best.n + ', ' + cmTxt(best.d) + ' from it.';
    if (best) {
      const b = (Math.atan2(best.z.y - pose.y, best.z.x - pose.x) * 180 / Math.PI) - pose.h;
      const bb = ((b + 540) % 360) - 180;
      return 'I\u2019m out on the carpet, ' + cmTxt(Math.min(dh, best.d)) + ' from ' + (dh < best.d ? 'HOME' : best.n)
        + (dh < best.d ? '' : ' (' + dirTxt(bb) + ')') + '.';
    }
    return 'I\u2019m out on the carpet, ' + cmTxt(dh) + ' from HOME.';
  }
  function seeNow() {
    if (!scan || !fresh(scanAt) || !pose) return null;
    const best = {};               // the closest return in each direction word
    let ahead = null;
    const r = scan.ranges || [];
    for (let i = 0; i < r.length; i++) {
      const v = r[i];
      if (!(v > SCAN_FLOOR_M) || !isFinite(v)) continue;
      let b = (scan.angle_min + i * scan.angle_increment) * 180 / Math.PI + LASER_YAW_DEG;
      b = ((b + 540) % 360) - 180;
      const w = dirTxt(b);
      if (!best[w] || v < best[w]) best[w] = v;
      if (Math.abs(b) <= 15 && (!ahead || v < ahead)) ahead = v;
    }
    const near = Object.entries(best).sort((p, q) => p[1] - q[1]);
    if (!near.length) return 'My LiDAR sees nothing around me.';
    const one = (e) => e[0] + ' (' + cmTxt(e[1] * 1000) + ')';
    let t = (near[0][1] < 0.35 ? 'Something is very close: ' : 'Closest to me: ') + one(near[0])
      + (near.length > 1 && near[1][1] < near[0][1] + 0.25 ? ' and ' + one(near[1]) : '') + '.';
    if (ahead && ahead > 1.5) t += ' The way ahead is open for over a metre and a half.';
    else if (ahead && near[0][0] !== 'straight ahead') t += ' Straight ahead, the first thing is ' + cmTxt(ahead * 1000) + ' away.';
    return t;
  }
  function camNow() {
    if (!camStats || !fresh(camAt)) return null;
    const med = camStats.median_mm, valid = camStats.valid_pct;
    if (valid != null && valid < 15) return 'My stereo camera can\u2019t judge depth here - too little texture or light.';
    if (med == null) return null;
    if (med < 450) return 'Something fills most of my camera view, ' + cmTxt(med) + ' in front of me.';
    if (med < 1200) return 'My camera sees things fairly close - mostly ' + cmTxt(med) + ' away.';
    return 'My camera sees open space - most of the view is ' + cmTxt(med) + ' away.';
  }
  function heatNow() {
    const s3 = thermStats;
    if (!s3 || s3.length < 4 || !fresh(thermAt)) return null;
    const mn = Math.round(s3[0]), mx = Math.round(s3[1]), mean = Math.round(s3[2]), c = Math.round(s3[3]);
    if (mx - mean >= 6) {
      return 'Thermal: something warm in view - ' + mx + '\u00b0C against a ' + mean + '\u00b0C room'
        + (mx >= 30 && mx <= 38 ? ' (it could be a person or a hand).' : mx > 45 ? ' (hot - maybe a motor or a lamp).' : '.');
    }
    return 'Thermal: everything in front of me is about room temperature (' + mean + '\u00b0C), straight ahead '
      + c + '\u00b0C.';
  }
  function doNow() {
    const st = String(((cfg || {}).dispatch || {}).state || '');
    const moving = cmd && fresh(cmdAt) && (Math.abs(cmd.linear.x) > 0.02 || Math.abs(cmd.angular.z) > 0.2);
    let how = '';
    if (moving) {
      if (Math.abs(cmd.angular.z) > 0.2 && Math.abs(cmd.linear.x) < 0.02) how = cmd.angular.z > 0 ? 'turning left' : 'turning right';
      else if (cmd.linear.x < -0.02) how = 'backing up';
      else how = Math.abs(cmd.angular.z) > 0.2 ? (cmd.angular.z > 0 ? 'curving left' : 'curving right') : 'driving forward';
    }
    let m;
    if ((m = st.match(/^driving to (M\d)/))) return 'I\u2019m on my way to ' + m[1] + (how ? ' - ' + how : '') + '.';
    if ((m = st.match(/^at (M\d) - spraying/))) return 'I\u2019m spraying ' + m[1] + '.';
    if ((m = st.match(/^at (M\d)/))) return 'I\u2019m at ' + m[1] + ', finishing up.';
    if ((m = st.match(/^returning HOME/))) return 'Going home the way I came' + (how ? ' - ' + how : '') + '.';
    if (st.indexOf('refilling') === 0) return 'Refilling my water tank' + (how ? ' - ' + how : '') + '.';
    if ((m = st.match(/-> (M\d)/))) return 'Going straight on to ' + m[1] + (how ? ' - ' + how : '') + '.';
    if (how) return 'I\u2019m ' + how + '.';
    if (!((cfg || {}).auto || {}).on) return 'AUTO is off - I won\u2019t move on my own.';
    return 'Waiting for a zone to need water.';
  }
  // the dispatcher's own decisions (cfg.dispatch.events), translated
  const evSeen = new Set();
  let evPrimed = false;
  function narrateEvent(line) {
    const tx = line.replace(/^\d\d:\d\d:\d\d\s+/, '').trim();
    let m;
    if ((m = tx.match(/from (\S+) \(zone (\d)\) -> (M\d): zone 1 is Rover 1/))) return null;
    if ((m = tx.match(/from (\S+) \(zone (\d)\) -> (M\d): Rover 2 takes zone 1 \((.*)\)/))) {
      return ['alert', 'Zone 1 needs water, but Rover 2 is taking it (' + m[4].replace(/ \(decided.*$/, '') + ') - I\u2019m staying.'];
    }
    if ((m = tx.match(/from (\S+) \(zone (\d)\) -> (M\d): AUTO is OFF/))) {
      return ['alert', 'Zone ' + m[2] + ' needs water, but my AUTO is off - I\u2019ll go as soon as it\u2019s on.'];
    }
    if ((m = tx.match(/from (\S+) \(zone (\d)\) -> (M\d): not enabled/))) return ['alert', 'Zone ' + m[2] + ' is Rover 2\u2019s job.'];
    if ((m = tx.match(/from (\S+) \(zone (\d)\) -> (M\d): a mission is running/))) {
      return ['alert', 'Zone ' + m[2] + ' needs water too - I\u2019ll go there straight after this.'];
    }
    if ((m = tx.match(/from (\S+) \(zone (\d)\) -> (M\d)$/))) {
      return ['alert', 'Zone ' + m[2] + ' says its plant is dry (' + m[1] + ') - I\u2019m going to water ' + m[3] + '.'];
    }
    if ((m = tx.match(/^BUTTON: (M\d) FULL/))) return ['do', 'You asked me to water ' + m[1] + ' - going.'];
    if ((m = tx.match(/^BUTTON: REFILL/))) return ['water', 'You asked me to refill - turning to the water.'];
    if ((m = tx.match(/(M\d): REACHED - MARKER M\d REACHED (\d+) mm/))) return ['do', 'I\u2019m at ' + m[1] + ' - ' + cmTxt(+m[2]) + ' from it. Spraying next.'];
    if ((m = tx.match(/(M\d): (leg ended, marker NOT reached|NOT done)/))) return ['alert', 'I couldn\u2019t get to ' + m[1] + ' - not spraying.'];
    if ((m = tx.match(/(M\d): SPRAY \d+ ms -> sprayed/))) return ['water', 'Sprayed ' + m[1] + '.'];
    if ((m = tx.match(/(M\d): NOT spraying/))) return ['alert', 'Not spraying ' + m[1] + ' - I didn\u2019t reach it.'];
    if ((m = tx.match(/(M\d): going HOME/))) return ['do', 'Done at ' + m[1] + ' - going home the way I came.'];
    if ((m = tx.match(/HOME: done - .*HOME (\d+) mm away/))) return ['do', 'I\u2019m home, ' + cmTxt(+m[1]) + ' from my exact spot.'];
    if ((m = tx.match(/HOME: NOT done/))) return ['alert', 'I didn\u2019t make it all the way home - I need a hand.'];
    if ((m = tx.match(/WATER: (\d) spray\(s\) since the last refill - REFILL due/))) return ['water', 'That was my last spray - my tank needs refilling.'];
    if ((m = tx.match(/WATER: (\d) spray\(s\) since the last refill/))) return ['water', 'I\u2019ve used ' + m[1] + ' of my 2 sprays.'];
    if ((m = tx.match(/^AUTO-REFILL/))) return ['water', 'My tank is empty - refilling by myself.'];
    if ((m = tx.match(/^REFILL: DONE/))) return ['water', 'Tank full again, and I\u2019m back home.'];
    if ((m = tx.match(/^REFILL: FAILED - (.*)/))) return ['alert', 'My refill didn\u2019t work: ' + m[1].slice(0, 90)];
    if ((m = tx.match(/^WATER: refilled/))) return null;
    if ((m = tx.match(/zone (\d) \((\S+)\) still in alert - (.*)/))) {
      const why = m[3].replace(/\(.*?\)/g, '').trim();
      return ['alert', 'Zone ' + m[1] + ' is still dry - ' + why + '.'];
    }
    if ((m = tx.match(/the same alert was handled/))) return null;
    if ((m = tx.match(/^CANCELLED by (.*?) -/))) return ['alert', 'Stopped by ' + m[1] + '.'];
    if ((m = tx.match(/^TRIAL (M\d) #(\d+) COMPLETE/))) return ['do', 'Mission ' + m[1] + ' #' + m[2] + ' complete.'];
    if ((m = tx.match(/^TRIAL (M\d) #(\d+) (.*?):/))) return ['alert', 'Mission ' + m[1] + ' #' + m[2] + ': ' + m[3].toLowerCase() + '.'];
    if ((m = tx.match(/^listening for sensor alerts/))) return ['do', 'I\u2019m listening for zone alerts.'];
    return null;
  }
  function eventsTick() {
    const ev = (((cfg || {}).dispatch || {}).events) || [];
    if (!evPrimed) {          // the backlog: only the last three, so a reload does not flood the feed
      ev.slice(0, -3).forEach((l) => evSeen.add(l));
      evPrimed = true;
    }
    for (const l of ev) {
      if (evSeen.has(l)) continue;
      evSeen.add(l);
      const r = narrateEvent(l);
      if (r) say(r[0], r[1], 'ev:' + l);
    }
    if (evSeen.size > 400) { const keep = new Set(ev); evSeen.clear(); keep.forEach((l) => evSeen.add(l)); }
    // the rover's OWN reasoning, read live from its run logs by the backend (cfg.mind)
    const md = (((cfg || {}).mind || {}).lines) || [];
    if (mindN === null) mindN = md.length > 3 ? md[md.length - 4][0] : 0;   // a reload shows the last three
    for (const e of md) {
      if (e[0] <= mindN) continue;
      mindN = e[0];
      say('mind', e[2], 'mind:' + e[0]);
    }
  }
  let mindN = null;
  function thinkTick() {
    try {
      eventsTick();
      const w = whereNow(); if (w) say('where', w, 'where', 4000);
      const d = doNow(); if (d) say('do', d, 'doing', 1500);
      const v = seeNow(); if (v) say('see', v, 'see', 9000);
      const c = camNow(); if (c) say('see', c, 'cam', 12000);
      const t = heatNow(); if (t) say('heat', t, 'heat', 15000);
      if (camAt) camLine.textContent = (fresh(camAt) ? '' : 'CAMERA FEED STOPPED - ') + (camNow() || 'camera live');
      if (thermAt) thermLine.textContent = (fresh(thermAt) ? '' : 'THERMAL FEED STOPPED - ') + (heatNow() || 'thermal live');
      camImg.style.opacity = fresh(camAt) ? '1' : '0.3';
      thermImg.style.opacity = fresh(thermAt) ? '1' : '0.3';
    } catch (e) { console.error('map: thinking', e); }
  }
  const thinkTimer = setInterval(thinkTick, 2000);

  // ---- site setup ----------------------------------------------------------
  const tName = (n) => (n === 'WATER' ? 'the BOWL' : n);
  function pixToMm(px, py) { return [(px - ox) / scale, (oy - py) / scale]; }
  function evMm(e) {          // mouse -> canvas pixels (the bitmap is whole pixels, its box is not) -> arena mm
    const r = cd.getBoundingClientRect();
    return pixToMm((e.clientX - r.left) * cd.width / r.width, (e.clientY - r.top) * cd.height / r.height);
  }
  function arm(name, quiet) {
    armed = (name && armed !== name) ? name : null;
    Object.keys(bSetT).forEach((k) => bSetT[k].classList.toggle('armed', k === armed));
    cd.style.cursor = armed ? 'crosshair' : '';
    if (!armed) hoverMM = null;
    if (!quiet) {
      siteMsg.textContent = armed
        ? 'click the EXACT spot for ' + tName(armed) + ' on the map - or HERE / TAPE SET (press again to cancel)'
        : 'SET M1 / SET M3 / SET BOWL, then click the exact spot on the map';
    }
    draw();
  }
  function syncSite(r) {
    if (!r || !r.targets) return;
    const st = r.site || {};
    const t = r.targets;
    const xy = (n) => (t[n] ? '(' + Math.round(t[n].x) + ', ' + Math.round(t[n].y) + ')' : 'not set');
    siteInfo.textContent = 'site "' + (st.name || '?') + '": '
      + (st.bounds === null ? 'OPEN, no carpet edges' : 'carpet edges') + ', '
      + (st.mode === 'coordinates' ? 'targets are the exact points' : 'LiDAR box homing (the proven carpet build)')
      + '\nM1 ' + xy('M1') + '   M3 ' + xy('M3') + '   BOWL ' + xy('WATER');
    siteInfo.style.whiteSpace = 'pre-line';
    if (st.name && !inSite.value && st.mode === 'coordinates') inSite.value = String(st.name).replace(/[^A-Za-z0-9_-]/g, '');
    const saved = (r.saved || []).join('|');
    if (saved !== siteSaved) {
      siteSaved = saved;
      selSite.replaceChildren(...(r.saved || []).map((n) => h('option', { text: n, attr: { value: n } })));
    }
  }
  async function site(action, params, label) {
    if (!api.call) { siteMsg.textContent = 'this Cortex build has no api.call'; return null; }
    siteMsg.textContent = label + ' ...';
    try {
      const r = await api.call(PANEL, action, params || {});
      siteMsg.textContent = label + ': ' + ((r && (r.detail || r.why)) || 'done');
      siteMsg.style.color = (r && r.ok === false) ? '#ff4b70' : '';
      syncSite(r);
      return r;
    } catch (e) {
      siteMsg.textContent = label + ': NOT done - ' + ((e && e.result && (e.result.why || e.result.error)) || (e && e.message) || 'failed');
      siteMsg.style.color = '#ff4b70';
      return null;
    }
  }
  Object.keys(bSetT).forEach((k) => { bSetT[k].onclick = () => arm(k); });
  cd.addEventListener('mousemove', (e) => {
    if (!armed) return;
    hoverMM = evMm(e);
    drawLive(); drawArmed();
  });
  cd.addEventListener('mouseleave', () => { if (armed) { hoverMM = null; drawLive(); } });
  cd.addEventListener('click', async (e) => {
    if (!armed) return;
    const q = evMm(e);
    const name = armed;
    arm(null, true);
    await site('site_set', { name, x: Math.round(q[0]), y: Math.round(q[1]), how: 'click' },
               'SET ' + tName(name) + ' at (' + Math.round(q[0]) + ', ' + Math.round(q[1]) + ')');
  });
  bHere.onclick = async () => {
    if (!armed) { siteMsg.textContent = 'press SET M1 / SET M3 / SET BOWL first, then HERE'; return; }
    const name = armed;
    arm(null, true);
    await site('site_here', { name }, 'HERE: ' + tName(name) + ' = where Rover 1 stands (reading 3 s, keep it still)');
  };
  bCarry.onclick = async () => {
    const want = !carryOn;
    const r = await site('site_carry', { on: want }, 'CARRY MODE ' + (want ? 'ON' : 'OFF'));
    if (r && r.ok) {
      carryOn = !!r.carry;
      bCarry.textContent = 'CARRY MODE: ' + (carryOn ? 'ON' : 'OFF');
      bCarry.classList.toggle('armed', carryOn);
    }
  };
  bTape.onclick = async () => {
    if (!armed) { siteMsg.textContent = 'press SET M1 / SET M3 / SET BOWL first, then type the tape and TAPE SET'; return; }
    const f = parseFloat(inFwd.value), rt = parseFloat(inRight.value || '0');
    if (!isFinite(f)) { siteMsg.textContent = 'type how far FORWARD of HOME it is (mm, as the rover faces on HOME)'; return; }
    const name = armed;
    arm(null, true);
    await site('site_set', { name, forward: f, right: isFinite(rt) ? rt : 0 },
               'TAPE ' + tName(name) + ': ' + f + ' mm forward, ' + (isFinite(rt) ? rt : 0) + ' mm right of HOME');
  };
  const siteName = () => (inSite.value || '').trim();
  bSave.onclick = async () => {
    const n = siteName();
    if (!/^[A-Za-z0-9_-]{1,32}$/.test(n)) { siteMsg.textContent = 'type a site name (letters, digits, _ and -)'; return; }
    await site('site_save', { name: n }, 'SAVE "' + n + '"');
  };
  const newSite = async (open) => {
    const n = siteName();
    if (!/^[A-Za-z0-9_-]{1,32}$/.test(n)) { siteMsg.textContent = 'type the new site\'s name first'; return; }
    if (!window.confirm('Start a NEW ' + (open ? 'OPEN (no carpet edges)' : 'CARPET') + ' site "' + n + '"?\n'
      + 'M1, M3 and the bowl are cleared - SAVE the current site first if you want it back.')) return;
    await site('site_new', { name: n, open }, 'NEW ' + (open ? 'OPEN' : 'CARPET') + ' SITE "' + n + '"');
  };
  bNewOpen.onclick = () => newSite(true);
  bNewCarpet.onclick = () => newSite(false);
  bLoad.onclick = async () => {
    const n = selSite.value;
    if (!n) { siteMsg.textContent = 'no saved site picked'; return; }
    if (!window.confirm('LOAD site "' + n + '"? Its M1, M3 and bowl replace the current ones.')) return;
    inSite.value = n;
    await site('site_load', { name: n }, 'LOAD "' + n + '"');
  };
  let siteLoaded = false;
  async function loadSite() {          // quiet: the card's info line only, never the message line
    if (!api.call) return;
    try {
      const r = await api.call(PANEL, 'site_get', {});
      if (r && r.ok !== false) { siteLoaded = true; syncSite(r); return; }
      if (!siteLoaded) siteInfo.textContent = 'site: unknown - Rover 1 is not answering (the targets live on the rover)';
    } catch (e) {
      if (!siteLoaded) siteInfo.textContent = 'site: unknown - Rover 1 is not answering (the targets live on the rover)';
    }
  }
  setTimeout(loadSite, 800);
  const siteTimer = setInterval(() => { if (!siteLoaded) loadSite(); }, 20000);

  // ---- lifecycle ---------------------------------------------------------
  function apply(full) {
    const m = ((full || {}).panels || {})[PANEL];
    if (m) {
      const hadZones = JSON.stringify([((zones || {}).markers || {}), (zones || {}).site || null]);
      cfg = m; zones = m;
      const t = (m.dispatch || {}).trials || {};
      const c = t.counts || {};
      const tally = ['M1', 'M3'].map(k => k + ' ' + ((c[k] || {}).complete || 0) + '/10 complete'
        + ((c[k] || {}).tries > ((c[k] || {}).complete || 0) ? ' (' + c[k].tries + ' tries)' : '')).join('   ');
      trialInfo.textContent = 'RECORDED: ' + tally + (t.last ? '   |   last: ' + t.last : '')
        + '   |   ' + ((m.dispatch || {}).state || '');
      connect(m.rosbridge);
      syncSpeaker(m.speaker);
      if (JSON.stringify([m.markers || {}, m.site || null]) !== hadZones) layout();
    }
    draw();
  }
  apply(api.state);
  setTimeout(doPlan, 1500);   // show the route without having to ask for it
  const ro = new ResizeObserver(() => layout());
  ro.observe(box);
  layout();
  const tick = setInterval(() => { ensure(); draw(); }, 500);

  return {
    update(full) { apply(full); },
    destroy() {
      clearInterval(tick);
      clearInterval(thinkTimer);
      clearInterval(siteTimer);
      try { if (rec && rec.state === 'recording') rec.stop(); } catch (e) { /* gone */ }
      wantUrl = null;
      try { ro.disconnect(); } catch (e) { /* gone */ }
      [ws, wsStop].forEach((s) => { try { if (s) s.close(); } catch (e) { /* gone */ } });
      root.replaceChildren();
    },
  };
}
