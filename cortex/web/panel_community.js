/* panel_community - the COMMUNITY tab (2026-11-18, operator: "redesign the Rover 1 control tab so communities can
 * easily see and control it ... shows both lidar dashboards, all three cameras, short rover data, and buttons.
 * Without scrolling ... let the user choose Cortex's language").
 *
 *   left   Rover 1's arena map (its LiDAR scan + pose)   |  Rover 2's arena map (its LiDAR scan + pose)
 *          Rover 1 camera: colour | stereo depth          |  Rover 1 thermal camera
 *   right  language, rover + zone status, big buttons, a message the rover SAYS (Piper -> Rover 1's speaker)
 *
 * Data: Cortex's state (dispatch, AUTO, water, markers, homes, zones) + the rovers' rosbridges directly, throttled
 * (Rover 1 ws://192.168.137.60:9090, Rover 2 ws://192.168.50.105:9090). A feed older than STALE_MS is shown dimmed
 * or not drawn - a stale picture never looks live.
 * Every visible string goes through t(): English is built in; other languages load from i18n/community/<code>.json.
 *
 * mount(root, api) -> { update(state), destroy() }
 */
import { connect, release, subscribe } from './ros.js';

const PANEL = 'map';
const R1_DEFAULT = 'ws://192.168.50.99:9090';   // fallback only; the LIVE R1 rosbridge comes from cfg.rosbridge (DHCP-safe)
const R2_URL = 'ws://192.168.50.105:9090';
const R2_CAM_URL = 'http://192.168.50.105:8095/api/camera/frame.jpg';   // Rover 2 live frame (HTTP poll), as panel_lidar.js
const LASER_YAW_DEG = 6.0848;           // Rover 1's scanner mount offset (as panel_map.js)
const SCAN_FLOOR_M = 0.17;              // under this the scanner sees its own rover
const STALE_MS = 3000;
const LANG_KEY = 'fpms_community_lang';
const RTL = ['ar', 'he', 'fa', 'ur', 'ps', 'sd', 'ug', 'yi', 'dv', 'ckb'];

export const EN = {
  title: 'FPMS wildfire rovers',
  subtitle: 'Live from the field - watch and help',
  language: 'Language',
  r1_map: 'Rover 1 - what its LiDAR sees',
  r2_map: 'Rover 2 - what its LiDAR sees',
  cam_colour: 'Rover 1 camera - colour | depth',
  cam_thermal: 'Rover 1 thermal camera - heat',
  no_feed: 'no picture right now',
  rover1: 'Rover 1',
  rover2: 'Rover 2',
  zones: 'Sensor zones',
  zone: 'Zone',
  state_idle: 'ready',
  state_busy: 'on a mission',
  state_offline: 'offline',
  battery: 'battery',
  water: 'water',
  sprays_left: 'sprays left',
  auto: 'automatic',
  on: 'on',
  off: 'off',
  ok: 'OK',
  alert: 'ALERT',
  controls: 'Send Rover 1',
  go_m1: 'Orange tree (M1)',
  go_m3: 'Red maple (M3)',
  go_home: 'Back home',
  refill: 'Refill water',
  tank_full: 'Tank is full',
  stop: 'STOP',
  auto_on: 'Automatic: ON',
  auto_off: 'Automatic: OFF',
  message: 'Message - Rover 1 says it out loud',
  message_ph: 'Type a message for the people near Rover 1',
  speak: 'Say it',
  preset_fire: 'Wildfire warning',
  preset_clear: 'Stay clear',
  preset_thanks: 'Thank you',
  demo_say: 'Think globally, act locally, protect communities and culture.',
  arm_lbl: 'Water arm',
  arm_down: 'Arm down',
  arm_rest: 'Arm rest',
  arm_up: 'Arm up',
  msg_fire: 'Community members, there is a potential wildfire threat. We are here to help.',
  msg_clear: 'Please stay clear of the rover.',
  msg_thanks: 'Thank you for keeping our community safe.',
  sent: 'sent',
  refused: 'not done',
  voice_note: 'Rover 1 speaks English and Spanish. A message in another language is translated into English.',
  legend_rover: 'rover',
  legend_scan: 'what the laser sees',
  legend_home: 'home',
  legend_bowl: 'water bowl',
  legend_nogo: 'no-go area',
  tool_goto: 'Go here',
  tool_nogo: 'No-go area',
  tool_clear: 'Clear no-go',
  tool_send: 'Send Rover 1 here',
  tool_cancel: 'Cancel',
  hint_goto: 'Click the map where Rover 1 should go',
  hint_nogo: 'Drag on the map to mark an area Rover 1 must avoid',
  tool_fire: 'Fireline',
  tool_fire_send: 'Spray this line',
  hint_fire: 'Click along the map to draw the fireline',
  fire_bursts: 'bursts',
  cam_r2: 'Rover 2 camera',
  sec_r1: 'Rover 1',
  sec_r1_more: 'Rover 1 · more',
  sec_r2: 'Rover 2',
  sec_r2_pumps: 'Rover 2 · pumps / arm',
  reset_pose: 'Reset pose',
  chain_home: 'M3→M1→Home', chain_water: 'M3→M1→Water',
  log_r1: 'Rover 1 thinking', log_r2: 'Rover 2 thinking',
  r2_m2: 'M2 full', r2_m1: 'M1 full', r2_firewall: 'Firewall', r2_refill: 'Refill',
  r2_pre: 'Pre-flight', r2_ready: 'Robot ready', r2_sensors_on: 'Sensors: ON', r2_sensors_off: 'Sensors: OFF',
  r2_cam_btn: 'Refresh cam', r2_tankfull: 'Tank full', r2_stop: 'STOP Rover 2', r2_timer: 'Reset M2 timer',
  r2_resetpose: 'Reset pose', r2_sethome: 'Set home',
  r2_spray: 'Spray', r2_fill: 'Refill pump', r2_pumpstop: 'Stop pumps', r2_pumpreset: 'Reset pumps',
  r2_arm_down: 'Arm down', r2_arm_rest: 'Arm rest', r2_arm_up: 'Arm up',
};

const CSS = `
.comm{--c-bg:#06101d;--c-card:#0c1a2c;--c-line:#1f3a57;--c-fg:#eaf3ff;--c-muted:#8fa6bf;--c-accent:#ffb347;
  --c-ok:#4fe8b4;--c-warn:#ffcf5c;--c-bad:#ff5c8a;--c-r1:#ffd166;--c-r2:#62a8ff;
  display:flex;flex-direction:column;gap:7px;position:relative;
  height:calc(100vh - 150px);min-height:520px;overflow:hidden;color:var(--c-fg)}
.comm .topfeeds{display:flex;gap:7px;flex:2;min-height:0}
.comm .topfeeds>.tile{flex:1;min-width:0}
.comm .logs{display:flex;gap:7px;flex:1.25;min-height:0}
.comm .logs>.tile{flex:1;min-width:0}
.comm .bottom{display:flex;gap:7px;flex:2.1;min-height:0}
.comm .controls{flex:1;min-width:0;display:flex;flex-wrap:wrap;gap:7px;align-content:flex-start;overflow:hidden}
.comm .group{flex:1 1 160px;min-width:140px;display:flex;flex-direction:column;gap:5px;min-height:0}
.comm .group.msggrp{flex:1.4 1 220px}
.comm .bgrid{display:grid;grid-template-columns:1fr 1fr;gap:6px}
.comm .logbox{position:absolute;inset:0;overflow:auto;padding:5px 8px;font:500 12px/1.4 ui-monospace,monospace;color:#cfe3f5}
.comm .logbox .lg{padding:1px 0;border-bottom:1px solid rgba(40,80,111,.22);white-space:pre-wrap;word-break:break-word}
.comm .logbox .lg .nm{color:#7d8fa0}
.comm .logbox .lg.warn{color:#ffcf5c}
.comm .logbox .lg.err{color:#ff9db1}
.comm .tile{position:relative;background:var(--c-card);border:1px solid var(--c-line);border-radius:10px;
  overflow:hidden;min-height:0;display:flex;flex-direction:column}
.comm .tile h3{margin:0;padding:7px 11px;font:600 13px/1.3 system-ui;letter-spacing:.02em;color:var(--c-fg);
  border-bottom:1px solid var(--c-line);display:flex;gap:8px;align-items:center}
.comm .tile h3 .dot{width:9px;height:9px;border-radius:50%;flex:0 0 auto}
.comm .tile .body{position:relative;flex:1;min-height:0}
.comm .tile canvas,.comm .tile img{position:absolute;inset:0;width:100%;height:100%;object-fit:contain;display:block}
.comm .tile img.therm{image-rendering:pixelated}
.comm .tile .empty{position:absolute;inset:0;display:grid;place-items:center;color:var(--c-muted);font:500 14px system-ui}
.comm .legend{position:absolute;left:8px;bottom:6px;display:flex;gap:10px;font:500 11px system-ui;color:var(--c-muted);
  background:rgba(6,16,29,.7);padding:3px 8px;border-radius:6px}
.comm .legend i{display:inline-block;width:8px;height:8px;border-radius:50%;margin-right:4px;vertical-align:middle}
.comm .side{display:flex;flex-direction:column;gap:5px;min-height:0;overflow-y:auto}
.comm .sec{font:700 10px/1 system-ui;letter-spacing:.08em;text-transform:uppercase;color:var(--c-muted);
  margin:4px 0 0;border-top:1px solid var(--c-line);padding-top:5px}
.comm .btns3{display:grid;grid-template-columns:1fr 1fr 1fr;gap:5px}
.comm .top{display:flex;gap:8px;align-items:flex-start;justify-content:space-between}
.comm .head{display:flex;flex-direction:column;gap:1px;min-width:0}
.comm .head b{font:700 17px/1.2 system-ui;color:var(--c-fg)}
.comm .head span{font:500 12px system-ui;color:var(--c-muted)}
.comm .lang{position:absolute;top:3px;right:6px;z-index:10;display:flex;background:rgba(6,16,29,.82);border-radius:6px;padding:2px}
.comm .lang select{max-width:118px;background:var(--c-card);color:var(--c-fg);border:1px solid var(--c-line);
  border-radius:5px;padding:2px 4px;font:500 11px system-ui}
.comm .status{display:grid;grid-template-columns:1fr 1fr;gap:6px}
.comm .stat{background:var(--c-card);border:1px solid var(--c-line);border-radius:8px;padding:5px 8px;
  font:500 12px/1.4 system-ui;color:var(--c-muted);min-width:0}
.comm .stat b{display:block;font:700 13px system-ui;color:var(--c-fg)}
.comm .stat .v{color:var(--c-fg)}
.comm .zonesrow{grid-column:1/-1}
.comm .pill{display:inline-block;padding:1px 7px;border-radius:999px;font:700 11px system-ui;margin:1px 3px 1px 0}
.comm .pill.ok{background:rgba(79,232,180,.16);color:var(--c-ok)}
.comm .pill.warn{background:rgba(255,207,92,.16);color:var(--c-warn)}
.comm .pill.bad{background:rgba(255,92,138,.18);color:var(--c-bad)}
.comm .pill.off{background:rgba(143,166,191,.14);color:var(--c-muted)}
.comm .btns{display:grid;grid-template-columns:1fr 1fr;gap:7px}
.comm .arm{display:grid;grid-template-columns:repeat(3,1fr);gap:7px;align-items:center}
.comm .arm .lbl{grid-column:1/-1;display:flex;justify-content:space-between;font:600 12px system-ui;color:var(--c-muted);text-transform:uppercase;letter-spacing:.06em}
.comm .arm .armval{font:700 12px system-ui;color:inherit}
.comm .arm input[type=range]{grid-column:1/-1;width:100%;accent-color:var(--c-accent)}
.comm .btns .lbl{grid-column:1/-1;font:600 12px system-ui;color:var(--c-muted);text-transform:uppercase;letter-spacing:.06em}
.comm button{font:700 15px/1.15 system-ui;padding:12px 8px;border-radius:8px;border:1px solid var(--c-line);
  background:#13283f;color:var(--c-fg);cursor:pointer;min-width:0}
.comm button:hover:not(:disabled){border-color:var(--c-accent)}
.comm button:focus-visible{outline:2px solid var(--c-accent);outline-offset:2px}
.comm button:disabled{opacity:.45;cursor:not-allowed}
.comm button.go{background:#173a2c;border-color:#2c6b52}
.comm button.stop{grid-column:1/-1;background:#4a1020;border-color:#a0284b;font-size:16px;padding:12px}
.comm button.on{border-color:var(--c-accent);color:var(--c-accent)}
.comm button.auto.on{background:#173a2c;border-color:var(--c-ok)}
.comm button.silence.on{background:#5a3a0a;border-color:#d08a20;color:#ffd27a}
.comm .msg{display:flex;flex-direction:column;gap:5px;flex:0 0 auto}
.comm .msg textarea{resize:none;height:48px;flex:0 0 auto;background:var(--c-card);color:var(--c-fg);border:1px solid var(--c-line);
  border-radius:8px;padding:7px;font:500 13px/1.4 system-ui}
.comm .msg .presets{display:flex;gap:5px;flex-wrap:wrap}
.comm .demo{width:100%;font:800 15px system-ui;padding:10px 8px;background:#5a3a08;border:1px solid #ffb347;color:#ffd28a;border-radius:8px;cursor:pointer}
.comm .demo:active{background:#7a4f0c}
.comm .msg .presets button{font:600 12px system-ui;padding:5px 7px;flex:1 1 auto}
.comm .note{font:500 11px system-ui;color:var(--c-muted)}
.comm .tools{margin-left:auto;display:flex;gap:5px;flex-wrap:wrap;justify-content:flex-end}
.comm .tools button{font:700 11px system-ui;padding:3px 8px;background:#13283f}
.comm .tools button.on{border-color:var(--c-accent);color:var(--c-accent)}
.comm .tools button.send{background:#173a2c;border-color:#2c6b52}
.comm .tools button.fire.on{border-color:#ff8c42;color:#ff8c42}
.comm .hint{position:absolute;left:50%;top:8px;transform:translateX(-50%);background:rgba(6,16,29,.85);color:var(--c-accent);
  font:600 12px system-ui;padding:4px 10px;border-radius:6px;pointer-events:none;white-space:nowrap}
.comm .tile canvas.tool{cursor:crosshair;touch-action:none}
.comm .result{font:600 12px/1.4 system-ui;color:var(--c-warn);min-height:17px;overflow-wrap:anywhere}
@media(max-width:1100px){.comm{height:auto;overflow:visible}
  .comm .topfeeds,.comm .logs,.comm .bottom{flex-wrap:wrap}
  .comm .topfeeds>.tile,.comm .logs>.tile{flex:1 1 44%;height:28vh}
  .comm .controls{overflow:visible}}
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
  const wrap = h('div', { cls: 'comm' });
  root.appendChild(wrap);

  // ---- language ----------------------------------------------------------------------------------------------
  let dict = EN;
  let lang = 'en';
  let langList = [];                              // [{code, name, rtl}] from i18n/community/index.json
  const tr = [];                                   // [element, key, attribute|null]
  const t = (k) => (dict && dict[k]) || EN[k] || k;
  function tx(el, key, attr) { tr.push([el, key, attr || null]); if (attr) el.setAttribute(attr, t(key)); else el.textContent = t(key); return el; }
  function applyLang() {
    for (const [el, k, a] of tr) { if (a) el.setAttribute(a, t(k)); else el.textContent = t(k); }
    const meta = langList.find((l) => l.code === lang);
    wrap.dir = (meta && meta.rtl) || RTL.indexOf(lang.split('-')[0]) >= 0 ? 'rtl' : 'ltr';
    syncAll();
  }

  // ---- tiles -------------------------------------------------------------------------------------------------
  function tile(key, color, body, extra) {
    const dot = h('span', { cls: 'dot' }); dot.style.background = color || 'transparent';
    const title = h('span');
    tx(title, key);
    const el = h('div', { cls: 'tile' }, [h('h3', {}, [dot, title, extra || null]), body]);
    return el;
  }
  const map1 = { canvas: h('canvas'), color: '#ffd166', pose: null, poseAt: 0, scan: null, scanAt: 0, trail: [], r1: true };
  const map2 = { canvas: h('canvas'), color: '#62a8ff', pose: null, poseAt: 0, scan: null, scanAt: 0, trail: [], r1: false };
  function legend() {
    const it = (c, key) => { const s = h('span'); const i = h('i'); i.style.background = c; s.appendChild(i); s.appendChild(tx(h('span'), key)); return s; };
    return h('div', { cls: 'legend' }, [it('#ffffff', 'legend_rover'), it('#c9a8ff', 'legend_scan'), it('#4fe8b4', 'legend_home'), it('#62d0ff', 'legend_bowl'), it('#ff5c8a', 'legend_nogo')]);
  }
  const tGo = tx(h('button'), 'tool_goto');
  const tNogo = tx(h('button'), 'tool_nogo');
  const tFire = tx(h('button', { cls: 'fire' }), 'tool_fire');
  const tFireSend = h('button', { cls: 'send' });
  const tClear = tx(h('button'), 'tool_clear');
  const tSend = tx(h('button', { cls: 'send' }), 'tool_send');
  const tCancel = tx(h('button'), 'tool_cancel');
  const tools = h('div', { cls: 'tools' }, [tGo, tNogo, tFire, tClear, tSend, tFireSend, tCancel]);
  const hint = h('div', { cls: 'hint' });
  const m1Body = h('div', { cls: 'body' }, [map1.canvas, legend(), hint]);
  const m2Body = h('div', { cls: 'body' }, [map2.canvas]);
  const camImg = h('img', { attr: { alt: '' } });
  const camEmpty = tx(h('div', { cls: 'empty' }), 'no_feed');
  const thermImg = h('img', { cls: 'therm', attr: { alt: '' } });
  const thermEmpty = tx(h('div', { cls: 'empty' }), 'no_feed');
  const r2CamImg = h('img', { attr: { alt: '' } });
  const r2CamEmpty = tx(h('div', { cls: 'empty' }), 'no_feed');
  const r1Log = h('div', { cls: 'logbox' });              // Rover 1 /rosout tail (from the live R1 rosbridge)
  const r2Log = h('div', { cls: 'logbox' });              // Rover 2 /rosout tail (from R2_URL)
  let camAt = 0, thermAt = 0;
  const r2CamTile = tile('cam_r2', '#62a8ff', h('div', { cls: 'body' }, [r2CamImg, r2CamEmpty]));
  wrap.appendChild(h('div', { cls: 'topfeeds' }, [
    tile('r1_map', '#ffd166', m1Body, tools),
    tile('r2_map', '#62a8ff', m2Body),
    tile('cam_colour', null, h('div', { cls: 'body' }, [camImg, camEmpty])),
    tile('cam_thermal', null, h('div', { cls: 'body' }, [thermImg, thermEmpty])),
    r2CamTile,
  ]));
  wrap.appendChild(h('div', { cls: 'logs' }, [
    tile('log_r1', '#ffd166', h('div', { cls: 'body' }, [r1Log])),
    tile('log_r2', '#62a8ff', h('div', { cls: 'body' }, [r2Log])),
  ]));

  // ---- side: header, language, status, buttons, message -------------------------------------------------------
  const langSel = h('select', { attr: { id: 'comm-lang', 'aria-label': 'Language' } });
  langSel.appendChild(h('option', { text: 'English', attr: { value: 'en' } }));
  const head = h('div', { cls: 'head' }, [tx(h('b'), 'title'), tx(h('span'), 'subtitle')]);
  const langRow = h('label', { cls: 'lang', attr: { for: 'comm-lang' } }, [tx(h('span'), 'language'), langSel]);
  const st1 = h('div', { cls: 'stat' });
  const st2 = h('div', { cls: 'stat' });
  const stZ = h('div', { cls: 'stat zonesrow' });
  const status = h('div', { cls: 'status' }, [st1, st2, stZ]);
  const btnLbl = tx(h('div', { cls: 'lbl' }), 'controls');
  const bM1 = tx(h('button', { cls: 'go' }), 'go_m1');
  const bM3 = tx(h('button', { cls: 'go' }), 'go_m3');
  const bHome = tx(h('button'), 'go_home');
  const bRefill = tx(h('button'), 'refill');
  const bFull = tx(h('button'), 'tank_full');
  const bAuto = h('button', { cls: 'auto' });
  const bStop = tx(h('button', { cls: 'stop' }), 'stop');
  const bSilence = h('button', { cls: 'silence' });   // 2026-11-29 operator: silence the rover during missions / refill
  const btns = h('div', { cls: 'btns' }, [btnLbl, bM1, bM3, bHome, bRefill, bFull, bAuto, bSilence, bStop]);
  // 2026-11-21 operator: "I should be able to control servo arm from Community tab" - Rover 1's water arm (S4)
  const aDown = tx(h('button'), 'arm_down');
  const aRest = tx(h('button'), 'arm_rest');
  const aUp = tx(h('button'), 'arm_up');
  const aVal = h('output', { cls: 'armval', attr: { for: 'comm-arm' } });
  const aRange = h('input', { attr: { id: 'comm-arm', type: 'range', min: '0', max: '110', step: '5', value: '0' } });
  aVal.textContent = '0';
  const armRow = h('div', { cls: 'arm' }, [h('label', { cls: 'lbl', attr: { for: 'comm-arm' } }, [tx(h('span'), 'arm_lbl'), aVal]),
    aDown, aRest, aUp, aRange]);
  const msgBox = h('textarea', { attr: { id: 'comm-msg', maxlength: '300', rows: '3' } });
  tx(msgBox, 'message_ph', 'placeholder');
  const bSay = tx(h('button', { cls: 'go' }), 'speak');
  const pFire = tx(h('button'), 'preset_fire');
  const pClear = tx(h('button'), 'preset_clear');
  const pThanks = tx(h('button'), 'preset_thanks');
  const bDemo = tx(h('button', { cls: 'demo' }), 'demo_say');   // 2026-11-20: "Now, watch the SCORCH rovers in action in our live demo"
  const result = h('div', { cls: 'result', attr: { role: 'status' } });
  const msg = h('div', { cls: 'msg' }, [tx(h('div', { cls: 'note' }), 'message'),
    h('div', { cls: 'presets' }, [pFire, pClear, pThanks]), msgBox, bSay, tx(h('div', { cls: 'note' }), 'voice_note')]);
  // ---- Rover 1 extra controls (Map tab, panel 'map') + Rover 2 controls (R2 tab, panels 'mission'/'lidar') ----
  const bReset = tx(h('button'), 'reset_pose');
  const bChainHome = tx(h('button'), 'chain_home');
  const bChainWater = tx(h('button'), 'chain_water');
  const r2M2 = tx(h('button', { cls: 'go' }), 'r2_m2');
  const r2M1 = tx(h('button', { cls: 'go' }), 'r2_m1');
  const r2Fire = tx(h('button'), 'r2_firewall');
  const r2Refill = tx(h('button'), 'r2_refill');
  const r2Pre = tx(h('button'), 'r2_pre');
  const r2Ready = tx(h('button'), 'r2_ready');
  const r2Sensors = h('button');
  const r2Cam = tx(h('button'), 'r2_cam_btn');
  const r2TankFull = tx(h('button'), 'r2_tankfull');
  const r2Timer = tx(h('button'), 'r2_timer');     // 2026-12-02 operator: reset the M2 5-min sensor timer
  const r2Reset = tx(h('button'), 'r2_resetpose');
  const r2SetHome = tx(h('button'), 'r2_sethome');
  const r2Stop = tx(h('button', { cls: 'stop' }), 'r2_stop');
  const r2Spray = tx(h('button'), 'r2_spray');
  const r2Fill = tx(h('button'), 'r2_fill');
  const r2PumpStop = tx(h('button'), 'r2_pumpstop');
  const r2PumpReset = tx(h('button'), 'r2_pumpreset');
  const r2ArmDown = tx(h('button'), 'r2_arm_down');
  const r2ArmRest = tx(h('button'), 'r2_arm_rest');
  const r2ArmUp = tx(h('button'), 'r2_arm_up');
  // ---- bottom band: Rover 2 camera + a full-bleed wall of ALL controls (no title, no data boxes, no scroll) ----
  const grp = (secKey, kids) => h('div', { cls: 'group' }, [tx(h('div', { cls: 'sec' }), secKey)].concat(kids));
  const controls = h('div', { cls: 'controls' }, [
    h('div', { cls: 'group' }, [btns]),                                 // btns carries its own 'Send Rover 1' label
    grp('sec_r1_more', [h('div', { cls: 'bgrid' }, [bChainHome, bChainWater, bReset])]),
    grp('sec_r2', [h('div', { cls: 'bgrid' }, [r2M2, r2M1, r2Fire, r2Refill, r2Sensors, r2Timer, r2Cam, r2TankFull, r2Reset, r2SetHome]   /* 2026-12-02 operator: PRE-FLIGHT + ROBOT READY removed */), r2Stop]),
    grp('sec_r2_pumps', [h('div', { cls: 'bgrid' }, [r2Spray, r2Fill, r2PumpStop, r2PumpReset, r2ArmDown, r2ArmRest, r2ArmUp])]),
    h('div', { cls: 'group' }, [armRow]),                               // armRow carries its own label
    h('div', { cls: 'group msggrp' }, [bDemo, msg, result]),
  ]);
  wrap.appendChild(h('div', { cls: 'bottom' }, [controls]));
  wrap.appendChild(h('div', { cls: 'lang' }, [langSel]));               // tiny language dropdown, tucked in the corner

  // ---- Cortex state ------------------------------------------------------------------------------------------
  let cfg = null, lidar = null, zones = null;
  let busy = false;
  let r1Batt = null, r1BattAt = 0, r2Batt = null, r2BattAt = 0;
  let dead = false;
  let r1Conn = null, r1ROSLIB = null, r1ROS = null, r2ROSLIB = null, r2ROS = null;
  let r2SensorsOn = false;

  function pill(cls, text) { const p = h('span', { cls: 'pill ' + cls, text }); return p; }
  function syncStatus() {
    const now = Date.now();
    // Rover 1
    const disp = (cfg && cfg.dispatch) || {};
    const st = String(disp.state || '');
    const r1Live = now - map1.poseAt < STALE_MS;
    const tank = (cfg && cfg.tank) || {};
    const left = Math.max(0, (tank.per_tank || 2) - (tank.sprays_since_refill || 0));
    st1.replaceChildren(
      h('b', { text: t('rover1') }),
      !r1Live ? pill('bad', t('state_offline')) : st.indexOf('idle') === 0 ? pill('ok', t('state_idle')) : pill('warn', t('state_busy')),
      pill(cfg && cfg.auto && cfg.auto.on ? 'ok' : 'off', t('auto') + ': ' + t(cfg && cfg.auto && cfg.auto.on ? 'on' : 'off')),
      h('div', {}, [h('span', { text: '' }), h('span', { cls: 'v', text: t('sprays_left') + ': ' + left })]),
      h('div', {}, [h('span', { text: t('battery') + ': ' }),
        h('span', { cls: 'v', text: (r1Batt && now - r1BattAt < 15000) ? r1Batt.toFixed(1) + ' V' : '-' })]));
    // Rover 2
    const r2Live = now - map2.poseAt < STALE_MS || now - map2.scanAt < STALE_MS;
    const w2 = (lidar && lidar.water) || {};
    st2.replaceChildren(
      h('b', { text: t('rover2') }),
      r2Live ? pill('ok', t('state_idle')) : pill('bad', t('state_offline')),
      h('div', {}, [h('span', { text: t('water') + ': ' }), h('span', { cls: 'v', text: w2.connected ? String(w2.state || '-').toLowerCase() : '-' })]),
      h('div', {}, [h('span', { text: t('battery') + ': ' }),
        h('span', { cls: 'v', text: (r2Batt && now - r2BattAt < 15000) ? r2Batt.toFixed(1) + ' V' : '-' })]));
    // zones
    const nodes = (zones && zones.nodes) || [];
    const kids = [h('b', { text: t('zones') })];
    for (const zn of [1, 2, 3]) {
      const n = nodes.find((q) => q.zone === zn);
      kids.push(pill(!n || !n.online ? 'off' : n.alert ? 'bad' : 'ok',
        t('zone') + ' ' + zn + ': ' + (!n || !n.online ? t('state_offline') : n.alert ? t('alert') : t('ok'))));
    }
    stZ.replaceChildren(...kids);
  }
  function syncButtons() {
    const idle = cfg && String((cfg.dispatch || {}).state || '').indexOf('idle') === 0;
    const autoOn = !!(cfg && cfg.auto && cfg.auto.on);
    [bM1, bM3, bHome].forEach((b) => { b.disabled = busy || !idle || !autoOn; });
    bRefill.disabled = busy;
    bFull.disabled = busy;
    bAuto.disabled = busy;
    bAuto.textContent = t(autoOn ? 'auto_on' : 'auto_off');
    bAuto.classList.toggle('on', autoOn);
    bSay.disabled = busy;
    [aDown, aRest, aUp, aRange].forEach((b) => { b.disabled = busy || !idle; });   // a mission / refill owns the arm
    setSilence(!!(cfg && cfg.speaker && cfg.speaker.muted));   // the silence toggle stays ENABLED (used mid-mission)
  }
  function syncAll() { syncStatus(); syncButtons(); syncTools(); }

  async function act(action, params) {
    if (!api || !api.call) { result.textContent = 'no api.call'; return null; }
    busy = true; syncButtons();
    result.textContent = '...';
    try {
      const r = await api.call(PANEL, action, params || {});
      result.style.color = 'var(--c-ok)';
      result.textContent = t('sent') + ': ' + ((r && (r.detail || r.final)) || (r && r.auto !== undefined ? (t('auto') + ' ' + t(r.auto ? 'on' : 'off')) : 'OK'));
      if (r && r.auto !== undefined && cfg) cfg = Object.assign({}, cfg, { auto: { on: !!r.auto } });
      return r;
    } catch (e) {
      result.style.color = 'var(--c-warn)';
      result.textContent = t('refused') + ': ' + ((e && e.result && (e.result.why || e.result.error)) || (e && e.message) || '?');
      return null;
    } finally {
      busy = false; syncAll();
    }
  }
  bM1.onclick = () => act('mission', { target: 'M1' });
  bM3.onclick = () => act('mission', { target: 'M3' });
  bHome.onclick = () => act('drive', { target: 'HOME' });
  bRefill.onclick = () => act('refill', {});
  bFull.onclick = () => act('water_full', {});
  bAuto.onclick = () => act('auto', { on: !(cfg && cfg.auto && cfg.auto.on) });
  bStop.onclick = () => act('power', { state: 'off', keep_auto: true });       // stops, AUTO stays on (operator 11-16)
  function setSilence(m) { bSilence.textContent = m ? '🔊 Unmute' : '🔇 Silence'; bSilence.classList.toggle('on', !!m); }
  bSilence.onclick = () => act('mute', {}).then((r) => {   // toggle: no param flips it; works mid-mission / mid-refill
    if (r && r.muted !== undefined) {
      if (cfg) cfg = Object.assign({}, cfg, { speaker: Object.assign({}, cfg.speaker || {}, { muted: !!r.muted }) });
      setSilence(!!r.muted);
    }
  });
  setSilence(false);
  const VOICED = ['en', 'es'];                       // Rover 1's two voices; other languages are translated to English
  function speakText(text, opts) {
    const s = String(text || '').trim();
    if (!s) { msgBox.focus(); return; }
    const meta = langList.find((l) => l.code === lang);
    act('say_text', Object.assign({ text: s, lang: lang.split('-')[0], nllb: (meta && meta.nllb) || '' }, opts || {}));
  }
  function speakPreset(key) {                          // shown in the chosen language, spoken in a language it has a voice for
    msgBox.value = t(key);
    const base = lang.split('-')[0];
    if (VOICED.indexOf(base) >= 0) speakText(msgBox.value);
    else act('say_text', { text: EN[key], lang: 'en' });
  }
  bSay.onclick = () => speakText(msgBox.value);
  pFire.onclick = () => speakPreset('msg_fire');
  pClear.onclick = () => speakPreset('msg_clear');
  pThanks.onclick = () => speakPreset('msg_thanks');
  // the recorded clip on Rover 1 (Cortex speak -> UDP 8796): plays the moment it is pressed, during a mission too
  bDemo.onclick = () => speakText('Think globally, act locally, protect communities and culture.', { full_volume: true });
  function armTo(r) { if (r && r.arm !== undefined) { aRange.value = String(r.arm); aVal.textContent = String(r.arm); } }
  aDown.onclick = () => act('arm', { preset: 'down' }).then(armTo);
  aRest.onclick = () => act('arm', { preset: 'rest' }).then(armTo);
  aUp.onclick = () => act('arm', { preset: 'up' }).then(armTo);
  aRange.oninput = () => { aVal.textContent = aRange.value; };
  aRange.onchange = () => act('arm', { angle: Number(aRange.value) }).then(armTo);

  // ---- Rover 1 extra controls (Map tab actions on panel 'map', via act()) ------------------------------------
  bChainHome.onclick = () => act('chain', { chain: 'M3M1HOME' });
  bChainWater.onclick = () => act('chain', { chain: 'M3M1WATER' });
  function pubReset(ROSLIB, ros, name, data, who) {       // RESET POSE / SET HOME = a direct ROS publish (as the Map/R2 tabs)
    if (!ROSLIB || !ros) { result.style.color = 'var(--c-warn)'; result.textContent = who + ' not connected'; return; }
    try {
      new ROSLIB.Topic({ ros, name, messageType: 'std_msgs/msg/String' }).publish(new ROSLIB.Message({ data }));
      result.style.color = 'var(--c-ok)'; result.textContent = t('sent') + ' (' + who + '): ' + name + ' = ' + data;
    } catch (e) { result.style.color = 'var(--c-warn)'; result.textContent = who + ' ' + data + ' failed: ' + e.message; }
  }
  bReset.onclick = () => pubReset(r1ROSLIB, r1ROS, '/fpms/pose/reset', 'home', 'R1');

  // ---- Rover 2 controls (R2 tab actions on panels 'mission' / 'lidar'; a separate rover, so not busy-gated) ---
  async function r2act(panel, action, params) {
    if (!api || !api.call) { result.textContent = 'no api.call'; return null; }
    result.textContent = '...';
    try {
      const r = await api.call(panel, action, params || {});
      result.style.color = 'var(--c-ok)';
      result.textContent = t('sent') + ' (R2): ' + ((r && (r.detail || r.final || r.why)) || 'OK');
      return r;
    } catch (e) {
      result.style.color = 'var(--c-warn)';
      result.textContent = t('refused') + ' (R2): ' + ((e && e.result && (e.result.why || e.result.error)) || (e && e.message) || '?');
      return null;
    }
  }
  r2M2.onclick = () => r2act('mission', 'start', { mode: 'go' });
  r2M1.onclick = () => r2act('mission', 'start', { mode: 'm1' });
  r2Fire.onclick = () => r2act('mission', 'start', { mode: 'firewall' });
  r2Refill.onclick = () => r2act('mission', 'start', { mode: 'refill' });
  r2Pre.onclick = () => r2act('mission', 'preflight', {});
  r2Ready.onclick = () => r2act('lidar', 'ready', {});
  r2Cam.onclick = () => r2act('mission', 'restart', { unit: 'fpms-rover-agent' });
  r2TankFull.onclick = () => r2act('mission', 'tankfull', {});
  r2Timer.onclick = () => {
    if (!window.confirm('Reset the M2 sensor timer?\n\nThe next zone 2 alert starts M2 at once.\nIf zone 2 is IN ALERT right now and the tank has water, Rover 2 starts M2 within a few seconds.\n\nReset it?')) return;
    r2act('mission', 'sensor_reset', { mission: 'M2' });
  };
  r2Stop.onclick = () => r2act('mission', 'stop', {});
  r2Spray.onclick = () => r2act('mission', 'pump', { which: 'spray', secs: 4 });
  r2Fill.onclick = () => r2act('mission', 'pump', { which: 'refill', secs: 4 });
  r2PumpStop.onclick = () => r2act('mission', 'pump', { which: 'stop' });
  r2PumpReset.onclick = () => r2act('mission', 'pump', { which: 'reset' });
  r2ArmDown.onclick = () => r2act('mission', 'arm', { preset: 'down' });
  r2ArmRest.onclick = () => r2act('mission', 'arm', { preset: 'rest' });
  r2ArmUp.onclick = () => r2act('mission', 'arm', { preset: 'up' });
  r2Reset.onclick = () => pubReset(r2ROSLIB, r2ROS, '/fpms/pose/reset', 'home', 'R2');
  r2SetHome.onclick = () => pubReset(r2ROSLIB, r2ROS, '/fpms/pose/reset', 'sethome', 'R2');
  r2Sensors.textContent = t('r2_sensors_off');
  r2Sensors.onclick = () => r2act('mission', 'sensors', { on: !r2SensorsOn }).then((r) => {
    r2SensorsOn = (r && r.on !== undefined) ? !!r.on : !r2SensorsOn;
    r2Sensors.textContent = t(r2SensorsOn ? 'r2_sensors_on' : 'r2_sensors_off');
    r2Sensors.classList.toggle('on', r2SensorsOn);
  });

  // ---- Rover 2 camera: HTTP frame poll with backoff (as panel_lidar.js) --------------------------------------
  let r2CamOk = 0, r2CamFails = 0, r2CamTimer = null;
  function r2CamNext(delay) {
    clearTimeout(r2CamTimer);
    r2CamTimer = setTimeout(() => {
      if (dead) return;
      if (document.hidden) { r2CamNext(1000); return; }
      r2CamImg.src = R2_CAM_URL + '?t=' + Date.now();
    }, delay);
  }
  r2CamImg.onload = () => { r2CamOk = Date.now(); r2CamFails = 0; r2CamEmpty.style.display = 'none'; r2CamImg.style.opacity = '1'; r2CamNext(150); };
  r2CamImg.onerror = () => {
    r2CamFails += 1;
    const off = r2CamFails >= 3 && Date.now() - r2CamOk > 6000;
    if (off) { r2CamEmpty.style.display = 'grid'; r2CamImg.style.opacity = '0'; }
    r2CamNext(off ? 2000 : 400);
  };
  r2CamNext(0);

  // ---- map tools: go here, no-go areas (Rover 1's map) ------------------------------------------------------
  let mode = null, pick = null, drag = null;          // mode 'goto' | 'nogo' | 'fire'; pick = [x, y] mm; drag = [x0, y0, x1, y1]
  let fire = [];                                       // the fireline being drawn, [[x, y], ...] mm
  const FIRE_STEP = 250;                               // = the backend's FIRE_STEP_MM (burst spacing)
  function firePoints(pts) {                           // the backend's _fire_points, for the preview
    if (pts.length < 1) return [];
    const out = [pts[0]];
    let carry = 0;
    for (let i = 1; i < pts.length; i++) {
      const [x0, y0] = pts[i - 1], [x1, y1] = pts[i], seg = Math.hypot(x1 - x0, y1 - y0);
      if (seg < 1) continue;
      let d = FIRE_STEP - carry;
      for (; d <= seg; d += FIRE_STEP) out.push([x0 + (x1 - x0) * d / seg, y0 + (y1 - y0) * d / seg]);
      carry = seg - (d - FIRE_STEP);
    }
    const e = pts[pts.length - 1], l = out[out.length - 1];
    if (Math.hypot(l[0] - e[0], l[1] - e[1]) > 0.4 * FIRE_STEP) out.push(e);
    return out;
  }
  function syncTools() {
    const idle = cfg && String((cfg.dispatch || {}).state || '').indexOf('idle') === 0;
    const autoOn = !!(cfg && cfg.auto && cfg.auto.on);
    tGo.classList.toggle('on', mode === 'goto');
    tNogo.classList.toggle('on', mode === 'nogo');
    tFire.classList.toggle('on', mode === 'fire');
    tFireSend.hidden = !(mode === 'fire' && fire.length >= 2);
    tFireSend.disabled = busy || !idle || !autoOn;
    tFireSend.textContent = t('tool_fire_send') + ' (' + firePoints(fire).length + ' ' + t('fire_bursts') + ')';
    tSend.hidden = !(mode === 'goto' && pick);
    tSend.disabled = busy || !idle || !autoOn;
    tCancel.hidden = !mode;
    tClear.hidden = !(cfg && cfg.nogo && cfg.nogo.length);
    hint.hidden = !mode || (mode === 'goto' && !!pick) || (mode === 'fire' && fire.length >= 2);
    hint.textContent = mode === 'goto' ? t('hint_goto') : mode === 'nogo' ? t('hint_nogo') : mode === 'fire' ? t('hint_fire') : '';
    map1.canvas.classList.toggle('tool', !!mode);
  }
  function setMode(m) { mode = mode === m ? null : m; pick = null; drag = null; fire = []; syncTools(); }
  tGo.onclick = () => setMode('goto');
  tNogo.onclick = () => setMode('nogo');
  tFire.onclick = () => setMode('fire');
  tFireSend.onclick = async () => {
    if (fire.length < 2) return;
    const r = await act('fireline', { points: fire.map((q) => [Math.round(q[0]), Math.round(q[1])]) });
    if (r) setMode(null);
  };
  tCancel.onclick = () => setMode(null);
  tClear.onclick = () => act('nogo_set', { areas: [] });
  tSend.onclick = async () => {
    if (!pick) return;
    const r = await act('goto', { x: Math.round(pick[0]), y: Math.round(pick[1]) });
    if (r) setMode(null);
  };
  function evMm(e) {
    const tf = map1.tf;
    if (!tf) return null;
    const r = map1.canvas.getBoundingClientRect();
    const px = (e.clientX - r.left) * tf.dpr, py = (e.clientY - r.top) * tf.dpr;
    return [tf.v.x0 + (px - tf.ox) / tf.s, tf.v.y0 + (tf.H - tf.oy - py) / tf.s];
  }
  map1.canvas.addEventListener('pointerdown', (e) => {
    if (!mode) return;
    const q = evMm(e);
    if (!q) return;
    if (mode === 'goto') { pick = q; syncTools(); return; }
    if (mode === 'fire') { if (fire.length < 20) fire.push(q); syncTools(); return; }
    drag = [q[0], q[1], q[0], q[1]];
    try { map1.canvas.setPointerCapture(e.pointerId); } catch (err) { /* old browser */ }
  });
  map1.canvas.addEventListener('pointermove', (e) => {
    if (mode !== 'nogo' || !drag) return;
    const q = evMm(e);
    if (q) { drag[2] = q[0]; drag[3] = q[1]; }
  });
  map1.canvas.addEventListener('pointerup', async () => {
    if (mode !== 'nogo' || !drag) return;
    const d = drag; drag = null;
    if (Math.abs(d[2] - d[0]) < 40 || Math.abs(d[3] - d[1]) < 40) return;
    const areas = ((cfg && cfg.nogo) || []).concat([d.map((v) => Math.round(v))]);
    const r = await act('nogo_set', { areas });
    if (r && r.areas && cfg) cfg = Object.assign({}, cfg, { nogo: r.areas });
    syncTools();
  });

  // ---- maps --------------------------------------------------------------------------------------------------
  function fit(c) {
    const r = c.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    const w = Math.max(1, Math.round(r.width * dpr)), hh = Math.max(1, Math.round(r.height * dpr));
    if (c.width !== w || c.height !== hh) { c.width = w; c.height = hh; }
    return { w, h: hh, dpr };
  }
  function drawMap(m) {
    const c = m.canvas, g = c.getContext('2d');
    const { w, h: H, dpr } = fit(c);
    g.setTransform(1, 0, 0, 1, 0, 0);
    g.fillStyle = '#020a14'; g.fillRect(0, 0, w, H);
    const arena = (cfg && cfg.arena) || { w: 1300, h: 1950 };
    const v = (cfg && cfg.view) || { x0: -60, x1: arena.w + 60, y0: -60, y1: arena.h + 60 };
    const s = Math.min(w / (v.x1 - v.x0), H / (v.y1 - v.y0));
    const ox = (w - (v.x1 - v.x0) * s) / 2, oy = (H - (v.y1 - v.y0) * s) / 2;
    const P = (x, y) => [ox + (x - v.x0) * s, H - oy - (y - v.y0) * s];     // arena y points UP the screen
    m.tf = { s, ox, oy, v, H, dpr };
    // the arena and a 500 mm grid
    g.strokeStyle = 'rgba(98,168,255,.13)'; g.lineWidth = 1 * dpr;
    for (let x = 0; x <= arena.w; x += 500) { const a = P(x, 0), b = P(x, arena.h); g.beginPath(); g.moveTo(a[0], a[1]); g.lineTo(b[0], b[1]); g.stroke(); }
    for (let y = 0; y <= arena.h; y += 500) { const a = P(0, y), b = P(arena.w, y); g.beginPath(); g.moveTo(a[0], a[1]); g.lineTo(b[0], b[1]); g.stroke(); }
    const a0 = P(0, 0), a1 = P(arena.w, arena.h);
    g.strokeStyle = 'rgba(98,168,255,.55)'; g.lineWidth = 1.5 * dpr;
    g.strokeRect(a0[0], a1[1], a1[0] - a0[0], a0[1] - a1[1]);
    // targets, homes, the water bowl
    const font = Math.max(10, Math.round(11 * dpr));
    g.font = '600 ' + font + 'px system-ui';
    const mk = (cfg && cfg.markers) || {};
    const MCOL = { M1: '#ffb347', M2: '#4fe8b4', M3: '#ff5c8a' };
    for (const k in mk) {
      const p = P(mk[k].x, mk[k].y);
      g.fillStyle = MCOL[k] || '#ffffff'; g.beginPath(); g.arc(p[0], p[1], 7 * dpr, 0, Math.PI * 2); g.fill();
      g.fillStyle = '#eaf3ff'; g.fillText(k, p[0] + 9 * dpr, p[1] - 6 * dpr);
    }
    const homes = (cfg && cfg.homes) || {};
    for (const k in homes) {
      const p = P(homes[k].x, homes[k].y);
      g.strokeStyle = '#4fe8b4'; g.lineWidth = 2 * dpr; g.strokeRect(p[0] - 8 * dpr, p[1] - 8 * dpr, 16 * dpr, 16 * dpr);
    }
    if (cfg && cfg.water) {
      const p = P(cfg.water.x, cfg.water.y);
      g.fillStyle = '#62d0ff'; g.beginPath(); g.arc(p[0], p[1], 6 * dpr, 0, Math.PI * 2); g.fill();
    }
    // no-go areas (both maps show them: the rovers share the arena) + Rover 1's pending pick / drag
    const rect = (a, fill, line) => {
      const p0 = P(Math.min(a[0], a[2]), Math.max(a[1], a[3])), p1 = P(Math.max(a[0], a[2]), Math.min(a[1], a[3]));
      g.fillStyle = fill; g.fillRect(p0[0], p0[1], p1[0] - p0[0], p1[1] - p0[1]);
      g.strokeStyle = line; g.lineWidth = 2 * dpr; g.strokeRect(p0[0], p0[1], p1[0] - p0[0], p1[1] - p0[1]);
    };
    for (const a of ((cfg && cfg.nogo) || [])) rect(a, 'rgba(255,92,138,.22)', '#ff5c8a');
    if (m.r1 && drag) rect(drag, 'rgba(255,92,138,.12)', '#ffb347');
    if (m.r1 && fire.length) {                       // the fireline being drawn + where the bursts will land
      g.strokeStyle = '#ff8c42'; g.lineWidth = 3 * dpr; g.setLineDash([8 * dpr, 6 * dpr]);
      g.beginPath();
      fire.forEach((q, i) => { const p = P(q[0], q[1]); if (i) g.lineTo(p[0], p[1]); else g.moveTo(p[0], p[1]); });
      g.stroke(); g.setLineDash([]);
      g.fillStyle = 'rgba(98,208,255,.85)';
      for (const q of firePoints(fire)) { const p = P(q[0], q[1]); g.beginPath(); g.arc(p[0], p[1], 5 * dpr, 0, Math.PI * 2); g.fill(); }
    }
    if (m.r1 && pick) {
      const p = P(pick[0], pick[1]);
      g.strokeStyle = '#ffb347'; g.lineWidth = 2.5 * dpr;
      g.beginPath(); g.arc(p[0], p[1], 10 * dpr, 0, Math.PI * 2); g.moveTo(p[0] - 16 * dpr, p[1]); g.lineTo(p[0] + 16 * dpr, p[1]);
      g.moveTo(p[0], p[1] - 16 * dpr); g.lineTo(p[0], p[1] + 16 * dpr); g.stroke();
    }
    const now = Date.now();
    const pose = m.pose && now - m.poseAt < STALE_MS ? m.pose : null;
    // trail
    if (m.trail.length > 1) {
      g.strokeStyle = m.color; g.globalAlpha = 0.35; g.lineWidth = 2 * dpr; g.beginPath();
      m.trail.forEach((q, i) => { const p = P(q[0], q[1]); if (i) g.lineTo(p[0], p[1]); else g.moveTo(p[0], p[1]); });
      g.stroke(); g.globalAlpha = 1;
    }
    // the scan (only with a fresh pose AND a fresh scan)
    if (pose && m.scan && now - m.scanAt < STALE_MS) {
      const sc = m.scan;
      const th0 = (pose.h + (m.r1 ? LASER_YAW_DEG : 0)) * Math.PI / 180;
      g.fillStyle = '#c9a8ff';
      const n = (sc.ranges || []).length, rmax = sc.range_max || 12;
      for (let i = 0; i < n; i++) {
        const r = sc.ranges[i];
        if (r === null || !isFinite(r) || r < SCAN_FLOOR_M || r >= rmax) continue;
        const ang = th0 + sc.angle_min + i * sc.angle_increment;
        const p = P(pose.x + r * 1000 * Math.cos(ang), pose.y + r * 1000 * Math.sin(ang));
        g.fillRect(p[0] - 1.5 * dpr, p[1] - 1.5 * dpr, 3 * dpr, 3 * dpr);
      }
    }
    // the rover: a triangle pointing where it faces
    if (pose) {
      const p = P(pose.x, pose.y), a = pose.h * Math.PI / 180, L = 16 * dpr;
      const q = (da, r) => [p[0] + Math.cos(a + da) * r, p[1] - Math.sin(a + da) * r];
      const f = q(0, L), l = q(2.5, L * 0.75), rr = q(-2.5, L * 0.75);
      g.fillStyle = m.color; g.strokeStyle = '#ffffff'; g.lineWidth = 1.5 * dpr;
      g.beginPath(); g.moveTo(f[0], f[1]); g.lineTo(l[0], l[1]); g.lineTo(rr[0], rr[1]); g.closePath(); g.fill(); g.stroke();
    } else {
      g.fillStyle = '#8fa6bf'; g.font = '500 ' + Math.round(13 * dpr) + 'px system-ui';
      g.textAlign = 'center'; g.fillText(t('state_offline'), w / 2, H / 2); g.textAlign = 'start';
    }
  }
  function addTrail(m) {
    const last = m.trail[m.trail.length - 1];
    if (!last || Math.hypot(last[0] - m.pose.x, last[1] - m.pose.y) > 20) { m.trail.push([m.pose.x, m.pose.y]); if (m.trail.length > 400) m.trail.shift(); }
  }
  const yawOf = (q) => Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)) * 180 / Math.PI;
  function logLine(box, m, max) {                         // one /rosout line (rcl_interfaces/msg/Log) -> a capped, auto-following tail
    const lvl = (m && m.level) || 0;
    if (lvl < 20) return;                                  // skip DEBUG; show INFO / WARN / ERROR+
    // 2026-11-29 operator: THINKING, not raw logs. Show the rover's own fpms_* reasoning and any
    // real error; drop nav2 / TF timestamp spam that buried it.
    const _nm = String((m && m.name) || ''), _msg = String((m && m.msg) || '');
    if (/Message Filter dropping|Lookup would require|lookupTransform|extrapolation into the (past|future)|canTransform/i.test(_msg)) return;
    const _mine = /^fpms_/.test(_nm) && !/^fpms_odom_tf/.test(_nm);
    if (!_mine && lvl < 40) return;                        // others: only real errors get through
    const row = h('div', { cls: lvl >= 40 ? 'lg err' : lvl >= 30 ? 'lg warn' : 'lg' });
    row.appendChild(h('span', { cls: 'nm', text: (m.name || '') + ' ' }));
    row.appendChild(document.createTextNode(String(m.msg || '')));
    const atBottom = box.scrollTop + box.clientHeight >= box.scrollHeight - 24;
    box.appendChild(row);
    while (box.childNodes.length > (max || 80)) box.removeChild(box.firstChild);
    if (atBottom) box.scrollTop = box.scrollHeight;        // follow the tail unless the operator scrolled up
  }

  // ---- rosbridges (throttled: the rovers' Wi-Fi is shared) ------------------------------------------------------
  const unsubs = [];
  const conns = [];
  async function link(url, setup) {
    try {
      const { ROSLIB, ros } = await connect(url);
      if (dead) { release(url); return; }
      conns.push(url);
      setup(ROSLIB, ros);
    } catch (e) { /* offline: the tiles say so */ }
  }
  function r1Setup(R, ros) {
    r1ROSLIB = R; r1ROS = ros;
    unsubs.push(subscribe(R, ros, '/fpms/arena_pose', 'geometry_msgs/msg/PoseStamped', (m) => {
      const p = m.pose.position;
      map1.pose = { x: p.x, y: p.y, h: yawOf(m.pose.orientation) }; map1.poseAt = Date.now(); addTrail(map1);
    }, { throttle_rate: 200, queue_length: 1 }));
    unsubs.push(subscribe(R, ros, '/scan_fixed', 'sensor_msgs/msg/LaserScan', (m) => { map1.scan = m; map1.scanAt = Date.now(); },
      { throttle_rate: 250, queue_length: 1 }));
    unsubs.push(subscribe(R, ros, '/camera/preview/compressed', 'sensor_msgs/msg/CompressedImage', (m) => {
      if (m && m.data) { camImg.src = 'data:image/' + (String(m.format || '').indexOf('png') >= 0 ? 'png' : 'jpeg') + ';base64,' + m.data; camAt = Date.now(); }
    }, { throttle_rate: 400, queue_length: 1 }));
    unsubs.push(subscribe(R, ros, '/thermal/image/compressed', 'sensor_msgs/msg/CompressedImage', (m) => {
      if (m && m.data) { thermImg.src = 'data:image/png;base64,' + m.data; thermAt = Date.now(); }
    }, { throttle_rate: 500, queue_length: 1 }));
    unsubs.push(subscribe(R, ros, '/voltage', 'std_msgs/msg/Float32', (m) => {
      if (m && m.data > 3) { r1Batt = m.data; r1BattAt = Date.now(); }
    }, { throttle_rate: 2000, queue_length: 1 }));
    unsubs.push(subscribe(R, ros, '/rosout', 'rcl_interfaces/msg/Log', (m) => logLine(r1Log, m, 80),
      { throttle_rate: 300, queue_length: 1 }));
  }
  function ensureR1(url) {                                 // follow the LIVE R1 rosbridge (cfg.rosbridge) - DHCP-safe; re-link if it changes
    if (!url || url === r1Conn) return;
    if (r1Conn) { try { release(r1Conn); } catch (e) { /* gone */ } }
    r1Conn = url;
    link(url, r1Setup);
  }
  link(R2_URL, (R, ros) => {
    r2ROSLIB = R; r2ROS = ros;
    unsubs.push(subscribe(R, ros, '/fpms/pose/arena', 'geometry_msgs/msg/PoseStamped', (m) => {
      const p = m.pose.position;                                  // Rover 2 publishes metres
      map2.pose = { x: p.x * 1000, y: p.y * 1000, h: yawOf(m.pose.orientation) }; map2.poseAt = Date.now(); addTrail(map2);
    }, { throttle_rate: 200, queue_length: 1 }));
    unsubs.push(subscribe(R, ros, '/scan_lidar', 'sensor_msgs/msg/LaserScan', (m) => { map2.scan = m; map2.scanAt = Date.now(); },
      { throttle_rate: 250, queue_length: 1 }));
    unsubs.push(subscribe(R, ros, '/fpms/mission/batt_v', 'std_msgs/msg/Float32', (m) => {
      if (m && m.data > 3) { r2Batt = m.data; r2BattAt = Date.now(); }
    }, { throttle_rate: 2000, queue_length: 1 }));
    unsubs.push(subscribe(R, ros, '/rosout', 'rcl_interfaces/msg/Log', (m) => logLine(r2Log, m, 80),
      { throttle_rate: 300, queue_length: 1 }));
  });

  // ---- the language list + saved choice ---------------------------------------------------------------------
  async function loadDict(code) {
    if (code === 'en') return EN;
    const r = await fetch('i18n/community/' + encodeURIComponent(code) + '.json', { cache: 'no-cache' });
    if (!r.ok) throw new Error('HTTP ' + r.status);
    return Object.assign({}, EN, await r.json());
  }
  async function setLang(code) {
    try {
      dict = await loadDict(code);
      lang = code;
    } catch (e) {
      dict = EN; lang = 'en';
    }
    try { localStorage.setItem(LANG_KEY, lang); } catch (e) { /* storage blocked: the choice lasts this page */ }
    if (langSel.value !== lang) langSel.value = lang;
    applyLang();
  }
  langSel.onchange = () => setLang(langSel.value);
  (async () => {
    try {
      const r = await fetch('i18n/community/index.json', { cache: 'no-cache' });
      if (r.ok) {
        const list = await r.json();                 // [{code, name, rtl}] - name in its own language
        langList = list;
        langSel.replaceChildren(...list.map((l) => h('option', { text: l.name, attr: { value: l.code } })));
      }
    } catch (e) { /* only English */ }
    let saved = 'en';
    try { saved = localStorage.getItem(LANG_KEY) || 'en'; } catch (e) { /* storage blocked */ }
    setLang(saved);
  })();

  // ---- loop ------------------------------------------------------------------------------------------------
  const tick = setInterval(() => {
    drawMap(map1); drawMap(map2);
    const now = Date.now();
    camImg.style.opacity = now - camAt < STALE_MS ? '1' : '0';
    camEmpty.style.display = now - camAt < STALE_MS ? 'none' : 'grid';
    thermImg.style.opacity = now - thermAt < STALE_MS ? '1' : '0';
    thermEmpty.style.display = now - thermAt < STALE_MS ? 'none' : 'grid';
    syncStatus();
  }, 250);

  function update(full) {
    const p = (full || {}).panels || {};
    cfg = p.map || cfg;
    lidar = p.lidar || lidar;
    zones = p.zones || zones;
    ensureR1((cfg && cfg.rosbridge) || R1_DEFAULT);        // the live R1 rosbridge (DHCP-safe); fallback otherwise
    syncAll();
  }
  if (api && api.state) update(api.state);
  ensureR1((cfg && cfg.rosbridge) || R1_DEFAULT);          // link R1 even if no initial state arrived
  applyLang();

  return {
    update,
    destroy() {
      dead = true;
      clearInterval(tick);
      clearTimeout(r2CamTimer);
      for (const u of unsubs) { try { u(); } catch (e) { /* gone */ } }
      for (const url of conns) release(url);
    },
  };
}
