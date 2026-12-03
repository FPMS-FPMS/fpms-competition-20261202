/*
 * FPMS Cortex - CAMERA / VISION panel UI.
 *
 * The backend (backend/panel_camera.py) owns the HARDWARE: it enumerates
 * /dev/video*, reads and writes V4L2 controls with ioctl and reads every write
 * back, and it names and writes snapshot files. This file owns the PIXELS,
 * because the backend deliberately does not: state().pixels_are_the_browsers_job
 * is true and resolution_owner is "browser".
 *
 * WHAT WAS MEASURED ON THIS MACHINE BEFORE THIS FILE WAS WRITTEN
 * --------------------------------------------------------------
 * 1. SECURE CONTEXT. Checked, not assumed, in Chrome 152 headless here:
 *      http://127.0.0.1:8914  -> isSecureContext true,  navigator.mediaDevices
 *                                present, getUserMedia() resolved.
 *      http://192.168.0.24:8915 -> isSecureContext false, and
 *                                navigator.mediaDevices is UNDEFINED - not a
 *                                rejected promise, an undefined property. So
 *                                `navigator.mediaDevices.getUserMedia` throws
 *                                TypeError before any permission prompt.
 *    That second case is the normal one at a venue: Cortex reached over
 *    `fpms hotspot` on 192.168.137.1 is an insecure origin and the camera is
 *    simply not there. This panel detects it and says so, with the fix
 *    (browse to 127.0.0.1, e.g. `ssh -L 8787:127.0.0.1:8787`), instead of
 *    throwing a TypeError into the console.
 * 2. WebGL2 is available (headless here it is SwiftShader; on the real box it
 *    is the HD 620). MAX_TEXTURE_SIZE 8192. All passes below are WebGL2
 *    (GLSL ES 3.00). If WebGL2 is missing the panel falls back to showing the
 *    raw <video> and says the shader modes are unavailable - it does not
 *    pretend.
 * 3. This laptop has TWO cores. Per-pixel work in JS is not viable at 30 fps,
 *    so every pixel operation here is a shader pass. The only pixels JS ever
 *    touches are 20x12 reduced cells (960 bytes) read back at 10 Hz.
 *
 * PRIVACY - the reason several choices below look paranoid
 * --------------------------------------------------------
 * This OS ships a known default password. A camera that can be left running
 * quietly is a real problem, so:
 *   - the camera NEVER starts on its own. Not on mount, not on update, not
 *     when the panel becomes visible again after being hidden.
 *   - while a track is live there is a red pulsing LIVE bar pinned to the top
 *     of the panel, an outline on the whole panel, and "* LIVE" is prepended
 *     to document.title so the tab shows it even unfocused. All three are
 *     removed the instant the track ends.
 *   - OFF is one click, is always reachable while live, and is also bound to
 *     Escape. It calls track.stop() on every track, drops srcObject, and then
 *     VERIFIES track.readyState === "ended" before claiming the camera is off.
 *   - the stream is released when the panel is hidden (IntersectionObserver),
 *     when the document is hidden (visibilitychange), on pagehide, and on
 *     destroy().
 *   - a watchdog turns the camera off after an idle period even if the user
 *     walked away with the panel open.
 *
 * CONTRACT
 * --------
 *   mount(rootElement, api) -> { update(state), destroy(), refresh(), state }
 *   export default { mount, PALETTE }
 * `api` may be either shape and this file detects which:
 *   NEW:  api.call(panel, action, params) -> Promise, api.state = telemetry
 *   OLD:  api.getState(), api.call(action, params), api.subscribe(cb)
 *         (what panel_audio.js / panel_net.js are handed)
 * With no api at all it falls back to /api/state, /api/stream, /api/action,
 * exactly like the other panels.
 */

export const PALETTE = { bg: "#090a16", accent: "#a97bff", cool: "#62a8ff", fg: "#eaeaf8" };

const PANEL = "camera";

/* ------------------------------------------------------------------ tuning */
const MOTION_W_MIN = 128;          // motion buffer width clamp
const MOTION_W_MAX = 320;
const GRID_W = 20, GRID_H = 12;    // region grid; 20*12*4 = 960 bytes readback
const GRID_STEPS = 6;              // samples per axis per cell in the reduce pass
const READBACK_EVERY = 3;          // sample the grid every Nth frame (~10 Hz)
const HUD_EVERY_MS = 220;          // HUD text refresh (string churn, throttled)
const WARMUP_FRAMES = 12;          // no motion verdicts until the pipe is primed
const MAX_BOXES = 24;              // pooled overlay divs, never allocated per frame
const AUTOSNAP_MIN_MS = 12000;     // floor between alarm snapshots
const CTRL_DEBOUNCE_MS = 110;      // slider -> set_control trailing debounce
const IDLE_OFF_DEFAULT_S = 600;    // camera watchdog

const MODES = [
  { id: 0, key: "RAW",     label: "RAW",     hint: "untouched sensor feed" },
  { id: 1, key: "THERMAL", label: "THERMAL", hint: "false-colour on the FPMS fire ramp" },
  { id: 2, key: "EDGE",    label: "EDGE",    hint: "Sobel gradient magnitude" },
  { id: 3, key: "SCAN",    label: "SCAN",    hint: "scanline / glitch, CRT identity" },
  { id: 4, key: "MOTION",  label: "MOTION",  hint: "frame difference, alarm view" },
];

/* -------------------------------------------------------------------- GLSL */
/* One fullscreen triangle from gl_VertexID: no attribute buffers, no VBO, and
 * nothing to bind per pass but the textures. */
const VERT = `#version 300 es
precision highp float;
out vec2 vUV;
void main() {
  vec2 p = vec2(float((gl_VertexID << 1) & 2), float(gl_VertexID & 2));
  vUV = p;
  gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);
}`;

/* Pass 1: camera -> luma, downsampled, 5-tap blurred. The blur is not
 * cosmetic: sensor noise on this UVC cam at low light is what produces false
 * motion, and blurring before differencing is the cheapest way to kill it. */
const FS_LUMA = `#version 300 es
precision highp float;
uniform sampler2D uSrc;
uniform vec2 uTexel;
uniform float uMirror;
in vec2 vUV;
out vec4 frag;
float L(vec2 uv) { return dot(texture(uSrc, uv).rgb, vec3(0.299, 0.587, 0.114)); }
void main() {
  vec2 uv = vec2(mix(vUV.x, 1.0 - vUV.x, uMirror), vUV.y);
  float s = L(uv)
          + L(uv + vec2(uTexel.x, 0.0)) + L(uv - vec2(uTexel.x, 0.0))
          + L(uv + vec2(0.0, uTexel.y)) + L(uv - vec2(0.0, uTexel.y));
  frag = vec4(s * 0.2, 0.0, 0.0, 1.0);
}`;

/* Pass 2: |cur - prev| -> thresholded motion, with temporal decay so a
 * genuine event stays visible for a moment instead of flickering for one
 * frame. uWarm is 0 until the ping-pong has real history in both buffers. */
const FS_DIFF = `#version 300 es
precision highp float;
uniform sampler2D uCur;
uniform sampler2D uPrev;
uniform sampler2D uAcc;
uniform float uThresh;
uniform float uDecay;
uniform float uWarm;
in vec2 vUV;
out vec4 frag;
void main() {
  float c = texture(uCur, vUV).r;
  float p = texture(uPrev, vUV).r;
  float d = abs(c - p);
  float m = smoothstep(uThresh, uThresh * 2.0 + 0.004, d) * uWarm;
  float a = max(m, texture(uAcc, vUV).r * uDecay);
  frag = vec4(a, d, c, 1.0);
}`;

/* Pass 3: reduce the motion buffer to a GRID_W x GRID_H grid.
 *   R = max accumulated motion in the cell   (region detection)
 *   G = mean accumulated motion              (alarm score)
 *   B = mean luma                            (thermal auto-range)
 *   A = max luma                             (thermal auto-range)
 * This is the ONLY thing JS reads back, and it is 960 bytes. */
const FS_GRID = `#version 300 es
precision highp float;
#define STEPS ${GRID_STEPS}
uniform sampler2D uAcc;
uniform vec2 uCell;
in vec2 vUV;
out vec4 frag;
void main() {
  vec2 base = floor(vUV / uCell) * uCell;
  float mx = 0.0, sum = 0.0, lmx = 0.0, lsum = 0.0;
  for (int y = 0; y < STEPS; y++) {
    for (int x = 0; x < STEPS; x++) {
      vec2 uv = base + (vec2(float(x), float(y)) + 0.5) / float(STEPS) * uCell;
      vec4 t = texture(uAcc, uv);
      mx = max(mx, t.r); sum += t.r;
      lmx = max(lmx, t.b); lsum += t.b;
    }
  }
  float n = float(STEPS * STEPS);
  frag = vec4(mx, sum / n, lsum / n, lmx);
}`;

/* Pass 4: what you actually look at. One shader, five modes, because a
 * program switch per frame is cheaper than five canvases. */
const FS_VIEW = `#version 300 es
precision highp float;
uniform sampler2D uCam;
uniform sampler2D uAcc;
uniform vec2 uTexel;
uniform float uMirror;
uniform int   uMode;
uniform float uOverlay;
uniform float uTime;
uniform float uLo;
uniform float uHi;
uniform float uGlitch;
uniform float uAlarm;
in vec2 vUV;
out vec4 frag;

const vec3 BG     = vec3(0.043, 0.059, 0.078);   /* #090a16 */
const vec3 ACCENT = vec3(1.000, 0.420, 0.102);   /* #a97bff */
const vec3 COOL   = vec3(0.247, 0.725, 0.847);   /* #62a8ff */
const vec3 FG     = vec3(0.910, 0.929, 0.953);   /* #eaeaf8 */

/* The FPMS fire ramp. Anchored on the panel palette so a thermal frame and
 * the chrome around it are the same identity: near-black -> deep teal ->
 * cool cyan -> violet bridge -> accent orange -> ember yellow -> paper. */
vec3 fire(float t) {
  t = clamp(t, 0.0, 1.0);
  vec3 c;
  if      (t < 0.18) c = mix(BG,                      vec3(0.071,0.188,0.278), t / 0.18);
  else if (t < 0.36) c = mix(vec3(0.071,0.188,0.278), COOL,                    (t - 0.18) / 0.18);
  else if (t < 0.52) c = mix(COOL,                    vec3(0.616,0.420,0.690), (t - 0.36) / 0.16);
  else if (t < 0.68) c = mix(vec3(0.616,0.420,0.690), ACCENT,                  (t - 0.52) / 0.16);
  else if (t < 0.86) c = mix(ACCENT,                  vec3(1.000,0.761,0.318), (t - 0.68) / 0.18);
  else               c = mix(vec3(1.000,0.761,0.318), FG,                      (t - 0.86) / 0.14);
  return c;
}

float luma(vec2 uv) { return dot(texture(uCam, uv).rgb, vec3(0.299, 0.587, 0.114)); }

float sobel(vec2 uv) {
  float tl = luma(uv + vec2(-uTexel.x,  uTexel.y)), t = luma(uv + vec2(0.0,  uTexel.y));
  float tr = luma(uv + vec2( uTexel.x,  uTexel.y)), l = luma(uv + vec2(-uTexel.x, 0.0));
  float r  = luma(uv + vec2( uTexel.x,  0.0));
  float bl = luma(uv + vec2(-uTexel.x, -uTexel.y)), b = luma(uv + vec2(0.0, -uTexel.y));
  float br = luma(uv + vec2( uTexel.x, -uTexel.y));
  float gx = -tl - 2.0 * l - bl + tr + 2.0 * r + br;
  float gy =  tl + 2.0 * t + tr - bl - 2.0 * b - br;
  return length(vec2(gx, gy));
}

float hash(vec2 p) { return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453); }

void main() {
  vec2 uv = vec2(mix(vUV.x, 1.0 - vUV.x, uMirror), vUV.y);
  vec3 col;

  if (uMode == 1) {                                   /* THERMAL */
    float y = luma(uv);
    col = fire((y - uLo) / max(uHi - uLo, 0.02));
  } else if (uMode == 2) {                            /* EDGE */
    float e = clamp(sobel(uv) * 0.9, 0.0, 1.0);
    col = mix(BG, mix(COOL, ACCENT, smoothstep(0.35, 0.95, e)), smoothstep(0.06, 0.5, e));
  } else if (uMode == 3) {                            /* SCAN / glitch */
    float bandY = floor(uv.y * 28.0);
    float jump  = (hash(vec2(bandY, floor(uTime * 7.0))) - 0.5) * 0.06 * uGlitch;
    float roll   = fract(uTime * 0.22);
    float nearRoll = smoothstep(0.06, 0.0, abs(fract(uv.y + roll) - 0.5) - 0.44);
    vec2 duv = uv + vec2(jump * step(0.86, hash(vec2(bandY, 3.0))), 0.0);
    float sep = (0.0016 + 0.006 * nearRoll) * uGlitch;
    col = vec3(texture(uCam, duv + vec2(sep, 0.0)).r,
               texture(uCam, duv).g,
               texture(uCam, duv - vec2(sep, 0.0)).b);
    col *= 0.72 + 0.28 * sin(vUV.y * 1400.0);                 /* scanlines */
    col += ACCENT * 0.10 * nearRoll;
    col = mix(col, col * vec3(1.05, 0.98, 0.92), 0.5);
  } else if (uMode == 4) {                            /* MOTION */
    float y = luma(uv);
    float a = texture(uAcc, uv).r;
    float d = texture(uAcc, uv).g;
    col = mix(BG, vec3(y * 0.42), 0.85);                       /* dim ghost */
    col = mix(col, COOL, clamp(d * 4.0, 0.0, 1.0) * 0.45);     /* raw delta */
    col = mix(col, ACCENT, clamp(a, 0.0, 1.0));                /* held motion */
  } else {                                            /* RAW */
    col = texture(uCam, uv).rgb;
  }

  if (uMode != 4 && uOverlay > 0.0) {
    float a = texture(uAcc, uv).r;
    float ring = smoothstep(0.25, 0.45, a) * (1.0 - smoothstep(0.55, 0.85, a));
    col = mix(col, ACCENT, clamp(a, 0.0, 1.0) * 0.45 * uOverlay);
    col += ACCENT * ring * 0.35 * uOverlay;
  }

  /* Alarm wash: unmistakable on the image itself, not only in the chrome. */
  if (uAlarm > 0.0) {
    /* A thin breathing frame. It has to be unmissable without hiding the
     * picture or the HUD chips that sit in the same corner. */
    float edge = 1.0 - smoothstep(0.0, 0.022, min(min(vUV.x, 1.0 - vUV.x), min(vUV.y, 1.0 - vUV.y)));
    col = mix(col, ACCENT, edge * uAlarm * (0.45 + 0.35 * sin(uTime * 9.0)));
  }

  float vig = smoothstep(1.25, 0.35, length((vUV - 0.5) * vec2(1.15, 1.0)) * 1.6);
  col *= mix(0.82, 1.0, vig);
  col += (hash(vUV * 811.0 + uTime) - 0.5) * 0.012;            /* dither */
  frag = vec4(col, 1.0);
}`;

/* --------------------------------------------------------------------- CSS */
const CSS = `
.fcam {
  --bg: ${PALETTE.bg}; --accent: ${PALETTE.accent}; --cool: ${PALETTE.cool}; --fg: ${PALETTE.fg};
  --dim: color-mix(in srgb, var(--fg) 54%, transparent);
  --faint: color-mix(in srgb, var(--fg) 12%, transparent);
  --hair: color-mix(in srgb, var(--fg) 8%, transparent);
  --panel: color-mix(in srgb, var(--fg) 4%, var(--bg));
  --panel2: color-mix(in srgb, var(--fg) 7%, var(--bg));
  --live: #ff3b30; --good: #3fd88a; --warn: #ffb020;
  background: var(--bg); color: var(--fg);
  font: 14px/1.5 ui-sans-serif, system-ui, -apple-system, "Segoe UI", sans-serif;
  padding: 20px; display: flex; flex-direction: column; gap: 16px; box-sizing: border-box;
  position: relative; min-height: 100%;
}
.fcam * { box-sizing: border-box; }
.fcam h1 { font-size: 15px; letter-spacing: .18em; text-transform: uppercase; margin: 0; font-weight: 650; }
.fcam h1 span { color: var(--accent); }
.fcam h2 { font-size: 11px; letter-spacing: .16em; text-transform: uppercase;
           color: var(--dim); margin: 0 0 10px; font-weight: 600; }
.fc-head { display: flex; align-items: baseline; gap: 14px; flex-wrap: wrap; }
.fc-sub { color: var(--dim); font-size: 12px; }
.fc-mono { font-family: ui-monospace, "JetBrains Mono", "DejaVu Sans Mono", monospace; }

/* ---- the privacy bar: the single most important element on this panel ---- */
.fc-live { position: sticky; top: 0; z-index: 30; display: flex; align-items: center;
  gap: 12px; padding: 10px 14px; border-radius: 10px; border: 1px solid var(--hair);
  background: var(--panel); font-size: 12px; letter-spacing: .06em; }
.fc-live.on { border-color: var(--live);
  background: linear-gradient(90deg, color-mix(in srgb, var(--live) 26%, var(--bg)), var(--panel) 55%);
  box-shadow: 0 0 0 1px color-mix(in srgb, var(--live) 45%, transparent),
              0 0 26px color-mix(in srgb, var(--live) 22%, transparent); }
.fc-dot { width: 12px; height: 12px; border-radius: 50%; background: var(--faint); flex: none; }
.fc-live.on .fc-dot { background: var(--live); animation: fc-pulse 1.15s ease-in-out infinite; }
@keyframes fc-pulse {
  0%,100% { box-shadow: 0 0 0 0 color-mix(in srgb, var(--live) 85%, transparent); opacity: 1; }
  50%     { box-shadow: 0 0 0 9px color-mix(in srgb, var(--live) 0%, transparent); opacity: .55; }
}
@media (prefers-reduced-motion: reduce) { .fc-live.on .fc-dot { animation: none; } }
.fc-live b { letter-spacing: .2em; font-weight: 700; }
.fc-live .fc-spacer { margin-left: auto; }
.fcam.live { outline: 1px solid color-mix(in srgb, var(--live) 55%, transparent); outline-offset: -1px; }

.fc-grid { display: grid; grid-template-columns: minmax(360px, 1.55fr) minmax(300px, 1fr);
           gap: 16px; align-items: start; }
@media (max-width: 900px) { .fc-grid { grid-template-columns: 1fr; } }
.fc-card { background: var(--panel); border: 1px solid var(--hair); border-radius: 12px; padding: 14px; }
.fc-col { display: flex; flex-direction: column; gap: 14px; }

/* ---- viewport ---- */
.fc-stage { position: relative; width: 100%; aspect-ratio: 16 / 9; background: #05070a;
  border: 1px solid var(--hair); border-radius: 10px; overflow: hidden; }
.fcam.live .fc-stage { border-color: color-mix(in srgb, var(--live) 45%, transparent); }
.fcam.alarm .fc-stage { border-color: var(--accent);
  box-shadow: inset 0 0 0 1px var(--accent), 0 0 24px color-mix(in srgb, var(--accent) 26%, transparent); }
.fc-stage canvas, .fc-stage video { position: absolute; inset: 0; width: 100%; height: 100%;
  display: block; object-fit: contain; background: #05070a; }
.fc-stage video.hidden { opacity: 0; pointer-events: none; }
.fc-off { position: absolute; inset: 0; display: flex; flex-direction: column; align-items: center;
  justify-content: center; gap: 10px; text-align: center; padding: 20px; color: var(--dim);
  background: repeating-linear-gradient(135deg, #05070a 0 12px, #080d13 12px 24px); }
.fc-off strong { color: var(--fg); letter-spacing: .18em; font-size: 13px; }
.fc-off .fc-lens { width: 46px; height: 46px; border-radius: 50%; border: 2px solid var(--faint);
  display: grid; place-items: center; color: var(--faint); font-size: 20px; }

.fc-hud { position: absolute; left: 10px; top: 10px; z-index: 6; display: flex; gap: 8px;
  flex-wrap: wrap; pointer-events: none; }
.fc-chip { background: color-mix(in srgb, #05070a 72%, transparent); border: 1px solid var(--hair);
  border-radius: 6px; padding: 3px 8px; font-size: 11px; letter-spacing: .08em;
  font-family: ui-monospace, monospace; color: var(--fg); backdrop-filter: blur(3px); }
.fc-chip.hot { border-color: var(--accent); color: var(--accent); }
.fc-chip.cool { border-color: var(--cool); color: var(--cool); }
.fc-boxes { position: absolute; inset: 0; z-index: 5; pointer-events: none; }
.fc-box { position: absolute; border: 1px solid var(--accent); border-radius: 2px;
  box-shadow: 0 0 10px color-mix(in srgb, var(--accent) 40%, transparent);
  display: none; }
.fc-box::after { content: attr(data-n); position: absolute; top: -14px; left: 0; font-size: 9px;
  letter-spacing: .1em; color: var(--accent); font-family: ui-monospace, monospace; }
.fc-alarmtag { position: absolute; right: 10px; top: 10px; z-index: 7; display: none;
  padding: 4px 10px; border-radius: 6px; background: var(--accent); color: #14100b;
  font-weight: 700; font-size: 11px; letter-spacing: .18em; }
.fcam.alarm .fc-alarmtag { display: block; animation: fc-blink .7s steps(2) infinite; }
@keyframes fc-blink { 50% { opacity: .35; } }

/* ---- controls ---- */
.fc-row { display: flex; gap: 8px; flex-wrap: wrap; align-items: center; }
.fc-btn { appearance: none; border: 1px solid var(--faint); background: var(--panel2); color: var(--fg);
  border-radius: 8px; padding: 8px 13px; font: inherit; font-size: 12px; letter-spacing: .08em;
  cursor: pointer; transition: border-color .12s, background .12s, color .12s; }
.fc-btn:hover:not(:disabled) { border-color: var(--cool); color: var(--cool); }
.fc-btn:disabled { opacity: .38; cursor: not-allowed; }
.fc-btn.on { border-color: var(--accent); color: var(--accent);
  background: color-mix(in srgb, var(--accent) 12%, var(--panel2)); }
.fc-btn.go { border-color: var(--good); color: var(--good); }
.fc-btn.kill { border-color: var(--live); color: var(--live); font-weight: 700; }
.fc-btn.kill:hover:not(:disabled) { background: var(--live); color: #090a16; border-color: var(--live); }
.fc-seg { display: flex; gap: 6px; flex-wrap: wrap; }
.fc-slider { display: grid; grid-template-columns: 1fr auto; gap: 2px 10px; align-items: center;
  margin: 0 0 11px; }
.fc-slider label { font-size: 12px; color: var(--dim); }
.fc-slider .fc-val { font-family: ui-monospace, monospace; font-size: 12px; color: var(--fg); }
.fc-slider input[type=range] { grid-column: 1 / -1; width: 100%; accent-color: var(--accent);
  height: 20px; margin: 0; }
.fc-slider.dis { opacity: .45; }
.fc-slider .fc-why { grid-column: 1 / -1; font-size: 11px; color: var(--warn); }
.fc-slider .fc-drv { grid-column: 1 / -1; font-size: 10px; color: var(--dim);
  font-family: ui-monospace, monospace; }
.fc-sel { background: var(--panel2); color: var(--fg); border: 1px solid var(--faint);
  border-radius: 8px; padding: 7px 9px; font: inherit; font-size: 12px; }
.fc-note { font-size: 11px; color: var(--dim); line-height: 1.6; }
.fc-warn { border-left: 2px solid var(--warn); padding-left: 10px; color: var(--warn); font-size: 11.5px;
  margin: 8px 0; line-height: 1.55; }
.fc-bad  { border-left: 2px solid var(--live); padding-left: 10px; color: var(--live); font-size: 12px;
  margin: 8px 0; line-height: 1.55; }
.fc-kv { display: flex; justify-content: space-between; gap: 10px; font-size: 12px; padding: 3px 0;
  border-bottom: 1px dashed var(--hair); }
.fc-kv:last-child { border-bottom: 0; }
.fc-kv span:last-child { font-family: ui-monospace, monospace; color: var(--dim); }
.fc-meter { height: 6px; border-radius: 3px; background: var(--faint); overflow: hidden; margin: 6px 0 2px; }
.fc-meter i { display: block; height: 100%; width: 0%; background: var(--cool); transition: width .1s linear; }
.fc-meter.hot i { background: var(--accent); }
.fc-log { max-height: 132px; overflow: auto; font-family: ui-monospace, monospace; font-size: 11px;
  color: var(--dim); display: flex; flex-direction: column-reverse; gap: 3px; }
.fc-log b { color: var(--accent); font-weight: 600; }
.fc-shots { display: grid; grid-template-columns: repeat(auto-fill, minmax(96px, 1fr)); gap: 8px; }
.fc-shot { border: 1px solid var(--hair); border-radius: 8px; overflow: hidden; background: var(--panel2);
  position: relative; }
.fc-shot img { width: 100%; height: 62px; object-fit: cover; display: block; background: #05070a; }
.fc-shot .fc-ph { height: 62px; display: grid; place-items: center; color: var(--faint); font-size: 20px; }
.fc-shot .fc-cap { font-size: 9.5px; font-family: ui-monospace, monospace; color: var(--dim);
  padding: 4px 5px; word-break: break-all; line-height: 1.35; }
.fc-shot button { position: absolute; top: 3px; right: 3px; width: 19px; height: 19px; border-radius: 5px;
  border: 1px solid var(--faint); background: color-mix(in srgb, #05070a 76%, transparent);
  color: var(--dim); cursor: pointer; font-size: 11px; line-height: 1; padding: 0; }
.fc-shot button:hover { color: var(--live); border-color: var(--live); }
.fc-flash { position: absolute; inset: 0; background: var(--fg); opacity: 0; pointer-events: none; z-index: 9; }
.fc-flash.go { animation: fc-flash .38s ease-out; }
@keyframes fc-flash { from { opacity: .8; } to { opacity: 0; } }
`;

/* ------------------------------------------------------------------ WebGL2 */

function compileShader(gl, type, src) {
  const sh = gl.createShader(type);
  gl.shaderSource(sh, src);
  gl.compileShader(sh);
  if (!gl.getShaderParameter(sh, gl.COMPILE_STATUS)) {
    const log = gl.getShaderInfoLog(sh);
    gl.deleteShader(sh);
    throw new Error("shader compile failed: " + log);
  }
  return sh;
}

function makeProgram(gl, fsSrc, uniformNames) {
  const vs = compileShader(gl, gl.VERTEX_SHADER, VERT);
  const fs = compileShader(gl, gl.FRAGMENT_SHADER, fsSrc);
  const p = gl.createProgram();
  gl.attachShader(p, vs); gl.attachShader(p, fs); gl.linkProgram(p);
  gl.deleteShader(vs); gl.deleteShader(fs);
  if (!gl.getProgramParameter(p, gl.LINK_STATUS)) {
    const log = gl.getProgramInfoLog(p);
    gl.deleteProgram(p);
    throw new Error("program link failed: " + log);
  }
  // Uniform locations are resolved ONCE, here. getUniformLocation in a frame
  // loop is a string lookup per call and shows up on a two-core machine.
  const u = Object.create(null);
  for (const n of uniformNames) u[n] = gl.getUniformLocation(p, n);
  return { prog: p, u };
}

function makeTarget(gl, w, h, linear) {
  const tex = gl.createTexture();
  gl.bindTexture(gl.TEXTURE_2D, tex);
  gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA8, w, h, 0, gl.RGBA, gl.UNSIGNED_BYTE, null);
  const f = linear ? gl.LINEAR : gl.NEAREST;
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, f);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, f);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
  const fb = gl.createFramebuffer();
  gl.bindFramebuffer(gl.FRAMEBUFFER, fb);
  gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, tex, 0);
  const ok = gl.checkFramebufferStatus(gl.FRAMEBUFFER) === gl.FRAMEBUFFER_COMPLETE;
  gl.bindFramebuffer(gl.FRAMEBUFFER, null);
  if (!ok) throw new Error("framebuffer incomplete at " + w + "x" + h);
  return { tex, fb, w, h };
}

function dropTarget(gl, t) {
  if (!t) return;
  gl.deleteFramebuffer(t.fb);
  gl.deleteTexture(t.tex);
}

/*
 * The pixel engine. Everything per-pixel happens here, in shaders. The only
 * data that crosses back into JS is the GRID_W x GRID_H reduction (960 bytes)
 * and it is read into ONE preallocated Uint8Array.
 */
function createEngine(canvas) {
  const gl = canvas.getContext("webgl2", {
    alpha: false, antialias: false, depth: false, stencil: false,
    desynchronized: true, powerPreference: "low-power",
    preserveDrawingBuffer: false,
  });
  if (!gl) return null;

  const progs = {
    luma: makeProgram(gl, FS_LUMA, ["uSrc", "uTexel", "uMirror"]),
    diff: makeProgram(gl, FS_DIFF, ["uCur", "uPrev", "uAcc", "uThresh", "uDecay", "uWarm"]),
    grid: makeProgram(gl, FS_GRID, ["uAcc", "uCell"]),
    view: makeProgram(gl, FS_VIEW, ["uCam", "uAcc", "uTexel", "uMirror", "uMode",
                                    "uOverlay", "uTime", "uLo", "uHi", "uGlitch", "uAlarm"]),
  };
  // Sampler units are fixed for the life of the context: 0 = a, 1 = b, 2 = c.
  gl.useProgram(progs.luma.prog); gl.uniform1i(progs.luma.u.uSrc, 0);
  gl.useProgram(progs.diff.prog);
  gl.uniform1i(progs.diff.u.uCur, 0); gl.uniform1i(progs.diff.u.uPrev, 1); gl.uniform1i(progs.diff.u.uAcc, 2);
  gl.useProgram(progs.grid.prog); gl.uniform1i(progs.grid.u.uAcc, 0);
  gl.useProgram(progs.view.prog); gl.uniform1i(progs.view.u.uCam, 0); gl.uniform1i(progs.view.u.uAcc, 1);

  const camTex = gl.createTexture();
  gl.bindTexture(gl.TEXTURE_2D, camTex);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
  gl.pixelStorei(gl.UNPACK_FLIP_Y_WEBGL, true);

  const gridT = makeTarget(gl, GRID_W, GRID_H, false);
  /* Asynchronous readback: render the grid into a PIXEL_PACK_BUFFER, then poll
   * a fence and only copy the 960 bytes out once the GPU says it is done. By
   * construction this never blocks the frame; a plain gl.readPixels does, and
   * ANGLE logs "GPU stall due to ReadPixels" when it happens.
   * HONESTY NOTE: an A/B of these two paths on THIS machine was inconclusive.
   * Headless Chrome here falls back to SwiftShader (software) on two cores and
   * the frame rate wandered between 4 and 23 fps in BOTH arms, so no speedup
   * can be claimed from that measurement - and ANGLE still logs the stall
   * message either way, because the snapshot path reads the drawing buffer
   * too. This path is kept because it cannot stall, not because a number here
   * proved it faster. On the real HD 620 it has not been measured at all. */
  const gridBytes = GRID_W * GRID_H * 4;
  const asyncRead = typeof gl.fenceSync === "function";
  const pbo = asyncRead ? gl.createBuffer() : null;
  if (pbo) {
    gl.bindBuffer(gl.PIXEL_PACK_BUFFER, pbo);
    gl.bufferData(gl.PIXEL_PACK_BUFFER, gridBytes, gl.STREAM_READ);
    gl.bindBuffer(gl.PIXEL_PACK_BUFFER, null);
  }
  let fence = null;
  let lumaT = [null, null], accT = [null, null];
  let srcW = 0, srcH = 0, mw = 0, mh = 0, camAllocated = false;
  let li = 0, ai = 0, warm = 0;

  const gridPix = new Uint8Array(GRID_W * GRID_H * 4);   // allocated once

  function sizeMotion(w, h) {
    const target = Math.max(MOTION_W_MIN, Math.min(MOTION_W_MAX, Math.round(w / 4)));
    mw = target;
    mh = Math.max(2, Math.round(target * h / w));
    for (let i = 0; i < 2; i++) {
      dropTarget(gl, lumaT[i]); dropTarget(gl, accT[i]);
      lumaT[i] = makeTarget(gl, mw, mh, false);
      accT[i] = makeTarget(gl, mw, mh, true);
      // Clear both accumulators; an uninitialised RGBA8 target is undefined
      // content and would read back as motion on frame 1.
      gl.bindFramebuffer(gl.FRAMEBUFFER, accT[i].fb);
      gl.clearColor(0, 0, 0, 1); gl.clear(gl.COLOR_BUFFER_BIT);
      gl.bindFramebuffer(gl.FRAMEBUFFER, lumaT[i].fb);
      gl.clear(gl.COLOR_BUFFER_BIT);
    }
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    warm = 0;
  }

  function pass(p, fbo, w, h) {
    gl.useProgram(p.prog);
    gl.bindFramebuffer(gl.FRAMEBUFFER, fbo);
    gl.viewport(0, 0, w, h);
    gl.drawArrays(gl.TRIANGLES, 0, 3);
  }

  function bind(unit, tex) {
    gl.activeTexture(gl.TEXTURE0 + unit);
    gl.bindTexture(gl.TEXTURE_2D, tex);
  }

  return {
    gl,
    get motionSize() { return mw + "x" + mh; },
    get warm() { return warm >= WARMUP_FRAMES; },
    gridPix,

    /* Returns false if the video has no frame yet. P is a plain params object
     * owned by the caller; nothing here allocates. */
    frame(video, P, tSec, wantGrid) {
      const vw = video.videoWidth | 0, vh = video.videoHeight | 0;
      if (!vw || !vh) return false;

      if (vw !== srcW || vh !== srcH) {
        srcW = vw; srcH = vh; camAllocated = false;
        sizeMotion(vw, vh);
      }

      bind(0, camTex);
      if (!camAllocated) {
        // Full (re)spec only when the source resolution changes; every other
        // frame is a texSubImage2D into the storage that already exists.
        gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, video);
        camAllocated = true;
      } else {
        gl.texSubImage2D(gl.TEXTURE_2D, 0, 0, 0, gl.RGBA, gl.UNSIGNED_BYTE, video);
      }

      /* 1. luma + blur, downsampled */
      const cur = li, prev = 1 - li;
      gl.useProgram(progs.luma.prog);
      gl.uniform2f(progs.luma.u.uTexel, 1 / mw, 1 / mh);
      gl.uniform1f(progs.luma.u.uMirror, P.mirror);
      bind(0, camTex);
      pass(progs.luma, lumaT[cur].fb, mw, mh);

      /* 2. difference + decay accumulate */
      const accIn = ai, accOut = 1 - ai;
      gl.useProgram(progs.diff.prog);
      gl.uniform1f(progs.diff.u.uThresh, P.thresh);
      gl.uniform1f(progs.diff.u.uDecay, P.decay);
      gl.uniform1f(progs.diff.u.uWarm, warm >= 2 ? 1 : 0);
      bind(0, lumaT[cur].tex); bind(1, lumaT[prev].tex); bind(2, accT[accIn].tex);
      pass(progs.diff, accT[accOut].fb, mw, mh);

      /* 3. reduce to the region grid, then collect it without blocking */
      let sampled = false;
      if (fence !== null) {
        // Non-blocking poll. Only when the GPU says it is done do we copy the
        // 960 bytes out, straight into the array allocated at startup.
        if (gl.getSyncParameter(fence, gl.SYNC_STATUS) === gl.SIGNALED) {
          gl.bindBuffer(gl.PIXEL_PACK_BUFFER, pbo);
          gl.getBufferSubData(gl.PIXEL_PACK_BUFFER, 0, gridPix);
          gl.bindBuffer(gl.PIXEL_PACK_BUFFER, null);
          gl.deleteSync(fence); fence = null;
          sampled = true;
        }
      }
      if (wantGrid && fence === null) {
        gl.useProgram(progs.grid.prog);
        gl.uniform2f(progs.grid.u.uCell, 1 / GRID_W, 1 / GRID_H);
        bind(0, accT[accOut].tex);
        pass(progs.grid, gridT.fb, GRID_W, GRID_H);
        if (asyncRead) {
          gl.bindBuffer(gl.PIXEL_PACK_BUFFER, pbo);
          gl.readPixels(0, 0, GRID_W, GRID_H, gl.RGBA, gl.UNSIGNED_BYTE, 0);
          gl.bindBuffer(gl.PIXEL_PACK_BUFFER, null);
          fence = gl.fenceSync(gl.SYNC_GPU_COMMANDS_COMPLETE, 0);
          gl.flush();                    // required, or the fence may never signal
        } else {
          gl.readPixels(0, 0, GRID_W, GRID_H, gl.RGBA, gl.UNSIGNED_BYTE, gridPix);
          sampled = true;
        }
      }

      /* 4. the visible pass */
      gl.useProgram(progs.view.prog);
      gl.uniform2f(progs.view.u.uTexel, 1 / srcW, 1 / srcH);
      gl.uniform1f(progs.view.u.uMirror, P.mirror);
      gl.uniform1i(progs.view.u.uMode, P.mode);
      gl.uniform1f(progs.view.u.uOverlay, P.overlay);
      gl.uniform1f(progs.view.u.uTime, tSec);
      gl.uniform1f(progs.view.u.uLo, P.lo);
      gl.uniform1f(progs.view.u.uHi, P.hi);
      gl.uniform1f(progs.view.u.uGlitch, P.glitch);
      gl.uniform1f(progs.view.u.uAlarm, P.alarm);
      bind(0, camTex); bind(1, accT[accOut].tex);
      pass(progs.view, null, canvas.width, canvas.height);

      li = prev; ai = accOut;
      if (warm < 1000) warm++;
      return sampled ? 2 : 1;
    },

    /* Wipe motion history - after a resolution change, a mode change or an
     * acknowledged alarm, stale history is worse than none. */
    resetMotion() {
      if (!accT[0]) return;
      gl.clearColor(0, 0, 0, 1);
      for (let i = 0; i < 2; i++) {
        gl.bindFramebuffer(gl.FRAMEBUFFER, accT[i].fb); gl.clear(gl.COLOR_BUFFER_BIT);
        gl.bindFramebuffer(gl.FRAMEBUFFER, lumaT[i].fb); gl.clear(gl.COLOR_BUFFER_BIT);
      }
      gl.bindFramebuffer(gl.FRAMEBUFFER, null);
      gridPix.fill(0);
      if (fence !== null) { gl.deleteSync(fence); fence = null; }
      warm = 0;
    },

    destroy() {
      for (let i = 0; i < 2; i++) { dropTarget(gl, lumaT[i]); dropTarget(gl, accT[i]); }
      lumaT = [null, null]; accT = [null, null];
      dropTarget(gl, gridT);
      if (fence !== null) { gl.deleteSync(fence); fence = null; }
      if (pbo) gl.deleteBuffer(pbo);
      gl.deleteTexture(camTex);
      for (const k in progs) gl.deleteProgram(progs[k].prog);
      // Ask the driver to drop the context now rather than at GC time; on the
      // HD 620 a leaked context per panel switch is a real leak.
      const lose = gl.getExtension("WEBGL_lose_context");
      if (lose) { try { lose.loseContext(); } catch {} }
    },
  };
}

/* ------------------------------------------------- region finder (960 bytes)
 * Connected components over the 20x12 grid. Everything it touches is
 * preallocated, so the per-sample cost is bounded and constant and there is
 * nothing here for the GC to collect at 10 Hz.
 * NOTE ON ORIENTATION: readPixels row 0 is the BOTTOM row of the framebuffer,
 * so grid y=0 is the bottom of the picture. The overlay flips it. */
function createRegions() {
  const N = GRID_W * GRID_H;
  const label = new Uint8Array(N);
  const stack = new Int16Array(N);
  const boxes = new Int16Array(MAX_BOXES * 5);   // x0,y0,x1,y1,peak(0..255)

  return {
    boxes, count: 0, score: 0, peak: 0, active: 0, lumaMean: 0, lumaMax: 0, lumaMin: 0,

    run(pix, cellThresh, minCells) {
      let sum = 0, peak = 0, lsum = 0, lmax = 0, lmin = 255, active = 0;
      for (let i = 0; i < N; i++) {
        const r = pix[i * 4], g = pix[i * 4 + 1], b = pix[i * 4 + 2], a = pix[i * 4 + 3];
        sum += g; if (r > peak) peak = r;
        lsum += b; if (a > lmax) lmax = a; if (b < lmin) lmin = b;
        const hit = r >= cellThresh ? 1 : 0;
        label[i] = hit; active += hit;
      }
      this.score = sum / (N * 255);
      this.peak = peak / 255;
      this.active = active;
      this.lumaMean = lsum / (N * 255);
      this.lumaMax = lmax / 255;
      this.lumaMin = lmin / 255;

      let nb = 0;
      for (let i = 0; i < N && nb < MAX_BOXES; i++) {
        if (label[i] !== 1) continue;
        let sp = 0, cells = 0, bpeak = 0;
        let x0 = GRID_W, y0 = GRID_H, x1 = -1, y1 = -1;
        stack[sp++] = i; label[i] = 2;
        while (sp > 0) {
          const c = stack[--sp];
          const cx = c % GRID_W, cy = (c / GRID_W) | 0;
          cells++;
          if (cx < x0) x0 = cx; if (cx > x1) x1 = cx;
          if (cy < y0) y0 = cy; if (cy > y1) y1 = cy;
          const v = pix[c * 4]; if (v > bpeak) bpeak = v;
          if (cx > 0          && label[c - 1] === 1)      { label[c - 1] = 2;      stack[sp++] = c - 1; }
          if (cx < GRID_W - 1 && label[c + 1] === 1)      { label[c + 1] = 2;      stack[sp++] = c + 1; }
          if (cy > 0          && label[c - GRID_W] === 1) { label[c - GRID_W] = 2; stack[sp++] = c - GRID_W; }
          if (cy < GRID_H - 1 && label[c + GRID_W] === 1) { label[c + GRID_W] = 2; stack[sp++] = c + GRID_W; }
        }
        if (cells >= minCells) {
          boxes[nb * 5] = x0; boxes[nb * 5 + 1] = y0;
          boxes[nb * 5 + 2] = x1; boxes[nb * 5 + 3] = y1;
          boxes[nb * 5 + 4] = bpeak;
          nb++;
        }
      }
      this.count = nb;
      return nb;
    },
  };
}

/* ----------------------------------------------------------------- helpers */
const h = (tag, attrs, ...kids) => {
  const el = document.createElement(tag);
  for (const k in (attrs || {})) {
    const v = attrs[k];
    if (v === null || v === undefined || v === false) continue;
    if (k === "class") el.className = v;
    else if (k === "text") el.textContent = v;
    else if (k === "style") el.style.cssText = v;
    else if (k.startsWith("on") && typeof v === "function") el.addEventListener(k.slice(2), v);
    else el.setAttribute(k, v === true ? "" : String(v));
  }
  for (const kid of kids.flat(Infinity)) {
    if (kid === null || kid === undefined || kid === false || kid === "") continue;
    el.append(kid.nodeType ? kid : document.createTextNode(String(kid)));
  }
  return el;
};

function setKids(el, ...kids) {
  const flat = [];
  for (const k of kids.flat(Infinity)) {
    if (k === null || k === undefined || k === false || k === "") continue;
    flat.push(k.nodeType ? k : document.createTextNode(String(k)));
  }
  el.replaceChildren(...flat);
  return el;
}

const clamp = (v, lo, hi) => (v < lo ? lo : v > hi ? hi : v);

function fmtBytes(n) {
  if (!n && n !== 0) return "-";
  if (n < 1024) return n + " B";
  if (n < 1048576) return (n / 1024).toFixed(1) + " KiB";
  return (n / 1048576).toFixed(2) + " MiB";
}

function clockHMS(d) {
  return String(d.getHours()).padStart(2, "0") + ":" +
         String(d.getMinutes()).padStart(2, "0") + ":" +
         String(d.getSeconds()).padStart(2, "0");
}

/* Default bridge to cortex_core, identical in shape to the other panels. */
function defaultBridge() {
  return {
    async getState() {
      const r = await fetch("/api/state", { headers: { Accept: "application/json" } });
      if (!r.ok) throw new Error("GET /api/state -> " + r.status);
      const snap = await r.json();
      const st = (snap.panels || {})[PANEL];
      if (!st) throw new Error('snapshot has no "' + PANEL + '" panel');
      return st;
    },
    async call(action, params) {
      const r = await fetch("/api/action", {
        method: "POST", headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ panel: PANEL, action, params: params || {} }),
      });
      const body = await r.json().catch(() => ({ ok: false, error: "HTTP " + r.status }));
      if (!r.ok || body.ok === false) throw new Error(body.error || "HTTP " + r.status);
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

/* A caller may hand us either the camera panel's own state or the whole
 * telemetry snapshot. Both are normal; guessing wrong renders an empty panel,
 * so normalise instead of assuming. */
function pickState(st) {
  if (!st || typeof st !== "object") return null;
  if (st.panels && typeof st.panels === "object" && st.panels[PANEL]) return st.panels[PANEL];
  if (st.panel === PANEL || st.controls || st.devices) return st;
  return null;
}

/* Adapt whichever `api` shape we were handed. Documented at the top of this
 * file; the ordering of these tests matters because api.call's arity is not
 * reliable on its own (a rest-parameter wrapper reports length 0). */
function adaptApi(api) {
  const bridge = defaultBridge();
  api = api || {};

  /* The shell in app.js returns the raw JSON body of /api/action and does NOT
   * reject on {"ok": false} - it only throws on an HTTP error. A panel that
   * assumed a rejected promise would quietly show a value the driver never
   * accepted, which is precisely the lie the backend's read-back exists to
   * prevent. So every result is normalised here: unwrap an envelope if there
   * is one, and turn ok:false into a throw whatever the caller does.
   * (cortex_core sends the panel's dict straight through, and no panel_camera
   * action returns a "result" key, so the unwrap is unambiguous.) */
  function normalize(body) {
    const res = (body && typeof body === "object" && body.result !== undefined) ? body.result : body;
    if (res && res.ok === false) throw new Error(res.error || "action failed");
    return res;
  }

  let call = null;
  if (typeof api.call === "function") {
    const fn = api.call.bind(api);
    // api.call's arity is not decisive: app.js declares
    // call(panel, action, params = {}) whose .length is 2. The presence of a
    // `state` property (the new contract) or of getState() (the old one) is.
    const threeArg = typeof api.getState !== "function" &&
                     ("state" in api || fn.length >= 3);
    call = threeArg ? (a, p) => Promise.resolve(fn(PANEL, a, p || {})).then(normalize)
                    : (a, p) => Promise.resolve(fn(a, p || {})).then(normalize);
  } else {
    call = bridge.call;
  }
  const getState = typeof api.getState === "function"
    ? () => Promise.resolve(api.getState())
    : ("state" in api ? () => Promise.resolve(pickState(api.state)) : bridge.getState);
  const subscribe = typeof api.subscribe === "function"
    ? api.subscribe.bind(api)
    : ("state" in api ? null : bridge.subscribe);
  return { call, getState, subscribe };
}

/* ------------------------------------------------------------------- mount */

let styleInjected = false;
function ensureStyle(doc) {
  if (styleInjected && doc.getElementById("fcam-css")) return;
  const s = doc.createElement("style");
  s.id = "fcam-css";
  s.textContent = CSS;
  doc.head.appendChild(s);
  styleInjected = true;
}

export function mount(rootElement, api) {
  const root = rootElement;
  const doc = root.ownerDocument || document;
  ensureStyle(doc);
  root.classList.add("fcam");

  const { call, getState, subscribe } = adaptApi(api);
  let state = pickState(api && api.state) || null;
  let unsub = null, destroyed = false;

  /* ------------------------------------------------------ session state */
  let stream = null, track = null, engine = null, glFailed = null;
  let rafId = 0, vfcId = 0, useRVFC = false;
  let lastT = 0, fps = 0, frameNo = 0, lastHud = 0, liveSince = 0;
  let snapPending = null, lastAutoSnap = 0, busySnap = false;
  let alarmOn = false, alarmHits = 0, alarmClearAt = 0, alarmCount = 0;
  let lastInteract = Date.now();
  let sizeDirty = true, savedTitle = null;
  let snapCanvas = null, snapCtx = null;
  let deviceId = null, wantW = 0, wantH = 0, wantFps = 30;
  const dragging = new Set();
  const ctrlTimers = new Map();
  const regions = createRegions();

  /* The uniform block. ONE object, mutated in place; the frame loop reads it
   * and allocates nothing. */
  const P = { mode: 1, overlay: 1, mirror: 0, thresh: 0.055, decay: 0.93,
              glitch: 1, lo: 0.0, hi: 1.0, alarm: 0 };
  const UI = { sens: 0.55, minCells: 3, armed: false, autoSnap: true,
               autoRange: true, idleSec: IDLE_OFF_DEFAULT_S };

  /* ------------------------------------------------------------- DOM */
  const dot = h("span", { class: "fc-dot" });
  const liveText = h("b", { text: "CAMERA OFF" });
  const liveDetail = h("span", { class: "fc-sub" }, "no stream open - nothing is being captured");
  const btnOn = h("button", { class: "fc-btn go", text: "TURN CAMERA ON" });
  const btnOff = h("button", { class: "fc-btn kill", text: "OFF", disabled: true });
  const liveBar = h("div", { class: "fc-live" }, dot, liveText, liveDetail,
                    h("span", { class: "fc-spacer" }), btnOn, btnOff);

  const video = h("video", { class: "hidden", playsinline: true, muted: true, autoplay: true });
  video.muted = true;                       // attribute alone is not enough in Chrome
  const canvas = h("canvas");
  const hud = h("div", { class: "fc-hud" });
  const chipFps = h("span", { class: "fc-chip" }, "-- fps");
  const chipRes = h("span", { class: "fc-chip" }, "----x----");
  const chipMode = h("span", { class: "fc-chip cool" }, "THERMAL");
  const chipMotion = h("span", { class: "fc-chip" }, "motion 0%");
  const chipRegions = h("span", { class: "fc-chip" }, "0 regions");
  const chipBuf = h("span", { class: "fc-chip" }, "buf --");
  setKids(hud, chipFps, chipRes, chipMode, chipMotion, chipRegions, chipBuf);

  const boxLayer = h("div", { class: "fc-boxes" });
  const boxPool = [];
  for (let i = 0; i < MAX_BOXES; i++) {
    const b = h("div", { class: "fc-box", "data-n": "R" + (i + 1) });
    boxPool.push(b); boxLayer.appendChild(b);
  }
  const alarmTag = h("div", { class: "fc-alarmtag" }, "MOTION ALARM");
  const flash = h("div", { class: "fc-flash" });
  const offCover = h("div", { class: "fc-off" },
    h("div", { class: "fc-lens" }, "●"),
    h("strong", { text: "CAMERA OFF" }),
    h("div", { class: "fc-note", style: "max-width:32ch" },
      "Nothing is captured until you press TURN CAMERA ON. This panel never " +
      "opens the camera by itself."));
  const stage = h("div", { class: "fc-stage" }, video, canvas, offCover, boxLayer, hud, alarmTag, flash);

  const modeBar = h("div", { class: "fc-seg" });
  const modeHint = h("div", { class: "fc-note" });
  const visionCard = h("div", { class: "fc-card" });
  const ctrlCard = h("div", { class: "fc-card" });
  const motionCard = h("div", { class: "fc-card" });
  const shotCard = h("div", { class: "fc-card" });
  const hwCard = h("div", { class: "fc-card" });
  const errBox = h("div");

  const title = h("h1", {}, "CAMERA ", h("span", {}, "/ VISION"));
  const subTitle = h("div", { class: "fc-sub fc-mono" }, "enumerating...");

  const leftCol = h("div", { class: "fc-col" },
    h("div", { class: "fc-card", style: "padding:10px" }, stage,
      h("div", { class: "fc-row", style: "margin-top:10px" }, modeBar), modeHint),
    motionCard);
  const rightCol = h("div", { class: "fc-col" }, visionCard, ctrlCard, shotCard, hwCard);

  setKids(root,
    h("div", { class: "fc-head" }, title, subTitle),
    liveBar, errBox,
    h("div", { class: "fc-grid" }, leftCol, rightCol));

  /* ------------------------------------------------------------- log */
  const logList = h("div", { class: "fc-log" });
  const logLines = [];
  function log(msg, hot) {
    const line = h("div", {}, h("b", { text: clockHMS(new Date()) }), " " + msg);
    if (hot) line.style.color = PALETTE.accent;
    logLines.push(line);
    logList.appendChild(line);
    while (logLines.length > 60) { const old = logLines.shift(); old.remove(); }
  }

  function showError(msg, kind) {
    setKids(errBox, msg ? h("div", { class: kind === "warn" ? "fc-warn" : "fc-bad" }, msg) : null);
  }

  /* --------------------------------------------------- secure context */
  /* Measured, not assumed - see the header of this file. On an insecure
   * origin navigator.mediaDevices is undefined, so this must be checked
   * BEFORE any property of it is touched. */
  function mediaAvailable() {
    return !!(navigator.mediaDevices && typeof navigator.mediaDevices.getUserMedia === "function");
  }
  function insecureExplanation() {
    return h("div", {},
      h("div", { text: "getUserMedia is not available on this origin (" + location.origin + ")." }),
      h("div", { class: "fc-note", style: "margin-top:6px;color:inherit" },
        "window.isSecureContext = " + window.isSecureContext + ", navigator.mediaDevices = " +
        (navigator.mediaDevices ? "present" : "undefined") + ". Chrome treats http://127.0.0.1 " +
        "and http://localhost as secure and everything else over plain http as not. " +
        "Reach Cortex on 127.0.0.1 - e.g. ssh -L 8787:127.0.0.1:8787 - or serve it over https. " +
        "The V4L2 controls below still work: they go through the backend, not the browser."));
  }

  /* ------------------------------------------------------ live plumbing */
  function setLive(on, detail) {
    root.classList.toggle("live", on);
    liveBar.classList.toggle("on", on);
    liveText.textContent = on ? "CAMERA LIVE" : "CAMERA OFF";
    liveDetail.textContent = detail || (on ? "capturing" : "no stream open - nothing is being captured");
    btnOn.disabled = on;
    btnOff.disabled = !on;
    offCover.style.display = on ? "none" : "";
    video.classList.toggle("hidden", !glFailed);   // raw <video> only in the no-WebGL fallback
    // The tab title carries the indicator too, so a camera left running is
    // visible even when this tab is in the background.
    try {
      if (on) { if (savedTitle === null) { savedTitle = doc.title; doc.title = "● LIVE - " + savedTitle; } }
      else if (savedTitle !== null) { doc.title = savedTitle; savedTitle = null; }
    } catch {}
  }

  function sizeCanvas() {
    const w = stage.clientWidth | 0, hgt = stage.clientHeight | 0;
    if (!w || !hgt) return;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const vw = video.videoWidth || 1280, vh = video.videoHeight || 720;
    // Never render more pixels than the sensor gives us, and never more than
    // the box needs. Either way is wasted fill rate on an HD 620.
    let cw = Math.min(Math.round(w * dpr), vw);
    let ch = Math.round(cw * vh / vw);
    if (ch > Math.round(hgt * dpr)) { ch = Math.round(hgt * dpr); cw = Math.round(ch * vw / vh); }
    cw = Math.max(64, cw); ch = Math.max(36, ch);
    if (canvas.width !== cw || canvas.height !== ch) { canvas.width = cw; canvas.height = ch; }
    stage.style.aspectRatio = vw + " / " + vh;
  }

  const ro = typeof ResizeObserver !== "undefined"
    ? new ResizeObserver(() => { sizeDirty = true; }) : null;
  if (ro) ro.observe(stage);

  canvas.addEventListener("webglcontextlost", (ev) => {
    ev.preventDefault();
    log("WebGL context lost - stopping the pipeline", true);
    showError("The GPU dropped the WebGL context. Turn the camera off and on again to rebuild it.");
    stopLoop();
  });

  function ensureEngine() {
    if (engine || glFailed) return engine;
    try {
      engine = createEngine(canvas);
      if (!engine) { glFailed = "WebGL2 is not available in this browser."; }
    } catch (e) {
      glFailed = String(e && e.message || e);
      engine = null;
    }
    if (glFailed) {
      showError("Shader pipeline unavailable: " + glFailed +
                " Falling back to the raw camera image; THERMAL / EDGE / SCAN / MOTION are off.", "warn");
      canvas.style.display = "none";
      video.classList.remove("hidden");
    }
    return engine;
  }

  /* ------------------------------------------------------- start / stop */
  async function startCamera() {
    if (stream || destroyed) return;
    showError(null);
    if (!mediaAvailable()) {
      setKids(errBox, h("div", { class: "fc-bad" }, insecureExplanation()));
      log("refused to start: insecure origin, no navigator.mediaDevices", true);
      return;
    }
    btnOn.disabled = true;
    liveDetail.textContent = "requesting permission...";
    const vc = {};
    if (deviceId) vc.deviceId = { exact: deviceId };
    if (wantW && wantH) { vc.width = { ideal: wantW }; vc.height = { ideal: wantH }; }
    vc.frameRate = { ideal: wantFps || 30 };
    try {
      stream = await navigator.mediaDevices.getUserMedia({ audio: false, video: vc });
    } catch (e) {
      btnOn.disabled = false;
      stream = null;
      setLive(false, "permission or device error");
      const name = e && e.name || "Error";
      const why = {
        NotAllowedError: "Permission was refused (or the prompt was dismissed). Chrome remembers " +
                         "this per origin - clear it from the camera icon in the address bar.",
        NotFoundError: "No camera was offered to the browser. The backend sees " +
                       (state && state.capture_path || "/dev/video0") + "; check it is not disabled in firmware.",
        NotReadableError: "The device is busy - something else already has /dev/video0 open " +
                          "(another tab, a ROS node, or a previous Chrome window).",
        OverconstrainedError: "The requested mode was refused. Pick another resolution below.",
        AbortError: "The browser aborted the capture start.",
        SecurityError: "Blocked by the browser's security policy for this origin.",
      }[name] || (e && e.message) || String(e);
      showError(name + ": " + why);
      log("getUserMedia failed: " + name, true);
      return;
    }
    track = stream.getVideoTracks()[0] || null;
    if (!track) { stopCamera("stream had no video track"); return; }
    // The indicator goes on HERE, before video.play() is awaited. The headless
    // run caught the original ordering: the track was already open while the
    // bar still said CAMERA OFF for the length of one await. A privacy
    // indicator that lags the hardware is not an indicator.
    liveSince = Date.now();
    setLive(true, "starting...");
    track.addEventListener("ended", () => {
      // Unplug, or another process taking the device. This is not a user
      // action, so say which it was.
      if (stream) stopCamera("track ended (device removed or taken by another process)");
    });
    video.srcObject = stream;
    try { await video.play(); } catch { /* muted autoplay is allowed; ignore */ }
    ensureEngine();
    sizeDirty = true;
    lastInteract = Date.now();
    frameNo = 0; lastT = 0; fps = 0;
    if (engine) engine.resetMotion();
    const s = track.getSettings ? track.getSettings() : {};
    setLive(true, (s.width || "?") + "x" + (s.height || "?") + " @ " + Math.round(s.frameRate || 0) + " fps");
    log("camera ON - " + (track.label || "unnamed device") + " " + (s.width || "?") + "x" + (s.height || "?"));
    startLoop();
    refreshDevices();
    renderVision();
  }

  function stopCamera(reason) {
    stopLoop();
    const hadTrack = track;
    if (stream) { for (const t of stream.getTracks()) { try { t.stop(); } catch {} } }
    // VERIFY, do not assume. "I called stop()" is not the same claim as
    // "the camera is off"; readyState is the one the hardware answers.
    const ended = !hadTrack || hadTrack.readyState === "ended";
    stream = null; track = null;
    try { video.pause(); } catch {}
    video.srcObject = null;
    if (engine) engine.resetMotion();
    regions.count = 0; regions.score = 0;
    hideBoxes();
    clearAlarm(true);
    setLive(false, ended ? "released - track.readyState = ended" : "STOP CALLED BUT TRACK IS NOT ENDED");
    if (!ended) showError("track.stop() was called but readyState is '" + hadTrack.readyState +
                          "'. Treat the camera as still live and close this tab.");
    if (reason) log("camera OFF: " + reason + (ended ? " [verified ended]" : " [NOT ENDED]"), !ended);
    liveSince = 0;
  }

  function startLoop() {
    stopLoop();
    useRVFC = typeof video.requestVideoFrameCallback === "function";
    // requestVideoFrameCallback fires once per DECODED CAMERA FRAME. At 30 fps
    // that is half the work of a 60 Hz rAF loop that would re-shade duplicate
    // frames, which matters on two cores.
    if (useRVFC) vfcId = video.requestVideoFrameCallback(onFrame);
    else rafId = requestAnimationFrame(onFrame);
  }
  function stopLoop() {
    if (rafId) { cancelAnimationFrame(rafId); rafId = 0; }
    if (vfcId && typeof video.cancelVideoFrameCallback === "function") {
      try { video.cancelVideoFrameCallback(vfcId); } catch {}
    }
    vfcId = 0;
  }

  /* -------------------------------------------------------- frame loop
   * Allocation-free: no object literals, no closures, no array methods.
   * The only strings made here are HUD text at ~4.5 Hz. */
  function onFrame(now) {
    if (!stream || destroyed) { rafId = 0; vfcId = 0; return; }
    if (useRVFC) vfcId = video.requestVideoFrameCallback(onFrame);
    else rafId = requestAnimationFrame(onFrame);

    if (sizeDirty) { sizeCanvas(); sizeDirty = false; }

    const t = now * 0.001;
    if (lastT > 0) {
      const dt = t - lastT;
      if (dt > 0.0005) fps += ((1 / dt) - fps) * 0.09;
    }
    lastT = t;

    if (engine) {
      frameNo++;
      const wantGrid = (frameNo % READBACK_EVERY) === 0;
      const r = engine.frame(video, P, t, wantGrid);
      if (r !== false) {
        if (r === 2) onGrid(now);
        if (snapPending !== null) captureNow();
      }
    } else {
      // No WebGL: the raw <video> is what the operator sees, and a snapshot is
      // taken from the video element instead of the shaded canvas.
      maybeSnapshotFallback();
    }

    /* The HUD and - far more importantly - the auto-off watchdog must run on
     * EVERY path. They used to sit behind the `engine` branch, which meant a
     * machine with WebGL blacklisted got a camera that never timed out. */
    if (now - lastHud >= HUD_EVERY_MS) { lastHud = now; updateHud(); }
    if (UI.idleSec > 0 && Date.now() - lastInteract > UI.idleSec * 1000) {
      stopCamera("idle watchdog - no interaction for " + UI.idleSec + "s");
    }
  }

  /* Called at ~10 Hz with a fresh 960-byte grid in engine.gridPix. */
  function onGrid(now) {
    const cellThresh = clamp(Math.round(255 * (0.92 - UI.sens * 0.82)), 8, 250);
    regions.run(engine.gridPix, cellThresh, UI.minCells);

    if (UI.autoRange) {
      // Thermal auto-range from the same 960 bytes - no extra readback.
      const lo = clamp(regions.lumaMin - 0.03, 0, 0.9);
      const hi = clamp(regions.lumaMax + 0.03, lo + 0.06, 1);
      P.lo += (lo - P.lo) * 0.10;
      P.hi += (hi - P.hi) * 0.10;
    }

    if (!engine.warm) { hideBoxes(); return; }
    drawBoxes();

    const trig = regions.count > 0;
    if (trig) alarmHits++; else alarmHits = 0;
    if (!alarmOn && trig && alarmHits >= 2) raiseAlarm();
    if (alarmOn) {
      if (trig) alarmClearAt = now + 2500;
      else if (now > alarmClearAt) clearAlarm(false);
    }
  }

  function raiseAlarm() {
    alarmOn = true; alarmCount++;
    P.alarm = 1;
    root.classList.add("alarm");
    log("MOTION ALARM - " + regions.count + " region(s), score " +
        (regions.score * 100).toFixed(1) + "%", true);
    if (UI.armed && UI.autoSnap && Date.now() - lastAutoSnap > AUTOSNAP_MIN_MS) {
      lastAutoSnap = Date.now();
      snapPending = "alarm";
    }
  }
  function clearAlarm(silent) {
    if (alarmOn && !silent) log("alarm cleared");
    alarmOn = false; alarmHits = 0; P.alarm = 0;
    root.classList.remove("alarm");
  }

  function hideBoxes() {
    for (let i = 0; i < MAX_BOXES; i++) if (boxPool[i].style.display !== "none") boxPool[i].style.display = "none";
  }
  function drawBoxes() {
    const n = regions.count, b = regions.boxes;
    for (let i = 0; i < MAX_BOXES; i++) {
      const el = boxPool[i];
      if (i >= n) { if (el.style.display !== "none") el.style.display = "none"; continue; }
      const x0 = b[i * 5], y0 = b[i * 5 + 1], x1 = b[i * 5 + 2], y1 = b[i * 5 + 3];
      // grid y=0 is the BOTTOM row (readPixels origin), CSS top is the top.
      el.style.left = (x0 * 100 / GRID_W).toFixed(2) + "%";
      el.style.width = ((x1 - x0 + 1) * 100 / GRID_W).toFixed(2) + "%";
      el.style.top = ((GRID_H - 1 - y1) * 100 / GRID_H).toFixed(2) + "%";
      el.style.height = ((y1 - y0 + 1) * 100 / GRID_H).toFixed(2) + "%";
      if (el.style.display !== "block") el.style.display = "block";
    }
  }

  function updateHud() {
    chipFps.textContent = fps.toFixed(0) + " fps";
    const s = track && track.getSettings ? track.getSettings() : null;
    chipRes.textContent = s ? (s.width + "x" + s.height) : "----x----";
    chipMode.textContent = glFailed ? "NO WEBGL" : MODES[P.mode].label;
    const pct = regions.score * 100;
    chipMotion.textContent = "motion " + (pct < 10 ? pct.toFixed(1) : pct.toFixed(0)) + "%";
    chipMotion.className = "fc-chip" + (alarmOn ? " hot" : "");
    chipRegions.textContent = regions.count + (regions.count === 1 ? " region" : " regions");
    chipRegions.className = "fc-chip" + (regions.count ? " hot" : "");
    chipBuf.textContent = "buf " + (engine ? engine.motionSize : "--") +
                          (engine && !engine.warm ? " (priming)" : "");
    if (UI.autoRange && loRef && hiRef) {
      // The auto range is a live measurement; showing a frozen 0.00 / 1.00
      // next to it would be a lie about what the shader is using.
      loRef.input.value = P.lo; loRef.val.textContent = P.lo.toFixed(2);
      hiRef.input.value = P.hi; hiRef.val.textContent = P.hi.toFixed(2);
    }
    if (liveSince) {
      const secs = Math.floor((Date.now() - liveSince) / 1000);
      const idleLeft = UI.idleSec > 0
        ? Math.max(0, UI.idleSec - Math.floor((Date.now() - lastInteract) / 1000)) : null;
      liveDetail.textContent = (s ? s.width + "x" + s.height + " " : "") +
        "· live " + Math.floor(secs / 60) + "m" + String(secs % 60).padStart(2, "0") + "s" +
        (idleLeft !== null ? " · auto-off in " + idleLeft + "s" : " · auto-off DISABLED");
    }
  }

  /* --------------------------------------------------------- snapshots */
  function requestSnapshot(tag) {
    if (!stream) { log("snapshot ignored: camera is off"); return; }
    snapPending = tag || "manual";
  }
  function maybeSnapshotFallback() {
    // No WebGL: capture the raw video frame instead of the shaded canvas.
    if (snapPending === null || busySnap) return;
    const tag = snapPending; snapPending = null;
    const vw = video.videoWidth | 0, vh = video.videoHeight | 0;
    if (!vw) return;
    ensureSnapCanvas(vw, vh);
    snapCtx.drawImage(video, 0, 0, vw, vh);
    sendSnapshot(vw, vh, tag);
  }
  function ensureSnapCanvas(w, hgt) {
    if (!snapCanvas) { snapCanvas = doc.createElement("canvas"); snapCtx = snapCanvas.getContext("2d"); }
    if (snapCanvas.width !== w || snapCanvas.height !== hgt) { snapCanvas.width = w; snapCanvas.height = hgt; }
  }
  /* Called INSIDE the frame callback, right after the view pass. The drawing
   * buffer is only guaranteed to hold pixels until the callback returns
   * (preserveDrawingBuffer is off, deliberately - it costs a copy every frame),
   * so the pixels are taken here and encoded later. */
  function captureNow() {
    if (busySnap) { snapPending = null; return; }
    const tag = snapPending; snapPending = null;
    const w = canvas.width, hgt = canvas.height;
    if (!w || !hgt) return;
    ensureSnapCanvas(w, hgt);
    snapCtx.drawImage(canvas, 0, 0);
    flash.classList.remove("go"); void flash.offsetWidth; flash.classList.add("go");
    sendSnapshot(w, hgt, tag);
  }

  async function sendSnapshot(w, hgt, tag) {
    busySnap = true;
    try {
      const cap = (state && state.snapshot_caps && state.snapshot_caps.max_one_bytes) || 12582912;
      let q = 0.85;
      let url = snapCanvas.toDataURL("image/jpeg", q);
      let b64 = url.slice(url.indexOf(",") + 1);
      if (b64.length * 3 / 4 > cap) {
        // The 2D canvas still holds the pixels, so a second encode is free of
        // the frame loop and needs no re-capture.
        q = 0.55;
        url = snapCanvas.toDataURL("image/jpeg", q);
        b64 = url.slice(url.indexOf(",") + 1);
      }
      if (b64.length * 3 / 4 > cap) {
        log("snapshot refused locally: " + fmtBytes(b64.length * 3 / 4) + " > cap " + fmtBytes(cap), true);
        return;
      }
      const res = await call("save_snapshot", { data: b64, width: w, height: hgt, tag });
      log("saved " + (res && res.name || "?") + " (" + fmtBytes(res && res.bytes) + ", q=" + q + ", " + tag + ")");
      if (res && res.pruned && res.pruned.length) log("gallery pruned " + res.pruned.length + " old file(s)");
      await loadGallery();
    } catch (e) {
      log("snapshot failed: " + (e && e.message || e), true);
    } finally {
      busySnap = false;
    }
  }

  /* ------------------------------------------------------ right column */
  function sliderRow(o) {
    const val = h("span", { class: "fc-val", text: o.valueText || String(o.value) });
    const input = h("input", {
      type: "range", min: o.min, max: o.max, step: o.step || 1, value: o.value,
      disabled: !!o.disabled,
    });
    const row = h("div", { class: "fc-slider" + (o.disabled ? " dis" : "") },
      h("label", { text: o.label }), val, input,
      o.why ? h("div", { class: "fc-why", text: o.why }) : null,
      o.drv ? h("div", { class: "fc-drv", text: o.drv }) : null);
    input.addEventListener("input", () => {
      const v = Number(input.value);
      val.textContent = o.format ? o.format(v) : String(v);
      if (o.onInput) o.onInput(v);
    });
    if (o.onDown) input.addEventListener("pointerdown", o.onDown);
    if (o.onUp) { input.addEventListener("pointerup", o.onUp); input.addEventListener("blur", o.onUp); }
    return { row, input, val };
  }

  function renderModes() {
    const kids = [];
    for (const m of MODES) {
      // With no WebGL there is no shader to switch, so the buttons say so
      // rather than pretending a mode change did something.
      const b = h("button", { class: "fc-btn" + (P.mode === m.id && !glFailed ? " on" : ""),
                              text: m.label, disabled: !!glFailed });
      b.addEventListener("click", () => {
        P.mode = m.id;
        if (engine) engine.resetMotion();       // stale history under a new view is a lie
        renderModes();
      });
      kids.push(b);
    }
    setKids(modeBar, kids,
      h("button", { class: "fc-btn" + (P.overlay > 0 ? " on" : ""), text: "MOTION OVERLAY",
        onclick: () => { P.overlay = P.overlay > 0 ? 0 : 1; renderModes(); } }),
      h("button", { class: "fc-btn" + (P.mirror > 0 ? " on" : ""), text: "MIRROR",
        onclick: () => { P.mirror = P.mirror > 0 ? 0 : 1; if (engine) engine.resetMotion(); renderModes(); } }),
      h("button", { class: "fc-btn", text: "SNAPSHOT", onclick: () => requestSnapshot("manual") }));
    modeHint.textContent = glFailed
      ? "shader modes are unavailable on this machine - showing the raw camera image"
      : MODES[P.mode].hint +
      (P.mode === 1 ? " · range " + P.lo.toFixed(2) + "-" + P.hi.toFixed(2) +
                      (UI.autoRange ? " (auto)" : " (manual)") : "");
    chipMode.textContent = glFailed ? "NO WEBGL" : MODES[P.mode].label;
  }

  function renderVision() {
    const st = state || {};
    const res = st.resolutions || [];
    const resSel = h("select", { class: "fc-sel" });
    resSel.appendChild(h("option", { value: "" }, "browser default"));
    for (const r of res) {
      const o = h("option", { value: r.width + "x" + r.height },
        r.label + " @ " + (r.fps || "?") + " fps  [" + (r.formats || []).join("/") + "]");
      if (wantW === r.width && wantH === r.height) o.selected = true;
      resSel.appendChild(o);
    }
    resSel.addEventListener("change", () => applyResolution(resSel.value));

    const devSel = h("select", { class: "fc-sel", id: "fc-devsel" });
    devSel.appendChild(h("option", { value: "" }, "default camera"));
    for (const d of knownDevices) {
      const o = h("option", { value: d.deviceId }, d.label || ("camera " + d.deviceId.slice(0, 6)));
      if (d.deviceId === deviceId) o.selected = true;
      devSel.appendChild(o);
    }
    devSel.addEventListener("change", () => { deviceId = devSel.value || null; });

    const lo = sliderRow({ label: "thermal floor", min: 0, max: 1, step: 0.01, value: P.lo,
      disabled: UI.autoRange, format: (v) => v.toFixed(2), onInput: (v) => { P.lo = v; renderModes(); } });
    const hi = sliderRow({ label: "thermal ceiling", min: 0, max: 1, step: 0.01, value: P.hi,
      disabled: UI.autoRange, format: (v) => v.toFixed(2), onInput: (v) => { P.hi = v; renderModes(); } });
    const gl = sliderRow({ label: "glitch amount (SCAN)", min: 0, max: 2, step: 0.05, value: P.glitch,
      format: (v) => v.toFixed(2), onInput: (v) => { P.glitch = v; } });

    loRef = lo; hiRef = hi;
    setKids(visionCard,
      h("h2", {}, "VIEW"),
      h("div", { class: "fc-row" },
        h("span", { class: "fc-note" }, "resolution"), resSel,
        h("span", { class: "fc-note" }, "device"), devSel),
      h("div", { class: "fc-note", style: "margin:8px 0 12px" },
        st.resolution_note || "Resolution is applied with track.applyConstraints(), not by the backend."),
      h("div", { class: "fc-row", style: "margin-bottom:8px" },
        h("button", { class: "fc-btn" + (UI.autoRange ? " on" : ""), text: "AUTO RANGE",
          onclick: () => { UI.autoRange = !UI.autoRange; renderVision(); renderModes(); } })),
      lo.row, hi.row, gl.row);
  }

  async function applyResolution(v) {
    if (!v) { wantW = wantH = 0; return; }
    const parts = v.split("x");
    const w = Number(parts[0]), hh = Number(parts[1]);
    let constraints = null;
    try {
      // Ask the backend to validate the pair against the ENUMERATED modes; it
      // owns the truth about what this sensor can do, and it hands back the
      // constraint object rather than touching the device while Chrome has it.
      const res = await call("set_resolution", { width: w, height: hh });
      constraints = res && res.constraints;
    } catch (e) {
      log("set_resolution refused: " + (e && e.message || e), true);
      return;
    }
    wantW = w; wantH = hh;
    if (!track) { log("resolution " + w + "x" + hh + " will be used at the next camera start"); return; }
    try {
      await track.applyConstraints(constraints || { width: { exact: w }, height: { exact: hh } });
      const s = track.getSettings();
      sizeDirty = true;
      if (engine) engine.resetMotion();
      log("resolution now " + s.width + "x" + s.height + " @ " + Math.round(s.frameRate || 0) + " fps");
    } catch (e) {
      log("applyConstraints failed (" + (e && e.name) + "): " + (e && e.message), true);
      showError("The browser refused " + w + "x" + hh + ": " + (e && e.name) +
                ". The stream is unchanged.", "warn");
    }
  }

  /* -------------------------------------------------- V4L2 control rows */
  let loRef = null, hiRef = null;      // thermal range sliders, updated by the HUD
  let ctrlSig = "";
  const ctrlEls = new Map();

  function renderControls() {
    const st = state || {};
    const ctrls = (st.controls || []).filter((c) => c.writable);
    const sig = ctrls.map((c) => c.id + ":" + c.inactive + ":" + c.type).join(",");
    if (sig === ctrlSig && ctrlEls.size) { updateControlValues(ctrls); return; }
    ctrlSig = sig;
    ctrlEls.clear();

    const rows = [];
    for (const c of ctrls) {
      const why = c.inactive
        ? "inactive - another control governs it right now (turn the automatic one off first)"
        : null;
      if (c.type === "bool") {
        const b = h("button", { class: "fc-btn" + (c.value ? " on" : ""), text: c.value ? "ON" : "OFF",
          disabled: c.inactive });
        b.addEventListener("click", () => {
          const nv = c.value ? 0 : 1;
          b.textContent = nv ? "ON" : "OFF";
          b.classList.toggle("on", !!nv);
          pushControl(c, nv, null, b);
        });
        rows.push(h("div", { class: "fc-slider" + (c.inactive ? " dis" : "") },
          h("label", { text: c.name }), b,
          why ? h("div", { class: "fc-why", text: why }) : null,
          h("div", { class: "fc-drv", text: c.hex + "  default " + c.default })));
        ctrlEls.set(c.id, { kind: "bool", el: b });
      } else if (c.type === "menu" && Array.isArray(c.menu) && c.menu.length) {
        const sel = h("select", { class: "fc-sel", disabled: c.inactive });
        for (const m of c.menu) {
          const o = h("option", { value: m.value }, m.label);
          if (m.value === c.value) o.selected = true;
          sel.appendChild(o);
        }
        sel.addEventListener("change", () => pushControl(c, Number(sel.value), null, sel));
        rows.push(h("div", { class: "fc-slider" + (c.inactive ? " dis" : "") },
          h("label", { text: c.name }), sel,
          why ? h("div", { class: "fc-why", text: why }) : null,
          h("div", { class: "fc-drv", text: c.hex + "  default " + c.default })));
        ctrlEls.set(c.id, { kind: "menu", el: sel });
      } else {
        const r = sliderRow({
          label: c.name, min: c.min, max: c.max, step: c.step || 1, value: c.value,
          disabled: c.inactive, why,
          drv: c.hex + "  " + c.min + ".." + c.max + " step " + (c.step || 1) + "  default " + c.default,
          onDown: () => dragging.add(c.id),
          onUp: () => dragging.delete(c.id),
          onInput: (v) => pushControl(c, v, r.val, r.input),
        });
        rows.push(r.row);
        ctrlEls.set(c.id, { kind: "int", el: r.input, val: r.val });
      }
    }

    setKids(ctrlCard,
      h("h2", {}, "V4L2 CONTROLS"),
      h("div", { class: "fc-note", style: "margin-bottom:10px" },
        "Written with VIDIOC_S_CTRL by the backend and READ BACK - the number " +
        "shown is what the driver reports after the write, not what was asked for. " +
        "They apply to the live stream Chrome is holding."),
      rows.length ? rows : h("div", { class: "fc-note" }, "no writable controls enumerated"),
      h("div", { class: "fc-row", style: "margin-top:10px" },
        h("button", { class: "fc-btn", text: "RESET TO DRIVER DEFAULTS", onclick: resetControls })),
      (st.warnings || []).map((w) => h("div", { class: "fc-warn", text: w })));
  }

  function updateControlValues(ctrls) {
    for (const c of ctrls) {
      if (dragging.has(c.id)) continue;
      const e = ctrlEls.get(c.id);
      if (!e) continue;
      if (e.kind === "int") {
        if (Number(e.el.value) !== c.value) e.el.value = c.value;
        e.val.textContent = String(c.value);
        e.el.disabled = !!c.inactive;
      } else if (e.kind === "bool") {
        e.el.textContent = c.value ? "ON" : "OFF";
        e.el.classList.toggle("on", !!c.value);
        e.el.disabled = !!c.inactive;
      } else {
        if (Number(e.el.value) !== c.value) e.el.value = String(c.value);
        e.el.disabled = !!c.inactive;
      }
    }
  }

  function pushControl(c, value, valEl, inputEl) {
    const prev = ctrlTimers.get(c.id);
    if (prev) clearTimeout(prev);
    ctrlTimers.set(c.id, setTimeout(async () => {
      ctrlTimers.delete(c.id);
      try {
        const res = await call("set_control", { id: c.id, value });
        c.value = res && typeof res.value === "number" ? res.value : value;
        if (valEl) valEl.textContent = String(c.value);
        if (inputEl && inputEl.tagName === "INPUT" && !dragging.has(c.id)) inputEl.value = c.value;
        if (res && res.exact === false) log(c.name + ": " + res.detail, true);
        scheduleStateRefresh();          // inactive flags move when auto-WB moves
      } catch (e) {
        log("set_control " + c.name + " failed: " + (e && e.message || e), true);
        showError(c.name + ": " + (e && e.message || e), "warn");
      }
    }, CTRL_DEBOUNCE_MS));
  }

  async function resetControls() {
    try {
      const res = await call("reset_controls", {});
      log("controls reset to driver defaults" + (res && res.results ? " (" + res.results.length + ")" : ""));
      await hardRefresh();
    } catch (e) { log("reset_controls failed: " + (e && e.message || e), true); }
  }

  /* --------------------------------------------------- motion / alarm UI */
  const motionMeter = h("i");
  const motionBar = h("div", { class: "fc-meter" }, motionMeter);

  function renderMotion() {
    const sens = sliderRow({ label: "sensitivity", min: 0.05, max: 0.98, step: 0.01, value: UI.sens,
      format: (v) => (v * 100).toFixed(0) + "%", onInput: (v) => { UI.sens = v; } });
    const size = sliderRow({ label: "minimum region size (cells of " + GRID_W + "x" + GRID_H + ")",
      min: 1, max: 24, step: 1, value: UI.minCells, onInput: (v) => { UI.minCells = v; } });
    const thr = sliderRow({ label: "pixel delta threshold", min: 0.01, max: 0.25, step: 0.005, value: P.thresh,
      format: (v) => v.toFixed(3), onInput: (v) => { P.thresh = v; } });
    const dec = sliderRow({ label: "motion persistence", min: 0.5, max: 0.99, step: 0.01, value: P.decay,
      format: (v) => v.toFixed(2), onInput: (v) => { P.decay = v; } });

    const idleSel = h("select", { class: "fc-sel" });
    for (const opt of [[120, "2 min"], [300, "5 min"], [600, "10 min"], [1800, "30 min"], [0, "never (watch mode)"]]) {
      const o = h("option", { value: opt[0] }, opt[1]);
      if (UI.idleSec === opt[0]) o.selected = true;
      idleSel.appendChild(o);
    }
    idleSel.addEventListener("change", () => {
      UI.idleSec = Number(idleSel.value);
      log("camera auto-off set to " + (UI.idleSec ? UI.idleSec + "s" : "NEVER"), UI.idleSec === 0);
      renderMotion();
    });

    setKids(motionCard,
      h("h2", {}, "MOTION / ALARM"),
      h("div", { class: "fc-row", style: "margin-bottom:10px" },
        h("button", { class: "fc-btn" + (UI.armed ? " on" : ""), text: UI.armed ? "ARMED" : "DISARMED",
          onclick: () => {
            UI.armed = !UI.armed;
            // Arming while an alarm is already latched would swallow the first
            // trigger (raiseAlarm only fires on a rising edge). Re-arm the
            // latch so ARMED means "the next movement is an event".
            if (UI.armed) { clearAlarm(true); alarmHits = 0; }
            log(UI.armed ? "alarm ARMED" : "alarm disarmed");
            renderMotion();
          } }),
        h("button", { class: "fc-btn" + (UI.autoSnap ? " on" : ""), text: "SNAPSHOT ON TRIGGER",
          onclick: () => { UI.autoSnap = !UI.autoSnap; renderMotion(); } }),
        h("button", { class: "fc-btn", text: "CLEAR HISTORY",
          onclick: () => { if (engine) engine.resetMotion(); clearAlarm(true); hideBoxes(); log("motion history cleared"); } })),
      motionBar,
      h("div", { class: "fc-kv" }, h("span", {}, "detector"),
        h("span", {}, GRID_W + "x" + GRID_H + " cells, sampled at ~" + Math.round(30 / READBACK_EVERY) + " Hz")),
      h("div", { class: "fc-kv" }, h("span", {}, "alarms this session"), h("span", {}, String(alarmCount))),
      sens.row, size.row, thr.row, dec.row,
      h("div", { class: "fc-row", style: "margin:4px 0 10px" },
        h("span", { class: "fc-note" }, "camera auto-off"), idleSel,
        UI.idleSec === 0 ? h("span", { class: "fc-why", style: "grid-column:auto" },
          "the camera will stay on until you stop it") : null),
      h("h2", { style: "margin-top:6px" }, "EVENT LOG"),
      logList);
  }

  /* ------------------------------------------------------------ gallery */
  let snapshots = [];
  let snapUrlBroken = false;

  async function loadGallery() {
    try {
      const res = await call("list_snapshots", {});
      snapshots = (res && res.snapshots) || [];
    } catch (e) {
      snapshots = (state && state.snapshots) || [];
    }
    renderGallery(true);
  }

  let gallerySig = "";
  function renderGallery(force) {
    const caps = (state && state.snapshot_caps) || {};
    // The SSE frame arrives about once a second. Rebuilding the <img> elements
    // that often would re-decode every thumbnail and make the gallery flicker,
    // so it is only rebuilt when the listing itself changed.
    const sig = snapshots.map((s) => s.name).join("|") + "#" + snapUrlBroken +
                "#" + caps.used_bytes + "#" + (stream ? 1 : 0);
    if (!force && sig === gallerySig) return;
    gallerySig = sig;
    const cards = snapshots.slice(0, 24).map((s) => {
      const ph = h("div", { class: "fc-ph" }, "▣");
      const img = h("img", { src: s.url, alt: s.name, loading: "lazy" });
      img.addEventListener("error", () => {
        // cortex_core does not currently route /api/camera/snapshot/<name>
        // (panel_camera.read_snapshot exists, the HTTP handler does not), so
        // say that once instead of showing broken images.
        img.replaceWith(ph);
        if (!snapUrlBroken) {
          snapUrlBroken = true;
          renderGallery(true);
        }
      });
      const del = h("button", { title: "delete", text: "×" });
      del.addEventListener("click", async () => {
        try { await call("delete_snapshot", { name: s.name }); log("deleted " + s.name); await loadGallery(); }
        catch (e) { log("delete failed: " + (e && e.message || e), true); }
      });
      return h("div", { class: "fc-shot" }, img, del,
        h("div", { class: "fc-cap" }, s.name.replace("fpms-ember_", "") + "  " + fmtBytes(s.bytes)));
    });

    setKids(shotCard,
      h("h2", {}, "SNAPSHOTS"),
      h("div", { class: "fc-row", style: "margin-bottom:10px" },
        h("button", { class: "fc-btn", text: "CAPTURE", onclick: () => requestSnapshot("manual"), disabled: !stream }),
        h("button", { class: "fc-btn", text: "RELOAD", onclick: loadGallery })),
      snapUrlBroken ? h("div", { class: "fc-warn" },
        "The files are on disk but this page cannot display them: nothing serves " +
        (snapshots[0] ? snapshots[0].url : "/api/camera/snapshot/<name>") +
        " yet. panel_camera.read_snapshot() exists in the backend; cortex_core has no route for it.") : null,
      cards.length ? h("div", { class: "fc-shots" }, cards)
                   : h("div", { class: "fc-note" }, "no snapshots yet"),
      h("div", { class: "fc-kv" }, h("span", {}, "directory"),
        h("span", {}, (state && state.snapshot_dir) || "-")),
      h("div", { class: "fc-kv" }, h("span", {}, "used / cap"),
        h("span", {}, fmtBytes(caps.used_bytes) + " / " + fmtBytes(caps.max_bytes) +
                      " · " + snapshots.length + "/" + (caps.max_files || "?") + " files")),
      h("div", { class: "fc-note", style: "margin-top:8px" },
        "The backend names every file itself and checks the magic bytes before writing. " +
        "This panel sends pixels and a tag, never a filename."));
  }

  /* --------------------------------------------------------- hardware */
  function renderHW() {
    const st = state || {};
    const dev = (st.devices || []).find((d) => d.role === "capture") || (st.devices || [])[0] || {};
    const cf = st.current_format || {};
    setKids(hwCard,
      h("h2", {}, "HARDWARE"),
      h("div", { class: "fc-kv" }, h("span", {}, "device"), h("span", {}, st.capture_path || "-")),
      h("div", { class: "fc-kv" }, h("span", {}, "card"), h("span", {}, st.capture_name || "-")),
      h("div", { class: "fc-kv" }, h("span", {}, "driver"), h("span", {}, (dev.driver || "-") + " / " + (dev.kernel || "-"))),
      h("div", { class: "fc-kv" }, h("span", {}, "bus"), h("span", {}, dev.bus_info || "-")),
      h("div", { class: "fc-kv" }, h("span", {}, "V4L2 format now"),
        h("span", {}, cf.width ? cf.width + "x" + cf.height + " " + (cf.fourcc || "") : "-")),
      h("div", { class: "fc-kv" }, h("span", {}, "formats"),
        h("span", {}, (st.formats || []).map((f) => f.fourcc).join(" / ") || "-")),
      h("div", { class: "fc-kv" }, h("span", {}, "WebGL"),
        h("span", {}, glFailed ? "unavailable" : (engine ? "WebGL2" : "not started"))),
      h("div", { class: "fc-kv" }, h("span", {}, "secure context"),
        h("span", {}, String(window.isSecureContext) + (mediaAvailable() ? " · gUM ok" : " · NO gUM"))),
      (st.notes || []).map((n) => h("div", { class: "fc-note", style: "margin-top:6px" }, "· " + n)));
  }

  /* ------------------------------------------------------ device list */
  let knownDevices = [];
  async function refreshDevices() {
    if (!mediaAvailable() || !navigator.mediaDevices.enumerateDevices) return;
    try {
      const all = await navigator.mediaDevices.enumerateDevices();
      knownDevices = all.filter((d) => d.kind === "videoinput");
      renderVision();
    } catch {}
  }

  /* --------------------------------------------------------- state I/O */
  let refreshTimer = 0;
  function scheduleStateRefresh() {
    if (refreshTimer) clearTimeout(refreshTimer);
    refreshTimer = setTimeout(() => { refreshTimer = 0; hardRefresh(); }, 420);
  }

  async function hardRefresh() {
    try {
      // "refresh" re-enumerates and returns the fresh state in one round trip.
      const res = await call("refresh", {});
      const st = pickState(res && res.state) || pickState(res);
      if (st) { state = st; render(); return; }
    } catch { /* fall through to a plain state read */ }
    try { const st = pickState(await getState()); if (st) { state = st; render(); } }
    catch (e) { showError("cannot read panel state: " + (e && e.message || e), "warn"); }
  }

  /* A control the operator has focus in must not be rebuilt underneath them:
   * at the 1 Hz SSE cadence that closes an open <select> the moment it is
   * clicked. Same reason panel_audio guards its sliders while dragging. */
  function busyCard(card) {
    const a = doc.activeElement;
    return !!(a && a !== doc.body && card.contains(a));
  }

  function render() {
    const st = state || {};
    subTitle.textContent = (st.capture_path || "no device") + "  ·  " + (st.capture_name || "") +
      (st.current_format ? "  ·  " + st.current_format.width + "x" + st.current_format.height +
                           " " + st.current_format.fourcc : "");
    renderModes();
    if (!busyCard(visionCard)) renderVision();
    renderControls();            // rebuilds only when the control set changes
    if (!busyCard(motionCard)) renderMotion();
    renderHW();
    if (!busyCard(shotCard)) renderGallery();
  }

  /* -------------------------------------------------------- lifecycle */
  btnOn.addEventListener("click", () => { lastInteract = Date.now(); startCamera(); });
  btnOff.addEventListener("click", () => stopCamera("stopped by the operator"));

  const onInteract = () => { lastInteract = Date.now(); };
  root.addEventListener("pointerdown", onInteract, true);
  root.addEventListener("keydown", onInteract, true);
  root.addEventListener("wheel", onInteract, { passive: true, capture: true });

  const onKey = (ev) => {
    if (ev.key === "Escape" && stream) { ev.stopPropagation(); stopCamera("Escape pressed"); }
  };
  doc.addEventListener("keydown", onKey, true);

  const onVis = () => { if (doc.hidden && stream) stopCamera("document hidden"); };
  doc.addEventListener("visibilitychange", onVis);

  const onHide = () => { if (stream) stopCamera("page hidden / unload"); };
  window.addEventListener("pagehide", onHide);

  // Panel hidden = camera released. This is the case the requirement is really
  // about: switching to another Cortex panel must not leave the lens open.
  let io = null;
  if (typeof IntersectionObserver !== "undefined") {
    io = new IntersectionObserver((entries) => {
      for (const e of entries) {
        if (e.intersectionRatio === 0 && stream) stopCamera("panel is no longer visible");
      }
    }, { threshold: [0, 0.01] });
    io.observe(root);
  }
  // display:none does not fire IntersectionObserver in every engine, so the
  // cheap belt-and-braces check runs on a 2 s timer while live.
  const guard = setInterval(() => {
    if (!stream) return;
    if (!root.isConnected || root.offsetParent === null && getComputedStyle(root).position !== "fixed") {
      stopCamera("panel detached or display:none");
    }
    motionMeter.style.width = (clamp(regions.score * 100 * 3, 0, 100)).toFixed(1) + "%";
    motionBar.classList.toggle("hot", alarmOn);
  }, 2000);

  setLive(false);
  render();
  loadGallery();
  if (!mediaAvailable()) setKids(errBox, h("div", { class: "fc-bad" }, insecureExplanation()));

  if (!state) hardRefresh();
  if (subscribe) {
    try {
      unsub = subscribe((st) => {
        const s = pickState(st);
        if (!s || destroyed) return;
        state = s;
        if (dragging.size) return;      // never yank a slider out from under a finger
        render();
      });
    } catch { unsub = null; }
  }

  return {
    /* The documented entry point: hand it either the camera panel state or a
     * whole telemetry snapshot. */
    update(st) {
      if (destroyed) return;
      const s = pickState(st);
      if (!s) return;
      state = s;
      if (dragging.size) return;
      render();
    },
    refresh: hardRefresh,
    get state() { return state; },
    get live() { return !!stream; },
    destroy() {
      destroyed = true;
      stopCamera("panel destroyed");
      clearInterval(guard);
      for (const t of ctrlTimers.values()) clearTimeout(t);
      ctrlTimers.clear();
      if (refreshTimer) clearTimeout(refreshTimer);
      if (io) io.disconnect();
      if (ro) ro.disconnect();
      doc.removeEventListener("keydown", onKey, true);
      doc.removeEventListener("visibilitychange", onVis);
      window.removeEventListener("pagehide", onHide);
      if (engine) { engine.destroy(); engine = null; }
      if (typeof unsub === "function") { try { unsub(); } catch {} }
      if (savedTitle !== null) { try { doc.title = savedTitle; } catch {} savedTitle = null; }
      root.replaceChildren();
      root.classList.remove("fcam", "live", "alarm");
    },
  };
}

export default { mount, PALETTE };
