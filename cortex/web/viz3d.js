/* ===========================================================================
 * FPMS Cortex - 3D system visualisation
 *
 * A live model of THIS laptop (Acer Aspire R5-571TG) whose surfaces are driven
 * by real telemetry from GET /api/state.
 *
 * Raw WebGL 1. No three.js, no npm, no CDN, no runtime fetch of any kind - this
 * machine goes to venues with no network, so everything is in these two files.
 * Geometry is generated procedurally at start-up from measured millimetres.
 *
 *   import { createViz3D } from './viz3d.js';
 *   const viz = createViz3D(document.getElementById('stage'));
 *   viz.update(await (await fetch('/api/state')).json());
 *
 * Every field of that payload may be absent. Missing data renders as UNKNOWN -
 * a caution hatch and an em dash - never as zero, and never as a dropped frame.
 * ===========================================================================*/

import {
  SURFACE_VS, SURFACE_FS, DECK_VS, DECK_FS, SCREEN_VS, SCREEN_FS,
  PART_VS, PART_FS, FULL_VS, BG_FS, GRID_VS, GRID_FS, OVERLAY_FS,
} from './shaders/viz3d.glsl.js';

export const VERSION = '1.0.0';

/* ------------------------------------------------------------- palette --- */

const COL = {
  navy:  '#090a16',
  fire:  '#a97bff',
  cyan:  '#62a8ff',
  text:  '#eaeaf8',
  dim:   '#7c8b9a',
  dead:  '#5a646e',
};

/* --------------------------------------------------------------- layout ---
 * Millimetres, origin at the centre of the base footprint, +Y up, +Z toward
 * the operator. Chassis figures are the published dimensions of the R5-571TG;
 * the internals are placed where they actually are on this board (package
 * left-of-centre at the rear, 940MX to its right, battery under the palmrest,
 * exhaust at the rear left). Root lives on a USB stick, so the stick is on the
 * model - sticking out of the left-hand port, where it really is.            */

const L = {
  baseW: 380, baseD: 264, shellH: 15, deckTop: 21.7,
  hingeY: 21.0, hingeZ: -129,
  lidLen: 260, lidTh: 6.4, lidOpenDeg: 108,

  cpu:   { x: -30, z: -88, w: 42, d: 26 },
  gpu:   { x:  48, z: -92, w: 26, d: 26 },
  usb:   { x: -218, z: 40 },
  batt:  { x: -5, z: 68, w: 200, d: 78 },
  ram:   { x: 100, z: -45 },
  vent:  { x: -140, z: -128 },
  panelW: 345, panelH: 194, chin: 46, bezelTop: 20,
};

/* Four thread zones, laid out 2x2 on the package lid. The i7-7500U is 2 cores
 * / 4 threads: zones 0-1 are core 0, zones 2-3 are core 1. */
const CORE_POS = [
  [L.cpu.x - 11, L.cpu.z - 9], [L.cpu.x - 11, L.cpu.z + 9],
  [L.cpu.x + 11, L.cpu.z - 9], [L.cpu.x + 11, L.cpu.z + 9],
];

/* Storage path: USB port -> along the chassis edge -> board -> package. */
const TRACE_PTS = [[-176, 40], [-152, -24], [-70, -58], [-30, -88]];

/* ------------------------------------------------------------------ math ---
 * Column-major mat4 in Float32Array, the layout GL wants. Only what is used. */

const m4 = {
  ident: (o) => { o.fill(0); o[0] = o[5] = o[10] = o[15] = 1; return o; },
  mul(o, a, b) {
    for (let c = 0; c < 4; c++) {
      const b0 = b[c * 4], b1 = b[c * 4 + 1], b2 = b[c * 4 + 2], b3 = b[c * 4 + 3];
      o[c * 4]     = a[0] * b0 + a[4] * b1 + a[8]  * b2 + a[12] * b3;
      o[c * 4 + 1] = a[1] * b0 + a[5] * b1 + a[9]  * b2 + a[13] * b3;
      o[c * 4 + 2] = a[2] * b0 + a[6] * b1 + a[10] * b2 + a[14] * b3;
      o[c * 4 + 3] = a[3] * b0 + a[7] * b1 + a[11] * b2 + a[15] * b3;
    }
    return o;
  },
  perspective(o, fovy, aspect, near, far) {
    const f = 1 / Math.tan(fovy / 2), nf = 1 / (near - far);
    o.fill(0);
    o[0] = f / aspect; o[5] = f; o[10] = (far + near) * nf;
    o[11] = -1; o[14] = 2 * far * near * nf;
    return o;
  },
  lookAt(o, eye, ctr, up) {
    let zx = eye[0] - ctr[0], zy = eye[1] - ctr[1], zz = eye[2] - ctr[2];
    let n = Math.hypot(zx, zy, zz) || 1; zx /= n; zy /= n; zz /= n;
    let xx = up[1] * zz - up[2] * zy, xy = up[2] * zx - up[0] * zz, xz = up[0] * zy - up[1] * zx;
    n = Math.hypot(xx, xy, xz) || 1; xx /= n; xy /= n; xz /= n;
    const yx = zy * xz - zz * xy, yy = zz * xx - zx * xz, yz = zx * xy - zy * xx;
    o[0] = xx; o[1] = yx; o[2] = zx; o[3] = 0;
    o[4] = xy; o[5] = yy; o[6] = zy; o[7] = 0;
    o[8] = xz; o[9] = yz; o[10] = zz; o[11] = 0;
    o[12] = -(xx * eye[0] + xy * eye[1] + xz * eye[2]);
    o[13] = -(yx * eye[0] + yy * eye[1] + yz * eye[2]);
    o[14] = -(zx * eye[0] + zy * eye[1] + zz * eye[2]);
    o[15] = 1;
    return o;
  },
  /* Rotation of `deg` about X through pivot (0, py, pz) - the lid hinge. */
  hinge(o, deg, py, pz) {
    const a = -deg * Math.PI / 180, c = Math.cos(a), s = Math.sin(a);
    m4.ident(o);
    o[5] = c; o[6] = s; o[9] = -s; o[10] = c;
    o[13] = py - (py * c - pz * s);
    o[14] = pz - (py * s + pz * c);
    return o;
  },
};

const clamp = (v, a, b) => (v < a ? a : v > b ? b : v);
const lerp = (a, b, t) => a + (b - a) * t;
const smoothstep = (e0, e1, x) => {
  const t = clamp((x - e0) / (e1 - e0 || 1e-6), 0, 1);
  return t * t * (3 - 2 * t);
};

/* JS mirror of rampTemp() in the fragment shader - the HTML readouts and the
 * model must never disagree about what 91 C looks like. */
const RAMP = [
  [0.106, 0.318, 0.404], [0.247, 0.725, 0.847], [0.62, 0.83, 0.68],
  [0.98, 0.80, 0.30], [1.0, 0.42, 0.102], [1.0, 0.145, 0.055], [1.0, 0.05, 0.16],
];
const RAMP_E = [[32, 52], [52, 64], [64, 74], [74, 83], [83, 90], [90, 97]];

export function rampTemp(c) {
  let col = RAMP[0].slice();
  for (let i = 0; i < RAMP_E.length; i++) {
    const t = smoothstep(RAMP_E[i][0], RAMP_E[i][1], c);
    for (let k = 0; k < 3; k++) col[k] = lerp(col[k], RAMP[i + 1][k], t);
  }
  return col;
}
export const rampTempCSS = (c) => {
  const r = rampTemp(c);
  return `rgb(${Math.round(r[0] * 255)},${Math.round(r[1] * 255)},${Math.round(r[2] * 255)})`;
};

/* ------------------------------------------------- defensive telemetry ----
 * The contract says every field may be missing. So nothing here trusts a
 * property to exist, to be a number, or to be finite; and "absent" is carried
 * all the way to the shader as a known-flag rather than being flattened to 0. */

const num = (v) => (typeof v === 'number' && isFinite(v) ? v : null);
function dig(obj, path) {
  let o = obj;
  for (const k of path) {
    if (o === null || typeof o !== 'object') return undefined;
    o = o[k];
  }
  return o;
}
const gnum = (obj, ...path) => num(dig(obj, path));

/* A value that smooths toward its target but keeps "I have never been told"
 * distinct from "I was told zero". */
class Smoothed {
  constructor(rate = 6) { this.v = 0; this.target = 0; this.known = false; this.rate = rate; }
  set(x) {
    if (x === null || x === undefined) { this.known = false; return; }
    if (!this.known) this.v = x;
    this.target = x; this.known = true;
  }
  step(dt) { this.v += (this.target - this.v) * clamp(dt * this.rate, 0, 1); return this.v; }
  get value() { return this.known ? this.v : null; }
}

function makeTelemetry() {
  return {
    cores: [0, 1, 2, 3].map(() => new Smoothed(5)),
    pkgC: new Smoothed(2.5),
    load1: new Smoothed(3),
    freq: new Smoothed(4),
    pl1: new Smoothed(2),
    watts: new Smoothed(3),
    memUsed: new Smoothed(3),
    ioAmt: new Smoothed(7),
    ioRW: new Smoothed(4),
    batt: new Smoothed(1.5),
    battStatus: null,
    ioPhase: 0,
    nvidiaPresent: null,
    raw: null,
    stamp: 0,
  };
}

/* Ingest a /api/state payload. Anything unexpected is simply not believed. */
function ingest(T, s) {
  if (!s || typeof s !== 'object') s = {};
  T.raw = s; T.stamp = performance.now();

  const pc = dig(s, ['cpu', 'per_core']);
  if (Array.isArray(pc) && pc.length) {
    for (let i = 0; i < 4; i++) {
      /* Fold >4 logical CPUs down onto 4 zones; pad <4 by repeating. */
      const src = pc.length >= 4
        ? pc[Math.floor(i * pc.length / 4)]
        : pc[i % pc.length];
      const v = num(src);
      T.cores[i].set(v === null ? null : clamp(v > 1.5 ? v / 100 : v, 0, 1));
    }
  } else {
    for (const c of T.cores) c.set(null);
  }

  T.load1.set(gnum(s, 'cpu', 'load1'));
  T.freq.set(gnum(s, 'cpu', 'freq_mhz'));

  /* package_c first; fall back to the hottest named thermal zone. */
  let pkg = gnum(s, 'thermal', 'package_c');
  if (pkg === null) {
    const z = dig(s, ['thermal', 'zones']);
    if (z && typeof z === 'object') {
      const vals = Object.values(z).map(num).filter((v) => v !== null);
      if (vals.length) pkg = Math.max(...vals);
    }
  }
  /* A plausibility gate: a thermal zone reading 0 or 300 is a broken sensor,
   * not a cold or exploding CPU. Better to say unknown. */
  T.pkgC.set(pkg !== null && pkg > 5 && pkg < 130 ? pkg : null);

  T.pl1.set(gnum(s, 'power', 'pl1_w'));
  T.watts.set(gnum(s, 'power', 'watts_now'));

  const mt = gnum(s, 'memory', 'total_kb') ?? gnum(s, 'memory', 'total');
  const ma = gnum(s, 'memory', 'available_kb') ?? gnum(s, 'memory', 'available');
  let memPct = gnum(s, 'memory', 'used_percent');
  if (memPct === null && mt !== null && ma !== null && mt > 0) memPct = (1 - ma / mt) * 100;
  T.memUsed.set(memPct === null ? null : clamp(memPct / 100, 0, 1));

  /* Storage: accept a normalised busy fraction, or derive one from B/s. */
  const st = dig(s, ['storage']) || {};
  let io = num(st.busy_pct);
  if (io !== null) io = clamp(io / 100, 0, 1);
  const rb = num(st.read_bps), wb = num(st.write_bps);
  if (io === null && (rb !== null || wb !== null)) {
    /* The root device is a USB stick; 40 MB/s is a full bar, honestly. */
    io = clamp(((rb || 0) + (wb || 0)) / 40e6, 0, 1);
  }
  T.ioAmt.set(io);
  T.ioRW.set(rb !== null || wb !== null
    ? clamp((wb || 0) / Math.max((rb || 0) + (wb || 0), 1), 0, 1) : null);

  let bp = gnum(s, 'battery', 'percent');
  T.batt.set(bp === null ? null : clamp(bp / 100, 0, 1));
  const bs = dig(s, ['battery', 'status']);
  T.battStatus = typeof bs === 'string' ? bs : null;

  const nv = dig(s, ['gpu', 'nvidia']);
  T.nvidiaPresent = nv && typeof nv === 'object' && nv.present === true ? true
    : (nv && nv.present === false ? false : null);
  return T;
}

/* ============================================================ geometry ====
 * Everything is generated here from the millimetre layout above. Bevelled
 * boxes, because a chamfered edge catches the key light and is what makes a
 * procedural box read as a milled aluminium chassis instead of a cube.       */

const FX = {
  PLAIN: 0, BOARD: 1, CORE: 2, DEAD: 3, BATT: 4, IOBAR: 5,
  PIPE: 6, VENT: 7, ETCH: 8, RAM: 9,
};

/* material = [colour, roughness, metalness] */
const MAT = {
  alu:    { c: [0.128, 0.143, 0.162], r: 0.30, m: 0.85 },
  aluDk:  { c: [0.062, 0.072, 0.085], r: 0.42, m: 0.70 },
  black:  { c: [0.026, 0.031, 0.038], r: 0.70, m: 0.20 },
  key:    { c: [0.052, 0.060, 0.070], r: 0.64, m: 0.05 },
  pad:    { c: [0.040, 0.048, 0.058], r: 0.24, m: 0.35 },
  pcb:    { c: [0.032, 0.062, 0.072], r: 0.78, m: 0.10 },
  silver: { c: [0.520, 0.556, 0.600], r: 0.22, m: 1.00 },
  copper: { c: [0.420, 0.300, 0.200], r: 0.30, m: 0.95 },
  die:    { c: [0.085, 0.095, 0.110], r: 0.45, m: 0.30 },
  grey:   { c: [0.105, 0.115, 0.125], r: 0.72, m: 0.15 },
  cell:   { c: [0.070, 0.082, 0.095], r: 0.55, m: 0.25 },
};

class Mesh {
  constructor() {
    this.pos = []; this.nor = []; this.col = []; this.loc = []; this.par = [];
    this.idx = [];
  }
  get count() { return this.pos.length / 3; }
  vert(p, n, o, loc) {
    this.pos.push(p[0], p[1], p[2]);
    this.nor.push(n[0], n[1], n[2]);
    this.col.push(o.c[0], o.c[1], o.c[2]);
    this.loc.push(loc[0], loc[1], loc[2]);
    this.par.push(o.r, o.m, o.fx || 0, o.argAt ? o.argAt(loc) : (o.arg || 0));
    return this.count - 1;
  }
  /* Winding is derived, never assumed: push the corners in any order and the
   * triangle is flipped if its geometric normal disagrees with the intended
   * one. This removes a whole category of invisible-face bugs. */
  poly(pts, n, o, locOf) {
    const base = this.count;
    for (const p of pts) this.vert(p, n, o, locOf(p));
    const ax = pts[1].map((v, i) => v - pts[0][i]);
    const bx = pts[2].map((v, i) => v - pts[0][i]);
    const gx = [ax[1] * bx[2] - ax[2] * bx[1], ax[2] * bx[0] - ax[0] * bx[2],
                ax[0] * bx[1] - ax[1] * bx[0]];
    const flip = (gx[0] * n[0] + gx[1] * n[1] + gx[2] * n[2]) < 0;
    for (let i = 1; i < pts.length - 1; i++) {
      if (flip) this.idx.push(base, base + i + 1, base + i);
      else      this.idx.push(base, base + i, base + i + 1);
    }
  }
}

const norm3 = (v) => {
  const n = Math.hypot(v[0], v[1], v[2]) || 1;
  return [v[0] / n, v[1] / n, v[2] / n];
};

/* A chamfered box: 6 face quads, 12 edge quads, 8 corner triangles.
 * opt.skip  - omit named faces ('py' etc); the chamfers stay, giving a rim.
 * opt.invert- flip normals, turning the box into a cavity you see the inside of.
 * opt.localBox - compute the local -1..1 coordinate against a different box,
 *                so several parts can share one effect gradient (battery cells).
 */
function pushBox(M, o) {
  const C = [o.x || 0, o.y || 0, o.z || 0];
  const H = [o.w / 2, o.h / 2, o.d / 2];
  const b = Math.min(o.bevel === undefined ? 1.2 : o.bevel,
                     H[0] * 0.85, H[1] * 0.85, H[2] * 0.85);
  const I = [H[0] - b, H[1] - b, H[2] - b];
  const skip = o.skip || {};
  const sgn = o.invert ? -1 : 1;
  const lb = o.localBox;
  const LC = lb ? [lb.x || 0, lb.y || 0, lb.z || 0] : C;
  const LH = lb ? [lb.w / 2, lb.h / 2, lb.d / 2] : H;
  const locOf = (p) => [clamp((p[0] - LC[0]) / LH[0], -1, 1),
                        clamp((p[1] - LC[1]) / LH[1], -1, 1),
                        clamp((p[2] - LC[2]) / LH[2], -1, 1)];
  const pt = (v) => [C[0] + v[0], C[1] + v[1], C[2] + v[2]];
  const AX = 'xyz';

  for (let a = 0; a < 3; a++) {
    const u = (a + 1) % 3, v = (a + 2) % 3;
    for (const s of [1, -1]) {
      if (skip[(s > 0 ? 'p' : 'n') + AX[a]]) continue;
      const n = [0, 0, 0]; n[a] = s * sgn;
      const mk = (su, sv) => { const q = [0, 0, 0]; q[a] = s * H[a]; q[u] = su * I[u]; q[v] = sv * I[v]; return pt(q); };
      M.poly([mk(-1, -1), mk(1, -1), mk(1, 1), mk(-1, 1)], n, o, locOf);
    }
  }
  for (let a = 0; a < 3; a++) {
    for (let bb = a + 1; bb < 3; bb++) {
      const c = 3 - a - bb;
      for (const sa of [1, -1]) for (const sb of [1, -1]) {
        const n = [0, 0, 0]; n[a] = sa; n[bb] = sb;
        const nn = norm3(n).map((x) => x * sgn);
        const mk = (onA, sc) => {
          const q = [0, 0, 0];
          q[a]  = sa * (onA ? H[a] : I[a]);
          q[bb] = sb * (onA ? I[bb] : H[bb]);
          q[c]  = sc * I[c];
          return pt(q);
        };
        M.poly([mk(true, -1), mk(true, 1), mk(false, 1), mk(false, -1)], nn, o, locOf);
      }
    }
  }
  for (const sx of [1, -1]) for (const sy of [1, -1]) for (const sz of [1, -1]) {
    const nn = norm3([sx, sy, sz]).map((x) => x * sgn);
    M.poly([pt([sx * H[0], sy * I[1], sz * I[2]]),
            pt([sx * I[0], sy * H[1], sz * I[2]]),
            pt([sx * I[0], sy * I[1], sz * H[2]])], nn, o, locOf);
  }
}

/* A keycap: a shallow frustum. Cheaper than a bevelled box (24 verts instead
 * of 96) and the sloped walls are the correct shape anyway. */
function pushKey(M, o) {
  const hx = o.w / 2, hz = o.d / 2, t = o.inset === undefined ? 1.1 : o.inset;
  const y0 = o.y, y1 = o.y + o.h;
  const locOf = (p) => [clamp((p[0] - o.x) / hx, -1, 1), 0,
                        clamp((p[2] - o.z) / hz, -1, 1)];
  const B = [[-hx, -hz], [hx, -hz], [hx, hz], [-hx, hz]];
  const bot = B.map(([a, c]) => [o.x + a, y0, o.z + c]);
  const top = B.map(([a, c]) => [o.x + a - Math.sign(a) * t, y1, o.z + c - Math.sign(c) * t]);
  M.poly(top, [0, 1, 0], o, locOf);
  M.poly(bot.slice().reverse(), [0, -1, 0], o, locOf);
  for (let i = 0; i < 4; i++) {
    const j = (i + 1) % 4;
    const e = [bot[j][0] - bot[i][0], 0, bot[j][2] - bot[i][2]];
    const n = norm3([e[2], 1.5, -e[0]]);
    const n2 = (n[0] * (bot[i][0] - o.x) + n[2] * (bot[i][2] - o.z)) < 0
      ? [-n[0], n[1], -n[2]] : n;
    M.poly([bot[i], bot[j], top[j], top[i]], n2, o, locOf);
  }
}

function pushCyl(M, o) {
  const seg = o.seg || 16, r = o.r, hl = o.len / 2;
  const locOf = (p) => [clamp((p[0] - o.x) / hl, -1, 1), 0, 0];
  for (let i = 0; i < seg; i++) {
    const a0 = i / seg * Math.PI * 2, a1 = (i + 1) / seg * Math.PI * 2;
    const p0 = [Math.cos(a0) * r, Math.sin(a0) * r], p1 = [Math.cos(a1) * r, Math.sin(a1) * r];
    const n = norm3([0, p0[0] + p1[0], p0[1] + p1[1]]);
    M.poly([[o.x - hl, o.y + p0[0], o.z + p0[1]], [o.x + hl, o.y + p0[0], o.z + p0[1]],
            [o.x + hl, o.y + p1[0], o.z + p1[1]], [o.x - hl, o.y + p1[0], o.z + p1[1]]],
           n, o, locOf);
  }
}

const mat = (name, extra) => Object.assign({}, MAT[name], extra || {});

/* --------------------------------------------------------- the machine --- */

/* A 15.6" chiclet layout with a numpad, in keyboard units. */
const KB_ROWS = [
  { h: 0.62, main: [1,1,1,1,1,1,1,1,1,1,1,1,1,1,1], pad: [1,1,1,1] },
  { h: 1,    main: [1,1,1,1,1,1,1,1,1,1,1,1,1,2],   pad: [1,1,1,1] },
  { h: 1,    main: [1.5,1,1,1,1,1,1,1,1,1,1,1,1,1.5], pad: [1,1,1,1] },
  { h: 1,    main: [1.75,1,1,1,1,1,1,1,1,1,1,1,2.25], pad: [1,1,1,1] },
  { h: 1,    main: [2.25,1,1,1,1,1,1,1,1,1,1,2.75],   pad: [1,1,1,1] },
  { h: 1,    main: [1.25,1.25,1.25,6.25,1.25,1.25,1.25,1.25], pad: [2,1,1] },
];

function buildBase() {
  const M = new Mesh();
  const deckTop = L.deckTop;

  /* Chassis tray - top face omitted so the glass deck is the only lid, and a
   * lining with inverted normals so you see real inner walls, not backfaces. */
  pushBox(M, { ...mat('alu'), x: 0, y: 7.5, z: 0, w: L.baseW, h: L.shellH, d: L.baseD,
               bevel: 3.0, skip: { py: 1 } });
  pushBox(M, { ...mat('aluDk'), x: 0, y: 10.6, z: 0, w: L.baseW - 9, h: 9.2,
               d: L.baseD - 9, bevel: 1.0, skip: { py: 1 }, invert: true });
  /* interior floor, so the cavity has a bottom to catch the internals' shadow */
  pushBox(M, { ...mat('black'), x: 0, y: 5.4, z: 0, w: L.baseW - 11, h: 1.6,
               d: L.baseD - 11, bevel: 0.4 });

  /* Rear exhaust grille (left) - the only outlet on this chassis. */
  pushBox(M, { ...mat('black', { fx: FX.VENT }), x: L.vent.x, y: 9.5, z: -130.5,
               w: 118, h: 8, d: 5, bevel: 0.8 });
  pushBox(M, { ...mat('black', { fx: FX.VENT }), x: -188.5, y: 9.5, z: -70,
               w: 5, h: 8, d: 70, bevel: 0.8 });

  /* Hinge barrels. */
  for (const hx of [-124, 124]) {
    pushCyl(M, { ...mat('aluDk'), x: hx, y: L.hingeY, z: L.hingeZ, r: 5.4, len: 46, seg: 18 });
  }

  /* Ports, cosmetic but they anchor the eye at the right scale. */
  const port = (x, z, w, d) => pushBox(M, { ...mat('black'), x, y: 9.5, z, w, h: 5.2, d, bevel: 0.5 });
  port(-190, -20, 4, 16); port(-190, 4, 4, 8); port(190, -30, 4, 14); port(190, -8, 4, 8);

  /* Front-edge charge strip. */
  pushBox(M, { ...mat('black', { fx: FX.BATT }), x: 0, y: 10.0, z: 132.6,
               w: 300, h: 3.4, d: 1.4, bevel: 0.3 });

  /* ---- internals, visible through the glass deck ---------------------- */
  pushBox(M, { ...mat('pcb', { fx: FX.BOARD }), x: -10, y: 6.9, z: -73,
               w: 300, h: 1.8, d: 108, bevel: 0.4 });

  /* i7-7500U package + four thread zones on its lid. */
  pushBox(M, { ...mat('die'), x: L.cpu.x, y: 8.7, z: L.cpu.z,
               w: L.cpu.w, h: 1.8, d: L.cpu.d, bevel: 0.5 });
  CORE_POS.forEach(([cx, cz], i) => {
    pushBox(M, { ...mat('die', { fx: FX.CORE, arg: i }), x: cx, y: 9.85, z: cz,
                 w: 18, h: 0.7, d: 15, bevel: 0.25 });
  });

  /* GeForce 940MX (GM108M). Present, blacklisted, never animated. */
  pushBox(M, { ...mat('grey', { fx: FX.DEAD }), x: L.gpu.x, y: 8.8, z: L.gpu.z,
               w: L.gpu.w, h: 2.0, d: L.gpu.d, bevel: 0.5 });
  for (const dx of [-22, 22]) {
    pushBox(M, { ...mat('grey', { fx: FX.DEAD }), x: L.gpu.x + dx, y: 8.2, z: L.gpu.z + 22,
                 w: 14, h: 1.2, d: 10, bevel: 0.3 });
  }

  /* Heatpipe from the die to the fin stack at the rear-left vent, plus the
   * branch over the GPU. `arg` is distance along the pipe, baked per vertex. */
  const pipeArg = (x0, x1) => (loc) => clamp((loc[0] * 0.5 + 0.5) * (x1 - x0) + x0, 0, 1);
  pushBox(M, { ...mat('copper', { fx: FX.PIPE, argAt: pipeArg(1, 0) }),
               x: -55, y: 11.6, z: -101, w: 190, h: 5, d: 7, bevel: 1.6 });
  pushBox(M, { ...mat('copper', { fx: FX.PIPE, argAt: () => 0.35 }),
               x: L.cpu.x, y: 11.0, z: -94, w: 26, h: 4, d: 16, bevel: 1.2 });
  pushBox(M, { ...mat('copper', { fx: FX.PIPE, argAt: () => 0.55 }),
               x: L.gpu.x, y: 11.0, z: -98, w: 22, h: 4, d: 12, bevel: 1.2 });
  pushBox(M, { ...mat('silver', { fx: FX.PIPE, argAt: () => 1.0 }),
               x: -146, y: 10.8, z: -119, w: 40, h: 8.4, d: 18, bevel: 0.6 });

  /* SODIMMs. */
  for (let i = 0; i < 2; i++) {
    pushBox(M, { ...mat('pcb', { fx: FX.RAM }), x: L.ram.x, y: 7.6 + i * 2.2, z: L.ram.z,
                 w: 68, h: 1.4, d: 30, bevel: 0.3 });
  }
  /* M.2 WiFi - the QCA6174 that must never be allowed to power-save. */
  pushBox(M, { ...mat('pcb'), x: 142, y: 7.6, z: -28, w: 22, h: 1.2, d: 30, bevel: 0.3 });

  /* Battery pack: three cells sharing one fill gradient. */
  const packBox = { x: L.batt.x, y: 8.5, z: L.batt.z, w: L.batt.w, h: 7, d: L.batt.d };
  for (let i = -1; i <= 1; i++) {
    pushBox(M, { ...mat('cell', { fx: FX.BATT }), x: L.batt.x + i * 66, y: 8.5, z: L.batt.z,
                 w: 62, h: 7, d: L.batt.d, bevel: 1.0, localBox: packBox });
  }

  /* The root filesystem: a USB stick in the left-hand port. It is the slowest
   * thing in this machine, so it gets to be visible. */
  pushBox(M, { ...mat('aluDk', { fx: FX.IOBAR }), x: L.usb.x, y: 9.5, z: L.usb.z,
               w: 58, h: 10, d: 19, bevel: 2.0 });
  pushBox(M, { ...mat('silver'), x: L.usb.x + 40, y: 9.5, z: L.usb.z,
               w: 24, h: 4.6, d: 12.5, bevel: 0.6 });

  /* ---- keycaps and touchpad, sitting on top of the glass deck --------- */
  const unitsW = 19.5, kbW = 300, u = kbW / unitsW, gap = 1.5;
  const rowH = 15.6, z0 = -100;
  let z = z0;
  for (const row of KB_ROWS) {
    const h = rowH * row.h;
    let x = -kbW / 2;
    for (const w of row.main) {
      pushKey(M, { ...mat('key'), x: x + w * u / 2, y: L.deckTop, z: z + h / 2,
                   w: w * u - gap, h: 3.1, d: h - gap, inset: 0.9 });
      x += w * u;
    }
    x = -kbW / 2 + 15.5 * u;
    for (const w of row.pad) {
      pushKey(M, { ...mat('key'), x: x + w * u / 2, y: L.deckTop, z: z + h / 2,
                   w: w * u - gap, h: 3.1, d: h - gap, inset: 0.9 });
      x += w * u;
    }
    z += h;
  }
  pushBox(M, { ...mat('pad'), x: -18, y: 22.1, z: 78, w: 105, h: 0.9, d: 70, bevel: 1.4 });
  return M;
}

/* The lid is built in its closed pose and swung about the hinge by the model
 * matrix, so the open angle can be animated for free. */
function buildLid() {
  const M = new Mesh();
  const yBot = L.deckTop + 0.9, yTop = yBot + L.lidTh;
  pushBox(M, { ...mat('alu'), x: 0, y: (yBot + yTop) / 2, z: 0,
               w: L.baseW, h: L.lidTh, d: L.lidLen, bevel: 2.4 });
  /* Bezel plate on the inner face. */
  pushBox(M, { ...mat('black'), x: 0, y: yBot - 0.35, z: 0,
               w: L.baseW - 6, h: 0.7, d: L.lidLen - 6, bevel: 0.4 });
  /* Etched mark on the outer face. */
  pushBox(M, { ...mat('alu', { fx: FX.ETCH }), x: 0, y: yTop + 0.25, z: -14,
               w: 96, h: 0.5, d: 96, bevel: 0.2 });
  return M;
}

/* Panel geometry with UVs, textured from a canvas2D surface. */
function buildScreen() {
  /* Just clear of the bezel plate's inner face, facing -Y: down when the
   * lid is shut, toward the operator once it is swung open. */
  const y = L.deckTop + 0.9 - 0.75;
  const hw = L.panelW / 2;
  const z0 = -L.lidLen / 2 + L.bezelTop, z1 = z0 + L.panelH;
  const pos = [], nor = [], uv = [];
  const quad = [[-hw, z0, 0, 0], [hw, z0, 1, 0], [hw, z1, 1, 1], [-hw, z1, 0, 1]];
  for (const t of [[0, 1, 2], [0, 2, 3]]) {
    for (const i of t) {
      const q = quad[i];
      pos.push(q[0], y, q[1]); nor.push(0, -1, 0); uv.push(q[2], 1 - q[3]);
    }
  }
  return { pos, nor, uv, count: 6 };
}

/* ================================================================ WebGL ====*/

function compile(gl, type, src, label) {
  const sh = gl.createShader(type);
  gl.shaderSource(sh, src);
  gl.compileShader(sh);
  if (!gl.getShaderParameter(sh, gl.COMPILE_STATUS)) {
    const log = gl.getShaderInfoLog(sh) || '';
    /* Point at the offending line - these shaders are assembled from several
     * template pieces and a bare line number is otherwise useless. */
    const ln = /:(\d+):/.exec(log);
    const ctx = ln ? src.split('\n').slice(Math.max(0, +ln[1] - 3), +ln[1] + 2)
      .map((t, i) => `  ${+ln[1] - 2 + i}| ${t}`).join('\n') : '';
    throw new Error(`viz3d: ${label} shader failed\n${log}\n${ctx}`);
  }
  return sh;
}

function makeProgram(gl, vsSrc, fsSrc, label) {
  const p = gl.createProgram();
  gl.attachShader(p, compile(gl, gl.VERTEX_SHADER, vsSrc, label + '.vs'));
  gl.attachShader(p, compile(gl, gl.FRAGMENT_SHADER, fsSrc, label + '.fs'));
  gl.linkProgram(p);
  if (!gl.getProgramParameter(p, gl.LINK_STATUS)) {
    throw new Error(`viz3d: ${label} link failed\n${gl.getProgramInfoLog(p)}`);
  }
  const u = {}, a = {};
  const nu = gl.getProgramParameter(p, gl.ACTIVE_UNIFORMS);
  for (let i = 0; i < nu; i++) {
    const nm = gl.getActiveUniform(p, i).name.replace(/\[0\]$/, '');
    u[nm] = gl.getUniformLocation(p, nm);
  }
  const na = gl.getProgramParameter(p, gl.ACTIVE_ATTRIBUTES);
  for (let i = 0; i < na; i++) {
    const nm = gl.getActiveAttrib(p, i).name;
    a[nm] = gl.getAttribLocation(p, nm);
  }
  return { p, u, a, label };
}

const STRIDE = 16;   /* floats per surface vertex */

function uploadMesh(gl, M) {
  const n = M.count, data = new Float32Array(n * STRIDE);
  for (let i = 0; i < n; i++) {
    const o = i * STRIDE;
    data[o]      = M.pos[i * 3];     data[o + 1]  = M.pos[i * 3 + 1]; data[o + 2]  = M.pos[i * 3 + 2];
    data[o + 3]  = M.nor[i * 3];     data[o + 4]  = M.nor[i * 3 + 1]; data[o + 5]  = M.nor[i * 3 + 2];
    data[o + 6]  = M.col[i * 3];     data[o + 7]  = M.col[i * 3 + 1]; data[o + 8]  = M.col[i * 3 + 2];
    data[o + 9]  = M.loc[i * 3];     data[o + 10] = M.loc[i * 3 + 1]; data[o + 11] = M.loc[i * 3 + 2];
    data[o + 12] = M.par[i * 4];     data[o + 13] = M.par[i * 4 + 1];
    data[o + 14] = M.par[i * 4 + 2]; data[o + 15] = M.par[i * 4 + 3];
  }
  const vbo = gl.createBuffer();
  gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
  gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW);
  const ibo = gl.createBuffer();
  const big = n > 65535;
  if (big) throw new Error('viz3d: mesh exceeded 16-bit indices (' + n + ' verts)');
  gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ibo);
  gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, new Uint16Array(M.idx), gl.STATIC_DRAW);
  return { vbo, ibo, count: M.idx.length, verts: n };
}

function bindSurface(gl, prog, mesh) {
  gl.bindBuffer(gl.ARRAY_BUFFER, mesh.vbo);
  gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, mesh.ibo);
  const S = STRIDE * 4;
  const set = (name, size, off) => {
    const l = prog.a[name];
    if (l === undefined || l < 0) return;
    gl.enableVertexAttribArray(l);
    gl.vertexAttribPointer(l, size, gl.FLOAT, false, S, off * 4);
  };
  set('aPos', 3, 0); set('aNor', 3, 3); set('aColor', 3, 6);
  set('aLocal', 3, 9); set('aParam', 4, 12);
}

/* ============================================================== overlay ====
 * Callouts live in the DOM, not in the GL scene: crisp text at any zoom, and
 * they cost nothing per frame beyond one transform each.                     */

const CSS = `
.v3-root{position:relative;width:100%;height:100%;background:${COL.navy};
  overflow:hidden;color:${COL.text};
  font:12px/1.35 "JetBrains Mono","DejaVu Sans Mono",ui-monospace,monospace;
  -webkit-font-smoothing:antialiased}
.v3-root canvas{position:absolute;inset:0;width:100%;height:100%;display:block}
.v3-ui{position:absolute;inset:0;pointer-events:none}
.v3-lines{position:absolute;inset:0;width:100%;height:100%;overflow:visible}
.v3-hdr{position:absolute;left:20px;top:16px;letter-spacing:.22em;font-size:10px}
.v3-hdr b{color:${COL.cyan};font-weight:700}
.v3-hdr .v3-sub{color:${COL.dim};letter-spacing:.14em;margin-top:5px;font-size:10px}
.v3-col{position:absolute;top:78px;display:flex;flex-direction:column;gap:14px;width:212px}
.v3-col.l{left:20px;align-items:flex-start}
.v3-col.r{right:20px;align-items:flex-end}
.v3-c{width:100%;padding:8px 10px 9px;background:rgba(9,10,22,.62);
  border:1px solid rgba(98,168,255,.20);border-left:2px solid ${COL.cyan};
  backdrop-filter:blur(2px);pointer-events:auto;transition:opacity .25s}
.v3-col.r .v3-c{border-left:1px solid rgba(98,168,255,.20);border-right:2px solid ${COL.cyan};
  text-align:right}
.v3-c.off{opacity:.34}
.v3-c.dead{border-left-color:${COL.dead};border-right-color:${COL.dead};
  background:rgba(9,10,22,.55)}
.v3-c-n{font-size:10px;letter-spacing:.16em;color:${COL.text}}
.v3-c.dead .v3-c-n{color:${COL.dead};text-decoration:line-through;
  text-decoration-thickness:1px}
.v3-c-s{font-size:9px;letter-spacing:.08em;color:${COL.dim};margin-top:2px}
.v3-c-v{font-size:26px;line-height:1;letter-spacing:-.01em;margin:7px 0 2px;
  font-weight:500;font-variant-numeric:tabular-nums}
.v3-c-v u{font-size:11px;text-decoration:none;color:${COL.dim};margin-left:3px;
  letter-spacing:.06em}
.v3-c-v.unk{color:${COL.dim};font-size:20px;letter-spacing:.1em}
.v3-c-x{font-size:10px;color:${COL.dim};letter-spacing:.06em;min-height:13px}
.v3-bars{display:flex;gap:3px;margin-top:6px;height:22px;align-items:flex-end}
.v3-col.r .v3-bars{justify-content:flex-end}
.v3-bars i{width:12px;background:rgba(98,168,255,.14);height:100%;position:relative;
  display:block;border-bottom:1px solid rgba(98,168,255,.35)}
.v3-bars i s{position:absolute;left:0;right:0;bottom:0;display:block;
  background:${COL.cyan};height:0%}
.v3-tag{display:inline-block;font-size:9px;letter-spacing:.12em;padding:1px 5px;
  border:1px solid ${COL.dead};color:${COL.dead};margin-top:6px}
.v3-legend{position:absolute;left:20px;bottom:18px;width:230px}
.v3-legend .v3-ramp{height:6px;width:100%;
  background:linear-gradient(90deg,#1b5167,#62a8ff,#9ed4ae,#fac44d,#a97bff,#ff2509,#ff0d29)}
.v3-legend .v3-scale{display:flex;justify-content:space-between;font-size:9px;
  color:${COL.dim};margin-top:4px;letter-spacing:.08em}
.v3-legend .v3-lt{font-size:9px;letter-spacing:.18em;color:${COL.dim};margin-bottom:6px}
.v3-hint{position:absolute;right:20px;bottom:18px;font-size:9px;letter-spacing:.14em;
  color:${COL.dim};text-align:right;line-height:1.7}
.v3-tip{position:absolute;max-width:290px;padding:9px 11px;background:rgba(7,6,18,.96);
  border:1px solid rgba(98,168,255,.35);border-left:2px solid ${COL.fire};
  font-size:10px;line-height:1.55;color:${COL.text};pointer-events:none;
  opacity:0;transition:opacity .12s;z-index:9;letter-spacing:.02em}
.v3-tip.on{opacity:1}
.v3-tip{pointer-events:none}
.v3-tip b{display:block;color:${COL.fire};letter-spacing:.1em;margin-bottom:5px;font-size:10px}
.v3-tip u{display:block;margin-top:7px;padding-top:6px;text-decoration:none;
  border-top:1px solid rgba(98,168,255,.16);color:${COL.cyan};font-size:10px}
/* ---- the action menu ---------------------------------------------------
   Clicking a part of the machine acts on that part. The menu is built from
   what the SHELL passed in, never from anything this file invents: viz3d
   knows where the CPU is on screen and nothing whatever about power limits,
   so an action it was not given is an action that does not appear. */
.v3-menu{position:absolute;min-width:216px;max-width:288px;z-index:6;
  background:rgba(7,6,18,.97);border:1px solid rgba(98,168,255,.34);
  border-radius:7px;padding:7px;box-shadow:0 14px 40px rgba(0,0,0,.62);
  opacity:0;transform:translateY(-5px) scale(.97);pointer-events:none;
  transition:opacity .13s ease,transform .13s cubic-bezier(.2,.9,.3,1.1)}
.v3-menu.on{opacity:1;transform:none;pointer-events:auto}
.v3-menu .mh{font-size:9px;letter-spacing:.13em;text-transform:uppercase;
  color:${COL.fire};padding:3px 7px 7px;border-bottom:1px solid rgba(98,168,255,.14);
  margin-bottom:5px}
.v3-menu button{display:block;width:100%;text-align:left;appearance:none;border:0;
  background:transparent;color:${COL.text};font:inherit;font-size:11.5px;
  padding:6px 8px;border-radius:5px;cursor:pointer;transition:background .12s,color .12s}
.v3-menu button:hover:not(:disabled){background:rgba(98,168,255,.13);color:#fff}
.v3-menu button:disabled{color:${COL.dead};cursor:not-allowed}
.v3-menu button i{display:block;font-style:normal;font-size:9.5px;color:${COL.dim};
  margin-top:2px;line-height:1.4}
.v3-menu .mmsg{font-size:10.5px;padding:5px 8px;line-height:1.45}
.v3-menu .mmsg.err{color:${COL.fire}} .v3-menu .mmsg.ok{color:#4fe8b4}
/* A part you can act on is worth pointing out before the click. */
.v3-act-hint{position:absolute;left:20px;bottom:18px;font-size:9px;letter-spacing:.13em;
  color:${COL.dim};line-height:1.7;pointer-events:none}
.v3-act-hint b{color:${COL.cyan};font-weight:400}

/* ---- bare mode ---------------------------------------------------------
   Six callout cards, a legend and a header is a diagram. Bare mode keeps the
   machine and the temperature scale and drops the rest; the numbers are all
   still one hover away, and every one of them is also in Overview. */
.v3-root.bare .v3-col,.v3-root.bare .v3-hdr,.v3-root.bare .v3-lines{display:none}
.v3-toggle{position:absolute;right:20px;top:20px;z-index:5;appearance:none;
  border:1px solid rgba(98,168,255,.26);background:rgba(7,6,18,.72);color:${COL.dim};
  font:inherit;font-size:9px;letter-spacing:.12em;text-transform:uppercase;
  padding:5px 9px;border-radius:5px;cursor:pointer;transition:color .15s,border-color .15s}
.v3-toggle:hover{color:${COL.text};border-color:${COL.cyan}}
.v3-tip em{color:${COL.dim};font-style:normal}
.v3-stale{position:absolute;left:50%;top:16px;transform:translateX(-50%);
  font-size:9px;letter-spacing:.2em;color:${COL.fire};
  border:1px solid rgba(169,123,255,.4);padding:3px 9px;background:rgba(9,10,22,.7);
  opacity:0;transition:opacity .3s}
.v3-stale.on{opacity:1}
.v3-err{position:absolute;inset:0;display:flex;align-items:center;justify-content:center;
  padding:40px;color:${COL.fire};font-size:12px;white-space:pre-wrap;line-height:1.6}
`;

const CALLOUTS = [
  { id: 'cpu',  side: 'l', name: 'CPU',      sub: 'i7-7500U · 2C/4T', anchor: [-30, 26, -88], bars: 4 },
  { id: 'therm',side: 'l', name: 'THERMAL',  sub: 'package · exhaust', anchor: [-146, 24, -119] },
  { id: 'stor', side: 'l', name: 'STORAGE',  sub: 'root on USB flash', anchor: [-232, 16, 40] },
  { id: 'gpu',  side: 'r', name: 'GPU 940MX',sub: 'GM108M · 01:00.0', anchor: [48, 24, -92], dead: true },
  { id: 'mem',  side: 'r', name: 'MEMORY',   sub: '2× SODIMM · 11 GiB', anchor: [100, 22, -45] },
  { id: 'batt', side: 'r', name: 'BATTERY',  sub: 'pack · palmrest',   anchor: [-5, 24, 92] },
];

const NV_TIP = {
  title: 'NVIDIA GeForce 940MX — UNUSABLE',
  body: 'GM108M, 2048 MB, physically present at 01:00.0.\n\n'
      + 'Both GPUs are blacklisted on this build, and Secure Boot kernel '
      + 'lockdown refuses to load the proprietary module. There is no path to '
      + 'a working driver here, so there is no load, no temperature and no '
      + 'memory figure to read.\n\n'
      + 'Nothing on this die is animated: an idle-looking bar would be a lie.',
};

const PICKS = [
  { id: 'cpu', box: [[-54, 6, -104], [-6, 14, -72]],
    tip: { title: 'CPU PACKAGE — i7-7500U',
           body: 'Kaby Lake-U, 2 cores / 4 threads. The four tiles on the die are the '
               + 'four logical CPUs from /proc/stat; tiles 0-1 share core 0.\n\n'
               + 'Firmware ships a 25 W sustained limit on a 15 W part; fpms-powercap '
               + 'clamps it. If the deck is orange and the clocks are low, check that '
               + 'service before anything else.' } },
  { id: 'gpu', box: [[32, 6, -108], [64, 14, -76]], tip: NV_TIP },
  { id: 'stor', box: [[-250, 3, 28], [-186, 16, 52]],
    tip: { title: 'ROOT — USB FLASH',
           body: 'Root lives on a USB stick and it is the slowest thing in this machine '
               + 'by an order of magnitude. The pulses tracking along the board are '
               + 'real read/write traffic on that device.\n\n'
               + 'Never put swap here. Prefer zram; prefer fpms-tier pin over warm.' } },
  { id: 'batt', box: [[-108, 4, 28], [98, 16, 108]],
    tip: { title: 'BATTERY PACK',
           body: 'Three cells under the palmrest. The strip on the front edge is the '
               + 'same value, readable when the machine is viewed from the front.' } },
  { id: 'mem', box: [[64, 6, -62], [136, 13, -28]],
    tip: { title: 'MEMORY — 11 GiB',
           body: 'Lit portion is memory in use. Pinned pages (fpms-tier pin) are '
               + 'unevictable, which is why pin is bounded to a quarter of '
               + 'MemAvailable — an unbounded pin ends at the OOM killer, and on this '
               + 'machine that means ROS.' } },
  { id: 'therm', box: [[-168, 6, -132], [-124, 20, -104]],
    tip: { title: 'HEATPIPE & EXHAUST',
           body: 'Colour is package temperature. This machine genuinely runs 89-92 C '
               + 'under sustained load.\n\nThere is NO fan control and NO tachometer '
               + 'exposed on this chassis, so the plume is an ambient estimate from '
               + 'temperature alone. It is not an RPM reading and must not be read as one.' } },
];

/* ============================================================== renderer ===
 * Everything above is data and geometry. Below is the part that puts it on the
 * screen: context, programs, camera, the frame loop and the DOM overlay.
 *
 * Frame budget. Two physical cores are shared with ROS, so this renders at a
 * capped 30 fps, updates the DOM at 5 Hz and the panel texture at 4 Hz, and
 * stops the RAF loop outright when document.hidden. A hidden tab costs zero.  */

/* The glass deck. Built separately from the tray because it is drawn last,
 * blended, in its own program - it is the window you see the board through. */
function buildDeck() {
  const M = new Mesh();
  pushBox(M, { ...mat('alu'), x: 0, y: 20.6, z: 0,
               w: L.baseW - 10, h: 2.2, d: L.baseD - 10, bevel: 1.6 });
  return M;
}

/* Ground plane for the grid program. One quad, no attributes but position. */
function buildGridQuad() {
  const H = 1200;
  return new Float32Array([
    -H, 0, -H,  H, 0, -H,  H, 0, H,
    -H, 0, -H,  H, 0,  H, -H, 0, H,
  ]);
}

/* Static particle seeds: phase, lane, size, speed. Positions are entirely a
 * vertex-shader function of these and uTime, so a frame costs one uniform. */
function buildSeeds(n) {
  const a = new Float32Array(n * 4);
  /* Deterministic - a plume that reshuffles on every quality change looks
   * like a bug. Small LCG, seeded by hand. */
  let s = 0x2f6e2b1;
  const rnd = () => ((s = (s * 1103515245 + 12345) & 0x7fffffff) / 0x7fffffff);
  for (let i = 0; i < n; i++) {
    a[i * 4]     = rnd();
    a[i * 4 + 1] = rnd() * 2 - 1;
    a[i * 4 + 2] = 0.55 + rnd() * 1.1;
    a[i * 4 + 3] = 0.65 + rnd() * 0.8;
  }
  return a;
}

/* The storage trace, packed the way TRACE expects: xy = point, z = distance
 * along the polyline at that point, w = length of the segment starting there. */
const TRACE_U = (() => {
  const a = new Float32Array(16);
  let cum = 0;
  for (let i = 0; i < 4; i++) {
    const p = TRACE_PTS[i];
    const q = TRACE_PTS[i + 1];
    const seg = q ? Math.hypot(q[0] - p[0], q[1] - p[1]) : 0;
    a[i * 4] = p[0]; a[i * 4 + 1] = p[1]; a[i * 4 + 2] = cum; a[i * 4 + 3] = seg;
    cum += seg;
  }
  return a;
})();
const TRACE_LEN = TRACE_U[8] + TRACE_U[11];

/* World point -> CSS pixels. Returns false behind the camera, and the caller
 * must respect that or leader lines fly off to infinity when you orbit under
 * the machine. */
function project(vp, p, w, h, out) {
  const x  = vp[0] * p[0] + vp[4] * p[1] + vp[8]  * p[2] + vp[12];
  const y  = vp[1] * p[0] + vp[5] * p[1] + vp[9]  * p[2] + vp[13];
  const wq = vp[3] * p[0] + vp[7] * p[1] + vp[11] * p[2] + vp[15];
  if (!(wq > 1e-4)) return false;
  out[0] = (x / wq * 0.5 + 0.5) * w;
  out[1] = (1 - (y / wq * 0.5 + 0.5)) * h;
  return true;
}

/* ---------------------------------------------------------------- camera ---
 * Orbit with a floor and a ceiling on elevation, because the interesting face
 * of this model is the deck and there is nothing to see from underneath. */

const FOVY = 36 * Math.PI / 180;

class Orbit {
  constructor() {
    this.az = 0.66; this.el = 0.50; this.dist = 720;
    this.tAz = this.az; this.tEl = this.el; this.tDist = this.dist;
    this.target = [0, 62, -4];
    this.auto = true;
    this.idle = 0;
    this.eye = [0, 0, 0];
    this.view = new Float32Array(16);
    this.proj = new Float32Array(16);
    this.vp = new Float32Array(16);
    this.basis = { fwd: [0, 0, 0], right: [0, 0, 0], up: [0, 0, 0] };
  }
  nudge(dx, dy) {
    this.tAz -= dx * 0.006;
    this.tEl = clamp(this.tEl + dy * 0.005, -0.06, 1.32);
    this.idle = 0;
  }
  zoom(dz) {
    this.tDist = clamp(this.tDist * Math.exp(dz * 0.0016), 300, 1900);
    this.idle = 0;
  }
  step(dt, autoAllowed) {
    this.idle += dt;
    if (autoAllowed && this.auto && this.idle > 5) this.tAz += dt * 0.055;
    const k = clamp(dt * 7, 0, 1);
    this.az += (this.tAz - this.az) * k;
    this.el += (this.tEl - this.el) * k;
    this.dist += (this.tDist - this.dist) * k;

    const ce = Math.cos(this.el);
    this.eye[0] = this.target[0] + this.dist * ce * Math.sin(this.az);
    this.eye[1] = this.target[1] + this.dist * Math.sin(this.el);
    this.eye[2] = this.target[2] + this.dist * ce * Math.cos(this.az);
  }
  matrices(aspect) {
    m4.perspective(this.proj, FOVY, aspect || 1, 12, 5200);
    m4.lookAt(this.view, this.eye, this.target, [0, 1, 0]);
    m4.mul(this.vp, this.proj, this.view);
    /* Camera basis, reused for picking rays - the view matrix rows already
     * hold it, so there is no second normalise anywhere. */
    const v = this.view;
    this.basis.right = [v[0], v[4], v[8]];
    this.basis.up    = [v[1], v[5], v[9]];
    this.basis.fwd   = [-v[2], -v[6], -v[10]];
    return this.vp;
  }
  /* Ray through a point in NDC (-1..1), no matrix inverse required. */
  ray(ndcX, ndcY, aspect) {
    const t = Math.tan(FOVY / 2);
    const { fwd, right, up } = this.basis;
    const d = [
      fwd[0] + right[0] * ndcX * aspect * t + up[0] * ndcY * t,
      fwd[1] + right[1] * ndcX * aspect * t + up[1] * ndcY * t,
      fwd[2] + right[2] * ndcX * aspect * t + up[2] * ndcY * t,
    ];
    return { o: this.eye, d: norm3(d) };
  }
}

/* Slab test. Returns entry distance or Infinity. */
function hitAABB(ray, lo, hi) {
  let t0 = 0, t1 = 1e9;
  for (let i = 0; i < 3; i++) {
    const inv = 1 / (ray.d[i] || 1e-9);
    let a = (lo[i] - ray.o[i]) * inv, b = (hi[i] - ray.o[i]) * inv;
    if (a > b) { const s = a; a = b; b = s; }
    if (a > t0) t0 = a;
    if (b < t1) t1 = b;
    if (t0 > t1) return Infinity;
  }
  return t0;
}

/* ----------------------------------------------------------- panel canvas --
 * Real text on the model, without shipping a font atlas. 512x256, repainted
 * four times a second. */

const SCR_W = 512, SCR_H = 256;
const MONO = '"DejaVu Sans Mono","JetBrains Mono",monospace';

function paintScreen(g, T) {
  g.fillStyle = '#05080c'; g.fillRect(0, 0, SCR_W, SCR_H);
  g.fillStyle = 'rgba(98,168,255,0.10)'; g.fillRect(0, 0, SCR_W, 30);
  g.fillStyle = COL.cyan;
  g.font = '600 15px ' + MONO;
  g.fillText('FPMS CORTEX', 14, 21);
  g.fillStyle = COL.dim;
  g.font = '11px ' + MONO;
  g.fillText('R5-571TG', SCR_W - 96, 21);

  const pkg = T.pkgC.value;
  g.font = '600 62px ' + MONO;
  g.fillStyle = pkg === null ? COL.dim : rampTempCSS(pkg);
  g.fillText(pkg === null ? '--' : pkg.toFixed(0), 14, 100);
  g.font = '14px ' + MONO;
  g.fillStyle = COL.dim;
  g.fillText(pkg === null ? 'PACKAGE UNKNOWN' : '°C PACKAGE', 14, 124);

  /* four thread zones */
  const bx = 250, bw = 54, bh = 62;
  for (let i = 0; i < 4; i++) {
    const x = bx + i * (bw + 8), y = 118 - bh;
    g.fillStyle = 'rgba(98,168,255,0.12)'; g.fillRect(x, y, bw, bh);
    const v = T.cores[i].value;
    if (v === null) {
      g.strokeStyle = COL.dim; g.lineWidth = 1;
      g.setLineDash([3, 3]); g.strokeRect(x + .5, y + .5, bw - 1, bh - 1);
      g.setLineDash([]);
    } else {
      const h = Math.max(1, bh * clamp(v, 0, 1));
      g.fillStyle = pkg === null ? COL.cyan : rampTempCSS(lerp(46, pkg, clamp(v, 0, 1)));
      g.fillRect(x, y + bh - h, bw, h);
    }
    g.fillStyle = COL.dim; g.font = '10px ' + MONO;
    g.fillText('T' + i, x + 2, 132);
  }

  const rows = [
    ['LOAD1', T.load1.value === null ? null : T.load1.value.toFixed(2), ''],
    ['CLOCK', T.freq.value === null ? null : (T.freq.value / 1000).toFixed(2), ' GHz'],
    ['MEM', T.memUsed.value === null ? null : (T.memUsed.value * 100).toFixed(0), ' %'],
    ['I/O', T.ioAmt.value === null ? null : (T.ioAmt.value * 100).toFixed(0), ' %'],
    ['BATT', T.batt.value === null ? null : (T.batt.value * 100).toFixed(0), ' %'],
  ];
  g.font = '13px ' + MONO;
  let y = 162;
  for (const [k, v, u] of rows) {
    g.fillStyle = COL.dim; g.fillText(k, 14, y);
    g.fillStyle = v === null ? COL.dead : COL.text;
    g.fillText(v === null ? 'unknown' : v + u, 96, y);
    y += 19;
  }
  g.fillStyle = COL.dead;
  g.font = '12px ' + MONO;
  g.fillText('GPU 940MX  blacklisted / lockdown', 250, 181);
  g.fillText('no driver — no figures to read', 250, 199);
  g.fillStyle = 'rgba(169,123,255,0.55)';
  g.fillRect(250, 210, 236, 1);
  g.fillStyle = COL.fire;
  g.font = '11px ' + MONO;
  g.fillText('ROS 2 HUMBLE · OFFLINE OK', 250, 232);
}

/* ================================================================= mount ===*/

const UNK = '—';
let cssInjected = false;

function injectCSS(doc) {
  if (cssInjected && doc.getElementById('v3-style')) return;
  const st = doc.createElement('style');
  st.id = 'v3-style';
  st.textContent = CSS;
  doc.head.appendChild(st);
  cssInjected = true;
}

/* Measured on this machine's own HD 620 (Mesa i915) at a 1600x900 stage:
 * q1 ~7.6 ms, q2 ~17.9 ms, q3 ~51 ms per GPU-synchronised frame. dpr above
 * ~1.5 is what makes this GPU miss 30 fps, so the top tier supersamples
 * modestly rather than at 2x - a 2x tier would just be a stutter setting. */
const QUALITY = [
  { dpr: 1.0,  parts: 0,   grid: false, vig: false, screen: false },
  { dpr: 1.0,  parts: 96,  grid: true,  vig: false, screen: true  },
  { dpr: 1.25, parts: 190, grid: true,  vig: true,  screen: true  },
  { dpr: 1.5,  parts: 320, grid: true,  vig: true,  screen: true  },
];

export function mount(rootElement, opts) {
  const o = opts || {};
  const doc = (rootElement && rootElement.ownerDocument) || document;
  injectCSS(doc);

  const root = doc.createElement('div');
  root.className = 'v3-root';
  rootElement.appendChild(root);

  const canvas = doc.createElement('canvas');
  root.appendChild(canvas);

  const T = makeTelemetry();
  let qi = clamp(o.quality === undefined ? 2 : o.quality | 0, 0, 3);
  const targetFps = o.fps || 30;

  /* ---- context ---------------------------------------------------------- */
  let gl = null;
  try {
    const attrs = { alpha: false, antialias: qi >= 2, depth: true, stencil: false,
                    premultipliedAlpha: true, powerPreference: 'low-power',
                    preserveDrawingBuffer: !!o.preserveDrawingBuffer,
                    failIfMajorPerformanceCaveat: false };
    gl = canvas.getContext('webgl', attrs) || canvas.getContext('experimental-webgl', attrs);
  } catch (e) { gl = null; }

  if (!gl) {
    const err = doc.createElement('div');
    err.className = 'v3-err';
    err.textContent = 'viz3d: no WebGL context.\nThe model cannot be drawn on this display.';
    root.appendChild(err);
    return { update() {}, destroy() { root.remove(); }, setQuality() {}, ok: false };
  }
  gl.getExtension('OES_standard_derivatives');

  /* ---- programs and buffers -------------------------------------------- */
  let P, meshBase, meshLid, meshDeck, screenBuf, gridBuf, quadBuf, seedBuf, tex, scrCanvas, scrCtx;
  try {
    P = {
      surf:  makeProgram(gl, SURFACE_VS, SURFACE_FS, 'surface'),
      deck:  makeProgram(gl, DECK_VS,    DECK_FS,    'deck'),
      scr:   makeProgram(gl, SCREEN_VS,  SCREEN_FS,  'screen'),
      part:  makeProgram(gl, PART_VS,    PART_FS,    'particles'),
      bg:    makeProgram(gl, FULL_VS,    BG_FS,      'bg'),
      grid:  makeProgram(gl, GRID_VS,    GRID_FS,    'grid'),
      over:  makeProgram(gl, FULL_VS,    OVERLAY_FS, 'overlay'),
    };
    meshBase = uploadMesh(gl, buildBase());
    meshLid  = uploadMesh(gl, buildLid());
    meshDeck = uploadMesh(gl, buildDeck());

    const S = buildScreen();
    const sd = new Float32Array(S.count * 8);
    for (let i = 0; i < S.count; i++) {
      sd[i * 8] = S.pos[i * 3]; sd[i * 8 + 1] = S.pos[i * 3 + 1]; sd[i * 8 + 2] = S.pos[i * 3 + 2];
      sd[i * 8 + 3] = S.nor[i * 3]; sd[i * 8 + 4] = S.nor[i * 3 + 1]; sd[i * 8 + 5] = S.nor[i * 3 + 2];
      sd[i * 8 + 6] = S.uv[i * 2]; sd[i * 8 + 7] = S.uv[i * 2 + 1];
    }
    screenBuf = { b: gl.createBuffer(), count: S.count };
    gl.bindBuffer(gl.ARRAY_BUFFER, screenBuf.b);
    gl.bufferData(gl.ARRAY_BUFFER, sd, gl.STATIC_DRAW);

    gridBuf = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, gridBuf);
    gl.bufferData(gl.ARRAY_BUFFER, buildGridQuad(), gl.STATIC_DRAW);

    quadBuf = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, quadBuf);
    gl.bufferData(gl.ARRAY_BUFFER,
      new Float32Array([-1, -1, 3, -1, -1, 3]), gl.STATIC_DRAW);

    seedBuf = { b: gl.createBuffer(), n: 0 };

    scrCanvas = doc.createElement('canvas');
    scrCanvas.width = SCR_W; scrCanvas.height = SCR_H;
    scrCtx = scrCanvas.getContext('2d');
    tex = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, tex);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
    paintScreen(scrCtx, T);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, scrCanvas);
  } catch (e) {
    const err = doc.createElement('div');
    err.className = 'v3-err';
    err.textContent = String(e && e.message ? e.message : e);
    root.appendChild(err);
    return { update() {}, destroy() { root.remove(); }, setQuality() {}, ok: false, error: e };
  }

  function setSeeds(n) {
    if (seedBuf.n === n) return;
    seedBuf.n = n;
    if (!n) return;
    gl.bindBuffer(gl.ARRAY_BUFFER, seedBuf.b);
    gl.bufferData(gl.ARRAY_BUFFER, buildSeeds(n), gl.STATIC_DRAW);
  }
  setSeeds(QUALITY[qi].parts);

  /* Attribute arrays are per-program; leaving one enabled for a program that
   * does not declare it reads garbage. Track and disable. */
  const on = new Set();
  function attribs(prog, list) {
    const want = new Set();
    for (const [name, size, stride, off] of list) {
      const l = prog.a[name];
      if (l === undefined || l < 0) continue;
      want.add(l);
      if (!on.has(l)) { gl.enableVertexAttribArray(l); on.add(l); }
      gl.vertexAttribPointer(l, size, gl.FLOAT, false, stride * 4, off * 4);
    }
    for (const l of Array.from(on)) {
      if (!want.has(l)) { gl.disableVertexAttribArray(l); on.delete(l); }
    }
  }
  const SURF_ATTRS = [['aPos', 3, STRIDE, 0], ['aNor', 3, STRIDE, 3],
                      ['aColor', 3, STRIDE, 6], ['aLocal', 3, STRIDE, 9],
                      ['aParam', 4, STRIDE, 12]];

  /* ---- uniform scratch --------------------------------------------------- */
  const U = {
    core: new Float32Array(16),
    pkg:  new Float32Array(4),
    io:   new Float32Array(4),
    batt: new Float32Array(4),
    misc: new Float32Array(4),
    flow: new Float32Array(4),
    res:  new Float32Array(2),
    vent: new Float32Array([L.vent.x, 11.0, L.vent.z]),
  };
  const MODEL_ID = m4.ident(new Float32Array(16));
  const MODEL_LID = m4.hinge(new Float32Array(16), L.lidOpenDeg, L.hingeY, L.hingeZ);
  /* The lid is a pure rotation about the hinge, so its inverse is the same
   * rotation the other way. Picking transforms the ray into lid space rather
   * than transforming the lid, which keeps the AABB axis-aligned. */
  const MODEL_LID_INV = m4.hinge(new Float32Array(16), -L.lidOpenDeg, L.hingeY, L.hingeZ);
  const LID_LO = [-L.baseW / 2, L.deckTop - 0.6, -L.lidLen / 2];
  const LID_HI = [ L.baseW / 2, L.deckTop + 1.6 + L.lidTh, L.lidLen / 2];

  function telem(prog) {
    const u = prog.u;
    if (u.uCore)  gl.uniform4fv(u.uCore, U.core);
    if (u.uPkg)   gl.uniform4fv(u.uPkg, U.pkg);
    if (u.uTrace) gl.uniform4fv(u.uTrace, TRACE_U);
    if (u.uIo)    gl.uniform4fv(u.uIo, U.io);
    if (u.uBatt)  gl.uniform4fv(u.uBatt, U.batt);
    if (u.uMisc)  gl.uniform4fv(u.uMisc, U.misc);
    if (u.uTime)  gl.uniform1f(u.uTime, tSec);
    if (u.uCamPos) gl.uniform3fv(u.uCamPos, cam.eye);
  }

  /* ---- overlay DOM ------------------------------------------------------- */
  const ui = doc.createElement('div');
  ui.className = 'v3-ui';
  root.appendChild(ui);

  const svgNS = 'http://www.w3.org/2000/svg';
  const svg = doc.createElementNS(svgNS, 'svg');
  svg.setAttribute('class', 'v3-lines');
  ui.appendChild(svg);

  const hdr = doc.createElement('div');
  hdr.className = 'v3-hdr';
  hdr.innerHTML = '<b>FPMS CORTEX</b> · SYSTEM MODEL v' + VERSION
    + '<div class="v3-sub">ACER ASPIRE R5-571TG · LIVE TELEMETRY</div>';
  ui.appendChild(hdr);

  const colL = doc.createElement('div'); colL.className = 'v3-col l'; ui.appendChild(colL);
  const colR = doc.createElement('div'); colR.className = 'v3-col r'; ui.appendChild(colR);

  const cards = {};
  for (const c of CALLOUTS) {
    const el = doc.createElement('div');
    el.className = 'v3-c' + (c.dead ? ' dead' : '');
    let html = '<div class="v3-c-n">' + c.name + '</div>'
             + '<div class="v3-c-s">' + c.sub + '</div>'
             + '<div class="v3-c-v unk">' + UNK + '</div>'
             + '<div class="v3-c-x"></div>';
    if (c.bars) {
      html += '<div class="v3-bars">'
            + new Array(c.bars).fill('<i><s></s></i>').join('') + '</div>';
    }
    if (c.dead) html += '<span class="v3-tag">NO DRIVER</span>';
    el.innerHTML = html;
    (c.side === 'l' ? colL : colR).appendChild(el);
    const line = doc.createElementNS(svgNS, 'path');
    line.setAttribute('fill', 'none');
    line.setAttribute('stroke', 'rgba(98,168,255,0.34)');
    line.setAttribute('stroke-width', '1');
    svg.appendChild(line);
    const dot = doc.createElementNS(svgNS, 'circle');
    dot.setAttribute('r', '2.5');
    dot.setAttribute('fill', 'none');
    dot.setAttribute('stroke', c.dead ? COL.dead : COL.cyan);
    dot.setAttribute('stroke-width', '1');
    svg.appendChild(dot);
    cards[c.id] = {
      def: c, el, line, dot,
      v: el.querySelector('.v3-c-v'),
      x: el.querySelector('.v3-c-x'),
      bars: Array.from(el.querySelectorAll('.v3-bars s')),
    };
  }

  const legend = doc.createElement('div');
  legend.className = 'v3-legend';
  legend.innerHTML = '<div class="v3-lt">PACKAGE TEMPERATURE</div>'
    + '<div class="v3-ramp"></div>'
    + '<div class="v3-scale"><span>32</span><span>64</span><span>83</span>'
    + '<span>90</span><span>97 °C</span></div>';
  ui.appendChild(legend);

  const hint = doc.createElement('div');
  hint.className = 'v3-hint';
  hint.innerHTML = 'DRAG · ORBIT<br>WHEEL · ZOOM<br>CLICK · CONTROL';
  ui.appendChild(hint);

  /* Bare mode. The default follows the app's density setting, so the one
   * toggle in the title bar means the same thing here as it does in every
   * other panel; this button is the local override for when you want the
   * cards on a single screen without changing the whole app. */
  const toggle = doc.createElement('button');
  toggle.type = 'button';
  toggle.className = 'v3-toggle';
  ui.appendChild(toggle);
  let bare = o.bare === undefined
    ? (doc.body && doc.body.getAttribute('data-density') === 'simple')
    : !!o.bare;

  function applyBare() {
    root.classList.toggle('bare', bare);
    toggle.textContent = bare ? 'Show readouts' : 'Hide readouts';
    toggle.title = bare
      ? 'six callout cards, off - hover any part for the same numbers'
      : 'hide the callouts and keep the machine';
  }
  toggle.addEventListener('click', () => { bare = !bare; applyBare(); });
  applyBare();

  const onDensity = (e) => {
    const m = e && e.detail && e.detail.mode;
    if (m === 'simple' || m === 'full') { bare = (m === 'simple'); applyBare(); }
  };
  window.addEventListener('cortex:density', onDensity);

  const stale = doc.createElement('div');
  stale.className = 'v3-stale';
  stale.textContent = 'TELEMETRY STALE';
  ui.appendChild(stale);

  const tip = doc.createElement('div');
  tip.className = 'v3-tip';
  ui.appendChild(tip);

  /* ---- control -----------------------------------------------------------
   * The model was a read-out. Every number on it was already somewhere else in
   * the app, so as a page it was the prettiest way to learn nothing you could
   * not learn faster from Overview.
   *
   * It is now the place you act on the machine, because pointing at the part
   * you mean is a better selector than a menu of sixteen panels: click the
   * heatpipe to change the power profile, the stick to pin or drop caches, the
   * memory to reclaim it. `opts.actions` maps a pick id to a list of
   * {label, hint, run}. viz3d supplies NOTHING - it has no idea what a power
   * limit is, and a part the shell gave no actions for opens no menu. */
  const actions = (o.actions && typeof o.actions === 'object') ? o.actions : {};
  const hasActions = (id) => Array.isArray(actions[id]) && actions[id].length > 0;

  const menu = doc.createElement('div');
  menu.className = 'v3-menu';
  ui.appendChild(menu);
  let menuOpen = null, menuBusy = false;

  const closeMenu = () => {
    menuOpen = null;
    menu.classList.remove('on');
  };

  function menuMsg(kind, text) {
    const m = doc.createElement('div');
    m.className = 'mmsg ' + kind;
    m.textContent = text;
    menu.appendChild(m);
  }

  function openMenu(pk, px, py) {
    const list = actions[pk.id];
    if (!list || !list.length) return;
    menuOpen = pk.id;
    menu.replaceChildren();
    const h = doc.createElement('div');
    h.className = 'mh';
    h.textContent = (pk.tip && pk.tip.title) ? pk.tip.title : pk.id;
    menu.appendChild(h);

    for (const a of list) {
      const b = doc.createElement('button');
      b.type = 'button';
      b.textContent = a.label;
      if (a.hint) {
        const i = doc.createElement('i');
        i.textContent = a.hint;
        b.appendChild(i);
      }
      if (a.disabled) {
        b.disabled = true;
      } else {
        b.addEventListener('click', async (ev) => {
          ev.stopPropagation();
          if (menuBusy) return;
          menuBusy = true;
          const was = b.firstChild.textContent;
          b.firstChild.textContent = 'working...';
          try {
            const r = await a.run();
            /* A refusal is shown WHERE IT WAS ASKED FOR. The helper's refusals
             * name the next command, and a toast in another corner of the app
             * is how that gets lost. */
            menu.replaceChildren();
            menuMsg('ok', (r && r.message) || (was + ' - done'));
            setTimeout(() => { if (menuOpen === pk.id) closeMenu(); }, 1500);
          } catch (e) {
            menu.replaceChildren();
            menuMsg('err', String((e && e.message) || e));
          } finally {
            menuBusy = false;
          }
        });
      }
      menu.appendChild(b);
    }

    menu.classList.add('on');
    const w = root.clientWidth, h2 = root.clientHeight;
    const mw = menu.offsetWidth || 232, mh = menu.offsetHeight || 120;
    menu.style.left = clamp(px + 12, 8, Math.max(8, w - mw - 8)) + 'px';
    menu.style.top  = clamp(py + 10, 8, Math.max(8, h2 - mh - 8)) + 'px';
  }

  /* Takes the PICK, not the pick's tip. It used to take the tip object, which
   * carries only {title, body} - so the `id` this needs to look up the part's
   * actions was always undefined and the "click to control" line never
   * rendered once. It failed silently, because an absent hint looks exactly
   * like a part that has no actions. */
  function showTip(pick, px, py) {
    if (!pick || !pick.tip) { tip.classList.remove('on'); return; }
    tip.innerHTML = '<b></b><em></em><u></u>';
    tip.firstChild.textContent = pick.tip.title;
    tip.childNodes[1].textContent = pick.tip.body;
    const u = tip.lastChild;
    if (pick.id && hasActions(pick.id)) {
      u.textContent = 'click to control \u2192 '
        + actions[pick.id].map((a) => a.label).join(' \u00b7 ');
    } else {
      u.remove();
    }
    tip.classList.add('on');
    const w = root.clientWidth, h = root.clientHeight;
    const tw = 300, th = tip.offsetHeight || 140;
    tip.style.left = clamp(px + 16, 8, Math.max(8, w - tw - 8)) + 'px';
    tip.style.top  = clamp(py + 14, 8, Math.max(8, h - th - 8)) + 'px';
  }

  /* ---- interaction ------------------------------------------------------- */
  const cam = new Orbit();
  if (o.autoRotate === false) cam.auto = false;
  let W = 1, H = 1, dpr = 1;
  let hoverPick = null, lastPtr = [0, 0];
  const pointers = new Map();
  let pinch0 = 0;

  /* A click is a press that did not travel. Without this, every orbit that
   * happened to end over the CPU opened the CPU menu, which made the model
   * unusable exactly when you were looking closely at something. 5 px is the
   * measured slop of a deliberate click on this trackpad. */
  let downAt = null, downPick = null;
  const CLICK_SLOP = 5;

  const onDown = (e) => {
    downAt = [e.clientX, e.clientY];
    downPick = hoverPick;
    pointers.set(e.pointerId, [e.clientX, e.clientY]);
    if (pointers.size === 2) {
      const [a, b] = Array.from(pointers.values());
      pinch0 = Math.hypot(a[0] - b[0], a[1] - b[1]);
    }
    if (canvas.setPointerCapture) { try { canvas.setPointerCapture(e.pointerId); } catch (_) {} }
    cam.idle = 0;
  };
  const onMove = (e) => {
    const prev = pointers.get(e.pointerId);
    if (prev) {
      if (pointers.size === 2) {
        pointers.set(e.pointerId, [e.clientX, e.clientY]);
        const [a, b] = Array.from(pointers.values());
        const d = Math.hypot(a[0] - b[0], a[1] - b[1]);
        if (pinch0 > 0) cam.zoom((pinch0 - d) * 1.4);
        pinch0 = d;
      } else {
        cam.nudge(e.clientX - prev[0], e.clientY - prev[1]);
        pointers.set(e.pointerId, [e.clientX, e.clientY]);
      }
      tip.classList.remove('on');
      return;
    }
    const r = canvas.getBoundingClientRect();
    lastPtr = [e.clientX - r.left, e.clientY - r.top];
    pickAt(lastPtr[0], lastPtr[1], r.width, r.height);
  };
  const onUp = (e) => {
    pointers.delete(e.pointerId);
    pinch0 = 0;
    if (!downAt) return;
    const moved = Math.hypot(e.clientX - downAt[0], e.clientY - downAt[1]);
    const pk = downPick;
    downAt = null; downPick = null;
    if (moved > CLICK_SLOP) return;                 // that was an orbit
    if (!pk || !hasActions(pk.id)) { closeMenu(); return; }
    if (menuOpen === pk.id) { closeMenu(); return; }  // click again to dismiss
    const r = root.getBoundingClientRect();
    tip.classList.remove('on');
    openMenu(pk, e.clientX - r.left, e.clientY - r.top);
  };
  const onWheel = (e) => { e.preventDefault(); cam.zoom(e.deltaY); };
  const onLeave = () => { hoverPick = null; tip.classList.remove('on'); };

  /* Apply a rigid transform to a ray. Only used for the lid, which is why it
   * assumes no scale: the direction is rotated, not renormalised. */
  function xformRay(m, ray) {
    const tp = (p, wOne) => [
      m[0] * p[0] + m[4] * p[1] + m[8]  * p[2] + (wOne ? m[12] : 0),
      m[1] * p[0] + m[5] * p[1] + m[9]  * p[2] + (wOne ? m[13] : 0),
      m[2] * p[0] + m[6] * p[1] + m[10] * p[2] + (wOne ? m[14] : 0),
    ];
    return { o: tp(ray.o, true), d: tp(ray.d, false) };
  }

  function pickAt(px, py, w, h) {
    if (!w || !h) return;
    const ray = cam.ray((px / w) * 2 - 1, 1 - (py / h) * 2, w / h);
    let best = Infinity, hit = null;
    for (const pk of PICKS) {
      const t = hitAABB(ray, pk.box[0], pk.box[1]);
      if (t < best) { best = t; hit = pk; }
    }
    /* The open lid stands between the camera and the base for most of the
     * orbit. Without this, hovering the panel reports the battery underneath
     * it - a callout pointing at something you cannot see. */
    if (hit && hitAABB(xformRay(MODEL_LID_INV, ray), LID_LO, LID_HI) < best) hit = null;
    hoverPick = hit;
    /* The cursor is the cheapest possible affordance and the only one that
     * survives the card being hidden in bare mode. */
    canvas.style.cursor = (hit && hasActions(hit.id)) ? 'pointer' : 'default';
    showTip(hit, px, py);
  }

  canvas.addEventListener('pointerdown', onDown);
  canvas.addEventListener('pointermove', onMove);
  canvas.addEventListener('pointerup', onUp);
  canvas.addEventListener('pointercancel', onUp);
  canvas.addEventListener('pointerleave', onLeave);
  canvas.addEventListener('wheel', onWheel, { passive: false });
  menu.addEventListener('pointerdown', (e) => e.stopPropagation());
  canvas.style.pointerEvents = 'auto';
  canvas.style.touchAction = 'none';

  for (const c of CALLOUTS) {
    const pk = PICKS.find((p) => p.id === c.id);
    if (!pk) continue;
    cards[c.id].el.addEventListener('pointerenter', (e) => {
      const r = root.getBoundingClientRect();
      showTip(pk, e.clientX - r.left, e.clientY - r.top);
    });
    cards[c.id].el.addEventListener('pointerleave', onLeave);
  }

  /* ---- sizing ------------------------------------------------------------ */
  function resize() {
    const q = QUALITY[qi];
    dpr = Math.min(o.maxDpr || 2, (typeof devicePixelRatio === 'number' ? devicePixelRatio : 1) * q.dpr);
    const cw = Math.max(1, root.clientWidth || rootElement.clientWidth || 960);
    const ch = Math.max(1, root.clientHeight || rootElement.clientHeight || 600);
    W = cw; H = ch;
    const bw = Math.max(1, Math.round(cw * dpr)), bh = Math.max(1, Math.round(ch * dpr));
    if (canvas.width !== bw || canvas.height !== bh) {
      canvas.width = bw; canvas.height = bh;
    }
    svg.setAttribute('viewBox', '0 0 ' + cw + ' ' + ch);
    U.res[0] = bw; U.res[1] = bh;
  }
  resize();
  let ro = null;
  if (typeof ResizeObserver === 'function') {
    ro = new ResizeObserver(resize);
    ro.observe(root);
  }
  const onWinResize = () => resize();
  (doc.defaultView || window).addEventListener('resize', onWinResize);

  /* ---- telemetry -> uniforms -------------------------------------------- */
  function packUniforms(dt) {
    for (let i = 0; i < 4; i++) {
      const s = T.cores[i];
      s.step(dt);
      U.core[i * 4]     = CORE_POS[i][0];
      U.core[i * 4 + 1] = CORE_POS[i][1];
      U.core[i * 4 + 2] = s.known ? clamp(s.v, 0, 1) : 0;
      U.core[i * 4 + 3] = s.known ? 1 : 0;
    }
    T.pkgC.step(dt); T.load1.step(dt); T.freq.step(dt); T.pl1.step(dt);
    T.watts.step(dt); T.memUsed.step(dt); T.ioAmt.step(dt); T.ioRW.step(dt);
    T.batt.step(dt);

    const pkg = T.pkgC.value;
    U.pkg[0] = pkg === null ? 46 : pkg;
    U.pkg[1] = pkg === null ? 0 : 1;
    /* "throttle": how far the sustained draw is over the 15 W part. Unknown
     * stays 0 - this drives nothing but the readout, deliberately. */
    const w = T.watts.value, pl = T.pl1.value;
    U.pkg[2] = (w !== null && pl !== null && pl > 0) ? clamp(w / pl, 0, 1.5) : 0;
    U.pkg[3] = pkg === null ? 0 : smoothstep(50, 88, pkg);

    const io = T.ioAmt.value;
    T.ioPhase = (T.ioPhase + dt * (26 + 210 * (io === null ? 0 : io))) % 190;
    U.io[0] = io === null ? 0 : io;
    U.io[1] = T.ioPhase;
    U.io[2] = io === null ? 0 : 1;
    U.io[3] = T.ioRW.value === null ? 0 : clamp(T.ioRW.v, 0, 1);

    const b = T.batt.value;
    U.batt[0] = b === null ? 0 : b;
    U.batt[1] = b === null ? 0 : 1;
    U.batt[2] = /charg/i.test(T.battStatus || '') && !/dischar/i.test(T.battStatus || '') ? 1 : 0;
    U.batt[3] = b === null ? 0 : 1 - smoothstep(0.15, 0.35, b);

    U.misc[0] = T.memUsed.value === null ? 0 : clamp(T.memUsed.v, 0, 1);
    U.misc[1] = T.memUsed.value === null ? 0 : 1;
    U.misc[2] = T.load1.value === null ? 0 : T.load1.v;
    U.misc[3] = T.freq.value === null ? 0 : clamp((T.freq.v - 400) / 3100, 0, 1);

    const hot = U.pkg[3] * U.pkg[1];
    U.flow[0] = hot;
    U.flow[1] = 0.30 + 0.70 * hot;
    U.flow[2] = U.pkg[0];
    U.flow[3] = U.pkg[1];
  }

  /* ---- DOM refresh, 5 Hz -------------------------------------------------- */
  const anchorPx = [0, 0];
  function fmt(v, digits) { return v === null ? null : v.toFixed(digits); }
  function setCard(id, val, unit, extra, off) {
    const c = cards[id];
    if (!c) return;
    if (val === null || val === undefined) {
      if (c.v.textContent !== UNK) { c.v.textContent = UNK; }
      c.v.className = 'v3-c-v unk';
    } else {
      c.v.className = 'v3-c-v';
      const txt = val + (unit ? '<u>' + unit + '</u>' : '');
      if (c.v.innerHTML !== txt) c.v.innerHTML = txt;
    }
    const ex = extra == null ? '' : extra;
    if (c.x.textContent !== ex) c.x.textContent = ex;
    c.el.classList.toggle('off', !!off);
  }

  function refreshDOM() {
    /* CPU */
    let sum = 0, n = 0;
    for (const s of T.cores) if (s.known) { sum += clamp(s.v, 0, 1); n++; }
    setCard('cpu', n ? (sum / n * 100).toFixed(0) : null, '%',
      (T.freq.value === null ? 'clock ' + UNK : 'clock ' + (T.freq.v / 1000).toFixed(2) + ' GHz')
      + (T.load1.value === null ? '' : '  load ' + T.load1.v.toFixed(2)), !n);
    const cb = cards.cpu.bars;
    for (let i = 0; i < cb.length; i++) {
      const s = T.cores[i];
      cb[i].style.height = (s.known ? clamp(s.v, 0, 1) * 100 : 0).toFixed(0) + '%';
      cb[i].style.background = s.known
        ? (T.pkgC.value === null ? COL.cyan : rampTempCSS(lerp(46, T.pkgC.v, clamp(s.v, 0, 1))))
        : COL.dead;
    }

    /* thermal */
    const pkg = T.pkgC.value;
    setCard('therm', fmt(pkg, 0), '°C',
      pkg === null ? 'no usable sensor'
        : (pkg >= 88 ? 'at the ceiling · 89-92 C is normal here'
          : 'exhaust rear-left · no tachometer'), pkg === null);
    if (pkg !== null) cards.therm.v.style.color = rampTempCSS(pkg);
    else cards.therm.v.style.color = '';

    /* storage */
    const io = T.ioAmt.value;
    const st = dig(T.raw, ['storage']) || {};
    const rb = num(st.read_bps), wb = num(st.write_bps);
    const mb = (v) => (v === null ? UNK : (v / 1e6).toFixed(1));
    setCard('stor', io === null ? null : (io * 100).toFixed(0), '%',
      (rb === null && wb === null) ? 'USB flash · rates unknown'
        : 'R ' + mb(rb) + '  W ' + mb(wb) + ' MB/s', io === null);

    /* GPU - never animated, never faked */
    setCard('gpu', null, '', T.nvidiaPresent === false
      ? 'not reported by the host' : 'blacklisted · kernel lockdown');
    cards.gpu.v.textContent = 'N/A';

    /* memory */
    const mu = T.memUsed.value;
    const tot = gnum(T.raw, 'memory', 'total_kb');
    setCard('mem', mu === null ? null : (mu * 100).toFixed(0), '%',
      (mu === null || tot === null) ? 'pressure, not capacity'
        : (mu * tot / 1048576).toFixed(1) + ' / ' + (tot / 1048576).toFixed(1) + ' GiB',
      mu === null);

    /* battery */
    const b = T.batt.value;
    setCard('batt', b === null ? null : (b * 100).toFixed(0), '%',
      T.battStatus ? T.battStatus.toLowerCase() : 'status unknown', b === null);

    const age = T.stamp ? (performance.now() - T.stamp) / 1000 : 0;
    stale.classList.toggle('on', T.stamp > 0 && age > 6);
  }
  refreshDOM();

  function refreshLines(vp) {
    /* One layout read for the container, not one per callout. */
    const rr = root.getBoundingClientRect();
    for (const c of CALLOUTS) {
      const k = cards[c.id];
      const r = k.el.getBoundingClientRect();
      const ok = project(vp, c.anchor, W, H, anchorPx);
      if (!ok) { k.line.setAttribute('d', ''); k.dot.setAttribute('r', '0'); continue; }
      const y0 = r.top - rr.top + r.height / 2;
      const x0 = c.side === 'l' ? (r.right - rr.left) : (r.left - rr.left);
      const xm = c.side === 'l' ? x0 + 14 : x0 - 14;
      k.line.setAttribute('d',
        'M' + x0.toFixed(1) + ' ' + y0.toFixed(1) +
        'L' + xm.toFixed(1) + ' ' + y0.toFixed(1) +
        'L' + anchorPx[0].toFixed(1) + ' ' + anchorPx[1].toFixed(1));
      k.dot.setAttribute('r', '2.5');
      k.dot.setAttribute('cx', anchorPx[0].toFixed(1));
      k.dot.setAttribute('cy', anchorPx[1].toFixed(1));
    }
  }

  /* ---- draw --------------------------------------------------------------- */
  let tSec = 0;
  function drawSurfaceMesh(prog, mesh, model) {
    bindSurface(gl, prog, mesh);
    attribs(prog, SURF_ATTRS);
    gl.uniformMatrix4fv(prog.u.uModel, false, model);
    gl.drawElements(gl.TRIANGLES, mesh.count, gl.UNSIGNED_SHORT, 0);
  }

  function draw() {
    const q = QUALITY[qi];
    const vp = cam.matrices(canvas.width / Math.max(canvas.height, 1));
    gl.viewport(0, 0, canvas.width, canvas.height);
    gl.disable(gl.BLEND);
    gl.enable(gl.DEPTH_TEST);
    gl.depthMask(true);
    gl.clearColor(0.043, 0.059, 0.078, 1);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);

    /* background */
    gl.disable(gl.DEPTH_TEST);
    gl.useProgram(P.bg.p);
    gl.bindBuffer(gl.ARRAY_BUFFER, quadBuf);
    attribs(P.bg, [['aPos', 2, 2, 0]]);
    gl.uniform2fv(P.bg.u.uRes, U.res);
    gl.uniform1f(P.bg.u.uTime, tSec);
    gl.drawArrays(gl.TRIANGLES, 0, 3);
    gl.enable(gl.DEPTH_TEST);

    /* opaque chassis, keys, internals, lid */
    gl.enable(gl.CULL_FACE);
    gl.cullFace(gl.BACK);
    gl.useProgram(P.surf.p);
    gl.uniformMatrix4fv(P.surf.u.uVP, false, vp);
    telem(P.surf);
    drawSurfaceMesh(P.surf, meshBase, MODEL_ID);
    drawSurfaceMesh(P.surf, meshLid, MODEL_LID);

    /* panel */
    if (q.screen) {
      gl.useProgram(P.scr.p);
      gl.bindBuffer(gl.ARRAY_BUFFER, screenBuf.b);
      attribs(P.scr, [['aPos', 3, 8, 0], ['aNor', 3, 8, 3], ['aUV', 2, 8, 6]]);
      gl.uniformMatrix4fv(P.scr.u.uVP, false, vp);
      gl.uniformMatrix4fv(P.scr.u.uModel, false, MODEL_LID);
      gl.uniform1f(P.scr.u.uTime, tSec);
      gl.uniform3fv(P.scr.u.uCamPos, cam.eye);
      gl.activeTexture(gl.TEXTURE0);
      gl.bindTexture(gl.TEXTURE_2D, tex);
      gl.uniform1i(P.scr.u.uTex, 0);
      gl.disable(gl.CULL_FACE);
      gl.drawArrays(gl.TRIANGLES, 0, screenBuf.count);
      gl.enable(gl.CULL_FACE);
    }

    /* everything from here is premultiplied-alpha and depth-read-only */
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA);
    gl.depthMask(false);

    if (q.grid) {
      gl.disable(gl.CULL_FACE);
      gl.useProgram(P.grid.p);
      gl.bindBuffer(gl.ARRAY_BUFFER, gridBuf);
      attribs(P.grid, [['aPos', 3, 3, 0]]);
      gl.uniformMatrix4fv(P.grid.u.uVP, false, vp);
      telem(P.grid);
      gl.drawArrays(gl.TRIANGLES, 0, 6);
      gl.enable(gl.CULL_FACE);
    }

    /* glass deck, over the internals */
    gl.useProgram(P.deck.p);
    gl.uniformMatrix4fv(P.deck.u.uVP, false, vp);
    telem(P.deck);
    drawSurfaceMesh(P.deck, meshDeck, MODEL_ID);

    /* exhaust plume - ambient, keyed to temperature, never an RPM */
    if (seedBuf.n && U.pkg[1] > 0.5) {
      gl.disable(gl.CULL_FACE);
      gl.useProgram(P.part.p);
      gl.bindBuffer(gl.ARRAY_BUFFER, seedBuf.b);
      attribs(P.part, [['aSeed', 4, 4, 0]]);
      gl.uniformMatrix4fv(P.part.u.uVP, false, vp);
      gl.uniform1f(P.part.u.uTime, tSec);
      gl.uniform4fv(P.part.u.uFlow, U.flow);
      gl.uniform3fv(P.part.u.uVent, U.vent);
      gl.drawArrays(gl.POINTS, 0, seedBuf.n);
      gl.enable(gl.CULL_FACE);
    }

    if (q.vig) {
      gl.disable(gl.DEPTH_TEST);
      gl.useProgram(P.over.p);
      gl.bindBuffer(gl.ARRAY_BUFFER, quadBuf);
      attribs(P.over, [['aPos', 2, 2, 0]]);
      gl.uniform2fv(P.over.u.uRes, U.res);
      gl.uniform1f(P.over.u.uTime, tSec);
      gl.drawArrays(gl.TRIANGLES, 0, 3);
      gl.enable(gl.DEPTH_TEST);
    }
    gl.depthMask(true);
    gl.disable(gl.BLEND);
  }

  /* ---- loop --------------------------------------------------------------- */
  let raf = 0, last = 0, acc = 0, domAcc = 0, texAcc = 0, running = false;
  let frames = 0, frameMs = 0, lastFrameMs = 0;
  const minStep = 1 / targetFps - 0.0015;

  function frame(now) {
    raf = requestAnimationFrame(frame);
    const t = now / 1000;
    let dt = last ? t - last : 1 / 60;
    last = t;
    if (dt > 0.5) dt = 0.5;          /* returned from a hidden tab */
    acc += dt;
    if (acc < minStep) return;
    const step = acc; acc = 0;
    tSec = t;

    const t0 = performance.now();
    try {
      packUniforms(step);
      cam.step(step, !pointers.size);
      draw();
      refreshLines(cam.vp);

      domAcc += step;
      if (domAcc >= 0.2) { domAcc = 0; refreshDOM(); }
      texAcc += step;
      if (texAcc >= 0.25 && QUALITY[qi].screen) {
        texAcc = 0;
        paintScreen(scrCtx, T);
        gl.bindTexture(gl.TEXTURE_2D, tex);
        gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, scrCanvas);
      }
    } catch (e) {
      /* A frame must never take the page down. Report once, keep drawing. */
      if (!frame.warned) { frame.warned = true; console.error('viz3d frame:', e); }
    }
    lastFrameMs = performance.now() - t0;
    frameMs += lastFrameMs; frames++;
  }

  function start() {
    if (running || doc.hidden) return;
    running = true; last = 0; acc = 0;
    raf = requestAnimationFrame(frame);
  }
  function stop() {
    running = false;
    if (raf) cancelAnimationFrame(raf);
    raf = 0;
  }
  const onVis = () => { if (doc.hidden) stop(); else start(); };
  doc.addEventListener('visibilitychange', onVis);

  const onLost = (e) => { e.preventDefault(); stop(); };
  const onRestored = () => { console.warn('viz3d: context restored; remount to recover'); };
  canvas.addEventListener('webglcontextlost', onLost);
  canvas.addEventListener('webglcontextrestored', onRestored);

  start();
  /* Guarantee one painted frame even if the caller never becomes visible or
   * the harness screenshots immediately. */
  packUniforms(0); cam.step(0, false); draw(); refreshLines(cam.vp);

  /* ---- handle ------------------------------------------------------------- */
  return {
    ok: true,
    version: VERSION,
    update(state) {
      try { ingest(T, state); refreshDOM(); } catch (e) { console.error('viz3d update:', e); }
      return this;
    },
    setQuality(n) {
      const v = clamp((n | 0), 0, 3);
      if (v === qi) return;
      qi = v;
      setSeeds(QUALITY[qi].parts);
      resize();
    },
    getQuality() { return qi; },
    /* Draw one frame synchronously. The loop uses the same path; this is for
     * callers that pause the loop and repaint on demand, and for benchmarks. */
    renderNow(dt) {
      const step = typeof dt === 'number' ? dt : 1 / targetFps;
      const t0 = performance.now();
      packUniforms(step);
      cam.step(step, false);
      tSec += step;
      draw();
      refreshLines(cam.vp);
      lastFrameMs = performance.now() - t0;
      frameMs += lastFrameMs; frames++;
      return lastFrameMs;
    },
    /* Measured cost of the work this module does per frame, in ms. */
    stats() {
      return { frames, avgFrameMs: frames ? frameMs / frames : 0,
               lastFrameMs, fpsCap: targetFps, quality: qi,
               verts: meshBase.verts + meshLid.verts + meshDeck.verts,
               tris: (meshBase.count + meshLid.count + meshDeck.count) / 3 };
    },
    resetStats() { frames = 0; frameMs = 0; },
    camera: cam,
    canvas,
    destroy() {
      window.removeEventListener('cortex:density', onDensity);
      stop();
      doc.removeEventListener('visibilitychange', onVis);
      (doc.defaultView || window).removeEventListener('resize', onWinResize);
      if (ro) ro.disconnect();
      canvas.removeEventListener('pointerdown', onDown);
      canvas.removeEventListener('pointermove', onMove);
      canvas.removeEventListener('pointerup', onUp);
      canvas.removeEventListener('pointercancel', onUp);
      canvas.removeEventListener('pointerleave', onLeave);
      canvas.removeEventListener('wheel', onWheel);
      canvas.removeEventListener('webglcontextlost', onLost);
      canvas.removeEventListener('webglcontextrestored', onRestored);
      try {
        for (const m of [meshBase, meshLid, meshDeck]) {
          gl.deleteBuffer(m.vbo); gl.deleteBuffer(m.ibo);
        }
        gl.deleteBuffer(screenBuf.b); gl.deleteBuffer(gridBuf);
        gl.deleteBuffer(quadBuf); gl.deleteBuffer(seedBuf.b);
        gl.deleteTexture(tex);
        for (const k in P) gl.deleteProgram(P[k].p);
        const lose = gl.getExtension('WEBGL_lose_context');
        if (lose) lose.loseContext();
      } catch (_) { /* teardown must not throw */ }
      root.remove();
    },
  };
}

/* The name the module header documents; mount() is the one the app calls. */
export const createViz3D = (el, opts) => mount(el, opts);

export default { mount, createViz3D, VERSION, rampTemp, rampTempCSS };
