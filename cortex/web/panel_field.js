/* panel_field - 3D FIELD panel for the FPMS app.
 *
 * An RViz/Foxglove-style world view: live LiDAR, the rover, the arena, and
 * objects the operator places by hand - trees, obstacles, zones, posts - so a
 * scan can be read against what is actually out there.
 *
 * RAW WEBGL 1. No three.js, no CDN, no build step - this machine goes to
 * venues with no network, so a runtime fetch of a library would simply never
 * resolve. Same constraint the rest of this app is built under.
 *
 * IT DOES NOT RUN AN ANIMATION LOOP.
 * ----------------------------------
 * This is a 15 W part with no fan control that was measured throttling at
 * 88 C earlier today. A permanent requestAnimationFrame loop is exactly the
 * kind of idle cost that caused it, so the renderer is DIRTY-DRIVEN: it draws
 * on camera movement, on a scene edit, on resize, and on a new scan capped at
 * 10 Hz. A still scene with a dead rover costs zero frames per second.
 *
 * WORLD FRAME - the arena, millimetres:  +X right, +Y forward, +Z up.
 * Heading 90 deg = +Y. That is the frame ~/run-live publishes in, so a scene
 * built here lines up with the View Planner without a second convention.
 *
 * mount(root, api) -> { update(state), destroy() }
 */
const PANEL = 'field';

/* ------------------------------------------------------------------ css --- */
const CSS = `
.ffld{position:relative;height:min(78vh,760px);border-radius:10px;overflow:hidden;
  border:1px solid var(--line,#232838);background:#05070d}
.ffld canvas{position:absolute;inset:0;width:100%;height:100%;display:block;cursor:crosshair}
.ffld .f3-bar{position:absolute;left:10px;top:10px;display:flex;gap:6px;flex-wrap:wrap;
  align-items:center;z-index:2}
.ffld .f3-bar2{position:absolute;left:10px;bottom:10px;display:flex;gap:6px;flex-wrap:wrap;
  align-items:center;z-index:2;max-width:calc(100% - 20px)}
.ffld button{font:500 11.5px/1.3 system-ui;padding:6px 10px;border-radius:7px;cursor:pointer;
  background:rgba(16,20,30,.88);color:var(--ink,#e6e9f0);border:1px solid var(--line,#232838);
  backdrop-filter:blur(3px)}
.ffld button:hover{border-color:var(--acc,#60a5fa)}
.ffld button.on{background:rgba(96,165,250,.22);border-color:var(--acc,#60a5fa);
  color:#cfe4ff}
.ffld button.danger{color:var(--bad,#f87171);border-color:rgba(248,113,113,.4)}
.ffld .f3-hud{position:absolute;right:10px;top:10px;z-index:2;text-align:right;
  font:400 11px/1.6 ui-monospace,monospace;color:var(--dim,#8b93a7);
  background:rgba(8,11,18,.72);border:1px solid var(--line,#232838);
  border-radius:8px;padding:7px 10px;pointer-events:none}
.ffld .f3-hud b{color:var(--ink,#e6e9f0);font-weight:600}
.ffld .f3-hint{position:absolute;right:10px;bottom:10px;z-index:2;max-width:44%;
  font:400 10.5px/1.5 system-ui;color:var(--dim,#8b93a7);text-align:right;
  pointer-events:none;text-shadow:0 1px 3px #000}
.ffld .f3-tag{font:500 10px/1.6 system-ui;padding:2px 8px;border-radius:999px;
  border:1px solid var(--line,#232838);color:var(--dim,#8b93a7);
  background:rgba(16,20,30,.88)}
.ffld .f3-tag.ok{color:var(--ok,#4ade80);border-color:rgba(74,222,128,.4)}
.ffld .f3-tag.bad{color:var(--bad,#f87171);border-color:rgba(248,113,113,.4)}
.ffld .f3-err{position:absolute;inset:0;display:grid;place-items:center;padding:20px;
  text-align:center;font:500 12px/1.6 system-ui;color:var(--warn,#fbbf24);z-index:3}
`;

/* ------------------------------------------------------------- mat4 ------ */
/* Column-major, the layout WebGL wants. Written out rather than pulled from a
 * library for the same reason as everything else here: no network at a venue. */
const M4 = {
  ident: () => new Float32Array([1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1]),
  mul(a, b) {
    const o = new Float32Array(16);
    for (let c = 0; c < 4; c++) for (let r = 0; r < 4; r++) {
      let s = 0;
      for (let k = 0; k < 4; k++) s += a[k * 4 + r] * b[c * 4 + k];
      o[c * 4 + r] = s;
    }
    return o;
  },
  persp(fovy, aspect, near, far) {
    const f = 1 / Math.tan(fovy / 2), nf = 1 / (near - far);
    return new Float32Array([
      f / aspect,0,0,0, 0,f,0,0, 0,0,(far + near) * nf,-1, 0,0,2 * far * near * nf,0]);
  },
  lookAt(eye, ctr, up) {
    const z = norm(sub(eye, ctr)), x = norm(cross(up, z)), y = cross(z, x);
    return new Float32Array([
      x[0],y[0],z[0],0, x[1],y[1],z[1],0, x[2],y[2],z[2],0,
      -dot(x,eye), -dot(y,eye), -dot(z,eye), 1]);
  },
  trs(tx, ty, tz, rz, sx, sy, sz) {
    const c = Math.cos(rz), s = Math.sin(rz);
    return new Float32Array([
      c*sx, s*sx, 0, 0,  -s*sy, c*sy, 0, 0,  0,0,sz,0,  tx,ty,tz,1]);
  },
  invert(m) {
    const i = new Float32Array(16), a = m;
    const b00=a[0]*a[5]-a[1]*a[4], b01=a[0]*a[6]-a[2]*a[4], b02=a[0]*a[7]-a[3]*a[4],
          b03=a[1]*a[6]-a[2]*a[5], b04=a[1]*a[7]-a[3]*a[5], b05=a[2]*a[7]-a[3]*a[6],
          b06=a[8]*a[13]-a[9]*a[12], b07=a[8]*a[14]-a[10]*a[12], b08=a[8]*a[15]-a[11]*a[12],
          b09=a[9]*a[14]-a[10]*a[13], b10=a[9]*a[15]-a[11]*a[13], b11=a[10]*a[15]-a[11]*a[14];
    let d = b00*b11-b01*b10+b02*b09+b03*b08-b04*b07+b05*b06;
    if (!d) return null;
    d = 1 / d;
    i[0]=(a[5]*b11-a[6]*b10+a[7]*b09)*d;  i[1]=(a[2]*b10-a[1]*b11-a[3]*b09)*d;
    i[2]=(a[13]*b05-a[14]*b04+a[15]*b03)*d; i[3]=(a[10]*b04-a[9]*b05-a[11]*b03)*d;
    i[4]=(a[6]*b08-a[4]*b11-a[7]*b07)*d;  i[5]=(a[0]*b11-a[2]*b08+a[3]*b07)*d;
    i[6]=(a[14]*b02-a[12]*b05-a[15]*b01)*d; i[7]=(a[8]*b05-a[10]*b02+a[11]*b01)*d;
    i[8]=(a[4]*b10-a[5]*b08+a[7]*b06)*d;  i[9]=(a[1]*b08-a[0]*b10-a[3]*b06)*d;
    i[10]=(a[12]*b04-a[13]*b02+a[15]*b00)*d; i[11]=(a[9]*b02-a[8]*b04-a[11]*b00)*d;
    i[12]=(a[5]*b07-a[4]*b09-a[6]*b06)*d; i[13]=(a[0]*b09-a[1]*b07+a[2]*b06)*d;
    i[14]=(a[13]*b01-a[12]*b03-a[14]*b00)*d; i[15]=(a[8]*b03-a[9]*b01+a[10]*b00)*d;
    return i;
  },
};
const sub=(a,b)=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]];
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const norm=(a)=>{const l=Math.hypot(a[0],a[1],a[2])||1;return [a[0]/l,a[1]/l,a[2]/l];};

/* ---------------------------------------------------------- geometry ----- */
/* All builders return {pos:Float32Array, nrm:Float32Array, n:count} in a unit
 * shape centred on the origin, scaled per-instance by the model matrix. */
function boxGeo() {
  const p = [], n = [];
  const f = [
    [[ .5,-.5,-.5],[ .5, .5,-.5],[ .5, .5, .5],[ .5,-.5, .5],[1,0,0]],
    [[-.5,-.5,-.5],[-.5,-.5, .5],[-.5, .5, .5],[-.5, .5,-.5],[-1,0,0]],
    [[-.5, .5,-.5],[-.5, .5, .5],[ .5, .5, .5],[ .5, .5,-.5],[0,1,0]],
    [[-.5,-.5,-.5],[ .5,-.5,-.5],[ .5,-.5, .5],[-.5,-.5, .5],[0,-1,0]],
    [[-.5,-.5, .5],[ .5,-.5, .5],[ .5, .5, .5],[-.5, .5, .5],[0,0,1]],
    [[-.5,-.5,-.5],[-.5, .5,-.5],[ .5, .5,-.5],[ .5,-.5,-.5],[0,0,-1]],
  ];
  for (const [a, b, c, d, nn] of f) {
    for (const v of [a, b, c, a, c, d]) { p.push(...v); n.push(...nn); }
  }
  return { pos: new Float32Array(p), nrm: new Float32Array(n), n: p.length / 3 };
}
function cylGeo(seg = 16, taper = 1) {
  const p = [], n = [];
  for (let i = 0; i < seg; i++) {
    const a0 = i / seg * Math.PI * 2, a1 = (i + 1) / seg * Math.PI * 2;
    const c0 = Math.cos(a0), s0 = Math.sin(a0), c1 = Math.cos(a1), s1 = Math.sin(a1);
    const b0 = [c0 * .5, s0 * .5, -.5], b1 = [c1 * .5, s1 * .5, -.5];
    const t0 = [c0 * .5 * taper, s0 * .5 * taper, .5], t1 = [c1 * .5 * taper, s1 * .5 * taper, .5];
    for (const v of [b0, b1, t1, b0, t1, t0]) p.push(...v);
    for (let k = 0; k < 6; k++) n.push(...norm([(c0 + c1) / 2, (s0 + s1) / 2, taper < 1 ? .5 : 0]));
    // caps
    for (const v of [[0,0,.5], t0, t1]) p.push(...v);
    for (let k = 0; k < 3; k++) n.push(0, 0, 1);
    for (const v of [[0,0,-.5], b1, b0]) p.push(...v);
    for (let k = 0; k < 3; k++) n.push(0, 0, -1);
  }
  return { pos: new Float32Array(p), nrm: new Float32Array(n), n: p.length / 3 };
}
function planeGeo() {
  const p = [-.5,-.5,0,  .5,-.5,0,  .5,.5,0,  -.5,-.5,0,  .5,.5,0,  -.5,.5,0];
  const n = []; for (let i = 0; i < 6; i++) n.push(0, 0, 1);
  return { pos: new Float32Array(p), nrm: new Float32Array(n), n: 6 };
}

/* ---------------------------------------------------------- shaders ------ */
const VS_MESH = `
attribute vec3 aPos; attribute vec3 aNrm;
uniform mat4 uMVP, uModel;
varying vec3 vN;
void main(){ vN = mat3(uModel) * aNrm; gl_Position = uMVP * vec4(aPos,1.0); }`;
const FS_MESH = `
precision mediump float;
uniform vec4 uColor; varying vec3 vN;
void main(){
  vec3 L = normalize(vec3(0.35,0.5,0.9));
  float d = max(dot(normalize(vN), L), 0.0);
  /* wrap term so unlit faces read as shape rather than black */
  float lit = 0.42 + 0.58 * d;
  gl_FragColor = vec4(uColor.rgb * lit, uColor.a);
}`;
const VS_FLAT = `
attribute vec3 aPos;
uniform mat4 uMVP; uniform float uSize;
void main(){ gl_Position = uMVP * vec4(aPos,1.0); gl_PointSize = uSize; }`;
const FS_FLAT = `
precision mediump float; uniform vec4 uColor;
void main(){ gl_FragColor = uColor; }`;

/* ------------------------------------------------------------- helpers --- */
function h(tag, attrs = {}, kids = []) {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (k === 'text') e.textContent = v;
    else if (k === 'class') e.className = v;
    else e.setAttribute(k, v);
  }
  for (const c of [].concat(kids)) if (c) e.append(c);
  return e;
}
const RGBA = (hex, a = 1) => {
  const n = parseInt(hex.slice(1), 16);
  return [((n >> 16) & 255) / 255, ((n >> 8) & 255) / 255, (n & 255) / 255, a];
};
const KIND_COLOR = { tree: '#2f9e5e', obstacle: '#c2603f', zone: '#3f6fc2', post: '#9b7bd4' };

/* =========================================================== the panel === */
export function mount(root, api = {}) {
  const style = h('style', { text: CSS });
  const wrap = h('div', { class: 'ffld' });
  const cv = h('canvas');
  const bar = h('div', { class: 'f3-bar' });
  const bar2 = h('div', { class: 'f3-bar2' });
  const hud = h('div', { class: 'f3-hud' });
  const hint = h('div', { class: 'f3-hint', text:
    'drag orbit · wheel zoom · shift-drag pan · click ground to place · click object to select' });
  wrap.append(cv, bar, bar2, hud, hint);
  root.replaceChildren(style, wrap);

  /* ---- state ---- */
  /* Defaults only - the backend sends the real values, taken verbatim from
   * FPMSM2PERFECT/fpms_rover2/geometry.py. Kept in sync by name, not by
   * re-measuring: that file's own comment warns that every failure of the
   * 2026-09-02 session traced to a zone constant that had drifted. */
  let ARENA = { w: 1000, h: 1200,
                home: { x: 842.5, y: 157.5, heading_deg: 90 },
                // M1 was 412.5 here long after geometry.py moved it to
                // 542.5 - this fallback drew it 130 mm wrong. M3 added.
                // y 1357.5 -> 1157.5: measured row is 1157.6; the
                // +LIDAR_TO_FRONT term does not belong in the sum.
                zones: { M3: { x: 242.5, y: 1157.5 },
                         M1: { x: 542.5, y: 1157.5 },
                         M2: { x: 842.5, y: 1157.5 } },
                zone_radius: 131, edge_keep: 150,
                obj_bounds: { x_min: -100, x_max: 1100, y_min: -100, y_max: 1700 } };
  let BODY = { front: 200, back: -120, half_width: 130, length: 320, width: 260,
               pose_is_scanner: true };
  let KINDS = {};
  let objects = [];            // {id,kind,x,y,rot,w,d,radius,height}
  let selected = null;
  let placing = 'tree';
  /* `pending` is a FRAME-SCHEDULED flag, not a needs-redraw flag. It starts
   * false: an earlier version started it true, which made invalidate()
   * return on its very first call and so no frame was ever scheduled -
   * the canvas stayed black forever with no error anywhere. */
  let pending = false, disposed = false, saveTimer = null;

  const cam = { az: -Math.PI / 2, el: 0.62, dist: 3600, tx: 500, ty: 700 };
  let scan = null, scanAt = 0, lastDraw = 0;
  let pose = { x: null, y: null, h: null };

  /* ---- webgl ---- */
  const gl = cv.getContext('webgl', { antialias: true, alpha: false,
                                      powerPreference: 'low-power' })
          || cv.getContext('experimental-webgl');
  if (!gl) {
    wrap.append(h('div', { class: 'f3-err', text:
      'WebGL is not available in this window, so the 3D field cannot draw. '
      + 'The 2D LiDAR plot in the Rover panel does not need it.' }));
    return { update() {}, destroy() {} };
  }

  function prog(vs, fs) {
    const c = (t, s) => { const x = gl.createShader(t); gl.shaderSource(x, s);
      gl.compileShader(x);
      if (!gl.getShaderParameter(x, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(x));
      return x; };
    const p = gl.createProgram();
    gl.attachShader(p, c(gl.VERTEX_SHADER, vs));
    gl.attachShader(p, c(gl.FRAGMENT_SHADER, fs));
    gl.linkProgram(p);
    if (!gl.getProgramParameter(p, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(p));
    return p;
  }
  let pMesh, pFlat;
  try { pMesh = prog(VS_MESH, FS_MESH); pFlat = prog(VS_FLAT, FS_FLAT); }
  catch (e) {
    wrap.append(h('div', { class: 'f3-err', text: 'shader failed: ' + e.message }));
    return { update() {}, destroy() {} };
  }
  const uM = {
    mvp: gl.getUniformLocation(pMesh, 'uMVP'), model: gl.getUniformLocation(pMesh, 'uModel'),
    col: gl.getUniformLocation(pMesh, 'uColor'),
    aPos: gl.getAttribLocation(pMesh, 'aPos'), aNrm: gl.getAttribLocation(pMesh, 'aNrm'),
  };
  const uF = {
    mvp: gl.getUniformLocation(pFlat, 'uMVP'), col: gl.getUniformLocation(pFlat, 'uColor'),
    size: gl.getUniformLocation(pFlat, 'uSize'), aPos: gl.getAttribLocation(pFlat, 'aPos'),
  };

  function upload(geo) {
    const b = { pos: gl.createBuffer(), nrm: gl.createBuffer(), n: geo.n };
    gl.bindBuffer(gl.ARRAY_BUFFER, b.pos); gl.bufferData(gl.ARRAY_BUFFER, geo.pos, gl.STATIC_DRAW);
    gl.bindBuffer(gl.ARRAY_BUFFER, b.nrm); gl.bufferData(gl.ARRAY_BUFFER, geo.nrm, gl.STATIC_DRAW);
    return b;
  }
  const GEO = { box: upload(boxGeo()), cyl: upload(cylGeo(16, 1)),
                cone: upload(cylGeo(16, 0.04)), plane: upload(planeGeo()) };
  const dynBuf = gl.createBuffer();      // reused for grid lines and scan points

  /* ---- camera / matrices ---- */
  function viewProj() {
    const w = cv.width, ht = cv.height;
    const ce = Math.cos(cam.el), se = Math.sin(cam.el);
    const eye = [cam.tx + cam.dist * ce * Math.cos(cam.az),
                 cam.ty + cam.dist * ce * Math.sin(cam.az),
                 cam.dist * se + 120];
    const ctr = [cam.tx, cam.ty, 0];
    const P = M4.persp(50 * Math.PI / 180, w / Math.max(1, ht), 20, 40000);
    const V = M4.lookAt(eye, ctr, [0, 0, 1]);
    return { vp: M4.mul(P, V), eye };
  }

  function drawMesh(buf, model, color, vp) {
    gl.useProgram(pMesh);
    gl.uniformMatrix4fv(uM.mvp, false, M4.mul(vp, model));
    gl.uniformMatrix4fv(uM.model, false, model);
    gl.uniform4fv(uM.col, color);
    gl.bindBuffer(gl.ARRAY_BUFFER, buf.pos);
    gl.enableVertexAttribArray(uM.aPos); gl.vertexAttribPointer(uM.aPos, 3, gl.FLOAT, false, 0, 0);
    gl.bindBuffer(gl.ARRAY_BUFFER, buf.nrm);
    gl.enableVertexAttribArray(uM.aNrm); gl.vertexAttribPointer(uM.aNrm, 3, gl.FLOAT, false, 0, 0);
    gl.drawArrays(gl.TRIANGLES, 0, buf.n);
  }
  function drawFlat(arr, mode, color, vp, size) {
    if (!arr.length) return;
    gl.useProgram(pFlat);
    gl.uniformMatrix4fv(uF.mvp, false, vp);
    gl.uniform4fv(uF.col, color);
    gl.uniform1f(uF.size, size || 1);
    gl.bindBuffer(gl.ARRAY_BUFFER, dynBuf);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(arr), gl.DYNAMIC_DRAW);
    gl.enableVertexAttribArray(uF.aPos); gl.vertexAttribPointer(uF.aPos, 3, gl.FLOAT, false, 0, 0);
    /* Enabled attribute arrays are GLOBAL, not per-program. aNrm stays enabled
     * from the mesh pass and would still point at a normals buffer shorter
     * than this one, which some drivers treat as an out-of-range fetch and
     * drop the draw. Turn it off for the flat pass. */
    if (uM.aNrm >= 0 && uM.aNrm !== uF.aPos) gl.disableVertexAttribArray(uM.aNrm);
    gl.drawArrays(mode, 0, arr.length / 3);
  }

  /* ---- LiDAR -> world -------------------------------------------------- */
  /* world = rover_xy + R(heading) * (scanner_offset + scan_point)
   *
   * The offset is not cosmetic: the scanner sits 40 mm forward of the chassis
   * centre, and ignoring it puts every point 40 mm nearer than it is - the
   * same order as this robot's docking tolerance. If the stack turns out to
   * publish the SCANNER position rather than the chassis centre, the toggle
   * in the toolbar sets the offset to zero rather than silently biasing. */
  function scanPoints() {
    if (!scan || !scan.ranges || !scan.ranges.length) return [];
    const haveP = pose.x != null && pose.y != null && pose.h != null;
    const rx = haveP ? pose.x : ARENA.home.x;
    const ry = haveP ? pose.y : ARENA.home.y;
    const hd = (haveP ? pose.h : ARENA.home.heading_deg) * Math.PI / 180;
    const ch = Math.cos(hd), sh = Math.sin(hd);
    /* No offset. geometry.py builds the footprint around the LiDAR at the
     * origin and defines the zone as 1000 mm beyond the TIP (= scanner +
     * LIDAR_TO_FRONT), which is what puts it at y = 1357.5. So the pose the
     * stack publishes IS the scanner position. An earlier version added
     * 40 mm forward on the assumption it was the chassis centre, which
       * NOTE 2026-10-09: the claim that the zone is 1000 mm beyond the
       * TIP is what justified y = 1357.5, and the measurement
       * contradicts it - the markers sit at y 1157.6 = HOME_y + 1000,
       * i.e. 1000 mm from the SCANNER, not the tip. [[TEAM: confirm the
       * rule. The physical placement says from home, to 0.1 mm.]]
     * biased every point by the docking tolerance. */
    const sx = rx, sy = ry;
    const rmin = scan.range_min || 0.12, rmax = scan.range_max || 6.0;
    const out = [];
    const n = scan.ranges.length;                  // never hardcoded
    for (let i = 0; i < n; i++) {
      const d = scan.ranges[i];
      if (d == null || !isFinite(d) || d < rmin || d > rmax) continue;
      const a = scan.angle_min + i * scan.angle_increment;
      const fx = d * 1000 * Math.cos(a), fy = d * 1000 * Math.sin(a);
      out.push(sx + ch * fx - sh * fy, sy + sh * fx + ch * fy, 60);
    }
    return out;
  }

  /* ---- draw ------------------------------------------------------------ */
  function render() {
    const dpr = Math.min(window.devicePixelRatio || 1, 1.5);   // 1.5 cap: fill rate is not free here
    const w = Math.max(1, Math.round(wrap.clientWidth * dpr));
    const ht = Math.max(1, Math.round(wrap.clientHeight * dpr));
    if (cv.width !== w || cv.height !== ht) { cv.width = w; cv.height = ht; }
    gl.viewport(0, 0, cv.width, cv.height);
    gl.enable(gl.DEPTH_TEST);
    gl.enable(gl.BLEND); gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
    gl.clearColor(0.02, 0.028, 0.05, 1);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);

    const { vp } = viewProj();

    /* ground grid, 250 mm, out to 4 m past the arena */
    const g = [], step = 250, x0 = -1000, x1 = ARENA.w + 1000,
          y0 = -1000, y1 = ARENA.h + 1400;
    for (let x = Math.ceil(x0 / step) * step; x <= x1; x += step) g.push(x, y0, 0, x, y1, 0);
    for (let y = Math.ceil(y0 / step) * step; y <= y1; y += step) g.push(x0, y, 0, x1, y, 0);
    drawFlat(g, gl.LINES, RGBA('#1b2333', 1), vp);

    /* The arena, exactly as geometry.py defines it. */
    const A = ARENA;
    const rect = (x0r, y0r, x1r, y1r, z) => [
      x0r,y0r,z, x1r,y0r,z,  x1r,y0r,z, x1r,y1r,z,
      x1r,y1r,z, x0r,y1r,z,  x0r,y1r,z, x0r,y0r,z];

    /* Where an object may plausibly BE - deliberately wider than where the
     * rover may DRIVE, because the zones sit outside the driveable arena. */
    if (A.obj_bounds) {
      const b = A.obj_bounds;
      drawFlat(rect(b.x_min, b.y_min, b.x_max, b.y_max, 1), gl.LINES,
               RGBA('#243044', 1), vp);
    }
    /* driveable arena, 1000 x 1200 */
    drawFlat(rect(0, 0, A.w, A.h, 2), gl.LINES, RGBA('#4a6fa5', 1), vp);
    /* EDGE_KEEP inset: the rover CENTRE may not cross this, so that no part
     * of the body leaves the floor. */
    if (A.edge_keep) {
      const k = A.edge_keep;
      drawFlat(rect(k, k, A.w - k, A.h - k, 2), gl.LINES, RGBA('#37506e', 1), vp);
    }
    /* the zones - circles of ZONE_RADIUS_MM at their real centres */
    for (const [name, z] of Object.entries(A.zones || {})) {
      const ring = [], rr = A.zone_radius || 131;
      for (let i = 0; i <= 40; i++) {
        const t = i / 40 * Math.PI * 2;
        ring.push(z.x + rr * Math.cos(t), z.y + rr * Math.sin(t), 3);
      }
      drawFlat(ring, gl.LINE_STRIP, RGBA(name === 'M2' ? '#c58bff' : '#7a5aa8', 1), vp);
      drawFlat([z.x - 60, z.y, 3, z.x + 60, z.y, 3], gl.LINES, RGBA('#c58bff', 1), vp);
      drawFlat([z.x, z.y - 60, 3, z.x, z.y + 60, 3], gl.LINES, RGBA('#c58bff', 1), vp);
    }
    /* HOME, with its heading (90 deg = +Y) */
    if (A.home) {
      const hh = A.home.heading_deg * Math.PI / 180;
      drawFlat(rect(A.home.x - 70, A.home.y - 70, A.home.x + 70, A.home.y + 70, 3),
               gl.LINES, RGBA('#4ade80', 1), vp);
      drawFlat([A.home.x, A.home.y, 3,
                A.home.x + Math.cos(hh) * 200, A.home.y + Math.sin(hh) * 200, 3],
               gl.LINES, RGBA('#4ade80', 1), vp);
    }

    /* axes at the origin: +X red, +Y green (heading 90 = +Y) */
    drawFlat([0,0,4, 400,0,4], gl.LINES, RGBA('#e0574f', 1), vp);
    drawFlat([0,0,4, 0,400,4], gl.LINES, RGBA('#4ade80', 1), vp);

    /* placed objects */
    for (const o of objects) {
      const sel = selected === o.id;
      const col = RGBA(KIND_COLOR[o.kind] || '#888', o.kind === 'zone' ? 0.34 : 1);
      const rot = (o.rot || 0) * Math.PI / 180;
      if (o.kind === 'zone') {
        drawMesh(GEO.plane, M4.trs(o.x, o.y, 3, rot, o.w || 400, o.d || 400, 1), col, vp);
      } else if (o.kind === 'obstacle') {
        const hgt = o.height || 300;
        drawMesh(GEO.box, M4.trs(o.x, o.y, hgt / 2, rot, o.w || 200, o.d || 200, hgt), col, vp);
      } else if (o.kind === 'post') {
        const hgt = o.height || 600, r = (o.radius || 40) * 2;
        drawMesh(GEO.cyl, M4.trs(o.x, o.y, hgt / 2, rot, r, r, hgt), col, vp);
      } else {                                  /* tree: trunk + canopy */
        const hgt = o.height || 900, r = (o.radius || 150) * 2;
        const trunkH = hgt * 0.42, tr = Math.max(40, r * 0.22);
        drawMesh(GEO.cyl, M4.trs(o.x, o.y, trunkH / 2, rot, tr, tr, trunkH),
                 RGBA('#6b4a2f', 1), vp);
        drawMesh(GEO.cone, M4.trs(o.x, o.y, trunkH + (hgt - trunkH) / 2, rot,
                                  r, r, hgt - trunkH), col, vp);
      }
      if (sel) {                                 /* selection ring on the ground */
        const ring = [], rr = Math.max(o.w || 0, o.d || 0, (o.radius || 0) * 2, 160) * 0.75 + 90;
        for (let i = 0; i <= 32; i++) {
          const t = i / 32 * Math.PI * 2;
          ring.push(o.x + rr * Math.cos(t), o.y + rr * Math.sin(t), 6);
        }
        drawFlat(ring, gl.LINE_STRIP, RGBA('#ffd166', 1), vp);
      }
    }

    /* the rover, drawn as the real chassis - 320 x 260, nose forward */
    const haveP = pose.x != null && pose.y != null && pose.h != null;
    const rx = haveP ? pose.x : ARENA.home.x, ry = haveP ? pose.y : ARENA.home.y;
    const hd = ((haveP ? pose.h : ARENA.home.heading_deg)) * Math.PI / 180;
    /* The chassis is drawn AROUND the scanner: it spans back..front in x, so
     * its centre sits (front+back)/2 = 40 mm ahead of the pose. That is a
     * drawing offset for the body only - the scan points get none. */
    const cx = rx + Math.cos(hd) * ((BODY.front + BODY.back) / 2);
    const cy = ry + Math.sin(hd) * ((BODY.front + BODY.back) / 2);
    drawMesh(GEO.box, M4.trs(cx, cy, 55, hd, BODY.length, BODY.width, 110),
             RGBA(haveP ? '#4ade80' : '#4a5568', haveP ? 1 : 0.55), vp);
    /* nose marker so heading is unambiguous */
    drawMesh(GEO.box,
             M4.trs(rx + Math.cos(hd) * (BODY.front + 30), ry + Math.sin(hd) * (BODY.front + 30),
                    55, hd, 60, 60, 60),
             RGBA('#ffd166', 1), vp);

    /* the scan */
    const pts = scanPoints();
    if (pts.length) drawFlat(pts, gl.POINTS, RGBA('#62a8ff', 1), vp, 3 * dpr);

    lastDraw = performance.now();
    hud.innerHTML =
      '<b>' + objects.length + '</b> objects &nbsp; <b>'
      + (pts.length / 3 | 0) + '</b> scan pts<br>'
      + (haveP ? ('pose <b>' + rx.toFixed(0) + ', ' + ry.toFixed(0) + '</b> mm  '
                  + (pose.h).toFixed(0) + '&deg;')
               : 'pose unknown &mdash; rover drawn at HOME')
      + '<br>cam ' + (cam.dist / 1000).toFixed(2) + ' m';
  }

  /* Dirty-driven: one frame is scheduled only when something changed. */
  function invalidate() {
    if (pending || disposed) return;
    pending = true;
    requestAnimationFrame(() => { pending = false; if (!disposed) render(); });
  }

  /* ---- picking: screen ray -> ground plane (z = 0) ---------------------- */
  function pickGround(ev) {
    const r = cv.getBoundingClientRect();
    const nx = ((ev.clientX - r.left) / r.width) * 2 - 1;
    const ny = 1 - ((ev.clientY - r.top) / r.height) * 2;
    const { vp, eye } = viewProj();
    const inv = M4.invert(vp);
    if (!inv) return null;
    const un = (x, y, z) => {
      const o = [
        inv[0]*x+inv[4]*y+inv[8]*z+inv[12], inv[1]*x+inv[5]*y+inv[9]*z+inv[13],
        inv[2]*x+inv[6]*y+inv[10]*z+inv[14], inv[3]*x+inv[7]*y+inv[11]*z+inv[15]];
      return [o[0]/o[3], o[1]/o[3], o[2]/o[3]];
    };
    const p1 = un(nx, ny, 1);
    const dir = norm(sub(p1, eye));
    if (Math.abs(dir[2]) < 1e-6) return null;
    const t = -eye[2] / dir[2];
    if (t < 0) return null;                       // plane is behind the camera
    return { x: eye[0] + dir[0] * t, y: eye[1] + dir[1] * t };
  }
  function pickObject(p) {
    let best = null, bd = 1e9;
    for (const o of objects) {
      const r = Math.max(o.w || 0, o.d || 0, (o.radius || 0) * 2, 160) * 0.6 + 60;
      const d = Math.hypot(o.x - p.x, o.y - p.y);
      if (d < r && d < bd) { bd = d; best = o; }
    }
    return best;
  }

  /* ---- input ----------------------------------------------------------- */
  let drag = null;
  cv.addEventListener('pointerdown', (ev) => {
    cv.setPointerCapture(ev.pointerId);
    drag = { x: ev.clientX, y: ev.clientY, moved: false,
             pan: ev.shiftKey || ev.button === 1 || ev.button === 2,
             obj: null };
    if (!drag.pan && ev.button === 0) {
      const g = pickGround(ev);
      if (g) { const o = pickObject(g); if (o) { drag.obj = o; selected = o.id; syncBar(); invalidate(); } }
    }
  });
  cv.addEventListener('pointermove', (ev) => {
    if (!drag) return;
    const dx = ev.clientX - drag.x, dy = ev.clientY - drag.y;
    if (Math.abs(dx) + Math.abs(dy) > 3) drag.moved = true;
    drag.x = ev.clientX; drag.y = ev.clientY;
    if (drag.obj) {
      const g = pickGround(ev);
      if (g) { drag.obj.x = Math.round(g.x); drag.obj.y = Math.round(g.y); queueSave(); }
    } else if (drag.pan) {
      const s = cam.dist / 900;
      const ca = Math.cos(cam.az), sa = Math.sin(cam.az);
      cam.tx -= (-sa * dx + -ca * dy * 0.6) * s;
      cam.ty -= (ca * dx + -sa * dy * 0.6) * s;
    } else {
      cam.az -= dx * 0.008;
      cam.el = Math.max(0.06, Math.min(1.5, cam.el + dy * 0.006));
    }
    invalidate();
  });
  cv.addEventListener('pointerup', (ev) => {
    const wasDrag = drag;
    drag = null;
    if (!wasDrag || wasDrag.moved || wasDrag.pan) return;
    if (wasDrag.obj) return;                       // selected, not placing
    const g = pickGround(ev);
    if (!g) return;
    if (placing === 'select') { selected = null; syncBar(); invalidate(); return; }
    addObject(placing, g.x, g.y);
  });
  cv.addEventListener('contextmenu', (e) => e.preventDefault());
  cv.addEventListener('wheel', (ev) => {
    ev.preventDefault();
    cam.dist = Math.max(400, Math.min(20000, cam.dist * (ev.deltaY > 0 ? 1.12 : 0.89)));
    invalidate();
  }, { passive: false });

  /* ---- scene ops ------------------------------------------------------- */
  function addObject(kind, x, y) {
    const spec = (KINDS[kind] && KINDS[kind].default) || {};
    const o = Object.assign({ id: 'o' + Date.now().toString(36) + Math.random().toString(36).slice(2, 6),
                              kind, x: Math.round(x), y: Math.round(y), rot: 0 }, spec);
    objects.push(o);
    selected = o.id;
    syncBar(); queueSave(); invalidate();
  }
  function deleteSelected() {
    if (!selected) return;
    objects = objects.filter((o) => o.id !== selected);
    selected = null; syncBar(); queueSave(); invalidate();
  }
  function rotateSelected(d) {
    const o = objects.find((x) => x.id === selected);
    if (!o) return;
    o.rot = ((o.rot || 0) + d + 360) % 360;
    queueSave(); invalidate();
  }
  function sizeSelected(f) {
    const o = objects.find((x) => x.id === selected);
    if (!o) return;
    for (const k of ['w', 'd', 'radius', 'height']) {
      if (o[k]) o[k] = Math.max(20, Math.round(o[k] * f));
    }
    queueSave(); invalidate();
  }

  /* Debounced: dragging an object must not POST on every pointermove. */
  function queueSave() {
    clearTimeout(saveTimer);
    saveTimer = setTimeout(save, 600);
  }
  async function save() {
    if (!api.call) return;
    try {
      const r = await api.call(PANEL, 'save', { objects });
      status('saved ' + r.count + ' objects', 'ok');
    } catch (e) { status('save failed: ' + e.message, 'bad'); }
  }

  /* ---- toolbar --------------------------------------------------------- */
  const statusTag = h('span', { class: 'f3-tag', text: '' });
  function status(t, cls) {
    statusTag.textContent = t;
    statusTag.className = 'f3-tag' + (cls ? ' ' + cls : '');
    clearTimeout(status._t);
    status._t = setTimeout(() => { statusTag.textContent = ''; statusTag.className = 'f3-tag'; }, 3500);
  }
  const kindBtns = {};
  function syncBar() {
    for (const [k, b] of Object.entries(kindBtns)) b.className = (placing === k) ? 'on' : '';
    const has = !!objects.find((o) => o.id === selected);
    for (const b of bar2.querySelectorAll('button[data-needs-sel]')) b.disabled = !has;
  }
  function buildBar() {
    bar.replaceChildren();
    const mk = (id, label) => {
      const b = h('button', { text: label });
      b.onclick = () => { placing = id; selected = (id === 'select') ? selected : null; syncBar(); invalidate(); };
      kindBtns[id] = b; bar.append(b); return b;
    };
    mk('select', 'Select');
    for (const k of Object.keys(KINDS)) mk(k, '+ ' + (KINDS[k].label || k));
    syncBar();

    bar2.replaceChildren();
    const add = (label, fn, needSel, cls) => {
      const b = h('button', { text: label });
      if (needSel) b.setAttribute('data-needs-sel', '1');
      if (cls) b.className = cls;
      b.onclick = fn; bar2.append(b); return b;
    };
    add('Rotate 15°', () => rotateSelected(15), true);
    add('Bigger', () => sizeSelected(1.25), true);
    add('Smaller', () => sizeSelected(0.8), true);
    add('Delete', deleteSelected, true, 'danger');
    add('Top view', () => { cam.el = 1.45; cam.az = -Math.PI / 2; invalidate(); });
    add('Fit arena', () => { cam.tx = ARENA.w / 2; cam.ty = ARENA.h / 2;
                             cam.dist = 3600; cam.el = 0.62; invalidate(); });
    add('Fit zones', () => { cam.tx = ARENA.w / 2; cam.ty = 1100;
                             cam.dist = 2600; cam.el = 0.55; invalidate(); });
    /* No pose-frame toggle any more: geometry.py settles it. The published
     * pose IS the scanner, so there is nothing to choose and a toggle would
     * only offer a way to be wrong. */
    add('Clear all', async () => {
      if (!window.confirm('Delete every object in the scene?\n\nThis cannot be undone.')) return;
      try { await api.call(PANEL, 'clear', { confirm: 'CLEAR' });
            objects = []; selected = null; syncBar(); invalidate(); status('scene cleared', 'ok'); }
      catch (e) { status(e.message, 'bad'); }
    }, false, 'danger');
    bar2.append(statusTag);
    syncBar();
  }

  /* ---- rosbridge (its own socket - see the module comment) ------------- */
  let ws = null, wsOpen = false, backoff = 800, retryT = null, wired = false;
  const TOPICS = [
    ['/scan_lidar',               'sensor_msgs/msg/LaserScan', 150],
    ['/fpms/mission/x_mm',        'std_msgs/msg/Float32',      300],
    ['/fpms/mission/y_mm',        'std_msgs/msg/Float32',      300],
    ['/fpms/mission/heading_deg', 'std_msgs/msg/Float32',      300],
  ];
  function connect(url) {
    if (disposed || !url) return;
    try { ws = new WebSocket(url); } catch (e) { return retry(url); }
    ws.onopen = () => {
      wsOpen = true; backoff = 800;
      for (const [t, ty, r] of TOPICS) {
        try { ws.send(JSON.stringify({ op: 'subscribe', topic: t, type: ty,
                                       throttle_rate: r, queue_length: 1 })); }
        catch (e) { /* onclose will retry */ }
      }
    };
    ws.onclose = () => { wsOpen = false; retry(url); };
    ws.onerror = () => {};
    ws.onmessage = (ev) => {
      let m; try { m = JSON.parse(ev.data); } catch (e) { return; }
      if (m.op !== 'publish') return;
      if (m.topic === '/scan_lidar') {
        scan = m.msg; scanAt = Date.now();
        /* cap scan-driven redraws at 10 Hz: the scanner is ~9.55 Hz but a
         * burst must not turn this into a full-rate animation loop. */
        if (performance.now() - lastDraw > 100) invalidate();
      } else if (m.topic === '/fpms/mission/x_mm') { pose.x = Number(m.msg.data); invalidate(); }
      else if (m.topic === '/fpms/mission/y_mm') { pose.y = Number(m.msg.data); invalidate(); }
      else if (m.topic === '/fpms/mission/heading_deg') { pose.h = Number(m.msg.data); invalidate(); }
    };
  }
  function retry(url) {
    if (disposed) return;
    clearTimeout(retryT);
    retryT = setTimeout(() => connect(url), backoff);
    backoff = Math.min(backoff * 1.7, 8000);
  }

  /* ---- host wiring ----------------------------------------------------- */
  let built = false;
  function update(full) {
    const st = ((full || {}).panels || {})[PANEL];
    if (!st) return;
    if (st.arena) ARENA = st.arena;
    if (st.body) BODY = st.body;
    if (st.kinds && !built) {
      KINDS = st.kinds; placing = Object.keys(KINDS)[0] || 'tree';
      buildBar(); built = true;
    }
    if (!wired && st.rosbridge) { wired = true; connect(st.rosbridge); }
    /* Load the stored scene once. After that the browser owns it - re-reading
     * every frame would fight the operator's edits mid-drag. */
    if (!update._loaded && st.scene && Array.isArray(st.scene.objects)) {
      objects = st.scene.objects.map((o) => Object.assign({}, o,
        { id: o.id || ('o' + Math.random().toString(36).slice(2, 9)) }));
      update._loaded = true;
      syncBar(); invalidate();
    }
  }

  const ro = new ResizeObserver(() => invalidate());
  ro.observe(wrap);
  buildBar();
  invalidate();
  if (api && api.state) update(api.state);

  return {
    update,
    destroy() {
      disposed = true;
      clearTimeout(saveTimer); clearTimeout(retryT); clearTimeout(status._t);
      try { ro.disconnect(); } catch (e) { /* gone */ }
      try { if (ws) ws.close(); } catch (e) { /* gone */ }
      ws = null;
      const ext = gl.getExtension('WEBGL_lose_context');
      if (ext) ext.loseContext();          // free the GPU context, not just the JS
    },
  };
}
