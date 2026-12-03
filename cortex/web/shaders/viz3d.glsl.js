/* FPMS Cortex - viz3d GLSL
 *
 * Shipped as an ES module of template literals rather than .glsl files fetched
 * at runtime, deliberately: this machine goes to venues with no network, and
 * the page must also open straight off disk. No fetch, no CDN, no bundler.
 *
 * Dialect: GLSL ES 1.00 (WebGL 1). Nothing here needs an extension, so it also
 * runs unchanged on a WebGL2 context and on SwiftShader in headless Chrome.
 */

/* ---------------------------------------------------------------- common -- */
/* fwidth() is an extension in WebGL 1. Requesting it with ": enable" makes an
 * unsupporting driver warn rather than fail, and leaves GL_OES_standard_
 * derivatives undefined so the constant fallback below takes over. */
const DERIV = `
#extension GL_OES_standard_derivatives : enable
#ifdef GL_OES_standard_derivatives
#define FW(x) fwidth(x)
#else
#define FW(x) (vec2(0.035))
#endif
`;


/* Precision. Desktop always has fragment highp, but ask properly anyway. */
const PREC = `
#ifdef GL_FRAGMENT_PRECISION_HIGH
precision highp float;
#else
precision mediump float;
#endif
`;

/* Three-point studio rig, hand-normalised because GLSL ES 1.00 forbids
 * normalize() inside a const/global initialiser. */
const LIGHTS = `
#define L_KEY  vec3(-0.4147, 0.7557,  0.5069)
#define L_FILL vec3( 0.8917, 0.1783,  0.4161)
#define L_RIM  vec3( 0.1013,-0.2532, -0.9621)
#define C_KEY  vec3(1.00, 0.96, 0.90)
#define C_FILL vec3(0.32, 0.55, 0.72)
#define C_RIM  vec3(0.25, 0.72, 0.85)
#define SKY    vec3(0.085, 0.135, 0.190)
#define GND    vec3(0.018, 0.024, 0.034)

/* Palette, matched to the Cortex CSS. */
#define CYAN   vec3(0.247, 0.725, 0.847)   /* #3fb9d8 */
#define FIRE   vec3(1.000, 0.420, 0.102)   /* #ff6b1a */
#define NAVY   vec3(0.043, 0.059, 0.078)   /* #0b0f14 */
`;

/* Physically-flavoured but cheap: Blinn-Phong specular with a Schlick fresnel
 * and a hemispheric ambient. Good enough to make a bevelled box read as milled
 * aluminium, and it costs three dot products more than Lambert. */
const SHADE = `
vec3 shade(vec3 N, vec3 V, vec3 albedo, float rough, float metal, vec3 emis) {
  float ndv  = max(dot(N, V), 0.0);
  vec3  amb  = mix(GND, SKY, N.y * 0.5 + 0.5);

  vec3 diff = C_KEY  * max(dot(N, L_KEY),  0.0) * 1.15
            + C_FILL * max(dot(N, L_FILL), 0.0) * 0.45
            + amb;

  vec3 col = albedo * diff * (1.0 - metal * 0.80);

  float sp   = exp2(mix(10.0, 2.5, rough));
  vec3  F0   = mix(vec3(0.045), albedo, metal);
  vec3  spec = C_KEY * pow(max(dot(N, normalize(L_KEY  + V)), 0.0), sp)
             + C_RIM * pow(max(dot(N, normalize(L_RIM  + V)), 0.0), sp * 0.5) * 0.6;
  col += spec * F0 * (2.0 - rough) * 1.6;

  /* Rim light: this is what makes an unlit dark chassis legible against a
   * dark background instead of dissolving into it. */
  float rim = pow(1.0 - ndv, 2.6);
  col += C_RIM * rim * mix(0.10, 0.38, metal);

  return col + emis;
}
`;

/* Temperature -> colour. Cyan #3fb9d8 through fire orange #ff6b1a to red.
 * The top of this ramp is the part that matters: this laptop genuinely sits at
 * 89-92 C under sustained load, so 90 C is a distinct red, not "the end of the
 * orange". Mirrored exactly in JS (rampTempCSS) for the HTML readouts. */
const RAMP = `
vec3 rampTemp(float c) {
  vec3 col = vec3(0.106, 0.318, 0.404);
  col = mix(col, CYAN,                     smoothstep(32.0, 52.0, c));
  col = mix(col, vec3(0.62, 0.83, 0.68),   smoothstep(52.0, 64.0, c));
  col = mix(col, vec3(0.98, 0.80, 0.30),   smoothstep(64.0, 74.0, c));
  col = mix(col, FIRE,                     smoothstep(74.0, 83.0, c));
  col = mix(col, vec3(1.00, 0.145, 0.055), smoothstep(83.0, 90.0, c));
  col = mix(col, vec3(1.00, 0.05,  0.16),  smoothstep(90.0, 97.0, c));
  return col;
}
`;

/* Shared telemetry uniforms. Every one carries its own "known" flag: a missing
 * field must render as unknown, never as zero. */
const TELEM = `
uniform vec4 uCore[4];   /* x_mm, z_mm, load 0-1, known        */
uniform vec4 uPkg;       /* temp C, known, throttle 0-1, hot 0-1 */
uniform vec4 uTrace[4];  /* x_mm, z_mm, cumulative mm, segment mm */
uniform vec4 uIo;        /* amount 0-1, phase mm, known, rw mix   */
uniform vec4 uBatt;      /* charge 0-1, known, charging, low      */
uniform vec4 uMisc;      /* mem used 0-1, mem known, load1, freq 0-1 */
uniform float uTime;
uniform vec3  uCamPos;
`;

/* Distance in the XZ plane from p to the storage trace polyline, plus how far
 * along it (in mm) the nearest point lies. One return value each. */
const TRACE = `
vec2 traceDist(vec2 p) {
  float best = 1e9, at = 0.0;
  for (int i = 0; i < 3; i++) {
    vec2  a  = uTrace[i].xy;
    vec2  b  = uTrace[i + 1].xy;
    vec2  ab = b - a;
    float t  = clamp(dot(p - a, ab) / max(dot(ab, ab), 1e-4), 0.0, 1.0);
    float d  = length(p - (a + ab * t));
    if (d < best) { best = d; at = uTrace[i].z + t * uTrace[i].w; }
  }
  return vec2(best, at);
}

/* A pulse train running from the USB stick towards the package. */
float tracePulse(vec2 p, float width) {
  vec2  td   = traceDist(p);
  float line = 1.0 - smoothstep(width, width + 1.6, td.x);
  float s    = td.y - uIo.y;
  float wave = exp(-pow(mod(s, 190.0) - 24.0, 2.0) / 900.0)
             + exp(-pow(mod(s, 190.0) - 24.0 - 190.0, 2.0) / 900.0);
  return line * wave;
}
`;

/* ------------------------------------------------------- surface program -- */
/* One program for every opaque part of the machine. Which effect a vertex gets
 * is a per-vertex attribute, not a uniform, so the whole chassis - shell,
 * keycaps, mainboard, dies, battery, heatpipe - is a single draw call. */

export const SURFACE_VS = `
attribute vec3 aPos;
attribute vec3 aNor;
attribute vec3 aColor;
attribute vec3 aLocal;
attribute vec4 aParam;   /* roughness, metalness, effect id, effect arg */

uniform mat4 uVP;
uniform mat4 uModel;

varying vec3 vWorld;
varying vec3 vNor;
varying vec3 vColor;
varying vec3 vLocal;
varying vec4 vParam;

void main() {
  vec4 wp = uModel * vec4(aPos, 1.0);
  vWorld  = wp.xyz;
  vNor    = mat3(uModel[0].xyz, uModel[1].xyz, uModel[2].xyz) * aNor;
  vColor  = aColor;
  vLocal  = aLocal;
  vParam  = aParam;
  gl_Position = uVP * wp;
}
`;

export const SURFACE_FS = PREC + LIGHTS + SHADE + RAMP + TELEM + TRACE + `
varying vec3 vWorld;
varying vec3 vNor;
varying vec3 vColor;
varying vec3 vLocal;
varying vec4 vParam;

/* Effect ids. Kept as float compares because a varying cannot index a uniform
 * array in GLSL ES 1.00. */
#define FX_PLAIN   0.0
#define FX_BOARD   1.0
#define FX_CORE    2.0
#define FX_DEAD    3.0
#define FX_BATT    4.0
#define FX_IOBAR   5.0
#define FX_PIPE    6.0
#define FX_VENT    7.0
#define FX_ETCH    8.0
#define FX_RAM     9.0

float isFx(float want) { return step(abs(vParam.z - want), 0.25); }

void main() {
  vec3  N   = normalize(vNor);
  vec3  V   = normalize(uCamPos - vWorld);
  vec3  alb = vColor;
  float rgh = vParam.x;
  float mtl = vParam.y;
  vec3  emis = vec3(0.0);
  float fx  = vParam.z;
  float top = step(0.55, N.y);            /* only decorate upward faces */

  /* -- mainboard: etched traces and solder mask ------------------------- */
  if (isFx(FX_BOARD) > 0.5) {
    vec2 g = vWorld.xz * 0.28;
    float l = max(
      smoothstep(0.90, 0.98, abs(sin(g.x))) * step(0.5, fract(g.y * 0.17 + 0.3)),
      smoothstep(0.93, 0.99, abs(sin(g.y * 0.8))) * step(0.6, fract(g.x * 0.11)));
    alb = mix(alb, CYAN * 0.55, l * 0.55 * top);
    emis += CYAN * l * 0.045 * top;
    /* storage traffic running across the board */
    float pu = tracePulse(vWorld.xz, 2.6) * uIo.x * uIo.z;
    emis += mix(CYAN, FIRE, uIo.w) * pu * 1.9 * top;
    alb  = mix(alb, CYAN, pu * 0.4 * top);
  }

  /* -- CPU core tiles: one of four, load -> glow, package temp -> colour - */
  if (isFx(FX_CORE) > 0.5) {
    int   idx  = int(vParam.w + 0.5);
    vec4  core = uCore[0];
    if (idx == 1) core = uCore[1];
    else if (idx == 2) core = uCore[2];
    else if (idx == 3) core = uCore[3];

    float known = core.w;
    float load  = core.z;

    /* Rounded tile inset so the die reads as four distinct zones. */
    vec2  q = abs(vLocal.xz);
    float in_ = (1.0 - smoothstep(0.72, 0.90, max(q.x, q.y)));
    float edge = smoothstep(0.72, 0.80, max(q.x, q.y))
               * (1.0 - smoothstep(0.86, 0.93, max(q.x, q.y)));

    /* Unknown reads as slate with a dashed outline - never as an idle core. */
    vec3 hot = rampTemp(mix(46.0, uPkg.x, uPkg.y));
    vec3 lit = mix(vec3(0.055, 0.075, 0.095), hot, load * 0.92 + 0.08);
    alb = mix(vec3(0.07, 0.085, 0.10), lit, known);

    float breathe = 0.82 + 0.18 * sin(uTime * 2.2 + float(idx) * 1.7);
    emis += hot * in_ * load * known * (0.55 + 0.45 * breathe) * 1.25;
    emis += CYAN * edge * mix(0.10, 0.02, known);
    /* dashes on the outline when the value is missing */
    float dash = step(0.5, fract((vLocal.x + vLocal.z) * 6.0));
    emis *= mix(dash, 1.0, known);
    rgh = 0.35;
  }

  /* -- the 940MX: present, blacklisted, and never faked ----------------- */
  if (isFx(FX_DEAD) > 0.5) {
    alb = vec3(0.105, 0.115, 0.125);
    /* Diagonal strike hatch, screen-stable in model space. */
    float h = abs(sin((vWorld.x + vWorld.z) * 0.55));
    float strike = smoothstep(0.88, 0.995, h);
    alb  = mix(alb, vec3(0.20, 0.21, 0.23), strike * top);
    /* one heavy strike-through bar across the die */
    float bar = 1.0 - smoothstep(0.06, 0.13, abs(vLocal.x + vLocal.z) * 0.5);
    alb = mix(alb, vec3(0.28, 0.29, 0.31), bar * top);
    emis += vec3(0.014, 0.016, 0.019) * top;
    rgh = 0.72; mtl = 0.15;
  }

  /* -- battery: cells and the front-edge charge strip ------------------- */
  if (isFx(FX_BATT) > 0.5) {
    float u = vLocal.x * 0.5 + 0.5;
    float pct = uBatt.x;
    vec3  cc  = mix(CYAN, FIRE, uBatt.w);
    if (uBatt.y > 0.5) {
      float fill = step(u, pct);
      /* charging: a slow shimmer travelling up the filled part */
      float sh = uBatt.z * 0.5 * (0.5 + 0.5 * sin(u * 22.0 - uTime * 4.0));
      alb   = mix(vec3(0.055, 0.070, 0.085), cc * 0.55, fill);
      emis += cc * fill * (0.55 + sh) * (0.55 + 0.45 * top);
      /* the fill edge itself, so the level is readable at a glance */
      emis += cc * (1.0 - smoothstep(0.0, 0.012, abs(u - pct))) * 1.4;
    } else {
      float dash = step(0.5, fract(u * 26.0));
      alb   = vec3(0.075, 0.085, 0.10);
      emis += vec3(0.10, 0.13, 0.16) * dash * 0.5;
    }
    rgh = 0.55;
  }

  /* -- storage: the USB stick root lives on --------------------------- */
  if (isFx(FX_IOBAR) > 0.5) {
    float u = vLocal.z * 0.5 + 0.5;
    float known = uIo.z;
    float act = uIo.x * known;
    float pulse = exp(-pow(fract(u - uTime * 0.55) - 0.5, 2.0) * 30.0);
    vec3  cc = mix(CYAN, FIRE, uIo.w);
    emis += cc * pulse * act * 1.6;
    emis += cc * 0.05 * known;
    alb   = mix(vec3(0.09, 0.10, 0.115), cc * 0.3, act * 0.5);
    rgh = 0.42; mtl = 0.5;
  }

  /* -- heatpipe / fin stack: pure temperature ---------------------------- */
  if (isFx(FX_PIPE) > 0.5) {
    vec3 hot = rampTemp(uPkg.x);
    /* Gradient along the pipe: hot at the die, cooler at the fins. */
    /* Distance along the pipe is baked per-vertex at build time (0 at the
     * die, 1 at the fin stack), so one effect covers pipes running either way. */
    float along = clamp(vParam.w, 0.0, 1.0);
    float heat  = uPkg.y * mix(1.0, 0.35, along);
    alb  = mix(vec3(0.42, 0.30, 0.20), mix(vec3(0.42, 0.30, 0.20), hot, 0.75), heat);
    emis += hot * heat * 0.42;
    rgh = 0.30; mtl = 0.9;
  }

  /* -- rear vent slats -------------------------------------------------- */
  if (isFx(FX_VENT) > 0.5) {
    float slat = smoothstep(0.35, 0.5, abs(sin(vWorld.x * 1.05)));
    alb  = mix(vec3(0.012, 0.016, 0.020), alb, slat);
    /* exhaust warmth, tied to package temp only - there is no tachometer */
    emis += rampTemp(uPkg.x) * (1.0 - slat) * uPkg.y * uPkg.w * 0.30;
    rgh = 0.85;
  }

  /* -- etched marks on the lid ------------------------------------------ */
  if (isFx(FX_ETCH) > 0.5) {
    vec2  q  = vLocal.xz;
    float r  = length(q * vec2(1.0, 1.0));
    float ring = (1.0 - smoothstep(0.015, 0.045, abs(r - 0.62)))
               + (1.0 - smoothstep(0.010, 0.030, abs(r - 0.80)));
    float cross_ = (1.0 - smoothstep(0.010, 0.030, abs(q.x))) * step(r, 0.52)
                 + (1.0 - smoothstep(0.010, 0.030, abs(q.y))) * step(r, 0.52);
    float m = clamp(ring + cross_, 0.0, 1.0);
    alb  = mix(alb, vec3(0.14, 0.17, 0.20), m);
    emis += CYAN * m * 0.075;
  }

  /* -- SODIMMs get a memory-pressure tint ------------------------------- */
  if (isFx(FX_RAM) > 0.5) {
    /* Memory pressure, not capacity: unknown leaves the modules plain. */
    float u = uMisc.x * uMisc.y;
    float lit = step(vLocal.x * 0.5 + 0.5, u);
    emis += CYAN * lit * 0.20 * top * uMisc.y;
    alb   = mix(alb, CYAN * 0.42, lit * 0.30 * top * uMisc.y);
    emis += CYAN * (1.0 - smoothstep(0.0, 0.02, abs(vLocal.x * 0.5 + 0.5 - u)))
                 * 0.8 * uMisc.y * top;
  }

  vec3 col = shade(N, V, alb, rgh, mtl, emis);
  gl_FragColor = vec4(col, 1.0);
}
`;

/* ---------------------------------------------------------- deck program -- */
/* The keyboard deck is drawn last and blended, so the mainboard, package,
 * battery and USB stick underneath stay visible through it: an engineering
 * cutaway rather than a closed shell. The heat field is computed here in model
 * millimetres against the real component positions. */

export const DECK_VS = `
attribute vec3 aPos;
attribute vec3 aNor;
attribute vec3 aColor;
attribute vec3 aLocal;
attribute vec4 aParam;

uniform mat4 uVP;
uniform mat4 uModel;

varying vec3 vWorld;
varying vec3 vNor;
varying vec3 vLocal;
varying vec3 vColor;

void main() {
  vec4 wp = uModel * vec4(aPos, 1.0);
  vWorld  = wp.xyz;
  vNor    = mat3(uModel[0].xyz, uModel[1].xyz, uModel[2].xyz) * aNor;
  vLocal  = aLocal;
  vColor  = aColor;
  gl_Position = uVP * wp;
}
`;

export const DECK_FS = DERIV + PREC + LIGHTS + SHADE + RAMP + TELEM + TRACE + `
varying vec3 vWorld;
varying vec3 vNor;
varying vec3 vLocal;
varying vec3 vColor;

void main() {
  vec3 N = normalize(vNor);
  vec3 V = normalize(uCamPos - vWorld);
  float ndv = max(dot(N, V), 0.0);
  vec2  p = vWorld.xz;

  /* --- heat field: four thread zones plus a broad package bloom -------- */
  float load = 0.0, anyKnown = 0.0;
  for (int i = 0; i < 4; i++) {
    vec2  d  = p - uCore[i].xy;
    float g  = exp(-dot(d, d) / 2600.0);
    load    += g * uCore[i].z * uCore[i].w;
    anyKnown = max(anyKnown, uCore[i].w);
  }
  vec2  dp   = p - vec2(-30.0, -88.0);
  float pkg  = exp(-dot(dp, dp) / 26000.0);
  float heat = clamp(load * 0.85 + pkg * uPkg.y * (0.20 + 0.80 * uPkg.w), 0.0, 1.6);

  vec3 hotCol = rampTemp(mix(44.0, uPkg.x, uPkg.y));

  /* --- brushed aluminium base ------------------------------------------ */
  float brush = sin(vWorld.x * 3.1 + sin(vWorld.z * 0.4) * 2.0) * 0.5 + 0.5;
  vec3  alb = vColor * (0.93 + 0.07 * brush);

  /* --- etched technical grid, 20 mm ------------------------------------ */
  vec2  gg = abs(fract(vWorld.xz / 20.0 + 0.5) - 0.5) / FW(vWorld.xz / 20.0);
  float grid = 1.0 - min(min(gg.x, gg.y), 1.0);
  float up   = step(0.55, N.y);
  vec3  emis = CYAN * grid * 0.035 * up;

  /* --- heat glow -------------------------------------------------------- */
  emis += hotCol * heat * 1.05 * up;
  alb   = mix(alb, hotCol * 0.5, clamp(heat, 0.0, 1.0) * 0.55 * up);

  /* Above 90 C the whole deck breathes, because that is the number that
   * actually matters on this machine. */
  float crit = smoothstep(88.0, 93.0, uPkg.x) * uPkg.y;
  emis += vec3(1.0, 0.12, 0.05) * crit * (0.10 + 0.10 * sin(uTime * 5.0)) * up;

  /* --- storage trace ---------------------------------------------------- */
  vec2  td = traceDist(p);
  float etch = (1.0 - smoothstep(1.1, 2.4, td.x)) * up;
  emis += CYAN * etch * 0.09 * uIo.z;
  emis += mix(CYAN, FIRE, uIo.w) * tracePulse(p, 2.0) * uIo.x * uIo.z * 1.5 * up;

  /* --- unknown telemetry: a dim diagonal caution hatch, not a cold deck - */
  float unk = 1.0 - max(anyKnown, uPkg.y);
  float hatch = step(0.5, fract((vWorld.x + vWorld.z) * 0.06));
  emis += vec3(0.16, 0.20, 0.24) * hatch * unk * 0.14 * up;

  vec3 col = shade(N, V, alb, 0.28, 0.82, emis);

  /* Glass: edge-on is opaque, face-on lets the internals through. */
  float fres = pow(1.0 - ndv, 2.4);
  float a = mix(0.40, 0.94, fres);
  a = clamp(a + clamp(heat, 0.0, 1.0) * 0.22, 0.0, 1.0);
  gl_FragColor = vec4(col * a, a);   /* premultiplied */
}
`;

/* -------------------------------------------------------- screen program -- */
/* The panel is a canvas2D texture uploaded a few times a second - the only
 * sane way to get real text onto the model without shipping a font atlas. */

export const SCREEN_VS = `
attribute vec3 aPos;
attribute vec3 aNor;
attribute vec2 aUV;
uniform mat4 uVP;
uniform mat4 uModel;
varying vec2 vUV;
varying vec3 vNor;
varying vec3 vWorld;
void main() {
  vec4 wp = uModel * vec4(aPos, 1.0);
  vWorld = wp.xyz;
  vNor = mat3(uModel[0].xyz, uModel[1].xyz, uModel[2].xyz) * aNor;
  vUV = aUV;
  gl_Position = uVP * wp;
}
`;

export const SCREEN_FS = PREC + LIGHTS + `
uniform sampler2D uTex;
uniform float uTime;
uniform vec3  uCamPos;
varying vec2 vUV;
varying vec3 vNor;
varying vec3 vWorld;
void main() {
  vec3 c = texture2D(uTex, vUV).rgb;
  /* LCD scanline + subpixel shimmer, subtle enough to read as a real panel */
  float scan = 0.94 + 0.06 * sin(vUV.y * 900.0);
  c *= scan;
  /* off-axis wash, like a real TN/IPS panel seen from the side */
  vec3  N = normalize(vNor);
  vec3  V = normalize(uCamPos - vWorld);
  float ndv = max(dot(N, V), 0.0);
  c = mix(c, c * 0.55 + vec3(0.04, 0.06, 0.09), pow(1.0 - ndv, 3.0));
  c += vec3(0.10, 0.16, 0.20) * pow(1.0 - ndv, 4.5);
  gl_FragColor = vec4(c, 1.0);
}
`;

/* ----------------------------------------------------- particles program -- */
/* Airflow. There is NO fan tachometer and no fan control on this machine, so
 * this is an ambient effect keyed to package temperature and nothing else. It
 * never claims an RPM. Positions are computed entirely in the vertex shader
 * from a static seed buffer, so the CPU cost per frame is one uniform write. */

export const PART_VS = `
attribute vec4 aSeed;   /* phase 0-1, lane -1..1, size, speed */
uniform mat4  uVP;
uniform float uTime;
uniform vec4  uFlow;    /* rate, intensity, tempC, known */
uniform vec3  uVent;    /* vent mouth in model mm */
varying float vFade;
varying float vHeat;
void main() {
  float t = fract(aSeed.x + uTime * (0.055 + uFlow.x * 0.16) * aSeed.w);
  float d = t * 330.0;                       /* travel out of the vent, mm */

  /* Plume: spreads and lifts as it leaves the grille. */
  float spread = 6.0 + d * 0.34;
  vec3 p = uVent;
  p.x += -d * 0.62 + sin(aSeed.x * 31.0) * spread * 0.5;
  p.z += -d * 0.78 + aSeed.y * spread;
  p.y += d * 0.20 + sin(uTime * 1.4 + aSeed.x * 19.0) * (2.0 + d * 0.035);

  vFade = smoothstep(0.0, 0.10, t) * (1.0 - smoothstep(0.45, 1.0, t));
  vHeat = uFlow.z;
  gl_Position = uVP * vec4(p, 1.0);
  gl_PointSize = (aSeed.z * (2.2 + d * 0.030)) * (280.0 / max(gl_Position.w, 1.0));
}
`;

export const PART_FS = PREC + LIGHTS + RAMP + `
varying float vFade;
varying float vHeat;
uniform vec4 uFlow;
void main() {
  vec2  d = gl_PointCoord - 0.5;
  float r = dot(d, d);
  if (r > 0.25) discard;
  float a = (1.0 - r * 4.0);
  a *= a * vFade * uFlow.y;
  vec3 c = mix(CYAN, rampTemp(vHeat), 0.55);
  gl_FragColor = vec4(c * a * 0.55, a * 0.55);
}
`;

/* ------------------------------------------------- background / overlay --- */

export const FULL_VS = `
attribute vec2 aPos;
varying vec2 vUV;
void main() { vUV = aPos * 0.5 + 0.5; gl_Position = vec4(aPos, 0.0, 1.0); }
`;

export const BG_FS = PREC + LIGHTS + `
varying vec2 vUV;
uniform vec2  uRes;
uniform float uTime;
void main() {
  vec2  p = (vUV - vec2(0.5, 0.46)) * vec2(uRes.x / max(uRes.y, 1.0), 1.0);
  float r = length(p);

  vec3 col = mix(vec3(0.055, 0.075, 0.100), NAVY, smoothstep(0.05, 0.95, r));
  col += CYAN * 0.045 * exp(-r * 2.6);

  /* Instrument rings behind the machine. */
  float ring = 0.0;
  ring += (1.0 - smoothstep(0.0015, 0.004, abs(r - 0.44)));
  ring += (1.0 - smoothstep(0.0010, 0.003, abs(r - 0.62))) * 0.6;
  ring += (1.0 - smoothstep(0.0010, 0.003, abs(r - 0.78))) * 0.35;
  col += CYAN * ring * 0.10;

  /* Tick marks on the outer ring. */
  float ang = atan(p.y, p.x);
  float tick = step(0.94, abs(sin(ang * 36.0)))
             * (1.0 - smoothstep(0.004, 0.012, abs(r - 0.62)));
  col += CYAN * tick * 0.16;

  /* Fine grain so flat gradients do not band on an 8-bit panel. */
  float n = fract(sin(dot(vUV * uRes, vec2(12.9898, 78.233))) * 43758.5453);
  col += (n - 0.5) * 0.012;
  gl_FragColor = vec4(col, 1.0);
}
`;

export const GRID_VS = `
attribute vec3 aPos;
uniform mat4 uVP;
varying vec3 vWorld;
void main() { vWorld = aPos; gl_Position = uVP * vec4(aPos, 1.0); }
`;

export const GRID_FS = DERIV + PREC + LIGHTS + RAMP + TELEM + `
varying vec3 vWorld;
void main() {
  vec2 g = vWorld.xz / 40.0;
  vec2 f = abs(fract(g + 0.5) - 0.5) / FW(g);
  float line = 1.0 - min(min(f.x, f.y), 1.0);

  vec2 g2 = vWorld.xz / 200.0;
  vec2 f2 = abs(fract(g2 + 0.5) - 0.5) / FW(g2);
  float major = 1.0 - min(min(f2.x, f2.y), 1.0);

  float r = length(vWorld.xz);
  float fade = 1.0 - smoothstep(300.0, 1150.0, r);

  vec3 col = CYAN * (line * 0.10 + major * 0.26) * fade;

  /* Contact shadow, and a warm bleed under the machine when it is hot. */
  vec2  q = abs(vWorld.xz) - vec2(190.0, 132.0);
  float dd = length(max(q, 0.0)) + min(max(q.x, q.y), 0.0);
  float sh = 1.0 - smoothstep(-10.0, 150.0, dd);
  col *= 1.0 - sh * 0.85;
  col += rampTemp(uPkg.x) * uPkg.y * uPkg.w * sh * 0.11;

  float a = clamp(max(line * 0.10 + major * 0.26, 0.0) * fade + sh * 0.30, 0.0, 1.0);
  gl_FragColor = vec4(col, a);
}
`;

export const OVERLAY_FS = PREC + LIGHTS + `
varying vec2 vUV;
uniform vec2  uRes;
uniform float uTime;
void main() {
  vec2  p = vUV - 0.5;
  float v = 1.0 - dot(p, p) * 1.30;
  v = clamp(v, 0.0, 1.0);
  float vig = 1.0 - pow(v, 1.6);
  /* Multiply-darken the corners; add a very faint horizontal scan. */
  float scan = 0.5 + 0.5 * sin(vUV.y * uRes.y * 3.14159);
  float a = vig * 0.72;
  vec3 tint = NAVY * 0.6;
  gl_FragColor = vec4(tint * a + vec3(0.02, 0.05, 0.07) * scan * 0.020,
                      a + 0.020);
}
`;
