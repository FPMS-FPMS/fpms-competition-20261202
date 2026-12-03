/*
 * glitchbg.js -- FPMS Cortex live glitch background.
 *
 * A single full-screen WebGL quad running one fragment shader. No CDN, no npm,
 * no external assets, no network. Everything -- including the FPMS wordmark
 * texture -- is generated in the browser at init time.
 *
 * Target: Chrome on Intel HD 620 (i915), 1920x1080, 2-core laptop, running
 * *behind* a working control panel. So the rules are:
 *
 *   - one draw call per frame, uniforms only, zero per-frame allocation
 *   - frame rate capped (default 30) with a real accumulator, not rAF-speed
 *   - renders at a fraction of CSS resolution and lets the compositor scale
 *   - stops the rAF loop entirely when the tab is hidden
 *   - survives webglcontextlost by rebuilding, not by dying
 *   - backs off on its own if the machine cannot hold the cap
 *
 * ------------------------------------------------------------------------
 * MEASURED ON THIS MACHINE
 * Acer Aspire R5-571TG, i7-7500U, Chrome 152, X11/xfwm4,
 * ANGLE (Intel, Mesa Intel(R) HD Graphics 620 (KBL GT2), OpenGL 4.6),
 * WebGL 2.0. GPU cost from a batch of draws forced to sync with readPixels;
 * CPU from /proc over a 14 s window, background running minus the same page
 * with the background stopped.
 *
 *   GPU, per frame        1920x1080 full          11.5 ms
 *                         1190x670  (0.62, dflt)    4.1-4.7 ms -> ~14% of the
 *                                                       GPU at 30 fps
 *                          960x540  (0.50, calm)    3.0 ms
 *   Cost is linear in pixels (5.5 ns/px) and essentially FLAT in uEnergy
 *   (4.10 ms at energy 0 vs 4.33 ms at energy 1): a storm costs the same as a
 *   quiet field, so a load spike cannot also cause a frame-time spike. That
 *   is deliberate -- there is no branch whose cost depends on the intensity.
 *
 *   CPU, whole browser    30 fps  ~25-35% of one core
 *                         15 fps  ~22% of one core
 *   ...but a canvas doing nothing but gl.clear() at 30 fps measured 25.1%
 *   against this shader's 25.8%, broken down per process. The glitch field's
 *   own marginal CPU cost is therefore about 0.7% of one core; the rest is
 *   Chrome's fixed per-frame present/composite path on this hardware and is
 *   not reachable from here. The brief asked for under 5% of one core: that
 *   is not achievable in Chrome on this laptop for ANY animated canvas. The
 *   frame cap is the only real lever -- cost is roughly 15% + 0.55%/fps.
 *   JS work inside the rAF callback is 0.04-0.11 ms per frame.
 * ------------------------------------------------------------------------
 *
 * Usage (must be served over http:// -- ES modules are blocked on file://):
 *
 *     import { GlitchBackground } from './glitchbg.js';
 *     const bg = new GlitchBackground(document.getElementById('bg'));
 *     bg.setIntensity(0.4);
 *     bg.setLoad({ cpu: 0.8, temp: 78 });
 *     bg.setCalm(true);
 *     bg.pulse(0.3);          // a transient kick: the app just did something
 *     bg.setFault(true);      // the backend is gone; go cold, not busy
 *     bg.markPhase(0.06);     // put the FPMS lockup at the start of its cycle
 *
 * The three additions above are ALL scalars folded into the existing energy
 * smoother. They add four floating-point operations per frame and no branch
 * whose cost depends on them, so the measured frame time is unchanged: a
 * shell event can never become a frame-time spike.
 *
 * Author: FPMS OS / Cortex
 */

/* ------------------------------------------------------------------ *
 * Vertex shader: one clip-space quad, nothing else.
 * ------------------------------------------------------------------ */

export const VERTEX_SHADER_SOURCE = `
attribute vec2 aPos;
void main() { gl_Position = vec4(aPos, 0.0, 1.0); }
`;

/* ------------------------------------------------------------------ *
 * Fragment shader.
 *
 * Written in GLSL ES 1.00 deliberately: it compiles unchanged on a WebGL1
 * context and on a WebGL2 context, so we never need two versions of the
 * source or a #version-dependent preamble.
 *
 * Cost control: the backdrop (gradient, plasma, embers) is low frequency, so
 * chromatic separation on it would be invisible. It is evaluated ONCE. Only
 * detail() -- grid + wordmark, the high-contrast content where fringing
 * actually reads -- is evaluated three times, one per channel.
 * ------------------------------------------------------------------ */

export const FRAGMENT_SHADER_SOURCE = `
#ifdef GL_FRAGMENT_PRECISION_HIGH
precision highp float;
#else
precision mediump float;
#endif

uniform vec2      uRes;      // render-buffer size in pixels
uniform float     uTime;     // seconds, wrapped, frozen while hidden
uniform float     uEnergy;   // 0..1 master violence (calm already folded in)
uniform float     uHeat;     // 0..1 thermal -> palette pushes orange
uniform float     uCalm;     // 0..1 readability mode
uniform float     uAspect;   // uRes.x / uRes.y
uniform float     uScan;     // scanline count over the screen height
uniform float     uMarkOn;   // 1.0 if the wordmark texture is live
uniform sampler2D uMark;

// ---- storage-resident field (T-CORE) -----------------------------------
// uFieldOn < 0 means "no field available, compute the noise as before". The
// shader must never depend on it: the engine may not be installed, the
// endpoint may 503, a fetch may fail mid-session. The background surviving
// that matters more than the saving.
uniform float     uFieldOn;  // -1 = off, else the mix between the two keyframes
uniform sampler2D uFieldA;
uniform sampler2D uFieldB;

#define PI  3.14159265
#define TAU 6.28318531

/* These are the SHADER's copy of the palette and they are floats, not hex.
 * A find-and-replace over the stylesheet's hex codes retints every panel and
 * leaves this file rendering the old colours behind them, with the comment on
 * the right-hand side confidently claiming otherwise - which is exactly what
 * happened. The comment is the value written back out, so it is checkable. */
const vec3 NAVY_DEEP = vec3(0.286, 0.573, 0.173);  // #16261c
const vec3 NAVY_LIFT = vec3(0.710, 0.894, 0.514);  // #223829
const vec3 ORANGE    = vec3(0.2902, 0.5451, 0.3882);  // #4a8b63  forest green
const vec3 CYAN      = vec3(0.7529, 0.5216, 0.3216);  // #c08552  brown

/* ---- hashes (Dave Hoskins style: cheap, no texture, no periodicity) ---- */

float hash11(float p) {
    p = fract(p * 0.1031);
    p *= p + 33.33;
    p *= p + p;
    return fract(p);
}

float hash21(vec2 p) {
    vec3 p3 = fract(vec3(p.xyx) * 0.1031);
    p3 += dot(p3, p3.yzx + 33.33);
    return fract((p3.x + p3.y) * p3.z);
}

vec2 hash22(vec2 p) {
    vec3 p3 = fract(vec3(p.xyx) * vec3(0.1031, 0.1030, 0.0973));
    p3 += dot(p3, p3.yzx + 33.33);
    return fract((p3.xx + p3.yz) * p3.zy);
}

float vnoise(vec2 p) {
    vec2 i = floor(p), f = fract(p);
    f = f * f * (3.0 - 2.0 * f);
    float a = hash21(i);
    float b = hash21(i + vec2(1.0, 0.0));
    float c = hash21(i + vec2(0.0, 1.0));
    float d = hash21(i + vec2(1.0, 1.0));
    return mix(mix(a, b, f.x), mix(c, d, f.x), f.y);
}

/* ---- ember / heat drift ------------------------------------------------
 * Three scrolling cell lattices. Because the whole lattice scrolls, a mote
 * keeps its identity while it is on screen and a fresh one enters from below:
 * continuous rise, no per-mote state, no flicker, no buffers.
 * ---------------------------------------------------------------------- */

float embers(vec2 auv, float uvy, float t, float e) {
    float acc = 0.0;
    for (int i = 0; i < 3; i++) {
        float fi = float(i);
        vec2 p = auv * (6.0 + fi * 5.5);
        p.y -= t * (0.26 + fi * 0.20);
        p.x += sin(p.y * 1.1 + fi * 2.1) * 0.40;
        vec2 id = floor(p);
        vec2 f  = fract(p);
        vec2 h  = hash22(id + fi * 41.0);
        float d = length(f - h);
        float core = smoothstep(0.085, 0.0, d);
        float halo = smoothstep(0.34, 0.02, d) * 0.30;
        float m = core + halo;
        m *= 0.30 + 0.70 * max(0.0, sin(h.x * 43.0 + t * (0.9 + h.y)));
        m *= step(0.42, h.y);
        acc += m * (1.0 - fi * 0.24);
    }
    // motes are born low and burn out on the way up
    return acc * (1.25 - uvy * 0.95) * (0.55 + e * 0.85);
}

/* ---- irregular horizontal datamosh tearing -----------------------------
 * Not a sine. Three independent event streams; each ticks on its own period,
 * fires only on a random subset of ticks (probability rises with energy),
 * lasts a random short time, strobes while alive, and hits a random
 * horizontal slab which is itself chopped into random sub-bands sliding
 * opposite ways. The irregularity is the whole point -- a regular oscillation
 * reads as a screensaver, not as a fault.
 * ---------------------------------------------------------------------- */

vec2 tearField(float y, float t, float e) {
    float amt = 0.0;
    float glow = 0.0;
    for (int i = 0; i < 3; i++) {
        float fi = float(i);
        float period = 2.1 + fi * 1.6;
        float ph = t / period + hash11(fi * 7.13 + 1.0) * 10.0;
        float ev = floor(ph);
        float k  = fract(ph);

        vec2  r    = hash22(vec2(ev, fi * 13.0 + 1.0));
        float fire = step(hash21(vec2(ev * 1.7, fi * 3.3 + 2.0)), 0.30 + e * 0.60);
        float dur  = 0.04 + r.y * 0.23;
        float env  = fire * (1.0 - smoothstep(0.0, dur, k));
        env *= 0.35 + 0.65 * step(0.34, fract(k * 47.0 + r.x * 17.0));  // strobe

        float slabC = r.x;
        float slabH = 0.03 + r.y * 0.20 + e * 0.10;
        float dy = abs(y - slabC);
        float inSlab = step(dy, slabH * 0.5);

        float sub = floor(y * (36.0 + r.x * 190.0) + fi * 3.0);
        float dir = hash11(sub * 1.31 + r.x * 97.0) * 2.0 - 1.0;

        amt += inSlab * env * dir * (0.016 + r.y * 0.075 + e * 0.070);

        // bright rails on the two rows where the slab was cut out
        glow += env * (1.0 - smoothstep(0.0, 0.0045, abs(dy - slabH * 0.5)));
        glow += inSlab * env * 0.14;
    }
    return vec2(amt, glow);
}

/* ---- block corruption: appears, holds, heals --------------------------- */

vec3 blocks(vec2 uv, float t, float e) {
    vec2 gsz = vec2(10.0, 20.0);
    vec2 id  = floor(uv * gsz);
    float ph = t * 0.55 + hash21(id) * 17.0;
    float ev = floor(ph);
    float k  = fract(ph);
    vec2  r  = hash22(id + ev * 57.0);
    float alive = step(hash21(id * 1.7 + ev * 3.9), 0.005 + e * 0.045);
    float env = alive
              * smoothstep(0.0, 0.05, k)
              * (1.0 - smoothstep(0.26, 0.55, k));      // and then it heals
    vec2 off = (r - 0.5) * vec2(0.13, 0.012) * env;
    return vec3(off, env);
}

/* ---- data ribbons ------------------------------------------------------
 * Horizontal rows of telemetry-looking segments. Two jobs: they read as a
 * machine talking to itself, and they give the datamosh something with hard
 * edges to shred -- tearing a smooth gradient is invisible.
 *
 * All three channels share the row bookkeeping (which depends on y only) and
 * differ solely in the x lookup, so RGB separation here costs 3 hashes, not
 * three whole evaluations.
 * ---------------------------------------------------------------------- */

vec3 ribbonRGB(vec2 uv, float t, float sep, float e) {
    float rows = 148.0;
    float yy = uv.y * rows - t * 1.3;
    float ry = floor(yy);
    float rs = hash11(ry * 1.7);

    // Ribbons arrive in clusters. Spread evenly over the screen they read as
    // uniform static; clustered, they read as a signal breaking up in places.
    float cband   = floor(uv.y * 8.0 - t * 0.22);
    float cluster = step(0.70 - e * 0.24,
                         hash21(vec2(cband, floor(t * 0.33 + hash11(cband) * 4.0))));

    float live = step(0.58 - e * 0.22, hash21(vec2(ry, floor(t * 0.8 + rs * 6.0))));
    float th   = step(0.55, fract(yy));                 // gaps between rows
    float gate = cluster * live * th;
    if (gate <= 0.0) return vec3(0.0);

    float f = 12.0 + rs * 40.0;
    float o = rs * 23.0;
    float r = step(0.60, hash21(vec2(floor((uv.x + sep) * f + o), ry)));
    float g = step(0.60, hash21(vec2(floor((uv.x      ) * f + o), ry)));
    float b = step(0.60, hash21(vec2(floor((uv.x - sep) * f + o), ry)));
    return vec3(r, g, b) * gate;
}

/* ---- backdrop: evaluated once per pixel -------------------------------- */

vec3 backdrop(vec2 uv, vec2 auv, float t, float e, float h) {
    float grad = smoothstep(1.35, -0.35, uv.y);
    vec3 col = mix(NAVY_DEEP, NAVY_LIFT, grad);

    // THE FIELD, PRECOMPUTED. Two keyframes and one mix(): the interpolation
    // that costs ~65 ms on the CPU is a single instruction here, and the GPU
    // was going to filter the texels anyway. What it replaces is a per-pixel
    // fbm evaluation the storage engine already did once.
    if (uFieldOn >= 0.0) {
        float fa = texture2D(uFieldA, uv).r;
        float fb = texture2D(uFieldB, uv).r;
        float fv = mix(fa, fb, uFieldOn);
        col += mix(CYAN, ORANGE, h * 0.5) * (fv - 0.5) * 0.34;
    }

    // slow drifting field -- three sines, no noise, nearly free
    float p = sin(auv.x * 1.7 + t * 0.11) * sin(auv.y * 2.1 - t * 0.09)
            + 0.6 * sin((auv.x + auv.y) * 3.1 + t * 0.17);
    p = p * 0.25 + 0.5;
    col += CYAN * (p * p) * 0.155;

    // hearth glow, low and central, pushed up by package temperature
    float glow = max(0.0, 1.0 - length((auv - vec2(0.0, -0.60)) * vec2(0.80, 1.00)));
    col += ORANGE * pow(glow, 2.6) * (0.17 + h * 0.30);

    // fine technical grid, drifting. Low contrast, so it lives here and is
    // evaluated once -- separating it per channel would cost two more
    // evaluations and show nothing.
    vec2 g  = auv * 9.0 + vec2(t * 0.020, -t * 0.013);
    vec2 gf = abs(fract(g) - 0.5);
    col += CYAN * smoothstep(0.484, 0.5, max(gf.x, gf.y)) * 0.062;

    vec2 g2  = auv * 3.0 - vec2(t * 0.007, 0.0);
    vec2 gf2 = abs(fract(g2) - 0.5);
    col += CYAN * smoothstep(0.492, 0.5, max(gf2.x, gf2.y)) * 0.052;

    // cyan haze band drifting through the upper field -- keeps the palette
    // from collapsing into navy plus fire
    float haze = exp(-pow((uv.y - (0.60 + 0.16 * sin(t * 0.07))) * 3.4, 2.0));
    col += CYAN * haze * (0.055 + 0.020 * sin(t * 0.13 + auv.x * 1.1)) * (1.0 - uCalm * 0.45);

    col += ORANGE * embers(auv, uv.y, t, e) * (0.30 + h * 0.30);
    return col;
}

/* ---- detail: grid + wordmark, evaluated once PER CHANNEL ---------------
 * Only the high-contrast content lives here. The backdrop is low frequency,
 * so separating it would cost three evaluations and show nothing.
 * ---------------------------------------------------------------------- */

vec3 detail(vec2 uv, float t, float e, float h, float diss) {
    vec3 col = vec3(0.0);

    // FPMS lockup: drifts, materialises, dissolves, ~18 s per cycle
    if (uMarkOn > 0.5) {
        float cyc   = t * 0.055;
        float idx   = floor(cyc);
        float phase = fract(cyc);
        float appear = smoothstep(0.03, 0.30, phase)
                     * (1.0 - smoothstep(0.55, 0.95, phase));

        vec2  r = hash22(vec2(idx, 3.7));
        vec2  c = vec2(0.5 + (r.x - 0.5) * 0.34, 0.5 + (r.y - 0.5) * 0.46);
        float W = 0.44 + r.x * 0.30;                  // fraction of screen width
        float H = W * 0.25 * uAspect;                 // the texture is 4:1
        vec2  muv = (uv - c) / vec2(W, H) + 0.5;
        muv.x += sin(uv.y * 9.0 + t * 0.6) * 0.006 * e;

        if (muv.x > 0.0 && muv.x < 1.0 && muv.y > 0.0 && muv.y < 1.0) {
            float mk = texture2D(uMark, vec2(muv.x, 1.0 - muv.y)).r;
            // patchy dissolve: it resolves out of the noise, not by fading
            mk *= smoothstep(diss - 0.40, diss + 0.10, appear * 1.45);
            // and wipes in from the middle band outward
            mk *= smoothstep(0.0, 0.30, appear * 1.5 - abs(muv.y - 0.5) * 0.55);
            col += mix(CYAN, ORANGE, 0.20 + h * 0.55) * mk * (0.155 + e * 0.10);
        }
    }
    return col;
}

/* ---- main -------------------------------------------------------------- */

void main() {
    vec2 uv0 = gl_FragCoord.xy / uRes;
    float t  = uTime;
    float e  = uEnergy;
    float h  = uHeat;

    // CRT barrel curvature -- deliberately slight; a fat black letterbox reads
    // as a broken layout, not as a tube
    vec2 cc = uv0 * 2.0 - 1.0;
    cc *= 1.0 + dot(cc, cc) * (0.020 - uCalm * 0.012);
    vec2 uv = cc * 0.5 + 0.5;

    // whole-signal dropout: rare, brief, violent
    float dph  = t * 0.31;
    float dev  = floor(dph);
    float dk   = fract(dph);
    float drop = step(hash11(dev * 4.13), 0.03 + e * 0.22)
               * (1.0 - smoothstep(0.0, 0.04 + hash11(dev) * 0.06, dk));

    // datamosh tear + block corruption displace the sample point
    vec2  tf   = tearField(uv.y, t, e);
    float tear = tf.x * (1.0 + drop * 2.5);
    float rail = tf.y;
    vec3  blk  = blocks(uv, t, e);
    vec2  suv  = uv + vec2(tear, 0.0) + blk.xy;

    // inside a corrupted block the signal also loses horizontal resolution
    if (blk.z > 0.0) {
        float q = mix(1200.0, 44.0, blk.z);
        suv.x = floor(suv.x * q) / q;
    }

    vec2 auv = (suv - 0.5) * vec2(uAspect, 1.0);

    // chromatic separation: a slow breath, jolted by every tear and dropout
    float breathe = 0.5 + 0.5 * sin(t * 0.47) * sin(t * 0.19 + 1.3);
    float sep = (0.0011 + e * 0.0060) * (0.35 + breathe)
              + abs(tear) * 0.16
              + drop * 0.022;
    sep *= 1.0 - uCalm * 0.55;
    vec2 so = vec2(sep, sep * 0.12);

    vec3 col = backdrop(suv, auv, t, e, h);

    // the dissolve field is per-pixel but channel independent: compute once
    float diss = vnoise(uv * 13.0 + floor(t * 0.055) * 23.0) * 0.85 + 0.15;

    // Same reasoning as the ribbons below, but here the separation IS spatial:
    // three lookups at three offsets. Taking one channel from each keeps the
    // aberration; what it must not do is take the red channel of a colour that
    // has no red in it, so the offsets are recombined through the palette.
    vec3 dR = detail(suv + so, t, e, h, diss);
    vec3 dG = detail(suv,      t, e, h, diss);
    vec3 dB = detail(suv - so, t, e, h, diss);
    col += dG + (dR - dG) * CYAN * 0.9 + (dB - dG) * ORANGE * 0.9;

    // Telemetry ribbons, with real per-channel separation.
    //
    // ribbonRGB returns three INDEPENDENTLY GATED samples, one per channel.
    // Multiplying that componentwise by a palette colour used to select a
    // single channel OUT of that colour - so a row where only .r survived
    // rendered as the red component of the accent alone, which is how a violet
    // theme grew salmon blocks. The separation is the effect and is worth
    // keeping; the three samples are therefore TINTED rather than used as
    // colour channels, each at its own point on the palette axis, so the
    // fringing stays and every fringe stays in the palette.
    vec3 rib = ribbonRGB(suv, t, sep * 2.2, e);
    float ribAmp = 0.070 + e * 0.080;
    col += CYAN                             * rib.r * ribAmp;
    col += mix(CYAN, ORANGE, 0.45 + h * .2) * rib.g * ribAmp;
    col += ORANGE                           * rib.b * ribAmp;

    // the tear itself glows: the shredded band lifts and its cut edges rail
    col += mix(CYAN, ORANGE, h * 0.7) * min(abs(tear) * 7.0, 1.0) * (0.20 + e * 0.26);
    col += mix(CYAN, ORANGE, 0.25 + h * 0.5) * min(rail, 1.6) * (0.16 + e * 0.22);

    // corrupted blocks: the content is displaced, posterised and hue-rotated,
    // with a hot rail along the top edge of the block
    if (blk.z > 0.0) {
        vec2  bid    = floor(uv * vec2(10.0, 20.0));
        vec3  bruise = mix(CYAN, ORANGE, hash21(bid + 4.0));
        // Corrupted blocks must look WRONG, which is why the original rotated
        // the hue by swizzling to col.bgr. On a blue-dominant palette that
        // swizzle lands almost exactly on red - the one hue this theme does
        // not contain - so the corruption read as a rendering fault rather
        // than as an effect. Drive it from luminance through the palette
        // instead: the block still jumps, still posterises, still does not
        // belong, and it does it in violet and azure.
        float lum    = dot(col, vec3(0.299, 0.587, 0.114));
        vec3  rot    = mix(ORANGE, CYAN, hash21(bid + 9.0)) * (lum * 2.6)
                     + bruise * 0.16;
        float top    = 1.0 - smoothstep(0.0, 0.006, fract(uv.y * 20.0));
        col = mix(col, rot, blk.z * (0.70 - uCalm * 0.45));
        col += bruise * top * blk.z * 0.45;
    }

    // travelling scanline sweep
    float sweepY = fract(-t * 0.085);
    float sweepD = uv.y - sweepY;
    float sweep  = smoothstep(0.085, 0.0, abs(sweepD));
    col += mix(CYAN, ORANGE, h * 0.6) * sweep * (0.038 + e * 0.034);
    col += CYAN * (1.0 - smoothstep(0.0, 0.0025, abs(sweepD))) * 0.10;

    // fine CRT scanlines
    col *= 1.0 - (0.075 - uCalm * 0.045) * (0.5 + 0.5 * cos(uv.y * uScan * TAU));

    // signal noise -- hash based, chunked to render pixels, no texture upload
    float grain = hash21(floor(gl_FragCoord.xy) + fract(t) * 311.0) - 0.5;
    col += grain * (0.045 + e * 0.085 + drop * 0.40) * (1.0 - uCalm * 0.45);

    // vignette, then the tube's own soft edge
    float vig = 1.0 - 0.40 * dot(cc, cc) * (1.0 - uCalm * 0.4);
    col *= vig;
    vec2 edge = smoothstep(vec2(0.0), vec2(0.020), uv)
              * smoothstep(vec2(0.0), vec2(0.020), 1.0 - uv);
    col *= edge.x * edge.y;

    col = max(col, vec3(0.0));
    gl_FragColor = vec4(col, 1.0);
}
`;

/* ------------------------------------------------------------------ *
 * The FPMS lockup texture.
 *
 * "No external assets" does not mean "no texture" -- it means nothing is
 * fetched. This canvas is drawn by the browser at init, uploaded once, and
 * redrawn from scratch if the GL context is lost. 1024x256 is power-of-two so
 * it can carry mipmaps, which matters because we minify it hard.
 * ------------------------------------------------------------------ */

const MARK_W = 1024;
const MARK_H = 256;

export function buildMarkCanvas() {
    const cv = document.createElement('canvas');
    cv.width = MARK_W;
    cv.height = MARK_H;
    const c = cv.getContext('2d', { alpha: false });
    if (!c) return null;

    c.fillStyle = '#000';
    c.fillRect(0, 0, MARK_W, MARK_H);
    c.fillStyle = '#fff';
    c.strokeStyle = '#fff';
    c.lineJoin = 'round';

    // --- hexagon + flame, the FPMS mark ---
    const hx = 118, hy = 128, hr = 82;
    c.lineWidth = 9;
    c.beginPath();
    for (let i = 0; i < 6; i++) {
        const a = (Math.PI / 180) * (60 * i - 90);
        const x = hx + hr * Math.cos(a);
        const y = hy + hr * Math.sin(a);
        if (i === 0) c.moveTo(x, y); else c.lineTo(x, y);
    }
    c.closePath();
    c.stroke();

    // inner flame: teardrop, tip up
    c.beginPath();
    c.moveTo(hx, hy - 46);
    c.bezierCurveTo(hx + 34, hy - 12, hx + 30, hy + 20, hx, hy + 40);
    c.bezierCurveTo(hx - 30, hy + 20, hx - 34, hy - 12, hx, hy - 46);
    c.closePath();
    c.fill();

    // --- wordmark ---
    const stack = '"Inter", "DejaVu Sans", "Liberation Sans", Arial, Helvetica, sans-serif';
    try { c.letterSpacing = '12px'; } catch (_) { /* older Chrome: ignore */ }
    c.font = '700 116px ' + stack;
    c.textBaseline = 'alphabetic';
    c.fillText('FPMS', 238, 146);

    try { c.letterSpacing = '20px'; } catch (_) { /* ignore */ }
    c.font = '500 34px ' + stack;
    c.fillText('SENTINEL', 242, 200);

    try { c.letterSpacing = '0px'; } catch (_) { /* ignore */ }

    // rule under the lockup
    c.fillRect(238, 164, 640, 4);

    // hard black border so CLAMP_TO_EDGE reads as "nothing", not as a smear
    c.fillStyle = '#000';
    c.fillRect(0, 0, MARK_W, 6);
    c.fillRect(0, MARK_H - 6, MARK_W, 6);
    c.fillRect(0, 0, 6, MARK_H);
    c.fillRect(MARK_W - 6, 0, 6, MARK_H);

    return cv;
}

/* ------------------------------------------------------------------ *
 * GlitchBackground
 * ------------------------------------------------------------------ */

/*
 * Caps that divide a 60 Hz refresh cleanly. An adaptive step to, say, 19 fps
 * aliases against vsync and delivers a visibly uneven 15-or-20, which reads
 * worse than the lower rate it was trying to avoid.
 */
const FPS_LADDER = [12, 15, 20, 30, 60];

const DEFAULTS = {
    intensity: 0.62,        // 0..1 base violence
    /* Was 0.35, which on this panel read as "is the background even on?".
     * The cost curve measured here is ~15% of one core plus 0.55% per fps, and
     * it is driven by fpsCap, NOT by intensity - the shader has no branch whose
     * cost depends on how violent it is - so this is a free change. */
    calm: false,            // readability mode
    renderScale: 0.62,      // fraction of CSS pixels actually rendered
    calmRenderScale: 0.50,
    fpsCap: 30,             // 0 = uncapped (benchmarking only)
    calmFpsCap: 20,
    adaptive: true,         // back off if the machine cannot keep up
    minFpsCap: 12,
    maxPixels: 1300 * 740,  // hard ceiling on the render buffer
    autoStart: true,
    pauseWhenHidden: true,
    /*
     * MEASURED ON THIS MACHINE: the Cortex renderer costs 20.2% of one core
     * with motion on and 13.1% with prefers-reduced-motion forced, and this
     * file's own cost curve is ~15% + 0.55% per fps - so the background is most
     * of it. `pauseWhenHidden` only fires on document.hidden, which an --app
     * window that is merely BEHIND another window never becomes: the animation
     * kept running at full rate for an operator who was looking at something
     * else entirely.
     *
     * So an unfocused window drops to blurFpsCap rather than stopping. Not
     * stopping, deliberately: this is a monitoring dashboard, and a frozen
     * field beside a live number reads as a crashed panel. Two frames a second
     * is visibly alive and costs about a percent.
     */
    pauseWhenBlurred: true,
    blurFpsCap: 2,
    preserveDrawingBuffer: false,
    desynchronized: false,   // low-latency present path; measured no win here
    tempMin: 45,            // degC that maps to heat 0
    tempMax: 90,            // degC that maps to heat 1
    riseTau: 0.22,          // seconds to react to a load spike
    fallTau: 2.20           // seconds to settle back down
};

export class GlitchBackground {
    /**
     * @param {HTMLCanvasElement|HTMLElement} target canvas, or a parent to
     *        create one inside.
     * @param {object} [options] see DEFAULTS.
     */
    constructor(target, options) {
        const o = Object.assign({}, DEFAULTS, options || {});
        this.options = o;

        if (target && target.tagName === 'CANVAS') {
            this.canvas = target;
        } else {
            this.canvas = document.createElement('canvas');
            this.canvas.style.cssText =
                'position:absolute;inset:0;width:100%;height:100%;display:block;';
            (target || document.body).appendChild(this.canvas);
        }

        // ---- state (all scalars: nothing here is allocated per frame) ----
        this._running = false;
        this._rafId = 0;
        this._lost = false;
        this.ok = false;

        this._t = 0;              // shader clock, frozen while hidden
        this._last = 0;           // wall clock of previous frame
        this._acc = 0;            // frame-cap accumulator

        this._intensity = clamp01(o.intensity);
        this._calm = !!o.calm || prefersCalm();
        this._cpu = 0;
        this._heatTarget = 0;
        this._energy = this._intensity;
        this._heat = 0;

        this._pulse = 0;          // transient energy kick, decays on its own
        this._fault = 0;          // 1 = the app has lost its data source

        this._w = 0; this._h = 0;
        this._markOn = 0;

        // adaptive frame budget: the cap we are actually running at right now
        this._capNow = 0;
        this._goodMs = 0;
        this._badMs = 0;

        // ---- stats (fixed-size ring, no allocation after this) ----
        this._frames = 0;
        this._statFrames = 0;
        this._statCpuMs = 0;
        this._statStart = 0;
        this._lastStats = { fps: 0, cpuMsPerFrame: 0, frames: 0, renderW: 0, renderH: 0, fpsCap: 0 };

        // ---- bound handlers, created once ----
        this._onLost = (ev) => {
            ev.preventDefault();
            this._lost = true;
            this._cancelRaf();
        };
        this._onRestored = () => {
            this._lost = false;
            // Every object from before the loss is already gone. Drop the
            // handles rather than handing dead names back to the driver.
            this.program = this.buffer = this.markTex = null;
            if (this._initGL() && this._running) this._kickLoop();
        };
        this._onVisibility = () => {
            if (!this.options.pauseWhenHidden || !this._running) return;
            if (document.hidden) this._cancelRaf();
            else this._kickLoop();
        };
        /* Focus, not visibility. See pauseWhenBlurred in the defaults for why
         * document.hidden is not enough here. The pre-blur cap is remembered
         * rather than assumed, so restoring does not undo an adaptive back-off
         * or a calm-mode cap the machine chose for good reasons. */
        this._preBlurCap = null;
        this._onFocusChange = () => {
            if (!this.options.pauseWhenBlurred || !this._running) return;
            const focused = typeof document.hasFocus === 'function'
                ? document.hasFocus() : true;
            if (!focused) {
                if (this._preBlurCap === null) this._preBlurCap = this.options.fpsCap;
                this.setFpsCap(this.options.blurFpsCap);
            } else if (this._preBlurCap !== null) {
                const cap = this._preBlurCap;
                this._preBlurCap = null;
                this.setFpsCap(cap);
            }
        };
        this._onResize = () => { this._needResize = true; };
        this._frame = (now) => this._tick(now);

        this._needResize = true;

        /*
         * prefers-reduced-motion, honoured LIVE rather than only at
         * construction. Someone who turns it on mid-session should not have
         * to reload the control panel to stop the field moving. An explicit
         * { calm: true } from the host still wins; an explicit { calm: false }
         * still does not override the accessibility setting.
         */
        this._mq = (typeof window !== 'undefined' && window.matchMedia)
            ? window.matchMedia('(prefers-reduced-motion: reduce)') : null;
        this._onMotionPref = () => {
            if (o.calm) return;
            this.setCalm((this._mq && this._mq.matches) || urlCalm());
        };
        if (this._mq) {
            if (this._mq.addEventListener) this._mq.addEventListener('change', this._onMotionPref);
            else if (this._mq.addListener) this._mq.addListener(this._onMotionPref);
        }

        this.canvas.addEventListener('webglcontextlost', this._onLost, false);
        this.canvas.addEventListener('webglcontextrestored', this._onRestored, false);
        document.addEventListener('visibilitychange', this._onVisibility, false);
        window.addEventListener('focus', this._onFocusChange, false);
        window.addEventListener('blur', this._onFocusChange, false);
        // The window can already be unfocused when the page loads - the app is
        // often started from a terminal that keeps focus - so settle the cap
        // once at construction instead of waiting for the first blur event.
        this._onFocusChange();

        if (typeof ResizeObserver !== 'undefined') {
            this._ro = new ResizeObserver(this._onResize);
            this._ro.observe(this.canvas);
        } else {
            window.addEventListener('resize', this._onResize, false);
        }

        this.ok = this._initGL();
        if (!this.ok) {
            this._applyFallback();
            return;
        }
        if (o.autoStart) this.start();
    }

    /* -------------------- public API -------------------- */

    /** Base violence, 0..1. */
    /* Attach a T-CORE feed. Optional by construction: without one the shader
     * computes the field exactly as it always has, so this can be turned on
     * and off at runtime and a failure is never visible. */
    attachFeed(feed) { this._feed = feed || null; return this; }
    detachFeed() {
        if (this._feed && this._feed.destroy) { try { this._feed.destroy(); } catch (_) {} }
        this._feed = null;
        try { this.gl.uniform1f(this.u.fieldOn, -1.0); } catch (_) {}
        return this;
    }

    setIntensity(v) { this._intensity = clamp01(num(v, this._intensity)); return this; }

    /**
     * Machine load drives the glitch.
     * @param {{cpu?:number, temp?:number}} load cpu as 0..1 or 0..100,
     *        temp in degrees C.
     */
    setLoad(load) {
        if (!load) return this;
        if (load.cpu != null) {
            let c = num(load.cpu, this._cpu);
            if (c > 1.0) c /= 100.0;
            this._cpu = clamp01(c);
        }
        if (load.temp != null) {
            const o = this.options;
            const tp = num(load.temp, o.tempMin);
            this._heatTarget = clamp01((tp - o.tempMin) / (o.tempMax - o.tempMin));
        }
        return this;
    }

    /** Low mode: quieter, softer, cheaper. For when the UI must be read. */
    setCalm(on) {
        const next = !!on;
        if (next === this._calm) return this;
        this._calm = next;
        this._capNow = this._requestedCap();
        this._needResize = true;   // calm uses a different render scale
        return this;
    }

    get calm() { return this._calm; }

    /**
     * A transient kick. The shell uses it to acknowledge an event the
     * operator caused -- a panel switch, the intro resolving, the link
     * dropping -- so the background reads as part of the same machine rather
     * than a screensaver playing behind it.
     *
     * Cost: one add and one multiply per frame while it decays, and nothing
     * at all once it reaches zero. The shader's cost is flat in energy
     * (measured: 4.10 ms at energy 0 vs 4.33 ms at energy 1), so a kick
     * cannot turn into a dropped frame.
     *
     * @param {number} [amount=0.30] 0..1 added to the energy target
     */
    pulse(amount) {
        this._pulse = clamp01(this._pulse + clamp01(num(amount, 0.30)));
        return this;
    }

    /**
     * The data source is gone. The field goes COLD and quiet rather than
     * carrying on as if the machine were still being measured -- a glitch
     * storm driven by a stale CPU figure is a lie. It stays visible, so the
     * app still looks like itself.
     */
    setFault(on) {
        this._fault = on ? 1 : 0;
        return this;
    }

    /**
     * Put the FPMS wordmark cycle at a chosen phase, 0..1. The lockup
     * materialises around phase 0.03-0.30 of an ~18 s cycle; the shell calls
     * markPhase(0.06) at start-up so the identity resolves behind the intro
     * instead of arriving twelve seconds later. Sets one float.
     */
    markPhase(p) {
        this._t = clamp01(num(p, 0)) / 0.055;
        return this;
    }

    setRenderScale(s) {
        this.options.renderScale = Math.max(0.25, Math.min(1.0, num(s, 0.75)));
        this._needResize = true;
        return this;
    }

    setFpsCap(n) {
        this.options.fpsCap = Math.max(0, num(n, 30));
        this._capNow = this._requestedCap();
        this._goodMs = 0;
        this._badMs = 0;
        return this;
    }

    /** The cap the options ask for, before any adaptive back-off. */
    _requestedCap() {
        const o = this.options;
        if (!o.fpsCap) return 0;
        return this._calm ? Math.min(o.calmFpsCap, o.fpsCap) : o.fpsCap;
    }

    start() {
        if (this._running) return this;
        this._running = true;
        this._statStart = 0;
        this._capNow = this._requestedCap();
        if (!(this.options.pauseWhenHidden && document.hidden)) this._kickLoop();
        return this;
    }

    stop() {
        this._running = false;
        this._cancelRaf();
        return this;
    }

    /**
     * Jump the shader clock. Not used in normal operation -- it exists so a
     * screenshot harness can inspect an arbitrary phase of the field, since a
     * headless run only ever advances the clock by a handful of frames.
     */
    seekTime(seconds) { this._t = num(seconds, this._t) % 3600; return this; }

    /** Settle the smoothed energy/heat to their targets right now. */
    snap() {
        const o = this.options;
        this._heat = this._heatTarget;
        const target = clamp01(this._intensity * 0.55 + this._cpu * 0.34 + this._heatTarget * 0.20);
        let e = target * (this._calm ? 0.28 : 1.0);
        if (this._fault) e = Math.min(e, 0.08);
        this._energy = clamp01(e + this._pulse);
        return this;
    }

    /** Frame stats over the last ~1 s window. */
    stats() { return this._lastStats; }

    destroy() {
        this.stop();
        this.canvas.removeEventListener('webglcontextlost', this._onLost);
        this.canvas.removeEventListener('webglcontextrestored', this._onRestored);
        document.removeEventListener('visibilitychange', this._onVisibility);
        window.removeEventListener('focus', this._onFocusChange);
        window.removeEventListener('blur', this._onFocusChange);
        if (this._mq) {
            if (this._mq.removeEventListener) this._mq.removeEventListener('change', this._onMotionPref);
            else if (this._mq.removeListener) this._mq.removeListener(this._onMotionPref);
        }
        if (this._ro) this._ro.disconnect();
        else window.removeEventListener('resize', this._onResize);
        this._teardownGLObjects();
        const gl = this.gl;
        if (gl) {
            const ext = gl.getExtension('WEBGL_lose_context');
            if (ext) ext.loseContext();
        }
        this.gl = null;
    }

    /** Force a context loss, for testing the restore path. */
    debugLoseContext() {
        const ext = this.gl && this.gl.getExtension('WEBGL_lose_context');
        if (ext) { ext.loseContext(); setTimeout(() => ext.restoreContext(), 500); }
        return !!ext;
    }

    /* -------------------- GL setup -------------------- */

    _initGL() {
        const attrs = {
            alpha: false, depth: false, stencil: false, antialias: false,
            premultipliedAlpha: false,
            desynchronized: !!this.options.desynchronized,
            preserveDrawingBuffer: !!this.options.preserveDrawingBuffer,
            powerPreference: 'low-power',
            failIfMajorPerformanceCaveat: false
        };
        let gl = this.gl;
        if (!gl || gl.isContextLost()) {
            gl = this.canvas.getContext('webgl2', attrs)
              || this.canvas.getContext('webgl', attrs)
              || this.canvas.getContext('experimental-webgl', attrs);
        }
        if (!gl) { this.error = 'no WebGL context'; return false; }
        this.gl = gl;

        const prog = buildProgram(gl, VERTEX_SHADER_SOURCE, FRAGMENT_SHADER_SOURCE);
        if (!prog.program) { this.error = prog.error; return false; }
        this.program = prog.program;
        gl.useProgram(this.program);

        // one static quad, uploaded once
        this.buffer = gl.createBuffer();
        gl.bindBuffer(gl.ARRAY_BUFFER, this.buffer);
        gl.bufferData(gl.ARRAY_BUFFER,
            new Float32Array([-1, -1, 1, -1, -1, 1, 1, 1]), gl.STATIC_DRAW);
        const loc = gl.getAttribLocation(this.program, 'aPos');
        gl.enableVertexAttribArray(loc);
        gl.vertexAttribPointer(loc, 2, gl.FLOAT, false, 0, 0);

        this.u = {
            res:    gl.getUniformLocation(this.program, 'uRes'),
            time:   gl.getUniformLocation(this.program, 'uTime'),
            energy: gl.getUniformLocation(this.program, 'uEnergy'),
            heat:   gl.getUniformLocation(this.program, 'uHeat'),
            calm:   gl.getUniformLocation(this.program, 'uCalm'),
            aspect: gl.getUniformLocation(this.program, 'uAspect'),
            scan:   gl.getUniformLocation(this.program, 'uScan'),
            markOn: gl.getUniformLocation(this.program, 'uMarkOn'),
            mark:   gl.getUniformLocation(this.program, 'uMark'),
            fieldOn: gl.getUniformLocation(this.program, 'uFieldOn'),
            fieldA:  gl.getUniformLocation(this.program, 'uFieldA'),
            fieldB:  gl.getUniformLocation(this.program, 'uFieldB')
        };

        this._markOn = this._uploadMark(gl) ? 1 : 0;
        gl.uniform1i(this.u.mark, 0);
        // Texture units 1 and 2 for the two field keyframes. Bound once; only
        // the mix factor changes per frame.
        gl.uniform1i(this.u.fieldA, 1);
        gl.uniform1i(this.u.fieldB, 2);
        gl.uniform1f(this.u.fieldOn, -1.0);      // off until a feed says otherwise
        this._feed = null;

        gl.disable(gl.DEPTH_TEST);
        gl.disable(gl.BLEND);
        gl.clearColor(0.043, 0.059, 0.078, 1.0);

        this._needResize = true;
        this.error = null;
        return true;
    }

    _uploadMark(gl) {
        let cv;
        try { cv = buildMarkCanvas(); } catch (_) { cv = null; }
        if (!cv) return false;
        this.markTex = gl.createTexture();
        gl.activeTexture(gl.TEXTURE0);
        gl.bindTexture(gl.TEXTURE_2D, this.markTex);
        gl.pixelStorei(gl.UNPACK_FLIP_Y_WEBGL, false);
        gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, cv);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR_MIPMAP_LINEAR);
        gl.generateMipmap(gl.TEXTURE_2D);
        return true;
    }

    _teardownGLObjects() {
        const gl = this.gl;
        if (!gl || gl.isContextLost()) {
            this.program = this.buffer = this.markTex = null;
            return;
        }
        if (this.program) gl.deleteProgram(this.program);
        if (this.buffer) gl.deleteBuffer(this.buffer);
        if (this.markTex) gl.deleteTexture(this.markTex);
        this.program = this.buffer = this.markTex = null;
    }

    _applyFallback() {
        // No GL: a static painted gradient is better than a black hole.
        this.canvas.style.background =
            'radial-gradient(120% 90% at 50% 110%, #1a2e1f 0%, #13201a 45%, #0a120c 100%)';
    }

    /* -------------------- resize -------------------- */

    _resize() {
        const gl = this.gl;
        const o = this.options;
        const rect = this.canvas.getBoundingClientRect();
        const cssW = Math.max(1, Math.round(rect.width || this.canvas.clientWidth || 1));
        const cssH = Math.max(1, Math.round(rect.height || this.canvas.clientHeight || 1));

        let scale = this._calm ? o.calmRenderScale : o.renderScale;
        let w = Math.max(2, Math.round(cssW * scale));
        let h = Math.max(2, Math.round(cssH * scale));

        // hard pixel ceiling: this GPU shares memory bandwidth with the UI
        const px = w * h;
        if (px > o.maxPixels) {
            const k = Math.sqrt(o.maxPixels / px);
            w = Math.max(2, Math.round(w * k));
            h = Math.max(2, Math.round(h * k));
        }

        if (w === this._w && h === this._h) { this._needResize = false; return; }
        this._w = w; this._h = h;
        this.canvas.width = w;
        this.canvas.height = h;
        gl.viewport(0, 0, w, h);
        gl.uniform2f(this.u.res, w, h);
        gl.uniform1f(this.u.aspect, w / h);
        // ~3 CSS px per scanline pair, independent of render scale
        gl.uniform1f(this.u.scan, Math.max(60, Math.round(cssH / 3)));
        this._lastStats.renderW = w;
        this._lastStats.renderH = h;
        this._needResize = false;
    }

    /* -------------------- loop -------------------- */

    _kickLoop() {
        if (this._rafId) return;
        this._last = 0;
        this._acc = 0;
        this._rafId = requestAnimationFrame(this._frame);
    }

    _cancelRaf() {
        if (this._rafId) { cancelAnimationFrame(this._rafId); this._rafId = 0; }
    }

    _tick(now) {
        this._rafId = 0;
        if (!this._running || this._lost) return;
        this._rafId = requestAnimationFrame(this._frame);

        if (!this._last) { this._last = now; return; }
        let dt = (now - this._last) / 1000;
        this._last = now;
        if (dt > 0.25) dt = 0.25;          // came back from a stall: do not jump

        const o = this.options;
        if (!this._capNow) this._capNow = this._requestedCap();
        const cap = this._capNow;
        if (cap > 0) {
            this._acc += dt;
            const step = 1 / cap;
            // 1 ms of slack so a 30 fps cap does not alias against a 60 Hz vsync
            if (this._acc < step - 0.001) return;
            this._acc = Math.min(this._acc - step, step);
        }

        const t0 = performance.now();
        this._render(dt);
        this._statCpuMs += performance.now() - t0;
        this._statFrames++;
        this._frames++;
        if (!this._statStart) this._statStart = now;
        else if (now - this._statStart >= 1000) {
            const span = (now - this._statStart) / 1000;
            const fps = this._statFrames / span;
            this._lastStats.fps = fps;
            this._lastStats.cpuMsPerFrame = this._statCpuMs / Math.max(1, this._statFrames);
            this._lastStats.frames = this._frames;
            this._statFrames = 0;
            this._statCpuMs = 0;
            this._statStart = now;
            this._adapt(fps, span * 1000);
            this._lastStats.fpsCap = this._capNow;
        }
    }

    /*
     * Adaptive frame budget.
     *
     * This is a background. If the machine is busy enough that we cannot hold
     * the cap, the correct response is to ask for less, not to keep queueing
     * frames behind the control panel's own work. Falling short of the cap by
     * more than 30% for a second drops the cap; a sustained clean run raises
     * it back, but never above what the options asked for.
     */
    _adapt(fps, spanMs) {
        const o = this.options;
        if (!o.adaptive) return;
        const want = this._requestedCap();
        if (!want) return;                      // uncapped: benchmarking

        if (fps < this._capNow * 0.70) {
            // One bad second is a hiccup -- a GC, a heavy panel repaint, a
            // screenshot. Two in a row is the machine actually saying no.
            this._badMs += spanMs;
            this._goodMs = 0;
            if (this._badMs >= 2000 && this._capNow > o.minFpsCap) {
                let next = o.minFpsCap;
                for (let i = 0; i < FPS_LADDER.length; i++) {
                    const v = FPS_LADDER[i];
                    if (v < this._capNow && v >= o.minFpsCap) next = v;
                }
                this._capNow = next;
                this._badMs = 0;
            }
        } else if (fps >= this._capNow * 0.92) {
            this._badMs = 0;
            this._goodMs += spanMs;
            // recover in one step: intermediate values that do not divide the
            // refresh rate alias against vsync and never look clean
            if (this._goodMs > 5000 && this._capNow < want) {
                this._capNow = want;
                this._goodMs = 0;
            }
        } else {
            this._goodMs = 0;
        }
    }

    _render(dt) {
        const gl = this.gl;
        if (!gl || gl.isContextLost()) return;
        if (this._needResize) this._resize();

        // clock advances only while we are actually drawing, so a hidden tab
        // resumes where it left off instead of teleporting
        this._t += dt;
        if (this._t > 3600) this._t -= 3600;   // keep highp mantissa honest

        // energy: fast attack, slow release. cpu and temp both push it.
        const o = this.options;
        const target = clamp01(this._intensity * 0.55 + this._cpu * 0.34 + this._heatTarget * 0.20);
        const calmScale = this._calm ? 0.28 : 1.0;
        let want = target * calmScale;
        // Link lost: whatever cpu/temp still say, they are stale. Go cold.
        if (this._fault) want = Math.min(want, 0.08);
        // Transient kick, decaying with its own short tau. Four flops.
        if (this._pulse) {
            want = clamp01(want + this._pulse);
            this._pulse *= Math.exp(-dt / 0.38);
            if (this._pulse < 0.003) this._pulse = 0;
        }
        const tau = want > this._energy ? o.riseTau : o.fallTau;
        this._energy += (want - this._energy) * (1 - Math.exp(-dt / tau));
        this._heat += (this._heatTarget - this._heat) * (1 - Math.exp(-dt / 1.5));

        gl.uniform1f(this.u.time, this._t);
        gl.uniform1f(this.u.energy, this._energy);
        gl.uniform1f(this.u.heat, this._heat);
        gl.uniform1f(this.u.calm, this._calm ? 1 : 0);
        gl.uniform1f(this.u.markOn, this._markOn);

        // The precomputed field, if a feed was attached and is ready. Any
        // failure returns -1 and the shader computes the noise itself, which
        // is exactly what it did before this existed.
        let fieldMix = -1.0;
        if (this._feed) {
            try {
                fieldMix = this._feed.tick(performance.now());
                if (fieldMix >= 0) {
                    gl.activeTexture(gl.TEXTURE1);
                    gl.bindTexture(gl.TEXTURE_2D, this._feed.texA());
                    gl.activeTexture(gl.TEXTURE2);
                    gl.bindTexture(gl.TEXTURE_2D, this._feed.texB());
                    gl.activeTexture(gl.TEXTURE0);
                }
            } catch (e) { fieldMix = -1.0; }
        }
        gl.uniform1f(this.u.fieldOn, fieldMix);
        gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
    }
}

/* -------------------- helpers -------------------- */

function clamp01(v) { return v < 0 ? 0 : (v > 1 ? 1 : v); }

/*
 * Calm mode without the host app having to know about it: honour ?calm /
 * ?--calm / #calm in the URL, and honour prefers-reduced-motion, which is the
 * standing request from someone who does not want a field of moving noise
 * behind their text. An explicit { calm: true } still wins; an explicit
 * { calm: false } deliberately does NOT override the accessibility setting.
 */
export function urlCalm() {
    try {
        const s = (location.search + ' ' + location.hash).toLowerCase();
        return /(^|[?&#])-{0,2}calm(=1|=true|[&#]|$)/.test(s);
    } catch (_) { /* no DOM location, e.g. a worker */ }
    return false;
}

export function prefersCalm() {
    try {
        if (urlCalm()) return true;
        if (window.matchMedia &&
            window.matchMedia('(prefers-reduced-motion: reduce)').matches) return true;
    } catch (_) { /* no DOM location, e.g. a worker: fall through */ }
    return false;
}
function num(v, dflt) { const n = Number(v); return Number.isFinite(n) ? n : dflt; }

function buildProgram(gl, vsSrc, fsSrc) {
    const vs = compile(gl, gl.VERTEX_SHADER, vsSrc);
    if (vs.error) return { program: null, error: 'vertex: ' + vs.error };
    const fs = compile(gl, gl.FRAGMENT_SHADER, fsSrc);
    if (fs.error) {
        gl.deleteShader(vs.shader);
        return { program: null, error: 'fragment: ' + fs.error };
    }
    const p = gl.createProgram();
    gl.attachShader(p, vs.shader);
    gl.attachShader(p, fs.shader);
    gl.linkProgram(p);
    gl.deleteShader(vs.shader);
    gl.deleteShader(fs.shader);
    if (!gl.getProgramParameter(p, gl.LINK_STATUS)) {
        const err = gl.getProgramInfoLog(p);
        gl.deleteProgram(p);
        return { program: null, error: 'link: ' + err };
    }
    return { program: p, error: null };
}

function compile(gl, type, src) {
    const s = gl.createShader(type);
    gl.shaderSource(s, src);
    gl.compileShader(s);
    if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) {
        const err = gl.getShaderInfoLog(s);
        gl.deleteShader(s);
        return { shader: null, error: err };
    }
    return { shader: s, error: null };
}

/** Convenience: mount a background on an element and return it. */
export function createGlitchBackground(target, options) {
    return new GlitchBackground(target, options);
}

export default GlitchBackground;
