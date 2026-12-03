/*
 * tcorefeed.js - feed the storage-resident field to the GPU as a texture.
 *
 * WHY THIS EXISTS
 * ---------------
 * The background shader computes fbm noise per pixel per frame. That field has
 * already been computed ONCE by the storage engine and sits in locked RAM, so
 * the shader can sample it instead of doing the arithmetic again 900,000 times
 * a frame.
 *
 * THE APC IDEA, WITH THE LERP PUT WHERE IT IS FREE
 * ------------------------------------------------
 * Fetching a plane costs ~13 ms over HTTP, so fetching one per frame would be
 * far worse than computing the noise. Instead only every Nth phase is fetched
 * - a keyframe - and the shader interpolates between the two it holds. That
 * interpolation costs ~65 ms on the CPU and is FREE on the GPU: it is one mix()
 * in the fragment shader, which the hardware does anyway for every texel it
 * filters.
 *
 * So the expensive half runs once at build time, the cheap half runs on the
 * GPU, and the network carries one plane every N frames instead of every frame.
 *
 * IT MUST NEVER BREAK THE BACKGROUND. If the engine is not installed, the
 * endpoint 503s, or a fetch fails, this reports notReady and the shader keeps
 * computing noise exactly as before. A decoration that can take the screen out
 * is not worth having.
 */

export const VERSION = '1.0.0';

const ENDPOINT = '/api/tcore/frame';

export function createFeed(gl, opts = {}) {
  const stride = Math.max(1, opts.stride | 0 || 8);   // phases between keyframes
  const fps = Math.max(1, opts.phasesPerSecond || 12);
  let phases = 0, w = 0, h = 0;
  let ready = false, failed = '';
  let texA = null, texB = null;
  let idxA = -1, idxB = -1;
  let inflight = false;
  let t0 = 0;

  function makeTex() {
    const t = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, t);
    // LINEAR so the GPU filters between texels for free, CLAMP so the edges
    // do not wrap into each other.
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
    return t;
  }

  async function fetchPlane(phase) {
    const r = await fetch(ENDPOINT + '?phase=' + phase, { cache: 'default' });
    if (!r.ok) throw new Error('HTTP ' + r.status);
    const pw = parseInt(r.headers.get('X-FPMS-Width') || '0', 10);
    const ph = parseInt(r.headers.get('X-FPMS-Height') || '0', 10);
    const np = parseInt(r.headers.get('X-FPMS-Phases') || '0', 10);
    const buf = new Uint8Array(await r.arrayBuffer());
    if (!pw || !ph || buf.length !== pw * ph) {
      throw new Error('plane is ' + buf.length + ' bytes, header says '
                      + pw + 'x' + ph);
    }
    w = pw; h = ph; phases = np || phases;
    return buf;
  }

  function upload(tex, data) {
    gl.bindTexture(gl.TEXTURE_2D, tex);
    // UNPACK_ALIGNMENT 1: an 8-bit texture whose width is not a multiple of 4
    // is read with the wrong stride at the default of 4, and the image shears.
    gl.pixelStorei(gl.UNPACK_ALIGNMENT, 1);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.LUMINANCE, w, h, 0,
                  gl.LUMINANCE, gl.UNSIGNED_BYTE, data);
  }

  async function ensureKeyframes(kA) {
    if (inflight) return;
    inflight = true;
    try {
      if (!texA) { texA = makeTex(); texB = makeTex(); }
      if (idxA !== kA) {
        const a = await fetchPlane(kA * stride);
        upload(texA, a); idxA = kA;
      }
      const kB = kA + 1;
      if (idxB !== kB) {
        const b = await fetchPlane((kB * stride) % Math.max(1, phases || 1));
        upload(texB, b); idxB = kB;
      }
      ready = true; failed = '';
    } catch (e) {
      failed = String(e && e.message ? e.message : e);
      ready = false;
    } finally {
      inflight = false;
    }
  }

  return {
    get ready() { return ready; },
    get error() { return failed; },
    get size() { return { w, h, phases, stride }; },
    texA: () => texA,
    texB: () => texB,

    /* Call once per frame. Returns the mix factor between the two keyframes,
     * and quietly starts fetching the next pair when the phase moves on. */
    tick(nowMs) {
      if (!t0) t0 = nowMs;
      const phase = ((nowMs - t0) / 1000) * fps;
      const kA = Math.floor(phase / stride);
      const mix = (phase / stride) - kA;
      ensureKeyframes(kA);
      return ready ? mix : -1;      // -1 = not ready, keep computing noise
    },

    destroy() {
      if (texA) gl.deleteTexture(texA);
      if (texB) gl.deleteTexture(texB);
      texA = texB = null; ready = false;
    },
  };
}

export default { createFeed, VERSION };
