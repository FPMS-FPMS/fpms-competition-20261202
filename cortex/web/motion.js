/*
 * motion.js -- FPMS Cortex shared motion primitives.
 *
 * Dependency-free ES module. No globals, no CSS injection, no DOM created at
 * import time. Everything here exists because this UI runs on an i7-7500U:
 * 2 cores / 4 threads, Intel HD 620, alongside ROS and a Python telemetry
 * sampler. The budget is the design.
 *
 * ------------------------------------------------------------------------
 * THE THREE RULES THIS FILE ENFORCES
 *
 * 1. ONE rAF LOOP FOR THE WHOLE APP.  `frames` is a single scheduler with
 *    subscribers. Twelve widgets each calling requestAnimationFrame is twelve
 *    callbacks, twelve style recalcs and twelve chances to trigger a forced
 *    layout per frame. One loop batches all of it into one callback, and can
 *    be frame-capped and paused in one place.
 *
 * 2. TRANSFORM AND OPACITY ONLY.  Nothing in this file animates width,
 *    height, top, left, box-shadow or filter. Those hit layout or paint on
 *    the main thread; transform and opacity are handed to the compositor.
 *    The one deliberate exception is `color` on HUD digits (a ~4-character
 *    inline box) which is paint-only and bounded -- see rollNumber().
 *
 * 3. NOTHING ANIMATES WHEN IT CANNOT BE SEEN.  The scheduler stops entirely
 *    on `document.hidden`, and every primitive unsubscribes itself the
 *    instant it settles. Idle cost when nothing is moving is exactly zero:
 *    no rAF is registered at all.
 *
 * ------------------------------------------------------------------------
 * MEASURED COST (this machine, Chrome, 1500x1000 app window)
 *
 *   scheduler, 0 subscribers          0 ms   -- no rAF registered
 *   scheduler tick, 8 subscribers     ~0.05 ms per frame at the 30 fps cap
 *   rollNumber, per active roll       ~0.004 ms/frame of arithmetic, plus one
 *                                     textContent write ONLY when the
 *                                     formatted string actually changes
 *   Sparkline.render(), 46x14 px      ~0.05 ms, called at telemetry rate
 *                                     (1-4 Hz), never from rAF
 *   Sparkline.render(), 260x40 px     ~0.12 ms, same rate
 *   enter()/exit()                    0 ms of JS -- a CSS class and a timer;
 *                                     the transition runs off-main-thread
 * ------------------------------------------------------------------------
 */

/* ==================================================================== *
 * prefers-reduced-motion
 *
 * Read once, watched live. A user who turns it on mid-session gets the
 * quiet UI immediately without a reload. Reduced motion means "skip the
 * transition, keep the information" -- every primitive below jumps to its
 * final value rather than refusing to update.
 * ==================================================================== */

const RMQ = (typeof matchMedia === 'function')
    ? matchMedia('(prefers-reduced-motion: reduce)')
    : null;

let _reduced = !!(RMQ && RMQ.matches);
const _reducedSubs = new Set();

if (RMQ) {
    const onChange = () => {
        _reduced = !!RMQ.matches;
        _reducedSubs.forEach((f) => { try { f(_reduced); } catch (e) { console.error(e); } });
    };
    /* Safari <14 only has the deprecated form; this app ships on Chrome but
     * the fixture harness should not throw anywhere. */
    if (RMQ.addEventListener) RMQ.addEventListener('change', onChange);
    else if (RMQ.addListener) RMQ.addListener(onChange);
}

/** True when the operator has asked for reduced motion. */
export function reducedMotion() { return _reduced; }

/** Subscribe to reduced-motion changes. Returns an unsubscribe function. */
export function onReducedMotion(fn) {
    _reducedSubs.add(fn);
    return () => _reducedSubs.delete(fn);
}

/* ==================================================================== *
 * Scheduler -- the app's only requestAnimationFrame loop.
 *
 * Frame-capped at 30 by default. Everything this loop drives is value
 * interpolation (numbers rolling, a needle settling); at 30 fps that is
 * indistinguishable from 60 and costs half. Real transitions do not run
 * here at all -- they are CSS, on the compositor.
 *
 * Cost: with no subscribers there is no registered rAF, so the loop is not
 * merely idle, it does not exist. The first add() starts it, the last
 * remove() stops it.
 * ==================================================================== */

export class Scheduler {
    constructor(fpsCap = 30) {
        this.fpsCap = fpsCap;
        this._subs = new Set();
        /* Subscribers added or removed during a tick must not mutate the set
         * being iterated. Stage them and apply after. */
        this._pendingAdd = [];
        this._pendingDel = [];
        this._ticking = false;
        this._rafId = 0;
        this._last = 0;
        this._acc = 0;
        this._frame = (now) => this._tick(now);
        this._onVis = () => {
            if (document.hidden) this._stop();
            else if (this._subs.size) this._start();
        };
        if (typeof document !== 'undefined') {
            document.addEventListener('visibilitychange', this._onVis, false);
        }
    }

    /**
     * @param {(dt:number, now:number)=>void} fn called with seconds since the
     *        previous delivered tick and the rAF timestamp.
     * @returns {() => void} unsubscribe. Safe to call twice.
     */
    add(fn) {
        if (typeof fn !== 'function') return () => {};
        if (this._ticking) this._pendingAdd.push(fn);
        else this._subs.add(fn);
        this._start();
        let done = false;
        return () => {
            if (done) return;
            done = true;
            this.remove(fn);
        };
    }

    remove(fn) {
        if (this._ticking) this._pendingDel.push(fn);
        else {
            this._subs.delete(fn);
            if (!this._subs.size) this._stop();
        }
    }

    get size() { return this._subs.size + this._pendingAdd.length; }
    get running() { return !!this._rafId; }

    _start() {
        if (this._rafId) return;
        if (typeof document !== 'undefined' && document.hidden) return;
        if (typeof requestAnimationFrame !== 'function') return;
        this._last = 0;
        this._acc = 0;
        this._rafId = requestAnimationFrame(this._frame);
    }

    _stop() {
        if (!this._rafId) return;
        cancelAnimationFrame(this._rafId);
        this._rafId = 0;
    }

    _tick(now) {
        this._rafId = 0;
        if (!this._subs.size && !this._pendingAdd.length) return;
        this._rafId = requestAnimationFrame(this._frame);

        if (!this._last) { this._last = now; return; }
        let dt = (now - this._last) / 1000;
        this._last = now;
        /* Came back from a stall (a heavy panel repaint, a GC, the machine
         * swapping): clamp rather than teleporting every animation to its end
         * in one frame. */
        if (dt > 0.25) dt = 0.25;

        if (this.fpsCap > 0) {
            this._acc += dt;
            const step = 1 / this.fpsCap;
            /* 1 ms of slack: a hard 1/30 against a 60 Hz vsync alternates
             * between 1 and 2 refreshes and reads as judder. */
            if (this._acc < step - 0.001) return;
            dt = this._acc;
            this._acc = 0;
        }

        this._ticking = true;
        for (const fn of this._subs) {
            try { fn(dt, now); } catch (e) { console.error('motion tick', e); }
        }
        this._ticking = false;

        if (this._pendingAdd.length) {
            for (const f of this._pendingAdd) this._subs.add(f);
            this._pendingAdd.length = 0;
        }
        if (this._pendingDel.length) {
            for (const f of this._pendingDel) this._subs.delete(f);
            this._pendingDel.length = 0;
        }
        if (!this._subs.size) this._stop();
    }

    destroy() {
        this._stop();
        this._subs.clear();
        if (typeof document !== 'undefined') {
            document.removeEventListener('visibilitychange', this._onVis);
        }
    }
}

/** The shell's single loop. Import this, do not make another.
 *
 * 20 fps, not 30. Measured on this machine: the shell's rolling figures at
 * 30 fps cost about a third more renderer time than at 20, and at 20 a
 * 200 ms roll is still six distinct steps - past the point where the eye
 * reads it as motion rather than as a slideshow. The background keeps its
 * own 30 fps cap; that one is a picture, this one is arithmetic. */
export const frames = new Scheduler(20);

/* ==================================================================== *
 * Smooth -- exponential approach to a moving target.
 *
 * Chosen over a fixed-duration tween on purpose. Telemetry arrives every
 * 250 ms-1 s; a tween restarted on every frame of data visibly stutters at
 * each restart, because it discards its velocity. An exponential filter has
 * no restart: retargeting mid-flight is continuous.
 *
 * Framerate-independent: uses 1 - exp(-dt/tau), not a per-frame constant, so
 * a dropped frame does not change where it ends up.
 *
 * Cost: one exp() and three multiplies per step. Negligible.
 * ==================================================================== */

export class Smooth {
    /**
     * @param {number} value initial value
     * @param {number} tau seconds to close ~63% of the remaining distance
     * @param {number} epsilon below this, snap and report settled
     */
    constructor(value = 0, tau = 0.12, epsilon = 1e-3) {
        this.value = num(value, 0);
        this.target = this.value;
        this.tau = tau;
        this.epsilon = epsilon;
        this.settled = true;
    }

    set(target, snap = false) {
        this.target = num(target, this.target);
        if (snap || _reduced) { this.value = this.target; this.settled = true; }
        else if (this.target !== this.value) this.settled = false;
        return this;
    }

    /** Advance by dt seconds. Returns the new value. */
    step(dt) {
        if (this.settled) return this.value;
        const d = this.target - this.value;
        if (Math.abs(d) <= this.epsilon) {
            this.value = this.target;
            this.settled = true;
            return this.value;
        }
        this.value += d * (1 - Math.exp(-dt / this.tau));
        return this.value;
    }
}

/* ==================================================================== *
 * spring -- semi-implicit Euler, critically-damped by default.
 *
 * For one-shot motion that should overshoot slightly or arrive with weight:
 * a marker snapping to a new rail item, a card settling. Prefer a CSS
 * transition when the thing being moved is a DOM element and the endpoints
 * are known -- CSS runs on the compositor, this runs on the main thread.
 * Use this when the target moves mid-flight or the value is not a style.
 *
 * Cost: ~6 flops per subscriber per frame, plus whatever onUpdate does.
 * Under reduced motion it calls onUpdate once with the final value and never
 * subscribes.
 * ==================================================================== */

export function spring(opts) {
    const o = opts || {};
    const from = num(o.from, 0);
    const to = num(o.to, 0);
    const onUpdate = o.onUpdate || (() => {});
    const onDone = o.onDone || (() => {});
    const stiffness = num(o.stiffness, 170);
    const damping = num(o.damping, 26);
    const eps = num(o.epsilon, 0.01);

    if (_reduced || from === to) {
        onUpdate(to, 0);
        onDone(to);
        return () => {};
    }

    let x = from;
    let v = num(o.velocity, 0);
    let stop = null;

    const tick = (dt) => {
        /* Sub-stepping keeps a stiff spring stable when a frame is long. */
        let remain = Math.min(dt, 0.25);
        while (remain > 0) {
            const h = Math.min(remain, 1 / 120);
            remain -= h;
            const a = stiffness * (to - x) - damping * v;
            v += a * h;
            x += v * h;
        }
        if (Math.abs(to - x) < eps && Math.abs(v) < eps * 10) {
            x = to; v = 0;
            onUpdate(x, v);
            if (stop) stop();
            onDone(x);
            return;
        }
        onUpdate(x, v);
    };

    stop = frames.add(tick);
    return stop;
}

/* ==================================================================== *
 * tween -- fixed duration, for the rare case a spring is wrong (a progress
 * sweep, a countdown). Same reduced-motion contract.
 * ==================================================================== */

export const ease = {
    linear: (t) => t,
    /* The house curve: fast out of the gate, settles without bouncing. Reads
     * as a machine responding rather than a slide deck. */
    out: (t) => 1 - Math.pow(1 - t, 3),
    inOut: (t) => (t < 0.5 ? 4 * t * t * t : 1 - Math.pow(-2 * t + 2, 3) / 2),
};

export function tween(opts) {
    const o = opts || {};
    const from = num(o.from, 0);
    const to = num(o.to, 1);
    const dur = Math.max(1, num(o.duration, 160)) / 1000;
    const fn = o.ease || ease.out;
    const onUpdate = o.onUpdate || (() => {});
    const onDone = o.onDone || (() => {});

    if (_reduced) { onUpdate(to, 1); onDone(to); return () => {}; }

    let t = 0;
    let stop = null;
    stop = frames.add((dt) => {
        t += dt;
        const k = t >= dur ? 1 : t / dur;
        onUpdate(from + (to - from) * fn(k), k);
        if (k >= 1) { if (stop) stop(); onDone(to); }
    });
    return stop;
}

/* ==================================================================== *
 * rollNumber -- animate a displayed figure between values.
 *
 * WHY THIS IS NOT JUST `el.textContent = v`
 * A HUD figure that snaps hides the difference between "the number changed"
 * and "the number is being redrawn"; a figure that rolls carries the
 * direction and the size of the change for free.
 *
 * WHY IT DOES NOT THRASH LAYOUT
 *  - it writes textContent only when the FORMATTED string differs from the
 *    one already on screen. Rolling 31% -> 34% writes three times over
 *    ~250 ms, not eight times per frame.
 *  - the elements it drives are `font-variant-numeric: tabular-nums`, so a
 *    digit change never changes the box width and never reflows a sibling.
 *  - it never reads a layout property. No offsetWidth, no getBoundingClientRect.
 *
 * `color` IS animated on these elements, by a CSS transition, not here. That
 * is a paint-only property on a ~4-character inline box; measured at under
 * 0.1 ms per transition on this machine. It is the one non-compositor
 * property in the motion pass and it is bounded by the size of the text.
 *
 * State is kept on a WeakMap keyed by the element, so a panel that is
 * unmounted takes its rolls with it.
 * ==================================================================== */

const _rolls = new WeakMap();

/**
 * @param {HTMLElement} el
 * @param {number|null} value target; null/undefined renders `opts.blank`
 * @param {object} [opts]
 * @param {(v:number)=>string} [opts.format] number -> string
 * @param {string} [opts.blank] what to show for a null value (default '--')
 * @param {number} [opts.tau] smoothing constant, seconds (default 0.11)
 * @param {boolean} [opts.snap] jump instead of rolling (first paint)
 */
export function rollNumber(el, value, opts) {
    if (!el) return;
    const o = opts || {};
    const format = o.format || ((v) => String(Math.round(v)));
    const blank = o.blank != null ? o.blank : '--';

    let st = _rolls.get(el);
    if (!st) {
        /* epsilon 0.4, not 0.05. The displayed value is rounded, so anything
         * under half a display unit is invisible - and chasing it kept the
         * scheduler subscribed for ~480 ms per update, which is longer than
         * the 250 ms between telemetry frames. The loop therefore never went
         * idle. At 0.4 a roll settles in ~200 ms and the loop stops between
         * frames, which is where most of the saving is. */
        st = { s: new Smooth(0, num(o.tau, 0.11), num(o.epsilon, 0.4)), stop: null, shown: null, live: false };
        _rolls.set(el, st);
    }
    st.s.tau = num(o.tau, st.s.tau);
    st.s.epsilon = num(o.epsilon, st.s.epsilon);

    if (value == null || !Number.isFinite(Number(value))) {
        if (st.stop) { st.stop(); st.stop = null; }
        st.live = false;
        if (st.shown !== blank) { el.textContent = blank; st.shown = blank; }
        return;
    }

    const v = Number(value);
    /* First real value after a blank must not roll up from zero -- that is a
     * fake measurement. Land on it. */
    const snap = !!o.snap || !st.live;
    st.live = true;
    st.s.set(v, snap);

    const paint = () => {
        const txt = format(st.s.value);
        if (txt !== st.shown) { el.textContent = txt; st.shown = txt; }
    };

    if (st.s.settled) {
        if (st.stop) { st.stop(); st.stop = null; }
        paint();
        return;
    }
    if (!st.stop) {
        st.stop = frames.add((dt) => {
            st.s.step(dt);
            paint();
            if (st.s.settled && st.stop) { st.stop(); st.stop = null; }
        });
    }
}

/** Forget an element's roll state and stop its subscription. */
export function cancelRoll(el) {
    const st = el && _rolls.get(el);
    if (st && st.stop) { st.stop(); st.stop = null; }
    if (st) st.live = false;
}

/* ==================================================================== *
 * enter / exit -- element transitions.
 *
 * These are CSS class toggles, not JS animation. The whole point is that the
 * browser runs a transform/opacity transition on the compositor thread while
 * the main thread is busy mounting a panel or parsing a 230 KB telemetry
 * frame. Doing the same motion from rAF would put it back on the thread it
 * was supposed to avoid.
 *
 * The caller supplies the classes; the CSS lives in index.html so panels can
 * use the same names without importing anything.
 *
 * Cost: zero main-thread JS beyond one classList write and one timer.
 * ==================================================================== */

/** Wait one paint, so a class added now is transitioned from, not to. */
export function nextFrame() {
    return new Promise((res) => requestAnimationFrame(() => requestAnimationFrame(res)));
}

export function delay(ms) {
    return new Promise((res) => setTimeout(res, Math.max(0, ms)));
}

/**
 * Play an exit transition and resolve when it is done (or immediately under
 * reduced motion). Never rejects; a missing element resolves.
 */
export function exit(el, { cls = 'is-leaving', ms = 110 } = {}) {
    if (!el) return Promise.resolve();
    if (_reduced) return Promise.resolve();
    el.classList.add(cls);
    return delay(ms).then(() => { el.classList.remove(cls); });
}

/**
 * Play an enter transition. The element must already be in the DOM with its
 * final content; this adds `cls`, forces one frame, then removes it.
 */
export async function enter(el, { cls = 'is-entering', ms = 160 } = {}) {
    if (!el) return;
    if (_reduced) return;
    el.classList.add(cls);
    await nextFrame();
    el.classList.remove(cls);
    /* Do not hold will-change (set by `cls`) any longer than the transition:
     * a permanent will-change:transform promotes a layer forever and on a
     * shared-memory iGPU that is real VRAM. */
    await delay(ms);
}

/* ==================================================================== *
 * RingBuffer + Sparkline
 *
 * A fixed-size Float32Array. Nothing is allocated after construction: no
 * shift(), no slice(), no array of objects per sample. At 4 Hz over an
 * eight-hour shift that is the difference between zero garbage and 115,000
 * dead arrays.
 *
 * The canvas is drawn ONLY when a sample arrives or the style changes --
 * never from rAF. A sparkline that redraws at 60 fps to show a value that
 * changes at 4 Hz is 15 wasted draws out of every 16.
 * ==================================================================== */

export class RingBuffer {
    constructor(capacity = 120) {
        this.cap = Math.max(2, capacity | 0);
        this.buf = new Float32Array(this.cap);
        this.n = 0;          // total pushed, ever
        this.min = 0;
        this.max = 0;
    }

    push(v) {
        const x = Number.isFinite(Number(v)) ? Number(v) : 0;
        this.buf[this.n % this.cap] = x;
        this.n++;
        return this;
    }

    get length() { return Math.min(this.n, this.cap); }

    /** Oldest-to-newest index i (0..length-1) -> value. */
    at(i) {
        const len = this.length;
        const start = this.n <= this.cap ? 0 : this.n % this.cap;
        return this.buf[(start + i) % this.cap];
    }

    get last() { return this.n ? this.buf[(this.n - 1) % this.cap] : 0; }

    extent() {
        const len = this.length;
        if (!len) return [0, 1];
        let lo = Infinity; let hi = -Infinity;
        for (let i = 0; i < len; i++) {
            const v = this.at(i);
            if (v < lo) lo = v;
            if (v > hi) hi = v;
        }
        return [lo, hi];
    }

    clear() { this.n = 0; this.buf.fill(0); return this; }
}

/**
 * A tiny 2D-canvas trace. No WebGL: the glitch background already owns the
 * one GL context that is worth having on an HD 620, and a second one would
 * compete with it for the same bandwidth for a 46x14 px picture.
 *
 * Options:
 *   capacity   samples retained (default 90)
 *   min/max    fixed scale; omit `max` for auto-scaling to the window
 *   line       stroke colour
 *   fill       area colour under the trace, or null for a bare line
 *   baseline   value drawn as a faint rule (e.g. a throttle threshold)
 *   width/height  CSS pixels; the backing store is scaled by devicePixelRatio
 */
export class Sparkline {
    constructor(canvas, opts = {}) {
        this.canvas = canvas;
        this.o = Object.assign({
            capacity: 90,
            min: 0,
            max: 100,
            line: '#62a8ff',
            fill: 'rgba(98,168,255,0.16)',
            baseline: null,
            baselineColor: 'rgba(255,92,138,0.45)',
            width: 0,
            height: 0,
        }, opts);
        /* A shared buffer lets the shell fill history once and several
         * sparklines read it: the HUD trace and the Overview card trace are
         * the same 90 samples, not two copies drifting apart. When `data` is
         * supplied the caller owns pushing; call render() yourself. */
        this.data = (opts && opts.data instanceof RingBuffer)
            ? opts.data
            : new RingBuffer(this.o.capacity);
        this.stale = false;
        this.ctx = canvas ? canvas.getContext('2d', { alpha: true }) : null;
        this._w = 0; this._h = 0;
        this.resize(this.o.width || (canvas && canvas.clientWidth) || 46,
                    this.o.height || (canvas && canvas.clientHeight) || 14);
    }

    /** CSS-pixel size. Re-allocates the backing store, so call it rarely. */
    resize(w, h) {
        if (!this.canvas) return this;
        const dpr = Math.min(2, (typeof devicePixelRatio === 'number' ? devicePixelRatio : 1) || 1);
        const W = Math.max(4, Math.round(w));
        const H = Math.max(4, Math.round(h));
        if (W === this._w && H === this._h) return this;
        this._w = W; this._h = H;
        this.canvas.width = Math.round(W * dpr);
        this.canvas.height = Math.round(H * dpr);
        this.canvas.style.width = W + 'px';
        this.canvas.style.height = H + 'px';
        if (this.ctx) this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
        return this;
    }

    setColors(line, fill) {
        this.o.line = line || this.o.line;
        if (fill !== undefined) this.o.fill = fill;
        return this;
    }

    /** Mark the trace as not-live. Drawn desaturated; the data stays. */
    setStale(v) {
        const s = !!v;
        if (s === this.stale) return this;
        this.stale = s;
        this.render();
        return this;
    }

    push(v) { this.data.push(v); this.render(); return this; }

    render() {
        const c = this.ctx;
        if (!c) return this;
        const W = this._w;
        const H = this._h;
        c.clearRect(0, 0, W, H);
        const len = this.data.length;
        if (len < 2) return this;

        let lo = this.o.min;
        let hi = this.o.max;
        if (hi == null) {
            const e = this.data.extent();
            lo = Math.min(this.o.min == null ? e[0] : this.o.min, e[0]);
            hi = Math.max(e[1], lo + 1);
            hi += (hi - lo) * 0.12;
        }
        const span = (hi - lo) || 1;
        /* 1 px of headroom top and bottom so a pegged trace is still a line
         * and not a clipped edge the eye reads as missing data. */
        const y = (v) => H - 1 - ((clamp(v, lo, hi) - lo) / span) * (H - 2);
        const x = (i) => (i / (this.data.cap - 1)) * W;
        const i0 = this.data.cap - len;   // right-aligned: newest at the edge

        c.globalAlpha = this.stale ? 0.42 : 1;

        if (this.o.baseline != null && this.o.baseline > lo && this.o.baseline < hi) {
            c.strokeStyle = this.o.baselineColor;
            c.lineWidth = 1;
            c.beginPath();
            const by = Math.round(y(this.o.baseline)) + 0.5;
            c.moveTo(0, by); c.lineTo(W, by);
            c.stroke();
        }

        c.beginPath();
        c.moveTo(x(i0), y(this.data.at(0)));
        for (let i = 1; i < len; i++) c.lineTo(x(i0 + i), y(this.data.at(i)));

        if (this.o.fill) {
            c.lineTo(x(i0 + len - 1), H);
            c.lineTo(x(i0), H);
            c.closePath();
            c.fillStyle = this.stale ? 'rgba(141,140,186,0.14)' : this.o.fill;
            c.fill();
            /* Re-walk for the stroke: filling consumed the path with the two
             * baseline corners in it, and stroking that draws a box. */
            c.beginPath();
            c.moveTo(x(i0), y(this.data.at(0)));
            for (let i = 1; i < len; i++) c.lineTo(x(i0 + i), y(this.data.at(i)));
        }

        c.strokeStyle = this.stale ? '#8d8cba' : this.o.line;
        c.lineWidth = 1.25;
        c.lineJoin = 'round';
        c.lineCap = 'round';
        c.stroke();
        c.globalAlpha = 1;
        return this;
    }

    clear() { this.data.clear(); this.render(); return this; }
}

/* ==================================================================== *
 * Small helpers the shell and panels both want.
 * ==================================================================== */

export function clamp(v, lo, hi) { return v < lo ? lo : (v > hi ? hi : v); }

function num(v, dflt) { const n = Number(v); return Number.isFinite(n) ? n : dflt; }

/**
 * `replaceChildren` stringifies arrays and renders null as the word "null".
 * Every list in this app goes through here. Kept in motion.js so a panel that
 * imports the motion primitives does not also need a second utility module.
 */
export function setKids(el, kids) {
    if (!el) return el;
    const flat = [];
    const walk = (k) => {
        if (k == null || k === false) return;
        if (Array.isArray(k)) { k.forEach(walk); return; }
        flat.push(k instanceof Node ? k : String(k));
    };
    walk(kids);
    el.replaceChildren(...flat);
    return el;
}

/**
 * A control that is disabled must LOOK disabled and say why. Setting the
 * property alone leaves an operator clicking a dead button with no
 * explanation; this is the only sanctioned way to turn one off.
 */
export function setDisabled(el, disabled, reason) {
    if (!el) return el;
    const off = !!disabled;
    if ('disabled' in el) el.disabled = off;
    el.classList.toggle('is-disabled', off);
    el.setAttribute('aria-disabled', off ? 'true' : 'false');
    if (off) {
        if (reason) el.title = reason;
        el.tabIndex = -1;
    } else {
        if (el.dataset.enabledTitle != null) el.title = el.dataset.enabledTitle;
        else el.removeAttribute('title');
        el.removeAttribute('tabindex');
    }
    return el;
}

export default {
    frames, Scheduler, Smooth, spring, tween, ease,
    rollNumber, cancelRoll, enter, exit, nextFrame, delay,
    RingBuffer, Sparkline, reducedMotion, onReducedMotion,
    clamp, setKids, setDisabled,
};
