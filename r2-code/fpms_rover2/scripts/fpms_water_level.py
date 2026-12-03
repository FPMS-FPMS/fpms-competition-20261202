#!/usr/bin/env python3
"""Rover 2 water level: auto-calibrating volume estimate (2026-10-26).

THE PROBLEM (measured 2026-10-25/26)
  The resistive level strip reads HIGH after the rover moves (the splashed
  strip drains for ~3 min, the reading falls ~1 count/s) and its response
  drifts over days (30 % read 1195 one evening; 20 % read 1445 the next).
  A fixed two-point calibration cannot hold, and "learn the lowest/highest
  reading ever seen" (firmware v8.1) let one 0-glitch become "empty".

THE METHOD (the tank-volume Kalman filter used for vehicle fuel tanks and
pumped tanks, e.g. US9389112B2 / US10234316B2): track the TRUE volume as the
state, move it with the KNOWN pump volumes, and treat the sensor as a noisy,
DRIFTING measurement of it.
    state      x = [V (ml in the tank), b (sensor bias, ml)]
    pumps      V += refill_ml_s * refill_s - spray_ml_s * spray_s
    measure    z = V + b          z = sensor reading AT REST, in ml
    anchor     V = given ml       (operator "the tank has N ml")
  V only changes when a pump runs, so a sensor that creeps while nothing pumps
  shows up in b, not in V. Right after a mission V is already known from the
  pump volumes - no 3 minute wait for the strip to drain.
  The pump volumes are LEARNED from the sensor itself: a window in which only
  the refill pump (or only the spray pump) ran, with an AT-REST reading before
  and after, gives one sample of ml per second.

ROS (domain 20)
  publishes /fpms/water/raw (Float64, ADC counts, 10 Hz, from waterd)
  listens   /fpms/water/raw_filtered, /fpms/water/settled  (fpms_water C++ node:
            the ROS 'filters' package - median then mean - and the quick settle
            test, used only for the very first calibration). AT REST is judged
            here: 20 min idle + under 1.5 counts/min over 10 min (see REST_*).
  publishes /fpms/water/level_ml (Float64), /fpms/water/status (String JSON)
HTTP :8088  GET /status   POST /set?ml=N  (operator anchor)
State      ~/.fpms_water_cal.json
"""
import json, math, os, threading, time, urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Float64, Bool, String

WATERD = "http://127.0.0.1:8087"
CAL_PATH = os.path.expanduser("~/.fpms_water_cal.json")
CAPACITY_ML = 100.0                 # operator 2026-10-26: "total container is 100 ml"
HTTP_PORT = 8088
R_SENSOR = 3.0 ** 2                 # settled sensor noise, ml^2
R_ANCHOR = 1.0 ** 2                 # operator anchor, ml^2
Q_BIAS_PER_H = 0.5 ** 2             # sensor offset random walk, ml^2 per hour. Was 4^2:
                                    # after a night idle the filter then put every rest
                                    # reading into the offset and never corrected V (sim)
Q_V_PER_H = 0.3 ** 2                # evaporation / small leaks, ml^2 per hour
# Before a pump's rate is learned it is only known to lie in 0..max ml/s: V moves
# by the middle of that range and its variance grows by the whole range (uniform:
# sd = max/sqrt(12), per second, fully correlated within one window), so a rest
# reading corrects V instead of being taken for sensor drift (2026-10-26 sim: an
# unmoved, "certain" V put a whole 25 ml refill into the drift).
RATE_MAX = {"spray": 4.5, "refill": 40.0}
RATE_MIN = {"spray": 0.5, "refill": 3.0}
RATE_AGREE = 2.0          # once a rate is known, a new sample more than this
                          # factor away is refused: one of the two levels it was
                          # worked out from is wrong. 2026-10-26: "56" after the
                          # refill and "35" after ONE 2 s spray taught spray
                          # 10.479 ml/s (measured 3.0) - the 56 was ~41.
# measured 2026-10-26: spray 3.0 ml/s (35 -> 17 ml over 6.0 s), refill 26 ml/s
# (17 -> 56 ml over 1.5 s of pumping) - the old refill range 0-6 sat far below it
# (spray was 3.0: the real spray is 3.0 ml/s - measured 2026-10-26, 35 -> 17 ml over
# 6.0 s - so the prior's middle, 1.5, took off half of what went out. A wider refill
# range, 10, made the simulated level worse before the refill was learned.)
# AT REST (measured 2026-10-26): after a run the strip drains with a LONG tail -
# still falling 0.15 ml/min half an hour later, and no curve fitted to the first
# 15 min predicted where it ended (all said ~1460, it read 1383 and kept going).
# So the strip is believed only AT REST: no pump and no shake for REST_IDLE_S, and
# the reading moving less than REST_SLOPE_MAX over the last REST_SLOPE_WIN_S. A
# window of pump time closes on the first rest reading after it: before/after at
# rest = that window's water, with nothing to type.
REST_IDLE_S = 20 * 60.0
REST_SLOPE_WIN_S = 600.0
REST_SLOPE_MAX = 1.5                # counts per minute (0.05 ml/min)
LONG_REST_IDLE_S = 2 * 3600.0       # a LONG rest: the drain tail is ~0.1 ml by now
                                    # (sim). Only long rests close a pump window - a
                                    # 20-min rest still holds ~1 ml of tail, which
                                    # learned the spray 25 % low in simulation.
REST_ANY_SLOPE_S = 4 * 3600.0       # idle this long = at rest whatever the slope
R_REST = 2.5 ** 2                   # a short rest reading (some tail left), ml^2
R_LONG_REST = 1.2 ** 2              # a long rest reading, ml^2
STRIP_TRUSTED = os.environ.get("FPMS_STRIP_TRUSTED", "0") == "1"
REST_MEAS_EVERY_S = 600.0           # one filter update per 10 min of rest
LEARN_MAX_AGE_S = 24 * 3600.0       # a rest reading stays a valid "before" this long
ANCHOR_MAX_AGE_S = 24 * 3600.0      # a typed level stays a valid "before" this long
CAL_PUSH_COUNTS = 25.0              # re-send firmware calibration if it moves this much
CHECK_SD_ML = 5.0                   # above this the level is shown as uncertain
# A SHAKE = the rover drives: the raw reading jumps with no pump running. It
# restarts the rest clock.
SHAKE_COUNTS = 40.0                 # idle raw span over SHAKE_WINDOW_S that means "shaken"
SHAKE_WINDOW_S = 5.0


def load():
    try:
        return json.load(open(CAL_PATH))
    except Exception:
        return {}


def save(d):
    tmp = CAL_PATH + ".tmp"
    json.dump(d, open(tmp, "w"), indent=1)
    os.replace(tmp, CAL_PATH)


def median(v):
    # a TRUE median: with two samples s[len // 2] took the larger, so one bad
    # sample (10.479 next to 2.999, 2026-10-26) won outright
    s = sorted(v)
    if not s:
        return None
    n = len(s)
    return s[n // 2] if n % 2 else 0.5 * (s[n // 2 - 1] + s[n // 2])


class WaterLevel(Node):
    def __init__(self):
        super().__init__("fpms_water_level")
        c = load()
        # raw counts -> sensor ml:  ml = (raw - dry_raw) / slope
        self.dry_raw = float(c.get("dry_raw", 0.0))
        self.slope = float(c.get("slope", 0.0)) or None          # counts per ml
        self.V = c.get("V"); self.b = float(c.get("b", 0.0))
        self.P = c.get("P", [[400.0, 0.0], [0.0, 25.0]])
        self.refill_samples = c.get("refill_samples", [])
        self.spray_samples = c.get("spray_samples", [])
        self.anchors = c.get("anchors", [])
        self.fw_cal = c.get("fw_cal")
        self.raw = self.raw_f = None; self.settled = False
        self.state = "?"; self.spray_on = self.refill_on = 0
        self.last_meas_t = 0.0
        # survive a restart in the middle of "sprayed, waiting for the strip to settle"
        self.last_rest = c.get("last_rest")                       # (t, sensor_ml) at REST
        self.win = c.get("win")                                   # open learning window
        self.anchor_win = self.win if c.get("anchor_win_is_win") else c.get("anchor_win")
        self.last_anchor = c.get("last_anchor")                   # (t, ml)
        self.pump_since_anchor = bool(c.get("pump_since_anchor", True))
        self.pending_anchor = None
        self.recent = []                                          # (t, raw) while idle
        self.last_shake = 0.0
        self.hist = []                                            # (t, raw_f) every 10 s
        # REST timing is MONOTONIC: the rover boots with a stale clock and NTP steps it
        # forward minutes later - wall time read that as "still for 7 minutes" just
        # after boot (2026-10-26). Saved stamps (windows, last_rest) stay wall time.
        self.quiet_since = time.monotonic()  # after a restart: unknown, so start the clock now
        self.last_rest_meas = -1e9
        self.lock = threading.Lock()
        self.p_raw = self.create_publisher(Float64, "/fpms/water/raw", 20)
        self.p_ml = self.create_publisher(Float64, "/fpms/water/level_ml", 10)
        self.p_st = self.create_publisher(String, "/fpms/water/status", 10)
        self.create_subscription(Float64, "/fpms/water/raw_filtered", self._on_f, 20)
        self.create_subscription(Bool, "/fpms/water/settled", self._on_s, 20)
        self.last_t = time.time()
        self.create_timer(0.1, self._poll)
        self.create_timer(1.0, self._publish)
        self.create_timer(10.0, self._rest_check)
        self.get_logger().info("water level up: V=%s ml slope=%s refill %s ml/s spray %s ml/s"
                               % (self.V, self.slope, median(self.refill_samples), median(self.spray_samples)))

    # ------------------------------------------------------------ inputs
    def _poll(self):
        try:
            with urllib.request.urlopen(WATERD + "/status", timeout=0.5) as r:
                d = json.load(r)
        except Exception:
            return
        raw = d.get("raw")
        if not isinstance(raw, (int, float)) or not d.get("connected"):
            return
        self.p_raw.publish(Float64(data=float(raw)))
        now = time.time(); dt = now - self.last_t; self.last_t = now
        with self.lock:
            self.raw = raw; self.state = d.get("state", "?")
            spray, refill = int(d.get("spray") or 0), int(d.get("refill") or 0)
            if spray or refill:
                self.recent = []
            else:
                self._watch_shake(time.monotonic(), raw)
            if spray or refill:
                self._pump(dt, spray, refill)
            elif self.spray_on or self.refill_on:
                if self.win is not None:
                    self.win["ended"] = now
                self.spray_on = self.refill_on = 0
                self._save()                    # a pump just stopped: keep the window on disk
            self.spray_on, self.refill_on = spray, refill

    def _watch_shake(self, now, raw):
        self.recent.append((now, raw))
        while self.recent and now - self.recent[0][0] > SHAKE_WINDOW_S:
            self.recent.pop(0)
        vals = [r for _, r in self.recent]
        if max(vals) - min(vals) < SHAKE_COUNTS:
            return
        # only restarts the rest clock: the sensor is read AT REST, after the strip
        # has drained (a per-shake offset doubt piled up to +-11 ml over 50 drives, sim)
        self.quiet_since = now
        self.last_shake = now

    def _on_f(self, m):
        self.raw_f = m.data

    def _on_s(self, m):
        with self.lock:
            self.settled = bool(m.data)
            if not (self.settled and self.raw_f is not None):
                return
            if not self.slope and self.pending_anchor:
                # FIRST calibration, on a SETTLED reading: the strip reads ~dry_raw with no
                # water (probe on the tank floor), so one level gives the slope
                self.slope = max(1.0, (self.raw_f - self.dry_raw) / self.pending_anchor)
            if self.slope and self.pending_anchor is not None and not (self.spray_on or self.refill_on):
                z = self.sensor_ml(self.raw_f)
                self._anchor(self.pending_anchor, z); self.pending_anchor = None

    def sensor_ml(self, raw):
        return (raw - self.dry_raw) / self.slope

    # ------------------------------------------------------------ pumps
    def _add_rate(self, kind, v, how):
        """Every learned pump rate goes through here: inside RATE_MIN..RATE_MAX
        and within RATE_AGREE of the known rate, or refused (logged)."""
        cur = self.rate(kind)
        if not (RATE_MIN[kind] <= v <= RATE_MAX[kind]):
            self.get_logger().warning("REFUSED %s %.3f ml/s from %s: outside %.1f-%.1f ml/s - one of the "
                                      "levels it came from is wrong" % (kind, v, how, RATE_MIN[kind], RATE_MAX[kind]))
            return False
        if cur and not (cur / RATE_AGREE <= v <= cur * RATE_AGREE):
            self.get_logger().warning("REFUSED %s %.3f ml/s from %s: the known rate is %.3f - one of the "
                                      "levels it came from is wrong" % (kind, v, how, cur))
            return False
        (self.refill_samples if kind == "refill" else self.spray_samples).append(round(v, 3))
        self.refill_samples = self.refill_samples[-20:]; self.spray_samples = self.spray_samples[-20:]
        self.get_logger().info("learned %s %.3f ml/s from %s" % (kind, v, how))
        return True

    def rate(self, kind):
        s = self.refill_samples if kind == "refill" else self.spray_samples
        return median(s[-10:]) if s else None

    def rate_rel_sd(self, kind):
        """Relative uncertainty of a learned pump rate, from the SPREAD of its own
        samples (1.25 x MAD / sqrt n), floored at 8 %. Few or scattered samples =
        large = the settled sensor gets more say."""
        s = (self.refill_samples if kind == "refill" else self.spray_samples)[-10:]
        if not s:
            return None
        m = median(s)
        mad = median([abs(x - m) for x in s]) if len(s) >= 3 else 0.5 * abs(m)
        return max(0.08, 1.25 * mad / math.sqrt(len(s)) / max(1e-6, abs(m)) + (0.3 if len(s) < 3 else 0.0))

    def _pump(self, dt, spray, refill):
        """A pump is running: open/extend the learning window, move V."""
        self.quiet_since = time.monotonic()
        if self.pending_anchor is not None and self.V is not None:
            # an anchor waiting for a settled reading is stale once water moves
            # (re-applying it after the spray would undo the spray); it was already
            # applied to V when given
            self.pending_anchor = None
        if self.win is None:
            now = time.time()
            fresh = self.last_rest and now - self.last_rest[0] < LEARN_MAX_AGE_S
            typed = (self.last_anchor and not self.pump_since_anchor
                     and now - self.last_anchor[0] < ANCHOR_MAX_AGE_S)
            self.win = {"before": self.last_rest[1] if fresh else None, "spray_s": 0.0, "refill_s": 0.0,
                        "unknown": False, "started": now, "V_start": self.V,
                        "anchor_before": self.last_anchor[1] if typed else None}
            self.anchor_win = self.win
        self.pump_since_anchor = True
        self.win["spray_s"] += dt if spray else 0.0
        self.win["refill_s"] += dt if refill else 0.0
        if self.V is None:
            return
        for kind, on, sign in (("refill", refill, 1.0), ("spray", spray, -1.0)):
            if not on:
                continue
            r = self.rate(kind)
            if r is None:
                self.win["unknown"] = True
                mx = RATE_MAX[kind]
                t_prev = self.win.get("unk_" + kind, 0.0)
                t_new = t_prev + dt
                self.win["unk_" + kind] = t_new
                self.V += sign * 0.5 * mx * dt
                self.P[0][0] += (mx / math.sqrt(12.0)) ** 2 * (t_new ** 2 - t_prev ** 2)
                continue
            u = sign * r * dt
            self.V += u
            self.win["u_" + kind] = self.win.get("u_" + kind, 0.0) + abs(u)
            self.win["rel_" + kind] = self.rate_rel_sd(kind)
        self.V = max(0.0, min(CAPACITY_ML, self.V))

    # ------------------------------------------------------------ Kalman
    def _predict_bias(self, now):
        dt_h = max(0.0, now - getattr(self, "_tb", now)) / 3600.0
        self._tb = now
        self.P[1][1] += Q_BIAS_PER_H * dt_h
        self.P[0][0] += Q_V_PER_H * dt_h

    def _update(self, z, H, R):
        P = self.P
        S = H[0] * (H[0] * P[0][0] + H[1] * P[1][0]) + H[1] * (H[0] * P[0][1] + H[1] * P[1][1]) + R
        K0 = (P[0][0] * H[0] + P[0][1] * H[1]) / S
        K1 = (P[1][0] * H[0] + P[1][1] * H[1]) / S
        y = z - (H[0] * self.V + H[1] * self.b)
        self.V += K0 * y; self.b += K1 * y
        a00 = P[0][0] - K0 * (H[0] * P[0][0] + H[1] * P[1][0])
        a01 = P[0][1] - K0 * (H[0] * P[0][1] + H[1] * P[1][1])
        a10 = P[1][0] - K1 * (H[0] * P[0][0] + H[1] * P[1][0])
        a11 = P[1][1] - K1 * (H[0] * P[0][1] + H[1] * P[1][1])
        self.P = [[a00, a01], [a10, a11]]
        self.V = max(0.0, min(CAPACITY_ML, self.V))
        return y

    def _rest_check(self):
        with self.lock:
            mono = time.monotonic()
            if self.raw_f is None or not self.slope or self.spray_on or self.refill_on:
                return
            self.hist.append((mono, float(self.raw_f)))
            self.hist = [h for h in self.hist if mono - h[0] <= REST_SLOPE_WIN_S]
            ok, why = self._at_rest(mono)
            self.rest_why = why
            if ok and mono - self.last_rest_meas >= REST_MEAS_EVERY_S:
                self.last_rest_meas = mono
                recent = [r for t, r in self.hist if mono - t <= 60.0]
                long_rest = mono - self.quiet_since >= LONG_REST_IDLE_S
                self._rest_reading(time.time(), self.sensor_ml(median(recent)), long_rest)

    def _at_rest(self, now):
        idle = now - self.quiet_since
        if idle < REST_IDLE_S:
            return False, "settling: %d of %d min still" % (idle // 60, REST_IDLE_S // 60)
        if len(self.hist) < 0.8 * REST_SLOPE_WIN_S / 10.0:
            return False, "collecting %d min of readings" % (REST_SLOPE_WIN_S // 60)
        ts = [t for t, _ in self.hist]; rs = [r for _, r in self.hist]
        mt, mr = sum(ts) / len(ts), sum(rs) / len(rs)
        sxx = sum((t - mt) ** 2 for t in ts) or 1.0
        slope = 60.0 * sum((t - mt) * (r - mr) for t, r in zip(ts, rs)) / sxx     # counts/min
        if abs(slope) <= REST_SLOPE_MAX:
            return True, "at rest (%.1f counts/min)" % slope
        if idle >= REST_ANY_SLOPE_S:
            return True, "idle %.1f h (still %.1f counts/min)" % (idle / 3600.0, slope)
        return False, "strip still draining: %.1f counts/min" % slope

    def _rest_reading(self, now, z, long_rest):
        """z = the sensor's ml AT REST. A LONG rest closes a pump window (learns the
        pump volume); any rest updates the filter."""
        if not STRIP_TRUSTED:
            # 2026-10-30: the strip wanders by itself (3028 -> 3675 in 10 min, tank untouched; 1251 ->
            # 2908 in one step) so it must not move the level or teach pump rates. Level = pump time
            # + the operator's typed levels. FPMS_STRIP_TRUSTED=1 once the strip is fixed.
            self.win = None
            return
        if self.win is not None and long_rest and not (self.spray_on or self.refill_on):
            w = self.win; self.win = None
            for kind in ("refill", "spray"):
                if w.get("u_" + kind):
                    sd = w["u_" + kind] * w["rel_" + kind]
                    self.P[0][0] += sd * sd
            dz = None if w["before"] is None else z - w["before"]
            sp, rf = w["spray_s"], w["refill_s"]
            r_sp, r_rf = self.rate("spray"), self.rate("refill")
            learned = None
            if dz is not None:
                # dz = refill_rate * rf - spray_rate * sp ; solve for the one unknown
                if rf > 0.5 and sp <= 0.5 and dz > 0:
                    learned = ("refill", dz / rf)
                elif sp > 0.5 and rf <= 0.5 and dz < 0:
                    learned = ("spray", -dz / sp)
                elif sp > 0.5 and rf > 0.5 and r_rf is not None and r_sp is None:
                    v = (r_rf * rf - dz) / sp
                    learned = ("spray", v) if v > 0 else None
                elif sp > 0.5 and rf > 0.5 and r_sp is not None and r_rf is None:
                    v = (dz + r_sp * sp) / rf
                    learned = ("refill", v) if v > 0 else None
            if learned:
                self._add_rate(learned[0], learned[1], "rest readings %.1f -> %.1f ml" % (w["before"], z))
            if self.anchor_win is w:
                self.anchor_win = None              # this window is accounted for
        if long_rest:
            self.last_rest = (now, z)
        if self.V is None:
            return
        self._predict_bias(now)
        self._update(z, (1.0, 1.0), R_LONG_REST if long_rest else R_REST)
        self._project()
        self._push_fw_cal()
        self._save()

    def _project(self):
        """Constrained-Kalman projection: after a spray the tank cannot hold MORE
        than before it (after a refill, not less) - however the strip reads.
        Holds until the next pump or a typed level."""
        w = self.anchor_win
        if w is None or w.get("V_start") is None or self.V is None:
            return
        v = self.V
        if w["spray_s"] > 0.5 and not w["refill_s"]:
            v = min(v, w["V_start"])
        elif w["refill_s"] > 0.5 and not w["spray_s"]:
            v = max(v, w["V_start"])
        self.b += self.V - v                # what V may not take is the sensor's
        self.V = v

    def _anchor(self, ml, z):
        """Operator: the tank holds `ml` now. z = the settled sensor ml (or None)."""
        w = self.anchor_win
        if w is not None and not (self.spray_on or self.refill_on):
            # typed level before AND after one kind of pump: the best pump sample
            # there is (the operator's eyes, not the strip)
            self.anchor_win = None
            if self.win is w:
                self.win = None                 # the typed level already says where V is
            a0 = w.get("anchor_before")
            if a0 is not None:
                if w["spray_s"] > 0.5 and not w["refill_s"] and a0 - ml > 0.2:
                    self._add_rate("spray", (a0 - ml) / w["spray_s"],
                                   "typed %.1f -> %.1f ml over %.1f s of spray" % (a0, ml, w["spray_s"]))
                elif w["refill_s"] > 0.5 and not w["spray_s"] and ml - a0 > 0.2:
                    self._add_rate("refill", (ml - a0) / w["refill_s"],
                                   "typed %.1f -> %.1f ml over %.1f s of refill" % (a0, ml, w["refill_s"]))
        self.last_anchor = (time.time(), ml); self.pump_since_anchor = False
        if self.V is None:
            self.V, self.b = ml, (z - ml) if z is not None else 0.0
            # b = z - ml: known as well as the reading and the typed level are
            # (was 5^2: kept the level at +-10 ml long after it was right, sim)
            self.P = [[R_ANCHOR, R_ANCHOR], [R_ANCHOR, R_ANCHOR + R_REST]] if z is not None \
                else [[R_ANCHOR, 0.0], [0.0, 25.0]]
        else:
            # the operator is LOOKING at the tank: their number wins over the model's
            # (2026-10-26: P00 was 0.7^2 from the previous anchor, so "35" only moved
            # V 37.5 -> 36.7). Inflate V's variance so the anchor dominates.
            self.P[0][0] = max(self.P[0][0], 10.0 ** 2)
            self._update(ml, (1.0, 0.0), R_ANCHOR)
        self.anchors.append({"t": time.strftime("%Y-%m-%d %H:%M:%S"), "ml": ml,
                             "raw_f": self.raw_f, "sensor_ml": z})
        self.anchors = self.anchors[-30:]
        self._push_fw_cal(force=True)
        self._save()

    def rezero(self, ml, auto=False):
        """2026-10-30 operator: "calibrate it": the tank was at 5 % by eye, the strip read 3645 (100 %)
        and had stopped following the water (12.5 s of spray: no change). The strip reading NOW = ml:
        bias b takes the whole difference and the board gets the matching calibration at once."""
        with self.lock:
            if not self.slope or self.raw_f is None:
                return "no strip reading yet"
            z = self.sensor_ml(self.raw_f)
            self.pending_anchor = None
            if auto:
                self.anchor_win = None      # our own count, not the operator's eyes: teaches no pump rate
            self._anchor(ml, z)
            self.b = z - self.V
            self.P[1][1] = max(self.P[1][1], R_ANCHOR)
            self._push_fw_cal(force=True)
            self._save()
            return "strip %d counts = %.1f ml now (bias %.1f ml)" % (self.raw_f, self.V, self.b)

    def set_level(self, ml):
        with self.lock:
            if not self.slope:
                if ml <= 1.0:
                    return "give a level above 1 ml for the first calibration"
                self.pending_anchor = ml
                return "waiting for a settled reading to calibrate (the strip drains ~3 min after any movement)"
            if self.settled and self.raw_f is not None and self.slope:
                self._anchor(ml, self.sensor_ml(self.raw_f)); return "applied"
            self.pending_anchor = ml
            if self.V is None or not self.slope:
                return "waiting for a settled reading"
            self._anchor(ml, None); return "applied now; re-checked when the sensor settles"

    # ------------------------------------------------------------ firmware + output
    def _push_fw_cal(self, force=False):
        """Keep the board's own % (refill stops at its target, low warnings) on the
        same calibration: raw = dry_raw + slope * (V + b)  ->  pct over 0..CAPACITY."""
        if not self.slope:
            return
        d = self.dry_raw + self.slope * self.b
        f = d + self.slope * CAPACITY_ML
        if not force and self.fw_cal and abs(self.fw_cal[0] - d) < CAL_PUSH_COUNTS and abs(self.fw_cal[1] - f) < CAL_PUSH_COUNTS:
            return
        if self.spray_on or self.refill_on:
            return
        try:
            req = urllib.request.Request(WATERD + "/cmd?c=CAL%%20SET%%20%d%%20%d" % (int(round(d)), int(round(f))),
                                         data=b"", method="POST")
            urllib.request.urlopen(req, timeout=2).read()
            self.fw_cal = [d, f]
        except Exception as e:
            self.get_logger().warn("could not push the calibration to the board: %s" % e)

    def status(self):
        with self.lock:
            sd = math.sqrt(max(0.0, self.P[0][0])) if self.V is not None else None
            return {"ml": None if self.V is None else round(self.V, 1),
                    "pct": None if self.V is None else round(100.0 * self.V / CAPACITY_ML, 1),
                    "sd_ml": None if sd is None else round(sd, 1),
                    "capacity_ml": CAPACITY_ML, "settled": self.settled,
                    "sensor_ml": None if (self.raw_f is None or not self.slope) else round(self.sensor_ml(self.raw_f), 1),
                    "bias_ml": round(self.b, 1), "raw": self.raw, "raw_filtered": None if self.raw_f is None else round(self.raw_f),
                    "refill_ml_s": self.rate("refill"), "spray_ml_s": self.rate("spray"),
                    "refill_samples": len(self.refill_samples), "spray_samples": len(self.spray_samples),
                    "pumping": bool(self.spray_on or self.refill_on), "calibrated": self.V is not None,
                    "check_level": sd is not None and sd > CHECK_SD_ML,
                    "pending_anchor": self.pending_anchor, "slope": self.slope, "dry_raw": self.dry_raw,
                    "anchors": len(self.anchors), "state": self.state,
                    "rest": getattr(self, "rest_why", "starting"),
                    "last_rest_min_ago": None if not self.last_rest else round((time.time() - self.last_rest[0]) / 60.0),
                    "waiting": None if (self.win is None or self.spray_on or self.refill_on) else {
                        "spray_s": round(self.win["spray_s"], 1), "refill_s": round(self.win["refill_s"], 1),
                        "min_ago": round((time.time() - self.win.get("started", time.time())) / 60.0),
                        "unlearned": bool(self.win.get("unknown"))}}

    def _publish(self):
        st = self.status()
        if st["ml"] is not None:
            self.p_ml.publish(Float64(data=float(st["ml"])))
        self.p_st.publish(String(data=json.dumps(st)))

    def _save(self):
        save({"dry_raw": self.dry_raw, "slope": self.slope, "V": self.V, "b": self.b, "P": self.P,
              "refill_samples": self.refill_samples, "spray_samples": self.spray_samples,
              "anchors": self.anchors, "fw_cal": self.fw_cal, "capacity_ml": CAPACITY_ML,
              "win": self.win, "anchor_win": self.anchor_win if self.anchor_win is not self.win else None,
              "anchor_win_is_win": self.anchor_win is not None and self.anchor_win is self.win,
              "last_rest": self.last_rest, "last_anchor": self.last_anchor,
              "pump_since_anchor": self.pump_since_anchor,
              "saved": time.strftime("%Y-%m-%d %H:%M:%S")})


def serve(node):
    class H(BaseHTTPRequestHandler):
        def _send(self, code, obj):
            b = json.dumps(obj).encode()
            self.send_response(code); self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(b))); self.end_headers(); self.wfile.write(b)

        def log_message(self, *a):
            pass

        def do_GET(self):
            if urlparse(self.path).path.rstrip("/") in ("", "/status"):
                self._send(200, node.status())
            else:
                self._send(404, {"ok": False})

        def do_POST(self):
            u = urlparse(self.path); q = parse_qs(u.query)
            if u.path.rstrip("/") == "/set":
                try:
                    ml = float(q.get("ml", [""])[0])
                except ValueError:
                    self._send(400, {"ok": False, "err": "ml=<number> needed"}); return
                if not 0.0 <= ml <= CAPACITY_ML:
                    self._send(400, {"ok": False, "err": "ml must be 0..%d" % CAPACITY_ML}); return
                res = node.rezero(ml, auto=bool(q.get("auto"))) if q.get("rezero") else node.set_level(ml)
                self._send(200, {"ok": True, "result": res, "status": node.status()})
            else:
                self._send(404, {"ok": False})
    ThreadingHTTPServer(("0.0.0.0", HTTP_PORT), H).serve_forever()


def main():
    rclpy.init()
    n = WaterLevel()
    threading.Thread(target=serve, args=(n,), daemon=True).start()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass                        # systemctl stop: a normal exit, not a crash
    finally:
        with n.lock:
            n._save()
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
