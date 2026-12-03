"""R1ESP v3 - Rover 1's ESP32-S3: ESP-NOW alerts + the two pumps + tank level.

Talks to Rover 1's computer over USB serial, one line per event:

  OUT (to the rover)
    READY|R1ESP|mac=..|channel=..|want=..|v=3     once at startup
    ALERT|<sender-mac>|<payload>                  one per ESP-NOW alert
    BEAT|R1ESP|<mac>                              every 5 s, the link is alive
    WATER|raw=<avg>|lo=<min>|hi=<max>|n=<count>   every 10 s, GPIO 14 (0-65535), sensor powered only to read
    PUMP|<REFILL|SPRAY>|ON|<ms>                   a pump started, for <ms>
    PUMP|<REFILL|SPRAY>|OFF|<ran ms>|<why>        stopped: done/stop/replaced/error
    OK|<command> / ERR|<where>|<detail>
  IN (from the rover)
    PUMP REFILL <ms> / PUMP SPRAY <ms>            run one pump, <= PUMP_MAX_MS
    STOP                                          both pumps off now
    STATE                                         PUMP lines for both + a WATER line

WIRING, measured 2026-11-02 with the operator watching 0.6 s pulses:
    GPIO 4 -> MOSFET -> REFILL pump (fills the tank)
    GPIO 5 -> MOSFET -> SPRAY pump  (empties it onto the target)
    GPIO 14 <- red water-level sensor signal, inside the 100 ml tank
    GPIO 21 -> the sensor's + (v4, 2026-11-03; first wired to 15, moved to 21 the same day). It was on 3.3 V all the time; the constant current
               through its exposed copper traces in water corroded it by electrolysis and it read FULL
               (64,678) with the tank EMPTY. Now it is powered ONLY for each reading: GPIO 21 high,
               10 ms settle, sample, GPIO 21 low - once every 10 s.
Rover 2's board is the OTHER way round (spray 4, refill 5) - never copy its config.

RULES (v1/v2 learned them by breaking them):
1. Never auto-run unproven code as main.py: the USB CDC is this board's only
   console. This file is proven by hand (`import r1esp3; r1esp3.run()`) before
   main.py imports it.
2. Do not bring up an access point to pin the channel; read and report it.
3. Every step is wrapped: an exception prints ERR| and the loop keeps going.
4. THE PUMPS ARE OFF unless a command with a duration is running: both pins
   are driven LOW the moment this module loads, every run has a hard cap and
   its own off-time, and any error path switches both off.
"""
import time
from machine import Pin, ADC

NAME = "R1ESP"
VERSION = 10                 # 2026-11-22 20:4x: SPRAY KEEP-ALIVE (it sticks after 30+ min at rest) + SHAKE test command
WANT_CHANNEL = 1
PUMP_PINS = {"REFILL": 4, "SPRAY": 5}
KICKS, KICK_ON_MS, KICK_OFF_MS = 12, 60, 60      # v9 2026-11-22 (operator: "I need to tap it on and off to kick it on"): the
                                                 # spray pump had 9 V across it ON and stayed silent; 12 quick taps then
                                                 # steady ON sprayed at once (raw test 19:30). Was 3 x 200/150 (v6-v8).
KICKS_V8 = (3, 200, 150)                         # 2026-11-15 operator: "the refill pump didn't trigger" (pin ON, pump
                                                 # silent) - Rover 2's proven fw v8.8 fix: 3 x (200 ON, 150 OFF), then ON
KICKS_STIFF, KICK_ON_STIFF_MS = 6, 300           # v7 2026-11-18: the SPRAY pump sat overnight and stayed SILENT with the pin
STIFF_IDLE_MS = 10 * 60 * 1000                   # ON for 2 runs (16:51, 17:00), started on the 3rd (9 kicks) with nothing touched
STIFF_ON = False                                 # v8 2026-11-22 (operator: "it was silent. So its software"): the STIFF start
                                                 # (6 x 300 ms) was used by the 4 silent M3 sprays 11-21 16:36/18:04/18:20 and
                                                 # 11-22 14:36; the normal 3 x 200 ms start sprayed both times (11-21 16:42/16:44)
                                                 # -> the first spray after boot / >10 min idle breaks it loose harder
# v10 2026-11-22 (operator: the spray pump works right after it was freed, sticks after sitting 30+ min - he frees it by
# reversing it by hand): KEEP-ALIVE = one short SPRAY pulse after every KEEPALIVE_IDLE_MS without a spray, so it never sits
# long enough to stick. SPRAY only (the refill tube is out of the water between refills - never run it dry). KEEPALIVE OFF/ON.
KEEPALIVE_IDLE_MS = 5 * 60 * 1000
KEEPALIVE_MS = 250
# SHAKE (the backup, a TEST command until proven): PWM the pump pin at SHAKE Hz, 50 % duty, for ms - vibrates a stuck rotor.
#   SHAKE SPRAY <ms> <hz>      (not used automatically yet)
PUMP_MAX_MS = 10000          # one run never exceeds this, whatever is asked
WATER_PIN = 14
WATER_PWR_PIN = 21           # the sensor's + : on only while reading (anti-electrolysis). Operator 2026-11-03: S->14, -->GND, +->21
WATER_SETTLE_MS = 10
WATER_EVERY_MS = 10000       # was 1000 with the sensor powered all the time
WATER_SAMPLES = 32
BEAT_EVERY_MS = 5000

# Rule 4: LOW before anything else can go wrong.
_pins = {}
for _n, _g in PUMP_PINS.items():
    try:
        try:
            _pins[_n] = Pin(_g, Pin.OUT, value=0, drive=Pin.DRIVE_3)    # v6: the strongest pad drive for the MOSFET gate
        except Exception:
            _pins[_n] = Pin(_g, Pin.OUT, value=0)
    except Exception:
        pass
# The water sensor is UNPOWERED unless a reading is being taken.
try:
    _wpwr = Pin(WATER_PWR_PIN, Pin.OUT, value=0)
except Exception:
    _wpwr = None

PEERS = (
    b"\x28\x84\x85\x48\x1a\x9c",      # ZONE3 sensor node (BME690)
)


def say(*parts):
    try:
        print("|".join(str(p) for p in parts))
    except Exception:
        pass


class Pumps:
    def __init__(self):
        self.on = {}                  # name -> (started_ms, until_ms)
        self.last = {}                # name -> ticks when it last stopped after running (v7: idle -> stiff kicks)
        self.keepalive = True         # v10: SPRAY keep-alive pulses while idle
        self.boot = time.ticks_ms()

    def _pin(self, name, v):
        try:
            _pins[name].value(v)
        except Exception as e:
            say("ERR", "pin", name, e)

    def stop(self, name, why):
        if name in self.on:
            t0 = self.on.pop(name)[0]
            self._pin(name, 0)
            self.last[name] = time.ticks_ms()
            say("PUMP", name, "OFF", time.ticks_diff(time.ticks_ms(), t0), why)
        else:
            self._pin(name, 0)

    def all_off(self, why):
        for n in PUMP_PINS:
            self.stop(n, why)

    def start(self, name, ms):
        if name not in PUMP_PINS:
            say("ERR", "pump", "unknown pump %s" % name)
            return
        ms = max(0, min(int(ms), PUMP_MAX_MS))
        for other in PUMP_PINS:       # one pump at a time
            if other != name:
                self.stop(other, "replaced")
        if name in self.on:
            self.stop(name, "replaced")
        if ms == 0:
            return
        try:                                         # v7 (Rover 2 fw v8.10): RE-CLAIM the pin, strongest drive, right
            _pins[name] = Pin(PUMP_PINS[name], Pin.OUT, value=0, drive=Pin.DRIVE_3)   # before every start
        except Exception as e:
            say("ERR", "pin reclaim", name, e)
        last = self.last.get(name)
        stiff = STIFF_ON and name == "SPRAY" and (last is None or time.ticks_diff(time.ticks_ms(), last) > STIFF_IDLE_MS)
        kicks, k_on = (KICKS_STIFF, KICK_ON_STIFF_MS) if stiff else (KICKS, KICK_ON_MS)
        if name in ("REFILL", "SPRAY"):            # v6 2026-11-16: the SPRAY pump too ("it didn't spray": pin ON 3011 ms, silent)
            for _ in range(kicks):                   # ~1.05 s (stiff spray: ~2.7 s), blocking: the pump is the only job now
                self._pin(name, 1)
                time.sleep_ms(k_on)
                self._pin(name, 0)
                time.sleep_ms(KICK_OFF_MS)
            if name == "SPRAY":                      # v6: a spray's kicks count INSIDE its asked time (3 s stays 3 s)
                ms = max(0, ms - kicks * (k_on + KICK_OFF_MS))
        now = time.ticks_ms()                        # the REFILL's full `ms` runs AFTER the kicks
        self.on[name] = (now, time.ticks_add(now, ms))
        self._pin(name, 1)
        try:
            pad = _pins[name].value()                # v7: the PAD's real level (Pin.OUT reads back on the ESP32)
        except Exception:
            pad = -1
        say("PUMP", name, "ON", ms, "pad=%d kicks=%d%s" % (pad, kicks, " STIFF" if stiff else ""))

    def keep_alive(self):
        """v10: one KEEPALIVE_MS SPRAY pulse once the spray pump has not run for KEEPALIVE_IDLE_MS (never while a pump runs)."""
        if not self.keepalive or self.on:
            return
        last = self.last.get("SPRAY", self.boot)
        if time.ticks_diff(time.ticks_ms(), last) < KEEPALIVE_IDLE_MS:
            return
        try:
            _pins["SPRAY"] = Pin(PUMP_PINS["SPRAY"], Pin.OUT, value=0, drive=Pin.DRIVE_3)
        except Exception as e:
            say("ERR", "pin reclaim", "SPRAY", e)
        self._pin("SPRAY", 1)
        time.sleep_ms(KEEPALIVE_MS)
        self._pin("SPRAY", 0)
        self.last["SPRAY"] = time.ticks_ms()
        say("KEEP", "SPRAY", KEEPALIVE_MS)

    def shake(self, name, ms, hz):
        """v10 TEST: PWM the pump pin (50 % duty) at hz for ms, then OFF - vibrates a stuck rotor loose."""
        if name not in PUMP_PINS:
            say("ERR", "shake", "unknown pump %s" % name)
            return
        self.all_off("shake")
        ms = max(0, min(int(ms), PUMP_MAX_MS))
        hz = max(5, min(int(hz), 5000))
        from machine import PWM
        pwm = None
        try:
            pwm = PWM(Pin(PUMP_PINS[name]), freq=hz, duty_u16=32768)
            time.sleep_ms(ms)
        except Exception as e:
            say("ERR", "shake", e)
        finally:
            try:
                if pwm is not None:
                    pwm.deinit()
            except Exception:
                pass
            _pins[name] = Pin(PUMP_PINS[name], Pin.OUT, value=0, drive=Pin.DRIVE_3)   # back to a plain output, OFF
            self.last[name] = time.ticks_ms()
        say("OK", "SHAKE", name, ms, hz)

    def tick(self):
        now = time.ticks_ms()
        for n in list(self.on):
            if time.ticks_diff(now, self.on[n][1]) >= 0:
                self.stop(n, "done")

    def state(self):
        for n in PUMP_PINS:
            if n in self.on:
                left = time.ticks_diff(self.on[n][1], time.ticks_ms())
                say("PUMP", n, "ON", max(0, left))
            else:
                say("PUMP", n, "OFF", 0, "idle")


class Water:
    def __init__(self):
        self.adc = None
        try:
            self.adc = ADC(Pin(WATER_PIN))
            self.adc.atten(ADC.ATTN_11DB)
        except Exception as e:
            say("ERR", "adc init", e)

    def report(self):
        if self.adc is None:
            return
        vals = []
        try:
            if _wpwr is not None:
                _wpwr.value(1)                 # power the sensor ONLY for this reading
            time.sleep_ms(WATER_SETTLE_MS)
            for _ in range(WATER_SAMPLES):
                try:
                    vals.append(self.adc.read_u16())
                except Exception:
                    pass
        finally:
            if _wpwr is not None:
                _wpwr.value(0)                 # and off again at once - no current through the water
        if not vals:
            say("ERR", "adc", "no reading")
            return
        say("WATER", "raw=%d" % (sum(vals) // len(vals)), "lo=%d" % min(vals),
            "hi=%d" % max(vals), "n=%d" % len(vals))


class Host:
    """Line commands from the rover on stdin, never blocking."""

    def __init__(self):
        import sys
        import select
        self.stdin = sys.stdin
        self.poll = select.poll()
        self.poll.register(sys.stdin, select.POLLIN)
        self.buf = ""

    def lines(self):
        out = []
        try:
            while self.poll.poll(0):
                c = self.stdin.read(1)
                if not c:
                    break
                if c in "\r\n":
                    if self.buf.strip():
                        out.append(self.buf.strip())
                    self.buf = ""
                elif len(self.buf) < 80:
                    self.buf += c
        except Exception as e:
            say("ERR", "stdin", e)
        return out


def command(line, pumps, water):
    p = line.upper().split()
    if p[0] == "PUMP" and len(p) == 3:
        try:
            pumps.start(p[1], int(p[2]))
        except Exception as e:
            say("ERR", "pump cmd", e)
            pumps.all_off("error")
    elif p[0] == "STOP":
        pumps.all_off("stop")
        say("OK", "STOP")
    elif p[0] == "KEEPALIVE" and len(p) == 2 and p[1] in ("ON", "OFF"):
        pumps.keepalive = p[1] == "ON"
        say("OK", "KEEPALIVE", p[1])
    elif p[0] == "SHAKE" and len(p) == 4:
        try:
            pumps.shake(p[1], int(p[2]), int(p[3]))
        except Exception as e:
            say("ERR", "shake cmd", e)
            pumps.all_off("error")
    elif p[0] == "STATE":
        pumps.state()
        water.report()
    else:
        say("ERR", "cmd", "unknown: %s" % line)


def start():
    import network
    import espnow

    pumps = Pumps()
    pumps.all_off("boot")
    water = Water()
    host = Host()

    mac = "??"
    chan = "?"
    sta = network.WLAN(network.STA_IF)
    try:
        sta.active(True)
    except Exception as e:
        say("ERR", "sta.active", e)
    try:
        sta.disconnect()              # ESP-NOW only; never associate
    except Exception:
        pass
    try:
        mac = ":".join("%02X" % b for b in sta.config("mac"))
    except Exception as e:
        say("ERR", "read mac", e)
    try:
        chan = sta.config("channel")
    except Exception as e:
        chan = "unreadable:%s" % e

    e = espnow.ESPNow()
    e.active(True)
    for p in PEERS:
        try:
            e.add_peer(p)
        except Exception:
            pass

    say("READY", NAME, "mac=%s" % mac, "channel=%s" % chan,
        "want=%s" % WANT_CHANNEL, "v=%d" % VERSION)

    last_beat = last_water = time.ticks_ms()
    while True:
        try:
            pumps.tick()
            for line in host.lines():
                command(line, pumps, water)
            pumps.tick()
            try:
                peer, msg = e.recv(20)    # short: the pumps' off-times are checked every pass
            except Exception as exc:
                say("ERR", "recv", exc)
                peer, msg = None, None
                time.sleep_ms(20)
            if msg:
                try:
                    sender = ":".join("%02X" % b for b in peer) if peer else "??"
                except Exception:
                    sender = "??"
                try:
                    text = msg.decode("utf-8")
                except Exception:
                    text = repr(msg)
                say("ALERT", sender, text.replace("\n", " ").replace("\r", " ").strip())
            pumps.keep_alive()            # v10
            now = time.ticks_ms()
            if time.ticks_diff(now, last_water) >= WATER_EVERY_MS:
                water.report()
                last_water = now
            if time.ticks_diff(now, last_beat) >= BEAT_EVERY_MS:
                say("BEAT", NAME, mac)
                last_beat = now
        except Exception as exc:
            pumps.all_off("error")
            say("ERR", "loop", exc)
            time.sleep_ms(200)


def _pins_low():
    for _p in list(_pins.values()) + ([_wpwr] if _wpwr is not None else []):
        try:
            _p.value(0)
        except Exception:
            pass


def run():
    """Never let an exception kill the console silently - and never leave a pump
    on, whatever ends the loop: an error restarts it, and Ctrl-C from a REPL
    session (KeyboardInterrupt is not an Exception) still passes the finally."""
    try:
        while True:
            try:
                start()
            except Exception as exc:
                _pins_low()
                say("ERR", "start", exc)
                time.sleep(2)
    finally:
        _pins_low()


if __name__ == "__main__":
    run()
