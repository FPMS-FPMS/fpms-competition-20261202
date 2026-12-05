#include "esp_sleep.h"
#include <Arduino.h>
/* ============================================================================
 * FPMS Water Subsystem  --  ESP32-S3
 * ----------------------------------------------------------------------------
 *  D4  GPIO4   spray  MOSFET gate   (active HIGH, 10k pulldown at the board)
 *  D5  GPIO5   refill MOSFET gate   (active HIGH, 10k pulldown at the board)
 *  D6  GPIO6   analog water sensor  (ADC1_CH5) - moved from D7 2026-10-01
 *
 *  Line protocol @115200, newline terminated, ASCII. Host = Raspberry Pi.
 *
 *  SAFETY CONTRACT
 *    - Both gates are driven LOW as the very first act of setup().
 *    - Every pump activation is time-bounded. Nothing latches on forever.
 *    - Sensor stuck at an identical MID-RANGE value for 33 s -> FAULT, all off.
 *    - Sensor pinned at a RAIL (~0 or ~4095) for 3 s -> SENSOR state, NOT a
 *      fault (v6). v7: TOP rail -> refill refused; BOTTOM rail (dry probe) -> refill in 3 s pulses, spray allowed (always time-bounded),
 *      clears itself the moment the reading comes back. A resistive probe
 *      reads ~0 whenever it is DRY - an empty tank - and an unplugged or
 *      shorted lead also sits at a rail. v5 latched that as STUCK_VALUE /
 *      STUCK_ZERO, and the Pi then stopped the MOTORS: an empty water tank
 *      disabled driving (2026-09-30, the rover would not run M2 at power-on).
 *    - FAULT latches. It is cleared only by an explicit CLEAR command.
 *    - While faulted the board spams FAULT lines so the Pi cannot miss it;
 *      the Pi supervisor is what stops the MOTORS (this board cannot).
 * ==========================================================================*/

#include <Preferences.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "esp_system.h"
#include "soc/rtc_cntl_reg.h"

// ----------------------------- pin map -------------------------------------
static const int PIN_SPRAY      = 4;
static const int PIN_REFILL     = 5;
static const int PIN_LEVEL      = 6;   // was 7: GPIO7 read a flat 0 from 2026-10-01 ~20:00 (pin damaged?); sensor S moved to D6
static const int PIN_SENSOR_PWR = -1;   // set to a GPIO if you power-gate VCC

// On-board addressable RGB LED (WS2812). DevKitC-1 v1.1 uses GPIO 48, v1.0
// uses GPIO 38. The core defines RGB_BUILTIN for known boards; the pin is
// also settable at runtime with "LED PIN <n>" and persists in NVS, so a
// board revision mismatch is a command rather than a reflash.
#ifndef RGB_BUILTIN
#define RGB_BUILTIN 48
#endif
static const int DEF_LED_PIN = RGB_BUILTIN;

// ----------------------------- tunables ------------------------------------
static const uint32_t SAMPLE_MS      = 100;      // 10 Hz raw sampling
static const uint32_t TELEM_MS       = 500;      // status line cadence
static const uint32_t STUCK_MS       = 33000;    // operator requirement
static const uint32_t FAULT_SPAM_MS  = 250;

static const int      ZERO_EPS       = 5;        // <= this counts as "zero"
static const int      RAIL_HI        = 4095 - 8; // >= this counts as the top rail
static const uint32_t RAIL_MS        = 3000;     // at a rail this long -> SENSOR state
static const uint32_t SPRAY_MAX_MS   = 10000;    // hard ceiling per activation
static const uint32_t REFILL_MAX_MS  = 180000;   // hard ceiling per activation
static const uint32_t REFILL_HB_MS   = 10000;    // host silence -> stop refill
static const uint32_t RAIL_LOW_REFILL_MS = 5000; // v7: max per command while the probe is dry. v8.7: 3000 -> 5000 so a 4 s refill is ONE burst (one inrush, not two)

static const int      DEF_LOW_PCT    = 10;       // "under 10 percent" alert
static const int      DEF_TARGET_PCT = 90;       // refill stops here
static const int      DEF_DRY        = 0;
static const int      DEF_FULL       = 1800;

// ---- on-chip temperature sensor ----
// The S3's internal sensor reads the die, not the water and not the pumps.
// It is useful as a health signal: a board cooking inside a sealed enclosure,
// or a MOSFET stuck in linear region heating its neighbour, shows up here.
// The fault threshold is deliberately high and requires the reading to be
// sustained, so ordinary warm-day operation never trips it.
static const uint32_t TEMP_MS        = 1000;     // read once a second
static const float    TEMP_WARN_C    = 75.0f;
static const float    TEMP_FAULT_C   = 90.0f;
static const uint32_t TEMP_FAULT_MS  = 5000;     // must persist this long

// ---- RGB status LED ----
static const uint32_t LED_MS         = 50;       // 20 Hz refresh
static const uint8_t  LED_DIM        = 6;        // idle green
static const uint8_t  LED_BRIGHT     = 55;

// ----------------------------- state ---------------------------------------
enum State { ST_IDLE = 0, ST_SPRAY, ST_REFILL, ST_FAULT };
static State state = ST_IDLE;

static Preferences prefs;
static int calDry = DEF_DRY, calFull = DEF_FULL;
static int lowPct = DEF_LOW_PCT, targetPct = DEF_TARGET_PCT;

static bool     faulted = false;
static char     faultReason[40] = "";

static int      rawNow   = 0;         // single-shot, noisy, drives stuck logic
static int      levelRaw = 0;         // median-of-5, drives percentage
static int      levelPct = 0;

static int      lastRaw       = -1;
static uint32_t sameSinceMs   = 0;
static uint32_t zeroSinceMs   = 0;
static bool     zeroRunActive = false;   // v5; kept so CLEAR still compiles
static bool     railRunActive = false;
static uint32_t railSinceMs   = 0;
static bool     fullStop      = true;    // v8.4.4: FULLSTOP 0/1 - may the strip stop a refill as full (NVS)
static bool     sensorRail    = false;   // v6: probe dry / unplugged / shorted
static bool     railLow       = false;   // v7: the rail is the BOTTOM one (raw ~0, probe dry)

static uint32_t sprayUntilMs  = 0;
static uint32_t refillStartMs = 0;
static uint32_t refillUntilMs = 0;
static uint32_t lastHostMs    = 0;
static uint32_t tSample = 0, tTelem = 0, tFaultSpam = 0;

static float    chipTempC     = 0.0f;
static uint32_t tTemp         = 0;
static uint32_t hotSinceMs    = 0;
static bool     hotRunActive  = false;

static int      ledPin        = DEF_LED_PIN;
static uint32_t tLed          = 0;
static uint8_t  lr = 255, lg = 255, lb = 255;   // force a first write
static uint32_t ledTestUntil  = 0;

static char line[96];
static uint8_t lineLen = 0;

// ----------------------------- helpers -------------------------------------
#include "driver/gpio.h"

/* v8.11 (2026-12-05, operator "Fix it in firmware"): talk on BOTH USB-C ports. On the same cable the board has come
   up as its CH343 UART port (1a86:55d3, the v8.10-uart build's only port) AND as its native USB port (303a:1001):
   11-22, and 12-05 17:24 after a USB power cut - and a one-port build is silent on the other (waterd BOARD_SILENT,
   no spray). Every line now goes out on UART0 AND the native USB-Serial-JTAG; commands are read from either.
   setTxTimeoutMs(0): the native port never blocks the loop when nothing is listening there (it just drops). */
class DualSerial : public Print {
 public:
  void begin(unsigned long baud) { ::Serial.begin(baud); USBSerial.setTxTimeoutMs(0); USBSerial.begin(); }
  size_t write(uint8_t c) override { USBSerial.write(c); return ::Serial.write(c); }
  size_t write(const uint8_t* b, size_t n) override { USBSerial.write(b, n); return ::Serial.write(b, n); }
  int available() { return ::Serial.available() + USBSerial.available(); }
  int read() { if (::Serial.available()) return ::Serial.read(); return USBSerial.read(); }
  void flush() override { ::Serial.flush(); }
};
static DualSerial DualOut;
#define Serial DualOut
/* v8.10 (2026-11-16, operator: "IT'S SOFTWARE" - the refill pump silent with the pin ON, 3 refills in a row):
   drive the pump pins at the STRONGEST setting (GPIO_DRIVE_CAP_3, ~40 mA - an opto-coupled MOSFET module needs real
   current, and a pin weakened by pump spikes sags at the default ~20 mA), re-claim the pin for plain GPIO right before
   every start (in case anything re-muxed it), and run it as INPUT_OUTPUT so the PAD's real level can be read back. */
static void pumpPinInit(int pin) {
  pinMode(pin, OUTPUT);
  gpio_set_direction((gpio_num_t)pin, GPIO_MODE_INPUT_OUTPUT);
  gpio_set_drive_capability((gpio_num_t)pin, GPIO_DRIVE_CAP_3);
}
static int padLevel(int pin) { return gpio_get_level((gpio_num_t)pin); }

static void gatesOff() {
  digitalWrite(PIN_SPRAY,  LOW);
  digitalWrite(PIN_REFILL, LOW);
}

/* v8.7 (2026-11-15, operator: software fix for the pump that goes silent after a refill): switch a pump
   on with a SOFT START - a 1 kHz PWM ramp 0 -> 100 % over SOFTSTART_MS - instead of a hard step. The
   hard step's inrush trips the protection on the pump's 5 V path (silent pump, pin still HIGH, cleared
   only by DEEPSLEEP / power off). A pin that is already on is left on (no dip on a re-arm). */
static const int SOFTSTART_MS = 400;
/* v8.8 (2026-11-15, operator: "find an alternative to the 60 s sleep, it didn't run anyway" -> hard
   kick-start): the REFILL pump starts at FULL power at once - the soft ramp gave a sagging 9 V even less
   to break a stalled impeller with - and opens with KICKS short full-power hits (ON KICK_ON_MS, OFF
   KICK_OFF_MS) before running continuously. The spray pump keeps the soft start (it always runs). */
static const int KICKS = 3, KICK_ON_MS = 200, KICK_OFF_MS = 150;
static void kickOn(int pin) {
  if (digitalRead(pin) == HIGH) return;
  for (int k = 0; k < KICKS; k++) {
    digitalWrite(pin, HIGH); delay(KICK_ON_MS);
    digitalWrite(pin, LOW);  delay(KICK_OFF_MS);
  }
  digitalWrite(pin, HIGH);
}
static void softOn(int pin) {
  if (digitalRead(pin) == HIGH) return;
  for (int i = 0; i < SOFTSTART_MS; i++) {
    int onUs = (i * 1000) / SOFTSTART_MS;
    if (onUs > 0) { digitalWrite(pin, HIGH); delayMicroseconds(onUs); }
    digitalWrite(pin, LOW);
    delayMicroseconds(1000 - onUs);
  }
  digitalWrite(pin, HIGH);
}

/* The Arduino core encodes an RGB-capable pin as (gpio + SOC_GPIO_PIN_COUNT)
   so digitalWrite() can recognise it -- which is why RGB_BUILTIN reads as 97
   on this chip rather than 48. neopixelWrite() wants the bare GPIO, so strip
   the offset. Getting this wrong silently does nothing at all. */
static int rawLedPin(int p) {
#ifdef SOC_GPIO_PIN_COUNT
  if (p >= SOC_GPIO_PIN_COUNT) p -= SOC_GPIO_PIN_COUNT;
#endif
  return p;
}

static void enterFault(const char* why) {
  gatesOff();
  state   = ST_FAULT;
  faulted = true;
  strncpy(faultReason, why, sizeof(faultReason) - 1);
  faultReason[sizeof(faultReason) - 1] = 0;
  Serial.printf("FAULT %s raw=%d pct=%d\n", faultReason, rawNow, levelPct);
  tFaultSpam = millis();
}


static int pctFromRaw(int r) {
  int span = calFull - calDry;
  if (span < 50) return -1;                 // calibration not usable
  long p = (long)(r - calDry) * 100L / span;
  if (p < 0)   p = 0;
  if (p > 100) p = 100;
  return (int)p;
}

static int median5(int a, int b, int c, int d, int e) {
  int v[5] = {a, b, c, d, e};
  for (int i = 1; i < 5; i++) {
    int k = v[i], j = i - 1;
    while (j >= 0 && v[j] > k) { v[j + 1] = v[j]; j--; }
    v[j + 1] = k;
  }
  return v[2];
}

static void saveCal() {
  prefs.begin("fpmswater", false);
  prefs.putInt("dry",  calDry);
  prefs.putInt("full", calFull);
  prefs.putInt("low",  lowPct);
  prefs.putInt("targ", targetPct);
  prefs.putBool("fullstop", fullStop);
  prefs.putInt("led",  ledPin);
  prefs.end();
}

static void loadCal() {
  prefs.begin("fpmswater", true);
  calDry    = prefs.getInt("dry",  DEF_DRY);
  calFull   = prefs.getInt("full", DEF_FULL);
  lowPct    = prefs.getInt("low",  DEF_LOW_PCT);
  targetPct = prefs.getInt("targ", DEF_TARGET_PCT);
  fullStop  = prefs.getBool("fullstop", true);
  ledPin    = rawLedPin(prefs.getInt("led", DEF_LED_PIN));
  prefs.end();
}

static const char* stateName() {
  switch (state) {
    case ST_IDLE:   return "IDLE";
    case ST_SPRAY:  return "SPRAY";
    case ST_REFILL: return "REFILL";
    default:        return "FAULT";
  }
}

static void sendStatus() {
  Serial.printf("ST %s raw=%d lvl=%d pct=%d low=%d targ=%d dry=%d full=%d "
                "spray=%d refill=%d tC=%.1f led=%d fault=%s sens=%s\n",
                stateName(), rawNow, levelRaw, levelPct, lowPct, targetPct,
                calDry, calFull,
                digitalRead(PIN_SPRAY), digitalRead(PIN_REFILL),
                chipTempC, ledPin,
                faulted ? faultReason : "-", sensorRail ? "RAIL" : "OK");
}

// ----------------------------- RGB status ----------------------------------
static void ledWrite(uint8_t r, uint8_t g, uint8_t b) {
  if (r == lr && g == lg && b == lb) return;      // avoid needless bit-banging
  lr = r; lg = g; lb = b;
  neopixelWrite(rawLedPin(ledPin), r, g, b);
}

/* Triangle wave in [lo, hi] with the given period. Used for the breathing
   colours -- a steady glow and a slow breath are easy to tell apart across
   a room, which a blink rate is not. */
static uint8_t breathe(uint32_t now, uint32_t period, uint8_t lo, uint8_t hi) {
  uint32_t p = now % period;
  uint32_t half = period / 2;
  uint32_t up = (p < half) ? p : (period - p);
  return (uint8_t)(lo + (uint32_t)(hi - lo) * up / half);
}

/*  What the light means
 *    fast red blink   FAULT, latched -- pumps are dead until CLEAR
 *    breathing cyan   refilling
 *    steady blue      spraying
 *    slow amber blink tank under the low threshold
 *    orange breath    chip over TEMP_WARN_C
 *    dim green        idle, level fine
 *    dark             sensor calibration unusable (pct == -1)
 */
static void ledUpdate(uint32_t now) {
  if (ledTestUntil) {                             // LED TEST cycle
    if ((int32_t)(now - ledTestUntil) >= 0) { ledTestUntil = 0; }
    else {
      uint32_t phase = ((ledTestUntil - now) / 400) % 3;
      ledWrite(phase == 0 ? LED_BRIGHT : 0,
               phase == 1 ? LED_BRIGHT : 0,
               phase == 2 ? LED_BRIGHT : 0);
      return;
    }
  }

  if (faulted) {
    ledWrite(((now / 200) % 2) ? LED_BRIGHT : 0, 0, 0);
  } else if (state == ST_REFILL) {
    uint8_t v = breathe(now, 1600, 4, LED_BRIGHT);
    ledWrite(0, v, v);
  } else if (state == ST_SPRAY) {
    ledWrite(0, 0, LED_BRIGHT);
  } else if (chipTempC >= TEMP_WARN_C) {
    uint8_t v = breathe(now, 1000, 6, LED_BRIGHT);
    ledWrite(v, (uint8_t)(v / 3), 0);
  } else if (levelPct < 0) {
    ledWrite(0, 0, 0);                            // no usable calibration
  } else if (levelPct < lowPct) {
    bool on = ((now / 500) % 2) == 0;
    ledWrite(on ? LED_BRIGHT : 0, on ? (uint8_t)(LED_BRIGHT / 2) : 0, 0);
  } else {
    ledWrite(0, LED_DIM, 0);
  }
}

// --------------------------- pump control ----------------------------------
static void sprayStart(uint32_t ms) {
  if (faulted) { Serial.println("ERR faulted"); return; }
  if (ms > SPRAY_MAX_MS) ms = SPRAY_MAX_MS;
  if (ms == 0) {
    digitalWrite(PIN_SPRAY, LOW);
    sprayUntilMs = 0;
    if (state == ST_SPRAY) state = ST_IDLE;
    Serial.println("OK spray off");
    return;
  }
  // v8.11 (2026-12-05, operator): the SPRAY pump is back on the v8.7 SOFT START. v8.9's 3 hard kicks on every
  // spray AND every 5-min keep-prime tripped the PTC fuse on the pump's 5 V path (12-04 21:15, 12-05 12:22: pin
  // HIGH, pump silent until the board lost power). The ramp counts inside the asked time: the spray lasts `ms`.
  if (digitalRead(PIN_SPRAY) != HIGH) pumpPinInit(PIN_SPRAY);     // v8.10
  {
    uint32_t t0 = millis();
    softOn(PIN_SPRAY);
    sprayUntilMs = t0 + ms;
  }
  state = ST_SPRAY;
  Serial.printf("OK spray %lu pad=%d\n", (unsigned long)ms, padLevel(PIN_SPRAY));
}

/* ms == 0 means "run to the policy maximum". A caller that passes an
   explicit duration gets a hard deadman: the pump dies that long after the
   command even if the host never speaks again. waterd re-arms once a second
   with a short value, so a dead Pi cannot leave the refill running. */
static void refillStart(uint32_t ms) {
  if (faulted) { Serial.println("ERR faulted"); return; }
  // Refill ends on the LEVEL. The TOP rail (shorted / flooded probe) cannot
  // say when it is full -> refused. The BOTTOM rail (v7, 2026-10-01) means the
  // probe is DRY: the water is below its tip, which is exactly when the tank
  // needs filling, and a short pulse cannot overfill it - so it is allowed,
  // capped at RAIL_LOW_REFILL_MS per command. v6 refused it and the dashboard
  // refill ran with the pump silently never starting.
  // v8.4.2 (2026-10-30, operator approved): the strip sat at 4095 with the tank at 51 % and the pump was
  // refused. A rail at EITHER end now means short runs only, not a refusal. The "full" rule below stays.
  if (ms == 0 || ms > REFILL_MAX_MS) ms = REFILL_MAX_MS;
  if (sensorRail && ms > RAIL_LOW_REFILL_MS) ms = RAIL_LOW_REFILL_MS;
  if (digitalRead(PIN_REFILL) != HIGH) pumpPinInit(PIN_REFILL);   // v8.10 re-claim the pin before every start
  kickOn(PIN_REFILL);                      // v8.8 hard kick-start (was the v8.7 soft start)
  refillStartMs = millis();
  refillUntilMs = millis() + ms;
  lastHostMs    = millis();
  state = ST_REFILL;
  Serial.printf("OK refill on %lu pad=%d\n", (unsigned long)ms, padLevel(PIN_REFILL));   // v8.10: the PAD, not the register
}

static void refillStop(const char* why) {
  digitalWrite(PIN_REFILL, LOW);
  refillStartMs = 0;
  refillUntilMs = 0;
  if (state == ST_REFILL) state = ST_IDLE;
  Serial.printf("OK refill off %s\n", why);
}

// --------------------------- command parser --------------------------------
// ----------------------------- zone alerts (ESP-NOW, v8) --------------------
// The zone sensor nodes (ZONE1/2/3) send "ALERT ZONE n" ONCE per alert over
// ESP-NOW on channel 1 (the FPMS_Net channel). This board only LISTENS and
// prints each frame to the host as:   ALERT|<sender-mac>|<payload>
// waterd ignores lines that are not "FAULT ..." or "ST ...", so this cannot
// disturb the water protocol. The radio never touches the pump gates, and if
// ESP-NOW fails to start the water functions run exactly as in v7.
static const int  ZN_SLOTS = 8;
static const int  ZN_MAX   = 200;
struct ZoneFrame { uint8_t mac[6]; uint8_t len; char data[ZN_MAX + 1]; };
static ZoneFrame  znBuf[ZN_SLOTS];
static volatile uint8_t znHead = 0, znTail = 0;
static volatile uint32_t znFrames = 0, znDropped = 0;
static portMUX_TYPE znMux = portMUX_INITIALIZER_UNLOCKED;
static bool znUp = false;

// Runs in the Wi-Fi task: copy and leave. No Serial here.
static void onZoneRecv(const uint8_t* mac, const uint8_t* data, int len) {
  portENTER_CRITICAL(&znMux);
  uint8_t next = (znHead + 1) % ZN_SLOTS;
  if (next == znTail) {
    znDropped++;
  } else {
    ZoneFrame& f = znBuf[znHead];
    memcpy(f.mac, mac, 6);
    int n = len < ZN_MAX ? len : ZN_MAX;
    for (int i = 0; i < n; i++) {            // one printable line, always
      char c = (char)data[i];
      f.data[i] = (c >= 32 && c < 127) ? c : '?';
    }
    f.data[n] = 0;
    f.len = (uint8_t)n;
    znHead = next;
    znFrames++;
  }
  portEXIT_CRITICAL(&znMux);
}

static void zoneRadioStart() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_ps(WIFI_PS_NONE);             // power save drops ESP-NOW frames
  esp_wifi_set_promiscuous(true);            // channel can only be set this way
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);
  if (esp_now_init() != ESP_OK) {
    Serial.println("EV espnow init FAILED - water functions unaffected");
    return;
  }
  esp_now_register_recv_cb(onZoneRecv);
  znUp = true;
  uint8_t ch; wifi_second_chan_t sc;
  esp_wifi_get_channel(&ch, &sc);
  Serial.printf("EV espnow ready mac=%s ch=%d\n", WiFi.macAddress().c_str(), ch);
}

static void zoneDrain() {
  while (znTail != znHead) {
    ZoneFrame f;
    portENTER_CRITICAL(&znMux);
    f = znBuf[znTail];
    znTail = (znTail + 1) % ZN_SLOTS;
    portEXIT_CRITICAL(&znMux);
    Serial.printf("ALERT|%02X:%02X:%02X:%02X:%02X:%02X|%s\n",
                  f.mac[0], f.mac[1], f.mac[2], f.mac[3], f.mac[4], f.mac[5], f.data);
  }
}

static void handleLine(char* s) {
  lastHostMs = millis();
  while (*s == ' ') s++;
  for (char* p = s; *p; p++) if (*p >= 97 && *p <= 122) *p -= 32;  // upcase
  if (!*s) return;

  // v8.4.1 (2026-10-30): the closest software gets to off/on - the board cannot cut USB power
  if (!strcmp(s, "DEEPRST")) {
    gatesOff();
    Serial.println("OK deeprst");
    Serial.flush();
    delay(50);
    esp_sleep_enable_timer_wakeup(1500000ULL);
    esp_deep_sleep_start();
  }
  // v8.6 (2026-11-15, operator: "there needs to be a software fix" for the silent pump - no replug):
  // DEEPSLEEP:<s> = both gates off, then deep sleep for s seconds (2..300). In deep sleep the board draws
  // ~10 uA, so a resettable fuse (PTC) on the pump's 5 V path that tripped on the pump's inrush and is held
  // hot by the board's own ~100 mA gets the time to cool and reset - the 1.5 s DEEPRST was too short.
  if (!strncmp(s, "DEEPSLEEP", 9)) {
    const char* q = s + 9;
    while (*q == ':' || *q == ' ' || *q == '=') q++;
    long secs = atol(q);
    if (secs < 2) secs = 2;
    if (secs > 300) secs = 300;
    gatesOff();
    Serial.printf("OK deepsleep %ld\n", secs);
    Serial.flush();
    delay(50);
    esp_sleep_enable_timer_wakeup((uint64_t)secs * 1000000ULL);
    esp_deep_sleep_start();
  }
  if (!strcmp(s, "ID?"))  { Serial.println("ID FPMS-WATER-S3 v8.11"); return; }
  if (!strcmp(s, "ZONES?")) {
    Serial.printf("ZONES espnow=%s mac=%s frames=%lu dropped=%lu\n", znUp ? "up" : "DOWN",
                  WiFi.macAddress().c_str(), (unsigned long)znFrames, (unsigned long)znDropped);
    return;
  }
  if (!strcmp(s, "PING")) { Serial.println("PONG"); return; }
  // v8.4.4 (2026-11-11, operator: refill every 3 runs; the strip read 3880 = "100 %" on a tank that needed water):
  // FULLSTOP 0 = the strip never stops a refill (the host sizes each refill from the sprays it counted).
  if (!strncmp(s, "FULLSTOP", 8)) { if (s[8] == 32) { fullStop = atoi(s + 9) != 0; saveCal(); }
    Serial.printf("OK fullstop=%d\n", fullStop ? 1 : 0); return; }
  if (!strcmp(s, "STAT")) { sendStatus(); return; }

  /* This board's native USB does not wire the CDC control lines to EN, so
     esptool cannot reset it into download mode and a reflash otherwise means
     physically holding BOOT and tapping RESET. Forcing the download-boot flag
     and restarting gets there in software. Gates go down first -- the ROM
     bootloader will not be driving them. */
  if (!strcmp(s, "DFU")) {
    gatesOff();
    Serial.println("OK dfu -- entering download mode");
    Serial.flush();
    delay(150);
    REG_WRITE(RTC_CNTL_OPTION1_REG, RTC_CNTL_FORCE_DOWNLOAD_BOOT);
    esp_restart();
    return;
  }

  if (!strcmp(s, "REBOOT")) {
    gatesOff();
    Serial.println("OK reboot");
    Serial.flush();
    delay(150);
    esp_restart();
    return;
  }


  /* Fire the fault path deliberately. Exercises exactly the code the 33 s
     stuck-sensor rule runs -- enterFault() -> gates down, latch, and the
     FAULT lines that make waterd stop the motors. Without this the headline
     safety requirement could only be verified by reading the source. */
  if (!strcmp(s, "TESTFAULT")) {
    enterFault("TESTFAULT");
    return;
  }

  if (!strcmp(s, "TEMP")) {
    Serial.printf("TEMP %.2f warn=%.0f fault=%.0f\n",
                  chipTempC, TEMP_WARN_C, TEMP_FAULT_C);
    return;
  }

  if (!strncmp(s, "LED", 3)) {
    char* a = s + 3;
    while (*a == ' ') a++;
    if (!strcmp(a, "TEST")) {
      ledTestUntil = millis() + 3600;             // ~3 cycles of R/G/B
      Serial.println("OK led test");
      return;
    }
    if (!strncmp(a, "PIN", 3)) {
      int n = atoi(a + 3);
      if (n < 0 || n > 48) { Serial.println("ERR led pin"); return; }
      ledWrite(0, 0, 0);                          // clear the old pin first
      ledPin = n;
      lr = lg = lb = 255;                         // force a repaint
      saveCal();
      Serial.printf("OK led pin=%d\n", ledPin);
      return;
    }
    if (!strcmp(a, "OFF")) {
      ledTestUntil = 0;
      ledWrite(0, 0, 0);
      Serial.println("OK led off");
      return;
    }
    Serial.printf("LED pin=%d\n", ledPin);
    return;
  }

  // ---- legacy phase6 protocol -------------------------------------------
  // phase6 speaks "SPRAY:<ms>" and "PUMP_OFF". Honour both verbatim so the
  // existing mission code works against this board with no changes beyond
  // fixing its ESP_PORT string.
  if (!strncmp(s, "SPRAY:", 6)) { sprayStart((uint32_t)atol(s + 6)); return; }
  if (!strcmp(s, "PUMP_OFF")) {
    gatesOff();
    sprayUntilMs = 0;
    refillStartMs = 0;
    refillUntilMs = 0;
    if (!faulted) state = ST_IDLE;
    Serial.println("OK pump_off");
    return;
  }
  if (!strncmp(s, "REFILL:", 7)) {
    long rms = atol(s + 7);
    if (rms > 0) refillStart((uint32_t)rms); else refillStop("host");
    return;
  }

  if (!strcmp(s, "STOP") || !strcmp(s, "ESTOP")) {
    gatesOff();
    sprayUntilMs = 0;
    refillStartMs = 0;
    refillUntilMs = 0;
    if (!faulted) state = ST_IDLE;
    Serial.println("OK stop");
    return;
  }

  if (!strcmp(s, "CLEAR")) {
    gatesOff();
    faulted = false;
    faultReason[0] = 0;
    state = ST_IDLE;
    lastRaw = -1;
    sameSinceMs = millis();
    zeroRunActive = false;
    Serial.println("OK cleared");
    return;
  }

  if (!strncmp(s, "SPRAY", 5)) {
    char* a = s + 5;
    while (*a == ' ') a++;
    if (!strcmp(a, "OFF") || !*a) { sprayStart(0); return; }
    sprayStart((uint32_t)atol(a));
    return;
  }

  if (!strncmp(s, "REFILL", 6)) {
    char* a = s + 6;
    while (*a == ' ') a++;
    if (!strcmp(a, "ON"))  { refillStart(0); return; }
    if (!strcmp(a, "OFF") || !*a) { refillStop("host"); return; }
    Serial.println("ERR refill arg");
    return;
  }

  if (!strncmp(s, "CAL", 3)) {
    char* a = s + 3;
    while (*a == ' ') a++;
    if (!strcmp(a, "DRY")) {
      calDry = levelRaw; saveCal();
      Serial.printf("OK cal dry=%d\n", calDry);
      return;
    }
    if (!strcmp(a, "FULL")) {
      calFull = levelRaw; saveCal();
      Serial.printf("OK cal full=%d\n", calFull);
      return;
    }
    if (!strcmp(a, "SHOW") || !*a) {
      Serial.printf("CAL dry=%d full=%d low=%d targ=%d\n",
                    calDry, calFull, lowPct, targetPct);
      return;
    }
    if (!strncmp(a, "SET", 3)) {
      int d, f;
      if (sscanf(a + 3, "%d %d", &d, &f) == 2) {
        calDry = d; calFull = f; saveCal();
        Serial.printf("OK cal dry=%d full=%d\n", calDry, calFull);
      } else {
        Serial.println("ERR cal set");
      }
      return;
    }
    if (!strncmp(a, "LOW", 3)) {
      lowPct = atoi(a + 3); saveCal();
      Serial.printf("OK low=%d\n", lowPct);
      return;
    }
    if (!strncmp(a, "TARG", 4)) {
      targetPct = atoi(a + 4); saveCal();
      Serial.printf("OK targ=%d\n", targetPct);
      return;
    }
    Serial.println("ERR cal");
    return;
  }

  Serial.println("ERR unknown");
}

// ------------------------------- setup -------------------------------------
void setup() {
  // Gates LOW before anything else can possibly energise a pump.
  pumpPinInit(PIN_SPRAY);  digitalWrite(PIN_SPRAY,  LOW);      // v8.10 strongest drive, pad readable
  pumpPinInit(PIN_REFILL); digitalWrite(PIN_REFILL, LOW);
  if (PIN_SENSOR_PWR >= 0) {
    pinMode(PIN_SENSOR_PWR, OUTPUT);
    digitalWrite(PIN_SENSOR_PWR, HIGH);
  }

  Serial.begin(115200);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_LEVEL, ADC_11db);   // full 0..3.3 V swing

  loadCal();

  uint32_t now = millis();
  sameSinceMs = now;
  zeroSinceMs = now;
  tSample = tTelem = tTemp = tLed = now;
  lastHostMs = now;

  chipTempC = temperatureRead();

  // A brief white flash is the one unambiguous "firmware is alive" signal
  // you can read without a serial console.
  neopixelWrite(ledPin, 40, 40, 40);
  delay(150);
  neopixelWrite(ledPin, 0, 0, 0);

  delay(50);
  Serial.println("BOOT FPMS-WATER-S3 v8.11");
  Serial.printf("CAL dry=%d full=%d low=%d targ=%d led=%d tC=%.1f\n",
                calDry, calFull, lowPct, targetPct, ledPin, chipTempC);

  // v8.5 (2026-11-11): the zone RADIO is OFF. Since v8 (10-25) Wi-Fi ran here full time with power save off,
  // only to log ESP-NOW zone alerts that nothing acts on (Cortex hears the zones over UDP). The silent-pump /
  // stuck-board state that only a USB replug clears began 10-29, four days after; refills had worked for weeks
  // on v7. A full-time radio = ~100 mA more and TX bursts on the same USB rail the pump spikes hit.
  // ZONE_RADIO 1 at build time brings it back.
#if defined(ZONE_RADIO) && ZONE_RADIO
  zoneRadioStart();
#else
  WiFi.mode(WIFI_OFF);
  Serial.println("EV radio off (v8.5)");
#endif
}

// -------------------------------- loop -------------------------------------
void loop() {
  uint32_t now = millis();

  // ---- serial intake ----
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == 13) continue;                  // CR
    if (c == 10) {                          // LF
      line[lineLen] = 0;
      handleLine(line);
      lineLen = 0;
    } else if (lineLen < sizeof(line) - 1) {
      line[lineLen++] = c;
    } else {
      lineLen = 0;                          // overlong line -> discard
    }
  }

  // ---- zone alerts received over ESP-NOW ----
  if (znUp) zoneDrain();

  // ---- sampling + stuck detection ----
  if (now - tSample >= SAMPLE_MS) {
    tSample = now;

    rawNow = analogRead(PIN_LEVEL);         // single shot: keeps ADC noise

    static int h[5] = {0, 0, 0, 0, 0};
    static uint8_t hi = 0;
    h[hi++ % 5] = rawNow;
    levelRaw = median5(h[0], h[1], h[2], h[3], h[4]);
    levelPct = pctFromRaw(levelRaw);

    // (v8.3: the v8.1 self-learning calibration is DELETED - one 0-glitch became
    // "empty". Calibration comes only from CAL SET, sent by fpms_water_level.)

    // A reading pinned at a RAIL is noise-free by nature (0 V or 3.3 V), so
    // "identical for 33 s" is EXPECTED there and must not age into a fault.
    bool atRail = (rawNow <= ZERO_EPS) || (rawNow >= RAIL_HI);

    if (atRail) {
      lastRaw = rawNow;                     // never ages into STUCK_VALUE
      sameSinceMs = now;
      if (!railRunActive) {
        railRunActive = true;
        railSinceMs = now;
      } else if (!sensorRail && now - railSinceMs >= RAIL_MS) {
        sensorRail = true;
        railLow = (rawNow <= ZERO_EPS);
        Serial.printf("EV sensor rail raw=%d (%s) - %s, spray still allowed\n", rawNow,
                      railLow ? "probe dry: water below the probe" : "top rail: shorted or flooded",
                      railLow ? "refill allowed in short pulses" : "refill refused");
      }
    } else {
      railRunActive = false;
      if (sensorRail) {
        sensorRail = false;
        railLow = false;
        Serial.printf("EV sensor ok raw=%d\n", rawNow);
      }
      // (a) identical MID-RANGE value held for STUCK_MS: the ADC or the
      //     sensor has genuinely frozen. That stays a latched FAULT.
      if (rawNow == lastRaw) {
        if (now - sameSinceMs >= STUCK_MS && !faulted) enterFault("STUCK_VALUE");
      } else {
        lastRaw = rawNow;
        sameSinceMs = now;
      }
    }
  }

  // ---- on-chip temperature ----
  if (now - tTemp >= TEMP_MS) {
    tTemp = now;
    float t = temperatureRead();
    if (t > -40.0f && t < 150.0f) chipTempC = t;   // ignore obvious garbage

    if (chipTempC >= TEMP_FAULT_C) {
      if (!hotRunActive) { hotRunActive = true; hotSinceMs = now; }
      else if (now - hotSinceMs >= TEMP_FAULT_MS && !faulted) {
        enterFault("OVERTEMP");
      }
    } else {
      hotRunActive = false;
    }
  }

  // ---- RGB status ----
  if (now - tLed >= LED_MS) {
    tLed = now;
    ledUpdate(now);
  }

  // ---- spray timeout ----
  if (sprayUntilMs && (int32_t)(now - sprayUntilMs) >= 0) {
    digitalWrite(PIN_SPRAY, LOW);
    sprayUntilMs = 0;
    if (state == ST_SPRAY) state = ST_IDLE;
    Serial.println("EV spray done");
  }

  // ---- refill supervision ----
  if (state == ST_REFILL) {
    if (refillUntilMs && (int32_t)(now - refillUntilMs) >= 0) refillStop("deadman");
    // v8.4.3 (2026-11-11, operator: "make it so every 3 runs it water refills", strip stuck at 4095 = "full"
    // refused every refill): a STUCK strip (at a rail) cannot say full - ignore it then. The command is
    // still capped at RAIL_LOW_REFILL_MS here and at 2 s by the host, sized to what the sprays used.
    else if (fullStop && levelPct >= targetPct && levelPct >= 0 && !sensorRail) refillStop("full");
    // v8.4 (2026-10-29): SIGNED, like the spray timeout. now is read at the top of loop(); a
    // REFILL parsed later in the same pass sets refillStartMs/lastHostMs = millis() > now, and the
    // unsigned difference wrapped to ~4e9 -> instant "maxtime"/"hostsilent" stop (pump silent).
    else if ((int32_t)(now - refillStartMs) >= (int32_t)REFILL_MAX_MS) refillStop("maxtime");
    else if ((int32_t)(now - lastHostMs)    >= (int32_t)REFILL_HB_MS)  refillStop("hostsilent");
  }

  // ---- fault behaviour: gates stay down, host gets told loudly ----
  if (faulted) {
    gatesOff();
    if (now - tFaultSpam >= FAULT_SPAM_MS) {
      tFaultSpam = now;
      Serial.printf("FAULT %s raw=%d pct=%d\n", faultReason, rawNow, levelPct);
    }
  }

  // ---- telemetry ----
  if (now - tTelem >= TELEM_MS) {
    tTelem = now;
    sendStatus();
    if (!faulted && levelPct >= 0 && levelPct < lowPct)
      Serial.printf("EV low pct=%d\n", levelPct);
  }
}
