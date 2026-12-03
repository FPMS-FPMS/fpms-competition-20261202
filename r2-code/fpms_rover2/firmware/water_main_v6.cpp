#include <Arduino.h>
/* ============================================================================
 * FPMS Water Subsystem  --  ESP32-S3
 * ----------------------------------------------------------------------------
 *  D4  GPIO4   spray  MOSFET gate   (active HIGH, 10k pulldown at the board)
 *  D5  GPIO5   refill MOSFET gate   (active HIGH, 10k pulldown at the board)
 *  D7  GPIO7   analog water sensor  (ADC1_CH6)
 *
 *  Line protocol @115200, newline terminated, ASCII. Host = Raspberry Pi.
 *
 *  SAFETY CONTRACT
 *    - Both gates are driven LOW as the very first act of setup().
 *    - Every pump activation is time-bounded. Nothing latches on forever.
 *    - Sensor stuck at an identical MID-RANGE value for 33 s -> FAULT, all off.
 *    - Sensor pinned at a RAIL (~0 or ~4095) for 3 s -> SENSOR state, NOT a
 *      fault (v6): refill refused, spray allowed (always time-bounded),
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
#include "esp_system.h"
#include "soc/rtc_cntl_reg.h"

// ----------------------------- pin map -------------------------------------
static const int PIN_SPRAY      = 4;
static const int PIN_REFILL     = 5;
static const int PIN_LEVEL      = 7;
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
static bool     sensorRail    = false;   // v6: probe dry / unplugged / shorted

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
static void gatesOff() {
  digitalWrite(PIN_SPRAY,  LOW);
  digitalWrite(PIN_REFILL, LOW);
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
  prefs.putInt("led",  ledPin);
  prefs.end();
}

static void loadCal() {
  prefs.begin("fpmswater", true);
  calDry    = prefs.getInt("dry",  DEF_DRY);
  calFull   = prefs.getInt("full", DEF_FULL);
  lowPct    = prefs.getInt("low",  DEF_LOW_PCT);
  targetPct = prefs.getInt("targ", DEF_TARGET_PCT);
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
  digitalWrite(PIN_SPRAY, HIGH);
  sprayUntilMs = millis() + ms;
  state = ST_SPRAY;
  Serial.printf("OK spray %lu\n", (unsigned long)ms);
}

/* ms == 0 means "run to the policy maximum". A caller that passes an
   explicit duration gets a hard deadman: the pump dies that long after the
   command even if the host never speaks again. waterd re-arms once a second
   with a short value, so a dead Pi cannot leave the refill running. */
static void refillStart(uint32_t ms) {
  if (faulted) { Serial.println("ERR faulted"); return; }
  // Refill ends on the LEVEL. A rail reading cannot say when it is full.
  if (sensorRail) { Serial.println("ERR sensor rail - cannot measure the level, refill refused"); return; }
  if (ms == 0 || ms > REFILL_MAX_MS) ms = REFILL_MAX_MS;
  digitalWrite(PIN_REFILL, HIGH);
  refillStartMs = millis();
  refillUntilMs = millis() + ms;
  lastHostMs    = millis();
  state = ST_REFILL;
  Serial.printf("OK refill on %lu\n", (unsigned long)ms);
}

static void refillStop(const char* why) {
  digitalWrite(PIN_REFILL, LOW);
  refillStartMs = 0;
  refillUntilMs = 0;
  if (state == ST_REFILL) state = ST_IDLE;
  Serial.printf("OK refill off %s\n", why);
}

// --------------------------- command parser --------------------------------
static void handleLine(char* s) {
  lastHostMs = millis();
  while (*s == ' ') s++;
  for (char* p = s; *p; p++) if (*p >= 97 && *p <= 122) *p -= 32;  // upcase
  if (!*s) return;

  if (!strcmp(s, "ID?"))  { Serial.println("ID FPMS-WATER-S3 v6"); return; }
  if (!strcmp(s, "PING")) { Serial.println("PONG"); return; }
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

  /* PIN TEST <gpio> <ms> -- drive one GPIO high for a bounded time.
     For finding which pin a MOSFET is actually on when the silkscreen
     labelling is in doubt. Only pins on the whitelist are allowed: on an
     N8R8 module 26-32 are SPI flash and 33-37 are octal PSRAM, and driving
     any of those hangs the chip instantly. 19/20 are native USB, 43/44 are
     UART0, and 0/3/45/46 are strapping pins. */
  if (!strncmp(s, "PIN", 3)) {
    char* a = s + 3;
    while (*a == ' ') a++;
    if (!strncmp(a, "TEST", 4)) {
      int gp = -1, ms = 1500;
      if (sscanf(a + 4, "%d %d", &gp, &ms) < 1) {
        Serial.println("ERR pin test <gpio> [ms]");
        return;
      }
      static const int SAFE[] = {1,2,4,5,6,7,8,9,10,11,12,13,14,15,16,17,
                                 18,21,38,39,40,41,42,47,48};
      bool ok = false;
      for (unsigned i = 0; i < sizeof(SAFE)/sizeof(SAFE[0]); i++)
        if (SAFE[i] == gp) { ok = true; break; }
      if (!ok) {
        Serial.printf("ERR pin %d not safe to drive\n", gp);
        return;
      }
      if (ms < 50)   ms = 50;
      if (ms > 5000) ms = 5000;
      pinMode(gp, OUTPUT);
      digitalWrite(gp, HIGH);
      Serial.printf("OK pin %d high %d ms\n", gp, ms);
      Serial.flush();
      delay(ms);
      digitalWrite(gp, LOW);
      // Leave the two real gates authoritative afterwards.
      digitalWrite(PIN_SPRAY,  LOW);
      digitalWrite(PIN_REFILL, LOW);
      Serial.printf("OK pin %d low\n", gp);
      return;
    }
    Serial.println("ERR pin");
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
  pinMode(PIN_SPRAY,  OUTPUT); digitalWrite(PIN_SPRAY,  LOW);
  pinMode(PIN_REFILL, OUTPUT); digitalWrite(PIN_REFILL, LOW);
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
  Serial.println("BOOT FPMS-WATER-S3 v5");
  Serial.printf("CAL dry=%d full=%d low=%d targ=%d led=%d tC=%.1f\n",
                calDry, calFull, lowPct, targetPct, ledPin, chipTempC);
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

  // ---- sampling + stuck detection ----
  if (now - tSample >= SAMPLE_MS) {
    tSample = now;

    rawNow = analogRead(PIN_LEVEL);         // single shot: keeps ADC noise

    static int h[5] = {0, 0, 0, 0, 0};
    static uint8_t hi = 0;
    h[hi++ % 5] = rawNow;
    levelRaw = median5(h[0], h[1], h[2], h[3], h[4]);
    levelPct = pctFromRaw(levelRaw);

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
        Serial.printf("EV sensor rail raw=%d (probe dry, unplugged or shorted) - "
                      "refill refused, spray still allowed\n", rawNow);
      }
    } else {
      railRunActive = false;
      if (sensorRail) {
        sensorRail = false;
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
    if (sensorRail) refillStop("sensor");
    else if (refillUntilMs && (int32_t)(now - refillUntilMs) >= 0) refillStop("deadman");
    else if (levelPct >= targetPct && levelPct >= 0) refillStop("full");
    else if (now - refillStartMs >= REFILL_MAX_MS) refillStop("maxtime");
    else if (now - lastHostMs    >= REFILL_HB_MS)  refillStop("hostsilent");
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
