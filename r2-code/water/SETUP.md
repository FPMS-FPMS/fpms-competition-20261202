# FPMS Water Subsystem

Spray pump, refill pump and tank level sensor on a dedicated ESP32-S3.
**Built, flashed, calibrated and tested on hardware 2026-08-24.**

---

## Verified working

| Thing | Evidence |
|---|---|
| Spray pump, GPIO 4 | drained tank 1647 → 600 raw (91% → 33%) |
| Refill pump, GPIO 5 | refilled 680 → 1719 (37% → 95%) in ~5 s, auto-stopped at target |
| Water sensor, GPIO 7 | tracks both directions, calibrated |
| RGB LED, GPIO 48 | operator-confirmed green |
| Internal temp sensor | `tC` in every telemetry line |
| 4-second stall rule | fired for real, killed pumps **and motors** |
| Board fault → motor stop | `TESTFAULT` → `phase6:200, mqtt:ok` |
| Commands refused while faulted | spray attempt rejected, gates stayed down |
| Buttonless reflash | four flashes with no BOOT/RESET |

---

## Files

| Thing | Location |
|---|---|
| Firmware source | `~/water/fpms_water/fpms_water.ino` |
| PlatformIO project | `~/water/pio_water/` |
| Supervisor | `~/water/waterd.py` |
| Calibration console | `~/water/watertool.py` |
| Pin diagnostics | `~/water/pintest.sh` |
| Flash script | `~/water/flash.sh` |
| systemd unit | `/etc/systemd/system/fpms-waterd.service` (enabled) |
| Water-aware phase6 **copy** | `~/fpms_phase6_water.py` |
| Pristine originals | `fpms_phase6_run.py`, `INTERNATIONALS_ROVER2.py` — md5 `8dc5b4c3…`, **untouched** |
| Fault flag | `~/water/WATER_FAULT` |

Calibration lives in NVS on the board and survives reflashing:
`dry=0 full=1796 low=10 targ=90 led=48`.

---

## Daily use

`waterd` owns the serial port. Always go through its HTTP API — two readers
on one port steal each other's bytes.

```bash
curl -s localhost:8087/status                  # level, state, fault, temp
curl -sX POST "localhost:8087/spray?ms=3000"   # spray
curl -sX POST localhost:8087/refill            # guarded refill to target
curl -sX POST localhost:8087/drain             # spray down to empty
curl -sX POST localhost:8087/stop              # everything off
curl -sX POST localhost:8087/clear             # clear a latched fault
curl -sX POST "localhost:8087/cmd?c=STAT"      # any raw board command
```

---

## The safety rules

**33 seconds — sensor stuck.** Identical raw ADC value, or a reading pinned
at ~zero, for 33 s. Latches a FAULT. The board drops both gates itself in
firmware; `waterd` then stops the motors. This one *does* stop the rover,
because a lying level sensor is a different class of problem from a failed
pump.

**4 seconds — drain stall.** While draining, the level must fall by 20
counts within any 4 s window or **everything** stops: pumps, MOSFETs,
motors. Progress is measured against the *lowest* level seen, not the
previous sample — otherwise sensor noise resets the timer forever and hides
exactly the stall being guarded against. A healthy pump moves ~30–35
counts/second, clearing this by about 7×.

**4 seconds — refill stall.** The mirror: the level must *rise*, or no water
is arriving and an R385 diaphragm is running dry. This stops the pump but
deliberately **not** the motors — a failed refill at the lake is a mission
failure, not a safety emergency.

**Deadmans.** Every pump activation is time-bounded in firmware. `waterd`
re-arms once a second with a 2.5 s window, so if the Pi dies mid-operation
the pump stops within 2.5 s on its own.

### What a fault does, in order
1. Board drops both gates, in firmware, and latches.
2. `waterd` writes `STOP` and `PUMP_OFF` back to the board.
3. `waterd` POSTs `/api/stop` on phase6 → `stop_requested` → drive loops halt.
4. `waterd` publishes an MQTT stop to `fpms-cored`.
5. Flag file written, so the state survives a `waterd` restart.

While faulted, every pump command is refused until `CLEAR`.

> **Honest limitation.** phase6's motor stop is *cooperative*, not a hardware
> cut. `/api/stop` sets a flag that drive loops poll; a loop wedged inside a
> blocking `sleep` keeps turning until it next checks. (`stop_bot()` called
> bare is a no-op in this build — the code that would zero the motors sits
> after an unconditional `return`.) That is a pre-existing phase6 bug, not
> something the water system introduced. Fixable on request.

---

## The RGB LED

| Colour | Meaning |
|---|---|
| White flash | booting |
| Dim green | idle, level fine |
| Steady blue | spraying |
| Breathing cyan | refilling |
| Slow amber blink | tank under 10% |
| Orange breath | chip over 75 °C |
| Fast red blink | FAULT latched |
| Dark | calibration unusable |

Pin persists in NVS. `LED PIN 38` if you ever swap to a v1.0 DevKitC.
`LED TEST` cycles red/green/blue.

---

## Reflashing

No buttons needed any more:

```bash
cd ~/water/pio_water && ~/.local/bin/pio run
sudo systemctl stop fpms-waterd
bash ~/water/flash.sh
sudo systemctl start fpms-waterd
```

> The one-time BOOT+RESET was only ever needed because the board shipped
> running a TinyUSB demo with no reset handshake, and entering ROM download
> mode latches until a real reset. The firmware now uses the chip's hardware
> USB-Serial/JTAG, which esptool resets by itself.

---

## Commands

| Command | Effect |
|---|---|
| `ID?` `PING` `STAT` `TEMP` | identify / status / chip temperature |
| `SPRAY:3000` or `SPRAY 3000` | spray, capped 10 s |
| `PUMP_OFF` | both pumps off |
| `REFILL:2500` / `REFILL ON|OFF` | refill, bounded or to policy max |
| `STOP` / `ESTOP` | everything off |
| `CLEAR` | clear a latched fault |
| `CAL FULL|DRY|SHOW` | capture / show calibration |
| `CAL SET <dry> <full>` | set both |
| `CAL LOW <pct>` / `CAL TARG <pct>` | thresholds |
| `LED PIN <n>` / `LED TEST` / `LED OFF` | RGB control |
| `PIN TEST <gpio> [ms]` | drive one safe GPIO high — for finding a mis-wired pin |
| `TESTFAULT` | fire the fault path deliberately |
| `DFU` / `REBOOT` | download mode / restart |

`SPRAY:<ms>` and `PUMP_OFF` are the legacy phase6 spellings, kept so the
existing mission code works unchanged.

`PIN TEST` refuses unsafe pins. On this **N8R8** module 26–32 are SPI flash
and 33–37 are octal PSRAM; driving either hangs the chip instantly.

---

## Things learned the hard way

**The spray pump failure was a loose jumper, not the design.** Symptom:
GPIO 4 asserted (`digitalRead` confirmed the pad high), 12 V was present,
but no water moved. The decisive test was touching the SIG wire to the
board's own `3V3` — the pump ran. Since a GPIO high and the 3V3 rail are the
*same voltage*, that ruled out drive level and grounding in one step and left
only the connection. Reseating fixed it. Worth remembering as the first test
for any "MOSFET does nothing" symptom.

**Level reads high straight after a refill, then settles.** It stopped at 95%
and settled to ~83% about 30 s later — inflow turbulence wets the probe above
the true waterline. Harmless (it errs toward under-filling), but do not treat
a reading taken during flow as the real level.

**The probe drifts on DC.** From a cold start it wandered 1628 → 1884 → 1753
before settling to ±18 counts. That is polarisation of a resistive probe, and
it is also why the probe will slowly corrode. Powering its `+` from a spare
GPIO instead of 3V3 would fix both — a small rewire, worth doing before any
long deployment.

**Calibrate from an average, not a sample.** A single reading can be 130
counts off. 25 s of averaging gave a stable 1796.

---

## Still to do

- **The lake approach.** LiDAR cannot range on water — a flat surface
  reflects specularly, `_front_gap()` returns 9999, and the measured
  front-stop that fixed the node collisions will not fire at a water's edge.
  A physical marker or kerb at the water is needed before any autonomous
  approach.
- **`sr_pick_mid()` will refuse an off-map lake waypoint.** It clamps every
  candidate to the arena bounds with a 115 mm margin, so a target outside
  1000×1200 is rejected outright. Needs an explicit exemption for the refill
  mission, not a bounds nudge.
- **Intake tube deploy servo** — not implemented. Per the wiring decision it
  lives on the Rosmaster `S1` header, driven from the Pi. The STM board
  latches its last command, so a crash mid-fill leaves the tube deployed;
  servo stow should join motor zeroing in the shutdown sequence.
- **A true dry calibration point.** `dry=0` is a good approximation for a
  resistive probe, but a measured value would be better. Lift the sensor
  clear of the water and run `watertool.py caldry` — but note it will fault
  on the 33 s zero rule if left out, which is correct behaviour.
- **Switching phase6 over.** `~/fpms_phase6_water.py` routes spray through
  `waterd`. Not required for the water system to work; only for the *mission*
  to spray through the new board.
  ```bash
  sudo systemctl stop fpms-phase6
  cp ~/fpms_phase6_run.py ~/fpms_phase6_BACKUP_$(date +%Y%m%d_%H%M%S).py
  cp ~/fpms_phase6_water.py ~/fpms_phase6_run.py
  sudo systemctl start fpms-phase6
  ```
  Revert: `cp ~/INTERNATIONALS_ROVER2.py ~/fpms_phase6_run.py`
