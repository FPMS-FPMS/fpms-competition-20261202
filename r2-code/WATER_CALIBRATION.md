# Water subsystem — working calibration (2026-08-25)

Captured after the first refill that actually filled the tank (it overfilled
and spilled, which is how we know it was genuinely full).

    dry  = 373     captured at a confirmed-empty tank
    full = 2008    captured at a genuinely-full tank  <- FIRST valid one ever
    targ = 90      refill stops here (firmware, NVS)
    low  = 10

These live in the ESP32 NVS (`prefs`), NOT in git. Re-flashing the board
loses them. Restore with:

    curl -X POST "http://127.0.0.1:8087/cmd?c=CAL%20SET%20373%202008"
    curl -X POST "http://127.0.0.1:8087/cmd?c=CAL%20TARG%2090"

## Why refills never worked before

The firmware rule is `levelPct >= targetPct -> refillStop("full")`
(fpms_water.ino:638). The probe reads HIGH when wet, so on an EMPTY tank it
reported 91-100% and the board killed every activation after ~0.5s. A
diaphragm pump cannot prime or lift in 0.5s bursts, so nothing ever arrived
and the tank never filled. This is the real cause of "spray output declined
run over run" — the tank was never being refilled.

The old `full=1796` was captured against a stale `dry=1083`; the probe had
drifted ~700 counts, so pct saturated at 100 and the low-water cutoff was
unreachable.

## Probe caveat

The probe responds to being SPLASHED, not to volume: one 1.5s pulse takes it
from 373 to ~1945, then it decays ~1 count/s for 20+ minutes. Do not trust an
absolute reading taken within minutes of pumping. Only a settled reading, or
the change across a spray, means anything.
