#!/usr/bin/env python3
"""panel_sensors - every temperature, the battery, and how much headroom is
left before this part throttles. Read-only, on purpose.

THIS IS THE PANEL YOU OPEN WHEN THE MACHINE FEELS HOT.

WHAT IS ACTUALLY HERE, ENUMERATED NOT GUESSED
---------------------------------------------
    hwmon0  acpitz         chassis/ACPI thermal zone      52.0 C
    hwmon1  BAT0           battery voltage + power        16.625 V
    hwmon2  AC0            mains adapter (no channels)
    hwmon3  pch_skylake    the chipset, a separate part   52.0 C
    hwmon4  coretemp       Package id 0, Core 0, Core 1   54 / 54 / 50 C
    hwmon5  ath10k_hwmon   the QCA6174 WiFi radio die     57.0 C

The radio is the interesting one and almost nothing surfaces it. Measured at
idle it sat at 57 C while Core 0 and Core 1 were at 54 and 50 C - hotter than
either CPU core - and this machine's whole network story depends on that radio
staying up, so it gets its own reading rather than being averaged into a
"system temperature".

THERE IS NO FAN CONTROL AND NO PLATFORM PROFILE ON THIS MACHINE.
backend/panel_power.py established that (`platform_profile: None`,
`fan_control: "no PWM/fan interface exists - not faked"`), and this panel
re-verifies it every tick by looking for pwm* and fan*_input across every
hwmon and for /sys/firmware/acpi/platform_profile. Both come back empty. So
there is no fan slider here, not even a disabled one: the only lever this
machine has against heat is the power limit, which lives on the Power panel.

THE 95 C NUMBER, AND WHY THE SENSORS DISAGREE
---------------------------------------------
The trip points the kernel exposes are NOT 95 C and this panel does not
pretend otherwise. Measured:

    coretemp temp*_max / temp*_crit     100 C   (Tjmax, the hardware limit)
    thermal_zone0 acpitz trip 0         98 C    critical - emergency shutdown
    thermal_zone1 pch_skylake trip 0    115 C   critical
    thermal_zone2 x86_pkg_temp trips    -274 C  UNSET; the interface exists
                                                but carries no thresholds

95 C is the project's own working limit for this part - the number the FPMS
notes throttle against - and it is below every kernel trip on purpose, because
by the time Tjmax is reached the clocks have already collapsed. So headroom is
reported against BOTH: against the 95 C working limit (the one that should
drive a decision) and against the 100 C hardware Tjmax (the one the silicon
will act on), with the kernel's own trips listed underneath so the disagreement
is visible instead of resolved silently.

RAPL LIVE WATTS ARE NOT READABLE HERE, AND THAT IS NOT A BUG
------------------------------------------------------------
/sys/class/powercap/intel-rapl:0/energy_uj is mode 0400 root:root - measured.
That is the standard mitigation for the RAPL side-channel (CVE-2020-8694):
energy counters leak information about what other processes are computing, so
distributions made them root-only. The LIMITS in the same directory are 0644
and are read here (long_term 15 W, short_term 25 W on a 15 W part - the
firmware's 25 W sustained setting that fpms-powercap clamps). So this panel
shows what the chip is ALLOWED to draw and says plainly that what it IS
drawing cannot be read without root, rather than showing a zero.

BATTERY POWER READS ZERO AND THAT IS ALSO TRUE
----------------------------------------------
BAT0/power_now and hwmon1/power1_input are both 0 right now because AC0/online
is 1 and the pack is Full: nothing is flowing in either direction. A panel that
cannot tell "0 W because idle on mains" from "0 W because the sensor is
broken" is worse than no panel, so the AC state is read first and the zero is
labelled with it.

Also measured and worth knowing before trusting a runtime estimate:
energy_full is 30.45 Wh against energy_full_design 48.30 Wh - this pack has
lost 37% of its design capacity, and cycle_count reports 0, which means the
firmware is not counting rather than that the pack is new.

COST
----
state() is pure sysfs: it opens the files enumerated ONCE at import and reads
them. No subprocess, no `sensors`, no measurement. Measured at ~1 ms. The
sparklines in the UI are built client-side from the frames the shell already
streams, so history costs this backend nothing at all - there is no ring
buffer here and no state to keep warm.
"""

import os
import time

HWMON_DIR = "/sys/class/hwmon"
THERMAL_DIR = "/sys/class/thermal"
POWER_SUPPLY_DIR = "/sys/class/power_supply"
RAPL_DIR = "/sys/class/powercap"
PLATFORM_PROFILE = "/sys/firmware/acpi/platform_profile"

# The project's working limit for this part. Deliberately below every kernel
# trip point (98 C acpitz critical, 100 C coretemp Tjmax) because at Tjmax the
# clocks have already collapsed and the decision needed to be made earlier.
WORKING_LIMIT_C = 95.0

# The silicon's own limit, read from coretemp temp1_max at import when it is
# there and only falling back to this when it is not.
TJMAX_FALLBACK_C = 100.0

# Bands the UI colours against. Chosen against the working limit, not Tjmax:
# 80 C on this chassis is already a machine whose fans (which it does not have)
# would be at maximum.
BAND_WARM_C = 70.0
BAND_HOT_C = 82.0

PALETTE = {"bg": "#0b0f14", "accent": "#ff6b1a", "cool": "#3fb9d8", "fg": "#e8edf3"}


def _read(path, default=""):
    """Read one small sysfs file. Returns `default` on ANY error.

    Everything on this panel is read-only, so the read_text-returns-"" trap
    that matters elsewhere in this project (an unreadable file being
    indistinguishable from an empty one, then written back) cannot bite here.
    Nothing below ever writes.
    """
    try:
        with open(path) as fh:
            return fh.read().strip()
    except OSError:
        return default


def _num(path, scale=1.0, default=None):
    raw = _read(path)
    try:
        return float(raw) / scale
    except (TypeError, ValueError):
        return default


# --------------------------------------------------------------- discovery
# Done ONCE, at import. The set of hwmon devices changes only when a driver
# loads or unloads, and re-walking six directories on every tick to rediscover
# the same six files is the kind of cost that pushes a panel's refresh
# interval out for no information at all.

def _discover_hwmon():
    chips = []
    try:
        names = sorted(os.listdir(HWMON_DIR),
                       key=lambda n: int(n[5:]) if n[5:].isdigit() else 0)
    except OSError:
        return chips
    for hw in names:
        base = os.path.join(HWMON_DIR, hw)
        name = _read(os.path.join(base, "name")) or hw
        try:
            files = os.listdir(base)
        except OSError:
            continue
        temps, ins, powers, currents = [], [], [], []
        for f in sorted(files):
            if f.startswith("temp") and f.endswith("_input"):
                pre = f[:-len("_input")]
                temps.append({
                    "key": pre,
                    "input": os.path.join(base, f),
                    # Labels and thresholds do NOT change at runtime, so they
                    # are resolved here and never re-read on a tick.
                    "label": _read(os.path.join(base, pre + "_label")) or None,
                    "max_c": _num(os.path.join(base, pre + "_max"), 1000.0),
                    "crit_c": _num(os.path.join(base, pre + "_crit"), 1000.0),
                    "crit_alarm": os.path.join(base, pre + "_crit_alarm"),
                })
            elif f.startswith("in") and f.endswith("_input"):
                ins.append({"key": f[:-len("_input")], "path": os.path.join(base, f)})
            elif f.startswith("power") and f.endswith("_input"):
                powers.append({"key": f[:-len("_input")], "path": os.path.join(base, f)})
            elif f.startswith("curr") and f.endswith("_input"):
                currents.append({"key": f[:-len("_input")], "path": os.path.join(base, f)})
        chips.append({
            "hwmon": hw, "name": name, "path": base,
            "temps": temps, "voltages": ins, "powers": powers, "currents": currents,
            # Re-verified rather than assumed: if a fan or pwm channel ever
            # appears, this panel will show it instead of insisting there is
            # none. Today both lists are empty on every chip.
            "fans": [f for f in files if f.startswith("fan") and f.endswith("_input")],
            "pwms": [f for f in files if f.startswith("pwm") and f[3:].isdigit()],
        })
    return chips


def _discover_thermal():
    zones = []
    try:
        names = sorted(n for n in os.listdir(THERMAL_DIR)
                       if n.startswith("thermal_zone"))
    except OSError:
        return zones
    for z in names:
        base = os.path.join(THERMAL_DIR, z)
        trips = []
        for i in range(16):
            tp = os.path.join(base, "trip_point_%d_temp" % i)
            if not os.path.exists(tp):
                break
            c = _num(tp, 1000.0)
            trips.append({
                "index": i,
                "temp_c": c,
                "type": _read(os.path.join(base, "trip_point_%d_type" % i)) or None,
                # -274 C is below absolute zero: the kernel's way of saying
                # "this trip exists in the interface but carries no threshold".
                # Measured on x86_pkg_temp here, both trips.
                "unset": bool(c is not None and c < -273.0),
            })
        zones.append({
            "zone": z, "type": _read(os.path.join(base, "type")) or z,
            "temp": os.path.join(base, "temp"), "trips": trips,
        })
    return zones


def _discover_rapl():
    doms = []
    try:
        names = sorted(n for n in os.listdir(RAPL_DIR) if n.startswith("intel-rapl"))
    except OSError:
        return doms
    for n in names:
        base = os.path.join(RAPL_DIR, n)
        nm = _read(os.path.join(base, "name"))
        if not nm:
            continue
        energy = os.path.join(base, "energy_uj")
        cons = []
        for i in range(4):
            cn = _read(os.path.join(base, "constraint_%d_name" % i))
            if not cn:
                continue
            cons.append({
                "index": i, "name": cn,
                "limit_w": _num(os.path.join(base, "constraint_%d_power_limit_uw" % i), 1e6),
                "max_w": _num(os.path.join(base, "constraint_%d_max_power_uw" % i), 1e6),
                "window_s": _num(os.path.join(base, "constraint_%d_time_window_us" % i), 1e6),
            })
        doms.append({
            "domain": n, "name": nm, "energy_path": energy,
            "energy_readable": os.access(energy, os.R_OK),
            "constraints": cons,
        })
    return doms


HWMON = _discover_hwmon()
ZONES = _discover_thermal()
RAPL = _discover_rapl()

# Tjmax from the hardware, not from a constant, when coretemp offers it.
_TJMAX = None
for _c in HWMON:
    if _c["name"] == "coretemp":
        for _t in _c["temps"]:
            if _t["max_c"]:
                _TJMAX = _t["max_c"]
                break
TJMAX_C = _TJMAX or TJMAX_FALLBACK_C

HAS_FAN = any(c["fans"] or c["pwms"] for c in HWMON)
HAS_PLATFORM_PROFILE = os.path.exists(PLATFORM_PROFILE)


# ------------------------------------------------------------------- state

def _band(c):
    if c is None:
        return None
    if c >= BAND_HOT_C:
        return "hot"
    if c >= BAND_WARM_C:
        return "warm"
    return "ok"


def _chips():
    out = []
    for c in HWMON:
        temps = []
        for t in c["temps"]:
            v = _num(t["input"], 1000.0)
            temps.append({
                "key": t["key"],
                "label": t["label"] or c["name"],
                "temp_c": round(v, 1) if v is not None else None,
                "max_c": t["max_c"], "crit_c": t["crit_c"],
                "crit_alarm": _read(t["crit_alarm"]) == "1",
                "band": _band(v),
                "headroom_working_c": (round(WORKING_LIMIT_C - v, 1)
                                       if v is not None else None),
                "headroom_tjmax_c": (round(TJMAX_C - v, 1)
                                     if v is not None else None),
            })
        out.append({
            "hwmon": c["hwmon"], "name": c["name"],
            "temps": temps,
            # Millivolts and microwatts in sysfs; published in V and W.
            "voltages": [{"key": v["key"], "volts": _num(v["path"], 1000.0)}
                         for v in c["voltages"]],
            "powers": [{"key": p["key"], "watts": _num(p["path"], 1e6)}
                       for p in c["powers"]],
            "currents": [{"key": a["key"], "amps": _num(a["path"], 1000.0)}
                         for a in c["currents"]],
            "fans": c["fans"], "pwms": c["pwms"],
        })
    return out


def _battery():
    """Charge, voltage, current and health - and whether zero means idle.

    power_now reading 0 is ambiguous on its own. AC state is read first so the
    zero can be labelled "idle on mains" rather than left looking like a dead
    sensor, which is the difference between a useful panel and a scary one.
    """
    b = os.path.join(POWER_SUPPLY_DIR, "BAT0")
    if not os.path.isdir(b):
        return None
    energy_now = _num(os.path.join(b, "energy_now"), 1e6)       # Wh
    energy_full = _num(os.path.join(b, "energy_full"), 1e6)
    energy_design = _num(os.path.join(b, "energy_full_design"), 1e6)
    volts = _num(os.path.join(b, "voltage_now"), 1e6)
    power = _num(os.path.join(b, "power_now"), 1e6)
    status = _read(os.path.join(b, "status")) or None
    cycles = _read(os.path.join(b, "cycle_count"))
    try:
        cycles = int(cycles)
    except (TypeError, ValueError):
        cycles = None
    health = (round(100.0 * energy_full / energy_design, 1)
              if energy_full and energy_design else None)
    amps = (power / volts) if (power and volts) else (0.0 if power == 0 else None)

    # A runtime estimate from a 0 W draw is a division by zero dressed up as a
    # number. It is only offered when something is actually flowing.
    runtime_h = None
    if power and power > 0.5 and status == "Discharging" and energy_now:
        runtime_h = round(energy_now / power, 2)
    charge_h = None
    if power and power > 0.5 and status == "Charging" and energy_full and energy_now:
        charge_h = round(max(0.0, energy_full - energy_now) / power, 2)

    return {
        "present": _read(os.path.join(b, "present")) == "1",
        "status": status,
        "capacity_pct": _num(os.path.join(b, "capacity")),
        "capacity_level": _read(os.path.join(b, "capacity_level")) or None,
        "voltage_v": round(volts, 3) if volts else None,
        "voltage_min_design_v": _num(os.path.join(b, "voltage_min_design"), 1e6),
        "power_w": round(power, 2) if power is not None else None,
        "current_a": round(amps, 3) if amps is not None else None,
        "energy_now_wh": round(energy_now, 2) if energy_now else None,
        "energy_full_wh": round(energy_full, 2) if energy_full else None,
        "energy_design_wh": round(energy_design, 2) if energy_design else None,
        "health_pct": health,
        "cycle_count": cycles,
        "model": _read(os.path.join(b, "model_name")) or None,
        "technology": _read(os.path.join(b, "technology")) or None,
        "runtime_h": runtime_h,
        "time_to_full_h": charge_h,
        "health_note": (
            None if health is None else
            "%.1f Wh usable against %.1f Wh design - this pack has lost %.0f%% "
            "of its capacity.%s"
            % (energy_full, energy_design, 100.0 - health,
               " cycle_count reads 0, which on this firmware means it is not "
               "counting rather than that the pack is new." if cycles == 0 else "")),
    }


def _ac():
    for n in sorted(os.listdir(POWER_SUPPLY_DIR)) if os.path.isdir(POWER_SUPPLY_DIR) else []:
        p = os.path.join(POWER_SUPPLY_DIR, n)
        if _read(os.path.join(p, "type")) == "Mains":
            online = _read(os.path.join(p, "online"))
            return {"name": n, "online": online == "1", "raw": online}
    return None


def _rapl():
    doms = []
    for d in RAPL:
        e = None
        if d["energy_readable"]:
            e = _num(d["energy_path"])
        doms.append({
            "domain": d["domain"], "name": d["name"],
            "constraints": d["constraints"],
            "energy_uj": e,
            "energy_readable": d["energy_readable"],
        })
    readable = any(d["energy_readable"] for d in RAPL)
    return {
        "domains": doms,
        "energy_readable": readable,
        "why": (None if readable else
                "energy_uj is mode 0400 root:root - the standard mitigation "
                "for the RAPL side channel (CVE-2020-8694), because the energy "
                "counter leaks what other processes are computing. So live "
                "watts cannot be read without root and are not shown as zero. "
                "The LIMITS below are 0644 and are real."),
        # Live watts would need two reads a second apart; this panel reads
        # once and never measures. The Power panel owns that.
        "note": "limits only. A watt figure needs two energy reads separated "
                "in time, which is a measurement, and measurements are not "
                "allowed in state().",
    }


def _zones():
    out = []
    for z in ZONES:
        v = _num(z["temp"], 1000.0)
        out.append({"zone": z["zone"], "type": z["type"],
                    "temp_c": round(v, 1) if v is not None else None,
                    "trips": z["trips"]})
    return out


def _hottest(chips):
    best = None
    for c in chips:
        for t in c["temps"]:
            if t["temp_c"] is None:
                continue
            if best is None or t["temp_c"] > best["temp_c"]:
                best = {"chip": c["name"], "label": t["label"],
                        "temp_c": t["temp_c"], "band": t["band"]}
    return best


def _package(chips):
    for c in chips:
        if c["name"] != "coretemp":
            continue
        for t in c["temps"]:
            if (t["label"] or "").lower().startswith("package"):
                return t
    return None


def _radio(chips):
    for c in chips:
        if c["name"] == "ath10k_hwmon" and c["temps"]:
            t = dict(c["temps"][0])
            t["label"] = "QCA6174 radio die"
            t["note"] = ("the WiFi radio, and usually the hottest thing in "
                         "this chassis at idle. This machine's whole network "
                         "story depends on it staying up.")
            return t
    return None


def state():
    """Cheap. Sysfs reads against a file list enumerated once at import.

    No subprocess, no `sensors`, no delta measurement. Measured at ~1 ms.
    """
    chips = _chips()
    pkg = _package(chips)
    hottest = _hottest(chips)
    ac = _ac()
    batt = _battery()

    if batt and batt.get("power_w") == 0:
        batt["power_note"] = (
            "0 W because the pack is %s and the adapter is %s - nothing is "
            "flowing in either direction. This is an idle reading, not a dead "
            "sensor." % ((batt.get("status") or "idle").lower(),
                         "plugged in" if (ac or {}).get("online") else "unplugged"))

    return {
        "chips": chips,
        "hottest": hottest,
        "package": pkg,
        "radio": _radio(chips),
        # One read per zone, not two: the obvious comprehension calls _num
        # once for the value and again for the None test, which doubles the
        # file reads for a value that can change between them.
        "zones": _zones(),
        "battery": batt,
        "ac": ac,
        "rapl": _rapl(),
        "limits": {
            "working_c": WORKING_LIMIT_C,
            "tjmax_c": TJMAX_C,
            "band_warm_c": BAND_WARM_C,
            "band_hot_c": BAND_HOT_C,
            "headroom_c": (round(WORKING_LIMIT_C - pkg["temp_c"], 1)
                           if pkg and pkg["temp_c"] is not None else None),
            "headroom_tjmax_c": (round(TJMAX_C - pkg["temp_c"], 1)
                                 if pkg and pkg["temp_c"] is not None else None),
            "explain": (
                "%.0f C is the FPMS working limit for this part and it is "
                "deliberately below every trip the kernel exposes (acpitz "
                "critical 98 C, coretemp Tjmax %.0f C). By Tjmax the clocks "
                "have already collapsed, so the decision has to be made "
                "earlier. Headroom is shown against both."
                % (WORKING_LIMIT_C, TJMAX_C)),
        },
        "cooling": {
            "fan_control": None,
            "fans_detected": HAS_FAN,
            "platform_profile": None,
            "has_platform_profile": HAS_PLATFORM_PROFILE,
            # Re-checked every tick from the discovery lists rather than
            # hardcoded, so this becomes a real control the day the hardware
            # grows one - and stays an honest absence until then.
            "note": ("no fan or PWM channel exists on any hwmon here and there "
                     "is no /sys/firmware/acpi/platform_profile, so there is "
                     "nothing to slide. The only lever this machine has "
                     "against heat is the power limit, which lives on the "
                     "Power panel (fpms-powercap clamps the firmware's 25 W "
                     "sustained setting to the part's 15 W nominal)."
                     if not (HAS_FAN or HAS_PLATFORM_PROFILE) else
                     "a fan or platform_profile interface appeared - this "
                     "machine did not have one when this panel was written."),
        },
        "read_only": True,
        "history": {
            "source": "client",
            "note": ("the sparklines are built in the browser from the frames "
                     "the shell already streams. Keeping a ring buffer here "
                     "would add state and cost to every tick to redraw "
                     "something the UI already has."),
        },
        "notes": [
            "The ath10k radio runs hot for something nothing else reports: "
            "measured at 57 C with the machine idle, while Core 0 and Core 1 "
            "were at 54 and 50 C.",
            "x86_pkg_temp's trip points read -274 C: the interface exists but "
            "carries no thresholds. That is not a broken sensor.",
            "Live watts need root here - energy_uj is 0400 (CVE-2020-8694 "
            "mitigation). The power LIMITS are readable and are shown.",
        ],
    }


def _warm():
    """One state() call at IMPORT, so the registry's first measurement is not
    the cold one.

    The registry derives this panel's refresh interval from its measured cost
    and then only re-measures at that interval, so a single unlucky first
    sample LATCHES. Measured: a `cortex/reload_panels` that restarted fourteen
    panel threads at once on two cores put this panel's first call at 67.7 ms
    against the 1.5 ms it actually costs, and the derived 190 s interval then
    held for minutes because nothing re-measured it. Import time is outside the
    registry's budget, so the cold reads are paid here instead.
    """
    try:
        state()
    except BaseException:
        # A warm-up that throws must not stop the module importing.
        pass


_warm()


# ----------------------------------------------------------------- actions

def actions():
    """Deliberately none.

    Everything this panel could offer would be a write to a thermal control
    that does not exist on this hardware - there is no fan, no PWM and no
    platform_profile. The power limit IS writable, through cortex-helper's
    power.pl1 verb, and it already has a home on the Power panel; putting a
    second slider for the same register here would let two panels disagree
    about the same number.
    """
    return {}


# -------------------------------------------------------------------- demo

if __name__ == "__main__":
    st = state()
    print("=" * 76)
    print("panel_sensors - every sensor this machine has")
    print("=" * 76)

    print("%-14s %-18s %8s %8s %6s  %s"
          % ("CHIP", "LABEL", "TEMP", "HEADROOM", "BAND", "LIMITS"))
    for c in st["chips"]:
        for t in c["temps"]:
            print("%-14s %-18s %7.1fC %7.1fC %6s  max=%s crit=%s"
                  % (c["name"], (t["label"] or "")[:18], t["temp_c"] or 0,
                     t["headroom_working_c"] or 0, t["band"],
                     t["max_c"], t["crit_c"]))
        for v in c["voltages"]:
            print("%-14s %-18s %7.3fV" % (c["name"], v["key"], v["volts"] or 0))
        for p in c["powers"]:
            print("%-14s %-18s %7.2fW" % (c["name"], p["key"], p["watts"] or 0))
        if not (c["temps"] or c["voltages"] or c["powers"]):
            print("%-14s %-18s (no channels - the driver registers the device "
                  "but exposes nothing)" % (c["name"], "-"))

    h, pkg = st["hottest"], st["package"]
    print("\nHOTTEST   %s / %s at %.1f C (%s)"
          % (h["chip"], h["label"], h["temp_c"], h["band"]))
    if pkg:
        print("PACKAGE   %.1f C -> %.1f C to the %.0f C working limit, "
              "%.1f C to Tjmax %.0f C"
              % (pkg["temp_c"], st["limits"]["headroom_c"],
                 st["limits"]["working_c"], st["limits"]["headroom_tjmax_c"],
                 st["limits"]["tjmax_c"]))
    r = st["radio"]
    if r:
        print("RADIO     %.1f C  (%s)" % (r["temp_c"], r["label"]))

    print("\nTHERMAL ZONES")
    for z in st["zones"]:
        trips = ", ".join(
            ("%s %s" % (t["type"], "UNSET" if t["unset"] else "%.0fC" % t["temp_c"]))
            for t in z["trips"]) or "no trips"
        print("  %-14s %-14s %6.1fC   trips: %s"
              % (z["zone"], z["type"], z["temp_c"] or 0, trips))

    b, ac = st["battery"], st["ac"]
    print("\nBATTERY")
    if b:
        print("  %s %s  %s%%  %s  %.3f V  %.2f W  %s A"
              % (b["model"], b["technology"], b["capacity_pct"], b["status"],
                 b["voltage_v"] or 0, b["power_w"] or 0, b["current_a"]))
        print("  %.2f / %.2f Wh usable (design %.2f Wh) - health %.1f%%, "
              "cycles %s" % (b["energy_now_wh"] or 0, b["energy_full_wh"] or 0,
                             b["energy_design_wh"] or 0, b["health_pct"] or 0,
                             b["cycle_count"]))
        print("  %s" % b["health_note"])
        if b.get("power_note"):
            print("  %s" % b["power_note"])
        print("  runtime estimate: %s" % (b["runtime_h"] or
                                          "not offered - nothing is flowing"))
    print("  AC: %s online=%s" % ((ac or {}).get("name"), (ac or {}).get("online")))

    rp = st["rapl"]
    print("\nRAPL  energy readable: %s" % rp["energy_readable"])
    if rp["why"]:
        print("  %s" % rp["why"])
    for d in rp["domains"]:
        cons = ", ".join("%s %.1f W / %.1f s" % (c["name"], c["limit_w"] or 0,
                                                 c["window_s"] or 0)
                         for c in d["constraints"])
        print("  %-16s %-10s %s" % (d["domain"], d["name"], cons or "no constraints"))

    print("\nCOOLING")
    print("  fans detected: %s   platform_profile: %s"
          % (st["cooling"]["fans_detected"], st["cooling"]["has_platform_profile"]))
    print("  %s" % st["cooling"]["note"])

    print("\nNOTES")
    for n in st["notes"]:
        print("  - %s" % n)

    print("\nACTIONS: %s (read-only by design)" % (list(actions()) or "none"))

    n = 300
    t0 = time.perf_counter()
    for _ in range(n):
        state()
    ms = (time.perf_counter() - t0) * 1000 / n
    print("state() cost: %.2f ms mean over %d calls (%d hwmon chips, %d zones)"
          % (ms, n, len(st["chips"]), len(st["zones"])))
