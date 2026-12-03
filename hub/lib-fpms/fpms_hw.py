"""FPMS hardware controls - one registry of every control this laptop really has.

Shared by `fpms-hw` (the operator's command, runs as the user) and
`fpms-hwctl` (the root half, the only thing sudo is allowed to run without a
password). Every control here was verified to exist on this Acer R5-571TG on
2026-09-14; nothing is faked. Things the hardware does NOT expose are listed
in NOT_CONTROLLABLE with the reason, instead of being pretended.

SAFETY RULES, enforced in code, not in documentation:
  - No arbitrary paths or commands: a control is a name from CONTROLS and a
    value checked against that control's allowed set or range.
  - Every sysfs write is read back and compared (sysfs writes fail silently).
  - The USB stick that holds the root filesystem can never be switched off.
  - Controls that can cut the rover link or stop the machine booting FPMS OS
    are marked `risky` and refuse to run without --i-know.
  - PL1 is capped at 15 W: this chip has no fan control and a thermal ceiling,
    and fpms-selfheal re-clamps anything higher within 120 s anyway.
"""
import glob, json, os, re, subprocess

CPU = "/sys/devices/system/cpu"
PSTATE = CPU + "/intel_pstate"
RAPL = "/sys/class/powercap/intel-rapl:0"
BL = "/sys/class/backlight/intel_backlight"
DGPU = "/sys/bus/pci/devices/0000:01:00.0"
WIFI_IF = "wlp2s0"
SAVED = "/etc/fpms/hw.conf"


class Refused(Exception):
    pass


def rd(path, default=None):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return default


def wr(path, value):
    """Write, then read back. Raises on any mismatch - never reports a silent failure."""
    value = str(value)
    try:
        with open(path, "w") as f:
            f.write(value)
    except OSError as e:
        raise Refused("kernel refused %s <- %s: %s" % (path, value, e.strerror))
    back = rd(path)
    if back is None:
        raise Refused("could not read back %s" % path)
    # multi-choice files show the active value in [brackets]
    m = re.search(r"\[([^\]]+)\]", back)
    active = m.group(1) if m else back
    if active != value:
        raise Refused("wrote %s to %s but it reads %s" % (value, path, active))


def run(argv, timeout=10):
    try:
        r = subprocess.run(argv, capture_output=True, text=True, timeout=timeout)
    except (OSError, subprocess.TimeoutExpired) as e:
        raise Refused("%s failed: %s" % (argv[0], e))
    if r.returncode != 0:
        raise Refused("%s exited %d: %s" % (argv[0], r.returncode, (r.stderr or r.stdout).strip()[:200]))
    return r.stdout


def bracket(path):
    v = rd(path)
    if v is None:
        return None
    m = re.search(r"\[([^\]]+)\]", v)
    return m.group(1) if m else v


def cpus():
    return sorted(glob.glob(CPU + "/cpu[0-9]*"), key=lambda p: int(re.sub(r"\D", "", os.path.basename(p))))


def i915():
    for c in sorted(glob.glob("/sys/class/drm/card[0-9]")):
        if os.path.basename(os.path.realpath(c + "/device/driver")) == "i915":
            return c
    return None


def root_usb_ports():
    """USB device names (e.g. '2-2') that back any mounted block device."""
    protected = set()
    for line in (rd("/proc/mounts") or "").splitlines():
        dev = line.split()[0]
        if not dev.startswith("/dev/sd"):
            continue
        blk = re.sub(r"\d+$", "", os.path.basename(dev))
        path = os.path.realpath("/sys/block/%s/device" % blk)
        for part in path.split("/"):
            if re.fullmatch(r"\d+-[\d.]+", part):
                protected.add(part)
    return protected


# ---------------------------------------------------------------- USB devices
USB = {  # control name -> (usb port, what it is)
    "webcam": ("1-7", "Realtek HD WebCam"),
    "touchscreen": ("1-6", "ELAN touchscreen"),
    "fingerprint": ("1-9", "ELAN fingerprint reader (no driver)"),
    "cardreader": ("1-8", "Realtek RTS5129 SD card reader"),
    "bluetooth-usb": ("1-5", "QCA6174 Bluetooth USB function (btusb is blacklisted)"),
}


def usb_get(port):
    a = rd("/sys/bus/usb/devices/%s/authorized" % port)
    return None if a is None else ("on" if a == "1" else "off")


def usb_set(port, value):
    if port in root_usb_ports():
        raise Refused("USB %s holds a mounted filesystem (the root stick) - switching it off would kill the machine" % port)
    wr("/sys/bus/usb/devices/%s/authorized" % port, "1" if value == "on" else "0")


# ---------------------------------------------------------------- I2C devices
I2C = {  # control -> (i2c device, driver, what)
    "touchpad": ("i2c-ELAN0511:00", "i2c_hid_acpi", "ELAN0511 precision touchpad"),
    "sensor-hub": ("i2c-ITE8350:00", "i2c_hid_acpi", "ITE IT8350 sensor hub (accelerometer, hinge sensor)"),
}


def i2c_get(dev, drv):
    return "on" if os.path.exists("/sys/bus/i2c/drivers/%s/%s" % (drv, dev)) else "off"


def i2c_set(dev, drv, value):
    if i2c_get(dev, drv) == value:
        return
    if not os.path.exists("/sys/bus/i2c/devices/%s" % dev):
        raise Refused("%s is not present" % dev)
    try:
        with open("/sys/bus/i2c/drivers/%s/%s" % (drv, "bind" if value == "on" else "unbind"), "w") as f:
            f.write(dev)
    except OSError as e:
        raise Refused("kernel refused to %s %s: %s" % ("bind" if value == "on" else "unbind", dev, e.strerror))
    if i2c_get(dev, drv) != value:
        raise Refused("%s did not change state" % dev)


# ---------------------------------------------------------------- CPU
def set_epp(v):
    for c in cpus():
        p = c + "/cpufreq/energy_performance_preference"
        if os.path.exists(p):
            wr(p, v)


def set_governor(v):
    for c in cpus():
        p = c + "/cpufreq/scaling_governor"
        if os.path.exists(p):
            wr(p, v)


def set_perf(kind, v):
    lo, hi = int(rd(PSTATE + "/min_perf_pct")), int(rd(PSTATE + "/max_perf_pct"))
    if kind == "max" and v < lo:
        raise Refused("max-perf %d%% is below min-perf %d%%" % (v, lo))
    if kind == "min" and v > hi:
        raise Refused("min-perf %d%% is above max-perf %d%%" % (v, hi))
    wr(PSTATE + "/%s_perf_pct" % kind, v)


def get_pl1():
    uw = rd(RAPL + "/constraint_0_power_limit_uw")
    return None if uw is None else int(uw) // 1000000


def set_pl1(w):
    wr(RAPL + "/constraint_0_power_limit_uw", w * 1000000)


def get_online():
    return sum(1 for c in cpus() if rd(c + "/online", "1") == "1")


def set_online(n):
    avail = cpus()
    for i, c in enumerate(avail):
        if i == 0:
            continue
        want = "1" if i < n else "0"
        if rd(c + "/online") is None:
            continue
        if rd(c + "/online") != want:
            wr(c + "/online", want)


# ---------------------------------------------------------------- GPU
def gpu_get(which):
    c = i915()
    return rd(c + "/gt_%s_freq_mhz" % which) if c else None


def gpu_range():
    c = i915()
    return int(rd(c + "/gt_RPn_freq_mhz")), int(rd(c + "/gt_RP0_freq_mhz"))


def gpu_set(which, mhz):
    c = i915()
    if not c:
        raise Refused("Intel GPU not found")
    lo, hi = gpu_range()
    if not lo <= mhz <= hi:
        raise Refused("GPU frequency must be %d-%d MHz" % (lo, hi))
    if which == "min" and mhz > int(rd(c + "/gt_max_freq_mhz")):
        raise Refused("min would exceed max")
    if which == "max" and mhz < int(rd(c + "/gt_min_freq_mhz")):
        raise Refused("max would be below min")
    wr(c + "/gt_%s_freq_mhz" % which, mhz)


# ---------------------------------------------------------------- display
def get_brightness():
    b, m = rd(BL + "/brightness"), rd(BL + "/max_brightness")
    return None if b is None else round(100 * int(b) / int(m))


def set_brightness(pct):
    m = int(rd(BL + "/max_brightness"))
    wr(BL + "/brightness", max(1, round(m * pct / 100)))


# ---------------------------------------------------------------- radios
def iw():
    for d in ("/usr/sbin/iw", "/sbin/iw", "/usr/bin/iw"):
        if os.path.exists(d):
            return d
    raise Refused("iw is not installed")


def get_txpower():
    try:
        out = run([iw(), "dev", WIFI_IF, "info"])
    except Refused:
        return None
    m = re.search(r"txpower ([\d.]+) dBm", out)
    if not m:
        return None
    # With no limit set, ath10k reports its ceiling (35.00 dBm here); the
    # regulatory limit still applies underneath. Show that as 30 = automatic.
    return str(min(30, round(float(m.group(1)))))


def set_txpower(dbm):
    if int(dbm) >= 30:
        run([iw(), "dev", WIFI_IF, "set", "txpower", "auto"])
    else:
        run([iw(), "dev", WIFI_IF, "set", "txpower", "fixed", str(int(dbm) * 100)])


def get_wifi_ps():
    try:
        out = run([iw(), "dev", WIFI_IF, "get", "power_save"])
    except Refused:
        return None
    return "on" if "on" in out.lower() else "off"


def set_wifi_ps(v):
    run([iw(), "dev", WIFI_IF, "set", "power_save", v])


def rfkill_get(kind):
    for r in glob.glob("/sys/class/rfkill/rfkill*"):
        if rd(r + "/type") == kind:
            return "off" if rd(r + "/soft") == "1" else "on"
    return None


def rfkill_set(kind, v):
    found = False
    for r in glob.glob("/sys/class/rfkill/rfkill*"):
        if rd(r + "/type") == kind:
            found = True
            wr(r + "/soft", "0" if v == "on" else "1")
    if not found:
        raise Refused("no %s radio switch" % kind)


# ---------------------------------------------------------------- wake sources
def wake_get(name):
    for line in (rd("/proc/acpi/wakeup") or "").splitlines()[1:]:
        f = line.split()
        if f and f[0] == name:
            return "on" if "*enabled" in line else "off"
    return None


def wake_set(name, v):
    if wake_get(name) == v:
        return
    with open("/proc/acpi/wakeup", "w") as f:     # the file toggles
        f.write(name)
    if wake_get(name) != v:
        raise Refused("%s wake did not change" % name)


# ---------------------------------------------------------------- boot order
def efibootmgr():
    for d in ("/usr/bin/efibootmgr", "/usr/sbin/efibootmgr"):
        if os.path.exists(d):
            return d
    raise Refused("efibootmgr is not installed")


def boot_get():
    try:
        out = run([efibootmgr()])
    except Refused:
        return None
    order = re.search(r"BootOrder: (\S+)", out)
    labels = dict(re.findall(r"Boot([0-9A-F]{4})\*?\s+([^\t\n]+)", out))
    if not order:
        return None
    first = order.group(1).split(",")[0]
    return "fpms" if labels.get(first, "").strip().startswith("Linux") else "windows"


def boot_set(v):
    out = run([efibootmgr()])
    order = re.search(r"BootOrder: (\S+)", out).group(1).split(",")
    labels = dict(re.findall(r"Boot([0-9A-F]{4})\*?\s+([^\t\n]+)", out))
    want = "Linux" if v == "fpms" else "Windows Boot Manager"
    first = [b for b in order if labels.get(b, "").strip().startswith(want)]
    if not first:
        raise Refused("no '%s' boot entry in BootOrder" % want)
    new = first[:1] + [b for b in order if b != first[0]]
    run([efibootmgr(), "-o", ",".join(new)])
    if boot_get() != v:
        raise Refused("boot order did not change")


# ---------------------------------------------------------------- registry
def choice(*opts):
    return {"type": "choice", "options": list(opts)}


def rng(lo, hi, unit=""):
    return {"type": "int", "min": lo, "max": hi, "unit": unit}


def C(part, name, desc, spec, get, set_, root=True, risky=None, note=None):
    return name, {"part": part, "desc": desc, "spec": spec, "get": get, "set": set_,
                  "root": root, "risky": risky, "note": note}


def _gpu_spec():
    try:
        lo, hi = gpu_range()
    except (TypeError, ValueError):
        lo, hi = 300, 1050
    return rng(lo, hi, "MHz")


CONTROLS = dict([
    C("CPU", "cpu-turbo", "Turbo Boost above 2.7 GHz", choice("on", "off"),
      lambda: "off" if rd(PSTATE + "/no_turbo") == "1" else "on",
      lambda v: wr(PSTATE + "/no_turbo", "0" if v == "on" else "1"),
      note="off = cooler and quieter, ~25% less peak speed"),
    C("CPU", "cpu-smt", "Hyper-threading (4 threads vs 2)", choice("on", "off"),
      lambda: rd(CPU + "/smt/control"), lambda v: wr(CPU + "/smt/control", v),
      note="off also closes the 'SMT vulnerable' MDS/L1TF gap"),
    C("CPU", "cpu-threads", "Logical CPUs online", rng(1, 4, "threads"),
      get_online, set_online),
    C("CPU", "cpu-epp", "Energy/performance bias", choice("performance", "balance_performance", "default", "balance_power", "power"),
      lambda: rd(CPU + "/cpu0/cpufreq/energy_performance_preference"), set_epp),
    C("CPU", "cpu-governor", "Frequency governor", choice("powersave", "performance"),
      lambda: rd(CPU + "/cpu0/cpufreq/scaling_governor"), set_governor,
      note="with HWP, powersave is normal; performance pins top speed and heat"),
    C("CPU", "cpu-max-perf", "Top speed cap", rng(20, 100, "%"),
      lambda: rd(PSTATE + "/max_perf_pct"), lambda v: set_perf("max", v)),
    C("CPU", "cpu-min-perf", "Minimum speed floor", rng(11, 100, "%"),
      lambda: rd(PSTATE + "/min_perf_pct"), lambda v: set_perf("min", v)),
    C("CPU", "cpu-power-limit", "Sustained power limit (PL1)", rng(5, 15, "W"),
      get_pl1, set_pl1, note="capped at 15 W: no fan control, and fpms-selfheal re-clamps higher values"),
    C("Intel GPU", "igpu-min", "HD 620 minimum frequency", _gpu_spec(),
      lambda: gpu_get("min"), lambda v: gpu_set("min", v), note="fpms-gpu-floor sets 650 at boot"),
    C("Intel GPU", "igpu-max", "HD 620 maximum frequency", _gpu_spec(),
      lambda: gpu_get("max"), lambda v: gpu_set("max", v)),
    C("Intel GPU", "igpu-boost", "HD 620 boost frequency", _gpu_spec(),
      lambda: gpu_get("boost"), lambda v: gpu_set("boost", v)),
    C("NVIDIA GPU", "dgpu-power", "940MX power: auto-sleep or always on", choice("auto", "on"),
      lambda: rd(DGPU + "/power/control"), lambda v: wr(DGPU + "/power/control", v),
      note="on keeps it awake: more heat, no benefit without a use for it"),
    C("Display", "brightness", "Screen backlight", rng(1, 100, "%"),
      get_brightness, set_brightness),
    C("Wireless", "wifi-txpower", "WiFi transmit power", rng(1, 30, "dBm"),
      get_txpower, set_txpower, risky="lower power shortens the rover link's range",
      note="30 = automatic (driver and regulatory maximum)"),
    C("Wireless", "wifi-powersave", "WiFi power saving", choice("off", "on"),
      get_wifi_ps, set_wifi_ps, risky="ON degrades the link to ~75% packet loss and sshd refuses connections"),
    C("Wireless", "wifi-radio", "WiFi radio", choice("on", "off"),
      lambda: rfkill_get("wlan"), lambda v: rfkill_set("wlan", v), risky="OFF drops FPMS_Net and every rover"),
    C("Audio", "audio-powersave", "Sound card power saving", choice("on", "off"),
      lambda: "on" if rd("/sys/module/snd_hda_intel/parameters/power_save", "0") != "0" else "off",
      lambda v: wr("/sys/module/snd_hda_intel/parameters/power_save", "1" if v == "on" else "0"),
      note="off stops the click when sound starts"),
    C("Power", "pcie-aspm", "PCIe link power saving", choice("default", "performance", "powersave", "powersupersave"),
      lambda: bracket("/sys/module/pcie_aspm/parameters/policy"),
      lambda v: wr("/sys/module/pcie_aspm/parameters/policy", v)),
    C("Power", "sata-lpm", "SSD link power saving", choice("max_performance", "medium_power", "med_power_with_dipm", "min_power"),
      lambda: rd(sorted(glob.glob("/sys/class/scsi_host/host*/link_power_management_policy"))[0]) if glob.glob("/sys/class/scsi_host/host*/link_power_management_policy") else None,
      lambda v: [wr(p, v) for p in glob.glob("/sys/class/scsi_host/host*/link_power_management_policy")]),
    C("Power", "sleep-mode", "What suspend does", choice("deep", "s2idle"),
      lambda: bracket("/sys/power/mem_sleep"), lambda v: wr("/sys/power/mem_sleep", v),
      note="deep = S3, lowest drain; s2idle = faster wake, more drain"),
    C("Power", "wake-usb", "USB devices can wake the laptop", choice("on", "off"),
      lambda: wake_get("XHC"), lambda v: wake_set("XHC", v)),
    C("Power", "wake-wifi", "WiFi card can wake the laptop", choice("on", "off"),
      lambda: wake_get("RP12"), lambda v: wake_set("RP12", v)),
    C("Power", "wake-gpu-port", "NVIDIA GPU port can wake the laptop", choice("on", "off"),
      lambda: wake_get("RP01"), lambda v: wake_set("RP01", v)),
    C("Firmware", "boot-first", "Which OS the firmware starts first", choice("fpms", "windows"),
      boot_get, boot_set, risky="windows first means an unattended reboot may not come back to FPMS OS"),
] + [
    C("USB devices", name, what + " (USB %s)" % port, choice("on", "off"),
      (lambda port=port: usb_get(port)), (lambda v, port=port: usb_set(port, v)),
      risky=("the rover-link Bluetooth policy keeps btusb blacklisted; this only powers the USB function" if name == "bluetooth-usb" else None))
    for name, (port, what) in USB.items()
] + [
    C("Input and sensors", name, what, choice("on", "off"),
      (lambda dev=dev, drv=drv: i2c_get(dev, drv)), (lambda v, dev=dev, drv=drv: i2c_set(dev, drv, v)),
      risky=("the touchscreen and keyboard still work, but you lose the pointer if there is no mouse" if name == "touchpad" else None))
    for name, (dev, drv, what) in I2C.items()
])

NOT_CONTROLLABLE = {
    "Fan speed (control)": "the EC runs the fan itself; there is no ACPI/WMI cooling device Linux can drive, and lockdown blocks raw EC writes. Setting fan speed would need a MOK-signed out-of-tree module calling the Insyde WMI fan method - risky (a stuck-low override overheats a fanless-uncontrolled chip). Fan SPEED IS NOW READABLE - see fpms-hw fan.",
    "Battery charge limit": "BIOS V1.08 does not implement it: its battery WMI method (SSDT5 WMBE) answers only call 0x13 (battery info); the health-mode get/set calls 0x14/0x15 return an error, so acer-wmi-battery cannot work (checked 2026-09-14)",
    "Keyboard backlight": "this model HAS a backlit keyboard (firmware field KBBL, EC index 0xEE reached via I/O ports 0x72/0x73; brightness only, no RGB). The Fn hotkey toggles it in EC firmware. Software control needs a MOK-signed kernel module because lockdown blocks userspace port I/O (found 2026-09-14).",
    "Performance profiles": "firmware registers no ACPI platform_profile (the predator_v4 profiles are placeholders too)",
    "Undervolting / MSR tuning": "MSR writes are blocked by Secure Boot kernel lockdown; possible only with Secure Boot validation turned off",
    "USB-C video/charging": "the port is wired data-only: no DisplayPort path, no power-delivery controller",
    "Root USB stick": "protected: switching it off would stop the machine",
    "BIOS/EC/ME firmware": "Acer ships BIOS updates as Windows installers (V1.09/V1.10 are referenced for this board); not flashed from Linux",
}


EC_IO = "/sys/kernel/debug/ec/ec0/io"
# Fan tachometer layout in the EC memory window, decoded from the DSDT
# (\_SB.PCI0.LPCB.EC0) on 2026-09-14: fan0 tach at 0xE8, fan1 at 0xEA, both
# 16-bit little-endian raw periods; step (level 1-8) at 0xEC; CPU temp at 0xEE.
# RPM = 934401 / raw (the firmware's own TACH method mangles this with a stray
# NOT; the corrected constant tracks the fan step, but is not verified against a
# physical tachometer, so it is reported as approximate). Reading needs root and
# CONFIG_ACPI_EC_DEBUGFS; it is read-only and works under lockdown=integrity.
def fan_read():
    try:
        import struct
        with open(EC_IO, "rb") as f:
            f.seek(0xE8)
            b = f.read(8)
    except OSError as e:
        raise Refused("cannot read the EC (%s); needs root and CONFIG_ACPI_EC_DEBUGFS" % e.strerror)
    if len(b) < 8:
        raise Refused("short EC read")
    import struct
    f0 = struct.unpack("<H", b[0:2])[0]
    f1 = struct.unpack("<H", b[2:4])[0]
    step = b[4]
    cpu = b[6]
    rpm = lambda raw: round(934401 / raw) if raw else 0
    return {"fan0_rpm": rpm(f0), "fan1_rpm": rpm(f1), "step": step, "cpu_c": cpu, "approx": True}


def check_value(name, raw):
    if name not in CONTROLS:
        raise Refused("unknown control %r (see: fpms-hw list)" % name)
    spec = CONTROLS[name]["spec"]
    if spec["type"] == "choice":
        if raw not in spec["options"]:
            raise Refused("%s must be one of: %s" % (name, ", ".join(spec["options"])))
        return raw
    try:
        v = int(raw)
    except ValueError:
        raise Refused("%s needs a whole number" % name)
    if not spec["min"] <= v <= spec["max"]:
        raise Refused("%s must be %d-%d %s" % (name, spec["min"], spec["max"], spec.get("unit", "")))
    return v


def get(name):
    try:
        v = CONTROLS[name]["get"]()
        return None if v is None else str(v)
    except Exception:
        return None


def apply(name, raw, i_know=False):
    v = check_value(name, raw)
    c = CONTROLS[name]
    if c["risky"] and not i_know and str(v) != str(get(name)):
        safe = {"wifi-powersave": "off", "wifi-radio": "on", "boot-first": "fpms"}.get(name)
        if safe is None or str(v) != safe:
            raise Refused("%s is risky: %s. Re-run with --i-know to do it anyway." % (name, c["risky"]))
    c["set"](v)
    return get(name)


def snapshot():
    out = []
    for name, c in CONTROLS.items():
        out.append({"name": name, "part": c["part"], "desc": c["desc"], "value": get(name),
                    "spec": c["spec"], "risky": c["risky"], "note": c["note"], "root": c["root"]})
    return out


def load_saved():
    vals = {}
    for line in (rd(SAVED) or "").splitlines():
        line = line.split("#", 1)[0].strip()
        if "=" in line:
            k, v = (x.strip() for x in line.split("=", 1))
            vals[k] = v
    return vals
