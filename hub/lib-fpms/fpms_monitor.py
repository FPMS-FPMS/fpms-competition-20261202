#!/usr/bin/env python3
"""FPMS Sentinel - the system monitor that knows THIS project's failures.

Most system monitors tell you a number is high. This one knows *why that number
being high has previously cost this team a session*, and tells you the fix that
worked, citing the team's own engineering notes.

Every rule below is seeded from a real, recorded FPMS failure. The citation
field points at the note in the on-disk knowledge base (/usr/share/fpms/knowledge)
so the reasoning can be checked rather than trusted.

Design constraints, all deliberate:
- Runs as an unprivileged user. Every path it reads is world-readable and every
  command it runs works without sudo (verified on the target hardware).
- Works with NO INTERNET. The venue WiFi is unreliable; a monitor that needs the
  cloud to think is useless exactly when it is needed.
- Near-zero cost: one pass per interval, no threads, no polling storms.
- Never takes action on its own. It diagnoses and proposes; a human decides.
"""
import json
import os
import re
import shutil
import subprocess
import sqlite3
import time
from pathlib import Path

RUN_DIR = Path("/run/fpms-monitor")
STATE_DIR = Path("/var/lib/fpms-monitor")
KNOWLEDGE = Path("/usr/share/fpms/knowledge")
INTERVAL_S = 20


# --------------------------------------------------------------------------
# collectors - each returns a plain dict, each tolerates its source being absent
# --------------------------------------------------------------------------
def _read(path, cast=str, default=None):
    try:
        return cast(Path(path).read_text().strip())
    except Exception:
        return default


def _sh(cmd, timeout=4):
    try:
        r = subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=timeout)
        return r.stdout.strip()
    except Exception:
        return ""


def collect_thermal():
    temps = []
    for zone in sorted(Path("/sys/class/thermal").glob("thermal_zone*")):
        t = _read(zone / "temp", int)
        typ = _read(zone / "type")
        if t is not None and t > 1000:
            temps.append({"zone": typ, "c": round(t / 1000.0, 1)})
    pl1 = _read("/sys/class/powercap/intel-rapl:0/constraint_0_power_limit_uw", int)
    pl_max = _read("/sys/class/powercap/intel-rapl:0/constraint_0_max_power_uw", int)
    return {
        "temps": temps,
        "max_c": max((t["c"] for t in temps), default=None),
        "pl1_w": round(pl1 / 1e6, 1) if pl1 else None,
        "pl_max_w": round(pl_max / 1e6, 1) if pl_max else None,
    }


def collect_wifi():
    dev = ""
    for line in _sh("iw dev").splitlines():
        line = line.strip()
        if line.startswith("Interface "):
            dev = line.split()[1]
            break
    if not dev:
        return {"device": None}
    ps = _sh(f"iw dev {dev} get power_save")
    link = _sh(f"iw dev {dev} link")
    sig = None
    m = re.search(r"signal:\s*(-?\d+)", link)
    if m:
        sig = int(m.group(1))
    ssid = None
    m = re.search(r"SSID:\s*(.+)", link)
    if m:
        ssid = m.group(1).strip()
    return {
        "device": dev,
        "power_save_on": "on" in ps.lower(),
        "ssid": ssid,
        "signal_dbm": sig,
        "connected": ssid is not None,
    }


def collect_battery():
    out = {}
    for b in Path("/sys/class/power_supply").glob("BAT*"):
        out = {
            "percent": _read(b / "capacity", int),
            "status": _read(b / "status"),
            "voltage_v": (lambda v: round(v / 1e6, 2) if v else None)(
                _read(b / "voltage_now", int)),
        }
        break
    ac = None
    for a in Path("/sys/class/power_supply").glob("A*"):
        ac = _read(a / "online", int)
        break
    out["on_ac"] = bool(ac)
    return out


def collect_disk():
    try:
        u = shutil.disk_usage("/")
        return {"total_gb": round(u.total / 2**30, 1),
                "free_gb": round(u.free / 2**30, 1),
                "pct_used": round(100 * u.used / u.total, 1)}
    except Exception:
        return {}


def collect_journal_errors():
    """Kernel-level symptoms this project has actually been bitten by."""
    txt = _sh("journalctl -k -p err -b --no-pager -n 200", timeout=8)
    return {
        "ath10k_fw_crash": bool(re.search(r"ath10k.*(firmware crashed|crash dump)", txt, re.I)),
        "usb_reset": len(re.findall(r"reset (high|full|super)-speed USB device", txt, re.I)),
        "ext4_error": bool(re.search(r"EXT4-fs error", txt, re.I)),
        "io_error": bool(re.search(r"(I/O error|blk_update_request)", txt, re.I)),
    }


def collect_robot(host="fpms-pi.local", port=22, timeout=1.5):
    """Reachability by TCP connect, deliberately NOT ping.

    ping needs CAP_NET_RAW and this daemon runs unprivileged, so a ping-based
    check would report 'unreachable' forever on a perfectly healthy network.
    A connect to sshd also tests something more useful: that the robot is
    actually accepting connections, which is the failure mode this project
    keeps hitting (sshd refusing at banner exchange under wifi power save).
    """
    import socket
    ok = False
    try:
        with socket.create_connection((host, port), timeout=timeout):
            ok = True
    except Exception:
        try:
            socket.gethostbyname(host)
            resolved = True
        except Exception:
            resolved = False
        return {"host": host, "reachable": False, "resolves": resolved}
    return {"host": host, "reachable": ok, "resolves": True}


def collect_ros():
    return {
        "domain_id": os.environ.get("ROS_DOMAIN_ID"),
        "dds_profile": os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE"),
        "dds_profile_exists": Path(
            os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE", "/nonexistent")).exists(),
    }


# --------------------------------------------------------------------------
# the rule engine - symptom -> plain English -> exact fix -> our own citation
# --------------------------------------------------------------------------
RULES = [
    dict(
        id="wifi-powersave-returned",
        severity="critical",
        test=lambda s: s["wifi"].get("power_save_on") is True,
        title="WiFi power save has switched itself back on",
        explain=(
            "This is the single most expensive recurring fault on this hardware. "
            "With power save on, the QCA6174 degrades to roughly 75% packet loss "
            "and sshd starts refusing connections at banner exchange. It looks "
            "exactly like the robot has crashed when it has not."
        ),
        fix="sudo iw dev {dev} set power_save off  # then check "
            "/etc/NetworkManager/conf.d/99-fpms-wifi.conf still exists",
        cite="fpms-rover-hardware-facts.md, and the 99- vs 10- ordering trap: "
             "Debian's default-wifi-powersave-on.conf overrides any lower-numbered file.",
    ),
    dict(
        id="power-limit-drifted",
        severity="warning",
        test=lambda s: (s["thermal"].get("pl1_w") or 0) > (s["thermal"].get("pl_max_w") or 99),
        title="CPU sustained power limit is above the chip's nominal TDP",
        explain=(
            "Firmware ships this Acer at cTDP-up (25 W on a 15 W part), which "
            "parks the package on its 95 C throttle point continuously. Measured "
            "at 89-90 C at idle-ish load before this was clamped."
        ),
        fix="sudo systemctl restart fpms-powercap.service",
        cite="VERIFIED-FACTS.md - measured on this machine, 25 W limit vs 15 W max.",
    ),
    dict(
        id="thermal-hot",
        severity="warning",
        test=lambda s: (s["thermal"].get("max_c") or 0) >= 90,
        title="CPU package is at or above 90 C",
        explain=(
            "Sustained operation here means the chip is throttling, so everything "
            "feels slow and the fan is loud. Check the vents are not blocked - this "
            "is a convertible and the vents are easy to cover in tablet mode."
        ),
        fix="check fpms-powercap is active, then: powertop --auto-tune",
        cite="thermal research, track 2.",
    ),
    dict(
        id="robot-unreachable",
        severity="info",
        test=lambda s: not s["robot"]["reachable"],
        title="The robot is not answering",
        explain=(
            "Before assuming the Pi is down: its IP has historically changed "
            "between boots, and a wedged rosbridge or a WiFi power-save stall "
            "looks identical to a dead robot from here."
        ),
        fix="ping fpms-pi.local; arp -a | grep -i 40:fd:f3; "
            "ssh ubuntu@fpms-pi 'systemctl status fpms-stm32-bridge'",
        cite="fpms-m2-on-ros.md - 'The Pi's IP changes constantly'.",
    ),
    dict(
        id="ros-domain-unset",
        severity="warning",
        test=lambda s: s["ros"].get("domain_id") != "20",
        title="ROS_DOMAIN_ID is not 20",
        explain=(
            "With the wrong domain the ROS graph looks completely EMPTY - only "
            "/parameter_events and /rosout - which is indistinguishable from a "
            "dead stack. This has cost this project real time twice in one session."
        ),
        fix="export ROS_DOMAIN_ID=20  (already set system-wide in "
            "/etc/profile.d/fpms-ros.sh - a shell started before install will not have it)",
        cite="fpms-ros-handover.md - 'THE TWO ENV VARS, OR YOU SEE AN EMPTY ROS'.",
    ),
    dict(
        id="dds-profile-missing",
        severity="warning",
        test=lambda s: not s["ros"].get("dds_profile_exists"),
        title="Fast DDS UDP-only profile is missing",
        explain=(
            "Without it, Fast DDS shared memory can silently deliver nothing "
            "between processes started at different times: discovery succeeds, "
            "topics list, and zero messages flow."
        ),
        fix="export FASTRTPS_DEFAULT_PROFILES_FILE=/etc/fpms/fastdds_udp_only.xml",
        cite="fpms-rosbridge-wedges-silently.md - the real root cause.",
    ),
    dict(
        id="disk-low",
        severity="warning",
        test=lambda s: (s["disk"].get("free_gb") or 99) < 3,
        title="Less than 3 GB free on the root filesystem",
        explain="Root is on a USB stick. A full root breaks logging and can wedge apt.",
        fix="sudo apt-get clean; podman image prune; du -xh / | sort -h | tail -20",
        cite="",
    ),
    dict(
        id="flash-errors",
        severity="critical",
        test=lambda s: s["journal"].get("ext4_error") or s["journal"].get("io_error"),
        title="Filesystem or I/O errors on the USB root",
        explain=(
            "Flash wear or a loose USB connection. This is how a live-USB setup "
            "loses work. Back up before continuing."
        ),
        fix="cp -a ~/FPMS /somewhere/safe && sudo fsck -f /dev/disk/by-label/FPMSROOT",
        cite="",
    ),
    dict(
        id="ath10k-crash",
        severity="critical",
        test=lambda s: s["journal"].get("ath10k_fw_crash"),
        title="WiFi firmware crashed",
        explain="The ath10k firmware has crashed and recovered. Expect a dropped link.",
        fix="sudo systemctl restart NetworkManager",
        cite="",
    ),
    dict(
        id="battery-low",
        severity="warning",
        test=lambda s: (s["battery"].get("percent") or 100) < 20
                       and not s["battery"].get("on_ac"),
        title="Laptop battery below 20%",
        explain=(
            "Worth flagging early because this project has already lost a test run "
            "to a power failure mid-mission - on the robot, but the lesson holds."
        ),
        fix="plug in",
        cite="fpms-state-at-2026-08-28.md - the Pi browned out at 11.0 V mid-run.",
    ),
]


def evaluate(snapshot):
    fired = []
    for rule in RULES:
        try:
            if rule["test"](snapshot):
                f = {k: rule[k] for k in ("id", "severity", "title", "explain", "cite")}
                f["fix"] = rule["fix"].format(dev=snapshot["wifi"].get("device") or "wlan0")
                fired.append(f)
        except Exception:
            continue
    return fired


def snapshot():
    return {
        "ts": int(time.time()),
        "thermal": collect_thermal(),
        "wifi": collect_wifi(),
        "battery": collect_battery(),
        "disk": collect_disk(),
        "journal": collect_journal_errors(),
        "robot": collect_robot(),
        "ros": collect_ros(),
    }


def init_state():
    RUN_DIR.mkdir(parents=True, exist_ok=True)
    STATE_DIR.mkdir(parents=True, exist_ok=True)
    db = sqlite3.connect(STATE_DIR / "history.sqlite")
    db.execute("CREATE TABLE IF NOT EXISTS samples "
               "(ts INT, max_c REAL, pl1_w REAL, batt INT, sig INT, free_gb REAL)")
    db.commit()
    return db


def prune(db, keep_days=30):
    """Drop samples older than keep_days, and cap the event log.

    Without this the samples table grows for the life of the machine: one row
    every INTERVAL_S=20s is 4,320 rows a day, about 1.6 million a year. That
    is slow growth rather than a leak, but it is UNBOUNDED - and the image now
    ships with well under a gigabyte free until first boot grows it, so
    "slow and unbounded" is not something to leave running on it.

    30 days is far more history than a competition weekend needs.
    """
    try:
        cutoff = int(time.time()) - keep_days * 86400
        db.execute("DELETE FROM samples WHERE ts < ?", (cutoff,))
        db.commit()
    except Exception:
        pass
    # events.jsonl is append-only and now lives on persistent storage, so it
    # needs a cap too. Keep the most recent entries; the old ones have already
    # been acted on or forgotten.
    try:
        p = STATE_DIR / "events.jsonl"
        if p.exists() and p.stat().st_size > 2 * 1024 * 1024:
            lines = p.read_text(errors="replace").splitlines()[-2000:]
            tmp = STATE_DIR / "events.jsonl.tmp"
            tmp.write_text("\n".join(lines) + "\n")
            os.replace(tmp, p)
    except Exception:
        pass


def _tick(db, last_fired):
    """One monitoring pass. Returns the new last_fired set."""
    snap = snapshot()
    fired = evaluate(snap)
    snap["findings"] = fired

    tmp = RUN_DIR / "status.json.tmp"
    tmp.write_text(json.dumps(snap, indent=1))
    os.replace(tmp, RUN_DIR / "status.json")

    for f in fired:
        if f["id"] not in last_fired:              # edge-triggered, no spam
            with open(STATE_DIR / "events.jsonl", "a") as fh:
                fh.write(json.dumps({"ts": snap["ts"], **f}) + "\n")

    try:
        db.execute("INSERT INTO samples VALUES (?,?,?,?,?,?)",
                   (snap["ts"], snap["thermal"].get("max_c"),
                    snap["thermal"].get("pl1_w"), snap["battery"].get("percent"),
                    snap["wifi"].get("signal_dbm"), snap["disk"].get("free_gb")))
        db.commit()
    except Exception:
        pass

    return {f["id"] for f in fired}


def main():
    db = init_state()
    last_fired = set()
    ticks = 0
    while True:
        # THE WHOLE PASS IS GUARDED.
        #
        # This is the system health monitor. If any collector raises - a sysfs
        # file that vanished across a resume, a journal call that fails, a
        # filesystem that went read-only - the daemon must not die, because
        # the moment it dies is exactly the moment its output matters most.
        # An unhandled exception here would take the monitor down and leave
        # `fpms` and the Armory reading a stale status.json with no hint that
        # it had stopped being updated.
        try:
            last_fired = _tick(db, last_fired)
        except Exception:
            pass                                    # keep monitoring regardless

        # Housekeeping roughly hourly (INTERVAL_S=20s -> 180 ticks).
        ticks += 1
        if ticks % 180 == 0:
            prune(db)

        time.sleep(INTERVAL_S)


if __name__ == "__main__":
    main()
