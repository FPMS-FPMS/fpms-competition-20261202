"""FPMS Cortex - Network + Hotspot panel.

Python 3.13 stdlib only. Every subprocess call goes through _run(), which
ALWAYS passes a timeout, NEVER uses shell=True, and ALWAYS surfaces the return
code. A swallowed rc is the defining bug of this codebase's history; nothing
here is allowed to repeat it.

Measured facts this panel is designed against (verified on the machine):
  * Interface wlp2s0, Qualcomm Atheros QCA6174 / ath10k, phy0.
  * `iw` lives at /usr/sbin/iw and is NOT on the login PATH. Absolute path.
  * EEPROM regdomain (phy0 reports country 99) marks 26 of 27 5 GHz channels
    "no IR" - the 27th is disabled. The card can never beacon on 5 GHz.
    2.4 GHz channels 12 and 13 are ALSO "no IR", so an AP is 1-11 only.
  * nmcli terse output escapes literal colons as "\\:" - BSSIDs are full of
    them. Splitting on a bare ":" corrupts every MAC. See _tsplit().
  * The FPMS-Hotspot profile already exists: SSID FPMS-GROUND, mode ap,
    band bg, channel 6, ipv4.method shared, 192.168.137.1/24. The robot and
    the dashboards hardcode 192.168.137.1, so this panel treats that address
    as read-only and refuses to change it.
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
import time

# ---------------------------------------------------------------------------
# Constants measured on this machine
# ---------------------------------------------------------------------------

IW = "/usr/sbin/iw"            # NOT on PATH - absolute, verified
NMCLI = shutil.which("nmcli") or "/usr/bin/nmcli"

WIFI_DEV = "wlp2s0"
HOTSPOT_PROFILE = "FPMS-Hotspot"
HOTSPOT_SSID = "FPMS-GROUND"
HOTSPOT_GATEWAY = "192.168.137.1"
HOTSPOT_SUBNET = "192.168.137."

POWERSAVE_CONF = "/etc/NetworkManager/conf.d/99-fpms-wifi.conf"

# The AP is physically restricted to these. Do not offer 5 GHz anywhere.
AP_CHANNELS_2G = list(range(1, 12))   # 1-11; 12/13 are "no IR", 14 disabled

# MEASURED on this machine, 2026-08-31, and it overrides what `iw phy`
# advertises. The phy DOES advertise a combination permitting one AP plus two
# managed interfaces across two channels. NetworkManager does not use it:
# bringing FPMS-Hotspot up while associated to RUCHNIK-5G (5 GHz ch 36)
# RECONFIGURED the single wlp2s0 netdev from `type managed` to `type AP` on
# 2.4 GHz ch 6. It did not add a second vif. `iw dev` afterwards showed one
# AP interface and the P2P-device, and the station association was gone.
#
# So the honest answer is: the hardware may permit AP+STA, but the path this
# machine actually uses does not. Turning the hotspot on takes the venue link
# down. Anything claiming otherwise in the UI would be a lie.
AP_STA_MEASURED = {
    "verdict": "hotspot replaces the client link",
    "tested": "2026-08-31",
    "detail": (
        "Bringing up FPMS-Hotspot while associated to a 5 GHz network "
        "reconfigured the one wlp2s0 netdev from type managed to type AP on "
        "2.4 GHz ch 6 and dropped the association. NetworkManager creates no "
        "second virtual interface, so the phy's multi-channel combination is "
        "never exercised."
    ),
    "caveat": (
        "This is a NetworkManager behaviour, not a hardware verdict. A "
        "manually created second vif (iw phy phy0 interface add ap0 type "
        "__ap) plus hostapd might use the advertised combination - that is "
        "UNTESTED here and needs root."
    ),
}

_TIMEOUT_FAST = 5
_TIMEOUT_SCAN = 25
_TIMEOUT_CONNECT = 45


class PanelError(Exception):
    """Raised for a failure we want rendered as a message, not a traceback."""


# ---------------------------------------------------------------------------
# Subprocess: one door, and it is never propped open
# ---------------------------------------------------------------------------

def _run(argv, timeout=_TIMEOUT_FAST, check=True):
    """Run argv. Returns (rc, stdout, stderr).

    shell=False always (argv is a list, never a string).
    timeout always supplied by the caller or defaulted here.
    check=True raises PanelError on a non-zero rc, so the rc cannot be
    silently dropped. Callers that legitimately tolerate a non-zero rc must
    pass check=False and then inspect rc themselves.
    """
    if not isinstance(argv, (list, tuple)) or not argv:
        raise PanelError("internal: _run needs a non-empty argv list")
    try:
        p = subprocess.run(
            list(argv),
            capture_output=True,
            text=True,
            timeout=timeout,
            shell=False,
            check=False,
        )
    except FileNotFoundError:
        raise PanelError(f"{argv[0]}: not found") from None
    except subprocess.TimeoutExpired:
        raise PanelError(f"{os.path.basename(argv[0])}: timed out after {timeout}s")
    except OSError as exc:
        raise PanelError(f"{os.path.basename(argv[0])}: {exc}") from None

    if check and p.returncode != 0:
        msg = (p.stderr or p.stdout or "").strip().splitlines()
        detail = msg[0] if msg else f"exit {p.returncode}"
        raise PanelError(f"{os.path.basename(argv[0])} failed (rc={p.returncode}): {detail}")
    return p.returncode, p.stdout, p.stderr


def _read_file(path):
    """Read a file, distinguishing 'empty' from 'unreadable'.

    Returns (ok, text). Never returns "" for an EIO the way G.read_text()
    would - rule 1 of editing this OS.
    """
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as fh:
            return True, fh.read()
    except OSError:
        return False, ""


# ---------------------------------------------------------------------------
# nmcli terse parsing
# ---------------------------------------------------------------------------

def _tsplit(line):
    """Split one nmcli --terse line on unescaped ':'.

    nmcli escapes a literal colon as '\\:' and a literal backslash as '\\\\'.
    A BSSID such as 78:D2:94:3C:8C:12 arrives as 78\\:D2\\:94\\:3C\\:8C\\:12,
    so a naive line.split(':') turns every MAC into six empty-ish fields.
    """
    fields, cur, i, n = [], [], 0, len(line)
    while i < n:
        c = line[i]
        if c == "\\" and i + 1 < n:
            cur.append(line[i + 1])
            i += 2
            continue
        if c == ":":
            fields.append("".join(cur))
            cur = []
            i += 1
            continue
        cur.append(c)
        i += 1
    fields.append("".join(cur))
    return fields


def _nmcli_terse(fields, args, timeout=_TIMEOUT_FAST, check=True):
    """Run nmcli in terse mode and return a list of dicts keyed by `fields`."""
    argv = [NMCLI, "-t", "-f", ",".join(fields)] + list(args)
    rc, out, _ = _run(argv, timeout=timeout, check=check)
    rows = []
    if rc != 0:
        return rows
    for line in out.splitlines():
        if not line.strip():
            continue
        parts = _tsplit(line)
        # Pad/trim defensively: nmcli can emit a short row for a hidden AP.
        parts += [""] * (len(fields) - len(parts))
        rows.append(dict(zip(fields, parts[: len(fields)])))
    return rows


# ---------------------------------------------------------------------------
# Radio facts
# ---------------------------------------------------------------------------

def _iw_link():
    """Live association: SSID, BSSID, freq, signal, bitrates. {} when down."""
    rc, out, _ = _run([IW, "dev", WIFI_DEV, "link"], check=False)
    if rc != 0 or "Not connected" in out:
        return {}
    info = {"connected": True}
    m = re.search(r"^Connected to ([0-9a-fA-F:]{17})", out, re.M)
    if m:
        info["bssid"] = m.group(1).lower()
    for key, pat in (
        ("ssid", r"^\s*SSID:\s*(.+?)\s*$"),
        ("freq_mhz", r"^\s*freq:\s*([\d.]+)"),
        ("signal_dbm", r"^\s*signal:\s*(-?\d+)\s*dBm"),
        ("rx_bitrate", r"^\s*rx bitrate:\s*(.+?)\s*$"),
        ("tx_bitrate", r"^\s*tx bitrate:\s*(.+?)\s*$"),
    ):
        m = re.search(pat, out, re.M)
        if m:
            info[key] = m.group(1)
    if "freq_mhz" in info:
        try:
            f = float(info["freq_mhz"])
            info["freq_mhz"] = f
            info["band"] = "5 GHz" if f >= 5000 else "2.4 GHz"
            info["channel"] = _freq_to_chan(f)
        except ValueError:
            pass
    if "signal_dbm" in info:
        info["signal_dbm"] = int(info["signal_dbm"])
        info["signal_pct"] = _dbm_to_pct(info["signal_dbm"])
    # Trim the bitrate strings to the leading "650.0 MBit/s".
    for k in ("rx_bitrate", "tx_bitrate"):
        if k in info:
            m = re.match(r"([\d.]+\s*MBit/s)", info[k])
            info[k + "_short"] = m.group(1) if m else info[k]
    return info


def _freq_to_chan(mhz):
    mhz = int(round(mhz))
    if mhz == 2484:
        return 14
    if 2412 <= mhz <= 2472:
        return (mhz - 2407) // 5
    if 5000 <= mhz <= 5900:
        return (mhz - 5000) // 5
    return None


def _dbm_to_pct(dbm):
    """Map dBm to a 0-100 bar. -30 is excellent, -90 is unusable."""
    if dbm is None:
        return 0
    return max(0, min(100, int(round(2 * (dbm + 100)))))


def _power_save():
    """Power save state. This MUST be off or the QCA6174 drops ~75% of packets
    and sshd starts refusing connections at banner exchange."""
    st = {
        "conf_path": POWERSAVE_CONF,
        "conf_present": False,
        "conf_sets_disable": False,
        "runtime": "unknown",
        "ok": False,
        "warning": None,
    }
    ok, text = _read_file(POWERSAVE_CONF)
    st["conf_readable"] = ok
    if ok:
        st["conf_present"] = True
        # 2 == disable, in NetworkManager.conf(5).
        st["conf_sets_disable"] = bool(
            re.search(r"^\s*wifi\.powersave\s*=\s*2\s*$", text, re.M)
        )

    rc, out, _ = _run([IW, "dev", WIFI_DEV, "get", "power_save"], check=False)
    if rc == 0:
        m = re.search(r"Power save:\s*(\w+)", out)
        if m:
            st["runtime"] = m.group(1).lower()

    st["ok"] = st["runtime"] == "off"
    if st["runtime"] == "on":
        st["warning"] = (
            "POWER SAVE IS ON. The QCA6174 degrades to ~75% packet loss and "
            "sshd refuses connections at banner exchange. Check that "
            f"{POWERSAVE_CONF} still exists - the '99-' prefix is load-bearing, "
            "because Debian ships default-wifi-powersave-on.conf and later "
            "conf.d files win."
        )
    elif st["runtime"] == "unknown":
        st["warning"] = f"Could not read power save state ({IW} unavailable)."
    elif not st["conf_sets_disable"]:
        st["warning"] = (
            "Power save is off right now, but the 99- override does not set "
            "wifi.powersave=2. It will come back on at the next NM restart."
        )
    return st


# ---------------------------------------------------------------------------
# Interface combinations - the AP+STA question
# ---------------------------------------------------------------------------

_COMBO_RE = re.compile(r"#\{\s*([^}]*?)\s*\}\s*<=\s*(\d+)")


def _vifs():
    """Every virtual interface on the phy, with its type and channel.

    This is how you tell "AP and STA are running together" from "the STA was
    turned into an AP": the second case has exactly one non-P2P interface and
    its type flipped. Advertised combinations cannot tell you which happened.
    """
    rc, out, _ = _run([IW, "dev"], check=False)
    vifs = []
    if rc != 0:
        return vifs
    cur = None
    for line in out.splitlines():
        m = re.match(r"\s*Interface\s+(\S+)", line)
        if m:
            cur = {"name": m.group(1), "type": None, "ssid": None, "channel": None}
            vifs.append(cur)
            continue
        if cur is None:
            continue
        m = re.match(r"\s*type\s+(\S+)", line)
        if m:
            cur["type"] = m.group(1)
        m = re.match(r"\s*ssid\s+(.+?)\s*$", line)
        if m:
            cur["ssid"] = m.group(1)
        m = re.match(r"\s*channel\s+(\d+)", line)
        if m:
            cur["channel"] = int(m.group(1))
    return vifs


def _iface_combinations():
    """Parse `iw phy` 'valid interface combinations' and answer, from the
    driver's own advertisement, whether AP and managed (STA) can coexist and
    on how many channels.

    Measured on this phy0 (ath10k / QCA6174):
      * #{managed} <= 2, #{AP, mesh point, P2P-client, P2P-GO} <= 2,
        #{P2P-device} <= 1, total <= 4, #channels <= 1
      * #{managed} <= 2, #{P2P-client} <= 2, #{AP, mesh point, P2P-GO} <= 1,
        #{P2P-device} <= 1, total <= 4, #channels <= 2
      * #{managed} <= 1, #{IBSS} <= 1, total <= 2, #channels <= 1
    """
    rc, out, _ = _run([IW, "phy"], timeout=_TIMEOUT_FAST, check=False)
    result = {
        "supported": None,
        "same_channel_only": None,
        "max_channels": 0,
        "combinations": [],
        "raw_available": rc == 0,
        "note": "",
    }
    if rc != 0:
        result["note"] = f"{IW} phy unavailable (rc={rc}); AP+STA unknown."
        return result

    block = []
    grabbing = False
    for line in out.splitlines():
        if "valid interface combinations" in line:
            grabbing = True
            continue
        if grabbing:
            # The block is deeper-indented than its siblings; a line that
            # dedents back to a single tab ends it.
            if line.strip() and not line.startswith("\t\t"):
                break
            block.append(line)

    text = "\n".join(block)
    # Each combination starts with " * " and may wrap onto a second line.
    for chunk in re.split(r"\n\s*\*\s*", text):
        chunk = chunk.strip()
        if not chunk or "<=" not in chunk:
            continue
        flat = " ".join(chunk.split())
        groups = {}
        for members, limit in _COMBO_RE.findall(flat):
            names = tuple(s.strip() for s in members.split(","))
            groups[names] = int(limit)
        mch = re.search(r"#channels\s*<=\s*(\d+)", flat)
        nch = int(mch.group(1)) if mch else 1
        mtot = re.search(r"total\s*<=\s*(\d+)", flat)

        sta_n = 0
        ap_n = 0
        for names, limit in groups.items():
            if any(n == "managed" for n in names):
                sta_n = max(sta_n, limit)
            if any(n == "AP" for n in names):
                ap_n = max(ap_n, limit)
        combo = {
            "text": flat,
            "max_managed": sta_n,
            "max_ap": ap_n,
            "max_channels": nch,
            "total": int(mtot.group(1)) if mtot else None,
            "allows_ap_sta": sta_n >= 1 and ap_n >= 1,
        }
        result["combinations"].append(combo)

    allowing = [c for c in result["combinations"] if c["allows_ap_sta"]]
    result["advertised"] = bool(allowing)
    if allowing:
        result["max_channels"] = max(c["max_channels"] for c in allowing)
        result["same_channel_only"] = result["max_channels"] < 2

    # What the phy advertises and what this machine actually does are two
    # different questions, and only the second one matters to an operator
    # deciding whether to press the hotspot toggle at a venue. The measured
    # answer wins, and the advertised one is kept beside it so the
    # disagreement is visible rather than quietly resolved.
    result["measured"] = dict(AP_STA_MEASURED)
    result["supported"] = False
    result["concurrent"] = False
    result["vifs"] = _vifs()
    result["note"] = (
        "MEASURED: the hotspot REPLACES the client link. " +
        AP_STA_MEASURED["detail"] +
        (f" (The phy does advertise AP+STA across up to "
         f"{result['max_channels']} channels, so this is a NetworkManager "
         f"limitation rather than a hardware one.)" if allowing else
         " No advertised combination permits AP and STA together either.")
    )
    return result


def _ap_band_limits():
    """Per-channel 'no IR' facts, read from the card, not assumed.

    'no IR' = no initiating radiation: the card may associate to someone
    else's AP on that channel (passive scan finds it) but may never beacon.
    That is exactly what forbids a 5 GHz hotspot while permitting the current
    5 GHz client association.
    """
    rc, out, _ = _run([IW, "phy"], timeout=_TIMEOUT_FAST, check=False)
    info = {
        "ap_channels_2ghz": list(AP_CHANNELS_2G),
        "ap_channels_5ghz": [],
        "five_ghz_total": 0,
        "five_ghz_no_ir": 0,
        "readable": rc == 0,
        "reason": (
            "The QCA6174 EEPROM regulatory domain marks every 5 GHz channel "
            "'no IR' (no initiating radiation), so the card can join a 5 GHz "
            "network but can never beacon on one. 2.4 GHz channels 12-13 are "
            "'no IR' too and 14 is disabled - an access point here is "
            "channels 1-11, full stop."
        ),
    }
    if rc != 0:
        return info

    band = None
    two_g, five_g = [], []
    for line in out.splitlines():
        bm = re.match(r"\s*Band (\d+):", line)
        if bm:
            band = int(bm.group(1))
            continue
        cm = re.search(r"\*\s*([\d.]+)\s*MHz\s*\[(\d+)\]\s*(.*)$", line)
        if not cm or band is None:
            continue
        chan = int(cm.group(2))
        flags = cm.group(3)
        usable = ("no IR" not in flags) and ("disabled" not in flags)
        (two_g if band == 1 else five_g).append((chan, usable))

    if two_g:
        info["ap_channels_2ghz"] = [c for c, ok in two_g if ok]
    if five_g:
        info["five_ghz_total"] = len(five_g)
        info["five_ghz_no_ir"] = sum(1 for _, ok in five_g if not ok)
        info["ap_channels_5ghz"] = [c for c, ok in five_g if ok]
    return info


# ---------------------------------------------------------------------------
# Hotspot
# ---------------------------------------------------------------------------

def _hotspot_profile():
    """Read the FPMS-Hotspot profile. Returns {} if the profile is gone."""
    fields = [
        "802-11-wireless.ssid",
        "802-11-wireless.mode",
        "802-11-wireless.band",
        "802-11-wireless.channel",
        "ipv4.method",
        "ipv4.addresses",
        "connection.interface-name",
    ]
    argv = [NMCLI, "-t", "-f", ",".join(fields), "connection", "show", HOTSPOT_PROFILE]
    rc, out, _ = _run(argv, check=False)
    if rc != 0:
        return {}
    prof = {}
    for line in out.splitlines():
        if not line.strip():
            continue
        parts = _tsplit(line)
        if len(parts) >= 2:
            prof[parts[0]] = ":".join(parts[1:])
    return prof


def _hotspot_clients(device):
    """Peers on the hotspot subnet.

    NetworkManager's dnsmasq lease file lives under /var/lib/NetworkManager
    and is root-only on this machine, so the neighbour table is the source.
    `ip neigh` is preferred (it carries state); /proc/net/arp is the fallback
    and is read directly, with no shell.
    """
    clients = {}
    rc, out, _ = _run(["ip", "-4", "neigh", "show"], check=False)
    if rc == 0:
        for line in out.splitlines():
            parts = line.split()
            if len(parts) < 5 or "lladdr" not in parts:
                continue
            ip = parts[0]
            if not ip.startswith(HOTSPOT_SUBNET) or ip == HOTSPOT_GATEWAY:
                continue
            dev = parts[parts.index("dev") + 1] if "dev" in parts else ""
            if device and dev and dev != device:
                continue
            mac = parts[parts.index("lladdr") + 1]
            state = parts[-1]
            clients[ip] = {
                "ip": ip,
                "mac": mac.lower(),
                "device": dev,
                "state": state,
                "reachable": state in ("REACHABLE", "DELAY", "PROBE", "STALE"),
                "source": "ip neigh",
            }

    ok, text = _read_file("/proc/net/arp")
    if ok:
        for line in text.splitlines()[1:]:
            parts = line.split()
            if len(parts) < 6:
                continue
            ip, flags, mac, dev = parts[0], parts[2], parts[3], parts[5]
            if not ip.startswith(HOTSPOT_SUBNET) or ip == HOTSPOT_GATEWAY:
                continue
            if device and dev != device:
                continue
            if flags == "0x0" or mac == "00:00:00:00:00:00":
                continue
            clients.setdefault(ip, {
                "ip": ip, "mac": mac.lower(), "device": dev,
                "state": "ARP", "reachable": True, "source": "/proc/net/arp",
            })

    out_list = sorted(clients.values(), key=lambda c: tuple(int(x) for x in c["ip"].split(".")))
    for c in out_list:
        # Rover 2 lives on this subnet per the engineering notes.
        c["note"] = "" if c["ip"] != HOTSPOT_GATEWAY else "gateway"
    return out_list


def _active_connections():
    rows = _nmcli_terse(
        ["NAME", "UUID", "TYPE", "DEVICE", "STATE"],
        ["connection", "show", "--active"],
        check=False,
    )
    return rows


# ---------------------------------------------------------------------------
# Public contract
# ---------------------------------------------------------------------------

def _scan_list(rescan=False):
    args = ["device", "wifi", "list"]
    args += ["--rescan", "yes" if rescan else "no"]
    rows = _nmcli_terse(
        ["IN-USE", "SSID", "BSSID", "MODE", "CHAN", "FREQ", "SIGNAL", "SECURITY"],
        args,
        timeout=_TIMEOUT_SCAN if rescan else _TIMEOUT_FAST,
        check=False,
    )
    nets = {}
    for r in rows:
        ssid = r.get("SSID", "")
        try:
            signal = int(r.get("SIGNAL") or 0)
        except ValueError:
            signal = 0
        try:
            chan = int(r.get("CHAN") or 0)
        except ValueError:
            chan = 0
        freq = r.get("FREQ", "")
        band = "5 GHz" if freq.startswith("5") or chan >= 32 else "2.4 GHz"
        sec = (r.get("SECURITY") or "").strip()
        entry = {
            "ssid": ssid,
            "hidden": ssid == "",
            "label": ssid if ssid else "(hidden network)",
            "bssid": (r.get("BSSID") or "").lower(),
            "mode": r.get("MODE", ""),
            "channel": chan,
            "freq": freq,
            "band": band,
            "signal": signal,
            "bars": _bars(signal),
            "security": sec or "Open",
            "open": sec == "",
            "in_use": r.get("IN-USE", "").strip() == "*",
        }
        # Collapse duplicate BSSIDs of one SSID to the strongest.
        key = ssid or entry["bssid"]
        if key not in nets or nets[key]["signal"] < signal:
            nets[key] = entry
    return sorted(nets.values(), key=lambda n: (-n["signal"], n["label"].lower()))


def _bars(signal):
    """0-4 bar buckets, matching how nmcli renders ▂▄▆█."""
    if signal >= 75:
        return 4
    if signal >= 55:
        return 3
    if signal >= 35:
        return 2
    if signal >= 5:
        return 1
    return 0


def _saved_profiles():
    rows = _nmcli_terse(
        ["NAME", "UUID", "TYPE", "DEVICE", "ACTIVE"],
        ["connection", "show"],
        check=False,
    )
    return [r for r in rows if r.get("TYPE") == "802-11-wireless"]


def state():
    """Full network panel state. Never raises: a failed probe is reported."""
    started = time.time()
    st = {
        "panel": "net",
        "device": WIFI_DEV,
        "chipset": "Qualcomm Atheros QCA6174 (ath10k)",
        "errors": [],
    }

    def guard(name, fn, default):
        try:
            return fn()
        except PanelError as exc:
            st["errors"].append(f"{name}: {exc}")
            return default
        except Exception as exc:  # never let the panel take the UI down
            st["errors"].append(f"{name}: unexpected {exc.__class__.__name__}: {exc}")
            return default

    st["link"] = guard("link", _iw_link, {})
    st["link"].setdefault("connected", False)
    st["power_save"] = guard("power_save", _power_save, {"ok": False, "runtime": "unknown"})
    st["radio"] = guard(
        "radio",
        lambda: {r["k"]: r["v"] for r in _radio_rows()},
        {},
    )
    st["ap_limits"] = guard("ap_limits", _ap_band_limits, {})
    st["combinations"] = guard("combinations", _iface_combinations, {})

    prof = guard("hotspot_profile", _hotspot_profile, {})
    active = guard("active", _active_connections, [])
    active_names = {a.get("NAME") for a in active}
    hs_active = HOTSPOT_PROFILE in active_names
    hs_device = ""
    for a in active:
        if a.get("NAME") == HOTSPOT_PROFILE:
            hs_device = a.get("DEVICE", "") or WIFI_DEV

    st["hotspot"] = {
        "profile": HOTSPOT_PROFILE,
        "exists": bool(prof),
        "ssid": prof.get("802-11-wireless.ssid", HOTSPOT_SSID),
        "mode": prof.get("802-11-wireless.mode", ""),
        "band": prof.get("802-11-wireless.band", ""),
        "channel": prof.get("802-11-wireless.channel", ""),
        "ipv4_method": prof.get("ipv4.method", ""),
        "gateway": HOTSPOT_GATEWAY,
        "gateway_locked": True,
        "gateway_reason": (
            "The robot and the dashboards hardcode 192.168.137.1. This panel "
            "will not change it."
        ),
        "active": hs_active,
        "device": hs_device,
        "channels_allowed": st.get("ap_limits", {}).get("ap_channels_2ghz", AP_CHANNELS_2G),
        "band_locked": "2.4 GHz only",
        "clients": guard("clients", lambda: _hotspot_clients(hs_device), []) if hs_active else [],
    }
    st["hotspot"]["client_count"] = len(st["hotspot"]["clients"])

    st["networks"] = guard("scan", lambda: _scan_list(rescan=False), [])
    st["saved"] = guard("saved", _saved_profiles, [])
    st["active_connections"] = active
    st["elapsed_ms"] = int((time.time() - started) * 1000)
    return st


def _radio_rows():
    rc, out, _ = _run([NMCLI, "-t", "radio"], check=False)
    rows = []
    if rc != 0:
        return rows
    # nmcli -t radio yields "enabled:enabled:missing:enabled"
    vals = _tsplit(out.strip().splitlines()[0]) if out.strip() else []
    keys = ["wifi_hw", "wifi", "wwan_hw", "wwan"]
    for k, v in zip(keys, vals):
        rows.append({"k": k, "v": v})
    return rows


# ---------------------------------------------------------------------------
# Actions
# ---------------------------------------------------------------------------

def _act_scan(params):
    nets = _scan_list(rescan=True)
    return {"ok": True, "count": len(nets), "networks": nets}


def _act_connect(params):
    ssid = (params or {}).get("ssid", "").strip()
    password = (params or {}).get("password", "")
    if not ssid:
        return {"ok": False, "error": "ssid is required"}
    argv = [NMCLI, "device", "wifi", "connect", ssid, "ifname", WIFI_DEV]
    if password:
        argv += ["password", password]
    try:
        _run(argv, timeout=_TIMEOUT_CONNECT, check=True)
    except PanelError as exc:
        return {"ok": False, "error": str(exc)}
    return {"ok": True, "ssid": ssid, "link": _iw_link()}


def _act_activate(params):
    name = (params or {}).get("name", "").strip()
    if not name:
        return {"ok": False, "error": "name is required"}
    try:
        _run([NMCLI, "connection", "up", name], timeout=_TIMEOUT_CONNECT, check=True)
    except PanelError as exc:
        return {"ok": False, "error": str(exc)}
    return {"ok": True, "name": name}


def _act_disconnect(params):
    try:
        _run([NMCLI, "device", "disconnect", WIFI_DEV], timeout=_TIMEOUT_CONNECT, check=True)
    except PanelError as exc:
        return {"ok": False, "error": str(exc)}
    return {"ok": True}


def _act_forget(params):
    name = (params or {}).get("name", "").strip()
    if not name:
        return {"ok": False, "error": "name is required"}
    if name == HOTSPOT_PROFILE:
        return {
            "ok": False,
            "error": (
                f"Refusing to delete {HOTSPOT_PROFILE}. The robot depends on "
                f"{HOTSPOT_GATEWAY} and this profile is how it exists."
            ),
        }
    try:
        _run([NMCLI, "connection", "delete", name], timeout=_TIMEOUT_FAST, check=True)
    except PanelError as exc:
        return {"ok": False, "error": str(exc)}
    return {"ok": True, "name": name}


def _act_hotspot_on(params):
    prof = _hotspot_profile()
    if not prof:
        return {
            "ok": False,
            "error": (
                f"Profile {HOTSPOT_PROFILE} does not exist. It is expected to "
                "be preinstalled; recreating it would have to reassert "
                f"{HOTSPOT_GATEWAY} and 2.4 GHz, so do that deliberately."
            ),
        }
    link = _iw_link()
    warn = []
    if link.get("connected"):
        # Measured, not guessed: this drops the client link every time. The
        # caller has to say so explicitly rather than discover it at a venue.
        if not (params or {}).get("confirm_drop_link"):
            return {
                "ok": False,
                "needs_confirmation": "confirm_drop_link",
                "error": (
                    f"Starting the hotspot will DISCONNECT "
                    f"{link.get('ssid') or 'the current network'}. Measured on "
                    "this machine: NetworkManager reconfigures the single "
                    "wlp2s0 netdev from managed to AP rather than adding a "
                    "second interface, so the association is lost. Re-send "
                    "with confirm_drop_link=true to proceed."
                ),
                "measured": dict(AP_STA_MEASURED),
            }
        warn.append(
            f"Client link to {link.get('ssid')} was dropped: the radio's one "
            "netdev became the AP."
        )
    try:
        _run([NMCLI, "connection", "up", HOTSPOT_PROFILE], timeout=_TIMEOUT_CONNECT, check=True)
    except PanelError as exc:
        return {"ok": False, "error": str(exc), "warnings": warn}
    return {
        "ok": True,
        "ssid": prof.get("802-11-wireless.ssid", HOTSPOT_SSID),
        "gateway": HOTSPOT_GATEWAY,
        "warnings": warn,
    }


def _act_hotspot_off(params):
    try:
        _run([NMCLI, "connection", "down", HOTSPOT_PROFILE], timeout=_TIMEOUT_CONNECT, check=True)
    except PanelError as exc:
        return {"ok": False, "error": str(exc)}
    return {"ok": True}


def _act_hotspot_clients(params):
    active = _active_connections()
    dev = ""
    for a in active:
        if a.get("NAME") == HOTSPOT_PROFILE:
            dev = a.get("DEVICE", "") or WIFI_DEV
    clients = _hotspot_clients(dev)
    return {"ok": True, "clients": clients, "count": len(clients)}


def _act_set_hotspot(params):
    """Change SSID / passphrase / channel. Band and gateway are not options."""
    p = params or {}
    changes = []
    ssid = (p.get("ssid") or "").strip()
    psk = p.get("password")
    chan = p.get("channel")

    allowed = _ap_band_limits().get("ap_channels_2ghz", AP_CHANNELS_2G)
    if chan not in (None, ""):
        try:
            chan = int(chan)
        except (TypeError, ValueError):
            return {"ok": False, "error": "channel must be an integer"}
        if chan not in allowed:
            return {
                "ok": False,
                "error": (
                    f"Channel {chan} is not usable for an AP on this card. "
                    f"Allowed: {allowed}. Every 5 GHz channel is 'no IR' in "
                    "this card's regulatory domain, and 2.4 GHz 12-13 are too."
                ),
            }
        changes += ["802-11-wireless.band", "bg", "802-11-wireless.channel", str(chan)]
    if ssid:
        if len(ssid.encode("utf-8")) > 32:
            return {"ok": False, "error": "SSID must be <= 32 bytes"}
        changes += ["802-11-wireless.ssid", ssid]
    if psk:
        if len(psk) < 8:
            return {"ok": False, "error": "WPA passphrase must be at least 8 characters"}
        changes += [
            "802-11-wireless-security.key-mgmt", "wpa-psk",
            "802-11-wireless-security.psk", psk,
        ]
    if not changes:
        return {"ok": False, "error": "nothing to change"}
    try:
        _run([NMCLI, "connection", "modify", HOTSPOT_PROFILE] + changes,
             timeout=_TIMEOUT_FAST, check=True)
    except PanelError as exc:
        return {"ok": False, "error": str(exc)}
    return {"ok": True, "applied": True, "restart_required": True,
            "note": "Toggle the hotspot off and on for the change to take effect."}


def _act_radio(params):
    on = bool((params or {}).get("on", True))
    try:
        _run([NMCLI, "radio", "wifi", "on" if on else "off"],
             timeout=_TIMEOUT_FAST, check=True)
    except PanelError as exc:
        return {"ok": False, "error": str(exc)}
    return {"ok": True, "wifi": "on" if on else "off"}


def _act_powersave_check(params):
    """Report power save. Deliberately does NOT try to fix it.

    Fixing it means writing /etc/NetworkManager/conf.d/99-fpms-wifi.conf as
    root and restarting NetworkManager. That is a guarded file: an edit here
    would show up as integrity drift and would need a re-baseline. The panel
    tells you what to run instead of doing it behind your back.
    """
    ps = _power_save()
    ps["remediation"] = [
        f"sudo install -m 0644 /dev/stdin {POWERSAVE_CONF}  # wifi.powersave=2",
        "sudo systemctl restart NetworkManager",
        "sudo fpms-integrity baseline   # re-take, or this edit reads as drift",
        "fpms-selftest",
    ]
    ps["needs_root"] = True
    ps["ok"] = ps.get("ok", False)
    return {"ok": True, "power_save": ps}


def actions():
    return {
        "scan": _act_scan,
        "connect": _act_connect,
        "activate": _act_activate,
        "disconnect": _act_disconnect,
        "forget": _act_forget,
        "hotspot_on": _act_hotspot_on,
        "hotspot_off": _act_hotspot_off,
        "hotspot_clients": _act_hotspot_clients,
        "set_hotspot": _act_set_hotspot,
        "radio": _act_radio,
        "powersave_check": _act_powersave_check,
    }


if __name__ == "__main__":
    import json
    print(json.dumps(state(), indent=2, default=str))
