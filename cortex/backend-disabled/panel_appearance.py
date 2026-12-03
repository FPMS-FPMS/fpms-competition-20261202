"""FPMS Cortex - Appearance panel (XFCE / xfconf).

Python 3.13 stdlib only. Every subprocess call is timed, none use
shell=True, and every return code is checked.

Wallpaper: enumerate, never hardcode
------------------------------------
The xfconf property path embeds the monitor name and that name differs per
machine (monitoreDP-1 on this laptop panel, monitorVirtual-1 under QEMU).
/usr/local/bin/fpms-wallpaper already gets this right by asking xfdesktop
what it actually created, and this panel follows the same approach.

Measured on this machine: `xfconf-query -c xfce4-desktop -l` lists last-image
keys for monitor0, monitor1, monitoreDP-1, monitorHDMI-1, monitorLVDS-1 and
monitorVirtual-1, while `xrandr --listmonitors` reports exactly one connected
output, eDP-1. Most of those keys are stale leftovers. The panel therefore
enumerates every key (so setting a wallpaper actually sticks, whichever key
xfdesktop is really reading) but marks which ones correspond to a live
output, so the UI can show the truth instead of six phantom monitors.

Themes: a directory under /usr/share/themes is not automatically a theme
------------------------------------------------------------------------
A GTK theme needs a gtk-3.0/ subdirectory; a window-manager theme needs an
xfwm4/ one. They are different lists and they legitimately differ here:
this machine runs GTK theme "Breeze-Dark" (which ships no xfwm4/) with
xfwm4 theme "Breeze". Listing the bare directory names in one combined
picker offers themes that do nothing when selected.
"""

from __future__ import annotations

import json
import os
import re
import shutil
import subprocess
import time

XFCONF = shutil.which("xfconf-query") or "/usr/bin/xfconf-query"
XRANDR = shutil.which("xrandr") or "/usr/bin/xrandr"

_TIMEOUT = 6

# Where generated FPMS wallpapers live, in preference order.
WALLPAPER_DIRS = [
    "/home/aryan/fpms-dev/ui/out",
    "/usr/share/backgrounds/fpms",
    os.path.expanduser("~/Pictures"),
    "/usr/share/backgrounds",
]
IMAGE_EXTS = {".png", ".jpg", ".jpeg", ".webp", ".bmp", ".svg"}

# The Cortex UI's own accent, which is NOT an xfconf setting - it belongs to
# this application, so it lives in the app's own config file.
CORTEX_CONF_DIR = os.path.expanduser("~/.config/fpms-cortex")
CORTEX_CONF = os.path.join(CORTEX_CONF_DIR, "appearance.json")

PALETTE = {
    "bg": "#0b0f14",
    "orange": "#ff6b1a",
    "cyan": "#3fb9d8",
    "text": "#e8edf3",
}

ACCENTS = [
    {"id": "orange", "name": "Ember Orange", "hex": "#ff6b1a", "default": True},
    {"id": "cyan", "name": "Signal Cyan", "hex": "#3fb9d8"},
    {"id": "amber", "name": "Caution Amber", "hex": "#ffb020"},
    {"id": "green", "name": "Nominal Green", "hex": "#3fd88a"},
    {"id": "magenta", "name": "Datamosh Magenta", "hex": "#e051a8"},
    {"id": "red", "name": "Abort Red", "hex": "#ff4d4d"},
]

# xfconf keys this panel owns.
THEME_KEYS = {
    "gtk_theme": ("xsettings", "/Net/ThemeName", "string"),
    "icon_theme": ("xsettings", "/Net/IconThemeName", "string"),
    "font": ("xsettings", "/Gtk/FontName", "string"),
    "mono_font": ("xsettings", "/Gtk/MonospaceFontName", "string"),
    "cursor_theme": ("xsettings", "/Gtk/CursorThemeName", "string"),
    "cursor_size": ("xsettings", "/Gtk/CursorThemeSize", "int"),
    "wm_theme": ("xfwm4", "/general/theme", "string"),
    "wm_button_layout": ("xfwm4", "/general/button_layout", "string"),
    "antialias": ("xsettings", "/Xft/Antialias", "int"),
    "hinting": ("xsettings", "/Xft/HintStyle", "string"),
    "dpi": ("xsettings", "/Xft/DPI", "int"),
}

_HEX_RE = re.compile(r"^#(?:[0-9a-fA-F]{3}|[0-9a-fA-F]{6})$")


class PanelError(Exception):
    pass


def _run(argv, timeout=_TIMEOUT, check=True):
    """Run argv. Returns (rc, stdout, stderr). Never shell=True, always
    timed, and the caller can never accidentally ignore the rc."""
    if not isinstance(argv, (list, tuple)) or not argv:
        raise PanelError("internal: _run needs a non-empty argv list")
    try:
        p = subprocess.run(list(argv), capture_output=True, text=True,
                           timeout=timeout, shell=False, check=False)
    except FileNotFoundError:
        raise PanelError(f"{argv[0]}: not found") from None
    except subprocess.TimeoutExpired:
        raise PanelError(f"{os.path.basename(argv[0])}: timed out after {timeout}s")
    except OSError as exc:
        raise PanelError(f"{os.path.basename(argv[0])}: {exc}") from None
    if check and p.returncode != 0:
        lines = (p.stderr or p.stdout or "").strip().splitlines()
        raise PanelError(
            f"{os.path.basename(argv[0])} failed (rc={p.returncode}): "
            f"{lines[0] if lines else 'no output'}"
        )
    return p.returncode, p.stdout, p.stderr


# ---------------------------------------------------------------------------
# xfconf
# ---------------------------------------------------------------------------

def _xfconf_get(channel, prop):
    """Read one property. Returns None when it is unset, which is different
    from an empty string and must stay different."""
    rc, out, err = _run([XFCONF, "-c", channel, "-p", prop], check=False)
    if rc != 0:
        return None
    return out.strip()


def _xfconf_list(channel):
    rc, out, _ = _run([XFCONF, "-c", channel, "-l"], check=False)
    if rc != 0:
        return []
    return [l.strip() for l in out.splitlines() if l.strip().startswith("/")]


def _xfconf_set(channel, prop, value, vtype):
    """Set a property, creating it if it does not exist.

    xfconf-query needs -n -t TYPE to CREATE a property but rejects -n for one
    that already exists in some versions, so the create path is tried second
    and both return codes are inspected. Neither is allowed to fail silently.
    """
    rc, out, err = _run([XFCONF, "-c", channel, "-p", prop, "-s", str(value)],
                        check=False)
    if rc == 0:
        return True, ""
    rc2, out2, err2 = _run(
        [XFCONF, "-c", channel, "-p", prop, "-n", "-t", vtype, "-s", str(value)],
        check=False)
    if rc2 == 0:
        return True, ""
    detail = (err2 or err or out2 or out or "").strip().splitlines()
    return False, (detail[0] if detail else f"xfconf-query rc={rc}/{rc2}")


# ---------------------------------------------------------------------------
# Monitors and wallpaper keys
# ---------------------------------------------------------------------------

def _connected_monitors():
    """Live outputs, from xrandr. [] if X is unreachable."""
    mons = []
    rc, out, _ = _run([XRANDR, "--listmonitors"], check=False)
    if rc != 0:
        return mons
    for line in out.splitlines()[1:]:
        parts = line.split()
        if len(parts) >= 2:
            mons.append(parts[-1])
    return mons


def _backdrop_keys():
    """Every last-image key xfdesktop knows about, tagged live or stale."""
    live = set(_connected_monitors())
    entries = []
    for prop in _xfconf_list("xfce4-desktop"):
        if not prop.endswith("/last-image"):
            continue
        m = re.match(r"/backdrop/screen(\d+)/monitor(.+?)/workspace(\d+)/last-image", prop)
        monitor = m.group(2) if m else "?"
        entries.append({
            "prop": prop,
            "style_prop": prop[: -len("last-image")] + "image-style",
            "screen": int(m.group(1)) if m else 0,
            "monitor": monitor,
            "workspace": int(m.group(3)) if m else 0,
            "live": monitor in live,
            "current": _xfconf_get("xfce4-desktop", prop),
            "style": _xfconf_get("xfce4-desktop", prop[: -len("last-image")] + "image-style"),
        })
    entries.sort(key=lambda e: (not e["live"], e["monitor"], e["workspace"]))
    return entries


def _list_wallpapers():
    seen, out = set(), []
    for d in WALLPAPER_DIRS:
        if not os.path.isdir(d):
            continue
        try:
            names = sorted(os.listdir(d))
        except OSError:
            continue
        for n in names:
            path = os.path.join(d, n)
            ext = os.path.splitext(n)[1].lower()
            if ext not in IMAGE_EXTS or not os.path.isfile(path):
                continue
            real = os.path.realpath(path)
            if real in seen:
                continue
            seen.add(real)
            try:
                sz = os.path.getsize(path)
            except OSError:
                sz = 0
            # Logos are square brand marks, not desktop backgrounds.
            kind = "logo" if n.startswith("logo") else (
                "greeter" if n.startswith("greeter") else "wallpaper")
            out.append({
                "path": path,
                "name": n,
                "dir": d,
                "kind": kind,
                "bytes": sz,
                "readable": os.access(path, os.R_OK),
            })
    return out


# ---------------------------------------------------------------------------
# Themes
# ---------------------------------------------------------------------------

def _theme_dirs():
    return [d for d in ("/usr/share/themes", os.path.expanduser("~/.themes"))
            if os.path.isdir(d)]


def _icon_dirs():
    return [d for d in ("/usr/share/icons", os.path.expanduser("~/.icons"))
            if os.path.isdir(d)]


def _list_themes(subdir):
    """Themes that actually contain `subdir` - gtk-3.0 for GTK, xfwm4 for the
    window manager. A bare directory name is not a theme."""
    found = {}
    for base in _theme_dirs():
        try:
            names = os.listdir(base)
        except OSError:
            continue
        for n in sorted(names):
            path = os.path.join(base, n)
            if not os.path.isdir(path):
                continue
            if os.path.isdir(os.path.join(path, subdir)):
                found.setdefault(n, {"name": n, "path": path, "source": base})
    return sorted(found.values(), key=lambda t: t["name"].lower())


def _list_icon_themes():
    """Icon themes with an index.theme that declares Directories=.

    A cursor theme (breeze_cursors here) also has an index.theme but declares
    no Directories, so offering it as an icon theme yields missing icons.
    """
    found = {}
    for base in _icon_dirs():
        try:
            names = os.listdir(base)
        except OSError:
            continue
        for n in sorted(names):
            idx = os.path.join(base, n, "index.theme")
            if not os.path.isfile(idx):
                continue
            try:
                with open(idx, "r", encoding="utf-8", errors="replace") as fh:
                    text = fh.read()
            except OSError:
                continue
            is_cursor = os.path.isdir(os.path.join(base, n, "cursors"))
            has_dirs = re.search(r"^\s*Directories\s*=\s*\S", text, re.M) is not None
            if not has_dirs:
                continue
            m = re.search(r"^\s*Name\s*=\s*(.+?)\s*$", text, re.M)
            found.setdefault(n, {
                "name": n,
                "display": m.group(1) if m else n,
                "path": os.path.join(base, n),
                "cursor_theme": is_cursor,
            })
    return sorted(found.values(), key=lambda t: t["name"].lower())


def _list_cursor_themes():
    found = {}
    for base in _icon_dirs():
        try:
            names = os.listdir(base)
        except OSError:
            continue
        for n in sorted(names):
            if os.path.isdir(os.path.join(base, n, "cursors")):
                found.setdefault(n, {"name": n, "path": os.path.join(base, n)})
    return sorted(found.values(), key=lambda t: t["name"].lower())


def _list_fonts():
    """Font families via fc-list when it exists; the current setting always."""
    fams = set()
    fc = shutil.which("fc-list")
    if fc:
        rc, out, _ = _run([fc, ":", "family"], timeout=_TIMEOUT, check=False)
        if rc == 0:
            for line in out.splitlines():
                for fam in line.split(","):
                    fam = fam.strip()
                    if fam and len(fam) < 60:
                        fams.add(fam)
    return sorted(fams, key=str.lower)


# ---------------------------------------------------------------------------
# Cortex's own accent
# ---------------------------------------------------------------------------

def _read_cortex_conf():
    """Read the Cortex UI config. Distinguishes missing from unreadable and
    never lets a truncated/corrupt file masquerade as an empty one."""
    conf = {"accent": "orange", "accent_hex": "#ff6b1a", "density": "comfortable"}
    try:
        with open(CORTEX_CONF, "r", encoding="utf-8") as fh:
            raw = fh.read()
    except FileNotFoundError:
        conf["_source"] = "default (no config file yet)"
        return conf
    except OSError as exc:
        conf["_source"] = f"default (config unreadable: {exc})"
        conf["_error"] = str(exc)
        return conf
    try:
        data = json.loads(raw)
    except json.JSONDecodeError as exc:
        conf["_source"] = f"default (config is not valid JSON: {exc})"
        conf["_error"] = str(exc)
        return conf
    if isinstance(data, dict):
        conf.update({k: v for k, v in data.items() if not k.startswith("_")})
    conf["_source"] = CORTEX_CONF
    return conf


def _write_cortex_conf(conf):
    """Write atomically: a torn config file would make the UI unstyleable."""
    os.makedirs(CORTEX_CONF_DIR, exist_ok=True)
    tmp = CORTEX_CONF + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(conf, fh, indent=2, sort_keys=True)
        fh.write("\n")
        fh.flush()
        os.fsync(fh.fileno())
    os.replace(tmp, CORTEX_CONF)


# ---------------------------------------------------------------------------
# Public contract
# ---------------------------------------------------------------------------

def state():
    st = {"panel": "appearance", "desktop": "XFCE + xfconf", "errors": [],
          "notes": []}
    started = time.time()

    def guard(name, fn, default):
        try:
            return fn()
        except PanelError as exc:
            st["errors"].append(f"{name}: {exc}")
            return default
        except Exception as exc:
            st["errors"].append(f"{name}: unexpected {exc.__class__.__name__}: {exc}")
            return default

    current = {}
    for key, (chan, prop, vtype) in THEME_KEYS.items():
        current[key] = {
            "channel": chan, "prop": prop, "type": vtype,
            "value": guard(key, lambda c=chan, p=prop: _xfconf_get(c, p), None),
        }
    st["current"] = current

    st["monitors"] = guard("monitors", _connected_monitors, [])
    st["backdrops"] = guard("backdrops", _backdrop_keys, [])
    st["wallpapers"] = guard("wallpapers", _list_wallpapers, [])
    st["gtk_themes"] = guard("gtk_themes", lambda: _list_themes("gtk-3.0"), [])
    st["wm_themes"] = guard("wm_themes", lambda: _list_themes("xfwm4"), [])
    st["icon_themes"] = guard("icon_themes", _list_icon_themes, [])
    st["cursor_themes"] = guard("cursor_themes", _list_cursor_themes, [])
    st["fonts"] = guard("fonts", _list_fonts, [])
    st["accents"] = ACCENTS
    st["palette"] = PALETTE
    st["cortex"] = guard("cortex_conf", _read_cortex_conf, {})

    live = [b for b in st["backdrops"] if b["live"]]
    stale = [b for b in st["backdrops"] if not b["live"]]
    st["backdrop_summary"] = {
        "total": len(st["backdrops"]),
        "live": len(live),
        "stale": len(stale),
        "live_monitors": sorted({b["monitor"] for b in live}),
        "stale_monitors": sorted({b["monitor"] for b in stale}),
    }
    if stale:
        st["notes"].append(
            f"{len(stale)} of {len(st['backdrops'])} backdrop keys refer to "
            f"outputs that are not connected "
            f"({', '.join(sorted({b['monitor'] for b in stale}))}). They are "
            "leftovers from other displays and seeded defaults. Setting a "
            "wallpaper writes all of them, which is what fpms-wallpaper does "
            "and is why the wallpaper sticks regardless of which key "
            "xfdesktop actually reads."
        )
    gtk_names = {t["name"] for t in st["gtk_themes"]}
    wm_names = {t["name"] for t in st["wm_themes"]}
    cur_gtk = (current.get("gtk_theme") or {}).get("value")
    if cur_gtk and cur_gtk not in wm_names:
        st["notes"].append(
            f"GTK theme '{cur_gtk}' ships no xfwm4/ directory, so the window "
            "borders come from a different theme "
            f"('{(current.get('wm_theme') or {}).get('value')}'). That is "
            "normal here and the two lists are kept separate on purpose."
        )

    st["elapsed_ms"] = int((time.time() - started) * 1000)
    return st


def _act_set_wallpaper(params):
    """Set the wallpaper on every backdrop key, like fpms-wallpaper does."""
    p = params or {}
    path = (p.get("path") or "").strip()
    if not path:
        return {"ok": False, "error": "path is required"}
    path = os.path.abspath(os.path.expanduser(path))
    if not os.path.isfile(path):
        return {"ok": False, "error": f"not a file: {path}"}
    if not os.access(path, os.R_OK):
        return {"ok": False, "error": f"not readable: {path}"}
    if os.path.splitext(path)[1].lower() not in IMAGE_EXTS:
        return {"ok": False, "error": f"not a supported image type: {path}"}

    only_live = bool(p.get("only_live", False))
    try:
        style = int(p.get("style", 5))    # 5 = zoomed
    except (TypeError, ValueError):
        return {"ok": False, "error": "style must be an integer 0..5"}
    if style not in range(0, 6):
        return {"ok": False, "error": "style must be 0..5 (5 = zoomed)"}

    targets = _backdrop_keys()
    if only_live:
        targets = [t for t in targets if t["live"]]
    if not targets:
        return {
            "ok": False,
            "error": (
                "xfdesktop has published no backdrop properties. It usually "
                "creates them a few seconds into the session; if this persists, "
                "xfdesktop is not running on this display."
            ),
        }

    applied, failed = [], []
    for t in targets:
        ok, err = _xfconf_set("xfce4-desktop", t["prop"], path, "string")
        if not ok:
            failed.append({"prop": t["prop"], "error": err})
            continue
        ok2, err2 = _xfconf_set("xfce4-desktop", t["style_prop"], style, "int")
        if not ok2:
            failed.append({"prop": t["style_prop"], "error": err2})
        applied.append(t["prop"])
    return {
        "ok": not failed,
        "path": path, "style": style,
        "applied": applied, "applied_count": len(applied),
        "failed": failed,
    }


def _act_set_theme(params):
    """Set one of the xfconf theme/font keys, validated against what exists."""
    p = params or {}
    key = (p.get("key") or "").strip()
    value = p.get("value")
    if key not in THEME_KEYS:
        return {"ok": False,
                "error": f"unknown key {key!r}; expected one of {sorted(THEME_KEYS)}"}
    if value is None or str(value).strip() == "":
        return {"ok": False, "error": "value is required"}
    value = str(value).strip()
    chan, prop, vtype = THEME_KEYS[key]

    if vtype == "int":
        try:
            int(value)
        except ValueError:
            return {"ok": False, "error": f"{key} must be an integer"}

    # Refuse a theme that is not installed: xfconf accepts any string
    # happily and the desktop then silently falls back, which looks like the
    # setting did nothing.
    valid = None
    if key == "gtk_theme":
        valid = {t["name"] for t in _list_themes("gtk-3.0")}
    elif key == "wm_theme":
        valid = {t["name"] for t in _list_themes("xfwm4")}
    elif key == "icon_theme":
        valid = {t["name"] for t in _list_icon_themes()}
    elif key == "cursor_theme":
        valid = {t["name"] for t in _list_cursor_themes()}
    if valid is not None and value not in valid:
        return {
            "ok": False,
            "error": (
                f"{value!r} is not an installed {key.replace('_', ' ')}. "
                f"xfconf would accept it and the desktop would silently fall "
                f"back. Installed: {sorted(valid)}"
            ),
        }

    ok, err = _xfconf_set(chan, prop, value, vtype)
    if not ok:
        return {"ok": False, "error": err}
    return {"ok": True, "key": key, "channel": chan, "prop": prop,
            "value": _xfconf_get(chan, prop)}


def _act_set_accent(params):
    """Set the Cortex UI's own accent colour. Not an xfconf setting."""
    p = params or {}
    accent = (p.get("accent") or "").strip()
    hexv = (p.get("hex") or "").strip()

    known = {a["id"]: a for a in ACCENTS}
    if accent and accent in known:
        hexv = known[accent]["hex"]
    elif hexv:
        accent = accent or "custom"
    else:
        return {"ok": False,
                "error": f"accent must be one of {sorted(known)} or a hex colour"}
    if not _HEX_RE.match(hexv):
        return {"ok": False, "error": f"{hexv!r} is not a #rgb/#rrggbb colour"}

    conf = _read_cortex_conf()
    conf.pop("_source", None)
    conf.pop("_error", None)
    conf["accent"] = accent
    conf["accent_hex"] = hexv.lower()
    if p.get("density") in ("compact", "comfortable"):
        conf["density"] = p["density"]
    try:
        _write_cortex_conf(conf)
    except OSError as exc:
        return {"ok": False, "error": f"could not write {CORTEX_CONF}: {exc}"}
    return {"ok": True, "accent": accent, "hex": conf["accent_hex"],
            "path": CORTEX_CONF, "config": conf}


def _act_reset_accent(params):
    conf = {"accent": "orange", "accent_hex": "#ff6b1a", "density": "comfortable"}
    try:
        _write_cortex_conf(conf)
    except OSError as exc:
        return {"ok": False, "error": f"could not write {CORTEX_CONF}: {exc}"}
    return {"ok": True, "config": conf}


def _act_refresh_desktop(params):
    """Ask xfdesktop to re-read. Harmless if it is not running."""
    xfd = shutil.which("xfdesktop")
    if not xfd:
        return {"ok": False, "error": "xfdesktop not found"}
    rc, out, err = _run([xfd, "--reload"], timeout=_TIMEOUT, check=False)
    if rc != 0:
        return {"ok": False, "error": f"xfdesktop --reload rc={rc}: {(err or out).strip()[:200]}"}
    return {"ok": True}


def actions():
    return {
        "set_wallpaper": _act_set_wallpaper,
        "set_theme": _act_set_theme,
        "set_accent": _act_set_accent,
        "reset_accent": _act_reset_accent,
        "refresh_desktop": _act_refresh_desktop,
    }


if __name__ == "__main__":
    print(json.dumps(state(), indent=2, default=str))
