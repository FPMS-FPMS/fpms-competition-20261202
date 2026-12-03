#!/usr/bin/env python3
"""Rover 1 SITE TOOL (2026-11-09) - the one writer of the active site (~/.fpms_zones.json) and the saved sites
(~/.fpms_sites/<name>.json). Cortex's SETUP card calls it over ssh; every call prints ONE JSON line.

    site_tool.py get                         active targets + site settings + saved site names
    site_tool.py set NAME X Y [how]          M1 / M3 / WATER = (X, Y) arena mm, exactly (how: click|here|tape)
    site_tool.py clear NAME                  remove a target
    site_tool.py new NAME open|carpet        a fresh site: no targets, coordinate mode, open = no carpet edges
    site_tool.py save NAME                   the active site -> ~/.fpms_sites/NAME.json
    site_tool.py load NAME                   ~/.fpms_sites/NAME.json -> the active site
    site_tool.py settings JSON               merge into _site (start_lock_min, bounds, range_mm, approach ...)
    site_tool.py carry on|off                the position node's CARRY MODE (the scan alone tracks a lifted rover)
    site_tool.py here NAME                   NAME = where Rover 1 stands now (needs a trusted pose, held still 3 s)

Arena frame: HOME is (186, 245) facing +y (90 deg); x grows to the rover's right as it sits on HOME.
A target set here IS the target (coordinate mode): the rover stops `standoff` short of it and faces it.
"""
import json, os, re, shutil, sys, time

ACTIVE = os.environ.get("FPMS_ZONES") or os.path.expanduser("~/.fpms_zones.json")
SITES = os.environ.get("FPMS_SITES") or os.path.expanduser("~/.fpms_sites")
TARGETS = ("M1", "M3", "WATER")
DEFAULT_APPROACH = {"M1": {"standoff": 280.0, "face": None, "straight": 300.0},
                    "M3": {"standoff": 400.0, "face": None, "straight": 200.0},
                    "WATER": {"standoff": 300.0, "face": None, "straight": 200.0}}
NAME_RX = re.compile(r"^[A-Za-z0-9_-]{1,32}$")


def out(ok, **kw):
    kw["ok"] = ok
    print(json.dumps(kw))
    sys.exit(0 if ok else 1)


def load(path):
    with open(path) as f:
        return json.load(f)


def write(path, z):
    if os.path.exists(path):
        os.makedirs(SITES + "/.history", exist_ok=True)
        shutil.copy2(path, "%s/.history/%s.%s" % (SITES, os.path.basename(path).lstrip("."), time.strftime("%Y%m%d-%H%M%S")))
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(z, f, indent=1, sort_keys=True)
    os.replace(tmp, path)


def summary(z):
    site = z.get("_site") if isinstance(z.get("_site"), dict) else None
    tg = {k: {"x": v[0], "y": v[1]} for k, v in z.items() if not k.startswith("_") and isinstance(v, list) and len(v) >= 2}
    names = sorted(f[:-5] for f in os.listdir(SITES) if f.endswith(".json")) if os.path.isdir(SITES) else []
    return {"targets": tg, "site": site or {"name": "carpet (proven build)", "mode": "lidar-homing", "bounds": "carpet"},
            "saved": names}


def ros_status(seconds):
    import rclpy
    from std_msgs.msg import String
    rclpy.init()
    n = rclpy.create_node("fpms_site_tool")
    got = []
    n.create_subscription(String, "/fpms/pose_r1/status", lambda m: got.append(json.loads(m.data)), 10)
    t = time.time()
    while time.time() - t < seconds:
        rclpy.spin_once(n, timeout_sec=0.1)
    n.destroy_node()
    rclpy.shutdown()
    return got


def ros_send(text):
    import rclpy
    from std_msgs.msg import String
    rclpy.init()
    n = rclpy.create_node("fpms_site_tool")
    pub = n.create_publisher(String, "/fpms/pose/reset", 5)
    t = time.time()
    while pub.get_subscription_count() == 0 and time.time() - t < 5:
        rclpy.spin_once(n, timeout_sec=0.1)
    heard = pub.get_subscription_count() > 0
    for _ in range(3):                      # idempotent; the first one can be lost to discovery
        pub.publish(String(data=text))
        rclpy.spin_once(n, timeout_sec=0.15)
    n.destroy_node()
    rclpy.shutdown()
    return heard


def main():
    a = sys.argv[1:]
    if not a:
        out(False, why="no command")
    os.makedirs(SITES, exist_ok=True)
    z = load(ACTIVE) if os.path.exists(ACTIVE) else {}
    cmd = a[0]
    if cmd == "get":
        out(True, **summary(z))
    if cmd == "set" and len(a) >= 4:
        name = a[1].upper()
        if name not in TARGETS:
            out(False, why="only %s can be set" % ", ".join(TARGETS))
        x, y = float(a[2]), float(a[3])
        if not (-10000 <= x <= 10000 and -10000 <= y <= 10000):
            out(False, why="(%.0f, %.0f) is more than 10 m from HOME" % (x, y))
        how = a[4] if len(a) > 4 else "click"
        old = z.get(name)
        half = float(old[2]) if isinstance(old, list) and len(old) >= 3 else 60.0
        z[name] = [round(x, 1), round(y, 1), half]
        site = z.get("_site") if isinstance(z.get("_site"), dict) else None
        if site is None:
            # the first target set on the proven carpet: keep the carpet edges, switch to exact coordinates
            site = {"name": "carpet-coords", "mode": "coordinates", "bounds": "carpet", "range_mm": 4000,
                    "start_lock_min": 0.45, "approach": {}}
        site["mode"] = "coordinates"
        appr = site.setdefault("approach", {})
        appr[name] = dict(DEFAULT_APPROACH[name], **{k: v for k, v in (appr.get(name) or {}).items() if k != "face"})
        appr[name]["face"] = None                      # a moved target: the approach is chosen at run time
        site.setdefault("set_by", {})[name] = "%s %s" % (how, time.strftime("%Y-%m-%d %H:%M"))
        z["_site"] = site
        write(ACTIVE, z)
        out(True, detail="%s = (%.0f, %.0f) [%s]" % (name, x, y, how), **summary(z))
    if cmd == "clear" and len(a) >= 2:
        name = a[1].upper()
        if name in z:
            z.pop(name)
            write(ACTIVE, z)
        out(True, detail="%s cleared" % name, **summary(z))
    if cmd == "new" and len(a) >= 3:
        if not NAME_RX.match(a[1]):
            out(False, why="site name: letters, digits, _ and - only")
        keep = {k: v for k, v in z.items() if k == "M2"}       # Rover 2's target is not ours to drop
        z = dict(keep, _site={"name": a[1], "mode": "coordinates", "bounds": None if a[2] == "open" else "carpet",
                             "range_mm": 4000, "start_lock_min": 0.33 if a[2] == "open" else 0.45, "approach": {}})
        write(ACTIVE, z)
        out(True, detail="new site '%s' (%s) - set M1, M3 and the bowl" % (a[1], "no carpet edges" if a[2] == "open" else "carpet edges"), **summary(z))
    if cmd == "save" and len(a) >= 2:
        if not NAME_RX.match(a[1]):
            out(False, why="site name: letters, digits, _ and - only")
        if isinstance(z.get("_site"), dict):
            z["_site"]["name"] = a[1]
        write(ACTIVE, z)
        write(os.path.join(SITES, a[1] + ".json"), z)
        out(True, detail="saved site '%s'" % a[1], **summary(z))
    if cmd == "load" and len(a) >= 2:
        p = os.path.join(SITES, a[1] + ".json")
        if not NAME_RX.match(a[1]) or not os.path.exists(p):
            out(False, why="no saved site '%s'" % a[1])
        z = load(p)
        write(ACTIVE, z)
        out(True, detail="site '%s' is active" % a[1], **summary(z))
    if cmd == "settings" and len(a) >= 2:
        s = json.loads(a[1])
        site = z.get("_site") if isinstance(z.get("_site"), dict) else {"name": "carpet-coords", "mode": "coordinates",
                                                                          "bounds": "carpet", "range_mm": 4000, "approach": {}}
        for k in ("start_lock_min", "bounds", "range_mm", "mode"):
            if k in s:
                site[k] = s[k]
        z["_site"] = site
        write(ACTIVE, z)
        out(True, detail="site settings updated", **summary(z))
    if cmd == "carry" and len(a) >= 2:
        on = a[1] == "on"
        if not ros_send("carry on" if on else "carry off"):
            out(False, why="the position node is not listening")
        time.sleep(0.6)
        st = ros_status(1.5)
        if not st or bool(st[-1].get("carry")) != on:
            out(False, why="carry mode did not switch %s" % ("on" if on else "off"))
        out(True, carry=on, detail="CARRY MODE %s" % ("ON - carry it slowly, set it down, wait 3 s, press HERE" if on
                                                       else "OFF"), **summary(z))
    if cmd == "here" and len(a) >= 2:
        name = a[1].upper()
        if name not in TARGETS:
            out(False, why="only %s can be set" % ", ".join(TARGETS))
        st = [d for d in ros_status(3.5) if d.get("x_mm") is not None]
        if len(st) < 2:
            out(False, why="no position from the rover")
        last = st[-1]
        xs, ys = [d["x_mm"] for d in st], [d["y_mm"] for d in st]
        spread = max(max(xs) - min(xs), max(ys) - min(ys))
        if not last.get("pose_ok"):
            out(False, why="its position is not trusted right now (%s) - use a click or the tape" % last.get("why", "no recent scan fix"))
        if (last.get("score") or 0) < 0.5:
            out(False, why="the scan only half matches here (score %.2f) - its position may be off; use a click or the tape" % (last.get("score") or 0))
        if spread > 30:
            out(False, why="it is still moving (%.0f mm in 3 s) - set it down and wait" % spread)
        xs.sort(); ys.sort()
        x, y = xs[len(xs) // 2], ys[len(ys) // 2]
        sys.argv = [sys.argv[0], "set", name, "%.1f" % x, "%.1f" % y, "here (score %.2f%s)" % (last["score"], ", carried" if last.get("carry") else "")]
        return main()
    out(False, why="unknown command %r" % a)


if __name__ == "__main__":
    main()
