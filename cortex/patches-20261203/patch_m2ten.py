#!/usr/bin/env python3
"""2026-12-03 ~18:0x operator: "for m2, increase no run limit from 5 to 10 minutes". M2 (zone 2) sensor starts and the
while-in-alert repeat now wait 10 min (counted from the START of the last sensor-started M2, as before); M1 (zone 1
hand-over to Rover 2) stays 5 min. Buttons still never wait. RESET M2 TIMER clears it as before.
usage: patch_m2ten.py MISSION_IN MISSION_OUT LIDAR_JS_IN LIDAR_JS_OUT   (base: panel_mission 4473cd74)"""
import sys

si, so, ji, jo = sys.argv[1:5]
s = open(si).read()
j = open(ji).read()


def rep(old, new, which="s"):
    global s, j
    t = s if which == "s" else j
    c = t.count(old)
    if c != 1:
        sys.exit("ANCHOR count %d != 1 (%s): %r" % (c, which, old[:110]))
    t = t.replace(old, new)
    if which == "s":
        s = t
    else:
        j = t


rep('''ZD_SENSOR_EVERY_S = 300.0
''', '''ZD_SENSOR_EVERY_S = 300.0
# 2026-12-03 ~18:0x operator: "for m2, increase no run limit from 5 to 10 minutes" - a SENSOR start / repeat of M2
# (zone 2) waits 10 min; M1 (zone 1 hand-over) keeps ZD_SENSOR_EVERY_S. Buttons still never wait.
ZD_SENSOR_EVERY_MODE = {"go": 600.0}


def _zd_every(mode):
    """the sensor no-run window of this mission, in seconds"""
    return ZD_SENSOR_EVERY_MODE.get(mode, ZD_SENSOR_EVERY_S)
''')
rep('''            if now - tried.get(mode, 0.0) < ZD_SENSOR_EVERY_S:
''', '''            if now - tried.get(mode, 0.0) < _zd_every(mode):
''')
rep('''            self._ev("%s still in ALERT - %s again (every 5 min while the alert stays on)" % (name, ZONE_LABEL[mode]))
''', '''            self._ev("%s still in ALERT - %s again (every %d min while the alert stays on)"
                     % (name, ZONE_LABEL[mode], _zd_every(mode) // 60))
''')
rep('''        if snap["mode"] == mode and RUN.running():
            return ZD_SENSOR_EVERY_S
        return max(0.0, ZD_SENSOR_EVERY_S - (time.time() - self.sensor_start.get(mode, 0.0)))
''', '''        if snap["mode"] == mode and RUN.running():
            return _zd_every(mode)
        return max(0.0, _zd_every(mode) - (time.time() - self.sensor_start.get(mode, 0.0)))
''')
rep('''        return (" | sensor cooldown (one sensor trip per zone every 5 min): " + ", ".join(left)) if left else ""
''', '''        return ((" | sensor cooldown (one sensor trip: M2 every %d min, M1 every %d min): "
                 % (_zd_every("go") // 60, _zd_every("m1") // 60)) + ", ".join(left)) if left else ""
''')
rep('''                         else "one sensor trip every 5 min - %dm%02ds left; the button still works"
                         % (int(cool) // 60, int(cool) % 60)))
''', '''                         else "one sensor trip every %d min - %dm%02ds left; the button still works"
                         % (_zd_every(mode) // 60, int(cool) // 60, int(cool) % 60)))
''')
rep('''            self.status = ("ON - waiting for a zone alert (zone 2 -> M2, again every 5 min while it stays on; "
''', '''            self.status = ("ON - waiting for a zone alert (zone 2 -> M2, again every %d min while it stays on; "
                           % (_zd_every("go") // 60)
''')
rep('''            self._ev("%s started by the sensor (next sensor start of %s in 5 min at the earliest)"
                     % (ZONE_LABEL[mode], ZONE_LABEL[mode]))
''', '''            self._ev("%s started by the sensor (next sensor start of %s in %d min at the earliest)"
                     % (ZONE_LABEL[mode], ZONE_LABEL[mode], _zd_every(mode) // 60))
''')
rep("title: 'Clear the 5-min sensor timer for M2:", "title: 'Clear the 10-min sensor timer for M2:", "j")
open(so, "w").write(s)
open(jo, "w").write(j)
print("patched ->", so, jo)
