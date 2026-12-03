#!/usr/bin/env python3
"""Make Rover 2 ready to drive, and say what was done. Moves nothing.

    python3 scripts/ready.py        prints one JSON line

  * /estop latched   -> restart fpms-cored (the STOP authority; the latch is
                        almost never a real stop - trap 1)
  * water board FAULT -> POST /clear to waterd. A STUCK_VALUE fault re-latches
                        the estop every ~10 s (trap 12), so this goes FIRST
  * services          -> report any of the core ones that are not active
  * fpms_pose         -> start the arena-pose node if it is not running
It never arms the motors.
"""
import json, math, os, subprocess, sys, time, urllib.request
import rclpy
from std_msgs.msg import Bool

SERVICES = ["fpms-rover-agent", "fpms-stm32-bridge", "fpms-waterd", "fpms-cored",
            "fpms-rosbridge", "fpms-lidar-ros", "fpms-odom-tf"]
W = "http://127.0.0.1:8087"
POSE = os.path.expanduser("~/fpms_rover2/scripts/fpms_pose.py")


def sh(cmd, t=30):
    p = subprocess.run(["bash", "-c", cmd], capture_output=True, text=True, timeout=t)
    return p.returncode, (p.stdout + p.stderr).strip()


def estop_latched(wait=3.0):
    rclpy.init(); n = rclpy.create_node("ready_probe"); got = []
    # TRANSIENT_LOCAL like the missions (ros_node.py): cored LATCHES /estop, and a plain
    # (volatile) subscriber never receives the latched sample - 2026-10-27 this probe said
    # "no message (clear)" while every mission refused on the latched stop.
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    n.create_subscription(Bool, "/estop", lambda m: got.append(bool(m.data)), latched)
    t = time.time(); matched = None
    while time.time() - t < wait and not got:
        rclpy.spin_once(n, timeout_sec=0.1)
        # 2026-11-22 fast start: a clear latch often has NO sample (cored publishes on change) - once the publisher is
        # matched a latched sample arrives at once, so 0.5 s after the match is the answer, not the full wait
        if matched is None and n.count_publishers("/estop") > 0:
            matched = time.time()
        if matched is not None and time.time() - matched > 0.5:
            break
    n.destroy_node(); rclpy.shutdown()
    return got[-1] if got else None


# ---- POSE BEFORE A MISSION (2026-10-29 operator: "IT CANT WORK IN DIFFERENT ROOMS ... fix it
# PROPERLY"). Carried to another room / spot after the room was learned, the pose node keeps the
# OLD room and every mission refused "not fixed at HOME - press Reset Pose". Cortex now runs
#   ready.py --release --pose MM DEG --reset any|nofix|never
# MM / DEG = the mission's own HOME limit. A fixed pose inside it is kept (it is accurate - a
# reset would move HOME). Otherwise, if allowed: Reset Pose (= HOME, the rover stands where the
# mission starts) and wait for the room to be learned. "nofix" (sensor / auto starts) resets only
# a LOST pose, never a fixed one that says the rover is somewhere else.
HOME_POSE = (842.5, 157.5, 90.0)
ROOM_CHANGED_SCORE = 0.45


def pose_status(n, wait=8.0):
    from std_msgs.msg import String
    got = []
    sub = n.create_subscription(String, "/fpms/pose/status", lambda m: got.append(m.data), 10)
    t = time.time()
    while time.time() - t < wait and not got:
        rclpy.spin_once(n, timeout_sec=0.1)
    n.destroy_subscription(sub)
    try:
        return json.loads(got[-1]) if got else None
    except Exception:
        return None


def pose_verdict(d, mm, deg):
    """('ok'|'learning'|'nofix'|'off', text)"""
    if d is None:
        return "silent", "no pose message"
    # parked with the pose locked but a view unlike the learned room: carried somewhere else. A button
    # start re-learns here. Low score alone: it may be a crowd, and re-learning with them is harmless.
    if d.get("locked") and d.get("score") is not None and float(d["score"]) < ROOM_CHANGED_SCORE:
        return "nofix", "the view does not match the learned room (score %.2f)" % float(d["score"])
    fx = d.get("fix") or {}
    if not fx.get("ok") or float(d.get("fix_age_s") if d.get("fix_age_s") is not None else 99) > 5.0:
        return ("learning" if "learning" in str(fx.get("why") or "") else "nofix"), str(fx.get("why") or "no fix")[:120]
    dist = math.hypot(float(d["x_mm"]) - HOME_POSE[0], float(d["y_mm"]) - HOME_POSE[1])
    dh = (float(d["h_deg"]) - HOME_POSE[2] + 180.0) % 360.0 - 180.0
    txt = "%.0f mm / %+.1f deg from HOME" % (dist, dh)
    return ("ok" if dist <= mm and abs(dh) <= deg else "off"), txt


def ensure_pose(mm, deg, mode):
    """One line for the mission log. Never moves the rover."""
    from std_msgs.msg import String
    rclpy.init(); n = rclpy.create_node("ready_pose")
    try:
        d = pose_status(n)
        v, txt = pose_verdict(d, mm, deg)
        t = time.time()
        while v == "learning" and time.time() - t < 15.0:      # a reset just before the start
            time.sleep(0.5); d = pose_status(n); v, txt = pose_verdict(d, mm, deg)
        if v == "ok":
            return "POSE: fixed, %s - kept" % txt
        if v == "silent":
            # 2026-10-30 16:30, 16:31, 16:42: 3 s of silence read as "lost" and reset HOME to wherever the
            # rover stood. Hearing nothing says nothing about the pose: never reset on it.
            return "POSE: no answer from the pose node in 8 s - not resetting; the mission checks it itself"
        # 2026-12-02 roadmap step 2 (any position): a FIXED pose away from HOME is where the boot placed the rover
        # in the saved room map - it is right. Never reset it to HOME (that moved the whole map), whoever started it.
        if mode == "never" or v == "off":
            if v == "off":
                return "POSE: fixed, %s - kept (placed in the saved room map; a fixed pose is never reset)" % txt
            return "POSE: %s (%s) - not resetting it (%s start)" % (v, txt, "sensor/auto" if mode != "never" else "this")
        pub = n.create_publisher(String, "/fpms/pose/reset", 5)
        t = time.time()
        while pub.get_subscription_count() == 0 and time.time() - t < 5.0:
            rclpy.spin_once(n, timeout_sec=0.1)
        if pub.get_subscription_count() == 0:
            return "POSE: %s (%s) - the pose node is not listening, could not reset" % (v, txt)
        room0 = (d or {}).get("room")
        pub.publish(String(data="home"))
        t = time.time()
        while time.time() - t < 20.0:
            time.sleep(0.5)
            d2 = pose_status(n)
            v2, txt2 = pose_verdict(d2, mm, deg)
            if v2 == "ok" and (d2 or {}).get("room") != room0:
                return ("POSE: was %s (%s) - RESET to HOME here and learned the room (%s)"
                        % (v, txt, (d2 or {}).get("room")))
        return "POSE: was %s (%s) - reset to HOME, but the room was not learned in 20 s (keep the rover still)" % (v, txt)
    finally:
        n.destroy_node(); rclpy.shutdown()


def water():
    try:
        return json.loads(urllib.request.urlopen(W + "/status", timeout=4).read().decode())
    except Exception:
        return None


STOP_HOLD_S = 120


def _stop_age_ok(hold=STOP_HOLD_S):
    """(ok, why): True only when cored's journal is readable AND shows no "STOP asserted" in the last hold s."""
    rc, head = sh("journalctl -u fpms-cored -n 1 --no-pager -o cat 2>/dev/null", t=10)
    if not head.strip():
        return False, "cannot read fpms-cored's journal - leaving the e-stop latched"
    rc, out = sh("journalctl -u fpms-cored --since -%ds --no-pager -o cat 2>/dev/null | grep -c 'STOP asserted'" % hold, t=10)
    try:
        n = int(out.strip().splitlines()[-1])
    except Exception:
        return False, "could not count recent stops - leaving the e-stop latched"
    if n:
        return False, "a STOP was asserted in the last %d s" % hold
    return True, "no STOP in the last %d s" % hold


def release(did, warn, clear_estop=True):
    """Water fault, then the latched estop - the only two things that make a mission
    pre-flight refuse with the rover sitting fine at HOME. Moves nothing."""
    w = water()
    if w is None:
        warn.append("waterd not answering")
    elif w.get("fault") or w.get("state") == "FAULT":
        try:
            urllib.request.urlopen(urllib.request.Request(W + "/clear", method="POST"), timeout=6).read()
            time.sleep(3.5)
            w2 = water() or {}
            did.append("cleared water fault %s (probe now raw %s)" % (w.get("fault"), w2.get("raw")))
            if w2.get("raw") in (0, 4095) and not str(w2.get("fault") or "").startswith("STUCK"):
                did.append("water probe reads %s (dry or unplugged) - refill disabled, driving and spraying OK (firmware v6)" % w2.get("raw"))
        except Exception as e:
            warn.append("could not clear the water fault: %s" % e)
    lat = estop_latched()
    if lat and not clear_estop:
        ok_old, why_old = _stop_age_ok()
        if ok_old:
            did.append("estop latched, %s - an automatic start clears it" % why_old)
            clear_estop = True
    if lat and not clear_estop:
        # 2026-11-21 audit: an AUTOMATIC start (zone sensor / auto-refill) never clears a latched e-stop - only a
        # person can (a button start, or Robot ready). Before, any auto start >120 s after a STOP restarted cored.
        warn.append("ESTOP is latched (%s) - an automatic start does not clear it (press Robot ready or start by hand)"
                    % why_old)
        did.append("estop LATCHED - left latched (automatic start)")
        return
    if lat:
        sh("sudo systemctl restart fpms-cored.service"); time.sleep(6)
        lat2 = estop_latched()
        did.append("estop was latched - restarted fpms-cored (%s)" % ("STILL latched" if lat2 else "now clear"))
        if lat2:
            warn.append("estop is still latched")
    elif lat is None:
        did.append("estop: no message (clear - cored publishes on change)")
    return lat


def main():
    did, warn = [], []
    if "--release" in sys.argv:
        # operator 2026-10-29: one STOP press latched /estop and the next refill refused
        # ("PRE-FLIGHT FAILED") until Robot ready. Cortex runs this before a mission now.
        # Cortex passes --reset any only for a start a PERSON pressed; sensor / auto starts pass nofix / never.
        by_person = "--reset" in sys.argv and sys.argv[sys.argv.index("--reset") + 1] == "any"
        release(did, warn, clear_estop=by_person)
        print("RELEASE: " + ("; ".join(d for d in did if d) or "estop clear, water board OK")
              + ((" | WARN: " + "; ".join(warn)) if warn else ""), flush=True)
        if not by_person and any(w.startswith("ESTOP is latched") for w in warn):
            print("RELEASE: NOT starting - the e-stop is latched and this start was automatic", flush=True)
            return 1
        if "--pose" in sys.argv:
            i = sys.argv.index("--pose")
            mode = sys.argv[sys.argv.index("--reset") + 1] if "--reset" in sys.argv else "never"
            try:
                print(ensure_pose(float(sys.argv[i + 1]), float(sys.argv[i + 2]), mode), flush=True)
            except Exception as e:                      # never block a mission on this helper
                print("POSE: check failed (%s) - the mission checks the pose itself" % e, flush=True)
        return 0
    release(did, warn)
    down = [s for s in SERVICES if sh("systemctl is-active " + s)[1] != "active"]
    if down:
        warn.append("services not active: " + ", ".join(down))
    rc, out = sh("pgrep -f '[f]pms_pose.py' | head -1")
    if not out:
        sh("cd ~ && (setsid nohup python3 -u %s > /tmp/fpms_pose.log 2>&1 &)" % POSE); time.sleep(3)
        rc, out = sh("pgrep -f '[f]pms_pose.py' | head -1")
        did.append("started the arena-pose node" if out else "")
        if not out:
            warn.append("arena-pose node did not start - see /tmp/fpms_pose.log")
    w3 = water() or {}
    if str(w3.get("sens") or "") == "RAIL" and not any("dry or unplugged" in d for d in did):
        did.append("water probe at a rail (dry or unplugged) - refill disabled, driving and spraying OK")
    if w3.get("fault"):
        warn.append("water board FAULT %s - the pumps are off and the motors will be stopped" % w3.get("fault"))
    ready = not warn
    print(json.dumps({"ready": ready, "did": [d for d in did if d], "warn": warn,
                      "water_pct": (water() or {}).get("pct")}))
    return 0 if ready else 1


if __name__ == "__main__":
    # 2026-12-02 operator ("check all code for any errors that stop it from moving - I don't want any"): Cortex runs
    # `ready.py --release ... && <mission>`, so ANY crash in here (ROS failing to start in the e-stop probe, waterd
    # hanging, a bad argument) silently cancelled M1 / FIREWALL / REFILL. Now a crash is logged and the mission goes.
    # The ONE deliberate refusal stays: an AUTOMATIC start just after the operator pressed STOP (exit 1 from main).
    try:
        rc = main()
    except SystemExit:
        raise
    except BaseException as e:                       # noqa: BLE001 - never let this helper block a mission
        if isinstance(e, KeyboardInterrupt):
            raise
        import traceback
        print("RELEASE: helper error (%s: %s) - NOT blocking the mission" % (type(e).__name__, e), flush=True)
        traceback.print_exc(limit=3)
        rc = 0 if "--release" in sys.argv else 1
    sys.exit(rc)
