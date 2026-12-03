"""Mission start gate: is Rover 2 ON the saved HOME mark? (operator 2026-11-21: "Rover guides me")

Reads /fpms/pose/status from fpms_pose. Waits for the room to finish learning after a Reset Pose (a mission button start
resets first), then uses that reset's home_check (forward/left/deg vs the saved HOME view, + its nudge text).
Passes when there is nothing to compare with: no mark saved, a mark saved at this very reset (Set HOME here), or a new
room (the view does not match the mark - fpms_pose learns it and saves a new mark by itself).
FPMS_HOME_GUIDE=0 turns the gate off."""
import json, math, os, time


def _status(timeout):
    import rclpy
    from std_msgs.msg import String
    if not rclpy.ok():
        rclpy.init()
    n = rclpy.create_node("home_gate_%d" % os.getpid())
    got = {}
    n.create_subscription(String, "/fpms/pose/status", lambda m: got.__setitem__("s", m.data), 5)
    t0 = time.time()
    try:
        while time.time() - t0 < timeout:
            got.pop("s", None)
            t1 = time.time()
            while "s" not in got and time.time() - t1 < 3.0:
                rclpy.spin_once(n, timeout_sec=0.1)
            if "s" not in got:
                return None
            st = json.loads(got["s"])
            if str(st.get("room", "")).startswith("learned") and st.get("home_check") is not None:
                return st
            if str(st.get("room", "")).startswith("learned") and time.time() - t0 > 4.0:
                return st                        # learned, and still no check after 4 s: nothing to compare with
            time.sleep(0.5)
        return st
    finally:
        n.destroy_node()


def check(log=print, timeout=15.0, st=None):
    if os.environ.get("FPMS_HOME_GUIDE", "1") == "0":
        return True, "not checked (FPMS_HOME_GUIDE=0)"
    # 2026-12-02 step 1: a warm M2 passes the fresh status it holds. Used only when it is final (room learned, and the
    # home check done or no mark to check) - otherwise wait for it here exactly as before.
    if not (st is not None and str(st.get("room", "")).startswith("learned")
            and (st.get("home_check") is not None or not st.get("home_mark"))):
        st = _status(timeout)
    if st is None:
        return False, "no pose status - is fpms_pose running? Press Robot ready"
    hc = st.get("home_check")
    if hc and st.get("home_check_fresh") is False:
        return True, ("NOT checked this start - the rover has moved since the last Reset Pose (%s s ago). "
                      "Press Reset Pose at HOME to check the placement" % st.get("home_check_age_s"))
    if not st.get("home_mark"):
        return True, "no HOME mark saved - not checked"
    if not hc:
        return True, "HOME mark saved at this reset - this is the mark"
    if hc.get("lm_fail"):
        # never block a (competition) start because someone stands in front of a landmark - say it loudly instead
        return True, "NOT checked - %s" % hc.get("nudge", "M1 / M3 / Rover 1 not seen")
    if hc.get("new_room"):
        return True, "new room (score %.2f) - learned here, this spot is HOME" % hc.get("score", 0)
    off = math.hypot(hc.get("forward_mm", 0), hc.get("left_mm", 0))
    where = "%.0f mm forward, %.0f mm left, %+.1f deg of the mark" % (hc.get("forward_mm", 0), hc.get("left_mm", 0), hc.get("deg", 0))
    if hc.get("on_mark") is False:
        # 2026-11-21 operator: "It shouldnt be that serious! Even if its not home, just flag it and run! It can use its
        # odometry and camera LIVE so it still works." -> FLAG only, never block.
        return True, "FLAGGED, running anyway - %s (%.0f mm off). Next time: %s" % (where, off, hc.get("nudge", ""))
    if hc.get("on_mark") is None:
        return True, "no guide in fpms_pose yet - not checked (%s)" % where
    return True, "on the HOME mark (%s)" % where
