"""S-CURVE drive for Rover 2 (2026-10-25, operator: "instead of stop-turn for
M1 it should be an S-CURVE - one continuous fluid steering motion").

plan(pts, tgt_f, tgt_l, end_gap_mm)  -> path or (None, why)
    pts      LiDAR obstacle points in the START rover frame (x fwd, y left, mm)
    tgt_f/l  M1 centre in that frame; the path ends end_gap_mm short of it,
             heading straight at it.
    The path starts on the rover's nose line (heading 0) and is a smooth S:
    y(x) = Y * smootherstep(x / Lx) up to Lx, then straight. Lx is searched
    for the smoothest curve that keeps every obstacle point >= CLEAR_MM from
    the centre line and never bends tighter than R_MIN_MM.

follow(chassis, path, log, reverse=False) -> (ok, why, progress_mm)
    Pure pursuit at 20 Hz on /odom (x, y and the board's fused yaw; the pose
    node corrects the same yaw against landmarks every 0.5 s). Wheel duties are
    BASE +/- DELTA, DELTA = feed-forward + PI on the measured yaw rate.
    reverse=True drives the same path backwards (from its end to its start).
    Stops on: path end, >MAX_XTRACK_MM off the path, body within BODY_STOP_MM
    of anything, stall, timeout, estop.
"""
import math, re, time
import rclpy
from nav_msgs.msg import Odometry

CLEAR_MM = float(__import__("os").environ.get("M1_CLEAR_MM", "240"))   # venue override (2026-11-12: the reversing return stopped 53 mm from the obstacle at 240+15)
# history: # obstacle point to path centre line (body half 130 + 110). 19:01: 230 from a 67 mm-off start stopped 60 mm from the box on the way back; 240 = +10 mm, ~1 deg more swing. 18:45: back to 230 (270 -> 250 -> 230) - the box hits were a 5-6 deg HEADING error, now fixed (live turn 0.2 deg off the scan); 250 still swung ~11 deg past M1 (operator: overshoots)
                          # (+100): 2026-10-26 15:37 and 16:50 the M1 way back came within 57 mm
                          # of the box at the same spot - from HOME the LiDAR sees only the box's
                          # FRONT face, so its far corner sits ~25 mm closer than planned, and a
                          # 30-40 mm tracking error took the rest. (A reverse heading cap and a
                          # longer reverse look-ahead were tried: both lost to a 10 deg crab.)
R_MIN_MM = 250.0          # tightest bend allowed
BASE = 22                 # forward duty - SLOWER than StraightDrive (26) so the
                          # LiDAR fixes and the camera keep up (operator 2026-10-25:
                          # "went too fast, curved too much, practically went to M3")
DELTA_MAX = 40            # 2026-10-25 00:49: 14 eased OUT round the box fine but could not
                          # steer back IN (124 mm off, stopped 400 mm short). Firm like
                          # the reverse (which tracked within 7-23 mm); still slow (BASE 22)
WHEEL_MAX = 48            # the motor bridge REFUSES (zeroes) any wheel beyond +/-50
                          # (FPMS_BRIDGE_MAX_DUTY) - 2026-10-25 first run did not move
KFF = 1.3                 # duty per deg/s of wanted yaw rate
KP = 0.6
KI = 0.6
LOOK_MM = 150.0           # 2026-10-25 tuning on a simulator built from MEASURED chassis data
                          # (yaw rate 2.75 deg/s at a 28 duty difference; spot turns 72->12,
                          # 84->36, 100->78 deg/s), which reproduced the 00:49 failure exactly
                          # (123 vs 124 mm off). 150/1.3/0.6: 20/20 complete, worst 48 mm off,
                          # body >= 79 mm from the box; still 20/20 with the yaw response
                          # 0.6-1.6x, speed 0.7-1.3x and the pose 0.25 s late.
MAX_XTRACK_MM = 120.0
MAX_XTRACK_REV_MM = 180.0
# Reverse needs FIRMER steering than forward: 2026-10-25 00:42 the gentle
# settings (delta 14, look 300) let the tail swing 121 mm off in 141 mm; the
# 00:35 return with firm settings came all the way home.
DELTA_MAX_REV = 40
LOOK_REV_MM = 150.0
KFF_REV, KP_REV = 1.3, 0.6     # reversing out of M1 the pose is odometry-only (no landmark fix there)
BODY_STOP_MM = 60.0
STALL_S = 3.0
# 2026-10-26 audit: the pose's arrival time was read and ignored, so a frozen
# pose (fpms_pose stalled, DDS hiccup) kept steering blind until STALL_S - up to
# ~0.5 m at cruise. The pose comes at a steady 10 Hz (max gap 0.10 s measured).
POSE_STALE_S = 0.6
STALL_MOVE_S = 1.5        # 2026-10-26 15:37, M1's way back: pinned against the obstacle,
                          # the wheels read 0 mm for 5 s while the heading crept -2 -> -6
                          # deg - "turning" reset the stall clock, so it kept pushing. A
                          # path follower never means to turn in place: no TRAVEL is a stall.
WHEEL_STALL_S = 0.8       # ...and the wheels themselves not turning while driven
WHEEL_STALL_MM = 5.0
HZ = 20.0
FRONT_MM, BACK_MM, HALF_MM = 200.0, 120.0, 130.0


def _E_SOURCE():
    import os
    return os.environ.get("STEER_POSE", "pose")      # "odom" = the old raw-odometry steering


def _smoother(t):
    t = min(1.0, max(0.0, t))
    return t * t * t * (t * (t * 6 - 15) + 10)


def _path(Y, Lx, end_x, step=10.0):
    out, x = [], 0.0
    while x <= end_x + 1e-6:
        out.append((x, Y * _smoother(x / Lx) if Lx > 0 else Y))
        x += step
    return out


def _curv_max(p):
    k = 0.0
    for i in range(1, len(p) - 1):
        (x0, y0), (x1, y1), (x2, y2) = p[i - 1], p[i], p[i + 1]
        a = math.hypot(x1 - x0, y1 - y0); b = math.hypot(x2 - x1, y2 - y1); c = math.hypot(x2 - x0, y2 - y0)
        area2 = abs((x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0))
        if a * b * c > 0:
            k = max(k, 2 * area2 / (a * b * c))
    return k


def _clearance(p, pts, skip_near=None, skip_r=0.0):
    worst = None
    for (px, py) in pts:
        if skip_near and math.hypot(px - skip_near[0], py - skip_near[1]) < skip_r:
            continue
        if px < -BACK_MM or px > p[-1][0] + FRONT_MM:
            continue
        d = min(math.hypot(px - x, py - y) for (x, y) in p[::2])
        worst = d if worst is None or d < worst else worst
    return worst


def plan(pts, tgt_f, tgt_l, end_gap_mm):
    end_x = tgt_f - end_gap_mm
    if end_x < 300:
        return None, "target too close for an S-curve"
    best = None
    for Lx in range(400, int(end_x) + 1, 25):
        p = _path(tgt_l, float(Lx), end_x)
        k = _curv_max(p)
        if k > 1.0 / R_MIN_MM:
            continue
        c = _clearance(p, pts, skip_near=(tgt_f, tgt_l), skip_r=220.0)
        if c is not None and c < CLEAR_MM:
            continue
        best = (Lx, p, k, c)
        break                      # the shortest S that is legal is the most direct
    if best is None:
        return None, "no S-curve clears the obstacles by %.0f mm with a bend >= %.0f mm radius" % (CLEAR_MM, R_MIN_MM)
    Lx, p, k, c = best
    return {"path": p, "Lx": Lx, "r_min": 1.0 / k if k else 9e9, "clear": c,
            "length": sum(math.hypot(p[i][0] - p[i - 1][0], p[i][1] - p[i - 1][1]) for i in range(1, len(p)))}, "ok"


class _Odom:
    """Raw /odom (wheels + the board's fused yaw). Drifts in a curve - used only
    for the heading reference of the final squaring turn."""
    def __init__(self, node):
        self.v = None
        self.sub = node.create_subscription(Odometry, "/odom", self._cb, 20)

    def _cb(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.v = (m.pose.pose.position.x * 1000.0, m.pose.pose.position.y * 1000.0, yaw, time.time())


class _Pose:
    """Rover 2's arena pose (/fpms/pose/arena, 20 Hz; mm + yaw in RADIANS here):
    any-room fpms_pose - odometry + scan matching to the room learned at HOME.
    2026-10-25: steering on raw /odom let the rover curve off towards M3 while
    it 'stayed on the path'."""
    def __init__(self, node):
        from geometry_msgs.msg import PoseStamped
        self.v = None
        self.sub = node.create_subscription(PoseStamped, "/fpms/pose/arena", self._cb, 10)

    def _cb(self, m):
        q = m.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.v = (m.pose.position.x * 1000.0, m.pose.position.y * 1000.0, yaw, time.time())


HOLD_S = 6.0          # pause on a close object this long before giving up
HOLD_CLEAR_S = 1.0    # ...it must stay clear this long to carry on
HOLD_MAX = 3          # pauses per drive


def _pausable(why, reverse):
    """Pause (instead of stopping) only where 'clear' can be trusted. The scanner drops
    everything under 170 mm, and beside / behind the body (130 / 120 mm) a thing that came
    closer would VANISH and read as clear (audit 2026-10-29). Behind the tail reversing, within
    45 deg, the body reaches past 170 mm - no blind band.
    A silent LiDAR pauses too: the hold only ends on fresh, clear scans."""
    if "LiDAR silent" in why:
        return True
    m = re.search(r"at ([+-]?\d+(?:\.\d+)?) deg", why)
    if not m:
        return False
    b = float(m.group(1))
    # 2026-10-30: forward, a person BESIDE the rover pauses too. Inside the blind band (under 40 mm of
    # the side) they can read as gone, but driving forward does not close on something beside the body.
    return abs(b) >= 135.0 if reverse else abs(b) <= 100.0


def follow(chassis, node, path, log, reverse=False, safety=None, frame=None):
    """frame = (odom x, y, yaw) the path is drawn in. Forward: None = here and
    now (returned, so the way back can use it). Reverse: pass the SAME frame -
    then the return corrects wherever the rover really stopped instead of
    assuming it stopped exactly on the path end (sim: 485 mm off without it)."""
    od = (_Odom if _E_SOURCE() == "odom" else _Pose)(node)
    t0 = time.time()
    while od.v is None and time.time() - t0 < 2.0:
        chassis.pump(0.05)
    if od.v is None:
        node.destroy_subscription(od.sub); return False, "no /odom", 0.0, frame
    if frame is None:
        if reverse:
            node.destroy_subscription(od.sub); return False, "reverse needs the outbound frame", 0.0, frame
        frame = od.v[:3]
    if reverse:
        path = list(reversed(path))
    n_real = len(path)
    # look-ahead runway: 300 mm straight on past the end, so pure pursuit
    # arrives pointing ALONG the path instead of cutting the last bend
    (xa, ya), (xb, yb) = path[-2], path[-1]
    dl = math.hypot(xb - xa, yb - ya) or 1.0
    ux, uy = (xb - xa) / dl, (yb - ya) / dl
    path = path + [(xb + ux * 10.0 * i, yb + uy * 10.0 * i) for i in range(1, 31)]
    ox0, oy0, oyaw0 = frame
    base = -BASE if reverse else BASE
    idx, integ, last_yaw, last_t = 0, 0.0, oyaw0, time.time()
    now_log = time.time; last_log = [0.0]
    rate_f = 0.0
    spd_f, lpx, lpy = 0.0, None, None
    mpx = mpy = mth = 0.0
    prog_t = time.time()
    trav_t = time.time()
    wheel0 = getattr(getattr(chassis, "n", None), "odom_mm", None)
    wheel_t = time.time()
    why, ok = "end of path", True
    period = 1.0 / HZ
    pauses = 0
    try:
        while True:
            chassis.pump(period)
            x0, y0, yaw, ts = od.v
            if time.time() - ts > POSE_STALE_S:
                ok, why = False, "pose stale (no update for %.1f s)" % (time.time() - ts); break
            dx, dy = x0 - ox0, y0 - oy0
            c, s = math.cos(-oyaw0), math.sin(-oyaw0)
            px, py = dx * c - dy * s, dx * s + dy * c          # position in the start frame
            th = math.atan2(math.sin(yaw - oyaw0), math.cos(yaw - oyaw0))
            # progress along the path (monotonic window)
            best_i, best_d = idx, 1e9
            for i in range(idx, min(n_real, idx + 40)):
                d = math.hypot(path[i][0] - px, path[i][1] - py)
                if d < best_d:
                    best_i, best_d = i, d
            idx = best_i
            if now_log() - last_log[0] >= 0.5:
                last_log[0] = now_log()
                log("     %s %4.0f/%4.0f mm  off-line %3.0f  heading %+5.1f" % (
                    "back" if reverse else "out ", idx * 10.0, (n_real - 1) * 10.0, best_d, math.degrees(th)))
            if best_d > (MAX_XTRACK_REV_MM if reverse else MAX_XTRACK_MM):
                ok, why = False, "%.0f mm off the path" % best_d; break
            remain = sum(math.hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1])
                         for i in range(idx + 1, n_real))
            if remain <= 45.0:          # coast covers the rest
                break
            # look-ahead point
            j, acc = idx, 0.0
            while j + 1 < len(path) and acc < (LOOK_REV_MM if reverse else LOOK_MM):
                acc += math.hypot(path[j + 1][0] - path[j][0], path[j + 1][1] - path[j][1]); j += 1
            tx, ty = path[j]
            rx = (tx - px) * math.cos(-th) - (ty - py) * math.sin(-th)
            ry = (tx - px) * math.sin(-th) + (ty - py) * math.cos(-th)
            L2 = max(1.0, rx * rx + ry * ry)
            k = 2.0 * (-ry if reverse else ry) / L2                # 1/mm, + = turn left (CCW)
            now = time.time()
            dt = max(1e-3, now - last_t)
            yr = math.degrees(math.atan2(math.sin(yaw - last_yaw), math.cos(yaw - last_yaw))) / dt
            rate_f = 0.6 * rate_f + 0.4 * yr
            last_yaw, last_t = yaw, now
            sp = math.hypot(px - lpx, py - lpy) / dt if lpx is not None else 0.0
            lpx, lpy = px, py
            spd_f = 0.7 * spd_f + 0.3 * sp
            v = max(80.0, spd_f)                                   # mm/s, measured (it slows in bends)
            want = math.degrees(v * k)                            # deg/s
            err = want - rate_f
            integ = max(-25.0, min(25.0, integ + err * dt))
            kff, kp, dmax = (KFF_REV, KP_REV, DELTA_MAX_REV) if reverse else (KFF, KP, DELTA_MAX)
            delta = kff * want + kp * err + KI * integ
            delta = max(-dmax, min(dmax, delta))
            # slow down in a tight bend so the OUTER wheel stays under the cap
            b = math.copysign(min(abs(base), WHEEL_MAX - abs(delta)), base)
            left = max(-WHEEL_MAX, min(WHEEL_MAX, b - delta))
            right = max(-WHEEL_MAX, min(WHEEL_MAX, b + delta))
            chassis.duty(int(round(left)), int(round(right)))
            if safety:
                bad = safety()
                if bad and pauses < HOLD_MAX and _pausable(bad, reverse):
                    # 2026-10-29 operator ("NOT spraying" - M1 stopped 370 mm in on ONE close
                    # reading, 36 mm at -42 deg, nothing there afterwards): a foot, a hand or a
                    # swinging tube must not end the mission. Stop, watch up to HOLD_S; if it
                    # clears and STAYS clear HOLD_CLEAR_S, carry on along the same path. A thing
                    # that stays is a real obstacle -> stop exactly as before.
                    pauses += 1
                    chassis.stop()
                    log("     PAUSED (%s) - waiting up to %.0f s for it to clear" % (bad, HOLD_S))
                    tp = time.time(); clear_since = None
                    while time.time() - tp < HOLD_S:
                        chassis.pump(0.1)
                        if safety():
                            clear_since = None
                        elif clear_since is None:
                            clear_since = time.time()
                        elif time.time() - clear_since >= HOLD_CLEAR_S:
                            break
                    held = time.time() - tp
                    if clear_since is not None and time.time() - clear_since >= HOLD_CLEAR_S:
                        log("     clear after %.1f s - carrying on" % held)
                        t0 += held
                        # restart from standstill: 1 s of stall grace again, fresh controller state
                        prog_t = trav_t = wheel_t = time.time() + 1.0
                        wheel0 = getattr(getattr(chassis, "n", None), "odom_mm", None)
                        integ, last_t, lpx = 0.0, time.time(), None
                        last_yaw, rate_f, spd_f = od.v[2], 0.0, 0.0
                        continue
                    bad = safety() or bad
                    log("     still there after %.0f s - stopping" % held)
                if bad:
                    ok, why = False, bad; break
            # stalled = neither moving nor turning (a sharp bend may turn nearly in place)
            if math.hypot(px - mpx, py - mpy) > 8.0 or abs(math.degrees(th) - mth) > 2.0:
                if math.hypot(px - mpx, py - mpy) > 8.0:
                    trav_t = now
                mpx, mpy, mth, prog_t = px, py, math.degrees(th), now
            elif now - prog_t > STALL_S:
                ok, why = False, "stalled (not moving or turning for %.1f s)" % STALL_S; break
            if now - trav_t > STALL_MOVE_S:
                ok, why = False, "stalled: no travel for %.1f s (pushing against something?)" % STALL_MOVE_S; break
            w_now = getattr(getattr(chassis, "n", None), "odom_mm", None)
            if w_now is not None and wheel0 is not None:
                if w_now - wheel0 > WHEEL_STALL_MM:
                    wheel0, wheel_t = w_now, now
                elif now - wheel_t > WHEEL_STALL_S and now - t0 > 1.0:
                    ok, why = False, "stalled: the wheels have not turned for %.1f s (pushing against something?)" % WHEEL_STALL_S; break
            if now - t0 > 30.0:
                ok, why = False, "timeout"; break
    finally:
        chassis.stop(); chassis.pump(0.4)
        node.destroy_subscription(od.sub)
    done = sum(math.hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1]) for i in range(1, idx + 1))
    return ok, why, done, frame


def plan_steer(pts, dist, end_gap_mm):
    """Rover ALREADY FACING the target (turned on the spot). Drive towards it
    with only a SLIGHT STEER: y(x) = A * sin^2(pi x / Lb) - ease out A mm to
    the side around an obstacle, ease back onto the line, arrive on the line
    facing the target. Smallest A that clears everything by CLEAR_MM, then
    the gentlest (longest) bump. A = 0 = dead straight. Either side."""
    end_x = dist - end_gap_mm
    if end_x < 150:
        return None, "target too close"
    tgt = (dist, 0.0)
    # only what could touch the corridor (was every scan point - 4 s per plan)
    pts = [(x, y) for (x, y) in pts if -150.0 < x < end_x + 250.0 and abs(y) < 700.0
           and math.hypot(x - dist, y) > 220.0]
    for A in [0.0] + [s * a for a in range(10, 301, 10) for s in (1.0, -1.0)]:
        lbs = [end_x] if A == 0 else list(range(int(end_x), 299, -50))
        for Lb in lbs:
            p = [(x, A * math.sin(math.pi * x / Lb) ** 2 if x <= Lb else 0.0)
                 for x in [i * 10.0 for i in range(int(end_x // 10) + 1)]]
            if p[-1][0] < end_x:
                p.append((end_x, 0.0))
            k = _curv_max(p)
            if k > 1.0 / R_MIN_MM:
                continue
            c = _clearance(p, pts)
            if c is not None and c < CLEAR_MM:
                continue
            length = sum(math.hypot(p[i][0] - p[i - 1][0], p[i][1] - p[i - 1][1]) for i in range(1, len(p)))
            return {"path": p, "A": A, "Lb": Lb, "r_min": 1.0 / k if k else 9e9, "clear": c,
                    "length": length, "Lx": Lb}, "ok"
    return None, "no slight steer (up to 300 mm either side) clears the obstacle by %.0f mm" % CLEAR_MM


R_GENTLE = (4000.0, 3000.0, 2500.0, 2000.0, 1600.0, 1300.0, 1000.0)   # "curve VERY slightly"


def _arc_end(s1, R, psi):
    sg = 1.0 if psi > 0 else -1.0
    return (s1 + R * abs(math.sin(psi)), sg * R * (1 - math.cos(psi)))


def _arc_path(M, R, s1, end_gap, step=10.0):
    """STRAIGHT for s1, then ONE arc of radius R turning towards M until M is
    dead ahead, then straight on to end_gap short of M. None if impossible."""
    mx, my = M
    sg = 1.0 if my > 0 else -1.0
    # heading psi where the line from the arc end, at heading psi, passes through M
    def f(psi):
        ax, ay = _arc_end(s1, R, psi)
        return (mx - ax) * math.sin(psi) - (my - ay) * math.cos(psi)
    prev, psi = f(0.0), None
    for j in range(1, 46):                           # up to 90 deg, 2 deg steps, then bisect
        t = sg * math.radians(2.0 * j)
        cur = f(t)
        if (prev < 0) != (cur < 0):
            lo, hi = sg * math.radians(2.0 * (j - 1)), t
            for _ in range(16):
                mid = (lo + hi) / 2
                if (f(lo) < 0) == (f(mid) < 0): lo = mid
                else: hi = mid
            psi = (lo + hi) / 2; break
        prev = cur
    if psi is None:
        return None, None
    A = _arc_end(s1, R, psi)
    # M must be AHEAD of the arc end, and far enough to stop end_gap short
    if (mx - A[0]) * math.cos(psi) + (my - A[1]) * math.sin(psi) < end_gap + 20:
        return None, None
    E = (mx - end_gap * math.cos(psi), my - end_gap * math.sin(psi))
    pts, x = [], 0.0
    while x < s1:
        pts.append((x, 0.0)); x += step
    n = max(2, int(R * abs(psi) / step))
    for k in range(n + 1):
        t = abs(psi) * k / n
        pts.append((s1 + R * math.sin(t), sg * R * (1 - math.cos(t))))
    L = math.hypot(E[0] - A[0], E[1] - A[1]); k = max(1, int(L / step))
    for i in range(1, k + 1):
        pts.append((A[0] + (E[0] - A[0]) * i / k, A[1] + (E[1] - A[1]) * i / k))
    return pts, math.degrees(psi)


PLAN_MARGIN_MM = 15.0     # the HOME plan wants CLEAR_MM + this: the real turn never lands exactly
                          # (01:24: planned 232 mm, after the turn the fresh scan said < 230 -> refused)


def plan_line(pts_turned, M, end_gap, clear=None):
    """For a rover ALREADY turned: straight ahead (as long as possible), then one
    gentle arc (as large a radius as possible) until M is dead ahead, then
    straight to end_gap short of M. pts_turned/M in the turned frame."""
    clear = CLEAR_MM if clear is None else clear
    pts = [(x, y) for (x, y) in pts_turned if math.hypot(x - M[0], y - M[1]) > 220.0
           and -150.0 < x < M[0] + 250.0 and abs(y) < 800.0]
    if abs(M[1]) < 15.0:                                         # M1 on the line: stay straight
        p = [(i * 10.0, 0.0) for i in range(int((M[0] - end_gap) // 10) + 1)]
        cl = _clearance(p, pts)
        return (p, None, 0.0, cl, p[-1][0]) if (cl is None or cl >= clear) else None
    for R in R_GENTLE:
        top = int(M[0]) - 300
        for s1 in list(range(top, -1, -50)):                   # coarse, longest straight first
            p, psi = _arc_path(M, R, float(s1), end_gap)
            if p is None:
                continue
            cl = _clearance(p, pts)
            if cl is None or cl >= clear:
                for s2 in range(min(top, s1 + 40), s1, -10):    # refine upward
                    q, psi2 = _arc_path(M, R, float(s2), end_gap)
                    if q is not None:
                        c2 = _clearance(q, pts)
                        if c2 is None or c2 >= clear:
                            return q, R, psi2, c2, float(s2)
                return p, R, psi, cl, float(s1)
    return None


def plan_aim(pts_start, b_deg, D, end_gap, max_extra=35.0):
    """OPERATOR'S M1 MOTION (2026-10-26): turn LEFT on the spot until the line
    ahead is clear of the obstacle, drive STRAIGHT; if M1 is on that line stay
    straight, otherwise ONE very slight curve so the rover arrives facing M1.
    Smallest turn first, then the gentlest curve, then the longest straight.
    pts_start: obstacle points in the START frame; b_deg/D: M1 bearing/range."""
    near = [(x, y) for (x, y) in pts_start if math.hypot(x, y) < D + 300.0]   # nothing beyond M1 matters

    def at(a):
        c, s_ = math.cos(math.radians(-a)), math.sin(math.radians(-a))
        M = (D * math.cos(math.radians(b_deg - a)), D * math.sin(math.radians(b_deg - a)))
        r = plan_line([(x * c - y * s_, x * s_ + y * c) for (x, y) in near], M, end_gap,
                      clear=CLEAR_MM + PLAN_MARGIN_MM)
        return (r, M) if r else None

    hit = None
    for k in range(0, int(max_extra) + 1):          # 1 deg steps first ...
        res = at(b_deg + k)
        if res:
            hit = k; break
    if hit is None:
        return None, "no turn up to %.0f deg past M1 gives a clear line with a gentle curve" % max_extra
    best = (b_deg + hit, at(b_deg + hit))
    if hit > 0:                                      # ... then the half degree before it
        res = at(b_deg + hit - 0.5)
        if res:
            best = (b_deg + hit - 0.5, res)
    a, ((p, R, psi, cl, s1), M) = best
    return _pack(a, p, R, psi, cl, M, s1), "ok"


def _pack(a, p, R, psi, cl, M, s1):
    length = sum(math.hypot(p[i][0] - p[i - 1][0], p[i][1] - p[i - 1][1]) for i in range(1, len(p)))
    return {"face": a, "path": p, "R": R, "psi": psi, "clear": cl, "length": length, "straight": s1,
            "target": M, "r_min": R or 9e9, "A": 0.0, "Lx": 0}


def replan_after_turn(pts_turned, M, end_gap, max_extra=8.0):
    """After the on-the-spot turn: fit the line on the REAL scan. If it is a
    little short of CLEAR_MM, add a small extra LEFT turn (0.5 deg steps, up to
    max_extra) instead of giving up. Returns (extra_deg, line, M_after) or None."""
    for k in range(0, int(max_extra * 2) + 1):
        e = 0.5 * k
        c, s_ = math.cos(math.radians(-e)), math.sin(math.radians(-e))
        Me = (M[0] * c - M[1] * s_, M[0] * s_ + M[1] * c)
        pe = [(x * c - y * s_, x * s_ + y * c) for (x, y) in pts_turned]
        r = plan_line(pe, Me, end_gap)
        if r:
            return e, r, Me
    return None
