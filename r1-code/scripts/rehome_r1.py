#!/usr/bin/env python3
"""Rover 1 RE-HOME WITHOUT TURNING ON THE SPOT (2026-11-05 campaign). In-place turns slide this chassis 100-250 mm (a
diagonal wheel pair stalls), so pivoting back onto HOME only moves the error (RUN HOME 16:44: 239 mm right -> 131 mm
left). Instead: drive FORWARD along a smooth curve (cubic Bezier from the current heading to heading 90) that ends
straight above HOME, REVERSE straight down to HOME + REV_STOP_MM, then the normal square-up + close-on-HOME.
   rehome_r1.py          plan only - prints the curve and its clearance, nothing moves
   rehome_r1.py --go     drive it"""
import json, math, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rclpy                      # noqa: E402
import m3_pursuit as m            # noqa: E402

ABOVE_MM = 315.0      # the curve ends this far straight above HOME (the obstacle's near edge is ~570 mm further up)
HANDLE_MM = 150.0     # Bezier handles: leave along the current heading, arrive along 90
REV_STOP_MM = 130.0   # AUDIT 2026-11-05: reverses overshoot 80-128 mm; 85 could leave the tail ~30 mm off the back boundary
MAX_HDG_OFF = 45.0    # the forward curve needs the rover roughly facing the arena


def bezier(p0, p1, p2, p3, k=10):
    out = []
    for i in range(k + 1):
        t = i / float(k)
        a, b, c, d = (1 - t) ** 3, 3 * t * (1 - t) ** 2, 3 * t * t * (1 - t), t ** 3
        out.append((a * p0[0] + b * p1[0] + c * p2[0] + d * p3[0], a * p0[1] + b * p1[1] + c * p2[1] + d * p3[1]))
    return out


def main():
    go = "--go" in sys.argv
    rclpy.init()
    n = m.Pursuit()
    try:
        if not n.wait():
            print(json.dumps({"ok": False, "why": "no pose or scan feed"}))
            return 1
        p = n.ap
        hx, hy = m.HOME_XY
        d0, dh = math.hypot(p[0] - hx, p[1] - hy), m.wrap(p[2] - m.HOME_FACE)
        print("  rover at (%.0f, %.0f) hdg %.1f - %.0f mm / %+.1f deg from HOME" % (p[0], p[1], p[2], d0, dh))
        if d0 <= 60.0 and abs(dh) <= 8.0:
            print(json.dumps({"ok": True, "detail": "already on HOME (%.0f mm, %+.1f deg)" % (d0, dh)}))
            return 0
        top = (hx, hy + ABOVE_MM)
        at_top = math.hypot(p[0] - top[0], p[1] - top[1]) <= 200.0
        if abs(dh) > MAX_HDG_OFF and not at_top:
            print(json.dumps({"ok": False, "why": "facing %.0f deg - the forward curve needs it within %.0f of 90" % (p[2], MAX_HDG_OFF)}))
            return 1
        top = (hx, hy + ABOVE_MM)
        u = (math.cos(math.radians(p[2])), math.sin(math.radians(p[2])))
        curve = bezier((p[0], p[1]), (p[0] + HANDLE_MM * u[0], p[1] + HANDLE_MM * u[1]), (hx, top[1] - HANDLE_MM), top)
        obs, nsc = n.obstacles()
        # 2026-11-05 16:47: at x 56 the arena mat limit (x >= 70 near HOME) refused the curve at once - it drives AWAY
        # from that edge; same allowance main() gives M3 near its edge
        m.MAT_SLACK.update({"left": 220.0, "top": 0.0, "within": 1e9, "zone": (hx, hy)})
        clr = min((m.seg_clearance(curve[i], curve[i + 1], obs) or 9999.0) for i in range(len(curve) - 1))
        need = m.sf.ROVER_HALF + 60.0
        print("  forward curve %s -> clearance %.0f mm (needs %.0f)" % ([(round(x), round(y)) for x, y in curve[::2]], clr, need))
        if clr < need:
            print(json.dumps({"ok": False, "why": "the forward curve is not clear (%.0f mm)" % clr}))
            return 1
        if not go:
            print(json.dumps({"ok": True, "detail": "plan only - nothing moved"}))
            return 0
        r1 = "already at the top" if at_top else m.drive_path(n, curve, top, m.LEG_SCORE_MIN, False)
        q = n.ap
        if not at_top and r1 not in ("arrived", "docked") and math.hypot(q[0] - top[0], q[1] - top[1]) > 80.0:
            # 16:47: the curve stopped at once and the old script reversed anyway - into the back boundary. NEVER again.
            print(json.dumps({"ok": False, "why": "the forward curve did not get there (%s) - NOT reversing; now (%.0f, %.0f) hdg %.1f" % (r1, q[0], q[1], q[2])}))
            return 1
        if abs(m.wrap(q[2] - m.HOME_FACE)) > 60.0:
            # 17:00: a 136 deg square-up at the top slid it 150 mm and the reverse after it spun the rover into the
            # bottom-left corner (wedged). Big pivots near HOME are not recoverable blind - stop and say so.
            print(json.dumps({"ok": False, "why": "facing %.0f at the top - a %.0f deg pivot is too big to do blind" % (q[2], abs(m.wrap(q[2] - m.HOME_FACE)))}))
            return 1
        if abs(m.wrap(q[2] - m.HOME_FACE)) > 6.0:
            # 16:50: pursuit arrived at the top facing 44.7 (it does not control the final heading) - square up HERE,
            # in the open, where the pivot's slide does not matter (the reverse steers it out)
            print("  at the top facing %.1f - square up to 90 here" % q[2])
            n.turn_to(m.HOME_FACE)
            m.settle_after_turn(n, "square up at the top")
            q = n.ap
        stop = (hx, hy + REV_STOP_MM)
        hq = (math.cos(math.radians(q[2])), math.sin(math.radians(q[2])))
        behind = (stop[0] - q[0]) * hq[0] + (stop[1] - q[1]) * hq[1]
        if behind >= 0.0 or abs(m.wrap(q[2] - m.HOME_FACE)) > 25.0:
            print(json.dumps({"ok": False, "why": "the reverse target is not straight behind (along %+.0f mm, hdg %.1f) - NOT reversing" % (behind, q[2])}))
            return 1
        r2 = m.drive_path(n, [(q[0], q[1]), stop], stop, m.LEG_SCORE_MIN, False, reverse=True)
        m.finish_home(n, obs or [])
        q = n.ap
        d1 = math.hypot(q[0] - hx, q[1] - hy)
        print(json.dumps({"ok": d1 <= 130.0, "detail": "re-homed (forward %s, back %s): now (%.0f, %.0f) hdg %.1f, %.0f mm from HOME"
                          % (r1, r2, q[0], q[1], q[2], d1)}))
        return 0
    finally:
        try:
            n.stop()
        except Exception:
            pass
        try:
            n.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    sys.exit(main())
