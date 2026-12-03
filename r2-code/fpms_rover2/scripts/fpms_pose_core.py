"""Rover 2 pose - ANY ROOM: the estimator core, no ROS (the node and the offline
replay both run THIS code). Port of Rover 1's PoseCore (ANY-ROOM-M3-20261025,
proven on the carpet: HOME 18 mm after M3).

Starts at HOME, carries the pose on /odom (heading = its gyro-integrated yaw,
travel = its wheel distance), and corrects POSITION against a map of the room
it LEARNS ITSELF standing on HOME at boot and on every reset. No stored room,
no landmarks, no assumed furniture.
"""
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lidar_localizer import ScanMatcher   # noqa: E402

HOME = (842.5, 157.5, 90.0)          # the stack's HOME (arena mm, heading deg)
# Rover 2's body around the scanner (rover2-body-geometry): front 200, back 120,
# left/right 130 mm. Returns inside it (+margin) are the rover itself.
BODY = (-120.0 - 40.0, 200.0 + 40.0, -130.0 - 40.0, 130.0 + 40.0)   # x0, x1, y0, y1
RANGE_MAX_M = 8.0
ACCUMULATE = 3
YAW_STEP_MAX_DEG = 20.0      # one /odom message turning more = an odometry reset, not a turn
TURNING_DPS = 3.0            # odometry yaw rate above this = turning
ODOM_STEP_MAX_MM = 200.0     # one /odom message moving more = a glitch/reset, not motion
PIVOT_TRAVEL_FACTOR = 0.0    # travel counted while turning faster than PIVOT_DPS (measured below)
PIVOT_DPS = 15.0
# A PIVOT BY ITS SHAPE, not its speed (2026-10-26): the refill's 90 deg turns run at
# 8-11 deg/s, under PIVOT_DPS, and /odom invents 1-2.6 mm of travel per degree in a
# turn in place (median of three recordings) - ~170 mm per 90 deg turn, which put the
# pose 250 mm off after one refill. Turning with less than PIVOT_MM_PER_DEG of travel
# per degree (a 344 mm radius) is a pivot: its travel is dropped. M1's gentlest
# curve (1.3 m radius) is ~23 mm/deg and keeps its travel.
PIVOT_MM_PER_DEG = 6.0
PIVOT_WIN_S = 0.5            # judged over this window, not per message: per-message yaw
PIVOT_WIN_DEG = 3.0          # wobble at a stop looked like a pivot (stress: 9 -> 125 mm)
MAX_JUMP_MM = 300.0
FIX_EVERY_S = 0.5
BLEND = 0.35
BLEND_STILL = 0.15       # 2026-10-30: was 0.05; the still lock freezes the pose after 12 s, so it must converge before that
STILL_S = 0.5
# THE HOME MARK (2026-10-26 18:55: Reset Pose was pressed with the rover 54 mm forward and
# 2.4 deg off the mark after a refill - the room was learned THERE and the next M1 planned
# from it and stopped 60 mm from the box; operator: "make sure that never happens, fix its
# home"). With a saved view FROM the mark, a reset / boot only learns the room when the rover
# is ON the mark; otherwise it REFUSES and says how far off it is (never moves the pose
# itself - see feedback-reset-means-home). "sethome" saves a new mark (a new room).
# THE STILL LOCK (2026-10-30 operator: "pose always stays still", "as many people in the room"). The
# wide search moved the pose 286 and 298 mm with the rover parked (15:51, 16:19). Still this long
# (no wheel travel, no gyro) = the pose is what it was: scans may not move it, and a view full of
# people cannot make it "lost". Any real motion, being picked up included, unlocks it at once.
LOCK_AFTER_S = 12.0
HOME_TOL_MM = 35.0
HOME_TOL_DEG = 2.0
HOME_REF_SCORE = 0.6
HOME_GUIDE_MM = 20.0     # 2026-11-21 "Rover guides me": a start must be this close to the saved HOME mark
HOME_GUIDE_DEG = 1.5


def home_guide(fx, fy, fd, new_room):
    """How to nudge the rover onto the HOME mark. fx/fy/fd = where it sits vs the mark: + = forward / left / turned left
    (checked 2026-11-21 against where the maple appeared on two placements: 67 mm further forward -> maple 80 mm closer;
    21 mm + 4 deg more left -> maple 52 mm further right, measured 54)."""
    if new_room:
        return {"on_mark": None, "nudge": ""}
    ok = math.hypot(fx, fy) <= HOME_GUIDE_MM and abs(fd) <= HOME_GUIDE_DEG
    parts = []
    if abs(fd) >= 1.0:
        parts.append("turn its nose %.0f\u00b0 %s" % (abs(fd), "RIGHT" if fd > 0 else "LEFT"))
    if abs(fx) >= 10.0:
        parts.append("%s %.1f cm" % ("pull it BACK" if fx > 0 else "push it FORWARD", abs(fx) / 10.0))
    if abs(fy) >= 10.0:
        parts.append("slide it %.1f cm %s" % (abs(fy) / 10.0, "RIGHT" if fy > 0 else "LEFT"))
    return {"on_mark": bool(ok), "nudge": "" if ok else ", ".join(parts) + " - then press Reset Pose again"}
# TURN CLOSURE (2026-10-26 live turning test): /odom yaw under-reads turns by 0.94-1.83x
# (21 turns tonight, median 1.26) - a -90 deg turn came out -72.7 and the narrow map
# search (+-6 deg) could not see the rest. When the rover comes to rest after turning,
# the scan from BEFORE the turn is matched to the scan NOW: that is the true rotation
# (and translation), with no map at all - any room. The heading is set from it.
TC_MIN_DEG = 5.0           # gyro says it turned at least this since the last still scan
TC_MAX_MM = 320.0          # ...and moved less than this (a turn, not a drive)
TC_SCORE = 0.6
GSCALE_MIN, GSCALE_MAX = 0.9, 1.6   # the gyro's turn-in-place under-read, LEARNED from turn
GSCALE_KEEP = 7                     # closures (median of the last 7); used only while pivoting
GSCALE_SEED = 1.2                   # before the first closure: tonight's turns were 1.22-1.26
MIN_SCORE = 0.45
FIX_STALE_S = 3.0
PIVOT_QUIET_S = 0.8
PIVOT_CATCHUP_S = 3.0
YAW_HALF_DEG = 6.0     # was 3: the 17:22 M1 heading was 5.8 deg off and the check sat at the 3 deg edge
ADAPT_N = 10
MIN_PTS = 60
SEED_SCANS = 20
SEED_RESET_MM = 6.0        # 2026-11-26: a learn in progress starts over only if the rover moved more than this...
SEED_RESET_DEG = 2.5       # ...or turned more than this; a sub-mm jitter just pauses it, never discards the progress
KF_MOVE_MM = 250.0
KF_TURN_DEG = 30.0
KF_SCORE = 0.6
HEADING_PULL = 0.35      # 2026-10-26 17:22, M1: the gyro (/odom yaw) under-read the 27 deg turn by
                         # ~6 deg (live 110.6, scan 116.4) and the pose never fixed HEADING - the
                         # follower held a line 6 deg off and reached the box 66 mm early, three
                         # runs running. A confident fix now also pulls the heading this fraction
                         # of the way to the scan's (2 Hz: a 6 deg error closes in ~2 s).
KF_NOVEL = 0.5
GRID_MM = (-6000.0, -6000.0, 8000.0, 9000.0)
# MOVING THINGS ARE NOT ROOM (stress test 2026-10-26: 6 walking people + 1 m range
# put the pose 700 mm off - worse than wheels alone - because keyframes stamped
# their legs into the map and later scans locked onto the moving "walls"). A
# keyframe point is added only if a scan >= STATIC_DT_S older saw something within
# STATIC_MM of the same arena spot.
STATIC_DT_S = 0.3
STATIC_MM = 25.0
# BOUNDED HARM: the core keeps a wheels+gyro-only track (dr). A fix may not put
# the pose further from it than wheel drift can explain: DR_BOUND_MM + DR_BOUND_FRAC
# x distance driven since the reset (wheels+gyro alone measured 350 mm over ~5 m).
DR_BOUND_MM = 100.0
DR_BOUND_FRAC = 0.08          # 0.12 before pivots were caught by shape (wheels now ~5 % drift)
# RELOCALISE (2026-10-26): when the wheels+gyro track ITSELF is corrupted, the bound
# above refuses every correct fix and locks the error in (256 refusals in a row
# after one refill). Standing still with RELOC_AFTER refused fixes in a row: a WIDE
# search (+-RELOC_XY_MM, +-RELOC_DEG) around the pose; a match scoring >= RELOC_SCORE
# found TWICE in a row within RELOC_AGREE_MM re-anchors the pose AND the track.
RELOC_AFTER = 6
RELOC_XY_MM = 400.0
RELOC_DEG = 20.0
RELOC_SCORE = 0.8
RELOC_AGREE_MM = 30.0


# 2026-12-02 roadmap step 2 (operator: "At boot, every time, it doesnt 'Calibrate new environment' ... it works on every
# map, on every boot, FROM ANY position"). The live map is saved (ROOM_MAP_PATH, by fpms_pose.py) and at BOOT the first
# still view is placed in it by a global search (whole area the rover has used + PLACE_PAD_MM, every heading). Accepted
# only when it fits well AND nothing else fits nearly as well (the matcher's margin vs its best distinct rival):
# measured 2026-12-02 on R2 - a map from the same room now: 2 mm / 0.1 deg, score 0.997, margin 0.34; the 11-30 HOME
# view (another room): wrong by 772 mm at score 0.57, margin 0.02. No acceptance = this spot is the frame origin (HOME),
# exactly as before. Reset Pose (operator) still means HOME - only the boot placement is measured.
ROOM_MAP_PATH = os.path.expanduser("~/.fpms_room_map.npz")
PLACE_MIN_SCORE = 0.75
PLACE_MIN_MARGIN = 0.15
PLACE_PAD_MM = 1500.0            # search this far beyond where the rover has been
PLACE_MAX_HALF_MM = 2000.0       # ...but never more than a 4 x 4 m box (~5 s on the RK3588)
ROOM_MAP_PREV = os.path.expanduser("~/.fpms_room_map.prev.npz")   # the map before the last frame change (one bad boot
                                                                  # - e.g. a crowd round the LiDAR - must not lose the arena)
LAST_POSE_PATH = os.path.expanduser("~/.fpms_last_pose.json")    # where it was parked (frame of ROOM_MAP_PATH)
PLACE_QUICK_SCORE = 0.85         # still on its last parked spot (+-190 mm / +-21 deg): accepted without the wide search.
                                 # Wrong-room locks seen on R2 score 0.66-0.73, so 0.85 is clear of them.


def wide_search(m, pts, cx, cy, half, xy_step=50.0, yaw_step=4.0, threads=4):
    """= m._search(pts, cx, cy, 180, half, xy_step, 180, yaw_step, want_margin=True), the SAME grid and the same
    tie-break, with the per-heading scoring spread over threads (numpy releases the GIL): 2.4 s -> ~1.5 s on R2."""
    from concurrent.futures import ThreadPoolExecutor
    xs = np.arange(cx - half, cx + half + 1e-6, xy_step)
    ys = np.arange(cy - half, cy + half + 1e-6, xy_step)
    yaws = np.arange(0.0, 360.0 + 1e-6, yaw_step)
    gx, gy = np.meshgrid(xs, ys)
    gx = gx.ravel()[:, None]
    gy = gy.ravel()[:, None]
    px, py = pts[:, 0], pts[:, 1]

    def one(yaw):
        r = math.radians(yaw)
        c, s_ = math.cos(r), math.sin(r)
        X = gx + (c * px - s_ * py)[None, :]
        Y = gy + (s_ * px + c * py)[None, :]
        return m._lookup(X.ravel(), Y.ravel()).reshape(X.shape).mean(axis=1)

    with ThreadPoolExecutor(threads) as ex:
        grids = list(ex.map(one, yaws))
    best = (cx, cy, 180.0, -1.0)
    for yaw, sc in zip(yaws, grids):
        j = int(sc.argmax())
        if sc[j] > best[3]:
            best = (float(gx[j, 0]), float(gy[j, 0]), float(yaw), float(sc[j]))
    m._runner_up(grids, yaws, gx.ravel(), gy.ravel(), best)
    return best


def load_last_pose(path=LAST_POSE_PATH):
    try:
        import json
        d = json.load(open(path))
        return float(d["x"]), float(d["y"]), float(d["h"])
    except Exception:                    # noqa: BLE001
        return None


def save_last_pose(pose, path=LAST_POSE_PATH):
    import json
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump({"x": round(pose[0], 1), "y": round(pose[1], 1), "h": round(pose[2], 2), "t": time.time()}, f)
    os.replace(tmp, path)


def load_room_map(path=ROOM_MAP_PATH):
    """{'pts': Nx2 arena mm, 'visit': (x0, y0, x1, y1), 'saved_at': epoch} or None."""
    try:
        z = np.load(path)
        pts = np.asarray(z["pts"], dtype=np.float64).reshape(-1, 2)
        if len(pts) < 200:
            return None
        return {"pts": pts, "visit": tuple(float(v) for v in z["visit"]), "saved_at": float(z["saved_at"])}
    except Exception:                    # noqa: BLE001 - no / old / corrupt file = no saved room
        return None


def save_room_map(pts, visit, path=ROOM_MAP_PATH):
    tmp = path + ".tmp.npz"
    np.savez(tmp, pts=np.asarray(pts, dtype=np.float32), visit=np.asarray(visit, dtype=np.float64),
             saved_at=np.float64(time.time()))
    os.replace(tmp, path)


def norm(a):
    return (a + 180.0) % 360.0 - 180.0


class OnlineMap(ScanMatcher):
    """ScanMatcher whose likelihood field lives on a FIXED grid, so points can be
    stamped in incrementally (max-stamped Gaussian)."""

    def __init__(self, x0, y0, x1, y1, **kw):
        super().__init__(ref_pts=None, **kw)
        self.ox, self.oy = float(x0), float(y0)
        nx = int(math.ceil((x1 - x0) / self.res)) + 1
        ny = int(math.ceil((y1 - y0) / self.res)) + 1
        self.field = np.zeros((ny, nx), dtype=np.float32)
        self.rad = int(math.ceil(3.0 * self.sigma_mm / self.res))
        ax = np.arange(-self.rad, self.rad + 1) * self.res
        kx, ky = np.meshgrid(ax, ax)
        self.kernel = np.exp(-(kx * kx + ky * ky) / (2.0 * self.sigma_mm ** 2)).astype(np.float32)
        self.n_pts = 0
        self.pts_list = []               # 2026-12-02: the stamped points themselves, so the map can be saved

    def points(self):
        return np.vstack(self.pts_list) if self.pts_list else np.zeros((0, 2))

    def add_points(self, pts, novel_below=None):
        pts = np.asarray(pts, dtype=np.float64).reshape(-1, 2)
        if len(pts) == 0:
            return 0
        key = np.round(pts / self.res).astype(np.int64)
        _, keep = np.unique(key, axis=0, return_index=True)
        pts = pts[np.sort(keep)]
        if novel_below is not None and self.ready:
            pts = pts[self._lookup(pts[:, 0], pts[:, 1]) < novel_below]
        ny, nx = self.field.shape
        rad, kern = self.rad, self.kernel
        cix = np.round((pts[:, 0] - self.ox) / self.res).astype(int)
        ciy = np.round((pts[:, 1] - self.oy) / self.res).astype(int)
        n = 0
        for cx, cy in zip(cix, ciy):
            x0, x1 = cx - rad, cx + rad + 1
            y0, y1 = cy - rad, cy + rad + 1
            x0c, x1c, y0c, y1c = max(0, x0), min(nx, x1), max(0, y0), min(ny, y1)
            if x0c >= x1c or y0c >= y1c:
                continue
            patch = kern[y0c - y0:y0c - y0 + (y1c - y0c), x0c - x0:x0c - x0 + (x1c - x0c)]
            view = self.field[y0c:y1c, x0c:x1c]
            np.maximum(view, patch, out=view)
            n += 1
        if len(pts):
            self.pts_list.append(pts.copy())
        self.n_pts += n
        self.ready = self.n_pts >= 3
        return n

    def locate_narrow(self, scan_xy_body, prior, yaw_half):
        pts = np.asarray(scan_xy_body, dtype=np.float64).reshape(-1, 2)
        if pts.shape[0] < 8 or not self.ready:
            return None
        if pts.shape[0] > self.max_points:
            pts = pts[np.linspace(0, pts.shape[0] - 1, self.max_points).astype(int)]
        best = (prior[0], prior[1], prior[2], -1.0)
        for xy_half, xy_step, yh, ys in ((140.0, 20.0, yaw_half, max(1.0, yaw_half / 4.0)),
                                         (36.0, 6.0, min(2.0, yaw_half), 0.5),
                                         (12.0, 2.0, 0.5, 0.25)):
            best = self._search(pts, best[0], best[1], best[2], xy_half, xy_step, yh, ys)
        return best[0], best[1], best[2] % 360.0, best[3]


def scan_points(ranges, a0, inc):
    """Body-frame scan points (mm), the rover's own body masked out."""
    r = np.asarray(ranges, dtype=np.float64)
    ang = a0 + np.arange(len(r)) * inc
    good = np.isfinite(r) & (r > 0.05) & (r < RANGE_MAX_M)
    r, ang = r[good] * 1000.0, ang[good]
    x, y = r * np.cos(ang), r * np.sin(ang)
    body = (x > BODY[0]) & (x < BODY[1]) & (y > BODY[2]) & (y < BODY[3])
    return np.column_stack((x[~body], y[~body]))


def to_arena(pts, pose):
    h = math.radians(pose[2])
    c, s = math.cos(h), math.sin(h)
    return np.column_stack((pose[0] + c * pts[:, 0] - s * pts[:, 1],
                            pose[1] + s * pts[:, 0] + c * pts[:, 1]))


class PoseCore:
    """Every method takes the time `now` (s) it should use."""

    def __init__(self, now, log=None, home=HOME, home_ref=None):
        self.log = log or (lambda m: None)
        self.home = tuple(home)
        self.set_home_ref(home_ref)
        self.seed_body = None                   # body-frame points the room was last learned from
        self.pose = list(self.home)
        self.odom_prev = None
        self.n_yawjump = self.n_odomjump = self.n_pivot_skip = 0
        self.reset(now, why='boot')

    def set_home_ref(self, pts):
        """The view from the HOME mark (body-frame points), or None = accept any spot."""
        self.home_ref = None if pts is None or len(pts) < 50 else np.asarray(pts, dtype=np.float64)
        self.home_matcher = None if self.home_ref is None else ScanMatcher(ref_pts=self.home_ref)
        self.home_check = None

    def where_vs_home(self, body_pts):
        """(forward_mm, left_mm, deg, score): this view relative to the saved HOME view."""
        m = self.home_matcher
        q = body_pts if len(body_pts) <= m.max_points else body_pts[np.linspace(0, len(body_pts) - 1, m.max_points).astype(int)]
        b = (0.0, 0.0, 0.0, -1.0)
        for xh, xs, yh, ys in ((300.0, 20.0, 20.0, 1.0), (40.0, 5.0, 2.0, 0.25), (10.0, 1.0, 0.5, 0.1)):
            b = m._search(q, b[0], b[1], b[2], xh, xs, yh, ys)
        return b[0], b[1], norm(b[2]), float(b[3])

    def _boot_place(self, body):
        """2026-12-02: where is this still view in the saved room map? (x, y, h) only for a clear, unique fit.
        1) its last parked spot (narrow search, ~0.2 s) - accepted at PLACE_QUICK_SCORE;
        2) else the wide search over the saved map, then the previous map - each needs score AND margin."""
        refs = getattr(self, "room_refs", None) or [getattr(self, "room_ref", None)]
        self.placed_ref = None
        if not any(r is not None for r in refs):
            self.placement = {"ok": False, "how": "no saved room map - this spot is the frame origin (HOME)"}
            return None
        t0 = time.time()
        hint = getattr(self, "boot_hint", None)
        tried = []
        for i, ref in enumerate(refs):
            if ref is None:
                continue
            m = ScanMatcher(ref_pts=ref["pts"])
            pts = body[np.linspace(0, len(body) - 1, m.max_points).astype(int)] if len(body) > m.max_points else body
            age = round((time.time() - ref["saved_at"]) / 60.0, 1)
            name = "saved room map" if i == 0 else "previous room map"
            if i == 0 and hint is not None:
                b = (hint[0], hint[1], hint[2], -1.0)
                for st in ((140.0, 20.0, 16.0, 3.0), (36.0, 6.0, 4.0, 1.0), (12.0, 2.0, 1.0, 0.25)):
                    b = m._search(pts, b[0], b[1], b[2], *st)
                if b[3] >= PLACE_QUICK_SCORE:
                    x, y, h, sc = b[0], b[1], norm(b[2]), b[3]
                    d = math.hypot(x - hint[0], y - hint[1])
                    self.placed_ref = i
                    self.placement = {"ok": True, "x_mm": round(x, 1), "y_mm": round(y, 1), "h_deg": round(h, 1),
                                      "score": round(sc, 3), "margin": None, "quick": True,
                                      "search_s": round(time.time() - t0, 1), "map_age_min": age,
                                      "how": "on its last parked spot (%.0f mm, %.1f deg from it)"
                                             % (d, abs(norm(h - hint[2])))}
                    self.log("BOOT PLACEMENT: ACCEPTED on its last parked spot -> (%.0f, %.0f) h %+.1f, score %.3f, "
                             "%.0f mm / %.1f deg from where it was parked, %.1f s" % (x, y, h, sc, d,
                                                                                     abs(norm(h - hint[2])),
                                                                                     time.time() - t0))
                    return x, y, h
                tried.append("not on its last parked spot (score %.2f)" % b[3])
            x0, y0, x1, y1 = ref["visit"]
            half = min(PLACE_MAX_HALF_MM, max(x1 - x0, y1 - y0) / 2.0 + PLACE_PAD_MM)
            g = wide_search(m, pts, (x0 + x1) / 2.0, (y0 + y1) / 2.0, half)
            margin, runner = m.last_margin, m.last_runner
            for st in ((60.0, 12.0, 8.0, 2.0), (18.0, 3.0, 2.0, 0.5)):
                g = m._search(pts, g[0], g[1], g[2], *st)
            x, y, h, sc = g[0], g[1], norm(g[2]), g[3]
            ok = sc >= PLACE_MIN_SCORE and margin >= PLACE_MIN_MARGIN
            self.log("BOOT PLACEMENT: %s in the %s -> (%.0f, %.0f) h %+.1f, score %.3f, margin %.2f (rival %.3f), "
                     "%.1f s over %.0f mm, map %.0f min old" % ("ACCEPTED" if ok else "REJECTED", name, x, y, h, sc,
                                                               margin, runner, time.time() - t0, 2 * half, age))
            if ok:
                self.placed_ref = i
                self.placement = {"ok": True, "x_mm": round(x, 1), "y_mm": round(y, 1), "h_deg": round(h, 1),
                                  "score": round(sc, 3), "margin": round(margin, 3), "runner_up": round(runner, 3),
                                  "search_s": round(time.time() - t0, 1), "box_mm": round(2 * half),
                                  "map_age_min": age, "how": "placed in the %s" % name}
                return x, y, h
            tried.append("%s: score %.2f, margin %.2f" % (name, sc, margin))
        self.placement = {"ok": False, "search_s": round(time.time() - t0, 1),
                          "how": "no clear place (%s) - this spot is the frame origin (HOME)" % "; ".join(tried)}
        return None

    def reset(self, now, why='operator reset'):
        self.reset_why = why                    # 2026-12-02: only a 'boot' reset is placed in the saved room map
        self.placed_ref = None
        if why != 'boot':
            self.placement = {"ok": None, "how": "%s: this spot is HOME" % why}
        self.pose = list(self.home)
        self.dr = list(self.home)               # wheels + gyro only, never corrected
        self.driven = 0.0
        self.hist = []                          # (t, arena points) of recent scans
        self.map = None
        self.seeding = []
        self.buf = []
        self.recent = []
        self.kf_pose = None
        self.n_fix = self.n_rej = self.n_kf = self.n_reloc = 0
        self.refused_run = 0
        self.reloc_cand = None
        self.last_score = None
        self.last_ok_t = -1e9
        self.last_fix_t = -1e9
        self.last_motion_t = -1e9
        self.last_turn_t = -1e9
        self.last_pivot_t = -1e9
        self.last_spin_t = -1e9
        self.still_ref = None                   # (pose, body scan pts, odom yaw, odom xy) at the last still scan
        self.n_tc = 0
        self.gscale_samples = getattr(self, "gscale_samples", [])   # survives a reset: it is the chassis, not the room
        self.gscale = getattr(self, "gscale", GSCALE_SEED)
        self.map_info = 'learning from HOME - keep the rover still'
        self.home_check = None                  # 2026-11-21: a start gate must never read the PREVIOUS reset's check
        self.fix_info = {'ok': None, 'why': '%s: on HOME - learning the room, keep still' % why}

    # -- odometry: heading = odom yaw, travel = odom distance -------------------
    def on_odom(self, now, x_mm, y_mm, yaw_deg):
        if self.odom_prev is None:
            self.odom_prev = (x_mm, y_mm, yaw_deg, now)
            return
        px, py, pyaw, pt = self.odom_prev
        self.odom_prev = (x_mm, y_mm, yaw_deg, now)
        self.odom_now = (x_mm, y_mm, yaw_deg)
        dyaw = norm(yaw_deg - pyaw)
        dx, dy = x_mm - px, y_mm - py
        step = math.hypot(dx, dy)
        if abs(dyaw) > YAW_STEP_MAX_DEG or step > ODOM_STEP_MAX_MM:
            self.n_yawjump += abs(dyaw) > YAW_STEP_MAX_DEG
            self.n_odomjump += step > ODOM_STEP_MAX_MM
            self.log('odometry stepped %+.1f deg / %.0f mm in one message - an odometry reset, '
                     'not motion' % (dyaw, step))
            return
        dt = max(1e-3, now - pt)
        rate = abs(dyaw) / dt
        # 2026-10-30: and above the noise: two messages a few ms apart made 0.04 deg of noise read as
        # 8 deg/s of turning, which kept breaking the still lock on the real rover
        if rate > TURNING_DPS and abs(dyaw) > 0.05:
            self.last_turn_t = now
        # travel along the odometry's own heading at the time (signed)
        mid = math.radians(pyaw + dyaw / 2.0)
        ds = dx * math.cos(mid) + dy * math.sin(mid)
        self.turn_win = [w for w in getattr(self, 'turn_win', []) if now - w[0] <= PIVOT_WIN_S] + [(now, dyaw, abs(ds))]
        w_yaw = abs(sum(w[1] for w in self.turn_win))
        w_ds = sum(w[2] for w in self.turn_win)
        slow_pivot = w_yaw >= PIVOT_WIN_DEG and w_ds < PIVOT_MM_PER_DEG * w_yaw
        # 2026-10-26 15:37, M1's way back: the PER-MESSAGE rate (0.8 deg in one 50 ms
        # /odom step = 16 deg/s) fired 2-4x a second during an ordinary steered
        # reverse; each firing dropped that step's travel AND silenced the scan for
        # PIVOT_QUIET_S, so the whole reverse ran on odometry, the live pose fell
        # 40-64 mm behind the rover and it reversed into the obstacle. Both are now
        # judged over the PIVOT_WIN_S window: travel is dropped only for a turn in
        # place by its SHAPE, and the scan is silenced only for a FAST spin.
        span = max(0.5 * PIVOT_WIN_S, now - self.turn_win[0][0])
        # The gyro under-reads ALL rotation, not only turns in place: the 18:50 M1 drive read
        # -12.3 deg where the scans measured -15.3 (1.24 - the same as every pivot closure,
        # 1.24-1.36). Scaled only while pivoting, the pose under-read the M1 curve, so the
        # follower bent ~8 deg too far (operator 2026-10-26: "it overturned on the curve").
        # The POSE only: dr stays raw wheels+gyro, by design.
        dyaw_pose = dyaw * self.gscale
        if now - self.last_motion_t > LOCK_AFTER_S and abs(ds) <= 0.3 and abs(dyaw) <= 0.05:
            return                              # locked: sensor noise does not creep the pose
        if slow_pivot:
            self.last_pivot_t = now
            ds *= PIVOT_TRAVEL_FACTOR
        if w_yaw / span > PIVOT_DPS:
            self.last_spin_t = now
        h = math.radians(self.pose[2] + dyaw_pose / 2.0)
        self.pose[0] += ds * math.cos(h)
        self.pose[1] += ds * math.sin(h)
        self.pose[2] = norm(self.pose[2] + dyaw_pose)
        # 2026-10-30: dr uses the scaled gyro too. Raw, its heading lagged ~20 % of every turn, and
        # after a 90 deg turn + 800 mm the bound below refused correct scan fixes.
        hd = math.radians(self.dr[2] + dyaw_pose / 2.0)
        self.dr[0] += ds * math.cos(hd)
        self.dr[1] += ds * math.sin(hd)
        self.dr[2] = norm(self.dr[2] + dyaw_pose)
        self.driven += abs(ds)
        if abs(ds) > 0.3 or abs(dyaw) > 0.05:
            self.last_motion_t = now

    # -- the scan -------------------------------------------------------------
    def on_scan(self, now, pts):
        still = (now - self.last_motion_t) > STILL_S and (now - self.last_turn_t) > STILL_S
        if self.map is None:
            if not still:
                # 2026-11-26 operator: a sub-mm tick must NOT discard a good partial learn - only a REAL move does
                if self.seeding:
                    ref = getattr(self, '_seed_ref', None)
                    moved = math.hypot(self.pose[0] - ref[0], self.pose[1] - ref[1]) if ref else 1e9
                    turned = abs(norm(self.pose[2] - ref[2])) if ref else 1e9
                    if moved > SEED_RESET_MM or turned > SEED_RESET_DEG:
                        self.log('moved %.1f mm / %.1f deg while learning the room - starting again' % (moved, turned))
                        self.seeding = []
                        self._seed_ref = None
                self.fix_info = {'ok': None, 'why': 'learning the room from HOME - keep the rover STILL'}
                return None
            if not self.seeding:
                self._seed_ref = list(self.pose)
            if len(pts) >= MIN_PTS // 3:
                self.seeding.append(pts)
            self.map_info = 'learning from HOME (%d/%d scans) - keep still' % (len(self.seeding), SEED_SCANS)
            if len(self.seeding) >= SEED_SCANS:
                body = np.vstack(self.seeding)
                self.home_check_t = now                   # 2026-11-21: stale once the WHEELS drive after this
                self.home_check_driven = self.driven     # (gyro noise moves last_motion_t while standing still)
                lms = getattr(self, "home_lms", None)
                if lms:
                    # 2026-11-21: placement from M1, M3 and Rover 1 ONLY - never the obstacles, M2 or the backdrop
                    import home_landmarks as HL
                    try:
                        r = HL.where(lms, body)
                    except Exception as e:                   # noqa: BLE001
                        r = None
                        self.log("HOME landmarks: check failed (%s)" % e)
                    if r is None:
                        self.home_check = {"forward_mm": None, "left_mm": None, "deg": None, "score": 0.0,
                                           "new_room": False, "on_mark": None, "lm_fail": True,
                                           "nudge": "I can't see two of M1, M3 and Rover 1 clearly - clear the view "
                                                    "(people, bags) and press Reset Pose again"}
                        self.log("HOME landmarks: NOT checked - M1 / M3 / Rover 1 not seen clearly enough")
                    else:
                        fx, fy, fd, info = r
                        self.home_check = {"forward_mm": round(fx), "left_mm": round(fy), "deg": round(fd, 1),
                                           "score": 1.0, "new_room": False, "landmarks": info["used"],
                                           "dropped": info["dropped"]}
                        self.home_check.update(home_guide(fx, fy, fd, False))
                        if info["dropped"]:
                            self.home_check["nudge"] = ((self.home_check["nudge"] + " ") if self.home_check["nudge"] else "") + \
                                "(%s not used - hidden or moved; less exact)" % ", ".join(
                                    "Rover 1" if n == "R1" else n for n in info["dropped"])
                        self.log("HOME landmarks (%s): %.0f mm forward, %.0f mm left, %+.1f deg of the mark%s"
                                 % ("+".join(info["used"]), fx, fy, fd,
                                    (" - %s dropped" % ",".join(info["dropped"])) if info["dropped"] else ""))
                elif self.home_matcher is not None:
                    fx, fy, fd, sc = self.where_vs_home(body)
                    self.home_check = {"forward_mm": round(fx), "left_mm": round(fy), "deg": round(fd, 1), "score": round(sc, 2)}
                    off = math.hypot(fx, fy) > HOME_TOL_MM or abs(fd) > HOME_TOL_DEG
                    # 2026-10-29 operator: "IT CANT WORK IN DIFFERENT ROOMS ... KEEPS SHOWING THE SAME
                    # ERROR". This used to REFUSE to learn (4.2 deg off the old room's mark -> M1
                    # "not fixed at HOME"). It never refuses now: the room is learned HERE and this
                    # spot is HOME. Another room (view does not match) saves its own mark; an offset
                    # from the mark in the same room is only reported (never snapped - reset = HOME).
                    self.home_check["new_room"] = sc < HOME_REF_SCORE
                    self.home_check.update(home_guide(fx, fy, fd, sc < HOME_REF_SCORE))
                    if sc < HOME_REF_SCORE:
                        self.log("new room (score %.2f vs the saved HOME mark) - learning it here, this spot is HOME" % sc)
                    elif off:
                        self.log("learning the room HERE: %.0f mm %s, %.0f mm %s, %.1f deg %s of the saved HOME mark "
                                 "(over %.0f mm / %.1f deg) - this spot is HOME now"
                                 % (abs(fx), "forward" if fx > 0 else "back", abs(fy), "left" if fy > 0 else "right",
                                    abs(fd), "left" if fd > 0 else "right", HOME_TOL_MM, HOME_TOL_DEG))
                self.seed_body = body
                # 2026-10-29 audit: reset sets HOME once, but a nudge while learning kept integrating
                # into the pose - the room was learned at HOME + that drift. Reset = HOME: learn AT HOME.
                start = self._boot_place(body) if getattr(self, "reset_why", None) == "boot" else None
                if start is not None and isinstance(self.home_check, dict):
                    self.home_check["new_room"] = False   # placed: never save this (non-HOME) view as the HOME mark
                self.pose = list(start or self.home); self.dr = list(self.pose)
                here = tuple(self.pose)
                m = OnlineMap(*GRID_MM)
                n = m.add_points(np.vstack([to_arena(p, here) for p in self.seeding]))
                self.seeding = []
                if n < 30:
                    self.map_info = 'HOME sees almost nothing (%d points) - odometry only, retrying' % n
                    self.log(self.map_info)
                    return None
                self.map = m
                self.kf_pose = here
                self.last_ok_t = now
                where_ = "here, placed in the saved room map" if start else "at HOME"
                self.map_info = 'learned %s %s: %d points' % (where_, time.strftime('%H:%M:%S'), n)
                self.fix_info = {'ok': True, 'why': 'room learned %s (%d points)' % (where_, n)}
                self.log('ROOM LEARNED %s: %d map points%s' % (where_, n, "" if (self.home_check is None or self.home_check.get("forward_mm") is None) else
                         " (on the HOME mark: %+.0f mm fwd, %+.0f mm left, %+.1f deg)"
                         % (self.home_check["forward_mm"], self.home_check["left_mm"], self.home_check["deg"])))
            return None
        locked = self.locked(now)
        if locked and getattr(self, 'odom_now', None) is not None:
            # keep the turn-closure reference fresh, or the first turn after a long park never closes
            ox_, oy_, oyaw_ = self.odom_now
            self.still_ref = (list(self.pose), np.asarray(pts, dtype=np.float64), oyaw_, (ox_, oy_))
        elif still and getattr(self, 'odom_now', None) is not None:
            self._turn_closure(now, pts)
        if now - self.last_spin_t < PIVOT_QUIET_S:
            self.buf = []
            self.n_pivot_skip += 1
            self.fix_info = {'ok': None, 'why': 'spinning fast - odometry only, no scan fix'}
            return None
        self.buf.append(pts)
        if len(self.buf) > ACCUMULATE:
            self.buf.pop(0)
        self.hist = [h for h in self.hist if now - h[0] < 2.0] + [(now, to_arena(pts, self.pose))]
        if now - self.last_fix_t < FIX_EVERY_S:
            return None
        self.last_fix_t = now
        stack = np.vstack(self.buf)
        if locked:
            # the score is still measured (a start uses it to notice a different room); it moves nothing
            self.last_ok_t = now
            self.refused_run = 0
            self.reloc_cand = None
            if len(stack) >= MIN_PTS:
                res = self.map.locate_narrow(stack, tuple(self.pose), YAW_HALF_DEG)
                if res is not None:
                    self.last_score = float(res[3])
            self.fix_info = {'ok': True, 'why': 'parked - pose locked'}
            return self.last_score
        if len(stack) < MIN_PTS:
            self.fix_info = {'ok': False, 'why': 'only %d scan points - odometry only' % len(stack)}
            return None
        prior = tuple(self.pose)
        res = self.map.locate_narrow(stack, prior, YAW_HALF_DEG)
        if res is None:
            return None
        tx, ty, th, score = res[0], res[1], norm(res[2]), float(res[3])
        self.last_score = score
        self.last_match = (tx, ty, th)
        if score >= KF_SCORE:
            # what the scan thinks of the gyro heading (logged as heading_check_deg)
            self.hdiff = (getattr(self, 'hdiff', []) + [(now, norm(th - prior[2]))])[-200:]
        jump = math.hypot(tx - prior[0], ty - prior[1])
        off_dr = math.hypot(tx - self.dr[0], ty - self.dr[1])
        dr_bound = DR_BOUND_MM + DR_BOUND_FRAC * self.driven
        ok = score >= MIN_SCORE and jump <= MAX_JUMP_MM and off_dr <= dr_bound
        self.recent = (self.recent + [1.0 if ok else 0.0])[-ADAPT_N:]
        if not ok:
            self.n_rej += 1
            self.refused_run += 1
            if still and self.refused_run >= RELOC_AFTER:
                self._relocalise(now, stack)
            self.fix_info = {'ok': False, 'score': round(score, 3),
                             'why': ('score %.3f below %.2f' % (score, MIN_SCORE)) if score < MIN_SCORE
                             else ('rejected a %.0f mm jump' % jump) if jump > MAX_JUMP_MM
                             else 'refused: %.0f mm from wheels+gyro (bound %.0f)' % (off_dr, dr_bound)}
            return score
        catching_up = (now - self.last_spin_t) < PIVOT_QUIET_S + PIVOT_CATCHUP_S
        b = BLEND if (catching_up or not still) else BLEND_STILL
        trust = sum(self.recent) / len(self.recent) if len(self.recent) >= 4 else 1.0
        b *= trust * trust
        self.pose[0] += b * (tx - prior[0])
        self.pose[1] += b * (ty - prior[1])
        if score >= KF_SCORE:
            self.pose[2] = norm(self.pose[2] + HEADING_PULL * norm(th - prior[2]))
        self.n_fix += 1
        self.refused_run = 0
        self.reloc_cand = None
        self.last_ok_t = now
        self.fix_info = {'ok': True, 'score': round(score, 3), 'moved_mm': round(jump, 1), 'pull': round(b, 3)}
        if score >= KF_SCORE and self.kf_pose is not None:
            moved = math.hypot(tx - self.kf_pose[0], ty - self.kf_pose[1])
            turned = abs(norm(th - self.kf_pose[2]))
            if moved >= KF_MOVE_MM or turned >= KF_TURN_DEG:
                static = self._static(now, to_arena(pts, (tx, ty, th)))
                if len(static):
                    self.map.add_points(static, novel_below=KF_NOVEL)
                self.kf_pose = (tx, ty, th)
                self.n_kf += 1
        return score

    def _turn_closure(self, now, pts):
        """At rest: if the gyro says it turned >= TC_MIN_DEG since the last still scan
        (and it moved < TC_MAX_MM), match that scan to this one - the TRUE rotation and
        translation, no map needed - and set the pose from it."""
        ox, oy, oyaw = self.odom_now
        ref = self.still_ref
        pts = np.asarray(pts, dtype=np.float64)
        if ref is None or len(ref[1]) < 30:
            self.still_ref = (list(self.pose), pts, oyaw, (ox, oy)); return
        rpose, rpts, ryaw, (rx, ry) = ref
        gdh = norm(oyaw - ryaw); moved = math.hypot(ox - rx, oy - ry)
        if moved > TC_MAX_MM or abs(gdh) < TC_MIN_DEG:
            if moved > TC_MAX_MM or abs(gdh) < 1.0:
                self.still_ref = (list(self.pose), pts, oyaw, (ox, oy))      # fresh reference
            return
        m = ScanMatcher(ref_pts=rpts)
        q = pts if len(pts) <= m.max_points else pts[np.linspace(0, len(pts) - 1, m.max_points).astype(int)]
        half = max(10.0, 0.4 * abs(gdh))
        best = (0.0, 0.0, gdh, -1.0)
        for xh, xs, yh, ys in ((150.0, 20.0, half, 1.0), (30.0, 5.0, 2.0, 0.25), (8.0, 1.0, 0.5, 0.1)):
            best = m._search(q, best[0], best[1], best[2], xh, xs, yh, ys)
        if best[3] >= TC_SCORE:
            tdh = norm(best[2]); h0 = math.radians(rpose[2])
            x = rpose[0] + math.cos(h0) * best[0] - math.sin(h0) * best[1]
            y = rpose[1] + math.sin(h0) * best[0] + math.cos(h0) * best[1]
            before = list(self.pose)
            self.pose = [x, y, norm(rpose[2] + tdh)]
            self.n_tc += 1
            if abs(gdh) >= 12.0 and tdh * gdh > 0:
                self.gscale_samples = (self.gscale_samples + [tdh / gdh])[-GSCALE_KEEP:]
                srt = sorted(self.gscale_samples)
                self.gscale = min(GSCALE_MAX, max(GSCALE_MIN, srt[len(srt) // 2]))
            self.last_tc = {"gyro_deg": round(gdh, 1), "true_deg": round(tdh, 1), "score": round(best[3], 2),
                            "moved_pose_mm": round(math.hypot(x - before[0], y - before[1]), 1),
                            "heading_fix_deg": round(norm(self.pose[2] - before[2]), 1)}
            self.log('TURN CLOSED: gyro %+.1f, scans %+.1f deg (score %.2f) - heading %+.1f, pose moved %.0f mm'
                     % (gdh, tdh, best[3], self.last_tc["heading_fix_deg"], self.last_tc["moved_pose_mm"]))
        self.still_ref = (list(self.pose), pts, oyaw, (ox, oy))

    def _relocalise(self, now, stack):
        pts = np.asarray(stack, dtype=np.float64)
        if len(pts) > self.map.max_points:
            pts = pts[np.linspace(0, len(pts) - 1, self.map.max_points).astype(int)]
        b = (self.pose[0], self.pose[1], self.pose[2], -1.0)
        for xh, xs, yh, ys in ((RELOC_XY_MM, 25.0, RELOC_DEG, 2.0), (60.0, 8.0, 4.0, 0.5), (16.0, 2.0, 1.0, 0.25)):
            b = self.map._search(pts, b[0], b[1], b[2], xh, xs, yh, ys)
        tx, ty, th, score = b[0], b[1], norm(b[2]), float(b[3])
        if score < RELOC_SCORE:
            self.reloc_cand = None
            self.fix_info = {'ok': False, 'score': round(score, 3),
                             'why': 'lost: wide search found nothing certain (%.2f) - put me on HOME and Reset Pose' % score}
            return
        c = self.reloc_cand
        if c is None or math.hypot(tx - c[0], ty - c[1]) > RELOC_AGREE_MM or abs(norm(th - c[2])) > 2.0:
            self.reloc_cand = (tx, ty, th)
            return
        moved = math.hypot(tx - self.pose[0], ty - self.pose[1])
        self.pose = [tx, ty, th]
        self.dr = [tx, ty, th]
        self.driven = 0.0
        self.refused_run = 0
        self.reloc_cand = None
        self.n_reloc += 1
        self.last_ok_t = now
        self.fix_info = {'ok': True, 'score': round(score, 3), 'why': 'RELOCALISED: moved %.0f mm (wide search, score %.2f)' % (moved, score)}
        self.log('RELOCALISED: wide search agreed twice, pose moved %.0f mm to (%.0f, %.0f) h %.1f, score %.2f'
                 % (moved, tx, ty, th, score))

    def _static(self, now, pts):
        """The points of `pts` that an older scan (>= STATIC_DT_S) also saw."""
        old = [p for t, p in self.hist if now - t >= STATIC_DT_S]
        if not old:
            return pts[:0]
        ref = np.vstack(old)
        key = lambda a: np.floor(a / STATIC_MM).astype(np.int64)
        cells = set(map(tuple, key(ref)))
        k = key(pts)
        keep = np.array([any((cx + dx, cy + dy) in cells for dx in (-1, 0, 1) for dy in (-1, 0, 1))
                         for cx, cy in k], dtype=bool)
        return pts[keep]

    def locked(self, now):
        return (self.map is not None and now - self.last_motion_t > LOCK_AFTER_S
                and now - self.last_turn_t > LOCK_AFTER_S)

    def pose_ok(self, now):
        return (now - self.last_ok_t) < FIX_STALE_S
