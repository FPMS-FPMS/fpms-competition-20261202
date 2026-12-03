"""Pose estimation. Every sensor is used for the one thing it is good at.

WHAT EACH SENSOR IS ACTUALLY WORTH ON THIS ROVER, MEASURED
----------------------------------------------------------
Nothing here is a guess. Each of these was measured on the hardware, and
several of them were measured only after a run failed because the obvious
assumption was wrong.

  LiDAR, ROTATION       0.09 deg on a 1.05 deg bin; holds to 0.14 deg when
                        the turn also translates the body 143mm, and to
                        0.3 deg with 15% of returns dropped.
                        ==> THE heading source.

  LiDAR, POSITION       invented ~800mm of error in this arena. The boundary
                        is floor tape the scanner looks straight over and
                        there is nothing static to fix a position against.
                        ==> NEVER used for absolute position. Rotation only
                            needs the room to keep its silhouette; position
                            needs features, and there are none.

  LiDAR, RANGE TO ONE   excellent. Ranging on a single hard cluster is the
  KNOWN CLUSTER         thing the scanner is genuinely good at: M2 resolved
                        within 9mm off 26 returns from 205mm.
                        ==> per-leg distance check, and landmark position fix.

  IMU, FUSED YAW        under-read by 1.60x AND was sign-inverted.
  IMU, GYRO RATE        under-reads by about 4x (38.7 deg asked, 36.0
                        measured, ~145 observed).
  ODOMETRY THETA        was once frozen at exactly 0.0 across 139 degrees of
                        real turning.
                        ==> NO yaw source survives as a measurement. But a
                            gyro that under-reads by a stable factor still
                            knows WHICH WAY and ROUGHLY HOW FAR, and that is
                            exactly enough to stop a scan match aliasing onto
                            the wrong rotational shift. Used as a GATE, with
                            its scale learned online, never as the answer.

  WHEEL ENCODERS        good to a scale factor that drifts with surface and
                        battery. Measured between 0.75 and 1.35 real mm per
                        wheel mm; run-184 measured 1.13.
                        ==> distance, corrected per leg by the LiDAR check.
                            Forward and reverse get SEPARATE scales - a
                            correction measured on one motion applied
                            open-loop to the other overshot by ~300mm.

  CAMERA                confirms, never overrides. It has a +-30 deg FOV and
                        no range. It is a veto on spraying and a bearing
                        cross-check on a landmark, not a position source.
"""
import math

from . import geometry as G


# ---------------------------------------------------------------------------
# LiDAR rotational scan match
# ---------------------------------------------------------------------------
def _clean(ranges, range_max, min_m=0.17):
    """Ranges -> metres or None. Drops the scanner's own body returns.

    min_m is the self-return filter: anything closer than this is the rover,
    not the world. It is applied HERE and only here, so every guard downstream
    is looking at the same set of returns.
    """
    out = []
    for r in ranges:
        if r is None or not math.isfinite(r) or r <= min_m or r >= range_max:
            out.append(None)
        else:
            out.append(float(r))
    return out


def rotation_between(a, b, angle_increment_rad, max_deg=30.0, range_max=12.0,
                     centre_deg=None, min_overlap=40):
    """Degrees the scanner rotated from scan a to scan b, CCW positive.

    Correlates the two range profiles over integer bin shifts and returns the
    shift with the lowest mean absolute difference, refined to sub-bin by a
    parabolic fit through the winner and its neighbours.

    `centre_deg` narrows the search around a prior - pass the gyro's estimate.
    A large turn can alias onto a wrong shift when the room is nearly
    symmetric, and the prior is what stops it. Without a prior this searches
    the full +-max_deg.

    Returns None when the scans do not overlap enough to be trusted, rather
    than returning a confident wrong number.
    """
    inc_deg = math.degrees(angle_increment_rad)
    if inc_deg <= 0.0:
        return None
    ca = _clean(a, range_max)
    cb = _clean(b, range_max)
    n = min(len(ca), len(cb))
    if n < min_overlap:
        return None

    span = int(round(max_deg / inc_deg))
    if centre_deg is None:
        lo, hi = -span, span
    else:
        c = int(round(centre_deg / inc_deg))
        lo, hi = c - span, c + span

    best_k, best_err, curve = None, None, {}
    for k in range(lo, hi + 1):
        tot, cnt = 0.0, 0
        for i in range(n):
            j = i + k
            if j < 0 or j >= n:
                continue
            x, y = ca[i], cb[j]
            if x is None or y is None:
                continue
            tot += abs(x - y)
            cnt += 1
        if cnt < min_overlap:
            continue
        err = tot / cnt
        curve[k] = err
        if best_err is None or err < best_err:
            best_err, best_k = err, k
    if best_k is None:
        return None

    # sub-bin refinement. The bin is 1.05 deg; this is what buys 0.09.
    e0 = curve.get(best_k - 1)
    e1 = curve[best_k]
    e2 = curve.get(best_k + 1)
    frac = 0.0
    if e0 is not None and e2 is not None:
        den = e0 - 2.0 * e1 + e2
        if abs(den) > 1e-12:
            frac = 0.5 * (e0 - e2) / den
            frac = max(-1.0, min(1.0, frac))
    # scan index increases with angle, so a POSITIVE shift means the world
    # moved +k bins in the scan, which means the SCANNER turned -k bins.
    return -(best_k + frac) * inc_deg


# ---------------------------------------------------------------------------
# Heading: LiDAR primary, gyro as the gate
# ---------------------------------------------------------------------------
GYRO_SCALE_INIT = 1.0
GYRO_SCALE_MIN = 0.15      # the gyro has been seen under-reading 4x
GYRO_SCALE_MAX = 6.0       # the gyro has been measured under-reading by ~4x,
                           # so a learned scale of 4 is the EXPECTED answer, not
                           # an outlier. This bound was 3.0 and silently rejected
                           # every real measurement - the same shape of mistake as
                           # RATE_LEARN_MIN_FRAC pinning the turn rate at a speed
                           # the rover did not have. A bound must be wider than
                           # the thing it is bounding.
GYRO_SCALE_GAIN = 0.25     # EMA weight; one burst cannot swing it
GYRO_GATE_DEG = 12.0       # how far the LiDAR match may disagree with the
                           # scaled gyro before the match is called an alias
GYRO_GATE_MIN_DEG = 6.0    # ...but never gate tighter than this, or noise on
                           # a tiny turn rejects a perfectly good match


class HeadingEstimator:
    """Turn measurement: LiDAR decides, gyro stops it aliasing.

    THE SCALE IS SIGNED, AND THE SIGN IS LEARNED, NOT ASSUMED.
    Run 190 failed here: the scan match said +10.0 and the gyro prior said
    -10.4, so the gate rejected a perfectly good match twice and the turn
    aborted. The magnitudes agreed to 4%. The board's yaw is SIGN-INVERTED
    relative to the arena convention - which is written down two screens up
    in this very file, and was then not applied.

    Hardcoding a minus sign would fix this rover today and break silently the
    next time the IMU is remounted or the driver changes. So: until the scale
    has been calibrated, the gate compares MAGNITUDES only, and the first good
    burst teaches the estimator both the scale AND the sign. After that the
    gate is signed and strict, which is the whole point of having it.
    """

    def __init__(self):
        self.gyro_scale = GYRO_SCALE_INIT
        self.calibrated = False
        self.rejected = 0
        self.accepted = 0

    def gyro_prior_deg(self, gyro_integral_deg):
        """The gyro's opinion, scaled by what it has been shown to be worth."""
        if gyro_integral_deg is None:
            return None
        return gyro_integral_deg * self.gyro_scale

    def measure(self, before, after, angle_increment_rad, range_max,
                gyro_integral_deg=None, max_deg=30.0):
        """(degrees, why) - degrees is None when nothing is trustworthy."""
        prior = self.gyro_prior_deg(gyro_integral_deg)
        got = rotation_between(before, after, angle_increment_rad,
                               max_deg=max_deg, range_max=range_max,
                               centre_deg=prior)
        if got is None:
            return None, "scan match found no overlap"

        if prior is not None:
            gate = max(GYRO_GATE_MIN_DEG, GYRO_GATE_DEG)
            if self.calibrated:
                disagreement = abs(got - prior)
                how = "%+.1f vs %+.1f" % (got, prior)
            else:
                # NOT YET CALIBRATED: compare magnitudes only. The sign is
                # exactly what this first burst is here to establish, so it
                # cannot also be a precondition for accepting it.
                disagreement = abs(abs(got) - abs(prior))
                how = "|%+.1f| vs |%+.1f|" % (got, prior)
            if disagreement > gate:
                # The two witnesses disagree by more than either's error bar.
                # A scan match that has aliased is confidently wrong, which is
                # far worse than no measurement, so refuse it.
                self.rejected += 1
                return None, ("scan match disagrees with the gyro prior "
                              "(%s, %.1f deg apart, gate %.0f) - treating it "
                              "as an alias" % (how, disagreement, gate))
            self._learn(gyro_integral_deg, got)

        self.accepted += 1
        return got, "lidar scan match"

    def _learn(self, raw_gyro_deg, truth_deg):
        """Teach the gyro its scale AND its sign from the LiDAR, bounded.

        The scale is signed. A negative scale is not an error - it is this
        board telling you its z axis points the other way.
        """
        if raw_gyro_deg is None or abs(raw_gyro_deg) < 3.0:
            return                      # too small to learn anything from
        s = truth_deg / raw_gyro_deg
        if not (GYRO_SCALE_MIN <= abs(s) <= GYRO_SCALE_MAX):
            return                      # implausible; the reading was junk
        if not self.calibrated:
            # Take the first good sample WHOLE. Easing into it from +1.0
            # would leave the scale near zero for several bursts when the
            # truth is negative, and a near-zero prior gates nothing.
            self.gyro_scale = s
            self.calibrated = True
            return
        self.gyro_scale = ((1.0 - GYRO_SCALE_GAIN) * self.gyro_scale
                           + GYRO_SCALE_GAIN * s)


# ---------------------------------------------------------------------------
# Distance: wheels, scaled per direction, checked against the LiDAR
# ---------------------------------------------------------------------------
ODO_SCALE_MIN = 0.75
ODO_SCALE_MAX = 1.35
ODO_SCALE_GAIN = 0.5       # one leg may move it half way, not all the way


class OdometryScale:
    """Real mm per wheel mm, learned per direction.

    FORWARD AND REVERSE ARE SEPARATE AND MUST STAY SEPARATE. drive() measures
    itself every leg against the LiDAR and self-corrects; back_out() had no
    such check, so applying the forward-learned scale there was open loop and
    overshot by ~300mm on 2026-09-04. The operator's instruction after that
    was "revert to previous version, and apply fix properly".
    """

    def __init__(self, name):
        self.name = name
        self.scale = 1.0
        self.samples = 0

    def correct(self, asked_mm):
        """Wheel mm to command so the BODY moves asked_mm."""
        if abs(self.scale - 1.0) <= 0.01:
            return asked_mm
        return asked_mm / self.scale

    def learn(self, wheel_mm, lidar_mm):
        """One leg's evidence. Returns True if it was believed."""
        if wheel_mm is None or lidar_mm is None or abs(wheel_mm) < 50.0:
            return False
        s = lidar_mm / wheel_mm
        if not (ODO_SCALE_MIN <= s <= ODO_SCALE_MAX):
            return False
        self.scale = ((1.0 - ODO_SCALE_GAIN) * self.scale
                      + ODO_SCALE_GAIN * s)
        self.samples += 1
        return True


# ---------------------------------------------------------------------------
# Position: dead reckoning, corrected only by a gated landmark fix
# ---------------------------------------------------------------------------
LANDMARK_FIX_MAX_MM = 700.0   # a fix that disagrees with dead reckoning by
                              # more than this was a different object
LANDMARK_FIX_GAIN = 0.6       # trust the landmark more than the wheels, but
                              # not completely - a single bad frame should
                              # not teleport the rover
LANDMARK_BEARING_TOL_DEG = 25.0
TWO_FIX_MAX_JUMP_MM = 400.0   # a two-landmark solution further than this
                              # from dead reckoning means one of the two
                              # sightings was a different object
HEADING_FIX_MAX_DEG = 40.0    # a landmark implying a bigger heading error
                              # than this was a different object


class PoseEstimator:
    """(x, y, heading) in the arena frame.

    Dead reckoning is the spine: it is never wrong in a surprising way, only
    slowly. Landmark fixes are the correction, and every one of them is gated
    on BOTH range and bearing agreeing with where dead reckoning says the
    landmark should be. An ungated fix is how a run ends up 800mm out
    believing itself precise.
    """

    def __init__(self, xy=None, heading_deg=None):
        self.xy = tuple(xy if xy is not None else G.HOME_XY)
        self.heading = (G.HOME_HEADING_DEG if heading_deg is None
                        else float(heading_deg))
        self.heading_est = HeadingEstimator()
        self.fwd = OdometryScale("forward")
        self.rev = OdometryScale("reverse")
        self.fixes_taken = 0
        self.fixes_rejected = 0
        self.heading_fixes = 0
        self.heading_fixes_rejected = 0

    # -- dead reckoning -----------------------------------------------------
    def apply_turn(self, degrees):
        """Turn, and MOVE - because on this chassis a turn does both.

        The body swings about a centre off to one side, so turning slides it
        sideways by up to 2*143mm. This used to change only the heading, and
        the resulting position error is why obstacles mapped after a turn
        came out about 100mm from where they are. See geometry.ARC_ICR_DEG;
        while that is None this behaves exactly as it always did.
        """
        dx, dy = G.arc_displacement(self.heading, degrees)
        self.heading = G.norm_deg(self.heading + degrees)
        if dx or dy:
            self.xy = (self.xy[0] + dx, self.xy[1] + dy)

    def apply_move(self, mm):
        """mm is signed: negative reverses along the current heading."""
        self.xy = G.project(self.xy, self.heading, mm)

    # -- correction ---------------------------------------------------------
    def landmark_fix(self, landmark_xy, observed_bearing_deg,
                     observed_range_mm, camera_bearing_deg=None):
        """Correct position from one KNOWN landmark. Returns (ok, why).

        This is one known point, not a map. Ranging on a single hard cluster
        is what the scanner is good at, and a landmark at a hardcoded, verified
        coordinate is a real fiducial. That is the correction room
        scan-matching could not give without inventing 800mm of error.
        """
        want_b = G.diff_deg(G.bearing_deg(self.xy, landmark_xy), self.heading)
        want_r = G.dist_mm(self.xy, landmark_xy)

        if abs(G.norm_deg(observed_bearing_deg - want_b)) > LANDMARK_BEARING_TOL_DEG:
            self.fixes_rejected += 1
            return False, ("bearing %+.1f is %.0f deg off the expected %+.1f "
                           "- different object"
                           % (observed_bearing_deg,
                              abs(G.norm_deg(observed_bearing_deg - want_b)),
                              want_b))

        # The camera confirms; it never overrides. If it can see the landmark
        # and puts it somewhere else entirely, the LiDAR lock is suspect.
        if camera_bearing_deg is not None:
            if abs(G.norm_deg(camera_bearing_deg - observed_bearing_deg)) > 20.0:
                self.fixes_rejected += 1
                return False, ("camera puts it at %+.1f, LiDAR at %+.1f "
                               "- not the same object"
                               % (camera_bearing_deg, observed_bearing_deg))

        # Where must the rover be, for the landmark to appear here?
        world_b = G.norm_deg(self.heading + observed_bearing_deg)
        implied = G.project(landmark_xy, world_b + 180.0, observed_range_mm)

        moved = G.dist_mm(implied, self.xy)
        if moved > LANDMARK_FIX_MAX_MM:
            self.fixes_rejected += 1
            return False, ("fix implies a %.0fmm jump (max %.0f) - discarded"
                           % (moved, LANDMARK_FIX_MAX_MM))
        if not G.inside_arena(implied, margin_mm=0.0):
            self.fixes_rejected += 1
            return False, "fix lands outside the arena - discarded"

        g = LANDMARK_FIX_GAIN
        self.xy = (self.xy[0] + g * (implied[0] - self.xy[0]),
                   self.xy[1] + g * (implied[1] - self.xy[1]))
        self.fixes_taken += 1
        return True, ("moved %.0fmm to (%.0f, %.0f) on a landmark at "
                      "%.0fmm / %+.1f deg" % (moved * g, self.xy[0],
                                              self.xy[1], observed_range_mm,
                                              observed_bearing_deg))

    def fix_from_two(self, a_xy, a_range_mm, b_xy, b_range_mm,
                     a_bearing_deg, max_jump_mm=TWO_FIX_MAX_JUMP_MM):
        """Solve position from TWO known landmarks, then heading. (ok, why).

        One landmark leaves the position free along a circle - which is why
        every single-landmark fix here has had to borrow a direction from
        dead reckoning and could only ever correct the RANGE. The tangential
        component, which is exactly the part that becomes heading error, was
        preserved untouched by construction.

        Two ranges pin it. The rover sits where two circles meet, and there
        are only two such points; the prior picks between them, which it can
        do reliably because they are far apart. Then the heading follows from
        either bearing, with no dead reckoning involved at all.

        This matters because a heading taken from one landmark is only as
        good as the assumed position: 74mm of lateral error at M1's 600mm
        range is 7 degrees, which is the residual that has been showing up in
        the final turn on every run.

        Ranges, not bearings, do the work here - ranging on a hard cluster is
        what this scanner is genuinely good at.
        """
        ax, ay = a_xy
        bx, by = b_xy
        d = math.hypot(bx - ax, by - ay)
        if d < 1e-6:
            return False, "the two landmarks are the same point"
        if d > a_range_mm + b_range_mm or d < abs(a_range_mm - b_range_mm):
            return False, ("ranges %.0f and %.0f cannot both be right for "
                           "landmarks %.0fmm apart - the circles do not meet"
                           % (a_range_mm, b_range_mm, d))
        # two-circle intersection
        m = (a_range_mm ** 2 - b_range_mm ** 2 + d * d) / (2.0 * d)
        h2 = a_range_mm ** 2 - m * m
        if h2 < 0.0:
            return False, "no intersection"
        h = math.sqrt(h2)
        ux, uy = (bx - ax) / d, (by - ay) / d
        mx, my = ax + m * ux, ay + m * uy
        cands = [(mx + h * -uy, my + h * ux), (mx - h * -uy, my - h * ux)]
        # the prior chooses; the two solutions are mirror images about the
        # landmark line and are nowhere near each other
        best = min(cands, key=lambda c: G.dist_mm(c, self.xy))
        other = max(cands, key=lambda c: G.dist_mm(c, self.xy))
        jump = G.dist_mm(best, self.xy)
        if jump > max_jump_mm:
            self.fixes_rejected += 1
            return False, ("that implies a %.0fmm jump (max %.0f) - one of "
                           "the two sightings was not what it claimed"
                           % (jump, max_jump_mm))
        if not G.inside_arena(best, margin_mm=0.0):
            self.fixes_rejected += 1
            return False, "the solution lands outside the arena"

        before_xy, before_h = self.xy, self.heading
        self.xy = best
        self.heading = G.norm_deg(G.bearing_deg(self.xy, a_xy)
                                  - a_bearing_deg)
        self.fixes_taken += 1
        self.heading_fixes += 1
        return True, ("(%.0f, %.0f) -> (%.0f, %.0f), %.0fmm; heading "
                      "%+.1f -> %+.1f (%+.1f deg). Rejected mirror at "
                      "(%.0f, %.0f)."
                      % (before_xy[0], before_xy[1], self.xy[0], self.xy[1],
                         jump, before_h, self.heading,
                         G.diff_deg(self.heading, before_h),
                         other[0], other[1]))

    def heading_fix(self, landmark_xy, observed_bearing_deg,
                    max_deg=HEADING_FIX_MAX_DEG):
        """Set the heading from one KNOWN landmark. Returns (ok, why).

        The mirror of landmark_fix: that one takes the heading as given and
        corrects the position; this takes the position as given and corrects
        the heading. Both are the same idea - one known point, seen once, and
        the geometry does the rest - and neither needs a map.

            heading = bearing_to_landmark - observed_bearing

        No integration and therefore no drift, which matters because the
        integrated heading DOES drift: 16-18 degrees by the end of a run,
        measured on runs 211, 212 and 213 and always the same sign, even
        though every individual turn is measured to about 0.1 degrees.

        Run 213 threw this away. The aim loop turned until the LiDAR put M1
        on the nose - so the true heading was known exactly, and it was 17
        degrees off what the pose believed - and then it corrected the
        rover's POINTING and left its BELIEF untouched. The next turn
        computed its target from that belief and missed.

        Sensitive to position error: at range R, a lateral position error e
        shows up as atan(e/R) of heading error. At 500mm and 50mm of position
        error that is 5.7 degrees, so this is worth doing at the closest
        landmark available and not from across the arena.
        """
        want = G.bearing_deg(self.xy, landmark_xy)
        implied = G.norm_deg(want - observed_bearing_deg)
        move = G.diff_deg(implied, self.heading)
        if abs(move) > max_deg:
            self.heading_fixes_rejected += 1
            return False, ("that implies a %+.1f deg heading correction, "
                           "more than the %.0f allowed - discarded"
                           % (move, max_deg))
        self.heading = implied
        self.heading_fixes += 1
        return True, ("heading %+.1f -> %+.1f (%+.1f deg) from a landmark "
                      "seen at %+.1f" % (G.norm_deg(implied - move), implied,
                                         move, observed_bearing_deg))

    def snapshot(self):
        return (self.xy[0], self.xy[1], self.heading)

    def describe(self):
        return ("pose (%.0f, %.0f) heading %+.1f | odo fwd x%.3f rev x%.3f | "
                "gyro x%.2f | pos fixes %d/%d | heading fixes %d/%d"
                % (self.xy[0], self.xy[1], self.heading, self.fwd.scale,
                   self.rev.scale, self.heading_est.gyro_scale,
                   self.fixes_taken, self.fixes_taken + self.fixes_rejected,
                   self.heading_fixes,
                   self.heading_fixes + self.heading_fixes_rejected))
