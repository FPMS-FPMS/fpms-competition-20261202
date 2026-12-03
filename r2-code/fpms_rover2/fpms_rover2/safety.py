"""Guards. Each one exists because something hit something, or nearly did.

THE RULE THAT GOVERNS THIS WHOLE FILE
-------------------------------------
A guard that can be defeated is worse than no guard, because the code reads as
protected. Two of the guards below were written, looked correct, passed
review, and were silently disabled by a property of the sensor nobody had
measured yet. Both are documented in place. When adding a guard here, state
what would defeat it.
"""
import math

from . import geometry as G
from .estimator import _clean


# ---------------------------------------------------------------------------
# Corridor and floor
# ---------------------------------------------------------------------------
CORRIDOR_HALF_MM = G.BODY_HALF_MM + 35.0    # 165: the driving corridor
FLOOR_HALF_MM = G.BODY_HALF_MM + 75.0       # 205: wider, so a thing just off
                                            # the nose still halts us
FRONT_STOP_MM = 300.0     # abort a FORWARD leg if something is this close.
                          # 300 = 150mm required clearance + 142mm worst
                          # measured coast after the duty stops. At 260 the
                          # body could still finish inside 150mm.
REAR_STOP_MM = 225.0      # ...and this is the same sum for a REVERSE, which
                          # does not coast the same distance.
                          # 225 = 150mm required clearance + 75mm worst
                          # measured REVERSE coast (60, 61, 66, 73, 75mm over
                          # five runs). Applying the forward figure to the
                          # rear made the reverse refuse anything inside
                          # 300mm, and run 200's return stopped after 45mm on
                          # an object at 297 - three millimetres inside a
                          # threshold that was 75mm too big.
                          # This is the same class of mistake as sharing the
                          # odometry scale between forward and reverse, which
                          # cost ~300mm of overshoot. Forward and reverse are
                          # different motions on this chassis and every
                          # constant derived from one has to be re-derived
                          # for the other.
FLOOR_MIN_MM = 200.0      # HARD floor: nothing VISIBLE may come closer than
                          # this to the nose. Last resort, stricter than
                          # FRONT_STOP, covers arcing and lateral motion.

# THE GUARD THAT WAS DEFEATED. It required N CONSECUTIVE scans agreeing before
# it would stop the wheels, so that one phantom return could not kill a leg
# (runs 162 and 167 each died on a lone return at the nose that a 25-scan
# sweep afterwards could not find). Correct reasoning, fatal in practice: the
# forward arc DROPS ABOUT A THIRD OF ITS RETURNS - 67% valid over +0..+30 -
# so a real obstacle reads see / miss / see and the counter reset on the miss.
# The rover rammed the obstacle twice on 2026-09-04 with this guard "on".
#
# 2 out of the last 3 DISTINCT scans, rolling. Simulated over 5 scans of
# approach at 67% detection: consecutive-2 fails to stop 17.3% of the time,
# 2-of-3 fails 9.3%, and both reject the lone phantom 100% of the time.
#
# WHAT WOULD DEFEAT THIS ONE: detection below ~50%, or a leg so short that
# fewer than 3 scans arrive. dedupe_on_stamp is what makes "scans" mean scans.
FLOOR_CONFIRM_HITS = 2
FLOOR_CONFIRM_WINDOW = 3


def corridor_clear_mm(ranges, angle_min_rad, angle_increment_rad, range_max,
                      bearing_deg, half_width_mm, max_range_mm):
    """Nearest return inside a rectangular corridor on `bearing_deg`, in mm.

    None means nothing is in the corridor out to max_range_mm. The corridor is
    a BOX, not a cone: a cone widens with range and stops seeing the thing
    directly ahead of the wheel at close range, which is the one that matters.

    A RETURN BESIDE THE BODY IS NOT A RETURN IN FRONT OF IT.
    The only rejection used to be `along <= 0`, so an object level with the
    rover's flank - 209mm out to the side, 46mm along - was reported as being
    "46mm ahead" and tripped every forward guard. Run 203's MOVE 2 died six
    millimetres into the leg on exactly that: the obstacle was abeam at 214mm
    and clipped the corner of the box.

    The corridor starts at the BODY, so a return has to be further along than
    the body reaches in that direction before it is in the path at all. The
    body extends 200mm forward and 130mm to the side, so `along` is measured
    from the scanner and anything inside that footprint is beside the rover,
    not ahead of it. This does not change what the guards do about a real
    obstacle: something 47mm past the nose sits at along = 247mm and is
    reported exactly as before.
    """
    best = None
    cb = math.radians(bearing_deg)
    for i, r in enumerate(_clean(ranges, range_max)):
        if r is None:
            continue
        mm = r * 1000.0
        if mm > max_range_mm:
            continue
        a = angle_min_rad + i * angle_increment_rad - cb
        along = mm * math.cos(a)
        across = mm * math.sin(a)
        if abs(across) > half_width_mm:
            continue
        # how far the body itself reaches along this corridor
        reach = G.body_extent_mm(bearing_deg)
        if along <= reach:
            continue
        if best is None or along < best:
            best = along
    return best


# 2026-10-29: after a refill the spray arm is DOWN and reads INSIDE the body outline
# ("only -61mm of body clearance") - every face-forward turn aborted 3x and the rover was
# left 61 deg crooked (16:11). Nothing outside can be deeper than this inside the body:
# something touching the body reads ~0 mm (scanner noise ~10 mm). Deeper = the rover's own
# arm / tube / cable, never an obstacle.
SELF_INSIDE_MM = 25.0


def nearest_return(ranges, angle_min_rad, angle_increment_rad, range_max):
    """(bearing_deg, range_mm, gap_mm) of the closest thing to the BODY.

    The BEARING is why this returns a triple rather than just the gap. A turn
    is a rotation, so where the object sits decides whether the turn helps or
    hurts, and a bare number cannot answer that.
    """
    best = None
    for i, r in enumerate(_clean(ranges, range_max)):
        if r is None:
            continue
        deg = math.degrees(angle_min_rad + i * angle_increment_rad)
        mm = r * 1000.0
        gap = G.body_clearance_mm(deg, mm)
        if gap < -SELF_INSIDE_MM:
            continue                       # INSIDE the body outline = the rover itself (see SELF_INSIDE_MM)
        if best is None or gap < best[2]:
            best = (deg, mm, gap)
    return best


def nearest_body_gap_mm(ranges, angle_min_rad, angle_increment_rad, range_max):
    """Smallest BODY-to-anything gap, all 360 degrees, in mm. None if clear."""
    n = nearest_return(ranges, angle_min_rad, angle_increment_rad, range_max)
    return None if n is None else n[2]


class FloorGuard:
    """Rolling-window confirmation that something is inside the hard floor.

    Feed it every scan; it ignores repeats. `tripped` is the answer.
    """

    def __init__(self, hits=FLOOR_CONFIRM_HITS, window=FLOOR_CONFIRM_WINDOW):
        self.hits = hits
        self.window = window
        self._win = []
        self._stamp = None
        self.last_mm = None

    def update(self, stamp, near_mm, floor_mm=FLOOR_MIN_MM):
        """stamp must be the SCAN's header stamp, not a loop counter.

        The executor is spun far faster than the 10Hz scanner, so counting
        iterations counts the same scan dozens of times and the window fills
        with one sample's opinion repeated.
        """
        if stamp == self._stamp:
            return self.tripped
        self._stamp = stamp
        self.last_mm = near_mm
        self._win.append(near_mm is not None and near_mm <= floor_mm)
        if len(self._win) > self.window:
            self._win.pop(0)
        return self.tripped

    @property
    def seen(self):
        return sum(1 for v in self._win if v)

    @property
    def tripped(self):
        return self.seen >= self.hits

    def why(self):
        return ("SAFETY FLOOR: %s inside %.0fmm on %d of the last %d scans"
                % ("object at %.0fmm" % self.last_mm
                   if self.last_mm is not None else "something",
                   FLOOR_MIN_MM, self.seen, len(self._win)))

    def reset(self):
        self._win = []
        self._stamp = None
        self.last_mm = None


# ---------------------------------------------------------------------------
# Turning near things
# ---------------------------------------------------------------------------
TURN_BODY_MIN_MM = 60.0   # ABSOLUTE body clearance below which a turn stops
TURN_ALWAYS_SHORT_MM = 200.0  # inside this, short bursts NO MATTER WHAT. Too
                          # close to reason about; re-measure every 0.3s.
TURN_SLOW_MM = 320.0      # fallback range test, used only when the caller
                          # does not say how far it intends to turn
TURN_ARC_MARGIN_MM = 60.0 # margin required BEYOND the hard floor after the
                          # swing's arc has been spent
TURN_ESCAPE_STEP_DEG = 10.0  # when already below the floor, the escape is
                          # judged one SMALL step at a time, not on the whole
                          # remaining turn. A 55 degree swing arcs 132mm and
                          # genuinely does not fit in 26mm of room - but a 10
                          # degree step arcs 25mm and can, and enough of them
                          # walk the object round to the flank where this body
                          # is 130mm rather than 200mm and the room opens up.
                          # Judging the escape on the whole angle refuses
                          # every escape that exists.
TURN_ESCAPE_MIN_MM = 25.0 # ...but never step into less than this


def arc_translation_mm(turn_deg):
    """How far the BODY moves sideways during a turn of this size.

    The chassis does not pivot, it arcs about G.PIVOT_RADIUS_MM. A chord of
    angle t on radius R is 2*R*sin(t/2): 30 deg is 74mm, 45 deg is 109mm,
    100 deg is 219mm. This is the number the old code wrote in a comment
    ("a 1.40s burst arcs ~30 deg = ~75mm of body travel") and then did not
    use - it applied a flat range test instead.
    """
    return 2.0 * G.PIVOT_RADIUS_MM * abs(math.sin(math.radians(turn_deg) / 2.0))


def gap_after_turn_mm(bearing_deg, range_mm, turn_deg):
    """Body clearance to this object AFTER turning by turn_deg. Conservative.

    A turn is a rotation, so an object at bearing b ends up at b - turn in
    the body frame, at the same range. The clearance is then that range minus
    however far the body reaches in the NEW direction - which is exactly what
    geometry.body_extent_mm answers, and it is not the same in every
    direction: this body reaches 200mm forward and 130mm sideways.

    The arc translation is then subtracted whole, as though the entire swing
    drove straight at the object. It cannot, so this under-estimates the
    clearance on purpose.
    """
    after = G.norm_deg(bearing_deg - turn_deg)
    return (range_mm - G.body_extent_mm(after)
            - arc_translation_mm(turn_deg))


def turn_is_safe(gap_mm, planned_turn_deg=None, nearest=None):
    """(may_turn, must_shorten, why).

    DO NOT REFUSE OUTRIGHT WHEN CLOSE. The rover finishes every dock a fixed
    standoff from the target, so it is ALWAYS inside the slow band when it
    must turn to start the return. A blanket abort makes the return impossible
    by construction - that has now killed a retrace three separate times, once
    leaving the rover 903mm from HOME. Only a genuine contact threat aborts.

    AND DO NOT PULSE A TURN THAT DOES NOT NEED PULSING. A flat "closer than
    320mm means short bursts" test cost run-190's TURN 1 its single strong
    swing over an object 195mm away - but it would equally have pulsed a 10
    degree turn at 315mm, which sweeps 25mm. The question is not how close
    the object is, it is whether THIS swing's arc could eat the margin:

        gap - arc_translation(turn) must still clear the hard floor, with
        TURN_ARC_MARGIN_MM to spare.

    Worst case is assumed throughout - that the whole arc goes straight at
    the nearest object, which it cannot, so the test is conservative. Below
    TURN_ALWAYS_SHORT_MM none of this applies and the bursts are short
    regardless.
    """
    if gap_mm is None:
        return True, False, "nothing visible"
    if gap_mm <= TURN_BODY_MIN_MM:
        # A ROVER THAT CANNOT TURN IS STRANDED, AND STRANDED IS NOT SAFE.
        # This used to be an unconditional stop, and it is the fourth time
        # the same shape of mistake has appeared in this codebase: run 193
        # ended TURN 2 at 57mm of clearance, and the rover could then not
        # rotate in EITHER direction - including back the way it came, away
        # from the very object the floor was protecting.
        #
        # So ask the question that actually matters: after this turn, is
        # there MORE room than there is now? gap_after_turn_mm answers it
        # from the object's bearing and the body's real shape, charging the
        # whole arc against the object as though the swing drove straight
        # at it. Turning away is allowed. Turning in is not.
        if nearest is not None and planned_turn_deg is not None:
            step = math.copysign(TURN_ESCAPE_STEP_DEG, planned_turn_deg)
            after = gap_after_turn_mm(nearest[0], nearest[1], step)
            if after > gap_mm and after >= TURN_ESCAPE_MIN_MM:
                return True, True, ("only %.0fmm of clearance, but a %+.1f "
                                    "deg step opens it to %.0fmm - turning "
                                    "AWAY, one short burst at a time"
                                    % (gap_mm, step, after))
            return False, True, ("only %.0fmm of body clearance (floor %.0f) "
                                 "and even a %+.1f deg step would leave "
                                 "%.0fmm - stopping before contact"
                                 % (gap_mm, TURN_BODY_MIN_MM, step, after))
        return False, True, ("only %.0fmm of body clearance (floor %.0f) - "
                             "stopping before contact"
                             % (gap_mm, TURN_BODY_MIN_MM))
    if gap_mm <= TURN_ALWAYS_SHORT_MM:
        return True, True, ("object %.0fmm away - too close to reason about, "
                            "short bursts" % gap_mm)
    if planned_turn_deg is None:
        if gap_mm <= TURN_SLOW_MM:
            return True, True, "object %.0fmm away - short bursts" % gap_mm
        return True, False, "clear"

    arc = arc_translation_mm(planned_turn_deg)
    left = gap_mm - arc
    if left < TURN_BODY_MIN_MM + TURN_ARC_MARGIN_MM:
        return True, True, ("object %.0fmm away and a %+.1f deg swing arcs "
                            "%.0fmm - only %.0fmm would be left, short bursts"
                            % (gap_mm, planned_turn_deg, arc, left))
    return True, False, ("object %.0fmm away but a %+.1f deg swing only arcs "
                         "%.0fmm, leaving %.0fmm - one strong swing"
                         % (gap_mm, planned_turn_deg, arc, left))


# ---------------------------------------------------------------------------
# The wire
# ---------------------------------------------------------------------------
class EstopWatch:
    """/estop latches TRUE FOREVER and looks exactly like a flat battery.

    fpms_cored's RosEstop class only ever publishes True - there is no clear
    path in the code - and it publishes TRANSIENT_LOCAL, so every subscriber
    that connects afterwards receives the latched sample. arm() clears the
    BRIDGE's latch, so the rover turns normally for 10-15 seconds and then
    goes dead mid-turn: the first bursts deliver degrees, later ones deliver
    0.0, and the duty ladder climbs to its ceiling for nothing.

    On 2026-09-04 this cost several runs that were read as voltage sag on a
    pack sitting at a healthy 12.2V. CHECK THIS BEFORE TOUCHING TURN TUNING.

        ros2 topic echo /estop --once            # any output = latched
        sudo systemctl restart fpms-cored.service # silence = clear
    """

    def __init__(self):
        self.latched = False
        self.seen_at = None

    def on_estop(self, value, now):
        if value:
            self.latched = True
            self.seen_at = now

    def blocking(self):
        return self.latched

    def why(self):
        return ("/estop is latched TRUE. This is almost never a real stop - "
                "restart fpms-cored.service and check again. It is NOT a "
                "flat battery, however much it looks like one.")
