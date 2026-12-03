#!/usr/bin/env python3
"""The last 300mm: crawl onto the node using the LiDAR, not a coordinate.

Nav2 cannot finish this leg. The M2 node is a physical object and its
coordinate sits inside inflated-lethal costmap space, so the planner is right
to refuse it. m2_mission therefore drives to a STANDOFF and hands over here.

THIS IS A REIMPLEMENTATION OF A DOCK THAT ALREADY WORKED on this rover
(fpms_missions.py, the ROS-era node). The numbers are its measured numbers,
not new guesses:

    quantity      minimum finite range in a +-30deg front cone, discarding
                  returns <= SELF_FILTER_MM (the chassis itself) and treating
                  0 / range_max as UNKNOWN rather than as zero-range
    arm           encoder distance remaining <= 250mm  OR  front <= 600mm
    stop          armed AND front <= 350mm scanner-to-target
                  (~190mm bumper-to-target; the scanner sits 160mm back)
    crawl         one continuous raw-duty segment at duty 18, 20Hz, heading
                  held by gyro with clamp(yaw_err*10, +-6) duty counts
    guard         lowered to 200mm during the dock, NEVER removed

THE TWO THINGS THAT MADE IT WORK, both learned from failures:

1. THE TERMINATOR RUNS BEFORE THE GUARD. On the tick where the front range
   crosses the stand-off, a guard running first turns the DOCKING TARGET into
   an obstacle abort and the dock never gets a vote. That failure happened
   twice on 2026-08-13. Order matters more than either threshold.

2. TARGET EXCLUSION, 220mm. "A thing you are driving AT is not a thing in your
   way." If the nearest thing ahead is no closer than (distance_to_target -
   220mm), it IS the target, so the forward abort drops from 400mm to 200mm.
   A real obstacle in front of the target is nearer, fails that test, and
   keeps the full guard.

The guard and the terminator deliberately share ONE measurement, so they can
never disagree about what "in front" means.
"""
import math
import time

FRONT_CONE_DEG = 30.0
SELF_FILTER_MM = 170.0        # chassis returns measured 130-150mm
DOCK_LIDAR_STOP_MM = 350.0    # scanner-to-target
DOCK_LIDAR_ARM_MM = 600.0
DOCK_LIDAR_HANDOVER_MM = 250.0
DOCK_FRONT_LIMIT_MM = 200.0   # collision backstop, live throughout
FRONT_STOP_MM = 400.0
TARGET_EXCLUDE_MM = 220.0
LIDAR_TO_FRONT_MM = 160.0

CRAWL_DUTY = 18
CRAWL_HZ = 20.0
CRAWL_KPH = 10.0              # heading-hold gain, duty counts per radian
CRAWL_CORR_MAX = 6.0
CRAWL_COAST = 0.93
CRAWL_RUNAWAY_DEG = 15.0
STALL_CHECK_S = 3.0
STALL_MIN_MM = 8.0
MAX_DOCK_S = 25.0


def front_clearance_mm(ranges, angle_min, angle_inc, range_max,
                       cone_deg=FRONT_CONE_DEG, self_mm=SELF_FILTER_MM):
    """Nearest real return in the front cone, mm, or None if nothing is known.

    None means UNKNOWN, not "clear" and not "touching". A zero bin and a
    saturated bin are both absence of information; treating either as a
    zero-range obstacle is how a dock turns into a collision abort.
    """
    sat = range_max * 0.995
    best = None
    for i, r in enumerate(ranges):
        if r is None or not math.isfinite(r) or r <= 0.0 or r >= sat:
            continue
        a = math.degrees(angle_min + i * angle_inc)
        if abs(((a + 180.0) % 360.0) - 180.0) > cone_deg:
            continue
        mm = r * 1000.0
        if mm <= self_mm:
            continue                      # our own chassis
        if best is None or mm < best:
            best = mm
    return best


def front_limit_mm(front, target_range_mm):
    """The abort threshold, relaxed when the nearest thing IS the target.

    See TARGET_EXCLUDE_MM. Returns the distance at which forward motion must
    abort. It is LOWERED for the target, never removed.
    """
    if (target_range_mm is not None and front is not None
            and front >= target_range_mm - TARGET_EXCLUDE_MM):
        return DOCK_FRONT_LIMIT_MM
    return FRONT_STOP_MM


def dock(io, target_mm, log=print):
    """Crawl forward onto the node. Returns (ok, reason, travelled_mm).

    `io` supplies the robot; keeping it abstract is what lets this be tested
    without hardware. It must provide:
        io.front()      -> mm or None    (front_clearance_mm on a live scan)
        io.travelled()  -> mm since the crawl began (wheel ticks)
        io.yaw()        -> radians, absolute
        io.duty(l, r)   -> command left/right duty
        io.stop()
        io.ticks_ok()   -> False if the encoder feed is stale
    """
    t0 = time.time()
    yaw0 = io.yaw()
    last_progress_t = t0
    last_dm = 0.0
    dt = 1.0 / CRAWL_HZ
    reason = "arrived (encoder)"
    ok = True

    while True:
        dm = io.travelled()
        front = io.front()

        # ---- 1. THE TERMINATOR RUNS FIRST. Before the guard, always.
        remaining = max(0.0, target_mm - dm)
        armed = (remaining <= DOCK_LIDAR_HANDOVER_MM
                 or (front is not None and front <= DOCK_LIDAR_ARM_MM))
        # ...and it must be PLAUSIBLY THE TARGET. The exclusion rule cuts both
        # ways: a return no closer than (remaining - 220) is the thing we are
        # driving at, but one MUCH nearer than that is something in the way.
        # Without this an obstacle that wanders inside 350mm is reported as
        # "arrived" and the rover sprays it.
        is_target = (front is not None
                     and front >= remaining - TARGET_EXCLUDE_MM)
        if armed and is_target and front <= DOCK_LIDAR_STOP_MM:
            log("dock: lidar stop at %.0fmm scanner-to-target (~%.0fmm "
                "bumper), stand-off %.0fmm"
                % (front, max(0.0, front - LIDAR_TO_FRONT_MM),
                   DOCK_LIDAR_STOP_MM))
            reason = "arrived (lidar)"
            break

        # ---- 2. the guard, lowered for the target but never removed
        limit = front_limit_mm(front, max(0.0, target_mm - dm))
        if front is not None and front <= limit:
            log("dock: ABORT obstacle at %.0fmm (limit %.0fmm)"
                % (front, limit))
            reason = "obstacle"
            ok = False
            break

        # ---- 3. the encoders finish the job if the gap never closes.
        # An open arena is not an error.
        if dm >= target_mm * CRAWL_COAST:
            log("dock: encoder target reached (%.0f/%.0fmm)" % (dm, target_mm))
            break

        # ---- 4. aborts
        if not io.ticks_ok():
            log("dock: ABORT wheel ticks stale - nothing would stop the crawl "
                "but the clock")
            reason = "ticks"
            ok = False
            break
        now = time.time()
        if dm - last_dm > STALL_MIN_MM:
            last_dm = dm
            last_progress_t = now
        elif now - last_progress_t > STALL_CHECK_S:
            log("dock: ABORT stalled (%.0fmm in %.1fs)"
                % (dm - last_dm, now - last_progress_t))
            reason = "stall"
            ok = False
            break
        yaw_err = math.atan2(math.sin(io.yaw() - yaw0),
                             math.cos(io.yaw() - yaw0))
        if abs(math.degrees(yaw_err)) > CRAWL_RUNAWAY_DEG:
            log("dock: ABORT heading runaway %+.0fdeg (a wrong turn sign looks "
                "exactly like this)" % math.degrees(yaw_err))
            reason = "heading"
            ok = False
            break
        if now - t0 > MAX_DOCK_S:
            log("dock: ABORT timeout after %.0fs" % (now - t0))
            reason = "timeout"
            ok = False
            break

        # ---- 5. crawl, holding heading
        c = max(-CRAWL_CORR_MAX, min(CRAWL_CORR_MAX, yaw_err * CRAWL_KPH))
        p = float(CRAWL_DUTY)
        io.duty(p - c, p + c)
        time.sleep(dt)

    io.stop()
    return ok, reason, io.travelled()
