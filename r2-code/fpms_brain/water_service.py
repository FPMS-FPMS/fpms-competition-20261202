#!/usr/bin/env python3
"""The water subsystem, as ROS services.

    ros2 service call /fpms/water/refill std_srvs/srv/Trigger
    ros2 service call /fpms/water/spray  std_srvs/srv/Trigger
    ros2 service call /fpms/water/stop   std_srvs/srv/Trigger

and the level is on the graph as /fpms/water/pct and /fpms/water/raw.

WHY IT TALKS TO waterd AND NOT TO THE BOARD
-------------------------------------------
fpms-waterd owns the ESP32-S3 serial port. Two processes on one tty means
interleaved half-lines and commands the board silently drops, so this node
speaks HTTP to waterd and waterd speaks serial to the board. That is also why
this can be started and stopped freely without disturbing anything.

WHY THE REFILL IS TIMED, NOT LEVEL-TARGETED
-------------------------------------------
The obvious design is to pump until the level reaches a target, and the board
supports exactly that (`CAL TARG <n>`, and refillStop("full") once
levelPct >= targetPct). It is the right design when the level sensor works.

It does not work here. Measured 2026-08-26 with the tank EMPTY: the sensor
reads 1765 raw / 85%, where empty is 373, and it is stable to +-2 counts over
24 seconds. `raw` is a live `analogRead(PIN_LEVEL)` smoothed by a 5-sample
median, so that is a genuine steady voltage on the pin, not a stuck value - a
board reboot would read the same thing.

With a sensor stuck at 85%, a level-targeted refill either refuses immediately
(target below 85) or runs with no meaningful stop condition (target above it).
Worse, waterd's stall guard - "abort unless the level rises 10 counts in 4s" -
is the thing that protects the pump from running dry, and a sensor that does
not track water cannot provide that protection.

So the refill here is bounded by TIME, which does not depend on the sensor at
all, and the bound is enforced on the BOARD: `REFILL:<ms>` arms a deadman, so
the pump stops after that long even if this node, waterd, or the whole Pi dies
mid-command. `refill_ms` is a parameter and is clamped hard below.

WHEN THE SENSOR IS FIXED, the better design is `CAL TARG 70` and a
level-targeted refill that stops itself board-side. That is a one-line change
to _refill() and is noted here so it is not forgotten.
"""
import json
import threading
import time
import urllib.request

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, String
from std_srvs.srv import Trigger

# Hard ceiling on a single refill, independent of the parameter. The firmware
# caps a spray at 10s; a refill is bounded here as well so a fat-fingered
# parameter cannot ask for a minute of pumping.
# Telling "water moved" from "the sensor wandered", measured 2026-08-27 with
# the tank untouched and both pumps off for ten minutes:
#
#   idle drift      1 - 24 counts/s   worst single 10s step was +236 counts
#   a real refill   ~282 counts/s     MEASURED TWICE 2026-08-28, source
#                                     attached: 1.0s pump 1085->1391 (280/s),
#                                     1.5s pump 1323->1749 (284/s)
#
# The ~1100 counts/s this line used to claim came from an early 17%->90%-in-1.5s
# run and is about 3x too fast for this pump today. It is not just a stale
# number: sizing a refill from it under-runs the pump by 3x, and reasoning about
# overflow from it over-states the risk. Board calibration is dry=373 full=2008,
# so 16.35 counts per percentage point, i.e. ~17 points per second.
#
# Eleven times apart, so the two are still cleanly separable by RATE even though
# the absolute reading wanders by 20 percentage points on its own.
IDLE_DRIFT_RATE_MAX = 25.0    # counts/s, measured worst case
WATER_MOVED_RATE = 80.0       # counts/s - 3x the drift ceiling, 14x under a
                              # real refill, so neither edge is close
LEVEL_SAMPLE_S = 2.0          # median window; a single sample can land on the
                              # step and read 236 counts of nothing

REFILL_MS_MAX = 8000
SPRAY_MS_MAX = 8000


class WaterService(Node):
    def __init__(self):
        super().__init__("fpms_water_service")
        self.declare_parameter("waterd", "http://127.0.0.1:8087")
        self.declare_parameter("refill_ms", 3000)
        self.declare_parameter("spray_ms", 3000)
        self.base = self.get_parameter("waterd").value

        self.pub_pct = self.create_publisher(Float32, "/fpms/water/pct", 10)
        self.pub_raw = self.create_publisher(Float32, "/fpms/water/raw", 10)
        self.pub_state = self.create_publisher(String, "/fpms/water/state", 10)

        self.create_service(Trigger, "/fpms/water/refill", self._refill)
        self.create_service(Trigger, "/fpms/water/spray", self._spray)
        self.create_service(Trigger, "/fpms/water/stop", self._stop)

        self.create_timer(1.0, self._tick)
        self.get_logger().info(
            "water services up: /fpms/water/{refill,spray,stop}; level on "
            "/fpms/water/{pct,raw,state}")

    # ---- waterd HTTP ------------------------------------------------------
    def _get(self, path, timeout=5.0):
        with urllib.request.urlopen(self.base + path, timeout=timeout) as r:
            return json.loads(r.read().decode())

    def _post(self, path, timeout=8.0):
        req = urllib.request.Request(self.base + path, method="POST")
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.loads(r.read().decode())

    def status(self):
        try:
            return self._get("/status")
        except Exception as e:
            self.get_logger().warn("waterd unreachable: %s" % e)
            return None

    def _tick(self):
        s = self.status()
        if not s:
            return
        try:
            self.pub_pct.publish(Float32(data=float(s.get("pct") or 0)))
            self.pub_raw.publish(Float32(data=float(s.get("raw") or 0)))
            self.pub_state.publish(String(
                data="%s spray=%s refill=%s fault=%s"
                % (s.get("state"), s.get("spray"), s.get("refill"),
                   s.get("fault"))))
        except Exception:
            pass

    # ---- services ---------------------------------------------------------
    def _level(self, seconds=None):
        """Median raw level over a window. None if waterd will not answer.

        A median, not a single read: the idle drift includes steps of 200+
        counts, and one of those landing on an endpoint would swamp the
        measurement it is supposed to anchor.
        """
        secs = LEVEL_SAMPLE_S if seconds is None else seconds
        vals = []
        end = threading.Event()
        t0 = time.time()
        while time.time() - t0 < secs:
            st = self.status()
            if st and st.get("raw") is not None:
                vals.append(float(st["raw"]))
            end.wait(0.25)
        if not vals:
            return None
        vals.sort()
        return vals[len(vals) // 2]

    def _verdict(self, d_raw, pump_s, elapsed_s, expect_rise=True):
        """Did water actually move? Returns (moved, sentence).

        TWO INTERVALS, because two different things happen over two different
        windows and conflating them reported a working refill as a failure:

            pump_s     the only time water can move - the RATE divisor
            elapsed_s  the whole call, over which drift accumulates - the
                       budget a change must beat in order not to BE drift

        The absolute level is not trustworthy on this rover; the rate is,
        because idle drift and a real pump differ by more than an order of
        magnitude.
        """
        if d_raw is None or pump_s <= 0.0 or elapsed_s <= 0.0:
            return None, "could not measure the level either side"
        rate = d_raw / pump_s
        signed = rate if expect_rise else -rate
        drift_budget = IDLE_DRIFT_RATE_MAX * elapsed_s
        what = "rose" if expect_rise else "fell"
        fast_enough = signed >= WATER_MOVED_RATE
        beats_drift = abs(d_raw) >= drift_budget
        if fast_enough and beats_drift:
            return True, ("water MOVED: the level %s %.0f counts during a "
                          "%.1fs pump (%.0f counts/s, %.0fx the idle drift "
                          "ceiling), which also beats the %.0f counts drift "
                          "could have added over the %.1fs call"
                          % (what, abs(d_raw), pump_s, abs(rate),
                             abs(rate) / IDLE_DRIFT_RATE_MAX,
                             drift_budget, elapsed_s))
        if fast_enough and not beats_drift:
            return False, ("INCONCLUSIVE: %+.0f counts is pump-like as a rate "
                           "(%.0f counts/s over the %.1fs pump) but no bigger "
                           "than the %.0f counts idle drift could have added "
                           "over the %.1fs call. Pump for longer to separate "
                           "them - do NOT read this as a dry source."
                           % (d_raw, abs(rate), pump_s, drift_budget,
                              elapsed_s))
        return False, ("NO water movement detected: %+.0f counts over a %.1fs "
                       "pump is only %.0f counts/s, inside the idle drift "
                       "band, so the sensor cannot tell this from doing "
                       "nothing. Check the source is attached and the pump is "
                       "primed before running it again."
                       % (d_raw, pump_s, rate))

    def _refill(self, req, res):
        """Run the refill pump for a bounded time, then report what changed.

        Timed rather than level-targeted - see the module docstring. The board
        holds the deadman, so the pump stops on its own even if this node dies
        between the command and the stop.
        """
        ms = int(self.get_parameter("refill_ms").value)
        ms = max(200, min(ms, REFILL_MS_MAX))
        before = self.status()
        if before is None:
            res.success = False
            res.message = "waterd is not answering - refusing to command a pump"
            return res
        if before.get("fault"):
            res.success = False
            res.message = ("board is faulted (%s) - CLEAR it first"
                           % before["fault"])
            return res

        self.get_logger().info("refill: REFILL:%d (level now %s%%)"
                               % (ms, before.get("pct")))
        lvl0 = self._level()
        t_start = time.time()
        try:
            sent = self._post("/cmd?c=REFILL%%3A%d" % ms)
        except Exception as e:
            res.success = False
            res.message = "waterd refused the command: %s" % e
            return res

        # wait out the deadman, then look
        end = threading.Event()
        end.wait(ms / 1000.0 + 1.5)
        after = self.status() or {}
        lvl1 = self._level()
        # Two intervals: water moves only while the pump runs, but drift
        # accumulates across the whole call. See _verdict.
        pump_s = ms / 1000.0
        elapsed_s = max(0.1, time.time() - t_start)
        d_raw = None if (lvl0 is None or lvl1 is None) else (lvl1 - lvl0)
        moved, verdict = self._verdict(d_raw, pump_s, elapsed_s,
                                       expect_rise=True)
        res.success = True
        res.message = ("ran the refill pump for %dms. %s (raw %s -> %s, "
                       "waterd: %s)"
                       % (ms, verdict,
                          "?" if lvl0 is None else "%.0f" % lvl0,
                          "?" if lvl1 is None else "%.0f" % lvl1,
                          json.dumps(sent)[:60]))
        if moved is False:
            self.get_logger().warn(res.message)
        else:
            self.get_logger().info(res.message)
        return res

    def _spray(self, req, res):
        ms = int(self.get_parameter("spray_ms").value)
        ms = max(200, min(ms, SPRAY_MS_MAX))
        before = self.status()
        if before is None:
            res.success = False
            res.message = "waterd is not answering - refusing to command a pump"
            return res
        try:
            self._post("/spray?ms=%d" % ms)
        except Exception as e:
            res.success = False
            res.message = "waterd refused the spray: %s" % e
            return res
        end = threading.Event()
        end.wait(ms / 1000.0 + 1.5)
        after = self.status() or {}
        res.success = True
        res.message = ("sprayed %dms. level %s%% -> %s%% (raw %s -> %s)"
                       % (ms, before.get("pct"), after.get("pct"),
                          before.get("raw"), after.get("raw")))
        self.get_logger().info(res.message)
        return res

    def _stop(self, req, res):
        try:
            r = self._post("/stop")
            res.success = True
            res.message = "stopped both pumps: %s" % json.dumps(r)[:80]
        except Exception as e:
            res.success = False
            res.message = "could not stop: %s" % e
        self.get_logger().info(res.message)
        return res


def main():
    rclpy.init()
    n = WaterService()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            n._post("/stop")
        except Exception:
            pass
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
