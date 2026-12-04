#!/usr/bin/env python3
"""2026-12-04 R1 RAW-GYRO FALLBACK for m3_pursuit.py (operator: "make sure it NEVER refuses again", then "build the raw
gyro fallback too"). Applies on top of 610adbe5 (FUSED_WAIT_S 12 s). usage: patch_gyrofallback.py m3_pursuit.py"""
import sys

p = sys.argv[1]
s = open(p).read()
R = []

# 1. the wait constant: from the last fused sample (or the node's start), not from the turn's start
R.append((
    "FUSED_WAIT_S = 12.0          # 2026-12-04: odom_node segfaulted at boot -> no /odom -> every M1 refused its first turn.\n"
    "                             # The launch now RESPAWNS odom_node (back ~2 s, data ~4-7 s): a turn waits this long for it.\n",
    "FUSED_WAIT_S = 8.0           # 2026-12-04: odom_node segfaulted at boot -> no /odom -> every M1 refused its first turn.\n"
    "                             # The launch now RESPAWNS odom_node (back ~2 s, data ~4-7 s): a turn waits for it only until\n"
    "                             # FUSED_WAIT_S after its last sample (or this node's start), then turns on the RAW GYRO.\n"))

# 2. the integrated raw gyro (its own heading, independent of odom_node)
R.append((
    "        self.gz = 0.0           # rad/s, latest raw yaw rate\n"
    "        self.gz_t = 0.0\n",
    "        self.gz = 0.0           # rad/s, latest raw yaw rate\n"
    "        self.gz_t = 0.0\n"
    "        self.gyaw = 0.0         # 2026-12-04: the raw gyro INTEGRATED (deg, + = left) - the turns' heading with no /odom\n"
    "        self.node_t0 = time.time()\n"))
R.append((
    "    def _on_imu(self, m):\n"
    "        self.gz = float(m.angular_velocity.z)\n"
    "        self.gz_t = time.time()\n",
    "    def _on_imu(self, m):\n"
    "        t, gz = time.time(), float(m.angular_velocity.z)\n"
    "        if 0.0 < t - self.gz_t <= 0.5:          # trapezoid, only across a fresh gap (a stale gyro adds nothing)\n"
    "            self.gyaw += math.degrees(0.5 * (gz + self.gz) * (t - self.gz_t)) / GYRO_OVERREAD\n"
    "        self.gz = gz\n"
    "        self.gz_t = t\n"))
R.append((
    "    def gyro_dps(self):\n",
    "    def gyro_heading(self):\n"
    "        \"\"\"The raw gyro integrated (deg, + = left), or None if the gyro is stale. No absolute zero: only DIFFERENCES\n"
    "        mean anything. The turns' measure when /odom (odom_node) is gone (2026-12-04).\"\"\"\n"
    "        dt = time.time() - self.gz_t\n"
    "        if dt > 0.5:\n"
    "            return None\n"
    "        # the gyro is 10 Hz: carry the last rate forward between samples (at 90 deg/s a sample is 9 deg of lag)\n"
    "        return self.gyaw + math.degrees(self.gz) * min(dt, 0.12) / GYRO_OVERREAD\n"
    "\n"
    "    def gyro_dps(self):\n"))

# 3. run_in_turn: a dead gyro no longer refuses while the fused heading lives ...
R.append((
    "        while self.gyro_dps() is None and time.time() - t_g < 3.0:   # ~1.6 s in (RUN HOME's first turn refused)\n"
    "            time.sleep(0.05)\n"
    "        if self.gyro_dps() is None:\n"
    "            print('  turn: NO GYRO on %s - refusing to turn. A closed loop on '\n"
    "                  'the pose freezes mid-rotation; that is the 16-second '\n"
    "                  'runaway of 2026-10-19.' % GYRO_TOPIC)\n"
    "            self.stop()\n"
    "            return want, err0\n",
    "        while self.gyro_dps() is None and self.fused_yaw() is None and time.time() - t_g < 3.0:   # ~1.6 s in (RUN\n"
    "            time.sleep(0.05)                                                                       # HOME's first turn)\n"
    "        if self.gyro_dps() is None:\n"
    "            # 2026-12-04 (never refuse): the turn closes on the fused heading (/odom) - the raw gyro only cross-checks a\n"
    "            # mirrored heading. Without it a mirrored heading stops as WRONG WAY (safe). The turn refuses only when\n"
    "            # NOTHING measures it (no /odom either, below) - never on the pose: the 16-second runaway of 2026-10-19.\n"
    "            print('  turn: NO GYRO on %s - turning on the fused heading (/odom) alone' % GYRO_TOPIC, flush=True)\n"))

# ... and a dead /odom turns on the raw gyro instead of refusing
R.append((
    "        t_w = time.time()          # a fresh node may not have /odom yet: wait up to FUSED_WAIT_S (a respawning odom_node)\n"
    "        if self.fused_yaw() is None:\n"
    "            print('  turn: no fused heading on /odom yet - waiting up to %.0f s (odom_node restarts itself)' % FUSED_WAIT_S, flush=True)\n"
    "        while self.fused_yaw() is None and time.time() - t_w < FUSED_WAIT_S:\n"
    "            time.sleep(0.05)\n"
    "        y0 = self.fused_yaw()      # the turn is measured on the board's FUSED heading\n"
    "        if y0 is None:\n"
    "            print('  turn: NO FUSED HEADING on /odom - refusing to turn')\n"
    "            self.stop()\n"
    "            return want, err0\n"
    "        # ROVER 2's STRONGTURN (2026-11-15): bursts on the fused heading, no board PID, no drift hold, no lead\n"
    "        st = StrongTurnR1(self, lambda: (None if self.fused_yaw() is None else wrap(self.fused_yaw() - y0)), log=print)\n",
    "        # 2026-12-04 (operator: \"make sure it NEVER refuses again\" + \"build the raw gyro fallback too\"): odom_node\n"
    "        # segfaulted at boot, /odom was silent all day and every M1 refused right here. The launch now RESPAWNS it (data\n"
    "        # back ~4-7 s): wait for it only while it can still be coming back (FUSED_WAIT_S after its last sample, or after\n"
    "        # this node started - a long-dead /odom costs no wait), then close the turn on the RAW GYRO (/imu/data_raw from\n"
    "        # the driver, independent of odom_node). The LiDAR re-aim below corrects what the raw gyro misses.\n"
    "        dl = max(self.fyaw_t, self.node_t0) + FUSED_WAIT_S\n"
    "        if self.fused_yaw() is None and time.time() < dl:\n"
    "            print('  turn: no fused heading on /odom - waiting up to %.1f s for odom_node (it restarts itself)'\n"
    "                  % (dl - time.time()), flush=True)\n"
    "            while self.fused_yaw() is None and time.time() < dl:\n"
    "                time.sleep(0.05)\n"
    "        y0 = self.fused_yaw()      # the turn is measured on the board's FUSED heading\n"
    "        if y0 is not None:\n"
    "            meas = lambda: (None if self.fused_yaw() is None else wrap(self.fused_yaw() - y0))\n"
    "        else:\n"
    "            g0 = self.gyro_heading()\n"
    "            if g0 is None:\n"
    "                print('  turn: NO FUSED HEADING on /odom AND NO GYRO on %s - nothing can measure the turn, refusing'\n"
    "                      % GYRO_TOPIC, flush=True)\n"
    "                self.stop()\n"
    "                return want, err0\n"
    "            print('  turn: NO FUSED HEADING on /odom (odom_node down) - turning on the RAW GYRO instead (never refuse)',\n"
    "                  flush=True)\n"
    "            meas = lambda: (None if self.gyro_heading() is None else wrap(self.gyro_heading() - g0))\n"
    "        # ROVER 2's STRONGTURN (2026-11-15): bursts on the fused heading, no board PID, no drift hold, no lead\n"
    "        st = StrongTurnR1(self, meas, log=print)\n"))

# 4. micro turns: the same fallback
R.append((
    "def micro_turn(n, deg):\n"
    "    \"\"\"A small in-place turn closed on the board's fused heading (run_in_turn skips anything under RUN_IN_TOL).\"\"\"\n"
    "    y0 = n.fused_yaw()\n"
    "    if y0 is None or abs(deg) < 0.5:\n"
    "        return 0.0\n"
    "    tw = Twist()\n"
    "    tw.angular.z = 0.8 if deg > 0 else -0.8\n"
    "    t0 = time.time()\n"
    "    while time.time() - t0 < 2.5:\n"
    "        y = n.fused_yaw()\n"
    "        if y is not None and abs(wrap(y - y0)) >= abs(deg) - MICRO_LEAD_DEG:\n"
    "            break\n"
    "        n.pub.publish(tw)\n"
    "        time.sleep(CMD_DT)\n"
    "    n.stop()\n"
    "    time.sleep(0.6)\n"
    "    y = n.fused_yaw()\n"
    "    return wrap(y - y0) if y is not None else 0.0\n",
    "def micro_turn(n, deg):\n"
    "    \"\"\"A small in-place turn closed on the board's fused heading (run_in_turn skips anything under RUN_IN_TOL); with no\n"
    "    /odom (odom_node down, 2026-12-04) on the integrated raw gyro instead.\"\"\"\n"
    "    hd = n.fused_yaw\n"
    "    if hd() is None and hasattr(n, 'gyro_heading'):\n"
    "        hd = n.gyro_heading\n"
    "    y0 = hd()\n"
    "    if y0 is None or abs(deg) < 0.5:\n"
    "        return 0.0\n"
    "    tw = Twist()\n"
    "    tw.angular.z = 0.8 if deg > 0 else -0.8\n"
    "    t0 = time.time()\n"
    "    while time.time() - t0 < 2.5:\n"
    "        y = hd()\n"
    "        if y is not None and abs(wrap(y - y0)) >= abs(deg) - MICRO_LEAD_DEG:\n"
    "            break\n"
    "        n.pub.publish(tw)\n"
    "        time.sleep(CMD_DT)\n"
    "    n.stop()\n"
    "    time.sleep(0.6)\n"
    "    y = hd()\n"
    "    return wrap(y - y0) if y is not None else 0.0\n"))

# 5. StrongTurnR1.by: small remainders go to micro turns on the gyro too (they were kicked as ~25 deg bursts)
R.append((
    "            if small and hasattr(self.n, 'fused_yaw') and self.n.fused_yaw() is not None:\n",
    "            if small and _micro_ok(self.n):\n"))
R.append((
    "                    and abs(rem - got) < ST_MICRO_RETRY_DEG and hasattr(self.n, 'fused_yaw') and self.n.fused_yaw() is not None:\n",
    "                    and abs(rem - got) < ST_MICRO_RETRY_DEG and _micro_ok(self.n):\n"))
R.append((
    "class StrongTurnR1:\n",
    "def _micro_ok(n):\n"
    "    \"\"\"micro_turn can measure: the fused heading, or (2026-12-04, no /odom) the integrated raw gyro.\"\"\"\n"
    "    if hasattr(n, 'fused_yaw') and n.fused_yaw() is not None:\n"
    "        return True\n"
    "    return hasattr(n, 'gyro_heading') and n.gyro_heading() is not None\n"
    "\n"
    "\n"
    "class StrongTurnR1:\n"))

for a, b in R:
    c = s.count(a)
    if c != 1:
        sys.exit("PATCH FAILED: %d matches for: %r" % (c, a[:80]))
    s = s.replace(a, b)
open(p, "w").write(s)
print("patched %d blocks" % len(R))
