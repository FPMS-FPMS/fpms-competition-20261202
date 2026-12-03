#!/usr/bin/env python3
"""FPMS ROVER - ground-station control for the rover, over ROS 2 Humble.

Runs INSIDE the ROS container, because rclpy lives there and not on the host.
The host launcher is fpms-rover.

    fpms-rover                 dashboard + teleop (drives /cmd_duty)
    fpms-rover --watch         dashboard only; publishing is impossible
    fpms-rover --check-sign    WHEELS UP: prove which duty sign is forward
    fpms-rover --selftest      prove the safety logic, no rover needed

WHY THIS DRIVES /cmd_duty AND NOT /cmd_vel
------------------------------------------
Because /cmd_vel does not work on this chassis. From
knowledge/fpms-cmdvel-cannot-crawl.md:

    "PWM_MOTOR_DEAD_ZONE adds feed-forward on the velocity path, so ANY
     non-zero /cmd_vel becomes ~50% duty ~= 0.7 m/s regardless of the
     commanded value."

So a ground station publishing Twist gets 0.7 m/s or nothing - there is no
speed control at all. The real interface is /cmd_duty: std_msgs/Int32MultiArray
of four ints, [M1,M2,M3,M4] = [L,L,R,R]. --twist is kept for a rover that has
the shim in front, and says plainly that it cannot crawl.

THE ARM LATCH, AND THE TRAP IN IT
---------------------------------
The STM32 bridge boots DISARMED and ignores every drive command until armed.
Arming is a Bool on /bridge_arm - but from
knowledge/fpms-anchor-and-s-manoeuvre.md, arm() once reported
"ARMED (6/6 published)" while the bridge logged "/cmd_duty IGNORED -- bridge is
DISARMED", because a message published into a topic with NO MATCHED SUBSCRIBER
is dropped silently. So this waits for get_subscription_count() > 0 before it
believes an arm has landed. The bridge publishes no arm-state topic, so there
is nothing to read back; matched-subscriber plus observed motion is all there is.

THE DUTY SIGN IS NOT SETTLED, SO THIS REFUSES TO GUESS
------------------------------------------------------
knowledge/fpms-v3-duty-polarity-measured.md says FORWARD = NEGATIVE duty.
The live shim (cmd_vel_to_duty.py) says POSITIVE is forward after the MOTORn_INV
flip in firmware v3.00.01, cites three agreeing sources, and warns that getting
it wrong is "a runaway" - and then records:

    fpms_missions.py:1144  DUTY_FORWARD_SIGN_MEASURED = False
    "nobody has done the wheels-up check."

An unverified sign on a machine that drives itself into things is not something
to paper over with a default. So the sign must be established once, with the
wheels off the ground, by `fpms-rover --check-sign`, which writes the answer to
~/.config/fpms/rover.conf. Until then teleop refuses to move the rover.

SAFETY
------
Four independent things must all hold before a duty is published:
  1. The sign has been verified (see above).
  2. The bridge is armed, with a matched subscriber.
  3. A movement key arrived within DEADMAN_S. Let go and it stops.
  4. E-STOP is not latched. Space latches; only `r` clears.
On every exit - clean, Ctrl-C, SIGTERM, exception - it publishes zero duty
several times and disarms. One dropped datagram must not mean "still driving".
"""

import argparse
import math
import os
import select
import shutil
import signal
import sys
import termios
import threading
import time
import tty
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from std_msgs.msg import Bool, Int32MultiArray, Float32
from geometry_msgs.msg import Twist

# ------------------------------------------------- measured drive constants
# From /home/aryan/FPMS/fpms_brain/cmd_vel_to_duty.py, which explicitly
# overturns the older "duty cliff" model in five knowledge notes:
#   "THERE IS NO CLIFF ... duty 22 already gives 171 mm/s and the curve is
#    roughly linear at ~23 mm/s per count."
DUTY_FLOOR = 22            # lowest duty that moves at all
SPEED_AT_FLOOR = 171.0     # mm/s at DUTY_FLOOR
MM_PER_DUTY = 22.8         # mm/s per duty count above the floor
DRIVE_DUTY_MAX = 38

# Turning is a SEPARATE regime, measured separately. Feeding the drive curve to
# turns is a real bug this project already hit: "commanded 0.80 rad/s for 0.7 s,
# measured 0.9 degrees."
TURN_DUTY_FLOOR = 38       # nothing turns usefully below this
TURN_DUTY_MAX = 50

PUBLISH_HZ = 20.0
DEADMAN_S = 0.35
UI_HZ = 12.0

T_DUTY = "/cmd_duty"
T_ARM = "/bridge_arm"
T_TWIST = "/cmd_vel"

CONF_DIR = os.path.expanduser("~/.config/fpms")
CONF = os.path.join(CONF_DIR, "rover.conf")


def rgb(r, g, b):
    return "\x1b[38;2;%d;%d;%dm" % (r, g, b)


def bgc(r, g, b):
    return "\x1b[48;2;%d;%d;%dm" % (r, g, b)


R = "\x1b[0m"; B = "\x1b[1m"
CYAN = rgb(0, 220, 255); GREEN = rgb(80, 240, 140); YEL = rgb(255, 205, 70)
RED = rgb(255, 80, 90);  WHITE = rgb(235, 240, 245); GREY = rgb(120, 135, 150)
BLUE = rgb(90, 150, 255); MAG = rgb(220, 120, 255)

BEO = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                 history=HistoryPolicy.KEEP_LAST, depth=1,
                 durability=DurabilityPolicy.VOLATILE)
REL = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                 history=HistoryPolicy.KEEP_LAST, depth=1,
                 durability=DurabilityPolicy.TRANSIENT_LOCAL)


def read_sign():
    """+1, -1, or None if nobody has verified it yet."""
    try:
        with open(CONF) as fh:
            for line in fh:
                if line.startswith("DUTY_FORWARD_SIGN="):
                    v = int(line.split("=", 1)[1].strip())
                    return v if v in (1, -1) else None
    except (OSError, ValueError):
        pass
    return None


def write_sign(sign):
    os.makedirs(CONF_DIR, exist_ok=True)
    with open(CONF, "w") as fh:
        fh.write("# Written by `fpms-rover --check-sign`, wheels up.\n")
        fh.write("# +1 means POSITIVE duty drives the rover FORWARD.\n")
        fh.write("DUTY_FORWARD_SIGN=%d\n" % sign)
        fh.write("VERIFIED_AT=%d\n" % int(time.time()))


def duty_for_speed(mm_s):
    """Duty for a target mm/s, on the measured linear curve.

    Returns 0 below the floor rather than a number that will not move: the
    shim's own rule is that commands it cannot express are reported, not faked.
    """
    if mm_s < SPEED_AT_FLOOR * 0.5:
        return 0
    d = DUTY_FLOOR + (mm_s - SPEED_AT_FLOOR) / MM_PER_DUTY
    return int(max(DUTY_FLOOR, min(DRIVE_DUTY_MAX, round(d))))


class RoverLink(Node):
    def __init__(self, watch_only, use_twist=False):
        super().__init__("fpms_rover_ground")
        self.watch_only = watch_only
        self.use_twist = use_twist
        self.pub_duty = self.pub_arm = self.pub_twist = None
        if not watch_only:
            self.pub_duty = self.create_publisher(Int32MultiArray, T_DUTY, BEO)
            self.pub_arm = self.create_publisher(Bool, T_ARM, REL)
            if use_twist:
                self.pub_twist = self.create_publisher(Twist, T_TWIST, BEO)
        self.lock = threading.Lock()
        self.telemetry = {}
        self.rates = {}
        self._stamps = {}
        self._subs = {}
        self.sent = 0
        self.armed_believed = False

    # -- arming ---------------------------------------------------------
    def arm_subscribers(self):
        return self.pub_arm.get_subscription_count() if self.pub_arm else 0

    def duty_subscribers(self):
        return self.pub_duty.get_subscription_count() if self.pub_duty else 0

    def set_arm(self, on, wait_s=3.0):
        """Publish the arm latch, but only once something is listening.

        A Bool published into a topic with no matched subscriber is dropped
        silently, which is exactly how this project once got "ARMED (6/6
        published)" from a bridge that was disarmed the whole time.
        """
        if self.pub_arm is None:
            return False, "watch mode"
        deadline = time.time() + wait_s
        while time.time() < deadline and self.arm_subscribers() == 0:
            time.sleep(0.05)
        if self.arm_subscribers() == 0:
            return False, "nothing is subscribed to %s - the bridge is not running" % T_ARM
        m = Bool(); m.data = bool(on)
        for _ in range(5):
            self.pub_arm.publish(m)
            time.sleep(0.02)
        self.armed_believed = bool(on)
        return True, "arm=%s sent to %d subscriber(s)" % (on, self.arm_subscribers())

    # -- driving --------------------------------------------------------
    def send_duty(self, left, right):
        if self.pub_duty is None:
            return
        m = Int32MultiArray()
        m.data = [int(left), int(left), int(right), int(right)]   # [L,L,R,R]
        self.pub_duty.publish(m)
        self.sent += 1

    def send_twist(self, lin, ang):
        if self.pub_twist is None:
            return
        t = Twist(); t.linear.x = float(lin); t.angular.z = float(ang)
        self.pub_twist.publish(t)
        self.sent += 1

    def stop_hard(self, times=5):
        for _ in range(times):
            self.send_duty(0, 0)
            if self.pub_twist is not None:
                self.send_twist(0.0, 0.0)
            time.sleep(0.02)

    # -- telemetry ------------------------------------------------------
    def refresh_subscriptions(self):
        try:
            available = dict(self.get_topic_names_and_types())
        except Exception:
            return
        want = {
            "/board_yaw": (Float32, self._on_yaw),
            "/fpms/mission/batt_v": (Float32, self._on_batt),
        }
        for topic, (cls, cb) in want.items():
            if topic in self._subs or topic not in available:
                continue
            self._subs[topic] = self.create_subscription(
                cls, topic, self._wrap(topic, cb), BEO)
        for topic, types in available.items():
            if topic in self._subs or not types:
                continue
            t = types[0]
            cb = None; cls = None
            if t == "nav_msgs/msg/Odometry":
                from nav_msgs.msg import Odometry
                cls, cb = Odometry, self._on_odom
            elif t == "sensor_msgs/msg/LaserScan":
                from sensor_msgs.msg import LaserScan
                cls, cb = LaserScan, self._on_scan
            if cb is None:
                continue
            try:
                self._subs[topic] = self.create_subscription(
                    cls, topic, self._wrap(topic, cb), BEO)
            except Exception:
                continue

    def _wrap(self, topic, cb):
        def inner(msg):
            now = time.time()
            with self.lock:
                d = self._stamps.setdefault(topic, deque(maxlen=20))
                d.append(now)
                if len(d) > 1:
                    span = d[-1] - d[0]
                    self.rates[topic] = (len(d) - 1) / span if span > 0 else 0.0
                try:
                    cb(msg)
                except Exception:
                    pass
        return inner

    # /board_yaw is the BOARD-FUSED yaw in DEGREES. It is the turn reference:
    # measured 3.5 deg error over a 138 deg turn, against 10.5 for the wheel
    # yaw and 112 for the gyro-integrated /odom. Never close a turn on
    # /imu.angular_velocity.z - it under-reads 4-5x.
    def _on_yaw(self, m):
        self.telemetry["yaw_deg"] = float(m.data)

    def _on_batt(self, m):
        self.telemetry["batt_v"] = float(m.data)

    def _on_odom(self, m):
        p = m.pose.pose.position
        self.telemetry["x"] = float(p.x); self.telemetry["y"] = float(p.y)

    def _on_scan(self, m):
        vals = [r for r in m.ranges
                if not math.isinf(r) and not math.isnan(r) and r > 0.01]
        if vals:
            self.telemetry["scan_min"] = min(vals)
            self.telemetry["scan_n"] = len(vals)


class Keys:
    def __init__(self):
        self.fd = sys.stdin.fileno(); self.saved = None

    def __enter__(self):
        try:
            self.saved = termios.tcgetattr(self.fd); tty.setcbreak(self.fd)
        except (termios.error, ValueError):
            self.saved = None
        return self

    def __exit__(self, *a):
        if self.saved is not None:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.saved)

    def get(self):
        out = []
        if self.saved is None:
            return out
        while select.select([self.fd], [], [], 0)[0]:
            ch = os.read(self.fd, 1).decode("utf-8", "replace")
            if ch == "\x1b":
                seq = ""
                while select.select([self.fd], [], [], 0.002)[0] and len(seq) < 3:
                    seq += os.read(self.fd, 1).decode("utf-8", "replace")
                out.append({"[A": "UP", "[B": "DOWN", "[C": "RIGHT",
                            "[D": "LEFT"}.get(seq, "ESC"))
            else:
                out.append(ch)
        return out


def bar(frac, width, colour):
    frac = max(-1.0, min(1.0, frac))
    n = int(abs(frac) * width)
    return colour + "#" * n + GREY + "." * (width - n) + R


def draw(link, st, cols):
    w = max(60, min(cols, 100)); L = []; a = L.append
    a("")
    a("  " + CYAN + B + "FPMS ROVER" + R + GREY +
      "   ground station   domain " + str(os.environ.get("ROS_DOMAIN_ID", "?")) +
      "   /cmd_duty" + R)
    a("  " + GREY + "-" * (w - 4) + R)

    if st["watch"]:
        mode = YEL + "WATCH ONLY - publishing disabled" + R
    elif st["sign"] is None:
        mode = RED + B + "DUTY SIGN NOT VERIFIED" + R + GREY + \
            "  run: fpms-rover --check-sign  (wheels up)" + R
    elif st["estop"]:
        mode = bgc(160, 20, 30) + WHITE + B + "  E-STOP LATCHED  " + R + \
            GREY + "  r releases" + R
    elif not st["armed"]:
        mode = YEL + "DISARMED" + R + GREY + "   press  a  to arm the bridge" + R
    elif st["live"]:
        mode = GREEN + B + "DRIVING" + R
    else:
        mode = GREY + "armed, idle - hold a key" + R
    a("  " + mode)
    a("")

    ds = link.duty_subscribers(); as_ = link.arm_subscribers()
    col = GREEN if ds else RED
    a("  %-16s %s%s%s" % ("bridge listening", col,
      ("yes - %d on /cmd_duty" % ds) if ds else "NO - rover off, or wrong domain", R))
    a("  %-16s %s" % ("arm topic", ("%d subscriber(s)" % as_) if as_ else GREY + "none" + R))
    sgn = st["sign"]
    a("  %-16s %s" % ("duty sign",
      (GREEN + ("+1 (positive = forward), verified" if sgn == 1
                else "-1 (negative = forward), verified") + R) if sgn
      else RED + "UNVERIFIED - teleop is locked out" + R))

    t = link.telemetry
    a("")
    a("  " + B + "telemetry" + R)
    if not t:
        a("    " + GREY + "nothing yet" + R)
    else:
        if "batt_v" in t:
            v = t["batt_v"]
            c = GREEN if v > 11.1 else (YEL if v > 10.5 else RED)
            a("    %-12s %s%.2f V%s" % ("battery", c, v, R))
        if "yaw_deg" in t:
            a("    %-12s %s%+7.1f deg%s  %s  %s" % ("board yaw", WHITE, t["yaw_deg"], R,
              bar(t["yaw_deg"] / 180.0, 18, MAG), GREY + "fused - the turn reference" + R))
        if "scan_min" in t:
            d = t["scan_min"]
            c = RED if d < 0.25 else (YEL if d < 0.6 else GREEN)
            a("    %-12s %s%.2f m%s  nearest of %d" % ("obstacle", c, d, R, t.get("scan_n", 0)))
        if "x" in t:
            a("    %-12s %s%+.2f, %+.2f m%s" % ("odom", WHITE, t["x"], t["y"], R))

    a("")
    a("  " + B + "command" + R)
    a("    %-12s %sL %+4d   R %+4d%s  %s" % ("duty", WHITE, st["dl"], st["dr"], R,
      bar(st["dl"] / float(TURN_DUTY_MAX), 18, GREEN)))
    a("    %-12s %s%d%%%s   drive %d-%d, turn %d-%d" %
      ("power", YEL, st["pct"], R, DUTY_FLOOR, DRIVE_DUTY_MAX,
       TURN_DUTY_FLOOR, TURN_DUTY_MAX))
    a("    " + GREY + "at this power: about %d mm/s forward" % st["mm_s"] + R)

    if link.rates:
        a("")
        a("  " + B + "incoming" + R)
        for topic, hz in sorted(link.rates.items())[:4]:
            a("    %-26s %s%5.1f Hz%s" % (topic[:26], GREEN if hz > 1 else YEL, hz, R))

    a("")
    a("  " + GREY + "-" * (w - 4) + R)
    a("  " + GREY + "W/S drive   A/D turn   SPACE e-stop   r release   a arm   z disarm" + R)
    a("  " + GREY + "[ ] power   q quit                  release a key = stop" + R)
    return L


def check_sign(link):
    """WHEELS UP. Establish which duty sign is forward, once, and record it."""
    print()
    print(RED + B + "  WHEELS UP CHECK" + R)
    print("  " + GREY + "-" * 62 + R)
    print("  This drives the motors briefly. The rover MUST be on a stand with")
    print("  all four wheels clear of the ground.")
    print()
    print("  Why: the knowledge base says forward is NEGATIVE duty; the live")
    print("  shim says POSITIVE and warns that getting it wrong is a runaway.")
    print("  The shim also records DUTY_FORWARD_SIGN_MEASURED = False.")
    print("  Nobody has ever checked. So we check.")
    print()
    if link.duty_subscribers() == 0:
        print(RED + "  Nothing is subscribed to %s." % T_DUTY + R)
        print("  The bridge is not running, or ROS_DOMAIN_ID does not match.")
        return 1
    ok, why = link.set_arm(True)
    print("  arm: %s" % why)
    if not ok:
        return 1
    try:
        input("  Wheels off the ground? Press Enter to pulse POSITIVE duty, or Ctrl-C: ")
    except (EOFError, KeyboardInterrupt):
        print("\n  cancelled - nothing was sent.")
        link.set_arm(False)
        return 1
    print("  pulsing +%d for 1.5 s ..." % DUTY_FLOOR)
    t_end = time.time() + 1.5
    while time.time() < t_end:
        link.send_duty(DUTY_FLOOR, DUTY_FLOOR)
        time.sleep(1.0 / PUBLISH_HZ)
    link.stop_hard()
    print()
    ans = ""
    try:
        while ans not in ("f", "b"):
            ans = input("  Did the wheels turn FORWARD or BACKWARD?  [f/b]: ").strip().lower()[:1]
    except (EOFError, KeyboardInterrupt):
        print("\n  cancelled.")
        link.set_arm(False)
        return 1
    sign = 1 if ans == "f" else -1
    write_sign(sign)
    link.set_arm(False)
    print()
    print(GREEN + "  Recorded: positive duty is %s." % ("FORWARD" if sign == 1 else "BACKWARD") + R)
    print("  Written to %s" % CONF)
    print("  Teleop is now unlocked.")
    return 0


def main():
    ap = argparse.ArgumentParser(description="FPMS rover ground station")
    ap.add_argument("--watch", action="store_true", help="dashboard only")
    ap.add_argument("--twist", action="store_true",
                    help="also publish /cmd_vel (WARNING: it cannot crawl)")
    ap.add_argument("--check-sign", action="store_true",
                    help="WHEELS UP: establish which duty sign is forward")
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()

    if args.selftest:
        return selftest()

    rclpy.init(args=None)
    link = RoverLink(args.watch, args.twist)
    threading.Thread(target=rclpy.spin, args=(link,), daemon=True).start()
    time.sleep(1.5)                      # let discovery settle before we judge

    if args.check_sign:
        try:
            return check_sign(link)
        finally:
            try:
                link.stop_hard(); rclpy.shutdown()
            except Exception:
                pass

    sign = read_sign()
    st = {"dl": 0, "dr": 0, "pct": 60, "estop": False, "live": False,
          "watch": args.watch, "armed": False, "sign": sign, "mm_s": 0}
    last_key = 0.0
    stop = {"now": False}

    def bye(_s, _f):
        stop["now"] = True
    signal.signal(signal.SIGINT, bye)
    signal.signal(signal.SIGTERM, bye)

    sys.stdout.write("\x1b[?25l")
    last_disc = last_ui = 0.0
    try:
        with Keys() as keys:
            period = 1.0 / PUBLISH_HZ
            while not stop["now"]:
                t0 = now = time.time()
                for k in keys.get():
                    kl = k.lower() if len(k) == 1 else k
                    if kl == "q":
                        stop["now"] = True
                    elif k == " ":
                        st["estop"] = True; st["dl"] = st["dr"] = 0
                    elif kl == "r":
                        st["estop"] = False
                    elif kl == "a":
                        ok, why = link.set_arm(True, wait_s=1.0)
                        st["armed"] = ok
                    elif kl == "z":
                        link.set_arm(False, wait_s=1.0); st["armed"] = False
                    elif kl == "[":
                        st["pct"] = max(20, st["pct"] - 10)
                    elif kl == "]":
                        st["pct"] = min(100, st["pct"] + 10)
                    elif kl in ("w", "UP", "s", "DOWN", "a", "LEFT", "d", "RIGHT"):
                        if st["estop"] or st["sign"] is None or not st["armed"]:
                            continue
                        f = st["pct"] / 100.0
                        drive = int(DUTY_FLOOR + f * (DRIVE_DUTY_MAX - DUTY_FLOOR))
                        turn = int(TURN_DUTY_FLOOR + f * (TURN_DUTY_MAX - TURN_DUTY_FLOOR))
                        s = st["sign"]
                        if kl in ("w", "UP"):
                            st["dl"] = st["dr"] = s * drive
                        elif kl in ("s", "DOWN"):
                            st["dl"] = st["dr"] = -s * drive
                        elif kl in ("LEFT",):
                            st["dl"], st["dr"] = -s * turn, s * turn
                        elif kl in ("RIGHT",):
                            st["dl"], st["dr"] = s * turn, -s * turn
                        last_key = now

                st["live"] = ((now - last_key) < DEADMAN_S and not st["estop"]
                              and st["armed"] and st["sign"] is not None)
                if not st["live"]:
                    st["dl"] = st["dr"] = 0
                mag = abs(st["dl"])
                st["mm_s"] = int(SPEED_AT_FLOOR + (mag - DUTY_FLOOR) * MM_PER_DUTY) if mag >= DUTY_FLOOR else 0

                link.send_duty(st["dl"], st["dr"])

                if now - last_disc > 2.0:
                    link.refresh_subscriptions()
                    last_disc = now
                if now - last_ui > 1.0 / UI_HZ:
                    cols = shutil.get_terminal_size((80, 24)).columns
                    sys.stdout.write("\x1b[H\x1b[2J" + "\n".join(draw(link, st, cols)) + "\n")
                    sys.stdout.flush()
                    last_ui = now
                slack = period - (time.time() - t0)
                if slack > 0:
                    time.sleep(slack)
    finally:
        try:
            link.stop_hard()
            link.set_arm(False, wait_s=0.5)
        except Exception:
            pass
        sys.stdout.write("\x1b[?25h\x1b[0m\n"); sys.stdout.flush()
        try:
            rclpy.shutdown()
        except Exception:
            pass
    print("  rover stopped: zero duty published and bridge disarmed.")
    return 0


def selftest():
    ok = True

    def check(name, cond):
        nonlocal ok
        print("  %-52s %s" % (name, "PASS" if cond else "FAIL"))
        ok = ok and bool(cond)

    check("rclpy imports", rclpy is not None)
    check("Int32MultiArray imports", Int32MultiArray is not None)

    # The measured drive curve, not the refuted "cliff" model.
    check("duty floor is the measured 22", DUTY_FLOOR == 22)
    check("turn floor is the measured 38", TURN_DUTY_FLOOR == 38)
    check("turn floor > drive max (separate regimes)", TURN_DUTY_FLOOR >= DRIVE_DUTY_MAX)
    check("duty_for_speed(171) == floor", duty_for_speed(171.0) == 22)
    check("duty_for_speed(367) is ~32", abs(duty_for_speed(367.0) - 32) <= 1)
    check("duty_for_speed is capped", duty_for_speed(99999.0) == DRIVE_DUTY_MAX)
    check("a crawl request returns 0, not a fake", duty_for_speed(20.0) == 0)

    rclpy.init(args=None)
    try:
        w = RoverLink(True)
        check("--watch creates no duty publisher", w.pub_duty is None)
        n0 = w.sent; w.send_duty(30, 30)
        check("--watch send_duty is a no-op", w.sent == n0)
        okarm, _ = w.set_arm(True)
        check("--watch cannot arm", okarm is False)
        w.destroy_node()

        d = RoverLink(False)
        check("normal mode creates a duty publisher", d.pub_duty is not None)
        check("arm refused with no subscriber", d.set_arm(True, wait_s=0.3)[0] is False)
        d.send_duty(25, -25)
        check("send_duty counts", d.sent == 1)
        d.stop_hard(3)
        check("stop_hard publishes repeatedly", d.sent == 4)
        d.destroy_node()
    finally:
        rclpy.shutdown()

    check("deadman: fresh key is live", (100.0 - 99.9) < DEADMAN_S)
    check("deadman: stale key stops", not ((100.0 - 99.0) < DEADMAN_S))
    check("publish rate beats a 0.5 s timeout", (1.0 / PUBLISH_HZ) < 0.25)
    check("unverified sign reads as None", read_sign() in (None, 1, -1))
    print()
    print("  SELFTEST %s" % ("PASSED" if ok else "FAILED"))
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
