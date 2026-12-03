#!/usr/bin/env python3
"""A TRUE ROS 2 handshake between Rover 2 and the ground-station laptop.

    python3 handshake.py --role rover  --status /tmp/fpms_handshake.json
    python3 handshake.py --role laptop --status ~/.fpms_handshake.json

Native DDS (Humble, domain 20, the UDP-only FastDDS profile) - NOT rosbridge.
The same code runs on both sides.

Each side publishes a beacon on /fpms/handshake/<role> at 2 Hz carrying a
fresh random NONCE, and ECHOES the last nonce it heard from the other side.
A side declares CONNECTED only when a beacon from the other side echoes one
of ITS OWN recent nonces. That is proof of both directions at once - my
message reached you, and yours reached me - which "I can see your topics"
never is. Round trip = now - when that nonce was sent.

States: WAITING (nothing heard) -> CONNECTED (rtt) -> LOST (silent 5 s).
Every transition is logged; the current state is written atomically to
--status as JSON for dashboards.

It publishes no motion and subscribes to nothing that drives.
"""
import argparse, json, os, random, socket, time
import rclpy
import rclpy.executors
from rclpy.node import Node
from std_msgs.msg import String

LOST_S = 5.0
REJOIN_S = 60.0     # WAITING or LOST this long: exit so systemd starts a fresh process.
                    # 2026-10-26: after the 13:00 power-off the two sides never found each
                    # other again (3 h) - a fresh DDS participant on the rover fixed it
                    # at once. Restart=always brings it back in 3 s.
RATE_HZ = 2.0


class Handshake(Node):
    def __init__(self, role, status_path):
        super().__init__("fpms_handshake_" + role)
        self.role = role
        self.other = "laptop" if role == "rover" else "rover"
        self.status_path = os.path.expanduser(status_path)
        self.host = socket.gethostname()
        self.seq = 0
        self.sent = {}                    # nonce -> monotonic time sent
        self.heard = None                 # last nonce heard from the other side
        self.heard_at = None              # ...and when (monotonic)
        self.last_rx = None
        self.other_info = {}
        self.state = "WAITING"
        self.rtt_ms = None
        self.since = time.time()
        self.pub = self.create_publisher(String, "/fpms/handshake/" + role, 10)
        self.create_subscription(String, "/fpms/handshake/" + self.other, self._rx, 10)
        self.create_timer(1.0 / RATE_HZ, self._tx)
        self.create_timer(1.0, self._check)
        self._say("up as %s on %s, domain %s - waiting for the %s"
                  % (role, self.host, os.environ.get("ROS_DOMAIN_ID", "0"), self.other))
        self._write()

    def _say(self, msg):
        self.get_logger().info(msg)

    def _tx(self):
        self.seq += 1
        nonce = "%08x" % random.getrandbits(32)
        now = time.monotonic()
        self.sent[nonce] = now
        for k in [k for k, t in self.sent.items() if now - t > 10.0]:
            del self.sent[k]
        self.pub.publish(String(data=json.dumps({
            "role": self.role, "host": self.host, "seq": self.seq,
            "nonce": nonce, "echo": self.heard, "t": time.time(),
            # how long we sat on their nonce before echoing it - the beacon
            # period, not the network. The other side subtracts it.
            "hold_ms": None if self.heard_at is None else round((time.monotonic() - self.heard_at) * 1000.0, 1),
            "state": self.state})))

    def _rx(self, m):
        try:
            b = json.loads(m.data)
        except Exception:
            return
        self.last_rx = time.monotonic()
        self.heard = b.get("nonce")
        self.heard_at = time.monotonic()
        self.other_info = {"host": b.get("host"), "seq": b.get("seq"), "their_state": b.get("state")}
        echo = b.get("echo")
        if echo in self.sent:
            total = (time.monotonic() - self.sent[echo]) * 1000.0
            self.rtt_ms = round(max(0.0, total - float(b.get("hold_ms") or 0.0)), 1)
            if self.state != "CONNECTED":
                self._set("CONNECTED", "HANDSHAKE OK with the %s (%s) - round trip %.1f ms, both directions proven"
                          % (self.other, b.get("host"), self.rtt_ms))

    def _check(self):
        if self.state == "CONNECTED" and (self.last_rx is None or time.monotonic() - self.last_rx > LOST_S):
            self._set("LOST", "LOST the %s - nothing for %.0f s; still trying" % (self.other, LOST_S))
        self._write()
        if self.state != "CONNECTED" and time.time() - self.since > REJOIN_S:
            self._say("%s for %.0f s - restarting to rejoin discovery" % (self.state, REJOIN_S))
            os._exit(3)

    def _set(self, st, msg):
        self.state, self.since = st, time.time()
        self._say(msg)
        self._write()

    def _write(self):
        d = {"role": self.role, "host": self.host, "state": self.state, "since": self.since,
             "rtt_ms": self.rtt_ms, "other": self.other, "other_info": self.other_info,
             "last_rx_age_s": None if self.last_rx is None else round(time.monotonic() - self.last_rx, 1),
             "updated": time.time()}
        try:
            tmp = self.status_path + ".tmp"
            with open(tmp, "w") as f:
                json.dump(d, f)
            os.replace(tmp, self.status_path)
        except Exception:
            pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--role", choices=["rover", "laptop"], required=True)
    ap.add_argument("--status", required=True)
    a = ap.parse_args()
    rclpy.init()
    n = Handshake(a.role, a.status)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass                              # systemd stop sends SIGTERM - quiet exit
    try:
        n.destroy_node()
        rclpy.shutdown()
    except Exception:
        pass


if __name__ == "__main__":
    main()
