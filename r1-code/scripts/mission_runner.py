#!/usr/bin/env python3
"""Mission runner: let the operator trigger M3 from Cortex, never a shell.

Subscribes (std_msgs/Empty), reachable from the Cortex panel over rosbridge:
    /fpms/run_m3    -> launch `m3_pursuit M3 --go` (one at a time)
    /fpms/stop      -> kill the running mission AND flood zero /cmd_vel (~/stop)

Publishes:
    /fpms/mission_state (std_msgs/String)  idle | running | stopping, @1 Hz

This is the ONLY thing that starts a drive, and it is driven by a topic the
operator controls - Claude never runs the mission. The X1 driver's 0.6 s
/cmd_vel watchdog and m3_pursuit's zero-on-exit mean a killed mission always
coasts to a stop.
"""
import os
import signal
import subprocess
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger

PURSUIT = os.path.expanduser('~/m3-pursuit')
STOP = os.path.expanduser('~/stop')


class Runner(Node):
    def __init__(self):
        super().__init__('mission_runner')
        self.proc = None
        self.lock = threading.Lock()
        # SERVICES AS WELL AS TOPICS, and the services are the path a browser
        # uses. Ported from Rover 2 2026-10-19, whose dashboard says it plainly:
        # a rosbridge client_topic_whitelist that forbids publishing means
        # "subscribe to them is accepted with NO error and then delivers
        # nothing forever - a silent failure that looks exactly like a dead
        # topic. So this page never asks for them. Commands go through the
        # /fpms/* SERVICES, which is the path the whitelist was written to
        # allow."
        #
        # A service also answers. A published Empty is fire-and-forget: the UI
        # cannot tell "accepted" from "rosbridge dropped it" from "the node is
        # dead", which is the same class of silence. Trigger returns
        # success+message, so a refusal ("a mission is already running")
        # reaches the operator instead of looking like a dead button.
        #
        # The TOPICS STAY so the existing Cortex panel keeps working unchanged.
        self.create_service(Trigger, '/fpms/svc/run_m3', self.svc_run)
        self.create_service(Trigger, '/fpms/svc/stop', self.svc_stop)
        self.create_subscription(Empty, '/fpms/run_m3', self.on_run, 10)
        self.create_subscription(Empty, '/fpms/stop', self.on_stop, 10)
        self.state_pub = self.create_publisher(String, '/fpms/mission_state', 10)
        self.create_timer(1.0, self.tick)
        self.get_logger().info('mission_runner up: /fpms/run_m3, /fpms/stop')

    def _running(self):
        return self.proc is not None and self.proc.poll() is None

    def on_run(self, _msg):
        with self.lock:
            if self._running():
                self.get_logger().warn('run_m3 ignored: a mission is already running')
                return
            self.get_logger().warn('RUN M3 requested -> launching ~/m3-pursuit M3 --go')
            self.proc = subprocess.Popen(
                ['python3', PURSUIT, 'M3', '--go'],
                stdout=open('/tmp/m3_run.log', 'w'), stderr=subprocess.STDOUT,
                start_new_session=True)

    def svc_run(self, _req, resp):
        """Run M3. Refuses, with a reason, rather than silently doing nothing."""
        with self.lock:
            if self._running():
                resp.success = False
                resp.message = 'a mission is already running'
                self.get_logger().warn('svc run_m3 refused: already running')
                return resp
        self.on_run(None)
        with self.lock:
            ok = self._running()
        resp.success = bool(ok)
        resp.message = ('launched ~/m3-pursuit M3 --go' if ok
                        else 'launch did not start - see /tmp/m3_run.log')
        return resp

    def svc_stop(self, _req, resp):
        """Stop. ALWAYS allowed, never refused - stopping must never be the
        harder path (Rover 2's dashboard_server.py says exactly this about its
        own /api/run/stop)."""
        self.on_stop(None)
        resp.success = True
        resp.message = 'mission killed and zero /cmd_vel flooded'
        return resp

    def on_stop(self, _msg):
        self.get_logger().warn('STOP requested')
        if self._running():
            try:
                os.killpg(os.getpgid(self.proc.pid), signal.SIGINT)  # clean zero-on-exit
            except Exception:
                pass
        # backstop: flood zero /cmd_vel regardless
        try:
            subprocess.Popen(['python3', STOP], start_new_session=True)
        except Exception as e:
            self.get_logger().error('stop helper failed: %s' % e)

    def tick(self):
        m = String()
        m.data = 'running' if self._running() else 'idle'
        self.state_pub.publish(m)


def main():
    rclpy.init()
    n = Runner()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
