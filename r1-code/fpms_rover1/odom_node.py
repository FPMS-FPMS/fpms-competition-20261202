#!/usr/bin/env python3
"""odom_node - where Rover 1 is, so the arena map can stay still while it moves.

WHY THIS INTEGRATES ENCODER COUNTS (changed 2026-10-09)
It used to integrate the board's own vx, because ticks-per-revolution, wheel
diameter and track width were all unmeasured. That reason is gone: a single
measured constant, COUNTS PER MILLIMETRE, replaces ticks-per-rev AND wheel
diameter for straight-line distance, and heading still comes from the fused
yaw, so track width is still not needed.

The board's vx had to go because it was measured WRONG. Commanded 0.15 m/s,
the board reported 0.15 m/s, and the rover covered ~1200 mm in 2 s - about
0.6 m/s, a 4-6x error. Integrating that number produced a pose that looked
like plausible drift and was actually a bad scale factor. Encoder counts are
the thing the wheels actually did.

counts_per_mm is a PARAMETER, not a literal, because the 6.06 default was
derived from an eyeballed "around 1200 mm". One tape-measured drive replaces
it with no code change:
    ros2 param set /odom_node counts_per_mm <value>

WHY YAW COMES FROM THE BOARD, NOT FROM INTEGRATING wz
The board publishes a FUSED attitude from its 9-axis IMU. Integrating an
angular rate accumulates error without bound; a fused yaw does not. So heading
is read, not accumulated - only x and y are integrated.

WHAT THIS IS NOT
This is dead reckoning. It drifts, it has no loop closure, and nothing corrects
it against the LiDAR. It is good for "the rover has moved about this far since
it started", not for "the rover is at this arena coordinate an hour later".
The covariances published say so rather than claiming precision.

FRAMES
    map   -> odom        static, from start_x/start_y/start_yaw. This is where
                         the rover was PLACED in arena coordinates; it is an
                         input, not something this node can discover.
    odom  -> base_link   the integrated motion.
"""

from __future__ import annotations

import json
import math
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from geometry_msgs.msg import TwistStamped, Vector3Stamped, TransformStamped, PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32MultiArray
from std_srvs.srv import Empty
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster

# Stop integrating below this. The board reads a clean zero at rest, but a
# threshold means a single noisy sample cannot walk the pose.
V_DEADBAND = 0.005          # m/s
STALE_AFTER = 1.0           # s without a velocity message = stop integrating

# Counts per millimetre. 4868.5 counts over a tape-measured 980 mm
# (2026-10-09). The previous 6.06 came from an eyeballed "around 1200 mm" and
# was 22% long. A 1244-count run called "around 200 mm" still implies 6.22, a
# 25% disagreement that is not yet settled - see drive_node for the reasoning.
# Still a parameter so the next measurement needs no edit.
DEFAULT_COUNTS_PER_MM = 4.968

# A positive pwm drives this chassis FORWARD and makes the counts FALL, so
# forward distance is the NEGATED count delta. Established by observation
# 2026-10-09 after getting the sign wrong twice.
ENC_SIGN = 1    # X1 driver encoders count OPPOSITE to the old yahboom_node (was -1)

# Per-sample sanity bound. At 24 Hz, 20000 counts is >3 m in 40 ms: that is an
# int32 wrap or a dropped frame, not motion. Such a sample is DISCARDED rather
# than integrated - a glitch must not teleport the pose.
MAX_COUNT_JUMP = 20000


# 2026-12-02 (M1 turned LEFT for a RIGHT turn at 14:11): the learned sign was lost by a STACK RESTART inside one
# power-up (locked -1 at 13:27, stack restarted 13:29 -> back to +1 -> the next first turn read mirrored for 0.3 s ->
# m3_pursuit called it WRONG WAY and flipped its drive into a real left turn). The lock is kept here for the rest of
# the power-up: /dev/shm is RAM (gone at power-off) and the boot id must match, so a new power-up learns afresh.
SIGN_FILE = '/dev/shm/fpms_att_yaw_sign.json'


def _boot_id():
    try:
        return open('/proc/sys/kernel/random/boot_id').read().strip()
    except OSError:
        return None


def yaw_to_quat(yaw: float):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class OdomNode(Node):
    def __init__(self):
        super().__init__('odom_node')
        # Where the rover was PLACED, in arena millimetres. Nothing can derive
        # this - it is where a human put the robot.
        self.declare_parameter('start_x_mm', 842.5)
        self.declare_parameter('start_y_mm', 157.5)
        self.declare_parameter('start_yaw_deg', 90.0)
        self.declare_parameter('counts_per_mm', DEFAULT_COUNTS_PER_MM)
        self.declare_parameter('publish_tf', True)
        # map->odom belongs to the LOCALISER. Leave this False whenever
        # slam_toolbox is running or both will publish the same edge and
        # TF consumers will see whichever landed last.
        self.declare_parameter('publish_map_to_odom', False)
        # THE BOARD'S FUSED YAW RUNS BACKWARDS. Measured 2026-10-14 by
        # commanding angular.z +0.90 for 1.0 s and reading three sources:
        #     raw LiDAR scan  +12.24 deg  (residual 0.087, confident)
        #     raw gyro-z       +9.74 deg
        #     /rover/attitude -10.86 deg  <-- right size, WRONG SIGN
        #
        # This matters far more than a dashboard digit, because odom->base_link
        # is slam_toolbox's MOTION PRIOR. Handing slam a prior that says "left"
        # while the scan says "right" made slam report turns BACKWARDS - the
        # operator's "the dashboard shows the reverse of whatever turn it
        # actually does" - and wrecked its position too: it claimed 222 mm of
        # drift during a pivot and placed a stationary rover at (-532, 156),
        # off the mat. That bad position is what tripped "keepout breached" and
        # stopped the drive phase before it moved.
        #
        # FIXED HERE, NOT AT THE SOURCE, deliberately. yahboom_node applies
        # gyro_z_corr -0.851 to the gyro RATE but nothing to the fused yaw, so
        # /rover/attitude is the odd one out and four nodes read it. drive_node
        # uses it in the DriveDistance/TurnTo action path, which demonstrably
        # works - it reversed onto HOME to 15 mm. Negating the topic would have
        # silently inverted that working path, which is precisely the
        # double-fix trap that caused the mirrored pivot in the first place.
        # So the correction is applied by the one consumer whose fault is
        # proven. If /rover/attitude is ever fixed at source, set this to +1.
        # NEW CHASSIS 2026-11-03: the board's fused yaw now runs the RIGHT way (gyro -25.8 for a real right
        # turn, operator saw it turn right, dashboard showed left). Old chassis needed -1.0.
        self.declare_parameter('att_yaw_sign', 1.0)
        self.declare_parameter('arena_tf_file',
                               '/home/ubuntu/.fpms_arena_tf.json')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')

        self.map_frame = self.get_parameter('map_frame').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.publish_tf = bool(self.get_parameter('publish_tf').value)

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(TwistStamped, 'rover/velocity', self.on_vel, qos)
        self.create_subscription(Vector3Stamped, 'rover/attitude', self.on_att, qos)
        # AUTO-SIGN (2026-11-03): the board yaw's direction is checked against the raw gyro every power-up.
        from sensor_msgs.msg import Imu as _Imu
        self.create_subscription(_Imu, '/imu/data_raw', self.on_imu, qos)
        self.gz, self.gz_t, self.att_prev = None, 0.0, None
        self.att_sign = float(self.get_parameter('att_yaw_sign').value)
        self.sign_bad = self.sign_good = 0
        self.sign_locked = False
        try:                                    # 2026-12-02: the sign learned earlier in THIS power-up (see SIGN_FILE)
            d = json.load(open(SIGN_FILE))
            if d.get('boot_id') and d.get('boot_id') == _boot_id() and d.get('sign') in (1, -1) and d.get('locked'):
                self.att_sign, self.sign_locked = float(d['sign']), True
                self.get_logger().info('board heading direction RESTORED for this power-up (att_yaw_sign %+.0f, '
                                       'learned %s) - a stack restart does not re-learn it'
                                       % (self.att_sign, time.strftime('%H:%M:%S', time.localtime(d.get('t', 0)))))
        except Exception:                       # noqa: BLE001 - no file / other power-up = learn as before
            pass
        self.create_subscription(Int32MultiArray, 'rover/encoders', self.on_enc, qos)

        self.pub_odom = self.create_publisher(Odometry, 'odom', 10)
        # Arena pose in millimetres, for the dashboard. The Cortex panel wants
        # arena mm, not metres in a TF tree it would have to walk itself.
        self.pub_arena = self.create_publisher(PoseStamped, 'rover/arena_pose', 10)
        self.tf = TransformBroadcaster(self) if self.publish_tf else None

        self.lock = threading.Lock()
        self.x = 0.0            # metres, in the odom frame
        self.y = 0.0
        self.yaw = 0.0          # radians, from the board
        self.yaw0 = None        # the board's yaw when we started
        self.have_yaw = False
        self.vx = self.vy = self.wz = 0.0
        self.last_v = 0.0
        self.last_int = None
        self.moved_m = 0.0
        # Encoder integration state.
        self.enc_prev = None        # per-wheel counts at the last sample
        self.enc_last = 0.0         # when that sample arrived
        self.enc_rejects = 0        # samples discarded by MAX_COUNT_JUMP
        self.enc_spread = 0.0       # max-min of the per-wheel deltas, counts
        self.v_enc = 0.0            # m/s from the encoders
        # The board's own vx, integrated ONLY so the 5 s log can show how far
        # it disagrees with the wheels. It drives nothing.
        self.board_m = 0.0

        # map -> odom is static: it is the placement, and it only changes on a
        # reset.
        self.static_tf = StaticTransformBroadcaster(self)
        if bool(self.get_parameter('publish_map_to_odom').value):
            self._publish_map_to_odom()
        # read the arena transform once; the planner uses the same file
        self._arena_tf = None
        self._arena_tf_mtime = None
        self._load_arena_tf()
        from tf2_ros import Buffer as _Buf, TransformListener as _TL
        self._tfbuf = _Buf()
        self._tfl = _TL(self._tfbuf, self)

        self.create_service(Empty, 'reset_odom', self.on_reset)
        self.create_timer(0.05, self.tick)          # 20 Hz
        self.create_timer(5.0, self._report)
        self.get_logger().info('odom node up (dead reckoning from the board)')

    # -- inputs ------------------------------------------------------------
    def on_vel(self, m: TwistStamped):
        with self.lock:
            self.vx = m.twist.linear.x
            self.vy = m.twist.linear.y
            self.wz = m.twist.angular.z
            self.last_v = time.time()

    def on_imu(self, m):
        self.gz, self.gz_t = m.angular_velocity.z, time.time()     # rad/s, + = LEFT (physical axis)

    def on_att(self, m: Vector3Stamped):
        with self.lock:
            a, now = m.vector.z, time.time()            # the board's fused yaw, RAW (rad)
            if self.yaw0 is None:
                self.yaw0 = a                           # RAW start yaw: heading is relative to it
            # AUTO-SIGN: while turning, does the board yaw move the same way as the gyro?
            if (self.att_prev is not None and not self.sign_locked and self.gz is not None
                    and now - self.gz_t < 0.3):
                d = math.atan2(math.sin(a - self.att_prev[0]), math.cos(a - self.att_prev[0]))
                dt = now - self.att_prev[1]
                if dt > 0 and abs(self.gz) > math.radians(8.0) and abs(d) / dt > math.radians(4.0):
                    if (self.att_sign * d > 0) == (self.gz > 0):
                        self.sign_good += 1
                        self.sign_bad = 0
                        if self.sign_good >= 5:
                            self.sign_locked = True
                            try:                # 2026-12-02: keep it for the rest of this power-up
                                with open(SIGN_FILE + '.tmp', 'w') as f:
                                    json.dump({'sign': int(self.att_sign), 'locked': True, 'boot_id': _boot_id(),
                                               't': time.time()}, f)
                                import os as _os
                                _os.replace(SIGN_FILE + '.tmp', SIGN_FILE)
                            except Exception as e:  # noqa: BLE001
                                self.get_logger().warning('could not keep the heading sign: %s' % e)
                            self.get_logger().info('board heading direction CONFIRMED against the gyro '
                                                   '(att_yaw_sign %+.0f) - locked for this power-up' % self.att_sign)
                    else:
                        self.sign_bad += 1
                        self.sign_good = 0
                        if self.sign_bad >= 3:
                            self.att_sign = -self.att_sign
                            self.sign_bad = 0
                            self.get_logger().warning('board heading ran BACKWARDS against the gyro - '
                                                      'att_yaw_sign flipped to %+.0f (heading mirrored to correct)'
                                                      % self.att_sign)
            self.att_prev = (a, now)
            y = self.att_sign * (a - self.yaw0)
            # Relative to the yaw at start, so odom begins at 0 as REP-105 wants.
            self.yaw = math.atan2(math.sin(y), math.cos(y))
            self.have_yaw = True

    def on_enc(self, m: Int32MultiArray):
        """Integrate wheel travel. This is what moves the pose."""
        vals = list(m.data)[:4]
        if len(vals) < 4:
            return
        now = time.time()
        with self.lock:
            prev, self.enc_prev = self.enc_prev, vals
            dt = now - self.enc_last
            self.enc_last = now
            if prev is None:
                return

            deltas = [a - b for a, b in zip(vals, prev)]
            if max(abs(d) for d in deltas) > MAX_COUNT_JUMP:
                self.enc_rejects += 1
                return
            self.enc_spread = float(max(deltas) - min(deltas))

            cpm = float(self.get_parameter('counts_per_mm').value)
            if cpm <= 0.0:
                return

            # Mean of four wheels. On a differential drive this is the right
            # scalar: a spin in place counter-rotates the sides and cancels to
            # zero translation. NOT yet verified against a measured spin.
            d_m = ENC_SIGN * (sum(deltas) / 4.0) / cpm / 1000.0
            self.v_enc = (d_m / dt) if dt > 1e-6 else 0.0
            if d_m == 0.0:
                return

            # Along the FUSED heading, not an integrated one.
            self.x += d_m * math.cos(self.yaw)
            self.y += d_m * math.sin(self.yaw)
            self.moved_m += abs(d_m)

    # -- integration -------------------------------------------------------
    def tick(self):
        """Publishing only. The encoders move the pose, in on_enc."""
        now = time.time()
        with self.lock:
            if self.last_int is None:
                self.last_int = now
                return
            dt = now - self.last_int
            self.last_int = now
            if (now - self.last_v) < STALE_AFTER and abs(self.vx) > V_DEADBAND:
                self.board_m += abs(self.vx) * dt
            x, y, yaw = self.x, self.y, self.yaw
        self._publish(x, y, yaw)

    def _publish(self, x, y, yaw):
        stamp = self.get_clock().now().to_msg()
        q = yaw_to_quat(yaw)

        o = Odometry()
        o.header.stamp = stamp
        o.header.frame_id = self.odom_frame
        o.child_frame_id = self.base_frame
        o.pose.pose.position.x = x
        o.pose.pose.position.y = y
        o.pose.pose.orientation.x, o.pose.pose.orientation.y, \
            o.pose.pose.orientation.z, o.pose.pose.orientation.w = q
        with self.lock:
            # Speed from the wheels. The board's vx is the number that was
            # wrong by 4-6x, so it does not go on /odom.
            o.twist.twist.linear.x = self.v_enc
            o.twist.twist.linear.y = 0.0
            o.twist.twist.angular.z = self.wz
        # Honest covariances. This is dead reckoning with no correction, so the
        # position terms are LARGE and grow in spirit even though a constant is
        # published. Yaw is better because it is fused, not integrated.
        big, ok = 0.25, 0.02
        o.pose.covariance[0] = big      # x
        o.pose.covariance[7] = big      # y
        o.pose.covariance[35] = ok      # yaw
        self.pub_odom.publish(o)

        if self.tf:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = x
            t.transform.translation.y = y
            t.transform.rotation.x, t.transform.rotation.y, \
                t.transform.rotation.z, t.transform.rotation.w = q
            self.tf.sendTransform(t)

        # Arena pose in MILLIMETRES for the dashboard.
        sx = float(self.get_parameter('start_x_mm').value)
        sy = float(self.get_parameter('start_y_mm').value)
        syaw = math.radians(float(self.get_parameter('start_yaw_deg').value))
        c, s = math.cos(syaw), math.sin(syaw)
        # PREFER TF. map->base_link is slam_toolbox's answer, corrected for
        # slip; start + odom is dead reckoning and cannot be. Taking it
        # through the same arena transform the planner uses means the
        # dashboard and the planner can never disagree about where the
        # rover is - which they silently did until 2026-10-11.
        self._load_arena_tf()
        ax = ay = None
        ayaw = syaw + yaw
        frame = 'arena_from_odom'
        if self._arena_tf is not None:
            try:
                tr = self._tfbuf.lookup_transform(
                    self.map_frame, self.base_frame, rclpy.time.Time())
                q_ = tr.transform.rotation
                mh = math.atan2(2.0*(q_.w*q_.z + q_.x*q_.y),
                                1.0 - 2.0*(q_.y*q_.y + q_.z*q_.z))
                dx_, dy_, th_ = self._arena_tf
                th_ = math.radians(th_)
                ci, si = math.cos(-th_), math.sin(-th_)
                ux = tr.transform.translation.x*1000.0 - dx_
                uy = tr.transform.translation.y*1000.0 - dy_
                ax = ci*ux - si*uy
                ay = si*ux + ci*uy
                ayaw = mh - th_
                frame = 'arena_from_tf'
            except Exception:
                ax = ay = None
        if ax is None:
            ax = sx + (x * c - y * s) * 1000.0
            ay = sy + (x * s + y * c) * 1000.0
        p = PoseStamped()
        p.header.stamp = stamp
        p.header.frame_id = frame
        p.pose.position.x = ax
        p.pose.position.y = ay
        aq = yaw_to_quat(ayaw)
        p.pose.orientation.x, p.pose.orientation.y, \
            p.pose.orientation.z, p.pose.orientation.w = aq
        self.pub_arena.publish(p)

    def _publish_map_to_odom(self):
        sx = float(self.get_parameter('start_x_mm').value) / 1000.0
        sy = float(self.get_parameter('start_y_mm').value) / 1000.0
        syaw = math.radians(float(self.get_parameter('start_yaw_deg').value))
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.map_frame
        t.child_frame_id = self.odom_frame
        t.transform.translation.x = sx
        t.transform.translation.y = sy
        q = yaw_to_quat(syaw)
        t.transform.rotation.x, t.transform.rotation.y, \
            t.transform.rotation.z, t.transform.rotation.w = q
        self.static_tf.sendTransform(t)

    def _load_arena_tf(self):
        """(Re)read the arena transform if it changed. RESET POSE rewrites it."""
        import json as _json
        import os as _os
        try:
            f = self.get_parameter('arena_tf_file').value
            m = _os.stat(f).st_mtime
            if m == self._arena_tf_mtime:
                return
            d = _json.load(open(f))
            self._arena_tf = (d['dx_mm'], d['dy_mm'], d['theta_deg'])
            self._arena_tf_mtime = m
            self.get_logger().info(
                'arena transform reloaded: dx %.0f dy %.0f theta %.1f'
                % self._arena_tf)
        except Exception:
            pass

    def on_reset(self, req, resp):
        with self.lock:
            self.x = self.y = 0.0
            self.yaw0 = None       # re-zero the heading on the next attitude
            self.moved_m = 0.0
            self.board_m = 0.0
            self.enc_prev = None   # next sample re-seeds; no phantom delta
            self.enc_rejects = 0
        self.get_logger().info('odometry reset to the start pose')
        return resp

    def _report(self):
        with self.lock:
            self.get_logger().info(
                f'odom x={self.x:+.3f} y={self.y:+.3f} yaw={math.degrees(self.yaw):+.1f}deg '
                f'travelled={self.moved_m:.3f}m (wheels) vs {self.board_m:.3f}m (board vx) '
                f'spread={self.enc_spread:.0f}cts rejects={self.enc_rejects}')


def main(args=None):
    rclpy.init(args=args)
    node = OdomNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
