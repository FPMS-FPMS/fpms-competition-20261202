"""rover1.launch.py - everything Rover 1 publishes, plus the bridge the UI uses.

  d500 scanner       LDROBOT's own driver by default (native ~501 rays);
                     lidar_driver:=builtin swaps in our d500_node instead
  thermal_node       the Thermal Master P1, as Image + temperature + stats
  yahboom_node       the STM32 board: IMU, attitude, battery, encoders. READ ONLY.
  odom_node          dead reckoning -> /odom, /rover/arena_pose, map->odom->base_link
  rosbridge_server   ws://<rover>:9090, which the FPMS Cortex panels connect
                     to directly from the browser

ROS_DOMAIN_ID is pinned to 21 by the systemd unit, not here, so a node started
by hand for debugging lands in the same domain as the service.

Humble only. A Jazzy/Iron/Kilted node on this network can crash the robot's
Humble nodes with std::bad_alloc.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    port = DeclareLaunchArgument(
        'port',
        default_value=('/dev/serial/by-id/'
                       'usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0'),
        description='LiDAR serial device. Use a by-id path: ttyUSBn reorders between boots.')

    frame_id = DeclareLaunchArgument(
        'frame_id', default_value='laser',
        description='TF frame the scan is stamped with.')

    # ---- scanner pose on the chassis -------------------------------------
    # base_link is taken at GROUND level, centred on the drive axle. That makes
    # the ground projection trivial and is what a 2D nav stack expects.
    #
    # THESE ARE NOT MEASURED ON ROVER 1 YET. The default below is LDROBOT's
    # example value, kept only so the transform tree is not broken. A wrong
    # z makes every obstacle appear at the wrong height; a wrong x rotates the
    # whole map about the wrong point and reads as drifting odometry.
    # Rover 2's numbers are a DIFFERENT chassis and must not be borrowed.
    #
    # Measure and pass:
    #   laser_z  ground -> the scan plane (the slot the laser exits, not the
    #            top of the casing)
    #   laser_x  drive-axle centre -> scanner, positive FORWARD
    #   laser_y  positive LEFT
    laser_z = DeclareLaunchArgument(
        'laser_z', default_value='0.18',
        description='UNMEASURED PLACEHOLDER: ground to the scan plane, metres')
    laser_x = DeclareLaunchArgument(
        'laser_x', default_value='0.0',
        description='drive-axle centre to scanner, +forward, metres')
    laser_y = DeclareLaunchArgument(
        'laser_y', default_value='0.0',
        description='drive-axle centre to scanner, +left, metres')
    # Rover 1 is BOTTOM-LEFT; Rover 2 is bottom-right at the mission stack's
    # HOME of 842.5. 1000 - 842.5 = 157.5 mirrors it across the arena, and
    # clears the 150 mm edge_keep with 7.5 mm to spare.
    start_x = DeclareLaunchArgument(
        'start_x_mm', default_value='223.0',
        description='where the rover was PLACED, arena mm (bottom-left)')
    start_y = DeclareLaunchArgument(
        'start_y_mm', default_value='316.0',
        description='where the rover was PLACED, arena mm')
    start_yaw = DeclareLaunchArgument(
        'start_yaw_deg', default_value='90.0',
        description='which way it was FACING when placed, degrees')

    laser_yaw = DeclareLaunchArgument(
        'laser_yaw', default_value='0.1062',
        description='scanner yaw vs the chassis, radians (0 = zero-degree ray points forward)')

    # WHICH SCANNER DRIVER
    # 'vendor' (default) is LDROBOT's own ldlidar_ros2 on the LD19 profile -
    # the D500 kit's STL-19P speaks that protocol. It publishes the scanner's
    # NATIVE resolution: angle_increment 0.0125 rad, ~501 rays per revolution,
    # which is 5000 measurements/s / 10 Hz. Our own d500_node bins to 360 and
    # throws that resolution away, so the vendor driver is strictly better for
    # anything that will do mapping.
    #
    # 'builtin' selects d500_node instead. It is kept because it is ours: it
    # reports CRC rejects and frame counts the vendor driver does not expose,
    # which is what diagnosed the link when the scanner was suspected. Use it
    # when you need to see whether the SERIAL LINK is healthy, not the map.
    driver = DeclareLaunchArgument(
        'lidar_driver', default_value='vendor',
        description="'vendor' (ldlidar_ros2, native resolution) or 'builtin' "
                    "(d500_node, exposes CRC/frame counters)")
    use_vendor = PythonExpression(["'", LaunchConfiguration('lidar_driver'), "' == 'vendor'"])

    d500_vendor = Node(
        condition=IfCondition(use_vendor),
        package='ldlidar_ros2',
        executable='ldlidar_ros2_node',
        name='d500_vendor',
        # 2026-11-03: the driver dies (abort) when the scanner's USB vanishes and never came
        # back - a re-plugged LiDAR then needed a full stack restart. Restart it instead.
        respawn=True,
        respawn_delay=5.0,
        output='screen',
        parameters=[{
            'product_name': 'LDLiDAR_LD19',
            'laser_scan_topic_name': 'scan',
            'point_cloud_2d_topic_name': 'pointcloud2d',
            'frame_id': 'base_laser',
            'port_name': LaunchConfiguration('port'),
            'serial_baudrate': 230400,
            'laser_scan_dir': True,
            'enable_angle_crop_func': False,
            'angle_crop_min': 135.0,
            'angle_crop_max': 225.0,
            'range_min': 0.02,
            'range_max': 12.0,
        }],
    )

    d500_tf = Node(
        condition=IfCondition(use_vendor),
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_link_to_base_laser',
        arguments=[LaunchConfiguration('laser_x'), LaunchConfiguration('laser_y'),
                   LaunchConfiguration('laser_z'), LaunchConfiguration('laser_yaw'),
                   '0', '0', 'base_link', 'base_laser'],
    )

    d500 = Node(
        condition=UnlessCondition(use_vendor),
        package='fpms_rover1',
        executable='d500_node',
        name='d500_node',
        output='screen',
        parameters=[{
            'port': LaunchConfiguration('port'),
            'frame_id': LaunchConfiguration('frame_id'),
            'baud': 230400,
            'range_min': 0.02,
            'range_max': 12.0,
            'invert': True,
        }],
    )

    thermal = Node(
        package='fpms_rover1',
        executable='thermal_node',
        name='thermal_node',
        output='screen',
        parameters=[{
            'model': 'p1',
            'frame_id': 'thermal',
            'publish_compressed': True,
            'max_fps': 9.0,
        }],
    )

    # SCAN RESAMPLER - slam_toolbox does not work without this.
    #
    # The LD19 emits a VARIABLE number of range readings per revolution
    # (measured 500, 501, 502, 503, 504, 505). slam_toolbox registers the
    # sensor from the first scan it sees and then REJECTS every scan whose
    # count differs:
    #     "LaserRangeScan contains 503 range readings, expected 502"
    # Over 595 scans only 64 were accepted - 89% dropped, silently.
    #
    # WHY THAT IS SO DANGEROUS: a dropped scan raises no error, slam_toolbox
    # simply republishes the previous pose. A frozen pose is indistinguishable
    # from a perfect one - repeated reads agree to 0.0 mm, which reads as
    # excellent precision. It invalidated a day of drift, turning-radius and
    # angular-sign measurements before being found.
    #
    # This republishes /scan on /scan_fixed at a fixed 500 points, by nearest
    # neighbour in angle (NOT interpolation - averaging two ranges across an
    # object edge invents a surface, and scan matchers are sensitive to that).
    # slam.yaml must set scan_topic: /scan_fixed.
    scan_fixer = Node(
        package='fpms_rover1',
        executable='scan_fixer',
        name='scan_fixer',
        output='screen',
    )

    # READ ONLY: no /cmd_vel subscriber and no motor write path exist in this
    # node. Rover 1's set_motor sign convention is unverified and gets tested
    # with the wheels off the ground, not inferred over SSH.
    yahboom = Node(
        package='fpms_rover1',
        executable='yahboom_node',
        name='yahboom_node',
        output='screen',
        parameters=[{
            'port': '/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0',
            'frame_id': 'imu_link',
            'enable_auto_report': True,
        }],
    )

    # Dead reckoning from the board's own velocity + fused yaw. start_* is
    # where the rover was PLACED in arena mm - nothing can derive that.
    odom = Node(
        package='fpms_rover1',
        executable='odom_node',
        name='odom_node',
        # 2026-12-04: odom_node SEGFAULTED (-11) 2 s after boot (also an earlier boot) and never came back -> no /odom =
        # no fused heading -> every M1 refused its first turn ("NO FUSED HEADING on /odom"). Restart it like the LiDAR.
        respawn=True,
        respawn_delay=2.0,
        output='screen',
        parameters=[{
            'start_x_mm': LaunchConfiguration('start_x_mm'),
            'start_y_mm': LaunchConfiguration('start_y_mm'),
            'start_yaw_deg': LaunchConfiguration('start_yaw_deg'),
        }],
    )

    # The GENUINE Yahboom X1 driver (Rosmaster_Lib) OWNS the board serial:
    # /cmd_vel -> set_car_motion, and FPMS-extended to publish
    # rover/attitude|encoders|velocity for odom_node. Replaces yahboom_node
    # AND the retired drive_node.
    x1_driver = Node(
        package='yahboomcar_bringup',
        executable='Mcnamu_driver_x1',
        respawn=True, respawn_delay=3.0,   # 2026-11-13: no /dev/myserial at start (USB hub unplugged) killed it for good
        name='driver_node',
        output='screen',
    )

    # map->odom: anchors the arena frame at the EXACT HOME coordinate, no slam.
    # Explicit values because odom_node.publish_map_to_odom emitted identity at
    # boot. x,y = HOME in metres; yaw 90deg = the start heading up the mat. This
    # + odom_node's odom->base_link gives map->base_link = the live arena pose.
    map_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_odom',
        arguments=['0.223', '0.316', '0', '1.5707963', '0', '0', 'map', 'odom'],
    )

    # Mission runner: the operator triggers M3 from Cortex via /fpms/run_m3
    # (and /fpms/stop) over rosbridge. The ONLY thing that starts a drive, and
    # it is driven by a topic the operator controls - never by Claude.
    mission = ExecuteProcess(
        cmd=['python3', '/home/ubuntu/ros2_ws/src/fpms_rover1/scripts/mission_runner.py'],
        output='screen',
    )

    # ---- FUSION LOCALIZER (2026-10-18): LiDAR-absolute + IMU + encoders ----
    # The map must NEVER be confidently wrong. lidar_localizer gives an absolute
    # pose from the room (needs ~/arena_ref.npz, recorded at HOME); pose_fusion
    # blends it with encoders+IMU, sign-robust; pose_watchdog alerts if the fused
    # pose ever disagrees with LiDAR (LiDAR wins).
    # ---- POSE (2026-10-21): fpms_pose_r1 REPLACES lidar_localizer +
    # pose_fusion + pose_watchdog. With the rover ON HOME, that chain published
    # (910, 1168) @ 122.8 deg - a metre off - because a poor match erased its
    # prior and forced a GLOBAL sweep that locked onto a wrong place and could
    # never recover. This node, on Rover 2's design, STARTS AT HOME, carries
    # the pose on odometry, and lets the scan only nudge it: a fix implying
    # more than 300 mm or 15 deg is rejected. It also publishes the two gates
    # m3_pursuit reads, /fpms/lidar_pose_score and /fpms/pose_ok.
    # The old three are still on disk; restore with rover1_x1.launch.py.pre-pose-r1.
    pose_r1 = ExecuteProcess(
        cmd=['python3', '/home/ubuntu/ros2_ws/src/fpms_rover1/scripts/fpms_pose_r1.py'],
        output='screen')

    # 0.0.0.0 so the ground station can reach it over FPMS_Net. This is a
    # private WPA2 AP; do not expose this on a venue network.
    rosbridge = Node(
        package='rosbridge_server',
        executable='rosbridge_websocket',
        name='rosbridge_websocket',
        output='screen',
        parameters=[{'port': 9090, 'address': '0.0.0.0'}],
    )

    return LaunchDescription([port, frame_id, driver,
                              laser_z, laser_x, laser_y, laser_yaw,
                              start_x, start_y, start_yaw,
                              d500_vendor, d500_tf, odom,
                              d500, thermal, x1_driver, scan_fixer,
                              map_odom, mission,
                              pose_r1, rosbridge])
