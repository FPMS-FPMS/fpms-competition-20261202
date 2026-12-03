"""Rover 1 - Orbbec Gemini 2 stereo depth camera + the Cortex preview (2026-11-03).

Run by fpms-camera-rover1.service, separate from the main stack on purpose: the
camera can be restarted without restarting the pose node (which re-learns the
room on every start and must then be on HOME).

Settings, each for a measured reason:
  enable_sync_output_accel_gyro:=false  the camera's IMU over HID flooded "interrupt
                                        transfer failed" and the rover has its own IMU
  enable_point_cloud:=false             the board must not carry heavy compute
  640x480 colour / 640x400 depth @15    1280x720 x3 streams cost ~44 % of a core
  enable_ir:=false                      depth is computed in the camera; IR is not needed
  depth_registration:=true + align_mode HW   (2026-11-11) the CAMERA aligns depth to colour in hardware: every
                                         colour pixel has its own depth, one set of factory intrinsics (no board work)
USB: the camera must be on the hub on the Pi's blue port A (bus 5/6). On port B
every bulk transfer failed with -71. /etc/udev/rules.d/99-fpms-orbbec-usb.rules
sets usbfs to 128 MB and keeps autosuspend off - without it the streams don't start.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

PREVIEW = "/home/ubuntu/ros2_ws/src/fpms_rover1/scripts/depth_preview.py"


def generate_launch_description():
    gemini2 = os.path.join(get_package_share_directory("orbbec_camera"), "launch", "gemini2.launch.py")
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gemini2),
        launch_arguments={
            "enable_sync_output_accel_gyro": "false",
            "enable_point_cloud": "false",
            "enable_colored_point_cloud": "false",
            "enable_ir": "false",
            "depth_registration": "true", "align_mode": "HW",
            "color_width": "640", "color_height": "480", "color_fps": "15",
            "depth_width": "640", "depth_height": "400", "depth_fps": "15",
        }.items(),
    )
    preview = ExecuteProcess(cmd=["python3", PREVIEW], name="depth_preview", output="screen",
                             respawn=True, respawn_delay=5.0)
    return LaunchDescription([camera, preview])
