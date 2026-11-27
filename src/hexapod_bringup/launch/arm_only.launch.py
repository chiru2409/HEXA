"""Arm (+ webcam) WITHOUT the hexapod: servo driver in arm-only mode + arm_node.

    ros2 launch hexapod_bringup arm_only.launch.py
    ros2 launch hexapod_bringup arm_only.launch.py camera:=false      # no webcam

The driver ignores leg servos 1-18 (no timeouts waiting for absent legs) and
reads only the arm IDs 19-24. No gait node, no IMU.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node


def generate_launch_description():
    arm_launch = os.path.join(get_package_share_directory('hexapod_bringup'), 'launch', 'arm.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('tune_pid', default_value='false'),   # gentler arm servo gains (less jitter)
        DeclareLaunchArgument('camera_device', default_value='/dev/video1'),
        Node(package='sts3215_driver', executable='driver_node', name='sts3215_driver', output='screen',
             parameters=[{'port': LC('port'), 'baudrate': 1000000, 'legs_enabled': False,
                         'arm_tune_pid': LC('tune_pid')}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(arm_launch),
            launch_arguments={'camera': LC('camera'), 'camera_device': LC('camera_device')}.items()),
    ])
