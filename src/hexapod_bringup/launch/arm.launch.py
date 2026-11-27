"""Arm + webcam. Needs walk.launch.py running: the arm shares the leg servo board
(IDs 19-24) through sts3215_driver, which owns the serial port.

    ros2 launch hexapod_bringup arm.launch.py
    ros2 launch hexapod_bringup arm.launch.py sim:=true camera:=false     # no hardware
Mount offset of the arm base on the hexapod (metres, from base_link):
    arm_x:=0.10 arm_y:=0.0 arm_z:=0.07 arm_yaw:=0.0
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node


def generate_launch_description():
    args = [DeclareLaunchArgument(n, default_value=v) for n, v in (
        ('sim', 'false'), ('camera', 'true'), ('camera_device', '/dev/video1'),
        ('bus_mode', 'ros'), ('arm_port', ''), ('config_file', ''),
        ('arm_x', '0.10'), ('arm_y', '0.0'), ('arm_z', '0.07'), ('arm_yaw', '0.0'))]
    return LaunchDescription(args + [
        Node(package='hexapod_arm', executable='arm_node', name='arm_node', output='screen',
             parameters=[{'sim': LC('sim'), 'bus_mode': LC('bus_mode'),
                          'port': LC('arm_port'), 'config_file': LC('config_file')}]),
        Node(package='hexapod_arm', executable='webcam_node', name='webcam_node', output='screen',
             condition=IfCondition(LC('camera')),
             parameters=[{'device': LC('camera_device')}]),
        Node(package='tf2_ros', executable='static_transform_publisher', name='arm_mount_tf',
             arguments=['--x', LC('arm_x'), '--y', LC('arm_y'), '--z', LC('arm_z'),
                        '--yaw', LC('arm_yaw'), '--frame-id', 'base_link', '--child-frame-id', 'arm_base']),
    ])
