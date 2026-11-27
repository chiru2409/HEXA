#!/usr/bin/env python3
# encoding: utf-8
"""
Xbox controller teleop -- brings up joy_node (reads the physical
controller) and xbox_teleop (translates it into cmd_vel) together.

    ros2 launch hexapod_bringup xbox_teleop.launch.py

Controls (default mapping -- verify with `ros2 topic echo /joy`,
override via launch args if your controller/driver maps differently):
    Left stick   : move / strafe
    Right stick  : turn
    LB (hold)    : deadman switch -- must hold to move at all
    RB (hold)    : turbo (boosted speed)

Run alongside your existing walking stack (sts3215_driver + gait_node).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    device_arg = DeclareLaunchArgument('joy_device', default_value='/dev/input/js0')
    deadzone_arg = DeclareLaunchArgument('deadzone', default_value='0.15')
    scale_linear_arg = DeclareLaunchArgument('scale_linear', default_value='0.06')
    scale_angular_arg = DeclareLaunchArgument('scale_angular', default_value='0.35')

    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        output='screen',
        parameters=[{
            'device_id': 0,
            'deadzone': 0.05,   # joy_node's own raw-signal deadzone; xbox_teleop
                                  # applies its own separate/larger deadzone on top
        }],
    )

    teleop_node = Node(
        package='hexapod_control',
        executable='xbox_teleop',
        name='xbox_teleop',
        output='screen',
        parameters=[{
            'deadzone': LaunchConfiguration('deadzone'),
            'scale_linear': LaunchConfiguration('scale_linear'),
            'scale_angular': LaunchConfiguration('scale_angular'),
        }],
    )

    return LaunchDescription([
        device_arg, deadzone_arg, scale_linear_arg, scale_angular_arg,
        joy_node,
        teleop_node,
    ])
