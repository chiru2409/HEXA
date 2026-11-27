#!/usr/bin/env python3
# encoding: utf-8
"""
Lidar + filter + TF + odometry (odom -> base_link).

    ros2 launch hexapod_navigation mapping_bringup.launch.py

odom_source:=laser (default)  cmd_vel dead reckoning corrected by lidar scan matching
odom_source:=cmdvel           old open-loop cmd_vel integration only

cmd_vel_topic is the velocity the gait node actually receives (cmd_vel_out when
the mux from robot.launch.py is running).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    nav_share = get_package_share_directory('hexapod_navigation')
    sensors = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav_share, 'launch', 'sensors.launch.py')),
        launch_arguments={k: LC(k) for k in (
            'lidar_port', 'lidar_x', 'lidar_y', 'lidar_z', 'lidar_yaw', 'mask_deg',
            'scan_range_min', 'scan_range_max')}.items(),
    )
    laser = IfCondition(PythonExpression(["'", LC('odom_source'), "' == 'laser'"]))
    cmdvel = IfCondition(PythonExpression(["'", LC('odom_source'), "' == 'cmdvel'"]))
    f = lambda k: ParameterValue(LC(k), value_type=float)
    return LaunchDescription([
        DeclareLaunchArgument('odom_source', default_value='laser'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='cmd_vel'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('lidar_x', default_value='0.0'),
        DeclareLaunchArgument('lidar_y', default_value='0.0'),
        DeclareLaunchArgument('lidar_z', default_value='0.10'),
        DeclareLaunchArgument('lidar_yaw', default_value='-1.5708'),
        DeclareLaunchArgument('mask_deg', default_value=''),
        DeclareLaunchArgument('scan_range_min', default_value='0.20'),
        DeclareLaunchArgument('scan_range_max', default_value='8.0'),
        sensors,
        Node(package='hexapod_navigation', executable='laser_odometry', name='laser_odometry',
             output='screen', condition=laser,
             remappings=[('cmd_vel', LC('cmd_vel_topic'))],
             parameters=[{'lidar_x': f('lidar_x'), 'lidar_y': f('lidar_y'), 'lidar_yaw': f('lidar_yaw'),
                          'range_min': f('scan_range_min'), 'range_max': f('scan_range_max')}]),
        Node(package='hexapod_control', executable='odometry_node', name='cmd_vel_odometry_node',
             output='screen', condition=cmdvel,
             remappings=[('cmd_vel', LC('cmd_vel_topic'))]),
    ])
