#!/usr/bin/env python3
# encoding: utf-8
"""
Brings up the RPLidar A1M8 and the static TF frames needed for
SLAM/Nav2: base_footprint -> base_link -> laser.

The lidar mount position/orientation is exposed as launch arguments
since it can't be measured from a photo -- tune these once you can see
scan output in RViz (see README section on lidar calibration).

    ros2 launch hexapod_navigation sensors.launch.py

To adjust the mount further (e.g. if you remeasure x/y/z offset):
    ros2 launch hexapod_navigation sensors.launch.py \\
        lidar_x:=0.01 lidar_y:=0.0 lidar_z:=0.10 lidar_yaw:=-1.5708
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    port_arg = DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0')
    frame_arg = DeclareLaunchArgument('laser_frame', default_value='laser')

    # Lidar mount pose relative to base_link, in meters/radians.
    # Defaults: centered on top, elevated ~100mm. yaw=-90deg (-1.5708 rad)
    # confirmed empirically on hardware -- the lidar's 0-degree reference
    # points 90 degrees off from the robot's forward direction, corrected here.
    x_arg = DeclareLaunchArgument('lidar_x', default_value='0.0')
    y_arg = DeclareLaunchArgument('lidar_y', default_value='0.0')
    z_arg = DeclareLaunchArgument('lidar_z', default_value='0.10')
    yaw_arg = DeclareLaunchArgument('lidar_yaw', default_value='-1.5708')

    base_footprint_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_link_to_base_footprint',
        # base_link is the PARENT here (odometry publishes odom->base_link,
        # so base_link needs exactly one parent -- odom -- and base_footprint
        # hangs off it as a child, not the other way around, or TF ends up
        # with two disconnected trees).
        arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'base_footprint'],
    )

    laser_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_link_to_laser',
        arguments=[
            LaunchConfiguration('lidar_x'), LaunchConfiguration('lidar_y'), LaunchConfiguration('lidar_z'),
            LaunchConfiguration('lidar_yaw'), '0', '0',
            'base_link', LaunchConfiguration('laser_frame'),
        ],
    )

    # rplidar_ros package -- install with:
    #   sudo apt install ros-humble-rplidar-ros
    # If the executable name below doesn't match your installed version,
    # check with: ros2 pkg executables rplidar_ros
    rplidar_node = Node(
        package='rplidar_ros',
        executable='rplidar_node',
        name='rplidar_node',
        output='screen',
        remappings=[('scan', 'scan_raw')],
        parameters=[{
            'serial_port': LaunchConfiguration('lidar_port'),
            'serial_baudrate': 115200,   # A1M8 default
            'frame_id': LaunchConfiguration('laser_frame'),
            'inverted': False,
            'angle_compensate': True,
        }],
    )

    # rplidar publishes scan_raw; scan_filter clamps the range window to where the
    # A1M8 is accurate and blanks the robot's own legs/arm -> scan
    # (mask sectors in degrees in the BASE frame, e.g. mask_deg:="-30,30,150,-150")
    filter_node = Node(
        package='hexapod_navigation',
        executable='scan_filter',
        name='scan_filter',
        output='screen',
        parameters=[{
            'range_min': ParameterValue(LaunchConfiguration('scan_range_min'), value_type=float),
            'range_max': ParameterValue(LaunchConfiguration('scan_range_max'), value_type=float),
            'lidar_yaw': ParameterValue(LaunchConfiguration('lidar_yaw'), value_type=float),
            'mask_deg': ParameterValue(LaunchConfiguration('mask_deg'), value_type=str),
        }],
    )

    return LaunchDescription([
        port_arg, frame_arg, x_arg, y_arg, z_arg, yaw_arg,
        DeclareLaunchArgument('scan_range_min', default_value='0.20'),
        DeclareLaunchArgument('scan_range_max', default_value='8.0'),
        DeclareLaunchArgument('mask_deg', default_value=''),
        base_footprint_tf,
        laser_tf,
        rplidar_node,
        filter_node,
    ])
