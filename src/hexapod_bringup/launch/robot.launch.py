#!/usr/bin/env python3
"""EVERYTHING in one command: legs + arm + camera + IMU + lidar + odometry +
joystick + (optionally) SLAM mapping or Nav2 navigation.

    ros2 launch hexapod_bringup robot.launch.py        # default mode:=full -- EVERYTHING at once:
                                                       # walk + arm + camera + lidar + SLAM mapping + Nav2
    ros2 launch hexapod_bringup robot.launch.py mode:=nav map:=$HOME/maps/room.yaml   # saved map instead
    # lighter modes: mode:=slam (map only, no Nav2), mode:=teleop (no map at all)

Common options (all optional):
    joy_driver:=sdl|usb|udp   joy_token:=SECRET   (udp = controller plugged into the laptop)
    camera:=false  camera_device:=/dev/video0   arm:=false   imu:=false   lidar:=false
    port:=/dev/ttyACM0   lidar_port:=/dev/ttyUSB0
    rviz:=true                        open RViz on THIS machine (needs a screen)
    discovery_server:=true            unicast ROS discovery, for RViz on a laptop/VM over the
                                      iPhone hotspot (see docs/NAVIGATION.md)
    mask_deg:="-30,30"                blank robot-body sectors in the lidar scan (degrees, 0 = forward)
    record:=true                      also run the demo episode recorder (Start button toggles recording)
    vla_url:=https://....trycloudflare.com/act vla_token:=TOKEN   also run the learned-policy arm client
                                      (starts in dry_run; add vla_dry_run:=false to let it move the arm)

Velocity path: xbox_teleop -> cmd_vel_teleop \
                                              >- cmd_vel_mux -> cmd_vel_out -> gait_node
               Nav2       -> cmd_vel         /
LB = drive by hand (overrides Nav2), RB = arm, Back = e-stop, Start = release e-stop.
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler,
                            SetEnvironmentVariable, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _is(arg, value):
    return IfCondition(PythonExpression(["'", LC(arg), "' == '", value, "'"]))


def generate_launch_description():
    bringup = get_package_share_directory('hexapod_bringup')
    nav_share = get_package_share_directory('hexapod_navigation')
    control_share = get_package_share_directory('hexapod_control')
    launch_dir = lambda pkg, name: os.path.join(pkg, 'launch', name)

    defaults = (
        ('mode', 'full'), ('port', '/dev/ttyACM0'), ('lidar', 'true'), ('lidar_port', '/dev/ttyUSB0'),
        ('lidar_x', '0.0'), ('lidar_y', '0.0'), ('lidar_z', '0.10'), ('lidar_yaw', '-1.5708'),
        ('mask_deg', ''), ('scan_range_min', '0.20'), ('scan_range_max', '8.0'),
        ('odom_source', 'laser'),
        ('imu', 'true'), ('i2c_bus', '2'), ('gait', 'tripod'), ('step_period_s', '1.0'),
        ('leveling_enabled', 'true'), ('stand_up', 'true'),
        ('arm', 'true'), ('camera', 'true'), ('camera_device', '/dev/video0'),
        ('joy_driver', 'sdl'), ('joy_token', ''), ('joy_port', '5005'),
        ('map', ''), ('rviz', 'false'),
        ('record', 'false'), ('vla_url', ''), ('vla_token', ''), ('vla_dry_run', 'true'),
        ('discovery_server', 'false'), ('discovery_port', '11811'),
    )
    actions = [DeclareLaunchArgument(k, default_value=v) for k, v in defaults]

    # --- unicast discovery so RViz on another machine sees the robot without multicast
    actions += [
        SetEnvironmentVariable('ROS_DISCOVERY_SERVER', ['127.0.0.1:', LC('discovery_port')],
                               condition=IfCondition(LC('discovery_server'))),
        ExecuteProcess(cmd=['fastdds', 'discovery', '-i', '0', '-p', LC('discovery_port')],
                       output='screen', condition=IfCondition(LC('discovery_server'))),
    ]

    # --- legs, IMU, gait
    actions += [
        Node(package='sts3215_driver', executable='driver_node', name='sts3215_driver', output='screen',
             parameters=[{'port': LC('port'), 'baudrate': 1000000}]),
        Node(package='mpu6050_driver', executable='imu_node', name='mpu6050_imu', output='screen',
             condition=IfCondition(LC('imu')), parameters=[{'i2c_bus': LC('i2c_bus')}]),
    ]

    # gait: with stand_up:=true (default) the legs first ramp smoothly to the neutral stance
    # (same as `ros2 run hexapod_control stand_up`), and the gait node starts when that finishes
    def make_gait(condition=None):
        return Node(package='hexapod_control', executable='gait_node', name='hexapod_gait_node', output='screen',
                    condition=condition,
                    remappings=[('cmd_vel', 'cmd_vel_out')],
                    parameters=[{'config_path': os.path.join(control_share, 'config', 'servo_config.yaml'),
                                 'gait': LC('gait'), 'step_period_s': LC('step_period_s'),
                                 'leveling_enabled': LC('leveling_enabled')}])

    stand = Node(package='hexapod_control', executable='stand_up', name='stand_up_node', output='screen',
                 parameters=[{'config_path': os.path.join(control_share, 'config', 'servo_config.yaml')}])
    gait_now = make_gait(IfCondition(PythonExpression(["'", LC('stand_up'), "' != 'true'"])))
    gait_after_stand = make_gait()
    actions += [
        gait_now,
        TimerAction(period=3.0, actions=[stand], condition=IfCondition(LC('stand_up'))),
        RegisterEventHandler(OnProcessExit(target_action=stand, on_exit=[gait_after_stand]),
                             condition=IfCondition(LC('stand_up'))),
    ]

    # --- arm + webcam (shares the servo driver above)
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_dir(bringup, 'arm.launch.py')),
        launch_arguments={'camera': LC('camera'), 'camera_device': LC('camera_device')}.items(),
        condition=IfCondition(LC('arm'))))

    # --- controller + arbitration
    actions += [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_dir(bringup, 'arm_teleop.launch.py')),
            launch_arguments={'joy_driver': LC('joy_driver'), 'joy_token': LC('joy_token'),
                              'joy_port': LC('joy_port'), 'cmd_vel_topic': 'cmd_vel_teleop'}.items()),
        Node(package='hexapod_navigation', executable='cmd_vel_mux', name='cmd_vel_mux', output='screen'),
    ]

    # --- lidar, filter, TF, odometry
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_dir(nav_share, 'mapping_bringup.launch.py')),
        launch_arguments={**{k: LC(k) for k in (
            'lidar_port', 'lidar_x', 'lidar_y', 'lidar_z', 'lidar_yaw', 'mask_deg',
            'scan_range_min', 'scan_range_max', 'odom_source')},
            'cmd_vel_topic': 'cmd_vel_out'}.items(),
        condition=IfCondition(LC('lidar'))))

    # --- mapping
    actions.append(Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
                        output='screen',
                        condition=IfCondition(PythonExpression(
                            ["'", LC('mode'), "' in ('slam', 'full')"])),
                        parameters=[os.path.join(nav_share, 'config', 'slam.yaml')]))

    # --- navigation
    try:
        nav2_share = get_package_share_directory('nav2_bringup')
        # full: planner/controller/behaviors only; the live SLAM map and map->odom come from slam_toolbox
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2_share, 'launch', 'navigation_launch.py')),
            launch_arguments={'params_file': os.path.join(nav_share, 'config', 'nav2_params.yaml'),
                              'autostart': 'true', 'use_sim_time': 'false'}.items(),
            condition=_is('mode', 'full')))
        # nav: saved map + AMCL localisation
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2_share, 'launch', 'bringup_launch.py')),
            launch_arguments={'map': LC('map'),
                              'params_file': os.path.join(nav_share, 'config', 'nav2_params.yaml'),
                              'autostart': 'true', 'use_sim_time': 'false'}.items(),
            condition=_is('mode', 'nav')))
    except PackageNotFoundError:
        pass  # nav2 not installed: teleop and slam still work

    # --- optional extras: demo recorder and learned-policy arm client
    actions += [
        Node(package='hexapod_arm', executable='episode_recorder', name='episode_recorder', output='screen',
             condition=IfCondition(LC('record'))),
        Node(package='hexapod_arm', executable='smolvla_client', name='smolvla_client', output='screen',
             condition=IfCondition(PythonExpression(["'", LC('vla_url'), "' != ''"])),
             parameters=[{'server_url': ParameterValue(LC('vla_url'), value_type=str),
                          'api_token': ParameterValue(LC('vla_token'), value_type=str),
                          'dry_run': ParameterValue(LC('vla_dry_run'), value_type=bool)}]),
    ]

    # --- RViz on this machine (map view for slam/nav, plain scan view for teleop)
    rviz_dir = os.path.join(nav_share, 'rviz')
    actions.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
                        arguments=['-d', os.path.join(rviz_dir, 'scan_view.rviz')],
                        condition=IfCondition(PythonExpression(
                            ["'", LC('rviz'), "' == 'true' and '", LC('mode'), "' == 'teleop'"]))))
    actions.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
                        arguments=['-d', os.path.join(rviz_dir, 'mapping.rviz')],
                        condition=IfCondition(PythonExpression(
                            ["'", LC('rviz'), "' == 'true' and '", LC('mode'), "' != 'teleop'"]))))
    return LaunchDescription(actions)
