"""VLA bridge. Starts in dry_run and DISABLED.
    ros2 launch hexapod_bringup arm_vla.launch.py server_url:=http://<gpu-box-ip>:8000/act
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('server_url', default_value='http://192.168.1.50:8000/act'),
        DeclareLaunchArgument('dry_run', default_value='true'),
        Node(package='hexapod_arm', executable='vla_client', name='vla_client', output='screen',
             parameters=[{'server_url': LC('server_url'), 'dry_run': LC('dry_run')}]),
    ])
