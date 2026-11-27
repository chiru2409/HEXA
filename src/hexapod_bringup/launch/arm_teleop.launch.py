"""Drive the hexapod (LB) AND the arm (RB) from one Xbox controller.
Walking turbo is moved off RB (button 5) to the left-stick click (button 9)
so RB is free for the arm deadman."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as LC, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    sdl = IfCondition(PythonExpression(["'", LC('joy_driver'), "' == 'sdl'"]))
    usb = IfCondition(PythonExpression(["'", LC('joy_driver'), "' == 'usb'"]))
    udp = IfCondition(PythonExpression(["'", LC('joy_driver'), "' == 'udp'"]))
    return LaunchDescription([
        # joy_driver:=usb for a wired Xbox 360 pad on a kernel without xpad/uinput (stock Jetson)
        # joy_driver:=udp when the controller is plugged into your laptop and streamed with tools/joy_udp_sender.py
        DeclareLaunchArgument('joy_driver', default_value='sdl'),
        DeclareLaunchArgument('joy_token', default_value=''),
        DeclareLaunchArgument('joy_port', default_value='5005'),
        # robot.launch.py sets this to cmd_vel_teleop so the cmd_vel mux can arbitrate with Nav2
        DeclareLaunchArgument('cmd_vel_topic', default_value='cmd_vel'),
        Node(package='joy', executable='joy_node', name='joy_node', parameters=[{'deadzone': 0.05}], condition=sdl),
        Node(package='hexapod_arm', executable='xbox360_usb_joy', name='xbox360_usb_joy', output='screen', condition=usb),
        Node(package='hexapod_arm', executable='joy_udp_receiver', name='joy_udp_receiver', output='screen', condition=udp,
             parameters=[{'token': ParameterValue(LC('joy_token'), value_type=str),
                          'port': ParameterValue(LC('joy_port'), value_type=int)}]),
        Node(package='hexapod_control', executable='xbox_teleop', name='xbox_teleop', output='screen',
             remappings=[('cmd_vel', LC('cmd_vel_topic'))],
             parameters=[{'button_turbo': 9}]),
        Node(package='hexapod_arm', executable='arm_xbox_teleop', name='arm_xbox_teleop', output='screen'),
    ])
