#!/usr/bin/env python3
# encoding: utf-8
"""
xbox_teleop

Translates an Xbox (or similar) controller's stick input into cmd_vel
Twist commands, via ROS2's standard 'joy' package (sensor_msgs/Joy).

Default axis/button mapping matches the common Linux xpad-driver layout
for Xbox 360/One controllers, but every index is a parameter -- if your
controller/driver maps differently, override them rather than editing
code. To find your actual mapping:

    ros2 run joy joy_node
    ros2 topic echo /joy

Move each stick/press each button one at a time and watch which
axes[]/buttons[] index changes.

Safety: movement is gated behind a "deadman" button (default: left
bumper, LB) -- the robot only moves while you're actively holding it
down, and stops the instant you release it. This is standard practice
for joystick teleop of a physical robot.

Subscribes:
    joy       (sensor_msgs/Joy)   -- from joy_node
Publishes:
    cmd_vel   (geometry_msgs/Twist)
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist


class XboxTeleopNode(Node):
    def __init__(self):
        super().__init__('xbox_teleop')

        # axis indices (common xpad/Xbox layout -- verify against your
        # controller with `ros2 topic echo /joy` before trusting these)
        self.declare_parameter('axis_linear_x', 1)   # left stick vertical
        self.declare_parameter('axis_linear_y', 0)   # left stick horizontal (strafe)
        self.declare_parameter('axis_angular_z', 3)  # right stick horizontal (turn)

        # button indices
        self.declare_parameter('button_deadman', 4)  # LB -- hold to allow movement
        self.declare_parameter('button_turbo', 5)    # RB -- hold for boosted speed

        # speed scaling -- defaults matched to gait_node's default
        # max_stride_mm/step_period_s (~0.06 m/s) and max_yaw_stride_rad
        # (~0.35 rad/s), see hexapod_control/gait_node.py
        self.declare_parameter('scale_linear', 0.06)
        self.declare_parameter('scale_angular', 0.35)
        self.declare_parameter('turbo_multiplier', 1.5)
        self.declare_parameter('deadzone', 0.15)

        self.axis_linear_x = int(self.get_parameter('axis_linear_x').value)
        self.axis_linear_y = int(self.get_parameter('axis_linear_y').value)
        self.axis_angular_z = int(self.get_parameter('axis_angular_z').value)
        self.button_deadman = int(self.get_parameter('button_deadman').value)
        self.button_turbo = int(self.get_parameter('button_turbo').value)
        self.scale_linear = float(self.get_parameter('scale_linear').value)
        self.scale_angular = float(self.get_parameter('scale_angular').value)
        self.turbo_multiplier = float(self.get_parameter('turbo_multiplier').value)
        self.deadzone = float(self.get_parameter('deadzone').value)

        self.sub = self.create_subscription(Joy, 'joy', self.on_joy, 10)
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)

        self._last_had_deadman = False

        self.get_logger().info(
            'xbox_teleop ready -- hold the deadman button (default LB) to move')

    def _apply_deadzone(self, value):
        if abs(value) < self.deadzone:
            return 0.0
        # rescale so output still reaches full range just past the deadzone,
        # rather than having a dead patch then a jump
        sign = 1.0 if value > 0 else -1.0
        return sign * (abs(value) - self.deadzone) / (1.0 - self.deadzone)

    def on_joy(self, msg: Joy):
        def axis(idx):
            return msg.axes[idx] if 0 <= idx < len(msg.axes) else 0.0

        def button(idx):
            return bool(msg.buttons[idx]) if 0 <= idx < len(msg.buttons) else False

        has_deadman = button(self.button_deadman)
        twist = Twist()

        if has_deadman:
            turbo = self.turbo_multiplier if button(self.button_turbo) else 1.0
            twist.linear.x = self._apply_deadzone(axis(self.axis_linear_x)) * self.scale_linear * turbo
            twist.linear.y = self._apply_deadzone(axis(self.axis_linear_y)) * self.scale_linear * turbo
            twist.angular.z = self._apply_deadzone(axis(self.axis_angular_z)) * self.scale_angular * turbo
        # else: twist stays all-zero -- deadman released means stop

        self.pub.publish(twist)

        if has_deadman != self._last_had_deadman:
            self.get_logger().info('deadman ' + ('engaged -- movement enabled' if has_deadman else 'released -- stopped'))
        self._last_had_deadman = has_deadman


def main(args=None):
    rclpy.init(args=args)
    node = XboxTeleopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # publish a final stop so the robot doesn't keep moving if this node dies
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
