#!/usr/bin/env python3
# encoding: utf-8
"""
arm_xbox_teleop -- Cartesian arm control from an Xbox controller.

Runs alongside hexapod_control's xbox_teleop (LB = walk deadman). The arm uses
a different deadman, RB, so you can't drive and reach by accident:

    hold RB  +  left stick   -> tool forward/back (V), left/right (H)
                right stick V-> tool up/down
                right stick H-> wrist roll
                D-pad up/down-> tool pitch (tilt gripper)
                A / B        -> close / open gripper (while held)
    Y (tap)  -> arm/stow        X (tap) -> arm/home

Release RB and the arm holds position (the arm node zeroes the velocity after
0.3 s with no messages). Axis/button indices are parameters -- verify with
`ros2 topic echo /joy`.
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
from std_msgs.msg import Float32
from std_srvs.srv import Trigger


class ArmXboxTeleop(Node):
    def __init__(self):
        super().__init__('arm_xbox_teleop')
        for name, default in (('axis_x', 1), ('axis_y', 0), ('axis_z', 4), ('axis_roll', 3),
                              ('axis_pitch', 7), ('button_deadman', 5), ('button_close', 0),
                              ('button_open', 1), ('button_home', 2), ('button_stow', 3)):
            self.declare_parameter(name, default)
        self.declare_parameter('speed_linear', 0.06)     # m/s at full stick
        self.declare_parameter('speed_angular', 0.8)     # rad/s
        self.declare_parameter('speed_gripper', 0.8)     # normalised/s
        self.declare_parameter('deadzone', 0.15)
        g = lambda n: self.get_parameter(n).value
        self.p = {n: g(n) for n in ('axis_x', 'axis_y', 'axis_z', 'axis_roll', 'axis_pitch',
                                    'button_deadman', 'button_close', 'button_open',
                                    'button_home', 'button_stow')}
        self.v_lin, self.v_ang, self.v_grip, self.dz = (
            float(g('speed_linear')), float(g('speed_angular')), float(g('speed_gripper')), float(g('deadzone')))

        self.vel_pub = self.create_publisher(Twist, 'arm/ee_vel', 10)
        self.grip_pub = self.create_publisher(Float32, 'arm/gripper_vel', 10)
        self.home_cli = self.create_client(Trigger, 'arm/home')
        self.stow_cli = self.create_client(Trigger, 'arm/stow')
        self.create_subscription(Joy, 'joy', self.on_joy, 10)
        self._prev = {'home': False, 'stow': False}
        self.get_logger().info('arm_xbox_teleop ready -- hold RB to move the arm')

    def _dz(self, v):
        if abs(v) < self.dz:
            return 0.0
        return (1.0 if v > 0 else -1.0) * (abs(v) - self.dz) / (1.0 - self.dz)

    def on_joy(self, msg: Joy):
        ax = lambda i: msg.axes[i] if 0 <= i < len(msg.axes) else 0.0
        bt = lambda i: bool(msg.buttons[i]) if 0 <= i < len(msg.buttons) else False

        # tap buttons work with or without the deadman -- stow must always be reachable
        for key, cli in (('home', self.home_cli), ('stow', self.stow_cli)):
            now = bt(self.p[f'button_{key}'])
            if now and not self._prev[key] and cli.service_is_ready():
                cli.call_async(Trigger.Request())
            self._prev[key] = now

        tw, grip = Twist(), Float32()
        if bt(self.p['button_deadman']):
            tw.linear.x = self._dz(ax(self.p['axis_x'])) * self.v_lin
            tw.linear.y = self._dz(ax(self.p['axis_y'])) * self.v_lin
            tw.linear.z = self._dz(ax(self.p['axis_z'])) * self.v_lin
            tw.angular.x = -self._dz(ax(self.p['axis_roll'])) * self.v_ang
            tw.angular.y = ax(self.p['axis_pitch']) * self.v_ang      # d-pad is -1/0/+1
            grip.data = self.v_grip * (float(bt(self.p['button_open'])) - float(bt(self.p['button_close'])))
        self.vel_pub.publish(tw)
        self.grip_pub.publish(grip)


def main(args=None):
    rclpy.init(args=args)
    node = ArmXboxTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.vel_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
