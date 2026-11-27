#!/usr/bin/env python3
"""cmd_vel_mux: joystick and Nav2 share the gait node without fighting.

    cmd_vel_teleop  (xbox_teleop)  \
                                     >-- cmd_vel_out --> gait_node, laser_odometry
    cmd_vel         (Nav2)         /

Hold LB (walk deadman) to drive by hand at any time; release it and Nav2
resumes. Back = emergency stop (latched), Start = release the stop.
"""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Joy

from hexapod_navigation.cmd_vel_mux_core import CmdVelMux


class CmdVelMuxNode(Node):
    def __init__(self):
        super().__init__('cmd_vel_mux')
        self.declare_parameter('override_button', 4)    # LB
        self.declare_parameter('estop_button', 6)       # Back
        self.declare_parameter('release_button', 7)     # Start
        self.declare_parameter('timeout_s', 0.5)
        self.declare_parameter('rate_hz', 20.0)
        g = lambda n: self.get_parameter(n).value
        self.b_override, self.b_estop, self.b_release = int(g('override_button')), int(g('estop_button')), int(g('release_button'))
        self.core = CmdVelMux(timeout_s=float(g('timeout_s')))
        self.last_source = None
        self.create_subscription(Twist, 'cmd_vel_teleop', lambda m: self.core.on_teleop(self._now(), m.linear.x, m.linear.y, m.angular.z), 10)
        self.create_subscription(Twist, 'cmd_vel', lambda m: self.core.on_nav(self._now(), m.linear.x, m.linear.y, m.angular.z), 10)
        self.create_subscription(Joy, 'joy', self.on_joy, 10)
        self.pub = self.create_publisher(Twist, 'cmd_vel_out', 10)
        self.create_timer(1.0 / float(g('rate_hz')), self.tick)
        self.get_logger().info('cmd_vel_mux ready: LB = manual control, Back = e-stop, Start = release')

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_joy(self, msg):
        b = lambda i: bool(msg.buttons[i]) if 0 <= i < len(msg.buttons) else False
        was = self.core.estop
        self.core.on_buttons(b(self.b_override), b(self.b_estop), b(self.b_release) and not b(self.b_estop))
        if self.core.estop != was:
            self.get_logger().warn('E-STOP latched (Start to release)' if self.core.estop else 'e-stop released')

    def tick(self):
        (vx, vy, wz), source = self.core.output(self._now())
        out = Twist()
        out.linear.x, out.linear.y, out.angular.z = vx, vy, wz
        self.pub.publish(out)
        if source != self.last_source:
            self.get_logger().info('cmd_vel source: %s' % source)
            self.last_source = source


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelMuxNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
