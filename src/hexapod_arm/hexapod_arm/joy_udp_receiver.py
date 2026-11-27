#!/usr/bin/env python3
# encoding: utf-8
"""
joy_udp_receiver -- publishes sensor_msgs/Joy from controller packets sent over UDP by
tools/joy_udp_sender.py (the controller is plugged into your laptop, not the Jetson).

Use it INSTEAD of joy_node / xbox360_usb_joy. If packets stop for `timeout_s` (Wi-Fi drop,
sender closed, laptop asleep) it publishes an all-released state, so the LB/RB deadman buttons
drop and the robot/arm stop. Set `token` on both ends so only your sender is accepted.

    ros2 run hexapod_arm joy_udp_receiver --ros-args -p token:=MYSECRET
"""
import socket
import threading
import time

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from sensor_msgs.msg import Joy

from hexapod_arm.joy_udp_protocol import decode, current_state


class JoyUdpReceiver(Node):
    def __init__(self):
        super().__init__('joy_udp_receiver')
        self.declare_parameter('port', 5005)
        # dynamic typing: a token like 12345 passed on the command line would otherwise be read as an int
        self.declare_parameter('token', '', ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter('timeout_s', 0.3)
        self.declare_parameter('rate_hz', 50.0)
        self.token = str(self.get_parameter('token').value)
        self.timeout = float(self.get_parameter('timeout_s').value)
        self.lock = threading.Lock()
        self.latest = None
        self.last_stamp = -1
        self.connected = False
        self.bad_packets = 0

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('0.0.0.0', int(self.get_parameter('port').value)))
        self.sock.settimeout(0.2)
        self._run = True
        self.thread = threading.Thread(target=self._recv_loop, daemon=True)
        self.thread.start()

        self.pub = self.create_publisher(Joy, 'joy', 10)
        self.create_timer(1.0 / float(self.get_parameter('rate_hz').value), self.tick)
        if not self.token:
            self.get_logger().warn('no token set: anyone on this network can send controller commands')
        self.get_logger().info(f"listening for controller packets on UDP :{self.get_parameter('port').value}")

    def _recv_loop(self):
        while self._run:
            try:
                data, _addr = self.sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            pkt = decode(data, self.token)
            if pkt is None:
                self.bad_packets += 1
                continue
            stamp, axes, buttons = pkt
            with self.lock:
                if stamp <= self.last_stamp:      # old / duplicated / reordered datagram
                    continue
                self.last_stamp = stamp
                self.latest = (axes, buttons, time.monotonic())

    def tick(self):
        with self.lock:
            latest = self.latest
        axes, buttons, live = current_state(latest, time.monotonic(), self.timeout)
        if live != self.connected:
            self.connected = live
            if live:
                self.get_logger().info('controller stream connected')
            else:
                self.get_logger().warn('controller stream lost -> all inputs released')
        msg = Joy()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.axes = [float(a) for a in axes]
        msg.buttons = [int(b) for b in buttons]
        self.pub.publish(msg)

    def destroy_node(self):
        self._run = False
        try:
            self.sock.close()
        except OSError:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = JoyUdpReceiver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
