#!/usr/bin/env python3
# encoding: utf-8
"""
xbox360_usb_joy -- publishes sensor_msgs/Joy for a WIRED Xbox 360 controller by
reading its USB reports directly (pyusb). Use this when the kernel has no
`xpad` / `uinput` modules (stock Jetson L4T 5.15-tegra), so joy_node finds no
/dev/input/js0. Do NOT run joy_node at the same time.

Output layout matches ROS 2 `joy` (SDL) for an Xbox 360 pad, so xbox_teleop and
arm_xbox_teleop defaults work unchanged:
    axes    0 LX(left +)  1 LY(up +)  2 LT(1 released .. -1 pressed)
            3 RX(left +)  4 RY(up +)  5 RT(1 .. -1)  6 DPAD-X(left +)  7 DPAD-Y(up +)
    buttons 0 A  1 B  2 X  3 Y  4 LB  5 RB  6 Back  7 Start  8 Guide  9 L3  10 R3

Safety: if the controller is unplugged or a read fails, all buttons read as
released (deadman released -> robot/arm stop) and the node keeps retrying.

USB permissions: install the udev rule in the README, or run with sudo.
"""
import struct
import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy

VENDOR, PRODUCT = 0x045E, 0x028E     # Microsoft Xbox 360 wired controller

NEUTRAL_AXES = [0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0]
NEUTRAL_BUTTONS = [0] * 11


def parse_xbox360_report(data):
    """20-byte Xbox 360 input report -> (axes[8], buttons[11]) or None if not an input report."""
    if len(data) < 14 or data[0] != 0x00 or data[1] < 0x14:
        return None
    b2, b3 = data[2], data[3]
    lt, rt = data[4], data[5]
    lx, ly, rx, ry = struct.unpack_from('<hhhh', bytes(data), 6)

    def stick(v):
        return max(-1.0, min(1.0, v / 32767.0))

    up, down, left, right = (b2 >> 0) & 1, (b2 >> 1) & 1, (b2 >> 2) & 1, (b2 >> 3) & 1
    axes = [
        -stick(lx),                 # left stick: left is +
        stick(ly),                  # up is + (USB report already has up positive)
        1.0 - 2.0 * lt / 255.0,
        -stick(rx),
        stick(ry),
        1.0 - 2.0 * rt / 255.0,
        float(left - right),        # dpad x: left +
        float(up - down),           # dpad y: up +
    ]
    buttons = [
        (b3 >> 4) & 1, (b3 >> 5) & 1, (b3 >> 6) & 1, (b3 >> 7) & 1,    # A B X Y
        (b3 >> 0) & 1, (b3 >> 1) & 1,                                  # LB RB
        (b2 >> 5) & 1, (b2 >> 4) & 1,                                  # Back Start
        (b3 >> 2) & 1,                                                 # Guide
        (b2 >> 6) & 1, (b2 >> 7) & 1,                                  # L3 R3
    ]
    return axes, buttons


class Xbox360UsbJoy(Node):
    def __init__(self):
        super().__init__('xbox360_usb_joy')
        self.declare_parameter('publish_rate_hz', 50.0)
        self.declare_parameter('frame_id', 'joy')
        self.pub = self.create_publisher(Joy, 'joy', 10)
        self._axes = list(NEUTRAL_AXES)
        self._buttons = list(NEUTRAL_BUTTONS)
        self._connected = False
        self._lock = threading.Lock()
        self._run = True
        threading.Thread(target=self._reader, daemon=True).start()
        self.create_timer(1.0 / float(self.get_parameter('publish_rate_hz').value), self._publish)
        self.get_logger().info('xbox360_usb_joy: waiting for Xbox 360 controller (045e:028e) ...')

    def _open(self):
        import usb.core
        import usb.util
        dev = usb.core.find(idVendor=VENDOR, idProduct=PRODUCT)
        if dev is None:
            return None, None
        try:
            if dev.is_kernel_driver_active(0):
                dev.detach_kernel_driver(0)
        except (NotImplementedError, usb.core.USBError):
            pass
        dev.set_configuration()
        intf = dev.get_active_configuration()[(0, 0)]
        ep = usb.util.find_descriptor(
            intf, custom_match=lambda e: usb.util.endpoint_direction(e.bEndpointAddress) == usb.util.ENDPOINT_IN)
        return dev, ep

    def _set_state(self, axes, buttons, connected):
        with self._lock:
            self._axes, self._buttons = axes, buttons
            if connected != self._connected:
                self.get_logger().info('controller ' + ('connected' if connected else 'DISCONNECTED -> neutral'))
            self._connected = connected

    def _reader(self):
        import usb.core
        import usb.util
        while self._run:
            dev = None
            try:
                dev, ep = self._open()
                if dev is None:
                    self._set_state(list(NEUTRAL_AXES), list(NEUTRAL_BUTTONS), False)
                    time.sleep(1.0)
                    continue
                self._set_state(list(NEUTRAL_AXES), list(NEUTRAL_BUTTONS), True)
                while self._run:
                    try:
                        data = dev.read(ep.bEndpointAddress, 32, timeout=200)
                    except usb.core.USBTimeoutError:
                        continue
                    parsed = parse_xbox360_report(data)
                    if parsed:
                        self._set_state(parsed[0], parsed[1], True)
            except usb.core.USBError as e:
                self._set_state(list(NEUTRAL_AXES), list(NEUTRAL_BUTTONS), False)
                self.get_logger().warn(f'USB error: {e} (permissions? see README udev rule) -- retrying',
                                       throttle_duration_sec=5.0)
                time.sleep(1.0)
            finally:
                if dev is not None:
                    try:
                        usb.util.dispose_resources(dev)
                    except Exception:
                        pass

    def _publish(self):
        msg = Joy()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.get_parameter('frame_id').value
        with self._lock:
            msg.axes = [float(a) for a in self._axes]
            msg.buttons = [int(b) for b in self._buttons]
        self.pub.publish(msg)

    def destroy_node(self):
        self._run = False
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Xbox360UsbJoy()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
