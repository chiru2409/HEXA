#!/usr/bin/env python3
# encoding: utf-8
"""
sts3215_driver_node

Subscribes:  servo_controller   (hexapod_msgs/ServosPosition)  -> drives servos (leg AND arm IDs)
             arm_torque         (std_msgs/Bool)                -> torque on/off for arm_servo_ids ONLY
Publishes:   joint_raw_states   (sensor_msgs/JointState)       -> raw tick positions (name = str(servo_id))

This node is the single owner of the serial bus. The SO-ARM101 (IDs 19-24)
shares the bus with the legs (IDs 1-18); hexapod_arm talks to it through the
topics above. Leg servos get torque at startup; arm servos do NOT -- the arm
node enables them explicitly after calibration, so an unconfigured arm can
never jump to a stale goal position.

Keeps the same "publish a batch with a duration, board fans out to all
servos" pattern the stock ROSpider software uses, just talking real
SCServo protocol underneath instead of their board's firmware.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from hexapod_msgs.msg import ServosPosition

from sts3215_driver.scservo_protocol import SCServoBus


class STS3215DriverNode(Node):
    def __init__(self):
        super().__init__('sts3215_driver')

        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baudrate', 1000000)
        self.declare_parameter('servo_ids', list(range(1, 19)))       # legs: read + torque at startup
        self.declare_parameter('legs_enabled', True)                   # False = arm-only: never touch IDs 1-18
        self.declare_parameter('arm_servo_ids', list(range(19, 25)))  # arm: read only; torque via arm_torque
        self.declare_parameter('arm_publish_rate_hz', 15.0)
        # Gentler position loop for the arm (reduces jitter/hunting). Registers: 21=P, 22=D, 23=I
        # (EEPROM area, so the lock flag at 55 is cleared while writing). Values are LeRobot's SO-101 choice.
        self.declare_parameter('arm_tune_pid', False)
        self.declare_parameter('arm_p', 16)
        self.declare_parameter('arm_d', 32)
        self.declare_parameter('arm_i', 0)
        self.declare_parameter('publish_rate_hz', 20.0)
        self.declare_parameter('torque_on_startup', True)

        port = self.get_parameter('port').value
        baud = self.get_parameter('baudrate').value
        self.servo_ids = list(self.get_parameter('servo_ids').value)
        if not self.get_parameter('legs_enabled').value:
            self.servo_ids = []
            self.get_logger().info('legs_enabled:=false -- arm-only mode, leg servos 1-18 are ignored')
        rate = float(self.get_parameter('publish_rate_hz').value)
        self.arm_ids = list(self.get_parameter('arm_servo_ids').value)

        self.get_logger().info(f'Opening SCServo bus on {port} @ {baud}')
        self.bus = SCServoBus(port=port, baudrate=baud)

        if self.get_parameter('arm_tune_pid').value:
            p_, d_, i_ = (int(self.get_parameter(k).value) for k in ('arm_p', 'arm_d', 'arm_i'))
            for sid in self.arm_ids:
                self.bus.enable_torque(sid, False)      # never retune a servo that is holding load
                self.bus.write(sid, 55, [0])            # unlock EEPROM
                self.bus.write(sid, 21, [p_])
                self.bus.write(sid, 22, [d_])
                self.bus.write(sid, 23, [i_])
                self.bus.write(sid, 55, [1])            # lock
            self.get_logger().info(f'arm servos {self.arm_ids}: P={p_} D={d_} I={i_} (torque OFF until arm_node enables)')

        if self.get_parameter('torque_on_startup').value:
            for sid in self.servo_ids:
                self.bus.enable_torque(sid, True)

        self.sub = self.create_subscription(
            ServosPosition, 'servo_controller', self.on_servo_cmd, 10)

        self.create_subscription(Bool, 'arm_torque', self.on_arm_torque, 10)

        self.state_pub = self.create_publisher(JointState, 'joint_raw_states', 10)
        if self.servo_ids:
            self.timer = self.create_timer(1.0 / rate, lambda: self.publish_states(self.servo_ids))
        if self.arm_ids:
            arm_rate = float(self.get_parameter('arm_publish_rate_hz').value)
            self.arm_timer = self.create_timer(1.0 / arm_rate, lambda: self.publish_states(self.arm_ids))

        self.get_logger().info('sts3215_driver ready')

    def on_servo_cmd(self, msg: ServosPosition):
        duration_ms = max(0.0, msg.duration) * 1000.0
        batch = []
        for p in msg.position:
            batch.append((int(p.id), int(round(p.position)), duration_ms, 0))
        if batch:
            self.bus.sync_set_positions(batch)

    def on_arm_torque(self, msg: Bool):
        for sid in self.arm_ids:
            self.bus.enable_torque(sid, bool(msg.data))
        self.get_logger().info(f"arm torque {'ON' if msg.data else 'OFF'} ({self.arm_ids})")

    def publish_states(self, ids):
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        for sid in ids:
            pos = self.bus.read_position(sid)
            if pos is None:
                continue
            js.name.append(str(sid))
            js.position.append(float(pos))
        if js.name:
            self.state_pub.publish(js)


def main(args=None):
    rclpy.init(args=args)
    node = STS3215DriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.bus.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
