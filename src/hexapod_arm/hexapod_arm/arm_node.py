#!/usr/bin/env python3
# encoding: utf-8
"""
arm_node -- drives the SO-ARM101 on its own serial bus.

Subscribes
    arm/joint_cmd     sensor_msgs/JointState   names from {shoulder_pan, shoulder_lift,
                                               elbow_flex, wrist_flex, wrist_roll (rad),
                                               gripper (0 closed .. 1 open)}
    arm/ee_vel        geometry_msgs/Twist      tool velocity in arm_base (m/s, rad/s);
                                               integrated, auto-zeroes after 0.3 s silence.
                                               linear=xyz, angular.x=roll, .y=pitch, .z=yaw
    arm/ee_delta      geometry_msgs/Twist      one-shot tool delta (m, rad) -- used by the VLA bridge
    arm/gripper_cmd   std_msgs/Float32         0..1
    arm/gripper_vel   std_msgs/Float32         normalised units / s, integrated
    cmd_vel           geometry_msgs/Twist      only watched, to warn if the hexapod walks with the arm out
Publishes
    arm/joint_states  sensor_msgs/JointState   rad (+ 'gripper' 0..1)
    TF                arm_base -> arm_tool     from forward kinematics
Services
    arm/enable (SetBool: false = torque off, free to move by hand; true = hold current pose)
    arm/home (Trigger), arm/stow (Trigger)
    arm/save_home (Trigger), arm/save_stow (Trigger)   save the CURRENT measured pose (torque on or off)
"""
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32
from std_srvs.srv import SetBool, Trigger
from tf2_ros import TransformBroadcaster

from hexapod_arm.arm_calibration import ArmConfig, ARM_JOINTS, GRIPPER, USER_CONFIG
from hexapod_arm.arm_controller import ArmController, SimBus
from hexapod_arm.arm_kinematics import tool_quaternion


class ArmNode(Node):
    def __init__(self):
        super().__init__('arm_node')
        self.declare_parameter('config_file', '')
        self.declare_parameter('sim', False)
        # 'ros'    = share the leg driver's bus via topics (arm + legs on ONE board, default)
        # 'direct' = open the serial port ourselves (arm on its own board; stop sts3215_driver for that port)
        self.declare_parameter('bus_mode', 'ros')
        self.declare_parameter('port', '')                 # direct mode only; overrides config if set
        self.declare_parameter('control_rate_hz', 50.0)
        self.declare_parameter('state_rate_hz', 20.0)
        self.declare_parameter('max_joint_vel', 1.2)       # rad/s -- keep modest on a walking robot
        self.declare_parameter('gripper_rate', 1.5)
        self.declare_parameter('servo_speed', 2000)
        self.declare_parameter('torque_on_startup', True)
        self.declare_parameter('allow_uncalibrated', False)
        self.declare_parameter('tune_pid', False)          # SO-101 "smooth" P/I/D, see README
        self.declare_parameter('ee_vel_timeout_s', 0.3)
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('base_frame', 'arm_base')
        self.declare_parameter('tool_frame', 'arm_tool')

        self.cfg = ArmConfig.load(self.get_parameter('config_file').value or None)
        port = self.get_parameter('port').value or self.cfg.port

        if self.get_parameter('sim').value:
            self.bus = SimBus(self.cfg.servo_ids)
            self.get_logger().warn('arm_node running in SIM mode -- no hardware')
        elif self.get_parameter('bus_mode').value == 'ros':
            from hexapod_arm.ros_bus import RosBus
            self.bus = RosBus(self)
            self.get_logger().info('arm shares the leg bus through sts3215_driver '
                                   f'(servo IDs {self.cfg.servo_ids}); driver must be running')
        else:
            from sts3215_driver.scservo_protocol import SCServoBus
            self.get_logger().info(f'Opening arm bus on {port} @ {self.cfg.baudrate}')
            self.bus = SCServoBus(port=port, baudrate=self.cfg.baudrate)
            missing = [i for i in self.cfg.servo_ids if not self.bus.ping(i)]
            if missing:
                self.get_logger().error(f'No reply from arm servo IDs {missing} on {port}. Check power and wiring.')

        self.ctl = ArmController(
            self.cfg, self.bus,
            max_joint_vel=self.get_parameter('max_joint_vel').value,
            gripper_rate=self.get_parameter('gripper_rate').value,
            servo_speed=self.get_parameter('servo_speed').value)

        if self.get_parameter('tune_pid').value:
            if hasattr(self.bus, 'write'):
                self._tune_pid()
            else:
                self.get_logger().warn("tune_pid has no effect in bus_mode 'ros' -- set the sts3215_driver "
                                       "parameter arm_tune_pid:=true instead")

        self.base_frame = self.get_parameter('base_frame').value
        self.tool_frame = self.get_parameter('tool_frame').value
        self.vel_timeout = float(self.get_parameter('ee_vel_timeout_s').value)
        self._ee_vel = (0.0,) * 6
        self._ee_vel_t = 0.0
        self._grip_vel = 0.0
        self._grip_vel_t = 0.0
        self._last_step = time.monotonic()
        self._warned_walk = False

        self.create_subscription(JointState, 'arm/joint_cmd', self.on_joint_cmd, 10)
        self.create_subscription(Twist, 'arm/ee_vel', self.on_ee_vel, 10)
        self.create_subscription(Twist, 'arm/ee_delta', self.on_ee_delta, 10)
        self.create_subscription(Float32, 'arm/gripper_cmd', lambda m: self.ctl.set_gripper(m.data), 10)
        self.create_subscription(Float32, 'arm/gripper_vel', self.on_gripper_vel, 10)
        self.create_subscription(Twist, 'cmd_vel', self.on_walk_cmd, 10)
        self.state_pub = self.create_publisher(JointState, 'arm/joint_states', 10)
        self.target_pub = self.create_publisher(JointState, 'arm/joint_targets', 10)
        self.tf_pub = TransformBroadcaster(self) if self.get_parameter('publish_tf').value else None

        self.create_service(SetBool, 'arm/enable', self.srv_enable)
        self.create_service(Trigger, 'arm/home', lambda q, r: self._goto_named('home', r))
        self.create_service(Trigger, 'arm/stow', lambda q, r: self._goto_named('stow', r))
        self.create_service(Trigger, 'arm/save_home', lambda q, r: self._save_pose('home', r))
        self.create_service(Trigger, 'arm/save_stow', lambda q, r: self._save_pose('stow', r))

        self.create_timer(1.0 / float(self.get_parameter('control_rate_hz').value), self.control_tick)
        self.create_timer(1.0 / float(self.get_parameter('state_rate_hz').value), self.state_tick)
        self.create_timer(10.0, self.health_tick)

        self._startup_pending = bool(self.get_parameter('torque_on_startup').value)
        if self._startup_pending and not (self.cfg.calibrated or self.get_parameter('allow_uncalibrated').value):
            self.get_logger().warn(
                'arm is NOT calibrated -- torque left OFF. Run `ros2 run hexapod_arm arm_calibrate`, '
                'or set allow_uncalibrated:=true (not recommended).')
            self._startup_pending = False
        # retried until the driver is publishing arm positions (needed so torque-on holds the CURRENT pose)
        self._startup_timer = self.create_timer(0.5, self.startup_tick)
        self.get_logger().info('arm_node ready')

    # ---------- setup helpers ----------

    def _tune_pid(self):
        """Gentler position loop (values used by LeRobot's SO-101 setup). EEPROM -> unlock/lock."""
        for sid in self.cfg.servo_ids:
            self.bus.write(sid, 55, [0])            # unlock EEPROM
            self.bus.write(sid, 21, [16])           # P
            self.bus.write(sid, 22, [32])           # D
            self.bus.write(sid, 23, [0])            # I
            self.bus.write(sid, 55, [1])            # lock
        self.get_logger().info('applied P=16 D=32 I=0 to arm servos')

    def startup_tick(self):
        if not self._startup_pending:
            self._startup_timer.cancel()
            return
        if self.ctl.enable(True):
            self.get_logger().info('arm torque ON (holding current pose)')
            self._startup_pending = False
            self._startup_timer.cancel()
        else:
            self.get_logger().warn('waiting for arm servo readings (is sts3215_driver running? '
                                   'are servo IDs 19-24 powered?) ...', throttle_duration_sec=5.0)

    # ---------- callbacks ----------

    def on_joint_cmd(self, msg: JointState):
        self.ctl.set_joint_targets({n: p for n, p in zip(msg.name, msg.position)
                                    if n in ARM_JOINTS or n == GRIPPER})

    def on_ee_vel(self, msg: Twist):
        self._ee_vel = (msg.linear.x, msg.linear.y, msg.linear.z,
                        msg.angular.x, msg.angular.y, msg.angular.z)
        self._ee_vel_t = time.monotonic()

    def on_ee_delta(self, msg: Twist):
        if self.ctl.enabled:
            self.ctl.apply_ee_delta((msg.linear.x, msg.linear.y, msg.linear.z,
                                     msg.angular.x, msg.angular.y, msg.angular.z))

    def on_gripper_vel(self, msg: Float32):
        self._grip_vel = float(msg.data)
        self._grip_vel_t = time.monotonic()

    def on_walk_cmd(self, msg: Twist):
        moving = abs(msg.linear.x) + abs(msg.linear.y) + abs(msg.angular.z) > 1e-3
        if moving and self.ctl.enabled and not self._warned_walk:
            x, y, z, _p, _r = self.ctl.current_pose()
            if math.hypot(x, y) > 0.12:
                self.get_logger().warn(
                    'hexapod is walking with the arm extended -- this shifts the centre of mass. '
                    'Call arm/stow first.')
                self._warned_walk = True
        if not moving:
            self._warned_walk = False

    def srv_enable(self, req, res):
        res.success = self.ctl.enable(bool(req.data))
        res.message = 'torque ' + ('on' if self.ctl.enabled else 'off')
        return res

    def _goto_named(self, name, res):
        if not self.ctl.enabled:
            res.success, res.message = False, 'arm torque is off'
            return res
        q = self.ctl.pose_joints(name)
        if q is None:
            res.success = False
            res.message = (f"no '{name}' pose recorded -- run arm_calibrate and capture it"
                           if name == 'stow' else f"'{name}' pose unavailable")
            return res
        self.ctl.set_joint_targets(q)
        res.success, res.message = True, f'moving to {name}'
        return res

    def _save_pose(self, name, res):
        if not self.cfg.calibrated:
            res.success, res.message = False, 'arm is not calibrated; run arm_calibrate first'
            return res
        pose = self.ctl.capture_pose()
        if pose is None:
            res.success, res.message = False, 'could not read every arm servo (is sts3215_driver running?)'
            return res
        bad = [n for n, v in pose.items() if not self.cfg.joints[n].within_limits(v)]
        if bad:
            res.success, res.message = False, f'not saved: {bad} outside the calibrated range'
            return res
        self.cfg.poses[name] = pose
        try:
            path = self.cfg.save(self.get_parameter('config_file').value or USER_CONFIG)
        except OSError as exc:
            res.success, res.message = False, f'pose captured but could not write the config: {exc}'
            return res
        self.get_logger().info(f"saved {name} pose {pose} to {path}")
        res.success, res.message = True, f"{name} pose saved to {path}: {pose}"
        return res

    # ---------- timers ----------

    def control_tick(self):
        now = time.monotonic()
        dt = min(now - self._last_step, 0.1)
        self._last_step = now
        if not self.ctl.enabled:
            return
        if now - self._ee_vel_t < self.vel_timeout and any(self._ee_vel):
            self.ctl.apply_ee_delta(tuple(v * dt for v in self._ee_vel))
        if now - self._grip_vel_t < self.vel_timeout and self._grip_vel:
            self.ctl.nudge_gripper(self._grip_vel, dt)
        self.ctl.step(dt)

    def state_tick(self):
        if not self.ctl.read_hardware():
            return
        js = JointState()
        stamp = self.get_clock().now().to_msg()
        js.header.stamp = stamp
        js.name = list(ARM_JOINTS) + [GRIPPER]
        js.position = [self.ctl.q_meas[n] for n in ARM_JOINTS] + [self.ctl.grip_meas]
        self.state_pub.publish(js)

        # Publish the actual position targets sent through the arm controller.
        # This is the action label for imitation-learning recordings; the measured
        # state above remains the observation.
        target = JointState()
        target.header.stamp = stamp
        target.name = list(ARM_JOINTS) + [GRIPPER]
        target.position = [self.ctl.q_target[n] for n in ARM_JOINTS] + [self.ctl.grip_target]
        self.target_pub.publish(target)

        if self.tf_pub:
            x, y, z, pitch, roll = self.ctl.current_pose()
            pan = self.ctl.q_meas['shoulder_pan']
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.base_frame
            t.child_frame_id = self.tool_frame
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
            q = tool_quaternion(pan, pitch, roll)
            t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
            self.tf_pub.sendTransform(t)

    def health_tick(self):
        if self.get_parameter('sim').value or not hasattr(self.bus, 'read_voltage_temp'):
            return
        for sid in self.cfg.servo_ids:
            vt = self.bus.read_voltage_temp(sid)
            if vt is None:
                continue
            volts, temp = vt
            if temp >= 60:
                self.get_logger().warn(f'arm servo {sid} is hot: {temp} C')
            if volts < 6.0:
                self.get_logger().warn(f'arm servo {sid} low voltage: {volts:.1f} V (brown-out risk)')


def main(args=None):
    rclpy.init(args=args)
    node = ArmNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if hasattr(node.bus, 'close'):
            node.bus.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
