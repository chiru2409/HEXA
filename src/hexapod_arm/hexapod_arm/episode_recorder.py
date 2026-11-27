#!/usr/bin/env python3
# encoding: utf-8
"""
episode_recorder -- records teleoperated demonstrations for fine-tuning a VLA.

Stock OpenVLA was trained on other robots; to make it work on THIS arm you
fine-tune it (LoRA) on demonstrations from THIS arm and THIS camera. Drive the
arm with arm_xbox_teleop while this node records.

    Start button (7)  toggles recording      (or `ros2 service call /recorder/toggle std_srvs/srv/Trigger`)

Each episode is a folder under ~/hexapod_data/:
    episode_0007/000000.jpg ...        camera frames at `rate_hz`
    episode_0007/data.jsonl            one line per frame: time, joint state, commanded
                                       joint targets, tool velocity, gripper velocity, dt
    episode_0007/meta.json             instruction, rate, calibration snapshot

Joint-position actions are recorded in `action` (radians for arm joints,
0..1 for gripper). `ee_vel` and `gripper_vel` remain in the raw log for
diagnostics. Conversion to LeRobot format is done offline.
"""
import json
import os
import threading
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import CompressedImage, JointState, Joy
from std_msgs.msg import Float32
from std_srvs.srv import Trigger


class EpisodeRecorder(Node):
    def __init__(self):
        super().__init__('episode_recorder')
        self.declare_parameter('out_dir', os.path.expanduser('~/hexapod_data'))
        self.declare_parameter('instruction', 'pick up the object')
        self.declare_parameter('rate_hz', 5.0)
        self.declare_parameter('button_toggle', 7)
        self.out_dir = self.get_parameter('out_dir').value
        os.makedirs(self.out_dir, exist_ok=True)

        self.lock = threading.Lock()
        self.jpeg = None
        self.state = {}
        self.target = {}
        self.target_t = 0.0
        self.vel = [0.0] * 6
        self.grip_vel = 0.0
        self.vel_t = 0.0
        self.recording = False
        self._prev_btn = False
        self._dir = None
        self._idx = 0
        self._fh = None
        self._last_t = 0.0

        self.create_subscription(CompressedImage, 'arm_camera/image_raw/compressed', self.on_image, 2)
        self.create_subscription(JointState, 'arm/joint_states', self.on_state, 5)
        self.create_subscription(JointState, 'arm/joint_targets', self.on_target, 5)
        self.create_subscription(Twist, 'arm/ee_vel', self.on_vel, 10)
        self.create_subscription(Float32, 'arm/gripper_vel', self.on_gvel, 10)
        self.create_subscription(Joy, 'joy', self.on_joy, 10)
        self.create_service(Trigger, 'recorder/toggle', self.srv_toggle)
        self.create_timer(1.0 / float(self.get_parameter('rate_hz').value), self.tick)
        self.get_logger().info('episode_recorder ready (Start button toggles recording)')

    def on_image(self, m):
        with self.lock:
            self.jpeg = bytes(m.data)

    def on_state(self, m):
        self.state = dict(zip(m.name, [round(p, 5) for p in m.position]))

    def on_target(self, m):
        self.target = dict(zip(m.name, [round(p, 5) for p in m.position]))
        self.target_t = time.monotonic()

    def on_vel(self, m):
        self.vel = [m.linear.x, m.linear.y, m.linear.z, m.angular.x, m.angular.y, m.angular.z]
        self.vel_t = time.monotonic()

    def on_gvel(self, m):
        self.grip_vel = float(m.data)

    def on_joy(self, m):
        i = int(self.get_parameter('button_toggle').value)
        b = bool(m.buttons[i]) if 0 <= i < len(m.buttons) else False
        if b and not self._prev_btn:
            self.toggle()
        self._prev_btn = b

    def srv_toggle(self, req, res):
        res.message = self.toggle()
        res.success = True
        return res

    def toggle(self):
        if not self.recording:
            n = 1 + max([int(d.split('_')[1]) for d in os.listdir(self.out_dir)
                         if d.startswith('episode_') and d.split('_')[1].isdigit()] or [0])
            self._dir = os.path.join(self.out_dir, f'episode_{n:04d}')
            os.makedirs(self._dir)
            self._fh = open(os.path.join(self._dir, 'data.jsonl'), 'w')
            with open(os.path.join(self._dir, 'meta.json'), 'w') as f:
                json.dump({'instruction': self.get_parameter('instruction').value,
                           'rate_hz': self.get_parameter('rate_hz').value,
                           'started': time.time(),
                           'robot_type': 'hexapod_arm_ros',
                           'state_fields': ['shoulder_pan', 'shoulder_lift', 'elbow_flex',
                                            'wrist_flex', 'wrist_roll', 'gripper'],
                           'action_fields': ['shoulder_pan', 'shoulder_lift', 'elbow_flex',
                                             'wrist_flex', 'wrist_roll', 'gripper'],
                           'action_representation': 'joint_position_targets_rad_gripper_0_to_1'}, f)
            self._idx, self._last_t, self.recording = 0, time.monotonic(), True
            msg = f'RECORDING -> {self._dir}'
        else:
            self.recording = False
            self._fh.close()
            msg = f'stopped: {self._idx} frames in {self._dir}'
        self.get_logger().info(msg)
        return msg

    def tick(self):
        if not self.recording:
            return
        with self.lock:
            jpeg = self.jpeg
        if jpeg is None or not self.state:
            return
        now = time.monotonic()
        fresh = (now - self.vel_t) < 0.3
        # Joint-position targets remain the desired action until replaced.
        # Unlike velocity commands, they must not expire between controller
        # updates; doing so produced null actions during otherwise valid demos.
        joint_names = ('shoulder_pan', 'shoulder_lift', 'elbow_flex',
                       'wrist_flex', 'wrist_roll', 'gripper')
        action = self.target if all(name in self.target for name in joint_names) else self.state
        name = f'{self._idx:06d}.jpg'
        with open(os.path.join(self._dir, name), 'wb') as f:
            f.write(jpeg)
        self._fh.write(json.dumps({
            'frame': name, 't': time.time(), 'dt': now - self._last_t, 'state': self.state,
            'action': {joint: action[joint] for joint in joint_names},
            'ee_vel': self.vel if fresh else [0.0] * 6,
            'gripper_vel': self.grip_vel if fresh else 0.0}) + '\n')
        self._fh.flush()
        self._last_t = now
        self._idx += 1


def main(args=None):
    rclpy.init(args=args)
    node = EpisodeRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.recording:
            node.toggle()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
