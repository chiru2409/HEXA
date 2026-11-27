#!/usr/bin/env python3
# encoding: utf-8
"""
vla_client_node -- Jetson-side bridge to a remote VLA policy server (OpenVLA).

OpenVLA-7B does not fit on an Orin Nano 8 GB, so inference runs on a GPU
machine (see vla_server/openvla_server.py) and this node:

    camera JPEG + joint state + instruction  --HTTP-->  server
    7-D action [dx dy dz droll dpitch dyaw gripper]  <--  server
    --> clamps/scales --> arm/ee_delta + arm/gripper_cmd

SAFETY (all on by default):
    * dry_run:=true  -- actions are logged, NOT sent to the arm. Watch the
      numbers first, then set dry_run:=false.
    * starts DISABLED; enable with `ros2 service call /vla/enable std_srvs/srv/SetBool "{data: true}"`
    * every step is clamped (max_step_m / max_step_rad), loop stops after max_steps
    * server errors/timeouts stop the loop instead of repeating stale actions

Set the task:  ros2 topic pub --once /vla/instruction std_msgs/msg/String "{data: 'pick up the red cup'}"
"""
import base64
import json
import threading
import time
import urllib.error
import urllib.request

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import CompressedImage, JointState
from std_msgs.msg import Float32, String
from std_srvs.srv import SetBool


def clamp(v, lim):
    return max(-lim, min(lim, v))


def map_gripper(value, mode, invert):
    """Normalise the policy's gripper output to 0 (closed) .. 1 (open)."""
    if mode == 'signed':          # -1..1
        value = (value + 1.0) / 2.0
    value = max(0.0, min(1.0, value))
    return 1.0 - value if invert else value


class VlaClient(Node):
    def __init__(self):
        super().__init__('vla_client')
        self.declare_parameter('server_url', 'http://192.168.1.50:8000/act')
        self.declare_parameter('rate_hz', 3.0)
        self.declare_parameter('timeout_s', 3.0)
        self.declare_parameter('dry_run', True)
        self.declare_parameter('max_steps', 150)
        self.declare_parameter('pos_scale', 1.0)         # multiply policy metres
        self.declare_parameter('rot_scale', 1.0)
        self.declare_parameter('max_step_m', 0.015)
        self.declare_parameter('max_step_rad', 0.10)
        self.declare_parameter('gripper_mode', 'unit')   # 'unit' (0..1) or 'signed' (-1..1)
        self.declare_parameter('gripper_invert', False)  # set True if policy's 1 means CLOSED
        self.declare_parameter('unnorm_key', '')         # dataset-statistics key on the server
        self.declare_parameter('image_topic', 'arm_camera/image_raw/compressed')

        self.lock = threading.Lock()
        self.latest_jpeg = None
        self.latest_stamp = 0.0
        self.state = {}
        self.instruction = ''
        self.enabled = False
        self.steps = 0

        self.create_subscription(CompressedImage, self.get_parameter('image_topic').value, self.on_image, 2)
        self.create_subscription(JointState, 'arm/joint_states', self.on_state, 5)
        self.create_subscription(String, 'vla/instruction', self.on_instruction, 5)
        self.create_service(SetBool, 'vla/enable', self.srv_enable)
        self.delta_pub = self.create_publisher(Twist, 'arm/ee_delta', 5)
        self.grip_pub = self.create_publisher(Float32, 'arm/gripper_cmd', 5)
        self.raw_pub = self.create_publisher(String, 'vla/last_action', 5)

        self._run = True
        threading.Thread(target=self._loop, daemon=True).start()
        self.get_logger().info(
            f"vla_client ready (DISABLED, dry_run={self.get_parameter('dry_run').value}) "
            f"-> {self.get_parameter('server_url').value}")

    # ---- callbacks ----
    def on_image(self, msg):
        with self.lock:
            self.latest_jpeg = bytes(msg.data)
            self.latest_stamp = time.monotonic()

    def on_state(self, msg):
        self.state = dict(zip(msg.name, msg.position))

    def on_instruction(self, msg):
        self.instruction = msg.data.strip()
        self.steps = 0
        self.get_logger().info(f"instruction: '{self.instruction}'")

    def srv_enable(self, req, res):
        if req.data and not self.instruction:
            res.success, res.message = False, 'set vla/instruction first'
            return res
        self.enabled = bool(req.data)
        self.steps = 0
        res.success, res.message = True, 'VLA ' + ('ENABLED' if self.enabled else 'disabled')
        self.get_logger().info(res.message)
        return res

    # ---- worker ----
    def _query(self):
        with self.lock:
            jpeg, age = self.latest_jpeg, time.monotonic() - self.latest_stamp
        if jpeg is None or age > 1.0:
            raise RuntimeError('no fresh camera image (is webcam_node running?)')
        body = json.dumps({
            'image_b64': base64.b64encode(jpeg).decode('ascii'),
            'instruction': self.instruction,
            'state': self.state,
            'unnorm_key': self.get_parameter('unnorm_key').value or None,
        }).encode()
        req = urllib.request.Request(self.get_parameter('server_url').value, data=body,
                                     headers={'Content-Type': 'application/json'})
        with urllib.request.urlopen(req, timeout=float(self.get_parameter('timeout_s').value)) as r:
            out = json.loads(r.read())
        a = out['action']
        if len(a) != 7:
            raise RuntimeError(f'expected 7-D action, got {len(a)}')
        return [float(v) for v in a]

    def _loop(self):
        while self._run and rclpy.ok():
            t0 = time.monotonic()
            if self.enabled:
                try:
                    a = self._query()
                    self._execute(a)
                except (urllib.error.URLError, TimeoutError, RuntimeError, ValueError, KeyError) as e:
                    self.get_logger().error(f'VLA step failed, stopping: {e}')
                    self.enabled = False
            period = 1.0 / float(self.get_parameter('rate_hz').value)
            time.sleep(max(0.01, period - (time.monotonic() - t0)))

    def _execute(self, a):
        g = self.get_parameter
        ps, rs = float(g('pos_scale').value), float(g('rot_scale').value)
        mm, mr = float(g('max_step_m').value), float(g('max_step_rad').value)
        dx, dy, dz = (clamp(a[i] * ps, mm) for i in range(3))
        dr, dp, dyaw = (clamp(a[i] * rs, mr) for i in range(3, 6))
        grip = map_gripper(a[6], g('gripper_mode').value, bool(g('gripper_invert').value))

        self.raw_pub.publish(String(data=json.dumps(
            {'raw': [round(v, 4) for v in a], 'sent': [dx, dy, dz, dr, dp, dyaw, grip]})))
        self.steps += 1
        if g('dry_run').value:
            self.get_logger().info(
                f'[dry-run {self.steps}] d=({dx:+.3f},{dy:+.3f},{dz:+.3f}) m  '
                f'rpy=({dr:+.3f},{dp:+.3f},{dyaw:+.3f}) rad  grip={grip:.2f}')
        else:
            tw = Twist()
            tw.linear.x, tw.linear.y, tw.linear.z = dx, dy, dz
            tw.angular.x, tw.angular.y, tw.angular.z = dr, dp, dyaw
            self.delta_pub.publish(tw)
            self.grip_pub.publish(Float32(data=float(grip)))
        if self.steps >= int(g('max_steps').value):
            self.get_logger().warn('max_steps reached -- VLA disabled')
            self.enabled = False

    def destroy_node(self):
        self._run = False
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = VlaClient()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
