#!/usr/bin/env python3
"""SmolVLA-to-ROS bridge for the arm's six absolute joint targets.

The policy stays disabled until /smolvla/enable is explicitly set true. It
defaults to dry-run and requires a fresh camera frame and joint state before
each run. Actions are clamped around measured joint positions before publish.
"""
import base64
import json
import threading
import time
import urllib.error
import urllib.request

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool

from hexapod_arm.chunk_player import ChunkPlayer


JOINTS = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
)
class SmolVLAClient(Node):
    def __init__(self):
        super().__init__("smolvla_client")
        self.declare_parameter("server_url", "")
        self.declare_parameter("api_token", "")
        self.declare_parameter("timeout_s", 20.0)
        self.declare_parameter("instruction", "Pick up the box and place it in the target area")
        self.declare_parameter("dry_run", True)
        self.declare_parameter("rate_hz", 10.0)
        self.declare_parameter("max_steps", 200)
        self.declare_parameter("max_joint_delta_rad", 0.08)
        self.declare_parameter("max_gripper_delta", 0.03)
        self.declare_parameter("image_topic", "arm_camera/image_raw/compressed")
        # chunk mode: fetch a block of actions per request and play it back at rate_hz
        self.declare_parameter("chunk_mode", True)
        self.declare_parameter("chunk_n", 10)
        self.declare_parameter("prefetch_steps", 4)
        self.declare_parameter("blend_steps", 3)

        if not self.get_parameter("server_url").value:
            raise RuntimeError("Set server_url to the authenticated Colab SmolVLA endpoint")
        if not self.get_parameter("api_token").value:
            raise RuntimeError("Set api_token to the token printed by the Colab inference server")

        self.lock = threading.Lock()
        self.jpeg = None
        self.image_time = 0.0
        self.state = None
        self.state_time = 0.0
        self.instruction = self.get_parameter("instruction").value.strip()
        self.enabled = False
        self.steps = 0
        self.need_reset = True  # tell the server to clear its action-chunk queue
        self.gen = 0            # bumped on enable/disable/instruction change; drops stale results
        self._req_active = False
        self._result = None
        self._error = None
        self.player = ChunkPlayer(
            int(self.get_parameter("prefetch_steps").value),
            int(self.get_parameter("blend_steps").value),
        )

        self.create_subscription(
            CompressedImage, self.get_parameter("image_topic").value, self.on_image, 2
        )
        self.create_subscription(JointState, "arm/joint_states", self.on_state, 5)
        self.create_subscription(String, "smolvla/instruction", self.on_instruction, 5)
        self.create_service(SetBool, "smolvla/enable", self.srv_enable)
        self.command_pub = self.create_publisher(JointState, "arm/joint_cmd", 5)
        self.action_pub = self.create_publisher(String, "smolvla/last_action", 5)

        self._run = True
        self.worker = threading.Thread(target=self._loop, daemon=True)
        self.worker.start()
        self.get_logger().info(
            f"SmolVLA bridge ready, disabled, dry_run={self.get_parameter('dry_run').value}"
        )

    def on_image(self, msg):
        with self.lock:
            self.jpeg = bytes(msg.data)
            self.image_time = time.monotonic()

    def on_state(self, msg):
        values = dict(zip(msg.name, msg.position))
        if all(name in values for name in JOINTS):
            with self.lock:
                self.state = np.asarray([values[name] for name in JOINTS], dtype=np.float32)
                self.state_time = time.monotonic()

    def on_instruction(self, msg):
        with self.lock:
            self.instruction = msg.data.strip()
            self.steps = 0
            self.enabled = False
            self.need_reset = True
            self.gen += 1
        self.get_logger().info(f"instruction set; policy disabled: {self.instruction!r}")

    def srv_enable(self, req, res):
        with self.lock:
            fresh = (
                self.jpeg is not None
                and self.state is not None
                and time.monotonic() - self.image_time < 1.0
                and time.monotonic() - self.state_time < 1.0
            )
            if req.data and (not self.instruction or not fresh):
                res.success = False
                res.message = "set an instruction and ensure camera/state are publishing fresh data"
                return res
            self.enabled = bool(req.data)
            self.steps = 0
            self.need_reset = True
            self.gen += 1
        res.success = True
        res.message = "SmolVLA " + ("enabled" if req.data else "disabled")
        self.get_logger().warn(res.message)
        return res

    def _infer_one(self, jpeg, state, task, reset=False):
        payload = json.dumps({
            "image_b64": base64.b64encode(jpeg).decode("ascii"),
            "state": state.tolist(),
            "instruction": task,
            "reset": bool(reset),
        }).encode("utf-8")
        request = urllib.request.Request(
            self.get_parameter("server_url").value.rstrip("/") + "/act",
            data=payload,
            headers={
                "Content-Type": "application/json",
                "Authorization": "Bearer " + self.get_parameter("api_token").value,
            },
            method="POST",
        )
        try:
            with urllib.request.urlopen(
                request, timeout=float(self.get_parameter("timeout_s").value)
            ) as response:
                result = json.loads(response.read())
        except urllib.error.HTTPError as exc:
            detail = exc.read().decode("utf-8", errors="replace")
            raise RuntimeError(f"Colab inference HTTP {exc.code}: {detail}") from exc
        except (urllib.error.URLError, TimeoutError) as exc:
            raise RuntimeError(f"Colab inference request failed: {exc}") from exc
        action = np.asarray(result.get("action", []), dtype=np.float32).reshape(-1)
        if action.size != len(JOINTS) or not np.isfinite(action).all():
            raise RuntimeError(f"expected six finite joint targets, got {action}")
        return action.astype(np.float32)

    def _post(self, payload):
        request = urllib.request.Request(
            self.get_parameter("server_url").value.rstrip("/") + "/act",
            data=json.dumps(payload).encode("utf-8"),
            headers={
                "Content-Type": "application/json",
                "Authorization": "Bearer " + self.get_parameter("api_token").value,
            },
            method="POST",
        )
        try:
            with urllib.request.urlopen(
                request, timeout=float(self.get_parameter("timeout_s").value)
            ) as response:
                return json.loads(response.read())
        except urllib.error.HTTPError as exc:
            detail = exc.read().decode("utf-8", errors="replace")
            raise RuntimeError(f"Colab inference HTTP {exc.code}: {detail}") from exc
        except (urllib.error.URLError, TimeoutError) as exc:
            raise RuntimeError(f"Colab inference request failed: {exc}") from exc

    def _request_chunk(self, jpeg, state, task, reset, gen, t_req):
        try:
            result = self._post({
                "image_b64": base64.b64encode(jpeg).decode("ascii"),
                "state": state.tolist(),
                "instruction": task,
                "reset": bool(reset),
                "chunk": True,
                "n": int(self.get_parameter("chunk_n").value),
            })
            actions = np.asarray(result.get("actions", []), dtype=np.float32)
            if actions.ndim != 2 or actions.shape[1] != len(JOINTS) or actions.shape[0] < 1 \
                    or not np.isfinite(actions).all():
                raise RuntimeError(f"bad action chunk shape {actions.shape}")
            with self.lock:
                if gen == self.gen:
                    self._result = (actions, t_req)
        except Exception as exc:
            with self.lock:
                if gen == self.gen:
                    self._error = exc
        finally:
            with self.lock:
                self._req_active = False

    def _clamp_and_publish(self, target, current_state):
        raw_target = target.copy()
        delta_limit = float(self.get_parameter("max_joint_delta_rad").value)
        target[:5] = np.clip(target[:5], current_state[:5] - delta_limit,
                             current_state[:5] + delta_limit)
        gripper_delta = float(self.get_parameter("max_gripper_delta").value)
        target[5] = np.clip(target[5], current_state[5] - gripper_delta,
                            current_state[5] + gripper_delta)
        target[5] = np.clip(target[5], 0.0, 1.0)
        self.steps += 1
        report = {"step": self.steps, "measured_state": current_state.tolist(),
                  "model_action": raw_target.tolist(), "joint_targets": target.tolist()}
        self.action_pub.publish(String(data=json.dumps(report)))
        if self.get_parameter("dry_run").value:
            self.get_logger().info(
                f"[dry-run {self.steps}] model={np.round(raw_target, 3).tolist()} "
                f"measured={np.round(current_state, 3).tolist()} "
                f"clamped={np.round(target, 3).tolist()}")
        else:
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = list(JOINTS)
            msg.position = target.tolist()
            self.command_pub.publish(msg)

    def _loop_chunk(self):
        period = 1.0 / max(1.0, float(self.get_parameter("rate_hz").value))
        next_t = time.monotonic()
        loop_gen = -1
        while self._run and rclpy.ok():
            next_t += period
            now = time.monotonic()
            with self.lock:
                enabled = self.enabled
                gen = self.gen
                jpeg = self.jpeg
                state = None if self.state is None else self.state.copy()
                image_age = now - self.image_time
                state_age = now - self.state_time
                task = self.instruction
                result, self._result = self._result, None
                error, self._error = self._error, None
                active = self._req_active
            if gen != loop_gen:
                self.player.clear()
                loop_gen = gen
            if enabled:
                try:
                    if error is not None:
                        raise error
                    if jpeg is None or state is None or image_age > 1.0 or state_age > 1.0:
                        raise RuntimeError("camera or joint state became stale; policy stopped")
                    if result is not None:
                        actions, t_req = result
                        self.player.on_chunk(actions, int((now - t_req) / period))
                    if self.player.need_request() and not active:
                        with self.lock:
                            reset = self.need_reset
                            self.need_reset = False
                            self._req_active = True
                        threading.Thread(
                            target=self._request_chunk,
                            args=(jpeg, state, task, reset, gen, now), daemon=True,
                        ).start()
                    action = self.player.next_action()
                    if action is not None:
                        self._clamp_and_publish(action.copy(), state)
                        if self.steps >= int(self.get_parameter("max_steps").value):
                            with self.lock:
                                self.enabled = False
                            self.get_logger().warn("max_steps reached; SmolVLA stopped")
                except Exception as exc:
                    with self.lock:
                        self.enabled = False
                    self.get_logger().error(f"SmolVLA stopped: {exc}")
            time.sleep(max(0.0, next_t - time.monotonic()))
            if time.monotonic() - next_t > 1.0:
                next_t = time.monotonic()

    def _loop(self):
        if self.get_parameter("chunk_mode").value:
            return self._loop_chunk()
        period = 1.0 / max(1.0, float(self.get_parameter("rate_hz").value))
        while self._run and rclpy.ok():
            started = time.monotonic()
            with self.lock:
                enabled = self.enabled
                jpeg = self.jpeg
                state = None if self.state is None else self.state.copy()
                image_age = started - self.image_time
                state_age = started - self.state_time
                task = self.instruction
                reset = self.need_reset
            if enabled:
                try:
                    if jpeg is None or state is None or image_age > 1.0 or state_age > 1.0:
                        raise RuntimeError("camera or joint state became stale; policy stopped")
                    target = self._infer_one(jpeg, state, task, reset)
                    if reset:
                        with self.lock:
                            self.need_reset = False
                    with self.lock:
                        current_state = None if self.state is None else self.state.copy()
                        current_age = time.monotonic() - self.state_time
                    if current_state is None or current_age > 1.0:
                        raise RuntimeError("joint state became stale during inference; policy stopped")
                    raw_target = target.copy()
                    delta_limit = float(self.get_parameter("max_joint_delta_rad").value)
                    target[:5] = np.clip(
                        target[:5], current_state[:5] - delta_limit,
                        current_state[:5] + delta_limit,
                    )
                    gripper_delta = float(self.get_parameter("max_gripper_delta").value)
                    target[5] = np.clip(
                        target[5], current_state[5] - gripper_delta,
                        current_state[5] + gripper_delta,
                    )
                    target[5] = np.clip(target[5], 0.0, 1.0)
                    self.steps += 1
                    report = {
                        "step": self.steps,
                        "measured_state": current_state.tolist(),
                        "model_action": raw_target.tolist(),
                        "joint_targets": target.tolist(),
                    }
                    self.action_pub.publish(String(data=json.dumps(report)))
                    if self.get_parameter("dry_run").value:
                        self.get_logger().info(
                            f"[dry-run {self.steps}] model={np.round(raw_target, 3).tolist()} "
                            f"measured={np.round(current_state, 3).tolist()} "
                            f"clamped={np.round(target, 3).tolist()}"
                        )
                    else:
                        msg = JointState()
                        msg.header.stamp = self.get_clock().now().to_msg()
                        msg.name = list(JOINTS)
                        msg.position = target.tolist()
                        self.command_pub.publish(msg)
                    if self.steps >= int(self.get_parameter("max_steps").value):
                        with self.lock:
                            self.enabled = False
                        self.get_logger().warn("max_steps reached; SmolVLA stopped")
                except Exception as exc:
                    with self.lock:
                        self.enabled = False
                    self.get_logger().error(f"SmolVLA stopped: {exc}")
            time.sleep(max(0.01, period - (time.monotonic() - started)))

    def destroy_node(self):
        self._run = False
        self.worker.join(timeout=2.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SmolVLAClient()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
