#!/usr/bin/env python3
"""Authenticated temporary SmolVLA inference endpoint for a Colab GPU runtime."""
from __future__ import annotations

import argparse
import base64
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import os
import re
import secrets
import subprocess
import threading
import time
from urllib.parse import urlparse

import numpy as np
import torch
from PIL import Image


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--checkpoint",
        default="/content/drive/MyDrive/hexapod_training/smolvla_hexapod/checkpoints/last/pretrained_model",
    )
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--policy", choices=("smolvla", "act"), default="smolvla",
                        help="policy type the checkpoint was trained with")
    args = parser.parse_args()

    if not torch.cuda.is_available():
        raise RuntimeError("Enable a GPU runtime in Colab before starting the inference server")
    if not os.path.isdir(args.checkpoint):
        raise FileNotFoundError(f"SmolVLA checkpoint folder not found: {args.checkpoint}")

    from lerobot.policies.factory import make_pre_post_processors
    if args.policy == "act":
        from lerobot.policies.act.modeling_act import ACTPolicy as PolicyClass
    else:
        from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy as PolicyClass
    from lerobot.policies.utils import prepare_observation_for_inference

    device = torch.device("cuda")
    policy = PolicyClass.from_pretrained(args.checkpoint).to(device).eval()
    preprocessor, postprocessor = make_pre_post_processors(
        policy.config, pretrained_path=args.checkpoint
    )
    token = secrets.token_urlsafe(32)
    inference_lock = threading.Lock()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, _format, *_args):
            return

        def send_json(self, status, body):
            data = json.dumps(body).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if urlparse(self.path).path == "/health":
                self.send_json(200, {"ok": True, "device": str(device)})
            else:
                self.send_json(404, {"error": "not found"})

        def do_POST(self):
            if urlparse(self.path).path != "/act":
                self.send_json(404, {"error": "not found"})
                return
            if self.headers.get("Authorization") != f"Bearer {token}":
                self.send_json(401, {"error": "unauthorized"})
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if length <= 0 or length > 3_000_000:
                    raise ValueError("request body size is invalid")
                payload = json.loads(self.rfile.read(length))
                state = np.asarray(payload["state"], dtype=np.float32)
                if state.shape != (6,) or not np.isfinite(state).all():
                    raise ValueError("state must contain six finite joint values")
                task = str(payload["instruction"]).strip()
                if not task:
                    raise ValueError("instruction is empty")
                image_bytes = base64.b64decode(payload["image_b64"], validate=True)
                image = np.asarray(Image.open(io.BytesIO(image_bytes)).convert("RGB"))
                observation = {
                    "observation.images.camera1": image,
                    "observation.state": state,
                }
                if payload.get("reset"):
                    with inference_lock:
                        policy.reset()  # clear the queued action chunk for a new episode
                observation = prepare_observation_for_inference(
                    observation, device,
                    task=task if args.policy == "smolvla" else None,
                    robot_type="hexapod_arm_ros"
                )
                observation = preprocessor(observation)
                if payload.get("chunk"):
                    n = max(1, int(payload.get("n", 10)))
                    with inference_lock, torch.inference_mode():
                        chunk = policy.predict_action_chunk(observation)  # (1, T, D)
                        n = min(n, chunk.shape[1])
                        steps = [postprocessor(chunk[:, t]) for t in range(n)]
                    actions = np.stack(
                        [a.detach().to("cpu").numpy().reshape(-1) for a in steps]
                    )
                    if actions.shape[1] != 6 or not np.isfinite(actions).all():
                        raise ValueError("policy did not return finite six-value actions")
                    self.send_json(200, {"actions": actions.tolist()})
                    return
                with inference_lock, torch.inference_mode():
                    action = policy.select_action(observation)
                    action = postprocessor(action)
                action = action.detach().to("cpu").numpy().reshape(-1)
                if action.size != 6 or not np.isfinite(action).all():
                    raise ValueError("policy did not return six finite joint targets")
                self.send_json(200, {"action": action.tolist()})
            except Exception as exc:
                self.send_json(400, {"error": str(exc)})

    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()

    tunnel = subprocess.Popen(
        ["cloudflared", "tunnel", "--url", f"http://127.0.0.1:{args.port}"],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        bufsize=1,
    )
    print(args.policy.upper(), "policy loaded on", device, flush=True)
    print("One-time API token (keep private):", token, flush=True)
    print("Waiting for the Cloudflare temporary URL...", flush=True)
    deadline = time.monotonic() + 90
    try:
        while time.monotonic() < deadline:
            line = tunnel.stdout.readline()
            if line:
                match = re.search(r"https://[a-z0-9-]+\.trycloudflare\.com", line)
                if match:
                    print("SERVER_URL=" + match.group(0), flush=True)
                    break
            if tunnel.poll() is not None:
                raise RuntimeError("cloudflared exited before creating its URL")
        else:
            raise TimeoutError("no Cloudflare URL appeared; see cloudflared output")
        print("Leave this Colab cell running while the robot uses the policy.", flush=True)
        tunnel.wait()
    except KeyboardInterrupt:
        pass
    finally:
        tunnel.terminate()
        server.shutdown()
        server.server_close()


if __name__ == "__main__":
    main()
