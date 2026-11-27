#!/usr/bin/env python3
# encoding: utf-8
"""
openvla_server -- runs on a GPU machine (laptop/desktop/cloud), NOT the Jetson.

    pip install torch transformers==4.40.1 timm==0.9.10 tokenizers==0.19.1 \
                pillow bitsandbytes accelerate
    python3 openvla_server.py --model openvla/openvla-7b --quant 4bit --port 8000

    # no GPU? test the whole robot-side pipeline with a scripted policy:
    python3 openvla_server.py --mock

HTTP API (stdlib only):  POST /act
    {"image_b64": <jpeg base64>, "instruction": str, "state": {...}, "unnorm_key": str|null}
 -> {"action": [dx, dy, dz, droll, dpitch, dyaw, gripper]}

`unnorm_key` selects the action de-normalisation statistics. Stock weights know
dataset keys such as "bridge_orig"; a model you fine-tuned on your SO-101
demonstrations has its own key (the dataset name you trained on).
Stock OpenVLA will NOT work zero-shot on this arm -- fine-tune first.
"""
import argparse
import base64
import io
import json
import math
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


def load_openvla(model_id, quant):
    import torch
    from PIL import Image  # noqa: F401
    from transformers import AutoModelForVision2Seq, AutoProcessor, BitsAndBytesConfig

    processor = AutoProcessor.from_pretrained(model_id, trust_remote_code=True)
    kwargs = dict(torch_dtype=torch.bfloat16, low_cpu_mem_usage=True, trust_remote_code=True)
    if quant == '4bit':
        kwargs['quantization_config'] = BitsAndBytesConfig(load_in_4bit=True)
    elif quant == '8bit':
        kwargs['quantization_config'] = BitsAndBytesConfig(load_in_8bit=True)
    vla = AutoModelForVision2Seq.from_pretrained(model_id, **kwargs)
    if quant == 'none':
        vla = vla.to('cuda:0')

    def predict(jpeg_bytes, instruction, unnorm_key):
        from PIL import Image
        image = Image.open(io.BytesIO(jpeg_bytes)).convert('RGB')
        prompt = f'In: What action should the robot take to {instruction.lower()}?\nOut:'
        inputs = processor(prompt, image).to('cuda:0', dtype=torch.bfloat16)
        action = vla.predict_action(**inputs, unnorm_key=unnorm_key, do_sample=False)
        return [float(v) for v in action]

    return predict


def mock_policy():
    """Slow scripted figure-eight so the arm/bridge can be tested with no model."""
    t0 = time.monotonic()

    def predict(_jpeg, _instruction, _key):
        t = time.monotonic() - t0
        return [0.004 * math.cos(t), 0.004 * math.sin(2 * t), 0.002 * math.sin(t),
                0.0, 0.0, 0.0, 1.0 if int(t / 6) % 2 == 0 else 0.0]

    return predict


def make_handler(predict, default_key):
    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            if self.path != '/act':
                self.send_error(404)
                return
            try:
                n = int(self.headers.get('Content-Length', 0))
                req = json.loads(self.rfile.read(n))
                jpeg = base64.b64decode(req['image_b64'])
                t0 = time.monotonic()
                action = predict(jpeg, req.get('instruction', ''), req.get('unnorm_key') or default_key)
                body = json.dumps({'action': action, 'latency_s': round(time.monotonic() - t0, 3)}).encode()
                self.send_response(200)
            except Exception as e:  # report to client, keep serving
                body = json.dumps({'error': str(e)}).encode()
                self.send_response(500)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, fmt, *args):
            print('[server]', fmt % args)

    return Handler


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--model', default='openvla/openvla-7b')
    ap.add_argument('--quant', choices=['none', '8bit', '4bit'], default='4bit')
    ap.add_argument('--unnorm-key', default='bridge_orig')
    ap.add_argument('--host', default='0.0.0.0')
    ap.add_argument('--port', type=int, default=8000)
    ap.add_argument('--mock', action='store_true')
    a = ap.parse_args()
    predict = mock_policy() if a.mock else load_openvla(a.model, a.quant)
    print(f'serving on {a.host}:{a.port}  ({"MOCK" if a.mock else a.model})')
    ThreadingHTTPServer((a.host, a.port), make_handler(predict, a.unnorm_key)).serve_forever()


if __name__ == '__main__':
    main()
