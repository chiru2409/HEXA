#!/usr/bin/env python3
"""Convert arm episode_recorder output to a local LeRobot v3 dataset.

Run this in a Python environment where LeRobot and Pillow are installed. Source
episodes must include `action` joint targets written by the updated recorder.
The script never uploads data to the Hugging Face Hub.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image


JOINTS = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
)
IMAGE_KEY = "observation.images.camera1"


def read_episode(path: Path):
    meta_path = path / "meta.json"
    data_path = path / "data.jsonl"
    if not meta_path.is_file() or not data_path.is_file():
        raise ValueError(f"{path}: expected meta.json and data.jsonl")
    meta = json.loads(meta_path.read_text())
    task = str(meta.get("instruction", "")).strip()
    if not task:
        raise ValueError(f"{path}: meta.json has no instruction")
    with data_path.open() as stream:
        rows = [json.loads(line) for line in stream if line.strip()]
    if len(rows) < 2:
        raise ValueError(f"{path}: need at least two frames")
    if any(row.get("action") is None for row in rows):
        raise ValueError(
            f"{path}: joint-target actions are missing. This episode predates the "
            "arm/joint_targets recorder update; record a new episode after rebuilding."
        )
    first_image = None
    for index, row in enumerate(rows):
        state, action = row.get("state"), row.get("action")
        for label, values in (("state", state), ("action", action)):
            if not isinstance(values, dict) or any(j not in values for j in JOINTS):
                raise ValueError(f"{path}: row {index} has incomplete {label} joints")
            if any(not math.isfinite(float(values[j])) for j in JOINTS):
                raise ValueError(f"{path}: row {index} has non-finite {label} values")
        frame = row.get("frame")
        if not isinstance(frame, str) or Path(frame).name != frame:
            raise ValueError(f"{path}: row {index} has an invalid frame filename")
        image_path = path / frame
        if not image_path.is_file():
            raise ValueError(f"{path}: missing image {image_path}")
        if first_image is None:
            with Image.open(image_path) as image:
                first_image = image.convert("RGB").size
        with Image.open(image_path) as image:
            if image.size != first_image:
                raise ValueError(f"{path}: image {frame} has inconsistent dimensions")
        dt = float(row.get("dt", 0.0))
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError(f"{path}: row {index} has invalid dt")
    fps = int(round(float(meta.get("rate_hz", 10))))
    if fps < 1:
        raise ValueError(f"{path}: invalid rate_hz in meta.json")
    return task, rows, first_image, fps


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episodes", nargs="+", type=Path, help="episode_NNNN folder(s)")
    parser.add_argument("--repo-id", required=True, help="dataset identifier, e.g. local/arm_pickplace")
    parser.add_argument("--root", required=True, type=Path, help="new output dataset directory")
    args = parser.parse_args()

    root = args.root.expanduser().resolve()
    if root.exists():
        parser.error(f"output directory already exists: {root}; choose a new path")

    sources = [p.expanduser().resolve() for p in args.episodes]
    episode_info = [read_episode(path) for path in sources]
    rates = {item[3] for item in episode_info}
    if len(rates) != 1:
        parser.error(f"all episodes must use the same recording rate; found {sorted(rates)}")
    sizes = {item[2] for item in episode_info}
    if len(sizes) != 1:
        parser.error(f"all episodes must use the same camera resolution; found {sorted(sizes)}")

    from lerobot.datasets import LeRobotDataset

    width, height = next(iter(sizes))
    features = {
        IMAGE_KEY: {
            "dtype": "video",
            "shape": [height, width, 3],
            "names": ["height", "width", "channel"],
        },
        "observation.state": {
            "dtype": "float32",
            "shape": [len(JOINTS)],
            "names": list(JOINTS),
        },
        "action": {
            "dtype": "float32",
            "shape": [len(JOINTS)],
            "names": list(JOINTS),
        },
    }
    dataset = LeRobotDataset.create(
        repo_id=args.repo_id,
        fps=next(iter(rates)),
        root=root,
        robot_type="hexapod_arm_ros",
        features=features,
        use_videos=True,
        image_writer_threads=2,
    )
    try:
        for source, (task, rows, _size, _fps) in zip(sources, episode_info):
            for row in rows:
                with Image.open(source / row["frame"]) as image:
                    rgb = np.asarray(image.convert("RGB"))
                dataset.add_frame(
                    {
                        IMAGE_KEY: rgb,
                        "observation.state": np.asarray(
                            [row["state"][joint] for joint in JOINTS], dtype=np.float32
                        ),
                        "action": np.asarray(
                            [row["action"][joint] for joint in JOINTS], dtype=np.float32
                        ),
                        "task": task,
                    }
                )
            dataset.save_episode()
            print(f"Converted {source} ({len(rows)} frames)")
    except Exception:
        dataset.clear_episode_buffer()
        raise
    finally:
        dataset.finalize()
    print(f"Local LeRobot dataset written to {root}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
