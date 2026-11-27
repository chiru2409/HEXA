#!/usr/bin/env python3
"""Inspect a raw episode written by hexapod_arm/episode_recorder.py.

Uses only the Python standard library so it can run with the ROS system Python.
It checks capture completeness; it does not convert data for policy training.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
from pathlib import Path


JOINTS = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
)
EPISODE_RE = re.compile(r"^episode_(\d+)$")


def latest_episode(root: Path) -> Path:
    candidates = []
    for path in root.iterdir():
        match = EPISODE_RE.match(path.name)
        if path.is_dir() and match:
            candidates.append((int(match.group(1)), path))
    if not candidates:
        raise FileNotFoundError(f"No episode_NNNN folders found under {root}")
    return max(candidates, key=lambda item: item[0])[1]


def finite_number(value: object) -> bool:
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


def inspect_episode(episode: Path) -> tuple[list[str], list[str], dict[str, object]]:
    errors: list[str] = []
    warnings: list[str] = []
    meta_path = episode / "meta.json"
    data_path = episode / "data.jsonl"
    if not meta_path.is_file():
        errors.append("meta.json is missing")
        meta = {}
    else:
        try:
            meta = json.loads(meta_path.read_text())
        except (OSError, json.JSONDecodeError) as exc:
            errors.append(f"could not read meta.json: {exc}")
            meta = {}

    rows = []
    if not data_path.is_file():
        errors.append("data.jsonl is missing")
    else:
        try:
            with data_path.open() as stream:
                for line_no, line in enumerate(stream, 1):
                    if not line.strip():
                        continue
                    try:
                        rows.append(json.loads(line))
                    except json.JSONDecodeError as exc:
                        errors.append(f"data.jsonl line {line_no} is invalid JSON: {exc}")
        except OSError as exc:
            errors.append(f"could not read data.jsonl: {exc}")

    if len(rows) < 2:
        warnings.append("fewer than 2 data rows; this is too short to assess timing")
    if not rows:
        errors.append("episode has no data rows")

    missing_joints: set[str] = set()
    bad_values = 0
    missing_images = 0
    invalid_images = 0
    moved_rows = 0
    target_rows = 0
    invalid_targets = 0
    dts: list[float] = []

    for index, row in enumerate(rows):
        state = row.get("state") if isinstance(row, dict) else None
        if not isinstance(state, dict):
            errors.append(f"row {index} has no state object")
            state = {}
        missing_joints.update(j for j in JOINTS if j not in state)
        if any(not finite_number(state.get(j)) for j in JOINTS if j in state):
            bad_values += 1

        dt = row.get("dt") if isinstance(row, dict) else None
        if not finite_number(dt) or float(dt) <= 0:
            bad_values += 1
        else:
            dts.append(float(dt))

        ee_vel = row.get("ee_vel") if isinstance(row, dict) else None
        grip_vel = row.get("gripper_vel") if isinstance(row, dict) else None
        if not isinstance(ee_vel, list) or len(ee_vel) != 6 or any(
            not finite_number(v) for v in ee_vel
        ) or not finite_number(grip_vel):
            bad_values += 1
        elif any(abs(float(v)) > 1e-6 for v in ee_vel) or abs(float(grip_vel)) > 1e-6:
            moved_rows += 1

        action = row.get("action") if isinstance(row, dict) else None
        if isinstance(action, dict) and all(j in action for j in JOINTS):
            if all(finite_number(action[j]) for j in JOINTS):
                target_rows += 1
            else:
                invalid_targets += 1
        else:
            invalid_targets += 1

        frame_name = row.get("frame") if isinstance(row, dict) else None
        if not isinstance(frame_name, str) or Path(frame_name).name != frame_name:
            missing_images += 1
            continue
        image_path = episode / frame_name
        try:
            content = image_path.read_bytes()
        except OSError:
            missing_images += 1
            continue
        if len(content) < 4 or not content.startswith(b"\xff\xd8") or not content.endswith(b"\xff\xd9"):
            invalid_images += 1

    if missing_joints:
        errors.append("joint state is missing: " + ", ".join(sorted(missing_joints)))
    if bad_values:
        errors.append(f"{bad_values} row(s) contain missing or non-finite state/action/timing values")
    if missing_images:
        errors.append(f"{missing_images} frame image(s) are missing or have unsafe filenames")
    if invalid_images:
        errors.append(f"{invalid_images} frame file(s) do not look like complete JPEGs")
    if rows and moved_rows == 0:
        warnings.append("no non-zero commanded motion was recorded")
    if rows and invalid_targets:
        warnings.append(
            f"{invalid_targets} row(s) lack valid joint-target actions; this episode cannot be "
            "converted for joint-position SmolVLA training"
        )

    fps = meta.get("rate_hz")
    elapsed = sum(dts[1:]) if len(dts) > 1 else 0.0
    measured_hz = (len(rows) - 1) / elapsed if elapsed > 0 and len(rows) > 1 else 0.0
    summary = {
        "episode": str(episode),
        "instruction": meta.get("instruction", "(not set)"),
        "rows": len(rows),
        "images": len(rows) - missing_images,
        "commanded_motion_rows": moved_rows,
        "joint_target_action_rows": target_rows,
        "configured_rate_hz": fps,
        "estimated_rate_hz": round(measured_hz, 2),
        "estimated_duration_s": round(elapsed, 2),
    }
    return errors, warnings, summary


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "episode",
        nargs="?",
        type=Path,
        help="episode folder (defaults to the most recent episode under --root)",
    )
    parser.add_argument(
        "--root",
        type=Path,
        default=Path.home() / "hexapod_data",
        help="raw recorder directory (default: ~/hexapod_data)",
    )
    args = parser.parse_args()

    try:
        episode = args.episode or latest_episode(args.root.expanduser())
        episode = episode.expanduser().resolve()
        errors, warnings, summary = inspect_episode(episode)
    except (OSError, ValueError) as exc:
        print(f"INSPECTION FAILED: {exc}", file=sys.stderr)
        return 2

    print(json.dumps(summary, indent=2))
    for warning in warnings:
        print(f"WARNING: {warning}")
    for error in errors:
        print(f"ERROR: {error}")
    if errors:
        print("Result: incomplete; fix capture problems before collecting more episodes.")
        return 1
    print("Result: capture files look complete. This is still raw ROS data, not a training dataset.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
