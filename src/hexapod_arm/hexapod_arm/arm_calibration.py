#!/usr/bin/env python3
# encoding: utf-8
"""
Calibration model for the SO-ARM101 (6x STS3215) arm.

Pure Python -- no ROS and no serial imports, so it can be unit tested anywhere.

Joint-angle convention used throughout this package ("arm straight up" zero):

    All five arm joints read 0 rad when the arm is held STRAIGHT UP: upper arm
    vertical, forearm vertical, gripper pointing at the ceiling, pan facing
    forward. This pose is easy to set by hand and is where `arm_calibrate`
    records each joint's `center_ticks`.

    Positive directions:
        shoulder_pan   counter-clockwise seen from above (toward robot's left)
        shoulder_lift  upper arm leans FORWARD
        elbow_flex     forearm folds FORWARD/down relative to the upper arm
        wrist_flex     gripper tip tilts FORWARD/down relative to the forearm
        wrist_roll     clockwise seen from behind the gripper looking at its tip

    `arm_calibrate` measures each joint's `direction` (+1/-1) from your own
    hand motion, so you never have to guess servo orientation.

The gripper is not an angle: it is a normalised 0..1 value, 0 = closed,
1 = open, mapped linearly between `closed_ticks` and `open_ticks`.
"""
import copy
import math
import os

import yaml

TICKS_PER_RAD = 4096.0 / (2.0 * math.pi)
ARM_JOINTS = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']
GRIPPER = 'gripper'
ALL_JOINTS = ARM_JOINTS + [GRIPPER]

USER_CONFIG = os.path.expanduser('~/.config/hexapod/arm_config.yaml')

# Conservative defaults used until `arm_calibrate` has been run. The node will
# refuse to enable torque on an uncalibrated arm unless told otherwise.
DEFAULT_CONFIG = {
    'port': '/dev/ttyACM0',        # same board as the legs (shared bus)
    'baudrate': 1000000,
    'calibrated': False,
    # Approximate SO-101 link lengths in metres. MEASURE YOURS (axis to axis)
    # and edit -- these only matter for Cartesian control / TF.
    'geometry': {
        'base_height': 0.100,   # pan axis base -> shoulder_lift axis
        'upper_arm': 0.116,     # shoulder_lift axis -> elbow axis
        'forearm': 0.135,       # elbow axis -> wrist_flex axis
        'tool': 0.120,          # wrist_flex axis -> gripper fingertip centre
    },
    'workspace': {              # Cartesian target limits in arm_base frame (m / deg)
        'r_min': 0.08, 'r_max': 0.32,
        'z_min': 0.00, 'z_max': 0.40,
        'pitch_min_deg': 20.0, 'pitch_max_deg': 180.0,
    },
    'joints': {
        'shoulder_pan':  {'id': 19, 'direction': 1, 'center_ticks': 2048, 'min_ticks': 1024, 'max_ticks': 3072},
        'shoulder_lift': {'id': 20, 'direction': 1, 'center_ticks': 2048, 'min_ticks': 1024, 'max_ticks': 3072},
        'elbow_flex':    {'id': 21, 'direction': 1, 'center_ticks': 2048, 'min_ticks': 1024, 'max_ticks': 3072},
        'wrist_flex':    {'id': 22, 'direction': 1, 'center_ticks': 2048, 'min_ticks': 1024, 'max_ticks': 3072},
        'wrist_roll':    {'id': 23, 'direction': 1, 'center_ticks': 2048, 'min_ticks': 1024, 'max_ticks': 3072},
        'gripper':       {'id': 24, 'closed_ticks': 2048, 'open_ticks': 2600},
    },
    # Recorded by arm_calibrate (radians per joint). 'home' falls back to an
    # IK-computed ready pose if absent; 'stow' has NO safe fallback.
    'poses': {'stow': None, 'home': None},
}


def wrap_delta(ticks, center):
    """Shortest signed tick difference on the 0..4095 ring."""
    return ((int(ticks) - int(center) + 2048) % 4096) - 2048


class ArmJoint:
    def __init__(self, name, servo_id, direction, center_ticks, min_ticks, max_ticks):
        self.name = name
        self.id = int(servo_id)
        self.direction = 1 if direction >= 0 else -1
        self.center = int(center_ticks)
        self.min_ticks = int(min(min_ticks, max_ticks))
        self.max_ticks = int(max(min_ticks, max_ticks))

    def ticks_to_rad(self, ticks):
        return self.direction * (int(ticks) - self.center) / TICKS_PER_RAD

    def rad_to_ticks(self, rad):
        """Returns (ticks, was_clamped). Always clamped into [min_ticks, max_ticks]."""
        raw = int(round(self.center + self.direction * rad * TICKS_PER_RAD))
        ticks = max(self.min_ticks, min(self.max_ticks, raw))
        return ticks, ticks != raw

    def limits_rad(self):
        a = self.ticks_to_rad(self.min_ticks)
        b = self.ticks_to_rad(self.max_ticks)
        return (min(a, b), max(a, b))

    def within_limits(self, rad, margin=0.0):
        lo, hi = self.limits_rad()
        return (lo + margin) <= rad <= (hi - margin)


class ArmGripper:
    def __init__(self, servo_id, closed_ticks, open_ticks):
        self.name = GRIPPER
        self.id = int(servo_id)
        self.closed = int(closed_ticks)
        self.open = int(open_ticks)

    def norm_to_ticks(self, norm):
        norm = max(0.0, min(1.0, float(norm)))
        return int(round(self.closed + norm * (self.open - self.closed)))

    def ticks_to_norm(self, ticks):
        span = self.open - self.closed
        if span == 0:
            return 0.0
        return max(0.0, min(1.0, (int(ticks) - self.closed) / span))


class ArmConfig:
    def __init__(self, data=None):
        merged = copy.deepcopy(DEFAULT_CONFIG)
        if data:
            _deep_update(merged, data)
        self.data = merged
        self.port = merged['port']
        self.baudrate = int(merged['baudrate'])
        self.calibrated = bool(merged['calibrated'])
        self.geometry = merged['geometry']
        self.workspace = merged['workspace']
        self.poses = merged['poses']
        self.joints = {}
        for name in ARM_JOINTS:
            j = merged['joints'][name]
            self.joints[name] = ArmJoint(name, j['id'], j['direction'], j['center_ticks'],
                                         j['min_ticks'], j['max_ticks'])
        g = merged['joints'][GRIPPER]
        self.gripper = ArmGripper(g['id'], g['closed_ticks'], g['open_ticks'])

    @property
    def servo_ids(self):
        return [self.joints[n].id for n in ARM_JOINTS] + [self.gripper.id]

    @classmethod
    def load(cls, path=None):
        """Load `path`; else the user config if it exists; else packaged defaults."""
        if path and os.path.isfile(path):
            with open(path, 'r') as f:
                return cls(yaml.safe_load(f) or {})
        if os.path.isfile(USER_CONFIG):
            with open(USER_CONFIG, 'r') as f:
                return cls(yaml.safe_load(f) or {})
        return cls()

    def save(self, path=USER_CONFIG):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'w') as f:
            yaml.safe_dump(self.data, f, sort_keys=False)
        return path


def _deep_update(base, new):
    for k, v in new.items():
        if isinstance(v, dict) and isinstance(base.get(k), dict):
            _deep_update(base[k], v)
        else:
            base[k] = v
