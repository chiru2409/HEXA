#!/usr/bin/env python3
# encoding: utf-8
"""
Forward/inverse kinematics for the SO-ARM101 (5 arm joints + gripper).

Pure Python. Uses the "arm straight up = 0" convention documented in
arm_calibration.py.

Planar model in the arm's vertical plane (angles measured from vertical,
positive = leaning forward):

    a1 = q_lift                    upper-arm direction
    a2 = q_lift + q_elbow          forearm direction
    a3 = q_lift + q_elbow + q_wrist  tool direction  (0 = up, 90 = forward, 180 = down)

    r = L1 sin a1 + L2 sin a2 + L3 sin a3
    z = H  + L1 cos a1 + L2 cos a2 + L3 cos a3

The pan joint rotates that plane about the base z axis:
    x = r cos(pan),  y = r sin(pan)

The 5-DOF arm cannot reach arbitrary 6-DOF poses: a target is
(x, y, z, tool_pitch) plus wrist_roll set independently.
"""
import math


class ArmUnreachable(Exception):
    pass


class ArmGeometry:
    def __init__(self, base_height=0.100, upper_arm=0.116, forearm=0.135, tool=0.120):
        self.H = float(base_height)
        self.L1 = float(upper_arm)
        self.L2 = float(forearm)
        self.L3 = float(tool)

    @classmethod
    def from_dict(cls, d):
        return cls(d['base_height'], d['upper_arm'], d['forearm'], d['tool'])


def arm_fk(pan, lift, elbow, wrist, geom):
    """Returns (x, y, z, pitch) of the fingertip centre; pitch = tool angle from vertical."""
    a1 = lift
    a2 = lift + elbow
    a3 = lift + elbow + wrist
    r = geom.L1 * math.sin(a1) + geom.L2 * math.sin(a2) + geom.L3 * math.sin(a3)
    z = geom.H + geom.L1 * math.cos(a1) + geom.L2 * math.cos(a2) + geom.L3 * math.cos(a3)
    return r * math.cos(pan), r * math.sin(pan), z, a3


def arm_ik(x, y, z, pitch, geom):
    """
    Returns (pan, lift, elbow, wrist) in radians, elbow-bent-forward solution
    (elbow >= 0, i.e. the elbow sits above the shoulder->wrist line).
    Raises ArmUnreachable if the target cannot be reached.
    """
    r = math.hypot(x, y)
    pan = math.atan2(y, x) if r > 1e-6 else 0.0

    # wrist point = tool tip minus tool vector
    wr = r - geom.L3 * math.sin(pitch)
    wz = (z - geom.H) - geom.L3 * math.cos(pitch)
    d = math.hypot(wr, wz)
    L1, L2 = geom.L1, geom.L2
    if d > L1 + L2 - 1e-6 or d < abs(L1 - L2) + 1e-6:
        raise ArmUnreachable(f'wrist point at distance {d:.3f} m outside [{abs(L1-L2):.3f}, {L1+L2:.3f}]')

    cos_gamma = (L1 * L1 + L2 * L2 - d * d) / (2.0 * L1 * L2)
    gamma = math.acos(max(-1.0, min(1.0, cos_gamma)))      # interior angle at elbow
    elbow = math.pi - gamma                                  # >= 0

    cos_alpha = (L1 * L1 + d * d - L2 * L2) / (2.0 * L1 * d)
    alpha = math.acos(max(-1.0, min(1.0, cos_alpha)))        # angle at shoulder
    phi = math.atan2(wr, wz)                                 # SW direction from vertical
    lift = phi - alpha
    a2 = lift + elbow
    wrist = pitch - a2
    return pan, lift, elbow, wrist


def tool_quaternion(pan, pitch, roll):
    """
    Orientation of the tool frame (x axis = tool pointing direction) in arm_base:
        R = Rz(pan) * Ry(pitch - pi/2) * Rx(roll)
    Returns (x, y, z, w).
    """
    def qmul(a, b):
        ax, ay, az, aw = a
        bx, by, bz, bw = b
        return (aw * bx + ax * bw + ay * bz - az * by,
                aw * by - ax * bz + ay * bw + az * bx,
                aw * bz + ax * by - ay * bx + az * bw,
                aw * bw - ax * bx - ay * by - az * bz)

    qz = (0.0, 0.0, math.sin(pan / 2), math.cos(pan / 2))
    b = pitch - math.pi / 2
    qy = (0.0, math.sin(b / 2), 0.0, math.cos(b / 2))
    qx = (math.sin(roll / 2), 0.0, 0.0, math.cos(roll / 2))
    return qmul(qmul(qz, qy), qx)
