"""Kinematics sanity tests: IK/FK agree, frames invert, gait groups are disjoint."""
import itertools
import math

from hexapod_kinematics import geometry as geo
from hexapod_kinematics import gait
from hexapod_kinematics.ik import (body_to_local, leg_fk, leg_ik, local_to_body)

L1, L2, L3 = geo.L1_COXA, geo.L2_FEMUR, geo.L3_TIBIA


def test_ik_fk_roundtrip_over_workspace():
    worst = 0.0
    n = 0
    for r, z, yaw_deg in itertools.product(range(90, 200, 10), range(-140, -20, 10), range(-40, 41, 10)):
        yaw = math.radians(yaw_deg)
        target = (r * math.cos(yaw), r * math.sin(yaw), float(z))
        try:
            angles = leg_ik(*target, L1, L2, L3, clamp=False)
        except Exception:
            continue                       # outside the reachable shell
        back = leg_fk(*angles, L1, L2, L3)
        worst = max(worst, math.dist(target, back))
        n += 1
    assert n > 200
    assert worst < 1e-6, worst             # mm


def test_default_stance_is_reachable():
    angles = leg_ik(geo.DEFAULT_STANCE_RADIUS, 0.0, -geo.DEFAULT_STANCE_HEIGHT, L1, L2, L3, clamp=False)
    x, y, z = leg_fk(*angles, L1, L2, L3)
    assert abs(x - geo.DEFAULT_STANCE_RADIUS) < 1e-6 and abs(z + geo.DEFAULT_STANCE_HEIGHT) < 1e-6


def test_body_local_frames_invert():
    for leg in geo.LEG_NAMES:
        mx, my, mz, yaw = geo.LEG_MOUNTS[leg]
        p = (123.0, -45.0, -80.0)
        local = body_to_local(p, (mx, my, mz), yaw)
        assert math.dist(local_to_body(local, (mx, my, mz), yaw), p) < 1e-9


def test_tripod_groups_partition_the_legs():
    assert gait.TRIPOD_GROUP_A | gait.TRIPOD_GROUP_B == set(geo.LEG_NAMES)
    assert not gait.TRIPOD_GROUP_A & gait.TRIPOD_GROUP_B
    assert len(gait.TRIPOD_GROUP_A) == len(gait.TRIPOD_GROUP_B) == 3


def test_smootherstep_is_monotonic_with_zero_end_slopes():
    xs = [i / 200 for i in range(201)]
    ys = [gait.smootherstep(x) for x in xs]
    assert ys[0] == 0.0 and abs(ys[-1] - 1.0) < 1e-12
    assert all(b >= a for a, b in zip(ys, ys[1:]))
    assert (ys[1] - ys[0]) < 1e-4 and (ys[-1] - ys[-2]) < 1e-4
