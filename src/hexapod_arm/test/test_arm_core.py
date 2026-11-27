import math, random, sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from hexapod_arm.arm_calibration import ArmConfig, ARM_JOINTS, wrap_delta, TICKS_PER_RAD
from hexapod_arm.arm_kinematics import ArmGeometry, arm_fk, arm_ik, ArmUnreachable, tool_quaternion
from hexapod_arm.arm_controller import ArmController, SimBus

D = math.pi / 180


def test_fk_ik_roundtrip():
    g = ArmGeometry()
    random.seed(1)
    n = 0
    for _ in range(500):
        q = (random.uniform(-1, 1), random.uniform(-0.2, 1.4), random.uniform(0.2, 2.2), random.uniform(-1.2, 1.2))
        x, y, z, p = arm_fk(*q, g)
        try:
            r = arm_ik(x, y, z, p, g)
        except ArmUnreachable:
            continue
        x2, y2, z2, p2 = arm_fk(*r, g)
        assert abs(x - x2) < 1e-9 and abs(y - y2) < 1e-9 and abs(z - z2) < 1e-9 and abs(p - p2) < 1e-9
        assert r[2] >= 0
        n += 1
    assert n > 200


def test_straight_up_pose():
    g = ArmGeometry()
    x, y, z, p = arm_fk(0, 0, 0, 0, g)
    assert abs(x) < 1e-12 and abs(z - (g.H + g.L1 + g.L2 + g.L3)) < 1e-12 and p == 0


def test_unreachable():
    try:
        arm_ik(1.0, 0, 0.1, 1.5, ArmGeometry())
        assert False
    except ArmUnreachable:
        pass


def test_tool_quaternion_points_forward():
    # pitch 90deg, no pan/roll -> identity (tool x axis = +x)
    q = tool_quaternion(0, math.pi / 2, 0)
    assert abs(q[3] - 1) < 1e-9


def test_joint_ticks_roundtrip_and_clamp():
    cfg = ArmConfig({'joints': {'elbow_flex': {'direction': -1}}})
    j = cfg.joints['elbow_flex']
    t, c = j.rad_to_ticks(0.5)
    assert not c and abs(j.ticks_to_rad(t) - 0.5) < 1 / TICKS_PER_RAD
    t, c = j.rad_to_ticks(5.0)
    assert c and j.min_ticks <= t <= j.max_ticks
    assert wrap_delta(10, 4090) == 16


def make():
    cfg = ArmConfig({'calibrated': True, 'joints': {
        'shoulder_pan': {'min_ticks': 700, 'max_ticks': 3400},
        'shoulder_lift': {'min_ticks': 500, 'max_ticks': 3600},
        'elbow_flex': {'min_ticks': 400, 'max_ticks': 3700},
        'wrist_flex': {'min_ticks': 400, 'max_ticks': 3700},
        'wrist_roll': {'min_ticks': 200, 'max_ticks': 3900}}})
    bus = SimBus(cfg.servo_ids)
    return cfg, bus, ArmController(cfg, bus)


def test_enable_no_jump_and_smooth_step():
    cfg, bus, c = make()
    bus.pos[2] = 2048 + 300
    assert c.enable(True)
    assert bus.pos[2] == 2048 + 300           # goal == measured on enable
    home = c.pose_joints('home')
    assert home is not None
    c.set_joint_targets(home)
    prev = dict(c.q_set)
    for _ in range(400):
        c.step(0.02)
        for n in ARM_JOINTS:
            assert abs(c.q_set[n] - prev[n]) <= c.max_joint_vel * 0.02 + 1e-9
        prev = dict(c.q_set)
    c.read_hardware()
    assert c.at_target(0.01)


def test_cartesian_delta_and_slide():
    cfg, bus, c = make()
    c.enable(True)
    c.set_joint_targets(c.pose_joints('home')); 
    for _ in range(300): c.step(0.02)
    c.read_hardware()
    x0, y0, z0, p0, r0 = c.current_pose()
    assert c.apply_ee_delta((0, 0, -0.02, 0, 0, 0))
    for _ in range(300): c.step(0.02)
    c.read_hardware()
    x1, y1, z1, p1, r1 = c.current_pose()
    assert abs((z1 - z0) + 0.02) < 0.003 and abs(x1 - x0) < 0.003      # moved down only
    # huge move: rejected overall, but z axis alone may slide; never raises and never violates limits
    before = dict(c.q_target)
    c.apply_ee_delta((5.0, 0, 0, 0, 0, 0))
    assert c.q_target == before
    c.apply_ee_delta((0, 0, 0, 0, 0, 0.3))      # yaw -> pan
    assert abs(c.q_target['shoulder_pan']) > 0.1
    assert c._limits_ok(c.q_target)


def test_idle_does_not_spam_bus():
    cfg, bus, c = make()
    assert min(cfg.servo_ids) == 19 and max(cfg.servo_ids) == 24
    c.enable(True)
    w = bus.writes
    for _ in range(50): c.step(0.02)
    assert bus.writes == w          # nothing changed -> no writes on the shared bus
    c.set_gripper(1.0); c.step(0.02)
    assert bus.writes == w + 1


def test_gripper():
    cfg, bus, c = make()
    c.enable(True)
    c.set_gripper(1.0)
    for _ in range(200): c.step(0.02)
    assert bus.pos[cfg.gripper.id] == cfg.gripper.open


if __name__ == '__main__':
    for k, v in list(globals().items()):
        if k.startswith('test_'):
            v(); print('ok', k)


def test_capture_pose_roundtrip():
    cfg = ArmConfig()
    ctl = ArmController(cfg, SimBus(cfg.servo_ids))
    assert ctl.enable(True)
    ctl.set_joint_targets({'shoulder_lift': 0.5, 'elbow_flex': 1.0})
    for _ in range(400):
        ctl.step(0.02)
    ctl.enable(False)                      # torque off: the pose can still be read
    pose = ctl.capture_pose()
    assert pose is not None and set(pose) == set(ARM_JOINTS)
    assert abs(pose['shoulder_lift'] - 0.5) < 0.03 and abs(pose['elbow_flex'] - 1.0) < 0.03
    cfg.poses['home'] = pose
    assert ctl.pose_joints('home') == {n: float(pose[n]) for n in ARM_JOINTS}
