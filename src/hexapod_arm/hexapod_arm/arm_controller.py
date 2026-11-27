#!/usr/bin/env python3
# encoding: utf-8
"""
ArmController -- ROS-free control core for the SO-ARM101.

Owns: the measured joint state, the commanded target (joint-space or
Cartesian), a per-joint velocity limiter that turns jumpy targets (teleop,
VLA output) into smooth servo motion, and the servo writes.

`bus` is anything with:
    read_position(id) -> ticks | None
    sync_set_positions([(id, ticks, time_ms, speed), ...])
    enable_torque(id, on)
so a real SCServoBus or the SimBus below both work.
"""
import math

from hexapod_arm.arm_calibration import ARM_JOINTS
from hexapod_arm.arm_kinematics import ArmGeometry, ArmUnreachable, arm_fk, arm_ik

DEG = math.pi / 180.0


class SimBus:
    """Fake servo bus for tests and `sim:=true` runs. Servos reach goals instantly."""

    def __init__(self, ids, start_ticks=2048):
        self.pos = {i: start_ticks for i in ids}
        self.torque = {i: False for i in ids}
        self.writes = 0

    def read_position(self, sid):
        return self.pos.get(sid)

    def enable_torque(self, sid, on=True):
        self.torque[sid] = bool(on)

    def sync_set_positions(self, cmds):
        self.writes += 1
        for sid, ticks, _t, _s in cmds:
            if self.torque.get(sid):
                self.pos[sid] = int(ticks)

    def write(self, sid, addr, data):
        pass


class ArmController:
    def __init__(self, cfg, bus, max_joint_vel=1.2, gripper_rate=1.5, servo_speed=2000):
        self.cfg = cfg
        self.bus = bus
        self.geom = ArmGeometry.from_dict(cfg.geometry)
        self.max_joint_vel = float(max_joint_vel)     # rad/s per joint
        self.gripper_rate = float(gripper_rate)       # normalised units / s
        self.servo_speed = int(servo_speed)           # ticks/s limit written to servo

        self.enabled = False
        self.q_meas = {n: 0.0 for n in ARM_JOINTS}
        self.grip_meas = 0.0
        self.q_target = dict(self.q_meas)
        self.q_set = dict(self.q_meas)
        self.grip_target = 0.0
        self.grip_set = 0.0
        self.pose = None            # (x, y, z, pitch, roll) target, lazily from FK
        self.clamp_events = 0
        self._last_cmds = None
        self._sent = {}             # last goal ticks written per servo (for dither suppression)

        ws = cfg.workspace
        self.r_min, self.r_max = ws['r_min'], ws['r_max']
        self.z_min, self.z_max = ws['z_min'], ws['z_max']
        self.p_min, self.p_max = ws['pitch_min_deg'] * DEG, ws['pitch_max_deg'] * DEG

    # ---------------- hardware state ----------------

    def read_hardware(self):
        """Refresh q_meas / grip_meas. Returns True if every servo answered."""
        ok = True
        for n in ARM_JOINTS:
            j = self.cfg.joints[n]
            t = self.bus.read_position(j.id)
            if t is None:
                ok = False
                continue
            self.q_meas[n] = j.ticks_to_rad(t)
        t = self.bus.read_position(self.cfg.gripper.id)
        if t is None:
            ok = False
        else:
            self.grip_meas = self.cfg.gripper.ticks_to_norm(t)
        return ok

    def sync_to_measured(self):
        self.q_target = dict(self.q_meas)
        self.q_set = dict(self.q_meas)
        self.grip_target = self.grip_set = self.grip_meas
        self.pose = None

    def enable(self, on=True):
        """
        Torque on/off. On enable, the goal is first set to where the arm
        physically is, so nothing jumps.
        """
        if on:
            if not self.read_hardware():
                return False
            self.sync_to_measured()
            self._write_goals(force=True)       # goal := where the arm is, BEFORE torque
            self._set_torque(True)
            self.enabled = True
        else:
            self._set_torque(False)
            self.enabled = False
        return True

    def _set_torque(self, on):
        if hasattr(self.bus, 'enable_torques'):
            self.bus.enable_torques(self.cfg.servo_ids, on)
        else:
            for sid in self.cfg.servo_ids:
                self.bus.enable_torque(sid, on)

    # ---------------- joint-space commands ----------------

    def _limits_ok(self, q):
        for n, v in q.items():
            if not self.cfg.joints[n].within_limits(v):
                return False
        return True

    def set_joint_targets(self, targets):
        """targets: {joint_name: rad}; 'gripper' key is normalised 0..1. Clamps to limits."""
        for n, v in targets.items():
            if n == 'gripper':
                self.grip_target = max(0.0, min(1.0, float(v)))
            elif n in self.q_target:
                lo, hi = self.cfg.joints[n].limits_rad()
                clamped = max(lo, min(hi, float(v)))
                if clamped != v:
                    self.clamp_events += 1
                self.q_target[n] = clamped
        self.pose = None   # Cartesian target is stale; recompute from FK on next use

    def set_gripper(self, norm):
        self.grip_target = max(0.0, min(1.0, float(norm)))

    def nudge_gripper(self, rate, dt):
        self.grip_target = max(0.0, min(1.0, self.grip_target + rate * dt))

    # ---------------- Cartesian commands ----------------

    def _pose_from_q(self, q):
        x, y, z, pitch = arm_fk(q['shoulder_pan'], q['shoulder_lift'],
                                q['elbow_flex'], q['wrist_flex'], self.geom)
        return (x, y, z, pitch, q['wrist_roll'])

    def current_pose(self):
        """Measured tool pose (x, y, z, pitch, roll) in arm_base."""
        return self._pose_from_q(self.q_meas)

    def _ensure_pose(self):
        if self.pose is None:
            self.pose = self._pose_from_q(self.q_target)

    def _try_pose(self, x, y, z, pitch, roll):
        r = math.hypot(x, y)
        if not (self.r_min <= r <= self.r_max and self.z_min <= z <= self.z_max
                and self.p_min <= pitch <= self.p_max):
            return False
        try:
            pan, lift, elbow, wrist = arm_ik(x, y, z, pitch, self.geom)
        except ArmUnreachable:
            return False
        q = {'shoulder_pan': pan, 'shoulder_lift': lift, 'elbow_flex': elbow,
             'wrist_flex': wrist, 'wrist_roll': roll}
        if not self._limits_ok(q):
            return False
        self.q_target = q
        self.pose = (x, y, z, pitch, roll)
        return True

    def _apply(self, d):
        x, y, z, pitch, roll = self.pose
        dx, dy, dz, droll, dpitch, dyaw = d
        if dyaw:
            c, s = math.cos(dyaw), math.sin(dyaw)
            x, y = c * x - s * y, s * x + c * y
        return self._try_pose(x + dx, y + dy, z + dz, pitch + dpitch, roll + droll)

    def apply_ee_delta(self, d):
        """
        d = (dx, dy, dz, droll, dpitch, dyaw): metres / radians, in arm_base.
        If the full move is infeasible, each axis is tried on its own so the
        tool can slide along a workspace/joint limit instead of freezing.
        Returns True if anything was applied.
        """
        self._ensure_pose()
        d = tuple(float(v) for v in d)
        if self._apply(d):
            return True
        any_ok = False
        for i in range(6):
            if d[i] != 0.0:
                e = [0.0] * 6
                e[i] = d[i]
                any_ok |= self._apply(tuple(e))
        return any_ok

    def move_to_pose(self, x, y, z, pitch, roll=0.0):
        self._ensure_pose()
        return self._try_pose(x, y, z, pitch, roll)

    # ---------------- stepping ----------------

    def _hyst(self, sid, ticks, settled, force):
        """While moving, ignore 1-tick changes: alternating +/-1-tick goals make the servo dither."""
        last = self._sent.get(sid)
        if not force and not settled and last is not None and abs(ticks - last) < 2:
            return last
        self._sent[sid] = ticks
        return ticks

    def _write_goals(self, force=False):
        """Write goals; unchanged goals are skipped (the arm shares a bus with 18 leg servos)."""
        cmds = []
        for n in ARM_JOINTS:
            j = self.cfg.joints[n]
            ticks, clamped = j.rad_to_ticks(self.q_set[n])
            if clamped:
                self.clamp_events += 1
            settled = abs(self.q_target[n] - self.q_set[n]) < 1e-6
            cmds.append((j.id, self._hyst(j.id, ticks, settled, force), 0, self.servo_speed))
        g = self.cfg.gripper
        settled = abs(self.grip_target - self.grip_set) < 1e-6
        cmds.append((g.id, self._hyst(g.id, g.norm_to_ticks(self.grip_set), settled, force), 0, self.servo_speed))
        if not force and cmds == self._last_cmds:
            return
        self._last_cmds = cmds
        self.bus.sync_set_positions(cmds)

    def step(self, dt):
        """Advance setpoints toward targets at the velocity limit and write to servos."""
        if not self.enabled:
            return
        dmax = self.max_joint_vel * dt
        for n in ARM_JOINTS:
            err = self.q_target[n] - self.q_set[n]
            self.q_set[n] += max(-dmax, min(dmax, err))
        gmax = self.gripper_rate * dt
        gerr = self.grip_target - self.grip_set
        self.grip_set += max(-gmax, min(gmax, gerr))
        self._write_goals()

    def at_target(self, tol=0.02):
        return all(abs(self.q_target[n] - self.q_meas[n]) < tol for n in ARM_JOINTS)

    # ---------------- named poses ----------------

    def capture_pose(self):
        """Measured arm joints (rad, 4 dp) for saving as a named pose; None if a servo did not answer.
        Works with torque off, so a pose can be set by moving the arm by hand."""
        if not self.read_hardware():
            return None
        return {n: round(float(self.q_meas[n]), 4) for n in ARM_JOINTS}

    def pose_joints(self, name):
        """Joint dict for 'stow' / 'home', or None if unavailable."""
        rec = self.cfg.poses.get(name)
        if rec:
            return {n: float(rec[n]) for n in ARM_JOINTS if n in rec}
        if name == 'home':
            try:
                pan, lift, elbow, wrist = arm_ik(0.20, 0.0, 0.12, 135 * DEG, self.geom)
            except ArmUnreachable:
                return None
            q = {'shoulder_pan': pan, 'shoulder_lift': lift, 'elbow_flex': elbow,
                 'wrist_flex': wrist, 'wrist_roll': 0.0}
            return q if self._limits_ok(q) else None
        return None
