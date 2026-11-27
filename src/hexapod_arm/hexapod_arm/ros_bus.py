#!/usr/bin/env python3
# encoding: utf-8
"""
RosBus -- lets ArmController use the leg driver's serial bus.

The arm servos (IDs 19-24) sit on the same physical bus as the legs, and only
one process may own the serial port, so instead of opening it the arm talks
to `sts3215_driver`:

    goals    -> publishes hexapod_msgs/ServosPosition on `servo_controller`
    states   <- caches `joint_raw_states` (the driver reads arm IDs at ~15 Hz)
    torque   -> publishes std_msgs/Bool on `arm_torque` (arm IDs only)
"""
import time

from hexapod_msgs.msg import ServoPosition, ServosPosition
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool


class RosBus:
    def __init__(self, node, stale_s=1.0):
        self.node = node
        self.stale_s = stale_s
        self._pos = {}
        self._t = {}
        node.create_subscription(JointState, 'joint_raw_states', self._on_raw, 20)
        self._cmd_pub = node.create_publisher(ServosPosition, 'servo_controller', 10)
        self._torque_pub = node.create_publisher(Bool, 'arm_torque', 10)

    def _on_raw(self, msg):
        now = time.monotonic()
        for name, p in zip(msg.name, msg.position):
            try:
                sid = int(name)
            except ValueError:
                continue
            self._pos[sid] = int(p)
            self._t[sid] = now

    # --- bus interface used by ArmController ---
    def read_position(self, sid):
        if sid in self._t and time.monotonic() - self._t[sid] < self.stale_s:
            return self._pos[sid]
        return None

    def sync_set_positions(self, cmds):
        msg = ServosPosition()
        msg.duration = 0.0
        for sid, ticks, _t, _speed in cmds:
            sp = ServoPosition()
            sp.id = int(sid)
            sp.position = float(ticks)
            msg.position.append(sp)
        self._cmd_pub.publish(msg)

    def enable_torques(self, ids, on):
        if on:
            time.sleep(0.15)    # let the goal write (published just before) reach the servos first
        self._torque_pub.publish(Bool(data=bool(on)))

    def enable_torque(self, sid, on=True):
        self.enable_torques([sid], on)
