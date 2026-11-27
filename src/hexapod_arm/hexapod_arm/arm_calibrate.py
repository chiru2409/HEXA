#!/usr/bin/env python3
# encoding: utf-8
"""
arm_calibrate -- interactive SO-ARM101 calibration. Run with the arm powered
and NOTHING else using the arm bus:

    ros2 run hexapod_arm arm_calibrate /dev/ttyACM0

STOP the walking stack first (it owns the serial port). The arm and leg servos share
one board; only the arm servos (IDs 19-24) are touched here, leg servos keep holding.

It turns torque OFF so you can move the arm by hand, then:
  0. re-centres every servo's encoder with the arm in the MIDDLE of its travel, so no
     joint's range crosses the STS3215's 4095->0 wrap point (a joint whose travel crosses
     it would be driven the long way round -- dangerous). Persistent in servo EEPROM.
  1. records each joint's zero ("arm straight up") position,
  2. measures each joint's direction from a move YOU make (no guessing),
  3. records the full range of motion of every joint,
  4. records gripper closed / open,
  5. optionally records your STOW and HOME poses,
and writes ~/.config/hexapod/arm_config.yaml.
"""
import sys
import threading
import time

from hexapod_arm.arm_calibration import (ARM_JOINTS, USER_CONFIG, ArmConfig, TICKS_PER_RAD, wrap_delta)

POSITIVE_MOVES = {
    'shoulder_pan':  'turn the whole arm to the robot\'s LEFT (counter-clockwise from above)',
    'shoulder_lift': 'lean the upper arm FORWARD',
    'elbow_flex':    'fold the forearm FORWARD/down (elbow bends)',
    'wrist_flex':    'tilt the gripper tip FORWARD/down',
    'wrist_roll':    'roll the gripper CLOCKWISE as seen from behind it',
}


def _read(bus, sid, tries=5):
    for _ in range(tries):
        t = bus.read_position(sid)
        if t is not None:
            return t
        time.sleep(0.02)
    raise RuntimeError(f'servo {sid} not responding')


def _stdout_progress(text):
    sys.stdout.write('\r' + text)
    sys.stdout.flush()


def run_calibration(bus, cfg, ask=input, say=print, progress=_stdout_progress):
    data = cfg.data
    ids = cfg.servo_ids
    for sid in ids:
        if not bus.ping(sid):
            raise RuntimeError(f'servo ID {sid} did not answer -- check wiring/power/IDs')
        bus.enable_torque(sid, False)
    say('All 6 servos found. Torque is OFF -- you can move the arm by hand.\n')

    # 0. encoder re-centre (Feetech "middle position calibration": write 128 to Torque Enable)
    ask('STEP 1/6  Put EVERY joint in the MIDDLE of its travel (like a relaxed half-way pose):\n'
        '          pan facing forward, lift and elbow about half-bent, wrist half-way, wrist roll\n'
        '          half-way, gripper half-open. Hold it still, press Enter... ')
    for sid in ids:
        bus.write(sid, 40, [128])
        time.sleep(0.1)
        bus.enable_torque(sid, False)
    time.sleep(0.2)
    for sid in ids:
        t = _read(bus, sid)
        if abs(wrap_delta(t, 2048)) > 80:
            raise RuntimeError(f'servo {sid} reads {t} after re-centering (expected ~2048) -- this servo '
                               'did not accept the midpoint command; do not continue')
    say('  all servos re-centred to ~2048\n')

    # 1. zero pose
    ask('STEP 2/6  Hold the arm STRAIGHT UP: upper arm vertical, forearm vertical,\n'
        '          gripper pointing at the ceiling, pan facing forward, wrist roll neutral.\n'
        '          Press Enter when it is held there... ')
    centers = {n: _read(bus, cfg.joints[n].id) for n in ARM_JOINTS}
    for n in ARM_JOINTS:
        data['joints'][n]['center_ticks'] = centers[n]
    say('  zero ticks: ' + ', '.join(f'{n}={v}' for n, v in centers.items()) + '\n')

    # 2. directions
    say('STEP 3/6  Directions. For each joint, move it ~30-40 degrees in the stated direction,')
    say('          hold it, press Enter, then put it back to straight-up.')
    for n in ARM_JOINTS:
        while True:
            ask(f'  {n}: {POSITIVE_MOVES[n]}, then press Enter... ')
            d = wrap_delta(_read(bus, cfg.joints[n].id), centers[n])
            if abs(d) < 150:    # < ~13 deg
                say('    barely moved -- try a bigger move.')
                continue
            data['joints'][n]['direction'] = 1 if d > 0 else -1
            say(f'    direction = {data["joints"][n]["direction"]:+d}  ({d / TICKS_PER_RAD * 57.3:+.0f} deg)')
            break
        ask('    return it to straight-up, press Enter... ')

    # 3. range of motion -- keeps recording until every joint has really been swept
    say('\nSTEP 4/6  Range of motion. Slowly move EACH of the five arm joints through its')
    say('          full travel -- BOTH directions past straight-up, gently to the mechanical stops.')
    say('          Watch the live degrees below; press Enter ONLY when each shows a big number.')
    lo = {n: 4095 for n in ARM_JOINTS}
    hi = {n: 0 for n in ARM_JOINTS}
    margin = 25   # ticks of safety margin inside the physical stops (~2 deg)
    MIN_SPAN = 400   # ~35 deg: anything less means the joint was not really swept

    def span_deg(n):
        return max(0, hi[n] - lo[n]) / TICKS_PER_RAD * 57.3

    while True:
        stop = threading.Event()

        def sampler():
            last = 0.0
            while not stop.is_set():
                for n in ARM_JOINTS:
                    t = bus.read_position(cfg.joints[n].id)
                    if t is not None:
                        lo[n] = min(lo[n], t)
                        hi[n] = max(hi[n], t)
                if time.time() - last > 0.3:
                    progress('  travel(deg): ' + '  '.join(f'{n.split("_")[-1]}={span_deg(n):3.0f}' for n in ARM_JOINTS))
                    last = time.time()
                time.sleep(0.02)

        th = threading.Thread(target=sampler, daemon=True)
        th.start()
        ask('          (recording...) Enter when every joint has been swept: ')
        stop.set()
        th.join()
        say('')

        incomplete = []
        for n in ARM_JOINTS:
            if n == 'wrist_roll':
                continue
            c = centers[n]
            if hi[n] - lo[n] > 3600 or lo[n] < 60 or hi[n] > 4035:
                raise RuntimeError(
                    f'{n}: swept range {lo[n]}..{hi[n]} touches the encoder wrap point (0/4095). '
                    'Re-run and, in STEP 1, hold this joint closer to the MIDDLE of its travel.')
            if hi[n] - lo[n] < MIN_SPAN:
                incomplete.append(f'{n} barely moved ({span_deg(n):.0f} deg)')
            elif not (lo[n] <= c <= hi[n]):
                incomplete.append(f'{n} was only swept on ONE side of straight-up')
        if not incomplete:
            break
        say('  Not finished: ' + '; '.join(incomplete) + '.')
        say('  Recording continues -- keep moving those joints, then press Enter again.')

    for n in ARM_JOINTS:
        c = centers[n]
        if n == 'wrist_roll':
            # wrist roll can spin nearly 360 deg; use a symmetric window around zero
            half = min(c, 4095 - c) - margin
            lo[n], hi[n] = c - half, c + half
            say(f'  {n}: +/-{half / TICKS_PER_RAD * 57.3:.0f} deg around zero')
        else:
            lo[n] += margin
            hi[n] -= margin
            say(f'  {n}: {lo[n]}..{hi[n]}  ({(lo[n]-c)/TICKS_PER_RAD*57.3:+.0f}..{(hi[n]-c)/TICKS_PER_RAD*57.3:+.0f} deg)')
        data['joints'][n]['min_ticks'] = int(lo[n])
        data['joints'][n]['max_ticks'] = int(hi[n])

    # 4. gripper
    ask('\nSTEP 5/6  Gently CLOSE the gripper fully (on nothing). Press Enter... ')
    closed = _read(bus, cfg.gripper.id)
    ask('          Now OPEN it fully. Press Enter... ')
    opened = _read(bus, cfg.gripper.id)
    if abs(opened - closed) < 150:
        raise RuntimeError('gripper open/closed positions are too close together')
    if min(opened, closed) < 60 or max(opened, closed) > 4035 or abs(opened - closed) > 3000:
        raise RuntimeError(f'gripper range {closed}..{opened} touches the encoder wrap point. '
                           'Re-run and hold the gripper HALF-OPEN in STEP 1.')
    data['joints']['gripper']['closed_ticks'] = int(closed)
    data['joints']['gripper']['open_ticks'] = int(opened)
    say(f'  gripper closed={closed}, open={opened}')

    # rebuild config so poses can be converted with the fresh calibration
    new = ArmConfig(data)

    # 5. poses
    say('\nSTEP 6/6  Named poses (used by the arm/stow and arm/home services).')
    for pose, hint in (('stow', 'folded compactly and low, safe to WALK with'),
                       ('home', 'ready pose, gripper forward over the front of the robot')):
        a = ask(f'  Hold the arm in its {pose.upper()} pose ({hint}); Enter to record, "s" to skip... ')
        if a.strip().lower() == 's':
            continue
        data['poses'][pose] = {n: round(new.joints[n].ticks_to_rad(_read(bus, new.joints[n].id)), 4)
                               for n in ARM_JOINTS}
        say(f'  {pose} saved')

    data['calibrated'] = True
    return ArmConfig(data)


def main(args=None):
    argv = sys.argv[1:] if args is None else args
    port = argv[0] if argv else ArmConfig.load().port
    from sts3215_driver.scservo_protocol import SCServoBus
    cfg = ArmConfig.load()
    bus = SCServoBus(port=port, baudrate=cfg.baudrate)
    try:
        final = run_calibration(bus, cfg)
    except (RuntimeError, KeyboardInterrupt) as e:
        print(f'\nCalibration aborted: {e}')
        return 1
    finally:
        bus.close()
    final.data['port'] = port
    path = final.save()
    print(f'\nSaved calibration to {path}')
    print('Next: ros2 launch hexapod_bringup arm.launch.py')
    return 0


if __name__ == '__main__':
    sys.exit(main())
