# Xbox demonstration recording with joint-position actions

This guide records a LeRobot-convertible raw episode from the working ROS 2 Xbox
arm setup. It does not recalibrate the servos or change their IDs. The calibrated
arm config is `~/.config/hexapod/arm_config.yaml` and must continue to use IDs
19–24. Each frame now contains measured joint state plus the commanded joint
targets used as the policy action.

## Before you start

- Put the hexapod on a stable surface and keep the arm workspace clear.
- Close EmberArm and any LeRobot process that may open `/dev/ttyACM0`. Only the
  ROS servo driver should own the shared bus during this recording.
- Keep the Xbox button mapping that already worked for you. Do not run both
  `joy_node` and `xbox360_usb_joy` at the same time.
- Your workspace has a local webcam change to `/dev/video1`. The launch argument
  overrides that Python default, so pass `camera_device:=/dev/video1` explicitly.

## Rebuild after the arm target topic change

Stop the old arm launch, then rebuild the arm-only packages:

```bash
cd ~/hexapod-ros2
source /opt/ros/humble/setup.bash
colcon build --packages-select hexapod_arm hexapod_bringup
source install/setup.bash
```

## Start the arm and Xbox teleop

Open three terminals on the Jetson. In each terminal, source ROS and this
workspace:

```bash
source /opt/ros/humble/setup.bash
source ~/hexapod-ros2/install/setup.bash
```

**Terminal 1 — arm bus and camera (arm-only, no walking):**

```bash
ros2 launch hexapod_bringup arm_only.launch.py camera_device:=/dev/video1
```

In another terminal, confirm measured and target joint topics are live before
recording:

```bash
ros2 topic echo --once /arm/joint_states
ros2 topic echo --once /arm/joint_targets
```

**Terminal 2 — Xbox teleop:**

```bash
ros2 run joy joy_node
```

If your wired Xbox needs the workspace USB driver, run this instead of `joy_node`:

```bash
ros2 run hexapod_arm xbox360_usb_joy
```

**Terminal 3 — arm teleop:**

```bash
ros2 run hexapod_arm arm_xbox_teleop
```

Use only one joystick driver. Running the combined `arm_teleop.launch.py` also
starts the hexapod teleop node, so these standalone commands are for arm-only
recording.

**Terminal 4 — recorder:**

```bash
ros2 run hexapod_arm episode_recorder --ros-args \
  -p instruction:="Pick up the red block and place it in the bin" \
  -p rate_hz:=10.0 \
  -p button_toggle:=99
```

The recorder writes under `~/hexapod_data` by default. Use a separate sourced
terminal to start recording:

```bash
ros2 service call /recorder/toggle std_srvs/srv/Trigger "{}"
```

Call it once to start, perform one clean task, then call it again to stop.

## Inspect the pilot episode

After stopping the recorder, run:

```bash
python3 ~/hexapod-ros2/src/hexapod_arm/tools/inspect_episodes.py
```

The inspector selects the latest episode and checks that JPEGs, measured joint
state, joint-target actions, timing values, and commanded velocities were saved. Confirm that the
reported episode contains frames from the whole task and that the camera view
shows the object and gripper clearly. Keep the camera fixed for later episodes.

## What this pilot does and does not establish

The raw episode is not itself a LeRobot dataset. Once you have one or more new
episodes with joint-target actions, convert them in a Python environment with
LeRobot and Pillow installed. This is local-only; it does not upload anything:

```bash
python3 ~/hexapod-ros2/src/hexapod_arm/tools/convert_to_lerobot.py \
  ~/hexapod_data/episode_0006 \
  --repo-id local/hexapod_arm_pickplace \
  --root ~/lerobot_datasets/hexapod_arm_pickplace
```

Pass multiple episode folders before `--repo-id` to combine episodes. Use a new
output directory each time. The converter rejects old raw episodes without
`action` joint targets; the first pilot captured before this update is therefore
not convertible to the selected joint-position action format.

The resulting `observation.images.camera1`, `observation.state`, and `action`
features use a six-value order: five calibrated arm joints followed by gripper.
After inspecting the dataset, follow `TRAIN_SMOLVLA.md`.
Keep training and inference environments separate from the Jetson ROS bus owner.
