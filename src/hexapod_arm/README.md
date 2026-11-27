# hexapod_arm — SO-ARM101 on the hexapod

SO-ARM101 (5 joints + gripper, 6x STS3215) with a USB webcam on the arm.

## Hardware rules (read first)
- **Shared bus.** Arm servos use IDs **19-24**, legs 1-18, all on one board. Only one process may
  own the serial port, so `sts3215_driver` (started by `walk.launch.py`) owns it and the arm node talks
  to the driver over topics (`servo_controller`, `joint_raw_states`, `arm_torque`). Leg servos get
  torque at startup; arm servos only after calibration. `arm_calibrate` is the one exception: stop the
  walking stack first, because it opens the port directly.
- **Power.** Six more STS3215s can pull several amps when they stall. Feed the arm from its own
  buck converter (common GND with the Jetson), not from the Jetson's 5 V rail, or the Jetson will brown out.
- **Centre of mass.** Mount low and near the body centre; walk with the arm stowed (`arm/stow`).
  The arm node warns if you walk with it extended.
- **Lidar.** An arm in front of the RPLidar blocks part of the scan; stow it or mask that sector.
- **Webcam:** on the arm, USB 2.0 MJPG 640x480@15 is plenty; plug it directly into the Jetson (avoid weak hubs).

## First run
    colcon build --packages-select hexapod_arm hexapod_bringup && source install/setup.bash
    # stop walk.launch.py first!
    ros2 run hexapod_arm arm_calibrate /dev/ttyACM0     # ~3 min, guided, arm torque OFF
    ros2 launch hexapod_bringup walk.launch.py           # owns the bus (legs + arm IDs)
    ros2 launch hexapod_bringup arm.launch.py            # arm + webcam + TF
    ros2 launch hexapod_bringup arm_teleop.launch.py     # Xbox: LB walks, RB arm

No hardware yet: `ros2 launch hexapod_bringup arm.launch.py sim:=true camera:=false`.

## Joint convention
Zero = arm **straight up**. Directions are measured from *your* hand motions during calibration,
so servo orientation never needs guessing. Edit link lengths in `~/.config/hexapod/arm_config.yaml`
(`geometry:`) after measuring axis-to-axis on your build; they affect Cartesian control and TF only.

## Xbox controls (hold RB)
Left stick = tool forward/back/left/right · right stick V = up/down, H = wrist roll ·
D-pad up/down = tool pitch · A/B close/open gripper · Y stow · X home.

## Topics
`arm/joint_cmd` · `arm/ee_vel` · `arm/ee_delta` · `arm/gripper_cmd` · `arm/joint_states`;
services `arm/enable`, `arm/home`, `arm/stow`. Camera: `arm_camera/image_raw[/compressed]`.

## VLA / OpenVLA — what is realistic
- **OpenVLA-7B cannot run on the Orin Nano 8 GB.** Run `vla_server/openvla_server.py` on a GPU PC
  (4-bit ≈ 8 GB VRAM); the Jetson only sends JPEG + instruction and executes the returned action.
- **Stock OpenVLA will not work zero-shot on an SO-101** (different robot, camera and action space).
  Workflow: record demos (`episode_recorder`, drive with the Xbox) → convert to RLDS/LeRobot →
  LoRA fine-tune on the GPU PC → serve with `--model <your checkpoint> --unnorm-key <your dataset>`.
- Lighter alternatives with first-class SO-101 support: LeRobot ACT / SmolVLA.
- Test the pipeline now with no model: `python3 vla_server/openvla_server.py --mock`.

Bring-up order: server `--mock` → `ros2 launch hexapod_bringup arm_vla.launch.py server_url:=http://<pc>:8000/act`
(dry-run) → `ros2 topic pub --once /vla/instruction std_msgs/msg/String "{data: 'pick up the cup'}"` →
`ros2 service call /vla/enable std_srvs/srv/SetBool "{data: true}"` → read the dry-run log →
`dry_run:=false` only with a hand on the power switch.

## Collecting Xbox demonstrations

For the first pilot episode and raw-data inspection steps, see
[`DATA_COLLECTION.md`](DATA_COLLECTION.md). The current recorder output is raw
ROS data and needs a LeRobot-format conversion before it can be used to train a
standard LeRobot policy.

Training: see [TRAIN_SMOLVLA.md](TRAIN_SMOLVLA.md).
Remote control over Wi-Fi: see [REMOTE_CONTROL.md](REMOTE_CONTROL.md).
