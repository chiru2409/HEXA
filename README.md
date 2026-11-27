# Hexapod + Arm: a ROS 2 mobile-manipulation platform on Jetson Orin Nano

[![CI](https://github.com/your-github-username/hexapod-ros2/actions/workflows/ci.yml/badge.svg)](https://github.com/your-github-username/hexapod-ros2/actions/workflows/ci.yml)
![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros)
![Python](https://img.shields.io/badge/Python-3.10-3776AB?logo=python&logoColor=white)
![Jetson Orin Nano](https://img.shields.io/badge/NVIDIA-Jetson%20Orin%20Nano-76B900?logo=nvidia&logoColor=white)
![License](https://img.shields.io/badge/license-MIT-blue)

A six-legged walking robot carrying a six-servo arm, running on a single Jetson Orin Nano. The whole
software stack lives in this repository: servo protocol driver, inverse kinematics, gait engine,
calibration tooling, wireless teleoperation, SLAM and Nav2 integration, and an imitation-learning
pipeline for the arm.

<p align="center">
  <img src="media/hexapod.jpg" alt="The hexapod with its orange 3D-printed arm and gripper camera" width="620">
</p>

## Why this project

The chassis (a RoSpider shell) was retrofitted with different hardware than the stock kit: a Jetson Orin
Nano, 18 Feetech STS3215 bus servos, an RPLidar A1M8 and an SO-ARM101 arm. None of that is supported by the
manufacturer's software, so the walking stack, drivers, calibration, navigation glue and learning
pipeline were written from scratch.

## What works today

| Area | What it does | Status |
|---|---|---|
| **Walking** | 18-DOF leg kinematics, tripod and wave gaits, smooth foot trajectories, automatic stand-up before the gait starts | Working on the robot |
| **Calibration** | Per-joint direction and offset calibration, hand-posed stance capture that refuses implausible results, live joint monitor | Working |
| **Arm** | Six-servo arm on the same servo bus as the legs, Xbox teleop with a deadman button, named poses, safety limits | Working |
| **Remote control** | Xbox controller over USB, or streamed from a laptop over UDP with token auth, packet ordering and a 0.3 s failsafe | Working; link drops seen on a phone hotspot (see limitations) |
| **One-command bring-up** | `robot.launch.py` starts driver, stand-up then gait, arm, camera, controller, lidar, SLAM and Nav2 | Full stack launches and all nodes activate on the robot |
| **Mapping and navigation** | slam_toolbox and Nav2 with a joystick/Nav2 arbitration node and an e-stop | Integrated; map quality not yet validated on the robot |
| **Scan-matching odometry** | Corrects the robot's open-loop velocity estimate with lidar scan matching | Verified in simulation; on-robot validation pending |
| **Imitation learning** | Record demos with controller buttons, convert to a LeRobot dataset, train ACT / SmolVLA on a free Colab GPU, run inference remotely | Pipeline complete (50 demos); grasp success not yet achieved |
| **IMU body levelling** | MPU6050 driver and complementary filter | Code written; sensor not yet detected on the I2C bus |
| **Local AI assistant** | Ollama, Open WebUI and a voice pipeline as scripts (`local_ai/`) | Prototype, not part of the main stack |

## Architecture

<p align="center">
  <img src="media/architecture.png" alt="System architecture: operator laptop, Jetson Orin Nano nodes and a Colab GPU policy server" width="900">
</p>

Design choices worth knowing about:

- **One owner for the servo bus.** `sts3215_driver` is the only process that opens the serial port. Legs
  (IDs 1-18) and the arm (IDs 19-24) share the bus through it, so they cannot fight each other.
- **A single velocity path.** The joystick publishes `cmd_vel_teleop` and Nav2 publishes `cmd_vel`;
  `cmd_vel_mux` picks one and publishes `cmd_vel_out`, which feeds the gait and the odometry. Holding LB
  always gives you manual control, Back latches an e-stop.
- **Fail-safe by default.** The wireless controller drops to neutral after 0.3 s without packets, the policy
  client clamps every arm step, and the calibration tool refuses to write a config with implausible offsets.

## Engineering highlights

- **Kinematics.** Closed-form 3-DOF leg IK and FK, tested for round-trip agreement over the leg's
  workspace and for reachability of the default stance (`src/hexapod_kinematics/test`).
- **Gait.** Tripod and wave gaits with smootherstep swing trajectories, chosen to reduce impact loads on a
  chassis heavier than stock.
- **Calibration.** `capture_pose` turns a hand-posed stance into per-joint offsets, with a live view and
  plausibility checks: it refuses to write a config with offsets beyond 40 degrees or servo positions
  near the encoder wrap-around.
- **Lidar pipeline.** A filter clamps the range window and masks the robot's own body. Scan-matching
  odometry matches each scan to a keyframe, with a prior pulling it toward dead reckoning along directions
  the scan cannot observe (corridors), and falls back to dead reckoning when a match is poor.
- **Imitation learning.** Controller-triggered episode recorder, LeRobot v3 conversion, training scripts
  with auto-resume, and a policy client that plays back action chunks with latency compensation, blending
  and per-step safety clamps.

### Odometry, in simulation

<p align="center">
  <img src="media/odometry_simulation.png" alt="Simulated 14 m loop: dead reckoning drifts 4.67 m, scan matching ends 0.20 m off" width="560">
</p>

A simulated robot drives a 14 m loop in a 6 x 4 m room while its commanded speed is 30% wrong (as if its
feet were slipping). Plain dead reckoning ends 4.67 m off; scan matching ends 0.20 m off. **This is a
simulation, not a measurement from the robot.** The script that produced it is
[`docs/figures/make_odometry_figure.py`](docs/figures/make_odometry_figure.py).

## Quick start

Needs a Jetson (or any Ubuntu 22.04 machine) with ROS 2 Humble, plus:

```bash
sudo apt install ros-humble-slam-toolbox ros-humble-nav2-bringup ros-humble-nav2-map-server \
  ros-humble-rplidar-ros ros-humble-rviz2 python3-numpy
pip3 install pyserial pyyaml smbus2 --break-system-packages

git clone https://github.com/your-github-username/hexapod-ros2.git && cd hexapod-ros2
source /opt/ros/humble/setup.bash
colcon build --packages-up-to hexapod_bringup --symlink-install
source install/setup.bash
```

Calibrate the legs once ([bring-up guide](docs/HEXAPOD_BRINGUP.md)), then run everything:

```bash
ros2 launch hexapod_bringup robot.launch.py joy_driver:=usb          # controller on the robot
ros2 launch hexapod_bringup robot.launch.py joy_driver:=udp joy_token:=SECRET   # controller on a laptop
```

| Option | Effect |
|---|---|
| `mode:=full` (default) | SLAM mapping and Nav2 together: drive to map, or click a goal in RViz |
| `mode:=nav map:=~/maps/room.yaml` | Navigate on a saved map |
| `mode:=slam` / `mode:=teleop` | Mapping only / no map |
| `camera:=false arm:=false imu:=false lidar:=false` | Leave parts out |
| `rviz:=true`, `discovery_server:=true` | RViz on the robot, or RViz on a laptop over Wi-Fi |
| `record:=true`, `vla_url:=... vla_token:=...` | Demo recorder, learned-policy arm client |

Controls: **LB** walk and manual override, **RB** arm, **Back** e-stop, **Start** release the e-stop.
Details: [navigation and mapping](src/hexapod_navigation/NAVIGATION.md),
[remote control](src/hexapod_arm/REMOTE_CONTROL.md).

## Repository layout

```
src/
  hexapod_msgs/         servo messages
  sts3215_driver/       Feetech STS3215 protocol and the servo-bus node
  hexapod_kinematics/   leg IK/FK and gait trajectories (pure Python, unit tested)
  hexapod_control/      gait node, calibration, stand-up, teleop, diagnostics
  hexapod_arm/          arm control, teleop, UDP controller link, episode recorder, policy client, training tools
  hexapod_navigation/   lidar filter, scan-matching odometry, cmd_vel mux, SLAM and Nav2 configs, RViz layout
  hexapod_bringup/      launch files (robot.launch.py is the entry point)
  mpu6050_driver/       IMU driver
docs/                   guides and the figure script
local_ai/               offline voice/chat assistant prototype
media/                  images used in this README
```

## Hardware

Jetson Orin Nano, 18 x Feetech STS3215 servos for the legs, SO-ARM101 arm (6 servos on the same bus), serial
bus servo driver board, RPLidar A1M8, MPU6050 IMU, USB webcam on the gripper, Xbox 360 controller.

## Tests

```bash
pip install numpy pyyaml pytest
for p in hexapod_kinematics hexapod_arm hexapod_navigation; do (cd src/$p && python -m pytest -q test); done
```

35 unit tests cover the kinematics, arm calibration and kinematics, the wireless controller protocol, the
action-chunk player, the scan matcher, the lidar filter and the velocity switch. They run in CI on every push.
Nothing here replaces testing on the robot: the hardware-facing nodes are exercised on the physical build.

## Known limitations and roadmap

- **The learned pick-up does not succeed yet.** Motion is smooth, but the arm does not grasp the object.
  Next steps: a second fixed camera, a replay test to separate tracking error from policy error, more
  and cleaner demonstrations.
- **The wireless controller link drops on a phone hotspot.** The failsafe works as designed (the robot
  stops), but the stream reconnects roughly once a second. A wired controller or a proper router is the fix.
- **Mapping accuracy is unvalidated on hardware.** The whole stack launches, but map quality and
  navigation reliability still need measured trials; the odometry result above is simulated.
- **IMU not yet working.** The driver is written, but the sensor was not detected on the I2C bus.
- **Planned:** a choreographed dance mode, Nav2 tuning on the real robot, a physics-simulator model for
  policy experiments, and moving the Jetson from an SD card to an NVMe SSD.

## Documentation

[Docs index](docs/README.md): bring-up and calibration, navigation, remote control, data collection,
training (ACT and SmolVLA), and the policy client.

## Author

Built by Chiranthan P.

## Acknowledgements

ROS 2, slam_toolbox and Nav2, Hugging Face LeRobot, Feetech STS3215 servos, Slamtec RPLidar. Leg geometry
comes from the chassis manufacturer's published URDF.

## License

MIT, see [LICENSE](LICENSE).
