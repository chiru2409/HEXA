# Hexapod bring-up, calibration and tuning

Step-by-step procedure for bringing up the legs on new hardware. For the full robot in one command
(legs, arm, camera, lidar, SLAM, Nav2) see the [top-level README](../README.md) and
[NAVIGATION.md](../src/hexapod_navigation/NAVIGATION.md); this page is the low-level path you follow
once, before trusting the robot to stand and walk.

## Hardware

- Jetson Orin Nano (JetPack 6 / ROS 2 Humble)
- SmartElex serial bus servo driver board (raw UART/USB passthrough, no onboard MCU or SDK)
- 18x STS3215 bus servos for the legs, centred at tick 2048
- MPU6050 IMU (I2C)
- RPLidar A1M8

## Provenance

Leg geometry (coxa 45.0 mm, femur 77.1 mm, tibia 115.6 mm and each leg's mount position and yaw) comes
from the chassis manufacturer's published URDF. The STS3215 protocol driver, 3-DOF leg inverse
kinematics, tripod/wave gait engine, calibration tooling and IMU leveling are original code, verified
numerically (see `src/hexapod_kinematics/test`).

## 1. Install dependencies (on the Jetson)

```bash
sudo apt install python3-pip python3-smbus i2c-tools
pip3 install pyserial pyyaml smbus2 --break-system-packages
sudo apt install ros-humble-tf-transformations
```

Enable I2C and add your user to `dialout` (serial) and `i2c` groups:
```bash
sudo usermod -aG dialout,i2c $USER   # log out/in after this
```

## 2. Build

```bash
cd ~/hexapod-ros2
colcon build --symlink-install
source install/setup.bash
```

## 3. Bring-up sequence — **do this in order, robot propped up off the ground first**

### 3a. Confirm every servo responds and IDs are correct
```bash
ros2 run hexapod_control servo_check /dev/ttyACM0
```
(the SmartElex board enumerated as `/dev/ttyACM0` on our test hardware —
double check with `ls /dev/ttyACM*` in case yours differs)

All 18 IDs should report OK. If any are missing, check that servo's wiring
before doing anything else — do not proceed with a leg that isn't
responding.

### 3b. Check I2C sees the MPU6050
```bash
i2cdetect -y 1
```
**Note**: in earlier testing on this exact hardware, the MPU6050 was
never successfully detected — bus 1 came up empty, and a lengthy
investigation through the Jetson's device tree (several other I2C
buses, including one that's disabled at the hardware level for this
header pin group) didn't resolve it either. If you hit the same wall,
this is a real unresolved item, not something you're doing wrong necessarily —
worth re-checking wiring continuity with a multimeter and confirming
which physical header pins your Orin Nano carrier board actually routes
to which `/dev/i2c-N`, since that mapping isn't always what the
board's silkscreen implies.

### 3c. Prop the robot up (feet off the ground / table) and stand up
```bash
ros2 run hexapod_control stand_up --ros-args -p config_path:=install/hexapod_control/share/hexapod_control/config/servo_config.yaml
```
Watch closely. Each leg should rise smoothly to a symmetric splayed
stance. **If any leg moves the wrong way** (coxa swings inward instead of
outward, femur/tibia fold instead of extend, etc.), stop, and flip that
joint's `direction` from `1` to `-1` (or vice versa) in
`hexapod_control/config/servo_config.yaml`, rebuild, and try again. This
is expected — I picked reasonable mirrored-leg defaults but your exact
assembly/wiring may differ.

### 3d. Fine-trim with `offset_deg`
Once directions are correct, if a leg's stance isn't quite symmetric
(e.g. tibia not fully extended-looking, coxa not pointing exactly
outward), nudge that joint's `offset_deg` a few degrees at a time and
re-run `stand_up` until it looks right. This compensates for the servo
horn not landing exactly on the kinematic zero when you centered it at
2048.

### 3e. Walk
With the robot now safely propped up (do a first test off the ground!):
```bash
# terminal 1
ros2 launch hexapod_bringup walk.launch.py

# terminal 2
ros2 launch hexapod_bringup teleop.launch.py
```
`w/a/s/d` to move, `q/e` to turn, space to stop.

Once you're confident it's walking correctly in the air, set it down.

## 4. Tuning parameters (all via `ros2 launch ... gait:=... step_period_s:=...` or editing the launch file)

- `gait`: `tripod` (fast, 3 legs airborne at once) or `wave` (slow, 1 leg airborne at a time, more stable)
- `step_period_s`: seconds per full gait cycle
- `lift_height_mm` / `stance_height_mm` / `stance_radius_mm`: gait node parameters, see `gait_node.py`
- `leveling_enabled` / `leveling_gain`: IMU-based body leveling — set `leveling_gain` to 0 to disable if it oscillates, or lower it (default 0.6)
