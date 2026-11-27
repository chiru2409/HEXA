# One-command robot, accurate mapping, Nav2

## 0. Install once (Jetson)
```bash
sudo apt install -y ros-humble-slam-toolbox ros-humble-nav2-bringup ros-humble-nav2-map-server \
  ros-humble-rplidar-ros ros-humble-rviz2 python3-numpy
```

## 1. Build
From the repository root (the folder that contains `src/`):
```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to hexapod_bringup --symlink-install && source install/setup.bash
```
Your own servo calibration lives in `src/hexapod_control/config/servo_config.yaml`; run the
[bring-up guide](../../docs/HEXAPOD_BRINGUP.md) first so the robot stands correctly.

## 2. The one command (everything at once)
```bash
ros2 launch hexapod_bringup robot.launch.py joy_driver:=udp joy_token:=MYSECRET
```
Starts walking (driver, automatic stand-up, then gait, IMU; `stand_up:=false` skips the stand-up), arm + webcam, controller receiver, cmd_vel mux, lidar +
filter + odometry, **SLAM mapping and Nav2 together**. Drive with the controller to build the
map, or click a Goal Pose in RViz and it walks there while mapping. No mode switching, no
extra terminals. Save the map any time with `ros2 run hexapod_navigation save_map room1`.

Optional extras on the same command:
* `record:=true` demo recorder (Start button toggles recording)
* `vla_url:=https://xxxx.trycloudflare.com/act vla_token:=TOKEN` learned-policy arm client
  (starts in dry run; `vla_dry_run:=false` lets it move the arm)
* `camera:=false arm:=false imu:=false lidar:=false`, `camera_device:=/dev/video1`
* `rviz:=true` RViz on the Jetson, `discovery_server:=true` for RViz on your VM (section 3)

Other modes: `mode:=nav map:=$HOME/maps/room1.yaml` (navigate on a saved map),
`mode:=slam` (mapping only, no Nav2), `mode:=teleop` (no map).

Controller (laptop sender unchanged): LB = walk deadman and "I'm driving" (overrides Nav2),
RB = arm deadman, Back = emergency stop (latched), Start = release the stop.

## 3. Seeing it in RViz
* **On the Jetson with a screen:** add `rviz:=true`.
* **On your laptop VM:** the VM must be in **Bridged** mode (NAT hides the VM's address from
  the Jetson, so ROS data can't come back). iPhone hotspots block multicast, so use unicast discovery:
  ```bash
  # Jetson: add discovery_server:=true to the launch command. In any other Jetson terminal:
  export ROS_DISCOVERY_SERVER=127.0.0.1:11811 ; ros2 daemon stop

  # VM:
  export ROS_DISCOVERY_SERVER=JETSON_IP:11811 ; ros2 daemon stop
  scp USER@JETSON_IP:~/hexapod-ros2/src/hexapod_navigation/rviz/mapping.rviz .
  rviz2 -d mapping.rviz
  ```
  Check from the VM with `ros2 topic list` (should list /scan, /map...). If bridged mode
  won't get an address on the hotspot, tell me and we use a browser viewer (Foxglove) instead.

## 4. Mapping accurately
Use the same one command from section 2 (mapping is already running in the default mode).
Before the first real map (5 minutes, saves hours):
1. **Scan orientation.** In RViz (Fixed Frame `base_link`) put the robot facing a wall: the red
   dots must appear in front of it. If they are 90/180 degrees off, change `lidar_yaw:=` (default -1.5708).
2. **Blank the robot's own body.** If the arm or legs show as a fixed arc of dots near the robot,
   note its angles (0 = forward, + = left) and add e.g. `mask_deg:="-25,25"` (several sectors:
   `"-25,25,150,-150"`).
3. **Odometry check.** Walk 1 m straight with LB; in RViz with Fixed Frame `odom` the robot
   should move ~1 m. The launch log prints every 10 s `scan matching: {'matched': N, ...}`.
   Mostly `matched` = good. Mostly `fallback` = lidar orientation wrong or the room has too few features.

How to drive for a clean map:
* Walk **slowly** (the hexapod's normal speed is fine), turn gently, pause for a second after
  sharp turns so the scan matcher catches up.
* Keep walls/furniture within 0.3 to 8 m. Glass, mirrors and black matte surfaces are
  invisible to the lidar. Don't let people walk next to the robot.
* Go around the room and **come back to where you started** so loop closure can fix drift.
* Keep the lidar level and rigid; a wobbling mount bends every wall.
* Watch the map in RViz; if a wall doubles, stop, drive back over that area slowly.

Save (while slam is still running):
```bash
ros2 run hexapod_navigation save_map room1
```
Writes `~/maps/room1.yaml/.pgm` (for navigation) and `room1.posegraph/.data` (slam_toolbox).

## 5. Navigating
```bash
ros2 launch hexapod_bringup robot.launch.py mode:=nav map:=$HOME/maps/room1.yaml joy_driver:=udp joy_token:=MYSECRET
```
Place the robot where it was when mapping started (the map origin), or click **2D Pose Estimate**
in RViz on the true position. Click **Goal Pose** to send it. Hold LB to take over, release to
let Nav2 continue, Back to stop everything.

## 6. What changed and why
* `laser_odometry` replaces open-loop cmd_vel integration: each lidar scan is matched to a keyframe
  and replaces the dead-reckoning guess (simulation, 14 m loop with 30% commanded-speed error: 0.20 m
  end error vs 4.67 m for plain dead reckoning; not yet measured on the robot). Blank corridors fall
  back to cmd_vel instead of drifting.
* `scan_filter` clamps the lidar to 0.2-8 m, where the A1M8 is accurate, and removes your own body.
* `cmd_vel_mux`: xbox_teleop publishes zero speed continuously, which would fight Nav2 for control.
* `slam.yaml`: `link_match_minimum_response_fine` was 1.0 (near-impossible, so scans rarely linked); now 0.1.
  Also finer turn/travel triggers for a slow robot.
