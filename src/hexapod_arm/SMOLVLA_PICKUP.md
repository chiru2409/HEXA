# Run the SmolVLA pickup attempt

The checkpoint was trained to output six **absolute joint targets**, in this
order: `shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`,
`wrist_roll`, `gripper`. The existing `vla_client` sends Cartesian deltas and
must not be used with this model.

Checkpoint comes from `TRAIN_SMOLVLA.md`. For
the first attempt, keep the camera, box, table, and arm start pose the same as
the recorded demo. The bridge below starts disabled in dry-run mode and clamps
each arm-joint target to 0.08 rad from the latest measured pose.

## 1. Put the Colab inference server script in Drive

From a desktop terminal, copy the server script to a convenient folder:

```bash
cp ~/hexapod-ros2/src/hexapod_arm/tools/smolvla_colab_server.py ~/Downloads/
```

Upload `smolvla_colab_server.py` into the existing Google Drive folder
`MyDrive/hexapod_training`, beside the episode zip and converter script.

## 2. Start SmolVLA on the Colab GPU

In Colab, add a **new code cell** and run:

```python
from google.colab import drive
drive.mount('/content/drive')

import os, subprocess

assert os.path.isdir('/content/drive/MyDrive/hexapod_training/smolvla_hexapod/checkpoints/last/pretrained_model'), 'Checkpoint not found on Drive'
subprocess.run([
    'bash', '-lc',
    'wget -q https://github.com/cloudflare/cloudflared/releases/latest/download/cloudflared-linux-amd64 -O /usr/local/bin/cloudflared && chmod +x /usr/local/bin/cloudflared'
], check=True)
assert os.path.isfile('/content/drive/MyDrive/hexapod_training/smolvla_colab_server.py'), 'Upload smolvla_colab_server.py to the Drive folder first'
!python /content/drive/MyDrive/hexapod_training/smolvla_colab_server.py
```

Keep this cell running. It prints `SERVER_URL=...` and a one-time API token.
Copy both values. The token authorizes the public temporary tunnel; do not post
it publicly. If Colab says `cloudflared: not found`, rerun the cell from the
`subprocess.run` line onward.

## 3. Build the ROS bridge on the Jetson

In a Jetson terminal:

```bash
source /opt/ros/humble/setup.bash
cd ~/hexapod-ros2
colcon build --packages-select hexapod_arm --symlink-install
source install/setup.bash
```

Start the usual arm and webcam nodes in separate sourced terminals, using the
camera device that you normally use (`/dev/video1`); the launch commands are
in `DATA_COLLECTION.md`. Ensure the arm is calibrated. Stop Xbox arm
teleoperation before enabling the policy, and keep the hexapod stationary.

In another sourced terminal, start the bridge in **dry-run**. Replace the URL
and token with the values printed by Colab:

```bash
source /opt/ros/humble/setup.bash
source ~/hexapod-ros2/install/setup.bash
ros2 run hexapod_arm smolvla_client --ros-args \
  -p server_url:='https://YOUR-URL.trycloudflare.com' \
  -p api_token:='PASTE-THE-COLAB-TOKEN' \
  -p dry_run:=true -p max_steps:=100 -p timeout_s:=30.0
```

Set the instruction and enable dry-run inference:

```bash
ros2 topic pub --once /smolvla/instruction std_msgs/msg/String "{data: 'Pick up the box and place it in the target area'}"
ros2 service call /smolvla/enable std_srvs/srv/SetBool "{data: true}"
```

The terminal prints predicted joint targets but does not move the arm. Stop
here if targets do not resemble the recorded approach, grasp, lift, and place.

## 4. Make one bounded pickup attempt

Only after the dry-run predictions look plausible, keep a hand on the arm power
switch and run:

```bash
ros2 service call /arm/enable std_srvs/srv/SetBool "{data: true}"
ros2 param set /smolvla_client dry_run false
ros2 service call /smolvla/enable std_srvs/srv/SetBool "{data: true}"
```

Stop immediately with Ctrl+C or disable the bridge with:

```bash
ros2 service call /smolvla/enable std_srvs/srv/SetBool "{data: false}"
```

The bridge stops on network errors or stale robot data and after 100 actions.
Keep the Colab cell and temporary tunnel running throughout the attempt. This
uses Colab's GPU for live inference; closing the notebook disconnects the
policy.
