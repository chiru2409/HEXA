# Documentation

| Guide | What it covers |
|---|---|
| [Hexapod bring-up and calibration](HEXAPOD_BRINGUP.md) | Servo check, stand-up, direction and offset trimming, gait tuning |
| [Mapping and navigation](../src/hexapod_navigation/NAVIGATION.md) | One-command launch, RViz on a laptop, mapping, saving maps, Nav2 |
| [Remote control](../src/hexapod_arm/REMOTE_CONTROL.md) | Hotspot networking, SSH, controller on a laptop over UDP |
| [Arm](../src/hexapod_arm/README.md) | Arm control, calibration, teleop |
| [Collecting demonstrations](../src/hexapod_arm/DATA_COLLECTION.md) | Recording episodes with the controller |
| [Training ACT](../src/hexapod_arm/TRAIN_ACT.md) / [SmolVLA](../src/hexapod_arm/TRAIN_SMOLVLA.md) | Training on a free Colab GPU |
| [Running the learned policy](../src/hexapod_arm/SMOLVLA_PICKUP.md) | Remote inference server and the policy client |
| [Local AI assistant](../local_ai/README.md) | Offline chat and voice prototype |

Figures: `figures/make_odometry_figure.py` regenerates the simulated odometry plot;
`architecture.mmd` is the source of the architecture diagram (Mermaid).
