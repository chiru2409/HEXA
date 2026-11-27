# Train SmolVLA from your Xbox demonstrations

Pipeline: record on the Jetson -> convert -> upload to Drive -> train on Colab GPU
-> run the Colab inference server -> `smolvla_client` on the Jetson.

## 1. Record good data (`DATA_COLLECTION.md`)
- Fixed camera mount, fixed lighting, same start pose (use `/arm/stow`/`home`).
- Aim for **50 episodes** (e.g. 5 object positions x 10), each one clean attempt at 10 Hz.
  25 or fewer generally performs poorly; one instruction string per task.
- Run `tools/inspect_episodes.py` after each session and delete bad episodes.

## 2. Convert (on any machine with `pip install lerobot pillow`)
```bash
python3 tools/convert_to_lerobot.py ~/hexapod_data/episode_* \
  --repo-id local/hexapod_arm --root ~/lerobot_datasets/hexapod_arm
cd ~/lerobot_datasets && zip -r hexapod_arm.zip hexapod_arm
```
Upload `hexapod_arm.zip`, `train_smolvla.sh`, `smolvla_colab_server.py` to Drive `MyDrive/hexapod_training/`.

## 3. Train on Colab (GPU runtime; A100/L4 best, T4 use batch 8-16)
```python
from google.colab import drive; drive.mount('/content/drive')
!pip install -q "lerobot[smolvla]"
!unzip -q /content/drive/MyDrive/hexapod_training/hexapod_arm.zip -d /content/
!bash /content/drive/MyDrive/hexapod_training/train_smolvla.sh /content/hexapod_arm /content/drive/MyDrive/hexapod_training/smolvla_hexapod 20000 32
```
Checkpoints go to Drive every 2000 steps. If Colab disconnects, rerun the pip/unzip cells,
then `!RESUME=1 bash .../train_smolvla.sh /content/hexapod_arm /content/drive/MyDrive/hexapod_training/smolvla_hexapod`.
Flags follow the published SO-101 fine-tune recipe (`--policy.path=lerobot/smolvla_base`,
`--policy.empty_cameras`, `--dataset.root`); `lerobot` versions change, so if a flag is rejected
run `!lerobot-train --help | grep -i empty`.

Quick smoke test first: pass `200` steps and batch `8`, then confirm a checkpoint appears.

## 4. Run it
Follow `SMOLVLA_PICKUP.md` (server -> dry-run -> bounded live attempt). The server loads
`.../smolvla_hexapod/checkpoints/last/pretrained_model`; the client now asks the server to
`policy.reset()` at every enable/instruction change.

## 5. Evaluate honestly
Run 10 trials per object position, record success/fail, and add demos for the failures.
