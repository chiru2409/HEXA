#!/usr/bin/env bash
# Train an ACT policy from scratch on the local single-camera hexapod-arm dataset (CUDA GPU / Colab).
# Usage: bash train_act.sh DATASET_ROOT OUTPUT_DIR [STEPS] [BATCH]
# Resume after a disconnect: run the same command again (it finds the newest checkpoint).
# Env: SAVE_FREQ (default 2000), LOG_FREQ (default 100), WORKERS (default 2),
#      CHUNK (default 30 = 3 s at 10 Hz), N_ACT (default 10 = re-plan every 1 s), EXTRA (extra flags)
set -euo pipefail

# Refuse to train on CPU (lerobot silently falls back, which is ~100x slower). ALLOW_CPU=1 overrides.
if [[ "${ALLOW_CPU:-0}" != "1" ]]; then
  python3 -c "import sys, torch; sys.exit(0 if torch.cuda.is_available() else 1)" 2>/dev/null || {
    echo "ERROR: no CUDA GPU found. In Colab: Runtime > Change runtime type > T4 GPU, then reconnect and rerun."
    exit 1
  }
fi
DATASET_ROOT="${1:?dataset root (folder made by convert_to_lerobot.py)}"
OUTPUT_DIR="${2:?output dir, e.g. /content/drive/MyDrive/hexapod_training/act_hexapod}"
STEPS="${3:-20000}"
BATCH="${4:-16}"

LATEST="$(ls -d "$OUTPUT_DIR"/checkpoints/[0-9]* 2>/dev/null | sort | tail -1 || true)"
if [[ -n "$LATEST" ]]; then
  CFG="$LATEST/pretrained_model/train_config.json"
  [[ -f "$CFG" ]] || { echo "Missing $CFG"; exit 1; }
  echo ">>> Resuming from $LATEST"
  exec lerobot-train --config_path="$CFG" --resume=true
fi
[[ -e "$OUTPUT_DIR" && -n "$(ls -A "$OUTPUT_DIR" 2>/dev/null)" ]] && { echo "$OUTPUT_DIR is not empty and has no checkpoints. Use a new folder."; exit 1; }

SAVE_FREQ="${SAVE_FREQ:-2000}"
LOG_FREQ="${LOG_FREQ:-100}"
WORKERS="${WORKERS:-2}"
CHUNK="${CHUNK:-30}"
N_ACT="${N_ACT:-10}"
exec lerobot-train \
  --policy.type=act \
  --policy.device=cuda \
  --policy.push_to_hub=false \
  --policy.chunk_size="$CHUNK" \
  --policy.n_action_steps="$N_ACT" \
  --dataset.repo_id=local/hexapod_arm \
  --dataset.root="$DATASET_ROOT" \
  --output_dir="$OUTPUT_DIR" \
  --job_name=act-hexapod-arm \
  --batch_size="$BATCH" \
  --steps="$STEPS" \
  --save_checkpoint=true \
  --save_freq="$SAVE_FREQ" \
  --log_freq="$LOG_FREQ" \
  --num_workers="$WORKERS" \
  ${EXTRA:-}
