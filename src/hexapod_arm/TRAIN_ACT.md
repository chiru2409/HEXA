# ACT instead of SmolVLA

ACT is a small (tens of millions of parameters) policy trained from scratch on your demos.
It ignores the text instruction, so use one task per model. Train with
`tools/train_act.sh` (same dataset as SmolVLA), then serve with
`python smolvla_colab_server.py --policy act --checkpoint <.../pretrained_model>`
and use the same `smolvla_client` on the Jetson (see SMOLVLA_PICKUP.md).

## Smooth playback (chunk mode)
`smolvla_client` now defaults to `chunk_mode:=true`: it fetches `chunk_n` (10) actions per request and plays
them at a steady `rate_hz` (10), prefetching the next block and blending between blocks. Use
`-p chunk_mode:=false` to go back to one web request per step (slower, ~4 Hz). Servo vibration itself is
reduced with `ros2 launch hexapod_bringup arm_only.launch.py tune_pid:=true`.
