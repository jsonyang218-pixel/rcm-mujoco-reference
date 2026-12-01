#!/usr/bin/env bash
set -eu
cd /home/him1/mujoco_bc/rcm_4090_deploy
out=runs/20261127/ppt_closed_loop_video_v3
printf '{"pid":%d,"started":"%s"}\n' "$$" "$(date --iso-8601=seconds)" > "$out/start_receipt.json"
exec env MUJOCO_GL=egl .venv/bin/python -u "$out/render_replay.py" > "$out/render.log" 2>&1

