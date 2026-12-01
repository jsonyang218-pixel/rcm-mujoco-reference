#!/usr/bin/env bash
set -uo pipefail
cd /home/him1/mujoco_bc/rcm_4090_deploy
source .venv/bin/activate
unset PYTHONPATH PYTHONHOME
export DISPLAY=:1
export DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/1000/bus
export XDG_RUNTIME_DIR=/run/user/1000
export CUDA_VISIBLE_DEVICES=0
export CUDA_DEVICE_ORDER=PCI_BUS_ID
export MUJOCO_GL=egl
export MUJOCO_EGL_DEVICE_ID=0
export RCM_DRIVER_VARIANT=g10
export MPLBACKEND=Agg
export OMP_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
export MKL_NUM_THREADS=1
export PYTHONDONTWRITEBYTECODE=1
export TORCH_DISABLE_NATIVE_JIT=1
out=runs/20261128/nearfield_matched_surface_v1
export NEARFIELD_STARTUP_FIFO="$1"
.venv/bin/python -E -B -u "$out/batch.py" run 2>&1 | tee -a "$out/terminal.log"
rc=${PIPESTATUS[0]}
printf '\nExit=%s; results=%s; logs retained.\n' "$rc" "$out"
exit "$rc"

