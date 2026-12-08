#!/usr/bin/env bash
set -o pipefail
cd /home/him1/mujoco_bc/rcm_4090_deploy || exit 1
export PYTHONUNBUFFERED=1
export PYTHONDONTWRITEBYTECODE=1
export CUDA_VISIBLE_DEVICES=0
export MUJOCO_GL=egl
run_dir=/home/him1/mujoco_bc/rcm_4090_deploy/runs/20261208/surface_dev20_v1
if [[ -e "$run_dir/terminal.log" ]]; then
    printf '已有终端日志，拒绝重复启动：%s\n' "$run_dir/terminal.log"
    exit 1
fi
.venv/bin/python -u -E -B "$run_dir/evaluate_dev20.py" --output-dir "$run_dir" 2>&1 | tee "$run_dir/terminal.log"
run_exit_code=${PIPESTATUS[0]}
printf '\n测试进程退出码：%s\n结果目录：%s\n' "$run_exit_code" "$run_dir"
read -r -p '按回车关闭窗口。'
exit "$run_exit_code"
