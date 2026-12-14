#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/environment.sh"

minione_mujoco_env
jobs=${MINIONE_BUILD_JOBS:-4}
[[ "$jobs" =~ ^[1-9][0-9]*$ ]] || minione_error "MINIONE_BUILD_JOBS 必须是正整数"
prefix=${MINIONE_MUJOCO_CMAKE_PREFIX:-${CONDA_PREFIX:-}}
prefix_arg=()
if [[ -n "$prefix" ]]; then
    prefix_arg=(-DCMAKE_PREFIX_PATH="$prefix")
fi
cmake -S "$MINIONE_ROOT" -B "$MINIONE_MUJOCO_BUILD" -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DHIGHTORQUE_BUILD_DEMO=OFF -DMINIONE_BUILD_GAZEBO=OFF -DMINIONE_BUILD_ROS2=OFF \
    -DMINIONE_BUILD_MUJOCO=ON -DMINIONE_BUILD_ONNX=ON "${prefix_arg[@]}"
cmake --build "$MINIONE_MUJOCO_BUILD" --target minione_mujoco minione_replay --parallel "$jobs"
