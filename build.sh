#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/minione_sdk/scripts/environment.sh"

mode=${1:-all}
case "$mode" in
    -h|--help) printf '用法: %s [all|core|sim|real]\n' "$0"; exit 0 ;;
    all|core|sim|real) ;;
    *) minione_error "编译目标应为 all、core、sim 或 real" ;;
esac
[[ $# -le 1 ]] || minione_error "只接受一个编译目标"
jobs=${MINIONE_BUILD_JOBS:-4}
[[ "$jobs" =~ ^[1-9][0-9]*$ ]] || minione_error "MINIONE_BUILD_JOBS 必须是正整数"

build_core() {
    cmake -S "$MINIONE_ROOT" -B "$MINIONE_ROOT/build" -DCMAKE_BUILD_TYPE=Release \
        -DMINIONE_BUILD_ROS2=OFF -DMINIONE_BUILD_GAZEBO=OFF -DMINIONE_BUILD_ONNX=OFF -DHIGHTORQUE_BUILD_DEMO=ON
    cmake --build "$MINIONE_ROOT/build" --parallel "$jobs"
}

build_simulation() (
    minione_gazebo_env
    set_cpp_prefix
    cmake -S "$MINIONE_ROOT" -B "$MINIONE_ROOT/build/minione-gazebo" -G Ninja \
        -DCMAKE_BUILD_TYPE=Release -DMINIONE_BUILD_ROS2=OFF -DHIGHTORQUE_BUILD_DEMO=OFF \
        -DMINIONE_BUILD_GAZEBO=ON -DMINIONE_BUILD_ONNX=ON "${prefix_arg[@]}"
    cmake --build "$MINIONE_ROOT/build/minione-gazebo" --parallel "$jobs"
)

build_robot() (
    minione_ros_env
    set_cpp_prefix
    command -v colcon >/dev/null || minione_error "请在 ROS 2 环境安装 colcon"
    export CMAKE_BUILD_PARALLEL_LEVEL=$jobs
    colcon --log-base "$MINIONE_DEPLOY_BUILD/log" build --base-paths "$MINIONE_ROOT/minione_sdk" \
        --build-base "$MINIONE_DEPLOY_BUILD/build" --install-base "$MINIONE_DEPLOY_BUILD/install" \
        --packages-select minione_sdk --cmake-args -DCMAKE_BUILD_TYPE=Release \
        -DMINIONE_BUILD_ROS2=ON -DHIGHTORQUE_BUILD_DEMO=OFF \
        -DMINIONE_BUILD_GAZEBO=OFF -DMINIONE_BUILD_ONNX=ON \
        "-DMINIONE_ONNXRUNTIME_ROOT=${MINIONE_ONNXRUNTIME_ROOT:-}" "${prefix_arg[@]}"
)

set_cpp_prefix() {
    local prefix=${MINIONE_CMAKE_PREFIX_PATH:-${CONDA_PREFIX:-}}
    prefix_arg=()
    if [[ -n "$prefix" ]]; then
        prefix_arg=(-DCMAKE_PREFIX_PATH="$prefix")
    fi
}
case "$mode" in
    all) build_core; build_simulation; build_robot ;;
    core) build_core ;;
    sim) build_simulation ;;
    real) build_robot ;;
esac
