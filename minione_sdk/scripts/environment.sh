#!/usr/bin/env bash

MINIONE_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
MINIONE_DEPLOY_BUILD="$MINIONE_ROOT/build/deployment"

minione_error() {
    printf 'minione: %s\n' "$*" >&2
    exit 1
}

minione_activate() {
    local prefix=$1
    local conda_script=${MINIONE_CONDA_SH:-}
    if [[ -z "$conda_script" ]]; then
        if command -v conda >/dev/null; then
            conda_script="$(conda info --base)/etc/profile.d/conda.sh"
        else
            conda_script="$HOME/miniconda3/etc/profile.d/conda.sh"
        fi
    fi
    [[ -f "$conda_script" ]] || minione_error "找不到 Conda。请设置 MINIONE_CONDA_SH 或在已安装依赖的环境运行"
    set +u
    source "$conda_script"
    conda activate "$prefix"
    set -u
}

minione_gazebo_env() {
    local prefix=${MINIONE_GAZEBO_ENV:-$MINIONE_ROOT/build/minione-gazebo-env}
    if [[ -d "$prefix/conda-meta" ]]; then
        minione_activate "$prefix"
    elif [[ -n "${MINIONE_GAZEBO_ENV:-}" ]]; then
        minione_error "Gazebo Conda 环境不存在 $prefix"
    fi
    command -v gz >/dev/null || minione_error "请先按 minione_sdk/sim/README.md 准备 Gazebo Harmonic 环境"
}

minione_ros_env() {
    local prefix=${MINIONE_ROS_ENV:-$MINIONE_ROOT/build/minione-deploy-env}
    local system_setup="/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
    if [[ -d "$prefix/conda-meta" ]]; then
        minione_activate "$prefix"
    elif [[ -n "${MINIONE_ROS_ENV:-}" ]]; then
        minione_error "ROS 2 Conda 环境不存在 $prefix"
    elif ! command -v ros2 >/dev/null && [[ -f "$system_setup" ]]; then
        set +u
        source "$system_setup"
        set -u
    fi
    command -v ros2 >/dev/null || minione_error "请先按 README.md 准备 ROS 2 部署环境"
}

minione_workspace_env() {
    local setup="$MINIONE_DEPLOY_BUILD/install/setup.bash"
    [[ -f "$setup" ]] || minione_error "请先运行 ./build.sh real"
    minione_ros_env
    set +u
    source "$setup"
    set -u
}
