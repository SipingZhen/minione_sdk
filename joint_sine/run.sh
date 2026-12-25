#!/usr/bin/env bash
set -euo pipefail

SINE_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
REPO_ROOT=$(cd -- "$SINE_DIR/.." && pwd)
source "$REPO_ROOT/minione_sdk/scripts/environment.sh"

config="$SINE_DIR/config/sine_config.yaml"
robot_config=""
joint=""
freq=""
amp=""
center=""
duration=""
log_csv=""
mode="real"
sim_fast=false
hot_reload=false
force_build=false

while [[ $# -gt 0 ]]; do
    case "$1" in
        -h|--help)
            cat <<'HELP'
用法: ./joint_sine/run.sh [选项]

说明:
  读取 joint_sine/config/sine_config.yaml，给配置中指定的任意一个（或多个）关节
  发送任意频率、任意振幅的正弦波（通过 minione::Robot 500 Hz PD 控制循环下发）。

常用选项:
  --config <YAML>        指定正弦波配置文件（默认: joint_sine/config/sine_config.yaml）
  --robot-config <YAML>  临时覆盖配置文件中的 robot_config（如 minione_third_effort.yaml）
  --joint <关节名>       临时覆盖目标关节名（例如 waist_yaw_joint / l_elbow_pitch_joint）
  --freq <Hz>            临时覆盖正弦波频率 (Hz)
  --amp <幅值>           临时覆盖正弦波振幅（position 模式单位 rad，torque 模式单位 N·m）
  --center <rad|auto>    临时覆盖振荡中心（数值 rad 或 auto）
  --duration <秒>        临时覆盖运行时长（0 表示持续运行直到 Ctrl+C）
  --log-csv <路径>       导出目标与反馈 CSV 日志
  --hot-reload           开启配置文件热更新（修改并保存 YAML 后平滑切换参数）
  --check, --dry-run     离线校验配置与 URDF 限位并打印参数摘要，不打开硬件
  --sim                  使用内置 21 轴 PD 仿真运行（无需硬件，适合上机前验证）
  --sim-fast             与 --sim --duration <秒> 配合，全速离线仿真
  --build                强制重新编译 minione_joint_sine 后再运行
  -h, --help             显示本帮助

示例:
  ./joint_sine/run.sh --check
  ./joint_sine/run.sh --sim --duration 4
  ./joint_sine/run.sh --config joint_sine/config/sine_config.yaml
  ./joint_sine/run.sh --joint l_elbow_pitch_joint --freq 0.8 --amp 0.25
HELP
            exit 0 ;;
        --config) config=${2:?missing --config}; shift 2 ;;
        --robot-config) robot_config=${2:?missing --robot-config}; shift 2 ;;
        --joint) joint=${2:?missing --joint}; shift 2 ;;
        --freq) freq=${2:?missing --freq}; shift 2 ;;
        --amp) amp=${2:?missing --amp}; shift 2 ;;
        --center) center=${2:?missing --center}; shift 2 ;;
        --duration) duration=${2:?missing --duration}; shift 2 ;;
        --log-csv) log_csv=${2:?missing --log-csv}; shift 2 ;;
        --check|--dry-run) mode="dry-run"; shift ;;
        --sim) mode="sim"; shift ;;
        --sim-fast) mode="sim"; sim_fast=true; shift ;;
        --hot-reload) hot_reload=true; shift ;;
        --build) force_build=true; shift ;;
        *) echo "joint_sine: 未知参数 $1（使用 --help 查看用法）" >&2; exit 2 ;;
    esac
done

[[ -f "$config" ]] || { echo "joint_sine: 配置文件不存在: $config" >&2; exit 1; }
config=$(realpath -- "$config")

BIN_ROOT="$REPO_ROOT/build/joint_sine/minione_joint_sine"
BIN_STANDALONE="$REPO_ROOT/build/joint_sine-standalone/minione_joint_sine"
BIN=""

if [[ "$force_build" = false ]]; then
    if [[ -x "$BIN_ROOT" ]]; then
        BIN="$BIN_ROOT"
    elif [[ -x "$BIN_STANDALONE" ]]; then
        BIN="$BIN_STANDALONE"
    fi
fi

if [[ -z "$BIN" ]]; then
    jobs=${MINIONE_BUILD_JOBS:-4}
    echo "joint_sine: 正在编译 minione_joint_sine ..." >&2
    if [[ -f "$REPO_ROOT/build/CMakeCache.txt" ]]; then
        cmake --build "$REPO_ROOT/build" --target minione_joint_sine --parallel "$jobs"
        BIN="$BIN_ROOT"
    else
        cmake -S "$SINE_DIR" -B "$REPO_ROOT/build/joint_sine-standalone" -DCMAKE_BUILD_TYPE=Release
        cmake --build "$REPO_ROOT/build/joint_sine-standalone" --target minione_joint_sine --parallel "$jobs"
        BIN="$BIN_STANDALONE"
    fi
fi

cmd=("$BIN" "--config" "$config")
[[ -n "$robot_config" ]] && cmd+=("--robot-config" "$robot_config")
[[ -n "$joint" ]] && cmd+=("--joint" "$joint")
[[ -n "$freq" ]] && cmd+=("--freq" "$freq")
[[ -n "$amp" ]] && cmd+=("--amp" "$amp")
[[ -n "$center" ]] && cmd+=("--center" "$center")
[[ -n "$duration" ]] && cmd+=("--duration" "$duration")
[[ -n "$log_csv" ]] && cmd+=("--log-csv" "$log_csv")
[[ "$hot_reload" = true ]] && cmd+=("--hot-reload")

if [[ "$mode" = "dry-run" ]]; then
    cmd+=("--dry-run")
    exec "${cmd[@]}"
elif [[ "$mode" = "sim" ]]; then
    if [[ "$sim_fast" = true ]]; then
        cmd+=("--sim-fast")
    else
        cmd+=("--sim")
    fi
    exec "${cmd[@]}"
else
    lock_file="${MINIONE_HARDWARE_LOCK:-$MINIONE_DEPLOY_BUILD/hardware.lock}"
    mkdir -p "$(dirname -- "$lock_file")"
    exec 9>>"$lock_file"
    if ! flock -n 9; then
        printf 'joint_sine: 硬件串口锁 (%s) 已被其他实机程序占用，请先停止正在运行的控制程序。\n' "$lock_file" >&2
        exit 1
    fi
    export MINIONE_LOCK_HELD=1
    exec "${cmd[@]}"
fi
