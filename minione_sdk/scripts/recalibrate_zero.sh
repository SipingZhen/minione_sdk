#!/usr/bin/env bash
set -euo pipefail

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
if [[ -x "$script_dir/minione_zero" ]]; then
    binary="$script_dir/minione_zero"
    default_lock="$script_dir/../../../../hardware.lock"
else
    binary="${MINIONE_ZERO_BIN:-$script_dir/../../build/minione-deploy/minione_zero}"
    if [[ -z "${MINIONE_ZERO_BIN:-}" && ! -x "$binary" ]]; then
        binary="$script_dir/../../build/deployment/install/minione_sdk/lib/minione_sdk/minione_zero"
    fi
    if [[ -z "${MINIONE_ZERO_BIN:-}" && ! -x "$binary" ]]; then
        binary="$script_dir/../../build/minione_sdk/minione_zero"
    fi
    default_lock="$script_dir/../../build/deployment/hardware.lock"
fi
if [[ ! -x "$binary" ]]; then
    printf 'Build minione_zero or set MINIONE_ZERO_BIN to the executable path.\n' >&2
    exit 1
fi
lock_file="${MINIONE_HARDWARE_LOCK:-$default_lock}"
mkdir -p "$(dirname -- "$lock_file")"
exec 9>>"$lock_file"
if ! flock -n 9; then
    printf 'recalibrate_zero: 硬件串口锁 (%s) 已被其他实机程序占用，请先停止正在运行的控制程序。\n' "$lock_file" >&2
    exit 1
fi
export MINIONE_LOCK_HELD=1
exec "$binary" "$@"
