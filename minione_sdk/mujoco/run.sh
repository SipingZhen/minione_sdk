#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/environment.sh"

minione_mujoco_env
binary="$MINIONE_MUJOCO_BUILD/minione-deploy/mujoco/minione_mujoco"
[[ -x "$binary" ]] || minione_error "请先运行 minione_sdk/mujoco/build.sh"
export MINIONE_RECORD_DIR="$MINIONE_ROOT/logs/sim"
exec "$binary" "$@"
