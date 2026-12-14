#!/usr/bin/env bash

source "$(dirname -- "${BASH_SOURCE[0]}")/../scripts/environment.sh"
MINIONE_MUJOCO_BUILD="$MINIONE_ROOT/build/minione-mujoco"

minione_mujoco_env() {
    local prefix=${MINIONE_MUJOCO_ENV:-$MINIONE_ROOT/build/minione-mujoco-env}
    if [[ -d "$prefix/conda-meta" ]]; then
        minione_activate "$prefix"
    elif [[ -n "${MINIONE_MUJOCO_ENV:-}" ]]; then
        minione_error "MuJoCo Conda 环境不存在 $prefix"
    fi
}
