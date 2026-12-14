#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/minione_sdk/scripts/environment.sh"

if [[ "${1:-}" != "--help" && "${1:-}" != "-h" ]]; then
    minione_gazebo_env
fi
exec python3 "$MINIONE_ROOT/minione_sdk/sim/run_gazebo.py" "$@"
