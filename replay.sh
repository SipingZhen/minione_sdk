#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/minione_sdk/scripts/environment.sh"
binary="$MINIONE_DEPLOY_BUILD/install/minione_sdk/lib/minione_sdk/minione_replay"
rviz=false
for arg in "$@"; do
    case "$arg" in
        --help|-h) exec python3 "$MINIONE_ROOT/minione_sdk/scripts/replay.py" --help ;;
        --rviz) rviz=true ;;
    esac
done
if [[ "$rviz" = true || -x "$binary" ]]; then
    minione_workspace_env
elif [[ -x "$MINIONE_ROOT/build/minione-gazebo/minione-deploy/minione_replay" ]]; then
    minione_gazebo_env
    binary="$MINIONE_ROOT/build/minione-gazebo/minione-deploy/minione_replay"
else
    source "$MINIONE_ROOT/minione_sdk/mujoco/environment.sh"
    minione_mujoco_env
    binary="$MINIONE_MUJOCO_BUILD/minione-deploy/minione_replay"
fi
[[ -x "$binary" ]] || minione_error "请运行 ./build.sh real 或重新编译对应仿真"
export MINIONE_REPLAY_BINARY="$binary"
exec python3 "$MINIONE_ROOT/minione_sdk/scripts/replay.py" "$@"
