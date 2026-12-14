#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/../scripts/environment.sh"
minione_workspace_env
export MINIONE_DEPLOY_BUILD
exec python3 "$MINIONE_ROOT/minione_sdk/tests/deployment.py"
