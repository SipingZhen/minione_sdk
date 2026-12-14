#!/usr/bin/env bash
set -euo pipefail

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
if [[ -x "$script_dir/minione_zero" ]]; then
    exec "$script_dir/minione_zero" "$@"
fi
binary="${MINIONE_ZERO_BIN:-$script_dir/../../build/minione-deploy/minione_zero}"
if [[ -z "${MINIONE_ZERO_BIN:-}" && ! -x "$binary" ]]; then
    binary="$script_dir/../../build/minione_sdk/minione_zero"
fi
if [[ ! -x "$binary" ]]; then
    printf 'Build minione_zero or set MINIONE_ZERO_BIN to the executable path.\n' >&2
    exit 1
fi
exec "$binary" "$@"
