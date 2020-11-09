#!/usr/bin/env bash
# Interactive shell in the dev container (sources mounted at /workspace).
set -euo pipefail
cd "$(dirname "$0")/.."
export USER_UID="$(id -u)" USER_GID="$(id -g)"
mkdir -p out
docker compose -f docker/compose.yaml run --rm dev "$@"
