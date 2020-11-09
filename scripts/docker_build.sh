#!/usr/bin/env bash
# Build the dev and runtime images.
set -euo pipefail
cd "$(dirname "$0")/.."
export USER_UID="$(id -u)" USER_GID="$(id -g)"
docker compose -f docker/compose.yaml build dev demo
