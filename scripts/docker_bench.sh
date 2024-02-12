#!/usr/bin/env bash
# Run a benchmark in the runtime image. Results land in out/bench/<name>/.
#   scripts/docker_bench.sh smoke
#   scripts/docker_bench.sh multi_robot --planners=coop,coord --seeds=3
# Then plot on the host (needs matplotlib):
#   python3 scripts/plot_bench.py out/bench/multi_robot
set -euo pipefail
cd "$(dirname "$0")/.."
name="${1:?usage: docker_bench.sh <benchmark name> [le_bench flags]}"
shift
mkdir -p out
docker compose -f docker/compose.yaml run --rm bench --bench="benchmarks/${name}.textproto" "$@"
