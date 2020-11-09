#!/usr/bin/env bash
# Run one demo in the runtime image.
#   scripts/docker_demo.sh rrt                      # stream to the Rerun viewer on the host
#   scripts/docker_demo.sh coop --viz=save          # record out/coop.rrd instead
#   scripts/docker_demo.sh coop --planner=coord --seed=3
set -euo pipefail
cd "$(dirname "$0")/.."
name="${1:?usage: docker_demo.sh <config name> [le_demo flags]}"
shift
mkdir -p out
viz="--viz=connect"
for a in "$@"; do [[ "$a" == --viz=* ]] && viz=""; done
docker compose -f docker/compose.yaml run --rm demo \
  --config="configs/${name}.textproto" --viz_save="/workspace/out/${name}.rrd" ${viz} "$@"
