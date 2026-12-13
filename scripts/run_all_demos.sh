#!/usr/bin/env bash
# Run every demo config in the runtime image and record out/<name>.rrd.
# Prints one line per demo; does not stop on failures.
set -uo pipefail
cd "$(dirname "$0")/.."
mkdir -p out
skip="${SKIP-coop_bullet}"    # space-separated names to skip; SKIP="" runs all
for cfg in configs/*.conf; do
  name="$(basename "$cfg" .conf)"
  [[ " $skip " == *" $name "* ]] && { echo "SKIP $name"; continue; }
  if docker compose -f docker/compose.yaml run --rm demo --config="$cfg" --viz=save \
       --viz_save="/workspace/out/${name}.rrd" > "out/${name}.log" 2>&1; then
    echo "OK   $name"
  else
    echo "FAIL $name (exit $?, see out/${name}.log)"
  fi
done
