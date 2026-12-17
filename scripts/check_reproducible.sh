#!/usr/bin/env bash
# Run one demo twice with the same seed and an iteration limit (no time limit)
# and check that both runs produced the identical result (same fingerprint).
#   scripts/check_reproducible.sh rrt                 # 2000 iterations, seed 1
#   scripts/check_reproducible.sh coop 300 --seed=7   # extra flags go to le_demo
set -uo pipefail
cd "$(dirname "$0")/.."
name="${1:?usage: check_reproducible.sh <config name> [max_iterations] [le_demo flags]}"
iters="${2:-2000}"
shift $(( $# >= 2 ? 2 : 1 ))

# le_demo of this checkout, built and run in the workspace container (./le).
./le build //apps/le_demo >/dev/null 2>&1 || { echo "error: the build failed (./le build //apps/le_demo)" >&2; exit 1; }
run() {
  ./le shell -c 'exec bazel-bin/apps/le_demo/le_demo "$@"' le_demo --config="configs/${name}.conf" \
    --viz=none --deterministic --max_iterations="${iters}" "$@" 2>/dev/null \
    | awk '/^fingerprint:/ { print $2 }'
}

a="$(run "$@")"
b="$(run "$@")"
if [[ -z "${a}" ]]; then
  echo "error: no fingerprint in the output of ${name} (did the run fail?)" >&2
  exit 1
fi
if [[ "${a}" == "${b}" ]]; then
  echo "reproducible: ${name} fingerprint ${a}"
else
  echo "NOT reproducible: ${name} fingerprints ${a} vs ${b}" >&2
  exit 1
fi
