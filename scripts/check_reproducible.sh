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

run() {
  scripts/docker_demo.sh "${name}" --viz=none --deterministic --max_iterations="${iters}" "$@" 2>/dev/null \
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
