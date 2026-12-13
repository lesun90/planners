#!/usr/bin/env bash
# A shell in the workspace container (the one ./le uses), sources at /workspace.
# Same as ./le shell. Do not start a second dev container next to it: both would
# use the same Bazel cache.
set -euo pipefail
cd "$(dirname "$0")/.."
exec ./le shell "$@"
