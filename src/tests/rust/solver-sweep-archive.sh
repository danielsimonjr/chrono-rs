#!/usr/bin/env bash
# Usage: bash solver-sweep-archive.sh BUILD OUT [REWRITTEN_DIR]
# First CSV column selects simultaneous Jacobi (0) or sequential PSOR (1).
set -euo pipefail
helper="$(dirname "$0")/solver-archive.sh"
tmp=$(mktemp)
trap 'rm -f "$tmp"' EXIT
SOLVER_ARCHIVE=PJACOBI bash "$helper" "$@"
sed 's/^/0,/' "$2/cpp.csv" > "$tmp"
SOLVER_ARCHIVE=PSOR bash "$helper" "$@"
sed 's/^/1,/' "$2/cpp.csv" >> "$tmp"
cp "$tmp" "$2/cpp.csv"
