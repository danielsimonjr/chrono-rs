#!/usr/bin/env bash
# Usage: bash solver-insertion-archive.sh BUILD OUT
# The shared Chrono_core at e9bc90c44e still omitted 1/c_a for the first Schur product.
set -euo pipefail
build=$(realpath "${1:?Provide the pre-#585 shared core}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
bash "$(dirname "${BASH_SOURCE[0]}")/solver-insertion.sh" "$build" "$tmp"
awk -F, '$1 == 1 && $19 == -0.625 { old=1 } END { exit !(NR == 6 && old) }' "$tmp/cpp.csv"
cp "$tmp/cpp.csv" "$out/solver-insertion-archive.csv"
