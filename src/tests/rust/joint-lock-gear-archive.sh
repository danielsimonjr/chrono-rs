#!/usr/bin/env bash
# Regenerate only scene 10 against the shared core at f12d8290e, before #780.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory at f12d8290e}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
bash "$(dirname "${BASH_SOURCE[0]}")/joint-lock-gear.sh" "$build" "$tmp" --prime
awk -F, '$1 == 10' "$tmp/cpp.csv" > "$tmp/archive.csv"
# The old initial correction is negative. Reject a current-version build.
awk -F, 'NR == 1 && $9 >= 0 { bad = 1 } END { exit !(NR == 80 && !bad) }' "$tmp/archive.csv"
cp "$tmp/archive.csv" "$out/joint-lock-gear-archive.csv"
