#!/usr/bin/env bash
# Usage: bash mbs-yaml-integrators-archive.sh BUILD OUT
# Use a shared Chrono_core from 8865005f2a56, before the PSOR mass factor fix in #580.
# The generator checks that all eight archived HHT failures really occurred.
set -euo pipefail
build=$(realpath "${1:?Provide a shared core built at 8865005f2a56}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
bash "$(dirname "${BASH_SOURCE[0]}")/mbs-yaml-integrators.sh" "$build" "$tmp"
awk -F, '$1 < 2 && $3 < 2' "$tmp/mbs-yaml-integrators.csv" > "$tmp/archive.csv"
awk -F, '$1 == 1 && ($2 == 3 || $2 == 4) && $5 < 0 { n++ } END { exit !(NR == 208 && n == 8) }' "$tmp/archive.csv"
cp "$tmp/archive.csv" "$out/mbs-yaml-integrators-archive.csv"
