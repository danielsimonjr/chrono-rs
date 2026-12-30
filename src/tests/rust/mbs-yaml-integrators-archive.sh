#!/usr/bin/env bash
# Usage: bash mbs-yaml-integrators-archive.sh BUILD OUT [--euler-force]
# For --euler-force, use 2856d9b86 before #800.
# Otherwise use a shared Chrono_core from 8865005f2a56, before the PSOR mass factor fix in #580.
# The generator checks that all eight archived HHT failures really occurred.
set -euo pipefail
build=$(realpath "${1:?Provide the archived shared core build}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
bash "$(dirname "${BASH_SOURCE[0]}")/mbs-yaml-integrators.sh" "$build" "$tmp" --archive
if [[ ${3:-} == --euler-force ]]; then
    # Only warm PSOR in implicit Euler reused the force correction as a seed.
    awk -F, '($1 == 2 || $1 == 3) && $2 == 1' "$tmp/mbs-yaml-integrators.csv" > "$tmp/euler.csv"
    awk -F, 'NF != 48 || /nan|inf/ { exit 1 } $5 == -2 { n++ } END { if (NR != 721 || n != 101) exit 1 }' "$tmp/euler.csv"
    awk -F, '($1 == 2 || $1 == 3) && $2 == 1' "$tmp/mbs-yaml-joint-wrenches.csv" > "$tmp/wrenches.csv"
    awk -F, 'NF != 17 || /nan|inf/ { exit 1 } END { if (NR != 24) exit 1 }' "$tmp/wrenches.csv"
    cp "$tmp/euler.csv" "$out/mbs-yaml-euler-force-archive.csv"
    cp "$tmp/wrenches.csv" "$out/mbs-yaml-euler-force-wrenches-archive.csv"
    exit 0
fi
awk -F, '$1 < 2 && $3 < 2' "$tmp/mbs-yaml-integrators.csv" > "$tmp/archive.csv"
awk -F, '$1 == 1 && ($2 == 3 || $2 == 4) && $5 < 0 { n++ } END { exit !(NR == 208 && n == 8) }' "$tmp/archive.csv"
cp "$tmp/archive.csv" "$out/mbs-yaml-integrators-archive.csv"
