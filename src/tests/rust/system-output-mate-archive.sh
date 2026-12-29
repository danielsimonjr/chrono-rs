#!/usr/bin/env bash
# Usage: bash system-output-mate-archive.sh BUILD OUT with a shared core before #671 (a67236d1c).
set -euo pipefail
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
bash "$(dirname "${BASH_SOURCE[0]}")/system-output-mate.sh" "$1" "$tmp"
# Guard against regenerating the historical torque from a corrected core.
awk -F, 'NR == 4 && ($9 < -20.134 || $9 > -20.133) { exit 1 } NR > 3' "$tmp/cpp.csv" > "$tmp/moving.csv"
test "$(wc -l < "$tmp/moving.csv")" -eq 6
mkdir -p "$2"
cp "$tmp/moving.csv" "$2/cpp.csv"
