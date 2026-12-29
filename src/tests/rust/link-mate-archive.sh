#!/usr/bin/env bash
# Usage: bash link-mate-archive.sh BUILD OUT with a shared core before #671 (a67236d1c).
set -euo pipefail
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
bash "$(dirname "${BASH_SOURCE[0]}")/link-mate.sh" "$1" "$tmp"
# Keep only imposed motion cases. The first torque distinguishes the historical core.
awk -F, '$1 == 0 { imposed = ($3 == 2) }
    imposed && $1 == 1 && !seen++ && ($65 < -23.825 || $65 > -23.823) { exit 1 }
    imposed' "$tmp/cpp.csv" > "$tmp/imposed.csv"
test "$(wc -l < "$tmp/imposed.csv")" -eq 36
mkdir -p "$2"
cp "$tmp/imposed.csv" "$2/cpp.csv"
