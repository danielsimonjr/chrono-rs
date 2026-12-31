#!/usr/bin/env bash
# Regenerate the nine affected reaction records with the historical core at e97a5df48.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build at e97a5df48}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
bash "$(dirname "${BASH_SOURCE[0]}")/link-lock.sh" "$build" "$tmp"
# Check the historical E0 offset and empty FREE Jacobian. Reject a later build.
awk -F, '
    $1 == 3 && ($2 == 16 || $2 == 17 || ($2 >= 23 && $2 <= 29)) {
        if ($2 == 28 && ($3 < -1.551 || $3 > -1.549)) bad = 1
        if ($2 == 29) for (i = 9; i <= 20; i++) if ($i != 0) bad = 1
        print
        n++
    }
    END {exit !(n == 9 && !bad)}
' "$tmp/cpp.csv" > "$tmp/archive.csv"
cp "$tmp/archive.csv" "$out/link-lock-archive.csv"
