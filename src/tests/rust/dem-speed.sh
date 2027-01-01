#!/usr/bin/env bash
# Usage: dem-speed.sh BUILD OUT [--cuda]. The extracted query needs no shared library.
set -euo pipefail
out=${2:?Provide an output directory}
mkdir -p "$out"
unset DEM_SPEED_CONTROL
bash "$(dirname "$0")/dem-speed-check.sh" "${@:3}" | tee "$out/dem-speed.log"
sed -n 's/^speed,//p' "$out/dem-speed.log" > "$out/dem-speed.csv"
test "$(wc -l < "$out/dem-speed.csv")" = 2
