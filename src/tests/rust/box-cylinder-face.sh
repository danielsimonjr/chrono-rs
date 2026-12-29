#!/usr/bin/env bash
# Usage: bash box-cylinder-face.sh BUILD OUT [--stock]
# --stock writes the unmodified GJK samples to models-box-cylinder-stock.csv instead.
# Requires a shared Chrono_core with the default single-precision Bullet.
# Output models-box-cylinder-face.csv has 100 rows of 36 numeric columns:
#   0..3  original/perturbed idler (0/1), tilt exponent j (0 for no tilt,
#         otherwise sign(j)*10^(-abs(j)) radians around local cylinder Y),
#         order (0 cylinder first, 1 box first), certified face (0 GJK, 1 face).
#   4..15 cylinder basis in row order, then origin in m. 16..27 likewise for the box.
#   28..29 query distance and independent infinite-plane support distance in m.
#   30..35 cylinder witness xyz in m, world normal on B pointing toward A.
# Run vehicle-cosim-tracked-steps.sh BUILD OUT --box-cylinder for the paired
# original M113 cases with the persisted manifold and the forces of each step.
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono build directory}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
here=$(dirname "$(realpath "$0")")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
tmp=$(mktemp -d "${TMPDIR:-/tmp}/box-cylinder-face.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -I"$root/src/chrono/collision/bullet" \
    "$here/box-cylinder-face.cpp" "$here/box-cylinder-query.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
name=models-box-cylinder-face
if [[ ${3:-} == --stock ]]; then name=models-box-cylinder-stock; fi
"$tmp/probe" "${@:3}" > "$tmp/results.csv"
cp "$tmp/results.csv" "$out/$name.csv"
