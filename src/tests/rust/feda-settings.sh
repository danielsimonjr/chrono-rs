#!/usr/bin/env bash
# Usage: bash feda-settings.sh BUILD OUT [ARCHIVED_TREE]
# The optional historical checkout only needs src/chrono_models/vehicle/feda.
# Both executables use the same built Chrono_vehicle. -fno-access-control
# permits checking the actual collision method installed in each ChTire.
set -euo pipefail
here=$(dirname "$(realpath "$0")")
build=$(realpath "${1:?Provide a Chrono_vehicle build}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/feda-settings.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

run_feda() {
    local mode="$1" tree="$2"
    "${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control \
        -DCH_API_COMPILE_MODELS -I"$tree/src" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" \
        -I"$build" -isystem "$eigen" "$here/feda-settings.cpp" "$tree"/src/chrono_models/vehicle/feda/*.cpp \
        -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/probe"
    local extra=()
    if [[ $mode == current ]]; then
        extra+=("$out/models-feda-rolling.csv")
    fi
    "$tmp/probe" "$root/data/vehicle" "$mode" "$out/$mode.csv" "${extra[@]}"
    awk -F, '$1 == "tire" && NF == 7 {tires++} $1 == "spring" && NF == 12 {springs++}
        END {exit tires != 96 || springs != 20 || NR != 116}' "$out/$mode.csv"
}
if [[ -n ${3:-} ]]; then
    run_feda archived "$(realpath "$3")"
fi
run_feda current "$root"
awk -F, 'NF != 14 || $1 != NR - 1 {bad=1} END {exit bad || NR != 101}' "$out/models-feda-rolling.csv"
