#!/usr/bin/env bash
# Usage: bash vehicle-cosim-dbp.sh BUILD OUT [ARCHIVED_TREE]
# Uses only the shared Chrono_core library. The optional checkout supplies
# ChVehicleCosimDBPRig.cpp from 47d2a9b0d1 to reproduce the legacy table.
set -euo pipefail
here=$(dirname "$(realpath "$0")")
root=$(realpath "$here/../../..")
build=$(realpath "${1:?Provide a Chrono_core build}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/vehicle-cosim-dbp.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

flags=(-std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_VEHICLE
       -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen")
# Match Eigen alignment to the core build.
if [[ $(setting CH_USE_SIMD) == ON ]]; then flags+=(-march=native); fi
"${CXX:-$compiler}" "${flags[@]}" -c "$here/vehicle-cosim-dbp.cpp" -o "$tmp/test.o"
run_dbp() {
    local tree="$1" table="$2"
    shift 2
    "${CXX:-$compiler}" "${flags[@]}" "$tree/src/chrono_vehicle/cosim/ChVehicleCosimDBPRig.cpp" "$tmp/test.o" \
        -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/dbp"
    "$tmp/dbp" "$@" > "$out/$table.csv"
}
if [[ -n ${3:-} ]]; then
    run_dbp "$(realpath "$3")" vehicle-cosim-dbp --legacy
fi
run_dbp "$root" vehicle-cosim-dbp-corrected
