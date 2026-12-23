#!/usr/bin/env bash
# Usage: bash vehicle-cosim-terrain-types.sh BUILD OUT
# BUILD is a shared Chrono build with CH_ENABLE_MODULE_VEHICLE=ON and MPI found,
# so that Chrono_vehicle_cosim exists. Calls the static readers of the real
# ChVehicleCosimTerrainNodeChrono. Output vehicle-cosim-terrain-types.csv, CSV
# without header, 17 significant digits:
#   N,code,name                          GetTypeAsString of each Type code
#   S,name,code                          GetTypeFromString
#   F,source,code,length,width           GetTypeFromSpecfile and GetSizeFromSpecfile;
#     source is a path below data/ or "hex:" and the bytes of the file in hex.
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono build directory with Chrono_vehicle_cosim}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/vehicle-cosim-terrain-types.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

cat >"$tmp/types.cpp" <<'CPP'
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include "chrono_vehicle/cosim/terrain/ChVehicleCosimTerrainNodeChrono.h"
using namespace chrono;
using namespace chrono::vehicle;
using T = ChVehicleCosimTerrainNodeChrono;
int main(int argc, char** argv) {
    for (int code = 0; code <= 5; code++)
        std::printf("N,%d,%s\n", code, T::GetTypeAsString(static_cast<T::Type>(code)).c_str());
    for (const char* name : {"RIGID", "SCM", "GRANULAR_OMP", "GRANULAR_DEM", "GRANULAR_SPH", "UNKNOWN", "rigid",
                             "", "SCM ", "GRANULAR", "Rigid"})
        std::printf("S,%s,%d\n", name, (int)T::GetTypeFromString(name));
    // Arguments: label then path, in pairs.
    for (int i = 1; i + 1 < argc; i += 2) {
        auto type = T::GetTypeFromSpecfile(argv[i + 1]);
        auto size = T::GetSizeFromSpecfile(argv[i + 1]);
        std::printf("F,%s,%d,%.17g,%.17g\n", argv[i], (int)type, size.x(), size.y());
    }
    return 0;
}
CPP

flags=(-std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen"
       -L"$build/lib" -Wl,-rpath,"$build/lib")
mpicxx "${flags[@]}" "$tmp/types.cpp" -lChrono_vehicle_cosim -lChrono_vehicle -lChrono_core -o "$tmp/types"

args=()
for f in "$root"/data/vehicle/cosim/terrain/*.json; do
    args+=("${f#"$root"/}" "$f")
done
# Inline texts: empty object, not JSON, empty, null, no patch size, comments and
# a negative width, a lower-case type, UNKNOWN by name, extra keys, no type.
cases=(
    '{}'
    'not json'
    ''
    'null'
    '{"Type": "SCM"}'
    $'// comment\n{"Type": "GRANULAR_SPH", "Patch dimensions": {"Length": 2.5, "Width": -1}}'
    '{"Type": "rigid", "Patch dimensions": {"Length": 3, "Width": 4}}'
    '{"Type": "UNKNOWN", "Patch dimensions": {"Length": 1e-3, "Width": 7}}'
    '{"Type": "RIGID", "Patch dimensions": {"Length": 0.1, "Width": 0.30000000000000004, "Extra": 1}}'
    '{"Patch dimensions": {"Length": 3, "Width": 4}}'
)
k=0
for c in "${cases[@]}"; do
    printf '%s' "$c" > "$tmp/case$k.json"
    args+=("hex:$(od -An -v -tx1 "$tmp/case$k.json" | tr -d ' \n')" "$tmp/case$k.json")
    k=$((k + 1))
done
# The class reports read errors on stdout: keep the table rows only.
"$tmp/types" "${args[@]}" | grep -E '^[NSF],' > "$out/vehicle-cosim-terrain-types.csv"
