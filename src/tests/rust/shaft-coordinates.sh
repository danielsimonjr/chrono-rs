#!/usr/bin/env bash
# Usage: bash shaft-coordinates.sh BUILD OUT
# The counts of a ChShaft in a system. Headerless cpp.csv, one row: GetNumCoordsPosLevel, GetLoadableNumCoordsPosLevel,
# GetLoadableNumCoordsVelLevel, GetNumFieldCoords, GetNumSubBlocks, GetSubBlockSize(0), GetSubBlockSize(3).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/shaft-coordinates.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <iostream>
#include "chrono/physics/ChShaft.h"
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;

int main() {
    ChSystemNSC sys;
    auto shaft = chrono_types::make_shared<ChShaft>();
    sys.AddShaft(shaft);
    std::cout << shaft->GetNumCoordsPosLevel() << ',' << shaft->GetLoadableNumCoordsPosLevel() << ','
              << shaft->GetLoadableNumCoordsVelLevel() << ',' << shaft->GetNumFieldCoords() << ','
              << shaft->GetNumSubBlocks() << ',' << shaft->GetSubBlockSize(0) << ',' << shaft->GetSubBlockSize(3) << '\n';
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
