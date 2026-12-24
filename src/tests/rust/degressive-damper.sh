#!/usr/bin/env bash
# Usage: bash degressive-damper.sh BUILD OUT
# utils::DegressiveDamperForce built by each of its four constructors: 0 (c), 1 (c compression, c expansion),
# 2 (c, degressivity compression, degressivity expansion) and 3 (c compression, degressivity compression, c expansion,
# degressivity expansion), with the shock of MAN_5t_Solid3LinkAxle among the full sets.
# Output OUT/degressive-damper.csv: constructor, coefficients of compression and expansion [N.s/m], degressivities of
# compression and expansion [s/m], extension speed [m/s], force [N].
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/degressive-damper.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <vector>
#include "chrono/utils/ChForceFunctors.h"

using namespace chrono;

int main(int, char** argv) {
    std::ofstream csv(argv[1]);
    csv << std::setprecision(17);
    using Force = utils::DegressiveDamperForce;
    const std::vector<std::pair<int, Force>> cases = {
        {0, Force(1500)},          {1, Force(1500, 4200)},           {2, Force(12000, 3, 1)},
        {3, Force(12000, 3, 26000, 1)}, {3, Force(800, 0, 0, 2.5)}, {3, Force(29336.1, 3, 29336.1 * 1.7, 0.6)},
    };
    ChLinkTSDA link;
    for (auto [id, f] : cases)
        for (double v : {-15.0, -2.0, -1.0, -0.31, -1e-3, 0.0, 1e-3, 0.31, 1.0, 2.0, 15.0})
            csv << id << ',' << f.m_c_compression << ',' << f.m_c_expansion << ',' << f.m_degr_compression << ','
                << f.m_degr_expansion << ',' << v << ',' << f.evaluate(0, 0, 1, v, link) + 0.0 << '\n';
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control -I"$root/src" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out/degressive-damper.csv"
