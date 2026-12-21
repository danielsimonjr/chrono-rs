#!/usr/bin/env bash
# Usage: bash core-stream.sh BUILD OUT against shared Chrono_core.
# Precision and seven input components in cpp.csv, six lines per row in cpp.txt.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/stream.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include "chrono/core/ChFrame.h"
#include "chrono/core/ChVector2.h"

using namespace chrono;

int main(int argc, char** argv) {
    if (argc != 2) return 1;
    std::ofstream out(argv[1]);
    out.exceptions(std::ios::failbit | std::ios::badbit);
    std::cout << std::setprecision(17);
    using Limit = std::numeric_limits<double>;
    const ChVector3d inputs[] = {
        {0., -0., -12.250},
        {999999.5, 1.25, 1e-5},
        {.00009999999998, -0.00001, 1e-4},
        {1.234567891234567, -1.25e+45, 1e+4},
        {1e+16, -1e+17, -999.5},
        {Limit::max(), -Limit::min(), Limit::denorm_min()},
    };
    for (int precision : {1, 3, 6, 8, 17}) {
        out << std::setprecision(precision);
        for (const auto& v : inputs) {
            ChQuaterniond q(.5, -.5, .5, -.5);
            ChQuaterniond raw(v.x(), v.y(), v.z(), -0.);
            std::cout << precision << ',' << v.x() << ',' << v.y() << ',' << v.z()
                      << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << '\n';
            out << ChVector2d(v.x(), v.y()) << '\n' << v << '\n' << raw << '\n'
                << ChCoordsys<>(v,raw) << '\n' << ChFrame<>(v,q) << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/stream.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/stream"
"$out/stream" "$out/cpp.txt" > "$out/cpp.csv"
