#!/usr/bin/env bash
# Usage: bash nurbs-split.sh BUILD OUT (shared Chrono_core)
# Sample the original, untrimmed curve. Each headerless row is
# case, piece, range start and end, local t, source t, position xyz, dP/du xyz.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/nurbs-split.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>

#include "chrono/geometry/ChLineNurbs.h"

using namespace chrono;

void sample(int id, const ChLineNurbs& line) {
    // Split at a repeated knot and within the second span, then trim.
    constexpr double ranges[][2] = {{0.,.25},{.25,1.},{0.,.625},{.625,1.},
                                     {.125,.875},{.25,.625},{.125,.25}};
    int piece = 0;
    for (const auto& range : ranges) {
        for (int j = 0; j <= 8; ++j) {
            double t = j / 8.;
            double source = range[0] + t * (range[1] - range[0]);
            // Chrono chooses the right span at an interior knot. A piece
            // ending at the join must instead sample its left-hand limit.
            if (j == 8 && source == .25)
                source = std::nextafter(source, 0.);
            auto p = line.Evaluate(source);
            auto v = line.GetTangent(source);
            if (!std::isfinite(p.Length() + v.Length()))
                throw std::runtime_error("Non-finite reference sample");
            std::cout << id << ',' << piece << ',' << range[0] << ',' << range[1]
                      << ',' << t << ',' << source << ',' << p.x() << ',' << p.y() << ',' << p.z()
                      << ',' << v.x() << ',' << v.y() << ',' << v.z() << '\n';
        }
        ++piece;
    }
}

int main() {
    std::cout << std::setprecision(17);
    // Two exact quarter circles with unequal knot widths and different
    // tangent magnitudes at the join, despite their common tangent line.
    ChVectorDynamic<> arc(8), circle(5);
    arc << -2.,-2.,-2.,0.,0.,6.,6.,6.;
    circle << 1.,std::sqrt(.5),1.,std::sqrt(.5),1.;
    sample(0, ChLineNurbs(2, {{1,0,0},{1,1,0},{0,1,0},{-1,1,0},{-1,0,0}}, &arc, &circle));

    ChVectorDynamic<> cubic(10), weights(6);
    cubic << -2.,-2.,-2.,-2.,0.,0.,6.,6.,6.,6.;
    weights << 1.,2.,.75,1.5,.5,1.;
    sample(1, ChLineNurbs(3, {{0,0,0},{1,1,0},{1,2,1},{2,1,3},{4,2,-1},{5,0,1}}, &cubic, &weights));

    ChVectorDynamic<> jump(6);
    jump << -2.,-2.,0.,0.,6.,6.;
    sample(2, ChLineNurbs(1, {{0,0,0},{2,0,0},{3,1,1},{3,4,1}}, &jump));
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/nurbs-split.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/nurbs-split"
"$out/nurbs-split" > "$out/cpp.csv"
