#!/usr/bin/env bash
# Usage: bash core-nurbs.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv has 85 headerless rows: case, normalized parameter, position xyz,
# tangent xyz (derivative with respect to knot u), dense chord length.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/nurbs.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>

#include "chrono/geometry/ChLineNurbs.h"

using namespace chrono;

void sample(int id, const ChLineNurbs& curve) {
    // ChLine::Length sums chords. Use a dense independent reference for
    // checking integration of |dP/du|, not exact quadrature equality.
    const double length = curve.Length(16384);
    for (int i = 0; i <= 16; ++i) {
        const double t = i / 16.;
        const auto p = curve.Evaluate(t);
        const auto v = curve.GetTangent(t);
        if (!std::isfinite(p.Length() + v.Length() + length))
            throw std::runtime_error("Non-finite NURBS sample");
        std::cout << id << ',' << t << ',' << p.x() << ',' << p.y() << ',' << p.z()
                  << ',' << v.x() << ',' << v.y() << ',' << v.z() << ',' << length << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    sample(0, ChLineNurbs());

    ChVectorDynamic<> circle(3);
    circle << 1., std::sqrt(.5), 1.;
    sample(1, ChLineNurbs(2, {{1, 0, 0}, {1, 1, 0}, {0, 1, 0}}, nullptr, &circle));

    ChVectorDynamic<> knots(10), weights(6);
    knots << -2., -2., -2., -2., 1., 1., 4., 4., 4., 4.;
    weights << 1., 2., .75, 1.5, .5, 1.;
    sample(2, ChLineNurbs(3, {{0, 0, 0}, {1, 1, 0}, {1, 2, 1}, {2, 1, 3}, {4, 2, -1}, {5, 0, 1}}, &knots, &weights));

    ChVectorDynamic<> corner(5);
    corner << 2., 2., 3., 6., 6.;
    sample(3, ChLineNurbs(1, {{1, 2, 3}, {4, 2, 3}, {4, 6, 3}}, &corner));

    sample(4, ChLineNurbs(3, {{1, 0, 0}, {1, 2, 0}, {0, 3, 4}, {-1, 2, 1}, {-2, 1, 2}}));
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/nurbs.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/nurbs"
"$out/nurbs" > "$out/cpp.csv"
