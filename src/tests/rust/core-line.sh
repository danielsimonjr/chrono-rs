#!/usr/bin/env bash
# Usage: bash core-line.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv contains curve id, parameter, position, tangent, Length(4),
# projection parameter and convergence for fixed query (0.3,0.6,0.25).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/line.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include "chrono/geometry/ChLineBSpline.h"
#include "chrono/geometry/ChLineNurbs.h"

using namespace chrono;

void sample(int id, const ChLine& curve) {
    double u;
    bool success = curve.FindNearestLinePoint({.3, .6, .25}, u, 0., .0001);
    double length = curve.Length(4);
    for (int i = id == 4 ? 0 : -2; i <= (id == 4 ? 8 : 10); ++i) {
        double t = i / 8.;
        auto p = curve.Evaluate(t);
        auto v = curve.GetTangent(t);
        std::cout << id << ',' << t << ',' << p.x() << ',' << p.y() << ',' << p.z()
                  << ',' << v.x() << ',' << v.y() << ',' << v.z() << ',' << length
                  << ',' << u << ',' << success << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    sample(0, ChLineBSpline());
    std::vector<ChVector3d> points = {{0, 0, 0}, {1, 1, 0}, {1, 2, 1}, {2, 1, 3}, {4, 2, -1}, {5, 0, 1}};
    ChVectorDynamic<> knots(10);
    knots << -2., -2., -2., -2., 1., 1., 4., 4., 4., 4.;
    ChLineBSpline curve(3, points, &knots);
    sample(1, curve);
    curve.SetClosed(true);
    sample(2, curve);
    curve.SetClosed(false);
    sample(3, curve);
    ChVectorDynamic<> weights(3);
    weights << 1., .7071067811865476, 1.;
    sample(4, ChLineNurbs(2, {{1, 0, 0}, {1, 1, 0}, {0, 1, 0}}, nullptr, &weights));
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/line.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/line"
"$out/line" > "$out/cpp.csv"
