#!/usr/bin/env bash
# Usage: bash core-line-spline.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv, one row per sample. Column 1 is the kind, column 2 the curve:
#   curves 0 ChLineBSpline(), 1 cubic with custom knots, 2 curve 1 after SetClosed(true),
#   3 curve 2 after SetClosed(false), 4 ChLineNurbs(), 5 quadratic NURBS with custom knots
#   and weights, 6 curve 5 after SetClosed(true).
#   0 Evaluate: t, Evaluate xyz, GetTangent xyz (any t, including outside [0,1]).
#   1 Parameter maps: value, ComputeUfromKnotU(value), ComputeKnotUfromU(value).
#   2 Layout: GetOrder(), point count, IsClosed(), GetComplexity(), Length(1),
#     FindNearestLinePoint((0.3,0.6,0.25)) parameter and flag, then the knots.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/spline.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include "chrono/geometry/ChLineBSpline.h"
#include "chrono/geometry/ChLineNurbs.h"

using namespace chrono;

template <class L>
void eval(int id, L& line) {
    for (double t : {-0.25, 0., 0.3, 0.5, 0.75, 1., 1.25}) {
        ChVector3d p = line.Evaluate(t), v = line.GetTangent(t);
        std::cout << 0 << ',' << id << ',' << t << ',' << p.x() << ',' << p.y() << ',' << p.z() << ','
                  << v.x() << ',' << v.y() << ',' << v.z() << '\n';
    }
}
template <class L>
void maps(int id, L& line, std::initializer_list<double> values) {
    for (double x : values)
        std::cout << 1 << ',' << id << ',' << x << ',' << line.ComputeUfromKnotU(x) << ','
                  << line.ComputeKnotUfromU(x) << '\n';
}
template <class L>
void layout(int id, L& line) {
    double u = 0;
    bool ok = line.FindNearestLinePoint({0.3, 0.6, 0.25}, u, 0, 1e-4);
    std::cout << 2 << ',' << id << ',' << line.GetOrder() << ',' << line.Points().size() << ','
              << line.IsClosed() << ',' << line.GetComplexity() << ',' << line.Length(1) << ',' << u << ','
              << ok;
    for (int i = 0; i < line.Knots().size(); i++)
        std::cout << ',' << line.Knots()(i);
    std::cout << '\n';
}
template <class L>
void all(int id, L& line, std::initializer_list<double> values) {
    eval(id, line);
    maps(id, line, values);
    layout(id, line);
}

int main() {
    std::cout << std::setprecision(17);
    ChLineBSpline line0;
    all(0, line0, {-1., 0., 0.5, 1.});
    std::vector<ChVector3d> points = {{0, 0, 0}, {1, 1, 0}, {1, 2, 1}, {2, 1, 3}, {4, 2, -1}, {5, 0, 1}};
    ChVectorDynamic<> knots(10);
    knots << -2, -2, -2, -2, 1, 1, 4, 4, 4, 4;
    ChLineBSpline line1(3, points, &knots);
    all(1, line1, {-2., 0., 1., 4., 5.});
    line1.SetClosed(true);
    all(2, line1, {0., 0.5, 1.});
    line1.SetClosed(false);
    all(3, line1, {0., 0.5, 1.});
    ChLineNurbs nurbs0;
    all(4, nurbs0, {-1., 0., 0.5, 1.});
    std::vector<ChVector3d> arc = {{1, 0, 0}, {1, 1, 0}, {0, 1, 0.5}, {-1, 1, 1}};
    ChVectorDynamic<> nknots(7), weights(4);
    nknots << 0, 0, 0, 0.5, 2, 2, 2;
    weights << 1, 0.5, 2, 1;
    ChLineNurbs nurbs1(2, arc, &nknots, &weights);
    all(5, nurbs1, {0., 0.5, 1., 2., 3.});
    nurbs1.SetClosed(true);
    layout(6, nurbs1);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/spline.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/spline"
"$out/spline" > "$out/cpp.csv"
