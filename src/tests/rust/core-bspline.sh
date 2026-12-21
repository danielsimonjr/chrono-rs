#!/usr/bin/env bash
# Usage: bash core-bspline.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv has 21 samples per curve, including both polynomial extensions.
# Columns: curve, x, value, d1, d2, d3, control, Greville abscissa.
# The control and abscissa cycle through the control polygon in order.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-bspline.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/functions/ChFunctionBSpline.h"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace chrono;

void sample(int id, const ChFunctionBSpline& spline) {
    auto points = spline.GetControlPoints();
    auto greville = spline.GetControlPointsAbscissae();
    auto knots = spline.GetKnots();
    int p = spline.GetOrder();
    for (int i = 0; i < 21; ++i) {
        double x = knots[p] + (knots[points.size()] - knots[p]) * (i - 2) / 16.;
        int j = i % points.size();
        // A polynomial piece has zero derivatives above its degree.
        // Avoid asking the C++ derivative workspace for unsupported rows.
        std::cout << id;
        for (double v : {x, spline.GetVal(x), spline.GetDer(x), p >= 2 ? spline.GetDer2(x) : 0.,
                         p >= 3 ? spline.GetDer3(x) : 0., points[j], greville[j]}) {
            if (!std::isfinite(v))
                throw std::runtime_error("Non-finite spline sample");
            std::cout << ',' << v;
        }
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    ChVectorDynamic<> linear(5), cubic(7), custom(7), knots(11), quartic(6), open(11);
    linear << 0, 1, -1, 2, -2;
    cubic << .75, -1, .125, 1.5, -.5, 2, -1.5;
    custom << -1, 1.5, 2, -3, 0, 2, .25;
    knots << -2, -2, -2, -2, -.5, .25, .25, 2, 2, 2, 2;
    quartic << -1, 0, 3, 1, -2, .5;
    open << -6, -3, -2, -1, 0, 1, 2, 3, 4, 6, 8;
    sample(0, ChFunctionBSpline(1, linear));
    sample(1, ChFunctionBSpline(3, cubic));
    sample(2, ChFunctionBSpline(3, custom, &knots));
    sample(3, ChFunctionBSpline(4, quartic, &open));

    // A single abscissa and p+1 rows make the entire C++ interpolation
    // matrix initialized. Multi-span constraints can overrun its column offset.
    ChVectorDynamic<> x(4), y(4);
    ChVectorDynamic<int> derivative(4);
    x.setConstant(.5);
    y << .25, 2, -3, 6;
    derivative << 0, 1, 2, 3;
    sample(4, ChFunctionBSpline(3, x, y, derivative));

    // Independent control polygon of x^3 (three consecutive knot products).
    // The Rust and Wasm tests recover it from six interpolation conditions.
    ChVectorDynamic<> polynomial(6), spans(10);
    polynomial << 0, 0, 0, .15625, .625, 1;
    spans << 0, 0, 0, 0, .25, .625, 1, 1, 1, 1;
    sample(5, ChFunctionBSpline(3, polynomial, &spans));

    ChVectorDynamic<> jump(6), halves(9);
    jump << 1, 0, 2, 3, -1, 1;
    halves << 0, 0, 0, .5, .5, .5, 1, 1, 1;
    sample(6, ChFunctionBSpline(2, jump, &halves));
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
