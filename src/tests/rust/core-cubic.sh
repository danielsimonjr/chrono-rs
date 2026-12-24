#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-cubic.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv: knot count, left/right BC codes, left/right parameters,
# query, value, first derivative, second derivative. Codes 0/1/2 are
# quadratic endpoint interval, given slope and given curvature respectively.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
cat > "$out/cubic.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>
#include "chrono/core/ChCubicSpline.h"

using chrono::ChCubicSpline;

void run(const std::vector<double>& knots, const std::vector<double>& samples) {
    ChCubicSpline spline(knots, samples);
    for (int left = 0; left < 3; ++left) {
        for (int right = 0; right < 3; ++right) {
            const double a = left ? 1.25 : 0.;
            const double b = right ? -2.5 : 0.;
            spline.SetLeftBC(static_cast<ChCubicSpline::BCType>(left), a);
            spline.SetRightBC(static_cast<ChCubicSpline::BCType>(right), b);
            auto emit = [&](double t) {
                double y, yp, ypp;
                spline.Evaluate(t, y, yp, ypp);
                if (!std::isfinite(y) || !std::isfinite(yp) || !std::isfinite(ypp))
                    throw std::runtime_error("Nonfinite spline output");
                std::cout << knots.size() << ',' << left << ',' << right << ',' << a << ',' << b
                          << ',' << t << ',' << y << ',' << yp << ',' << ypp << '\n';
            };
            emit(knots.front());
            for (size_t i = 1; i < knots.size(); ++i) {
                emit(knots[i - 1] + .375 * (knots[i] - knots[i - 1]));
                emit(knots[i]);
            }
        }
    }
}

int main() {
    std::cout << std::setprecision(17);
    run({-1., 2.}, {3., -1.});
    run({-2., -.75, 0., .25, 2.5}, {1., -3., .125, 4., 2.});
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" "$out/cubic.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/cubic"
"$out/cubic" > "$out/cpp.csv"
