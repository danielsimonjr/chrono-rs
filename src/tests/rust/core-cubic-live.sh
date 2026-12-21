#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-cubic-live.sh BUILD OUT [WASM]
# cpp.csv: knots, phase, side (-1 initial, 0 left, 1 right), BC code,
# BC parameter, query, value, first derivative, second derivative.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
cat > "$out/updates.cpp" <<'CPP'
#include "chrono/core/ChCubicSpline.h"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using Spline = chrono::ChCubicSpline;
void run(const std::vector<double>& t, const std::vector<double>& y) {
    Spline spline(t, y);
    struct Update { int side; Spline::BCType type; double parameter; };
    const Update changes[] = {
        {-1, Spline::DEFAULT_BC, 0.},
        {1, Spline::SECOND_BC, 12.},
        {0, Spline::DEFAULT_BC, 3.75},
        {0, Spline::FIRST_BC, -2.},
        {0, Spline::SECOND_BC, .25},
        {1, Spline::DEFAULT_BC, 5.},
        {1, Spline::FIRST_BC, 1.125},
        {0, Spline::DEFAULT_BC, -1.5},
        {1, Spline::SECOND_BC, 4.},
        {0, Spline::DEFAULT_BC, 0.},
        {1, Spline::DEFAULT_BC, 0.},
    };
    int phase = 0;
    for (auto change : changes) {
        if (change.side == 0) spline.SetLeftBC(change.type, change.parameter);
        if (change.side == 1) spline.SetRightBC(change.type, change.parameter);
        // Include a repeat and non-monotone queries for the processed spline.
        for (double x : {t.back(), t[1], t.front(), -.5, .375, t.back()}) {
            double v, d, dd;
            spline.Evaluate(x, v, d, dd);
            if (!std::isfinite(v) || !std::isfinite(d) || !std::isfinite(dd))
                throw std::runtime_error("Nonfinite spline output");
            std::cout << t.size() << ',' << phase << ',' << change.side << ',' << change.type
                      << ',' << change.parameter << ',' << x << ',' << v << ',' << d << ',' << dd << '\n';
        }
        ++phase;
    }
}

int main() {
    std::cout << std::setprecision(17);
    run({-1., 2.}, {3., -1.});
    run({-2., -.75, 0., .25, 1.375, 2.5}, {1., -3., .125, 4., -1., 2.});
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" "$out/updates.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/updates"
"$out/updates" > "$out/cpp.csv"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/core_cubic_live.mjs" "$3" "$out/cpp.csv"
fi
