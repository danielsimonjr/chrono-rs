#!/usr/bin/env bash
# Usage: bash core-basis-tools.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv, one row per sample. Column 1 is the kind:
#   0 ComputeKnotUniformMultipleEnds and 1 ComputeKnotUniform: case, order, kstart, kend, knots.
#   2 ChBasisToolsNurbs: case, u, FindSpan - order, then R from BasisEvaluate, R and dR/du from the
#     first-derivative overload, and R, dR/du, d2R/du2 from the second-derivative overload.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/basis.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include "chrono/geometry/ChBasisToolsNurbs.h"

using namespace chrono;

static void row(const ChVectorDynamic<>& v) {
    for (int i = 0; i < v.size(); i++)
        std::cout << ',' << v(i);
}

int main() {
    std::cout << std::setprecision(17);
    struct Range {
        int p, count;
        double a, b;
    };
    // Orders 1 to 3, unit and shifted ranges, and the smallest control count.
    Range ranges[] = {{2, 5, 0, 1}, {3, 7, -2, 5}, {1, 2, 1, 3}, {3, 4, 0.1, 0.7}};
    for (int kind = 0; kind < 2; kind++) {
        for (int c = 0; c < 4; c++) {
            const Range& r = ranges[c];
            ChVectorDynamic<> knots(r.count + r.p + 1);
            knots.setZero();
            if (kind == 0)
                ChBasisToolsBSpline::ComputeKnotUniformMultipleEnds(knots, r.p, r.a, r.b);
            else
                ChBasisToolsBSpline::ComputeKnotUniform(knots, r.p, r.a, r.b);
            std::cout << kind << ',' << c << ',' << r.p << ',' << r.a << ',' << r.b;
            row(knots);
            std::cout << '\n';
        }
    }
    // Rational bases on a quadratic and a cubic with a repeated interior knot,
    // including both extensions and the domain ends.
    ChVectorDynamic<> k0(7), w0(4), k1(10), w1(6);
    k0 << 0, 0, 0, 0.5, 2, 2, 2;
    w0 << 1, 0.5, 2, 1;
    k1 << -2, -2, -2, -2, 1, 1, 4, 4, 4, 4;
    w1 << 1, 2, 0.5, 1, 3, 1;
    struct Curve {
        int p;
        ChVectorDynamic<>* knots;
        ChVectorDynamic<>* weights;
        std::vector<double> us;
    };
    Curve curves[] = {{2, &k0, &w0, {-0.5, 0, 0.25, 0.5, 1, 2, 2.5}}, {3, &k1, &w1, {-3, -2, 0, 1, 2.5, 4, 5}}};
    for (int c = 0; c < 2; c++) {
        const Curve& cv = curves[c];
        int n = cv.p + 1;
        for (double u : cv.us) {
            ChVectorDynamic<> R0(n), R1(n), dR1(n), R2(n), dR2(n), ddR2(n);
            ChBasisToolsNurbs::BasisEvaluate(cv.p, u, *cv.weights, *cv.knots, R0);
            ChBasisToolsNurbs::BasisEvaluateDeriv(cv.p, u, *cv.weights, *cv.knots, R1, dR1);
            ChBasisToolsNurbs::BasisEvaluateDeriv(cv.p, u, *cv.weights, *cv.knots, R2, dR2, ddR2);
            std::cout << 2 << ',' << c << ',' << u << ',' << ChBasisToolsBSpline::FindSpan(cv.p, u, *cv.knots) - cv.p;
            for (auto* v : {&R0, &R1, &dR1, &R2, &dR2, &ddR2})
                row(*v);
            std::cout << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/basis.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/basis"
"$out/basis" > "$out/cpp.csv"
