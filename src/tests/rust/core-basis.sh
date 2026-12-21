#!/usr/bin/env bash
# Usage: bash core-basis.sh BUILD OUT (configured Chrono build with Eigen)
# OUT/cpp.csv contains degree, control count, u, first control index,
# count+degree+1 knots, and a square row-major table of local derivatives.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/basis.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/geometry/ChBasisToolsBSpline.h"

using namespace chrono;

void sample(int degree, const ChVectorDynamic<>& knots, const std::vector<double>& parameters) {
    int count = knots.size() - degree - 1;
    ChVectorDynamic<> weights(degree + 1);
    // The C++ routine is only defined through derivative order degree.
    ChMatrixDynamic<> rows(degree + 1, degree + 1);
    for (double u : parameters) {
        int span = ChBasisToolsBSpline::FindSpan(degree, u, knots);
        ChBasisToolsBSpline::BasisEvaluate(degree, span, u, knots, weights);
        ChBasisToolsBSpline::BasisEvaluateDeriv(degree, span, u, knots, rows);
        if (!rows.allFinite() || rows.row(0).transpose() != weights)
            throw std::runtime_error("Inconsistent C++ basis");
        std::cout << degree << ',' << count << ',' << u << ',' << span - degree;
        for (int i = 0; i < knots.size(); ++i)
            std::cout << ',' << knots(i);
        for (int k = 0; k <= degree; ++k)
            for (int j = 0; j <= degree; ++j)
                std::cout << ',' << rows(k, j);
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int degree = 1; degree <= 3; ++degree) {
        ChVectorDynamic<> knots(6 + degree + 1);
        ChBasisToolsBSpline::ComputeKnotUniformMultipleEnds(knots, degree);
        sample(degree, knots, {-.125, 0., .2, .5, .875, 1., 1.125});
    }
    ChVectorDynamic<> quadratic(9), cubic(12);
    quadratic << 0., 0., 0., .5, .5, .5, 1., 1., 1.;
    cubic << -2., -2., -2., -2., 0., 0., 1., 1., 3., 3., 3., 3.;
    sample(2, quadratic, {.375, .5, .625});
    sample(3, cubic, {-2., -.125, 0., .125, 1., 2.5, 3.});
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/basis.cpp" -o "$out/basis"
"$out/basis" > "$out/cpp.csv"
