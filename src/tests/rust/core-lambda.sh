#!/usr/bin/env bash
# Usage: bash core-lambda.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv columns are case id, x, value and three derivatives.
# Includes a slope discontinuity and steps at large abscissas.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/lambda.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include "chrono/functions/ChFunctionLambda.h"

using namespace chrono;

int main() {
    std::cout << std::setprecision(17);
    ChFunctionLambda cubic([](double x) { return x * (x * x - 3.) + .5; });
    ChFunctionLambda edge([](double x) { return std::abs(x); });
    ChFunctionLambda scaled([](double x) { return (x - 1e10) * .25; });
    const ChFunctionLambda* cases[] = {&cubic, &edge, &scaled};
    for (int i = 0; i < 3; ++i) {
        for (double s : {-1., -.25, -6e-6, -2e-6, 0., .25, .875, 1.}) {
            double x = s + (i == 2 ? 1e10 : 0.);
            const auto& f = *cases[i];
            std::cout << i << ',' << x << ',' << f.GetVal(x) << ',' << f.GetDer(x)
                      << ',' << f.GetDer2(x) << ',' << f.GetDer3(x) << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/lambda.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/lambda"
"$out/lambda" > "$out/cpp.csv"
