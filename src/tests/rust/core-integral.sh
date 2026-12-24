#!/usr/bin/env bash
# Usage: bash core-integral.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv columns are interval, sample count, initial value,
# ramp intercept and slope, query point and ChFunction integral sample.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/integral.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include "chrono/functions/ChFunctionIntegral.h"
#include "chrono/functions/ChFunctionRamp.h"

using namespace chrono;
void sample(double a, double b, int n, double offset, double y, double slope) {
    ChFunctionIntegral integral;
    integral.SetInterval(a, b);
    integral.SetNumSamples(n);
    integral.SetOffsetVal(offset);
    integral.SetIntegrandFunction(std::make_shared<ChFunctionRamp>(y, slope));
    integral.Setup();
    for (int i = -2; i <= 18; ++i) {
        double x = a + i * (b - a) / 16;
        std::cout << a << ',' << b << ',' << n << ',' << offset << ',' << y << ',' << slope << ',' << x
                  << ',' << integral.GetVal(x) << ',' << integral.GetDer(x) << ',' << integral.GetDer2(x)
                  << ',' << integral.GetDer3(x) << '\n';
    }
}
int main() {
    std::cout << std::setprecision(17);
    sample(0, 1, 2, 0, 0, 1);
    sample(-2, 2, 9, 1, -1, 2);
    sample(-0.25, 1.875, 11, -0.125, 0.5, 0.25);
    sample(1, 3, 2000, 3, 2, 0);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/integral.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/integral"
"$out/integral" > "$out/cpp.csv"
