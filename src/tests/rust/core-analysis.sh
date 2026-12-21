#!/usr/bin/env bash
# Usage: bash core-analysis.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv: xmin,xmax,step,derivative,max,min,mean,squaredMean,integral,
# SampleUpToDerN row count, then one [x,y,y',y'',y'''] group per table row.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/analysis.cpp" <<'CPP'
#include <array>
#include <iomanip>
#include <iostream>
#include "chrono/functions/ChFunctionBase.h"

// Analytic derivatives isolate ChFunction analysis from numerical differentiation.
struct Cubic : chrono::ChFunction {
    Cubic* Clone() const override { return new Cubic(*this); }
    double GetVal(double x) const override { return ((x - 2.) * x + 1.) * x - 4.; }
    double GetDer(double x) const override { return (3. * x - 4.) * x + 1.; }
    double GetDer2(double x) const override { return 6. * x - 4.; }
    double GetDer3(double x) const override { return 6.; }
};

int main() {
    Cubic f;
    std::cout << std::setprecision(17);
    using Interval = std::array<double, 3>;
    for (auto [a, b, h] : {Interval{-1., 1., .25}, Interval{0., 1., .3}, Interval{0., .3, .1},
                           Interval{2., 2., .25}, Interval{2., 3., 2.}, Interval{1., 3., .5}}) {
        auto table = f.SampleUpToDerN(a, b, h, 3);
        for (int d : {0, 1, 2, 3, 4, -1}) {
            std::cout << a << ',' << b << ',' << h << ',' << d << ',' << f.GetMax(a,b,h,d)
                      << ',' << f.GetMin(a,b,h,d) << ',' << f.GetMean(a,b,h,d)
                      << ',' << f.GetSquaredMean(a,b,h,d) << ',' << f.GetIntegral(a,b,h,d)
                      << ',' << table.rows();
            for (int row = 0; row < table.rows(); ++row)
                for (int col = 0; col < table.cols(); ++col)
                    std::cout << ',' << table(row, col);
            std::cout << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/analysis.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/analysis"
"$out/analysis" > "$out/cpp.csv"
