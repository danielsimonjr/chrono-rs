#!/usr/bin/env bash
# Usage: bash core-profile.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv: kind, five arguments, x, value, d1, d2, d3.
# Kind 0: displacement, end of acceleration, start of braking, duration, zero.
# Kind 1: width, initial and final values, initial and final slopes.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/profile.cpp" <<'CPP'
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/functions/ChFunctionConstAcc.h"
#include "chrono/functions/ChFunctionFillet3.h"
// Chrono_core already registers the type. Keep only one registration.
#undef CH_FACTORY_REGISTER
#define CH_FACTORY_REGISTER(classname)
#include "chrono/functions/ChFunctionFillet3.cpp"

using namespace chrono;
using Parameters = std::array<double, 5>;

void sample(int kind, const Parameters& args, const ChFunction& profile, double x) {
    std::cout << kind;
    for (double v : args)
        std::cout << ',' << v;
    std::cout << ',' << x;
    for (double v : {profile.GetVal(x), profile.GetDer(x), profile.GetDer2(x), profile.GetDer3(x)}) {
        if (!std::isfinite(v))
            throw std::runtime_error("Nonfinite reference");
        std::cout << ',' << v;
    }
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    for (Parameters p : {Parameters{1., .5, .5, 1., 0.}, Parameters{-3., .125, .75, 2., 0.},
                         Parameters{2., .3, .6, 1.5, 0.}, Parameters{1., .25, 1., 2., 0.}}) {
        ChFunctionConstAcc profile(p[0], p[1], p[2], p[3]);
        double a = p[1] * p[3], b = p[2] * p[3];
        for (double x : {-1., 0., a/2, a, (a+b)/2, b, (b+p[3])/2, p[3], p[3]+1.})
            sample(0, p, profile, x);
    }
    for (Parameters p : {Parameters{1., 0., 1., 0., 0.}, Parameters{2., -1., .75, .25, -.5},
                         Parameters{.75, 3., -2., -1., 2.}}) {
        ChFunctionFillet3 profile;
        profile.SetWidth(p[0]);
        profile.SetStartVal(p[1]);
        profile.SetEndVal(p[2]);
        profile.SetStartDer(p[3]);
        profile.SetEndDer(p[4]);
        profile.Setup();
        for (double f : {-.25, 0., .001, .25, .5, .999, 1., 1.25})
            sample(1, p, profile, f * p[0]);
    }
}
CPP
# ChFunctionFillet3::Setup sets only the nonzero matrix entries. Compile
# that original translation unit with zero initialization so that unrelated
# previous allocations cannot change the interpolation equations.
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -DEIGEN_INITIALIZE_MATRICES_BY_ZERO -I"$root/src" -I"$build" -isystem "$eigen" "$out/profile.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/profile"
"$out/profile" > "$out/cpp.csv"
