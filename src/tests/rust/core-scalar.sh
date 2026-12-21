#!/usr/bin/env bash
# Usage: bash core-scalar.sh BUILD OUT (shared Chrono_core)
# cpp.csv columns: case, x, value, first, second, third derivative.
# Cases 3 and 4 include the actual inherited finite-difference GetDer3.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-scalar.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/functions/ChFunctionPoly.h"
#include "chrono/functions/ChFunctionPoly23.h"
#include "chrono/functions/ChFunctionPoly345.h"
#include "chrono/functions/ChFunctionCycloidal.h"
#include "chrono/functions/ChFunctionSineStep.h"
#include "chrono/functions/ChFunctionInterp.h"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace chrono;

void sample(int id, const ChFunction& f, double x) {
    std::cout << id;
    for (double a : {x, f.GetVal(x), f.GetDer(x), f.GetDer2(x), f.GetDer3(x)}) {
        if (!std::isfinite(a))
            throw std::runtime_error("Non-finite C++ motion law");
        std::cout << ',' << a;
    }
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    ChFunctionConst constant(-3.25);
    ChFunctionRamp ramp(1.125, -2.25);
    ChFunctionSine sine(-1.5, 1.75, .375, -.25);
    ChFunctionPoly poly, cancellation;
    poly.SetCoefficients({2., -3., 1.5, .2, 0., -.0625, .03125});
    // 2e12 + 6x rounds to the same double at x=0 and both forward
    // stencil points. Chrono reports zero jerk while the exact value is 6.
    cancellation.SetCoefficients({0., 0., 1e12, 1.});
    for (double x : {-2., -.75, -.125, 0., .25, .875, 1.125, 2.5}) {
        sample(0, constant, x);
        sample(1, ramp, x);
        sample(2, sine, x);
        sample(3, poly, x);
        sample(4, cancellation, x);
    }

    ChFunctionPoly23 cubic(-1.75, -.5, 1.25);
    ChFunctionPoly345 quintic(2.75, 1.75);
    ChFunctionCycloidal cycloidal(-1.25, 1.75);
    ChFunctionSineStep transition({-.5, 2.25}, {1.25, -.875});
    for (double x : {-.5, -1e-8, 0., 1e-8, .125, .5, .875, 1.5, 1.75-1e-8, 1.75, 1.75+1e-8, 2.25}) {
        sample(5, cubic, x-.5);
        sample(6, quintic, x);
        sample(7, cycloidal, x);
        sample(8, transition, x-.5);
    }

    ChFunctionInterp table, empty, singleton, large;
    table.AddPoint(.5, -3.);
    table.AddPoint(-1.5, 1.);
    table.AddPoint(2., 1.5);
    table.AddPoint(-.25, 2.5);
    for (bool extrapolate : {false, true}) {
        table.SetExtrapolate(extrapolate);
        int id = extrapolate ? 10 : 9;
        for (double x : {-3., -1., 0., 1., 4.})
            sample(id, table, x);
        // Derivatives of the slope use nested forward differences whose
        // stencil crosses each break at several of these offsets.
        for (double knot : {-1.5, -.25, .5, 2.})
            for (double dx : {-13e-6, -7e-6, -3e-6, 0., 3e-6})
                sample(id, table, knot + dx);
    }
    singleton.AddPoint(.25, -3.75);
    singleton.SetExtrapolate(true);
    for (double x : {-10., .25, 10.}) {
        sample(11, empty, x);
        sample(12, singleton, x);
    }
    large.AddPoint(1e11-1, 0.);
    large.AddPoint(1e11, 3.);
    large.AddPoint(1e11+1, 1.);
    for (double x : {-.35, -.15, -.05, 0., .125})
        sample(13, large, 1e11+x);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
