#!/usr/bin/env bash
# Usage: bash curve-distance.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv: first curve, second curve, sample count, mean, maximum.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/curve-distance.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/distance.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include "chrono/geometry/ChLineBSpline.h"
#include "chrono/geometry/ChLineNurbs.h"
#include "chrono/geometry/ChLinePath.h"
#include "chrono/geometry/ChLineSegment.h"

using namespace chrono;

void emit(int a, int b, const ChLine& first, const ChLine& second) {
    for (int samples : {1, 6, 8, 10, 19, 32}) {
        const double mean = first.CurveCurveDist(&second, samples);
        const double maximum = first.CurveCurveDistMax(&second, samples);
        if (!std::isfinite(mean) || !std::isfinite(maximum))
            throw std::runtime_error("Nonfinite curve distance");
        std::cout << a << ',' << b << ',' << samples << ',' << mean << ',' << maximum << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    ChLinePath base, shifted, bent;
    base.AddSubLine(std::make_shared<ChLineSegment>(VNULL, VECT_X));
    shifted.AddSubLine(std::make_shared<ChLineSegment>(VECT_Y, ChVector3d(1,1,0)));
    bent.AddSubLine(std::make_shared<ChLineSegment>(VNULL, ChVector3d(.375,.125,.25)), .25);
    bent.AddSubLine(std::make_shared<ChLineSegment>(ChVector3d(.375,.125,.25), VECT_X), .75);
    ChLineBSpline spline(2, {{-.125,0,.25}, {.625,-.25,.375}, {1,.125,0}, {1.25,.375,.5}});
    ChVectorDynamic<> weights(3);
    weights << 1., std::sqrt(.5), 1.;
    ChLineNurbs arc(2, {{1,0,0}, {1,1,0}, {0,1,0}}, nullptr, &weights);
    emit(0, 1, base, shifted);
    emit(0, 2, base, bent);
    emit(2, 3, bent, spline);
    emit(3, 4, spline, arc);
    emit(4, 2, arc, bent);
    emit(4, 4, arc, arc);
    // ChLine samples the unit interval directly, regardless of path duration.
    bent.SetPathDuration(2.);
    emit(0, 5, base, bent);
    bent.SetClosed(true);
    emit(6, 4, bent, arc);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/distance.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/distance"
"$tmp/distance" > "$out/cpp.csv"
