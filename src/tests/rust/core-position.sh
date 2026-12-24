#!/usr/bin/env bash
# Usage: bash core-position.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv contains case, time, then position, velocity and acceleration XYZ.
# Cases 0..6 are XYZ, segment, cubic, retimed cubic, scaled-knot cubic,
# weighted quarter circle, and a custom function with default numerical rates.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
compiler=$(setting CMAKE_CXX_COMPILER)
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/core-position.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/probe.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>
#include "chrono/functions/ChFunctionPoly.h"
#include "chrono/functions/ChFunctionPositionLine.h"
#include "chrono/functions/ChFunctionPositionXYZFunctions.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/geometry/ChLineBSpline.h"
#include "chrono/geometry/ChLineNurbs.h"
#include "chrono/geometry/ChLineSegment.h"

using namespace chrono;

struct Motion : ChFunctionPosition {
    Motion* Clone() const override { return new Motion(*this); }
    ChVector3d GetPos(double t) const override { return {t * t * t, .5 - t * t, t + .25}; }
};

void emit(int id, const ChFunctionPosition& motion) {
    for (int i = 1; i < 16; ++i) {
        const double t = i / 16.;
        std::cout << id << ',' << t;
        for (const auto v : {motion.GetPos(t), motion.GetLinVel(t), motion.GetLinAcc(t)}) {
            for (int j = 0; j < 3; ++j) {
                if (!std::isfinite(v[j]))
                    throw std::runtime_error("non-finite motion");
                std::cout << ',' << v[j];
            }
        }
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    auto poly = std::make_shared<ChFunctionPoly>();
    poly->SetCoefficients({.125, .75, -.25});
    ChFunctionPositionXYZFunctions xyz;
    xyz.SetFunctionX(std::make_shared<ChFunctionRamp>(-.125, .875));
    xyz.SetFunctionY(std::make_shared<ChFunctionSine>(.625, .5, .125, -.25));
    xyz.SetFunctionZ(poly);
    emit(0, xyz);

    ChFunctionPositionLine segment;
    segment.SetLine(std::make_shared<ChLineSegment>(ChVector3d(1, -2, .5), ChVector3d(-3, 1, 1)));
    segment.SetSpaceFunction(poly);
    emit(1, segment);

    const std::vector<ChVector3d> points{{1, 0, .5}, {2, -1, 0}, {-1, 1, 1}, {0, .5, -1}};
    ChFunctionPositionLine spline;
    spline.SetLine(std::make_shared<ChLineBSpline>(3, points));
    emit(2, spline);
    spline.SetSpaceFunction(poly);
    emit(3, spline);
    ChVectorDynamic<> knots(8);
    knots << -2, -2, -2, -2, 4, 4, 4, 4;
    spline.SetLine(std::make_shared<ChLineBSpline>(3, points, &knots));
    spline.SetSpaceFunction(std::make_shared<ChFunctionRamp>(1, -1));
    emit(4, spline);

    ChVectorDynamic<> weights(3);
    weights << 1., std::sqrt(.5), 1.;
    const std::vector<ChVector3d> quarter{{1, 0, 0}, {1, 1, 0}, {0, 1, 0}};
    ChFunctionPositionLine circle;
    circle.SetLine(std::make_shared<ChLineNurbs>(2, quarter, nullptr, &weights));
    circle.SetSpaceFunction(std::make_shared<ChFunctionRamp>(.125, .75));
    emit(5, circle);
    emit(6, Motion());
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" > "$tmp/cpp.csv"
mv "$tmp/cpp.csv" "$out/cpp.csv"
