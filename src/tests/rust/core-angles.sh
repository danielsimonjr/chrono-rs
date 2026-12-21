#!/usr/bin/env bash
# Usage: bash core-angles.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv has 8 cases x 12 times. Fields are case, t, signed wxyz,
# then body-local angular velocity and acceleration xyz (seconds, radians).
# Cases 0..3 ZXZ/ZXY/ZYX/XYZ, 4 Z ramp, 5 tilted polynomial, 6 tilted sine,
# 7 ZXZ crossing a sign change in the matrix-to-quaternion conversion.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
compiler=$(setting CMAKE_CXX_COMPILER)
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/core-angles.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/probe.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

#include "chrono/functions/ChFunctionPoly.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionRotationABCFunctions.h"
#include "chrono/functions/ChFunctionRotationAxis.h"
#include "chrono/functions/ChFunctionSine.h"

using namespace chrono;

void emit(int id, const ChFunctionRotation& motion) {
    for (double t : {-.5, -.125, 0., .125, .25, .5, .625, .75, .875, 1., 1.25, 2.}) {
        auto q = motion.GetQuat(t);
        auto v = motion.GetAngVel(t);
        auto a = motion.GetAngAcc(t);
        if (!(std::abs(q.Length() - 1) < 1e-12 && std::isfinite(v.Length()) && std::isfinite(a.Length())))
            throw std::runtime_error("Invalid rotation sample");
        std::cout << id << ',' << t << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3()
                  << ',' << v.x() << ',' << v.y() << ',' << v.z() << ',' << a.x() << ',' << a.y() << ',' << a.z()
                  << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    using Rep = RotRepresentation;
    const Rep sequences[] = {Rep::EULER_ANGLES_ZXZ, Rep::CARDAN_ANGLES_ZXY,
                             Rep::CARDAN_ANGLES_ZYX, Rep::CARDAN_ANGLES_XYZ};
    auto poly = std::make_shared<ChFunctionPoly>();
    poly->SetCoefficients({.125, .75, -.25});
    ChFunctionRotationABCFunctions angles;
    angles.SetFunctionAngleA(std::make_shared<ChFunctionRamp>(-.125, .875));
    angles.SetFunctionAngleB(std::make_shared<ChFunctionSine>(.625, .5, .125, -.25));
    angles.SetFunctionAngleC(poly);
    for (int id = 0; id < 4; ++id) {
        angles.SetRotationRepresentation(sequences[id]);
        emit(id, angles);
    }

    ChFunctionRotationAxis axis;
    axis.SetFunctionAngle(std::make_shared<ChFunctionRamp>(-.375, 5.25));
    emit(4, axis);
    axis.SetAxis({.36, -.48, .8});
    auto cubic = std::make_shared<ChFunctionPoly>();
    cubic->SetCoefficients({.125, -2., .375, .25});
    axis.SetFunctionAngle(cubic);
    emit(5, axis);
    axis.SetFunctionAngle(std::make_shared<ChFunctionSine>(1.375, .625, .125, -.25));
    emit(6, axis);

    ChFunctionRotationABCFunctions crossing;
    crossing.SetRotationRepresentation(Rep::EULER_ANGLES_ZXZ);
    crossing.SetFunctionAngleA(std::make_shared<ChFunctionRamp>(-2.0943451023931953, -1.));
    emit(7, crossing);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" > "$tmp/cpp.csv"
mv "$tmp/cpp.csv" "$out/cpp.csv"
