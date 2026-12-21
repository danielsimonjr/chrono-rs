#!/usr/bin/env bash
# Usage: bash core-rotation-rates.sh BUILD OUT
# 119 fields per row. Inputs: index, WXYZ, angle, axis, speed, acceleration,
# two unnormalized directions, parameter increment. Outputs: angle-axis pair,
# q, q_dt, q_dt2, q_dt2 with independent Y spin, XYZ axis quaternions,
# rotation vector, quaternion from increment and quaternion between directions.
# Then a Rodrigues validity flag and five groups of (parameters, q_dt, q_dt2)
# for Rodrigues, Euler ZXZ and Cardan ZXY, ZYX and XYZ.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-rotation-rates.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/core/ChRotation.h"

using namespace chrono;

void Print(ChVector3d v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

void Print(ChQuaterniond q) {
    std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
}

void Trace(int index, ChQuaterniond q, double angle, ChVector3d axis, ChVector3d start,
           ChVector3d end, ChVector3d delta = {.375, -1.25, .75}) {
    const double speed = -1.375;
    const double acceleration = .875;
    std::cout << index;
    Print(q);
    std::cout << ',' << angle;
    Print(axis);
    std::cout << ',' << speed << ',' << acceleration;
    Print(start);
    Print(end);
    Print(delta);
    const auto pair = AngleAxisFromQuat(q);
    std::cout << ',' << pair.angle;
    Print(pair.axis);
    auto rotation = QuatFromAngleAxis(angle, axis);
    if (!rotation.Equals(QuatFromAngleAxis({angle, axis}))) throw std::runtime_error("overload mismatch");
    Print(rotation);
    auto first = QuatDtFromAngleAxis(q, speed, axis);
    Print(first);
    Print(QuatDt2FromAngleAxis(acceleration, axis, q, first));
    Print(QuatDt2FromAngleAxis(acceleration, axis, q, QuatDtFromAngleAxis(q, speed, VECT_Y)));
    Print(QuatFromAngleX(angle));
    Print(QuatFromAngleY(angle));
    Print(QuatFromAngleZ(angle));
    Print(RotVecFromQuat(q));
    Print(QuatFromRotVec(delta));
    Print(QuatFromVec2Vec(start, end));
    auto r = RodriguesFromQuat(q);
    bool valid = std::isfinite(r.x()) && std::isfinite(r.y()) && std::isfinite(r.z());
    std::cout << ',' << valid;
    Print(valid ? r : VNULL);
    Print(valid ? QuatDtFromRodrigues(delta, q) : QNULL);
    Print(valid ? QuatDt2FromRodrigues(delta, q) : QNULL);
    using Seq = RotRepresentation;
    for (auto seq : {Seq::EULER_ANGLES_ZXZ, Seq::CARDAN_ANGLES_ZXY, Seq::CARDAN_ANGLES_ZYX,
                     Seq::CARDAN_ANGLES_XYZ}) {
        Print(AngleSetFromQuat(seq, q).angles);
        Print(QuatDtFromAngleSet({seq, delta}, q));
        Print(QuatDt2FromAngleSet({seq, delta}, q));
    }
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    const ChVector3d axis(.6, -.8, 0.);
    const ChVector3d a(1., -2., .375);
    const ChVector3d b(-3., 2., .125);
    const auto q = ChQuaterniond(1., -3., 2., -4.).GetNormalized();
    // Angle-axis has a strict scalar cutoff. RotVec uses a distinct small-vector branch.
    auto pole = [](double w) {
        auto s = std::sqrt(1 - w * w);
        return ChQuaterniond(w, .6 * s, .8 * s, 0.);
    };
    Trace(0, QUNIT, 0., VECT_X, a, a * 2, {1e-18, 0, 0});
    Trace(1, -QUNIT, 1.5, VECT_Y, b, b * -4);
    Trace(2, {0., 1., 0., 0.}, -1.75, VECT_Z, VECT_X, -VECT_X);
    Trace(3, q, .875, axis, a, b);
    Trace(4, -q, -4., axis, b, a, {4., -2., 1.5});
    Trace(5, {.5,.5,.5,.5}, .125, axis, VECT_X, {-1, 5e-7, 0});
    Trace(6, {.5,.5,-.5,.5}, -.25, axis, VECT_X, {-1, 2e-6, 0});
    Trace(7, {.5,.5,.5,-.5}, 8., axis, VECT_X, {1, 1e-9, 0});
    Trace(8, pole(.99999999), 2., axis, VECT_X, VECT_Z);
    Trace(9, pole(.99999998), -.25, VECT_Y, VECT_Z, VECT_Y);
    Trace(10, pole(-.99999999), 5.5, VECT_Z, VECT_Y, VECT_X);
    Trace(11, pole(-.99999998), .75, axis, {-1, -2, .25}, {2, 4, -.5});
    Trace(12, {1., 0., 0., -1e-18}, 1e-18, VECT_X, VECT_Y, -VECT_Y, VNULL);
    Trace(13, {-1., 0., 0., 1e-18}, -1e-18, VECT_X, VECT_Z, -VECT_Z);
    Trace(14, {.5,-.5,-.5,-.5}, 3.5, axis, {1,2,1}, {-3., -6., -3.});
    Trace(15, {-0.5,.5,.5,.5}, -2.25, axis, {-5,2,.25}, {1,.25,3});
}
CPP
"$compiler" -std=c++17 -g0 -O0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
awk -F, 'NF != 119 || tolower($0) ~ /nan|inf/ { exit 1 } END { if (NR != 16) exit 1 }' "$out/cpp.csv"
