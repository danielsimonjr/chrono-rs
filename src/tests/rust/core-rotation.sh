#!/usr/bin/env bash
# Usage: bash core-rotation.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv: 4 source sequences x 10 angle sets, 54 fields per row.
# Source (0 ZXZ, 1 ZXY, 2 ZYX, 3 XYZ), radians, quaternion wxyz,
# Rodrigues from angles and from quaternion, quaternion from Rodrigues.
# For each of the 4 destinations, angles from the source set, q and Rodrigues.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
compiler=$(setting CMAKE_CXX_COMPILER)
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/core-rotation.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/probe.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <stdexcept>

#include "chrono/core/ChRotation.h"

using namespace chrono;

void field(double x) {
    if (!std::isfinite(x))
        throw std::runtime_error("Non-finite rotation");
    std::cout << ',' << x;
}
void emit(const ChVector3d& v) {
    field(v.x());
    field(v.y());
    field(v.z());
}
void emit(const ChQuaterniond& q) {
    field(q.e0());
    field(q.e1());
    field(q.e2());
    field(q.e3());
}

int main() {
    using Rep = RotRepresentation;
    const Rep sequences[] = {Rep::EULER_ANGLES_ZXZ, Rep::CARDAN_ANGLES_ZXY,
                             Rep::CARDAN_ANGLES_ZYX, Rep::CARDAN_ANGLES_XYZ};
    const ChVector3d angles[] = {
        {0, 0, 0},              {.35, .625, 1.375},   {-.75, -.5, -.25},
        {.125, 1.75, -1.625},   {2.75, -.375, .5},    {-.25, -2.5, .375},
        {-.625, .125, 2.875},   {-5.7, 4.125, 9.25},  {2.5, 1.4375, -2.25},
        {1.3125, -1.125, .375},
    };
    std::cout << std::setprecision(17);
    for (size_t i = 0; i < std::size(sequences); ++i) {
        for (const auto& v : angles) {
            AngleSet set{sequences[i], v};
            auto q = QuatFromAngleSet(set);
            auto r = RodriguesFromAngleSet(set);
            std::cout << i;
            emit(v);
            emit(q);
            emit(r);
            emit(RodriguesFromQuat(q));
            emit(QuatFromRodrigues(r));
            for (auto seq : sequences) {
                emit(AngleSetFromAngleSet(seq, set).angles);
                emit(AngleSetFromQuat(seq, q).angles);
                emit(AngleSetFromRodrigues(seq, r).angles);
            }
            std::cout << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" > "$tmp/cpp.csv"
mv "$tmp/cpp.csv" "$out/cpp.csv"
