#!/usr/bin/env bash
# Usage: bash src/tests/rust/vehicle-world-frame.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv, one row per world frame and location:
# frame (0 default ISO, 1 SetYUP, 2.. Set with a rotation), rotation row-major 3x3 as
# given to Set (identity for the first two), location xyz, IsISO, Quaternion wxyz,
# Rotation row-major 3x3, Vertical xyz, Forward xyz, ToISO xyz, FromISO xyz, Height,
# Project xyz, then the base ChTerrain GetProperties: point xyz, height, normal xyz,
# friction (float widened to double).
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/world.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include "chrono/core/ChRotation.h"
#include "chrono_vehicle/ChWorldFrame.h"
#include "chrono_vehicle/ChTerrain.h"

using namespace chrono;
using namespace chrono::vehicle;

struct Terrain : public ChTerrain {};

void V(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
void M(const ChMatrix33<>& m) {
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            std::cout << ',' << m(i, j);
}

int main() {
    std::cout << std::setprecision(17);
    const ChVector3d locs[] = {{0, 0, 0}, {1, 2, 3}, {-4.5, 0.25, -7}, {1e3, -2e3, 0.5}, {-0.1, -0.2, 1e-9}};
    const ChMatrix33<> rots[] = {ChMatrix33<>(1), ChMatrix33<>(1), ChMatrix33<>(1),
                                 ChMatrix33<>(QuatFromAngleX(CH_PI_2)), ChMatrix33<>(QuatFromAngleX(-CH_PI_2)),
                                 ChMatrix33<>(QuatFromAngleZ(0.4) * QuatFromAngleY(-0.3) * QuatFromAngleX(1.2)),
                                 ChMatrix33<>(QuatFromAngleY(CH_PI))};
    Terrain terrain;
    for (int k = 0; k < 7; ++k) {
        if (k == 1)
            ChWorldFrame::SetYUP();
        else if (k >= 2)
            ChWorldFrame::Set(rots[k]);
        for (const auto& loc : locs) {
            std::cout << k;
            M(rots[k]);
            V(loc);
            std::cout << ',' << ChWorldFrame::IsISO();
            const auto& q = ChWorldFrame::Quaternion();
            std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            M(ChWorldFrame::Rotation());
            V(ChWorldFrame::Vertical());
            V(ChWorldFrame::Forward());
            V(ChWorldFrame::ToISO(loc));
            V(ChWorldFrame::FromISO(loc));
            std::cout << ',' << ChWorldFrame::Height(loc);
            ChVector3d p = loc;
            ChWorldFrame::Project(p);
            V(p);
            ChVector3d point, normal;
            double height;
            float mu;
            terrain.GetProperties(loc, point, height, normal, mu);
            V(point);
            std::cout << ',' << height;
            V(normal);
            std::cout << ',' << (double)mu << '\n';
        }
    }
}
CPP
mkdir -p "$out/chrono_vehicle"
sed '/^@CHRONO_/d' "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > "$out/chrono_vehicle/ChConfigVehicle.h"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -ffunction-sections -fdata-sections -I"$root/src" \
    -I"$root/src/chrono/collision/bullet" -I"$build" -I"$out" -isystem "$eigen" "$out/world.cpp" \
    "$root/src/chrono_vehicle/ChWorldFrame.cpp" "$root/src/chrono_vehicle/ChTerrain.cpp" \
    -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/world"
"$out/world" > "$out/cpp.csv"
