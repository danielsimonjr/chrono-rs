#!/usr/bin/env bash
# Usage: bash src/tests/rust/terrain-scm-geometry.sh BUILD OUT (shared Chrono_core)
# Headerless terrain-scm-geometry.csv from the real SCMTerrain (SCMTerrain.cpp)
# before any contact. Fields: terrain (0 bump64.bmp height map, 1 flat), query
# index, query xyz, GetHeight, GetNormal xyz, GetInitHeight, GetInitNormal xyz,
# GetPoint xyz. Both terrains use the reference frame at (1, -2, 0.5) rotated
# 20 degrees about Z, then 3 degrees about X. The height map spans 6.1 x 4.3 m
# from -0.3 to 0.5 m with 0.125 m spacing; the flat patch spans 5 x 3 m with
# 0.1 m. Queries 0 to 119 lie inside the patch; queries 120 to 149 reach 1.6
# times as far, where SCMLoader clamps the node index of the height map.
# Terrain 2 is bump64.bmp on 6 x 4 m at 0.125 m in the identity frame, with
# 40 queries exactly halfway between nodes, where std::round rounds away
# from the frame origin.
# The node records use double storage (CH_USE_SCM_DOUBLE=ON), as the Rust grid
# does; the default float storage rounds every stored level.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/terrain-scm-geometry.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
# The configuration header of the vehicle module, with double node storage
# and without the optional OpenCRG, CRM and GPU back-ends.
mkdir -p "$tmp/chrono_vehicle"
sed -e 's/@CHRONO_SCM_USE_DOUBLE@/#define CHRONO_SCM_USE_DOUBLE/' -e 's/^@\(CHRONO_[A-Z_]*\)@$/#undef \1/' \
    "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > "$tmp/chrono_vehicle/ChConfigVehicle.h"
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include "chrono/physics/ChSystemSMC.h"
#include "chrono_vehicle/ChVehicleDataPath.cpp"
#include "chrono_vehicle/ChWorldFrame.cpp"
#include "chrono_vehicle/ChTerrain.cpp"
#include "chrono_vehicle/terrain/SCMTerrain.cpp"
#include "chrono_vehicle/terrain/SCMTerrainGpu.cpp"
#include "chrono_vehicle/terrain/SCMTerrainRaycastGpu.cpp"
// Chrono_vehicle compiles the stb_image loader that STB::ReadFromFile calls.
#include "chrono_thirdparty/stb/stb_image.cpp"

using namespace chrono;
using namespace chrono::vehicle;

void W(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    ChSystemSMC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    ChCoordsys<> frame(ChVector3d(1, -2, 0.5), QuatFromAngleZ(20 * CH_DEG_TO_RAD) * QuatFromAngleX(3 * CH_DEG_TO_RAD));
    for (int kind = 0; kind < 3; kind++) {
        SCMTerrain t(&sys, false);
        if (kind == 2) {
            t.Initialize(std::string(argv[1]) + "/vehicle/terrain/height_maps/bump64.bmp", 6, 4, -0.3, 0.5, 0.125);
            for (int k = 0; k < 40; k++) {
                double sx = (k % 2) ? -1 : 1, sy = (k % 4 < 2) ? -1 : 1;
                ChVector3d p(sx * ((k % 23) + 0.5) * 0.125, sy * ((k % 15) + 0.5) * 0.125, 1);
                std::cout << kind << ',' << k;
                W(p);
                std::cout << ',' << t.GetHeight(p);
                W(t.GetNormal(p));
                std::cout << ',' << t.GetInitHeight(p);
                W(t.GetInitNormal(p));
                W(t.GetPoint(p));
                std::cout << '\n';
            }
            continue;
        }
        t.SetReferenceFrame(frame);
        double hx, hy;
        if (kind == 0) {
            t.Initialize(std::string(argv[1]) + "/vehicle/terrain/height_maps/bump64.bmp", 6.1, 4.3, -0.3, 0.5, 0.125);
            hx = 3.0, hy = 2.0;
        } else {
            t.Initialize(5, 3, 0.1);
            hx = 2.4, hy = 1.4;
        }
        for (int k = 0; k < 150; k++) {
            double reach = k < 120 ? 1 : 1.6;
            ChVector3d local(reach * hx * std::sin(1.13 * k + 0.2), reach * hy * std::cos(0.61 * k),
                             0.4 * std::sin(0.3 * k));
            ChVector3d p = frame.TransformPointLocalToParent(local);
            std::cout << kind << ',' << k;
            W(p);
            std::cout << ',' << t.GetHeight(p);
            W(t.GetNormal(p));
            std::cout << ',' << t.GetInitHeight(p);
            W(t.GetInitNormal(p));
            W(t.GetPoint(p));
            std::cout << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -ffunction-sections -fdata-sections -Wl,--gc-sections \
    -I"$tmp" -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$root/data" > "$out/terrain-scm-geometry.csv"
