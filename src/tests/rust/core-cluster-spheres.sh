#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-cluster-spheres.sh BUILD OUT (shared Chrono_core)
# Headerless OUT/core-cluster-spheres.csv from compiled ChBodyEasyClusterOfSpheres bodies with collision spheres
# (ChContactMaterialNSC). Five clusters of four spheres; one row each:
#   case, density, mass (GetMass), inertia (GetInertia, nine entries row by row), and for each sphere the position of
#   its collision shape in the body frame (the center relative to the barycenter) and its radius.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
compiler=$(setting CMAKE_CXX_COMPILER)
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/core-cluster-spheres.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/probe.cpp" <<'CPP'
#include <iomanip>
#include <iostream>

#include "chrono/collision/ChCollisionShapeSphere.h"
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChContactMaterialNSC.h"

using namespace chrono;

int main() {
    std::cout << std::setprecision(17);
    const std::vector<std::vector<ChVector3d>> positions = {
        {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}},
        {{0.1, -0.2, 0.3}, {0.4, 0.5, -0.6}, {-0.7, 0.8, 0.9}, {1.1, -1.2, 1.3}},
        {{2, 2, 2}, {2.5, 2, 2}, {2, 2.5, 2}, {2.25, 2.25, 2.75}},
        {{0, 0, 0}, {0, 0, 0}, {0.3, 0.1, -0.2}, {-0.3, -0.1, 0.2}},
        {{-5, 1, 0.5}, {-4.2, 1.3, 0.1}, {-4.9, 0.4, 0.8}, {-5.6, 1.9, -0.3}},
    };
    const std::vector<std::vector<double>> radii = {
        {0.5, 0.25, 0.25, 0.25}, {0.1, 0.2, 0.3, 0.4}, {0.3, 0.3, 0.3, 0.3}, {0.2, 0.2, 0.1, 0.1},
        {0.45, 0.15, 0.35, 0.05}};
    const double densities[] = {1000, 7800, 2.5, 600, 1234.5};
    auto material = chrono_types::make_shared<ChContactMaterialNSC>();
    for (int k = 0; k < 5; k++) {
        ChBodyEasyClusterOfSpheres body(positions[k], radii[k], densities[k], false, true, material);
        std::cout << k << ',' << densities[k] << ',' << body.GetMass();
        const auto& in = body.GetInertia();
        for (int r = 0; r < 3; r++)
            for (int c = 0; c < 3; c++)
                std::cout << ',' << in(r, c);
        auto model = body.GetCollisionModel();
        for (unsigned int i = 0; i < model->GetNumShapes(); i++) {
            const auto& [shape, frame] = model->GetShapeInstance(i);
            auto p = frame.GetPos();
            auto sphere = std::static_pointer_cast<ChCollisionShapeSphere>(shape);
            std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << sphere->GetRadius();
        }
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" \
    -isystem "$eigen" "$tmp/probe.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" > "$tmp/out.csv"
mv "$tmp/out.csv" "$out/core-cluster-spheres.csv"
