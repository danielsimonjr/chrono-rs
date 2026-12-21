#!/usr/bin/env bash
# Usage: bash robot-spherical.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv contains setup, case, six motor angles, link poses 0..6,
# target, six inverse angles and the reconstructed tool pose. Poses are
# XYZ then WXYZ. Setup 1 uses a transformed base and shoulder/elbow offsets.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
compiler=$(setting CMAKE_CXX_COMPILER)
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/robot-spherical.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/probe.cpp" <<'CPP'
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono_models/robot/industrial/IndustrialKinematics6dofSpherical.h"

using namespace chrono;
using Arm = industrial::IndustrialKinematics6dofSpherical;
using Frames = std::array<ChCoordsysd, 7>;

void field(double x) {
    if (!std::isfinite(x))
        throw std::runtime_error("invalid kinematic result");
    std::cout << ',' << x;
}

void pose(const ChCoordsysd& frame) {
    for (int i = 0; i < 3; ++i)
        field(frame.pos[i]);
    for (int i = 0; i < 4; ++i)
        field(frame.rot[i]);
}

void probe(int setup, const Arm& arm) {
    const double lock = CH_PI_2;
    const double tests[][6] = {
        {0, 0, 0, 0, 0, 0},
        {.25, -.2, .4, -.25, .5, 1.},
        {-2.7, .1, -.3, 1.2, -.4, -.9},
        {2.8, -.5, .3, -2.5, 2.1, 2.75},
        {.5, -.25, .125, .25, lock, -.625},
        {-.5, -.25, .125, -.25, -lock, .625},
        {.4, -.25, .125, .25, lock - .001, -.625},
        {.4, -.25, .125, .25, lock - .003, -.625},
        {-.25, -.125, .125, -.5, .5, .25},
    };
    int id = 0;
    for (const auto& test : tests) {
        ChVectorDynamic<> q(6);
        std::cout << setup << ',' << id;
        for (int j = 0; j < 6; ++j) {
            q[j] = test[j];
            field(q[j]);
        }
        for (int i = 0; i <= 6; ++i)
            pose(arm.GetFK(q, i));
        auto target = arm.GetFK(q);
        if (id == 8)
            target.pos += ChVector3d(3, 2, -1); // Out of reach. Chrono clamps acos.
        pose(target);
        auto inverse = arm.GetIK(target);
        for (int j = 0; j < 6; ++j)
            field(inverse[j]);
        pose(arm.GetFK(inverse));
        std::cout << '\n';
        ++id;
    }
}

int main() {
    std::cout << std::setprecision(17);
    // demo_ROBOT_Industrial lengths and IndustrialRobot6dof joint frames.
    const double h = .180, a = .250, b = .317, c = .258;
    const auto tcp = Q_ROTATE_Y_TO_Z * Q_FLIP_AROUND_Z;
    Frames frames{ChCoordsysd(VNULL, Q_ROTATE_Z_TO_Y),
                  ChCoordsysd({0, h, 0}, QUNIT),
                  ChCoordsysd({0, h + a, 0}, QUNIT),
                  ChCoordsysd({0, h + a, 0}, Q_ROTATE_Z_TO_X * Q_ROTATE_X_TO_Y),
                  ChCoordsysd({b, h + a, 0}, Q_ROTATE_X_TO_Y),
                  ChCoordsysd({b, h + a, 0}, tcp),
                  ChCoordsysd({b, h + a - c, 0}, tcp)};
    Arm demo(frames, {0., CH_PI_2});
    probe(0, demo);
    ChVectorDynamic<> offsets(6);
    offsets << 0., -.125, .25, 0., 0., 0.;
    const ChCoordsysd base({-.75, .125, 1.}, QuatFromAngleZ(.625) * QuatFromAngleX(-.375));
    for (int i = 0; i < 7; ++i)
        frames[i] = base * demo.GetFK(offsets, i);
    probe(1, Arm(frames, {.125, CH_PI_2 - .25}, {h, a, b, c}));
}
CPP
src="$root/src/chrono_models/robot/industrial"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    "$src/IndustrialKinematics.cpp" "$src/IndustrialKinematics6dofSpherical.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" > "$tmp/cpp.csv"
mv "$tmp/cpp.csv" "$out/cpp.csv"
