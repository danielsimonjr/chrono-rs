#!/usr/bin/env bash
# Usage: bash robot-scara.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv: setup,q[4],FK pose[7],target pose[7],right IK[4],left IK[4].
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
industrial="$root/src/chrono_models/robot/industrial"
cat > "$out/scara.cpp" <<'CPP'
#include <array>
#include <iomanip>
#include <iostream>
#include "chrono_models/robot/industrial/IndustrialKinematicsSCARA.h"

using namespace chrono;
using chrono::industrial::IndustrialKinematicsSCARA;

void pose(const ChCoordsysd& f) {
    std::cout << ',' << f.pos.x() << ',' << f.pos.y() << ',' << f.pos.z() << ',' << f.rot.e0()
              << ',' << f.rot.e1() << ',' << f.rot.e2() << ',' << f.rot.e3();
}

int main() {
    std::cout << std::setprecision(17);
    // IndustrialRobotSCARA link convention H,L1,L2,D,L3. The analytical
    // chain starts at the first revolute axis, with a separate screw frame.
    const std::array<double, 5> lengths = {.5, 1, .75, .25, .125};
    const auto [h, a, b, d, c] = lengths;
    const double inputs[][4] = {{.25, .5, .125, .0625}, {.75, -.625, .5, -.125},
                                {-.25, -.5, .125, .375}, {1.5, 1.25, 1., 0},
                                {-.625, 1.125, .25, -.5}, {.25, -.375, -.25, 1.}};
    for (int setup = 0; setup < 3; ++setup) {
        ChCoordsysd base(VNULL, QUNIT);
        if (setup == 1)
            base = ChCoordsysd(ChVector3d(.5, -.25, h), ChQuaterniond(.8, -.6, 0, 0));
        if (setup == 2)
            base = ChCoordsysd(ChVector3d(-.25, .5, h), ChQuaterniond(.8, 0, 0, .6));
        std::array<ChCoordsysd, 5> frames;
        const ChVector3d points[] = {VNULL, {a, 0, 0}, {a+b, 0, 0}, {a+b, 0, -d}, {a+b+c, 0, -d}};
        for (int i = 0; i < 5; ++i) {
            auto rotation = setup == 2 && i == 4 ? QuatFromAngleX(.375) : QUNIT;
            frames[i] = base * ChCoordsysd(points[i], rotation);
        }
        IndustrialKinematicsSCARA right(frames, lengths, true);
        IndustrialKinematicsSCARA left(frames, lengths, false);
        for (int trial = 0; trial < 6; ++trial) {
            ChVectorDynamic<> q(4);
            std::cout << setup;
            for (int i = 0; i < 4; ++i) {
                q[i] = inputs[trial][i];
                std::cout << ',' << q[i];
            }
            const auto fk = right.GetFK(q);
            // Include a goal beyond maximum reach to test the cosine clamp.
            const auto target = trial == 5 ? base * ChCoordsysd(ChVector3d(4, -3, .25), QUNIT) : fk;
            pose(fk);
            pose(target);
            for (auto* model : {&right, &left}) {
                auto ik = model->GetIK(target);
                for (int j = 0; j < 4; ++j)
                    std::cout << ',' << ik[j];
            }
            std::cout << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_MODELS \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/scara.cpp" \
    "$industrial/IndustrialKinematics.cpp" "$industrial/IndustrialKinematicsSCARA.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/scara"
"$out/scara" > "$out/cpp.csv"
