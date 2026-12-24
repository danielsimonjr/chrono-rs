#!/usr/bin/env bash
# Usage: bash robot-joints.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv: law (0 linear, 1 Poly345, 2 ConstAcc, 3 cycloidal),
# manual duration flag, time, three durations, cumulative time count and
# values, then value and first three derivatives per joint.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/joints.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <vector>
#include "chrono_models/robot/industrial/TrajectoryInterpolator.h"

using namespace chrono;
using Joint = industrial::TrajectoryInterpolatorJointSpace;
using Law = Joint::SpacefunType;

int main() {
    std::vector<ChVectorDynamic<>> points(4, ChVectorDynamic<>(3));
    points[0] << 1., -2., .5;
    points[1] << 4., 2., .5;
    points[2] << 4., 2., -1.5;
    points[3] << 2., 4., -.5;
    std::vector<double> durations = {2., 3., 5.};
    std::cout << std::setprecision(17);
    for (auto law : {Law::LINEAR, Law::POLY345, Law::CONSTACC, Law::CYCLOIDAL}) {
        for (bool manual : {false, true}) {
            Joint trajectory(10., points, law, manual ? &durations : nullptr);
            auto functions = trajectory.GetMotionFunctions();
            auto cumulative = trajectory.GetMotionTimesCumulative();
            for (double time : {-1., 0., .25, 1., 1.75, 2., 2.5, 3., 4.5, 5., 5.5, 6., 7., 7.5,
                                8., 9., 9.75, 10., 11.}) {
                const auto values = trajectory.GetInterpolation(time);
                std::cout << static_cast<int>(law) << ',' << manual << ',' << time;
                for (double t : trajectory.GetDurations())
                    std::cout << ',' << t;
                std::cout << ',' << cumulative.size();
                for (double t : cumulative)
                    std::cout << ',' << t;
                for (int i = 0; i < 3; ++i) {
                    std::cout << ',' << values(i);
                    for (int j = 1; j <= 3; ++j)
                        std::cout << ',' << functions[i]->GetDerN(time, j);
                }
                std::cout << '\n';
            }
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/joints.cpp" \
    "$root/src/chrono_models/robot/industrial/TrajectoryInterpolator.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/joints"
"$out/joints" > "$out/cpp.csv"
