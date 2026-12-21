#!/usr/bin/env bash
# Usage: bash src/tests/rust/robot-pose.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv: law, position type, rotation type, manual, t, durations[4], position u, rotation u, xyz, wxyz.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/pose.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>
#include "chrono_models/robot/industrial/TrajectoryInterpolator.h"

using namespace chrono;
using Path = industrial::TrajectoryInterpolatorOperationSpace;
using Law = Path::SpacefunType;

int main() {
    std::cout << std::setprecision(17);
    const std::vector<ChCoordsysd> points = {
        {{0.,0.,0.},{1.,0.,0.,0.}}, {{1.,0.,0.},{.8,.6,0.,0.}},
        {{1.,2.,0.},{.5,.5,.5,-.5}}, {{1.,2.,-2.},{-.6,0.,.8,0.}},
        {{-2.,2.,-2.},{.8,0.,0.,-.6}}
    };
    std::vector<double> durations = {1.,.5,1.5,1.};
    for (int i = 0; i < 9; ++i) {
        int law = i % 8;
        int pos = i % 3, rot = i / 3;
        bool manual = i % 2 != 0;
        // The current C++ setup uses the rotation law for both channels.
        Path path(4., points, Path::PosfunType(pos), Law((law+1)%8), Path::RotfunType(rot),
                  Law(law), manual ? &durations : nullptr);
        for (double t : {-.25, 0., .125, .5, .75, 1., 1.5, 2., 2.5, 3., 3.875, 4., 4.25}) {
            auto frame = path.GetInterpolation(t);
            double u = path.GetPositionSpaceFunction()->GetVal(t);
            double v = path.GetRotationSpaceFunction()->GetVal(t);
            if (u != v || !std::isfinite(frame.pos.Length()) || !(std::abs(frame.rot.Length()-1.) < 1e-12))
                throw std::runtime_error("Unexpected robot pose");
            std::cout << law << ',' << pos << ',' << rot << ',' << manual << ',' << t;
            for (double d : path.GetDurations())
                std::cout << ',' << d;
            std::cout << ',' << u << ',' << v << ',' << frame.pos.x() << ',' << frame.pos.y() << ','
                      << frame.pos.z() << ',' << frame.rot.e0() << ',' << frame.rot.e1() << ','
                      << frame.rot.e2() << ',' << frame.rot.e3() << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" \
    "$out/pose.cpp" "$root/src/chrono_models/robot/industrial/TrajectoryInterpolator.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/pose"
"$out/pose" > "$out/cpp.csv"
