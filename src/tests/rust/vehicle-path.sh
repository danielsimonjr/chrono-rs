#!/usr/bin/env bash
# Usage: bash src/tests/rust/vehicle-path.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv from the real ChVehiclePath.cpp, two row shapes:
#   case, 0, knot index, knot xyz, incoming handle xyz, outgoing handle xyz
#   case, 1, segment, t, Eval xyz, EvalDer xyz, EvalDer2 xyz
# Cases: 0-2 StraightLinePath, 3-7 CirclePath, 8-9 DoubleLaneChangePath.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/path.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#define private public
#include "chrono/core/ChBezierCurve.h"
#undef private
#include "chrono_vehicle/utils/ChVehiclePath.h"

using namespace chrono;
using namespace chrono::vehicle;

void Write(const ChVector3d& v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

int main() {
    std::cout << std::setprecision(17);
    std::vector<std::shared_ptr<ChBezierCurve>> paths{
        StraightLinePath({0, 0, 0}, {10, 0, 0}),
        StraightLinePath({1.5, -2, 0.25}, {-7, 9.5, 3}, 3),
        StraightLinePath({-30, 4, 0.5}, {120, 4, 0.5}, 7),
        CirclePath({0, 0, 0.5}, 20, 30),
        CirclePath({-5, 2, 0.1}, 12.5, 40, false, 2),
        CirclePath({3, 4, 0}, 8, 10, true, 0),
        CirclePath({3, 4, 0}, -6, 15, true, 1),
        CirclePath({0, 0, 0}, 0, 5, false, 1),
        DoubleLaneChangePath({-50, 0, 0.5}, 20, 3.5, 15, 50),
        DoubleLaneChangePath({10, -1, 0.2}, 12.5, 4.25, 30, 25, false),
    };
    for (size_t c = 0; c < paths.size(); ++c) {
        const auto& p = *paths[c];
        for (size_t i = 0; i < p.GetNumPoints(); ++i) {
            std::cout << c << ",0," << i;
            Write(p.m_points[i]);
            Write(p.m_inCV[i]);
            Write(p.m_outCV[i]);
            std::cout << '\n';
        }
        for (size_t i = 0; i < p.GetNumSegments(); ++i) {
            for (double t : {0.0, 0.25, 0.5, 0.875, 1.0}) {
                std::cout << c << ",1," << i << ',' << t;
                Write(p.Eval(i, t));
                Write(p.EvalDer(i, t));
                Write(p.EvalDer2(i, t));
                std::cout << '\n';
            }
        }
    }
}
CPP
mkdir -p "$out/chrono_vehicle"
sed '/^@CHRONO_/d' "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > "$out/chrono_vehicle/ChConfigVehicle.h"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -ffunction-sections -fdata-sections -I"$root/src" \
    -I"$root/src/chrono/collision/bullet" -I"$build" -I"$out" -isystem "$eigen" "$out/path.cpp" \
    "$root/src/chrono_vehicle/utils/ChVehiclePath.cpp" "$root/src/chrono_vehicle/ChWorldFrame.cpp" \
    -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/path"
"$out/path" > "$out/cpp.csv"
