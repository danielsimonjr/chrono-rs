#!/usr/bin/env bash
# Usage: bash src/tests/rust/tire-estimate-inertia.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# Headerless cpp.csv from the real static ChTire::EstimateInertia, one row per
# tire: width (mm), aspect ratio (%), rim diameter (in), mass (kg), tread to
# sidewall thickness factor, then the estimated Ixx, Iyy, Izz (kg m^2).
# The tires cover passenger, truck and small tires, a zero rim, masses from
# 0.2 kg to near the solid section and factors 1 to 3. The last tire (180 kg)
# is heavier than its solid section: the C++ search runs on through negative
# volumes to a sidewall thicker than the section.
set -euo pipefail
build=$(realpath "${1:?Provide shared Chrono build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/estimate.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include "chrono_vehicle/wheeled_vehicle/ChTire.h"

using namespace chrono;
using namespace chrono::vehicle;

int main() {
    std::cout << std::setprecision(17);
    const double tires[][4] = {
        {205, 55, 16, 9.0},   {225, 45, 17, 10.5}, {175, 65, 14, 7.0},  {315, 80, 22.5, 70.0},
        {385, 65, 22.5, 75.0}, {37 * 25.4 / 1.0, 12.5 / 37 * 100, 16.5, 60.0}, {120, 70, 12, 3.0},
        {60, 100, 0, 0.2},    {255, 85, 16, 25.0},  {205, 55, 16, 0.5},  {315, 80, 22.5, 100.0}, {315, 80, 22.5, 180.0},
    };
    const double factors[] = {1.0, 2.0, 2.5, 3.0};
    for (const auto& t : tires) {
        for (double f : factors) {
            ChVector3d J = ChTire::EstimateInertia(t[0], t[1], t[2], t[3], f);
            std::cout << t[0] << ',' << t[1] << ',' << t[2] << ',' << t[3] << ',' << f << ',' << J.x() << ','
                      << J.y() << ',' << J.z() << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" \
    -I"$root/src/chrono_thirdparty" -I"$build" -isystem "$eigen" "$out/estimate.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$out/estimate"
"$out/estimate" > "$out/cpp.csv"
