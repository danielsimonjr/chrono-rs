#!/usr/bin/env bash
# Usage: bash core-utils.sh BUILD OUT (shared Chrono_core)
# ChConstants and the helpers of ChUtils.h. Each row starts with a step:
#   0: the fourteen constants; 1: angle, ChWrapAngle symmetric and not;
#   2: value, min, max, ChClamp, ChClampValue; 3: x, ChSignum;
#   4: case (0 ChToUpper, 1 ChToLower), then the bytes of the result;
#   5: B, A1, A2, PointLineDistance, u, in_segment;
#   6: p1, p2, p3, p4, ClosestLinesPoints (1 or 0), pa, pb, ua, ub (zeros when it fails).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-utils.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/core/ChTypes.h"
#include "chrono/utils/ChConstants.h"
#include "chrono/utils/ChUtils.h"
#include "chrono/utils/ChUtilsGeometry.h"
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>

using namespace chrono;

int main() {
    std::cout << std::setprecision(17);
    std::cout << 0;
    for (double c : {CH_PI, CH_PI_2, CH_PI_3, CH_PI_4, CH_2PI, CH_RAD_TO_DEG, CH_DEG_TO_RAD, CH_RPM_TO_RAD_S,
                     CH_RAD_S_TO_RPM, CH_SQRT_2, CH_1_3, CH_1_6, CH_2_3, CH_4_3})
        std::cout << ',' << c;
    std::cout << '\n';
    for (double a : {0.0, -0.0, 1.0, -1.0, CH_PI, -CH_PI, CH_2PI, -CH_2PI, 3 * CH_PI, -3 * CH_PI, 4.712, -4.712,
                     7.5, -7.5, 1e3, -1e3, 1e-17, -1e-17, 123456.789, -98765.4321, CH_PI - 1e-15, -CH_PI + 1e-15})
        std::cout << "1," << a << ',' << ChWrapAngle(a) << ',' << ChWrapAngle(a, false) << '\n';
    for (auto c : {std::array<double, 3>{0.5, 0, 1}, {-2, 0, 1}, {3, 0, 1}, {0, 0, 1}, {1, 0, 1}, {-0.0, 0, 1},
                   {5, 2, -1}, {0.5, 2, -1}, {-5, 2, -1}, {1e300, -1e300, 1e300}, {7, 7, 7}}) {
        double v = c[0];
        ChClampValue(v, c[1], c[2]);
        std::cout << "2," << c[0] << ',' << c[1] << ',' << c[2] << ',' << ChClamp(c[0], c[1], c[2]) << ',' << v << '\n';
    }
    for (double x : {3.0, -2.0, 0.0, -0.0, 1e-300, -1e-300, 1e300})
        std::cout << "3," << x << ',' << ChSignum(x) << '\n';
    for (std::string s : {std::string("Chrono Engine 9.0_x"), std::string("MiXeD-case [a-z] {A-Z} \xc3\xa9t\xc3\xa9"),
                          std::string("12345 !@#$% `~")}) {
        for (int k = 0; k < 2; k++) {
            std::string r = k == 0 ? ChToUpper(s) : ChToLower(s);
            std::cout << "4," << k;
            for (unsigned char b : r)
                std::cout << ',' << (int)b;
            std::cout << '\n';
        }
    }
    const double lines[][9] = {{1, 2, 3, 0, 0, 0, 4, 0, 0},       {-1, 0.5, 0, 0, 0, 0, 2, 2, 0},
                               {5, 1, -2, 0, 0, 0, 2, 0, 0},      {0.3, 0.7, 0.1, 1, 1, 1, 1, 1, 1.5},
                               {2, -3, 4, -1, 2, 0.5, 3, -2, 6},  {0, 0, 0, 1e-3, 2e-3, -1e-3, 1e3, -2e3, 5e2},
                               {1, 1, 1, 0, 0, 0, 0, 0, 1e-150}, {4, 0, 0, 0, 0, 0, 4, 0, 0}};
    for (auto& l : lines) {
        double u;
        bool in;
        double d = utils::PointLineDistance(ChVector3d(l[0], l[1], l[2]), ChVector3d(l[3], l[4], l[5]),
                                            ChVector3d(l[6], l[7], l[8]), u, in);
        std::cout << 5;
        for (double v : l)
            std::cout << ',' << v;
        std::cout << ',' << d << ',' << u << ',' << in << '\n';
    }
    const double pairs[][12] = {{0, 0, 0, 2, 0, 0, 1, -1, 1, 1, 1, 1},
                                {-1, 2, 0.5, 3, -1, 2, 0.25, 0.5, -3, 1, 4, 2},
                                {0, 0, 0, 1, 0, 0, 0, 1, 0, 2, 1, 0},
                                {0, 0, 0, 1, 0, 0, 0, 1, 0, 1, 1, 1e-9},
                                {0, 0, 0, 1, 0, 0, 0, 1, 0, 1, 1.000001, 0},
                                {0, 0, 0, 1e-21, 0, 0, 0, 1, 0, 1, 1, 0},
                                {0, 0, 0, 1, 0, 0, 5, 5, 5, 5, 5, 5},
                                {1e3, -2e3, 5e2, -4e3, 1e3, 2e3, 1e-3, 2e-3, -1e-3, 7, -8, 9},
                                {0, 0, 0, 1e-8, 0, 0, 0, 0, 1, 1e-8, 1e-8, 1},
                                {0, 0, 0, 1e-21, 0, 0, 0, 0, 1, 0, 1e20, 1},
                                {0, 0, 1, 0, 1e20, 1, 0, 0, 0, 1e-21, 0, 0}};
    for (auto& l : pairs) {
        ChVector3d pa(0, 0, 0), pb(0, 0, 0);
        double ua = 0, ub = 0;
        bool ok = utils::ClosestLinesPoints(ChVector3d(l[0], l[1], l[2]), ChVector3d(l[3], l[4], l[5]),
                                            ChVector3d(l[6], l[7], l[8]), ChVector3d(l[9], l[10], l[11]), pa, pb,
                                            ua, ub);
        std::cout << 6;
        for (double v : l)
            std::cout << ',' << v;
        std::cout << ',' << ok << ',' << pa.x() << ',' << pa.y() << ',' << pa.z() << ',' << pb.x() << ',' << pb.y()
                  << ',' << pb.z() << ',' << ua << ',' << ub << '\n';
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
