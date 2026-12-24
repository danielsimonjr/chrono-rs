#!/usr/bin/env bash
# Usage: bash core-cam.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv: type,flags,law,u,baseRadius,x,y,z,pressureAngle,curvatureRadius.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/cam.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include "chrono/geometry/ChLineCam.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/functions/ChFunctionPoly23.h"

using namespace chrono;

int main() {
    std::cout << std::setprecision(17);
    ChLineCamTranslatingInline radial(2, .25);
    ChLineCamTranslatingOffset offset(2, .25, -.375);
    ChLineCamTranslatingFlat plate(2);
    ChLineCamOscillatingRoller arm(.25, 1.5, 3, .75);
    ChLineCamOscillatingFlat lever(.375, 3, .75);
    ChLineCam* cams[] = {&radial, &offset, &plate, &arm, &lever};
    std::shared_ptr<ChFunction> laws[] = {
        std::make_shared<ChFunctionSine>(.125, 2 / CH_2PI, .375, .0625),
        std::make_shared<ChFunctionPoly23>(.25, CH_PI / 2, 1.5 * CH_PI)};
    for (int type = 0; type < 5; ++type) {
        auto& cam = *cams[type];
        cam.SetOrigin(ChVector2d(.5, -1.25));
        cam.SetPhase(.3125);
        // Internal follower changes the sign of a roller radius only.
        for (int flags = 0; flags < ((type == 2 || type == 4) ? 2 : 4); ++flags) {
            cam.SetNegative(flags & 1);
            cam.SetInternal(flags & 2);
            for (int law = 0; law < 2; ++law) {
                cam.SetMotionLaw(laws[law]);
                // Include the cubic rise endpoints, where its second derivative jumps.
                for (int i = 0; i <= 8; ++i) {
                    double u = i / 8., theta, rho;
                    const auto point = cam.EvaluateCam(u, theta, rho);
                    if (!std::isfinite(point.Length()) || !std::isfinite(theta) || !std::isfinite(rho))
                        throw std::runtime_error("Invalid cam sample");
                    std::cout << type << ',' << flags << ',' << law << ',' << u << ',' << cam.GetBaseRadius()
                              << ',' << point.x() << ',' << point.y() << ',' << point.z() << ',' << theta
                              << ',' << rho << '\n';
                }
            }
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/cam.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/cam"
"$out/cam" > "$out/cpp.csv"
