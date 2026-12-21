#!/usr/bin/env bash
# Usage: bash core-path.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv: closed,scaled,t,duration,length,maxGap,position xyz,tangent xyz.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/path.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include "chrono/geometry/ChLineArc.h"
#include "chrono/geometry/ChLinePath.h"
#include "chrono/geometry/ChLineSegment.h"

using namespace chrono;

int main() {
    std::cout << std::setprecision(17);
    for (bool closed : {false, true}) {
        ChLinePath path;
        path.SetClosed(closed);
        path.AddSubLine(std::make_shared<ChLineSegment>(VNULL, ChVector3d(1, 2.56, 4.92)), .5);
        const ChCoordsysd frame(ChVector3d(1, 2, 3), ChQuaterniond(.8, .6, 0, 0));
        path.AddSubLine(std::make_shared<ChLineArc>(frame, 2, CH_PI / 2, 0, true), 1.5);
        // Gap at this join makes it possible to distinguish the two endpoints.
        path.AddSubLine(std::make_shared<ChLineSegment>(ChVector3d(3.25, 2, 3), VECT_X), 1.);
        path.AddSubLine(std::make_shared<ChLineArc>(ChCoordsysd(VNULL, QUNIT), 1, 0, CH_PI / 2, false), 1.);
        for (bool scaled : {false, true}) {
            if (scaled)
                path.SetPathDuration(1.);
            for (double fraction : {-1.25, -.125, 0., .0625, .125, .25, .375, .5, .500001, .625,
                                     .75, .875, 1., 1.125, 2.25}) {
                const double t = fraction * path.GetPathDuration();
                std::cout << closed << ',' << scaled << ',' << t << ',' << path.GetPathDuration()
                          << ',' << path.Length(1) << ',' << path.GetContinuityMaxError();
                for (const auto& p : {path.Evaluate(t), path.GetTangent(t)})
                    std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
                std::cout << '\n';
            }
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/path.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/path"
"$out/path" > "$out/cpp.csv"
