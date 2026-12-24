#!/usr/bin/env bash
# Usage: bash curve-segment.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv: projection target, sampled line, path duration, closed, sample count, mean, maximum.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/curve-segment.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/distance.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include "chrono/geometry/ChLineBSpline.h"
#include "chrono/geometry/ChLineNurbs.h"
#include "chrono/geometry/ChLinePath.h"
#include "chrono/geometry/ChLineSegment.h"

using namespace chrono;

int main() {
    std::cout << std::setprecision(17);
    ChLineSegment unit(VNULL, VECT_X);
    ChLineSegment part({0.25,0,0}, {0.75,0,0});
    ChLineSegment point(VECT_Y, VECT_Y);
    ChLinePath path;
    ChVector3d joint(0.375, 0.125, 0.25);
    path.AddSubLine(std::make_shared<ChLineSegment>(VNULL, joint), 0.25);
    path.AddSubLine(std::make_shared<ChLineSegment>(joint, VECT_X), 0.75);
    ChLineBSpline spline(2, {{-.125,0,.25}, {.625,-.25,.375}, {1,.125,0}, {1.25,.375,.5}});
    ChVectorDynamic<> weights(3);
    weights << 1., std::sqrt(.5), 1.;
    ChLineNurbs arc(2, {{1,0,0}, {1,1,0}, {0,1,0}}, nullptr, &weights);
    const ChLine* curves[] = {&unit, &part, &point, &path, &spline, &arc};
    auto emit = [&](int target, int source) {
        for (int samples : {1, 6, 8, 10, 19, 32}) {
            const double mean = curves[target]->CurveSegmentDist(curves[source], samples);
            const double maximum = curves[target]->CurveSegmentDistMax(curves[source], samples);
            if (!std::isfinite(mean) || !std::isfinite(maximum))
                throw std::runtime_error("Nonfinite directed distance");
            std::cout << target << ',' << source << ',' << path.GetPathDuration() << ',' << path.IsClosed()
                      << ',' << samples << ',' << mean << ',' << maximum << '\n';
        }
    };
    for (int id : {1, 2, 3, 4, 5}) {
        emit(0, id);
        emit(id, 0);
    }
    emit(2, 2);
    emit(4, 5);
    emit(5, 4);
    for (double duration : {2., 0.5}) {
        path.SetPathDuration(duration);
        for (bool closed : {false, true}) {
            path.SetClosed(closed);
            emit(3, 5);
            emit(5, 3);
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/distance.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/distance"
"$tmp/distance" > "$out/cpp.csv"
