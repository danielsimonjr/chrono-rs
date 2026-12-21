#!/usr/bin/env bash
# Usage: bash core-edits.sh BUILD OUT (shared Chrono_core)
# Preserve the raw C++ duration and final interval after each edit. Reapply
# all intended durations before evaluating to avoid dividing by zero.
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
#include "chrono/geometry/ChLineBSpline.h"
#include "chrono/geometry/ChLinePath.h"
#include "chrono/geometry/ChLineSegment.h"

using namespace chrono;

int main() {
    std::cout << std::setprecision(17);
    for (bool closed : {false, true}) {
        ChLinePath path;
        path.SetClosed(closed);
        auto start = std::make_shared<ChLineSegment>(ChVector3d(-1, 1, 0), VNULL);
        std::vector<ChVector3d> points = {{0, 0, 0}, {1, 2, 1}, {2, -1, .5}, {2, 0, 0}};
        auto curve = std::make_shared<ChLineBSpline>(2, points);
        auto end = std::make_shared<ChLineSegment>(ChVector3d(2, 0, 0), ChVector3d(4, -1, .25));
        path.AddSubLine(start, .25);
        path.AddSubLine(end, .75);
        auto check = [&](int id, std::vector<double> schedule) {
            const double raw = path.GetPathDuration();
            const double last = path.GetSubLineDurationN(schedule.size() - 1);
            // The original duration setter repeatedly writes end_times[n].
            // Rebuild with AddSubLine so later intervals have valid end times
            // and no inserted piece leaves an uninitialized zero duration.
            ChLinePath rebuilt;
            rebuilt.SetClosed(closed);
            for (size_t i = 0; i < schedule.size(); ++i)
                rebuilt.AddSubLine(path.GetSubLineN(i), schedule[i]);
            path = rebuilt;
            for (int i = -1; i <= 9; ++i) {
                double t = i / 8., u = 0;
                double tol = i % 2 ? 1.e-6 : .01;
                ChVector3d target(t*3., .5, .125);
                bool ok = path.FindNearestLinePoint(target, u, .125, tol);
                std::cout << closed << ',' << id << ',' << raw << ',' << last << ',' << t
                          << ',' << path.GetPathDuration() << ',' << path.Length(4)
                          << ',' << path.GetContinuityMaxError() << ',' << u << ',' << ok;
                for (auto p : {path.Evaluate(t), path.Evaluate(u)})
                    std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
                std::cout << '\n';
            }
        };
        check(0, {.25, .75});
        path.InsertSubLine(1, curve, .5);
        check(1, {.25, .5, .75});
        path.SetSubLineDurationN(1, .25);
        check(2, {.25, .25, .75});
        path.EraseSubLine(0);
        check(3, {.25, .75});
        path.AddSubLine(start, 1.);
        check(4, {.25, .75, 1.});
        path.SetPathDuration(1.);
        check(5, {.125, .375, .5});
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/path.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/path"
"$out/path" > "$out/cpp.csv"
