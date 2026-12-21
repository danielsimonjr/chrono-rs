#!/usr/bin/env bash
# Usage: bash irrlicht-paths.sh BUILD OUT
# Reuse the original demo's dynamics setup, replacing the graphics loop.
# cpp.csv: step, time; wheel / spline follower / trajectory follower each
# have absolute pos3, quaternion WXYZ, marker xyz, pixel xy and depth.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
demo="$root/src/demos/irrlicht/demo_IRR_paths.cpp"
cat >"$out/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChLinkLockTrajectory.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/geometry/ChLinePath.h"
#include "chrono/geometry/ChLineSegment.h"
#include "chrono/geometry/ChLineArc.h"
#include "chrono/assets/ChVisualShapeLine.h"
#include "chrono/functions/ChFunctionRamp.h"
using namespace chrono;

// Analytic RH perspective equivalent to ChIrrCamera's Y-up default,
// AddCamera((0,4,-6)) and 800x600 viewport. No native window or GPU.
void track(const ChBody& body, ChVector3d local) {
    auto p = body.GetPos();
    auto q = body.GetRot();
    auto m = body.TransformPointLocalToParent(local);
    auto d = m - ChVector3d(0, 4, -6);
    auto z = (4*d.y() - 6*d.z()) / std::sqrt(52.);
    auto y = (6*d.y() + 4*d.z()) / std::sqrt(52.);
    auto pixels = 300. / std::tan(double(float(CH_PI)/2.5f) / 2.);
    std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z()
              << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3()
              << ',' << m.x() << ',' << m.y() << ',' << m.z()
              << ',' << 400 - pixels*d.x()/(-z) << ',' << 300 - pixels*y/(-z) << ',' << -z;
}

int main() {
CPP
sed -n '/^    ChSystemNSC sys;/,/^    sys.Add(glyphconstraint);/p' "$demo" >> "$out/reference.cpp"
cat >>"$out/reference.cpp" <<'CPP'
    std::cout << std::setprecision(17);
    for (int step = 0; step <= 100; ++step) {
        std::cout << step << ',' << sys.GetChTime();
        track(*wheel, {.5,-.5,0});
        track(*pendulum2, {0,.5,0});
        track(*pendulum, {0,.5,0});
        std::cout << '\n';
        if (step < 100) sys.DoStepDynamics(.01);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$out/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/reference"
"$out/reference" > "$out/cpp.csv"
