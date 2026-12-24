#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-squad.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv: case, s, signed quaternion wxyz, local angular velocity
# xyz and local angular acceleration xyz. Time in seconds and angles in radians.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/squad.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>
#include "chrono/functions/ChFunctionRotationSQUAD.h"
#include "chrono/functions/ChFunctionRamp.h"

using namespace chrono;

int main() {
    std::cout << std::setprecision(17);
    const std::vector<ChQuaternion<>> controls = {
        {1.,0.,0.,0.}, {.8,.6,0.,0.}, {.5,.5,.5,-.5}, {-.6,0.,.8,0.}, {.8,0.,0.,-.6}
    };
    ChVectorDynamic<> knots(5), line(2), seam(3);
    knots << -2.,-1.,0.,2.,3.;
    // ComputeKnotUniform in this checkout requires at least four knots.
    line << 0., 1.;
    seam << 0., .5, 1.;
    for (int id = 0; id < 5; ++id) {
        auto rotations = controls;
        if (id == 0)
            rotations = {{1.,0.,0.,0.}, {-.6,0.,0.,.8}};
        if (id == 4)
            rotations = {{.8,.6,0.,0.}, {-.8,-.6,0.,0.}, {.8,0.,.6,0.}};
        ChFunctionRotationSQUAD curve(rotations, id == 0 ? &line : id == 2 ? &knots : id == 4 ? &seam : nullptr);
        if (id == 2)
            curve.SetSpaceFunction(std::make_shared<ChFunctionRamp>(-.25, 1.5));
        if (id == 3)
            curve.SetClosed(true);
        for (double s : {-.125, 0., .125, .25, .375, .49995, .5, .625, .75, .875, 1., 1.125}) {
            const auto q = curve.GetQuat(s);
            const auto v = curve.GetAngVel(s);
            const auto a = curve.GetAngAcc(s);
            if (!(std::abs(q.Length()-1.) < 1e-12 && std::isfinite(v.Length()) && std::isfinite(a.Length())))
                throw std::runtime_error("Invalid rotation sample");
            std::cout << id << ',' << s << ',' << q.e0() << ',' << q.e1() << ',' << q.e2()
                      << ',' << q.e3() << ',' << v.x() << ',' << v.y() << ',' << v.z()
                      << ',' << a.x() << ',' << a.y() << ',' << a.z() << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/squad.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/squad"
"$out/squad" > "$out/cpp.csv"
