#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-body-frame.sh BUILD OUT (shared Chrono_core)
# Headerless OUT/cpp.csv from the compiled ChBodyFrame of a ChBody, one row
# per case: case, position xyz (m), rotation quaternion e0..e3, force xyz
# (N), point xyz (m), torque xyz (N m), then
#   AppliedForceLocalToWrenchParent(force, point): force xyz, torque xyz,
#   AppliedForceParentToWrenchParent(force, point): force xyz, torque xyz,
#   TransformPointLocalToParent(point), TransformPointParentToLocal(point),
#   TransformDirectionLocalToParent(force), TransformDirectionParentToLocal(force),
#   then one accumulator after AccumulateForce(local), AccumulateForce(parent),
#   AccumulateTorque(local) and AccumulateTorque(parent) with the same
#   vectors: GetAccumulatedForce xyz (world axes), GetAccumulatedTorque xyz
#   (body axes), then the same slot after EmptyAccumulator (six zeros).
# Cases cover the identity, quarter and half turns about each axis, a
# general rotation, a point at the body origin, zero force and a far body.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
compiler=$(setting CMAKE_CXX_COMPILER)
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/core-body-frame.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/probe.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>

#include "chrono/physics/ChBody.h"

using namespace chrono;

static void put(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }

int main() {
    std::cout << std::setprecision(17);
    struct Case {
        ChVector3d pos;
        ChQuaterniond rot;
        ChVector3d force, point, torque;
    };
    const double h = CH_PI_2;
    const Case cases[] = {
        {{0, 0, 0}, QUNIT, {1, 2, 3}, {0.5, -0.25, 2}, {0.1, 0.2, -0.3}},
        {{1, -2, 0.5}, QuatFromAngleX(h), {1, 2, 3}, {0.5, -0.25, 2}, {0.1, 0.2, -0.3}},
        {{1, -2, 0.5}, QuatFromAngleY(h), {-4, 0.5, 1}, {2, 1, -1}, {3, 0, 1}},
        {{1, -2, 0.5}, QuatFromAngleZ(h), {0, 0, 9.81}, {0.3, 0.3, 0.3}, {0, 0, 1}},
        {{-3, 0.25, 7}, QuatFromAngleX(CH_PI), {1, -1, 2}, {1, 1, 1}, {-2, 5, 0.5}},
        {{-3, 0.25, 7}, QuatFromAngleAxis(0.7, ChVector3d(1, 2, -2).GetNormalized()), {1.5, -2.5, 0.75},
         {-0.4, 1.1, 2.2}, {0.6, -0.9, 1.3}},
        {{2, 2, 2}, QuatFromAngleAxis(-2.3, ChVector3d(-3, 1, 4).GetNormalized()), {10, 0, -5}, {0, 0, 0},
         {1, 1, 1}},
        {{2, 2, 2}, QuatFromAngleAxis(1.1, ChVector3d(0, 1, 1).GetNormalized()), {0, 0, 0}, {3, -1, 2},
         {0, -4, 2}},
        {{1e3, -2e3, 5e2}, QuatFromAngleAxis(0.3, ChVector3d(1, 0, 1).GetNormalized()), {7, 8, 9},
         {1e3 + 1, -2e3, 5e2 - 2}, {-1, 2, -3}},
    };
    int k = 0;
    for (const auto& c : cases) {
        ChBody body;
        body.SetPos(c.pos);
        body.SetRot(c.rot);
        std::cout << k++;
        put(c.pos);
        std::cout << ',' << c.rot.e0() << ',' << c.rot.e1() << ',' << c.rot.e2() << ',' << c.rot.e3();
        put(c.force);
        put(c.point);
        put(c.torque);
        auto wl = body.AppliedForceLocalToWrenchParent(c.force, c.point);
        put(wl.force);
        put(wl.torque);
        auto wp = body.AppliedForceParentToWrenchParent(c.force, c.point);
        put(wp.force);
        put(wp.torque);
        put(body.TransformPointLocalToParent(c.point));
        put(body.TransformPointParentToLocal(c.point));
        put(body.TransformDirectionLocalToParent(c.force));
        put(body.TransformDirectionParentToLocal(c.force));
        unsigned int a = body.AddAccumulator();
        body.AccumulateForce(a, c.force, c.point, true);
        body.AccumulateForce(a, c.force, c.point, false);
        body.AccumulateTorque(a, c.torque, true);
        body.AccumulateTorque(a, c.torque, false);
        put(body.GetAccumulatedForce(a));
        put(body.GetAccumulatedTorque(a));
        body.EmptyAccumulator(a);
        put(body.GetAccumulatedForce(a));
        put(body.GetAccumulatedTorque(a));
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" > "$tmp/cpp.csv"
mv "$tmp/cpp.csv" "$out/cpp.csv"
