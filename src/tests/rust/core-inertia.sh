#!/usr/bin/env bash
# Usage: bash core-inertia.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv: 3 assemblies x 16 steps, 39 fields. Number of components,
# step (1-based), mass, initial COM xyz, central and reference tensors,
# principal moments, position, velocity, world angular velocity and
# acceleration, updated world central tensor. Tensor order xx yy zz xy xz yz.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
compiler=$(setting CMAKE_CXX_COMPILER)
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/core-inertia.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/probe.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChMassProperties.h"
#include "chrono/physics/ChSystemSMC.h"

using namespace chrono;

void field(double x) {
    if (!std::isfinite(x))
        throw std::runtime_error("Non-finite inertia or body state");
    std::cout << ',' << x;
}
void emit(const ChVector3d& v) {
    field(v.x());
    field(v.y());
    field(v.z());
}
void emit(const ChMatrix33d& m) {
    field(m(0, 0));
    field(m(1, 1));
    field(m(2, 2));
    field(m(0, 1));
    field(m(0, 2));
    field(m(1, 2));
}

void trial(int count) {
    CompositeInertia composite;
    auto add = [&](double mass, ChVector3d center, ChQuaterniond rotation, ChVector3d diagonal,
                   ChVector3d products, bool hole = false) {
        ChMassProperties part(mass, center, diagonal, products);
        composite.AddComponent(ChFramed(part.com, rotation), part.mass, part.inertia, hole);
    };
    add(6, {.5, -.75, 1.25}, {.8, .36, .48, 0}, {3, 4, 5}, {.25, -.5, .375});
    if (count >= 2)
        add(2, {-.5, 1, .25}, {.5, .5, -.5, .5}, {.75, .9375, 1.125}, {-.0625, .125, -.03125});
    if (count >= 3)
        add(.25, {.625, -.5, 1.125}, {.6, 0, 0, .8}, {4./256, 5./256, 6./256},
            {1./1024, -2./1024, 3./1024}, true);

    const auto inertia = composite.GetInertia();
    ChVector3d moments;
    ChMatrix33d axes;
    ChInertiaUtils::PrincipalInertia(inertia, moments, axes);
    ChSystemSMC system;
    system.SetGravitationalAcceleration(VNULL);
    auto body = std::make_shared<ChBody>();
    body->SetMass(composite.GetMass());
    body->SetPos(composite.GetCOM());
    // The C++ body integrates the full tensor in the original reference axes.
    body->SetInertia(inertia);
    system.AddBody(body);
    const auto accumulator = body->AddAccumulator();
    const ChVector3d force(4, -3, 2);
    const ChVector3d offset(.5, .25, -.75);
    constexpr double dt = 1./128;
    for (int step = 1; step <= 16; ++step) {
        body->EmptyAccumulator(accumulator);
        body->AccumulateForce(accumulator, force, body->GetPos() + offset, false);
        if (!system.DoStepDynamics(dt))
            throw std::runtime_error("Integration failed");
        if (step == 1 && (inertia * body->GetAngAccParent() - offset.Cross(force)).Length() > 1e-11)
            throw std::runtime_error("Initial torque mismatch");
        std::cout << count << ',' << step;
        field(composite.GetMass());
        emit(composite.GetCOM());
        emit(inertia);
        emit(composite.GetInertiaReference());
        emit(moments);
        emit(body->GetPos());
        emit(body->GetPosDt());
        emit(body->GetAngVelParent());
        emit(body->GetAngAccParent());
        emit(ChInertiaUtils::RotateInertia(inertia, body->GetRotMat()));
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int count = 1; count <= 3; ++count)
        trial(count);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" > "$tmp/cpp.csv"
mv "$tmp/cpp.csv" "$out/cpp.csv"
