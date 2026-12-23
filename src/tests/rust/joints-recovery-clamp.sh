#!/usr/bin/env bash
# Usage: bash joints-recovery-clamp.sh BUILD OUT
# The recovery clamp of ChLink::IntLoadConstraint_C: with ChTimestepperEulerImplicitLinearized, ChSystem sets
# Qc_do_clamp and Qc_clamping = max_penetration_recovery_speed, 0.6 m/s by default (ChSystem.cpp:1685-1687), and
# every link limits each C/dt to it (ChLinkUniversal.cpp:284-289, ChLinkRevoluteSpherical.cpp:292, ChLinkLock.cpp:1033).
# A moving body (mass 2, inertia 0.1, 0.2, 0.3) on a fixed ground, joined at the origin, then moved off the joint by
# the offset (scene / 4 = 0: 0.01 m along x, so C/dt = 10 m/s is clamped; 1: -3e-4 m along x and 2e-4 m along z,
# below the clamp). Scene % 4: 0 ChLinkUniversal (X on the body, Y on the ground), 1 ChLinkRevoluteSpherical (revolute
# on the ground at the origin about Z, sphere on the body at (0.5, 0, 0), the body starting at (0.5, 0, 0)),
# 2 ChLinkLockPrismatic (body first, sliding along Y), 3 ChLinkLockRevolute (body first, axis Z). No gravity, PSOR
# with 2000 sweeps and tolerance zero, 3 steps of 1 ms.
# Headerless cpp.csv, one row per step: scene, step, time, body position[3], velocity[3], world angular velocity[3].
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/joints-recovery-clamp.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkRevoluteSpherical.h"
#include "chrono/physics/ChLinkUniversal.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iomanip>
#include <iostream>

using namespace chrono;

void run(int scene) {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::PSOR);
    sys.GetSolver()->AsIterative()->SetMaxIterations(2000);
    sys.GetSolver()->AsIterative()->SetTolerance(0);
    const int kind = scene % 4;
    const ChVector3d start = kind == 1 ? ChVector3d(0.5, 0, 0) : VNULL;
    auto body = chrono_types::make_shared<ChBody>();
    body->SetMass(2);
    body->SetInertiaXX({0.1, 0.2, 0.3});
    body->SetPos(start);
    sys.AddBody(body);
    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.AddBody(ground);
    if (kind == 0) {
        auto link = chrono_types::make_shared<ChLinkUniversal>();
        link->Initialize(body, ground, ChFrame<>(VNULL, QUNIT));
        sys.AddLink(link);
    } else if (kind == 1) {
        auto link = chrono_types::make_shared<ChLinkRevoluteSpherical>();
        link->Initialize(ground, body, false, VNULL, ChVector3d(0, 0, 1), start);
        sys.AddLink(link);
    } else if (kind == 2) {
        auto link = chrono_types::make_shared<ChLinkLockPrismatic>();
        link->Initialize(body, ground, ChFrame<>(VNULL, QuatFromAngleX(-CH_PI_2)));
        sys.AddLink(link);
    } else {
        auto link = chrono_types::make_shared<ChLinkLockRevolute>();
        link->Initialize(body, ground, ChFrame<>(VNULL, QUNIT));
        sys.AddLink(link);
    }
    const ChVector3d offset = scene < 4 ? ChVector3d(0.01, 0, 0) : ChVector3d(-3e-4, 0, 2e-4);
    body->SetPos(start + offset);
    auto vec = [](ChVector3d v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
    for (int k = 1; k <= 3; ++k) {
        if (!sys.DoStepDynamics(1e-3))
            throw std::runtime_error("integration failed");
        std::cout << scene << ',' << k << ',' << sys.GetChTime();
        vec(body->GetPos());
        vec(body->GetPosDt());
        vec(body->GetAngVelParent());
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int i = 0; i < 8; i++)
        run(i);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
