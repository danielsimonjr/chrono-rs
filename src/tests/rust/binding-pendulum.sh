#!/usr/bin/env bash
# bash binding-pendulum.sh BUILD OUT. Both LinkLock pendulums in
# utest_JOINT_revolute.cpp, sampled every 10 ms. Each row contains
# scene, time, COM position and velocity in world axes.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono_core build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/binding-pendulum.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkLock.h"
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace chrono;

int main() {
    std::cout << std::setprecision(17);
    const double dt = 0.0005;
    for (int scene : {0, 1}) {
        ChSystemNSC sys;
        sys.SetGravitationalAcceleration({0, 0, -9.80665});
        sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
        sys.SetSolverType(ChSolver::Type::PSOR);
        sys.GetSolver()->AsIterative()->SetMaxIterations(300);
        sys.GetSolver()->AsIterative()->SetTolerance(dt * 1e-4);
        auto ground = std::make_shared<ChBody>();
        ground->SetFixed(true);
        sys.AddBody(ground);
        auto pivot = scene ? ChVector3d(1, 2, 3) : VNULL;
        auto q = QuatFromAngleX(scene ? -CH_PI_4 : -CH_PI_2);
        auto bob = std::make_shared<ChBody>();
        bob->SetPos(pivot + q.Rotate(ChVector3d(2, 0, 0)));
        bob->SetRot(q);
        bob->SetMass(1);
        bob->SetInertiaXX({0.04, 0.1, 0.1});
        sys.AddBody(bob);
        auto link = std::make_shared<ChLinkLockRevolute>();
        link->Initialize(bob, ground, ChFrame<>(pivot, q));
        sys.AddLink(link);
        for (int i = 0; i <= 10000; ++i) {
            if (i && !sys.DoStepDynamics(dt))
                throw std::runtime_error("Step failed");
            if (i % 20 == 0) {
                std::cout << scene << ',' << sys.GetChTime();
                for (const auto& v : {bob->GetPos(), bob->GetPosDt()})
                    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
                std::cout << '\n';
            }
        }
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/binding-pendulum.csv"
