#!/usr/bin/env bash
# Usage: bash loads-body-torque.sh BUILD OUT
# ChLoadBodyBodyTorque (torque (0.3, -0.2, 0.5) N m) between two free bodies without gravity, stepped as compiled:
# body A (mass 2, inertia 0.2, 0.3, 0.4, angular velocity (0.2, 0.1, -0.3)) and body B (mass 3, inertia 0.5, 0.4,
# 0.3) turned by 0.6 rad about (1, 1, 1) when the load is made and spinning at (1, -0.5, 2) rad/s. Scene 0 local
# torque, 1 world torque; scenes 2 and 3 repeat them with B turned by a further 0.4 rad about Y after the load is
# made (ChLoadBodyBody keeps the frame of B at construction: ChLoadsBody.cpp:304, :333, :385). Linearized implicit
# Euler with PSOR, 100 steps of 5 ms.
# Headerless cpp.csv, one row per step: scene, step, time, then for A and B the rotation (w, x, y, z) and the world
# angular velocity, with 17 significant digits.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/loads-body-torque.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iomanip>
#include <iostream>

using namespace chrono;

void run(int scene) {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::PSOR);
    auto a = chrono_types::make_shared<ChBody>();
    a->SetMass(2);
    a->SetInertiaXX({0.2, 0.3, 0.4});
    sys.AddBody(a);
    auto b = chrono_types::make_shared<ChBody>();
    b->SetMass(3);
    b->SetInertiaXX({0.5, 0.4, 0.3});
    b->SetPos({1, 0, 0});
    b->SetRot(QuatFromAngleAxis(0.6, ChVector3d(1, 1, 1).GetNormalized()));
    sys.AddBody(b);
    auto container = chrono_types::make_shared<ChLoadContainer>();
    sys.Add(container);
    container->Add(chrono_types::make_shared<ChLoadBodyBodyTorque>(a, b, ChVector3d(0.3, -0.2, 0.5), scene % 2 == 0));
    if (scene >= 2)
        b->SetRot(QuatFromAngleAxis(0.4, ChVector3d(0, 1, 0)) * b->GetRot());
    a->SetAngVelParent({0.2, 0.1, -0.3});
    b->SetAngVelParent({1, -0.5, 2});
    for (int k = 1; k <= 100; ++k) {
        if (!sys.DoStepDynamics(5e-3))
            throw std::runtime_error("integration failed");
        std::cout << scene << ',' << k << ',' << sys.GetChTime();
        for (auto body : {a, b}) {
            const ChQuaterniond q = body->GetRot();
            const ChVector3d w = body->GetAngVelParent();
            std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << ',' << w.x() << ','
                      << w.y() << ',' << w.z();
        }
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int scene = 0; scene < 4; scene++)
        run(scene);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
