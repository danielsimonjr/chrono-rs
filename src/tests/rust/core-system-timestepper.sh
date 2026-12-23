#!/usr/bin/env bash
# bash core-system-timestepper.sh BUILD OUT. ChSystem::SetTimestepperType on a ChSystemNSC without contacts, 20 steps of
# 0.01 s for each scene and type. Scene 0 is a free spinning body, scene 1 a rod (ChLinkDistance) pendulum with an
# offset anchor and scene 2 a ChLinkTSDA from the ground to an offset point. Scene 1 uses ChSolverSparseQR, the
# direct solve of the rigid world; scenes 0 and 2 keep the PSOR solver of ChSystemNSC, exact without constraints.
# Each row: scene, ChTimestepper::Type value, step, time, position, quaternion (w x y z), velocity, angular
# velocity in world axes, acceleration and angular acceleration in world axes of the moving body.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono_core build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-system-timestepper.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace chrono;
using T = ChTimestepper::Type;

int main() {
    std::cout << std::setprecision(17);
    const double dt = 0.01;
    for (int scene : {0, 1, 2}) {
        for (T type : {T::EULER_IMPLICIT_LINEARIZED, T::EULER_EXPLICIT_II, T::RUNGE_KUTTA, T::HEUN, T::LEAPFROG}) {
            if (scene == 1 && type == T::EULER_IMPLICIT_LINEARIZED)
                continue;
            ChSystemNSC sys;
            sys.SetGravitationalAcceleration({0, -9.81, 0});
            sys.SetTimestepperType(type);
            if (scene == 1)
                sys.SetSolver(chrono_types::make_shared<ChSolverSparseQR>());
            auto ground = chrono_types::make_shared<ChBody>();
            ground->SetFixed(true);
            sys.AddBody(ground);
            auto body = chrono_types::make_shared<ChBody>();
            body->SetMass(scene == 0 ? 2 : 1.5);
            body->SetInertiaXX(scene == 0 ? ChVector3d(0.4, 0.7, 1.1) : ChVector3d(0.2, 0.3, 0.4));
            body->SetPos(scene == 2 ? ChVector3d(0, -1, 0) : ChVector3d(1, 0.5, 0));
            // SetRot keeps the quaternion derivative: set the angular velocity after it.
            body->SetRot(QuatFromAngleAxis(0.3, ChVector3d(1, 2, 3).GetNormalized()));
            body->SetPosDt(scene == 0 ? ChVector3d(1, 0.5, 0) : ChVector3d(0, 0, 0.5));
            body->SetAngVelParent(ChVector3d(1.5, -2, 3));
            sys.AddBody(body);
            if (scene == 1) {
                auto rod = chrono_types::make_shared<ChLinkDistance>();
                rod->Initialize(ground, body, false, ChVector3d(0, 0, 0), body->TransformPointLocalToParent({-0.2, 0.1, 0}));
                sys.AddLink(rod);
            } else if (scene == 2) {
                auto spring = chrono_types::make_shared<ChLinkTSDA>();
                spring->Initialize(ground, body, true, ChVector3d(0, 0, 0), ChVector3d(0.1, 0, 0.05));
                spring->SetSpringCoefficient(50);
                spring->SetDampingCoefficient(0.5);
                spring->SetRestLength(0.8);
                sys.AddLink(spring);
            }
            for (int step = 1; step <= 20; ++step) {
                if (!sys.DoStepDynamics(dt))
                    throw std::runtime_error("Step failed");
                std::cout << scene << ',' << static_cast<int>(type) << ',' << step << ',' << sys.GetChTime();
                auto q = body->GetRot();
                for (const auto& v : {body->GetPos()})
                    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
                std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
                for (const auto& v : {body->GetPosDt(), body->GetAngVelParent(), body->GetPosDt2(), body->GetAngAccParent()})
                    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
                std::cout << '\n';
            }
        }
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/core-system-timestepper.csv"
