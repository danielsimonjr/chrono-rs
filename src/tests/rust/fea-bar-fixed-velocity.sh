#!/usr/bin/env bash
# Usage: bash fea-bar-fixed-velocity.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv: implicit, initial tip speed, fixed x, fixed vx, tip x, tip vx, axial force.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/bar.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

#include "chrono/fea/ChElementBar.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/solver/ChSolverLumped.h"
#include "chrono/timestepper/ChTimestepperExplicit.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"

using namespace chrono;
using namespace chrono::fea;

void run(bool implicit, double speed) {
    ChSystemSMC sys;
    sys.SetNumThreads(1, 1, 1);
    sys.SetGravitationalAcceleration(VNULL);
    if (implicit) {
        sys.SetTimestepper(std::make_shared<ChTimestepperEulerImplicitLinearized>(&sys));
        sys.SetSolver(std::make_shared<ChSolverSparseLU>());
    } else {
        sys.SetTimestepper(std::make_shared<ChTimestepperEulerSemiImplicit>(&sys));
        sys.SetSolver(std::make_shared<ChSolverLumped>());
    }

    auto mesh = std::make_shared<ChMesh>();
    auto base = std::make_shared<ChNodeFEAxyz>(VNULL);
    auto tip = std::make_shared<ChNodeFEAxyz>(ChVector3d(1., 0., 0.));
    base->SetPosDt({.375, 0., 0.});
    base->SetFixed(true);
    tip->SetPosDt({speed, 0., 0.});
    mesh->AddNode(base);
    mesh->AddNode(tip);
    auto bar = std::make_shared<ChElementBar>();
    bar->SetNodes(base, tip);
    bar->SetArea(1.);
    bar->SetDensity(2.);
    bar->SetYoungModulus(64.);
    bar->SetRayleighDamping(.125);
    mesh->AddElement(bar);
    sys.Add(mesh);

    constexpr double dt = 1. / 16.;
    if (!sys.DoStepDynamics(dt))
        throw std::runtime_error("Bar step failed");
    // Lumped end mass 1 kg, axial stiffness 64 N/m and damping 8 N s/m.
    // Both methods load the incoming viscous force. Linearized Euler
    // additionally includes the damping and stiffness in its tangent.
    double v = speed + dt * 8. * (.375 - speed);
    if (implicit)
        v /= 1. + dt * 8. + dt * dt * 64.;
    double force = 64. * dt * v + 8. * (v - .375);
    if (!(base->GetPos() == VNULL && base->GetPosDt() == ChVector3d(.375, 0., 0.) &&
          std::abs(tip->GetPosDt().x() - v) < 1e-14 && std::abs(tip->GetPos().x() - (1. + dt * v)) < 1e-14 &&
          std::abs(bar->GetCurrentForce() - force) < 1e-13))
        throw std::runtime_error("Unexpected fixed-node velocity or damped bar response");
    std::cout << implicit << ',' << speed << ',' << base->GetPos().x() << ',' << base->GetPosDt().x()
              << ',' << tip->GetPos().x() << ',' << tip->GetPosDt().x() << ',' << bar->GetCurrentForce() << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    for (bool implicit : {false, true})
        for (double speed : {0., .125})
            run(implicit, speed);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/bar.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/bar"
"$out/bar" > "$out/cpp.csv"
