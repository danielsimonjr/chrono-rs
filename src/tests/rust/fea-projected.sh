#!/usr/bin/env bash
# Usage: bash fea-projected.sh BUILD OUT (FEA-enabled shared Chrono_core)
# OUT/cpp.csv has no header. Columns: method, step, time, x1[3], v1[3], x2[3], v2[3], x3[3], v3[3], reaction on node 1[3].
# Methods 0..3: semi-implicit Euler, second-order-system explicit Euler, Heun, RK4.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/projected.cpp" <<'CPP'
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

#include "chrono/fea/ChElementBar.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChLinkNodeNode.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChSolverLumpedPSOR.h"
#include "chrono/timestepper/ChTimestepperExplicit.h"

using namespace chrono;
using namespace chrono::fea;

void run(int method) {
    ChSystemSMC sys;
    sys.SetNumThreads(1, 1, 1);
    sys.SetGravitationalAcceleration(VNULL);
    std::shared_ptr<ChTimestepperExplicit> integrator;
    switch (method) {
        case 0: integrator = std::make_shared<ChTimestepperEulerSemiImplicit>(&sys); break;
        case 1: integrator = std::make_shared<ChTimestepperEulerExplicitIIorder>(&sys); break;
        case 2: integrator = std::make_shared<ChTimestepperHeun>(&sys); break;
        case 3: integrator = std::make_shared<ChTimestepperRungeKutta>(&sys); break;
    }
    auto projected = std::make_shared<ChTimestepperExplicitProjected>(&sys, integrator);
    projected->SetStabilizationFactor(.75);
    projected->SetMaxPenetrationRecoverySpeed(1./256.);
    sys.SetTimestepper(projected);
    auto solver = std::make_shared<ChSolverLumpedPSOR>();
    solver->SetMaxIterations(4);
    solver->SetTolerance(0.);
    solver->EnableWarmStart(false);
    sys.SetSolver(solver);

    auto mesh = std::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    std::array<std::shared_ptr<ChNodeFEAxyz>, 4> nodes;
    const double x[] = {0., 1., 1., 2.};
    for (int i = 0; i < 4; ++i) {
        nodes[i] = std::make_shared<ChNodeFEAxyz>(ChVector3d(x[i], 0., 0.));
        nodes[i]->SetMass(0.);
        mesh->AddNode(nodes[i]);
    }
    nodes[0]->SetFixed(true);
    const ChVector3d load(1., 2., -.5);
    nodes[2]->SetForce(load);
    for (int i = 0; i < 4; i += 2) {
        auto bar = std::make_shared<ChElementBar>();
        bar->SetNodes(nodes[i], nodes[i+1]);
        bar->SetArea(.25);
        bar->SetDensity(i == 0 ? 16. : 32.);
        bar->SetYoungModulus(400.);
        bar->SetRayleighDamping(1./64.);
        mesh->AddElement(bar);
    }
    sys.Add(mesh);
    auto link = std::make_shared<ChLinkNodeNode>();
    if (!link->Initialize(nodes[1], nodes[2]))
        throw std::runtime_error("Could not join bar ends");
    sys.AddLink(link);

    constexpr double dt = 1./128.;
    for (int step = 1; step <= 128; ++step) {
        if (!sys.DoStepDynamics(dt) || sys.GetChTime() != step * dt || nodes[0]->GetPos().Length() != 0.)
            throw std::runtime_error("Unexpected step, time or anchor position");
        const auto reaction = link->GetReactionOnNode1();
        if (!std::isfinite(reaction.Length()) || solver->GetIterations() != 4)
            throw std::runtime_error("Invalid projection result");
        if (step == 1) {
            // Each free node receives half the mass of its own bar.
            if (solver->diagonal_M.size() != 9)
                throw std::runtime_error("Unexpected active DOF count");
            for (int k = 0; k < 9; ++k)
                if (solver->diagonal_M(k) != (k < 3 ? 2. : 4.))
                    throw std::runtime_error("Unexpected lumped mass");
            if (reaction.Length() == 0. || (2. * nodes[1]->GetPosDt() - dt * reaction).Length() > 1e-12)
                throw std::runtime_error("Unexpected initial projection impulse");
        }
        std::cout << method << ',' << step << ',' << sys.GetChTime();
        for (int i : {1, 2, 3}) {
            for (const auto& v : {nodes[i]->GetPos(), nodes[i]->GetPosDt()}) {
                if (!std::isfinite(v.Length()))
                    throw std::runtime_error("Non-finite nodal state");
                std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
            }
        }
        std::cout << ',' << reaction.x() << ',' << reaction.y() << ',' << reaction.z() << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int method = 0; method < 4; ++method)
        run(method);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/projected.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/projected"
"$out/projected" > "$out/cpp.csv"
