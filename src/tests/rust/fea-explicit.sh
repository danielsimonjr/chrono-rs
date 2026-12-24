#!/usr/bin/env bash
# Usage: bash fea-explicit.sh BUILD OUT (FEA-enabled shared Chrono_core)
# OUT/cpp.csv has no header. Columns: method, step, time, x1[3], v1[3], x2[3], v2[3].
# Methods 0..3: semi-implicit Euler, second-order-system explicit Euler, Heun, RK4.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/explicit.cpp" <<'CPP'
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

#include "chrono/fea/ChElementBar.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChSolverLumped.h"
#include "chrono/timestepper/ChTimestepperExplicit.h"

using namespace chrono;
using namespace chrono::fea;

void run(int method) {
    ChSystemSMC sys;
    sys.SetNumThreads(1, 1, 1);
    sys.SetGravitationalAcceleration(VNULL);
    switch (method) {
        case 0: sys.SetTimestepper(std::make_shared<ChTimestepperEulerSemiImplicit>(&sys)); break;
        case 1: sys.SetTimestepper(std::make_shared<ChTimestepperEulerExplicitIIorder>(&sys)); break;
        case 2: sys.SetTimestepper(std::make_shared<ChTimestepperHeun>(&sys)); break;
        case 3: sys.SetTimestepper(std::make_shared<ChTimestepperRungeKutta>(&sys)); break;
    }
    auto solver = std::make_shared<ChSolverLumped>();
    sys.SetSolver(solver);

    auto mesh = std::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    std::array<std::shared_ptr<ChNodeFEAxyz>, 3> nodes;
    for (int i = 0; i < 3; ++i) {
        nodes[i] = std::make_shared<ChNodeFEAxyz>(ChVector3d(i, 0., 0.));
        nodes[i]->SetMass(0.);
        mesh->AddNode(nodes[i]);
    }
    nodes[0]->SetFixed(true);
    const ChVector3d load(1., 2., -.5);
    nodes[2]->SetForce(load);
    for (int i = 0; i < 2; ++i) {
        auto bar = std::make_shared<ChElementBar>();
        bar->SetNodes(nodes[i], nodes[i+1]);
        bar->SetArea(.25);
        bar->SetDensity(16.);
        bar->SetYoungModulus(400.);
        bar->SetRayleighDamping(1./64.);
        mesh->AddElement(bar);
    }
    sys.Add(mesh);

    constexpr double dt = 1./128.;
    for (int step = 1; step <= 128; ++step) {
        if (!sys.DoStepDynamics(dt) || sys.GetChTime() != step * dt || nodes[0]->GetPos().Length() != 0.)
            throw std::runtime_error("Unexpected step, time or anchor position");
        if (step == 1) {
            // Each bar adds 2 kg to each of its end nodes.
            if (solver->diagonal_M.size() != 6)
                throw std::runtime_error("Unexpected active DOF count");
            for (int k = 0; k < 6; ++k)
                if (solver->diagonal_M(k) != (k < 3 ? 4. : 2.))
                    throw std::runtime_error("Unexpected lumped mass");
            if (method < 2) {
                const auto v = load * (dt / 2.);
                const auto x = ChVector3d(2., 0., 0.) + (method == 0 ? dt * v : VNULL);
                if ((nodes[2]->GetPosDt() - v).Length() > 1e-14 || (nodes[2]->GetPos() - x).Length() > 1e-14)
                    throw std::runtime_error("Unexpected first Euler update");
            }
        }
        std::cout << method << ',' << step << ',' << sys.GetChTime();
        for (int i : {1, 2}) {
            for (const auto& v : {nodes[i]->GetPos(), nodes[i]->GetPosDt()}) {
                if (!std::isfinite(v.Length()))
                    throw std::runtime_error("Non-finite nodal state");
                std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
            }
        }
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int method = 0; method < 4; ++method)
        run(method);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/explicit.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/explicit"
"$out/explicit" > "$out/cpp.csv"
