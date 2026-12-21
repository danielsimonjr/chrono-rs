#!/usr/bin/env bash
# Usage: bash fea-gravity.sh BUILD OUT (FEA-enabled shared Chrono_core)
# OUT/cpp.csv has 64 headerless rows of 39 fields. Automatic mesh gravity
# (1 then 0, fresh systems), step (1-based), time, then position xyz and
# velocity xyz for each node in insertion order.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/tetra.cpp" <<'CPP'
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChElementBar.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"

using namespace chrono;
using namespace chrono::fea;

void run(bool automatic) {
    ChSystemSMC sys;
    const ChVector3d gravity(0., 0., -9.81);
    sys.SetGravitationalAcceleration(gravity);
    sys.SetNumThreads(1, 1, 1);
    sys.SetTimestepper(std::make_shared<ChTimestepperEulerImplicitLinearized>(&sys));
    sys.SetSolver(std::make_shared<ChSolverSparseQR>());
    auto mesh = std::make_shared<ChMesh>();
    auto material = std::make_shared<ChContinuumElastic>();
    material->SetYoungModulus(400.);
    material->SetPoissonRatio(.25);
    material->SetDensity(16.);
    material->SetRayleighDampingAlpha(0.);
    material->SetRayleighDampingBeta(0.);
    mesh->SetAutomaticGravity(automatic);
    const ChVector3d initial[] = {VNULL, VECT_X, {3., 0., 0.}, {4., 0., 0.}, {3., 1., 0.}, {3., 0., 1.}};
    std::array<std::shared_ptr<ChNodeFEAxyz>, 6> nodes;
    for (int i = 0; i < 6; ++i) {
        nodes[i] = std::make_shared<ChNodeFEAxyz>(initial[i]);
        nodes[i]->SetMass(i == 0 ? 1. : i == 1 ? 3. : 0.);
        mesh->AddNode(nodes[i]);
    }
    auto bar = std::make_shared<ChElementBar>();
    bar->SetNodes(nodes[0], nodes[1]);
    bar->SetArea(.25);
    bar->SetDensity(16.);
    bar->SetYoungModulus(400.);
    bar->SetRayleighDamping(0.);
    mesh->AddElement(bar);
    auto tetra = std::make_shared<ChElementTetraCorot_4>();
    tetra->SetNodes(nodes[2], nodes[3], nodes[4], nodes[5]);
    tetra->SetMaterial(material);
    mesh->AddElement(tetra);
    sys.Add(mesh);

    constexpr double dt = 1. / 128.;
    std::cout << std::setprecision(17);
    for (int step = 1; step <= 32; ++step) {
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Implicit step failed");
        std::cout << automatic << ',' << step << ',' << sys.GetChTime();
        const auto fall = automatic ? gravity * (dt * step) : VNULL;
        // The bar adds 2 kg inertia at each end. Only its point masses contribute
        // to gravity, so the bar's center of mass accelerates at half g.
        const auto momentum = 3. * nodes[0]->GetPosDt() + 5. * nodes[1]->GetPosDt();
        if (!((momentum - 4. * fall).Length() < 1e-11))
            throw std::runtime_error("Unexpected bar momentum");
        for (int i = 0; i < 6; ++i) {
            const auto p = nodes[i]->GetPos();
            const auto v = nodes[i]->GetPosDt();
            if (i >= 2 || !automatic) {
                const auto drift = fall * (dt * (step + 1) / 2.);
                if (!((v - fall).Length() < 1e-11 && (p - initial[i] - drift).Length() < 1e-11))
                    throw std::runtime_error("Unexpected free fall");
            }
            for (const auto& state : {p, v})
                std::cout << ',' << state.x() << ',' << state.y() << ',' << state.z();
        }
        std::cout << '\n';
    }
}

int main() {
    run(true);
    run(false);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/tetra.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/tetra"
"$out/tetra" > "$out/cpp.csv"
