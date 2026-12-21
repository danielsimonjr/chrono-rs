#!/usr/bin/env bash
# Usage: bash fea-dynamic-links.sh BUILD OUT (FEA-enabled shared Chrono_core)
# OUT/cpp.csv has 32 headerless rows of 23 fields. Step (1-based), time,
# then end position xyz and velocity xyz for each of tips 3 and 7,
# link force on tip 3 xyz, incoming tetrahedral internal forces on tips 3 and 7.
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
#include "chrono/fea/ChLinkNodeNode.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"

using namespace chrono;
using namespace chrono::fea;

int main() {
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(VNULL);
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
    // Unit tetrahedra on opposite sides of coincident, separately numbered tips.
    const ChVector3d initial[] = {VNULL, VECT_X, VECT_Y, VECT_Z,
                                  {0., 0., 2.}, {-1., 0., 2.}, {0., 1., 2.}, VECT_Z};
    std::array<std::shared_ptr<ChNodeFEAxyz>, 8> nodes;
    for (int i = 0; i < 8; ++i) {
        nodes[i] = std::make_shared<ChNodeFEAxyz>(initial[i]);
        nodes[i]->SetFixed(i % 4 != 3);
        nodes[i]->SetMass(0.);
        mesh->AddNode(nodes[i]);
    }
    std::array<std::shared_ptr<ChElementTetraCorot_4>, 2> elements;
    for (int i = 0; i < 2; ++i) {
        const int j = 4 * i;
        elements[i] = std::make_shared<ChElementTetraCorot_4>();
        elements[i]->SetNodes(nodes[j], nodes[j+1], nodes[j+2], nodes[j+3]);
        elements[i]->SetMaterial(material);
        mesh->AddElement(elements[i]);
    }
    sys.Add(mesh);
    auto link = std::make_shared<ChLinkNodeNode>();
    if (!link->Initialize(nodes[3], nodes[7]))
        throw std::runtime_error("Tip attachment failed");
    sys.AddLink(link);
    mesh->InitializePhase(ChPhysicsItem::InitPhase::STRUCTURE);
    const ChVector3d load(1., 2., -.5);
    nodes[3]->SetForce(load);
    constexpr double dt = 1. / 128.;
    constexpr double mass = 16. / 24.;
    std::cout << std::setprecision(17);
    for (int step = 1; step <= 32; ++step) {
        std::array<ChVector3d, 2> velocity, internal;
        std::array<ChMatrixDynamic<>, 2> H;
        for (int i = 0; i < 2; ++i) {
            velocity[i] = nodes[4*i+3]->GetPosDt();
            elements[i]->Update();
            ChVectorDynamic<> force(12);
            elements[i]->ComputeInternalForces(force);
            internal[i] = ChVector3d(force(9), force(10), force(11));
            H[i].resize(12, 12);
            elements[i]->ComputeKRMmatricesGlobal(H[i], dt * dt, dt, 1.);
        }
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Implicit step failed");
        const auto reaction = link->GetReactionOnNode1();
        if (!((nodes[3]->GetPos() - nodes[7]->GetPos()).Length() < 1e-13 &&
              (nodes[3]->GetPosDt() - nodes[7]->GetPosDt()).Length() < 1e-12))
            throw std::runtime_error("Link closure failed");
        // Both implicit tip equations must balance with opposite link reactions.
        for (int i = 0; i < 2; ++i) {
            const auto next = nodes[4*i+3]->GetPosDt();
            const auto rhs = mass * velocity[i] + dt * (internal[i] + (i == 0 ? load + reaction : -reaction));
            if (!((ChVector3d(H[i].block<3,3>(9,9) * next.eigen()) - rhs).Length() < 1e-12))
                throw std::runtime_error("Tip force imbalance");
        }
        std::cout << step << ',' << sys.GetChTime();
        for (const auto& v : {nodes[3]->GetPos(), nodes[3]->GetPosDt(), nodes[7]->GetPos(),
                              nodes[7]->GetPosDt(), reaction, internal[0], internal[1]})
            std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/tetra.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/tetra"
"$out/tetra" > "$out/cpp.csv"
