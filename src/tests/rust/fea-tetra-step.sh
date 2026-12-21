#!/usr/bin/env bash
# Usage: bash fea-tetra-step.sh BUILD OUT (FEA-enabled shared Chrono_core)
# OUT/cpp.csv has 64 headerless rows of 38 fields:
# step (1-based), end time, incoming internal forces[4][3], then
# (end position xyz, end velocity xyz) for each node in index order.
# Chrono evaluates the undamped forces. Integrate manually using equal
# lumped masses and semi-implicit Euler. Relax immediately before step 33.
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
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChSystemSMC.h"

using namespace chrono;
using namespace chrono::fea;

int main() {
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(VNULL);
    auto mesh = std::make_shared<ChMesh>();
    auto material = std::make_shared<ChContinuumElastic>();
    material->SetYoungModulus(400.);
    material->SetPoissonRatio(.25);
    material->SetDensity(16.);
    material->SetRayleighDampingAlpha(0.);
    material->SetRayleighDampingBeta(0.);
    const ChVector3d initial[] = {VNULL, VECT_X, VECT_Y, VECT_Z};
    std::array<std::shared_ptr<ChNodeFEAxyz>, 4> nodes;
    for (int i = 0; i < 4; ++i) {
        nodes[i] = std::make_shared<ChNodeFEAxyz>(initial[i]);
        mesh->AddNode(nodes[i]);
    }
    auto tetra = std::make_shared<ChElementTetraCorot_4>();
    tetra->SetNodes(nodes[0], nodes[1], nodes[2], nodes[3]);
    tetra->SetMaterial(material);
    mesh->AddElement(tetra);
    sys.Add(mesh);
    // Initialize B, the reference inverse and stiffness once on the unit tetrahedron.
    mesh->InitializePhase(ChPhysicsItem::InitPhase::STRUCTURE);

    // Prescribe a rigid rotation about Z after constructing the element.
    nodes[1]->SetPos({.8, .6, 0.});
    nodes[2]->SetPos({-.6, .8, 0.});
    const ChVector3d load(1., 2., -.5);
    const double mass = tetra->GetVolume() * material->GetDensity() / 4.;
    constexpr double dt = 1./512.;
    std::cout << std::setprecision(17);
    for (int step = 1; step <= 64; ++step) {
        if (step == 33)
            mesh->Relax();
        tetra->Update();
        ChVectorDynamic<> force(12);
        tetra->ComputeInternalForces(force);
        if (!force.allFinite() || (step == 1 && force.norm() > 1e-10) ||
            (step == 33 && force.norm() < 1.))
            throw std::runtime_error("Unexpected corotational force");

        std::cout << step << ',' << step * dt;
        for (int i = 0; i < 12; ++i)
            std::cout << ',' << force(i);

        ChVector3d momentum = VNULL;
        for (int i = 0; i < 4; ++i) {
            auto& node = nodes[i];
            ChVector3d total(force(3*i), force(3*i+1), force(3*i+2));
            if (i == 3)
                total += load;
            node->SetPosDt(node->GetPosDt() + dt * (total / mass));
            node->SetPos(node->GetPos() + dt * node->GetPosDt());
            momentum += mass * node->GetPosDt();
            for (const auto& v : {node->GetPos(), node->GetPosDt()})
                std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
        }
        // Relax clears the velocities, so only subsequent load impulses count.
        const double elapsed = (step <= 32 ? step : step - 32) * dt;
        if (!((momentum - elapsed * load).Length() < 1e-11))
            throw std::runtime_error("Unexpected net impulse");
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/tetra.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/tetra"
"$out/tetra" > "$out/cpp.csv"
