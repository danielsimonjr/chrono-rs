#!/usr/bin/env bash
# Usage: bash fea-dynamic-face.sh BUILD OUT (FEA-enabled shared Chrono_core)
# OUT/cpp.csv has 32 headerless rows of 26 fields. Step (1-based), end time,
# position xyz and velocity xyz of nodes 1, 3 and 4 (in this order), then
# GetReactionOnNode() xyz and physical constraint force on point 4 xyz.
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
#include "chrono/fea/ChLinkNodeFace.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"

using namespace chrono;
using namespace chrono::fea;

int main() {
    constexpr double offset = .125;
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
    const ChVector3d initial[] = {VNULL, VECT_X, VECT_Y, VECT_Z, {.25, -offset, .5}};
    std::array<std::shared_ptr<ChNodeFEAxyz>, 5> nodes;
    for (int i = 0; i < 5; ++i) {
        nodes[i] = std::make_shared<ChNodeFEAxyz>(initial[i]);
        nodes[i]->SetFixed(i == 0 || i == 2);
        nodes[i]->SetMass(i == 4 ? 2. : 0.);
        mesh->AddNode(nodes[i]);
    }
    auto tetra = std::make_shared<ChElementTetraCorot_4>();
    tetra->SetNodes(nodes[0], nodes[1], nodes[2], nodes[3]);
    tetra->SetMaterial(material);
    mesh->AddElement(tetra);
    sys.Add(mesh);
    // Initialize B, the reference inverse and stiffness once on the unit tetrahedron.
    mesh->InitializePhase(ChPhysicsItem::InitPhase::STRUCTURE);

    // Initialize at the intended area coordinates. SetAreaCoords updates
    // s2 and s3 but the current Chrono implementation keeps the original s1.
    auto link = std::make_shared<ChLinkNodeFace>();
    link->Initialize(nodes[4], nodes[0], nodes[1], nodes[3]);
    link->SetAreaCoords(.25, .5);
    link->SetOffset(offset);
    sys.AddLink(link);
    constexpr double dt = 1. / 128.;
    const ChVector3d load(1., 2., -.5);
    nodes[4]->SetForce(load);
    std::cout << std::setprecision(17);
    for (int step = 1; step <= 32; ++step) {
        const auto a = nodes[1]->GetPos();
        const auto b = nodes[3]->GetPos();
        const auto cross = Vcross(a, b);
        const auto normal = cross.GetNormalized();
        const auto gap = nodes[4]->GetPos() - .25 * a - .5 * b - offset * normal;
        const auto velocity = nodes[4]->GetPosDt();
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Implicit step failed");

        const auto reaction = link->GetReactionOnNode();
        ChVectorDynamic<> lambda(3);
        link->IntStateGatherReactions(0, lambda);
        const ChVector3d physical(lambda(0), lambda(1), lambda(2));
        const auto impulse = 2. * (nodes[4]->GetPosDt() - velocity);
        if (reaction != -physical || !((impulse - dt * (load + physical)).Length() < 1e-12))
            throw std::runtime_error("Point momentum imbalance");

        // Verify the linearized offset constraint including the changing normal.
        const auto va = nodes[1]->GetPosDt();
        const auto vb = nodes[3]->GetPosDt();
        const auto dc = Vcross(va, b) + Vcross(a, vb);
        const auto dn = (dc - normal * Vdot(normal, dc)) / cross.Length();
        const auto target = .25 * va + .5 * vb + offset * dn;
        if (!((gap + dt * (nodes[4]->GetPosDt() - target)).Length() < 1e-12))
            throw std::runtime_error("Linearized face constraint failed");

        std::cout << step << ',' << sys.GetChTime();
        for (const auto& v : {nodes[1]->GetPos(), va, nodes[3]->GetPos(), vb, nodes[4]->GetPos(),
                              nodes[4]->GetPosDt(), reaction, physical})
            std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/tetra.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/tetra"
"$out/tetra" > "$out/cpp.csv"
