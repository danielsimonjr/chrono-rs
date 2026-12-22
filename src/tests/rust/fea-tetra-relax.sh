#!/usr/bin/env bash
# Usage: bash fea-tetra-relax.sh BUILD OUT (FEA-enabled shared Chrono_core)
# OUT/cpp.csv is headerless. Each row has 50 fields:
# case, phase, X0[4][3], position[4][3], strain[6], stress[6], world force[4][3].
# Vectors use xyz in node order. The two six-vectors are raw element B-matrix
# order (xx, yy, zz, xy, yz, xz), with engineering shear strain.
# Cases 0..4: stretch, quarter turn, shear, translation and a combination.
# Cases 5 and 6 invert the element: a mirror in X and an exchange of the
# positions of nodes 1 and 2. UpdateRotation negates the reflection.
# Phases 0..2: prescribed positions, same positions after Relax, further motion.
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
#include "chrono/physics/ChSystemSMC.h"

using namespace chrono;
using namespace chrono::fea;

void run(int trial) {
    ChSystemSMC sys;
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

    for (auto& node : nodes) {
        auto p = node->GetPos();
        if (trial == 0 || trial == 4)
            p.x() *= 1.125;
        if (trial == 2 || trial == 4)
            p.x() += p.y() / 4.;
        if (trial == 1 || trial == 4)
            p = ChVector3d(-p.y(), p.x(), p.z());
        if (trial == 3 || trial == 4)
            p += ChVector3d(.5, -.25, .75);
        if (trial == 5)
            p.x() = -1.125 * p.x();
        node->SetPos(p);
    }
    if (trial == 6) {
        const auto p1 = nodes[1]->GetPos();
        nodes[1]->SetPos(nodes[2]->GetPos() * 1.25);
        nodes[2]->SetPos(p1);
    }
    for (int phase = 0; phase < 3; ++phase) {
        if (phase == 1)
            mesh->Relax();
        if (phase == 2)
            nodes[3]->SetPos(nodes[3]->GetPos() + ChVector3d(.0625, -.03125, .125));
        tetra->Update();
        const auto strain = tetra->GetStrain();
        const auto stress = tetra->GetStress();
        ChVectorDynamic<> force(12);
        tetra->ComputeInternalForces(force);
        ChVector3d net = VNULL;
        for (int i = 0; i < 4; ++i)
            net += ChVector3d(force(3*i), force(3*i+1), force(3*i+2));
        if (tetra->GetVolume() != 1./6. || !strain.allFinite() || !stress.allFinite() ||
            !force.allFinite() || net.Length() > 1e-10)
            throw std::runtime_error("Invalid tetrahedron result");
        // A relaxed quarter turn still uses the original inverse for the
        // corotating frame, while the displacement subtracts the live X0.
        if (phase == 1 && trial < 5 && ((trial == 0 || trial == 3) ? force.norm() > 1e-9 : force.norm() < 1e-6))
            throw std::runtime_error("Unexpected relaxed force");

        if (trial == 1 && phase == 1 && (strain(0) != 1. || strain(1) != 1. ||
            std::abs(stress(0) - 640.) > 1e-10 || std::abs(force(0) + 640./6.) > 1e-10))
            throw std::runtime_error("Unexpected quarter-turn response");

        std::cout << trial << ',' << phase;
        auto vector = [](const ChVector3d& p) {
            std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
        };
        for (const auto& node : nodes)
            vector(node->GetX0());
        for (const auto& node : nodes)
            vector(node->GetPos());
        for (int i = 0; i < 6; ++i)
            std::cout << ',' << strain(i);
        for (int i = 0; i < 6; ++i)
            std::cout << ',' << stress(i);
        for (int i = 0; i < 12; ++i)
            std::cout << ',' << force(i);
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int trial = 0; trial < 7; ++trial)
        run(trial);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/tetra.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/tetra"
"$out/tetra" > "$out/cpp.csv"
