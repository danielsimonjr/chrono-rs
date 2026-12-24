#!/usr/bin/env bash
# Usage: bash fea-tetra-implicit.sh BUILD OUT [--damped] (FEA-enabled shared Chrono_core)
# OUT/cpp.csv has 64 headerless rows of 38 fields:
# step (1-based), end time, incoming internal forces[4][3], then
# (end position xyz, end velocity xyz) for each node in index order.
# Chrono steps a tetrahedron with fixed base nodes 0,1,2
# using linearized implicit Euler. Relax immediately before step 33.
# By default damping is zero. With --damped, internal forces include
# Rayleigh damping with mass factor 0.5 and stiffness factor 0.02.
set -euo pipefail
if (( $# > 3 )) || [[ $# == 3 && $3 != --damped ]]; then
    echo "usage: $0 BUILD OUT [--damped]" >&2
    exit 2
fi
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
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"

using namespace chrono;
using namespace chrono::fea;

int main(int argc, char**) {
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
    const double alpha = argc == 2 ? .5 : 0.;
    const double beta = argc == 2 ? .02 : 0.;
    material->SetRayleighDampingAlpha(alpha);
    material->SetRayleighDampingBeta(beta);
    const ChVector3d initial[] = {VNULL, VECT_X, VECT_Y, VECT_Z};
    std::array<std::shared_ptr<ChNodeFEAxyz>, 4> nodes;
    for (int i = 0; i < 4; ++i) {
        nodes[i] = std::make_shared<ChNodeFEAxyz>(initial[i]);
        nodes[i]->SetFixed(i < 3);
        nodes[i]->SetMass(0.);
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
    nodes[3]->SetForce(load);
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

        const auto tip = nodes[3];
        const auto p = tip->GetPos();
        const auto v = tip->GetPosDt();
        ChMatrixDynamic<> K(12, 12);
        tetra->ComputeKRMmatricesGlobal(K, 1., 0., 0.);
        ChMatrixDynamic<> H(12, 12);
        tetra->ComputeKRMmatricesGlobal(H, dt * dt, dt, 1.);
        ChMatrixDynamic<> expected = (dt * dt + dt * beta) * K;
        expected.diagonal().array() += (1. + dt * alpha) * mass;
        if (!((H - expected).norm() < 1e-12))
            throw std::runtime_error("Unexpected Rayleigh damping matrix");
        // Lateral tip motion tilts the corotating frame and couples the free axes.
        if (step == 32 && !(std::abs(K(9, 11)) > 1e-3 && std::abs(K(10, 11)) > 1e-3))
            throw std::runtime_error("Expected off-diagonal tip stiffness");
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Implicit step failed");
        // Check (M + dt R + dt^2 K) v_new = M v_old + dt F on the free tip.
        const auto next = tip->GetPosDt();
        const ChVector3d total = load + ChVector3d(force(9), force(10), force(11));
        const auto residual = ChVector3d(H.block<3,3>(9,9) * next.eigen()) - mass * v - dt * total;
        if (!(residual.Length() < 1e-11 && (tip->GetPos() - p - dt * next).Length() < 1e-13))
            throw std::runtime_error("Implicit step residual exceeded tolerance");

        std::cout << step << ',' << sys.GetChTime();
        for (int i = 0; i < 12; ++i)
            std::cout << ',' << force(i);
        for (const auto& node : nodes)
            for (const auto& state : {node->GetPos(), node->GetPosDt()})
                std::cout << ',' << state.x() << ',' << state.y() << ',' << state.z();
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/tetra.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/tetra"
"$out/tetra" "${@:3}" > "$out/cpp.csv"
