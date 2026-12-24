#!/usr/bin/env bash
# Usage: bash fea-tetra-static.sh BUILD OUT [--correction] (FEA-enabled shared Chrono_core)
# OUT/cpp.csv is headerless. Each row has 41 fields: trial (1-based),
# relax before solve (0/1), tip load xyz, equilibrium positions[4][3],
# strain[6], stress[6], world internal forces[4][3]. Vectors use xyz in
# node order. Raw element order is xx, yy, zz, xy, yz, xz with engineering shear.
# Each solve starts at the previous equilibrium and applies the entire new load.
# With --correction, use Chrono's default WRMS test (relative 1e-4,
# absolute 1e-8, 20 iterations) and append the number of linear solves.
set -euo pipefail
if (( $# > 3 )) || [[ $# == 3 && $3 != --correction ]]; then
    echo "usage: $0 BUILD OUT [--correction]" >&2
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
#include "chrono/timestepper/ChStaticAnalysis.h"

using namespace chrono;
using namespace chrono::fea;

int main(int argc, char**) {
    const bool correction = argc == 2;
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetNumThreads(1, 1, 1);
    sys.SetSolver(std::make_shared<ChSolverSparseQR>());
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
    const ChVector3d loads[] = {{0., 0., 2.}, {1., 2., -.5}, {-2., 1., -1.}, {.5, -1., 1.},
                                VNULL, {1., 2., -.5}, {-2., 1., -1.}, VNULL};
    constexpr double tolerance = 1e-11;
    std::cout << std::setprecision(17);
    int trial = 0;
    for (const auto& load : loads) {
        ++trial;
        const bool relax = trial == 5;
        if (relax)
            mesh->Relax();
        nodes[3]->SetForce(load);
        ChStaticNonLinearAnalysis analysis;
        if (!correction) {
            analysis.SetMaxIterations(100);
            analysis.SetResidualTolerance(tolerance);
        }
        if (!sys.DoStaticAnalysis(analysis))
            throw std::runtime_error("Static analysis failed");

        // DoStaticAnalysis can return success on iteration exhaustion.
        // Independently check the residual on the only free node.
        tetra->Update();
        ChVectorDynamic<> force(12);
        tetra->ComputeInternalForces(force);
        const auto residual = (load + ChVector3d(force(9), force(10), force(11))).eigen().lpNorm<Eigen::Infinity>();
        std::cerr << "Trial " << trial << " corrections " << sys.GetSolverSolveCount()
                  << " residual " << residual << '\n';
        if (!force.allFinite() || !(residual < (correction ? 3e-6 : tolerance)) ||
            sys.GetSolverSolveCount() >= static_cast<unsigned>(analysis.GetMaxIterations()) ||
            sys.GetChTime() != 0. || nodes[3]->GetPosDt() != VNULL)
            throw std::runtime_error("Static equilibrium check failed");
        // For the first load the axial tip stiffness is 80 N/m.
        if (trial == 1 && (sys.GetSolverSolveCount() != (correction ? 2u : 1u) || std::abs(nodes[3]->GetPos().z() - 1.025) > 1e-12))
            throw std::runtime_error("Unexpected axial solution");

        std::cout << trial << ',' << relax;
        auto vector = [](const ChVector3d& p) {
            std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
        };
        vector(load);
        for (const auto& node : nodes)
            vector(node->GetPos());
        const auto strain = tetra->GetStrain();
        const auto stress = tetra->GetStress();
        for (int i = 0; i < 6; ++i)
            std::cout << ',' << strain(i);
        for (int i = 0; i < 6; ++i)
            std::cout << ',' << stress(i);
        for (int i = 0; i < 12; ++i)
            std::cout << ',' << force(i);
        if (correction)
            std::cout << ',' << sys.GetSolverSolveCount();
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/tetra.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/tetra"
"$out/tetra" "${@:3}" > "$out/cpp.csv"
