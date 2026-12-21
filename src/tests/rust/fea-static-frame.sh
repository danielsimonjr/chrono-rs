#!/usr/bin/env bash
# Usage: bash fea-static-frame.sh BUILD OUT (FEA-enabled shared Chrono_core)
# OUT/cpp.csv is headerless. Each row has 49 fields: constrained axis mask
# (local X=1, Y=2, Z=4), trial (1-based), relax before solve (0/1), tip load xyz,
# positions[4][3], strain[6], stress[6], tetrahedron internal forces[4][3],
# local reaction on tip xyz, world reaction on tip xyz, number of linear solves.
# Element order is xx, yy, zz, xy, yz, xz with engineering shear.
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
#include "chrono/fea/ChLinkNodeFrame.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChStaticAnalysis.h"

using namespace chrono;
using namespace chrono::fea;

void run(int mask) {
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
    auto body = std::make_shared<ChBody>();
    body->SetFixed(true);
    sys.AddBody(body);
    const ChCoordsys<> frame(VECT_Z, ChQuaternion<>(.8, 0., .6, 0.));
    auto link = std::make_shared<ChLinkNodeFrameGeneric>(mask & 1, mask & 2, mask & 4);
    if (!link->Initialize(nodes[3], body, frame))
        throw std::runtime_error("Node attachment failed");
    sys.AddLink(link);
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
        analysis.SetMaxIterations(100);
        analysis.SetResidualTolerance(tolerance);
        if (!sys.DoStaticAnalysis(analysis))
            throw std::runtime_error("Static analysis failed");

        // DoStaticAnalysis can return success on iteration exhaustion.
        // Independently check the residual on the only free node.
        tetra->Update();
        ChVectorDynamic<> force(12);
        tetra->ComputeInternalForces(force);
        const auto local = link->GetReactionOnNode();
        const auto world = frame.rot.Rotate(local);
        const auto displacement = frame.rot.RotateBack(nodes[3]->GetPos() - frame.pos);
        for (int i = 0; i < 3; ++i) {
            if ((mask & (1 << i)) ? std::abs(displacement[i]) >= tolerance : local[i] != 0.)
                throw std::runtime_error("Invalid constrained displacement or inactive reaction");
        }
        const auto residual = (load + world + ChVector3d(force(9), force(10), force(11))).eigen().lpNorm<Eigen::Infinity>();
        std::cerr << "Trial " << trial << " corrections " << sys.GetSolverSolveCount()
                  << " residual " << residual << '\n';
        if (!force.allFinite() || !(residual < tolerance) ||
            sys.GetSolverSolveCount() >= static_cast<unsigned>(analysis.GetMaxIterations()) ||
            sys.GetChTime() != 0. || nodes[3]->GetPosDt() != VNULL)
            throw std::runtime_error("Static equilibrium check failed");
        std::cout << mask << ',' << trial << ',' << relax;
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
        vector(local);
        vector(world);
        std::cout << ',' << sys.GetSolverSolveCount() << '\n';
    }
}

int main() {
    for (int mask : {1, 6, 7})
        run(mask);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/tetra.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/tetra"
"$out/tetra" > "$out/cpp.csv"
