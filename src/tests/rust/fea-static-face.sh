#!/usr/bin/env bash
# Usage: bash fea-static-face.sh BUILD OUT (FEA-enabled shared Chrono_core)
# OUT/cpp.csv is headerless. Each row has 55 fields: offset, trial (1-based),
# relax before solve (0/1), loads on nodes 3 and 4, positions[5][3],
# strain[6], stress[6], tetrahedron internal forces[4][3], GetReactionOnNode(),
# physical constraint force on node 4, number of linear solves. All vectors use
# world xyz in node order. Element order is xx, yy, zz, xy, yz, xz (engineering shear).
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
#include "chrono/timestepper/ChStaticAnalysis.h"

using namespace chrono;
using namespace chrono::fea;

void run(double offset) {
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
    const ChVector3d initial[] = {VNULL, VECT_X, VECT_Y, VECT_Z,
                                   {.2 + .6 * offset, .15 - .8 * offset, .5}};
    std::array<std::shared_ptr<ChNodeFEAxyz>, 5> nodes;
    for (int i = 0; i < 5; ++i) {
        nodes[i] = std::make_shared<ChNodeFEAxyz>(initial[i]);
        nodes[i]->SetFixed(i < 3);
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

    // Prescribe a rigid rotation about Z after constructing the element.
    nodes[1]->SetPos({.8, .6, 0.});
    nodes[2]->SetPos({-.6, .8, 0.});
    // Initialize at the intended area coordinates. SetAreaCoords updates
    // s2 and s3 but the current Chrono implementation keeps the original s1.
    auto link = std::make_shared<ChLinkNodeFace>();
    link->Initialize(nodes[4], nodes[0], nodes[1], nodes[3]);
    link->SetAreaCoords(.25, .5);
    link->SetOffset(offset);
    sys.AddLink(link);
    // At zero offset the free tip receives half the point load, reproducing
    // the net loads in fea-tetra-static.sh.
    const ChVector3d loads[] = {{0., 0., 2.}, {1., 2., -.5}, {-2., 1., -1.}, {.5, -1., 1.},
                                VNULL, {1., 2., -.5}, {-2., 1., -1.}, VNULL};
    const ChVector3d point_loads[] = {{0., 0., 2.}, {.5, 1., .25}, {1., -.25, .5}, VNULL,
                                      {1., 2., -.5}, {-1., 1., -.5}, {-2., 1., -1.}, VNULL};
    constexpr double tolerance = 1e-11;
    std::cout << std::setprecision(17);
    int trial = 0;
    for (const auto& load : loads) {
        ++trial;
        const bool relax = trial == 5;
        if (relax)
            mesh->Relax();
        const auto point = point_loads[trial - 1];
        const auto tip = load - .5 * point;
        nodes[3]->SetForce(tip);
        nodes[4]->SetForce(point);
        ChStaticNonLinearAnalysis analysis;
        analysis.SetMaxIterations(100);
        analysis.SetResidualTolerance(tolerance);
        if (!sys.DoStaticAnalysis(analysis))
            throw std::runtime_error("Static analysis failed");

        // DoStaticAnalysis can return success on iteration exhaustion.
        // Check both force balances, the link closure and the reaction sign.
        tetra->Update();
        ChVectorDynamic<> force(12);
        tetra->ComputeInternalForces(force);
        const auto reaction = link->GetReactionOnNode();
        // The point Jacobian is I, so its physical force is the multiplier.
        ChVectorDynamic<> lambda(3);
        link->IntStateGatherReactions(0, lambda);
        const ChVector3d physical(lambda(0), lambda(1), lambda(2));
        const auto edge = nodes[1]->GetPos() - nodes[0]->GetPos();
        const auto cross = Vcross(edge, nodes[3]->GetPos() - nodes[0]->GetPos());
        const auto normal = cross.GetNormalized();
        const auto target = .25 * (nodes[0]->GetPos() + nodes[1]->GetPos()) +
                            .5 * nodes[3]->GetPos() + offset * normal;
        // Differentiate the offset normal to obtain the extra tip load.
        const auto tangent = point - Vdot(point, normal) * normal;
        const auto transfer = .5 * point + (offset / cross.Length()) * Vcross(tangent, edge);
        const auto imbalance = tip + transfer + ChVector3d(force(9), force(10), force(11));
        const double residual = imbalance.eigen().lpNorm<Eigen::Infinity>();
        std::cerr << "Trial " << trial << " corrections " << sys.GetSolverSolveCount()
                  << " residual " << residual << '\n';
        if (!force.allFinite() || !(residual < tolerance) ||
            !((point + physical).Length() < tolerance && (target - nodes[4]->GetPos()).Length() < tolerance) ||
            reaction != -physical ||
            nodes[4]->GetPosDt() != VNULL ||
            sys.GetSolverSolveCount() >= static_cast<unsigned>(analysis.GetMaxIterations()) ||
            sys.GetChTime() != 0. || nodes[3]->GetPosDt() != VNULL)
            throw std::runtime_error("Static equilibrium check failed");
        // For the first zero-offset load the axial tip stiffness is 80 N/m.
        if (offset == 0. && trial == 1 && (sys.GetSolverSolveCount() != 1 || std::abs(nodes[3]->GetPos().z() - 1.025) > 1e-12))
            throw std::runtime_error("Unexpected axial solution");

        std::cout << offset << ',' << trial << ',' << relax;
        auto vector = [](const ChVector3d& p) {
            std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
        };
        vector(tip);
        vector(point);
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
        vector(reaction);
        vector(physical);
        std::cout << ',' << sys.GetSolverSolveCount() << '\n';
    }
}

int main() {
    run(0.);
    run(.125);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/tetra.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/tetra"
"$out/tetra" > "$out/cpp.csv"
