#!/usr/bin/env bash
# Usage: bash fea-static-body.sh BUILD OUT (FEA-enabled shared Chrono_core)
# OUT/cpp.csv has 39 fields per row, no header. Trial (1-based), world load xyz,
# body position xyz and quaternion wxyz, tip positions[3][3], local reactions
# on tips[3][3], world reactions on tips[3][3], number of linear solves.
# Each solve starts at the previous equilibrium with a new world force at the COM.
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

int main() {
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
    const ChVector3d offsets[] = {VNULL, VECT_X, VECT_Y};
    std::array<std::shared_ptr<ChNodeFEAxyz>, 3> tips;
    std::array<std::shared_ptr<ChElementTetraCorot_4>, 3> elements;
    std::array<std::shared_ptr<ChLinkNodeFrameGeneric>, 3> links;
    for (int i = 0; i < 3; ++i) {
        std::array<std::shared_ptr<ChNodeFEAxyz>, 4> nodes;
        for (int j = 0; j < 4; ++j) {
            nodes[j] = std::make_shared<ChNodeFEAxyz>(offsets[i] + initial[j]);
            nodes[j]->SetFixed(j < 3);
            nodes[j]->SetMass(0.);
            mesh->AddNode(nodes[j]);
        }
        tips[i] = nodes[3];
        elements[i] = std::make_shared<ChElementTetraCorot_4>();
        elements[i]->SetNodes(nodes[0], nodes[1], nodes[2], nodes[3]);
        elements[i]->SetMaterial(material);
        mesh->AddElement(elements[i]);
    }
    sys.Add(mesh);
    auto body = std::make_shared<ChBody>();
    body->SetMass(1.);
    body->SetInertiaXX({1., 1., 1.});
    body->SetPos(VECT_Z);
    const auto accumulator = body->AddAccumulator();
    sys.AddBody(body);
    for (int i = 0; i < 3; ++i) {
        links[i] = std::make_shared<ChLinkNodeFrameGeneric>();
        if (!links[i]->Initialize(tips[i], body, ChCoordsys<>(tips[i]->GetPos(), QUNIT)))
            throw std::runtime_error("Node attachment failed");
        sys.AddLink(links[i]);
    }
    const ChVector3d loads[] = {{0., 0., 1.}, {.5, 1., -.25}, {-1., .5, -.5},
                                {.25, -.5, .5}, {0., 0., -1.}, VNULL};
    constexpr double tolerance = 1e-10;
    std::cout << std::setprecision(17);
    int trial = 0;
    for (const auto& load : loads) {
        body->EmptyAccumulator(accumulator);
        body->AccumulateForce(accumulator, load, body->GetPos(), false);
        ChStaticNonLinearAnalysis analysis;
        analysis.SetMaxIterations(100);
        analysis.SetResidualTolerance(tolerance);
        if (!sys.DoStaticAnalysis(analysis))
            throw std::runtime_error("Static analysis failed");

        // Check both sides of every link and equilibrium about the moving COM.
        const auto q = body->GetRot();
        std::array<ChVector3d, 3> local, world;
        ChVector3d resultant = load;
        ChVector3d moment = VNULL;
        auto check = [](const ChVector3d& residual) {
            if (!(residual.eigen().lpNorm<Eigen::Infinity>() < tolerance))
                throw std::runtime_error("Static residual exceeds tolerance");
        };
        for (int i = 0; i < 3; ++i) {
            elements[i]->Update();
            ChVectorDynamic<> force(12);
            elements[i]->ComputeInternalForces(force);
            local[i] = links[i]->GetReactionOnNode();
            world[i] = q.Rotate(local[i]);
            const auto arm = q.Rotate(offsets[i]);
            check(tips[i]->GetPos() - body->GetPos() - arm);
            check(world[i] + ChVector3d(force(9), force(10), force(11)));
            resultant -= world[i];
            moment -= Vcross(arm, world[i]);
        }
        check(resultant);
        check(moment);
        if (sys.GetSolverSolveCount() >= static_cast<unsigned>(analysis.GetMaxIterations()))
            throw std::runtime_error("Iteration budget exhausted");

        std::cout << ++trial;
        auto vector = [](const ChVector3d& p) {
            std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
        };
        vector(load);
        vector(body->GetPos());
        std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
        for (const auto& tip : tips)
            vector(tip->GetPos());
        for (const auto& reaction : local)
            vector(reaction);
        for (const auto& reaction : world)
            vector(reaction);
        std::cout << ',' << sys.GetSolverSolveCount() << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/tetra.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/tetra"
"$out/tetra" > "$out/cpp.csv"
