#!/usr/bin/env bash
# Usage: bash fea-dynamic-bodies.sh BUILD OUT (FEA-enabled shared Chrono_core)
# OUT/cpp.csv has 32 headerless rows of 100 fields. Step (1-based), time,
# then for each of bodies A and B: position xyz, quaternion wxyz, world
# velocity xyz, local angular velocity xyz, tip positions[3][3], tip
# velocities[3][3], link reactions on tips in the local frame[3][3] and
# world frame[3][3]. All states are post-step. World reactions use the
# incoming orientation. Only A is driven directly, B is loaded via the bar.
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
#include "chrono/fea/ChLinkNodeFrame.h"
#include "chrono/physics/ChBody.h"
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
    const ChVector3d initial[] = {VNULL, VECT_X, VECT_Y, VECT_Z};
    const ChVector3d offsets[] = {VNULL, VECT_X, VECT_Y};
    const ChVector3d inertia(1., 2., 3.);
    struct Assembly {
        std::array<std::shared_ptr<ChNodeFEAxyz>, 3> tips;
        std::array<std::shared_ptr<ChElementTetraCorot_4>, 3> elements;
        std::array<std::shared_ptr<ChLinkNodeFrameGeneric>, 3> links;
        std::shared_ptr<ChBody> body;
    };
    Assembly assemblies[2];
    for (int k = 0; k < 2; ++k) {
        auto& [tips, elements, links, body] = assemblies[k];
        const ChVector3d shift(3. * k, 0., 0.);
        for (int i = 0; i < 3; ++i) {
            std::array<std::shared_ptr<ChNodeFEAxyz>, 4> nodes;
            for (int j = 0; j < 4; ++j) {
                nodes[j] = std::make_shared<ChNodeFEAxyz>(shift + offsets[i] + initial[j]);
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
        body = std::make_shared<ChBody>();
        body->SetMass(2.);
        body->SetInertiaXX(inertia);
        if (k == 1)
            body->SetInertiaXY({.01, -.02, .015});
        body->SetPos(shift + VECT_Z);
    }
    auto bar = std::make_shared<ChElementBar>();
    bar->SetNodes(assemblies[0].tips[0], assemblies[1].tips[0]);
    bar->SetArea(.25);
    bar->SetDensity(16.);
    bar->SetYoungModulus(400.);
    bar->SetRayleighDamping(0.);
    mesh->AddElement(bar);
    sys.Add(mesh);
    for (auto& [tips, elements, links, body] : assemblies) {
        sys.AddBody(body);
        for (int i = 0; i < 3; ++i) {
            links[i] = std::make_shared<ChLinkNodeFrameGeneric>();
            if (!links[i]->Initialize(tips[i], body, ChCoordsys<>(tips[i]->GetPos(), QUNIT)))
                throw std::runtime_error("Node attachment failed");
            sys.AddLink(links[i]);
        }
    }
    auto loaded = assemblies[0].body;
    const auto accumulator = loaded->AddAccumulator();
    constexpr double dt = 1. / 128.;
    const ChVector3d load(1., 2., -.5);
    loaded->AccumulateForce(accumulator, load, loaded->GetPos(), false);
    std::cout << std::setprecision(17);
    for (int step = 1; step <= 32; ++step) {
        struct Incoming {
            ChQuaternion<> orientation;
            ChVector3d velocity, spin;
            std::array<ChVector3d, 3> arms;
        };
        Incoming states[2];
        for (int k = 0; k < 2; ++k) {
            const auto& [tips, elements, links, body] = assemblies[k];
            auto& [incoming, velocity, spin, arms] = states[k];
            incoming = body->GetRot();
            velocity = body->GetPosDt();
            spin = body->GetAngVelLocal();
            // Use each incoming tip as in ChLinkNodeFrameGeneric's angular Jacobian.
            for (int i = 0; i < 3; ++i)
                arms[i] = incoming.RotateBack(tips[i]->GetPos() - body->GetPos());
        }
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Implicit step failed");
        if (step == 32 && !(assemblies[1].body->GetPosDt().Length() > 1e-4))
            throw std::runtime_error("No appreciable load transfer");

        std::cout << step << ',' << sys.GetChTime();
        for (int k = 0; k < 2; ++k) {
            const auto& [tips, elements, links, body] = assemblies[k];
            const auto& [incoming, velocity, spin, arms] = states[k];
            std::array<ChVector3d, 3> local, world;
            ChVector3d resultant = k == 0 ? load : VNULL;
            ChVector3d moment = VNULL;
            for (int i = 0; i < 3; ++i) {
                local[i] = links[i]->GetReactionOnNode();
                world[i] = incoming.Rotate(local[i]);
                resultant -= world[i];
                moment -= Vcross(arms[i], local[i]);
            }
            const auto& tensor = body->GetInertia();
            const auto linear = body->GetMass() * (body->GetPosDt() - velocity) - dt * resultant;
            const auto angular = tensor * (body->GetAngVelLocal() - spin) - dt * (moment - Vcross(spin, tensor * spin));
            if (!(linear.Length() < 1e-13 && angular.Length() < 1e-13))
                throw std::runtime_error("Rigid body momentum imbalance");

            const auto q = body->GetRot();
            auto vector = [](const ChVector3d& p) {
                std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
            };
            vector(body->GetPos());
            std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            vector(body->GetPosDt());
            vector(body->GetAngVelLocal());
            for (const auto& tip : tips)
                vector(tip->GetPos());
            for (const auto& tip : tips)
                vector(tip->GetPosDt());
            for (const auto& reaction : local)
                vector(reaction);
            for (const auto& reaction : world)
                vector(reaction);
        }
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/tetra.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/tetra"
"$out/tetra" > "$out/cpp.csv"
